/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Isochronous streaming engine: a few isochronous transfers in flight, each
 * owning a DMA capable buffer the application fills (TX) or reads (RX)
 * directly, so the audio path copies nothing. The audio kept in flight decides
 * how long an application stall may last before the bus runs dry. Pacing
 * follows frmts20.pdf 2.3.1.1: every service period carries floor(n_av) or
 * floor(n_av) + 1 audio frames, so the rate is exact; a feedback endpoint
 * overrides the nominal rate.
 */

#include <string.h>
#include <stdlib.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "usb/usb_host.h"
#include "uac2_priv.h"

static const char *TAG = "uac2_stream";

/*
 * A transfer may legitimately carry no audio frame at all: when the rate is
 * below one frame per service period only every n-th period carries data, so a
 * blocking writer gives up after this many consecutive empty ones.
 */
#define UAC2_MAX_EMPTY_URBS    (32)

static inline void stream_lock(uac2_stream_handle_t s) {
    xSemaphoreTake(s->lock, portMAX_DELAY);
}

static inline void stream_unlock(uac2_stream_handle_t s) {
    xSemaphoreGive(s->lock);
}

static void stream_notify(uac2_stream_handle_t s, uac2_stream_event_t event) {
    if (s->cb != NULL) {
        s->cb(s, event, s->cb_arg);
    }
}

/** @brief Service periods per second: once per frame at full speed, once per
 *  2^(bInterval-1) microframes at high speed; derived in the pure pacing module. */
static uint32_t periods_per_second(uint8_t speed, uint8_t binterval) {
    return uac2_periods_per_second(speed == UAC2_SPEED_HIGH, binterval);
}

/** @brief Largest payload one service period may carry. A high bandwidth endpoint
 *  takes several transactions per microframe, which the DWC reports through the
 *  multiplier bits of wMaxPacketSize; only the base packet size is used here,
 *  because the descriptor list schedules one transaction per period. */
static uint32_t max_frames_per_period(const uac2_stream_handle_t s) {
    if (s->period_bytes == 0) {
        return 0;
    }
    /* Leave one frame of headroom so that a ceil() packet still fits. */
    return s->period_bytes / (s->frame_size ? s->frame_size : 1);
}

static void urb_mark(uac2_urb_t *urb, uint8_t state) {
    urb->state = state;
}

static uac2_urb_t *urb_by_xfer(uac2_stream_handle_t s, const usb_transfer_t *xfer) {
    for (uint8_t i = 0; i < s->urb_count; i++) {
        if (s->urbs[i].xfer == xfer) {
            return &s->urbs[i];
        }
    }
    return NULL;
}

/** @brief Lay out the service periods of a transfer, @return its total size in bytes. */
static uint32_t urb_layout(uac2_stream_handle_t s, uac2_urb_t *urb) {
    uint32_t frames_total = 0;
    uint32_t offset = 0;

    for (uint8_t i = 0; i < s->packets_per_urb; i++) {
        uint32_t frames = uac2_pacing_next(&s->pacing);
        uint32_t limit = max_frames_per_period(s);

        if (limit != 0 && frames > limit) {
            /* Dropping frames silently would play the stream below the
             * negotiated rate, so say it once. A high bandwidth endpoint can
             * still reach this: the layout schedules one transaction per period. */
            if (!s->layout_warned) {
                s->layout_warned = true;
                ESP_LOGW(TAG, "A service period can carry at most %u frames on this endpoint; "
                              "the stream will run below the negotiated rate", (unsigned)limit);
            }
            frames = limit;
        }

        uint32_t bytes = frames * s->frame_size;
        urb->packet_bytes[i] = bytes;
        offset += bytes;
        frames_total += frames;
    }

    urb->frames = frames_total;
    urb->offset = 0;
    return offset;
}

/** @brief Write the packet descriptors and submit a TX transfer. */
static esp_err_t urb_submit_tx(uac2_stream_handle_t s, uac2_urb_t *urb, uint32_t bytes) {
    usb_transfer_t *xfer = urb->xfer;

    xfer->num_bytes = (int)bytes;
    __atomic_fetch_add(&s->stats.periods_scheduled, (uint32_t)s->packets_per_urb, __ATOMIC_RELAXED);

    for (uint8_t i = 0; i < s->packets_per_urb; i++) {
        xfer->isoc_packet_desc[i].num_bytes = (int)urb->packet_bytes[i];
        xfer->isoc_packet_desc[i].actual_num_bytes = 0;
        xfer->isoc_packet_desc[i].status = USB_TRANSFER_STATUS_COMPLETED;
    }

    urb_mark(urb, UAC2_URB_INFLIGHT);
    esp_err_t ret = usb_host_transfer_submit(xfer);
    if (ret != ESP_OK) {
        urb_mark(urb, UAC2_URB_FREE);
        xSemaphoreGive(s->sem);
    }
    return ret;
}

/** @brief Submit an RX transfer with every service period sized to the endpoint maximum. */
static esp_err_t urb_submit_rx(uac2_stream_handle_t s, uac2_urb_t *urb) {
    usb_transfer_t *xfer = urb->xfer;

    __atomic_fetch_add(&s->stats.periods_scheduled, (uint32_t)s->packets_per_urb, __ATOMIC_RELAXED);

    int packet = (int)s->alt_info.max_packet_size;
    if (packet == 0) {
        packet = (int)(s->frames_per_packet * s->frame_size);
    }
    int total = packet * s->packets_per_urb;
    if ((size_t)total > xfer->data_buffer_size) {
        total = (int)xfer->data_buffer_size;
        packet = total / s->packets_per_urb;
    }

    xfer->num_bytes = total;
    for (uint8_t i = 0; i < s->packets_per_urb; i++) {
        xfer->isoc_packet_desc[i].num_bytes = packet;
        xfer->isoc_packet_desc[i].actual_num_bytes = 0;
        xfer->isoc_packet_desc[i].status = USB_TRANSFER_STATUS_COMPLETED;
    }

    urb_mark(urb, UAC2_URB_INFLIGHT);
    esp_err_t ret = usb_host_transfer_submit(xfer);
    if (ret != ESP_OK) {
        urb_mark(urb, UAC2_URB_FREE);
        xSemaphoreGive(s->sem);
    }
    return ret;
}

static void tx_transfer_done(usb_transfer_t *xfer) {
    uac2_stream_handle_t s = (uac2_stream_handle_t)xfer->context;
    if (s == NULL) {
        return;
    }

    uac2_urb_t *urb = urb_by_xfer(s, xfer);
    if (urb == NULL) {
        return;
    }

    stream_lock(s);
    const bool running = s->running && !s->closing;
    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        s->stats.urbs_completed++;

        bool skipped = false;
        uint32_t empty = 0;
        uint32_t moved = 0;
        for (uint8_t i = 0; i < s->packets_per_urb; i++) {
            const usb_isoc_packet_desc_t *pkt = &xfer->isoc_packet_desc[i];
            if (pkt->status == USB_TRANSFER_STATUS_SKIPPED) {
                skipped = true;
            }
            if (pkt->actual_num_bytes <= 0) {
                /* The device did not take this period; the transfer itself
                 * still reports as completed, so this is the only trace. */
                empty++;
                continue;
            }
            if (s->frame_size != 0) {
                moved += (uint32_t)pkt->actual_num_bytes / s->frame_size;
            }
        }

        s->stats.periods_empty += empty;
        s->stats.frames_moved += moved;
        if (skipped) {
            s->stats.urbs_skipped++;
        }
        urb_mark(urb, UAC2_URB_FREE);
        stream_unlock(s);

        /* Hand the buffer back to the application */
        if (running) {
            xSemaphoreGive(s->sem);
        }
        return;
    }

    if (xfer->status == USB_TRANSFER_STATUS_CANCELED ||
        xfer->status == USB_TRANSFER_STATUS_NO_DEVICE) {
        urb_mark(urb, UAC2_URB_FREE);
        stream_unlock(s);
        if (running) {
            xSemaphoreGive(s->sem);
        }
        return;
    }

    s->stats.transfer_errors++;
    urb_mark(urb, UAC2_URB_FREE);
    stream_unlock(s);

    ESP_LOGW(TAG, "TX transfer failed, status %d", xfer->status);
    stream_notify(s, UAC2_STREAM_EVENT_TRANSFER_ERROR);
    if (running) {
        xSemaphoreGive(s->sem);
    }
}

static void rx_transfer_done(usb_transfer_t *xfer) {
    uac2_stream_handle_t s = (uac2_stream_handle_t)xfer->context;
    if (s == NULL) {
        return;
    }

    uac2_urb_t *urb = urb_by_xfer(s, xfer);
    if (urb == NULL) {
        return;
    }

    stream_lock(s);
    const bool running = s->running && !s->closing;
    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        s->stats.urbs_completed++;

        uint32_t frames = 0;
        size_t write_offset = 0;
        bool skipped = false;
        uint32_t empty = 0;
        /* Every service period was requested with the same size, so period i
         * lives at data_buffer + i * requested_size. A skipped or short period
         * leaves a gap, so the payload is compacted in place. */
        const size_t requested = (size_t)xfer->isoc_packet_desc[0].num_bytes;
        for (uint8_t i = 0; i < s->packets_per_urb; i++) {
            const usb_isoc_packet_desc_t *pkt = &xfer->isoc_packet_desc[i];
            if (pkt->status == USB_TRANSFER_STATUS_SKIPPED) {
                skipped = true;
            }
            if (pkt->status != USB_TRANSFER_STATUS_COMPLETED || pkt->actual_num_bytes <= 0) {
                empty++;
                continue;
            }
            /* Drop a trailing partial frame rather than misaligning the stream. */
            size_t bytes = (size_t)pkt->actual_num_bytes;
            bytes -= bytes % s->frame_size;
            if (bytes == 0) {
                continue;
            }
            uint8_t *src = xfer->data_buffer + (size_t)i * requested;
            uint8_t *dst = xfer->data_buffer + write_offset;
            if (dst != src) {
                memmove(dst, src, bytes);
            }
            write_offset += bytes;
            frames += (uint32_t)(bytes / s->frame_size);
        }

        s->stats.periods_empty += empty;
        s->stats.frames_moved += frames;
        if (skipped) {
            s->stats.urbs_skipped++;
        }
        urb->frames = frames;
        urb->offset = 0;
        if (frames == 0) {
            /* Nothing usable in this transfer, recycle it immediately */
            stream_unlock(s);
            if (running) {
                esp_err_t ret = urb_submit_rx(s, urb);
                if (ret != ESP_OK) {
                    ESP_LOGW(TAG, "RX resubmit failed: %s", esp_err_to_name(ret));
                }
            }
            return;
        }

        urb_mark(urb, UAC2_URB_DONE);
        stream_unlock(s);

        if (running) {
            xSemaphoreGive(s->sem);
        }
        return;
    }

    if (xfer->status == USB_TRANSFER_STATUS_CANCELED ||
        xfer->status == USB_TRANSFER_STATUS_NO_DEVICE) {
        urb_mark(urb, UAC2_URB_FREE);
        stream_unlock(s);
        return;
    }

    s->stats.transfer_errors++;
    stream_unlock(s);

    ESP_LOGW(TAG, "RX transfer failed, status %d", xfer->status);
    stream_notify(s, UAC2_STREAM_EVENT_TRANSFER_ERROR);
    stream_lock(s);
    urb_mark(urb, UAC2_URB_FREE);
    stream_unlock(s);
    if (running) {
        esp_err_t ret = urb_submit_rx(s, urb);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "RX resubmit failed: %s", esp_err_to_name(ret));
        }
    }
}

static void feedback_transfer_done(usb_transfer_t *xfer) {
    uac2_stream_handle_t s = (uac2_stream_handle_t)xfer->context;
    if (s == NULL || !s->feedback_enabled) {
        return;
    }

    uint8_t len = 0;
    uint32_t raw = 0;

    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        for (int i = 0; i < xfer->num_isoc_packets && len == 0; i++) {
            const usb_isoc_packet_desc_t *pkt = &xfer->isoc_packet_desc[i];
            if (pkt->status == USB_TRANSFER_STATUS_COMPLETED && pkt->actual_num_bytes >= 3) {
                uint8_t n = (uint8_t)pkt->actual_num_bytes;
                if (n > 4) {
                    n = 4;
                }
                len = n;
                const uint8_t *src = xfer->data_buffer + (size_t)i * (size_t)pkt->num_bytes;
                for (uint8_t b = 0; b < n; b++) {
                    raw |= (uint32_t)src[b] << (8U * b);
                }
            }
        }
    }

    bool accepted = false;
    uint32_t q16 = 0;

    if (len >= 3) {
        stream_lock(s);
        accepted = uac2_feedback_normalize(raw, len, s->fb_nominal, &s->fb_shift, &q16);
        if (accepted) {
            uint32_t limit = max_frames_per_period(s);
            if (uac2_pacing_set_feedback(&s->pacing, q16, s->fb_nominal, limit)) {
                s->stats.feedback_updates++;
                s->fb_freq = q16;
                if (s->fb_nominal != 0) {
                    int64_t delta = (int64_t)q16 - (int64_t)s->fb_nominal;
                    s->stats.feedback_ppm = (int32_t)((delta * 1000000LL) / (int64_t)s->fb_nominal);
                }
            } else {
                accepted = false;
            }
        }
        stream_unlock(s);
        if (!accepted) {
            stream_notify(s, UAC2_STREAM_EVENT_FEEDBACK_LOST);
        }
    }

    if (s->running && !s->closing) {
        esp_err_t ret = usb_host_transfer_submit(xfer);
        if (ret != ESP_OK) {
            ESP_LOGD(TAG, "Feedback resubmit failed: %s", esp_err_to_name(ret));
        }
    }
}

static void stream_free_urbs(uac2_stream_handle_t s) {
    if (s->urbs != NULL) {
        for (uint8_t i = 0; i < s->urb_count; i++) {
            if (s->urbs[i].xfer != NULL) {
                usb_host_transfer_free(s->urbs[i].xfer);
                s->urbs[i].xfer = NULL;
            }
        }
        free(s->urbs);
        s->urbs = NULL;
    }

    s->urb_count = 0;

    if (s->fb_xfer != NULL) {
        usb_host_transfer_free(s->fb_xfer);
        s->fb_xfer = NULL;
    }
}

static void stream_halt_endpoints(uac2_stream_handle_t s) {
    if (s->dev == NULL || s->dev->dev_hdl == NULL || s->ep_addr == 0) {
        return;
    }

    /* Halt first, then flush: the flush retires every queued transfer, and the
     * completion callbacks run from the event task. */
    usb_host_endpoint_halt(s->dev->dev_hdl, s->ep_addr);
    usb_host_endpoint_flush(s->dev->dev_hdl, s->ep_addr);
    usb_host_endpoint_clear(s->dev->dev_hdl, s->ep_addr);

    if (s->feedback_enabled && s->alt_info.feedback_ep != 0) {
        usb_host_endpoint_halt(s->dev->dev_hdl, s->alt_info.feedback_ep);
        usb_host_endpoint_flush(s->dev->dev_hdl, s->alt_info.feedback_ep);
        usb_host_endpoint_clear(s->dev->dev_hdl, s->alt_info.feedback_ep);
    }
}

esp_err_t uac2_stream_tx_acquire(uac2_stream_handle_t stream, uac2_buffer_t *buf,
                                  TickType_t timeout) {
    if (stream == NULL || buf == NULL || stream->dir != UAC2_DIR_TX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!stream->running || stream->closing) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(stream->sem, timeout) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    stream_lock(stream);

    uac2_urb_t *urb = NULL;
    for (uint8_t i = 0; i < stream->urb_count; i++) {
        if (stream->urbs[i].state == UAC2_URB_FREE) {
            urb = &stream->urbs[i];
            break;
        }
    }
    if (urb == NULL) {
        stream_unlock(stream);
        xSemaphoreGive(stream->sem);
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t bytes = urb_layout(stream, urb);
    urb_mark(urb, UAC2_URB_QUEUED);
    buf->data = urb->xfer->data_buffer;
    buf->capacity = urb->xfer->data_buffer_size;
    buf->frames = urb->frames;
    buf->frame_size = stream->frame_size;
    buf->ctx = urb;
    stream_unlock(stream);

    /* The application may not write more than the layout allows. */
    if ((size_t)bytes > buf->capacity) {
        /* Should not happen: the buffer was sized from the same numbers. */
        stream_lock(stream);
        urb_mark(urb, UAC2_URB_FREE);
        stream_unlock(stream);
        xSemaphoreGive(stream->sem);
        return ESP_ERR_INVALID_SIZE;
    }

    buf->capacity = bytes;
    return ESP_OK;
}

esp_err_t uac2_stream_tx_commit(uac2_stream_handle_t stream, const uac2_buffer_t *buf,
                                uint32_t frames) {
    if (stream == NULL || buf == NULL || buf->ctx == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dir != UAC2_DIR_TX || !stream->running || stream->closing) {
        return ESP_ERR_INVALID_STATE;
    }
    uac2_urb_t *urb = (uac2_urb_t *)buf->ctx;
    if (urb < stream->urbs || urb >= stream->urbs + stream->urb_count) {
        return ESP_ERR_INVALID_ARG;
    }
    if (frames > buf->frames) {
        return ESP_ERR_INVALID_ARG;
    }

    stream_lock(stream);
    if (urb->state != UAC2_URB_QUEUED) {
        stream_unlock(stream);
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t total = 0;
    for (uint8_t i = 0; i < stream->packets_per_urb; i++) {
        total += urb->packet_bytes[i];
    }

    if (frames < buf->frames) {
        /* Pad the tail with silence so that the packet sizes stay valid */
        size_t used = (size_t)frames * stream->frame_size;
        memset(urb->xfer->data_buffer + used, 0, (size_t)total - used);
        stream->stats.underruns++;
    }

    esp_err_t ret = urb_submit_tx(stream, urb, total);
    stream_unlock(stream);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "TX submit failed: %s", esp_err_to_name(ret));
        stream_notify(stream, UAC2_STREAM_EVENT_TRANSFER_ERROR);
        return ret;
    }

    if (frames < buf->frames) {
        stream_notify(stream, UAC2_STREAM_EVENT_UNDERRUN);
    }
    return ESP_OK;
}

esp_err_t uac2_stream_tx_space(uac2_stream_handle_t stream, uint32_t *frames) {
    if (stream == NULL || frames == NULL || stream->dir != UAC2_DIR_TX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!stream->running) {
        *frames = 0;
        return ESP_ERR_INVALID_STATE;
    }

    stream_lock(stream);

    uint32_t free_urbs = 0;
    for (uint8_t i = 0; i < stream->urb_count; i++) {
        if (stream->urbs[i].state == UAC2_URB_FREE) {
            free_urbs++;
        }
    }

    uint32_t per_urb = stream->frames_per_packet * stream->packets_per_urb;
    *frames = free_urbs * per_urb;
    stream_unlock(stream);
    return ESP_OK;
}

esp_err_t uac2_stream_write(uac2_stream_handle_t stream, const void *data, size_t len,
                            size_t *bytes_sent, TickType_t timeout) {
    if (stream == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (bytes_sent != NULL) {
        *bytes_sent = 0;
    }
    if (stream->dir != UAC2_DIR_TX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!stream->running || stream->closing) {
        return ESP_ERR_INVALID_STATE;
    }
    if (stream->frame_size == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t *src = (const uint8_t *)data;
    size_t sent = 0;
    uint32_t empty_urbs = 0;

    while (sent + stream->frame_size <= len) {
        uac2_buffer_t buf;
        esp_err_t ret = uac2_stream_tx_acquire(stream, &buf, timeout);
        if (ret != ESP_OK) {
            if (bytes_sent != NULL) {
                *bytes_sent = sent;
            }
            return (sent > 0) ? ESP_OK : ret;
        }

        if (buf.frames == 0) {
            /* The pacing generator laid out a transfer without a single audio
             * frame. Committing it keeps the service periods flowing, but the
             * caller's data cannot advance, so the loop is bounded. */
            ret = uac2_stream_tx_commit(stream, &buf, 0);
            if (ret != ESP_OK) {
                if (bytes_sent != NULL) {
                    *bytes_sent = sent;
                }
                return (sent > 0) ? ESP_OK : ret;
            }
            if (++empty_urbs >= UAC2_MAX_EMPTY_URBS) {
                ESP_LOGW(TAG, "%u consecutive transfers carried no audio frame; the rate is too "
                              "low for this endpoint", (unsigned)empty_urbs);
                if (bytes_sent != NULL) {
                    *bytes_sent = sent;
                }
                return (sent > 0) ? ESP_OK : ESP_ERR_TIMEOUT;
            }
            continue;
        }

        empty_urbs = 0;
        size_t want = len - sent;
        size_t capacity = (size_t)buf.frames * stream->frame_size;
        if (want > capacity) {
            want = capacity;
        }
        want -= want % stream->frame_size;
        memcpy(buf.data, src + sent, want);
        sent += want;
        ret = uac2_stream_tx_commit(stream, &buf, (uint32_t)(want / stream->frame_size));
        if (ret != ESP_OK) {
            if (bytes_sent != NULL) {
                *bytes_sent = sent - want;
            }
            return ret;
        }
    }

    if (bytes_sent != NULL) {
        *bytes_sent = sent;
    }
    return ESP_OK;
}

esp_err_t uac2_stream_rx_acquire(uac2_stream_handle_t stream, uac2_buffer_t *buf,
                                  TickType_t timeout) {
    if (stream == NULL || buf == NULL || stream->dir != UAC2_DIR_RX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!stream->running || stream->closing) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(stream->sem, timeout) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    stream_lock(stream);

    uac2_urb_t *urb = NULL;
    for (uint8_t i = 0; i < stream->urb_count; i++) {
        if (stream->urbs[i].state == UAC2_URB_DONE) {
            urb = &stream->urbs[i];
            break;
        }
    }
    if (urb == NULL) {
        stream_unlock(stream);
        xSemaphoreGive(stream->sem);
        return ESP_ERR_INVALID_STATE;
    }

    buf->data = urb->xfer->data_buffer;
    buf->capacity = (size_t)urb->frames * stream->frame_size;
    buf->frames = urb->frames;
    buf->frame_size = stream->frame_size;
    buf->ctx = urb;
    stream_unlock(stream);
    return ESP_OK;
}

esp_err_t uac2_stream_rx_release(uac2_stream_handle_t stream, const uac2_buffer_t *buf) {
    if (stream == NULL || buf == NULL || buf->ctx == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dir != UAC2_DIR_RX) {
        return ESP_ERR_INVALID_ARG;
    }
    uac2_urb_t *urb = (uac2_urb_t *)buf->ctx;
    if (urb < stream->urbs || urb >= stream->urbs + stream->urb_count) {
        return ESP_ERR_INVALID_ARG;
    }

    stream_lock(stream);
    if (urb->state != UAC2_URB_DONE) {
        stream_unlock(stream);
        return ESP_ERR_INVALID_STATE;
    }

    urb_mark(urb, UAC2_URB_FREE);
    const bool running = stream->running && !stream->closing;
    stream_unlock(stream);
    if (running) {
        esp_err_t ret = urb_submit_rx(stream, urb);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "RX resubmit failed: %s", esp_err_to_name(ret));
            return ret;
        }
    }
    return ESP_OK;
}

esp_err_t uac2_stream_read(uac2_stream_handle_t stream, void *data, size_t len,
                           size_t *bytes_read, TickType_t timeout) {
    if (stream == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (bytes_read != NULL) {
        *bytes_read = 0;
    }
    if (stream->dir != UAC2_DIR_RX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!stream->running || stream->closing) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t *dst = (uint8_t *)data;
    size_t copied = 0;

    while (copied < len) {
        uac2_buffer_t buf;
        esp_err_t ret = uac2_stream_rx_acquire(stream, &buf, timeout);
        if (ret != ESP_OK) {
            if (bytes_read != NULL) {
                *bytes_read = copied;
            }
            return (copied > 0) ? ESP_OK : ret;
        }

        size_t available = (size_t)buf.frames * stream->frame_size;
        size_t want = len - copied;
        if (want > available) {
            want = available;
        }
        want -= want % stream->frame_size;
        memcpy(dst + copied, buf.data, want);
        copied += want;
        ret = uac2_stream_rx_release(stream, &buf);
        if (ret != ESP_OK) {
            if (bytes_read != NULL) {
                *bytes_read = copied;
            }
            return ret;
        }
        if (want == 0) {
            break;
        }
    }

    if (bytes_read != NULL) {
        *bytes_read = copied;
    }
    return ESP_OK;
}

esp_err_t uac2_stream_get_params(uac2_stream_handle_t stream, uac2_stream_params_t *params) {
    if (stream == NULL || params == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    stream_lock(stream);
    *params = stream->params;
    stream_unlock(stream);
    return ESP_OK;
}

esp_err_t uac2_stream_get_stats(uac2_stream_handle_t stream, uac2_stream_stats_t *stats) {
    if (stream == NULL || stats == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    stream_lock(stream);
    *stats = stream->stats;

    /* A service period that elapsed without a transfer covering it leaves no
     * trace in the transfer counters, so it is derived from the clock: the
     * periods the bus should have carried since the stream started, minus the
     * ones the driver actually put on it. */
    if (stream->periods_per_second != 0 && stream->start_us != 0) {
        const int64_t elapsed = esp_timer_get_time() - stream->start_us;
        if (elapsed > 0) {
            const uint64_t due = (uint64_t)stream->scheduled_at_start +
                                 ((uint64_t)elapsed * stream->periods_per_second) / 1000000ULL;
            const uint64_t done = stream->stats.periods_scheduled;
            stream->stats.periods_missed = (due > done) ? (uint32_t)(due - done) : 0U;
            *stats = stream->stats;
        }
    }

    stream_unlock(stream);
    return ESP_OK;
}

esp_err_t uac2_stream_reset_stats(uac2_stream_handle_t stream) {
    if (stream == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    stream_lock(stream);
    memset(&stream->stats, 0, sizeof(stream->stats));
    stream_unlock(stream);
    return ESP_OK;
}

esp_err_t uac2_stream_start_internal(uac2_stream_handle_t s) {
    if (s == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    /* The application may have blocked the playback. The gate is checked here
     * and not only in uac2_stream_open(), because a port that resumes
     * restarts the transfers of its own accord. */
    if (s->dir == UAC2_DIR_TX && !uac2_host_get_playback_allowed()) {
        return ESP_ERR_INVALID_STATE;
    }

    stream_lock(s);
    if (s->running) {
        stream_unlock(s);
        return ESP_OK;
    }

    /* Re-program the clock in case the device reset it while the interface was idle. */
    if (s->clock_writable && s->params.sample_rate != 0) {
        esp_err_t ret = uac2_ctrl_set_clock_rate(s->dev, s->dev->ac.iface, s->alt_info.clock_id,
                                                 s->params.sample_rate);
        if (ret != ESP_OK && ret != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGW(TAG, "Unable to re-program the clock: %s", esp_err_to_name(ret));
        }
    }

    esp_err_t ret = uac2_ctrl_set_interface(s->dev, s->params.iface, s->params.alt);
    if (ret != ESP_OK) {
        stream_unlock(s);
        return ret;
    }
    s->alt_active = true;

    /* Reset the pacing generator: the previous stream may have left a residue. */
    const uint32_t periods = periods_per_second(s->dev->info.speed, s->alt_info.interval);
    uac2_pacing_init(&s->pacing, s->params.sample_rate, periods);
    s->periods_per_second = periods;
    s->start_us = esp_timer_get_time();
    s->scheduled_at_start = s->stats.periods_scheduled;
    s->fb_shift = INT8_MIN;
    s->fb_freq = uac2_rate_to_q16(s->params.sample_rate, periods);
    s->fb_nominal = s->fb_freq;
    s->layout_warned = false;

    /* Prime the transfers. */
    s->closing = false;
    s->running = true;

    /* Drain the counting semaphore: a previous stop may have left credits. */
    while (xSemaphoreTake(s->sem, 0) == pdTRUE) {
        /* discard */
    }

    if (s->dir == UAC2_DIR_TX) {
        for (uint8_t i = 0; i < s->urb_count; i++) {
            uac2_urb_t *urb = &s->urbs[i];
            urb_mark(urb, UAC2_URB_QUEUED);
            uint32_t bytes = urb_layout(s, urb);
            memset(urb->xfer->data_buffer, 0, (size_t)bytes);
            urb_mark(urb, UAC2_URB_FREE);
            xSemaphoreGive(s->sem);
        }
    } else {
        for (uint8_t i = 0; i < s->urb_count; i++) {
            uac2_urb_t *urb = &s->urbs[i];
            urb_mark(urb, UAC2_URB_FREE);
            ret = urb_submit_rx(s, urb);
            if (ret != ESP_OK) {
                s->running = false;
                stream_unlock(s);
                ESP_LOGE(TAG, "Unable to submit the first RX transfer: %s", esp_err_to_name(ret));
                return ret;
            }
        }
    }

    if (s->feedback_enabled && s->fb_xfer != NULL) {
        ret = usb_host_transfer_submit(s->fb_xfer);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Feedback submit failed: %s", esp_err_to_name(ret));
            s->feedback_enabled = false;
        }
    }

    stream_unlock(s);
    stream_notify(s, UAC2_STREAM_EVENT_STARTED);
    return ESP_OK;
}

esp_err_t uac2_stream_stop_internal(uac2_stream_handle_t s) {
    if (s == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    stream_lock(s);
    s->closing = true;
    s->running = false;
    stream_unlock(s);

    /* Halt and flush the endpoints. In flight transfers complete with
     * USB_TRANSFER_STATUS_CANCELED, which is handled in the callbacks.
     *
     * This runs even when the stream was no longer running: on a disconnect the
     * flag was already cleared by uac2_stream_on_device_gone(), and the in
     * flight transfers have to retire before the interface can be released. */
    stream_halt_endpoints(s);

    /* Wait until every transfer has retired, so that the buffers can be reused. */
    for (int attempt = 0; attempt < 50; attempt++) {
        bool busy = false;
        stream_lock(s);
        for (uint8_t i = 0; i < s->urb_count; i++) {
            if (s->urbs[i].state == UAC2_URB_INFLIGHT) {
                busy = true;
            }
        }
        stream_unlock(s);
        if (!busy) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    stream_lock(s);
    for (uint8_t i = 0; i < s->urb_count; i++) {
        if (s->urbs[i].state != UAC2_URB_INFLIGHT) {
            urb_mark(&s->urbs[i], UAC2_URB_FREE);
        }
    }
    s->closing = false;
    stream_unlock(s);
    if (s->alt_active && s->dev != NULL && !s->dev->gone) {
        uac2_ctrl_set_interface(s->dev, s->params.iface, 0);
        s->alt_active = false;
    }

    /* Unblock anybody waiting for a buffer. */
    for (uint8_t i = 0; i < s->urb_count; i++) {
        xSemaphoreGive(s->sem);
    }

    stream_notify(s, UAC2_STREAM_EVENT_STOPPED);
    return ESP_OK;
}

void uac2_stream_on_device_gone(uac2_stream_handle_t s) {
    if (s == NULL) {
        return;
    }
    stream_lock(s);
    s->running = false;
    s->closing = true;
    stream_unlock(s);

    /* Stop the transfers of the endpoint that just went away. The library
     * retires them asynchronously, and the interface release and the device
     * close that follow need them to be gone. */
    stream_halt_endpoints(s);

    for (uint8_t i = 0; i < s->urb_count; i++) {
        xSemaphoreGive(s->sem);
    }

    stream_notify(s, UAC2_STREAM_EVENT_DISCONNECTED);
}

void uac2_stream_on_device_suspended(uac2_stream_handle_t s) {
    if (s == NULL) {
        return;
    }
    stream_lock(s);
    if (!s->running || s->closing) {
        stream_unlock(s);
        return;
    }

    s->suspended = true;
    s->running = false;
    stream_unlock(s);

    /* Retire the transfers here instead of letting every one of them fail
     * while the port stays suspended. They complete as cancelled, which the
     * completion callbacks already handle. */
    stream_halt_endpoints(s);

    /* Wake the application: acquire() now reports that the stream is not
     * running, and the application waits for the resume event. */
    for (uint8_t i = 0; i < s->urb_count; i++) {
        xSemaphoreGive(s->sem);
    }

    stream_notify(s, UAC2_STREAM_EVENT_SUSPENDED);
}

void uac2_stream_on_device_resumed(uac2_stream_handle_t s) {
    if (s == NULL) {
        return;
    }
    stream_lock(s);
    const bool restart = s->suspended && !s->closing;
    s->suspended = false;
    stream_unlock(s);

    if (!restart) {
        return;
    }

    const esp_err_t ret = uac2_stream_start_internal(s);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Unable to restart the stream after a resume: %s", esp_err_to_name(ret));
        return;
    }

    stream_notify(s, UAC2_STREAM_EVENT_RESUMED);
}

esp_err_t uac2_stream_alloc_urbs(uac2_stream_handle_t s) {
    if (s == NULL || s->urb_count == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t packet_bytes = s->period_bytes;
    if (packet_bytes == 0) {
        packet_bytes = (s->frames_per_packet + 1U) * s->frame_size;
    }

    size_t buffer_size = (size_t)packet_bytes * s->packets_per_urb;
    s->urbs = calloc(s->urb_count, sizeof(uac2_urb_t));
    if (s->urbs == NULL) {
        return ESP_ERR_NO_MEM;
    }

    for (uint8_t i = 0; i < s->urb_count; i++) {
        esp_err_t ret = usb_host_transfer_alloc(buffer_size, s->packets_per_urb, &s->urbs[i].xfer);
        if (ret != ESP_OK) {
            stream_free_urbs(s);
            return ESP_ERR_NO_MEM;
        }
        s->urbs[i].stream = s;
        s->urbs[i].index = i;
        s->urbs[i].state = UAC2_URB_FREE;
        s->urbs[i].xfer->device_handle = s->dev->dev_hdl;
        s->urbs[i].xfer->bEndpointAddress = s->ep_addr;
        s->urbs[i].xfer->callback = (s->dir == UAC2_DIR_TX) ? tx_transfer_done : rx_transfer_done;
        s->urbs[i].xfer->context = s;
        s->urbs[i].xfer->timeout_ms = 0;
    }

    s->params.buffer_bytes = (uint32_t)(buffer_size * s->urb_count);

    if (s->feedback_enabled) {
        esp_err_t ret = usb_host_transfer_alloc(8, 1, &s->fb_xfer);
        if (ret != ESP_OK) {
            stream_free_urbs(s);
            return ESP_ERR_NO_MEM;
        }
        s->fb_xfer->device_handle = s->dev->dev_hdl;
        s->fb_xfer->bEndpointAddress = s->alt_info.feedback_ep;
        s->fb_xfer->callback = feedback_transfer_done;
        s->fb_xfer->context = s;
        s->fb_xfer->num_bytes = 4;
        s->fb_xfer->isoc_packet_desc[0].num_bytes = 4;
        s->fb_xfer->timeout_ms = 0;
        s->params.buffer_bytes += 8;
    }
    return ESP_OK;
}

void uac2_stream_free_resources(uac2_stream_handle_t s) {
    if (s == NULL) {
        return;
    }
    stream_free_urbs(s);

    if (s->lock != NULL) {
        vSemaphoreDelete(s->lock);
        s->lock = NULL;
    }

    if (s->sem != NULL) {
        vSemaphoreDelete(s->sem);
        s->sem = NULL;
    }
}
