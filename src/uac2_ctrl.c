/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Class-specific control requests of UAC 2.0 (audio20.pdf section 5.2). All
 * requests are issued synchronously on the default endpoint under the device
 * mutex, so at most one control transfer is in flight per device.
 */

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/usb_host.h"
#include "uac2_priv.h"
#include "uac2_req.h"

static const char *TAG = "uac2_ctrl";

static void ctrl_transfer_done(usb_transfer_t *xfer) {
    uac2_ctrl_ctx_t *ctx = (uac2_ctrl_ctx_t *)xfer->context;
    if (ctx == NULL) {
        return;
    }

    ctx->completed = true;

    uac2_dev_handle_t dev = ctx->dev;
    if (dev == NULL) {
        return;
    }

    /* Only the transfer that the waiting request owns may wake it up; the
     * completion of a parked transfer belongs to nobody and must never be
     * mistaken for the answer to a later request. */
    if (dev->ctrl_xfer == xfer) {
        dev->ctrl_inflight = false;
        if (dev->ctrl_done != NULL) {
            xSemaphoreGive(dev->ctrl_done);
        }
    }
}

/* A transfer the device did not answer stays owned by the USB Host library until it
 * completes it; only then is the default endpoint free again. */
static bool ctrl_parked_finished(uac2_dev_handle_t dev) {
    for (uint8_t k = 0; k < dev->ctrl_lost_count; k++) {
        if (!dev->ctrl_lost_ctx[k].completed) {
            return false;
        }
    }
    return true;
}

bool uac2_ctrl_channel_idle(uac2_dev_handle_t dev) {
    if (dev == NULL) {
        return false;
    }
    if (dev->ctrl_inflight) {
        return false;
    }

    return ctrl_parked_finished(dev);
}

/* Issue one synchronous control transfer. For an IN request the data stage payload
 * receives the response; actual_len may be NULL. */
static esp_err_t ctrl_request(uac2_dev_handle_t dev, uint8_t bmRequestType, uint8_t bRequest,
                              uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                              uint8_t *data, uint16_t *actual_len, uint32_t timeout_ms) {
    if (dev == NULL || (wLength != 0 && data == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (actual_len != NULL) {
        *actual_len = 0;
    }
    if (dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(dev->lock, portMAX_DELAY);
    if (dev->ctrl_timeouts > 0) {
        /* The device did not answer the previous request: the default endpoint stays
         * blocked until the library retires that transfer and the stack cannot abort
         * a transfer on endpoint 0 (usbh.c rejects that address), so no new request
         * may be queued behind it. */
        if (!ctrl_parked_finished(dev)) {
            if (!dev->ctrl_waited) {
                /* One bounded wait: a device that answers late frees the pipe. */
                dev->ctrl_waited = true;
                for (int i = 0; i < UAC2_CTRL_RECOVER_WAIT_MS / 10 &&
                    !ctrl_parked_finished(dev); i++) {
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
            }
            if (!ctrl_parked_finished(dev)) {
                xSemaphoreGive(dev->lock);
                ESP_LOGW(TAG, "The control channel is blocked by the unanswered request "
                          "0x%02X; no further request is issued", dev->ctrl_last_request);
                return ESP_ERR_INVALID_STATE;
            }
        }
        /* The blocked transfer was retired: the pipe is free again. */
        dev->ctrl_timeouts = 0;
        dev->ctrl_waited = false;
        ESP_LOGI(TAG, "The control channel recovered after an unanswered request");
    }

    if (dev->ctrl_xfer == NULL) {
        size_t buf_size = USB_SETUP_PACKET_SIZE + 2U + 12U * CONFIG_UAC2_MAX_RATE_RANGES;
        if (buf_size < UAC2_CTRL_BUF_SIZE) {
            buf_size = UAC2_CTRL_BUF_SIZE;
        }
        esp_err_t ret = usb_host_transfer_alloc(buf_size, 0, &dev->ctrl_xfer);
        if (ret != ESP_OK) {
            xSemaphoreGive(dev->lock);
            ESP_LOGE(TAG, "Unable to allocate the control transfer: %s", esp_err_to_name(ret));
            return ESP_ERR_NO_MEM;
        }
        dev->ctrl_ctx.dev = dev;
        dev->ctrl_ctx.completed = false;
    }

    usb_transfer_t *xfer = dev->ctrl_xfer;
    const bool is_in = (bmRequestType & USB_BM_REQUEST_TYPE_DIR_IN) != 0;

    /* The IN data stage must be an integer multiple of the endpoint 0 packet size. */
    int data_stage = wLength;
    if (is_in && wLength != 0) {
        data_stage = usb_round_up_to_mps(wLength, dev->ep0_mps ? dev->ep0_mps : 8);
    }
    if ((size_t)(USB_SETUP_PACKET_SIZE + data_stage) > xfer->data_buffer_size) {
        xSemaphoreGive(dev->lock);
        return ESP_ERR_INVALID_SIZE;
    }

    usb_setup_packet_t *setup = (usb_setup_packet_t *)xfer->data_buffer;
    /* The request goes on the wire exactly as uac2_req.c composed it: in UAC 2.0 the
     * direction lives in bit 7 of bmRequestType only (audio20.pdf 5.2.2). Adding it to
     * bRequest as well yields a code no device knows and every request is answered
     * with a STALL. The UAC 1.0 builders carry it in bRequest themselves. */
    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = wLength;

    if (!is_in && wLength != 0) {
        memcpy(xfer->data_buffer + USB_SETUP_PACKET_SIZE, data, wLength);
    }

    xfer->device_handle = dev->dev_hdl;
    xfer->bEndpointAddress = 0;
    xfer->callback = ctrl_transfer_done;
    xfer->context = &dev->ctrl_ctx;
    xfer->timeout_ms = timeout_ms;
    xfer->num_bytes = USB_SETUP_PACKET_SIZE + data_stage;

    /* The completion of an abandoned transfer must not satisfy this request. */
    xSemaphoreTake(dev->ctrl_done, 0);
    esp_err_t ret = usb_host_transfer_submit_control(dev->client, xfer);
    if (ret != ESP_OK) {
        xSemaphoreGive(dev->lock);
        ESP_LOGE(TAG, "Control transfer submit failed: %s", esp_err_to_name(ret));
        return ret;
    }

    dev->ctrl_inflight = true;
    if (xSemaphoreTake(dev->ctrl_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        ESP_LOGE(TAG, "Control transfer timed out (req 0x%02X, val 0x%04X)", bRequest, wValue);
        /*
         * The device did not answer. EP0 is owned by the USB Host library:
         * usb_host_endpoint_halt()/_flush()/_clear() reject endpoint address 0 by
         * design (usbh.c, check_ep_addr()) and the library already dequeues the URB
         * and clears the pipe when a control transfer ends in an error. The transfer
         * therefore stays allocated (freeing it while the library still owns it would
         * be a use-after-free) and cannot be reused (the library refuses a transfer
         * that is still in flight, ESP_ERR_NOT_FINISHED). It is parked and the next
         * request uses a fresh one, so one unanswered request no longer takes the
         * whole control channel of the device down.
         */
        dev->ctrl_timeouts++;
        dev->ctrl_last_request = bRequest;
        dev->ctrl_waited = false;
        if (dev->ctrl_lost_count < UAC2_CTRL_MAX_LOST) {
            uac2_ctrl_ctx_t *slot = &dev->ctrl_lost_ctx[dev->ctrl_lost_count];
            slot->dev = dev;
            slot->completed = false;
            dev->ctrl_lost[dev->ctrl_lost_count] = xfer;
            dev->ctrl_lost_count++;
            xfer->context = slot;    /* the completion belongs to the parked slot now */
            dev->ctrl_xfer = NULL;
            dev->ctrl_inflight = false;
        }
        xSemaphoreGive(dev->lock);
        return ESP_ERR_TIMEOUT;
    }

    if (xfer->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGD(TAG, "Control transfer status %d (req 0x%02X, val 0x%04X)",
                 xfer->status, bRequest, wValue);
        xSemaphoreGive(dev->lock);
        return (xfer->status == USB_TRANSFER_STATUS_STALL) ? ESP_ERR_NOT_SUPPORTED
                                                          : ESP_ERR_INVALID_RESPONSE;
    }

    int returned = xfer->actual_num_bytes - (int)USB_SETUP_PACKET_SIZE;
    if (returned < 0) {
        returned = 0;
    }
    if (returned > (int)wLength) {
        returned = wLength;
    }

    if (is_in && returned > 0) {
        memcpy(data, xfer->data_buffer + USB_SETUP_PACKET_SIZE, (size_t)returned);
    }

    if (actual_len != NULL) {
        *actual_len = (uint16_t)returned;
    }
    xSemaphoreGive(dev->lock);
    return ESP_OK;
}

/* Issue a request, retrying while the device answers with an error: some devices NAK
 * or STALL a control request right after a bus event (reset, resume, alternate
 * setting change). */
static esp_err_t ctrl_request_retry(uac2_dev_handle_t dev, uint8_t bmRequestType, uint8_t bRequest,
                                    uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                                    uint8_t *data, uint16_t *actual_len) {
    esp_err_t ret = ESP_FAIL;

    for (int attempt = 1; attempt <= UAC2_CTRL_RETRIES; attempt++) {
        ret = ctrl_request(dev, bmRequestType, bRequest, wValue, wIndex, wLength, data, actual_len,
                           UAC2_CTRL_TIMEOUT_MS);
        if (ret == ESP_OK || ret == ESP_ERR_NOT_SUPPORTED || ret == ESP_ERR_INVALID_STATE) {
            return ret;
        }

        if (attempt < UAC2_CTRL_RETRIES) {
            ESP_LOGD(TAG, "Request 0x%02X failed (%s), attempt %d/%d", bRequest,
                     esp_err_to_name(ret), attempt, UAC2_CTRL_RETRIES);
            vTaskDelay(pdMS_TO_TICKS(UAC2_CTRL_RETRY_DELAY_MS));
        }
    }
    return ret;
}

/* Submit a request composed by uac2_req.c, which keeps the wire format of every
 * request testable on the host; this function only moves the bytes. */
static esp_err_t ctrl_submit(uac2_dev_handle_t dev, const uac2_setup_t *req, uint8_t *data,
                             uint16_t *actual_len) {
    return ctrl_request(dev, req->bmRequestType, req->bRequest, req->wValue, req->wIndex,
                        req->wLength, data, actual_len, UAC2_CTRL_TIMEOUT_MS);
}

static esp_err_t ctrl_submit_retry(uac2_dev_handle_t dev, const uac2_setup_t *req, uint8_t *data,
                                   uint16_t *actual_len) {
    return ctrl_request_retry(dev, req->bmRequestType, req->bRequest, req->wValue, req->wIndex,
                              req->wLength, data, actual_len);
}

esp_err_t uac2_ctrl_set_interface(uac2_dev_handle_t dev, uint8_t iface, uint8_t alt) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uac2_setup_t req;
    uac2_req_set_interface(iface, alt, &req);
    return ctrl_submit_retry(dev, &req, NULL, NULL);
}

esp_err_t uac2_ctrl_get_clock_rate(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                   uint32_t *rate) {
    if (dev == NULL || rate == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_clock_rate_get(ac_iface, clock_id, &req);
    uint8_t buf[4] = {0};
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }

    if (len != sizeof(buf)) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *rate = uac2_req_get_u32(buf);
    return ESP_OK;
}

esp_err_t uac2_ctrl_set_clock_rate(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                   uint32_t rate) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uac2_setup_t req;
    uac2_req_clock_rate_set(ac_iface, clock_id, &req);
    uint8_t buf[4];
    uac2_req_put_u32(buf, rate);
    return ctrl_submit_retry(dev, &req, buf, NULL);
}

esp_err_t uac2_ctrl_get_clock_valid(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                    bool *valid) {
    if (dev == NULL || valid == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_clock_valid_get(ac_iface, clock_id, &req);
    uint8_t buf = 0;
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, &buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }

    if (len < 1) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *valid = (buf != 0);
    return ESP_OK;
}

esp_err_t uac2_ctrl_get_clock_ranges(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                     uac2_rate_range_t *ranges, uint16_t max_ranges,
                                     uint16_t *num_ranges, bool *truncated) {
    if (dev == NULL || ranges == NULL || num_ranges == NULL || max_ranges == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *num_ranges = 0;
    if (truncated != NULL) {
        *truncated = false;
    }

    /* Step 1: read the number of sub-ranges (Layout 3 parameter block). */
    uac2_setup_t req;
    uac2_req_clock_rate_range(ac_iface, clock_id, 2, &req);
    uint8_t head[2] = {0};
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, head, &len);
    if (ret != ESP_OK) {
        return ret;
    }
    if (len < 2) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint16_t reported = (uint16_t)head[0] | ((uint16_t)head[1] << 8);

    /* continuous range without sub-ranges */
    if (reported == 0) {
        return ESP_OK;
    }

    uint16_t keep = reported;
    if (keep > max_ranges) {
        keep = max_ranges;
        if (truncated != NULL) {
            *truncated = true;
        }
    }

    /* Step 2: read the sub-ranges. The control endpoint transfer buffer is sized for
     * CONFIG_UAC2_MAX_RATE_RANGES entries, so the request fits into a stack buffer
     * and needs no heap allocation. */

    uint8_t buf[2 + 12 * CONFIG_UAC2_MAX_RATE_RANGES];
    const size_t capacity = sizeof(buf);
    size_t need = 2U + 12U * (size_t)keep;
    if (need > capacity) {
        keep = (uint16_t)((capacity - 2U) / 12U);
        need = 2U + 12U * (size_t)keep;
        if (truncated != NULL) {
            *truncated = true;
        }
    }

    len = 0;
    uac2_req_clock_rate_range(ac_iface, clock_id, (uint16_t)need, &req);
    ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }
    if (len < 2) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint16_t got = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
    if (got < keep) {
        keep = got;
    }

    uint16_t available = (uint16_t)((len - 2U) / 12U);
    if (keep > available) {
        keep = available;
        if (truncated != NULL) {
            *truncated = true;
        }
    }

    for (uint16_t i = 0; i < keep; i++) {
        const uint8_t *p = buf + 2U + 12U * (size_t)i;
        ranges[i].min = uac2_req_get_u32(p);
        ranges[i].max = uac2_req_get_u32(p + 4);
        ranges[i].res = uac2_req_get_u32(p + 8);
    }

    *num_ranges = keep;
    return ESP_OK;
}

esp_err_t uac2_ctrl_get_feature_u8(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                   uint8_t control, uint8_t channel, uint8_t *value) {
    if (dev == NULL || value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_feature_cur(ac_iface, unit_id, control, channel, false, 1, &req);
    uint8_t buf = 0;
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, &buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }

    if (len < 1) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *value = buf;
    return ESP_OK;
}

esp_err_t uac2_ctrl_set_feature_u8(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                   uint8_t control, uint8_t channel, uint8_t value) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uac2_setup_t req;
    uac2_req_feature_cur(ac_iface, unit_id, control, channel, true, 1, &req);
    uint8_t payload = value;
    return ctrl_submit_retry(dev, &req, &payload, NULL);
}

esp_err_t uac2_ctrl_get_feature_s16(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                    uint8_t control, uint8_t channel, int16_t *value) {
    if (dev == NULL || value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_feature_cur(ac_iface, unit_id, control, channel, false, 2, &req);
    uint8_t buf[2] = {0};
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }

    if (len < 2) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *value = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    return ESP_OK;
}

esp_err_t uac2_ctrl_set_feature_s16(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                    uint8_t control, uint8_t channel, int16_t value) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uac2_setup_t req;
    uac2_req_feature_cur(ac_iface, unit_id, control, channel, true, 2, &req);
    uint8_t buf[2];
    buf[0] = (uint8_t)((uint16_t)value & 0xFF);
    buf[1] = (uint8_t)((uint16_t)value >> 8);
    return ctrl_submit_retry(dev, &req, buf, NULL);
}

esp_err_t uac2_ctrl_get_feature_s16_range(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                          uint8_t control, uint8_t channel,
                                          int16_t *min, int16_t *max, int16_t *res) {
    if (dev == NULL || min == NULL || max == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_feature_range(ac_iface, unit_id, control, channel, 2, &req);
    uint8_t head[2] = {0};
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, head, &len);
    if (ret != ESP_OK) {
        return ret;
    }
    if (len < 2) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint16_t count = (uint16_t)head[0] | ((uint16_t)head[1] << 8);
    if (count == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (count > 4) {
        count = 4;
    }

    uint8_t buf[2 + 6 * 4];
    len = 0;
    uac2_req_feature_range(ac_iface, unit_id, control, channel, (uint16_t)(2U + 6U * count), &req);
    ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }
    if (len < 2U + 6U) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint16_t got = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
    if (got < count) {
        count = got;
    }
    if (count == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* Report the widest sub-range: the master volume of a device is normally described
     * by a single sub-range, but multi-range devices exist. */
    int16_t lo = INT16_MAX;
    int16_t hi = INT16_MIN;
    int16_t resolution = 0;
    for (uint16_t i = 0; i < count; i++) {
        const uint8_t *p = buf + 2U + 6U * (size_t)i;
        int16_t smin = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
        int16_t smax = (int16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
        int16_t sres = (int16_t)((uint16_t)p[4] | ((uint16_t)p[5] << 8));
        if (smin < lo) {
            lo = smin;
        }
        if (smax > hi) {
            hi = smax;
        }
        if (i == 0) {
            resolution = sres;
        }
    }

    if (lo > hi) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *min = lo;
    *max = hi;
    if (res != NULL) {
        *res = resolution;
    }
    return ESP_OK;
}

esp_err_t uac2_ctrl_get_valid_alt_settings(uac2_dev_handle_t dev, uint8_t iface, uint64_t *bitmap) {
    if (dev == NULL || bitmap == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *bitmap = 0;

    /* The parameter block is one size byte followed by that many bitmap bytes
     * (audio20.pdf, Table 5-14), so the host asks for the size first and then for
     * the whole block, like the clock and Feature Unit range requests. */
    uint8_t head = 0;
    uint16_t len = 0;
    uac2_setup_t req;
    uac2_req_valid_alt_settings(iface, 1, &req);
    esp_err_t ret = ctrl_submit(dev, &req, &head, &len);
    if (ret != ESP_OK) {
        return ret;
    }
    if (len < 1) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    const uint8_t size = head;

    /* the device reports no valid alternate setting */
    if (size == 0) {
        return ESP_OK;
    }

    /* the bitmap does not fit into 64 bits */
    if (size > 8) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint8_t buf[1 + 8] = {0};
    len = 0;
    uac2_req_valid_alt_settings(iface, (uint16_t)(1U + size), &req);
    ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }
    if (len < (uint16_t)(1U + size)) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint64_t value = 0;
    for (uint8_t i = 0; i < size; i++) {
        value |= (uint64_t)buf[1 + i] << (8U * i);
    }

    *bitmap = value;
    return ESP_OK;
}

esp_err_t uac2_ctrl_get_ep_pitch(uac2_dev_handle_t dev, uint8_t ep_addr, bool *enabled) {
    if (dev == NULL || enabled == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_ep_pitch_get(ep_addr, &req);
    uint8_t buf = 0;
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, &buf, &len);
    if (ret != ESP_OK) {
        return ret;
    }

    if (len < 1) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *enabled = (buf != 0);
    return ESP_OK;
}

#if !CONFIG_UAC2_DISABLE_UAC1

/*
 * UAC 1.0 has no clock entity: the sampling frequency belongs to the streaming
 * endpoint and is set with an endpoint-recipient request carrying a 3-byte
 * tSamFreq value. The high byte of wIndex holds the interface number, but a
 * number of devices (and the espressif UAC 1.0 driver) build wIndex from the
 * endpoint address alone, so a device that rejects the spec form is retried
 * with the bare address before the failure is reported.
 */

esp_err_t uac2_ctrl_v1_set_ep_rate(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                   uint32_t rate) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buf[UAC2_SAM_FREQ_BYTES];
    uac2_req_put_u24(buf, rate);
    uac2_setup_t req;
    uac2_req_v1_ep_rate(iface, ep_addr, true, true, &req);
    esp_err_t ret = ctrl_submit_retry(dev, &req, buf, NULL);
    if (ret == ESP_OK) {
        return ESP_OK;
    }

    /* Fall back to the form that only carries the endpoint address. */
    uac2_req_v1_ep_rate(iface, ep_addr, true, false, &req);
    if (ctrl_submit_retry(dev, &req, buf, NULL) == ESP_OK) {
        ESP_LOGD(TAG, "Endpoint 0x%02X accepts a frequency request without the interface index",
                 ep_addr);
        return ESP_OK;
    }
    return ret;
}

esp_err_t uac2_ctrl_v1_get_ep_rate(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                   uint32_t *rate) {
    if (dev == NULL || rate == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uac2_setup_t req;
    uac2_req_v1_ep_rate(iface, ep_addr, false, true, &req);
    uint8_t buf[UAC2_SAM_FREQ_BYTES] = {0};
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        len = 0;
        uac2_req_v1_ep_rate(iface, ep_addr, false, false, &req);
        ret = ctrl_submit(dev, &req, buf, &len);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    if (len < UAC2_SAM_FREQ_BYTES) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *rate = uac2_req_get_u24(buf);
    return ESP_OK;
}

/* Read one 3-byte tSamFreq attribute of a UAC 1.0 endpoint. */
static esp_err_t v1_ep_rate_attribute(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                      uint8_t request, uint32_t *value) {

    uac2_setup_t req;
    uac2_req_v1_ep_rate_attribute(iface, ep_addr, request, true, &req);
    uint8_t buf[UAC2_SAM_FREQ_BYTES] = {0};
    uint16_t len = 0;
    esp_err_t ret = ctrl_submit(dev, &req, buf, &len);
    if (ret != ESP_OK) {
        len = 0;
        uac2_req_v1_ep_rate_attribute(iface, ep_addr, request, false, &req);
        ret = ctrl_submit(dev, &req, buf, &len);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    if (len < UAC2_SAM_FREQ_BYTES) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *value = uac2_req_get_u24(buf);
    return ESP_OK;
}

esp_err_t uac2_ctrl_v1_get_ep_rate_range(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                         uac2_rate_range_t *range) {
    if (dev == NULL || range == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t lo = 0;
    uint32_t hi = 0;
    esp_err_t ret = v1_ep_rate_attribute(dev, iface, ep_addr, UAC2_REQ_MIN, &lo);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = v1_ep_rate_attribute(dev, iface, ep_addr, UAC2_REQ_MAX, &hi);
    if (ret != ESP_OK) {
        return ret;
    }

    if (lo == 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (hi < lo) {
        ESP_LOGW(TAG, "Endpoint 0x%02X reports an inverted rate range %" PRIu32 "..%" PRIu32,
                 ep_addr, lo, hi);
        hi = lo;
    }

    /* GET_RES is optional; a device that rejects it has discrete steps. */
    uint32_t res = 0;
    if (v1_ep_rate_attribute(dev, iface, ep_addr, UAC2_REQ_RES, &res) != ESP_OK) {
        res = 0;
    }

    range->min = lo;
    range->max = hi;
    range->res = res;
    return ESP_OK;
}

#endif /* !CONFIG_UAC2_DISABLE_UAC1 */
