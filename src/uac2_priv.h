/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Internal definitions of the UAC 2.0 host driver. Not part of the public API.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <sys/queue.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "usb/usb_host.h"
#include "usb/uac2_host.h"
#include "usb/uac2_types.h"

/* The pacing module has no dependency beyond the ESP error codes, so it can be
 * unit tested on a host. It is included first because a stream embeds its state. */
#include "uac2_pacing.h"

/* The descriptor model is likewise ESP free and unit tested on a host. */
#include "uac2_desc.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Time a synchronous control request may take. */
#define UAC2_CTRL_TIMEOUT_MS            (CONFIG_UAC2_CTRL_TIMEOUT_MS)
/** Number of SET_INTERFACE / clock retries for devices that NAK right after a bus event. */
#define UAC2_CTRL_RETRIES               (CONFIG_UAC2_CTRL_RETRIES)
/** Delay between retries. */
#define UAC2_CTRL_RETRY_DELAY_MS        (20)
/** Default number of isochronous transfers kept in flight. */
#define UAC2_DEFAULT_NUM_URBS           (CONFIG_UAC2_NUM_URBS)
/** Default number of service periods per transfer, 0 derives it from UAC2_BUFFER_MS. */
#define UAC2_DEFAULT_PACKETS_PER_URB    (CONFIG_UAC2_PACKETS_PER_URB)
/** Target isochronous buffering time in milliseconds. */
#define UAC2_BUFFER_MS                  (CONFIG_UAC2_BUFFER_MS)
/* Hardware limit of the DWC controller: the periodic transfer descriptor list has
 * 64 slots, 3 reserved for scheduling margin, so a transfer covers at most 61 periods. */
#define UAC2_MAX_PACKETS_PER_URB        (UAC2_ISOC_DESCRIPTOR_LIST)
/* Attempts and delay of the disconnect cleanup. The library retires the transfers
 * of a removed device asynchronously, so the interface release and the device close
 * race that retirement and have to be retried. */
#define UAC2_CLOSE_RETRIES              (3)
#define UAC2_CLOSE_RETRY_DELAY_MS       (20)
/** Control transfer data stage buffer, must be >= the largest class request used. */
#define UAC2_CTRL_BUF_SIZE              (64)
/* Number of control transfers that may be parked after a timeout. Each belongs to
 * the USB Host library until it completes, so they are kept until the device is freed. */
#define UAC2_CTRL_MAX_LOST               (3)
/* How long a request waits for the USB Host library to retire a transfer that the device did
 * not answer, before the control channel of the device is declared blocked. The library has
 * no timeout of its own, so a silent device blocks the default endpoint until it is reset. */
#ifndef CONFIG_UAC2_CTRL_RECOVER_WAIT_MS
#define CONFIG_UAC2_CTRL_RECOVER_WAIT_MS  (1000)
#endif
#define UAC2_CTRL_RECOVER_WAIT_MS         CONFIG_UAC2_CTRL_RECOVER_WAIT_MS

/* The descriptor model lives in uac2_desc.h, which has no ESP-IDF dependency and
 * is unit tested on a host. The device below holds a copy of it. */

/** Parsed AudioStreaming alternate setting, with the public description. */
typedef struct {
    uac2_alt_info_t info;
    bool     has_as_general;     /*!< An AS_GENERAL descriptor was present */
    bool     has_format_desc;    /*!< A FORMAT_TYPE descriptor was present */
    bool     has_cs_ep;          /*!< A class-specific endpoint descriptor was present */
    uint8_t  ep_addr;
    uint8_t  ep_attributes;      /*!< bmAttributes of the data endpoint */
    uint16_t ep_wmax;            /*!< Raw wMaxPacketSize including the multiplier bits */
} uac2_alt_t;

/** Parsed AudioStreaming interface, with the public description. */
typedef struct {
    uac2_stream_info_t info;
    uint8_t    num_alts;         /*!< Valid entries in alts[] */
    uac2_alt_t alts[UAC2_MAX_ALTS];
} uac2_stream_desc_t;

/**
 * @brief Context of one control transfer.
 * An abandoned transfer must never satisfy a later request, so every transfer carries
 * its own context: the callback only wakes the waiting request while it owns it.
 */
typedef struct {
    struct uac2_dev_s *dev;
    volatile bool completed;    /*!< The library finished this transfer */
} uac2_ctrl_ctx_t;

/** Per physical USB device. */
struct uac2_dev_s {
    SLIST_ENTRY(uac2_dev_s) entry;
    usb_device_handle_t dev_hdl;
    usb_host_client_handle_t client;
    bool     opened;             /*!< USB device is open and the interface set is claimed */
    uac2_device_info_t info;
    uac2_ac_iface_t   ac;
    uint8_t           num_streams;
    uac2_stream_desc_t streams[UAC2_MAX_STREAMS];
    usb_transfer_t   *ctrl_xfer; /*!< Transfer used by the next request */
    uac2_ctrl_ctx_t  ctrl_ctx;  /*!< Context of ctrl_xfer */
    usb_transfer_t   *ctrl_lost[UAC2_CTRL_MAX_LOST]; /*!< Transfers parked after a timeout */
    uac2_ctrl_ctx_t  ctrl_lost_ctx[UAC2_CTRL_MAX_LOST]; /*!< Contexts of the parked transfers */
    uint8_t           ctrl_lost_count;      /*!< Number of parked transfers */
    SemaphoreHandle_t ctrl_done; /*!< Signalled by the control transfer callback */
    SemaphoreHandle_t lock;      /*!< Serializes control requests and state changes */
    volatile bool     ctrl_inflight; /*!< The library still owns ctrl_xfer */
    uint8_t           ctrl_timeouts; /*!< Requests the device did not answer */
    bool              ctrl_waited;   /*!< The bounded wait after a timeout was used up */
    uint8_t           ctrl_last_request; /*!< Code of the request that was not answered */
    uint8_t           ep0_mps;   /*!< bMaxPacketSize0 of the device */
    uint8_t           num_open_streams;
    bool              gone;      /*!< Device was removed, waiting for the user to close */
    bool              is_v1;     /*!< The function follows UAC 1.0 descriptors */
    void             *ac_desc;   /*!< Copy of the class-specific AC descriptor chain */
    uint16_t          ac_desc_len;
};

/** State of an isochronous transfer used by a stream. */
typedef enum {
    UAC2_URB_FREE = 0,     /*!< Owned by the driver, may be filled */
    UAC2_URB_QUEUED,       /*!< Acquired by the application, not submitted yet */
    UAC2_URB_INFLIGHT,     /*!< Submitted to the USB Host library */
    UAC2_URB_DONE,         /*!< Completed, holds received data (RX only) */
} uac2_urb_state_t;

/** One isochronous transfer of a stream. */
typedef struct {
    usb_transfer_t *xfer;
    struct uac2_stream_s *stream;
    volatile uint8_t state;    /*!< uac2_urb_state_t */
    uint8_t  index;            /*!< Index in the stream's urb array */
    uint32_t frames;           /*!< Audio frames carried by this transfer */
    size_t   offset;           /*!< Byte offset of the payload inside xfer->data_buffer */
    uint32_t packet_bytes[UAC2_MAX_PACKETS_PER_URB]; /*!< Per service period payload size */
} uac2_urb_t;

/** One opened AudioStreaming interface. */
struct uac2_stream_s {
    SLIST_ENTRY(uac2_stream_s) entry;
    uac2_dev_handle_t dev;
    uac2_dir_t dir;
    bool     claimed;           /*!< usb_host_interface_claim() succeeded for `alt` */
    bool     running;           /*!< Transfers are being submitted */
    bool     suspended;         /*!< The port was suspended; transfers restart on resume */
    bool     alt_active;        /*!< SET_INTERFACE(alt) was issued */
    bool     closing;
    uac2_stream_config_t cfg;
    uac2_stream_params_t params;
    uint8_t  alt_index;         /*!< Index into dev->streams[].alts[] */
    uac2_alt_info_t alt_info;
    uint8_t  ep_addr;
    bool     clock_writable;     /*!< The clock source accepts SET CUR */
    uint8_t  num_urbs;
    uint8_t  packets_per_urb;
    uint8_t  urb_count;         /*!< Number of allocated URBs */
    uac2_urb_t *urbs;
    uac2_pacing_t pacing;       /*!< Packet pacing generator */
    uint32_t frame_size;        /*!< Bytes per audio frame */
    uint32_t frames_per_packet; /*!< Nominal audio frames per service period */
    uint32_t periods_per_second;/*!< Service periods per second of this endpoint */
    uint32_t period_bytes;      /*!< Byte budget of one service period */
    int64_t  start_us;          /*!< esp_timer_get_time() when the stream was started */
    uint32_t scheduled_at_start;/*!< periods_scheduled when the stream was started */
    bool     layout_warned;     /*!< The per-period clamp has already been reported */

    /* Explicit feedback */
    bool     feedback_enabled;
    uint8_t  feedback_ep;
    usb_transfer_t *fb_xfer;
    uint32_t fb_freq;           /*!< 16.16 samples per service period, last accepted value */
    uint32_t fb_nominal;        /*!< 16.16 nominal samples per service period */
    int8_t   fb_shift;          /*!< Auto detected feedback format shift */
    SemaphoreHandle_t lock;     /*!< Protects pacing and the URB state machine */
    SemaphoreHandle_t sem;      /*!< Counts free (TX) / done (RX) URBs */
    uac2_stream_stats_t stats;
    uac2_stream_event_cb_t cb;
    void    *cb_arg;
};

/** Driver global state. */
typedef struct {
    bool     installed;
    bool     task_started;
    volatile bool stop_task;
    volatile bool stop_dispatch;
    bool     common_handling;
    usb_host_client_handle_t client;
    uac2_host_event_cb_t cb;
    void    *cb_arg;
    TaskHandle_t task;
    TaskHandle_t dispatch_task;
    QueueHandle_t evt_q;
    SemaphoreHandle_t task_done;
    SemaphoreHandle_t dispatch_done;
    SLIST_HEAD(, uac2_dev_s) devs;
    SLIST_HEAD(, uac2_stream_s) streams;
    portMUX_TYPE spin;

    /* The session describes the device the application talks to. It lives in the
     * driver, not in the device object: an unplugged device is closed and freed. */
    bool              playback_allowed;
    bool              session_valid;
    bool              session_attached;
    uac2_dev_handle_t session_dev;
    uint8_t           session_addr;
    uint8_t           session_port;
    uint16_t          session_vid;
    uint16_t          session_pid;
    char              session_serial[UAC2_STR_MAX_LEN];
    uint32_t          session_flags;
    uint32_t          session_attach_flags;
    uint32_t          session_attach_count;
    uint32_t          session_disconnect_count;
    uint32_t          session_reconnect_count;
} uac2_driver_t;

/**
 * @brief Parse the active configuration descriptor of an opened USB device.
 * It only looks at the cached descriptors and issues no transfers. The AudioControl
 * descriptor chain is copied into the device object, because the library owns the cache.
 *
 * @return ESP_OK, ESP_ERR_NOT_SUPPORTED (with *reason set), ESP_ERR_INVALID_STATE
 *         on malformed descriptors.
 */
esp_err_t uac2_parse_device(uac2_dev_handle_t dev, uac2_unsupported_reason_t *reason);

/** @brief Allocate the isochronous transfers of a stream. */
esp_err_t uac2_stream_alloc_urbs(uac2_stream_handle_t s);
/** @brief Free every resource owned by a stream (transfers and semaphores). */
void uac2_stream_free_resources(uac2_stream_handle_t s);
/** @brief Start the transfers of a stream. */
esp_err_t uac2_stream_start_internal(uac2_stream_handle_t s);
/** @brief Stop the transfers of a stream and return the interface to alternate setting 0. */
esp_err_t uac2_stream_stop_internal(uac2_stream_handle_t s);
/** @brief Wake up everybody blocked on the stream because the device is gone. */
void uac2_stream_on_device_gone(uac2_stream_handle_t s);
/** @brief Retire the transfers of a stream because its port was suspended. */
void uac2_stream_on_device_suspended(uac2_stream_handle_t s);
/** @brief Restart the transfers of a stream whose port was resumed. */
void uac2_stream_on_device_resumed(uac2_stream_handle_t s);

/** @brief Standard SET_INTERFACE request with retries. */
esp_err_t uac2_ctrl_set_interface(uac2_dev_handle_t dev, uint8_t iface, uint8_t alt);
/**
 * @brief Tell whether the USB Host library owns a control transfer of the device.
 * A device that did not answer a class request keeps that transfer: the stack has
 * no way to abort a transfer on the default endpoint, so it stays in flight until
 * the device is reset. The library refuses to close a device that still owns one,
 * so a blocked control channel cannot be closed.
 */
bool uac2_ctrl_channel_idle(uac2_dev_handle_t dev);

/** @brief GET CUR of CS_SAM_FREQ_CONTROL (audio20.pdf 5.2.5.1.1). */
esp_err_t uac2_ctrl_get_clock_rate(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                   uint32_t *rate);
/** @brief SET CUR of CS_SAM_FREQ_CONTROL. */
esp_err_t uac2_ctrl_set_clock_rate(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                   uint32_t rate);
/** @brief GET CUR of CS_CLOCK_VALID_CONTROL (audio20.pdf 5.2.5.1.2). */
esp_err_t uac2_ctrl_get_clock_valid(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                    bool *valid);
/** @brief GET RANGE of CS_SAM_FREQ_CONTROL (Layout 3 parameter block). */
esp_err_t uac2_ctrl_get_clock_ranges(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t clock_id,
                                     uac2_rate_range_t *ranges, uint16_t max_ranges,
                                     uint16_t *num_ranges, bool *truncated);
/** @brief GET CUR of a 1-byte Feature Unit control (Layout 1). */
esp_err_t uac2_ctrl_get_feature_u8(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                   uint8_t control, uint8_t channel, uint8_t *value);
/** @brief SET CUR of a 1-byte Feature Unit control (Layout 1). */
esp_err_t uac2_ctrl_set_feature_u8(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                   uint8_t control, uint8_t channel, uint8_t value);
/** @brief GET CUR of a 2-byte Feature Unit control (Layout 2). */
esp_err_t uac2_ctrl_get_feature_s16(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                    uint8_t control, uint8_t channel, int16_t *value);
/** @brief SET CUR of a 2-byte Feature Unit control (Layout 2). */
esp_err_t uac2_ctrl_set_feature_s16(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                    uint8_t control, uint8_t channel, int16_t value);
/** @brief GET RANGE of a 2-byte Feature Unit control (Layout 2). */
esp_err_t uac2_ctrl_get_feature_s16_range(uac2_dev_handle_t dev, uint8_t ac_iface, uint8_t unit_id,
                                          uint8_t control, uint8_t channel,
                                          int16_t *min, int16_t *max, int16_t *res);
/** @brief GET CUR of AS_VAL_ALT_SETTINGS_CONTROL (audio20.pdf 5.2.6.1.2). */
esp_err_t uac2_ctrl_get_valid_alt_settings(uac2_dev_handle_t dev, uint8_t iface, uint64_t *bitmap);

/** @brief GET CUR of EP_PITCH_CONTROL (audio20.pdf Table A-38). */
esp_err_t uac2_ctrl_get_ep_pitch(uac2_dev_handle_t dev, uint8_t ep_addr, bool *enabled);

#if !CONFIG_UAC2_DISABLE_UAC1
esp_err_t uac2_ctrl_v1_set_ep_rate(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                   uint32_t rate);
esp_err_t uac2_ctrl_v1_get_ep_rate(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                   uint32_t *rate);
esp_err_t uac2_ctrl_v1_get_ep_rate_range(uac2_dev_handle_t dev, uint8_t iface, uint8_t ep_addr,
                                         uac2_rate_range_t *range);
#endif

#ifdef __cplusplus
}
#endif
