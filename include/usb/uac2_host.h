/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * USB Audio Class 2.0 host class driver for the ESP32-S31 USB-OTG peripheral.
 *
 * Built on top of the ESP-IDF USB Host Library (espressif/usb). The driver
 * enumerates UAC 2.0 devices attached to the OTG port, reports the device
 * model, negotiates the sampling frequency through the AudioControl clock
 * entities and streams digital audio over isochronous endpoints.
 *
 * The driver has no board dependency: every ESP32-S31 carries the same single
 * USB-OTG controller and PHY, and no GPIO or pin assignment is involved.
 *
 * Design goals:
 *   - Zero-copy streaming: the application fills the DMA buffers directly, so
 *     there is no ring buffer and no per-sample copy on the hot path.
 *   - No background task is required (optional), so the driver adds no stack.
 *   - Only the buffers that are really needed are allocated; endpoint maximum
 *     packet sizes are used to size the transfers, not to pre-allocate the
 *     worst case.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "usb/usb_types_stack.h"
#include "usb/uac2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------- Limits ---------------------------------------- */

/* The Kconfig symbols only exist inside ESP-IDF; the fallbacks keep this header
 * usable in a host build, which is what the native test suite does. */
#ifndef CONFIG_UAC2_MAX_STREAMS
#define CONFIG_UAC2_MAX_STREAMS        (4)
#endif
#ifndef CONFIG_UAC2_MAX_ALTS
#define CONFIG_UAC2_MAX_ALTS           (6)
#endif
#ifndef CONFIG_UAC2_MAX_RATE_RANGES
#define CONFIG_UAC2_MAX_RATE_RANGES    (8)
#endif

/** Maximum length in bytes, including the terminating NUL, of a device string. */
#define UAC2_STR_MAX_LEN             (64)

/** Maximum number of AudioStreaming interfaces reported per device. */
#define UAC2_MAX_STREAMS             (CONFIG_UAC2_MAX_STREAMS)

/** Maximum number of alternate settings reported per AudioStreaming interface. */
#define UAC2_MAX_ALTS                (CONFIG_UAC2_MAX_ALTS)

/** Maximum number of sampling frequency sub-ranges kept per clock source. */
#define UAC2_MAX_RATE_RANGES         (CONFIG_UAC2_MAX_RATE_RANGES)

/** Maximum number of audio channels accepted by a stream. */
#define UAC2_MAX_CHANNELS            (32)

/* ------------------------------- Handles --------------------------------------- */

/** @brief Handle to an attached UAC 2.0 device, one per physical USB device. */
typedef struct uac2_dev_s *uac2_dev_handle_t;

/** @brief Handle to an opened AudioStreaming interface, one per stream direction. */
typedef struct uac2_stream_s *uac2_stream_handle_t;

/* ------------------------------- Events ---------------------------------------- */

/**
 * @brief Driver level events, delivered to uac2_host_config_t::callback.
 *
 * The values never change and a new event is appended at the end, so an
 * application may store them and compare them against a number.
 */
typedef enum {
    UAC2_HOST_EVENT_DEVICE_CONNECTED = 0,  /*!< A UAC 2.0 device was enumerated */
    UAC2_HOST_EVENT_DEVICE_DISCONNECTED,   /*!< A previously reported device is gone */
    UAC2_HOST_EVENT_DEVICE_UNSUPPORTED,    /*!< An audio device was found but is not usable */
    UAC2_HOST_EVENT_DEVICE_SUSPENDED,      /*!< The port was suspended, its streams stopped */
    UAC2_HOST_EVENT_DEVICE_RESUMED,        /*!< The port was resumed and the streams restarted */
    UAC2_HOST_EVENT_DEVICE_RECONNECTED,    /*!< A device that was seen before came back */
} uac2_host_event_t;

/** @brief Stream level events, delivered to uac2_stream_config_t::callback. */
typedef enum {
    UAC2_STREAM_EVENT_STARTED = 0,     /*!< Streaming is running */
    UAC2_STREAM_EVENT_STOPPED,         /*!< Streaming stopped (requested or device gone) */
    UAC2_STREAM_EVENT_UNDERRUN,        /*!< No audio data was available, silence was sent */
    UAC2_STREAM_EVENT_TRANSFER_ERROR,  /*!< An isochronous transfer failed */
    UAC2_STREAM_EVENT_FEEDBACK_LOST,   /*!< Explicit feedback is no longer trustworthy */
    UAC2_STREAM_EVENT_DISCONNECTED,    /*!< The owning device was removed */
    UAC2_STREAM_EVENT_SUSPENDED,       /*!< The port was suspended, transfers were retired */
    UAC2_STREAM_EVENT_RESUMED,         /*!< The port was resumed, transfers were restarted */
} uac2_stream_event_t;

/** @brief Reason reported with UAC2_HOST_EVENT_DEVICE_UNSUPPORTED. */
typedef enum {
    UAC2_UNSUPPORTED_NOT_UAC2 = 0,     /*!< Neither a UAC 1.0 nor a UAC 2.0 audio function */
    UAC2_UNSUPPORTED_NO_AC_INTERFACE,  /*!< No AudioControl interface */
    UAC2_UNSUPPORTED_NO_STREAM,        /*!< No usable AudioStreaming interface */
    UAC2_UNSUPPORTED_LOW_SPEED,        /*!< Isochronous transfers are not possible at low speed */
    UAC2_UNSUPPORTED_MALFORMED,        /*!< Descriptors are malformed */
} uac2_unsupported_reason_t;

/* ------------------------------- Session --------------------------------------- */

/**
 * @brief Flags that describe an attachment or a detachment of a device.
 *
 * The flags are a bit field: a flag that is not set says nothing about its
 * subject. They are the flags of the last event, so an application that reads
 * the session inside the event callback learns the flags of that event:
 *
 *     uac2_session_info_t info;
 *     uac2_host_get_session_info(&info);
 *     if (info.flags & UAC2_SESSION_FLAG_RECONNECTED) { ... }
 */
#define UAC2_SESSION_FLAG_FIRST_ATTACH     (1u << 0) /*!< Seen for the first time */
#define UAC2_SESSION_FLAG_RECONNECTED      (1u << 1) /*!< Seen before and came back */
#define UAC2_SESSION_FLAG_DEVICE_REPLACED  (1u << 2) /*!< Another device took its place */
#define UAC2_SESSION_FLAG_PLAYBACK_BLOCKED (1u << 3) /*!< Playback was blocked at that moment */
#define UAC2_SESSION_FLAG_STREAMING        (1u << 4) /*!< A stream was running at that moment */

/** @brief State of the session of the current device. */
typedef enum {
    UAC2_SESSION_STATE_IDLE = 0,     /*!< No UAC 2.0 device was attached yet */
    UAC2_SESSION_STATE_CONNECTED,    /*!< A device is attached, streams may be opened */
    UAC2_SESSION_STATE_STREAMING,    /*!< A device is attached and at least one stream runs */
    UAC2_SESSION_STATE_DISCONNECTED, /*!< The device was removed */
} uac2_session_state_t;

/**
 * @brief Description of the session of the current device.
 *
 * The session outlives the device object: a device that is unplugged is closed
 * and freed, but the application still has to learn what happened.
 */
typedef struct {
    uint8_t  addr;                     /*!< USB address of the device */
    uint8_t  port;                     /*!< Port the device sits on */
    uint16_t vid;                      /*!< idVendor of the device */
    uint16_t pid;                      /*!< idProduct of the device */
    char     serial[UAC2_STR_MAX_LEN]; /*!< iSerialNumber, UTF-8 */
    uac2_session_state_t state;        /*!< State of the session right now */
    uint32_t flags;                    /*!< UAC2_SESSION_FLAG_* of the last event */
    uint32_t attach_count;             /*!< How many times the device was attached */
    uint32_t disconnect_count;         /*!< How many times the device was removed */
    uint32_t reconnect_count;          /*!< How many times the device came back */
    bool     playback_allowed;         /*!< The application allows the playback right now */
} uac2_session_info_t;

/* ---------------------------- Control channel --------------------------------- */

/** @brief State of the control channel of a device. */
typedef enum {
    UAC2_CTRL_CHANNEL_OK = 0,      /*!< The device answers control requests */
    UAC2_CTRL_CHANNEL_BLOCKED,     /*!< A request was not answered, the channel is unusable */
    UAC2_CTRL_CHANNEL_UNKNOWN,     /*!< No device */
} uac2_ctrl_channel_state_t;

/* ------------------------------ Device info ------------------------------------ */

/** @brief USB link speed of the device. */
typedef enum {
    UAC2_SPEED_LOW = 0,
    UAC2_SPEED_FULL,
    UAC2_SPEED_HIGH,
} uac2_speed_t;

/** @brief Direction of an AudioStreaming interface. */
typedef enum {
    UAC2_DIR_TX = 0,   /*!< Host to device (playback / "speaker" stream) */
    UAC2_DIR_RX,       /*!< Device to host (capture / "microphone" stream) */
} uac2_dir_t;

/** @brief Synchronization type of an isochronous endpoint. */
typedef enum {
    UAC2_SYNC_NONE = 0,
    UAC2_SYNC_ASYNCHRONOUS,
    UAC2_SYNC_ADAPTIVE,
    UAC2_SYNC_SYNCHRONOUS,
} uac2_sync_t;

/** @brief Identity and topology of an attached UAC 2.0 device. */
typedef struct {
    uint8_t  addr;                           /*!< USB device address */
    uint8_t  port;                           /*!< Parent port number, 0 on the root port */
    uint8_t  speed;                          /*!< uac2_speed_t */
    uint16_t vid;                            /*!< idVendor */
    uint16_t pid;                            /*!< idProduct */
    uint16_t bcd_device;                     /*!< bcdDevice, binary coded decimal */
    uint16_t bcd_usb;                        /*!< bcdUSB, binary coded decimal */
    uint16_t bcd_adc;                        /*!< Audio Device Class release, e.g. 0x0200 */
    uint8_t  category;                       /*!< Audio function category, Table A-7 */
    uint8_t  ac_iface;                       /*!< AudioControl interface number */
    uint8_t  num_streams;                    /*!< Number of AudioStreaming interfaces found */
    char     manufacturer[UAC2_STR_MAX_LEN]; /*!< iManufacturer, UTF-8 */
    char     product[UAC2_STR_MAX_LEN];      /*!< iProduct, UTF-8 */
    char     serial[UAC2_STR_MAX_LEN];       /*!< iSerialNumber, UTF-8 */
} uac2_device_info_t;

/** @brief One alternate setting of an AudioStreaming interface. */
typedef struct {
    uint8_t  alt;                 /*!< bAlternateSetting */
    uint8_t  format_type;         /*!< bFormatType, uac2 format type code */
    uint8_t  channels;            /*!< Physical channels on the wire (bNrChannels) */
    uint8_t  subslot_size;        /*!< Bytes per audio subslot (bSubslotSize) */
    uint8_t  bit_resolution;      /*!< Significant bits per sample (bBitResolution) */
    uint8_t  sync_type;           /*!< uac2_sync_t of the data endpoint */
    uint8_t  terminal_link;       /*!< bTerminalLink of the AS interface descriptor */
    uint8_t  clock_id;            /*!< Resolved Clock Source entity ID, 0 if unresolved */
    uint16_t max_packet_size;     /*!< wMaxPacketSize without the transaction multiplier */
    uint8_t  packet_mult;         /*!< High bandwidth transactions per microframe (0..2) */
    uint8_t  interval;            /*!< bInterval of the data endpoint */
    uint32_t formats;             /*!< bmFormats bitmap */
    uint32_t rate_min;            /*!< Lowest rate the endpoint declares, Hz (0 if undeclared) */
    uint32_t rate_max;            /*!< Highest rate the endpoint declares, Hz */
    uint16_t num_rates;           /*!< Number of discrete rates, 0 when continuous */
    bool     rates_continuous;    /*!< The format descriptor declared a min/max pair */
    uint16_t lock_delay;          /*!< wLockDelay of the class-specific endpoint descriptor */
    uint8_t  lock_delay_units;    /*!< bLockDelayUnits */
    bool     max_packets_only;    /*!< Endpoint only accepts wMaxPacketSize sized packets */
    bool     implicit_feedback;   /*!< Data endpoint doubles as an implicit feedback source */
    bool     has_feedback_ep;     /*!< An explicit isochronous feedback endpoint is present */
    uint8_t  feedback_ep;         /*!< Feedback endpoint address, 0 if none */
    bool     freq_ctrl_supported; /*!< UAC 1.0: the endpoint accepts a sampling frequency */
} uac2_alt_info_t;

/** @brief Description of one AudioStreaming interface of a device. */
typedef struct {
    uint8_t  iface;            /*!< bInterfaceNumber */
    uint8_t  dir;              /*!< uac2_dir_t */
    uint8_t  num_alts;         /*!< Number of usable alternate settings */
    uint16_t terminal_type;    /*!< wTerminalType of the linked terminal */
    uint8_t  terminal_id;      /*!< bTerminalID of the linked terminal */
    bool     has_feature_unit; /*!< A Feature Unit was found on the audio path */
    uint8_t  feature_unit_id;  /*!< bUnitID of the first Feature Unit on the path */
    bool     mute_supported;   /*!< Master channel mute is host programmable */
    bool     volume_supported; /*!< Master channel volume is host programmable */
} uac2_stream_info_t;

/* ------------------------------ Clock / rate ----------------------------------- */

/** @brief Sampling frequency capabilities of a Clock Source entity. */
typedef struct {
    uint8_t  clock_id;         /*!< bClockID */
    uint8_t  clock_type;       /*!< UAC2_CLOCK_TYPE_* */
    bool     sync_to_sof;      /*!< Clock is synchronized to the start of frame */
    bool     freq_readable;    /*!< CS_SAM_FREQ_CONTROL supports GET CUR */
    bool     freq_writable;    /*!< CS_SAM_FREQ_CONTROL supports SET CUR */
    bool     valid_readable;   /*!< CS_CLOCK_VALID_CONTROL is present */
    bool     ranges_truncated; /*!< The device reported more sub-ranges than were kept */
    uint16_t num_ranges;       /*!< Number of valid entries in ranges[] */
    uac2_rate_range_t ranges[UAC2_MAX_RATE_RANGES];
} uac2_clock_info_t;

/** @brief Outcome of a rate negotiation. */
typedef struct {
    uint32_t requested_rate; /*!< Rate that was asked for */
    uint32_t rate;           /*!< Rate the clock source actually runs at */
    bool     written;        /*!< The device accepted a SET CUR request */
    bool     clock_valid;    /*!< Clock Validity Control says valid (true if unsupported) */
    bool     clamped;        /*!< The device adjusted the requested value */
} uac2_rate_result_t;

/* ------------------------------ Callbacks -------------------------------------- */

/**
 * @brief Driver event callback.
 *
 * Called from the task that pumps the USB Host client events: the driver task
 * when uac2_host_config_t::create_background_task is set, otherwise from
 * uac2_host_handle_events().
 *
 * @param[in] dev    Device handle, NULL for UAC2_HOST_EVENT_DEVICE_UNSUPPORTED.
 * @param[in] event  Event type.
 * @param[in] addr   USB address of the device.
 * @param[in] reason uac2_unsupported_reason_t, only meaningful for DEVICE_UNSUPPORTED.
 * @param[in] arg    User argument from the driver configuration.
 *
 * @note The flags of the event are not a parameter: read them from the session
 *       with uac2_host_get_session_info().
 */
typedef void (*uac2_host_event_cb_t)(uac2_dev_handle_t dev, uac2_host_event_t event,
                                     uint8_t addr, int reason, void *arg);

/**
 * @brief Stream event callback.
 *
 * @param[in] stream Stream handle.
 * @param[in] event  Event type.
 * @param[in] arg    User argument from the stream configuration.
 */
typedef void (*uac2_stream_event_cb_t)(uac2_stream_handle_t stream, uac2_stream_event_t event,
                                       void *arg);

/* ------------------------------ Stream config ---------------------------------- */

/** @brief Flags for uac2_stream_config_t::flags. */
#define UAC2_STREAM_FLAG_NO_FEEDBACK     (1u << 0) /*!< Ignore an explicit feedback endpoint */
#define UAC2_STREAM_FLAG_SUSPENDED       (1u << 1) /*!< Claim and configure, do not start */

/** @brief Configuration of a stream. */
typedef struct {
    uint8_t  iface;           /*!< bInterfaceNumber of the AudioStreaming interface */
    uint8_t  alt;             /*!< bAlternateSetting to use, 0 selects the best fit */
    uint8_t  channels;        /*!< Wanted channel count, 0 accepts the first available */
    uint8_t  bit_resolution;  /*!< Wanted bits per sample, 0 accepts the first available */
    uint32_t sample_rate;     /*!< Wanted sampling frequency in Hz, 0 accepts the device default */
    uint8_t  num_urbs;        /*!< Isochronous transfers kept in flight, 0 selects the default */
    uint8_t  packets_per_urb; /*!< Service periods per transfer, 0 selects the default */
    uint32_t flags;           /*!< UAC2_STREAM_FLAG_* */
    uac2_stream_event_cb_t callback; /*!< Optional stream event callback, may be NULL */
    void    *callback_arg;    /*!< Argument passed to callback */
} uac2_stream_config_t;

/**
 * @brief A buffer handed out by uac2_stream_tx_acquire() / uac2_stream_rx_acquire().
 *
 * The buffer points straight into the DMA capable memory of an isochronous
 * transfer. Write or read exactly `frames` audio frames (frames * frame_size
 * bytes) and then commit it; no copy is made in between.
 */
typedef struct {
    uint8_t *data;       /*!< Audio payload, frame aligned */
    size_t   capacity;   /*!< Size of data in bytes */
    uint32_t frames;     /*!< Number of audio frames the driver expects */
    uint32_t frame_size; /*!< Bytes per audio frame (channels * subslot_size) */
    void    *ctx;        /*!< Internal, do not modify */
} uac2_buffer_t;

/** @brief Parameters of a running stream. */
typedef struct {
    uint8_t  iface;           /*!< bInterfaceNumber */
    uint8_t  alt;             /*!< Active bAlternateSetting */
    uint8_t  channels;        /*!< Channels on the wire */
    uint8_t  subslot_size;    /*!< Bytes per subslot */
    uint8_t  bit_resolution;  /*!< Significant bits per sample */
    uint8_t  dir;             /*!< uac2_dir_t */
    uint32_t sample_rate;     /*!< Sampling frequency in Hz */
    uint16_t max_packet_size; /*!< Endpoint wMaxPacketSize */
    uint8_t  interval;        /*!< Endpoint bInterval */
    uint8_t  num_urbs;        /*!< Transfers in flight */
    uint8_t  packets_per_urb; /*!< Service periods per transfer */
    uint32_t buffer_bytes;    /*!< Total audio buffer memory in use */
    bool     feedback_active; /*!< An explicit feedback endpoint is being polled */
} uac2_stream_params_t;

/** @brief Statistics of a running stream. */
typedef struct {
    uint32_t urbs_completed;    /*!< Isochronous transfers completed */
    uint32_t urbs_skipped;      /*!< Transfers with at least one skipped service period */
    uint32_t underruns;         /*!< Transfers that had to be padded with silence */
    uint32_t transfer_errors;   /*!< Transfers that failed */
    uint32_t feedback_updates;  /*!< Accepted explicit feedback values */
    int32_t  feedback_ppm;      /*!< Last feedback deviation from nominal, parts per million */
    uint32_t periods_scheduled; /*!< Service periods the driver put on the bus */
    uint32_t periods_empty;     /*!< Service periods that came back without payload */
    uint32_t periods_missed;    /*!< Service periods that elapsed with no transfer covering them */
    uint32_t frames_moved;      /*!< Audio frames that actually crossed the bus */
} uac2_stream_stats_t;

/** @brief Driver configuration. */
typedef struct {
    bool     create_background_task; /*!< Create a task that pumps client events; when false the
                                          application must call uac2_host_handle_events() itself */
    size_t   task_priority;          /*!< Priority of the created task */
    size_t   stack_size;             /*!< Stack size of the created task in bytes */
    BaseType_t core_id;              /*!< Core affinity, or tskNO_AFFINITY */
    uac2_host_event_cb_t callback;   /*!< Driver event callback, must not be NULL */
    void    *callback_arg;           /*!< User argument for callback */
} uac2_host_config_t;

/* ------------------------------ Driver API ------------------------------------- */

/**
 * @brief Install the UAC 2.0 host driver. Must be called after usb_host_install().
 *
 * @param[in] config Driver configuration.
 * @return ESP_OK, ESP_ERR_INVALID_STATE if already installed, ESP_ERR_INVALID_ARG if
 *         config is NULL or invalid, ESP_ERR_NO_MEM on allocation failure.
 */
esp_err_t uac2_host_install(const uac2_host_config_t *config);

/**
 * @brief Uninstall the driver. All streams and devices must be closed first.
 *
 * Close every stream with uac2_stream_close(), then the device with
 * uac2_host_close_device(), then uninstall. A device that is still attached has to
 * be closed explicitly: the driver holds it for as long as it is plugged in.
 *
 * The event pump of the application has to stand down first, because the USB Host
 * library refuses to deregister a client that is handling events. When the driver
 * runs its own event task, the call takes care of that on its own.
 *
 * @return ESP_OK, ESP_ERR_INVALID_STATE if a stream or a device is still open.
 */
esp_err_t uac2_host_uninstall(void);

/**
 * @brief Pump USB Host client events.
 *
 * Only needed when create_background_task is false. The USB Host library of
 * espressif/usb 1.5.0 and 1.6.1 has no shared event handling path, so this is the
 * only way to pump the events.
 *
 * @param[in] timeout Timeout in ticks.
 * @return ESP_OK, ESP_ERR_TIMEOUT, ESP_FAIL when the driver is shutting down.
 */
esp_err_t uac2_host_handle_events(TickType_t timeout);

/* ------------------------------ Device API ------------------------------------- */

/** @brief Get the identity of a device. */
esp_err_t uac2_host_get_device_info(uac2_dev_handle_t dev, uac2_device_info_t *info);

/**
 * @brief Close a device that is still attached.
 *
 * A device that is unplugged is closed by the driver itself; a device that stays
 * attached can only be closed by the application. Without this call the driver
 * holds it for as long as it is plugged in and uac2_host_uninstall() refuses to
 * remove the driver. Every stream of the device has to be closed first, because
 * the library refuses to close a device whose interface is still claimed.
 *
 * A device whose control channel is blocked cannot be closed either: the stack has
 * no way to abort a transfer on the default endpoint, so it still owns the
 * transfer the device did not answer. Such a device has to be unplugged.
 *
 * @param[in] dev Device handle. The handle is invalid after the call.
 * @return ESP_OK, ESP_ERR_INVALID_ARG if dev is NULL, ESP_ERR_INVALID_STATE if the
 *         driver is not installed, the device is not open any more, it still has
 *         open streams, or its control channel is blocked.
 */
esp_err_t uac2_host_close_device(uac2_dev_handle_t dev);

/** @brief Print the device model, topology and supported formats to the log. */
esp_err_t uac2_host_printf_device_info(uac2_dev_handle_t dev);

/** @brief Number of AudioStreaming interfaces of a device. */
esp_err_t uac2_host_get_stream_count(uac2_dev_handle_t dev, uint8_t *num);

/** @brief Describe one AudioStreaming interface, index 0 .. num_streams - 1. */
esp_err_t uac2_host_get_stream_info(uac2_dev_handle_t dev, uint8_t index, uac2_stream_info_t *info);

/**
 * @brief Describe one alternate setting of an AudioStreaming interface.
 *
 * @param[in] dev   Device handle.
 * @param[in] iface bInterfaceNumber.
 * @param[in] index Index into the usable alternate settings, 0 .. num_alts - 1.
 * @param[out] info Alternate setting description.
 */
esp_err_t uac2_host_get_alt_info(uac2_dev_handle_t dev, uint8_t iface, uint8_t index,
                                  uac2_alt_info_t *info);

/**
 * @brief Find the AudioStreaming interface index of a given direction.
 *
 * @return ESP_OK and the index, ESP_ERR_NOT_FOUND if the direction is absent.
 */
esp_err_t uac2_host_find_stream(uac2_dev_handle_t dev, uac2_dir_t dir, uint8_t *index);

/* ------------------------------ Rate API --------------------------------------- */

/**
 * @brief Read the sampling frequency capabilities of the clock source that feeds
 *        an AudioStreaming interface.
 *
 * @param[in] dev   Device handle.
 * @param[in] iface bInterfaceNumber of the AudioStreaming interface.
 * @param[out] info Clock capabilities; the RANGE attribute is queried from the device.
 */
esp_err_t uac2_host_get_clock_info(uac2_dev_handle_t dev, uint8_t iface, uac2_clock_info_t *info);

/** @brief Read the sampling frequency a clock source currently runs at. */
esp_err_t uac2_host_get_rate(uac2_dev_handle_t dev, uint8_t iface, uint32_t *rate);

/**
 * @brief Program the sampling frequency of the clock source of an interface.
 *
 * The interface must not be streaming while this is called: the driver switches it
 * to alternate setting 0 first. The set of valid alternate settings may change
 * afterwards, so open or re-open the stream after this.
 *
 * @param[in] dev   Device handle.
 * @param[in] iface bInterfaceNumber of the AudioStreaming interface.
 * @param[in] req   Wanted rate and filters.
 * @param[out] res  Result of the negotiation, may be NULL.
 */
esp_err_t uac2_host_negotiate_rate(uac2_dev_handle_t dev, uint8_t iface,
                                   const uac2_rate_request_t *req, uac2_rate_result_t *res);

/* ------------------------------ Stream API ------------------------------------- */

/**
 * @brief Open an AudioStreaming interface and configure it for streaming.
 *
 * Selects the alternate setting, programs the clock and prepares the isochronous
 * transfers. Unless UAC2_STREAM_FLAG_SUSPENDED is set the stream starts immediately.
 *
 * @param[in] dev    Device handle.
 * @param[in] config Stream configuration.
 * @param[out] stream Stream handle. It is cleared before anything is opened, so it
 *                    must not be the variable that holds a stream that is still
 *                    running: a refused open would take that handle away.
 */
esp_err_t uac2_stream_open(uac2_dev_handle_t dev, const uac2_stream_config_t *config,
                           uac2_stream_handle_t *stream);

/** @brief Stop a stream and release its resources. */
esp_err_t uac2_stream_close(uac2_stream_handle_t stream);

/** @brief Start the transfers of a suspended stream. */
esp_err_t uac2_stream_start(uac2_stream_handle_t stream);

/**
 * @brief Stop the transfers and put the interface back to alternate setting 0.
 *
 * The stream stays open; call uac2_stream_start() to resume.
 */
esp_err_t uac2_stream_stop(uac2_stream_handle_t stream);

/** @brief Parameters of a stream. */
esp_err_t uac2_stream_get_params(uac2_stream_handle_t stream, uac2_stream_params_t *params);

/** @brief Statistics of a stream. */
esp_err_t uac2_stream_get_stats(uac2_stream_handle_t stream, uac2_stream_stats_t *stats);

/** @brief Reset the statistics counters of a stream. */
esp_err_t uac2_stream_reset_stats(uac2_stream_handle_t stream);

/* ------------------------------ Zero-copy TX ----------------------------------- */

/**
 * @brief Obtain a transmit buffer that points into the next free DMA transfer.
 *
 * The driver reports in `buf->frames` how many audio frames it is going to send in
 * this transfer. Fill that many frames and pass the buffer to
 * uac2_stream_tx_commit(). Blocks until a transfer is free.
 *
 * @param[in] stream  Stream handle (UAC2_DIR_TX).
 * @param[out] buf    Buffer descriptor.
 * @param[in] timeout Timeout in ticks.
 * @return ESP_OK, ESP_ERR_TIMEOUT, ESP_ERR_INVALID_STATE if not streaming.
 */
esp_err_t uac2_stream_tx_acquire(uac2_stream_handle_t stream, uac2_buffer_t *buf,
                                 TickType_t timeout);

/**
 * @brief Submit a buffer obtained from uac2_stream_tx_acquire().
 *
 * @param[in] stream Stream handle.
 * @param[in] buf    Buffer descriptor returned by tx_acquire().
 * @param[in] frames Number of audio frames the application filled in; if this is
 *                   less than buf->frames the rest is padded with silence.
 * @return ESP_OK, ESP_ERR_INVALID_ARG on a mismatching buffer.
 */
esp_err_t uac2_stream_tx_commit(uac2_stream_handle_t stream, const uac2_buffer_t *buf,
                                uint32_t frames);

/**
 * @brief Copy based transmit helper.
 *
 * Acquires buffers, copies `len` bytes of interleaved audio and submits them until
 * all data is queued or a buffer cannot be obtained in time. Audio is always
 * consumed in whole frames.
 *
 * @param[in] stream      Stream handle (UAC2_DIR_TX).
 * @param[in] data        Interleaved audio data.
 * @param[in] len         Number of bytes to send.
 * @param[out] bytes_sent Bytes accepted, may be NULL.
 * @param[in] timeout     Timeout in ticks per buffer.
 */
esp_err_t uac2_stream_write(uac2_stream_handle_t stream, const void *data, size_t len,
                            size_t *bytes_sent, TickType_t timeout);

/** @brief Number of audio frames that can be queued without blocking. */
esp_err_t uac2_stream_tx_space(uac2_stream_handle_t stream, uint32_t *frames);

/* ------------------------------ Zero-copy RX ----------------------------------- */

/**
 * @brief Obtain a buffer holding received audio.
 *
 * Blocks until a transfer with data has completed. Release the buffer with
 * uac2_stream_rx_release() to hand it back to the driver.
 *
 * @param[in] stream  Stream handle (UAC2_DIR_RX).
 * @param[out] buf    Buffer descriptor; buf->frames holds the number of valid frames.
 * @param[in] timeout Timeout in ticks.
 */
esp_err_t uac2_stream_rx_acquire(uac2_stream_handle_t stream, uac2_buffer_t *buf,
                                 TickType_t timeout);

/** @brief Return a buffer obtained from uac2_stream_rx_acquire(). */
esp_err_t uac2_stream_rx_release(uac2_stream_handle_t stream, const uac2_buffer_t *buf);

/** @brief Copy based receive helper. */
esp_err_t uac2_stream_read(uac2_stream_handle_t stream, void *data, size_t len,
                           size_t *bytes_read, TickType_t timeout);

/* ------------------------------ Control API ------------------------------------ */

/**
 * @brief List the alternate settings of an AudioStreaming interface.
 *
 * The settings tell an application which formats the device offers: channel count,
 * sample width, rate range, feedback endpoint and endpoint size. Only the settings
 * the parser accepted are listed, so every entry can be opened.
 *
 * @param[in]  dev          Device handle.
 * @param[in]  stream_index Index of the AudioStreaming interface.
 * @param[out] alts         Destination array of at least max_alts entries.
 * @param[in]  max_alts     Size of the destination array.
 * @param[out] count        Number of settings written to alts.
 */
esp_err_t uac2_host_get_alt_settings(uac2_dev_handle_t dev, uint8_t stream_index,
                                      uac2_alt_info_t *alts, uint8_t max_alts, uint8_t *count);

/**
 * @brief Read the alternate settings the device reports as valid.
 *
 * AS_VAL_ALT_SETTINGS_CONTROL answers with a bitmap of the alternate settings that
 * may be selected on this interface; bit 0 belongs to alternate setting 1. A device
 * that does not implement the control answers with an error, which is not a
 * failure: the driver simply does not know.
 *
 * @note A device that does not answer at all costs one timeout: the driver parks
 *       that transfer and issues the next request with a fresh one, so the control
 *       pipe recovers as soon as the device answers again.
 *
 * @param[in]  stream Stream handle.
 * @param[out] bitmap Bitmap of the valid alternate settings.
 */
esp_err_t uac2_host_get_valid_alt_settings(uac2_stream_handle_t stream, uint64_t *bitmap);

/**
 * @brief Read the pitch control state of the data endpoint.
 *
 * EP_PITCH_CONTROL is defined for adaptive endpoints (audio20.pdf Table A-38). A
 * device that does not implement it answers with an error.
 *
 * @note A device that does not answer at all costs one timeout, as above.
 *
 * @param[in]  stream  Stream handle.
 * @param[out] enabled true when the pitch control is enabled.
 */
esp_err_t uac2_host_get_ep_pitch(uac2_stream_handle_t stream, bool *enabled);

/**
 * @brief Report whether the control channel of a device is still usable.
 *
 * A device that does not answer a class request leaves the default endpoint blocked:
 * the USB Host library cannot abort a transfer on the default endpoint, so the
 * request stays outstanding and every later request is refused. The streams keep
 * running, they do not need the control channel.
 *
 * @param[in] dev Device handle.
 * @return The state of the control channel.
 */
uac2_ctrl_channel_state_t uac2_host_get_ctrl_channel_state(uac2_dev_handle_t dev);

/**
 * @brief Set the mute state of the stream's Feature Unit.
 *
 * The master channel is addressed when it carries the control. A device that only
 * exposes mute on the individual channels is muted channel by channel.
 */
esp_err_t uac2_host_set_mute(uac2_stream_handle_t stream, bool mute);

/** @brief Read the mute state of the Feature Unit. */
esp_err_t uac2_host_get_mute(uac2_stream_handle_t stream, bool *mute);

/**
 * @brief Set the mute state of one Feature Unit channel.
 *
 * @param[in] stream  Stream handle.
 * @param[in] channel 0 is the master channel, 1 the first audio channel.
 * @param[in] mute    true to mute the channel.
 */
esp_err_t uac2_host_set_mute_ch(uac2_stream_handle_t stream, uint8_t channel, bool mute);

/**
 * @brief Read the mute state of one Feature Unit channel.
 *
 * @param[in]  stream  Stream handle.
 * @param[in]  channel 0 is the master channel, 1 the first audio channel.
 * @param[out] mute    Mute state of the channel.
 */
esp_err_t uac2_host_get_mute_ch(uac2_stream_handle_t stream, uint8_t channel, bool *mute);

/**
 * @brief Set the volume of the stream's Feature Unit in 1/256 dB steps.
 *
 * The master channel is addressed when it carries the control. A device that only
 * exposes volume on the individual channels gets every such channel set.
 *
 * @param[in] stream    Stream handle.
 * @param[in] volume_db Volume in 1/256 dB, e.g. 256 is +1 dB and -2560 is -10 dB.
 */
esp_err_t uac2_host_set_volume_db(uac2_stream_handle_t stream, int16_t volume_db);

/** @brief Read the volume of the Feature Unit in 1/256 dB steps. */
esp_err_t uac2_host_get_volume_db(uac2_stream_handle_t stream, int16_t *volume_db);

/**
 * @brief Set the volume of one Feature Unit channel in 1/256 dB steps.
 *
 * @param[in] stream    Stream handle.
 * @param[in] channel   0 is the master channel, 1 the first audio channel.
 * @param[in] volume_db Volume in 1/256 dB.
 */
esp_err_t uac2_host_set_volume_db_ch(uac2_stream_handle_t stream, uint8_t channel,
                                       int16_t volume_db);

/**
 * @brief Read the volume of one Feature Unit channel in 1/256 dB steps.
 *
 * @param[in]  stream    Stream handle.
 * @param[in]  channel   0 is the master channel, 1 the first audio channel.
 * @param[out] volume_db Volume in 1/256 dB.
 */
esp_err_t uac2_host_get_volume_db_ch(uac2_stream_handle_t stream, uint8_t channel,
                                      int16_t *volume_db);

/** @brief Read the volume range of the master channel. */
esp_err_t uac2_host_get_volume_range(uac2_stream_handle_t stream, int16_t *min_db,
                                     int16_t *max_db, int16_t *res_db);

/**
 * @brief Read the volume range of one Feature Unit channel in 1/256 dB steps.
 *
 * @note A device that does not answer at all costs one timeout, as above.
 *
 * @param[in]  stream  Stream handle.
 * @param[in]  channel 0 is the master channel, 1 the first audio channel.
 * @param[out] min_db  Lowest volume of the channel.
 * @param[out] max_db  Highest volume of the channel.
 * @param[out] res_db  Resolution of the channel, may be NULL.
 */
esp_err_t uac2_host_get_volume_range_ch(uac2_stream_handle_t stream, uint8_t channel,
                                         int16_t *min_db, int16_t *max_db, int16_t *res_db);

/** @brief Set the volume of the master channel from a 0..100 percentage of its range. */
esp_err_t uac2_host_set_volume(uac2_stream_handle_t stream, uint8_t volume);

/** @brief Read the volume of the master channel as a 0..100 percentage of its range. */
esp_err_t uac2_host_get_volume(uac2_stream_handle_t stream, uint8_t *volume);

/* ------------------------------- Session API ----------------------------------- */

/**
 * @brief Describe the session of the current device.
 *
 * The device is recognized by its port, its vendor and product id and its serial
 * number. A device without a serial number can only be told apart from another one
 * by its ids, so swapping two identical devices is reported as a reconnect.
 *
 * @param[out] info Session description.
 * @return ESP_OK, ESP_ERR_INVALID_ARG if info is NULL, ESP_ERR_INVALID_STATE if the
 *         driver is not installed.
 */
esp_err_t uac2_host_get_session_info(uac2_session_info_t *info);

/**
 * @brief Allow or block the playback.
 *
 * While the playback is blocked the driver refuses to open or to start a playback
 * stream with ESP_ERR_INVALID_STATE, so an application that does not want a device
 * to make noise can say so and the device stays silent. Capture streams are not
 * affected. The gate belongs to the driver, so it covers every device of the
 * driver, and the driver never blocks the playback on its own.
 *
 * @param[in] allowed true to allow the playback, false to block it.
 * @return ESP_OK, ESP_ERR_INVALID_STATE if the driver is not installed.
 */
esp_err_t uac2_host_set_playback_allowed(bool allowed);

/**
 * @brief Whether the playback is allowed right now.
 *
 * @return true when a playback stream may be opened or started.
 */
bool uac2_host_get_playback_allowed(void);

/* ------------------------------ Misc helpers ----------------------------------- */

/** @brief Human readable name of a USB speed. */
const char *uac2_speed_to_str(uint8_t speed);

/**
 * @brief Human readable name of a stream event.
 *
 * The name matches the member of uac2_stream_event_t, so a log line names the
 * event without a number.
 */
const char *uac2_stream_event_to_str(uac2_stream_event_t event);

/** @brief Human readable name of a terminal type (termt20.pdf). */
const char *uac2_terminal_type_to_str(uint16_t terminal_type);

/** @brief Human readable name of an audio function category (Table A-7). */
const char *uac2_category_to_str(uint8_t category);

/** @brief Human readable name of a session state. */
const char *uac2_session_state_to_str(uac2_session_state_t state);

/**
 * @brief Human readable names of a set of session flags.
 *
 * The names are written into the buffer, separated by commas. The buffer is always
 * NUL terminated when out_len is not zero, and it is truncated rather than
 * overflowing when it is too small.
 *
 * @param[in] flags   Flags of the session, UAC2_SESSION_FLAG_*.
 * @param[out] out    Destination buffer, may be NULL.
 * @param[in] out_len Size of the destination buffer in bytes.
 * @return Number of bytes written, excluding the terminating NUL.
 */
size_t uac2_session_flags_to_str(uint32_t flags, char *out, size_t out_len);

#ifdef __cplusplus
}
#endif
