/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * UAC 2.0 host class driver: enumeration, model reporting, rate negotiation and streams.
 */

#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "usb/usb_host.h"
#include "uac2_priv.h"
#include "uac2_report.h"

/* The USB Host library of espressif/usb 1.5.0 and 1.6.1 has no shared event
 * handling path: the symbol below exists in neither release, so the branch
 * guards a future library and is not a feature of the supported releases. */
#if defined(CONFIG_USB_HOST_CLIENT_EVENT_HANDLING_ALL_CLIENTS)
#define UAC2_COMMON_CLIENT_HANDLING   (1)
#else
#define UAC2_COMMON_CLIENT_HANDLING   (0)
#endif

static const char *TAG = "uac2";
static uac2_driver_t s_driver = {
    .installed = false,
    .spin = portMUX_INITIALIZER_UNLOCKED,
};

static inline void drv_enter(void) {
    portENTER_CRITICAL(&s_driver.spin);
}

static inline void drv_exit(void) {
    portEXIT_CRITICAL(&s_driver.spin);
}

/* The session describes the device the application talks to and outlives it: an
 * unplugged device is closed and freed, but the application must learn what happened. */

static bool session_is_same_device(const uac2_dev_handle_t dev) {
    if (!s_driver.session_valid) {
        return false;
    }
    if (s_driver.session_port != dev->info.port || s_driver.session_vid != dev->info.vid ||
        s_driver.session_pid != dev->info.pid) {
        return false;
    }
    /* Without a serial number two devices can only be told apart by their ids,
     * so swapping identical devices is reported as a reconnect. */
    if (s_driver.session_serial[0] != 0 && dev->info.serial[0] != 0) {
        return strcmp(s_driver.session_serial, dev->info.serial) == 0;
    }
    return true;
}

static bool session_is_streaming(void) {
    bool running = false;
    uac2_stream_handle_t stream;

    drv_enter();
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == s_driver.session_dev && stream->running) {
            running = true;
            break;
        }
    }
    drv_exit();
    return running;
}
/**
 * @brief Record the flags of an event.
 * The session keeps the flags of the last event, so an application that reads
 * the session inside the event callback learns the flags of that event.
 */
static void session_record_event(uint32_t sticky, bool streaming) {
    uint32_t flags = sticky;

    if (streaming) {
        flags |= UAC2_SESSION_FLAG_STREAMING;
    }
    if (!s_driver.playback_allowed) {
        flags |= UAC2_SESSION_FLAG_PLAYBACK_BLOCKED;
    }
    s_driver.session_flags = flags;
}

static uac2_session_state_t session_state(void) {
    if (!s_driver.session_valid) {
        return UAC2_SESSION_STATE_IDLE;
    }
    if (!s_driver.session_attached) {
        return UAC2_SESSION_STATE_DISCONNECTED;
    }
    return session_is_streaming() ? UAC2_SESSION_STATE_STREAMING : UAC2_SESSION_STATE_CONNECTED;
}
/** @brief Record an attachment; returns the flags of the event. */
static uint32_t session_on_attach(uac2_dev_handle_t dev) {
    uint32_t flags = 0;
    if (session_is_same_device(dev)) {
        flags |= UAC2_SESSION_FLAG_RECONNECTED;
        s_driver.session_reconnect_count++;
    } else if (s_driver.session_valid) {
        /* Another device took the place of the previous one, so the counters
         * start over: they describe that device and not this one. */
        flags |= UAC2_SESSION_FLAG_DEVICE_REPLACED;
        s_driver.session_attach_count = 0;
        s_driver.session_disconnect_count = 0;
        s_driver.session_reconnect_count = 0;
    } else {
        flags |= UAC2_SESSION_FLAG_FIRST_ATTACH;
    }

    s_driver.session_valid = true;
    s_driver.session_attached = true;
    s_driver.session_dev = dev;
    s_driver.session_addr = dev->info.addr;
    s_driver.session_port = dev->info.port;
    s_driver.session_vid = dev->info.vid;
    s_driver.session_pid = dev->info.pid;
    strncpy(s_driver.session_serial, dev->info.serial, sizeof(s_driver.session_serial) - 1);
    s_driver.session_serial[sizeof(s_driver.session_serial) - 1] = 0;
    s_driver.session_attach_count++;
    s_driver.session_attach_flags = flags;
    return flags;
}

static void session_on_detach(uac2_dev_handle_t dev) {
    if (!s_driver.session_valid || s_driver.session_dev != dev) {
        return;
    }
    s_driver.session_attached = false;
    s_driver.session_disconnect_count++;
}

static uac2_dev_handle_t dev_find_by_hdl(usb_device_handle_t hdl) {
    uac2_dev_handle_t dev;
    SLIST_FOREACH(dev, &s_driver.devs, entry) {
        if (dev->dev_hdl == hdl) {
            return dev;
        }
    }
    return NULL;
}

static void dev_free(uac2_dev_handle_t dev) {
    if (dev == NULL) {
        return;
    }
    /* After a timeout the library may still own a transfer and its completion
     * callback writes through the transfer context, so freeing it here would
     * be a use-after-free. Wait for every transfer to complete. */
    bool busy = false;
    for (int i = 0; i < 200; i++) {
        busy = (dev->ctrl_xfer != NULL && dev->ctrl_inflight);
        for (uint8_t k = 0; k < dev->ctrl_lost_count; k++) {
            if (!dev->ctrl_lost_ctx[k].completed) {
                busy = true;
            }
        }
        if (!busy) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (busy) {
        ESP_LOGE(TAG, "A control transfer never completed; the device object is left "
                      "allocated because the USB Host library still writes to it");
        return;
    }

    if (dev->ctrl_xfer != NULL) {
        usb_host_transfer_free(dev->ctrl_xfer);
        dev->ctrl_xfer = NULL;
    }
    for (uint8_t k = 0; k < dev->ctrl_lost_count; k++) {
        if (dev->ctrl_lost[k] != NULL) {
            usb_host_transfer_free(dev->ctrl_lost[k]);
            dev->ctrl_lost[k] = NULL;
        }
    }
    dev->ctrl_lost_count = 0;

    if (dev->ctrl_done != NULL) {
        vSemaphoreDelete(dev->ctrl_done);
    }
    if (dev->lock != NULL) {
        vSemaphoreDelete(dev->lock);
    }

    free(dev->ac_desc);
    free(dev);
}
/**
 * @brief Close the device handle of the library and free the device object.
 * The library retires the transfers of a removed device asynchronously, so the
 * close races that retirement and has to be retried.
 * @return ESP_OK, or the error of the last close attempt.
 */
static esp_err_t dev_close_now(uac2_dev_handle_t dev) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = ESP_OK;
    for (int attempt = 0; attempt < UAC2_CLOSE_RETRIES; attempt++) {
        if (dev->dev_hdl != NULL) {
            ret = usb_host_device_close(dev->client, dev->dev_hdl);
        }
        if (ret == ESP_OK) {
            break;
        }
        ESP_LOGW(TAG, "Device close attempt %d failed: %s", attempt + 1, esp_err_to_name(ret));
        vTaskDelay(pdMS_TO_TICKS(UAC2_CLOSE_RETRY_DELAY_MS));
    }
    if (ret != ESP_OK) {
        /* The library still holds a reference to the device. Dropping our handle
         * now would leak it for the rest of the session, so the object stays. */
        ESP_LOGE(TAG, "Unable to close the device: %s", esp_err_to_name(ret));
        return ret;
    }

    drv_enter();
    SLIST_REMOVE(&s_driver.devs, dev, uac2_dev_s, entry);
    drv_exit();
    dev_free(dev);
    return ESP_OK;
}

static void dev_add(uint8_t addr) {
    uac2_dev_handle_t dev = NULL;
    uac2_unsupported_reason_t reason = UAC2_UNSUPPORTED_MALFORMED;
    usb_device_handle_t hdl = NULL;
    esp_err_t ret;

    ret = usb_host_device_open(s_driver.client, addr, &hdl);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Unable to open device %u: %s", addr, esp_err_to_name(ret));
        s_driver.cb(NULL, UAC2_HOST_EVENT_DEVICE_UNSUPPORTED, addr,
                    UAC2_UNSUPPORTED_MALFORMED, s_driver.cb_arg);
        return;
    }
    dev = calloc(1, sizeof(struct uac2_dev_s));
    if (dev == NULL) {
        usb_host_device_close(s_driver.client, hdl);
        s_driver.cb(NULL, UAC2_HOST_EVENT_DEVICE_UNSUPPORTED, addr,
                    UAC2_UNSUPPORTED_MALFORMED, s_driver.cb_arg);
        return;
    }
    dev->dev_hdl = hdl;
    dev->client = s_driver.client;
    dev->ctrl_done = xSemaphoreCreateBinary();
    dev->lock = xSemaphoreCreateMutex();
    if (dev->ctrl_done == NULL || dev->lock == NULL) {
        dev_free(dev);
        usb_host_device_close(s_driver.client, hdl);
        s_driver.cb(NULL, UAC2_HOST_EVENT_DEVICE_UNSUPPORTED, addr,
                    UAC2_UNSUPPORTED_MALFORMED, s_driver.cb_arg);
        return;
    }

    /* Identity */
    usb_device_info_t dev_info;
    ret = usb_host_device_info(hdl, &dev_info);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Unable to read device info: %s", esp_err_to_name(ret));
        dev_free(dev);
        usb_host_device_close(s_driver.client, hdl);
        s_driver.cb(NULL, UAC2_HOST_EVENT_DEVICE_UNSUPPORTED, addr,
                    UAC2_UNSUPPORTED_MALFORMED, s_driver.cb_arg);
        return;
    }
    if (dev_info.speed == USB_SPEED_LOW) {
        ESP_LOGW(TAG, "Low-Speed device, isochronous transfers are not possible");
        dev_free(dev);
        usb_host_device_close(s_driver.client, hdl);
        s_driver.cb(NULL, UAC2_HOST_EVENT_DEVICE_UNSUPPORTED, addr,
                    UAC2_UNSUPPORTED_LOW_SPEED, s_driver.cb_arg);
        return;
    }

    dev->info.addr = addr;
    dev->info.port = dev_info.parent.port_num;
    dev->info.speed = (uint8_t)dev_info.speed;
    dev->ep0_mps = dev_info.bMaxPacketSize0 ? dev_info.bMaxPacketSize0 : 8;
    const usb_device_desc_t *desc = NULL;
    if (usb_host_get_device_descriptor(hdl, &desc) == ESP_OK && desc != NULL) {
        dev->info.vid = desc->idVendor;
        dev->info.pid = desc->idProduct;
        dev->info.bcd_device = desc->bcdDevice;
        dev->info.bcd_usb = desc->bcdUSB;
    }
    uac2_str_desc_to_utf8(dev_info.str_desc_manufacturer, dev->info.manufacturer,
                          sizeof(dev->info.manufacturer));
    uac2_str_desc_to_utf8(dev_info.str_desc_product, dev->info.product, sizeof(dev->info.product));
    uac2_str_desc_to_utf8(dev_info.str_desc_serial_num, dev->info.serial, sizeof(dev->info.serial));

    ret = uac2_parse_device(dev, &reason);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Device %04X:%04X is not a usable UAC 2.0 device (%s)",
                 dev->info.vid, dev->info.pid, esp_err_to_name(ret));
        dev_free(dev);
        usb_host_device_close(s_driver.client, hdl);
        s_driver.cb(NULL, UAC2_HOST_EVENT_DEVICE_UNSUPPORTED, addr, (int)reason, s_driver.cb_arg);
        return;
    }

    dev->opened = true;
    drv_enter();
    SLIST_INSERT_HEAD(&s_driver.devs, dev, entry);
    drv_exit();
    ESP_LOGI(TAG, "UAC 2.0 device %04X:%04X \"%s %s\" on %s, %u stream(s)",
             dev->info.vid, dev->info.pid, dev->info.manufacturer, dev->info.product,
             uac2_speed_to_str(dev->info.speed), dev->num_streams);

    /* The application is told whether this is the first time the device is
     * seen or whether it came back, so that it can choose what to do next. */
    const uint32_t sticky = session_on_attach(dev);
    const uac2_host_event_t event = (sticky & UAC2_SESSION_FLAG_RECONNECTED)
                                       ? UAC2_HOST_EVENT_DEVICE_RECONNECTED
                                       : UAC2_HOST_EVENT_DEVICE_CONNECTED;
    if (event == UAC2_HOST_EVENT_DEVICE_RECONNECTED) {
        ESP_LOGI(TAG, "The device came back (attach %u, reconnect %u)",
                 (unsigned)s_driver.session_attach_count,
                 (unsigned)s_driver.session_reconnect_count);
    }
    session_record_event(sticky, false);
    s_driver.cb(dev, event, addr, 0, s_driver.cb_arg);
}

static void dev_gone(usb_device_handle_t hdl) {
    uac2_dev_handle_t dev = dev_find_by_hdl(hdl);
    if (dev == NULL) {
        return;
    }
    dev->gone = true;

    /* Was the device playing when it was unplugged? The answer is part of the event
     * flags, so it has to be read before the streams are torn down below. */
    bool was_streaming = false;
    uac2_stream_handle_t stream;
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev && stream->running) {
            was_streaming = true;
            break;
        }
    }
    /* Wake up every stream of this device; the user closes them. */
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev) {
            uac2_stream_on_device_gone(stream);
        }
    }
    /* Return the interface to alternate setting 0 while the device is still responsive. */
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev && stream->alt_active) {
            uac2_ctrl_set_interface(dev, stream->params.iface, 0);
            stream->alt_active = false;
        }
    }

    /* Whether the application still holds streams decides who closes the device. A
     * device that is never closed is never freed: the root port never recovers. */
    const bool idle = (dev->num_open_streams == 0);
    const usb_device_handle_t gone_hdl = dev->dev_hdl;

    ESP_LOGI(TAG, "UAC 2.0 device %04X:%04X disconnected", dev->info.vid, dev->info.pid);
    session_on_detach(dev);
    session_record_event(s_driver.session_attach_flags, was_streaming);
    s_driver.cb(dev, UAC2_HOST_EVENT_DEVICE_DISCONNECTED, dev->info.addr, 0, s_driver.cb_arg);

    if (idle) {
        /* The application may have closed the device in the callback, so the
         * list is searched again instead of trusting the pointer. */
        uac2_dev_handle_t left = dev_find_by_hdl(gone_hdl);
        if (left != NULL) {
            dev_close_now(left);
        }
    }
}

static void dev_suspended(usb_device_handle_t hdl) {
    uac2_dev_handle_t dev = dev_find_by_hdl(hdl);
    if (dev == NULL || dev->gone) {
        return;
    }

    bool was_streaming = false;
    uac2_stream_handle_t stream;
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev && stream->running) {
            was_streaming = true;
            break;
        }
    }

    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev) {
            uac2_stream_on_device_suspended(stream);
        }
    }

    ESP_LOGI(TAG, "UAC 2.0 device %04X:%04X suspended", dev->info.vid, dev->info.pid);
    session_record_event(s_driver.session_attach_flags, was_streaming);
    s_driver.cb(dev, UAC2_HOST_EVENT_DEVICE_SUSPENDED, dev->info.addr, 0, s_driver.cb_arg);
}

static void dev_resumed(usb_device_handle_t hdl) {
    uac2_dev_handle_t dev = dev_find_by_hdl(hdl);
    if (dev == NULL || dev->gone) {
        return;
    }

    uac2_stream_handle_t stream;
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev) {
            uac2_stream_on_device_resumed(stream);
        }
    }

    ESP_LOGI(TAG, "UAC 2.0 device %04X:%04X resumed", dev->info.vid, dev->info.pid);
    session_record_event(s_driver.session_attach_flags, session_is_streaming());
    s_driver.cb(dev, UAC2_HOST_EVENT_DEVICE_RESUMED, dev->info.addr, 0, s_driver.cb_arg);
}

/*
 * The USB Host library completes a control transfer only while
 * usb_host_client_handle_events() runs: it queues the finished URB on the
 * client's done_ctrl_xfer_tailq and calls the transfer callback from there. A
 * task that pumps client events can therefore never wait for its own control
 * transfer - it would wait for itself and time out on every request.
 *
 * The client callback below only queues the event; a separate task runs
 * dev_add(), dev_gone() and the application callback, which makes it legal to
 * negotiate a rate and open a stream from the device callback.
 */

typedef enum {
    UAC2_EVT_NEW_DEV = 0,
    UAC2_EVT_DEV_GONE,
    UAC2_EVT_DEV_SUSPENDED,
    UAC2_EVT_DEV_RESUMED,
} uac2_evt_type_t;

typedef struct {
    uac2_evt_type_t     type;
    uint8_t             addr;
    usb_device_handle_t hdl;
} uac2_evt_t;

static void client_event_cb(const usb_host_client_event_msg_t *event, void *arg) {
    (void)arg;

    uac2_evt_t evt = {0};
    if (event->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        evt.type = UAC2_EVT_NEW_DEV;
        evt.addr = event->new_dev.address;
    } else if (event->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        evt.type = UAC2_EVT_DEV_GONE;
        evt.hdl = event->dev_gone.dev_hdl;
    } else if (event->event == USB_HOST_CLIENT_EVENT_DEV_SUSPENDED) {
        evt.type = UAC2_EVT_DEV_SUSPENDED;
        evt.hdl = event->dev_suspend_resume.dev_hdl;
    } else if (event->event == USB_HOST_CLIENT_EVENT_DEV_RESUMED) {
        evt.type = UAC2_EVT_DEV_RESUMED;
        evt.hdl = event->dev_suspend_resume.dev_hdl;
    } else {
        return;
    }

    if (s_driver.evt_q == NULL || xQueueSend(s_driver.evt_q, &evt, 0) != pdTRUE) {
        ESP_LOGE(TAG, "Device event queue is full, dropping a device event");
    }
}

static void dispatch_task(void *arg) {
    (void)arg;

    uac2_evt_t evt;
    while (!s_driver.stop_dispatch) {
        if (xQueueReceive(s_driver.evt_q, &evt, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }
        switch (evt.type) {
        case UAC2_EVT_NEW_DEV:
            dev_add(evt.addr);
            break;
        case UAC2_EVT_DEV_GONE:
            dev_gone(evt.hdl);
            break;
        case UAC2_EVT_DEV_SUSPENDED:
            dev_suspended(evt.hdl);
            break;
        case UAC2_EVT_DEV_RESUMED:
            dev_resumed(evt.hdl);
            break;
        }
    }

    if (s_driver.dispatch_done != NULL) {
        xSemaphoreGive(s_driver.dispatch_done);
    }
    vTaskDelete(NULL);
}

static void driver_task(void *arg) {
    (void)arg;
    while (!s_driver.stop_task) {
        esp_err_t ret = usb_host_client_handle_events(s_driver.client, pdMS_TO_TICKS(100));
        if (ret == ESP_ERR_INVALID_STATE) {
            break;
        }
    }

    if (s_driver.task_done != NULL) {
        xSemaphoreGive(s_driver.task_done);
    }
    vTaskDelete(NULL);
}

esp_err_t uac2_host_install(const uac2_host_config_t *config) {
    if (s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }
    if (config == NULL || config->callback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const bool common = (bool)UAC2_COMMON_CLIENT_HANDLING;
    if (common && config->create_background_task) {
        ESP_LOGE(TAG, "A background task cannot be used when the USB Host library "
                      "runs in all-clients event handling mode");
        return ESP_ERR_INVALID_ARG;
    }
    if (config->create_background_task &&
        (config->stack_size == 0 || config->task_priority == 0)) {
        return ESP_ERR_INVALID_ARG;
    }

    s_driver.cb = config->callback;
    s_driver.cb_arg = config->callback_arg;
    s_driver.stop_task = false;
    s_driver.common_handling = common;
    SLIST_INIT(&s_driver.devs);
    SLIST_INIT(&s_driver.streams);

    /* A fresh session: no device seen yet, the playback is allowed until blocked. */
    s_driver.playback_allowed = true;
    s_driver.session_valid = false;
    s_driver.session_attached = false;
    s_driver.session_dev = NULL;
    s_driver.session_addr = 0;
    s_driver.session_port = 0;
    s_driver.session_vid = 0;
    s_driver.session_pid = 0;
    s_driver.session_serial[0] = 0;
    s_driver.session_flags = 0;
    s_driver.session_attach_flags = 0;
    s_driver.session_attach_count = 0;
    s_driver.session_disconnect_count = 0;
    s_driver.session_reconnect_count = 0;

    usb_host_client_config_t client_cfg = { .is_synchronous = false, .max_num_event_msg = 8,
                                           .async = { .client_event_callback = client_event_cb,
                                                     .callback_arg = NULL, }, };
    esp_err_t ret = usb_host_client_register(&client_cfg, &s_driver.client);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Unable to register the USB client: %s", esp_err_to_name(ret));
        return ret;
    }

    /* The dispatch task exists in every mode: the device work and the
     * application callback must never run inside usb_host_client_handle_events(). */
    s_driver.stop_dispatch = false;
    s_driver.dispatch_task = NULL;
    s_driver.evt_q = xQueueCreate(8, sizeof(uac2_evt_t));
    s_driver.dispatch_done = xSemaphoreCreateBinary();
    if (s_driver.evt_q == NULL || s_driver.dispatch_done == NULL) {
        if (s_driver.evt_q != NULL) {
            vQueueDelete(s_driver.evt_q);
            s_driver.evt_q = NULL;
        }
        if (s_driver.dispatch_done != NULL) {
            vSemaphoreDelete(s_driver.dispatch_done);
            s_driver.dispatch_done = NULL;
        }
        usb_host_client_deregister(s_driver.client);
        return ESP_ERR_NO_MEM;
    }

    {
        const uint32_t stack = config->stack_size ? (uint32_t)config->stack_size : 4096U;
        const UBaseType_t prio = config->task_priority ? (UBaseType_t)config->task_priority : 5U;
        BaseType_t created = xTaskCreatePinnedToCore(dispatch_task, "uac2_evt", stack, NULL, prio,
                                                     &s_driver.dispatch_task, config->core_id);
        if (created != pdPASS) {
            vQueueDelete(s_driver.evt_q);
            vSemaphoreDelete(s_driver.dispatch_done);
            s_driver.evt_q = NULL;
            s_driver.dispatch_done = NULL;
            usb_host_client_deregister(s_driver.client);
            return ESP_ERR_NO_MEM;
        }
    }
    if (config->create_background_task) {
        s_driver.task_done = xSemaphoreCreateBinary();
        if (s_driver.task_done == NULL) {
            usb_host_client_deregister(s_driver.client);
            return ESP_ERR_NO_MEM;
        }
        BaseType_t created = xTaskCreatePinnedToCore(driver_task, "uac2", config->stack_size, NULL,
                                                     config->task_priority, &s_driver.task,
                                                     config->core_id);
        if (created != pdPASS) {
            vSemaphoreDelete(s_driver.task_done);
            s_driver.task_done = NULL;
            usb_host_client_deregister(s_driver.client);
            return ESP_ERR_NO_MEM;
        }
        s_driver.task_started = true;
    }

    s_driver.installed = true;
    ESP_LOGI(TAG, "UAC 2.0 host driver installed (%s event handling)",
             common ? "all-clients" : "per-client");
    return ESP_OK;
}

esp_err_t uac2_host_uninstall(void) {
    if (!s_driver.installed) {
        return ESP_OK;
    }
    if (!SLIST_EMPTY(&s_driver.streams)) {
        ESP_LOGE(TAG, "Close every stream before uninstalling the driver");
        return ESP_ERR_INVALID_STATE;
    }
    if (!SLIST_EMPTY(&s_driver.devs)) {
        ESP_LOGE(TAG, "Close the device with uac2_host_close_device() before uninstalling "
                      "the driver");
        return ESP_ERR_INVALID_STATE;
    }

    /* Stop the dispatch task first: it may be inside a control request, which
     * can only complete while the event pump is still running. */
    if (s_driver.dispatch_task != NULL) {
        s_driver.stop_dispatch = true;
        xSemaphoreTake(s_driver.dispatch_done, portMAX_DELAY);
        vSemaphoreDelete(s_driver.dispatch_done);
        s_driver.dispatch_done = NULL;
        s_driver.dispatch_task = NULL;
    }
    if (s_driver.task_started) {
        s_driver.stop_task = true;
        usb_host_client_unblock(s_driver.client);
        xSemaphoreTake(s_driver.task_done, portMAX_DELAY);
        vSemaphoreDelete(s_driver.task_done);
        s_driver.task_done = NULL;
        s_driver.task_started = false;
    }
    if (s_driver.evt_q != NULL) {
        vQueueDelete(s_driver.evt_q);
        s_driver.evt_q = NULL;
    }

    esp_err_t ret = usb_host_client_deregister(s_driver.client);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Unable to deregister the USB client: %s", esp_err_to_name(ret));
        return ret;
    }

    s_driver.installed = false;
    s_driver.client = NULL;
    return ESP_OK;
}

esp_err_t uac2_host_handle_events(TickType_t timeout) {
    if (!s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_driver.common_handling) {
        ESP_LOGE(TAG, "Use usb_host_common_clients_handle_events() in all-clients mode");
        return ESP_ERR_INVALID_STATE;
    }
    return usb_host_client_handle_events(s_driver.client, timeout);
}

esp_err_t uac2_host_get_device_info(uac2_dev_handle_t dev, uac2_device_info_t *info) {
    if (dev == NULL || info == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *info = dev->info;
    return ESP_OK;
}

esp_err_t uac2_host_close_device(uac2_dev_handle_t dev) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }

    /* The device has to be one the driver still knows. */
    uac2_dev_handle_t known = NULL;
    SLIST_FOREACH(known, &s_driver.devs, entry) {
        if (known == dev) {
            break;
        }
    }
    if (known != dev) {
        ESP_LOGE(TAG, "The device is not open any more");
        return ESP_ERR_INVALID_STATE;
    }

    /* A device with open streams belongs to the application. */
    uac2_stream_handle_t stream;
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev) {
            ESP_LOGE(TAG, "Close every stream of the device before closing the device");
            return ESP_ERR_INVALID_STATE;
        }
    }

    /* The USB Host library refuses to close a device that still owns a control transfer
     * and asserts that none is in flight, so a blocked channel needs an unplug. */
    if (!uac2_ctrl_channel_idle(dev)) {
        ESP_LOGE(TAG, "The control channel of the device is blocked; unplug the device "
                      "before closing it");
        return ESP_ERR_INVALID_STATE;
    }
    return dev_close_now(dev);
}

esp_err_t uac2_host_get_stream_count(uac2_dev_handle_t dev, uint8_t *num) {
    if (dev == NULL || num == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *num = dev->num_streams;
    return ESP_OK;
}

esp_err_t uac2_host_get_stream_info(uac2_dev_handle_t dev, uint8_t index,
                                    uac2_stream_info_t *info) {
    if (dev == NULL || info == NULL || index >= dev->num_streams) {
        return ESP_ERR_INVALID_ARG;
    }
    *info = dev->streams[index].info;
    return ESP_OK;
}

esp_err_t uac2_host_get_alt_info(uac2_dev_handle_t dev, uint8_t iface, uint8_t index,
                                 uac2_alt_info_t *info) {
    if (dev == NULL || info == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0; i < dev->num_streams; i++) {
        const uac2_stream_desc_t *stream = &dev->streams[i];
        if (stream->info.iface == iface) {
            if (index >= stream->num_alts) {
                return ESP_ERR_INVALID_ARG;
            }
            *info = stream->alts[index].info;
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t uac2_host_find_stream(uac2_dev_handle_t dev, uac2_dir_t dir, uint8_t *index) {
    if (dev == NULL || index == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0; i < dev->num_streams; i++) {
        if (dev->streams[i].info.dir == (uint8_t)dir) {
            *index = i;
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t uac2_host_get_session_info(uac2_session_info_t *info) {
    if (info == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(info, 0, sizeof(*info));
    drv_enter();
    info->addr = s_driver.session_addr;
    info->port = s_driver.session_port;
    info->vid = s_driver.session_vid;
    info->pid = s_driver.session_pid;
    strncpy(info->serial, s_driver.session_serial, sizeof(info->serial) - 1);
    info->attach_count = s_driver.session_attach_count;
    info->disconnect_count = s_driver.session_disconnect_count;
    info->reconnect_count = s_driver.session_reconnect_count;
    info->playback_allowed = s_driver.playback_allowed;
    drv_exit();

    info->state = session_state();
    info->flags = s_driver.session_flags;
    return ESP_OK;
}

esp_err_t uac2_host_set_playback_allowed(bool allowed) {
    if (!s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }

    drv_enter();
    s_driver.playback_allowed = allowed;
    drv_exit();
    ESP_LOGI(TAG, "The playback is %s", allowed ? "allowed" : "blocked");
    return ESP_OK;
}

bool uac2_host_get_playback_allowed(void) {
    return s_driver.playback_allowed;
}

esp_err_t uac2_host_printf_device_info(uac2_dev_handle_t dev) {
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* The report is a pure function of the model: the driver builds the view
     * it needs and hands the formatting to uac2_report.c. */
    uac2_report_alt_t alts[UAC2_MAX_STREAMS][UAC2_MAX_ALTS];
    uac2_report_stream_t streams[UAC2_MAX_STREAMS];
    memset(alts, 0, sizeof(alts));
    memset(streams, 0, sizeof(streams));
    const uint8_t num_streams = (dev->num_streams > UAC2_MAX_STREAMS)
                                    ? (uint8_t)UAC2_MAX_STREAMS : dev->num_streams;
    for (uint8_t s = 0; s < num_streams; s++) {
        const uac2_stream_desc_t *src = &dev->streams[s];
        streams[s].info = src->info;
        streams[s].num_alts = (src->num_alts > UAC2_MAX_ALTS)
                                  ? (uint8_t)UAC2_MAX_ALTS : src->num_alts;
        streams[s].alts = alts[s];
        for (uint8_t a = 0; a < streams[s].num_alts; a++) {
            alts[s][a].info = &src->alts[a].info;
            alts[s][a].ep_addr = src->alts[a].ep_addr;
        }
    }

    const uac2_report_device_t view = { .info = &dev->info, .ac = &dev->ac,
                                        .num_streams = num_streams, .streams = streams, };
    /* Measure first: a device with many entities and alternate settings does
     * not fit a fixed buffer, and a truncated report loses its footer. */
    const size_t needed = uac2_report_format(&view, NULL, 0);
    char *buf = malloc(needed + 1U);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    uac2_report_format(&view, buf, needed + 1U);
    printf("%s", buf);
    free(buf);
    return ESP_OK;
}

/**
 * @brief Build a rate range from the frequencies an AudioStreaming interface declares.
 * The format descriptors of every alternate setting are consulted and their
 * bounds are merged, which yields the envelope of rates the interface accepts.
 * @return true when at least one alternate setting declared a frequency.
 */
static bool find_stream_rate_range(uac2_dev_handle_t dev, uint8_t iface, uac2_rate_range_t *range) {
    uint32_t lo = 0;
    uint32_t hi = 0;

    for (uint8_t s = 0; s < dev->num_streams; s++) {
        const uac2_stream_desc_t *stream = &dev->streams[s];
        if (stream->info.iface != iface) {
            continue;
        }
        for (uint8_t a = 0; a < stream->num_alts; a++) {
            const uac2_alt_info_t *alt = &stream->alts[a].info;
            if (alt->rate_min == 0) {
                continue;
            }
            if (lo == 0 || alt->rate_min < lo) {
                lo = alt->rate_min;
            }
            if (alt->rate_max > hi) {
                hi = alt->rate_max;
            }
        }
    }
    if (lo == 0 || hi == 0) {
        return false;
    }

    range->min = lo;
    range->max = (hi < lo) ? lo : hi;
    range->res = 0;
    return true;
}

static const uac2_stream_desc_t *stream_desc_by_iface(const uac2_dev_handle_t dev, uint8_t iface,
                                                      uint8_t *stream_index) {
    for (uint8_t i = 0; i < dev->num_streams; i++) {
        if (dev->streams[i].info.iface == iface) {
            if (stream_index != NULL) {
                *stream_index = i;
            }
            return &dev->streams[i];
        }
    }
    return NULL;
}

static uint8_t clock_of_iface(const uac2_dev_handle_t dev, uint8_t iface) {
    const uac2_stream_desc_t *stream = stream_desc_by_iface(dev, iface, NULL);
    if (stream == NULL || stream->num_alts == 0) {
        return 0;
    }

    for (uint8_t a = 0; a < stream->num_alts; a++) {
        if (stream->alts[a].info.clock_id != 0) {
            return stream->alts[a].info.clock_id;
        }
    }
    return 0;
}

#if !CONFIG_UAC2_DISABLE_UAC1
/**
 * @brief The streaming endpoint that carries the rate of a UAC 1.0 interface.
 * UAC 1.0 has no clock entity, so the rate belongs to the data endpoint of the
 * active alternate setting; the setting with the highest rate has the biggest packet.
 */
static const uac2_alt_t *v1_rate_alt(const uac2_dev_handle_t dev, uint8_t iface) {
    const uac2_stream_desc_t *stream = stream_desc_by_iface(dev, iface, NULL);
    if (stream == NULL) {
        return NULL;
    }

    const uac2_alt_t *best = NULL;
    for (uint8_t a = 0; a < stream->num_alts; a++) {
        const uac2_alt_t *alt = &stream->alts[a];
        if (alt->info.rate_min == 0) {
            continue;
        }
        if (best == NULL || alt->info.rate_max > best->info.rate_max) {
            best = alt;
        }
    }
    return best;
}
/**
 * @brief Merge the declared frequencies of every alternate setting of an interface.
 * A UAC 1.0 device that declares a discrete list is treated as its envelope here;
 * negotiation refines it with the endpoint's own GET_MIN/GET_MAX, and the read-back
 * after SET_CUR catches whatever is left.
 */
static bool v1_rate_envelope(const uac2_dev_handle_t dev, uint8_t iface, uac2_rate_range_t *range) {
    const uac2_stream_desc_t *stream = stream_desc_by_iface(dev, iface, NULL);
    if (stream == NULL) {
        return false;
    }
    uint32_t lo = 0;
    uint32_t hi = 0;

    for (uint8_t a = 0; a < stream->num_alts; a++) {
        const uac2_alt_info_t *alt = &stream->alts[a].info;
        if (alt->rate_min == 0) {
            continue;
        }
        if (lo == 0 || alt->rate_min < lo) {
            lo = alt->rate_min;
        }
        if (alt->rate_max > hi) {
            hi = alt->rate_max;
        }
    }
    if (lo == 0) {
        return false;
    }

    range->min = lo;
    range->max = (hi < lo) ? lo : hi;
    range->res = 0;
    return true;
}
#endif /* !CONFIG_UAC2_DISABLE_UAC1 */

esp_err_t uac2_host_get_clock_info(uac2_dev_handle_t dev, uint8_t iface, uac2_clock_info_t *info) {
    if (dev == NULL || info == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    /* A UAC 1.0 function has no Clock Source entity. Report the endpoint's rate
     * control in the same structure, so callers do not care about the release. */
#if !CONFIG_UAC2_DISABLE_UAC1
    if (dev->is_v1) {
        memset(info, 0, sizeof(*info));
        const uac2_alt_t *alt = v1_rate_alt(dev, iface);
        if (alt == NULL) {
            ESP_LOGW(TAG, "Interface %u declares no sampling frequency", iface);
            return ESP_ERR_NOT_FOUND;
        }
        info->clock_id = 0;
        info->clock_type = alt->info.freq_ctrl_supported ? UAC2_CLOCK_TYPE_PROGRAMMABLE
                                                        : UAC2_CLOCK_TYPE_FIXED;
        info->freq_readable = alt->info.freq_ctrl_supported;
        info->freq_writable = alt->info.freq_ctrl_supported;
        uac2_rate_range_t range;
        if (alt->info.freq_ctrl_supported &&
            uac2_ctrl_v1_get_ep_rate_range(dev, iface, alt->ep_addr, &range) == ESP_OK) {
            info->ranges[0] = range;
            info->num_ranges = 1;
        } else if (v1_rate_envelope(dev, iface, &range)) {
            info->ranges[0] = range;
            info->num_ranges = 1;
        }
        if (info->num_ranges == 0) {
            ESP_LOGW(TAG, "Interface %u reports no usable range", iface);
            return ESP_ERR_NOT_FOUND;
        }
        return ESP_OK;
    }
#endif /* !CONFIG_UAC2_DISABLE_UAC1 */

    uint8_t clock_id = clock_of_iface(dev, iface);
    if (clock_id == 0) {
        ESP_LOGW(TAG, "Interface %u has no resolvable clock source", iface);
        return ESP_ERR_NOT_FOUND;
    }
    const uac2_entity_t *cs = uac2_desc_find_entity(&dev->ac, clock_id);
    if (cs == NULL || cs->subtype != UAC2_AC_CLOCK_SOURCE) {
        return ESP_ERR_NOT_FOUND;
    }

    memset(info, 0, sizeof(*info));
    info->clock_id = clock_id;
    info->sync_to_sof = (cs->clock_type & UAC2_CLOCK_SYNC_TO_SOF) != 0;
    info->clock_type = cs->clock_type & UAC2_CLOCK_TYPE_MASK;
    info->freq_readable = UAC2_CTRL_READABLE(cs->bm_controls, UAC2_CS_SAM_FREQ_CONTROL);
    info->freq_writable = UAC2_CTRL_WRITABLE(cs->bm_controls, UAC2_CS_SAM_FREQ_CONTROL);
    info->valid_readable = UAC2_CTRL_READABLE(cs->bm_controls, UAC2_CS_CLOCK_VALID_CONTROL);

    esp_err_t ret = uac2_ctrl_get_clock_ranges(dev, dev->ac.iface, clock_id, info->ranges,
                                               UAC2_MAX_RATE_RANGES, &info->num_ranges,
                                               &info->ranges_truncated);
    if (ret != ESP_OK) {
        /* Not every device implements RANGE; the current rate is still readable. */
        ESP_LOGD(TAG, "Clock %u does not report a RANGE: %s", clock_id, esp_err_to_name(ret));
        info->num_ranges = 0;
        uint32_t current = 0;
        if (uac2_ctrl_get_clock_rate(dev, dev->ac.iface, clock_id, &current) == ESP_OK &&
            current) {
            info->ranges[0].min = current;
            info->ranges[0].max = current;
            info->ranges[0].res = 0;
            info->num_ranges = 1;
        }
    }
    return ESP_OK;
}

esp_err_t uac2_host_get_rate(uac2_dev_handle_t dev, uint8_t iface, uint32_t *rate) {
    if (dev == NULL || rate == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }
#if !CONFIG_UAC2_DISABLE_UAC1
    if (dev->is_v1) {
        const uac2_alt_t *alt = v1_rate_alt(dev, iface);
        if (alt == NULL) {
            return ESP_ERR_NOT_FOUND;
        }
        if (alt->info.freq_ctrl_supported) {
            esp_err_t ret = uac2_ctrl_v1_get_ep_rate(dev, iface, alt->ep_addr, rate);
            if (ret == ESP_OK && *rate != 0) {
                return ESP_OK;
            }
        }
        /* A fixed endpoint cannot be read; the declared single rate is the answer. */
        if (alt->info.rate_min != 0 && alt->info.rate_min == alt->info.rate_max) {
            *rate = alt->info.rate_min;
            return ESP_OK;
        }
        return ESP_ERR_NOT_SUPPORTED;
    }
#endif /* !CONFIG_UAC2_DISABLE_UAC1 */

    uint8_t clock_id = clock_of_iface(dev, iface);
    if (clock_id == 0) {
        return ESP_ERR_NOT_FOUND;
    }
    return uac2_ctrl_get_clock_rate(dev, dev->ac.iface, clock_id, rate);
}

esp_err_t uac2_host_negotiate_rate(uac2_dev_handle_t dev, uint8_t iface,
                                   const uac2_rate_request_t *req, uac2_rate_result_t *res) {
    if (dev == NULL || req == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    uac2_rate_result_t result = { .requested_rate = req->preferred_rate, .rate = 0,
                                  .written = false, .clock_valid = true, .clamped = false, };

    /* A streaming interface must be idle while its clock is reprogrammed
     * (audio20.pdf 3.16.3: the valid alternate settings depend on the clock). */
    uac2_stream_handle_t stream;
    SLIST_FOREACH(stream, &s_driver.streams, entry) {
        if (stream->dev == dev && stream->params.iface == iface && stream->running) {
            ESP_LOGE(TAG, "Interface %u is streaming; stop it before changing the rate", iface);
            return ESP_ERR_INVALID_STATE;
        }
    }

    uac2_clock_info_t clock;
    esp_err_t ret = uac2_host_get_clock_info(dev, iface, &clock);
    if (ret != ESP_OK) {
        return ret;
    }

    uint32_t target = 0;
    if (clock.num_ranges > 0) {
        ret = uac2_pick_rate(clock.ranges, clock.num_ranges, req, &target);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "No supported rate matches the request");
            if (res != NULL) {
                *res = result;
            }
            return ret;
        }
    } else if (req->preferred_rate != 0) {
        /* The clock source exposes no RANGE, which is common on devices that only
         * implement GET/SET CUR. Fall back to the frequencies the format descriptors
         * declare, so the request is validated against what the endpoint can carry.
         * If the device declares nothing either, the request is used as is. */
        uac2_rate_range_t range;
        if (find_stream_rate_range(dev, iface, &range)) {
            ret = uac2_pick_rate(&range, 1, req, &target);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Interface %u: no endpoint rate matches the request", iface);
                if (res != NULL) {
                    *res = result;
                }
                return ret;
            }
        } else {
            target = req->preferred_rate;
        }
    } else {
        if (res != NULL) {
            *res = result;
        }
        return ESP_ERR_NOT_FOUND;
    }

    result.rate = target;
    /* UAC 1.0 keeps the rate on the endpoint, so the write and the read-back
     * go through the endpoint sampling frequency request, not a Clock Source. */
#if !CONFIG_UAC2_DISABLE_UAC1
    if (dev->is_v1) {
        const uac2_alt_t *alt = v1_rate_alt(dev, iface);
        if (alt == NULL) {
            if (res != NULL) {
                *res = result;
            }
            return ESP_ERR_NOT_FOUND;
        }
        if (!clock.freq_writable) {
            /* Fixed endpoint: only one rate is possible, report the declared one. */
            result.rate = (alt->info.rate_min != 0) ? alt->info.rate_min : target;
            result.clamped = (result.rate != target);
        } else {
            ret = uac2_ctrl_v1_set_ep_rate(dev, iface, alt->ep_addr, target);
            if (ret == ESP_OK) {
                result.written = true;
                uint32_t actual = 0;
                if (uac2_ctrl_v1_get_ep_rate(dev, iface, alt->ep_addr, &actual) == ESP_OK &&
                    actual != 0) {
                    result.rate = actual;
                    result.clamped = (actual != target);
                }
            } else if (ret != ESP_ERR_NOT_SUPPORTED) {
                if (res != NULL) {
                    *res = result;
                }
                return ret;
            } else {
                result.clamped = true;
            }
        }
        ESP_LOGI(TAG, "Interface %u rate negotiated: requested %" PRIu32
                      " Hz, endpoint reports %" PRIu32 " Hz%s",
                 iface, req->preferred_rate, result.rate,
                 result.clamped ? " (clamped)" : "");
        if (res != NULL) {
            *res = result;
        }
        return ESP_OK;
    }
#endif /* !CONFIG_UAC2_DISABLE_UAC1 */

    if (!clock.freq_writable) {
        /* Fixed or read-only clock: the device decides. Report what it runs at. */
        uint32_t actual = 0;
        if (clock.freq_readable && uac2_ctrl_get_clock_rate(dev, dev->ac.iface, clock.clock_id,
                                                            &actual) == ESP_OK) {
            result.rate = actual;
            result.clamped = (actual != target);
        } else {
            result.clamped = (target != req->preferred_rate && req->preferred_rate != 0);
        }
    } else {
        ret = uac2_ctrl_set_clock_rate(dev, dev->ac.iface, clock.clock_id, target);
        if (ret == ESP_OK) {
            result.written = true;
            /* Read the value back: a device may adjust the requested rate. */
            uint32_t actual = 0;
            if (uac2_ctrl_get_clock_rate(dev, dev->ac.iface, clock.clock_id, &actual) == ESP_OK &&
                actual != 0) {
                result.rate = actual;
                result.clamped = (actual != target);
            }
        } else if (ret != ESP_ERR_NOT_SUPPORTED) {
            if (res != NULL) {
                *res = result;
            }
            return ret;
        } else {
            result.clamped = true;
        }
    }

    if (clock.valid_readable) {
        bool valid = true;
        if (uac2_ctrl_get_clock_valid(dev, dev->ac.iface, clock.clock_id, &valid) == ESP_OK) {
            result.clock_valid = valid;
        }
    }

    ESP_LOGI(TAG, "Interface %u rate negotiated: requested %" PRIu32 " Hz, clock %" PRIu32 " Hz%s",
             iface, req->preferred_rate, result.rate,
             result.clock_valid ? "" : " (clock reported invalid)");
    if (res != NULL) {
        *res = result;
    }
    return ESP_OK;
}

/**
 * @brief Choose the alternate setting that best matches a request.
 * A setting is only a candidate when its endpoint can carry the requested rate
 * at all; picking one that cannot would overrun the bus on every service period
 * instead of failing cleanly.
 */
static esp_err_t select_alt(const uac2_dev_handle_t dev, const uac2_stream_desc_t *stream,
                            const uac2_stream_config_t *cfg, uint8_t *alt_index, uint32_t *rate) {
    const uac2_alt_t *best = NULL;
    uint8_t best_index = 0;
    int best_score = -1;

    for (uint8_t i = 0; i < stream->num_alts; i++) {
        const uac2_alt_t *alt = &stream->alts[i];
        int score = 0;
        if (cfg->alt != 0 && alt->info.alt != cfg->alt) {
            continue;
        }
        if (cfg->channels != 0 && alt->info.channels != cfg->channels) {
            continue;
        }
        if (cfg->bit_resolution != 0 && alt->info.bit_resolution != cfg->bit_resolution) {
            continue;
        }

        /* An endpoint the controller cannot schedule is not a candidate: the
         * periodic transfer list limits how many packets one transfer may carry,
         * and a full speed isochronous endpoint has to declare bInterval 1. */
        if (!uac2_isoc_interval_supported(dev->info.speed == UAC2_SPEED_HIGH, alt->info.interval)) {
            ESP_LOGD(TAG, "Alt %u declares bInterval %u, which this controller cannot schedule",
                     alt->info.alt, alt->info.interval);
            continue;
        }

        /* The rate this setting would run at: the request, or the highest rate
         * the setting declares when the caller left it open. */
        uint32_t rate = cfg->sample_rate;
        if (rate == 0) {
            rate = alt->info.rate_max != 0 ? alt->info.rate_max : 48000U;
        }
        /* A setting that declares its rates must include the requested one. */
        if (alt->info.rate_min != 0 && (rate < alt->info.rate_min || rate > alt->info.rate_max)) {
            continue;
        }
        const uint32_t periods =
            uac2_periods_per_second(dev->info.speed == UAC2_SPEED_HIGH, alt->info.interval);
        if (!uac2_payload_fits(rate, alt->info.channels, alt->info.subslot_size,
                               alt->info.max_packet_size, alt->info.packet_mult, periods)) {
            ESP_LOGD(TAG, "Alt %u cannot carry %" PRIu32 " Hz, skipping", alt->info.alt, rate);
            continue;
        }

        if (cfg->channels != 0) {
            score += 4;
        }
        if (cfg->bit_resolution != 0) {
            score += 4;
        }
        /* Prefer 16 bit PCM, the cheapest format that every device supports */
        if (alt->info.bit_resolution == 16) {
            score += 2;
        }
        if (alt->info.format_type == UAC2_FORMAT_TYPE_I) {
            score += 1;
        }
        /* Lower bandwidth is easier on the bus */
        if (alt->info.max_packet_size <= 256) {
            score += 1;
        }
        if (score > best_score) {
            best_score = score;
            best = alt;
            best_index = i;
        }
    }
    if (best == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    *alt_index = best_index;

    /* Report the caller's rate unchanged: when it is zero, uac2_stream_open()
     * resolves the concrete value from the clock source afterwards. */
    *rate = cfg->sample_rate;
    return ESP_OK;
}

esp_err_t uac2_stream_open(uac2_dev_handle_t dev, const uac2_stream_config_t *config,
                           uac2_stream_handle_t *stream_out) {
    if (dev == NULL || config == NULL || stream_out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *stream_out = NULL;
    if (!s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }
    if (dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t stream_index = 0;
    const uac2_stream_desc_t *desc = stream_desc_by_iface(dev, config->iface, &stream_index);
    if (desc == NULL) {
        ESP_LOGE(TAG, "Interface %u is not an AudioStreaming interface of this device",
                 config->iface);
        return ESP_ERR_NOT_FOUND;
    }

    /* The application may have blocked the playback: a device that comes back
     * must not make noise until the application allows it again. The gate is
     * about the playback only, the capture streams are not affected. */
    if (desc->info.dir == (uint8_t)UAC2_DIR_TX && !s_driver.playback_allowed) {
        ESP_LOGW(TAG, "The playback is blocked by the application");
        return ESP_ERR_INVALID_STATE;
    }

    /* Only one stream may own an interface at a time. */
    uac2_stream_handle_t existing;
    SLIST_FOREACH(existing, &s_driver.streams, entry) {
        if (existing->dev == dev && existing->params.iface == config->iface) {
            ESP_LOGE(TAG, "Interface %u is already open", config->iface);
            return ESP_ERR_INVALID_STATE;
        }
    }

    uint8_t alt_index = 0;
    uint32_t rate = 0;
    esp_err_t ret = select_alt(dev, desc, config, &alt_index, &rate);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "No alternate setting of interface %u matches the request", config->iface);
        return ret;
    }

    const uac2_alt_t *alt = &desc->alts[alt_index];
    if (alt->info.channels == 0 || alt->info.channels > UAC2_MAX_CHANNELS) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    const bool high_speed = (dev->info.speed == UAC2_SPEED_HIGH);
    /* The controller builds one descriptor per packet and interval, and its periodic
     * transfer list holds 61 usable slots, so one transfer is limited by the interval. */
    const uint32_t packets_limit = uac2_isoc_packets_limit(high_speed, alt->info.interval);
    if (packets_limit == 0U) {
        ESP_LOGE(TAG, "Alt %u declares bInterval %u, which does not fit "
                      "the controller's transfer list",
                 alt->info.alt, alt->info.interval);
        return ESP_ERR_INVALID_SIZE;
    }

    uac2_stream_handle_t s = calloc(1, sizeof(struct uac2_stream_s));
    if (s == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s->dev = dev;
    s->cfg = *config;
    s->dir = (uac2_dir_t)desc->info.dir;
    s->alt_index = alt_index;
    s->alt_info = alt->info;
    s->ep_addr = alt->ep_addr;
    s->frame_size = (uint32_t)alt->info.channels * alt->info.subslot_size;
    s->lock = xSemaphoreCreateMutex();
    s->sem = xSemaphoreCreateCounting(255, 0);
    if (s->lock == NULL || s->sem == NULL) {
        uac2_stream_free_resources(s);
        free(s);
        return ESP_ERR_NO_MEM;
    }

    /* The service period rate comes from the pure module, so the setting that
     * was chosen and the stream that is opened always agree on it. */
    uint32_t periods = uac2_periods_per_second(high_speed, alt->info.interval);
    if (periods == 0) {
        periods = 1;
    }

    uac2_clock_info_t clock;
    bool have_clock = (uac2_host_get_clock_info(dev, config->iface, &clock) == ESP_OK);
    s->clock_writable = have_clock && clock.freq_writable;

    if (rate == 0) {
        if (have_clock && clock.num_ranges > 0) {
            /* Use the rate the device currently runs at when it is supported,
             * otherwise the lowest supported rate. */
            uint32_t current = 0;
            if (uac2_ctrl_get_clock_rate(dev, dev->ac.iface, clock.clock_id, &current) == ESP_OK &&
                current != 0) {
                uac2_rate_request_t req = { .preferred_rate = current, .exact_only = false };
                if (uac2_pick_rate(clock.ranges, clock.num_ranges, &req, &rate) != ESP_OK) {
                    rate = current;
                }
            }
            if (rate == 0) {
                rate = clock.ranges[0].min;
            }
        } else {
            rate = 48000;     /* most common default */
        }
    }

    if (s->clock_writable) {
        esp_err_t set_ret = uac2_ctrl_set_clock_rate(dev, dev->ac.iface, clock.clock_id, rate);
        if (set_ret == ESP_OK) {
            uint32_t actual = 0;
            if (uac2_ctrl_get_clock_rate(dev, dev->ac.iface, clock.clock_id, &actual) == ESP_OK &&
                actual != 0) {
                rate = actual;
            }
        } else if (set_ret != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGW(TAG, "Unable to program the clock: %s", esp_err_to_name(set_ret));
        }
    }

    s->params.iface = config->iface;
    s->params.alt = alt->info.alt;
    s->params.channels = alt->info.channels;
    s->params.subslot_size = alt->info.subslot_size;
    s->params.bit_resolution = alt->info.bit_resolution;
    s->params.dir = (uint8_t)s->dir;
    s->params.sample_rate = rate;
    s->params.max_packet_size = alt->info.max_packet_size;
    s->params.interval = alt->info.interval;
    uac2_pacing_init(&s->pacing, rate, periods);
    s->frames_per_packet = rate / periods;
    s->periods_per_second = periods;

    /* Byte budget of one service period. An IN endpoint decides what it sends,
     * so the endpoint maximum is used as it is. An OUT endpoint only carries
     * what the pacing generator produces, and the pacing follows the device
     * clock, which is accepted up to a factor of two away from nominal. The
     * endpoint maximum is usually sized for a rate this stream does not use, so
     * paying for it in every transfer buffer would waste DMA memory. */
    const uint32_t nominal_bytes = (s->frames_per_packet + 1U) * s->frame_size;
    uint32_t budget = (s->frames_per_packet * 2U + 2U) * s->frame_size;
    if (s->dir == UAC2_DIR_RX && alt->info.max_packet_size != 0) {
        budget = alt->info.max_packet_size;
    }
    if (alt->info.max_packet_size != 0 && budget > alt->info.max_packet_size) {
        budget = alt->info.max_packet_size;
    }
    if (budget < nominal_bytes) {
        budget = nominal_bytes;
    }
    s->period_bytes = budget;
    s->params.num_urbs = config->num_urbs ? config->num_urbs : UAC2_DEFAULT_NUM_URBS;
    if (s->params.num_urbs > 8) {
        s->params.num_urbs = 8;
    }

    /* The application round trip decides the real rate of a stream, so the buffering is
     * sized in time: a high speed endpoint runs eight times the service periods. */
    uint32_t per_urb = config->packets_per_urb ? config->packets_per_urb
                                               : UAC2_DEFAULT_PACKETS_PER_URB;
    if (per_urb == 0U) {
        const uint32_t wanted = (periods * (uint32_t)UAC2_BUFFER_MS) / 1000U;
        per_urb = (wanted + s->params.num_urbs - 1U) / s->params.num_urbs;
    }
    if (per_urb < 1U) {
        per_urb = 1U;
    }
    if (per_urb > packets_limit) {
        per_urb = packets_limit;
    }
    s->params.packets_per_urb = (uint8_t)per_urb;

    /* The requested payload must fit into one service period. */
    uint32_t needed = (s->frames_per_packet + 1U) * s->frame_size;
    if (alt->info.max_packet_size != 0 && needed > alt->info.max_packet_size) {
        ESP_LOGE(TAG, "%" PRIu32 " Hz x %u ch x %u byte needs %" PRIu32
                      " bytes per period but the endpoint accepts %u",
                 rate, alt->info.channels, alt->info.subslot_size, needed,
                 alt->info.max_packet_size);
        uac2_stream_free_resources(s);
        free(s);
        return ESP_ERR_INVALID_SIZE;
    }
    s->num_urbs = s->params.num_urbs;
    s->packets_per_urb = s->params.packets_per_urb;
    s->urb_count = s->num_urbs;
    s->cb = config->callback;
    s->cb_arg = config->callback_arg;

    /* Explicit feedback is only meaningful for an asynchronous endpoint and
     * only when the driver is allowed to poll the feedback endpoint. */
    s->feedback_enabled = alt->info.has_feedback_ep &&
        alt->info.sync_type == UAC2_SYNC_ASYNCHRONOUS && s->dir == UAC2_DIR_TX &&
        !(config->flags & UAC2_STREAM_FLAG_NO_FEEDBACK);
    s->feedback_ep = alt->info.feedback_ep;
    s->fb_shift = INT8_MIN;

    ret = usb_host_interface_claim(dev->client, dev->dev_hdl, config->iface, alt->info.alt);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Unable to claim interface %u alt %u: %s", config->iface, alt->info.alt,
                 esp_err_to_name(ret));
        uac2_stream_free_resources(s);
        free(s);
        return ret;
    }
    s->claimed = true;

    ret = uac2_stream_alloc_urbs(s);
    if (ret != ESP_OK) {
        usb_host_interface_release(dev->client, dev->dev_hdl, config->iface);
        uac2_stream_free_resources(s);
        free(s);
        return ret;
    }

    drv_enter();
    SLIST_INSERT_HEAD(&s_driver.streams, s, entry);
    dev->num_open_streams++;
    drv_exit();

    ESP_LOGI(TAG, "Interface %u alt %u: %u ch x %u bit @ %" PRIu32 " Hz, %u URBs x %u periods%s",
             s->params.iface, s->params.alt, s->params.channels, s->params.bit_resolution,
             s->params.sample_rate, s->num_urbs, s->packets_per_urb,
             s->feedback_enabled ? ", explicit feedback" : "");
    *stream_out = s;
    if (config->flags & UAC2_STREAM_FLAG_SUSPENDED) {
        return ESP_OK;
    }
    ret = uac2_stream_start_internal(s);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Unable to start the stream: %s", esp_err_to_name(ret));
        uac2_stream_close(s);
        *stream_out = NULL;
        return ret;
    }
    return ESP_OK;
}

esp_err_t uac2_stream_close(uac2_stream_handle_t stream) {
    if (stream == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_driver.installed) {
        return ESP_ERR_INVALID_STATE;
    }

    uac2_stream_stop_internal(stream);
    drv_enter();
    SLIST_REMOVE(&s_driver.streams, stream, uac2_stream_s, entry);
    if (stream->dev != NULL && stream->dev->num_open_streams > 0) {
        stream->dev->num_open_streams--;
    }
    drv_exit();

    uac2_dev_handle_t dev = stream->dev;
    const bool device_gone = (dev == NULL || dev->gone);
    const uint8_t iface = stream->params.iface;
    const bool claimed = stream->claimed;
    uac2_stream_free_resources(stream);
    free(stream);

    /* The interface has to be released even when the device is already gone.
     * usb_host_device_close() refuses to close a device whose interfaces are still
     * claimed (ESP_ERR_INVALID_STATE), and a device that is never closed is never
     * freed - which keeps the root port from recovering and hot plug from working. */
    if (claimed && dev != NULL) {
        /* The library retires the transfers of a removed device asynchronously, so the
         * interface cannot be released while one of them is still in flight. A device
         * that is not freed keeps its endpoint wrappers, which stops the next device. */
        esp_err_t ret = ESP_OK;
        for (int attempt = 0; attempt < UAC2_CLOSE_RETRIES; attempt++) {
            ret = usb_host_interface_release(dev->client, dev->dev_hdl, iface);
            if (ret == ESP_OK || !device_gone) {
                break;
            }
            ESP_LOGW(TAG, "Interface %u release attempt %d failed: %s", iface, attempt + 1,
                     esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(UAC2_CLOSE_RETRY_DELAY_MS));
        }
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Unable to release interface %u: %s", iface, esp_err_to_name(ret));
        }
    }

    /* The device object is freed once its last stream is closed and the user
     * has acknowledged the disconnect. */
    if (device_gone && dev != NULL) {
        bool last = false;
        drv_enter();
        last = (dev->num_open_streams == 0);
        drv_exit();
        if (last) {
            return dev_close_now(dev);
        }
    }
    return ESP_OK;
}

esp_err_t uac2_stream_start(uac2_stream_handle_t stream) {
    if (stream == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev == NULL || stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }
    return uac2_stream_start_internal(stream);
}

esp_err_t uac2_stream_stop(uac2_stream_handle_t stream) {
    if (stream == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return uac2_stream_stop_internal(stream);
}

static const uac2_entity_t *stream_feature_unit(const uac2_stream_handle_t s) {
    if (s == NULL || s->dev == NULL) {
        return NULL;
    }
    const uac2_stream_desc_t *desc = stream_desc_by_iface(s->dev, s->params.iface, NULL);
    if (desc == NULL || !desc->info.has_feature_unit) {
        return NULL;
    }
    return uac2_desc_find_entity(&s->dev->ac, desc->info.feature_unit_id);
}

static const uac2_fu_t *stream_feature_unit_map(const uac2_stream_handle_t s) {
    if (s == NULL || s->dev == NULL) {
        return NULL;
    }
    const uac2_stream_desc_t *desc = stream_desc_by_iface(s->dev, s->params.iface, NULL);
    if (desc == NULL || !desc->info.has_feature_unit) {
        return NULL;
    }
    return uac2_desc_find_fu(&s->dev->ac, desc->info.feature_unit_id);
}
/**
 * @brief Control bitmap of one Feature Unit channel.
 * Channel 0 is the master channel, which lives in the entity itself; the other
 * channels live in the per channel map.
 */
static uint32_t fu_channel_bitmap(const uac2_fu_t *map, const uac2_entity_t *fu, uint8_t channel) {
    if (channel == 0) {
        return (fu != NULL) ? fu->bm_controls32 : 0;
    }
    if (map == NULL || channel >= map->num_channels || channel >= UAC2_DESC_FU_MAX_CHANNELS) {
        return 0;
    }
    return map->ch[channel];
}
/**
 * @brief Find the Feature Unit channel that carries a control.
 * The master channel comes first: a control that exists there is addressed through
 * it. The channels are only searched when the master has no such control, because
 * a device may expose mute or volume on the channels only.
 * @return The channel number (0 is the master channel) or -1.
 */
static int fu_channel_for(const uac2_fu_t *map, const uac2_entity_t *fu,
                           uint8_t control, bool writable) {
    const uint32_t master = (fu != NULL) ? fu->bm_controls32 : 0;
    const bool has_master = writable ? UAC2_CTRL_WRITABLE(master, control)
                                      : UAC2_CTRL_READABLE(master, control);

    if (has_master) {
        return 0;
    }
    if (map == NULL) {
        return -1;
    }

    for (uint8_t i = 1; i < map->num_channels && i < UAC2_DESC_FU_MAX_CHANNELS; i++) {
        const bool has = writable ? UAC2_CTRL_WRITABLE(map->ch[i], control)
                                  : UAC2_CTRL_READABLE(map->ch[i], control);
        if (has) {
            return (int)i;
        }
    }
    return -1;
}

esp_err_t uac2_host_get_valid_alt_settings(uac2_stream_handle_t stream, uint64_t *bitmap) {
    if (stream == NULL || stream->dev == NULL || bitmap == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }
    return uac2_ctrl_get_valid_alt_settings(stream->dev, stream->params.iface, bitmap);
}

esp_err_t uac2_host_get_ep_pitch(uac2_stream_handle_t stream, bool *enabled) {
    if (stream == NULL || stream->dev == NULL || enabled == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }
    if (stream->ep_addr == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    return uac2_ctrl_get_ep_pitch(stream->dev, stream->ep_addr, enabled);
}

uac2_ctrl_channel_state_t uac2_host_get_ctrl_channel_state(uac2_dev_handle_t dev) {
    if (dev == NULL) {
        return UAC2_CTRL_CHANNEL_UNKNOWN;
    }
    return (dev->ctrl_timeouts > 0) ? UAC2_CTRL_CHANNEL_BLOCKED : UAC2_CTRL_CHANNEL_OK;
}

esp_err_t uac2_host_get_alt_settings(uac2_dev_handle_t dev, uint8_t stream_index,
                                      uac2_alt_info_t *alts, uint8_t max_alts, uint8_t *count) {
    if (dev == NULL || alts == NULL || count == NULL || max_alts == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *count = 0;
    if (stream_index >= dev->num_streams) {
        return ESP_ERR_INVALID_ARG;
    }
    const uac2_stream_desc_t *desc = &dev->streams[stream_index];
    const bool high_speed = (dev->info.speed == UAC2_SPEED_HIGH);
    const uint8_t n = (desc->num_alts > max_alts) ? max_alts : desc->num_alts;
    uint8_t kept = 0;

    for (uint8_t i = 0; i < n; i++) {
        /* Only settings that can actually be opened are listed. */
        if (!uac2_isoc_interval_supported(high_speed, desc->alts[i].info.interval)) {
            continue;
        }
        alts[kept++] = desc->alts[i].info;
    }
    *count = kept;
    return ESP_OK;
}

esp_err_t uac2_host_set_mute(uac2_stream_handle_t stream, bool mute) {
    if (stream == NULL || stream->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const int master = fu_channel_for(map, fu, UAC2_FU_MUTE_CONTROL, true);
    if (master < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (master == 0) {
        return uac2_ctrl_set_feature_u8(stream->dev, stream->dev->ac.iface, fu->id,
                                        UAC2_FU_MUTE_CONTROL, 0, mute ? 1 : 0);
    }

    /* The master channel has no mute control: mute every channel that has one,
     * so that the whole stream follows the request. */
    esp_err_t ret = ESP_ERR_NOT_SUPPORTED;
    for (uint8_t ch = 1; ch < map->num_channels && ch < UAC2_DESC_FU_MAX_CHANNELS; ch++) {
        if (!UAC2_CTRL_WRITABLE(map->ch[ch], UAC2_FU_MUTE_CONTROL)) {
            continue;
        }
        const esp_err_t r = uac2_ctrl_set_feature_u8(stream->dev, stream->dev->ac.iface, fu->id,
                                                     UAC2_FU_MUTE_CONTROL, ch, mute ? 1 : 0);
        if (r == ESP_OK) {
            ret = ESP_OK;
        } else if (ret == ESP_OK) {
            ret = r;
        }
    }
    return ret;
}

esp_err_t uac2_host_get_mute(uac2_stream_handle_t stream, bool *mute) {
    if (stream == NULL || stream->dev == NULL || mute == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const int channel = fu_channel_for(map, fu, UAC2_FU_MUTE_CONTROL, false);
    if (channel < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    uint8_t value = 0;
    const esp_err_t ret = uac2_ctrl_get_feature_u8(stream->dev, stream->dev->ac.iface, fu->id,
                                                   UAC2_FU_MUTE_CONTROL,
                                                   (uint8_t)channel, &value);
    if (ret == ESP_OK) {
        *mute = (value != 0);
    }
    return ret;
}

esp_err_t uac2_host_set_mute_ch(uac2_stream_handle_t stream, uint8_t channel, bool mute) {
    if (stream == NULL || stream->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const uint32_t bitmap = fu_channel_bitmap(map, fu, channel);
    if (!UAC2_CTRL_WRITABLE(bitmap, UAC2_FU_MUTE_CONTROL)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return uac2_ctrl_set_feature_u8(stream->dev, stream->dev->ac.iface, fu->id,
                                    UAC2_FU_MUTE_CONTROL, channel, mute ? 1 : 0);
}

esp_err_t uac2_host_get_mute_ch(uac2_stream_handle_t stream, uint8_t channel, bool *mute) {
    if (stream == NULL || stream->dev == NULL || mute == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const uint32_t bitmap = fu_channel_bitmap(map, fu, channel);
    if (!UAC2_CTRL_READABLE(bitmap, UAC2_FU_MUTE_CONTROL)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    uint8_t value = 0;
    const esp_err_t ret = uac2_ctrl_get_feature_u8(stream->dev, stream->dev->ac.iface, fu->id,
                                                   UAC2_FU_MUTE_CONTROL, channel, &value);
    if (ret == ESP_OK) {
        *mute = (value != 0);
    }
    return ret;
}

esp_err_t uac2_host_set_volume_db(uac2_stream_handle_t stream, int16_t volume_db) {
    if (stream == NULL || stream->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const int master = fu_channel_for(map, fu, UAC2_FU_VOLUME_CONTROL, true);
    if (master < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (master == 0) {
        return uac2_ctrl_set_feature_s16(stream->dev, stream->dev->ac.iface, fu->id,
                                         UAC2_FU_VOLUME_CONTROL, 0, volume_db);
    }

    /* The master channel has no volume control: set every channel that has one,
     * so that the whole stream follows the request. */
    esp_err_t ret = ESP_ERR_NOT_SUPPORTED;
    for (uint8_t ch = 1; ch < map->num_channels && ch < UAC2_DESC_FU_MAX_CHANNELS; ch++) {
        if (!UAC2_CTRL_WRITABLE(map->ch[ch], UAC2_FU_VOLUME_CONTROL)) {
            continue;
        }
        const esp_err_t r = uac2_ctrl_set_feature_s16(stream->dev, stream->dev->ac.iface, fu->id,
                                                      UAC2_FU_VOLUME_CONTROL, ch, volume_db);
        if (r == ESP_OK) {
            ret = ESP_OK;
        } else if (ret == ESP_OK) {
            ret = r;
        }
    }
    return ret;
}

esp_err_t uac2_host_get_volume_db(uac2_stream_handle_t stream, int16_t *volume_db) {
    if (stream == NULL || stream->dev == NULL || volume_db == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const int channel = fu_channel_for(map, fu, UAC2_FU_VOLUME_CONTROL, false);
    if (channel < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return uac2_ctrl_get_feature_s16(stream->dev, stream->dev->ac.iface, fu->id,
                                     UAC2_FU_VOLUME_CONTROL, (uint8_t)channel, volume_db);
}

esp_err_t uac2_host_set_volume_db_ch(uac2_stream_handle_t stream, uint8_t channel,
                                       int16_t volume_db) {
    if (stream == NULL || stream->dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const uint32_t bitmap = fu_channel_bitmap(map, fu, channel);
    if (!UAC2_CTRL_WRITABLE(bitmap, UAC2_FU_VOLUME_CONTROL)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return uac2_ctrl_set_feature_s16(stream->dev, stream->dev->ac.iface, fu->id,
                                     UAC2_FU_VOLUME_CONTROL, channel, volume_db);
}

esp_err_t uac2_host_get_volume_db_ch(uac2_stream_handle_t stream, uint8_t channel,
                                      int16_t *volume_db) {
    if (stream == NULL || stream->dev == NULL || volume_db == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const uint32_t bitmap = fu_channel_bitmap(map, fu, channel);
    if (!UAC2_CTRL_READABLE(bitmap, UAC2_FU_VOLUME_CONTROL)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return uac2_ctrl_get_feature_s16(stream->dev, stream->dev->ac.iface, fu->id,
                                     UAC2_FU_VOLUME_CONTROL, channel, volume_db);
}

esp_err_t uac2_host_get_volume_range(uac2_stream_handle_t stream, int16_t *min_db,
                                     int16_t *max_db, int16_t *res_db) {
    if (stream == NULL || stream->dev == NULL || min_db == NULL || max_db == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const int channel = fu_channel_for(map, fu, UAC2_FU_VOLUME_CONTROL, false);
    if (channel < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return uac2_ctrl_get_feature_s16_range(stream->dev, stream->dev->ac.iface, fu->id,
                                           UAC2_FU_VOLUME_CONTROL, (uint8_t)channel,
                                           min_db, max_db, res_db);
}

esp_err_t uac2_host_get_volume_range_ch(uac2_stream_handle_t stream, uint8_t channel,
                                         int16_t *min_db, int16_t *max_db, int16_t *res_db) {
    if (stream == NULL || stream->dev == NULL || min_db == NULL || max_db == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (stream->dev->gone) {
        return ESP_ERR_INVALID_STATE;
    }

    const uac2_entity_t *fu = stream_feature_unit(stream);
    if (fu == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const uac2_fu_t *map = stream_feature_unit_map(stream);
    const uint32_t bitmap = fu_channel_bitmap(map, fu, channel);
    if (!UAC2_CTRL_READABLE(bitmap, UAC2_FU_VOLUME_CONTROL)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return uac2_ctrl_get_feature_s16_range(stream->dev, stream->dev->ac.iface, fu->id,
                                           UAC2_FU_VOLUME_CONTROL, channel,
                                           min_db, max_db, res_db);
}

esp_err_t uac2_host_set_volume(uac2_stream_handle_t stream, uint8_t volume) {
    if (stream == NULL || volume > 100) {
        return ESP_ERR_INVALID_ARG;
    }

    int16_t min_db = 0;
    int16_t max_db = 0;
    esp_err_t ret = uac2_host_get_volume_range(stream, &min_db, &max_db, NULL);
    if (ret != ESP_OK) {
        return ret;

    }
    int32_t span = (int32_t)max_db - (int32_t)min_db;
    int32_t value = (int32_t)min_db + (span * (int32_t)volume) / 100;
    if (value > INT16_MAX) {
        value = INT16_MAX;
    }
    if (value < INT16_MIN) {
        value = INT16_MIN;
    }
    return uac2_host_set_volume_db(stream, (int16_t)value);
}

esp_err_t uac2_host_get_volume(uac2_stream_handle_t stream, uint8_t *volume) {
    if (stream == NULL || volume == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int16_t min_db = 0;
    int16_t max_db = 0;
    esp_err_t ret = uac2_host_get_volume_range(stream, &min_db, &max_db, NULL);
    if (ret != ESP_OK) {
        return ret;

    }
    int16_t current = 0;
    ret = uac2_host_get_volume_db(stream, &current);
    if (ret != ESP_OK) {
        return ret;

    }
    int32_t span = (int32_t)max_db - (int32_t)min_db;
    if (span <= 0) {
        *volume = 100;
        return ESP_OK;
    }
    int32_t pct = ((int32_t)current - (int32_t)min_db) * 100 / span;
    if (pct < 0) {
        pct = 0;
    }
    if (pct > 100) {
        pct = 100;
    }
    *volume = (uint8_t)pct;
    return ESP_OK;
}
