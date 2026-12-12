/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Glue between the USB Host library and the pure descriptor parser: reads the
 * cached configuration descriptor of an enumerated device, hands it to
 * uac2_desc_parse() and copies the resulting model into the driver device.
 */

#include <string.h>
#include <stdlib.h>

#include "esp_check.h"
#include "esp_log.h"
#include "usb/usb_types_ch9.h"
#include "usb/usb_types_stack.h"
#include "uac2_priv.h"

static const char *TAG = "uac2_parse";

/** @brief Map the parser status onto the public unsupported reason. */
static uac2_unsupported_reason_t reason_from_status(uac2_desc_status_t status) {
    switch (status) {
    case UAC2_DESC_NOT_UAC2:        return UAC2_UNSUPPORTED_NOT_UAC2;
    case UAC2_DESC_NO_AC_INTERFACE: return UAC2_UNSUPPORTED_NO_AC_INTERFACE;
    case UAC2_DESC_NO_STREAM:       return UAC2_UNSUPPORTED_NO_STREAM;
    case UAC2_DESC_MALFORMED:       return UAC2_UNSUPPORTED_MALFORMED;
    default:                        return UAC2_UNSUPPORTED_MALFORMED;
    }
}

esp_err_t uac2_parse_device(uac2_dev_handle_t dev, uac2_unsupported_reason_t *reason) {
    if (reason != NULL) {
        *reason = UAC2_UNSUPPORTED_MALFORMED;
    }
    if (dev == NULL || dev->dev_hdl == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const usb_config_desc_t *cfg = NULL;
    esp_err_t ret = usb_host_get_active_config_descriptor(dev->dev_hdl, &cfg);
    if (ret != ESP_OK || cfg == NULL) {
        ESP_LOGW(TAG, "No active configuration descriptor: %s", esp_err_to_name(ret));
        return ESP_ERR_INVALID_STATE;
    }

    uac2_device_model_t model;
    uac2_desc_status_t status = UAC2_DESC_MALFORMED;
    ret = uac2_desc_parse((const uint8_t *)cfg, cfg->wTotalLength, &model, &status);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Descriptor parsing rejected the device: %s", esp_err_to_name(ret));
        if (reason != NULL) {
            *reason = reason_from_status(status);
        }
        return ret;
    }

    /* Copy the model into the driver device. The parser's own copy of the
     * class-specific AC chain is handed over to the device. */
    dev->ac = model.ac;
    dev->num_streams = model.num_streams;
    for (uint8_t i = 0; i < model.num_streams && i < UAC2_MAX_STREAMS; i++) {
        uac2_stream_desc_t *dst = &dev->streams[i];
        const uac2_desc_stream_t *src = &model.streams[i];

        dst->info.iface = src->iface;
        dst->info.dir = (src->dir != 0) ? UAC2_DIR_RX : UAC2_DIR_TX;
        dst->info.terminal_id = src->terminal_id;
        dst->info.terminal_type = src->terminal_type;
        dst->info.has_feature_unit = src->has_feature_unit;
        dst->info.feature_unit_id = src->feature_unit_id;
        dst->info.mute_supported = src->mute_supported;
        dst->info.volume_supported = src->volume_supported;
        dst->num_alts = (src->num_alts > UAC2_MAX_ALTS) ? UAC2_MAX_ALTS : src->num_alts;

        for (uint8_t a = 0; a < dst->num_alts; a++) {
            const uac2_desc_alt_t *sa = &src->alts[a];
            uac2_alt_t *da = &dst->alts[a];

            memset(da, 0, sizeof(*da));
            da->info.alt = sa->alt;
            da->info.format_type = sa->format_type;
            da->info.channels = sa->channels;
            da->info.subslot_size = sa->subslot_size;
            da->info.bit_resolution = sa->bit_resolution;
            da->info.sync_type = sa->sync_type;
            da->info.terminal_link = sa->terminal_link;
            da->info.clock_id = sa->clock_id;
            da->info.max_packet_size = sa->max_packet_size;
            da->info.packet_mult = sa->packet_mult;
            da->info.interval = sa->interval;
            da->info.formats = sa->formats;
            da->info.rate_min = sa->rate_min;
            da->info.rate_max = sa->rate_max;
            da->info.num_rates = sa->num_rates;
            da->info.rates_continuous = sa->rates_continuous;
            da->info.lock_delay = sa->lock_delay;
            da->info.lock_delay_units = sa->lock_delay_units;
            da->info.max_packets_only = sa->max_packets_only;
            da->info.implicit_feedback = sa->implicit_feedback;
            da->info.has_feedback_ep = sa->has_feedback_ep;
            da->info.feedback_ep = sa->feedback_ep;
            da->info.freq_ctrl_supported = sa->freq_ctrl_supported;

            da->has_as_general = sa->has_as_general;
            da->has_format_desc = sa->has_format_desc;
            da->has_cs_ep = sa->has_cs_ep;
            da->ep_addr = sa->ep_addr;
            da->ep_attributes = sa->ep_attributes;
            da->ep_wmax = sa->ep_wmax;
        }
    }

    free(dev->ac_desc);
    dev->ac_desc = model.ac_desc;       /* ownership transferred */
    dev->ac_desc_len = model.ac_desc_len;
    model.ac_desc = NULL;

    dev->info.num_streams = dev->num_streams;
    dev->info.ac_iface = dev->ac.iface;
    dev->info.bcd_adc = dev->ac.bcd_adc;
    /* The AC header is authoritative: a device that answers with a 1.0 release
     * number is driven through the endpoint rate path even if its interface
     * protocol byte claims otherwise. */
    dev->is_v1 = ((dev->ac.bcd_adc & 0xFF00U) == UAC2_BCD_ADC_V10);
    dev->info.category = dev->ac.category;
    return ESP_OK;
}
