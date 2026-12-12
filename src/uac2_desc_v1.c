/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * UAC 1.0 descriptor parser.
 *
 * UAC 1.0 describes the same audio function as UAC 2.0 with a different
 * descriptor layout, so instead of maintaining two drivers this parser
 * normalizes a 1.0 function into the same uac2_device_model_t. Everything
 * downstream - the device report, rate negotiation, stream opening, the
 * Feature Unit controls - is then written once.
 *
 * Normalization rules:
 *
 * Normalization rules: UAC 1.0 has no clock entities, so clock_id stays 0 and
 * the rate comes from the streaming endpoint (freq_ctrl_supported records
 * whether it accepts a sampling frequency request); the Feature Unit control
 * map is one bit per control in 1.0 and a two bit read/write pair in 2.0, so
 * each set bit becomes a 0b11 pair; wFormatTag is mapped onto the bmFormats
 * bitmap, which keeps the "this is linear PCM" check of the driver working.
 */

#include <stdlib.h>
#include <string.h>

#include "usb/usb_types_ch9.h"
#include "usb/usb_types_stack.h"
#include "uac2_desc.h"
#include "uac2_desc_internal.h"

#ifndef UAC2_DESC_LOG
#define UAC2_DESC_LOG(tag, fmt, ...)  ((void)0)
#endif

#define LOGW(fmt, ...)  UAC2_DESC_LOG("uac2_desc_v1", fmt, ##__VA_ARGS__)

/* Standard interface descriptor, USB 2.0 Table 9-12 */
#define INTF_OFF_ALT_SETTING   (3U)
#define INTF_OFF_CLASS         (5U)
#define INTF_OFF_SUBCLASS      (6U)
#define INTF_OFF_PROTOCOL      (7U)
/* Standard endpoint descriptor, USB 2.0 Table 9-13 */
#define EP_OFF_ADDRESS         (2U)
#define EP_OFF_ATTRIBUTES      (3U)
#define EP_OFF_WMAXPACKETSIZE  (4U)
#define EP_OFF_INTERVAL        (6U)
/* AudioControl header, UAC 1.0 audio10.pdf Table 4-2 */
#define AH_OFF_BCD_ADC         (3U)
#define AH_OFF_TOTAL_LENGTH    (5U)
/* Input Terminal, Table 4-3 */
#define IT_OFF_TERMINAL_ID     (3U)
#define IT_OFF_TERMINAL_TYPE   (4U)
#define IT_OFF_NR_CHANNELS     (7U)
#define IT_OFF_STRING          (11U)
/* Output Terminal, Table 4-4 */
#define OT_OFF_TERMINAL_ID     (3U)
#define OT_OFF_TERMINAL_TYPE   (4U)
#define OT_OFF_SOURCE_ID       (7U)
#define OT_OFF_STRING          (8U)
/* Feature Unit, Table 4-5 */
#define FU_OFF_UNIT_ID         (3U)
#define FU_OFF_SOURCE_ID       (4U)
#define FU_OFF_CONTROL_SIZE    (5U)
#define FU_OFF_CONTROLS        (6U)
/* Mixer Unit, Table 4-6 */
#define MU_OFF_UNIT_ID         (3U)
#define MU_OFF_NR_IN_PINS      (4U)
#define MU_OFF_SOURCES         (5U)
/* Selector Unit, Table 4-7 */
#define SU_OFF_UNIT_ID         (3U)
#define SU_OFF_NR_IN_PINS      (4U)
#define SU_OFF_SOURCES         (5U)
/* AS interface descriptor, Table 4-19 */
#define ASG_OFF_TERMINAL_LINK  (3U)
#define ASG_OFF_FORMAT_TAG     (5U)
/* Type I format type descriptor, Table 2-1 of frmts10.pdf */
#define FT_OFF_FORMAT_TYPE     (3U)
#define FT_OFF_NR_CHANNELS     (4U)
#define FT_OFF_SUBFRAME_SIZE   (5U)
#define FT_OFF_BIT_RESOLUTION  (6U)
#define FT_OFF_NUM_RATES       (7U)   /* bSamFreqType */
#define FT_OFF_T_SAM_FREQ      (8U)   /* tSamFreq[]: 3 bytes per entry */
/* AS isochronous endpoint descriptor, Table 4-21 */
#define CSEP_OFF_BM_ATTRIBUTES (3U)
#define CSEP_OFF_LOCK_UNITS    (4U)
#define CSEP_OFF_LOCK_DELAY    (5U)

/** @brief Expand a UAC 1.0 Feature Unit bitmap into the 2.0 pair encoding.
 *  UAC 1.0 uses one bit per control and a present control is always host
 *  programmable, UAC 2.0 uses two bits with 0b11 meaning read/write, so every
 *  set bit becomes a pair. */
static uint32_t fu_pairs(const uint8_t *d, uint8_t idx) {

    const uint8_t control_size = d[FU_OFF_CONTROL_SIZE];

    if (control_size == 0) {
        return 0;
    }

    const uint32_t offset = (uint32_t)idx * control_size;
    /* the bmaControls() payload, without the trailing iFeature byte */
    if (offset + control_size > (uint32_t)d[0] - FU_OFF_CONTROLS - 1U) {
        return 0;
    }

    /* bmaControls is bControlSize bytes wide, little endian. Selectors beyond
     * the 16 both releases share cannot be expressed in the pair encoding. */
    uint32_t raw = 0;
    for (uint8_t i = 0; i < control_size && i < 4U; i++) {
        raw |= (uint32_t)d[FU_OFF_CONTROLS + offset + i] << (8U * i);
    }

    uint32_t pairs = 0;
    for (uint8_t sel = 1; sel <= 16U; sel++) {
        if (raw & UAC2_CONTROL_BIT(sel)) {
            pairs |= 0x3U << ((sel - 1U) * 2U);
        }
    }

    return pairs;
}

/* Allocate the next entity slot and set its ID and subtype. */
static uac2_entity_t *new_entity(uac2_ac_iface_t *ac, uint8_t id, uint8_t subtype) {
    uac2_entity_t *e = uac2_desc_entity_alloc(ac);
    if (e == NULL) {
        return NULL;
    }

    e->id = id;
    e->subtype = subtype;
    return e;
}

static void parse_input_terminal(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!uac2_desc_has_size(d, UAC1_INPUT_TERMINAL_DESC_SIZE)) {
        LOGW("Input Terminal descriptor too short (%u)", d[0]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[IT_OFF_TERMINAL_ID], UAC2_AC_INPUT_TERMINAL);
    if (e == NULL) {
        return;
    }

    e->terminal_type = uac2_le16(d, IT_OFF_TERMINAL_TYPE);
    e->num_channels = d[IT_OFF_NR_CHANNELS];
    e->string_index = d[IT_OFF_STRING];
    /* UAC 1.0 has no clock entity, so clock_id stays 0 by construction. */
}

static void parse_output_terminal(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!uac2_desc_has_size(d, UAC1_OUTPUT_TERMINAL_DESC_SIZE)) {
        LOGW("Output Terminal descriptor too short (%u)", d[0]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[OT_OFF_TERMINAL_ID], UAC2_AC_OUTPUT_TERMINAL);
    if (e == NULL) {
        return;
    }

    e->terminal_type = uac2_le16(d, OT_OFF_TERMINAL_TYPE);
    e->source_id = d[OT_OFF_SOURCE_ID];
    e->string_index = d[OT_OFF_STRING];
}

static void parse_feature_unit(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!uac2_desc_has_size(d, UAC1_FEATURE_UNIT_DESC_MIN_SIZE)) {
        return;
    }
    const uint8_t control_size = d[FU_OFF_CONTROL_SIZE];
    if (control_size == 0) {
        LOGW("Feature Unit %u has bControlSize 0", d[FU_OFF_UNIT_ID]);
        return;
    }

    uint32_t count = ((uint32_t)d[0] - FU_OFF_CONTROLS - 1U) / control_size;
    if (count == 0) {
        LOGW("Feature Unit %u has no bmaControls entries", d[FU_OFF_UNIT_ID]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[FU_OFF_UNIT_ID], UAC2_AC_FEATURE_UNIT);
    if (e == NULL) {
        return;
    }

    e->source_id = d[FU_OFF_SOURCE_ID];
    e->bm_controls32 = fu_pairs(d, 0);
    e->num_feature_ch = (count > 255U) ? 255U : (uint8_t)count;
    e->feature_or = 0;
    for (uint32_t i = 0; i < count && i <= 255U; i++) {
        e->feature_or |= fu_pairs(d, (uint8_t)i);
    }

    /* A 1.0 Feature Unit often carries the controls on the channels only. */
    if (ac->num_fus < UAC2_DESC_MAX_FEATURE_UNITS) {
        uac2_fu_t *fu = &ac->fus[ac->num_fus++];
        memset(fu, 0, sizeof(*fu));
        fu->unit_id = e->id;
        fu->num_channels = (count > UAC2_DESC_FU_MAX_CHANNELS)
                               ? (uint8_t)UAC2_DESC_FU_MAX_CHANNELS : (uint8_t)count;
        for (uint8_t i = 0; i < fu->num_channels; i++) {
            fu->ch[i] = fu_pairs(d, i);
        }
    }

    e->string_index = d[d[0] - 1U];     /* iFeature */
}

static void parse_selector_unit(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!uac2_desc_has_size(d, SU_OFF_SOURCES)) {
        return;
    }

    const uint8_t pins = d[SU_OFF_NR_IN_PINS];
    if ((uint32_t)pins + SU_OFF_SOURCES + 1U > d[0]) {
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[SU_OFF_UNIT_ID], UAC2_AC_SELECTOR_UNIT);
    if (e == NULL) {
        return;
    }

    e->nr_in_pins = pins;
    e->source_id = (pins > 0) ? d[SU_OFF_SOURCES] : 0;
    e->string_index = d[d[0] - 1U];
}

static void parse_mixer_unit(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!uac2_desc_has_size(d, MU_OFF_SOURCES)) {
        return;
    }

    const uint8_t pins = d[MU_OFF_NR_IN_PINS];

    /* baSourceID() then bNrChannels, wChannelConfig, iChannelNames, bmControls, iMixer. */
    const uint32_t tail = MU_OFF_SOURCES + (uint32_t)pins;
    if (tail + 4U > d[0]) {
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[MU_OFF_UNIT_ID], UAC2_AC_MIXER_UNIT);
    if (e == NULL) {
        return;
    }

    e->nr_in_pins = pins;
    e->source_id = (pins > 0) ? d[MU_OFF_SOURCES] : 0;
    e->num_channels = d[tail];
    e->string_index = d[d[0] - 1U];
}

/** @brief Walk the class-specific AudioControl descriptor chain of a 1.0 function. */
static void parse_ac_chain_v1(uac2_ac_iface_t *ac, const uint8_t *chain, uint16_t len) {
    uint16_t offset = 0;

    while ((uint32_t)offset + 2U <= len) {
        const uint8_t *d = chain + offset;
        if (d[0] < 2U || (uint32_t)offset + d[0] > len) {
            LOGW("AC descriptor chain broken at offset %u", offset);
            break;
        }

        if (d[1] == UAC2_CS_INTERFACE && d[0] >= 3U) {
            switch (d[2]) {
            case UAC2_AC_HEADER:
                if (d[0] >= UAC1_AC_HEADER_DESC_MIN_SIZE) {
                    ac->bcd_adc = uac2_le16(d, AH_OFF_BCD_ADC);
                    /* UAC 1.0 has no audio function category. */
                    ac->category = 0;
                    ac->bm_controls = 0;
                }
                break;
            case UAC2_AC_INPUT_TERMINAL:
                parse_input_terminal(ac, d);
                break;
            case UAC2_AC_OUTPUT_TERMINAL:
                parse_output_terminal(ac, d);
                break;
            case UAC2_AC_FEATURE_UNIT:
                parse_feature_unit(ac, d);
                break;
            case UAC2_AC_SELECTOR_UNIT:
                parse_selector_unit(ac, d);
                break;
            case UAC2_AC_MIXER_UNIT:
                parse_mixer_unit(ac, d);
                break;
            default:
                /* Processing, extension and effect units are not on the path. */
                break;
            }
        } else if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE ||
            d[1] == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
            break;  /* left the AC chain */
        }

        offset = (uint16_t)(offset + d[0]);
    }
}

/** @brief Map a UAC 1.0 wFormatTag onto the UAC 2.0 bmFormats bitmap. */
static uint32_t format_tag_to_formats(uint16_t tag) {
    switch (tag) {
    case UAC1_FORMAT_TAG_PCM:        return UAC2_TYPE_I_PCM;
    case UAC1_FORMAT_TAG_PCM8:       return UAC2_TYPE_I_PCM8;
    case UAC1_FORMAT_TAG_IEEE_FLOAT: return UAC2_TYPE_I_IEEE_FLOAT;
    case UAC1_FORMAT_TAG_ALAW:       return UAC2_TYPE_I_ALAW;
    case UAC1_FORMAT_TAG_MULAW:      return UAC2_TYPE_I_MULAW;
    default:
        /* Vendor defined tags from 0x2000 upwards are not linear PCM. */
        return 0;
    }
}

/** @brief Parse one alternate setting of a UAC 1.0 AudioStreaming interface. */
static bool parse_alt_v1(const uint8_t *cfg, int offset, uint16_t total, uac2_desc_alt_t *alt) {
    const uint8_t *intf = cfg + offset;
    alt->alt = intf[INTF_OFF_ALT_SETTING];
    alt->format_type = UAC2_FORMAT_TYPE_UNDEFINED;

    int cur = offset + (int)intf[0];
    uint8_t last_ep = 0;
    bool have_data_ep = false;

    while (cur + 2 <= (int)total) {
        const uint8_t *d = cfg + cur;
        if (d[0] < 2U || cur + d[0] > (int)total) {
            LOGW("Malformed descriptor at offset %d", cur);
            return false;
        }

        /* next interface or alternate setting */
        if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
            break;
        }
        if (d[1] == UAC2_CS_INTERFACE && d[0] >= 3U) {
            const uint8_t subtype = d[2];
            if (subtype == UAC2_AS_GENERAL && d[0] >= UAC1_AS_GENERAL_DESC_SIZE) {
                alt->terminal_link = d[ASG_OFF_TERMINAL_LINK];

                const uint16_t tag = uac2_le16(d, ASG_OFF_FORMAT_TAG);
                alt->formats = format_tag_to_formats(tag);
                if (alt->formats == 0) {
                    /* A wFormatTag this driver cannot produce samples for. */
                    LOGW("Alt %u: wFormatTag 0x%04X is not a linear format, skipping",
                         alt->alt, (unsigned)tag);
                    return false;
                }

                /* UAC 1.0 only defines Type I descriptors. */
                alt->format_type = UAC2_FORMAT_TYPE_I;
                alt->has_as_general = true;
            } else if (subtype == UAC2_AS_FORMAT_TYPE && d[0] >= UAC1_FORMAT_TYPE_I_DESC_SIZE) {
                if (d[FT_OFF_FORMAT_TYPE] == UAC2_FORMAT_TYPE_I) {
                    alt->format_type = UAC2_FORMAT_TYPE_I;
                    alt->channels = d[FT_OFF_NR_CHANNELS];
                    alt->subslot_size = d[FT_OFF_SUBFRAME_SIZE];
                    alt->bit_resolution = d[FT_OFF_BIT_RESOLUTION];
                    alt->has_format_desc = true;
                    uac2_desc_parse_sam_freq(d, FT_OFF_NUM_RATES, FT_OFF_T_SAM_FREQ, alt);
                } else { LOGW("Unsupported format type %u", d[FT_OFF_FORMAT_TYPE]); }
            }
        } else if (d[1] == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
            if (d[0] < USB_EP_DESC_SIZE) {
                LOGW("Endpoint descriptor too short (%u)", d[0]);
                return false;
            }

            const uint8_t ep_addr = d[EP_OFF_ADDRESS];
            const uint8_t attributes = d[EP_OFF_ATTRIBUTES];
            const uint16_t wmax = uac2_le16(d, EP_OFF_WMAXPACKETSIZE);
            const uint8_t xfer_type = attributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK;

            /* UAC 1.0 has no feedback endpoint: the first isochronous endpoint
             * whose direction matches the stream is the data endpoint. */
            if (xfer_type == USB_TRANSFER_TYPE_ISOCHRONOUS && !have_data_ep) {
                alt->ep_addr = ep_addr;
                alt->ep_attributes = attributes;
                alt->ep_wmax = wmax;
                alt->max_packet_size = wmax & USB_W_MAX_PACKET_SIZE_MPS_MASK;
                alt->packet_mult = (wmax & USB_W_MAX_PACKET_SIZE_MULT_MASK) >> 11;
                alt->interval = d[EP_OFF_INTERVAL];
                alt->sync_type = (uint8_t)((attributes & USB_BM_ATTRIBUTES_SYNCTYPE_MASK) >> 2);
                have_data_ep = true;
            }

            last_ep = ep_addr;
        } else if (d[1] == UAC2_CS_ENDPOINT) {
            /* The class-specific endpoint descriptor may come before or after
             * the standard one; apply it to the endpoint it describes. */
            if (d[0] >= UAC1_CS_EP_DESC_SIZE && d[2] == UAC2_EP_GENERAL &&
                last_ep != 0 && last_ep == alt->ep_addr) {
                const uint8_t cs_attributes = d[CSEP_OFF_BM_ATTRIBUTES];
                alt->freq_ctrl_supported = (cs_attributes & UAC1_EP_SAMPLING_FREQ_CONTROL) != 0;
                alt->lock_delay_units = d[CSEP_OFF_LOCK_UNITS];
                alt->lock_delay = uac2_le16(d, CSEP_OFF_LOCK_DELAY);
                alt->has_cs_ep = true;
            }
        }

        cur += d[0];
    }

    if (!have_data_ep) {
        return false;
    }

    /* The idle setting has an endpoint count of zero: no format, no stream. */
    return alt->has_format_desc;
}

/** @brief Parse all alternate settings of a UAC 1.0 AudioStreaming interface. */
static bool parse_stream_v1(const uint8_t *cfg, int first_offset, uint16_t total,
                            uint8_t iface_num, uac2_desc_stream_t *stream) {
    stream->num_alts = 0;
    int offset = first_offset;

    while (offset + USB_INTF_DESC_SIZE <= (int)total) {
        const uint8_t *intf = cfg + offset;
        if (intf[1] != USB_B_DESCRIPTOR_TYPE_INTERFACE || intf[2] != iface_num) {
            break;
        }
        if (intf[0] < USB_INTF_DESC_SIZE) {
            break;
        }
        if (stream->num_alts >= UAC2_DESC_MAX_ALTS) {
            LOGW("Interface %u has more than %d alternate settings, truncating",
                 iface_num, UAC2_DESC_MAX_ALTS);
            break;
        }

        uac2_desc_alt_t *alt = &stream->alts[stream->num_alts];
        memset(alt, 0, sizeof(*alt));
        if (parse_alt_v1(cfg, offset, total, alt)) {
            stream->num_alts++;
        } else if (intf[INTF_OFF_ALT_SETTING] != 0) {
            LOGW("Interface %u alt %u has no usable format", iface_num,
                 intf[INTF_OFF_ALT_SETTING]);
        }

        /* Advance past every descriptor of this alternate setting. */
        offset += intf[0];
        while (offset + 2 <= (int)total) {
            const uint8_t *d = cfg + offset;
            if (d[0] < 2U || d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
                break;
            }
            offset += d[0];
        }
    }
    return stream->num_alts > 0;
}

esp_err_t uac2_desc_parse_v1(const uint8_t *cfg, uint16_t len, uint8_t ac_iface,
                             uac2_device_model_t *model, uac2_desc_status_t *status) {
    if (status != NULL) {
        *status = UAC2_DESC_MALFORMED;
    }

    if (cfg == NULL || model == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (len < USB_CONFIG_DESC_SIZE || cfg[1] != USB_B_DESCRIPTOR_TYPE_CONFIGURATION) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint16_t total = uac2_le16(cfg, 2U);

    if (total < USB_CONFIG_DESC_SIZE || total > len) {
        return ESP_ERR_INVALID_STATE;
    }

    model->ac.iface = ac_iface;

    uac2_desc_iter_t it = { .base = cfg, .total = total, .offset = (uint16_t)cfg[0] };

    while (uac2_desc_iter_peek(&it) != NULL) {
        const uint8_t *d = uac2_desc_iter_peek(&it);
        const bool is_ac = (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE &&
        d[0] >= USB_INTF_DESC_SIZE && d[2] == ac_iface);
        uac2_desc_iter_advance(&it, d);
        if (is_ac) {
            break;
        }
    }

    const uint8_t *hdr = uac2_desc_iter_peek(&it);
    if (hdr != NULL && hdr[1] == UAC2_CS_INTERFACE &&
        hdr[2] == UAC2_AC_HEADER && hdr[0] >= UAC1_AC_HEADER_DESC_MIN_SIZE) {
        const uint16_t remaining = (uint16_t)(total - it.offset);
        uint16_t chain_len = uac2_le16(hdr, AH_OFF_TOTAL_LENGTH);

        if (chain_len == 0 || chain_len > remaining) {
            LOGW("AC wTotalLength %u invalid, using %u", chain_len, remaining);
            chain_len = remaining;
        }

        model->ac_desc = (uint8_t *)malloc(chain_len);
        if (model->ac_desc == NULL) {
            return ESP_ERR_NO_MEM;
        }
        memcpy(model->ac_desc, cfg + it.offset, chain_len);
        model->ac_desc_len = chain_len;
        parse_ac_chain_v1(&model->ac, model->ac_desc, chain_len);
    }

    if (model->ac.bcd_adc == 0) {
        LOGW("No UAC 1.0 AudioControl header descriptor found");
        uac2_desc_free(model);
        if (status != NULL) {
            *status = UAC2_DESC_MALFORMED;
        }
        return ESP_ERR_NOT_SUPPORTED;
    }

    if ((model->ac.bcd_adc & 0xFF00U) != UAC2_BCD_ADC_V10) {
        LOGW("AC header reports bcdADC 0x%04X, not a 1.0 release", model->ac.bcd_adc);
        uac2_desc_free(model);
        if (status != NULL) {
            *status = UAC2_DESC_NOT_UAC2;
        }
        return ESP_ERR_NOT_SUPPORTED;
    }

    model->num_streams = 0;
    it.offset = (uint16_t)cfg[0];
    uint8_t last_iface = 0xFF;

    for (const uint8_t *d = uac2_desc_iter_peek(&it); d != NULL; d = uac2_desc_iter_peek(&it)) {
        if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE && d[0] >= USB_INTF_DESC_SIZE &&
            d[INTF_OFF_CLASS] == UAC2_CLASS_AUDIO &&
            d[INTF_OFF_SUBCLASS] == UAC2_SUBCLASS_AUDIOSTREAMING &&
            d[INTF_OFF_ALT_SETTING] == 0) {
            const uint8_t iface_num = d[2];
            if (model->num_streams >= UAC2_DESC_MAX_STREAMS) {
                LOGW("More than %d AudioStreaming interfaces, ignoring the rest",
                     UAC2_DESC_MAX_STREAMS);
                break;
            }
            if (iface_num == last_iface) {
                uac2_desc_iter_advance(&it, d);
                continue;
            }

            last_iface = iface_num;

            uac2_desc_stream_t *stream = &model->streams[model->num_streams];
            memset(stream, 0, sizeof(*stream));
            stream->iface = iface_num;

            if (parse_stream_v1(cfg, (int)it.offset, total, iface_num, stream)) {
                const uac2_desc_alt_t *first = &stream->alts[0];
                const bool is_capture =
                    (first->ep_addr & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) != 0;
                stream->dir = is_capture ? 1 : 0;
                stream->terminal_id = first->terminal_link;

                const uac2_entity_t *term =
                    uac2_desc_find_entity(&model->ac, first->terminal_link);
                if (term != NULL) {
                    stream->terminal_type = term->terminal_type;
                }

                const uac2_entity_t *fu =
                    uac2_desc_find_feature_unit(&model->ac, first->terminal_link);
                if (fu != NULL) {
                    stream->has_feature_unit = true;
                    stream->feature_unit_id = fu->id;
                    stream->mute_supported =
                        UAC2_CTRL_WRITABLE(fu->bm_controls32, UAC2_FU_MUTE_CONTROL);
                    stream->volume_supported =
                        UAC2_CTRL_WRITABLE(fu->bm_controls32, UAC2_FU_VOLUME_CONTROL);
                }

                model->num_streams++;
            } else {
                LOGW("AudioStreaming interface %u has no usable alternate setting", iface_num);
            }
        }

        uac2_desc_iter_advance(&it, d);
    }

    if (model->num_streams == 0) {
        LOGW("No usable AudioStreaming interface");
        uac2_desc_free(model);
        if (status != NULL) {
            *status = UAC2_DESC_NO_STREAM;
        }
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (status != NULL) {
        *status = UAC2_DESC_OK;
    }
    return ESP_OK;
}
