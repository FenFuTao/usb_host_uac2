/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * UAC 2.0 descriptor parser. Walks a raw configuration descriptor and builds
 * a compact model of the audio function. Every descriptor is bounds checked
 * against wTotalLength and its own bLength first: the data is untrusted.
 */

#include <string.h>
#include <stdlib.h>

#include "usb/usb_types_ch9.h"
#include "usb/usb_types_stack.h"
#include "uac2_desc.h"
#include "uac2_desc_internal.h"

#ifndef UAC2_DESC_LOG
#define UAC2_DESC_LOG(tag, fmt, ...)  ((void)0)
#endif

#define LOGW(fmt, ...)  UAC2_DESC_LOG("uac2_desc", fmt, ##__VA_ARGS__)

/* Iterator, bounds check and 24 bit accessor live in uac2_desc_internal.h. */
typedef uac2_desc_iter_t desc_iter_t;
#define desc_iter_peek(it)         uac2_desc_iter_peek(it)
#define desc_iter_advance(it, d)   uac2_desc_iter_advance(it, d)
#define desc_has_size(d, n)        uac2_desc_has_size(d, n)
#define entity_alloc(ac)           uac2_desc_entity_alloc(ac)
#define parse_sam_freq(d, a) uac2_desc_parse_sam_freq(d, FT_OFF_NUM_RATES, FT_OFF_T_SAM_FREQ, a)

size_t uac2_str_desc_to_utf8(const usb_str_desc_t *desc, char *out, size_t out_len) {
    if (out == NULL || out_len == 0) {
        return 0;
    }

    out[0] = '\0';
    if (desc == NULL || desc->bLength < 2U ||
        desc->bDescriptorType != USB_B_DESCRIPTOR_TYPE_STRING) { return 0; }

    /* wData() is UTF-16LE, read byte wise: the descriptor may be unaligned. */
    const uint8_t *raw = (const uint8_t *)desc;
    size_t chars = (desc->bLength - 2U) / 2U;
    size_t written = 0;

    for (size_t i = 0; i < chars && written + 1 < out_len; i++) {
        uint16_t c = uac2_le16(raw, 2U + 2U * i);
        if (c == 0) {
            break;
        }
        if (c < 0x80) {
            out[written++] = (char)c;
        } else if (c < 0x800 && written + 2 < out_len) {
            out[written++] = (char)(0xC0 | (c >> 6));
            out[written++] = (char)(0x80 | (c & 0x3F));
        } else if (written + 3 < out_len) {
            out[written++] = (char)(0xE0 | (c >> 12));
            out[written++] = (char)(0x80 | ((c >> 6) & 0x3F));
            out[written++] = (char)(0x80 | (c & 0x3F));
        } else { break; }
    }
    out[written] = '\0';
    return written;
}

uac2_entity_t *uac2_desc_entity_alloc(uac2_ac_iface_t *ac) {
    if (ac->num_entities >= UAC2_DESC_MAX_ENTITIES) {
        return NULL;
    }
    uac2_entity_t *e = &ac->entities[ac->num_entities++];
    memset(e, 0, sizeof(*e));
    return e;
}

const uac2_entity_t *uac2_desc_find_entity(const uac2_ac_iface_t *ac, uint8_t id) {
    if (ac == NULL || id == 0) {
        return NULL;
    }

    for (uint8_t i = 0; i < ac->num_entities; i++) {
        if (ac->entities[i].id == id) {
            return &ac->entities[i];
        }
    }
    return NULL;
}

/* Allocate the next entity slot and set its ID and subtype. */
static uac2_entity_t *new_entity(uac2_ac_iface_t *ac, uint8_t id, uint8_t subtype) {
    uac2_entity_t *e = entity_alloc(ac);
    if (e == NULL) {
        return NULL;
    }

    e->id = id;
    e->subtype = subtype;
    return e;
}

/* Fields are read at explicit offsets, never by casting a struct onto the raw bytes. */
/* Clock Source, audio20.pdf Table 4-6 */
#define CS_OFF_CLOCK_ID      (3U)
#define CS_OFF_BM_ATTRIBUTES (4U)
#define CS_OFF_BM_CONTROLS   (5U)
#define CS_OFF_ASSOC_TERM    (6U)
#define CS_OFF_STRING        (7U)
/* Clock Selector, Table 4-7: bClockID, bNrInPins, baCSourceID[p], bmControls */
#define CX_OFF_CLOCK_ID      (3U)
#define CX_OFF_NR_IN_PINS    (4U)
#define CX_OFF_SOURCES       (5U)
/* Clock Multiplier, Table 4-8 */
#define CM_OFF_CLOCK_ID      (3U)
#define CM_OFF_SOURCE_ID     (4U)
#define CM_OFF_BM_CONTROLS   (5U)
#define CM_OFF_STRING        (6U)
/* Input Terminal, Table 4-9 */
#define IT_OFF_TERMINAL_ID   (3U)
#define IT_OFF_TERMINAL_TYPE (4U)
#define IT_OFF_CLOCK_SOURCE  (7U)
#define IT_OFF_NR_CHANNELS   (8U)
#define IT_OFF_BM_CONTROLS   (14U)
#define IT_OFF_STRING        (16U)
/* Output Terminal, Table 4-10 */
#define OT_OFF_TERMINAL_ID   (3U)
#define OT_OFF_TERMINAL_TYPE (4U)
#define OT_OFF_SOURCE_ID     (7U)
#define OT_OFF_CLOCK_SOURCE  (8U)
#define OT_OFF_BM_CONTROLS   (9U)
#define OT_OFF_STRING        (11U)
/* Feature Unit, Table 4-13: bUnitID, bSourceID, bmaControls[ch + 1], iFeature */
#define FU_OFF_UNIT_ID       (3U)
#define FU_OFF_SOURCE_ID     (4U)
#define FU_OFF_CONTROLS      (5U)
/* Selector Unit (Table 4-12) and Mixer Unit (Table 4-11): bNrInPins, baSourceID[p] */
#define SU_OFF_UNIT_ID       (3U)
#define SU_OFF_NR_IN_PINS    (4U)
#define SU_OFF_SOURCES       (5U)
/* AC interface header, Table 4-5 */
#define AH_OFF_BCD_ADC       (3U)
#define AH_OFF_CATEGORY      (5U)
#define AH_OFF_TOTAL_LENGTH  (6U)
#define AH_OFF_BM_CONTROLS   (8U)

static void parse_clock_source(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, UAC2_CLOCK_SOURCE_DESC_SIZE)) {
        LOGW("Clock Source descriptor too short (%u)", d[0]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[CS_OFF_CLOCK_ID], UAC2_AC_CLOCK_SOURCE);
    if (e == NULL) {
        return;
    }

    /* Keep the whole bmAttributes: clock type in D1..0, "synchronized to SOF" in D2. */
    e->clock_type = d[CS_OFF_BM_ATTRIBUTES];
    e->bm_controls = d[CS_OFF_BM_CONTROLS];
    e->source_id = d[CS_OFF_ASSOC_TERM];
    e->string_index = d[CS_OFF_STRING];
}

static void parse_clock_selector(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, UAC2_CLOCK_SELECTOR_DESC_MIN_SIZE)) {
        return;
    }

    const uint8_t pins = d[CX_OFF_NR_IN_PINS];
    /* baCSourceID[p], bmControls and iClockSelector must all fit */
    if ((uint32_t)pins + CX_OFF_SOURCES + 2U > d[0]) {
        LOGW("Clock Selector descriptor truncated (pins %u, len %u)", pins, d[0]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[CX_OFF_CLOCK_ID], UAC2_AC_CLOCK_SELECTOR);
    if (e == NULL) {
        return;
    }

    e->nr_in_pins = pins;
    e->source_id = pins ? d[CX_OFF_SOURCES] : 0;
    e->bm_controls = d[CX_OFF_SOURCES + pins];
    e->string_index = d[CX_OFF_SOURCES + pins + 1U];
}

static void parse_clock_multiplier(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, UAC2_CLOCK_MULTIPLIER_DESC_SIZE)) {
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[CM_OFF_CLOCK_ID], UAC2_AC_CLOCK_MULTIPLIER);
    if (e == NULL) {
        return;
    }

    e->source_id = d[CM_OFF_SOURCE_ID];
    e->bm_controls = d[CM_OFF_BM_CONTROLS];
    e->string_index = d[CM_OFF_STRING];
}

static void parse_input_terminal(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, UAC2_INPUT_TERMINAL_DESC_SIZE)) {
        LOGW("Input Terminal descriptor too short (%u)", d[0]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[IT_OFF_TERMINAL_ID], UAC2_AC_INPUT_TERMINAL);
    if (e == NULL) {
        return;
    }

    e->terminal_type = uac2_le16(d, IT_OFF_TERMINAL_TYPE);
    e->num_channels = d[IT_OFF_NR_CHANNELS];
    e->clock_id = d[IT_OFF_CLOCK_SOURCE];     /* bCSourceID */
    e->bm_controls16 = uac2_le16(d, IT_OFF_BM_CONTROLS);
    e->string_index = d[IT_OFF_STRING];
}

static void parse_output_terminal(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, UAC2_OUTPUT_TERMINAL_DESC_SIZE)) {
        LOGW("Output Terminal descriptor too short (%u)", d[0]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[OT_OFF_TERMINAL_ID], UAC2_AC_OUTPUT_TERMINAL);
    if (e == NULL) {
        return;
    }

    e->terminal_type = uac2_le16(d, OT_OFF_TERMINAL_TYPE);
    e->source_id = d[OT_OFF_SOURCE_ID];
    e->clock_id = d[OT_OFF_CLOCK_SOURCE];     /* bCSourceID */
    e->bm_controls16 = uac2_le16(d, OT_OFF_BM_CONTROLS);
    e->string_index = d[OT_OFF_STRING];
}

static void parse_feature_unit(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, UAC2_FEATURE_UNIT_DESC_MIN_SIZE)) {
        return;
    }

    /* bmaControls() is (ch + 1) 32-bit bitmaps, followed by iFeature */
    uint32_t count = ((uint32_t)d[0] - FU_OFF_CONTROLS - 1U) / 4U;
    if (count == 0) {
        LOGW("Feature Unit %u has no bmaControls entries", d[FU_OFF_UNIT_ID]);
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[FU_OFF_UNIT_ID], UAC2_AC_FEATURE_UNIT);
    if (e == NULL) {
        return;
    }

    e->source_id = d[FU_OFF_SOURCE_ID];
    e->bm_controls32 = uac2_le32(d, FU_OFF_CONTROLS);
    e->num_feature_ch = (count > 255U) ? 255U : (uint8_t)count;
    e->feature_or = 0;
    for (uint32_t i = 0; i < count; i++) {
        e->feature_or |= uac2_le32(d, FU_OFF_CONTROLS + 4U * i);
    }

    /* Keep the per channel bitmaps: a device may expose a control on the channels only. */
    if (ac->num_fus < UAC2_DESC_MAX_FEATURE_UNITS) {
        uac2_fu_t *fu = &ac->fus[ac->num_fus++];
        memset(fu, 0, sizeof(*fu));
        fu->unit_id = e->id;
        fu->num_channels = (count > UAC2_DESC_FU_MAX_CHANNELS)
                               ? (uint8_t)UAC2_DESC_FU_MAX_CHANNELS : (uint8_t)count;
        for (uint8_t i = 0; i < fu->num_channels; i++) {
            fu->ch[i] = uac2_le32(d, FU_OFF_CONTROLS + 4U * i);
        }
    }

    /* iFeature is the last byte of the descriptor, after bmaControls() */
    e->string_index = d[d[0] - 1U];
}

static void parse_selector_unit(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, SU_OFF_SOURCES)) {
        return;
    }

    const uint8_t pins = d[SU_OFF_NR_IN_PINS];
    if ((uint32_t)pins + SU_OFF_SOURCES + 2U > d[0]) {
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[SU_OFF_UNIT_ID], UAC2_AC_SELECTOR_UNIT);
    if (e == NULL) {
        return;
    }

    e->nr_in_pins = pins;
    e->source_id = pins ? d[SU_OFF_SOURCES] : 0;
    e->bm_controls = d[SU_OFF_SOURCES + pins];
}

static void parse_mixer_unit(uac2_ac_iface_t *ac, const uint8_t *d) {
    if (!desc_has_size(d, SU_OFF_SOURCES)) {
        return;
    }

    const uint8_t pins = d[SU_OFF_NR_IN_PINS];
    if ((uint32_t)pins + SU_OFF_SOURCES > d[0]) {
        return;
    }

    uac2_entity_t *e = new_entity(ac, d[SU_OFF_UNIT_ID], UAC2_AC_MIXER_UNIT);
    if (e == NULL) {
        return;
    }

    e->nr_in_pins = pins;
    e->source_id = pins ? d[SU_OFF_SOURCES] : 0;
}

/** @brief Find the per channel control bitmaps of a Feature Unit. */
const uac2_fu_t *uac2_desc_find_fu(const uac2_ac_iface_t *ac, uint8_t unit_id) {
    if (ac == NULL) {
        return NULL;
    }

    for (uint8_t i = 0; i < ac->num_fus && i < UAC2_DESC_MAX_FEATURE_UNITS; i++) {
        if (ac->fus[i].unit_id == unit_id) {
            return &ac->fus[i];
        }
    }
    return NULL;
}

/** @brief Parse the class-specific AudioControl descriptor chain. */
static void parse_ac_chain(uac2_ac_iface_t *ac, const uint8_t *desc, uint16_t len) {
    uint16_t offset = 0;

    while (len >= 2U && (uint32_t)offset + 2U <= len) {
        const uint8_t *d = desc + offset;
        if (d[0] < 2U || (uint32_t)offset + d[0] > len) {
            LOGW("AC descriptor chain broken at offset %u", offset);
            break;
        }

        if (d[1] == UAC2_CS_INTERFACE) {
            if (d[0] < 3U) {
                break;
            }

            uint8_t subtype = d[2];
            uint16_t min_size = uac2_ac_desc_min_size(subtype);
            if (min_size != 0 && d[0] < min_size) {
                LOGW("AC subtype %u descriptor too short (%u < %u)", subtype, d[0], min_size);
            } else {
                switch (subtype) {
                case UAC2_AC_HEADER:
                    if (d[0] >= UAC2_AC_HEADER_DESC_MIN_SIZE) {
                        ac->bcd_adc = uac2_le16(d, AH_OFF_BCD_ADC);
                        ac->category = d[AH_OFF_CATEGORY];
                        ac->bm_controls = d[AH_OFF_BM_CONTROLS];
                    }
                    break;
                case UAC2_AC_CLOCK_SOURCE:
                    parse_clock_source(ac, d);
                    break;
                case UAC2_AC_CLOCK_SELECTOR:
                    parse_clock_selector(ac, d);
                    break;
                case UAC2_AC_CLOCK_MULTIPLIER:
                    parse_clock_multiplier(ac, d);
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
                    break;
                }
            }
        } else if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE ||
            d[1] == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
            break;  /* left the AC chain */
        }

        offset = (uint16_t)(offset + d[0]);
    }
}

uint8_t uac2_desc_resolve_clock(const uac2_ac_iface_t *ac, uint8_t clock_entity_id) {
    if (ac == NULL) {
        return 0;
    }

    /* Entity IDs are unique, so one hop per entity suffices; the budget breaks cycles. */
    for (uint8_t hops = 0; hops < UAC2_DESC_MAX_ENTITIES + 1; hops++) {
        const uac2_entity_t *e = uac2_desc_find_entity(ac, clock_entity_id);
        if (e == NULL) {
            return 0;
        }

        switch (e->subtype) {
        case UAC2_AC_CLOCK_SOURCE:
            return e->id;
        case UAC2_AC_CLOCK_SELECTOR:
        case UAC2_AC_CLOCK_MULTIPLIER:
            if (e->source_id == 0 || e->source_id == clock_entity_id) {
                return 0;
            }
            clock_entity_id = e->source_id;
            break;
        default:
            return 0;
        }
    }
    return 0;
}

const uac2_entity_t *uac2_desc_find_feature_unit(const uac2_ac_iface_t *ac, uint8_t terminal_id) {
    if (ac == NULL || terminal_id == 0) {
        return NULL;
    }

    const uac2_entity_t *terminal = uac2_desc_find_entity(ac, terminal_id);
    if (terminal == NULL) {
        return NULL;
    }

    /* The Feature Unit that controls the stream sits on the audio path:
     *
     *   playback:  [USB Input Terminal] -> Feature Unit -> Speaker
     *   capture:   Microphone -> Feature Unit -> [USB Output Terminal]
     */
    const bool walk_downstream = (terminal->subtype == UAC2_AC_INPUT_TERMINAL);
    uint8_t id = terminal_id;

    for (uint8_t hops = 0; hops < UAC2_DESC_MAX_ENTITIES + 1; hops++) {
        const uac2_entity_t *e = uac2_desc_find_entity(ac, id);
        if (e == NULL) {
            return NULL;
        }

        if (e->subtype == UAC2_AC_FEATURE_UNIT) {
            return e;
        }
        if (walk_downstream) {
            const uac2_entity_t *next = NULL;
            for (uint8_t i = 0; i < ac->num_entities; i++) {
                const uac2_entity_t *cand = &ac->entities[i];
                if (cand->source_id == id && cand->id != id &&
                    (cand->subtype == UAC2_AC_FEATURE_UNIT ||
                    cand->subtype == UAC2_AC_MIXER_UNIT ||
                    cand->subtype == UAC2_AC_SELECTOR_UNIT ||
                    cand->subtype == UAC2_AC_OUTPUT_TERMINAL)) {
                    next = cand;
                    break;
                }
            }

            if (next == NULL) {
                return NULL;
            }
            id = next->id;
            continue;
        }

        /* Upstream: an Output Terminal starts the walk, anything without a
         * source ends it (dangling or self referencing). */
        if (e->source_id == 0 || e->source_id == id) {
            return NULL;
        }
        id = e->source_id;
    }
    return NULL;
}

static uint8_t ep_sync_type(uint8_t bm_attributes) {
    return (uint8_t)((bm_attributes & USB_BM_ATTRIBUTES_SYNCTYPE_MASK) >> 2);
}

static uint8_t ep_usage_type(uint8_t bm_attributes) {
    return (uint8_t)((bm_attributes & USB_BM_ATTRIBUTES_USAGETYPE_MASK) >> 4);
}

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
/* Class-specific AS interface descriptor, audio20.pdf Table 4-27 */
#define ASG_OFF_TERMINAL_LINK  (3U)
#define ASG_OFF_FORMAT_TYPE    (5U)
#define ASG_OFF_BM_FORMATS     (6U)
#define ASG_OFF_NR_CHANNELS    (10U)
/* Type I Format Type descriptor, frmts20.pdf Table 2-2 */
#define FT_OFF_FORMAT_TYPE     (3U)
#define FT_OFF_SUBSLOT_SIZE    (4U)
#define FT_OFF_BIT_RESOLUTION  (5U)
#define FT_OFF_NUM_RATES       (6U)   /* bSamFreqType */
#define FT_OFF_T_SAM_FREQ      (7U)   /* tSamFreq[]: 3 bytes per entry */
/* Class-specific AS isochronous endpoint descriptor, audio20.pdf Table 4-34 */
#define CSEP_OFF_BM_ATTRIBUTES (3U)
#define CSEP_OFF_LOCK_UNITS    (5U)
#define CSEP_OFF_LOCK_DELAY    (6U)

/** @brief Capture the sampling frequency list of a Type I format descriptor.
 *  frmts20.pdf 2.3.1.1: bSamFreqType is 0 for a continuous {dMIN, dMAX} pair
 *  or the number of discrete frequencies that follow; only the bounds and the
 *  count are kept. */
void uac2_desc_parse_sam_freq(const uint8_t *d, uint8_t off_num_rates,
                              uint8_t off_sam_freq, uac2_desc_alt_t *alt) {
    const uint8_t len = d[0];
    if (len <= off_num_rates) {
        return;
    }

    const uint8_t type = d[off_num_rates];
    uint32_t lo = 0;
    uint32_t hi = 0;
    uint16_t count = 0;

    if (type == 0) {
        /* Continuous: tSamFreq[0] is the minimum, tSamFreq[1] the maximum. */
        if (len < (uint16_t)off_sam_freq + 2U * UAC2_SAM_FREQ_BYTES) {
            return;
        }
        lo = uac2_desc_le24(d + off_sam_freq);
        hi = uac2_desc_le24(d + off_sam_freq + UAC2_SAM_FREQ_BYTES);
        alt->rates_continuous = true;
    } else {
        /* Discrete list; trust only the entries that fit in the descriptor. */
        const size_t available = (size_t)(len - off_sam_freq) / UAC2_SAM_FREQ_BYTES;
        const uint16_t n = (available < type) ? (uint16_t)available : (uint16_t)type;
        if (n == 0) {
            return;
        }
        lo = UINT32_MAX;
        for (uint16_t i = 0; i < n; i++) {
            const uint32_t f = uac2_desc_le24(d + off_sam_freq + UAC2_SAM_FREQ_BYTES * i);
            if (f == 0) {
                continue;
            }
            if (f < lo) {
                lo = f;
            }
            if (f > hi) {
                hi = f;
            }
            count++;
        }
        if (count == 0) {
            return;
        }
    }

    if (lo == 0 || hi == 0) {
        return;
    }

    if (hi < lo) {
        const uint32_t t = lo;
        lo = hi;
        hi = t;
    }

    alt->rate_min = lo;
    alt->rate_max = hi;
    alt->num_rates = count;
}

/** @brief Parse one alternate setting of an AudioStreaming interface.
 *  @param[out] alt   Parsed alternate setting.
 *  @return true when the alternate setting is usable for streaming. */
static bool parse_alt(const uint8_t *cfg, int offset, uint16_t total, uac2_desc_alt_t *alt) {
    const uint8_t *intf = cfg + offset;
    alt->alt = intf[INTF_OFF_ALT_SETTING];
    alt->format_type = UAC2_FORMAT_TYPE_UNDEFINED;
    alt->channels = 0;
    alt->subslot_size = 0;
    alt->bit_resolution = 0;
    alt->ep_addr = 0;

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
        if (d[1] == UAC2_CS_INTERFACE) {
            if (d[0] >= 3U) {

                uint8_t subtype = d[2];
                if (subtype == UAC2_AS_GENERAL && d[0] >= UAC2_AS_GENERAL_DESC_SIZE) {
                    alt->terminal_link = d[ASG_OFF_TERMINAL_LINK];
                    alt->format_type = d[ASG_OFF_FORMAT_TYPE];
                    alt->formats = uac2_le32(d, ASG_OFF_BM_FORMATS);
                    alt->channels = d[ASG_OFF_NR_CHANNELS];
                    alt->has_as_general = true;
                } else if (subtype == UAC2_AS_FORMAT_TYPE && d[0] >= UAC2_FORMAT_TYPE_I_DESC_SIZE) {

                    uint8_t format_type = d[FT_OFF_FORMAT_TYPE];
                    if (format_type == UAC2_FORMAT_TYPE_I ||
                        format_type == UAC2_EXT_FORMAT_TYPE_I) {
                        alt->format_type = format_type;
                        alt->subslot_size = d[FT_OFF_SUBSLOT_SIZE];
                        alt->bit_resolution = d[FT_OFF_BIT_RESOLUTION];
                        alt->has_format_desc = true;
                        parse_sam_freq(d, alt);
                    }
                }
            }
        } else if (d[1] == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
            if (d[0] < USB_EP_DESC_SIZE) {
                LOGW("Endpoint descriptor too short (%u)", d[0]);
                return false;
            }

            const uint8_t ep_addr = d[EP_OFF_ADDRESS];
            const uint8_t attributes = d[EP_OFF_ATTRIBUTES];
            const uint16_t wmax = uac2_le16(d, EP_OFF_WMAXPACKETSIZE);
            uint8_t xfer_type = attributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK;
            uint8_t usage = ep_usage_type(attributes);

            if (xfer_type == USB_TRANSFER_TYPE_ISOCHRONOUS && usage == 1 /* feedback */) {
                /* Explicit feedback endpoint (Table 4-35) */
                alt->has_feedback_ep = true;
                alt->feedback_ep = ep_addr;
            } else if (xfer_type == USB_TRANSFER_TYPE_ISOCHRONOUS && !have_data_ep) {
                alt->ep_addr = ep_addr;
                alt->ep_attributes = attributes;
                alt->ep_wmax = wmax;
                alt->max_packet_size = wmax & USB_W_MAX_PACKET_SIZE_MPS_MASK;
                alt->packet_mult = (wmax & USB_W_MAX_PACKET_SIZE_MULT_MASK) >> 11;
                alt->interval = d[EP_OFF_INTERVAL];
                alt->sync_type = ep_sync_type(attributes);
                alt->implicit_feedback = (usage == 2);
                have_data_ep = true;
            }

            last_ep = ep_addr;
        } else if (d[1] == UAC2_CS_ENDPOINT) {
            if (d[0] >= 3U && d[2] == UAC2_EP_GENERAL &&
                d[0] >= UAC2_CS_EP_DESC_SIZE && have_data_ep && last_ep == alt->ep_addr) {
                alt->max_packets_only =
                    (d[CSEP_OFF_BM_ATTRIBUTES] & UAC2_EP_CS_ATTR_MAX_PACKETS_ONLY) != 0;
                alt->lock_delay_units = d[CSEP_OFF_LOCK_UNITS];
                alt->lock_delay = uac2_le16(d, CSEP_OFF_LOCK_DELAY);
                alt->has_cs_ep = true;
            }
        }

        cur += d[0];
    }

    /* No isochronous data endpoint: the idle setting (section 3.16.2). */
    if (!have_data_ep) {
        return false;
    }
    if (alt->subslot_size == 0 || alt->channels == 0) {
        /* Some devices omit the Type I format descriptor, assume 16 bit PCM. */
        if (alt->formats & UAC2_TYPE_I_PCM) {
            alt->subslot_size = 2;
            alt->bit_resolution = 16;
            alt->format_type = UAC2_FORMAT_TYPE_I;
        } else { return false; }
    }

    /* A Type I setting whose bmFormats holds no linear format cannot be
     * streamed: the driver writes PCM samples, so RAW_DATA puts noise on the
     * wire. A setting with no format at all is accepted. */
    if (alt->formats != 0 && (alt->formats & UAC2_FORMAT_MASK_LINEAR) == 0) {
        LOGW("Alt %u: format 0x%08X is not a linear format, skipping", alt->alt,
             (unsigned)alt->formats);
        return false;
    }
    if (alt->subslot_size > 4 || alt->bit_resolution > alt->subslot_size * 8U) {
        LOGW("Alt %u: invalid subslot %u / resolution %u",
             alt->alt, alt->subslot_size, alt->bit_resolution);
        return false;
    }

    return true;
}

/** @brief Parse all alternate settings of an AudioStreaming interface. */
static bool parse_stream(const uint8_t *cfg, int first_offset, uint16_t total, uint8_t iface_num,
                         uac2_desc_stream_t *stream, const uac2_ac_iface_t *ac) {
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
        if (parse_alt(cfg, offset, total, alt)) {
            /* Resolve the Clock Source that drives this alternate setting: the
             * Terminal named by bCSourceID may be a Selector or a Multiplier,
             * so it is walked to the first Clock Source (audio20.pdf 3.16.3). */
            alt->clock_id = 0;
            const uac2_entity_t *term = uac2_desc_find_entity(ac, alt->terminal_link);
            if (term != NULL &&
                (term->subtype == UAC2_AC_INPUT_TERMINAL ||
                term->subtype == UAC2_AC_OUTPUT_TERMINAL)) {
                alt->clock_id = uac2_desc_resolve_clock(ac, term->clock_id);
            }

            if (alt->clock_id == 0) {
                LOGW("Interface %u alt %u: no clock source for terminal %u",
                     iface_num, alt->alt, alt->terminal_link);
            }

            stream->num_alts++;
        }

        offset += intf[0];
        /* Skip to the next interface descriptor */
        while (offset + 2 <= (int)total) {
            const uint8_t *d = cfg + offset;
            if (d[0] < 2U || offset + d[0] > (int)total) {
                return stream->num_alts > 0;
            }
            if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
                break;
            }
            offset += d[0];
        }
    }
    return stream->num_alts > 0;
}

void uac2_desc_free(uac2_device_model_t *model) {
    if (model == NULL) {
        return;
    }

    free(model->ac_desc);
    model->ac_desc = NULL;
    model->ac_desc_len = 0;
}

/** @brief Parse a UAC 2.0 configuration descriptor once the AC interface is known. */
static esp_err_t parse_v2(const uint8_t *cfg, uint16_t total, uint8_t ac_iface,
                          uac2_device_model_t *model, uac2_desc_status_t *status) {
    model->ac.iface = ac_iface;

    desc_iter_t it = { .base = cfg, .total = total, .offset = (uint16_t)cfg[0] };

    /* Position the iterator just past the AudioControl interface descriptor. */
    while (desc_iter_peek(&it) != NULL) {
        const uint8_t *d = desc_iter_peek(&it);
        const bool is_ac = (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE &&
        d[0] >= USB_INTF_DESC_SIZE && d[2] == ac_iface);
        desc_iter_advance(&it, d);
        if (is_ac) {
            break;
        }
    }

    /* The header wTotalLength may be wrong, so bound the copy by the remaining bytes. */
    const uint8_t *hdr = desc_iter_peek(&it);
    if (hdr != NULL && hdr[1] == UAC2_CS_INTERFACE &&
        hdr[2] == UAC2_AC_HEADER && hdr[0] >= UAC2_AC_HEADER_DESC_MIN_SIZE) {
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
        parse_ac_chain(&model->ac, model->ac_desc, chain_len);
    }

    if (model->ac.bcd_adc == 0) {
        LOGW("No AudioControl header descriptor found");
        uac2_desc_free(model);
        if (status != NULL) {
            *status = UAC2_DESC_MALFORMED;
        }
        return ESP_ERR_NOT_SUPPORTED;
    }

    model->num_streams = 0;
    it.offset = (uint16_t)cfg[0];
    uint8_t last_iface = 0xFF;

    for (const uint8_t *d = desc_iter_peek(&it); d != NULL; d = desc_iter_peek(&it)) {
        if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE && d[0] >= USB_INTF_DESC_SIZE) {
            const uint8_t iface_num = d[2];
            if (d[INTF_OFF_CLASS] == UAC2_CLASS_AUDIO &&
                d[INTF_OFF_SUBCLASS] == UAC2_SUBCLASS_AUDIOSTREAMING &&
                d[INTF_OFF_ALT_SETTING] == 0) {
                if (d[INTF_OFF_PROTOCOL] != UAC2_PROTOCOL_V20) {
                    LOGW("AudioStreaming interface %u uses protocol 0x%02X, skipping",
                         iface_num, d[INTF_OFF_PROTOCOL]);
                    last_iface = iface_num;
                    desc_iter_advance(&it, d);
                    continue;
                }
                if (model->num_streams >= UAC2_DESC_MAX_STREAMS) {
                    LOGW("More than %d AudioStreaming interfaces, ignoring the rest",
                         UAC2_DESC_MAX_STREAMS);
                    break;
                }
                if (iface_num == last_iface) {
                    desc_iter_advance(&it, d);
                    continue;
                }

                last_iface = iface_num;

                uac2_desc_stream_t *stream = &model->streams[model->num_streams];
                memset(stream, 0, sizeof(*stream));
                stream->iface = iface_num;

                if (parse_stream(cfg, (int)it.offset, total, iface_num, stream, &model->ac)) {
                    /* Determine direction and terminal details from the first usable setting */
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
        }

        desc_iter_advance(&it, d);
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

esp_err_t uac2_desc_parse(const uint8_t *cfg, uint16_t len,
                          uac2_device_model_t *model, uac2_desc_status_t *status) {
    if (status != NULL) {
        *status = UAC2_DESC_MALFORMED;
    }

    if (cfg == NULL || model == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(model, 0, sizeof(*model));

    /* The configuration descriptor header itself must be present. */
    if (len < USB_CONFIG_DESC_SIZE || cfg[1] != USB_B_DESCRIPTOR_TYPE_CONFIGURATION) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint16_t total = uac2_le16(cfg, 2U);

    if (total < USB_CONFIG_DESC_SIZE || total > len) {
        LOGW("Configuration wTotalLength %u does not fit in %u bytes", total, len);
        return ESP_ERR_INVALID_STATE;
    }

    /* Locate the AudioControl interface. The bcdADC inside the chain is
     * believed over bInterfaceProtocol, devices ship the two inconsistently. */
    desc_iter_t it = { .base = cfg, .total = total, .offset = (uint16_t)cfg[0] };
    uint8_t ac_iface = 0;
    uint8_t protocol = 0;
    bool found_ac = false;
    for (const uint8_t *d = desc_iter_peek(&it); d != NULL; d = desc_iter_peek(&it)) {
        if (d[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE && d[0] >= USB_INTF_DESC_SIZE &&
            d[INTF_OFF_CLASS] == UAC2_CLASS_AUDIO &&
            d[INTF_OFF_SUBCLASS] == UAC2_SUBCLASS_AUDIOCONTROL) {
            ac_iface = d[2];
            protocol = d[INTF_OFF_PROTOCOL];
            found_ac = true;
            break;
        }
        desc_iter_advance(&it, d);
    }

    if (!found_ac) {
        LOGW("No AudioControl interface");
        if (status != NULL) {
            *status = UAC2_DESC_NO_AC_INTERFACE;
        }
        return ESP_ERR_NOT_SUPPORTED;
    }

    /* The release number in the AC header decides the descriptor layout,
     * bInterfaceProtocol is only a hint: devices report 0x00 with a 2.0 chain. */
    uint16_t bcd_adc = 0;
    desc_iter_t probe = it;                         /* at the AC interface descriptor */
    const uint8_t *pd = desc_iter_peek(&probe);

    if (pd != NULL) {
        desc_iter_advance(&probe, pd);
    }

    for (pd = desc_iter_peek(&probe); pd != NULL; pd = desc_iter_peek(&probe)) {
        if (pd[1] == UAC2_CS_INTERFACE && pd[0] >= 4U && pd[2] == UAC2_AC_HEADER) {
            bcd_adc = uac2_le16(pd, AH_OFF_BCD_ADC);
            break;
        }
        if (pd[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
            break;
        }
        desc_iter_advance(&probe, pd);
    }

    if ((bcd_adc & 0xFF00U) == UAC2_BCD_ADC_V10) {
#if !CONFIG_UAC2_DISABLE_UAC1
        return uac2_desc_parse_v1(cfg, total, ac_iface, model, status);
#else
        LOGW("AudioControl interface %u is UAC 1.0, which this build does not support",
             ac_iface);
        if (status != NULL) {
            *status = UAC2_DESC_NOT_UAC2;
        }
        return ESP_ERR_NOT_SUPPORTED;
#endif
    }

    if ((bcd_adc & 0xFF00U) == UAC2_BCD_ADC_V20) {
        return parse_v2(cfg, total, ac_iface, model, status);
    }

    /* No usable header: fall back on the protocol byte, then give up. */
    switch (protocol) {
    case UAC2_PROTOCOL_V20:
        return parse_v2(cfg, total, ac_iface, model, status);
    case UAC2_PROTOCOL_V10:
#if !CONFIG_UAC2_DISABLE_UAC1
        return uac2_desc_parse_v1(cfg, total, ac_iface, model, status);
#else
        break;
#endif
    default:
        break;
    }

    LOGW("AudioControl interface %u uses unsupported protocol 0x%02X (bcdADC 0x%04X)",
         ac_iface, protocol, bcd_adc);
    if (status != NULL) {
        *status = UAC2_DESC_NOT_UAC2;
    }
    return ESP_ERR_NOT_SUPPORTED;
}
