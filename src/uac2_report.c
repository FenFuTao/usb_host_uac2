/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Human readable report of a parsed audio device.
 *
 * Pure module: it formats what the parser produced and touches nothing else,
 * so the text is covered by the native test suite.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "uac2_report.h"

#if defined(__GNUC__) || defined(__clang__)
#define UAC2_PRINTF_ATTR(a, b) __attribute__((format(printf, a, b)))
#else
#define UAC2_PRINTF_ATTR(a, b)
#endif

typedef struct {
    char  *buf;      /*!< Destination, NULL when only measuring */
    size_t len;      /*!< Bytes written so far, excluding the NUL */
    size_t cap;      /*!< Size of buf */
    size_t need;     /*!< Bytes the complete report requires, excluding the NUL */
} report_buf_t;

static void rb_vprintf(report_buf_t *b, const char *fmt, va_list ap) {
    /* snprintf semantics: the length is always counted, even when the text is
     * dropped, so a caller can measure first and allocate exactly. */
    const size_t room = (b->buf != NULL && b->len < b->cap) ? (b->cap - b->len) : 0;
    char *dst = (room > 0) ? (b->buf + b->len) : NULL;
    const int n = vsnprintf(dst, room, fmt, ap);

    if (n < 0) {
        return;
    }

    b->need += (size_t)n;

    if (dst == NULL) {
        return;
    }
    if ((size_t)n < room) {
        b->len += (size_t)n;
    } else {
        /* Truncated: vsnprintf already wrote the NUL at the end of the room. */
        b->len = b->cap - 1U;
    }
}

static void UAC2_PRINTF_ATTR(2, 3) rb_printf(report_buf_t *b, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    rb_vprintf(b, fmt, ap);
    va_end(ap);
}

const char *uac2_speed_to_str(uint8_t speed) {
    switch (speed) {
    case UAC2_SPEED_LOW:   return "Low-Speed (1.5 Mbit/s)";
    case UAC2_SPEED_FULL:  return "Full-Speed (12 Mbit/s)";
    case UAC2_SPEED_HIGH:  return "High-Speed (480 Mbit/s)";
    default:               return "Unknown";
    }
}

const char *uac2_stream_event_to_str(uac2_stream_event_t event) {
    switch (event) {
    case UAC2_STREAM_EVENT_STARTED:        return "STARTED";
    case UAC2_STREAM_EVENT_STOPPED:        return "STOPPED";
    case UAC2_STREAM_EVENT_UNDERRUN:       return "UNDERRUN";
    case UAC2_STREAM_EVENT_TRANSFER_ERROR: return "TRANSFER_ERROR";
    case UAC2_STREAM_EVENT_FEEDBACK_LOST:  return "FEEDBACK_LOST";
    case UAC2_STREAM_EVENT_DISCONNECTED:   return "DISCONNECTED";
    case UAC2_STREAM_EVENT_SUSPENDED:      return "SUSPENDED";
    case UAC2_STREAM_EVENT_RESUMED:        return "RESUMED";
    default:                               return "UNKNOWN";
    }
}

const char *uac2_session_state_to_str(uac2_session_state_t state) {
    switch (state) {
    case UAC2_SESSION_STATE_IDLE:         return "IDLE";
    case UAC2_SESSION_STATE_CONNECTED:    return "CONNECTED";
    case UAC2_SESSION_STATE_STREAMING:    return "STREAMING";
    case UAC2_SESSION_STATE_DISCONNECTED: return "DISCONNECTED";
    default:                              return "UNKNOWN";
    }
}

typedef struct {
    uint32_t    bit;
    const char *name;
} bit_name_t;

/* Decodes a bitmap into names. A set bit this build does not know is printed
 * as a raw mask instead of being dropped. */
static size_t bit_names_to_str(uint32_t bits, char *out, size_t out_len, const bit_name_t *known,
                               size_t known_count, const char *empty) {
    if (out == NULL || out_len == 0) {
        return 0;
    }
    out[0] = '\0';

    if (bits == 0) {
        const int n = snprintf(out, out_len, "%s", empty);
        return (n > 0 && (size_t)n < out_len) ? (size_t)n : strlen(out);
    }

    size_t len = 0;
    uint32_t left = bits;

    for (size_t i = 0; i < known_count; i++) {
        if ((bits & known[i].bit) == 0) {
            continue;
        }
        left &= ~known[i].bit;
        const size_t room = out_len - len;
        const int n = snprintf(out + len, room, "%s%s", (len != 0) ? ", " : "", known[i].name);
        if (n < 0 || (size_t)n >= room) {
            return strlen(out);
        }
        len += (size_t)n;
    }

    if (left != 0) {
        const size_t room = out_len - len;
        const int n = snprintf(out + len, room, "%s0x%08" PRIX32, (len != 0) ? ", " : "", left);
        if (n < 0 || (size_t)n >= room) {
            return strlen(out);
        }
        len += (size_t)n;
    }
    return len;
}

size_t uac2_session_flags_to_str(uint32_t flags, char *out, size_t out_len) {
    static const bit_name_t known[] = {
        { UAC2_SESSION_FLAG_FIRST_ATTACH,     "FIRST_ATTACH"     },
        { UAC2_SESSION_FLAG_RECONNECTED,      "RECONNECTED"      },
        { UAC2_SESSION_FLAG_DEVICE_REPLACED,  "DEVICE_REPLACED"  },
        { UAC2_SESSION_FLAG_PLAYBACK_BLOCKED, "PLAYBACK_BLOCKED" },
        { UAC2_SESSION_FLAG_STREAMING,        "STREAMING"        },
    };
    return bit_names_to_str(flags, out, out_len, known, sizeof(known) / sizeof(known[0]), "NONE");
}

const char *uac2_terminal_type_to_str(uint16_t type) {
    switch (type) {
    case UAC2_TERMINAL_USB_UNDEFINED:      return "USB Undefined";
    case UAC2_TERMINAL_USB_STREAMING:      return "USB Streaming";
    case UAC2_TERMINAL_USB_VENDOR_SPEC:    return "USB Vendor Specific";
    case UAC2_INPUT_TERMINAL_UNDEFINED:    return "Input Undefined";
    case UAC2_INPUT_TERMINAL_MICROPHONE:   return "Microphone";
    case 0x0202:                           return "Desktop Microphone";
    case 0x0203:                           return "Personal Microphone";
    case 0x0204:                           return "Omni-directional Microphone";
    case UAC2_INPUT_TERMINAL_MIC_ARRAY:    return "Microphone Array";
    case 0x0206:                           return "Processing Microphone Array";
    case UAC2_OUTPUT_TERMINAL_UNDEFINED:   return "Output Undefined";
    case UAC2_OUTPUT_TERMINAL_SPEAKER:     return "Speaker";
    case UAC2_OUTPUT_TERMINAL_HEADPHONES:  return "Headphones";
    case 0x0303:                           return "Head Mounted Display Audio";
    case 0x0304:                           return "Desktop Speaker";
    case 0x0305:                           return "Room Speaker";
    case 0x0306:                           return "Communication Speaker";
    case 0x0307:                           return "Low Frequency Effects Speaker";
    case 0x0400:                           return "Bi-directional Undefined";
    case 0x0401:                           return "Handset";
    case 0x0402:                           return "Headset";
    case 0x0403:                           return "Speakerphone";
    case 0x0404:                           return "Echo-suppressing Speakerphone";
    case 0x0405:                           return "Echo-canceling Speakerphone";
    case 0x0501:                           return "Phone Line";
    case 0x0502:                           return "Telephone";
    case 0x0503:                           return "Down Line Phone";
    case 0x0601:                           return "Analog Connector";
    case 0x0602:                           return "Digital Audio Interface";
    case 0x0603:                           return "Line Connector";
    case 0x0604:                           return "Legacy Audio Connector";
    case 0x0605:                           return "S/PDIF Interface";
    case 0x0608:                           return "ADAT Lightpipe";
    case 0x060A:                           return "MADI";
    case 0x0703:                           return "CD Player";
    case 0x0706:                           return "Compressed Audio Player";
    case 0x0712:                           return "Multi-track Recorder";
    case 0x0713:                           return "Synthesizer";
    default:                               return "Unknown";
    }
}

const char *uac2_category_to_str(uint8_t category) {
    switch (category) {
    case 0x00: return "Undefined";
    case 0x01: return "Desktop Speaker";
    case 0x02: return "Home Theater";
    case 0x03: return "Microphone";
    case 0x04: return "Headset";
    case 0x05: return "Telephone";
    case 0x06: return "Converter";
    case 0x07: return "Voice/Sound Recorder";
    case 0x08: return "I/O Box";
    case 0x09: return "Musical Instrument";
    case 0x0A: return "Pro-Audio";
    case 0x0B: return "Audio/Video";
    case 0x0C: return "Control Panel";
    case 0xFF: return "Other";
    default:   return "Unknown";
    }
}

const char *uac2_ac_subtype_to_str(uint8_t subtype) {
    switch (subtype) {
    case UAC2_AC_HEADER:                return "AC Header";
    case UAC2_AC_INPUT_TERMINAL:        return "Input Terminal";
    case UAC2_AC_OUTPUT_TERMINAL:       return "Output Terminal";
    case UAC2_AC_MIXER_UNIT:            return "Mixer Unit";
    case UAC2_AC_SELECTOR_UNIT:         return "Selector Unit";
    case UAC2_AC_FEATURE_UNIT:          return "Feature Unit";
    case UAC2_AC_EFFECT_UNIT:           return "Effect Unit";
    case UAC2_AC_PROCESSING_UNIT:       return "Processing Unit";
    case UAC2_AC_EXTENSION_UNIT:        return "Extension Unit";
    case UAC2_AC_CLOCK_SOURCE:          return "Clock Source";
    case UAC2_AC_CLOCK_SELECTOR:        return "Clock Selector";
    case UAC2_AC_CLOCK_MULTIPLIER:      return "Clock Multiplier";
    case UAC2_AC_SAMPLE_RATE_CONVERTER: return "Sample Rate Conv";
    default:                            return "Unknown";
    }
}

const char *uac2_clock_type_to_str(uint8_t attributes) {
    switch (attributes & UAC2_CLOCK_TYPE_MASK) {
    case UAC2_CLOCK_TYPE_EXT:          return "external";
    case UAC2_CLOCK_TYPE_FIXED:        return "fixed";
    case UAC2_CLOCK_TYPE_VARIABLE:     return "variable";
    case UAC2_CLOCK_TYPE_PROGRAMMABLE: return "programmable";
    default:                           return "unknown";
    }
}

size_t uac2_format_bits_to_str(uint32_t formats, char *out, size_t out_len) {
    static const bit_name_t known[] = {
        { UAC2_TYPE_I_PCM,        "PCM" },
        { UAC2_TYPE_I_PCM8,       "PCM8" },
        { UAC2_TYPE_I_IEEE_FLOAT, "IEEE_FLOAT" },
        { UAC2_TYPE_I_ALAW,       "ALAW" },
        { UAC2_TYPE_I_MULAW,      "MULAW" },
        { UAC2_TYPE_I_RAW_DATA,   "RAW_DATA" },
    };
    return bit_names_to_str(formats, out, out_len, known, sizeof(known) / sizeof(known[0]), "none");
}

static void report_entity(report_buf_t *b, const uac2_ac_iface_t *ac, const uac2_entity_t *e) {
    rb_printf(b, "       ID %-3u %-18s", (unsigned)e->id, uac2_ac_subtype_to_str(e->subtype));

    switch (e->subtype) {
    case UAC2_AC_INPUT_TERMINAL:
    case UAC2_AC_OUTPUT_TERMINAL:
        rb_printf(b, "%s (0x%04X), %u ch, source %u, clock %u, controls 0x%04X",
                  uac2_terminal_type_to_str(e->terminal_type), (unsigned)e->terminal_type,
                  (unsigned)e->num_channels, (unsigned)e->source_id, (unsigned)e->clock_id,
                  (unsigned)e->bm_controls16);
        break;
    case UAC2_AC_FEATURE_UNIT: {
        rb_printf(b, "source %u, %u channel entries", (unsigned)e->source_id,
                  (unsigned)e->num_feature_ch);
        /* The bitmaps of the individual channels decide whether a control can
         * be used at all, so they are printed one by one. */
        const uac2_fu_t *fu = (ac != NULL) ? uac2_desc_find_fu(ac, e->id) : NULL;
        if (fu != NULL) {
            for (uint8_t ch = 0; ch < fu->num_channels && ch < UAC2_DESC_FU_MAX_CHANNELS; ch++) {
                if (ch == 0) {
                    rb_printf(b, ", master 0x%08" PRIX32, fu->ch[0]);
                } else {
                    rb_printf(b, ", ch%u 0x%08" PRIX32, (unsigned)ch, fu->ch[ch]);
                }
            }
        } else {
            rb_printf(b, ", master 0x%08" PRIX32 ", any 0x%08" PRIX32,
                      e->bm_controls32, e->feature_or);
        }
        break;
    }
    case UAC2_AC_CLOCK_SOURCE:
        rb_printf(b, "%s%s, controls 0x%02X", uac2_clock_type_to_str(e->clock_type),
                  (e->clock_type & UAC2_CLOCK_SYNC_TO_SOF) ? ", sync to SOF" : "",
                  (unsigned)e->bm_controls);
        break;
    case UAC2_AC_MIXER_UNIT:
    case UAC2_AC_SELECTOR_UNIT:
    case UAC2_AC_CLOCK_SELECTOR:
    case UAC2_AC_CLOCK_MULTIPLIER:
        rb_printf(b, "source %u, %u input pin(s), controls 0x%02X",
                  (unsigned)e->source_id, (unsigned)e->nr_in_pins, (unsigned)e->bm_controls);
        break;
    default:
        rb_printf(b, "source %u", (unsigned)e->source_id);
        break;
    }

    if (e->string_index != 0) {
        rb_printf(b, ", string %u", (unsigned)e->string_index);
    }
    rb_printf(b, "\n");
}

static void report_alt(report_buf_t *b, const uac2_report_alt_t *alt, bool v1) {
    static const char *const sync_names[] = { "none", "asynchronous", "adaptive", "synchronous" };
    const uac2_alt_info_t *a = alt->info;

    rb_printf(b, "       alt %u: %u ch x %u bit (%u byte subslot), EP 0x%02X mps %u%s, "
                 "interval %u, %s%s%s\n",
              (unsigned)a->alt, (unsigned)a->channels, (unsigned)a->bit_resolution,
              (unsigned)a->subslot_size, (unsigned)alt->ep_addr, (unsigned)a->max_packet_size,
              a->packet_mult ? " high-bandwidth" : "", (unsigned)a->interval,
              sync_names[a->sync_type & 0x3U],
              a->has_feedback_ep ? ", feedback EP" : "",
              a->max_packets_only ? ", max packets only" : "");

    char formats[96];
    (void)uac2_format_bits_to_str(a->formats, formats, sizeof(formats));

    rb_printf(b, "              formats %s (0x%08" PRIX32 ")", formats, a->formats);
    if (a->clock_id != 0) {
        rb_printf(b, ", clock source %u", (unsigned)a->clock_id);
    } else if (v1) {
        rb_printf(b, ", no clock entity");
    }
    if (a->rate_min != 0) {
        if (a->rates_continuous) {
            rb_printf(b, ", rates %" PRIu32 "..%" PRIu32 " Hz continuous",
                      a->rate_min, a->rate_max);
        } else {
            rb_printf(b, ", rates %" PRIu32 "..%" PRIu32 " Hz (%u discrete)",
                      a->rate_min, a->rate_max, (unsigned)a->num_rates);
        }
    }
    rb_printf(b, "\n");

    /* Details that only some devices declare. */
    const char *sep = "";

    if (a->format_type != 0 && a->format_type != UAC2_FORMAT_TYPE_I) {
        rb_printf(b, "              %sformat type %u (not streamable)", sep,
                  (unsigned)a->format_type);
        sep = ", ";
    }
    if (a->lock_delay != 0) {
        rb_printf(b, "%slock delay %u (units %u)", sep, (unsigned)a->lock_delay,
                  (unsigned)a->lock_delay_units);
        sep = ", ";
    }
    if (a->implicit_feedback) {
        rb_printf(b, "%simplicit feedback", sep);
        sep = ", ";
    }
    if (a->freq_ctrl_supported) {
        rb_printf(b, "%sendpoint rate control", sep);
        sep = ", ";
    }
    if (sep[0] != '\0') {
        rb_printf(b, "\n");
    }
}

static void report_stream(report_buf_t *b, const uac2_report_stream_t *s, bool v1) {
    const char *dir_name = (s->info.dir == (uint8_t)UAC2_DIR_TX) ? "PLAYBACK" : "CAPTURE";
    rb_printf(b, "  ---- Interface %u: %s, terminal %s (0x%04X) ----\n",
              (unsigned)s->info.iface, dir_name,
              uac2_terminal_type_to_str(s->info.terminal_type), (unsigned)s->info.terminal_type);

    if (s->info.has_feature_unit) {
        rb_printf(b, "       Feature Unit %u (mute %s, volume %s)\n",
                  (unsigned)s->info.feature_unit_id, s->info.mute_supported ? "rw" : "no",
                  s->info.volume_supported ? "rw" : "no");
    }

    for (uint8_t a = 0; a < s->num_alts; a++) {
        if (s->alts == NULL || s->alts[a].info == NULL) {
            continue;
        }
        report_alt(b, &s->alts[a], v1);
    }
}

size_t uac2_report_format(const uac2_report_device_t *dev, char *out, size_t out_len) {
    if (out != NULL && out_len > 0) {
        out[0] = '\0';
    }

    report_buf_t b = { out, 0, out_len, 0 };

    if (dev == NULL || dev->info == NULL) {
        rb_printf(&b, "(no device)\n");
        return b.need;
    }

    const uac2_device_info_t *i = dev->info;
    const bool v1 = ((i->bcd_adc & 0xFF00U) == UAC2_BCD_ADC_V10);

    rb_printf(&b, "==================== UAC %s device ====================\n", v1 ? "1.0" : "2.0");
    rb_printf(&b, "  Model       : %s %s\n", i->manufacturer[0] ? i->manufacturer : "(unknown)",
              i->product[0] ? i->product : "(unknown)");
    rb_printf(&b, "  Serial      : %s\n", i->serial[0] ? i->serial : "(unknown)");
    rb_printf(&b, "  VID:PID     : %04X:%04X (bcdDevice %04X, bcdUSB %04X)\n",
              (unsigned)i->vid, (unsigned)i->pid, (unsigned)i->bcd_device, (unsigned)i->bcd_usb);
    rb_printf(&b, "  USB address : %u, port %u\n", (unsigned)i->addr, (unsigned)i->port);
    rb_printf(&b, "  Speed       : %s\n", uac2_speed_to_str(i->speed));
    rb_printf(&b, "  Audio class : bcdADC %04X (UAC %s), category %s\n", (unsigned)i->bcd_adc,
              v1 ? "1.0" : "2.0", uac2_category_to_str(i->category));
    rb_printf(&b, "  AC interface: %u, %u AudioStreaming interface(s)\n",
              (unsigned)i->ac_iface, (unsigned)i->num_streams);

    if (dev->ac != NULL && dev->ac->num_entities > 0) {
        const uint8_t count = (dev->ac->num_entities > UAC2_DESC_MAX_ENTITIES)
                                  ? (uint8_t)UAC2_DESC_MAX_ENTITIES : dev->ac->num_entities;
        rb_printf(&b, "  ---- AudioControl entities (%u) ----\n", (unsigned)count);
        for (uint8_t e = 0; e < count; e++) {
            report_entity(&b, dev->ac, &dev->ac->entities[e]);
        }
    }

    for (uint8_t s = 0; s < dev->num_streams; s++) {
        if (dev->streams == NULL) {
            break;
        }
        report_stream(&b, &dev->streams[s], v1);
    }

    rb_printf(&b, "========================================================\n");
    return b.need;
}
