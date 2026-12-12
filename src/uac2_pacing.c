/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Isochronous packet pacing, explicit feedback normalisation and rate
 * selection, free of any ESP-IDF dependency so that it can be host tested.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <limits.h>

#include "esp_err.h"
#include "usb/uac2_types.h"
#include "uac2_pacing.h"

void uac2_pacing_init(uac2_pacing_t *p, uint32_t rate, uint32_t period_den) {
    if (p == NULL) {
        return;
    }
    if (period_den == 0) {
        period_den = 1;
    }
    p->period_den = period_den;
    p->frames_floor = rate / period_den;
    p->rate_rem = rate % period_den;
    p->frames_ceil = p->frames_floor + (p->rate_rem ? 1U : 0U);
    p->accum = 0;
    p->has_fraction = (p->rate_rem != 0);
}

uint32_t uac2_pacing_next(uac2_pacing_t *p) {
    if (p == NULL) {
        return 0;
    }
    if (!p->has_fraction) {
        return p->frames_floor;
    }
    /* Fractional accumulation in units of 1/period_den frames (frmts20.pdf
     * 2.3.1.1): a large packet is emitted as soon as the fraction reaches one. */
    p->accum += p->rate_rem;
    if (p->accum >= p->period_den) {
        p->accum -= p->period_den;
        return p->frames_ceil;
    }
    return p->frames_floor;
}

uint32_t uac2_rate_to_q16(uint32_t rate, uint32_t period_den) {
    if (period_den == 0) {
        return 0;
    }
    /* Samples per service period in Q16.16, rounded to the nearest value:
     * truncating biases the generator low, which is audible as a slow drift. */
    return (uint32_t)(((uint64_t)rate * 65536ULL + (period_den / 2U)) / period_den);
}

uint32_t uac2_q16_to_rate(uint32_t freq_q16, uint32_t period_den) {
    return (uint32_t)(((uint64_t)freq_q16 * period_den) >> 16);
}

bool uac2_pacing_set_feedback(uac2_pacing_t *p, uint32_t freq_q16, uint32_t nominal,
                              uint32_t max_frames) {
    if (p == NULL || nominal == 0) {
        return false;
    }
    /* Reject values that are implausible for a real crystal: the device clock
     * can drift, but not by an order of magnitude. */
    uint32_t lo = nominal - (nominal >> 3);      /* -12.5% */
    uint32_t hi = nominal + (nominal >> 1);      /* +50%  */
    if (freq_q16 < lo || freq_q16 > hi) {
        return false;
    }

    uint32_t frames = freq_q16 >> 16;
    uint32_t frac = freq_q16 & 0xFFFFU;
    if (max_frames != 0 && frames >= max_frames) {
        frames = max_frames;
        frac = 0;
    }

    p->frames_floor = frames;
    p->rate_rem = frac;
    p->frames_ceil = frames + (frac ? 1U : 0U);
    p->has_fraction = (frac != 0);
    /* period_den becomes 65536 so that the accumulator works on the Q16 fraction */
    p->period_den = 65536U;
    p->accum = 0;
    return true;
}

/** @brief Absolute difference of two Q16.16 values. */
static uint32_t q16_abs_diff(uint32_t a, uint32_t b) {
    return (a > b) ? (a - b) : (b - a);
}

bool uac2_feedback_normalize(uint32_t raw, uint8_t byte_count, uint32_t nominal_q16,
                             int8_t *shift, uint32_t *out_q16) {
    if (shift == NULL || out_q16 == NULL || nominal_q16 == 0) {
        return false;
    }
    if (byte_count != 3 && byte_count != 4) {
        return false;
    }

    /* frmts20.pdf 2.3.3.4: full speed reports 10.14 in three bytes, high speed
     * 16.16 in four bytes. Both are converted to Q16.16 samples per period. */
    uint32_t f = (byte_count == 3) ? ((raw & 0x00FFFFFFU) << 2) : raw;
    /* "no information" */
    if (f == 0) {
        return false;
    }

    if (*shift == INT8_MIN) {
        /* Devices that ship the wrong format family are detected from the
         * data: adjacent shifts differ by a factor of two, so the shift with
         * the smallest distance to the nominal value is unambiguous. */
        int8_t best_shift = 0;
        uint32_t best = f;
        uint32_t best_err = q16_abs_diff(f, nominal_q16);

        for (int8_t s = 1; s <= 8; s++) {
            if (f > (UINT32_MAX >> (uint8_t)s)) {
                break;
            }
            const uint32_t cand = f << (uint8_t)s;
            const uint32_t err = q16_abs_diff(cand, nominal_q16);
            if (err < best_err) {
                best_err = err;
                best = cand;
                best_shift = s;
            }
        }
        for (int8_t s = -1; s >= -8; s--) {
            const uint32_t cand = f >> (uint8_t)(-s);
            const uint32_t err = q16_abs_diff(cand, nominal_q16);
            if (err < best_err) {
                best_err = err;
                best = cand;
                best_shift = s;
            }
        }
        f = best;
        *shift = best_shift;
    } else if (*shift >= 0) {
        if (f > (UINT32_MAX >> (uint8_t)*shift)) {
            *shift = INT8_MIN;      /* outgrew the word, detect again */
            return false;
        }
        f <<= (uint8_t)*shift;
    } else {
        f >>= (uint8_t)(-*shift);
    }

    /* A real device clock deviates by a few hundred ppm, not by a percent, so
     * 12.5% is already extremely generous; rejecting more makes the format
     * detection reliable. */
    if (q16_abs_diff(f, nominal_q16) > (nominal_q16 >> 3)) {
        *shift = INT8_MIN;          /* the shift was wrong, detect again */
        return false;
    }

    *out_q16 = f;
    return true;
}

esp_err_t uac2_pick_rate(const uac2_rate_range_t *ranges, uint16_t num_ranges,
                         const uac2_rate_request_t *req, uint32_t *rate) {
    if (ranges == NULL || req == NULL || rate == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (num_ranges == 0) {
        return ESP_ERR_NOT_FOUND;
    }

    uint32_t want = req->preferred_rate;
    uint32_t best = 0;
    uint32_t best_dist = UINT32_MAX;
    bool found = false;

    for (uint16_t i = 0; i < num_ranges; i++) {
        const uac2_rate_range_t *r = &ranges[i];
        if (r->min == 0 && r->max == 0) {
            continue;
        }
        uint32_t lo = r->min;
        uint32_t hi = (r->max >= r->min) ? r->max : r->min;
        if (req->min_rate != 0 && hi < req->min_rate) {
            continue;
        }
        if (req->max_rate != 0 && lo > req->max_rate) {
            continue;
        }
        lo = (req->min_rate > lo) ? req->min_rate : lo;
        if (req->max_rate != 0 && hi > req->max_rate) {
            hi = req->max_rate;
        }
        if (lo > hi) {
            continue;
        }

        uint32_t candidate = want;
        uint32_t dist = 0;
        if (want == 0) {
            candidate = lo;
        } else if (want < lo) {
            candidate = lo;
            dist = lo - want;
        } else if (want > hi) {
            candidate = hi;
            dist = want - hi;
        }

        /* A continuous range reports a resolution; snap to it when it is sane. */
        if (r->res > 1 && dist == 0 && want != 0 && want >= r->min && want <= hi) {
            uint32_t steps = (candidate - r->min) / r->res;
            uint32_t snapped = r->min + steps * r->res;
            if (snapped <= hi) {
                candidate = snapped;
            }
        }

        if (!found || dist < best_dist) {
            best = candidate;
            best_dist = dist;
            found = true;
        }
    }

    if (!found) {
        return ESP_ERR_NOT_FOUND;
    }
    if (req->exact_only && want != 0 && best != want) {
        return ESP_ERR_NOT_FOUND;
    }

    *rate = best;
    return ESP_OK;
}

uint32_t uac2_periods_per_second(bool high_speed, uint8_t binterval) {
    if (binterval == 0) {
        binterval = 1;
    }

    if (!high_speed) {
        /* Full speed: one transfer opportunity per 1 ms frame. The
         * specification requires bInterval to be 1, and a device that declares
         * more still transfers every frame, so the field is ignored, as the
         * espressif UAC 1.0 driver does: honouring it would halve or quarter
         * the audio rate and the stream would play at the wrong speed. */
        return 1000U;
    }

    /* High speed: one service period every 2^(bInterval - 1) microframes. The
     * field reaches 16, which would be 32768 microframes; clamp instead of
     * overflowing the shift and never report zero periods. */
    const uint32_t span = (binterval > 13U) ? 8192U : (1UL << (binterval - 1U));
    const uint32_t periods = 8000U / span;
    return (periods != 0U) ? periods : 1U;
}

uint32_t uac2_isoc_interval(bool high_speed, uint8_t binterval) {
    if (binterval == 0) {
        binterval = 1;
    }
    if (!high_speed) {
        /* Full speed: the controller spaces the packets of a transfer by
         * 2^(bInterval - 1) frames and the specification only allows
         * bInterval 1 for a full speed isochronous endpoint. */
        return 1U;
    }
    /* High speed: 2^(bInterval - 1) microframes, with the same clamp the
     * service period derivation uses. */
    return (binterval > 13U) ? 8192U : (1UL << (binterval - 1U));
}

uint32_t uac2_isoc_packets_limit(bool high_speed, uint8_t binterval) {
    const uint32_t interval = uac2_isoc_interval(high_speed, binterval);
    if (interval > UAC2_ISOC_DESCRIPTOR_LIST) {
        return 0U;
    }
    return UAC2_ISOC_DESCRIPTOR_LIST / interval;
}

bool uac2_isoc_interval_supported(bool high_speed, uint8_t binterval) {
    if (!high_speed) {
        /* USB 2.0 table 9-13: a full speed isochronous endpoint has to
         * declare bInterval 1. A device that declares more would be sampled
         * every 2^(bInterval - 1) frames, which no longer matches the paced rate. */
        return (binterval == 0 || binterval == 1);
    }
    return uac2_isoc_packets_limit(true, binterval) > 0U;
}

uint32_t uac2_frame_bytes(uint8_t channels, uint8_t subslot_size) {
    if (channels == 0 || subslot_size == 0) {
        return 0;
    }
    return (uint32_t)channels * (uint32_t)subslot_size;
}

bool uac2_payload_fits(uint32_t rate, uint8_t channels, uint8_t subslot_size,
                       uint16_t max_packet_size, uint8_t packet_mult,
                       uint32_t periods_per_second) {
    const uint32_t frame_bytes = uac2_frame_bytes(channels, subslot_size);
    if (rate == 0 || frame_bytes == 0 || max_packet_size == 0 || periods_per_second == 0) {
        return false;
    }

    /* Worst case service period: the ceiling of the average frame count. */
    const uint32_t frames = (rate + periods_per_second - 1U) / periods_per_second;

    /* A high bandwidth endpoint sends packet_mult + 1 packets per period. */
    const uint32_t packets = (uint32_t)packet_mult + 1U;
    const uint64_t capacity = (uint64_t)max_packet_size * packets;
    const uint64_t needed = (uint64_t)frames * frame_bytes;

    return needed <= capacity;
}
