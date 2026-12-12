/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Isochronous packet pacing, explicit feedback normalisation and sampling rate
 * selection, free of any ESP-IDF dependency so that it can be host tested.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"
#include "usb/uac2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief State of the packet pacing generator.
 *
 *  Mirrors frmts20.pdf 2.3.1.1: every service period carries floor(n_av) or
 *  floor(n_av) + 1 frames; a large packet follows once the fraction reaches one. */
typedef struct {
    uint32_t frames_floor;   /*!< floor(frames per service period) */
    uint32_t frames_ceil;    /*!< floor(frames per service period) + 1 */
    uint32_t period_den;     /*!< Denominator of the fractional accumulator */
    uint32_t rate_rem;       /*!< Accumulated numerator per service period */
    uint32_t accum;          /*!< Running accumulator */
    bool     has_fraction;   /*!< The average is not an integer */
} uac2_pacing_t;

/** @brief Initialise the pacing generator.
 *  @param[out] p         Generator state.
 *  @param[in] rate       Sampling frequency in Hz.
 *  @param[in] period_den Service periods per second: 1000 full speed,
 *                        8000 >> log2(bInterval) high speed. */
void uac2_pacing_init(uac2_pacing_t *p, uint32_t rate, uint32_t period_den);

/** @brief Number of audio frames of the next service period. */
uint32_t uac2_pacing_next(uac2_pacing_t *p);

/** @brief Feed a device reported feedback value into the generator.
 *  @param[out] p          Generator state.
 *  @param[in] freq_q16    Samples per service period in Q16.16.
 *  @param[in] nominal     Nominal samples per service period in Q16.16.
 *  @param[in] max_frames  Largest frame count a service period may carry (0 = unlimited).
 *  @return true when the value is plausible and was accepted. */
bool uac2_pacing_set_feedback(uac2_pacing_t *p, uint32_t freq_q16, uint32_t nominal,
                              uint32_t max_frames);

/** @brief Convert a sampling frequency into samples per service period in Q16.16. */
uint32_t uac2_rate_to_q16(uint32_t rate, uint32_t period_den);

/** @brief Convert samples per service period in Q16.16 back into Hz. */
uint32_t uac2_q16_to_rate(uint32_t freq_q16, uint32_t period_den);

/** @brief Normalise a raw explicit feedback word.
 *
 *  Full speed devices report 10.14 in three bytes, high speed 16.16 in four.
 *  Devices that use the wrong family are shifted until the value matches the
 *  nominal frequency (same approach as the Linux driver).
 *  @param[in] raw          Little endian word read from the feedback endpoint.
 *  @param[in] byte_count   Number of bytes received (3 or 4).
 *  @param[in] nominal_q16  Expected value in Q16.16.
 *  @param[in,out] shift    Auto detected shift; pass INT8_MIN until the first value.
 *  @param[out] out_q16     Normalised value.
 *  @return true when the value is usable. */
bool uac2_feedback_normalize(uint32_t raw, uint8_t byte_count, uint32_t nominal_q16,
                             int8_t *shift, uint32_t *out_q16);

/** @brief Pick the sampling frequency that best matches a request.
 *  @param[in] ranges     Sub-ranges from the RANGE attribute.
 *  @param[in] num_ranges Number of sub-ranges.
 *  @param[in] req        Request (preferred rate and filters).
 *  @param[out] rate      Selected rate.
 *  @return ESP_OK, ESP_ERR_INVALID_ARG or ESP_ERR_NOT_FOUND when no rate fits. */
esp_err_t uac2_pick_rate(const uac2_rate_range_t *ranges, uint16_t num_ranges,
                         const uac2_rate_request_t *req, uint32_t *rate);

/** @brief Service periods per second of an isochronous endpoint.
 *
 *  A full speed isochronous endpoint transfers once per 1 ms frame, so bInterval
 *  is a frame count and is 1 in practice. A high speed endpoint transfers in
 *  microframes: bInterval selects one service period every 2^(n-1) microframes,
 *  so a declared 3 means every 4 microframes.
 *  @param[in] high_speed true for a high speed device.
 *  @param[in] binterval  bInterval of the data endpoint, 1 when it is zero.
 *  @return Service periods per second, never zero. */
uint32_t uac2_periods_per_second(bool high_speed, uint8_t binterval);

/** @brief Number of descriptor slots one isochronous transfer may occupy.
 *
 *  The DWC host controller keeps a periodic transfer descriptor list of 64 slots
 *  and reserves three of them for scheduling margin: at most 61 combinations. */
#define UAC2_ISOC_DESCRIPTOR_LIST  (61)

/** @brief The controller interval of an isochronous endpoint.
 *
 *  The controller spaces the packets of one transfer by this interval and builds
 *  one descriptor per packet and interval: frames at full speed, microframes high speed.
 *  @param[in] high_speed true for a high speed device.
 *  @param[in] binterval  bInterval of the data endpoint, 1 when it is zero.
 *  @return The interval in frames or microframes, never zero. */
uint32_t uac2_isoc_interval(bool high_speed, uint8_t binterval);

/** @brief Largest number of service periods one isochronous transfer may carry.
 *  @param[in] high_speed true for a high speed device.
 *  @param[in] binterval  bInterval of the data endpoint, 1 when it is zero.
 *  @return The packet count, or 0 when the endpoint cannot be scheduled at all. */
uint32_t uac2_isoc_packets_limit(bool high_speed, uint8_t binterval);

/** @brief Whether an isochronous endpoint can be driven by this controller.
 *
 *  A full speed isochronous endpoint has to declare bInterval 1 (USB 2.0
 *  table 9-13): the controller would space its packets by 2^(bInterval - 1)
 *  frames, which no longer matches the rate the driver paces. A high speed
 *  endpoint whose interval does not fit the descriptor list cannot be scheduled.
 *  @param[in] high_speed true for a high speed device.
 *  @param[in] binterval  bInterval of the data endpoint, 1 when it is zero.
 *  @return true when the endpoint can be used. */
bool uac2_isoc_interval_supported(bool high_speed, uint8_t binterval);

/** @brief Check that an isochronous endpoint can carry a stream.
 *
 *  The worst case service period carries ceil(samples per period) frames, and a
 *  high bandwidth endpoint may send up to (packet_mult + 1) packets per period.
 *  If the requested rate does not fit, the transfer would overrun the bus on every
 *  period, which shows up as skipped service periods rather than as an error.
 *  @param[in] rate                Sampling frequency in Hz.
 *  @param[in] channels            Audio channels on the wire.
 *  @param[in] subslot_size        Bytes per audio subslot.
 *  @param[in] max_packet_size     wMaxPacketSize without the multiplier bits.
 *  @param[in] packet_mult         Additional transactions per period (0..2).
 *  @param[in] periods_per_second  Service periods per second.
 *  @return true when every service period fits. */
bool uac2_payload_fits(uint32_t rate, uint8_t channels, uint8_t subslot_size,
                       uint16_t max_packet_size, uint8_t packet_mult,
                       uint32_t periods_per_second);

/** @brief Bytes an application frame occupies on the wire.
 *  @return channels * subslot_size, or 0 when either is zero. */
uint32_t uac2_frame_bytes(uint8_t channels, uint8_t subslot_size);

#ifdef __cplusplus
}
#endif
