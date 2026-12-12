/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Composition of the class-specific control requests.
 *
 * A UAC request is five fields that all have to be right at the same time:
 * bmRequestType, bRequest, wValue, wIndex and a length that matches the parameter
 * block layout. A wrong field produces a request a device ignores or NAKs, which is
 * nearly impossible to diagnose from the far side of an analyser, so the
 * composition is a pure function of the identifiers the caller already knows and
 * is unit tested on the host. The transport in uac2_ctrl.c only moves the bytes.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "usb/uac2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief A USB control request, ready to be placed in a setup packet.
 *
 * For UAC 2.0 the direction lives in bit 7 of bmRequestType only, and bRequest is
 * the bare attribute code of Table A-14 (CUR 0x01, RANGE 0x02) for a GET exactly
 * as for a SET. The UAC 1.0 builders are the exception: 1.0 encodes the direction
 * in bRequest too, so their GETs carry 0x80 | code.
 */
typedef struct {
    uint8_t  bmRequestType;   /*!< Direction, type and recipient */
    uint8_t  bRequest;        /*!< Request code including the direction bit */
    uint16_t wValue;          /*!< Selector in the high byte, and wValueLow */
    uint16_t wIndex;          /*!< Entity or endpoint, plus the interface */
    uint16_t wLength;         /*!< Parameter block size */
} uac2_setup_t;

/** @brief SET_INTERFACE on a streaming interface. */
void uac2_req_set_interface(uint8_t iface, uint8_t alt, uac2_setup_t *req);

/** @brief GET CUR of CS_SAM_FREQ_CONTROL: 4-byte sample rate. */
void uac2_req_clock_rate_get(uint8_t ac_iface, uint8_t clock_id, uac2_setup_t *req);

/** @brief SET CUR of CS_SAM_FREQ_CONTROL: 4-byte sample rate. */
void uac2_req_clock_rate_set(uint8_t ac_iface, uint8_t clock_id, uac2_setup_t *req);

/**
 * @brief GET RANGE of CS_SAM_FREQ_CONTROL.
 * @param[in] length Parameter block size: 2 for the count, then 2 + 12 * n.
 */
void uac2_req_clock_rate_range(uint8_t ac_iface, uint8_t clock_id, uint16_t length,
                               uac2_setup_t *req);

/** @brief GET CUR of CS_CLOCK_VALID_CONTROL: one byte. */
void uac2_req_clock_valid_get(uint8_t ac_iface, uint8_t clock_id, uac2_setup_t *req);

/**
 * @brief GET or SET CUR of a Feature Unit control on one channel.
 * @param[in] set    true for SET CUR, false for GET CUR.
 * @param[in] length Parameter size: 1 for mute, 2 for volume.
 */
void uac2_req_feature_cur(uint8_t ac_iface, uint8_t unit_id, uint8_t control, uint8_t channel,
                          bool set, uint16_t length, uac2_setup_t *req);

/** @brief GET RANGE of a Feature Unit control on one channel. */
void uac2_req_feature_range(uint8_t ac_iface, uint8_t unit_id, uint8_t control, uint8_t channel,
                            uint16_t length, uac2_setup_t *req);

/**
 * @brief GET CUR of AS_VAL_ALT_SETTINGS_CONTROL.
 *
 * The parameter block is one size byte followed by that many bitmap bytes
 * (audio20.pdf Table 5-14), so the host asks for one byte first, then for 1+n.
 */
void uac2_req_valid_alt_settings(uint8_t as_iface, uint16_t length, uac2_setup_t *req);

/** @brief GET CUR of EP_PITCH_CONTROL: one byte. */
void uac2_req_ep_pitch_get(uint8_t ep_addr, uac2_setup_t *req);

/**
 * @brief GET or SET of a UAC 1.0 endpoint sampling frequency request.
 *
 * @param[in] with_interface true to build wIndex as (iface << 8) | ep_addr, as the
 *                           specification requires; false to send the bare endpoint
 *                           address, which some firmware expects.
 */
void uac2_req_v1_ep_rate(uint8_t as_iface, uint8_t ep_addr, bool set, bool with_interface,
                         uac2_setup_t *req);

/**
 * @brief GET MIN, MAX or RES of a UAC 1.0 endpoint sampling frequency.
 *
 * @param[in] selector       UAC2_REQ_MIN, UAC2_REQ_MAX or UAC2_REQ_RES.
 * @param[in] with_interface See uac2_req_v1_ep_rate().
 */
void uac2_req_v1_ep_rate_attribute(uint8_t as_iface, uint8_t ep_addr, uint8_t selector,
                                   bool with_interface, uac2_setup_t *req);

/** @brief Store a 24-bit little endian value, as tSamFreq[] requires. */
void uac2_req_put_u24(uint8_t *dst, uint32_t value);

/** @brief Store a 32-bit little endian value, as a UAC 2.0 rate requires. */
void uac2_req_put_u32(uint8_t *dst, uint32_t value);

/** @brief Read a 24-bit little endian value. */
uint32_t uac2_req_get_u24(const uint8_t *src);

/** @brief Read a 32-bit little endian value without an alignment assumption. */
uint32_t uac2_req_get_u32(const uint8_t *src);

#ifdef __cplusplus
}
#endif
