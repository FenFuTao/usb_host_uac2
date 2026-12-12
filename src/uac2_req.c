/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * See uac2_req.h. Every builder in this file is a pure function of its
 * arguments, so the exact wire representation of each request is asserted by
 * the host test suite.
 */

#include "usb/usb_types_ch9.h"
#include "uac2_req.h"

/* bmRequestType fields come from USB 2.0 Table 9-2. The class specific requests of
 * an audio function are all class typed; the recipient decides which entity
 * wIndex addresses. */
#define RT_CLASS(dir, recip) ((uint8_t)((dir) | USB_BM_REQUEST_TYPE_TYPE_CLASS | (recip)))
#define RT_OUT_IFACE  RT_CLASS(USB_BM_REQUEST_TYPE_DIR_OUT, USB_BM_REQUEST_TYPE_RECIP_INTERFACE)
#define RT_IN_IFACE   RT_CLASS(USB_BM_REQUEST_TYPE_DIR_IN, USB_BM_REQUEST_TYPE_RECIP_INTERFACE)
#define RT_OUT_EP     RT_CLASS(USB_BM_REQUEST_TYPE_DIR_OUT, USB_BM_REQUEST_TYPE_RECIP_ENDPOINT)
#define RT_IN_EP      RT_CLASS(USB_BM_REQUEST_TYPE_DIR_IN, USB_BM_REQUEST_TYPE_RECIP_ENDPOINT)

/**
 * @brief Read/write code of a UAC 1.0 request, with the direction bit applied.
 *
 * Mixing the two conventions is the most expensive mistake this module can make.
 * UAC 2.0 (audio20.pdf 5.2.2, Table 5-1 and Table A-14) carries the direction in
 * bit 7 of bmRequestType only, and bRequest is the bare attribute code - CUR is
 * 0x01 and RANGE is 0x02 - for a GET exactly as for a SET; a device that is sent
 * an undefined code answers with a STALL. UAC 1.0 encodes the direction in
 * bRequest as well: SET_CUR is 0x01, GET_CUR 0x81, GET_MIN 0x82, GET_MAX 0x83 and
 * GET_RES 0x84. The UAC 2.0 builders below therefore leave bRequest unchanged and
 * let bmRequestType carry the direction; only the UAC 1.0 builders use this.
 */
static uint8_t req_code_v1(bool is_in, uint8_t base) {
    return is_in ? (uint8_t)(base | 0x80U) : (uint8_t)(base & 0x7FU);
}

void uac2_req_set_interface(uint8_t iface, uint8_t alt, uac2_setup_t *req) {
    req->bmRequestType = (uint8_t)(USB_BM_REQUEST_TYPE_DIR_OUT |
                                   USB_BM_REQUEST_TYPE_TYPE_STANDARD |
                                   USB_BM_REQUEST_TYPE_RECIP_INTERFACE);
    req->bRequest = 0x0B;            /* SET_INTERFACE, USB 2.0 Table 9-4 */
    req->wValue = alt;
    req->wIndex = iface;
    req->wLength = 0;
}

void uac2_req_clock_rate_get(uint8_t ac_iface, uint8_t clock_id, uac2_setup_t *req) {
    req->bmRequestType = RT_IN_IFACE;
    req->bRequest = UAC2_REQ_CUR;
    req->wValue = (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8);
    req->wIndex = (uint16_t)((clock_id << 8) | ac_iface);
    req->wLength = 4;
}

void uac2_req_clock_rate_set(uint8_t ac_iface, uint8_t clock_id, uac2_setup_t *req) {
    req->bmRequestType = RT_OUT_IFACE;
    req->bRequest = UAC2_REQ_CUR;
    req->wValue = (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8);
    req->wIndex = (uint16_t)((clock_id << 8) | ac_iface);
    req->wLength = 4;
}

void uac2_req_clock_rate_range(uint8_t ac_iface, uint8_t clock_id, uint16_t length,
                               uac2_setup_t *req) {
    req->bmRequestType = RT_IN_IFACE;
    req->bRequest = UAC2_REQ_RANGE;
    req->wValue = (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8);
    req->wIndex = (uint16_t)((clock_id << 8) | ac_iface);
    req->wLength = length;
}

void uac2_req_clock_valid_get(uint8_t ac_iface, uint8_t clock_id, uac2_setup_t *req) {
    req->bmRequestType = RT_IN_IFACE;
    req->bRequest = UAC2_REQ_CUR;
    req->wValue = (uint16_t)(UAC2_CS_CLOCK_VALID_CONTROL << 8);
    req->wIndex = (uint16_t)((clock_id << 8) | ac_iface);
    req->wLength = 1;
}

void uac2_req_feature_cur(uint8_t ac_iface, uint8_t unit_id, uint8_t control, uint8_t channel,
                          bool set, uint16_t length, uac2_setup_t *req) {
    /* bmRequestType carries the direction; bRequest is the attribute code. */
    req->bmRequestType = (uint8_t)(set ? RT_OUT_IFACE : RT_IN_IFACE);
    req->bRequest = UAC2_REQ_CUR;
    req->wValue = (uint16_t)((control << 8) | channel);
    req->wIndex = (uint16_t)((unit_id << 8) | ac_iface);
    req->wLength = length;
}

void uac2_req_feature_range(uint8_t ac_iface, uint8_t unit_id, uint8_t control, uint8_t channel,
                            uint16_t length, uac2_setup_t *req) {
    req->bmRequestType = RT_IN_IFACE;
    req->bRequest = UAC2_REQ_RANGE;
    req->wValue = (uint16_t)((control << 8) | channel);
    req->wIndex = (uint16_t)((unit_id << 8) | ac_iface);
    req->wLength = length;
}

void uac2_req_valid_alt_settings(uint8_t as_iface, uint16_t length, uac2_setup_t *req) {
    req->bmRequestType = RT_IN_IFACE;
    req->bRequest = UAC2_REQ_CUR;
    req->wValue = (uint16_t)(UAC2_AS_VAL_ALT_SETTINGS_CONTROL << 8);
    req->wIndex = as_iface;          /* the interface itself, no entity */
    req->wLength = length;           /* 1 for the size byte, 1+n for the bitmap */
}

void uac2_req_ep_pitch_get(uint8_t ep_addr, uac2_setup_t *req) {
    req->bmRequestType = RT_IN_EP;
    req->bRequest = UAC2_REQ_CUR;
    req->wValue = (uint16_t)(UAC2_EP_PITCH_CONTROL << 8);
    /* The endpoint is the recipient, so its address goes into the low byte of
     * wIndex and the high byte stays zero (audio20.pdf 5.2.3). Linux sends a zero
     * index for UAC 2.0, which deviates from the layout; the specification form is
     * used here and a device that rejects it is reported as unsupported, because
     * pitch is optional. */
    req->wIndex = (uint16_t)(ep_addr & 0xFFU);
    req->wLength = 1;
}

void uac2_req_v1_ep_rate(uint8_t as_iface, uint8_t ep_addr, bool set, bool with_interface,
                         uac2_setup_t *req) {
    req->bmRequestType = (uint8_t)(set ? RT_OUT_EP : RT_IN_EP);
    req->bRequest = req_code_v1(!set, UAC2_REQ_CUR);
    req->wValue = (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8);
    req->wIndex = with_interface ? (uint16_t)((as_iface << 8) | (ep_addr & 0xFFU))
                                 : (uint16_t)(ep_addr & 0xFFU);
    req->wLength = UAC2_SAM_FREQ_BYTES;
}

void uac2_req_v1_ep_rate_attribute(uint8_t as_iface, uint8_t ep_addr, uint8_t selector,
                                   bool with_interface, uac2_setup_t *req) {
    req->bmRequestType = RT_IN_EP;
    req->bRequest = req_code_v1(true, selector);
    req->wValue = (uint16_t)(UAC2_CS_SAM_FREQ_CONTROL << 8);
    req->wIndex = with_interface ? (uint16_t)((as_iface << 8) | (ep_addr & 0xFFU))
                                 : (uint16_t)(ep_addr & 0xFFU);
    req->wLength = UAC2_SAM_FREQ_BYTES;
}

void uac2_req_put_u24(uint8_t *dst, uint32_t value) {
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16) & 0xFFU);
}

void uac2_req_put_u32(uint8_t *dst, uint32_t value) {
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24) & 0xFFU);
}

uint32_t uac2_req_get_u24(const uint8_t *src) {
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16);
}

uint32_t uac2_req_get_u32(const uint8_t *src) {
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}
