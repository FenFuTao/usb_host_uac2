/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Human readable report of a parsed audio device: a pure function of the model
 * the parser produced, so the text is testable and the driver stays free of it.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "usb/uac2_host.h"
#include "uac2_desc.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Buffer size that holds the report of a typical device. Only a
 *  convenience for a static buffer: use the return value of uac2_report_format()
 *  to size one exactly. */
#define UAC2_REPORT_MAX_LEN   (2048)

/** @brief One alternate setting, as the report sees it. */
typedef struct {
    const uac2_alt_info_t *info;    /*!< Alternate setting description */
    uint8_t                ep_addr; /*!< Data endpoint address */
} uac2_report_alt_t;

/** @brief One AudioStreaming interface, as the report sees it. */
typedef struct {
    uac2_stream_info_t       info;     /*!< Interface description */
    uint8_t                  num_alts; /*!< Valid entries in alts[] */
    const uac2_report_alt_t *alts;     /*!< num_alts entries, may be NULL when num_alts is 0 */
} uac2_report_stream_t;

/** @brief Everything the report prints. */
typedef struct {
    const uac2_device_info_t   *info;        /*!< Identity, may be NULL */
    const uac2_ac_iface_t      *ac;          /*!< AudioControl entities, may be NULL */
    uint8_t                     num_streams; /*!< Valid entries in streams[] */
    const uac2_report_stream_t *streams;     /*!< num_streams entries, may be NULL when 0 */
} uac2_report_device_t;

/** @brief Format a device report into a caller supplied buffer.
 *
 *  snprintf semantics: the return value is the length the complete report needs,
 *  whether or not it fitted. The output is always NUL terminated and truncated
 *  rather than overflowing; measure first (dev, NULL, 0), allocate return + 1.
 *
 *  @param[in] dev     Device view. NULL produces a one line placeholder.
 *  @param[out] out    Destination buffer, may be NULL when only measuring.
 *  @param[in] out_len Size of the destination buffer in bytes.
 *  @return Number of bytes the complete report needs, excluding the NUL. */
size_t uac2_report_format(const uac2_report_device_t *dev, char *out, size_t out_len);

/** @brief Name of an AudioControl descriptor subtype (audio20.pdf Table A-9). */
const char *uac2_ac_subtype_to_str(uint8_t subtype);

/** @brief Name of the clock type in a Clock Source bmAttributes field. */
const char *uac2_clock_type_to_str(uint8_t attributes);

/** @brief Decode a Type I bmFormats bitmap (frmts20.pdf Table A-2).
 *  Known bits become names, anything left over is printed as a raw mask so
 *  that a vendor defined bit stays visible instead of being dropped.
 *  @param[in] formats  bmFormats bitmap.
 *  @param[out] out     Destination buffer.
 *  @param[in] out_len  Size of the destination buffer in bytes.
 *  @return Number of bytes written, excluding the NUL. */
size_t uac2_format_bits_to_str(uint32_t formats, char *out, size_t out_len);

#ifdef __cplusplus
}
#endif
