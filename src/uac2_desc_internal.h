/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Primitives shared by the UAC 2.0 and UAC 1.0 descriptor parsers: both
 * releases describe the same audio function with different descriptor layouts
 * and are normalized into the same uac2_device_model_t, so that everything
 * downstream is written once. Private to the component, free of ESP-IDF.
 */

#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "uac2_desc.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Iterator over the descriptors of a configuration descriptor. */
typedef struct {
    const uint8_t *base;     /*!< Start of the configuration descriptor */
    uint16_t total;          /*!< wTotalLength */
    uint16_t offset;         /*!< Current offset */
} uac2_desc_iter_t;

static inline bool uac2_desc_iter_valid(const uac2_desc_iter_t *it) {
    return it->base != NULL && (uint32_t)it->offset + 2U <= it->total;
}

/* Current descriptor, or NULL when the blob is exhausted or malformed; only
 * the two header bytes are read here, every other field at an explicit offset. */
static inline const uint8_t *uac2_desc_iter_peek(const uac2_desc_iter_t *it) {
    if (!uac2_desc_iter_valid(it)) {
        return NULL;
    }

    const uint8_t *d = it->base + it->offset;
    const uint8_t len = d[0];

    if (len < 2U || (uint32_t)it->offset + len > it->total) {
        return NULL;
    }
    return d;
}

static inline void uac2_desc_iter_advance(uac2_desc_iter_t *it, const uint8_t *d) {
    it->offset = (uint16_t)(it->offset + d[0]);
}

/** @brief Check that a descriptor is at least `need` bytes long. */
static inline bool uac2_desc_has_size(const uint8_t *d, uint16_t need) {
    return d != NULL && d[0] >= need;
}

/** @brief Read a 24 bit little endian value, as tSamFreq[] entries are stored. */
static inline uint32_t uac2_desc_le24(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

/** @brief Allocate the next entity slot, or NULL when the model is full. */
uac2_entity_t *uac2_desc_entity_alloc(uac2_ac_iface_t *ac);

/** @brief Capture the sampling frequency list of a format descriptor.
 *  Shared by both releases: the tSamFreq[] encoding is identical, only the
 *  offset of bSamFreqType inside the descriptor differs. */
void uac2_desc_parse_sam_freq(const uint8_t *d, uint8_t off_num_rates,
                              uint8_t off_sam_freq, uac2_desc_alt_t *alt);

/** @brief Parse a UAC 1.0 configuration descriptor into the shared model.
 *  The 1.0 specific concepts are normalized into the 2.0 model, as listed in
 *  uac2_desc_v1.c.
 *  @param[out] model  Parsed model.
 *  @param[out] status Why the descriptor was rejected, may be NULL.
 *  @return ESP_OK, ESP_ERR_NOT_SUPPORTED, ESP_ERR_NO_MEM */
esp_err_t uac2_desc_parse_v1(const uint8_t *cfg, uint16_t len, uint8_t ac_iface,
                             uac2_device_model_t *model, uac2_desc_status_t *status);
#ifdef __cplusplus
}
#endif
