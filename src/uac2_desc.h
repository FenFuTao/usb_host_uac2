/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * UAC 2.0 descriptor model and parser, free of ESP-IDF dependencies. The
 * structures below document the layout but are never cast onto the raw bytes,
 * because reading a uint32_t from an unaligned address traps on RISC-V.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "usb/usb_types_ch9.h"
#include "usb/uac2_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The Kconfig symbols exist only in an ESP-IDF build; the fallbacks keep the
 * module compilable on a development host. */
#ifndef CONFIG_UAC2_MAX_STREAMS
#define CONFIG_UAC2_MAX_STREAMS        (4)
#endif
#ifndef CONFIG_UAC2_MAX_ALTS
#define CONFIG_UAC2_MAX_ALTS           (6)
#endif
#ifndef CONFIG_UAC2_MAX_ENTITIES
#define CONFIG_UAC2_MAX_ENTITIES       (24)
#endif
#ifndef CONFIG_UAC2_MAX_RATE_RANGES
#define CONFIG_UAC2_MAX_RATE_RANGES    (8)
#endif

/** Maximum number of AudioStreaming interfaces reported per device. */
#define UAC2_DESC_MAX_STREAMS          (CONFIG_UAC2_MAX_STREAMS)
/** Maximum number of alternate settings reported per AudioStreaming interface. */
#define UAC2_DESC_MAX_ALTS             (CONFIG_UAC2_MAX_ALTS)
/** Maximum number of AudioControl entities per device. */
#define UAC2_DESC_MAX_ENTITIES         (CONFIG_UAC2_MAX_ENTITIES)

/** @brief One AudioControl entity, reduced to what the driver needs. */
typedef struct {
    uint8_t  id;              /*!< Entity ID (bClockID / bUnitID / bTerminalID) */
    uint8_t  subtype;         /*!< UAC2_AC_* descriptor subtype */
    uint8_t  source_id;       /*!< Upstream entity: bSourceID / baSourceID[0] */
    uint8_t  clock_id;        /*!< bCSourceID of a terminal, 0 for other entities */
    uint8_t  clock_type;      /*!< Clock Source: bmAttributes of the Clock Source */
    uint8_t  bm_controls;     /*!< Clock entities: 8-bit control bitmap */
    uint16_t terminal_type;   /*!< Terminals: wTerminalType */
    uint8_t  num_channels;    /*!< Terminals: bNrChannels */
    uint8_t  nr_in_pins;      /*!< Selector / Mixer / Clock Selector: bNrInPins */
    uint16_t bm_controls16;   /*!< Terminals: 16-bit control bitmap */
    uint32_t bm_controls32;   /*!< Feature Unit: bmaControls(0), master channel */
    uint32_t feature_or;      /*!< Feature Unit: OR of all bmaControls() entries */
    uint8_t  num_feature_ch;  /*!< Feature Unit: number of bmaControls() entries */
    uint8_t  string_index;    /*!< iTerminal / iClockSource / iFeature, 0 if none */
} uac2_entity_t;

/** @brief Maximum number of Feature Units whose per channel controls are kept. */
#define UAC2_DESC_MAX_FEATURE_UNITS  (4)
/** @brief Maximum number of channels (the master channel included) per Feature Unit. */
#define UAC2_DESC_FU_MAX_CHANNELS     (4)

/** @brief The control bitmap of every channel of one Feature Unit. */
typedef struct {
    uint8_t  unit_id;      /*!< bUnitID of the Feature Unit */
    uint8_t  num_channels; /*!< Number of valid entries in ch[] */
    uint32_t ch[UAC2_DESC_FU_MAX_CHANNELS]; /*!< Control bitmap, index 0 is the master */
} uac2_fu_t;

/** @brief Parsed AudioControl interface. */
typedef struct {
    uint8_t       iface;          /*!< AudioControl bInterfaceNumber */
    uint16_t      bcd_adc;        /*!< Audio Device Class release */
    uint8_t       category;       /*!< Audio function category */
    uint8_t       bm_controls;    /*!< Header bmControls */
    uint8_t       num_entities;   /*!< Valid entries in entities[] */
    uac2_entity_t entities[UAC2_DESC_MAX_ENTITIES];
    uint8_t       num_fus;        /*!< Valid entries in fus[] */
    uac2_fu_t     fus[UAC2_DESC_MAX_FEATURE_UNITS];
} uac2_ac_iface_t;

/** @brief Parsed AudioStreaming alternate setting. */
typedef struct {
    bool     has_as_general;     /*!< An AS_GENERAL descriptor was present */
    bool     has_format_desc;    /*!< A FORMAT_TYPE descriptor was present */
    bool     has_cs_ep;          /*!< A class-specific endpoint descriptor was present */
    uint8_t  ep_addr;            /*!< Data endpoint address */
    uint8_t  ep_attributes;      /*!< bmAttributes of the data endpoint */
    uint16_t ep_wmax;            /*!< Raw wMaxPacketSize including the multiplier bits */
    uint8_t  alt;                /*!< bAlternateSetting */
    uint8_t  format_type;        /*!< bFormatType */
    uint8_t  channels;           /*!< Physical channels on the wire */
    uint8_t  subslot_size;       /*!< Bytes per audio subslot */
    uint8_t  bit_resolution;     /*!< Significant bits per sample */
    uint8_t  sync_type;          /*!< Synchronisation type of the data endpoint */
    uint8_t  terminal_link;      /*!< bTerminalLink of the AS interface descriptor */
    uint8_t  clock_id;           /*!< Resolved Clock Source entity ID, 0 if unresolved */
    uint16_t max_packet_size;    /*!< wMaxPacketSize without the transaction multiplier */
    uint8_t  packet_mult;        /*!< High bandwidth transactions per microframe (0..2) */
    uint8_t  interval;           /*!< bInterval of the data endpoint */
    uint32_t formats;            /*!< bmFormats bitmap */
    uint32_t rate_min;           /*!< Lowest sampling frequency in tSamFreq[], Hz */
    uint32_t rate_max;           /*!< Highest sampling frequency in tSamFreq[], Hz */
    uint16_t num_rates;          /*!< Number of discrete rates, 0 when continuous */
    bool     rates_continuous;   /*!< bSamFreqType == 0, i.e. a min/max pair */
    uint16_t lock_delay;         /*!< wLockDelay of the class-specific endpoint descriptor */
    uint8_t  lock_delay_units;   /*!< bLockDelayUnits */
    bool     max_packets_only;   /*!< Endpoint only accepts wMaxPacketSize sized packets */
    bool     implicit_feedback;  /*!< Data endpoint doubles as an implicit feedback source */
    bool     has_feedback_ep;    /*!< An explicit isochronous feedback endpoint is present */
    uint8_t  feedback_ep;        /*!< Feedback endpoint address, 0 if none */
    bool     freq_ctrl_supported;/*!< UAC 1.0: the endpoint accepts a sampling frequency */
} uac2_desc_alt_t;

/** @brief Parsed AudioStreaming interface. */
typedef struct {
    uint8_t         iface;           /*!< bInterfaceNumber */
    uint8_t         dir;             /*!< 0 = playback (OUT), 1 = capture (IN) */
    uint8_t         terminal_id;     /*!< bTerminalID of the linked terminal */
    uint16_t        terminal_type;   /*!< wTerminalType of the linked terminal */
    bool            has_feature_unit;/*!< A Feature Unit was found on the audio path */
    uint8_t         feature_unit_id; /*!< bUnitID of the first Feature Unit on the path */
    bool            mute_supported;  /*!< Master channel mute is host programmable */
    bool            volume_supported;/*!< Master channel volume is host programmable */
    uint8_t         num_alts;        /*!< Valid entries in alts[] */
    uac2_desc_alt_t alts[UAC2_DESC_MAX_ALTS];
} uac2_desc_stream_t;

/** @brief Result of parsing one configuration descriptor. */
typedef struct {
    uac2_ac_iface_t    ac;
    uint8_t            num_streams;
    uac2_desc_stream_t streams[UAC2_DESC_MAX_STREAMS];
    uint8_t           *ac_desc;      /*!< Owned copy of the class-specific AC chain */
    uint16_t           ac_desc_len;
} uac2_device_model_t;

/** @brief Why a configuration descriptor was rejected. */
typedef enum {
    UAC2_DESC_OK = 0,
    UAC2_DESC_NOT_UAC2,        /*!< Neither a UAC 1.0 nor a UAC 2.0 audio function */
    UAC2_DESC_NO_AC_INTERFACE, /*!< No AudioControl interface */
    UAC2_DESC_NO_STREAM,       /*!< No usable AudioStreaming interface */
    UAC2_DESC_MALFORMED,       /*!< The descriptors are malformed */
} uac2_desc_status_t;

/**
 * @brief Parse a full configuration descriptor into a device model.
 * @param[in] cfg     Start of the configuration descriptor.
 * @param[in] len     Number of bytes available in the descriptor blob.
 * @param[out] model  Parsed model. On success the model owns ac_desc.
 * @param[out] status Why the descriptor was rejected, may be NULL.
 * @return ESP_OK, ESP_ERR_INVALID_ARG, ESP_ERR_NOT_SUPPORTED, ESP_ERR_NO_MEM
 */
esp_err_t uac2_desc_parse(const uint8_t *cfg, uint16_t len,
                          uac2_device_model_t *model, uac2_desc_status_t *status);

/** @brief Release the memory owned by a model. */
void uac2_desc_free(uac2_device_model_t *model);

/** @brief Find an AudioControl entity by ID. */
const uac2_entity_t *uac2_desc_find_entity(const uac2_ac_iface_t *ac, uint8_t id);

/** @brief Resolve the Clock Source entity behind a clock entity ID, walking
 *  selectors and multipliers down to the first Clock Source (audio20.pdf 3.16.3).
 *  @return The Clock Source entity ID, or 0 when the topology is broken. */
uint8_t uac2_desc_resolve_clock(const uac2_ac_iface_t *ac, uint8_t clock_entity_id);

/** @brief Find the per channel control bitmaps of a Feature Unit.
 *  @param[in] ac      Parsed AudioControl interface.
 *  @param[in] unit_id bUnitID of the Feature Unit.
 *  @return The Feature Unit channel map, or NULL when the unit is unknown. */
const uac2_fu_t *uac2_desc_find_fu(const uac2_ac_iface_t *ac, uint8_t unit_id);

/** @brief Find the Feature Unit on the audio path of a stream terminal.
 *  The search follows the terminal subtype: downstream from an Input Terminal
 *  (playback), upstream through bSourceID from an Output Terminal (capture).
 *  @param[in] ac          Parsed AudioControl interface.
 *  @param[in] terminal_id Terminal the AudioStreaming interface links to. */
const uac2_entity_t *uac2_desc_find_feature_unit(const uac2_ac_iface_t *ac,
                                                 uint8_t terminal_id);

/** @brief Convert a UTF-16LE USB string descriptor into UTF-8.
 *  @return The number of bytes written, excluding the terminating NUL. */
size_t uac2_str_desc_to_utf8(const usb_str_desc_t *desc, char *out, size_t out_len);

#ifdef __cplusplus
}
#endif
