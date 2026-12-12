/*
 * SPDX-FileCopyrightText: 2026 UAC2 host component for ESP32-S31
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * USB Audio Class 2.0 protocol constants, descriptor sizes and parameter blocks.
 *
 * References:
 *   - USB Device Class Definition for Audio Devices, Release 2.0 (audio20.pdf)
 *   - USB Device Class Definition for Audio Data Formats, Release 2.0 (frmts20.pdf)
 *   - USB Device Class Definition for Terminal Types, Release 2.0 (termt20.pdf)
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ----------------------------- Interface class codes ----------------------------- */

#define UAC2_CLASS_AUDIO                 0x01    /*!< Table A-4: Audio Interface Class Code */
#define UAC2_SUBCLASS_AUDIOCONTROL       0x01    /*!< Table A-5 */
#define UAC2_SUBCLASS_AUDIOSTREAMING     0x02    /*!< Table A-5 */
#define UAC2_SUBCLASS_MIDISTREAMING      0x03    /*!< Table A-5 */
#define UAC2_PROTOCOL_V10                0x00    /*!< bInterfaceProtocol of a UAC 1.0 function */
#define UAC2_PROTOCOL_V20                0x20    /*!< Table A-6: IP_VERSION_02_00 */
#define UAC2_BCD_ADC_V10                 0x0100  /*!< bcdADC of a UAC 1.0 AudioControl header */
#define UAC2_BCD_ADC_V20                 0x0200  /*!< bcdADC of a UAC 2.0 AudioControl header */

/* ------------------------- Class-specific descriptor types ----------------------- */

#define UAC2_CS_DEVICE                   0x21    /*!< Table A-8 */
#define UAC2_CS_CONFIGURATION            0x22
#define UAC2_CS_STRING                   0x23
#define UAC2_CS_INTERFACE                0x24
#define UAC2_CS_ENDPOINT                 0x25

/* ------------------ Class-specific AC interface descriptor subtypes --------------- */

#define UAC2_AC_HEADER                   0x01    /*!< Table A-9 */
#define UAC2_AC_INPUT_TERMINAL           0x02
#define UAC2_AC_OUTPUT_TERMINAL          0x03
#define UAC2_AC_MIXER_UNIT               0x04
#define UAC2_AC_SELECTOR_UNIT            0x05
#define UAC2_AC_FEATURE_UNIT             0x06
#define UAC2_AC_EFFECT_UNIT              0x07
#define UAC2_AC_PROCESSING_UNIT          0x08
#define UAC2_AC_EXTENSION_UNIT           0x09
#define UAC2_AC_CLOCK_SOURCE             0x0A
#define UAC2_AC_CLOCK_SELECTOR           0x0B
#define UAC2_AC_CLOCK_MULTIPLIER         0x0C
#define UAC2_AC_SAMPLE_RATE_CONVERTER    0x0D

/* ------------------ Class-specific AS interface descriptor subtypes --------------- */

#define UAC2_AS_GENERAL                  0x01    /*!< Table A-10 */
#define UAC2_AS_FORMAT_TYPE              0x02
#define UAC2_AS_ENCODER                  0x03
#define UAC2_AS_DECODER                  0x04

/* ------------------------- Class-specific endpoint subtypes ---------------------- */

#define UAC2_EP_GENERAL                  0x01    /*!< Table A-13 */

/* ----------------------------- Class-specific requests ---------------------------- */

#define UAC2_REQ_CUR                     0x01    /*!< Table A-14 */
#define UAC2_REQ_RANGE                   0x02
#define UAC2_REQ_MEM                     0x03
#define UAC2_REQ_MIN                     0x02    /*!< UAC 1.0 Table A-9, same code as RANGE */
#define UAC2_REQ_MAX                     0x03
#define UAC2_REQ_RES                     0x04

/* ------------------------------- Control selectors -------------------------------- */

/* Clock Source, Table A-17 */
#define UAC2_CS_SAM_FREQ_CONTROL         0x01
#define UAC2_CS_CLOCK_VALID_CONTROL      0x02

/* Clock Selector, Table A-18 */
#define UAC2_CX_CLOCK_SELECTOR_CONTROL   0x01

/* Clock Multiplier, Table A-19 */
#define UAC2_CM_NUMERATOR_CONTROL        0x01
#define UAC2_CM_DENOMINATOR_CONTROL      0x02

/* Terminal, Table A-20 */
#define UAC2_TE_COPY_PROTECT_CONTROL     0x01
#define UAC2_TE_CONNECTOR_CONTROL        0x02
#define UAC2_TE_OVERLOAD_CONTROL         0x03
#define UAC2_TE_CLUSTER_CONTROL          0x04
#define UAC2_TE_UNDERFLOW_CONTROL        0x05
#define UAC2_TE_OVERFLOW_CONTROL         0x06
#define UAC2_TE_LATENCY_CONTROL          0x07

/* Mixer, Table A-21 */
#define UAC2_MU_MIXER_CONTROL            0x01
#define UAC2_MU_CLUSTER_CONTROL          0x02
#define UAC2_MU_UNDERFLOW_CONTROL        0x03
#define UAC2_MU_OVERFLOW_CONTROL         0x04
#define UAC2_MU_LATENCY_CONTROL          0x05

/* Selector, Table A-22 */
#define UAC2_SU_SELECTOR_CONTROL         0x01
#define UAC2_SU_LATENCY_CONTROL          0x02

/* Feature Unit, Table A-23. The value of a selector equals
 * (bit position in bmaControls >> 1) + 1, i.e. UAC2_FU_CONTROL(cs) == (1 << (cs - 1)). */
#define UAC2_FU_CONTROL_UNDEFINED        0x00
#define UAC2_FU_MUTE_CONTROL             0x01
#define UAC2_FU_VOLUME_CONTROL           0x02
#define UAC2_FU_BASS_CONTROL             0x03
#define UAC2_FU_MID_CONTROL              0x04
#define UAC2_FU_TREBLE_CONTROL           0x05
#define UAC2_FU_GRAPHIC_EQUALIZER        0x06
#define UAC2_FU_AUTOMATIC_GAIN           0x07
#define UAC2_FU_DELAY_CONTROL            0x08
#define UAC2_FU_BASS_BOOST               0x09
#define UAC2_FU_LOUDNESS_CONTROL         0x0A
#define UAC2_FU_INPUT_GAIN               0x0B
#define UAC2_FU_INPUT_GAIN_PAD           0x0C
#define UAC2_FU_PHASE_INVERTER           0x0D
#define UAC2_FU_UNDERFLOW_CONTROL        0x0E
#define UAC2_FU_OVERFLOW_CONTROL         0x0F
#define UAC2_FU_LATENCY_CONTROL          0x10

/* AudioStreaming interface, Table A-32 */
#define UAC2_AS_ACT_ALT_SETTING_CONTROL  0x01
#define UAC2_AS_VAL_ALT_SETTINGS_CONTROL 0x02
#define UAC2_AS_AUDIO_DATA_FORMAT        0x03

/* Endpoint, Table A-38 */
#define UAC2_EP_PITCH_CONTROL            0x01
#define UAC2_EP_DATA_OVERRUN_CONTROL     0x02
#define UAC2_EP_DATA_UNDERRUN_CONTROL    0x03

/* ------------------------------- Format type codes -------------------------------- */

#define UAC2_FORMAT_TYPE_UNDEFINED       0x00    /*!< Table A-1 of frmts20.pdf */
#define UAC2_FORMAT_TYPE_I               0x01
#define UAC2_FORMAT_TYPE_II              0x02
#define UAC2_FORMAT_TYPE_III             0x03
#define UAC2_FORMAT_TYPE_IV              0x04
#define UAC2_EXT_FORMAT_TYPE_I           0x81
#define UAC2_EXT_FORMAT_TYPE_II          0x82
#define UAC2_EXT_FORMAT_TYPE_III         0x83

/* bmFormats bit allocation for Type I, Table A-2 of frmts20.pdf */
#define UAC2_TYPE_I_PCM                  (1UL << 0)
#define UAC2_TYPE_I_PCM8                 (1UL << 1)
#define UAC2_TYPE_I_IEEE_FLOAT           (1UL << 2)
#define UAC2_TYPE_I_ALAW                 (1UL << 3)
#define UAC2_TYPE_I_MULAW                (1UL << 4)
#define UAC2_TYPE_I_RAW_DATA             (1UL << 31)

/* The linear formats this driver can put on the wire (Table A-2 of frmts20.pdf). */
#define UAC2_FORMAT_MASK_LINEAR          (UAC2_TYPE_I_PCM | UAC2_TYPE_I_PCM8 | \
                                          UAC2_TYPE_I_IEEE_FLOAT | UAC2_TYPE_I_ALAW | \
                                          UAC2_TYPE_I_MULAW)

/* ------------------------------- Terminal types ----------------------------------- */

#define UAC2_TERMINAL_USB_UNDEFINED      0x0100  /*!< Table 2-1 of termt20.pdf */
#define UAC2_TERMINAL_USB_STREAMING      0x0101
#define UAC2_TERMINAL_USB_VENDOR_SPEC    0x01FF

#define UAC2_INPUT_TERMINAL_UNDEFINED    0x0200  /*!< Table 2-2 */
#define UAC2_INPUT_TERMINAL_MICROPHONE   0x0201
#define UAC2_INPUT_TERMINAL_MIC_ARRAY    0x0205

#define UAC2_OUTPUT_TERMINAL_UNDEFINED   0x0300  /*!< Table 2-3 */
#define UAC2_OUTPUT_TERMINAL_SPEAKER     0x0301
#define UAC2_OUTPUT_TERMINAL_HEADPHONES  0x0302

/* ---------------------------- Clock source attributes ----------------------------- */

#define UAC2_CLOCK_TYPE_EXT              0x00    /*!< bmAttributes D1..0 */
#define UAC2_CLOCK_TYPE_FIXED            0x01
#define UAC2_CLOCK_TYPE_VARIABLE         0x02
#define UAC2_CLOCK_TYPE_PROGRAMMABLE     0x03
#define UAC2_CLOCK_TYPE_MASK             0x03
#define UAC2_CLOCK_SYNC_TO_SOF           (1 << 2)

/* Class-specific endpoint descriptor bmAttributes */
#define UAC2_EP_CS_ATTR_MAX_PACKETS_ONLY (1 << 7) /*!< Always send wMaxPacketSize packets */

/* Helper: bit position of a control inside a bmaControls() / bmControls bitmap */
#define UAC2_CONTROL_BIT(cs)             (1UL << ((cs) - 1))

/* Two-bit control capability field: 0b00 absent, 0b01 read-only, 0b11 read/write */
#define UAC2_CTRL_CAPS(bm, cs)           (((bm) >> (((cs) - 1) * 2)) & 0x3)
#define UAC2_CTRL_READABLE(bm, cs)       (UAC2_CTRL_CAPS(bm, cs) != 0)
#define UAC2_CTRL_WRITABLE(bm, cs)       (UAC2_CTRL_CAPS(bm, cs) == 0x3)

/** @brief One sub-range of a sampling frequency RANGE attribute (Layout 3 parameter block). */
typedef struct {
    uint32_t min;    /*!< dMIN, Hz */
    uint32_t max;    /*!< dMAX, Hz */
    uint32_t res;    /*!< dRES, Hz (0 means "not reported") */
} uac2_rate_range_t;

/** @brief Request for a sampling frequency negotiation. */
typedef struct {
    uint32_t preferred_rate;  /*!< Wanted rate in Hz, 0 selects the lowest supported rate */
    uint32_t min_rate;        /*!< Lowest acceptable frequency in Hz. 0 disables the filter */
    uint32_t max_rate;        /*!< Highest acceptable frequency in Hz. 0 disables the filter */
    bool     exact_only;      /*!< Fail instead of falling back to the closest supported rate */
} uac2_rate_request_t;

/* ------------------------- Little endian field accessors ----------------------- */

/*
 * Descriptor fields are byte aligned and must be read as little endian
 * regardless of the host byte order or of any structure packing.
 */

/** @brief Read a 16-bit little endian field at `offset` from the start of a descriptor. */
static inline uint16_t uac2_le16(const uint8_t *d, size_t offset) {
    return (uint16_t)((uint16_t)d[offset] | ((uint16_t)d[offset + 1] << 8));
}

/** @brief Read a 32-bit little endian field at `offset` from the start of a descriptor. */
static inline uint32_t uac2_le32(const uint8_t *d, size_t offset) {
    return (uint32_t)d[offset] |
           ((uint32_t)d[offset + 1] << 8) |
           ((uint32_t)d[offset + 2] << 16) |
           ((uint32_t)d[offset + 3] << 24);
}

/* ----------------------------- Descriptor sizes --------------------------------- */

/* The parser reads every descriptor field at an explicit offset, so the layouts
 * themselves are not declared here: only the minimum lengths are needed, and a
 * descriptor shorter than its bound is rejected instead of being read past its
 * own bLength. audio20.pdf: AC header Table 4-5, Clock Source Table 4-6, Clock
 * Selector Table 4-7, Clock Multiplier Table 4-8, Input Terminal Table 4-9, Output
 * Terminal Table 4-10, Mixer Unit Table 4-11, Selector Unit Table 4-12, Feature
 * Unit Table 4-13, AS General Table 4-27, class-specific endpoint Table 4-34;
 * frmts20.pdf: Type I format Table 2-2. */
#define UAC2_AC_HEADER_DESC_MIN_SIZE     (9U)
#define UAC2_CLOCK_SOURCE_DESC_SIZE      (8U)
#define UAC2_CLOCK_SELECTOR_DESC_MIN_SIZE (6U)
#define UAC2_CLOCK_MULTIPLIER_DESC_SIZE  (7U)
#define UAC2_INPUT_TERMINAL_DESC_SIZE    (17U)
#define UAC2_OUTPUT_TERMINAL_DESC_SIZE   (12U)
#define UAC2_FEATURE_UNIT_DESC_MIN_SIZE  (6U)
#define UAC2_AS_GENERAL_DESC_SIZE        (16U)
#define UAC2_FORMAT_TYPE_I_DESC_SIZE     (6U)
#define UAC2_CS_EP_DESC_SIZE             (8U)

/* ------------------------------ UAC 1.0 layout --------------------------------- */

/*
 * UAC 1.0 describes the same function with different descriptor sizes: no
 * clock entities, no audio data formats bitmap, a Feature Unit that carries
 * bControlSize, and a bigger Type I format descriptor because the channel count
 * lives there instead of in the AS General descriptor.
 */

#define UAC1_AC_HEADER_DESC_MIN_SIZE     (8U)
#define UAC1_INPUT_TERMINAL_DESC_SIZE    (12U)
#define UAC1_OUTPUT_TERMINAL_DESC_SIZE   (9U)
#define UAC1_FEATURE_UNIT_DESC_MIN_SIZE  (7U)
#define UAC1_AS_GENERAL_DESC_SIZE        (7U)
#define UAC1_FORMAT_TYPE_I_DESC_SIZE     (8U)
#define UAC1_CS_EP_DESC_SIZE             (7U)

/** bmAttributes bit 0 of a UAC 1.0 class-specific endpoint descriptor */
#define UAC1_EP_SAMPLING_FREQ_CONTROL    (1U << 0)
/** bmAttributes bit 1 of a UAC 1.0 class-specific endpoint descriptor */
#define UAC1_EP_PITCH_CONTROL            (1U << 1)

/* wFormatTag of a UAC 1.0 AS General descriptor, mapped onto bmFormats */
#define UAC1_FORMAT_TAG_PCM              (0x0001)
#define UAC1_FORMAT_TAG_PCM8             (0x0002)
#define UAC1_FORMAT_TAG_IEEE_FLOAT       (0x0003)
#define UAC1_FORMAT_TAG_ALAW             (0x0004)
#define UAC1_FORMAT_TAG_MULAW            (0x0005)

/** Size of a tSamFreq[] entry, and of the UAC 1.0 sampling frequency request. */
#define UAC2_SAM_FREQ_BYTES              (3U)

/* ------------------------------ Parameter blocks ---------------------------------- */

/** @brief Layout 3 RANGE parameter block header: 2 + 12 * n bytes (Table 5-7). */
typedef struct __attribute__((packed)) {
    uint16_t wNumSubRanges;
    struct __attribute__((packed)) {
        uint32_t dMIN;
        uint32_t dMAX;
        uint32_t dRES;
    } subrange[];
} uac2_range_u32_t;

/** @brief Layout 2 RANGE parameter block header: 2 + 6 * n bytes (Table 5-5). */
typedef struct __attribute__((packed)) {
    uint16_t wNumSubRanges;
    struct __attribute__((packed)) {
        uint16_t wMIN;
        uint16_t wMAX;
        uint16_t wRES;
    } subrange[];
} uac2_range_u16_t;

/** @brief Layout 1 RANGE parameter block header: 2 + 3 * n bytes (Table 5-3). */
typedef struct __attribute__((packed)) {
    uint16_t wNumSubRanges;
    struct __attribute__((packed)) {
        uint8_t bMIN;
        uint8_t bMAX;
        uint8_t bRES;
    } subrange[];
} uac2_range_u8_t;

/** @brief Valid Alternate Settings Control CUR parameter block: 1 + n bytes (Table 5-14). */
typedef struct __attribute__((packed)) {
    uint8_t bControlSize;
    uint8_t bmValidAltSettings[];
} uac2_valid_alt_settings_t;

/* ------------------------- Descriptor length lower bounds ------------------------- */

/**
 * @brief Minimum length of each AC descriptor subtype the parser accepts.
 *
 * Descriptors shorter than the bound are rejected: a truncated descriptor would
 * otherwise be read past its own bLength.
 */
static inline uint16_t uac2_ac_desc_min_size(uint8_t subtype) {
    switch (subtype) {
    case UAC2_AC_HEADER:                 return UAC2_AC_HEADER_DESC_MIN_SIZE;
    case UAC2_AC_CLOCK_SOURCE:           return UAC2_CLOCK_SOURCE_DESC_SIZE;
    case UAC2_AC_CLOCK_SELECTOR:         return UAC2_CLOCK_SELECTOR_DESC_MIN_SIZE;
    case UAC2_AC_CLOCK_MULTIPLIER:       return UAC2_CLOCK_MULTIPLIER_DESC_SIZE;
    case UAC2_AC_INPUT_TERMINAL:         return UAC2_INPUT_TERMINAL_DESC_SIZE;
    case UAC2_AC_OUTPUT_TERMINAL:        return UAC2_OUTPUT_TERMINAL_DESC_SIZE;
    case UAC2_AC_FEATURE_UNIT:           return UAC2_FEATURE_UNIT_DESC_MIN_SIZE;
    default:                             return 0;
    }
}

/*
 * The structures above document the parameter block layouts; nothing casts onto
 * them. Every multi-byte field of a descriptor or of a parameter block is read
 * through the little endian accessors of this header, because both are byte
 * aligned and reading a uint32_t from an unaligned address traps on RISC-V. The
 * sizes the parser relies on are the *_DESC_SIZE macros; the packed sizes of the
 * blocks above are pinned by the native test suite.
 */

#ifdef __cplusplus
}
#endif
