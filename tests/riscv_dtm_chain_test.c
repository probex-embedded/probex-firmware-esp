/* SPDX-License-Identifier: BSD-3-Clause */
#include <assert.h>
#include <string.h>

#include "riscv_dtm_internal.h"
#include "board_hal.h"

static debug_transport_status_t transport = {
    .type = DEBUG_TRANSPORT_JTAG_GPIO, .generation = 1U, .clock_hz = 1000000U, .configured = true,
};

/* Physical TAP order starts at TDO. ID zero means this TAP resets to BYPASS. */
typedef struct {
    unsigned dtm;
    uint8_t ir[18]; /* Zero-terminated, with room for one over-limit TAP. */
    uint32_t id[17];
} chain_t;

static chain_t chain;
static bool compatibility_shifts;
static bool at_reset;
static bool two_dtms;
static bool false_dtmcs;
static bool extra_capture;
static uint16_t capture_5_8;
static enum {
    NO_FAULT, BAD_CAPTURE, NO_IR_ECHO, BAD_BYPASS, BAD_IDCODE, TDO_LOW, TDO_HIGH, BAD_DMI_WIDTH, BAD_VERSION,
    GLITCH_ABITS, GLITCH_SECOND_DMI, GLITCH_THIRD_ID, PRIVATE_DMI_CAPTURE
} fault;
enum { BYPASS = 0xffU };
static uint8_t instruction[17];
static unsigned hard_resets;
static unsigned chain_probes;
static unsigned selected_instructions;
static bool checking_dmi;
static uint8_t dtmcs_idle_cycles;
static uint8_t abits = 7U;
static const uint32_t gd32vf103_idcode = 0x1000563dU;
static const uint32_t gd32vw553_idcode = 0x10307a6dU;
static const uint32_t dmi_data = 0x89abcdefU;
static uint32_t dmi_address = 0x11U;
static probex_board_info_t board;

const probex_board_info_t *probex_board_info(void)
{
    return &board;
}

debug_transport_status_t debug_transport_get_status(void)
{
    return transport;
}

void debug_transport_set_compatibility_shifts(bool enabled)
{
    compatibility_shifts = enabled;
}

static size_t tap_count(void)
{
    size_t count = 0U;
    while (chain.ir[count] != 0U)
        ++count;
    return count;
}

bool debug_transport_tap_reset(void)
{
    for (size_t i = 0U; i < tap_count(); ++i)
        instruction[i] = chain.id[i] ? RISCV_JTAG_IR_IDCODE : BYPASS;
    at_reset = true;
    return true;
}

/* Model one byte per physical bit. Output the captured bits followed by delayed
 * TDI, then leave the final register contents ready for Update-IR/DR. */
static unsigned bit(const uint8_t *data, size_t i)
{
    return (data[i / 8U] >> (i % 8U)) & 1U;
}

static void shift(uint8_t *reg, size_t width, const uint8_t *tdi, uint8_t *tdo, size_t bits)
{
    if (tdo) {
        memset(tdo, 0, (bits + 7U) / 8U);
        for (size_t i = 0U; i < bits; ++i) {
            unsigned value = i < width ? reg[i] : bit(tdi, i - width);
            tdo[i / 8U] |= value << (i % 8U);
        }
    }
    for (size_t i = 0U; i < width; ++i)
        reg[i] = bits + i < width ? reg[bits + i] : bit(tdi, bits + i - width);
}

static void capture_word(uint8_t *reg, uint32_t value)
{
    for (size_t i = 0U; i < 32U; ++i)
        reg[i] = (value >> i) & 1U;
}

static uint32_t updated_word(const uint8_t *reg, unsigned width)
{
    uint32_t value = 0U;
    for (unsigned i = 0U; i < width; ++i)
        value |= (uint32_t)reg[i] << i;
    return value;
}

bool debug_transport_tap_scan_ir(const uint8_t *tdi, uint8_t *tdo, size_t bits)
{
    /* Only the two low Capture-IR bits must be 01. */
    uint8_t reg[129];
    size_t width = 0U;
    for (size_t i = 0U; i < tap_count(); ++i) {
        assert(width + chain.ir[i] <= sizeof(reg));
        memset(reg + width, i % 2U, chain.ir[i]);
        reg[width] = 1U;
        reg[width + 1U] = 0U;
        width += chain.ir[i];
    }
    if (fault == BAD_CAPTURE)
        reg[0] = 0U;
    if (capture_5_8) {
        assert(width == 13U);
        for (unsigned j = 0; j < width; ++j)
            reg[j] = (capture_5_8 >> j) & 1U;
    }
    if (extra_capture) {
        assert(chain.ir[0] >= 4U);
        reg[2] = 1U;
        reg[3] = 0U;
    }
    shift(reg, width, tdi, tdo, bits);
    if (bits > width) {
        ++chain_probes;
        if (tdo && fault == NO_IR_ECHO) {
            for (size_t i = width; i < bits; ++i)
                tdo[i / 8U] |= 1U << (i % 8U);
        }
    } else {
        ++selected_instructions;
    }

    at_reset = false;
    size_t offset = 0U;
    for (size_t i = 0U; i < tap_count(); ++i) {
        bool bypass = true;
        unsigned opcode = 0U;
        for (unsigned j = 0U; j < chain.ir[i]; ++j) {
            /* Any high one makes this a different instruction from a DTM opcode. */
            unsigned value = reg[offset++];
            bypass &= value != 0U;
            opcode |= value << (j < 5U ? j : 5U);
        }
        instruction[i] = bypass ? BYPASS : opcode;
    }
    return true;
}

static void check_selected_dtm(size_t bits, size_t width, size_t offset)
{
    assert(bits == width && offset == chain.dtm);
    for (size_t i = 0U; i < tap_count(); ++i)
        assert(i == chain.dtm || instruction[i] == BYPASS);
}

bool debug_transport_tap_scan_dr_idle(const uint8_t *tdi, uint8_t *tdo, size_t bits, uint32_t idle)
{
    uint8_t reg[17U * 32U + 34U] = {0};
    size_t width = 0U;
    size_t offsets[17];
    bool all_bypass = true;
    for (size_t i = 0U; i < tap_count(); ++i) {
        const bool dtm = i == chain.dtm || two_dtms;
        const unsigned address_bits = capture_5_8 && i == 1U ? 32U : abits;
        offsets[i] = width;
        all_bypass &= instruction[i] == BYPASS;
        if (instruction[i] == RISCV_JTAG_IR_IDCODE && chain.id[i]) {
            uint32_t id = chain.id[i];
            if (i == chain.dtm && !at_reset && fault == BAD_IDCODE)
                id ^= 2U;
            capture_word(reg + width, id);
            width += 32U;
        } else if ((dtm || false_dtmcs || fault == PRIVATE_DMI_CAPTURE) && instruction[i] == RISCV_JTAG_IR_DTMCS) {
            uint32_t version = fault == BAD_VERSION ? 0xdU : 1U;
            capture_word(reg + width, version | (address_bits << 4U) | ((uint32_t)dtmcs_idle_cycles << 12U));
            width += 32U;
        } else if (dtm && instruction[i] == RISCV_JTAG_IR_DMI) {
            capture_word(reg + width + 2U, 0xf2345678U);
            width += 34U + address_bits + (fault == BAD_DMI_WIDTH);
        } else if (fault == PRIVATE_DMI_CAPTURE && instruction[i] == RISCV_JTAG_IR_DMI) {
            /* Fixed captured data, independent of TDI. The apparent echo
             * follows a 41-bit DMI and one BYPASS bit. */
            assert(i == 0U && tap_count() == 2U && abits == 7U);
            capture_word(reg + width + 42U, 0x5aU);
            width += 128U;
        } else {
            ++width; /* BYPASS or an unimplemented instruction. */
        }
    }
    if (fault == BAD_BYPASS && all_bypass)
        reg[0] = 1U;
    if (transport.type == DEBUG_TRANSPORT_CJTAG_GPIO && at_reset)
        assert(bits == 32U);
    shift(reg, width, tdi, tdo, bits);
    if (fault == GLITCH_THIRD_ID && at_reset && bits == 128U && tdo) {
        tdo[8] ^= 2U;
        fault = NO_FAULT;
    }
    if (tdo && (fault == TDO_LOW || fault == TDO_HIGH))
        memset(tdo, fault == TDO_HIGH ? 0xff : 0, (bits + 7U) / 8U);

    /* Discovery can try candidate instructions and overscan a read-only DR.
     * Check actual writes against the bits latched by the selected DTM. */
    if (two_dtms) {
        unsigned other = 1U - chain.dtm;
        if (instruction[other] == RISCV_JTAG_IR_DTMCS)
            assert(updated_word(reg + offsets[other], 32U) == 0U);
        if (instruction[other] == RISCV_JTAG_IR_DMI) {
            assert(updated_word(reg + offsets[other], 2U) == 0U);
            if (fault == GLITCH_SECOND_DMI && other == 1U && tdo && bits > width) {
                /* Flip one returned marker bit on TAP 1, then recover. */
                tdo[width / 8U] ^= 1U << (width % 8U);
                fault = NO_FAULT;
            }
        }
    }
    const size_t offset = offsets[chain.dtm];
    if (instruction[chain.dtm] == RISCV_JTAG_IR_DTMCS) {
        uint32_t reset = RISCV_DTMCS_DMIHARDRESET | RISCV_DTMCS_DMIRESET;
        uint32_t write = updated_word(reg + offset, 32U);
        if (fault == GLITCH_ABITS && tdo && !write && bits == width) {
            /* A normal DTMCS read, after the DMI width probe. Change
             * 0x71 to 0xf1 (7 to 15 address bits) only on the wire. */
            const size_t pos = offset + 7U;
            tdo[pos / 8U] ^= 1U << (pos % 8U);
            fault = NO_FAULT;
        }
        if (write & reset) {
            check_selected_dtm(bits, width, offset);
            assert(idle == 0U);
            if (write == reset)
                ++hard_resets;
            else
                assert(write == RISCV_DTMCS_DMIRESET && fault == GLITCH_ABITS);
        }
    } else if (instruction[chain.dtm] == RISCV_JTAG_IR_DMI) {
        if (checking_dmi) {
            check_selected_dtm(bits, width, offset);
            assert(idle == 3U && updated_word(reg + offset, 2U) == 2U);
            assert(updated_word(reg + offset + 2U, 32U) == dmi_data);
            assert(updated_word(reg + offset + 34U, g_dtm.info.abits) == dmi_address);
            checking_dmi = false;
        } else {
            assert(updated_word(reg + offset, 2U) == 0U);
        }
    }
    return true;
}

bool debug_transport_tap_scan_dr(const uint8_t *tdi, uint8_t *tdo, size_t bits)
{
    return debug_transport_tap_scan_dr_idle(tdi, tdo, bits, 0U);
}

bool debug_transport_tap_scan_dr_41_idle_data(const uint8_t tdi[6], uint8_t tdo[5], uint32_t idle)
{
    assert(tap_count() == 1U && !compatibility_shifts);
    uint8_t full[6];
    assert(debug_transport_tap_scan_dr_idle(tdi, full, 41U, idle));
    memcpy(tdo, full, 5U);
    return true;
}

static void check_dmi(void)
{
    uint8_t response;
    uint32_t data;
    checking_dmi = true;
    assert(dtm_scan_dmi(2U, dmi_address, dmi_data, &response, &data, 3U) == PROBER_STATUS_OK);
    assert(!checking_dmi && response == 0U && data == 0xf2345678U);
}

static void check_discovery(chain_t target, bool vf103)
{
    chain = target;
    ++transport.generation;
    hard_resets = 0U;
    riscv_jtag_chain_t list;
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
    assert(at_reset && !g_dtm.info.discovered && list.tap_count == tap_count());
    assert(list.dtm_mask == (1U << chain.dtm));
    for (unsigned i = 0U; i < list.tap_count; ++i) {
        assert(list.taps.id[i] == chain.id[i] && list.taps.ir[i] == chain.ir[i]);
    }
    chain_probes = 0U;
    assert(dtm_discover_dtm() == PROBER_STATUS_OK);
    assert(chain_probes && !hard_resets);
    assert(g_dtm.info.idcode == chain.id[chain.dtm] && g_dtm.info.abits == abits);
    assert(g_dtm.tap_count == tap_count() && riscv_dtm_gd32vf103_chain() == vf103);
    assert(riscv_dtm_single_tap() == (tap_count() == 1U));
    unsigned width = 0U;
    for (size_t i = 0U; i < tap_count(); ++i) {
        if (i == chain.dtm)
            assert(g_dtm.active_tap == i && g_dtm.ir_offset == width && g_dtm.dtm_ir_bits == chain.ir[i]);
        width += chain.ir[i];
    }
    assert(g_dtm.ir_bits == width && list.ir_bits == width);
    if (tap_count() > 1U)
        assert(compatibility_shifts && !dtm_fixed_dmi_scanner_eligible());
    check_dmi();
}

static void check_chain(chain_t target, bool vf103)
{
    uint32_t idcode;
    check_discovery(target, vf103);
    assert(riscv_dtm_verify_target_presence(&idcode) == PROBER_STATUS_OK && idcode == chain.id[chain.dtm]);
    check_dmi();
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_OK && hard_resets == 1U);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK);
    check_dmi();
}

static void check_changed_chain(void)
{
    assert(riscv_dtm_verify_target_presence(NULL) == PROBER_STATUS_IO_FAULT);
    assert(!g_dtm.info.discovered && dtm_discover_dtm() == PROBER_STATUS_OK);
    check_dmi();
}

static void check_rejected_chain(void)
{
    ++transport.generation;
    assert(dtm_discover_dtm() == PROBER_STATUS_IO_FAULT && !g_dtm.info.discovered);
    assert(at_reset);
}

static void check_inconsistent_dtm_probes(void)
{
    /* A plausible but unverified abits must never replace the measured width,
     * either during initial discovery or when recovering the DMI pipeline. */
    chain = (chain_t){0, {5}, {gd32vw553_idcode}};
    ++transport.generation;
    fault = GLITCH_ABITS;
    assert(dtm_discover_dtm() == PROBER_STATUS_IO_FAULT);
    assert(fault == NO_FAULT && !g_dtm.info.discovered);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.info.abits == 7U);
    fault = GLITCH_ABITS;
    assert(dtm_reset_dmi_pipeline(NULL) == PROBER_STATUS_IO_FAULT);
    assert(fault == NO_FAULT && !g_dtm.info.discovered);

    /* Moving from 41 to 42 bits with the same ID and IR can turn a read
     * into a write if presence verification keeps the old scan length. */
    assert(dtm_discover_dtm() == PROBER_STATUS_OK);
    abits = 8U;
    check_changed_chain();
    assert(g_dtm.info.abits == 8U);
    abits = 7U;

    /* A single bad echo on one of two identical DTMs must not select the other. */
    chain = (chain_t){0, {5, 5}, {0x07110cfdU, 0x07110cfdU}};
    two_dtms = true;
    fault = GLITCH_SECOND_DMI;
    check_rejected_chain();
    assert(fault == NO_FAULT);
    assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT && !g_dtm.info.discovered);
    /* Two DTMs separated by a 4-bit companion. The third reset ID
     * starts beyond the first 64 bits and must also be confirmed. */
    chain = (chain_t){0, {5, 4, 5}, {0x07110cfdU, 0x12345679U, 0x07110cfdU}};
    ++transport.generation;
    hard_resets = 0U;
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_RESOURCE_CONFLICT);
    fault = GLITCH_THIRD_ID;
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_IO_FAULT);
    assert(!hard_resets && fault == NO_FAULT && !g_dtm.info.discovered);
    fault = GLITCH_THIRD_ID;
    check_rejected_chain();
    two_dtms = false;

    /* The long private DR reproduces just one marker. Neither enumeration
     * nor attachment may treat a coincidental capture as a working DTM. */
    chain = (chain_t){1, {5, 4}, {0x11111111U, 0x123457U}};
    fault = PRIVATE_DMI_CAPTURE;
    riscv_jtag_chain_t list;
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_IO_FAULT);
    assert(at_reset && !g_dtm.info.discovered);
    check_rejected_chain();
    fault = NO_FAULT;
}

/* Exhaust all nine implementation-defined capture bits on two DTMs with
 * identical IDs but different IR and DMI lengths. */
static void check_capture_patterns(void)
{
    chain = (chain_t){0, {5, 8}, {0x07110cfdU, 0x07110cfdU}};
    two_dtms = true;
    for (unsigned extra = 0; extra < 512U; ++extra) {
        ++transport.generation;
        capture_5_8 = 0x21U | ((extra & 7U) << 2U) | ((extra >> 3U) << 7U);
        unsigned layouts = 0U;
        for (unsigned split = 2U; split <= 11U; ++split)
            layouts += ((capture_5_8 >> split) & 3U) == 1U;
        riscv_jtag_chain_t list;
        assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
        assert(list.capture == capture_5_8 && list.dtm_mask == (layouts == 1U ? 3U : 0U));
        assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT);
        assert(riscv_dtm_query_jtag_chain(&list, chain.ir, 2U) == PROBER_STATUS_OK);
        assert(list.dtm_mask == 3U);
        for (unsigned tap = 0; tap < 2U; ++tap) {
            chain.dtm = tap;
            assert(riscv_dtm_set_jtag_chain(tap, chain.ir, 2U) == PROBER_STATUS_OK);
            assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.active_tap == tap);
            assert(g_dtm.info.abits == (tap ? 32U : 7U));
            dmi_address = tap ? UINT32_MAX : 0x11U;
            check_dmi();
        }
    }
    dmi_address = 0x11U;
    capture_5_8 = 0U;
    two_dtms = false;
}

static void check_manual_selection(void)
{
    riscv_jtag_chain_t list;
    chain = (chain_t){1, {6, 8}, {0x32145679U, 0xabcdef01U}};
    ++transport.generation;
    two_dtms = true;
    assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT && !g_dtm.info.discovered);
    assert(riscv_dtm_set_jtag_chain(1U, chain.ir, 2U) == PROBER_STATUS_OK);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.info.idcode == chain.id[1]);
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
    assert(list.dtm_mask == 3U && at_reset && !g_dtm.info.discovered);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.active_tap == 1U);
    check_dmi();
    assert(riscv_dtm_verify_target_presence(NULL) == PROBER_STATUS_OK);
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_OK);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.active_tap == 1U);
    check_dmi();
    assert(riscv_dtm_set_jtag_chain(0xffU, NULL, 0U) == PROBER_STATUS_OK);
    assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT);

    two_dtms = false;
    const uint8_t wrong[] = {7, 7}; /* Correct total, wrong IR boundary. */
    probex_status_t status = riscv_dtm_set_jtag_chain(1U, wrong, 2U);
    if (status == PROBER_STATUS_OK)
        status = dtm_discover_dtm();
    assert(status != PROBER_STATUS_OK && !g_dtm.info.discovered);
    assert(riscv_dtm_set_jtag_chain(2U, chain.ir, 2U) == PROBER_STATUS_INVALID_ARGUMENT);

    /* A capture pattern inside one TAP is not necessarily a TAP boundary. */
    extra_capture = true;
    ++transport.generation;
    assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT);
    unsigned before = selected_instructions;
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
    assert(selected_instructions == before && list.tap_count == 2U && list.ir_bits == 14U);
    assert(list.capture == 0x3f45U && list.dtm_mask == 0U);
    assert(list.taps.id[0] == chain.id[0] && list.taps.id[1] == chain.id[1]);
    assert(list.taps.ir[0] == 0U && list.taps.ir[1] == 0U);
    assert(riscv_dtm_query_jtag_chain(&list, wrong, 2U) == PROBER_STATUS_IO_FAULT);
    assert(riscv_dtm_query_jtag_chain(&list, chain.ir, 1U) == PROBER_STATUS_IO_FAULT);
    assert(riscv_dtm_query_jtag_chain(&list, chain.ir, 17U) == PROBER_STATUS_INVALID_ARGUMENT);
    assert(selected_instructions == before);
    assert(riscv_dtm_query_jtag_chain(&list, chain.ir, 2U) == PROBER_STATUS_OK);
    assert(list.dtm_mask == 2U && list.taps.ir[0] == 6U && list.taps.ir[1] == 8U);
    assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT); /* Query did not select. */
    assert(riscv_dtm_set_jtag_chain(1U, chain.ir, 2U) == PROBER_STATUS_OK);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.active_tap == 1U);
    check_dmi();
    ++transport.generation;
    assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT);
    check_chain((chain_t){0, {8}, {0x12345679U}}, false);
    extra_capture = false;
}

/* Public IDCODE samples and sources are listed in docs/riscv-jtag-idcodes.zh-CN.md.
 * Only the ID and IR width come from the samples. Move each one around a
 * synthetic chain and exercise enumeration, presence checks, reset and DMI. */
static void check_vendor_chains(void)
{
    static const struct {
        uint32_t id;
        uint8_t ir;
    } samples[] = {
        {0x1000563dU, 5U}, /* GD32VF103 / HPM5300 */
        {0x10307a6dU, 5U}, /* GD32VW553 */
        {0x1e200a6dU, 5U}, /* Nuclei HummingBird E203 */
        {0x10300a6dU, 5U}, /* Nuclei N300 */
        {0x10900a6dU, 5U}, /* Nuclei N900 */
        {0x0000cc25U, 5U}, /* ESP32-C2 */
        {0x00005c25U, 5U}, /* ESP32-C3 */
        {0x00017c25U, 5U}, /* ESP32-C5 */
        {0x0000dc25U, 5U}, /* ESP32-C6 */
        {0x00014c25U, 5U}, /* ESP32-C61 */
        {0x00010c25U, 5U}, /* ESP32-H2 */
        {0x00019c25U, 5U}, /* ESP32-H21 */
        {0x0001cc25U, 5U}, /* ESP32-H4 */
        {0x00012c25U, 5U}, /* ESP32-P4 */
        {0x00003c25U, 5U}, /* ESP32-S31 LP */
        {0x00020c25U, 5U}, /* ESP32-S31 HP */
        {0x0f8531cfU, 8U}, /* Microchip MPFS025 / PIC64GX1000 */
        {0x0f8181cfU, 8U}, /* Microchip MPFS095 */
        {0x0f8191cfU, 8U}, /* Microchip MPFS160 */
        {0x0f81a1cfU, 8U}, /* Microchip MPFS250 */
        {0x0f81b1cfU, 8U}, /* Microchip MPFS460 */
        {0x0f8991cfU, 8U}, /* Microchip RTPFS160 */
        {0x0f89b1cfU, 8U}, /* Microchip RTPFS460 */
        {0x1c0011cfU, 5U}, /* Microchip MiV2 */
        {0x1e50105fU, 5U}, /* Microchip MiV3 */
        {0x10000e21U, 5U}, /* SpacemiT X60 */
        {0x10308a6dU, 5U}, /* SpacemiT RCPU */
        {0x10e31913U, 5U}, /* SiFive HiFive1 / Microchip MiV1 */
        {0x20000913U, 5U}, /* SiFive HiFive1 Rev B */
        {0x20000001U, 5U}, /* SiFive E31 / E51 Arty */
        {0x10000b6fU, 5U}, /* Bouffalo Lab BL616 */
        {0x20000c05U, 5U}, /* Bouffalo Lab BL602 */
        {0x20000e05U, 5U}, /* Bouffalo Lab BL702 / BL702L */
        {0x04e4796bU, 5U}, /* Kendryte K210 */
        {0x07110cfdU, 5U}, /* StarFive JH7110 */
        {0x00000001U, 5U}, /* NEORV32 */
        {0x1000008bU, 5U}, /* Cadence SweRV */
        {0x249511c3U, 5U}, /* PULPissimo / Ibex */
    };
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i) {
        const uint8_t ir = samples[i].ir;
        /* Sweep all IDCODE revision nibbles, including the published one. */
        for (uint32_t rev = 0U; rev < 16U; ++rev) {
            const uint32_t id = (samples[i].id & 0x0fffffffU) | (rev << 28U);
            check_chain((chain_t){0, {ir}, {id}}, false);
            check_chain((chain_t){0, {ir, 4}, {id, 0x32145679U}}, false);
            check_chain((chain_t){1, {5, ir, 3}, {0x32145679U, id, 0}}, false);
            check_chain((chain_t){2, {2, 6, ir}, {0, 0x32145679U, id}}, false);
        }
    }

    /* Additional PolarFire access-mode IDs. Model them as non-DTMs on
     * either side of a real DTM to check that the ID alone never wins. */
    static const uint32_t other_ids[] = {
        0x0f8581cfU, 0x0f8781cfU, 0x0f8771cfU, /* MPFS025 */
        0x0f8381cfU, 0x0f83c1cfU, /* MPFS095 */
        0x0f8391cfU, 0x0f83d1cfU, /* MPFS160 */
        0x0f83a1cfU, 0x0f83e1cfU, /* MPFS250 */
        0x0f83b1cfU, 0x0f83f1cfU, /* MPFS460 */
        0x0f8b91cfU, 0x0f8bd1cfU, /* RTPFS160 */
        0x0f8bb1cfU, 0x0f8bf1cfU, /* RTPFS460 */
    };
    for (size_t i = 0; i < sizeof(other_ids) / sizeof(other_ids[0]); ++i) {
        check_chain((chain_t){0, {8, 8}, {0x0f81a1cfU, other_ids[i]}}, false);
        check_chain((chain_t){1, {8, 8}, {other_ids[i], 0x0f81a1cfU}}, false);
    }

    /* PULPissimo has a second non-DTM TAP closer to TDO. Also test that
     * a companion returning plausible DTMCS but no DMI is rejected. */
    check_chain((chain_t){1, {5, 5}, {0x10102001U, 0x249511c3U}}, false);
    false_dtmcs = true;
    check_chain((chain_t){1, {5, 8}, {0x32145679U, 0x0f81a1cfU}}, false);
    false_dtmcs = false;

    /* Two valid DTMs require an index even when the IDCODEs are distinct. */
    static const uint32_t pairs[][2] = {
        {0x10300a6dU, 0x10900a6dU}, /* Nuclei N300 / N900 */
        {0x00017c25U, 0x00017c25U}, /* ESP32-C5 */
        {0x00012c25U, 0x00012c25U}, /* ESP32-P4 */
        {0x00003c25U, 0x00020c25U}, /* ESP32-S31 */
        {0x07110cfdU, 0x07110cfdU}, /* StarFive JH7110 */
    };
    two_dtms = true;
    for (size_t i = 0; i < sizeof(pairs) / sizeof(pairs[0]); ++i) {
        chain = (chain_t){0, {5, 5}, {pairs[i][0], pairs[i][1]}};
        ++transport.generation;
        assert(dtm_discover_dtm() == PROBER_STATUS_RESOURCE_CONFLICT && at_reset);
        riscv_jtag_chain_t list;
        assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
        assert(list.dtm_mask == 3U && list.taps.id[0] == pairs[i][0] && list.taps.id[1] == pairs[i][1]);
        for (chain.dtm = 0U; chain.dtm < 2U; ++chain.dtm) {
            assert(riscv_dtm_set_jtag_chain(chain.dtm, chain.ir, 2U) == PROBER_STATUS_OK);
            assert(dtm_discover_dtm() == PROBER_STATUS_OK && g_dtm.active_tap == chain.dtm);
            assert(g_dtm.info.idcode == chain.id[chain.dtm]);
            check_dmi();
            assert(riscv_dtm_verify_target_presence(NULL) == PROBER_STATUS_OK);
            assert(riscv_dtm_hard_reset() == PROBER_STATUS_OK);
        }
    }
    two_dtms = false;
}

/* Exercise every supported total IR length and DMI width for each TAP count.
 * Rotate the DTM position, put excess IR bits on the DTM or a companion, and
 * alternate between IDCODE and one-bit BYPASS at reset. */
static void check_chain_widths(void)
{
    for (unsigned count = 1U; count <= 16U; ++count) {
        unsigned minimum = 5U + 2U * (count - 1U);
        for (unsigned total = minimum; total <= 64U; ++total) {
            for (abits = 7U; abits <= 32U; ++abits) {
                dmi_address = UINT32_MAX >> (32U - abits);
                const unsigned positions[] = {0U, count - 1U, (abits - 7U) % count};
                for (unsigned variant = 0; variant < (count == 1U ? 1U : 3U); ++variant) {
                    chain_t target = {.dtm = positions[variant]};
                    for (unsigned i = 0U; i < count; ++i) {
                        target.ir[i] = 2U;
                        if (variant == 0U || (variant == 2U && (i & 1U)))
                            target.id[i] = 0x32145679U + 2U * i;
                    }
                    target.id[target.dtm] = 0x22000301U;
                    target.ir[target.dtm] = 5U;
                    unsigned extra = variant == 0U ? (target.dtm + 1U) % count : target.dtm;
                    target.ir[extra] += total - minimum;
                    check_discovery(target, false);
                }
            }
        }
    }

    /* Maximum IR and DR offsets, 512 reset ID bits and an 81-bit DMI scan. */
    chain_t longest = {.dtm = 15U};
    for (unsigned i = 0U; i < 16U; ++i) {
        longest.ir[i] = 4U;
        longest.id[i] = 0x32145679U + 2U * i;
    }
    longest.ir[0] = 3U;
    longest.ir[15] = 5U;
    abits = 32U;
    dmi_address = UINT32_MAX;
    check_chain(longest, false);
    abits = 7U;
    dmi_address = 0x11U;
}

int main(void)
{
    check_chain((chain_t){0, {5, 5}, {gd32vf103_idcode, 0x790007a3U}}, true);
    check_chain((chain_t){0, {5, 5}, {gd32vw553_idcode, 0x790007a3U}}, false);
    check_chain((chain_t){0, {5, 5}, {gd32vf103_idcode, 0x12345679U}}, false);
    check_chain((chain_t){0, {5, 8}, {0xabcdef01U, 0x24681357U}}, false);
    check_chain((chain_t){0, {5, 4, 18}, {0xabcdef01U}}, false);

    /* Single long IR, DTM at TDI, and a DTM between mixed IDCODE/BYPASS TAPs. */
    check_chain((chain_t){0, {6}, {0x12345679U}}, false);
    check_chain((chain_t){0, {8}, {0x12345679U}}, false);
    check_chain((chain_t){0, {13}, {0x12345679U}}, false);
    check_chain((chain_t){1, {5, 5}, {0x790007a3U, gd32vf103_idcode}}, false);
    check_chain((chain_t){2, {4, 9, 6}, {0, 0x32145679U, gd32vw553_idcode}}, false);
    check_chain((chain_t){2, {8, 3, 11, 6, 4}, {0x32145679U, 0, 0xabcdef01U, 0, 0x24681357U}}, false);

    /* Change one property at a time without changing the transport generation. */
    chain.id[2] ^= 2U;
    check_changed_chain();
    chain.id[0] ^= 2U;
    check_changed_chain();
    chain.ir[0] = 9U;
    check_changed_chain();
    chain.ir[0] = 10U;
    chain.ir[3] = 5U; /* Same total IR, different DTM offset. */
    check_changed_chain();
    chain.ir[2] = 12U;
    chain.ir[3] = 4U; /* Same total IR and offset, different DTM width. */
    check_changed_chain();
    chain.ir[3] = 8U;
    chain.ir[4] = 0U;
    check_changed_chain();

    /* A matching ID list alone cannot detect a moved DTM. */
    check_chain((chain_t){0, {5, 5}, {0x07110cfdU, 0x07110cfdU}}, false);
    chain.dtm = 1U;
    check_changed_chain();
    for (fault = TDO_LOW; fault <= TDO_HIGH; ++fault) {
        uint32_t raw = 0xccccccccU;
        assert(riscv_dtm_verify_target_presence(&raw) == PROBER_STATUS_IO_FAULT);
        assert(!g_dtm.info.discovered && raw == (fault == TDO_LOW ? 0U : UINT32_MAX));
    }
    fault = NO_FAULT;

    check_vendor_chains();
    check_chain_widths();
    check_inconsistent_dtm_probes();
    check_capture_patterns();
    check_manual_selection();
    riscv_jtag_chain_t list;
    chain = (chain_t){0, {2}, {0}};
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
    assert(list.tap_count == 1U && list.ir_bits == 2U && !list.taps.id[0] && !list.dtm_mask);
    chain = (chain_t){0, {4, 3}, {0x12345679U, 0}};
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_OK);
    assert(list.tap_count == 2U && list.ir_bits == 7U && !list.dtm_mask);
    chain = (chain_t){0, {4, 8}, {0, 0x12345679U}}; /* No usable DTM. */
    check_rejected_chain();
    chain = (chain_t){0, {5, 60}, {0x12345679U}};
    check_rejected_chain();
    chain = (chain_t){0, {5, 124}, {0x12345679U}};
    check_rejected_chain();
    chain = (chain_t){0, {5, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2}, {0x12345679U}};
    check_rejected_chain();
    chain = (chain_t){0, {5, 5}, {gd32vw553_idcode, 0x790007a3U}};
    for (fault = BAD_CAPTURE; fault <= BAD_VERSION; ++fault) {
        check_rejected_chain();
        hard_resets = 0U;
        assert(riscv_dtm_hard_reset() == PROBER_STATUS_IO_FAULT);
        assert(hard_resets == 0U);
    }
    chain = (chain_t){0, {8}, {0x0f81a1cfU}};
    fault = BAD_DMI_WIDTH;
    check_rejected_chain();
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_IO_FAULT && !hard_resets);
    fault = BAD_VERSION;
    assert(dtm_discover_dtm() == PROBER_STATUS_VERSION_MISMATCH && at_reset);
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_VERSION_MISMATCH && !hard_resets);
    fault = NO_FAULT;
    /* Recovery may request a hard reset before another discovery. */
    hard_resets = 0U;
    assert(riscv_dtm_hard_reset() == PROBER_STATUS_OK);
    assert(hard_resets == 1U);

    /* The same GD32VW553 DTM is a single TAP on cJTAG. */
    chain = (chain_t){0, {5}, {gd32vw553_idcode}};
    transport.type = DEBUG_TRANSPORT_CJTAG_GPIO;
    ++transport.generation;
    chain_probes = 0U;
    assert(riscv_dtm_query_jtag_chain(&list, NULL, 0U) == PROBER_STATUS_UNAVAILABLE);
    assert(riscv_dtm_set_jtag_chain(0U, chain.ir, 1U) != PROBER_STATUS_OK);
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && dtm_fixed_dmi_scanner_eligible());
    assert(chain_probes == 0U && !riscv_dtm_gd32vf103_chain());
    check_dmi();

    /* A single TAP with zero minimum idle needs no variable-idle support. */
    transport.type = DEBUG_TRANSPORT_JTAG_GPIO;
    chain.id[0] = gd32vf103_idcode;
    dtmcs_idle_cycles = 0U;
    ++transport.generation;
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && dtm_fixed_dmi_scanner_eligible());
    assert(!riscv_dtm_gd32vf103_chain() && chain_probes);
    check_dmi();

    /* A fixed scanner may handle DTMCS.idle if the board advertises it. */
    dtmcs_idle_cycles = 1U;
    ++transport.generation;
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && !dtm_fixed_dmi_scanner_eligible());
    check_dmi();
    board.dmi_41_variable_idle = true;
    assert(dtm_fixed_dmi_scanner_eligible());
    check_dmi();

    /* The onboard HPM5100 reports DTMCS 0x7071. Qualify each wire separately. */
    dtmcs_idle_cycles = 7U;
    ++transport.generation;
    assert(dtm_discover_dtm() == PROBER_STATUS_OK && dtm_fixed_dmi_scanner_eligible());
    transport.type = DEBUG_TRANSPORT_CJTAG_GPIO;
    assert(!dtm_fixed_dmi_scanner_eligible());
    board.cjtag_dmi_41_variable_idle = true;
    assert(dtm_fixed_dmi_scanner_eligible());
    g_dtm.tap_count = 2U;
    assert(!dtm_fixed_dmi_scanner_eligible());
    return 0;
}
