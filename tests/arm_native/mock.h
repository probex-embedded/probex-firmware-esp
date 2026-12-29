// SPDX-License-Identifier: BSD-3-Clause
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct { unsigned nonce, limit; bool arm_memory_queued; } probex_session_t;
typedef struct tunnel_frame { uint16_t body_length; uint8_t body[100]; uint8_t opcode, tunnel_id, flags; } tunnel_frame_t;
typedef struct tunnel_reply { uint8_t opcode, status; uint16_t body_length; uint8_t body[100]; } tunnel_reply_t;
typedef struct { unsigned generation, clock_hz; bool configured; } debug_transport_status_t;

#define PROBER_NONCACHEABLE_BSS(n)
#define ARM_OP_RTT 8U
#define ARM_OP_MEM_READ 3U
#define ARM_OP_MEM_WRITE 4U
#define ARM_DAP_MEMORY_BODY_SIZE 12U
#define ARM_DAP_MEMORY_MAX_WORDS 2042U
#define ARM_MEM_FLAG_APV2 1U
#define ARM_MEM_FLAG_TAR_HIGH 2U
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define arm_dap_rtt_memory arm_dap_memory_legacy
#define arm_dap_memory_legacy(hz, ap, addr, n, in, out) arm_dap_memory(hz, ap, addr, n, in, out, true)
#define arm_dap_rtt_write_edge(addr, data, n) (assert(false), PROBER_STATUS_IO_FAULT)

static uint8_t ram[2048];
static uint32_t high;
static bool mock_jtag, opened, fail_cleanup, cancelled, stream_active;
static bool voltage_ok = true;
static unsigned steps, ticks;
static uint32_t select_lo, select_hi, posted, tar, csw, dhcsr, dfsr, scratch, pc;
static const uint64_t base = UINT64_C(0x100009000);
static const uint32_t initial_csw = 0x43800052U;

#define PROBEX_PIN_SWD 1
#define PROBEX_PIN_JTAG 2
#define probex_pin_require(pin) ((pin) == (mock_jtag ? 2 : 1) ? PROBER_STATUS_OK : PROBER_STATUS_BUSY)
#define probex_pal_cycles32_now() (++ticks)
#define probex_pal_cycles_hz() 1000000U
#define probex_board_voltage_matched_for_debug() voltage_ok
#define probex_usb_protocol_reset_pending() cancelled
#define probex_transport_protocol_reset_pending() cancelled
#define tunnel_response_limit(s) ((s)->limit)
#define tunnel_riscv_debug_any_stream_active() stream_active
#define arm_jtag_selected() mock_jtag
#define arm_jtag_active() mock_jtag
#define arm_jtag_dap_in_idle() mock_jtag
#define arm_jtag_uses_protocol_v1() mock_jtag
#define probex_swd_start(hz) probex_swd_start_sequence(hz)
#define probex_swd_sequence(n, drive, bits, in) ((void)assert((n) == 8U && (drive) && !(bits) && !(in)))
#define batch_safety() (cancelled ? PROBER_STATUS_CANCELLED : PROBER_STATUS_OK)
#define MEM_AP_TAR_WINDOW_BYTES 1024U
#define probex_swd_rate_supported(hz) ((hz) > 0)
#define probex_board_swd_prepare_clock(hz) ((hz) > 0)
#define arm_dap_close_batch() ((void)0)
#define debug_transport_get_status() ((debug_transport_status_t){1, 4000000, mock_jtag})

static bool probex_swd_start_sequence(uint32_t hz)
{
    assert(!opened && !mock_jtag && hz);
    return opened = true;
}

static void probex_swd_stop(void)
{
    assert(opened && !mock_jtag);
    opened = false;
}

static uint32_t core_word(uint32_t address, bool write, uint32_t value);

// APv1 never selects the high-address window.
static probex_status_t arm_dap_memory(uint32_t hz, uint8_t ap, uint32_t address, unsigned count,
                                      const uint8_t *in, uint8_t *out, bool keep)
{
    assert(ap == 3 && hz && count == 1 && keep);
    if (in)
        core_word(address, true, probex_load_le32(in));
    else
        probex_store_le32(out, core_word(address, false, 0));
    return PROBER_STATUS_OK;
}

// SWD AP reads are posted. JTAG supplies the completed word directly.
static bool batch_word(batch_access_t *access, uint8_t request, uint32_t *value)
{
    assert(access->jtag == mock_jtag && (mock_jtag || opened));
    if (request == DP_SELECT_W) select_lo = *value;
    else if (request == DP_DPIDR_R) *value = select_lo == 1 ? 52 : 0x3001;
    else if (request == DP_CTRL_STAT_W) { assert(select_lo == 5); select_hi = *value; }
    else if (request == DP_CTRL_STAT_R) *value = 0;
    else if (request == DP_RDBUFF_R) *value = posted;
    else {
        assert((((uint64_t)select_hi << 32) | (select_lo & ~0xfffU)) == base);
        const uint32_t previous = posted;
        if ((select_lo & 0xfff) == 0xdf0) {
            assert(request == AP_IDR_R || request == AP_CFG_R);
            posted = request == AP_IDR_R ? 0x00010001 : AP_CFG_LONG_ADDRESS;
        } else if ((select_lo & 0xfff) == 0xd10) {
            assert(!mock_jtag && (request == AP_BD0_R || request == AP_BD1_W || request == AP_BD2_R));
            posted = core_word(tar + (request & 12U), request == AP_BD1_W, *value);
        } else {
            assert((select_lo & 0xfff) == 0xd00);
            switch (request) {
            case AP_CSW_R: posted = csw; break;
            case AP_CSW_W:
                if (fail_cleanup && *value == initial_csw) {
                    access->status = PROBER_STATUS_IO_FAULT;
                    return false;
                }
                csw = *value;
                break;
            case AP_TAR_HIGH_W: high = *value; break;
            case AP_TAR_HIGH_R: posted = high; break;
            case AP_TAR_W: tar = *value; break;
            case AP_DRW_W:
            case AP_DRW_R:
                if (csw == 0x43800042U) {
                    posted = core_word(tar, request == AP_DRW_W, *value);
                } else {
                    assert(csw == initial_csw && tar >= 0x20000000 && tar < 0x20000800);
                    uint8_t *ptr = ram + (tar - 0x20000000);
                    if (request == AP_DRW_W) probex_store_le32(ptr, *value);
                    else posted = probex_load_le32(ptr);
                    tar = (tar & ~1023U) | ((tar + 4) & 1023U);
                }
                break;
            default: assert(false);
            }
        }
        if (request & 2U) *value = mock_jtag ? posted : previous;
    }
    return true;
}

// Exercise posted APv2 BD reads on SWD. APSEL and JTAG use the scalar fallback.
static bool s_mem_ap_open, s_window_active;
static const struct { bool arm_core_banked_reads; } board = {true};
#define probex_board_info() (&board)
#define arm_dap_window_begin(hz, ...) ((void)(hz), PROBER_STATUS_UNAVAILABLE)
#define arm_dap_window_end() (assert(false), PROBER_STATUS_IO_FAULT)
#define arm_dap_window_read(...) (assert(false), PROBER_STATUS_IO_FAULT)
#define dap_sequences_ready() false
#define swd_fault() PROBER_STATUS_IO_FAULT
static bool dap_word(uint8_t request, uint32_t *value)
{
    batch_access_t access = {0};
    return batch_word(&access, request, value);
}
static bool dap_write(uint8_t request, uint32_t value) { return dap_word(request, &value); }
