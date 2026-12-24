#!/usr/bin/env python3
"""Run the native SWD memory path against posted ADIv5 and RP2350 AP reads."""
from pathlib import Path
import subprocess
import tempfile
import unittest

CORE = Path(__file__).resolve().parents[1] / "components/probex_core/src"
INCLUDES = (".", "runtime", "platform", "jtag", "protocol", "target", "target/riscv",
            "transport", "usb", "network")

HARNESS = r"""
#define PROBEX_PAL_PORT_H
#define PROBEX_ENABLE_ARM 1
#define PROBEX_DUAL_TRANSPORT 1
#define ESP_PLATFORM 1
#define CONFIG_PROBEX_SWD_DEDIC_READ 1
#define PROBER_DEBUG_RAMFUNC
#define PROBER_DEBUG_COLD_RAMFUNC
#define PROBER_MAX_WIRE_PAYLOAD 4092
#define probex_pal_irq_lock() 0
#define probex_pal_irq_unlock(x) ((void)(x))
#include <assert.h>
#include <string.h>
#include "arm_dap.c"
#include <stdlib.h>
static const probex_board_info_t board = {.arm_core_banked_reads = true};
const probex_board_info_t *probex_board_info(void) {return &board;}
bool probex_board_swd_prepare_clock(uint32_t hz) {return true;}
bool probex_board_voltage_matched_for_debug(void) {return true;}
static bool pending;
bool probex_transport_protocol_reset_pending(void) {return pending;}
bool arm_jtag_selected(void) {return false;}
bool arm_jtag_active(void) {return false;}
bool arm_jtag_uses_protocol_v1(void) {return false;}
probex_status_t arm_jtag_batch_word(uint8_t f,uint32_t *v,bool *t) {abort();}
probex_status_t arm_jtag_memory(uint8_t a,uint32_t b,unsigned n,const uint8_t *w,uint8_t *r) {abort();}
debug_transport_status_t debug_transport_get_status(void) {abort();}
void *probex_memcpy(void *dst,const void *src,size_t n) {return memcpy(dst,src,n);}

static bool active, fail_restore, fail_data;
static uint32_t dpidr, targetid, idr, select_reg, posted, csw, data, expected_bank, desired;
static bool dedicated, acquired;
static unsigned attempts, spi_posts;
bool probex_swd_sample_acquire(void) {
    assert(active && !acquired && csw==0x03800042);
    ++attempts;
    acquired=dedicated;
    return acquired;
}
void probex_swd_sample_release(void) {assert(acquired); acquired=false;}
bool probex_swd_sample_post(uint8_t *prev) {
    assert(acquired);
    if (fail_data) return false;
    if (prev) probex_store_le32(prev, posted);
    posted=data++;
    return true;
}
bool probex_swd_mem_ap_burst(unsigned n,const uint8_t *w,uint8_t *r) {
    assert(!acquired && n==1 && !w && r);
    spi_posts++;
    probex_store_le32(r,posted);
    posted=data++;
    return true;
}
static unsigned writes, accessed;
static unsigned first_ack, phases, fail_phase;
static bool first_error;
bool probex_swd_transfer(uint32_t hz, bool select, uint8_t req, uint32_t *value, uint8_t *ack)
{
    assert(!active && select && req == DP_DPIDR_R);
    *ack = first_ack;
    *value = dpidr;
    return !first_error;
}
bool probex_swd_sequence(unsigned bits, bool drive, uint64_t tx, uint64_t *rx)
{
    static const unsigned lengths[] = {8,64,64,12,56,8};
    static const uint64_t values[] = {255,UINT64_C(0x86852d956209f392),
        UINT64_C(0x19bc0ea2e3ddafe9),0x1a0,UINT64_MAX,0};
    assert(active && drive && !rx && phases < 6);
    assert(bits == lengths[phases] && tx == values[phases]);
    return ++phases != fail_phase;
}
bool probex_swd_start(uint32_t hz) {assert(!active);active=true;return true;}
void probex_swd_stop(void) {assert(active);active=false;}
bool probex_swd_exchange(uint8_t req, uint32_t *v, uint8_t *ack)
{
    assert(active && !acquired);
    *ack = 1;
    switch (req) {
    case DP_SELECT_W: select_reg = *v; return true;
    case DP_DPIDR_R: assert(!(select_reg & 15)); *v = dpidr; return true;
    case DP_CTRL_STAT_R: *v = (select_reg & 15) == 2 ? targetid : 0; return true;
    case DP_RDBUFF_R: *v = posted; return true;
    }
    if ((select_reg & 0xf0) == 0xf0) {
        assert(req == AP_IDR_R && select_reg == (expected_bank | 0xf0));
        posted = idr;
        return true;
    }
    assert(select_reg == expected_bank);
    switch (req) {
    case AP_CSW_R: posted = csw; return true;
    case AP_CSW_W:
        if (++writes == 2 && fail_restore) return false;
        csw = *v;
        return true;
    case AP_TAR_W: assert(*v == 0x20060000); return true;
    case AP_DRW_W:
    case AP_DRW_R:
        assert(csw == desired);
        ++accessed;
        if (fail_data) return false;
        if (req == AP_DRW_W) data = *v;
        else posted = data;
        return true;
    default: abort();
    }
}

static void setup(unsigned ap)
{
    dpidr = 0x4c013477;
    targetid = 0x40927;
    idr = 0x34770008;
    csw = 0x43800042;
    desired = 0x03800052;
    expected_bank = ap ? 0x4d00 : 0x2d00;
    data = 0xa55a0001;
    writes = accessed = 0;
    fail_restore = fail_data = false;
}

static bool read_word(unsigned ap)
{
    uint8_t buf[4];
    bool ok = arm_dap_memory(100000,ap,0x20060000,1,NULL,buf,false) == PROBER_STATUS_OK;
    assert(!active);
    if (ok) assert(probex_load_le32(buf) == data);
    return ok;
}

int main(void)
{
    setup(0);
    uint32_t id;
    uint8_t ack;
    for (first_ack = 0; first_ack <= 7; ++first_ack) {
        phases = 0;
        assert(arm_dap_probe_swd(1000000, &id, &ack) && !active);
        assert(phases == (first_ack == 7 ? 6 : 0));
        assert(ack == (first_ack == 7 ? 1 : first_ack) && id == dpidr);
    }
    first_ack = 7;
    phases = 0;
    first_error = true;
    assert(!arm_dap_probe_swd(1000000, &id, &ack) && !phases && !active);
    first_error = false;
    fail_phase = 2;
    assert(!arm_dap_probe_swd(1000000, &id, &ack) && phases == 2 && !active);
    for (unsigned ap = 0; ap < 2; ++ap) {
        setup(ap);
        assert(read_word(ap) && csw == 0x43800042 && writes == 2);
        setup(ap);
        uint8_t buf[] = {0,1,2,3};
        assert(arm_dap_memory(100000,ap,0x20060000,1,buf,NULL,true) == PROBER_STATUS_OK);
        assert(active && data == 0x03020100 && writes == 1);
        assert(arm_dap_prepare_read_batch(100000,ap) == PROBER_STATUS_OK);
        assert(arm_dap_window_begin(100000,ap,0x20060000) == PROBER_STATUS_OK);
        assert(select_reg == (expected_bank | 0x10));
        assert(arm_dap_window_end() == PROBER_STATUS_OK && select_reg == expected_bank);
        pending = true;
        arm_dap_close_batch();
        assert(active && csw == desired);
        pending = false;
        arm_dap_close_batch();
        assert(!active && csw == 0x43800042);
    }
    for(unsigned mode=0;mode<4;mode++) {
        setup(1);
        dedicated=mode!=0;
        attempts=spi_posts=0;
        uint8_t buf[8];
        assert(!arm_dap_sample_begin(20000000,1,0x20060000));
        assert(!arm_dap_sample_post(NULL));
        fail_data=mode==2;
        if (fail_data) {
            assert(arm_dap_sample_post(buf)==PROBER_STATUS_IO_FAULT && !acquired);
        } else if(mode!=3) {
            assert(!arm_dap_sample_post(buf) && !arm_dap_sample_flush(buf+4));
            assert(!acquired && probex_load_le32(buf)==0xa55a0001 &&
                   probex_load_le32(buf+4)==0xa55a0002);
        }
        assert(attempts==1 && spi_posts==(dedicated ? 0 : 2));
        assert(!arm_dap_sample_end(1,false));
        assert(!active && !acquired && csw==0x43800042);
    }
    setup(0); csw &= ~(1U<<23); desired = 0x43000052;
    assert(read_word(0) && csw == 0x43000042);
    setup(0); csw &= ~0x40U;
    assert(!read_word(0) && !accessed && !writes);
    setup(0); targetid ^= 2;
    assert(!read_word(0) && !accessed && !writes && !select_reg);
    setup(0); idr ^= 1;
    assert(!read_word(0) && !accessed && !writes);
    setup(0); dpidr ^= 2;
    assert(!read_word(0) && !accessed && !writes);
    setup(0);
    assert(!read_word(2) && !accessed && !writes);
    setup(0); fail_data = true;
    assert(!read_word(0) && csw == 0x43800042);
    setup(0); fail_restore = true;
    assert(!read_word(0) && accessed == 1);
    /* A new ADIv5 target must not inherit APv2 addressing or HNONSEC. */
    setup(0); dpidr = 0x2ba01477; expected_bank = 3U << 24; desired |= 1U<<30;
    assert(read_word(3) && writes == 1 && csw == desired);
}
"""


class ArmMemoryTest(unittest.TestCase):
    def test_native_swd(self):
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "test_arm_memory"
            source = exe.with_suffix(".c")
            source.write_text(HARNESS)
            subprocess.run(["cc", "-O2", "-Wall", "-Werror", "-ffunction-sections",
                            "-fdata-sections", "-Wl,--gc-sections",
                            *(f"-I{CORE / d}" for d in INCLUDES), source, "-o", exe], check=True)
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
