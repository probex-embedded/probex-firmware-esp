#!/usr/bin/env python3
"""Exercise action 10 against a scripted core, including uncertain cleanup."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import CORE, functions


def run():
    native = CORE.parent / "protocol/tunnel_arm_native.c"
    src = native.read_text()
    code = """
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <string.h>
typedef struct { bool restore; } arm_dap_apv2_window_t;
typedef enum { PROBER_STATUS_OK, PROBER_STATUS_TIMEOUT, PROBER_STATUS_INVALID_STATE, PROBER_STATUS_UNAVAILABLE } probex_status_t;
"""
    code += src[src.index("enum {"):src.index("static arm_native_core_t s_cores")]
    code += functions(native, "set_cleanup")
    code += r"""
// This fixture exercises scalar fallback. arm_native_contract.py covers banked transfers.
#define ARM_CORE_APV2_TAG (UINT64_C(1) << 63U)
#define arm_dap_core_begin(w, ...) ((void)(w), PROBER_STATUS_UNAVAILABLE)
#define arm_dap_core_read(w, sel, ...) ((void)(sel), assert(false), PROBER_STATUS_INVALID_STATE)
#define arm_dap_core_end(...) (assert(false), PROBER_STATUS_INVALID_STATE)
enum scenario { NORMAL, REFUSED, RESET, STALL, CLEANUP, EXPIRED, LOST_STOP };
static enum scenario fault;
static unsigned steps, transfers, restores, normalizations;
static bool in_budget(arm_native_access_t *a) {
    (void)a;
    return !(fault == EXPIRED && transfers == 4) && !(fault == STALL && transfers);
}
static probex_status_t control(arm_native_access_t *a, uint8_t action, uint32_t token, bool pc) {
    assert(action == ARM_NATIVE_STEP && token == 7 && !pc);
    ++steps;
    a->core->stop_id = 8;
    a->core->dhcsr = S_HALT | S_REGRDY | C_DEBUGEN | C_STEP | C_MASKINTS;
    return fault == REFUSED ? PROBER_STATUS_INVALID_STATE : PROBER_STATUS_OK;
}
static probex_status_t poll_core(arm_native_access_t *a, bool pc) {
    assert(!pc);
    if (fault == LOST_STOP) ++a->core->stop_id;
    return PROBER_STATUS_OK;
}
static probex_status_t write_word(arm_native_access_t *a, uint32_t addr, uint32_t value) {
    if (addr == DHCSR) {
        assert(value == (DBGKEY | C_DEBUGEN | C_HALT | C_MASKINTS));
        a->core->dhcsr = S_HALT | S_REGRDY | (value & 15);
        ++normalizations;
    } else if (addr == DCRSR) {
        assert(value == transfers);
        ++transfers;
    } else {
        assert(addr == DCRDR && value == 123);
        ++restores;
        if (fault == CLEANUP) return PROBER_STATUS_INVALID_STATE;
    }
    return PROBER_STATUS_OK;
}
static probex_status_t read_word(arm_native_access_t *a, uint32_t addr, uint32_t *value) {
    (void)a;
    if (addr == DCRDR) *value = transfers ? transfers : 123;
    else {
        assert(addr == DHCSR);
        *value = S_HALT | S_REGRDY;
        if (fault == RESET) *value |= S_RESET_ST;
        if (fault == STALL) *value = S_HALT;
    }
    return PROBER_STATUS_OK;
}
static void probex_store_le32(uint8_t *out, uint32_t v) { memcpy(out, &v, 4); }
static uint32_t probex_load_le32(uint8_t *in) { uint32_t v; memcpy(&v, in, 4); return v; }
"""
    code += functions(native, "capture_snapshot", "completed_step_needs_halt", "step_registers")
    code += r"""
int main(void) {
    for (fault = NORMAL; fault <= LOST_STOP; ++fault) {
        steps = transfers = restores = normalizations = 0;
        uint8_t out[ARM_NATIVE_REG_BYTES] = {0};
        arm_native_core_t core = {0};
        arm_native_access_t a = {.core = &core, .flags = ARM_FLAG_CORE_VALID};
        probex_status_t status = step_registers(&a, 7, out);
        assert(steps == 1 && normalizations == (fault != REFUSED));
        assert((status == PROBER_STATUS_OK && !a.cleanup) == (fault == NORMAL));
        assert(core.pc_valid == (fault == NORMAL));
        if (fault == NORMAL) {
            assert(core.pc == 16 && transfers == 17 && restores == 1);
            for (unsigned i = 0; i < 17; ++i) assert(probex_load_le32(out + 4*i) == i+1);
        }
        if (fault == REFUSED || fault == LOST_STOP) assert(!transfers && !restores);
        if (fault == EXPIRED) assert(transfers == 4 && restores == 1 && !core.scratch_dirty);
        if (fault == RESET) assert(!(a.flags & ARM_FLAG_CORE_VALID) && !core.stop_id);
        if (fault == RESET || fault == STALL) assert(!restores && core.scratch_dirty);
        if (fault == CLEANUP) assert(restores == 1 && core.scratch_dirty);
    }
}
"""
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "step"
        subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-x", "c", "-", "-o", exe],
                       input=code, text=True, check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    run()
