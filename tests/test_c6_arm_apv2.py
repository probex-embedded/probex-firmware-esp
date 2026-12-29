#!/usr/bin/env python3
"""APv2 native frame boundaries and route identity with a virtual Cortex-M."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import CORE, functions


def run():
    native = CORE.parent / "protocol/tunnel_arm_native.c"
    src = native.read_text()
    code = """
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef struct { bool restore; } arm_dap_apv2_window_t;
typedef enum { PROBER_STATUS_OK, PROBER_STATUS_UNAVAILABLE, PROBER_STATUS_RESOURCE_CONFLICT,
               PROBER_STATUS_OVERFLOW } probex_status_t;
typedef struct { uint16_t body_length; uint8_t body[24]; } tunnel_frame_t;
static uint64_t probex_load_le64(const uint8_t *p) { uint64_t x; memcpy(&x,p,8); return x; }
static uint32_t probex_load_le32(const uint8_t *p) { uint32_t x; memcpy(&x,p,4); return x; }
static uint16_t probex_load_le16(const uint8_t *p) { uint16_t x; memcpy(&x,p,2); return x; }
"""
    code += src[src.index("enum {"):src.index("static arm_native_point_t s_points")]
    code += next(line for line in (native.parent / "tunnel_arm_protocol.h").read_text().splitlines() if line.startswith("#define ARM_CORE_APV2_TAG")) + "\n"
    code += """
static probex_status_t read_word(arm_native_access_t *a, uint32_t addr, uint32_t *v) {
    (void)a;
    assert(addr == CPUID);
    *v = 0x410fc240;
    return PROBER_STATUS_OK;
}
"""
    code += functions(native, "core_part", "star_mc1", "select_core", "valid_request",
                      "tunnel_arm_native_registers_changed")
    code += """
int main(void) {
    tunnel_frame_t f = { .body_length = 24, .body = { ARM_NATIVE_APV2 } };
    uint64_t base = UINT64_C(0x100009000);
    memcpy(f.body + 16, &base, 8);
    assert(valid_request(ARM_NATIVE_HALT, 0, 7, 0, &f));
    assert(valid_request(ARM_NATIVE_STEP_REGS, 0, 8, 0, &f));
    assert(valid_request(ARM_NATIVE_READ_REGS, 0, 0, 0, &f));
    assert(valid_request(ARM_NATIVE_WAIT, 20, 0, 5, &f));
    assert(!valid_request(ARM_NATIVE_INSTALL, 0, 7, 0, &f));
    assert(!valid_request(ARM_NATIVE_STEP, 0, 0, 0, &f));
    f.body_length = 16;
    assert(!valid_request(ARM_NATIVE_STEP, 0, 7, 0, &f));
    f.body_length = 24;
    f.body[16] = 1;
    assert(!valid_request(ARM_NATIVE_STEP, 0, 7, 0, &f));
    f.body[16] = 0;
    f.body[23] = 1;
    assert(!valid_request(ARM_NATIVE_STEP, 0, 7, 0, &f));
    const uint64_t keys[] = {0, ARM_CORE_APV2_TAG, ARM_CORE_APV2_TAG | base, ARM_CORE_APV2_TAG | 0x9000};
    for (unsigned i = 0; i < 4; ++i) {
        arm_native_access_t a = {.route = keys[i]};
        assert(select_core(&a) == PROBER_STATUS_OK);
        assert(a.core->stop_id == 0);
        a.core->stop_id = i + 1;
    }
    tunnel_arm_native_registers_changed(0);
    for (unsigned i = 0; i < 4; ++i) {
        arm_native_access_t a = {.route = keys[i]};
        assert(select_core(&a) == PROBER_STATUS_OK);
        assert(a.core->stop_id == (i ? i+1 : 0));
    }
}
"""
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "routes"
        subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-x", "c", "-", "-o", exe],
                       input=code, text=True, check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    run()
