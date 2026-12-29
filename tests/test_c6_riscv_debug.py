# SPDX-License-Identifier: BSD-3-Clause
"""Run the TAP chain and pipelined DM capture models against the C6 sources."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_memory import CORE, INCLUDES


def run():
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        pal = work / "host_pal.h"
        pal.write_text("""
#define PROBEX_PAL_PORT_H
#define PROBER_DEBUG_RAMFUNC
#define PROBER_DEBUG_COLD_RAMFUNC
#define PROBER_NONCACHEABLE_BSS(n)
#define probex_pal_irq_lock() 0
#define probex_pal_irq_unlock(x) ((void)(x))
#define probex_pal_cycles_now() 0ULL
#define probex_pal_cycles32_now() 0U
""")
        for name, sources in (
            ("riscv_dtm_chain", ["target/riscv/riscv_dtm.c", "runtime/probex_memory.c"]),
            ("riscv_dm_capture", ["target/riscv/riscv_debug.c"]),
        ):
            exe = work / name
            subprocess.run([
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-ffunction-sections",
                "-fdata-sections", "-Wl,--gc-sections", "-DPROBEX_DUAL_TRANSPORT=1",
                "-DPROBER_MAX_WIRE_PAYLOAD=4092", "-DPROBEX_DM_CAPTURE_PIPELINE=1",
                "-include", pal, *(f"-I{CORE / path}" for path in (*INCLUDES, "protocol/riscv")),
                Path(__file__).with_name(name + "_test.c"), *(CORE / src for src in sources),
                "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True)
            print(f"PASS {name}")


if __name__ == "__main__":
    run()
