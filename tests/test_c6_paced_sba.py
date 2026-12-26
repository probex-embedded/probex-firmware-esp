# SPDX-License-Identifier: BSD-3-Clause
"""Exercise the shared RISC-V paced SBA engine without an ESP-IDF target."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "components/probex_core/src"


def run():
    includes = ("", "runtime", "platform", "jtag", "protocol", "protocol/riscv",
                "target", "target/riscv", "usb", "transport")
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        (work / "esp_attr.h").write_text("#define IRAM_ATTR\n")
        (work / "esp_rom_sys.h").write_text("void esp_rom_delay_us(unsigned);\n")
        exe = work / "paced_sba"
        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-ffunction-sections",
            "-fdata-sections", "-Wl,--gc-sections", "-DPROBEX_DUAL_TRANSPORT=1",
            "-DPROBER_MAX_WIRE_PAYLOAD=4092", f"-I{work}",
            *(f"-I{SRC / path}" for path in includes),
            ROOT / "tests/riscv_paced_sba_test.c", SRC / "target/riscv/riscv_debug.c",
            SRC / "target/riscv/riscv_debug_sba.c", SRC / "runtime/probex_memory.c", "-o", exe,
        ], check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    run()
