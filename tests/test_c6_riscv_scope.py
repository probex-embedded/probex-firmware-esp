# SPDX-License-Identifier: BSD-3-Clause
"""Drive the real periodic-region dispatcher with and without fixed DMA."""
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
        for name, flags in (
            ("esp32c6", []),
            ("fixed", ["-DPROBEX_JTAG_FRAME_DMA=1", "-DPROBEX_JTAG_FIXED_WORD_CAPTURE=1"]),
        ):
            exe = work / name
            subprocess.run([
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-ffunction-sections",
                "-fdata-sections", "-Wl,--gc-sections", "-DPROBEX_DUAL_TRANSPORT=1",
                "-DPROBER_MAX_WIRE_PAYLOAD=4092", *flags, f"-I{work}",
                *(f"-I{SRC / path}" for path in includes),
                ROOT / "tests/riscv_scope_test.c", SRC / "protocol/riscv/tunnel_riscv_monitor.c",
                SRC / "runtime/probex_memory.c", SRC / "runtime/probex_stream.c", "-o", exe,
            ], check=True)
            subprocess.run([exe], check=True)
            print(f"RISC-V scope ({name}) passed", flush=True)


if __name__ == "__main__":
    run()
