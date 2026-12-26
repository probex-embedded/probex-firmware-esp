# SPDX-License-Identifier: BSD-3-Clause
"""Check the default ESP32-C6 SWD memory path after linking with ESP-IDF."""
import sys

from elftools.elf.elffile import ELFFile


def check(path, dedicated=False, write=False):
    required = {
        "dap_memory", "mem_ap_read_words", "mem_ap_write_words",
        "dap_word", "dap_burst", "probex_swd_mem_ap_burst",
        "probex_board_info", "probex_memcpy", "probex_transport_protocol_reset_pending",
        "probex_swd_exchange", "swd_wire_packet", "swd_wire_request",
        "swd_wire_phase", "probex_swd_sequence",
    }
    if write:
        required.add("swd_dedic_write_burst")
    if dedicated:
        required.update({"arm_dap_sample_post", "probex_swd_sample_post", "probex_swd_sample_acquire",
                         "probex_swd_sample_release", "tunnel_arm_sample_poll"})
        # The pad handoff helpers can be inlined into probex_swd_mem_ap_burst.
        required.update({"swd_dedic_read_burst", "swd_dedic_dap_read", "esp_swd_dedic_active", "probex_tcp_reset_pending"})
    with open(path, "rb") as stream:
        elf = ELFFile(stream)
        iram = elf.get_section_index(".iram0.text")
        if iram is None:
            sys.exit("Missing .iram0.text")
        placed = set()
        for sym in elf.get_section_by_name(".symtab").iter_symbols():
            if sym["st_info"]["type"] != "STT_FUNC":
                continue
            if sym["st_shndx"] == iram:
                placed.add(sym.name)
            if dedicated and sym.name.split(".")[0] in ("swd_dedic_begin", "swd_dedic_end"):
                required.add(sym.name)
        missing = required - placed
        if missing:
            sys.exit("Missing from .iram0.text: " + ", ".join(sorted(missing)))
        print(f"Verified {len(required)} SWD hot functions in .iram0.text")


if __name__ == "__main__":
    check(sys.argv[1], "--dedicated" in sys.argv[2:], "--write" in sys.argv[2:])
