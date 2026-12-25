#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Run the native handler and MEM-AP window over a virtual DP. Pass additional
firmware src directories to compare their serialized responses byte for byte."""
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile


def between(text, first, end):
    start = text.index(first)
    return text[start:text.index(end, start)]


def without_includes(text):
    return re.sub(r'^#include "[^"]+"', '', text, flags=re.M)


def build(src, work):
    protocol = src / 'protocol'
    dap = (src / 'target/arm_dap.c').read_text()
    header = (src / 'target/arm_dap.h').read_text()
    native = (protocol / 'tunnel_arm_native.c').read_text()
    ops = (protocol / 'tunnel_arm_protocol.h').read_text()
    parts = [
        without_includes((protocol / 'probex_protocol.h').read_text()),
        next(line for line in ops.splitlines() if line.startswith('#define ARM_OP_NATIVE_DEBUG ')),
        between(header, '#define ARM_DAP_BATCH_TRANSFER_CLOCKS', '/** Extended MEM-AP'),
        between(dap, '#define DP_ABORT_W', '#define MEM_AP_TAR_WINDOW_BYTES'),
        between(dap, 'typedef struct batch_access', 'static bool batch_word('),
        '#include "mock.h"',
        between(dap, 'static bool batch_write(', 'static probex_status_t batch_fault('),
        between(dap, 'static bool batch_dp_version(', 'probex_status_t arm_dap_prepare_legacy_tar_high('),
        between(dap, 'static bool batch_apv2_select(', 'probex_status_t arm_dap_batch_apv2('),
        between(dap, 'probex_status_t arm_dap_apv2_open(', 'probex_status_t arm_dap_batch_extended_mem('),
        without_includes(native),
        '#include "vectors.h"',
    ]
    source = work / 'contract.c'
    source.write_text('\n'.join(parts))
    exe = work / 'contract'
    subprocess.run([os.environ.get('HOST_CC', 'cc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-I', str(Path(__file__).resolve().parent / 'arm_native'), str(source), '-o', str(exe)],
                   check=True)
    return subprocess.check_output([exe])


def main():
    root = Path(__file__).resolve().parents[1]
    local = root / 'src'
    if not (local / 'protocol/tunnel_arm_native.c').exists():
        local = root / 'components/probex_core/src'
    with tempfile.TemporaryDirectory() as tmp:
        reference = None
        for src in [local, *map(Path, sys.argv[1:])]:
            output = build(src, Path(tmp))
            if reference is not None and output != reference:
                raise SystemExit(f'Native ARM response mismatch in {src}')
            reference = output
            print(f'PASS {src}: {len(output.splitlines())} replies')


if __name__ == '__main__':
    main()
