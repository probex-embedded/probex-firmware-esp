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
    monitor = (protocol / 'tunnel_arm_monitor.c').read_text()
    arm = (protocol / 'tunnel_arm.c').read_text()
    # C6 shares its synchronous RTT transfer helpers with the SWD producer.
    # Compile its real stream interface, but fail if these vectors register a stream.
    stream = []
    if 'rtt_stream_t' in monitor:
        control = (protocol / 'tunnel_control.h').read_text()
        stream = [
            next(line for line in ops.splitlines() if line.startswith('#define ARM_OP_SAMPLE_STREAM ')),
            next(line for line in control.splitlines() if line.startswith('#define CONTROL_OP_RESET_SESSION ')),
            'typedef unsigned probex_rt_source_t;',
            without_includes((src / 'runtime/probex_stream.h').read_text()),
            '#define arm_monitor_ticks() ticks',
            '#define probex_pal_timer_hz() 1000000U',
            '#define probex_transport_tx_ready() true',
            'bool probex_stream_is_active(void) { return stream_active; }',
            'void probex_stream_reset(void) { assert(false); }',
            'bool probex_stream_register(const probex_stream_ops_t *ops, void *ctx) '
            '{ (void)ops; (void)ctx; assert(false); return false; }',
        ]
    rtt_start = monitor.index('typedef struct {\n    uint32_t hz;\n    uint8_t ap;')
    handler = monitor.index('probex_status_t tunnel_arm_rtt_handle(', rtt_start)
    rtt_end = monitor.index('\n}', handler) + 2
    parts = [
        without_includes((protocol / 'probex_protocol.h').read_text()),
        next(line for line in ops.splitlines() if line.startswith('#define ARM_OP_NATIVE_DEBUG ')),
        between(header, '#define ARM_DAP_BATCH_TRANSFER_CLOCKS', '/** Extended MEM-AP'),
        between(dap, '#define DP_ABORT_W', '#define MEM_AP_TAR_WINDOW_BYTES'),
        between(dap, 'typedef struct batch_access', 'enum {\n    STAGE_DP'),
        between(dap, 'enum {\n    STAGE_DP', 'static uint8_t wire_stage('),
        between(dap, 'static void record_failure(', 'static bool pending_ap_request('),
        '#include "mock.h"',
        between(dap, 'static bool batch_write(', 'static probex_status_t batch_wait_restore('),
        between(dap, 'static bool batch_dp_version(', 'probex_status_t arm_dap_prepare_legacy_tar_high('),
        between(dap, 'static bool batch_apv2_select(', 'probex_status_t arm_dap_batch_apv2('),
        next(line for line in ops.splitlines() if line.startswith('#define ARM_CORE_APV2_TAG ')),
        between(dap, 'static probex_status_t apv2_open(', 'probex_status_t arm_dap_batch_extended_mem('),
        between(dap, 'static bool finish_swd_write(', 'probex_status_t arm_dap_window_begin('),
        without_includes(native),
        between(monitor, '#define ARM_RTT_REQUEST_SIZE', 'static uint64_t arm_monitor_ticks('),
        *stream,
        monitor[rtt_start:rtt_end],
        between(arm, 'static probex_status_t handle_arm_dap_memory(', 'typedef struct {\n    uint32_t hz;\n    uint8_t ap;'),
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
