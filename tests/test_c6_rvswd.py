#!/usr/bin/env python3
"""Exercise RVSWD turnaround, clock deadlines and reply packing on a virtual C6."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import functions
from test_c6_phy import BOARD

core = BOARD.parents[1] / "components/probex_core/src"
source = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "wch_rvswd.h"
#define IRAM_ATTR
#define WCH_RVSWD 1
static bool s_rvswd_narrow, clk, data, oe, locked, wake, early, write;
static unsigned s_rvswd_half, clocks, abort_at, samples;
static uint32_t now, last_rise, s_rv_in=8, target=0x36b95ac1U, word=0x8315a96cU;
static const uint8_t address=0x5a;
static uint32_t probex_pal_irq_lock(void){assert(!locked);locked=true;return 1;}
static void probex_pal_irq_unlock(unsigned n){assert(locked && n);locked=false;}
static bool wch_active(int wire){assert(wire==WCH_RVSWD && locked);return clocks<abort_at;}
static void probex_transport_poll_during_transfer(void){assert(!locked);}
static uint32_t esp_cpu_get_cycle_count(void){return now++;}
static void esp_delay_cycles(uint32_t n){now+=n;}
static void rvswd_output(bool enable){
    if(!enable && !wake && !write && !early && clocks==14 && oe){
        assert((now-last_rise<s_rvswd_half/2)==s_rvswd_narrow);
    }
    oe=enable;
}
static void rvswd_data(bool value){data=value;}
static void rvswd_clock(bool high){
    assert(clk!=high && locked);clk=high;
    if(!high)return;
    if(clocks)assert(now-last_rise==2*s_rvswd_half);
    last_rise=now;
    unsigned i=clocks++;
    if(wake){assert(oe && data);return;}
    const unsigned header=(address<<1)|write;
    if(i<8)assert(oe && data==((header>>(7-i))&1));
    else if(i==8)assert(oe && data==__builtin_parity(header));
    else if(i<12)assert(!oe);
    else if(i==12)assert(oe && !data);
    else if(i==13)assert((write || !early)?(oe && data):!oe);
    else if(write && i<46)assert(oe && data==((word>>(45-i))&1));
    else if(write && i==46)assert(oe && data==__builtin_parity(word));
    else if(i<50)assert(!oe);
    else assert(i<=52 && oe && data==(i!=52));
}
static uint32_t dedic_gpio_cpu_ll_read_in(void){
    assert(clk && !oe && now-last_rise==s_rvswd_half/3);
    unsigned i=clocks-1;
    assert(i>=14 && i<50);
    samples++;
    bool bit=i<46?((target>>(45-i))&1):i==46?__builtin_parity(target):i==49;
    return bit?s_rv_in:1U; /* Unrelated dedicated input is high on zero bits. */
}
"""
source += functions(BOARD / "esp_wch.c", "rvswd_edge", "rvswd_frame_gpio", "probex_wch_rvswd_run")
source += r"""
int main(void){
    const unsigned halves[]={800,160,80};
    for(unsigned rate=0;rate<3;rate++){
        s_rvswd_half=halves[rate];clk=true;wake=true;clocks=0;abort_at=1000;
        assert(!probex_wch_rvswd_run(NULL,99,false,NULL,NULL));
        assert(clocks==99 && !oe && !locked && clk);
        wake=false;
        for(unsigned mode=0;mode<8;mode++){
            write=mode&1;early=mode&2;s_rvswd_narrow=mode&4;
            for(unsigned j=0;j<32;j++){
                uint8_t symbols[52];
                const uint32_t *payload=write?&word:NULL;
                wch_rvswd_short_symbols(symbols,(address<<1)|write,payload,early);
                wch_rvswd_capture_t result={0};
                now=UINT32_MAX-10*s_rvswd_half;clocks=samples=0;
                assert(!probex_wch_rvswd_run(symbols,52,true,payload,&result));
                assert(clocks==53 && !locked && !oe && clk && data);
                assert(samples==(write?3U:36U) && result.payload==(write?0:target));
                assert(!wch_rvswd_short_status(&result,write,false));
                word=word*1664525U+1013904223U;target^=1U<<j;
            }
        }
        uint8_t symbols[52];write=false;
        wch_rvswd_short_symbols(symbols,address<<1,NULL,false);
        wch_rvswd_capture_t out={.payload=23,.tail=11};
        clocks=0;abort_at=0;oe=true;
        assert(probex_wch_rvswd_run(symbols,52,true,NULL,&out)==PROBER_STATUS_CANCELLED && oe);
        abort_at=5;
        assert(probex_wch_rvswd_run(symbols,52,true,NULL,&out)==PROBER_STATUS_CANCELLED);
        assert(clocks==5 && !oe && !locked && out.payload==23 && out.tail==11);
        assert(probex_wch_rvswd_run(symbols,51,true,NULL,&out)==PROBER_STATUS_INVALID_ARGUMENT);
        now=5000;assert(rvswd_edge(1,s_rvswd_half)==5000);
    }
    puts("C6 RVSWD: 3 rates, wake, MSB/parity, early/narrow, ACK, wrap and cancellation passed");
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test = Path(tmp) / "rvswd.c"
        test.write_text(source)
        includes = ["-I" + str(core / d) for d in ("runtime", "target", "protocol")]
        subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DPROBEX_ENABLE_WCH=1",
                        *includes, str(test), "-o", str(test.with_suffix(""))], check=True)
        subprocess.run([str(test.with_suffix(""))], check=True)
