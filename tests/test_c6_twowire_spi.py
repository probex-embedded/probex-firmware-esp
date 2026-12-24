#!/usr/bin/env python3
"""Exercise the C6 SPI2 register packing, PCNT recovery and fault paths on a host."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import functions
from test_c6_phy import BOARD

CORE = BOARD.parents[1] / "components/probex_core/src"
SPI = BOARD / "esp_twowire_spi.h"
CJ = BOARD / "esp_cjtag.c"
RV = BOARD / "esp_wch.c"

source = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "wch_rvswd.h"
#include "board_pins.h"

#define IRAM_ATTR
#define ESP_OK 0
#define WCH_RVSWD 1
#define SPI_LL_GET_HW(id) (&spi)
#define CJ_COUNT_LIMIT 16384
typedef struct { int device; uint32_t timeout_cycles; bool faulted; } esp_twowire_spi_t;
typedef union { struct {unsigned update:1,usr:1;}; uint32_t val; } spi_cmd_reg_t;
typedef union { struct {unsigned sio:1,usr_command:1,usr_addr:1,usr_miso:1,usr_mosi:1;}; uint32_t val; } spi_user_reg_t;
typedef union { struct {unsigned usr_command_value:16,usr_command_bitlen:4,mst_rempty_err_end_en:1;}; uint32_t val; } spi_user2_reg_t;
typedef struct {
    volatile spi_cmd_reg_t cmd;
    spi_user_reg_t user; spi_user2_reg_t user2;
    struct { uint32_t val; } addr,ms_dlen,data_buf[16];
} spi_dev_t;
static spi_dev_t spi;
static esp_twowire_spi_t s_cj_spi={1,10,false},s_rv_spi={1,10,false};
static bool s_acquired=true, s_rvswd_narrow, enabled, stopped, cancel, running=true;
static unsigned s_rvswd_half=80, s_cj_unit, count, glitches, stage, launches, fail_at;
static unsigned mode, header, word, reply, tail, wake, narrow, now;
static uint8_t pairs[40],tdi[20],expected[20];
static bool probex_transport_protocol_reset_pending(void){return cancel;}
static void probex_transport_poll_during_transfer(void){}
static bool wch_active(int wire){assert(wire==WCH_RVSWD);return running&&!cancel;}
static void wch_stop(int wire){assert(wire==WCH_RVSWD);stopped=true;}
static void esp_delay_cycles(unsigned ticks){assert(ticks==80||ticks==320);}
static void tw_data_enable(bool on){enabled=on;}
static void rvswd_narrow_handoff(void){assert(s_rvswd_narrow && enabled);enabled=false;narrow++;}
static int gpio_output_disable(int pin){assert(pin==6||pin==7);glitches++;return 0;}
static int pcnt_unit_get_count(int unit,int *v){assert(!unit);*v=count;return ESP_OK;}
static void spi_ll_set_addr_bitlen(spi_dev_t *hw,int bits){assert(hw==&spi&&bits==32);}
static void spi_ll_set_command_bitlen(spi_dev_t *hw,int bits){hw->user2.usr_command_bitlen=bits-1;}
static void spi_ll_set_command(spi_dev_t *hw,unsigned val,int bits,bool lsb){
    assert(!lsb&&val==1&&bits==1);hw->user2.usr_command_value=0x80;
}
static void transfer(void){
    unsigned n=spi.user.usr_command?spi.user2.usr_command_bitlen+1:0;
    unsigned cmd=__builtin_bswap16(spi.user2.usr_command_value)>>(16-n);
    unsigned rx=spi.user.usr_miso?spi.ms_dlen.val+1:0;
    assert(spi.user.sio);
    unsigned i=launches++;
    if(mode<=2){ /* packed, TAP shift with exit, TAP without buffers */
        unsigned out=mode==0?(pairs[i/4]>>(2*(i%4)))&3:mode==1?
              ((tdi[i/8]>>(i%8))&1)|(2*(i+1==stage)):0;
        assert(enabled && n==2 && rx==1 && !spi.user.usr_addr && !spi.user.usr_mosi);
        assert(cmd==((!(out&1))<<1|(out>>1)));
        unsigned tdo=(expected[i/8]>>(i%8))&1;
        count=(count+(cmd>>1)+(cmd&1)+tdo)&16383U;
        spi.data_buf[0].val=tdo?0:0x80; /* deliberately late, opposite FIFO sample */
    }else if(mode==3){
        assert(enabled && !rx && !spi.user.usr_addr && n<=1 && cmd==n);
        unsigned m=spi.user.usr_mosi?spi.ms_dlen.val+1:0;
        assert((m&7)!=1 && m<=512);
        for(unsigned j=0;j<(m+31)/32;j++)assert(spi.data_buf[j].val==UINT32_MAX);
        wake+=n+m;
    }else if(i==0){
        assert(enabled && n==9 && cmd==((header<<1)|__builtin_parity(header)) && rx==3);
    }else if(i==1){
        if(mode==4){ /* write */
            assert(enabled && n==3 && cmd==(2|(word>>31)) && spi.user.usr_addr && rx==3);
            assert(spi.addr.val==((word<<1)|__builtin_parity(word)));
            spi.data_buf[0].val=(tail<<5)|31;
        }else{
            bool early=mode==6;
            bool special=s_rvswd_narrow&&!early;
            assert(enabled!=special && !spi.user.usr_addr && rx==36U+early);
            assert(n==(early?1:special?0:2) && cmd==(!early&&!special));
            uint32_t x=early?((reply>>1)|0x80000000U):reply;
            spi.data_buf[0].val=__builtin_bswap32(x);
            spi.data_buf[1].val=early?((reply<<7)|(tail<<3)|7):((tail<<4)|15);
        }
    }else assert(i==2 && enabled && n==3 && cmd==6 && !rx && !spi.user.usr_addr);
}
static unsigned esp_cpu_get_cycle_count(void){
    if(spi.cmd.update && fail_at!=1000)spi.cmd.val=0;
    if(spi.cmd.usr && launches!=fail_at){transfer();spi.cmd.val=0;}
    return now++;
}
"""
source += functions(SPI, "tw_update", "tw_start", "tw_transfer")
source += functions(CJ, "cjtag_rate_ok", "cjtag_spi_ready", "cjtag_scan", "cjtag_gpio_execute", "cjtag_tap_shift")
source += functions(RV, "rvswd_wake_spi", "rvswd_frame_spi", "probex_wch_rvswd_run")
source += r"""
static void reset(void){
    launches=glitches=0;fail_at=999;now=UINT32_MAX-3;
    s_rv_spi.faulted=s_cj_spi.faulted=cancel=enabled=stopped=false;spi.cmd.val=0;
}
int main(void){
    for(unsigned h=0;h<=21000000;h+=100000){
        bool good=h==100000||h==500000||h==1000000||h==2000000||h==4000000||
                  h==5000000||h==8000000||h==10000000;
        assert(cjtag_rate_ok(h)==good && wch_rvswd_clock_supported(h)==good);
    }
    for(unsigned j=0;j<sizeof(pairs);j++)pairs[j]=0xe4+29*j;
    for(unsigned j=0;j<20;j++){tdi[j]=j*117;expected[j]=j*41+0x36;}
    for(mode=0;mode<3;mode++)for(stage=1;stage<=151;stage++){
        reset();count=16383;uint8_t got[20]={0};
        assert(!mode?cjtag_gpio_execute(pairs,got,stage):
               cjtag_tap_shift(mode==1?tdi:NULL,mode==1?got:NULL,stage,mode==1));
        assert(!enabled&&launches==stage);
        if(mode!=2)for(unsigned j=0;j<((stage+7)&~7U);j++)
            assert(((got[j/8]>>(j%8))&1)==(j<stage?((expected[j/8]>>(j%8))&1):0));
    }
    reset();mode=0;cancel=true;assert(!cjtag_gpio_execute(pairs,NULL,8)&&!launches&&!enabled);
    reset();fail_at=4;assert(!cjtag_gpio_execute(pairs,NULL,8)&&launches==4&&!enabled);
    assert(!cjtag_gpio_execute(pairs,NULL,8)&&launches==4&&s_cj_spi.faulted);
    mode=3;
    for(unsigned j=1;j<1060;j++){
        reset();wake=0;assert(!probex_wch_rvswd_run(NULL,j,false,NULL,NULL));
        assert(wake==j && !enabled && launches==(j+511)/512);
    }
    uint8_t symbols[52];word=0x95;
    for(mode=4;mode<=6;mode++)for(unsigned i=0;i<512;i++){
        reset();narrow=0;s_rvswd_narrow=i&1;header=((i>>1)&254)|(mode==4);
        word=word*1664525U+1013904223U;reply=~word;tail=i&(mode==4?7:15);
        const uint32_t *p=mode==4?&word:NULL;
        wch_rvswd_short_symbols(symbols,header,p,mode==6);
        wch_rvswd_capture_t cap={0};
        assert(!probex_wch_rvswd_run(symbols,52,true,p,&cap));
        assert(cap.payload==(mode==4?0:reply) && cap.tail==(tail<<4));
        assert(!enabled && !stopped && launches==3 && narrow==(mode==5&&s_rvswd_narrow));
    }
    mode=6;
    for(unsigned i=0;i<4;i++){
        reset();fail_at=i==3?1000:i;
        wch_rvswd_capture_t cap={0x123,0xab};
        assert(probex_wch_rvswd_run(symbols,52,true,NULL,&cap)==PROBER_STATUS_IO_FAULT);
        assert(launches==(i==3?0:i) && stopped && glitches==2 && !enabled && cap.payload==0x123 && cap.tail==0xab);
    }
    reset();cancel=true;assert(probex_wch_rvswd_run(NULL,99,false,NULL,NULL)==PROBER_STATUS_CANCELLED&&!launches);
    puts("C6 SPI2: cJTAG PCNT wrap, 1-151 bits, RVSWD short frames, wake, narrow, timeout and no replay passed");
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        (root / "sdkconfig.h").write_text("#define CONFIG_IDF_TARGET_ESP32C6 1\n#define CONFIG_PROBEX_TWOWIRE_SPI 1\n"
                                           "#define CONFIG_PROBEX_PIN_TCK 6\n#define CONFIG_PROBEX_PIN_TMS 7\n"
                                           "#define CONFIG_PROBEX_PIN_DATA_NOE -1\n")
        test = root / "twowire.c"
        test.write_text(source)
        includes = ["-I" + str(p) for p in (root, BOARD, CORE / "runtime", CORE / "target", CORE / "protocol")]
        subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-DPROBEX_ESP_WCH_CLKS=1", "-DPROBEX_ENABLE_WCH=1", *includes,
                        str(test), "-o", str(root / "twowire")], check=True)
        subprocess.run([str(root / "twowire")], check=True)
