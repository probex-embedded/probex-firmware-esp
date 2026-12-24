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
#include <stdatomic.h>
#include <string.h>
#include "wch_rvswd.h"
#include "board_pins.h"

#define IRAM_ATTR
#define ESP_OK 0
#define WCH_RVSWD 1
#define SPI_LL_GET_HW(id) (&spi)
#define CJ_COUNT_LIMIT 16384
#define PCNT_LL_UNITS_PER_INST 4
#define PCNT_LL_CHANS_PER_UNIT 2
#define PCNT_LL_GET_HW(id) 0
enum {SIG_GPIO_OUT_IDX=1, FSPICLK_OUT_IDX, FSPID_OUT_IDX};
typedef union { struct {unsigned out_sel:8, out_inv_sel:1, oen_sel:1;}; uint32_t val; } gpio_func_out_sel_cfg_reg_t;
typedef struct { gpio_func_out_sel_cfg_reg_t func_out_sel_cfg[8]; struct {uint32_t val;} out_w1ts; } gpio_dev_t;
static gpio_dev_t GPIO;
#define clk_route GPIO.func_out_sel_cfg[ESP_PIN_TCK]
#define data_route GPIO.func_out_sel_cfg[ESP_PIN_TMS]
#define enabled (data_route.out_sel==FSPID_OUT_IDX && !data_route.oen_sel)
typedef unsigned UBaseType_t;
typedef int spi_device_handle_t;
"""
source += "typedef struct {" + SPI.read_text().split("typedef struct {", 1)[1].split("} esp_twowire_spi_t;", 1)[0] + "} esp_twowire_spi_t;\n"
source += r"""
typedef union { struct {unsigned update:1,usr:1;}; uint32_t val; } spi_cmd_reg_t;
typedef union { struct {unsigned sio:1,usr_command:1,usr_addr:1,usr_miso:1,usr_mosi:1;}; uint32_t val; } spi_user_reg_t;
typedef union { struct {unsigned usr_command_value:16,usr_command_bitlen:4,mst_rempty_err_end_en:1;}; uint32_t val; } spi_user2_reg_t;
typedef struct {
    volatile spi_cmd_reg_t cmd;
    spi_user_reg_t user; spi_user2_reg_t user2;
    struct { uint32_t val; } addr,ms_dlen,data_buf[16];
} spi_dev_t;
static spi_dev_t spi,active;
static atomic_bool pending;
static esp_twowire_spi_t s_cj_spi,s_rv_spi;
static bool s_acquired=true, s_rvswd_narrow, stopped, cancel, running=true;
static bool clk, data, drive, locked;
static unsigned rises, probes, bad_count, fail_update, cancel_update;
static bool miss_clock;
static unsigned s_rvswd_half=80, s_cj_unit, count, glitches, stage, launches, fail_at;
static unsigned mode, header, word, reply, tail, wake, narrow, now, cancel_after;
static unsigned updates, last_cmd, runs, direct_reads, driver_reads;
static unsigned irq_level=2, masks, restores, unmasked_at;
static unsigned portSET_INTERRUPT_MASK_FROM_ISR(void){
    assert(irq_level==2 && !locked && !spi.cmd.usr && !spi.cmd.update);
    masks++;irq_level=4;return 2;
}
static void portCLEAR_INTERRUPT_MASK_FROM_ISR(unsigned previous){
    assert(irq_level==4 && previous==2 && !locked);
    restores++;irq_level=previous;unmasked_at=now;
}
static int s_cj_counter, routes[16];
static struct { struct { struct {
    int pulse_sig_id_matrix, ctl_sig_id_matrix;
} channels[2]; } units[4]; } soc_pcnt_signals[1];
static uint8_t pairs[40],tdi[20],expected[20];
static bool probex_transport_protocol_reset_pending(void){assert(irq_level==2);return cancel||pending;}
static void probex_transport_poll_during_transfer(void){assert(irq_level==2);}
static bool wch_active(int wire){assert(wire==WCH_RVSWD);return running&&!probex_transport_protocol_reset_pending();}
static void wch_stop(int wire){assert(wire==WCH_RVSWD && irq_level==2);stopped=true;}
static void esp_delay_cycles(unsigned ticks){assert(ticks<=16||ticks==32||ticks==80||ticks==320);}
static unsigned probex_pal_irq_lock(void){
    assert(!locked && clk && data && drive && s_rvswd_narrow);
    assert(clk_route.out_sel==FSPICLK_OUT_IDX && !clk_route.oen_sel);
    assert(data_route.out_sel==SIG_GPIO_OUT_IDX && data_route.oen_sel);
    GPIO.out_w1ts.val=0;locked=true;rises=0;return 42;
}
static void esp_fast_gpio_set(int pin,bool high){
    assert(locked && drive && clk_route.out_sel==SIG_GPIO_OUT_IDX && clk_route.oen_sel);
    assert(clk_route.out_inv_sel && !high && !rises && clk);
    if(pin==ESP_PIN_TCK){assert(!data);clk=false;rises++;}
    else{assert(pin==ESP_PIN_TMS);data=false;}
}
static void esp_fast_gpio_output(int pin,bool on){
    assert(pin==ESP_PIN_TMS && on!=drive);
    if(on)assert(enabled && !locked && spi.cmd.usr);
    else if(locked){
        assert(!clk && !data && rises==1);
        /* W1TS lowered inverted CLK and raised DATA at the same edge. */
        assert(GPIO.out_w1ts.val==((1U<<ESP_PIN_TCK)|(1U<<ESP_PIN_TMS)));
        clk=data=true;
        assert(clk_route.out_sel==FSPICLK_OUT_IDX && !clk_route.oen_sel && !clk_route.out_inv_sel);
        rises++;
    }
    drive=on;
}
static void probex_pal_irq_unlock(unsigned key){
    assert(locked && key==42 && !drive && rises==2 && data);locked=false;narrow++;
}
static bool esp_fast_gpio_get(int pin){
    assert(pin==ESP_PIN_TCK && !drive && !enabled && spi.cmd.usr);
    assert(active.user.usr_miso && !active.user.usr_command);
    probes++;assert(probes<=8);return miss_clock || probes<3;
}
static int gpio_output_disable(int pin){assert((pin==6||pin==7) && irq_level==2);glitches++;return 0;}
static int gpio_ll_get_in_signal_connected_io(gpio_dev_t *hw,int signal){assert(hw==&GPIO);return routes[signal];}
static int pcnt_ll_get_count(int group,int index){assert(!group&&index==2);direct_reads++;return count;}
static int pcnt_unit_get_count(int unit,int *v){assert(!unit && irq_level==2);driver_reads++;*v=count;return ESP_OK;}
static void spi_ll_set_command_bitlen(spi_dev_t *hw,int bits){hw->user2.usr_command_bitlen=bits-1;}
static void spi_ll_set_command(spi_dev_t *hw,unsigned val,int bits,bool lsb){
    assert(!lsb&&val==1&&bits==1);hw->user2.usr_command_value=0x80;
}
static void transfer(void){
    unsigned n=active.user.usr_command?active.user2.usr_command_bitlen+1:0;
    unsigned cmd=__builtin_bswap16(active.user2.usr_command_value)>>(16-n);
    unsigned rx=active.user.usr_miso?active.ms_dlen.val+1:0;
    assert(active.user.sio);
    /* USER2 and lengths are staged for the next transaction. Clearing
     * MISO before the current USR completes breaks C6 FIFO capture. */
    if(rx)assert(spi.user.usr_miso);
    assert(!locked && clk_route.out_sel==FSPICLK_OUT_IDX && !clk_route.oen_sel);
    unsigned i=launches++;
    assert(drive==(i==0 && mode==5 && s_rvswd_narrow));
    if(launches==cancel_after)pending=true;
    if(mode<=2){ /* packed, TAP shift with exit, TAP without buffers */
        unsigned out=mode==0?(pairs[i/4]>>(2*(i%4)))&3:mode==1?
              ((tdi[i/8]>>(i%8))&1)|(2*(i+1==stage)):0;
        assert(enabled && n==2 && rx==1 && !active.user.usr_addr && !active.user.usr_mosi);
        assert(cmd==((!(out&1))<<1|(out>>1)));
        if(!i || cmd!=last_cmd)runs++;
        last_cmd=cmd;
        assert(updates==runs);
        unsigned tdo=(expected[i/8]>>(i%8))&1;
        count=(count+(cmd>>1)+(cmd&1)+tdo+4*(i==bad_count))&16383U;
        spi.data_buf[0].val=tdo?0:0x80; /* deliberately late, opposite FIFO sample */
    }else if(mode==3){
        assert(enabled && !rx && !active.user.usr_addr && n<=1 && cmd==n);
        unsigned m=active.user.usr_mosi?active.ms_dlen.val+1:0;
        assert((m&7)!=1 && m<=512);
        for(unsigned j=0;j<(m+31)/32;j++)assert(spi.data_buf[j].val==UINT32_MAX);
        wake+=n+m;
    }else if(i==0){
        assert(enabled && n==9 && cmd==((header<<1)|__builtin_parity(header)) && rx==3);
    }else if(i==1){
        if(mode==4){ /* write */
            assert(enabled && n==3 && cmd==(2|(word>>31)) && active.user.usr_addr && rx==3);
            assert(active.addr.val==((word<<1)|__builtin_parity(word)));
            spi.data_buf[0].val=(tail<<5)|31;
        }else{
            bool early=mode==6;
            bool special=s_rvswd_narrow&&!early;
            assert(enabled==(!special||!miss_clock) && !active.user.usr_addr && rx==36U+early);
            assert(n==(early?1:special?0:2) && cmd==(!early&&!special));
            uint32_t x=early?((reply>>1)|0x80000000U):reply;
            spi.data_buf[0].val=__builtin_bswap32(x);
            spi.data_buf[1].val=early?((reply<<7)|(tail<<3)|7):((tail<<4)|15);
        }
    }else assert(i==2 && enabled && n==3 && cmd==6 && !rx && !active.user.usr_addr);
}
static unsigned esp_cpu_get_cycle_count(void){
    if(spi.cmd.update && updates!=fail_update){
        /* UPDATE latches APB registers. USR can reuse the latched values. */
        active=spi;updates++;spi.cmd.val=0;
        if(updates==cancel_update)pending=true;
    }
    if(spi.cmd.usr && launches!=fail_at){transfer();spi.cmd.val=0;}
    return now++;
}
"""
source += functions(SPI, "tw_route", "tw_data_enable", "tw_cancelled", "tw_guard_begin", "tw_guard_end",
                    "tw_timed_out", "tw_updated", "tw_apply",
                    "tw_fault", "tw_sync", "tw_trigger", "tw_launch", "tw_wait", "tw_start", "tw_configure")
source += functions(CJ, "cjtag_rate_ok", "cjtag_counter_index", "cjtag_counter_read", "cjtag_spi_ready",
                    "cjtag_pair", "cjtag_scan", "cjtag_gpio_execute", "cjtag_tap_shift")
source += functions(RV, "rvswd_narrow_handoff", "rvswd_wake_spi", "rvswd_frame_spi", "probex_wch_rvswd_run")
source += r"""
static void reset(void){
    assert(masks==restores && irq_level==2 && !s_cj_spi.guarded && !s_rv_spi.guarded);
    masks=restores=0;
    s_cj_spi=s_rv_spi=(esp_twowire_spi_t){.device=1,.reset=&pending,.timeout_cycles=1000,.guard_cycles=200};
    launches=glitches=updates=runs=driver_reads=direct_reads=0;fail_at=cancel_after=999;now=UINT32_MAX-3;
    s_rv_spi.faulted=s_cj_spi.faulted=cancel=stopped=false;spi.cmd.val=0;
    assert(!locked && !drive);probes=0;bad_count=fail_update=cancel_update=999;miss_clock=pending=false;
    clk=data=true;tw_route(ESP_PIN_TCK,FSPICLK_OUT_IDX,false);tw_data_enable(false);
}
int main(void){
    for(int i=0;i<8;i++){
        soc_pcnt_signals[0].units[i/2].channels[i%2].pulse_sig_id_matrix=2*i;
        soc_pcnt_signals[0].units[i/2].channels[i%2].ctl_sig_id_matrix=2*i+1;
    }
    routes[10]=ESP_PIN_TCK;
    assert(cjtag_counter_index()==-1);
    routes[11]=ESP_PIN_TMS;
    assert(cjtag_counter_index()==2);
    routes[0]=ESP_PIN_TCK;routes[1]=ESP_PIN_TMS;
    assert(cjtag_counter_index()==-1);
    for(unsigned h=0;h<=21000000;h+=100000){
        bool good=h==100000||h==500000||h==1000000||h==2000000||h==4000000||
                  h==5000000||h==8000000||h==10000000;
        assert(cjtag_rate_ok(h)==good && wch_rvswd_clock_supported(h)==good);
    }
    for(unsigned j=0;j<sizeof(pairs);j++)pairs[j]=0xe4+29*j;
    for(unsigned j=0;j<20;j++){tdi[j]=j*117;expected[j]=j*41+0x36;}
    for(mode=0;mode<3;mode++)for(stage=1;stage<=151;stage++){
        reset();count=16383;uint8_t got[20]={0};
        if(stage%5==0)s_cj_spi.guard_cycles=0;
        s_cj_counter=(stage&1)?2:-1;
        assert(!mode?cjtag_gpio_execute(pairs,got,stage):
               cjtag_tap_shift(mode==1?tdi:NULL,mode==1?got:NULL,stage,mode==1));
        assert(!enabled&&launches==stage);
        assert(masks==(stage>1 && stage<=64 && stage%5 && (mode==2 || s_cj_counter>=0)));
        unsigned reads=mode==2?0:stage+1;
        assert(direct_reads==((stage&1)?reads:0) && driver_reads==((stage&1)?0:reads));
        if(mode==2)assert(updates==1);
        if(mode!=2)for(unsigned j=0;j<((stage+7)&~7U);j++)
            assert(((got[j/8]>>(j%8))&1)==(j<stage?((expected[j/8]>>(j%8))&1):0));
    }
    reset();mode=0;cancel=true;assert(!cjtag_gpio_execute(pairs,NULL,8)&&!launches&&!enabled&&!masks);
    reset();fail_at=4;assert(!cjtag_gpio_execute(pairs,NULL,8)&&launches==4&&!enabled);
    assert(restores==1 && now-unmasked_at>=800);
    assert(!cjtag_gpio_execute(pairs,NULL,8)&&launches==4&&s_cj_spi.faulted);
    reset();bad_count=3;uint8_t invalid=0;
    assert(!cjtag_gpio_execute(pairs,&invalid,8)&&launches==4&&!enabled&&s_cj_spi.faulted);
    reset();cancel_update=2;
    assert(!cjtag_gpio_execute(pairs,NULL,8)&&launches==1&&updates==2&&!enabled);
    reset();mode=2;cancel_after=5;
    assert(!cjtag_tap_shift(NULL,NULL,8,false)&&launches==5&&updates==1&&!enabled);
    mode=3;
    for(unsigned j=1;j<1060;j++){
        reset();wake=0;assert(!probex_wch_rvswd_run(NULL,j,false,NULL,NULL));
        assert(wake==j && !enabled && launches==(j+511)/512 && !masks);
    }
    uint8_t symbols[52];word=0x95;
    for(mode=4;mode<=6;mode++)for(unsigned i=0;i<512;i++){
        reset();narrow=0;miss_clock=i&2;s_rvswd_half=(i&4)?8:80;s_rvswd_narrow=i&1;header=((i>>1)&254)|(mode==4);
        if(s_rvswd_half==80)s_rv_spi.guard_cycles=0;
        word=word*1664525U+1013904223U;reply=~word;tail=i&(mode==4?7:15);
        const uint32_t *p=mode==4?&word:NULL;
        wch_rvswd_short_symbols(symbols,header,p,mode==6);
        wch_rvswd_capture_t cap={0};
        assert(!probex_wch_rvswd_run(symbols,52,true,p,&cap));
        assert(cap.payload==(mode==4?0:reply) && cap.tail==(tail<<4));
        assert(masks==(s_rvswd_half==8) && restores==masks);
        assert(!enabled && !stopped && launches==3 && narrow==(mode==5&&s_rvswd_narrow));
    }
    for(mode=4;mode<=6;mode++)for(unsigned i=0;i<6;i++){
        reset();s_rvswd_narrow=true;
        if(i<3) cancel_after=i+1; else cancel_update=i-2;
        const uint32_t *p=mode==4?&word:NULL;
        header=0x40|(mode==4);
        wch_rvswd_short_symbols(symbols,header,p,mode==6);
        wch_rvswd_capture_t cap={0x123,0xab};
        assert(probex_wch_rvswd_run(symbols,52,true,p,&cap)==PROBER_STATUS_CANCELLED);
        assert(launches==(i<3?i+1:i-3) && stopped && !enabled && !glitches && cap.payload==0x123 && cap.tail==0xab);
    }
    for(mode=5;mode<=6;mode++)for(unsigned i=0;i<6;i++){
        reset();s_rvswd_narrow=true;
        wch_rvswd_short_symbols(symbols,header,NULL,mode==6);
        if(i<3) fail_at=i; else fail_update=i-3;
        wch_rvswd_capture_t cap={0x123,0xab};
        assert(probex_wch_rvswd_run(symbols,52,true,NULL,&cap)==PROBER_STATUS_IO_FAULT);
        assert(restores==1 && now-unmasked_at>=800);
        assert(launches==i%3 && !drive && !locked && stopped && glitches==2 && !enabled && cap.payload==0x123 && cap.tail==0xab);
    }
    reset();cancel=true;assert(probex_wch_rvswd_run(NULL,99,false,NULL,NULL)==PROBER_STATUS_CANCELLED&&!launches);
    puts("C6 SPI2: PCNT routing and wrap, cJTAG UPDATE reuse, 1-151 bits, RVSWD short frames, wake, narrow, cancel, timeout and no replay passed");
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
