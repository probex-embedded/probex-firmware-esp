#!/usr/bin/env python3
"""Run production DMI, JTAG-DP, raw and PARLIO code against an edge-level TAP."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import functions
from test_c6_phy import BOARD, WIRE, PREFIX

# The virtual target decodes TMS/TDI on physical rising edges, independently
# of the probe's packed buffer. Use asymmetric words to catch shift/off-by-one.
tap = r"""
enum {IDLE, SELECT, CAPTURE, SHIFT, EXIT1, UPDATE};
static unsigned state, shifts, updates, additional, width;
static uint64_t request, response, received;
static bool tdo(unsigned i){return i>=3 && i<3+width && ((response>>(i-3))&1);}
static void edge(void){
 bool tms=data[1];
 switch(state){
 case IDLE: if(!tms){assert(updates==1);assert(!data[0]);additional++;}else state=SELECT;break;
 case SELECT: assert(!tms);state=CAPTURE;break;
 case CAPTURE: assert(!tms);state=SHIFT;break;
 case SHIFT: assert(shifts<width);received|=(uint64_t)data[0]<<shifts++;if(tms)state=EXIT1;break;
 case EXIT1: assert(tms && shifts==width);state=UPDATE;break;
 case UPDATE: assert(!tms);updates++;state=IDLE;break;
 default: assert(0);
 }
 if(pending){if(tdo(edges))pending[rindex/8]|=1U<<(rindex%8);rindex++;}
 edges++;
}
"""
src=PREFIX[:PREFIX.index("static bool tdo(")]+tap+PREFIX[PREFIX.index("static void set("):]
src+='#include "jtag_dmi_backend.h"\n'
src+=r"""
#define s_parlio w
#define ESP_PIN_TDI 0
#define ESP_PIN_TMS 1
#define ESP_PIN_TCK 2
#define ESP_PIN_TDO 3
static bool s_active=true,s_use_parlio=true;
static unsigned s_half_cycles=4,s_clock_hz;
static bool probex_board_jtag_clock_supported(unsigned hz){return hz!=0;}
"""
src+=WIRE
src+=functions(BOARD/"esp_jtag.c","esp_jtag_parlio_execute_raw","jtag_tick_gpio","pack_sym",
    "probex_board_jtag_repeat","probex_board_jtag_execute","esp_jtag_execute","esp_jtag_scan_rti",
    "pack_dr41","probex_board_jtag_scan_dr_41_idle","probex_wire_jtag_dmi_full","probex_wire_jtag_dmi_data",
    "probex_wire_jtag_dmi_status","probex_wire_jtag_dmi_status_word","probex_board_jtag_bind_dmi_stream_backend")
src+="enum {ESP_ARM_JTAG=1}; static int s_link=ESP_ARM_JTAG;\n"
src+=functions(BOARD/"esp_arm.c","pack_ajtag_sym","arm_jtag_dr")
src+=r"""
static void reset(unsigned hz,unsigned bits,uint64_t tx,uint64_t rx){
 w=(esp_parlio_wire_t){.clk=2,.d0=0,.d1=1,.sense=3,.initialized=true};
 for(unsigned i=0;i<WIRE_LENGTHS;i++)w.delim[i]=wire_block_clocks(i)/8;
 gpio=bad_rx=padded_rx=cancel_after_dma=false;pending=NULL;memset(data,0,sizeof data);
 s_clock_hz=hz;width=bits;response=rx;request=tx;state=IDLE;
 received=0;shifts=updates=additional=edges=gpio_edges=dmas=stops=0;
}
static void check(unsigned n,unsigned scans){
 if(edges!=n||dmas!=scans)fprintf(stderr,"width=%u expected %u clocks/%u DMA, got %u/%u\n",width,n,scans,edges,dmas);
 assert(edges==n&&dmas==scans&&state==IDLE&&updates==1&&shifts==width);
 assert(additional==n-width-5&&received==(request&((UINT64_C(1)<<width)-1))&&!data[2]);
}
static void rv(unsigned hz,unsigned idle,unsigned expected,unsigned chunks,uint64_t payload){
 reset(hz,41,payload,UINT64_C(0x1cec637a55b));uint64_t out=0;
 assert(probex_wire_jtag_dmi_full((uint8_t*)&payload,(uint8_t*)&out,idle));
 assert(out==response);check(expected,chunks);assert(additional>=idle);
}
static void arm(unsigned hz,unsigned bp,unsigned idle,unsigned n,unsigned chunks){
 reset(hz,35+bp,UINT64_C(0x7336b5a53),UINT64_C(0x6dcba9872));uint64_t out=0;
 assert(arm_jtag_dr(request,bp,true,idle,&out)&&out==response);check(n,chunks);
 assert(additional>=idle);
}
int main(void){
 /* Every TDI position, including cross-byte pairs and unused bits in byte 5. */
 for(unsigned i=0;i<48;i++)rv(20000000,0,48,1,UINT64_C(1)<<i);
 rv(1000000,0,46,1,0);rv(5000000,7,53,1,UINT64_MAX);
 rv(8000000,0,48,1,UINT64_MAX);assert(!gpio_edges && tx_bytes==48 && expected_rx==6 && rx_capacity==8);
 rv(20000000,1,48,1,2);rv(20000000,2,48,1,1);rv(20000000,3,56,1,5);
 rv(20000000,7,56,1,UINT64_C(0x1e96b5432d5));assert(!gpio_edges && expected_rx==7 && rx_capacity==8);
 rv(20000000,18,64,1,UINT64_MAX);rv(20000000,19,72,1,3);
 rv(20000000,50,96,1,5);rv(20000000,62,112,1,7);
 rv(20000000,194,240,2,0x3f);rv(20000000,210,256,1,0xffffffff);
 rv(20000000,300,346,2,3);
 arm(20000000,0,0,40,1);assert(!gpio_edges && tx_bytes==40 && expected_rx==5 && rx_capacity==8);
 arm(20000000,1,0,48,1);arm(20000000,1,4,48,1);arm(20000000,0,65,112,1);arm(2000000,0,0,40,1);
 /* The same 46-clock RAW sequence at 20 MHz must remain exactly 46. */
 reset(20000000,41,0,0);
 uint8_t raw[12]={0}, out[6];
 pack_sym(raw,0,0,1);pack_sym(raw,43,0,1);pack_sym(raw,44,0,1);
 assert(esp_jtag_execute(raw,out,46));check(46,1);
 assert(!gpio_edges && tx_bytes==48 && expected_rx==6 && !(out[5]&0xc0));
 /* Board registers the SBA word hook, not a speculative write burst.
  * Every request+address bit is inspected by the virtual target. */
 jtag_dmi_stream_backend_t backend;
 assert(probex_board_jtag_bind_dmi_stream_backend(20000000,&backend));
 assert(backend.scan_status_packed_word && !backend.burst);
 uint32_t word=0;
 for(unsigned i=0;i<100;i++){
   if(i==1)word=UINT32_MAX; else if(i)word=word*1664525U+1013904223U;
   for(unsigned status=0;status<4;status++){
     unsigned addr=((i*61U+37U)&127U);
     reset(20000000,41,((uint64_t)addr<<34)|((uint64_t)word<<2)|2U,status);
     assert(backend.scan_status_packed_word((uint8_t*)&word,addr<<2,2)==(4U|status));
     check(48,1);
   }
 }
 /* Failed short capture must not replay the write or return an old ACK. */
 reset(20000000,41,((uint64_t)word<<2)|2U,0);bad_rx=true;
 assert(!backend.scan_status_packed_word((uint8_t*)&word,0,2));
 assert(edges==48&&dmas==1&&updates==1&&stops==1);
 /* Returning the mounted capacity (8) is NOT a successful 6-byte response. */
 reset(20000000,41,((uint64_t)word<<2)|2U,0);padded_rx=true;
 assert(!backend.scan_status_packed_word((uint8_t*)&word,0,2));
 assert(edges==48&&dmas==1&&updates==1&&stops==1&&expected_rx==6&&rx_capacity==8);
 reset(20000000,41,word,0);cancel_after_dma=true;uint64_t in=word,captured=0;
 assert(!probex_wire_jtag_dmi_full((void*)&in,(void*)&captured,300));
 assert(edges==256&&dmas==1&&updates==1);
 puts("C6 RTI: actual TAP; 40/48/56 TCK single DMA; precise EOF and aligned capacity; raw, BYPASS, SBA, cancellation/no replay passed");
}
"""
if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        source=Path(tmp)/"test.c"; binary=Path(tmp)/"test"
        source.write_text(src)
        subprocess.run(["cc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                        "-I",str(BOARD.parents[1]/"components/probex_core/src/jtag"),
                        str(source),"-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True)
