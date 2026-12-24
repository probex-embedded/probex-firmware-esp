#!/usr/bin/env python3
"""Exercise the production C6 wire engines on a virtual set of pins (no IDF or board)."""
from pathlib import Path
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[1] / "main" / "board_esp"

def function(filename, name):
    code = (BOARD / filename).read_text()
    i = code.index(name + "(")
    start = code.rfind("\n", 0, i) + 1
    at = code.index("{",i)
    depth = 1
    for j in range(at+1, len(code)):
        depth += (code[j] == "{") - (code[j] == "}")
        if depth == 0:
            return code[start:j+1] + "\n"
    raise ValueError(name)

PREFIX = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#define ESP_OK 0
#define IRAM_ATTR
/* INSERT_PRODUCTION_WIRE_LAYOUT */
typedef struct { unsigned idle_value; } parlio_transmit_config_t;
typedef struct { unsigned delimiter; } parlio_receive_config_t;
typedef struct {
 int tx,rx,clk,d0,d1,sense; unsigned half,delim[WIRE_LENGTHS]; bool initialized,gpio,faulted;
 uint8_t tx_buf[4096],rx_buf[2048]; _Alignas(4) uint8_t wave[512]; _Alignas(4) uint8_t samples[64]; size_t received;
} esp_parlio_wire_t;
static esp_parlio_wire_t w;
static bool data[3], gpio, bad_rx, padded_rx;
static unsigned edges, gpio_edges, dmas, stops, expected_rx, rx_capacity, tx_bytes;
static const struct {struct {int data_sigs[4];} tx_units[1];}
    soc_parlio_signals[1]={{{{{0,1,2,3}}}}};
static bool cancel_after_dma;
static bool probex_transport_protocol_reset_pending(void){return cancel_after_dma && dmas;}
static uint8_t *pending; static unsigned rindex;
static bool tdo(unsigned i) { return ((i*7919U)^(i>>3)) & 4; }
static void edge(void) {
    unsigned s=(w.tx_buf[edges/4]>>(2*(edges%4)))&3;
    assert(s==(unsigned)(data[0] | (data[1]<<1)));
    if(pending) {
        if (tdo(edges)) pending[rindex/8] |= 1U<<(rindex%8);
        rindex++;
    }
    edges++;
}
static void set(unsigned pin,bool val) {
    bool prev=data[pin]; data[pin]=val;
    if(pin==2 && !prev && val) { if(gpio) gpio_edges++; edge(); }
}
static void esp_fast_gpio_set(int p,bool b){if(gpio) set(p,b);else if(p==2) assert(!b);}
static void gpio_output_enable(int p){if(p==2){assert(!data[p]);gpio=true;}}
static void esp_rom_gpio_connect_out_signal(int p,int sig,bool a,bool b){
    assert(p==sig && !a && !b); if(p==2){assert(!data[p]);gpio=false;}
}
static void esp_delay_cycles(int n){(void)n;}
static bool esp_fast_gpio_get(int p){assert(p==3&&data[2]);return tdo(edges-1);}
static int parlio_rx_unit_receive(int u,uint8_t *rx,size_t size,parlio_receive_config_t *c){
    (void)u; assert(!pending && c->delimiter && size==((c->delimiter+3U)&~3U) &&
                    size<=sizeof(w.samples) && ((uintptr_t)rx&3U)==0);
    pending=rx;expected_rx=c->delimiter;rx_capacity=size;
    memset(rx,0,expected_rx);memset(rx+expected_rx,0xa5,size-expected_rx);rindex=0;return 0;
}
static int parlio_rx_soft_delimiter_start_stop(int u,int d,bool start){
    (void)u; (void)d; if(!start)pending=NULL;return 0;
}
/* RX-only clock pulses sample ones to make missing final-byte masks visible. */
static void wire_finish_rx_byte(unsigned bits){
    assert(pending && !data[2] && bits && bits<8 && rindex+bits==8*expected_rx);
    for(unsigned i=0;i<bits;i++,rindex++)pending[rindex/8]|=1U<<(rindex%8);
}
static int parlio_tx_unit_transmit(int u,uint8_t *b,size_t bits,const parlio_transmit_config_t *c){
    (void)u;assert(!gpio && !(bits%32) && bits && bits/8<=512);
    tx_bytes=bits/8;
    if(pending) assert(tx_bytes==expected_rx*8U);
    unsigned pad=0;
    dmas++;for(size_t i=0;i<bits/8;i++){
        if(!b[i]){set(2,false);pad++;continue;}
        unsigned lo=b[i]&15,hi=b[i]>>4;assert(!pad && !(lo&4) && hi==(lo|4));
        set(2,false);set(0,lo&1);set(1,lo&2);set(2,true);
    }assert(pad<8);set(2,!!(c->idle_value&4));return 0;
}
static int parlio_tx_unit_wait_all_done(int u,int timeout){(void)u;assert(timeout>0);return 0;}
static int parlio_rx_unit_wait_all_done(int u,int timeout){
    (void)u;(void)timeout;assert(pending && rindex==8U*expected_rx);
    w.received=padded_rx?rx_capacity:expected_rx-bad_rx;return 0;
}
static void esp_parlio_wire_deinit(esp_parlio_wire_t *p){p->faulted=true;stops++;}
"""
wire_header=(BOARD/"esp_parlio_wire.h").read_text()
PREFIX=PREFIX.replace("/* INSERT_PRODUCTION_WIRE_LAYOUT */",
                      wire_header[wire_header.index("#define ESP_PARLIO_MAX_BYTES"):wire_header.index("typedef struct")])
WIRE = "".join(function("esp_parlio_wire.h", name) for name in
               ("wire_select_gpio", "wire_prepare_wave", "wire_dma_block", "esp_parlio_wire_xfer"))

WCH = r"""
#define WCH_RMT_RES_HZ 80000000U
#define WCH_SDI_HEADER_SLOTS 9
#define WCH_SDI_FRAME_SLOTS 41
#define PROBER_STATUS_OK 0
#define PROBER_STATUS_TIMEOUT 1
#define PROBER_STATUS_IO_FAULT 2
#define PROBER_STATUS_CANCELLED 3
#define WCH_SDI 0
#define pdTRUE 1
#define pdMS_TO_TICKS(n) (n)
typedef int probex_status_t;
typedef struct {uint16_t duration0:15; uint16_t level0:1;
                uint16_t duration1:15; uint16_t level1:1;} rmt_symbol_word_t;
typedef struct {unsigned signal_range_min_ns,signal_range_max_ns;} rmt_receive_config_t;
typedef struct {struct {unsigned eot_level;} flags;} rmt_transmit_config_t;
static unsigned esp_ceil_div_u32(unsigned a,unsigned b){return a/b+(a%b!=0);}
 /* SDI_TIMING */
static unsigned rate,s_rmt_rx_count,hdr,reset_pulses;
static const uint32_t answer=0x53c879a1;
static bool lead,lose,armed,slow;
static int s_rmt_rx_sem,s_rmt_tx,s_rmt_rx,s_rmt_copy_enc;

static rmt_symbol_word_t s_rmt_rx_syms[48],s_rmt_tx_syms[42];
static bool wch_active(int w){(void)w;return true;}
static void wch_stop(int w){(void)w;}
static int xSemaphoreTake(int sem,int delay){(void)sem;(void)delay;return 1;}
static int rmt_receive(int h,void *b,size_t n,rmt_receive_config_t *cfg){
 (void)h;(void)b;(void)n;armed=true;
 assert(cfg->signal_range_max_ns>=40000);
 assert((uint64_t)cfg->signal_range_max_ns*s_sdi.resolution_hz/1000000000<=32767);
 return 0;
}
static int rmt_tx_wait_all_done(int h,int n){(void)h;(void)n;return 0;}
static int rmt_transmit(int h,int enc, const rmt_symbol_word_t *tx,size_t bytes,const rmt_transmit_config_t *cfg){
 (void)h;(void)enc;assert(cfg->flags.eot_level==0);size_t n=bytes/sizeof(tx[0]);
 const uint64_t res=s_sdi.resolution_hz;
 if(n==2){assert(tx[0].level0&&tx[0].level1&&!tx[1].level0&&!tx[1].level1);
   uint64_t low=(uint64_t)(tx[0].duration0+tx[0].duration1)*rate;
   uint64_t high=(uint64_t)(tx[1].duration0+tx[1].duration1)*rate;
   assert(low>=512*res && low<512*res+2*rate);
   assert(high>=36*res && high<36*res+2*rate);
   reset_pulses++;return 0;}
 assert(n==hdr+32);
 unsigned halves=0;memset(s_rmt_rx_syms,0,sizeof(s_rmt_rx_syms));
 #define APPEND(v,t) do {unsigned j=halves++; if(j&1){s_rmt_rx_syms[j/2].level1=(v);s_rmt_rx_syms[j/2].duration1=(t);}else{s_rmt_rx_syms[j/2].level0=(v);s_rmt_rx_syms[j/2].duration0=(t);}}while(0)
 if(lead)APPEND(1,20);
 uint64_t elapsed=0;
 uint64_t header=hdr==1?0:0x100U|(37U<<1)|!armed;
 uint64_t expected=(header<<32)|(armed?UINT32_MAX:answer);
 for(size_t i=0;i<n;i++){
   assert(tx[i].level0 && !tx[i].level1);
   unsigned len=tx[i].duration0;
   unsigned slot=len+tx[i].duration1;
   bool short_p=(expected>>(n-i-1))&1;
   uint64_t nominal=short_p?9*res:56*res;
   assert(8ULL*rate*len>=nominal && 8ULL*rate*len<nominal+8*rate);
   elapsed+=slot;
   if(i+1<n){
     uint64_t ideal=(i+1)*12*res;
     assert(elapsed*rate>=ideal && elapsed*rate<ideal+rate);
   }else assert(tx[i].duration1*rate>=20*res);
   if(armed && i>=hdr && !(answer>>(31-(i-hdr))&1))len=s_sdi.long_low;
   if(slow)len+=s_sdi.threshold-s_sdi.short_low;
   assert(slot>len);
   if(lose && i==hdr) continue;
   APPEND(0,len); APPEND(1,slot-len);
 }
 s_rmt_rx_count=(halves+1)/2;armed=false;return 0;
}
"""
TEST = r"""
int main(void){
 w=(esp_parlio_wire_t){.clk=2,.d0=0,.d1=1,.sense=3,.initialized=true};
 for(unsigned i=0;i<WIRE_LENGTHS;i++)w.delim[i]=wire_block_clocks(i)/8;
 for(unsigned i=0;i<4096;i++) w.tx_buf[i]=(uint8_t)(i*181+37);
 for(unsigned n=1;n<=16384;n+=(n<1040?1:89)){
  for(int read=0;read<2;read++){
   edges=gpio_edges=dmas=0; memset(w.rx_buf,0xff,sizeof w.rx_buf);
   assert(esp_parlio_wire_xfer(&w,n,read,0) && !data[2] && edges==n && !pending);
   if(n==1)assert(!dmas && gpio_edges==1);
   if(n>=2)assert(dmas && gpio_edges<=1 && (!gpio_edges || n%8U==1));
   if(n>=2 && n<=128)assert(dmas==1 && !gpio_edges && tx_bytes==((n+7U)&~7U));
   if(n==520)assert(dmas==2 && !gpio_edges && tx_bytes==8);
   if(read && n%8U)assert(!(w.rx_buf[n/8U]>>(n%8U)));
   if(read && (n+7U)/8U<sizeof w.rx_buf)assert(w.rx_buf[(n+7U)/8U]==0xff);
   if(read && (n==40||n==48||n==56||n==64))
     assert(dmas==1 && expected_rx==n/8U && rx_capacity==8 && tx_bytes==n);
   if(read)for(unsigned i=0;i<n;++i)assert(((w.rx_buf[i/8]>>(i%8))&1)==tdo(i));
  }
 }
 edges=gpio_edges=dmas=0;
 assert(esp_parlio_wire_xfer(&w,16384,true,0) && edges==16384 && !gpio_edges && dmas==32);
 cancel_after_dma=true;edges=dmas=0;assert(!esp_parlio_wire_xfer(&w,513,false,0) && edges==512 && dmas==1);cancel_after_dma=false;
 bad_rx=true;edges=0;assert(!esp_parlio_wire_xfer(&w,40,true,0) && edges==40 && stops==1);
 for(unsigned f=0;f<12;f++){
  rate=f==0?100000U:f==1?500000U:(f-1)*1000000U;
  sdi_set_timing(rate);
  assert(s_sdi.resolution_hz==(rate<1000000?rate*80:80000000));
  assert(probex_wch_sdi_reset()==0);
  for(unsigned by=0;by<=1;by++)for(unsigned l=0;l<2;l++){
   hdr=by?1:9;lead=l;uint32_t v=0;
   assert(!sdi_exchange_rmt(37,answer,NULL,by));
   assert(!sdi_exchange_rmt(37,0,&v,by)&&v==answer);
   slow=true;v=123;
   assert(sdi_exchange_rmt(37,0,&v,by)==PROBER_STATUS_IO_FAULT && v==123);
   slow=false;
  }
 }
 assert(reset_pulses==12);
 lose=true;uint32_t v=123;assert(sdi_exchange_rmt(0,0,&v,true)!=0 && v==123);
 puts("C6 PHY: JTAG exact edges, GPIO/DMA transitions, RX failure, SDI reset, fractional slots and RX at all 12 rates passed");
}
"""
if __name__ == "__main__":
    wch = "esp_wch.c"
    code = (BOARD / wch).read_text()
    timing = code[code.index("enum { SDI_PULL_LOW"):code.index("static bool s_rmt_active")]
    WCH = WCH.replace("/* SDI_TIMING */", timing)
    unit = (PREFIX + WIRE +
            WCH + function(wch,"sdi_host_bit") + function(wch,"sdi_exchange_rmt") +
            function(wch,"probex_wch_sdi_reset") + TEST)
    with tempfile.TemporaryDirectory() as directory:
        root=Path(directory); source=root/"mock.c"; source.write_text(unit)
        subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror",str(source),"-o",str(root/"mock")],check=True)
        subprocess.run([str(root/"mock")],check=True)
