#!/usr/bin/env python3
"""Build the actual C6 board sources with a fake wire/IDF; no target needed."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "main/board_esp"
CORE = ROOT / "components/probex_core/src/target"

# Only the hardware boundary is mocked; include production C files as-is.
MOCK = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#define IRAM_ATTR
#define PROBER_DEBUG_RAMFUNC
static uint32_t probex_pal_cycles32_now(void){static uint32_t cycles;return ++cycles;}
#define ESP_PIN_DATA_NOE (-1)
enum { ESP_PIN_TCK=6, ESP_PIN_TMS=7, ESP_PIN_TDI=18, ESP_PIN_TDO=2,
 SPI2_HOST=2, SPI_DMA_CH_AUTO=1, SPI_DMA_DISABLED=0, SPICOMMON_BUSFLAG_MASTER=1, ESP_OK=0, portMAX_DELAY=1000,
 SPI_DEVICE_3WIRE=1,SPI_DEVICE_HALFDUPLEX=2,SPI_DEVICE_TXBIT_LSBFIRST=4,SPI_DEVICE_RXBIT_LSBFIRST=8,
 SPI_DEVICE_NO_DUMMY=16,SPI_TRANS_USE_TXDATA=1,SPI_TRANS_USE_RXDATA=2,SPI_TRANS_VARIABLE_CMD=4,
 SPI_TRANS_VARIABLE_ADDR=8,SPI_TRANS_VARIABLE_DUMMY=16,SPI_TRANS_MULTILINE_ADDR=32,SPI_TRANS_MODE_DIO=64,
 PARLIO_SAMPLE_EDGE_POS=1,PARLIO_SHIFT_EDGE_NEG=1, ESP_PARLIO_MAX_BYTES=1024,
 PROBEX_PIN_JTAG,PROBEX_PIN_SWD,PROBEX_PIN_SPI,PROBEX_SWD_MIN_HZ=100000, PROBER_STATUS_OK=0,PROBER_STATUS_INVALID_ARGUMENT=1,
 PROBER_STATUS_IO_FAULT=2,PROBER_STATUS_RESOURCE_CONFLICT=3,PROBER_STATUS_NOT_CONFIGURED=4,
 PROBER_STATUS_UNAVAILABLE=5,PROBEX_SPI_MIN_HZ=50000,PROBEX_SPI_MAX_HZ=80000000,PROBER_MAX_WIRE_PAYLOAD=4092,PROBEX_SPI_MAX_DUMMY_UNITS=4
};
typedef int esp_err_t;
typedef int probex_status_t;
#define CONFIG_XTAL_FREQ 40
typedef enum {SPI_CLK_SRC_PLL_F80M=1, SPI_CLK_SRC_XTAL=2} spi_clock_source_t;
typedef struct { int mode,clock_speed_hz,spics_io_num,queue_size,flags,command_bits,address_bits,dummy_bits; spi_clock_source_t clock_source; } spi_device_interface_config_t;
typedef spi_device_interface_config_t* spi_device_handle_t;
typedef struct { int mosi_io_num,miso_io_num,sclk_io_num,quadwp_io_num,quadhd_io_num,max_transfer_sz,flags; } spi_bus_config_t;
typedef struct { size_t length,rxlength; unsigned flags; uint16_t cmd; uint64_t addr;
 union { const void* tx_buffer; uint8_t tx_data[4]; };
 union { void* rx_buffer; uint8_t rx_data[4]; };
} spi_transaction_t;
typedef struct { spi_transaction_t base; uint8_t command_bits,address_bits,dummy_bits; } spi_transaction_ext_t;
typedef struct { int command,address_lanes,data_lanes,address_len,dummy_clocks; uint32_t address; } probex_spi_phases_t;
typedef struct { unsigned char tx_buf[1024],rx_buf[1024]; } esp_parlio_wire_t;
static int clocks, jframes, fail_at=-1, jbits, jidle, transferred, phase_count, fail_phase=-1;
static bool cs_high, cancel, swclk_idle_high;
static unsigned dummy;
enum { MAX_PHASES=256 };
static uint64_t requests[8], responses[8], phase_data[MAX_PHASES], mosi[MAX_PHASES];
static int phase_len[MAX_PHASES], swd_transfers, cancel_after=-1;
static bool phase_drive[MAX_PHASES];
static spi_device_interface_config_t devs[4], *last_dev; static int dev_count;
bool probex_swd_rate_supported(uint32_t);
#define esp_rate_supported_20m(x) (true)
#define probex_pin_require(x) 0
#define probex_board_voltage_matched_for_debug() true
#define probex_transport_protocol_reset_pending() cancel
#define probex_pal_cycles_hz() 160000000u
#define esp_ceil_div_u32(n,d) (((n)+(d)-1)/(d))
#define esp_fast_gpio_setup_input(...) ((void)0)
#define esp_fast_gpio_setup_bidir(...) ((void)0)
#define esp_fast_gpio_output(...) ((void)0)
#define esp_fast_gpio_get(...) false
#define esp_delay_cycles(...) ((void)0)
#define probex_pal_irq_lock() 0
#define probex_pal_irq_unlock(...) ((void)0)
static int dma_mode = -1, lock_count, lock_error, freq_error_khz;
#define spi_bus_initialize(host,bus,mode) ((dma_mode=(mode)),ESP_OK)
#define spi_bus_free(...) ESP_OK
#define spi_device_acquire_bus(...) (lock_error ? -1 : (++lock_count,ESP_OK))
#define spi_device_release_bus(...) ((void)--lock_count)
#define spi_bus_remove_device(...) ESP_OK
#define esp_parlio_wire_deinit(...) ((void)0)
#define esp_parlio_wire_init(...) true
static void esp_fast_gpio_set(int pin,bool val){if(pin==ESP_PIN_TDI)cs_high=val;}
static uint32_t probex_load_le32(const void* p){uint32_t v;memcpy(&v,p,4);return v;}
static void probex_store_le32(void* p,uint32_t v){memcpy(p,&v,4);}
static int spi_bus_add_device(int host,const spi_device_interface_config_t* cfg,spi_device_handle_t* ptr){
 devs[dev_count]=*cfg; *ptr=&devs[dev_count++]; return ESP_OK;
}
static int spi_device_get_actual_freq(spi_device_handle_t dev,int* out){*out=dev->clock_speed_hz/1000+freq_error_khz;return ESP_OK;}
static int spi_device_polling_transmit(spi_device_handle_t dev,spi_transaction_t* t){
 last_dev=dev;
 if (!(dev->flags&SPI_DEVICE_3WIRE)){
   /* Reject transactions just as IDF does. Don't let a wrong duplex path pass the mock. */
   if ((dev->flags&SPI_DEVICE_HALFDUPLEX) && t->rx_buffer && !t->rxlength) return -1;
   if (!(dev->flags&SPI_DEVICE_HALFDUPLEX) && (t->flags&SPI_TRANS_MODE_DIO)) return -1;
   if (t->tx_buffer&&t->rx_buffer) {assert(!(dev->flags&SPI_DEVICE_HALFDUPLEX));assert(t->length==t->rxlength);
     memcpy(t->rx_buffer,t->tx_buffer,t->rxlength/8);}
   dummy=t->flags&SPI_TRANS_VARIABLE_DUMMY ? ((spi_transaction_ext_t*)t)->dummy_bits : 0;
   transferred+=(int)((dev->flags&SPI_DEVICE_HALFDUPLEX)?t->length+t->rxlength:t->length);
   return phase_count++==fail_phase?-1:0;
 }
 /* Log logical wire phases separately from IDF submissions. A command can
  * precede RX on C6, but a MOSI data phase cannot. */
 assert(dev->flags==(SPI_DEVICE_3WIRE|SPI_DEVICE_HALFDUPLEX|SPI_DEVICE_NO_DUMMY|
                     SPI_DEVICE_TXBIT_LSBFIRST|SPI_DEVICE_RXBIT_LSBFIRST));
 assert(dev->mode==(swclk_idle_high?3:0) && dev->spics_io_num==-1 && !dev->command_bits && !dev->address_bits && !dev->dummy_bits);
 assert(lock_count==1 && dma_mode==SPI_DMA_DISABLED && !cancel);
 if(swd_transfers++==fail_phase) return -1;
 if(swd_transfers==cancel_after) cancel=true;
 bool reading=t->rxlength>0;
 const void* tx=t->flags&SPI_TRANS_USE_TXDATA?t->tx_data:t->tx_buffer;
 void* rx=t->flags&SPI_TRANS_USE_RXDATA?t->rx_data:t->rx_buffer;
 assert(phase_count<MAX_PHASES);
 if(reading){
   assert(!t->length && !tx && rx);
   if(t->flags&SPI_TRANS_VARIABLE_CMD){
     int cmd_len=((spi_transaction_ext_t*)t)->command_bits;
     assert(t->flags==(SPI_TRANS_VARIABLE_CMD|SPI_TRANS_USE_RXDATA));
     assert((cmd_len==8||cmd_len==9||cmd_len==10)&&(t->rxlength==4||t->rxlength==5));
     phase_len[phase_count]=cmd_len;
     phase_drive[phase_count]=true;
     mosi[phase_count++]=t->cmd;
     assert(phase_count<MAX_PHASES);
   }else assert(!(t->flags&~SPI_TRANS_USE_RXDATA));
 }else assert(!rx);
 int i=phase_count++;
 phase_drive[i]=!reading;
 phase_len[i]=reading?t->rxlength:t->length;
 if(reading){memcpy(rx,&phase_data[i],(t->rxlength+7)/8);}
 else {assert((t->length&7)!=1);mosi[i]=0; if(tx)memcpy(&mosi[i],tx,(t->length+7)/8);
   if(t->flags&SPI_TRANS_VARIABLE_CMD){assert(((spi_transaction_ext_t*)t)->command_bits==1);
     mosi[i]=mosi[i]*2+t->cmd;phase_len[i]++;}}
 return 0;
}
#define spi_device_transmit spi_device_polling_transmit
static bool esp_parlio_wire_xfer(esp_parlio_wire_t* port,size_t n,bool capture,unsigned idle){
 int j=jframes++;assert(j<8&&capture&&n==5+jbits+jidle);if(j==fail_at)return false;
 uint64_t req=0;for(unsigned i=0;i<n;i++){
 unsigned sym=(port->tx_buf[i/4]>>(2*(i%4)))&3;
 assert((sym>>1)==(i==0||i==(unsigned)(jbits+2)||i==(unsigned)(jbits+3)));
 if(i>=3&&i<3+jbits)req|=(uint64_t)(sym&1)<<(i-3);
 } requests[j]=req;
 uint64_t raw=responses[j]<<3;memset(port->rx_buf,0,(n+7)/8);memcpy(port->rx_buf,&raw,6);
 return true;
}
"""

CASES = r"""
/* This suite isolates ARM packet packing; the session test uses real esp_jtag.c. */
static esp_parlio_wire_t physical;
static bool probex_board_debug_pins_acquire(uint32_t hz){(void)hz;return true;}
static bool esp_jtag_select_gpio(void){return true;}
static void esp_jtag_release(void){}
static bool esp_jtag_execute(const uint8_t *buf,uint8_t *out,size_t n){
 memcpy(physical.tx_buf,buf,(n+3)/4);
 if(!esp_parlio_wire_xfer(&physical,n,out!=NULL,0))return false;
 if(out)memcpy(out,physical.rx_buf,(n+7)/8);
 return true;
}
static bool esp_jtag_scan_rti(const uint8_t *frame,uint8_t *out,unsigned n,uint32_t min_idle){
 uint8_t padded[64]={0}, raw[32]={0}; memcpy(padded,frame,(n+3)/4);
 if(!esp_jtag_execute(padded,raw,n+min_idle))return false;
 memcpy(out,raw,(n+7)/8);return true;
}
/* Record the GPIO fallback at each SWCLK rising edge. */
static uint64_t gpio_in, gpio_oe, gpio_out;
static unsigned gpio_bits;
static bool gpio_level, gpio_drive;
static void swd_gpio_set(int pin,bool high){
 if(pin==ESP_PIN_TMS)gpio_level=high;
 if(pin==ESP_PIN_TCK && high){
   assert(gpio_bits<64);
   gpio_oe|=(uint64_t)gpio_drive<<gpio_bits;
   gpio_out|=(uint64_t)(gpio_drive && gpio_level)<<gpio_bits++;
 }
}
#undef esp_fast_gpio_output
#undef esp_fast_gpio_get
#define esp_fast_gpio_output(pin,en) do{if((pin)==ESP_PIN_TMS)gpio_drive=(en);}while(0)
#define esp_fast_gpio_get(pin) ((pin)==ESP_PIN_TCK ? swclk_idle_high : ((gpio_in>>gpio_bits)&1U))
#define esp_fast_gpio_set swd_gpio_set
#if CONFIG_PROBEX_SWD_SPI_FAST
/* The mock only advances the hardware when the deadline is sampled.
 * Route the resulting FIFO image through the same wire assertions. */
typedef union { uint32_t val; struct { unsigned update:1,usr:1; }; } spi_cmd_reg_t;
typedef union { uint32_t val; struct { unsigned sio:1,usr_command:1,usr_mosi:1,usr_miso:1; }; } spi_user_reg_t;
typedef union { uint32_t val; struct { unsigned usr_command_bitlen:4,usr_command_value:16,mst_rempty_err_end_en:1; }; } spi_user2_reg_t;
typedef struct {
 volatile spi_cmd_reg_t cmd;
 spi_user_reg_t user;
 spi_user2_reg_t user2;
 struct {uint32_t val;} ms_dlen;
 struct {uint32_t buf;} data_buf[2];
} spi_dev_t;
static spi_dev_t mock_spi;
#define SPI_LL_GET_HW(host) (&mock_spi)
static bool stuck, update_stuck;
static uint32_t esp_cpu_get_cycle_count(void){
 static uint32_t ticks;
 ticks+=400000;
 if(mock_spi.cmd.update && !update_stuck) mock_spi.cmd.val=0;
 if(mock_spi.cmd.usr && !stuck){
   unsigned bits=mock_spi.ms_dlen.val+1;
   assert(mock_spi.user.sio && (mock_spi.user.usr_mosi != mock_spi.user.usr_miso) && bits<=64);
   spi_transaction_ext_t t={0};
   if(mock_spi.user.usr_command){
     assert(mock_spi.user.usr_miso);
     t.command_bits=mock_spi.user2.usr_command_bitlen+1;
     t.base.flags=SPI_TRANS_VARIABLE_CMD|SPI_TRANS_USE_RXDATA;
     t.base.cmd=mock_spi.user2.usr_command_value;
     t.base.rxlength=bits;
   }else if(mock_spi.user.usr_miso){
     t.base.rx_buffer=mock_spi.data_buf;
     t.base.rxlength=bits;
   }else{
     t.base.tx_buffer=mock_spi.data_buf;
     t.base.length=bits;
   }
   stuck=spi_device_polling_transmit(&devs[dev_count-1],&t.base)!=ESP_OK;
   if(mock_spi.user.usr_command)memcpy(mock_spi.data_buf,t.base.rx_data,4);
   if(!stuck)mock_spi.cmd.val=0;
 }
 return ticks;
}
#endif
#if CONFIG_PROBEX_SWD_DEDIC_WRITE
/* Model only the handoff and assembly entry points. All SPI phases below
 * still pass through the actual board code, including fallback writes. */
static struct {unsigned clk,data,input,output_bit;} s_dedic={4,8,1,3};
static bool allow_dedic, write_result;
static unsigned starts, finishes, writes;
static const uint8_t *expected_source;
static void swd_dedic_prepare(unsigned hz,bool high){allow_dedic=false;}
static void swd_dedic_release(void){}
static bool swd_dedic_begin(void){starts++;return allow_dedic;}
static void swd_dedic_end(void){finishes++;}
static bool swd_dedic_read_burst(unsigned c,unsigned d,unsigned in,uint8_t *p,unsigned words){
 assert(c==4 && d==8 && in==1 && p && words==1);
 *p=42;
 return write_result;
}
static unsigned dap_header,dap_ack;
static bool swd_dedic_dap_read(unsigned c,unsigned d,unsigned in,uint32_t *v,
                               unsigned header,unsigned out,uint8_t *ack){
 assert(c==4&&d==8&&in==1&&out==3&&header==dap_header);
 *ack=dap_ack;
 if(write_result)*v=0x12345678;
 return write_result;
}
static bool swd_dedic_write_burst(unsigned c,unsigned d,unsigned in,const uint8_t *p,
                                   unsigned words,unsigned out){
 assert(c==4&&d==8&&in==1&&out==3&&p==expected_source&&words==5);
 writes++;return write_result;
}
#endif
#include "esp_arm.c"
#undef esp_fast_gpio_set
#undef esp_fast_gpio_output
#undef esp_fast_gpio_get
#define esp_fast_gpio_output(...) ((void)0)
#define esp_fast_gpio_get(...) false
#include "esp_spi.c"

enum { request_transfers=2-CONFIG_PROBEX_SWD_COMBINE_REQUEST_ACK };
static void reset_swd(uint8_t ack){
#if CONFIG_PROBEX_SWD_SPI_FAST
 mock_spi.cmd.val=0;stuck=update_stuck=s_swd_spi_fault=false;
#endif
 phase_count=swd_transfers=0;fail_phase=cancel_after=-1;cancel=false;
 memset(phase_data,0,sizeof phase_data);
 phase_data[1]=ack;
}
static uint64_t with_parity(uint32_t value){
 return value|((uint64_t)__builtin_parity(value)<<32);
}
/* Model SPI2's wire samples, not the GPIO turnaround used by the common
 * packet decoder. Byte 0 ends with D0 and the second RX starts at D1. */
static void spi_reply(unsigned pos,uint8_t ack,uint32_t word){
 phase_data[pos]=ack|((word&1U)<<3);
 phase_data[pos+1]=with_parity(word)>>1;
}
static void check_packets(void){
 static const uint8_t headers[]={
   0x81,0xa3,0xa5,0x87,0xa9,0x8b,0x8d,0xaf,0xb1,0x93,0x95,0xb7,0x99,0xbb,0xbd,0x9f
 };
 for(unsigned req=0;req<32;req++)for(unsigned lead=0;lead<2;lead++)
 for(unsigned ack=0;ack<8;ack++)for(unsigned turn=0;turn<2;turn++){
   bool read=req&2, orun=req&16, valid=ack==1||ack==2||ack==4;
   uint32_t initial=0x8421f013U^turn, incoming=0xd3c17e86U^turn, value=initial;
   uint8_t a=0xff;
   reset_swd(ack);
   spi_reply(1,ack,incoming);
   phase_data[1]|=0xe0|(turn?0x10:0);
   phase_data[2]|=(uint64_t)turn<<32|(uint64_t)!turn<<33;
   assert(swd_wire_packet(4,req,&value,&a,2,lead)&&a==ack);
   assert(phase_len[0]==8+lead&&phase_drive[0]&&mosi[0]==(headers[req&15]<<lead));
   assert(phase_len[1]==(read?4:5)&&!phase_drive[1]);
   assert(value==((read&&ack==1)?incoming:initial));
   assert(phase_count==(read&&valid?4:3));
   assert(swd_transfers==request_transfers+phase_count-2);
   if(!valid){
     assert(!phase_drive[2]&&phase_len[2]==(read?34:33));
   }else if(read){
     assert(!phase_drive[2]&&phase_len[2]==(ack==1||orun?34:1));
     assert(phase_drive[3]&&phase_len[3]==(ack==1?2:8)&&!mosi[3]);
   }else{
     assert(phase_drive[2]&&phase_len[2]==(ack==1||orun?35:8));
     assert(mosi[2]==(ack==1||orun?with_parity(initial):0));
   }
 }
}
static void check_swd_errors(void){
 uint8_t a;uint32_t v=0;
 /* Recorded 38-bit DPIDR response on the RP2350, including parity. */
 reset_swd(0);phase_data[1]=9;phase_data[2]=UINT64_C(0x3a6009a3b);
 assert(probex_swd_exchange(2,&v,&a)&&a==1&&v==0x4c013477);
 /* Raw SWJ input is not a packet continuation. */
 uint64_t raw=0;
 reset_swd(0);phase_data[0]=UINT64_C(0x3a6009a3b9);
 assert(probex_swd_sequence(38,false,0,&raw)&&raw==phase_data[0]);
 v=0;
 reset_swd(1);phase_data[2]=1;
 assert(!probex_swd_exchange(0xf,&v,&a)&&!v&&a==1);
 assert(phase_count==4&&phase_drive[3]&&phase_len[3]==8&&!mosi[3]);
 reset_swd(1);cancel=true;
 assert(!probex_swd_exchange(0xf,&v,&a)&&a==SWD_NO_ACK&&!swd_transfers);
 for(int read=0;read<=1;read++){
   unsigned req=read?0xf:0xd;
   for(int pos=0;pos<request_transfers+1+read;pos++){
     reset_swd(1);fail_phase=pos;
     assert(!probex_swd_exchange(req,&v,&a)&&swd_transfers==pos+1);
     assert(a==(pos<request_transfers?SWD_NO_ACK:SWD_ACK_OK));
   }
   reset_swd(1);cancel_after=request_transfers;
   assert(!probex_swd_exchange(req,&v,&a)&&swd_transfers==request_transfers&&phase_count==2);
 }
 /* Retry only WAIT. A leading idle is sent exactly once. */
 reset_swd(2);spi_reply(5,1,0x2ba01477);
 assert(swd_wire_packet_retry(4,2,&v,&a,2,true)&&a==1&&v==0x2ba01477);
 assert(phase_count==8&&phase_len[0]==9&&mosi[0]==0x14a&&phase_len[4]==8&&mosi[4]==0xa5);
 reset_swd(2);for(unsigned i=0;i<SWD_MAX_ATTEMPTS;i++)phase_data[i*4+1]=2;
 assert(swd_wire_packet_retry(4,2,&v,&a,2,false)&&a==2&&phase_count==4*SWD_MAX_ATTEMPTS);
 reset_swd(2);assert(swd_wire_packet_retry(4,0x12,&v,&a,2,false)&&a==2&&phase_count==4);
 reset_swd(4);assert(swd_wire_packet_retry(4,2,&v,&a,2,false)&&a==4&&phase_count==4);
}
static void check_swd_burst(void){
 enum { words=64 };
 uint32_t data[words];
 reset_swd(1);
 for(unsigned i=0;i<words;i++){
   spi_reply((CONFIG_PROBEX_SWD_BURST_IDLE?3:4)*i+1,1,0x10203040U+i);
 }
 assert(probex_swd_mem_ap_burst(words,NULL,(void*)data));
 int reads=swd_transfers;
 if(CONFIG_PROBEX_SWD_BURST_IDLE){
   assert(reads==2*words+1 && phase_count==3*words+1);
   for(unsigned i=0;i<words;i++){
     assert(phase_len[3*i]==(i?10:8) && mosi[3*i]==(i?0x27c:0x9f));
   }
   assert(phase_len[3*words]==2 && !mosi[3*words]);
 }else assert(reads==words*(request_transfers+2));
 reset_swd(1);
 for(unsigned i=0;i<words;i++)phase_data[3*i+1]=1;
 assert(probex_swd_mem_ap_burst(words,(void*)data,NULL));
 assert(swd_transfers==words*(request_transfers+1));
 for(unsigned i=0;i<words;i++)assert(data[i]==0x10203040U+i&&mosi[3*i+2]==with_parity(data[i]));
 printf("C6 SWD combined=%d, 64 MEM-AP words: %d read / %d write transactions\n",
        CONFIG_PROBEX_SWD_COMBINE_REQUEST_ACK,reads,swd_transfers);
 reset_swd(1);phase_data[4]=2; /* WAIT on the second write */
 assert(!probex_swd_mem_ap_burst(words,(void*)data,NULL)&&phase_count==6);
 assert(phase_len[5]==8&&!mosi[5]);
#if CONFIG_PROBEX_SWD_DEDIC_WRITE
 /* Declined handoffs above must keep using SPI2. A failed assembly burst
  * may already have committed writes and must never be replayed. */
 assert(starts==3&&!finishes&&!writes);
 allow_dedic=true;
 expected_source=(const uint8_t *)data+1;
 reset_swd(1);
 assert(probex_swd_mem_ap_burst(1,expected_source,NULL));
 assert(starts==3&&phase_count==3&&mosi[0]==0xbb);
 for(unsigned ok=0;ok<=1;ok++){
   reset_swd(1);write_result=ok;
   assert(probex_swd_mem_ap_burst(5,expected_source,NULL)==write_result);
   assert(starts==4+ok&&finishes==1+ok&&writes==1+ok&&!phase_count&&!swd_transfers);
 }
 uint8_t sample[4]={0};
 assert(probex_swd_sample_acquire());
 assert(probex_swd_sample_post(NULL) && probex_swd_sample_post(sample) && sample[0]==42);
 write_result=false;
 assert(!probex_swd_sample_post(sample) && !swd_transfers);
 probex_swd_sample_release();
 assert(starts==6 && finishes==3);
 probex_swd_batch_enable();
 uint32_t value=0;
 uint8_t response;
 for(unsigned req=0;req<16;req++)if(req&2){
   dap_header=0x81|(req<<1)|(((req^(req>>1)^(req>>2)^(req>>3))&1)<<5);
   dap_ack=1;write_result=true;
   assert(probex_swd_exchange(req,&value,&response)&&response==1&&value==0x12345678);
   write_result=false;
   for(dap_ack=0;dap_ack<8;dap_ack++){
     assert(probex_swd_exchange(req,&value,&response)==(dap_ack==2||dap_ack==4));
     assert(response==dap_ack&&!swd_transfers);
   }
 }
 reset_swd(1);
 assert(probex_swd_exchange(18,&value,&response)&&swd_transfers);
 s_dap_batch=false;
 allow_dedic=false;
 assert(!probex_swd_sample_acquire());
#endif
}
static void check_swd_gpio(unsigned hz){
 uint8_t a;uint32_t v=0;
 reset_swd(1);dev_count=0;gpio_bits=0;gpio_oe=gpio_out=0;gpio_drive=false;
 gpio_in=(UINT64_C(1)<<9)|(with_parity(0x2ba01477)<<12);
 assert(probex_swd_start(hz)&&!s_spi_swd_active&&dev_count==1&&!s_swd_dev);
 assert(probex_swd_exchange(2,&v,&a)&&a==1&&v==0x2ba01477);
 assert(!swd_transfers&&!lock_count&&gpio_bits==48&&gpio_out==0xa5);
 assert(gpio_oe==(0xff|(UINT64_C(3)<<46)));
 probex_swd_stop();
}
#ifdef PROBEX_SWD_DIAGNOSTICS
static void check_swd_diagnostics(void){
 swd_diag_report_t r;
 uint32_t v=0;
 uint8_t ack;
 swd_diag_read(&r,1);
 swd_diag_frame((swd_diag_frame_t){123,20000000,1,0x20060000,64});
 swd_diag_span(0x20060000);
 reset_swd(1);assert(probex_swd_exchange(15,&v,&ack));
 reset_swd(2);assert(probex_swd_exchange(15,&v,&ack)&&ack==SWD_ACK_WAIT);
 swd_diag_frame((swd_diag_frame_t){0});
 for(unsigned a=0;a<8;a++){
   reset_swd(a);assert(probex_swd_exchange(2,&v,&ack)&&ack==a);
 }
 swd_diag_read(&r,0);
 assert(r.packets==10&&r.first_kind==SWD_DIAG_ACK&&r.first_packet==2);
 assert(r.first_request==15&&r.first_ack==2&&r.first_frame.tag==123&&r.first_frame.ap==1);
 assert(r.first_span==0x20060000&&r.first_drw==2&&r.previous_cycles);
 for(int i=0;i<8;i++)assert(r.ack[i]==1+(i==1||i==2));
 swd_diag_read(&r,1);
 reset_swd(1);phase_data[2]=1;
 assert(!probex_swd_exchange(15,&v,&ack));
 reset_swd(4);assert(probex_swd_exchange(8,&v,&ack));
 swd_diag_read(&r,1);
 assert(r.packets==2&&r.ack[1]==1&&r.ack[4]==1&&r.parity==1&&!r.phase_errors);
 assert(r.first_kind==SWD_DIAG_PARITY&&r.first_ack==1&&!r.first_frame.tag);
 reset_swd(1);fail_phase=0;assert(!probex_swd_exchange(2,&v,&ack));
 swd_diag_read(&r,1);
 assert(r.request_errors==1&&r.first_ack==8&&!r.ack[7]&&r.first_kind==SWD_DIAG_REQUEST);
 reset_swd(1);fail_phase=request_transfers;assert(!probex_swd_exchange(2,&v,&ack));
 swd_diag_read(&r,1);
 assert(r.phase_errors==1&&r.ack[1]==1&&!r.parity&&r.first_kind==SWD_DIAG_PHASE);
 reset_swd(1);assert(probex_swd_exchange(6,&v,&ack));
 swd_diag_sticky(0xf0000020);
 swd_diag_read(&r,1);
 assert(r.sticky==1&&r.first_kind==SWD_DIAG_STICKY&&r.first_ctrl==0xf0000020);
 swd_diag_read(&r,0);assert(!r.packets&&!r.first_kind&&!r.sticky);
 swd_diag_frame((swd_diag_frame_t){124,1000000,1,0,1});
 swd_diag_span(0);
 reset_swd(4);assert(probex_swd_exchange(15,&v,&ack));
 swd_diag_read(&r,1);
 assert(r.first_span==0&&r.first_drw==1&&r.first_ack==4&&r.first_frame.tag==124);
 swd_diag_frame((swd_diag_frame_t){0});
}
#endif
static void check_swd_rates(void){
 static const unsigned hz[]={100000,500000,1000000,2000000,3000000,4000000,5000000,
                             6000000,8000000,10000000,12000000,15000000,20000000};
 static const unsigned div[]={800,160,80,40,27,20,16,14,10,8,7,6,4};
 for(unsigned i=0;i<sizeof(hz)/sizeof(hz[0]);i++){
   dev_count=0;
   assert(probex_swd_start_sequence(hz[i])&&s_spi_swd_active&&lock_count==1&&dev_count==1);
   assert(s_swd_dev->clock_source==SPI_CLK_SRC_PLL_F80M);
   assert(s_swd_dev->clock_speed_hz==80000000U/div[i]&&s_swd_dev->clock_speed_hz<=hz[i]);
   check_packets();
   probex_swd_stop();assert(!lock_count);
 }
 dev_count=0;freq_error_khz=1;
 assert(!probex_swd_start(15000000)&&!s_spi_swd_active&&!s_swd_dev&&!lock_count);
 freq_error_khz=0;dev_count=0;
}
static void check_swd(void){
 swclk_idle_high=true;
 check_swd_rates();
 swclk_idle_high=false;
 check_swd_rates();
 assert(probex_swd_start(20000000U) && dma_mode==SPI_DMA_DISABLED && lock_count==1);
 for(unsigned bits=1;bits<64;bits+=8){reset_swd(0);assert(probex_swd_sequence(bits,true,0xfedcba9876543211ULL,NULL));
 assert(phase_len[0]==bits && ((mosi[0]^0xfedcba9876543211ULL)&((1ULL<<bits)-1))==0);}
 check_swd_errors();check_swd_burst();
#ifdef PROBEX_SWD_DIAGNOSTICS
 check_swd_diagnostics();
#endif
#if CONFIG_PROBEX_SWD_SPI_FAST
 /* An UPDATE timeout emits no clocks. A USR timeout must not replay. */
 for(unsigned update=0;update<=1;update++){
   reset_swd(1);update_stuck=update;fail_phase=0;
   uint8_t ack=0;uint32_t word=0;
   assert(!probex_swd_exchange(2,&word,&ack) && s_swd_spi_fault);
   assert(!probex_swd_exchange(2,&word,&ack));
   assert(!probex_swd_sequence(8,true,255,NULL));
   assert(swd_transfers==(int)!update);
 }
 reset_swd(1);
#endif
 probex_swd_stop();assert(lock_count==0);dev_count=0;
 /* A raw SWJ select followed immediately by a DP read at the SPI threshold. */
 uint8_t a;uint32_t v=0;
 reset_swd(0);spi_reply(5,1,0x2ba01477);
 assert(probex_swd_transfer(1000000,true,2,&v,&a)&&a==1&&v==0x2ba01477);
 assert(!lock_count&&phase_count==8&&swd_transfers==4+request_transfers+2);
 assert(phase_len[0]==50&&phase_len[1]==16&&mosi[1]==0xe79e&&phase_len[2]==50&&phase_len[3]==4);
 assert(phase_len[4]==8&&mosi[4]==0xa5&&phase_len[5]==4&&!phase_drive[5]);
 lock_error=1;assert(!probex_swd_start(20000000U) && !s_spi_swd_active && !s_swd_dev && !lock_count);
 check_swd_gpio(100000);check_swd_gpio(500000);check_swd_gpio(1000000);
 lock_error=0;dev_count=0;
}
static void check_jtag(void){
 s_link=ESP_ARM_JTAG;
 for(unsigned bp=0;bp<2;bp++){jframes=0;jbits=35+bp;jidle=0;uint64_t rx;
   responses[0]=((uint64_t)0xcafed00d<<3)|2U;assert(probex_arm_jtag_scan(7,bp,false,&rx)&&rx==2);
   responses[1]=responses[0];assert(probex_arm_jtag_scan(7,bp,true,&rx)&&rx==responses[0]);}
 uint8_t ack;uint32_t data[3]={0,0,0xdead};jbits=35;jidle=4;jframes=0;
 responses[0]=2;responses[1]=(UINT64_C(0x80000001)<<3)|2;responses[2]=(UINT64_C(0xf00dbabe)<<3)|2;
 assert(probex_wire_arm_jtag_mem_batch(false,3,NULL,(void*)data,4,&ack)==3&&ack==2&&jframes==3);
 assert(data[0]==0x80000001&&data[1]==0xf00dbabe&&data[2]==0xdead); /* last belongs to common drain */
 assert(requests[0]==7&&requests[1]==7&&requests[2]==7);
 jframes=0;responses[1]=1;assert(probex_wire_arm_jtag_mem_batch(false,3,(void*)data,NULL,4,&ack)==1&&ack==1&&jframes==2);
 assert(requests[0]==((uint64_t)data[0]<<3|6)&&requests[1]==((uint64_t)data[1]<<3|6));
 jframes=0;fail_at=1;assert(probex_wire_arm_jtag_mem_batch(false,3,(void*)data,NULL,4,&ack)==1&&ack==0&&jframes==2);
}
static void check_spi(void){
 const unsigned limits[]={50000,78124,78125,1000000,15000000,61000000,79999999,80000000};
 const unsigned expect[]={50000,77972,78125,1000000,13333333,40000000,40000000,80000000};
 for(unsigned i=0;i<sizeof limits/sizeof limits[0];i++){
   dev_count=0;
   assert(probex_spi_open(0,limits[i],0)==0 && dev_count==2);
   assert(probex_spi_clock_hz(0)==expect[i]);
   for(int j=0;j<2;j++){
     assert(devs[j].clock_source==(limits[i]<78125?SPI_CLK_SRC_XTAL:SPI_CLK_SRC_PLL_F80M));
     assert(devs[j].clock_speed_hz==expect[i]);
   }
   probex_spi_close(0);
 }
 dev_count=0;
 uint8_t tx[]={1,2,5},rx[3]={0};assert(probex_spi_open(0,1000000,0)==0&&dev_count==2&&dma_mode==SPI_DMA_CH_AUTO);
 transferred=phase_count=0;assert(probex_spi_transfer_start(0,true,true,true,tx,3,rx,3)==0);
 assert(phase_count==1&&transferred==24&&memcmp(tx,rx,3)==0&&cs_high);
 transferred=phase_count=0;assert(probex_spi_transfer_start(0,true,true,false,tx,3,rx,3)==0);
 assert(phase_count==2&&transferred==48&&cs_high);
 probex_spi_phases_t p={.command=0xbb,.address_len=3,.address_lanes=2,.data_lanes=2,.dummy_clocks=4};
 assert(probex_spi_read_phased_start(0,&p,rx,3)==0&&last_dev==s_dev&&dummy==4);
 assert(probex_spi_write_phased_start(0,&p,tx,3)==0&&last_dev==s_dev&&dummy==4);
 p.data_lanes=1;assert(probex_spi_read_phased_start(0,&p,rx,3)==PROBER_STATUS_INVALID_ARGUMENT);
 phase_count=0;fail_phase=0;assert(probex_spi_transfer_start(0,true,false,true,tx,3,rx,3)==0&&cs_high);
 probex_status_t st;assert(probex_spi_transfer_done(&st)&&st==PROBER_STATUS_IO_FAULT);
}
int main(void){check_swd();check_jtag();check_spi();puts("SWD, ARM JTAG and SPI C6 mocked-wire cases passed.");}
"""

class C6ArmSpi(unittest.TestCase):
    def test_wire(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            for f in (BOARD/"esp_arm.c", BOARD/"esp_swd_spi.h", BOARD/"esp_spi.c", CORE/"swd_wire.c", CORE/"swd_wire.h", CORE/"swd_diag.h"):
                shutil.copy(f, root/f.name)
            for f in ("esp_arm.c", "esp_swd_spi.h", "esp_spi.c", "swd_wire.c"):
                for include in re.findall(r'^#include "([^"]+)"', (root/f).read_text(), re.M):
                    path = root/include
                    if not path.exists():
                        path.parent.mkdir(exist_ok=True, parents=True)
                        path.touch()
            (root/"main.c").write_text(MOCK+'\n#include "swd_wire.c"\n'+CASES)
            for combine, fast, diag, dedic in ((0, 0, False, 0), (1, 0, False, 0), (0, 1, False, 0),
                                               (1, 1, False, 0), (1, 1, False, 1),
                                               (0, 0, True, 0), (1, 1, True, 0)):
                with self.subTest(combine=combine, fast=fast, diag=diag, dedic=dedic):
                    subprocess.run(["cc","-std=c11","-O2","-Werror=implicit-function-declaration",
                                    "-fsanitize=undefined","-fno-sanitize-recover=undefined",
                                    f"-DCONFIG_PROBEX_SWD_COMBINE_REQUEST_ACK={combine}",
                                    f"-DCONFIG_PROBEX_SWD_SPI_FAST={fast}",
                                    f"-DCONFIG_PROBEX_SWD_DEDIC_READ={dedic}",
                                    f"-DCONFIG_PROBEX_SWD_DEDIC_WRITE={dedic}",
                                    f"-DCONFIG_PROBEX_SWD_BURST_IDLE={int(combine and fast and not diag)}",
                                    *(["-DPROBEX_SWD_DIAGNOSTICS=1"] if diag else []),
                                    "main.c","-o","test"], cwd=root, check=True)
                    subprocess.run(["./test"], cwd=root, check=True)

if __name__ == "__main__":
    unittest.main()
