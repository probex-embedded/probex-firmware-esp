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
#define ESP_PIN_DATA_NOE (-1)
enum { ESP_PIN_TCK=6, ESP_PIN_TMS=7, ESP_PIN_TDI=18, ESP_PIN_TDO=2,
 SPI2_HOST=2, SPI_DMA_CH_AUTO=1, SPI_DMA_DISABLED=0, SPICOMMON_BUSFLAG_MASTER=1, ESP_OK=0, portMAX_DELAY=1000,
 SPI_DEVICE_3WIRE=1,SPI_DEVICE_HALFDUPLEX=2,SPI_DEVICE_TXBIT_LSBFIRST=4,SPI_DEVICE_RXBIT_LSBFIRST=8,
 SPI_DEVICE_NO_DUMMY=16,SPI_TRANS_USE_TXDATA=1,SPI_TRANS_USE_RXDATA=2,SPI_TRANS_VARIABLE_CMD=4,
 SPI_TRANS_VARIABLE_ADDR=8,SPI_TRANS_VARIABLE_DUMMY=16,SPI_TRANS_MULTILINE_ADDR=32,SPI_TRANS_MODE_DIO=64,
 PARLIO_SAMPLE_EDGE_POS=1,PARLIO_SHIFT_EDGE_NEG=1, ESP_PARLIO_MAX_BYTES=1024,
 PROBEX_PIN_JTAG,PROBEX_PIN_SWD,PROBEX_PIN_SPI, PROBER_STATUS_OK=0,PROBER_STATUS_INVALID_ARGUMENT=1,
 PROBER_STATUS_IO_FAULT=2,PROBER_STATUS_RESOURCE_CONFLICT=3,PROBER_STATUS_NOT_CONFIGURED=4,
 PROBER_STATUS_UNAVAILABLE=5,PROBEX_SPI_MIN_HZ=50000,PROBEX_SPI_MAX_HZ=80000000,PROBER_MAX_WIRE_PAYLOAD=4092,PROBEX_SPI_MAX_DUMMY_UNITS=4
};
typedef int esp_err_t;
typedef int probex_status_t;
#define CONFIG_XTAL_FREQ 40
typedef enum {SPI_CLK_SRC_PLL_F80M=1, SPI_CLK_SRC_XTAL=2} spi_clock_source_t;
typedef struct { int mode,clock_speed_hz,spics_io_num,queue_size,flags; spi_clock_source_t clock_source; } spi_device_interface_config_t;
typedef spi_device_interface_config_t* spi_device_handle_t;
typedef struct { int mosi_io_num,miso_io_num,sclk_io_num,quadwp_io_num,quadhd_io_num,max_transfer_sz,flags; } spi_bus_config_t;
typedef struct { size_t length,rxlength; unsigned flags; uint16_t cmd; uint64_t addr;
 const void* tx_buffer; void* rx_buffer; unsigned char tx_data[4],rx_data[4]; } spi_transaction_t;
typedef struct { spi_transaction_t base; int command_bits,address_bits,dummy_bits; } spi_transaction_ext_t;
typedef struct { int command,address_lanes,data_lanes,address_len,dummy_clocks; uint32_t address; } probex_spi_phases_t;
typedef struct { unsigned char tx_buf[1024],rx_buf[1024]; } esp_parlio_wire_t;
static int clocks, jframes, fail_at=-1, jbits, jidle, transferred, phase_count, fail_phase=-1;
static bool cs_high, cancel;
static unsigned dummy;
static uint64_t requests[8], responses[8], phase_data[10], mosi[10];
static int phase_len[10];
static bool phase_drive[10];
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
static int dma_mode = -1, lock_count, lock_error;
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
static int spi_device_get_actual_freq(spi_device_handle_t dev,int* out){*out=dev->clock_speed_hz/1000;return ESP_OK;}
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
 int i=phase_count++; if(i==fail_phase) return -1;
 bool reading=t->rxlength>0; phase_drive[i]=!reading;
 const void* tx=t->flags&SPI_TRANS_USE_TXDATA?t->tx_data:t->tx_buffer;
 void* rx=t->flags&SPI_TRANS_USE_RXDATA?t->rx_data:t->rx_buffer;
 phase_len[i]=reading?t->rxlength:t->length;
 if(reading){assert(rx);memcpy(rx,&phase_data[i],(t->rxlength+7)/8);}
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
#include "esp_arm.c"
#include "esp_spi.c"
static void reset_swd(uint8_t ack){phase_count=0;fail_phase=-1;memset(phase_data,0,sizeof phase_data);phase_data[1]=ack*2;}
static void check_swd(void){
 assert(probex_swd_start(20000000U) && dma_mode==SPI_DMA_DISABLED && lock_count==1);
 for(unsigned bits=1;bits<64;bits+=8){reset_swd(0);assert(probex_swd_sequence(bits,true,0xfedcba9876543211ULL,NULL));
 assert(phase_len[0]==bits && ((mosi[0]^0xfedcba9876543211ULL)&((1ULL<<bits)-1))==0);}
 for(unsigned read=0;read<=1;read++)for(unsigned orun=0;orun<=1;orun++)for(unsigned ack=1;ack<=4;ack*=2){
   uint8_t a;uint32_t value=0xb3,size=__builtin_parity(value);
   reset_swd(ack); phase_data[2]=((uint64_t)size<<32)|value;
   unsigned req=(read?0xf:0xd)|(orun?16:0);assert(probex_swd_exchange(req,&value,&a)&&a==ack);
   assert(phase_len[0]==8&&phase_drive[0]&&mosi[0]==(read?0x9f:0xbb));
   assert(phase_len[1]==(read?4:5)&&!phase_drive[1]);
   if(read){assert(!phase_drive[2]&&phase_len[2]==(ack==1||orun?34:1));assert(phase_drive[3]&&phase_len[3]==(ack==1?2:8));}
   else {assert(phase_drive[2]);assert(phase_len[2]==(ack==1||orun?35:8));
     if(ack==1||orun)assert(mosi[2]==(((uint64_t)size<<32)|value));}
 }
 uint8_t a;uint32_t v=0;reset_swd(1);phase_data[2]=1;assert(!probex_swd_exchange(0xf,&v,&a)&&!v);
 reset_swd(7);assert(probex_swd_exchange(0xf,&v,&a)&&a==7&&!phase_drive[2]&&phase_len[2]==34);
 reset_swd(1);cancel=true;assert(!probex_swd_exchange(0xf,&v,&a)&&phase_count==0);cancel=false;
 reset_swd(1);fail_phase=3;assert(!probex_swd_exchange(0xf,&v,&a));fail_phase=-1;
 probex_swd_stop();assert(lock_count==0);dev_count=0;
 lock_error=1;assert(!probex_swd_start(20000000U) && !s_spi_swd_active && !s_swd_dev && !lock_count);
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
            for f in (BOARD/"esp_arm.c", BOARD/"esp_spi.c", CORE/"swd_wire.c", CORE/"swd_wire.h"):
                shutil.copy(f, root/f.name)
            for f in ("esp_arm.c", "esp_spi.c", "swd_wire.c"):
                for include in re.findall(r'^#include "([^"]+)"', (root/f).read_text(), re.M):
                    path = root/include
                    if not path.exists():
                        path.parent.mkdir(exist_ok=True, parents=True)
                        path.touch()
            (root/"main.c").write_text(MOCK+'\n#include "swd_wire.c"\n'+CASES)
            subprocess.run(["cc","-std=c11","-O2","-Werror=implicit-function-declaration",
                            "main.c","-o","test"], cwd=root, check=True)
            subprocess.run(["./test"], cwd=root, check=True)

if __name__ == "__main__":
    unittest.main()
