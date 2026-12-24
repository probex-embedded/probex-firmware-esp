#!/usr/bin/env python3
"""Check a TAP reset after a short DMA capture using the production C6 teardown."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import functions
from test_c6_phy import BOARD, WIRE

wire = BOARD / "esp_parlio_wire.h"
jtag = BOARD / "esp_jtag.c"
gpio = BOARD.parents[1] / "components/probex_core/src/jtag/jtag_gpio.c"
layout = wire.read_text()

src = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define IRAM_ATTR
#define ESP_OK 0
#define PROBER_DEBUG_RAMFUNC
#define ESP_PIN_TDI 0
#define ESP_PIN_TMS 1
#define ESP_PIN_TCK 2
#define ESP_PIN_TDO 3
typedef int parlio_rx_unit_handle_t, parlio_tx_unit_handle_t, parlio_rx_delimiter_handle_t;
typedef struct { unsigned idle_value; } parlio_transmit_config_t;
typedef struct { unsigned delimiter; } parlio_receive_config_t;
static bool s_active=true, s_use_parlio=true;
static struct {bool acquired; unsigned half_period_cycles,profile_clock_hz;} s_jtag={true,4,20000000};
static bool retain;
static unsigned sent, freed, edges;
#define parlio_tx_unit_disable(h) (retain ? -1 : ESP_OK)
#define parlio_rx_unit_disable(h) ESP_OK
#define parlio_del_rx_delimiter(h) ESP_OK
#define parlio_del_rx_unit(h) ESP_OK
#define parlio_del_tx_unit(h) ESP_OK
#define heap_caps_free(p) do {if(p) freed++; free(p);} while(0)
#define probex_transport_protocol_reset_pending() false
#define gpio_output_enable(p) ((void)0)
#define gpio_ll_input_enable(...) ((void)0)
#define esp_rom_gpio_connect_out_signal(p,s,a,b) ((void)(s))
#define esp_fast_gpio_set(p,v) do {if ((p)==2 && (v)) edges++;} while(0)
#define esp_fast_gpio_get(p) false
#define esp_delay_cycles(n) ((void)0)
#define wire_finish_rx_byte(bits) assert((bits)==2)
#define parlio_rx_unit_receive(u,p,n,c) ((void)(n),(void)(c),ESP_OK)
#define parlio_rx_soft_delimiter_start_stop(u,d,b) ESP_OK
#define parlio_tx_unit_transmit(u,p,n,c) ((void)(c),++sent,ESP_OK)
#define parlio_tx_unit_wait_all_done(u,n) ESP_OK
#define parlio_rx_unit_wait_all_done(u,n) (s_parlio.received=5, ESP_OK)
static const struct {struct {int data_sigs[4];} tx_units[1];}
    soc_parlio_signals[1]={{{{{0,1,2,3}}}}};
"""
src += layout[layout.index("#define ESP_PARLIO_MAX_BYTES"):layout.index("static inline bool IRAM_ATTR wire_rx_done")]
src += "static esp_parlio_wire_t s_parlio;\n"
src += functions(wire, "esp_parlio_wire_deinit") + WIRE
src += functions(jtag, "esp_jtag_select_gpio", "jtag_tick_gpio", "probex_board_jtag_repeat")
src += functions(gpio, "jtag_gpio_repeat", "jtag_gpio_backend_reset")
src += r"""
int main(void) {
    for (unsigned i=0;i<2;i++) {
        retain = i != 0;
        uint8_t *p=calloc(1, 4096+2048+512+64);
        assert(p);
        s_parlio=(esp_parlio_wire_t){.tx_buf=p, .rx_buf=p+4096, .wave=p+6144, .samples=p+6656,
            .tx=1,.rx=2,.tx_enabled=true,.rx_enabled=true,.initialized=true,.clk=2,.d0=0,.d1=1};
        s_parlio.delim[wire_block_index(48)]=6;
        memset(p,0xa5,12);
        assert(!esp_parlio_wire_xfer(&s_parlio,retain ? 46 : 48,true,0));
        assert(!s_parlio.initialized && (s_parlio.tx_buf!=NULL)==retain);
        assert(!jtag_gpio_backend_reset());
        assert(!esp_jtag_select_gpio());
        assert(sent==i+1 && edges==0);
        if(retain) assert(p[0]==0xa5 && p[1]==0xa5);
        retain=false;
        esp_parlio_wire_deinit(&s_parlio);
        assert(freed==i+1);
    }
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as d:
        c=Path(d)/"fault.c"
        c.write_text(src)
        subprocess.run(["cc","-std=c11","-O1","-g","-fsanitize=undefined",
                        "-fno-sanitize-recover=undefined",str(c),"-o",str(c.with_suffix(""))],check=True)
        subprocess.run([str(c.with_suffix(""))],check=True)
    print("C6 PARLIO short RX followed by TAP reset passed, both teardown outcomes.")
