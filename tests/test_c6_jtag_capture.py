#!/usr/bin/env python3
"""Drive packed sequence records through the real C6 raw executor and mocked PARLIO."""
from pathlib import Path
import subprocess
import tempfile
from test_c6_arm_session import functions
from test_c6_phy import BOARD, WIRE, PREFIX

core = BOARD.parents[1] / "components/probex_core/src"
protocol = core / "protocol/tunnel_jtag.c"
src = PREFIX + r"""
#define s_parlio w
#define ESP_PIN_TCK 2
#define ESP_PIN_TMS 1
#define ESP_PIN_TDI 0
#define ESP_PIN_TDO 3
#define PROBER_DEBUG_RAMFUNC
#define probex_memcpy memcpy
#define probex_core1_abort_pending() false
#define arm_jtag_forget() ((void)0)
#define forget_raw_tap() (++forgotten)
#define cjtag_gpio_execute(...) false
#define debug_transport_jtag_execute_sequence(d,o,n,tms) ((void)(tms),false)
#define debug_transport_jtag_repeat(tms,level,clocks) ((void)(clocks),false)
#define debug_transport_get_status() s_transport
typedef int probex_status_t;
typedef struct { uint8_t body[4092]; uint16_t body_length; uint8_t opcode,status; } tunnel_reply_t, tunnel_frame_t;
typedef struct {bool configured; unsigned type,clock_hz;} debug_transport_status_t;
enum {DEBUG_TRANSPORT_JTAG_GPIO=1,DEBUG_TRANSPORT_CJTAG_GPIO=2,PROBER_STATUS_OK=0,
      PROBER_STATUS_NOT_CONFIGURED,PROBER_STATUS_LENGTH_MISMATCH,PROBER_STATUS_OVERFLOW};
static debug_transport_status_t s_transport={true,DEBUG_TRANSPORT_JTAG_GPIO,20000000};
static struct {bool acquired; unsigned half_period_cycles,profile_clock_hz;} s_jtag={true,4,20000000};
static bool s_emergency_disabled, s_use_parlio=true, s_active=true;
static unsigned forgotten;
static struct {struct {union {uint32_t words[1020];uint8_t bytes[4080];} cycles;
                       uint8_t tdo[2040];} jtag;} g_tunnel_workspace;
static uint16_t probex_load_le16(const void *p){uint16_t v;memcpy(&v,p,2);return v;}
static void probex_store_le16(void *p,uint16_t v){memcpy(p,&v,2);}
"""
src += "\n".join(line for line in protocol.with_suffix(".h").read_text().splitlines()
                 if line.startswith(("#define JTAG_SEQUENCE_", "#define JTAG_OP_SEQUENCE"))) + "\n"
src += WIRE
src += functions(BOARD / "esp_jtag.c", "esp_jtag_parlio_execute_raw", "jtag_tick_gpio", "probex_board_jtag_execute")
src += functions(core / "jtag/jtag_gpio.c", "jtag_gpio_execute")
src += functions(core / "target/debug_transport.c", "debug_transport_jtag_execute")
src += functions(protocol, "reply_status", "sequence_constant_tdi")
text = protocol.read_text()
src += text[text.index("static inline uint32_t spread_tdi("):text.index("#define CJTAG_OP_ESCAPE_SEQUENCE")]
src += r"""
int main(void) {
    w=(esp_parlio_wire_t){.clk=2,.d0=0,.d1=1,.sense=3,.initialized=true};
    for (unsigned i=0;i<WIRE_LENGTHS;i++)w.delim[i]=wire_block_clocks(i)/8;
    /* 3 clocks without capture, then 37 clocks with optional capture. */
    tunnel_frame_t request={.body_length=9,.body={2,3,5,37|JTAG_SEQUENCE_TMS,1,2,3,4,5}};
    tunnel_reply_t reply={0};
    bad_rx=true;
    assert(!handle_sequence(&request,&reply,0));
    assert(edges==40 && dmas==1 && !expected_rx && !reply.body_length && forgotten==1);
    uint8_t first[10];memcpy(first,w.tx_buf,sizeof first);
    request.body[3]|=JTAG_SEQUENCE_TDO;
    assert(handle_sequence(&request,&reply,4)==PROBER_STATUS_OVERFLOW && edges==40);
    edges=dmas=0;bad_rx=false;
    assert(!handle_sequence(&request,&reply,5));
    assert(edges==40 && dmas==1 && expected_rx==5 && reply.body_length==5 && forgotten==2);
    assert(!memcmp(first,w.tx_buf,sizeof first));
    for (unsigned i=0;i<37;i++)assert(((reply.body[i/8]>>(i%8))&1)==tdo(i+3));
    assert(!(reply.body[4]&0xe0));
    edges=dmas=0;bad_rx=true;
    assert(handle_sequence(&request,&reply,5)==PROBER_STATUS_NOT_CONFIGURED);
    assert(edges==40 && dmas==1 && stops==1 && forgotten==3 && !reply.body_length);
    puts("C6 raw sequence: TX-only, mixed capture, response limit and short RX passed.");
}
"""
if __name__=="__main__":
    with tempfile.TemporaryDirectory() as d:
        c=Path(d)/"capture.c"
        c.write_text(src)
        subprocess.run(["cc","-std=c11","-O2","-Wall","-Wextra","-Werror",str(c),"-o",str(c.with_suffix(""))],check=True)
        subprocess.run([str(c.with_suffix(""))],check=True)
