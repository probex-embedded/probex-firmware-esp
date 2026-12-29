#!/usr/bin/env python3
"""C6 host regression: run the production ARM attach handler, DFP raw path and
SWJ pin lease against one virtual PHY. The peer supplies IDCODE and DP ACKs;
this test checks software routing and edge order, not electrical timing."""
from pathlib import Path
import re
import subprocess
import tempfile

from test_c6_arm_spi import BOARD, CORE, MOCK


def functions(path, *names):
    src = re.sub(r"__attribute__\(\((?:always_inline|noinline)\)\)", "", path.read_text())
    result = []
    for name in names:
        m = re.search(r"^[\w *]+\n?\b" + name + r"\([^;{}]*\)\s*\{", src, re.M)
        if not m:
            raise ValueError(name)
        at = m.end()
        depth = 1
        while depth:
            depth += (src[at] == "{") - (src[at] == "}")
            at += 1
        result.append(src[m.start():at])
    return "\n".join(result) + "\n"


def without_includes(s):
    return re.sub(r'^#include "[^"]+"\n', '', s, flags=re.M)


def run():
    j = (BOARD / "esp_jtag.c").read_text().split("static bool s_active;", 1)[1]
    j = "static bool s_active;" + j.split("bool probex_board_jtag_scan_dr_41_idle", 1)[0]
    j += functions(BOARD / "esp_jtag.c", "probex_wire_jtag_prepare")
    arm = without_includes((BOARD / "esp_arm.c").read_text())
    dap = CORE / "arm_jtag.c"
    protocol = CORE.parent / "protocol/tunnel_arm.c"
    gpio = CORE.parent / "jtag/jtag_gpio.c"
    transport = CORE / "debug_transport.c"

    # Reuse the IDF SPI mocks; replace the packet-only fake PHY by a target
    # peer that supplies IDCODE, JTAG-DP ACK and CTRL/STAT for a fresh attach.
    low = MOCK.split("static bool esp_parlio_wire_xfer(")[0]
    low = low.replace("unsigned char tx_buf[1024],rx_buf[1024];",
                      "unsigned char tx_buf[1024],rx_buf[1024]; bool initialized,gpio;")
    low = low.replace("#define probex_pal_irq_lock() 0", "static unsigned mask;\n#define probex_pal_irq_lock() (mask++)")
    low = low.replace("#define probex_pal_irq_unlock(...) ((void)0)", "#define probex_pal_irq_unlock(v) (mask=(v))")
    low = low.replace("#define esp_fast_gpio_get(...) false", "static bool pins[32];\n#define esp_fast_gpio_get(pin) pins[pin]")
    low = low.replace("if(pin==ESP_PIN_TDI)cs_high=val;", "pins[pin]=val;")
    low += r"""
enum { ESP_FREQ_BM_W0=0,ESP_FREQ_BM_W3=0, ARM_JTAG_MAX_CHAIN_TAPS=8,ARM_JTAG_MAX_CHAIN_IR_BITS=64,
 ARM_OP_ATTACH_JTAG_CHAIN=1,ARM_OP_SWJ_PINS=2, ARM_SWJ_PIN_CLOCK=1,ARM_SWJ_PIN_RESET=128,
 ARM_DFP_TRANSPORT_JTAG=4, ARM_DFP_TRANSPORT_SWD=3, ARM_DFP_OP_JTAG=3,
 ARM_DFP_BATCH_MAX_US=20000, JTAG_GPIO_DEFAULT_CLOCK_HZ=100000,
 DEBUG_TRANSPORT_JTAG_GPIO=1, DEBUG_TRANSPORT_CJTAG_GPIO=2,JTAG_TAP_RUN_TEST_IDLE=1,
 PROBER_STATUS_TIMEOUT=7,PROBER_STATUS_LENGTH_MISMATCH=8,PROBER_STATUS_OVERFLOW,PROBER_STATUS_CANCELLED,
 PROBER_STATUS_INVALID_STATE,PROBER_STATUS_SAFETY_INTERLOCK,PROBER_STATUS_BUSY };
#define ESP_PLATFORM 1
#define PROBEX_ENABLE_ARM 1
#define gpio_ll_input_enable(...) ((void)0)
#define MIN(a,b) ((a)<(b)?(a):(b))
#define probex_board_debug_gpio_available() true
#define jtag_gpio_is_available() true
#define probex_core1_abort_pending() false
#define cjtag_gpio_execute(...) false
#define forget_raw_tap() ((void)0)
#define tunnel_response_limit(s) 128
#define probex_pal_delay_us(us) ((void)0)
#define tunnel_arm_native_forget() ((void)0)
#define probex_board_target_reset(op,ptr) ((*(ptr)=false),true)
typedef int jtag_tap_state_t;
typedef struct {uint32_t swd_max_clock_hz,arm_jtag_max_clock_hz;bool target_reset_supported,jtag_trst_supported;} probex_board_info_t;
static const probex_board_info_t test_board={20000000,20000000,true,true};
#define probex_board_info() (&test_board)
typedef struct { unsigned type,generation,clock_hz;bool configured;} debug_transport_status_t;
static debug_transport_status_t s_transport;static bool s_emergency_disabled;
#define debug_transport_get_status() s_transport
#define debug_transport_drive_allowed(g) (s_transport.configured && s_transport.generation==(g))
static int inits, deinits, clocks_sent, resets_seen, id_reads, mux_to_gpio, mux_back, transfers;
static bool bad_id, fail_init;
static const uint32_t idcode=0x4ba00477;
static int init_unit(esp_parlio_wire_t*p){
 assert(!mask);if(fail_init)return 0;
 ++inits;p->initialized=true;p->gpio=false;return 1;
}
static void deinit_unit(esp_parlio_wire_t*p){assert(!mask);assert(p->initialized);++deinits;p->initialized=false;}
#undef esp_parlio_wire_init
#undef esp_parlio_wire_deinit
#define esp_parlio_wire_init(p,...) init_unit(p)
#define esp_parlio_wire_deinit(p) deinit_unit(p)
static void wire_select_gpio(esp_parlio_wire_t*p,bool gpio){
 if(p->gpio != gpio){if(gpio)mux_to_gpio++;else mux_back++;p->gpio= gpio;}}
static bool esp_parlio_wire_xfer(esp_parlio_wire_t *p,size_t n,bool cap,unsigned idle){
 assert(!mask && p->initialized && n);
 wire_select_gpio(p,n<32);++transfers;clocks_sent+=n;
 uint64_t rx=0;
 if(n==7 && !cap)resets_seen++;
 if(n==38 && cap){rx=(uint64_t)(bad_id?0:idcode)<<4;id_reads++;}
 if(n==40 && cap)rx=((UINT64_C(0xa0000000)<<3)|2)<<3;
 if(n==8&&cap)rx=0x5a;
 if(cap){memset(p->rx_buf,0,(n+7)/8);memcpy(p->rx_buf,&rx,MIN(8,(n+7)/8));}
 return true;
}
uint32_t probex_board_jtag_half_period_cycles(uint32_t);
bool probex_board_jtag_clock_supported(uint32_t);
bool probex_board_jtag_execute(const uint8_t*,uint8_t*,size_t,uint32_t,uint32_t);
"""
    low += (CORE / "swd_wire.h").read_text()
    state = r"""
typedef struct {uint32_t clock_hz,profile_clock_hz,half_period_cycles;bool acquired;} jtag_gpio_state_t;
static jtag_gpio_state_t s_jtag;
"""
    low += j + arm + state
    low += functions(gpio, "jtag_gpio_acquire","jtag_gpio_repeat","jtag_gpio_backend_reset","jtag_gpio_execute")
    low += functions(transport, "debug_transport_jtag_execute")
    # This shim models only transport ownership; acquisition, TAP reset,
    # both wire paths, IDCODE parsing and DAP priming are production functions.
    low += r"""
static void probex_board_debug_pins_release(void){esp_arm_park();esp_jtag_release();}
static void debug_transport_release(void){probex_board_debug_pins_release();s_transport.configured=false;s_jtag.acquired=false;}
static probex_status_t debug_transport_configure_arm_jtag(uint32_t hz,bool reset){
 debug_transport_release();
 if(!jtag_gpio_acquire(hz,true)||(reset&&!jtag_gpio_backend_reset()))return PROBER_STATUS_IO_FAULT;
 s_transport.clock_hz=hz;s_transport.type=DEBUG_TRANSPORT_JTAG_GPIO;
 s_transport.configured=true;++s_transport.generation;return 0;}
#define jtag_tap_follow_tms(st,tms,bits) (st)
"""
    defs = dap.read_text().split("#define ARM_JTAG_IR_ABORT",1)[1].split("bool arm_jtag_active",1)[0]
    low += "#define ARM_JTAG_IR_ABORT" + defs
    low += functions(dap, "arm_jtag_active","arm_jtag_forget","arm_jtag_dap_in_idle","arm_jtag_note_raw",
                     "cycle","scan","instruction","fast_geometry","read_idcode","dr_frame",
                     "response_ack","response_ok","response_word","read_completion","word_checked","word",
                     "prime_dap","arm_jtag_attach_chain")
    low += r"""
typedef struct {uint8_t body[128];uint16_t body_length;uint8_t opcode,status;} tunnel_reply_t,tunnel_frame_t;
typedef int probex_session_t;
typedef struct {const uint8_t*data;unsigned clocks,kind;bool ignore_fault;} arm_dfp_op_t;
static uint8_t s_swj_transport;static bool s_swj_attached,s_swj_clock_high;
static uint64_t probex_load_le64(const void*p){uint64_t x;memcpy(&x,p,8);return x;}
"""
    low += "\n".join(line for line in protocol.read_text().splitlines()
                     if line.startswith(("#define ARM_DFP_REQUEST_", "#define ARM_DFP_BATCH_", "#define ARM_DFP_OP_", "#define ARM_DFP_DAP_", "#define ARM_DFP_TRANSPORT_"))) + "\n"
    low += "\n".join(line for line in (CORE/"arm_dap.h").read_text().splitlines()
                     if line.startswith("#define ARM_DAP_BATCH_")) + "\n"
    low += r"""
typedef struct {uint8_t version,stage,request,ack,retries,status,abort_status,abort_ack,restore_status,cleanup_stage,cleanup_status,cleanup_ack;} arm_dap_diag_t;
typedef struct {uint8_t ack;bool continued;arm_dap_diag_t *diag;} arm_dap_batch_result_t;
typedef struct {uint64_t bank;uint8_t asize;} arm_dap_apv2_cache_t;
static uint16_t probex_load_le16(const void*p){uint16_t x;memcpy(&x,p,2);return x;}
static void probex_store_le16(void*p,uint16_t v){memcpy(p,&v,2);}
static void probex_store_le64(void*p,uint64_t v){memcpy(p,&v,8);}
#define probex_pal_cycles_now() UINT64_C(0)
#define arm_jtag_batch_clock_unit() 512
#define arm_dap_tar_high_needs_clear(ap) false
#define arm_jtag_raw_state() s_raw_tap
/* This peer tests raw JTAG operations, never memory/register DFP requests. */
#define execute_dfp_dap_op(...) (assert(0), PROBER_STATUS_IO_FAULT)
"""
    low += functions(protocol,"dfp_logical_dap","parse_dfp_batch")
    low += functions(protocol,"reply_status","dfp_wire_safety","dfp_jtag_tms","execute_dfp_jtag_op",
                     "start_dfp_wire","stop_dfp_wire","tunnel_arm_release_swj_pins","arm_swj_drive_mask",
                     "swj_pins_sample","handle_arm_swj_pins","handle_arm_jtag_chain","check_dfp_jtag_batch","handle_execute_dap_batch")
    low += r"""
int main(void){
 tunnel_frame_t req={.body_length=9};tunnel_reply_t reply={0};
 probex_store_le32(req.body,2000000);req.body[6]=1;req.body[8]=4;
 assert(!handle_arm_jtag_chain(NULL,&req,&reply));
 assert(reply.body_length==4 && probex_load_le32(reply.body)==idcode && id_reads==1 && resets_seen==2);
 assert(inits==2 && deinits==1 && s_active && arm_jtag_active());
 /* A second real Attach resets the same target without retaining stale state. */
 assert(!handle_arm_jtag_chain(NULL,&req,&reply)&&id_reads==2&&inits==4&&deinits==3);
 tunnel_frame_t pin={.body_length=8,.body={ARM_DFP_TRANSPORT_JTAG,3,3}};
 assert(!handle_arm_swj_pins(NULL,&pin,&reply) && (reply.body[0]&3)==3 && s_parlio.gpio);
 tunnel_arm_release_swj_pins();assert(!pins[ESP_PIN_TCK] && arm_jtag_active());
 uint8_t pairbuf[8]={0}, cap[4]={0};unsigned prior=mux_back;
 assert(debug_transport_jtag_execute(pairbuf,cap,32) && mux_back==prior+1 && !s_parlio.gpio);
 debug_transport_release();
 tunnel_frame_t batch={.body_length=20,.body={0,0,0,0,ARM_DFP_TRANSPORT_JTAG,0,1,0,ARM_DFP_OP_JTAG,10,8,0,0x5a}};
 probex_store_le32(batch.body,1000000);
 assert(!handle_execute_dap_batch(NULL,&batch,&reply) && reply.body_length==20 &&
        probex_load_le16(reply.body)==1 && probex_load_le64(reply.body+12)==0x5a);
 assert(!s_active && !s_link && inits==deinits && mask==0);
 bad_id=true;assert(handle_arm_jtag_chain(NULL,&req,&reply)==PROBER_STATUS_IO_FAULT&&!s_active&&inits==deinits);
 /* SPI should never own the pads during unattached SWD direct-pin commands. */
 pin.body[0]=ARM_DFP_TRANSPORT_SWD;pin.body[1]=3;pin.body[2]=3;
 assert(!handle_arm_swj_pins(NULL,&pin,&reply) && (reply.body[0]&3)==3 && !s_spi_swd_active && dev_count==0);
 tunnel_arm_release_swj_pins();assert(!s_link&&!pins[ESP_PIN_TCK]);
 pin.body_length=0;assert(!handle_arm_swj_pins(NULL,&pin,&reply)&&!(reply.body[2]&0x40));
 unsigned base=inits;assert(jtag_gpio_acquire(1000000,false)&&inits==base+1);
 assert(probex_wire_jtag_prepare(2000000)&&inits==base+2);
 debug_transport_release();assert(inits==deinits);
 /* Low rates use the same hardware clock. Only a failed acquisition
  * at 1 MHz or below may fall back to bit-banging. */
 const unsigned slow[]={0,100000,500000,1000000};
 for(unsigned i=0;i<sizeof slow/sizeof slow[0];i++){
   unsigned before=inits;
   assert(probex_wire_jtag_prepare(slow[i]) && s_use_parlio && inits==before+1);
   assert(s_clock_hz==(slow[i]?slow[i]:100000));
   assert(esp_jtag_execute(pairbuf,NULL,32) && !s_parlio.gpio);
   esp_jtag_release();
   fail_init=true;
   assert(probex_wire_jtag_prepare(slow[i]) && !s_use_parlio);
   assert(esp_jtag_execute(pairbuf,NULL,32));
   esp_jtag_release();fail_init=false;
 }
 fail_init=true;assert(!probex_wire_jtag_prepare(2000000) && !s_active);
 assert(inits==deinits);
 puts("C6 protocol entry: ARM chain attach/IDCODE/DP power, reattach, bad ID, DFP JTAG, SWJ and RV shared PHY passed");
}
"""
    with tempfile.TemporaryDirectory() as d:
        p=Path(d)
        (p/"test.c").write_text(low)
        subprocess.run(["cc","-std=c11","-O2","-ffunction-sections","-Wl,--gc-sections",
                        "-Werror",str(p/"test.c"),"-o",str(p/"test")],check=True)
        subprocess.run([str(p/"test")],check=True)


if __name__=="__main__":
    run()
