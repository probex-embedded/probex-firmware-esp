# SPDX-License-Identifier: BSD-3-Clause
"""Exercise the C6 RTT and sample producers and stream registry against a mutable MEM-AP."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_memory import CORE, INCLUDES

HARNESS = r"""
#define PROBEX_PAL_PORT_H
#define probex_pal_irq_lock() 0
#define probex_pal_irq_unlock(x) ((void)(x))
#define PROBEX_ENABLE_ARM 1
#define PROBEX_DUAL_TRANSPORT 1
#define ESP_PLATFORM 1
#define PROBER_DEBUG_RAMFUNC
#define PROBER_DEBUG_COLD_RAMFUNC
#define PROBER_NONCACHEABLE_BSS(n)
#define PROBER_MAX_WIRE_PAYLOAD 4092
#include <assert.h>
#include <stdlib.h>
#include "probex_stream.c"
#include "tunnel_arm_monitor.c"

static uint8_t ram[256], body[16];
static unsigned reads, writes, closed;
static uint64_t now;
static bool blocked, reset, move_buffer, io_fault;
static tunnel_reply_t reply;
static probex_session_t session = {.hello_complete=true, .host_max_rx_body=4092};
static tunnel_frame_t start = {.opcode=ARM_OP_SAMPLE_STREAM, .flags=ARM_STREAM_FLAG_RTT, .tunnel_id=3, .body=body, .body_length=16};

uint64_t probex_pal_timer_ticks(void) {return now;}
uint32_t probex_pal_timer_hz(void) {return 1000000;}
bool probex_transport_tx_ready(void) {return !blocked;}
bool probex_transport_protocol_reset_pending(void) {return reset;}
bool tunnel_riscv_debug_any_stream_active(void) {return false;}
bool arm_jtag_selected(void) {return false;}
bool arm_jtag_active(void) {return false;}
bool probex_swd_rate_supported(uint32_t hz) {return hz==20000000;}
debug_transport_status_t debug_transport_get_status(void) {return (debug_transport_status_t){0};}
probex_status_t arm_dap_block_begin(arm_dap_apv2_window_t *w,uint32_t hz,uint64_t base,bool rtt) {abort();}
probex_status_t arm_dap_block_transfer(const arm_dap_apv2_window_t *w,uint64_t a,unsigned n,
                                       const uint8_t *in,uint8_t *out) {abort();}
probex_status_t arm_dap_block_end(arm_dap_apv2_window_t *w,probex_status_t status) {abort();}
void arm_dap_close_batch(void) {closed++;}
probex_status_t arm_dap_rtt_write_edge(uint32_t a,const uint8_t *p,unsigned n) {abort();}
probex_status_t arm_dap_rtt_memory(uint32_t hz,uint8_t ap,uint32_t a,unsigned n,const uint8_t *w,uint8_t *r) {
    assert(hz==20000000 && ap==1 && a+4*n<=sizeof ram && !(a&3));
    if(io_fault)return PROBER_STATUS_IO_FAULT;
    if(w){
        assert(a==40 && n==1);
        memcpy(ram+a,w,4);
        ++writes;
    }else{
        memcpy(r,ram+a,4*n);
        ++reads;
        if(move_buffer && a>=128)ram[28]=192;
    }
    return PROBER_STATUS_OK;
}
static int begin(void) {return start.opcode == ARM_OP_RTT ?
    tunnel_arm_rtt_handle(&session,&start,&reply) : tunnel_arm_stream_handle(&session,&start,&reply);}
static int take(void) {
    reply.opcode=0;
    int status=probex_stream_take_ready_frame(NULL,&reply);
    assert(reply.opcode==ARM_OP_SAMPLE_STREAM);
    return status;
}
static void check_stop(tunnel_frame_t stop) {
    assert(probex_stream_allows_request(&stop));
    stop.flags=ARM_STREAM_FLAG_CONTINUOUS;
    assert(!probex_stream_allows_request(&stop));
    stop.flags=ARM_STREAM_FLAG_RTT;
    assert(!probex_stream_allows_request(&stop));
}
static unsigned posted;
probex_status_t arm_dap_sample_begin(uint32_t hz,uint8_t ap,uint32_t a) {
    assert(hz==20000000 && ap==1 && a==128);
    return PROBER_STATUS_OK;
}
probex_status_t arm_dap_sample_end(uint8_t ap,bool park) {
    assert(ap==1 && !park);
    closed++;
    return PROBER_STATUS_OK;
}
probex_status_t arm_dap_sample_post(uint8_t *prev) {
    if (io_fault) return PROBER_STATUS_IO_FAULT;
    if (prev) probex_store_le32(prev,posted);
    ++posted;
    now+=12;
    return PROBER_STATUS_OK;
}
probex_status_t arm_dap_sample_flush(uint8_t data[4]) {
    probex_store_le32(data,posted);
    return PROBER_STATUS_OK;
}
probex_status_t arm_dap_prepare_read_batch(uint32_t hz,uint8_t ap) {
    assert(hz==20000000 && ap==1);
    return PROBER_STATUS_OK;
}
probex_status_t arm_dap_memory(uint32_t hz,uint8_t ap,uint32_t a,unsigned n,
                               const uint8_t *w,uint8_t *r,bool keep) {
    assert(keep && !w);
    return arm_dap_rtt_memory(hz,ap,a,n,w,r);
}
static void samples(void) {
    _Static_assert(ARM_OP_SAMPLE_STREAM == 0x10 && ARM_OP_SWO == 0x11, "ProbeX Arm opcodes");
    _Static_assert(ARM_STREAM_FLAG_RTT == 0x20 && ARM_STREAM_FLAG_CONTINUOUS == 0x10, "C6 v1.4 push");
    io_fault=false;
    uint8_t req[23]={0};
    probex_store_le32(req,20000000);
    req[4]=1; req[5]=128; req[9]=4; req[11]=3;
    tunnel_frame_t sub={.tunnel_id=3,.opcode=ARM_OP_SAMPLE_STREAM,.flags=ARM_STREAM_FLAG_CONTINUOUS,.body=req,.body_length=17};
    tunnel_frame_t stop=sub;
    stop.body_length=0; stop.flags=0;
    req[12]=2;
    assert(tunnel_arm_stream_handle(&session,&sub,&reply)==PROBER_STATUS_OVERFLOW);
    req[12]=0;
    assert(!tunnel_arm_stream_handle(&session,&sub,&reply));
    check_stop(stop);
    assert(!probex_stream_allows_request(&start));
    blocked=true;
    for(int i=0;i<4;i++) assert(tunnel_arm_sample_poll());
    assert(posted==6 && !probex_stream_has_ready_frame());
    blocked=false;
    for(unsigned i=0;i<2;i++) {
        assert(probex_stream_has_ready_frame() && !take() && reply.body_length==44);
        for(unsigned j=0;j<3;j++) assert(probex_load_le32(reply.body+16+j*12)==3*i+j+1);
        if(!i) assert(tunnel_arm_sample_poll() && posted==9);
    }
    assert(!tunnel_arm_stream_handle(&session,&stop,&reply));
    assert(probex_load_le32(reply.body)==2 && probex_load_le32(reply.body+4)==3);
    assert(probex_load_le32(reply.body+8)==1 && !tunnel_arm_sample_poll());
    assert(!tunnel_arm_stream_handle(&session,&sub,&reply));
    io_fault=true;
    assert(tunnel_arm_sample_poll() && take()==PROBER_STATUS_IO_FAULT);
    assert(!probex_stream_is_active() && !reply.body_length);
    io_fault=false;
    sub.body_length=23;
    req[17]=140;req[21]=4;
    assert(!tunnel_arm_stream_handle(&session,&sub,&reply));
    assert(tunnel_arm_sample_poll() && !take() && reply.body_length==56);
    assert(!memcmp(reply.body+16,ram+128,4) && !memcmp(reply.body+20,ram+140,4));
    probex_stream_reset();
    assert(!tunnel_arm_sample_poll());
}
int main(void) {
    memcpy(ram,"SEGGER RTT",11);
    ram[16]=1;ram[28]=128;ram[32]=16;
    for(int i=0;i<16;++i)ram[128+i]=i;
    probex_store_le32(body+4,20000000);
    body[8]=4;body[10]=1;
    assert(begin()==PROBER_STATUS_INVALID_ARGUMENT);
    body[12]=1;body[11]=128;
    assert(begin()==PROBER_STATUS_INVALID_ARGUMENT);
    body[10]=0;
    for(unsigned route=0x20;route<=0x60;route+=0x20) {
        body[11]=route;
        assert(begin()==PROBER_STATUS_INVALID_ARGUMENT);
        start.opcode=ARM_OP_RTT; start.flags=0;
        assert(begin()==PROBER_STATUS_LENGTH_MISMATCH);
        start.opcode=ARM_OP_SAMPLE_STREAM; start.flags=ARM_STREAM_FLAG_RTT;
        assert(!reads && !writes && !probex_stream_is_active());
    }
    body[10]=1;body[11]=0;
    assert(!begin() && probex_stream_owns_debug_batch() && reads==2);
    assert(begin()==PROBER_STATUS_BUSY);
    blocked=true;
    assert(!probex_stream_has_ready_frame() && reads==2);
    blocked=false;reset=true;
    assert(!probex_stream_has_ready_frame() && reads==2);
    reset=false;
    assert(!probex_stream_has_ready_frame() && reads==3);
    ram[36]=6;
    now=999;assert(!probex_stream_has_ready_frame() && reads==3);
    now=1000;assert(probex_stream_has_ready_frame() && !take());
    assert(reply.body_length==16 && !memcmp(reply.body+12,ram+128,4) && ram[40]==4);
    assert(probex_stream_has_ready_frame() && !take() && ram[40]==6 && writes==2);
    tunnel_frame_t stop=start;stop.body_length=0; stop.flags=0;
    check_stop(stop);
    assert(!probex_stream_allows_request(&start));
    assert(!tunnel_arm_stream_handle(&session,&stop,&reply));
    assert(reply.opcode==ARM_OP_SAMPLE_STREAM && reply.body_length==12);
    assert(!probex_stream_is_active() && closed==1 && probex_load_le32(reply.body+8)==6);

    assert(tunnel_arm_stream_handle(&session,&stop,&reply)==PROBER_STATUS_INVALID_STATE);
    ram[36]=2;ram[40]=14;
    assert(!begin() && probex_stream_has_ready_frame() && !take());
    assert(!memcmp(reply.body+12,(uint8_t[]){14,15,0,1},4) && ram[40]==2);
    probex_stream_reset();
    ram[36]=7;
    assert(!begin());move_buffer=true;
    assert(probex_stream_has_ready_frame() && take()==PROBER_STATUS_INVALID_STATE);
    assert(!probex_stream_is_active() && !reply.body_length && ram[40]==2 && writes==3);
    move_buffer=false;ram[28]=128;ram[36]=2;
    assert(!begin());ram[40]=3;
    assert(probex_stream_has_ready_frame() && take()==PROBER_STATUS_INVALID_STATE && writes==3);
    ram[40]=2;
    assert(!begin());ram[0]=0;
    for(unsigned i=1;i<32;i++){now+=1000;assert(!probex_stream_has_ready_frame());}
    now+=1000;
    assert(probex_stream_has_ready_frame() && take()==PROBER_STATUS_INVALID_STATE);
    ram[0]='S';assert(!begin());io_fault=true;
    assert(probex_stream_has_ready_frame() && take()==PROBER_STATUS_IO_FAULT);
    assert(!probex_stream_is_active() && writes==3);
    samples();
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)
        (path / "test.c").write_text(HARNESS)
        subprocess.run(["cc", "-O2", "-Wall", "-Werror", "-ffunction-sections",
                        "-Wl,--gc-sections", "-fsanitize=undefined", "-fno-sanitize-recover=all",
                        *(f"-I{CORE / d}" for d in INCLUDES), "test.c", "-o", "test"], cwd=tmp, check=True)
        subprocess.run(["./test"], cwd=tmp, check=True)
