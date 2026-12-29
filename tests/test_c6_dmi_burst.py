#!/usr/bin/env python3
"""Exercise the C6 SBA/DTM read loop and PARLIO DMA against a pipelined TAP."""
from pathlib import Path
import subprocess
import tempfile

from test_c6_arm_session import functions
from test_c6_phy import BOARD, WIRE, PREFIX

core = BOARD.parents[1] / "components/probex_core/src"
rv = core / "target/riscv"
dtm = rv / "riscv_dtm.c"
sba = rv / "riscv_debug_sba.c"
jtag = BOARD / "esp_jtag.c"

# Decode physical rising edges. The response appears one scan after the
# request, and SBDATA0 itself holds one prefetched memory word.
peer = r"""
enum {IDLE, SELECT, CAPTURE, SHIFT, EXIT1, UPDATE};
static unsigned state, shifted, scans, reads, drains, clocks, gaps, fences;
static unsigned fail_scan, fail_ack, short_dma, revoke_dma, abort_dma;
static uint64_t request, response;
static volatile uint32_t generation;
static volatile bool emergency;
static _Atomic uint32_t epoch;
static uint32_t ram(unsigned i) {return (0xf86972b5U + i*2654435761U) ^ (i<<16);}
static bool sampled;
static bool tdo(unsigned i){(void)i;return sampled;}
static void edge(void){
    const bool tms=data[1], tdi=data[0];
    sampled=false;
    switch(state){
    case IDLE:
        if(!tms){assert(!tdi && scans);gaps++;break;}
        if(scans) assert(gaps==clocks-46U);
        gaps=0; state=SELECT; break;
    case SELECT: assert(!tms);state=CAPTURE;break;
    case CAPTURE: assert(!tms);state=SHIFT;shifted=0;request=0;break;
    case SHIFT:
        assert(tms==(shifted==40U));
        if(scans==fail_scan) response|=fail_ack;
        sampled=(response>>shifted)&1U;
        request|=(uint64_t)tdi<<shifted++;
        if(tms) state=EXIT1;
        break;
    case EXIT1: assert(tms && shifted==41);state=UPDATE;break;
    case UPDATE:
        assert(!tms);
        if(request==0) {drains++;response=0;}
        else {
            assert(request==((UINT64_C(0x3c)<<34)|1U) && !drains);
            response=(UINT64_C(0x3c)<<34)|((uint64_t)ram(reads++)<<2);
        }
        if(dmas==short_dma)bad_rx=true;
        if(dmas==revoke_dma)generation++;
        if(dmas==abort_dma)epoch++;
        state=IDLE;scans++;break;
    }
    if(pending){if(sampled)pending[rindex/8]|=1U<<(rindex%8);rindex++;}
    edges++;
}
"""
src = PREFIX[:PREFIX.index("static bool tdo(")] + peer + PREFIX[PREFIX.index("static void set("):]
src += r"""
#define PROBER_DEBUG_RAMFUNC
#include "riscv_dtm.h"
#include "riscv_debug.h"
#include "riscv_sba.h"
#include "debug_transport.h"
#define s_parlio w
#define ESP_PIN_TDI 0
#define ESP_PIN_TMS 1
#define ESP_PIN_TCK 2
#define ESP_PIN_TDO 3
static bool s_active=true,s_use_parlio=true;
static unsigned s_clock_hz, s_half_cycles=4, idle;
static bool probex_board_jtag_clock_supported(unsigned hz){return hz!=0;}
"""
src += WIRE
src += functions(jtag, "esp_jtag_parlio_execute_raw", "jtag_tick_gpio", "pack_sym", "pack_dr41",
                 "probex_board_jtag_repeat", "probex_board_jtag_execute", "esp_jtag_execute",
                 "esp_jtag_scan_rti", "probex_board_jtag_scan_dr_41_idle", "probex_wire_jtag_dmi_full",
                 "probex_wire_jtag_dmi_data", "probex_wire_jtag_dmi_status", "probex_wire_jtag_dmi_status_word",
                 "sba_burst_allowed", "probex_wire_jtag_sba_burst", "probex_board_jtag_bind_dmi_stream_backend")
internal = rv / "riscv_dtm_internal.h"
defs = internal.read_text()
src += defs[defs.index("#define RISCV_JTAG_MIN_IR_BITS"):defs.index("extern riscv_dtm_context_t")]
src += r"""
static riscv_dtm_context_t g_dtm;
static uint32_t g_dtm_activity_epoch, g_dtm_rtt_dmi_idle;
static bool g_dtm_rtt_sba_tail, g_dtm_rtt_dmi_bound;
static debug_transport_dmi_stream_t g_dtm_rtt_dmi_stream;
static unsigned resets;
static debug_transport_status_t link;
#define debug_transport_get_status() link
#define probex_watchdog_progress() ((void)0)
#define dtm_discover_dtm() PROBER_STATUS_OK
#define dtm_address_is_valid(a) ((a)<128)
#define dtm_select_ir(i) PROBER_STATUS_OK
#define dtm_dmi_additional_idle_cycles() idle
#define dtm_fixed_dmi_scanner_eligible() true
#define dtm_reset_dmi_pipeline(p) (resets++,PROBER_STATUS_OK)
#define dtm_scan_failure_status() PROBER_STATUS_IO_FAULT
#define dtm_scan_dmi_selected(...) (assert(0),PROBER_STATUS_IO_FAULT)
#define dtm_drain_busy_dmi(...) (assert(0),PROBER_STATUS_IO_FAULT)
#define jtag_gpio_rtt_read_sba(...) (assert(0),false)
#define stream_scan_41_selected(...) (assert(0),false)
#define PROBEX_RTT_DMA_SMALL_BURST_LIMIT 0U
probex_status_t debug_transport_dmi_stream_bind(debug_transport_dmi_stream_t *s){
    *s=(debug_transport_dmi_stream_t){.drive_generation=1,.emergency_disabled=&emergency,
                                    .drive_generation_source=&generation};
    assert(probex_board_jtag_bind_dmi_stream_backend(s_clock_hz,&s->backend));
    assert(!s->backend.burst);
    return PROBER_STATUS_OK;
}
static bool stream_scan_41_conservative(const uint8_t *tx,uint8_t *rx,uint32_t delay){
    fences++;
    return probex_wire_jtag_dmi_full(tx,rx,delay);
}
"""
src += functions(dtm, "dtm_record_busy_response", "dtm_stream_complete_response")
src += functions(internal, "stream_complete_response_fast", "stream_validate_response_fast", "stream_scan_41_packed_data")
src += functions(dtm, "dmi_gpio_clock", "dmi_bulk_data_idle", "dtm_rtt_use_dma_burst",
                 "dtm_stream_backend_bind", "stream_has_packed_data_scanner", "stream_select_packed_data_path",
                 "stream_publish_success_response", "unpack_stream_word", "validate_and_unpack_stream_word_aligned",
                 "store_stream_output_word", "pack_stream_request_words", "jtag_dmi_burst_result", "jtag_dmi_burst",
                 "stream_scan_sba_read_fenced", "dtm_dmi_stream_read32", "riscv_dtm_dmi_stream_read32")
src += r"""
/* The SBA setup and cleanup registers are modeled independently of DR41. */
static struct {riscv_debug_info_t info;} g_rd_debug;
static bool g_rd_rtt_metadata_configuration,g_rd_rtt_chain_active,g_rd_rtt_chain_status_valid,g_rd_rtt_chain_needs_cleanup;
static unsigned setups,closed,stopped,polled,sticky;
#define DMI_DM_SBDATA0 0x3cU
#define DMI_DM_SBCS 0x38U
#define FAST_SBA_BUSY_RETRY_LIMIT 2U
#define rd_validate_sba_memory_request(...) PROBER_STATUS_OK
#define rd_memory_range_fits_sba(a,n) ((a)==0x20000000U && (n)<=4096)
#define riscv_dtm_get_info(i) (*(i)=g_dtm.info,PROBER_STATUS_OK)
#define rd_configure_sba(...) PROBER_STATUS_OK
#define rd_write_sba_address(a) (assert((a)==0x20000000U),++setups,PROBER_STATUS_OK)
#define rd_disable_sba_streaming(w) (++closed,PROBER_STATUS_OK)
#define rd_dmi_write(a,v) (assert((a)==0x38 && !((v)&SBCS_AUTONOMOUS_MASK)),++stopped,PROBER_STATUS_OK)
#define rd_dmi_read(a,p) (assert((a)==0x3c && stopped && drains==1),*(p)=ram(reads),PROBER_STATUS_OK)
#define rd_store_le_value(p,w,v) probex_store_le32(p,v)
#define rd_set_last_memory_path(...) ((void)0)
#define sba_read_memory_basic(...) (assert(0),PROBER_STATUS_IO_FAULT)
#define sba_read_memory_pipeline(...) (assert(0),PROBER_STATUS_IO_FAULT)
#define rd_rtt_read_and_check(...) (assert(0),PROBER_STATUS_IO_FAULT)
#define rtt_read_issue_address(...) (assert(0),PROBER_STATUS_IO_FAULT)
static probex_status_t rd_wait_sba_ready(uint32_t *sbcs){
    *sbcs=(2U<<SBCS_SBACCESS_SHIFT)|SBCS_AUTONOMOUS_MASK;
    if(reads && sticky){*sbcs|=sticky;sticky=0;}
    return PROBER_STATUS_OK;
}
static probex_status_t poll_all(uint8_t *dst,size_t count,uint32_t *sbcs){
    assert(setups==2 && !polled++);
    for(unsigned i=0;i<count;i++)probex_store_le32(dst+i*4,ram(i));
    *sbcs=0;
    return PROBER_STATUS_OK;
}
#define riscv_dtm_dmi_stream_read32_polled(a,p,n,b,c,d,e,f,s) poll_all(p,n,s)
"""
src += functions(sba, "rd_sbaccess_encoding", "rd_sbaccess_support_bit", "rd_sba_config_value",
                 "rd_map_sba_error", "sba_read_memory_stream_burst", "sba_read_memory_bounded", "rd_sba_read_memory")
src += functions(rv/"riscv_debug.c", "riscv_debug_read_ram_sba32", "riscv_debug_read_memory_sba")
src += r"""
#include "tunnel_riscv_debug.h"
#define probex_memcpy memcpy
#define rd_try_wch_sdi_aligned_memory(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define rd_try_wch_pair_memory(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define rd_abstract_memory_transfer(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define riscv_debug_read_memory_progbuf(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define riscv_debug_read_memory_abstract(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define riscv_debug_write_memory_progbuf(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define riscv_debug_write_memory_abstract(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define riscv_debug_write_memory_sba(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
#define riscv_debug_write_memory(...) (assert(0),PROBER_STATUS_UNAVAILABLE)
static struct {bool active;} g_trv_periodic_stream,g_trv_periodic_block_stream,g_trv_periodic_region_stream;
static struct {_Alignas(16) uint8_t memory[RISCV_DEBUG_MAX_MEMORY_TRANSFER];} g_tunnel_workspace;
static unsigned exact_calls;
#define riscv_debug_memory_exact_sba(...) (++exact_calls)
#define trv_reply_status(reply,opcode,code) ((reply)->body_length=0,(code))
"""
src += functions(rv/"riscv_debug.c", "riscv_debug_read_memory")
src += functions(core/"protocol/riscv/tunnel_riscv_memory.c", "validate_memory_wire_request", "trv_handle_memory")
protocol = core / "protocol/riscv"
layout = (protocol / "tunnel_riscv_internal.h").read_text()
src += "\n".join(line for line in layout.splitlines() if line.startswith("#define RISCV_DEBUG_STREAM_")) + "\n"
src += layout[layout.index("typedef struct memory_read_stream {"):layout.index("PROBER_LAYOUT_ASSERT_SIZE(memory_read_stream_t")]
src += r"""
static memory_read_stream_t g_trv_read_stream;
static uint8_t g_trv_last_stream_opcode;
#define touch_read_stream_deadline() ((void)0)
"""
src += functions(protocol / "tunnel_riscv_monitor.c", "emit_memory_read_stream_chunk", "trv_handle_memory_read_stream")
src += r"""
static _Alignas(4) uint8_t out[4104];
static void start(unsigned mhz,unsigned delay){
    w=(esp_parlio_wire_t){.clk=2,.d0=0,.d1=1,.sense=3,.initialized=true};
    for(unsigned i=0;i<WIRE_LENGTHS;++i)w.delim[i]=wire_block_clocks(i)/8;
    s_clock_hz=mhz*1000000U;idle=delay;clocks=46U+idle;
    if(mhz>=8)clocks=(clocks+7U)&~7U;
    link=(debug_transport_status_t){.type=DEBUG_TRANSPORT_JTAG_GPIO,.clock_hz=s_clock_hz,.configured=true};
    g_dtm=(riscv_dtm_context_t){.info={.version=1,.abits=7}};
    g_rd_debug.info=(riscv_debug_info_t){.capabilities=RISCV_DEBUG_CAP_MEMORY_SBA,.sbaccess_mask=SBCS_SBACCESS32};
    memset(data,0,sizeof data);memset(out,0xa5,sizeof out);
    pending=NULL;gpio=bad_rx=padded_rx=cancel_after_dma=emergency=false;
    edges=gpio_edges=dmas=stops=state=scans=reads=drains=fences=resets=gaps=0;
    setups=closed=stopped=polled=sticky=0;
    fail_scan=short_dma=revoke_dma=abort_dma=UINT32_MAX;
    generation=epoch=1;response=0;
}
static unsigned groups(unsigned n){
    unsigned total=0;
    for(unsigned size=WIRE_DMI_MAX_FRAMES;size;size/=2){total+=n/size;n%=size;}
    return total;
}
static void check_protocol(uint8_t op){
    uint8_t body[11]={4,64};
    probex_store_le64(body+3,0x20000000U);
    tunnel_frame_t req={.body=body,.body_length=11,.opcode=op};
    tunnel_reply_t reply={0};
    start(20,2);
    assert(trv_handle_memory(&req,&reply,255)==PROBER_STATUS_OVERFLOW && !edges);
    assert(!trv_handle_memory(&req,&reply,256));
    assert(reply.body_length==256 && dmas==5+groups(59));
    for(unsigned i=0;i<64;i++)assert(probex_load_le32(reply.body+i*4)==ram(i));
    start(20,2);
    fail_scan=0;fail_ack=3;
    assert(trv_handle_memory(&req,&reply,256)==PROBER_STATUS_IO_FAULT);
    assert(!reply.body_length && dmas==1 && resets==1 && setups==1 && closed==1);
    start(20,2);
    body[0]|=RISCV_DEBUG_MEMORY_EXACT_FLAG;
    exact_calls=0;
    assert(!trv_handle_memory(&req,&reply,512));
    assert(exact_calls==1 && !edges && !setups);
}
static void check_stream(void){
    uint8_t body[23]={4};
    probex_store_le32(body+3,256);
    probex_store_le32(body+7,2);
    probex_store_le32(body+11,256);
    probex_store_le64(body+15,0x20000000U);
    tunnel_frame_t req={.body=body,.body_length=23,.opcode=RISCV_DEBUG_OP_READ_MEMORY_STREAM};
    tunnel_reply_t reply={0};
    start(20,2);
    assert(!trv_handle_memory_read_stream(&req,&reply,266));
    assert(reply.body_length==266 && dmas==5+groups(59) && g_trv_read_stream.active);
    for(unsigned i=0;i<64;i++)assert(probex_load_le32(reply.body+10+i*4)==ram(i));
    /* A short receive in the next span cannot publish a partial chunk. */
    start(20,2);short_dma=5;
    assert(emit_memory_read_stream_chunk(&reply)==PROBER_STATUS_IO_FAULT);
    assert(reply.body_length==10 && !g_trv_read_stream.active && setups==1 && dmas==5);
    assert(probex_load_le16(reply.body)==1 && probex_load_le64(reply.body+2)==256);
}
static void check_read(unsigned mhz,unsigned delay,unsigned words,bool ram_path,unsigned offset){
    start(mhz,delay);
    uint8_t *dst=out+4+offset;
    probex_status_t status=ram_path ? riscv_debug_read_ram_sba32(0x20000000U,dst,words*4)
                                     : riscv_debug_read_memory_sba(0x20000000U,4,dst,words*4);
    assert(status==0 && setups==1 && closed==1 && stopped==1 && !resets);
    assert(reads==words-1 && drains==1 && scans==words && state==IDLE);
    for(unsigned i=0;i<words;i++)assert(probex_load_le32(dst+i*4)==ram(i));
    assert(dst[-1]==0xa5 && dst[words*4]==0xa5);
    unsigned prefix=mhz==20 ? MIN(3U,words-2) : 0;
    unsigned middle=words-2-prefix;
    bool eligible=ram_path && mhz>=8 && delay<=18;
    assert(fences==prefix+(mhz==20 && words<=4));
    assert(dmas==2+prefix+(eligible?groups(middle):middle));
    assert(edges==clocks*(words-1)+(mhz>=8?48:46));
    if(words==64 && mhz==20 && delay==2 && ram_path && !offset)
        printf("64 words, max %u frames: %u DMA pairs in data scans, %u fences\n",WIRE_DMI_MAX_FRAMES,dmas,fences);
}
int main(void){
    check_protocol(RISCV_DEBUG_OP_READ_MEMORY);
    check_protocol(RISCV_DEBUG_OP_READ_MEMORY_SBA);
    check_stream();
    for(unsigned n=2;n<=68;n++){
        check_read(20,2,n,true,0);
        check_read(15,7,n,true,0);
        check_read(8,18,n,true,0);
    }
    check_read(20,0,1020,true,0);
    check_read(20,19,32,true,0);
    check_read(20,2,32,false,0);
    for(unsigned delay=0;delay<=19;delay++)
        check_read(20,delay,32,true,1+delay%3);
    check_read(5,2,32,true,0);
    if(WIRE_DMI_MAX_FRAMES==1)return 0;

    const unsigned batch=WIRE_DMI_MAX_FRAMES;
    for(unsigned ack=1;ack<4;ack++){
        for(unsigned pos=0;pos<batch;pos++){
            start(20,2);
            fail_scan=4+batch+pos;fail_ack=ack;
            assert(riscv_debug_read_ram_sba32(0x20000000U,out,256)==PROBER_STATUS_IO_FAULT);
            assert(scans==4+2*batch && dmas==6 && !drains && setups==1 && closed==1 && resets==1);
            assert(g_dtm.info.last_dmi_response==ack && g_dtm.info.busy_response_count==(ack==3));
            for(unsigned i=0;i<fail_scan-1;i++)assert(probex_load_le32(out+4*i)==ram(i));
            assert(probex_load_le32(out+4*(fail_scan-1))==0xa5a5a5a5);
        }
    }
    start(20,2);short_dma=6;
    assert(riscv_debug_read_ram_sba32(0x20000000U,out,256)==PROBER_STATUS_IO_FAULT);
    assert(dmas==6 && stops==1 && setups==1 && closed==1 && !drains);
    start(20,2);sticky=7U<<12;
    assert(riscv_debug_read_ram_sba32(0x20000000U,out,256)==PROBER_STATUS_IO_FAULT);
    assert(setups==1 && closed==1 && !stopped && !polled);
    start(20,2);sticky=SBCS_SBBUSYERROR;
    assert(!riscv_debug_read_ram_sba32(0x20000000U,out,256));
    assert(setups==2 && polled==1 && stopped && closed==1);

    debug_transport_dmi_stream_t stream;
    start(20,2);
    assert(!debug_transport_dmi_stream_bind(&stream));
#define BURST() probex_wire_jtag_sba_burst(NULL,out,32,0xf0,2,&stream,&epoch,1)
    const uint64_t failed=UINT64_C(4)<<32;
    assert(probex_wire_jtag_sba_burst(out,NULL,8,0xf0,2,&stream,NULL,0)==failed);
    assert(probex_wire_jtag_sba_burst(NULL,out,8,0xe0,2,&stream,NULL,0)==failed);
    emergency=true;assert(BURST()==failed && !edges);
    emergency=false;epoch=2;assert(BURST()==failed && !edges);
    for(unsigned fault=0;fault<5;fault++){
        start(20,2);
        if(fault==0)revoke_dma=2;
        if(fault==1)abort_dma=2;
        if(fault==2)short_dma=2;
        if(fault==3)cancel_after_dma=true;
        if(fault==4){fail_scan=batch+1;fail_ack=3;}
        uint64_t result=BURST();
        assert((result>>32)==(fault==4?3:4));
        assert((uint32_t)result==(fault==3?0:batch+(fault==4)));
        assert(dmas==(fault==3?1:2) && scans==batch*dmas && !drains);
    }
    puts("C6 RAM burst: TAP, DMI pipeline, SBA tail, guards, sticky errors and no replay passed");
}
"""

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp)/"burst.c"
        source.write_text(src)
        (Path(tmp)/"probex_pal.h").write_text("/* no ESP-IDF on host */\n")
        includes = [tmp] + [str(core / d) for d in ("runtime", "protocol", "jtag", "target", "target/riscv")]
        for limit in (1, 2, 4, 8):
            binary = Path(tmp)/"burst"
            subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                            "-fsanitize=undefined", "-fno-sanitize-recover=undefined",
                            f"-DCONFIG_PROBEX_JTAG_RAM_BURST_{limit}=1",
                            *["-I"+i for i in includes], str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
