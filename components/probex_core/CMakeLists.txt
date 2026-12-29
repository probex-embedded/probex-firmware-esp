set(PROBEX_CORE_SRCS
    "src/runtime/probex_sched.c"
    "src/runtime/probex_stream.c"
    "src/runtime/probex_memory.c"
    "src/jtag/jtag_gpio.c"
    "src/jtag/jtag_tap.c"
    "src/protocol/tunnel_frame.c"
    "src/protocol/tunnel_dispatch.c"
    "src/protocol/tunnel_control.c"
    "src/protocol/tunnel_arm.c"
    "src/protocol/tunnel_arm_monitor.c"
    "src/protocol/tunnel_arm_native.c"
    "src/protocol/tunnel_jtag.c"
    "src/protocol/tunnel_wch.c"
    "src/protocol/tunnel_reset.c"
    "src/protocol/tunnel_spi.c"
    "src/protocol/p5_protocol.c"
    "src/protocol/riscv/tunnel_riscv.c"
    "src/protocol/riscv/tunnel_riscv_memory.c"
    "src/protocol/riscv/tunnel_riscv_monitor.c"
    "src/protocol/riscv/tunnel_rv32_native.c"
    "src/target/debug_transport.c"
    "src/target/arm_dap.c"
    "src/target/arm_jtag.c"
    "src/target/swd_wire.c"
    "src/target/wch_sdi.c"
    "src/target/wch_rvswd.c"
    "src/target/reset_transaction.c"
    "src/target/probex_pin_arbiter.c"
    "src/target/riscv/riscv_debug.c"
    "src/target/riscv/riscv_debug_reset.c"
    "src/target/riscv/riscv_debug_sba.c"
    "src/target/riscv/riscv_debug_progbuf.c"
    "src/target/riscv/riscv_debug_trigger.c"
    "src/target/riscv/riscv_dtm.c"
    "src/target/riscv/riscv_dtm_batch.c"
    "src/usb/probex_vendor_tx_slots.c"
    "src/usb/esp_usb_diag_stub.c"
    "src/network/tcp_server.c"
)

set(PROBEX_CORE_INC
    "src"
    "src/runtime"
    "src/platform"
    "src/jtag"
    "src/protocol"
    "src/protocol/riscv"
    "src/target"
    "src/target/riscv"
    "src/usb"
    "src/network"
    "src/transport"
    "${CMAKE_CURRENT_BINARY_DIR}/generated"
)

execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/../.."
    OUTPUT_VARIABLE PROBEX_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT PROBEX_GIT_SHA)
    set(PROBEX_GIT_SHA "dev")
endif()
string(TIMESTAMP PROBEX_BUILD_UTC "%Y-%m-%dT%H:%M:%SZ" UTC)

if(CONFIG_IDF_TARGET_ESP32C6)
    set(PROBEX_PROFILE "esp32c6-wifi")
    set(PROBEX_PROFILE_ID 16)
    set(PROBEX_JTAG_MAX_HZ 20000000)
    if(CONFIG_PROBEX_PIN_DATA_NOE LESS 0)
        set(PROBEX_CJTAG_MAX_HZ 1000000)
    else()
        set(PROBEX_CJTAG_MAX_HZ 0)
    endif()
else()
    set(PROBEX_PROFILE "esp32-wifi")
    set(PROBEX_PROFILE_ID 15)
    set(PROBEX_JTAG_MAX_HZ 20000000)
    set(PROBEX_CJTAG_MAX_HZ 20000000)
endif()

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    configure_file(
        "${CMAKE_CURRENT_LIST_DIR}/probex_build_info.h.in"
        "${CMAKE_CURRENT_BINARY_DIR}/generated/probex_build_info.h"
        @ONLY
    )
endif()

idf_component_register(
    SRCS ${PROBEX_CORE_SRCS}
    INCLUDE_DIRS ${PROBEX_CORE_INC}
    REQUIRES lwip esp_rom esp_system esp_timer freertos
)

if(CMAKE_BUILD_EARLY_EXPANSION)
    return()
endif()

if(NOT DEFINED CONFIG_PROBEX_TCP_PORT)
    set(CONFIG_PROBEX_TCP_PORT 7799)
endif()
if(NOT DEFINED CONFIG_PROBEX_MAX_WIRE_PAYLOAD)
    if(CONFIG_IDF_TARGET_ESP32C6)
        set(CONFIG_PROBEX_MAX_WIRE_PAYLOAD 4092)
    else()
        set(CONFIG_PROBEX_MAX_WIRE_PAYLOAD 8180)
    endif()
endif()

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    PROBEX_DUAL_TRANSPORT=1
    PROBEX_ETH_P5=1
    PROBEX_ENABLE_CUSTOM_TUNNELS=1
    PROBEX_ENABLE_SPI0_DMA=1
    PROBEX_ETH_EXTERNAL_SPI1=1
    PROBEX_SPI_NO_CONFIG_IO=1
    PROBEX_ENABLE_ARM=1
    PROBEX_ENABLE_ARM_NATIVE_DEBUG=1
    PROBEX_ARM_MEM_PIPELINE=1 PROBEX_ARM_APV2_BLOCK=1
    PROBEX_ENABLE_RV32_NATIVE_DEBUG=1 PROBEX_DM_CAPTURE_PIPELINE=1
    PROBEX_ENABLE_WCH=1
    PROBEX_ENABLE_CJTAG=1
    PROBEX_ESP_WCH_CLKS=1
    PROBEX_DISABLE_QSPI=1
    PROBEX_TCP_PORT=${CONFIG_PROBEX_TCP_PORT}
    PROBER_MAX_WIRE_PAYLOAD=${CONFIG_PROBEX_MAX_WIRE_PAYLOAD}
    PROBER_USB_PRODUCT="ProbeX ESP Wi-Fi"
    PROBER_USB_SERIAL_PREFIX="PXESP-"
)
if(CONFIG_PROBEX_SWD_DIAGNOSTICS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE PROBEX_SWD_DIAGNOSTICS=1)
endif()
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
