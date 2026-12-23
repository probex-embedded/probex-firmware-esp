/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "probex_pal.h"

#include "esp_attr.h"
#include "esp_clk_tree.h"
#include "esp_cpu.h"
#include "esp_mac.h"
#include "esp_private/esp_clk.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

IRAM_ATTR uint32_t probex_esp_cycle_count(void)
{
    return (uint32_t)esp_cpu_get_cycle_count();
}

/* Sample/deadline timestamps use the full ESP timer, in nominal CPU-cycle
 * units (1 us resolution). Short wire delays still read the native PCCR. */
IRAM_ATTR uint64_t probex_esp_cycles64_now(void)
{
    return (uint64_t)esp_timer_get_time() * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
}

#define PROBEX_FAULT_MAGIC 0x50584553U /* "PXES" */

typedef struct {
    uint32_t magic;
    uint32_t cause;
    uint32_t pc;
    uint32_t value;
} probex_fault_record_t;

RTC_NOINIT_ATTR static probex_fault_record_t s_fault_record;
static bool s_reset_flags_taken;

uint32_t probex_pal_cycles_hz(void)
{
    return (uint32_t)esp_clk_cpu_freq();
}

uint64_t probex_pal_timer_ticks(void)
{
    return (uint64_t)esp_timer_get_time();
}

uint32_t probex_pal_timer_hz(void)
{
    return 1000000U;
}

uint32_t probex_pal_take_reset_flags(void)
{
    if (s_reset_flags_taken) {
        return 0U;
    }
    s_reset_flags_taken = true;

    const esp_reset_reason_t reason = esp_reset_reason();
    uint32_t flags = 0U;
    switch (reason) {
    case ESP_RST_POWERON:
        flags = PROBEX_RESET_REASON_POWER_ON;
        break;
    case ESP_RST_BROWNOUT:
        flags = PROBEX_RESET_REASON_BROWNOUT;
        break;
    case ESP_RST_EXT:
        flags = PROBEX_RESET_REASON_PIN;
        break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
        flags = PROBEX_RESET_REASON_WATCHDOG;
        break;
    case ESP_RST_SW:
        flags = PROBEX_RESET_REASON_SOFTWARE;
        break;
    case ESP_RST_PANIC:
        flags = PROBEX_RESET_REASON_LOCKUP;
        break;
    default:
        flags = PROBEX_RESET_REASON_POWER_ON;
        break;
    }
    return flags;
}

bool probex_pal_fault_read(uint32_t *cause, uint32_t *pc, uint32_t *value, bool clear)
{
    if (s_fault_record.magic != PROBEX_FAULT_MAGIC) {
        return false;
    }
    if (cause) {
        *cause = s_fault_record.cause;
    }
    if (pc) {
        *pc = s_fault_record.pc;
    }
    if (value) {
        *value = s_fault_record.value;
    }
    if (clear) {
        s_fault_record.magic = 0U;
    }
    return true;
}

void probex_pal_fault_write(uint32_t cause, uint32_t pc, uint32_t value)
{
    s_fault_record.magic = PROBEX_FAULT_MAGIC;
    s_fault_record.cause = cause;
    s_fault_record.pc = pc;
    s_fault_record.value = value;
}

size_t probex_pal_read_uid_words(uint32_t *words, size_t max_words)
{
    if (!words || max_words == 0U) {
        return 0U;
    }
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        return 0U;
    }
    words[0] = ((uint32_t)mac[0] << 24) | ((uint32_t)mac[1] << 16) |
               ((uint32_t)mac[2] << 8) | (uint32_t)mac[3];
    if (max_words >= 2U) {
        words[1] = ((uint32_t)mac[4] << 8) | (uint32_t)mac[5];
        return 2U;
    }
    return 1U;
}

void probex_pal_watchdog_start(void)
{
    (void)esp_task_wdt_add(NULL);
}

void probex_pal_watchdog_kick(void)
{
    (void)esp_task_wdt_reset();
}

void probex_pal_usb_hw_init(uint8_t busid, uintptr_t *reg_base)
{
    (void)busid;
    if (reg_base) {
        *reg_base = 0U;
    }
}

_Noreturn void probex_pal_fatal_reset(uint32_t cause, uint32_t pc, uint32_t value)
{
    probex_pal_fault_write(cause, pc, value);
    esp_restart();
}

_Noreturn void probex_fatal_reset(uint32_t cause, uint32_t pc, uint32_t value)
{
    probex_pal_fatal_reset(cause, pc, value);
}

void probex_watchdog_progress(void)
{
    probex_pal_watchdog_kick();
}
