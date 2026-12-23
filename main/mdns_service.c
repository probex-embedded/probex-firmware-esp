/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mdns_service.h"

#include "esp_log.h"
#include "mdns.h"
#include "sdkconfig.h"

static const char *TAG = "probex_mdns";
static bool s_started;

void probex_mdns_start(const char *hostname, const char *serial, uint16_t tcp_port)
{
    if (s_started || !hostname || !serial) {
        return;
    }
    if (mdns_init() != ESP_OK) {
        ESP_LOGW(TAG, "mDNS init failed");
        return;
    }


#if CONFIG_IDF_TARGET_ESP32C6
    const char *board = "esp32c6";
#else
    const char *board = "esp32";
#endif
    mdns_txt_item_t txt[] = {
        {"board", board},
        {"proto", "2.0"},
        {"serial", serial},
    };
    if (mdns_hostname_set(hostname) != ESP_OK || mdns_instance_name_set(serial) != ESP_OK ||
        mdns_service_add(serial, "_probex", "_tcp", tcp_port, txt, sizeof(txt) / sizeof(txt[0])) != ESP_OK) {
        ESP_LOGW(TAG, "ProbeX mDNS service registration failed");
        mdns_free();
        return;
    }
    s_started = true;
    ESP_LOGI(TAG, "mDNS advertising tcp://%s.local:%u (_probex._tcp)", hostname, tcp_port);
}
