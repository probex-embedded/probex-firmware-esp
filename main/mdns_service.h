/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_ESP_MDNS_SERVICE_H
#define PROBEX_ESP_MDNS_SERVICE_H

#include <stdint.h>

void probex_mdns_start(const char *hostname, const char *serial, uint16_t tcp_port);

#endif
