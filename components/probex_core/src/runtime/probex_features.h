/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_FEATURES_H
#define PROBEX_FEATURES_H

/*
 * Compile-time protocol/transport capability switches.
 * All target families default to enabled so shipping HPM builds retain zero
 * indirection or dead code differences; constrained or specialized MCU ports
 * may disable unused transports cleanly without maintaining link stubs.
 */
#ifndef PROBEX_ENABLE_ARM
#define PROBEX_ENABLE_ARM 1
#endif

#ifndef PROBEX_ENABLE_RISCV
#define PROBEX_ENABLE_RISCV 1
#endif

#ifndef PROBEX_ENABLE_WCH
#define PROBEX_ENABLE_WCH 1
#endif

#ifndef PROBEX_ENABLE_CJTAG
#define PROBEX_ENABLE_CJTAG 1
#endif

#ifndef PROBEX_ENABLE_CUSTOM_TUNNELS
#define PROBEX_ENABLE_CUSTOM_TUNNELS 0
#endif

#endif /* PROBEX_FEATURES_H */
