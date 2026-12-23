/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBER_MEMORY_H
#define PROBER_MEMORY_H

#include <stddef.h>

/*
 * Project-owned memory primitives for the USB and tunnel hot paths.
 *
 * The HPM port supplies these functions with ILM-resident assembly. Other
 * ports use the portable C implementation through the same declarations.
 */
void *probex_memcpy(void *destination, const void *source, size_t length);
void *probex_memset(void *destination, int value, size_t length);

#endif
