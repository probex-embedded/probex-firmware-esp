/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBER_LAYOUT_H
#define PROBER_LAYOUT_H

#include <stddef.h>

#include "probex_features.h"
#include "probex_pal.h"

#ifndef MIN
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif

#ifndef MAX
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#endif

/*
 * Keep `-O3` scoped only to the inner wire-shift loops so the compiler
 * does not inline cold control logic into fast RAM.
 */
#if defined(__GNUC__) && !defined(__clang__)
#define PROBER_FUNCTION_OPTIMIZE_O3 __attribute__((optimize("O3")))
#else
#define PROBER_FUNCTION_OPTIMIZE_O3
#endif

#define PROBER_LAYOUT_ASSERT_SIZE(type, expected) _Static_assert(sizeof(type) == (expected), #type " has an unexpected size")
#define PROBER_LAYOUT_ASSERT_ALIGN(type, expected) _Static_assert(_Alignof(type) == (expected), #type " has an unexpected alignment")
#define PROBER_LAYOUT_ASSERT_OFFSET(type, member, expected) \
    _Static_assert(offsetof(type, member) == (expected), #type "." #member " has an unexpected offset")
#define PROBER_LAYOUT_ASSERT_ADJACENT(type, first, second) \
    _Static_assert(offsetof(type, first) + sizeof(((type *)0)->first) == offsetof(type, second), #type "." #first " and " #second " must be adjacent")
#define PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(type, last) \
    _Static_assert(offsetof(type, last) + sizeof(((type *)0)->last) == sizeof(type), #type " has tail padding after " #last)

#endif
