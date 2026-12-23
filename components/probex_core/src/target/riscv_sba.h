/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef RISCV_SBA_H
#define RISCV_SBA_H

/* System Bus Access Control and Status register in the RISC-V Debug Module. */
#define SBCS_SBVERSION_MASK  (7UL << 29)
#define SBCS_SBBUSYERROR     (1UL << 22)
#define SBCS_SBBUSY          (1UL << 21)
#define SBCS_SBREADONADDR    (1UL << 20)
#define SBCS_SBACCESS_SHIFT  17U
#define SBCS_SBAUTOINCREMENT (1UL << 16)
#define SBCS_SBREADONDATA    (1UL << 15)
#define SBCS_SBERROR_MASK    (7UL << 12)
#define SBCS_AUTONOMOUS_MASK (SBCS_SBREADONADDR | SBCS_SBAUTOINCREMENT | SBCS_SBREADONDATA)
#define SBCS_SBASIZE_MASK    (0x7FUL << 5)
#define SBCS_SBACCESS128     (1UL << 4)
#define SBCS_SBACCESS64      (1UL << 3)
#define SBCS_SBACCESS32      (1UL << 2)
#define SBCS_SBACCESS16      (1UL << 1)
#define SBCS_SBACCESS8       (1UL << 0)
#define SBCS_SBVERSION_1     1U

#define RISCV_SBA_POLL_LIMIT 1024U

#endif
