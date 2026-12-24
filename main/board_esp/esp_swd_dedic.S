/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "sdkconfig.h"

#if CONFIG_PROBEX_SWD_DEDIC_READ
    .equ SWD_OE,  0x803
    .equ SWD_IN,  0x804
    .equ SWD_OUT, 0x805
    .equ MIE_BIT, 8

    .option push
    .option norvc

    .macro drive_bit bit, fold=0
    csrc SWD_OUT, s0
    .if \bit
    csrs SWD_OUT, s1
    .else
    csrc SWD_OUT, s1
    .endif
    .if \fold
    srli t1, a1, \fold
    xor  a1, a1, t1
    .else
    nop
    nop
    .endif
    csrs SWD_OUT, s0
    nop
    nop
    nop
    .endm

    .macro clock_only
    csrc SWD_OUT, s0
    nop
    nop
    nop
    csrs SWD_OUT, s0
    nop
    nop
    nop
    .endm

    /* Compare ACK to 001 (LSB first) in the original GPIO bit position.
     * Keep the raw samples for WAIT/FAULT decoding off the success path.
     * t4 masks SWDIO; the other dedicated inputs can change independently. */
    .macro read_ack failure
    csrc SWD_OUT, s0
    li   t0, 0
    li   t1, 0
    li   t3, 0
    csrs SWD_OUT, s0
    nop
    csrr t5, SWD_IN
    nop

    csrc SWD_OUT, s0
    xor  t2, t5, t4
    nop
    nop
    csrs SWD_OUT, s0
    nop
    csrr t6, SWD_IN
    nop

    csrc SWD_OUT, s0
    or   t2, t2, t6
    nop
    nop
    csrs SWD_OUT, s0
    nop
    csrr a5, SWD_IN
    nop
    or   t2, t2, a5
    and  t2, t2, t4
    bnez t2, \failure
    .endm

    /* Fold the previous sample into bit 31. Interleave independent shifts
     * and separate every CSR read from its consumer. The final XOR tracks
     * parity in bit 31. The first iteration inserts a zero pipeline seed. */
    .macro sample_bit
    csrc SWD_OUT, s0
    srl  t1, t1, s2
    srli t0, t0, 1
    slli t1, t1, 31
    csrs SWD_OUT, s0
    or   t0, t0, t1
    csrr t1, SWD_IN
    xor  t3, t3, t0
    .endm

    /* t1/t2 are disjoint set/clear masks for SWDIO only. Never clear
     * a high bit before sending another one. Prepare the next pair in
     * the high half-cycle, including the parity bit after D31. */
    .macro write_bit last=0
    csrc SWD_OUT, s0
    csrc SWD_OUT, t2
    csrs SWD_OUT, t1
    .if \last
    mv   a0, a1
    .else
    srli a0, a0, 1
    .endif
    csrs SWD_OUT, s0
    sll  t1, a0, s7
    and  t1, t1, s1
    xor  t2, t1, s1
    .endm

    .macro burst name, write, dap=0
    .section .iram1.\name,"ax",@progbits
    .balign 4
    .global \name
    .type \name, @function
    /* RV32 ABI. Preserve the burst state across the group guard in C.
     * s0/s1 are channel masks, s2 is the input channel number.
     * s3 is the byte buffer, s4 the remaining word count.
     * s5 holds only the previous MIE bit; s6 counts words in this group. */
\name:
    .if \dap
    /* One generic AP/DP read. a4=encoded header, a5=output bit, a6=ACK. */
    addi sp, sp, -48
    sw s7, 32(sp)
    sw s8, 36(sp)
    sw a4, 40(sp)
    mv s7, a5
    mv s8, a6
    li a4, 1
    .elseif \write
    addi sp, sp, -48
    sw s7, 32(sp)
    mv s7, a5                 /* Output bit may differ from input bit. */
    .else
    addi sp, sp, -32
    .endif
    sw ra, 28(sp)
    sw s0, 24(sp)
    sw s1, 20(sp)
    sw s2, 16(sp)
    sw s3, 12(sp)
    sw s4, 8(sp)
    sw s5, 4(sp)
    sw s6, 0(sp)
    mv s0, a0
    mv s1, a1
    mv s2, a2
    mv s3, a3
    mv s4, a4
    beqz s4, .Lsuccess\@

.Lgroup\@:
    li s6, 4
    bgeu s4, s6, .Llock\@
    mv s6, s4
.Llock\@:
    csrrci s5, mstatus, MIE_BIT
    andi s5, s5, MIE_BIT
    call esp_swd_dedic_active
    beqz a0, .Lfail\@

.Lword\@:
    .if \dap
    lw a0, 40(sp)
    sll t1, a0, s7
    and t1, t1, s1
    xor t2, t1, s1
    .rept 8
    write_bit
    .endr
    .elseif \write
    andi t0, s3, 3
    bnez t0, .Lunaligned\@
    lw a0, 0(s3)
    j .Lloaded\@
.Lunaligned\@:
    lbu a0, 0(s3)
    lbu t0, 1(s3)
    lbu t1, 2(s3)
    lbu t2, 3(s3)
    slli t0, t0, 8
    slli t1, t1, 16
    slli t2, t2, 24
    or a0, a0, t0
    or t1, t1, t2
    or a0, a0, t1
.Lloaded\@:
    /* AP DRW write 0xbb LSB first. Fold parity into a1 bit 0
     * in the otherwise unused slots of the first five header bits. */
    mv a1, a0
    drive_bit 1, 16
    drive_bit 1, 8
    drive_bit 0, 4
    drive_bit 1, 2
    drive_bit 1, 1
    clock_only
    drive_bit 0
    drive_bit 1
    .else
    /* AP read, A[3:2] = 3, even parity, stop, park: 0x9f LSB first. */
    drive_bit 1
    .rept 4
    clock_only
    .endr
    drive_bit 0
    clock_only
    drive_bit 1
    .endif
    csrc SWD_OE, s1
    /* Turnaround with SWDIO released. */
    csrc SWD_OUT, s0
    li   t4, 1
    sll  t4, t4, s2
    csrc SWD_OUT, s1          /* Preload idle while the output is off. */
    csrs SWD_OUT, s0
    nop
    nop
    nop
    read_ack .Lbad_ack\@
    .if \dap
    li a0, 1
    sb a0, 0(s8)             /* Keep ACK OK even if parity fails. */
    .endif
    .if \write
    /* ACK OK only. Leave SWDIO released for the second turnaround. */
    csrc SWD_OUT, s0
    sll  t1, a0, s7
    and  t1, t1, s1
    xor  t2, t1, s1
    csrs SWD_OUT, s0
    csrs SWD_OUT, t1          /* Preload D0 before enabling the driver. */
    nop
    csrs SWD_OE, s1
    .rept 31
    write_bit
    .endr
    write_bit 1
    /* Parity, then drive low for both idle clocks. */
    csrc SWD_OUT, s0
    csrc SWD_OUT, t2
    csrs SWD_OUT, t1
    nop
    csrs SWD_OUT, s0
    nop
    nop
    nop
    .else
    .rept 32
    sample_bit
    .endr
    /* D31 is still pending. Drain it while sampling parity at the same
     * offset (+2 instruction slots from rising SWCLK) as ACK and data. */
    sample_bit
    csrc SWD_OUT, s0
    srl  t1, t1, s2
    srli t3, t3, 31
    andi t1, t1, 1
    csrs SWD_OUT, s0
    andi t4, s3, 3
    bne  t1, t3, .Lerror_idle\@
    csrs SWD_OE, s1
    .endif
    /* Count the completed word while clocking two low idle bits. */
    csrc SWD_OUT, s0
    .if \write
    csrc SWD_OUT, s1
    .endif
    addi s4, s4, -1
    addi s6, s6, -1
    .if !\write
    nop
    .endif
    csrs SWD_OUT, s0
    nop
    nop
    nop
    clock_only

    .if !\write
    /* The protocol payload may be unaligned. Never issue a misaligned sw. */
    bnez t4, .Lbytes\@
    sw t0, 0(s3)
    j .Lstored\@
.Lbytes\@:
    sb t0, 0(s3)
    srli t0, t0, 8
    sb t0, 1(s3)
    srli t0, t0, 8
    sb t0, 2(s3)
    srli t0, t0, 8
    sb t0, 3(s3)
.Lstored\@:
    .endif
    addi s3, s3, 4
    bnez s6, .Lword\@
    /* SWCLK high, SWDIO driven low. Restore only MIE and leave a
     * scheduling point before masking for the next group. */
    csrs mstatus, s5
    bnez s4, .Lgroup\@
.Lsuccess\@:
    li a0, 1
    j .Lreturn\@

.Lbad_ack\@:
    .if \dap
    /* Report all three bits, including invalid target responses. */
    and a0, t5, t4
    and a1, t6, t4
    and a2, a5, t4
    srl a0, a0, s2
    srl a1, a1, s2
    srl a2, a2, s2
    slli a1, a1, 1
    slli a2, a2, 2
    or a0, a0, a1
    or a0, a0, a2
    sb a0, 0(s8)
    .endif
    /* WAIT (010) and FAULT (100) both have bit 0 clear and bits 1/2
     * different. Other responses must leave the host driver released. */
    and  t5, t5, t4
    bnez t5, .Lunknown\@
    xor  t2, t6, a5
    and  t2, t2, t4
    bnez t2, .Lwait_fault\@
.Lunknown\@:
    /* Unknown ACK: do not drive during a possible target data phase. */
    li t4, 34
.Lrelease\@:
    clock_only
    addi t4, t4, -1
    bnez t4, .Lrelease\@
    j .Lfail\@
.Lwait_fault\@:
    /* Native DRW uses the same non-ORUN request as the SPI2 path. */
    clock_only
.Lerror_idle\@:
    csrc SWD_OUT, s1
    csrs SWD_OE, s1
    .rept 8
    clock_only
    .endr
.Lfail\@:
    csrs mstatus, s5
    li a0, 0
.Lreturn\@:
    lw s6, 0(sp)
    lw s5, 4(sp)
    lw s4, 8(sp)
    lw s3, 12(sp)
    lw s2, 16(sp)
    lw s1, 20(sp)
    lw s0, 24(sp)
    lw ra, 28(sp)
    .if \dap
    lw s8, 36(sp)
    .endif
    .if \write + \dap
    lw s7, 32(sp)
    addi sp, sp, 48
    .else
    addi sp, sp, 32
    .endif
    ret
    .size \name, .-\name
    .endm

    burst swd_dedic_read_burst, 0
    burst swd_dedic_dap_read, 0, 1
#if CONFIG_PROBEX_SWD_DEDIC_WRITE
    burst swd_dedic_write_burst, 1
#endif
    .option pop
#endif
