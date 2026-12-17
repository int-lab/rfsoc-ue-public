/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_start.S: R5: reset and exception entry (lockstep Cortex-R5F, no vendor start-up code).
 */
/* No Xilinx BSP: this file + r5_mpu.c replace boot.S / xil-crt0.S of the standalone BSP for this firmware.
 * Order: caches + MPU off -> zero ALL of BTCM's bss / stack / trace area (TCM ECC: every word is written before it is
 * read, as the FSBL does for a cold TCM) -> per-mode stacks -> VFP on -> r5_mpu_init (C) -> main. */
    .syntax unified
    .arm

    .section .vectors, "ax"
    .global _vectors
_vectors:
    ldr pc, =_reset
    ldr pc, =_undef
    ldr pc, =_svc
    ldr pc, =_pabt
    ldr pc, =_dabt
    nop
    ldr pc, =_irq
    ldr pc, =_fiq
    .ltorg

    .text
    .arm
    .global _reset
    .type _reset, %function
_reset:
    cpsid if
    /* SCTLR: MPU (M, bit 0), D-cache (C, bit 2), I-cache (I, bit 12) off; low vectors (V, bit 13 = 0) */
    mrc p15, 0, r0, c1, c0, 0
    bic r0, r0, #0x1
    bic r0, r0, #0x4
    bic r0, r0, #0x1000
    bic r0, r0, #0x2000
    dsb
    mcr p15, 0, r0, c1, c0, 0
    isb
    /* invalidate I-cache and D-cache (Cortex-R5 TRM: c7,c5,0 = ICIALLU; c15,c5,0 = invalidate all data cache) */
    mov r0, #0
    mcr p15, 0, r0, c7, c5, 0
    mcr p15, 0, r0, c15, c5, 0
    dsb
    isb

    /* zero BTCM from __zero_start to __zero_end (bss, trace buffer, stacks): word writes initialise TCM ECC */
    ldr r0, =__zero_start
    ldr r1, =__zero_end
    mov r2, #0
    mov r3, #0
1:  cmp r0, r1
    strdlo r2, r3, [r0], #8
    blo 1b

    /* one stack per mode (ARM modes: FIQ 0x11, IRQ 0x12, SVC 0x13, ABT 0x17, UND 0x1B, SYS 0x1F); IRQ/FIQ stay masked */
    cps #0x11
    ldr sp, =__stack_fiq_top
    cps #0x12
    ldr sp, =__stack_irq_top
    cps #0x17
    ldr sp, =__stack_abt_top
    cps #0x1B
    ldr sp, =__stack_und_top
    cps #0x13
    ldr sp, =__stack_svc_top
    cps #0x1F
    ldr sp, =__stack_sys_top

    /* VFP: CPACR cp10 / cp11 full access, then FPEXC.EN */
    mrc p15, 0, r0, c1, c0, 2
    orr r0, r0, #(0xF << 20)
    mcr p15, 0, r0, c1, c0, 2
    isb
    mov r0, #0x40000000
    vmsr fpexc, r0

    bl r5_mpu_init          /* regions + caches on (C, r5_mpu.c) */
    bl r5_pmu_init
    bl main
2:  wfi
    b 2b

    /* ---- IRQ: non-nested, VFP caller-saved state saved (the handlers are C and may use d0-d7) */
    .global _irq
_irq:
    sub lr, lr, #4
    push {r0-r3, r12, lr}           /* 24 B: sp stays 8-aligned */
    vmrs r0, fpscr
    push {r0, r1}                   /* 8 B */
    vpush {d0-d7}                   /* 64 B */
    bl r5_irq_dispatch
    vpop {d0-d7}
    pop {r0, r1}
    vmsr fpscr, r0
    ldmfd sp!, {r0-r3, r12, pc}^

    /* ---- every other exception: record which and the faulting address, then stop (the A53 sees the heartbeat stop) */
_undef: mov r0, #1
        b _fault
_svc:   mov r0, #2
        b _fault
_pabt:  mov r0, #3
        b _fault
_dabt:  mov r0, #4
        b _fault
_fiq:   mov r0, #5
        b _fault
_fault:
    mov r1, lr
    mrc p15, 0, r2, c5, c0, 0       /* DFSR */
    mrc p15, 0, r3, c6, c0, 0       /* DFAR */
    cps #0x1F
    ldr sp, =__stack_sys_top
    bl r5_fault                      /* never returns */
3:  wfi
    b 3b
    .ltorg
