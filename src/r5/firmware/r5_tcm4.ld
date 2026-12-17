/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_tcm4.ld: R5: linker script (TCM banks and the on-chip memory window).
 */
ENTRY(_vectors)

MEMORY
{
    ATCM0  (rx)  : ORIGIN = 0x00000000, LENGTH = 64K
    ATCM1  (rx)  : ORIGIN = 0x00010000, LENGTH = 64K
    BTCM0  (rw)  : ORIGIN = 0x00020000, LENGTH = 64K
    BTCM1  (rw)  : ORIGIN = 0x00030000, LENGTH = 64K
    OCM    (rwx) : ORIGIN = 0xFFFC0000, LENGTH = 128K
}

PHDRS
{
    atcm0 PT_LOAD;
    atcm1 PT_LOAD;
    btcm0 PT_LOAD;
    btcm0z PT_LOAD;
    btcm1z PT_LOAD;
    atcm1m PT_LOAD;
    btcm1m PT_LOAD;
    ocm PT_LOAD;
}

STACK_SYS = DEFINED(STACK_SYS) ? STACK_SYS : 0x2000;
STACK_IRQ = 0x800;
STACK_SVC = 0x200;
STACK_ABT = 0x100;
STACK_UND = 0x100;
STACK_FIQ = 0x100;

SECTIONS
{
    /* the OCM window (first: these objects never reach the TCM rules) */
    .ocm_text 0xFFFC0000 : { __ocm_start = .; *r5c_ul.o(.text .text.*) *r5s5_ul.o(.text .text.*) *r5s6_ul2.o(.text .text.*) *r5u2_pack.o(.text .text.*) } > OCM :ocm
    .ocm_rodata : { *r5c_ul.o(.rodata .rodata.*) *r5s5_ul.o(.rodata .rodata.*) *r5s6_ul2.o(.rodata .rodata.*) *r5u2_pack.o(.rodata .rodata.*) } > OCM :ocm
    .ocm_data : ALIGN(8) { *r5c_ul.o(.data .data.*) *r5s5_ul.o(.data .data.*) *r5s6_ul2.o(.data .data.*) *r5u2_pack.o(.data .data.*) . = ALIGN(8); __ocm_load_end = .; } > OCM :ocm
    .ocm_bss (NOLOAD) : ALIGN(8) {
        __ocm_bss_start = .;
        *r5c_ul.o(.bss .bss.* COMMON) *r5s5_ul.o(.bss .bss.* COMMON) *r5s6_ul2.o(.bss .bss.* COMMON) *r5u2_pack.o(.bss .bss.* COMMON)
        . = ALIGN(8);
        __ocm_bss_end = .;
    } > OCM :ocm
    __ocm_end = .;

    .vectors : { KEEP(*(.vectors)) } > ATCM0 :atcm0
    .text : {
        EXCLUDE_FILE(*r5c_k1*.o *r5c_pdcch*.o *r5s1_ext*.o *r5s2_auth*.o) *(.text .text.*)
        *(.glue_7) *(.glue_7t) *(.vfp11_veneer) *(.v4_bx)
    } > ATCM0 :atcm0
    .iplt : { *(.iplt) } > ATCM0 :atcm0          /* linker-made, must stay empty (no IFUNC): asserted below */
    .rel.iplt : { *(.rel.iplt) } > ATCM0 :atcm0
    .igot.plt : { *(.igot.plt) } > ATCM0 :atcm0
    .rodata : { EXCLUDE_FILE(*r5c_k1*.o *r5c_pdcch*.o *r5s1_ext*.o *r5s2_auth*.o) *(.rodata .rodata.*) } > ATCM0 :atcm0
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > ATCM0 :atcm0
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx* .gnu.linkonce.armexidx.*) __exidx_end = .; } > ATCM0 :atcm0
    /* data in ATCM (TCM is plain RAM to the R5): small library state; zeroed by remoteproc (memsz > filesz) and by main() */
    .bss_a0 (NOLOAD) : ALIGN(8) {
        __atcm0_bss_start = .;
        *r5c_rect*.o(.bss .bss.* COMMON) *r5c_jobb*.o(.bss .bss.* COMMON) *r5_gic*.o(.bss .bss.* COMMON)
        . = ALIGN(8);
        __atcm0_bss_end = .;
    } > ATCM0 :atcm0
    __atcm0_end = .;

    .text_b 0x00010000 : { *r5c_k1*.o(.text .text.*) *r5c_pdcch*.o(.text .text.*) *r5s1_ext*.o(.text .text.*) *r5s2_auth*.o(.text .text.*) *(.r5s10c_text) } > ATCM1 :atcm1
    .rodata_b : { *r5c_k1*.o(.rodata .rodata.*) *r5c_pdcch*.o(.rodata .rodata.*) *r5s1_ext*.o(.rodata .rodata.*) *r5s2_auth*.o(.rodata .rodata.*) *(.r5s10c_rodata) } > ATCM1 :atcm1
    .bss_a1 (NOLOAD) : ALIGN(8) {
        __atcm1_bss_start = .;
        *r5c_dci*.o(.bss .bss.* COMMON)
        *(.bss_s2z)   /* the r5s2 state (r5s2_t) */
        . = ALIGN(8);
        __atcm1_bss_end = .;
    } > ATCM1 :atcm1
    __atcm1_end = .;
    __atcm_end = .;

    .r5cfg 0x00020000 : { KEEP(*(.r5cfg)) } > BTCM0 :btcm0
    .data : { *(.data .data.*) } > BTCM0 :btcm0
    .resource_table : ALIGN(8) { KEEP(*(.resource_table)) } > BTCM0 :btcm0

    /* r5_start.S zeroes __zero_start .. __zero_end: BTCM0's bss + stacks, the unused tail of BTCM0, BTCM1's bss */
    .bss (NOLOAD) : ALIGN(8) {
        __zero_start = .;
        __bss_start__ = .;
        *(.trace)
        EXCLUDE_FILE(*r5c_k1*.o *r5c_pdcch*.o *r5c_dci*.o *r5c_rect*.o *r5c_jobb*.o *r5_gic*.o) *(.bss .bss.*)
        EXCLUDE_FILE(*r5c_k1*.o *r5c_pdcch*.o *r5c_dci*.o *r5c_rect*.o *r5c_jobb*.o *r5_gic*.o) *(COMMON)
        . = ALIGN(8);
    } > BTCM0 :btcm0z
    .stacks (NOLOAD) : ALIGN(32) {
        . += STACK_FIQ; __stack_fiq_top = .;
        . += STACK_UND; __stack_und_top = .;
        . += STACK_ABT; __stack_abt_top = .;
        . += STACK_SVC; __stack_svc_top = .;
        . += STACK_IRQ; __stack_irq_top = .;
        . += STACK_SYS; __stack_sys_top = .;
        . = ALIGN(8);
    } > BTCM0 :btcm0z
    __btcm0_end = .;

    .bss_b 0x00030000 (NOLOAD) : ALIGN(8) {
        *r5c_k1*.o(.bss .bss.* COMMON) *r5c_pdcch*.o(.bss .bss.* COMMON)
        /* bss_s2z (the r5s2 state) is in ATCM1's .bss_a1 */
        . = ALIGN(8);
        __bss_end__ = .;
        __zero_end = .;
    } > BTCM1 :btcm1z
    __btcm_end = .;
    end = .;   /* newlib's sbrk symbol (no heap is used; malloc must not be linked) */

    .tcmchk_a1 0x0001FFF8 : { KEEP(*(.tcmchk_a1)) } > ATCM1 :atcm1m
    .tcmchk_b1 0x0003FFF8 : { KEEP(*(.tcmchk_b1)) } > BTCM1 :btcm1m

    /* non-loaded bookkeeping sections (orphan-handling=error: named here) */
    .comment 0 : { *(.comment) }
    .ARM.attributes 0 : { KEEP(*(.ARM.attributes)) }
    .debug_info 0 : { *(.debug_info .gnu.linkonce.wi.*) }
    .debug_abbrev 0 : { *(.debug_abbrev) }
    .debug_line 0 : { *(.debug_line .debug_line.* .debug_line_end) }
    .debug_line_str 0 : { *(.debug_line_str) }
    .debug_str 0 : { *(.debug_str) }
    .debug_frame 0 : { *(.debug_frame) }
    .debug_aranges 0 : { *(.debug_aranges) }
    .debug_ranges 0 : { *(.debug_ranges) }
    .debug_rnglists 0 : { *(.debug_rnglists) }
    .debug_loc 0 : { *(.debug_loc) }
    .debug_loclists 0 : { *(.debug_loclists) }
    .debug_macro 0 : { *(.debug_macro) }
    .debug_addr 0 : { *(.debug_addr) }
    .debug_str_offsets 0 : { *(.debug_str_offsets) }

    /DISCARD/ : { *(.ddr_text .ddr_text.* .ddr_data .ddr_data.*) }
}
/* >= 1 KB free in every TCM bank (ATCM1 / BTCM1: below their self-check markers at 0x1FFF8 / 0x3FFF8) */
ASSERT(__atcm0_end <= 0x00010000 - 1024, "ATCM0: less than 1 KB free")
ASSERT(__atcm1_end <= 0x0001FFF8 - 1024, "ATCM1: less than 1 KB free")
ASSERT(__btcm0_end <= 0x00030000 - 1024, "BTCM0: less than 1 KB free")
ASSERT(__btcm_end <= 0x0003FFF8 - 1024, "BTCM1: less than 1 KB free")
/* the OCM window stays inside 0xFFFC0000..0xFFFDFFFF (the overlay's 128 KiB; ATF from 0xFFFEA000) with >= 8 KB free */
ASSERT(__ocm_start == 0xFFFC0000, "OCM: not at 0xFFFC0000")
ASSERT(__ocm_end <= 0xFFFE0000 - 8192, "OCM: less than 8 KB free in the 128-KiB window")
ASSERT(__ocm_load_end > __ocm_start, "OCM: nothing loaded")
ASSERT(SIZEOF(.iplt) == 0 && SIZEOF(.rel.iplt) == 0 && SIZEOF(.igot.plt) == 0, "IFUNC / PLT sections must stay empty")
