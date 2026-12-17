/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s3_stubs.c: R5: small stubs that keep unused library code out of the image.
 */
/* TCM room for the computed templates.
 * 1. The image never unwinds (no C++, no exceptions; setjmp / longjmp - the OAI assert path - do not unwind). newlib's setjmp /
 *    memcpy .ARM.exidx entries reference the EHABI personality routine __aeabi_unwind_cpp_pr0 (an R_ARM_NONE dependency) and so pull
 *    libgcc's whole unwinder (~4.2 KB of ATCM0). Defining the three routines here (never called: nothing raises) keeps it out.
 *    _URC_FAILURE = 9.
 * 2. libm's error path (log -> __math_divzero -> __errno) pulls newlib's reent / stdio objects (impure 296 B .data + findfp 316 B
 *    .bss in BTCM0). A local __errno keeps them out; nothing in the image reads errno. */
int __aeabi_unwind_cpp_pr0(int state, void *ucbp, void *context) { (void)state; (void)ucbp; (void)context; return 9; }
int __aeabi_unwind_cpp_pr1(int state, void *ucbp, void *context) { (void)state; (void)ucbp; (void)context; return 9; }
int __aeabi_unwind_cpp_pr2(int state, void *ucbp, void *context) { (void)state; (void)ucbp; (void)context; return 9; }
static int r5_errno;
int *__errno(void) { return &r5_errno; }
