/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_log.c: R5: trace buffer and a small formatter.
 */
/* No UART on the board (UART0 = Linux's console); the QEMU build (-DR5_UART_QEMU) also prints to UART0. Tiny
 * formatter: %d %u %x %s %c, width / zero-pad for %x / %u (no newlib printf: keeps the TCM image small). */
#include <stdarg.h>
#include <stdint.h>
#include "r5_hw.h"
#include "r5_log.h"

__attribute__((section(".trace"), aligned(64))) char r5_trace_buf[R5_TRACE_LEN];
volatile uint32_t r5_trace_wr;

static void put(char c)
{
    r5_trace_buf[r5_trace_wr % R5_TRACE_LEN] = c;
    r5_trace_wr++;
}

static void put_u(uint32_t v, unsigned base, int width, char pad)
{
    char b[12];
    int n = 0;
    do {
        unsigned d = v % base;
        b[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
        v /= base;
    } while (v);
    while (n < width--)
        put(pad);
    while (n)
        put(b[--n]);
}

void r5_vlog(const char *f, va_list ap)
{
    for (; *f; f++) {
        if (*f != '%') {
            put(*f);
            continue;
        }
        f++;
        char pad = ' ';
        int w = 0;
        if (*f == '0') {
            pad = '0';
            f++;
        }
        while (*f >= '0' && *f <= '9')
            w = w * 10 + (*f++ - '0');
        switch (*f) {
        case 'd': {
            int v = va_arg(ap, int);
            if (v < 0) {
                put('-');
                v = -v;
            }
            put_u((uint32_t)v, 10, w, pad);
            break;
        }
        case 'u': put_u(va_arg(ap, uint32_t), 10, w, pad); break;
        case 'x': put_u(va_arg(ap, uint32_t), 16, w, pad); break;
        case 's': for (const char *s = va_arg(ap, const char *); *s; s++) put(*s); break;
        case 'c': put((char)va_arg(ap, int)); break;
        case '%': put('%'); break;
        default: put('?'); break;
        }
    }
}

void r5_log(const char *f, ...)
{
    va_list ap;
    va_start(ap, f);
    r5_vlog(f, ap);
    va_end(ap);
}
