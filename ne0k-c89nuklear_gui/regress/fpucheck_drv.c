/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* fpucheck_drv.c -- runs fpc_run for fpucheck_regress.py and prints each check.
 *   fpucheck_drv [inject [mode]]
 * mode, when built with -DX87PC and -mfpmath=387: the x87 precision control word, 0x000 single, 0x200 double,
 * 0x300 extended.  When built with -DFENV: the rounding mode, zero, up, down or near.  Exit 0 = every check passed. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fpucheck.h"
#ifdef FENV
#include <fenv.h>
#endif

int main(int argc, char **argv)
{
    fpc_result r;
    int i;
#ifdef X87PC
    if (argc > 2) {
        unsigned short cw;
        __asm__ volatile("fnstcw %0" : "=m"(cw));
        cw = (unsigned short)((cw & ~0x300) | (unsigned short)strtol(argv[2], 0, 0));
        __asm__ volatile("fldcw %0" : : "m"(cw));
    }
#endif
#ifdef FENV
    if (argc > 2) fesetround(!strcmp(argv[2], "zero") ? FE_TOWARDZERO : !strcmp(argv[2], "up") ? FE_UPWARD :
                             !strcmp(argv[2], "down") ? FE_DOWNWARD : FE_TONEAREST);
#endif
    fpc_run(&r, argc > 1 && argv[1][0] ? argv[1] : 0);
    for (i = 0; i < r.n; i++) printf("fpu.%s=%s %s\n", r.chk[i].name, r.chk[i].ok ? "ok" : "FAIL", r.chk[i].detail);
    printf("fpu=%s\n", r.summary);
    return r.ok ? 0 : 1;
}
