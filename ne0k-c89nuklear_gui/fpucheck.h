/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* fpucheck.h -- a start-up check of the floating point unit the modem's DSP runs on.  An emulator with a faulty or
 * short FPU makes the modem decode nothing or garbage with no other sign, so the program measures the FPU before the
 * modem opens and the GUI shows a warning beside the audio buttons when a check fails.  The Qt app's twin is
 * engine/fpucheck.py: the same checks, the same names, the same reference values. */
#ifndef NE0K_FPUCHECK_H
#define NE0K_FPUCHECK_H

#define FPC_NCHK 7

typedef struct {
    const char *name;                  /* fdiv precision rounding convert libm fft repeat */
    int         ok;
    char        detail[100];
} fpc_check;

typedef struct {
    int       ok;                      /* 1 = every check passed */
    int       nbad;
    int       mant_bits;               /* measured double mantissa bits, 52 on a correct FPU */
    double    ms;                      /* how long the checks took */
    int       n;
    fpc_check chk[FPC_NCHK];
    char      summary[240];            /* one line: "ok: ..." or the failed checks and what they measured */
} fpc_result;

/* runs every check.  inject: 0, or a comma-separated list of check names whose measured value is corrupted before it
 * is judged, so tests drive the failure path; main.c passes NE0K_FPU_INJECT. */
void fpc_run(fpc_result *r, const char *inject);

#endif
