/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* lpmath.h -- the numpy pieces lineprobe.c and linesweep.c share: median, percentile with linear interpolation,
 * polyfit and polyval, a Cholesky solve for the least-squares fits, 10 log10 floored at 1e-300. */
#ifndef NE0K_LPMATH_H
#define NE0K_LPMATH_H

double lpm_median(const double *x, long n);
double lpm_percentile(const double *x, long n, double q);
int    lpm_chol_solve(double *A, double *b, int m);          /* A m x m row-major, overwritten; b becomes the solution */
int    lpm_polyfit(const double *x, const double *y, long n, int deg, double *c);   /* deg <= 3, highest power first */
double lpm_polyval(const double *c, int deg, double x);
double lpm_db(double p);

#endif
