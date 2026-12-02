/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* i586_libgcc.c -- the 64-bit division helpers musl pulls from libgcc.  The distro libgcc.a is built
 * with CET (endbr32) and cmov, which #UD on a P54C; defining them here keeps libgcc.a's members out of the link.
 * Plain shift-subtract: slow but only reached from printf/strtol, never the DSP path.  C89 (long long is
 * a common extension, no -pedantic diagnostics wanted for it). */
__extension__ typedef unsigned long long u64;
__extension__ typedef long long s64;

u64 __udivmoddi4(u64 n, u64 d, u64 *rem)
{
    u64 q = 0, r = 0;
    int i;
    if (d == 0) { volatile unsigned z = 0; q = 1 / z; }      /* same trap as the hardware divide */
    for (i = 63; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1);
        if (r >= d) { r -= d; q |= (u64)1 << i; }
    }
    if (rem) *rem = r;
    return q;
}

s64 __divmoddi4(s64 n, s64 d, s64 *rem)
{
    int nn = n < 0, dn = d < 0;
    u64 un = nn ? (u64)0 - (u64)n : (u64)n, ud = dn ? (u64)0 - (u64)d : (u64)d, r, q;
    q = __udivmoddi4(un, ud, &r);
    if (rem) *rem = nn ? -(s64)r : (s64)r;
    return nn != dn ? -(s64)q : (s64)q;
}

/* css_pfft.c's Bluestein chirp table (k*k mod 2N, once at init) */
s64 __moddi3(s64 n, s64 d)
{
    s64 r;
    __divmoddi4(n, d, &r);
    return r;
}

/* musl's __tz.lo, the time zone code behind localtime and strftime, divides 64-bit seconds */
s64 __divdi3(s64 n, s64 d) { return __divmoddi4(n, d, 0); }
u64 __udivdi3(u64 n, u64 d) { return __udivmoddi4(n, d, 0); }
u64 __umoddi3(u64 n, u64 d)
{
    u64 r;
    __udivmoddi4(n, d, &r);
    return r;
}
