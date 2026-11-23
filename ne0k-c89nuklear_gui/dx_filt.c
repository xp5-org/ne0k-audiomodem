/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* dx_filt.c -- see dx_filt.h.  scipy.signal 1.14 (filter_design.py, _signaltools.py) and Cephes ellpj. */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "dx_filt.h"

#define PI_      3.14159265358979323846
#define EPSILON_ 2e-16                   /* filter_design.EPSILON */
#define MACHEP_  1.11022302462515654042E-16
#define MAXP     (2 * DXF_MAX_SEC + 2)

typedef struct { double re, im; } cpx;

static cpx cmk(double r, double i) { cpx c; c.re = r; c.im = i; return c; }
static cpx cmul(cpx a, cpx b) { return cmk(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re); }
static cpx cdiv(cpx a, cpx b)
{
    double d = b.re * b.re + b.im * b.im;
    return cmk((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d);
}
static cpx cadd(cpx a, cpx b) { return cmk(a.re + b.re, a.im + b.im); }
static cpx csub(cpx a, cpx b) { return cmk(a.re - b.re, a.im - b.im); }
static double cabs_(cpx a) { return sqrt(a.re * a.re + a.im * a.im); }

/* ---- special functions ---- */

static double agm(double a, double b)
{
    int i;
    for (i = 0; i < 64 && fabs(a - b) > 1e-17 * a; i++) { double t = 0.5 * (a + b); b = sqrt(a * b); a = t; }
    return a;
}
static double ellipk(double m) { return m >= 1.0 ? HUGE_VAL : PI_ / (2.0 * agm(1.0, sqrt(1.0 - m))); }   /* K(m) */
static double ellipkm1(double p) { return p <= 0.0 ? HUGE_VAL : PI_ / (2.0 * agm(1.0, sqrt(p))); }       /* K(1 - p) */

/* Cephes ellpj: sn, cn, dn of u at parameter m */
static void ellipj(double u, double m, double *sn, double *cn, double *dn)
{
    double ai, b, phi, t, twon, dnfac, a[9], c[9];
    int i;
    if (m < 1.0e-9) {
        t = sin(u); b = cos(u); ai = 0.25 * m * (u - t * b);
        *sn = t - ai * b; *cn = b + ai * t; *dn = 1.0 - 0.5 * m * t * t;
        return;
    }
    if (m >= 0.9999999999) {
        ai = 0.25 * (1.0 - m); b = cosh(u); t = tanh(u); phi = 1.0 / b; twon = b * sinh(u);
        *sn = t + ai * (twon - u) / (b * b);
        ai *= t * phi;
        *cn = phi - ai * (twon - u); *dn = phi + ai * (twon + u);
        return;
    }
    a[0] = 1.0; b = sqrt(1.0 - m); c[0] = sqrt(m); twon = 1.0; i = 0;
    while (fabs(c[i] / a[i]) > MACHEP_) {
        if (i > 7) break;
        ai = a[i]; ++i;
        c[i] = (ai - b) / 2.0; t = sqrt(ai * b); a[i] = (ai + b) / 2.0; b = t; twon *= 2.0;
    }
    phi = twon * a[i] * u;
    do { t = c[i] * sin(phi) / a[i]; b = phi; phi = (asin(t) + phi) / 2.0; } while (--i);
    *sn = sin(phi); t = cos(phi); *cn = t; dnfac = cos(phi - b);
    *dn = fabs(dnfac) < 0.1 ? sqrt(1 - m * (*sn) * (*sn)) : t / dnfac;
}

static double pow10m1(double x) { return exp(2.302585092994046 * x) - 1.0; }   /* np.expm1(log(10) x) */

static double ellipdeg(int n, double m1)          /* _ellipdeg, _ELLIPDEG_MMAX 7 */
{
    double K1 = ellipk(m1), K1p = ellipkm1(m1), q1 = exp(-PI_ * K1p / K1), q = pow(q1, 1.0 / n), num = 0.0, den = 0.0;
    int i;
    for (i = 0; i <= 7; i++) num += pow(q, (double)(i * (i + 1)));
    for (i = 1; i <= 8; i++) den += pow(q, (double)(i * i));
    den = 1.0 + 2.0 * den;
    return 16.0 * q * pow(num / den, 4.0);
}

/* _arc_jac_sc1(w, m) = imag(_arc_jac_sn(1j w, m)): the Landen sequence keeps the argument purely imaginary */
static int arc_jac_sc1(double w, double m, double *out)
{
    double ks[16], k = sqrt(m), K = PI_ / 2.0, y = w;
    int nk = 1, i;
    if (k > 1.0) return -1;
    if (k == 1.0) { *out = atan(w); return 0; }          /* arctanh(1j w) = 1j atan(w) */
    ks[0] = k;
    while (ks[nk - 1] != 0.0) {
        double kp = sqrt((1 - ks[nk - 1]) * (1 + ks[nk - 1]));
        if (nk > 10) return -1;                            /* _ARC_JAC_SN_MAXITER */
        ks[nk] = (1 - kp) / (1 + kp); nk++;
    }
    for (i = 1; i < nk; i++) K *= 1 + ks[i];
    for (i = 0; i + 1 < nk; i++) {                         /* wnext = 2 wn / ((1 + knext)(1 + sqrt(1 - (kn wn)^2))) */
        double kx = ks[i] * y;                             /* wn = 1j y: 1 - (kn wn)^2 = 1 + (kn y)^2 */
        y = 2 * y / ((1 + ks[i + 1]) * (1 + sqrt(1 + kx * kx)));
    }
    /* arcsin(1j y) = 1j asinh(y) */
    *out = K * 2.0 / PI_ * log(y + sqrt(y * y + 1.0));
    return 0;
}

/* ---- prototypes and transforms ---- */

typedef struct { int nz, np; cpx z[MAXP], p[MAXP]; double k; } zpk;

static int ellipap(int N, double rp, double rs, zpk *o)
{
    double eps_sq, eps, ck1_sq, val0, m, capk, r, v0, sv, cv, dv;
    int j, i;
    o->nz = o->np = 0;
    if (N < 1 || N > 2 * DXF_MAX_SEC) return -1;
    if (N == 1) {
        double p = -sqrt(1.0 / pow10m1(0.1 * rp));
        o->p[o->np++] = cmk(p, 0.0); o->k = -p;
        return 0;
    }
    eps_sq = pow10m1(0.1 * rp); eps = sqrt(eps_sq);
    ck1_sq = eps_sq / pow10m1(0.1 * rs);
    if (ck1_sq == 0.0) return -1;
    val0 = ellipk(ck1_sq);
    m = ellipdeg(N, ck1_sq);
    capk = ellipk(m);
    if (arc_jac_sc1(1.0 / eps, ck1_sq, &r) != 0) return -1;
    v0 = capk * r / (N * val0);
    ellipj(v0, 1 - m, &sv, &cv, &dv);
    {
        cpx zz[MAXP], pp[MAXP];
        int nzz = 0, npp = 0;
        for (j = 1 - N % 2; j < N; j += 2) {
            double s, c, d;
            ellipj(j * capk / N, m, &s, &c, &d);
            if (fabs(s) > EPSILON_) zz[nzz++] = cmk(0.0, 1.0 / (sqrt(m) * s));
            {   /* p = -(c d sv cv + 1j s dv) / (1 - (d sv)^2) */
                double den = 1 - (d * sv) * (d * sv);
                pp[npp++] = cmk(-(c * d * sv * cv) / den, -(s * dv) / den);
            }
        }
        for (i = 0; i < nzz; i++) o->z[o->nz++] = zz[i];
        for (i = 0; i < nzz; i++) o->z[o->nz++] = cmk(zz[i].re, -zz[i].im);
        for (i = 0; i < npp; i++) o->p[o->np++] = pp[i];
        if (N % 2) {
            double ss = 0.0;
            for (i = 0; i < npp; i++) ss += pp[i].re * pp[i].re + pp[i].im * pp[i].im;
            for (i = 0; i < npp; i++) if (fabs(pp[i].im) > EPSILON_ * sqrt(ss)) o->p[o->np++] = cmk(pp[i].re, -pp[i].im);
        } else for (i = 0; i < npp; i++) o->p[o->np++] = cmk(pp[i].re, -pp[i].im);
    }
    {   /* k = real(prod(-p) / prod(-z)) */
        cpx a = cmk(1, 0), b = cmk(1, 0);
        for (i = 0; i < o->np; i++) a = cmul(a, cmk(-o->p[i].re, -o->p[i].im));
        for (i = 0; i < o->nz; i++) b = cmul(b, cmk(-o->z[i].re, -o->z[i].im));
        o->k = cdiv(a, b).re;
        if (N % 2 == 0) o->k /= sqrt(1 + eps_sq);
    }
    return 0;
}

static int buttap(int N, zpk *o)
{
    int m;
    if (N < 1 || N > 2 * DXF_MAX_SEC) return -1;
    o->nz = 0; o->np = 0; o->k = 1.0;
    for (m = -N + 1; m < N; m += 2) {                      /* -exp(1j pi m / (2N)) */
        double a = PI_ * m / (2.0 * N);
        o->p[o->np++] = cmk(-cos(a), -sin(a));
    }
    return 0;
}

static void lp2lp(zpk *o, double wo)
{
    int i, deg = o->np - o->nz;
    for (i = 0; i < o->nz; i++) { o->z[i].re *= wo; o->z[i].im *= wo; }
    for (i = 0; i < o->np; i++) { o->p[i].re *= wo; o->p[i].im *= wo; }
    o->k *= pow(wo, (double)deg);
}

static void lp2hp(zpk *o, double wo)
{
    int i, deg = o->np - o->nz;
    cpx a = cmk(1, 0), b = cmk(1, 0);
    for (i = 0; i < o->nz; i++) a = cmul(a, cmk(-o->z[i].re, -o->z[i].im));
    for (i = 0; i < o->np; i++) b = cmul(b, cmk(-o->p[i].re, -o->p[i].im));
    o->k *= cdiv(a, b).re;
    for (i = 0; i < o->nz; i++) o->z[i] = cdiv(cmk(wo, 0), o->z[i]);
    for (i = 0; i < o->np; i++) o->p[i] = cdiv(cmk(wo, 0), o->p[i]);
    for (i = 0; i < deg; i++) o->z[o->nz++] = cmk(0, 0);
}

static void bilinear(zpk *o, double fs)
{
    int i, deg = o->np - o->nz;
    double fs2 = 2.0 * fs;
    cpx a = cmk(1, 0), b = cmk(1, 0);
    for (i = 0; i < o->nz; i++) a = cmul(a, csub(cmk(fs2, 0), o->z[i]));
    for (i = 0; i < o->np; i++) b = cmul(b, csub(cmk(fs2, 0), o->p[i]));
    for (i = 0; i < o->nz; i++) o->z[i] = cdiv(cadd(cmk(fs2, 0), o->z[i]), csub(cmk(fs2, 0), o->z[i]));
    for (i = 0; i < o->np; i++) o->p[i] = cdiv(cadd(cmk(fs2, 0), o->p[i]), csub(cmk(fs2, 0), o->p[i]));
    for (i = 0; i < deg; i++) o->z[o->nz++] = cmk(-1, 0);
    o->k *= cdiv(a, b).re;
}

/* zpk2sos (digital, conjugate pairs or real roots): the pole closest to the unit circle goes last, each pole pair
   with its nearest zero pair, a real pole with the nearest real zero; the gain in the first section */
static int zpk2sos_(zpk *o, dxf *f)
{
    int used_p[MAXP], used_z[MAXP], si, i, ns, n_real_p = 0, n_real_z = 0;
    double tolp, tolz;
    memset(used_p, 0, sizeof used_p); memset(used_z, 0, sizeof used_z);
    while (o->nz < o->np) o->z[o->nz++] = cmk(0, 0);
    while (o->np < o->nz) o->p[o->np++] = cmk(0, 0);
    ns = (o->np + 1) / 2;
    if (ns > DXF_MAX_SEC || ns < 1) return -1;
    tolp = 100 * 2.220446049250313e-16; tolz = tolp;      /* _cplxreal: real when |imag| <= 100 eps |z| */
    for (i = 0; i < o->np; i++) if (fabs(o->p[i].im) <= tolp * cabs_(o->p[i])) { o->p[i].im = 0.0; n_real_p++; }
    for (i = 0; i < o->nz; i++) if (fabs(o->z[i].im) <= tolz * cabs_(o->z[i])) { o->z[i].im = 0.0; n_real_z++; }
    for (i = 0; i < o->np; i++) if (o->p[i].im < 0) used_p[i] = 1;   /* one of each pair */
    for (i = 0; i < o->nz; i++) if (o->z[i].im < 0) used_z[i] = 1;
    for (si = ns - 1; si >= 0; si--) {
        int pi = -1, zi = -1, zi2 = -1, real_p;
        double best = 1e300;
        double *s = f->sos[si];
        for (i = 0; i < o->np; i++) if (!used_p[i]) {
            double d = fabs(1 - cabs_(o->p[i]));
            if (d < best) { best = d; pi = i; }
        }
        if (pi < 0) return -1;
        used_p[pi] = 1;
        real_p = o->p[pi].im == 0.0;
        if (real_p) {
            int pi2 = -1;
            best = 1e300;                                       /* the other real pole (or none) */
            for (i = 0; i < o->np; i++) if (!used_p[i] && o->p[i].im == 0.0) {
                double d = fabs(1 - cabs_(o->p[i]));
                if (d < best) { best = d; pi2 = i; }
            }
            best = 1e300;
            for (i = 0; i < o->nz; i++) if (!used_z[i] && o->z[i].im == 0.0) {
                double d = cabs_(csub(o->z[i], o->p[pi]));
                if (d < best) { best = d; zi = i; }
            }
            if (zi < 0) return -1;
            used_z[zi] = 1;
            if (pi2 >= 0) {
                used_p[pi2] = 1;
                best = 1e300;
                for (i = 0; i < o->nz; i++) if (!used_z[i] && o->z[i].im == 0.0) {
                    double d = cabs_(csub(o->z[i], o->p[pi2]));
                    if (d < best) { best = d; zi2 = i; }
                }
                if (zi2 < 0) return -1;
                used_z[zi2] = 1;
                s[0] = 1; s[1] = -(o->z[zi].re + o->z[zi2].re); s[2] = o->z[zi].re * o->z[zi2].re;
                s[3] = 1; s[4] = -(o->p[pi].re + o->p[pi2].re); s[5] = o->p[pi].re * o->p[pi2].re;
            } else {
                s[0] = 1; s[1] = -o->z[zi].re; s[2] = 0;
                s[3] = 1; s[4] = -o->p[pi].re; s[5] = 0;
            }
        } else {
            best = 1e300;
            for (i = 0; i < o->nz; i++) if (!used_z[i] && o->z[i].im != 0.0) {
                double d = cabs_(csub(o->z[i], o->p[pi]));
                if (d < best) { best = d; zi = i; }
            }
            if (zi >= 0) {
                used_z[zi] = 1;
                s[0] = 1; s[1] = -2 * o->z[zi].re; s[2] = o->z[zi].re * o->z[zi].re + o->z[zi].im * o->z[zi].im;
            } else {                                            /* two real zeros */
                best = 1e300;
                for (i = 0; i < o->nz; i++) if (!used_z[i]) { double d = cabs_(csub(o->z[i], o->p[pi])); if (d < best) { best = d; zi = i; } }
                if (zi < 0) return -1;
                used_z[zi] = 1; best = 1e300;
                for (i = 0; i < o->nz; i++) if (!used_z[i]) { double d = cabs_(csub(o->z[i], o->p[pi])); if (d < best) { best = d; zi2 = i; } }
                if (zi2 < 0) return -1;
                used_z[zi2] = 1;
                s[0] = 1; s[1] = -(o->z[zi].re + o->z[zi2].re); s[2] = o->z[zi].re * o->z[zi2].re;
            }
            s[3] = 1; s[4] = -2 * o->p[pi].re; s[5] = o->p[pi].re * o->p[pi].re + o->p[pi].im * o->p[pi].im;
        }
    }
    for (i = 0; i < 3; i++) f->sos[0][i] *= o->k;
    f->n_sec = ns;
    (void)n_real_p; (void)n_real_z;
    return 0;
}

static void finish_(dxf *f)
{
    int s, n1 = 0, n2 = 0;
    double scale = 1.0;
    for (s = 0; s < f->n_sec; s++) { n1 += f->sos[s][2] == 0.0; n2 += f->sos[s][5] == 0.0; }
    f->ntaps = 2 * f->n_sec + 1 - (n1 < n2 ? n1 : n2);
    for (s = 0; s < f->n_sec; s++) {                       /* sosfilt_zi: lfilter_zi per section, scaled by the gain so far */
        const double *b = f->sos[s], *a = f->sos[s] + 3;
        /* (I - companion(a).T) zi = b[1:] - a[1:] b[0]:  [[1 + a1, -1], [a2, 1]] */
        double B0 = b[1] - a[1] * b[0], B1 = b[2] - a[2] * b[0], det = (1 + a[1]) + a[2];
        double z0 = (B0 + B1) / det, z1 = B1 - a[2] * z0;
        f->zi[s][0] = scale * z0; f->zi[s][1] = scale * z1;
        scale *= (b[0] + b[1] + b[2]) / (a[0] + a[1] + a[2]);
    }
}

int dxf_ellipord(double wp, double ws, double gpass, double gstop, int *ord, double *wn)
{
    double passb, stopb, nat, arg1_sq, arg0, d00, d01, d10, d11, o;
    if (!(wp > 0 && wp < 1 && ws > 0 && ws < 1) || gpass <= 0 || gstop <= 0) return -1;
    passb = tan(PI_ * wp / 2.0); stopb = tan(PI_ * ws / 2.0);
    nat = wp < ws ? stopb / passb : passb / stopb;          /* lowpass : highpass */
    nat = fabs(nat);
    arg1_sq = pow10m1(0.1 * gpass) / pow10m1(0.1 * gstop);
    arg0 = 1.0 / nat;
    d00 = ellipk(arg0 * arg0); d01 = ellipkm1(arg0 * arg0);
    d10 = ellipk(arg1_sq); d11 = ellipkm1(arg1_sq);
    o = ceil(d00 * d11 / (d01 * d10));
    if (!(o >= 0 && o < 1e6)) return -1;                    /* int(ceil(inf / nan)) raises in the reference */
    *ord = (int)o;
    *wn = atan(passb) * 2.0 / PI_;
    return 0;
}

static int digital_(zpk *z, double wn, int highpass, dxf *f)
{
    double warped;
    if (!(wn > 0 && wn < 1)) return -1;
    warped = 2 * 2.0 * tan(PI_ * wn / 2.0);
    if (highpass) lp2hp(z, warped); else lp2lp(z, warped);
    bilinear(z, 2.0);
    memset(f, 0, sizeof *f);
    if (zpk2sos_(z, f) != 0) return -1;
    finish_(f);
    return 0;
}

int dxf_ellip_sos(int n, double rp, double rs, double wn, int highpass, dxf *f)
{
    zpk z;
    if (ellipap(n, rp, rs, &z) != 0) return -1;
    return digital_(&z, wn, highpass, f);
}

int dxf_butter_sos(int n, double wn, int highpass, dxf *f)
{
    zpk z;
    if (buttap(n, &z) != 0) return -1;
    return digital_(&z, wn, highpass, f);
}

int dxf_design(dxf *f, int fs, double far_lo, double far_hi, double my_lo, double my_hi, double ripple_db, double stop_db)
{
    double ny = fs / 2.0, wp, ws, wn, cut;
    int hp, n;
    if (far_lo > my_hi) { wp = far_lo; ws = my_hi; hp = 1; }
    else if (far_hi < my_lo) { wp = far_hi; ws = my_lo; hp = 0; }
    else return 0;
    wp = wp < 20.0 ? 20.0 : wp > ny * 0.99 ? ny * 0.99 : wp;
    ws = ws < 20.0 ? 20.0 : ws > ny * 0.99 ? ny * 0.99 : ws;
    if (wp != ws && dxf_ellipord(wp / ny, ws / ny, ripple_db, stop_db, &n, &wn) == 0 && n >= 1) {
        if (n > 12) n = 12;                                 /* max_order */
        if (dxf_ellip_sos(n, ripple_db, stop_db, wn, hp, f) == 0) {
            sprintf(f->desc, "%spass ellip n=%d %.0f/%.0fHz", hp ? "high" : "low", n, wp, ws);
            return 1;
        }
    }
    cut = (wp + ws) / 2.0;                                  /* butter(order 6) at the middle of the guard */
    cut = cut < 20.0 ? 20.0 : cut > ny * 0.99 ? ny * 0.99 : cut;
    if (dxf_butter_sos(6, cut / ny, hp, f) != 0) return -1;
    sprintf(f->desc, "%spass butter6@%.0fHz (ellip unavailable)", hp ? "high" : "low", cut);
    return 1;
}

long dxf_work_len(const dxf *f, long n) { return 2 * (n + 2 * 3 * (long)f->ntaps) + 2; }

static void sosfilt_(const dxf *f, double *x, long n, double x0)
{
    int s;
    long i;
    for (s = 0; s < f->n_sec; s++) {
        const double *c = f->sos[s];
        double z0 = f->zi[s][0] * x0, z1 = f->zi[s][1] * x0;
        for (i = 0; i < n; i++) {
            double xi = x[i], y = c[0] * xi + z0;
            z0 = c[1] * xi - c[4] * y + z1;
            z1 = c[2] * xi - c[5] * y;
            x[i] = y;
        }
    }
}

int dxf_filtfilt(const dxf *f, const double *x, long n, double *y, double *work)
{
    long edge = 3L * f->ntaps, m = n + 2 * edge, i;
    double *e = work, *r = work + m;
    if (n <= edge) return -1;
    for (i = 0; i < edge; i++) e[i] = 2 * x[0] - x[edge - i];                 /* odd_ext */
    for (i = 0; i < n; i++) e[edge + i] = x[i];
    for (i = 0; i < edge; i++) e[edge + n + i] = 2 * x[n - 1] - x[n - 2 - i];
    sosfilt_(f, e, m, e[0]);
    for (i = 0; i < m; i++) r[i] = e[m - 1 - i];
    sosfilt_(f, r, m, r[0]);
    for (i = 0; i < n; i++) y[i] = (double)(float)r[m - 1 - edge - i];       /* reversed back, edges cut, float32 */
    return 0;
}
