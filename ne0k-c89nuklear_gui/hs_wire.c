/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_wire.c -- see hs_wire.h. */
#include <string.h>
#include "hs_wire.h"

static int level_code(int bits)
{
    switch (bits) {
    case 1: return 1; case 2: return 2; case 4: return 3; case 6: return 4; case 8: return 5; case 10: return 6;
    case 3: return 7;                     /* 8-PSK: ofdm_modem.py has no code for it and reads 7 as 0 */
    default: return 0;
    }
}
static int code_level(int code)
{
    static const int inv[8] = { 0, 1, 2, 4, 6, 8, 10, 3 };
    return (code >= 0 && code < 8) ? inv[code] : 0;
}

/* 3-bit codes out of packed bytes: len*8/3 of them (padding codes included) */
static int codes_of(const unsigned char *b, int len, unsigned char *codes, int cap)
{
    int n = len * 8 / 3, i, k;
    if (n > cap) n = cap;
    for (i = 0; i < n; i++) {
        int c = 0;
        for (k = 0; k < 3; k++) {
            int bit = i * 3 + k;
            c = (c << 1) | ((b[bit >> 3] >> (7 - (bit & 7))) & 1);
        }
        codes[i] = (unsigned char)c;
    }
    return n;
}

/* np.packbits of the 3-bit codes; returns bytes written or -1 */
static int codes_pack(const unsigned char *codes, int n, unsigned char *out, int cap)
{
    int nb = (n * 3 + 7) / 8, i, k;
    if (nb > cap) return -1;
    memset(out, 0, (size_t)nb);
    for (i = 0; i < n; i++)
        for (k = 0; k < 3; k++)
            if ((codes[i] >> (2 - k)) & 1) {
                int bit = i * 3 + k;
                out[bit >> 3] |= (unsigned char)(0x80 >> (bit & 7));
            }
    return nb;
}

int hsw_bat_to_bytes(const int *bat, int n, unsigned char *out, int cap)
{
    static unsigned char codes[HSW_MAX_CARRIERS];
    int i;
    if (n < 0 || n > HSW_MAX_CARRIERS) return -1;
    for (i = 0; i < n; i++) codes[i] = (unsigned char)level_code(bat[i]);
    return codes_pack(codes, n, out, cap);
}

int hsw_bytes_to_bat(const unsigned char *b, int len, int n, int *bat)
{
    int i, k, lo = len * 8 - 7 + 2, hi = len * 8 / 3, bad;
    lo = lo > 0 ? lo / 3 : 0;
    bad = len > 0 && !(lo <= n && n <= hi);
    for (i = 0; i < n; i++) {
        int c = 0;
        for (k = 0; k < 3; k++) {
            int bit = i * 3 + k;
            c = (c << 1) | (bit < len * 8 ? (b[bit >> 3] >> (7 - (bit & 7))) & 1 : 0);
        }
        bat[i] = code_level(c);
    }
    return bad;
}

int hsw_group_for(int n)
{
    int need;
    if (n <= 0) return HSW_GROUP;
    need = (n + HSW_TARGET_CODES - 1) / HSW_TARGET_CODES;
    return need > HSW_GROUP ? need : HSW_GROUP;
}

void hsw_bat_coarsen(const int *bat, int n, int g, int *out)
{
    int i, j, k;
    if (g <= 0) g = hsw_group_for(n);
    if (g <= 1 || n <= 0) { if (out != bat) for (i = 0; i < n; i++) out[i] = bat[i]; return; }
    for (i = 0; i < n; i += g) {
        int lo1 = 1 << 30, lo2 = 1 << 30, lvl;
        for (j = 0; j < g; j++) {                 /* the two smallest; the pad past n counts as 0 */
            int v = i + j < n ? bat[i + j] : 0;
            if (v < lo1) { lo2 = lo1; lo1 = v; }
            else if (v < lo2) lo2 = v;
        }
        lvl = g >= 2 ? lo2 : lo1;
        for (k = i; k < i + g && k < n; k++) out[k] = lvl;
    }
}

int hsw_rle_pack(const unsigned char *bb, int len, unsigned char *out, int cap)
{
    static unsigned char codes[HSW_MAX_CARRIERS + 8], mins[HSW_MAX_CARRIERS + 8];
    static unsigned char best[HSW_MAX_BYTES * 2 + 16], tmp[HSW_MAX_BYTES * 2 + 16];
    int n, i, j, nbest, ntmp, gi, cand[7], nc = 0, g;
    best[0] = 0x00;
    if (len + 1 > (int)sizeof best) return -1;
    memcpy(best + 1, bb, (size_t)len);
    nbest = len + 1;
    if (len > 0) {
        n = codes_of(bb, len, codes, (int)sizeof codes);
        /* sorted({bat_group_for(n), 4, 32, 16, 8, 4, 2}, reverse=True) */
        {
            int c0[7], m = 0, a, b2, t;
            c0[0] = hsw_group_for(n); c0[1] = HSW_GROUP; c0[2] = 32; c0[3] = 16; c0[4] = 8; c0[5] = 4; c0[6] = 2;
            for (a = 0; a < 7; a++) {
                for (b2 = 0; b2 < m; b2++) if (cand[b2] == c0[a]) break;
                if (b2 == m) cand[m++] = c0[a];
            }
            for (a = 0; a < m; a++)
                for (b2 = a + 1; b2 < m; b2++)
                    if (cand[b2] > cand[a]) { t = cand[a]; cand[a] = cand[b2]; cand[b2] = t; }
            nc = m;
        }
        for (gi = 0; gi < nc; gi++) {
            int nm = 0, ok = 1;
            g = cand[gi];
            if (g <= 1 || n > 0xFFFF) continue;
            for (i = 0; i < n; i += g) mins[nm++] = codes[i];
            for (i = 0; i < n && ok; i++) if (codes[i] != mins[i / g]) ok = 0;
            if (!ok) continue;
            tmp[0] = 0x48; tmp[1] = (unsigned char)g; tmp[2] = (unsigned char)(n >> 8); tmp[3] = (unsigned char)n;
            ntmp = codes_pack(mins, nm, tmp + 4, (int)sizeof tmp - 4);
            if (ntmp >= 0 && ntmp + 4 < nbest) { memcpy(best, tmp, (size_t)(ntmp + 4)); nbest = ntmp + 4; }
            break;
        }
        ntmp = 0;
        tmp[ntmp++] = 0x52;
        for (i = 0; i < n; i = j) {
            for (j = i; j < n && codes[j] == codes[i] && j - i < 255; j++) ;
            if (ntmp + 2 > (int)sizeof tmp) { ntmp = 1 << 30; break; }
            tmp[ntmp++] = codes[i];
            tmp[ntmp++] = (unsigned char)(j - i);
        }
        if (ntmp < nbest) { memcpy(best, tmp, (size_t)ntmp); nbest = ntmp; }
    }
    if (nbest > cap) return -1;
    memcpy(out, best, (size_t)nbest);
    return nbest;
}

int hsw_rle_unpack(const unsigned char *blob, int len, unsigned char *out, int cap)
{
    static unsigned char codes[HSW_MAX_CARRIERS + 8], mins[HSW_MAX_CARRIERS + 8];
    int n = 0, i, k, g, nm;
    if (len <= 0) return 0;
    if (blob[0] == 0x00) {
        if (len - 1 > cap) return -1;
        memcpy(out, blob + 1, (size_t)(len - 1));
        return len - 1;
    }
    if (blob[0] == 0x48 || blob[0] == 0x47) {
        int hdr = blob[0] == 0x48 ? 4 : 3;
        if (len < hdr) return -1;
        g = blob[1];
        n = blob[0] == 0x48 ? (blob[2] << 8) | blob[3] : blob[2];
        if (g <= 0 || n > HSW_MAX_CARRIERS) return -1;
        nm = codes_of(blob + hdr, len - hdr, mins, (int)sizeof mins);
        if (nm > (n + g - 1) / g) nm = (n + g - 1) / g;
        for (i = 0; i < n; i++) codes[i] = (unsigned char)(i / g < nm ? mins[i / g] : 0);
        /* np.repeat(mins, g)[:n] with fewer mins than groups is just shorter: match that */
        if (nm * g < n) n = nm * g;
        return codes_pack(codes, n, out, cap);
    }
    for (k = 1; k < len - 1; k += 2)
        for (i = 0; i < blob[k + 1]; i++) {
            if (n >= HSW_MAX_CARRIERS) return -1;
            codes[n++] = blob[k];
        }
    if (!n) return 0;
    return codes_pack(codes, n, out, cap);
}

void hsw_bat_fit_wire(const int *bat, int n, int budget, int *out)
{
    static const int gs[11] = { 1, 4, 8, 12, 16, 24, 32, 48, 64, 96, 128 };
    static int cand[HSW_MAX_CARRIERS], keep[HSW_MAX_CARRIERS], fit[HSW_MAX_CARRIERS];
    static unsigned char bb[HSW_MAX_BYTES], wire[HSW_MAX_BYTES * 2 + 16];
    double full = 0.0, deliv;
    int i, k, have_keep = 0, have_fit = 0, nb, nw;
    if (budget <= 0) budget = HSW_MAX_WIRE;
    if (n <= 0) return;
    if (n > HSW_MAX_CARRIERS) n = HSW_MAX_CARRIERS;
    for (i = 0; i < n; i++) full += bat[i];
    for (k = 0; k < 11; k++) {
        if (gs[k] == 1) for (i = 0; i < n; i++) cand[i] = bat[i];
        else hsw_bat_coarsen(bat, n, gs[k], cand);
        nb = hsw_bat_to_bytes(cand, n, bb, (int)sizeof bb);
        nw = hsw_rle_pack(bb, nb, wire, (int)sizeof wire);
        if (nw < 0 || nw > budget) continue;
        if (!have_fit) { memcpy(fit, cand, sizeof(int) * (size_t)n); have_fit = 1; }
        deliv = 0.0;
        for (i = 0; i < n; i++) deliv += cand[i] < bat[i] ? cand[i] : bat[i];
        if (full <= 0 || deliv >= HSW_MIN_KEEP * full) { memcpy(keep, cand, sizeof(int) * (size_t)n); have_keep = 1; }
    }
    memcpy(out, have_keep ? keep : have_fit ? fit : cand, sizeof(int) * (size_t)n);
}
