/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* mkzip.c -- the demo's zip builder, C89, no Python, no zip(1).
 *
 *   mkzip out.zip  name1 path1  [name2 path2 ...]     create
 *   mkzip -x in.zip dir                                extract + verify every CRC (a stored zip only)
 *
 * Writes a STORED (uncompressed) zip: entry `name` holds the bytes of file `path`.  A name
 * ending in a program (an entry whose source file is executable) keeps its Unix mode, so
 * unzip restores the execute bit.  The demo's files are small, so storing costs little and
 * keeps this tool to the CRC-32 and the three zip records.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

typedef unsigned long u32;                    /* >= 32 bits; every value is masked to 32 */

static u32 crc_tab[256];

static void crc_init(void)
{
    u32 c; int n, k;
    for (n = 0; n < 256; n++) {
        c = (u32)n;
        for (k = 0; k < 8; k++) c = (c & 1UL) ? (0xEDB88320UL ^ (c >> 1)) : (c >> 1);
        crc_tab[n] = c & 0xFFFFFFFFUL;
    }
}

static u32 crc32(const unsigned char *p, u32 n)
{
    u32 c = 0xFFFFFFFFUL;
    while (n--) c = crc_tab[(c ^ *p++) & 0xFFUL] ^ (c >> 8);
    return (c ^ 0xFFFFFFFFUL) & 0xFFFFFFFFUL;
}

static void w16(FILE *f, unsigned v) { fputc((int)(v & 255), f); fputc((int)((v >> 8) & 255), f); }
static void w32(FILE *f, u32 v) { w16(f, (unsigned)(v & 0xFFFFUL)); w16(f, (unsigned)((v >> 16) & 0xFFFFUL)); }

typedef struct { char name[200]; u32 crc, size, off, mode; } Ent;

/* -x: read the central directory of a stored zip, check each CRC, write the files under dir. */
static unsigned r16(const unsigned char *p) { return (unsigned)p[0] | ((unsigned)p[1] << 8); }
static u32 r32(const unsigned char *p) { return (u32)r16(p) | ((u32)r16(p + 2) << 16); }

static int mkdirs(const char *path)
{
    char t[600]; char *q;
    strncpy(t, path, sizeof t - 1); t[sizeof t - 1] = 0;
    for (q = t + 1; *q; q++)
        if (*q == '/') { *q = 0; mkdir(t, 0755); *q = '/'; }
    return 0;
}

static int extract(const char *zip, const char *dir)
{
    FILE *f = fopen(zip, "rb"), *o;
    unsigned char *z, *e, *c;
    long n, i, cnt, bad = 0;
    char path[700];

    if (!f) { perror("mkzip -x"); return 1; }
    fseek(f, 0L, SEEK_END); n = ftell(f); fseek(f, 0L, SEEK_SET);
    z = (unsigned char *)malloc((size_t)n);
    if (!z || fread(z, 1, (size_t)n, f) != (size_t)n) { fprintf(stderr, "mkzip -x: read\n"); return 1; }
    fclose(f);
    crc_init();
    for (e = z + n - 22; e >= z; e--) if (r32(e) == 0x06054b50UL) break;
    if (e < z) { fprintf(stderr, "mkzip -x: not a zip\n"); return 1; }
    cnt = (long)r16(e + 10);
    c = z + r32(e + 16);
    for (i = 0; i < cnt; i++) {
        unsigned nl = r16(c + 28), xl = r16(c + 30), cl = r16(c + 32);
        u32 crc = r32(c + 16), size = r32(c + 24), off = r32(c + 42), mode = r32(c + 38) >> 16;
        unsigned char *lh = z + off, *d;
        if (r16(c + 10) != 0) { fprintf(stderr, "mkzip -x: entry is compressed (stored zips only)\n"); return 1; }
        d = lh + 30 + r16(lh + 26) + r16(lh + 28);
        sprintf(path, "%s/%.*s", dir, (int)nl, (const char *)(c + 46));
        if (crc32(d, size) != crc) { fprintf(stderr, "CRC FAIL %s\n", path); bad++; }
        mkdirs(path);
        o = fopen(path, "wb");
        if (!o) { fprintf(stderr, "mkzip -x: cannot write %s\n", path); return 1; }
        fwrite(d, 1, size, o); fclose(o);
        chmod(path, (mode & 0111) ? 0755 : 0644);
        c += 46 + nl + xl + cl;
    }
    printf("mkzip -x: %ld entries, %ld bad CRC\n", cnt, bad);
    free(z);
    return bad ? 1 : 0;
}

int main(int argc, char **argv)
{
    FILE *out, *in;
    Ent *ents;
    int n = 0, i, pairs;
    u32 cd_off, cd_len;
    unsigned char *data;
    struct stat st;
    long sz;

    if (argc == 4 && !strcmp(argv[1], "-x")) return extract(argv[2], argv[3]);
    if (argc < 4 || ((argc - 2) % 2) != 0) {
        fprintf(stderr, "usage: mkzip out.zip name path [...]   |   mkzip -x in.zip dir\n");
        return 2;
    }
    pairs = (argc - 2) / 2;
    ents = (Ent *)calloc((size_t)pairs, sizeof(Ent));
    out = fopen(argv[1], "wb");
    if (!out || !ents) { perror("mkzip"); return 1; }
    crc_init();

    for (i = 0; i < pairs; i++) {
        const char *name = argv[2 + 2 * i], *path = argv[3 + 2 * i];
        in = fopen(path, "rb");
        if (!in || stat(path, &st) != 0) { fprintf(stderr, "mkzip: cannot read %s\n", path); return 1; }
        fseek(in, 0L, SEEK_END); sz = ftell(in); fseek(in, 0L, SEEK_SET);
        data = (unsigned char *)malloc((size_t)(sz > 0 ? sz : 1));
        if (!data || (sz > 0 && fread(data, 1, (size_t)sz, in) != (size_t)sz)) { fprintf(stderr, "mkzip: read %s\n", path); return 1; }
        fclose(in);
        strncpy(ents[n].name, name, sizeof ents[n].name - 1);
        ents[n].crc = crc32(data, (u32)sz);
        ents[n].size = (u32)sz;
        ents[n].off = (u32)ftell(out);
        ents[n].mode = (st.st_mode & 0111) ? 0100755UL : 0100644UL;
        w32(out, 0x04034b50UL); w16(out, 10); w16(out, 0); w16(out, 0);      /* sig, version, flags, STORED */
        w16(out, 0); w16(out, 0x21);                                          /* 1980-01-01 00:00 */
        w32(out, ents[n].crc); w32(out, ents[n].size); w32(out, ents[n].size);
        w16(out, (unsigned)strlen(ents[n].name)); w16(out, 0);
        fwrite(ents[n].name, 1, strlen(ents[n].name), out);
        fwrite(data, 1, (size_t)sz, out);
        free(data);
        n++;
    }
    cd_off = (u32)ftell(out);
    for (i = 0; i < n; i++) {
        w32(out, 0x02014b50UL); w16(out, 0x031E); w16(out, 10); w16(out, 0); w16(out, 0);   /* made by Unix */
        w16(out, 0); w16(out, 0x21);
        w32(out, ents[i].crc); w32(out, ents[i].size); w32(out, ents[i].size);
        w16(out, (unsigned)strlen(ents[i].name)); w16(out, 0); w16(out, 0);
        w16(out, 0); w16(out, 0); w32(out, ents[i].mode << 16); w32(out, ents[i].off);
        fwrite(ents[i].name, 1, strlen(ents[i].name), out);
    }
    cd_len = (u32)ftell(out) - cd_off;
    w32(out, 0x06054b50UL); w16(out, 0); w16(out, 0); w16(out, (unsigned)n); w16(out, (unsigned)n);
    w32(out, cd_len); w32(out, cd_off); w16(out, 0);
    fclose(out);
    free(ents);
    printf("mkzip: %d entries -> %s\n", n, argv[1]);
    return 0;
}
