/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* aio_mac.c -- CoreAudio under aio.c: AudioQueue input / output, device list.  C89.
 *
 * Like plat_mac.c this declares the few system calls it uses itself, so the strict C89 build needs no
 * Apple headers (they are not C89).  AudioQueues run their callbacks on their own thread (run loop
 * NULL), which only moves 16-bit samples into / out of aio.c's rings.  Linked with AudioToolbox,
 * CoreAudio and CoreFoundation (system frameworks: nothing to install).
 *
 * Device address (after ca: or sd:): empty / "default" = the system default device; a number = the
 * index DEVICES printed; anything else = a device UID, an exact name, or a part of a name.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "aio.h"

typedef int OSStatus;
typedef unsigned int UInt32;
typedef double Float64;
typedef unsigned char Boolean;
typedef const void *CFStringRef;
typedef void *AudioQueueRef;
typedef UInt32 AudioObjectID;

typedef struct {
    Float64 mSampleRate;
    UInt32  mFormatID, mFormatFlags, mBytesPerPacket, mFramesPerPacket, mBytesPerFrame, mChannelsPerFrame,
            mBitsPerChannel, mReserved;
} ASBD;

typedef struct {
    const UInt32 mAudioDataBytesCapacity;
    void *const  mAudioData;
    UInt32       mAudioDataByteSize;
    void        *mUserData;
    const UInt32 mPacketDescriptionCapacity;
    void *const  mPacketDescriptions;
    UInt32       mPacketDescriptionCount;
} AQBuf;

typedef struct { UInt32 mSelector, mScope, mElement; } AOPA;
typedef void (*AQInCb)(void *, AudioQueueRef, AQBuf *, const void *, UInt32, const void *);
typedef void (*AQOutCb)(void *, AudioQueueRef, AQBuf *);

extern OSStatus AudioQueueNewInput(const ASBD *, AQInCb, void *, void *, CFStringRef, UInt32, AudioQueueRef *);
extern OSStatus AudioQueueNewOutput(const ASBD *, AQOutCb, void *, void *, CFStringRef, UInt32, AudioQueueRef *);
extern OSStatus AudioQueueAllocateBuffer(AudioQueueRef, UInt32, AQBuf **);
extern OSStatus AudioQueueEnqueueBuffer(AudioQueueRef, AQBuf *, UInt32, const void *);
extern OSStatus AudioQueueStart(AudioQueueRef, const void *);
extern OSStatus AudioQueueStop(AudioQueueRef, Boolean);
extern OSStatus AudioQueueDispose(AudioQueueRef, Boolean);
extern OSStatus AudioQueueSetProperty(AudioQueueRef, UInt32, const void *, UInt32);
extern OSStatus AudioObjectGetPropertyDataSize(AudioObjectID, const AOPA *, UInt32, const void *, UInt32 *);
extern OSStatus AudioObjectGetPropertyData(AudioObjectID, const AOPA *, UInt32, const void *, UInt32 *, void *);
extern CFStringRef CFStringCreateWithCString(const void *, const char *, UInt32);
extern Boolean CFStringGetCString(CFStringRef, char *, long, UInt32);
extern void CFRelease(const void *);

#define FCC(a, b, c, d) (((UInt32)(a) << 24) | ((UInt32)(b) << 16) | ((UInt32)(c) << 8) | (UInt32)(d))
#define SYS_OBJECT 1u
#define UTF8 0x08000100u
#define NBUF 3

struct aio_ca {
    AudioQueueRef q;
    int out, ch, frames;
    aio_ca_in_fn in;
    aio_ca_out_fn outfn;
    AQBuf *b[NBUF];
    volatile int running;
};

static void in_cb(void *ud, AudioQueueRef q, AQBuf *b, const void *ts, UInt32 n, const void *pd)
{
    aio_ca *a = (aio_ca *)ud;
    (void)ts; (void)n; (void)pd;
    if (b->mAudioDataByteSize) a->in((const short *)b->mAudioData, (long)(b->mAudioDataByteSize / (UInt32)(2 * a->ch)), a->ch);
    if (a->running) AudioQueueEnqueueBuffer(q, b, 0, 0);
}

static void out_cb(void *ud, AudioQueueRef q, AQBuf *b)
{
    aio_ca *a = (aio_ca *)ud;
    long f = a->outfn((short *)b->mAudioData, (long)a->frames, a->ch);
    b->mAudioDataByteSize = (UInt32)(f * 2 * a->ch);
    if (a->running) AudioQueueEnqueueBuffer(q, b, 0, 0);
}

/* ---- device enumeration ---- */
typedef struct { AudioObjectID id; char name[128], uid[160]; int nin, nout; } dev_t_;

static int prop_string(AudioObjectID id, UInt32 sel, char *out, int cap)
{
    AOPA pa;
    CFStringRef s = 0;
    UInt32 sz = sizeof s;
    pa.mSelector = sel; pa.mScope = FCC('g', 'l', 'o', 'b'); pa.mElement = 0;
    out[0] = 0;
    if (AudioObjectGetPropertyData(id, &pa, 0, 0, &sz, &s) != 0 || !s) return -1;
    CFStringGetCString(s, out, cap, UTF8);
    CFRelease(s);
    return 0;
}

static int nstreams(AudioObjectID id, int input)
{
    AOPA pa;
    UInt32 sz = 0;
    pa.mSelector = FCC('s', 't', 'm', '#'); pa.mScope = input ? FCC('i', 'n', 'p', 't') : FCC('o', 'u', 't', 'p'); pa.mElement = 0;
    if (AudioObjectGetPropertyDataSize(id, &pa, 0, 0, &sz) != 0) return 0;
    return (int)(sz / sizeof(AudioObjectID));
}

static AudioObjectID default_dev(int input)
{
    AOPA pa;
    AudioObjectID d = 0;
    UInt32 sz = sizeof d;
    pa.mSelector = input ? FCC('d', 'I', 'n', ' ') : FCC('d', 'O', 'u', 't'); pa.mScope = FCC('g', 'l', 'o', 'b'); pa.mElement = 0;
    AudioObjectGetPropertyData(SYS_OBJECT, &pa, 0, 0, &sz, &d);
    return d;
}

static int devices(dev_t_ *out, int max)
{
    AOPA pa;
    UInt32 sz = 0, i, n;
    AudioObjectID ids[64];
    pa.mSelector = FCC('d', 'e', 'v', '#'); pa.mScope = FCC('g', 'l', 'o', 'b'); pa.mElement = 0;
    if (AudioObjectGetPropertyDataSize(SYS_OBJECT, &pa, 0, 0, &sz) != 0) return 0;
    if (sz > sizeof ids) sz = sizeof ids;
    if (AudioObjectGetPropertyData(SYS_OBJECT, &pa, 0, 0, &sz, ids) != 0) return 0;
    n = sz / sizeof(AudioObjectID);
    if ((int)n > max) n = (UInt32)max;
    for (i = 0; i < n; i++) {
        out[i].id = ids[i];
        prop_string(ids[i], FCC('l', 'n', 'a', 'm'), out[i].name, sizeof out[i].name);
        prop_string(ids[i], FCC('u', 'i', 'd', ' '), out[i].uid, sizeof out[i].uid);
        out[i].nin = nstreams(ids[i], 1); out[i].nout = nstreams(ids[i], 0);
    }
    return (int)n;
}

int aio_ca_list(char *out, int cap)
{
    dev_t_ d[64];
    int n = devices(d, 64), i, k, len = (int)strlen(out), lines = 0;
    AudioObjectID din = default_dev(1), dout = default_dev(0);
    char ln[400];
    for (k = 0; k < 2; k++)
        for (i = 0; i < n; i++) {
            int has = k ? d[i].nout : d[i].nin;
            int l;
            if (!has) continue;
            sprintf(ln, "%s ca:%d  %.120s%s\n", k ? "sink" : "source", i, d[i].name,
                    d[i].id == (k ? dout : din) ? "  (default)" : "");
            l = (int)strlen(ln);
            if (len + l + 1 >= cap) return lines;
            strcpy(out + len, ln); len += l; lines++;
        }
    if (len + 80 < cap) { strcpy(out + len, "source ca:  system default input  (default)\nsink ca:  system default output  (default)\n"); lines += 2; }
    return lines;
}

/* dev -> UID ("" = default) */
static int resolve(const char *dev, int out, char *uid, int cap, char *err, int errlen)
{
    dev_t_ d[64];
    int n, i, idx;
    char *end;
    uid[0] = 0;
    if (!dev[0] || !strcmp(dev, "default")) return 0;
    n = devices(d, 64);
    idx = (int)strtol(dev, &end, 10);
    if (*end == 0) {
        if (idx < 0 || idx >= n || !(out ? d[idx].nout : d[idx].nin)) {
            sprintf(err, "no CoreAudio %s device %.20s (DEVICES lists them)", out ? "output" : "input", dev); (void)errlen; return -1;
        }
        strncpy(uid, d[idx].uid, (size_t)cap - 1); return 0;
    }
    for (i = 0; i < n; i++) if ((out ? d[i].nout : d[i].nin) && (!strcmp(d[i].uid, dev) || !strcmp(d[i].name, dev))) { strncpy(uid, d[i].uid, (size_t)cap - 1); return 0; }
    for (i = 0; i < n; i++) if ((out ? d[i].nout : d[i].nin) && strstr(d[i].name, dev)) { strncpy(uid, d[i].uid, (size_t)cap - 1); return 0; }
    if (errlen > 80) sprintf(err, "no CoreAudio %s device matching '%.60s'", out ? "output" : "input", dev);
    return -1;
}

int aio_ca_rate(const char *dev, int out)
{
    dev_t_ d[64];
    char uid[160], err[120];
    int n, i;
    AudioObjectID id = 0;
    AOPA pa;
    Float64 r = 0.0;
    UInt32 sz = sizeof r;
    if (resolve(dev, out, uid, sizeof uid, err, sizeof err) != 0) return 0;
    if (!uid[0]) id = default_dev(!out);
    else { n = devices(d, 64); for (i = 0; i < n; i++) if (!strcmp(d[i].uid, uid)) id = d[i].id; }
    if (!id) return 0;
    pa.mSelector = FCC('n', 's', 'r', 't'); pa.mScope = FCC('g', 'l', 'o', 'b'); pa.mElement = 0;
    if (AudioObjectGetPropertyData(id, &pa, 0, 0, &sz, &r) != 0) return 0;
    return (int)(r + 0.5);
}

aio_ca *aio_ca_open(const char *dev, int out, int rate, int ch, aio_ca_in_fn in, aio_ca_out_fn outfn,
                    char *err, int errlen)
{
    ASBD f;
    aio_ca *a;
    char uid[160];
    OSStatus st;
    int i;
    if (resolve(dev, out, uid, sizeof uid, err, errlen) != 0) return 0;
    a = (aio_ca *)calloc(1, sizeof *a);
    if (!a) return 0;
    a->out = out; a->ch = ch; a->in = in; a->outfn = outfn; a->frames = rate / 50;
    memset(&f, 0, sizeof f);
    f.mSampleRate = rate; f.mFormatID = FCC('l', 'p', 'c', 'm');
    f.mFormatFlags = 4u | 8u;                   /* signed integer | packed, native (little) endian */
    f.mBytesPerPacket = f.mBytesPerFrame = (UInt32)(2 * ch); f.mFramesPerPacket = 1;
    f.mChannelsPerFrame = (UInt32)ch; f.mBitsPerChannel = 16;
    st = out ? AudioQueueNewOutput(&f, out_cb, a, 0, 0, 0, &a->q) : AudioQueueNewInput(&f, in_cb, a, 0, 0, 0, &a->q);
    if (st != 0) {
        if (errlen > 80) sprintf(err, "CoreAudio: cannot open the %s queue (OSStatus %d)", out ? "output" : "input", (int)st);
        free(a); return 0;
    }
    if (uid[0]) {
        CFStringRef s = CFStringCreateWithCString(0, uid, UTF8);
        st = AudioQueueSetProperty(a->q, FCC('a', 'q', 'c', 'd'), &s, sizeof s);
        CFRelease(s);
        if (st != 0) {
            if (errlen > 80) sprintf(err, "CoreAudio: cannot select device '%.60s' (OSStatus %d)", dev, (int)st);
            AudioQueueDispose(a->q, 1); free(a); return 0;
        }
    }
    a->running = 1;
    for (i = 0; i < NBUF; i++) {
        if (AudioQueueAllocateBuffer(a->q, (UInt32)(a->frames * 2 * ch), &a->b[i]) != 0) {
            if (errlen > 40) strcpy(err, "CoreAudio: buffer allocation failed");
            a->running = 0; AudioQueueDispose(a->q, 1); free(a); return 0;
        }
        if (out) out_cb(a, a->q, a->b[i]);       /* prime with zeros / queued TX */
        else AudioQueueEnqueueBuffer(a->q, a->b[i], 0, 0);
    }
    st = AudioQueueStart(a->q, 0);
    if (st != 0) {
        if (errlen > 80) sprintf(err, "CoreAudio: start failed (OSStatus %d)%s", (int)st,
                                 out ? "" : " -- microphone access denied? System Settings > Privacy > Microphone");
        a->running = 0; AudioQueueDispose(a->q, 1); free(a); return 0;
    }
    return a;
}

void aio_ca_close(aio_ca *a)
{
    if (!a) return;
    a->running = 0;
    AudioQueueStop(a->q, 1);
    AudioQueueDispose(a->q, 1);
    free(a);
}
