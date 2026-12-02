"""ne0k speech vocoder, reference codec for codebook file format v1.

usage:
  ne0kvoc.py enc IN.wav MODE OUT.n0k [--codebook FILE]
  ne0kvoc.py dec IN.n0k OUT.wav [--codebook FILE] [--lost repeat_fade|silence] [--f32 OUT.f32]

MODE is 700b, 900b or 1200b.  IN.wav is 8 kHz mono 16 bit PCM.  The codebook file defaults to $NE0K_VQ, else
ne0k_vq_v1.bin beside this script.  This file is the spec for the C89 port: it uses numpy and the standard library
only, and every step below is written so the C code can repeat it operation for operation.

Codebook file, little endian:
  header  "N0KV", u16 version 1, u16 header bytes, u16 fs, u16 order, u16 hop, u16 win, u16 pre-emphasis Q15,
          i16 gain_lo dB Q8, i16 gain_hi dB Q8, u16 lag_min, u16 lag_max, u16 min_gap Q13, u8 pitch bits,
          u8 gain bits, u8 M-best, u8 codebook count 4, u8 bits of each codebook x4, u32 CRC-32 of the data
  data    each codebook in turn, 2^bits rows of order int16 values, LSPs in radians Q13
Codebook 0 is LSP stage 1.  Codebook 1 is stage 2 of 900b.  Codebooks 2 and 3 are stages 2 and 3 of 1200b.

Analysis, per 20 ms frame of 160 samples with a 240 sample window:
  pre-emphasis x[n] - p*x[n-1]; Hamming window; autocorrelation lags 0..10 with r0*1.0001+1e-9 and a 60 Hz Gaussian
  lag window; Levinson-Durbin; bandwidth expansion 0.994^k; LSPs from the roots of the sum and difference
  polynomials; pitch from the residual autocorrelation, the first local peak at 0.75 of the top between lags 20
  and 160; voiced when that peak is over 0.3; gain is the RMS of the input over the middle 160 samples.

Bitstream:
  A group is 40 ms, two frames.  Per group: the LSP stage indices of the second frame's vector, stage 1 first,
  then a 7 bit pitch index of the mean lag over the group's voiced frames, voicing of frame 1 and frame 2, and a
  4 bit gain index for frame 1 and frame 2.  Each field is MSB first.  The widths come from the codebook header.
  A superframe is one sync byte, 0xA8 plus the mode number 0, 1 or 2, then 8 groups packed MSB first: 29, 37 or
  48 bytes of payload for 700b, 900b and 1200b.  An .n0k file is superframes back to back.  The encoder pads the
  input with zeros at the end to a whole number of superframes.

Decoder:
  The LSP vector of a group is the sum of its stage codewords, sorted and kept min_gap apart.  Frame 1 of a group
  takes the mean of the previous group's vector and this one; the first group uses its own.  The pitch lag is
  round(exp(log lag_min + i/(2^bits-1) * (log lag_max - log lag_min))).  The gain is 10^((lo + i*step)/20).
  Excitation per frame: voiced frames get pulses of height sqrt(lag) every lag samples, the pulse phase carried
  across frames; unvoiced frames get uniform noise of unit variance from xorshift32, seed 0x2545F491, value
  ((s >> 8) / 2^24 * 2 - 1) * sqrt(3).  The all-pole filter runs y[n] = e[n] - sum a[k] y[n-k], k = 1..10, its
  memory carried across frames; de-emphasis z[n] = y[n] + p*z[n-1].  Each frame's output RMS is set to its gain
  through a gain curve interpolated linearly between frame centres and held flat before the first and after the
  last centre; the output is clipped to +-1.
  A lost superframe repeats the last group's LSPs, pitch and voicing with the gain falling 3 dB per group, or is
  silent with --lost silence.  A byte that is not a sync byte of the expected mode is skipped until one is found.
"""
import os
import struct
import sys
import wave
import zlib

import numpy as np

FS = 8000
HOP = 160
WIN = 240
ORDER = 10
GROUP = 2
SUPER = 8
FRAMES_PER_SUPER = GROUP * SUPER
SYNC = 0xA8
MAGIC = b"N0KV"
VERSION = 1
HDR = struct.Struct("<4sHHHHHHHhhHHHBBBB4BI")
MODES = {"700b": (0, (0,)), "900b": (1, (0, 1)), "1200b": (2, (0, 2, 3))}
MODE_BY_NUM = {v[0]: k for k, v in MODES.items()}
NOISE_SEED = 0x2545F491
FADE_DB = 3.0


class Codebook:
    """The contents of one codebook file."""

    def __init__(self, path):
        raw = open(path, "rb").read()
        f = HDR.unpack_from(raw, 0)
        (magic, ver, hsize, fs, order, hop, win, pre, glo, ghi, lmin, lmax, gap, pbits, gbits, mbest, ncb,
         b0, b1, b2, b3, crc) = f
        if magic != MAGIC or ver != VERSION:
            raise ValueError("not a ne0k v1 codebook: %r %d" % (magic, ver))
        if (fs, order, hop, win) != (FS, ORDER, HOP, WIN):
            raise ValueError("codebook framing %r differs from the codec" % ((fs, order, hop, win),))
        data = raw[hsize:]
        if zlib.crc32(data) & 0xFFFFFFFF != crc:
            raise ValueError("codebook CRC mismatch")
        self.preemph = pre / 32768.0
        self.gain_lo, self.gain_hi = glo / 256.0, ghi / 256.0
        self.lag_min, self.lag_max = lmin, lmax
        self.min_gap = gap / 8192.0
        self.pitch_bits, self.gain_bits, self.mbest = pbits, gbits, mbest
        self.bits = (b0, b1, b2, b3)[:ncb]
        self.q13 = []
        self.cb = []
        off = 0
        for b in self.bits:
            n = (2 ** b) * ORDER
            q = np.frombuffer(data, "<i2", n, off).reshape(2 ** b, ORDER)
            off += n * 2
            self.q13.append(q)
            self.cb.append(q.astype(np.float64) / 8192.0)

    def group_bits(self, mode):
        return sum(self.bits[k] for k in MODES[mode][1]) + self.pitch_bits + GROUP + GROUP * self.gain_bits

    def payload_bytes(self, mode):
        return self.group_bits(mode) * SUPER // 8


def write_codebook(path, cbs_q13, preemph_q15, gain_lo_q8, gain_hi_q8, lag_min, lag_max, min_gap_q13,
                   pitch_bits, gain_bits, mbest):
    """Write a v1 codebook file from int16 Q13 codebooks."""
    data = b"".join(np.asarray(q, "<i2").tobytes() for q in cbs_q13)
    bits = [int(np.log2(len(q))) for q in cbs_q13]
    hdr = HDR.pack(MAGIC, VERSION, HDR.size, FS, ORDER, HOP, WIN, preemph_q15, gain_lo_q8, gain_hi_q8, lag_min,
                   lag_max, min_gap_q13, pitch_bits, gain_bits, mbest, len(bits), *bits,
                   zlib.crc32(data) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(data)


# analysis

def lpc(frame):
    w = frame * np.hamming(len(frame))
    r = np.correlate(w, w, "full")[len(w) - 1:len(w) + ORDER]
    r[0] = r[0] * 1.0001 + 1e-9
    r = r * np.exp(-0.5 * (2 * np.pi * 60.0 / FS * np.arange(ORDER + 1)) ** 2)
    a = np.zeros(ORDER + 1)
    a[0] = 1.0
    e = r[0]
    for i in range(1, ORDER + 1):
        k = -(r[i] + np.dot(a[1:i], r[i - 1:0:-1])) / e
        prev = a.copy()
        for j in range(1, i):
            a[j] = prev[j] + k * prev[i - j]
        a[i] = k
        e *= 1 - k * k
    return a * (0.994 ** np.arange(ORDER + 1))


def lpc_to_lsp(a):
    p = np.concatenate((a, [0.0])) + np.concatenate(([0.0], a[::-1]))
    q = np.concatenate((a, [0.0])) - np.concatenate(([0.0], a[::-1]))
    ang = []
    for poly in (p, q):
        ang += [np.angle(z) for z in np.roots(poly) if 1e-6 < np.angle(z) < np.pi - 1e-6]
    return np.sort(ang)


def lsp_to_lpc(w):
    p = np.array([1.0])
    q = np.array([1.0])
    for i, x in enumerate(w):
        f = np.array([1.0, -2 * np.cos(x), 1.0])
        if i % 2 == 0:
            p = np.convolve(p, f)
        else:
            q = np.convolve(q, f)
    p = np.convolve(p, [1.0, 1.0])
    q = np.convolve(q, [1.0, -1.0])
    return (0.5 * (p + q))[:len(w) + 1]


def fir(b, x):
    return np.convolve(b, x)[:len(x)]


def pitch(res, lag_min, lag_max):
    r = np.correlate(res, res, "full")[len(res) - 1:]
    if r[0] <= 1e-9:
        return 0, 0.0
    seg = r[lag_min:lag_max + 1] / r[0]
    top = float(np.max(seg))
    for k in range(1, len(seg) - 1):
        if seg[k] >= 0.75 * top and seg[k] >= seg[k - 1] and seg[k] >= seg[k + 1]:
            return lag_min + k, float(seg[k])
    k = int(np.argmax(seg))
    return lag_min + k, float(seg[k])


def pad_input(x):
    """Zeros at the end so the frame count is a whole number of superframes."""
    n = max(1, -(-((len(x) - WIN) // HOP + 1) // FRAMES_PER_SUPER)) * FRAMES_PER_SUPER
    need = (n - 1) * HOP + WIN
    return np.concatenate((x, np.zeros(max(0, need - len(x)))))[:need]


def analyse(x, cb):
    xe = fir(np.array([1.0, -cb.preemph]), x)
    n = (len(x) - WIN) // HOP + 1
    out = {"lsp": np.zeros((n, ORDER)), "lag": np.zeros(n, int), "voiced": np.zeros(n, bool), "gain": np.zeros(n)}
    m0 = (WIN - HOP) // 2
    for i in range(n):
        s = i * HOP
        a = lpc(xe[s:s + WIN])
        out["lsp"][i] = lpc_to_lsp(a)
        lag, pk = pitch(fir(a, xe[s:s + WIN]), cb.lag_min, cb.lag_max)
        out["lag"][i] = lag
        out["voiced"][i] = pk > 0.3
        out["gain"][i] = np.sqrt(np.mean(x[s + m0:s + m0 + HOP].astype(float) ** 2) + 1e-9)
    return out


# quantizers

def lsp_weights(v):
    pad = np.hstack((np.zeros((len(v), 1)), v, np.full((len(v), 1), np.pi)))
    d = np.maximum(np.diff(pad, axis=1), 1e-3)
    return 1.0 / d[:, :-1] + 1.0 / d[:, 1:]


def dist(v, w, cb):
    return (w * v ** 2).sum(1)[:, None] - 2 * (w * v) @ cb.T + w @ (cb ** 2).T


def lsp_indices(v, cbs, mbest):
    """Stage indices per row of v: weighted search, M-best over the stages when there is more than one."""
    n = len(v)
    w = lsp_weights(v)
    m = mbest if len(cbs) > 1 else 1
    rec = np.zeros((n, 1, v.shape[1]))
    idx = np.zeros((n, 1, 0), int)
    for cb in cbs:
        errs, recs, idxs = [], [], []
        for j in range(rec.shape[1]):
            d = dist(v - rec[:, j], w, cb)
            top = np.argsort(d, axis=1)[:, :m]
            errs.append(np.take_along_axis(d, top, axis=1))
            recs.append(rec[:, j][:, None, :] + cb[top])
            idxs.append(np.concatenate((np.repeat(idx[:, j][:, None, :], top.shape[1], axis=1), top[:, :, None]), 2))
        errs, recs, idxs = np.hstack(errs), np.concatenate(recs, axis=1), np.concatenate(idxs, axis=1)
        keep = np.argsort(errs, axis=1)[:, :m]
        rec = np.take_along_axis(recs, keep[:, :, None], axis=1)
        idx = np.take_along_axis(idxs, keep[:, :, None], axis=1)
    return idx[:, 0]


def stabilise(v, gap):
    v = np.sort(v)
    v[0] = max(v[0], gap)
    for i in range(1, len(v)):
        v[i] = max(v[i], v[i - 1] + gap)
    return np.minimum(v, np.pi - gap * (len(v) - np.arange(len(v))))


def lag_index(lag, cb):
    levels = 2 ** cb.pitch_bits
    lo, hi = np.log(float(cb.lag_min)), np.log(float(cb.lag_max))
    t = (np.log(np.clip(lag, cb.lag_min, cb.lag_max)) - lo) / (hi - lo)
    return int(np.round(t * (levels - 1)))


def lag_value(i, cb):
    levels = 2 ** cb.pitch_bits
    lo, hi = np.log(float(cb.lag_min)), np.log(float(cb.lag_max))
    return int(np.round(np.exp(lo + i / (levels - 1) * (hi - lo))))


def gain_step(cb):
    return (cb.gain_hi - cb.gain_lo) / (2 ** cb.gain_bits - 1)


def gain_index(g, cb):
    db = min(max(20 * np.log10(g + 1e-9), cb.gain_lo), cb.gain_hi)
    return int(np.round((db - cb.gain_lo) / gain_step(cb)))


def gain_db(i, cb):
    return cb.gain_lo + i * gain_step(cb)


def params_to_fields(p, mode, cb):
    """Per group: (stage indices, pitch index, voicing pair, gain index pair)."""
    stages = [cb.cb[k] for k in MODES[mode][1]]
    n = len(p["gain"]) // GROUP * GROUP
    lsp_idx = lsp_indices(p["lsp"][1:n:GROUP], stages, cb.mbest)
    out = []
    for g in range(n // GROUP):
        lag = p["lag"][g * GROUP:(g + 1) * GROUP]
        vo = p["voiced"][g * GROUP:(g + 1) * GROUP]
        m = float(np.where(vo, lag, 0).sum()) / vo.sum() if vo.any() else float(cb.lag_min)
        out.append((tuple(int(i) for i in lsp_idx[g]), lag_index(m, cb), tuple(bool(b) for b in vo),
                    tuple(gain_index(x, cb) for x in p["gain"][g * GROUP:(g + 1) * GROUP])))
    return out


# bitstream

class BitWriter:
    def __init__(self):
        self.acc, self.n, self.out = 0, 0, bytearray()

    def put(self, v, bits):
        for k in range(bits - 1, -1, -1):
            self.acc = (self.acc << 1) | ((v >> k) & 1)
            self.n += 1
            if self.n == 8:
                self.out.append(self.acc)
                self.acc, self.n = 0, 0


class BitReader:
    def __init__(self, data):
        self.data, self.pos = data, 0

    def get(self, bits):
        v = 0
        for _ in range(bits):
            v = (v << 1) | ((self.data[self.pos >> 3] >> (7 - (self.pos & 7))) & 1)
            self.pos += 1
        return v


def pack(fields, mode, cb):
    """Superframes for a list of group fields whose length is a multiple of 8."""
    widths = [cb.bits[k] for k in MODES[mode][1]]
    out = bytearray()
    for s in range(0, len(fields), SUPER):
        w = BitWriter()
        for st, li, vo, gi in fields[s:s + SUPER]:
            for i, b in zip(st, widths):
                w.put(i, b)
            w.put(li, cb.pitch_bits)
            for v in vo:
                w.put(int(v), 1)
            for g in gi:
                w.put(g, cb.gain_bits)
        out.append(SYNC + MODES[mode][0])
        out += w.out
    return bytes(out)


def unpack(data, cb):
    """(mode, list of superframes, each a list of 8 group fields, skipped bytes)."""
    mode, sfs, skipped, pos = None, [], 0, 0
    while pos < len(data):
        b = data[pos]
        m = MODE_BY_NUM.get(b - SYNC)
        if m is None or (mode is not None and m != mode) or pos + 1 + cb.payload_bytes(m) > len(data):
            pos += 1
            skipped += 1
            continue
        mode = m
        widths = [cb.bits[k] for k in MODES[m][1]]
        r = BitReader(data[pos + 1:pos + 1 + cb.payload_bytes(m)])
        groups = []
        for _ in range(SUPER):
            st = tuple(r.get(b) for b in widths)
            li = r.get(cb.pitch_bits)
            vo = (bool(r.get(1)), bool(r.get(1)))
            gi = (r.get(cb.gain_bits), r.get(cb.gain_bits))
            groups.append((st, li, vo, gi))
        sfs.append(groups)
        pos += 1 + cb.payload_bytes(m)
    return mode, sfs, skipped


def encode(x, mode, cb):
    """8 kHz float samples to .n0k bytes."""
    return pack(params_to_fields(analyse(pad_input(np.asarray(x, float)), cb), mode, cb), mode, cb)


# decoder

def fields_to_frames(sfs, mode, cb, lost="repeat_fade"):
    """Per frame (lsp, lag, voiced, gain), from superframes where None marks a lost one."""
    ks = MODES[mode][1]
    frames, prev, last, nlost = [], None, None, 0
    for sf_ in sfs:
        for g in range(SUPER):
            if sf_ is None:
                if last is None:
                    continue
                nlost += 1
                vec, lag, vo, dbs = last
                if lost == "silence":
                    gains = (0.0, 0.0)
                else:
                    gains = tuple(10 ** ((d - FADE_DB * nlost) / 20.0) for d in dbs)
            else:
                nlost = 0
                st, li, vo, gi = sf_[g]
                vec = stabilise(sum(cb.cb[k][i] for k, i in zip(ks, st)), cb.min_gap)
                lag = lag_value(li, cb)
                dbs = tuple(gain_db(i, cb) for i in gi)
                gains = tuple(10 ** (d / 20.0) for d in dbs)
                last = (vec, lag, vo, dbs)
            first = vec if prev is None else 0.5 * (prev + vec)
            frames.append((first, lag, vo[0], gains[0]))
            frames.append((vec, lag, vo[1], gains[1]))
            prev = vec
    return frames


def synth(frames, preemph):
    n = len(frames)
    y = [0.0] * (n * HOP)
    mem = [0.0] * ORDER
    phase = 0
    s = NOISE_SEED
    root3 = 3.0 ** 0.5
    for i, (lsp, lag, voiced, _) in enumerate(frames):
        a = [float(v) for v in lsp_to_lpc(lsp)]
        e = [0.0] * HOP
        if voiced:
            amp = float(lag) ** 0.5
            pos = phase
            while pos < HOP:
                e[pos] = amp
                pos += lag
            phase = pos - HOP
        else:
            for k in range(HOP):
                s ^= (s << 13) & 0xFFFFFFFF
                s ^= s >> 17
                s ^= (s << 5) & 0xFFFFFFFF
                e[k] = ((s >> 8) / 16777216.0 * 2.0 - 1.0) * root3
            phase = 0
        base = i * HOP
        for k in range(HOP):
            v = e[k]
            for j in range(ORDER):
                v -= a[j + 1] * mem[j]
            for j in range(ORDER - 1, 0, -1):
                mem[j] = mem[j - 1]
            mem[0] = v
            y[base + k] = v
    z = np.empty(n * HOP)
    prev = 0.0
    for k in range(n * HOP):
        prev = y[k] + preemph * prev
        z[k] = prev
    rms = np.sqrt(np.mean(z.reshape(n, HOP) ** 2, axis=1) + 1e-12)
    g = np.array([f[3] for f in frames]) / rms
    centres = np.arange(n) * HOP + HOP / 2.0
    return np.clip(z * np.interp(np.arange(n * HOP), centres, g), -1.0, 1.0)


def decode(data, cb, lost="repeat_fade"):
    """.n0k bytes to 8 kHz float samples, with the mode and the bytes skipped while looking for sync."""
    mode, sfs, skipped = unpack(data, cb)
    if mode is None:
        return np.zeros(0), None, skipped
    return synth(fields_to_frames(sfs, mode, cb, lost), cb.preemph), mode, skipped


def decode_superframes(sfs, mode, cb, lost="repeat_fade"):
    """Decode a list of superframes in which None stands for one that never arrived."""
    return synth(fields_to_frames(sfs, mode, cb, lost), cb.preemph)


# files

def read_wav(path):
    with wave.open(path, "rb") as w:
        if w.getframerate() != FS or w.getnchannels() != 1 or w.getsampwidth() != 2:
            raise ValueError("%s: need 8 kHz mono 16 bit PCM" % path)
        return np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float64) / 32768.0


def write_wav(path, y):
    pcm = np.round(np.clip(y, -1.0, 32767 / 32768.0) * 32768.0).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(pcm.tobytes())


def default_codebook():
    return os.environ.get("NE0K_VQ") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "ne0k_vq_v1.bin")


def main(argv):
    def opt(name, dflt):
        return argv[argv.index(name) + 1] if name in argv else dflt
    cb = Codebook(opt("--codebook", default_codebook()))
    if len(argv) >= 4 and argv[0] == "enc":
        if argv[2] not in MODES:
            raise SystemExit("mode is one of %s" % " ".join(MODES))
        data = encode(read_wav(argv[1]), argv[2], cb)
        open(argv[3], "wb").write(data)
        print("enc %s: %d bytes, %d superframes" % (argv[2], len(data), len(data) // (1 + cb.payload_bytes(argv[2]))))
        return 0
    if len(argv) >= 3 and argv[0] == "dec":
        y, mode, skipped = decode(open(argv[1], "rb").read(), cb, opt("--lost", "repeat_fade"))
        write_wav(argv[2], y)
        if "--f32" in argv:
            y.astype("<f4").tofile(opt("--f32", None))
        print("dec %s: %d samples, %d bytes skipped" % (mode, len(y), skipped))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
