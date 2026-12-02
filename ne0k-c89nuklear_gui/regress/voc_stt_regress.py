#!/usr/bin/env python3
"""Vocoder intelligibility by machine: known speech through the C89 codec, then speech to text, then word scores.

    python3 regress/voc_stt_regress.py <voctool> <codebook> <test-clean dir> <work dir> [options]
    run from ne0k-c89nuklear_gui/

options:
    --speakers N        utterances to take, one a speaker, default 20
    --modes LIST        codec modes, default 700b,900b,1200b
    --model NAME        faster-whisper model, default small.en; NE0K_STT_MODEL sets it too
    --min-acc M=F,..    word accuracy floor a mode must reach, default 700b=0.80,900b=0.88,1200b=0.90
    --phrase WAV=TEXT   one more utterance with its text, any rate; may repeat.  A recording of a pangram goes here
    --no-stt            encode and decode only, write the wavs, score nothing
    --talk OUT          write the utterances one after another, a second of silence after each, as OUT.wav at
                        8 kHz with OUT.json giving each one's id, text, first sample and length, then stop: the
                        microphone for regress/voice_live.py
    --talk-json J --air MODE=WAV
                        also score WAV, the far end's recording of J's talk lined up with it, sliced back into the
                        utterances; may repeat, one a mode.  Its floor is --min-acc air_MODE=F, else the mode's
                        floor less 0.05

The speech is LibriSpeech test-clean: read English, 40 speakers, held out from the codebook training, which used
train-clean-100, each utterance with its transcript.  The pick is fixed: speakers in sorted order, each one's first
utterance of 10 to 30 words, so every run scores the same audio.

Each utterance:
    the flac goes to 8 kHz mono 16 bit by ffmpeg, the codec's input format; that file is the reference input
    voctool enc in every mode, then voctool dec: the C codec, the same ne0kvoc.c the GUI links
    the input and every decode are transcribed

Hard mode for the recogniser: greedy decoding at temperature 0, no fallback to higher temperatures, no prompt,
nothing carried between utterances, no voice activity filter, English only.  It is never told what was said.  Its
language model still guesses from context, which is why the speech is book text it cannot complete from one famous
phrase, and why the input itself is scored too: the codec's loss is the vocoded score against the input's score.

Scoring: both texts in upper case, punctuation dropped, hyphens as spaces, numbers 0 to 9999 written out as words.
Word accuracy is 1 - WER from a word level edit distance, clipped at 0; the character error rate is reported beside.

S1  the input transcribes at word accuracy 0.90 or better: the recogniser and the scoring work
S2  each mode reaches its floor, summed over all utterances
S3  each decode keeps the input's length to within one superframe
S4  with --air: each recording over the air reaches its floor
S5  with --air: each recording over the air scores at most 0.05 under voctool's own decode in that mode
PASS = all of them.  Files: WORK/wav/ the input and decodes, WORK/stt.json every transcript and score, WORK/listen_MODE.wav
the utterances in a row for listening."""
import json
import os
import re
import subprocess
import sys
import time
import wave

import numpy as np

A = sys.argv[1:]
if len(A) < 4:
    sys.exit(__doc__)
TOOL, CB, LIBRI, WORK = (os.path.abspath(x) for x in A[:4])
FS = 8000
SF_SAMPLES = 2560  # one superframe: 16 frames of 160 samples, 320 ms at 8 kHz


def opt(name, dflt):
    return A[A.index(name) + 1] if name in A else dflt


SPEAKERS = int(opt("--speakers", "20"))
MODES = opt("--modes", "700b,900b,1200b").split(",")
MODEL = opt("--model", os.environ.get("NE0K_STT_MODEL", "small.en"))
FLOORS = dict((k, float(v)) for k, v in (p.split("=") for p in opt("--min-acc", "700b=0.80,900b=0.88,1200b=0.90").split(",")))
PHRASES = [A[i + 1] for i, x in enumerate(A) if x == "--phrase"]
NO_STT = "--no-stt" in A
TALK = opt("--talk", None)
TALK_JSON = opt("--talk-json", None)
AIRS = dict(A[i + 1].split("=", 1) for i, x in enumerate(A) if x == "--air")
WAVD = os.path.join(WORK, "wav")
os.makedirs(WAVD, exist_ok=True)
fails = []


def result(tag, ok, text):
    print("%s %s %s" % (tag, "PASS" if ok else "FAIL", text), flush=True)
    if not ok:
        fails.append(tag)


def run(cmd):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("%s: %s" % (" ".join(map(str, cmd)), (r.stderr or r.stdout).strip()[-400:]))
    return r.stdout


def to8k(src, dst):
    run(["ffmpeg", "-nostdin", "-loglevel", "error", "-y", "-i", src, "-ac", "1", "-ar", FS, "-sample_fmt", "s16", dst])


def samples(path):
    with wave.open(path, "rb") as w:
        return np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float32) / 32768.0


def pick():
    """One utterance a speaker: sorted speakers, sorted chapters, the first transcript line of 10 to 30 words."""
    out = []
    for spk in sorted(os.listdir(LIBRI), key=lambda s: int(s) if s.isdigit() else s):
        sd = os.path.join(LIBRI, spk)
        if not os.path.isdir(sd):
            continue
        hit = None
        for ch in sorted(os.listdir(sd)):
            tr = os.path.join(sd, ch, "%s-%s.trans.txt" % (spk, ch))
            if not os.path.exists(tr):
                continue
            for line in open(tr):
                uid, _, text = line.strip().partition(" ")
                if 10 <= len(text.split()) <= 30:
                    hit = (uid, os.path.join(sd, ch, uid + ".flac"), text)
                    break
            if hit:
                break
        if hit:
            out.append(hit)
        if len(out) >= SPEAKERS:
            break
    return out


ONES = "ZERO ONE TWO THREE FOUR FIVE SIX SEVEN EIGHT NINE TEN ELEVEN TWELVE THIRTEEN FOURTEEN FIFTEEN SIXTEEN " \
       "SEVENTEEN EIGHTEEN NINETEEN".split()
TENS = "_ _ TWENTY THIRTY FORTY FIFTY SIXTY SEVENTY EIGHTY NINETY".split()


def say(n):
    if n < 20:
        return ONES[n]
    if n < 100:
        return TENS[n // 10] + ("" if n % 10 == 0 else " " + ONES[n % 10])
    if n < 1000:
        return ONES[n // 100] + " HUNDRED" + ("" if n % 100 == 0 else " " + say(n % 100))
    return say(n // 1000) + " THOUSAND" + ("" if n % 1000 == 0 else " " + say(n % 1000))


def norm(text):
    t = text.upper().replace("-", " ")
    t = re.sub(r"\d+", lambda m: say(int(m.group())) if len(m.group()) <= 4 else m.group(), t)
    t = re.sub(r"[^A-Z0-9' ]+", " ", t)
    return [w.strip("'") for w in t.split() if w.strip("'")]


def edits(a, b):
    """Levenshtein distance between two sequences."""
    prev = list(range(len(b) + 1))
    for i, x in enumerate(a, 1):
        cur = [i] + [0] * len(b)
        for j, y in enumerate(b, 1):
            cur[j] = min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (x != y))
        prev = cur
    return prev[-1]


def score(ref, hyp):
    r, h = norm(ref), norm(hyp)
    we = edits(r, h)
    ce = edits(" ".join(r), " ".join(h))
    return {"words": len(r), "word_edits": we, "chars": len(" ".join(r)), "char_edits": ce}


def acc(rows):
    w = sum(x["words"] for x in rows)
    return max(0.0, 1.0 - sum(x["word_edits"] for x in rows) / max(1, w))


def cer(rows):
    return sum(x["char_edits"] for x in rows) / max(1, sum(x["chars"] for x in rows))


# the speech
items = []
for uid, flac, text in pick():
    dst = os.path.join(WAVD, uid + "_in.wav")
    to8k(flac, dst)
    items.append({"id": uid, "text": text, "in": dst})
for k, p in enumerate(PHRASES):
    src, _, text = p.partition("=")
    dst = os.path.join(WAVD, "phrase%d_in.wav" % k)
    to8k(src, dst)
    items.append({"id": "phrase%d" % k, "text": text, "in": dst})
if not items:
    sys.exit("no utterances under %s" % LIBRI)
secs = sum(len(samples(it["in"])) for it in items) / FS
print("speech: %d utterances, %.1f s, from %s" % (len(items), secs, LIBRI), flush=True)

if TALK:                                       # one microphone file for the voice channel, then stop
    pcm, rows_t, at = [], [], 0
    for it in items:
        x = samples(it["in"])
        rows_t.append({"id": it["id"], "text": it["text"], "start": at, "n": len(x)})
        pcm += [x, np.zeros(FS, np.float32)]
        at += len(x) + FS
    with wave.open(TALK + ".wav", "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(np.round(np.clip(np.concatenate(pcm), -1, 32767 / 32768.0) * 32768).astype("<i2").tobytes())
    json.dump(rows_t, open(TALK + ".json", "w"), indent=1)
    print("talk: %s.wav, %.1f s, %d utterances, offsets in %s.json" % (TALK, at / FS, len(items), TALK), flush=True)
    sys.exit(0)

# the codec, C, through voctool
t0 = time.time()
worst = 0
for it in items:
    n_in = len(samples(it["in"]))
    for m in MODES:
        bits = os.path.join(WAVD, "%s_%s.n0k" % (it["id"], m))
        out = os.path.join(WAVD, "%s_%s.wav" % (it["id"], m))
        run([TOOL, "enc", it["in"], m, bits, "--codebook", CB])
        run([TOOL, "dec", bits, out, "--codebook", CB])
        it[m] = out
        it[m + "_bytes"] = os.path.getsize(bits)
        worst = max(worst, abs(len(samples(out)) - n_in))
print("codec: %d encodes and decodes in %.1f s" % (len(items) * len(MODES), time.time() - t0), flush=True)
result("S3", worst <= SF_SAMPLES, "decode length within %d samples of the input, worst %d" % (SF_SAMPLES, worst))

AIRK = []                                      # the far end's recordings, sliced back into utterances
if AIRS:
    talk = dict((r["id"], r) for r in json.load(open(TALK_JSON)))
    for m, path in sorted(AIRS.items()):
        heard = samples(path)
        k = "air_" + m
        AIRK.append(k)
        for it in items:
            r = talk.get(it["id"])
            if r is None:
                sys.exit("%s: utterance %s is not in %s; give both the same --speakers" % (path, it["id"], TALK_JSON))
            x = heard[r["start"]:r["start"] + r["n"]]
            out = os.path.join(WAVD, "%s_%s.wav" % (it["id"], k))
            with wave.open(out, "wb") as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(FS)
                w.writeframes(np.round(np.clip(x, -1, 32767 / 32768.0) * 32768).astype("<i2").tobytes())
            it[k] = out
    print("air: %s sliced into %d utterances" % (", ".join("%s %s" % kv for kv in sorted(AIRS.items())), len(items)), flush=True)

for m in MODES:
    pcm = np.concatenate([np.concatenate([samples(it[m]), np.zeros(FS // 2, np.float32)]) for it in items])
    with wave.open(os.path.join(WORK, "listen_%s.wav" % m), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(np.round(np.clip(pcm, -1, 32767 / 32768.0) * 32768).astype("<i2").tobytes())

if NO_STT:
    print("RESULT %s %d/%d, speech to text skipped" % ("FAIL" if fails else "PASS", 1 - len(fails), 1))
    sys.exit(1 if fails else 0)

# speech to text, hard mode
from faster_whisper import WhisperModel  # noqa: E402
from scipy.signal import resample_poly  # noqa: E402

t0 = time.time()
stt = WhisperModel(MODEL, device="cpu", compute_type="int8", cpu_threads=int(os.environ.get("NE0K_STT_THREADS", "4")))
print("recogniser: faster-whisper %s loaded in %.1f s" % (MODEL, time.time() - t0), flush=True)


def hear(path):
    """Samples at 16 kHz, the recogniser's rate, handed over as an array: its own file reader is not used."""
    x = resample_poly(samples(path), 2, 1).astype(np.float32)
    segs, _ = stt.transcribe(x, language="en", task="transcribe", beam_size=1, best_of=1, temperature=0.0,
                             condition_on_previous_text=False, initial_prompt=None, vad_filter=False,
                             without_timestamps=True, suppress_blank=True)
    return " ".join(s.text.strip() for s in segs).strip()


t0 = time.time()
rows = {k: [] for k in ["in"] + MODES + AIRK}
for it in items:
    for k in ["in"] + MODES + AIRK:
        hyp = hear(it[k])
        sc = score(it["text"], hyp)
        it[k + "_stt"], it[k + "_score"] = hyp, sc
        rows[k].append(sc)
    print("  %-18s in %.2f  %s" % (it["id"], 1 - rows["in"][-1]["word_edits"] / max(1, rows["in"][-1]["words"]),
          "  ".join("%s %.2f" % (m, 1 - it[m + "_score"]["word_edits"] / max(1, it[m + "_score"]["words"])) for m in MODES + AIRK)),
          flush=True)
print("speech to text: %d transcripts in %.1f s" % (len(items) * (1 + len(MODES) + len(AIRK)), time.time() - t0), flush=True)

base = acc(rows["in"])
result("S1", base >= 0.90, "input word accuracy %.3f, CER %.3f, floor 0.90" % (base, cer(rows["in"])))
print("\n%-6s %8s %9s %7s %10s" % ("mode", "bps", "word acc", "CER", "vs input"))
print("%-6s %8s %9.3f %7.3f %10s" % ("input", "-", base, cer(rows["in"]), "-"))
ok2, notes = True, []
for m in MODES:
    a = acc(rows[m])
    bps = 8 * sum(it[m + "_bytes"] for it in items) / secs
    print("%-6s %8.0f %9.3f %7.3f %10.3f" % (m, bps, a, cer(rows[m]), a / base if base else 0.0))
    fl = FLOORS.get(m, 0.0)
    ok2 &= a >= fl
    notes.append("%s %.3f/%.2f" % (m, a, fl))
for k in AIRK:
    print("%-11s %3s %9.3f %7.3f %10.3f" % (k, "-", acc(rows[k]), cer(rows[k]), acc(rows[k]) / base if base else 0.0))
print()
result("S2", ok2, "word accuracy against floor: " + ", ".join(notes))
if AIRK:
    ok4, ok5, n4, n5 = True, True, [], []
    for k in AIRK:
        m = k[4:]
        a, c = acc(rows[k]), acc(rows[m]) if m in rows else None
        fl = FLOORS.get(k, FLOORS.get(m, 0.05) - 0.05)
        ok4 &= a >= fl
        n4.append("%s %.3f/%.2f" % (k, a, fl))
        if c is None:
            ok5 = False
            n5.append("%s: mode %s not in --modes" % (k, m))
        else:
            ok5 &= a >= c - 0.05
            n5.append("%s %.3f against voctool %.3f" % (k, a, c))
    result("S4", ok4, "over the air against floor: " + ", ".join(n4))
    result("S5", ok5, "over the air at most 0.05 under the codec alone: " + ", ".join(n5))

json.dump({"model": MODEL, "librispeech": LIBRI, "seconds": secs, "input_acc": base,
           "modes": {m: {"acc": acc(rows[m]), "cer": cer(rows[m]), "floor": FLOORS.get(m)} for m in MODES + AIRK},
           "items": items}, open(os.path.join(WORK, "stt.json"), "w"), indent=1)
ngr = 5 if AIRK else 3
print("RESULT %s %d/%d" % ("FAIL" if fails else "PASS", ngr - len(fails), ngr))
sys.exit(1 if fails else 0)
