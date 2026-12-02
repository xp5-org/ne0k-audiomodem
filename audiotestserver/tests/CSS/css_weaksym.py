# SPDX-License-Identifier: MIT
# Copyright (c) 2026 XP5-ORG
"""Weak CSS symbols made artificially: a stand-in for corpus captures of real ones, until those are collected.

A symbol is weak when the matched filter can barely tell its direction: the up and down correlations come out
close, so its confidence is low and its hard decision may be wrong.  The tier 3 chase flips the least-confident
symbols first, so a test needs symbols whose confidence is low in a controlled, repeatable way.  Each mode models
one way a real symbol goes weak; mix lowers the contrast itself, fade and notch lower the energy so the noise
around the symbol decides how uncertain it reads:

  mix     the chirp partly replaced by its time reverse, the other direction: echo of the opposite chirp, a
          sweep folded by a nonlinear speaker.  ``other`` is the opposite share, 0.58 makes a wrong, low
          confidence decision, 0.45 a right one.
  fade    the whole chirp scaled down by ``db``, a flat fade under the room noise.
  notch   a run of the sweep zeroed, ``frac`` of the symbol from ``at_frac``: a linear chirp maps time to
          frequency, so this is a frequency-selective fade of that band.
  shift   the chirp moved by ``frac`` of a symbol inside its slot, a timing slip the grid does not follow.
  click   broadband impulse noise ``db`` over the frame's level across ``n`` symbols from the one given, a knock
          or a click: loud, decided at random, with normal confidence.

Everything works in place on a float array and takes the start sample of the symbol's chirp and the chirp length
in samples, sps, so it fits any symbol length and any encoder.  ``rng`` makes noise modes repeatable."""
import numpy as np

MODES = ("mix", "fade", "notch", "shift", "click")


def weaken(x, at, sps, mode="mix", *, other=0.58, db=-20.0, frac=0.4, at_frac=0.3, n=1, rng=None, level=None):
    """Make the chirp starting at sample ``at`` weak, in place.  Returns x."""
    at, sps = int(at), int(sps)
    seg = x[at:at + sps].astype(np.float64)
    if seg.size < sps:
        raise ValueError(f"symbol at {at} runs past the end of the audio")
    if mode == "mix":
        x[at:at + sps] = (1.0 - other) * seg - other * seg[::-1]
    elif mode == "fade":
        x[at:at + sps] = seg * 10 ** (db / 20.0)
    elif mode == "notch":
        a = int(at_frac * sps)
        x[at + a:at + min(sps, a + int(frac * sps))] = 0.0
    elif mode == "shift":
        d = int(round(frac * sps))
        y = np.zeros(sps)
        if d >= 0:
            y[d:] = seg[:sps - d]
        else:
            y[:sps + d] = seg[-d:]
        x[at:at + sps] = y
    elif mode == "click":
        rng = np.random.default_rng(0) if rng is None else rng
        ref = float(np.sqrt(np.mean(seg ** 2))) if level is None else float(level)
        span = n * sps
        x[at:at + span] += rng.standard_normal(min(span, len(x) - at)) * ref * 10 ** (db / 20.0)
    else:
        raise ValueError(f"mode {mode!r} not in {MODES}")
    return x


def symbol_start(first, k, sps_eff):
    """Start sample of symbol ``k`` of a transmission whose first chirp starts at ``first``."""
    return int(first) + int(k) * int(sps_eff)


def apply(x, first, sps, sps_eff, spec, rng=None):
    """Weaken several symbols.  spec is a list of tuples: symbol index from the first chirp, mode, keyword dict."""
    rng = np.random.default_rng(0) if rng is None else rng
    for k, mode, kw in spec:
        weaken(x, symbol_start(first, k, sps_eff), sps, mode, rng=rng, **dict(kw or {}))
    return x
