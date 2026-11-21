# ne0k nuklear modem on a P54C (i586) guest: performance plan

Target: `linuxpuppet.vm-ne0k-ms5172-p54c` (86Box, Pentium P54C-75, single-app Linux guest, static i586 musl
binary from `build_i586fb.sh`).  Console `BENCH 22050 400 3500 1024 6` (OFDM: probe, BAT generate, 10 s of
encode + decode loopback); bench geometry 22050 Hz, n_fft 1024, cp_len 256, symbol 1280 samples.

## OFDM: done (uncommitted)

All shared C core changes are in `audiotestserver/tests/OFDM/c/`, with the Python reference
(`OFDM/ofdm_modem.py`) changed alongside wherever numbers move (py+C).

- FFT refine (py+C).
- Probe estimate `coh_energy` speedup.
- `ofdm_acq_run` speedup.
- Decode Schmidl-Cox scan (`ofdm_sync_find`): cheap reject, ring indexed from the region start, one shared
  square.  Guest decode 1.83 s -> 1.70 s.

## OFDM: sync refine (2026-11-21, tried and reverted)

Cutting the sync-refine calls wasn't possible: all 28 are real preambles (7 chunk frames per 200 B link
frame x 4 frames, each with its own preamble).  A narrow-window refine (+-32 around the plateau estimate,
alias check at +-n_fft/2, fall back to the full +-cp_len search) matched the old frame starts on the whole
recorded corpus (`test_objoutput/css_corpus`, 6,435 recorded scans, 155,736 synthetic weak/multipath
scans at -6..20 dB, 0 differences) but was slower on the P54C bench (refine 15.3M -> 21.4M instructions:
the 65-start direct scan costs more than the FFT path on x87), so it was reverted.  The tree is back to
the earlier sync speedup, and nothing is committed.

Lessons kept:
- The SC preamble repeats every n_fft/2, so its matched filter has alias peaks at true +- n_fft/2.  A
  narrow search without an alias check picked +512 on 628 synthetic 0-6 dB scans.
- On the recordings, 723K refine calls on noise (CSS chirps and tones lift the SC metric) for 49 real
  frames; real frames sit 12-28 samples (48 kHz) from the plateau estimate.
- Corpus tools (scratch, copy them somewhere durable if wanted): `corpus_cmp.py libold libnew out.json`
  (C `ofdm_sync_find` old vs new, recorded + synthetic), `corpus_stats.py` (per-refine stats from the
  Python reference), `patch_narrow.py` (the reverted patch).

## TODO

- [ ] Try the half-period fold to cut the refine FFT cost (~25%).  The reference is periodic by
      L = n_fft/2, so corr = xcorr(rx[i] + rx[i+L], ref[0:L]) + xcorr(rx[i+2L..], ref[0:cp]): two forward
      1024-point FFTs plus one inverse instead of a 2048-point forward + inverse.  py+C; results change
      only at rounding level, so no weak-signal risk.  Estimated ~0.1 s of the 1.70 s guest decode
      (unmeasured).
