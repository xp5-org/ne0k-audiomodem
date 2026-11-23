# ne0k nuklear modem on a P54C (i586) guest: performance plan

Target: `linuxpuppet.vm-ne0k-ms5172-p54c` -- 86Box, Pentium P54C-75, single-app Linux guest, static i586 musl
binary from `build_i586fb.sh`.  Console `BENCH 22050 400 3500 1024 6` -- OFDM: probe, BAT generate, 10 s of
encode + decode loopback; bench geometry 22050 Hz, n_fft 1024, cp_len 256, symbol 1280 samples.

## OFDM: done -- uncommitted

All shared C core changes are in `audiotestserver/tests/OFDM/c/`, with the Python reference
(`OFDM/ofdm_modem.py`) changed alongside wherever numbers move (py+C).

- FFT refine (py+C).
- Probe estimate `coh_energy` speedup.
- `ofdm_acq_run` speedup.
- Decode Schmidl-Cox scan (`ofdm_sync_find`): cheap reject, ring indexed from the region start, one shared
  square.  Guest decode 1.83 s -> 1.70 s.

## OFDM: sync refine -- 2026-11-21, tried and reverted

Cutting the sync-refine calls wasn't possible: all 28 are real preambles -- 7 chunk frames per 200 B link
frame x 4 frames, each with its own preamble.  A narrow-window refine -- +-32 around the plateau estimate,
alias check at +-n_fft/2, fall back to the full +-cp_len search -- matched the old frame starts on the whole
recorded corpus -- `test_objoutput/css_corpus`, 6,435 recorded scans, 155,736 synthetic weak/multipath
scans at -6..20 dB, 0 differences -- but was slower on the P54C bench -- refine 15.3M -> 21.4M instructions:
the 65-start direct scan costs more than the FFT path on x87 -- so it was reverted.  The tree is back to
the earlier sync speedup, and nothing is committed.

Lessons kept:
- The SC preamble repeats every n_fft/2, so its matched filter has alias peaks at true +- n_fft/2.  A
  narrow search without an alias check picked +512 on 628 synthetic 0-6 dB scans.
- On the recordings, 723K refine calls on noise, CSS chirps and tones lift the SC metric, for 49 real
  frames; real frames sit 12-28 samples, 48 kHz, from the plateau estimate.
- Corpus tools -- scratch, copy them somewhere durable if wanted: `corpus_cmp.py libold libnew out.json` --
  C `ofdm_sync_find` old vs new, recorded + synthetic -- `corpus_stats.py`, per-refine stats from the
  Python reference, `patch_narrow.py`, the reverted patch.

## CSS on the guest (2026-11-21, first run)

The app had no CSS receiver; `bench_css.c` adds one for measurement: console `CSSBENCH [dur frames snr trace]`
/ `--cssbench`.  The TX is `css_encoder.encode()`'s layout in C, using `css_enc`.  The RX is `css_pll`, the C
port of `css_decoder.decode()` and the only all-C CSS receiver.  The live GUI receiver, `css_longrx` tiers
is Python + libcssmf.  TX and RX stream block by block.  `gen_css_bench.py` writes `css_bench_tab.h` from
`css_pll_c.build_cfg()`, so the guest decodes with the host's resolved config.  Geometry: 22050 Hz, 400-2700 Hz,
GUI defaults -- chunk 8, CRC-16, diff on, gap 0.05, 3-cycle taper -- AWGN 10 dB.  The C encoder's sample count
matches the Python reference.

- **86Box FPU, fixed in the VM config.** Without `fpu_softfloat` 86Box computes the x87 in 53-bit doubles.
  musl's i386 `sin`/`cos` range reduction (`x*invpio2 + 1.5*2^63 - 1.5*2^63`) needs the 64-bit mantissa, so
  any argument past pi/4 came back unreduced: the chirp table was +-1e37 and the decode got NaN everywhere.
  A real P54C has the 80-bit x87.  `fpu_softfloat: 1` is now in `linuxpuppet.vm-ne0k-ms5172-p54c`; with it the
  guest's first 40 symbols are bit-identical to the same i586 binary on the host., OFDM got away with it
  through `OFDM_C89_MATH` and small twiddle arguments.
- **Memory.** Decoder workspace: 48 MB at 0.15 s, 95 MB at 0.3 s, 175 MB at 0.5 s.  The VM has 16 MB, so
  measuring needed `mem_size` raised to 256 MB temporarily.  Most of it is `css_retro`'s whole-frame envelope
  pass: one FFT over the frame history -- 1M points at 0.15 s, 4M at 0.5 s -- three half-spectra and three
  history copies, about 29 MB at 0.15 s.  `hist`, `lin` and the frame buffer hold the same frame audio three
  more times (8.7 MB at 0.15 s).
- **CPU** -- host callgrind, i586 x87 build: 313-376M instructions per second of audio at every symbol length.
  `css_corr_decide` (8-slice MF) is 62-67%, `css_ifslope_run`, Bluestein DFT, 14%, `css_whiten_run` 6-14%,
  retro 8-9%.  Each MF call is 1 forward FFT plus 16 inverse FFTs (8 slices x up/down), each over the whole
  3-symbol ring buffer -- 16K points at 0.15 s, 64K at 0.5 s -- although only the lags inside the timing search
  window are read.
- **Guest, P54C-75, softfloat, 256 MB:** 0.15 s, 1 frame, 20.5 s audio: 1/1 frames, decode 192 s =
  **9.4x slower than real time**; encode 0.024x.  0.3 s, 1 frame, 40.1 s audio: 1/1, decode 382 s =
  **9.5x**.  0.5 s was stopped -- the host count is 376M instructions per audio second, the highest of the three,
  so it is not real time either.  With softfloat the emulator ran at ~69% speed; guest times are emulated time.
- `mem_size` is back to 16384 in the VM config; only `fpu_softfloat` stays.

## CSS: windowed segment MF (2026-11-21, C only, uncommitted)

`css_corr.c` 6-segment path (`decide_seg`): every value the decision reads is a lag inside the search
window, so each segment is now correlated over [lo, hi) only, with an FFT of pow2 >= window + segment
length - 1 -- size classes 16 .. nfft/2, template spectra precomputed per class; a window past nfft/2 falls
back to the full-ring transform.  The snr_db noise estimate spans the whole ring, so the winner's
envelope stays one full-ring irfft with the full template -- was the sum of 6 segment irffts, and the loser's
envelope is no longer computed.  Same values to rounding.  The legacy per-slice path -- `mf_window` hann,
sps < 96 -- is unchanged.

Why it cannot touch the live receiver: the live CSS RX -- `css_longrx` tiers: `css_decoder.decode_longsym_mf`
+ libcssmf `css_mf.c`, and `css_pll_c.TrkStream` = `css_trk.c` -- does not include `css_corr.c`; only
`css_pll` -- PllStream, decoder `pll_c`, no longer live since 2026-11-18 -- does.  So the 0.01-amplitude live
decodes -- laptop_quiet `20261121_120345_fix_sig_a0.01`, MF path -- are unaffected by construction.  No Python
change: the reference's numbers do not move.

Checks:
- Bench -- host, same i586 x87 binary: 0.15 / 0.3 / 0.5 s x 3 frames at 10 dB, every symbol's peak, bit,
  conf, snr identical at trace precision, 1052 symbols; 0.15 and 0.3 s at 0 .. -21 dB: frame results and
  events identical, down to where frames start failing -- 0.15 s: 2/3 at -19 dB, 0/3 at -21 dB, both builds.
- Host instructions -- callgrind, 1 frame: 0.15 s 7.99G -> 5.07G (1.58x), 0.3 s 15.74G -> 9.71G (1.62x).
  `css_corr_decide` 4.79G -> 1.84G (2.6x) at 0.15 s; it is now 36%, `css_ifslope_run` 25%, `css_whiten_run`
  21%, retro 25% -- inclusive, overlapping.
- Guest, P54C-75, softfloat, 256 MB, 1 frame at 10 dB: 0.15 s decode 192 s -> 142 s -- **6.9x slower than
  real time**, was 9.4x -- 0.3 s 382 s -> 280 s (**7.0x**, was 9.5x); 1/1 frames, same events.  That is 1.35x,
  less than the host's 1.58x: on the P54C the x87 FFT butterflies are a smaller share than in callgrind's
  instruction count, so the untouched stages -- IF-slope, whitening, retro -- weigh more.
- Workspace +1.1 MB at 0.15 s, size-class spectra + full templates.

## TODO

- [ ] CSS on P54C needs about 7x more on CPU, after the windowed MF, and must fit in 16 MB.  Next, largest
      first: IF-slope -- Bluestein over a chirp-length DFT, 25% -- on a power-of-2 FFT; whitening (21%);
      whole-frame retro envelopes in blocks -- overlap-save, memory O(sps) instead of O(frame), 25% CPU and
      most of the memory; one frame history instead of three copies; drop the full-ring segment spectra,
      the windowed path only falls back to them past nfft/2.  Even all of it likely leaves the P54C short
      of real time, so it also needs a leaner receiver, not just tuning.

- [ ] Try the half-period fold to cut the refine FFT cost (~25%).  The reference is periodic by
      L = n_fft/2, so corr = xcorr(rx[i] + rx[i+L], ref[0:L]) + xcorr(rx[i+2L..], ref[0:cp]): two forward
      1024-point FFTs plus one inverse instead of a 2048-point forward + inverse.  py+C; results change
      only at rounding level, so no weak-signal risk.  Estimated ~0.1 s of the 1.70 s guest decode,
      unmeasured.
