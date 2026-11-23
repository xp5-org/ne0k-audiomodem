# Sparse (matching-pursuit) channel estimation: offline prototype

Status 2026-11-18: **prototype only**, numpy, not wired into `ofdm_modem.py`, `libofdm` or modemgui.

- `sparse_chanest.py` -- estimators: MP1 / MP2 / OMP -- Kang & Iltis, ICASSP 2008, the PDF beside the
  container's testlists -- plus OMP with continuous delays -- "NOMP": each new tap refined off the grid,
  then one cyclic re-refinement of all taps -- the paper's 99 %-energy N_c rule, noise-threshold
  stopping, per-symbol tap tracking, and an LS fallback when the fit hits the tap cap, finds nothing,
  or leaves more than `RESID_MAX` (2) x sigma2 per bin unexplained.
- `sparse_chanest_sim.py` -- harness on the modem's own frame -- build_config: n_fft 1024, CP 0.25,
  pilots every 8, SYNC every 32, window at CP end, 30 ppm clock offset -- analytic-signal channel
  with true time-varying delays.  `python3 sparse_chanest_sim.py` runs the matrix in ~15 s on 80 cores.
- `sparse_chanest_replay.py` -- the same receivers on REAL over-the-air probes from modemgui diag
  sessions, see "Over the air" below.  `python3 sparse_chanest_replay.py CORPUS [--no-fallback]`.

## What the modem does today -- for contrast

Dense per-carrier LS: H = mean(CE, SYNC1), each later SYNC overwrites, pilot phase intercept + slope
per data symbol, one-tap ZF.  No sparse/delay-domain estimator anywhere -- ofdm_dem / ofdm_cxdem /
ofdm_probe / ofdm_cxprobe; `ofdm_isi_ratio` IFFTs H but only for an energy ratio.

## Formulation

Frequency-domain form of the paper's r = T f + n, which fits a passband modem whose occupied bins
are a slice of the FFT: h_ls[k] = sum_l f_l e^{-j 2 pi k tau_l / N}, k = observed bins -- all occupied
bins on CE/SYNC, pilot bins on data symbols.  Delay resolution is ~1/bandwidth = 13-19 samples at
48 kHz, so true echoes are off any integer grid: that is where NOMP's refinement pays at high SNR.
Pilot-only fits alias at N / pilot_spacing = 128 samples (2.7 ms) and can hold at most ~pilots/2 taps --
10 pilots audio band, 7 ham band; the paper had 66.

## Simulation -- bits per data carrier = mean log2(1 + SINR_k); 12 seeds, 16-QAM data, 30 ppm

| cell | SNR | ls_hold, today | nomp_hold | pilot_nomp | auto |
|---|---|---|---|---|---|
| audio / awgn | 10 / 20 / 30 | 2.44 / 5.64 / 8.95 | 3.25 / 6.45 / 9.76 | 3.29 / 6.46 / 9.77 | 3.25 / 6.45 / 9.76 |
| audio / room_early | 10 / 20 / 30 | 1.99 / 4.95 / 8.35 | 2.46 / 5.48 / 8.60 | 1.75 / 3.41 / 4.03 | 2.43 / 5.48 / 8.60 |
| audio / room_tail | 10 / 20 / 30 | 1.42 / 2.35 / 2.55 | 1.65 / 2.48 / 2.56 | 1.35 / 2.11 / 2.14 | 1.64 / 2.39 / 2.54 |
| audio / room_moving | 10 / 20 / 30 | 0.95 / 1.30 / 1.35 | 0.97 / 1.31 / 1.32 | 1.22 / 1.92 / 2.25 | 1.13 / 1.46 / 1.49 |
| ham / hf_moderate | 10 / 20 / 30 | 0.86 / 1.18 / 1.11 | 0.88 / 1.21 / 1.10 | 1.73 / 4.07 / 6.68 | 1.53 / 4.00 / 6.31 |
| ham / hf_poor | 10 / 20 / 30 | 0.52 / 0.61 / 0.76 | 0.54 / 0.60 / 0.76 | 1.24 / 3.67 / 5.11 | 1.01 / 3.57 / 4.94 |
| ham / hf_flutter | 10 / 20 / 30 | 0.47 / 0.50 / 0.51 | 0.48 / 0.50 / 0.50 | 0.98 / 1.81 / 1.98 | 0.62 / 0.80 / 0.98 |
| ham / room_early | 10 / 20 / 30 | 2.06 / 4.97 / 8.21 | 2.35 / 5.32 / 8.34 | 1.68 / 3.22 / 3.30 | 2.33 / 5.32 / 8.34 |
| ham / room_moving | 10 / 20 / 30 | 0.95 / 1.33 / 1.30 | 0.95 / 1.31 / 1.27 | 0.99 / 1.75 / 1.93 | 0.95 / 1.31 / 1.28 |

Channels: room_early = direct + 7 reflections in 5 ms, inside the CP; room_tail = that + RT60 300 ms
diffuse tail 10 dB down, runs past CP and symbol; room_moving = room_early + a -6 dB echo off someone
swaying 0.1 m at 0.8 Hz (+-0.58 ms, Doppler to ~3 Hz/kHz); hf_* = two Rayleigh paths with Gaussian
Doppler (ITU-R F.1487 style): moderate 1 ms / 0.5 Hz, poor 2 ms / 1 Hz, flutter 2 ms / 10 Hz.
Full per-scheme tables -- NMSE, BER, MP1, OMP, tracking, spline -- print from the harness.

`auto` = nomp_hold; per data symbol it switches to the pilot-only NOMP fit when the held channel misses
the pilots by > 4x noise AND > -15 dB of the channel power, and only when the reference fit is sparse --
no LS fallback, taps <= pilots / 2.  The sparsity gate was added after the over-the-air replay below;
it gives up the simulated moving-room gain, which real rooms say is the right trade.

## Over the air -- laptop acoustic link, 2026-11-17

Corpus: `test_objoutput/css_corpus/laptop_sessions` -- m6600 <-> mac, speaker to mic, 400-9000 Hz band.
The yardstick is the OFDM handshake probe: every symbol is known, and its last two periodic symbols +
the 32, 13 at n_fft 4096, measurement symbols reproduce a data burst's CE+SYNC1 reference and the data
symbols held against it.  Every 8th carrier plays the pilot; the rest are scored.  7 of 9 probes scored;
the 2 mac-side 512/1024 captures lock but their measurement block is not found.

| probe | n_fft / CP | carriers | taps, NOMP | ls_hold | nomp_hold, fallback off | nomp_hold / auto | pilot_nomp | pilot_spl |
|---|---|---|---|---|---|---|---|---|
| m6600 090403 | 512 / 0.5 | 92 | 39 | 3.02 | 3.18 | 3.02 | 0.83 | 0.59 |
| m6600 090636 | 512 / 0.5 | 92 | 39 | 3.20 | 3.20 | 3.20 | 0.83 | 0.56 |
| m6600 090821 | 1024 / 0.5 | 184 | 71 | 3.36 | 2.37 | 3.36 | 1.80 | 0.68 |
| m6600 091124 a | 4096 / 0.375 | 734 | 197 | 6.77 | 6.41 | 6.77 | 3.93 | 4.12 |
| m6600 091124 b | 4096 / 0.375 | 734 | 206 | 6.15 | 6.05 | 6.15 | 3.86 | 4.13 |
| mac 091126 a | 4096 / 0.375 | 734 | 180 | 4.83 | 4.73 | 4.83 | 3.33 | 3.23 |
| mac 091126 b | 4096 / 0.375 | 734 | 180 | 4.99 | 4.83 | 4.99 | 3.29 | 3.19 |

**A real room is not sparse at these bandwidths.**  39-206 taps; the sparse fit, forced, loses 0.1-1.0
bit/carrier on 6 of 7 probes, gains 0.16 on one.  With the residual fallback every sparse scheme
returns exactly today's LS, and `auto` never switches.  Per-symbol pilot fits, the paper's scheme, lose
1.4-2.9 bits.  The dominant loss is ISI, probe ISI penalty 6-11 dB at n_fft 512/1024, which no
one-tap estimator removes; n_fft 4096 -- 85 ms symbols, 11.7 Hz carriers -- shows almost none and doubles
the bits, consistent with "buy guard time, not estimator cleverness" for rooms.

## Findings

1. **Rooms, OTA: keep LS.**  The residual fallback is mandatory, not optional; with it the sparse
   path is harmless.  A long reverb tail makes room channels dense: MP was the paper's answer to a
   SPARSE underwater channel, and an indoor acoustic channel is not one.
2. **Static simulated channels**: a full-band NOMP fit beats LS -- +0.8 bit in AWGN = the LS reference's
   noise discarded; +0.3-0.5 bit in sparse rooms.  OTA rooms were never sparse enough to collect it.
3. **The paper's ordering holds** in simulation: NOMP >= OMP >= MP1 >= MP2.
4. **Fast-changing sparse channels -- HF, simulation: holding H for 32 symbols fails and sparsity
   rescues it.**  0.5-1 Hz Doppler drops today's estimator to ~1 bit/carrier at any SNR; per-symbol
   NOMP on 7 pilots reaches 4-6.7 bits at 20-30 dB, `auto` within ~0.2-0.4 bit of that.  Cubic spline
   across the same pilots gets nothing.  Not yet confirmed on a real HF capture.
5. **Tap tracking** -- support held, gains refit from pilots -- never beat the plain per-symbol pilot fit.
6. **10 Hz flutter** is out of reach at this geometry, Doppler ~1/4 of the carrier spacing = ICI.

## Caveats

HF results are simulation only.  The OTA corpus is one room, two laptops, 7 probes.  Simulation:
analytic-signal channel, no W-OFDM taper, ideal timing.  `sigma2` comes from the two identical
reference symbols, which under-reads ISI.

## Next steps -- not done

- A real HF / ionospheric capture -- ham-band SSB, 200-2700 Hz -- through `sparse_chanest_replay.py`: the
  only place the sparse path is predicted to win.  The rtl-sdr / BT-Car FM link is a radio but not a
  multipath one.
- Compare against simply shortening `sync_period` on HF (airtime cost 1/(P+1)).
- Tune `auto` for flutter.
- If kept: C port beside ofdm_dem / ofdm_cxdem, selected by a cfg field `chanest = ls | nomp | auto`,
  default ls, with the residual fallback built in.
