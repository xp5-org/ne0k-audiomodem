/* settings_c89.h -- settings only the C89 build has (no Qt widget in UI_MAP.md section 6).
 * Included at the end of SETF[] by settings_tab.h; gen_settings.sh keeps the include. */
    /* RobustLink (Modulation "OFDM RobustLink"): repetition BPSK + MRC, decodes ~20 dB under the room.
       One-way, no negotiation: both ends need the same n_fft, cp, band, groups, fec and ecc. */
    { 3, "RobustLink (both ends equal)", "FFT size", "rl.n_fft", (char)'C', "4096", "1024|2048|4096", 0, 0 },
    { 3, "RobustLink (both ends equal)", "Cyclic prefix ratio", "rl.cp_ratio", (char)'C', "0.375", "0.25|0.375|0.5", 0, 0 },
    { 3, "RobustLink (both ends equal)", "Low edge (Hz)", "rl.freq_lo", (char)'F', "400", "", 100, 20000 },
    { 3, "RobustLink (both ends equal)", "High edge (Hz)", "rl.freq_hi", (char)'F', "9000", "", 200, 22000 },
    { 3, "RobustLink (both ends equal)", "Bits per symbol (groups)", "rl.groups", (char)'C', "16", "1|2|4|8|16|32|64", 0, 0 },
    { 3, "RobustLink (both ends equal)", "FEC", "rl.fec", (char)'C', "cc", "cc|rs", 0, 0 },
    { 3, "RobustLink (both ends equal)", "RS parity bytes", "rl.ecc", (char)'I', "10", "", 2, 64 },
    { 3, "RobustLink", "Lead-in symbols (TX)", "rl.n_lead", (char)'I', "6", "", 0, 30 },
    { 3, "RobustLink", "TX amplitude", "rl.amplitude", (char)'F', "0.5", "", 0.001, 1 },
    { 3, "RobustLink", "Tracking (RX)", "rl.track", (char)'C', "clock", "clock|dd|resync", 0, 0 },
    { 3, "RobustLink", "Combining (RX)", "rl.mrc", (char)'C', "noise", "noise|white", 0, 0 },
    { 3, "RobustLink", "Acquisition gate (RX)", "rl.gate", (char)'F', "0.18", "", 0.13, 0.9 },
    /* OFDM power save (the Qt app has css.power_save only; its OFDM receiver is always gated at ofdm.carrier_db).
       Off: gate-free receiver (ofdm_live.c), every sample searched.  On: the shared ofdm_rxs path, 50 ms RMS gate
       at ofdm.carrier_db -- nothing under it is decoded.  Applied at POWER ON / RESTART. */
    { 3, "Receive", "Power save: decode only above the carrier threshold", "ofdm.power_save", (char)'B', "False", "", 0, 0 },
