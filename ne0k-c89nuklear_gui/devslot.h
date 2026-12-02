/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* devslot.h -- Settings > I/O: the Input and Output slots and the Radios, turned into aio.h addresses.  C89.
 *
 * Every device the station opens has a role: the main link, port 0, link 2 to 4, ports 1 to 3, or for a slot the
 * vocoder.  Radios, radio.rK_*, are Plutos, RTL-SDRs, GNU Radio nodes and sdrd radios; a radio does receive and
 * transmit for its role, or one half, and an RTL-SDR only receives.  Input 1 to 4 and Output 1 to 4 mirror each other:
 * sound cards and WAV files, each with a role
 *   DS_MODEM        the main link, port 0, in place of the I/O dock's pick
 *   DS_PORT1..3     that port's link, ports.c
 *   DS_VOICE        the vocoder's microphone or headset, spk.h
 * For a role and a direction the radio wins, then the lowest slot number; ds_addr names who won.
 *
 * Addresses, aio.h's:
 *   sound     DEVICE or default, then #b24 or #b32f for the bit depth and #left or #right for the channel
 *   file      file:PATH
 *   pluto     sdr:pluto:DEVICE,f=,txf=,rxch=,txch=,gain=,atten=[,rate=][@RATE], @RATE = Channel bandwidth / 0.84
 *   sdrd      sdr:sdrd:HOST:PORT/DEVICE and the same options
 *   rtlsdr    rtlsdr:FREQM,g=GAIN[,p=PPM][,d=INDEX], receive only
 *   gnuradio  iq:HOST:PORT, or gr:HOST:PORT for real audio, /sc16 for that wire format; a medium started here is
 *             127.0.0.1 and base port + node, ds_gr_medium
 * The voice chain, ds_chain, runs level, band filter, compressor and AGC on 8 kHz speech; the links get none of it,
 * since OFDM needs a linear path.
 *
 * KEYS_READ_BY: input.i1_on input.i1_use input.i1_type input.i1_device input.i1_rate input.i1_bits input.i1_channel
 * KEYS_READ_BY: input.i1_level_db input.i1_filter input.i1_lo_hz input.i1_hi_hz input.i1_compressor input.i1_agc
 * KEYS_READ_BY: input.i1_agc_db input.i1_ptt_key
 * KEYS_READ_BY: input.i2_on input.i2_use input.i2_type input.i2_device input.i2_rate input.i2_bits input.i2_channel
 * KEYS_READ_BY: input.i2_level_db input.i2_filter input.i2_lo_hz input.i2_hi_hz input.i2_compressor input.i2_agc
 * KEYS_READ_BY: input.i2_agc_db input.i2_ptt_key
 * KEYS_READ_BY: input.i3_on input.i3_use input.i3_type input.i3_device input.i3_rate input.i3_bits input.i3_channel
 * KEYS_READ_BY: input.i3_level_db input.i3_filter input.i3_lo_hz input.i3_hi_hz input.i3_compressor input.i3_agc
 * KEYS_READ_BY: input.i3_agc_db input.i3_ptt_key
 * KEYS_READ_BY: input.i4_on input.i4_use input.i4_type input.i4_device input.i4_rate input.i4_bits input.i4_channel
 * KEYS_READ_BY: input.i4_level_db input.i4_filter input.i4_lo_hz input.i4_hi_hz input.i4_compressor input.i4_agc
 * KEYS_READ_BY: input.i4_agc_db input.i4_ptt_key
 * KEYS_READ_BY: output.o1_on output.o1_use output.o1_type output.o1_device output.o1_rate output.o1_bits
 * KEYS_READ_BY: output.o1_channel output.o1_level_db output.o1_filter output.o1_lo_hz output.o1_hi_hz
 * KEYS_READ_BY: output.o1_compressor output.o1_agc output.o1_agc_db output.o1_key_line output.o1_key_device
 * KEYS_READ_BY: output.o2_on output.o2_use output.o2_type output.o2_device output.o2_rate output.o2_bits
 * KEYS_READ_BY: output.o2_channel output.o2_level_db output.o2_filter output.o2_lo_hz output.o2_hi_hz
 * KEYS_READ_BY: output.o2_compressor output.o2_agc output.o2_agc_db output.o2_key_line output.o2_key_device
 * KEYS_READ_BY: output.o3_on output.o3_use output.o3_type output.o3_device output.o3_rate output.o3_bits
 * KEYS_READ_BY: output.o3_channel output.o3_level_db output.o3_filter output.o3_lo_hz output.o3_hi_hz
 * KEYS_READ_BY: output.o3_compressor output.o3_agc output.o3_agc_db output.o3_key_line output.o3_key_device
 * KEYS_READ_BY: output.o4_on output.o4_use output.o4_type output.o4_device output.o4_rate output.o4_bits
 * KEYS_READ_BY: output.o4_channel output.o4_level_db output.o4_filter output.o4_lo_hz output.o4_hi_hz
 * KEYS_READ_BY: output.o4_compressor output.o4_agc output.o4_agc_db output.o4_key_line output.o4_key_device
 * KEYS_READ_BY: radio.r1_on radio.r1_role radio.r1_type radio.r1_direction radio.r1_device radio.r1_host
 * KEYS_READ_BY: radio.r1_port radio.r1_gr_signal radio.r1_gr_medium radio.r1_gr_format
 * KEYS_READ_BY: radio.r1_gr_nodes radio.r1_gr_base_port radio.r1_gr_node radio.r1_gr_noise_amp radio.r1_rx_mhz radio.r1_tx_mhz radio.r1_rx_chain radio.r1_tx_chain
 * KEYS_READ_BY: radio.r1_rate_ksps radio.r1_bw_khz radio.r1_gain_db radio.r1_atten_db radio.r1_rtl_ppm radio.r1_rtl_index
 * KEYS_READ_BY: radio.r2_on radio.r2_role radio.r2_type radio.r2_direction radio.r2_device radio.r2_host
 * KEYS_READ_BY: radio.r2_port radio.r2_gr_signal radio.r2_gr_medium radio.r2_gr_format
 * KEYS_READ_BY: radio.r2_gr_nodes radio.r2_gr_base_port radio.r2_gr_node radio.r2_gr_noise_amp radio.r2_rx_mhz radio.r2_tx_mhz radio.r2_rx_chain radio.r2_tx_chain
 * KEYS_READ_BY: radio.r2_rate_ksps radio.r2_bw_khz radio.r2_gain_db radio.r2_atten_db radio.r2_rtl_ppm radio.r2_rtl_index
 * KEYS_READ_BY: radio.r3_on radio.r3_role radio.r3_type radio.r3_direction radio.r3_device radio.r3_host
 * KEYS_READ_BY: radio.r3_port radio.r3_gr_signal radio.r3_gr_medium radio.r3_gr_format
 * KEYS_READ_BY: radio.r3_gr_nodes radio.r3_gr_base_port radio.r3_gr_node radio.r3_gr_noise_amp radio.r3_rx_mhz radio.r3_tx_mhz radio.r3_rx_chain radio.r3_tx_chain
 * KEYS_READ_BY: radio.r3_rate_ksps radio.r3_bw_khz radio.r3_gain_db radio.r3_atten_db radio.r3_rtl_ppm radio.r3_rtl_index
 * KEYS_READ_BY: radio.r4_on radio.r4_role radio.r4_type radio.r4_direction radio.r4_device radio.r4_host
 * KEYS_READ_BY: radio.r4_port radio.r4_gr_signal radio.r4_gr_medium radio.r4_gr_format
 * KEYS_READ_BY: radio.r4_gr_nodes radio.r4_gr_base_port radio.r4_gr_node radio.r4_gr_noise_amp radio.r4_rx_mhz radio.r4_tx_mhz radio.r4_rx_chain radio.r4_tx_chain
 * KEYS_READ_BY: radio.r4_rate_ksps radio.r4_bw_khz radio.r4_gain_db radio.r4_atten_db radio.r4_rtl_ppm radio.r4_rtl_index
 */
#ifndef NE0K_DEVSLOT_H
#define NE0K_DEVSLOT_H

#define DS_SLOTS 4
#define DS_MODEM 0
#define DS_PORT1 1
#define DS_VOICE 4
#define DS_RX 0
#define DS_TX 1

typedef struct {
    const char *(*sv)(const char *key, const char *def);
    double (*num)(const char *key);
} ds_host;

void ds_init(const ds_host *h);

/* The address for use and dir.  1: claimed, addr filled and who names the slot or radio, "Input 2" or "Radio 1";
   0: nothing claims it; -1: claimed but refused, err says why. */
int  ds_addr(int use, int dir, char *addr, int cap, char *who, int whocap, char *err, int errlen);
/* RX chain 2 of Settings > MIMO-OFDM, receive diversity on the main link: the main link radio's other RX chain,
   mimo.rx2_source chain, or the radio that is on with the role mimo_rx2, MIMO-OFDM RX chain 2, tuned and clocked as
   the main link radio.  Both must be Pluto or sdrd radios.  1: addr, an sdr: address with that rxch=, and who;
   0: diversity off; -1: refused, err says why.
   KEYS_READ_BY: mimo.rx_diversity mimo.rx2_source mimo.rx2_chain */
int  ds_div_addr(char *addr, int cap, char *who, int whocap, char *err, int errlen);
/* the slot that claims use and dir, 1 .. DS_SLOTS, 0 none or a radio */
int  ds_slot(int use, int dir);
/* the radio for use and dir when it is a GNU Radio node of a medium this program starts, gr_medium start: its
   number and the medium's nodes, base port, node index, noise and wire format for aio_gr_local; 0 otherwise */
int  ds_gr_medium(int use, int dir, int *nodes, int *base, int *node, double *noise, char *fmt, int fcap);
/* the sample rate of the slot that claims use and dir, 0 when none or a radio does */
int  ds_rate(int use, int dir);
/* Output slot of use: 0 none, 1 key-up tone, 2 serial RTS, 3 serial DTR; dev the serial port */
int  ds_key_line(int use, char *dev, int cap);
/* the microphone slot's PTT key, or def when it is blank or there is none */
const char *ds_ptt_key(const char *def);
/* every key of the three sections, joined into sig, so a caller sees a change */
void ds_sig(char *sig, int cap);

/* the voice chain of one slot, at rate */
typedef struct {
    double gain, b[2][3], a[2][2], z[2][2];
    int nbq;
    double comp_thr, comp_ratio, comp_env, comp_make, att, rel;
    int agc;
    double agc_tgt, agc_env, agc_gain, agc_up, agc_dn;
} ds_chain;
/* 1 when slot k of dir is on, 0 otherwise; c is set up from it either way, a pass-through when off */
int  ds_chain_init(ds_chain *c, int dir, int slot, double rate);
void ds_chain_run(ds_chain *c, float *x, long n);

#endif
