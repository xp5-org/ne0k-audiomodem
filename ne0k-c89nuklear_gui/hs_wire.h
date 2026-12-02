/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* hs_wire.h -- the Qt handshake's bit-allocation-table wire format, C89.
 *
 * Port of ofdm_handshake.py / ofdm_modem.py, byte for byte:
 *   bat_to_bytes / bytes_to_bat   per-carrier bits {0,1,2,4,6,8,10,3} <-> 3-bit codes 0..7, MSB first,
 *                                 zero-padded to a byte; any other bit count packs as code 0.  Python has codes
 *                                 0..4 only: 8, 10 and 3 bits, 8-PSK at code 7, read as 0 there
 *   bat_group_for / bat_coarsen   per-group level = the group's SECOND-LOWEST value
 *   bat_fit_wire                  coarsest grouping that keeps 90 % of the deliverable bits inside the
 *                                 128-byte packed budget, else the finest that fits, else the coarsest
 *   bat_rle_pack / bat_rle_unpack the BAT_REPORT / BAT_ACK body: [0x48][g][n u16][codes[::g]] grouped,
 *                                 [0x52][code,run]... run-length, or [0x00][raw]; proof CRCs stay over the
 *                                 RAW bat bytes (the handshake binding packs / unpacks around ofdm_hs).
 * The code stream of a packed table includes its padding codes (len*8/3 of them), as Python's _codes_of does.
 */
#ifndef NE0K_HS_WIRE_H
#define NE0K_HS_WIRE_H

#define HSW_MAX_CARRIERS 4096
#define HSW_MAX_BYTES    (HSW_MAX_CARRIERS * 3 / 8 + 8)
#define HSW_MAX_WIRE     128      /* HS_BAT_MAX_WIRE  */
#define HSW_MIN_KEEP     0.90     /* HS_BAT_MIN_KEEP  */
#define HSW_GROUP        4        /* HS_BAT_GROUP     */
#define HSW_TARGET_CODES 128      /* HS_BAT_TARGET_CODES */

/* bytes written (ceil(3n/8)), or -1 */
int  hsw_bat_to_bytes(const int *bat, int n, unsigned char *out, int cap);
/* n carriers out of a packed table (short tables zero-fill); returns 0, or 1 when the table's size does not
   fit n carriers (bat_wire_carriers check: Python warns and carries on, so does this) */
int  hsw_bytes_to_bat(const unsigned char *b, int len, int n, int *bat);
int  hsw_group_for(int n_carriers);
/* g <= 0: hsw_group_for(n) */
void hsw_bat_coarsen(const int *bat, int n, int g, int *out);
/* budget <= 0: HSW_MAX_WIRE */
void hsw_bat_fit_wire(const int *bat, int n, int budget, int *out);
/* packed length, or -1 when cap is too small */
int  hsw_rle_pack(const unsigned char *bat_bytes, int len, unsigned char *out, int cap);
int  hsw_rle_unpack(const unsigned char *blob, int len, unsigned char *out, int cap);

#endif
