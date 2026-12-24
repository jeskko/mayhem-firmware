/*
 * Copyright (C) 2026 Jarkko Vääräniemi
 *
 * This file is part of PortaPack.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

/*
 * DMR (ETSI TS 102 361-1) BPTC(128,77): the FEC protecting the
 * Embedded Signalling LC payload -- the redundant per-superframe
 * Group/Private Voice LC, Talker Alias, and GPS Info messages carried
 * in voice frames B-F's "sync" bit position (see dmr_bptc19696.hpp's
 * header comment: this is that "fragmented voice-embedded-signalling
 * variant" it flags as a separate, not-yet-implemented path -- now
 * implemented here). A DIFFERENT BPTC variant from BPTC(196,96)
 * (CSBK/Data Header/Full LC): smaller matrix, single-pass row-only
 * correction, and a simple mod-31 checksum instead of a CRC.
 *
 * Structure, confirmed against dsd-fme's src/bptc.c
 * (BPTC_128x77_Extract_Data) and src/dmr_dburst.c (its caller):
 *
 *   - Input is 128 bits: the 4 voice frames B/C/D/E each contribute
 *     one 32-bit fragment (the middle 32 of that frame's 48-bit
 *     embedded-signalling field -- the outer 8+8 bits are separate EMB
 *     framing, not part of this payload), concatenated B,C,D,E in
 *     order into bits128[0..127].
 *   - Reshaped column-major into an 8-row x 16-col matrix:
 *     m[row][col] = bits128[col*8 + row].
 *   - Rows 0-6 (7 rows): each a systematic Hamming(16,11,4) codeword
 *     (11 data bits in cols 0-10, 5 parity bits in cols 11-15). Row 7
 *     is NOT a data row -- it's a per-column even-parity check across
 *     rows 0-6.
 *   - Cols 11-14 use the SAME HAMMING_15_11_3_PARITY table as
 *     dmr_bptc19696.cpp (confirmed byte-identical against dsd-fme's
 *     Hamming_16_11_4_m_G generator matrix); col 15 is the overall
 *     parity bit that makes it SECDED (16,11,4).
 *   - Decoding: a row with a non-zero syndrome and odd overall parity
 *     has a single error, corrected as usual. A non-zero syndrome with
 *     EVEN overall parity is a double error, which plain Hamming(15,11)
 *     would silently miscorrect. If exactly one row has one, the row-7
 *     column parity shows which columns are wrong, and the pair of
 *     those columns whose syndromes XOR to the row's syndrome is
 *     flipped. Seen on air: the "Jarkko" talker alias block on the
 *     voice_call_ts2 recording has exactly this pattern. The caller's
 *     mod-31 checksum remains the accept/reject gate.
 *   - Payload extraction (77 bits: 72 data + 5 checksum): rows 0-1
 *     cols 0-10 (11 bits each, 22 bits) + rows 2-6 cols 0-9 (10 bits
 *     each, 50 bits) = 72 data bits, then rows 2-6 col 10 (1 bit each,
 *     5 bits) = the checksum.
 */

#ifndef __DMR_BPTC12877_H__
#define __DMR_BPTC12877_H__

#include <cstdint>

namespace ui::external_app::dmr_rx::dmr {

// bits128: one bit per byte (0 or 1), the 4 concatenated 32-bit
// embedded-signalling fragments (frames B,C,D,E in order).
// out72: one bit per byte (0 or 1), the 72-bit Embedded LC payload
// (PF+Reserved+FLCO(8) + FID(8) + Data(56), same header shape as Full
// LC minus the RS(12,9) field it doesn't have).
// checksum5: the 5 raw checksum bits extracted alongside (caller
// checks these against a mod-31 sum of out72 -- see
// dmr_embedded_lc.hpp -- since that check, not this function, is what
// actually gates trust in the result).
// Returns false if any row stayed uncorrectable (see the header comment
// for what is corrected) -- callers should treat out72/checksum5 as
// unreliable in that case.
bool bptc12877_decode(const uint8_t bits128[128], uint8_t out72[72], uint8_t checksum5[5]);

}  // namespace ui::external_app::dmr_rx::dmr

#endif /*__DMR_BPTC12877_H__*/
