/*
 * BRASH101: an SH-101 style oscillator section as a Deluge synth engine.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * One VCO making a saw, a pulse and a sub (one or two octaves down, or two down as a 25% pulse) from the same phase,
 * so the sub is locked to it as the SH-101's 4013 flip-flops are, plus white noise, on four mixer levels. Built on
 * BRUNO106's PolyBLEP oscillator (after Ultramaster KR-106, Karl LaRocca, GPL-3.0). The SH-101's facts (sub modes,
 * PWM, mixer) are from its service manual; joebritt/SH101_Disassembled, simozzer/Mz101 and charCulbert/picoh-101 were
 * read as references. The filter is the IR3109 in dsp/filter/bruno106_fast.h with the SH-101's resonance loop
 * (FilterMode::BRASH101); envelopes, LFO, glide and the rest are the Deluge's own. Not affiliated with or endorsed by
 * Roland.
 */

#pragma once

#include <cstdint>

namespace deluge::dsp::drum_synth::brash101 {

/// The SUB OSC switch
enum class SubMode : uint8_t {
	OCT1, ///< One octave down, square
	OCT2, ///< Two octaves down, square
	THIN, ///< Two octaves down, a 25% pulse (low one cycle of the VCO's four)
	NUM,
};

} // namespace deluge::dsp::drum_synth::brash101
