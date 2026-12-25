/*
 * BRUNO106's oscillator, built to cost what the Deluge's own oscillators do.
 *
 * Levels, curves and slop from Ultramaster KR-106, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The saw, pulse, sub and noise of bruno106.h in whole numbers, straight into the voice's buffer. The waves are plain
 * ramps, four samples at a time in NEON; each step's PolyBLEP is added afterwards, only at the four samples round it
 * (the idea of the community firmware's Complex oscillator, #5396), so a low note pays next to nothing for it. Not
 * affiliated with or endorsed by Roland.
 */

#pragma once

#include "dsp/drum_synth/dco_parts.h"
#include <cstdint>

namespace deluge::dsp::drum_synth::bruno106 {

/// What a render needs from the patch and controls. The three knobs are the controls' own 0 to 0x7F00.
struct DcoSettings {
	bool sawOn;
	bool pulseOn;
	int32_t pw;
	int32_t sub;
	int32_t noise;
};

/// One voice's running state. All zeros, then triggerDco(), is a valid start.
struct DcoVoice {
	// First what a plain saw looks at every buffer, close together
	uint32_t subPhase;     ///< The sub's cycle: two of the DCO's. Its top bit is the flip-flop, the rest the phase
	uint32_t baseFor, inc; ///< The increment, and the Deluge's pitch it was worked out from
	int32_t saw;           ///< The saw's level against its full 1 (1 = 2^29) where the last buffer ended
	int32_t rawPw, rawSub, rawNoise; ///< The raw controls the settings' knobs came from
	/// Not 0 if the last buffer ended with the saw alone and every level where the settings want it: 2, or 1 if the
	/// saw's off too
	uint8_t plain;
	bool started;

	uint32_t pwPhase;               ///< Where the pulse goes from low to high, in the DCO's phase
	uint32_t pwAtSquare, pwPerKnob; ///< This note's pulse width range, from Slop, in phase
	uint32_t pitchMul;              ///< This note's tuning, from Slop: 1 = 2^31
	float level;                    ///< This note's level, from Slop
	int32_t sawLevel, pulseLevel;   ///< The saw's and pulse's levels when on
	int32_t pulse, sub, noise;      ///< The others' levels where the last buffer ended
	// The levels the sub and noise knobs ask for, and the positions they're for (worked out when a knob moves)
	int32_t subFor, subLevel, noiseFor, noiseLevel;
	dco::Reciprocal reciprocal;
	uint32_t seeds[4];    ///< The noise's next four
	int32_t noiseTail[4]; ///< and its last four
	DcoSettings settings; ///< The render's settings
};

/// A new note: slop (0 to 1) spreads its tuning, pulse width range and level. seed varies per note.
void triggerDco(DcoVoice& v, float slop, uint32_t seed);

/// Add n samples into out. A full saw is amplitude, which ramps by amplitudeIncrement a sample. baseIncrement is the
/// Deluge's pitch, a cycle being 2^32.
void renderDco(DcoVoice& v, const DcoSettings& s, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
               int32_t amplitudeIncrement);

} // namespace deluge::dsp::drum_synth::bruno106
