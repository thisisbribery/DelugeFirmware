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
	uint32_t subPhase; ///< The sub's cycle: two of the DCO's. Its top bit is the flip-flop, the rest the DCO's phase
	uint32_t pwPhase;  ///< Where the pulse goes from low to high, in the DCO's phase
	uint32_t pwAtSquare, pwPerKnob; ///< This note's pulse width range, from Slop, in phase
	uint32_t pitchMul;              ///< This note's tuning, from Slop: 1 = 2^31
	float level;                    ///< This note's level, from Slop
	int32_t sawLevel, pulseLevel;   ///< The saw's and pulse's levels when on
	// Levels against the saw's 1, 1 = 2^29: where the last buffer ended
	int32_t saw, pulse, sub, noise;
	// The levels the sub and noise knobs ask for, and the positions they're for (worked out when a knob moves)
	int32_t subFor, subLevel, noiseFor, noiseLevel;
	// 2^62 / (increment shifted up to 32 bits), and that shift, for the increment they're for
	uint32_t recipFor, recip, recipShift;
	uint32_t seeds[4];    ///< The noise's next four
	int32_t noiseTail[4]; ///< and its last four
	bool started;
	// The render's settings, and the raw controls its knobs came from
	int32_t rawPw, rawSub, rawNoise;
	DcoSettings settings;
};

/// A new note: slop (0 to 1) spreads its tuning, pulse width range and level. seed varies per note.
void triggerDco(DcoVoice& v, float slop, uint32_t seed);

/// Add n samples into out. A full saw is amplitude, which ramps by amplitudeIncrement a sample. baseIncrement is the
/// Deluge's pitch, a cycle being 2^32.
void renderDco(DcoVoice& v, const DcoSettings& s, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
               int32_t amplitudeIncrement);

} // namespace deluge::dsp::drum_synth::bruno106
