/*
 * BRASH101's oscillator, built to cost what the Deluge's own oscillators do.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The saw, pulse, locked sub and white noise of brash101.h in whole numbers, straight into the voice's buffer, as
 * BRUNO106's are (bruno106_dco.h): plain waves four samples at a time, then each step's PolyBLEP (Ultramaster KR-106,
 * Karl LaRocca, GPL-3.0) at the four samples round it. The waves are made without DC, so there is no coupling cap to
 * run. Not affiliated with or endorsed by Roland.
 */

#pragma once

#include "dsp/drum_synth/brash101.h"
#include "dsp/drum_synth/dco_parts.h"
#include <cstdint>

namespace deluge::dsp::drum_synth::brash101 {

/// What a render needs from the patch and controls. The knobs are the controls' own 0 to 0x7F00.
struct VcoSettings {
	int32_t pulse, saw, sub, noise;
	int32_t pw;
	SubMode subMode;
};

/// One voice's running state. All zeros, then triggerVco(), is a valid start.
struct VcoVoice {
	// First what a plain saw looks at every buffer, close together
	uint32_t phase4;       ///< Four VCO cycles are 2^32: the top two bits are the sub's flip-flops
	uint32_t baseFor, inc; ///< As bruno106::DcoVoice's
	int32_t saw;           ///< The saw's level where the last buffer ended, 1 = 2^29
	int32_t rawPulse, rawSaw, rawSub, rawNoise, rawPw; ///< The raw controls the settings' knobs came from
	bool plain;                                        ///< The last buffer ended with the saw alone, or nothing
	bool started;

	uint32_t pwPhase;                          ///< Where the pulse falls, in the VCO's phase
	uint32_t pitchMul;                         ///< This note's tuning, from Slop: 1 = 2^31
	int32_t perKnob, subPerKnob, noisePerKnob; ///< This note's levels, from Slop, per knob step
	int32_t pulse, sub, noise;                 ///< The others' levels where the last buffer ended
	dco::Reciprocal reciprocal;
	uint32_t seeds[4];    ///< The noise's next four
	VcoSettings settings; ///< The render's settings
};

/// A new note. The VCO runs free: a voice carrying on keeps its phase, a fresh one starts somewhere random. slop (0 to
/// 1) spreads this note's tuning and level.
void triggerVco(VcoVoice& v, float slop, uint32_t seed);

/// Add n samples into out. A full saw is amplitude, which ramps by amplitudeIncrement a sample. baseIncrement is the
/// Deluge's pitch, a cycle being 2^32.
void renderVco(VcoVoice& v, const VcoSettings& s, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
               int32_t amplitudeIncrement);

} // namespace deluge::dsp::drum_synth::brash101
