/*
 * Copyright (c) 2026 thisisbribery
 *
 * This file is part of The Synthstrom Audible Deluge Firmware.
 *
 * The Synthstrom Audible Deluge Firmware is free software: you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program.
 * If not, see <https://www.gnu.org/licenses/>.
 */

// BRIBERSAW: one osc that plays a stack of up to 9 detuned saws, in the Virus Hypersaw / JP-8000 supersaw family,
// with Ripsaw-style super sync.
//
// Each saw is a DPW (differentiated parabolic waveform) saw: the parabola of its phase is continuous where the saw
// jumps, so differentiating it gives a saw with far less aliasing than the plain phase ramp. The difference of the
// parabola at this sample and the last one is worked out from the two phases directly ((x - x') (x + x')), so a saw
// keeps no state but its phase, and pitch can move every buffer without a click.
//
// It rides on params a plain saw leaves idle, so they are modulatable, automatable and on the pads:
// - DETUNE is the osc's WAVE INDEX: knob bottom = all saws in unison, middle = a chorus (about half a semitone on the
//   outer pair), top = a wall (an octave).
// - SHAPE is the osc's PULSE WIDTH: 0 = saw, top = square (each saw minus itself half a cycle on), every saw together.
// - SHIFT is the osc's FEEDBACK: every saw becomes a slave hard synced to its own detuned master, and SHIFT takes the
//   slaves from the masters' pitch (0, off) up three octaves. Where a master restarts its slave, the slave steps.
// Menu settings:
// - DENSITY (1 to 9 saws): the centre saw, then the sides from the inside out. The stack is scaled by 1 / sqrt(saws),
//   so changing it keeps about the same loudness.
// - WIDTH (0 to 50): the side saws go into two groups that pan apart, keeping the same power on each side.
// - SUB (0 to 50): a saw or square an octave under the centre saw, not synced.
// When the CPU is dire, it plays 3 saws at most and no SHIFT.

#pragma once

#include <cstdint>

namespace deluge::dsp {

class Bribersaw {
public:
	static constexpr int32_t kMaxSaws = 9;
	static constexpr int32_t kMaxWidth = 50;
	static constexpr int32_t kMaxSub = 50;

	struct Settings {
		uint32_t phaseIncrement; ///< The centre saw's
		int32_t waveIndex;       ///< The osc's WAVE INDEX final value, -2^30 to 2^30: DETUNE
		uint32_t pulseWidth;     ///< As the stock oscs get it (the PULSE WIDTH final value << 1): SHAPE
		int32_t shift;           ///< The osc's FEEDBACK final value: SHIFT
		int32_t density;         ///< 1 to 9 saws
		int32_t width;           ///< 0 to 50
		int32_t subLevel;        ///< 0 (off) to 50
		bool subSquare;          ///< The sub is a square (else a saw)
		bool cheap;              ///< The CPU is dire: 3 saws at most, no SHIFT
	};

	/// Start a note: every saw at retriggerPhase, or (0xFFFFFFFF) each at its own random phase
	void start(uint32_t retriggerPhase);

	/// Render numSamples. With applyAmplitude, adds the saws at the stock SAW's level times the amplitude, which slides
	/// by amplitudeIncrement each sample. Without (ring mod), writes them at a fixed level: about 2^29 for a full saw.
	/// With outR (only with applyAmplitude), out gets the left and outR the right, spread by WIDTH
	void render(int32_t* out, int32_t* outR, int32_t numSamples, const Settings& settings, int32_t amplitude,
	            int32_t amplitudeIncrement, bool applyAmplitude);

	/// The outer pair's detune in semitones for a WAVE INDEX final value
	static float detuneSemitones(int32_t waveIndex);
	/// The slaves' pitch ratio to their masters for a FEEDBACK final value: 1 (off) to 8
	static float shiftRatio(int32_t shift);

	/// CPU test only (test5): which render to use, set from the companion (host 03 1F <variant>). 0 = test4's, 1 =
	/// per-note setup kept between renders, 2 = one saw a pass (test1's loop)
	static inline int32_t variant = 0;
	/// CPU test only: with a clock (the system ticks), render adds its setup's ticks to setupTicks
	static inline uint32_t (*clock)() = nullptr;
	static inline uint32_t setupTicks = 0;

private:
	uint32_t phase_[kMaxSaws];
	uint32_t subPhase_;

	// Variant 1: what the setup last worked out, kept while DETUNE, DENSITY and SHIFT stay the same
	int32_t cacheWaveIndex_ = 0;
	int32_t cacheSaws_ = 0; ///< 0 = nothing kept
	int32_t cacheShift_ = 0;
	float cacheRatio_ = 1.f;
	float pitch_[kMaxSaws];    ///< Each saw's increment over the centre's
	float scaleNum_[kMaxSaws]; ///< weight * 2 / (2^31 * pitch): a saw's DPW scale times the centre's increment
};

} // namespace deluge::dsp
