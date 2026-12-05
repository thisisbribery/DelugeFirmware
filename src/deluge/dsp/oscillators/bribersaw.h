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

// BRIBERSAW: one osc that plays a stack of up to 9 detuned saws, in the Virus Hypersaw / JP-8000 supersaw family.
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
// - DENSITY (1 to 9 saws) is a menu setting: the centre saw, then the sides from the inside out. The level is scaled
//   by 1 / sqrt(saws), so changing it keeps about the same loudness.

#pragma once

#include <cstdint>

namespace deluge::dsp {

class Bribersaw {
public:
	static constexpr int32_t kMaxSaws = 9;

	struct Settings {
		uint32_t phaseIncrement; ///< The centre saw's
		int32_t waveIndex;       ///< The osc's WAVE INDEX final value, -2^30 to 2^30: DETUNE
		uint32_t pulseWidth;     ///< As the stock oscs get it (the PULSE WIDTH final value << 1): SHAPE
		int32_t density;         ///< 1 to 9 saws
	};

	/// Start a note: every saw at retriggerPhase, or (0xFFFFFFFF) each at its own random phase
	void start(uint32_t retriggerPhase);

	/// Render numSamples. With applyAmplitude, adds the saws at the stock SAW's level times the amplitude, which slides
	/// by amplitudeIncrement each sample. Without (ring mod), writes them at a fixed level: about 2^29 for a full saw.
	void render(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
	            int32_t amplitudeIncrement, bool applyAmplitude);

	/// The outer pair's detune in semitones for a WAVE INDEX final value
	static float detuneSemitones(int32_t waveIndex);

private:
	uint32_t phase_[kMaxSaws];
};

} // namespace deluge::dsp
