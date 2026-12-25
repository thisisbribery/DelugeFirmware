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


// The stock 24 dB ladder and ladder high pass for a stereo voice, in one go (TEST: cpu_meter::kLightStereo).
//
// Both are chains of the same one pole step, so without saturation a sample is a sum of the states times numbers that
// stay the same all render. Worked out that way, in floats, the two channels sit side by side in the NEON unit and no
// step waits on the one before it. The states are the ladders' own, so the full loops can take over at any render.
//
// The cutoff's random wander is the same for both sides here and moves once a render.

#pragma once

#include "dsp/filter/hpladder.h"
#include "dsp/filter/lpladder.h"

namespace deluge::dsp::filter {

struct LightLadders {
	/// Whether they can play these settings: a 24 dB low pass, and a high pass (nullptr = off) short of the resonance
	/// where it saturates. Neither fading in
	static bool fits(const LpLadderFilter& low, const HpLadderFilter* high);
	/// The high pass if there is one, then the low pass, over interleaved stereo
	static void render(LpLadderFilter& low, HpLadderFilter* high, q31_t* sample, q31_t* end);

private:
	template <bool kHigh, bool kSaturate>
	static void play(LpLadderFilter& low, HpLadderFilter* high, q31_t* sample, q31_t* end);
};

/// Set round a stereo voice's filters by what may use this: BRIBERSAW
inline bool lightStereo = false;

} // namespace deluge::dsp::filter
