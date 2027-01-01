/*
 * Copyright © 2026 thisisbribery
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

#pragma once

#include <algorithm>
#include <bit>
#include <cstdint>

namespace deluge::dsp {

/// 2^p (cubic fit, within 0.02%)
[[gnu::noinline]] inline float palmPow2(float p) {
	p = std::clamp(p, -126.f, 126.f);
	int32_t whole = static_cast<int32_t>(p);
	whole -= (p < static_cast<float>(whole)) ? 1 : 0; // floor
	const float f = p - static_cast<float>(whole);
	const float scale = std::bit_cast<float>(static_cast<uint32_t>(whole + 127) << 23);
	return scale * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + 0.9998124567f);
}

/// How a palm of this weight feels, the same for every synth that has PALM: see PalmDamper. What each one does with it
/// is its own
struct PalmFeel {
	float weight{0.f}; ///< How heavy the palm is: 0 at the param's top, 1 at the bottom
	float rate{0.f};   ///< Octaves (6 dB) of level a sample
	float pluck{0.f};  ///< How much of the pull toward dull waits for the pick to pass

	// How long a note takes to die (60 dB): 6 s with PALM a hair under the top, in even steps down to the closed part
	// of the knob, where it quickens: 0.31 s at PALM 6, 0.14 s at the bottom, for ratchets
	static constexpr float kSlowestRate = 9.966f / (6.f * 44100.f); // octaves (6 dB) a sample
	static constexpr float kRateRange = 4.1f;
	static constexpr float kClosedRateRange = 1.32f;
	static constexpr float kClosedFrom = 0.6f; // the closed part: PALM 20 (weight 0.6) down

	// The pick is bright and then the palm has it: how much of the pull toward dull the closed part holds back at the
	// pick
	static constexpr float kPluckDepth = 0.75f;
	static constexpr float kPluckFade = 1.f / 300.f; // per sample: 63% gone in 7 ms
	static constexpr float kSmoothing = 1.f / 200.f; // per sample: about 5 ms
	/// The cutoff goes further down as the note dies: octaves of cutoff for each 6 dB, at the bottom
	static constexpr float kDarkening = 0.3f;

	/// From PALM's param, below its top
	static float weightOf(int32_t param) { return (2147483647.f - static_cast<float>(param)) * (1.f / 4294967296.f); }
	/// weight: above 0
	static PalmFeel of(float weight) {
		const float closed = std::max(weight - kClosedFrom, 0.f) * (1.f / (1.f - kClosedFrom));
		return {weight, kSlowestRate * palmPow2(kRateRange * weight + kClosedRateRange * closed * closed),
		        kPluckDepth * closed};
	}
};

} // namespace deluge::dsp
