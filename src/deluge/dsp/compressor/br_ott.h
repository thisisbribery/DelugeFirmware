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

// BR-OTT: a three band upward + downward compressor that smashes on purpose, as a MODE of the stock compressor.
//
// The signal is split at 88 Hz and 2.5 kHz by Linkwitz-Riley crossovers, whose bands stay in phase with each other, so
// giving them different gains never makes them cancel, and with no compression they add back to the input's level
// (only its phase turns). Each band has a fast peak follower and its own gain: infinite ratio downward over one
// threshold, hard upward under a higher one (so between the two, louder in comes out quieter: the pump), a gate far
// down so true silence stays silent, and a big makeup. Gains are worked out every 16 samples and slid across them. The
// output volume goes on last, driven into a soft clip at full scale for grit. The output is one sample late (the two
// crossovers run side by side, see below).
//
// The compressor's own controls drive it: THRESHOLD is the amount (every band's gains and the drive scale with it, 0 is
// off), RATIO the upward lift (the middle of the knob is the tuning below, the top doubles it), ATTACK and RELEASE
// scale the tuning's times (as written at the knobs' defaults), BLEND the wet / dry mix (mixed into each band's gain,
// so a dry signal and a phase-turned wet one never comb against each other).

#pragma once

#include "dsp/stereo_sample.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <span>

namespace deluge::dsp {

/// What the compressor does. CLASSIC is the stock RMS feedback compressor
enum class CompMode : uint8_t { CLASSIC, BR_OTT, NUM_MODES };

inline const char* compModeToString(CompMode mode) {
	return mode == CompMode::BR_OTT ? "brott" : "classic";
}

inline CompMode stringToCompMode(const char* string) {
	return (string[0] == 'b') ? CompMode::BR_OTT : CompMode::CLASSIC;
}

/// The tuning, set by ear on hardware. Per band arrays are low, mid, high, and a copy of high (so all four NEON lanes
/// stay sane). Levels in dB relative to full scale (kUnit): sounds reach the compressor before their volume, often
/// 10 dB or more over it. Times in ms at the compressor's default ATTACK and RELEASE
struct BrOttTuning {
	float downThreshold[4] = {-16.f, -13.f, -18.f, -18.f};
	float upThreshold[4] = {-11.f, -12.f, -11.f, -11.f};
	float makeup[4] = {22.f, 18.f, 22.f, 22.f};
	float attackMs[4] = {3.f, 1.f, 0.5f, 0.5f};
	float releaseMs[4] = {25.f, 20.f, 15.f, 15.f};
	float downSlope = 1.f; ///< 1 = infinite ratio
	float upSlope = 0.85f; ///< about 1:6.7 upward
	float maxLift = 30.f;  ///< at upward 1
	float gate = -75.f;    ///< the lift fades out over the 10 dB under this
	float drive = 18.f;    ///< dB into the soft clip, after the volume, at full amount
};

class BrOtt {
public:
	struct Settings {
		float amount;    ///< 0 to 1: how far every band's gains go (THRESHOLD)
		float upward;    ///< 0 to 2: the upward lift, 1 = the tuning below (RATIO)
		float attackMs;  ///< the compressor's attack
		float releaseMs; ///< the compressor's release
		float blend;     ///< 0 to 1: wet
		/// The output volume (linear, per channel) at the start and end of the buffer: it slides between them
		float volumeStartL;
		float volumeStartR;
		float volumeEndL;
		float volumeEndR;
	};

	/// Full scale in the buffers the compressor runs on
	static constexpr float kUnit = 16777216.f;

	/// Gains are worked out once per this many samples and slid across them
	static constexpr int32_t kSubSamples = 16;

	void reset() { *this = BrOtt{}; }
	/// Its bands' levels, as it follows them
	[[nodiscard]] std::array<float, 3> getState() const { return {envelope_[0], envelope_[1], envelope_[2]}; }

	/// Carries on in the middle of a sound it hasn't heard the last of, as if that had been at its first sample all
	/// along
	void resume(StereoSample first) {
		const float in[2] = {static_cast<float>(first.l), static_cast<float>(first.r)};
		for (int32_t c = 0; c < 2; c++) {
			lpA_[c] = lpA_[c + 2] = lpB_[c + 2] = upperLast_[c] = 0.f;
			lpB_[c] = lowLast_[c] = inLast_[c] = in[c];
		}
	}

	/// Process the buffer in place, the volume included, soft clipped at full scale after it. Returns the deepest
	/// downward gain reduction in the block, in dB (0 or more)
	float process(std::span<StereoSample> buffer, const Settings& settings);

	using Tuning = BrOttTuning;
	static constexpr Tuning tuning{};

	/// The compressor's default ATTACK and RELEASE, where the tuning's times are as written
	static constexpr float kDefaultAttackMs = 1.3108f;
	static constexpr float kDefaultReleaseMs = 54.06f;

	/// The gain for a band at level levelDb, in dB. down gets the downward part (0 or less)
	static float bandGainDb(int32_t band, float levelDb, const Settings& settings, float& down) {
		const Tuning& t = tuning;
		down = std::min(0.f, (t.downThreshold[band] - levelDb) * t.downSlope) * settings.amount;
		float up = std::clamp((t.upThreshold[band] - levelDb) * t.upSlope, 0.f, t.maxLift);
		up *= std::clamp(1.f - (t.gate - levelDb) * 0.1f, 0.f, 1.f);
		return down + settings.amount * (settings.upward * up + t.makeup[band]);
	}

	// log2 and 2^x without a divide (cubic fits: log2 within 0.0014, 2^x within 0.02%, well under 0.01 dB)
	static float fastLog2(float x) {
		const uint32_t bits = std::bit_cast<uint32_t>(x);
		const float exponent = static_cast<float>(static_cast<int32_t>(bits >> 23) - 127);
		const float m = std::bit_cast<float>((bits & 0x007FFFFFu) | 0x3F800000u); // 1 to 2
		return exponent + (((0.153924649f * m - 1.029558393f) * m + 3.010850996f) * m - 2.133886631f);
	}
	static float fastPow2(float p) {
		p = std::max(p, -126.f);
		int32_t whole = static_cast<int32_t>(p);
		whole -= (p < static_cast<float>(whole)) ? 1 : 0; // floor
		const float f = p - static_cast<float>(whole);    // 0 to 1
		const float scale = std::bit_cast<float>(static_cast<uint32_t>(whole + 127) << 23);
		return scale * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + 0.9998124567f);
	}

private:
	static constexpr int32_t kSub = kSubSamples;

	// Both crossovers' state variable filters run as one 4 lane NEON filter: lanes 0 and 1 are the 88 Hz split of
	// this sample (left, right), lanes 2 and 3 the 2.5 kHz split of the last sample's upper band. So they don't wait on
	// each other, and the output is one sample late. The filters run in the buffer's own units (full scale = kUnit)
	float lpA_[4] = {0.f, 0.f, 0.f, 0.f};
	float lpB_[4] = {0.f, 0.f, 0.f, 0.f};
	float upperLast_[2] = {0.f, 0.f}; ///< the last sample's upper band, into the 2.5 kHz split
	float lowLast_[2] = {0.f, 0.f};   ///< the last sample's low band, to line up with its mid and high
	float inLast_[2] = {0.f, 0.f};    ///< the last sample's input, for the fade in
	// Per band (low, mid, high, and lane 3 a copy of high so all four lanes stay sane)
	float envelope_[4] = {0.f, 0.f, 0.f, 0.f}; ///< linear, in units of full scale
	float gain_[4] = {1.f, 1.f, 1.f, 1.f};     ///< linear, where the last block left it
	// The followers' coefficients, worked out again only when ATTACK or RELEASE move
	float coefAttackMs_ = -1.f;
	float coefReleaseMs_ = -1.f;
	float attack_[4] = {0.f, 0.f, 0.f, 0.f};
	float release_[4] = {0.f, 0.f, 0.f, 0.f};
	bool running_ = false; ///< false until the first block after a reset: that one fades in
};

} // namespace deluge::dsp
