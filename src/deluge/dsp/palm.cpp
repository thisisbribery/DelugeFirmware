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

#include "dsp/palm.h"
#include "dsp/palm_feel.h"
#include <algorithm>
#include <bit>

namespace deluge::dsp {
namespace {

// The cutoff at the pick: pulled toward this, all the way at the bottom. In log2 of the LPF param's final value, where
// 2,000,000 (the knob's centre) is 603 Hz
constexpr float kDullCutoff = 21.92f;    // 1200 Hz
constexpr float kDullOverNote = 17.313f; // plus note / 12: six times the note, for notes over 200 Hz
constexpr float kOpenCutoff = 25.98f;    // 20 kHz: a knob further up than this is no brighter
constexpr float kLowestCutoff = 18.f;    // 80 Hz

constexpr int32_t kOpenFrequency = 66184956; // the same as a param's final value
/// How often a voice's cutoff moves: every render can be as little as 16 samples, and each move sets its filter up
/// again
constexpr int32_t kCutoffEvery = 32;

constexpr float kSmoothing = PalmFeel::kSmoothing;

float pow2(float p) {
	return palmPow2(p);
}

/// log2(x), x above 0 (quadratic fit, within 0.01 octave)
float log2Of(float x) {
	const uint32_t bits = std::bit_cast<uint32_t>(x);
	const auto exponent = static_cast<float>(static_cast<int32_t>(bits >> 23) - 127);
	const float m = std::bit_cast<float>((bits & 0x007FFFFFu) | 0x3F800000u); // 1 to 2
	return exponent + (-0.33582878f * m + 2.f) * m - 1.65871022f;
}

/// What a PALM setting comes to, worked out when it moves (voices share it: a sound's voices all have the same one)
struct Setting {
	int32_t param{INT32_MAX};
	float weight{0.f}; ///< How heavy the palm is: 0 at the param's top, 1 at the bottom
	float rate{0.f};   ///< Octaves (6 dB) of level a sample
	float pluck{0.f};  ///< How much of the pull toward dull waits for the pick to pass
	uint32_t envelopeRate{0};
	// And what a render of this many samples comes to
	int32_t numSamples{0};
	float fall{0.f};             ///< How far the level goes down, in octaves
	int32_t fallGain{INT32_MAX}; ///< The same, to multiply by
	float pluckFade{0.f};
};

/// (numSamples 0: what depends on that doesn't matter)
const Setting& settingOf(int32_t param, int32_t numSamples = 0) {
	static Setting setting;
	const bool moved = param != setting.param;
	if (moved) {
		setting.param = param;
		if (PalmDamper::isOpen(param)) {
			setting.weight = setting.rate = setting.pluck = 0.f;
			setting.envelopeRate = 0;
		}
		else {
			const PalmFeel feel = PalmFeel::of(PalmFeel::weightOf(param));
			setting.weight = feel.weight;
			setting.rate = feel.rate;
			setting.pluck = feel.pluck;
			// An envelope's decay runs over 2^23 and falls about 11.5 octaves (69 dB) on the way
			setting.envelopeRate = static_cast<uint32_t>(setting.rate * (8388608.f / 11.5f));
		}
	}
	if (numSamples != 0 && (moved || numSamples != setting.numSamples)) {
		setting.numSamples = numSamples;
		const auto samples = static_cast<float>(numSamples);
		setting.fall = samples * setting.rate;
		// 1 - 2^-fall, as a series: pow2() isn't close enough for steps this small, one on top of the other
		const float x = setting.fall * 0.69314718f;
		setting.fallGain = INT32_MAX - static_cast<int32_t>(x * (1.f - x * (0.5f - x * (1.f / 6.f))) * 2147483648.f);
		setting.pluckFade = std::min(samples * PalmFeel::kPluckFade, 1.f);
	}
	else if (moved) {
		setting.numSamples = 0;
	}
	return setting;
}

/// How far the palm pulls a cutoff (log2) down, in octaves (0 or less)
float darkness(const Setting& setting, float patch, float octaves, float pluck, int32_t noteCode) {
	const float dull = std::max(kDullCutoff, static_cast<float>(noteCode) * (1.f / 12.f) + kDullOverNote);
	const float pull = setting.weight * (1.f - setting.pluck * pluck);
	const float cutoff = patch - pull * std::max(patch - dull, 0.f) + PalmFeel::kDarkening * setting.weight * octaves;
	return std::max(cutoff, std::min(patch, kLowestCutoff)) - patch;
}

} // namespace

void PalmDamper::step(int32_t param, int32_t numSamples, bool attackOver) {
	const Setting& setting = settingOf(param, numSamples);
	if (setting.weight > 0.f && attackOver) {
		octaves_ -= setting.fall;
		gain_ = static_cast<int32_t>((static_cast<int64_t>(gain_) * setting.fallGain) >> 31);
	}
	pluck_ -= pluck_ * setting.pluckFade;
}

int32_t PalmDamper::cutoff(int32_t param, int32_t numSamples, int32_t noteCode, int32_t lpfFrequency) {
	sinceCutoff_ += numSamples;
	if (!started_ || sinceCutoff_ >= kCutoffEvery) {
		const Setting& setting = settingOf(param, numSamples);
		const float patch = std::min(log2Of(static_cast<float>(std::max<int32_t>(lpfFrequency, 1))), kOpenCutoff);
		const float target = darkness(setting, patch, octaves_, pluck_, noteCode);
		if (started_) {
			dark_ += (target - dark_) * std::min(static_cast<float>(sinceCutoff_) * kSmoothing, 1.f);
			if (setting.weight == 0.f && dark_ > -0.01f) {
				dark_ = 0.f; // Off the string: hand the cutoff back
			}
		}
		else {
			started_ = true;
			dark_ = target;
		}
		ratio_ = (dark_ < 0.f) ? static_cast<int32_t>(std::min(pow2(dark_) * 2147483648.f, 2147483520.f)) : INT32_MAX;
		sinceCutoff_ = 0;
	}
	if (ratio_ == INT32_MAX) {
		return lpfFrequency;
	}
	return static_cast<int32_t>((static_cast<int64_t>(std::min(lpfFrequency, kOpenFrequency)) * ratio_) >> 31);
}

uint32_t PalmDamper::envelopeRate(int32_t param) {
	return settingOf(param).envelopeRate;
}

void PalmTone::start(bool midNote) {
	filter_.reset(midNote);
	filter_.dryFade = midNote ? 1.f : 0.f;
	filter_.wetLevel = midNote ? 0 : INT32_MAX;
	filter_.dryGain = filter::LpLadderFilter::kDryGainUnity * 2; // It gets half (below), and gives twice that
	dark_ = 0.f;
	started_ = midNote; // (then the cutoff comes down smoothly too)
}

void PalmTone::configure(int32_t param, int32_t numSamples, float octaves, float pluck, int32_t noteCode) {
	const float target = darkness(settingOf(param, numSamples), kOpenCutoff, octaves, pluck, noteCode);
	if (!started_ || target > dark_) {
		started_ = true;
		dark_ = target; // A pick: bright at once, over what's left of the notes before
	}
	else {
		dark_ += (target - dark_) * std::min(static_cast<float>(numSamples) * kSmoothing, 1.f);
	}
	(void)filter_.configure(static_cast<int32_t>(pow2(kOpenCutoff + dark_)), 0, FilterMode::TRANSISTOR_24DB, 0,
	                        1 << 28);
}

namespace {
/// The ladder comes out twice as loud as what goes in
void halve(int32_t* samples, int32_t count) {
	for (int32_t i = 0; i < count; i++) {
		samples[i] >>= 1;
	}
}
} // namespace

void PalmTone::process(std::span<int32_t> mono, int32_t param, float octaves, float pluck, int32_t noteCode) {
	const auto count = static_cast<int32_t>(mono.size());
	configure(param, count, octaves, pluck, noteCode);
	halve(mono.data(), count);
	filter_.filterMono(mono.data(), mono.data() + count);
}

void PalmTone::process(std::span<StereoSample> stereo, int32_t param, float octaves, float pluck, int32_t noteCode) {
	const auto count = static_cast<int32_t>(stereo.size());
	configure(param, count, octaves, pluck, noteCode);
	auto* samples = reinterpret_cast<int32_t*>(stereo.data());
	halve(samples, count * 2);
	filter_.filterStereo(samples, samples + count * 2);
}

} // namespace deluge::dsp
