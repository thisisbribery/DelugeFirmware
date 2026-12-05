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

#include "dsp/oscillators/bribersaw.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>

namespace deluge::dsp {

namespace {

/// The saws in the order DENSITY brings them in: the centre one, then the sides from the inside out. Each is its
/// detune relative to the outer pair's, asymmetric so the beating never lines up into one obvious period
constexpr float kOffsets[Bribersaw::kMaxSaws] = {0.f, -0.236f, 0.214f, -0.471f, 0.441f, -0.741f, 0.709f, -1.f, 0.966f};

/// Samples per pass over the saws (the scratch sum lives on the stack)
constexpr int32_t kChunk = 64;

constexpr float kTwoTo31 = 2147483648.f;

uint32_t randomState = 0x9E3779B9u;

uint32_t nextRandom() {
	uint32_t x = randomState;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	randomState = x;
	return x;
}

/// 2^p (cubic fit, within 0.02%: far under a cent)
float pow2(float p) {
	p = std::clamp(p, -126.f, 126.f);
	int32_t whole = static_cast<int32_t>(p);
	whole -= (p < static_cast<float>(whole)) ? 1 : 0; // floor
	const float f = p - static_cast<float>(whole);    // 0 to 1
	const float scale = std::bit_cast<float>(static_cast<uint32_t>(whole + 127) << 23);
	return scale * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + 0.9998124567f);
}

/// The DPW saw at 4 samples, unscaled: (x^2 - x'^2) / 4, from the phase x (as a signed ramp) and the last sample's x'.
/// The halving add and subtract work at full width, so the jump where x wraps comes out exact
inline float32x4_t parabolaStep(int32x4_t x, int32x4_t increment) {
	const int32x4_t last = vsubq_s32(x, increment);
	const int32x4_t halfDifference = vhsubq_s32(x, last);
	const int32x4_t halfSum = vhaddq_s32(x, last);
	return vmulq_f32(vcvtq_f32_s32(halfDifference), vcvtq_f32_s32(halfSum));
}

} // namespace

float Bribersaw::detuneSemitones(int32_t waveIndex) {
	const float x = std::clamp((static_cast<float>(waveIndex) + 1073741824.f) * (1.f / kTwoTo31), 0.f, 1.f);
	const float x2 = x * x;
	const float x8 = (x2 * x2) * (x2 * x2);
	// A gentle chorus through most of the knob (about +-0.5 semitones at the middle, +-2 near the top), then a fast
	// climb to a wall of an octave at the very top
	return 2.f * x * (0.3f + 0.7f * x2) + 10.f * x8;
}

void Bribersaw::start(uint32_t retriggerPhase) {
	for (uint32_t& phase : phase_) {
		phase = (retriggerPhase == 0xFFFFFFFF) ? nextRandom() : retriggerPhase;
	}
}

void Bribersaw::render(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                       int32_t amplitudeIncrement, bool applyAmplitude) {
	const int32_t numSaws = std::clamp<int32_t>(settings.density, 1, kMaxSaws);
	const float semitones = detuneSemitones(settings.waveIndex);
	const float weight = 1.f / std::sqrt(static_cast<float>(numSaws));
	const float shape =
	    std::min(std::abs(static_cast<float>(static_cast<int32_t>(settings.pulseWidth))), kTwoTo31) * (1.f / kTwoTo31);
	const bool shaping = shape > (1.f / 1024.f);

	// Each saw's increment, and what turns its parabola step into a saw of the right level: out = 2 hs ha / inc,
	// in units of 2^31
	uint32_t increments[kMaxSaws];
	float scales[kMaxSaws];
	for (int32_t k = 0; k < numSaws; k++) {
		const float increment =
		    static_cast<float>(settings.phaseIncrement) * pow2(kOffsets[k] * semitones * (1.f / 12.f));
		if (increment < 1.f || increment >= kTwoTo31) { // No pitch, or past Nyquist: left out
			increments[k] = 0;
			continue;
		}
		increments[k] = static_cast<uint32_t>(increment);
		scales[k] = weight * 2.f / (kTwoTo31 * increment);
	}

	const int32x4_t half = vdupq_n_s32(static_cast<int32_t>(0x80000000u));
	const float32x4_t ramp = {1.f, 2.f, 3.f, 4.f};
	float amp = static_cast<float>(amplitude);
	const float ampStep = static_cast<float>(amplitudeIncrement);

	for (int32_t done = 0; done < numSamples; done += kChunk) {
		const int32_t n = std::min(kChunk, numSamples - done);
		const int32_t blocks = (n + 3) >> 2;
		alignas(16) float sum[kChunk];
		for (int32_t b = 0; b < blocks; b++) {
			vst1q_f32(sum + 4 * b, vdupq_n_f32(0.f));
		}

		for (int32_t k = 0; k < numSaws; k++) {
			const uint32_t increment = increments[k];
			if (increment == 0) {
				continue;
			}
			const uint32_t start = phase_[k];
			phase_[k] = start + increment * static_cast<uint32_t>(n);

			const int32x4_t incrementVector = vdupq_n_s32(static_cast<int32_t>(increment));
			const int32x4_t step = vdupq_n_s32(static_cast<int32_t>(increment * 4));
			const float scale = scales[k];
			const float shapeScale = -shape * scale;
			int32x4_t x = {static_cast<int32_t>(start + increment), static_cast<int32_t>(start + 2 * increment),
			               static_cast<int32_t>(start + 3 * increment), static_cast<int32_t>(start + 4 * increment)};

			if (shaping) {
				// Minus itself half a cycle on: saw to square
				for (int32_t b = 0; b < blocks; b++) {
					float32x4_t acc = vld1q_f32(sum + 4 * b);
					acc = vmlaq_n_f32(acc, parabolaStep(x, incrementVector), scale);
					acc = vmlaq_n_f32(acc, parabolaStep(vaddq_s32(x, half), incrementVector), shapeScale);
					vst1q_f32(sum + 4 * b, acc);
					x = vaddq_s32(x, step);
				}
			}
			else {
				for (int32_t b = 0; b < blocks; b++) {
					const float32x4_t acc = vld1q_f32(sum + 4 * b);
					vst1q_f32(sum + 4 * b, vmlaq_n_f32(acc, parabolaStep(x, incrementVector), scale));
					x = vaddq_s32(x, step);
				}
			}
		}

		// Out: the stock SAW comes out at (saw * amplitude) / 2, so this matches it
		int32_t* o = out + done;
		const int32_t full = n >> 2;
		if (applyAmplitude) {
			for (int32_t b = 0; b < full; b++) {
				const float32x4_t amps = vmlaq_n_f32(vdupq_n_f32(amp), ramp, ampStep);
				amp += 4.f * ampStep;
				const float32x4_t y = vmulq_f32(vld1q_f32(sum + 4 * b), vmulq_n_f32(amps, 0.5f));
				vst1q_s32(o + 4 * b, vqaddq_s32(vld1q_s32(o + 4 * b), vcvtq_s32_f32(y)));
			}
			for (int32_t i = full * 4; i < n; i++) {
				amp += ampStep;
				const float y = std::clamp(sum[i] * amp * 0.5f, -kTwoTo31, 2147483520.f);
				const int64_t added = static_cast<int64_t>(o[i]) + static_cast<int32_t>(y);
				o[i] = static_cast<int32_t>(std::clamp<int64_t>(added, INT32_MIN, INT32_MAX));
			}
		}
		else {
			for (int32_t b = 0; b < full; b++) {
				vst1q_s32(o + 4 * b, vcvtq_s32_f32(vmulq_n_f32(vld1q_f32(sum + 4 * b), 536870912.f)));
			}
			for (int32_t i = full * 4; i < n; i++) {
				o[i] = static_cast<int32_t>(std::clamp(sum[i] * 536870912.f, -kTwoTo31, 2147483520.f));
			}
		}
	}
}

} // namespace deluge::dsp
