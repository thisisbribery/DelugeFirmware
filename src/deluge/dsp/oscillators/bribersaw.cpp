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

/// Where each saw goes for WIDTH: 0 the centre, 1 and 2 the groups that pan apart. Each group gets one saw of each
/// pair, alternating sides, so both have inner and outer saws from both sides of the pitch
constexpr uint8_t kGroup[Bribersaw::kMaxSaws] = {0, 1, 2, 2, 1, 1, 2, 2, 1};

/// Samples per pass over the saws (the scratch sums live on the stack)
constexpr int32_t kChunk = 64;

constexpr float kTwoTo31 = 2147483648.f;

/// SHIFT's FEEDBACK final value at the top of the knob: twice the param's neutral value
constexpr float kShiftFull = 2.f * 5931642.f;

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

/// Add a free running saw, with SHAPE (shape = 0 for none, 1 for a square). scale = weight * 2 / (2^31 * increment)
void addSaw(float* sum, int32_t blocks, uint32_t start, uint32_t increment, float scale, float shape) {
	const int32x4_t kHalf = vdupq_n_s32(static_cast<int32_t>(0x80000000u));
	const int32x4_t incrementVector = vdupq_n_s32(static_cast<int32_t>(increment));
	const int32x4_t step = vdupq_n_s32(static_cast<int32_t>(increment * 4));
	int32x4_t x = {static_cast<int32_t>(start + increment), static_cast<int32_t>(start + 2 * increment),
	               static_cast<int32_t>(start + 3 * increment), static_cast<int32_t>(start + 4 * increment)};
	if (shape > 0.f) {
		// Minus itself half a cycle on: saw to square
		const float shapeScale = -shape * scale;
		for (int32_t b = 0; b < blocks; b++) {
			float32x4_t acc = vld1q_f32(sum + 4 * b);
			acc = vmlaq_n_f32(acc, parabolaStep(x, incrementVector), scale);
			acc = vmlaq_n_f32(acc, parabolaStep(vaddq_s32(x, kHalf), incrementVector), shapeScale);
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

/// Add N free running saws to a sum (or, with overwrite, write it). Their phases stay in registers through the chunk
/// and each saw gets its own multiply, so the saws' work overlaps instead of each one waiting to load the sum the last
/// one stored. scale as addSaw's
template <int32_t N, bool kShape>
void addSaws(float* sum, int32_t blocks, const uint32_t* start, const uint32_t* increment, const float* scale,
             float shape, bool overwrite) {
	const int32x4_t kHalf = vdupq_n_s32(static_cast<int32_t>(0x80000000u));
	int32x4_t x[N];
	int32x4_t incrementVector[N];
	int32x4_t step[N];
	float shapeScale[N];
#pragma GCC unroll 3
	for (int32_t j = 0; j < N; j++) {
		const uint32_t i = increment[j];
		const uint32_t p = start[j];
		incrementVector[j] = vdupq_n_s32(static_cast<int32_t>(i));
		step[j] = vdupq_n_s32(static_cast<int32_t>(i * 4));
		x[j] = int32x4_t{static_cast<int32_t>(p + i), static_cast<int32_t>(p + 2 * i), static_cast<int32_t>(p + 3 * i),
		                 static_cast<int32_t>(p + 4 * i)};
		shapeScale[j] = -shape * scale[j];
	}
	for (int32_t b = 0; b < blocks; b++) {
		float32x4_t terms[N];
#pragma GCC unroll 3
		for (int32_t j = 0; j < N; j++) {
			float32x4_t v = vmulq_n_f32(parabolaStep(x[j], incrementVector[j]), scale[j]);
			if constexpr (kShape) {
				// Minus itself half a cycle on: saw to square
				v = vmlaq_n_f32(v, parabolaStep(vaddq_s32(x[j], kHalf), incrementVector[j]), shapeScale[j]);
			}
			terms[j] = v;
			x[j] = vaddq_s32(x[j], step[j]);
		}
		float32x4_t total = terms[0];
#pragma GCC unroll 3
		for (int32_t j = 1; j < N; j++) {
			total = vaddq_f32(total, terms[j]);
		}
		if (!overwrite) {
			total = vaddq_f32(total, vld1q_f32(sum + 4 * b));
		}
		vst1q_f32(sum + 4 * b, total);
	}
}

/// count free running saws into a sum, written over it, three at a time, or two with SHAPE (the most whose state
/// fits in the NEON registers: three shaped saws spill to the stack)
void addSawList(float* sum, int32_t blocks, const uint32_t* start, const uint32_t* increment, const float* scale,
                int32_t count, float shape) {
	if (Bribersaw::variant == 2) {
		// One saw a pass over the sum, as test1
		for (int32_t b = 0; b < blocks; b++) {
			vst1q_f32(sum + 4 * b, vdupq_n_f32(0.f));
		}
		for (int32_t j = 0; j < count; j++) {
			addSaw(sum, blocks, start[j], increment[j], scale[j], shape);
		}
		return;
	}
	bool overwrite = true;
	const bool shaped = shape > 0.f;
	for (int32_t j = 0; j < count;) {
		const int32_t take = std::min<int32_t>(shaped ? 2 : 3, count - j);
		switch (take * 2 + (shaped ? 1 : 0)) {
		case 2:
			addSaws<1, false>(sum, blocks, start + j, increment + j, scale + j, shape, overwrite);
			break;
		case 3:
			addSaws<1, true>(sum, blocks, start + j, increment + j, scale + j, shape, overwrite);
			break;
		case 4:
			addSaws<2, false>(sum, blocks, start + j, increment + j, scale + j, shape, overwrite);
			break;
		case 5:
			addSaws<2, true>(sum, blocks, start + j, increment + j, scale + j, shape, overwrite);
			break;
		case 6:
			addSaws<3, false>(sum, blocks, start + j, increment + j, scale + j, shape, overwrite);
			break;
		default:
			addSaws<3, true>(sum, blocks, start + j, increment + j, scale + j, shape, overwrite);
			break;
		}
		overwrite = false;
		j += take;
	}
	if (count == 0) {
		for (int32_t b = 0; b < blocks; b++) {
			vst1q_f32(sum + 4 * b, vdupq_n_f32(0.f));
		}
	}
}

/// Add a saw hard synced to a master at start / increment, running ratio (16.16) times as fast. Between restarts
/// it's a DPW saw; on the sample where the master restarts it, the slave's plain value, so the restart is a step
void addSyncedSaw(float* sum, int32_t blocks, uint32_t start, uint32_t increment, uint32_t ratio, float weight,
                  float shape) {
	const int32x4_t kHalf = vdupq_n_s32(static_cast<int32_t>(0x80000000u));
	// The master's phase, from where its own saw (start) restarts
	const uint32_t master = start + 0x80000000u;
	const uint32_t slaveIncrement =
	    static_cast<uint32_t>((static_cast<uint64_t>(increment) * static_cast<uint64_t>(ratio)) >> 16);
	const float dpwScale = weight * 2.f / (kTwoTo31 * static_cast<float>(slaveIncrement));
	const float plainScale = weight / kTwoTo31;

	const uint32x4_t masterIncrement = vdupq_n_u32(increment);
	const int32x4_t slaveIncrementVector = vdupq_n_s32(static_cast<int32_t>(slaveIncrement));
	const uint32x4_t step = vdupq_n_u32(increment * 4);
	const uint32x2_t ratioVector = vdup_n_u32(ratio);
	uint32x4_t m = {master + increment, master + 2 * increment, master + 3 * increment, master + 4 * increment};

	for (int32_t b = 0; b < blocks; b++) {
		// The slave's phase, restarting with the master's, starting from the bottom of its ramp
		const uint64x2_t low = vmull_u32(vget_low_u32(m), ratioVector);
		const uint64x2_t high = vmull_u32(vget_high_u32(m), ratioVector);
		const int32x4_t y =
		    vaddq_s32(vreinterpretq_s32_u32(vcombine_u32(vshrn_n_u64(low, 16), vshrn_n_u64(high, 16))), kHalf);
		const uint32x4_t restarted = vcltq_u32(m, masterIncrement);

		float32x4_t v = vbslq_f32(restarted, vmulq_n_f32(vcvtq_f32_s32(y), plainScale),
		                          vmulq_n_f32(parabolaStep(y, slaveIncrementVector), dpwScale));
		if (shape > 0.f) {
			const int32x4_t y2 = vaddq_s32(y, kHalf);
			const float32x4_t v2 = vbslq_f32(restarted, vmulq_n_f32(vcvtq_f32_s32(y2), plainScale),
			                                 vmulq_n_f32(parabolaStep(y2, slaveIncrementVector), dpwScale));
			v = vmlsq_n_f32(v, v2, shape);
		}
		vst1q_f32(sum + 4 * b, vaddq_f32(vld1q_f32(sum + 4 * b), v));
		m = vaddq_u32(m, step);
	}
}

/// int32 out, saturating, from a float already in output units
inline int32_t toInt(float y) {
	return static_cast<int32_t>(std::clamp(y, -kTwoTo31, 2147483520.f));
}
inline int32_t addSaturating(int32_t a, int32_t b) {
	return static_cast<int32_t>(
	    std::clamp<int64_t>(static_cast<int64_t>(a) + static_cast<int64_t>(b), INT32_MIN, INT32_MAX));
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

float Bribersaw::shiftRatio(int32_t shift) {
	const float s = std::clamp(static_cast<float>(shift) * (1.f / kShiftFull), 0.f, 1.f);
	return pow2(3.f * s); // Three octaves, even in pitch across the knob
}

void Bribersaw::start(uint32_t retriggerPhase) {
	const bool random = (retriggerPhase == 0xFFFFFFFF);
	for (uint32_t& phase : phase_) {
		phase = random ? nextRandom() : retriggerPhase;
	}
	subPhase_ = random ? nextRandom() : retriggerPhase;
}

void Bribersaw::render(int32_t* out, int32_t* outR, int32_t numSamples, const Settings& settings, int32_t amplitude,
                       int32_t amplitudeIncrement, bool applyAmplitude) {
	const uint32_t setupStart = (clock != nullptr) ? clock() : 0;
	const int32_t numSaws = std::clamp<int32_t>(settings.density, 1, settings.cheap ? 3 : kMaxSaws);
	const bool cached = (variant == 1);
	if (cached && (cacheSaws_ != numSaws || cacheWaveIndex_ != settings.waveIndex)) {
		const float semis = detuneSemitones(settings.waveIndex);
		const float wgt = 1.f / std::sqrt(static_cast<float>(numSaws));
		for (int32_t k = 0; k < numSaws; k++) {
			pitch_[k] = pow2(kOffsets[k] * semis * (1.f / 12.f));
			scaleNum_[k] = wgt * 2.f / (kTwoTo31 * pitch_[k]);
		}
		cacheSaws_ = numSaws;
		cacheWaveIndex_ = settings.waveIndex;
	}
	if (cached && cacheShift_ != settings.shift) {
		cacheRatio_ = shiftRatio(settings.shift);
		cacheShift_ = settings.shift;
	}
	const float semitones = cached ? 0.f : detuneSemitones(settings.waveIndex);
	const float weight = cached ? 0.f : 1.f / std::sqrt(static_cast<float>(numSaws));
	const float inverseIncrement = cached ? 1.f / static_cast<float>(settings.phaseIncrement | 1u) : 0.f;
	float shape =
	    std::min(std::abs(static_cast<float>(static_cast<int32_t>(settings.pulseWidth))), kTwoTo31) * (1.f / kTwoTo31);
	if (shape < (1.f / 1024.f)) {
		shape = 0.f;
	}
	const float ratio = settings.cheap ? 1.f : (cached ? cacheRatio_ : shiftRatio(settings.shift));
	const bool shifting = ratio > 1.002f;
	const bool stereo = (outR != nullptr) && applyAmplitude && settings.width > 0;

	// Each saw's increment, 0 to leave it out (no pitch, or past Nyquist), and the slaves' ratio (16.16), held under
	// Nyquist
	uint32_t increments[kMaxSaws];
	uint32_t ratios[kMaxSaws];
	float scales[kMaxSaws];
	for (int32_t k = 0; k < numSaws; k++) {
		const float increment = static_cast<float>(settings.phaseIncrement)
		                        * (cached ? pitch_[k] : pow2(kOffsets[k] * semitones * (1.f / 12.f)));
		if (increment < 1.f || increment >= kTwoTo31) {
			increments[k] = 0;
			continue;
		}
		increments[k] = static_cast<uint32_t>(increment);
		scales[k] =
		    cached ? scaleNum_[k] * inverseIncrement : weight * 2.f / (kTwoTo31 * static_cast<float>(increments[k]));
		if (shifting) {
			const float r = std::min(ratio, 0.999f * kTwoTo31 / increment);
			ratios[k] = static_cast<uint32_t>(r * 65536.f);
		}
	}
	const uint32_t subIncrement = settings.phaseIncrement >> 1;
	const float subGain = static_cast<float>(std::clamp<int32_t>(settings.subLevel, 0, kMaxSub)) / kMaxSub;
	const bool sub = subGain > 0.f && subIncrement != 0 && subIncrement < 0x80000000u;
	const float subScale = !sub     ? 0.f
	                       : cached ? subGain * 4.f / kTwoTo31 * inverseIncrement
	                                : subGain * 2.f / (kTwoTo31 * static_cast<float>(subIncrement));

	// WIDTH: each side gets the centre, one group louder and the other quieter, keeping the same power
	const float w = static_cast<float>(std::clamp<int32_t>(settings.width, 0, kMaxWidth)) / kMaxWidth;
	const float gainNear = std::sqrt(1.f + w);
	const float gainFar = std::sqrt(1.f - w);

	// Free running, each sum's saws in a list (the stereo groups their own), with their scales
	uint32_t listIncrement[3][kMaxSaws];
	float listScale[3][kMaxSaws];
	uint8_t listSaw[3][kMaxSaws];
	int32_t listCount[3] = {0, 0, 0};
	if (!shifting) {
		for (int32_t k = 0; k < numSaws; k++) {
			if (increments[k] == 0) {
				continue;
			}
			const int32_t g = stereo ? kGroup[k] : 0;
			const int32_t c = listCount[g]++;
			listIncrement[g][c] = increments[k];
			listScale[g][c] = scales[k];
			listSaw[g][c] = k;
		}
	}

	if (clock != nullptr) {
		setupTicks += clock() - setupStart;
	}

	const float32x4_t ramp = {1.f, 2.f, 3.f, 4.f};
	float amp = static_cast<float>(amplitude);
	const float ampStep = static_cast<float>(amplitudeIncrement);

	for (int32_t done = 0; done < numSamples; done += kChunk) {
		const int32_t n = std::min(kChunk, numSamples - done);
		const int32_t blocks = (n + 3) >> 2;
		alignas(16) float sums[3][kChunk];
		const int32_t numSums = stereo ? 3 : 1;

		if (shifting) {
			for (int32_t g = 0; g < numSums; g++) {
				for (int32_t b = 0; b < blocks; b++) {
					vst1q_f32(sums[g] + 4 * b, vdupq_n_f32(0.f));
				}
			}
			for (int32_t k = 0; k < numSaws; k++) {
				const uint32_t increment = increments[k];
				if (increment == 0) {
					continue;
				}
				const uint32_t start = phase_[k];
				phase_[k] = start + increment * static_cast<uint32_t>(n);
				addSyncedSaw(sums[stereo ? kGroup[k] : 0], blocks, start, increment, ratios[k], weight, shape);
			}
		}
		else {
			for (int32_t g = 0; g < numSums; g++) {
				uint32_t starts[kMaxSaws];
				for (int32_t c = 0; c < listCount[g]; c++) {
					const int32_t k = listSaw[g][c];
					starts[c] = phase_[k];
					phase_[k] = starts[c] + increments[k] * static_cast<uint32_t>(n);
				}
				addSawList(sums[g], blocks, starts, listIncrement[g], listScale[g], listCount[g], shape);
			}
		}

		if (sub) {
			const uint32_t start = subPhase_;
			subPhase_ = start + subIncrement * static_cast<uint32_t>(n);
			addSaw(sums[0], blocks, start, subIncrement, subScale, settings.subSquare ? 1.f : 0.f);
		}

		// Out: the stock SAW comes out at (saw * amplitude) / 2, so this matches it
		const int32_t full = n >> 2;
		int32_t* o = out + done;
		if (stereo) {
			int32_t* oR = outR + done;
			for (int32_t b = 0; b < full; b++) {
				const float32x4_t amps = vmulq_n_f32(vmlaq_n_f32(vdupq_n_f32(amp), ramp, ampStep), 0.5f);
				amp += 4.f * ampStep;
				const float32x4_t c = vld1q_f32(sums[0] + 4 * b);
				const float32x4_t a = vld1q_f32(sums[1] + 4 * b);
				const float32x4_t g = vld1q_f32(sums[2] + 4 * b);
				const float32x4_t l = vmlaq_n_f32(vmlaq_n_f32(c, a, gainNear), g, gainFar);
				const float32x4_t r = vmlaq_n_f32(vmlaq_n_f32(c, a, gainFar), g, gainNear);
				vst1q_s32(o + 4 * b, vqaddq_s32(vld1q_s32(o + 4 * b), vcvtq_s32_f32(vmulq_f32(l, amps))));
				vst1q_s32(oR + 4 * b, vqaddq_s32(vld1q_s32(oR + 4 * b), vcvtq_s32_f32(vmulq_f32(r, amps))));
			}
			for (int32_t i = full * 4; i < n; i++) {
				amp += ampStep;
				const float l = sums[0][i] + sums[1][i] * gainNear + sums[2][i] * gainFar;
				const float r = sums[0][i] + sums[1][i] * gainFar + sums[2][i] * gainNear;
				o[i] = addSaturating(o[i], toInt(l * amp * 0.5f));
				oR[i] = addSaturating(oR[i], toInt(r * amp * 0.5f));
			}
		}
		else if (applyAmplitude) {
			for (int32_t b = 0; b < full; b++) {
				const float32x4_t amps = vmlaq_n_f32(vdupq_n_f32(amp), ramp, ampStep);
				amp += 4.f * ampStep;
				const float32x4_t y = vmulq_f32(vld1q_f32(sums[0] + 4 * b), vmulq_n_f32(amps, 0.5f));
				vst1q_s32(o + 4 * b, vqaddq_s32(vld1q_s32(o + 4 * b), vcvtq_s32_f32(y)));
			}
			for (int32_t i = full * 4; i < n; i++) {
				amp += ampStep;
				o[i] = addSaturating(o[i], toInt(sums[0][i] * amp * 0.5f));
			}
		}
		else {
			for (int32_t b = 0; b < full; b++) {
				vst1q_s32(o + 4 * b, vcvtq_s32_f32(vmulq_n_f32(vld1q_f32(sums[0] + 4 * b), 536870912.f)));
			}
			for (int32_t i = full * 4; i < n; i++) {
				o[i] = toInt(sums[0][i] * 536870912.f);
			}
		}
	}
}

} // namespace deluge::dsp
