/*
 * A soft ceiling at the end of a synth track, for the Bribe engines that come out louder than the Deluge's own.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "dsp/stereo_sample.h"
#include <algorithm>
#include <arm_neon.h>
#include <cstddef>
#include <cstdint>
#include <span>

namespace deluge::dsp::soft_ceiling {

/// Where the codec clips, as a level in a track's own output with the song's volume at its default (measured)
inline constexpr float kFullScale = 1.151e8f;
/// Peaks up to here (4.4 dB under clipping) go through untouched, to the bit
inline constexpr float kKnee = 0.6f;
/// The highest peak the limiter lets out. A stock synth's is about 0.85 with eight notes and everything turned up.
inline constexpr float kTop = 0.9f;
/// What gets past the limiter while it's still turning down is rounded off between kTop and this
inline constexpr float kSafety = 0.97f;
/// The limiter turns down within this many samples, and back up over about a quarter of a second
inline constexpr size_t kAttack = 16;
inline constexpr float kRelease = 11025.f;

/// The codec's clipping point for tracks at the song's volume now. Song::renderAudio() sets it.
inline float fullScale = kFullScale;

/// volumePostFX is the song's, 2^26 by default
inline void setSongVolume(int32_t volumePostFX) {
	fullScale = kFullScale * 67108864.f / static_cast<float>(volumePostFX > (1 << 20) ? volumePostFX : (1 << 20));
}

struct Limiter {
	float gain = 1.f;
};

/// The highest peak in n values
[[gnu::always_inline]] inline int32_t peakOf(const int32_t* p, size_t n) {
	int32x4_t most = vdupq_n_s32(0);
	size_t i = 0;
	for (; i + 4 <= n; i += 4) {
		most = vmaxq_s32(most, vqabsq_s32(vld1q_s32(p + i)));
	}
	if (i + 2 <= n) {
		most = vmaxq_s32(most, vcombine_s32(vqabs_s32(vld1_s32(p + i)), vdup_n_s32(0)));
		i += 2;
	}
	if (i < n) { // (only ever in mono)
		most = vmaxq_s32(most, vcombine_s32(vqabs_s32(vld1_dup_s32(p + i)), vdup_n_s32(0)));
	}
	int32x2_t top = vmax_s32(vget_low_s32(most), vget_high_s32(most));
	top = vpmax_s32(top, top);
	return vget_lane_s32(top, 0);
}

/// Multiply frames by a gain that starts a step past from
inline void applyGain(int32_t* p, size_t frames, float from, float step) {
	constexpr float kOne = 2147483520.f;
	const float32x4_t lanes = {1.f, 1.f, 2.f, 2.f};
	float32x4_t gain = vmulq_n_f32(vaddq_f32(vdupq_n_f32(from), vmulq_n_f32(lanes, step)), kOne);
	const float32x4_t move = vdupq_n_f32(2.f * step * kOne);
	for (; frames >= 2; frames -= 2, p += 4) {
		vst1q_s32(p, vqrdmulhq_s32(vld1q_s32(p), vcvtq_s32_f32(gain)));
		gain = vaddq_f32(gain, move);
	}
	if (frames != 0) {
		vst1_s32(p, vqrdmulh_s32(vld1_s32(p), vget_low_s32(vcvtq_s32_f32(gain))));
	}
}

/// The same for one side, to the bit what it does to a pair of the same
inline void applyGainMono(int32_t* p, size_t frames, float from, float step) {
	constexpr float kOne = 2147483520.f;
	const float32x2_t lanes = {1.f, 2.f};
	float32x2_t gain = vmul_n_f32(vadd_f32(vdup_n_f32(from), vmul_n_f32(lanes, step)), kOne);
	const float32x2_t move = vdup_n_f32(2.f * step * kOne);
	for (; frames >= 2; frames -= 2, p += 2) {
		vst1_s32(p, vqrdmulh_s32(vld1_s32(p), vcvt_s32_f32(gain)));
		gain = vadd_f32(gain, move);
	}
	if (frames != 0) {
		*p = vget_lane_s32(vqrdmulh_s32(vld1_dup_s32(p), vcvt_s32_f32(gain)), 0);
	}
}

/// Round off values over the knee: past it by d, take off d^2 / (d + room). The slope is still 1 at the knee, and it
/// levels out at knee + room.
inline void roundOff(int32_t* p, size_t n, float knee, float room) {
	const int32x4_t kneeV = vdupq_n_s32(static_cast<int32_t>(std::min(knee, 2147483520.f)));
	const float32x4_t roomV = vdupq_n_f32(room);
	auto four = [&](int32x4_t x) __attribute__((always_inline)) {
		const int32x4_t over = vmaxq_s32(vsubq_s32(vqabsq_s32(x), kneeV), vdupq_n_s32(0));
		const float32x4_t d = vcvtq_f32_s32(over);
		const float32x4_t bottom = vaddq_f32(d, roomV);
		float32x4_t inverse = vrecpeq_f32(bottom);
		inverse = vmulq_f32(inverse, vrecpsq_f32(bottom, inverse));
		inverse = vmulq_f32(inverse, vrecpsq_f32(bottom, inverse));
		const int32x4_t off = vcvtq_s32_f32(vmulq_f32(d, vmulq_f32(d, inverse)));
		const int32x4_t sign = vshrq_n_s32(x, 31);
		return vsubq_s32(x, vsubq_s32(veorq_s32(off, sign), sign));
	};
	size_t i = 0;
	for (; i + 4 <= n; i += 4) {
		vst1q_s32(p + i, four(vld1q_s32(p + i)));
	}
	if (i + 2 <= n) {
		vst1_s32(p + i, vget_low_s32(four(vcombine_s32(vld1_s32(p + i), vdup_n_s32(0)))));
		i += 2;
	}
	if (i < n) {
		p[i] = vgetq_lane_s32(four(vcombine_s32(vld1_dup_s32(p + i), vdup_n_s32(0))), 0);
	}
}

/// Keep a track's peaks under kTop, clip being the level that would reach the codec's clipping point. One look at the
/// buffer when nothing's loud. A track without a limiter yet gets this buffer rounded off instead: true if it needs
/// one. The buffer is of StereoSamples, or of int32_t for a track that's the same on both sides.
template <typename Sample>
[[gnu::hot]] inline bool process(std::span<Sample> buffer, float clip, Limiter* limiter) {
	auto* p = reinterpret_cast<int32_t*>(buffer.data());
	const size_t frames = buffer.size();
	constexpr size_t kSides = sizeof(Sample) / sizeof(int32_t);
	constexpr auto gainOver = (kSides == 2) ? applyGain : applyGainMono;
	if (frames == 0) {
		return false;
	}
	const auto peak = static_cast<float>(peakOf(p, frames * kSides));
	const float knee = clip * kKnee;
	const bool loud = peak > knee;
	if (!loud && (limiter == nullptr || limiter->gain == 1.f)) [[likely]] {
		return false;
	}
	const float room = clip * (kTop - kKnee);
	if (limiter == nullptr) {
		roundOff(p, frames * kSides, knee, room);
		return true;
	}

	// The gain that puts this buffer's peak where the curve does
	float target = 1.f;
	if (loud) {
		const float d = peak - knee;
		target = 1.f - d * d / ((d + room) * peak);
	}
	const float from = limiter->gain;
	if (target < from) {
		const size_t attack = std::min(frames, kAttack);
		gainOver(p, attack, from, (target - from) / static_cast<float>(attack));
		gainOver(p + attack * kSides, frames - attack, target, 0.f);
		limiter->gain = target;
		roundOff(p, attack * kSides, clip * kTop, clip * (kSafety - kTop));
		return false;
	}
	float to = from + (target - from) * std::min(static_cast<float>(frames) * (1.f / kRelease), 1.f);
	if (to > 0.9999f) {
		to = 1.f;
	}
	gainOver(p, frames, from, (to - from) / static_cast<float>(frames));
	limiter->gain = to;
	return false;
}

} // namespace deluge::dsp::soft_ceiling
