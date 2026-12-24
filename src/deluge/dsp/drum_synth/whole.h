/*
 * What the drum synth's kits (Cyc, TRIBE) work with sample by sample, in whole numbers.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "util/fixedpoint.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace deluge::dsp::drum_synth::whole {

// Everything that runs per sample is a whole number: the A9 waits many cycles on each float in a feedback loop, and
// more again to bring one back for a table. Envelopes are q31, and the engines' samples q28, +-8 either way.

/// a x b / 2^32
[[gnu::always_inline]] inline int32_t mul(int32_t a, int32_t b) {
	return multiply_32x32_rshift32_rounded(a, b);
}
/// sum + a x b / 2^32
[[gnu::always_inline]] inline int32_t mla(int32_t sum, int32_t a, int32_t b) {
	return multiply_accumulate_32x32_rshift32_rounded(sum, a, b);
}

/// x with bits below the point, held at the ends of an int32
inline int32_t fixed(float x, int32_t bits) {
	return static_cast<int32_t>(std::clamp(x * std::bit_cast<float>((127 + bits) << 23), -2147483648.f, 2147483520.f));
}
constexpr int32_t kOne = INT32_MAX; ///< An envelope's top
constexpr int32_t kOutBits = 28;

/// The step for fall() of a per sample coefficient
inline int32_t fallFor(float coef) {
	return -fixed(1.f - coef, 32);
}
/// An envelope, a sample on
[[gnu::always_inline]] inline int32_t fall(int32_t env, int32_t step) {
	return mla(env, env, step);
}
/// Whether an envelope is below x
inline bool under(int32_t env, float x) {
	return static_cast<float>(env) < x * 2147483648.f;
}

/// A TPT state variable filter, after Andrew Simper's
struct Svf {
	int32_t ic1, ic2; ///< q28
};
struct SvfCoefs {
	int32_t a1, a2, a3; ///< q31
	int32_t k;          ///< q29
};
/// g = tan(pi hz / rate), k = 1 / Q
inline SvfCoefs svfCoefsFrom(float g, float k) {
	const float a1 = 1.f / (1.f + g * (g + k));
	return {fixed(a1, 31), fixed(g * a1, 31), fixed(g * g * a1, 31), fixed(k, 29)};
}
struct SvfOut {
	int32_t lp, bp, hp;
};

/// q28 in and out
[[gnu::always_inline]] inline SvfOut svf(Svf& s, const SvfCoefs& c, int32_t x) {
	const int32_t v3 = x - s.ic2;
	const int32_t v1 = mla(mul(c.a1, s.ic1), c.a2, v3); // half of each
	const int32_t v2 = mla(mul(c.a2, s.ic1), c.a3, v3);
	s.ic1 = (v1 << 2) - s.ic1;
	const int32_t lp = s.ic2 + (v2 << 1);
	s.ic2 = lp + (v2 << 1);
	return {lp, v1 << 1, x - (mul(c.k, v1) << 4) - lp};
}

/// The amp envelope, level trim and drive after it, so the tail cleans up as it dies away. Added into out at the
/// Deluge's level: each sample (1 = full scale) times amplitude, which steps by amplitudeIncrement before each sample.
/// in is read in whole groups of eight, past n to the end of the group. The envelope starts at amp and falls by the
/// coefficient whose powers these are.
template <bool kDriven>
[[gnu::hot]] void output(const int32_t* __restrict in, int32_t* __restrict out, int32_t n, float amp,
                         const std::array<float, 4>& pow, float pow4, float gain, int32_t amplitude,
                         int32_t amplitudeIncrement) {
#if defined(__ARM_NEON)
	const float32x4_t powers = vld1q_f32(pow.data());
	const float pow8 = pow4 * pow4;
	if constexpr (kDriven) {
		amp *= gain;
	}
	float32x4x2_t env;
	env.val[0] = vmulq_n_f32(powers, amp);
	env.val[1] = vmulq_n_f32(env.val[0], pow4);
	int32x4x2_t amps;
	amps.val[0] = vmlaq_n_s32(vdupq_n_s32(amplitude), int32x4_t{1, 2, 3, 4}, amplitudeIncrement);
	amps.val[1] = vaddq_s32(amps.val[0], vdupq_n_s32(amplitudeIncrement * 4));
	const int32x4_t step = vdupq_n_s32(amplitudeIncrement * 8);
	// Eight at a time, each step for both halves: the second is under way while the first one's result is on its way
	for (int32_t i = 0; i < n; i += 8) {
		float32x4_t a = vcvtq_f32_s32(vld1q_s32(in + i));
		float32x4_t b = vcvtq_f32_s32(vld1q_s32(in + i + 4));
		a = vmulq_f32(a, env.val[0]);
		b = vmulq_f32(b, env.val[1]);
		if constexpr (kDriven) {
			// softClip(): x (27 + x^2) / (27 + 9 x^2)
			const float32x4_t three = vdupq_n_f32(3.f);
			a = vminq_f32(a, three);
			b = vminq_f32(b, three);
			a = vmaxq_f32(a, vdupq_n_f32(-3.f));
			b = vmaxq_f32(b, vdupq_n_f32(-3.f));
			const float32x4_t a2 = vmulq_f32(a, a);
			const float32x4_t b2 = vmulq_f32(b, b);
			const float32x4_t c27 = vdupq_n_f32(27.f);
			const float32x4_t denA = vmlaq_n_f32(c27, a2, 9.f);
			const float32x4_t denB = vmlaq_n_f32(c27, b2, 9.f);
			a = vmulq_f32(a, vaddq_f32(a2, c27));
			b = vmulq_f32(b, vaddq_f32(b2, c27));
			float32x4_t ra = vrecpeq_f32(denA);
			float32x4_t rb = vrecpeq_f32(denB);
			a = vmulq_f32(a, ra);
			b = vmulq_f32(b, rb);
			ra = vrecpsq_f32(denA, ra); // One step more: 16 bits
			rb = vrecpsq_f32(denB, rb);
			a = vmulq_f32(a, ra);
			b = vmulq_f32(b, rb);
		}
		// To q31, which clips at 1
		int32x4_t outA = vcvtq_n_s32_f32(a, 31);
		int32x4_t outB = vcvtq_n_s32_f32(b, 31);
		outA = vqdmulhq_s32(outA, amps.val[0]);
		outB = vqdmulhq_s32(outB, amps.val[1]);
		env.val[0] = vmulq_n_f32(env.val[0], pow8);
		env.val[1] = vmulq_n_f32(env.val[1], pow8);
		amps.val[0] = vaddq_s32(amps.val[0], step);
		amps.val[1] = vaddq_s32(amps.val[1], step);
		if (n - i >= 8) [[likely]] {
			vst1q_s32(out + i, vaddq_s32(vld1q_s32(out + i), outA));
			vst1q_s32(out + i + 4, vaddq_s32(vld1q_s32(out + i + 4), outB));
		}
		else {
			int32_t k = i;
			if (n - i >= 4) {
				vst1q_s32(out + i, vaddq_s32(vld1q_s32(out + i), outA));
				outA = outB;
				k += 4;
			}
			std::array<int32_t, 4> rest;
			vst1q_s32(rest.data(), outA);
			for (int32_t from = k; k < n; k++) {
				out[k] += rest[k - from];
			}
		}
	}
#endif
}

} // namespace deluge::dsp::drum_synth::whole
