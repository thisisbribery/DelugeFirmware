/*
 * The plain loops every sound's samples go through, four at a time.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "arm_neon_shim.h"
#include "dsp/stereo_sample.h"
#include "util/fixedpoint.h"
#include <cstdint>

namespace deluge::dsp::block_ops {

/// Add in to out at an amplitude (q31) that has already moved a step by the first sample
inline void addAtRamp(const int32_t* __restrict__ in, int32_t* __restrict__ out, int32_t n, int32_t amplitude,
                      int32_t step) {
	if (n >= 4) {
		const int32x2_t firstTwo = vset_lane_s32(amplitude + step + step, vdup_n_s32(amplitude + step), 1);
		int32x4_t a = vcombine_s32(firstTwo, vadd_s32(firstTwo, vdup_n_s32(step * 2)));
		const int32x4_t by = vdupq_n_s32(step * 4);
		amplitude += step * (n & ~3);
		do {
			vst1q_s32(out, vaddq_s32(vld1q_s32(out), vqrdmulhq_s32(vld1q_s32(in), a)));
			a = vaddq_s32(a, by);
			in += 4;
			out += 4;
			n -= 4;
		} while (n >= 4);
	}
	for (; n > 0; n--) {
		amplitude += step;
		*out++ += multiply_32x32_rshift32_rounded(*in++, amplitude) << 1;
	}
}

/// Add in to out
inline void add(const StereoSample* __restrict__ in, StereoSample* __restrict__ out, int32_t n) {
	const int32_t* from = &in->l;
	int32_t* to = &out->l;
	for (; n >= 4; n -= 4) {
		const int32x4_t a = vaddq_s32(vld1q_s32(to), vld1q_s32(from));
		const int32x4_t b = vaddq_s32(vld1q_s32(to + 4), vld1q_s32(from + 4));
		vst1q_s32(to, a);
		vst1q_s32(to + 4, b);
		from += 8;
		to += 8;
	}
	for (n *= 2; n > 0; n--) {
		*to++ += *from++;
	}
}

/// Spread n mono samples at the start of a stereo buffer out over it, last ones first
inline void spreadMono(StereoSample* buffer, int32_t n) {
	const int32_t* mono = &buffer->l;
	int32_t* stereo = &buffer->l;
	for (; (n & 3) != 0; n--) {
		const int32_t x = mono[n - 1];
		stereo[n * 2 - 2] = x;
		stereo[n * 2 - 1] = x;
	}
	while (n > 0) {
		n -= 4;
		const int32x4_t x = vld1q_s32(mono + n);
		const int32x4x2_t both = vzipq_s32(x, x);
		vst1q_s32(stereo + n * 2 + 4, both.val[1]);
		vst1q_s32(stereo + n * 2, both.val[0]);
	}
}

/// Add mono samples to a stereo output at a volume for each side (q27) that moves by its step before each sample and, if
/// there's a send, to that at sendVolume (q31), as the two sides together. Without kPan both sides go by the left's.
template <bool kPan, bool kSend>
[[gnu::noinline]] void addMonoToStereo(const int32_t* __restrict__ in, StereoSample* __restrict__ out,
                                       int32_t* __restrict__ send, int32_t n, int32_t left, int32_t right,
                                       int32_t leftStep, int32_t rightStep, int32_t sendVolume) {
	int32_t* to = &out->l;
	auto ramp = [](int32_t start, int32_t step) __attribute__((always_inline)) {
		const int32x2_t firstTwo = vset_lane_s32(start + step + step, vdup_n_s32(start + step), 1);
		return vcombine_s32(firstTwo, vadd_s32(firstTwo, vdup_n_s32(step * 2)));
	};
	int32x4_t l = ramp(left, leftStep);
	int32x4_t r = ramp(right, rightStep);
	const int32x4_t leftBy = vdupq_n_s32(leftStep * 4);
	const int32x4_t rightBy = vdupq_n_s32(rightStep * 4);
	left += leftStep * (n & ~3);
	right += rightStep * (n & ~3);
	for (; n >= 4; n -= 4) {
		const int32x4_t x = vld1q_s32(in);
		if constexpr (kSend) {
			vst1q_s32(send, vaddq_s32(vld1q_s32(send), vqdmulhq_n_s32(vshlq_n_s32(x, 1), sendVolume)));
			send += 4;
		}
		const int32x4_t xl = vshlq_n_s32(vqdmulhq_s32(x, l), 4);
		int32x4_t xr = xl;
		l = vaddq_s32(l, leftBy);
		if constexpr (kPan) {
			xr = vshlq_n_s32(vqdmulhq_s32(x, r), 4);
			r = vaddq_s32(r, rightBy);
		}
		const int32x4x2_t both = vzipq_s32(xl, xr);
		const int32x4_t a = vaddq_s32(vld1q_s32(to), both.val[0]);
		const int32x4_t b = vaddq_s32(vld1q_s32(to + 4), both.val[1]);
		vst1q_s32(to, a);
		vst1q_s32(to + 4, b);
		in += 4;
		to += 8;
	}
	for (; n > 0; n--) {
		const int32_t x = *in++;
		if constexpr (kSend) {
			*send++ += multiply_32x32_rshift32(x * 2, sendVolume) << 1;
		}
		left += leftStep;
		right += rightStep;
		*to++ += multiply_32x32_rshift32(x, left) << 5;
		*to++ += multiply_32x32_rshift32(x, kPan ? right : left) << 5;
	}
}

} // namespace deluge::dsp::block_ops
