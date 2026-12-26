/*
 * What BRUNO106's and BRASH101's oscillators share: the PolyBLEP a step needs, and where the steps fall.
 *
 * The PolyBLEP is Ultramaster KR-106's, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "util/fixedpoint.h"
#include <algorithm>
#include <cstdint>

namespace deluge::dsp::drum_synth::dco {

[[gnu::always_inline]] inline uint32_t mulHigh(uint32_t a, uint32_t b) {
	return static_cast<uint32_t>((static_cast<uint64_t>(a) * b) >> 32);
}

inline float uniform(uint32_t& seed) {
	seed = seed * 196314165u + 907633515u;
	return static_cast<float>(static_cast<int32_t>(seed)) * (1.f / 2147483648.f);
}

/// KR-106's 4th order PolyBLEP for one step, added to the two samples before it and the two after. k is the first
/// sample after the step, f how far past the step it is (one sample = 2^30), half the step's half height, up positive.
[[gnu::always_inline]] inline void addStep(int32_t* out, int32_t n, int32_t k, int32_t f, int32_t half) {
	constexpr int32_t kOne = 1 << 30;
	constexpr int32_t kThird = 0x55555555;  // 2^32 / 3
	constexpr int32_t kTwelfth = 357913941; // 2^32 / 12
	const int32_t g = kOne - f;
	const int32_t f2 = multiply_32x32_rshift32(f, f) << 2;
	const int32_t g2 = multiply_32x32_rshift32(g, g) << 2;
	const int32_t f3 = multiply_32x32_rshift32(f2, f) << 2;
	const int32_t g3 = multiply_32x32_rshift32(g2, g) << 2;
	const int32_t f4 = multiply_32x32_rshift32(f2, f2) << 2;
	const int32_t g4 = multiply_32x32_rshift32(g2, g2) << 2;
	// q(x) = x^4 / 4 - 2 x^3 / 3 + 4 x / 3 - 1
	const int32_t qf = (f4 >> 2) - f3 + f - kOne + multiply_32x32_rshift32(f3 + f, kThird);
	const int32_t qg = (g4 >> 2) - g3 + g - kOne + multiply_32x32_rshift32(g3 + g, kThird);
	const int32_t at[4] = {multiply_32x32_rshift32(f4, kTwelfth), -qg, qf, -multiply_32x32_rshift32(g4, kTwelfth)};
	if (k >= 2 && k < n - 1) [[likely]] {
		out[k - 2] += multiply_32x32_rshift32(at[0], half) << 2;
		out[k - 1] += multiply_32x32_rshift32(at[1], half) << 2;
		out[k] += multiply_32x32_rshift32(at[2], half) << 2;
		out[k + 1] += multiply_32x32_rshift32(at[3], half) << 2;
		return;
	}
	for (int32_t j = 0; j < 4; j++) {
		const int32_t i = k - 2 + j;
		if (i >= 0 && i < n) {
			out[i] += multiply_32x32_rshift32(at[j], half) << 2;
		}
	}
}

/// Find every wrap of a ramp that touches samples 0 to n - 1 (a step reaches two samples each way) and hand it to
/// step(k, f). before is the ramp two samples before sample 0. Whole numbers only: nothing waits on the FPU.
template <typename Step>
[[gnu::always_inline]] inline void forEachWrap(uint32_t before, uint32_t inc, uint32_t recip, uint32_t shift, int32_t n,
                                               Step&& step) {
	int32_t k = -2;
	uint32_t phase = before;
	while (true) {
		const uint32_t room = ~phase;
		uint32_t steps = mulHigh(room, recip) >> (30 - shift);
		// Past the end, even if a fast moving width puts the estimate a quarter over
		if (k + static_cast<int32_t>(steps - (steps >> 2)) > n + 2) {
			return;
		}
		// recip is good to a part in 2^24 (or as near as the pulse's own increment is to the saw's): put it right. In
		// 64 bits, as what's left can pass 2^31 at the very top of the range.
		int64_t left = static_cast<int64_t>(room) - static_cast<int64_t>(static_cast<uint64_t>(inc) * steps);
		while (left < 0) {
			left += inc;
			steps--;
		}
		while (left >= inc) {
			left -= inc;
			steps++;
		}
		k += static_cast<int32_t>(steps) + 1;
		if (k > n + 1) {
			return;
		}
		phase = inc - 1 - static_cast<uint32_t>(left);
		step(k, static_cast<int32_t>(std::min<uint32_t>(mulHigh(phase << shift, recip), (1u << 30) - 1)));
	}
}

constexpr uint32_t kMinIncrement = 4296;
constexpr uint32_t kMaxIncrement = 1932735282; // 0.45 fs

/// The Deluge's pitch with the note's tuning on (1 = 2^31), a multiple of kSubCycles
template <uint32_t kSubCycles>
[[gnu::always_inline]] inline uint32_t incrementOf(uint32_t baseIncrement, uint32_t pitchMul) {
	return std::clamp(mulHigh(std::min<uint32_t>(baseIncrement, 0x7FFFFFFFu), pitchMul) << 1, kMinIncrement,
	                  kMaxIncrement)
	       & ~(kSubCycles - 1);
}

/// 2^62 / (an increment shifted up to 32 bits), and that shift
struct Reciprocal {
	uint32_t forIncrement, recip, shift;
	void setFor(uint32_t inc) {
		if (inc != forIncrement) {
			forIncrement = inc;
			shift = __builtin_clz(inc);
			recip = static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(inc << shift));
		}
	}
};

/// level (1 = 2^29) x amplitude
[[gnu::always_inline]] inline int32_t gainOf(int32_t level, int32_t amplitude) {
	return multiply_32x32_rshift32_rounded(level, amplitude) << 3;
}

} // namespace deluge::dsp::drum_synth::dco
