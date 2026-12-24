/*
 * Copyright © 2015-2023 Synthstrom Audible Limited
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

#include "util/fixedpoint.h"
#include "util/functions.h"
#include "util/waves.h"
#include <algorithm>
#include <cstdint>
namespace deluge::dsp::filter {
class BasicFilterComponent {
public:
	BasicFilterComponent() { reset(); }
	// moveability is tan(f)/(1+tan(f))
	[[gnu::always_inline]] inline q31_t doFilter(q31_t input, q31_t moveability) {
		// b = memory + 2t, memory' = b + 2t = memory + 4t. Written so both adds can use a shifted operand and don't
		// depend on each other. Identical result (two's complement wraparound).
		q31_t t = multiply_32x32_rshift32_rounded(input - memory, moveability);
		q31_t b = (q31_t)((uint32_t)memory + ((uint32_t)t << 1));
		memory = (q31_t)((uint32_t)memory + ((uint32_t)t << 2));
		return b;
	}
	[[gnu::always_inline]] inline int32_t doAPF(q31_t input, int32_t moveability) {
		q31_t a = multiply_32x32_rshift32_rounded(input - memory, moveability) << 1;
		q31_t b = a + memory;
		memory = a + b;
		return b * 2 - input;
	}
	[[gnu::always_inline]] inline void affectFilter(q31_t input, int32_t moveability) {
		memory += multiply_32x32_rshift32_rounded(input - memory, moveability) << 2;
	}
	[[gnu::always_inline]] inline void reset() { memory = 0; }
	[[gnu::always_inline]] inline q31_t getFeedbackOutput(int32_t feedbackAmount) {
		return multiply_32x32_rshift32_rounded(memory, feedbackAmount) << 2;
	}
	[[gnu::always_inline]] inline q31_t getFeedbackOutputWithoutLshift(int32_t feedbackAmount) {
		return multiply_32x32_rshift32_rounded(memory, feedbackAmount);
	}

	q31_t memory = 0;
};

// For the ladders that run both channels of a stereo sound side by side: most of what one takes on the A9 is waiting
// for its own multiplies, as each needs the last, and the other's fit in between.

#if defined(__arm__) && !defined(__clang__)
/// Keep to the order it is written in: that is what puts one channel's multiplies in the other's waits
#define LADDER_IN_ORDER [[gnu::hot, gnu::noinline, gnu::optimize("no-schedule-insns", "no-tree-ter")]]
/// The same to the letter: for loops written out an instruction at a time
#define LADDER_AS_WRITTEN                                                                                              \
	[[gnu::hot, gnu::noinline, gnu::optimize("no-schedule-insns", "no-schedule-insns2", "no-tree-ter")]]
#else
#define LADDER_IN_ORDER [[gnu::hot, gnu::noinline]]
#define LADDER_AS_WRITTEN [[gnu::hot, gnu::noinline]]
#endif

// Sums wrap round as the ARM's do, so these do it in unsigned
[[gnu::always_inline]] inline q31_t plus(q31_t a, q31_t b) {
	return static_cast<q31_t>(static_cast<uint32_t>(a) + static_cast<uint32_t>(b));
}
[[gnu::always_inline]] inline q31_t minus(q31_t a, q31_t b) {
	return static_cast<q31_t>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b));
}
template <int kBits>
[[gnu::always_inline]] inline q31_t up(q31_t a) {
	return static_cast<q31_t>(static_cast<uint32_t>(a) << kBits);
}

/// getTanHUnknown() for both channels
template <unsigned kAmount>
[[gnu::always_inline]] inline void tanHBoth(q31_t& a, q31_t& b) {
	const uint32_t x = static_cast<uint32_t>(lshiftAndSaturate<kAmount>(a)) + 2147483648u;
	const uint32_t y = static_cast<uint32_t>(lshiftAndSaturate<kAmount>(b)) + 2147483648u;
	const int16_t* const atX = tanHSmall + (x >> 24);
	const int16_t* const atY = tanHSmall + (y >> 24);
	const auto partX = static_cast<int32_t>((x >> 8) & 0xFFFF);
	const auto partY = static_cast<int32_t>((y >> 8) & 0xFFFF);
	// low * (65536 - part) + high * part
	a = (atX[0] * 65536 + (atX[1] - atX[0]) * partX) >> (kAmount + 2);
	b = (atY[0] * 65536 + (atY[1] - atY[0]) * partY) >> (kAmount + 2);
}

/// One pole of each channel. x goes in and the output comes out: BasicFilterComponent::doFilter(). There's time for
/// another multiply each while its own are on their way
template <typename Meanwhile>
[[gnu::always_inline]] inline void poleBoth(q31_t& xL, q31_t& xR, q31_t& memL, q31_t& memR, q31_t moveL, q31_t moveR,
                                            Meanwhile&& meanwhile) {
	const q31_t fromL = minus(xL, memL);
	const q31_t fromR = minus(xR, memR);
	const q31_t byL = multiply_32x32_rshift32_rounded(fromL, moveL);
	const q31_t byR = multiply_32x32_rshift32_rounded(fromR, moveR);
	meanwhile();
	xL = plus(memL, up<1>(byL));
	xR = plus(memR, up<1>(byR));
	memL = plus(memL, up<2>(byL));
	memR = plus(memR, up<2>(byR));
}

// The lighter way for both channels (TEST: cpu_meter::kLightStereo, and only while lightStereo is set). The A9's
// multiplier is busy two cycles with 32 x 32 bits and one with 32 x 16, and no other whole number goes anywhere
// meanwhile. So the settings are rounded to 16 bits here (the sound stays at 32), two to a register, and the cutoff's
// random wander is the same for both sides and moves once a render.

/// Set round a stereo voice's filters by what may use this: BRIBERSAW
inline bool lightStereo = false;

/// a times the bottom or the top half of two, over 2^16
[[gnu::always_inline]] inline q31_t timesLow(q31_t a, uint32_t two) {
#if defined(__arm__)
	q31_t out;
	asm("smulwb %0, %1, %2" : "=r"(out) : "r"(a), "r"(two));
	return out;
#else
	return static_cast<q31_t>((static_cast<int64_t>(a) * static_cast<int16_t>(two)) >> 16);
#endif
}
[[gnu::always_inline]] inline q31_t timesHigh(q31_t a, uint32_t two) {
#if defined(__arm__)
	q31_t out;
	asm("smulwt %0, %1, %2" : "=r"(out) : "r"(a), "r"(two));
	return out;
#else
	return static_cast<q31_t>((static_cast<int64_t>(a) * static_cast<int16_t>(two >> 16)) >> 16);
#endif
}
/// The same, added to sum
[[gnu::always_inline]] inline q31_t plusTimesLow(q31_t sum, q31_t a, uint32_t two) {
#if defined(__arm__)
	asm("smlawb %0, %1, %2, %0" : "+r"(sum) : "r"(a), "r"(two));
	return sum;
#else
	return plus(sum, timesLow(a, two));
#endif
}
[[gnu::always_inline]] inline q31_t plusTimesHigh(q31_t sum, q31_t a, uint32_t two) {
#if defined(__arm__)
	asm("smlawt %0, %1, %2, %0" : "+r"(sum) : "r"(a), "r"(two));
	return sum;
#else
	return plus(sum, timesHigh(a, two));
#endif
}
/// Two settings (as smmul would take them) to 16 bits each
[[gnu::always_inline]] inline uint32_t two(q31_t low, q31_t high) {
	const auto half = [](q31_t a) { return static_cast<uint32_t>(std::min<q31_t>(a, 0x7FFF7FFF) + 0x8000); };
	return (half(low) >> 16) | (half(high) & 0xFFFF0000u);
}
/// Below this, three more bits of how far the poles move fit
constexpr q31_t kLowMove = 1 << 28;

/// The wander's next step, for a render of this many samples: about as far and as fast as a step a sample takes it
[[gnu::always_inline]] inline q31_t wanderOn(q31_t& wander, int32_t samples) {
	// 2^14 over the square root of 1, 2 to 3, 4 to 7...
	static constexpr int16_t kRoots[8] = {16384, 10362, 7100, 4950, 3480, 2456, 1736, 1448};
	samples = std::clamp<int32_t>(samples, 1, 128);
	jcong = 69069 * jcong + 1234567;
	const q31_t to = multiply_32x32_rshift32(static_cast<q31_t>(jcong), kRoots[31 - clz(samples)] << 16);
	wander += ((to - wander) >> 7) * samples;
	return wander;
}

/// poleBoth(), given how far each input is from its pole, with move in the high half of moves (kLow: three bits up)
template <bool kLow>
[[gnu::always_inline]] inline void lightPoleBoth(q31_t& xL, q31_t& xR, q31_t& memL, q31_t& memR, uint32_t moves) {
	xL = timesHigh(xL, moves);
	xR = timesHigh(xR, moves);
	if constexpr (kLow) {
		memL = plus(memL, xL >> 1);
		memR = plus(memR, xR >> 1);
		xL = minus(memL, xL >> 2);
		xR = minus(memR, xR >> 2);
	}
	else {
		memL = plus(memL, up<2>(xL));
		memR = plus(memR, up<2>(xR));
		xL = minus(memL, up<1>(xL));
		xR = minus(memR, up<1>(xR));
	}
}
} // namespace deluge::dsp::filter
