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
#else
#define LADDER_IN_ORDER [[gnu::hot, gnu::noinline]]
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
} // namespace deluge::dsp::filter
