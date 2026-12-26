/*
 * The cheap whole number steps the Bribe synths' filters and oscillators share, chosen for the Cortex-A9.
 *
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include "util/fixedpoint.h"
#include <cstdint>

namespace deluge::dsp::fast {

// 32 by 16 bit multiplies, bits 16 to 47 of the product: a cycle each on the A9, where 32 by 32 takes two, and two
// factors to a register. Plenty for everything but the poles' own gain.
#if defined(__arm__)
/// a + x * (the bottom or top half of c)
[[gnu::always_inline]] inline q31_t addMulLow(q31_t a, q31_t x, uint32_t c) {
	q31_t out;
	asm("smlawb %0, %1, %2, %3" : "=r"(out) : "r"(x), "r"(c), "r"(a));
	return out;
}
[[gnu::always_inline]] inline q31_t addMulHigh(q31_t a, q31_t x, uint32_t c) {
	q31_t out;
	asm("smlawt %0, %1, %2, %3" : "=r"(out) : "r"(x), "r"(c), "r"(a));
	return out;
}
[[gnu::always_inline]] inline q31_t mulLow(q31_t x, uint32_t c) {
	q31_t out;
	asm("smulwb %0, %1, %2" : "=r"(out) : "r"(x), "r"(c));
	return out;
}
[[gnu::always_inline]] inline q31_t mulHigh(q31_t x, uint32_t c) {
	q31_t out;
	asm("smulwt %0, %1, %2" : "=r"(out) : "r"(x), "r"(c));
	return out;
}
/// The top half of x, squared
[[gnu::always_inline]] inline q31_t squareHigh(q31_t x) {
	q31_t out;
	asm("smultt %0, %1, %1" : "=r"(out) : "r"(x));
	return out;
}
/// The top halves of two gains: low's in the bottom half, high's in the top
[[gnu::always_inline]] inline uint32_t pair(q31_t low, q31_t high) {
	uint32_t out;
	asm("pkhtb %0, %1, %2, asr #16" : "=r"(out) : "r"(high), "r"(low));
	return out;
}
#else
inline q31_t addMulLow(q31_t a, q31_t x, uint32_t c) {
	return a + static_cast<q31_t>((static_cast<int64_t>(x) * static_cast<int16_t>(c & 0xFFFF)) >> 16);
}
inline q31_t addMulHigh(q31_t a, q31_t x, uint32_t c) {
	return a + static_cast<q31_t>((static_cast<int64_t>(x) * static_cast<int16_t>(c >> 16)) >> 16);
}
inline q31_t mulLow(q31_t x, uint32_t c) {
	return addMulLow(0, x, c);
}
inline q31_t mulHigh(q31_t x, uint32_t c) {
	return addMulHigh(0, x, c);
}
inline q31_t squareHigh(q31_t x) {
	return (x >> 16) * (x >> 16);
}
inline uint32_t pair(q31_t low, q31_t high) {
	return (static_cast<uint32_t>(high) & 0xFFFF0000u) | (static_cast<uint32_t>(low) >> 16);
}
#endif

/// How a pole reaches its output. The multiply only takes a gain under 1/2, so below a quarter of the sample rate the
/// output is counted from the state, and above it from the input: one multiply to wait on either way.
enum class Pole { FROM_STATE, FROM_INPUT, EITHER };

/// The gain as onePole() takes it, 1 = 2^32
template <Pole kPole>
[[gnu::always_inline]] inline q31_t poleGain(q31_t g) {
	return (kPole == Pole::FROM_STATE) ? g << 1 : (kPole == Pole::FROM_INPUT) ? (INT32_MAX - g) << 1 : g;
}

template <Pole kPole>
[[gnu::always_inline]] inline q31_t onePole(q31_t in, q31_t& s, q31_t g) {
	if constexpr (kPole == Pole::EITHER) {
		const q31_t a = multiply_32x32_rshift32_rounded(in - s, g);
		const q31_t y = s + (a << 1);
		s = y + (a << 1);
		return y;
	}
	const q31_t y = (kPole == Pole::FROM_STATE) ? multiply_accumulate_32x32_rshift32_rounded(s, in - s, g)
	                                            : multiply_accumulate_32x32_rshift32_rounded(in, s - in, g);
	s = (y << 1) - s;
	return y;
}

} // namespace deluge::dsp::fast
