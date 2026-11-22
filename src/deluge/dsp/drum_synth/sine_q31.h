/*
 * One q31 sine table for the drum synth engines that read sines from a table (Cyc, ULTRAKIK, TRIBE).
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Built at compile time, inline, so every engine reads the same 4 KB rather than carrying its own copy.
 */

#pragma once

#include <array>
#include <cstdint>

namespace deluge::dsp::drum_synth::sine_q31 {

inline constexpr int32_t kBits = 10; ///< 1024 steps to the cycle: linear interpolation between them is good to -106 dB
inline constexpr int32_t kSize = 1 << kBits;

/// sin(x) for x in [-pi, pi], as a Taylor series in double, to build the table at compile time
constexpr double taylorSine(double x) {
	double term = x;
	double sum = x;
	for (int32_t n = 1; n < 30; n++) {
		term *= -x * x / static_cast<double>((2 * n) * (2 * n + 1));
		sum += term;
	}
	return sum;
}

/// One cycle of sine, q31, with the first entry again at the end so interpolation can read one past
constexpr std::array<int32_t, kSize + 1> makeTable() {
	std::array<int32_t, kSize + 1> table{};
	constexpr double kPi = 3.14159265358979323846;
	for (int32_t i = 0; i <= kSize; i++) {
		const int32_t folded = (i <= kSize / 2) ? i : i - kSize; // into [-pi, pi]
		const double y = taylorSine(2. * kPi * folded / kSize) * 2147483647.;
		table[i] = static_cast<int32_t>(y + ((y >= 0.) ? 0.5 : -0.5));
	}
	return table;
}

inline constexpr std::array<int32_t, kSize + 1> kTable = makeTable();

/// sin(2 pi phase / 2^32), q31, from the table with linear interpolation
[[gnu::always_inline]] inline int32_t sine(uint32_t phase) {
	const uint32_t i = phase >> (32 - kBits);
	const int32_t a = kTable[i];
	const int32_t b = kTable[i + 1];
	const int32_t f = static_cast<int32_t>((phase << kBits) >> 1); // the way from a to b, q31
	return a + 2 * static_cast<int32_t>((static_cast<int64_t>(b - a) * f) >> 32);
}

/// The same, -1 to 1
[[gnu::always_inline]] inline float sinef(uint32_t phase) {
	return static_cast<float>(sine(phase)) * (1.f / 2147483648.f);
}

} // namespace deluge::dsp::drum_synth::sine_q31
