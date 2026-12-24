/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include "util/fixedpoint.h"
#include <array>
#include <cstdint>

namespace deluge::dsp::drum_synth {
constexpr int32_t kMaxRampSamples = 128;
/// 2^31 / n: the A9 has no divide
inline constexpr std::array<int32_t, kMaxRampSamples + 1> kPerSample = [] {
	std::array<int32_t, kMaxRampSamples + 1> t{};
	t[0] = t[1] = INT32_MAX; // (one sample: a part in 2^31 short)
	for (int32_t n = 2; n <= kMaxRampSamples; n++) {
		t[n] = static_cast<int32_t>(2147483648u / static_cast<uint32_t>(n));
	}
	return t;
}();
/// What to add to each of n samples (up to 128) to get from one value to another
[[gnu::always_inline]] inline int32_t rampStep(int32_t from, int32_t to, int32_t n) {
	return multiply_32x32_rshift32(to - from, kPerSample[n]) << 1;
}
} // namespace deluge::dsp::drum_synth
