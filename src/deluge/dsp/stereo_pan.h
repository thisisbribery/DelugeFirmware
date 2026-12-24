/*
 * Copyright © 2026 Mark Adams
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
#include <argon.hpp>
#include <array>
#include <cstdint>

namespace deluge::dsp {

// Community PR #5375, kept bit for bit the same as adding (multiply_32x32_rshift32(x, amplitude) << 2) sample by
// sample: the PR adds the sample itself on a side at full level, which is a few LSB out, for three operations fewer.
namespace detail {
// MultiplyFixedQMax (vqdmulh) gives floor(2xa / 2^32), which only saturates when x == a == INT32_MIN, and halving that
// again rounds down to floor(xa / 2^32), so with amplitude >= 0 (pan amplitudes are in [0, 2^30]) this is exact
[[gnu::always_inline]] inline Argon<int32_t> panChannel(Argon<int32_t> x, Argon<int32_t> amplitude) {
	return x.MultiplyFixedQMax(amplitude).ShiftRight<1>().ShiftLeft<2>();
}
[[gnu::always_inline]] inline int32_t panChannel(int32_t x, int32_t amplitude) {
	return multiply_32x32_rshift32(x, amplitude) << 2;
}
} // namespace detail

// stereo[2i] += mono[i] * amplitudeL, stereo[2i + 1] += mono[i] * amplitudeR (amplitudes are Q2.30), for i <
// numSamples. Reads and writes exactly numSamples frames. Out of line: it runs once per unison part, and inlining its
// call sites cost more in I-cache misses than the call.
[[gnu::noinline]] inline void addPannedMonoToStereo(int32_t* __restrict__ stereo, const int32_t* __restrict__ mono,
                                                    int32_t numSamples, int32_t amplitudeL, int32_t amplitudeR) {
	constexpr int32_t kLanes = Argon<int32_t>::lanes;
	// Broadcast once: with a scalar operand GCC re-inserts the amplitude into a lane on every iteration
	Argon<int32_t> const ampL{amplitudeL};
	Argon<int32_t> const ampR{amplitudeR};
	int32_t i = 0;
	for (; i + kLanes <= numSamples; i += kLanes) {
		auto in = Argon<int32_t>::Load(mono + i);
		auto [l, r] = Argon<int32_t>::LoadInterleaved<2>(stereo + 2 * i);
		argon::store_interleaved<2>(stereo + 2 * i, std::array<Argon<int32_t>, 2>{
		                                                l + detail::panChannel(in, ampL),
		                                                r + detail::panChannel(in, ampR),
		                                            });
	}
	for (; i < numSamples; i++) {
		stereo[2 * i] += detail::panChannel(mono[i], amplitudeL);
		stereo[2 * i + 1] += detail::panChannel(mono[i], amplitudeR);
	}
}

// stereo[2i] += in[2i] * amplitudeL, stereo[2i + 1] += in[2i + 1] * amplitudeR (amplitudes are Q2.30), for i <
// numSamples. Reads and writes exactly numSamples frames.
[[gnu::noinline]] inline void addPannedStereoToStereo(int32_t* __restrict__ stereo, const int32_t* __restrict__ in,
                                                      int32_t numSamples, int32_t amplitudeL, int32_t amplitudeR) {
	constexpr int32_t kLanes = Argon<int32_t>::lanes;
	Argon<int32_t> const ampL{amplitudeL};
	Argon<int32_t> const ampR{amplitudeR};
	int32_t i = 0;
	for (; i + kLanes <= numSamples; i += kLanes) {
		auto [inL, inR] = Argon<int32_t>::LoadInterleaved<2>(in + 2 * i);
		auto [l, r] = Argon<int32_t>::LoadInterleaved<2>(stereo + 2 * i);
		argon::store_interleaved<2>(stereo + 2 * i, std::array<Argon<int32_t>, 2>{
		                                                l + detail::panChannel(inL, ampL),
		                                                r + detail::panChannel(inR, ampR),
		                                            });
	}
	for (; i < numSamples; i++) {
		stereo[2 * i] += detail::panChannel(in[2 * i], amplitudeL);
		stereo[2 * i + 1] += detail::panChannel(in[2 * i + 1], amplitudeR);
	}
}

} // namespace deluge::dsp
