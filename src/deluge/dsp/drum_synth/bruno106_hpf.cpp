/*
 * BRUNO106 HPF: the Juno-106's four position high pass slider, from Ultramaster KR-106.
 *
 * Portions Copyright (C) 2026 Karl LaRocca (Ultramaster KR-106, kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/bruno106_hpf.h"
#include "util/fixedpoint.h"
#include "util/functions.h"
#include <algorithm>

namespace deluge::dsp::drum_synth::bruno106 {

namespace {
constexpr int32_t kFadeSamples = 64;

/// out = through x in + low x the one pole's low pass. pole is its g / (1 + g), of 2^32; the others 1 = 2^29.
struct Position {
	int32_t pole, through, low;
};
constexpr int32_t q32(double x) {
	return static_cast<int32_t>(x * 4294967296.0);
}
constexpr int32_t q29(double x) {
	return static_cast<int32_t>(x * 536870912.0);
}
constexpr Position kPositions[4] = {
    {0, q29(1.0), 0},
    // The bass boost: KR-106's circuit model (two stages and the summer, +10.5 dB at DC, +1.4 dB up top, a shelf
    // between about 60 and 170 Hz). Through the bilinear transform at 44.1 kHz its two poles split into one at 59 Hz
    // worth 2.17 and one at 72 Hz worth 0.009, which goes in with the first.
    {q32(0.0042143), q29(1.1853541539), q29(2.1646433)},
    // The cuts: tan(pi fc / 44100) as g
    {q32(0.01653571), q29(1.0), q29(-1.0)},
    {q32(0.05102192), q29(1.0), q29(-1.0)},
};
} // namespace

void HpfState::run(int32_t* sample, int32_t n, Hpf position, int32_t& state) {
	const Position p = kPositions[static_cast<int32_t>(position) & 3];
	int32_t s = state;
	for (; n > 0; n--, sample += 2) {
		const int32_t x = *sample;
		const int32_t step = multiply_32x32_rshift32_rounded((x >> 2) - s, p.pole);
		const int32_t low = s + step;
		s = low + step;
		// The boost is +10.5 dB at its lowest: saturate rather than wrap
		*sample =
		    lshiftAndSaturate<3>(multiply_32x32_rshift32(x, p.through) + (multiply_32x32_rshift32(low, p.low) << 2));
	}
	state = s;
}

void HpfState::process(std::span<StereoSample> buffer, Hpf position) {
	if (!active_) {
		cur_ = Filter{position, 0, 0};
		fade_ = 0;
		active_ = true;
	}
	else if (position != cur_.position) {
		prev_ = cur_;
		cur_ = Filter{position, 0, 0};
		fade_ = kFadeSamples;
	}

	// While a switch crossfades, what the old position makes of the first samples
	StereoSample old[kFadeSamples];
	const int32_t fading = std::min<int32_t>(fade_, buffer.size());
	if (fading > 0) {
		std::copy_n(buffer.begin(), fading, old);
		run(&old[0].l, fading, prev_.position, prev_.l);
		run(&old[0].r, fading, prev_.position, prev_.r);
	}
	run(&buffer[0].l, buffer.size(), cur_.position, cur_.l);
	run(&buffer[0].r, buffer.size(), cur_.position, cur_.r);
	for (int32_t i = 0; i < fading; i++) {
		const int32_t t = fade_-- * (INT32_MAX / kFadeSamples);
		StereoSample& s = buffer[i];
		s.l = ((s.l >> 2) + (multiply_32x32_rshift32((old[i].l >> 2) - (s.l >> 2), t) << 1)) << 2;
		s.r = ((s.r >> 2) + (multiply_32x32_rshift32((old[i].r >> 2) - (s.r >> 2), t) << 1)) << 2;
	}
}

} // namespace deluge::dsp::drum_synth::bruno106
