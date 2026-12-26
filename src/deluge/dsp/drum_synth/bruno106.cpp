/*
 * BRUNO106: the DCO voice of Ultramaster KR-106 as a Deluge synth engine.
 *
 * Portions Copyright (C) 2026 Karl LaRocca (Ultramaster KR-106, kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * From KR106Oscillators.h (Oscillators::Process, PolyBLEP), KR106Voice.h (levels, sliders, DC blocker, variance) and
 * KR106Noise.h (noise band limits). Not affiliated with or endorsed by Roland.
 */

#include "dsp/drum_synth/bruno106.h"
#include <algorithm>
#include <cmath>

namespace deluge::dsp::drum_synth::bruno106 {

namespace {

// Juno-106 levels at the mix, a saw being 0.6 (KR106Oscillators.h). Everything is scaled so the saw lands at 1.
constexpr float kNorm = 1.f / 0.6f;
constexpr float kSubAmp = 0.75f * kNorm;
constexpr float kNoiseAmp = 1.2f * kNorm;

/// A slider through an 11 point table, as KR-106's
float table11(const float (&t)[11], float x) {
	const float idx = std::clamp(x, 0.f, 1.f) * 10.f;
	const int32_t i = std::min<int32_t>(static_cast<int32_t>(idx), 9);
	return t[i] + (idx - static_cast<float>(i)) * (t[i + 1] - t[i]);
}

} // namespace

float subLevel(float slider) {
	// Juno-106 sub slider, measured (dcoSubLevel_j106); off below the first step, as the slider's bottom is silent
	static constexpr float kTable[11] = {0.f,      0.01251f, 0.10875f, 0.22125f, 0.33576f, 0.45206f,
	                                     0.55750f, 0.67178f, 0.78447f, 0.91132f, 1.f};
	return table11(kTable, slider) * kSubAmp;
}

float noiseLevel(float slider) {
	// Juno-106 noise slider (dcoNoiseLevel_j106): a soft knee turning on just above the bottom
	if (slider <= 0.f) {
		return 0.f;
	}
	constexpr float kA = 1.0632f;
	constexpr float kB = 0.0146f;
	constexpr float kC = 0.0594f;
	const float d = slider - kC;
	return kA * (sqrtf(d * d + kB * kB) + d) * 0.5f * kNoiseAmp;
}

} // namespace deluge::dsp::drum_synth::bruno106
