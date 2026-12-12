/*
 * BROOG filter: the transistor ladder of a 1970s three oscillator monosynth, after Idle Foundry's CA-72, in the
 * Deluge's LPF list.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later): the input pair and its bias, the emphasis
 * law, the corner, the passband and the ring's level, from its light voice (crates/ca72/src/light.rs), fitted there to
 * its circuit model of the instrument.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: four TPT one-pole stages with the input pair's tanh around them, at 1x (CA-72 runs it
 * at 8x), the loop solved by one Newton step from the last sample's answer; the Deluge's cutoff, resonance and drive.
 * Not affiliated with or endorsed by Idle Foundry or Moog Music.
 */

#pragma once

#include "dsp/filter/filter.h"
#include "util/fixedpoint.h"

namespace deluge::dsp::filter {

/// The ladder. Its cutoff is where it rings; emphasis past about 37 of 50 rings it, the bass falling as it rises, as
/// the instrument's does. Morph is drive, up to 24 dB into the input pair. A BROOG voice's FILTER MOD comes in a
/// sample at a time (see drum_synth::broog::FilterFm). Runs in float, a full sawtooth at VOLUME 10 being 2^27.
class BroogFilter : public Filter<BroogFilter> {
public:
	BroogFilter() = default;
	q31_t setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain);
	void doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement);
	void doFilterStereo(q31_t* startSample, q31_t* endSample);
	void doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
	                      q31_t gain);
	void doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL, FeedbackChannel& fbR,
	                            q31_t gain);
	void resetFilter() {
		l = {};
		r = {};
		seed_ = 0x6869'7373u;
		primed_ = false;
		cached_ = false;
	}

	/// One channel's ladder
	struct State {
		float s[4];
		float u; ///< The input pair's last output: where the next sample's Newton step starts
	};
	/// The coefficients, stepping across a buffer
	struct Coefs {
		float g, k, inv; ///< Stage gain, loop gain, the Newton step's 1 / (1 + k g^4)
	};

	struct Run; ///< A buffer's ramps and gains

private:
	[[nodiscard]] Run runFor(int32_t numSamples);
	void done();
	// TEST ONLY: removed at release. The v1.63 mono loop, for the bench's A/B (cpu_meter::kVarOldBroog)
	void doFilterV163(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement);

	State l{};
	State r{};
	Coefs from_{};                                    ///< Where the last buffer ended
	Coefs to_{};                                      ///< Where this one ends
	float w_ = 0.f;                                   ///< This buffer's ladder corner, pi f / fs, for FILTER MOD
	float top_ = 1.f, invTop_ = 1.f, restBias_ = 0.f; ///< The input pair's limit (DRIVE and the ring's lift)
	float inGain_ = 0.f;                              ///< q31 to the pair's units, with DRIVE
	float outGain_ = 0.f; ///< Back to q31 (as q31_from_float takes it), the passband at no emphasis brought to 1
	uint32_t seed_ = 0x6869'7373u; ///< The mixer's hiss, which the ring starts from
	bool primed_ = false;
	bool cached_ = false;
	q31_t lastFrequency_ = 0, lastResonance_ = 0, lastMorph_ = 0;
};

} // namespace deluge::dsp::filter
