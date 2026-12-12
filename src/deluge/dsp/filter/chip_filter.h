/*
 * CHIP filter: the multimode filter of an early 1980s home computer sound chip, in the Deluge's LPF list.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Its behaviour follows what reSID (Dag Lem, GPL-2.0-or-later) documents of the chip's filter: a two integrator state
 * variable loop of op-amps, 12 dB an octave, low, band and high pass outputs that can be summed (low + high being the
 * notch), a cutoff that won't open past about 12 kHz, and integrators that distort when pushed, which is most of its
 * grit. No code is taken from reSID. Not affiliated with or endorsed by the chip's makers.
 */

#pragma once

#include "dsp/filter/filter.h"
#include "util/fixedpoint.h"

namespace deluge::dsp::filter {

/// The chip's filter. MORPH is its mode, swept: low pass, band pass, high pass, then low + high (the notch), each
/// fading into the next as the chip's mode bits combine them. RESONANCE runs from flat to a squeal. Its op-amps
/// saturate (the summing stage, then the band integrator), so loud input and a hot ring go gritty, not clean.
/// Runs in float, a full sawtooth at VOLUME 10 being 2^27 = 1.
class ChipFilter : public Filter<ChipFilter> {
public:
	ChipFilter() = default;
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
		primed_ = false;
		cached_ = false;
	}

	/// One channel's two integrators
	struct State {
		float s1; ///< Band
		float s2; ///< Low
	};
	/// The coefficients, stepping across a buffer
	struct Coefs {
		float g;          ///< tan(pi fc / fs)
		float k;          ///< 1 / Q
		float h;          ///< 1 / (1 + k g + g^2)
		float lp, bp, hp; ///< The mode's mix of the three outputs
	};

private:
	[[nodiscard]] Coefs stepFor(int32_t numSamples) const;
	[[gnu::always_inline]] static inline float tick(float x, State& s, const Coefs& c);

	State l{};
	State r{};
	Coefs from_{}; ///< Where the last buffer ended
	Coefs to_{};   ///< Where this one ends
	bool primed_ = false;
	bool cached_ = false;
	q31_t lastFrequency_ = 0, lastResonance_ = 0, lastMorph_ = 0;
};

} // namespace deluge::dsp::filter
