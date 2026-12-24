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
/// Runs in whole numbers, a full sawtooth at VOLUME 10 being 2^27 = 1. The op-amps' curve is a polynomial (within
/// half a dB of the tanh it stands for), so no sample waits on a divide.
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
		q31_t s1; ///< Band, 1 = 2^30 / 6
		q31_t s2; ///< Low, 1 = 2^30 / 24
	};
	/// What a run of samples needs. h is 1 / (1 + k g + g^2), k being 1 / Q
	struct Coefs {
		q31_t g;            ///< tan(pi fc / fs), 1 = 2^30
		int32_t in;         ///< h, for the input
		int32_t s2;         ///< h, for the low integrator
		int32_t s1;         ///< (k + g) h, for the band one
		int32_t lp, bp, hp; ///< The mode's mix of the three outputs
	};

private:
	/// Run the filter over n samples of a channel
	void run(q31_t* sample, int32_t n, int32_t increment, State& state) const;

	State l{};
	State r{};
	Coefs now_{};    ///< This buffer's coefficients
	Coefs before_{}; ///< The last one's
	float k_ = 1.f;  ///< For lastResonance_
	float bandGain_ = 1.f;
	int32_t since_ = 0;   ///< Samples filtered since now_ was worked out
	bool primed_ = false; ///< before_ holds a cutoff
	bool moving_ = false; ///< now_ and before_ differ
	bool cached_ = false;
	bool lowOnly_ = true; ///< The mode is the low pass alone
	q31_t lastFrequency_ = 0, lastResonance_ = 0, lastMorph_ = 0;
};

} // namespace deluge::dsp::filter
