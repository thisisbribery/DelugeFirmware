/*
 * BRUNO106 filter, built to cost what the Deluge's own 24 dB ladder does.
 *
 * Voicing from Ultramaster KR-106, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The filter of bruno106.h (four OTA poles, the BA662's soft clipped feedback with a share of the input in it) in whole
 * numbers: the same cutoff, resonance curve, passband and drive. The clipper is a cubic whose gain is worked out from
 * the sample before, so the loop waits on one multiply instead of a divide, and there is no thermal noise per sample.
 *
 * FilterMode::BRASH101 runs the same poles with the SH-101's resonance loop, as in bruno106.h: only the fed back output
 * passes its clipper, which bites harder, and part of the passband comes back at the output. Not affiliated with or
 * endorsed by Roland.
 */

#pragma once

#include "dsp/filter/bruno106_core.h"
#include "dsp/filter/filter.h"
#include "util/fixedpoint.h"

namespace deluge::dsp::filter {

class Bruno106FastFilter : public Filter<Bruno106FastFilter> {
public:
	Bruno106FastFilter() = default;
	q31_t setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain);
	void doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement);
	void doFilterStereo(q31_t* startSample, q31_t* endSample);
	void doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
	                      q31_t gain);
	void doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL, FeedbackChannel& fbR,
	                            q31_t gain);
	/// Whether setConfig() with these same settings again would change nothing, frequency being the cutoff it was given
	[[nodiscard]] bool settled(q31_t frequency) const { return cached_ && !moving_ && frequency == lastFrequency_; }
	void resetFilter() {
		l = {};
		r = {};
		primed_ = false;
		cached_ = false;
	}

	/// One channel: the four integrators (KR-106's units, 1 = 2^27) and how hard the last sample clipped
	struct State {
		q31_t s0, s1, s2, s3;
		q31_t squash;
		q31_t square; ///< The last sample's share of that
	};
	/// What a run of samples needs. The first eight are worked out together, in floats, then converted.
	struct Coefs {
		q31_t g;              ///< Each pole's gain, g / (1 + g)
		q31_t c0, c1, c2, c3; ///< The integrators' shares of the fed back output, in the clipper's units
		q31_t inClip;         ///< The input's, in the same
		q31_t inMain;         ///< The input's share of what goes into the first pole
		q31_t feedback;       ///< and the clipper's
		q31_t squash;         ///< How much of that a sample at the clipper's knee takes off
	};

private:
	/// Run the filter over n samples of a channel
	template <bool kSh101>
	void run(q31_t* sample, int32_t n, int32_t increment, State& state) const;

	State l;
	State r;
	Coefs now_;    ///< This buffer's coefficients
	Coefs before_; ///< The last one's
	q31_t outGain_;
	int32_t since_; ///< Samples filtered since now_ was worked out
	bool primed_;   ///< before_ holds a cutoff
	bool moving_;   ///< now_ and before_ differ
	bool cached_;
	bool sh101_; ///< Running as BRASH101
	q31_t lastFrequency_, lastResonance_, lastMorph_;
	bruno106::ResCache res_; ///< For lastResonance_
	float inGain_;           ///< For lastMorph_
	float dryGain_;          ///< The same: outGain_ before BRASH101's makeup
};

} // namespace deluge::dsp::filter
