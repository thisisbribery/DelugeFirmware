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
 * This is a modified version: the input pair's tanh and four TPT one-pole stages at 1x (CA-72 runs them at 8x), the
 * loop solved by one Newton step from the last sample's answer, in whole numbers; the Deluge's cutoff, resonance and
 * drive. Not affiliated with or endorsed by Idle Foundry or Moog Music.
 */

#pragma once

#include "dsp/filter/filter.h"
#include "util/fixedpoint.h"

namespace deluge::dsp::filter {

/// The ladder. Its cutoff is where it rings; emphasis past about 37 of 50 rings it, the bass falling as it rises, as
/// the instrument's does. Morph is drive, up to 24 dB into the input pair. A BROOG voice's FILTER MOD comes in a
/// sample at a time (see drum_synth::broog::FilterFm). A full sawtooth at VOLUME 10 is 2^27.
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
	/// Whether setConfig() with these same settings again would change nothing, frequency being the cutoff it was given
	[[nodiscard]] bool settled(q31_t frequency) const { return !jump_ && frequency == lastFrequency_; }
	void resetFilter() {
		l = {};
		r = {};
		primed_ = false;
		cached_ = false;
	}

	/// One channel's ladder. All of it runs offset by the input pair's output at rest (see rest_), so the loop has one
	/// constant to add instead of two. Between buffers the stages are a sample behind the pair.
	struct State {
		q31_t s[4]; ///< The stages' integrators, 1 = 2^28
		q31_t u;    ///< The input pair's last output, 1 = 2^28: where the next sample's Newton step starts
	};
	/// What a run of samples needs that moves with the cutoff. The pair's next input is a sum of the integrators as
	/// they stood before this sample and of the pair's output for it, so it never waits for the stages: they run
	/// alongside the next sample. Two to a word, the first in the bottom half.
	struct Coefs {
		uint32_t c01, c23; ///< Each integrator's share of the pair's next input, 1 = 2^11
		uint32_t qStep;    ///< The pair's output's share, and the Newton step, 1 / (1 + k g^4), 1 = 2^14
		q31_t g;           ///< A stage's gain, 1 = 2^31
		q31_t bias;        ///< The constant in the pair's input, 1 = 2^23
	};

private:
	/// The coefficients for a ladder corner of w = pi f / fs, with the resonance as it is
	void corner(float w);
	/// The ladder's corner, pi f / fs, before FILTER MOD
	[[nodiscard]] float ladderCorner() const;
	/// The resting output, to take off
	[[nodiscard]] q31_t outOffset() const;
	/// Move the channels to a new limit for the input pair
	void retop(float top);
	/// Ready the coefficients for a buffer, FILTER MOD's included if it's slow. Back come its octaves, one a sample, if
	/// it's at audio rate, or null.
	const float* prepare(int32_t numSamples);
	/// The same when there's something to work out
	const float* prepareMoved(int32_t numSamples);
	template <int32_t kChannels>
	void filter(q31_t* sample, int32_t n);
	/// The same with a corner a sample, kick being the hiss
	template <int32_t kChannels>
	void filterSwept(q31_t* sample, int32_t n, const float* octaves, q31_t kick);
	/// One channel through the ladder in place, its samples kStride apart
	/// before: the last buffer's coefficients, if they've moved
	template <int32_t kStride>
	void run(q31_t* sample, int32_t n, State& state, const Coefs* before, q31_t kick) const;
	void runSwept(q31_t* const* at, int32_t channels, int32_t n, const float* octaves);
	/// The voice FEEDBACK round the ladder, a loop for each channel (up to 128 samples)
	template <int32_t kChannels>
	void feedback(q31_t* sample, int32_t n, int32_t stride, FeedbackChannel* const* fb, q31_t gain);
	[[nodiscard]] q31_t hiss();

	State l{};
	State r{};
	Coefs now_{};                  ///< This buffer's coefficients
	float k_ = 0.f;                ///< The loop gain
	float top_ = 1.f;              ///< The input pair's limit (DRIVE and the ring's lift)
	float invTop_ = 1.f;           ///< 1 over that
	q31_t rest_ = 0;               ///< The input pair's output with nothing going in, against its limit, 1 = 2^28
	float driveTop_ = 1.f;         ///< DRIVE's share of top_
	float driveIn_ = 0.f;          ///< The input's gain, before 1 / top_
	float driveOut_ = 0.f;         ///< The output's, before the passband and top_
	q31_t in_ = 0;                 ///< The input's gain
	q31_t out_ = 0;                ///< The output's
	uint32_t seed_ = 0x6869'7373u; ///< The mixer's hiss, which the ring starts from
	q31_t lastFrequency_ = 0, lastResonance_ = 0, lastMorph_ = 0;
	q31_t lawFrequency_ = 0;    ///< The cutoff the laws were last read at
	float cornerPerRing_ = 0.f; ///< The ladder's corner there against the ring's pitch, as pi f / fs from 2^31 = 1.44
	uint8_t since_ = 0;         ///< Samples filtered since the cutoff was last taken up
	bool cached_ : 1 = false;   ///< The settings have been worked out
	bool primed_ : 1 = false;   ///< now_ has been used
	bool jump_ : 1 = false;     ///< The cutoff has moved a long way at once
	bool dirty_ : 1 = false;    ///< now_ is yet to be worked out
	bool wide_ : 1 = false;     ///< FILTER MOD last took the corner past a quarter of the sample rate
};

} // namespace deluge::dsp::filter
