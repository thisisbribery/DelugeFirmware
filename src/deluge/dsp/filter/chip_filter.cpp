/*
 * CHIP filter: the multimode filter of an early 1980s home computer sound chip.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * See chip_filter.h. Behaviour after reSID's notes on the chip (Dag Lem, GPL-2.0-or-later); no code from it.
 * Not affiliated with or endorsed by the chip's makers.
 */

#include "dsp/filter/chip_filter.h"
#include "definitions.h"
#include "util/functions.h"
#include <algorithm>
#include <cmath>

namespace deluge::dsp::filter {

namespace {
constexpr float kIn = 1.f / 134217728.f;           ///< q31 to the filter's units: a full sawtooth (2^27) is 1
constexpr float kOut = 134217728.f / 2147483648.f; ///< Back, as q31_from_float takes it
/// The chip's cutoff tops out near 12 kHz and never quite shuts: tan(pi f / fs) at 12 kHz and at 30 Hz
constexpr float kMaxG = 1.2346f;
constexpr float kMinG = 0.002137f;
/// The op-amps: where they start to bend. The band integrator holds the resonance, so it goes first; the summing
/// stage before them bends on loud input and a hot ring, the chip's grit
constexpr float kBandLimit = 4.f;
constexpr float kLowLimit = 8.f;
constexpr float kSumLimit = 2.f;

/// A soft limit to about +-limit: x for small x, bending over like the op-amps (a tanh Pade, clamped to its range)
[[gnu::always_inline]] inline float bend(float x, float limit) {
	const float t = std::clamp(x * (1.f / limit), -3.f, 3.f);
	const float t2 = t * t;
	return limit * t * (27.f + t2) / (27.f + 9.f * t2);
}
} // namespace

PLACE_SDRAM_TEXT q31_t ChipFilter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph,
                                             q31_t filterGain) {
	(void)mode;
	if (cached_ && frequency == lastFrequency_ && resonance == lastResonance_ && morph == lastMorph_) {
		from_ = to_;
		return filterGain;
	}
	cached_ = true;
	lastFrequency_ = frequency;
	lastResonance_ = resonance;
	lastMorph_ = morph;

	// The Deluge's cutoff curve, as tan(pi fc / fs) (1 = 2^28), in the chip's range
	const int32_t tanInt = instantTan(lshiftAndSaturate<5>(frequency));
	const float g = std::clamp(static_cast<float>(tanInt) * (1.f / 268435456.f), kMinG, kMaxG);

	// RESONANCE: Q from 0.6 (flat, the chip at 0) to about 13, a squeal the op-amps cap (+19 dB at the cutoff)
	const float res = static_cast<float>(std::clamp<q31_t>(resonance, 0, 536870912)) * (1.f / 536870912.f);
	const float q = 0.6f * exp2f(res * res * 4.5f);
	const float k = 1.f / q;

	// MORPH (0 to 1): the mode, low > band > high > low + high, each fading into the next
	const float m = static_cast<float>(std::clamp<q31_t>(morph, 0, 2147483647)) * (1.f / 2147483648.f) * 3.f;
	float lp = 0.f, bp = 0.f, hp = 0.f;
	if (m < 1.f) {
		lp = 1.f - m;
		bp = m;
	}
	else if (m < 2.f) {
		bp = 2.f - m;
		hp = m - 1.f;
	}
	else {
		hp = 1.f;
		lp = m - 2.f;
	}
	// The band output, part way to its peak's level (sqrt k): it rises with resonance, but not by all of Q
	bp *= sqrtf(k);

	to_ = {g, k, 1.f / (1.f + k * g + g * g), lp, bp, hp};
	if (!primed_) {
		from_ = to_;
		primed_ = true;
	}
	return filterGain;
}

ChipFilter::Coefs ChipFilter::stepFor(int32_t numSamples) const {
	const float inv = 1.f / static_cast<float>(numSamples);
	return {(to_.g - from_.g) * inv,   (to_.k - from_.k) * inv,   (to_.h - from_.h) * inv,
	        (to_.lp - from_.lp) * inv, (to_.bp - from_.bp) * inv, (to_.hp - from_.hp) * inv};
}

[[gnu::always_inline]] inline void ramp(ChipFilter::Coefs& c, const ChipFilter::Coefs& d) {
	c.g += d.g;
	c.k += d.k;
	c.h += d.h;
	c.lp += d.lp;
	c.bp += d.bp;
	c.hp += d.hp;
}

/// One sample of the state variable loop (trapezoidal integrators), the integrators bending as they fill
[[gnu::always_inline]] inline float ChipFilter::tick(float x, State& s, const Coefs& c) {
	const float hp = bend((x - (c.k + c.g) * s.s1 - s.s2) * c.h, kSumLimit);
	const float v1 = c.g * hp;
	const float bp = v1 + s.s1;
	s.s1 = bend(bp + v1, kBandLimit);
	const float v2 = c.g * bp;
	const float lp = v2 + s.s2;
	s.s2 = bend(lp + v2, kLowLimit);
	return c.lp * lp + c.bp * bp + c.hp * hp;
}

void ChipFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	const int32_t n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	if (n <= 0) {
		return;
	}
	const Coefs d = stepFor(n);
	Coefs c = from_;
	State st = l;
	for (q31_t* s = startSample; s < endSample; s += sampleIncrement) {
		ramp(c, d);
		*s = q31_from_float(tick(static_cast<float>(*s) * kIn, st, c) * kOut);
	}
	l = st;
	from_ = to_;
}

void ChipFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	const int32_t n = static_cast<int32_t>((endSample - startSample) >> 1);
	if (n <= 0) {
		return;
	}
	const Coefs d = stepFor(n);
	Coefs c = from_;
	State sl = l;
	State sr = r;
	for (q31_t* s = startSample; s < endSample; s += 2) {
		ramp(c, d);
		s[0] = q31_from_float(tick(static_cast<float>(s[0]) * kIn, sl, c) * kOut);
		s[1] = q31_from_float(tick(static_cast<float>(s[1]) * kIn, sr, c) * kOut);
	}
	l = sl;
	r = sr;
	from_ = to_;
}

PLACE_SDRAM_TEXT void ChipFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement,
                                                   FeedbackChannel& fb, q31_t gain) {
	const int32_t n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	if (n <= 0) {
		return;
	}
	const Coefs d = stepFor(n);
	Coefs c = from_;
	State st = l;
	feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) {
		ramp(c, d);
		return q31_from_float(tick(static_cast<float>(in) * kIn, st, c) * kOut);
	});
	l = st;
	from_ = to_;
}

PLACE_SDRAM_TEXT void ChipFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                                         FeedbackChannel& fbR, q31_t gain) {
	const int32_t n = static_cast<int32_t>((endSample - startSample) >> 1);
	if (n <= 0) {
		return;
	}
	const Coefs d = stepFor(n);
	Coefs c = from_;
	State sl = l;
	State sr = r;
	feedbackLoopStereo(
	    startSample, endSample, fbL, fbR, gain,
	    [&](q31_t in) {
		    ramp(c, d); // left runs first on each sample, right uses the same coefficients
		    return q31_from_float(tick(static_cast<float>(in) * kIn, sl, c) * kOut);
	    },
	    [&](q31_t in) { return q31_from_float(tick(static_cast<float>(in) * kIn, sr, c) * kOut); });
	l = sl;
	r = sr;
	from_ = to_;
}

} // namespace deluge::dsp::filter
