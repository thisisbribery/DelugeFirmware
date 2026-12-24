/*
 * BROPHET filter: the "old" filter of Pro-54, Cmajor's port of Native Instruments' Pro-53.
 *
 * Portions Copyright (C) 2024 Cmajor Software Ltd (Pro-54, GPL-3.0), originally Native Instruments' Pro-53.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/filter/brophet.h"
#include "dsp/drum_synth/per_sample.h"
#include "dsp/fast_math16.h"
#include "util/functions.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>

namespace deluge::dsp::filter {

using namespace deluge::dsp::fast;

namespace {
using Fixed = BrophetFilter::Fixed;
using State = BrophetFilter::State;

/// While the cutoff moves it steps this often, as a shift
constexpr int32_t kRunShift = 3;

/// The DC blocker: about 0.8 Hz, as Pro-54 (pitchToFreq(-40) * 2 pi / 44100), 1 = 2^32
constexpr q31_t kDcCoef = 497614;

/// The drive's clipper (tanh-like: u (27 + u^2) / (27 + 9 u^2), which reaches 1 at u = 3) from 0 to 3, 1 = 2^30
constexpr int32_t kCurveBits = 7;
constexpr std::array<int32_t, (1 << kCurveBits) + 2> kCurve = [] {
	std::array<int32_t, (1 << kCurveBits) + 2> t{};
	for (int32_t i = 0; i <= (1 << kCurveBits); i++) {
		const double u = 3.0 * i / (1 << kCurveBits);
		t[i] = static_cast<int32_t>(u * (27.0 + u * u) / (27.0 + 9.0 * u * u) * 1073741823.0);
	}
	t[(1 << kCurveBits) + 1] = t[1 << kCurveBits];
	return t;
}();

/// x, 2^31 being where the curve ends
[[gnu::always_inline]] inline q31_t driveCurve(q31_t x) {
	const int32_t sign = x >> 31;
	const uint32_t a = static_cast<uint32_t>(x ^ sign);
	const uint32_t i = a >> (31 - kCurveBits);
	const int32_t part = static_cast<int32_t>((a << (kCurveBits + 1)) >> 1); // 1 = 2^31
	const int32_t y = kCurve[i] + (multiply_32x32_rshift32(kCurve[i + 1] - kCurve[i], part) << 1);
	return (y ^ sign) - sign;
}

constexpr uint32_t kSat = static_cast<uint32_t>(0.13335f * 65536.f * 2.f); // 1 = 2^17

/// How the integrators take their frequency: below a half (cutoffs to 3.5 kHz) in one instruction
enum class Range { LOW, FULL };

/// What each sample does, on local copies the compiler can keep in registers
template <bool kDrive, Range kRange>
struct Kernel {
	State s;
	q31_t f; ///< 1 = 2^32 in the low range, 2^30 in the full
	const uint32_t damping;
	const Fixed& k;

	[[gnu::always_inline]] Kernel(const State& state, q31_t frequency, const Fixed& fixed)
	    : s(state), f(kRange == Range::LOW ? frequency << 2 : frequency), damping(fixed.damping), k(fixed) {}

	/// a + x f
	[[gnu::always_inline]] q31_t integrate(q31_t a, q31_t x) const {
		return (kRange == Range::LOW) ? multiply_accumulate_32x32_rshift32_rounded(a, x, f)
		                              : a + (multiply_32x32_rshift32_rounded(x, f) << 2);
	}

	[[gnu::always_inline]] static uint32_t bracketFor(q31_t y) {
		return kSat - (static_cast<uint32_t>(mulLow(std::abs(y), kSat)) >> 10);
	}

	/// One sample in, the output back
	[[gnu::always_inline]] q31_t step(q31_t sample) {
		q31_t in;
		if constexpr (kDrive) {
			const q31_t hot = lshiftAndSaturate<7>(multiply_32x32_rshift32_rounded(sample, k.driveGain));
			in = signed_saturate<27>(multiply_accumulate_32x32_rshift32_rounded(
			    multiply_32x32_rshift32_rounded(sample, k.clean), driveCurve(hot), k.wet));
		}
		else {
			in = signed_saturate<27>(sample >> 4);
		}
		// Pro-54's two stages, step by step
		q31_t hpf = (in - (s.lpf + (mulLow(s.bpf, damping) << 2))) - (s.sat >> 1);
		s.bpf = integrate(s.bpf, hpf);
		s.lpf = integrate(s.lpf, s.bpf);
		hpf = (mulLow(s.lpf - s.nbpf, damping) << 2) - s.nlpf;
		s.nbpf = integrate(s.nbpf, hpf);
		s.nlpf = integrate(s.nlpf, s.nbpf);
		// Soft clipper on the fed back output: a parabola up to 4, flat beyond. y (1 - |y| / 8) x 0.13335
		const q31_t y = signed_saturate<26>(s.nlpf);
		s.sat = mulLow(y, bracketFor(y));
		const q31_t out = s.nlpf - s.dc;
		s.dc = multiply_accumulate_32x32_rshift32_rounded(s.dc, out, kDcCoef);
		return lshiftAndSaturate<5>(mulHigh(out, damping));
	}
};
} // namespace

q31_t BrophetFilter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain) {
	(void)mode;
	const bool resMoved = !cached_ || resonance != lastResonance_;
	const bool morphMoved = !cached_ || morph != lastMorph_;
	fBefore_ = f_;
	if (resMoved || morphMoved) {
		cached_ = true;
		lastResonance_ = resonance;
		lastMorph_ = morph;
		// The resonance knob, 0 to 1 (the ladders' 0 to 2^29), through Pro-53's curve
		const float knob = std::clamp(static_cast<float>(resonance) * (1.f / 536870912.f), 0.f, 1.f);
		float res;
		if (knob < 0.25f) {
			res = 2.32f * knob;
		}
		else if (knob < 0.5f) {
			res = 0.52f * knob + 0.45f;
		}
		else if (knob < 0.75f) {
			res = 0.92f * knob + 0.25f;
		}
		else {
			res = 0.036f * knob + 0.913f;
		}
		fmax_ = static_cast<q31_t>((0.7352f + 0.2930f * res * (1.3075f + res)) * 134217728.f);
		// Pro-53 raises the cutoff 4.5 semitones with the resonance knob
		bend_ = static_cast<q31_t>(exp2f(0.375f * knob) * (0.9167325f * 3.1415927f * 268435456.f));

		// Drive (the morph knob, 0 to 1): up to 30 dB into a soft clipper before the filter. The clipper's ceiling
		// rises from a loud oscillator to four times that, so at the top the filter's own fed back clipper is pushed
		// hard too. The output comes down by the ceiling and a bit more: a saw driven to full lands about 4 dB above a
		// clean one. With no resonance and no drive the passband gain is 2 / (1 + 2 x 0.13335): brought back to 1.
		const float drive = std::clamp(static_cast<float>(morph) * (1.f / 2147483648.f), 0.f, 1.f);
		const float ceiling = 1.f + 3.f * drive;
		const float out = (1.f + 2.f * 0.13335f) * (1.f - 0.3f * drive) / ceiling;
		const float damping = 2.f - 2.f * res;
		fixed_.damping = static_cast<uint32_t>(static_cast<int32_t>(damping * 16383.f + 0.5f))
		                 | (static_cast<uint32_t>(static_cast<int32_t>(out * 16384.f + 0.5f)) << 16);
		fixed_.drive = drive > 0.f;
		if (fixed_.drive) {
			// In: a sample's 2^27 is the clipper's 1, and 3 ceilings where its curve ends (2^31)
			const float driveGain = exp2f(5.f * drive);
			const float wet = std::min(drive * 8.f, 1.f);
			const float into = driveGain * (16.f / 3.f) / ceiling; // 5.3 to 43
			fixed_.driveGain = static_cast<q31_t>(into * (4294967296.f / 128.f));
			fixed_.clean = static_cast<q31_t>((1.f - wet) * driveGain * 0.0625f * 4294967296.f);
			fixed_.wet = static_cast<q31_t>(wet * ceiling * (8388608.f * 4.f));
		}
	}

	// The Deluge's ladders take their cutoff through a table of tan(0.9167 pi / 2 x), which makes its angle a straight
	// share of the cutoff. Pro-54 works in 2 pi fc / fs, twice that angle: no table.
	f_ = std::min(multiply_32x32_rshift32_rounded(lshiftAndSaturate<5>(std::max<q31_t>(frequency, 0)), bend_), fmax_)
	     << 3;
	// Both ends within what this resonance is stable at
	fBefore_ = primed_ ? std::min(fBefore_, fmax_ << 3) : f_;
	primed_ = true;
	return filterGain;
}

template <bool kDrive>
void BrophetFilter::run(q31_t* sample, int32_t n, int32_t increment, State& state) const {
	const int32_t steps = (f_ == fBefore_) ? 1 : (n + (1 << kRunShift) - 1) >> kRunShift;
	const int32_t length = (steps == 1) ? n : (1 << kRunShift);
	const q31_t step = (steps == 1) ? f_ - fBefore_ : drum_synth::rampStep(fBefore_, f_, steps);
	auto go = [&]<Range kRange>() __attribute__((always_inline)) {
		// Each run plays at the middle of its way
		Kernel<kDrive, kRange> kernel(state, fBefore_ + (step >> 1), fixed_);
		while (true) {
			int32_t left = std::min(length, n);
			n -= left;
			do {
				*sample = kernel.step(*sample);
				sample += increment;
			} while (--left > 0);
			if (n <= 0) {
				break;
			}
			kernel.f += (kRange == Range::LOW) ? step << 2 : step;
		}
		state = kernel.s;
	};
	(std::max(f_, fBefore_) < (1 << 29) - 64) ? go.template operator()<Range::LOW>()
	                                          : go.template operator()<Range::FULL>();
}

void BrophetFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	// 1 or 2 apart: no divide
	const auto n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) >> (sampleIncrement >> 1));
	fixed_.drive ? run<true>(startSample, n, sampleIncrement, l) : run<false>(startSample, n, sampleIncrement, l);
}

void BrophetFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	const auto n = static_cast<int32_t>((endSample - startSample) >> 1);
	if (fixed_.drive) {
		run<true>(startSample, n, 2, l);
		run<true>(startSample + 1, n, 2, r);
		return;
	}
	run<false>(startSample, n, 2, l);
	run<false>(startSample + 1, n, 2, r);
}

void BrophetFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
                                     q31_t gain) {
	auto go = [&]<bool kDrive>() {
		Kernel<kDrive, Range::FULL> kernel(l, f_, fixed_);
		feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) { return kernel.step(in); });
		l = kernel.s;
	};
	fixed_.drive ? go.template operator()<true>() : go.template operator()<false>();
}

void BrophetFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                           FeedbackChannel& fbR, q31_t gain) {
	auto go = [&]<bool kDrive>() {
		Kernel<kDrive, Range::FULL> left(l, f_, fixed_);
		Kernel<kDrive, Range::FULL> right(r, f_, fixed_);
		feedbackLoopStereo(
		    startSample, endSample, fbL, fbR, gain, [&](q31_t in) { return left.step(in); },
		    [&](q31_t in) { return right.step(in); });
		l = left.s;
		r = right.s;
	};
	fixed_.drive ? go.template operator()<true>() : go.template operator()<false>();
}

} // namespace deluge::dsp::filter
