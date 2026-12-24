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
#include "dsp/fast_math16.h"
#include "util/functions.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

using namespace deluge::dsp::fast;

namespace deluge::dsp::filter {

namespace {
using Coefs = ChipFilter::Coefs;
using State = ChipFilter::State;

/// The chip's cutoff tops out near 12 kHz and never quite shuts: tan(pi f / fs) at 12 kHz and at 30 Hz
constexpr float kMaxG = 1.2346f;
constexpr float kMinG = 0.002137f;

// The op-amps bend at (a full sawtooth being 1) 4 in the band integrator, which holds the resonance and so goes first,
// 8 in the low one, and 2 in the summing stage before them: loud input and a hot ring, the chip's grit. The curve is
// the tanh Pade t (27 + t^2) / (27 + 9 t^2), t being x over the limit, held from t = 3 on, where it reaches the limit.
//
// Fixed point: 1 is 2^30 / 24 in the low integrator, four times that in the band one and eight in the summing stage, so
// that t = 3 is 2^31 in both of those (one saturating add, one ssat), and the input (2^27) is a third of itself.
//
// 1 - (27 + t^2) / (27 + 9 t^2) is w (a + w (b + w c)), w being (t / 3)^2: within 0.11 dB to t = 1.2, 0.44 dB above.
// The low integrator, which seldom gets to t = 1, goes without c and holds from t = 1.5: within 0.1 dB to there. It
// shares a, and its b shares a register with c: the loop has none to spare.
constexpr int32_t kBendA = static_cast<int32_t>(2.26295714f * 67108864.f);   // 1 = 2^26
constexpr int32_t kBendB = static_cast<int32_t>(-3.06179912f * 268435456.f); // 1 = 2^28
constexpr int32_t kBendC = static_cast<int32_t>(1.48186345f * 16384.f);
constexpr int32_t kBendLowB = static_cast<int32_t>(-2.844f * 1024.f);
constexpr uint32_t kBendCs = (static_cast<uint32_t>(kBendLowB) << 16) | static_cast<uint32_t>(kBendC);

/// Longest run on one set of coefficients while the cutoff moves, and how often they're worked out at most, as the
/// BRUNO106 filter's
constexpr int32_t kRun = 32;
constexpr int32_t kHold = 32;

/// What each sample does, on local copies the compiler can keep in registers
template <bool kLowOnly>
struct Kernel {
	State s;
	const q31_t g;
	const uint32_t in, s1s2; ///< The input's share of the summing stage, and the integrators'
	const uint32_t low, mix;

	[[gnu::always_inline]] Kernel(const Coefs& c, const State& state)
	    : s(state), g(c.g), in(c.in), s1s2(static_cast<uint32_t>(c.s1 & 0xFFFF) | (static_cast<uint32_t>(c.s2) << 16)),
	      low(c.lp), mix(static_cast<uint32_t>(c.bp & 0xFFFF) | (static_cast<uint32_t>(c.hp) << 16)) {}

	/// x bent, t = 3 being 2^31
	[[gnu::always_inline]] static q31_t bend(q31_t x) {
		const int32_t w = squareHigh(x); // 1 = 2^30
		const int32_t p = addMulHigh(kBendA, w, addMulLow(kBendB, w, kBendCs));
		return x - (mulHigh(mulHigh(x, w), p) << 8);
	}

	/// The low integrator's, held to t = 1.5, 2^29
	[[gnu::always_inline]] static q31_t bendLow(q31_t x) {
		const int32_t w = squareHigh(x) << 4; // 4 (t / 3)^2, 1 = 2^30
		return x - (mulHigh(mulHigh(x, w), addMulHigh(kBendA, w, kBendCs)) << 6);
	}

	/// One sample in, the output back: a trapezoidal state variable loop, the integrators bending as they fill
	[[gnu::always_inline]] q31_t step(q31_t sample) {
		const q31_t sum = addMulHigh(addMulLow(mulLow(sample, in), s.s1, s1s2), s.s2, s1s2);
		const q31_t hp = bend(signed_saturate<28>(sum) << 4);
		const q31_t v1 = multiply_32x32_rshift32_rounded(hp, g) << 1;
		const q31_t bp = v1 + s.s1;
		const q31_t lp = multiply_accumulate_32x32_rshift32_rounded(s.s2, bp, g);
		s.s1 = bend(add_saturate(bp, v1));
		s.s2 = bendLow(signed_saturate<30>(2 * lp - s.s2));
		if constexpr (kLowOnly) {
			return add_saturate(add_saturate(lp, lp), lp);
		}
		return lshiftAndSaturate<3>(mulLow(lp, low) + mulLow(bp, mix) + mulHigh(hp, mix));
	}
};

/// The coefficients part way from one buffer's to the next: part j of 2^shift
Coefs between(const Coefs& a, const Coefs& b, int32_t j, int32_t shift) {
	auto mid = [&](int32_t from, int32_t to) { return from + (((to - from) >> shift) * j); };
	auto mid16 = [&](int32_t from, int32_t to) { return from + (((to - from) * j) >> shift); };
	return {mid(a.g, b.g),     mid16(a.in, b.in), mid16(a.s2, b.s2), mid16(a.s1, b.s1),
	        mid16(a.lp, b.lp), mid16(a.bp, b.bp), mid16(a.hp, b.hp)};
}

/// Runs a buffer of n samples is split into while the cutoff moves: 1, 2 or 4 (as a shift)
[[gnu::always_inline]] inline int32_t runShift(int32_t n) {
	return (n <= kRun) ? 0 : (n <= 2 * kRun) ? 1 : 2;
}
} // namespace

q31_t ChipFilter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain) {
	(void)mode;
	const bool resMoved = !cached_ || resonance != lastResonance_;
	const bool morphMoved = !cached_ || morph != lastMorph_;
	before_ = now_;
	moving_ = false;
	if (!resMoved && !morphMoved) {
		// A small move can wait for the next buffer; a jump (a fast envelope) can't
		if (frequency == lastFrequency_
		    || (since_ < kHold && std::abs(frequency - lastFrequency_) < (lastFrequency_ >> 3))) {
			return filterGain;
		}
	}
	since_ = 0;
	cached_ = true;
	lastFrequency_ = frequency;
	lastResonance_ = resonance;
	lastMorph_ = morph;

	if (resMoved) {
		// RESONANCE: Q from 0.6 (flat, the chip at 0) to about 13, a squeal the op-amps cap (+19 dB at the cutoff)
		const float res = static_cast<float>(std::clamp<q31_t>(resonance, 0, 536870912)) * (1.f / 536870912.f);
		const float halfOctaves = res * res * 2.25f;
		// The band output, part way to its peak's level (sqrt k): it rises with resonance, but not by all of Q
		bandGain_ = 1.2909944f * exp2f(-halfOctaves);
		k_ = bandGain_ * bandGain_;
	}
	if (resMoved || morphMoved) {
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
		// Each an eighth of what takes its stage back to 2^27
		now_.lp = static_cast<int32_t>(lp * 24576.f + 0.5f);
		now_.bp = static_cast<int32_t>(bp * bandGain_ * 6144.f + 0.5f);
		now_.hp = static_cast<int32_t>(hp * 3072.f + 0.5f);
		lowOnly_ = morph <= 0;
	}

	// The Deluge's cutoff curve, as tan(pi fc / fs) (1 = 2^28), in the chip's range
	const int32_t tanned =
	    std::clamp<int32_t>(instantTan(lshiftAndSaturate<5>(frequency)), static_cast<int32_t>(kMinG * 268435456.f),
	                        static_cast<int32_t>(kMaxG * 268435456.f));
	now_.g = tanned << 2;
	const float g = static_cast<float>(tanned) * (1.f / 268435456.f);
	const float kg = k_ + g;
	const float h = 1.f / (1.f + g * kg);
	now_.in = static_cast<int32_t>(h * (65536.f / 6.f) + 0.5f);
	now_.s2 = -static_cast<int32_t>(h * 32768.f + 0.5f);
	now_.s1 = -static_cast<int32_t>(h * kg * 8192.f + 0.5f);
	moving_ = primed_;
	primed_ = true;
	return filterGain;
}

void ChipFilter::run(q31_t* sample, int32_t n, int32_t increment, State& state) const {
	const int32_t shift = moving_ ? runShift(n) : 0;
	const int32_t length = (shift != 0) ? kRun : n;
	// Coming to the low pass from another mode, the first buffer still has some of it
	const bool lowOnly = lowOnly_ && (shift == 0 || (before_.bp | before_.hp) == 0);
	for (int32_t j = 1; n > 0; j++) {
		const Coefs c = (shift != 0) ? between(before_, now_, std::min<int32_t>(j, 1 << shift), shift) : now_;
		const int32_t count = std::min(length, n);
		n -= count;
		q31_t* const end = sample + count * increment;
		auto go = [&]<bool kLowOnly, int32_t kIncrement>() __attribute__((always_inline)) {
			Kernel<kLowOnly> kernel(c, state);
			q31_t* s = sample;
			do {
				*s = kernel.step(*s);
				s += kIncrement;
			} while (s != end);
			state = kernel.s;
		};
		if (lowOnly) {
			increment == 1 ? go.template operator()<true, 1>() : go.template operator()<true, 2>();
		}
		else {
			increment == 1 ? go.template operator()<false, 1>() : go.template operator()<false, 2>();
		}
		sample = end;
	}
}

void ChipFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	// 1 or 2 apart: no divide
	const auto n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) >> (sampleIncrement >> 1));
	since_ += n;
	run(startSample, n, sampleIncrement, l);
}

void ChipFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	const auto n = static_cast<int32_t>((endSample - startSample) >> 1);
	since_ += n;
	run(startSample, n, 2, l);
	run(startSample + 1, n, 2, r);
}

PLACE_SDRAM_TEXT void ChipFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement,
                                                   FeedbackChannel& fb, q31_t gain) {
	since_ = kHold;
	Kernel<false> kernel(now_, l);
	feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) { return kernel.step(in); });
	l = kernel.s;
}

PLACE_SDRAM_TEXT void ChipFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                                         FeedbackChannel& fbR, q31_t gain) {
	since_ = kHold;
	Kernel<false> left(now_, l);
	Kernel<false> right(now_, r);
	feedbackLoopStereo(
	    startSample, endSample, fbL, fbR, gain, [&](q31_t in) { return left.step(in); },
	    [&](q31_t in) { return right.step(in); });
	l = left.s;
	r = right.s;
}

} // namespace deluge::dsp::filter
