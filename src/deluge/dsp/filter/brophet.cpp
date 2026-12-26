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

/// All but silent, with nothing coming in, the stages work this many bits finer. Pro-54 adds a hair to its second stage
/// each sample, less than one here, which is what a whistle at full resonance grows from with the oscillators off.
constexpr int32_t kFineBits = 12;
constexpr q31_t kNudge = 3436;          ///< 1e-7, that much finer
constexpr uint32_t kSilent = 1 << 12;   ///< A stage: 66 dB under a loud oscillator
constexpr uint32_t kSilentIn = 1 << 13; ///< A sample in: with 30 dB of drive it's still small

constexpr uint32_t kSat = static_cast<uint32_t>(0.13335f * 65536.f * 2.f); // 1 = 2^17

/// How the integrators take their frequency: below a half (cutoffs to 3.5 kHz) as it is, from there to one and a half
/// as what it is over or under one, both a quick multiply. ANY, for when it isn't looked at, takes two steps.
enum class Range { LOW, HIGH, ANY };

/// What each sample does, on local copies the compiler can keep in registers
template <bool kDrive, Range kRange, bool kFine = false>
struct Kernel {
	State s;
	uint32_t f;      ///< 1 = 2^30 for ANY. Otherwise the bottom half, signed, 1 = 2^16
	q31_t fed, size; ///< The fed back output, soft clipped once size's share is off it: see clip()
	const uint32_t damping;
	const Fixed& k;

	[[gnu::always_inline]] Kernel(const State& state, q31_t frequency, const Fixed& fixed)
	    : s(state), damping(fixed.damping), k(fixed) {
		tune(frequency);
		clip();
	}

	/// Take a frequency, 1 = 2^30
	[[gnu::always_inline]] void tune(q31_t frequency) {
		f = static_cast<uint32_t>((kRange == Range::ANY) ? frequency : (frequency + (1 << 13)) >> 14);
	}

	/// a + x f
	[[gnu::always_inline]] q31_t integrate(q31_t a, q31_t x) const {
		if constexpr (kRange == Range::ANY) {
			return a + (multiply_32x32_rshift32_rounded(x, static_cast<q31_t>(f)) << 2);
		}
		// The bottom half of f being f - 1 from a half up: that one goes in whole
		const auto whole = static_cast<q31_t>(static_cast<uint32_t>(a) + static_cast<uint32_t>(x));
		return addMulLow((kRange == Range::HIGH) ? whole : a, x, f);
	}

	/// Soft clipper on the fed back output: a parabola up to 4, flat beyond. y (1 - |y| / 8) x 0.13335, whose second
	/// half the next sample gives back as it takes off the first: that's one multiply less to wait for.
	[[gnu::always_inline]] void clip() {
		if constexpr (kFine) { // Far too small to clip
			fed = mulLow(s.nlpf, kSat);
			size = 0;
			return;
		}
		const q31_t y = signed_saturate<26>(s.nlpf);
		fed = mulLow(y, kSat);
		size = (y ^ (y >> 31)) << 5;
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
		if constexpr (kFine) {
			in <<= kFineBits;
		}
		// Pro-54's two stages, step by step
		q31_t hpf = (in - (s.lpf + (mulLow(s.bpf, damping) << 2))) - (fed >> 1);
		hpf = multiply_accumulate_32x32_rshift32_rounded(hpf, fed, size);
		s.bpf = integrate(s.bpf, hpf);
		s.lpf = integrate(s.lpf, s.bpf);
		if constexpr (kFine) {
			s.lpf += kNudge;
		}
		hpf = (mulLow(s.lpf - s.nbpf, damping) << 2) - s.nlpf;
		s.nbpf = integrate(s.nbpf, hpf);
		s.nlpf = integrate(s.nlpf, s.nbpf);
		clip();
		const q31_t out = (kFine ? s.nlpf >> kFineBits : s.nlpf) - s.dc;
		s.dc = multiply_accumulate_32x32_rshift32_rounded(s.dc, out, kDcCoef);
		return lshiftAndSaturate<5>(mulHigh(out, damping));
	}
};

#if defined(__arm__)
/// Kernel's step() without drive for n samples (at least 1), LOW or HIGH, by hand: the same sums in an order worked out
/// for the A9 (bench/prof/eng15/filters/sched.py). The compiler leaves the chain that comes back to its own start
/// waiting for the output's sums.
template <Range kRange>
[[gnu::always_inline]] inline void runPlain(Kernel<false, kRange>& kernel, q31_t* sample, int32_t n,
                                            int32_t increment) {
	State& s = kernel.s;
	q31_t bpf = s.bpf, lpf = s.lpf, nbpf = s.nbpf, nlpf = s.nlpf, dc = s.dc, fed = kernel.fed, size = kernel.size;
	const uint32_t f = (kSat << 16) | (kernel.f & 0xFFFF);
	const q31_t* const end = sample + n * increment;
	const int32_t step = increment * static_cast<int32_t>(sizeof(q31_t));
	const q31_t dcCoef = kDcCoef;
	q31_t w, x, y, z;
	if constexpr (kRange == Range::LOW) {
		asm volatile(
		    "1:\n"
		    "smulwb %[w], %[bpf], %[damp]\n"
		    "ldr %[x], [%[p]]\n"
		    "add %[w], %[lpf], %[w], lsl #2\n"
		    "ssat %[x], #27, %[x], asr #4\n"
		    "sub %[w], %[x], %[w]\n"
		    "ldr %[x], %[coef]\n"
		    "sub %[w], %[w], %[fed], asr #1\n"
		    "smmlar %[w], %[fed], %[size], %[w]\n"
		    "smlawb %[bpf], %[w], %[f], %[bpf]\n"
		    "smlawb %[lpf], %[bpf], %[f], %[lpf]\n"
		    "sub %[w], %[lpf], %[nbpf]\n"
		    "smulwb %[w], %[w], %[damp]\n"
		    "rsb %[w], %[nlpf], %[w], lsl #2\n"
		    "smlawb %[nbpf], %[w], %[f], %[nbpf]\n"
		    "smlawb %[nlpf], %[nbpf], %[f], %[nlpf]\n"
		    "sub %[w], %[nlpf], %[dc]\n"
		    "ssat %[y], #26, %[nlpf]\n"
		    "smulwt %[z], %[w], %[damp]\n"
		    "smmlar %[dc], %[w], %[x], %[dc]\n"
		    "ssat %[z], #27, %[z]\n"
		    "smulwt %[fed], %[y], %[f]\n"
		    "eor %[y], %[y], %[y], asr #31\n"
		    "ldr %[x], %[step]\n"
		    "lsl %[size], %[y], #5\n"
		    "ldr %[y], %[end]\n"
		    "lsl %[z], %[z], #5\n"
		    "str %[z], [%[p]], %[x]\n"
		    "cmp %[p], %[y]\n"
		    "bne 1b\n"
		    : [bpf] "+r"(bpf), [lpf] "+r"(lpf), [nbpf] "+r"(nbpf), [nlpf] "+r"(nlpf), [dc] "+r"(dc), [fed] "+r"(fed),
		      [size] "+r"(size), [p] "+r"(sample), [w] "=&r"(w), [x] "=&r"(x), [y] "=&r"(y), [z] "=&r"(z)
		    : [f] "r"(f), [damp] "r"(kernel.damping), [coef] "m"(dcCoef), [step] "m"(step), [end] "m"(end)
		    : "cc", "memory");
	}
	else {
		asm volatile(
		    "1:\n"
		    "ldr %[w], [%[p]]\n"
		    "smulwb %[x], %[bpf], %[damp]\n"
		    "ssat %[w], #27, %[w], asr #4\n"
		    "add %[x], %[lpf], %[x], lsl #2\n"
		    "sub %[x], %[w], %[x]\n"
		    "sub %[x], %[x], %[fed], asr #1\n"
		    "smmlar %[x], %[fed], %[size], %[x]\n"
		    "add %[w], %[bpf], %[x]\n"
		    "smlawb %[bpf], %[x], %[f], %[w]\n"
		    "add %[w], %[lpf], %[bpf]\n"
		    "smlawb %[lpf], %[bpf], %[f], %[w]\n"
		    "sub %[w], %[lpf], %[nbpf]\n"
		    "smulwb %[w], %[w], %[damp]\n"
		    "rsb %[w], %[nlpf], %[w], lsl #2\n"
		    "add %[x], %[nbpf], %[w]\n"
		    "smlawb %[nbpf], %[w], %[f], %[x]\n"
		    "ldr %[w], %[coef]\n"
		    "add %[x], %[nlpf], %[nbpf]\n"
		    "smlawb %[nlpf], %[nbpf], %[f], %[x]\n"
		    "ssat %[x], #26, %[nlpf]\n"
		    "sub %[y], %[nlpf], %[dc]\n"
		    "smulwt %[z], %[y], %[damp]\n"
		    "smulwt %[fed], %[x], %[f]\n"
		    "smmlar %[dc], %[y], %[w], %[dc]\n"
		    "eor %[x], %[x], %[x], asr #31\n"
		    "ldr %[y], %[end]\n"
		    "ssat %[z], #27, %[z]\n"
		    "ldr %[w], %[step]\n"
		    "lsl %[z], %[z], #5\n"
		    "lsl %[size], %[x], #5\n"
		    "str %[z], [%[p]], %[w]\n"
		    "cmp %[p], %[y]\n"
		    "bne 1b\n"
		    : [bpf] "+r"(bpf), [lpf] "+r"(lpf), [nbpf] "+r"(nbpf), [nlpf] "+r"(nlpf), [dc] "+r"(dc), [fed] "+r"(fed),
		      [size] "+r"(size), [p] "+r"(sample), [w] "=&r"(w), [x] "=&r"(x), [y] "=&r"(y), [z] "=&r"(z)
		    : [f] "r"(f), [damp] "r"(kernel.damping), [coef] "m"(dcCoef), [step] "m"(step), [end] "m"(end)
		    : "cc", "memory");
	}
	s.bpf = bpf;
	s.lpf = lpf;
	s.nbpf = nbpf;
	s.nlpf = nlpf;
	s.dc = dc;
	kernel.fed = fed;
	kernel.size = size;
}
#endif

[[gnu::always_inline]] inline bool small(const State& s, uint32_t limit) {
	auto under = [limit](q31_t x) { return static_cast<uint32_t>(x) + limit < 2 * limit; };
	return under(s.nlpf) && under(s.nbpf) && under(s.lpf) && under(s.bpf);
}

[[gnu::always_inline]] inline bool silent(const State& s) {
	return small(s, kSilent);
}

bool silent(const q31_t* sample, int32_t n, int32_t increment) {
	for (; n > 0; n--, sample += increment) {
		if (static_cast<uint32_t>(*sample) + kSilentIn >= 2 * kSilentIn) {
			return false;
		}
	}
	return true;
}

/// (The DC blocker stays as it is)
void finer(State& s) {
	if (s.fine) {
		return;
	}
	s.fine = true;
	for (q31_t* x : {&s.bpf, &s.lpf, &s.nbpf, &s.nlpf}) {
		*x <<= kFineBits;
	}
}

void coarser(State& s) {
	if (!s.fine) {
		return;
	}
	s.fine = false;
	for (q31_t* x : {&s.bpf, &s.lpf, &s.nbpf, &s.nlpf}) {
		*x = (*x + (1 << (kFineBits - 1))) >> kFineBits;
	}
}

/// Around the FEEDBACK loop, which can grow too fast to work finer: a push to whistle from
void wake(State& s, uint32_t damping) {
	coarser(s);
	if (silent(s) && (damping & 0xFFFF) < 4096) {
		s.lpf += 1 << 10;
	}
}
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

/// All but silent: finer, at one frequency a buffer
[[gnu::noinline]] bool BrophetFilter::runSilent(q31_t* sample, int32_t n, int32_t increment, State& state) const {
	if (!small(state, state.fine ? kSilent << kFineBits : kSilent) || !silent(sample, n, increment)) {
		coarser(state);
		return false;
	}
	finer(state);
	auto go = [&]<bool kDrive>() {
		Kernel<kDrive, Range::ANY, true> kernel(state, f_, fixed_);
		for (; n > 0; n--, sample += increment) {
			*sample = kernel.step(*sample);
		}
		state = kernel.s;
	};
	fixed_.drive ? go.template operator()<true>() : go.template operator()<false>();
	return true;
}

template <bool kDrive>
void BrophetFilter::run(q31_t* sample, int32_t n, int32_t increment, State& state) const {
	// The last stage is nowhere near nothing for almost every buffer
	if (static_cast<uint32_t>(state.nlpf) + kSilent < 2 * kSilent || state.fine) [[unlikely]] {
		if (runSilent(sample, n, increment, state)) {
			return;
		}
	}
	const int32_t steps = (f_ == fBefore_) ? 1 : (n + (1 << kRunShift) - 1) >> kRunShift;
	const int32_t length = (steps == 1) ? n : (1 << kRunShift);
	const q31_t step = (steps == 1) ? f_ - fBefore_ : drum_synth::rampStep(fBefore_, f_, steps);
	auto go = [&]<Range kRange>() __attribute__((always_inline)) {
		// Each run plays at the middle of its way
		q31_t at = fBefore_ + (step >> 1);
		Kernel<kDrive, kRange> kernel(state, at, fixed_);
		while (true) {
			int32_t left = std::min(length, n);
			n -= left;
#if defined(__arm__)
			if constexpr (!kDrive && kRange != Range::ANY) {
				runPlain(kernel, sample, left, increment);
				sample += left * increment;
			}
			else
#endif
			{
				do {
					*sample = kernel.step(*sample);
					sample += increment;
				} while (--left > 0);
			}
			if (n <= 0) {
				break;
			}
			at += step;
			kernel.tune(at);
		}
		state = kernel.s;
	};
	constexpr q31_t kHalf = 1 << 29;
	if (std::max(f_, fBefore_) < kHalf - (1 << 14)) {
		go.template operator()<Range::LOW>();
	}
	else if (std::min(f_, fBefore_) >= kHalf) {
		go.template operator()<Range::HIGH>();
	}
	else {
		go.template operator()<Range::ANY>();
	}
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
	wake(l, fixed_.damping);
	auto go = [&]<bool kDrive>() {
		Kernel<kDrive, Range::ANY> kernel(l, f_, fixed_);
		feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) { return kernel.step(in); });
		l = kernel.s;
	};
	fixed_.drive ? go.template operator()<true>() : go.template operator()<false>();
}

void BrophetFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                           FeedbackChannel& fbR, q31_t gain) {
	wake(l, fixed_.damping);
	wake(r, fixed_.damping);
	auto go = [&]<bool kDrive>() {
		Kernel<kDrive, Range::ANY> left(l, f_, fixed_);
		Kernel<kDrive, Range::ANY> right(r, f_, fixed_);
		feedbackLoopStereo(
		    startSample, endSample, fbL, fbR, gain, [&](q31_t in) { return left.step(in); },
		    [&](q31_t in) { return right.step(in); });
		l = left.s;
		r = right.s;
	};
	fixed_.drive ? go.template operator()<true>() : go.template operator()<false>();
}

} // namespace deluge::dsp::filter
