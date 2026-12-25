/*
 * BRUNO106 filter, built to cost what the Deluge's own 24 dB ladder does.
 *
 * Voicing from Ultramaster KR-106, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/filter/bruno106_fast.h"
#include "dsp/fast_math16.h"
#include "util/functions.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <cstdlib>

namespace deluge::dsp::filter {

using namespace deluge::dsp::fast;

namespace {
using Coefs = Bruno106FastFilter::Coefs;
using State = Bruno106FastFilter::State;

// Fixed point: the integrators hold KR-106's units (a full saw 0.6, 2^27 on the Deluge) with 1 = 2^26: room for 32. One
// voice at full drive reaches 2, a stack of eight 9. The clipper is y = x - x^3 / 4, flat from x = 1.155 (kKnee), which
// is 2^29 there.
constexpr float kUnit = 67108864.f;
constexpr float kUnitsPerInput = kUnit / 134217728.f;
constexpr float kKnee = 1.1547005f;
/// BRASH101's clipper is driven at least four times as hard (kDiodeDrive101), nearly always to its limits: a wider knee
/// puts those within 1 dB of KR-106's curve, and its self oscillation too.
constexpr float kKnee101 = 1.35f;
constexpr float kSawPerUnit = 0.6f;
constexpr float k2p32 = 4294967296.f;
/// The clipper's units come in 6 bits down (BRASH101's 8), and saturate on the way up
constexpr int32_t kClipShift = 6;
constexpr int32_t kClipShift101 = 8;
constexpr float kClipIn = 536870912.f / 64.f / kUnit; // units to the clipper's, those 6 bits down
constexpr float kClipIn101 = 536870912.f / 256.f / kUnit;

/// Longest run on one set of coefficients while the cutoff moves
constexpr int32_t kRun = 32;

/// How much of the pitch the sum in setConfig() gives to take back, fitted to bruno106.h's own
constexpr float kBend = 0.75f;

/// See squash in setConfig()
constexpr float kLate0 = 1.9985f, kLate1 = -0.5595f, kLate2 = -1.0501f, kLate3 = 0.3194f, kLate4 = 0.3037f;

/// While the cutoff moves, its coefficients are worked out at most this often. Buffers of a busy song are about 16
/// samples; the Deluge's own filters step once a buffer, up to 128.
constexpr int32_t kHold = 32;

/// What each sample does, on local copies the compiler can keep in registers
template <bool kSh101, Pole kPole>
struct Kernel {
	static constexpr int32_t kShift = kSh101 ? kClipShift101 : kClipShift;
	State s;
	const q31_t g;
	const uint32_t c01, c23; ///< The integrators' shares of the fed back output
	const uint32_t in;       ///< The input's: into the clipper, and the first pole
	const uint32_t out;      ///< What a clipped sample takes off, and the output's gain
	const q31_t feedback;
	q31_t fed; ///< The fed back output, before this sample's input

	[[gnu::always_inline]] Kernel(const Coefs& c, const State& state, q31_t outGain)
	    : s(state), g(poleGain<kPole>(c.g)), c01(pair(c.c0, c.c1)), c23(pair(c.c2, c.c3)), in(pair(c.inClip, c.inMain)),
	      out(pair(c.squash, outGain)), feedback(c.feedback) {
		fed = addMulHigh(addMulLow(addMulHigh(mulLow(s.s0, c01), s.s1, c01), s.s2, c23), s.s3, c23);
	}

	/// One sample in, the output back
	[[gnu::always_inline]] q31_t step(q31_t sample) {
		const q31_t clip = kSh101 ? -fed : mulLow(sample, in) - fed;
		const q31_t main = mulHigh(sample, in);
		// The clipper: x (1 - x^2 / 3), 1 being the knee. Its bracket comes from the two samples before, so the only
		// thing waiting here is one multiply.
		const q31_t x = signed_saturate<30 - kShift>(clip) << kShift;
		const q31_t u = addMulHigh(main, x, static_cast<uint32_t>(feedback - s.squash)) << 1;
		const q31_t square = mulLow(squareHigh(x) << 4, out);
		s.squash = square + s.square;
		s.square = square;
		q31_t y = onePole<kPole>(u, s.s0, g);
		fed = mulLow(s.s0, c01);
		y = onePole<kPole>(y, s.s1, g);
		fed = addMulHigh(fed, s.s1, c01);
		y = onePole<kPole>(y, s.s2, g);
		fed = addMulLow(fed, s.s2, c23);
		y = onePole<kPole>(y, s.s3, g);
		fed = addMulHigh(fed, s.s3, c23);
		// BRASH101's makeup can more than double the gain: two bits more room
		return lshiftAndSaturate<kSh101 ? 8 : 6>(mulHigh(y, out));
	}
};

/// With no resonance (or faded out near the top of the cutoff) nothing goes round the filter: its four poles are all
/// that's left of a sample, bit for bit. (squash and square: a clipped sample's last after the resonance has gone)
[[gnu::always_inline]] inline bool isOpen(const Coefs& c, const State& s) {
	return ((c.squash >> 16) | c.feedback | s.squash | s.square) == 0;
}

/// Kernel's four poles alone, for 4 samples or more. With nothing coming back, a sample needn't wait for the one
/// before: each pass runs the four poles on four samples, the last pole on the oldest, so none waits for another.
/// (outGain as BRUNO106 takes it: BRASH101's is four times its own)
template <Pole kPole>
[[gnu::noinline]] void runOpen(q31_t* sample, int32_t n, int32_t increment, State& state, const Coefs& c,
                               q31_t outGain) {
	const uint32_t gains = pair(c.inMain, outGain);
	const q31_t g = poleGain<kPole>(c.g);
	q31_t s0 = state.s0, s1 = state.s1, s2 = state.s2, s3 = state.s3;
	auto in = [&]() __attribute__((always_inline)) {
		const q31_t x = mulLow(*sample, gains) << 1;
		sample += increment;
		return x;
	};
	auto out = [&](q31_t y) __attribute__((always_inline)) { return lshiftAndSaturate<6>(mulHigh(y, gains)); };
	const q31_t* const end = sample + n * increment;
	// Into step
	q31_t y1 = onePole<kPole>(in(), s0, g);
	q31_t y2 = onePole<kPole>(y1, s1, g);
	y1 = onePole<kPole>(in(), s0, g);
	q31_t y3 = onePole<kPole>(y2, s2, g);
	y2 = onePole<kPole>(y1, s1, g);
	y1 = onePole<kPole>(in(), s0, g);
#if defined(__arm__)
	// (in an order worked out for the A9: bench/prof/eng15/filters/sched.py)
	const int32_t step = increment * static_cast<int32_t>(sizeof(q31_t));
	q31_t x, y;
	if constexpr (kPole == Pole::FROM_STATE) {
		asm volatile("1:\n"
		             "sub %[x], %[y1], %[s1]\n"
		             "sub %[y], %[y2], %[s2]\n"
		             "smmlar %[y2], %[x], %[g], %[s1]\n"
		             "sub %[x], %[y3], %[s3]\n"
		             "smmlar %[y3], %[y], %[g], %[s2]\n"
		             "ldr %[y], [%[p]], %[step]\n"
		             "smmlar %[x], %[x], %[g], %[s3]\n"
		             "smulwb %[y], %[y], %[gains]\n"
		             "rsb %[s3], %[s3], %[x], lsl #1\n"
		             "rsb %[y], %[s0], %[y], lsl #1\n"
		             "smulwt %[x], %[x], %[gains]\n"
		             "smmlar %[y1], %[y], %[g], %[s0]\n"
		             "ssat %[x], #26, %[x]\n"
		             "rsb %[s1], %[s1], %[y2], lsl #1\n"
		             "lsl %[x], %[x], #6\n"
		             "cmp %[p], %[end]\n"
		             "str %[x], [%[p], -%[step], lsl #2]\n"
		             "rsb %[s0], %[s0], %[y1], lsl #1\n"
		             "rsb %[s2], %[s2], %[y3], lsl #1\n"
		             "bne 1b\n"
		             : [s0] "+r"(s0), [s1] "+r"(s1), [s2] "+r"(s2), [s3] "+r"(s3), [y1] "+r"(y1), [y2] "+r"(y2),
		               [y3] "+r"(y3), [p] "+r"(sample), [x] "=&r"(x), [y] "=&r"(y)
		             : [g] "r"(g), [gains] "r"(gains), [step] "r"(step), [end] "r"(end)
		             : "cc", "memory");
	}
	else {
		asm volatile("1:\n"
		             "sub %[x], %[s2], %[y2]\n"
		             "sub %[y], %[s3], %[y3]\n"
		             "smmlar %[y], %[y], %[g], %[y3]\n"
		             "smmlar %[y3], %[x], %[g], %[y2]\n"
		             "sub %[x], %[s1], %[y1]\n"
		             "smmlar %[y2], %[x], %[g], %[y1]\n"
		             "ldr %[x], [%[p]], %[step]\n"
		             "rsb %[s2], %[s2], %[y3], lsl #1\n"
		             "smulwb %[x], %[x], %[gains]\n"
		             "rsb %[s3], %[s3], %[y], lsl #1\n"
		             "lsl %[x], %[x], #1\n"
		             "smulwt %[y], %[y], %[gains]\n"
		             "rsb %[s1], %[s1], %[y2], lsl #1\n"
		             "sub %[y1], %[s0], %[x]\n"
		             "smmlar %[y1], %[y1], %[g], %[x]\n"
		             "cmp %[p], %[end]\n"
		             "ssat %[y], #26, %[y]\n"
		             "rsb %[s0], %[s0], %[y1], lsl #1\n"
		             "lsl %[y], %[y], #6\n"
		             "str %[y], [%[p], -%[step], lsl #2]\n"
		             "bne 1b\n"
		             : [s0] "+r"(s0), [s1] "+r"(s1), [s2] "+r"(s2), [s3] "+r"(s3), [y1] "+r"(y1), [y2] "+r"(y2),
		               [y3] "+r"(y3), [p] "+r"(sample), [x] "=&r"(x), [y] "=&r"(y)
		             : [g] "r"(g), [gains] "r"(gains), [step] "r"(step), [end] "r"(end)
		             : "cc", "memory");
	}
#else
	do {
		q31_t* const to = sample - 3 * increment;
		const q31_t y = onePole<kPole>(y3, s3, g);
		y3 = onePole<kPole>(y2, s2, g);
		y2 = onePole<kPole>(y1, s1, g);
		y1 = onePole<kPole>(in(), s0, g);
		*to = out(y);
	} while (sample != end);
#endif
	// and out of it
	sample[-3 * increment] = out(onePole<kPole>(y3, s3, g));
	y3 = onePole<kPole>(y2, s2, g);
	sample[-2 * increment] = out(onePole<kPole>(y3, s3, g));
	y3 = onePole<kPole>(onePole<kPole>(y1, s1, g), s2, g);
	sample[-increment] = out(onePole<kPole>(y3, s3, g));
	state.s0 = s0;
	state.s1 = s1;
	state.s2 = s2;
	state.s3 = s3;
}

/// The coefficients part way from one buffer's to the next: part j of 2^shift
Coefs between(const Coefs& a, const Coefs& b, int32_t j, int32_t shift) {
	auto mid = [&](q31_t from, q31_t to) { return from + ((to - from) >> shift) * j; };
	return {mid(a.g, b.g),   mid(a.c0, b.c0),         mid(a.c1, b.c1),         mid(a.c2, b.c2),
	        mid(a.c3, b.c3), mid(a.inClip, b.inClip), mid(a.inMain, b.inMain), mid(a.feedback, b.feedback),
	        b.squash};
}

/// Runs a buffer of n samples is split into while the cutoff moves: 1, 2 or 4 (as a shift)
[[gnu::always_inline]] inline int32_t runShift(int32_t n) {
	return (n <= kRun) ? 0 : (n <= 2 * kRun) ? 1 : 2;
}
} // namespace

q31_t Bruno106FastFilter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain) {
	const bool sh101 = mode == FilterMode::BRASH101;
	if (sh101 != sh101_) {
		sh101_ = sh101;
		cached_ = false;
	}
	const bool resMoved = !cached_ || resonance != lastResonance_;
	const bool morphMoved = !cached_ || morph != lastMorph_;
	before_ = now_;
	moving_ = false;
	if (!resMoved && !morphMoved && frequency == lastFrequency_) {
		return filterGain;
	}
	// A small move can wait for the next buffer; a jump (a fast envelope) can't
	if (!resMoved && !morphMoved && since_ < kHold && std::abs(frequency - lastFrequency_) < (lastFrequency_ >> 3)) {
		return filterGain;
	}
	since_ = 0;
	cached_ = true;
	lastFrequency_ = frequency;
	lastResonance_ = resonance;
	lastMorph_ = morph;
	if (resMoved) {
		// The resonance knob, 0 to 1 (the ladders' 0 to 2^29), as KR-106's slider
		const float r = std::clamp(static_cast<float>(resonance) * (1.f / 536870912.f), 0.f, 1.f);
		res_ = sh101 ? bruno106::resCache101(r) : bruno106::resCache(r);
	}
	if (morphMoved) {
		// Drive (the morph knob, 0 to 1): up to 18 dB into the filter; 12 dB of it taken back off after
		const float drive = std::clamp(static_cast<float>(morph) * (1.f / 2147483648.f), 0.f, 1.f);
		inGain_ = exp2f(3.f * drive) * kSawPerUnit;
		dryGain_ = exp2f(-2.f * drive) / (kSawPerUnit * bruno106::kDirectGain) * (k2p32 / 32.f);
	}

	// The Deluge's cutoff as tan(pi fc / fs), 1 = 2^28, as its ladders take it
	const float tanned =
	    static_cast<float>(std::max<int32_t>(instantTan(lshiftAndSaturate<5>(frequency)), 0)) * (1.f / 268435456.f);
	float k = res_.k0, peak = res_.expM;
	if (tanned > 1.9626105f) {
		// Above 0.7 of Nyquist a resonant peak folds: fade the resonance out by 0.9 (tan 6.31)
		// (1 / tan falls almost straight there)
		const float fade = std::max((1.f / tanned - 0.1583844f) * (1.f / (0.5095254f - 0.1583844f)), 0.f);
		k *= fade;
		peak = 1.f + (peak - 1.f) * fade;
	}
	outGain_ = static_cast<q31_t>(sh101 ? dryGain_ * bruno106::makeup101(k) * 0.25f : dryGain_);
	// g / (1 + g) and 1 / (1 + k (g / (1 + g))^4), on one divide
	float g = std::min(std::min(tanned, 4.1652998f) * peak, 10.f);
	if (k > 4.f) {
		// Singing by itself. The late bracket (see squash below) also holds the loop's phase back, which plays sharp:
		// tune the poles down by as much. Settled, the clipper passes 4 / k; a resonance of w turns the part it takes
		// off by cos(w) sin(3w) / 4 against 1/2 + cos(w) cos(3w) / 4, and four poles at their cutoff turn half as fast
		// as pitch.
		const float bend = 1.f / (1.f + g * g);
		const float c = (1.f - g * g) * bend, sine = 2.f * g * bend, c2 = c * c;
		const float across = c * sine * (4.f * c2 - 1.f), along = 2.f + c2 * (4.f * c2 - 3.f);
		g *= 1.f - 0.5f * kBend * (0.25f * k - 1.f) * across / along;
	}
	const float g2 = g * g;
	const float n = 1.f + g, n2 = n * n;
	const float n4 = n2 * n2;
	const float bottom = n4 + k * g2 * g2;
	const float round = 1.f + g2;
	const float inverse = 1.f / (n * bottom * round);
	const float h = bottom * round * inverse; // 1 / (1 + g)
	const float g1 = g * h;
	const float open = n4 * n * round * inverse;

	// The clipper's bracket is the mean of the last two samples' squares. On a resonance of w a sample that squashes by
	// 3/8 + cos(2w) / 8 + cos(2w)^2 / 4 where it should by 3/4: make up for it, or a high whistle comes out loud.
	const float cosine = (1.f - g2) * n * bottom * inverse;
	const float twice = 2.f * cosine * cosine - 1.f;
	const float squash = kLate0 + twice * (kLate1 + twice * (kLate2 + twice * (kLate3 + twice * kLate4)));

	const float knee = sh101 ? kKnee101 : kKnee;
	const float toClip = res_.kFb * (sh101 ? kClipIn101 / kKnee101 : kClipIn / kKnee) * k2p32;
	const float c3 = h * toClip;
	const float c2 = c3 * g1;
	const float c1 = c2 * g1;
	const float c0 = c1 * g1;
	alignas(16) const float f[8] = {g1 * 2147483520.f,
	                                c0,
	                                c1,
	                                c2,
	                                c3,
	                                sh101 ? 0.f : inGain_ * bruno106::kInputRatio * kUnitsPerInput * toClip,
	                                inGain_ * bruno106::kDirectGain * kUnitsPerInput * 0.5f * k2p32 * open,
	                                k * res_.invKFb * knee * (1.f / 8.f) * kUnitsPerInput * k2p32 * open};
	// The kernel keeps the top half of these six: to the nearest
	alignas(16) static constexpr int32_t kHalf[8] = {0, 0x8000, 0x8000, 0x8000, 0x8000, 0x8000, 0x8000, 0};
	static_assert(sizeof(Coefs) == sizeof(f) + sizeof(q31_t));
	vst1q_s32(reinterpret_cast<int32_t*>(&now_), vaddq_s32(vcvtq_s32_f32(vld1q_f32(f)), vld1q_s32(kHalf)));
	vst1q_s32(reinterpret_cast<int32_t*>(&now_) + 4, vaddq_s32(vcvtq_s32_f32(vld1q_f32(f + 4)), vld1q_s32(kHalf + 4)));
	now_.squash = static_cast<q31_t>(squash * (2.f / 3.f) * f[7]) + 0x8000;
	moving_ = primed_;
	primed_ = true;
	if (k > 3.8f && std::abs(l.s3) < 256) {
		// About to sing with nothing going in: something to start from, 62 dB down as KR-106's hiss is
		l.s0 += 1 << 15;
		r.s0 += 1 << 15;
	}
	return filterGain;
}

template <bool kSh101>
void Bruno106FastFilter::run(q31_t* sample, int32_t n, int32_t increment, State& state) const {
	const int32_t shift = moving_ ? runShift(n) : 0;
	const int32_t length = (shift != 0) ? kRun : n;
	const q31_t outGain = outGain_;
	for (int32_t j = 1; n > 0; j++) {
		const Coefs c = (shift != 0) ? between(before_, now_, std::min<int32_t>(j, 1 << shift), shift) : now_;
		const int32_t count = std::min(length, n);
		n -= count;
		auto go = [&]<Pole kPole>() __attribute__((always_inline)) {
			if (count >= 4 && isOpen(c, state)) {
				const q31_t gain = kSh101 ? (outGain & ~0xFFFF) << 2 : outGain;
				runOpen<kPole>(sample, count, increment, state, c, gain);
				sample += count * increment;
				return;
			}
			Kernel<kSh101, kPole> kernel(c, state, outGain);
			int32_t left = count;
			do {
				*sample = kernel.step(*sample);
				sample += increment;
			} while (--left != 0);
			state = kernel.s;
		};
		(c.g < (1 << 30)) ? go.template operator()<Pole::FROM_STATE>() : go.template operator()<Pole::FROM_INPUT>();
	}
}

void Bruno106FastFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	// 1 or 2 apart: no divide
	const auto n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) >> (sampleIncrement >> 1));
	since_ += n;
	sh101_ ? run<true>(startSample, n, sampleIncrement, l) : run<false>(startSample, n, sampleIncrement, l);
}

void Bruno106FastFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	const auto n = static_cast<int32_t>((endSample - startSample) >> 1);
	since_ += n;
	if (sh101_) {
		run<true>(startSample, n, 2, l);
		run<true>(startSample + 1, n, 2, r);
		return;
	}
	run<false>(startSample, n, 2, l);
	run<false>(startSample + 1, n, 2, r);
}

void Bruno106FastFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement,
                                          FeedbackChannel& fb, q31_t gain) {
	const q31_t outGain = outGain_;
	since_ = kHold;
	auto go = [&]<bool kSh101>() {
		Kernel<kSh101, Pole::EITHER> kernel(now_, l, outGain);
		feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) { return kernel.step(in); });
		l = kernel.s;
	};
	sh101_ ? go.template operator()<true>() : go.template operator()<false>();
}

void Bruno106FastFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                                FeedbackChannel& fbR, q31_t gain) {
	const q31_t outGain = outGain_;
	since_ = kHold;
	auto go = [&]<bool kSh101>() {
		Kernel<kSh101, Pole::EITHER> left(now_, l, outGain);
		Kernel<kSh101, Pole::EITHER> right(now_, r, outGain);
		feedbackLoopStereo(
		    startSample, endSample, fbL, fbR, gain, [&](q31_t in) { return left.step(in); },
		    [&](q31_t in) { return right.step(in); });
		l = left.s;
		r = right.s;
	};
	sh101_ ? go.template operator()<true>() : go.template operator()<false>();
}

} // namespace deluge::dsp::filter
