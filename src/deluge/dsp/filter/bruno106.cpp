/*
 * BRUNO106 filter: the IR3109 four pole OTA filter of Ultramaster KR-106, in the Deluge's LPF list.
 *
 * Portions Copyright (C) 2026 Karl LaRocca (Ultramaster KR-106, kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/filter/bruno106.h"
#include "dsp/drum_synth/bruno106_bench.h" // TEST ONLY: removed at release
#include "util/functions.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace deluge::dsp::filter {

namespace {
/// A loud oscillator in the voice buffer: KR-106's full saw, 0.6
constexpr float kBrunoUnit = 134217728.f; // 2^27
constexpr float kBrunoSaw = 0.6f;

/// atan for 0 to 8 (the Deluge's tanned cutoff), within about 0.002 rad: plenty for a cutoff
float brunoAtan(float x) {
	const bool big = x > 1.f;
	const float t = big ? 1.f / x : x;
	const float t2 = t * t;
	const float a = t * (0.9998660f + t2 * (-0.3302995f + t2 * (0.1801410f + t2 * (-0.0851330f + t2 * 0.0208351f))));
	return big ? 1.5707963f - a : a;
}

[[gnu::always_inline]] inline q31_t brunoToQ31(float x) {
	return q31_from_float(x);
}
} // namespace

q31_t Bruno106Filter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain) {
	(void)mode;
	// The thermal noise follows the state every buffer. The rest is worked out only for what moved: an envelope
	// sweeping the cutoff skips the resonance and drive maths, and a held note skips it all.
	fixed_.noise = bruno106::noiseFor(l); // the left channel stands for both
	const bool resMoved = !cached_ || resonance != lastResonance_;
	const bool morphMoved = !cached_ || morph != lastMorph_;
	if (!resMoved && !morphMoved && frequency == lastFrequency_) {
		g1_ = g1Target_;
		invDen_ = invDenTarget_;
		return filterGain;
	}
	cached_ = true;
	lastFrequency_ = frequency;
	lastResonance_ = resonance;
	lastMorph_ = morph;

	if (resMoved) {
		// The resonance knob, 0 to 1 (the ladders' 0 to 2^29), as KR-106's slider
		res_ = bruno106::resCache(std::clamp(static_cast<float>(resonance) * (1.f / 536870912.f), 0.f, 1.f));
	}
	// The Deluge's cutoff as tan(pi fc / fs), 1 = 2^28, as its ladders take it: KR-106's g. Its frq is fc over Nyquist.
	const float g =
	    std::max(static_cast<float>(instantTan(lshiftAndSaturate<5>(frequency))) * (1.f / 268435456.f), 0.f);
	const float frq = brunoAtan(g) * (2.f / 3.14159265f);
	const float noise = fixed_.noise;
	g1Target_ = bruno106::freqCoefs(frq, g, res_, fixed_, invDenTarget_);
	fixed_.noise = noise;
	if (!primed_) {
		g1_ = g1Target_;
		invDen_ = invDenTarget_;
		primed_ = true;
	}

	if (morphMoved) {
		// Drive (the morph knob, 0 to 1): up to 18 dB into the filter; 12 dB of it taken back off after
		const float drive = std::clamp(static_cast<float>(morph) * (1.f / 2147483648.f), 0.f, 1.f);
		inGain_ = exp2f(3.f * drive) * kBrunoSaw / kBrunoUnit;
		// At no resonance the passband is kDirectGain x kOutGain = 1.22 of the input: brought back to 1
		outGain_ = kBrunoUnit / kBrunoSaw / (bruno106::kDirectGain * bruno106::kOutGain) * (1.f / 2147483648.f)
		           * exp2f(-2.f * drive);
	}
	return filterGain;
}

Bruno106Filter::Ramp Bruno106Filter::rampFor(int32_t numSamples) const {
	const float inv = (numSamples > 0) ? 1.f / static_cast<float>(numSamples) : 0.f;
	return {g1_, (g1Target_ - g1_) * inv, invDen_, (invDenTarget_ - invDen_) * inv};
}

// Each loop works on local copies of the state and coefficients, kept in registers. The coefficients step every
// kParRun samples while the cutoff moves (see bruno106::tickPar), and hold for the whole buffer when it doesn't.

namespace {
/// The coefficients for the run of m samples starting done samples into the buffer, at the ramp's middle
[[gnu::always_inline]] inline bruno106::Par parAt(const Bruno106Filter::Ramp& rp, int32_t done, int32_t m,
                                                  const bruno106::Fixed& f) {
	const float mid = static_cast<float>(done) + 0.5f * static_cast<float>(m + 1);
	return bruno106::parFor(rp.g1 + rp.dg1 * mid, rp.invDen + rp.dInvDen * mid, f);
}
} // namespace

int32_t Bruno106Filter::runLength(const Ramp& rp, int32_t n) {
	return (rp.dg1 != 0.f || rp.dInvDen != 0.f) ? bruno106::kParRun : std::max<int32_t>(n, 1);
}

namespace {
constexpr uint32_t kSeedMul = 196314165u;
constexpr uint32_t kSeedAdd = 907633515u;

/// The thermal noise for a seed, as tickPar() adds it before its level: a uniform in [2, 4), less 3
[[gnu::always_inline]] inline float thermal(uint32_t seed) {
	return std::bit_cast<float>((seed >> 9) | 0x40000000u) - 3.f;
}

/// Whether a ramp step is nonzero, from its bits (a float compare would wait on the FPU's flags)
[[gnu::always_inline]] inline bool moving(float d) {
	return (std::bit_cast<uint32_t>(d) << 1) != 0;
}

/// The BA662 for a sample's input share a (its input times kInputRatio) and fed back sum S
[[gnu::always_inline]] inline float ba662(float a, float S, float kFb) {
	const float dd = bruno106::clampF((a - S) * kFb, -3.f, 3.f);
	const float dd2 = dd * dd;
	return dd * (27.f + dd2) / (27.f + 9.f * dd2);
}

/// x to q31, stored, through NEON: the same conversion as q31_from_float() (round toward zero, saturating), but one
/// the compiler knows the timing of, and with no trip through the integer registers
[[gnu::always_inline]] inline void storeQ31(q31_t* at, float x) {
	vst1_lane_s32(at, vcvt_n_s32_f32(vdup_n_f32(x), 31), 0);
}

/// Inputs worked out ahead of the filter loop, at most this many at a time (the Deluge renders at most 128 samples at
/// once)
constexpr int32_t kInPage = 128;

/// count inputs, as tickPar() takes them: the voice's sample with the drive, plus the thermal noise. In NEON when the
/// samples are next to each other, eight at a time (two blocks of four side by side), the lanes' seeds a step apart and
/// moved on four steps a block (seed' = seed a^4 + c (a^3 + a^2 + a + 1), exact in 32 bits).
[[gnu::noinline]] void fillInputs(float* to, const q31_t* from, int32_t count, int32_t stride, float inGain,
                                  float noise, uint32_t& seed) {
	int32_t k = 0;
	if (stride == 1 && count >= 4) {
		constexpr uint32_t a2 = kSeedMul * kSeedMul, a4 = a2 * a2;
		constexpr uint32_t c4 = kSeedAdd * (a2 * kSeedMul + a2 + kSeedMul + 1u);
		const uint32_t s1 = seed * kSeedMul + kSeedAdd, s2 = s1 * kSeedMul + kSeedAdd;
		const uint32_t s3 = s2 * kSeedMul + kSeedAdd, s4 = s3 * kSeedMul + kSeedAdd;
		uint32x4_t seeds = {s1, s2, s3, s4};
		const uint32x4_t mul4 = vdupq_n_u32(a4), add4 = vdupq_n_u32(c4);
		const float32x4_t three = vdupq_n_f32(3.f);
		uint32x4_t last = seeds;
		// A seed step as a multiply then an add (a vmla would want its sum moved back to the seeds' register, on the
		// wait)
		auto step = [&](uint32x4_t x) {
			uint32x4_t m = vmulq_u32(x, mul4);
			asm("" : "+w"(m));
			return vaddq_u32(m, add4);
		};
		auto block = [&](int32_t at, uint32x4_t sd) {
			const float32x4_t u =
			    vsubq_f32(vreinterpretq_f32_u32(vorrq_u32(vshrq_n_u32(sd, 9), vdupq_n_u32(0x40000000u))), three);
			const float32x4_t driven = vmulq_n_f32(vcvtq_f32_s32(vld1q_s32(from + at)), inGain);
			vst1q_f32(to + at, vaddq_f32(driven, vmulq_n_f32(u, noise)));
		};
		// Eight at a time, two blocks side by side so each fills the other's waits
		for (; k + 8 <= count; k += 8) {
			const uint32x4_t seeds2 = step(seeds);
			const uint32x4_t next = step(seeds2);
			block(k, seeds);
			block(k + 4, seeds2);
			last = seeds2;
			seeds = next;
		}
		if (k + 4 <= count) {
			block(k, seeds);
			last = seeds;
			k += 4;
		}
		seed = vgetq_lane_u32(last, 3);
	}
	for (; k < count; k++) {
		seed = seed * kSeedMul + kSeedAdd;
		to[k] = static_cast<float>(from[k * stride]) * inGain + thermal(seed) * noise;
	}
}

/// Ends an issue slot of the hand scheduled loop below: the compiler's scheduler moves nothing across it
[[gnu::always_inline]] inline void slot() {
	asm volatile("");
}

/// Hides how a value was worked out, so -ffast-math can't regroup the sums it's part of (and the compiler can't fold
/// it into where it's used)
template <typename T>
[[gnu::always_inline]] inline T pin(T x) {
	asm("" : "+w"(x));
	return x;
}

/// A mono buffer through the parallel form: the same sums as tickPar(), scheduled by hand for the A9's in-order FPU,
/// whose next instruction waits whenever the one before it does. The chain is u, the next fed back sum S, the BA662
/// and its divide (57 cycles a sample on the A9's timings); everything else (the state update and output with this u,
/// the next pre, the next input's shares) goes in the gaps between its steps. In tickPar() the next sample's input
/// came at the head of the chain, and the state update and output queued behind the divide; and the compiler's own
/// scheduling, which takes a loop's start as when everything is ready, puts that work back in front of the chain. So
/// the loop is written in the order it should issue, with slot() between steps, and built without the passes that
/// move statements to their uses (tree-ter, tree-sink). The inputs (drive, thermal noise) are worked out before, four
/// at a time; the state update and pre run in NEON lanes, which leaves the VFP registers to the chain. (On the A9's
/// timings: 62 cycles a sample in a run, against tickPar()'s 122.)
[[gnu::noinline, gnu::optimize("no-tree-ter", "no-tree-sink")]] void
runMono(q31_t* s, int32_t n, int32_t stride, const Bruno106Filter::Ramp& rp, int32_t run, const bruno106::Fixed& f,
        float inGain, float outGain, bruno106::State& state) {
	using namespace bruno106;
	float32x4_t sv = {state.s0, state.s1, state.s2, state.s3};
	uint32_t seed = state.seed;
	const float kFb = f.kFb;
	const uint32x2_t lane1 = {0u, ~0u};
	float in[kInPage];
	run = std::min(run, kInPage); // only ever shortens a held cutoff's run past 128 samples
	for (int32_t done = 0; done < n; done += run) {
		const int32_t m = std::min(run, n - done);
		const int32_t page = done % kInPage;
		if (page == 0) {
			fillInputs(in, s, std::min(n - done, kInPage), stride, inGain, f.noise, seed);
		}
		const float* inAt = in + page;
		const Par p = parAt(rp, done, m, f);
		// s' = M s + b u as tickPar() sums it: lanes 0 and 1 are A + b u, lane 2 A + (B + b u), lane 3 (A + B) + b u,
		// A being M's first two columns' share, B (lanes 2 and 3 only) the last two's. A lane's zero terms add exact
		// zeros.
		const float32x4_t c0 = {p.m00, p.m10, p.m20, p.m30};
		const float32x4_t c1 = {0.f, p.m11, p.m21, p.m31};
		const float32x2_t c2 = {p.m22, p.m32};
		const float32x2_t c3 = {0.f, p.m33};
		const float32x4_t bv = {p.b0, p.b1, p.b2, p.b3};
		const float32x4_t pv = {p.p0, p.p1, p.p2, p.p3};
		const float q = p.q, g4 = p.g4, otaD = p.otaD, inD = p.inD;
		auto update = [&](float u) {
			const float32x4_t A = vmlaq_lane_f32(vmulq_lane_f32(c0, vget_low_f32(sv), 0), c1, vget_low_f32(sv), 1);
			const float32x2_t B = vmla_lane_f32(vmul_lane_f32(c2, vget_high_f32(sv), 0), c3, vget_high_f32(sv), 1);
			const float32x4_t bu = vmulq_n_f32(bv, u);
			const float32x2_t X = vadd_f32(vget_high_f32(A), vadd_f32(B, vget_high_f32(bu)));
			const float32x2_t Y = vadd_f32(vadd_f32(vget_high_f32(A), B), vget_high_f32(bu));
			sv = vcombine_f32(vadd_f32(vget_low_f32(A), vget_low_f32(bu)), vbsl_f32(lane1, Y, X));
		};
		// (p0 s0 + p1 s1) + (p2 s2 + p3 s3)
		auto dot = [&]() {
			const float32x4_t ps = vmulq_f32(pv, sv);
			const float32x2_t h = vpadd_f32(vget_low_f32(ps), vget_high_f32(ps));
			return vget_lane_f32(vpadd_f32(h, h), 0);
		};

		// The run's first sample: the state is up to date
		float S = ((p.c0 * vgetq_lane_f32(sv, 0) + p.c1 * vgetq_lane_f32(sv, 1)) + p.c2 * vgetq_lane_f32(sv, 2))
		          + p.h * vgetq_lane_f32(sv, 3); // feedSum()
		float pre = dot();
		float uIn = inAt[0] * inD;
		float otaOut = ba662(inAt[0] * kInputRatio, S, kFb);
		// The BA662's clamp, off the chain: past +-3 it gives +-1 exactly (3 (27 + 9) / (27 + 81)), so u is
		// uIn +- otaD. There the divide is skipped (a branch, taken only while the input drives the BA662 past its
		// knee), its share made 0 and uIn given the +- otaD instead.
		const uint32_t otaDBits = std::bit_cast<uint32_t>(otaD);
		float32x2_t preV = vdup_n_f32(pre);
		for (int32_t i = 1; i < m; i++) {
			// Written in the order it issues; on the left the cycle each step can go on the A9's timings, counted from
			// when the divide before gives otaOut. The chain is marked *.
			// Before otaOut: the state's parts without u, the next input's shares. (Pins keep -ffast-math from
			// regrouping the state's sums.)
			/* -15 */ const float32x4_t A0 = vmulq_lane_f32(c0, vget_low_f32(sv), 0);
			slot();
			/* -13 */ const float32x4_t A1 = vmulq_lane_f32(c1, vget_low_f32(sv), 1);
			slot();
			/* -11 */ const float32x2_t B0 = vmul_lane_f32(c2, vget_high_f32(sv), 0);
			slot();
			/* -10 */ const float32x2_t B1 = vmul_lane_f32(c3, vget_high_f32(sv), 1);
			slot();
			/* -9 */ const float inNext = inAt[i];
			slot();
			/* -8 */ const float32x4_t A = pin(vaddq_f32(A0, A1));
			slot();
			/* -6 */ const float32x2_t B = pin(vadd_f32(B0, B1));
			slot();
			/* -5 */ const float aNext = inNext * kInputRatio;
			slot();
			/* -4 */ const float uInNext = inNext * inD;
			slot();
			/* 0 * */ const float ou = otaD * otaOut;
			slot();
			/* 1 */ const float32x2_t AB = pin(vadd_f32(vget_high_f32(A), B));
			slot();
			/* 5 * */ const float u = pin(uIn + ou);
			slot();
			/* 9 * */ const float qu = q * u;
			slot();
			/* 10 */ const float y4 = S + g4 * u; // one vmla on the A9, which rounds as the multiply and add do
			slot();
			/* 11 */ const float32x4_t uv = vdupq_n_f32(u);
			slot();
			/* 14 * */ S = pin(vget_lane_f32(preV, 0) + qu);
			slot();
			/* 15 */ const float32x4_t bu = vmulq_f32(bv, uv);
			slot();
			/* 18 * */ float x = pin(aNext - S);
			slot();
			/* 20 */ const float32x2_t Xlo = vadd_f32(vget_low_f32(A), vget_low_f32(bu));
			slot();
			/* 21 */ const float32x2_t X0 = pin(vadd_f32(B, vget_high_f32(bu)));
			slot();
			/* 22 * */ x = pin(x * kFb);
			slot();
			/* 23 */ const float32x2_t Y = vadd_f32(AB, vget_high_f32(bu));
			slot();
			/* 24 */ const float o = y4 * outGain;
			slot();
			/* 25 */ const float32x2_t X = vadd_f32(vget_high_f32(A), X0);
			slot();
			/* 27 * */ const float dd2 = x * x;
			slot();
			/* 28 */ const uint32_t xBits = std::bit_cast<uint32_t>(x);
			slot();
			/* 29 */ sv = vcombine_f32(Xlo, vbsl_f32(lane1, Y, X));
			slot();
			/* 31 */ const float32x2_t ov = vdup_n_f32(o);
			slot();
			/* 32 * */ const float den = 27.f + 9.f * dd2;
			slot();
			/* 33 * */ const float t = 27.f + dd2;
			slot();
			/* 34 */ const float32x4_t ps = vmulq_f32(pv, sv);
			slot();
			/* 36 */ const int32x2_t oq = vcvt_n_s32_f32(ov, 31);
			slot();
			/* 37 * */ const float num = x * t;
			slot();
			/* 38 */ const float sgnD = std::bit_cast<float>(otaDBits ^ (xBits & 0x80000000u));
			slot();
			/* 39 */ const float32x2_t h = vpadd_f32(vget_low_f32(ps), vget_high_f32(ps));
			slot();
			/* 40 */ vst1_lane_s32(s, oq, 0);
			slot();
			/* 41 */ const float uInBig = uInNext + sgnD;
			slot();
			/* 42 */ const bool big = (xBits << 1) >= 0x80800000u; // |x| >= 3
			/* 42 * */ otaOut = big ? 0.f : num / den;
			slot();
			/* 43 */ preV = vpadd_f32(h, h);
			slot();
			uIn = big ? uInBig : uInNext;
			s += stride;
		}
		// The run's last sample (otaOut pinned, or the compiler works out otaD otaOut in the loop, right after the
		// divide, where it stalls the loop)
		const float u = uIn + otaD * pin(otaOut);
		storeQ31(s, (S + g4 * u) * outGain);
		s += stride;
		update(u);
	}
	state = {vgetq_lane_f32(sv, 0), vgetq_lane_f32(sv, 1), vgetq_lane_f32(sv, 2), vgetq_lane_f32(sv, 3), seed};
}
} // namespace

void Bruno106Filter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	if (deluge::cpu_meter::variantOn(deluge::cpu_meter::kVarOldBruno)) [[unlikely]] { // TEST ONLY: removed at release
		doFilterOld(startSample, endSample, sampleIncrement);
		return;
	}
	const int32_t n = (sampleIncrement == 1)
	                      ? static_cast<int32_t>(endSample - startSample)
	                      : static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	l.s0 += 1e-20f;
	if (n > 0) {
		const Ramp rp = rampFor(n);
		const int32_t run = (moving(rp.dg1) || moving(rp.dInvDen)) ? bruno106::kParRun : n;
		runMono(startSample, n, sampleIncrement, rp, run, fixed_, inGain_, outGain_ * bruno106::kOutGain, l);
	}
	g1_ = g1Target_;
	invDen_ = invDenTarget_;
}

// TEST ONLY: removed at release. The v1.63 doFilter, for the bench's A/B
void Bruno106Filter::doFilterOld(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	const int32_t n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	const Ramp rp = rampFor(n);
	const bruno106::Fixed f = fixed_;
	const float inGain = inGain_, outGain = outGain_ * bruno106::kOutGain;
	const int32_t run = runLength(rp, n);
	bruno106::State st = l;
	st.s0 += 1e-20f;
	q31_t* s = startSample;
	for (int32_t done = 0; done < n; done += run) {
		const int32_t m = std::min(run, n - done);
		const bruno106::Par p = parAt(rp, done, m, f);
		float S = bruno106::feedSum(st, p);
		for (int32_t i = 0; i < m; i++, s += sampleIncrement) {
			*s = brunoToQ31(bruno106::tickPar(static_cast<float>(*s) * inGain, st, S, p, f) * outGain);
		}
	}
	l = st;
	g1_ = g1Target_;
	invDen_ = invDenTarget_;
}

void Bruno106Filter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	const int32_t n = static_cast<int32_t>((endSample - startSample) >> 1);
	const Ramp rp = rampFor(n);
	const bruno106::Fixed f = fixed_;
	const float inGain = inGain_, outGain = outGain_ * bruno106::kOutGain;
	const int32_t run = runLength(rp, n);
	bruno106::State sl = l;
	bruno106::State sr = r;
	sl.s0 += 1e-20f;
	sr.s0 += 1e-20f;
	q31_t* s = startSample;
	for (int32_t done = 0; done < n; done += run) {
		const int32_t m = std::min(run, n - done);
		const bruno106::Par p = parAt(rp, done, m, f);
		float Sl = bruno106::feedSum(sl, p);
		float Sr = bruno106::feedSum(sr, p);
		for (int32_t i = 0; i < m; i++, s += 2) {
			s[0] = brunoToQ31(bruno106::tickPar(static_cast<float>(s[0]) * inGain, sl, Sl, p, f) * outGain);
			s[1] = brunoToQ31(bruno106::tickPar(static_cast<float>(s[1]) * inGain, sr, Sr, p, f) * outGain);
		}
	}
	l = sl;
	r = sr;
	g1_ = g1Target_;
	invDen_ = invDenTarget_;
}

void Bruno106Filter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement,
                                      FeedbackChannel& fb, q31_t gain) {
	const int32_t n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	const Ramp rp = rampFor(n);
	const bruno106::Fixed f = fixed_;
	const float inGain = inGain_, outGain = outGain_ * bruno106::kOutGain;
	const int32_t run = runLength(rp, n);
	bruno106::State st = l;
	st.s0 += 1e-20f;
	bruno106::Par p;
	float S = 0.f;
	int32_t done = 0, left = 0;
	feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) {
		if (left == 0) {
			left = std::min(run, n - done);
			p = parAt(rp, done, left, f);
			S = bruno106::feedSum(st, p);
			done += left;
		}
		left--;
		return brunoToQ31(bruno106::tickPar(static_cast<float>(in) * inGain, st, S, p, f) * outGain);
	});
	l = st;
	g1_ = g1Target_;
	invDen_ = invDenTarget_;
}

void Bruno106Filter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                            FeedbackChannel& fbR, q31_t gain) {
	const int32_t n = static_cast<int32_t>((endSample - startSample) >> 1);
	const Ramp rp = rampFor(n);
	const bruno106::Fixed f = fixed_;
	const float inGain = inGain_, outGain = outGain_ * bruno106::kOutGain;
	const int32_t run = runLength(rp, n);
	bruno106::State sl = l;
	bruno106::State sr = r;
	sl.s0 += 1e-20f;
	sr.s0 += 1e-20f;
	bruno106::Par p;
	float Sl = 0.f, Sr = 0.f;
	int32_t done = 0, left = 0;
	feedbackLoopStereo(
	    startSample, endSample, fbL, fbR, gain,
	    [&](q31_t in) {
		    if (left == 0) { // left runs first on each sample, then right uses the same coefficients
			    left = std::min(run, n - done);
			    p = parAt(rp, done, left, f);
			    Sl = bruno106::feedSum(sl, p);
			    Sr = bruno106::feedSum(sr, p);
			    done += left;
		    }
		    left--;
		    return brunoToQ31(bruno106::tickPar(static_cast<float>(in) * inGain, sl, Sl, p, f) * outGain);
	    },
	    [&](q31_t in) {
		    return brunoToQ31(bruno106::tickPar(static_cast<float>(in) * inGain, sr, Sr, p, f) * outGain);
	    });
	l = sl;
	r = sr;
	g1_ = g1Target_;
	invDen_ = invDenTarget_;
}

} // namespace deluge::dsp::filter
