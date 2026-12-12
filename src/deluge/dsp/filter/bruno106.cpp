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

/// Samples worked out at a time: the inputs go into a page before the filter loop and its outputs back out after (the
/// Deluge renders at most 128 samples at once, so a buffer is one page)
constexpr int32_t kPage = 128;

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
		auto block = [&](int32_t at, uint32x4_t sd) {
			const float32x4_t u =
			    vsubq_f32(vreinterpretq_f32_u32(vorrq_u32(vshrq_n_u32(sd, 9), vdupq_n_u32(0x40000000u))), three);
			const float32x4_t driven = vmulq_n_f32(vcvtq_f32_s32(vld1q_s32(from + at)), inGain);
			vst1q_f32(to + at, vaddq_f32(driven, vmulq_n_f32(u, noise)));
		};
		// Eight at a time, two blocks side by side so each fills the other's waits
		for (; k + 8 <= count; k += 8) {
			const uint32x4_t seeds2 = vmlaq_u32(add4, seeds, mul4);
			const uint32x4_t next = vmlaq_u32(add4, seeds2, mul4);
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
		seed = vgetq_lane_u32(last, 3); // once a page: the only NEON to core move here
	}
	for (; k < count; k++) {
		seed = seed * kSeedMul + kSeedAdd;
		to[k] = static_cast<float>(from[k * stride]) * inGain + thermal(seed) * noise;
	}
}

/// count outputs (y4, as tickPar() returns it) times outGain, to q31 as q31_from_float() makes them (round toward
/// zero, saturating): four at a time in NEON when the samples are next to each other
[[gnu::noinline]] void storeOutputs(q31_t* to, const float* from, int32_t count, int32_t stride, float outGain) {
	int32_t k = 0;
	if (stride == 1) {
		for (; k + 4 <= count; k += 4) {
			vst1q_s32(to + k, vcvtq_n_s32_f32(vmulq_n_f32(vld1q_f32(from + k), outGain), 31));
		}
	}
	for (; k < count; k++) {
		to[k * stride] = q31_from_float(from[k] * outGain);
	}
}

/// count samples of the parallel form, in place: in[] holds tickPar()'s inputs (noise added), and gets its returns
/// (y4). The same sums as tickPar(), less the noise; a plain scalar loop, the state and coefficients in VFP registers,
/// nothing moved to or from the integer core inside it, and the order left to the compiler's scheduler. (The clamp is
/// tickPar()'s own, through NEON, as v1.63.)
[[gnu::always_inline]] inline void tickRun(float* io, int32_t count, bruno106::State& st, float& Sio,
                                           const bruno106::Par& p, float kFb) {
	using namespace bruno106;
	float s0 = st.s0, s1 = st.s1, s2 = st.s2, s3 = st.s3, S = Sio;
	for (int32_t i = 0; i < count; i++) {
		const float in = io[i];
		// The chain: the BA662, its divide, then u
		const float dd = clampF((in * kInputRatio - S) * kFb, -3.f, 3.f);
		const float dd2 = dd * dd;
		const float otaOut = dd * (27.f + dd2) / (27.f + 9.f * dd2);
		// Off the chain: the next fed back sum without this sample's u, and the input's share of u
		const float pre = (p.p0 * s0 + p.p1 * s1) + (p.p2 * s2 + p.p3 * s3);
		const float uIn = in * p.inD;
		const float u = uIn + p.otaD * otaOut;
		io[i] = S + p.g4 * u;
		S = pre + p.q * u;
		const float n0 = p.m00 * s0 + p.b0 * u;
		const float n1 = (p.m10 * s0 + p.m11 * s1) + p.b1 * u;
		const float n2 = (p.m20 * s0 + p.m21 * s1) + (p.m22 * s2 + p.b2 * u);
		const float n3 = (p.m30 * s0 + p.m31 * s1) + (p.m32 * s2 + p.m33 * s3) + p.b3 * u;
		s0 = n0, s1 = n1, s2 = n2, s3 = n3;
	}
	st.s0 = s0, st.s1 = s1, st.s2 = s2, st.s3 = s3;
	Sio = S;
}

/// A mono buffer through the parallel form, as v1.63's doFilter, in three passes a page: the inputs (q31 to float,
/// drive, thermal noise) in NEON, then the filter's recurrence as a plain float in, float out scalar loop, then the
/// outputs (gain, float to q31) in NEON. In v1.63 every sample moved its input, its noise and its output between the
/// integer core and the FPU, and on the A9 each move from the FPU back to the core waits for the FPU to catch up.
[[gnu::noinline]] void runScalar(q31_t* s, int32_t n, int32_t stride, const Bruno106Filter::Ramp& rp, int32_t run,
                                 const bruno106::Fixed& f, float inGain, float outGain, bruno106::State& st) {
	float buf[kPage];
	bruno106::Par p;
	float S = 0.f;
	int32_t done = 0, left = 0; // samples done in the buffer; samples left in the run
	while (done < n) {
		const int32_t m = std::min(n - done, kPage);
		q31_t* const at = s + done * stride;
		fillInputs(buf, at, m, stride, inGain, f.noise, st.seed);
		for (int32_t j = 0; j < m;) {
			if (left == 0) {
				left = std::min(run, n - done - j);
				p = parAt(rp, done + j, left, f);
				S = bruno106::feedSum(st, p);
			}
			const int32_t k = std::min(left, m - j);
			tickRun(buf + j, k, st, S, p, f.kFb);
			j += k;
			left -= k;
		}
		storeOutputs(at, buf, m, stride, outGain);
		done += m;
	}
}
} // namespace

void Bruno106Filter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	// TEST ONLY: removed at release (the bench's A/B: cpu_meter::kVarBrunoA picks v1.63's filter loop)
	if (deluge::cpu_meter::variantOn(deluge::cpu_meter::kVarBrunoA)) [[unlikely]] {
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
		runScalar(startSample, n, sampleIncrement, rp, run, fixed_, inGain_, outGain_ * bruno106::kOutGain, l);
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
