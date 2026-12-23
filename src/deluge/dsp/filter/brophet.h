/*
 * BROPHET filter: the "old" filter of Pro-54, Cmajor's port of Native Instruments' Pro-53.
 *
 * Portions Copyright (C) 2024 Cmajor Software Ltd (Pro-54, GPL-3.0), originally Native Instruments' Pro-53.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: the filter alone, lowpass only, with the Deluge's cutoff, resonance and drive. Not
 * affiliated with or endorsed by Native Instruments, Cmajor Software or Sequential.
 */

#pragma once

#include "dsp/filter/filter.h"
#include "util/fixedpoint.h"
#include <arm_neon.h>
#include <bit>

namespace deluge::dsp::filter {

/// Two cascaded state variable stages (24 dB), the resonance on both, the output fed back to the input through a soft
/// clipper, and a sub-audio DC blocker on the output. Its passband drops as the resonance rises, as Pro-53's does.
/// Runs in float, with the signal in units of 2^27 (a loud oscillator). Cutoff ramps across each buffer.
class BrophetFilter : public Filter<BrophetFilter> {
public:
	BrophetFilter() = default;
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

	/// One channel's state. All zeros is a valid start.
	struct State {
		float bpf, lpf;   ///< First stage
		float nbpf, nlpf; ///< Second stage
		float sat;        ///< The fed back output, after the soft clipper
		float dc;         ///< The DC blocker's running low pass
	};

	/// Coefficients for one sample: the stages' frequencies (2 pi fc / fs, clamped for stability)
	struct Coefs {
		float f, fn;
	};

	/// min / max through NEON: no compare, so no wait for the compare's flags (VFP has no scalar min or max)
	[[gnu::always_inline]] static inline float fastClamp(float x, float lo, float hi) {
		return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), vdup_n_f32(hi)), 0);
	}

	/// The filter on one sample, in Pro-54's units (a loud oscillator about 1)
	[[gnu::always_inline]] static inline float tick(float in, State& s, Coefs c, float d, float dn) {
		const float x = in - s.sat;
		float hpf = x - (s.bpf * d + s.lpf);
		s.bpf += hpf * c.f;
		s.lpf += s.bpf * c.f + 1.0e-7f;
		const float notch = s.lpf - s.nbpf;
		hpf = notch * dn - s.nlpf;
		s.nbpf += hpf * c.fn;
		s.nlpf += s.nbpf * c.fn;
		const float y = s.nlpf;
		// Soft clipper on the fed back output: a parabola up to 4, flat beyond (Pro-54's two branches as one)
		const float yc = fastClamp(y, -4.f, 4.f);
		s.sat = 0.13335f * yc * (1.f - 0.125f * std::fabs(yc));
		const float out = y - s.dc;
		s.dc += out * kDcCoef;
		return out;
	}

	/// The two stages solved for a run of samples with their frequencies held. Both stages are linear in the input
	/// x = in - sat, so the output is y = Y0 + G x, Y0 what the states alone give, and the next sample's Y0 a sum of
	/// the states and x. A sample then waits only on its own clipper and one multiply-add (tick() waits on all six
	/// integrator steps): about a third of tick()'s chain on the A9.
	struct Par {
		float a11, a12, a21, a22; ///< First stage: bpf' = a11 bpf + a12 lpf + f x, lpf' = a21 bpf + a22 lpf + f^2 x
		float f, f2;
		float fd2, a33, a34; ///< Second stage: nbpf' = fd2 lpf' + a33 nbpf + a34 nlpf, nlpf' = nlpf + fn nbpf'
		float fn;
		float r0, r1, r2, r3, rx, rc; ///< The next sample's Y0 = r.s + rx x + rc
		float g;                      ///< G
	};

	/// The coefficients at stage frequencies c and the dampings
	static Par parFor(Coefs c, float d, float dn) {
		Par p;
		const float f = c.f, fn = c.fn;
		p.f = f;
		p.f2 = f * f;
		p.a11 = 1.f - f * d;
		p.a12 = -f;
		p.a21 = f * p.a11;
		p.a22 = 1.f - p.f2;
		p.fn = fn;
		p.fd2 = fn * dn;
		p.a33 = 1.f - p.fd2;
		p.a34 = -fn;
		// Y0 of a state (as the sample's output with x = 0): fn fd2 lpf' + a33' nbpf ... written out
		const float y0bpf = fn * p.fd2 * p.a21, y0lpf = fn * p.fd2 * p.a22, y0nbpf = fn * p.a33,
		            y0nlpf = 1.f + fn * p.a34;
		const float y0c = fn * p.fd2 * 1.0e-7f;
		p.g = fn * p.fd2 * p.f2;
		// The states one sample on, as sums of these states, x and a constant (the 1e-7)
		const float A[4][4] = {{p.a11, p.a12, 0.f, 0.f},
		                       {p.a21, p.a22, 0.f, 0.f},
		                       {p.fd2 * p.a21, p.fd2 * p.a22, p.a33, p.a34},
		                       {fn * p.fd2 * p.a21, fn * p.fd2 * p.a22, fn * p.a33, 1.f + fn * p.a34}};
		const float ax[4] = {f, p.f2, p.fd2 * p.f2, fn * p.fd2 * p.f2};
		const float ac[4] = {0.f, 1.0e-7f, p.fd2 * 1.0e-7f, fn * p.fd2 * 1.0e-7f};
		const float y0[4] = {y0bpf, y0lpf, y0nbpf, y0nlpf};
		float r[4] = {0.f, 0.f, 0.f, 0.f};
		float rx = 0.f, rc = y0c;
		for (int32_t k = 0; k < 4; k++) {
			for (int32_t j = 0; j < 4; j++) {
				r[j] += y0[k] * A[k][j];
			}
			rx += y0[k] * ax[k];
			rc += y0[k] * ac[k];
		}
		p.r0 = r[0], p.r1 = r[1], p.r2 = r[2], p.r3 = r[3], p.rx = rx, p.rc = rc;
		return p;
	}

	/// parFor() for this filter's own coefficients, whose two stages always share their frequency and damping (fmax_
	/// and fnmax_, d_ and dn_ are set together, so c.f == c.fn and d == dn): the same values from the same operations,
	/// with each term the two stages share worked out once (y0nbpf is a21, y0nlpf a22, a33 a11, a34 a12, and so on)
	[[gnu::always_inline]] static inline Par parForSame(float f, float d) {
		Par p;
		p.f = f;
		p.f2 = f * f;
		p.a11 = 1.f - f * d;
		p.a12 = -f;
		p.a21 = f * p.a11;
		p.a22 = 1.f - p.f2;
		p.fn = f;
		p.fd2 = f * d;
		p.a33 = p.a11;
		p.a34 = p.a12;
		const float k = f * p.fd2; // fn fd2
		const float y0bpf = k * p.a21, y0lpf = k * p.a22, y0nbpf = p.a21, y0nlpf = p.a22;
		const float y0c = k * 1.0e-7f;
		p.g = k * p.f2;
		// parFor()'s sums over the rows of A without its zero terms (adding a zero product changes nothing), in its
		// order
		const float fd2a21 = p.fd2 * p.a21, fd2a22 = p.fd2 * p.a22;
		p.r0 = ((y0bpf * p.a11 + y0lpf * p.a21) + y0nbpf * fd2a21) + y0nlpf * y0bpf;
		p.r1 = ((y0bpf * p.a12 + y0lpf * p.a22) + y0nbpf * fd2a22) + y0nlpf * y0lpf;
		p.r2 = y0nbpf * p.a33 + y0nlpf * y0nbpf;
		p.r3 = y0nbpf * p.a34 + y0nlpf * y0nlpf;
		p.rx = ((y0bpf * f + y0lpf * p.f2) + y0nbpf * (p.fd2 * p.f2)) + y0nlpf * p.g;
		p.rc = ((y0c + y0lpf * 1.0e-7f) + y0nbpf * (p.fd2 * 1.0e-7f)) + y0nlpf * y0c;
		return p;
	}

	/// Y0 for a channel's states at these coefficients (a run's first sample)
	[[gnu::always_inline]] static inline float y0For(const State& s, const Par& p) {
		return p.fn * p.fd2 * (p.a21 * s.bpf + p.a22 * s.lpf + 1.0e-7f) + p.fn * p.a33 * s.nbpf
		       + (1.f + p.fn * p.a34) * s.nlpf;
	}

	/// tick() in the parallel form: y0 carries Y0 from the sample before (y0For() at a run's start)
	[[gnu::always_inline]] static inline float tickPar(float in, State& s, float& y0, const Par& p) {
		const float x = in - s.sat;
		// The chain: the output, its clipper
		const float y = y0 + p.g * x;
		const float yc = fastClamp(y, -4.f, 4.f);
		s.sat = yc * (0.13335f - (0.13335f * 0.125f) * std::fabs(yc));
		// Off it: the states, the next Y0, the DC blocker
		const float bpf = s.bpf, lpf = s.lpf, nbpf = s.nbpf, nlpf = s.nlpf;
		y0 = ((p.r0 * bpf + p.r1 * lpf) + (p.r2 * nbpf + p.r3 * nlpf)) + (p.rx * x + p.rc);
		s.bpf = (p.a11 * bpf + p.a12 * lpf) + p.f * x;
		s.lpf = (p.a21 * bpf + p.a22 * lpf) + (p.f2 * x + 1.0e-7f);
		s.nbpf = (p.fd2 * s.lpf + p.a33 * nbpf) + p.a34 * nlpf;
		s.nlpf = nlpf + p.fn * s.nbpf;
		const float out = y - s.dc;
		s.dc += out * kDcCoef;
		return out;
	}

	/// Drive: the input pushed into a soft clipper (tanh-like) whose ceiling rises with the drive, so a driven filter
	/// also runs hot into its own fed back clipper. wet fades the clipper in over the knob's first eighth.
	[[gnu::always_inline]] static inline float driveIn(float x, float ceil, float invCeil, float wet) {
		const float u = fastClamp(x * invCeil, -3.f, 3.f); // the curve reaches 1 at 3
		const float u2 = u * u;
		const float sat = u * (27.f + u2) / (27.f + 9.f * u2);
		return x + wet * (sat * ceil - x);
	}

	/// The stage frequencies for a cutoff (2 pi fc / fs) at this filter's resonance
	[[nodiscard]] Coefs coefsFor(float w) const {
		Coefs c;
		c.f = std::clamp(w, 0.f, fmax_);
		c.fn = std::clamp(w, 0.f, fnmax_);
		return c;
	}
	/// coefsFor() clamping through NEON (no float compare, so no wait for its flags): the same for any cutoff (0 or
	/// more)
	[[nodiscard]] Coefs coefsForNoFlags(float w) const {
		Coefs c;
		c.f = fastClamp(w, 0.f, fmax_);
		c.fn = fastClamp(w, 0.f, fnmax_);
		return c;
	}
	/// x != 0 as an integer test (a float compare waits for the FPU's flags on the A9)
	[[gnu::always_inline]] static inline bool nonZeroF(float x) { return (std::bit_cast<uint32_t>(x) << 1) != 0u; }

	/// The DC blocker: about 0.8 Hz, as Pro-54 (pitchToFreq(-40) * 2 pi / 44100)
	static constexpr float kDcCoef = 1.1586e-4f;

private:
	template <typename Loop>
	[[gnu::always_inline]] inline void ramp(int32_t numSamples, Loop&& loop);
	/// Samples a coefficient set holds for in the parallel form while the cutoff moves
	static constexpr int32_t kRun = 8;
	template <bool kDrive>
	void runMono(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement);
	/// The parallel form over m samples (x in, the outputs out, in place): runMono()'s loop
	template <bool kDrive>
	static void runPar(float* x, int32_t m, State& st, float& y0, const Par& p, float ceil, float invCeil, float wet);
	template <bool kDrive>
	void runStereo(q31_t* startSample, q31_t* endSample);
	template <bool kDrive>
	void runMonoFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
	                     q31_t gain);
	template <bool kDrive>
	void runStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL, FeedbackChannel& fbR,
	                       q31_t gain);

	State l;
	State r;
	float w_;       ///< Cutoff the last buffer ended on
	float wTarget_; ///< Cutoff this buffer ramps to
	float d_, dn_;  ///< Damping of each stage
	float fmax_, fnmax_;
	float inGain_;               ///< Drive, times q31 to Pro-54 units
	float ceil_, invCeil_, wet_; ///< The drive clipper's ceiling (Pro-54 units) and how much of it is heard
	float outGain_; ///< Back to q31 (as q31_from_float takes it, 1 = full scale), less the drive, and the passband at
	                ///< no resonance brought back to unity
	bool primed_;   ///< w_ holds a cutoff (false after a reset: the first buffer starts at its target)
	/// setConfig()'s inputs last time: unchanged, its exp2s, arctangent and divide are skipped (as BroogFilter does)
	bool cached_ = false;
	q31_t lastFrequency_ = 0, lastResonance_ = 0, lastMorph_ = 0;
};

} // namespace deluge::dsp::filter
