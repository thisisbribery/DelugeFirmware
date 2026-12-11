/*
 * BRUNO106 filter core: the IR3109 four pole OTA filter of Ultramaster KR-106.
 *
 * Portions Copyright (C) 2026 Karl LaRocca (Ultramaster KR-106, kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version of KR106VCF_OPTIMIZED.h: run at 1x only, the Juno-106 resonance curve only, and the
 * per sample maths rearranged to cut its divides from about 13 to 5 with the same result (the soft clipper and its
 * slope share one denominator, the Newton step's divide folds into one, the pitch compensation needs no divide).
 * Not affiliated with or endorsed by Roland.
 *
 * No Deluge headers: the host test builds this too.
 */

#pragma once

#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <cstdint>

namespace deluge::dsp::filter::bruno106 {

constexpr float kDirectGain = 0.142f; ///< The osc mix straight to the filter input (10K)
constexpr float kInputRatio = 0.065f; ///< The osc mix into the BA662's + input, against the fed back output
constexpr float kOta = 0.35f;         ///< Each stage's OTA drive
constexpr float kInvOta = 1.f / kOta;
constexpr float kOutGain = 8.59f; ///< The four poles' passband makeup: kDirectGain x this = 1.22

/// min / max through NEON: no compare, so no wait for the compare's flags (VFP has no scalar min or max)
[[gnu::always_inline]] inline float clampF(float x, float lo, float hi) {
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), vdup_n_f32(hi)), 0);
}

/// One channel's state. All zeros is a valid start (the noise seed is set by reset()).
struct State {
	float s0, s1, s2, s3; ///< The integrators
	uint32_t seed;        ///< Thermal noise, which seeds self oscillation from silence
};

/// What stays put across a buffer
struct Fixed {
	float k;           ///< Resonance feedback
	float kFb, invKFb; ///< The feedback OTA's drive and its inverse
	float noise;       ///< Thermal noise level
};

/// KR-106's resonance slider (0 to 1) to feedback, Juno-106 curve: k reaches 4 just past 0.9 to self oscillate
inline float resKJ106(float r) {
	float k = r * (4.6265f + r * (4.3866f + r * (-8.9869f + r * 3.3902f)));
	if (r > 0.7f) {
		const float knee = (r - 0.7f) * (1.f / 0.3f);
		k += std::min(knee * knee * 1.2f, 0.35f);
	}
	const float boost = std::max(0.f, (r - 0.898f) * (0.17f / 0.102f));
	return k * (1.f + boost);
}

/// What depends on the resonance alone: worked out when it moves, not when only the cutoff does
struct ResCache {
	float k0;          ///< Feedback before the fade near Nyquist
	float expM;        ///< The peak pull correction at k0
	float kFb, invKFb; ///< The feedback OTA's drive at k0
};

/// KR-106's peak pull correction, fitted on hardware: fades in to k = 1 and out from k = 3.7 to 4.4
inline float peakPull(float k) {
	const float kFit = std::clamp(k, 0.f, 5.f);
	float logM = 0.20646f + kFit * (-0.04140f + kFit * (0.00602f - kFit * 0.00127f));
	if (k < 1.f) {
		logM *= std::max(k, 0.f);
	}
	if (k > 3.7f) {
		logM *= std::min(1.f, std::max(0.f, (4.4f - k) * (1.f / 0.7f)));
	}
	return expf(logM);
}

inline ResCache resCache(float res) {
	ResCache c;
	c.k0 = resKJ106(res);
	c.expM = peakPull(c.k0);
	c.kFb = 4.2f * std::clamp(c.k0 - 2.5f, 0.3f, 1.f);
	c.invKFb = 1.f / c.kFb;
	return c;
}

/// The coefficients for a cutoff, given the resonance's. frq is the cutoff over Nyquist (0 to 1), g its
/// tan(frq pi / 2). Writes the fixed ones, returns g1 = g / (1 + g) after the peak pull correction; invDen from that.
inline float freqCoefs(float frq, float g, const ResCache& rc, Fixed& f, float& invDen) {
	float k = rc.k0, expM = rc.expM, kFb = rc.kFb, invKFb = rc.invKFb;
	// At 1x a resonant peak near Nyquist folds: fade the resonance out from 0.7 to 0.9 of Nyquist
	if (frq > 0.7f) {
		k *= std::max(1.f - (frq - 0.7f) * 5.f, 0.f);
		expM = peakPull(k);
		kFb = 4.2f * std::clamp(k - 2.5f, 0.3f, 1.f);
		invKFb = 1.f / kFb;
	}
	g = std::min(std::min(g, 4.1652998f) * expM, 10.f); // tan(0.85 pi / 2): where the integrators stay well behaved
	const float g1 = g / (1.f + g);
	const float g1sq = g1 * g1;
	invDen = 1.f / (1.f + k * g1sq * g1sq);
	f.k = k;
	f.kFb = kFb;
	f.invKFb = invKFb;
	return g1;
}

/// Both at once (the host tests use this)
inline float coefs(float frq, float g, float res, Fixed& f, float& invDen) {
	return freqCoefs(frq, g, resCache(res), f, invDen);
}

/// The thermal noise level for the filter's state now: bigger when quiet, so it seeds self oscillation, and too small
/// to hear once there's signal. (KR-106 also follows the input level; the state carries it a buffer later.)
inline float noiseFor(const State& s) {
	const float energy = std::fabs(s.s0) + std::fabs(s.s1) + std::fabs(s.s2) + std::fabs(s.s3);
	return 1e-2f / (1.f + energy * 1000.f);
}

/// One OTA-C stage: solves y = s + g tanh(x - y) by one Newton step from the linear estimate. h = 1 - g1.
/// KR-106's NLStage with the clipper, its slope and the Newton divide sharing one denominator.
[[gnu::always_inline]] inline float stage(float& s, float x, float g1, float h) {
	float y = s + g1 * (x - s);
	const float sd = clampF((x - y) * kOta, -3.f, 3.f); // the curve is flat at 1 beyond 3, and so is KR-106's
	const float x2 = sd * sd;
	const float d = 27.f + 9.f * x2;
	const float num = h * (y - s) * d * d - g1 * sd * (27.f + x2) * d * kInvOta;
	const float den = h * d * d + g1 * 27.f * (27.f - 3.f * x2);
	y -= num / den;
	s = 2.f * y - s;
	return y;
}

/// One sample as the Deluge runs it, in KR-106's units (a full saw 0.6). g1 and invDen ramp across a buffer; f holds
/// still. KR-106's BA662 feedback OTA as it is (the resonance, its compression and self oscillation), with the four
/// IR3109 stages linear: their saturation only shows when driven hot, and solving it per stage cost four times the
/// rest of the voice on the Deluge (see tickFull). With linear stages there is no saturation to pull the pitch, so no
/// pitch compensation either.
[[gnu::always_inline]] inline float tick(float in, State& st, float g1, float invDen, const Fixed& f) {
	st.seed = st.seed * 196314165u + 907633515u;
	union {
		uint32_t u;
		float fl;
	} n;
	n.u = (st.seed >> 9) | 0x40000000u;
	in += (n.fl - 3.f) * f.noise;

	st.s0 += 1e-20f;
	const float h = 1.f - g1;
	const float g1sq = g1 * g1;
	// The cascade's output with no input: what the fed back path sees before this sample's input arrives
	const float S = h * ((st.s0 * g1 + st.s1) * g1sq + st.s2 * g1 + st.s3);

	const float dd = clampF((in * kInputRatio - S) * f.kFb, -3.f, 3.f);
	const float dd2 = dd * dd;
	const float otaOut = dd * (27.f + dd2) / (27.f + 9.f * dd2) * f.invKFb;
	const float u = (in * kDirectGain + f.k * otaOut) * invDen;

	// Four trapezoidal one poles. Each output is the next one's input; the states update off that path.
	const float y1 = st.s0 + g1 * (u - st.s0);
	const float y2 = st.s1 + g1 * (y1 - st.s1);
	const float y3 = st.s2 + g1 * (y2 - st.s2);
	const float y4 = st.s3 + g1 * (y3 - st.s3);
	st.s0 = 2.f * y1 - st.s0;
	st.s1 = 2.f * y2 - st.s1;
	st.s2 = 2.f * y3 - st.s2;
	st.s3 = 2.f * y4 - st.s3;
	return y4 * kOutGain;
}

/// The four linear stages solved side by side. With the stage gain held, the cascade is linear in its states s and the
/// OTA's output u: each stage's next state is M s + b u, its output y4 = S + g1^4 u, and the next sample's fed back sum
/// S' = m.s + Q u. So the only maths waiting on the sample before is the BA662 (one divide) and two multiply-adds, not
/// the four stages one after another: about a third of tick()'s chain on the A9. The stage gain and invDen step every
/// kParRun samples (tick() ramps them every sample), each run at the ramp's value in its middle.
constexpr int32_t kParRun = 8;

/// Everything a run of samples needs, from g1 and invDen
struct Par {
	float m00, m10, m11, m20, m21, m22, m30, m31, m32, m33; ///< M, lower triangular
	float b0, b1, b2, b3;                                   ///< b
	float c0, c1, c2;                                       ///< S = c.s (c3 = h)
	float p0, p1, p2, p3;                                   ///< m: S' = p.s + Q u
	float q, g4, h;
	float inD;  ///< kDirectGain invDen: the input's share of u
	float otaD; ///< k invKFb invDen: the OTA's share of u
};

inline Par parFor(float g1, float invDen, const Fixed& f) {
	Par p;
	const float g2 = g1 * g1, g3 = g2 * g1, g4 = g2 * g2, h = 1.f - g1;
	const float d = 2.f * h - 1.f, e1 = 2.f * h * g1, e2 = 2.f * h * g2, e3 = 2.f * h * g3;
	// s_k' = 2 y_k - s_k, y_k = h sum_{j<=k} g1^(k-j) s_j + g1^(k+1) u
	p.m00 = d;
	p.m10 = e1, p.m11 = d;
	p.m20 = e2, p.m21 = e1, p.m22 = d;
	p.m30 = e3, p.m31 = e2, p.m32 = e1, p.m33 = d;
	p.b0 = 2.f * g1, p.b1 = 2.f * g2, p.b2 = 2.f * g3, p.b3 = 2.f * g4;
	p.c0 = h * g3, p.c1 = h * g2, p.c2 = h * g1, p.h = h;
	// m = c M, Q = c.b
	p.p0 = p.c0 * p.m00 + p.c1 * p.m10 + p.c2 * p.m20 + h * p.m30;
	p.p1 = p.c1 * p.m11 + p.c2 * p.m21 + h * p.m31;
	p.p2 = p.c2 * p.m22 + h * p.m32;
	p.p3 = h * p.m33;
	p.q = p.c0 * p.b0 + p.c1 * p.b1 + p.c2 * p.b2 + h * p.b3;
	p.g4 = g4;
	p.inD = kDirectGain * invDen;
	p.otaD = f.k * f.invKFb * invDen;
	return p;
}

/// S for a channel's states at these coefficients (a run's first sample)
[[gnu::always_inline]] inline float feedSum(const State& st, const Par& p) {
	return p.c0 * st.s0 + p.c1 * st.s1 + p.c2 * st.s2 + p.h * st.s3;
}

/// One sample of the parallel form: as tick(), S being the fed back sum for this sample (from feedSum(), or the last
/// sample's return through S). Returns y4 (kOutGain not applied).
[[gnu::always_inline]] inline float tickPar(float in, State& st, float& S, const Par& p, const Fixed& f) {
	st.seed = st.seed * 196314165u + 907633515u;
	union {
		uint32_t u;
		float fl;
	} n;
	n.u = (st.seed >> 9) | 0x40000000u;
	in += (n.fl - 3.f) * f.noise;

	const float s0 = st.s0, s1 = st.s1, s2 = st.s2, s3 = st.s3;
	// Off the chain: the next fed back sum without this sample's u, and the input's share of u
	const float pre = (p.p0 * s0 + p.p1 * s1) + (p.p2 * s2 + p.p3 * s3);
	const float uIn = in * p.inD;

	// The chain: the BA662, its divide, then u
	const float dd = clampF((in * kInputRatio - S) * f.kFb, -3.f, 3.f);
	const float dd2 = dd * dd;
	const float otaOut = dd * (27.f + dd2) / (27.f + 9.f * dd2);
	const float u = uIn + p.otaD * otaOut;

	const float y4 = S + p.g4 * u;
	S = pre + p.q * u;
	st.s0 = p.m00 * s0 + p.b0 * u;
	st.s1 = (p.m10 * s0 + p.m11 * s1) + p.b1 * u;
	st.s2 = (p.m20 * s0 + p.m21 * s1) + (p.m22 * s2 + p.b2 * u);
	st.s3 = (p.m30 * s0 + p.m31 * s1) + (p.m32 * s2 + p.m33 * s3) + p.b3 * u;
	return y4;
}

/// One sample with KR-106's nonlinear stages, each solved by a Newton step (kept for the host comparison: too heavy for
/// the Deluge, about 1 us a voice)
[[gnu::always_inline]] inline float tickFull(float in, State& st, float g1, float invDen, const Fixed& f) {
	st.seed = st.seed * 196314165u + 907633515u;
	union {
		uint32_t u;
		float fl;
	} n;
	n.u = (st.seed >> 9) | 0x40000000u;
	in += (n.fl - 3.f) * f.noise;

	st.s0 += 1e-20f;
	const float g1sq = g1 * g1;
	const float S = (1.f - g1) * (st.s0 * g1sq * g1 + st.s1 * g1sq + st.s2 * g1 + st.s3);

	// The BA662: input and fed back output share its differential pair
	const float dd = clampF((in * kInputRatio - S) * f.kFb, -3.f, 3.f);
	const float dd2 = dd * dd;
	const float otaOut = dd * (27.f + dd2) / (27.f + 9.f * dd2) * f.invKFb;
	const float u = (in * kDirectGain + f.k * otaOut) * invDen;

	// Pitch held as the stages saturate in self oscillation: g1 / max(1 / sqrt(1 + 0.6 a^2), 0.65), at most 0.98
	const float a = st.s3;
	const float m = std::min(sqrtf(1.f + 0.6f * a * a), 1.f / 0.65f);
	const float gN = std::min(g1 * m, 0.98f);
	const float h = 1.f - gN;

	const float y1 = stage(st.s0, u, gN, h);
	const float y2 = stage(st.s1, y1, gN, h);
	const float y3 = stage(st.s2, y2, gN, h);
	const float y4 = stage(st.s3, y3, gN, h);
	return y4 * kOutGain;
}

} // namespace deluge::dsp::filter::bruno106
