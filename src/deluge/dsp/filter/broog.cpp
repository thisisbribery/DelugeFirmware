/*
 * BROOG filter: the transistor ladder of a 1970s three oscillator monosynth, after Idle Foundry's CA-72.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The laws are CA-72's light.rs `laws` (EMPHASIS's loop gains through its knob's taper, the corner, the passband,
 * the ring's level, the input pair's DRIVE and BIAS, the DRIVE ceiling), tabled at 44.1 kHz. Not affiliated with or
 * endorsed by Idle Foundry or Moog Music.
 */

#include "dsp/filter/broog.h"
#include "dsp/drum_synth/broog.h"
#include "util/functions.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>

namespace deluge::dsp::filter {

namespace {

constexpr float kUnit = 134217728.f; // 2^27: a full sawtooth at VOLUME 10
constexpr float kRate = 44100.f;
constexpr float kPi = 3.14159265f;

/// The input pair: the bus into its tanh, off its centre by kBias (its second harmonic)
constexpr float kPairDrive = 0.69f;
constexpr float kBias = 0.10f;
constexpr float kDriveCeiling = -0.045f; ///< DRIVE lowers the pair's limit to its gain to this power

/// EMPHASIS (0 to 1, the Deluge's resonance) as the loop gain at the cutoffs in kLoopAtLog2: CA-72's emphasis_law
/// through R14's taper and its threshold, every 1/32 of the knob. And how much of the corner's rise above the ring's
/// pitch is left (1 until it rings).
constexpr int32_t kEmphasisPoints = 33;
constexpr float kLoopAtLog2[10] = {5.9f, 6.44f, 6.864f, 7.783f, 8.75f, 9.745f, 10.749f, 11.752f, 12.747f, 13.711f};
constexpr float kLoop[kEmphasisPoints][10] = {
    {0.1375f, 0.1450f, 0.1488f, 0.1563f, 0.1892f, 0.2241f, 0.2297f, 0.2335f, 0.2335f, 0.2335f},
    {0.1604f, 0.1691f, 0.1734f, 0.1822f, 0.2160f, 0.2518f, 0.2576f, 0.2614f, 0.2614f, 0.2614f},
    {0.1834f, 0.1933f, 0.1981f, 0.2080f, 0.2428f, 0.2796f, 0.2855f, 0.2893f, 0.2893f, 0.2893f},
    {0.2063f, 0.2174f, 0.2227f, 0.2339f, 0.2695f, 0.3073f, 0.3133f, 0.3171f, 0.3171f, 0.3171f},
    {0.2293f, 0.2414f, 0.2473f, 0.2597f, 0.2962f, 0.3350f, 0.3411f, 0.3449f, 0.3449f, 0.3449f},
    {0.2521f, 0.2655f, 0.2718f, 0.2855f, 0.3229f, 0.3626f, 0.3689f, 0.3726f, 0.3726f, 0.3726f},
    {0.2750f, 0.2895f, 0.2963f, 0.3112f, 0.3496f, 0.3902f, 0.3966f, 0.4004f, 0.4004f, 0.4004f},
    {0.3388f, 0.3565f, 0.3648f, 0.3831f, 0.4240f, 0.4673f, 0.4741f, 0.4778f, 0.4778f, 0.4778f},
    {0.4294f, 0.4517f, 0.4620f, 0.4851f, 0.5296f, 0.5767f, 0.5840f, 0.5878f, 0.5878f, 0.5878f},
    {0.6066f, 0.6529f, 0.7314f, 0.7674f, 0.8254f, 0.8864f, 0.8965f, 0.9021f, 0.9023f, 0.9023f},
    {0.7825f, 0.8573f, 1.0241f, 1.0742f, 1.1476f, 1.2245f, 1.2379f, 1.2460f, 1.2465f, 1.2465f},
    {0.9187f, 1.0157f, 1.2508f, 1.3117f, 1.3972f, 1.4863f, 1.5023f, 1.5123f, 1.5130f, 1.5130f},
    {1.0815f, 1.2116f, 1.5099f, 1.6116f, 1.7198f, 1.8214f, 1.8432f, 1.8557f, 1.8563f, 1.8715f},
    {1.2859f, 1.4700f, 1.8125f, 2.0183f, 2.1709f, 2.2842f, 2.3182f, 2.3348f, 2.3342f, 2.3976f},
    {1.3411f, 1.5399f, 1.8943f, 2.1281f, 2.2927f, 2.4093f, 2.4466f, 2.4642f, 2.4633f, 2.5397f},
    {1.3958f, 1.6089f, 1.9752f, 2.2368f, 2.4133f, 2.5330f, 2.5735f, 2.5922f, 2.5910f, 2.6803f},
    {1.4498f, 1.6772f, 2.0551f, 2.3443f, 2.5325f, 2.6553f, 2.6990f, 2.7188f, 2.7172f, 2.8192f},
    {1.5058f, 1.7480f, 2.1380f, 2.4557f, 2.6561f, 2.7821f, 2.8292f, 2.8501f, 2.8482f, 2.9634f},
    {1.5611f, 1.8179f, 2.2198f, 2.5657f, 2.7781f, 2.9073f, 2.9577f, 2.9796f, 2.9774f, 3.1056f},
    {1.6155f, 1.8868f, 2.3005f, 2.6740f, 2.8982f, 3.0306f, 3.0842f, 3.1072f, 3.1047f, 3.2458f},
    {1.6981f, 1.9911f, 2.4227f, 2.8383f, 3.0804f, 3.2175f, 3.2761f, 3.3007f, 3.2977f, 3.4583f},
    {1.7855f, 2.1017f, 2.5521f, 3.0122f, 3.2733f, 3.4154f, 3.4793f, 3.5056f, 3.5021f, 3.6832f},
    {1.8792f, 2.2245f, 2.6917f, 3.1925f, 3.4713f, 3.6230f, 3.6804f, 3.7224f, 3.7641f, 4.0054f},
    {1.9631f, 2.3391f, 2.8187f, 3.3536f, 3.6352f, 3.8212f, 4.0644f, 4.0638f, 4.0641f, 4.0641f},
    {2.0348f, 2.4402f, 3.0205f, 3.4679f, 3.7310f, 4.3536f, 4.4537f, 4.4483f, 4.4344f, 4.4344f},
    {2.1584f, 2.6344f, 3.3689f, 3.6293f, 4.0781f, 4.9661f, 5.1317f, 5.1613f, 5.1509f, 5.1509f},
    {2.2661f, 2.8066f, 3.5239f, 3.8900f, 4.4932f, 5.5842f, 5.7924f, 5.8392f, 5.8309f, 5.8309f},
    {2.3613f, 2.9497f, 3.6285f, 4.1847f, 5.0731f, 6.2140f, 6.4303f, 6.4803f, 6.4728f, 6.4728f},
    {2.5473f, 3.2153f, 3.8140f, 4.5527f, 6.0428f, 7.2605f, 7.4923f, 7.5472f, 7.5405f, 7.5405f},
    {2.8035f, 3.4887f, 4.1363f, 4.9850f, 7.1691f, 8.4824f, 8.7287f, 8.7927f, 8.7878f, 8.7878f},
    {3.0803f, 3.7070f, 4.3613f, 5.4687f, 8.2329f, 9.9195f, 10.4099f, 10.6191f, 10.5848f, 10.5848f},
    {3.3141f, 3.9223f, 4.5562f, 6.0308f, 9.2500f, 11.4617f, 12.2308f, 12.6309f, 12.5694f, 12.5694f},
    {3.5597f, 4.2416f, 4.7608f, 6.6212f, 10.1519f, 12.4634f, 13.3107f, 13.8639f, 13.8097f, 13.8097f},
};
constexpr float kCornerShare[kEmphasisPoints] = {1.f,     1.f,     1.f,     1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f,
                                                 1.f,     1.f,     1.f,     1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f,
                                                 0.8101f, 0.4388f, 0.1324f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
/// The ladder's corner above the ring's pitch, octaves (until it rings), and the ring's own pitch raised once it does
constexpr float kCornerAt[4] = {6.2f, 7.78f, 9.74f, 11.75f};
constexpr float kCorner[4] = {-0.1f, 0.048f, 0.088f, 0.111f};
constexpr float kRaiseAt[5] = {6.44f, 7.78f, 8.75f, 11.75f, 12.75f};
constexpr float kRaise[5] = {0.001f, -0.0015f, 0.0085f, 0.0065f, -0.0025f};
/// The passband against the open filter's as the cutoff falls (dB)
constexpr float kPassAt[13] = {5.2f,   5.5f,   5.81f,   6.345f,  6.787f,  7.257f, 7.745f,
                               8.306f, 8.878f, 10.045f, 10.626f, 14.229f, 14.55f};
constexpr float kPassDb[13] = {-4.1f, -3.4f, -2.8f, -2.0f, -1.5f, -1.1f, -0.8f, -0.45f, -0.2f, 0.1f, 0.3f, 0.1f, 0.f};
/// Ringing, the pair's limit raised this much (its every stage a pair)
constexpr float kRingAt[15] = {6.34f,  6.79f,  7.26f,  7.74f,  8.31f,  8.88f,  9.46f, 10.04f,
                               10.63f, 11.21f, 11.79f, 12.37f, 12.87f, 13.38f, 13.87f};
constexpr float kRingLevel[15] = {1.738f, 1.352f, 1.239f, 1.236f, 1.205f, 1.212f, 1.228f, 1.235f,
                                  1.226f, 1.244f, 1.264f, 1.300f, 1.350f, 1.376f, 1.451f};

/// A float's bits as a signed integer: for the tables' breakpoints (all above 0) these order as the floats do, and
/// any x at or below 0 falls below them all, so the search below compares integers. A float compare would wait for
/// its flags (vmrs) at every step, and the A9's FPU drains for each.
[[gnu::always_inline]] inline int32_t orderBits(float x) {
	return std::bit_cast<int32_t>(x);
}

template <size_t N>
float interp(const float (&xs)[N], const float (&ys)[N], float x) {
	const int32_t xb = orderBits(x);
	if (xb <= orderBits(xs[0])) {
		return ys[0];
	}
	for (size_t i = 1; i < N; i++) {
		if (xb <= orderBits(xs[i])) {
			return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
		}
	}
	return ys[N - 1];
}

/// atan for 0 to 8 (the Deluge's tanned cutoff), within about 0.002 rad
float atanSmall(float x) {
	const bool big = std::bit_cast<int32_t>(x) > std::bit_cast<int32_t>(1.f); // x > 1, x being above 0
	const float t = big ? 1.f / x : x;
	const float t2 = t * t;
	const float a = t * (0.9998660f + t2 * (-0.3302995f + t2 * (0.1801410f + t2 * (-0.0851330f + t2 * 0.0208351f))));
	return big ? 1.5707963f - a : a;
}

/// x held to -lim..lim by NEON's min and max: a VFP compare would wait for its flags (vmrs), which stalls the A9
[[gnu::always_inline]] inline float clampNeon(float x, float lim) {
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(-lim)), vdup_n_f32(lim)), 0);
}

/// The stage gain for a corner of w = pi f / fs: tan by its Padé form (as CA-72), as G / (1 + G)
[[gnu::always_inline]] inline float stageGain(float w) {
	w = clampNeon(w, 1.4f);
	const float w2 = w * w;
	const float t = w * (15.f - w2) / (15.f - 6.f * w2);
	return t / (1.f + t);
}

/// tanh, rational (CA-72's): within 2.4%, exactly odd, +-1 beyond +-3
[[gnu::always_inline]] inline float pairTanh(float x) {
	x = clampNeon(x, 3.f);
	const float x2 = x * x;
	return x * (27.f + x2) / (27.f + 9.f * x2);
}

/// 2^x for the cutoff's modulation, |x| < 16 (the integer part by a convert: -ffast-math folds the rounding trick)
[[gnu::always_inline]] inline float exp2Fast(float x) {
	x = clampNeon(x, 15.f);
	const int32_t i = static_cast<int32_t>(x + 16.f) - 16;
	const float f = x - static_cast<float>(i);
	const float p = 1.f + f * (0.69314718f + f * (0.2402265f + f * (0.05550411f + f * 0.009618129f)));
	union {
		float f;
		int32_t i;
	} u{p};
	u.i += i << 23;
	return u.f;
}

/// The mixer's hiss, which the ring starts from: a tiny kick at the start of each buffer
[[gnu::always_inline]] inline float hiss(uint32_t& seed) {
	seed ^= seed << 13;
	seed ^= seed >> 17;
	seed ^= seed << 5;
	return static_cast<float>(static_cast<int32_t>(seed)) * (2e-4f / 2147483648.f);
}

struct Pair {
	float top, invTop, restBias;
};

/// One sample through the ladder: the input pair's loop solved by one Newton step from the last sample's answer (its
/// slope taken as at the centre, so a hard driven pair settles over a few samples instead of overshooting)
[[gnu::always_inline]] inline float tick(float x, BroogFilter::State& st, float g, float k, float inv, const Pair& p) {
	const float h = 1.f - g;
	const float g2 = g * g;
	const float g4 = g2 * g2;
	const float rest = h * (g * (g * (g * st.s[0] + st.s[1]) + st.s[2]) + st.s[3]);
	const float q = k * g4;
	const float v = x - k * rest + kBias;
	const float t = p.top * pairTanh((v - q * st.u) * p.invTop) - p.restBias;
	float y = st.u - (st.u - t) * inv;
	st.u = y;
	for (float& s : st.s) {
		const float d = (y - s) * g;
		const float o = d + s;
		s = o + d;
		y = o;
	}
	return y;
}

} // namespace

struct BroogFilter::Run {
	Coefs c;
	Coefs d; ///< A sample's step
	Pair pair;
	float inGain, outGain;
	const float* fm; ///< FILTER MOD's octaves, or nullptr
	float w;
};

q31_t BroogFilter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain) {
	(void)mode;
	if (cached_ && frequency == lastFrequency_ && resonance == lastResonance_ && morph == lastMorph_) {
		from_ = to_;
		return filterGain;
	}
	cached_ = true;
	lastFrequency_ = frequency;
	lastResonance_ = resonance;
	lastMorph_ = morph;

	// The Deluge's cutoff as tan(pi fc / fs), 1 = 2^28, as its ladders take it: where this one rings
	// (Floors and clamps here by the integers or NEON, not VFP compares: each of those waits for the FPU to drain.)
	// 2684 / 2^28 is the last tan below the floor of 1e-5
	const int32_t tanInt = instantTan(lshiftAndSaturate<5>(frequency));
	const float tanned = (tanInt <= 2684) ? 1e-5f : static_cast<float>(tanInt) * (1.f / 268435456.f);
	const float w0 = atanSmall(tanned);
	const float log2Hz = log2f(w0 * (kRate / kPi));

	// EMPHASIS: the loop gain at this cutoff, between the fitted ones
	const float e = static_cast<float>(std::clamp<q31_t>(resonance, 0, 536870912)) * (1.f / 536870912.f);
	const float at = e * (kEmphasisPoints - 1);
	const int32_t ei = std::min<int32_t>(static_cast<int32_t>(at), kEmphasisPoints - 2);
	const float ef = at - static_cast<float>(ei);
	const float k0 = interp(kLoopAtLog2, kLoop[0], log2Hz);
	const float k =
	    interp(kLoopAtLog2, kLoop[ei], log2Hz) * (1.f - ef) + interp(kLoopAtLog2, kLoop[ei + 1], log2Hz) * ef;
	const float corner = kCornerShare[ei] * (1.f - ef) + kCornerShare[ei + 1] * ef;
	// The ladder's own corner: above the ring's pitch until it rings, then the ring raised a hair
	const float octaves =
	    interp(kCornerAt, kCorner, log2Hz) * corner + interp(kRaiseAt, kRaise, log2Hz) * (1.f - corner);
	w_ = w0 * exp2f(octaves);
	const float g = stageGain(w_);
	const float g2 = g * g;
	to_ = {g, k, 1.f / (1.f + k * g2 * g2)};
	if (!primed_) {
		from_ = to_;
		primed_ = true;
	}

	// DRIVE (the morph knob, 0 to 1): up to 24 dB into the pair, its limit lowered as the circuit's every stage holds
	// a driven input; ringing, the limit raised for the ring's level. About a third of it taken back off after, so it
	// grows louder as it saturates.
	const float drive = static_cast<float>(std::max<q31_t>(morph, 0)) * (1.f / 2147483648.f);
	const float gain = exp2f(4.f * drive);
	const float lift = 1.f + (1.f - corner) * (interp(kRingAt, kRingLevel, log2Hz) - 1.f);
	top_ = vget_lane_f32(vmin_f32(vdup_n_f32(exp2f(4.f * drive * kDriveCeiling)), vdup_n_f32(1.f)), 0) * lift;
	invTop_ = 1.f / top_;
	restBias_ = top_ * pairTanh(kBias * invTop_);
	inGain_ = kPairDrive * gain / kUnit;
	// The open ladder's passband (the pair's slope at its bias over 1 + its loop at no emphasis), brought to 1, and the
	// circuit's own droop at the lowest cutoffs
	const float b = kBias * invTop_;
	const float slope = 1.f - (b * b); // tanh's slope near its centre, near enough
	const float pass = exp2f(interp(kPassAt, kPassDb, log2Hz) * (3.3219281f / 20.f));
	outGain_ = (kUnit / 2147483648.f) * (1.f + slope * k0) / (kPairDrive * slope) * pass * exp2f(-1.4f * drive);
	return filterGain;
}

BroogFilter::Run BroogFilter::runFor(int32_t numSamples) {
	Run run{};
	const float inv = (numSamples > 0) ? 1.f / static_cast<float>(numSamples) : 0.f;
	run.c = from_;
	run.d = {(to_.g - from_.g) * inv, (to_.k - from_.k) * inv, (to_.inv - from_.inv) * inv};
	run.pair = {top_, invTop_, restBias_};
	run.inGain = inGain_;
	run.outGain = outGain_;
	run.w = w_;
	// A BROOG voice's FILTER MOD, if its engine left any for this buffer
	auto& fm = drum_synth::broog::filterFm;
	run.fm = (fm.numSamples >= numSamples && numSamples > 0) ? fm.octaves.data() : nullptr;
	fm.numSamples = 0;
	return run;
}

void BroogFilter::done() {
	from_ = to_;
}

namespace {
/// The ramped coefficients a sample on
[[gnu::always_inline]] inline void ramp(BroogFilter::Coefs& c, const BroogFilter::Coefs& d) {
	c.g += d.g;
	c.k += d.k;
	c.inv += d.inv;
}
/// With FILTER MOD: the corner moved by this sample's octaves. The stage gain (tan's Pade form N / (15 - 6 w^2), as
/// G / (1 + G) = N / D) and the Newton step's 1 / (1 + k g^4) = D^4 / (D^4 + k N^4) share one divide.
[[gnu::always_inline]] inline BroogFilter::Coefs modulated(const BroogFilter::Coefs& c, float w, float octaves) {
	const float x = clampNeon(w * exp2Fast(octaves), 1.4f);
	const float x2 = x * x;
	const float num = x * (15.f - x2);
	const float den = (15.f - 6.f * x2) + num;
	const float num2 = num * num, den2 = den * den;
	const float den4 = den2 * den2;
	const float e = den4 + c.k * (num2 * num2);
	const float r = 1.f / (den * e);
	return {num * e * r, c.k, den4 * den * r};
}

/// The plain ladder (no FILTER MOD) with its four stages solved side by side, as BRUNO106's (bruno106::tickPar): with
/// the coefficients held, each stage's next state is M s + b u (u the input pair's output), the ladder's output S + g^4
/// u and the next sample's fed back sum S' = p.s + Q u. So a sample waits only on the pair's tanh (one divide) and two
/// multiply-adds, not on the four stages one after another. The coefficients step every kRun samples while they ramp.
constexpr int32_t kRun = 8;

struct Par {
	float m00, m10, m11, m20, m21, m22, m30, m31, m32, m33; ///< M, lower triangular
	float b0, b1, b2, b3;                                   ///< b
	float c0, c1, c2, h;                                    ///< S = c.s
	float p0, p1, p2, p3, q;                                ///< S' = p.s + q u
	float g4;
	float kIT;               ///< k / top: the fed back sum's share of the pair's input
	float bU;                ///< ...and the last u's, with the Newton step's start: (k q + k g^4) / top
	float keep, tGain, tOff; ///< u' = keep u + tGain tanh + tOff (the Newton step, the pair's limit and bias)
};

inline Par parFor(float g, float k, float inv, const Pair& pr) {
	Par p;
	const float g2 = g * g, g3 = g2 * g, g4 = g2 * g2, h = 1.f - g;
	const float d = 2.f * h - 1.f, e1 = 2.f * h * g, e2 = 2.f * h * g2, e3 = 2.f * h * g3;
	p.m00 = d;
	p.m10 = e1, p.m11 = d;
	p.m20 = e2, p.m21 = e1, p.m22 = d;
	p.m30 = e3, p.m31 = e2, p.m32 = e1, p.m33 = d;
	p.b0 = 2.f * g, p.b1 = 2.f * g2, p.b2 = 2.f * g3, p.b3 = 2.f * g4;
	p.c0 = h * g3, p.c1 = h * g2, p.c2 = h * g, p.h = h;
	p.p0 = p.c0 * p.m00 + p.c1 * p.m10 + p.c2 * p.m20 + h * p.m30;
	p.p1 = p.c1 * p.m11 + p.c2 * p.m21 + h * p.m31;
	p.p2 = p.c2 * p.m22 + h * p.m32;
	p.p3 = h * p.m33;
	p.q = p.c0 * p.b0 + p.c1 * p.b1 + p.c2 * p.b2 + h * p.b3;
	p.g4 = g4;
	p.kIT = k * pr.invTop;
	p.bU = (k * p.q + k * g4) * pr.invTop;
	p.keep = 1.f - inv;
	p.tGain = inv * pr.top;
	p.tOff = -inv * pr.restBias;
	return p;
}

/// A channel's carried sum for the run's first sample: S = c.s, as pre + q u
[[gnu::always_inline]] inline float preFor(const BroogFilter::State& st, const Par& p) {
	return (p.c0 * st.s[0] + p.c1 * st.s[1]) + (p.c2 * st.s[2] + p.h * st.s[3]) - p.q * st.u;
}

/// One sample of the plain ladder in parallel form. xs is the input already as (x + bias) / top; pre carries p.s from
/// the sample before (preFor() at a run's start).
[[gnu::always_inline]] inline float tickPar(float xs, BroogFilter::State& st, float& pre, const Par& p) {
	const float u = st.u;
	const float s0 = st.s[0], s1 = st.s[1], s2 = st.s[2], s3 = st.s[3];
	const float S = pre + p.q * u;
	// The input pair, its Newton step from the last u: the chain
	const float arg = clampNeon((xs - p.kIT * pre) - p.bU * u, 3.f);
	const float a2 = arg * arg;
	const float t = arg * (27.f + a2) / (27.f + 9.f * a2);
	const float uNew = (p.keep * u + p.tOff) + p.tGain * t;
	// Off the chain: the output, the next sum without this u, the states
	pre = (p.p0 * s0 + p.p1 * s1) + (p.p2 * s2 + p.p3 * s3);
	st.u = uNew;
	st.s[0] = p.m00 * s0 + p.b0 * uNew;
	st.s[1] = (p.m10 * s0 + p.m11 * s1) + p.b1 * uNew;
	st.s[2] = (p.m20 * s0 + p.m21 * s1) + (p.m22 * s2 + p.b2 * uNew);
	st.s[3] = (p.m30 * s0 + p.m31 * s1) + (p.m32 * s2 + p.m33 * s3) + p.b3 * uNew;
	return S + p.g4 * uNew;
}

/// The input pair's Newton step for one sample: the chain everything else waits on. c is the sample's input less the
/// fed back sum, (xs - kIT pre); k is keep u + tOff.
[[gnu::always_inline]] inline float pairStep(float c, float u, float k, const Par& p) {
	const float arg = clampNeon(c - p.bU * u, 3.f);
	const float a2 = arg * arg;
	const float t = arg * (27.f + a2) / (27.f + 9.f * a2);
	return k + p.tGain * t;
}

/// A run of m samples of the plain mono ladder in parallel form, as tickPar() one sample at a time gives them, bit for
/// bit, with its work moved round so the A9 has something to issue while it waits: its VFP issues in order, so a
/// sample's chain (the pair's tanh and its divide, about 60 cycles) used to hold up the state update and the output
/// behind it. Here a sample's state update, the next sample's input and fed back sum and the last sample's output all
/// wait on nothing the chain is working out, so they fill its gaps. xGain / xOff take the input to (x + bias) / top.
[[gnu::always_inline]] inline void runParMono(q31_t* s, int32_t m, int32_t inc, BroogFilter::State& st, const Par& p,
                                              float xGain, float xOff, float outGain) {
	float s0 = st.s[0], s1 = st.s[1], s2 = st.s[2], s3 = st.s[3];
	// Sample 0: its state is already up to date
	float pre = preFor(st, p);
	float u = st.u;
	float sum = pre + p.q * u; // S for this sample
	float uN = pairStep((static_cast<float>(*s) * xGain + xOff) - p.kIT * pre, u, p.keep * u + p.tOff, p);
	// The next sample's fed back sum and input, ready before its chain starts
	pre = (p.p0 * s0 + p.p1 * s1) + (p.p2 * s2 + p.p3 * s3);
	q31_t* const end = s + (m - 1) * inc;
	float c = (static_cast<float>(*std::min(s + inc, end)) * xGain + xOff) - p.kIT * pre;
	for (q31_t* at = s + inc; at <= end; at += inc) {
		// uN is this sample's u, c its input less the fed back sum; s0..s3 the last sample's states
		const float uNext = pairStep(c, uN, p.keep * uN + p.tOff, p);
		// Off the chain: the last sample's output, its state update with the u it made, this sample's S, and the
		// next sample's fed back sum and input (this one's again on the last, unused)
		*s = q31_from_float((sum + p.g4 * uN) * outGain);
		s = at;
		sum = pre + p.q * uN;
		const float n0 = p.m00 * s0 + p.b0 * uN;
		const float n1 = (p.m10 * s0 + p.m11 * s1) + p.b1 * uN;
		const float n2 = (p.m20 * s0 + p.m21 * s1) + (p.m22 * s2 + p.b2 * uN);
		const float n3 = (p.m30 * s0 + p.m31 * s1) + (p.m32 * s2 + p.m33 * s3) + p.b3 * uN;
		s0 = n0, s1 = n1, s2 = n2, s3 = n3;
		pre = (p.p0 * s0 + p.p1 * s1) + (p.p2 * s2 + p.p3 * s3);
		c = (static_cast<float>(*std::min(at + inc, end)) * xGain + xOff) - p.kIT * pre;
		uN = uNext;
	}
	*s = q31_from_float((sum + p.g4 * uN) * outGain);
	st.s[0] = p.m00 * s0 + p.b0 * uN;
	st.s[1] = (p.m10 * s0 + p.m11 * s1) + p.b1 * uN;
	st.s[2] = (p.m20 * s0 + p.m21 * s1) + (p.m22 * s2 + p.b2 * uN);
	st.s[3] = (p.m30 * s0 + p.m31 * s1) + (p.m32 * s2 + p.m33 * s3) + p.b3 * uN;
	st.u = uN;
}

/// The coefficients for a run of m samples, done into the buffer, at the ramp's middle
[[gnu::always_inline]] inline Par parAt(const BroogFilter::Coefs& c, const BroogFilter::Coefs& d, int32_t done,
                                        int32_t m, const Pair& pr) {
	const float mid = static_cast<float>(done) + 0.5f * static_cast<float>(m + 1);
	return parFor(c.g + d.g * mid, c.k + d.k * mid, c.inv + d.inv * mid, pr);
}
} // namespace

// Each loop works on local copies of the state and coefficients, kept in registers. FILTER MOD gets loops of its own,
// so the plain ones carry nothing of it. The plain ones run the parallel form (tickPar), FILTER MOD and the voice
// FEEDBACK loops the stages one after another (tick).

namespace {
/// The coefficients ramp across this buffer: the parallel form steps them every kRun samples, else holds them
[[gnu::always_inline]] inline bool moving(const BroogFilter::Run& run) {
	return run.d.g != 0.f || run.d.k != 0.f || run.d.inv != 0.f;
}
} // namespace

void BroogFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	const int32_t n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	if (n <= 0) {
		return;
	}
	Run run = runFor(n);
	State st = l;
	Coefs c = run.c;
	*startSample = add_saturate(*startSample, static_cast<q31_t>(hiss(seed_) / run.inGain));
	if (run.fm == nullptr) {
		// The input as (x + bias) / top in one multiply-add
		const float xGain = run.inGain * run.pair.invTop, xOff = kBias * run.pair.invTop;
		const int32_t len = moving(run) ? kRun : n;
		q31_t* s = startSample;
		for (int32_t done = 0; done < n; done += len) {
			const int32_t m = std::min(len, n - done);
			const Par p = parAt(run.c, run.d, done, m, run.pair);
			runParMono(s, m, sampleIncrement, st, p, xGain, xOff, run.outGain);
			s += m * sampleIncrement;
		}
	}
	else {
		const float* fm = run.fm;
		for (q31_t* s = startSample; s < endSample; s += sampleIncrement) {
			ramp(c, run.d);
			const Coefs m = modulated(c, run.w, *fm++);
			*s = q31_from_float(tick(static_cast<float>(*s) * run.inGain, st, m.g, m.k, m.inv, run.pair) * run.outGain);
		}
	}
	l = st;
	done();
}

void BroogFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	const int32_t n = static_cast<int32_t>((endSample - startSample) >> 1);
	if (n <= 0) {
		return;
	}
	Run run = runFor(n);
	State sl = l;
	State sr = r;
	Coefs c = run.c;
	const q31_t kick = static_cast<q31_t>(hiss(seed_) / run.inGain);
	startSample[0] = add_saturate(startSample[0], kick);
	startSample[1] = add_saturate(startSample[1], -kick);
	const float* fm = run.fm;
	if (fm == nullptr) {
		const float xGain = run.inGain * run.pair.invTop, xOff = kBias * run.pair.invTop;
		const int32_t len = moving(run) ? kRun : n;
		q31_t* s = startSample;
		for (int32_t done = 0; done < n; done += len) {
			const int32_t m = std::min(len, n - done);
			const Par p = parAt(run.c, run.d, done, m, run.pair);
			float preL = preFor(sl, p);
			float preR = preFor(sr, p);
			for (int32_t i = 0; i < m; i++, s += 2) {
				s[0] = q31_from_float(tickPar(static_cast<float>(s[0]) * xGain + xOff, sl, preL, p) * run.outGain);
				s[1] = q31_from_float(tickPar(static_cast<float>(s[1]) * xGain + xOff, sr, preR, p) * run.outGain);
			}
		}
	}
	else {
		for (q31_t* s = startSample; s < endSample; s += 2) {
			ramp(c, run.d);
			const Coefs m = modulated(c, run.w, *fm++);
			s[0] = q31_from_float(tick(static_cast<float>(s[0]) * run.inGain, sl, m.g, m.k, m.inv, run.pair)
			                      * run.outGain);
			s[1] = q31_from_float(tick(static_cast<float>(s[1]) * run.inGain, sr, m.g, m.k, m.inv, run.pair)
			                      * run.outGain);
		}
	}
	l = sl;
	r = sr;
	done();
}

void BroogFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
                                   q31_t gain) {
	const int32_t n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) / sampleIncrement);
	if (n <= 0) {
		return;
	}
	Run run = runFor(n);
	State st = l;
	Coefs c = run.c;
	*startSample = add_saturate(*startSample, static_cast<q31_t>(hiss(seed_) / run.inGain));
	const float* fm = run.fm;
	feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [&](q31_t in) {
		ramp(c, run.d);
		const Coefs m = (fm != nullptr) ? modulated(c, run.w, *fm++) : c;
		return q31_from_float(tick(static_cast<float>(in) * run.inGain, st, m.g, m.k, m.inv, run.pair) * run.outGain);
	});
	l = st;
	done();
}

void BroogFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                         FeedbackChannel& fbR, q31_t gain) {
	const int32_t n = static_cast<int32_t>((endSample - startSample) >> 1);
	if (n <= 0) {
		return;
	}
	Run run = runFor(n);
	State sl = l;
	State sr = r;
	Coefs c = run.c;
	Coefs m = c;
	const float* fm = run.fm;
	const q31_t kick = static_cast<q31_t>(hiss(seed_) / run.inGain);
	startSample[0] = add_saturate(startSample[0], kick);
	startSample[1] = add_saturate(startSample[1], -kick);
	feedbackLoopStereo(
	    startSample, endSample, fbL, fbR, gain,
	    [&](q31_t in) {
		    ramp(c, run.d); // left runs first on each sample, right uses the same coefficients
		    m = (fm != nullptr) ? modulated(c, run.w, *fm++) : c;
		    return q31_from_float(tick(static_cast<float>(in) * run.inGain, sl, m.g, m.k, m.inv, run.pair)
		                          * run.outGain);
	    },
	    [&](q31_t in) {
		    return q31_from_float(tick(static_cast<float>(in) * run.inGain, sr, m.g, m.k, m.inv, run.pair)
		                          * run.outGain);
	    });
	l = sl;
	r = sr;
	done();
}

} // namespace deluge::dsp::filter
