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

template <size_t N>
float interp(const float (&xs)[N], const float (&ys)[N], float x) {
	if (x <= xs[0]) {
		return ys[0];
	}
	for (size_t i = 1; i < N; i++) {
		if (x <= xs[i]) {
			return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
		}
	}
	return ys[N - 1];
}

/// atan for 0 to 8 (the Deluge's tanned cutoff), within about 0.002 rad
float atanSmall(float x) {
	const bool big = x > 1.f;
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
	const float tanned =
	    std::max(static_cast<float>(instantTan(lshiftAndSaturate<5>(frequency))) * (1.f / 268435456.f), 1e-5f);
	const float w0 = atanSmall(tanned);
	const float log2Hz = log2f(w0 * (kRate / kPi));

	// EMPHASIS: the loop gain at this cutoff, between the fitted ones
	const float e = std::clamp(static_cast<float>(resonance) * (1.f / 536870912.f), 0.f, 1.f);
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
	const float drive = std::clamp(static_cast<float>(morph) * (1.f / 2147483648.f), 0.f, 1.f);
	const float gain = exp2f(4.f * drive);
	const float lift = 1.f + (1.f - corner) * (interp(kRingAt, kRingLevel, log2Hz) - 1.f);
	top_ = std::min(exp2f(4.f * drive * kDriveCeiling), 1.f) * lift;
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
/// With FILTER MOD: the corner moved by this sample's octaves
[[gnu::always_inline]] inline BroogFilter::Coefs modulated(const BroogFilter::Coefs& c, float w, float octaves) {
	const float g = stageGain(w * exp2Fast(octaves));
	const float g2 = g * g;
	return {g, c.k, 1.f / (1.f + c.k * g2 * g2)};
}
} // namespace

// Each loop works on local copies of the state and coefficients, kept in registers. FILTER MOD gets loops of its own,
// so the plain ones carry nothing of it.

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
		for (q31_t* s = startSample; s < endSample; s += sampleIncrement) {
			ramp(c, run.d);
			*s = q31_from_float(tick(static_cast<float>(*s) * run.inGain, st, c.g, c.k, c.inv, run.pair) * run.outGain);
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
	for (q31_t* s = startSample; s < endSample; s += 2) {
		ramp(c, run.d);
		const Coefs m = (fm != nullptr) ? modulated(c, run.w, *fm++) : c;
		s[0] = q31_from_float(tick(static_cast<float>(s[0]) * run.inGain, sl, m.g, m.k, m.inv, run.pair) * run.outGain);
		s[1] = q31_from_float(tick(static_cast<float>(s[1]) * run.inGain, sr, m.g, m.k, m.inv, run.pair) * run.outGain);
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
