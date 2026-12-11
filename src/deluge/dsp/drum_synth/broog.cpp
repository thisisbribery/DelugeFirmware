/*
 * BROOG: a 1970s three oscillator monosynth's voice as a Deluge synth engine, after Idle Foundry's CA-72.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later).
 * Deluge integration and the Bribe mods Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The laws are CA-72's (crates/ca72/src/light.rs `laws`, voice.rs's knob tracks), at 44.1 kHz. Not affiliated with or
 * endorsed by Idle Foundry or Moog Music.
 */

#include "dsp/drum_synth/broog.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>

// Loops here are kept whole (not cloned for every combination of the switches they test), so the engine's code stays
// small enough to sit in the I-cache beside the rest of the render
#pragma GCC optimize("no-unswitch-loops")
// ...and the four-at-once oscillator sums left as four (vectorised, they went through the stack)
#pragma GCC optimize("no-tree-slp-vectorize")

namespace deluge::dsp::drum_synth::broog {

FilterFm filterFm{};

namespace {

constexpr float kRate = 44100.f;

/// Per-buffer settings held to 0 to 1 by NEON's max and min, and tested above 0 by their bits: a VFP compare waits for
/// its flags (vmrs), which drains the A9's FPU, a dozen times a buffer here. The same results, never NaN.
[[gnu::always_inline]] inline float clamp01(float x) {
	if (__builtin_constant_p(x)) {
		return std::clamp(x, 0.f, 1.f); // folded
	}
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(0.f)), vdup_n_f32(1.f)), 0);
}
[[gnu::always_inline]] inline bool above0(float x) {
	return std::bit_cast<int32_t>(x) > 0;
}
constexpr float kInvCycle = 1.f / 4294967296.f;

// ---- The waveforms (light.rs laws) ----
// The triangle: CA-72's Q2/Q1 source curve (light.rs triangle_source), its knees and its reset step, sampled
constexpr int32_t kTriPoints = 128;
constexpr float triangleSource(float p) {
	constexpr float kV0 = 1.5566981f, kSlope = -7.3142695f, kCurvature = 0.020533603f, kMean = -0.19010404f,
	                kScale = 2.116305f;
	constexpr float kKnees[2][3] = {{0.34542942f, 0.13680515f, 0.6440923f}, {0.48223457f, 0.020794975f, 13.92329f}};
	float v = kV0 + kSlope * p + kCurvature * p * p;
	for (const auto& k : kKnees) {
		const float x = p - k[0];
		const float hinge = (x <= 0.f) ? 0.f : (x < k[1]) ? x * x / (2.f * k[1]) : x - 0.5f * k[1];
		v += k[2] * hinge;
	}
	return (v - kMean) / kScale;
}
struct TriTable {
	float v[kTriPoints + 1];
	constexpr TriTable() : v{} {
		for (int32_t i = 0; i <= kTriPoints; i++) {
			v[i] = triangleSource(static_cast<float>(i) / kTriPoints);
		}
	}
};
constexpr TriTable kTri{};
constexpr float kTriJump = -0.069952772f;    ///< At its reset, the step (value(0) - value(1))
constexpr float kTriResetSlope = -6.902809f; ///< ...and the slope's change, a cycle
constexpr float kTriCorner = 0.4926f;        ///< Its bottom corner (the second knee's middle)
constexpr float kTriCornerSlope = 6.9028f;
constexpr float kTriCornerWidth = 0.0208f; ///< The knee's width: a corner to band-limit once a sample is wider

constexpr float kTrianglePeak = 0.89530206f;
constexpr float kSharkTri = 0.82817548f; ///< The shark tooth: the triangle and sawtooth through R030 / R031
constexpr float kSharkSaw = 0.17182452f;
constexpr float kSharkPeak = kSharkTri * kTrianglePeak + kSharkSaw;
// The rectangles' duty cycles and levels against the sawtooth (Factory pulse profile)
constexpr float kDuty[3] = {0.48447033f, 0.30409349f, 0.18917401f};
constexpr float kRectLevel[3] = {1.056762f, 1.056852f, 1.056932f};
constexpr float kOsc3Level = 0.914f; ///< Its sawtooth through the reverse sawtooth's stage
// Each waveform's source resistance, ohm (TRIANGLE, SHARK, SAW, rectangles), and the sawtooth's channel at VOLUME 10
constexpr float kSourceOhms[4] = {687.f, 8461.594f, 2246.f, 3500.f};
constexpr float kChannelNorm = 2.617066624e-05f;

// ---- The noise (Paul Kellet's pink, CA-72's levels and bands, moved to 44.1 kHz) ----
constexpr float kWhiteScale = 0.95851448f;
constexpr float kPinkPoles[3] = {0.99744244f, 0.95979453f, 0.54235738f};
constexpr float kPinkGains[3] = {0.10779396f, 0.32220488f, 1.12036372f};
constexpr float kRed[2] = {0.99455903f, 0.05440972f};
constexpr float kWhiteHp = 0.99148788f, kWhiteLp = 0.75943346f;
constexpr float kPinkHp = 0.99431717f, kPinkLp = 0.60390178f;
constexpr float kWhite = 0.600f, kPink = 0.440f;

// ---- The modulation (light.rs laws: the wheel fully forward) ----
// Oscillator 3's swing (-1 to 1) as semitones, and its centre, by waveform: triangle, reverse sawtooth, sawtooth,
// rectangle (one sided)
constexpr float kModSwing[4] = {-8.93f, -8.85f, -8.81f, -9.32f};
constexpr float kModCentre[4] = {0.f, -1.47f, -0.69f, 8.54f};
constexpr float kFilterPerSemitone = 0.2632f;
constexpr float kNoiseSemisRms = 2.80f, kNoiseOctavesRms = 0.679f;
constexpr float kPinkRms = 0.425f, kRedRms = 2.163f; ///< The noise the modulation takes, white or pink selected

// The coupling after the filter and the VCA's (13 Hz), as a TPT one pole
constexpr float kCouplingG = 0.00092523648f;

/// 2^x, near enough for pitch (within about 2e-7 relatively), for -60 < x < 60, without a library call. The integer
/// part by a convert (an add-and-subtract trick would be folded away under -ffast-math).
inline float fastExp2(float x) {
	const int32_t i = static_cast<int32_t>(x + 64.f) - 64;
	const float f = x - static_cast<float>(i);
	const float p =
	    1.f
	    + f
	          * (0.69314718f
	             + f * (0.2402265f + f * (0.05550411f + f * (0.009618129f + f * (0.001333355f + f * 0.000154035f)))));
	union {
		float f;
		int32_t i;
	} u{p};
	u.i += i << 23;
	return u.f;
}

/// x held to lo..hi by NEON's min and max: a VFP compare would wait for its flags (vmrs), which stalls the A9
[[gnu::always_inline]] inline float clampNeon(float x, float lo, float hi) {
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), vdup_n_f32(hi)), 0);
}

/// -1 to 1 from the seed
[[gnu::always_inline]] inline float uniform(uint32_t& seed) {
	seed ^= seed << 13;
	seed ^= seed >> 17;
	seed ^= seed << 5;
	return static_cast<float>(static_cast<int32_t>(seed)) * (1.f / 2147483648.f);
}

/// KR-106's 4th order polyBLEP (as BRUNO106), halved: the residual for a unit step up at phase 0, over two samples
/// either side of it. t is the phase (0 to 1), dt the step a sample, invDt its inverse. Only called near an edge.
[[gnu::noinline]] float blep(float t, float dt, float invDt) {
	const float dt2 = dt + dt;
	if (t < dt) {
		const float x = t * invDt;
		const float x2 = x * x;
		return 0.125f * x2 * x2 - 0.33333333f * x2 * x + 0.66666667f * x - 0.5f;
	}
	if (t < dt2) {
		const float u = 1.f - (t - dt) * invDt;
		const float u2 = u * u;
		return -0.04166667f * u2 * u2;
	}
	if (t > 1.f - dt) {
		const float x = (t - 1.f) * invDt;
		const float x2 = x * x;
		return -0.125f * x2 * x2 - 0.33333333f * x2 * x + 0.66666667f * x + 0.5f;
	}
	if (t > 1.f - dt2) {
		const float u = 1.f + (t - 1.f + dt) * invDt;
		const float u2 = u * u;
		return 0.04166667f * u2 * u2;
	}
	return 0.f;
}

/// The 2-point polyBLAMP's residual for the slope rising by one a sample at phase 0. Only called near the corner.
[[gnu::noinline]] float blamp(float t, float invDt, bool after) {
	const float x = after ? 1.f - t * invDt : 1.f + (t - 1.f) * invDt;
	return x * x * x * (1.f / 6.f);
}

/// The waveforms as the render loops play them: oscillator 3's reverse sawtooth is its own
enum class Shape : uint8_t { TRIANGLE, SHARK, SAW, REVERSE, RECT };

/// Per buffer, for one oscillator
struct OscRun {
	uint32_t inc;
	uint32_t inc2; ///< Twice it: the polyBLEP's reach
	float dt, invDt;
	Shape shape;
	float level; ///< The rectangle's level against the sawtooth
	uint32_t duty;
	float centre; ///< The rectangle's mean, taken out as the coupling does
	bool corner;  ///< The triangle's bottom corner wants band-limiting
};

constexpr uint32_t kCornerPhase = static_cast<uint32_t>(0.4926 * 4294967296.0);

/// The triangle (CA-72's source curve) at a phase, band-limited at its reset and, when asked, its bottom corner
[[gnu::always_inline]] inline float triangleAt(const OscRun& o, uint32_t phase) {
	const int32_t i = static_cast<int32_t>(phase >> 25);
	const float f = static_cast<float>(phase & 0x01FFFFFF) * (1.f / 33554432.f);
	float tri = kTri.v[i] + (kTri.v[i + 1] - kTri.v[i]) * f;
	if (phase < o.inc2 || phase > ~o.inc2) [[unlikely]] {
		const float p = static_cast<float>(phase) * kInvCycle;
		tri += kTriJump * blep(p, o.dt, o.invDt);
		if (phase < o.inc || phase > ~o.inc) {
			tri += kTriResetSlope * o.dt * blamp(p, o.invDt, phase < o.inc);
		}
	}
	if (o.corner) {
		const uint32_t c = phase - kCornerPhase;
		if (c < o.inc || c > ~o.inc) [[unlikely]] {
			tri += kTriCornerSlope * o.dt * blamp(static_cast<float>(c) * kInvCycle, o.invDt, c < o.inc);
		}
	}
	return tri;
}

/// The falling sawtooth (jumps up at its reset)
[[gnu::always_inline]] inline float sawAt(const OscRun& o, uint32_t phase) {
	const float p = static_cast<float>(phase) * kInvCycle;
	float x = 1.f - 2.f * p;
	if (phase < o.inc2 || phase > ~o.inc2) [[unlikely]] {
		x += 2.f * blep(p, o.dt, o.invDt);
	}
	return x;
}

constexpr float kSign[2] = {-1.f, 1.f};

[[gnu::always_inline]] inline float rectAt(const OscRun& o, uint32_t phase) {
	float x = kSign[phase < o.duty];
	if (phase < o.inc2 || phase > ~o.inc2) [[unlikely]] {
		x += 2.f * blep(static_cast<float>(phase) * kInvCycle, o.dt, o.invDt);
	}
	const uint32_t d = phase - o.duty;
	if (d < o.inc2 || d > ~o.inc2) [[unlikely]] {
		x -= 2.f * blep(static_cast<float>(d) * kInvCycle, o.dt, o.invDt);
	}
	return o.level * x - o.centre;
}

template <Shape S>
[[gnu::always_inline]] inline float shapeAt(const OscRun& o, uint32_t phase) {
	if constexpr (S == Shape::TRIANGLE) {
		return triangleAt(o, phase);
	}
	else if constexpr (S == Shape::SHARK) {
		return kSharkTri * triangleAt(o, phase) + kSharkSaw * sawAt(o, phase);
	}
	else if constexpr (S == Shape::SAW) {
		return sawAt(o, phase);
	}
	else if constexpr (S == Shape::REVERSE) {
		return -sawAt(o, phase);
	}
	else {
		return rectAt(o, phase);
	}
}

/// The naive waveform (sync's step), no band-limiting
float naive(const OscRun& o, uint32_t phase) {
	const float p = static_cast<float>(phase) * kInvCycle;
	const int32_t i = static_cast<int32_t>(phase >> 25);
	const float tri = kTri.v[i] + (kTri.v[i + 1] - kTri.v[i]) * (p * kTriPoints - static_cast<float>(i));
	switch (o.shape) {
	case Shape::TRIANGLE:
		return tri;
	case Shape::SHARK:
		return kSharkTri * tri + kSharkSaw * (1.f - 2.f * p);
	case Shape::SAW:
		return 1.f - 2.f * p;
	case Shape::REVERSE:
		return 2.f * p - 1.f;
	default:
		return o.level * kSign[phase < o.duty] - o.centre;
	}
}

/// Whether four samples from phase p0 on (p0, p0 + inc, ...) are all clear of the edges shapeAt() band-limits (the
/// reset, a rectangle's fall, the triangle's corner), by its own tests: a phase p is near an edge e within h when
/// p - e < h or p - e > ~h, that is when (p - e + h) wraps below 2h; the four, a step inc apart, all clear it when the
/// first lies in [2h, 2^32 - 1 - 3 inc]. One subtract and compare an edge for the four. Callers keep inc under 2^29.
template <Shape S>
[[gnu::always_inline]] inline bool clearOfEdges(const OscRun& o, uint32_t p0) {
	const uint32_t inc = o.inc;
	const uint32_t room = ~(7u * inc); // reset and fall: h = 2 inc, so [4 inc, 2^32 - 1 - 3 inc] shifted down by 4 inc
	bool clear = (p0 - 2u * inc) <= room;
	if constexpr (S == Shape::RECT) {
		clear &= (p0 - o.duty - 2u * inc) <= room;
	}
	if constexpr (S == Shape::TRIANGLE || S == Shape::SHARK) {
		// The corner: h = inc
		clear &= !o.corner | ((p0 - kCornerPhase - inc) <= ~(5u * inc));
	}
	return clear;
}

/// Four samples' waveforms away from their edges, at phases ph (four, as p0 to p3 too): shapeAt() with nothing to
/// band-limit, the same sums lane by lane
template <Shape S>
[[gnu::always_inline]] inline float32x4_t plainAt4(const OscRun& o, uint32x4_t ph, uint32_t p0, uint32_t p1,
                                                   uint32_t p2, uint32_t p3) {
	auto tri = [&] {
		// Each sample's two table points in one load, then the four firsts and the four seconds apart
		const float32x4x2_t ab = vuzpq_f32(vcombine_f32(vld1_f32(&kTri.v[p0 >> 25]), vld1_f32(&kTri.v[p1 >> 25])),
		                                   vcombine_f32(vld1_f32(&kTri.v[p2 >> 25]), vld1_f32(&kTri.v[p3 >> 25])));
		const float32x4_t f = vmulq_n_f32(vcvtq_f32_u32(vandq_u32(ph, vdupq_n_u32(0x01FFFFFF))), 1.f / 33554432.f);
		return vmlaq_f32(ab.val[0], vsubq_f32(ab.val[1], ab.val[0]), f);
	};
	auto saw = [&] { return vmlsq_f32(vdupq_n_f32(1.f), vdupq_n_f32(2.f), vmulq_n_f32(vcvtq_f32_u32(ph), kInvCycle)); };
	if constexpr (S == Shape::TRIANGLE) {
		return tri();
	}
	else if constexpr (S == Shape::SHARK) {
		return vmlaq_n_f32(vmulq_n_f32(tri(), kSharkTri), saw(), kSharkSaw);
	}
	else if constexpr (S == Shape::SAW) {
		return saw();
	}
	else if constexpr (S == Shape::REVERSE) {
		return vnegq_f32(saw());
	}
	else {
		const float32x4_t sign = vbslq_f32(vcltq_u32(ph, vdupq_n_u32(o.duty)), vdupq_n_f32(1.f), vdupq_n_f32(-1.f));
		return vsubq_f32(vmulq_n_f32(sign, o.level), vdupq_n_f32(o.centre));
	}
}

/// One oscillator over a buffer: added into out at its channel's gain (ramped), and its own samples into raw (the
/// modulation's source) when raw isn't null. incs: an increment a sample (the modulation), or null for o.inc.
/// Unmodulated, it goes four samples at a time where none of the four is near an edge: one test for the four, and
/// the four in NEON lanes, the same sums as one at a time (the gain's ramp still added up sample by sample).
template <Shape S>
[[gnu::noinline]] void oscLoop(const OscRun& o, uint32_t& phaseRef, float gain, float dGain, const uint32_t* incs,
                               float* out, float* raw, int32_t n) {
	uint32_t phase = phaseRef;
	const uint32_t inc = o.inc;
	const bool fast = incs == nullptr && inc < (1u << 29);
	const uint32x4_t steps = {inc, 2u * inc, 3u * inc, 4u * inc};
	// dGain != 0 by its bits (either zero's are 0 once the sign's shifted out): an FP compare, which GCC repeats in
	// the loop, would wait there for the FPU to drain
	const bool ramp = (std::bit_cast<uint32_t>(dGain) << 1) != 0;
	int32_t i = 0;
	while (i < n) {
		if (fast && i + 4 <= n && clearOfEdges<S>(o, phase + inc)) [[likely]] {
			const uint32_t p0 = phase + inc, p1 = p0 + inc, p2 = p1 + inc, p3 = p2 + inc;
			const float32x4_t w = plainAt4<S>(o, vaddq_u32(vdupq_n_u32(phase), steps), p0, p1, p2, p3);
			float32x4_t g;
			if (!ramp) {
				g = vdupq_n_f32(gain);
			}
			else {
				const float g0 = gain + dGain;
				const float g1 = g0 + dGain;
				const float g2 = g1 + dGain;
				gain = g2 + dGain;
				g = float32x4_t{g0, g1, g2, gain};
			}
			vst1q_f32(out + i, vmlaq_f32(vld1q_f32(out + i), g, w));
			if (raw != nullptr) {
				vst1q_f32(raw + i, w);
			}
			phase = p3;
			i += 4;
			continue;
		}
		// Modulated, or near an edge (or the last few): one at a time, band-limited
		const int32_t stop = fast ? std::min(i + 4, n) : n;
		for (; i < stop; i++) {
			phase += (incs != nullptr) ? incs[i] : inc;
			const float w = shapeAt<S>(o, phase);
			gain += dGain;
			out[i] += gain * w;
			if (raw != nullptr) {
				raw[i] = w;
			}
		}
	}
	phaseRef = phase;
}

void oscPass(const OscRun& o, uint32_t& phase, float gain, float dGain, const uint32_t* incs, float* out, float* raw,
             int32_t n) {
	switch (o.shape) {
	case Shape::TRIANGLE:
		oscLoop<Shape::TRIANGLE>(o, phase, gain, dGain, incs, out, raw, n);
		break;
	case Shape::SHARK:
		oscLoop<Shape::SHARK>(o, phase, gain, dGain, incs, out, raw, n);
		break;
	case Shape::SAW:
		oscLoop<Shape::SAW>(o, phase, gain, dGain, incs, out, raw, n);
		break;
	case Shape::REVERSE:
		oscLoop<Shape::REVERSE>(o, phase, gain, dGain, incs, out, raw, n);
		break;
	default:
		oscLoop<Shape::RECT>(o, phase, gain, dGain, incs, out, raw, n);
		break;
	}
}

/// Oscillator 2 hard synced to oscillator 1 (a Bribe mod): reset where oscillator 1 resets, part way through a sample,
/// its step band-limited by putting half of it on the sample before (so oscillator 2 plays a sample late)
void syncPass(const OscRun& o1, uint32_t phase1, const uint32_t* incs1, const OscRun& o2, uint32_t& phaseRef,
              float gain, float dGain, const uint32_t* incs2, float* out, int32_t n, float& held) {
	uint32_t phase = phaseRef;
	float prev = held;
	for (int32_t i = 0; i < n; i++) {
		const uint32_t i1 = (incs1 != nullptr) ? incs1[i] : o1.inc;
		const uint32_t i2 = (incs2 != nullptr) ? incs2[i] : o2.inc;
		const uint32_t before = phase1;
		phase1 += i1;
		phase += i2;
		float now;
		if (phase1 < before) [[unlikely]] {
			const float after = static_cast<float>(phase1) / static_cast<float>(std::max<uint32_t>(i1, 1u));
			const uint32_t newPhase = static_cast<uint32_t>(after * static_cast<float>(i2));
			const float step = naive(o2, 0) - naive(o2, phase - newPhase);
			phase = newPhase;
			now = naive(o2, phase) - step * 0.5f * (1.f - after) * (1.f - after);
			prev += step * 0.5f * after * after;
		}
		else {
			switch (o2.shape) {
			case Shape::TRIANGLE:
				now = shapeAt<Shape::TRIANGLE>(o2, phase);
				break;
			case Shape::SHARK:
				now = shapeAt<Shape::SHARK>(o2, phase);
				break;
			case Shape::SAW:
				now = shapeAt<Shape::SAW>(o2, phase);
				break;
			default:
				now = shapeAt<Shape::RECT>(o2, phase);
				break;
			}
		}
		gain += dGain;
		out[i] += gain * prev;
		prev = now;
	}
	held = prev;
	phaseRef = phase;
}

Shape shapeFor(Wave w, bool third) {
	switch (w) {
	case Wave::TRIANGLE:
		return Shape::TRIANGLE;
	case Wave::SHARK:
		return third ? Shape::REVERSE : Shape::SHARK;
	case Wave::SAW:
		return Shape::SAW;
	default:
		return Shape::RECT;
	}
}

OscRun runFor(Wave w, float inc, bool third) {
	OscRun o{};
	inc = vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(inc), vdup_n_f32(1.f)), vdup_n_f32(0.45f * 4294967296.f)), 0);
	o.inc = static_cast<uint32_t>(inc);
	o.inc2 = o.inc + o.inc;
	o.dt = inc * kInvCycle;
	o.invDt = 1.f / o.dt;
	o.shape = shapeFor(w, third);
	const int32_t r = std::clamp<int32_t>(static_cast<int32_t>(w) - static_cast<int32_t>(Wave::SQUARE), 0, 2);
	o.duty = static_cast<uint32_t>(kDuty[r] * 4294967296.f);
	o.level = kRectLevel[r];
	o.centre = kRectLevel[r] * (2.f * kDuty[r] - 1.f);
	o.corner = std::bit_cast<int32_t>(o.dt) > std::bit_cast<int32_t>(kTriCornerWidth * 0.5f); // both above 0
	return o;
}

/// A waveform's peak (oscillator 3 as the modulation's source, scaled to swing -1 to 1) and its place in the
/// modulation's laws: triangle, reverse sawtooth, sawtooth, rectangle
float peakOf(Shape s) {
	switch (s) {
	case Shape::TRIANGLE:
		return kTrianglePeak;
	case Shape::SHARK:
		return kSharkPeak;
	case Shape::SAW:
	case Shape::REVERSE:
		return 1.f;
	default:
		return kRectLevel[0];
	}
}
int32_t modIndex(Shape s) {
	switch (s) {
	case Shape::REVERSE:
		return 1;
	case Shape::SAW:
		return 2;
	case Shape::RECT:
		return 3;
	default:
		return 0;
	}
}

/// voice.rs's VOLUME_TRACK: the knob's wiper as a fraction of its track
[[gnu::always_inline]] inline float volumeTrack(float v) {
	static constexpr float kAt[6] = {0.f, 0.2f, 0.4f, 0.6f, 0.8f, 1.f};
	static constexpr float kTrack[6] = {0.f, 0.1548f, 0.3777f, 0.6226f, 0.8453f, 1.f};
	v = clamp01(v);
	const int32_t i = std::min<int32_t>(static_cast<int32_t>(v * 5.f), 4);
	return kTrack[i] + (kTrack[i + 1] - kTrack[i]) * (v - kAt[i]) * 5.f;
}

/// A loaded 25K pot's wiper through `series` ohm to the bus, `source` ohm behind it (light.rs channel)
[[gnu::always_inline]] inline float law(float p, float source, float series) {
	p = clamp01(p);
	const float up = source + 25e3f * (1.f - p);
	const float down = __builtin_constant_p(p) ? std::max(25e3f * p, 1e-3f)
	                                           : vget_lane_f32(vmax_f32(vdup_n_f32(25e3f * p), vdup_n_f32(1e-3f)), 0);
	return (down / (up + down)) / (up * down / (up + down) + series);
}

/// Scratch for one render: oscillator 3's samples, the noise the modulation reads, the modulated increments
constexpr int32_t kChunk = 64;
struct Scratch {
	std::array<float, kChunk> osc3, modNoise;
	std::array<uint32_t, kChunk> inc1, inc2;
};

} // namespace

float channel(float volume, Wave wave) {
	if (!above0(volume)) {
		return 0.f;
	}
	static constexpr int32_t kSource[6] = {0, 1, 2, 3, 3, 3};
	return law(volumeTrack(volume), kSourceOhms[kSource[std::min<int32_t>(static_cast<int32_t>(wave), 5)]], 33e3f)
	       * (1.f / kChannelNorm);
}

float noiseChannel(float volume, bool pink) {
	if (!above0(volume)) {
		return 0.f;
	}
	const float ohms = pink ? 26.2e3f : 700.f;
	return law(volumeTrack(volume), ohms, 11e3f) / law(1.f, ohms, 11e3f) * (pink ? kPink : kWhite);
}

float osc2Semis(float x) {
	x = clamp01(x);
	return (-855.506f + x * (1753.088f + x * (-94.505f + x * 19.578f)) + 0.141f) * 0.01f;
}

float osc3Semis(float x) {
	x = clamp01(x);
	return (-862.370f + x * (1806.991f + x * (-206.463f + x * 83.185f)) + 0.092125f) * 0.01f;
}

float osc3FreeSemis(float x) {
	x = clamp01(x);
	const float q = -3797.431f + x * (9228.8f + x * (-4699.331f + x * (3541.6f + x * (-1559.71f + x * 402.07f))));
	// At 8', oscillator 3 rests as key 55.479 would play it
	return (55.479f - 69.f) + (q + 0.0809375f) * 0.01f;
}

float rangeSemis(Range range) {
	static constexpr float kSemis[6] = {-6.74f * 12.f, -24.f, -12.f, 0.f, 12.f, 24.f};
	return kSemis[std::min<int32_t>(static_cast<int32_t>(range), 5)];
}

float wheelDepth(float wheel) {
	const float w = clamp01(wheel);
	return w * (0.828f + w * (0.584f + w * -0.412f));
}

void trigger(Voice& v, float slop, uint32_t seed) {
	auto rnd = [&]() { return uniform(seed); };
	slop = std::clamp(slop, 0.f, 1.f);
	v.slop = slop;
	for (auto& o : v.osc) {
		// Each oscillator a little off its key (sigma about 6 cents at full slop), and its wander somewhere in its
		// range; the oscillators free run, so each note starts them anywhere in their cycles
		o.detune = (rnd() + rnd() + rnd()) * 0.06f * slop;
		o.drift = (rnd() + rnd()) * 0.03f * slop;
		o.phase = static_cast<uint32_t>(static_cast<int32_t>(seed));
		rnd();
	}
	v.seed = seed | 1u;
}

namespace {

void renderChunk(Voice& v, const Settings& s, const OscRun& o1, const OscRun& o2, const OscRun& o3, float* out,
                 int32_t n, float* fm, Scratch& sc, const float (&target)[4], const float (&step)[4]) {
	const float mix = clamp01(s.modMix);
	const bool modulating = above0(s.modDepth) && (s.oscMod || fm != nullptr);
	const bool fmOn = above0(s.fm);
	const bool noiseHeard = above0(target[3]) || above0(v.noiseGain);
	const bool modNoise = modulating && above0(mix);
	const bool run3 = above0(target[2]) || above0(v.gain[2]) || modulating || fmOn;
	std::fill_n(out, n, 0.f);

	// Oscillator 3 first: heard, and the modulation's source
	if (run3) {
		oscPass(o3, v.osc[2].phase, v.gain[2], step[2], nullptr, out, sc.osc3.data(), n);
	}

	// The noise: white in its band, or pink in its; the modulation takes pink (white selected) or red (pink)
	if (noiseHeard || modNoise) {
		uint32_t seed = v.seed;
		float pk0 = v.pink[0], pk1 = v.pink[1], pk2 = v.pink[2], red = v.red, band = v.band, bandHp = v.bandHp;
		float g = v.noiseGain;
		const float dg = step[3];
		const bool pinkPath = s.pink || modNoise;
		for (int32_t i = 0; i < n; i++) {
			const float w = uniform(seed) * kWhiteScale;
			float src = w;
			if (pinkPath) {
				pk0 = kPinkPoles[0] * pk0 + w * kPinkGains[0];
				pk1 = kPinkPoles[1] * pk1 + w * kPinkGains[1];
				pk2 = kPinkPoles[2] * pk2 + w * kPinkGains[2];
				const float pink = 0.25f * (pk0 + pk1 + pk2 + w * 0.1848f);
				red = kRed[0] * red + kRed[1] * pink;
				sc.modNoise[i] = s.pink ? red : pink;
				if (s.pink) {
					src = pink;
				}
			}
			const float lpA = s.pink ? kPinkLp : kWhiteLp;
			const float hpA = s.pink ? kPinkHp : kWhiteHp;
			band += (src - band) * lpA;
			bandHp = hpA * bandHp + (1.f - hpA) * band;
			g += dg;
			out[i] += g * (band - bandHp);
		}
		v.seed = seed;
		v.pink = {pk0, pk1, pk2};
		v.red = red;
		v.band = band;
		v.bandHp = bandHp;
	}

	// The modulation, from oscillator 3's sample before each one (its swing to -1..1) and the noise, through the
	// wheel: the oscillators' pitch, the filter's cutoff (handed to the ladder), and 3 > 1 FM (a Bribe mod)
	const uint32_t* incs1 = nullptr;
	const uint32_t* incs2 = nullptr;
	if (modulating || fmOn) {
		const float peak = peakOf(o3.shape);
		const int32_t mi = modIndex(o3.shape);
		const float swing = kModSwing[mi] / peak, centre = kModCentre[mi];
		const float noiseSemis = kNoiseSemisRms / (s.pink ? kRedRms : kPinkRms);
		const float noiseOct = kNoiseOctavesRms / (s.pink ? kRedRms : kPinkRms);
		const float depth = modulating ? s.modDepth : 0.f;
		const float fmIndex = s.fm * 2.f / peak;
		const float inc1F = static_cast<float>(o1.inc), inc2F = static_cast<float>(o2.inc);
		constexpr float kMaxInc = 0.45f * 4294967296.f;
		float last3 = v.osc3;
		for (int32_t i = 0; i < n; i++) {
			const float o = last3 * swing + centre;
			const float m = (1.f - mix) * o + (modNoise ? mix * sc.modNoise[i] * noiseSemis : 0.f);
			const float r = s.oscMod ? fastExp2(depth * m * (1.f / 12.f)) : 1.f;
			const float f1 = inc1F * r * (fmOn ? 1.f + fmIndex * last3 : 1.f);
			sc.inc1[i] = static_cast<uint32_t>(clampNeon(f1, 0.f, kMaxInc));
			sc.inc2[i] = static_cast<uint32_t>(clampNeon(inc2F * r, 0.f, kMaxInc));
			if (fm != nullptr) {
				fm[i] =
				    depth * ((1.f - mix) * o * kFilterPerSemitone + (modNoise ? mix * sc.modNoise[i] * noiseOct : 0.f));
			}
			last3 = run3 ? sc.osc3[i] : 0.f;
		}
		incs1 = sc.inc1.data();
		incs2 = s.oscMod ? sc.inc2.data() : nullptr;
	}
	v.osc3 = run3 ? sc.osc3[n - 1] : 0.f;

	// Oscillators 1 and 2
	const bool hear1 = above0(target[0]) || above0(v.gain[0]);
	const bool hear2 = above0(target[1]) || above0(v.gain[1]);
	const uint32_t phase1 = v.osc[0].phase;
	if (hear1) {
		oscPass(o1, v.osc[0].phase, v.gain[0], step[0], incs1, out, nullptr, n);
	}
	else if (incs1 != nullptr) {
		for (int32_t i = 0; i < n; i++) {
			v.osc[0].phase += incs1[i];
		}
	}
	else {
		v.osc[0].phase += o1.inc * static_cast<uint32_t>(n);
	}
	if (hear2) {
		if (s.sync) {
			syncPass(o1, phase1, incs1, o2, v.osc[1].phase, v.gain[1], step[1], incs2, out, n, v.syncHeld);
		}
		else {
			oscPass(o2, v.osc[1].phase, v.gain[1], step[1], incs2, out, nullptr, n);
		}
	}
	v.gain = {v.gain[0] + step[0] * n, v.gain[1] + step[1] * n, v.gain[2] + step[2] * n};
	v.noiseGain += step[3] * n;

	// The coupling: the waveforms' droop. The TPT one pole (lp = hp + g(x - hp), hp moving on by twice that) folded
	// so only one multiply-add waits on the last sample. Four at a time, the four states first: the A9's in-order
	// FPU then waits on the state's chain alone, not on the outputs between its links
	constexpr float kKeep = 1.f - 2.f * kCouplingG, kTake = 2.f * kCouplingG, kOut = 1.f - kCouplingG;
	float hp = v.hp;
	int32_t i = 0;
	for (; i + 4 <= n; i += 4) {
		const float x0 = out[i], x1 = out[i + 1], x2 = out[i + 2], x3 = out[i + 3];
		const float h1 = hp * kKeep + kTake * x0;
		const float h2 = h1 * kKeep + kTake * x1;
		const float h3 = h2 * kKeep + kTake * x2;
		const float h4 = h3 * kKeep + kTake * x3;
		out[i] = (x0 - hp) * kOut;
		out[i + 1] = (x1 - h1) * kOut;
		out[i + 2] = (x2 - h2) * kOut;
		out[i + 3] = (x3 - h3) * kOut;
		hp = h4;
	}
	for (; i < n; i++) {
		const float x = out[i];
		out[i] = (x - hp) * kOut;
		hp = hp * kKeep + kTake * x;
	}
	v.hp = hp;
}

} // namespace

void render(Voice& v, const Settings& s, uint32_t baseIncrement, float* out, int32_t n, float* fm) {
	if (n <= 0) {
		return;
	}
	// The slow wander, once a buffer: each oscillator's own, back towards its key over a couple of seconds
	if (v.slop > 0.f) {
		for (auto& o : v.osc) {
			o.drift = o.drift * 0.9986f + uniform(v.seed) * 0.0042f * v.slop;
		}
	}

	const float base = static_cast<float>(baseIncrement);
	constexpr float kA4Inc = 440.f / kRate * 4294967296.f;
	auto semisOf = [&](int32_t i, float semis) { return (semis + v.osc[i].detune + v.osc[i].drift) * (1.f / 12.f); };
	const OscRun o1 = runFor(s.wave[0], base * fastExp2(semisOf(0, s.semitones[0])), false);
	const OscRun o2 = runFor(s.wave[1], base * fastExp2(semisOf(1, s.semitones[1])), false);
	const OscRun o3 = runFor(s.wave[2],
	                         s.osc3Keys ? base * fastExp2(semisOf(2, s.semitones[2]))
	                                    : kA4Inc * fastExp2(semisOf(2, s.osc3FreeSemis)),
	                         true);

	const float target[4] = {s.gain[0], s.gain[1], s.gain[2] * kOsc3Level, s.noise};
	if (!v.started) {
		v.gain = {target[0], target[1], target[2]};
		v.noiseGain = target[3];
		v.started = true;
	}
	const float invN = 1.f / static_cast<float>(n);
	const float step[4] = {(target[0] - v.gain[0]) * invN, (target[1] - v.gain[1]) * invN,
	                       (target[2] - v.gain[2]) * invN, (target[3] - v.noiseGain) * invN};

	Scratch sc;
	for (int32_t done = 0; done < n; done += kChunk) {
		const int32_t m = std::min(kChunk, n - done);
		renderChunk(v, s, o1, o2, o3, out + done, m, (s.filterMod && fm != nullptr) ? fm + done : nullptr, sc, target,
		            step);
	}
	v.gain = {target[0], target[1], target[2]};
	v.noiseGain = target[3];
}

} // namespace deluge::dsp::drum_synth::broog
