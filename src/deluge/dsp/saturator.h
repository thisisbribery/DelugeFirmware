/*
 * Copyright © 2026 thisisbribery
 *
 * This file is part of The Synthstrom Audible Deluge Firmware.
 *
 * The Synthstrom Audible Deluge Firmware is free software: you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program.
 * If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define DELUGE_SATURATOR_NEON 1
#endif

namespace deluge::dsp {

/// Saturation curves. CLASSIC is the original Deluge tanh table, kept so old songs sound the same.
enum class SaturationType : uint8_t {
	CLASSIC,
	TAPE, // smooth, slightly lopsided (even harmonics), turns into a hard clip at the top of the knob
	WARM, // softest knee, more lopsided, still hardens at the top
	CLIP, // firmer knee, hardens sooner
	HARD, // hard clip all the way
	FOLD, // soft wavefolder: goes bright and metallic as drive rises
	NUM_TYPES,
};

inline constexpr const char* kSaturationTypeNames[] = {"classic", "tape", "warm", "clip", "hard", "fold"};
static_assert(std::size(kSaturationTypeNames) == static_cast<size_t>(SaturationType::NUM_TYPES));

inline const char* saturationTypeToString(SaturationType type) {
	return kSaturationTypeNames[static_cast<size_t>(type)];
}
inline SaturationType stringToSaturationType(const char* string) {
	for (size_t i = 0; i < std::size(kSaturationTypeNames); i++) {
		if (!strcmp(string, kSaturationTypeNames[i])) {
			return static_cast<SaturationType>(i);
		}
	}
	return SaturationType::TAPE;
}

/// User-facing settings, as shown in the menus.
struct SaturationSettings {
	SaturationType type = SaturationType::TAPE;
	/// 0 = off, up to kMaxDrive. Comes from the UNPATCHED_SATURATION param, set before each render.
	float drive = 0.f;

	static constexpr int32_t kMaxDrive = 50;

	bool operator==(const SaturationSettings&) const = default;

	/// The old 1..15 "clippingAmount" mapped onto the 1..50 drive scale, and back (round trip is exact).
	static constexpr uint8_t driveFromLegacy(int32_t legacy) { return (legacy * 10 + 1) / 3; }
	static constexpr uint8_t legacyFromDrive(int32_t drive) {
		return drive ? std::clamp<int32_t>((drive * 3 + 5) / 10, 1, 15) : 0;
	}

	/// The param as a drive: the bottom is off, and in between it's continuous so knob turns and automation are smooth.
	/// Lines up with the 0..50 the menu shows.
	static float driveFromParam(int32_t value) {
		return static_cast<float>(static_cast<uint32_t>(value) ^ 0x80000000u) * (kMaxDrive / 4294967296.f);
	}
	/// A whole-number drive (files from before saturation was a param) as the param value the menu shows it at.
	static constexpr int32_t paramFromDrive(int32_t drive) {
		if (drive >= kMaxDrive) {
			return 2147483647;
		}
		return static_cast<int32_t>(static_cast<uint32_t>(std::max<int32_t>(drive, 0)) * 85899345u - 2147483648u);
	}
};

/// One-knob drive that behaves like an analog input stage: pure input gain into the curve (up to +36 dB, steepest
/// at the top) with no level compensation, and a fixed ceiling at about normal peak level. So it gets denser and
/// louder as it goes up. The soft curves morph into a hard clip over the top half of the knob.
/// First-order antiderivative antialiasing throughout. Processes q31 audio in place.
class Saturator {
public:
	struct Channel {
		float prev = 0.f;  // previous curve input, for antialiasing
		float prevF = 0.f; // its antiderivative
		float dcIn = 0.f;  // DC blocker
		float dcOut = 0.f;
		SaturationType prevType = SaturationType::CLASSIC;
		float prevHardness = -1.f;
	};

	/// unit is the q31 level where the curve's knee sits at drive 1: about where normal signals peak.
	void configure(const SaturationSettings& s, float unit) {
		type_ = s.type;
		float t = (std::max(s.drive, 1.f) - 1.f) * (1.f / (SaturationSettings::kMaxDrive - 1));
		float drive = std::pow(10.f, kMaxDriveDb * std::pow(t, 1.7f) * (1.f / 20.f));
		inGain_ = drive / unit;
		outGain_ = unit;

		switch (type_) {
		case SaturationType::WARM:
			bias_ = 0.25f;
			hardness_ = smoothstep(t, 0.6f, 1.f);
			break;
		case SaturationType::CLIP:
			bias_ = 0.08f;
			hardness_ = smoothstep(t, 0.35f, 0.9f);
			break;
		case SaturationType::HARD:
		case SaturationType::FOLD:
			bias_ = 0.f;
			hardness_ = 0.f;
			break;
		default:
			bias_ = 0.12f;
			hardness_ = smoothstep(t, 0.5f, 1.f);
			break;
		}
		// Quantised so the per-channel antiderivative cache isn't invalidated by tiny changes
		hardness_ = std::round(hardness_ * 64.f) * (1.f / 64.f);
		biasOffset_ = shape(bias_);
	}

	/// Mono buffer, or one channel of a buffer with the given stride.
	void process(int32_t* buffer, size_t numSamples, Channel& ch, size_t stride = 1) const {
#ifdef DELUGE_SATURATOR_NEON
		if (stride == 1) {
			Channel* chans[2] = {&ch, &ch};
			return processVector<1>(buffer, numSamples, chans);
		}
#endif
		switch (type_) {
		case SaturationType::WARM:
			return run<SaturationType::WARM>(buffer, numSamples, ch, stride);
		case SaturationType::CLIP:
			return run<SaturationType::CLIP>(buffer, numSamples, ch, stride);
		case SaturationType::HARD:
			return run<SaturationType::HARD>(buffer, numSamples, ch, stride);
		case SaturationType::FOLD:
			return run<SaturationType::FOLD>(buffer, numSamples, ch, stride);
		default:
			return run<SaturationType::TAPE>(buffer, numSamples, ch, stride);
		}
	}

	/// Interleaved stereo.
	void processStereo(int32_t* buffer, size_t numFrames, Channel& l, Channel& r) const {
#ifdef DELUGE_SATURATOR_NEON
		Channel* chans[2] = {&l, &r};
		processVector<2>(buffer, numFrames * 2, chans);
#else
		process(buffer, numFrames, l, 2);
		process(buffer + 1, numFrames, r, 2);
#endif
	}

	// Where the knee and ceiling sit for a synth voice and for a whole kit or audio clip. The old saturation put
	// its ceiling at 2^23 and 2^25, well under normal levels, which is why it got quieter as it was turned up.
	// These are 3 bits higher, so drive 1 is close to clean and more drive is always louder.
	static constexpr float kVoiceUnit = 67108864.f; // 2^26
	static constexpr float kClipUnit = 268435456.f; // 2^28
	static constexpr float kMaxDriveDb = 36.f;

private:
	static constexpr float kMaxInput = 48.f; // keeps the antiderivative maths well conditioned
	static constexpr float kAntialiasEpsilon = 2e-3f;

	static float smoothstep(float t, float lo, float hi) {
		float u = std::clamp((t - lo) / (hi - lo), 0.f, 1.f);
		return u * u * (3.f - 2.f * u);
	}

	// --- Curves and their antiderivatives (F' = f). All have unity slope at zero and flatten at +-1. ---

	// (15z - 10z^3 + 3z^5) / 8 on [-1, 1]: tanh-like, smooth (C2) into the flat top
	static constexpr float kQuinticScale = 8.f / 15.f;
	static float quintic(float z) {
		float z2 = z * z;
		return z * (1.875f + z2 * (-1.25f + 0.375f * z2));
	}
	static float quinticIntegral(float z) {
		float z2 = z * z;
		return z2 * (0.9375f + z2 * (-0.3125f + 0.0625f * z2));
	}

	// 1.5z - 0.5z^3 on [-1, 1]
	static float cubic(float z) { return z * (1.5f - 0.5f * z * z); }
	static float cubicIntegral(float z) {
		float z2 = z * z;
		return z2 * (0.75f - 0.125f * z2);
	}

	// Triangle with period 4 and peaks at x = 1 + 4k. Sets rising when on an upward slope.
	static float triangle(float x, bool& rising) {
		float u = x + 1.f;
		float q = u * 0.25f;
		int32_t whole = static_cast<int32_t>(q);
		whole -= (static_cast<float>(whole) > q); // floor, without a libm call
		u -= 4.f * static_cast<float>(whole);
		rising = u < 2.f;
		return rising ? u - 1.f : 3.f - u;
	}

	static float hardCurve(float x) { return std::clamp(x, -1.f, 1.f); }
	static float hardIntegral(float x) {
		float a = std::fabs(x);
		return (a >= 1.f) ? a - 0.5f : 0.5f * a * a;
	}

	template <SaturationType T>
	static float softCurve(float x) {
		if constexpr (T == SaturationType::WARM) {
			return x / std::sqrt(1.f + x * x);
		}
		else if constexpr (T == SaturationType::CLIP) {
			float z = x * (2.f / 3.f);
			return (z >= 1.f) ? 1.f : (z <= -1.f) ? -1.f : cubic(z);
		}
		else if constexpr (T == SaturationType::HARD) {
			return hardCurve(x);
		}
		else if constexpr (T == SaturationType::FOLD) {
			bool rising;
			return cubic(triangle(x * (2.f / 3.f), rising));
		}
		else {
			float z = x * kQuinticScale;
			return (z >= 1.f) ? 1.f : (z <= -1.f) ? -1.f : quintic(z);
		}
	}

	template <SaturationType T>
	static float softIntegral(float x) {
		if constexpr (T == SaturationType::WARM) {
			return std::sqrt(1.f + x * x) - 1.f;
		}
		else if constexpr (T == SaturationType::CLIP) {
			float z = std::fabs(x) * (2.f / 3.f);
			return 1.5f * ((z >= 1.f) ? z - 0.375f : cubicIntegral(z));
		}
		else if constexpr (T == SaturationType::HARD) {
			return hardIntegral(x);
		}
		else if constexpr (T == SaturationType::FOLD) { // periodic, falling segments mirror the rising ones
			bool rising;
			float c = cubicIntegral(triangle(x * (2.f / 3.f), rising));
			return 1.5f * (rising ? c : 1.25f - c);
		}
		else {
			float z = std::fabs(x) * kQuinticScale;
			return (1.f / kQuinticScale) * ((z >= 1.f) ? z - 0.3125f : quinticIntegral(z));
		}
	}

	// The soft curve blended towards a hard clip. Both are linear in the blend, so the antiderivative is too.
	template <SaturationType T>
	static float curve(float x, float hardness) {
		float s = softCurve<T>(x);
		return s + hardness * (hardCurve(x) - s);
	}
	template <SaturationType T>
	static float antiderivative(float x, float hardness) {
		float s = softIntegral<T>(x);
		return s + hardness * (hardIntegral(x) - s);
	}

	float shape(float x) const {
		switch (type_) {
		case SaturationType::WARM:
			return curve<SaturationType::WARM>(x, hardness_);
		case SaturationType::CLIP:
			return curve<SaturationType::CLIP>(x, hardness_);
		case SaturationType::HARD:
			return curve<SaturationType::HARD>(x, hardness_);
		case SaturationType::FOLD:
			return curve<SaturationType::FOLD>(x, hardness_);
		default:
			return curve<SaturationType::TAPE>(x, hardness_);
		}
	}

	template <SaturationType T>
	void run(int32_t* buffer, size_t numSamples, Channel& ch, size_t stride) const {
		constexpr float kDcCoef = 0.9993f; // ~5 Hz, removes the DC the bias leaves behind
		const float hardness = hardness_;
		const bool dcBlock = bias_ != 0.f;

		Channel c = ch;
		if (c.prevHardness < 0.f && numSamples != 0) { // just starting: nothing came before the first sample
			c.prev = std::clamp(static_cast<float>(*buffer) * inGain_ + bias_, -kMaxInput, kMaxInput);
		}
		if (c.prevType != T || c.prevHardness != hardness) { // the cached antiderivative belongs to another curve
			c.prevF = antiderivative<T>(c.prev, hardness);
			c.prevType = T;
			c.prevHardness = hardness;
		}
		int32_t* const end = buffer + numSamples * stride;
		for (int32_t* p = buffer; p != end; p += stride) {
			float x = std::clamp(static_cast<float>(*p) * inGain_ + bias_, -kMaxInput, kMaxInput);

			float f = antiderivative<T>(x, hardness);
			float d = x - c.prev;
			float y = (std::fabs(d) < kAntialiasEpsilon) ? curve<T>(0.5f * (x + c.prev), hardness) : (f - c.prevF) / d;
			c.prev = x;
			c.prevF = f;
			y -= biasOffset_;

			if (dcBlock) {
				float dc = y - c.dcIn + kDcCoef * c.dcOut;
				c.dcIn = y;
				c.dcOut = dc;
				y = dc;
			}

			*p = static_cast<int32_t>(std::clamp(y * outGain_, -2147483520.f, 2147483520.f));
		}
		ch = c;
	}

#ifdef DELUGE_SATURATOR_NEON
	// --- NEON: 8 samples a pass, as two vectors A and B whose steps are written side by side (the A9's NEON unit
	// issues in order and each float step takes several cycles, so one vector's chain of steps would mostly wait).
	// Stereo goes through in one pass, interleaved. Each step is the scalar code's step, in the same order, so the
	// output is the same, with one exception: the antialiasing divide is a reciprocal estimate and two Newton steps
	// (a few ulp; the A9 has no vector divide and the scalar one is slow). Float compares are lane masks, so there
	// are no FPSCR waits. Constants that multiply are lanes of 2-float registers, so both chains get registers.
	// Out of line, so a voice's render doesn't grow. ---

	using V = float32x4_t;
	using H = float32x2_t;
	struct Q {
		V a, b;
	}; ///< vectors A and B
	struct M {
		uint32x4_t a, b;
	}; ///< their lane masks
	static V dup(float v) { return vdupq_n_f32(v); }
	static H pair(float a, float b) { return vset_lane_f32(b, vdup_n_f32(a), 1); }

	static Q add(Q x, Q y) { return {vaddq_f32(x.a, y.a), vaddq_f32(x.b, y.b)}; }
	static Q add(Q x, V c) { return {vaddq_f32(x.a, c), vaddq_f32(x.b, c)}; }
	static Q sub(Q x, Q y) { return {vsubq_f32(x.a, y.a), vsubq_f32(x.b, y.b)}; }
	static Q sub(Q x, V c) { return {vsubq_f32(x.a, c), vsubq_f32(x.b, c)}; }
	static Q sub(V c, Q x) { return {vsubq_f32(c, x.a), vsubq_f32(c, x.b)}; }
	static Q mul(Q x, Q y) { return {vmulq_f32(x.a, y.a), vmulq_f32(x.b, y.b)}; }
	static Q mul(V c, Q x) { return {vmulq_f32(c, x.a), vmulq_f32(c, x.b)}; }
	template <int L>
	static Q mul(Q x, H k) {
		return {vmulq_lane_f32(x.a, k, L), vmulq_lane_f32(x.b, k, L)};
	}
	static Q mla(V c, Q x, Q y) { return {vmlaq_f32(c, x.a, y.a), vmlaq_f32(c, x.b, y.b)}; } // c + x * y
	template <int L>
	static Q mla(Q s, Q x, H k) {
		return {vmlaq_lane_f32(s.a, x.a, k, L), vmlaq_lane_f32(s.b, x.b, k, L)};
	}
	template <int L>
	static Q mla(V c, Q x, H k) {
		return {vmlaq_lane_f32(c, x.a, k, L), vmlaq_lane_f32(c, x.b, k, L)};
	}
	template <int L>
	static Q mls(V c, Q x, H k) {
		return {vmlsq_lane_f32(c, x.a, k, L), vmlsq_lane_f32(c, x.b, k, L)};
	} // c - x * k
	static Q abs(Q x) { return {vabsq_f32(x.a), vabsq_f32(x.b)}; }
	static Q clamp(Q x, V lo, V hi) { return {vminq_f32(vmaxq_f32(x.a, lo), hi), vminq_f32(vmaxq_f32(x.b, lo), hi)}; }
	static M ge(Q x, V c) { return {vcgeq_f32(x.a, c), vcgeq_f32(x.b, c)}; }
	static M lt(Q x, V c) { return {vcltq_f32(x.a, c), vcltq_f32(x.b, c)}; }
	static Q select(M m, Q x, Q y) { return {vbslq_f32(m.a, x.a, y.a), vbslq_f32(m.b, x.b, y.b)}; }

	/// What the curves multiply by, as lanes. Each type uses some of them.
	struct Lanes {
		H scaleHalf;    ///< {the type's input scale, 0.5}
		H hardOutScale; ///< {hardness, the integral's output scale}
		H coefs;        ///< {the integral's inner coefficient, the quintic's (TAPE) / FOLD's 0.25}
	};
	template <SaturationType T>
	Lanes lanes() const {
		if constexpr (T == SaturationType::TAPE) {
			return {pair(kQuinticScale, 0.5f), pair(hardness_, 1.f / kQuinticScale), pair(0.0625f, 0.375f)};
		}
		else {
			return {pair(2.f / 3.f, 0.5f), pair(hardness_, 1.5f), pair(0.125f, 0.25f)};
		}
	}

	// z * (1.875f + z2 * (-1.25f + 0.375f * z2))
	static Q quinticV(Q z, const Lanes& k) {
		Q z2 = mul(z, z);
		return mul(z, mla(dup(1.875f), z2, mla<1>(dup(-1.25f), z2, k.coefs)));
	}
	// z2 * (0.9375f + z2 * (-0.3125f + 0.0625f * z2))
	static Q quinticIntegralV(Q z, const Lanes& k) {
		Q z2 = mul(z, z);
		return mul(z2, mla(dup(0.9375f), z2, mla<0>(dup(-0.3125f), z2, k.coefs)));
	}
	// z * (1.5f - 0.5f * z * z)
	static Q cubicV(Q z, const Lanes& k) { return mul(z, sub(dup(1.5f), mul(mul<1>(z, k.scaleHalf), z))); }
	// z2 * (0.75f - 0.125f * z2)
	static Q cubicIntegralV(Q z, const Lanes& k) {
		Q z2 = mul(z, z);
		return mul(z2, mls<0>(dup(0.75f), z2, k.coefs));
	}
	static Q triangleV(Q x, M& rising, const Lanes& k) {
		Q u = add(x, dup(1.f));
		Q q = mul<1>(u, k.coefs);
		int32x4_t wa = vcvtq_s32_f32(q.a), wb = vcvtq_s32_f32(q.b);
		wa = vaddq_s32(wa, vreinterpretq_s32_u32(vcgtq_f32(vcvtq_f32_s32(wa), q.a))); // floor
		wb = vaddq_s32(wb, vreinterpretq_s32_u32(vcgtq_f32(vcvtq_f32_s32(wb), q.b)));
		u = sub(u, mul(dup(4.f), Q{vcvtq_f32_s32(wa), vcvtq_f32_s32(wb)}));
		rising = lt(u, dup(2.f));
		return select(rising, sub(u, dup(1.f)), sub(dup(3.f), u));
	}
	static Q hardCurveV(Q x) { return clamp(x, dup(-1.f), dup(1.f)); }
	static Q hardIntegralV(Q x, const Lanes& k) {
		Q a = abs(x);
		return select(ge(a, dup(1.f)), add(a, dup(-0.5f)), mul(mul<1>(a, k.scaleHalf), a));
	}

	template <SaturationType T>
	static Q softCurveV(Q x, const Lanes& k) {
		if constexpr (T == SaturationType::WARM) {
			// x / sqrt(1 + x^2), as x times a reciprocal square root estimate and two Newton steps
			Q a = mla(dup(1.f), x, x);
			Q e = {vrsqrteq_f32(a.a), vrsqrteq_f32(a.b)};
			e = mul(e, mls<1>(dup(1.5f), mul(mul(a, e), e), k.scaleHalf));
			e = mul(e, mls<1>(dup(1.5f), mul(mul(a, e), e), k.scaleHalf));
			return mul(x, e);
		}
		else if constexpr (T == SaturationType::CLIP) {
			return cubicV(hardCurveV(mul<0>(x, k.scaleHalf)), k);
		}
		else if constexpr (T == SaturationType::HARD) {
			return hardCurveV(x);
		}
		else if constexpr (T == SaturationType::FOLD) {
			M rising;
			return cubicV(triangleV(mul<0>(x, k.scaleHalf), rising, k), k);
		}
		else {
			return quinticV(hardCurveV(mul<0>(x, k.scaleHalf)), k);
		}
	}

	static V sqrtLanes(V a) {
		V r = vsetq_lane_f32(std::sqrt(vgetq_lane_f32(a, 0)), a, 0);
		r = vsetq_lane_f32(std::sqrt(vgetq_lane_f32(a, 1)), r, 1);
		r = vsetq_lane_f32(std::sqrt(vgetq_lane_f32(a, 2)), r, 2);
		return vsetq_lane_f32(std::sqrt(vgetq_lane_f32(a, 3)), r, 3);
	}

	template <SaturationType T>
	static Q softIntegralV(Q x, const Lanes& k) {
		if constexpr (T == SaturationType::WARM) {
			// The square root has to be the exact one here, as the antialiasing divides its differences by small steps
			Q a = mla(dup(1.f), x, x);
			return sub(Q{sqrtLanes(a.a), sqrtLanes(a.b)}, dup(1.f));
		}
		else if constexpr (T == SaturationType::CLIP) {
			Q z = mul<0>(abs(x), k.scaleHalf);
			return mul<1>(select(ge(z, dup(1.f)), sub(z, dup(0.375f)), cubicIntegralV(z, k)), k.hardOutScale);
		}
		else if constexpr (T == SaturationType::HARD) {
			return hardIntegralV(x, k);
		}
		else if constexpr (T == SaturationType::FOLD) {
			M rising;
			Q c = cubicIntegralV(triangleV(mul<0>(x, k.scaleHalf), rising, k), k);
			return mul<1>(select(rising, c, sub(dup(1.25f), c)), k.hardOutScale);
		}
		else {
			Q z = mul<0>(abs(x), k.scaleHalf);
			return mul<1>(select(ge(z, dup(1.f)), add(z, dup(-0.3125f)), quinticIntegralV(z, k)), k.hardOutScale);
		}
	}

	// HARD and FOLD have no hardness, and the others none below a point on the knob. Blending by 0 leaves the soft
	// curve exactly as it is (the curves never give -0), so it's skipped then.
	static constexpr bool hasBias(SaturationType t) { return t != SaturationType::HARD && t != SaturationType::FOLD; }
	template <SaturationType T, bool kBlend>
	static Q curveV(Q x, const Lanes& k) {
		Q s = softCurveV<T>(x, k);
		if constexpr (kBlend) {
			s = mla<0>(s, sub(hardCurveV(x), s), k.hardOutScale);
		}
		return s;
	}
	template <SaturationType T, bool kBlend>
	static Q antiderivativeV(Q x, const Lanes& k) {
		Q s = softIntegralV<T>(x, k);
		if constexpr (kBlend) {
			s = mla<0>(s, sub(hardIntegralV(x, k), s), k.hardOutScale);
		}
		return s;
	}

	/// C = 1: mono, chans[0]. C = 2: interleaved stereo, chans[0] and [1]. numSamples counts both channels.
	template <SaturationType T, bool kBlend, int C>
	[[gnu::noinline]] void runVector(int32_t* buffer, size_t numSamples, Channel* const* chans) const {
		constexpr float kDcCoef = 0.9993f;
		constexpr bool kDcBlock = hasBias(T); // bias_ != 0
		constexpr int kShift = 4 - C;         // lanes back to the same channel's previous sample
		const float hardness = hardness_;

		float prev[4] = {}, prevF[4] = {}, dcIn[4] = {};
		float dcOut[2] = {};
		for (int c = 0; c < C; c++) {
			Channel& ch = *chans[c];
			if (ch.prevHardness < 0.f && numSamples != 0) { // just starting: nothing came before the first sample
				ch.prev = std::clamp(static_cast<float>(buffer[c]) * inGain_ + bias_, -kMaxInput, kMaxInput);
			}
			if (ch.prevType != T || ch.prevHardness != hardness) {
				ch.prevF = antiderivative<T>(ch.prev, hardness);
				ch.prevType = T;
				ch.prevHardness = hardness;
			}
			prev[kShift + c] = ch.prev;
			prevF[kShift + c] = ch.prevF;
			dcIn[kShift + c] = ch.dcIn;
			dcOut[c] = ch.dcOut;
		}
		V xLast = vld1q_f32(prev);
		V fLast = vld1q_f32(prevF);
		V yLast = vld1q_f32(dcIn);
		// Mono: the DC blocker's state in lane 1. Stereo: L and R
		H dc = (C == 2) ? vld1_f32(dcOut) : vdup_n_f32(dcOut[0]);

		const Lanes k = lanes<T>();
		const H gains = pair(inGain_, outGain_);
		const H biases = pair(bias_, biasOffset_);
		const H dcCoefEpsilon = pair(kDcCoef, kAntialiasEpsilon);

		// The DC blocker, y - dcIn + kDcCoef * dcOut a sample at a time, is the one serial part. It runs a pass
		// behind, on the previous pass's samples, its steps put between this pass's (so the NEON unit doesn't wait
		// on them). The first pass has nothing before it: its steps run on zeros and are thrown away.
		const size_t numVector = numSamples & ~size_t{7};
		int32_t scratch[8];
		int32_t* pendingOut = scratch;
		Q pending = {vdupq_n_f32(0.f), vdupq_n_f32(0.f)};
		uint32x2_t first = vdup_n_u32(0xFFFFFFFFu);
		H even = dc, out[4];
		auto dcStep = [&]<int J>() {
			if constexpr (kDcBlock) {
				const H u = (J & 4) ? ((J & 2) ? vget_high_f32(pending.b) : vget_low_f32(pending.b))
				                    : ((J & 2) ? vget_high_f32(pending.a) : vget_low_f32(pending.a));
				if constexpr (C == 2) { // L and R side by side, a frame a step
					if constexpr (J < 4) {
						const H uf = (J & 2) ? ((J & 1) ? vget_high_f32(pending.b) : vget_low_f32(pending.b))
						                     : ((J & 1) ? vget_high_f32(pending.a) : vget_low_f32(pending.a));
						dc = vmla_lane_f32(uf, dc, dcCoefEpsilon, 0);
						out[J] = dc;
					}
				}
				else if constexpr (J % 2 == 0) { // lane 0 from the previous step's lane 1
					even = vmla_lane_f32(u, vdup_lane_f32(dcCoefEpsilon, 0), dc, 1);
				}
				else { // lane 1 from lane 0
					dc = vmla_lane_f32(u, vdup_lane_f32(dcCoefEpsilon, 0), even, 0);
					out[J / 2] = vbsl_f32(vreinterpret_u32_u64(vdup_n_u64(0xFFFFFFFFu)), even, dc);
				}
			}
		};
		// No clamp needed before the conversion: |y| stays under 3 (the curves' ceiling plus the DC blocker's
		// overshoot), so y * unit stays well inside the q31 range for both units
		auto store = [&](Q y, int32_t* p) {
			y = mul<1>(y, gains);
			vst1q_s32(p, vcvtq_s32_f32(y.a));
			vst1q_s32(p + 4, vcvtq_s32_f32(y.b));
		};
		auto storePending = [&]() { store(Q{vcombine_f32(out[0], out[1]), vcombine_f32(out[2], out[3])}, pendingOut); };

		for (size_t i = 0; i < numVector; i += 8) {
			const H dcBefore = dc;
			const V bias = vdupq_lane_f32(biases, 0);
			Q x = mul<0>(Q{vcvtq_f32_s32(vld1q_s32(buffer + i)), vcvtq_f32_s32(vld1q_s32(buffer + i + 4))}, gains);
			dcStep.template operator()<0>();
			x = clamp(add(x, bias), dup(-kMaxInput), dup(kMaxInput));
			Q xp = {vextq_f32(xLast, x.a, kShift), vextq_f32(x.a, x.b, kShift)};
			Q d = sub(x, xp);
			Q r = {vrecpeq_f32(d.a), vrecpeq_f32(d.b)};
			dcStep.template operator()<1>();
			Q f = antiderivativeV<T, kBlend>(x, k);
			dcStep.template operator()<2>();
			r = mul(r, Q{vmlsq_f32(dup(2.f), d.a, r.a), vmlsq_f32(dup(2.f), d.b, r.b)});
			Q fp = {vextq_f32(fLast, f.a, kShift), vextq_f32(f.a, f.b, kShift)};
			xLast = x.b;
			fLast = f.b;
			dcStep.template operator()<3>();
			r = mul(r, Q{vmlsq_f32(dup(2.f), d.a, r.a), vmlsq_f32(dup(2.f), d.b, r.b)});
			Q mid = curveV<T, kBlend>(mul<1>(add(x, xp), k.scaleHalf), k);
			dcStep.template operator()<4>();
			Q y = mul(sub(f, fp), r);
			const V epsilon = vdupq_lane_f32(dcCoefEpsilon, 1);
			M small = {vcaltq_f32(d.a, epsilon), vcaltq_f32(d.b, epsilon)};
			dcStep.template operator()<5>();
			y = sub(select(small, mid, y), vdupq_lane_f32(biases, 1));
			dcStep.template operator()<6>();

			if constexpr (kDcBlock) {
				Q u = sub(y, Q{vextq_f32(yLast, y.a, kShift), vextq_f32(y.a, y.b, kShift)});
				yLast = y.b;
				dcStep.template operator()<7>();
				storePending();
				dc = vbsl_f32(first, dcBefore, dc); // the first pass's steps were on nothing
				first = vdup_n_u32(0);
				pending = u;
				pendingOut = buffer + i;
			}
			else {
				store(y, buffer + i);
			}
		}
		if constexpr (kDcBlock) {
			if (numVector != 0) {
				dcStep.template operator()<0>();
				dcStep.template operator()<1>();
				dcStep.template operator()<2>();
				dcStep.template operator()<3>();
				dcStep.template operator()<4>();
				dcStep.template operator()<5>();
				dcStep.template operator()<6>();
				dcStep.template operator()<7>();
				storePending();
			}
		}

		vst1q_f32(prev, xLast);
		vst1q_f32(prevF, fLast);
		vst1q_f32(dcIn, yLast);
		vst1_f32(dcOut, dc);
		for (int c = 0; c < C; c++) {
			Channel& ch = *chans[c];
			ch.prev = prev[kShift + c];
			ch.prevF = prevF[kShift + c];
			if constexpr (kDcBlock) {
				ch.dcIn = dcIn[kShift + c];
				ch.dcOut = dcOut[C == 2 ? c : 1];
			}
			// What's left (none for a usual buffer): the scalar loop, divide and all
			if (numVector < numSamples) {
				run<T>(buffer + numVector + c, (numSamples - numVector) / C, ch, C);
			}
		}
	}

	template <int C>
	void processVector(int32_t* buffer, size_t numSamples, Channel* const* chans) const {
		const bool blend = hardness_ != 0.f;
		switch (type_) {
		case SaturationType::WARM:
			return blend ? runVector<SaturationType::WARM, true, C>(buffer, numSamples, chans)
			             : runVector<SaturationType::WARM, false, C>(buffer, numSamples, chans);
		case SaturationType::CLIP:
			return blend ? runVector<SaturationType::CLIP, true, C>(buffer, numSamples, chans)
			             : runVector<SaturationType::CLIP, false, C>(buffer, numSamples, chans);
		case SaturationType::HARD:
			return runVector<SaturationType::HARD, false, C>(buffer, numSamples, chans);
		case SaturationType::FOLD:
			return runVector<SaturationType::FOLD, false, C>(buffer, numSamples, chans);
		default:
			return blend ? runVector<SaturationType::TAPE, true, C>(buffer, numSamples, chans)
			             : runVector<SaturationType::TAPE, false, C>(buffer, numSamples, chans);
		}
	}
#endif

	SaturationType type_ = SaturationType::TAPE;
	float inGain_ = 0.f;
	float outGain_ = 0.f;
	float bias_ = 0.f;
	float biasOffset_ = 0.f;
	float hardness_ = 0.f;
};

} // namespace deluge::dsp
