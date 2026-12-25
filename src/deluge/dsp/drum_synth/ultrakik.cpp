/*
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/ultrakik.h"
#include "dsp/drum_synth/four.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace deluge::dsp::drum_synth::ultrakik {

namespace {

// The body is an integer phase, 2^32 to the cycle, and its sine. Everything after it is float, four samples at a time,
// with the work that doesn't change worked out once per chunk or per settings change.

using four::F4;
using four::U4;

constexpr int32_t kNoiseBits = 29;

/// Noise, q29, through a one pole low pass (coef, q31), or what that takes away. Returns the noise's state after them.
template <bool kHigh>
[[gnu::noinline, gnu::hot]] uint32_t fillNoise(int32_t* __restrict out, int32_t n, uint32_t state, int32_t coef,
                                               int32_t& low) {
	int32_t y = low;
	for (const int32_t* end = out + n; out < end; out += 2) {
#pragma GCC unroll 2
		for (int32_t i = 0; i < 2; i++) {
			state ^= state << 13;
			state ^= state >> 17;
			state ^= state << 5;
			const int32_t x = static_cast<int32_t>(state) >> (31 - kNoiseBits);
			y += static_cast<int32_t>((static_cast<int64_t>(x - y) * coef) >> 32) << 1;
			out[i] = kHigh ? x - y : y;
		}
	}
	low = y;
	return state;
}
inline int32_t noiseCoef(float k) {
	return static_cast<int32_t>(k * 2147483520.f);
}

/// Two groups of four at a time through a chunk
template <typename F>
[[gnu::always_inline]] inline void overEights(const float* in, float* x, int32_t n, F f) {
	for (int32_t i = 0; i < n; i += 8) {
		const F4 a = f(vld1q_f32(in + i));
		const F4 b = f(vld1q_f32(in + i + 4));
		vst1q_f32(x + i, a);
		vst1q_f32(x + i + 4, b);
	}
}

/// x += y(i) z level
template <typename F>
[[gnu::always_inline]] inline void addProduct(float* __restrict x, F y, const float* __restrict z, float level,
                                              int32_t n) {
	const float32x2_t by = vdup_n_f32(level);
	for (int32_t i = 0; i < n; i += 8) {
		const F4 a = vmulq_lane_f32(vld1q_f32(z + i), by, 0);
		const F4 b = vmulq_lane_f32(vld1q_f32(z + i + 4), by, 0);
		vst1q_f32(x + i, vmlaq_f32(vld1q_f32(x + i), y(i), a));
		vst1q_f32(x + i + 4, vmlaq_f32(vld1q_f32(x + i + 4), y(i + 4), b));
	}
}

/// coef^n, n a whole number of eights
inline float fallenBy(float coef, int32_t n) {
	const float c2 = coef * coef;
	const float c4 = c2 * c2;
	const float c8 = c4 * c4;
	float all = c8;
	for (n -= 8; n > 0; n -= 8) {
		all *= c8;
	}
	return all;
}

/// Per sample multiplier that falls by 60 dB in t60 seconds
inline float decayFor(float t60, float sampleRate) {
	return (t60 <= 0.f) ? 0.f : expf(-6.907755f / (t60 * sampleRate));
}

/// Per sample multiplier for a time constant (falls to 1/e) in seconds
inline float timeConstant(float tau, float sampleRate) {
	return expf(-1.f / (tau * sampleRate));
}

/// One pole low pass coefficient for a cutoff
inline float onePole(float hz, float sampleRate) {
	return 1.f - expf(-6.2831853f * hz / sampleRate);
}

/// Cubic soft clip: unity slope at zero, flat at +-1 from +-1 on
[[gnu::always_inline]] inline float cubicClip(float x) {
	x = std::clamp(x, -1.f, 1.f);
	return x * (1.5f - 0.5f * x * x);
}

constexpr int32_t kChunk = 64;
using Buffer = std::array<float, kChunk + 8>;
constexpr float kEndLevel = 1e-3f;   ///< -60 dB
constexpr float kHoldDecay = 0.995f; ///< Decay at or above this holds
constexpr float kGone = 1e-5f;       ///< An envelope below this is off: -100 dB
constexpr float kLevel = 0.891f;     ///< -1 dB: the loudest any setting peaks

} // namespace

float ampDecaySeconds(float decay) {
	return (decay >= kHoldDecay) ? 1000.f : 0.04f * powf(200.f, decay);
}

float holdSeconds(float hold) {
	return 0.2f * hold * hold;
}

void Voice::reset() {
	*this = Voice{};
	finished_ = true;
	level_ = 0.f;
}

void Voice::start(const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	if (!prepared_ || !(p_.settings == settings) || p_.sampleRate != sampleRate) {
		prepare(settings, phaseIncrement, sampleRate);
	}
	phase_ = p_.startPhase;
	crushPhase_ = 0;
	if (rng_ == 0) {
		rng_ = 0x2545F491u;
		clickRng_ = 0x9E3779B9u;
	}
	at_ = 0;
	pitchEnv_ = 1.f;
	punchEnv_ = 1.f;
	bendPos_ = 0.f;
	bendMul_ = bendNow_ = 1.f;
	bendStep_ = bendLineStep_ = 0.f;
	bendLineLeft_ = 0;
	amp_ = 1.f;
	holdLeft_ = p_.holdSamples;
	clickEnv_ = 1.f;
	zapEnv_ = 1.f;
	zapPhase_ = 0;
	clickLpState_ = clickHpState_ = gritLp_ = 0;
	dcLow_ = 0.f;
	crushHeld_ = 0.f;
	level_ = 1.f;
	ending_ = false;
	finished_ = false;
	started_ = true;
	kneed_ = false;
}

void Voice::prepare(const Settings& s, uint32_t phaseIncrement, float sr) {
	Prepared& p = p_;
	p.settings = s;
	p.phaseIncrement = phaseIncrement;
	p.sampleRate = sr;
	prepared_ = true;

	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	p.baseInc = static_cast<float>(phaseIncrement);

	// Sweep: up to 5 octaves above the note, falling with a time constant of 2 to 250 ms
	p.depth = exp2f(5.f * s.sweep) - 1.f;
	p.pitchCoef = timeConstant(0.002f * powf(125.f, s.sweepTime), sr);
	// Punch: the first few ms jump far above the sweep, the hit of the beater rather than a sweep you hear
	p.punchDepth = exp2f(4.f * s.punch) - 1.f;
	p.punchCoef = timeConstant(0.0012f + 0.0025f * s.punch, sr);
	const float falls[3] = {p.pitchCoef, p.punchCoef, p.pitchCoef * p.punchCoef};
	for (int32_t k = 0; k < 3; k++) {
		float now = 1.f;
		float sum = 0.f;
		for (float& gone : p.fallen.sums[k]) {
			sum += now;
			now *= falls[k];
			gone = sum;
		}
		p.fallen.eight[k] = now;
	}
	p.startPhase = static_cast<uint32_t>(s.snap * 1073741824.f);

	// Bend: up to 24 semitones either way, over 40 ms to 4 s
	p.bendSemis = 24.f * s.bend;
	p.bendPerChunk = static_cast<float>(kChunk) / (0.04f * powf(100.f, s.bendTime) * sr);

	p.ampCoef = (s.decay >= kHoldDecay) ? 1.f : decayFor(ampDecaySeconds(s.decay), sr);
	p.holdSamples = static_cast<uint32_t>(holdSeconds(s.hold) * sr);

	// Fold: in from nothing, a quarter cycle of sine (rounding the peaks) up to two cycles (folding over many times)
	p.foldGain = 0.25f + 1.75f * s.fold * std::sqrt(s.fold);
	p.foldMix = std::min(1.f, s.fold * 6.f);

	p.grit = 0.7f * s.grit;

	// Drive: 0 to 36 dB, levelled so a full scale input peaks at full scale. Crossfaded in from clean at the bottom.
	p.driveGain = exp2f(6.f * s.drive);
	p.tubeBias = 0.2f;
	p.tubeOffset = cubicClip(p.tubeBias);
	{
		const float g = p.driveGain;
		float peak;
		switch (s.driveType) {
		case DriveType::TUBE:
			peak = std::max(std::abs(cubicClip(g + p.tubeBias) - p.tubeOffset),
			                std::abs(cubicClip(-g + p.tubeBias) - p.tubeOffset));
			break;
		case DriveType::WARM:
			peak = cubicClip(g);
			break;
		default:
			peak = 1.f;
			break;
		}
		p.driveNorm = 1.f / std::max(peak, 0.05f);
	}

	// Sub: a clean sine of the body under the driven body
	p.sub = s.sub;
	p.bodyMix = 1.f - 0.6f * s.sub;

	// Click
	const float tone = s.clickTone;
	switch (s.clickType) {
	case Click::THUD:
		p.clickLevel = 5.f * s.click;
		p.clickCoef = timeConstant(0.012f - 0.008f * tone, sr);
		p.clickLp = onePole(700.f * powf(8.f, tone), sr);
		break;
	case Click::TICK:
		p.clickLevel = 2.4f * s.click;
		p.clickCoef = timeConstant(0.0015f - 0.00125f * tone, sr);
		break;
	case Click::NOISE:
		p.clickLevel = 1.8f * s.click;
		p.clickCoef = timeConstant(0.02f - 0.015f * tone, sr);
		p.clickHp = onePole(800.f * powf(8.f, tone), sr);
		break;
	default: // ZAP
		p.clickLevel = 1.2f * s.click;
		p.clickCoef = timeConstant(0.004f, sr);
		p.zapDepth = (1500.f * powf(6.f, tone)) * p.incPerHz;
		p.zapCoef = timeConstant(0.0012f, sr);
		break;
	}

	// Crush: sample and hold from 44.1 kHz down to about 700 Hz, and 16 bits down to 3
	p.crushing = s.crush > 0.f;
	p.crushInc = exp2f(-6.f * s.crush) * 4294967295.f;
	p.crushStep = exp2f(-(15.f - 12.f * s.crush));
	p.crushInvStep = 1.f / p.crushStep;

	p.outGain = kLevel / (p.bodyMix + p.sub);
	p.dcCoef = 1.f - 6.2831853f * 6.f / sr;
}

/// The body's wave, and a clean sine of it, at the envelope's level
void Voice::oscillate(Wave wave, const uint32_t* __restrict phases, const uint32_t* __restrict steps,
                      const float* __restrict env, float* __restrict sub, float* __restrict body, int32_t n) {
	const four::Sine sine;
	auto each = [&](auto other) __attribute__((always_inline)) {
		for (int32_t i = 0; i < n; i += 8) {
			const U4 pa = vld1q_u32(phases + i);
			const U4 pb = vld1q_u32(phases + i + 4);
			const F4 ea = vld1q_f32(env + i);
			const F4 eb = vld1q_f32(env + i + 4);
			const F4 ta = sine.triangle(pa);
			const F4 tb = sine.triangle(pb);
			const F4 a = vmulq_f32(sine.round(ta), ea);
			const F4 b = vmulq_f32(sine.round(tb), eb);
			vst1q_f32(sub + i, a);
			vst1q_f32(sub + i + 4, b);
			vst1q_f32(body + i, other(a, ta, ea, pa, i));
			vst1q_f32(body + i + 4, other(b, tb, eb, pb, i + 4));
		}
	};
	if (wave == Wave::SINE) {
		each([](F4 made, F4, F4, U4, int32_t) __attribute__((always_inline)) { return made; });
	}
	else if (wave == Wave::SAW) {
		// Rising through zero at the start of the cycle, the jump half way, smoothed by a polyBLEP
		const U4 top = four::held(vdupq_n_u32(1u << 31));
		each([&](F4, F4, F4 e, U4 phase, int32_t i) __attribute__((always_inline)) {
			const F4 y = vcvtq_n_f32_s32(vreinterpretq_s32_u32(phase), 31);
			// How many steps the jump is away, up to one, and squared from there
			const F4 from = vcvtq_n_f32_s32(vreinterpretq_s32_u32(veorq_u32(phase, top)), 31);
			const F4 step = vcvtq_n_f32_u32(vld1q_u32(steps + i), 31);
			const F4 near = vsubq_f32(sine.one, vminq_f32(vmulq_f32(vabsq_f32(from), four::over(step)), sine.one));
			const F4 smooth = vbslq_f32(top, from, vmulq_f32(near, near));
			return vmulq_f32(vaddq_f32(y, smooth), e);
		});
	}
	else {
		// A triangle, and rounded
		const float32x2_t k = (wave == Wave::ROUND) ? float32x2_t{1.35f, 0.35f} : float32x2_t{1.f, 0.f};
		each([&](F4, F4 t, F4 e, U4, int32_t) __attribute__((always_inline)) {
			const F4 x = vmulq_f32(t, e);
			return vmlsq_f32(vmulq_lane_f32(x, k, 0), x, vmulq_lane_f32(vmulq_f32(t, t), k, 1));
		});
	}
}

/// A sine wavefolder over the body, which is no louder than top
void Voice::fold(const float* in, float* body, int32_t n, float top) const {
	const four::Sine sine;
	const Prepared& p = p_;
	if (top * p.foldGain < 0.2499f) {
		// It never gets past the sine's first quarter: the sine's own curve, worked out on the body, and the two mixed
		const float g = 4.f * p.foldGain;
		const float g2 = g * g;
		const float k = p.foldMix * g;
		const F4 k0 = four::held(vdupq_n_f32(1.f - p.foldMix + k * vgetq_lane_f32(sine.k0, 0)));
		const F4 k2 = four::held(vdupq_n_f32(k * g2 * g2 * vgetq_lane_f32(sine.k2, 0)));
		const float32x2_t k13 =
		    four::held(float32x2_t{k * g2 * vget_lane_f32(sine.k13, 0), k * g2 * g2 * g2 * vget_lane_f32(sine.k13, 1)});
		overEights(in, body, n, [&](F4 x) __attribute__((always_inline)) {
			const F4 x2 = vmulq_f32(x, x);
			const F4 low = vmlaq_lane_f32(k0, x2, k13, 0);
			const F4 high = vmlaq_lane_f32(k2, x2, k13, 1);
			return vmulq_f32(x, vmlaq_f32(low, vmulq_f32(x2, x2), high));
		});
		return;
	}
	const float32x2_t gains{p.foldGain, p.foldMix};
	overEights(in, body, n, [&](F4 x) __attribute__((always_inline)) {
		// Under 8 cycles either way, wrapped into one
		const U4 at = vreinterpretq_u32_s32(vshlq_n_s32(vcvtq_n_s32_f32(vmulq_lane_f32(x, gains, 0), 28), 4));
		return vmlaq_lane_f32(x, vsubq_f32(sine(at), x), gains, 1);
	});
}

void Voice::drive(float* __restrict body, int32_t n) const {
	const Prepared& p = p_;
	const float mix = std::min(1.f, p.settings.drive * 10.f);
	const F4 one = four::held(vdupq_n_f32(1.f));
	const F4 minus = four::held(vdupq_n_f32(-1.f));
	const float32x2_t gains = four::held(float32x2_t{p.driveGain, 1.f - mix});
	const float32x2_t wet = four::held(float32x2_t{mix * p.driveNorm, 0.8f});
	auto clip = [&](F4 x) __attribute__((always_inline)) { return vminq_f32(vmaxq_f32(x, minus), one); };
	const DriveType type = p.settings.driveType;
	if (type == DriveType::HARD) {
		overEights(body, body, n, [&](F4 x) __attribute__((always_inline)) {
			return vmlaq_lane_f32(vmulq_lane_f32(x, gains, 1), clip(vmulq_lane_f32(x, gains, 0)), wet, 0);
		});
	}
	else if (type == DriveType::FUZZ) {
		const F4 down = vdupq_n_f32(-0.4f);
		overEights(body, body, n, [&](F4 x) __attribute__((always_inline)) {
			const F4 u = vmulq_lane_f32(x, gains, 0);
			const F4 fuzzed = clip(vaddq_f32(u, vmlaq_lane_f32(down, vabsq_f32(u), wet, 1)));
			return vmlaq_lane_f32(vmulq_lane_f32(x, gains, 1), fuzzed, wet, 0);
		});
	}
	else {
		// The cubic clip, the tube's pushed off centre
		const bool tube = type == DriveType::TUBE;
		const F4 bias = vdupq_n_f32(tube ? p.tubeBias : 0.f);
		const F4 offset = vdupq_n_f32(tube ? -p.tubeOffset * mix * p.driveNorm : 0.f);
		const float32x2_t cubic = four::held(float32x2_t{1.5f * mix * p.driveNorm, 0.5f * mix * p.driveNorm});
		overEights(body, body, n, [&](F4 x) __attribute__((always_inline)) {
			const F4 c = clip(vmlaq_lane_f32(bias, x, gains, 0));
			const F4 y = vmlaq_lane_f32(vmlaq_lane_f32(offset, x, gains, 1), c, cubic, 0);
			return vmlsq_f32(y, vmulq_lane_f32(c, cubic, 1), vmulq_f32(c, c));
		});
	}
}

/// The output again, eased towards full scale above -1 dB
/// The body less its DC, by its gain, and the sub, into out. Returns the loudest of them.
namespace {
constexpr float kMostInHalves = 20.f; ///< The most gain after a sine in 16 bits
// sin(x pi / 2) = x + x (kThird + kFifth x^2 + kSeventh x^4), q15
constexpr int16_t kThird = 18688, kFifth = -21041, kSeventh = 2355;
} // namespace

bool Voice::foldAndDrive(const float* in, float* body, int32_t n, float top) const {
	const Prepared& p = p_;
	const DriveType type = p.settings.driveType;
	if (p.settings.drive < 0.1f || type == DriveType::FUZZ) {
		return false; // Some of it goes round the drive, or it's bent first
	}
	const bool tube = type == DriveType::TUBE;
	const float turnedUp = p.driveGain;
	const F4 bias = four::held(vdupq_n_f32(tube ? p.tubeBias : 0.f));
	const F4 offset = four::held(vdupq_n_f32(tube ? -p.tubeOffset * p.driveNorm : 0.f));
	const F4 first = four::held(vdupq_n_f32((type == DriveType::HARD) ? p.driveNorm : 1.5f * p.driveNorm));
	const float32x2_t third = four::held(vdup_n_f32(0.5f * p.driveNorm));
	// Two groups of four go through side by side, each step of one while the other's last one is on its way
	struct Two {
		F4 a, b;
	};
	auto squared = [](Two x) __attribute__((always_inline)) { return Two{vmulq_f32(x.a, x.a), vmulq_f32(x.b, x.b)}; };
	auto plus = [](Two c, Two x, Two y)
	                __attribute__((always_inline)) { return Two{vmlaq_f32(c.a, x.a, y.a), vmlaq_f32(c.b, x.b, y.b)}; };
	auto curve = [](F4 k0, F4 k2, float32x2_t k13, Two x2) __attribute__((always_inline)) {
		Two low{vmlaq_lane_f32(k0, x2.a, k13, 0), vmlaq_lane_f32(k0, x2.b, k13, 0)};
		const Two high{vmlaq_lane_f32(k2, x2.a, k13, 1), vmlaq_lane_f32(k2, x2.b, k13, 1)};
		x2 = Two{vmulq_f32(x2.a, x2.a), vmulq_f32(x2.b, x2.b)};
		low = Two{vmlaq_f32(low.a, x2.a, high.a), vmlaq_f32(low.b, x2.b, high.b)};
		return low;
	};
	// What drive() does to one already turned up, and with the tube's bias. (To a whole number and back clips it.)
	auto driven = [&](auto folded) __attribute__((always_inline)) {
		for (int32_t i = 0; i < n; i += 8) {
			Two x = folded(Two{vld1q_f32(in + i), vld1q_f32(in + i + 4)});
			const int32x4_t wholeA = vcvtq_n_s32_f32(x.a, 31);
			const int32x4_t wholeB = vcvtq_n_s32_f32(x.b, 31);
			x = Two{vcvtq_n_f32_s32(wholeA, 31), vcvtq_n_f32_s32(wholeB, 31)};
			if (type == DriveType::HARD) {
				x = Two{vmulq_f32(x.a, first), vmulq_f32(x.b, first)};
			}
			else {
				const Two x2 = squared(x);
				const Two by{vmlsq_lane_f32(first, x2.a, third, 0), vmlsq_lane_f32(first, x2.b, third, 0)};
				x = plus(Two{offset, offset}, x, by);
			}
			vst1q_f32(body + i, x.a);
			vst1q_f32(body + i + 4, x.b);
		}
	};
	if (top * p.foldGain < 0.2499f) {
		// As fold()'s
		const four::Sine sine;
		const float g = 4.f * p.foldGain;
		const float g2 = g * g;
		const float k = p.foldMix * g * turnedUp;
		const F4 k0 = four::held(vdupq_n_f32((1.f - p.foldMix) * turnedUp + k * vgetq_lane_f32(sine.k0, 0)));
		const F4 k2 = four::held(vdupq_n_f32(k * g2 * g2 * vgetq_lane_f32(sine.k2, 0)));
		const float32x2_t k13 =
		    four::held(float32x2_t{k * g2 * vget_lane_f32(sine.k13, 0), k * g2 * g2 * g2 * vget_lane_f32(sine.k13, 1)});
		driven([&](Two x)
		           __attribute__((always_inline)) { return plus(Two{bias, bias}, x, curve(k0, k2, k13, squared(x))); });
		return true;
	}
	if (p.foldMix * turnedUp < kMostInHalves) {
		// The folder's sine in 16 bits, eight at a time: narrowing its phase wraps it
		const float32x2_t gains = four::held(float32x2_t{p.foldGain, (1.f - p.foldMix) * turnedUp});
		const float32x2_t wet = four::held(vdup_n_f32(p.foldMix * turnedUp));
		const int16x8_t quarter = four::held(vdupq_n_s16(0x4000));
		const int16x8_t top = four::held(vdupq_n_s16(32767));
		const int16x8_t fifth = four::held(vdupq_n_s16(kFifth));
		const int16x8_t third = four::held(vdupq_n_s16(kThird));
		const int16x4_t seventh = four::held(vdup_n_s16(kSeventh));
		driven([&](Two x) __attribute__((always_inline)) {
			const F4 a = vmlaq_lane_f32(bias, x.a, gains, 1);
			const F4 b = vmlaq_lane_f32(bias, x.b, gains, 1);
			const int32x4_t atA = vcvtq_n_s32_f32(vmulq_lane_f32(x.a, gains, 0), 28);
			const int32x4_t atB = vcvtq_n_s32_f32(vmulq_lane_f32(x.b, gains, 0), 28);
			int16x8_t t = vsubq_s16(vcombine_s16(vshrn_n_s32(atA, 12), vshrn_n_s32(atB, 12)), quarter);
			t = vsubq_s16(top, vshlq_n_s16(vqabsq_s16(t), 1));
			const int16x8_t t2 = vqrdmulhq_s16(t, t);
			int16x8_t y = vaddq_s16(vqrdmulhq_lane_s16(t2, seventh, 0), fifth);
			y = vaddq_s16(vqrdmulhq_s16(y, t2), third);
			y = vqaddq_s16(t, vqrdmulhq_s16(y, t));
			return Two{vmlaq_lane_f32(a, vcvtq_n_f32_s32(vmovl_s16(vget_low_s16(y)), 15), wet, 0),
			           vmlaq_lane_f32(b, vcvtq_n_f32_s32(vmovl_s16(vget_high_s16(y)), 15), wet, 0)};
		});
		return true;
	}
	const four::Sine wet(p.foldMix * turnedUp);
	const float32x2_t gains = four::held(float32x2_t{p.foldGain, (1.f - p.foldMix) * turnedUp});
	driven([&](Two x) __attribute__((always_inline)) {
		const Two dry{vmlaq_lane_f32(bias, x.a, gains, 1), vmlaq_lane_f32(bias, x.b, gains, 1)};
		x = Two{vmulq_lane_f32(x.a, gains, 0), vmulq_lane_f32(x.b, gains, 0)};
		int32x4_t a = vcvtq_n_s32_f32(x.a, 28);
		int32x4_t b = vcvtq_n_s32_f32(x.b, 28);
		a = vshlq_n_s32(a, 4);
		b = vshlq_n_s32(b, 4);
		const Two t{wet.triangle(vreinterpretq_u32_s32(a)), wet.triangle(vreinterpretq_u32_s32(b))};
		return plus(dry, t, curve(wet.k0, wet.k2, wet.k13, squared(t)));
	});
	return true;
}

void Voice::followBend(int32_t n) {
	const Prepared& p = p_;
	if (p.bendSemis == 0.f || (bendPos_ >= 1.f && bendLineLeft_ == 0)) {
		bendNow_ = (p.bendSemis == 0.f) ? 1.f : bendNow_;
		bendMul_ = bendNow_;
		bendStep_ = 0.f;
		return;
	}
	// The bend goes in straight lines of kChunk samples from the start of the hit. The one line these samples follow
	// ends where that does, and takes the phase just as far.
	float sum = 0.f;
	float now = bendNow_;
	for (int32_t left = n; left > 0;) {
		if (bendLineLeft_ == 0) {
			bendLineLeft_ = kChunk;
			bendLineStep_ = 0.f;
			if (bendPos_ < 1.f) {
				bendPos_ = std::min(1.f, bendPos_ + p.bendPerChunk);
				bendLineStep_ = (exp2f(p.bendSemis * bendPos_ * bendPos_ * (1.f / 12.f)) - now) * (1.f / kChunk);
			}
		}
		const int32_t some = std::min(left, bendLineLeft_);
		const float count = static_cast<float>(some);
		sum += count * (now + bendLineStep_ * 0.5f * (count - 1.f));
		now += bendLineStep_ * count;
		bendLineLeft_ -= some;
		left -= some;
	}
	const float count = static_cast<float>(n);
	bendStep_ = (now - bendNow_) / count;
	bendMul_ = sum / count - bendStep_ * 0.5f * (count - 1.f);
	bendNow_ = now;
}

bool Voice::spin(float* __restrict out, float env, float coef, bool sweeping) {
	const Prepared& p = p_;
	// The middle of the bend's straight line, which bows the phase just as a sweep does
	constexpr float kPerStep = 6.2831853f / 4294967296.f;
	const float note = p.baseInc * (bendMul_ + bendStep_ * (0.5f * (kChunk - 1)));
	if (note > p.maxInc * 0.9f) {
		return false;
	}
	uint32_t w = static_cast<uint32_t>(note);
	float bow = bendStep_ * p.baseInc * (-kChunk * kChunk / 8.f * kPerStep); // How far the phase gets ahead of an even
	                                                                         // pitch, half way through, in radians
	float fall = 1.f;
	if (sweeping) {
		const float e = p.fallen.eight[0];
		const float e2 = e * e;
		const float e4 = e2 * e2;
		// How far the sweep takes the phase in half a chunk, and in all of it
		const float half = note * p.depth * pitchEnv_ * p.fallen.sums[0][7] * (1.f + e) * (1.f + e2);
		const float all = half * (1.f + e4);
		fall = e4 * e4;
		bow += (half - 0.5f * all) * kPerStep;
		if (bow * (1.f - fall) > 0.001f || all > 2147483648.f) {
			return false;
		}
		w += static_cast<uint32_t>(all * (1.f / kChunk));
	}
	if (std::abs(bow) > 0.02f) {
		return false;
	}
	const four::Sine sine;
	static constexpr uint32x4_t kLanes{1, 2, 3, 4};
	const U4 quarter = vdupq_n_u32(0x40000000u);
	const U4 at = vmlaq_n_u32(vdupq_n_u32(phase_), kLanes, w);
	phase_ += w * static_cast<uint32_t>(kChunk);
	pitchEnv_ *= fall;
	const float c2 = coef * coef;
	const float c4 = c2 * c2;
	const F4 falls{coef, c2, c2 * coef, c4};
	const F4 tops = vmulq_n_f32(falls, env);
	// The sine and the cosine under it, four samples of each, and what turns them on by four and by eight
	F4 s1 = vmulq_f32(sine(at), tops);
	F4 c1 = vmulq_f32(sine(vaddq_u32(at, quarter)), tops);
	const U4 turn{w * 4, w * 4 + 0x40000000u, w * 8, w * 8 + 0x40000000u};
	const F4 by = four::held(vmulq_f32(sine(turn), F4{c4, c4, c4 * c4, c4 * c4}));
	const float32x2_t by4 = vget_low_f32(by);
	const float32x2_t by8 = vget_high_f32(by);
	F4 s2 = vmlaq_lane_f32(vmulq_lane_f32(s1, by4, 1), c1, by4, 0);
	F4 c2nd = vmlsq_lane_f32(vmulq_lane_f32(c1, by4, 1), s1, by4, 0);
	auto run = [&](auto ahead) __attribute__((always_inline)) {
		for (int32_t i = 0; i < kChunk; i += 8) {
			ahead(out + i);
			const F4 a = vmlaq_lane_f32(vmulq_lane_f32(s1, by8, 1), c1, by8, 0);
			const F4 b = vmlaq_lane_f32(vmulq_lane_f32(s2, by8, 1), c2nd, by8, 0);
			c1 = vmlsq_lane_f32(vmulq_lane_f32(c1, by8, 1), s1, by8, 0);
			c2nd = vmlsq_lane_f32(vmulq_lane_f32(c2nd, by8, 1), s2, by8, 0);
			s1 = a;
			s2 = b;
		}
	};
	if (bow == 0.f) {
		run([&](float* to) __attribute__((always_inline)) {
			vst1q_f32(to, s1);
			vst1q_f32(to + 4, s2);
		});
	}
	else {
		// Bowed like k i (64 - i): little enough that the sine moves in line with it
		const float k = bow * (4.f / (kChunk * kChunk));
		F4 d1 = vmulq_n_f32(F4{63.f, 124.f, 183.f, 240.f}, k);
		F4 d2 = vmulq_n_f32(F4{295.f, 348.f, 399.f, 448.f}, k);
		F4 on1 = vmulq_n_f32(F4{432.f, 416.f, 400.f, 384.f}, k);
		F4 on2 = vmulq_n_f32(F4{368.f, 352.f, 336.f, 320.f}, k);
		const F4 less = four::held(vdupq_n_f32(-128.f * k));
		run([&](float* to) __attribute__((always_inline)) {
			vst1q_f32(to, vmlaq_f32(s1, c1, d1));
			vst1q_f32(to + 4, vmlaq_f32(s2, c2nd, d2));
			d1 = vaddq_f32(d1, on1);
			d2 = vaddq_f32(d2, on2);
			on1 = vaddq_f32(on1, less);
			on2 = vaddq_f32(on2, less);
		});
	}
	return true;
}

float Voice::finish(const float* __restrict body, const float* __restrict sub, int32_t* __restrict out, int32_t n,
                    float gain) {
	// The DC blocker's low pass moves so slowly that over eight samples it goes in a straight line, to where the eight
	// of them take it: on = 1 - r^8, less of it and more of their average
	const float r2 = p_.dcCoef * p_.dcCoef;
	const float r4 = r2 * r2;
	const float on = 1.f - r4 * r4;
	const float32x2_t gains{gain, p_.sub * p_.outGain};
	const float32x2_t moves{on * (1.f / 8.f), on};
	const F4 firsts = four::held(F4{-0.125f, -0.25f, -0.375f, -0.5f});
	const F4 lasts = four::held(F4{-0.625f, -0.75f, -0.875f, -1.f});
	float32x2_t low = vdup_n_f32(dcLow_ * gain);
	F4 peak = vdupq_n_f32(0.f);
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = vmulq_lane_f32(vld1q_f32(body + i), gains, 0);
		F4 b = vmulq_lane_f32(vld1q_f32(body + i + 4), gains, 0);
		const F4 pairs = vaddq_f32(a, b);
		float32x2_t sum = vpadd_f32(vget_low_f32(pairs), vget_high_f32(pairs));
		sum = vpadd_f32(sum, sum);
		const float32x2_t move = vmls_lane_f32(vmul_lane_f32(sum, moves, 0), low, moves, 1);
		const F4 was = vdupq_lane_f32(low, 0);
		a = vsubq_f32(vmlaq_lane_f32(a, vld1q_f32(sub + i), gains, 1), was);
		b = vsubq_f32(vmlaq_lane_f32(b, vld1q_f32(sub + i + 4), gains, 1), was);
		a = vmlaq_lane_f32(a, firsts, move, 0);
		b = vmlaq_lane_f32(b, lasts, move, 0);
		low = vadd_f32(low, move);
		peak = vmaxq_f32(peak, vabsq_f32(a));
		peak = vmaxq_f32(peak, vabsq_f32(b));
		vst1q_s32(out + i, vcvtq_n_s32_f32(a, 31));
		vst1q_s32(out + i + 4, vcvtq_n_s32_f32(b, 31));
	}
	dcLow_ = vget_lane_f32(low, 0) / gain;
	const float32x2_t two = vpmax_f32(vget_low_f32(peak), vget_high_f32(peak));
	return vget_lane_f32(vpmax_f32(two, two), 0);
}

float Voice::knee(const float* __restrict body, const float* __restrict sub, float32x2_t gains, int32_t* __restrict out,
                  int32_t n) {
	const F4 top = vdupq_n_f32(kLevel);
	const F4 one = vdupq_n_f32(1.f);
	F4 peak = vdupq_n_f32(0.f);
	for (int32_t i = 0; i < n; i += 4) {
		const F4 y = vmlaq_lane_f32(vmulq_lane_f32(vld1q_f32(body + i), gains, 0), vld1q_f32(sub + i), gains, 1);
		const F4 a = vabsq_f32(y);
		peak = vmaxq_f32(peak, a);
		// k + (1 - k) z / (1 + z) is 1 - (1 - k) / (1 + z)
		const F4 z = vmlaq_n_f32(one, vsubq_f32(a, top), 1.f / (1.f - kLevel));
		const F4 eased = vbslq_f32(vcgtq_f32(a, top), vmlsq_n_f32(one, four::over(z), 1.f - kLevel), a);
		vst1q_s32(out + i, vcvtq_n_s32_f32(vbslq_f32(vdupq_n_u32(1u << 31), y, eased), 31));
	}
	const float32x2_t two = vpmax_f32(vget_low_f32(peak), vget_high_f32(peak));
	return vget_lane_f32(vpmax_f32(two, two), 0);
}

void Voice::render(const Settings& s, uint32_t phaseIncrement, float sr, int32_t* out, int32_t numSamples) {
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		start(s, phaseIncrement, sr);
	}
	if (finished_ || !started_) {
		std::fill(out, out + numSamples, 0);
		return;
	}
	constexpr int32_t kKnobs = offsetof(Settings, wave) / 4;
	if (!four::sameWords(&p_.settings, &s, kKnobs) || p_.settings.wave != s.wave || p_.settings.driveType != s.driveType
	    || p_.settings.clickType != s.clickType || p_.sampleRate != sr) {
		prepare(s, phaseIncrement, sr);
	}
	else if (p_.phaseIncrement != phaseIncrement) {
		// Only the note moved (a glide, a bend, envelope 2 on pitch): nothing else to work out
		p_.phaseIncrement = phaseIncrement;
		p_.baseInc = static_cast<float>(phaseIncrement);
	}
	const Prepared& p = p_;

	// A chunk starts with each call, so a block is one chunk and not the end of one and the start of the next, unless
	// the fade at the end is part way through its own
	if (!ending_) {
		at_ = 0;
	}
	while (numSamples > 0) {
		const int32_t offset = at_;
		const int32_t n = std::min(numSamples, kChunk - offset);
		const bool driven = p.settings.drive > 0.f;
		// What changes as the hit goes on is looked at once a chunk
		if (offset == 0) {
			if (level_ < kEndLevel) {
				ending_ = true;
			}
			sweeping_ = pitchEnv_ * p.depth > 1e-5f || punchEnv_ * p.punchDepth > 1e-5f;
			if (!sweeping_) {
				pitchEnv_ = punchEnv_ = 0.f;
			}
			clicking_ = clickEnv_ > kGone && p.clickLevel > 0.f;
			if (!clicking_) {
				clickEnv_ = 0.f;
			}
			// Grit rides on the body squared: once the driven body is under -26 dB it's under -55 dB, so it stops
			gritty_ = p.grit > 0.f && amp_ * (driven ? p.driveGain * p.driveNorm : 1.f) > 0.05f;
		}
		followBend(n);
		const bool sweeping = sweeping_;
		const bool clicking = clicking_;
		const bool gritty = gritty_;
		const float bendStep = bendStep_;
		const bool folding = p.foldMix > 0.f;
		const float driveMix = std::min(1.f, p.settings.drive * 10.f);
		const Wave wave = p.settings.wave;
		const Click clickType = p.settings.clickType;

		// Each stage runs over the chunk in its own pass, four samples at a time. State the passes carry lives in
		// locals.
		alignas(16) Buffer body;
		alignas(16) Buffer sub;
		alignas(16) Buffer env;
		alignas(16) Buffer some;
		alignas(16) std::array<int32_t, kChunk + 8> noise;
		auto noiseAt = [&](int32_t i)
		                   __attribute__((always_inline)) { return vcvtq_n_f32_s32(vld1q_s32(&noise[i]), kNoiseBits); };
		alignas(16) std::array<uint32_t, kChunk + 8> phases;
		alignas(16) std::array<uint32_t, kChunk + 8> steps; // The saw's edge wants them

		const float punchTop = p.punchDepth * punchEnv_;
		const float top = (holdLeft_ > 0) ? amp_ : amp_ * p.ampCoef;
		const bool spun = wave == Wave::SINE && n == kChunk && offset == 0 && punchTop <= 1e-5f
		                  && (holdLeft_ == 0 || holdLeft_ >= static_cast<uint32_t>(n))
		                  && spin(sub.data(), amp_, (holdLeft_ > 0) ? 1.f : p.ampCoef, sweeping);
		if (spun) {
			if (holdLeft_ > 0) {
				holdLeft_ -= static_cast<uint32_t>(n);
			}
			else {
				amp_ *= fallenBy(p.ampCoef, n);
			}
			if (!folding) {
				body = sub;
			}
		}
		else {
			// The pitch
			const uint32_t restInc = static_cast<uint32_t>(std::min(p.baseInc * bendMul_, p.maxInc));
			const float note = p.baseInc * bendMul_;
			const float sweepTop = 1.f + p.depth * pitchEnv_;
			if (sweeping && bendStep == 0.f && note * sweepTop * (1.f + punchTop) < p.maxInc) {
				// Swept down onto a note that's still: how far each envelope takes the phase over eight samples is the
				// same curve every time, lower each time. In eighths of a cycle, as eight samples go through up to
				// four.
				static constexpr uint32x4_t kLanes{1, 2, 3, 4};
				const U4 restA = vmulq_n_u32(kLanes, restInc);
				const U4 restB = vaddq_u32(restA, vdupq_n_u32(4 * restInc));
				const Prepared::Fallen& f = p.fallen;
				const F4 a0 = vld1q_f32(&f.sums[0][0]);
				const F4 b0 = vld1q_f32(&f.sums[0][4]);
				const F4 a1 = vld1q_f32(&f.sums[1][0]);
				const F4 b1 = vld1q_f32(&f.sums[1][4]);
				const F4 a2 = vld1q_f32(&f.sums[2][0]);
				const F4 b2 = vld1q_f32(&f.sums[2][4]);
				const F4 eight = vld1q_f32(f.eight);
				const float per = note * (1.f / 8.f);
				const float swept = p.depth * pitchEnv_;
				F4 top{per * swept, per * punchTop, per * swept * punchTop, 0.f};
				U4 at = vdupq_n_u32(phase_);
				for (int32_t i = 0; i < n; i += 8) {
					F4 a = vmulq_lane_f32(a0, vget_low_f32(top), 0);
					F4 b = vmulq_lane_f32(b0, vget_low_f32(top), 0);
					a = vmlaq_lane_f32(a, a1, vget_low_f32(top), 1);
					b = vmlaq_lane_f32(b, b1, vget_low_f32(top), 1);
					a = vmlaq_lane_f32(a, a2, vget_high_f32(top), 0);
					b = vmlaq_lane_f32(b, b2, vget_high_f32(top), 0);
					top = vmulq_f32(top, eight);
					vst1q_u32(&phases[i], vaddq_u32(vaddq_u32(at, restA), vshlq_n_u32(vcvtq_u32_f32(a), 3)));
					at = vaddq_u32(vaddq_u32(at, restB), vshlq_n_u32(vcvtq_u32_f32(b), 3));
					vst1q_u32(&phases[i + 4], at);
					at = vdupq_lane_u32(vget_high_u32(at), 1);
				}
				if (wave == Wave::SAW) {
					U4 was = vdupq_n_u32(phase_);
					for (int32_t i = 0; i < n; i += 4) {
						const U4 now = vld1q_u32(&phases[i]);
						vst1q_u32(&steps[i], vsubq_u32(now, vextq_u32(was, now, 3)));
						was = now;
					}
				}
				phase_ = phases[n - 1];
				pitchEnv_ *= fallenBy(p.pitchCoef, n);
				punchEnv_ *= fallenBy(p.punchCoef, n);
			}
			else if (sweeping || bendStep != 0.f) {
				// The note, bent, swept down from above
				static constexpr float32x4_t kLanes{0.f, 1.f, 2.f, 3.f};
				F4 noteA = vmulq_n_f32(vmlaq_n_f32(vdupq_n_f32(bendMul_), kLanes, bendStep), p.baseInc);
				F4 noteB = vaddq_f32(noteA, vdupq_n_f32(4.f * bendStep * p.baseInc));
				const F4 noteStep = vdupq_n_f32(8.f * bendStep * p.baseInc);
				const F4 most = vdupq_n_f32(p.maxInc);
				uint32x2_t phase = vdup_n_u32(phase_);
				auto put = [&](int32_t i, F4 incA, F4 incB) __attribute__((always_inline)) {
					U4 a = vcvtq_u32_f32(vminq_f32(incA, most));
					U4 b = vcvtq_u32_f32(vminq_f32(incB, most));
					vst1q_u32(&steps[i], a);
					vst1q_u32(&steps[i + 4], b);
					four::sumPhases(phase, a, b);
					vst1q_u32(&phases[i], a);
					vst1q_u32(&phases[i + 4], b);
					noteA = vaddq_f32(noteA, noteStep);
					noteB = vaddq_f32(noteB, noteStep);
				};
				if (sweeping) {
					pitchEnv_ = four::fillFall(env.data(), n, pitchEnv_, p.pitchCoef);
					punchEnv_ = four::fillFall(some.data(), n, punchEnv_, p.punchCoef);
					const float32x2_t depths{p.depth, p.punchDepth};
					for (int32_t i = 0; i < n; i += 8) {
						const F4 a = vmlaq_f32(noteA, vmulq_lane_f32(vld1q_f32(&env[i]), depths, 0), noteA);
						const F4 b = vmlaq_f32(noteB, vmulq_lane_f32(vld1q_f32(&env[i + 4]), depths, 0), noteB);
						put(i, vmlaq_f32(a, vmulq_lane_f32(vld1q_f32(&some[i]), depths, 1), a),
						    vmlaq_f32(b, vmulq_lane_f32(vld1q_f32(&some[i + 4]), depths, 1), b));
					}
				}
				else {
					for (int32_t i = 0; i < n; i += 8) {
						put(i, noteA, noteB);
					}
				}
				phase_ = vget_lane_u32(phase, 1);
			}
			else {
				static constexpr uint32x4_t kLanes{1, 2, 3, 4};
				U4 at = vmlaq_n_u32(vdupq_n_u32(phase_), kLanes, restInc);
				const U4 on = vdupq_n_u32(4 * restInc);
				for (int32_t i = 0; i < n; i += 4) {
					vst1q_u32(&phases[i], at);
					at = vaddq_u32(at, on);
				}
				phase_ += restInc * static_cast<uint32_t>(n);
				if (wave == Wave::SAW) {
					steps.fill(restInc);
				}
			}

			// Hold, then the decay. It sits before the folder and the drive, as a VCA into a pedal: the more drive, the
			// longer the body stays full
			{
				const int32_t held = static_cast<int32_t>(std::min(holdLeft_, static_cast<uint32_t>(n)));
				std::fill(env.begin(), env.begin() + held, amp_);
				if (held < n) {
					four::fillFall(&env[held], n - held, amp_ * p.ampCoef, p.ampCoef);
					amp_ = env[n - 1];
				}
				holdLeft_ -= static_cast<uint32_t>(held);
			}
			oscillate(wave, phases.data(), steps.data(), env.data(), sub.data(), body.data(), n);
		}

		if (folding) {
			const float* const in = spun ? sub.data() : body.data();
			if (!driven || !foldAndDrive(in, body.data(), n, top)) {
				fold(in, body.data(), n, top);
				if (driven) {
					drive(body.data(), n);
				}
			}
		}
		else if (driven) {
			drive(body.data(), n);
		}

		if (gritty) {
			// Darkened noise riding on the driven body's peaks: the louder the body, the more it rattles, like a
			// speaker pushed past what it can take
			rng_ = fillNoise<false>(noise.data(), n, rng_, noiseCoef(0.6f), gritLp_);
			const float32x2_t grit = vdup_n_f32(p.grit);
			for (int32_t i = 0; i < n; i += 8) {
				const F4 a = vld1q_f32(&body[i]);
				const F4 b = vld1q_f32(&body[i + 4]);
				const F4 ga = vmulq_lane_f32(noiseAt(i), grit, 0);
				const F4 gb = vmulq_lane_f32(noiseAt(i + 4), grit, 0);
				vst1q_f32(&body[i], vmlaq_f32(a, ga, vmulq_f32(a, a)));
				vst1q_f32(&body[i + 4], vmlaq_f32(b, gb, vmulq_f32(b, b)));
			}
		}

		// The click goes in after the drive, so it stays sharp however hard the body is driven
		if (clicking) {
			clickEnv_ = four::fillFall(env.data(), n, clickEnv_, p.clickCoef);
			switch (clickType) {
			case Click::THUD:
				clickRng_ = fillNoise<false>(noise.data(), n, clickRng_, noiseCoef(p.clickLp), clickLpState_);
				addProduct(body.data(), noiseAt, env.data(), p.clickLevel, n);
				break;
			case Click::TICK: {
				const float32x2_t level = vdup_n_f32(p.clickLevel);
				for (int32_t i = 0; i < n; i += 4) {
					vst1q_f32(&body[i], vmlaq_lane_f32(vld1q_f32(&body[i]), vld1q_f32(&env[i]), level, 0));
				}
				break;
			}
			case Click::NOISE:
				clickRng_ = fillNoise<true>(noise.data(), n, clickRng_, noiseCoef(p.clickHp), clickHpState_);
				addProduct(body.data(), noiseAt, env.data(), p.clickLevel, n);
				break;
			default: { // ZAP: a sine of its own, falling from kHz to the body's pitch in a few ms
				zapEnv_ = four::fillFall(some.data(), n, zapEnv_, p.zapCoef);
				const four::Sine sine;
				const U4 rest = vdupq_n_u32(static_cast<uint32_t>(std::min(p.baseInc, p.maxInc)));
				uint32x2_t phase = vdup_n_u32(zapPhase_);
				for (int32_t i = 0; i < n; i += 8) {
					U4 a = vaddq_u32(vcvtq_u32_f32(vmulq_n_f32(vld1q_f32(&some[i]), p.zapDepth)), rest);
					U4 b = vaddq_u32(vcvtq_u32_f32(vmulq_n_f32(vld1q_f32(&some[i + 4]), p.zapDepth)), rest);
					four::sumPhases(phase, a, b);
					vst1q_f32(&some[i], sine(a));
					vst1q_f32(&some[i + 4], sine(b));
				}
				zapPhase_ = vget_lane_u32(phase, 1);
				addProduct(
				    body.data(), [&](int32_t i) __attribute__((always_inline)) { return vld1q_f32(&some[i]); },
				    env.data(), p.clickLevel, n);
				break;
			}
			}
		}

		if (p.crushing) {
			uint32_t step = 0xFFFFFFFFu;
			if (p.crushInc >= 4294967040.f) {
				crushPhase_ = step; // Every sample wraps
			}
			else {
				step = static_cast<uint32_t>(p.crushInc);
			}
			four::crush(body.data(), n, p.crushInvStep, p.crushStep, crushPhase_, step, crushHeld_);
		}

		// DC blocker on the body (the tube, fuzz, saw and click all leave some), the clean sine under it, then a soft
		// knee above -1 dB towards full scale to catch the click and grit on top of a full body
		const float bodyGain = p.bodyMix * p.outGain / p.dcCoef;
		const float dcWas = dcLow_;
		if (kneed_ || finish(body.data(), sub.data(), out, n, bodyGain) > kLevel) {
			// Again from the start, and through the knee. If the last chunk needed it this one likely does, and what's
			// under the knee goes through it as it is
			dcLow_ = four::runPole1<true>(1.f - p.dcCoef, dcWas, body.data(), n);
			kneed_ = knee(body.data(), sub.data(), float32x2_t{bodyGain, p.sub * p.outGain}, out, n) > kLevel;
		}
		const float amp = amp_;

		if (ending_) {
			for (int32_t i = 0; i < n; i++) {
				const float f = static_cast<float>(kChunk - offset - i) * (1.f / kChunk);
				out[i] = static_cast<int32_t>(static_cast<float>(out[i]) * f);
			}
		}
		at_ = (at_ + n) % kChunk;
		out += n;
		numSamples -= n;

		// The level counts the drive's gain, so a driven tail isn't cut while it can still be heard
		const float gain = driven ? std::max(1.f, p.driveGain * p.driveNorm * driveMix) : 1.f;
		const float level = amp * gain;
		if (!ending_) {
			level_ = level;
		}
		else if (at_ == 0) {
			std::fill(out, out + numSamples, 0);
			finished_ = true;
			level_ = 0.f;
			return;
		}
	}
}

} // namespace deluge::dsp::drum_synth::ultrakik
