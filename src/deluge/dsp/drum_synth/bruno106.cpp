/*
 * BRUNO106: the DCO voice of Ultramaster KR-106 as a Deluge synth engine.
 *
 * Portions Copyright (C) 2026 Karl LaRocca (Ultramaster KR-106, kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * From KR106Oscillators.h (Oscillators::Process, PolyBLEP), KR106Voice.h (levels, sliders, DC blocker, variance) and
 * KR106Noise.h (noise band limits). Not affiliated with or endorsed by Roland.
 */

#include "dsp/drum_synth/bruno106.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>

namespace deluge::dsp::drum_synth::bruno106 {

namespace {

// Juno-106 levels at the mix, a saw being 0.6 (KR106Oscillators.h). Everything is scaled so the saw lands at 1.
constexpr float kNorm = 1.f / 0.6f;
constexpr float kSawAmp = 0.6f * kNorm;
constexpr float kPulseAmp = 0.5f * kNorm;
constexpr float kSubAmp = 0.75f * kNorm;
constexpr float kNoiseAmp = 1.2f * kNorm;

// At 44.1 kHz: switch fade 1 - exp(-1 / (1.45 ms fs)), DC blocker tan(pi 1.59 / fs) as a TPT one pole (g / (1 + g)),
// noise low pass 5.3 kHz less KR-106's bilinear correction, noise high pass 34 Hz
constexpr float kSwitchRamp = 0.015518f;
constexpr float kDcG = 1.13265e-4f / (1.f + 1.13265e-4f);
constexpr float kNoiseLpA = 0.48118f;
constexpr float kNoiseHpA = 0.99516f;
constexpr float kGainEps = 1e-4f;

/// KR-106's PolyBLEP: a 4th order correction over two samples each side of a step. t is the phase, dt the step per
/// sample, invDt its inverse (once per buffer, so no divide here).
[[gnu::noinline]] float polyBlep(float t, float dt, float invDt) {
	const float dt2 = dt + dt;
	if (t < dt) {
		const float x = t * invDt;
		const float x2 = x * x;
		return 0.25f * x2 * x2 - 0.66666667f * x2 * x + 1.33333333f * x - 1.f;
	}
	if (t < dt2) {
		const float u = 1.f - (t - dt) * invDt;
		const float u2 = u * u;
		return -0.08333333f * u2 * u2;
	}
	if (t > 1.f - dt) {
		const float x = (t - 1.f) * invDt;
		const float x2 = x * x;
		return -0.25f * x2 * x2 - 0.66666667f * x2 * x + 1.33333333f * x + 1.f;
	}
	if (t > 1.f - dt2) {
		const float u = 1.f + (t - 1.f + dt) * invDt;
		const float u2 = u * u;
		return 0.08333333f * u2 * u2;
	}
	return 0.f;
}

/// -1 to 1 from the seed
inline float uniform(uint32_t& seed) {
	seed = seed * 196314165u + 907633515u;
	return static_cast<float>(static_cast<int32_t>(seed)) * (1.f / 2147483648.f);
}

/// A slider through an 11 point table, as KR-106's
float table11(const float (&t)[11], float x) {
	const float idx = std::clamp(x, 0.f, 1.f) * 10.f;
	const int32_t i = std::min<int32_t>(static_cast<int32_t>(idx), 9);
	return t[i] + (idx - static_cast<float>(i)) * (t[i + 1] - t[i]);
}

} // namespace

float subLevel(float slider) {
	// Juno-106 sub slider, measured (dcoSubLevel_j106); off below the first step, as the slider's bottom is silent
	static constexpr float kTable[11] = {0.f,      0.01251f, 0.10875f, 0.22125f, 0.33576f, 0.45206f,
	                                     0.55750f, 0.67178f, 0.78447f, 0.91132f, 1.f};
	return table11(kTable, slider) * kSubAmp;
}

float noiseLevel(float slider) {
	// Juno-106 noise slider (dcoNoiseLevel_j106): a soft knee turning on just above the bottom
	if (slider <= 0.f) {
		return 0.f;
	}
	constexpr float kA = 1.0632f;
	constexpr float kB = 0.0146f;
	constexpr float kC = 0.0594f;
	const float d = slider - kC;
	return kA * (sqrtf(d * d + kB * kB) + d) * 0.5f * kNoiseAmp;
}

void trigger(Voice& v, float slop, uint32_t seed) {
	auto rnd = [&]() { return uniform(seed); };
	slop = std::clamp(slop, 0.f, 1.f);
	// KR-106's human spread at full slop: tuning sigma 12 cents, the width's ends 2% each way, level 2.4%
	const float cents = (rnd() + rnd() + rnd()) * 12.f * slop;
	v.pitchMul = exp2f(cents * (1.f / 1200.f));
	v.pwLo = 0.5f + rnd() * 0.02f * slop;
	v.pwHi = 0.95f + rnd() * 0.02f * slop;
	v.level = 1.f + rnd() * 0.024f * slop;
	// The DCO free runs on the hardware: start each note somewhere in its cycle
	v.phase = static_cast<uint32_t>((rnd() + 1.f) * 2147483647.f);
	v.subLow = (rnd() < 0.f) ? 1u : 0u;
	v.seed = seed | 1u;
}

namespace {

inline uint32_t bitsOf(float x) {
	return std::bit_cast<uint32_t>(x);
}

/// x > y for y >= +0 (and no NaNs), compared as integers: a float compare waits on the FPU's flags (a vmrs). Past
/// +0, floats order as their bits do, and every negative x (-0 included) has its sign bit set.
inline bool above(float x, float y) {
	return std::bit_cast<int32_t>(x) > std::bit_cast<int32_t>(y);
}

/// std::clamp(x, lo, hi) for 0 < lo < hi, compared as integers
inline float clampPos(float x, float lo, float hi) {
	const int32_t xi = std::bit_cast<int32_t>(x);
	return (xi < std::bit_cast<int32_t>(lo)) ? lo : (xi > std::bit_cast<int32_t>(hi)) ? hi : x;
}

/// One sample of the saw, pulse and sub, as v1.63 worked it out (the noise and DC blocker come after)
struct Dco {
	uint32_t inc, inc2, nearTop;
	float cps, invDt;
	int32_t dPw;
	float sawOn, pulseOn, sawLevel, pulseLevel, dSub;
	bool sawFade, pulseFade, pulse, sub;
	uint32_t phase, subLow, pwPhase;
	float sawGain, pulseGain, sawAmp, pulseAmp, subLvl;

	[[gnu::always_inline]] float step() {
		static constexpr float kSign[2] = {1.f, -1.f};
		phase += inc;
		subLow ^= static_cast<uint32_t>(phase < inc); // wrapped: the sub flips every cycle
		const float pos = static_cast<float>(phase) * (1.f / 4294967296.f);
		if (sawFade) {
			sawGain += (sawOn - sawGain) * kSwitchRamp;
			sawAmp = sawLevel * sawGain;
		}
		float blepReset = 0.f;
		if (phase < inc2 || phase > nearTop) {
			blepReset = polyBlep(pos, cps, invDt);
		}
		float x = (2.f * pos - 1.f - blepReset) * sawAmp;
		if (pulse) {
			if (pulseFade) {
				pulseGain += (pulseOn - pulseGain) * kSwitchRamp;
				pulseAmp = pulseLevel * pulseGain;
			}
			float p = kSign[phase < pwPhase] - blepReset; // low for the first part of the cycle
			const uint32_t pw2 = phase - pwPhase;         // the phase since the rising edge, wrapped
			if (pw2 < inc2 || pw2 > nearTop) {
				p += polyBlep(static_cast<float>(pw2) * (1.f / 4294967296.f), cps, invDt);
			}
			x += p * pulseAmp;
			pwPhase += dPw;
		}
		if (sub) {
			subLvl += dSub;
			x += kSign[subLow] * (1.f - std::fabs(blepReset)) * subLvl;
		}
		return x;
	}
};

constexpr int32_t kNoisePage = 64;

/// (1 - kNoiseLpA) x the white noise for count samples, as v1.63's (uniform(seed) + uniform(seed)) 0.7, four samples
/// at a time in NEON: the lanes' seeds two steps apart, moved on 8 steps a time (a^8 seed + c (a^7 + ... + 1), exact
/// in 32 bits)
void whiteNoise(float* to, int32_t count, uint32_t& seed) {
	constexpr uint32_t kA = 196314165u, kC = 907633515u;
	constexpr uint32_t kA2 = kA * kA, kC2 = kA * kC + kC;      // two steps
	constexpr uint32_t kA4 = kA2 * kA2, kC4 = kA2 * kC2 + kC2; // four
	constexpr uint32_t kA8 = kA4 * kA4, kC8 = kA4 * kC4 + kC4; // eight
	int32_t k = 0;
	if (count >= 4) {
		uint32_t first[4];
		uint32_t at = seed;
		for (uint32_t& f : first) {
			f = at * kA + kC;
			at = f * kA + kC;
		}
		uint32x4_t s1 = vld1q_u32(first);
		const uint32x4_t a8 = vdupq_n_u32(kA8), c8 = vdupq_n_u32(kC8);
		const uint32x4_t a = vdupq_n_u32(kA), c = vdupq_n_u32(kC);
		for (; k + 4 <= count; k += 4) {
			const uint32x4_t s2 = vmlaq_u32(c, s1, a);
			const float32x4_t u1 = vcvtq_n_f32_s32(vreinterpretq_s32_u32(s1), 31);
			const float32x4_t u2 = vcvtq_n_f32_s32(vreinterpretq_s32_u32(s2), 31);
			vst1q_f32(to + k, vmulq_n_f32(vmulq_n_f32(vaddq_f32(u1, u2), 0.7f), 1.f - kNoiseLpA));
			seed = vgetq_lane_u32(s2, 3);
			s1 = vmlaq_u32(c8, s1, a8);
		}
	}
	for (; k < count; k++) {
		const float white = (uniform(seed) + uniform(seed)) * 0.7f;
		to[k] = (1.f - kNoiseLpA) * white;
	}
}

} // namespace

void render(Voice& v, const Settings& s, uint32_t baseIncrement, float* out, int32_t n) {
	if (n <= 0) {
		return;
	}
	// The same sums as v1.63, in two passes: the saw, pulse and sub, four samples at a time in NEON wherever no step
	// (where the PolyBLEP works) falls among the four, then the noise and the DC blocker, whose filters go one sample
	// at a time. Every compare is an integer one, so nothing waits on the FPU's flags.
	Dco d;
	// The phase in 32 bit integers, as the Deluge's own oscillators (the increment is positive: its clamp can compare
	// bits)
	const float incF = clampPos(static_cast<float>(baseIncrement) * v.pitchMul, 4295.f, 0.45f * 4294967296.f);
	d.inc = static_cast<uint32_t>(incF);
	d.inc2 = d.inc + d.inc; ///< PolyBLEP corrects within two samples of a step
	d.nearTop = ~d.inc2;    ///< ...on either side
	d.cps = static_cast<float>(d.inc) * (1.f / 4294967296.f);
	d.invDt = 1.f / d.cps;

	// The width as KR-106's Juno-106 path: the knob across this note's 50% to 95%, then inverted (its pulse is low for
	// the width): low for 1 - pw of the cycle
	const int32_t pwBits = std::bit_cast<int32_t>(s.pw);
	const float pwKnob = (pwBits < 0) ? 0.f : (pwBits > std::bit_cast<int32_t>(1.f)) ? 1.f : s.pw;
	const float pwTarget = clampPos(1.f - (v.pwLo + pwKnob * (v.pwHi - v.pwLo)), 0.01f, 0.99f);
	const uint32_t pwPhaseTarget = static_cast<uint32_t>(pwTarget * 4294967296.f);
	const float subTarget = s.sub * v.level;
	const float noiseTarget = s.noise * v.level;
	if (!v.started) {
		v.pwPhase = pwPhaseTarget;
		v.sub = subTarget;
		v.noise = noiseTarget;
		v.sawGain = s.sawOn ? 1.f : 0.f;
		v.pulseGain = s.pulseOn ? 1.f : 0.f;
		v.started = true;
	}
	// Ramps: worked out only when something moves (a held value ramps by 0 either way)
	d.dPw =
	    (pwPhaseTarget == v.pwPhase) ? 0 : static_cast<int32_t>((static_cast<int64_t>(pwPhaseTarget) - v.pwPhase) / n);
	float dNoise = 0.f;
	d.dSub = 0.f;
	if (bitsOf(subTarget) != bitsOf(v.sub) || bitsOf(noiseTarget) != bitsOf(v.noise)) {
		const float inv = 1.f / static_cast<float>(n);
		d.dSub = (subTarget - v.sub) * inv;
		dNoise = (noiseTarget - v.noise) * inv;
	}
	d.sawOn = s.sawOn ? 1.f : 0.f;
	d.pulseOn = s.pulseOn ? 1.f : 0.f;
	// A switch fades over a few ms; once within kGainEps (-80 dB) of where it's going it lands there, so a settled
	// voice does no fade maths and its levels hold for the buffer
	if (bitsOf(std::fabs(d.sawOn - v.sawGain)) < bitsOf(kGainEps)) {
		v.sawGain = d.sawOn;
	}
	if (bitsOf(std::fabs(d.pulseOn - v.pulseGain)) < bitsOf(kGainEps)) {
		v.pulseGain = d.pulseOn;
	}
	d.sawFade = bitsOf(v.sawGain) != bitsOf(d.sawOn);
	d.pulseFade = bitsOf(v.pulseGain) != bitsOf(d.pulseOn);
	d.pulse = s.pulseOn || above(v.pulseGain, kGainEps);
	d.sub = above(subTarget, 0.f) || above(v.sub, 0.f);
	const bool noise = above(noiseTarget, 0.f) || above(v.noise, 0.f);
	d.sawLevel = kSawAmp * v.level;
	d.pulseLevel = kPulseAmp * v.level;

	d.phase = v.phase;
	d.subLow = v.subLow;
	d.pwPhase = v.pwPhase;
	d.sawGain = v.sawGain;
	d.pulseGain = v.pulseGain;
	d.sawAmp = d.sawLevel * d.sawGain;
	d.pulseAmp = d.pulseLevel * d.pulseGain;
	d.subLvl = v.sub;

	// Pass 1. Four samples go in NEON when nothing fades or ramps but the width (a step of at most 4 increments a
	// block, for the edge test), at under fs / 16 (so the tests' sums can't wrap), and no step falls among them:
	// samples phase + k inc, k = 1 to 4, all clear of the PolyBLEP's 2 samples each side of the wrap, and the pulse's
	// phase since its edge likewise, stepping by inc - dPw.
	const bool fourOk =
	    !d.sawFade && !(d.pulse && d.pulseFade) && bitsOf(d.dSub) == 0u && d.inc < (1u << 28)
	    && (!d.pulse || (d.dPw >= -3 * static_cast<int32_t>(d.inc) && d.dPw <= static_cast<int32_t>(d.inc)));
	int32_t i = 0;
	if (fourOk) {
		const uint32_t inc4 = d.inc2 + d.inc2;
		const uint32_t pwStep = d.inc - static_cast<uint32_t>(d.dPw);
		const uint32_t sawRoom = ~(inc4 + d.inc2 + d.inc); // 2^32 - 1 - 7 inc
		const uint32_t pulseRoom = ~(inc4 + 3u * pwStep);  // 2^32 - 1 - 4 inc - 3 step
		const uint32x4_t incs = {d.inc, d.inc2, d.inc2 + d.inc, inc4};
		const uint32x4_t dPws = {0u, static_cast<uint32_t>(d.dPw), 2u * static_cast<uint32_t>(d.dPw),
		                         3u * static_cast<uint32_t>(d.dPw)};
		const float32x4_t one = vdupq_n_f32(1.f);
		const float32x4_t saw = vdupq_n_f32(d.sawAmp);
		const float32x4_t pulseHi = vdupq_n_f32(d.pulseAmp), pulseLo = vdupq_n_f32(-d.pulseAmp);
		// The sub's +-subLvl, set again only when the flip-flop has flipped (in a step done one sample at a time)
		uint32_t subLowV = d.subLow;
		float32x4_t subV = vdupq_n_f32(d.subLow ? -d.subLvl : d.subLvl);
		while (i < n) {
			const bool clear = i + 4 <= n && (d.phase + d.inc + d.inc2 - inc4) <= sawRoom
			                   && (!d.pulse || (d.phase + d.inc - d.pwPhase + d.inc2 - inc4) <= pulseRoom);
			if (!clear) {
				out[i++] = d.step();
				continue;
			}
			// x = (2 pos - 1) sawAmp (+ +-pulseAmp) (+ +-subLvl): v1.63's sums with the step corrections 0, the
			// switch levels held. vcvt by 31 fraction bits is 2 pos exactly.
			const uint32x4_t ph = vaddq_u32(vdupq_n_u32(d.phase), incs);
			float32x4_t x = vmulq_f32(vsubq_f32(vcvtq_n_f32_u32(ph, 31), one), saw);
			if (d.pulse) {
				const uint32x4_t low = vcltq_u32(ph, vaddq_u32(vdupq_n_u32(d.pwPhase), dPws));
				x = vaddq_f32(x, vbslq_f32(low, pulseLo, pulseHi));
				d.pwPhase += 4u * static_cast<uint32_t>(d.dPw);
			}
			if (d.sub) {
				if (d.subLow != subLowV) [[unlikely]] {
					subLowV = d.subLow;
					subV = vdupq_n_f32(d.subLow ? -d.subLvl : d.subLvl);
				}
				x = vaddq_f32(x, subV);
			}
			vst1q_f32(out + i, x);
			d.phase += inc4;
			i += 4;
		}
	}
	else {
		for (; i < n; i++) {
			out[i] = d.step();
		}
	}

	// Pass 2: the noise. Its white noise four samples at a time in NEON, ahead of its filters, which go one sample at a
	// time; the low pass's next sample worked out a sample ahead, so the loop doesn't wait on it.
	float nLp = v.noiseLp, nHp = v.noiseHp;
	uint32_t seed = v.seed;
	if (noise) {
		float noiseLvl = v.noise;
		float w[kNoisePage];
		for (int32_t base = 0; base < n; base += kNoisePage) {
			const int32_t m = std::min(n - base, kNoisePage);
			whiteNoise(w, m, seed);
			float* o = out + base;
			float lpNext = kNoiseLpA * nLp + w[0];
			for (int32_t k = 0; k < m - 1; k++) {
				nLp = lpNext;
				lpNext = kNoiseLpA * nLp + w[k + 1];
				noiseLvl += dNoise;
				nHp = kNoiseHpA * nHp + (1.f - kNoiseHpA) * nLp;
				o[k] += (nLp - nHp) * noiseLvl;
			}
			nLp = lpNext;
			noiseLvl += dNoise;
			nHp = kNoiseHpA * nHp + (1.f - kNoiseHpA) * nLp;
			o[m - 1] += (nLp - nHp) * noiseLvl;
		}
	}

	// Pass 3: the coupling cap after the DCO, which takes the pulse's DC off. The TPT one pole (lp = dc + g'(x - dc),
	// dc moving on by twice that) folded so only one multiply-add waits on the last sample: out = (x - dc)(1 - g'),
	// dc = dc(1 - 2g') + 2g' x. Its next input's share worked out a sample ahead, so the loop waits only on dc's
	// multiply-add.
	constexpr float kDcKeep = 1.f - 2.f * kDcG, kDcIn = 2.f * kDcG, kDcOut = 1.f - kDcG;
	float dc = v.dc;
	float x = out[0];
	float bx = kDcIn * x;
	if (n >= 2) {
		float xNext = out[1];
		float y = (x - dc) * kDcOut;
		dc = dc * kDcKeep + bx;
		bx = kDcIn * xNext;
		x = xNext;
		for (int32_t k = 1; k < n - 1; k++) {
			// In this order: dc's multiply first, as the loop waits on it, and kept a multiply then an add (a vmla
			// would need its sum moved back to dc's register, on the wait); the last sample's output stored here,
			// where it's long ready. The compiler's scheduler would put dc's update later.
			float dm = dc * kDcKeep;
			asm("" : "+w"(dm));
			const float t = x - dc;
			out[k - 1] = y;
			xNext = out[k + 1];
			const float bxNext = kDcIn * xNext;
			y = t * kDcOut;
			asm volatile("");
			dc = dm + bx;
			bx = bxNext;
			x = xNext;
		}
		out[n - 2] = y;
	}
	out[n - 1] = (x - dc) * kDcOut;
	dc = dc * kDcKeep + bx;

	v.phase = d.phase;
	v.subLow = d.subLow;
	v.sawGain = d.sawGain;
	v.pulseGain = d.pulse ? d.pulseGain : d.pulseOn;
	v.pwPhase = pwPhaseTarget;
	v.sub = subTarget;
	v.noise = noiseTarget;
	v.dc = dc;
	v.noiseLp = nLp;
	v.noiseHp = nHp;
	v.seed = seed;
}

// TEST ONLY: removed at release. The v1.63 render, for the bench's A/B (cpu_meter::kVarOldBruno)
void renderOld(Voice& v, const Settings& s, uint32_t baseIncrement, float* out, int32_t n) {
	if (n <= 0) {
		return;
	}
	// The phase in 32 bit integers, as the Deluge's own oscillators: the wrap, the pulse's level and whether a step is
	// near all come from integer compares, which don't hold up the float maths (a float compare waits for its flags)
	const float incF = std::clamp(static_cast<float>(baseIncrement) * v.pitchMul, 4295.f, 0.45f * 4294967296.f);
	const uint32_t inc = static_cast<uint32_t>(incF);
	const uint32_t inc2 = inc + inc; ///< PolyBLEP corrects within two samples of a step
	const uint32_t nearTop = ~inc2;  ///< ...on either side
	const float cps = static_cast<float>(inc) * (1.f / 4294967296.f);
	const float invDt = 1.f / cps;

	// The width as KR-106's Juno-106 path: the knob across this note's 50% to 95%, then inverted (its pulse is low for
	// the width): low for 1 - pw of the cycle
	const float pwTarget = std::clamp(1.f - (v.pwLo + std::clamp(s.pw, 0.f, 1.f) * (v.pwHi - v.pwLo)), 0.01f, 0.99f);
	const uint32_t pwPhaseTarget = static_cast<uint32_t>(pwTarget * 4294967296.f);
	const float subTarget = s.sub * v.level;
	const float noiseTarget = s.noise * v.level;
	if (!v.started) {
		v.pwPhase = pwPhaseTarget;
		v.sub = subTarget;
		v.noise = noiseTarget;
		v.sawGain = s.sawOn ? 1.f : 0.f;
		v.pulseGain = s.pulseOn ? 1.f : 0.f;
		v.started = true;
	}
	const float inv = 1.f / static_cast<float>(n);
	const int32_t dPw = static_cast<int32_t>((static_cast<int64_t>(pwPhaseTarget) - v.pwPhase) / n);
	const float dSub = (subTarget - v.sub) * inv;
	const float dNoise = (noiseTarget - v.noise) * inv;
	const float sawOn = s.sawOn ? 1.f : 0.f;
	const float pulseOn = s.pulseOn ? 1.f : 0.f;
	// A switch fades over a few ms; once within kGainEps (-80 dB) of where it's going it lands there, so a settled
	// voice does no fade maths and its levels hold for the buffer
	if (std::fabs(sawOn - v.sawGain) < kGainEps) {
		v.sawGain = sawOn;
	}
	if (std::fabs(pulseOn - v.pulseGain) < kGainEps) {
		v.pulseGain = pulseOn;
	}
	// Compared as bits: tested every sample, a float compare would wait on the FPU's flags
	const bool sawFade = std::bit_cast<uint32_t>(v.sawGain) != std::bit_cast<uint32_t>(sawOn);
	const bool pulseFade = std::bit_cast<uint32_t>(v.pulseGain) != std::bit_cast<uint32_t>(pulseOn);
	const bool pulse = s.pulseOn || v.pulseGain > kGainEps;
	const bool sub = subTarget > 0.f || v.sub > 0.f;
	const bool noise = noiseTarget > 0.f || v.noise > 0.f;
	const float sawLevel = kSawAmp * v.level;
	const float pulseLevel = kPulseAmp * v.level;
	static constexpr float kSign[2] = {1.f, -1.f};

	// Locals, so the loop keeps them in registers
	uint32_t phase = v.phase, subLow = v.subLow, pwPhase = v.pwPhase;
	float sawGain = v.sawGain, pulseGain = v.pulseGain;
	float sawAmp = sawLevel * sawGain, pulseAmp = pulseLevel * pulseGain;
	float subLvl = v.sub, noiseLvl = v.noise, dc = v.dc, nLp = v.noiseLp, nHp = v.noiseHp;
	uint32_t seed = v.seed;

	for (int32_t i = 0; i < n; i++) {
		phase += inc;
		subLow ^= static_cast<uint32_t>(phase < inc); // wrapped: the sub flips every cycle
		const float pos = static_cast<float>(phase) * (1.f / 4294967296.f);
		if (sawFade) {
			sawGain += (sawOn - sawGain) * kSwitchRamp;
			sawAmp = sawLevel * sawGain;
		}

		float blepReset = 0.f;
		if (phase < inc2 || phase > nearTop) [[unlikely]] {
			blepReset = polyBlep(pos, cps, invDt);
		}
		float x = (2.f * pos - 1.f - blepReset) * sawAmp;
		if (pulse) {
			if (pulseFade) {
				pulseGain += (pulseOn - pulseGain) * kSwitchRamp;
				pulseAmp = pulseLevel * pulseGain;
			}
			float p = kSign[phase < pwPhase] - blepReset; // low for the first part of the cycle
			const uint32_t pw2 = phase - pwPhase;         // the phase since the rising edge, wrapped
			if (pw2 < inc2 || pw2 > nearTop) [[unlikely]] {
				p += polyBlep(static_cast<float>(pw2) * (1.f / 4294967296.f), cps, invDt);
			}
			x += p * pulseAmp;
			pwPhase += dPw;
		}
		if (sub) {
			subLvl += dSub;
			x += kSign[subLow] * (1.f - std::fabs(blepReset)) * subLvl;
		}
		if (noise) {
			noiseLvl += dNoise;
			const float white = (uniform(seed) + uniform(seed)) * 0.7f;
			nLp = kNoiseLpA * nLp + (1.f - kNoiseLpA) * white;
			nHp = kNoiseHpA * nHp + (1.f - kNoiseHpA) * nLp;
			x += (nLp - nHp) * noiseLvl;
		}
		// The coupling cap after the DCO: takes the pulse's DC off. The TPT one pole (lp = dc + g'(x - dc), dc moving
		// on by twice that) folded so only one multiply-add waits on the last sample: out = (x - dc)(1 - g'),
		// dc = dc(1 - 2g') + 2g' x
		out[i] = (x - dc) * (1.f - kDcG);
		dc = dc * (1.f - 2.f * kDcG) + (2.f * kDcG) * x;
	}

	v.phase = phase;
	v.subLow = subLow;
	v.sawGain = sawGain;
	v.pulseGain = pulse ? pulseGain : pulseOn;
	v.pwPhase = pwPhaseTarget;
	v.sub = subTarget;
	v.noise = noiseTarget;
	v.dc = dc;
	v.noiseLp = nLp;
	v.noiseHp = nHp;
	v.seed = seed;
}

} // namespace deluge::dsp::drum_synth::bruno106
