/*
 * Copyright (c) 2026 thisisbribery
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

#include "dsp/compressor/br_ott.h"
#include <arm_neon.h>

namespace deluge::dsp {

namespace {
// Linkwitz-Riley crossovers (2nd order: two Butterworth halves at Q 0.5, made as one topology-preserving state variable
// filter each, k = 2). Taking each lowpass with the highpass turned over keeps the two sides of a crossover in phase at
// every frequency, so bands given different gains never cancel each other, and with equal gains they add up to an
// allpass: the level is untouched, only the phase turns. At 44.1 kHz: g = tan(pi fc / fs), a1 = 1 / (1 + g (g + k)),
// a2 = g a1, a3 = g a2
constexpr float kK = 2.f;
struct Svf {
	float a1, a2, a3;
};
constexpr Svf kLp1{0.9875788843f, 0.0061911516f, 0.0000388125f}; // 88 Hz
constexpr Svf kLp2{0.7181820629f, 0.1292741678f, 0.0232696016f}; // 2.5 kHz

// The filter written out so every output is (something known from the state) + c * (in - lpB): each sample then waits
// on one multiply-add, not a chain of them. With v3 = in - lpB, v1 = a1 lpA + a2 v3, v2 = lpB + a2 lpA + a3 v3:
//   lpA' = 2 v1 - lpA          = (2 a1 - 1) lpA + 2 a2 v3
//   lpB' = 2 v2 - lpB          = lpB + 2 a2 lpA + 2 a3 v3
//   low  = v2                  = lpB + a2 lpA + a3 v3
//   high = v2 + k v1 - in      = (a2 + k a1) lpA + (a3 + k a2 - 1) v3   (the highpass, turned over)
struct SvfTerms {
	float aA, aV, bA, bV, lA, lV, hA, hV;
};
constexpr SvfTerms terms(Svf f) {
	return {2.f * f.a1 - 1.f, 2.f * f.a2, 2.f * f.a2, 2.f * f.a3, f.a2, f.a3, f.a2 + kK * f.a1, f.a3 + kK * f.a2 - 1.f};
}
constexpr SvfTerms kT1 = terms(kLp1);
constexpr SvfTerms kT2 = terms(kLp2);

[[gnu::always_inline]] inline float32x4_t lanes2(float lo, float hi) {
	return vcombine_f32(vdup_n_f32(lo), vdup_n_f32(hi));
}

constexpr float kDbPerOctave = 6.0205999f;
constexpr float kSamplesPerMs = 44.1f;

/// log2 and 2^x on four lanes, the same fits as BrOtt::fastLog2 / fastPow2, never leaving NEON
[[gnu::always_inline]] inline float32x4_t log2q(float32x4_t x) {
	const uint32x4_t bits = vreinterpretq_u32_f32(x);
	const float32x4_t exponent =
	    vcvtq_f32_s32(vsubq_s32(vreinterpretq_s32_u32(vshrq_n_u32(bits, 23)), vdupq_n_s32(127)));
	const float32x4_t m =
	    vreinterpretq_f32_u32(vorrq_u32(vandq_u32(bits, vdupq_n_u32(0x007FFFFFu)), vdupq_n_u32(0x3F800000u)));
	float32x4_t poly = vmlaq_f32(vdupq_n_f32(-1.029558393f), m, vdupq_n_f32(0.153924649f));
	poly = vmlaq_f32(vdupq_n_f32(3.010850996f), poly, m);
	poly = vmlaq_f32(vdupq_n_f32(-2.133886631f), poly, m);
	return vaddq_f32(exponent, poly);
}
[[gnu::always_inline]] inline float32x4_t pow2q(float32x4_t p) {
	p = vmaxq_f32(p, vdupq_n_f32(-126.f));
	int32x4_t whole = vcvtq_s32_f32(p); // towards zero
	// floor: one less where that went up (negative fractions); the compare's true is -1
	whole = vaddq_s32(whole, vreinterpretq_s32_u32(vcltq_f32(p, vcvtq_f32_s32(whole))));
	const float32x4_t f = vsubq_f32(p, vcvtq_f32_s32(whole)); // 0 to 1
	const float32x4_t scale = vreinterpretq_f32_s32(vshlq_n_s32(vaddq_s32(whole, vdupq_n_s32(127)), 23));
	float32x4_t poly = vmlaq_f32(vdupq_n_f32(0.2241283727f), f, vdupq_n_f32(0.0790204128f));
	poly = vmlaq_f32(vdupq_n_f32(0.6968362422f), poly, f);
	poly = vmlaq_f32(vdupq_n_f32(0.9998124567f), poly, f);
	return vmulq_f32(scale, poly);
}

/// Soft clip into full scale, in the buffer's units: straight to 0.7, then a cubic knee (t - 4/27 t^3, flat at t =
/// 1.5) that lands on full scale and stays there. No divide, no branch
[[gnu::always_inline]] inline float32x4_t softClipQ(float32x4_t u) {
	constexpr float kKnee = 0.7f * BrOtt::kUnit;
	constexpr float kRoom = 0.3f * BrOtt::kUnit;
	const float32x4_t a = vabsq_f32(u);
	float32x4_t t = vmlaq_f32(vdupq_n_f32(-kKnee / kRoom), a, vdupq_n_f32(1.f / kRoom)); // (a - knee) / room
	t = vminq_f32(vmaxq_f32(t, vdupq_n_f32(0.f)), vdupq_n_f32(1.5f));
	const float32x4_t w = vmlsq_f32(vdupq_n_f32(kRoom), vmulq_f32(t, t), vdupq_n_f32(kRoom * 4.f / 27.f));
	const float32x4_t shaped = vmlaq_f32(vminq_f32(a, vdupq_n_f32(kKnee)), t, w); // room (t - 4/27 t^3)
	return vbslq_f32(vdupq_n_u32(0x80000000u), u, shaped);                        // the sign back
}

/// A value sliding sample by sample, two stereo samples at a time: v holds {s, s, s + 1, s + 1} for the next pair
struct Ramp {
	float32x4_t v;
	float32x4_t step2;
	/// For a pair of samples (left and right) starting from start and moving by step per sample
	static Ramp make(float32x2_t start, float32x2_t step) {
		const float32x2_t first = vadd_f32(start, step);
		return {vcombine_f32(first, vadd_f32(first, step)), vcombine_f32(vadd_f32(step, step), vadd_f32(step, step))};
	}
	[[gnu::always_inline]] float32x4_t next() {
		const float32x4_t now = v;
		v = vaddq_f32(v, step2);
		return now;
	}
};

using Bands = float[4][BrOtt::kSubSamples * 2]; // low, mid, high, input; each a run of left, right

/// One pair of samples out: each band at its gain, the fade in, the volume, the soft clip
template <bool kFade>
[[gnu::always_inline]] inline int32x4_t pairOut(const Bands& bands, int32_t i, Ramp& g0, Ramp& g1, Ramp& g2,
                                                Ramp& volume, Ramp& fade) {
	float32x4_t y = vmulq_f32(vld1q_f32(&bands[0][2 * i]), g0.next());
	y = vmlaq_f32(y, vld1q_f32(&bands[1][2 * i]), g1.next());
	y = vmlaq_f32(y, vld1q_f32(&bands[2][2 * i]), g2.next());
	if constexpr (kFade) {
		const float32x4_t dry = vld1q_f32(&bands[3][2 * i]);
		y = vmlaq_f32(dry, fade.next(), vsubq_f32(y, dry));
	}
	return vcvtq_s32_f32(softClipQ(vmulq_f32(y, volume.next())));
}

/// A step of count samples out. Pairs of pairs, so two independent chains share the waiting
template <bool kFade>
[[gnu::always_inline]] inline void stepOut(StereoSample* samples, int32_t count, const Bands& bands, Ramp g0, Ramp g1,
                                           Ramp g2, Ramp& volume, Ramp& fade) {
	int32_t i = 0;
	for (; i + 4 <= count; i += 4) {
		const int32x4_t a = pairOut<kFade>(bands, i, g0, g1, g2, volume, fade);
		const int32x4_t b = pairOut<kFade>(bands, i + 2, g0, g1, g2, volume, fade);
		vst1q_s32(&samples[i].l, a);
		vst1q_s32(&samples[i + 2].l, b);
	}
	if (i + 2 <= count) {
		vst1q_s32(&samples[i].l, pairOut<kFade>(bands, i, g0, g1, g2, volume, fade));
		i += 2;
	}
	if (i < count) {
		// the last odd sample: its pair partner is the zeros written after the step's bands
		vst1_s32(&samples[i].l, vget_low_s32(pairOut<kFade>(bands, i, g0, g1, g2, volume, fade)));
	}
}
} // namespace

float BrOtt::process(std::span<StereoSample> buffer, const Settings& settings) {
	// The followers' coefficients for one step of kSub samples
	const Tuning& tune = tuning;
	if (settings.attackMs != coefAttackMs_ || settings.releaseMs != coefReleaseMs_) {
		coefAttackMs_ = settings.attackMs;
		coefReleaseMs_ = settings.releaseMs;
		// the knobs scale the tuning's times, which are as written at their defaults
		const float attackScale = settings.attackMs / kDefaultAttackMs;
		const float releaseScale = settings.releaseMs / kDefaultReleaseMs;
		for (int32_t b = 0; b < 4; b++) {
			attack_[b] = 1.f - std::exp(-kSub / (std::max(tune.attackMs[b] * attackScale, 0.05f) * kSamplesPerMs));
			release_[b] = 1.f - std::exp(-kSub / (std::max(tune.releaseMs[b] * releaseScale, 0.05f) * kSamplesPerMs));
		}
	}
	const float32x4_t wet = vdupq_n_f32(std::clamp(settings.blend, 0.f, 1.f));
	const float32x4_t amount = vdupq_n_f32(settings.amount);
	const float32x4_t upward = vdupq_n_f32(settings.upward);
	const float32x4_t attack = vld1q_f32(attack_);
	const float32x4_t release = vld1q_f32(release_);

	// The output volume slides across the whole buffer
	const float perSample = 1.f / static_cast<float>(std::max<size_t>(buffer.size(), 1));
	const float drive = fastPow2(tune.drive * settings.amount * (1.f / kDbPerOctave)); // dB into the soft clip
	const float32x2_t volumeStart = {settings.volumeStartL * drive, settings.volumeStartR * drive};
	const float32x2_t volumeEnd = {settings.volumeEndL * drive, settings.volumeEndR * drive};
	Ramp volume = Ramp::make(volumeStart, vmul_n_f32(vsub_f32(volumeEnd, volumeStart), perSample));

	// Coming on (amount up from 0, or the mode picked): fade in from the untouched input over this block, so the
	// crossovers' phase turn doesn't click
	const bool fadeIn = !running_;
	running_ = true;
	Ramp fade = Ramp::make(vdup_n_f32(0.f), vdup_n_f32(perSample));

	// Lanes 0 and 1 the 88 Hz filter, 2 and 3 the 2.5 kHz one
	const float32x4_t aA = lanes2(kT1.aA, kT2.aA);
	const float32x4_t aV = lanes2(kT1.aV, kT2.aV);
	const float32x4_t bA = lanes2(kT1.bA, kT2.bA);
	const float32x4_t bV = lanes2(kT1.bV, kT2.bV);
	const float32x4_t lA = lanes2(kT1.lA, kT2.lA);
	const float32x4_t lV = lanes2(kT1.lV, kT2.lV);
	const float32x4_t hA = lanes2(kT1.hA, kT2.hA);
	const float32x4_t hV = lanes2(kT1.hV, kT2.hV);
	float32x4_t lpA = vld1q_f32(lpA_);
	float32x4_t lpB = vld1q_f32(lpB_);
	float32x2_t upperLast = vld1_f32(upperLast_);
	float32x2_t lowLast = vld1_f32(lowLast_);
	float32x2_t inLast = vld1_f32(inLast_);

	float32x4_t envelope = vld1q_f32(envelope_);
	float32x4_t gain = vld1q_f32(gain_);
	float32x4_t deepestDown = vdupq_n_f32(0.f);
	alignas(16) Bands bands;

	size_t done = 0;
	while (done < buffer.size()) {
		const int32_t count = static_cast<int32_t>(std::min<size_t>(kSub, buffer.size() - done));
		StereoSample* samples = &buffer[done];

		// Split, and find each band's peak over the step
		float32x2_t peakLow = vdup_n_f32(0.f);
		float32x2_t peakMid = vdup_n_f32(0.f);
		float32x2_t peakHigh = vdup_n_f32(0.f);
		for (int32_t i = 0; i < count; i++) {
			const float32x2_t x = vcvt_f32_s32(vld1_s32(&samples[i].l));
			const float32x4_t in = vcombine_f32(x, upperLast);
			const float32x4_t v3 = vsubq_f32(in, lpB);
			const float32x4_t low = vmlaq_f32(vmlaq_f32(lpB, lA, lpA), lV, v3);
			const float32x4_t high = vmlaq_f32(vmulq_f32(hA, lpA), hV, v3);
			lpB = vmlaq_f32(vmlaq_f32(lpB, bA, lpA), bV, v3);
			lpA = vmlaq_f32(vmulq_f32(aA, lpA), aV, v3);

			// This sample's low and upper bands; the last sample's mid and high
			const float32x2_t mid = vget_high_f32(low);
			const float32x2_t top = vget_high_f32(high);
			upperLast = vget_low_f32(high);
			vst1_f32(&bands[0][2 * i], lowLast);
			vst1_f32(&bands[1][2 * i], mid);
			vst1_f32(&bands[2][2 * i], top);
			vst1_f32(&bands[3][2 * i], inLast);
			peakLow = vmax_f32(peakLow, vabs_f32(lowLast));
			peakMid = vmax_f32(peakMid, vabs_f32(mid));
			peakHigh = vmax_f32(peakHigh, vabs_f32(top));
			lowLast = vget_low_f32(low);
			inLast = x;
		}
		if (count & 1) {
			// the odd last sample goes out in a pair: give its partner zeros
			for (auto& band : bands) {
				vst1_f32(&band[2 * count], vdup_n_f32(0.f));
			}
		}

		// Follow (lanes: low, mid, high, high), in units of full scale
		const float32x4_t peak =
		    vmulq_n_f32(vcombine_f32(vpmax_f32(peakLow, peakMid), vpmax_f32(peakHigh, peakHigh)), 1.f / kUnit);
		const float32x4_t rate = vbslq_f32(vcgtq_f32(peak, envelope), attack, release);
		envelope = vmlaq_f32(envelope, rate, vsubq_f32(peak, envelope));
		// keeps the follower out of denormals in silence
		envelope =
		    vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(envelope), vcgeq_f32(envelope, vdupq_n_f32(1e-9f))));
		const float32x4_t levelDb = vmulq_n_f32(log2q(vmaxq_f32(envelope, vdupq_n_f32(1e-9f))), kDbPerOctave);

		// Each band's gain, as BrOtt::bandGainDb works it out
		const float32x4_t down = vmulq_f32(
		    vminq_f32(vmulq_n_f32(vsubq_f32(vld1q_f32(tune.downThreshold), levelDb), tune.downSlope), vdupq_n_f32(0.f)),
		    amount);
		float32x4_t up = vmulq_n_f32(vsubq_f32(vld1q_f32(tune.upThreshold), levelDb), tune.upSlope);
		up = vminq_f32(vmaxq_f32(up, vdupq_n_f32(0.f)), vdupq_n_f32(tune.maxLift));
		// the gate: the lift fades out over the 10 dB under it
		float32x4_t gate = vmlaq_n_f32(vdupq_n_f32(1.f - tune.gate * 0.1f), levelDb, 0.1f);
		gate = vminq_f32(vmaxq_f32(gate, vdupq_n_f32(0.f)), vdupq_n_f32(1.f));
		up = vmulq_f32(up, gate);
		const float32x4_t gainDb = vmlaq_f32(down, amount, vmlaq_f32(vld1q_f32(tune.makeup), upward, up));
		deepestDown = vminq_f32(deepestDown, vmulq_f32(down, wet));

		// BLEND mixed into the gain (which stays in phase), slid to across the step
		const float32x4_t target = vmlaq_f32(
		    vdupq_n_f32(1.f), wet, vsubq_f32(pow2q(vmulq_n_f32(gainDb, 1.f / kDbPerOctave)), vdupq_n_f32(1.f)));
		const float perStep = (count == kSub) ? (1.f / kSub) : 1.f / static_cast<float>(count);
		const float32x4_t step = vmulq_n_f32(vsubq_f32(target, gain), perStep);
		const float32x2_t gainLo = vget_low_f32(gain);
		const float32x2_t gainHi = vget_high_f32(gain);
		const float32x2_t stepLo = vget_low_f32(step);
		const float32x2_t stepHi = vget_high_f32(step);
		const Ramp g0 = Ramp::make(vdup_lane_f32(gainLo, 0), vdup_lane_f32(stepLo, 0));
		const Ramp g1 = Ramp::make(vdup_lane_f32(gainLo, 1), vdup_lane_f32(stepLo, 1));
		const Ramp g2 = Ramp::make(vdup_lane_f32(gainHi, 0), vdup_lane_f32(stepHi, 0));

		if (fadeIn) {
			stepOut<true>(samples, count, bands, g0, g1, g2, volume, fade);
		}
		else {
			stepOut<false>(samples, count, bands, g0, g1, g2, volume, fade);
		}
		if (count & 1) {
			// the pair took the volume one sample too far
			volume.v = vsubq_f32(volume.v, vmulq_n_f32(volume.step2, 0.5f));
			fade.v = vsubq_f32(fade.v, vmulq_n_f32(fade.step2, 0.5f));
		}
		// land exactly on the targets, so rounding doesn't build up
		gain = target;
		done += count;
	}

	vst1q_f32(lpA_, lpA);
	vst1q_f32(lpB_, lpB);
	vst1_f32(upperLast_, upperLast);
	vst1_f32(lowLast_, lowLast);
	vst1_f32(inLast_, inLast);
	vst1q_f32(envelope_, envelope);
	vst1q_f32(gain_, gain);
	const float32x2_t deepest = vpmin_f32(vget_low_f32(deepestDown), vget_high_f32(deepestDown));
	return -std::min(vget_lane_f32(deepest, 0), vget_lane_f32(deepest, 1));
}

} // namespace deluge::dsp
