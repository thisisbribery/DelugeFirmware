/*
 * BRASH101's oscillator, built to cost what the Deluge's own oscillators do.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/brash101_vco.h"
#include "dsp/drum_synth/dco_parts.h"
#include "dsp/drum_synth/dco_plain.h"
#include "dsp/drum_synth/per_sample.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>

namespace deluge::dsp::drum_synth::brash101 {

namespace {

using namespace dco;

// As brash101.cpp's mixer: levels at the top of each slider, a full saw being 1
constexpr float kSubAmp = 0.85f;
constexpr float kNoiseAmp = 0.7f;
constexpr float kLevelOne = 536870912.f; // 2^29
constexpr float kKnobTop = 0x7F00;
// The pulse's width: 50% at the knob's bottom, down to 4% high at its top
constexpr uint32_t kPwPerKnob = static_cast<uint32_t>(0.46 * 4294967296.0 / 0x7F00);

/// A sub mode as a square: low or high while its phase is under a threshold, without the DC
struct SubShape {
	uint32_t shift;  ///< Its phase is phase4 shifted up by this
	uint32_t under;  ///< The threshold
	int32_t base;    ///< Its value from there on, in halves...
	int32_t change;  ///< ...and what being under it adds
	int8_t steps[4]; ///< Half the step it takes as each count begins
};
constexpr SubShape kSubShapes[3] = {
    {1, 0x80000000u, -2, 4, {1, -1, 1, -1}}, // OCT1: high for a cycle, low for one
    {0, 0x80000000u, -2, 4, {1, 0, -1, 0}},  // OCT2: two and two
    {0, 0x40000000u, 1, -4, {-1, 1, 0, 0}},  // THIN: low for one in four
};

struct Gains {
	int32_t ramp, pulse, sub;
};

/// The plain waves. A pulse that's high until pwPhase is a saw a pulse width on, less the saw itself: its DC is already
/// gone. The gains hold, or ramp by d a sample.
template <bool kPulse, bool kSub, bool kRamp>
void fill(int32_t* out, int32_t n, uint32_t ramp, uint32_t inc, uint32_t pulseRamp, uint32_t pulseInc, uint32_t sub,
          uint32_t subInc, const SubShape& shape, Gains g, Gains d) {
	const uint32x4_t lanes = {1, 2, 3, 4};
	// A phase with its top bit flipped is 2 x phase - 1 as a signed number
	uint32x4_t a = vmlaq_n_u32(vdupq_n_u32(ramp ^ 0x80000000u), lanes, inc);
	uint32x4_t b = vmlaq_n_u32(vdupq_n_u32(pulseRamp ^ 0x80000000u), lanes, pulseInc);
	uint32x4_t c = vmlaq_n_u32(vdupq_n_u32(sub), lanes, subInc);
	const uint32x4_t a4 = vdupq_n_u32(inc * 4), b4 = vdupq_n_u32(pulseInc * 4), c4 = vdupq_n_u32(subInc * 4);
	const uint32x4_t under = vdupq_n_u32(shape.under);
	int32x4_t ga = vdupq_n_s32(g.ramp), gb = vdupq_n_s32(g.pulse);
	int32x4_t base = vdupq_n_s32((g.sub >> 1) * shape.base), change = vdupq_n_s32((g.sub >> 1) * shape.change);
	int32x4_t da, db, dBase, dChange;
	if constexpr (kRamp) {
		const int32x4_t sLanes = vreinterpretq_s32_u32(lanes);
		const int32_t dHalf = d.sub >> 1;
		ga = vmlaq_n_s32(ga, sLanes, d.ramp);
		gb = vmlaq_n_s32(gb, sLanes, d.pulse);
		base = vmlaq_n_s32(base, sLanes, dHalf * shape.base);
		change = vmlaq_n_s32(change, sLanes, dHalf * shape.change);
		da = vdupq_n_s32(d.ramp * 4);
		db = vdupq_n_s32(d.pulse * 4);
		dBase = vdupq_n_s32(dHalf * shape.base * 4);
		dChange = vdupq_n_s32(dHalf * shape.change * 4);
	}
	auto four = [&]() __attribute__((always_inline)) {
		int32x4_t x = vqrdmulhq_s32(vreinterpretq_s32_u32(a), ga);
		a = vaddq_u32(a, a4);
		if constexpr (kPulse) {
			x = vaddq_s32(x, vqrdmulhq_s32(vreinterpretq_s32_u32(b), gb));
			b = vaddq_u32(b, b4);
		}
		if constexpr (kSub) {
			x = vaddq_s32(x, vaddq_s32(base, vandq_s32(change, vreinterpretq_s32_u32(vcltq_u32(c, under)))));
			c = vaddq_u32(c, c4);
		}
		if constexpr (kRamp) {
			ga = vaddq_s32(ga, da);
			gb = vaddq_s32(gb, db);
			base = vaddq_s32(base, dBase);
			change = vaddq_s32(change, dChange);
		}
		return x;
	};
	int32_t i = 0;
	for (; i + 8 <= n; i += 8) {
		const int32x4_t x = four();
		const int32x4_t y = four();
		const int32x4_t outX = vld1q_s32(out + i);
		const int32x4_t outY = vld1q_s32(out + i + 4);
		vst1q_s32(out + i, vqaddq_s32(outX, x));
		vst1q_s32(out + i + 4, vqaddq_s32(outY, y));
	}
	if (i + 4 <= n) {
		vst1q_s32(out + i, vqaddq_s32(vld1q_s32(out + i), four()));
		i += 4;
	}
	if (i < n) {
		int32x4_t x = four();
		for (; i < n; i++) {
			vst1q_lane_s32(out + i, vqaddq_s32(vld1q_dup_s32(out + i), x), 0);
			x = vextq_s32(x, x, 1);
		}
	}
}

/// White noise (the SH-101's selected transistor), four samples at a time
void addNoise(VcoVoice& v, int32_t* out, int32_t n, int32_t gain, int32_t dGain) {
	constexpr uint32_t kA = 196314165u, kC = 907633515u;
	constexpr uint32_t kA2 = kA * kA, kC2 = kA * kC + kC;
	constexpr uint32_t kA4 = kA2 * kA2, kC4 = kA2 * kC2 + kC2; // four steps of the generator at once
	const uint32x4_t mul = vdupq_n_u32(kA4), add = vdupq_n_u32(kC4);
	uint32x4_t seeds = vld1q_u32(v.seeds);
	int32x4_t g = vmlaq_n_s32(vdupq_n_s32(gain), int32x4_t{1, 2, 3, 4}, dGain);
	const int32x4_t dg = vdupq_n_s32(dGain * 4);
	for (int32_t i = 0; i < n; i += 4) {
		int32x4_t x = vqrdmulhq_s32(vreinterpretq_s32_u32(seeds), g);
		seeds = vmlaq_u32(add, seeds, mul);
		g = vaddq_s32(g, dg);
		if (i + 4 <= n) [[likely]] {
			vst1q_s32(out + i, vqaddq_s32(vld1q_s32(out + i), x));
			continue;
		}
		for (int32_t j = i; j < n; j++) {
			vst1q_lane_s32(out + j, vqaddq_s32(vld1q_dup_s32(out + j), x), 0);
			x = vextq_s32(x, x, 1);
		}
	}
	vst1q_u32(v.seeds, seeds);
}

} // namespace

void triggerVco(VcoVoice& v, float slop, uint32_t seed) {
	auto rnd = [&]() { return uniform(seed); };
	slop = std::clamp(slop, 0.f, 1.f);
	// A real VCO's note to note spread at full slop: tuning sigma about 12 cents, level 2.4%
	const float cents = (rnd() + rnd() + rnd()) * 12.f * slop;
	v.pitchMul = static_cast<uint32_t>(exp2f(cents * (1.f / 1200.f)) * 2147483648.f);
	const float level = (1.f + rnd() * 0.024f * slop) * (kLevelOne / kKnobTop);
	v.perKnob = static_cast<int32_t>(level);
	v.subPerKnob = static_cast<int32_t>(level * kSubAmp);
	v.noisePerKnob = static_cast<int32_t>(level * kNoiseAmp);
	v.baseFor = 0;
	v.inc = kMinIncrement;
	v.plain = false; // this note's tuning and levels haven't been used yet
	if (!v.started) {
		// A fresh voice: the VCO was running all along, somewhere in its cycle
		(void)rnd();
		v.phase4 = seed;
		for (uint32_t& s : v.seeds) {
			(void)rnd();
			s = seed;
		}
	}
}

void renderVco(VcoVoice& v, const VcoSettings& s, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
               int32_t amplitudeIncrement) {
	if (n <= 0) {
		return;
	}
	n = std::min(n, kMaxRampSamples);
	// A multiple of four, so a quarter of it is exactly the sub's
	if (baseIncrement != v.baseFor) {
		v.baseFor = baseIncrement;
		v.inc = incrementOf<4>(baseIncrement, v.pitchMul);
	}
	const uint32_t inc = v.inc;
	const uint32_t pwTarget = 0x80000000u - static_cast<uint32_t>(s.pw) * kPwPerKnob;
	const int32_t pulseTo = s.pulse * v.perKnob;
	const int32_t sawTo = s.saw * v.perKnob;
	const int32_t subTo = s.sub * v.subPerKnob;
	const int32_t noiseLevelTo = s.noise * v.noisePerKnob;
	if (!v.started) {
		v.started = true;
		v.pwPhase = pwTarget;
		v.pulse = pulseTo;
		v.saw = sawTo;
		v.sub = subTo;
		v.noise = noiseLevelTo;
	}

	// The width ramps to its new place across the buffer: at most a quarter of the pitch a sample, so the pulse's own
	// ramp always runs forwards
	int32_t dPw = static_cast<int32_t>(pwTarget - v.pwPhase);
	if (dPw != 0) {
		const auto most = static_cast<int32_t>(inc >> 2);
		dPw = std::clamp(rampStep(0, dPw, n), -most, most);
	}

	const int32_t amplitudeTo = amplitude + amplitudeIncrement * n;
	const bool levelsMove = ((sawTo ^ v.saw) | (pulseTo ^ v.pulse) | (subTo ^ v.sub) | (noiseLevelTo ^ v.noise)) != 0;
	const bool moving = levelsMove || amplitudeIncrement != 0;
	const int32_t pulseGain = gainOf(pulseTo, amplitudeTo);
	const Gains to{gainOf(sawTo, amplitudeTo) - pulseGain, pulseGain, gainOf(subTo, amplitudeTo)};
	const int32_t noiseTo = gainOf(noiseLevelTo, amplitudeTo);

	const SubShape& shape = kSubShapes[std::min<uint8_t>(static_cast<uint8_t>(s.subMode), 2)];
	const uint32_t subPhase = v.phase4 << shape.shift, subInc = (inc >> 2) << shape.shift;
	const uint32_t ramp = v.phase4 << 2;
	const uint32_t pulseRamp = ramp - v.pwPhase;
	const uint32_t pulseInc = inc - static_cast<uint32_t>(dPw);
	const bool pulse = (pulseTo | v.pulse) != 0;
	const bool sub = (subTo | v.sub) != 0;
	auto waves = [&]<bool kPulse, bool kSub, bool kRamp>(Gains g, Gains d) {
		fill<kPulse, kSub, kRamp>(out, n, ramp, inc, pulseRamp, pulseInc, subPhase, subInc, shape, g, d);
	};
	if (moving) {
		const int32_t pulseFrom = gainOf(v.pulse, amplitude);
		const Gains from{gainOf(v.saw, amplitude) - pulseFrom, pulseFrom, gainOf(v.sub, amplitude)};
		waves.template operator()<true, true, true>(
		    from, {rampStep(from.ramp, to.ramp, n), rampStep(from.pulse, to.pulse, n), rampStep(from.sub, to.sub, n)});
		if ((noiseLevelTo | v.noise) != 0) {
			const int32_t noiseFrom = gainOf(v.noise, amplitude);
			addNoise(v, out, n, noiseFrom, rampStep(noiseFrom, noiseTo, n));
		}
	}
	else {
		if (pulse) {
			sub ? waves.template operator()<true, true, false>(to, {})
			    : waves.template operator()<true, false, false>(to, {});
		}
		else if (sub || tooLoudForPlain(amplitude, amplitudeTo)) {
			waves.template operator()<false, true, false>(to, {});
		}
		else {
			addRamps<false>(out, n, (ramp ^ 0x80000000u) + inc, inc, to.ramp * 2, 0);
		}
		if (noiseTo != 0) {
			addNoise(v, out, n, noiseTo, 0);
		}
	}

	// The steps: at each wrap the saw falls, the pulse rises and the sub moves on a count; at pwPhase the pulse falls
	if (!leaveRough(inc)) {
		v.reciprocal.setFor(inc);
		uint32_t count = (v.phase4 >> 30) + (ramp >= inc ? 1 : 0); // unless the last sample was already past a wrap
		forEachWrap(ramp - inc, inc, v.reciprocal.recip, v.reciprocal.shift, n, [&](int32_t k, int32_t f) {
			addStep(out, n, k, f, to.sub * shape.steps[count & 3u] - to.ramp);
			count++;
		});
		if (pulse) {
			forEachWrap(pulseRamp - pulseInc, pulseInc, v.reciprocal.recip, v.reciprocal.shift, n,
			            [&](int32_t k, int32_t f) { addStep(out, n, k, f, -to.pulse); });
		}
	}

	v.phase4 += (inc >> 2) * static_cast<uint32_t>(n);
	v.pwPhase += static_cast<uint32_t>(dPw * n);
	if (levelsMove) {
		v.saw = sawTo;
		v.pulse = pulseTo;
		v.sub = subTo;
		v.noise = noiseLevelTo;
		v.plain = false;
	}
	else if (!pulse && !sub) {
		v.plain = (noiseLevelTo | dPw) == 0;
	}
}

} // namespace deluge::dsp::drum_synth::brash101
