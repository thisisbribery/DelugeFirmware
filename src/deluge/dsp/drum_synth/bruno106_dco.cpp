/*
 * BRUNO106's oscillator, built to cost what the Deluge's own oscillators do.
 *
 * Levels, curves and slop from Ultramaster KR-106, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/bruno106_dco.h"
#include "dsp/drum_synth/bruno106.h"
#include "dsp/drum_synth/dco_parts.h"
#include "dsp/drum_synth/dco_plain.h"
#include "dsp/drum_synth/per_sample.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>

namespace deluge::dsp::drum_synth::bruno106 {

namespace {

using namespace dco;

constexpr float kLevelOne = 536870912.f;   // 2^29
constexpr float kPulseToSaw = 0.5f / 0.6f; // KR106Oscillators.h: a saw 0.6, a pulse 0.5
constexpr float kKnobTop = 0x7F00;
/// A switch fades in or out over 64 samples (1.45 ms)
constexpr int32_t kSwitchStep = 536870912 / 64;
/// The noise's low pass (KR-106's 5.3 kHz one pole) is 0.519 x 0.481^k: four taps of 0.5^k are within 1 dB of it, and
/// cost shifts. This brings one uniform random back to the level of KR-106's sum of two through that pole.
constexpr float kNoiseGain = 1.0168f;

struct Gains {
	int32_t ramp, pulse, sub;
};

/// The plain waves: gains.ramp x a saw, less gains.pulse x the same saw a pulse width on (two saws make the pulse,
/// with its DC already gone), and the sub's square. The gains hold, or ramp by dGains a sample.
template <bool kPulse, bool kSub, bool kRamp>
void fill(int32_t* out, int32_t n, uint32_t ramp, uint32_t inc, uint32_t pulseRamp, uint32_t pulseInc, uint32_t sub,
          Gains g, Gains d) {
	const uint32x4_t lanes = {1, 2, 3, 4};
	// A phase with its top bit flipped is 2 x phase - 1 as a signed number
	uint32x4_t a = vmlaq_n_u32(vdupq_n_u32(ramp ^ 0x80000000u), lanes, inc);
	uint32x4_t b = vmlaq_n_u32(vdupq_n_u32(pulseRamp ^ 0x80000000u), lanes, pulseInc);
	uint32x4_t c = vmlaq_n_u32(vdupq_n_u32(sub), lanes, inc >> 1);
	const uint32x4_t a4 = vdupq_n_u32(inc * 4), b4 = vdupq_n_u32(pulseInc * 4), c4 = vdupq_n_u32((inc >> 1) * 4);
	int32x4_t ga = vdupq_n_s32(g.ramp), gb = vdupq_n_s32(g.pulse), gc = vdupq_n_s32(g.sub);
	int32x4_t da, db, dc;
	if constexpr (kRamp) {
		const int32x4_t sLanes = vreinterpretq_s32_u32(lanes);
		ga = vmlaq_n_s32(ga, sLanes, d.ramp);
		gb = vmlaq_n_s32(gb, sLanes, d.pulse);
		gc = vmlaq_n_s32(gc, sLanes, d.sub);
		da = vdupq_n_s32(d.ramp * 4);
		db = vdupq_n_s32(d.pulse * 4);
		dc = vdupq_n_s32(d.sub * 4);
	}
	auto four = [&]() __attribute__((always_inline)) {
		int32x4_t x = vqrdmulhq_s32(vreinterpretq_s32_u32(a), ga);
		a = vaddq_u32(a, a4);
		if constexpr (kPulse) {
			x = vsubq_s32(x, vqrdmulhq_s32(vreinterpretq_s32_u32(b), gb));
			b = vaddq_u32(b, b4);
		}
		if constexpr (kSub) {
			x = vaddq_s32(x, veorq_s32(vshrq_n_s32(vreinterpretq_s32_u32(c), 31), gc));
			c = vaddq_u32(c, c4);
		}
		if constexpr (kRamp) {
			ga = vaddq_s32(ga, da);
			gb = vaddq_s32(gb, db);
			gc = vaddq_s32(gc, dc);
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

/// White noise through 1, 1/2, 1/4, 1/8, four samples at a time
void addNoise(DcoVoice& v, int32_t* out, int32_t n, int32_t gain, int32_t dGain) {
	constexpr uint32_t kA = 196314165u, kC = 907633515u;
	constexpr uint32_t kA2 = kA * kA, kC2 = kA * kC + kC;
	constexpr uint32_t kA4 = kA2 * kA2, kC4 = kA2 * kC2 + kC2; // four steps of the generator at once
	const uint32x4_t mul = vdupq_n_u32(kA4), add = vdupq_n_u32(kC4);
	uint32x4_t seeds = vld1q_u32(v.seeds);
	int32x4_t last = vld1q_s32(v.noiseTail);
	int32x4_t g = vmlaq_n_s32(vdupq_n_s32(gain), int32x4_t{1, 2, 3, 4}, dGain);
	const int32x4_t dg = vdupq_n_s32(dGain * 4);
	for (int32_t i = 0; i < n; i += 4) {
		const int32x4_t w = vreinterpretq_s32_u32(seeds);
		seeds = vmlaq_u32(add, seeds, mul);
		int32x4_t x = vshrq_n_s32(w, 1);
		x = vsraq_n_s32(x, vextq_s32(last, w, 3), 2);
		x = vsraq_n_s32(x, vextq_s32(last, w, 2), 3);
		x = vsraq_n_s32(x, vextq_s32(last, w, 1), 4);
		last = w;
		x = vqrdmulhq_s32(x, g);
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
	vst1q_s32(v.noiseTail, last);
}

} // namespace

void triggerDco(DcoVoice& v, float slop, uint32_t seed) {
	auto rnd = [&]() { return uniform(seed); };
	slop = std::clamp(slop, 0.f, 1.f);
	// KR-106's human spread at full slop: tuning sigma 12 cents, the width's ends 2% each way, level 2.4%
	const float cents = (rnd() + rnd() + rnd()) * 12.f * slop;
	v.pitchMul = static_cast<uint32_t>(exp2f(cents * (1.f / 1200.f)) * 2147483648.f);
	const float square = 0.5f + rnd() * 0.02f * slop;
	const float narrow = 0.95f + rnd() * 0.02f * slop;
	v.pwAtSquare = static_cast<uint32_t>((1.f - square) * 4294967296.f);
	v.pwPerKnob = static_cast<uint32_t>((narrow - square) * (4294967296.f / kKnobTop));
	v.level = 1.f + rnd() * 0.024f * slop;
	v.sawLevel = static_cast<int32_t>(v.level * kLevelOne);
	v.pulseLevel = static_cast<int32_t>(v.level * kLevelOne * kPulseToSaw);
	v.subFor = v.noiseFor = -1;
	v.baseFor = 0;
	v.inc = kMinIncrement;
	v.plain = 0; // this note's tuning and levels haven't been used yet
	// The DCO free runs on the hardware: start each note somewhere in its cycle
	v.subPhase = static_cast<uint32_t>((rnd() + 1.f) * 1073741823.f);
	v.subPhase |= (rnd() < 0.f) ? 0x80000000u : 0u;
	for (uint32_t& s : v.seeds) {
		(void)rnd();
		s = seed;
	}
}

void renderDco(DcoVoice& v, const DcoSettings& s, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
               int32_t amplitudeIncrement) {
	if (n <= 0) {
		return;
	}
	n = std::min(n, kMaxRampSamples);
	// Even, so half of it is exactly the sub's
	if (baseIncrement != v.baseFor) {
		v.baseFor = baseIncrement;
		v.inc = incrementOf<2>(baseIncrement, v.pitchMul);
	}
	const uint32_t inc = v.inc;
	// Levels, worked out when a knob moves
	if (s.sub != v.subFor) {
		v.subFor = s.sub;
		v.subLevel = static_cast<int32_t>(subLevel(static_cast<float>(s.sub) * (1.f / kKnobTop)) * v.level * kLevelOne);
	}
	if (s.noise != v.noiseFor) {
		v.noiseFor = s.noise;
		v.noiseLevel = static_cast<int32_t>(noiseLevel(static_cast<float>(s.noise) * (1.f / kKnobTop)) * v.level
		                                    * kNoiseGain * kLevelOne);
	}
	const uint32_t pwTarget = v.pwAtSquare - static_cast<uint32_t>(s.pw) * v.pwPerKnob;
	const int32_t sawTarget = s.sawOn ? v.sawLevel : 0;
	const int32_t pulseTarget = s.pulseOn ? v.pulseLevel : 0;
	if (!v.started) {
		v.started = true;
		v.pwPhase = pwTarget;
		v.saw = sawTarget;
		v.pulse = pulseTarget;
		v.sub = v.subLevel;
		v.noise = v.noiseLevel;
	}

	// The width ramps to its new place across the buffer: at most a quarter of the pitch a sample, so the pulse's own
	// ramp always runs forwards
	int32_t dPw = static_cast<int32_t>(pwTarget - v.pwPhase);
	if (dPw != 0) {
		const auto most = static_cast<int32_t>(inc >> 2);
		dPw = std::clamp(rampStep(0, dPw, n), -most, most);
	}

	// Gains now and at the end
	const bool levelsMove =
	    ((sawTarget ^ v.saw) | (pulseTarget ^ v.pulse) | (v.sub ^ v.subLevel) | (v.noise ^ v.noiseLevel)) != 0;
	int32_t sawTo = sawTarget, pulseTo = pulseTarget;
	if (levelsMove) {
		const int32_t reach = kSwitchStep * n;
		sawTo = v.saw + std::clamp(sawTarget - v.saw, -reach, reach);
		pulseTo = v.pulse + std::clamp(pulseTarget - v.pulse, -reach, reach);
	}
	const int32_t amplitudeTo = amplitude + amplitudeIncrement * n;
	const bool moving = levelsMove || amplitudeIncrement != 0;
	const int32_t pulseGain = gainOf(pulseTo, amplitudeTo);
	const Gains to{gainOf(sawTo, amplitudeTo) + pulseGain, pulseGain, gainOf(v.subLevel, amplitudeTo)};
	const int32_t noiseTo = gainOf(v.noiseLevel, amplitudeTo);

	const uint32_t ramp = v.subPhase << 1;
	const uint32_t pulseRamp = ramp - v.pwPhase;
	const uint32_t pulseInc = inc - static_cast<uint32_t>(dPw);
	const bool pulse = (pulseTo | v.pulse) != 0;
	const bool sub = (v.sub | v.subLevel) != 0;
	if (moving) {
		const int32_t pulseFrom = gainOf(v.pulse, amplitude);
		const Gains from{gainOf(v.saw, amplitude) + pulseFrom, pulseFrom, gainOf(v.sub, amplitude)};
		const Gains d{rampStep(from.ramp, to.ramp, n), rampStep(from.pulse, to.pulse, n),
		              rampStep(from.sub, to.sub, n)};
		fill<true, true, true>(out, n, ramp, inc, pulseRamp, pulseInc, v.subPhase, from, d);
		if ((noiseTo | v.noise) != 0) {
			const int32_t noiseFrom = gainOf(v.noise, amplitude);
			addNoise(v, out, n, noiseFrom, rampStep(noiseFrom, noiseTo, n));
		}
	}
	else {
		const Gains none{};
		if (pulse) {
			(sub ? fill<true, true, false> : fill<true, false, false>)(out, n, ramp, inc, pulseRamp, pulseInc,
			                                                           v.subPhase, to, none);
		}
		else if (sub || tooLoudForPlain(amplitude, amplitudeTo)) {
			fill<false, true, false>(out, n, ramp, inc, pulseRamp, pulseInc, v.subPhase, to, none);
		}
		else {
			addRamps<false>(out, n, (ramp ^ 0x80000000u) + inc, inc, to.ramp * 2, 0);
		}
		if (noiseTo != 0) {
			addNoise(v, out, n, noiseTo, 0);
		}
	}

	// The steps: at each wrap the saw and pulse fall and the sub flips; between them the pulse rises
	if (!leaveRough(inc)) {
		v.reciprocal.setFor(inc);
		int32_t subHalf = (v.subPhase >> 31) != 0 ? -to.sub : to.sub; // which way the sub last stepped
		bool flip = ramp >= inc;                                      // unless the last sample was already past a wrap
		forEachWrap(ramp - inc, inc, v.reciprocal.recip, v.reciprocal.shift, n, [&](int32_t k, int32_t f) {
			if (flip) {
				subHalf = -subHalf;
			}
			flip = true;
			addStep(out, n, k, f, subHalf - to.ramp);
		});
		if (pulse) {
			forEachWrap(pulseRamp - pulseInc, pulseInc, v.reciprocal.recip, v.reciprocal.shift, n,
			            [&](int32_t k, int32_t f) { addStep(out, n, k, f, to.pulse); });
		}
	}

	v.subPhase += (inc >> 1) * static_cast<uint32_t>(n);
	v.pwPhase += static_cast<uint32_t>(dPw * n);
	if (levelsMove) {
		v.saw = sawTo;
		v.pulse = pulseTo;
		v.sub = v.subLevel;
		v.noise = v.noiseLevel;
		v.plain = 0;
	}
	else if (!pulse && !sub) {
		v.plain = (v.noiseLevel | dPw) == 0 ? s.sawOn + 1 : 0;
	}
}

} // namespace deluge::dsp::drum_synth::bruno106
