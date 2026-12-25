/*
 * BROPHET: the voice of Pro-54, Cmajor's port of Native Instruments' Pro-53, as a Deluge synth engine.
 *
 * Portions Copyright (C) 2024 Cmajor Software Ltd (Pro-54, GPL-3.0), originally Native Instruments' Pro-53.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The oscillators below are Pro-54's "old" oscillators (the ones it plays: its newer ones are switched off), with its
 * anti-aliasing, osc A's sync to osc B, and poly mod. Modified: the wheel mod, LFO, envelopes, glide, unison, filter
 * and delay are gone (the Deluge has its own); osc B's DC is taken out of the mix; and it is built to cost what the
 * Deluge's own oscillators do. The waves are plain ramps in whole numbers, four samples at a time, and Pro-54's
 * anti-aliasing (which only ever touches the two samples after an edge) is added where the edges fall.
 */

#include "dsp/drum_synth/brophet.h"
#include "dsp/drum_synth/dco_parts.h"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/drum_synth/per_sample.h"
#include "dsp/oscillators/basic_waves.h"
#include "processing/engines/cpu_variant.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <new>

namespace AudioEngine {
extern int32_t cpuDireness;
}

namespace deluge::dsp::drum_synth::brophet {

namespace {

using dco::mulHigh;
using dco::uniform;

constexpr float kOne = 134217728.f; ///< 2^27, a full saw
constexpr int32_t kX = 1 << 30;     ///< One sample, for how far past an edge a sample is
constexpr uint32_t kHalfCycle = 0x80000000u;
/// Osc B under this (20 Hz) is an LFO: what it bends moves once a buffer
constexpr uint32_t kSlowB = 2000000u;
constexpr int32_t kPitchEvery = 96;
/// Middle C as a phase increment, for osc B off the keys
constexpr float kMiddleCIncrement = 261.625565f / 44100.f * 4294967296.f;
/// The EQ takes this much of the sample before off each: up to 3.1 dB more at the top, for what the anti-aliasing loses
constexpr float kEq = 0.171f;
/// Buffers have room to write four at a time past n
constexpr int32_t kRoom = kMaxRampSamples + 8;

enum Level : int32_t { SAW_A, PULSE_A, SAW_B, PULSE_B, TRI_B };

[[gnu::always_inline]] inline int32_t mulX(int32_t a, int32_t x) {
	return multiply_32x32_rshift32(a, x) << 2;
}

/// Pro-54's anti-aliasing for a step down of 2 x height, x (1 = kX) of a sample before sample k
[[gnu::always_inline]] inline void addEdge(int32_t* out, int32_t k, int32_t x, int32_t height) {
	const int32_t y = kX - x;
	out[k] += (height << 1) - mulX(height, mulX(x, x));
	out[k + 1] += mulX(height, mulX(y, y));
}

/// Find each sample of 0 to n - 1 a ramp wraps on, and how far past it is. phase: the sample before's, as a plain
/// (unsigned) ramp
template <typename Edge>
[[gnu::always_inline]] inline void forEachWrap(uint32_t phase, uint32_t inc, uint32_t recip, int32_t n, Edge&& edge) {
	const int32_t shift = __builtin_clz(inc);
	int32_t k = -1;
	while (true) {
		const uint32_t room = ~phase;
		if (static_cast<uint64_t>(inc) * static_cast<uint32_t>(n - 1 - k) <= room) {
			return; // no wrap left before n
		}
		uint32_t steps = mulHigh(room, recip) >> (30 - shift);
		// recip is only near (the pulse's own ramp can run a quarter faster or slower): put it right
		int64_t left = static_cast<int64_t>(room) - static_cast<int64_t>(static_cast<uint64_t>(inc) * steps);
		while (left < 0) {
			left += inc;
			steps--;
		}
		while (left >= inc) {
			left -= inc;
			steps++;
		}
		k += static_cast<int32_t>(steps) + 1;
		if (k >= n) {
			return;
		}
		phase = inc - 1 - static_cast<uint32_t>(left);
		edge(k, static_cast<int32_t>(std::min<uint32_t>(mulHigh(phase << shift, recip), kX - 1)));
	}
}

[[gnu::always_inline]] inline uint32_t recipFor(uint32_t inc) {
	return static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(inc << __builtin_clz(inc)));
}

/// d / inc, 1 = kX, for an edge whose phase step is its own
[[gnu::always_inline]] inline int32_t past(uint32_t d, uint32_t inc) {
	return static_cast<int32_t>(static_cast<float>(d) / static_cast<float>(inc) * 1073741760.f);
}

/// The waves of one oscillator, before their anti-aliasing: g.ramp x its saw, less g.pulse x the same saw a pulse
/// width on (two saws make the pulse, with its DC already gone), and g.tri x its triangle
struct Gains {
	int32_t ramp, pulse, tri;
};
struct Ramps {
	uint32_t phase, inc;      ///< The sample before the first
	uint32_t pulse, pulseInc; ///< The same for the pulse's own
};
template <bool kPulse, bool kTri, bool kAdd, bool kMoving>
void fill(int32_t* out, int32_t n, const Ramps& r, Gains g, Gains d) {
	const uint32x4_t lanes = {1, 2, 3, 4};
	uint32x4_t a = vmlaq_n_u32(vdupq_n_u32(r.phase), lanes, r.inc);
	uint32x4_t b = vmlaq_n_u32(vdupq_n_u32(r.pulse), lanes, r.pulseInc);
	const uint32x4_t a4 = vdupq_n_u32(r.inc * 4), b4 = vdupq_n_u32(r.pulseInc * 4);
	int32x4_t gr = vdupq_n_s32(g.ramp), gp = vdupq_n_s32(g.pulse), gt = vdupq_n_s32(g.tri * 2);
	int32x4_t dr, dp, dt;
	if constexpr (kMoving) {
		const int32x4_t sLanes = vreinterpretq_s32_u32(lanes);
		gr = vmlaq_n_s32(gr, sLanes, d.ramp);
		gp = vmlaq_n_s32(gp, sLanes, d.pulse);
		gt = vmlaq_n_s32(gt, sLanes, d.tri * 2);
		dr = vdupq_n_s32(d.ramp * 4);
		dp = vdupq_n_s32(d.pulse * 4);
		dt = vdupq_n_s32(d.tri * 8);
	}
	// The triangle (|phase| - 1/2) sits half a sample late, as Pro-54's
	const int32x4_t late = vdupq_n_s32(-static_cast<int32_t>(r.inc >> 2)), middle = vdupq_n_s32(1 << 29);
	// Eight at a time, each step for both fours, as every one waits on the step before
	for (int32_t i = 0; i < n; i += 8) {
		const int32x4_t ph = vreinterpretq_s32_u32(a);
		a = vaddq_u32(a, a4);
		const int32x4_t ph2 = vreinterpretq_s32_u32(a);
		a = vaddq_u32(a, a4);
		int32x4_t x = vqrdmulhq_s32(ph, gr);
		if constexpr (kMoving) {
			gr = vaddq_s32(gr, dr);
		}
		int32x4_t y = vqrdmulhq_s32(ph2, gr);
		if constexpr (kPulse) {
			int32x4_t p = vreinterpretq_s32_u32(b);
			b = vaddq_u32(b, b4);
			int32x4_t p2 = vreinterpretq_s32_u32(b);
			b = vaddq_u32(b, b4);
			p = vqrdmulhq_s32(p, gp);
			if constexpr (kMoving) {
				gp = vaddq_s32(gp, dp);
			}
			p2 = vqrdmulhq_s32(p2, gp);
			x = vsubq_s32(x, p);
			y = vsubq_s32(y, p2);
		}
		if constexpr (kTri) {
			const int32x4_t sign = vshrq_n_s32(ph, 31), sign2 = vshrq_n_s32(ph2, 31);
			// (in halves, so its top has room)
			int32x4_t t = vshrq_n_s32(veorq_s32(ph, sign), 1), t2 = vshrq_n_s32(veorq_s32(ph2, sign2), 1);
			t = vaddq_s32(t, vsubq_s32(veorq_s32(late, sign), middle));
			t2 = vaddq_s32(t2, vsubq_s32(veorq_s32(late, sign2), middle));
			t = vqrdmulhq_s32(t, gt);
			if constexpr (kMoving) {
				gt = vaddq_s32(gt, dt);
			}
			t2 = vqrdmulhq_s32(t2, gt);
			x = vaddq_s32(x, t);
			y = vaddq_s32(y, t2);
		}
		if constexpr (kMoving) {
			gr = vaddq_s32(gr, dr);
			gp = vaddq_s32(gp, dp);
			gt = vaddq_s32(gt, dt);
		}
		if constexpr (kAdd) {
			x = vaddq_s32(x, vld1q_s32(out + i));
			y = vaddq_s32(y, vld1q_s32(out + i + 4));
		}
		vst1q_s32(out + i, x);
		vst1q_s32(out + i + 4, y);
	}
}

/// fill() with what these waves need
template <bool kAdd>
void fillFor(int32_t* out, int32_t n, const Ramps& r, Gains g, Gains d) {
	const bool pulse = (g.pulse | d.pulse) != 0, tri = (g.tri | d.tri) != 0;
	if ((d.ramp | d.pulse | d.tri) != 0) {
		return tri ? fill<true, true, kAdd, true>(out, n, r, g, d) : fill<true, false, kAdd, true>(out, n, r, g, d);
	}
	if (tri) {
		return pulse ? fill<true, true, kAdd, false>(out, n, r, g, d) : fill<false, true, kAdd, false>(out, n, r, g, d);
	}
	return pulse ? fill<true, false, kAdd, false>(out, n, r, g, d) : fill<false, false, kAdd, false>(out, n, r, g, d);
}

/// Two oscillators at still levels in one pass, the first without a triangle. Eight at a time, each step for both
/// fours, as every one waits on the step before.
template <bool kPulseA, bool kPulseB, bool kTriB>
void fillBoth(int32_t* out, int32_t n, const Ramps& ra, const Gains& ga, const Ramps& rb, const Gains& gb) {
	const uint32x4_t lanes = {1, 2, 3, 4};
	// Phase, step, pulse's phase and step, loaded whole: moved over from core registers one by one, and multiplied on
	// their own, they took longer than the loop
	static_assert(sizeof(Ramps) == 16 && offsetof(Ramps, pulse) == 8);
	const uint32x4_t inA = vld1q_u32(&ra.phase), inB = vld1q_u32(&rb.phase);
	const uint32x2_t a0 = vget_low_u32(inA), b0 = vget_low_u32(inB), pa0 = vget_high_u32(inA), pb0 = vget_high_u32(inB);
	uint32x4_t a = vdupq_lane_u32(a0, 0), b = vdupq_lane_u32(b0, 0);
	uint32x4_t pa = vdupq_lane_u32(pa0, 0), pb = vdupq_lane_u32(pb0, 0);
	a = vmlaq_lane_u32(a, lanes, a0, 1);
	b = vmlaq_lane_u32(b, lanes, b0, 1);
	if constexpr (kPulseA) {
		pa = vmlaq_lane_u32(pa, lanes, pa0, 1);
	}
	if constexpr (kPulseB) {
		pb = vmlaq_lane_u32(pb, lanes, pb0, 1);
	}
	const uint32x4_t fourA = vshlq_n_u32(inA, 2), fourB = vshlq_n_u32(inB, 2);
	const uint32x4_t a4 = vdupq_lane_u32(vget_low_u32(fourA), 1), b4 = vdupq_lane_u32(vget_low_u32(fourB), 1);
	const uint32x4_t pa4 = vdupq_lane_u32(vget_high_u32(fourA), 1), pb4 = vdupq_lane_u32(vget_high_u32(fourB), 1);
	const int32x2x2_t gains = vtrn_s32(vld1_s32(&ga.ramp), vld1_s32(&gb.ramp));
	const int32x2_t ramps = gains.val[0], pulses = gains.val[1];
	// (the triangle as fill()'s)
	const int32x4_t late = vdupq_n_s32(-static_cast<int32_t>(rb.inc >> 2)), middle = vdupq_n_s32(1 << 29);
	const int32x2_t gt = vdup_n_s32(gb.tri * 2);
	for (int32_t i = 0; i < n; i += 8) {
		const int32x4_t sa = vreinterpretq_s32_u32(a), sb = vreinterpretq_s32_u32(b);
		a = vaddq_u32(a, a4);
		b = vaddq_u32(b, b4);
		const int32x4_t sa2 = vreinterpretq_s32_u32(a), sb2 = vreinterpretq_s32_u32(b);
		a = vaddq_u32(a, a4);
		b = vaddq_u32(b, b4);
		int32x4_t x = vqrdmulhq_lane_s32(sa, ramps, 0), y = vqrdmulhq_lane_s32(sa2, ramps, 0);
		const int32x4_t xb = vqrdmulhq_lane_s32(sb, ramps, 1), yb = vqrdmulhq_lane_s32(sb2, ramps, 1);
		int32x4_t t, t2;
		if constexpr (kTriB) {
			const int32x4_t sign = vshrq_n_s32(sb, 31), sign2 = vshrq_n_s32(sb2, 31);
			t = vshrq_n_s32(veorq_s32(sb, sign), 1);
			t2 = vshrq_n_s32(veorq_s32(sb2, sign2), 1);
			t = vaddq_s32(t, vsubq_s32(veorq_s32(late, sign), middle));
			t2 = vaddq_s32(t2, vsubq_s32(veorq_s32(late, sign2), middle));
			t = vqrdmulhq_lane_s32(t, gt, 0);
			t2 = vqrdmulhq_lane_s32(t2, gt, 0);
		}
		x = vaddq_s32(x, xb);
		y = vaddq_s32(y, yb);
		if constexpr (kPulseA) {
			const int32x4_t q = vqrdmulhq_lane_s32(vreinterpretq_s32_u32(pa), pulses, 0);
			pa = vaddq_u32(pa, pa4);
			const int32x4_t q2 = vqrdmulhq_lane_s32(vreinterpretq_s32_u32(pa), pulses, 0);
			pa = vaddq_u32(pa, pa4);
			x = vsubq_s32(x, q);
			y = vsubq_s32(y, q2);
		}
		if constexpr (kPulseB) {
			const int32x4_t q = vqrdmulhq_lane_s32(vreinterpretq_s32_u32(pb), pulses, 1);
			pb = vaddq_u32(pb, pb4);
			const int32x4_t q2 = vqrdmulhq_lane_s32(vreinterpretq_s32_u32(pb), pulses, 1);
			pb = vaddq_u32(pb, pb4);
			x = vsubq_s32(x, q);
			y = vsubq_s32(y, q2);
		}
		if constexpr (kTriB) {
			x = vaddq_s32(x, t);
			y = vaddq_s32(y, t2);
		}
		vst1q_s32(out + i, x);
		vst1q_s32(out + i + 4, y);
	}
}

/// fillBoth() with what these waves need
[[gnu::always_inline]] inline void fillBothFor(int32_t* out, int32_t n, const Ramps& ra, const Gains& ga,
                                               const Ramps& rb, const Gains& gb) {
	if (gb.tri != 0) {
		// (a pulse at no level is right too, and rarely the case)
		return fillBoth<true, true, true>(out, n, ra, ga, rb, gb);
	}
	if (ga.pulse != 0) {
		return (gb.pulse != 0 ? fillBoth<true, true, false> : fillBoth<true, false, false>)(out, n, ra, ga, rb, gb);
	}
	return (gb.pulse != 0 ? fillBoth<false, true, false> : fillBoth<false, false, false>)(out, n, ra, ga, rb, gb);
}

/// The edges of those waves
[[gnu::always_inline]] inline void addEdges(int32_t* out, int32_t n, const Ramps& r, uint32_t recip, Gains g) {
	const int32_t corner = (g.tri != 0) ? multiply_32x32_rshift32(g.tri, static_cast<int32_t>(r.inc)) << 1 : 0;
	forEachWrap(r.phase ^ kHalfCycle, r.inc, recip, n, [&](int32_t k, int32_t x) {
		addEdge(out, k, x, g.ramp);
		if (g.tri != 0) {
			out[k] -= mulX(corner, mulX(kX - x, kX - x));
		}
	});
	if (g.pulse != 0) {
		forEachWrap(r.pulse ^ kHalfCycle, r.pulseInc, recip, n,
		            [&](int32_t k, int32_t x) { addEdge(out, k, x, -g.pulse); });
	}
	if (g.tri != 0) {
		// Its bottom corner, half a cycle on
		forEachWrap(r.phase, r.inc, recip, n,
		            [&](int32_t k, int32_t x) { out[k] += mulX(corner, mulX(kX - x, kX - x)); });
	}
}

/// The EQ, the noise, the amplitude, and into the voice buffer
template <bool kNoise>
void finish(Voice& v, const int32_t* mix, int32_t n, int32_t dc, int32_t pulseDc, int32_t noise, int32_t* out,
            int32_t amplitude, int32_t amplitudeIncrement) {
	constexpr uint32_t kA = 196314165u, kC = 907633515u;
	constexpr uint32_t kA2 = kA * kA, kC2 = kA * kC + kC;
	constexpr uint32_t kA4 = kA2 * kA2, kC4 = kA2 * kC2 + kC2; // four steps of the generator at once
	const int32x4_t eq = vdupq_n_s32(static_cast<int32_t>(kEq * 2147483648.f)), off = vdupq_n_s32(dc);
	uint32x4_t seeds = vld1q_u32(v.seeds.data());
	const int32x4_t loud = vdupq_n_s32(noise);
	int32x4_t amp = vmlaq_n_s32(vdupq_n_s32(amplitude), int32x4_t{1, 2, 3, 4}, amplitudeIncrement);
	const int32x4_t dAmp = vdupq_n_s32(amplitudeIncrement * 4);
	int32x4_t last = vdupq_n_s32(v.last + pulseDc); // (kept without it, as only the bent way leaves it in)
	auto four = [&](int32_t i) __attribute__((always_inline)) {
		const int32x4_t x = vld1q_s32(mix + i);
		int32x4_t y = vsubq_s32(vsubq_s32(x, vqrdmulhq_s32(vextq_s32(last, x, 3), eq)), off);
		last = x;
		if constexpr (kNoise) {
			y = vaddq_s32(y, veorq_s32(loud, vshrq_n_s32(vreinterpretq_s32_u32(seeds), 31)));
			seeds = vmlaq_u32(vdupq_n_u32(kC4), seeds, vdupq_n_u32(kA4));
		}
		y = vqshlq_n_s32(vqrdmulhq_s32(y, amp), 4);
		amp = vaddq_s32(amp, dAmp);
		return y;
	};
	int32_t i = 0;
	// Eight at a time, each step for both fours, as every one waits on the step before
	for (; i + 8 <= n; i += 8) {
		const int32x4_t x = vld1q_s32(mix + i), x2 = vld1q_s32(mix + i + 4);
		int32x4_t y = vqrdmulhq_s32(vextq_s32(last, x, 3), eq), y2 = vqrdmulhq_s32(vextq_s32(x, x2, 3), eq);
		last = x2;
		y = vsubq_s32(vsubq_s32(x, off), y);
		y2 = vsubq_s32(vsubq_s32(x2, off), y2);
		if constexpr (kNoise) {
			y = vaddq_s32(y, veorq_s32(loud, vshrq_n_s32(vreinterpretq_s32_u32(seeds), 31)));
			seeds = vmlaq_u32(vdupq_n_u32(kC4), seeds, vdupq_n_u32(kA4));
			y2 = vaddq_s32(y2, veorq_s32(loud, vshrq_n_s32(vreinterpretq_s32_u32(seeds), 31)));
			seeds = vmlaq_u32(vdupq_n_u32(kC4), seeds, vdupq_n_u32(kA4));
		}
		const int32x4_t amp2 = vaddq_s32(amp, dAmp);
		y = vqrdmulhq_s32(y, amp);
		y2 = vqrdmulhq_s32(y2, amp2);
		amp = vaddq_s32(amp2, dAmp);
		const int32x4_t o = vld1q_s32(out + i), o2 = vld1q_s32(out + i + 4);
		y = vqshlq_n_s32(y, 4);
		y2 = vqshlq_n_s32(y2, 4);
		vst1q_s32(out + i, vqaddq_s32(o, y));
		vst1q_s32(out + i + 4, vqaddq_s32(o2, y2));
	}
	if (i + 4 <= n) {
		vst1q_s32(out + i, vqaddq_s32(vld1q_s32(out + i), four(i)));
		i += 4;
	}
	if (i < n) {
		int32x4_t y = four(i);
		for (; i < n; i++) {
			vst1q_lane_s32(out + i, vqaddq_s32(vld1q_dup_s32(out + i), y), 0);
			y = vextq_s32(y, y, 1);
		}
	}
	if constexpr (kNoise) {
		vst1q_u32(v.seeds.data(), seeds);
	}
	v.last = mix[n - 1] - pulseDc;
}

/// Osc A when osc B bends its pitch or width sample by sample, or syncs it. mix comes with osc B in it.
struct Bent {
	Voice& v;
	int32_t n;
	int32_t* mix;
	uint32_t* phase; ///< phase[-1]: the sample before
	uint32_t* inc;   ///< Per sample
	uint32_t* width; ///< The same
	int32_t saw, pulse;
	int32_t dSaw, dPulse; ///< Up to saw and pulse, a sample
};

/// The phases of samples from to to - 1 (and up to three past it, to be written over)
[[gnu::always_inline]] inline uint32_t runPhases(const Bent& b, uint32_t p, int32_t from, int32_t to) {
	if (from >= to) {
		return p;
	}
	const uint32x4_t zero = vdupq_n_u32(0);
	uint32x4_t before = vdupq_n_u32(p);
	for (int32_t i = from; i < to; i += 4) {
		uint32x4_t x = vld1q_u32(b.inc + i);
		x = vaddq_u32(x, vextq_u32(zero, x, 3));
		x = vaddq_u32(x, vextq_u32(zero, x, 2));
		x = vaddq_u32(x, before);
		vst1q_u32(b.phase + i, x);
		before = vdupq_lane_u32(vget_high_u32(x), 1);
	}
	return b.phase[to - 1];
}

/// Osc B wrapped x of a sample before sample k, so osc A starts over there. Its new phase back.
uint32_t syncAt(int32_t* mix, int32_t sawLevel, int32_t pulseLevel, uint32_t inc, uint32_t width, uint32_t before,
                int32_t k, int32_t x) {
	const uint32_t since = mulHigh(inc, static_cast<uint32_t>(x)) << 2;
	const uint32_t would = before + inc; // where it would be by now
	const uint32_t then = would - since; // and was when osc B wrapped
	const uint32_t now = kHalfCycle + since;
	auto below = [](uint32_t p, uint32_t q) { return static_cast<int32_t>(p) < static_cast<int32_t>(q); };
	if (below(then, before)) {
		// It wrapped by itself just before
		addEdge(mix, k, past(would - kHalfCycle, inc), sawLevel + pulseLevel);
	}
	const int32_t drop = (static_cast<int32_t>(would) >> 1) - (static_cast<int32_t>(now) >> 1);
	addEdge(mix, k, x, multiply_32x32_rshift32(sawLevel, drop) << 1);
	if (pulseLevel != 0) {
		if (would - width < inc && would - width > since) {
			addEdge(mix, k, past(would - width, inc), -pulseLevel); // up, before
		}
		if (!below(then, width)) {
			addEdge(mix, k, x, pulseLevel); // down, on the sync
		}
		if (!below(now, width)) {
			addEdge(mix, k, past(std::min(now - width, inc), inc), -pulseLevel); // and up again already
		}
	}
	return now;
}

/// Osc A's waves from its phases, into the mix; and which samples are the first after an edge (1: a wrap, 2: the
/// pulse's rise). kMoving: its levels ramp. kStops: its pitch may reach half the sample rate, where it's silent.
template <bool kPulse, bool kMoving, bool kStops>
void bentWaves(const Bent& b, uint8_t* flags) {
	const int32x4_t lanes = {1, 2, 3, 4};
	int32x4_t gs = vdupq_n_s32(b.saw), gp = vdupq_n_s32(b.pulse);
	const int32x4_t ds = vdupq_n_s32(b.dSaw * 4), dp = vdupq_n_s32(b.dPulse * 4);
	if constexpr (kMoving) {
		gs = vmlaq_n_s32(vdupq_n_s32(b.saw - b.dSaw * b.n), lanes, b.dSaw);
		gp = vmlaq_n_s32(vdupq_n_s32(b.pulse - b.dPulse * b.n), lanes, b.dPulse);
	}
	const uint32x4_t one = vdupq_n_u32(1), two = vdupq_n_u32(2);
	int32x4_t last = vdupq_n_s32(static_cast<int32_t>(b.phase[-1]));
	// Four samples: their waves, and their flags
	auto four = [&](int32_t i, int32x4_t& x) __attribute__((always_inline)) {
		const int32x4_t ph = vreinterpretq_s32_u32(vld1q_u32(b.phase + i));
		uint32x4_t flag = vandq_u32(vcltq_s32(ph, vextq_s32(last, ph, 3)), one);
		last = ph;
		x = vqrdmulhq_s32(ph, gs);
		if constexpr (kMoving) {
			gs = vaddq_s32(gs, ds);
		}
		uint32x4_t inc;
		if constexpr (kPulse || kStops) {
			inc = vld1q_u32(b.inc + i);
		}
		if constexpr (kPulse) {
			const int32x4_t w = vreinterpretq_s32_u32(vld1q_u32(b.width + i));
			x = vaddq_s32(x, veorq_s32(gp, vreinterpretq_s32_u32(vcltq_s32(ph, w))));
			if constexpr (kMoving) {
				gp = vaddq_s32(gp, dp);
			}
			// 0 < phase - width < inc
			const uint32x4_t since = vreinterpretq_u32_s32(vmvnq_s32(vsubq_s32(w, ph))); // phase - width - 1
			flag = vorrq_u32(flag, vandq_u32(vcltq_u32(since, vsubq_u32(inc, one)), two));
		}
		if constexpr (kStops) {
			const uint32x4_t stopped = vcgeq_u32(inc, vdupq_n_u32(INT32_MAX));
			x = vbicq_s32(x, vreinterpretq_s32_u32(stopped));
			flag = vbicq_u32(flag, stopped);
		}
		return flag;
	};
	for (int32_t i = 0; i < b.n; i += 8) {
		int32x4_t x, y;
		const uint32x4_t fx = four(i, x);
		const uint32x4_t fy = four(i + 4, y);
		vst1_u8(flags + i, vmovn_u16(vcombine_u16(vmovn_u32(fx), vmovn_u32(fy))));
		vst1q_s32(b.mix + i, vaddq_s32(vld1q_s32(b.mix + i), x));
		vst1q_s32(b.mix + i + 4, vaddq_s32(vld1q_s32(b.mix + i + 4), y));
	}
}

/// Osc A's pitch (kFreq) and width (kWidth) for each sample, bent by osc B and the envelope. In 2^25ths.
struct Bend {
	int32_t depth; ///< Osc B's: it reaches 2.5, 2 bits up from 2^27, by a depth that takes 4 off
	int32_t rest;  ///< The envelope's, and osc B's own middle
	uint32_t base; ///< Osc A's unbent phase step
	int32_t knob;  ///< Its unbent width
};
template <bool kFreq, bool kWidth>
void bend(const int32_t* sawB, const int32_t* pulseB, int32_t n, const Bend& k, uint32_t* inc, uint32_t* width) {
	constexpr float kMod = 33554432.f;
	const int32x4_t depth = vdupq_n_s32(k.depth), rest = vdupq_n_s32(k.rest), knob = vdupq_n_s32(k.knob);
	const int32x4_t fm = vdupq_n_s32(static_cast<int32_t>(0.4f * 2147483648.f));
	const int32x4_t one = vdupq_n_s32(static_cast<int32_t>(kMod)), zero = vdupq_n_s32(0);
	const int32x4_t base = vdupq_n_s32(static_cast<int32_t>(k.base));
	const int32x4_t least = vdupq_n_s32(1);
	for (int32_t i = 0; i < n; i += 8) {
		int32x4_t a = vqshlq_n_s32(vsubq_s32(vld1q_s32(sawB + i), vld1q_s32(pulseB + i)), 2);
		int32x4_t b = vqshlq_n_s32(vsubq_s32(vld1q_s32(sawB + i + 4), vld1q_s32(pulseB + i + 4)), 2);
		a = vaddq_s32(vqrdmulhq_s32(a, depth), rest);
		b = vaddq_s32(vqrdmulhq_s32(b, depth), rest);
		if constexpr (kWidth) {
			vst1q_u32(width + i, vreinterpretq_u32_s32(vqshlq_n_s32(vsubq_s32(knob, a), 6)));
			vst1q_u32(width + i + 4, vreinterpretq_u32_s32(vqshlq_n_s32(vsubq_s32(knob, b), 6)));
		}
		if constexpr (kFreq) {
			a = vmaxq_s32(vaddq_s32(one, vqrdmulhq_s32(a, fm)), zero);
			b = vmaxq_s32(vaddq_s32(one, vqrdmulhq_s32(b, fm)), zero);
			a = vqshlq_n_s32(vqrdmulhq_s32(a, base), 6);
			b = vqshlq_n_s32(vqrdmulhq_s32(b, base), 6);
			vst1q_u32(inc + i, vreinterpretq_u32_s32(vorrq_s32(a, least)));
			vst1q_u32(inc + i + 4, vreinterpretq_u32_s32(vorrq_s32(b, least)));
		}
	}
}

/// All of that at once, when nothing but osc B and the envelope moves osc A and it stays under half the sample rate:
/// its pitch and width, phases, waves, flags, and osc B in the mix. kTwo: osc B is sawB and pulseB, or only sawB
/// (k.depth being negative for a pulse or triangle).
template <bool kFreq, bool kWidth, bool kSaw, bool kPulse, bool kTwo>
void bentAtOnce(const Bent& b, const int32_t* sawB, const int32_t* pulseB, const Bend& k, int32_t mixB, uint32_t step,
                uint8_t* flags) {
	constexpr float kMod = 33554432.f, kFm = 0.4f;
	const int32x4_t gs = vdupq_n_s32(b.saw), gp = vdupq_n_s32(b.pulse), gB = vdupq_n_s32(mixB);
	const int32x4_t base = vdupq_n_s32(static_cast<int32_t>(k.base)), knob = vdupq_n_s32(k.knob);
	const uint32x4_t zero = vdupq_n_u32(0), one = vdupq_n_u32(1);
	const int32x4_t fm = vdupq_n_s32(static_cast<int32_t>(kFm * 2147483648.f));
	const int32x4_t unity = vdupq_n_s32(static_cast<int32_t>(kMod));
	int32x4_t depth = vdupq_n_s32(k.depth), rest = vdupq_n_s32(k.rest);
	if constexpr (!kWidth) {
		// straight to osc A's pitch
		depth = vqrdmulhq_s32(depth, fm);
		rest = vaddq_s32(vqrdmulhq_s32(rest, fm), unity);
	}
	uint32x4_t inc = vdupq_n_u32(b.inc[0]);
	uint32x4_t w = vld1q_u32(b.width);
	const uint32x4_t dW = vdupq_n_u32(step * 4);
	uint32x4_t before = vdupq_n_u32(b.phase[-1]);
	uint32x4_t last = before;
	if constexpr (!kFreq) {
		before = vmlsq_n_u32(before, uint32x4_t{3, 2, 1, 0}, k.base);
		last = before;
	}
	// Eight at a time, each step for both fours, as every one waits on the step before
	for (int32_t i = 0; i < b.n; i += 8) {
		int32x4_t m = vld1q_s32(sawB + i), m2 = vld1q_s32(sawB + i + 4);
		int32x4_t heard = m, heard2 = m2;
		if constexpr (kTwo) {
			const int32x4_t other = vld1q_s32(pulseB + i), other2 = vld1q_s32(pulseB + i + 4);
			heard = vaddq_s32(m, other);
			heard2 = vaddq_s32(m2, other2);
			m = vsubq_s32(m, other);
			m2 = vsubq_s32(m2, other2);
		}
		m = vqrdmulhq_s32(vqshlq_n_s32(m, 2), depth);
		m2 = vqrdmulhq_s32(vqshlq_n_s32(m2, 2), depth);
		heard = vqrdmulhq_s32(vshlq_n_s32(heard, 2), gB);
		heard2 = vqrdmulhq_s32(vshlq_n_s32(heard2, 2), gB);
		m = vaddq_s32(m, rest);
		m2 = vaddq_s32(m2, rest);
		uint32x4_t w2;
		if constexpr (kWidth) {
			w = vreinterpretq_u32_s32(vqshlq_n_s32(vsubq_s32(knob, m), 6));
			w2 = vreinterpretq_u32_s32(vqshlq_n_s32(vsubq_s32(knob, m2), 6));
		}
		else {
			w2 = vaddq_u32(w, dW);
		}
		uint32x4_t ph, ph2, inc2 = inc;
		if constexpr (kFreq) {
			if constexpr (kWidth) {
				m = vqrdmulhq_s32(m, fm);
				m2 = vqrdmulhq_s32(m2, fm);
				m = vaddq_s32(unity, m);
				m2 = vaddq_s32(unity, m2);
			}
			m = vmaxq_s32(m, vreinterpretq_s32_u32(zero));
			m2 = vmaxq_s32(m2, vreinterpretq_s32_u32(zero));
			m = vqrdmulhq_s32(m, base);
			m2 = vqrdmulhq_s32(m2, base);
			inc = vorrq_u32(vreinterpretq_u32_s32(vqshlq_n_s32(m, 6)), one);
			inc2 = vorrq_u32(vreinterpretq_u32_s32(vqshlq_n_s32(m2, 6)), one);
			vst1q_u32(b.inc + i, inc);
			vst1q_u32(b.inc + i + 4, inc2);
			ph = vaddq_u32(inc, vextq_u32(zero, inc, 3));
			ph2 = vaddq_u32(inc2, vextq_u32(zero, inc2, 3));
			ph = vaddq_u32(ph, vextq_u32(zero, ph, 2));
			ph2 = vaddq_u32(ph2, vextq_u32(zero, ph2, 2));
			ph = vaddq_u32(ph, before);
			ph2 = vaddq_u32(ph2, vdupq_lane_u32(vget_high_u32(ph), 1));
			before = vdupq_lane_u32(vget_high_u32(ph2), 1);
		}
		else {
			// its pitch holds: before is the four samples before
			ph = vaddq_u32(before, vdupq_n_u32(k.base * 4));
			ph2 = vaddq_u32(ph, vdupq_n_u32(k.base * 4));
			before = ph2;
		}
		vst1q_u32(b.phase + i, ph);
		vst1q_u32(b.phase + i + 4, ph2);
		const int32x4_t sph = vreinterpretq_s32_u32(ph), sph2 = vreinterpretq_s32_u32(ph2);
		int32x4_t x = vreinterpretq_s32_u32(zero), y = x;
		if constexpr (kSaw) {
			x = vqrdmulhq_s32(sph, gs);
			y = vqrdmulhq_s32(sph2, gs);
		}
		// (flags negative until they're bytes)
		uint32x4_t flag = vcltq_s32(sph, vreinterpretq_s32_u32(vextq_u32(last, ph, 3)));
		uint32x4_t flag2 = vcltq_s32(sph2, vreinterpretq_s32_u32(vextq_u32(ph, ph2, 3)));
		last = ph2;
		if constexpr (kPulse) {
			vst1q_u32(b.width + i, w);
			vst1q_u32(b.width + i + 4, w2);
			const int32x4_t over = vreinterpretq_s32_u32(vcltq_s32(sph, vreinterpretq_s32_u32(w)));
			const int32x4_t over2 = vreinterpretq_s32_u32(vcltq_s32(sph2, vreinterpretq_s32_u32(w2)));
			// phase - width < inc
			const uint32x4_t rise = vcltq_u32(vsubq_u32(ph, w), inc), rise2 = vcltq_u32(vsubq_u32(ph2, w2), inc2);
			flag = vaddq_u32(flag, vaddq_u32(rise, rise));
			flag2 = vaddq_u32(flag2, vaddq_u32(rise2, rise2));
			x = kSaw ? vaddq_s32(x, veorq_s32(gp, over)) : veorq_s32(gp, over);
			y = kSaw ? vaddq_s32(y, veorq_s32(gp, over2)) : veorq_s32(gp, over2);
			if constexpr (!kWidth) {
				w = vaddq_u32(w2, dW);
			}
		}
		const int16x8_t both =
		    vcombine_s16(vmovn_s32(vreinterpretq_s32_u32(flag)), vmovn_s32(vreinterpretq_s32_u32(flag2)));
		vst1_u8(flags + i, vreinterpret_u8_s8(vneg_s8(vmovn_s16(both))));
		vst1q_s32(b.mix + i, vaddq_s32(x, vshlq_n_s32(heard, 1)));
		vst1q_s32(b.mix + i + 4, vaddq_s32(y, vshlq_n_s32(heard2, 1)));
	}
}

/// first, first + step...
[[gnu::always_inline]] inline void fillRamp(uint32_t* out, int32_t n, uint32_t first, uint32_t step) {
	uint32x4_t w = vmlaq_n_u32(vdupq_n_u32(first), uint32x4_t{0, 1, 2, 3}, step);
	const uint32x4_t d = vdupq_n_u32(step * 4);
	for (int32_t i = 0; i < n; i += 4) {
		vst1q_u32(out + i, w);
		w = vaddq_u32(w, d);
	}
}

void bentEdges(const Bent& b, const uint8_t* flags) {
	auto edgesOf = [&](uint32_t four, int32_t k) {
		for (; four != 0 && k < b.n; k++, four >>= 8) {
			if ((four & 1) != 0) {
				addEdge(b.mix, k, past(b.phase[k] - kHalfCycle, b.inc[k]), b.saw + b.pulse);
			}
			if ((four & 2) != 0) {
				addEdge(b.mix, k, past(b.phase[k] - b.width[k], b.inc[k]), -b.pulse);
			}
		}
	};
	const auto* fours = reinterpret_cast<const uint32_t*>(flags);
	for (int32_t i = 0; i < b.n; i += 8, fours += 2) {
		if ((fours[0] | fours[1]) != 0) [[unlikely]] {
			edgesOf(fours[0], i);
			edgesOf(fours[1], i + 4);
		}
	}
}

/// A pulse width (or phase), -1 to 1, as a phase
[[gnu::always_inline]] inline uint32_t phaseOf(float x) {
	return static_cast<uint32_t>(static_cast<int32_t>(std::clamp(x, -1.f, 0.99999994f) * 2147483648.f));
}

constexpr auto kEqWhole = static_cast<int32_t>(kEq * 2147483648.f); ///< 1 = 2^31
/// Amplitudes the plain way has room for: up to four ramps that come to 5 times it, x 2^32
constexpr int32_t kLoudest = 400000000;

/// The oscillators' phases to where the line has got to, and an end to it
inline void endLine(Voice& v) {
	const int32_t ran = v.plain.ran;
	v.phaseA += v.incA * static_cast<uint32_t>(ran);
	v.phaseB += v.incB * static_cast<uint32_t>(ran);
	v.pitchAge += ran;
	v.plain.ran = v.plain.until = 0;
}

/// What the mix's last sample comes to by its ramps alone
[[gnu::cold]] int32_t plainMix(const Voice& v) {
	const Plain& p = v.plain;
	int32_t sum = 0;
	for (int32_t i = 0; i < 4; i++) {
		const uint32_t phase = ((i < 2) ? v.phaseA : v.phaseB) + p.from[i] + kHalfCycle;
		sum += multiply_32x32_rshift32_rounded(p.level[i] * 2, static_cast<int32_t>(phase));
	}
	return sum;
}

/// Back to where every other way of rendering can go on from
[[gnu::cold, gnu::noinline]] void leavePlain(Voice& v) {
	endLine(v);
	if (v.plain.in) {
		v.last += plainMix(v);
		v.plain.in = false;
	}
}

/// Ready the plain way, if this voice can be played by it now
[[gnu::cold, gnu::noinline]] bool makePlain(Voice& v) {
	const Settings& s = v.settings;
	Plain& p = v.plain;
	// (steps have to stay under half a cycle)
	constexpr uint32_t kTop = 0x70000000u;
	if (!v.still || v.pwA != s.pwA || v.pwB != s.pwB || (v.tailSaw | v.tailPulse) != 0 || v.incA < 4 || v.incA >= kTop
	    || v.incB >= kTop) {
		return false;
	}
	const bool b = s.mixB != 0 && v.incB != 0;
	if (b != p.b) [[unlikely]] {
		leavePlain(v);
		p.b = b;
		p.atFor = INT32_MIN;
	}
	p.ready = true;
	p.sync = s.sync && v.incB != 0;
	p.level = {s.sawA + s.pulseA, -s.pulseA, b ? s.sawB + s.pulseB : 0, b ? -s.pulseB : 0};
	for (int32_t i = 0; i < 4; i++) {
		// 2^27 to 2^30, less the EQ's part
		p.gain[i] = multiply_32x32_rshift32_rounded(p.level[i], static_cast<int32_t>((1.f - kEq) * 2147483648.f)) << 4;
	}
	p.from = {kHalfCycle, 0u - s.pwA, kHalfCycle, 0u - s.pwB};
	// On a straight ramp, taking off kEq of the sample before scales it by 1 - kEq and leaves a DC of kEq steps. The
	// DC finish() takes off is 1 - kEq steps. So all it does is to make the ramp this much less than a step late.
	constexpr auto kAhead = static_cast<uint32_t>(kEq / (1.f - kEq) * 4294967296.f);
	p.aheadA = mulHigh(v.incA, kAhead) + kHalfCycle;
	p.aheadB = mulHigh(v.incB, kAhead) + kHalfCycle;
	if (v.recipAFor != v.incA) {
		v.recipAFor = v.incA;
		v.recipA = recipFor(v.incA);
	}
	return true;
}

/// Start the line all the ramps add up to, up to the next wrap of any of them (or a little short of it)
[[gnu::noinline]] void startLine(Voice& v, int32_t amplitude) {
	Plain& p = v.plain;
	if (amplitude != p.atFor) {
		p.atFor = amplitude;
		for (int32_t i = 0; i < 4; i++) {
			p.at[i] = multiply_32x32_rshift32_rounded(p.gain[i], amplitude) << 3;
		}
	}
	uint64_t line = 1u << 31, step = 0; // (halves round up)
	uint32_t until = 1u << 20;
	auto ramp = [&](int32_t i, uint32_t phase, uint32_t inc, uint32_t recip, uint32_t ahead) {
		const uint32_t at = phase + p.from[i];
		line += static_cast<uint64_t>(static_cast<int64_t>(p.at[i]) * static_cast<int32_t>(at + ahead));
		step += static_cast<uint64_t>(static_cast<int64_t>(p.at[i]) * static_cast<int32_t>(inc));
		until = std::min(until, mulHigh(~at, recip) >> (30 - __builtin_clz(inc)));
	};
	ramp(0, v.phaseA, v.incA, v.recipA, p.aheadA);
	if (p.level[1] != 0) {
		ramp(1, v.phaseA, v.incA, v.recipA, p.aheadA);
	}
	if (p.level[2] != 0 || p.sync) {
		ramp(2, v.phaseB, v.incB, v.recipB, p.aheadB);
		if (p.level[3] != 0) {
			ramp(3, v.phaseB, v.incB, v.recipB, p.aheadB);
		}
	}
	p.line = line;
	p.step = step;
	// (the reciprocals are good to a part in 2^22)
	until -= std::min<uint32_t>(until, 1 + (until >> 20));
	p.until = ((v.last | v.tail) == 0) ? static_cast<int32_t>(until) : 0;
	const auto one = static_cast<int32_t>(step >> 32), four = static_cast<int32_t>((step << 2) >> 32);
	p.steps = {0, one, one * 2, one * 3, four, four, four, four};
}

/// The next n samples of it, into the voice buffer
[[gnu::always_inline]] inline void addLine(Plain& p, int32_t* out, int32_t n) {
	const int32x4_t four = vld1q_s32(&p.steps[4]);
	int32x4_t x = vaddq_s32(vdupq_n_s32(static_cast<int32_t>(p.line >> 32)), vld1q_s32(p.steps.data()));
	int32x4_t y = vaddq_s32(x, four);
	const int32x4_t eight = vshlq_n_s32(four, 1);
	p.ran += n;
	p.line += p.step * static_cast<uint32_t>(n);
	for (const int32_t* eights = out + (n & ~7); out != eights; out += 8) {
		const int32x4_t o = vld1q_s32(out), o2 = vld1q_s32(out + 4);
		vst1q_s32(out, vqaddq_s32(o, x));
		vst1q_s32(out + 4, vqaddq_s32(o2, y));
		x = vaddq_s32(x, eight);
		y = vaddq_s32(y, eight);
	}
	if ((n & 4) != 0) {
		vst1q_s32(out, vqaddq_s32(vld1q_s32(out), x));
		x = y;
		out += 4;
	}
	for (n &= 3; n > 0; n--, out++) {
		vst1q_lane_s32(out, vqaddq_s32(vld1q_dup_s32(out), x), 0);
		x = vextq_s32(x, x, 1);
	}
}

/// One ramp (or two of the same pitch), at an amplitude that moves, into the voice buffer. a and b: their first
/// samples; gains: theirs; amps: the amplitude's first four.
template <bool kTwo>
[[gnu::noinline]] void addRamps(int32_t* out, int32_t n, uint32_t inc, uint32_t a, uint32_t b, const int32_t* gains2,
                                int32x4_t amps, int32_t dAmp) {
	const uint32x4_t along = vmulq_n_u32(uint32x4_t{0, 1, 2, 3}, inc);
	int32x4_t x = vreinterpretq_s32_u32(vaddq_u32(vdupq_n_u32(a), along)), y = x;
	const int32x4_t d = vreinterpretq_s32_u32(vdupq_n_u32(inc * 4)), dAmps = vshlq_n_s32(vdupq_n_s32(dAmp), 2);
	const int32x2_t gains = vld1_s32(gains2);
	int32x4_t gx = vshlq_n_s32(vqrdmulhq_lane_s32(amps, gains, 0), 1), gy = gx;
	const int32x4_t dgx = vshlq_n_s32(vqrdmulhq_lane_s32(dAmps, gains, 0), 1);
	int32x4_t dgy = dgx;
	if constexpr (kTwo) {
		y = vreinterpretq_s32_u32(vaddq_u32(vdupq_n_u32(b), along));
		gy = vshlq_n_s32(vqrdmulhq_lane_s32(amps, gains, 1), 1);
		dgy = vshlq_n_s32(vqrdmulhq_lane_s32(dAmps, gains, 1), 1);
	}
	auto next = [&]() __attribute__((always_inline)) {
		int32x4_t sum = vqrdmulhq_s32(x, gx);
		x = vaddq_s32(x, d);
		gx = vaddq_s32(gx, dgx);
		if constexpr (kTwo) {
			sum = vaddq_s32(sum, vqrdmulhq_s32(y, gy));
			y = vaddq_s32(y, d);
			gy = vaddq_s32(gy, dgy);
		}
		return sum;
	};
	for (; n >= 8; n -= 8, out += 8) {
		const int32x4_t s = next();
		const int32x4_t s2 = next();
		const int32x4_t o = vld1q_s32(out), o2 = vld1q_s32(out + 4);
		vst1q_s32(out, vqaddq_s32(o, s));
		vst1q_s32(out + 4, vqaddq_s32(o2, s2));
	}
	for (; n > 0; n -= 4, out += 4) {
		int32x4_t s = next();
		if (n >= 4) [[likely]] {
			vst1q_s32(out, vqaddq_s32(vld1q_s32(out), s));
			continue;
		}
		for (int32_t i = 0; i < n; i++) {
			vst1q_lane_s32(out + i, vqaddq_s32(vld1q_dup_s32(out + i), s), 0);
			s = vextq_s32(s, s, 1);
		}
	}
}

/// The plain way's buffers where a ramp wraps or the amplitude moves
[[gnu::noinline]] void plainRamps(Voice& v, int32_t* out, int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	const Plain& p = v.plain;
	const int32x4_t amps = vmlaq_n_s32(vdupq_n_s32(amplitude), int32x4_t{1, 2, 3, 4}, amplitudeIncrement);
	// Add x (1 = 2^27) to sample k
	auto put = [out, n, amplitude, amplitudeIncrement](int32_t k, int32_t x) __attribute__((noinline)) {
		if (k < n) {
			const int64_t y = static_cast<int64_t>(x) * (amplitude + (k + 1) * amplitudeIncrement);
			out[k] = add_saturate(out[k], static_cast<int32_t>(y >> 27));
		}
	};
	// What edges add to the mix goes through the EQ here, on the one or two samples after
	auto eq = [](int32_t x) { return multiply_32x32_rshift32_rounded(x, kEqWhole) << 1; };
	int32_t last = v.last, tail = v.tail;
	if ((last | tail) != 0) {
		put(0, tail - eq(last));
		put(1, -eq(tail));
	}
	last = (n == 1) ? tail : 0;
	tail = 0;
	for (int32_t osc = 0; osc < 4; osc += 2) {
		if (osc != 0 && p.level[osc] == 0) {
			break;
		}
		const uint32_t inc = (osc == 0) ? v.incA : v.incB, phase = (osc == 0) ? v.phaseA : v.phaseB;
		const uint32_t ahead = (osc == 0) ? p.aheadA : p.aheadB, recip = (osc == 0) ? v.recipA : v.recipB;
		const uint32_t in = phase + ahead;
		(p.level[osc + 1] != 0 ? addRamps<true> : addRamps<false>)(out, n, inc, in + p.from[osc], in + p.from[osc + 1],
		                                                           &p.gain[osc], amps, amplitudeIncrement);
		// Where stock would play its saw as a plain ramp for the load there is, so does this. It then wraps as late as
		// its edges are on average: the same level, and nothing to hear where it changes over.
		if (AudioEngine::cpuDireness > 0 && (cpu_meter::variant & cpu_meter::kKeepSmooth) == 0
		    && deluge::dsp::getTableNumber(inc).first < AudioEngine::cpuDireness + 6) {
			continue;
		}
		const uint32_t late = inc - (ahead - kHalfCycle);
		for (int32_t i = osc; i < osc + 2; i++) {
			const int32_t level = p.level[i];
			if (level == 0) {
				continue;
			}
			const uint32_t before = phase + p.from[i];
			forEachWrap(before, inc, recip, n, [&](int32_t k, int32_t x) {
				const int32_t y = kX - x;
				const int32_t high = -mulX(level, mulX(x, x)); // less 2 x level
				const int32_t e = high + 2 * level, e2 = mulX(level, mulX(y, y));
				// The ramp in the voice buffer may still have to wrap
				const uint32_t now = before + inc * static_cast<uint32_t>(k + 1);
				put(k, (now < late) ? high : e - eq(2 * level));
				put(k + 1, e2 - eq(e));
				put(k + 2, -eq(e2));
				if (k >= n - 2) {
					last += (k == n - 1) ? e : e2;
					tail += (k == n - 1) ? e2 : 0;
				}
			});
		}
	}
	v.last = last;
	v.tail = tail;
}

} // namespace

Settings settingsFor(WaveA waveA, WaveB waveB, PolyModDest dest, bool sync, bool keysB, float mixA, float mixB,
                     float noise, float pmEnv, float pmB, float pwA, float pwB, float semitonesB) {
	Settings s{};
	auto level = [](float x) { return static_cast<int32_t>(x * kOne); };
	s.sawA = (waveA != WaveA::PULSE) ? level(mixA) : 0;
	s.pulseA = (waveA != WaveA::SAW) ? level(mixA) : 0;
	s.isSawB = waveB == WaveB::SAW || waveB == WaveB::SAW_TRIANGLE || waveB == WaveB::SAW_PULSE || waveB == WaveB::ALL;
	s.isTriB = waveB == WaveB::TRIANGLE || waveB == WaveB::SAW_TRIANGLE || waveB == WaveB::TRIANGLE_PULSE
	           || waveB == WaveB::ALL;
	s.isPulseB =
	    waveB == WaveB::PULSE || waveB == WaveB::SAW_PULSE || waveB == WaveB::TRIANGLE_PULSE || waveB == WaveB::ALL;
	s.sawB = s.isSawB ? level(mixB * 0.5f) : 0;
	s.pulseB = s.isPulseB ? level(mixB * 0.5f) : 0;
	s.triB = s.isTriB ? level(mixB) : 0;
	s.noise = level(noise * 0.5f);
	s.pwA = phaseOf(pwA);
	s.pwB = phaseOf(pwB);
	s.pmEnv = pmEnv;
	s.pmB = pmB;
	s.semitonesB = semitonesB;
	s.pmFreq = dest != PolyModDest::PW_A;
	s.pmWidth = dest != PolyModDest::FREQ_A && s.pulseA != 0;
	s.sync = sync;
	s.keysB = keysB;
	s.depthB = static_cast<int32_t>(pmB * 0.0625f * 2147483648.f) * (s.isSawB ? 1 : -1);
	s.middleB = pmB * ((s.isSawB ? 0.5f : 0.f) + (s.isPulseB ? 0.5f + 0.5f * pwB : 0.f));
	s.mixB = std::max({s.sawB * 2, s.pulseB * 2, s.triB}) * 2;
	// (a note's own envelope depth can reach four times the knob's)
	s.steadyTo = static_cast<uint32_t>(2.0e9f / (1.f + 0.4f * (4.f * pmEnv + 4.f * pmB)));
	return s;
}

void trigger(Voice& v, float analog, uint32_t seed) {
	auto random = [&seed]() {
		seed = seed * 1664525u + 1013904223u;
		return static_cast<float>(seed >> 8) * (1.f / 8388608.f) - 1.f; // -1 to 1
	};
	// Pro-53's Analog knob: up to about a quarter tone of drift on each oscillator and 10x as much on the poly mod
	// depth (it also drifts the filter, which here is the Deluge's)
	const float tune = (analog > 0.f) ? expf(5.f * analog) * 0.19205f : 0.f;
	v.ratioA = exp2f(0.01f * tune * random() * (1.f / 12.f));
	v.driftB = 0.01f * tune * random();
	v.pmEnvRnd = 1.f + 0.1f * tune * random();
	// Free running oscillators: each note catches them somewhere
	v.phaseA = phaseOf(random() * 0.999f);
	v.phaseB = phaseOf(random() * 0.999f);
	v.tail = v.tailSaw = v.tailPulse = v.last = 0;
	for (uint32_t& s : v.seeds) {
		(void)random();
		s = seed;
	}
	v.started = v.still = false;
	v.rawSwitches.fill(0xFF); // nothing's in settings yet
	v.plain.can = v.plain.ready = v.plain.in = false;
	v.plain.until = v.plain.ran = 0;
	v.baseFor = 0;
	v.recipAFor = 0;
}

/// The controls have moved: settings() works out what to
template <typename F>
[[gnu::always_inline]] inline void useSettings(Voice& v, F settings) {
	if (v.plain.in || v.plain.ran != 0) {
		leavePlain(v);
	}
	new (&v.settings) Settings(settings()); // (straight into place)
	v.plain.can = v.plain.ready = false;
	v.plain.atFor = INT32_MIN;
	v.still = false;
	v.ratioB = exp2f((v.settings.semitonesB + v.driftB) * (1.f / 12.f));
	v.baseFor = 0;
}

/// Both oscillators' phase steps for a pitch, and one over them, together: vibrato or a glide comes by here every
/// buffer
[[gnu::always_inline]] inline void usePitch(Voice& v, uint32_t baseIncrement) {
	v.baseFor = baseIncrement;
	v.plain.ready = false;
	const float32x2_t ratios = vld1_lane_f32(&v.ratioB, vld1_dup_f32(&v.ratioA), 1);
	float32x2_t base = vcvt_f32_u32(vdup_n_u32(baseIncrement));
	if (!v.settings.keysB) {
		base = vset_lane_f32(kMiddleCIncrement, base, 1);
	}
	const float32x2_t top = vdup_n_f32(2147483520.f);
	const float32x2_t f = vmul_f32(base, ratios);
	uint32x2_t inc = vmax_u32(vcvt_u32_f32(vmin_f32(f, top)), uint32x2_t{0, 4});
	// At or past the sample rate's half osc B stops
	inc = vbic_u32(inc, vand_u32(vcge_f32(f, top), uint32x2_t{0, 0xFFFFFFFFu}));
	// recipFor(), for both
	const float32x2_t scaled = vcvt_f32_u32(vshl_u32(inc, vreinterpret_s32_u32(vclz_u32(inc))));
	float32x2_t recip = vrecpe_f32(scaled);
	recip = vmul_f32(recip, vrecps_f32(scaled, recip));
	recip = vmul_f32(recip, vrecps_f32(scaled, recip));
	const uint32x2_t recips = vcvt_u32_f32(vmul_n_f32(recip, 4611686018427387904.f));
	vst1_lane_u32(&v.incA, inc, 0);
	vst1_lane_u32(&v.recipAFor, inc, 0);
	vst1_lane_u32(&v.incB, inc, 1);
	vst1_lane_u32(&v.recipA, recips, 0);
	vst1_lane_u32(&v.recipB, recips, 1);
}

/// render() when no knob moves and nothing bends osc A inside the buffer, as most of the time: straight runs, from sync
/// to sync if osc B restarts it
[[gnu::hot, gnu::noinline]] static void renderStraight(Voice& v, uint32_t incA, uint32_t pwTarget, int32_t dPwA,
                                                       bool sync, int32_t* out, int32_t n, int32_t amplitude,
                                                       int32_t amplitudeIncrement) {
	const Settings& s = v.settings;
	alignas(16) int32_t mix[kRoom];
	if (incA != v.recipAFor) {
		v.recipAFor = incA;
		v.recipA = recipFor(incA);
	}
	const Ramps rampsB{v.phaseB, v.incB, v.phaseB - v.pwB + kHalfCycle, v.incB};
	const Gains toA{s.sawA + s.pulseA, s.pulseA, 0};
	auto widthAt = [&](int32_t k) { return v.pwA + static_cast<uint32_t>(dPwA) * static_cast<uint32_t>(k + 1); };
	// Osc A from sample k on, phase being the sample before's
	auto rampsFrom = [&](uint32_t phase, int32_t k) {
		return Ramps{phase, incA, phase - widthAt(k - 1) + kHalfCycle, incA - static_cast<uint32_t>(dPwA)};
	};

	struct Restart {
		int32_t k, x;
		uint32_t before, now;
	};
	std::array<Restart, kMaxRampSamples> restarts;
	int32_t num = 0, at = 0;
	uint32_t phase = v.phaseA; // the sample before at's
	if (sync) {
		forEachWrap(rampsB.phase ^ kHalfCycle, rampsB.inc, v.recipB, n, [&](int32_t k, int32_t x) {
			const uint32_t before = phase + incA * static_cast<uint32_t>(k - at);
			const uint32_t now = kHalfCycle + (mulHigh(incA, static_cast<uint32_t>(x)) << 2);
			restarts[num++] = {k, x, before, now};
			phase = now - incA;
			at = k;
		});
	}
	// The waves: each run over the end of the one before
	const Gains toB{s.sawB + s.pulseB, s.pulseB, s.triB};
	// One restart is usual: osc B then goes in with osc A's runs
	const bool heardB = s.mixB != 0 && v.incB != 0;
	const bool both = heardB && num < 2 && (toB.tri == 0 || (toA.pulse != 0 && toB.pulse != 0));
	auto run = [&](int32_t k, int32_t end, uint32_t phase) {
		if (both) {
			const auto on = static_cast<uint32_t>(k);
			fillBothFor(
			    mix + k, end - k, rampsFrom(phase, k), toA,
			    {rampsB.phase + rampsB.inc * on, rampsB.inc, rampsB.pulse + rampsB.pulseInc * on, rampsB.pulseInc},
			    toB);
		}
		else {
			fillFor<false>(mix + k, end - k, rampsFrom(phase, k), toA, {});
		}
	};
	run(0, (num != 0) ? restarts[0].k : n, v.phaseA);
	for (int32_t i = 0; i < num; i++) {
		const Restart& r = restarts[i];
		const int32_t end = (i + 1 < num) ? restarts[i + 1].k : n;
		run(r.k, end, r.now - incA);
	}
	mix[0] += v.tail;
	if ((v.tailSaw | v.tailPulse) != 0) {
		mix[0] += multiply_32x32_rshift32((v.tailSaw + v.tailPulse) << 2, s.mixB) << 2; // Osc B's last edge
		v.tailSaw = v.tailPulse = 0;
	}
	mix[n] = 0;
	if (heardB) {
		if (!both) {
			fillFor<true>(mix, n, rampsB, toB, {});
			mix[n] = 0;
		}
		addEdges(mix, n, rampsB, v.recipB, toB);
	}
	// Osc A's edges, by itself and restarted
	uint32_t from = v.phaseA;
	int32_t start = 0;
	for (int32_t i = 0; i < num; i++) {
		const Restart& r = restarts[i];
		addEdges(mix + start, r.k - start, rampsFrom(from, start), v.recipA, toA);
		from = syncAt(mix, s.sawA, s.pulseA, incA, widthAt(r.k), r.before, r.k, r.x);
		start = r.k + 1;
	}
	addEdges(mix + start, n - start, rampsFrom(from, start), v.recipA, toA);
	v.phaseA = from + incA * static_cast<uint32_t>(n - start);
	v.tail = mix[n];

	// (as render()'s)
	int32_t dc = multiply_32x32_rshift32(s.sawA, static_cast<int32_t>(incA)) << 1;
	dc += multiply_32x32_rshift32(s.sawB, static_cast<int32_t>(v.incB)) << 1;
	dc -= multiply_32x32_rshift32(dc, static_cast<int32_t>(kEq * 2147483648.f)) << 1;
	(s.noise != 0 ? finish<true> : finish<false>)(v, mix, n, dc, 0, s.noise, out, amplitude, amplitudeIncrement);
	v.phaseB += v.incB * static_cast<uint32_t>(n);
	v.pwA = pwTarget;
}

/// render() when osc B bends osc A sample by sample and no knob moves
[[gnu::hot, gnu::noinline]] static void renderBent(Voice& v, uint32_t incA, uint32_t pwTarget, float rest, int32_t* out,
                                                   int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	const Settings& s = v.settings;
	alignas(16) int32_t mix[kRoom], first[kRoom], second[kRoom];
	alignas(16) uint32_t inc[kRoom], width[kRoom], phases[kRoom + 4];
	alignas(16) uint8_t flags[kRoom];
	// Osc B by itself, at half its level: its saw, and its pulse and triangle (poly mod hears those upside down)
	constexpr auto kHalf = static_cast<int32_t>(kOne * 0.5f);
	const Ramps rampsB{v.phaseB, v.incB, v.phaseB - v.pwB + kHalfCycle, v.incB};
	auto wave = [&](int32_t* to, Gains g, int32_t& tail) {
		fillFor<false>(to, n, rampsB, g, {});
		to[0] += tail;
		to[n] = 0;
		addEdges(to, n, rampsB, v.recipB, g);
		tail = to[n];
	};
	const bool pt = s.isPulseB || s.isTriB, two = pt && s.isSawB;
	if (s.isSawB) {
		wave(first, {kHalf, 0, 0}, v.tailSaw);
	}
	if (pt) {
		const int32_t pulse = s.isPulseB ? kHalf : 0;
		wave(two ? second : first, {pulse, pulse, s.isTriB ? 2 * kHalf : 0}, v.tailPulse);
	}

	const Bent b{v, n, mix, phases + 4, inc, width, s.sawA, s.pulseA, 0, 0};
	b.phase[-1] = v.phaseA;
	const Bend k{s.depthB, static_cast<int32_t>(std::min(rest, 40.f) * 33554432.f), s.pmFreq ? v.incA : incA,
	             static_cast<int32_t>(s.pwA) >> 6};
	int32_t dc = 0;
	// The loop for these waves
	auto run = [&]<bool kFreq, bool kWidth>(uint32_t step) __attribute__((always_inline)) {
		if (two) {
			bentAtOnce<kFreq, kWidth, true, true, true>(b, first, second, k, s.mixB, step, flags);
		}
		else if (s.sawA != 0) {
			bentAtOnce<kFreq, kWidth, true, true, false>(b, first, second, k, s.mixB, step, flags);
		}
		else {
			bentAtOnce<kFreq, kWidth, false, true, false>(b, first, second, k, s.mixB, step, flags);
		}
	};
	if (s.pmWidth) {
		if (s.pmFreq) {
			run.template operator()<true, true>(0);
		}
		else {
			fillRamp(inc, n, incA, 0);
			run.template operator()<false, true>(0);
		}
	}
	else if (s.pulseA != 0) {
		const int32_t step = (pwTarget != v.pwA) ? rampStep(0, static_cast<int32_t>(pwTarget - v.pwA), n) : 0;
		fillRamp(width, 4, v.pwA + static_cast<uint32_t>(step), static_cast<uint32_t>(step));
		run.template operator()<true, false>(static_cast<uint32_t>(step));
	}
	else {
		(two ? bentAtOnce<true, false, true, false, true>
		     : bentAtOnce<true, false, true, false, false>)(b, first, second, k, s.mixB, 0, flags);
	}
	if (s.pulseA != 0) {
		// The pulse's DC, by its knob
		dc = -(multiply_32x32_rshift32(s.pulseA, static_cast<int32_t>(s.pwA)) << 1);
	}
	const int32_t pulseDc = dc;
	v.phaseA = b.phase[n - 1];
	mix[0] += v.tail;
	mix[n] = 0;
	bentEdges(b, flags);
	v.tail = mix[n];

	// (as render()'s)
	dc += multiply_32x32_rshift32(s.sawA, static_cast<int32_t>(incA)) << 1;
	dc += multiply_32x32_rshift32(s.sawB, static_cast<int32_t>(v.incB)) << 1;
	dc -= multiply_32x32_rshift32(dc, static_cast<int32_t>(kEq * 2147483648.f)) << 1;
	(s.noise != 0 ? finish<true> : finish<false>)(v, mix, n, dc, pulseDc, s.noise, out, amplitude, amplitudeIncrement);
	v.phaseB += v.incB * static_cast<uint32_t>(n);
	v.pwA = pwTarget;
}

/// addEdges(), once for all the places renderAny() needs it
[[gnu::noinline]] static void addEdgesHere(int32_t* out, int32_t n, const Ramps& r, uint32_t recip, const Gains& g) {
	addEdges(out, n, r, recip, g);
}

/// render() for everything the plain way doesn't do
[[gnu::hot, gnu::noinline]] static void renderAny(Voice& v, int32_t* out, int32_t n,
                                                  int32_t amplitude, int32_t amplitudeIncrement) {
	const Settings& s = v.settings;
	// Poly mod from the envelope: once a buffer
	uint32_t incA = v.incA;
	uint32_t pwTarget = s.pwA;
	float modEnv = 0.f;
	if (s.pmEnv > 0.f) {
		const float env = (static_cast<float>(v.env) * (1.f / 4294967296.f)) + 0.5f;
		modEnv = s.pmEnv * env * v.pmEnvRnd;
		if (s.pmFreq) {
			incA =
			    static_cast<uint32_t>(std::clamp(static_cast<float>(incA) * (1.f + 0.4f * modEnv), 1.f, 2147483520.f));
		}
		if (s.pmWidth) {
			pwTarget = phaseOf(static_cast<float>(static_cast<int32_t>(s.pwA)) * (1.f / 2147483648.f) - modEnv);
		}
	}
	const bool runB = v.incB != 0;
	bool bends = runB && s.pmB > 0.f && (s.pmFreq || s.pmWidth);
	// Where osc B's middle bends it to, and the envelope
	float rest = 0.f;
	if (bends) {
		rest = modEnv + s.middleB;
	}
	if (bends && v.incB < kSlowB) {
		bends = false;
		const uint32_t end = v.phaseB + v.incB * static_cast<uint32_t>(n);
		const auto ramp = static_cast<float>(static_cast<int32_t>(end));
		float b = s.isSawB ? 0.5f * ramp : 0.f;
		if (s.isPulseB) {
			b -= 0.5f * (ramp - static_cast<float>(static_cast<int32_t>(end - s.pwB + kHalfCycle)));
		}
		if (s.isTriB) {
			b -= std::abs(ramp) - 1073741824.f;
		}
		const float m = std::min(rest, 40.f) + s.pmB * b * (1.f / 2147483648.f);
		if (s.pmFreq) {
			incA = static_cast<uint32_t>(std::clamp(static_cast<float>(v.incA) * (1.f + 0.4f * m), 1.f, 2147483520.f));
		}
		if (s.pmWidth) {
			pwTarget = phaseOf(static_cast<float>(static_cast<int32_t>(s.pwA)) * (1.f / 2147483648.f) - m);
		}
	}
	incA = std::max<uint32_t>(incA, 4);
	// Sync only needs its own way in the buffers osc B wraps in
	const bool sync =
	    runB && s.sync
	    && static_cast<uint64_t>(v.phaseB ^ kHalfCycle) + static_cast<uint64_t>(v.incB) * n > 0xFFFFFFFFull;
	if (bends && !sync && v.still && v.pwB == s.pwB && v.incA < s.steadyTo) {
		return renderBent(v, incA, pwTarget, rest, out, n, amplitude, amplitudeIncrement);
	}
	if (!bends && v.still && v.pwB == s.pwB && incA < 0x70000000u) [[likely]] {
		// (osc A's width has to move slower than its phase)
		const int32_t dPwA = (pwTarget != v.pwA) ? rampStep(0, static_cast<int32_t>(pwTarget - v.pwA), n) : 0;
		if (s.pulseA == 0 || static_cast<uint32_t>(std::abs(dPwA)) <= (incA >> 2)) {
			return renderStraight(v, incA, pwTarget, dPwA, sync, out, n, amplitude, amplitudeIncrement);
		}
	}

	const std::array<int32_t, 5> to = {s.sawA, s.pulseA, s.sawB, s.pulseB, s.triB};
	if (!v.started) {
		v.started = true;
		v.levels = to;
		v.pwA = pwTarget;
		v.pwB = s.pwB;
	}
	// Levels and widths ramp across the buffer, as Pro-54 smooths its knobs. Most buffers nothing moves.
	std::array<int32_t, 5> from, d;
	const bool moving = !v.still;
	if (moving) [[unlikely]] {
		for (int32_t i = 0; i < 5; i++) {
			d[i] = rampStep(v.levels[i], to[i], n);
			from[i] = to[i] - d[i] * n;
		}
	}
	const int32_t dPwA = (pwTarget != v.pwA) ? rampStep(0, static_cast<int32_t>(pwTarget - v.pwA), n) : 0;
	const int32_t dPwB = (s.pwB != v.pwB)
	                         ? std::clamp(rampStep(0, static_cast<int32_t>(s.pwB - v.pwB), n),
	                                      -static_cast<int32_t>(v.incB >> 2), static_cast<int32_t>(v.incB >> 2))
	                         : 0;

	const bool usePulseA = (to[PULSE_A] | v.levels[PULSE_A]) != 0; // (v.levels are to when still)
	// The plain way needs osc A's width to move slower than its phase, and the phase to hold its step
	const bool plain =
	    !bends && !sync && incA < 0x70000000u && (!usePulseA || static_cast<uint32_t>(std::abs(dPwA)) <= (incA >> 2));

	alignas(16) int32_t mix[kRoom];
	const Ramps rampsB{v.phaseB, v.incB, v.phaseB - v.pwB + kHalfCycle, v.incB - static_cast<uint32_t>(dPwB)};
	const bool heardB =
	    runB && (to[SAW_B] | to[PULSE_B] | to[TRI_B] | v.levels[SAW_B] | v.levels[PULSE_B] | v.levels[TRI_B]) != 0;
	int32_t dc = 0, pulseDc = 0;

	if (plain) {
		if (incA != v.recipAFor) {
			v.recipAFor = incA;
			v.recipA = recipFor(incA);
		}
		const Ramps rampsA{v.phaseA, incA, v.phaseA - v.pwA + kHalfCycle, incA - static_cast<uint32_t>(dPwA)};
		const Gains toA{to[SAW_A] + to[PULSE_A], to[PULSE_A], 0};
		const Gains toB{to[SAW_B] + to[PULSE_B], to[PULSE_B], to[TRI_B]};
		if (moving) {
			fillFor<false>(mix, n, rampsA, {from[SAW_A] + from[PULSE_A], from[PULSE_A], 0},
			               {d[SAW_A] + d[PULSE_A], d[PULSE_A], 0});
		}
		else {
			fillFor<false>(mix, n, rampsA, toA, {});
		}
		mix[0] += v.tail;
		if ((v.tailSaw | v.tailPulse) != 0) {
			// Osc B's last edge, from the bent way
			const int32_t mixB = std::max({v.levels[SAW_B] * 2, v.levels[PULSE_B] * 2, v.levels[TRI_B]});
			mix[0] += multiply_32x32_rshift32((v.tailSaw + v.tailPulse) << 2, mixB * 2) << 2;
		}
		mix[n] = 0;
		if (heardB) {
			if (moving) {
				fillFor<true>(mix, n, rampsB, {from[SAW_B] + from[PULSE_B], from[PULSE_B], from[TRI_B]},
				              {d[SAW_B] + d[PULSE_B], d[PULSE_B], d[TRI_B]});
			}
			else {
				fillFor<true>(mix, n, rampsB, toB, {});
			}
			mix[n] = 0;
			addEdgesHere(mix, n, rampsB, v.recipB, toB);
		}
		addEdgesHere(mix, n, rampsA, v.recipA, toA);
		v.phaseA += incA * static_cast<uint32_t>(n);
		v.tailSaw = v.tailPulse = 0;
	}
	else {
		if (!moving) {
			from = to;
			d = {};
		}
		alignas(16) int32_t sawB[kRoom], pulseB[kRoom];
		alignas(16) uint32_t inc[kRoom], width[kRoom], phases[kRoom + 4];
		alignas(16) uint8_t flags[kRoom];
		// Osc B by itself: its saw, and its pulse and triangle (poly mod hears those upside down)
		const bool pt = runB && (s.isPulseB || s.isTriB);
		const bool saw = runB && s.isSawB;
		constexpr auto kHalf = static_cast<int32_t>(kOne * 0.5f);
		if (saw) {
			fillFor<false>(sawB, n, rampsB, {kHalf, 0, 0}, {});
			sawB[0] += v.tailSaw;
			sawB[n] = 0;
			addEdgesHere(sawB, n, rampsB, v.recipB, {kHalf, 0, 0});
			v.tailSaw = sawB[n];
		}
		else {
			v.tailSaw = 0;
		}
		const Gains gPt{s.isPulseB ? kHalf : 0, s.isPulseB ? kHalf : 0, s.isTriB ? 2 * kHalf : 0};
		if (pt) {
			fillFor<false>(pulseB, n, rampsB, gPt, {});
			pulseB[0] += v.tailPulse;
			pulseB[n] = 0;
			addEdgesHere(pulseB, n, rampsB, v.recipB, gPt);
			v.tailPulse = pulseB[n];
		}
		else {
			v.tailPulse = 0;
		}

		const bool bendFreq = bends && s.pmFreq, bendWidth = bends && s.pmWidth;
		if (!bendFreq) {
			fillRamp(inc, n, incA, 0);
		}
		if (!bendWidth && usePulseA) {
			fillRamp(width, n, v.pwA + static_cast<uint32_t>(dPwA), static_cast<uint32_t>(dPwA));
		}
		uint32_t* phase = phases + 4;
		phase[-1] = v.phaseA;
		const Bent b{v, n, mix, phase, inc, width, to[SAW_A], to[PULSE_A], d[SAW_A], d[PULSE_A]};
		constexpr float kMod = 33554432.f;
		Bend k{static_cast<int32_t>(s.pmB * 0.0625f * 2147483648.f), static_cast<int32_t>(std::min(rest, 40.f) * kMod),
		       bendFreq ? v.incA : incA, static_cast<int32_t>(s.pwA) >> 6};
		// Only a high note bent up hard gets near half the sample rate (osc B reaches 2.5)
		const bool stops =
		    incA >= 0x7FFFFFFFu
		    || (bendFreq && static_cast<float>(v.incA) * (1.f + 0.4f * (std::max(rest, 0.f) + 2.5f * s.pmB)) > 2.1e9f);
		const int32_t mixB = std::max({to[SAW_B] * 2, to[PULSE_B] * 2, to[TRI_B]});
		uint32_t p = v.phaseA;
		{
			// A step at a time
			if (!saw) {
				std::fill_n(sawB, n, 0);
			}
			if (!pt) {
				std::fill_n(pulseB, n, 0);
			}
			if (bends) {
				k.base = v.incA;
				bendFreq ? (bendWidth ? bend<true, true> : bend<true, false>)(sawB, pulseB, n, k, inc, width)
				         : bend<false, true>(sawB, pulseB, n, k, inc, width);
			}
			// Osc B in the mix, its level (up to 2) moving
			const int32_t mixBFrom = std::max({from[SAW_B] * 2, from[PULSE_B] * 2, from[TRI_B]});
			if ((mixB | mixBFrom) == 0) {
				std::fill_n(mix, n, 0); // it only bends osc A
			}
			else {
				const int32_t dMixB = moving ? rampStep(mixBFrom, mixB, n) : 0;
				int32x4_t gB = vmlaq_n_s32(vdupq_n_s32(mixBFrom * 2), int32x4_t{1, 2, 3, 4}, dMixB * 2);
				const int32x4_t dB = vdupq_n_s32(dMixB * 8);
				for (int32_t i = 0; i < n; i += 8) {
					int32x4_t x = vaddq_s32(vld1q_s32(sawB + i), vld1q_s32(pulseB + i));
					int32x4_t y = vaddq_s32(vld1q_s32(sawB + i + 4), vld1q_s32(pulseB + i + 4));
					const int32x4_t gY = vaddq_s32(gB, dB);
					x = vqrdmulhq_s32(vshlq_n_s32(x, 2), gB);
					y = vqrdmulhq_s32(vshlq_n_s32(y, 2), gY);
					gB = vaddq_s32(gY, dB);
					vst1q_s32(mix + i, vshlq_n_s32(x, 1));
					vst1q_s32(mix + i + 4, vshlq_n_s32(y, 1));
				}
			}
			mix[0] += v.tail;
			mix[n] = 0;

			int32_t done = 0;
			std::array<uint8_t, kMaxRampSamples> syncs;
			int32_t numSyncs = 0;
			if (sync) {
				forEachWrap(rampsB.phase ^ kHalfCycle, rampsB.inc, v.recipB, n, [&](int32_t k, int32_t x) {
					p = runPhases(b, p, done, k);
					p = syncAt(mix, b.saw, b.pulse, inc[k], usePulseA ? width[k] : 0, p, k, x);
					phase[k] = p;
					done = k + 1;
					syncs[numSyncs++] = static_cast<uint8_t>(k);
				});
			}
			p = runPhases(b, p, done, n);
			const int32_t spill = mix[n]; // the waves go four at a time, past n
			if (moving || stops) [[unlikely]] {
				usePulseA ? bentWaves<true, true, true>(b, flags) : bentWaves<false, true, true>(b, flags);
			}
			else {
				usePulseA ? bentWaves<true, false, false>(b, flags) : bentWaves<false, false, false>(b, flags);
			}
			mix[n] = spill;
			for (int32_t i = 0; i < numSyncs; i++) {
				flags[syncs[i]] = 0; // done above
			}
		}
		bentEdges(b, flags);
		v.phaseA = p;
		if (usePulseA) {
			// The pulse's DC, by its knob
			pulseDc = dc = -(multiply_32x32_rshift32(to[PULSE_A], static_cast<int32_t>(s.pwA)) << 1);
		}
	}
	v.tail = mix[n];

	// The anti-aliasing lands each edge a sample late, which leaves a DC of their phase step
	dc += multiply_32x32_rshift32(to[SAW_A], static_cast<int32_t>(incA)) << 1;
	dc += multiply_32x32_rshift32(to[SAW_B], static_cast<int32_t>(v.incB)) << 1;
	dc -= multiply_32x32_rshift32(dc, static_cast<int32_t>(kEq * 2147483648.f)) << 1;
	(s.noise != 0 ? finish<true> : finish<false>)(v, mix, n, dc, pulseDc, s.noise, out, amplitude, amplitudeIncrement);

	v.phaseB += v.incB * static_cast<uint32_t>(n);
	v.pwA = (dPwA != 0) ? pwTarget : v.pwA;
	v.pwB += static_cast<uint32_t>(dPwB * n);
	if (moving) {
		v.levels = to;
		v.still = true;
		v.plain.can = s.triB == 0 && s.noise == 0 && !(s.pmEnv > 0.f) && !(s.pmB > 0.f);
	}
}

/// render() once the controls are in, when there's no line that goes on long enough. True if there is one now.
[[gnu::hot, gnu::noinline]] static bool renderNow(Voice& v, uint32_t baseIncrement, int32_t* out, int32_t n,
                                                  int32_t amplitude, int32_t amplitudeIncrement) {
	Plain& p = v.plain;
	bool holds = p.until != 0 && amplitude == p.atFor && amplitudeIncrement == 0;
	if (baseIncrement != v.baseFor) {
		// Vibrato moves the pitch a hair every buffer: under 0.9 of a cent it waits, for up to a couple of milliseconds
		const uint32_t by = (baseIncrement > v.baseFor) ? baseIncrement - v.baseFor : v.baseFor - baseIncrement;
		if (v.pitchAge + p.ran + n >= kPitchEvery || by > (v.baseFor >> 11)) {
			endLine(v);
			usePitch(v, baseIncrement);
			v.pitchAge = -n;
			holds = false;
		}
	}
	if (!holds || p.ran + n > p.until) {
		// The line's over, or there's none yet
		endLine(v);
		const int32_t to = amplitude + amplitudeIncrement * n;
		const bool fits = (p.ready || makePlain(v)) && std::max(amplitude, to) < kLoudest
		                  && std::min(amplitude, to) > -kLoudest;
		if (fits && !p.in) {
			v.last -= plainMix(v);
			p.in = true;
		}
		if (fits && !holds && amplitudeIncrement == 0) {
			startLine(v, amplitude);
		}
		if (n > p.until) {
			if (!fits
			    || (p.sync
			        && (static_cast<uint64_t>(v.phaseB + kHalfCycle)
			            + static_cast<uint64_t>(v.incB) * static_cast<uint32_t>(n))
			               > 0xFFFFFFFFull)) {
				leavePlain(v);
				renderAny(v, out, n, amplitude, amplitudeIncrement);
				v.pitchAge += n;
				return false;
			}
			plainRamps(v, out, n, amplitude, amplitudeIncrement);
			p.ran = n;
			endLine(v);
			if (amplitudeIncrement == 0) {
				startLine(v, amplitude); // for the next buffer
			}
			return false;
		}
	}
	return true;
}

[[gnu::cold, gnu::noinline]] static void controlsMoved(Voice& v, const std::array<uint8_t, kPatchBytes>& patch,
                                                       const DrumControls& controls) {
	const int32_t* knob = controls.values.data();
	__builtin_memcpy(&v.rawSwitches[0], &patch[Patch::BROPHET_WAVE_A], 4);
	__builtin_memcpy(&v.rawSwitches[4], &patch[Patch::BROPHET_WAVE_A + 4], 2);
	v.rawControls = {knob[0], knob[1], knob[2], knob[3], knob[5], knob[6], knob[7], knob[8], knob[10]};
	useSettings(v, [&]() { return brophetSettings(patch, controls); });
}

/// Whether BROPHET's nine knobs are the ones that were used last. Every voice asks for every buffer, so on the Deluge
/// they load in pairs, and each compare waits for nothing but the one before.
[[gnu::always_inline]] inline bool sameKnobs(const int32_t* knob, const int32_t* was) {
	using S = DrumControls;
	static_assert(S::BROPHET_PW_A == 0 && S::BROPHET_PW_B == 1 && S::BROPHET_FREQ_B == 2 && S::BROPHET_FINE_B == 3
	              && S::BROPHET_PM_ENV == 5 && S::BROPHET_PM_OSC_B == 6 && S::BROPHET_MIX_A == 7 && S::BROPHET_MIX_B == 8
	              && S::BROPHET_NOISE == 10);
#if defined(__arm__) && !defined(__thumb__)
	uint64_t x, y;
	bool same;
	asm("ldrd %Q0, %R0, [%3]\n\t"
	    "ldrd %Q1, %R1, [%4]\n\t"
	    "cmp %Q0, %Q1\n\t"
	    "cmpeq %R0, %R1\n\t"
	    "ldrd %Q0, %R0, [%3, #8]\n\t"
	    "ldrd %Q1, %R1, [%4, #8]\n\t"
	    "cmpeq %Q0, %Q1\n\t"
	    "cmpeq %R0, %R1\n\t"
	    "ldrd %Q0, %R0, [%3, #20]\n\t"
	    "ldrd %Q1, %R1, [%4, #16]\n\t"
	    "cmpeq %Q0, %Q1\n\t"
	    "cmpeq %R0, %R1\n\t"
	    "ldrd %Q0, %R0, [%3, #28]\n\t"
	    "ldrd %Q1, %R1, [%4, #24]\n\t"
	    "cmpeq %Q0, %Q1\n\t"
	    "cmpeq %R0, %R1\n\t"
	    "ldr %Q0, [%3, #40]\n\t"
	    "ldr %Q1, [%4, #32]\n\t"
	    "cmpeq %Q0, %Q1"
	    : "=&r"(x), "=&r"(y), "=@cceq"(same)
	    : "r"(knob), "r"(was), "m"(*reinterpret_cast<const int32_t(*)[11]>(knob)),
	      "m"(*reinterpret_cast<const int32_t(*)[9]>(was)));
	return same;
#else
	return std::equal(knob, knob + 4, was) && std::equal(knob + 5, knob + 9, was + 4) && knob[10] == was[8];
#endif
}

[[gnu::hot]] void render(Voice& v, const std::array<uint8_t, kPatchBytes>& patch, const DrumControls& controls,
                         int32_t* out, int32_t n, uint32_t baseIncrement, int32_t amplitude,
                         int32_t amplitudeIncrement) {
	static_assert(kPatchBytes == Patch::NUM_PARAMS);
	static_assert(Patch::BROPHET_PM_DEST - Patch::BROPHET_WAVE_A + 1 == sizeof(v.rawSwitches));
	// The controls are converted when they move, which most buffers they don't
	auto word = [](const uint8_t* at) {
		uint32_t x;
		__builtin_memcpy(&x, at, 4);
		return x;
	};
	const uint8_t* switches = &patch[Patch::BROPHET_WAVE_A];
	const uint32_t switched =
	    (word(switches) ^ word(&v.rawSwitches[0])) | (word(switches + 2) ^ word(&v.rawSwitches[2]));
	if (switched != 0 || !sameKnobs(controls.values.data(), v.rawControls.data())) [[unlikely]] {
		controlsMoved(v, patch, controls);
	}
	Plain& p = v.plain;
	if (n <= 0 || n > kMaxRampSamples) [[unlikely]] {
		return;
	}
	if (!p.can) {
		// Noise, a triangle, poly mod or a knob on the move. Vibrato waits as in renderNow().
		v.pitchAge += n;
		if (baseIncrement != v.baseFor) {
			const uint32_t by = (baseIncrement > v.baseFor) ? baseIncrement - v.baseFor : v.baseFor - baseIncrement;
			if (v.pitchAge >= kPitchEvery || by > (v.baseFor >> 11)) {
				usePitch(v, baseIncrement);
				v.pitchAge = 0;
			}
		}
		return renderAny(v, out, n, amplitude, amplitudeIncrement);
	}
	// Most buffers of a held note are more of a line
	const bool line = p.ran + n <= p.until && baseIncrement == v.baseFor && amplitude == p.atFor
	                  && amplitudeIncrement == 0;
	if (!line && !renderNow(v, baseIncrement, out, n, amplitude, amplitudeIncrement)) {
		return;
	}
	addLine(p, out, n);
}

} // namespace deluge::dsp::drum_synth::brophet
