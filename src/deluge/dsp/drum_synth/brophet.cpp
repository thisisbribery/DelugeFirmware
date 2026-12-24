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
#include "dsp/drum_synth/per_sample.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>

namespace deluge::dsp::drum_synth::brophet {

namespace {

using dco::mulHigh;
using dco::uniform;

constexpr float kOne = 134217728.f; ///< 2^27, a full saw
constexpr int32_t kX = 1 << 30;     ///< One sample, for how far past an edge a sample is
constexpr uint32_t kHalfCycle = 0x80000000u;
/// Middle C as a phase increment, for osc B off the keys
/// Osc B under this (20 Hz) is an LFO: what it bends moves once a buffer
constexpr uint32_t kSlowB = 2000000u;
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
		uint32_t steps = mulHigh(room, recip) >> (30 - shift);
		if (k + static_cast<int32_t>(std::min<uint32_t>(steps, 0x10000u) - (std::min<uint32_t>(steps, 0x10000u) >> 2))
		    > n) {
			return;
		}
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
	auto four = [&]() __attribute__((always_inline)) {
		const int32x4_t ph = vreinterpretq_s32_u32(a);
		int32x4_t x = vqrdmulhq_s32(ph, gr);
		a = vaddq_u32(a, a4);
		if constexpr (kPulse) {
			x = vsubq_s32(x, vqrdmulhq_s32(vreinterpretq_s32_u32(b), gp));
			b = vaddq_u32(b, b4);
		}
		if constexpr (kTri) {
			const int32x4_t sign = vshrq_n_s32(ph, 31);
			// (in halves, so its top has room)
			const int32x4_t t = vaddq_s32(vshrq_n_s32(veorq_s32(ph, sign), 1), veorq_s32(late, sign));
			x = vaddq_s32(x, vqrdmulhq_s32(vsubq_s32(t, middle), gt));
		}
		if constexpr (kMoving) {
			gr = vaddq_s32(gr, dr);
			gp = vaddq_s32(gp, dp);
			gt = vaddq_s32(gt, dt);
		}
		return x;
	};
	for (int32_t i = 0; i < n; i += 8) {
		int32x4_t x = four();
		int32x4_t y = four();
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
	for (; i + 4 <= n; i += 4) {
		vst1q_s32(out + i, vqaddq_s32(vld1q_s32(out + i), four(i)));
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
uint32_t syncAt(const Bent& b, uint32_t before, int32_t k, int32_t x) {
	const uint32_t inc = b.inc[k], width = b.width[k];
	const uint32_t since = mulHigh(inc, static_cast<uint32_t>(x)) << 2;
	const uint32_t would = before + inc; // where it would be by now
	const uint32_t then = would - since; // and was when osc B wrapped
	const uint32_t now = kHalfCycle + since;
	auto below = [](uint32_t p, uint32_t q) { return static_cast<int32_t>(p) < static_cast<int32_t>(q); };
	if (below(then, before)) {
		// It wrapped by itself just before
		addEdge(b.mix, k, past(would - kHalfCycle, inc), b.saw + b.pulse);
	}
	const int32_t drop = (static_cast<int32_t>(would) >> 1) - (static_cast<int32_t>(now) >> 1);
	addEdge(b.mix, k, x, multiply_32x32_rshift32(b.saw, drop) << 1);
	if (b.pulse != 0) {
		if (would - width < inc && would - width > since) {
			addEdge(b.mix, k, past(would - width, inc), -b.pulse); // up, before
		}
		if (!below(then, width)) {
			addEdge(b.mix, k, x, b.pulse); // down, on the sync
		}
		if (!below(now, width)) {
			addEdge(b.mix, k, past(std::min(now - width, inc), inc), -b.pulse); // and up again already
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
	for (int32_t i = 0; i < b.n; i += 4) {
		uint32_t four = *reinterpret_cast<const uint32_t*>(flags + i);
		if (four == 0) [[likely]] {
			continue;
		}
		for (int32_t k = i; four != 0 && k < b.n; k++, four >>= 8) {
			if ((four & 1) != 0) {
				addEdge(b.mix, k, past(b.phase[k] - kHalfCycle, b.inc[k]), b.saw + b.pulse);
			}
			if ((four & 2) != 0) {
				addEdge(b.mix, k, past(b.phase[k] - b.width[k], b.inc[k]), -b.pulse);
			}
		}
	}
}

/// A pulse width (or phase), -1 to 1, as a phase
[[gnu::always_inline]] inline uint32_t phaseOf(float x) {
	return static_cast<uint32_t>(static_cast<int32_t>(std::clamp(x, -1.f, 0.99999994f) * 2147483648.f));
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
	v.settled = v.started = v.still = false;
	v.baseFor = 0;
	v.recipAFor = 0;
}

void useSettings(Voice& v, const Settings& s) {
	v.settings = s;
	v.still = false;
	v.ratioB = exp2f((s.semitonesB + v.driftB) * (1.f / 12.f));
	v.baseFor = 0;
}

[[gnu::hot]] void render(Voice& v, uint32_t baseIncrement, float env, int32_t* out, int32_t n, int32_t amplitude,
                         int32_t amplitudeIncrement) {
	const Settings& s = v.settings;
	n = std::min(n, kMaxRampSamples);
	if (n <= 0) {
		return;
	}
	if (baseIncrement != v.baseFor) {
		v.baseFor = baseIncrement;
		const float base = static_cast<float>(baseIncrement);
		v.incA = static_cast<uint32_t>(std::min(base * v.ratioA, 2147483520.f));
		// At or past the sample rate's half it stops
		const float b = (s.keysB ? base : kMiddleCIncrement) * v.ratioB;
		v.incB = (b < 2147483520.f) ? std::max<uint32_t>(static_cast<uint32_t>(b), 4) : 0;
		v.recipB = (v.incB != 0) ? recipFor(v.incB) : 0;
	}

	// Poly mod from the envelope: once a buffer
	uint32_t incA = v.incA;
	uint32_t pwTarget = s.pwA;
	float modEnv = 0.f;
	if (s.pmEnv > 0.f) {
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
		const float pwBNow = static_cast<float>(static_cast<int32_t>(s.pwB)) * (1.f / 2147483648.f);
		rest = modEnv + s.pmB * ((s.isSawB ? 0.5f : 0.f) + (s.isPulseB ? 0.5f + 0.5f * pwBNow : 0.f));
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

	// Sync only needs its own way in the buffers osc B wraps in
	const bool sync =
	    runB && s.sync
	    && static_cast<uint64_t>(v.phaseB ^ kHalfCycle) + static_cast<uint64_t>(v.incB) * n > 0xFFFFFFFFull;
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
			addEdges(mix, n, rampsB, v.recipB, toB);
		}
		addEdges(mix, n, rampsA, v.recipA, toA);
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
			addEdges(sawB, n, rampsB, v.recipB, {kHalf, 0, 0});
			v.tailSaw = sawB[n];
		}
		else {
			std::fill_n(sawB, n, 0);
			v.tailSaw = 0;
		}
		const Gains gPt{s.isPulseB ? kHalf : 0, s.isPulseB ? kHalf : 0, s.isTriB ? 2 * kHalf : 0};
		if (pt) {
			fillFor<false>(pulseB, n, rampsB, gPt, {});
			pulseB[0] += v.tailPulse;
			pulseB[n] = 0;
			addEdges(pulseB, n, rampsB, v.recipB, gPt);
			v.tailPulse = pulseB[n];
		}
		else {
			std::fill_n(pulseB, n, 0);
			v.tailPulse = 0;
		}

		// Osc A's pitch and width for each sample
		constexpr float kMod = 33554432.f;
		const bool bendFreq = bends && s.pmFreq, bendWidth = bends && s.pmWidth;
		if (bends) {
			const Bend k{static_cast<int32_t>(s.pmB * 0.0625f * 2147483648.f),
			             static_cast<int32_t>(std::min(rest, 40.f) * kMod), v.incA, static_cast<int32_t>(s.pwA) >> 6};
			bendFreq ? (bendWidth ? bend<true, true> : bend<true, false>)(sawB, pulseB, n, k, inc, width)
			         : bend<false, true>(sawB, pulseB, n, k, inc, width);
		}
		if (!bendFreq) {
			fillRamp(inc, n, incA, 0);
		}
		if (!bendWidth && usePulseA) {
			fillRamp(width, n, v.pwA + static_cast<uint32_t>(dPwA), static_cast<uint32_t>(dPwA));
		}

		// Osc B in the mix, its level (up to 2) moving
		const int32_t mixB = std::max({to[SAW_B] * 2, to[PULSE_B] * 2, to[TRI_B]});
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

		uint32_t* phase = phases + 4;
		phase[-1] = v.phaseA;
		const Bent b{v, n, mix, phase, inc, width, to[SAW_A], to[PULSE_A], d[SAW_A], d[PULSE_A]};
		uint32_t p = v.phaseA;
		int32_t done = 0;
		std::array<uint8_t, kMaxRampSamples> syncs;
		int32_t numSyncs = 0;
		if (sync) {
			forEachWrap(rampsB.phase ^ kHalfCycle, rampsB.inc, v.recipB, n, [&](int32_t k, int32_t x) {
				p = runPhases(b, p, done, k);
				p = syncAt(b, p, k, x);
				phase[k] = p;
				done = k + 1;
				syncs[numSyncs++] = static_cast<uint8_t>(k);
			});
		}
		p = runPhases(b, p, done, n);
		const int32_t spill = mix[n]; // the waves go four at a time, past n
		// Only a high note bent up hard gets near half the sample rate (osc B reaches 2.5)
		const bool stops =
		    incA >= 0x7FFFFFFFu
		    || (bendFreq && static_cast<float>(v.incA) * (1.f + 0.4f * (std::max(rest, 0.f) + 2.5f * s.pmB)) > 2.1e9f);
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
	}
}

} // namespace deluge::dsp::drum_synth::brophet
