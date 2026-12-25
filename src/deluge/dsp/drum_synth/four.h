/*
 * What the drum synth's kits work with four samples at a time: filters, noise and envelopes that feed back on
 * themselves, turned round so that each group of four waits only on the one before it.
 *
 * Copyright © 2026 thisisbribery and the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include <arm_neon.h>
#include <array>
#include <bit>
#include <cstdint>

namespace deluge::dsp::drum_synth::four {

using F4 = float32x4_t;
using U4 = uint32x4_t;
using I4 = int32x4_t;

// The loops here work on whole groups of eight, going past n to the end of the last: give buffers room.

/// Whether two lots of settings are the same, bit for bit, by words: comparing floats waits on each of them
[[gnu::always_inline]] inline bool sameWords(const void* a, const void* b, int32_t words) {
	using Word [[gnu::may_alias]] = uint32_t;
	const Word* x = static_cast<const Word*>(a);
	const Word* y = static_cast<const Word*>(b);
	uint32_t differ = 0;
	for (; words > 0; words -= 2) {
		differ |= x[words - 1] ^ y[words - 1];
		differ |= (words > 1) ? x[words - 2] ^ y[words - 2] : 0;
	}
	return differ == 0;
}

// Second order filters ------------------------------------------------------------------------------------------------
// Any of them is two states s and, for each sample, y = C s + D x and s = A s + B x. Four samples of that written out
// in full are one step: y[0..3] from the states before and the inputs, the states four on from the same. The states
// are the filter's own, so it sounds the same, moves the same when its settings change, and can go back to a sample at
// a time.

/// The settings, for a step of four
struct Pole2 {
	std::array<float, 4> h;      ///< The first four samples of its impulse response
	std::array<float, 4> c1, c2; ///< What each state adds to each of the four outputs
	std::array<float, 4> a;      ///< The states four samples on from each: (1 from 1, 2 from 1, 1 from 2, 2 from 2)
	std::array<float, 8> b;      ///< and from each input, a pair for each
	float trace;                 ///< a from 1 to 1 and from 2 to 2, for one sample
};

/// One sample's step, as above: a is (1 from 1, 1 from 2, 2 from 1, 2 from 2)
[[gnu::noinline]] inline void makePole2(Pole2& p, const std::array<float, 4>& a, float b1, float b2, float c1, float c2,
                                        float d) {
	// Each row C A^i and column A^i B is the last by the trace, less the one before by the determinant, and so is the
	// impulse response, and A^4 is A and a diagonal
	const float trace = a[0] + a[3];
	const float det = a[0] * a[3] - a[1] * a[2];
	const float trace2 = trace * trace - 2.f * det;
	const float32x2_t on{trace, det};
	const F4 q0{c1, c2, b1, b2};
	const F4 q1 = vmlaq_f32(vmulq_f32(q0, F4{a[0], a[3], a[0], a[3]}), vrev64q_f32(q0), F4{a[2], a[1], a[1], a[2]});
	const F4 q2 = vmlsq_lane_f32(vmulq_lane_f32(q1, on, 0), q0, on, 1);
	const F4 q3 = vmlsq_lane_f32(vmulq_lane_f32(q2, on, 0), q1, on, 1);
	const float32x4x2_t c =
	    vuzpq_f32(vcombine_f32(vget_low_f32(q0), vget_low_f32(q1)), vcombine_f32(vget_low_f32(q2), vget_low_f32(q3)));
	vst1q_f32(p.c1.data(), c.val[0]);
	vst1q_f32(p.c2.data(), c.val[1]);
	vst1q_f32(p.b.data(), vcombine_f32(vget_high_f32(q3), vget_high_f32(q2)));
	vst1q_f32(p.b.data() + 4, vcombine_f32(vget_high_f32(q1), vget_high_f32(q0)));
	const float h1 = c1 * b1 + c2 * b2;
	const float h2 = vgetq_lane_f32(q1, 0) * b1 + vgetq_lane_f32(q1, 1) * b2;
	p.h = {d, h1, h2, trace * h2 - det * h1};
	const float up = trace2 * trace;
	const float less = det * (trace2 + det);
	p.a = {a[0] * up - less, a[2] * up, a[1] * up, a[3] * up - less};
	p.trace = trace;
}

/// A state variable filter, after Andrew Simper's: y = x direct + band mb + low ml. The band's peak is 1 / k. It keeps
/// its accuracy right down to the lowest frequencies, which a direct form's four samples at once wouldn't.
struct Tpt {
	float a1, a2, a3;
	/// g = tan(pi hz / rate), k = 1 / Q
	Tpt() = default;
	Tpt(float g, float k) : a1(1.f / (1.f + g * (g + k))), a2(g * a1), a3(g * a2) {}
};
inline void makeTpt(Pole2& p, const Tpt& t, float direct, float mb, float ml) {
	makePole2(p, {2.f * t.a1 - 1.f, -2.f * t.a2, 2.f * t.a2, 1.f - 2.f * t.a3}, 2.f * t.a2, 2.f * t.a3,
	          mb * t.a1 + ml * t.a2, ml * (1.f - t.a3) - mb * t.a2, direct + mb * t.a2 + ml * t.a3);
}

/// Design one again, by make(p), while it runs. It carries on as a biquad in the transposed direct form II would, whose
/// states are what's to come of its last inputs.
template <typename F>
void remakePole2(Pole2& p, std::array<float, 2>& state, F make) {
	const float now = p.c1[0] * state[0] + p.c2[0] * state[1];
	float next = p.c1[1] * state[0] + p.c2[1] * state[1] - p.trace * now;
	make(p);
	next += p.trace * now;
	const float det = p.c1[0] * p.c2[1] - p.c1[1] * p.c2[0];
	const float over = (det != 0.f) ? 1.f / det : 0.f;
	state = {(now * p.c2[1] - next * p.c2[0]) * over, (next * p.c1[0] - now * p.c1[1]) * over};
}

/// Run one over n samples in place (a whole number of fours: the last eight may go past it)
[[gnu::noinline, gnu::hot]] inline void runPole2(const Pole2& p, float* __restrict state, float* __restrict x,
                                                 int32_t n) {
	const F4 h0 = vld1q_f32(p.h.data());
	const F4 zero = vdupq_n_f32(0.f);
	const F4 h1 = vextq_f32(zero, h0, 3);
	const F4 h2 = vextq_f32(zero, h0, 2);
	const F4 h3 = vextq_f32(zero, h0, 1);
	const F4 c1 = vld1q_f32(p.c1.data());
	const F4 c2 = vld1q_f32(p.c2.data());
	const F4 a = vld1q_f32(p.a.data());
	const float32x4x2_t b{{vld1q_f32(p.b.data()), vld1q_f32(p.b.data() + 4)}};
	float32x2_t s = vld1_f32(state);
	float32x2_t half = s;
	const float* end = x + n;
	// What two groups' inputs do first, side by side, while the states before them are still being waited for
	for (; x < end; x += 8) {
		const F4 in1 = vld1q_f32(x);
		const F4 in2 = vld1q_f32(x + 4);
		F4 y1 = vmulq_lane_f32(h0, vget_low_f32(in1), 0);
		F4 y2 = vmulq_lane_f32(h0, vget_low_f32(in2), 0);
		float32x2_t s1 = vmul_lane_f32(vget_low_f32(b.val[0]), vget_low_f32(in1), 0);
		float32x2_t s2 = vmul_lane_f32(vget_low_f32(b.val[0]), vget_low_f32(in2), 0);
		y1 = vmlaq_lane_f32(y1, h1, vget_low_f32(in1), 1);
		s1 = vmla_lane_f32(s1, vget_high_f32(b.val[0]), vget_low_f32(in1), 1);
		y2 = vmlaq_lane_f32(y2, h1, vget_low_f32(in2), 1);
		s2 = vmla_lane_f32(s2, vget_high_f32(b.val[0]), vget_low_f32(in2), 1);
		y1 = vmlaq_lane_f32(y1, h2, vget_high_f32(in1), 0);
		s1 = vmla_lane_f32(s1, vget_low_f32(b.val[1]), vget_high_f32(in1), 0);
		y2 = vmlaq_lane_f32(y2, h2, vget_high_f32(in2), 0);
		s2 = vmla_lane_f32(s2, vget_low_f32(b.val[1]), vget_high_f32(in2), 0);
		y1 = vmlaq_lane_f32(y1, h3, vget_high_f32(in1), 1);
		s1 = vmla_lane_f32(s1, vget_high_f32(b.val[1]), vget_high_f32(in1), 1);
		y2 = vmlaq_lane_f32(y2, h3, vget_high_f32(in2), 1);
		s2 = vmla_lane_f32(s2, vget_high_f32(b.val[1]), vget_high_f32(in2), 1);
		s1 = vmla_lane_f32(s1, vget_low_f32(a), s, 0);
		y1 = vmlaq_lane_f32(y1, c1, s, 0);
		s1 = vmla_lane_f32(s1, vget_high_f32(a), s, 1);
		y1 = vmlaq_lane_f32(y1, c2, s, 1);
		s2 = vmla_lane_f32(s2, vget_low_f32(a), s1, 0);
		y2 = vmlaq_lane_f32(y2, c1, s1, 0);
		s = vmla_lane_f32(s2, vget_high_f32(a), s1, 1);
		y2 = vmlaq_lane_f32(y2, c2, s1, 1);
		vst1q_f32(x, y1);
		vst1q_f32(x + 4, y2);
		half = s1;
	}
	vst1_f32(state, (x == end) ? s : half);
}

/// A one pole low pass, y += k (x - y), over n samples in place, or what it takes away (the high pass)
template <bool kHigh>
[[gnu::noinline, gnu::hot]] float runPole1(float k, float state, float* __restrict x, int32_t n) {
	const float r = 1.f - k;
	const float r2 = r * r;
	const std::array<float, 4> powers{r, r2, r2 * r, r2 * r2};
	const F4 c = vld1q_f32(powers.data());
	const F4 zero = vdupq_n_f32(0.f);
	const F4 h0 = vmulq_n_f32(vextq_f32(vdupq_n_f32(1.f), c, 3), k);
	const F4 h1 = vextq_f32(zero, h0, 3);
	const F4 h2 = vextq_f32(zero, h0, 2);
	const F4 h3 = vextq_f32(zero, h0, 1);
	float32x2_t s = vdup_n_f32(state);
	auto fromInputs = [&](F4 in) __attribute__((always_inline)) {
		F4 y = vmulq_lane_f32(h0, vget_low_f32(in), 0);
		F4 z = vmulq_lane_f32(h2, vget_high_f32(in), 0);
		y = vmlaq_lane_f32(y, h1, vget_low_f32(in), 1);
		z = vmlaq_lane_f32(z, h3, vget_high_f32(in), 1);
		return vaddq_f32(y, z);
	};
	for (const float* end = x + n; x < end; x += 8) {
		const F4 in1 = vld1q_f32(x);
		const F4 in2 = vld1q_f32(x + 4);
		F4 y1 = fromInputs(in1);
		F4 y2 = fromInputs(in2);
		y1 = vmlaq_lane_f32(y1, c, s, 1);
		y2 = vmlaq_lane_f32(y2, c, vget_high_f32(y1), 1);
		s = vget_high_f32(y2);
		vst1q_f32(x, kHigh ? vsubq_f32(in1, y1) : y1);
		vst1q_f32(x + 4, kHigh ? vsubq_f32(in2, y2) : y2);
	}
	return vget_lane_f32(s, 1);
}

// Noise ---------------------------------------------------------------------------------------------------------------

/// state = state a + c, and four steps of it at once
template <uint32_t kA, uint32_t kC>
struct Lcg {
	static constexpr std::array<uint32_t, 4> kMul{kA, kA* kA, kA* kA* kA, kA* kA* kA* kA};
	static constexpr std::array<uint32_t, 4> kAdd{kC, kC * (1 + kA), kC * (1 + kA + kA * kA),
	                                              kC * (1 + kA + kA * kA + kA * kA * kA)};
	/// Eight steps on
	static constexpr uint32_t kMul8 = kMul[3] * kMul[3];
	static constexpr uint32_t kAdd8 = kAdd[3] * (1 + kMul[3]);
	/// n of them (a whole number of fours) as -1 to 1, from their top bits but the first kShift. Returns the last.
	template <int32_t kShift>
	[[gnu::noinline, gnu::hot]] static uint32_t fill(float* __restrict out, int32_t n, uint32_t state) {
		U4 a = vmlaq_n_u32(vld1q_u32(kAdd.data()), vld1q_u32(kMul.data()), state);
		U4 b = vmlaq_n_u32(vdupq_n_u32(kAdd[3]), a, kMul[3]);
		const uint32x2_t mul = vdup_n_u32(kMul8);
		const U4 add = vdupq_n_u32(kAdd8);
		const U4 top = vdupq_n_u32((kShift == 0) ? 0 : 1u << 31);
		while (true) {
			// (a shifted one would be 0 to 1 otherwise)
			vst1q_f32(out, vcvtq_n_f32_s32(vreinterpretq_s32_u32(veorq_u32(vshlq_n_u32(a, kShift), top)), 31));
			vst1q_f32(out + 4, vcvtq_n_f32_s32(vreinterpretq_s32_u32(veorq_u32(vshlq_n_u32(b, kShift), top)), 31));
			out += 8;
			n -= 8;
			if (n <= 0) {
				return vgetq_lane_u32((n == 0) ? b : a, 3);
			}
			a = vmlaq_lane_u32(add, a, mul, 0);
			b = vmlaq_lane_u32(add, b, mul, 0);
		}
	}
};

// Envelopes -----------------------------------------------------------------------------------------------------------

/// An exponential: env, env coef, env coef^2... into n samples (in eights). Returns it after n.
[[gnu::noinline, gnu::hot]] inline float fillFall(float* __restrict out, int32_t n, float env, float coef) {
	const float c2 = coef * coef;
	const float c4 = c2 * c2;
	const std::array<float, 4> start{env, env * coef, env * c2, env * c2 * coef};
	F4 a = vld1q_f32(start.data());
	F4 b = vmulq_n_f32(a, c4);
	const float32x2_t c8 = vdup_n_f32(c4 * c4);
	for (; n >= 8; n -= 8, out += 8) {
		vst1q_f32(out, a);
		vst1q_f32(out + 4, b);
		a = vmulq_lane_f32(a, c8, 0);
		b = vmulq_lane_f32(b, c8, 0);
	}
	if (n > 0) {
		vst1q_f32(out, a);
		vst1q_f32(out + 4, b);
		std::array<float, 8> rest;
		vst1q_f32(rest.data(), a);
		vst1q_f32(rest.data() + 4, b);
		return rest[n];
	}
	return vgetq_lane_f32(a, 0);
}

// Waves ---------------------------------------------------------------------------------------------------------------

/// The phases of eight samples from the increments of each, after each. Leaves the phase after them all.
[[gnu::always_inline]] inline void sumPhases(uint32x2_t& phase, U4& a, U4& b) {
	const U4 zero = vdupq_n_u32(0);
	U4 to = vextq_u32(zero, a, 3);
	U4 to2 = vextq_u32(zero, b, 3);
	a = vaddq_u32(a, to);
	b = vaddq_u32(b, to2);
	to = vextq_u32(zero, a, 2);
	to2 = vextq_u32(zero, b, 2);
	a = vaddq_u32(a, to);
	b = vaddq_u32(b, to2);
	a = vaddq_u32(a, vdupq_lane_u32(phase, 1));
	b = vaddq_u32(b, vdupq_lane_u32(vget_high_u32(a), 1));
	phase = vget_high_u32(b);
}
/// Keeps a constant in its register: the compiler makes it again, through the core, every time round otherwise
template <typename T>
[[gnu::always_inline]] inline T held(T x) {
#if defined(__arm__)
	asm("" : "+w"(x));
#endif
	return x;
}

/// Keeps a flag that came from a float as a whole number: the compiler compares the float again every time otherwise
[[gnu::always_inline]] inline bool kept(bool x) {
	int32_t whole = x;
	asm("" : "+r"(whole));
	return whole != 0;
}

// These two hold their constants: make one before the loop.

/// sin(2 pi phase / 2^32), to -124 dB
struct Sine {
	U4 quarter;
	F4 one, k0, k2;
	float32x2_t k13;
	[[gnu::always_inline]] Sine()
	    : quarter(held(vdupq_n_u32(0x40000000u))), one(held(vdupq_n_f32(1.f))), k0(held(vdupq_n_f32(1.57079101f))),
	      k2(held(vdupq_n_f32(0.0794343434f))), k13(held(float32x2_t{-0.645892849f, -0.00433309448f})) {}
	/// round() by a gain
	[[gnu::always_inline]] explicit Sine(float gain) : Sine() {
		k0 = held(vmulq_n_f32(k0, gain));
		k2 = held(vmulq_n_f32(k2, gain));
		k13 = held(vmul_n_f32(k13, gain));
	}
	/// 1 a quarter of the way in, -1 at three quarters
	[[gnu::always_inline]] F4 triangle(U4 phase) const {
		const I4 p = vqabsq_s32(vreinterpretq_s32_u32(vaddq_u32(phase, quarter)));
		return vsubq_f32(vcvtq_n_f32_s32(p, 30), one);
	}
	[[gnu::always_inline]] F4 operator()(U4 phase) const { return round(triangle(phase)); }
	/// The sine of that triangle
	[[gnu::always_inline]] F4 round(F4 t) const {
		const F4 t2 = vmulq_f32(t, t);
		const F4 t4 = vmulq_f32(t2, t2);
		const F4 low = vmlaq_lane_f32(k0, t2, k13, 0);
		const F4 high = vmlaq_lane_f32(k2, t2, k13, 1);
		return vmulq_f32(t, vmlaq_f32(low, t4, high));
	}
};
/// 2^x, to under a ten millionth. x from -126 to 126.
struct Exp2 {
	F4 up;
	I4 down;
	F4 k0, k2;
	float32x4_t k; ///< 1, 3, 4, 5
	[[gnu::always_inline]] Exp2()
	    : up(held(vdupq_n_f32(128.f))), down(held(vdupq_n_s32(128))), k0(held(vdupq_n_f32(0.999999925f))),
	      k2(held(vdupq_n_f32(0.240153628f))),
	      k(held(float32x4_t{0.693153071f, 0.0558263033f, 0.00898934404f, 0.00187757951f})) {}
	[[gnu::always_inline]] F4 operator()(F4 x) const {
		// Rounded down: the convert goes towards 0, so it's done from well above that
		const I4 whole = vsubq_s32(vcvtq_s32_f32(vaddq_f32(x, up)), down);
		const F4 f = vsubq_f32(x, vcvtq_f32_s32(whole));
		const F4 f2 = vmulq_f32(f, f);
		const F4 f3 = vmulq_f32(f2, f);
		F4 low = vmlaq_lane_f32(k0, f, vget_low_f32(k), 0);
		F4 high = vmlaq_lane_f32(k2, f, vget_low_f32(k), 1);
		high = vmlaq_lane_f32(high, f2, vget_high_f32(k), 0);
		high = vmlaq_lane_f32(high, f3, vget_high_f32(k), 1);
		low = vmlaq_f32(low, f2, high);
		return vreinterpretq_f32_s32(vaddq_s32(vreinterpretq_s32_f32(low), vshlq_n_s32(whole, 23)));
	}
};
/// 1 / x, to 16 bits
[[gnu::always_inline]] inline F4 over(F4 x) {
	const F4 r = vrecpeq_f32(x);
	return vmulq_f32(r, vrecpsq_f32(x, r));
}
[[gnu::always_inline]] inline F4 clamp(F4 x, float lo, float hi) {
	return vminq_f32(vmaxq_f32(x, vdupq_n_f32(lo)), vdupq_n_f32(hi));
}

// Crush ---------------------------------------------------------------------------------------------------------------

/// Bits cut to steps, and each held until the phase wraps
[[gnu::noinline, gnu::hot]] inline void crush(float* __restrict x, int32_t n, float invStep, float step,
                                              uint32_t& phase, uint32_t inc, float& hold) {
	const U4 sign = vdupq_n_u32(1u << 31);
	const F4 half = vdupq_n_f32(0.5f);
	const float32x2_t scales{invStep, step};
	alignas(16) std::array<uint32_t, 8> cut; // As whole numbers, which stay in the core
	uint32_t last = std::bit_cast<uint32_t>(hold);
	uint32_t at = phase;
	for (const float* end = x + n; x < end; x += 8) {
		F4 a = vmulq_lane_f32(vld1q_f32(x), scales, 0);
		F4 b = vmulq_lane_f32(vld1q_f32(x + 4), scales, 0);
		a = vcvtq_f32_s32(vcvtq_s32_f32(vaddq_f32(a, vbslq_f32(sign, a, half))));
		b = vcvtq_f32_s32(vcvtq_s32_f32(vaddq_f32(b, vbslq_f32(sign, b, half))));
		vst1q_u32(cut.data(), vreinterpretq_u32_f32(vmulq_lane_f32(a, scales, 1)));
		vst1q_u32(cut.data() + 4, vreinterpretq_u32_f32(vmulq_lane_f32(b, scales, 1)));
		for (uint32_t& y : cut) {
			last = __builtin_add_overflow(at, inc, &at) ? y : last;
			y = last;
		}
		vst1q_f32(x, vreinterpretq_f32_u32(vld1q_u32(cut.data())));
		vst1q_f32(x + 4, vreinterpretq_f32_u32(vld1q_u32(cut.data() + 4)));
	}
	phase = at;
	hold = std::bit_cast<float>(last);
}

} // namespace deluge::dsp::drum_synth::four
