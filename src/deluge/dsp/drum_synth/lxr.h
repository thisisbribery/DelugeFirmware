/*
 * What the LXR voices (drum_synth.cpp) work with sample by sample: sixteen samples at a time, in 16 bits.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "util/fixedpoint.h"
#include <arm_neon.h>
#include <array>
#include <cstdint>

namespace deluge::dsp::drum_synth::lxr {

/// Everything works on whole groups of sixteen, so what it writes to has room past its end for a group begun at the
/// last eight samples
constexpr int32_t kRoom = 8;
template <typename T, size_t kNum>
using Buffer = std::array<T, kNum + kRoom>;

/// A stretch of samples with the pitch still: a whole block once the pitch envelopes are over, 16 samples until then,
/// or the 8 left of one the last block began
struct Stretch {
	int32_t length;     ///< 8, or a whole number of sixteens
	uint32_t increment; ///< The main oscillator's
	int32_t depth;      ///< Of its frequency modulation (the drum engine's), q15 of the most it can be
};
struct Stretches {
	std::array<Stretch, 5> part;
	int32_t num;
	bool bent; ///< Any depth but none
};

enum class Shape : uint8_t { SINE, TRIANGLE, SAW, SQUARE };

/// The top halves of eight phases as eight samples, q15
template <Shape kShape>
[[gnu::always_inline]] inline int16x8_t shaped(int16x8_t x) {
	if constexpr (kShape == Shape::SINE || kShape == Shape::TRIANGLE) {
		// Folded into a triangle. (The sine's phase comes a quarter of a cycle late, so that its is the same one.)
		x = vshlq_n_s16(vqabsq_s16(x), 1);
		if constexpr (kShape == Shape::TRIANGLE) {
			return vsubq_s16(x, vdupq_n_s16(-32768));
		}
		x = vsubq_s16(vdupq_n_s16(32767), x);
		// sin(x pi / 2), within 7e-5
		const int16x8_t z = vqrdmulhq_s16(x, x);
		int16x8_t y = vaddq_s16(vqrdmulhq_n_s16(z, 2355), vdupq_n_s16(-21041));
		y = vaddq_s16(vqrdmulhq_s16(y, z), vdupq_n_s16(18688));
		return vqaddq_s16(x, vqrdmulhq_s16(x, y));
	}
	else if constexpr (kShape == Shape::SQUARE) {
		return veorq_s16(vshrq_n_s16(x, 15), vdupq_n_s16(32767));
	}
	return x;
}

/// The top halves of an oscillator's phases, moved by bend if kBent
template <bool kBent>
[[gnu::noinline]] uint32_t phases(uint32_t phase, const Stretch* s, const Stretch* const end,
                                  const int32_t* __restrict bend, int16_t* __restrict out) {
	for (; s != end; s++) {
		const uint32x4_t step = vdupq_n_u32(s->increment);
		uint32x4_t a = vmlaq_u32(vdupq_n_u32(phase), step, uint32x4_t{0, 1, 2, 3});
		uint32x4_t b = vaddq_u32(a, vshlq_n_u32(step, 2));
		const uint32x4_t eight = vshlq_n_u32(step, 3);
		uint32x4_t c = vaddq_u32(a, eight);
		uint32x4_t d = vaddq_u32(b, eight);
		const uint32x4_t sixteen = vshlq_n_u32(step, 4);
		phase += s->increment * static_cast<uint32_t>(s->length);
		int32_t n = s->length;
		do {
			uint16x4_t p, q, r, t;
			if constexpr (kBent) {
				p = vaddhn_u32(a, vreinterpretq_u32_s32(vld1q_s32(bend)));
				q = vaddhn_u32(b, vreinterpretq_u32_s32(vld1q_s32(bend + 4)));
				r = vaddhn_u32(c, vreinterpretq_u32_s32(vld1q_s32(bend + 8)));
				t = vaddhn_u32(d, vreinterpretq_u32_s32(vld1q_s32(bend + 12)));
				bend += 16;
			}
			else {
				p = vshrn_n_u32(a, 16);
				q = vshrn_n_u32(b, 16);
				r = vshrn_n_u32(c, 16);
				t = vshrn_n_u32(d, 16);
			}
			a = vaddq_u32(a, sixteen);
			b = vaddq_u32(b, sixteen);
			c = vaddq_u32(c, sixteen);
			d = vaddq_u32(d, sixteen);
			vst1_s16(out, vreinterpret_s16_u16(p));
			vst1_s16(out + 4, vreinterpret_s16_u16(q));
			vst1_s16(out + 8, vreinterpret_s16_u16(r));
			vst1_s16(out + 12, vreinterpret_s16_u16(t));
			out += 16;
			n -= 16;
		} while (n > 0);
		out += n; // Back over what an eight didn't need
		if constexpr (kBent) {
			bend += n;
		}
	}
	return phase;
}

/// Phases into a sine, 32 samples side by side so that none waits for the one before
[[gnu::noinline]] inline void sines(int16_t* x, int32_t n) {
	const int16x4_t by = {2355, 0, 0, 0};
	const int16x8_t top = vdupq_n_s16(32767);
	const int16x8_t fifth = vdupq_n_s16(-21041);
	const int16x8_t third = vdupq_n_s16(18688);
	auto each = [](auto f, auto&... v) __attribute__((always_inline)) { (f(v), ...); };
	// shaped<Shape::SINE>()
	auto fold = [&](int16x8_t& v) __attribute__((always_inline)) { v = vsubq_s16(top, vshlq_n_s16(vqabsq_s16(v), 1)); };
	auto first = [&](int16x8_t z)
	                 __attribute__((always_inline)) { return vaddq_s16(vqrdmulhq_lane_s16(z, by, 0), fifth); };
	for (; n >= 32; n -= 32, x += 32) {
		int16x8_t a = vld1q_s16(x), b = vld1q_s16(x + 8), c = vld1q_s16(x + 16), d = vld1q_s16(x + 24);
		each(fold, a, b, c, d);
		int16x8_t p = vqrdmulhq_s16(a, a), q = vqrdmulhq_s16(b, b), r = vqrdmulhq_s16(c, c), s = vqrdmulhq_s16(d, d);
		int16x8_t e = first(p), f = first(q), g = first(r), h = first(s);
		e = vqrdmulhq_s16(e, p);
		f = vqrdmulhq_s16(f, q);
		g = vqrdmulhq_s16(g, r);
		h = vqrdmulhq_s16(h, s);
		each([&](int16x8_t& v) __attribute__((always_inline)) { v = vaddq_s16(v, third); }, e, f, g, h);
		e = vqrdmulhq_s16(e, a);
		f = vqrdmulhq_s16(f, b);
		g = vqrdmulhq_s16(g, c);
		h = vqrdmulhq_s16(h, d);
		vst1q_s16(x, vqaddq_s16(a, e));
		vst1q_s16(x + 8, vqaddq_s16(b, f));
		vst1q_s16(x + 16, vqaddq_s16(c, g));
		vst1q_s16(x + 24, vqaddq_s16(d, h));
	}
	for (; n > 0; n -= 8, x += 8) {
		vst1q_s16(x, shaped<Shape::SINE>(vld1q_s16(x)));
	}
}

/// Phases into one of the others
template <Shape kShape>
inline void shape(int16_t* x, int32_t n) {
	for (; n > 0; n -= 8, x += 8) {
		vst1q_s16(x, shaped<kShape>(vld1q_s16(x)));
	}
}

/// out = the frequency modulation a q15 oscillator comes to: at a depth of 1, by a whole cycle << up
inline void bendBy(const int16_t* __restrict mod, const Stretches& s, int32_t up, int32_t* __restrict out) {
	const int32x4_t shift = vdupq_n_s32(up);
	for (int32_t i = 0; i < s.num; i++) {
		const auto depth = vdup_n_s16(static_cast<int16_t>(s.part[i].depth));
		for (int32_t n = s.part[i].length; n > 0; n -= 8, mod += 8, out += 8) {
			const int16x8_t x = vld1q_s16(mod);
			vst1q_s32(out, vshlq_s32(vmull_s16(vget_low_s16(x), depth), shift));
			vst1q_s32(out + 4, vshlq_s32(vmull_s16(vget_high_s16(x), depth), shift));
		}
	}
}

/// A square at a level, q31
inline uint32_t squareAt(uint32_t phase, uint32_t increment, int32_t n, int32_t level, int32_t* __restrict out) {
	const uint32x4_t step = vdupq_n_u32(increment);
	uint32x4_t a = vmlaq_u32(vdupq_n_u32(phase), step, uint32x4_t{0, 1, 2, 3});
	uint32x4_t b = vaddq_u32(a, vshlq_n_u32(step, 2));
	const uint32x4_t eight = vshlq_n_u32(step, 3);
	const int32x4_t peak = vdupq_n_s32(level);
	phase += increment * static_cast<uint32_t>(n);
	for (; n > 0; n -= 8, out += 8) {
		vst1q_s32(out, veorq_s32(vshrq_n_s32(vreinterpretq_s32_u32(a), 31), peak));
		vst1q_s32(out + 4, veorq_s32(vshrq_n_s32(vreinterpretq_s32_u32(b), 31), peak));
		a = vaddq_u32(a, eight);
		b = vaddq_u32(b, eight);
	}
	return phase;
}

/// in at a level, q31
inline void atLevel(const int16_t* __restrict in, int32_t n, int16_t level, int32_t* __restrict out) {
	for (; n > 0; n -= 8, in += 8, out += 8) {
		const int16x8_t x = vld1q_s16(in);
		vst1q_s32(out, vqdmull_n_s16(vget_low_s16(x), level));
		vst1q_s32(out + 4, vqdmull_n_s16(vget_high_s16(x), level));
	}
}

/// to and b together, clipping at full scale like the LXR's saturating int16 add, then << up
inline void addUp(int32_t* __restrict to, const int32_t* __restrict b, int32_t n, int32_t up) {
	const int32x4_t shift = vdupq_n_s32(up);
	for (; n > 0; n -= 8, to += 8, b += 8) {
		vst1q_s32(to, vshlq_s32(vqaddq_s32(vld1q_s32(to), vld1q_s32(b)), shift));
		vst1q_s32(to + 4, vshlq_s32(vqaddq_s32(vld1q_s32(to + 4), vld1q_s32(b + 4)), shift));
	}
}
inline void shiftUp(int32_t* to, int32_t n, int32_t up) {
	const int32x4_t shift = vdupq_n_s32(up);
	for (; n > 0; n -= 8, to += 8) {
		vst1q_s32(to, vshlq_s32(vld1q_s32(to), shift));
		vst1q_s32(to + 4, vshlq_s32(vld1q_s32(to + 4), shift));
	}
}

/// A square whose phase a square moves, and noise too if kNoise: modulator(), addUp() and oscillator() in one go
template <bool kNoise>
[[gnu::noinline]] void squares(uint32_t& phase, uint32_t increment, uint32_t& modPhase, uint32_t modIncrement,
                               int32_t level, const int32_t* __restrict noise, int32_t up, int32_t n,
                               int16_t* __restrict out) {
	const uint32x4_t ramp{0, 1, 2, 3};
	uint32x4_t a = vmlaq_n_u32(vdupq_n_u32(phase), ramp, increment);
	uint32x4_t p = vmlaq_n_u32(vdupq_n_u32(modPhase), ramp, modIncrement);
	const uint32x4_t step = vdupq_n_u32(increment * 4);
	const uint32x4_t modStep = vdupq_n_u32(modIncrement * 4);
	const int32x4_t peak = vdupq_n_s32(level);
	const int32x4_t shift = vdupq_n_s32(up);
	phase += increment * static_cast<uint32_t>(n);
	modPhase += modIncrement * static_cast<uint32_t>(n);
	do {
		int32x4_t x = veorq_s32(vshrq_n_s32(vreinterpretq_s32_u32(p), 31), peak);
		p = vaddq_u32(p, modStep);
		int32x4_t y = veorq_s32(vshrq_n_s32(vreinterpretq_s32_u32(p), 31), peak);
		p = vaddq_u32(p, modStep);
		if constexpr (kNoise) {
			x = vqaddq_s32(x, vld1q_s32(noise));
			y = vqaddq_s32(y, vld1q_s32(noise + 4));
			noise += 8;
		}
		const uint16x4_t c = vaddhn_u32(a, vreinterpretq_u32_s32(vshlq_s32(x, shift)));
		a = vaddq_u32(a, step);
		const uint16x4_t d = vaddhn_u32(a, vreinterpretq_u32_s32(vshlq_s32(y, shift)));
		a = vaddq_u32(a, step);
		vst1q_s16(out, shaped<Shape::SQUARE>(vreinterpretq_s16_u16(vcombine_u16(c, d))));
		out += 8;
		n -= 8;
	} while (n > 0);
}

/// What finish() puts together
struct Finish {
	const int16_t* first;
	const int16_t* second;
	const int8_t* transient;
	std::array<int16_t, 4> levels; ///< Theirs, q15. (The first's is full when it's alone.)
	int16x8_t envelope;            ///< The first eight samples of it, q15
	int16_t fall;                  ///< How much of it goes in eight samples, q15
	int32_t up;                    ///< Where it all goes from there: down, so less than none
};

/// The amp envelope on a finished block, one oscillator or two, and a transient, into q31 (which is twice full scale:
/// the transient can add up to that)
template <bool kSecond, bool kTransient>
[[gnu::noinline]] void finish(const Finish& f, int32_t n, int32_t* __restrict out) {
	const int16_t* __restrict first = f.first;
	const int16_t* __restrict second = f.second;
	const int8_t* __restrict transient = f.transient;
	const int32x4_t shift = vdupq_n_s32(f.up);
	const int16x4_t levels = vld1_s16(f.levels.data());
	const int16x4_t fall = vdup_n_s16(f.fall);
	int16x8_t envelope = f.envelope;
	do {
		const int16x8_t x = vld1q_s16(first);
		first += 8;
		int16x8_t level = envelope;
		if constexpr (kSecond) {
			level = vqrdmulhq_lane_s16(envelope, levels, 0);
		}
		int32x4_t a = vmull_s16(vget_low_s16(x), vget_low_s16(level));
		int32x4_t b = vmull_s16(vget_high_s16(x), vget_high_s16(level));
		if constexpr (kSecond) {
			const int16x8_t y = vld1q_s16(second);
			second += 8;
			level = vqrdmulhq_lane_s16(envelope, levels, 1);
			a = vmlal_s16(a, vget_low_s16(y), vget_low_s16(level));
			b = vmlal_s16(b, vget_high_s16(y), vget_high_s16(level));
		}
		if constexpr (kTransient) {
			const int16x8_t t = vshll_n_s8(vld1_s8(transient), 8);
			transient += 8;
			level = vqrdmulhq_lane_s16(envelope, levels, 2);
			a = vmlal_s16(a, vget_low_s16(t), vget_low_s16(level));
			b = vmlal_s16(b, vget_high_s16(t), vget_high_s16(level));
		}
		envelope = vsubq_s16(envelope, vqrdmulhq_lane_s16(envelope, fall, 0));
		vst1q_s32(out, vrshlq_s32(a, shift));
		vst1q_s32(out + 4, vrshlq_s32(b, shift));
		out += 8;
		n -= 8;
	} while (n > 0);
}

/// The snare's noise filter (a TPT state variable one, after Andrew Simper's), four samples at a time: each of them out
/// of the state before the four and the samples so far, and the state after them
struct NoiseFilterCoefs {
	std::array<float, 7> impulse; ///< Three zeros, then what a sample comes to in itself and the three after it
	std::array<std::array<float, 4>, 2> ringing; ///< What each half of the state comes to in the four
	std::array<std::array<float, 2>, 6> next;    ///< and in the state after them, then what each of the four does

	/// g = tan(pi hz / rate), k = 1 / Q
	template <typename Type>
	void set(Type type, float g, float k) {
		const float a1 = 1.f / (1.f + g * (g + k));
		const float a2 = g * a1;
		const float a3 = g * a2;
		// Four samples of each half of the state, and of the input, on their own
		for (int32_t from = 0; from < 6; from++) {
			std::array<float, 2> state{from == 0 ? 1.f : 0.f, from == 1 ? 1.f : 0.f};
			for (int32_t i = 0; i < 4; i++) {
				const float x = (from == i + 2) ? 1.f : 0.f;
				const float v3 = x - state[1];
				const float band = a1 * state[0] + a2 * v3;
				const float low = state[1] + a2 * state[0] + a3 * v3;
				state = {2 * band - state[0], 2 * low - state[1]};
				const float y = (type == Type::LOW_PASS) ? low : (type == Type::HIGH_PASS) ? x - k * band - low : band;
				if (from < 2) {
					ringing[from][i] = y;
				}
				else if (from == 2) {
					impulse[3 + i] = y;
				}
			}
			next[from] = state;
		}
		impulse[0] = impulse[1] = impulse[2] = 0.f;
	}

	/// q31 noise to q15, clipping at full scale. A multiple of eight samples.
	[[gnu::noinline]] void run(std::array<float, 2>& state, const int32_t* __restrict in, int32_t n,
	                           int16_t* __restrict out) const {
		const float32x4_t i0 = vld1q_f32(&impulse[3]), i1 = vld1q_f32(&impulse[2]), i2 = vld1q_f32(&impulse[1]),
		                  i3 = vld1q_f32(&impulse[0]);
		const float32x4_t r0 = vld1q_f32(ringing[0].data()), r1 = vld1q_f32(ringing[1].data());
		const float32x2_t n0 = vld1_f32(next[0].data()), n1 = vld1_f32(next[1].data()), n2 = vld1_f32(next[2].data()),
		                  n3 = vld1_f32(next[3].data()), n4 = vld1_f32(next[4].data()), n5 = vld1_f32(next[5].data());
		float32x2_t s = vld1_f32(state.data());
		do {
			const float32x4_t x = vcvtq_n_f32_s32(vld1q_s32(in), 16);
			const float32x2_t low = vget_low_f32(x);
			const float32x2_t high = vget_high_f32(x);
			float32x4_t y = vmulq_lane_f32(i0, low, 0);
			float32x2_t t = vmul_lane_f32(n2, low, 0);
			y = vmlaq_lane_f32(y, i1, low, 1);
			t = vmla_lane_f32(t, n3, low, 1);
			y = vmlaq_lane_f32(y, i2, high, 0);
			t = vmla_lane_f32(t, n4, high, 0);
			y = vmlaq_lane_f32(y, i3, high, 1);
			t = vmla_lane_f32(t, n5, high, 1);
			y = vmlaq_lane_f32(y, r0, s, 0);
			t = vmla_lane_f32(t, n0, s, 0);
			y = vmlaq_lane_f32(y, r1, s, 1);
			s = vmla_lane_f32(t, n1, s, 1);
			vst1_s16(out, vqmovn_s32(vcvtq_s32_f32(y)));
			in += 4;
			out += 4;
			n -= 4;
		} while (n > 0);
		vst1_f32(state.data(), s);
	}
};

} // namespace deluge::dsp::drum_synth::lxr
