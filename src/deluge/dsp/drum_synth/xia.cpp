/*
 * The TIA and IIA engines (DXIA and DIIA on the Deluge), from the XIA engine set for the Model:Cycles. See xia.h.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The arithmetic is the original's, step for step: 32-bit wrapping integer maths, and the ColdFire EMAC's signed
 * fractional multiply (mul()) wherever the original used it. Keep it that way: the tests compare every sample and every
 * word of state with the original. NEON's vqdmulh.s32 is that multiply too, to the bit, so most of it is done four or
 * eight samples at a time, one step after another over the whole block.
 *
 */

#include "dsp/drum_synth/xia.h"
#include <algorithm>
#include <arm_neon.h>
#include <limits>

extern "C" {
extern const int32_t xiaRatioFm[8 * 129];
extern const int32_t xiaRatioAdditive[6 * 129];
extern const int32_t xiaLowPassCoef[640];
extern const int32_t xiaAttackStep[64];
extern const int16_t xiaDecayCurve[129];
extern const int32_t xiaDecayCoef[960];
extern const int32_t xiaPitchExp[768];
extern const int16_t xiaSine[1024];
}

namespace deluge::dsp::drum_synth::xia {

namespace {

constexpr int32_t kMax = std::numeric_limits<int32_t>::max();
constexpr int32_t kKnobMax = 0x7F00;
/// A voice is done once its envelope is 60 dB down (q31)
constexpr int32_t kEndEnvelope = 0x200000;
constexpr int32_t kPitchMax = 0x870000;

/// The EMAC's signed fractional multiply-accumulate into a clear accumulator, then read with saturation
int32_t mul(int32_t a, int32_t b) {
	const int64_t p = (static_cast<int64_t>(a) * b) >> 31;
	return static_cast<int32_t>(std::clamp<int64_t>(p, std::numeric_limits<int32_t>::min(), kMax));
}

/// The same where the two aren't both the lowest there is: then nothing saturates
int32_t part(int32_t a, int32_t b) {
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 31);
}

int32_t sine(uint32_t phase) {
	return xiaSine[phase >> 22];
}

/// 32-bit wrapping multiply, as the ColdFire's muls.l
uint32_t wrap(int32_t a, int32_t b) {
	return static_cast<uint32_t>(a) * static_cast<uint32_t>(b);
}

/// 32-bit wrapping add and subtract
int32_t add(int32_t a, int32_t b) {
	return static_cast<int32_t>(static_cast<uint32_t>(a) + static_cast<uint32_t>(b));
}

int32_t sub(int32_t a, int32_t b) {
	return static_cast<int32_t>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b));
}

uint32_t increment(int32_t pitch);

} // namespace

uint32_t phaseIncrement(int32_t pitch) {
	return increment(pitch);
}

namespace {

/// 32-bit phase increment at 48 kHz for a pitch in 16.16 semitones
uint32_t increment(int32_t pitch) {
	if (pitch > kPitchMax) {
		pitch = kPitchMax;
	}
	uint32_t index = 0;
	uint32_t octave = 0;
	if (pitch >= 0) {
		index = static_cast<uint32_t>(pitch) >> 10;
		octave = index / 768;
		index %= 768;
	}
	const uint64_t p = static_cast<uint64_t>(static_cast<uint32_t>(xiaPitchExp[index])) * 0xB29A61Au;
	return static_cast<uint32_t>(p >> (38 - octave));
}

/// Index into xiaDecayCoef for a decay setting, interpolating xiaDecayCurve
int32_t decayIndex(int32_t decay) {
	if (decay < 0) {
		return xiaDecayCurve[0];
	}
	if (decay > 0x7FFF) {
		decay = 0x7FFF;
	}
	const int32_t i = decay >> 8;
	const int32_t a = xiaDecayCurve[i];
	return ((static_cast<int32_t>(decay & 0xFF) * 0x80 * (xiaDecayCurve[i + 1] - a)) >> 15) + a;
}

int32_t decayCoefficient(int32_t index) {
	return xiaDecayCoef[std::clamp<int32_t>(index, 0, 959)];
}

/// TIA's Freq knob: an offset in 16.16 semitones, gentle near the centre and +-24 at the ends
int32_t tiaFreqOffset(int32_t v) {
	if (v > kKnobMax) {
		return 0x180000;
	}
	if (v >= 0x4000) {
		const int32_t d = v - 0x4000;
		const int32_t s = d / 21;
		if (d <= 0x1514) {
			return s * s * 4;
		}
		if (d <= 0x2A14) {
			return (s - 0x100) * 0x800 + 0x40000;
		}
		return (s - 0x200) * 0xC00 + 0xC0000;
	}
	const int32_t s = (0x4000 - std::max<int32_t>(v, 0)) / 21;
	if (v < 0xEC) {
		return -0x180000;
	}
	if (v < 0x15EC) {
		return -((s - 0x200) * 0xC00 + 0xC0000);
	}
	if (v < 0x2AEC) {
		return -((s - 0x100) * 0x800 + 0x40000);
	}
	return -(s * s * 4);
}

/// Samples i to i + 3 of something that goes up by step a sample
int32x4_t ramp(int32_t from, int32_t step) {
	return vmlaq_n_s32(vdupq_n_s32(from), int32x4_t{0, 1, 2, 3}, step);
}

PostMade postMade(int32_t lowPass, int32_t drive) {
	PostMade p{};
	p.lowPass = lowPass;
	p.drive = drive;
	const int32_t d = (drive < 0) ? 0 : std::min<int32_t>(drive, kKnobMax) / 0xFE;
	if (drive < 0x5F40) {
		p.foldGain = (static_cast<int16_t>(d * d) * 0x3C00) / 0x2400 + 0x400;
	}
	else {
		p.foldGain = 0x4000;
		p.saturation = (drive > 0x7EFF) ? kMax : (d - 0x60) * 0x4000000;
		p.offset = (p.saturation != 0) ? mul(0x30000000, p.saturation) : 0;
	}
	return p;
}

/// The 4-pole low-pass and its fade-in gain. The Deluge leaves it open.
/// span, bottom: the cutoff range in semitones relative to the note, which differs per engine
[[gnu::noinline]] void filter(int32_t knob, int32_t pitch, int32_t span, int32_t bottom, int32_t* buffer,
                              int32_t* lowPass) {
	int32_t cutoff = pitch - bottom * 0x10000;
	int32_t gain = 0;
	if (knob >= 0) {
		cutoff += ((knob * span) / kKnobMax) * 0x10000;
		gain = (knob < 0x100) ? 0 : (knob < 0x500) ? (knob - 0x100) * 0x1FFFFF : kMax;
	}
	const int32_t coefficient =
	    (cutoff >= 0xA00000) ? xiaLowPassCoef[0x27F] : xiaLowPassCoef[std::max<int32_t>(cutoff >> 14, 0)];
	for (int32_t i = 0; i < kBlockSize; i++) {
		int32_t x = std::clamp<int32_t>(buffer[i], -0x3FFFFFFF, 0x3FFFFFFF);
		for (int32_t k = 0; k < 4; k++) {
			x = lowPass[k] = add(lowPass[k], mul(sub(x, lowPass[k]), coefficient));
		}
		buffer[i] = (gain != kMax) ? mul(x, gain) : x;
	}
}

/// f on each of them, one after another: side by side, none waits for the one before
template <typename F, typename... Vectors>
[[gnu::always_inline]] inline void each(F f, Vectors&... x) {
	(f(x), ...);
}

/// x - the cube of it x 2^(kUp1 + kUp2) / 13.5, on sixteen samples
template <int32_t kUp1, int32_t kUp2>
[[gnu::always_inline]] inline void lessCube(int32x4_t& a, int32x4_t& b, int32x4_t& c, int32x4_t& d, int32x2_t third) {
	auto square = [](int32x4_t x) __attribute__((always_inline)) { return vqdmulhq_s32(x, x); };
	int32x4_t p = square(a), q = square(b), r = square(c), s = square(d);
	auto cube = [](int32x4_t& y, int32x4_t x) __attribute__((always_inline)) {
		if constexpr (kUp1 != 0) {
			y = vshlq_n_s32(y, kUp1);
		}
		y = vqdmulhq_s32(y, x);
	};
	cube(p, a);
	cube(q, b);
	cube(r, c);
	cube(s, d);
	each([&](int32x4_t& y) __attribute__((always_inline)) { y = vqdmulhq_lane_s32(vshlq_n_s32(y, kUp2), third, 0); }, p,
	     q, r, s);
	a = vsubq_s32(a, p);
	b = vsubq_s32(b, q);
	c = vsubq_s32(c, r);
	d = vsubq_s32(d, s);
}
constexpr int32_t kThird = 0x12F684BD;

/// The drive folder and saturator
void fold(const PostMade& p, int32_t* buffer) {
	const int32x4_t offset = vdupq_n_s32(p.offset);
	const int32x4_t half = vdupq_n_s32(0x40000000);
	const int32x4_t rail = vdupq_n_s32(0x30000000);
	const int32x2_t gain = vdup_n_s32(p.foldGain);
	const int32x2_t saturation = vdup_n_s32(p.saturation);
	for (int32_t* const end = buffer + kBlockSize; buffer != end; buffer += 8) {
		int32x4_t a = vld1q_s32(buffer), b = vld1q_s32(buffer + 4);
		// Triangle fold: wrap the scaled signal and mirror every other half
		each([&](int32x4_t& v)
		         __attribute__((always_inline)) { v = vmlaq_lane_s32(half, vshrq_n_s32(v, 10), gain, 0); },
		     a, b);
		each([&](int32x4_t& v)
		         __attribute__((always_inline)) { v = vsubq_s32(veorq_s32(v, vshrq_n_s32(v, 31)), half); },
		     a, b);
		if (p.saturation != 0) {
			each(
			    [&](int32x4_t& v) __attribute__((always_inline)) {
				    const int32x4_t below = vshrq_n_s32(v, 31);
				    const int32x4_t away = vsubq_s32(vsubq_s32(veorq_s32(rail, below), below), v);
				    v = vsubq_s32(vaddq_s32(v, vqdmulhq_lane_s32(away, saturation, 0)), offset);
			    },
			    a, b);
		}
		vst1q_s32(buffer, a);
		vst1q_s32(buffer + 4, b);
	}
}

/// The amp gain ramp, and Punch's soft clipper
void amp(const int32_t* __restrict buffer, int32_t gain, int32_t gainEnd, bool punch, int32_t* __restrict out) {
	int32_t step = gainEnd - gain;
	step = (step < 0) ? (step + 0x1F) >> 5 : step >> 5;
	int32x4_t level = ramp(gain, step);
	const int32x4_t four = vdupq_n_s32(step * 4);
	const int32x4_t rail = vdupq_n_s32(0x30000000);
	const int32x2_t third = vdup_n_s32(kThird);
	for (int32_t i = 0; i < kBlockSize; i += 16, buffer += 16, out += 16) {
		int32x4_t a = vld1q_s32(buffer), b = vld1q_s32(buffer + 4), c = vld1q_s32(buffer + 8),
		          d = vld1q_s32(buffer + 12);
		each(
		    [&](int32x4_t& v) __attribute__((always_inline)) {
			    v = vqdmulhq_s32(v, level);
			    level = vaddq_s32(level, four);
		    },
		    a, b, c, d);
		if (punch) {
			each([&](int32x4_t& v)
			         __attribute__((always_inline)) { v = vmaxq_s32(vminq_s32(v, rail), vnegq_s32(rail)); },
			     a, b, c, d);
			lessCube<0, 4>(a, b, c, d, third);
			each([&](int32x4_t& v) __attribute__((always_inline)) { v = vshlq_n_s32(v, 1); }, a, b, c, d);
		}
		vst1q_s32(out, a);
		vst1q_s32(out + 4, b);
		vst1q_s32(out + 8, c);
		vst1q_s32(out + 12, d);
	}
}

/// The output stage both engines share
[[gnu::noinline]] void output(const PostMade& p, int32_t* __restrict buffer, int32_t gain, int32_t gainEnd, bool punch,
                              int32_t* __restrict out) {
	if (p.drive > 0xFD) {
		fold(p, buffer);
	}
	amp(buffer, gain, gainEnd, punch, out);
}

/// What a block goes through from here
void post(const PostMade& p, int32_t pitch, int32_t span, int32_t bottom, int32_t* buffer, int32_t* lowPass) {
	if (p.lowPass >= 0x7C00) {
		std::fill(lowPass, lowPass + 4, buffer[kBlockSize - 1]);
	}
	else {
		filter(p.lowPass, pitch, span, bottom, buffer, lowPass);
	}
}

using Wave = int16_t[kBlockSize];

/// Another oscillator moving a phase
struct Mod {
	const int16_t* wave;
	int32_t depth; ///< 0 to 0x7FFFF
};

/// Eight samples of a phase going up by a step a sample, moved by kMods others
template <int32_t kMods>
struct Phases {
	uint32x4_t low, high;
	uint32x4_t eight;
	std::array<const int16_t*, kMods> waves;
	std::array<int16x4_t, kMods> depths;

	[[gnu::always_inline]] Phases(uint32_t phase, uint32_t step, const std::array<Mod, kMods>& mods) {
		for (int32_t k = 0; k < kMods; k++) {
			waves[k] = mods[k].wave;
			depths[k] = vreinterpret_s16_s32(vdup_n_s32((mods[k].depth & 15) | ((mods[k].depth >> 4) << 16)));
		}
		// The first sample is a step in
		low = vmlaq_n_u32(vdupq_n_u32(phase), uint32x4_t{1, 2, 3, 4}, step);
		high = vaddq_u32(low, vdupq_n_u32(step * 4));
		eight = vdupq_n_u32(step * 8);
	}
	[[gnu::always_inline]] uint32x4x2_t next(int32_t i) {
		uint32x4x2_t now{{low, high}};
		low = vaddq_u32(low, eight);
		high = vaddq_u32(high, eight);
		if constexpr (kMods > 0) {
			// wave x depth in two parts of 16 bits
			int32x4x2_t coarse;
			for (int32_t k = 0; k < kMods; k++) {
				const int16x8_t x = vld1q_s16(waves[k] + i);
				const int16x4_t d = depths[k];
				coarse.val[0] = (k == 0) ? vmull_lane_s16(vget_low_s16(x), d, 1)
				                         : vmlal_lane_s16(coarse.val[0], vget_low_s16(x), d, 1);
				coarse.val[1] = (k == 0) ? vmull_lane_s16(vget_high_s16(x), d, 1)
				                         : vmlal_lane_s16(coarse.val[1], vget_high_s16(x), d, 1);
				now.val[0] =
				    vreinterpretq_u32_s32(vmlal_lane_s16(vreinterpretq_s32_u32(now.val[0]), vget_low_s16(x), d, 0));
				now.val[1] =
				    vreinterpretq_u32_s32(vmlal_lane_s16(vreinterpretq_s32_u32(now.val[1]), vget_high_s16(x), d, 0));
			}
			now.val[0] = vaddq_u32(now.val[0], vreinterpretq_u32_s32(vshlq_n_s32(coarse.val[0], 4)));
			now.val[1] = vaddq_u32(now.val[1], vreinterpretq_u32_s32(vshlq_n_s32(coarse.val[1], 4)));
		}
		return now;
	}
};

/// Where in xiaSine the phases are, in bytes
[[gnu::always_inline]] inline uint16x8_t places(const uint32x4x2_t& phases) {
	const uint16x8_t top = vcombine_u16(vshrn_n_u32(phases.val[0], 16), vshrn_n_u32(phases.val[1], 16));
	return vshlq_n_u16(vshrq_n_u16(top, 6), 1);
}

typedef uint32_t Two [[gnu::may_alias]];
/// Two halves put in a word
[[gnu::always_inline]] inline void put(Two& to, uint32_t low, uint32_t high) {
#if defined(__arm__)
	asm("pkhbt %0, %0, %1, lsl #16" : "+r"(low) : "r"(high));
	to = low;
	asm volatile("" ::: "memory"); // Or the compiler gathers four of these in a NEON register, by way of the stack
#else
	to = low | (high << 16);
#endif
}

/// Puts what's there in their place
[[gnu::noinline]] void look(int16_t* wave) {
	Two* p = reinterpret_cast<Two*>(wave);
	auto at = [](uint32_t place) __attribute__((always_inline)) {
		return *reinterpret_cast<const uint16_t*>(reinterpret_cast<const char*>(xiaSine) + place);
	};
	for (Two* const end = p + kBlockSize / 2; p != end; p += 4) {
		const uint32_t a = p[0], b = p[1], c = p[2], d = p[3];
		const uint32_t a0 = at(a & 0xFFFF), a1 = at(a >> 16), b0 = at(b & 0xFFFF), b1 = at(b >> 16);
		const uint32_t c0 = at(c & 0xFFFF), c1 = at(c >> 16), d0 = at(d & 0xFFFF), d1 = at(d >> 16);
		put(p[0], a0, a1);
		put(p[1], b0, b1);
		put(p[2], c0, c1);
		put(p[3], d0, d1);
	}
}

/// A block of a sine
template <int32_t kMods>
[[gnu::noinline]] void sines(uint32_t phase, uint32_t step, const std::array<Mod, kMods>& mods, int16_t* wave) {
	Phases<kMods> phases{phase, step, mods};
	for (int32_t i = 0; i < kBlockSize; i += 16) {
		const uint16x8_t a = places(phases.next(i));
		const uint16x8_t b = places(phases.next(i + 8));
		vst1q_s16(wave + i, vreinterpretq_s16_u16(a));
		vst1q_s16(wave + i + 8, vreinterpretq_s16_u16(b));
	}
	look(wave);
}

/// buffer += wave x gain
[[gnu::noinline]] void mix(int32_t* __restrict buffer, const int16_t* __restrict wave, int16_t gain) {
	const int16x4_t by = vdup_n_s16(gain);
	for (int32_t i = 0; i < kBlockSize; i += 8) {
		const int16x8_t x = vld1q_s16(wave + i);
		const int32x4_t a = vmlal_s16(vld1q_s32(buffer + i), vget_low_s16(x), by);
		const int32x4_t b = vmlal_s16(vld1q_s32(buffer + i + 4), vget_high_s16(x), by);
		vst1q_s32(buffer + i, a);
		vst1q_s32(buffer + i + 4, b);
	}
}
void clear(int32_t* buffer) {
	for (int32_t i = 0; i < kBlockSize; i += 4) {
		vst1q_s32(buffer + i, vdupq_n_s32(0));
	}
}

} // namespace

// TIA -----------------------------------------------------------------------------------------------------------------

void reset(TiaState& s) {
	s = TiaState{};
	s.declick = kMax;
}

void prepare(TiaMade& m, const TiaSettings& t) {
	m.variant = (static_cast<uint32_t>(t.variant) > 2) ? 0 : t.variant;
	m.punch = t.punch != 0;
	m.endless = t.decay >= kKnobMax;
	m.decay = decayCoefficient(decayIndex(t.decay) + (m.punch ? 0x20 : 0));
	int32_t level[3];
	for (int32_t i = 0; i < 3; i++) {
		m.offset[i] = tiaFreqOffset(t.freq[i]);
		const int32_t x = std::clamp<int32_t>(t.blendex[i], 0, 0x7FFF);
		level[i] = 0x7FFF - x;
		m.depth[i] = static_cast<int32_t>((static_cast<int64_t>(x) * 0x26666) >> 15);
	}
	int32_t sum = level[0] + level[1] + level[2];
	m.level[3] = 0;
	if (m.variant != 2) {
		sum += 0x7FFF;
		m.level[3] = static_cast<int16_t>(0x3FFF0001 / std::max<int32_t>(sum, 0x2000));
	}
	for (int32_t i = 0; i < 3; i++) {
		m.level[i] = static_cast<int16_t>((level[i] * 0x7FFF) / std::max<int32_t>(sum, 0x2000));
	}
	m.post = postMade(t.lowPass, t.drive);
	m.pitch = -1;
}

void render(TiaState& s, TiaMade& m, const Note& note, int32_t* out) {
	if (note.trigger) {
		std::fill(s.phase, s.phase + 4, 0);
		s.feedback = 0;
		s.envelope = kMax;
		s.declick = kMax;
		s.active = 1;
		s.held = note.held;
	}
	else {
		if (!note.held) {
			s.held = 0;
		}
		if (!s.active) {
			std::fill(out, out + kBlockSize, 0);
			return;
		}
	}

	// Amp envelope: one exponential step per block
	const int32_t envelope = s.envelope;
	if (!s.held && !m.endless) {
		s.envelope = part(envelope, m.decay);
	}
	const int32_t declick = s.declick;
	s.declick = note.fadeOut ? 0 : kMax;

	if (note.pitch != m.pitch) {
		m.pitch = note.pitch;
		for (int32_t i = 0; i < 3; i++) {
			m.step[i] = increment(note.pitch + m.offset[i]);
		}
		m.step[3] = increment(note.pitch);
	}

	alignas(16) int32_t buffer[kBlockSize];
	clear(buffer);
	alignas(16) Wave a, b, c;
	const int32_t* const depth = m.depth;
	const uint32_t* const step = m.step;
	const uint32_t* const phase = s.phase;
	if ((depth[0] | depth[1] | depth[2]) == 0) {
		// Nothing moves another: any that play the same one are worked out once
		int32_t level[4] = {m.level[0], m.level[1], m.level[2], m.level[3]};
		for (int32_t i = 0; i < 4; i++) {
			for (int32_t k = i + 1; k < 4; k++) {
				if (phase[k] == phase[i] && step[k] == step[i]) {
					level[i] += level[k];
					level[k] = 0;
				}
			}
			if (level[i] != 0) {
				sines<0>(phase[i], step[i], {}, a);
				mix(buffer, a, static_cast<int16_t>(level[i]));
			}
		}
		if (m.variant == 2) {
			s.feedback = sine(phase[2] + step[2] * static_cast<uint32_t>(kBlockSize));
		}
	}
	else {
		switch (m.variant) {
		case 0:
			sines<0>(phase[0], step[0], {}, a);
			sines<0>(phase[1], step[1], {}, b);
			sines<0>(phase[2], step[2], {}, c);
			mix(buffer, a, m.level[0]);
			mix(buffer, b, m.level[1]);
			mix(buffer, c, m.level[2]);
			sines<3>(phase[3], step[3], {Mod{a, depth[0]}, Mod{b, depth[1]}, Mod{c, depth[2]}}, a);
			mix(buffer, a, m.level[3]);
			break;
		case 1:
			sines<0>(phase[0], step[0], {}, a);
			mix(buffer, a, m.level[0]);
			sines<1>(phase[1], step[1], {Mod{a, depth[0]}}, a);
			mix(buffer, a, m.level[1]);
			sines<1>(phase[2], step[2], {Mod{a, depth[1]}}, a);
			mix(buffer, a, m.level[2]);
			sines<1>(phase[3], step[3], {Mod{a, depth[2]}}, a);
			mix(buffer, a, m.level[3]);
			break;
		default: {
			// Round and round: one sample at a time
			uint32_t p0 = phase[0], p1 = phase[1], p2 = phase[2];
			int32_t z = s.feedback;
			for (int32_t i = 0; i < kBlockSize; i++) {
				p0 += step[0];
				p1 += step[1];
				p2 += step[2];
				const int32_t x = sine(p0 + wrap(depth[2], z));
				const int32_t y = sine(p1 + wrap(depth[0], x));
				z = sine(p2 + wrap(depth[1], y));
				a[i] = static_cast<int16_t>(x);
				b[i] = static_cast<int16_t>(y);
				c[i] = static_cast<int16_t>(z);
			}
			s.feedback = z;
			mix(buffer, a, m.level[0]);
			mix(buffer, b, m.level[1]);
			mix(buffer, c, m.level[2]);
			break;
		}
		}
	}
	for (int32_t i = 0; i < 4; i++) {
		s.phase[i] += step[i] * static_cast<uint32_t>(kBlockSize);
	}

	post(m.post, note.pitch, 0x78, 0x18, buffer, s.lowPass);
	output(m.post, buffer, part(envelope, declick), part(s.envelope, s.declick), m.punch, out);

	if (!m.endless && s.envelope < kEndEnvelope && !note.trigger && !s.held) {
		s.active = 0;
	}
}

// IIA -----------------------------------------------------------------------------------------------------------------

namespace {

/// a, or as much of the way to b as morph says
[[gnu::always_inline]] inline int16x8_t between(int16x8_t a, int16x8_t b, int16x4_t morph) {
	const int32x4_t low = vmlsl_s16(vmull_s16(vget_low_s16(b), morph), vget_low_s16(a), morph);
	const int32x4_t high = vmlsl_s16(vmull_s16(vget_high_s16(b), morph), vget_high_s16(a), morph);
	return vaddq_s16(a, vcombine_s16(vshrn_n_s32(low, 15), vshrn_n_s32(high, 15)));
}

/// IIA's shape morph across its three regions: sine to triangle, triangle to square, square to saw. All q15.
template <int32_t kMods>
[[gnu::noinline]] void shaped(int32_t region, int16_t amount, uint32_t phase, uint32_t step,
                              const std::array<Mod, kMods>& mods, int16_t* __restrict wave) {
	Phases<kMods> phases{phase, step, mods};
	alignas(16) Wave triangles;
	const int16x4_t morph = vdup_n_s16(amount);
	const uint32x4_t quarter = vdupq_n_u32(0x40000000u);
	const int16x8_t top = vdupq_n_s16(0x7FFF);
	for (int32_t i = 0; i < kBlockSize; i += 8) {
		const uint32x4x2_t p = phases.next(i);
		const int16x8_t saw = vreinterpretq_s16_u16(vcombine_u16(vshrn_n_u32(p.val[0], 16), vshrn_n_u32(p.val[1], 16)));
		if (region >= 2) {
			// From one square to the saw
			const int16x8_t half = vshrq_n_s16(saw, 15);
			const int16x8_t square = vsubq_s16(veorq_s16(top, half), half);
			vst1q_s16(wave + i, between(square, saw, morph));
			continue;
		}
		int16x4_t t[2];
		for (int32_t k = 0; k < 2; k++) {
			const int32x4_t u = vreinterpretq_s32_u32(vaddq_u32(p.val[k], quarter));
			t[k] = vshrn_n_s32(veorq_s32(u, vshrq_n_s32(u, 31)), 15);
		}
		const int16x8_t triangle = veorq_s16(vcombine_s16(t[0], t[1]), vdupq_n_s16(-0x8000));
		if (region == 1) {
			const int16x8_t half = vshrq_n_s16(saw, 15);
			vst1q_s16(wave + i, between(triangle, vsubq_s16(veorq_s16(top, half), half), morph));
		}
		else {
			vst1q_s16(triangles + i, triangle);
			vst1q_s16(wave + i, vreinterpretq_s16_u16(places(p)));
		}
	}
	if (region == 0) {
		look(wave);
		if (amount != 0) {
			for (int32_t i = 0; i < kBlockSize; i += 8) {
				vst1q_s16(wave + i, between(vld1q_s16(wave + i), vld1q_s16(triangles + i), morph));
			}
		}
	}
}

/// The strike: a burst of noise, its level going up by step a sample
void strikeNoise(uint32_t& seed, int32_t level, int32_t step, int32_t* __restrict buffer) {
	constexpr uint32_t kA = 0x19660Du;
	constexpr uint32_t kC = 0x3C6EF35Fu;
	const int32x4_t rail = vdupq_n_s32(0x3FFFFFFF);
	if (level + step * kBlockSize <= 0) [[unlikely]] {
		// It stops where it gets to nothing, if it's exactly there
		for (int32_t i = 0; i < kBlockSize && level != 0; i++, level += step) {
			seed = seed * kA + kC;
			buffer[i] = std::clamp<int32_t>(add(buffer[i], part(static_cast<int32_t>(seed) >> 1, level)), -0x3FFFFFFF,
			                                0x3FFFFFFF);
		}
		return;
	}
	uint32_t first[8];
	for (uint32_t& v : first) {
		v = seed = seed * kA + kC;
	}
	// Eight steps of the generator in one
	constexpr uint32_t kA2 = kA * kA, kC2 = kC * (1u + kA);
	constexpr uint32_t kA4 = kA2 * kA2, kC4 = kC2 * (1u + kA2);
	const uint32x2_t a8 = vdup_n_u32(kA4 * kA4);
	const uint32x4_t c8 = vdupq_n_u32(kC4 * (1u + kA4));
	uint32x4_t p = vld1q_u32(first), q = vld1q_u32(first + 4);
	int32x4_t levels = ramp(level, step);
	const int32x4_t four = vdupq_n_s32(step * 4);
	for (int32_t i = 0;;) {
		auto noise = [&](uint32x4_t seeds) __attribute__((always_inline)) {
			const int32x4_t x = vqdmulhq_s32(vshrq_n_s32(vreinterpretq_s32_u32(seeds), 1), levels);
			levels = vaddq_s32(levels, four);
			return x;
		};
		int32x4_t a = noise(p), b = noise(q);
		i += 8;
		if (i != kBlockSize) {
			p = vmlaq_lane_u32(c8, p, a8, 0);
			q = vmlaq_lane_u32(c8, q, a8, 0);
		}
		a = vaddq_s32(vld1q_s32(buffer), a);
		b = vaddq_s32(vld1q_s32(buffer + 4), b);
		vst1q_s32(buffer, vmaxq_s32(vminq_s32(a, rail), vnegq_s32(rail)));
		vst1q_s32(buffer + 4, vmaxq_s32(vminq_s32(b, rail), vnegq_s32(rail)));
		buffer += 8;
		if (i == kBlockSize) {
			break;
		}
	}
	seed = vgetq_lane_u32(q, 3);
}

/// buffer x k / 1024, clipped, then x - x^3 / 3-ish. k is 0x100 to 0x800.
void saturate(int32_t* __restrict buffer, int32_t k) {
	// All of k's bits at the top of a word, and what's left of the shift on the sample. What clips there is well past
	// clipping after.
	const int32_t up = (k < 0x400) ? 0 : (k < 0x800) ? 1 : 2;
	const int32x4_t shift = vdupq_n_s32(up);
	const int32x2_t gain = vdup_n_s32(k << (21 - up));
	const int32x2_t third = vdup_n_s32(kThird);
	const int32x4_t rail = vdupq_n_s32(0x18000000);
	for (int32_t* const end = buffer + kBlockSize; buffer != end; buffer += 16) {
		int32x4_t a = vld1q_s32(buffer), b = vld1q_s32(buffer + 4), c = vld1q_s32(buffer + 8),
		          d = vld1q_s32(buffer + 12);
		each([&](int32x4_t& v) __attribute__((always_inline)) { v = vqdmulhq_lane_s32(vqshlq_s32(v, shift), gain, 0); },
		     a, b, c, d);
		each([&](int32x4_t& v) __attribute__((always_inline)) { v = vmaxq_s32(vminq_s32(v, rail), vnegq_s32(rail)); },
		     a, b, c, d);
		lessCube<3, 3>(a, b, c, d, third);
		each([&](int32x4_t& v) __attribute__((always_inline)) { v = vshlq_n_s32(v, 2); }, a, b, c, d);
		vst1q_s32(buffer, a);
		vst1q_s32(buffer + 4, b);
		vst1q_s32(buffer + 8, c);
		vst1q_s32(buffer + 12, d);
	}
}

} // namespace

void reset(IiaState& s) {
	s = IiaState{};
	s.attack = kMax;
	s.noiseSeed = 0x3C6EF372;
	s.declick = kMax;
}

void prepare(IiaMade& m, const IiaSettings& t) {
	m.variant = (static_cast<uint32_t>(t.variant) > 2) ? 0 : t.variant;
	m.punch = t.punch != 0;
	m.decay = decayCoefficient(decayIndex(std::clamp<int32_t>(t.decay, 0, 0x7FFF)) + (m.punch ? 0x20 : 0));

	// The attack setting does double duty: below 0x4000 it sets the strike level, above 0x4400 the attack time
	int32_t attackIndex = t.attack >> 8;
	int32_t strikeLevel = 0;
	if (t.attack < 0) {
		attackIndex = 0;
		strikeLevel = 0x7FFF;
	}
	else if (attackIndex < 0x40) {
		strikeLevel = ((0x40 - attackIndex) * 0x7FFF) >> 6;
	}
	attackIndex = std::min<int32_t>(attackIndex, 0x7F);
	m.attackStep = (attackIndex >= 0x45) ? xiaAttackStep[attackIndex - 0x40] : 0;
	m.strikeLevel = strikeLevel;
	m.strikeDecay = xiaDecayCoef[((strikeLevel * 0xC0) >> 15) + 0x155];

	const int32_t weight = std::clamp<int32_t>(t.weight, 0, kKnobMax);
	const int32_t alloy = std::clamp<int32_t>(t.alloy, 0, kKnobMax);

	// Shape: three morph regions across the knob
	if (t.shape >= kKnobMax) {
		m.region = 3;
		m.morph = 0x7FFF;
	}
	else {
		const int32_t raw = (t.shape < 0) ? 0 : (t.shape * 0x180) / kKnobMax;
		m.region = raw >> 7;
		m.morph = static_cast<int16_t>((raw - std::min<int32_t>(m.region, 2) * 0x80) * 0x100);
	}

	// The partials' ratios, 16.16, interpolated across Weight
	const bool chained = m.variant == 2;
	const int32_t* row = (chained ? xiaRatioFm : xiaRatioAdditive) + (weight >> 8);
	for (int32_t k = 0; k < (chained ? 8 : 6); k++, row += 129) {
		m.ratio[k] = static_cast<uint32_t>(
		    static_cast<int32_t>((static_cast<int64_t>(row[1] - row[0]) * ((weight & 0xFF) << 7)) >> 15) + row[0]);
	}
	if (chained) {
		m.depth = (alloy * 0x50A) >> 8;
		m.depth += static_cast<int32_t>((static_cast<int64_t>(m.depth) * strikeLevel) >> 15);
	}
	else {
		// Their levels fall away more slowly as Alloy rises
		int32_t level[6];
		level[0] = 0x7FFF;
		int32_t a = ((((alloy * 0x1400) / kKnobMax) & 0xFFFF) << 5);
		int32_t fall = 0x731B;
		int32_t sum = level[0];
		for (int32_t k = 1; k < 6; k++) {
			level[k] = (std::clamp<int32_t>(a, 0, 0x7FFF) * fall) >> 15;
			sum += level[k];
			a -= 0x8000;
			fall -= 0xCE4;
		}
		for (int32_t k = 0; k < 6; k++) {
			// A silent partial doesn't even advance its phase
			m.level[k] = (level[k] == 0) ? int16_t{-1} : static_cast<int16_t>((level[k] * 0x7FFF) / sum);
		}
	}

	// Saturator, driven harder as Weight rises and Alloy falls
	m.saturation = 0;
	if (t.weight > 0) {
		m.saturation = (static_cast<int16_t>(static_cast<int16_t>((alloy * alloy) / -0xFE00) + kKnobMax)
		                * static_cast<int16_t>((weight * 0x700) / kKnobMax))
		                   / kKnobMax
		               + 0x100;
	}
	m.post = postMade(t.lowPass, t.drive);
	m.pitch = -1;
}

void render(IiaState& s, IiaMade& m, const Note& note, int32_t* out) {
	if (note.trigger) {
		std::fill(s.phase, s.phase + 8, 0);
		s.envelope = kMax;
		s.attack = (m.attackStep != 0) ? 0 : kMax;
		s.strike = (m.variant == 0) ? m.strikeLevel << 15 : 0;
		s.pitchDrop = kMax;
		s.declick = kMax;
		s.active = 1;
		s.held = note.held;
	}
	else {
		if (!note.held) {
			s.held = 0;
		}
		if (!s.active) {
			std::fill(out, out + kBlockSize, 0);
			return;
		}
	}

	// Envelopes, one step per block
	const int32_t envelope = s.envelope;
	if (!s.held) {
		s.envelope = part(envelope, m.decay);
	}
	const int32_t attack = s.attack;
	s.attack = kMax;
	if (m.attackStep != 0) {
		// The ramp wraps past full scale, which counts as finished
		const int32_t next = add(m.attackStep, attack);
		s.attack = (next < 0) ? kMax : next;
	}
	const int32_t declick = s.declick;
	s.declick = note.fadeOut ? 0 : kMax;
	const int32_t strike = s.strike;
	s.strike = part(strike, m.strikeDecay);

	int32_t pitch = note.pitch;
	if (m.variant == 1) {
		const int32_t drop = s.pitchDrop;
		s.pitchDrop = part(drop, xiaDecayCoef[374]);
		pitch = add(pitch, part(m.strikeLevel * 0x48 + 0xC0000, drop));
	}
	const bool chained = m.variant == 2;
	if (pitch != m.pitch) {
		m.pitch = pitch;
		const uint32_t base = increment(pitch);
		for (int32_t k = 0; k < (chained ? 8 : 6); k++) {
			m.step[k] = static_cast<uint32_t>((static_cast<uint64_t>(m.ratio[k]) * base) >> 16);
		}
	}

	alignas(16) int32_t buffer[kBlockSize];
	clear(buffer);
	alignas(16) Wave wave;
	if (chained) {
		// H: seven sines in a phase modulation chain, modulator > 6 > 5 > ... > 1, into the shaped carrier. The depth
		// follows the amp decay, but never below a quarter.
		const int32_t depth = part(m.depth, std::max<int32_t>(envelope, 0x1FFFFFFF));
		if (depth == 0) {
			shaped<0>(m.region, m.morph, s.phase[0], m.step[0], {}, wave);
		}
		else {
			alignas(16) Wave mod;
			sines<0>(s.phase[7], m.step[7], {}, mod);
			for (int32_t k = 6; k >= 1; k--) {
				sines<1>(s.phase[k], m.step[k], {Mod{mod, depth}}, mod);
			}
			shaped<1>(m.region, m.morph, s.phase[0], m.step[0], {Mod{mod, depth}}, wave);
		}
		for (int32_t k = 0; k < 8; k++) {
			s.phase[k] += m.step[k] * kBlockSize;
		}
		for (int32_t i = 0; i < kBlockSize; i += 4) {
			vst1q_s32(buffer + i, vshll_n_s16(vld1_s16(wave + i), 15));
		}
	}
	else {
		// G and I: six partials added
		for (int32_t k = 0; k < 6; k++) {
			if (m.level[k] < 0) {
				continue;
			}
			if (m.step[k] <= 0x7D000000) {
				shaped<0>(m.region, m.morph, s.phase[k], m.step[k], {}, wave);
				mix(buffer, wave, m.level[k]);
			}
			s.phase[k] += m.step[k] * kBlockSize;
		}
	}

	if (strike != 0) {
		int32_t step = s.strike - strike;
		step = (step < 0) ? (step + 0x1F) >> 5 : step >> 5;
		strikeNoise(s.noiseSeed, strike, step, buffer);
	}
	if (m.saturation != 0) {
		saturate(buffer, m.saturation);
	}
	post(m.post, note.pitch, 0xA8, 0x48, buffer, s.lowPass);
	// Amp decay x attack x declick, ramped across the block
	output(m.post, buffer, part(part(envelope, attack), declick), part(part(s.envelope, s.attack), s.declick), m.punch,
	       out);

	if (s.envelope < kEndEnvelope && s.strike < kEndEnvelope && !note.trigger && !s.held) {
		s.active = 0;
	}
}

} // namespace deluge::dsp::drum_synth::xia
