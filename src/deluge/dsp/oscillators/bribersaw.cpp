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

#include "dsp/oscillators/bribersaw.h"
#include "processing/engines/cpu_variant.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>
#include <cstddef>

/// The vector code here is written out. Left to itself the compiler also pairs up whole number stores through the NEON
/// registers, and each trip there and back costs the A9 more than the step it is for.
#define BRIBERSAW_LOOPS [[gnu::noinline, gnu::hot, gnu::optimize("no-tree-slp-vectorize", "no-tree-loop-vectorize")]]
/// The same, in the order it is written: moved about, it runs out of registers and goes through the stack
#define BRIBERSAW_IN_ORDER                                                                                             \
	[[gnu::noinline, gnu::hot, gnu::optimize("no-tree-slp-vectorize", "no-tree-loop-vectorize", "no-schedule-insns")]]

namespace deluge::dsp {

namespace {

/// Which saw is in each lane: DENSITY brings them in as 0 (the centre one), then the sides from the inside out. Each
/// group (four lanes) gets one saw of each pair, alternating sides, so both have inner and outer saws from both sides
/// of the pitch
constexpr int8_t kSawInLane[8] = {1, 4, 5, 8, 2, 3, 6, 7};
/// Its detune relative to the outer pair's, asymmetric so the beating never lines up into one obvious period
constexpr float kOffsets[8] = {-0.236f, 0.441f, -0.741f, 0.966f, 0.214f, -0.471f, 0.709f, -1.f};

/// Samples per pass. Times in a pass are in samples with 24 bits below the point, so 64 leaves room to add a period
constexpr int32_t kChunk = 64;
constexpr int32_t kTimeBits = 24;
/// While a note holds, times are in 2^20ths, up to 4096 samples, and worked out again before this many
constexpr int32_t kHeldBits = 20;
constexpr int32_t kHeldFor = 2048;
constexpr int32_t kHeldMoving = 160; ///< And while its pitch drifts
/// A sweep of SHIFT moves the pitch of the synced saws in steps of at least a 64th of an octave, or this many samples
constexpr int32_t kShiftEvery = 48;

/// One over the pitch of a saw that isn't there: its next wrap never comes
constexpr float kNever = 1e30f;

constexpr float kTwoTo31 = 2147483648.f;

/// SHIFT's FEEDBACK final value at the top of the knob: twice the param's neutral value
constexpr float kShiftFull = 2.f * 5931642.f;

uint32_t randomState = 0x9E3779B9u;

uint32_t nextRandom() {
	uint32_t x = randomState;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	randomState = x;
	return x;
}

/// What pow2() makes of 0: the centre saw takes it too, so it beats with the sides as it always has
constexpr float kUnity = 0.9998124567f;

/// 2^p (cubic fit, within 0.02%: far under a cent)
float pow2(float p) {
	p = std::clamp(p, -126.f, 126.f);
	int32_t whole = static_cast<int32_t>(p);
	whole -= (p < static_cast<float>(whole)) ? 1 : 0; // floor
	const float f = p - static_cast<float>(whole);    // 0 to 1
	const float scale = std::bit_cast<float>(static_cast<uint32_t>(whole + 127) << 23);
	return scale * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + kUnity);
}

/// The same for four, each from -126 to 126
[[gnu::always_inline]] inline float32x4_t pow2(float32x4_t p) {
	int32x4_t whole = vcvtq_s32_f32(p);
	whole = vaddq_s32(whole, vreinterpretq_s32_u32(vcltq_f32(p, vcvtq_f32_s32(whole)))); // floor
	const float32x4_t f = vsubq_f32(p, vcvtq_f32_s32(whole));
	float32x4_t y = vmlaq_f32(vdupq_n_f32(0.2241283727f), f, vdupq_n_f32(0.0790204128f));
	y = vmlaq_f32(vdupq_n_f32(0.6968362422f), y, f);
	y = vmlaq_f32(vdupq_n_f32(kUnity), y, f);
	return vmulq_f32(y, vreinterpretq_f32_s32(vshlq_n_s32(vaddq_s32(whole, vdupq_n_s32(127)), 23)));
}

constexpr uint32_t kTop = 0x80000000u;

/// A gain of 1, 2^30, less a hair: nine squares with a full sub reach the very end of the range
constexpr int32_t kFull = (1 << 30) - (1 << 14);

[[gnu::always_inline]] inline int32_t mulHigh(int32_t a, int32_t b) {
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 32);
}

/// Four numbers down to two: the pairs' sums
[[gnu::always_inline]] inline int32x2_t fold(int32x4_t v) {
	return vadd_s32(vget_low_s32(v), vget_high_s32(v));
}

/// How long until ramps at x wrap, given one over their increments: in samples, as kTimeBits. Past the end of the range
/// it stays there.
[[gnu::always_inline]] inline uint32x4_t samplesFor(uint32x4_t x, float32x4_t inverse) {
	const uint32x4_t room = veorq_u32(x, vdupq_n_u32(~kTop));
	return vcvtq_n_u32_f32(vmulq_f32(vcvtq_f32_u32(room), inverse), kTimeBits);
}
/// The same for all the lanes side by side, so that each fills the wait of the ones before
[[gnu::always_inline]] inline void samplesFor(uint32_t* to, const uint32x4x3_t& x, const float32x4x3_t& inverse) {
	const uint32x4_t flip = vdupq_n_u32(~kTop);
	const float32x4_t a = vcvtq_f32_u32(veorq_u32(x.val[0], flip)), b = vcvtq_f32_u32(veorq_u32(x.val[1], flip)),
	                  c = vcvtq_f32_u32(veorq_u32(x.val[2], flip));
	const float32x4_t d = vmulq_f32(a, inverse.val[0]), e = vmulq_f32(b, inverse.val[1]),
	                  f = vmulq_f32(c, inverse.val[2]);
	const uint32x4_t g = vcvtq_n_u32_f32(d, kTimeBits), h = vcvtq_n_u32_f32(e, kTimeBits),
	                 i = vcvtq_n_u32_f32(f, kTimeBits);
	vst1q_u32(to, g);
	vst1q_u32(to + 4, h);
	vst1q_u32(to + 8, i);
}
/// A whole cycle's, held where a time in the pass plus it still fits
[[gnu::always_inline]] inline void periodsFor(uint32_t* to, const float32x4x3_t& inverse) {
	const uint32x4_t most = vdupq_n_u32(0x7FFFFFFFu);
	const float32x4_t cycle = vdupq_n_f32(4294967296.f);
	const float32x4_t a = vmulq_f32(inverse.val[0], cycle), b = vmulq_f32(inverse.val[1], cycle),
	                  c = vmulq_f32(inverse.val[2], cycle);
	const uint32x4_t d = vcvtq_n_u32_f32(a, kTimeBits), e = vcvtq_n_u32_f32(b, kTimeBits),
	                 f = vcvtq_n_u32_f32(c, kTimeBits);
	vst1q_u32(to, vminq_u32(d, most));
	vst1q_u32(to + 4, vminq_u32(e, most));
	vst1q_u32(to + 8, vminq_u32(f, most));
}
/// Signed ramps, a quarter down
[[gnu::always_inline]] inline int32x4x3_t quarters(const uint32x4x3_t& x) {
	return {vshrq_n_s32(vreinterpretq_s32_u32(x.val[0]), 2), vshrq_n_s32(vreinterpretq_s32_u32(x.val[1]), 2),
	        vshrq_n_s32(vreinterpretq_s32_u32(x.val[2]), 2)};
}
/// Four phases or increments summed a quarter down, for the two groups, and the centre's
[[gnu::always_inline]] inline void sumsOf(int32_t* to, const int32x4x3_t& quarter) {
	vst1_s32(to, vpadd_s32(fold(quarter.val[0]), fold(quarter.val[1])));
	vst1_lane_s32(to + 2, vget_low_s32(quarter.val[2]), 0);
}

/// Steps down by height at a time: the line drops over the sample it falls in, by as much of it as comes after the
/// step, and the rest on the next
template <int32_t kBits = kTimeBits>
[[gnu::always_inline]] inline void stepDown(uint32_t* steps, uint32_t time, int32_t height) {
	uint32_t* at = steps + (time >> kBits);
	const int32_t late = mulHigh(height, static_cast<int32_t>((time << (32 - kBits)) >> 1)) << 1;
	at[0] -= height - late;
	at[1] -= late;
}

/// All of a free running saw's wraps before end
[[gnu::always_inline]] inline void wraps(uint32_t* steps, uint32_t time, const uint32_t* period, uint32_t end,
                                         int32_t height) {
	while (time < end) [[unlikely]] {
		stepDown(steps, time, height);
		time += *period;
	}
}

/// Where a saw synced to a master is, for one pass
struct Synced {
	uint32_t restart, masterPeriod; ///< When the master next restarts it, and how often
	uint32_t wrap, period;          ///< Its own next wrap (counted from here), and how often
	uint32_t firstWrap;             ///< Its first wrap's time after a restart
	int32_t wrapsDone;              ///< Since the master's last restart
	int32_t ratio;                  ///< 16.16
	uint32_t increment;             ///< Its own
};
/// Its wraps and restarts before end. A restart is a plain step: the sample it falls in is the ramp's own value, as
/// against the line's, which runs half an increment behind.
BRIBERSAW_LOOPS void syncedSteps(uint32_t* steps, const Synced& from, int32_t samples, int32_t height) {
	const uint32_t end = static_cast<uint32_t>(samples) << kTimeBits;
	// height is a whole cycle's, 2^32 of phase
	Synced s = from;
	const int32_t half = mulHigh(height, static_cast<int32_t>(s.increment >> 1));
	while (true) {
		// A wrap that falls in the restart's own sample is never heard
		const uint32_t stop = std::min(s.restart & ~((1u << kTimeBits) - 1), end);
		while (s.wrap < stop) {
			stepDown(steps, s.wrap, height);
			s.wrapsDone++;
			s.wrap += s.period;
		}
		if (s.restart >= end) {
			return;
		}
		uint32_t* at = steps + (s.restart >> kTimeBits);
		at[0] += (mulHigh(height, ((s.wrapsDone << 16) - s.ratio) * (1 << 14)) << 2) + half;
		at[1] -= half;
		s.wrap = s.restart + s.firstWrap;
		s.wrapsDone = 0;
		s.restart += s.masterPeriod;
	}
}

} // namespace

/// A held stack, as glide() plays it: 1 = 2^29 as in a Pass, times in 2^20ths of a sample since hold(). A song
/// with a few dozen tracks goes through both caches between one render and the next, so every line of this a render
/// reads comes from main memory, for every voice: what counts is how few there are.
struct Bribersaw::Held {
	uint32_t pitch; ///< 0 = not taken up
	uint32_t now;   ///< Samples since hold()
	uint32_t next;  ///< When the next wrap of any of them comes
	uint32_t line; ///< The left (or mono)
	int32_t rise;
	// The settings it's for
	int32_t waveIndex, shift;
	uint32_t others; ///< density, width, sub and the switches; the top bit, that the last render's pitch was another
	// Second and third: only when something wraps
	uint32_t wrap[kSub + 2];
	int32_t gain, sub, near, far;
	uint32_t line2; ///< The right side's
	// Fourth and fifth
	int32_t rise2;
	uint32_t period[kSub + 2];
};
Bribersaw::Held& Bribersaw::held() {
	static_assert(offsetof(Held, wrap) == kLine && offsetof(Held, rise2) == 3 * kLine);
	static_assert(sizeof(Held) <= sizeof(heldRoom_) - kLine + 16);
	return *reinterpret_cast<Held*>(heldAt());
}

float Bribersaw::detuneSemitones(int32_t waveIndex) {
	const float x = std::clamp((static_cast<float>(waveIndex) + 1073741824.f) * (1.f / kTwoTo31), 0.f, 1.f);
	const float x2 = x * x;
	const float x8 = (x2 * x2) * (x2 * x2);
	// A gentle chorus through most of the knob (about +-0.5 semitones at the middle, +-2 near the top), then a fast
	// climb to a wall of an octave at the very top
	return 2.f * x * (0.3f + 0.7f * x2) + 10.f * x8;
}

float Bribersaw::shiftRatio(int32_t shift) {
	const float s = std::clamp(static_cast<float>(shift) * (1.f / kShiftFull), 0.f, 1.f);
	return pow2(3.f * s); // Three octaves, even in pitch across the knob
}

void Bribersaw::start(uint32_t retriggerPhase, bool cheap) {
	cheap_ = cheap;
	const bool random = (retriggerPhase == 0xFFFFFFFF);
	// Drawn for the centre, then the sides as DENSITY brings them in, then the sub
	const auto draw = [&] { return random ? nextRandom() : retriggerPhase; };
	uint32_t saws[kMaxSaws];
	for (uint32_t& saw : saws) {
		saw = draw();
	}
	phase_[kCentre] = saws[0];
	for (int32_t j = 0; j < kCentre; j++) {
		phase_[j] = saws[kSawInLane[j]];
	}
	phase_[kSub] = draw();
	phase_[kSub + 1] = phase_[kSub + 2] = 0;
	cacheSaws_ = 0; // So the saws DENSITY leaves out get theirs put to rest
	heldPitch_ = lastPitch_ = 0;
	held().pitch = 0;
}

/// The work that hangs on DETUNE, DENSITY, SHIFT and WIDTH alone, done again only when one of them moves: renders can
/// be a handful of samples
void Bribersaw::prepare(const Settings& settings) {
	const int32_t numSaws = std::clamp<int32_t>(settings.density, 1, cheap_ ? 3 : kMaxSaws);
	const bool sawsMoved = cacheSaws_ != numSaws;
	if (sawsMoved || cacheWaveIndex_ != settings.waveIndex) {
		const float octaves = detuneSemitones(settings.waveIndex) * (1.f / 12.f);
		if (sawsMoved) {
			for (int32_t j = 0; j < kCentre; j++) {
				if (kSawInLane[j] >= numSaws) {
					phase_[j] = 0; // At rest at the middle of its ramp, which is silence
				}
				else if (cacheSaws_ != 0 && kSawInLane[j] >= cacheSaws_) {
					phase_[j] = nextRandom(); // Brought in while the note plays
				}
			}
		}
		const int32x4_t saws = vdupq_n_s32(numSaws);
		const int16x8_t lanes = vmovl_s8(vld1_s8(kSawInLane));
		const uint32x4_t here[2] = {vcltq_s32(vmovl_s16(vget_low_s16(lanes)), saws),
		                            vcltq_s32(vmovl_s16(vget_high_s16(lanes)), saws)};
		float32x4_t f[2] = {vmulq_n_f32(vld1q_f32(kOffsets), octaves), vmulq_n_f32(vld1q_f32(kOffsets + 4), octaves)};
#pragma GCC unroll 2
		for (int32_t q = 0; q < 2; q++) {
			f[q] = pow2(f[q]);
		}
#pragma GCC unroll 2
		for (int32_t q = 0; q < 2; q++) {
			float32x4_t inverse = vrecpeq_f32(f[q]);
			inverse = vmulq_f32(inverse, vrecpsq_f32(f[q], inverse));
			inverse = vmulq_f32(inverse, vrecpsq_f32(f[q], inverse));
			vst1q_f32(pitch_ + q * 4, vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(f[q]), here[q])));
			vst1q_f32(inverse_ + q * 4, vbslq_f32(here[q], inverse, vdupq_n_f32(kNever)));
		}
		cacheWaveIndex_ = settings.waveIndex;
	}
	if (cacheShift_ != settings.shift) {
		// shiftRatio() to a 65536th, and one over it. (A sweep comes by here every render, and moving floats to core
		// registers one by one is what costs.)
		float32x4_t r = vmulq_n_f32(vcvtq_f32_s32(vdupq_n_s32(settings.shift)), 3.f / kShiftFull);
		r = pow2(vminq_f32(vmaxq_f32(r, vdupq_n_f32(0.f)), vdupq_n_f32(3.f)));
		r = vcvtq_n_f32_u32(vcvtq_n_u32_f32(r, 16), 16);
		float32x4_t inverse = vrecpeq_f32(r);
		inverse = vmulq_f32(inverse, vrecpsq_f32(r, inverse));
		inverse = vmulq_f32(inverse, vrecpsq_f32(r, inverse));
		vst1q_lane_f32(&ratio_, r, 0);
		vst1q_lane_f32(&inverseRatio_, inverse, 0);
		cacheShift_ = settings.shift;
		shiftAge_ = 0;
	}
	if (sawsMoved || cacheWidth_ != settings.width) {
		// WIDTH: each side gets the centre, one group louder and the other quieter, keeping the same power
		const float w = static_cast<float>(std::clamp<int32_t>(settings.width, 0, kMaxWidth)) / kMaxWidth;
		const float weight = static_cast<float>(kFull) / std::sqrt(static_cast<float>(numSaws));
		weight_ = static_cast<int32_t>(weight);
		near_ = static_cast<int32_t>(weight * std::sqrt(1.f + w));
		far_ = static_cast<int32_t>(weight * std::sqrt(1.f - w));
		cacheWidth_ = static_cast<int8_t>(settings.width);
	}
	cacheSaws_ = static_cast<int8_t>(numSaws);
}

/// One pass of up to kChunk samples. Lines and steps are in 1 = 2^29 for a full saw at weight 1: the loudest stack with
/// its sub reaches just under 4.
struct Bribersaw::Pass {
	int32_t samples;
	int32_t shape; ///< 1 = 2^31
	uint32_t increment;

	// Lane by lane: where each ramp starts, its increment and one over it, when it wraps next and how often, and when
	// its SHAPE partner (itself half a cycle on) does
	alignas(16) uint32_t from[kLanes];
	alignas(16) float increments[kLanes], inverse[kLanes];
	alignas(16) uint32_t time[kLanes], time2[kLanes], period[kLanes];
	// The same for the slaves, with their ratios (16.16)
	alignas(16) uint32_t slaveTime[kLanes], slavePeriod[kLanes], slaveIncrement[kLanes], ratios[kLanes];
	// For each group and the centre: the ramps' starts, their partners' and their slopes, summed
	int32_t start[3], start2[3], slope[3];

	/// What each sample adds to the one before, for the left (or mono) and right, and where they start
	/// (unsigned, as they may wrap on the way: a line of several saws only comes back in range once all their steps are
	/// in)
	alignas(16) uint32_t steps[2][kChunk + 4];
	uint32_t line[2];
};

/// No pitch, or a saw may be past Nyquist: put those that are at rest, in copies of the pitches
[[gnu::noinline]] void Bribersaw::rest(uint32_t increment, float* pitch, float* inverse) {
	for (int32_t k = 0; k < kLanes; k++) {
		const float f = static_cast<float>(increment) * pitch[k];
		if (f < 1.f || f >= kTwoTo31) {
			pitch[k] = 0.f;
			inverse[k] = kNever;
			phase_[k] = 0;
		}
	}
}

/// The slaves: ratio times as fast as their masters, from the bottom of their ramp each time those wrap
BRIBERSAW_LOOPS void Bribersaw::syncAll(Pass& p) const {
	uint32x4x3_t ratio;
	float32x4x3_t ratioF, inverseSlave;
	if (static_cast<float>(p.increment) * ratio_ < 0.49f * kTwoTo31) {
		const float32x4_t r = vdupq_n_f32(ratio_);
		const float32x4_t inverseR = vdupq_n_f32(inverseRatio_);
		ratioF = {r, r, r};
		inverseSlave = {vmulq_f32(vld1q_f32(p.inverse), inverseR), vmulq_f32(vld1q_f32(p.inverse + 4), inverseR),
		                vmulq_f32(vld1q_f32(p.inverse + 8), inverseR)};
		const uint32x4_t i = vdupq_n_u32(static_cast<uint32_t>(ratio_ * 65536.f));
		ratio = {i, i, i};
	}
	else {
		// Held under Nyquist
		for (int32_t q = 0; q < 3; q++) {
			const float32x4_t inverse = vld1q_f32(p.inverse + q * 4);
			ratioF.val[q] = vminq_f32(vdupq_n_f32(ratio_), vmulq_n_f32(inverse, 0.999f * kTwoTo31));
			inverseSlave.val[q] =
			    vmaxq_f32(vmulq_n_f32(inverse, inverseRatio_), vdupq_n_f32(1.f / (0.999f * kTwoTo31)));
			ratio.val[q] = vcvtq_n_u32_f32(ratioF.val[q], 16);
			ratioF.val[q] = vcvtq_n_f32_u32(ratio.val[q], 16);
		}
	}
	vst1q_u32(p.ratios, ratio.val[0]);
	vst1q_u32(p.ratios + 4, ratio.val[1]);
	vst1q_u32(p.ratios + 8, ratio.val[2]);

	// All three quads at each stage, so none waits on itself
	uint32x4x3_t ramp, partner, slave;
	float32x4x3_t f = {vld1q_f32(p.increments), vld1q_f32(p.increments + 4), vld1q_f32(p.increments + 8)};
	const uint32x4x3_t present = {vcgtq_f32(f.val[0], vdupq_n_f32(0.f)), vcgtq_f32(f.val[1], vdupq_n_f32(0.f)),
	                              vcgtq_f32(f.val[2], vdupq_n_f32(0.f))};
	f = {vmulq_f32(f.val[0], ratioF.val[0]), vmulq_f32(f.val[1], ratioF.val[1]), vmulq_f32(f.val[2], ratioF.val[2])};
	slave = {vcvtq_u32_f32(f.val[0]), vcvtq_u32_f32(f.val[1]), vcvtq_u32_f32(f.val[2])};
	vst1q_u32(p.slaveIncrement, slave.val[0]);
	vst1q_u32(p.slaveIncrement + 4, slave.val[1]);
	vst1q_u32(p.slaveIncrement + 8, slave.val[2]);
	const uint32x4_t top = vdupq_n_u32(kTop);
	uint64x2_t low[3], high[3];
#pragma GCC unroll 3
	for (int32_t q = 0; q < 3; q++) {
		const uint32x4_t master = vandq_u32(veorq_u32(vld1q_u32(p.from + q * 4), top), present.val[q]);
		low[q] = vmull_u32(vget_low_u32(master), vget_low_u32(ratio.val[q]));
		high[q] = vmull_u32(vget_high_u32(master), vget_high_u32(ratio.val[q]));
	}
#pragma GCC unroll 3
	for (int32_t q = 0; q < 3; q++) {
		partner.val[q] = vcombine_u32(vshrn_n_u64(low[q], 16), vshrn_n_u64(high[q], 16));
	}
	ramp = {vandq_u32(veorq_u32(partner.val[0], top), present.val[0]),
	        vandq_u32(veorq_u32(partner.val[1], top), present.val[1]),
	        vandq_u32(veorq_u32(partner.val[2], top), present.val[2])};
	periodsFor(p.slavePeriod, inverseSlave);
	samplesFor(p.slaveTime, ramp, inverseSlave);
	sumsOf(p.start, quarters(ramp));
	sumsOf(p.slope,
	       {vreinterpretq_s32_u32(vshrq_n_u32(slave.val[0], 2)), vreinterpretq_s32_u32(vshrq_n_u32(slave.val[1], 2)),
	        vreinterpretq_s32_u32(vshrq_n_u32(slave.val[2], 2))});
	if (p.shape != 0) {
		samplesFor(p.time2, partner, inverseSlave);
		sumsOf(p.start2, quarters(partner));
	}
}

BRIBERSAW_IN_ORDER void Bribersaw::draw(Pass& p, const Settings& settings, bool stereo) {
	alignas(16) static constexpr float kLastPitch[4] = {kUnity, 0.5f, 0.f, 0.f};
	alignas(16) static constexpr float kLastInverse[4] = {1.f / kUnity, 2.f, kNever, kNever};
	const uint32_t increment = p.increment;
	const int32_t shape = p.shape;
	const int32_t n = p.samples;
	const uint32_t end = static_cast<uint32_t>(n) << kTimeBits;
	const bool shifting = ratio_ > 1.002f;

	const float *pitch = pitch_, *inverse = inverse_, *lastPitch = kLastPitch, *lastInverse = kLastInverse;
	float resting[2][kLanes];
	if (increment - 1u >= (1u << 30) - 1u) [[unlikely]] {
		std::copy_n(pitch_, kCentre, resting[0]);
		std::copy_n(kLastPitch, 4, resting[0] + kCentre);
		std::copy_n(inverse_, kCentre, resting[1]);
		std::copy_n(kLastInverse, 4, resting[1] + kCentre);
		rest(increment, resting[0], resting[1]);
		pitch = resting[0], lastPitch = pitch + kCentre;
		inverse = resting[1], lastInverse = inverse + kCentre;
	}

	// All the lanes at once, so what one waits for the others fill
	const float32x4_t incrementF = vdupq_n_f32(static_cast<float>(increment));
	const uint32x4x3_t x = {vld1q_u32(phase_), vld1q_u32(phase_ + 4), vld1q_u32(phase_ + 8)};
	const float32x4_t f0 = vmulq_f32(incrementF, vld1q_f32(pitch)), f1 = vmulq_f32(incrementF, vld1q_f32(pitch + 4)),
	                  f2 = vmulq_f32(incrementF, vld1q_f32(lastPitch));
	const uint32x4x3_t by = {vcvtq_u32_f32(f0), vcvtq_u32_f32(f1), vcvtq_u32_f32(f2)};
	const uint32x2_t count = vdup_n_u32(static_cast<uint32_t>(n));
	const uint32x4_t y0 = vmlaq_lane_u32(x.val[0], by.val[0], count, 0),
	                 y1 = vmlaq_lane_u32(x.val[1], by.val[1], count, 0),
	                 y2 = vmlaq_lane_u32(x.val[2], by.val[2], count, 0);
	const float32x4_t inverseF = vdupq_n_f32(1.f / static_cast<float>(increment | 1u));
	const float32x4x3_t v = {vmulq_f32(inverseF, vld1q_f32(inverse)), vmulq_f32(inverseF, vld1q_f32(inverse + 4)),
	                         vmulq_f32(inverseF, vld1q_f32(lastInverse))};
	vst1q_u32(phase_, y0);
	vst1q_u32(phase_ + 4, y1);
	vst1q_u32(phase_ + 8, y2);
	samplesFor(p.time, x, v);
	if (((static_cast<uint64_t>(increment) * static_cast<uint32_t>(n)) >> 31) != 0) {
		periodsFor(p.period, v);
	}
	else {
		const uint32x4_t once = vdupq_n_u32(0x7FFFFFFFu); // No saw can wrap twice in this pass
		vst1q_u32(p.period, once);
		vst1q_u32(p.period + 4, once);
		vst1q_u32(p.period + 8, once);
	}
	vst1q_u32(p.from + 8, x.val[2]);

	if (shifting) {
		vst1q_u32(p.from, x.val[0]);
		vst1q_u32(p.from + 4, x.val[1]);
		vst1q_f32(p.increments, f0);
		vst1q_f32(p.increments + 4, f1);
		vst1q_f32(p.increments + 8, f2);
		vst1q_f32(p.inverse, v.val[0]);
		vst1q_f32(p.inverse + 4, v.val[1]);
		vst1q_f32(p.inverse + 8, v.val[2]);
		syncAll(p);
	}
	else {
		sumsOf(p.start, quarters(x));
		sumsOf(p.slope,
		       {vreinterpretq_s32_u32(vshrq_n_u32(by.val[0], 2)), vreinterpretq_s32_u32(vshrq_n_u32(by.val[1], 2)),
		        vreinterpretq_s32_u32(vshrq_n_u32(by.val[2], 2))});
		if (shape != 0) {
			const auto partner = [](uint32x4_t from, uint32x4_t i) {
				return vandq_u32(veorq_u32(from, vdupq_n_u32(kTop)), vcgtq_u32(i, vdupq_n_u32(0)));
			};
			const uint32x4x3_t half = {partner(x.val[0], by.val[0]), partner(x.val[1], by.val[1]),
			                           partner(x.val[2], by.val[2])};
			samplesFor(p.time2, half, v);
			sumsOf(p.start2, quarters(half));
		}
	}
	if (shape != 0) {
		// Each saw less SHAPE times its partner: at the top, a square, which is flat between its steps
		for (int32_t q = 0; q < 3; q++) {
			p.start2[q] = mulHigh(p.start2[q], shape) << 1; // Kept apart: four squares together would overflow
			p.slope[q] -= mulHigh(p.slope[q], shape) << 1;
		}
	}

	const int32_t sub =
	    (lastPitch[1] != 0.f) ? std::clamp<int32_t>(settings.subLevel, 0, kMaxSub) * (kFull / kMaxSub) : 0;
	const auto subStart = static_cast<int32_t>(p.from[kSub]);

	for (int32_t side = 0; side < (stereo ? 2 : 1); side++) {
		// Its gains for the two groups and the centre. Mono takes them all as they are
		const int32_t gain[3] = {stereo ? (side ? far_ : near_) : weight_, stereo ? (side ? near_ : far_) : weight_,
		                         weight_};
		int64_t from = 0, by = 0;
#pragma GCC unroll 3
		for (int32_t q = 0; q < 3; q++) {
			from += static_cast<int64_t>(p.start[q]) * gain[q];
			by += static_cast<int64_t>(p.slope[q]) * gain[q];
		}
		if (shape != 0) {
			for (int32_t q = 0; q < 3; q++) {
				from -= static_cast<int64_t>(p.start2[q]) * gain[q];
			}
		}
		auto line = static_cast<uint32_t>(from >> 30);
		auto rise = static_cast<int32_t>(by >> 30);
		if (sub != 0) {
			// Up to a full saw's level. A square is a saw less itself half a cycle on
			if (settings.subSquare) {
				line += (subStart >= 0) ? (sub >> 1) : -(sub >> 1);
			}
			else {
				line += mulHigh(subStart, sub);
				rise += mulHigh(static_cast<int32_t>(increment >> 1), sub);
			}
		}

		uint32_t* steps = p.steps[side];
		const uint32x4_t riseQ = vdupq_n_u32(rise);
		for (int32_t i = 0; i <= n; i += 4) {
			vst1q_u32(steps + i, riseQ);
		}
		p.line[side] = static_cast<uint32_t>(line)
		               - static_cast<uint32_t>(rise >> 1); // A ramp averaged over a sample is half a sample behind

		// Every step from a ramp's top to its bottom: two, which is twice the gain
		if (!shifting) {
			for (int32_t q = 0, k = 0; q < 3; q++) {
				const int32_t height = gain[q];
				const int32_t stop = std::min(k + 4, kCentre + 1);
				for (int32_t l = k; l < stop; l++) {
					wraps(steps, p.time[l], p.period + l, end, height);
				}
				if (shape != 0) {
					const int32_t up = -(mulHigh(height, shape) << 1);
					for (int32_t l = k; l < stop; l++) {
						wraps(steps, p.time2[l], p.period + l, end, up);
					}
				}
				k = stop;
			}
		}
		else {
			// ahead is the half cycle (16.16) its partner is on
			const auto play = [&](int32_t k, uint32_t wrap, uint32_t firstWrap, uint32_t ahead, int32_t height) {
				// Most passes, neither it nor its master wraps
				if (std::min(wrap, p.time[k]) >= end || p.slaveIncrement[k] == 0) {
					return;
				}
				const auto since = static_cast<uint32_t>((static_cast<uint64_t>(p.from[k] ^ kTop) * p.ratios[k]) >> 32);
				syncedSteps(steps,
				            {p.time[k], p.period[k], wrap, p.slavePeriod[k], firstWrap,
				             static_cast<int32_t>((since + ahead) >> 16), static_cast<int32_t>(p.ratios[k]),
				             p.slaveIncrement[k]},
				            n, height);
			};
			for (int32_t k = 0; k <= kCentre; k++) {
				play(k, p.slaveTime[k], p.slavePeriod[k], 0, gain[k >> 2]);
			}
			if (shape != 0) {
				for (int32_t k = 0; k <= kCentre; k++) {
					play(k, p.time2[k], p.slavePeriod[k] >> 1, 0x8000u, -(mulHigh(gain[k >> 2], shape) << 1));
				}
			}
		}
		if (sub != 0) {
			wraps(steps, p.time[kSub], p.period + kSub, end, sub);
			if (settings.subSquare) {
				const uint32x4_t half = samplesFor(vdupq_n_u32(p.from[kSub] ^ kTop), vaddq_f32(inverseF, inverseF));
				wraps(steps, vgetq_lane_u32(half, 0), p.period + kSub, end, -sub);
			}
		}
	}
}

namespace {
/// Add up a side's steps and add that times an amplitude to every (stride)th sample: the stock SAW comes out at
/// (saw * amplitude) / 2, so this matches it
template <int32_t kStride>
BRIBERSAW_LOOPS uint32_t addLine(int32_t* out, const uint32_t* steps, uint32_t line, int32_t n, int32_t amplitude,
                                 int32_t amplitudeIncrement) {
	// Twice the headroom of any voice that isn't far past clipping
	int32_t amp = std::clamp<int32_t>(amplitude, -(1 << 29), (1 << 29) - 1) * 4;
	const int32_t by = amplitudeIncrement * 4;
	// Four at a time, all read before any is written: on the A9 a load waits behind a store, and that on its multiply
	for (; n >= 4; n -= 4) {
		const uint32_t s0 = steps[0], s1 = steps[1], s2 = steps[2], s3 = steps[3];
		int32_t o0 = out[0], o1 = out[kStride], o2 = out[2 * kStride], o3 = out[3 * kStride];
		line += s0;
		amp += by;
		o0 = multiply_accumulate_32x32_rshift32_rounded(o0, static_cast<int32_t>(line), amp);
		line += s1;
		amp += by;
		o1 = multiply_accumulate_32x32_rshift32_rounded(o1, static_cast<int32_t>(line), amp);
		line += s2;
		amp += by;
		o2 = multiply_accumulate_32x32_rshift32_rounded(o2, static_cast<int32_t>(line), amp);
		line += s3;
		amp += by;
		o3 = multiply_accumulate_32x32_rshift32_rounded(o3, static_cast<int32_t>(line), amp);
		asm("" : "+r"(o0), "+r"(o1), "+r"(o2), "+r"(o3)); // (or the compiler moves the writes back up)
		out[0] = o0;
		out[kStride] = o1;
		out[2 * kStride] = o2;
		out[3 * kStride] = o3;
		steps += 4;
		out += 4 * kStride;
	}
	for (; n > 0; n--) {
		line += *steps++;
		amp += by;
		*out = multiply_accumulate_32x32_rshift32_rounded(*out, static_cast<int32_t>(line), amp);
		out += kStride;
	}
	return line;
}
} // namespace

/// The pitch and the settings hold: work out what the passes from here on need. While they do, the stack is one line,
/// whose slope stays the same, with steps at times that only come nearer.
void Bribersaw::hold(uint32_t increment, const Settings& settings, bool stereo) {
	const float incrementF = static_cast<float>(increment);
	const float inverse = 1.f / static_cast<float>(increment | 1u);
	const int32_t sub = std::clamp<int32_t>(settings.subLevel, 0, kMaxSub) * (kFull / kMaxSub);
	constexpr float kUnit = 1 << kHeldBits;
	constexpr float kMost = 3.2e9f; // Leaves room to add it to a time in a pass
	const auto times = [&](int32_t k, uint32_t phase, float each) {
		const float samples = each * inverse;
		heldWrap_[k] =
		    static_cast<uint32_t>(std::min(static_cast<float>(phase ^ ~kTop) * samples * kUnit, 4294967040.f));
		heldPeriod_[k] = static_cast<uint32_t>(std::min(4294967296.f * samples * kUnit, kMost));
	};
	for (int32_t k = 0; k <= kCentre; k++) {
		times(k, phase_[k], (k < kCentre) ? inverse_[k] : 1.f / kUnity);
	}
	times(kSub, phase_[kSub], (sub != 0) ? 2.f : kNever);
	times(kSub + 1, phase_[kSub] ^ kTop, (sub != 0 && settings.subSquare) ? 2.f : kNever);
	for (int32_t side = 0; side < (stereo ? 2 : 1); side++) {
		const int32_t gain[3] = {stereo ? (side ? far_ : near_) : weight_, stereo ? (side ? near_ : far_) : weight_,
		                         weight_};
		int64_t from = 0, by = 0;
		for (int32_t k = 0; k <= kCentre; k++) {
			const auto each = static_cast<uint32_t>(incrementF * ((k < kCentre) ? pitch_[k] : kUnity));
			from += static_cast<int64_t>(static_cast<int32_t>(phase_[k]) >> 2) * gain[k >> 2];
			by += static_cast<int64_t>(each >> 2) * gain[k >> 2];
		}
		auto line = static_cast<uint32_t>(from >> 30);
		auto rise = static_cast<int32_t>(by >> 30);
		if (sub != 0) {
			if (settings.subSquare) {
				line += (static_cast<int32_t>(phase_[kSub]) >= 0) ? (sub >> 1) : -(sub >> 1);
			}
			else {
				line += mulHigh(static_cast<int32_t>(phase_[kSub]), sub);
				rise += mulHigh(static_cast<int32_t>(increment >> 1), sub);
			}
		}
		heldRise_[side] = rise;
		heldLine_[side] = line - static_cast<uint32_t>(rise >> 1);
	}
	heldSub_ = sub;
	heldSquare_ = settings.subSquare;
	heldStereo_ = stereo;
	heldSamples_ = 0;
	heldPitch_ = increment;
}

/// Bring the ramps up to where the held passes got to
void Bribersaw::letGo() {
	const float incrementF = static_cast<float>(heldPitch_);
	const auto n = static_cast<uint32_t>(heldSamples_);
	for (int32_t k = 0; k <= kSub; k++) {
		const float pitch = (k < kCentre) ? pitch_[k] : (k == kCentre) ? kUnity : 0.5f;
		phase_[k] += static_cast<uint32_t>(incrementF * pitch) * n;
	}
	heldPitch_ = 0;
}

/// A pass while they hold
BRIBERSAW_LOOPS void Bribersaw::drawHeld(Pass& p) {
	const int32_t n = p.samples;
	const uint32_t end = static_cast<uint32_t>(n) << kHeldBits;
	const int32_t sides = heldStereo_ ? 2 : 1;
	for (int32_t side = 0; side < sides; side++) {
		const uint32x4_t riseQ = vdupq_n_u32(heldRise_[side]);
		uint32_t* steps = p.steps[side];
		for (int32_t i = 0; i <= n; i += 4) {
			vst1q_u32(steps + i, riseQ);
		}
		p.line[side] = heldLine_[side];
	}
	for (int32_t k = 0; k <= kSub + 1; k++) {
		uint32_t time = heldWrap_[k];
		while (time < end) [[unlikely]] {
			for (int32_t side = 0; side < sides; side++) {
				const int32_t height = (k == kSub)                      ? heldSub_
				                       : (k > kSub)                     ? -heldSub_
				                       : (!heldStereo_ || k == kCentre) ? weight_
				                       : ((k < 4) == (side == 0))       ? near_
				                                                        : far_;
				stepDown<kHeldBits>(p.steps[side], time, height);
			}
			time += heldPeriod_[k];
		}
		heldWrap_[k] = time - end;
	}
	heldSamples_ += n;
}


/// What the settings that only move with a menu or a knob come to, in a word
[[gnu::always_inline]] inline uint32_t othersOf(const Bribersaw::Settings& s, bool stereo) {
	return (static_cast<uint32_t>(s.density) & 0xFF) | ((static_cast<uint32_t>(s.width) & 0xFF) << 8)
	       | ((static_cast<uint32_t>(s.subLevel) & 0xFF) << 16) | (static_cast<uint32_t>(s.subSquare) << 24)
	       | (static_cast<uint32_t>(stereo) << 25);
}

constexpr uint32_t kDrifted = 1u << 31;

/// Takes up what hold() worked out (and drawHeld() may have played some of)
[[gnu::noinline]] void Bribersaw::adopt(const Settings& settings, bool stereo) {
	Held& h = held();
	uint32_t next = UINT32_MAX;
	const uint32_t now = static_cast<uint32_t>(heldSamples_) << kHeldBits;
	for (int32_t k = 0; k <= kSub + 1; k++) {
		h.wrap[k] = heldWrap_[k] + std::min(now, ~heldWrap_[k]); // 4096 samples off is never: no hold lasts so long
		h.period[k] = heldPeriod_[k];
		next = std::min(next, h.wrap[k]);
	}
	h.next = next;
	h.now = static_cast<uint32_t>(heldSamples_);
	h.line = heldLine_[0];
	h.rise = heldRise_[0];
	h.line2 = heldLine_[1];
	h.rise2 = heldRise_[1];
	h.gain = weight_;
	h.sub = heldSub_;
	h.near = near_;
	h.far = far_;
	h.waveIndex = settings.waveIndex;
	h.shift = settings.shift;
	h.others = othersOf(settings, stereo) | ((lastPitch_ != heldPitch_) ? kDrifted : 0);
	h.pitch = heldPitch_;
}

/// And hands it back, for passes() to go on with or let go of
[[gnu::noinline]] void Bribersaw::giveBack() {
	Held& h = held();
	const uint32_t now = h.now << kHeldBits;
	for (int32_t k = 0; k <= kSub + 1; k++) {
		heldWrap_[k] = h.wrap[k] - now;
	}
	heldLine_[0] = h.line;
	heldLine_[1] = h.line2;
	shiftAge_ += static_cast<int32_t>(h.now) - heldSamples_;
	heldSamples_ = static_cast<int32_t>(h.now);
	h.pitch = 0;
}

namespace {
constexpr int32_t kMostWraps = 24;
/// Cycles in a render, times 2^32, whose wraps fit: eleven times, an octave up (DETUNE all the way), one more for each
constexpr uint64_t kFastest = (static_cast<uint64_t>(kMostWraps - 11) << 32) / 22;
/// A wrap in this render: which sample it falls in, and what it takes off the line there and on the next (each side)
struct Wrap {
	int32_t at;
	int32_t here[2], after[2];
};

/// Sample by sample, times their amplitude, four at a time. The line and all that's added to it stay in the vector
/// registers: on the A9 a core load of what a vector store has just written waits for it.
template <bool kStereo>
BRIBERSAW_LOOPS void addHeld(int32_t* out, int32_t n, const uint32_t* line, const int32_t* rise, const Wrap* wraps,
                             int32_t numWraps, const int32_t* amplitude, const int32_t* amplitudeIncrement) {
	alignas(16) static constexpr int32_t kPlaces[4] = {1, 2, 3, 4};
	constexpr int32_t kSides = kStereo ? 2 : 1;
	const int32x4_t places = vld1q_s32(kPlaces);
	int32x4_t y[kSides], a[kSides], yStep[kSides], aStep[kSides];
#pragma GCC unroll 2
	for (int32_t side = 0; side < kSides; side++) {
		// Doubled as it's multiplied: half of addLine()'s
		const int32_t amp = std::clamp<int32_t>(amplitude[side], -(1 << 29), (1 << 29) - 1) * 2;
		const int32_t by = amplitudeIncrement[side] * 2;
		y[side] = vmlaq_n_s32(vdupq_n_s32(static_cast<int32_t>(line[side])), places, rise[side]);
		a[side] = vmlaq_n_s32(vdupq_n_s32(amp), places, by);
		yStep[side] = vdupq_n_s32(rise[side] * 4);
		aStep[side] = vdupq_n_s32(by * 4);
	}
	if (numWraps == 0) {
		if constexpr (!kStereo) {
			// Eight at a time, so that what one multiply waits the other fills
			const int32x4_t yTwo = vshlq_n_s32(yStep[0], 1), aTwo = vshlq_n_s32(aStep[0], 1);
			int32x4_t y1 = vaddq_s32(y[0], yStep[0]), a1 = vaddq_s32(a[0], aStep[0]);
			for (; n >= 8; n -= 8) {
				const int32x4_t p = vqrdmulhq_s32(y[0], a[0]);
				const int32x4_t was0 = vld1q_s32(out);
				const int32x4_t q = vqrdmulhq_s32(y1, a1);
				const int32x4_t was1 = vld1q_s32(out + 4);
				y[0] = vaddq_s32(y[0], yTwo);
				a[0] = vaddq_s32(a[0], aTwo);
				y1 = vaddq_s32(y1, yTwo);
				a1 = vaddq_s32(a1, aTwo);
				vst1q_s32(out, vaddq_s32(was0, p));
				vst1q_s32(out + 4, vaddq_s32(was1, q));
				out += 8;
			}
		}
		for (; n > 0; n -= 4) {
			if constexpr (kStereo) {
				int32x4x2_t was = vld2q_s32(out);
				was.val[0] = vaddq_s32(was.val[0], vqrdmulhq_s32(y[0], a[0]));
				was.val[1] = vaddq_s32(was.val[1], vqrdmulhq_s32(y[1], a[1]));
				vst2q_s32(out, was);
			}
			else {
				vst1q_s32(out, vaddq_s32(vld1q_s32(out), vqrdmulhq_s32(y[0], a[0])));
			}
#pragma GCC unroll 2
			for (int32_t side = 0; side < kSides; side++) {
				y[side] = vaddq_s32(y[side], yStep[side]);
				a[side] = vaddq_s32(a[side], aStep[side]);
			}
			out += 4 * kSides;
		}
		return;
	}
	int32x4_t at = vsubq_s32(places, vdupq_n_s32(1));
	for (; n > 0; n -= 4) {
		int32x4_t s[kSides];
#pragma GCC unroll 2
		for (int32_t side = 0; side < kSides; side++) {
			s[side] = y[side];
		}
		for (int32_t w = 0; w < numWraps; w++) {
			const int32x4_t when = vld1q_dup_s32(&wraps[w].at);
			const int32x4_t from = vreinterpretq_s32_u32(vcgeq_s32(at, when));
			const int32x4_t past = vreinterpretq_s32_u32(vcgtq_s32(at, when));
#pragma GCC unroll 2
			for (int32_t side = 0; side < kSides; side++) {
				const int32x4_t here = vandq_s32(from, vld1q_dup_s32(&wraps[w].here[side]));
				const int32x4_t after = vandq_s32(past, vld1q_dup_s32(&wraps[w].after[side]));
				s[side] = vsubq_s32(vsubq_s32(s[side], here), after);
			}
		}
		if constexpr (kStereo) {
			int32x4x2_t was = vld2q_s32(out);
			was.val[0] = vaddq_s32(was.val[0], vqrdmulhq_s32(s[0], a[0]));
			was.val[1] = vaddq_s32(was.val[1], vqrdmulhq_s32(s[1], a[1]));
			vst2q_s32(out, was);
		}
		else {
			vst1q_s32(out, vaddq_s32(vld1q_s32(out), vqrdmulhq_s32(s[0], a[0])));
		}
#pragma GCC unroll 2
		for (int32_t side = 0; side < kSides; side++) {
			y[side] = vaddq_s32(y[side], yStep[side]);
			a[side] = vaddq_s32(a[side], aStep[side]);
		}
		at = vaddq_s32(at, vdupq_n_s32(4));
		out += 4 * kSides;
	}
}
} // namespace

/// A render while it all holds still: to the bit what drawHeld() and addLine() make of it. False, and nothing done, if
/// it's for passes().
template <bool kStereo>
[[gnu::hot]] bool Bribersaw::glide(int32_t* out, int32_t numSamples, const Settings& settings,
                                   const int32_t* amplitude, const int32_t* amplitudeIncrement) {
	Held& h = held();
	const uint32_t increment = settings.phaseIncrement;
	const auto n = static_cast<uint32_t>(numSamples);
	if (h.pitch == 0) {
		// passes() held it for the settings it had then: these may be others by now
		if (heldPitch_ == 0 || settings.waveIndex != cacheWaveIndex_ || settings.shift != cacheShift_
		    || settings.density != cacheSaws_ || settings.width != cacheWidth_ || settings.subSquare != heldSquare_
		    || kStereo != heldStereo_
		    || std::clamp<int32_t>(settings.subLevel, 0, kMaxSub) * (kFull / kMaxSub) != heldSub_
		    || static_cast<uint64_t>(heldPitch_) * n > kFastest) {
			return false;
		}
		adopt(settings, kStereo);
	}
	const auto width = static_cast<int32_t>(settings.pulseWidth);
	const uint32_t drift = (increment > h.pitch) ? increment - h.pitch : h.pitch - increment;
	if (((settings.waveIndex ^ h.waveIndex) | (settings.shift ^ h.shift)
	     | static_cast<int32_t>((othersOf(settings, kStereo) ^ h.others) & ~kDrifted))
	        != 0
	    || width >= (1 << 21) || width <= -(1 << 21) || h.now >= kHeldFor
	    || (drift != 0 && (h.now >= kHeldMoving || drift > (h.pitch >> 10))) || (n & 3) != 0
	    || n > static_cast<uint32_t>(kChunk) || static_cast<uint64_t>(h.pitch) * n > kFastest) [[unlikely]] {
		giveBack();
		return false;
	}
	const uint32_t end = (h.now + n) << kHeldBits;
	Wrap wraps[kMostWraps];
	int32_t numWraps = 0;
	const uint32_t line[2] = {h.line, kStereo ? h.line2 : 0};
	const int32_t rise[2] = {h.rise, kStereo ? h.rise2 : 0};
	uint32_t fell[2] = {0, 0};
	if (h.next < end) {
		uint32_t next = UINT32_MAX;
		const uint32_t start = h.now << kHeldBits;
		for (int32_t k = 0; k <= kSub + 1; k++) {
			uint32_t time = h.wrap[k];
			if (time < end) [[unlikely]] {
				do {
					Wrap& w = wraps[numWraps++];
					const uint32_t since = time - start;
					w.at = static_cast<int32_t>(since >> kHeldBits);
					const auto part = static_cast<int32_t>((since << (32 - kHeldBits)) >> 1);
#pragma GCC unroll 2
					for (int32_t side = 0; side < (kStereo ? 2 : 1); side++) {
						const int32_t height = (k == kSub)                   ? h.sub
						                       : (k > kSub)                  ? -h.sub
						                       : (!kStereo || k == kCentre)  ? h.gain
						                       : ((k < 4) == (side == 0))    ? h.near
						                                                     : h.far;
						const int32_t late = mulHigh(height, part) << 1;
						w.here[side] = height - late;
						w.after[side] = late;
						fell[side] += static_cast<uint32_t>(height);
					}
					const uint32_t then = time + h.period[k];
					time = (then < time) ? UINT32_MAX : then;
				} while (time < end);
				h.wrap[k] = time;
			}
			next = std::min(next, time);
		}
		h.next = next;
	}
	h.line = line[0] + static_cast<uint32_t>(rise[0]) * n - fell[0];
	if constexpr (kStereo) {
		h.line2 = line[1] + static_cast<uint32_t>(rise[1]) * n - fell[1];
	}
	h.now += n;
	if (drift != 0 || (h.others & kDrifted) != 0) [[unlikely]] {
		lastPitch_ = increment;
		h.others = (h.others & ~kDrifted) | ((drift != 0) ? kDrifted : 0);
	}
	addHeld<kStereo>(out, numSamples, line, rise, wraps, numWraps, amplitude, amplitudeIncrement);
	return true;
}

template <typename Out>
[[gnu::always_inline]] inline void Bribersaw::passes(int32_t numSamples, const Settings& settings, bool stereo,
                                                     Out&& out) {
	if (held().pitch != 0) {
		giveBack();
	}
	shiftAge_ += numSamples;
	const int32_t shiftBy = settings.shift - cacheShift_;
	const bool shiftMoved = shiftBy != 0
	                        && (shiftAge_ >= kShiftEvery || settings.shift <= 0 || cacheShift_ <= 0
	                            || std::abs(shiftBy) > static_cast<int32_t>(kShiftFull / (3 * 64)));
	const bool moved = ((cacheSaws_ ^ settings.density) | (cacheWaveIndex_ ^ settings.waveIndex)
	                    | static_cast<int32_t>(shiftMoved) | (cacheWidth_ ^ settings.width))
	                   != 0;
	const uint32_t increment = settings.phaseIncrement;
	const auto width = static_cast<int32_t>(settings.pulseWidth);
	const int32_t shape = (width >= 0) ? width : (width == INT32_MIN) ? INT32_MAX : -width;
	Pass p;
	p.shape = (shape < (1 << 21)) ? 0 : shape;
	p.increment = increment;
	// Vibrato, drift or a slow glide moves the pitch a hair every render. A hold rides through that for a couple of
	// milliseconds, never more than 1.7 cents out, then starts again at the pitch of the moment.
	auto apart = [](uint32_t a, uint32_t b) { return (a > b) ? a - b : b - a; };
	if (heldPitch_ != 0
	    && (moved || p.shape != 0 || stereo != heldStereo_
	        || (increment != heldPitch_
	            && (heldSamples_ >= kHeldMoving || apart(increment, heldPitch_) > (heldPitch_ >> 10)))
	        || std::clamp<int32_t>(settings.subLevel, 0, kMaxSub) * (kFull / kMaxSub) != heldSub_
	        || settings.subSquare != heldSquare_ || heldSamples_ >= kHeldFor)) [[unlikely]] {
		letGo();
	}
	if (moved) {
		prepare(settings);
	}
	// (moving faster than that a hold wouldn't last long enough to pay for itself)
	const bool holds = heldPitch_ != 0
	                   || (apart(increment, lastPitch_) <= (lastPitch_ >> 12) && !moved && p.shape == 0
	                       && ratio_ <= 1.002f && increment >= (1u << 22) && increment < (1u << 30));
	lastPitch_ = increment;
	for (int32_t done = 0; done < numSamples; done += kChunk) {
		p.samples = std::min(kChunk, numSamples - done);
		if (holds) [[likely]] {
			if (heldPitch_ == 0) [[unlikely]] {
				hold(increment, settings, stereo);
			}
			drawHeld(p);
			out(p, done);
			for (int32_t side = 0; side < (stereo ? 2 : 1); side++) {
				// and the second half of a step on the last sample
				heldLine_[side] = p.line[side] + p.steps[side][p.samples] - static_cast<uint32_t>(heldRise_[side]);
			}
		}
		else {
			draw(p, settings, stereo);
			out(p, done);
		}
	}
}

void Bribersaw::renderMono(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	if ((cpu_meter::variant & cpu_meter::kOldBribersaw) == 0
	    && glide<false>(out, numSamples, settings, &amplitude, &amplitudeIncrement)) [[likely]] {
		return;
	}
	passes(numSamples, settings, false, [&](Pass& p, int32_t done) {
		p.line[0] = addLine<1>(out + done, p.steps[0], p.line[0], p.samples, amplitude + amplitudeIncrement * done,
		                       amplitudeIncrement);
	});
}

void Bribersaw::renderStereo(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                             int32_t amplitudeIncrement, int32_t amplitudeL, int32_t amplitudeR) {
	// Each side's amplitude, a bit down for room (a pan passes no more than twice)
	const int32_t from[2] = {mulHigh(amplitude, amplitudeL) << 2, mulHigh(amplitude, amplitudeR) << 2};
	const int32_t by[2] = {static_cast<int32_t>((static_cast<int64_t>(amplitudeIncrement) * amplitudeL) >> 30),
	                       static_cast<int32_t>((static_cast<int64_t>(amplitudeIncrement) * amplitudeR) >> 30)};
	const bool wide = settings.width > 0;
	if (wide && (cpu_meter::variant & cpu_meter::kOldBribersaw) == 0
	    && glide<true>(out, numSamples, settings, from, by)) [[likely]] {
		return;
	}
	passes(numSamples, settings, wide, [&](Pass& p, int32_t done) {
		uint32_t line[2];
		for (int32_t side = 0; side < 2; side++) {
			const int32_t s = wide ? side : 0;
			line[side] = addLine<2>(out + 2 * done + side, p.steps[s], p.line[s], p.samples,
			                        from[side] + by[side] * done, by[side]);
		}
		p.line[0] = line[0];
		p.line[1] = line[1];
	});
}

void Bribersaw::renderPlain(int32_t* out, int32_t numSamples, const Settings& settings) {
	passes(numSamples, settings, false, [&](Pass& p, int32_t done) {
		uint32_t line = p.line[0];
		for (int32_t i = 0; i < p.samples; i++) {
			line += p.steps[0][i];
			out[done + i] = static_cast<int32_t>(line);
		}
		p.line[0] = line;
	});
}

} // namespace deluge::dsp
