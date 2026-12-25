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
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>
#include <cstring>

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

/// Samples per pass
constexpr int32_t kChunk = 64;
/// Times are in 2^20ths of a sample, up to 4096 samples, and worked out again before this many
constexpr int32_t kTimeBits = 20;
constexpr int32_t kHeldFor = 2048;
constexpr int32_t kSyncedFor = 1024; ///< With SHIFT: half the longest cycle is still further off
constexpr int32_t kHeldMoving = 160; ///< And while the pitch or DETUNE drifts
constexpr int32_t kShapeEvery = 48;  ///< or SHAPE
constexpr uint32_t kDetuneApart = 1u << 18; ///< About 1.7 cents for the outer saws at the very top, less under it
/// The longest between two steps: leaves room to add it to a time in a pass
constexpr uint32_t kLongest = 3200000000u;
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
[[gnu::always_inline]] inline uint32x4_t wholeCycle(float32x4_t inverse) {
	return vminq_u32(vcvtq_n_u32_f32(vmulq_f32(inverse, vdupq_n_f32(4294967296.f)), kTimeBits), vdupq_n_u32(kLongest));
}
/// A whole cycle's, held where a time in the pass plus it still fits
[[gnu::always_inline]] inline void periodsFor(uint32_t* to, const float32x4x3_t& inverse) {
	const uint32x4_t most = vdupq_n_u32(kLongest);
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

/// Two words next to each other, moved at once: the A9 takes as long over one
[[gnu::always_inline]] inline uint64_t loadPair(const void* from) {
	uint64_t both;
#if defined(__arm__)
	asm("ldrd %0, %H0, [%1]" : "=r"(both) : "r"(from), "m"(*static_cast<const uint64_t*>(from)));
#else
	std::memcpy(&both, from, sizeof(both));
#endif
	return both;
}
[[gnu::always_inline]] inline void storePair(uint32_t* to, uint32_t first, uint32_t second) {
	to[0] = first; // (GCC takes a STRD's two registers through the stack)
	to[1] = second;
}

/// How high a step is, on each side (mono only looks at the left). Both sides' samples go in pairs
struct Height {
	int32_t left, right;
};

/// Steps down by height at a time: the line drops over the sample it falls in, by as much of it as comes after the
/// step, and the rest on the next
template <bool kSides>
[[gnu::always_inline]] inline void stepDown(uint32_t* steps, uint32_t time, Height height) {
	const auto part = static_cast<int32_t>((time << (32 - kTimeBits)) >> 1);
	const int32_t late = mulHigh(height.left, part) << 1;
	if constexpr (kSides) {
		const int32_t lateR = mulHigh(height.right, part) << 1;
		uint32_t* const at = steps + 2 * (time >> kTimeBits);
		const uint64_t here = loadPair(at);
		const uint64_t next = loadPair(at + 2);
		storePair(at, static_cast<uint32_t>(here) - (height.left - late),
		          static_cast<uint32_t>(here >> 32) - (height.right - lateR));
		storePair(at + 2, static_cast<uint32_t>(next) - late, static_cast<uint32_t>(next >> 32) - lateR);
	}
	else {
		uint32_t* const at = steps + (time >> kTimeBits);
		at[0] -= height.left - late;
		at[1] -= late;
	}
}

/// Where a saw synced to a master is, times from where the pass starts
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
template <bool kSides>
BRIBERSAW_LOOPS void syncedSteps(uint32_t* steps, Synced& from, uint32_t end, Height height) {
	// height is a whole cycle's, 2^32 of phase
	Synced s = from;
	const int32_t half = mulHigh(height.left, static_cast<int32_t>(s.increment >> 1));
	const int32_t halfR = kSides ? mulHigh(height.right, static_cast<int32_t>(s.increment >> 1)) : 0;
	while (true) {
		// A wrap that falls in the restart's own sample is never heard
		const uint32_t stop = std::min(s.restart & ~((1u << kTimeBits) - 1), end);
		while (s.wrap < stop) {
			stepDown<kSides>(steps, s.wrap, height);
			s.wrapsDone++;
			s.wrap += s.period;
		}
		if (s.restart >= end) {
			from = s;
			return;
		}
		const int32_t gone = ((s.wrapsDone << 16) - s.ratio) * (1 << 14);
		uint32_t* const at = steps + (kSides ? 2 : 1) * (s.restart >> kTimeBits);
		at[0] += (mulHigh(height.left, gone) << 2) + half;
		at[kSides ? 2 : 1] -= half;
		if constexpr (kSides) {
			at[1] += (mulHigh(height.right, gone) << 2) + halfR;
			at[3] -= halfR;
		}
		s.wrap = s.restart + s.firstWrap;
		s.wrapsDone = 0;
		s.restart += s.masterPeriod;
	}
}

} // namespace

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
	heldFor_ = 0;
	heldSamples_ = kHeldFor; // (over)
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
	/// What each sample adds to the one before, for mono or the left and right in pairs, and where they start
	/// (unsigned, as they may wrap on the way: a line of several saws only comes back in range once all their steps are
	/// in)
	alignas(16) uint32_t steps[2 * (kChunk + 4)];
	uint32_t line[2];
};

/// What hold() makes on the way
struct Bribersaw::Ramps {
	uint32x4x3_t x, by;   ///< Where each starts and its increment
	float32x4x3_t f, inverse; ///< The same increment, and one over it
	/// For each group and the centre: the ramps' starts, their partners' and their slopes, summed
	int32_t start[3], start2[3], slope[3];
	bool shaped;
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
BRIBERSAW_LOOPS void Bribersaw::syncAll(Ramps& r) {
	uint32x4x3_t ratio;
	float32x4x3_t f, inverse;
	if (static_cast<float>(heldPitch_) * ratio_ < 0.49f * kTwoTo31) {
		const float32x4_t by = vdupq_n_f32(ratio_);
		const float32x4_t inverseR = vdupq_n_f32(inverseRatio_);
		inverse = {vmulq_f32(r.inverse.val[0], inverseR), vmulq_f32(r.inverse.val[1], inverseR),
		           vmulq_f32(r.inverse.val[2], inverseR)};
		f = {vmulq_f32(r.f.val[0], by), vmulq_f32(r.f.val[1], by), vmulq_f32(r.f.val[2], by)};
		const uint32x4_t i = vcvtq_n_u32_f32(by, 16);
		ratio = {i, i, i};
	}
	else {
		// Held under Nyquist
		for (int32_t q = 0; q < 3; q++) {
			const float32x4_t by =
			    vminq_f32(vdupq_n_f32(ratio_), vmulq_n_f32(r.inverse.val[q], 0.999f * kTwoTo31));
			inverse.val[q] = vmaxq_f32(vmulq_n_f32(r.inverse.val[q], inverseRatio_),
			                           vdupq_n_f32(1.f / (0.999f * kTwoTo31)));
			ratio.val[q] = vcvtq_n_u32_f32(by, 16);
			f.val[q] = vmulq_f32(r.f.val[q], vcvtq_n_f32_u32(ratio.val[q], 16));
		}
	}
	// All three quads at each stage, so none waits on itself
	const uint32x4_t top = vdupq_n_u32(kTop), none = vdupq_n_u32(0);
	const uint32x4x3_t slave = {vcvtq_u32_f32(f.val[0]), vcvtq_u32_f32(f.val[1]), vcvtq_u32_f32(f.val[2])};
	const uint32x4x3_t present = {vcgtq_u32(slave.val[0], none), vcgtq_u32(slave.val[1], none),
	                              vcgtq_u32(slave.val[2], none)};
	uint64x2_t low[3], high[3];
#pragma GCC unroll 3
	for (int32_t q = 0; q < 3; q++) {
		const uint32x4_t master = vandq_u32(veorq_u32(r.x.val[q], top), present.val[q]);
		low[q] = vmull_u32(vget_low_u32(master), vget_low_u32(ratio.val[q]));
		high[q] = vmull_u32(vget_high_u32(master), vget_high_u32(ratio.val[q]));
	}
	uint32x4x3_t partner;
#pragma GCC unroll 3
	for (int32_t q = 0; q < 3; q++) {
		partner.val[q] = vcombine_u32(vshrn_n_u64(low[q], 16), vshrn_n_u64(high[q], 16));
	}
	const uint32x4x3_t ramp = {vandq_u32(veorq_u32(partner.val[0], top), present.val[0]),
	                           vandq_u32(veorq_u32(partner.val[1], top), present.val[1]),
	                           vandq_u32(veorq_u32(partner.val[2], top), present.val[2])};
	const uint32x4_t least = vdupq_n_u32(1u << kTimeBits >> 6);
	for (int32_t q = 0; q < 3; q++) {
		// Its first wrap, and the restart its master has for it
		const uint32x4_t restart = vld1q_u32(next_ + q * 4), wrap = samplesFor(ramp.val[q], inverse.val[q]);
		vst1q_u32(restart_ + q * 4, restart);
		vst1q_u32(wrap_ + q * 4, wrap);
		vst1q_u32(slavePeriod_ + q * 4, vmaxq_u32(wholeCycle(inverse.val[q]), least));
		vst1q_u32(slaveIncrement_ + q * 4, slave.val[q]);
		vst1q_u32(ratios_ + q * 4, ratio.val[q]);
		const uint32x4_t first = vminq_u32(restart, wrap);
		if (q < 2) {
			vst1q_u32(next_ + q * 4, first);
		}
		else {
			vst1q_lane_u32(next_ + kCentre, first, 0); // (the sub is nobody's slave)
		}
		// How many it has had since the last one, in 65536ths
		const uint32x4_t since = vcombine_u32(vshrn_n_u64(low[q], 32), vshrn_n_u64(high[q], 32));
		const auto store = [&](int8_t* to, uint32x4_t had) {
			const uint16x4_t whole = vshrn_n_u32(had, 16);
			vst1_lane_u32(reinterpret_cast<uint32_t*>(to), vreinterpret_u32_u8(vmovn_u16(vcombine_u16(whole, whole))),
			              0);
		};
		store(wraps_ + q * 4, since);
		if (r.shaped) {
			const uint32x4_t wrap2 = samplesFor(partner.val[q], inverse.val[q]);
			vst1q_u32(restart_ + kLanes + q * 4, restart);
			vst1q_u32(wrap_ + kLanes + q * 4, wrap2);
			const uint32x4_t first2 = vminq_u32(restart, wrap2);
			if (q < 2) {
				vst1q_u32(next_ + kLanes + q * 4, first2);
			}
			else {
				vst1q_lane_u32(next_ + kLanes + kCentre, first2, 0);
			}
			store(wraps_ + kLanes + q * 4, vaddq_u32(since, vdupq_n_u32(0x8000u)));
		}
	}
	sumsOf(r.start, quarters(ramp));
	sumsOf(r.slope,
	       {vreinterpretq_s32_u32(vshrq_n_u32(slave.val[0], 2)), vreinterpretq_s32_u32(vshrq_n_u32(slave.val[1], 2)),
	        vreinterpretq_s32_u32(vshrq_n_u32(slave.val[2], 2))});
	if (r.shaped) {
		sumsOf(r.start2, quarters(partner));
	}
}

/// Work out what the passes from here on need. While the pitch and the settings hold, the stack is one line, whose slope
/// stays the same, with steps at times that only come nearer.
template <bool kSides>
BRIBERSAW_IN_ORDER void Bribersaw::hold(const Settings& settings, int32_t shape) {
	alignas(16) static constexpr float kLastPitch[4] = {kUnity, 0.5f, 0.f, 0.f};
	alignas(16) static constexpr float kLastInverse[4] = {1.f / kUnity, 2.f, kNever, kNever};
	const uint32_t increment = settings.phaseIncrement;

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
	const int32_t sub =
	    (lastPitch[1] != 0.f) ? std::clamp<int32_t>(settings.subLevel, 0, kMaxSub) * (kFull / kMaxSub) : 0;
	const bool square = sub != 0 && settings.subSquare;
	heldPitch_ = increment;
	heldShape_ = shape;
	heldSamples_ = 0;

	// All the lanes at once, so what one waits for the others fill
	const float32x4_t incrementF = vdupq_n_f32(static_cast<float>(increment));
	Ramps r;
	r.x = {vld1q_u32(phase_), vld1q_u32(phase_ + 4), vld1q_u32(phase_ + 8)};
	r.f = {vmulq_f32(incrementF, vld1q_f32(pitch)), vmulq_f32(incrementF, vld1q_f32(pitch + 4)),
	       vmulq_f32(incrementF, vld1q_f32(lastPitch))};
	r.by = {vcvtq_u32_f32(r.f.val[0]), vcvtq_u32_f32(r.f.val[1]), vcvtq_u32_f32(r.f.val[2])};
	const float32x4_t inverseF = vdupq_n_f32(1.f / static_cast<float>(increment | 1u));
	r.inverse = {vmulq_f32(inverseF, vld1q_f32(inverse)), vmulq_f32(inverseF, vld1q_f32(inverse + 4)),
	             vmulq_f32(inverseF, vld1q_f32(lastInverse))};
	r.shaped = shape != 0;
	vst1q_u32(increment_, r.by.val[0]);
	vst1q_u32(increment_ + 4, r.by.val[1]);
	vst1q_u32(increment_ + 8, r.by.val[2]);
	samplesFor(next_, r.x, r.inverse);
	periodsFor(period_, r.inverse);

	heldSync_ = ratio_ > 1.002f;
	if (heldSync_ || shape != 0 || square) {
		const auto partner = [](uint32x4_t from, uint32x4_t i) {
			return vandq_u32(veorq_u32(from, vdupq_n_u32(kTop)), vcgtq_u32(i, vdupq_n_u32(0)));
		};
		const uint32x4x3_t half = {partner(r.x.val[0], r.by.val[0]), partner(r.x.val[1], r.by.val[1]),
		                           partner(r.x.val[2], r.by.val[2])};
		samplesFor(next_ + kLanes, half, r.inverse);
		if (!heldSync_) {
			sumsOf(r.start2, quarters(half));
		}
	}
	if (heldSync_) {
		syncAll(r);
	}
	else {
		sumsOf(r.start, quarters(r.x));
		sumsOf(r.slope, {vreinterpretq_s32_u32(vshrq_n_u32(r.by.val[0], 2)),
		                 vreinterpretq_s32_u32(vshrq_n_u32(r.by.val[1], 2)),
		                 vreinterpretq_s32_u32(vshrq_n_u32(r.by.val[2], 2))});
	}
	// The gains for the two groups and the centre. Mono takes them all as they are
	const int32_t gains[3] = {kSides ? near_ : weight_, kSides ? far_ : weight_, weight_};
	if (shape != 0) {
		// Each saw less SHAPE times its partner: at the top, a square, which is flat between its steps
		for (int32_t q = 0; q < 3; q++) {
			r.start2[q] = mulHigh(r.start2[q], shape) << 1; // Kept apart: four squares together would overflow
			r.slope[q] -= mulHigh(r.slope[q], shape) << 1;
			heldShaped_[q] = -(mulHigh(gains[q], shape) << 1);
		}
	}
	const auto subStart = static_cast<int32_t>(phase_[kSub]);
	for (int32_t side = 0; side < (kSides ? 2 : 1); side++) {
		const int32_t gain[3] = {gains[side], gains[1 - side], gains[2]};
		int64_t from = 0, by = 0;
#pragma GCC unroll 3
		for (int32_t q = 0; q < 3; q++) {
			from += static_cast<int64_t>(r.start[q]) * gain[q];
			by += static_cast<int64_t>(r.slope[q]) * gain[q];
		}
		if (shape != 0) {
			for (int32_t q = 0; q < 3; q++) {
				from -= static_cast<int64_t>(r.start2[q]) * gain[q];
			}
		}
		auto line = static_cast<uint32_t>(from >> 30);
		auto rise = static_cast<int32_t>(by >> 30);
		if (sub != 0) {
			// Up to a full saw's level. A square is a saw less itself half a cycle on
			if (square) {
				line += (subStart >= 0) ? (sub >> 1) : -(sub >> 1);
			}
			else {
				line += mulHigh(subStart, sub);
				rise += mulHigh(static_cast<int32_t>(increment >> 1), sub);
			}
		}
		heldRise_[side] = rise;
		heldLine_[side] = line - static_cast<uint32_t>(rise >> 1); // A ramp averaged over a sample is half a sample behind
	}
	heldGains_[0] = gains[0];
	heldGains_[1] = gains[1];
	heldGains_[2] = gains[2];
	heldGains_[3] = sub;
	heldStereo_ = kSides;
	heldFor_ = heldSync_ ? kSyncedFor : kHeldFor;
}

/// Bring the ramps up to where the held passes got to
void Bribersaw::letGo() {
	const uint32x4_t n = vdupq_n_u32(static_cast<uint32_t>(heldSamples_));
	const uint32x4_t a = vmlaq_u32(vld1q_u32(phase_), vld1q_u32(increment_), n),
	                 b = vmlaq_u32(vld1q_u32(phase_ + 4), vld1q_u32(increment_ + 4), n),
	                 c = vmlaq_u32(vld1q_u32(phase_ + 8), vld1q_u32(increment_ + 8), n);
	vst1q_u32(phase_, a);
	vst1q_u32(phase_ + 4, b);
	vst1q_u32(phase_ + 8, c);
	heldFor_ = 0;
}

/// The slaves' steps in a pass
template <bool kSides>
BRIBERSAW_LOOPS void Bribersaw::drawSynced(Pass& p, uint32_t now, uint32_t end) {
	for (int32_t part = 0; part < (heldShape_ != 0 ? 2 : 1); part++) {
		const int32_t* const gain = part ? heldShaped_ : heldGains_;
		uint32_t* const next = next_ + part * kLanes;
		for (int32_t k = 0; k <= kCentre; k++) {
			// Most passes, neither it nor its master wraps
			if (next[k] - now >= end) [[likely]] {
				continue;
			}
			const int32_t at = part * kLanes + k;
			const uint32_t period = slavePeriod_[k];
			Synced s{restart_[at] - now, period_[k], wrap_[at] - now, period, part ? period >> 1 : period,
			         wraps_[at], static_cast<int32_t>(ratios_[k]), slaveIncrement_[k]};
			const int32_t q = k >> 2;
			syncedSteps<kSides>(p.steps, s, end, {gain[q], (q < 2) ? gain[1 - q] : gain[2]});
			restart_[at] = s.restart + now;
			wrap_[at] = s.wrap + now;
			wraps_[at] = static_cast<int8_t>(s.wrapsDone);
			next[k] = std::min(s.restart, s.wrap) + now;
		}
	}
}

template <bool kSides>
BRIBERSAW_LOOPS void Bribersaw::draw(Pass& p) {
	const int32_t n = p.samples;
	const uint32_t end = static_cast<uint32_t>(n) << kTimeBits;
	const uint32_t now = static_cast<uint32_t>(heldSamples_) << kTimeBits;
	const uint32x2_t rise = vreinterpret_u32_s32(vld1_s32(heldRise_));
	const uint32x4_t riseQ = kSides ? vcombine_u32(rise, rise) : vdupq_lane_u32(rise, 0);
	for (int32_t i = 0; i <= n; i += kSides ? 2 : 4) {
		vst1q_u32(p.steps + (kSides ? 2 : 1) * i, riseQ);
	}
	p.line[0] = heldLine_[0];
	p.line[1] = heldLine_[1];
	heldSamples_ += n;
	// Every step from a ramp's top to its bottom: two, which is twice the gain
	const auto lane = [&](uint32_t* next, const uint32_t* period, Height height) __attribute__((always_inline)) {
		uint32_t time = *next - now;
		if (time < end) [[unlikely]] {
			do {
				stepDown<kSides>(p.steps, time, height);
				time += *period;
			} while (time < end);
			*next = time + now;
		}
	};
	const auto lanes = [&](uint32_t* next, const int32_t* gain) {
#pragma GCC unroll 4
		for (int32_t k = 0; k < 4; k++) {
			lane(next + k, period_ + k, {gain[0], gain[1]});
		}
#pragma GCC unroll 4
		for (int32_t k = 4; k < 8; k++) {
			lane(next + k, period_ + k, {gain[1], gain[0]});
		}
		lane(next + kCentre, period_ + kCentre, {gain[2], gain[2]});
	};
	if (heldSync_) [[unlikely]] {
		drawSynced<kSides>(p, now, end);
	}
	else {
		lanes(next_, heldGains_);
		if (heldShape_ != 0) {
			lanes(next_ + kLanes, heldShaped_);
		}
	}
	const int32_t sub = heldGains_[3];
	if (sub != 0) {
		lane(next_ + kSub, period_ + kSub, {sub, sub});
		if (seen_.subSquare) {
			lane(next_ + kLanes + kSub, period_ + kSub, {-sub, -sub});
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

/// addLine<2>() for both sides at once, their steps side by side too
BRIBERSAW_IN_ORDER void addSides(int32_t* out, const uint32_t* steps, uint32_t* lines, int32_t n,
                                 const int32_t* amplitude, const int32_t* amplitudeIncrement) {
	uint32_t lineL = lines[0], lineR = lines[1];
	int32_t ampL = std::clamp<int32_t>(amplitude[0], -(1 << 29), (1 << 29) - 1) * 4;
	int32_t ampR = std::clamp<int32_t>(amplitude[1], -(1 << 29), (1 << 29) - 1) * 4;
	const int32_t byL = amplitudeIncrement[0] * 4, byR = amplitudeIncrement[1] * 4;
	const int32_t* const end = out + 2 * n; // (n > 0)
	const auto frame = [&] {
		const uint64_t step = loadPair(steps);
		steps += 2;
		ampL += byL;
		ampR += byR;
		lineL += static_cast<uint32_t>(step);
		lineR += static_cast<uint32_t>(step >> 32);
		int32_t left = out[0], right = out[1];
		left = multiply_accumulate_32x32_rshift32_rounded(left, static_cast<int32_t>(lineL), ampL);
		right = multiply_accumulate_32x32_rshift32_rounded(right, static_cast<int32_t>(lineR), ampR);
		out[0] = left;
		out[1] = right;
		out += 2;
	};
#if defined(__arm__)
	if ((n & 1) == 0) {
		frame();
	}
	// frame() twice, each stored during the next one: a store waits for its sums, and the loads behind it for the
	// store. (By hand, as GCC takes a STRD's two registers through the stack.)
#define BRIBERSAW_FRAME(now, step, at)                                                                                 \
	"ldrd %[" now "], %H[" now "], [%[steps], #" step "]\n"                                                            \
	"add %[ampL], %[ampL], %[byL]\n"                                                                                   \
	"add %[ampR], %[ampR], %[byR]\n"                                                                                   \
	"add %[lineL], %[lineL], %[" now "]\n"                                                                             \
	"add %[lineR], %[lineR], %H[" now "]\n"                                                                            \
	"ldrd %[" now "], %H[" now "], [%[out], #" at "]\n"                                                                \
	"smmlar %[" now "], %[lineL], %[ampL], %[" now "]\n"                                                               \
	"smmlar %H[" now "], %[lineR], %[ampR], %H[" now "]\n"
	uint64_t one, two;
	asm volatile(BRIBERSAW_FRAME("two", "0", "0") // (the odd one)
	             "add %[steps], %[steps], #8\n"
	             "add %[out], %[out], #8\n"
	             "cmp %[out], %[end]\n"
	             "beq 2f\n"
	             "1:\n" BRIBERSAW_FRAME("one", "0", "0") // two of them
	             "strd %[two], %H[two], [%[out], #-8]\n"
	             "add %[steps], %[steps], #16\n"
	             "add %[out], %[out], #16\n" BRIBERSAW_FRAME("two", "-8", "-8") //
	             "strd %[one], %H[one], [%[out], #-16]\n"
	             "cmp %[out], %[end]\n"
	             "bne 1b\n"
	             "2:\n"
	             "strd %[two], %H[two], [%[out], #-8]\n"
	             : [one] "=&r"(one), [two] "=&r"(two), [steps] "+r"(steps), [out] "+r"(out), [lineL] "+r"(lineL),
	               [lineR] "+r"(lineR), [ampL] "+r"(ampL), [ampR] "+r"(ampR)
	             : [byL] "r"(byL), [byR] "r"(byR), [end] "r"(end)
	             : "cc", "memory");
#undef BRIBERSAW_FRAME
#else
	while (out != end) {
		frame();
	}
#endif
	lines[0] = lineL;
	lines[1] = lineR;
}
} // namespace

/// Something moved, or a hold is over: ride on for now, or start a new one at what the settings are
void Bribersaw::settle(const Settings& settings, bool stereo) {
	const uint32_t increment = settings.phaseIncrement;
	const auto width = static_cast<int32_t>(settings.pulseWidth);
	int32_t shape = (width >= 0) ? width : (width == INT32_MIN) ? INT32_MAX : -width;
	shape = (shape < (1 << 21)) ? 0 : shape;
	const int32_t saws = cheap_ ? std::min<int32_t>(settings.density, 3) : settings.density;
	bool moved = ((cacheSaws_ ^ saws) | (cacheWidth_ ^ settings.width)) != 0;
	const int32_t shiftBy = settings.shift - cacheShift_;
	if (shiftBy != 0) {
		moved |= shiftAge_ >= kShiftEvery || settings.shift <= 0 || cacheShift_ <= 0
		         || std::abs(shiftBy) > static_cast<int32_t>(kShiftFull / (3 * 64));
	}
	// Vibrato, drift or a slow glide moves the pitch a hair every render. A hold rides through that for a couple of
	// milliseconds, never more than 1.7 cents out, then starts again at the pitch of the moment. So it does with
	// DETUNE, and with SHAPE for a millisecond.
	const auto apart = [](uint32_t a, uint32_t b) { return (a > b) ? a - b : b - a; };
	if (cacheWaveIndex_ != settings.waveIndex) {
		moved |= heldSamples_ >= kHeldMoving
		         || apart(cacheWaveIndex_ ^ kTop, settings.waveIndex ^ kTop) > kDetuneApart;
	}
	if (heldFor_ != 0) {
		if (!moved && stereo == heldStereo_ && heldSamples_ < heldFor_
		    && (increment == heldPitch_
		        || (heldSamples_ < kHeldMoving && apart(increment, heldPitch_) <= (heldPitch_ >> 10)))
		    && (shape == heldShape_
		        || (heldSamples_ < kShapeEvery && shape != 0 && heldShape_ != 0
		            && std::abs(shape - heldShape_) <= (1 << 22)))
		    && settings.subLevel == seen_.subLevel && settings.subSquare == seen_.subSquare) {
			return;
		}
		letGo();
	}
	if (moved) {
		prepare(settings);
	}
	seen_ = settings;
	stereo ? hold<true>(settings, shape) : hold<false>(settings, shape);
}

template <bool kSides, typename Out>
[[gnu::always_inline]] inline void Bribersaw::passes(int32_t numSamples, const Settings& settings, Out&& out) {
	shiftAge_ += numSamples;
	const uint32_t pitchBy = settings.phaseIncrement - heldPitch_;
	const uint32_t others = (settings.waveIndex ^ seen_.waveIndex) | (settings.pulseWidth ^ seen_.pulseWidth)
	                        | (settings.shift ^ seen_.shift) | (settings.density ^ seen_.density)
	                        | (settings.width ^ seen_.width) | (settings.subLevel ^ seen_.subLevel)
	                        | (settings.subSquare ^ seen_.subSquare) | (kSides ^ heldStereo_);
	if (others != 0 || heldSamples_ >= ((pitchBy == 0) ? heldFor_ : kHeldMoving)
	    || pitchBy + (heldPitch_ >> 10) > (heldPitch_ >> 9)) [[unlikely]] {
		settle(settings, kSides);
	}
	Pass p;
	for (int32_t done = 0; done < numSamples; done += kChunk) {
		p.samples = std::min(kChunk, numSamples - done);
		draw<kSides>(p);
		out(p, done);
		// (and the second half of a step on the last sample is for next time)
		const uint32_t* const last = p.steps + (kSides ? 2 : 1) * p.samples;
		for (int32_t side = 0; side < (kSides ? 2 : 1); side++) {
			heldLine_[side] = p.line[side] + last[side] - static_cast<uint32_t>(heldRise_[side]);
		}
	}
}

void Bribersaw::renderMono(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	passes<false>(numSamples, settings, [&](Pass& p, int32_t done) {
		p.line[0] = addLine<1>(out + done, p.steps, p.line[0], p.samples, amplitude + amplitudeIncrement * done,
		                       amplitudeIncrement);
	});
}

void Bribersaw::renderStereo(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                             int32_t amplitudeIncrement, int32_t amplitudeL, int32_t amplitudeR) {
	// Each side's amplitude, a bit down for room (a pan passes no more than twice)
	const int32_t from[2] = {mulHigh(amplitude, amplitudeL) << 2, mulHigh(amplitude, amplitudeR) << 2};
	const int32_t by[2] = {static_cast<int32_t>((static_cast<int64_t>(amplitudeIncrement) * amplitudeL) >> 30),
	                       static_cast<int32_t>((static_cast<int64_t>(amplitudeIncrement) * amplitudeR) >> 30)};
	if (settings.width > 0) {
		passes<true>(numSamples, settings, [&](Pass& p, int32_t done) {
			const int32_t now[2] = {from[0] + by[0] * done, from[1] + by[1] * done};
			addSides(out + 2 * done, p.steps, p.line, p.samples, now, by);
		});
		return;
	}
	passes<false>(numSamples, settings, [&](Pass& p, int32_t done) {
		uint32_t line = 0;
		for (int32_t side = 0; side < 2; side++) {
			line = addLine<2>(out + 2 * done + side, p.steps, p.line[0], p.samples, from[side] + by[side] * done,
			                  by[side]);
		}
		p.line[0] = line;
	});
}

void Bribersaw::renderPlain(int32_t* out, int32_t numSamples, const Settings& settings) {
	passes<false>(numSamples, settings, [&](Pass& p, int32_t done) {
		uint32_t line = p.line[0];
		for (int32_t i = 0; i < p.samples; i++) {
			line += p.steps[i];
			out[done + i] = static_cast<int32_t>(line);
		}
		p.line[0] = line;
	});
}

} // namespace deluge::dsp
