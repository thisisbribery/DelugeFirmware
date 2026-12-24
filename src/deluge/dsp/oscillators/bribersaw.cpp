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

/// Samples per pass. Times in a pass are in samples with 24 bits below the point, so 64 leaves room to add a period
constexpr int32_t kChunk = 64;
constexpr int32_t kTimeBits = 24;
/// While a note holds, times are in 2^20ths, up to 4096 samples, and worked out again before this many
constexpr int32_t kHeldBits = 20;
constexpr int32_t kHeldFor = 2048;
constexpr int32_t kHeldMoving = 160; ///< And while its pitch drifts
/// The same for a ride (see Bribersaw::ride()), and while SHIFT moves
constexpr int32_t kRideMoving = 320, kRideShifting = 48;
/// The lowest pitch whose sub, or saws an octave down, still wrap within 3000 samples
constexpr uint32_t kSlowest = 2863312;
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
template <bool kSides, int32_t kBits = kTimeBits>
[[gnu::always_inline]] inline void stepDown(uint32_t* steps, uint32_t time, Height height) {
	const auto part = static_cast<int32_t>((time << (32 - kBits)) >> 1);
	const int32_t late = mulHigh(height.left, part) << 1;
	if constexpr (kSides) {
		const int32_t lateR = mulHigh(height.right, part) << 1;
		uint32_t* const at = steps + 2 * (time >> kBits);
		const uint64_t here = loadPair(at);
		const uint64_t next = loadPair(at + 2);
		storePair(at, static_cast<uint32_t>(here) - (height.left - late),
		          static_cast<uint32_t>(here >> 32) - (height.right - lateR));
		storePair(at + 2, static_cast<uint32_t>(next) - late, static_cast<uint32_t>(next >> 32) - lateR);
	}
	else {
		uint32_t* const at = steps + (time >> kBits);
		at[0] -= height.left - late;
		at[1] -= late;
	}
}

/// All of a free running saw's wraps before end
template <bool kSides>
[[gnu::always_inline]] inline void wraps(uint32_t* steps, uint32_t time, const uint32_t* period, uint32_t end,
                                         Height height) {
	while (time < end) [[unlikely]] {
		stepDown<kSides>(steps, time, height);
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
template <bool kSides>
BRIBERSAW_LOOPS void syncedSteps(uint32_t* steps, const Synced& from, int32_t samples, Height height) {
	const uint32_t end = static_cast<uint32_t>(samples) << kTimeBits;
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
	heldPitch_ = lastPitch_ = 0;
	ride_.pitch = 0;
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

	/// What each sample adds to the one before, for mono or the left and right in pairs, and where they start
	/// (unsigned, as they may wrap on the way: a line of several saws only comes back in range once all their steps are
	/// in)
	alignas(16) uint32_t steps[2 * (kChunk + 4)];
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

template <bool kSides>
BRIBERSAW_IN_ORDER void Bribersaw::draw(Pass& p, const Settings& settings) {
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

	// The gains for the two groups and the centre. Mono takes them all as they are
	const int32_t gains[2][3] = {{kSides ? near_ : weight_, kSides ? far_ : weight_, weight_}, {far_, near_, weight_}};
	uint32_t* const steps = p.steps;
	uint32_t rises[2] = {};
	for (int32_t side = 0; side < (kSides ? 2 : 1); side++) {
		const int32_t* const gain = gains[side];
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

		rises[side] = rise;
		p.line[side] = static_cast<uint32_t>(line)
		               - static_cast<uint32_t>(rise >> 1); // A ramp averaged over a sample is half a sample behind
	}
	// (a mono one's 0 for the right is never used)
	const uint32x4_t riseQ = kSides ? vcombine_u32(vld1_u32(rises), vld1_u32(rises)) : vdupq_n_u32(rises[0]);
	for (int32_t i = 0; i <= n; i += kSides ? 2 : 4) {
		vst1q_u32(steps + (kSides ? 2 : 1) * i, riseQ);
	}

	const auto shaped = [&](Height height) {
		return Height{-(mulHigh(height.left, shape) << 1), kSides ? -(mulHigh(height.right, shape) << 1) : 0};
	};
	// Every step from a ramp's top to its bottom: two, which is twice the gain
	if (!shifting) {
		for (int32_t q = 0, k = 0; q < 3; q++) {
			const Height height = {gains[0][q], gains[1][q]};
			const int32_t stop = std::min(k + 4, kCentre + 1);
			for (int32_t l = k; l < stop; l++) {
				wraps<kSides>(steps, p.time[l], p.period + l, end, height);
			}
			if (shape != 0) {
				const Height up = shaped(height);
				for (int32_t l = k; l < stop; l++) {
					wraps<kSides>(steps, p.time2[l], p.period + l, end, up);
				}
			}
			k = stop;
		}
	}
	else {
		// ahead is the half cycle (16.16) its partner is on
		const auto play = [&](int32_t k, uint32_t wrap, uint32_t firstWrap, uint32_t ahead, Height height) {
			// Most passes, neither it nor its master wraps
			if (std::min(wrap, p.time[k]) >= end || p.slaveIncrement[k] == 0) {
				return;
			}
			const auto since = static_cast<uint32_t>((static_cast<uint64_t>(p.from[k] ^ kTop) * p.ratios[k]) >> 32);
			syncedSteps<kSides>(steps,
			                    {p.time[k], p.period[k], wrap, p.slavePeriod[k], firstWrap,
			                     static_cast<int32_t>((since + ahead) >> 16), static_cast<int32_t>(p.ratios[k]),
			                     p.slaveIncrement[k]},
			                    n, height);
		};
		for (int32_t k = 0; k <= kCentre; k++) {
			play(k, p.slaveTime[k], p.slavePeriod[k], 0, {gains[0][k >> 2], gains[1][k >> 2]});
		}
		if (shape != 0) {
			for (int32_t k = 0; k <= kCentre; k++) {
				play(k, p.time2[k], p.slavePeriod[k] >> 1, 0x8000u, shaped({gains[0][k >> 2], gains[1][k >> 2]}));
			}
		}
	}
	if (sub != 0) {
		wraps<kSides>(steps, p.time[kSub], p.period + kSub, end, {sub, sub});
		if (settings.subSquare) {
			const uint32x4_t half = samplesFor(vdupq_n_u32(p.from[kSub] ^ kTop), vaddq_f32(inverseF, inverseF));
			wraps<kSides>(steps, vgetq_lane_u32(half, 0), p.period + kSub, end, {-sub, -sub});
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
template <bool kSides>
BRIBERSAW_LOOPS void Bribersaw::drawHeld(Pass& p) {
	const int32_t n = p.samples;
	const uint32_t end = static_cast<uint32_t>(n) << kHeldBits;
	const uint32x2_t rise = vreinterpret_u32_s32(vld1_s32(heldRise_));
	const uint32x4_t riseQ = kSides ? vcombine_u32(rise, rise) : vdupq_lane_u32(rise, 0);
	for (int32_t i = 0; i <= n; i += kSides ? 2 : 4) {
		vst1q_u32(p.steps + (kSides ? 2 : 1) * i, riseQ);
	}
	p.line[0] = heldLine_[0];
	p.line[1] = heldLine_[1];
	uint32_t* wrap = heldWrap_;
	const auto lanes = [&](int32_t count, Height height) {
		do {
			uint32_t time = *wrap;
			while (time < end) [[unlikely]] {
				stepDown<kSides, kHeldBits>(p.steps, time, height);
				time += wrap[&heldPeriod_[0] - &heldWrap_[0]];
			}
			*wrap++ = time - end;
		} while (--count != 0);
	};
	if constexpr (kSides) {
		lanes(4, {near_, far_});
		lanes(4, {far_, near_});
		lanes(1, {weight_, weight_});
	}
	else {
		lanes(kCentre + 1, {weight_, weight_});
	}
	lanes(1, {heldSub_, heldSub_});
	if (heldSquare_) {
		lanes(1, {-heldSub_, -heldSub_});
	}
	heldSamples_ += n;
}

template <bool kSides, typename Out>
[[gnu::always_inline]] inline void Bribersaw::passes(int32_t numSamples, const Settings& settings, Out&& out) {
	if (ride_.pitch != 0) [[unlikely]] {
		rideOff();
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
	    && (moved || p.shape != 0 || kSides != heldStereo_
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
				hold(increment, settings, kSides);
			}
			drawHeld<kSides>(p);
			out(p, done);
			// (and the second half of a step on the last sample is for next time)
			const uint32_t* const last = p.steps + (kSides ? 2 : 1) * p.samples;
			for (int32_t side = 0; side < (kSides ? 2 : 1); side++) {
				heldLine_[side] = p.line[side] + last[side] - static_cast<uint32_t>(heldRise_[side]);
			}
		}
		else {
			draw<kSides>(p, settings);
			out(p, done);
		}
	}
}

/*
 * The lighter way (TEST: cpu_meter::kRide). What hold() does for a stack that stays put, for nearly any: SHAPE's
 * partners and SHIFT's slaves are held too, and what creeps (the pitch, DETUNE, SHAPE) is caught up with every few
 * milliseconds. The steps are put in at their final level, so the oscs of a voice share one buffer and one trip through
 * its output.
 */

namespace {
/// a * b >> kBits, for four
template <int32_t kBits>
[[gnu::always_inline]] inline uint32x4_t mulShift(uint32x4_t a, uint32x4_t b) {
	const uint64x2_t low = vmull_u32(vget_low_u32(a), vget_low_u32(b));
	const uint64x2_t high = vmull_u32(vget_high_u32(a), vget_high_u32(b));
	return vcombine_u32(vshrn_n_u64(low, kBits), vshrn_n_u64(high, kBits));
}
/// Which of Ride::height each lane has
constexpr uint8_t kHeightOf[24] = {0, 0, 0, 0, 1, 1, 1, 1, 2, 3, 4, 0, 5, 5, 5, 5, 6, 6, 6, 6, 7, 0, 0, 0};
} // namespace

/// Begin, at phase_
BRIBERSAW_LOOPS void Bribersaw::rideFrom(uint32_t increment, const Settings& settings, bool sides, int32_t shape) {
	alignas(16) static constexpr float kLastPitch[4] = {kUnity, 0.5f, 0.5f, 0.f};
	alignas(16) static constexpr float kLastInverse[4] = {1.f / kUnity, 2.f, 2.f, kNever};
	Ride& r = ride_;
	phase_[kSub + 1] = phase_[kSub] ^ kTop;
	const bool synced = ratio_ > 1.002f;
	const float32x4_t incrementF = vdupq_n_f32(static_cast<float>(increment));
	const float32x4_t inverseF = vdupq_n_f32(1.f / static_cast<float>(increment));
	const uint32x4_t flip = vdupq_n_u32(~kTop), most = vdupq_n_u32(0xBFFFFFFFu);
	const float32x4_t cycle = vdupq_n_f32(4294967296.f);
	uint32_t* const wrap = synced ? r.restart : r.wrap;
	uint32_t* const period = synced ? r.masterPeriod : r.period;
	uint32_t* const by = synced ? r.masterIncrement : r.increment;
	const float32x4x3_t v = {vmulq_f32(inverseF, vld1q_f32(inverse_)), vmulq_f32(inverseF, vld1q_f32(inverse_ + 4)),
	                         vmulq_f32(inverseF, vld1q_f32(kLastInverse))};
	const float32x4x3_t f = {vmulq_f32(incrementF, vld1q_f32(pitch_)), vmulq_f32(incrementF, vld1q_f32(pitch_ + 4)),
	                         vmulq_f32(incrementF, vld1q_f32(kLastPitch))};
	float32x4x3_t room = {vcvtq_f32_u32(veorq_u32(vld1q_u32(phase_), flip)),
	                      vcvtq_f32_u32(veorq_u32(vld1q_u32(phase_ + 4), flip)),
	                      vcvtq_f32_u32(veorq_u32(vld1q_u32(phase_ + 8), flip))};
	room = {vmulq_f32(room.val[0], v.val[0]), vmulq_f32(room.val[1], v.val[1]), vmulq_f32(room.val[2], v.val[2])};
	const float32x4x3_t each = {vmulq_f32(cycle, v.val[0]), vmulq_f32(cycle, v.val[1]), vmulq_f32(cycle, v.val[2])};
#pragma GCC unroll 3
	for (int32_t q = 0; q < 3; q++) {
		vst1q_u32(wrap + q * 4, vcvtq_n_u32_f32(room.val[q], kHeldBits));
		vst1q_u32(period + q * 4, vminq_u32(vcvtq_n_u32_f32(each.val[q], kHeldBits), most));
		vst1q_u32(by + q * 4, vcvtq_u32_f32(f.val[q]));
	}
	r.now = 0;
	r.samples = 0;
	r.pitch = increment;
	if (synced) {
		std::copy_n(wrap + kSub, 2, r.wrap + kSub);
		std::copy_n(period + kSub, 2, r.period + kSub);
	}
	rideSettle(settings, sides, shape);
}

/// Where the line is and how it rises, from the ramps', their partners' and the increments' sums
[[gnu::always_inline]] inline void Bribersaw::rideLine(const int32_t* start, const int32_t* start2,
                                                       const int32_t* slope) {
	Ride& r = ride_;
	const int32_t sub = r.height[3][0];
	const uint32_t subLeft = r.wrap[kSub] - r.now;
	const auto subRamp = static_cast<int32_t>(
	    static_cast<uint32_t>((static_cast<uint64_t>(subLeft) * (r.pitch >> 1)) >> kHeldBits) ^ ~kTop);
	for (int32_t side = 0; side < 2; side++) {
		int64_t from = 0, up = 0;
		for (int32_t q = 0; q < 3; q++) {
			const int32_t gain = r.height[q][side];
			from += static_cast<int64_t>(start[q]) * gain - static_cast<int64_t>(start2[q]) * gain;
			up += static_cast<int64_t>(slope[q]) * gain;
		}
		auto line = static_cast<uint32_t>(from >> 30);
		auto rise = static_cast<int32_t>(up >> 30);
		if (sub != 0) {
			if (r.subSquare) {
				line += (subRamp >= 0) ? (sub >> 1) : -(sub >> 1);
			}
			else {
				line += mulHigh(subRamp, sub);
				rise += mulHigh(static_cast<int32_t>(r.pitch >> 1), sub);
			}
		}
		r.rise[side] = rise;
		r.line[side] = line - static_cast<uint32_t>(rise >> 1);
	}
}

/// SHIFT moved, and nothing else: the slaves go on from where their masters are, at the new ratio. In plain whole
/// numbers, lane by lane: with this many steps to each the vector unit takes three times as long
BRIBERSAW_LOOPS void Bribersaw::rideShift() {
	Ride& r = ride_;
	const auto ratio = static_cast<uint32_t>(ratio_ * 65536.f);
	const auto inverse = static_cast<uint32_t>(inverseRatio_ * 4294967040.f);
	const uint32_t now = r.now;
	const int32_t shape = r.shape;
	const auto high = [](uint32_t a, uint32_t b) {
		return static_cast<uint32_t>((static_cast<uint64_t>(a) * b) >> 32);
	};
	int32_t start[3] = {}, start2[3] = {}, slope[3];
	const int32_t saws = cacheSaws_;
	const int32_t first = (saws > 1) + (saws > 4) + (saws > 5) + (saws > 8);
	const int32_t counts[3] = {first, saws - 1 - first, 1};
	for (int32_t q = 0; q < 3; q++) {
		int32_t sum = 0, sum2 = 0;
		for (int32_t lane = q * 4, stop = lane + counts[q]; lane < stop; lane++) {
			const auto from = ~static_cast<uint32_t>(
			    (static_cast<uint64_t>(r.restart[lane] - now) * r.masterIncrement[lane]) >> kHeldBits);
			const uint64_t gone = static_cast<uint64_t>(from) * ratio;
			const auto since = static_cast<uint32_t>(gone >> 16);
			const uint32_t period = high(r.masterPeriod[lane], inverse);
			r.period[lane] = period;
			r.wrap[lane] = now + high(~since, period);
			r.wrapsDone[lane] = static_cast<int32_t>(gone >> 48);
			sum += static_cast<int32_t>(since ^ kTop) >> 2;
			if (shape != 0) {
				r.wrap[kLanes + lane] = now + high(~(since ^ kTop), period);
				r.wrapsDone[kLanes + lane] = static_cast<int32_t>(gone >> 48) + static_cast<int32_t>(since >> 31);
				sum2 += static_cast<int32_t>(since) >> 2;
			}
		}
		start[q] = sum;
		slope[q] = static_cast<int32_t>((static_cast<int64_t>(r.masterSlope[q]) * ratio) >> 16);
		if (shape != 0) {
			start2[q] = mulHigh(sum2, shape) << 1;
			slope[q] -= mulHigh(slope[q], shape) << 1;
		}
	}
	r.ratio = static_cast<int32_t>(ratio);
	rideLine(start, start2, slope);
}

/// What follows from when the masters wrap
BRIBERSAW_IN_ORDER void Bribersaw::rideSettle(const Settings& settings, bool sides, int32_t shape) {
	Ride& r = ride_;
	const bool synced = ratio_ > 1.002f;
	const uint32x4_t now = vdupq_n_u32(r.now), top = vdupq_n_u32(kTop), none = vdupq_n_u32(0);
	uint32x4x3_t since, by, period; // From the bottom of each ramp on
	if (synced) {
		const auto ratioBits = static_cast<uint32_t>(ratio_ * 65536.f);
		const uint32x4_t ratio = vdupq_n_u32(ratioBits);
		const uint32x4_t inverse = vdupq_n_u32(static_cast<uint32_t>(inverseRatio_ * 4294967040.f));
		const uint64x2_t half = vdupq_n_u64(1ull << 47);
#pragma GCC unroll 3
		for (int32_t q = 0; q < 3; q++) {
			const uint32x4_t masterBy = vld1q_u32(r.masterIncrement + q * 4);
			const uint32x4_t room = mulShift<kHeldBits>(vsubq_u32(vld1q_u32(r.restart + q * 4), now), masterBy);
			const uint32x4_t from = vbicq_u32(vtstq_u32(masterBy, masterBy), room); // ~room, where there is one
			const uint64x2_t low = vmull_u32(vget_low_u32(from), vget_low_u32(ratio));
			const uint64x2_t high = vmull_u32(vget_high_u32(from), vget_high_u32(ratio));
			since.val[q] = vcombine_u32(vshrn_n_u64(low, 16), vshrn_n_u64(high, 16));
			by.val[q] = mulShift<16>(masterBy, ratio);
			period.val[q] = mulShift<32>(vld1q_u32(r.masterPeriod + q * 4), inverse);
			const uint32x4_t done = vcombine_u32(vshrn_n_u64(low, 32), vshrn_n_u64(high, 32));
			vst1q_s32(r.wrapsDone + q * 4, vreinterpretq_s32_u32(vshrq_n_u32(done, 16)));
			if (shape != 0) {
				const uint32x4_t done2 = vcombine_u32(vshrn_n_u64(vaddq_u64(low, half), 32), //
				                                      vshrn_n_u64(vaddq_u64(high, half), 32));
				vst1q_s32(r.wrapsDone + kLanes + q * 4, vreinterpretq_s32_u32(vshrq_n_u32(done2, 16)));
			}
		}
		const uint32_t subWraps[2] = {r.wrap[kSub], r.wrap[kSub + 1]}, subPeriods[2] = {r.period[kSub], r.period[kSub]};
#pragma GCC unroll 3
		for (int32_t q = 0; q < 3; q++) {
			vst1q_u32(r.wrap + q * 4, vaddq_u32(now, mulShift<32>(vmvnq_u32(since.val[q]), period.val[q])));
			vst1q_u32(r.period + q * 4, period.val[q]);
		}
		std::copy_n(subWraps, 2, r.wrap + kSub);
		std::copy_n(subPeriods, 2, r.period + kSub);
		r.ratio = static_cast<int32_t>(ratioBits);
		sumsOf(r.masterSlope, {vreinterpretq_s32_u32(vshrq_n_u32(vld1q_u32(r.masterIncrement), 2)),
		                       vreinterpretq_s32_u32(vshrq_n_u32(vld1q_u32(r.masterIncrement + 4), 2)),
		                       vreinterpretq_s32_u32(vshrq_n_u32(vld1q_u32(r.masterIncrement + 8), 2))});
	}
	else {
#pragma GCC unroll 3
		for (int32_t q = 0; q < 3; q++) {
			by.val[q] = vld1q_u32(r.increment + q * 4);
			since.val[q] = veorq_u32(vld1q_u32(phase_ + q * 4), top); // (only ever as rideFrom() begins)
			period.val[q] = vld1q_u32(r.period + q * 4);
		}
		r.ratio = 0;
	}
	const uint32x4x3_t here = {vcgtq_u32(by.val[0], none), vcgtq_u32(by.val[1], none), vcgtq_u32(by.val[2], none)};
	int32_t start[3], start2[3] = {}, slope[3];
	sumsOf(start, quarters({vandq_u32(veorq_u32(since.val[0], top), here.val[0]),
	                        vandq_u32(veorq_u32(since.val[1], top), here.val[1]),
	                        vandq_u32(veorq_u32(since.val[2], top), here.val[2])}));
	sumsOf(slope, {vreinterpretq_s32_u32(vshrq_n_u32(by.val[0], 2)), vreinterpretq_s32_u32(vshrq_n_u32(by.val[1], 2)),
	               vreinterpretq_s32_u32(vshrq_n_u32(by.val[2], 2))});
	if (shape != 0) {
		sumsOf(start2, quarters({vandq_u32(since.val[0], here.val[0]), vandq_u32(since.val[1], here.val[1]),
		                         vandq_u32(since.val[2], here.val[2])}));
#pragma GCC unroll 3
		for (int32_t q = 0; q < 3; q++) {
			const uint32x4_t room = vmvnq_u32(veorq_u32(since.val[q], top));
			vst1q_u32(r.wrap + kLanes + q * 4, vaddq_u32(now, mulShift<32>(room, period.val[q])));
		}
		for (int32_t q = 0; q < 3; q++) {
			start2[q] = mulHigh(start2[q], shape) << 1;
			slope[q] -= mulHigh(slope[q], shape) << 1;
		}
	}

	const int32_t sub = std::clamp<int32_t>(settings.subLevel, 0, kMaxSub) * (kFull / kMaxSub);
	const int32_t gains[3][2] = {{sides ? near_ : weight_, sides ? far_ : weight_},
	                             {sides ? far_ : weight_, sides ? near_ : weight_},
	                             {weight_, weight_}};
	for (int32_t side = 0; side < 2; side++) {
		for (int32_t q = 0; q < 3; q++) {
			r.height[q][side] = gains[q][side] >> 1;
			r.height[5 + q][side] = -mulHigh(gains[q][side], shape);
		}
		r.height[3][side] = sub >> 1;
		r.height[4][side] = -(sub >> 1);
	}
	r.subSquare = settings.subSquare;
	rideLine(start, start2, slope);
	r.shape = shape;
	r.sides = sides;

	// DENSITY brings the saws of a group in from its first lane on
	const int32_t saws = cacheSaws_;
	const int32_t first = (saws > 1) + (saws > 4) + (saws > 5) + (saws > 8);
	const int32_t second = saws - 1 - first;
	int32_t runs = 0;
	const auto run = [&](int32_t from, int32_t count, bool joins) {
		if (count == 0) {
			return;
		}
		if (joins && runs != 0 && r.runs[runs - 1][0] + r.runs[runs - 1][1] == from) {
			r.runs[runs - 1][1] += count;
			return;
		}
		r.runs[runs][0] = static_cast<uint8_t>(from);
		r.runs[runs++][1] = static_cast<uint8_t>(count);
	};
	const int32_t subs = (sub == 0) ? 0 : settings.subSquare ? 2 : 1;
	if (synced) {
		run(kSub, subs, false);
		r.plainRuns = static_cast<uint8_t>(runs);
	}
	bool joins = !synced;
	for (int32_t at = 0; at <= ((shape != 0) ? kLanes : 0); at += kLanes) {
		run(at, first, false);
		run(at + 4, second, joins || at != 0 || first != 0);
		run(at + 8, (synced || at != 0) ? 1 : 1 + subs, true);
	}
	r.allRuns = static_cast<uint8_t>(runs);
	if (!synced) {
		r.plainRuns = r.allRuns;
	}
}

/// The pitch crept, and nothing else: all the times still to come move with it
BRIBERSAW_LOOPS void Bribersaw::rideTo(uint32_t increment) {
	Ride& r = ride_;
	const uint32_t was = r.pitch, now = r.now;
	const double by = static_cast<double>(increment) / static_cast<double>(was);
	const auto up = static_cast<uint32_t>(by * (1 << 30));
	const auto stretch = static_cast<uint32_t>((1 << 30) / by);
	const auto times = [](uint32_t a, uint32_t b) {
		return static_cast<uint32_t>((static_cast<uint64_t>(a) * b + (1u << 29)) >> 30);
	};
	for (int32_t run = 0; run < r.plainRuns; run++) {
		for (int32_t lane = r.runs[run][0], stop = lane + r.runs[run][1]; lane < stop; lane++) {
			r.wrap[lane] = now + times(r.wrap[lane] - now, stretch);
			if (lane < kLanes) {
				r.period[lane] = times(r.period[lane], stretch);
				r.increment[lane] = times(r.increment[lane], up);
			}
		}
	}
	for (int32_t side = 0; side < 2; side++) {
		const int32_t rise = r.rise[side];
		const auto next = static_cast<int32_t>((static_cast<int64_t>(rise) * up) >> 30);
		r.rise[side] = next;
		r.line[side] += static_cast<uint32_t>(rise >> 1) - static_cast<uint32_t>(next >> 1);
	}
	if (r.height[3][0] == 0) {
		phase_[kSub] += ((was >> 1) - (increment >> 1)) * static_cast<uint32_t>(r.samples); // (see rideOff())
	}
	r.pitch = increment;
}

/// Bring phase_ up to where it got to
void Bribersaw::rideOff() {
	Ride& r = ride_;
	const uint32_t* const wrap = (r.ratio != 0) ? r.restart : r.wrap;
	const uint32_t* const by = (r.ratio != 0) ? r.masterIncrement : r.increment;
	const uint32x4_t now = vdupq_n_u32(r.now), flip = vdupq_n_u32(~kTop);
	const uint32_t silentSub = phase_[kSub]; // (nobody follows its wraps)
	const uint32_t sub =
	    static_cast<uint32_t>((static_cast<uint64_t>(r.wrap[kSub] - r.now) * (r.pitch >> 1)) >> kHeldBits);
#pragma GCC unroll 3
	for (int32_t q = 0; q < 3; q++) {
		const uint32x4_t each = vld1q_u32(by + q * 4);
		const uint32x4_t room = mulShift<kHeldBits>(vsubq_u32(vld1q_u32(wrap + q * 4), now), each);
		vst1q_u32(phase_ + q * 4, vandq_u32(veorq_u32(room, flip), vtstq_u32(each, each)));
	}
	phase_[kSub] = (r.height[3][0] != 0) ? sub ^ ~kTop : silentSub + (r.pitch >> 1) * static_cast<uint32_t>(r.samples);
	phase_[kSub + 1] = phase_[kSub + 2] = 0;
	r.pitch = 0;
}

/// syncedSteps() for a saw of a ride, or its partner
template <bool kSides>
BRIBERSAW_LOOPS void Bribersaw::rideSync(uint32_t* steps, uint32_t end, int32_t lane, const int32_t* height,
                                         const int32_t* loud) {
	Ride& r = ride_;
	const int32_t saw = (lane >= kLanes) ? lane - kLanes : lane;
	const uint32_t now = r.now;
	uint32_t wrap = r.wrap[lane] - now, restart = r.restart[saw] - now;
	const uint32_t period = r.period[saw];
	const Height step = {loud[0], loud[1]};
	uint32_t lineL = r.line[0], lineR = r.line[1];
	int32_t done = r.wrapsDone[lane];
	while (true) {
		const uint32_t stop = std::min(restart & ~((1u << kHeldBits) - 1), end);
		while (wrap < stop) {
			stepDown<kSides, kHeldBits>(steps, wrap, step);
			lineL -= height[0];
			lineR -= height[1];
			done++;
			wrap += period;
		}
		if (restart >= end) {
			break;
		}
		const auto slope = static_cast<int32_t>(
		    (static_cast<uint64_t>(r.masterIncrement[saw]) * static_cast<uint32_t>(r.ratio)) >> 17);
		const int32_t gone = ((done << 16) - r.ratio) * (1 << 14);
		const int32_t half = mulHigh(step.left, slope);
		uint32_t* const here = steps + (kSides ? 2 : 1) * (restart >> kHeldBits);
		here[0] += (mulHigh(step.left, gone) << 2) + half;
		here[kSides ? 2 : 1] -= half;
		lineL += mulHigh(height[0], gone) << 2;
		if constexpr (kSides) {
			const int32_t halfR = mulHigh(step.right, slope);
			here[1] += (mulHigh(step.right, gone) << 2) + halfR;
			here[3] -= halfR;
			lineR += mulHigh(height[1], gone) << 2;
		}
		wrap = restart + ((lane == saw) ? period : period >> 1);
		done = 0;
		restart += r.masterPeriod[saw];
	}
	r.line[0] = lineL;
	r.line[1] = lineR;
	r.wrap[lane] = wrap + now;
	r.wrapsDone[lane] = done;
}

/// Put this pass's steps in, times the amplitude if kLoud, and move on
template <bool kSides, bool kLoud>
BRIBERSAW_LOOPS void Bribersaw::rideSteps(uint32_t* steps, int32_t numSamples) {
	Ride& r = ride_;
	const uint32_t end = static_cast<uint32_t>(numSamples) << kHeldBits;
	const uint32_t now = r.now;
	r.line[0] += static_cast<uint32_t>(r.rise[0]) * static_cast<uint32_t>(numSamples);
	r.line[1] += static_cast<uint32_t>(r.rise[1]) * static_cast<uint32_t>(numSamples);
	const uint8_t(*run)[2] = r.runs;
	// Look for the ones that wrap first: with nothing else to keep at hand, that's quick
	uint8_t wrapping[2 * kLanes + 1];
	uint8_t* last = wrapping;
	for (int32_t left = r.plainRuns; left > 0; left--, run++) {
		int32_t lane = (*run)[0];
		const uint32_t* wrap = r.wrap + lane;
		const uint32_t* const stop = wrap + (*run)[1];
		do {
			const uint32_t time = *wrap++ - now;
			*last = static_cast<uint8_t>(lane++);
			last += (time < end) ? 1 : 0;
		} while (wrap != stop);
	}
	if (last != wrapping) {
		uint32_t lineL = r.line[0], lineR = r.line[1];
		const uint8_t* at = wrapping;
		do {
			const int32_t lane = *at++;
			const int32_t* const height = r.height[kHeightOf[lane]];
			const int32_t left = height[0], right = height[1];
			const Height loud = {kLoud ? mulHigh(left * 2, r.amplitude[0]) : left * 2,
			                     !kSides ? 0
			                     : kLoud ? mulHigh(right * 2, r.amplitude[1])
			                             : right * 2};
			const uint32_t period = r.period[(lane >= kLanes) ? lane - kLanes : lane];
			uint32_t time = r.wrap[lane] - now;
			do {
				stepDown<kSides, kHeldBits>(steps, time, loud);
				lineL -= left;
				lineR -= right;
				time += period;
			} while (time < end);
			r.wrap[lane] = time + now;
		} while (at != last);
		r.line[0] = lineL;
		r.line[1] = lineR;
	}
	if (r.ratio != 0) {
		last = wrapping;
		for (int32_t left = r.allRuns - r.plainRuns; left > 0; left--, run++) {
			int32_t lane = (*run)[0];
			const uint32_t* wrap = r.wrap + lane;
			const uint32_t* restart = r.restart + ((lane >= kLanes) ? lane - kLanes : lane);
			const uint32_t* const stop = wrap + (*run)[1];
			do {
				const uint32_t time = *wrap++ - now, again = *restart++ - now;
				*last = static_cast<uint8_t>(lane++);
				last += (std::min(time, again) < end) ? 1 : 0;
			} while (wrap != stop);
		}
		for (const uint8_t* at = wrapping; at != last; at++) {
			const int32_t* const height = r.height[kHeightOf[*at]];
			const int32_t loud[2] = {kLoud ? mulHigh(height[0] * 2, r.amplitude[0]) : height[0] * 2,
			                         kLoud ? mulHigh(height[1] * 2, r.amplitude[1]) : height[1] * 2};
			rideSync<kSides>(steps, end, *at, height, loud);
		}
		for (const uint8_t* at = wrapping; at != last; at++) { // (once their partners have had them too)
			if (*at < kLanes) {
				uint32_t restart = r.restart[*at] - now;
				while (restart < end) {
					restart += r.masterPeriod[*at];
				}
				r.restart[*at] = restart + now;
			}
		}
	}
	r.now = now + end;
	r.samples += numSamples;
}

/// Something moved, or it's not riding: begin again from where it got to
[[gnu::noinline]] bool Bribersaw::rideAgain(const Settings& settings, bool sides) {
	Ride& r = ride_;
	const uint32_t increment = settings.phaseIncrement;
	const auto width = static_cast<int32_t>(settings.pulseWidth);
	int32_t shape = (width >= 0) ? width : (width == INT32_MIN) ? INT32_MAX : -width;
	shape = (shape < (1 << 21)) ? 0 : shape;
	const bool rides = r.pitch != 0 && r.samples < kHeldFor && shape == r.shape && sides == r.sides
	                   && settings.waveIndex == r.last.waveIndex && settings.density == r.last.density
	                   && settings.width == r.last.width && settings.subLevel == r.last.subLevel
	                   && settings.subSquare == r.last.subSquare;
	if (rides && r.ratio == 0 && settings.shift == r.last.shift
	    && ((increment > r.pitch) ? increment - r.pitch : r.pitch - increment) < (r.pitch >> 2) && increment >= kSlowest
	    && increment < (1u << 30)) {
		rideTo(increment);
		r.soon = r.samples + kRideMoving;
		r.last.phaseIncrement = increment;
		lastPitch_ = increment;
		return true;
	}
	// Only SHIFT, which is on and stays so: the masters go on as they are
	const bool onlyShift = rides && r.pitch == increment && r.ratio != 0 && settings.shift != r.last.shift;
	if (r.pitch != 0 && !onlyShift) {
		rideOff();
	}
	// The slowest saw's cycle has to fit the clock with room to spare, and no saw may be past Nyquist
	if (increment >= (1u << 30)
	    || (increment < kSlowest
	        && (increment < 1804000 || settings.subLevel > 0 || detuneSemitones(settings.waveIndex) > 4.f))) {
		return false;
	}
	if (heldPitch_ != 0) {
		letGo();
	}
	prepare(settings);
	const bool under = increment < (1u << 27) || static_cast<float>(increment) * ratio_ < 0.49f * kTwoTo31;
	if (r.pitch != 0 && under && ratio_ > 1.002f) {
		rideShift();
	}
	else {
		if (r.pitch != 0) {
			rideOff();
		}
		if (!under) {
			return false; // Some slaves would have to be held under Nyquist
		}
		rideFrom(increment, settings, sides, shape);
	}
	r.soon = r.samples + ((r.ratio != 0) ? kRideShifting : kRideMoving);
	r.last = settings;
	lastPitch_ = increment;
	return true;
}

/// Render this way if it can, or leave it to finish()
bool Bribersaw::ride(int32_t* out, int32_t numSamples, const Settings& settings, bool sides, const int32_t* amplitude,
                     const int32_t* amplitudeIncrement) {
	Ride& r = ride_;
	const Settings& last = r.last;
	const uint32_t pitch = settings.phaseIncrement - last.phaseIncrement;
	const uint32_t detune = settings.waveIndex - last.waveIndex, shape = settings.pulseWidth - last.pulseWidth;
	const uint32_t shift = settings.shift - last.shift;
	const auto near = [](uint32_t by, uint32_t most) { return by + most <= 2 * most; };
	// What creeps may lag by a few milliseconds, but not by much
	const bool holds =
	    r.pitch != 0
	    && ((last.density ^ settings.density) | (last.width ^ settings.width) | (last.subLevel ^ settings.subLevel)
	        | (last.subSquare ^ settings.subSquare) | (static_cast<int32_t>(r.sides) ^ static_cast<int32_t>(sides)))
	           == 0
	    && (((pitch | detune | shape | shift) == 0)
	            ? r.samples < kHeldFor
	            : (r.samples < r.soon && near(pitch, last.phaseIncrement >> 10) && near(detune, 1 << 24)
	               && near(shape, 1 << 22) && near(shift, static_cast<uint32_t>(kShiftFull / (3 * 64)))));
	if (!holds && !rideAgain(settings, sides)) [[unlikely]] {
		return false;
	}

	for (int32_t side = 0; side < 2; side++) {
		r.amplitude[side] = std::clamp<int32_t>(amplitude[side], -(1 << 29), (1 << 29) - 1) * 4;
	}
	if ((amplitudeIncrement[0] | amplitudeIncrement[1]) == 0) [[likely]] {
		if (numWaiting == kMostWaiting) {
			finishAll(out, numSamples, sides);
		}
		waiting[numWaiting++] = this;
		return true;
	}

	// The level slides: by itself, as drawHeld()'s
	alignas(16) uint32_t steps[2 * (kChunk + 4)];
	for (int32_t done = 0; done < numSamples; done += kChunk) {
		const int32_t n = std::min(kChunk, numSamples - done);
		uint32_t line[2] = {r.line[0] * 2, r.line[1] * 2};
		const int32_t now[2] = {amplitude[0] + amplitudeIncrement[0] * done,
		                        amplitude[1] + amplitudeIncrement[1] * done};
		const uint32x2_t rise = vreinterpret_u32_s32(vshl_n_s32(vld1_s32(r.rise), 1));
		const uint32x4_t riseQ = sides ? vcombine_u32(rise, rise) : vdupq_lane_u32(rise, 0);
		for (int32_t i = 0; i <= (sides ? 2 * n + 1 : n); i += 4) {
			vst1q_u32(steps + i, riseQ);
		}
		if (sides) {
			rideSteps<true, false>(steps, n);
			addSides(out + 2 * done, steps, line, n, now, amplitudeIncrement);
		}
		else {
			rideSteps<false, false>(steps, n);
			addLine<1>(out + done, steps, line[0], n, now[0], amplitudeIncrement[0]);
		}
	}
	return true;
}

namespace {
/// count pairs of the same two, or up to three more
[[gnu::always_inline]] inline void fillPairs(uint32_t* to, uint32_t first, uint32_t second, int32_t count) {
	uint32_t* const end = to + 2 * count;
	do {
#if defined(__arm__)
		const uint64_t both = (static_cast<uint64_t>(second) << 32) | first;
		asm("strd %1, %H1, [%0]\n\tstrd %1, %H1, [%0, #8]\n\tstrd %1, %H1, [%0, #16]\n\tstrd %1, %H1, [%0, #24]"
		    :
		    : "r"(to), "r"(both)
		    : "memory");
#else
		for (int32_t i = 0; i < 8; i += 2) {
			to[i] = first;
			to[i + 1] = second;
		}
#endif
		to += 8;
	} while (to < end);
}

/// Add up the steps, on each side, and add that to every sample
BRIBERSAW_IN_ORDER void addPlainSides(int32_t* out, const uint32_t* steps, uint32_t lineL, uint32_t lineR, int32_t n) {
	const int32_t* const end = out + 2 * n; // (n > 0)
	const auto frame = [&] {
		const uint64_t step = loadPair(steps);
		steps += 2;
		lineL += static_cast<uint32_t>(step);
		lineR += static_cast<uint32_t>(step >> 32);
		out[0] = static_cast<int32_t>(static_cast<uint32_t>(out[0]) + lineL);
		out[1] = static_cast<int32_t>(static_cast<uint32_t>(out[1]) + lineR);
		out += 2;
	};
#if defined(__arm__)
	if ((n & 1) == 0) {
		frame();
	}
	// As addSides()
#define BRIBERSAW_FRAME(now, step, at)                                                                                 \
	"ldrd %[" now "], %H[" now "], [%[steps], #" step "]\n"                                                            \
	"add %[lineL], %[lineL], %[" now "]\n"                                                                             \
	"add %[lineR], %[lineR], %H[" now "]\n"                                                                            \
	"ldrd %[" now "], %H[" now "], [%[out], #" at "]\n"                                                                \
	"add %[" now "], %[" now "], %[lineL]\n"                                                                           \
	"add %H[" now "], %H[" now "], %[lineR]\n"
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
	               [lineR] "+r"(lineR)
	             : [end] "r"(end)
	             : "cc", "memory");
#undef BRIBERSAW_FRAME
#else
	while (out != end) {
		frame();
	}
#endif
}
BRIBERSAW_LOOPS void addPlain(int32_t* out, const uint32_t* steps, uint32_t line, int32_t n) {
	for (; n >= 4; n -= 4) {
		uint32_t o0 = out[0], o1 = out[1], o2 = out[2], o3 = out[3];
		line += steps[0];
		o0 += line;
		line += steps[1];
		o1 += line;
		line += steps[2];
		o2 += line;
		line += steps[3];
		o3 += line;
		asm("" : "+r"(o0), "+r"(o1), "+r"(o2), "+r"(o3));
		out[0] = static_cast<int32_t>(o0);
		out[1] = static_cast<int32_t>(o1);
		out[2] = static_cast<int32_t>(o2);
		out[3] = static_cast<int32_t>(o3);
		steps += 4;
		out += 4;
	}
	for (; n > 0; n--) {
		line += *steps++;
		*out = static_cast<int32_t>(static_cast<uint32_t>(*out) + line);
		out++;
	}
}
} // namespace

/// Everything waiting, all at once
template <bool kSides>
BRIBERSAW_LOOPS void Bribersaw::finishSides(int32_t* out, int32_t numSamples) {
	alignas(16) uint32_t steps[2 * (kChunk + 4)];
	Bribersaw* const* const stop = waiting + numWaiting;
	for (int32_t left = numSamples; left > 0; left -= kChunk) {
		const int32_t n = std::min(kChunk, left);
		uint32_t lineL = 0, lineR = 0, rise[2] = {};
		for (Bribersaw* const* w = waiting; w != stop; w++) {
			const Ride& r = (*w)->ride_;
			lineL += static_cast<uint32_t>(mulHigh(static_cast<int32_t>(r.line[0]), r.amplitude[0])) * 2;
			rise[0] += mulHigh(r.rise[0] * 2, r.amplitude[0]);
			if (kSides) {
				lineR += static_cast<uint32_t>(mulHigh(static_cast<int32_t>(r.line[1]), r.amplitude[1])) * 2;
				rise[1] += mulHigh(r.rise[1] * 2, r.amplitude[1]);
			}
		}
		fillPairs(steps, rise[0], kSides ? rise[1] : rise[0], kSides ? n + 1 : (n + 2) >> 1);
		for (Bribersaw* const* w = waiting; w != stop; w++) {
			(*w)->rideSteps<kSides, true>(steps, n);
		}
		if (kSides) {
			addPlainSides(out, steps, lineL, lineR, n);
			out += 2 * n;
		}
		else {
			addPlain(out, steps, lineL, n);
			out += n;
		}
	}
}

void Bribersaw::finishAll(int32_t* out, int32_t numSamples, bool stereo) {
	if (stereo) {
		finishSides<true>(out, numSamples);
	}
	else {
		finishSides<false>(out, numSamples);
	}
	numWaiting = 0;
}

void Bribersaw::renderMono(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	if ((cpu_meter::variant & cpu_meter::kRide) != 0) {
		const int32_t from[2] = {amplitude, 0}, by[2] = {amplitudeIncrement, 0};
		if (ride(out, numSamples, settings, false, from, by)) {
			return;
		}
	}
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
	if ((cpu_meter::variant & cpu_meter::kRide) != 0 && ride(out, numSamples, settings, true, from, by)) {
		return;
	}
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
