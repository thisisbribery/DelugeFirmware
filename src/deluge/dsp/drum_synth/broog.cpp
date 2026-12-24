/*
 * BROOG: a 1970s three oscillator monosynth's voice as a Deluge synth engine, after Idle Foundry's CA-72.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later).
 * Deluge integration and the Bribe mods Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The laws are CA-72's (crates/ca72/src/light.rs `laws`, voice.rs's knob tracks), at 44.1 kHz. Not affiliated with or
 * endorsed by Idle Foundry or Moog Music.
 *
 * Built to cost what the Deluge's own oscillators do. Every waveform here is straight lines between edges, so away from
 * its edges any mix of the three oscillators is one straight line, which is all most buffers need. An edge adds its
 * step or bend to what's left of the buffer, band-limited over the samples beside it. Only modulation at audio rate and
 * sync work out a phase a sample.
 */

#include "dsp/drum_synth/broog.h"
#include "dsp/drum_synth/dco_parts.h"
#include "dsp/drum_synth/per_sample.h"
#include "dsp/fast_math16.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>
#include <type_traits>

namespace deluge::dsp::drum_synth::broog {

FilterFm filterFm{};

namespace {

constexpr float kRate = 44100.f;
constexpr float kOne = 268435456.f; ///< 2^28: a full sawtooth at VOLUME 10, in here
constexpr float k2p31 = 2147483648.f;
constexpr uint32_t kMinIncrement = 4296;
constexpr uint32_t kMaxIncrement = 1932735282; // 0.45 fs
constexpr uint32_t kA4Increment = static_cast<uint32_t>(440. / 44100. * 4294967296.);

/// Per-buffer settings held to 0 to 1 by NEON's max and min, and tested above 0 by their bits: a VFP compare waits for
/// its flags (vmrs), which drains the A9's FPU, a dozen times a buffer here. The same results, never NaN.
[[gnu::always_inline]] inline float clamp01(float x) {
	if (__builtin_constant_p(x)) {
		return std::clamp(x, 0.f, 1.f); // folded
	}
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(0.f)), vdup_n_f32(1.f)), 0);
}
[[gnu::always_inline]] inline bool above0(float x) {
	return std::bit_cast<int32_t>(x) > 0;
}

// ---- The waveforms (light.rs laws) ----
// The triangle: CA-72's Q2/Q1 source curve (light.rs triangle_source) as three straight lines, its two round knees
// corners fitted to give every octave of its harmonics the level the curve does (within half a dB)
constexpr double kTriSlope = -3.45312; ///< Its fall, a cycle
constexpr double kKneeAt = 0.420898, kKneeBend = 0.491842;
constexpr double kCornerAt = 0.493841, kCornerBend = 6.391184;
constexpr float kTrianglePeak = 0.89530206f;
constexpr double kSharkTri = 0.82817548; ///< The shark tooth: the triangle and sawtooth through R030 / R031
constexpr double kSharkSaw = 0.17182452;
constexpr float kSharkPeak = static_cast<float>(kSharkTri) * kTrianglePeak + static_cast<float>(kSharkSaw);
// The rectangles' duty cycles and levels against the sawtooth (Factory pulse profile)
constexpr double kDuty[3] = {0.48447033, 0.30409349, 0.18917401};
constexpr double kRectLevel[3] = {1.056762, 1.056852, 1.056932};
constexpr float kOsc3Level = 0.914f; ///< Its sawtooth through the reverse sawtooth's stage
// Each waveform's source resistance, ohm (TRIANGLE, SHARK, SAW, rectangles), and the sawtooth's channel at VOLUME 10
constexpr float kSourceOhms[4] = {687.f, 8461.594f, 2246.f, 3500.f};
constexpr float kChannelNorm = 2.617066624e-05f;

/// A waveform as straight lines: edge 0 is the cycle's start, and from each edge on, value = at0 + slope x phase
struct Shape {
	struct Edge {
		uint32_t at;   ///< Its phase
		int32_t jump;  ///< The step there, 1 = 2^28
		int32_t bend;  ///< The slope's change there, a cycle
		int32_t at0;   ///< The line from here on, its value at phase 0
		int32_t slope; ///< and its slope, a cycle
	};
	Edge edge[3];
	int32_t edges;
	int32_t mod; ///< Its place in the modulation's laws
	float peak;  ///< The modulation takes it as swinging -1 to 1
};

/// Up to three lines from their starts, steps and bends, with no DC (as after the coupling)
constexpr Shape makeShape(double slope, int32_t edges, double at1, double jump1, double bend1, double at2, double bend2,
                          int32_t mod, float peak) {
	const double at[4] = {0., (edges > 1) ? at1 : 1., (edges > 2) ? at2 : 1., 1.};
	const double jump[3] = {0., jump1, 0.}, bend[3] = {0., bend1, bend2};
	double from[3]{}, slopes[3]{}, value = 0., mean = 0.;
	for (int32_t i = 0; i < edges; i++) {
		value += jump[i];
		slope += bend[i];
		from[i] = value - slope * at[i];
		slopes[i] = slope;
		const double width = at[i + 1] - at[i];
		mean += (value + 0.5 * slope * width) * width;
		value += slope * width;
	}
	auto fix = [](double x) { return static_cast<int32_t>(x * 268435456. + ((x < 0.) ? -0.5 : 0.5)); };
	Shape s{};
	for (int32_t i = 0; i < 3; i++) {
		s.edge[i] = {UINT32_MAX, 0, 0, 0, 0};
		if (i < edges) {
			// The cycle starts back at 0 from where it ended
			s.edge[i] = {static_cast<uint32_t>(at[i] * 4294967296.), fix((i == 0) ? -value : jump[i]),
			             fix((i == 0) ? slopes[0] - slope : bend[i]), fix(from[i] - mean), fix(slopes[i])};
		}
	}
	s.edges = edges;
	s.mod = mod;
	s.peak = peak;
	return s;
}
constexpr Shape rectangle(int32_t i) {
	return makeShape(0., 2, kDuty[i], -2. * kRectLevel[i], 0., 0., 0., 3, static_cast<float>(kRectLevel[0]));
}
/// By Wave, then oscillator 3's reverse sawtooth in place of its shark tooth
constexpr Shape kShapes[7] = {
    makeShape(kTriSlope, 3, kKneeAt, 0., kKneeBend, kCornerAt, kCornerBend, 0, kTrianglePeak),
    makeShape(kSharkTri* kTriSlope - 2. * kSharkSaw, 3, kKneeAt, 0., kSharkTri* kKneeBend, kCornerAt,
              kSharkTri* kCornerBend, 0, kSharkPeak),
    makeShape(-2., 1, 0., 0., 0., 0., 0., 2, 1.f),
    rectangle(0),
    rectangle(1),
    rectangle(2),
    makeShape(2., 1, 0., 0., 0., 0., 0., 1, 1.f),
};
[[gnu::always_inline]] inline const Shape& shapeFor(uint8_t wave, bool third) {
	return kShapes[(third && wave == static_cast<uint8_t>(Wave::SHARK)) ? 6 : wave];
}

// ---- The noise (Paul Kellet's pink, CA-72's levels and bands, moved to 44.1 kHz) ----
constexpr float kWhiteScale = 0.95851448f;
constexpr float kPinkPoles[3] = {0.99744244f, 0.95979453f, 0.54235738f};
constexpr float kPinkGains[3] = {0.10779396f, 0.32220488f, 1.12036372f};
constexpr float kRed[2] = {0.99455903f, 0.05440972f};
constexpr float kWhiteHp = 0.99148788f, kWhiteLp = 0.75943346f;
constexpr float kPinkHp = 0.99431717f, kPinkLp = 0.60390178f;
constexpr float kWhite = 0.600f, kPink = 0.440f;

// ---- The modulation (light.rs laws: the wheel fully forward) ----
// Oscillator 3's swing (-1 to 1) as semitones, and its centre, by waveform: triangle, reverse sawtooth, sawtooth,
// rectangle (one sided)
constexpr float kModSwing[4] = {-8.93f, -8.85f, -8.81f, -9.32f};
constexpr float kModCentre[4] = {0.f, -1.47f, -0.69f, 8.54f};
constexpr float kFilterPerSemitone = 0.2632f;
constexpr float kNoiseSemisRms = 2.80f, kNoiseOctavesRms = 0.679f;
constexpr float kPinkRms = 0.425f, kRedRms = 2.163f; ///< The noise the modulation takes, white or pink selected

// The coupling after the filter and the VCA's (13 Hz), as a TPT one pole's 2g, and what's left of a buffer's worth of
// it
constexpr double kCouplingG = 0.00092523648;
constexpr int32_t kCoupling = static_cast<int32_t>(2. * kCouplingG * 4294967296.);
constexpr int32_t kCouplingFade = static_cast<int32_t>(2. * kCouplingG * kCouplingG * 4294967296.);

/// Oscillator 3 below 25 Hz moves what it modulates every 16 samples, above that every sample
constexpr uint32_t kSlowIncrement = static_cast<uint32_t>(25. / 44100. * 4294967296.);
constexpr int32_t kSlowRun = 16;

/// 2^x, near enough for pitch (within about 2e-7 relatively), for -60 < x < 60, without a library call. The integer
/// part by a convert (an add-and-subtract trick would be folded away under -ffast-math).
inline float fastExp2(float x) {
	const int32_t i = static_cast<int32_t>(x + 64.f) - 64;
	const float f = x - static_cast<float>(i);
	const float p =
	    1.f
	    + f
	          * (0.69314718f
	             + f * (0.2402265f + f * (0.05550411f + f * (0.009618129f + f * (0.001333355f + f * 0.000154035f)))));
	union {
		float f;
		int32_t i;
	} u{p};
	u.i += i << 23;
	return u.f;
}

using namespace deluge::dsp::fast;

/// a x b, b being 1 = 2^28
[[gnu::always_inline]] inline int32_t scale(int32_t a, int32_t b) {
	return multiply_32x32_rshift32_rounded(a, b) << 4;
}
/// One step of the generator
[[gnu::always_inline]] inline uint32_t nextRandom(uint32_t& seed) {
	seed = seed * 196314165u + 907633515u;
	return seed;
}

/// An oscillator over a buffer
struct Run {
	const Shape* shape;
	uint32_t phase; ///< Before the buffer's first sample
	uint32_t inc;
	int32_t from, to; ///< Its gain
};
/// A straight line across a buffer. Its whole numbers wrap round, and so do the steps that bring it back.
struct Line {
	int32_t at, step;
	int64_t area = 0; ///< What the whole wave comes to over the buffer, for the coupling
};
/// An oscillator over this (a period of 8 samples) comes to nothing over a buffer
constexpr uint32_t kNoArea = 1u << 29;
/// The sum of at, at + step.. over n samples
[[gnu::always_inline]] inline int64_t areaOf(int32_t at, int32_t step, int32_t n) {
	return static_cast<int64_t>(at) * n + static_cast<int64_t>(step) * ((n * (n - 1)) >> 1);
}

[[gnu::always_inline]] inline int32_t valueAt(const Shape& shape, uint32_t phase, int32_t& slope) {
	const Shape::Edge& e = shape.edge[static_cast<int32_t>(phase >= shape.edge[1].at) + (phase >= shape.edge[2].at)];
	slope = e.slope;
	return e.at0 + (multiply_32x32_rshift32(e.slope, static_cast<int32_t>(phase >> 1)) << 1);
}

/// Adds an oscillator's line, as it stands at the first sample
[[gnu::always_inline]] inline void addLine(Line& line, const Run& r, int32_t n) {
	int32_t slope;
	const int32_t value = valueAt(*r.shape, r.phase + r.inc, slope);
	const int32_t at = scale(value, r.from);
	int32_t step = multiply_32x32_rshift32_rounded(scale(slope, r.to), static_cast<int32_t>(r.inc));
	if (r.from != r.to) {
		step += rampStep(at, scale(value, r.to), n);
	}
	line.at += at;
	line.step += step;
	if (r.inc < kNoArea) [[likely]] {
		line.area += areaOf(at, step, n);
	}
}

/// Whether any of an oscillator's edges falls near enough the buffer to touch it: two samples either side
[[gnu::always_inline]] inline bool hasEdges(const Run& r, int32_t n) {
	const uint64_t span = static_cast<uint64_t>(r.inc) * static_cast<uint32_t>(n + 3);
	const uint32_t reach = ((span >> 32) != 0) ? UINT32_MAX : static_cast<uint32_t>(span);
	const uint32_t before = r.phase - r.inc;
	bool any = ~before < reach;
	if (r.shape->edges > 1) {
		any |= ~(before - r.shape->edge[1].at) < reach;
		any |= (r.shape->edges > 2) & (~(before - r.shape->edge[2].at) < reach);
	}
	return any;
}

/// Adds a line to the samples from k on
void addTail(int32_t* wave, int32_t k, int32_t n, int32_t at, int32_t step) {
	int32x4_t x = vmlaq_n_s32(vdupq_n_s32(at), int32x4_t{0, 1, 2, 3}, step);
	const int32x4_t by = vdupq_n_s32(step * 4);
	for (; k + 4 <= n; k += 4) {
		vst1q_s32(wave + k, vaddq_s32(vld1q_s32(wave + k), x));
		x = vaddq_s32(x, by);
	}
	for (; k < n; k++) {
		vst1q_lane_s32(wave + k, vaddq_s32(vld1q_dup_s32(wave + k), x), 0);
		x = vextq_s32(x, x, 1);
	}
}

/// A bend's band-limiting (the 2-point polyBLAMP): what the sample after it and the one before gain. f: how far past it
/// the sample after is (one sample = 2^30); bend: the slope's change, a sample.
struct Blamp {
	int32_t before, after;
};
[[gnu::always_inline]] inline Blamp blampOf(int32_t f, int32_t bend) {
	auto cube = [](int32_t x) {
		const int32_t x2 = multiply_32x32_rshift32(x, x) << 2;
		return multiply_32x32_rshift32(x2, x) << 2; // 1 = 2^30
	};
	const int32_t sixth = multiply_32x32_rshift32(bend, 715827883); // 2^32 / 6
	return {multiply_32x32_rshift32(cube(f), sixth) << 2, multiply_32x32_rshift32(cube((1 << 30) - f), sixth) << 2};
}

/// Works an oscillator's edges into a wave that has its line as at the first sample, and into the wave's area
void addEdges(int32_t* wave, int32_t n, const Run& r, int64_t& area) {
	const uint32_t shift = __builtin_clz(r.inc);
	const uint32_t recip = static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(r.inc << shift));
	const uint32_t before = r.phase - r.inc;
	for (int32_t i = 0; i < r.shape->edges; i++) {
		const Shape::Edge& e = r.shape->edge[i];
		const int32_t jump = scale(e.jump, r.to);
		const int32_t bend = multiply_32x32_rshift32_rounded(scale(e.bend, r.to), static_cast<int32_t>(r.inc));
		dco::forEachWrap(before - e.at, r.inc, recip, shift, n, [&](int32_t k, int32_t f) {
			if (k > 0 && k < n) {
				const int32_t at = jump + (multiply_32x32_rshift32(bend, f) << 2);
				addTail(wave, k, n, at, bend);
				if (r.inc < kNoArea) [[likely]] {
					area += areaOf(at, bend, n - k);
				}
			}
			if (jump != 0) {
				dco::addStep(wave, n, k, f, jump >> 1);
			}
			if (bend != 0) {
				const Blamp b = blampOf(f, bend);
				if (k >= 0 && k < n) {
					wave[k] += b.after;
				}
				if (k > 0 && k <= n) {
					wave[k - 1] += b.before;
				}
			}
		});
	}
}

void fillLine(int32_t* wave, int32_t n, Line line) {
	int32x4_t x = vmlaq_n_s32(vdupq_n_s32(line.at), int32x4_t{0, 1, 2, 3}, line.step);
	const int32x4_t by = vdupq_n_s32(line.step * 4);
	for (int32_t i = 0; i < n; i += 4) { // (a wave has room for a whole four)
		vst1q_s32(wave + i, x);
		x = vaddq_s32(x, by);
	}
}

/// Adds n samples to out at an amplitude: a line, or a wave plus that line
template <bool kWave>
void emit(int32_t* out, int32_t n, const int32_t* wave, Line line, int32_t amplitude, int32_t amplitudeIncrement) {
	const int32x4_t lanes = {0, 1, 2, 3};
	int32x4_t x = vmlaq_n_s32(vdupq_n_s32(line.at), lanes, line.step);
	int32x4_t a = vmlaq_n_s32(vdupq_n_s32(amplitude + amplitudeIncrement), lanes, amplitudeIncrement);
	const int32x4_t dx = vdupq_n_s32(line.step * 4), da = vdupq_n_s32(amplitudeIncrement * 4);
	auto four = [&](int32_t i) __attribute__((always_inline)) {
		int32x4_t y = x;
		if constexpr (kWave) {
			y = vaddq_s32(y, vld1q_s32(wave + i));
		}
		y = vqshlq_n_s32(vqrdmulhq_s32(y, a), 3);
		x = vaddq_s32(x, dx);
		a = vaddq_s32(a, da);
		return y;
	};
	int32_t i = 0;
	for (; i + 8 <= n; i += 8) {
		const int32x4_t p = four(i);
		const int32x4_t q = four(i + 4);
		const int32x4_t outP = vld1q_s32(out + i);
		const int32x4_t outQ = vld1q_s32(out + i + 4);
		vst1q_s32(out + i, vqaddq_s32(outP, p));
		vst1q_s32(out + i + 4, vqaddq_s32(outQ, q));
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
}

constexpr int32_t kChunk = 64;
struct alignas(16) Scratch {
	int32_t wave[kChunk + 4];
	int32_t osc3Before[4]; ///< (its last: the sample before osc3's first)
	int32_t osc3[kChunk + 4];
	float noise[kChunk + 4]; ///< The noise the modulation reads
	uint32_t inc1[kChunk + 4], inc2[kChunk + 4], phase[kChunk + 4];
};

/// Adds the noise: white in its band, or pink in its. The modulation takes pink (white selected) or red (pink).
void addNoise(Voice& v, Scratch& sc, int32_t n, bool modulating) {
	const bool pink = v.switches.pink != 0;
	alignas(16) int32_t noise[kChunk + 4];
	int64_t area = 0;
	if (pink || modulating) {
		// CA-72's three poles, one sample after another
		constexpr auto part = [](float gain) { return static_cast<uint32_t>(gain * kWhiteScale * 2048.f + 0.5f); };
		constexpr auto loss = [](float pole) { return static_cast<uint32_t>((1.f - pole) * 65536.f + 0.5f); };
		constexpr uint32_t kLowPass = static_cast<uint32_t>((1.f - kPinkLp) * 65536.f + 0.5f);
		constexpr uint32_t kLowPassWhite = static_cast<uint32_t>((1.f - kWhiteLp) * 65536.f + 0.5f);
		auto poles = [&](auto pinkHeard, auto read) __attribute__((always_inline)) {
			constexpr bool pink = decltype(pinkHeard)::value; // (the modulation's own poles only while it reads them)
			uint32_t seed = v.seed;
			int32_t pk0 = v.pink[0], pk1 = v.pink[1], pk2 = v.pink[2], red = v.red, band = v.band;
			for (int32_t i = 0; i < n; i++) {
				const auto w = static_cast<int32_t>(nextRandom(seed)); // 1 = 2^31; the poles 1 = 2^26
				pk0 = addMulLow(pk0 - mulLow(pk0, loss(kPinkPoles[0])), w, part(kPinkGains[0]));
				pk1 = addMulLow(pk1 - mulLow(pk1, loss(kPinkPoles[1])), w, part(kPinkGains[1]));
				pk2 = addMulLow(pk2 - mulLow(pk2, loss(kPinkPoles[2])), w, part(kPinkGains[2]));
				const int32_t p = (addMulLow(pk0 + pk1, w, part(0.1848f)) + pk2) >> 2;
				if constexpr (pink && decltype(read)::value) {
					red =
					    addMulLow(red - mulLow(red, loss(kRed[0])), p, static_cast<uint32_t>(kRed[1] * 65536.f + 0.5f));
				}
				const int32_t source = pink ? p : mulLow(w, part(1.f));
				// band += (source - band) x a, counted from the source as a is over a half
				band = addMulLow(source, band - source, pink ? kLowPass : kLowPassWhite);
				noise[i] = band << 4; // 1 = 2^30, as below
				area += noise[i];
				if constexpr (decltype(read)::value) {
					sc.noise[i] = static_cast<float>(pink ? red : p) * (1.f / 67108864.f);
				}
			}
			v.seed = seed;
			v.pink[0] = pk0, v.pink[1] = pk1, v.pink[2] = pk2;
			v.red = red;
			v.band = band;
		};
		if (!pink) {
			poles(std::false_type{}, std::true_type{});
		}
		else if (modulating) {
			poles(std::true_type{}, std::true_type{});
		}
		else {
			poles(std::true_type{}, std::false_type{});
		}
	}
	else {
		// White's one pole as its first four taps, four samples at a time
		constexpr uint32_t kA = 196314165u, kC = 907633515u;
		constexpr uint32_t kA2 = kA * kA, kC2 = kA * kC + kC;
		constexpr uint32_t kA4 = kA2 * kA2, kC4 = kA2 * kC2 + kC2; // four steps of the generator at once
		constexpr float kB = 1.f - kWhiteLp;
		constexpr auto tap = [](float x) { return static_cast<int16_t>(x * kWhiteLp * kWhiteScale * 16384.f + 0.5f); };
		const uint32x4_t mul = vdupq_n_u32(kA4), add = vdupq_n_u32(kC4);
		uint32x4_t seeds = vld1q_u32(v.white);
		int32x4_t last = vld1q_s32(v.tail);
		int64x2_t sum = vdupq_n_s64(0);
		for (int32_t i = 0; i < n; i += 4) {
			const int32x4_t w = vreinterpretq_s32_u32(seeds);
			seeds = vmlaq_u32(add, seeds, mul);
			auto times = [](int32x4_t x, int16_t by) __attribute__((always_inline)) {
				return vqdmulhq_n_s32(x, static_cast<int32_t>(by) << 16);
			};
			int32x4_t x = times(w, tap(1.f));
			x = vaddq_s32(x, times(vextq_s32(last, w, 3), tap(kB)));
			x = vaddq_s32(x, times(vextq_s32(last, w, 2), tap(kB * kB)));
			x = vaddq_s32(x, times(vextq_s32(last, w, 1), tap(kB * kB * kB / (1.f - kB))));
			vst1q_s32(noise + i, x);
			sum = vpadalq_s32(sum, x);
			last = w;
		}
		area = vgetq_lane_s64(sum, 0) + vgetq_lane_s64(sum, 1);
		vst1q_u32(v.white, seeds);
		vst1q_s32(v.tail, last);
	}
	// Its high pass (60 Hz, or 40): what it takes off, a straight line to where this buffer's mean brings it
	const float t = static_cast<float>(n) * (1.f - (pink ? kPinkHp : kWhiteHp));
	const float share = t * (1.f - t * (0.5f - t * 0.1666667f)); // 1 - e^-t, near enough
	const int32_t from = v.noiseLow;
	const auto mean = static_cast<int32_t>((area * kPerSample[n]) >> 31);
	v.noiseLow += multiply_32x32_rshift32(mean - from, static_cast<int32_t>(share * k2p31)) << 1;
	const int32_t dLow = rampStep(from, v.noiseLow, n), dGain = rampStep(v.gain[3], v.target[3], n);
	const int32x4_t lanes = {1, 2, 3, 4};
	int32x4_t low = vmlaq_n_s32(vdupq_n_s32(from), lanes, dLow);
	int32x4_t gain = vmlaq_n_s32(vdupq_n_s32(v.gain[3]), lanes, dGain);
	for (int32_t i = 0; i < n; i += 4) {
		const int32x4_t x = vsubq_s32(vld1q_s32(noise + i), low);
		vst1q_s32(sc.wave + i, vaddq_s32(vld1q_s32(sc.wave + i), vshlq_n_s32(vqrdmulhq_s32(x, gain), 1)));
		low = vaddq_s32(low, vdupq_n_s32(dLow * 4));
		gain = vaddq_s32(gain, vdupq_n_s32(dGain * 4));
	}
}

/// The band-limiting of a step at sample k (0 to n + 1), f past it, onto the samples there are. One yet to come (from
/// n on) reaches back only; one that has come leaves what's past the end for the next buffer.
void addStepOpen(int32_t* wave, int32_t (&spill)[2], int32_t n, int32_t k, int32_t f, int32_t half, bool bent) {
	if (bent) {
		// Its two nearest samples alone: with the pitch far off its own, the top octave keeps the level it had
		auto square = [](int32_t x) { return multiply_32x32_rshift32(x, x) << 2; };
		if (k < n) {
			wave[k] -= multiply_32x32_rshift32(square((1 << 30) - f), half) << 2;
		}
		if (k > 0 && k <= n) {
			wave[k - 1] += multiply_32x32_rshift32(square(f), half) << 2;
		}
		return;
	}
	int32_t around[5]{};
	dco::addStep(around, 5, 2, f, half);
	for (int32_t j = 0; j < 4; j++) {
		const int32_t i = k - 2 + j;
		if (i >= 0 && i < n) {
			wave[i] += around[j];
		}
		else if (i >= n && k < n && i < n + 2) {
			spill[i - n] += around[j];
		}
	}
}
void addBlampOpen(int32_t* wave, int32_t n, int32_t k, int32_t f, int32_t bend) {
	const Blamp b = blampOf(f, bend);
	if (k < n) {
		wave[k] += b.after;
	}
	if (k > 0 && k <= n) {
		wave[k - 1] += b.before;
	}
}

/// How far past an edge, a sample being 2^30
[[gnu::always_inline]] inline int32_t past(uint32_t since, uint32_t inc) {
	return static_cast<int32_t>(std::min(static_cast<float>(since) / static_cast<float>(inc), 0.99999994f)
	                            * 1073741824.f);
}

/// An oscillator whose increment moves every sample, its edges' part of the work
struct Bent {
	const Shape& shape;
	int32_t* wave;
	int32_t n;
	int32_t gain;
	int32_t (&spill)[2];
	uint32_t low, high; ///< (near enough its own pitch: from low, high wide)
};
/// Edge e, that far before sample k at that increment
[[gnu::noinline]] void bentEdge(const Bent& b, int32_t k, int32_t e, uint32_t since, uint32_t inc) {
	const int32_t f = past(since, inc);
	const int32_t jump = scale(b.shape.edge[e].jump, b.gain);
	const int32_t bend = multiply_32x32_rshift32(scale(b.shape.edge[e].bend, b.gain), static_cast<int32_t>(inc));
	if (jump != 0) {
		addStepOpen(b.wave, b.spill, b.n, k, f, jump >> 1, inc - b.low > b.high);
	}
	if (bend != 0) {
		addBlampOpen(b.wave, b.n, k, f, bend);
	}
}
template <int32_t kEdges>
[[gnu::always_inline]] inline void bentCheck(const Bent& b, int32_t k, uint32_t phase, uint32_t inc, uint32_t at1,
                                             uint32_t at2) {
	if (phase < inc) [[unlikely]] {
		bentEdge(b, k, 0, phase, inc);
	}
	if (kEdges > 1 && phase - at1 < inc) [[unlikely]] {
		bentEdge(b, k, 1, phase - at1, inc);
	}
	if (kEdges > 2 && phase - at2 < inc) [[unlikely]] {
		bentEdge(b, k, 2, phase - at2, inc);
	}
}
/// The phases for n samples, and the edges. Back comes the last phase. Two samples past the end, at the last one's
/// pitch, are for the edges that reach back.
template <int32_t kEdges>
[[gnu::noinline]] uint32_t bentPhases(const Bent& b, uint32_t* phases, uint32_t phase, const uint32_t* incs) {
	const uint32_t at1 = b.shape.edge[1].at, at2 = b.shape.edge[2].at;
	const int32_t n = b.n;
	uint32_t inc = 0;
	for (int32_t i = 0; i < n; i++) {
		inc = incs[i];
		phase += inc;
		phases[i] = phase;
		bentCheck<kEdges>(b, i, phase, inc, at1, at2);
	}
	bentCheck<kEdges>(b, n, phase + inc, inc, at1, at2);
	bentCheck<kEdges>(b, n + 1, phase + inc * 2, inc, at1, at2);
	return phase;
}
/// The same, started again wherever another oscillator (its increments and phase given) starts its cycle
template <int32_t kEdges>
[[gnu::noinline]] uint32_t syncedPhases(const Bent& b, uint32_t* phases, uint32_t phase, const uint32_t* incs,
                                        const uint32_t* leads, uint32_t leadPhase) {
	const uint32_t at1 = b.shape.edge[1].at, at2 = b.shape.edge[2].at;
	const int32_t n = b.n;
	uint32_t last = phase, inc = 0, lead = 0;
	for (int32_t i = 0; i < n + 2; i++) {
		if (i < n) [[likely]] {
			inc = incs[i];
			lead = leads[i];
		}
		phase += inc;
		leadPhase += lead;
		if (leadPhase >= lead) [[likely]] {
			bentCheck<kEdges>(b, i, phase, inc, at1, at2);
		}
		else if (i <= n) {
			// Part way through a sample, the step band-limited over the samples either side
			const float after = static_cast<float>(leadPhase) / static_cast<float>(lead);
			const auto fresh = static_cast<uint32_t>(after * static_cast<float>(inc));
			int32_t slope;
			const int32_t step = valueAt(b.shape, 0, slope) - valueAt(b.shape, phase - fresh, slope);
			const float half = static_cast<float>(scale(step, b.gain)) * 0.5f;
			phase = fresh;
			if (i < n) {
				b.wave[i] -= static_cast<int32_t>(half * (1.f - after) * (1.f - after));
			}
			if (i > 0) {
				b.wave[i - 1] += static_cast<int32_t>(half * after * after);
			}
		}
		if (i < n) [[likely]] {
			phases[i] = phase;
			last = phase;
		}
	}
	return last;
}

/// Oscillators 1 and 2 with an increment for every sample, oscillator 2 synced to 1's increments and phase if given
void addModulated(Scratch& sc, int32_t* wave, int32_t n, const Shape& shape, uint32_t& phase, const uint32_t* incs,
                  uint32_t base, int32_t from, int32_t to, int32_t (&spill)[2], const uint32_t* leads,
                  uint32_t leadPhase) {
	wave[0] += spill[0];
	wave[1] += spill[1];
	spill[0] = spill[1] = 0;
	const Bent b{shape, wave, n, to, spill, base - base / 4, base / 2};
	const int32_t edges = shape.edges;
	auto phases = [&](auto edgesHere) {
		constexpr int32_t kEdges = decltype(edgesHere)::value;
		phase = (leads == nullptr) ? bentPhases<kEdges>(b, sc.phase, phase, incs)
		                           : syncedPhases<kEdges>(b, sc.phase, phase, incs, leads, leadPhase);
	};
	(edges == 1)   ? phases(std::integral_constant<int32_t, 1>{})
	: (edges == 2) ? phases(std::integral_constant<int32_t, 2>{})
	               : phases(std::integral_constant<int32_t, 3>{});

	// The lines, with the gain in them, and its ramp if it has one after
	auto along = [](uint32x4_t p) __attribute__((always_inline)) { return vreinterpretq_s32_u32(vshrq_n_u32(p, 1)); };
	auto lines = [&](int32_t gain, auto last) __attribute__((always_inline)) {
		// (the slopes run to 32: a quarter of them, the sum brought back up)
		auto quarter = [&](int32_t x) { return vdupq_n_s32(multiply_32x32_rshift32_rounded(x, gain) << 2); };
		const int32x4_t start = quarter(shape.edge[0].at0), slope = quarter(shape.edge[0].slope);
		const uint32x4_t from1 = vdupq_n_u32(shape.edge[1].at), from2 = vdupq_n_u32(shape.edge[2].at);
		const int32x4_t jump1 = quarter(shape.edge[1].jump);
		const int32x4_t bend1 = quarter(shape.edge[1].bend), bend2 = quarter(shape.edge[2].bend);
		for (int32_t i = 0; i < n; i += 4) {
			const uint32x4_t p = vld1q_u32(sc.phase + i);
			int32x4_t x = vaddq_s32(start, vqrdmulhq_s32(along(p), slope));
			if (edges == 2) {
				x = vaddq_s32(x, vandq_s32(jump1, vreinterpretq_s32_u32(vcgeq_u32(p, from1))));
			}
			else if (edges == 3) {
				x = vaddq_s32(x, vqrdmulhq_s32(along(vqsubq_u32(p, from1)), bend1));
				x = vaddq_s32(x, vqrdmulhq_s32(along(vqsubq_u32(p, from2)), bend2));
			}
			vst1q_s32(wave + i, vaddq_s32(vld1q_s32(wave + i), last(vshlq_n_s32(x, 2))));
		}
	};
	if (from == to) [[likely]] {
		lines(to, [](int32x4_t x) __attribute__((always_inline)) { return x; });
		return;
	}
	const int32_t dg = rampStep(from, to, n);
	int32x4_t g = vmlaq_n_s32(vdupq_n_s32(from), int32x4_t{1, 2, 3, 4}, dg);
	const int32x4_t dG = vdupq_n_s32(dg * 4);
	lines(static_cast<int32_t>(kOne), [&](int32x4_t x) __attribute__((always_inline)) {
		x = vshlq_n_s32(vqrdmulhq_s32(x, g), 3);
		g = vaddq_s32(g, dG);
		return x;
	});
}

/// voice.rs's VOLUME_TRACK: the knob's wiper as a fraction of its track
[[gnu::always_inline]] inline float volumeTrack(float v) {
	static constexpr float kAt[6] = {0.f, 0.2f, 0.4f, 0.6f, 0.8f, 1.f};
	static constexpr float kTrack[6] = {0.f, 0.1548f, 0.3777f, 0.6226f, 0.8453f, 1.f};
	v = clamp01(v);
	const int32_t i = std::min<int32_t>(static_cast<int32_t>(v * 5.f), 4);
	return kTrack[i] + (kTrack[i + 1] - kTrack[i]) * (v - kAt[i]) * 5.f;
}

/// A loaded 25K pot's wiper through `series` ohm to the bus, `source` ohm behind it (light.rs channel)
[[gnu::always_inline]] inline float law(float p, float source, float series) {
	p = clamp01(p);
	const float up = source + 25e3f * (1.f - p);
	const float down = __builtin_constant_p(p) ? std::max(25e3f * p, 1e-3f)
	                                           : vget_lane_f32(vmax_f32(vdup_n_f32(25e3f * p), vdup_n_f32(1e-3f)), 0);
	return (down / (up + down)) / (up * down / (up + down) + series);
}

} // namespace

float channel(float volume, Wave wave) {
	if (!above0(volume)) {
		return 0.f;
	}
	static constexpr int32_t kSource[6] = {0, 1, 2, 3, 3, 3};
	return law(volumeTrack(volume), kSourceOhms[kSource[std::min<int32_t>(static_cast<int32_t>(wave), 5)]], 33e3f)
	       * (1.f / kChannelNorm);
}

float noiseChannel(float volume, bool pink) {
	if (!above0(volume)) {
		return 0.f;
	}
	const float ohms = pink ? 26.2e3f : 700.f;
	return law(volumeTrack(volume), ohms, 11e3f) / law(1.f, ohms, 11e3f) * (pink ? kPink : kWhite);
}

float osc2Semis(float x) {
	x = clamp01(x);
	return (-855.506f + x * (1753.088f + x * (-94.505f + x * 19.578f)) + 0.141f) * 0.01f;
}

float osc3Semis(float x) {
	x = clamp01(x);
	return (-862.370f + x * (1806.991f + x * (-206.463f + x * 83.185f)) + 0.092125f) * 0.01f;
}

float osc3FreeSemis(float x) {
	x = clamp01(x);
	const float q = -3797.431f + x * (9228.8f + x * (-4699.331f + x * (3541.6f + x * (-1559.71f + x * 402.07f))));
	// At 8', oscillator 3 rests as key 55.479 would play it
	return (55.479f - 69.f) + (q + 0.0809375f) * 0.01f;
}

float rangeSemis(Range range) {
	static constexpr float kSemis[6] = {-6.74f * 12.f, -24.f, -12.f, 0.f, 12.f, 24.f};
	return kSemis[std::min<int32_t>(static_cast<int32_t>(range), 5)];
}

float wheelDepth(float wheel) {
	const float w = clamp01(wheel);
	return w * (0.828f + w * (0.584f + w * -0.412f));
}

void trigger(Voice& v, float slop, uint32_t seed) {
	auto rnd = [&]() {
		seed ^= seed << 13;
		seed ^= seed >> 17;
		seed ^= seed << 5;
		return static_cast<float>(static_cast<int32_t>(seed)) * (1.f / k2p31);
	};
	slop = std::clamp(slop, 0.f, 1.f);
	constexpr float kSemitone = 0.057762265f * k2p31; // a small bend as a share of the pitch
	// Three buffers' worth of CA-72's step at once, as the oscillators take turns
	v.wander = static_cast<int32_t>(0.0042f * 1.7320508f * kSemitone * slop);
	for (auto& o : v.osc) {
		// Each oscillator a little off its key (sigma about 6 cents at full slop), and its wander somewhere in its
		// range; the oscillators free run, so each note starts them anywhere in their cycles
		o.detune = (rnd() + rnd() + rnd()) * 0.06f * slop;
		o.drift = static_cast<int32_t>((rnd() + rnd()) * 0.03f * slop * kSemitone);
		o.phase = seed;
		(void)rnd();
	}
	v.seed = seed | 1u;
	for (uint32_t& s : v.white) {
		(void)rnd();
		s = seed;
	}
	v.set = false;
}

void configure(Voice& v, const int32_t* raw, const uint8_t* switches) {
	// Most buffers nothing has moved
	static_assert(sizeof(Switches) == 13 && NUM_KNOBS == 10);
	const auto* was = reinterpret_cast<const uint8_t*>(&v.switches);
	const uint8x8_t switched =
	    vorr_u8(veor_u8(vld1_u8(was), vld1_u8(switches)), veor_u8(vld1_u8(was + 5), vld1_u8(switches + 5)));
	const int32_t* const old = v.raw.data();
	const int32x4_t turned = vorrq_s32(
	    vorrq_s32(veorq_s32(vld1q_s32(old), vld1q_s32(raw)), veorq_s32(vld1q_s32(old + 4), vld1q_s32(raw + 4))),
	    veorq_s32(vld1q_s32(old + 6), vld1q_s32(raw + 6)));
	const uint32x2_t any = vorr_u32(vreinterpret_u32_u8(switched),
	                                vreinterpret_u32_s32(vorr_s32(vget_low_s32(turned), vget_high_s32(turned))));
	if (v.set && vget_lane_u64(vreinterpret_u64_u32(any), 0) == 0) [[likely]] {
		return;
	}
	const bool all = !v.set || vget_lane_u64(vreinterpret_u64_u8(switched), 0) != 0;
	if (all) {
		std::copy_n(switches, sizeof(Switches), reinterpret_cast<uint8_t*>(&v.switches));
		for (auto& w : v.switches.wave) {
			w = std::min<uint8_t>(w, static_cast<uint8_t>(Wave::NUM) - 1);
		}
		for (auto& r : v.switches.range) {
			r = std::min<uint8_t>(r, static_cast<uint8_t>(Range::NUM) - 1);
		}
	}
	const Switches& sw = v.switches;
	auto changed = [&](Knob k) { return all || v.raw[k] != raw[k]; };
	// A raw param as the knob's 0 to 1, at the controls' full 8.8 resolution (DrumControls::toKnob())
	auto knob = [&](Knob k) {
		const int64_t range = (raw[k] < 0) ? 0x4000 : 0x3F00;
		const auto at =
		    0x4000 + static_cast<int32_t>((static_cast<int64_t>(raw[k]) * range + (int64_t{1} << 30)) >> 31);
		return static_cast<float>(std::clamp<int32_t>(at, 0, 0x7F00)) * (1.f / 0x7F00);
	};
	auto tune = [&](int32_t i, float semis) {
		const float octaves = (rangeSemis(static_cast<Range>(sw.range[i])) + semis + v.osc[i].detune) * (1.f / 12.f);
		v.osc[i].ratio = static_cast<uint32_t>(fastExp2(octaves) * kOne);
	};
	if (all) {
		tune(0, 0.f);
	}
	if (changed(OSC2_FREQ)) {
		tune(1, osc2Semis(knob(OSC2_FREQ)));
	}
	if (changed(OSC3_FREQ)) {
		tune(2, (sw.osc3Keys != 0) ? osc3Semis(knob(OSC3_FREQ)) : osc3FreeSemis(knob(OSC3_FREQ)));
	}
	// The mixer's rockers: a source switched off is silent whatever its volume (the oscillator still runs, so osc 3
	// keeps modulating)
	for (int32_t i = 0; i < 3; i++) {
		if (changed(static_cast<Knob>(MIX1 + i))) {
			const float g = channel(knob(static_cast<Knob>(MIX1 + i)), static_cast<Wave>(sw.wave[i]));
			v.target[i] =
			    ((sw.mixOff >> i) & 1) != 0 ? 0 : static_cast<int32_t>(g * ((i == 2) ? kOsc3Level * kOne : kOne));
		}
	}
	if (changed(NOISE)) {
		v.target[3] = (sw.mixOff & 8) != 0 ? 0 : static_cast<int32_t>(noiseChannel(knob(NOISE), sw.pink != 0) * kOne);
	}
	if (changed(MOD_MIX)) {
		v.mix = knob(MOD_MIX);
	}
	if (changed(MOD_AMOUNT)) {
		v.depth = wheelDepth(knob(MOD_AMOUNT));
	}
	if (changed(FM)) {
		v.fm = knob(FM);
	}
	v.plain =
	    v.target[3] == 0 && !(above0(v.depth) && (sw.oscMod | sw.filterMod) != 0) && !above0(v.fm) && sw.sync == 0;
	std::copy_n(raw, NUM_KNOBS, v.raw.data());
	v.set = true;
}

namespace {

/// An oscillator's increment from the key's, with its wander
[[gnu::always_inline]] inline uint32_t incrementFor(const Voice::Osc& o, uint32_t base) {
	const uint32_t ratio =
	    o.ratio + static_cast<uint32_t>(multiply_32x32_rshift32(static_cast<int32_t>(o.ratio >> 1), o.drift) << 2);
	const uint64_t inc = static_cast<uint64_t>(base) * ratio;
	const auto top = static_cast<uint32_t>(inc >> 32);
	if (top >= (kMaxIncrement >> 4)) [[unlikely]] {
		return kMaxIncrement;
	}
	return std::max((top << 4) | (static_cast<uint32_t>(inc) >> 28), kMinIncrement);
}

/// The coupling: what it takes off across this buffer, a straight line, from the buffer's area
[[gnu::always_inline]] inline Line couple(Voice& v, int64_t area, int32_t n) {
	const int32_t from = v.low;
	v.low += static_cast<int32_t>(((area - static_cast<int64_t>(from) * n) * (kCoupling - kCouplingFade * n)) >> 32);
	const int32_t step = rampStep(from, v.low, n);
	return {-from - step, -step};
}

/// Oscillators at one pitch through the buffer: lines and edges
[[gnu::always_inline]] inline void renderPlain(Voice& v, const uint32_t* inc, int32_t* out, int32_t n,
                                               int32_t amplitude, int32_t amplitudeIncrement) {
	Line line{0, 0};
	Run runs[3];
	int32_t edgy = 0;
	for (int32_t i = 0; i < 3; i++) {
		auto& o = v.osc[i];
		if ((v.gain[i] | v.target[i]) != 0) {
			const Run r{&shapeFor(v.switches.wave[i], i == 2), o.phase, inc[i], v.gain[i], v.target[i]};
			addLine(line, r, n);
			if (hasEdges(r, n)) {
				runs[edgy++] = r;
			}
			v.gain[i] = v.target[i];
		}
		o.phase += inc[i] * static_cast<uint32_t>(n);
	}
	if (edgy == 0) {
		const Line low = couple(v, line.area, n);
		emit<false>(out, n, nullptr, {line.at + low.at, line.step + low.step}, amplitude, amplitudeIncrement);
		return;
	}
	alignas(16) int32_t wave[kChunk + 4];
	fillLine(wave, n, line);
	for (int32_t i = 0; i < edgy; i++) {
		addEdges(wave, n, runs[i], line.area);
	}
	emit<true>(out, n, wave, couple(v, line.area, n), amplitude, amplitudeIncrement);
}

/// 2^x four at a time
[[gnu::always_inline]] inline float32x4_t exp2Four(float32x4_t x) {
	const int32x4_t i = vsubq_s32(vcvtq_s32_f32(vaddq_f32(x, vdupq_n_f32(64.f))), vdupq_n_s32(64));
	const float32x4_t f = vsubq_f32(x, vcvtq_f32_s32(i));
	float32x4_t p = vmlaq_f32(vdupq_n_f32(0.05550411f), f, vdupq_n_f32(0.009618129f));
	p = vmlaq_f32(vdupq_n_f32(0.2402265f), f, p);
	p = vmlaq_f32(vdupq_n_f32(0.69314718f), f, p);
	p = vmlaq_f32(vdupq_n_f32(1.f), f, p);
	return vreinterpretq_f32_s32(vaddq_s32(vreinterpretq_s32_f32(p), vshlq_n_s32(i, 23)));
}

/// Up to kChunk samples with the noise, the modulation, sync and 3 > 1 FM (a Bribe mod)
[[gnu::noinline]] void renderChunk(Voice& v, const uint32_t* baseInc, int32_t* out, int32_t n, int32_t amplitude,
                                   int32_t amplitudeIncrement, float* octaves) {
	const Switches& sw = v.switches;
	const bool modulating = above0(v.depth) && (sw.oscMod != 0 || octaves != nullptr);
	const bool fmOn = above0(v.fm);
	const bool modNoise = modulating && above0(v.mix);
	const bool noiseHeard = (v.gain[3] | v.target[3]) != 0;
	const bool synced = sw.sync != 0 && (v.gain[1] | v.target[1]) != 0;
	const Shape& shape3 = shapeFor(sw.wave[2], true);
	const float invPeak = 1.f / shape3.peak;
	const float swing = kModSwing[shape3.mod] * invPeak, centre = kModCentre[shape3.mod];
	const float depth = modulating ? v.depth : 0.f, mix = v.mix;
	const float fmIndex = v.fm * 2.f * invPeak;
	const bool slow = baseInc[2] < kSlowIncrement && !modNoise;
	uint32_t inc[3] = {baseInc[0], baseInc[1], baseInc[2]};

	if (slow && (modulating || fmOn)) {
		// Oscillator 3 as it is in the middle of these samples holds for them all
		int32_t slope;
		const float last3 =
		    static_cast<float>(valueAt(shape3, v.osc[2].phase + inc[2] * static_cast<uint32_t>(n >> 1), slope))
		    * (1.f / kOne);
		const float m = (1.f - mix) * (last3 * swing + centre);
		const float r = (sw.oscMod != 0) ? fastExp2(depth * m * (1.f / 12.f)) : 1.f;
		auto bent = [](uint32_t base, float by) {
			const float f = static_cast<float>(base) * by;
			return static_cast<uint32_t>(vget_lane_f32(
			    vmin_f32(vmax_f32(vdup_n_f32(f), vdup_n_f32(kMinIncrement)), vdup_n_f32(kMaxIncrement)), 0));
		};
		inc[0] = bent(inc[0], r * (1.f + fmIndex * last3));
		inc[1] = bent(inc[1], r);
		if (octaves != nullptr) {
			*octaves = depth * m * kFilterPerSemitone;
		}
	}
	const bool everySample = !slow && (modulating || fmOn);
	if (!everySample && !noiseHeard && !synced) {
		renderPlain(v, inc, out, n, amplitude, amplitudeIncrement);
		return;
	}

	Scratch sc;
	Line line{0, 0};
	auto runOf = [&](int32_t i, int32_t from, int32_t to) {
		return Run{&shapeFor(sw.wave[i], i == 2), v.osc[i].phase, inc[i], from, to};
	};
	const bool hear3 = (v.gain[2] | v.target[2]) != 0;
	Run edgy[3];
	int32_t numEdgy = 0;
	auto plain = [&](int32_t i) {
		const Run r = runOf(i, v.gain[i], v.target[i]);
		addLine(line, r, n);
		if (hasEdges(r, n)) {
			edgy[numEdgy++] = r;
		}
	};
	if (everySample) {
		// Oscillator 3's own samples, the modulation's source
		const Run r = runOf(2, static_cast<int32_t>(kOne), static_cast<int32_t>(kOne));
		Line own{0, 0};
		addLine(own, r, n);
		fillLine(sc.osc3, n, own);
		if (hasEdges(r, n)) {
			addEdges(sc.osc3, n, r, own.area);
		}
		sc.osc3Before[3] = v.osc3;
		v.osc3 = sc.osc3[n - 1];
	}
	else if (hear3) {
		plain(2);
	}
	const bool bent1 = everySample && (sw.oscMod != 0 || fmOn);
	const bool bent2 = everySample && sw.oscMod != 0;
	const bool hear1 = (v.gain[0] | v.target[0]) != 0, hear2 = (v.gain[1] | v.target[1]) != 0;
	if (hear1 && !bent1) {
		plain(0);
	}
	if (hear2 && !bent2 && !synced) {
		plain(1);
	}
	fillLine(sc.wave, n, line);
	for (int32_t i = 0; i < numEdgy; i++) {
		addEdges(sc.wave, n, edgy[i], line.area);
	}
	if (everySample && hear3) {
		const int32_t dg = rampStep(v.gain[2], v.target[2], n);
		int32x4_t g = vmlaq_n_s32(vdupq_n_s32(v.gain[2]), int32x4_t{1, 2, 3, 4}, dg);
		for (int32_t i = 0; i < n; i += 4) {
			const int32x4_t x = vshlq_n_s32(vqrdmulhq_s32(vld1q_s32(sc.osc3 + i), g), 3);
			vst1q_s32(sc.wave + i, vaddq_s32(vld1q_s32(sc.wave + i), x));
			g = vaddq_s32(g, vdupq_n_s32(dg * 4));
		}
	}
	if (noiseHeard || modNoise) {
		addNoise(v, sc, n, modNoise);
	}

	if (everySample && !modulating) {
		// 3 > 1 FM alone: oscillator 1's increment, and that times oscillator 3's sample before each one
		const int32x4_t base = vdupq_n_s32(static_cast<int32_t>(inc[0]));
		const auto share = static_cast<int32_t>(static_cast<float>(inc[0]) * (fmIndex * 0.5f));
		for (int32_t i = 0; i < n; i += 4) {
			const int32x4_t last3 = vshlq_n_s32(vld1q_s32(sc.osc3 + i - 1), 2);
			int32x4_t x = vqaddq_s32(base, vqshlq_n_s32(vqrdmulhq_n_s32(last3, share), 2));
			x = vmaxq_s32(vminq_s32(x, vdupq_n_s32(static_cast<int32_t>(kMaxIncrement))), vdupq_n_s32(1));
			vst1q_u32(sc.inc1 + i, vreinterpretq_u32_s32(x));
		}
	}
	else if (everySample) {
		// The modulation, from oscillator 3's sample before each one (its swing to -1..1) and the noise, through the
		// wheel: the oscillators' pitch and the filter's cutoff (handed to the ladder), and 3 > 1 FM
		const float scaled = 1.f / kOne;
		const float wetNoise = modNoise ? mix * kNoiseSemisRms / ((sw.pink != 0) ? kRedRms : kPinkRms) : 0.f;
		const float noiseOctaves = modNoise ? mix * kNoiseOctavesRms / ((sw.pink != 0) ? kRedRms : kPinkRms) : 0.f;
		const float32x4_t top = vdupq_n_f32(static_cast<float>(kMaxIncrement)), one = vdupq_n_f32(1.f);
		const float toSemis = (1.f - mix) * swing * scaled, restSemis = (1.f - mix) * centre;
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t last3 = vcvtq_f32_s32(vld1q_s32(sc.osc3 + i - 1));
			const float32x4_t semis = vmlaq_n_f32(vdupq_n_f32(restSemis), last3, toSemis);
			const float32x4_t noise = modNoise ? vld1q_f32(sc.noise + i) : vdupq_n_f32(0.f);
			if (bent1) {
				float32x4_t r = one;
				if (sw.oscMod != 0) {
					r = exp2Four(vmulq_n_f32(vmlaq_n_f32(semis, noise, wetNoise), depth * (1.f / 12.f)));
				}
				const float32x4_t f2 = vmulq_n_f32(r, static_cast<float>(inc[1]));
				vst1q_u32(sc.inc2 + i, vcvtq_u32_f32(vminq_f32(f2, top)));
				if (fmOn) {
					r = vmulq_f32(r, vmaxq_f32(vmlaq_n_f32(one, last3, fmIndex * scaled), vdupq_n_f32(0.f)));
				}
				const float32x4_t f1 = vmulq_n_f32(r, static_cast<float>(inc[0]));
				vst1q_u32(sc.inc1 + i, vaddq_u32(vcvtq_u32_f32(vminq_f32(f1, top)), vdupq_n_u32(1)));
			}
			if (octaves != nullptr) {
				vst1q_f32(octaves + i,
				          vmulq_n_f32(vmlaq_n_f32(vmulq_n_f32(semis, kFilterPerSemitone), noise, noiseOctaves), depth));
			}
		}
	}
	if (synced) {
		if (!bent1) {
			std::fill_n(sc.inc1, n, inc[0]);
		}
		if (!bent2) {
			std::fill_n(sc.inc2, n, inc[1]);
		}
	}
	const uint32_t phase1 = v.osc[0].phase;
	if (!bent1) {
		v.osc[0].phase += inc[0] * static_cast<uint32_t>(n);
	}
	else if (hear1) {
		addModulated(sc, sc.wave, n, shapeFor(sw.wave[0], false), v.osc[0].phase, sc.inc1, inc[0], v.gain[0],
		             v.target[0], v.spill[0], nullptr, 0);
	}
	else {
		for (int32_t i = 0; i < n; i++) {
			v.osc[0].phase += sc.inc1[i];
		}
	}
	if (hear2 && (bent2 || synced)) {
		// Synced, it plays a sample late, as it always has: its colour beside oscillator 1 hangs on it
		int32_t* const own = synced ? sc.osc3 : sc.wave;
		if (synced) {
			std::fill_n(own, n + 4, 0);
		}
		addModulated(sc, own, n, shapeFor(sw.wave[1], false), v.osc[1].phase, sc.inc2, inc[1], v.gain[1], v.target[1],
		             v.spill[1], synced ? sc.inc1 : nullptr, phase1);
		if (synced) {
			sc.osc3Before[3] = v.late;
			v.late = own[n - 1];
			for (int32_t i = 0; i < n; i += 4) {
				vst1q_s32(sc.wave + i, vaddq_s32(vld1q_s32(sc.wave + i), vld1q_s32(own + i - 1)));
			}
		}
	}
	else {
		v.osc[1].phase += inc[1] * static_cast<uint32_t>(n);
	}
	v.osc[2].phase += inc[2] * static_cast<uint32_t>(n);
	v.gain = v.target;

	int64x2_t area = vdupq_n_s64(0);
	int32_t i = 0;
	for (; i + 4 <= n; i += 4) {
		area = vpadalq_s32(area, vld1q_s32(sc.wave + i));
	}
	int64_t whole = vgetq_lane_s64(area, 0) + vgetq_lane_s64(area, 1);
	for (; i < n; i++) {
		whole += sc.wave[i];
	}
	emit<true>(out, n, sc.wave, couple(v, whole, n), amplitude, amplitudeIncrement);
}

} // namespace

void render(Voice& v, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude, int32_t amplitudeIncrement,
            FilterFm* filterFm) {
	if (n <= 0) {
		return;
	}
	if (!v.started) {
		v.gain = v.target;
		v.started = true;
	}
	// The slow wander, an oscillator a buffer in turn: each its own, back towards its key over a couple of seconds
	if (v.wander != 0) {
		v.turn = (v.turn >= 2) ? 0 : v.turn + 1;
		auto& o = v.osc[v.turn];
		o.drift += (multiply_32x32_rshift32(static_cast<int32_t>(nextRandom(v.seed)), v.wander) << 1) - (o.drift >> 8);
	}
	const bool plain = v.plain && v.gain[3] == 0;
	uint32_t inc[3]{};
	for (int32_t i = 0; i < 3; i++) {
		// (a silent oscillator that nothing listens to can stand still)
		if (!plain || (v.gain[i] | v.target[i]) != 0) {
			inc[i] = incrementFor(v.osc[i], (i == 2 && v.switches.osc3Keys == 0) ? kA4Increment : baseIncrement);
		}
	}
	float* octaves = nullptr;
	if (filterFm != nullptr && v.switches.filterMod != 0 && above0(v.depth) && filterFm->numSamples == 0
	    && n <= FilterFm::kMaxSamples) {
		octaves = filterFm->octaves.data();
		filterFm->numSamples = n;
	}
	const bool slow = !plain && inc[2] < kSlowIncrement;
	const bool held = slow && !above0(v.mix);
	if (octaves != nullptr) {
		filterFm->held = held;
	}
	const int32_t longest = (slow && n > kSlowRun + kSlowRun / 2) ? kSlowRun : kChunk;
	for (int32_t done = 0; done < n;) {
		const int32_t m = std::min(longest, n - done);
		if (plain) {
			renderPlain(v, inc, out + done, m, amplitude, amplitudeIncrement);
		}
		else {
			renderChunk(v, inc, out + done, m, amplitude, amplitudeIncrement,
			            (octaves == nullptr || held) ? octaves : octaves + done);
		}
		amplitude += amplitudeIncrement * m;
		done += m;
	}
}

} // namespace deluge::dsp::drum_synth::broog
