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
#include "dsp/oscillators/basic_waves.h"
#include "processing/engines/cpu_variant.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>
#include <numeric>
#include <type_traits>

namespace AudioEngine {
extern int32_t cpuDireness;
}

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

/// Coarse, below this (500 Hz) the filter moves every eight samples
constexpr uint32_t kSlowerIncrement = static_cast<uint32_t>(500. / 44100. * 4294967296.);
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
/// The same to the last bit, for what's added up a sample at a time
[[gnu::always_inline]] inline int32_t scaleFine(int32_t a, int32_t b) {
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 28);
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
	int32_t from, to;         ///< Its gain
	uint8_t* rough = nullptr; ///< Voice::rough and its bit in there. None: its steps are always smooth.
	uint8_t bit = 0;
};
/// Oscillator i's
[[gnu::always_inline]] inline Run runFor(Voice& v, int32_t i, uint32_t inc) {
	return {&shapeFor(v.switches.wave[i], i == 2), v.osc[i].phase, inc, v.gain[i], v.target[i], &v.rough,
	        static_cast<uint8_t>(1u << i)};
}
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

// Whole fours, to the end of the last (as stock's oscillators do), on the integer side: at a buffer's 16 or so samples
// that beats NEON and moving everything over to it. By hand, as the compiler won't load four at once.
/// Adds a line to out
[[gnu::always_inline]] inline void addStraight(int32_t* out, int32_t n, int32_t y, int32_t step) {
#if defined(__arm__)
	asm volatile("1:	ldm	%[out], {r4-r7}\n"
	    "	add	r4, r4, %[y]\n	add	%[y], %[y], %[step]\n"
	    "	add	r5, r5, %[y]\n	add	%[y], %[y], %[step]\n"
	    "	add	r6, r6, %[y]\n	add	%[y], %[y], %[step]\n"
	    "	add	r7, r7, %[y]\n	add	%[y], %[y], %[step]\n"
	    "	subs	%[n], %[n], #4\n"
	    "	stm	%[out]!, {r4-r7}\n"
	    "	bgt	1b\n"
	    : [out] "+r"(out), [n] "+r"(n), [y] "+r"(y)
	    : [step] "r"(step)
	    : "r4", "r5", "r6", "r7", "cc", "memory");
#else
	for (int32_t i = 0; i < ((n + 3) & ~3); i++) {
		out[i] = static_cast<int32_t>(static_cast<uint32_t>(out[i]) + static_cast<uint32_t>(y));
		y = static_cast<int32_t>(static_cast<uint32_t>(y) + static_cast<uint32_t>(step));
	}
#endif
}
/// Adds a line to exactly n samples
[[gnu::noinline]] void addStraightTo(int32_t* out, int32_t n, int32_t y, int32_t step) {
	for (; (n & 3) != 0; n--) {
		*out++ += y;
		y += step;
	}
	if (n != 0) {
		addStraight(out, n, y, step);
	}
}
/// Adds a ramp that wraps, times its level (which moves too, if kMoving), less a line
template <bool kMoving>
[[gnu::always_inline]] inline void addRamp(int32_t* out, int32_t n, int32_t x, int32_t inc, int32_t level,
                                           int32_t levelStep, int32_t under, int32_t underStep) {
#if defined(__arm__)
#define BROOG_RAMP(R, MOVE)                                                                                            \
	"	smmlar	" R ", %[x], %[level], " R "\n	add	%[x], %[x], %[inc]\n" MOVE "	sub	" R ", " R                              \
	", %[under]\n	add	%[under], %[under], %[underStep]\n"
#define BROOG_RAMPS(MOVE)                                                                                              \
	"1:	ldm	%[out], {r4-r7}\n" BROOG_RAMP("r4", MOVE) BROOG_RAMP("r5", MOVE) BROOG_RAMP("r6", MOVE)                    \
	    BROOG_RAMP("r7", MOVE) "	subs	%[n], %[n], #4\n	stm	%[out]!, {r4-r7}\n	bgt	1b\n"
	if constexpr (kMoving) {
		asm volatile(BROOG_RAMPS("	add	%[level], %[level], %[levelStep]\n")
		    : [out] "+r"(out), [n] "+r"(n), [x] "+r"(x), [level] "+r"(level), [under] "+r"(under)
		    : [inc] "r"(inc), [underStep] "r"(underStep), [levelStep] "r"(levelStep)
		    : "r4", "r5", "r6", "r7", "cc", "memory");
	}
	else {
		asm volatile(BROOG_RAMPS("")
		    : [out] "+r"(out), [n] "+r"(n), [x] "+r"(x), [under] "+r"(under)
		    : [inc] "r"(inc), [underStep] "r"(underStep), [level] "r"(level)
		    : "r4", "r5", "r6", "r7", "cc", "memory");
	}
#undef BROOG_RAMPS
#undef BROOG_RAMP
#else
	for (int32_t i = 0; i < ((n + 3) & ~3); i++) {
		const int32_t y = multiply_32x32_rshift32_rounded(x, level) - under;
		out[i] = static_cast<int32_t>(static_cast<uint32_t>(out[i]) + static_cast<uint32_t>(y));
		x = static_cast<int32_t>(static_cast<uint32_t>(x) + static_cast<uint32_t>(inc));
		level += levelStep;
		under += underStep;
	}
#endif
}

/// Whether an oscillator plays its steps as they are: where stock's would be its raw ramp with the CPU this short, and
/// only while it is short. (Test bit 16: never.)
[[gnu::always_inline]] inline bool roughFor(uint32_t inc) {
	const int32_t direness = ::AudioEngine::cpuDireness;
	return direness > 0 && (cpu_meter::variant & 16) == 0 && getTableNumber(inc).first < direness + 6;
}
/// Whether it does so for steps this buffer began, and for one the last buffer began (from sample 1 back), which it ends
/// as it was. flags: Voice::rough.
struct Rough {
	uint8_t was = 0, now = 0;
	Rough() = default;
	[[gnu::always_inline]] Rough(uint8_t& flags, uint8_t bit, uint32_t inc)
	    : was(flags & bit), now(roughFor(inc) ? bit : 0) {
		flags = (flags ^ was) | now;
	}
	[[nodiscard]] [[gnu::always_inline]] bool at(int32_t k) const { return ((k <= 1) ? was : now) != 0; }
};

/// Works an oscillator's edges into a wave that has its line as at the first sample, and into the wave's area. kOut: the
/// wave is a buffer at an amplitude, which is still.
template <bool kOut = false>
[[gnu::noinline]] void addEdges(int32_t* wave, int32_t n, const Run& r, int64_t& area, int32_t amplitude = 0) {
	const uint32_t shift = __builtin_clz(r.inc);
	const uint32_t recip = static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(r.inc << shift));
	const uint32_t before = r.phase - r.inc;
	const Rough rough = (r.rough != nullptr) ? Rough{*r.rough, r.bit, r.inc} : Rough{};
	auto level = [&](int32_t x) __attribute__((always_inline)) { return kOut ? scaleFine(x, amplitude) : x; };
	for (int32_t i = 0; i < r.shape->edges; i++) {
		const Shape::Edge& e = r.shape->edge[i];
		const int32_t jump = scale(e.jump, r.to);
		const int32_t bend = multiply_32x32_rshift32_rounded(scale(e.bend, r.to), static_cast<int32_t>(r.inc));
		const int32_t jumpHere = level(jump), bendHere = level(bend);
		dco::forEachWrap(before - e.at, r.inc, recip, shift, n, [&](int32_t k, int32_t f) {
			if (k > 0 && k < n) {
				const int32_t at = jump + (multiply_32x32_rshift32(bend, f) << 2);
				if constexpr (kOut) {
					addStraightTo(wave + k, n - k, level(at), bendHere);
				}
				else {
					addTail(wave, k, n, at, bend);
				}
				if (r.inc < kNoArea) [[likely]] {
					area += areaOf(at, bend, n - k);
				}
			}
			if (rough.at(k)) [[unlikely]] {
				return;
			}
			if (jump != 0) {
				dco::addStep(wave, n, k, f, jumpHere >> 1);
			}
			if (bend != 0) {
				const Blamp b = blampOf(f, bendHere);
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

/// Adds n samples to out at an amplitude: a line, or a wave plus that line.
template <bool kWave>
[[gnu::always_inline]] inline void emitHere(int32_t* out, int32_t n, const int32_t* wave, Line line, int32_t amplitude,
                                            int32_t amplitudeIncrement) {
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

template <bool kWave>
[[gnu::noinline]] void emit(int32_t* out, int32_t n, const int32_t* wave, Line line, int32_t amplitude,
                            int32_t amplitudeIncrement) {
	emitHere<kWave>(out, n, wave, line, amplitude, amplitudeIncrement);
}

constexpr int32_t kChunk = 64;
constexpr int32_t kBeyond = 8; ///< Room past a chunk: an oscillator's edges are looked for two samples on, in fours
struct alignas(16) Scratch {
	int32_t wave[kChunk + kBeyond + 4]; ///< (a synced oscillator plays into it a sample late)
	int32_t osc3Before[4];              ///< (its last: the sample before osc3's first)
	int32_t osc3[kChunk + 4];
	float noise[kChunk + 8];     ///< The noise the modulation reads
	uint32_t inc1[kChunk + kBeyond], inc2[kChunk + kBeyond], phase[kChunk + kBeyond];
};

/// What n samples come to: the last four by its samples there are
[[gnu::always_inline]] inline int64_t sumOf(const int32_t* wave, int32_t n) {
	static constexpr int32_t kThere[8] = {-1, -1, -1, -1, 0, 0, 0, 0};
	int64x2_t sum = vdupq_n_s64(0);
	const int32_t* const last = wave + ((n - 1) & ~3);
	for (; wave != last; wave += 4) {
		sum = vpadalq_s32(sum, vld1q_s32(wave));
	}
	sum = vpadalq_s32(sum, vandq_s32(vld1q_s32(wave), vld1q_s32(kThere + ((-n) & 3))));
	return vget_lane_s64(vadd_s64(vget_low_s64(sum), vget_high_s64(sum)), 0);
}

constexpr float power(float x, int32_t n) {
	return (n == 0) ? 1.f : x * power(x, n - 1);
}
struct Four {
	float x[4];
	[[nodiscard]] [[gnu::always_inline]] float32x4_t load() const { return vld1q_f32(x); }
};
/// A one pole over four samples at once: its first four taps, and what its last output leaves in each
struct alignas(16) Pole4 {
	Four taps, rings;
	constexpr Pole4(float pole, float gain) : taps{}, rings{} {
		for (int32_t i = 0; i < 4; i++) {
			taps.x[i] = gain * power(pole, i);
			rings.x[i] = power(pole, i + 1);
		}
	}
	/// x on from the four before it, y being the last out
	[[gnu::always_inline]] float32x4_t run(float32x4_t x, float32x4_t y) const {
		return vmlaq_lane_f32(through(x, taps.load()), rings.load(), vget_high_f32(y), 1);
	}
	/// Four samples through four taps, nothing before them
	[[gnu::always_inline]] static float32x4_t through(float32x4_t x, float32x4_t taps) {
		const float32x4_t none = vdupq_n_f32(0.f);
		float32x4_t y = vmulq_lane_f32(x, vget_low_f32(taps), 0);
		y = vmlaq_lane_f32(y, vextq_f32(none, x, 3), vget_low_f32(taps), 1);
		y = vmlaq_lane_f32(y, vextq_f32(none, x, 2), vget_high_f32(taps), 0);
		return vmlaq_lane_f32(y, vextq_f32(none, x, 1), vget_high_f32(taps), 1);
	}
};
/// The pink's three poles together, over four samples at once
struct alignas(16) Pinks {
	Four taps{};     ///< Their sum's first four taps
	Four rings[3]{}; ///< What each one leaves in the four
	Four in[4]{};    ///< What each of the four puts into each pole
	Four keep{};     ///< What each pole keeps
	constexpr Pinks() {
		for (int32_t i = 0; i < 3; i++) {
			const float pole = kPinkPoles[i], gain = kPinkGains[i] * kWhiteScale;
			for (int32_t j = 0; j < 4; j++) {
				taps.x[j] += gain * power(pole, j) * 0.25f;
				rings[i].x[j] = power(pole, j + 1) * 0.25f;
				in[j].x[i] = gain * power(pole, 3 - j);
			}
			keep.x[i] = power(pole, 4);
		}
		taps.x[0] += 0.1848f * kWhiteScale * 0.25f;
	}
};
/// CA-72's noise as it was a sample at a time: pink through its three poles, a band over that or white, and what the
/// modulation reads (pink, or red under it)
template <bool kPink, bool kRead>
[[gnu::noinline]] void runPoles(Voice& v, int32_t* noise, float* read, int32_t n) {
	static constexpr Pinks kPinks;
	static constexpr Pole4 kRedPole{kRed[0], kRed[1]};
	static constexpr Pole4 kBand = kPink ? Pole4{1.f - kPinkLp, kPinkLp} : Pole4{1.f - kWhiteLp, kWhiteLp * kWhiteScale};
	constexpr uint32_t kA = 196314165u, kC = 907633515u;
	static constexpr uint32_t kMul[4] = {kA, kA * kA, kA * kA * kA, kA * kA * kA * kA};
	static constexpr uint32_t kAdd[4] = {kC, kA * kC + kC, kA * (kA * kC + kC) + kC,
	                                     kA * (kA * (kA * kC + kC) + kC) + kC};
	const uint32x4_t mul = vld1q_u32(kMul), add = vld1q_u32(kAdd);
	uint32x4_t seeds = vdupq_n_u32(v.seed);
	float32x4_t poles = vld1q_f32(v.poles); // (red the last)
	float32x4_t red = poles, band = vdupq_n_f32(v.band);
	vst1q_s32(noise, vld1q_s32(v.over));
	if constexpr (kRead) {
		vst1q_f32(read, vld1q_f32(v.overRead));
	}
	int32_t i = v.left;
	for (; i < n; i += 4) {
		seeds = vmlaq_u32(add, mul, vdupq_lane_u32(vget_high_u32(seeds), 1));
		const float32x4_t w = vcvtq_n_f32_s32(vreinterpretq_s32_u32(seeds), 31);
		float32x4_t pink = Pole4::through(w, kPinks.taps.load());
		pink = vmlaq_lane_f32(pink, kPinks.rings[0].load(), vget_low_f32(poles), 0);
		pink = vmlaq_lane_f32(pink, kPinks.rings[1].load(), vget_low_f32(poles), 1);
		pink = vmlaq_lane_f32(pink, kPinks.rings[2].load(), vget_high_f32(poles), 0);
		poles = vmulq_f32(poles, kPinks.keep.load());
		poles = vmlaq_lane_f32(poles, kPinks.in[0].load(), vget_low_f32(w), 0);
		poles = vmlaq_lane_f32(poles, kPinks.in[1].load(), vget_low_f32(w), 1);
		poles = vmlaq_lane_f32(poles, kPinks.in[2].load(), vget_high_f32(w), 0);
		poles = vmlaq_lane_f32(poles, kPinks.in[3].load(), vget_high_f32(w), 1);
		if constexpr (kPink && kRead) {
			red = kRedPole.run(pink, red);
		}
		band = kBand.run(kPink ? pink : w, band);
		vst1q_s32(noise + i, vcvtq_n_s32_f32(band, 30));
		if constexpr (kRead) {
			vst1q_f32(read + i, kPink ? red : pink);
		}
	}
	v.left = i - n;
	vst1q_s32(v.over, vld1q_s32(noise + n));
	if constexpr (kRead) {
		vst1q_f32(v.overRead, vld1q_f32(read + n));
	}
	vst1q_lane_u32(&v.seed, seeds, 3);
	vst1q_f32(v.poles, vsetq_lane_f32(0.f, poles, 3));
	vst1q_lane_f32(&v.poles[3], red, 3);
	vst1q_lane_f32(&v.band, band, 3);
}

/// The noise over a line: white in its band, or pink in its. The modulation takes pink (white selected) or red (pink).
/// Back comes what the noise comes to over the buffer.
int64_t fillNoise(Voice& v, int32_t* wave, float* read, int32_t n, bool modulating, Line line) {
	const bool pink = v.switches.pink != 0;
	alignas(16) int32_t noise[kChunk + 8];
	int64_t area = 0;
	if (pink || modulating) {
		(!pink ? runPoles<false, true> : modulating ? runPoles<true, true> : runPoles<true, false>)(v, noise, read, n);
		area = sumOf(noise, n);
	}
	else {
		// White's one pole as its first four taps, four samples at a time
		constexpr uint32_t kA = 196314165u, kC = 907633515u;
		constexpr uint32_t kA2 = kA * kA, kC2 = kA * kC + kC;
		constexpr uint32_t kA4 = kA2 * kA2, kC4 = kA2 * kC2 + kC2; // four steps of the generator at once
		constexpr float kB = 1.f - kWhiteLp;
		constexpr auto tap = [](float x) { return static_cast<int16_t>(x * kWhiteLp * kWhiteScale * 16384.f + 0.5f); };
		static constexpr int32_t kTaps[4] = {tap(1.f) << 16, tap(kB) << 16, tap(kB * kB) << 16,
		                                     tap(kB * kB * kB / (1.f - kB)) << 16};
		const int32x4_t taps = vld1q_s32(kTaps);
		const uint32x4_t mul = vdupq_n_u32(kA4), add = vdupq_n_u32(kC4);
		uint32x4_t seeds = vld1q_u32(v.white);
		int32x4_t last = vld1q_s32(v.tail);
		int64x2_t sum = vdupq_n_s64(0);
		for (int32_t i = 0; i < n; i += 4) {
			const int32x4_t w = vreinterpretq_s32_u32(seeds);
			seeds = vmlaq_u32(add, seeds, mul);
			int32x4_t x = vqdmulhq_lane_s32(w, vget_low_s32(taps), 0);
			x = vaddq_s32(x, vqdmulhq_lane_s32(vextq_s32(last, w, 3), vget_low_s32(taps), 1));
			x = vaddq_s32(x, vqdmulhq_lane_s32(vextq_s32(last, w, 2), vget_high_s32(taps), 0));
			x = vaddq_s32(x, vqdmulhq_lane_s32(vextq_s32(last, w, 1), vget_high_s32(taps), 1));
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
	int32x4_t x = vmlaq_n_s32(vdupq_n_s32(line.at), int32x4_t{0, 1, 2, 3}, line.step);
	const int32x4_t dLow4 = vdupq_n_s32(dLow * 4), dGain4 = vdupq_n_s32(dGain * 4), dx = vdupq_n_s32(line.step * 4);
	for (int32_t i = 0; i < n; i += 4) {
		const int32x4_t y = vshlq_n_s32(vqrdmulhq_s32(vsubq_s32(vld1q_s32(noise + i), low), gain), 1);
		vst1q_s32(wave + i, vaddq_s32(x, y));
		x = vaddq_s32(x, dx);
		low = vaddq_s32(low, dLow4);
		gain = vaddq_s32(gain, dGain4);
	}
	// (its mean and its low's, through the gain half way: only the 13 Hz coupling hears it)
	const int32_t left = mean - from - ((v.noiseLow - from) >> 1);
	return (static_cast<int64_t>(left) * ((v.gain[3] >> 1) + (v.target[3] >> 1)) >> 30) * n;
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
	Rough rough;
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

/// An oscillator with an increment for every sample, over a run
struct Bending {
	const Shape* shape;
	int32_t* wave;
	const uint32_t* incs; ///< (with room for a few after) one a sample, or one for every four
	uint32_t* phases;     ///< Its phases, once run
	uint32_t phase;       ///< Before the first
	int32_t n;
	int32_t gain;
	int32_t every; ///< The increments' samples each, as a shift
	Line line; ///< What it goes over, if it's the first in the wave
	/// Which samples have an edge just before them: a word for each of a four's places, a bit a four, the last four's
	/// the lowest
	alignas(16) uint32_t marks[4];
};
/// The fours to look through for n samples and the two after, which an edge reaches back from
[[gnu::always_inline]] inline int32_t foursFor(int32_t n) {
	return (n + 5) >> 2;
}
/// The last increment, over the samples after
[[gnu::always_inline]] inline void holdLast(uint32_t* incs, int32_t n) {
	const uint32x4_t last = vld1q_dup_u32(incs + n - 1);
	vst1q_u32(incs + n, last);
	vst1q_u32(incs + n + 1, last);
}

/// Runs it, four at a time: its phases, where its edges are, and (unless kEdges is 0) its lines over a wave, or over a
/// line if it's the first there. kFours: an increment for every four samples. Back comes whether there are any edges.
template <int32_t kEdges, bool kFirst, bool kFours = false>
[[gnu::noinline]] uint32_t bentRun(Bending& r) {
	const Shape& shape = *r.shape;
	int32_t* wave = r.wave;
	const uint32_t* incs = r.incs;
	uint32_t* phases = r.phases;
	const int32_t gain = r.gain;
	const uint32x4_t none = vdupq_n_u32(0);
	uint32x4_t last = vdupq_n_u32(r.phase), found = none;
	const uint32x4_t from1 = vdupq_n_u32(shape.edge[1].at), from2 = vdupq_n_u32(shape.edge[2].at);
	// The lines, with the gain in them (the slopes run to 32: a quarter of them, the sum brought back up)
	auto quarter = [&](int32_t x) { return vdupq_n_s32(multiply_32x32_rshift32_rounded(x, gain) << 2); };
	auto along = [](uint32x4_t p) __attribute__((always_inline)) { return vreinterpretq_s32_u32(vshrq_n_u32(p, 1)); };
	const int32x4_t start = quarter(shape.edge[0].at0), slope = quarter(shape.edge[0].slope);
	const int32x4_t jump1 = quarter(shape.edge[1].jump);
	const int32x4_t bend1 = quarter(shape.edge[1].bend), bend2 = quarter(shape.edge[2].bend);
	int32x4_t under = vmlaq_n_s32(vdupq_n_s32(r.line.at), int32x4_t{0, 1, 2, 3}, r.line.step);
	const int32x4_t dUnder = vdupq_n_s32(r.line.step * 4);
	for (int32_t fours = foursFor(r.n); fours > 0; fours--) {
		uint32x4_t inc, p;
		if constexpr (kFours) {
			inc = vld1q_dup_u32(incs++);
			p = vmlaq_u32(last, inc, uint32x4_t{1, 2, 3, 4});
		}
		else {
			inc = vld1q_u32(incs);
			incs += 4;
			p = vaddq_u32(inc, vextq_u32(none, inc, 3));
			p = vaddq_u32(p, vextq_u32(none, p, 2));
			p = vaddq_u32(p, last);
		}
		last = vdupq_lane_u32(vget_high_u32(p), 1);
		vst1q_u32(phases, p);
		phases += 4;
		uint32x4_t edge = vcltq_u32(p, inc);
		if constexpr (kEdges > 1) {
			edge = vorrq_u32(edge, vcltq_u32(vsubq_u32(p, from1), inc));
		}
		if constexpr (kEdges > 2) {
			edge = vorrq_u32(edge, vcltq_u32(vsubq_u32(p, from2), inc));
		}
		found = vsliq_n_u32(edge, found, 1);
		if constexpr (kEdges > 0) {
			int32x4_t x = start;
			if constexpr (kEdges == 2) {
				x = vaddq_s32(x, vandq_s32(jump1, vreinterpretq_s32_u32(vcgeq_u32(p, from1)))); // (level between)
			}
			else {
				x = vaddq_s32(x, vqrdmulhq_s32(along(p), slope));
			}
			if constexpr (kEdges == 3) {
				x = vaddq_s32(x, vqrdmulhq_s32(along(vqsubq_u32(p, from1)), bend1));
				x = vaddq_s32(x, vqrdmulhq_s32(along(vqsubq_u32(p, from2)), bend2));
			}
			x = vshlq_n_s32(x, 2);
			vst1q_s32(wave, vaddq_s32(x, kFirst ? under : vld1q_s32(wave)));
			if constexpr (kFirst) {
				under = vaddq_s32(under, dUnder);
			}
			wave += 4;
		}
	}
	vst1q_u32(r.marks, found);
	uint32x2_t any = vorr_u32(vget_low_u32(found), vget_high_u32(found));
	any = vpmax_u32(any, any);
	return vget_lane_u32(any, 0);
}

/// Oscillator 2 synced: started again wherever oscillator 1 (its increments, and its phase before the first) starts its
/// cycle. The jumps go in its increments, their steps in its wave, and a bit in again for each sample it starts again at.
void startAgain(const Bent& b, uint32_t* incs, uint32_t phase, const uint32_t* leads, uint32_t leadPhase,
                uint32_t* again) {
	for (int32_t i = 0; i <= b.n; i++) {
		const uint32_t inc = incs[i], lead = leads[i];
		phase += inc;
		leadPhase += lead;
		if (leadPhase >= lead) [[likely]] {
			continue;
		}
		// Part way through a sample, the step band-limited over the samples either side
		const float after = static_cast<float>(leadPhase) / static_cast<float>(lead);
		const auto fresh = static_cast<uint32_t>(after * static_cast<float>(inc));
		int32_t slope;
		const int32_t step = valueAt(b.shape, 0, slope) - valueAt(b.shape, phase - fresh, slope);
		const float half = static_cast<float>(scale(step, b.gain)) * 0.5f;
		incs[i] += fresh - phase;
		phase = fresh;
		again[i >> 5] |= 1u << (i & 31);
		if (i < b.n) {
			b.wave[i] -= static_cast<int32_t>(half * (1.f - after) * (1.f - after));
		}
		if (i > 0) {
			b.wave[i - 1] += static_cast<int32_t>(half * after * after);
		}
	}
}

/// Its edges, once it has run, but for the samples in again (a bit each, or null)
[[gnu::noinline]] void bentEdges(const Bending& run, const Bent& b, const uint32_t* again) {
	const int32_t top = foursFor(run.n) - 1;
	for (int32_t lane = 0; lane < 4; lane++) {
		for (uint32_t left = run.marks[lane]; left != 0;) {
			const int32_t bit = 31 - __builtin_clz(left);
			left ^= 1u << bit;
			const int32_t k = (top - bit) * 4 + lane;
			if (k > run.n + 1 || b.rough.at(k) || (again != nullptr && ((again[k >> 5] >> (k & 31)) & 1) != 0)) {
				continue;
			}
			const uint32_t at = run.phases[k], inc = run.incs[k >> run.every];
			for (int32_t e = 0; e < run.shape->edges; e++) {
				const uint32_t since = at - run.shape->edge[e].at;
				if (since < inc) {
					bentEdge(b, k, e, since, inc);
				}
			}
		}
	}
}
constexpr decltype(&bentRun<1, true>) kRuns[2][2][3] = {
    {{&bentRun<1, false>, &bentRun<2, false>, &bentRun<3, false>},
     {&bentRun<1, true>, &bentRun<2, true>, &bentRun<3, true>}},
    {{&bentRun<1, false, true>, &bentRun<2, false, true>, &bentRun<3, false, true>},
     {&bentRun<1, true, true>, &bentRun<2, true, true>, &bentRun<3, true, true>}},
};
/// Runs it with its gain moving: on its own first, whole
[[gnu::noinline]] uint32_t rampRun(Bending& run, bool first, int32_t from, int32_t to) {
	alignas(16) int32_t apart[kChunk + kBeyond];
	int32_t* const wave = run.wave;
	const int32_t n = run.n;
	if (first) {
		fillLine(wave, n, run.line);
	}
	run.wave = apart;
	run.gain = static_cast<int32_t>(kOne);
	run.line = {0, 0};
	const uint32_t marked = kRuns[run.every != 0][1][run.shape->edges - 1](run);
	const int32_t dg = rampStep(from, to, n);
	int32x4_t g = vmlaq_n_s32(vdupq_n_s32(from), int32x4_t{1, 2, 3, 4}, dg);
	for (int32_t k = 0; k < n; k += 4) {
		const int32x4_t x = vshlq_n_s32(vqrdmulhq_s32(vld1q_s32(apart + k), g), 3);
		vst1q_s32(wave + k, vaddq_s32(vld1q_s32(wave + k), x));
		g = vaddq_s32(g, vdupq_n_s32(dg * 4));
	}
	return marked;
}

/// Oscillator i (0 or 1) with an increment for every sample, or for every four (and room after), base being its own;
/// oscillator 2 synced to 1's increments and phase if given (a sample each). The first over a line, if there is one:
/// else added.
template <bool kFours = false>
[[gnu::always_inline]] inline void addModulated(Voice& v, uint32_t* incs, uint32_t* phases, int32_t i, int32_t* wave,
                                                int32_t n, uint32_t base, const Line* first, uint32_t* leads = nullptr,
                                                uint32_t leadPhase = 0) {
	if constexpr (kFours) {
		const int32_t points = (n + 3) >> 2;
		incs[points] = incs[points - 1];
	}
	else {
		holdLast(incs, n);
	}
	const Shape& shape = shapeFor(v.switches.wave[i], false);
	const int32_t from = v.gain[i], to = v.target[i];
	int32_t(&spill)[2] = v.spill[i];
	const int32_t fresh0 = spill[0], fresh1 = spill[1];
	spill[0] = spill[1] = 0;
	auto edges = [&](Rough rough = {}) __attribute__((always_inline)) {
		return Bent{shape, wave, n, to, spill, base - base / 4, base / 2, rough};
	};
	Bending run;
	run.shape = &shape;
	run.n = n;
	run.every = kFours ? 2 : 0;
	run.phases = phases;
	uint32_t again[3];
	bool some = false;
	if (leads != nullptr) {
		// Where 1 starts, if it does
		holdLast(leads, n);
		run.phase = leadPhase;
		run.incs = leads;
		some = bentRun<0, false>(run) != 0;
		if (some) {
			again[0] = again[1] = again[2] = 0;
			startAgain(edges(), incs, v.osc[i].phase, leads, leadPhase, again);
		}
	}
	run.phase = v.osc[i].phase;
	run.incs = incs;
	run.wave = wave;
	run.gain = to;
	if (first != nullptr) {
		run.line = *first;
	}
	uint32_t marked;
	if (from == to) [[likely]] {
		marked = kRuns[kFours][first != nullptr][shape.edges - 1](run);
	}
	else {
		v.gain[i] = to;
		marked = rampRun(run, first != nullptr, from, to);
	}
	v.osc[i].phase = phases[n - 1];
	wave[0] += fresh0;
	wave[1] += fresh1;
	if (marked != 0) {
		bentEdges(run, edges(Rough{v.rough, static_cast<uint8_t>(1u << i), base}), some ? again : nullptr);
	}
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
	v.set = v.holding = false;
}

namespace {

/// Work out what has moved since the last buffer
[[gnu::noinline]] void configure(Voice& v, const int32_t* raw, const uint8_t* switches) {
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
	if (changed(MOD_MIX) || changed(MOD_AMOUNT) || changed(FM)) {
		// What oscillator 3 and the noise do: a law for its waveform, and the wheel
		const Shape& shape3 = shapeFor(sw.wave[2], true);
		const float perPeak = 1.f / shape3.peak;
		const float depth = wheelDepth(knob(MOD_AMOUNT)), mix = knob(MOD_MIX), fm = knob(FM);
		const float rms = (sw.pink != 0) ? 1.f / kRedRms : 1.f / kPinkRms;
		auto reach = [&](float perSemitone, float noise) {
			const float osc3 = depth * (1.f - mix) * perSemitone;
			return Voice::Reach{osc3 * kModCentre[shape3.mod], osc3 * kModSwing[shape3.mod] * perPeak,
			                    depth * mix * noise * rms};
		};
		v.pitch = reach(1.f / 12.f, kNoiseSemisRms / 12.f);
		v.cutoff = reach(kFilterPerSemitone, kNoiseOctavesRms);
		v.fm = fm * 2.f * perPeak;
		uint8_t mods = above0(fm) ? Voice::FM_ON : 0;
		if (above0(depth)) {
			mods |= ((sw.oscMod != 0) ? Voice::OSC_MOD : 0) | ((sw.filterMod != 0) ? Voice::FILTER_MOD : 0);
			mods |= (mods & (Voice::OSC_MOD | Voice::FILTER_MOD)) != 0 && above0(mix) ? Voice::NOISE_MODS : 0;
		}
		v.mods = mods | ((sw.sync != 0) ? Voice::SYNC_ON : 0);
	}
	v.plain = v.target[3] == 0 && v.mods == 0;
	v.holding = false;
	v.solo = Voice::kNone;
	for (int32_t i = 0; i < 3; i++) {
		if (v.plain && v.target[i] != 0 && (v.target[(i + 1) % 3] | v.target[(i + 2) % 3]) == 0
		    && shapeFor(sw.wave[i], i == 2).edges == 1) {
			v.solo = static_cast<uint8_t>(i);
		}
	}
	std::copy_n(raw, NUM_KNOBS, v.raw.data());
	v.set = true;
}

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
			const Run r = runFor(v, i, inc[i]);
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

/// 2^x four at a time, |x| < 60, from the nearest whole octave (within 0.004 cents)
[[gnu::always_inline]] inline float32x4_t exp2Four(float32x4_t x) {
	const float32x4_t nearest = vdupq_n_f32(12582912.f); // 1.5 x 2^23
	float32x4_t whole = vaddq_f32(x, nearest);
	asm("" : "+w"(whole)); // (-ffast-math would fold the add and the subtract away)
	const int32x4_t octave = vshlq_n_s32(vreinterpretq_s32_f32(whole), 23);
	whole = vsubq_f32(whole, nearest);
	asm("" : "+w"(whole));
	const float32x4_t f = vsubq_f32(x, whole);
	float32x4_t p = vmlaq_f32(vdupq_n_f32(0.0559178603f), f, vdupq_n_f32(0.0095701014f));
	p = vmlaq_f32(vdupq_n_f32(0.240247448f), f, p);
	p = vmlaq_f32(vdupq_n_f32(0.693121815f), f, p);
	p = vmlaq_f32(vdupq_n_f32(1.f), f, p);
	return vreinterpretq_f32_s32(vaddq_s32(vreinterpretq_s32_f32(p), octave));
}

/// The modulation as octaves, four at a time: from oscillator 3's sample before each one, and the noise
template <bool kNoise>
[[gnu::always_inline]] inline auto octavesOf(const Voice::Reach& reach, const Scratch& sc) {
	const float32x4_t rest = vdupq_n_f32(reach.rest);
	const float32x2_t shares = vld1_f32(&reach.osc3);
	static_assert(offsetof(Voice::Reach, noise) == offsetof(Voice::Reach, osc3) + 4);
	return [rest, shares, &sc](int32_t i) __attribute__((always_inline)) {
		float32x4_t x = vmlaq_lane_f32(rest, vcvtq_n_f32_s32(vld1q_s32(sc.osc3 + i - 1), 28), shares, 0);
		if constexpr (kNoise) {
			x = vmlaq_lane_f32(x, vld1q_f32(sc.noise + i), shares, 1);
		}
		return x;
	};
}
/// FILTER MOD's octaves for the ladder
template <bool kNoise>
void sweepOctaves(const Voice& v, const Scratch& sc, float* octaves, int32_t n) {
	const auto at = octavesOf<kNoise>(v.cutoff, sc);
	for (int32_t i = 0; i < n; i += 4) {
		vst1q_f32(octaves + i, at(i));
	}
}
/// OSC MOD's increments: oscillator 1's (with 3 > 1 FM, if any) and, if it's heard, oscillator 2's
template <bool kNoise>
void bendOctaves(const Voice& v, Scratch& sc, const uint32_t* inc, bool both, int32_t n) {
	const auto at = octavesOf<kNoise>(v.pitch, sc);
	const float32x4_t top = vdupq_n_f32(static_cast<float>(kMaxIncrement));
	const float32x2_t base = vcvt_f32_u32(vld1_u32(inc));
	const bool fmOn = (v.mods & Voice::FM_ON) != 0;
	const float fm = v.fm;
	for (int32_t i = 0; i < n; i += 4) {
		float32x4_t r = exp2Four(at(i));
		if (both) {
			vst1q_u32(sc.inc2 + i, vcvtq_u32_f32(vminq_f32(vmulq_lane_f32(r, base, 1), top)));
		}
		if (fmOn) {
			const float32x4_t last3 = vcvtq_n_f32_s32(vld1q_s32(sc.osc3 + i - 1), 28);
			r = vmulq_f32(r, vmaxq_f32(vmlaq_n_f32(vdupq_n_f32(1.f), last3, fm), vdupq_n_f32(0.f)));
		}
		const uint32x4_t inc1 = vcvtq_u32_f32(vminq_f32(vmulq_lane_f32(r, base, 0), top));
		vst1q_u32(sc.inc1 + i, vaddq_u32(inc1, vdupq_n_u32(1)));
	}
}

/// Oscillator 3's own samples, the modulation's source
[[gnu::always_inline]] inline void fillOsc3(Voice& v, Scratch& sc, uint32_t phase, uint32_t inc, int32_t n) {
	const Run r{&shapeFor(v.switches.wave[2], true), phase, inc, static_cast<int32_t>(kOne),
	            static_cast<int32_t>(kOne)};
	int32_t slope;
	Line line{valueAt(*r.shape, phase + inc, slope), 0};
	line.step = multiply_32x32_rshift32_rounded(slope, static_cast<int32_t>(inc));
	fillLine(sc.osc3, n, line);
	if (hasEdges(r, n)) {
		addEdges(sc.osc3, n, r, line.area);
	}
	sc.osc3Before[3] = v.osc3;
	v.osc3 = sc.osc3[n - 1];
}

/// 3 > 1 FM alone: oscillator 1's increment, and that times oscillator 3's sample before each one
void bendFm(const Voice& v, Scratch& sc, uint32_t inc, int32_t n) {
	const int32x4_t base = vdupq_n_s32(static_cast<int32_t>(inc));
	const auto share = static_cast<int32_t>(static_cast<float>(inc) * (v.fm * 0.5f));
	const int32x4_t top = vdupq_n_s32(static_cast<int32_t>(kMaxIncrement)), least = vdupq_n_s32(1);
	for (int32_t i = 0; i < n; i += 4) {
		const int32x4_t last3 = vshlq_n_s32(vld1q_s32(sc.osc3 + i - 1), 2);
		const int32x4_t x = vqaddq_s32(base, vqshlq_n_s32(vqrdmulhq_n_s32(last3, share), 2));
		vst1q_u32(sc.inc1 + i, vreinterpretq_u32_s32(vmaxq_s32(vminq_s32(x, top), least)));
	}
}

/// Coarse: what a four's increments and cutoff come to, an entry for every four samples: OSC MOD's and 3 > 1 FM's
/// increments (as bendOctaves()), and FILTER MOD's octaves. They read oscillator 3's mean over the four (of the sample
/// before each), its steps in it by how much of the four is past them.
template <int32_t kEdges, bool kNoise>
[[gnu::noinline]] void bendCoarse(const Voice& v, const Shape& shape, const uint32_t* inc, uint32_t mods, bool both,
                                  const float* noises, uint32_t* inc1, uint32_t* inc2, float* octaves, int32_t n) {
	constexpr float kUnit = 1.f / kOne;
	const uint32_t inc3 = inc[2];
	const int32x4_t start = vdupq_n_s32(shape.edge[0].at0);
	const float32x4_t slope = vcvtq_n_f32_s32(vdupq_n_s32(shape.edge[0].slope), 28);
	const float32x4_t half = vdupq_n_f32(0.5f), none = vdupq_n_f32(0.f);
	const float32x4_t perFour = vdupq_n_f32(1073741824.f / static_cast<float>(inc3));
	const uint32_t at1 = shape.edge[1].at, at2 = shape.edge[2].at;
	auto step = [&](float32x4_t x, uint32x4_t since, int32_t jump) __attribute__((always_inline)) {
		// (as far as half the four from a step, some of it is on the other side)
		const float32x4_t far = vcvtq_n_f32_s32(vreinterpretq_s32_u32(since), 32);
		const float32x4_t share = vmaxq_f32(vmlsq_f32(half, vabsq_f32(far), perFour), none);
		const float32x4_t signedShare = vbslq_f32(vdupq_n_u32(0x80000000u), far, share);
		return vmlsq_f32(x, signedShare, vcvtq_n_f32_s32(vdupq_n_s32(jump), 28));
	};
	uint32x4_t p = vmlaq_n_u32(vdupq_n_u32(v.osc[2].phase + inc3 + (inc3 >> 1)), uint32x4_t{0, 4, 8, 12}, inc3);
	const uint32x4_t by = vdupq_n_u32(inc3 << 4);
	const float32x4_t top = vdupq_n_f32(static_cast<float>(kMaxIncrement));
	const float32x2_t base = vcvt_f32_u32(vld1_u32(inc));
	auto whole = [&](float32x4_t x) __attribute__((always_inline)) {
		return vaddq_u32(vcvtq_u32_f32(vminq_f32(x, top)), vdupq_n_u32(1));
	};
	static_assert(offsetof(Voice, cutoff) > offsetof(Voice, pitch)); // (each three floats, and a fourth to read)
	const float32x4_t pitch = vld1q_f32(&v.pitch.rest), cutoff = vld1q_f32(&v.cutoff.rest);
	for (int32_t i = 0; i < n; i += 16) {
		int32x4_t level = start;
		if constexpr (kEdges == 2) {
			const uint32x4_t past1 = vcgeq_u32(p, vdupq_n_u32(at1));
			level = vaddq_s32(level, vandq_s32(vreinterpretq_s32_u32(past1), vdupq_n_s32(shape.edge[1].jump)));
		}
		float32x4_t osc3 = vcvtq_n_f32_s32(level, 28);
		if constexpr (kEdges != 2) {
			osc3 = vmlaq_f32(osc3, vcvtq_n_f32_u32(p, 32), slope);
		}
		if constexpr (kEdges == 3) {
			osc3 = vmlaq_n_f32(osc3, vcvtq_n_f32_u32(vqsubq_u32(p, vdupq_n_u32(at1)), 32),
			                   static_cast<float>(shape.edge[1].bend) * kUnit);
			osc3 = vmlaq_n_f32(osc3, vcvtq_n_f32_u32(vqsubq_u32(p, vdupq_n_u32(at2)), 32),
			                   static_cast<float>(shape.edge[2].bend) * kUnit);
		}
		else {
			osc3 = step(osc3, p, shape.edge[0].jump);
		}
		if constexpr (kEdges == 2) {
			osc3 = step(osc3, vsubq_u32(p, vdupq_n_u32(at1)), shape.edge[1].jump);
		}
		p = vaddq_u32(p, by);

		float32x4_t noise = none;
		if constexpr (kNoise) {
			auto pairs = [&](int32_t k) __attribute__((always_inline)) {
				const float32x4_t x = vld1q_f32(noises + i + k);
				return vpadd_f32(vget_low_f32(x), vget_high_f32(x));
			};
			const float32x2_t a = vpadd_f32(pairs(0), pairs(4)), b = vpadd_f32(pairs(8), pairs(12));
			noise = vmulq_n_f32(vcombine_f32(a, b), 0.25f);
		}
		auto through = [&](float32x4_t reach) __attribute__((always_inline)) {
			float32x4_t x = vmlaq_lane_f32(vdupq_lane_f32(vget_low_f32(reach), 0), osc3, vget_low_f32(reach), 1);
			return kNoise ? vmlaq_lane_f32(x, noise, vget_high_f32(reach), 0) : x;
		};
		if ((mods & Voice::FILTER_MOD) != 0) {
			vst1q_f32(octaves, through(cutoff));
			octaves += 4;
		}
		if ((mods & (Voice::OSC_MOD | Voice::FM_ON)) != 0) {
			float32x4_t r = vdupq_n_f32(1.f);
			if ((mods & Voice::OSC_MOD) != 0) {
				r = exp2Four(through(pitch));
			}
			if (both) {
				vst1q_u32(inc2, whole(vmulq_lane_f32(r, base, 1)));
				inc2 += 4;
			}
			if ((mods & Voice::FM_ON) != 0) {
				r = vmulq_f32(r, vmaxq_f32(vmlaq_n_f32(vdupq_n_f32(1.f), osc3, v.fm), none));
			}
			vst1q_u32(inc1, whole(vmulq_lane_f32(r, base, 0)));
			inc1 += 4;
		}
	}
	if ((mods & Voice::FILTER_MOD) != 0) {
		// (one more, for the filter to take in twos)
		float* const end = octaves - ((n + 15) >> 4) * 4 + ((n + 3) >> 2);
		*end = end[-1];
	}
}
template <bool kNoise>
constexpr decltype(&bendCoarse<1, kNoise>) kBendCoarse[3] = {&bendCoarse<1, kNoise>, &bendCoarse<2, kNoise>,
                                                             &bendCoarse<3, kNoise>};
/// An entry for every four samples as one each
void spread(uint32_t* to, const uint32_t* from, int32_t n) {
	for (int32_t i = 0; i < n; i += 4) {
		vst1q_u32(to + i, vld1q_dup_u32(from++));
	}
}

/// Oscillator 2 synced to oscillator 1, both at one pitch through the buffer and its gain still: n samples of its own
/// into wave, which has nothing else in it. Straight lines, as any oscillator there, with a step wherever 1 starts
/// again.
[[gnu::noinline]] void addSynced(Voice& v, const uint32_t* inc, uint32_t lead, int32_t* wave, int32_t n) {
	const Shape& shape = shapeFor(v.switches.wave[1], false);
	const uint32_t inc2 = inc[1];
	const int32_t gain = v.gain[1];
	auto recipOf = [](uint32_t x, uint32_t shift) {
		return static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(x << shift));
	};
	int32_t(&spill)[2] = v.spill[1];
	const int32_t fresh0 = spill[0], fresh1 = spill[1];
	spill[0] = spill[1] = 0;
	const uint32_t shift1 = __builtin_clz(inc[0]), shift2 = __builtin_clz(inc2);
	const uint32_t recip1 = recipOf(inc[0], shift1), recip2 = recipOf(inc2, shift2);
	int32_t slope;
	uint32_t phase = v.osc[1].phase; // its phase at sample from
	int32_t from = -1;
	uint32_t end = phase + inc2 * static_cast<uint32_t>(n);
	int32_t at = scale(valueAt(shape, phase, slope), gain);
	int32_t step = multiply_32x32_rshift32_rounded(scale(slope, gain), static_cast<int32_t>(inc2));
	fillLine(wave, n, {at + step, step});
	// Its edges from there up to (not in) sample to, each bending what's left of the wave
	auto edgesTo = [&](int32_t to) __attribute__((always_inline)) {
		const int32_t count = to - from - 1;
		if (count <= 0) {
			return;
		}
		for (int32_t e = 0; e < shape.edges; e++) {
			const Shape::Edge& edge = shape.edge[e];
			const int32_t jump = scale(edge.jump, gain);
			const int32_t bend = multiply_32x32_rshift32_rounded(scale(edge.bend, gain), static_cast<int32_t>(inc2));
			for (uint32_t since = phase - edge.at, k = from;;) {
				// (since: how far past the edge sample k is)
				const uint32_t room = ~since;
				const auto left = static_cast<uint32_t>(to - 1 - static_cast<int32_t>(k));
				if (static_cast<uint64_t>(inc2) * left <= room) {
					break;
				}
				uint32_t steps = dco::mulHigh(room, recip2) >> (30 - shift2);
				int64_t over = static_cast<int64_t>(room) - static_cast<int64_t>(static_cast<uint64_t>(inc2) * steps);
				for (; over < 0; over += inc2) {
					steps--;
				}
				for (; over >= inc2; over -= inc2) {
					steps++;
				}
				k += steps + 1;
				since = inc2 - 1 - static_cast<uint32_t>(over);
				const auto f = static_cast<int32_t>(
				    std::min<uint32_t>(dco::mulHigh(since << shift2, recip2), (1u << 30) - 1));
				const auto i = static_cast<int32_t>(k);
				if (i < n) {
					addTail(wave, i, n, jump + (multiply_32x32_rshift32(bend, f) << 2), bend);
				}
				if (jump != 0) {
					addStepOpen(wave, spill, n, i, f, jump >> 1, false);
				}
				if (bend != 0) {
					addBlampOpen(wave, n, i, f, bend);
				}
			}
		}
	};
	dco::forEachWrap(lead - inc[0], inc[0], recip1, shift1, n, [&](int32_t k, int32_t f) {
		if (k < 0 || k > n) {
			return; // (the last buffer had it, or the next will)
		}
		edgesTo(k);
		// Part way through a sample, the step band-limited over the samples either side
		const uint32_t old = phase + inc2 * static_cast<uint32_t>(k - 1 - from);
		int32_t oldSlope;
		const int32_t before = valueAt(shape, old, oldSlope); // (at the sample before, and from there on)
		const auto fresh = dco::mulHigh(static_cast<uint32_t>(f) << 2, inc2);
		const int32_t restart = valueAt(shape, 0, slope);
		const uint32_t gone = inc2 - fresh; // how far past the sample before 1 starts again
		const int32_t height = scale(restart - valueAt(shape, old + gone, slope), gain);
		const int32_t now = scale(valueAt(shape, fresh, slope), gain);
		const int32_t nowStep = multiply_32x32_rshift32_rounded(scale(slope, gain), static_cast<int32_t>(inc2));
		const int32_t oldStep = multiply_32x32_rshift32_rounded(scale(oldSlope, gain), static_cast<int32_t>(inc2));
		if (k < n) {
			addTail(wave, k, n, now - (scale(before, gain) + oldStep), nowStep - oldStep);
			const int32_t g = (1 << 30) - f;
			wave[k] -= multiply_32x32_rshift32(multiply_32x32_rshift32(g, g) << 2, height >> 1) << 2;
		}
		if (k > 0) {
			wave[k - 1] += multiply_32x32_rshift32(multiply_32x32_rshift32(f, f) << 2, height >> 1) << 2;
		}
		end = (k < n) ? fresh + inc2 * static_cast<uint32_t>(n - 1 - k) : old;
		phase = fresh;
		from = k;
	});
	edgesTo(n + 2);
	v.osc[1].phase = end;
	wave[0] += fresh0;
	wave[1] += fresh1;
}

/// Oscillator 2, synced, was left alone by oscillator 1: its last sample and what its edges have yet to add, as if it
/// had been run a sample at a time
[[gnu::noinline]] void rejoin(Voice& v, uint32_t inc) {
	Scratch sc;
	const int32_t target = v.target[1];
	const Line none{0, 0};
	std::fill_n(sc.inc2, 2, inc);
	v.target[1] = v.gain[1];
	v.spill[1][0] = v.spill[1][1] = 0;
	v.osc[1].phase -= inc * 2;
	addModulated(v, sc.inc2, sc.phase, 1, sc.wave, 2, inc, &none);
	v.target[1] = target;
	v.late = sc.wave[1];
}

/// Up to kChunk samples with modulation at audio rate, but no noise and no sync. mods: what is on.
template <bool kCoarse>
[[gnu::noinline]] void renderBent(Voice& v, const uint32_t* inc, int32_t* out, int32_t n, int32_t amplitude,
                                  int32_t amplitudeIncrement, float* octaves, uint32_t mods) {
	Scratch sc;
	const bool heard1 = (v.gain[0] | v.target[0]) != 0, heard2 = (v.gain[1] | v.target[1]) != 0;
	const bool bent1 = heard1 && (mods & (Voice::OSC_MOD | Voice::FM_ON)) != 0;
	const bool bent2 = heard2 && (mods & Voice::OSC_MOD) != 0;
	if constexpr (kCoarse) {
		const Shape& shape = shapeFor(v.switches.wave[2], true);
		kBendCoarse<false>[shape.edges - 1](v, shape, inc, mods, bent2, nullptr, sc.inc1, sc.inc2, octaves, n);
	}
	else {
		fillOsc3(v, sc, v.osc[2].phase, inc[2], n);
		if ((mods & Voice::FILTER_MOD) != 0) {
			sweepOctaves<false>(v, sc, octaves, n);
		}
		if ((mods & Voice::OSC_MOD) != 0) {
			bendOctaves<false>(v, sc, inc, bent2, n);
		}
		else if ((mods & Voice::FM_ON) != 0) {
			bendFm(v, sc, inc[0], n);
		}
	}
	if (!bent1 && !bent2) {
		renderPlain(v, inc, out, n, amplitude, amplitudeIncrement);
		return;
	}
	Line line{0, 0};
	Run edgy[2];
	int32_t numEdgy = 0;
	auto steady = [&](int32_t i) __attribute__((always_inline)) {
		auto& o = v.osc[i];
		if ((v.gain[i] | v.target[i]) != 0) [[unlikely]] {
			const Run r = runFor(v, i, inc[i]);
			addLine(line, r, n);
			if (hasEdges(r, n)) {
				edgy[numEdgy++] = r;
			}
			v.gain[i] = v.target[i];
		}
		o.phase += inc[i] * static_cast<uint32_t>(n);
	};
	if (!bent2) {
		steady(1);
	}
	steady(2);
	if (bent1) {
		addModulated<kCoarse>(v, sc.inc1, sc.phase, 0, sc.wave, n, inc[0], &line);
	}
	else {
		v.osc[0].phase += inc[0] * static_cast<uint32_t>(n);
	}
	if (bent2) {
		addModulated<kCoarse>(v, sc.inc2, sc.phase, 1, sc.wave, n, inc[1], bent1 ? nullptr : &line);
	}
	for (int32_t i = 0; i < numEdgy; i++) {
		addEdges(sc.wave, n, edgy[i], line.area);
	}
	emit<true>(out, n, sc.wave, couple(v, sumOf(sc.wave, n), n), amplitude, amplitudeIncrement);
}

/// Up to kChunk samples with the noise, the modulation, sync and 3 > 1 FM (a Bribe mod). mods: what is on here.
[[gnu::noinline]] void renderChunk(Voice& v, const uint32_t* baseInc, int32_t* out, int32_t n, int32_t amplitude,
                                   int32_t amplitudeIncrement, float* octaves, uint32_t mods) {
	using M = Voice;
	const Switches& sw = v.switches;
	const bool noiseHeard = (v.gain[3] | v.target[3]) != 0;
	bool synced = (mods & M::SYNC_ON) != 0 && (v.gain[1] | v.target[1]) != 0;
	const bool coarse = (mods & M::COARSE) != 0;
	const uint32_t* inc = baseInc;
	uint32_t held[3];
	mods &= M::OSC_MOD | M::FILTER_MOD | M::FM_ON | M::NOISE_MODS;
	if (mods != 0 && baseInc[2] < kSlowIncrement && (mods & M::NOISE_MODS) == 0) {
		// Oscillator 3 as it is in the middle of these samples holds for them all
		int32_t slope;
		const float last3 = static_cast<float>(valueAt(
		                        shapeFor(sw.wave[2], true),
		                        v.osc[2].phase + baseInc[2] * static_cast<uint32_t>(n >> 1), slope))
		                    * (1.f / kOne);
		const float r = (mods & M::OSC_MOD) != 0 ? fastExp2(v.pitch.rest + last3 * v.pitch.osc3) : 1.f;
		auto bent = [](uint32_t base, float by) {
			const float f = static_cast<float>(base) * by;
			return static_cast<uint32_t>(vget_lane_f32(
			    vmin_f32(vmax_f32(vdup_n_f32(f), vdup_n_f32(kMinIncrement)), vdup_n_f32(kMaxIncrement)), 0));
		};
		held[0] = bent(baseInc[0], r * (1.f + v.fm * last3));
		held[1] = bent(baseInc[1], r);
		held[2] = baseInc[2];
		inc = held;
		if (octaves != nullptr) {
			*octaves = v.cutoff.rest + last3 * v.cutoff.osc3;
		}
		mods = 0;
	}
	if (synced) {
		if ((mods & (M::OSC_MOD | M::FM_ON)) == 0 && v.osc[0].phase >= inc[0] * 4
		    && inc[0] < (1u << 25) && ~(v.osc[0].phase - inc[0] * 4) >= inc[0] * static_cast<uint32_t>(n + 6)) {
			// Oscillator 1 doesn't start again anywhere near these samples: 2 runs as any does, a sample late
			v.osc[1].phase -= inc[1];
			v.along = true;
			renderChunk(v, inc, out, n, amplitude, amplitudeIncrement, octaves,
			            mods | (coarse ? static_cast<uint32_t>(M::COARSE) : 0u));
			v.osc[1].phase += inc[1];
			return;
		}
		if (v.along) {
			v.along = false;
			rejoin(v, inc[1]);
		}
		if (mods == 0 && !noiseHeard && v.gain[1] == v.target[1]) {
			// 1 starts again, at one pitch: lines and edges still
			alignas(16) int32_t wave[kChunk + 8];
			Line line{0, 0};
			Run runs[2];
			int32_t numEdgy = 0;
			wave[0] = v.late;
			addSynced(v, inc, v.osc[0].phase, wave + 1, n);
			v.late = wave[n];
			for (int32_t i = 0; i < 3; i += 2) {
				auto& o = v.osc[i];
				if ((v.gain[i] | v.target[i]) != 0) {
					const Run r = runFor(v, i, inc[i]);
					addLine(line, r, n);
					if (hasEdges(r, n)) {
						runs[numEdgy++] = r;
					}
					v.gain[i] = v.target[i];
				}
				o.phase += inc[i] * static_cast<uint32_t>(n);
			}
			line.area += sumOf(wave, n);
			for (int32_t i = 0; i < numEdgy; i++) {
				addEdges(wave, n, runs[i], line.area);
			}
			const Line low = couple(v, line.area, n);
			emit<true>(out, n, wave, {line.at + low.at, line.step + low.step}, amplitude, amplitudeIncrement);
			return;
		}
	}
	if (mods == 0 && !noiseHeard && !synced) {
		renderPlain(v, inc, out, n, amplitude, amplitudeIncrement);
		return;
	}

	Scratch sc;
	Line line{0, 0};
	const uint32_t phase1 = v.osc[0].phase;
	uint32_t phase3 = 0;
	if (mods != 0) {
		phase3 = v.osc[2].phase;
		if (!coarse) {
			fillOsc3(v, sc, phase3, inc[2], n);
		}
	}
	// The oscillators that keep to their pitch, as in renderPlain(), and a bit each for those heard that don't
	uint32_t own = ((mods & (M::OSC_MOD | M::FM_ON)) != 0 ? 1 : 0) | ((mods & M::OSC_MOD) != 0 || synced ? 2 : 0);
	Run edgy[3];
	int32_t numEdgy = 0;
	auto steady = [&](int32_t i) {
		const Run r = runFor(v, i, inc[i]);
		addLine(line, r, n);
		if (hasEdges(r, n)) {
			edgy[numEdgy++] = r;
		}
		v.gain[i] = v.target[i];
	};
	for (int32_t i = 0; i < 3; i++) {
		const bool silent = (v.gain[i] | v.target[i]) == 0;
		if (silent) {
			own &= ~(1u << i);
		}
		if (((own >> i) & 1) != 0) {
			continue; // (its phase moves on with its increments)
		}
		if (!silent) {
			steady(i);
		}
		v.osc[i].phase += inc[i] * static_cast<uint32_t>(n);
	}

	const Line* first = &line; // (what the first into the wave lays down with it)
	const bool modNoise = (mods & M::NOISE_MODS) != 0;
	if (noiseHeard || modNoise) {
		line.area += fillNoise(v, sc.wave, sc.noise, n, modNoise, line);
		v.gain[3] = v.target[3];
		first = nullptr;
	}
	// Through the wheel: the filter's cutoff (handed to the ladder), and the oscillators' pitch
	if (coarse && mods != 0) {
		const Shape& shape = shapeFor(sw.wave[2], true);
		uint32_t inc1[kChunk / 4], inc2[kChunk / 4];
		const uint32_t after = v.osc[2].phase;
		v.osc[2].phase = phase3;
		(modNoise ? kBendCoarse<true> : kBendCoarse<false>)[shape.edges - 1](v, shape, inc, mods, (own & 2) != 0, sc.noise,
		                                                                     inc1, inc2, octaves, n);
		v.osc[2].phase = after;
		if ((mods & (M::OSC_MOD | M::FM_ON)) != 0) {
			spread(sc.inc1, inc1, n);
			if ((mods & M::OSC_MOD) != 0 && (own & 2) != 0) {
				spread(sc.inc2, inc2, n);
			}
		}
	}
	else if ((mods & M::FILTER_MOD) != 0) {
		modNoise ? sweepOctaves<true>(v, sc, octaves, n) : sweepOctaves<false>(v, sc, octaves, n);
	}
	if (coarse) {}
	else if ((mods & M::OSC_MOD) != 0) {
		modNoise ? bendOctaves<true>(v, sc, inc, (own & 2) != 0, n) : bendOctaves<false>(v, sc, inc, (own & 2) != 0, n);
	}
	else if ((mods & M::FM_ON) != 0) {
		bendFm(v, sc, inc[0], n);
	}
	if ((own & 1) != 0) {
		addModulated(v, sc.inc1, sc.phase, 0, sc.wave, n, inc[0], first);
		first = nullptr;
	}
	if (synced) {
		if ((mods & (M::OSC_MOD | M::FM_ON)) == 0) {
			std::fill_n(sc.inc1, n, inc[0]);
		}
		else if ((own & 1) == 0) {
			// (silent, oscillator 1 still leads)
			v.osc[0].phase = std::accumulate(sc.inc1, sc.inc1 + n, phase1);
		}
		if ((mods & M::OSC_MOD) == 0) {
			std::fill_n(sc.inc2, n, inc[1]);
		}
		if (first != nullptr) {
			fillLine(sc.wave, n, line);
			first = nullptr;
		}
		// It plays a sample late, as it always has: its colour beside oscillator 1 hangs on it
		sc.wave[0] += v.late;
		sc.wave[n] = 0;
		addModulated(v, sc.inc2, sc.phase, 1, sc.wave + 1, n, inc[1], nullptr, sc.inc1, phase1);
		v.late = sc.wave[n];
	}
	else if ((own & 2) != 0) {
		addModulated(v, sc.inc2, sc.phase, 1, sc.wave, n, inc[1], first);
		first = nullptr;
	}
	if (first != nullptr) {
		fillLine(sc.wave, n, line);
	}
	for (int32_t i = 0; i < numEdgy; i++) {
		addEdges(sc.wave, n, edgy[i], line.area);
	}

	if (own != 0) {
		// What it all comes to, for the coupling
		line.area = sumOf(sc.wave, n);
	}
	emit<true>(out, n, sc.wave, couple(v, line.area, n), amplitude, amplitudeIncrement);
}

/// Up to kChunk samples of the oscillators, each at its pitch, and the noise
[[gnu::noinline]] void renderNoisy(Voice& v, const uint32_t* inc, int32_t* out, int32_t n, int32_t amplitude,
                                   int32_t amplitudeIncrement) {
	alignas(16) int32_t wave[kChunk + 8];
	Line line{0, 0};
	Run runs[3];
	int32_t edgy = 0;
	for (int32_t i = 0; i < 3; i++) {
		auto& o = v.osc[i];
		if ((v.gain[i] | v.target[i]) != 0) {
			const Run r = runFor(v, i, inc[i]);
			addLine(line, r, n);
			if (hasEdges(r, n)) {
				runs[edgy++] = r;
			}
			v.gain[i] = v.target[i];
		}
		o.phase += inc[i] * static_cast<uint32_t>(n);
	}
	line.area += fillNoise(v, wave, nullptr, n, false, line);
	v.gain[3] = v.target[3];
	for (int32_t i = 0; i < edgy; i++) {
		addEdges(wave, n, runs[i], line.area);
	}
	emit<true>(out, n, wave, couple(v, line.area, n), amplitude, amplitudeIncrement);
}

/// The key's pitch, or A4's for an oscillator 3 that doesn't follow the keys
[[gnu::always_inline]] inline uint32_t keyFor(const Voice& v, int32_t i, uint32_t baseIncrement) {
	return (i == 2 && v.switches.osc3Keys == 0) ? kA4Increment : baseIncrement;
}

/// render(), with any noise, modulation or sync
[[gnu::noinline]] void renderRest(Voice& v, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
                                  int32_t amplitudeIncrement, FilterFm* filterFm) {
	uint32_t inc[3];
	for (int32_t i = 0; i < 3; i++) {
		inc[i] = incrementFor(v.osc[i], keyFor(v, i, baseIncrement));
	}
	if (v.mods == 0) {
		// Noise alone
		for (int32_t done = 0; done < n; done += kChunk) {
			const int32_t m = std::min(kChunk, n - done);
			renderNoisy(v, inc, out + done, m, amplitude, amplitudeIncrement);
			amplitude += amplitudeIncrement * m;
		}
		return;
	}
	float* octaves = nullptr;
	uint32_t mods = v.mods;
	if ((mods & Voice::FILTER_MOD) != 0) {
		if (filterFm != nullptr && filterFm->numSamples == 0 && n <= FilterFm::kMaxSamples) {
			octaves = filterFm->octaves.data();
			filterFm->numSamples = n;
		}
		else {
			mods &= ~static_cast<uint32_t>(Voice::FILTER_MOD);
			mods &= (mods & Voice::OSC_MOD) != 0 ? ~0u : ~static_cast<uint32_t>(Voice::NOISE_MODS);
		}
	}
	const bool slow = inc[2] < kSlowIncrement;
	const bool held = slow && (mods & Voice::NOISE_MODS) == 0;
	const bool coarse = (cpu_meter::variant & cpu_meter::kCoarseMod) != 0;
	mods |= coarse ? static_cast<uint32_t>(Voice::COARSE) : 0u;
	if (octaves != nullptr) {
		filterFm->held = held;
		filterFm->coarse = coarse;
		filterFm->slower = inc[2] < kSlowerIncrement;
	}
	if (!slow && (mods & (Voice::OSC_MOD | Voice::FILTER_MOD | Voice::FM_ON)) != 0
	    && (mods & (Voice::NOISE_MODS | Voice::SYNC_ON)) == 0 && (v.gain[3] | v.target[3]) == 0) {
		// Modulation at audio rate alone
		for (int32_t done = 0; done < n; done += kChunk) {
			const int32_t m = std::min(kChunk, n - done);
			(coarse ? renderBent<true> : renderBent<false>)(v, inc, out + done, m, amplitude, amplitudeIncrement, octaves,
			                                                mods);
			amplitude += amplitudeIncrement * m;
			octaves = (octaves == nullptr) ? nullptr : octaves + (coarse ? kChunk / 4 : kChunk);
		}
		return;
	}
	const int32_t longest = (slow && n > kSlowRun + kSlowRun / 2) ? kSlowRun : kChunk;
	for (int32_t done = 0; done < n;) {
		const int32_t m = std::min(longest, n - done);
		renderChunk(v, inc, out + done, m, amplitude, amplitudeIncrement,
		            (octaves == nullptr || held) ? octaves : octaves + (coarse ? done >> 2 : done), mods);
		amplitude += amplitudeIncrement * m;
		done += m;
	}
}

/// Everything but held oscillators
[[gnu::noinline]] void render(Voice& v, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude,
                              int32_t amplitudeIncrement) {
	if (v.plain && v.gain[3] == 0) [[likely]] {
		uint32_t inc[3];
		for (int32_t i = 0; i < 3; i++) {
			// (a silent oscillator that nothing listens to can stand still)
			inc[i] = ((v.gain[i] | v.target[i]) == 0) ? 0 : incrementFor(v.osc[i], keyFor(v, i, baseIncrement));
		}
		do {
			const int32_t m = std::min(kChunk, n);
			renderPlain(v, inc, out, m, amplitude, amplitudeIncrement);
			amplitude += amplitudeIncrement * m;
			out += m;
			n -= m;
		} while (n > 0);
		// From here on they're held
		v.holding = true;
		if (v.solo != Voice::kNone) {
			const int32_t level = std::min(v.target[v.solo], static_cast<int32_t>(kOne) - 1) << 3;
			v.held = {keyFor(v, v.solo, baseIncrement), inc[v.solo], 0,
			          (shapeFor(v.switches.wave[v.solo], v.solo == 2).edge[0].slope < 0) ? -level : level};
		}
		return;
	}
	renderRest(v, baseIncrement, out, n, amplitude, amplitudeIncrement, &filterFm);
}

/// Held oscillators, any of the waveforms, at a still amplitude: straight into the buffer
[[gnu::noinline]] void renderStill(Voice& v, uint32_t baseIncrement, int32_t* out, int32_t n, int32_t amplitude) {
	uint32_t inc[3];
	for (int32_t i = 0; i < 3; i++) {
		inc[i] = (v.target[i] == 0) ? 0 : incrementFor(v.osc[i], keyFor(v, i, baseIncrement));
	}
	for (;;) {
		const int32_t m = std::min(kChunk, n);
		Line line{0, 0};
		for (int32_t i = 0; i < 3; i++) {
			if (inc[i] == 0) {
				continue;
			}
			const Run r = runFor(v, i, inc[i]);
			addLine(line, r, m);
			if (hasEdges(r, m)) {
				addEdges<true>(out, m, r, line.area, amplitude);
			}
			v.osc[i].phase += inc[i] * static_cast<uint32_t>(m);
		}
		const Line low = couple(v, line.area, m);
		addStraight(out, m, scale(line.at + low.at, amplitude), scaleFine(line.step + low.step, amplitude));
		n -= m;
		if (n <= 0) [[likely]] {
			return;
		}
		out += m;
	}
}

/// A held sawtooth's steps: band-limits them in out, and counts the samples after each
[[gnu::noinline]] int32_t heldSteps(Voice& v, uint32_t before, int32_t* out, int32_t n, int32_t level,
                                    int32_t amplitudeIncrement) {
	Voice::Held& h = v.held;
	const int32_t levelStep = multiply_32x32_rshift32_rounded(amplitudeIncrement, h.gain) << 1;
	const uint32_t shift = __builtin_clz(h.inc);
	if (h.recip == 0) {
		h.recip = static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(h.inc << shift));
	}
	const Rough rough{v.rough, static_cast<uint8_t>(1u << v.solo), h.inc};
	int32_t after = 0;
	dco::forEachWrap(before, h.inc, h.recip, shift, n, [&](int32_t k, int32_t f) {
		if (k > 0 && k < n) {
			after += n - k;
		}
		if (!rough.at(k)) {
			dco::addStep(out, n, k, f, -(level + levelStep * k));
		}
	});
	return after;
}

/// A held sawtooth: up to kChunk samples. The ramp's own phase is the wave, times its level, and the coupling is a line
/// under it.
[[gnu::always_inline]] inline void renderHeld(Voice& v, int32_t* out, int32_t n, int32_t amplitude,
                                              int32_t amplitudeIncrement) {
	const uint32_t inc = v.held.inc;
	const int32_t gain = v.held.gain;
	uint32_t& phase = v.osc[v.solo].phase;
	const uint32_t before = phase - inc, first = phase + inc;
	phase += inc * static_cast<uint32_t>(n);
	amplitude += amplitudeIncrement;
	const int32_t level = multiply_32x32_rshift32_rounded(amplitude, gain) << 1;
	uint32_t mean = first + (inc >> 1) * static_cast<uint32_t>(n - 1);
	int32_t after = 0;
	if (static_cast<uint64_t>(inc) * static_cast<uint32_t>(n + 3) > ~before) {
		after = heldSteps(v, before, out, n, level, amplitudeIncrement);
		mean -= static_cast<uint32_t>(after) * (static_cast<uint32_t>(kPerSample[n]) << 1);
	}
	auto swing = [](uint32_t p) { return static_cast<int32_t>(p ^ 0x80000000u); };
	// The coupling, as couple(): its step a sample, 1 = 2^31
	const int32_t from = v.low;
	const int32_t away = (multiply_32x32_rshift32_rounded(swing(mean), gain) >> 2) - from;
	const int32_t lowStep = multiply_32x32_rshift32_rounded(away, (kCoupling - kCouplingFade * n) << 3);
	const int32_t low = from + ((lowStep * n) >> 3);
	v.low = low;
	const int32_t under = multiply_32x32_rshift32_rounded(from + (lowStep >> 3), amplitude) << 4;
	int32_t underStep = multiply_32x32_rshift32_rounded(lowStep, amplitude) << 1;
	const auto slope = static_cast<int32_t>(inc);
	if ((after | amplitudeIncrement) == 0) [[likely]] {
		const int32_t y = (multiply_32x32_rshift32_rounded(swing(first), level) << 1) - under;
		addStraight(out, n, y, (multiply_32x32_rshift32_rounded(slope, level) << 1) - underStep);
	}
	else if (amplitudeIncrement == 0) {
		addRamp<false>(out, n, swing(first), slope, level << 1, 0, under, underStep);
	}
	else {
		const int32_t levelStep = multiply_32x32_rshift32_rounded(amplitudeIncrement, gain) << 1;
		underStep += multiply_32x32_rshift32_rounded(low, amplitudeIncrement) << 4;
		addRamp<true>(out, n, swing(first), slope, level << 1, levelStep << 1, under, underStep);
	}
}

/// A longer one
[[gnu::noinline]] void renderHeldLong(Voice& v, int32_t* out, int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	for (; n > 0; n -= kChunk) {
		renderHeld(v, out, std::min(n, kChunk), amplitude, amplitudeIncrement);
		amplitude += amplitudeIncrement * kChunk;
		out += kChunk;
	}
}

/// Whether anything held oscillators hear has moved
[[gnu::always_inline]] inline bool stillHeld(const Voice& v, const uint8_t* switches, const int32_t* raw) {
	const int32_t* const was = v.raw.data();
	auto moved = (raw[MIX1] ^ was[MIX1]) | (raw[MIX2] ^ was[MIX2]) | (raw[MIX3] ^ was[MIX3]) | (raw[NOISE] ^ was[NOISE])
	             | (raw[MOD_AMOUNT] ^ was[MOD_AMOUNT]) | (raw[FM] ^ was[FM]);
	if (v.solo != 0) {
		moved |= (raw[OSC2_FREQ] ^ was[OSC2_FREQ]) | (raw[OSC3_FREQ] ^ was[OSC3_FREQ]);
	}
	auto word = [](const void* from, int32_t at) __attribute__((always_inline)) {
		int32_t x;
		__builtin_memcpy(&x, static_cast<const uint8_t*>(from) + at, 4);
		return x;
	};
	static_assert(sizeof(Switches) == 13);
	const void* const set = &v.switches;
	moved |= (word(switches, 0) ^ word(set, 0)) | (word(switches, 4) ^ word(set, 4)) | (word(switches, 8) ^ word(set, 8))
	         | (switches[12] ^ v.switches.mixOff);
	return moved == 0;
}

/// The slow wander, an oscillator a buffer in turn: each its own, back towards its key over a couple of seconds
[[gnu::always_inline]] inline void wander(Voice& v) {
	v.turn = (v.turn >= 2) ? 0 : v.turn + 1;
	auto& o = v.osc[v.turn];
	o.drift += (multiply_32x32_rshift32(static_cast<int32_t>(nextRandom(v.seed)), v.wander) << 1) - (o.drift >> 8);
}

/// play(), but for held oscillators
[[gnu::noinline]] void playAny(Voice& v, const uint8_t* switches, const int32_t* raw, int32_t* out, int32_t n,
                               uint32_t baseIncrement, int32_t amplitude, int32_t amplitudeIncrement) {
	configure(v, raw, switches);
	if (!v.started) {
		v.gain = v.target;
		v.started = true;
	}
	if (v.wander != 0) {
		wander(v);
	}
	render(v, baseIncrement, out, n, amplitude, amplitudeIncrement);
}

} // namespace

void play(Voice& v, const uint8_t* switches, const int32_t* raw, int32_t* out, int32_t n, uint32_t baseIncrement,
          int32_t amplitude, int32_t amplitudeIncrement) {
	if (n <= 0) {
		return;
	}
	if (!v.holding || !stillHeld(v, switches, raw)) [[unlikely]] {
		playAny(v, switches, raw, out, n, baseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	uint32_t drifted = Voice::kNone;
	if (v.wander != 0) {
		wander(v);
		drifted = v.turn;
	}
	// (far over any level a note has, the other way keeps it within bounds)
	const uint32_t loudest = static_cast<uint32_t>(amplitude | (amplitude + amplitudeIncrement * n)) >> 29;
	if (v.solo == Voice::kNone) {
		if ((static_cast<uint32_t>(amplitudeIncrement) | loudest) == 0) [[likely]] {
			renderStill(v, baseIncrement, out, n, amplitude);
			return;
		}
		render(v, baseIncrement, out, n, amplitude, amplitudeIncrement);
		return;
	}
	const uint32_t base = keyFor(v, v.solo, baseIncrement);
	if (base != v.held.base || drifted == v.solo) {
		v.held.base = base;
		v.held.inc = incrementFor(v.osc[v.solo], base);
		v.held.recip = 0;
	}
	if (loudest != 0 || v.held.inc >= kNoArea) [[unlikely]] {
		render(v, baseIncrement, out, n, amplitude, amplitudeIncrement);
		return;
	}
	if (n > kChunk) [[unlikely]] {
		renderHeldLong(v, out, n, amplitude, amplitudeIncrement);
		return;
	}
	renderHeld(v, out, n, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth::broog
