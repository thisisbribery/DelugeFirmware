/*
 * BROOG filter: the transistor ladder of a 1970s three oscillator monosynth, after Idle Foundry's CA-72.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The laws are CA-72's light.rs `laws` (EMPHASIS's loop gains through its knob's taper, the corner, the passband,
 * the ring's level, the input pair's DRIVE and BIAS, the DRIVE ceiling), tabled at 44.1 kHz. Not affiliated with or
 * endorsed by Idle Foundry or Moog Music.
 *
 * Built to cost what the Deluge's own 24 dB ladder does: whole numbers all the way, the tanh from a table, no divide or
 * float in the sample loop, and the laws looked up at most every 32 samples.
 */

#include "dsp/filter/broog.h"
#include "dsp/drum_synth/broog.h"
#include "dsp/fast_math16.h"
#include "util/functions.h"
#include "util/lookuptables/lookuptables.h"
#include <algorithm>
#include <arm_neon.h>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdlib>

namespace deluge::dsp::filter {

using namespace deluge::dsp::fast;

namespace {
using Coefs = BroogFilter::Coefs;
using State = BroogFilter::State;

constexpr float kUnit = 134217728.f; // 2^27: a full sawtooth at VOLUME 10
constexpr float kRate = 44100.f;
constexpr float kPi = 3.14159265f;

/// The input pair: the bus into its tanh, off its centre by kBias (its second harmonic)
constexpr float kPairDrive = 0.69f;
constexpr float kBias = 0.10f;
constexpr float kDriveCeiling = -0.045f; ///< DRIVE lowers the pair's limit to its gain to this power

/// EMPHASIS (0 to 1, the Deluge's resonance) as the loop gain at the cutoffs in kLoopAtLog2: CA-72's emphasis_law
/// through R14's taper and its threshold, every 1/32 of the knob. And how much of the corner's rise above the ring's
/// pitch is left (1 until it rings).
constexpr int32_t kEmphasisPoints = 33;
constexpr float kLoopAtLog2[10] = {5.9f, 6.44f, 6.864f, 7.783f, 8.75f, 9.745f, 10.749f, 11.752f, 12.747f, 13.711f};
constexpr float kLoop[kEmphasisPoints][10] = {
    {0.1375f, 0.1450f, 0.1488f, 0.1563f, 0.1892f, 0.2241f, 0.2297f, 0.2335f, 0.2335f, 0.2335f},
    {0.1604f, 0.1691f, 0.1734f, 0.1822f, 0.2160f, 0.2518f, 0.2576f, 0.2614f, 0.2614f, 0.2614f},
    {0.1834f, 0.1933f, 0.1981f, 0.2080f, 0.2428f, 0.2796f, 0.2855f, 0.2893f, 0.2893f, 0.2893f},
    {0.2063f, 0.2174f, 0.2227f, 0.2339f, 0.2695f, 0.3073f, 0.3133f, 0.3171f, 0.3171f, 0.3171f},
    {0.2293f, 0.2414f, 0.2473f, 0.2597f, 0.2962f, 0.3350f, 0.3411f, 0.3449f, 0.3449f, 0.3449f},
    {0.2521f, 0.2655f, 0.2718f, 0.2855f, 0.3229f, 0.3626f, 0.3689f, 0.3726f, 0.3726f, 0.3726f},
    {0.2750f, 0.2895f, 0.2963f, 0.3112f, 0.3496f, 0.3902f, 0.3966f, 0.4004f, 0.4004f, 0.4004f},
    {0.3388f, 0.3565f, 0.3648f, 0.3831f, 0.4240f, 0.4673f, 0.4741f, 0.4778f, 0.4778f, 0.4778f},
    {0.4294f, 0.4517f, 0.4620f, 0.4851f, 0.5296f, 0.5767f, 0.5840f, 0.5878f, 0.5878f, 0.5878f},
    {0.6066f, 0.6529f, 0.7314f, 0.7674f, 0.8254f, 0.8864f, 0.8965f, 0.9021f, 0.9023f, 0.9023f},
    {0.7825f, 0.8573f, 1.0241f, 1.0742f, 1.1476f, 1.2245f, 1.2379f, 1.2460f, 1.2465f, 1.2465f},
    {0.9187f, 1.0157f, 1.2508f, 1.3117f, 1.3972f, 1.4863f, 1.5023f, 1.5123f, 1.5130f, 1.5130f},
    {1.0815f, 1.2116f, 1.5099f, 1.6116f, 1.7198f, 1.8214f, 1.8432f, 1.8557f, 1.8563f, 1.8715f},
    {1.2859f, 1.4700f, 1.8125f, 2.0183f, 2.1709f, 2.2842f, 2.3182f, 2.3348f, 2.3342f, 2.3976f},
    {1.3411f, 1.5399f, 1.8943f, 2.1281f, 2.2927f, 2.4093f, 2.4466f, 2.4642f, 2.4633f, 2.5397f},
    {1.3958f, 1.6089f, 1.9752f, 2.2368f, 2.4133f, 2.5330f, 2.5735f, 2.5922f, 2.5910f, 2.6803f},
    {1.4498f, 1.6772f, 2.0551f, 2.3443f, 2.5325f, 2.6553f, 2.6990f, 2.7188f, 2.7172f, 2.8192f},
    {1.5058f, 1.7480f, 2.1380f, 2.4557f, 2.6561f, 2.7821f, 2.8292f, 2.8501f, 2.8482f, 2.9634f},
    {1.5611f, 1.8179f, 2.2198f, 2.5657f, 2.7781f, 2.9073f, 2.9577f, 2.9796f, 2.9774f, 3.1056f},
    {1.6155f, 1.8868f, 2.3005f, 2.6740f, 2.8982f, 3.0306f, 3.0842f, 3.1072f, 3.1047f, 3.2458f},
    {1.6981f, 1.9911f, 2.4227f, 2.8383f, 3.0804f, 3.2175f, 3.2761f, 3.3007f, 3.2977f, 3.4583f},
    {1.7855f, 2.1017f, 2.5521f, 3.0122f, 3.2733f, 3.4154f, 3.4793f, 3.5056f, 3.5021f, 3.6832f},
    {1.8792f, 2.2245f, 2.6917f, 3.1925f, 3.4713f, 3.6230f, 3.6804f, 3.7224f, 3.7641f, 4.0054f},
    {1.9631f, 2.3391f, 2.8187f, 3.3536f, 3.6352f, 3.8212f, 4.0644f, 4.0638f, 4.0641f, 4.0641f},
    {2.0348f, 2.4402f, 3.0205f, 3.4679f, 3.7310f, 4.3536f, 4.4537f, 4.4483f, 4.4344f, 4.4344f},
    {2.1584f, 2.6344f, 3.3689f, 3.6293f, 4.0781f, 4.9661f, 5.1317f, 5.1613f, 5.1509f, 5.1509f},
    {2.2661f, 2.8066f, 3.5239f, 3.8900f, 4.4932f, 5.5842f, 5.7924f, 5.8392f, 5.8309f, 5.8309f},
    {2.3613f, 2.9497f, 3.6285f, 4.1847f, 5.0731f, 6.2140f, 6.4303f, 6.4803f, 6.4728f, 6.4728f},
    {2.5473f, 3.2153f, 3.8140f, 4.5527f, 6.0428f, 7.2605f, 7.4923f, 7.5472f, 7.5405f, 7.5405f},
    {2.8035f, 3.4887f, 4.1363f, 4.9850f, 7.1691f, 8.4824f, 8.7287f, 8.7927f, 8.7878f, 8.7878f},
    {3.0803f, 3.7070f, 4.3613f, 5.4687f, 8.2329f, 9.9195f, 10.4099f, 10.6191f, 10.5848f, 10.5848f},
    {3.3141f, 3.9223f, 4.5562f, 6.0308f, 9.2500f, 11.4617f, 12.2308f, 12.6309f, 12.5694f, 12.5694f},
    {3.5597f, 4.2416f, 4.7608f, 6.6212f, 10.1519f, 12.4634f, 13.3107f, 13.8639f, 13.8097f, 13.8097f},
};
constexpr float kCornerShare[kEmphasisPoints] = {1.f,     1.f,     1.f,     1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f,
                                                 1.f,     1.f,     1.f,     1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f,
                                                 0.8101f, 0.4388f, 0.1324f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f};
/// The ladder's corner above the ring's pitch, octaves (until it rings), and the ring's own pitch raised once it does
constexpr float kCornerAt[4] = {6.2f, 7.78f, 9.74f, 11.75f};
constexpr float kCorner[4] = {-0.1f, 0.048f, 0.088f, 0.111f};
constexpr float kRaiseAt[5] = {6.44f, 7.78f, 8.75f, 11.75f, 12.75f};
constexpr float kRaise[5] = {0.001f, -0.0015f, 0.0085f, 0.0065f, -0.0025f};
/// The passband against the open filter's as the cutoff falls (dB)
constexpr float kPassAt[13] = {5.2f,   5.5f,   5.81f,   6.345f,  6.787f,  7.257f, 7.745f,
                               8.306f, 8.878f, 10.045f, 10.626f, 14.229f, 14.55f};
constexpr float kPassDb[13] = {-4.1f, -3.4f, -2.8f, -2.0f, -1.5f, -1.1f, -0.8f, -0.45f, -0.2f, 0.1f, 0.3f, 0.1f, 0.f};
/// Ringing, the pair's limit raised this much (its every stage a pair)
constexpr float kRingAt[15] = {6.34f,  6.79f,  7.26f,  7.74f,  8.31f,  8.88f,  9.46f, 10.04f,
                               10.63f, 11.21f, 11.79f, 12.37f, 12.87f, 13.38f, 13.87f};
constexpr float kRingLevel[15] = {1.738f, 1.352f, 1.239f, 1.236f, 1.205f, 1.212f, 1.228f, 1.235f,
                                  1.226f, 1.244f, 1.264f, 1.300f, 1.350f, 1.376f, 1.451f};

/// The laws that move with the cutoff alone, every quarter octave from kLawFrom up: straight lines between, so a cutoff
/// costs one look up instead of four searches
constexpr float kLawFrom = 5.f;
constexpr float kLawsPerOctave = 4.f;
constexpr int32_t kLawPoints = 38;

template <size_t N>
constexpr float interp(const float (&xs)[N], const float (&ys)[N], float x) {
	if (x <= xs[0]) {
		return ys[0];
	}
	for (size_t i = 1; i < N; i++) {
		if (x <= xs[i]) {
			return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
		}
	}
	return ys[N - 1];
}
/// e^x for the tables, |x| < 1
constexpr float expSmall(float x) {
	double sum = 1., term = 1.;
	for (int32_t i = 1; i < 14; i++) {
		term *= static_cast<double>(x) / i;
		sum += term;
	}
	return static_cast<float>(sum);
}
constexpr float kLn2 = 0.69314718f;

struct Laws {
	struct Point {
		float corner; ///< The ladder's corner against the ring's pitch, until it rings
		float raise;  ///< and once it does
		float pass;   ///< The passband
		float ring;   ///< The pair's limit, ringing
	};
	alignas(16) Point at[kLawPoints + 1];
	uint8_t loop[kLawPoints + 1]; ///< Which of kLoopAtLog2's gaps the cell starts in
	constexpr Laws() : at{}, loop{} {
		for (int32_t i = 0; i <= kLawPoints; i++) {
			const float x = kLawFrom + static_cast<float>(i) / kLawsPerOctave;
			at[i] = {expSmall(interp(kCornerAt, kCorner, x) * kLn2), expSmall(interp(kRaiseAt, kRaise, x) * kLn2),
			         expSmall(interp(kPassAt, kPassDb, x) * 0.11512925f), interp(kRingAt, kRingLevel, x)};
			int32_t j = 0;
			while (j < 8 && kLoopAtLog2[j + 1] <= x) {
				j++;
			}
			loop[i] = static_cast<uint8_t>(j);
		}
	}
};
constexpr Laws kLaws{};
/// 1 / the width of each of kLoopAtLog2's gaps
constexpr std::array<float, 9> kLoopPerGap = [] {
	std::array<float, 9> t{};
	for (int32_t j = 0; j < 9; j++) {
		t[j] = 1.f / (kLoopAtLog2[j + 1] - kLoopAtLog2[j]);
	}
	return t;
}();

/// The input pair's tanh (CA-72's rational one: within 2.4%, +-1 beyond +-3) for -4 to 4 in 256 straight pieces, each
/// packed into one word: its middle's value in the top half (1 = 2^30 of the whole word), its slope in the bottom.
constexpr int32_t kPairPieces = 256;
constexpr std::array<uint32_t, kPairPieces> kPair = [] {
	std::array<uint32_t, kPairPieces> t{};
	auto pairTanh = [](double x) {
		x = (x > 3.) ? 3. : (x < -3.) ? -3. : x;
		return x * (27. + x * x) / (27. + 9. * x * x);
	};
	constexpr double kWidth = 8. / kPairPieces;
	for (int32_t i = 0; i < kPairPieces; i++) {
		const double from = (i - kPairPieces / 2) * kWidth, to = from + kWidth;
		const double a = pairTanh(from), b = pairTanh(to);
		// The middle halfway between the chord and the curve
		const double middle = 0.25 * (a + b) + 0.5 * pairTanh(from + 0.5 * kWidth);
		const double slope = (b - a) / kWidth * 512.;
		const int32_t s = static_cast<int32_t>(slope + 0.5);
		// The slope's own half counts as a little value: allow for it. Short of 1, so a step across fits 32 bits.
		double top = (middle * 1073741824. - s) / 65536.;
		top = (top > 16382.) ? 16382. : (top < -16382.) ? -16382. : top;
		const int32_t v = static_cast<int32_t>(top + ((top < 0) ? -0.5 : 0.5));
		t[i] = (static_cast<uint32_t>(v) << 16) | static_cast<uint32_t>(s);
	}
	return t;
}();

// Units. The pair's input has 1 = 2^23 (room for 256: a loud input at full DRIVE is 200), its output 1 = 2^30 (it can't
// pass 1), the stages 1 = 2^28 (room for 8).
constexpr float kArgUnit = 8388608.f;
constexpr float kStageUnit = 268435456.f;
constexpr float k2p31 = 2147483648.f;
/// The integrators' shares of the fed back output (see Coefs)
constexpr float kShare = kArgUnit / kStageUnit * 65536.f * 65536.f;

/// Longest run on one set of coefficients while the cutoff moves, and how often they're worked out at most (as
/// BRUNO106's)
constexpr int32_t kRun = 32;
constexpr int32_t kHold = 32;
/// The hottest cutoff the ladder takes: pi f / fs
constexpr float kTopCorner = 1.4f;

/// The pair: its input in, its output back
[[gnu::always_inline]] inline q31_t pairOf(q31_t arg, const uint32_t* table) {
	const int32_t held = signed_saturate<26>(arg); // -4 to 4
	const uint32_t piece = table[held >> 18];
	const q31_t along = static_cast<q31_t>((static_cast<uint32_t>(held) << 14) ^ 0x80000000u); // from its middle
	return addMulLow(static_cast<q31_t>(piece), along, piece);
}
/// 2y - s, a stage's integrator after it (its own instruction, so the compiler doesn't take the four to NEON)
[[gnu::always_inline]] inline q31_t past(q31_t y, q31_t s) {
#if defined(__arm__)
	q31_t out;
	asm("rsb %0, %1, %2, lsl #1" : "=r"(out) : "r"(s), "r"(y));
	return out;
#else
	return (y << 1) - s;
#endif
}
/// A stage: its input in, its output back
template <Pole kPole>
[[gnu::always_inline]] inline q31_t stage(q31_t in, q31_t& s, q31_t g) {
	if constexpr (kPole == Pole::EITHER) {
		return onePole<kPole>(in, s, g);
	}
	const q31_t y = (kPole == Pole::FROM_STATE) ? multiply_accumulate_32x32_rshift32_rounded(s, in - s, g)
	                                            : multiply_accumulate_32x32_rshift32_rounded(in, s - in, g);
	s = past(y, s);
	return y;
}

// A sample is the pair, then the stages. What the next sample's pair needs of this one comes from solve(), before the
// stages have run.
/// The input pair: its Newton step from its last answer
[[gnu::always_inline]] inline q31_t drive(q31_t u, q31_t arg, q31_t sample, uint32_t qStep, const uint32_t* table) {
	const q31_t t = pairOf(add_saturate(arg, sample), table);
	return addMulHigh(u, t - (u << 2), qStep);
}
[[gnu::always_inline]] inline q31_t solve(q31_t u, q31_t s0, q31_t s1, q31_t s2, q31_t s3, uint32_t c01, uint32_t c23,
                                          uint32_t qStep, q31_t bias) {
	q31_t a = addMulLow(bias, s0, c01);
	a = addMulHigh(a, s1, c01);
	a = addMulLow(a, s2, c23);
	a = addMulHigh(a, s3, c23);
	return addMulLow(a, u, qStep);
}
/// The stages' output for u, leaving them as they are
template <Pole kPole>
[[gnu::always_inline]] inline q31_t peek(q31_t u, q31_t s0, q31_t s1, q31_t s2, q31_t s3, q31_t g) {
	q31_t y = u;
	for (const q31_t s : {s0, s1, s2, s3}) {
		q31_t unused = s;
		y = stage<kPole>(y, unused, g);
	}
	return y;
}
/// What ladderHeld() needs besides the coefficients: the way in and out
struct Ends {
	q31_t in, out;      ///< The gains of a sample on its way in and of the last stage on its way out
	q31_t offset;       ///< The output's rest, to take off
	const q31_t* start; ///< The first sample if the one before it is another buffer's, null if it's this one's
	/// A sample out, from the last stage's
	[[nodiscard]] [[gnu::always_inline]] q31_t give(q31_t y) const {
		return lshiftAndSaturate<2>(multiply_accumulate_32x32_rshift32_rounded(offset, y, out));
	}
};
/// All its loop reads, on the stack, where it takes no register
struct Held {
	Ends ends;
	q31_t bias;
	uint32_t qStep;
	const q31_t* end; ///< The sample to stop at
	const uint32_t* table;
};
#if defined(__arm__)
// The loop by hand, in an order worked out for the A9 (harness: bench/prof/eng15/filters/sched.py): the stages for the
// last sample's pair and the pair for this one run side by side, each waiting for its multiplies while the other works.
// A sample is written a pass after it's read. A buffer's first pass has the last buffer's to finish, whose output has
// gone already: strne skips it (the flags are equal on the way in then, and not on the way round). a comes in with bias
// in it.
// clang-format off
#define BROOG_LADDER_FROM_STATE \
	"sub %[y], %[u], %[s0]\n" \
	"ldr %[x], %[in]\n" \
	"ldr %[t], [%[p]], %[step]\n" \
	"smlawb %[a], %[s0], %[c01], %[a]\n" \
	"smmlar %[y], %[y], %[g], %[s0]\n" \
	"rsb %[s0], %[s0], %[y], lsl #1\n" \
	"smlawt %[a], %[s1], %[c01], %[a]\n" \
	"smmul %[x], %[t], %[x]\n" \
	"sub %[y], %[y], %[s1]\n" \
	"smlawb %[a], %[s2], %[c23], %[a]\n" \
	"smmlar %[y], %[y], %[g], %[s1]\n" \
	"smlawb %[a], %[u], %[qs], %[a]\n" \
	"smlawt %[a], %[s3], %[c23], %[a]\n" \
	"sub %[t], %[y], %[s2]\n" \
	"qdadd %[x], %[a], %[x]\n" \
	"ssat %[x], #26, %[x]\n" \
	"smmlar %[t], %[t], %[g], %[s2]\n" \
	"sub %[a], %[t], %[s3]\n" \
	"rsb %[s1], %[s1], %[y], lsl #1\n" \
	"smmlar %[a], %[a], %[g], %[s3]\n" \
	"rsb %[s2], %[s2], %[t], lsl #1\n" \
	"lsl %[t], %[x], #14\n" \
	"asr %[x], %[x], #18\n" \
	"ldr %[y], %[table]\n" \
	"ldr %[x], [%[y], %[x], lsl #2]\n" \
	"add %[t], %[t], #0x80000000\n" \
	"ldr %[y], %[out]\n" \
	"rsb %[s3], %[s3], %[a], lsl #1\n" \
	"smlawb %[x], %[t], %[x], %[x]\n" \
	"ldr %[t], %[offset]\n" \
	"smmlar %[y], %[a], %[y], %[t]\n" \
	"ssat %[y], #30, %[y]\n" \
	"ldr %[a], %[end]\n" \
	"lsl %[y], %[y], #2\n" \
	"strne %[y], [%[p], #-2*%c[step]]\n" \
	"sub %[x], %[x], %[u], lsl #2\n" \
	"smlawt %[u], %[x], %[qs], %[u]\n" \
	"cmp %[p], %[a]\n" \
	"ldr %[a], %[bias]\n"
// (counted from their inputs, the stages need a register more: qStep's)
#define BROOG_LADDER_FROM_INPUT \
	"sub %[y], %[s0], %[u]\n" \
	"ldr %[t], [%[p]], %[step]\n" \
	"smlawb %[a], %[s0], %[c01], %[a]\n" \
	"smmlar %[y], %[y], %[g], %[u]\n" \
	"ldr %[x], %[in]\n" \
	"smlawt %[a], %[s1], %[c01], %[a]\n" \
	"rsb %[s0], %[s0], %[y], lsl #1\n" \
	"ldr %[d], %[qs]\n" \
	"smmul %[x], %[t], %[x]\n" \
	"smlawb %[a], %[s2], %[c23], %[a]\n" \
	"sub %[t], %[s1], %[y]\n" \
	"smmlar %[t], %[t], %[g], %[y]\n" \
	"smlawb %[a], %[u], %[d], %[a]\n" \
	"smlawt %[a], %[s3], %[c23], %[a]\n" \
	"sub %[d], %[s2], %[t]\n" \
	"qdadd %[a], %[a], %[x]\n" \
	"ssat %[a], #26, %[a]\n" \
	"rsb %[s1], %[s1], %[t], lsl #1\n" \
	"lsl %[x], %[a], #14\n" \
	"smmlar %[d], %[d], %[g], %[t]\n" \
	"sub %[t], %[s3], %[d]\n" \
	"rsb %[s2], %[s2], %[d], lsl #1\n" \
	"ldr %[y], %[table]\n" \
	"add %[x], %[x], #0x80000000\n" \
	"asr %[a], %[a], #18\n" \
	"ldr %[y], [%[y], %[a], lsl #2]\n" \
	"smmlar %[t], %[t], %[g], %[d]\n" \
	"ldr %[d], %[out]\n" \
	"ldr %[a], %[offset]\n" \
	"smlawb %[x], %[x], %[y], %[y]\n" \
	"smmlar %[d], %[t], %[d], %[a]\n" \
	"ldr %[a], %[qs]\n" \
	"ldr %[y], %[end]\n" \
	"sub %[x], %[x], %[u], lsl #2\n" \
	"ssat %[d], #30, %[d]\n" \
	"smlawt %[u], %[x], %[a], %[u]\n" \
	"lsl %[d], %[d], #2\n" \
	"rsb %[s3], %[s3], %[t], lsl #1\n" \
	"strne %[d], [%[p], #-2*%c[step]]\n" \
	"cmp %[p], %[y]\n" \
	"ldr %[a], %[bias]\n"
// clang-format on
#endif

/// n samples (at least 1) in place on one set of coefficients, kStride apart, kick being added to the first one's way
/// into the pair. Each pass runs one sample's pair beside the stages of the one before, so the state between buffers is
/// a sample's pair without its stages. Within a buffer, a run finishes the last sample of the one before on its own
/// coefficients.
template <Pole kPole, int32_t kStride>
[[gnu::noinline]] void ladderHeld(q31_t* sample, int32_t n, State& state, const Coefs& coefs, q31_t kick,
                                  const Ends& ends) {
	Held held{ends, coefs.bias, coefs.qStep, sample + n * kStride, kPair.data() + kPairPieces / 2};
	const q31_t g = poleGain<kPole>(coefs.g);
	const uint32_t c01 = coefs.c01, c23 = coefs.c23;
	q31_t s0 = state.s[0], s1 = state.s[1], s2 = state.s[2], s3 = state.s[3], u = state.u;
	q31_t* p = sample;
#if defined(__arm__)
	constexpr int32_t kStep = kStride * static_cast<int32_t>(sizeof(q31_t));
	q31_t a = held.bias + kick, x, y;
	auto t = reinterpret_cast<q31_t>(ends.start);
	if constexpr (kPole == Pole::FROM_STATE) {
		const uint32_t qStep = held.qStep;
		asm volatile("cmp %[p], %[t]\n"
		             "1:\n" BROOG_LADDER_FROM_STATE "bne 1b\n"
		             : [s0] "+r"(s0), [s1] "+r"(s1), [s2] "+r"(s2), [s3] "+r"(s3), [u] "+r"(u), [p] "+r"(p),
		               [a] "+r"(a), [x] "=&r"(x), [y] "=&r"(y), [t] "+r"(t)
		             : [c01] "r"(c01), [c23] "r"(c23), [qs] "r"(qStep), [g] "r"(g), [bias] "m"(held.bias),
		               [table] "m"(held.table), [end] "m"(held.end), [in] "m"(held.ends.in), [out] "m"(held.ends.out),
		               [offset] "m"(held.ends.offset), [step] "i"(kStep)
		             : "cc", "memory");
	}
	else {
		q31_t d;
		asm volatile("cmp %[p], %[t]\n"
		             "1:\n" BROOG_LADDER_FROM_INPUT "bne 1b\n"
		             : [s0] "+r"(s0), [s1] "+r"(s1), [s2] "+r"(s2), [s3] "+r"(s3), [u] "+r"(u), [p] "+r"(p),
		               [a] "+r"(a), [x] "=&r"(x), [y] "=&r"(y), [t] "+r"(t), [d] "=&r"(d)
		             : [c01] "r"(c01), [c23] "r"(c23), [g] "r"(g), [qs] "m"(held.qStep), [bias] "m"(held.bias),
		               [table] "m"(held.table), [end] "m"(held.end), [in] "m"(held.ends.in), [out] "m"(held.ends.out),
		               [offset] "m"(held.ends.offset), [step] "i"(kStep)
		             : "cc", "memory");
	}
#else
	for (int32_t i = 0; i < n; i++, p += kStride) {
		const q31_t last = u;
		const q31_t arg = solve(last, s0, s1, s2, s3, c01, c23, held.qStep, held.bias + kick);
		kick = 0;
		const q31_t in = multiply_32x32_rshift32(*p, ends.in);
		u = drive(last, add_saturate(arg, add_saturate(in, in)), 0, held.qStep, held.table);
		q31_t y = stage<kPole>(last, s0, g);
		y = stage<kPole>(y, s1, g);
		y = stage<kPole>(y, s2, g);
		y = stage<kPole>(y, s3, g);
		if (p != ends.start) {
			p[-kStride] = ends.give(y);
		}
	}
#endif
	p[-kStride] = ends.give(peek<kPole>(u, s0, s1, s2, s3, g));
	state = {{s0, s1, s2, s3}, u};
}

/// What the ladder needs inside the voice FEEDBACK loop. There the next sample waits for this one's output, so that
/// comes straight from the pair's: a share of it, and a sum of what the stages hold, worked out while the feedback goes
/// round. Half scale: 1 = 2^27.
struct Loop {
	q31_t offset;        ///< Half the output's
	int32_t stride;      ///< bytes
	q31_t gain;          ///< FEEDBACK's, 1 = 2^29
	const int16_t* tanh; ///< FEEDBACK's clip: tanHSmall's middle
	const q31_t* end;
	uint32_t pass;     ///< The fed back signal's gain, and the pair's output's share of the last stage
	uint32_t e01, e23; ///< The integrators' shares of it
	uint32_t loopStep; ///< The last stage's share of the pair's next input, and the Newton step
	q31_t g;           ///< as poleGain<>()
	q31_t bias;
	uint32_t inOut;
	const uint32_t* table;
	/// The integrators' share of the last stage
	[[nodiscard]] q31_t held(const State& state) const {
		return addMulHigh(addMulLow(addMulHigh(mulLow(state.s[0], e01), state.s[1], e01), state.s[2], e23), state.s[3],
		                  e23);
	}
	/// The pair's output for a sample (with the feedback in it already)
	[[nodiscard]] q31_t next(const State& state, q31_t sample) const {
		const q31_t in = mulLow(sample, inOut);
		const q31_t arg = bias + (mulLow(addMulHigh(held(state), state.u, pass), loopStep) << 1);
		return drive(state.u, arg, add_saturate(in, in), loopStep, table);
	}
	/// A sample out, from the last stage's
	[[nodiscard]] q31_t out(q31_t half) const { return lshiftAndSaturate<3>(addMulHigh(offset, half, inOut)); }
};

/// The stages after u, moving on. Back comes the last one's output.
template <Pole kPole>
q31_t runStages(State& state, q31_t g) {
	q31_t y = stage<kPole>(state.u, state.s[0], g);
	y = stage<kPole>(y, state.s[1], g);
	y = stage<kPole>(y, state.s[2], g);
	return stage<kPole>(y, state.s[3], g);
}

/// The ladder on one set of coefficients inside the feedback loop, up to its end: from a sample's pair, the stages not
/// yet moved on for it, to the last sample's
#if defined(__arm__)
// clang-format off
#define BROOG_FROM_STATE(in, s) "sub %[d], " in ", " s "\n smmlar %[y], %[d], %[g], " s "\n"
#define BROOG_FROM_INPUT(in, s) "sub %[d], " s ", " in "\n smmlar %[y], %[d], %[g], " in "\n"
#define BROOG_FEEDBACK_LOOP(STAGE) \
	asm volatile("1:\n" \
	             "ldr %[x], %[pass]\n" \
	             "smlawt %[t], %[u], %[x], %[S]\n" \
	             STAGE("%[u]", "%[s0]") \
	             "ldr %[a], %[self]\n" \
	             "ldr %[x], %[inOut]\n" \
	             "ldr %[a], [%[a]]\n" \
	             "sub %[dc], %[dc], %[dc], asr #7\n" \
	             "smlawt %[t], %[t], %[x], %[a]\n" \
	             "rsb %[s0], %[s0], %[y], lsl #1\n" \
	             STAGE("%[y]", "%[s1]") \
	             "ssat %[t], #29, %[t]\n" \
	             "ldr %[d], %[e01]\n" \
	             "lsl %[t], %[t], #3\n" \
	             "ldr %[x], %[self]\n" \
	             "smulwb %[S], %[s0], %[d]\n" \
	             "rsb %[s1], %[s1], %[y], lsl #1\n" \
	             "add %[dc], %[dc], %[t], asr #7\n" \
	             "ldr %[a], [%[x], #4]\n" \
	             "smlawt %[S], %[s1], %[d], %[S]\n" \
	             STAGE("%[y]", "%[s2]") \
	             "str %[t], [%[p]], %[a]\n" \
	             "ldr %[a], [%[x], #8]\n" \
	             "sub %[t], %[t], %[dc]\n" \
	             "ldr %[x], [%[x], #12]\n" \
	             "smmul %[t], %[t], %[a]\n" \
	             "ldr %[d], %[e23]\n" \
	             "rsb %[s2], %[s2], %[y], lsl #1\n" \
	             "smlawb %[S], %[s2], %[d], %[S]\n" \
	             STAGE("%[y]", "%[s3]") \
	             "ssat %[t], #27, %[t]\n" \
	             "ldr %[d], %[e23]\n" \
	             "asr %[a], %[t], #19\n" \
	             "ubfx %[t], %[t], #4, #15\n" \
	             "add %[x], %[x], %[a], lsl #1\n" \
	             "ldrsh %[a], [%[x]]\n" \
	             "ldrsh %[x], [%[x], #2]\n" \
	             "rsb %[s3], %[s3], %[y], lsl #1\n" \
	             "sub %[x], %[x], %[a]\n" \
	             "smlawt %[S], %[s3], %[d], %[S]\n" \
	             "smulbb %[x], %[x], %[t]\n" \
	             "ldr %[y], %[pass]\n" \
	             "add %[t], %[x], %[a], lsl #15\n" \
	             "smlawt %[a], %[u], %[y], %[S]\n" \
	             "ldr %[x], [%[p]]\n" \
	             "ldr %[d], %[inOut]\n" \
	             "smulwb %[t], %[t], %[y]\n" \
	             "ldr %[y], %[loopStep]\n" \
	             "smulwb %[x], %[x], %[d]\n" \
	             "smulwb %[a], %[a], %[y]\n" \
	             "ldr %[d], %[bias]\n" \
	             "add %[x], %[t], %[x], lsl #1\n" \
	             "ldr %[t], %[table]\n" \
	             "add %[a], %[d], %[a], lsl #1\n" \
	             "qadd %[a], %[a], %[x]\n" \
	             "ssat %[a], #26, %[a]\n" \
	             "asr %[x], %[a], #18\n" \
	             "lsl %[a], %[a], #14\n" \
	             "ldr %[t], [%[t], %[x], lsl #2]\n" \
	             "add %[a], %[a], #0x80000000\n" \
	             "ldr %[x], %[self]\n" \
	             "smlawb %[a], %[a], %[t], %[t]\n" \
	             "ldr %[x], [%[x], #16]\n" \
	             "sub %[a], %[a], %[u], lsl #2\n" \
	             "cmp %[p], %[x]\n" \
	             "smlawt %[u], %[a], %[y], %[u]\n" \
	             "bne 1b\n" \
	             : [s0] "+r"(s0), [s1] "+r"(s1), [s2] "+r"(s2), [s3] "+r"(s3), [u] "+r"(u), [p] "+r"(sample), \
	               [dc] "+r"(dc), [S] "+r"(sum), [t] "=&r"(t), [a] "=&r"(a), [x] "=&r"(x), [y] "=&r"(y), [d] "=&r"(d) \
	             : [g] "r"(g), [pass] "m"(c.pass), [e01] "m"(c.e01), [e23] "m"(c.e23), [loopStep] "m"(c.loopStep), \
	               [bias] "m"(c.bias), [inOut] "m"(c.inOut), [table] "m"(c.table), [self] "m"(self) \
	             : "cc", "memory")
// clang-format on

template <Pole kPole>
[[gnu::noinline]] void ladderFeedback(q31_t* sample, State& state, FeedbackChannel& fb, const Loop& loop) {
	const Loop c = loop; // (on the stack, where it takes no register)
	static_assert(offsetof(Loop, stride) == 4 && offsetof(Loop, gain) == 8 && offsetof(Loop, tanh) == 12
	              && offsetof(Loop, end) == 16);
	const Loop* const self = &c;
	q31_t s0 = state.s[0], s1 = state.s[1], s2 = state.s[2], s3 = state.s[3], u = state.u;
	q31_t dc = fb.dc, sum = c.held(state), t, a, x, y, d;
	const q31_t g = c.g;
	if constexpr (kPole == Pole::FROM_STATE) {
		BROOG_FEEDBACK_LOOP(BROOG_FROM_STATE);
	}
	else {
		BROOG_FEEDBACK_LOOP(BROOG_FROM_INPUT);
	}
	state = {{s0, s1, s2, s3}, u};
	fb.dc = dc;
}
#else
template <Pole kPole>
void ladderFeedback(q31_t* sample, State& state, FeedbackChannel& fb, const Loop& c) {
	while (sample != c.end) {
		*sample = fb.out(c.out(addMulHigh(c.held(state), state.u, c.pass)));
		sample += c.stride / static_cast<int32_t>(sizeof(q31_t));
		(void)runStages<kPole>(state, c.g);
		state.u = c.next(state, fb.in(*sample, c.gain));
	}
}
#endif

/// The channel's gains, the same all buffer. The loops work on the pair's input and the last stage: these take samples
/// there and back.
constexpr int32_t kLongest = 128;
struct alignas(16) Work {
	q31_t before[4]; ///< (the last: the word the ladder wants in front)
	q31_t at[kLongest + 4];
};
struct Levels {
	q31_t in, out, offset;
	/// The sample's share of the pair's input
	template <int32_t kChannels>
	void take(const q31_t* sample, Work* to, int32_t n) const {
		fours(n, [&](int32_t i) __attribute__((always_inline)) {
			if constexpr (kChannels == 1) {
				vst1q_s32(to[0].at + i, vqdmulhq_n_s32(vld1q_s32(sample + i), in));
			}
			else {
				const int32x4x2_t x = vld2q_s32(sample + i * 2);
				vst1q_s32(to[0].at + i, vqdmulhq_n_s32(x.val[0], in));
				vst1q_s32(to[1].at + i, vqdmulhq_n_s32(x.val[1], in));
			}
		});
		for (int32_t i = 0; n < 4 && i < n; i++) {
			for (int32_t c = 0; c < kChannels; c++) {
				to[c].at[i] = multiply_32x32_rshift32(sample[i * kChannels + c], in) << 1;
			}
		}
	}
	/// The output, off its rest
	template <int32_t kChannels>
	void give(q31_t* sample, const Work* from, int32_t n) const {
		const int32x4_t rest = vdupq_n_s32(offset * 4);
		auto level = [&](const q31_t* x) __attribute__((always_inline)) {
			return vqaddq_s32(vqshlq_n_s32(vqrdmulhq_n_s32(vld1q_s32(x), out), 1), rest);
		};
		fours(n, [&](int32_t i) __attribute__((always_inline)) {
			if constexpr (kChannels == 1) {
				vst1q_s32(sample + i, level(from[0].at + i));
			}
			else {
				const int32x4x2_t x = {level(from[0].at + i), level(from[1].at + i)};
				vst2q_s32(sample + i * 2, x);
			}
		});
		for (int32_t i = 0; n < 4 && i < n; i++) {
			for (int32_t c = 0; c < kChannels; c++) {
				vst1q_lane_s32(sample + i * kChannels + c, level(from[c].at + i), 0);
			}
		}
	}

private:
	/// Every four of n, the last ending where n does (so over some of the one before's)
	[[gnu::always_inline]] static void fours(int32_t n, auto four) {
		int32_t i = 0;
		for (; i + 4 <= n; i += 4) {
			four(i);
		}
		if (i != n && n >= 4) {
			four(n - 4);
		}
	}
};

/// What a sample needs with its own cutoff (FILTER MOD). Here the stages run first and what the pair is fed back is
/// summed from their integrators after, as T = s3 + g (s2 + g (s1 + g s0)): four numbers to work out a sample, where
/// Coefs' shares would take six and three times the arithmetic.
struct Swept {
	q31_t g;     ///< A stage's gain, 1 = 2^32 (FROM_STATE) or 2^31 (EITHER)
	q31_t back;  ///< T's share of the pair's input (taken off), 1 = 2^27
	q31_t ahead; ///< and the pair's last output's, 1 = 2^27
	q31_t step;  ///< The Newton step, 1 = 2^30
};
/// One sample's stages for the pair's last output, then the pair for the next one. Back comes the last stage's output.
template <Pole kPole>
[[gnu::always_inline]] inline q31_t sweptPass(State& at, q31_t in, const Swept& c, q31_t bias, const uint32_t* table) {
	auto& [s, u] = at;
	q31_t y = stage<kPole>(u, s[0], c.g);
	y = stage<kPole>(y, s[1], c.g);
	y = stage<kPole>(y, s[2], c.g);
	y = stage<kPole>(y, s[3], c.g);
	q31_t t;
	if constexpr (kPole == Pole::FROM_STATE) {
		t = multiply_accumulate_32x32_rshift32_rounded(s[1], s[0], c.g);
		t = multiply_accumulate_32x32_rshift32_rounded(s[2], t, c.g);
		t = multiply_accumulate_32x32_rshift32_rounded(s[3], t, c.g);
		t = multiply_32x32_rshift32_rounded(t, c.back);
	}
	else {
		// (at half scale: with the cutoff this high it can pass the integrators' room)
		t = (s[1] >> 1) + multiply_32x32_rshift32_rounded(s[0], c.g);
		t = (s[2] >> 1) + (multiply_32x32_rshift32_rounded(t, c.g) << 1);
		t = (s[3] >> 1) + (multiply_32x32_rshift32_rounded(t, c.g) << 1);
		t = multiply_32x32_rshift32_rounded(t, c.back) << 1;
	}
	const q31_t arg = bias - multiply_32x32_rshift32_rounded(u, c.ahead) - t;
	const q31_t to = pairOf(add_saturate(arg, in), table);
	u = multiply_accumulate_32x32_rshift32_rounded(u, to - (u << 2), c.step);
	return y;
}
/// n samples (at least 1) in place, from the pair's input to the last stage, as ladderHeld() but each pass on the
/// coefficients of the sample before, from coefs[-1], and with a word in front of the samples for the first pass's
/// output to go to
template <Pole kPole>
[[gnu::noinline]] void ladderSwept(q31_t* sample, int32_t n, State& state, q31_t bias, const Swept* coefs) {
	const uint32_t* const table = kPair.data() + kPairPieces / 2;
#if defined(__arm__)
	if constexpr (kPole == Pole::FROM_STATE) {
		const q31_t* const end = --sample + n;
		const Swept* c = coefs - 1;
		q31_t s0 = state.s[0], s1 = state.s[1], s2 = state.s[2], s3 = state.s[3], u = state.u;
		q31_t a, x, y, t, g;
		asm volatile("1:\n"
		             "ldr %[g], [%[c]], #16\n"
		             "sub %[y], %[u], %[s0]\n"
		             "ldr %[x], [%[c], #-8]\n"
		             "smmlar %[y], %[y], %[g], %[s0]\n"
		             "ldr %[a], %[bias]\n"
		             "rsb %[s0], %[s0], %[y], lsl #1\n"
		             "sub %[y], %[y], %[s1]\n"
		             "smmlsr %[a], %[u], %[x], %[a]\n"
		             "smmlar %[y], %[y], %[g], %[s1]\n"
		             "ldr %[x], [%[p], #4]\n"
		             "rsb %[s1], %[s1], %[y], lsl #1\n"
		             "sub %[y], %[y], %[s2]\n"
		             "smmlar %[t], %[s0], %[g], %[s1]\n"
		             "smmlar %[y], %[y], %[g], %[s2]\n"
		             "rsb %[s2], %[s2], %[y], lsl #1\n"
		             "sub %[y], %[y], %[s3]\n"
		             "smmlar %[t], %[t], %[g], %[s2]\n"
		             "smmlar %[y], %[y], %[g], %[s3]\n"
		             "rsb %[s3], %[s3], %[y], lsl #1\n"
		             "str %[y], [%[p]], #4\n"
		             "smmlar %[t], %[t], %[g], %[s3]\n"
		             "ldr %[y], [%[c], #-12]\n"
		             "ldr %[g], [%[c], #-4]\n"
		             "smmlsr %[a], %[t], %[y], %[a]\n"
		             "ldr %[y], %[end]\n"
		             "qadd %[a], %[a], %[x]\n"
		             "cmp %[p], %[y]\n"
		             "ssat %[a], #26, %[a]\n"
		             "asr %[t], %[a], #18\n"
		             "lsl %[a], %[a], #14\n"
		             "ldr %[t], [%[table], %[t], lsl #2]\n"
		             "add %[a], %[a], #0x80000000\n"
		             "smlawb %[a], %[a], %[t], %[t]\n"
		             "sub %[a], %[a], %[u], lsl #2\n"
		             "smmlar %[u], %[a], %[g], %[u]\n"
		             "bne 1b\n"
		             : [s0] "+r"(s0), [s1] "+r"(s1), [s2] "+r"(s2), [s3] "+r"(s3), [u] "+r"(u), [p] "+r"(sample),
		               [c] "+r"(c), [a] "=&r"(a), [x] "=&r"(x), [y] "=&r"(y), [t] "=&r"(t), [g] "=&r"(g)
		             : [bias] "m"(bias), [table] "r"(table), [end] "m"(end)
		             : "cc", "memory");
		*sample = peek<kPole>(u, s0, s1, s2, s3, c->g);
		state = {{s0, s1, s2, s3}, u};
		return;
	}
#endif
	State at = state;
	for (int32_t i = 0; i < n; i++) {
		const q31_t in = sample[i];
		sample[i - 1] = sweptPass<kPole>(at, in, coefs[i - 1], bias, table);
	}
	sample[n - 1] = peek<kPole>(at.u, at.s[0], at.s[1], at.s[2], at.s[3], coefs[n - 1].g);
	state = at;
}
/// The same inside the voice FEEDBACK loop, coefs[-1] being the last buffer's last
void ladderFeedbackEach(q31_t* sample, int32_t n, int32_t stride, State& state, FeedbackChannel& fb, q31_t gain,
                        uint32_t inOut, q31_t offset, q31_t bias, const Swept* coefs) {
	constexpr Pole kPole = Pole::EITHER;
	const uint32_t* const table = kPair.data() + kPairPieces / 2;
	for (int32_t i = 0; i < n; i++) {
		const q31_t in = mulLow(fb.in(*sample, gain), inOut);
		(void)sweptPass<kPole>(state, add_saturate(in, in), coefs[i - 1], bias, table);
		const q31_t y = peek<kPole>(state.u, state.s[0], state.s[1], state.s[2], state.s[3], coefs[i].g);
		*sample = fb.out(lshiftAndSaturate<2>(addMulHigh(offset, y, inOut)));
		sample += stride;
	}
}

/// The same on one set for the buffer
template <Pole kPole>
void ladderFeedbackHeld(q31_t* sample, int32_t n, int32_t stride, State& state, FeedbackChannel& fb, Loop& c) {
	c.g = poleGain<kPole>(c.g);
	c.stride = stride * static_cast<int32_t>(sizeof(q31_t));
	c.end = sample + (n - 1) * stride;
	(void)runStages<kPole>(state, c.g); // (the last buffer's last)
	state.u = c.next(state, fb.in(*sample, c.gain));
	if (n > 1) {
		ladderFeedback<kPole>(sample, state, fb, c);
	}
	q31_t* const last = sample + (n - 1) * stride;
	*last = fb.out(c.out(addMulHigh(c.held(state), state.u, c.pass)));
}

/// The coefficients part way from one buffer's to the next: part j of 2^shift
Coefs between(const Coefs& a, const Coefs& b, int32_t j, int32_t shift) {
	auto two = [&](uint32_t from, uint32_t to) {
		auto mid = [&](int32_t x, int32_t y) { return x + (((y - x) * j) >> shift); };
		const auto low = static_cast<uint32_t>(mid(static_cast<int16_t>(from), static_cast<int16_t>(to)));
		const auto high = static_cast<uint32_t>(mid(static_cast<int32_t>(from) >> 16, static_cast<int32_t>(to) >> 16));
		return (high << 16) | (low & 0xFFFFu);
	};
	return {two(a.c01, b.c01), two(a.c23, b.c23), two(a.qStep, b.qStep), a.g + ((b.g - a.g) >> shift) * j, b.bias};
}

/// The Deluge's cutoff as where this one rings: pi f / fs, 1.44 being 2^31 (instantTan()'s table)
[[gnu::always_inline]] inline int32_t ringOf(q31_t frequency) {
	return std::max<int32_t>(lshiftAndSaturate<5>(frequency), 14916);
}

/// Eight floats, worked side by side: each half's sums wait less when the other's go in between
struct Eight {
	float32x4_t a, b;
	[[gnu::always_inline]] static Eight load(const float* from) { return {vld1q_f32(from), vld1q_f32(from + 4)}; }
	[[gnu::always_inline]] Eight operator+(float32x4_t x) const { return {vaddq_f32(a, x), vaddq_f32(b, x)}; }
	[[gnu::always_inline]] Eight operator-(float32x4_t x) const { return {vsubq_f32(a, x), vsubq_f32(b, x)}; }
	[[gnu::always_inline]] Eight operator-(Eight x) const { return {vsubq_f32(a, x.a), vsubq_f32(b, x.b)}; }
	[[gnu::always_inline]] Eight operator*(Eight x) const { return {vmulq_f32(a, x.a), vmulq_f32(b, x.b)}; }
	template <int32_t kLane>
	[[gnu::always_inline]] Eight times(float32x2_t x) const {
		return {vmulq_lane_f32(a, x, kLane), vmulq_lane_f32(b, x, kLane)};
	}
	/// this + x * y
	[[gnu::always_inline]] Eight plus(Eight x, Eight y) const { return {vmlaq_f32(a, x.a, y.a), vmlaq_f32(b, x.b, y.b)}; }
	/// 1 over it
	[[gnu::always_inline]] Eight over() const {
		const Eight r{vrecpeq_f32(a), vrecpeq_f32(b)};
		return r * Eight{vrecpsq_f32(a, r.a), vrecpsq_f32(b, r.b)};
	}
	/// Keep the compiler from folding sums made to round
	[[gnu::always_inline]] void hold() { asm("" : "+w"(a), "+w"(b)); }
};

constexpr int32_t kSweep = 64; ///< The longest run sweep() takes
/// A corner's stage gains from FILTER MOD's octaves off it, and the rest of the coefficients from those (BroogFilter's
/// corner()), eight at a time
struct Gains {
	float32x4_t nearest, fifteen, top, p0, p1, p2;
	float32x2_t with;
	float32x4_t most = vdupq_n_f32(0.f);
	[[gnu::always_inline]] explicit Gains(float corner) {
		alignas(16) static constexpr float kNumbers[6][4] = {
		    {12582912.f, 12582912.f, 12582912.f, 12582912.f}, // 1.5 x 2^23
		    {15.f, 15.f, 15.f, 15.f},
		    {kTopCorner, kTopCorner, kTopCorner, kTopCorner},
		    {0.99992807f, 0.99992807f, 0.99992807f, 0.99992807f},
		    {0.69326099f, 0.69326099f, 0.69326099f, 0.69326099f},
		    {0.24261126f, 0.24261126f, 0.24261126f, 0.24261126f},
		};
		const float* from = kNumbers[0];
		asm("" : "+r"(from)); // (loaded, not made again every pass)
		nearest = vld1q_f32(from), fifteen = vld1q_f32(from + 4), top = vld1q_f32(from + 8);
		p0 = vmulq_n_f32(vld1q_f32(from + 12), corner);
		p1 = vmulq_n_f32(vld1q_f32(from + 16), corner);
		p2 = vmulq_n_f32(vld1q_f32(from + 20), corner);
		with = float32x2_t{6.f, 0.05517165f * corner};
	}
	[[gnu::always_inline]] Eight of(Eight x) {
		// 2^x from the nearest whole octave (0.13 cents), the corner in it
		Eight whole = x + nearest;
		whole.hold();
		const int32x4_t upA = vshlq_n_s32(vreinterpretq_s32_f32(whole.a), 23);
		const int32x4_t upB = vshlq_n_s32(vreinterpretq_s32_f32(whole.b), 23);
		whole = whole - nearest;
		whole.hold();
		const Eight f = x - whole;
		Eight p{vmlaq_lane_f32(p2, f.a, with, 1), vmlaq_lane_f32(p2, f.b, with, 1)};
		p = Eight{p1, p1}.plus(p, f);
		p = Eight{p0, p0}.plus(p, f);
		const Eight w{
		    vminq_f32(vreinterpretq_f32_s32(vaddq_s32(vreinterpretq_s32_f32(p.a), upA)), top),
		    vminq_f32(vreinterpretq_f32_s32(vaddq_s32(vreinterpretq_s32_f32(p.b), upB)), top),
		};
		// g = G / (1 + G), G being tan's Pade form
		const Eight w2 = w * w;
		const Eight num = w * Eight{vsubq_f32(fifteen, w2.a), vsubq_f32(fifteen, w2.b)};
		Eight den = num + fifteen;
		den = {vmlsq_lane_f32(den.a, w2.a, with, 0), vmlsq_lane_f32(den.b, w2.b, with, 0)};
		const Eight g = num * den.over();
		most = vmaxq_f32(vmaxq_f32(most, g.a), g.b);
		return g;
	}
	/// Whether any was a half or more
	[[nodiscard]] [[gnu::always_inline]] bool wide() const {
		const float32x2_t any = vmax_f32(vget_low_f32(most), vget_high_f32(most));
		return vget_lane_s32(vreinterpret_s32_f32(vpmax_f32(any, any)), 0) >= std::bit_cast<int32_t>(0.5f);
	}
};
struct Rest {
	float32x4_t one = vdupq_n_f32(1.f);
	float32x2_t with;
	[[gnu::always_inline]] Rest(float loop, bool wide) : with{loop, wide ? 0.5f : 1.f} {
		asm("" : "+w"(one), "+w"(with));
	}
	[[gnu::always_inline]] void of(Eight g, Swept* to) const {
		const Eight kh = Eight{vsubq_f32(one, g.a), vsubq_f32(one, g.b)}.times<0>(with);
		const Eight g2 = g * g;
		const Eight kg4 = (g2 * g2).times<0>(with);
		const Eight step = (kg4 + one).over(); // 1 / (1 + k g^4)
		const Eight own = g.times<1>(with);
		auto four = [](float32x4_t g, float32x4_t kh, float32x4_t kg4, float32x4_t step, q31_t* at) {
			vst4q_s32(at, (int32x4x4_t{vcvtq_n_s32_f32(g, 32), vcvtq_n_s32_f32(kh, 27), vcvtq_n_s32_f32(kg4, 27),
			                           vcvtq_n_s32_f32(step, 30)}));
		};
		four(own.a, kh.a, kg4.a, step.a, &to[0].g);
		four(own.b, kh.b, kg4.b, step.b, &to[4].g);
	}
};
/// The coefficients for a corner a sample, FILTER MOD's octaves off the one given, with the loop gain (octaves and to
/// have room for a whole eight at the end), a stage's gain with 1 = 2^31 or, if not wide, 2^32. Back comes whether any
/// was a half or more, which only wide takes.
[[gnu::noinline]] bool sweep(Swept* to, int32_t count, const float* octaves, float corner, float loop, bool wide) {
	alignas(16) float gains[kSweep];
	Gains first{corner};
	for (int32_t i = 0; i < count; i += 8) {
		const Eight g = first.of(Eight::load(octaves + i));
		vst1q_f32(gains + i, g.a);
		vst1q_f32(gains + i + 4, g.b);
	}
	const Rest rest{loop, wide};
	for (int32_t i = 0; i < count; i += 8) {
		rest.of(Eight::load(gains + i), to + i);
	}
	return first.wide();
}
/// The same with octaves for every four samples (and one more after), worked out for each or, kEight, for each two's
/// mean, and straight lines from one's middle to the next's
template <bool kEight>
[[gnu::noinline]] bool sweepCoarse(Swept* to, int32_t count, const float* octaves, float corner, float loop,
                                   bool wide) {
	alignas(16) Swept at[kSweep / 4 + 1];
	const int32_t points = kEight ? (count + 7) >> 3 : (count + 3) >> 2;
	alignas(16) static constexpr float kNumbers[6][4] = {
	    {12582912.f, 12582912.f, 12582912.f, 12582912.f}, // 1.5 x 2^23
	    {15.f, 15.f, 15.f, 15.f},
	    {kTopCorner, kTopCorner, kTopCorner, kTopCorner},
	    {0.99992807f, 0.69326099f, 0.24261126f, 0.05517165f},
	};
	const float32x4_t nearest = vld1q_f32(kNumbers[0]), fifteen = vld1q_f32(kNumbers[1]);
	const float32x4_t top = vld1q_f32(kNumbers[2]), law = vmulq_n_f32(vld1q_f32(kNumbers[3]), corner);
	const float32x4_t one = vdupq_n_f32(1.f);
	const float32x2_t with = {loop, wide ? 0.5f : 1.f};
	float32x4_t most = vdupq_n_f32(0.f);
	q31_t* next = &at[0].g;
	for (int32_t i = 0; i < points; i += 4) {
		float32x4_t x = vld1q_f32(octaves);
		octaves += 4;
		if constexpr (kEight) {
			const float32x4_t y = vld1q_f32(octaves);
			octaves += 4;
			x = vcombine_f32(vpadd_f32(vget_low_f32(x), vget_high_f32(x)), vpadd_f32(vget_low_f32(y), vget_high_f32(y)));
			x = vmulq_n_f32(x, 0.5f);
		}
		// (as Gains and Rest, four at a time)
		float32x4_t whole = vaddq_f32(x, nearest);
		asm("" : "+w"(whole));
		const int32x4_t up = vshlq_n_s32(vreinterpretq_s32_f32(whole), 23);
		whole = vsubq_f32(whole, nearest);
		asm("" : "+w"(whole));
		const float32x4_t f = vsubq_f32(x, whole);
		float32x4_t p = vmlaq_lane_f32(vdupq_lane_f32(vget_high_f32(law), 0), f, vget_high_f32(law), 1);
		p = vmlaq_f32(vdupq_lane_f32(vget_low_f32(law), 1), p, f);
		p = vmlaq_f32(vdupq_lane_f32(vget_low_f32(law), 0), p, f);
		const float32x4_t w = vminq_f32(vreinterpretq_f32_s32(vaddq_s32(vreinterpretq_s32_f32(p), up)), top);
		const float32x4_t w2 = vmulq_f32(w, w);
		const float32x4_t num = vmulq_f32(w, vsubq_f32(fifteen, w2));
		const float32x4_t den = vmlsq_n_f32(vaddq_f32(num, fifteen), w2, 6.f);
		float32x4_t r = vrecpeq_f32(den);
		const float32x4_t g = vmulq_f32(num, vmulq_f32(r, vrecpsq_f32(den, r)));
		most = vmaxq_f32(most, g);
		const float32x4_t kh = vmulq_lane_f32(vsubq_f32(one, g), with, 0);
		const float32x4_t g2 = vmulq_f32(g, g);
		const float32x4_t kg4 = vmulq_lane_f32(vmulq_f32(g2, g2), with, 0);
		const float32x4_t back = vaddq_f32(kg4, one);
		r = vrecpeq_f32(back);
		r = vmulq_f32(r, vrecpsq_f32(back, r));
		vst4q_s32(next, (int32x4x4_t{vcvtq_n_s32_f32(vmulq_lane_f32(g, with, 1), 32), vcvtq_n_s32_f32(kh, 27),
		                             vcvtq_n_s32_f32(kg4, 27), vcvtq_n_s32_f32(r, 30)}));
		next += 16;
	}
	const q31_t* from = &at[0].g;
	vst1q_s32(&at[points].g, vld1q_s32(&at[points - 1].g));
	q31_t* out = &to->g;
	int32x4_t here = vld1q_s32(from), x = here;
	for (int32_t left = points; left > 0; left--) {
		from += 4;
		const int32x4_t after = vld1q_s32(from), mid = vhaddq_s32(here, after);
		const int32x4_t by = vshrq_n_s32(vsubq_s32(mid, x), kEight ? 3 : 2);
		x = vsraq_n_s32(x, by, 1);
		for (int32_t half = kEight ? 2 : 1; half > 0; half--) {
			const int32x4_t second = vaddq_s32(x, by), third = vaddq_s32(second, by), fourth = vaddq_s32(third, by);
			vst1q_s32(out, x);
			vst1q_s32(out + 4, second);
			vst1q_s32(out + 8, third);
			vst1q_s32(out + 12, fourth);
			out += 16;
			x = vaddq_s32(fourth, by);
		}
		x = mid;
		here = after;
	}
	const float32x2_t any = vmax_f32(vget_low_f32(most), vget_high_f32(most));
	return vget_lane_s32(vreinterpret_s32_f32(vpmax_f32(any, any)), 0) >= std::bit_cast<int32_t>(0.5f);
}
/// How FILTER MOD's octaves came, and so which
[[gnu::always_inline]] inline auto sweepFor(const drum_synth::broog::FilterFm& fm) {
	return !fm.coarse ? sweep : fm.slower ? sweepCoarse<true> : sweepCoarse<false>;
}
} // namespace

float BroogFilter::ladderCorner() const {
	return static_cast<float>(ringOf(lastFrequency_)) * cornerPerRing_;
}

q31_t BroogFilter::outOffset() const {
	return -mulHigh(rest_, static_cast<uint32_t>(out_));
}

// The stage gain (tan's Pade form n / d, as CA-72, as G / (1 + G) = n / (n + d)) and the Newton step's
// 1 / (1 + k g^4), on one divide.
void BroogFilter::corner(float w) {
	w = vget_lane_f32(vmin_f32(vdup_n_f32(w), vdup_n_f32(kTopCorner)), 0);
	const float w2 = w * w;
	const float num = w * (15.f - w2);
	const float den = (15.f - 6.f * w2) + num;
	const float num2 = num * num, den2 = den * den;
	const float den4 = den2 * den2;
	const float e = den4 + k_ * (num2 * num2);
	const float round = 1.f / (den * e);
	const float g = num * e * round;
	const float g2 = g * g;
	// The fed back output next sample is k (1 - g) (g^3 s0 + g^2 s1 + g s2 + s3), the integrators being what this
	// sample's stages will leave: 2y - s each. In terms of what they hold now and the pair's output, with h = 1 - g:
	const float kh = -k_ * kShare * ((den - num) * e * round);
	const float h = 1.f - g;
	const float khg = kh * g, khg2 = khg * g;
	const float rest = static_cast<float>(rest_) * (1.f / kStageUnit);
	alignas(16) const float f[8] = {khg2 * g * (8.f * h - 1.f),
	                                khg2 * (6.f * h - 1.f),
	                                khg * (4.f * h - 1.f),
	                                kh * (2.f * h - 1.f),
	                                -k_ * kShare * (g2 * g2) * (8.f * h + 1.f),
	                                den4 * den * round * 1073709056.f,
	                                g * 2147450880.f,
	                                (k_ * rest + kBias * invTop_) * kArgUnit};
	// (the ladder keeps the top 16 bits of all but the last two)
	const int32x4_t shares = vcvtq_s32_f32(vld1q_f32(f)), others = vcvtq_s32_f32(vld1q_f32(f + 4));
	static_assert(offsetof(Coefs, qStep) == 8 && offsetof(Coefs, bias) == offsetof(Coefs, g) + 4);
	vst1q_s16(reinterpret_cast<int16_t*>(&now_), vcombine_s16(vrshrn_n_s32(shares, 16), vrshrn_n_s32(others, 16)));
	vst1_s32(&now_.g, vget_high_s32(others));
}

// The pair's limit moves with DRIVE, and with the cutoff once it rings. The channels run against it, so they move too:
// the output stays where it was.
void BroogFilter::retop(float top) {
	const float invTop = 1.f / top;
	const float ratio = top_ * invTop;
	const float b = kBias * invTop, b2 = b * b;
	const float rest = b * (1.f - b2 * (0.2962963f - b2 * 0.0987654f)); // pairTanh(b), b being about 0.1
	const float move = rest * kStageUnit - static_cast<float>(rest_) * ratio;
	top_ = top;
	invTop_ = invTop;
	rest_ = static_cast<q31_t>(rest * kStageUnit);
	if (!primed_) {
		// Nothing in it yet: at rest
		l = r = {{rest_, rest_, rest_, rest_}, rest_};
		return;
	}
	for (State* st : {&l, &r}) {
		for (q31_t& s : st->s) {
			s = static_cast<q31_t>(static_cast<float>(s) * ratio + move);
		}
		st->u = std::clamp<q31_t>(static_cast<q31_t>(static_cast<float>(st->u) * ratio + move), -268400000, 268400000);
	}
}

q31_t BroogFilter::setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain) {
	(void)mode;
	const bool knobs = !cached_ || resonance != lastResonance_ || morph != lastMorph_;
	const q31_t move = std::abs(frequency - lastFrequency_);
	jump_ = move >= (lastFrequency_ >> 3);
	// A small move can wait for the next buffer; a jump (a fast envelope) can't
	if (!knobs && (move == 0 || (since_ < kHold && !jump_))) {
		return filterGain;
	}
	since_ = 0;
	dirty_ = true;
	if (!cached_ || morph != lastMorph_) {
		// DRIVE (the morph knob, 0 to 1): up to 24 dB into the pair, its limit lowered as the circuit's every stage
		// holds a driven input. About a third of it taken back off after, so it grows louder as it saturates.
		const float drive = static_cast<float>(std::max<q31_t>(morph, 0)) * (1.f / k2p31);
		driveTop_ = exp2f(4.f * drive * kDriveCeiling);
		driveIn_ = exp2f(4.f * drive) * (kPairDrive / kUnit * kArgUnit * 0.5f * 65536.f * 65536.f);
		driveOut_ = exp2f(-1.4f * drive) * (kUnit / kPairDrive / kStageUnit * 0.25f * 65536.f * 65536.f);
	}
	cached_ = true;
	lastFrequency_ = frequency;
	lastResonance_ = resonance;
	lastMorph_ = morph;

	const int32_t f = ringOf(frequency);
	// The laws below bend slowly: within a hundredth of the cutoff they were read at (15 cents), they stand
	if (!knobs && std::abs(frequency - lawFrequency_) < (lawFrequency_ >> 7)) {
		return filterGain;
	}
	lawFrequency_ = frequency;
	// Its octave above 1 Hz: the top bit's place, and a curve through the rest (within 0.0002)
	const int32_t zeros = __builtin_clz(f);
	const float m = static_cast<float>((static_cast<uint32_t>(f) << zeros) & 0x7FFFFFFFu) * (1.f / k2p31);
	constexpr float kTopOctave = 13.3030637f; // log2(1.44 / 2 x 44100 / pi)
	const float log2Hz = kTopOctave + 1.f - static_cast<float>(zeros)
	                     + m * (1.4380733f + m * (-0.6747669f + m * (0.3170013f + m * -0.0803076f)));

	// The laws at this cutoff
	const float place = vget_lane_f32(
	    vmin_f32(vmax_f32(vdup_n_f32((log2Hz - kLawFrom) * kLawsPerOctave), vdup_n_f32(0.f)), vdup_n_f32(kLawPoints)),
	    0);
	const int32_t cell = std::min<int32_t>(static_cast<int32_t>(place), kLawPoints - 1);
	alignas(16) Laws::Point law;
	const float32x4_t from = vld1q_f32(&kLaws.at[cell].corner);
	vst1q_f32(&law.corner, vmlaq_n_f32(from, vsubq_f32(vld1q_f32(&kLaws.at[cell + 1].corner), from),
	                                   place - static_cast<float>(cell)));

	// EMPHASIS: the loop gain at this cutoff, between the fitted ones
	const float at = static_cast<float>(std::clamp<q31_t>(resonance, 0, 536870912))
	                 * (static_cast<float>(kEmphasisPoints - 1) / 536870912.f);
	const int32_t ei = std::min<int32_t>(static_cast<int32_t>(at), kEmphasisPoints - 2);
	const float ef = at - static_cast<float>(ei);
	int32_t j = kLaws.loop[cell];
	j += (j < 8) & (std::bit_cast<int32_t>(log2Hz) > std::bit_cast<int32_t>(kLoopAtLog2[j + 1])); // both above 0
	const float jf = vget_lane_f32(
	    vmin_f32(vmax_f32(vdup_n_f32((log2Hz - kLoopAtLog2[j]) * kLoopPerGap[j]), vdup_n_f32(0.f)), vdup_n_f32(1.f)),
	    0);
	const float* const low = &kLoop[ei][j];
	const float* const high = &kLoop[ei + 1][j];
	const float k0 = kLoop[0][j] + (kLoop[0][j + 1] - kLoop[0][j]) * jf;
	const float kLow = low[0] + (low[1] - low[0]) * jf;
	const float kHigh = high[0] + (high[1] - high[0]) * jf;
	k_ = kLow + (kHigh - kLow) * ef;
	const float share = kCornerShare[ei] + (kCornerShare[ei + 1] - kCornerShare[ei]) * ef;
	// The ladder's own corner: above the ring's pitch until it rings, then the ring raised a hair
	cornerPerRing_ = (law.raise + (law.corner - law.raise) * share) * (1.44f / k2p31);

	// The pair's limit: DRIVE's, raised for the ring's level
	const float top = driveTop_ * (1.f + (1.f - share) * (law.ring - 1.f));
	const float moved = (top - top_) * invTop_;
	if (knobs || !primed_ || moved * moved > 1e-6f) {
		retop(top);
	}
	in_ = static_cast<q31_t>(driveIn_ * invTop_) + 0x8000;
	// The open ladder's passband (the pair's slope at its bias over 1 + its loop at no emphasis), brought to 1, and the
	// circuit's own droop at the lowest cutoffs
	const float b = kBias * invTop_, b2 = b * b;
	out_ = static_cast<q31_t>(driveOut_ * law.pass * top_ * (1.f + b2 + b2 * b2 + k0)) + 0x8000;
	return filterGain;
}

[[gnu::noinline]] const float* BroogFilter::prepareMoved(int32_t numSamples) {
	// A BROOG voice's FILTER MOD, if its engine left any for this buffer
	auto& fm = drum_synth::broog::filterFm;
	const float* octaves = (fm.numSamples >= numSamples) ? fm.octaves.data() : nullptr;
	const bool slow = octaves != nullptr && fm.held;
	fm.numSamples = 0;
	if (dirty_ || slow) {
		float w = ladderCorner();
		if (slow) {
			// One move for the buffer
			w *= exp2f(*octaves);
			octaves = nullptr;
		}
		corner(w);
		dirty_ = slow; // (back to where it was once it stops)
	}
	return octaves;
}

[[gnu::always_inline]] inline const float* BroogFilter::prepare(int32_t numSamples) {
	// (most buffers have nothing to work out)
	const bool idle = !dirty_ && drum_synth::broog::filterFm.numSamples <= 0;
	const float* const octaves = idle ? nullptr : prepareMoved(numSamples);
	primed_ = true;
	since_ = static_cast<uint8_t>(std::min<int32_t>(since_ + numSamples, 255));
	return octaves;
}

/// The mixer's hiss, which the ring starts from: a tiny kick at the start of each buffer, in the pair's input
q31_t BroogFilter::hiss() {
	seed_ = seed_ * 196314165u + 907633515u;
	return static_cast<int32_t>(seed_) >> 20;
}

namespace {
/// n samples on one set of coefficients
template <int32_t kStride>
[[gnu::always_inline]] inline void runHeld(q31_t* sample, int32_t n, State& state, const Coefs& c, q31_t kick,
                                           const Ends& ends) {
	(c.g < (1 << 30)) ? ladderHeld<Pole::FROM_STATE, kStride>(sample, n, state, c, kick, ends)
	                  : ladderHeld<Pole::FROM_INPUT, kStride>(sample, n, state, c, kick, ends);
}

/// On the coefficients part way from one buffer's to the next, 1 << shift steps of up to longest samples
[[gnu::noinline]] void runMoving(q31_t* sample, int32_t n, int32_t stride, State& state, const Coefs& before,
                                 const Coefs& now, int32_t shift, int32_t longest, q31_t kick, Ends ends) {
	for (int32_t j = 1; n > 0; j++) {
		const int32_t count = std::min(longest, n);
		const Coefs c = between(before, now, std::min<int32_t>(j, 1 << shift), shift);
		(stride == 1) ? runHeld<1>(sample, count, state, c, kick, ends)
		              : runHeld<2>(sample, count, state, c, kick, ends);
		kick = 0;
		ends.start = nullptr;
		n -= count;
		sample += count * stride;
	}
}
} // namespace

template <int32_t kStride>
[[gnu::always_inline]] inline void BroogFilter::run(q31_t* sample, int32_t n, State& state, const Coefs* before,
                                                    q31_t kick) const {
	const Ends ends{in_, out_, outOffset(), sample};
	if (before != nullptr) [[unlikely]] {
		// Runs a buffer is split into while the cutoff moves: 1, 2 or 4 (as a shift)
		// (a jump in a short buffer too)
		const int32_t longest = (jump_ && n <= kRun) ? kRun / 4 : kRun;
		if (n > longest) {
			runMoving(sample, n, kStride, state, *before, now_, (n <= 2 * longest) ? 1 : 2, longest, kick, ends);
			return;
		}
	}
	runHeld<kStride>(sample, n, state, now_, kick, ends);
}

// FILTER MOD at audio rate: each sample its own corner. The coefficients come first, the same for both channels.
void BroogFilter::runSwept(q31_t* const* at, int32_t channels, int32_t n, const float* octaves) {
	alignas(16) Swept room[kSweep + 1];
	const bool coarse = drum_synth::broog::filterFm.coarse;
	const auto work = sweepFor(drum_synth::broog::filterFm);
	Swept* const coefs = room + 1;
	const float corner = ladderCorner();
	for (int32_t done = 0; done < n; done += kSweep) {
		const int32_t count = std::min(n - done, kSweep);
		const float* const from = octaves + (coarse ? done >> 2 : done);
		const bool wide = work(coefs, count, from, corner, k_, wide_);
		if (wide && !wide_) {
			(void)work(coefs, count, from, corner, k_, true);
		}
		const bool each = wide_ || wide;
		wide_ = wide;
		coefs[-1] = coefs[0];
		for (int32_t c = 0; c < channels; c++) {
			State& state = (c == 0) ? l : r;
			each ? ladderSwept<Pole::EITHER>(at[c] + done, count, state, now_.bias, coefs)
			     : ladderSwept<Pole::FROM_STATE>(at[c] + done, count, state, now_.bias, coefs);
		}
	}
}

template <int32_t kChannels>
[[gnu::noinline]] void BroogFilter::filterSwept(q31_t* sample, int32_t n, const float* octaves, q31_t kick) {
	Work work[kChannels];
	const Levels levels{in_, out_, outOffset()};
	levels.take<kChannels>(sample, work, n);
	for (int32_t c = 0; c < kChannels; c++) {
		q31_t* const at = work[c].at;
		at[0] = add_saturate(at[0], (c == 0) ? kick : -kick);
	}
	q31_t* const at[2] = {work[0].at, work[kChannels - 1].at};
	runSwept(at, kChannels, n, octaves);
	levels.give<kChannels>(sample, work, n);
}

template <int32_t kChannels>
void BroogFilter::filter(q31_t* sample, int32_t n) {
	while (n > 0) {
		const int32_t count = std::min(n, kLongest);
		const bool wasPrimed = primed_;
		const Coefs before = now_;
		const float* const octaves = prepare(count);
		const q31_t kick = hiss();
		if (octaves == nullptr) [[likely]] {
			const Coefs* const from = (wasPrimed && now_.g != before.g) ? &before : nullptr;
			run<kChannels>(sample, count, l, from, kick);
			if constexpr (kChannels == 2) {
				run<kChannels>(sample + 1, count, r, from, -kick);
			}
		}
		else {
			filterSwept<kChannels>(sample, count, octaves, kick);
		}
		sample += count * kChannels;
		n -= count;
	}
}

void BroogFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	(void)sampleIncrement; // (one channel is always packed together: see FilterSet)
	filter<1>(startSample, static_cast<int32_t>(endSample - startSample));
}

void BroogFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	filter<2>(startSample, static_cast<int32_t>((endSample - startSample) >> 1));
}

template <int32_t kChannels>
void BroogFilter::feedback(q31_t* sample, int32_t n, int32_t stride, FeedbackChannel* const* fb, q31_t gain) {
	const float* const octaves = prepareMoved(n);
	primed_ = true;
	since_ = kHold;
	const q31_t kick = hiss() << 5; // (in the pair's output here: 1 = 2^28)
	l.u += kick;
	if (kChannels > 1) {
		r.u -= kick;
	}
	if (octaves != nullptr) {
		alignas(16) Swept room[kLongest + 1];
		Swept* const coefs = room + 1;
		for (int32_t i = 0; i < n; i += kSweep) {
			const bool coarse = drum_synth::broog::filterFm.coarse;
			sweepFor(drum_synth::broog::filterFm)(coefs + i, std::min(n - i, kSweep), octaves + (coarse ? i >> 2 : i),
			                                      ladderCorner(), k_, true);
		}
		coefs[-1] = coefs[0];
		for (int32_t c = 0; c < kChannels; c++) {
			ladderFeedbackEach(sample + c, n, stride, (c == 0) ? l : r, *fb[c], gain, pair(in_, out_), outOffset(),
			                   now_.bias, coefs);
		}
		return;
	}
	const float g = static_cast<float>(now_.g) * (1.f / k2p31);
	const float h = (1.f - g) * (0.5f * 65536.f * 65536.f), g2 = g * g;
	auto whole = [](float x) { return static_cast<q31_t>(x) + 0x8000; };
	Loop loop{};
	loop.pass = pair((in_ >> 2) + 0x8000, whole(g2 * g2 * (0.5f * 65536.f * 65536.f)));
	loop.e01 = pair(whole(h * g2 * g), whole(h * g2));
	loop.e23 = pair(whole(h * g), whole(h));
	loop.loopStep = pair(whole(-k_ * kShare), static_cast<q31_t>(now_.qStep));
	loop.bias = now_.bias;
	loop.offset = outOffset() >> 1;
	loop.inOut = pair(in_, out_);
	loop.gain = gain;
	loop.table = kPair.data() + kPairPieces / 2;
	loop.tanh = tanHSmall + 128;
	for (int32_t c = 0; c < kChannels; c++) {
		loop.g = now_.g;
		(now_.g < (1 << 30))
		    ? ladderFeedbackHeld<Pole::FROM_STATE>(sample + c, n, stride, (c == 0) ? l : r, *fb[c], loop)
		    : ladderFeedbackHeld<Pole::FROM_INPUT>(sample + c, n, stride, (c == 0) ? l : r, *fb[c], loop);
	}
}

void BroogFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
                                   q31_t gain) {
	const auto n = static_cast<int32_t>((endSample - startSample + sampleIncrement - 1) >> (sampleIncrement >> 1));
	if (n > 0) {
		FeedbackChannel* const channel = &fb;
		feedback<1>(startSample, n, sampleIncrement, &channel, gain);
	}
}

void BroogFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                         FeedbackChannel& fbR, q31_t gain) {
	const auto n = static_cast<int32_t>((endSample - startSample) >> 1);
	if (n > 0) {
		FeedbackChannel* const channels[2] = {&fbL, &fbR};
		feedback<2>(startSample, n, 2, channels, gain);
	}
}

} // namespace deluge::dsp::filter
