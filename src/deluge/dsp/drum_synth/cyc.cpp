/*
 * Cyc engines. See cyc.h for what these are.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/cyc.h"
#include "definitions.h"
#include "dsp/drum_synth/sine_q31.h"
#include "dsp/drum_synth/whole.h"
#include <algorithm>
#include <bit>
#include <cmath>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

#ifdef __arm__
#pragma GCC optimize("no-unswitch-loops") // A branch in a loop costs less here than the loop twice
#endif
// For what runs only at a new note or a knob's turn, once a chunk, or hardly at all
#ifdef __arm__
#define CYC_SMALL [[gnu::noinline, gnu::optimize("Os")]]
// Its four voices stay four numbers, not a vector put together on the stack
#define CYC_ONE_BY_ONE [[gnu::noinline, gnu::optimize("no-tree-slp-vectorize")]]
#else
#define CYC_SMALL
#define CYC_ONE_BY_ONE
#endif

namespace deluge::dsp::drum_synth::cyc {

namespace cyc_detail {

using namespace whole;

constexpr float kPhaseToCycles = 1.f / 4294967296.f;

// A phase is a uint32, 2^32 to the cycle: the 32-bit wrap takes it into the cycle for nothing.

/// Per sample multiplier that falls by 60 dB in t60 seconds
inline float decayFor(float t60, float sampleRate) {
	if (t60 <= 0.f) {
		return 0.f;
	}
	return expf(-6.907755f / (t60 * sampleRate));
}

/// Soft clip with unity slope at zero, approaching +-1
inline float softClip(float x) {
	x = std::clamp(x, -3.f, 3.f);
	return x * (27.f + x * x) / (27.f + 9.f * x * x);
}

/// The most samples made at a time. Which layers still sound is looked at before each run.
constexpr int32_t kChunk = 64;
#if !defined(__ARM_NEON)
#error "The Cyc engines need NEON"
#endif

// The oscillators work eight samples at a time on 16 bits: phases are the top half of a 32 bit phase, 65536 to the
// cycle, and samples q15. An engine without much above 8 kHz runs at half the rate, and rise() fills in between. What
// an engine leaves is q14 with its level in: 1 = full scale, up to 2.

/// a x b, q15
[[gnu::always_inline]] inline int16x8_t times(int16x8_t a, int16x8_t b) {
	return vqrdmulhq_s16(a, b);
}
[[gnu::always_inline]] inline int16x8_t times(int16x8_t a, int16_t b) {
	return vqrdmulhq_n_s16(a, b);
}
/// x with bits below the point, held at the ends of an int16
inline int16_t fixed16(float x, int32_t bits = 15) {
	return static_cast<int16_t>(std::clamp(x * static_cast<float>(1 << bits), -32768.f, 32767.f));
}

/// How far a sine is along its rise or fall, -1 to 1, from a phase a quarter of a cycle ahead (see Turn)
[[gnu::always_inline]] inline int16x8_t slope(int16x8_t phase) {
	return vqshlq_n_s16(vsubq_s16(vqabsq_s16(phase), vdupq_n_s16(16384)), 1);
}
/// Its sine: harmonics under -83 dB
[[gnu::always_inline]] inline int16x8_t sine8(int16x8_t phase) {
	const int16x8_t t = slope(phase);
	const int16x8_t t2 = times(t, t);
	const int16x8_t a = vaddq_s16(times(t2, fixed16(0.07186f)), vdupq_n_s16(fixed16(-0.64211f)));
	const int16x8_t b = vaddq_s16(times(a, t2), vdupq_n_s16(fixed16(0.57032f)));
	return vqaddq_s16(t, times(t, b));
}
/// The same with harmonics at -47 dB, for modulators
[[gnu::always_inline]] inline int16x8_t roughSine8(int16x8_t phase) {
	const int16x8_t t = slope(phase);
	const int16x8_t a = vaddq_s16(times(times(t, t), fixed16(-0.55256f)), vdupq_n_s16(fixed16(0.54807f)));
	return vqaddq_s16(t, times(t, a));
}

/// softClip(3 a) / 4 / a, from a^2: within -48 dB of the curve
[[gnu::always_inline]] inline int16x8_t clipGain8(int16x8_t a2) {
	const int16x8_t v = vaddq_s16(vshlq_n_s16(a2, 1), vdupq_n_s16(-32768)); // -1 to 1
	int16x8_t r = vaddq_s16(times(v, fixed16(0.049382f)), vdupq_n_s16(fixed16(-0.090535f)));
	r = vaddq_s16(times(r, v), vdupq_n_s16(fixed16(0.094651f)));
	r = vaddq_s16(times(r, v), vdupq_n_s16(fixed16(-0.152263f)));
	return vaddq_s16(times(r, v), vdupq_n_s16(fixed16(0.349794f)));
}

constexpr int16x8_t kEighths{0, 4096, 8192, 12288, 16384, 20480, 24576, 28672};

/// An oscillator's phase through a run, a quarter of a cycle ahead for the sines above
struct Turn {
	uint32_t at, step;
	int16x8_t spread;
	Turn() = default;
	Turn(uint32_t phase, uint32_t inc, bool half) : at(phase + inc + 0x40008000u) {
		inc <<= half ? 1 : 0;
		step = inc << 3;
		const uint32x4_t lo = vmulq_n_u32(uint32x4_t{0, 1, 2, 3}, inc);
		const uint32x4_t hi = vaddq_u32(lo, vdupq_n_u32(inc << 2));
		spread = vreinterpretq_s16_u16(vcombine_u16(vshrn_n_u32(lo, 16), vshrn_n_u32(hi, 16)));
	}
	[[gnu::always_inline]] int16x8_t next() {
		const int16x8_t v = vaddq_s16(vdupq_n_s16(static_cast<int16_t>(at >> 16)), spread);
		at += step;
		return v;
	}
};

/// What an envelope is multiplied by over 8, 16 and 64 samples, q31
using Keep = Voice::Keep;
[[gnu::noinline]] Keep keepFor(float coef) {
	const float c2 = coef * coef;
	const float c4 = c2 * c2;
	const float c8 = c4 * c4;
	const float c16 = c8 * c8;
	const float c32 = c16 * c16;
	return {fixed(c8, 31), fixed(c16, 31), fixed(c32 * c32, 31)};
}
[[gnu::always_inline]] inline int32_t kept(int32_t env, int32_t keep) {
	return mul(env, keep) << 1;
}
/// An envelope n samples on
[[gnu::noinline]] int32_t after(int32_t env, const Keep& keep, int32_t n) {
	if (n == kChunk) [[likely]] {
		return kept(env, keep.by64);
	}
	for (; n > 0; n -= 8) {
		env = kept(env, keep.by8);
	}
	return env;
}

/// An envelope through a run, times a gain (q15) or a phase modulation depth
struct Fade {
	int16x8_t v;
	int16_t by;
	[[gnu::noinline]] Fade(int32_t env, const Keep& keep, bool half, int16_t gain) {
		const int32_t k = half ? keep.by16 : keep.by8;
		const int32_t top = mul(env, gain << 16) << 1;
		v = vaddq_s16(vdupq_n_s16(static_cast<int16_t>(top >> 16)),
		              times(kEighths, static_cast<int16_t>((kept(top, k) - top) >> 16)));
		by = static_cast<int16_t>(k >> 16);
	}
	[[gnu::always_inline]] int16x8_t next() {
		const int16x8_t now = v;
		v = times(v, by);
		return now;
	}
};

/// A pitch sweep: how far an oscillator goes beyond its resting increment in 8 samples (or 16) with the envelope at its
/// top, and the most it may, 2^30 to the cycle
using Sweep = Voice::Sweep;
/// for a frequency hz, swept up by depth times itself, no further than maxHz
[[gnu::noinline]] Sweep sweepFor(float hz, float depth, float maxHz, float coef, float sampleRate) {
	float sum = 0.f;
	float c = 1.f;
	for (int32_t i = 0; i < 8; i++) {
		sum += c;
		c *= coef;
	}
	const float by = hz * depth / sampleRate * sum;
	return {fixed(by, 30), fixed(by * (1.f + c), 30), fixed(std::max(maxHz - hz, 0.f) * 8.f / sampleRate, 30)};
}
/// How the way beyond is spread over the eight samples of a step
[[gnu::noinline]] int16x8_t sweepShape(const Keep& keep, bool half) {
	const int16x8_t x = half ? int16x8_t{2048, 6144, 10240, 14336, 18432, 22528, 26624, 30720}
	                         : int16x8_t{4096, 8192, 12288, 16384, 20480, 24576, 28672, 32767};
	const int16x8_t bow = times(x, vsubq_s16(vdupq_n_s16(32767), x));
	return vaddq_s16(x, times(bow, static_cast<int16_t>(16384 - ((half ? keep.by16 : keep.by8) >> 17))));
}
/// An oscillator with one
struct Swoop {
	Turn turn;
	int32_t by, most, last = 0;
	uint32_t beyond = 0;
	[[gnu::noinline]] Swoop(uint32_t phase, uint32_t inc, const Sweep& s, bool half)
	    : turn(phase, inc, half), by(half ? s.by16 : s.by8), most(half ? add_saturate(s.most8, s.most8) : s.most8) {}
	[[gnu::always_inline]] int16x8_t next(int32_t env, int16x8_t shape) {
		const int32_t d = std::min(kept(env, by), most);
		const int16x8_t v = vaddq_s16(turn.next(), vshlq_n_s16(times(shape, static_cast<int16_t>(d >> 16)), 2));
		turn.at += static_cast<uint32_t>(d) << 2;
		beyond += static_cast<uint32_t>(d) << 2;
		last = d;
		return v;
	}
	/// Where that leaves the phase, over what its resting increment comes to. Half a step may be left unplayed.
	[[nodiscard]] uint32_t gone(bool cutShort) const {
		return cutShort ? beyond - (static_cast<uint32_t>(last >> 1) << 2) : beyond;
	}
};

/// Eight steps at a time for n samples. At the half rate, where a step is 16, the last can be played by half.
constexpr int32_t stepsFor(int32_t n, bool half) {
	return half ? (n + 8) >> 4 : n >> 3;
}
constexpr bool cutsShort(int32_t n, bool half) {
	return half && (n & 8) != 0;
}

/// Uniform noise, eight at a time
struct Noise {
	uint32x4_t s;
	explicit Noise(uint32_t seed) : s(vmulq_n_u32(uint32x4_t{1, 0x9E3779B1u, 0x85EBCA77u, 0xC2B2AE3Du}, seed)) {}
	[[gnu::always_inline]] int16x8_t next() {
		s = veorq_u32(s, vshlq_n_u32(s, 13));
		s = veorq_u32(s, vshrq_n_u32(s, 17));
		s = veorq_u32(s, vshlq_n_u32(s, 5));
		return vreinterpretq_s16_u32(s);
	}
	/// What to seed the next run with
	[[nodiscard]] uint32_t state() const { return vgetq_lane_u32(s, 0); }
};

/// Twice the rate: every other sample is one of x's, two back, and the ones between are a cubic through four
[[gnu::always_inline]] inline int16x8x2_t risen(int16x8_t before, int16x8_t x) {
	const int16x8_t at = vextq_s16(before, x, 6);
	const int16x8_t inner = vrhaddq_s16(at, vextq_s16(before, x, 7));
	const int16x8_t outer = vrhaddq_s16(vextq_s16(before, x, 5), x);
	return {at, vqaddq_s16(inner, vshrq_n_s16(vqsubq_s16(inner, outer), 3))};
}
/// n samples from n / 2 of them, x, which has the three before in front of it
inline void rise(const int16_t* __restrict x, int16_t* __restrict out, int32_t n) {
	int16x8_t before = vld1q_s16(x - 8);
	for (int32_t i = 0; i < n; i += 16) {
		const int16x8_t now = vld1q_s16(x + (i >> 1));
		const int16x8x2_t both = risen(before, now);
		vst2q_s16(out + i, both);
		before = now;
	}
}

constexpr float kHoldKnob = 0.995f;
/// An engine whose highest partials that matter are under this is made at half the sample rate
constexpr float kHalfRateHz = 8000.f;
/// The same for Cyc Tone and Cyc Chord, and for Cyc Perc, whose drive and feedback put more above those: over these,
/// their top octave comes within 40 dB of the rest
constexpr float kDullHz = 2500.f;
constexpr float kDullPercHz = 1900.f;

/// A voice ends once its level is below -60 dB, fading out over a chunk so it doesn't click
constexpr float kEndLevel = 1e-3f;
/// An envelope times the deepest sweep below this leaves the pitch within 0.35 cents of where it settles: the sweep is
/// over, and the oscillators go on at their resting pitch
constexpr float kSweepOver = 2e-4f;
/// A layer whose part of the output has fallen below this, at full scale, is left out: -90 dB
constexpr float kInaudible = 3e-5f;
/// The most the output stage can raise an engine's output: full drive, and punch at its start
constexpr float kMaxOutputGain = 5.6234133f * 1.5f;

} // namespace cyc_detail

using namespace cyc_detail;

// Engines -------------------------------------------------------------------------------------------------------------
// Each leaves samples of q14, before the common amp envelope. prepare*() works out what the settings make, only when
// they change; settle*() lets go of what has died away, once a chunk; render*() runs a chunk or part of one.

namespace {

struct Ctx {
	const Settings& st;
	float sr;
	float hz; ///< The note's frequency
	float incPerHz;
	float maxHz;
	Ctx(const Settings& settings, float sampleRate, float noteHz)
	    : st(settings), sr(sampleRate), hz(noteHz), incPerHz(4294967296.f / sampleRate), maxHz(0.45f * sampleRate) {}
	[[nodiscard]] uint32_t incFor(float forHz) const {
		return static_cast<uint32_t>(std::min(forHz, maxHz) * incPerHz);
	}
};

/// Linear interpolation through (x, y) points, x ascending
template <size_t N>
float interp(const std::array<float, N>& xs, const std::array<float, N>& ys, float x) {
	if (x <= xs[0]) {
		return ys[0];
	}
	for (size_t i = 1; i < N; i++) {
		if (x <= xs[i]) {
			const float f = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
			return ys[i - 1] + f * (ys[i] - ys[i - 1]);
		}
	}
	return ys[N - 1];
}

/// Amp decay: knob (0-127) to the time in seconds to fall 60 dB, through measured points, interpolated in log time.
/// On the engines whose originals hold at the top of the knob, so does this.
struct DecayCurve {
	std::array<float, 6> knob;
	std::array<float, 6> logT60;
	bool holdsAtTop = false;
};

constexpr DecayCurve kKikDecay{
    {0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-3.0f, -0.80f, 0.35f, 1.10f, 2.07f, 2.71f}, true};
constexpr DecayCurve kMetalDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-4.61f, -2.30f, -0.19f, 0.97f, 2.07f, 2.63f}};
constexpr DecayCurve kPercDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-3.0f, -1.97f, -0.06f, 1.07f, 2.16f, 2.69f}};
constexpr DecayCurve kToneDecay{
    {0.f, 16.f, 42.f, 64.f, 100.f, 127.f}, {-4.61f, -1.5f, -0.03f, 0.99f, 2.09f, 2.68f}, true};
constexpr DecayCurve kChordDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-4.61f, -1.6f, 0.f, 0.99f, 2.09f, 2.67f}};
constexpr DecayCurve kVsnrDecay{{0.f, 16.f, 33.f, 64.f, 100.f, 127.f}, {-3.0f, -2.6f, -2.3f, -1.31f, -0.76f, -0.12f}};
constexpr DecayCurve kClapDecay{{0.f, 32.f, 64.f, 100.f, 120.f, 127.f}, {-3.9f, -0.6f, -0.1f, 0.45f, 0.65f, 0.72f}};
constexpr DecayCurve kSnrDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-4.61f, -3.91f, -2.04f, -0.94f, 0.13f, 0.72f}};

float ampDecayTime(const DecayCurve& curve, float knob) {
	return expf(interp(curve.knob, curve.logT60, knob));
}

/// Each engine's level, so they all start near full scale at their default settings, before drive: peaks around -3 dB
/// for the tonal ones, -1 dB for the ones whose peak is a short crack
constexpr std::array<float, static_cast<size_t>(Kind::NUM_KINDS)> kLevelTrim{
    2.92f, // Cyc Kik
    3.13f, // Cyc Snr
    4.52f, // Cyc Metal
    3.85f, // Cyc Perc
    5.69f, // Cyc Tone
    7.24f, // Cyc Chord
    2.26f, // Vtg Snr
    2.02f, // clap eng
};

constexpr float trimFor(Kind kind) {
	return kLevelTrim[static_cast<size_t>(kind)];
}

/// A part of an engine's output below this, before the level trim, is inaudible (see kInaudible)
constexpr float goneFor(Kind kind) {
	return kInaudible / (kLevelTrim[static_cast<size_t>(kind)] * kMaxOutputGain);
}

/// Start phases spread out
void spreadPhases(Voice& v) {
	for (size_t i = 0; i < v.phase_.size(); i++) {
		v.phase_[i] = static_cast<uint32_t>(i) * 0x2545F491u;
	}
}

/// c^n
float power(float c, int32_t n) {
	float y = 1.f;
	for (; n > 0; n >>= 1, c *= c) {
		y *= (n & 1) ? c : 1.f;
	}
	return y;
}

/// a x b / 2^16
[[gnu::always_inline]] inline int32_t by16(int32_t a, int16_t b) {
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 16);
}

using Poles = Voice::Poles;
/// Two poles, for a high pass or a band pass (which peaks at its Q), with a gain
CYC_SMALL Poles poles(float hz, float q, bool band, float gain, float sampleRate) {
	const float g = tanf(3.14159265f * std::clamp(hz, 20.f, 0.45f * sampleRate) / sampleRate);
	const float gk = g / q;
	const float a = 1.f / (1.f + gk + g * g);
	const float a2 = 2.f * gk * a - 1.f;
	const float a1 = 1.f - a2 - 4.f * g * g * a;
	const float in = (band ? g : 1.f) * a * gain;
	Poles p;
	float r1 = 0.f; // Its response to one sample
	float r = 1.f;
	for (size_t i = 0; i < 4; i++) {
		p.in[i] = in * r;
		p.from2[i] = a2 * r;
		const float next = a1 * r + a2 * r1;
		p.from1[i] = next;
		r1 = r;
		r = next;
	}
	return p;
}

/// Eight samples of q15 as floats
struct Floats {
	float32x4_t lo, hi;
};
[[gnu::always_inline]] inline Floats floats(int16x8_t x) {
	return {vcvtq_n_f32_s32(vmovl_s16(vget_low_s16(x)), 15), vcvtq_n_f32_s32(vmovl_s16(vget_high_s16(x)), 15)};
}
/// Those in registers, and the filter's last four samples
struct Filter {
	float32x4_t in0, in1, in2, in3, from1, from2, y;
	Filter(const Poles& p, const Poles::State& s) {
		const float32x4_t none = vdupq_n_f32(0.f);
		in0 = vld1q_f32(p.in.data());
		in1 = vextq_f32(none, in0, 3);
		in2 = vextq_f32(none, in0, 2);
		in3 = vextq_f32(none, in0, 1);
		from1 = vld1q_f32(p.from1.data());
		from2 = vld1q_f32(p.from2.data());
		y = vcombine_f32(vdup_n_f32(0.f), vld1_f32(&s.y2));
	}
	[[gnu::always_inline]] float32x4_t next(float32x4_t x) {
		float32x4_t to = vmulq_lane_f32(in0, vget_low_f32(x), 0);
		to = vmlaq_lane_f32(to, in1, vget_low_f32(x), 1);
		to = vmlaq_lane_f32(to, in2, vget_high_f32(x), 0);
		to = vmlaq_lane_f32(to, in3, vget_high_f32(x), 1);
		to = vmlaq_lane_f32(to, from2, vget_high_f32(y), 0);
		y = vmlaq_lane_f32(to, from1, vget_high_f32(y), 1);
		return y;
	}
	void keep(Poles::State& s) const { vst1_f32(&s.y2, vget_high_f32(y)); }
};

void slow(Poles::State& s, float by) {
	s.y2 = s.y1 - (s.y1 - s.y2) * by;
}

const DecayCurve& decayCurveFor(Kind kind) {
	switch (kind) {
	case Kind::SNR:
		return kSnrDecay;
	case Kind::METAL:
		return kMetalDecay;
	case Kind::PERC:
		return kPercDecay;
	case Kind::TONE:
		return kToneDecay;
	case Kind::CHORD:
		return kChordDecay;
	case Kind::VSNR:
		return kVsnrDecay;
	case Kind::CLAP:
		return kClapDecay;
	default:
		return kKikDecay;
	}
}

// Cyc Kik -------------------------------------------------------------------------------------------------------------
// A sine body two octaves under the note, swept down from above by a pitch envelope, then shaped:
// - Color: drive into a soft clipper, adding odd harmonics that last as long as the body
// - Shape: below 16 it rounds the peaks off; above, it adds a sharp spike on each peak, a buzz of odd harmonics, then
//   noise riding on those spikes, strongest around 96
// - Sweep: depth and speed of the pitch sweep, from none to about 13 times the final pitch
// - Contour: the length of the pitch sweep, from a short blip (0) to a long, boomy drop (127), plus the knock at the
//   start, a short burst of filtered noise and a click. The original's Contour barely does anything; at its default
//   (24) the sweep is as voiced.

constexpr std::array<float, 6> kKikSweepKnob{0.f, 16.f, 32.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 6> kKikSweepDepth{0.f, 1.46f, 1.70f, 1.90f, 2.30f, 3.09f}; ///< ln(1 + start ratio)
constexpr std::array<float, 6> kKikSweepTime{0.010f, 0.011f, 0.022f, 0.046f, 0.023f, 0.012f};
constexpr std::array<float, 6> kKikShapeKnob{0.f, 16.f, 32.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 6> kKikSpike{-0.05f, 0.f, 0.1f, 0.45f, 0.5f, 0.2f};
constexpr std::array<float, 6> kKikSpikeNoise{0.f, 0.f, 0.f, 0.f, 2.5f, 0.5f};
constexpr float kKikLevel = 0.23f;
constexpr float kKikMaxDepth = 22.f; ///< Deeper than the deepest sweep, e^3.09 - 1
constexpr float kKikMaxKnock = 0.54f;

/// How much Contour stretches a pitch sweep's time: 0.35 times at 0, as voiced at the engine's default, 5 times at 127
float sweepTimeScale(float contour, float atDefault) {
	if (contour <= atDefault) {
		return 0.35f * powf(1.f / 0.35f, contour / atDefault);
	}
	return powf(5.f, (contour - atDefault) / (1.f - atDefault));
}
constexpr float kKikContourDefault = 24.f / 127.f;

CYC_SMALL void startKik(Voice& v) {
	auto& k = v.s_.kik;
	k = {};
	k.pitchEnv = kOne;
	k.clickEnv = kOne;
}

CYC_SMALL void prepareKik(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.kik;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contour = c.st.macro[3];

	const float hz = c.hz * 0.25f;
	const float depth = expf(interp(kKikSweepKnob, kKikSweepDepth, sweepKnob)) - 1.f;
	const float fall = decayFor(interp(kKikSweepKnob, kKikSweepTime, sweepKnob) * 6.907755f
	                                * sweepTimeScale(contour, kKikContourDefault),
	                            c.sr);
	p.pitchKeep = keepFor(fall);
	p.sweep = sweepFor(hz, depth, c.maxHz, fall, c.sr);
	v.p_.inc[0] = c.incFor(hz);
	v.p_.half = hz * 16.f < kHalfRateHz; // The spikes go up to 19 times it

	// Shape: spikes, then noise on them
	const float spikeAmount = interp(kKikShapeKnob, kKikSpike, shape * 127.f);
	const float spikeNoise = interp(kKikShapeKnob, kKikSpikeNoise, shape * 127.f);
	p.noisy = spikeNoise > 0.f;
	const float norm = 1.f / (1.f + spikeAmount);
	p.body = fixed16(norm * 0.25f);
	p.spike = fixed16(norm * spikeAmount * 0.25f);
	p.hiss = fixed16(norm * spikeNoise * 0.25f);
	// Color: a blend from clean into a soft clipper driven harder as it comes in
	constexpr float kLevel = kKikLevel * trimFor(Kind::KIK);
	p.drive = fixed16((1.f + 5.f * color) / 6.f);
	p.wet = fixed16(color / softClip(1.f + 5.f * color) * kLevel);
	p.dry = fixed16((1.f - color) * kLevel);
	// Contour: knock level
	p.knock = fixed16((0.04f + 0.5f * contour * contour) * trimFor(Kind::KIK) * 0.5f);
	p.clickKeep = keepFor(decayFor(0.004f, c.sr));
}

/// The body, shaped. With kNoisy, the noise on its spikes and the knock as well.
[[gnu::noinline]] void renderKik(Voice& v, int16_t* __restrict out, int32_t n, bool half) {
	auto& k = v.s_.kik;
	const auto& p = v.p_.e.kik;
	const bool noisy = k.clickEnv != 0 || p.noisy;
	Swoop body(v.phase_[0], v.p_.inc[0], p.sweep, half);
	const int16x8_t shape = sweepShape(p.pitchKeep, half);
	const int32_t keep = half ? p.pitchKeep.by16 : p.pitchKeep.by8;
	int32_t pitchEnv = k.pitchEnv;
	Noise noise(v.common_.rng);
	int16x8_t before = vdupq_n_s16(k.last);
	Fade click(k.clickEnv, p.clickKeep, half, p.knock);
	const int16x8_t spikes = vdupq_n_s16(p.spike);
	for (int32_t i = stepsFor(n, half); i > 0; i--, out += 8) {
		const int16x8_t x = sine8(body.next(pitchEnv, shape));
		pitchEnv = kept(pitchEnv, keep);
		// x^19: a narrow spike at each peak of a sine
		const int16x8_t x2 = times(x, x);
		const int16x8_t x4 = times(x2, x2);
		const int16x8_t x8 = times(x4, x4);
		const int16x8_t x19 = times(times(times(x8, x8), x2), x);
		int16x8_t nz = vdupq_n_s16(0);
		int16x8_t spike = spikes;
		if (noisy) {
			nz = noise.next();
			spike = vaddq_s16(spike, times(nz, p.hiss));
		}
		int16x8_t y = vaddq_s16(times(x, p.body), times(x19, spike));
		// Color's soft clip
		const int16x8_t a = vqshlq_n_s16(times(y, p.drive), 3);
		y = vaddq_s16(times(times(a, clipGain8(times(a, a))), p.wet), times(y, p.dry));
		if (noisy) {
			// The knock: noise through a one-pole high pass, dying in a few ms
			y = vaddq_s16(y, times(vhsubq_s16(nz, vextq_s16(before, nz, 7)), click.next()));
			before = nz;
		}
		vst1q_s16(out, vqshlq_n_s16(y, 1));
	}
	v.phase_[0] += body.gone(cutsShort(n, half));
	k.pitchEnv = after(k.pitchEnv, p.pitchKeep, n);
	if (noisy) {
		v.common_.rng = noise.state();
		k.last = vgetq_lane_s16(before, 7);
		k.clickEnv = after(k.clickEnv, p.clickKeep, n);
	}
}

/// Whether it can go at the half rate, now that it's at the start of a chunk
bool settleKik(Voice& v) {
	auto& k = v.s_.kik;
	if (under(k.pitchEnv, kSweepOver / kKikMaxDepth)) {
		k.pitchEnv = 0; // Over, at any Sweep
	}
	if (under(k.clickEnv, goneFor(Kind::KIK) / (kKikMaxKnock * 2.f))) {
		k.clickEnv = 0; // The knock is gone
	}
	return k.clickEnv == 0 && !v.p_.e.kik.noisy;
}

// Cyc Snr -------------------------------------------------------------------------------------------------------------
// A sine body on the note with a short pitch drop, and a rattle: an FM pair (carrier three times the note, modulator
// twice it) whose index runs from a few clean odd partials up into noise. A burst of noise at the start gives the
// crack.
// - Color: tunes the rattle up, from 3 to 6 times the note
// - Shape: rattle index and noise, from tonal to all noise
// - Sweep: depth and length of the body's pitch drop
// - Contour: how fast the rattle's noise dies away, leaving its tone ringing

constexpr float kSnrBody = 0.3f;
constexpr float kSnrRattle = 0.035f;
constexpr float kSnrNoise = 0.05f;
constexpr float kSnrBurst = 0.045f;
constexpr float kSnrMaxDepth = 2.5f;
constexpr float kSnrMaxIndex = 1.2f;

CYC_SMALL void startSnr(Voice& v) {
	auto& d = v.s_.snr;
	d = {};
	d.pitchEnv = kOne;
	d.rattleEnv = kOne;
	d.burstEnv = kOne;
}

CYC_SMALL void prepareSnr(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.snr;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	constexpr float kTrim = trimFor(Kind::SNR) * 0.5f;

	const float pitchFall = decayFor(0.004f + 0.05f * sweep, c.sr);
	p.sweep = sweepFor(c.hz, 2.2f * powf(sweep, 0.8f), c.maxHz, pitchFall, c.sr);
	p.pitchKeep = keepFor(pitchFall);
	const float carHz = 3.f * powf(2.f, powf(color, 1.4f)) * c.hz;
	const float index = 0.1f + 1.1f * shape * shape;
	v.p_.inc[0] = c.incFor(c.hz);
	v.p_.inc[1] = c.incFor(carHz);
	v.p_.inc[2] = c.incFor(2.f * c.hz);
	v.p_.half = carHz + (6.28f * index + 1.f) * 2.f * c.hz < kHalfRateHz;
	p.index = fixed16(index * 0.25f, 16);
	p.noise = fixed16(kSnrNoise * powf(shape, 1.5f) * kTrim);
	// Contour: the rattle's index and noise fall away, from lasting the whole hit (0) to 70 ms (127)
	p.rattleKeep = keepFor((contour < 0.01f) ? 1.f : decayFor(0.07f / (contour * contour * 0.99f + 0.01f), c.sr));
	// The body cracks and dies quickly; the rattle carries the tail
	p.bodyKeep = keepFor(decayFor(0.045f + 0.05f * sweep, c.sr));
	p.attackStep = fixed16(1.f / (0.0015f * c.sr));
}

void settleSnr(Voice& v) {
	auto& d = v.s_.snr;
	if (under(d.pitchEnv, kSweepOver / kSnrMaxDepth)) {
		d.pitchEnv = 0;
	}
	constexpr float gone = goneFor(Kind::SNR);
	if (under(d.burstEnv, gone / kSnrBody)) {
		d.burstEnv = 0; // The body is gone, and the noise with it
	}
	// The rattle's modulation moves its phase by up to index * rattleEnv cycles; the noise on it is quieter still
	if (under(d.rattleEnv, gone / (kSnrRattle * 6.2831853f * kSnrMaxIndex))) {
		d.rattleEnv = 0;
	}
}

/// The rattle, and with kBody the body
[[gnu::noinline]] void renderSnr(Voice& v, int16_t* __restrict out, int32_t n, bool half) {
	auto& d = v.s_.snr;
	const auto& p = v.p_.e.snr;
	constexpr float kTrim = trimFor(Kind::SNR) * 0.5f;
	const bool sounds = d.burstEnv != 0; // the body
	Turn car(v.phase_[1], v.p_.inc[1], half);
	Turn mod(v.phase_[2], v.p_.inc[2], half);
	Fade depth(d.rattleEnv, p.rattleKeep, half, p.index);
	Swoop body(v.phase_[0], v.p_.inc[0], p.sweep, half);
	const int16x8_t shape = sweepShape(p.pitchKeep, half);
	const int32_t keep = half ? p.pitchKeep.by16 : p.pitchKeep.by8;
	int32_t pitchEnv = d.pitchEnv;
	Fade level(d.burstEnv, p.bodyKeep, half, fixed16(kSnrBody * kTrim));
	for (int32_t i = stepsFor(n, half); i > 0; i--, out += 8) {
		const int16x8_t pm = vshlq_n_s16(times(roughSine8(mod.next()), depth.next()), 2);
		int16x8_t x = times(sine8(vaddq_s16(car.next(), pm)), fixed16(kSnrRattle * kTrim));
		if (sounds) {
			x = vaddq_s16(x, times(sine8(body.next(pitchEnv, shape)), level.next()));
			pitchEnv = kept(pitchEnv, keep);
		}
		vst1q_s16(out, x);
	}
	if (sounds) {
		v.phase_[0] += body.gone(cutsShort(n, half));
		d.pitchEnv = after(d.pitchEnv, p.pitchKeep, n);
	}
}

/// The noise on it all, always at the full rate, and the attack
void finishSnr(Voice& v, int16_t* __restrict out, int32_t n) {
	auto& d = v.s_.snr;
	const auto& p = v.p_.e.snr;
	if (d.burstEnv != 0 || (p.noise != 0 && d.rattleEnv != 0)) {
		constexpr float kTrim = trimFor(Kind::SNR) * 0.5f;
		Fade burst(d.burstEnv, p.bodyKeep, false, fixed16(kSnrBurst * kTrim));
		Fade rattle(d.rattleEnv, p.rattleKeep, false, p.noise);
		Noise noise(v.common_.rng);
		// High passed around 500 Hz by taking each 32 samples' mean off them
		for (int32_t at = 0; at < n; at += 32) {
			const int32_t steps = std::min(n - at, int32_t{32}) >> 3;
			std::array<int16x8_t, 4> nz;
			int32x4_t sum = vdupq_n_s32(0);
			for (int32_t i = 0; i < steps; i++) {
				nz[i] = noise.next();
				sum = vpadalq_s16(sum, nz[i]);
			}
			const int32x2_t half = vadd_s32(vget_low_s32(sum), vget_high_s32(sum));
			const int32_t mean = vget_lane_s32(vpadd_s32(half, half), 0) / (steps * 8);
			const int16x8_t off = vdupq_n_s16(static_cast<int16_t>(mean));
			for (int32_t i = 0; i < steps; i++, out += 8) {
				const int16x8_t gain = vaddq_s16(burst.next(), rattle.next());
				vst1q_s16(out, vqaddq_s16(vld1q_s16(out), times(vqsubq_s16(nz[i], off), gain)));
			}
		}
		out -= n;
		v.common_.rng = noise.state();
	}
	d.burstEnv = after(d.burstEnv, p.bodyKeep, n);
	d.rattleEnv = after(d.rattleEnv, p.rattleKeep, n);
	if (d.attack != 32767) {
		for (int32_t i = 0; i < n; i++) {
			d.attack = static_cast<int16_t>(std::min<int32_t>(d.attack + p.attackStep, 32767));
			out[i] = static_cast<int16_t>((out[i] * d.attack) >> 15);
		}
	}
}

// Cyc Metal -----------------------------------------------------------------------------------------------------------
// Three phase modulation pairs at inharmonic ratios around five times the note, cross-coupled, driven hard enough to
// spread into a dense forest of partials, then high passed. Each pair's modulator is rocked by the pair before
// it, a sample late, and for the first of them eight, so they run eight samples at a time. Hats at short decays,
// cymbals and bells at long ones.
// - Color: how far the ratios are pulled apart, from clustered to wide and bright
// - Shape: modulation depth, from a few metallic tones to dense noise
// - Sweep: a pitch drop on all partials at the start
// - Contour: how fast the top end dies away against the rest

constexpr std::array<float, 6> kMetalRatioLo{1.f, 1.3420f, 1.2001f, 1.6830f, 1.4513f, 2.1260f};
constexpr std::array<float, 6> kMetalRatioHi{1.f, 1.8137f, 1.5873f, 2.7461f, 2.2389f, 3.4317f};
constexpr float kMetalMaxDepth = 1.f;

CYC_SMALL void startMetal(Voice& v) {
	auto& m = v.s_.metal;
	m = {};
	m.pitchEnv = kOne;
	m.brightEnv = kOne;
	spreadPhases(v);
}

CYC_SMALL void prepareMetal(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.metal;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];

	constexpr float kLevel = 1.6f * 0.14f * trimFor(Kind::METAL) * 0.5f;
	const float base = c.hz * 5.03f;
	const float pitchFall = decayFor(0.02f + 0.06f * sweep, c.sr);
	p.pitchKeep = keepFor(pitchFall);
	float left = 1.f; // of it after eight samples, and their sum
	float sum = 0.f;
	for (int32_t i = 0; i < 8; i++) {
		sum += left;
		left *= pitchFall;
	}
	const float lineFall = (1.f - left) * 0.125f;
	p.lineFall = fixed(lineFall, 31);
	p.lineFrom = fixed(std::min(sum * 0.125f + 3.5f * lineFall, 0.999999f), 31);
	const float beyond = 0.9f * sweep * sweep;
	p.sweepBy = {};
	for (size_t i = 0; i < 6; i++) {
		const float ratio = kMetalRatioLo[i] + color * (kMetalRatioHi[i] - kMetalRatioLo[i]);
		const float hz = std::min(base * ratio, 0.49f * c.sr);
		v.p_.inc[i] = static_cast<uint32_t>(hz * c.incPerHz);
		p.sweepBy[i] = fixed(hz * c.incPerHz * beyond, 0); // of an envelope in q31
	}
	v.p_.half = false;
	p.swept = beyond > 0.f;
	const float index = 0.25f + 1.1f * shape * shape;
	p.index = fixed(index, 29);
	p.halfIndex = fixed(index * 0.5f, 29);
	p.brightKeep = keepFor((contour < 0.01f) ? 1.f : decayFor(0.03f / (contour * contour * 0.99f + 0.01f), c.sr));
	p.hp = poles(std::clamp(base * 1.5f, 300.f, 6000.f), 0.6f, false, kLevel, c.sr);
	p.ring = poles(std::clamp(base * 2.5f, 500.f, 12000.f), 4.f, true, 0.35f, c.sr); // the cymbal's ringing band
	// Contour's low pass closes from open to about 5 kHz
	const float cutLo = 1.f - expf(-6.2831853f * 4000.f / c.sr);
	const float cutHi = 1.f - expf(-6.2831853f * std::min(15000.f, 0.4f * c.sr) / c.sr);
	p.cutLo = cutLo;
	p.cutBy = (cutHi - cutLo) * 4.6566129e-10f; // of an envelope in q31
}

/// The three pairs. Each pair's modulator is also rocked by the pair before it.
/// Six phases at every sample, three modulators and then their three carriers, rounded for the sine table
[[gnu::noinline]] void metalPhases(Voice& v, uint32_t* __restrict out, int32_t n, bool swept) {
	auto& m = v.s_.metal;
	const auto& p = v.p_.e.metal;
	const uint32x4_t round = vdupq_n_u32(1u << (31 - sine_q31::kBits));
	const uint32x4x2_t rest{vld1q_u32(&v.p_.inc[0]), vld1q_u32(&v.p_.inc[4])};
	const int32x4x2_t sweepBy{vld1q_s32(&p.sweepBy[0]), vld1q_s32(&p.sweepBy[4])};
	uint32x4x2_t at{vaddq_u32(vld1q_u32(&v.phase_[0]), round), vaddq_u32(vld1q_u32(&v.phase_[4]), round)};
	uint32x4x2_t step = rest;
	uint32x4x2_t slower{vdupq_n_u32(0), vdupq_n_u32(0)};
	for (int32_t i = 0; i < n; i += 8) {
		if (swept) {
			// The sweep's part of a step, in a straight line through these eight that comes to what its curve does
			const int32_t from = kept(m.pitchEnv, p.lineFrom);
			const int32_t fall = kept(m.pitchEnv, p.lineFall);
			for (size_t k = 0; k < 2; k++) {
				step.val[k] = vaddq_u32(rest.val[k], vreinterpretq_u32_s32(vqdmulhq_n_s32(sweepBy.val[k], from)));
				slower.val[k] = vreinterpretq_u32_s32(vqdmulhq_n_s32(sweepBy.val[k], fall));
			}
			m.pitchEnv = kept(m.pitchEnv, p.pitchKeep.by8);
		}
		for (size_t k = 0; k < 8; k++, out += 6) {
			at.val[0] = vaddq_u32(at.val[0], step.val[0]);
			at.val[1] = vaddq_u32(at.val[1], step.val[1]);
			step.val[0] = vsubq_u32(step.val[0], slower.val[0]);
			step.val[1] = vsubq_u32(step.val[1], slower.val[1]);
			vst1q_u32(out, at.val[0]);
			vst1_u32(out + 4, vget_low_u32(at.val[1]));
		}
	}
	// (The resting increments are added elsewhere)
	const uint32_t whole = static_cast<uint32_t>(n);
	vst1q_u32(&v.phase_[0], vsubq_u32(vmlsq_n_u32(at.val[0], rest.val[0], whole), round));
	vst1q_u32(&v.phase_[4], vsubq_u32(vmlsq_n_u32(at.val[1], rest.val[1], whole), round));
}

/// The three pairs, each modulator rocked by the sample the pair before has just made. With the depth they have, a link
/// any later moves the partials about, so it's one sample at a time: a look-up each is quicker at that than working
/// the sines out.
[[gnu::noinline, gnu::hot]] void metalLoop(Voice& v, int16_t* __restrict out, int32_t n) {
	auto& m = v.s_.metal;
	const int32_t index = v.p_.e.metal.index;
	const int32_t halfIndex = v.p_.e.metal.halfIndex;
	std::array<uint32_t, kChunk * 6 + 2> phases;
	metalPhases(v, phases.data(), n, v.p_.e.metal.swept && m.pitchEnv != 0);
	auto sine = [](uint32_t phase, int32_t by, int32_t depth) __attribute__((always_inline)) {
		return sine_q31::kTable[(phase + (static_cast<uint32_t>(mul(by, depth)) << 4)) >> (32 - sine_q31::kBits)];
	};
	int32_t x0 = m.last[0];
	int32_t x1 = m.last[1];
	int32_t x2 = m.last[2];
	const uint32_t* at = phases.data();
	for (const int16_t* end = out + n; out != end; at += 6) {
		const int32_t a = sine(at[1], x2, halfIndex);
		const int32_t b = sine(at[3], x0, halfIndex);
		const int32_t d = sine(at[5], x1, halfIndex);
		x0 = sine(at[0], a, index);
		x1 = sine(at[2], b, index);
		x2 = sine(at[4], d, index);
		*out++ = static_cast<int16_t>(((x0 >> 2) + (x1 >> 2) + (x2 >> 2)) >> 16);
	}
	m.last = {x0, x1, x2};
}

void settleMetal(Voice& v) {
	if (under(v.s_.metal.pitchEnv, kSweepOver / kMetalMaxDepth)) {
		v.s_.metal.pitchEnv = 0;
	}
}

[[gnu::noinline]] void renderMetal(Voice& v, int16_t* __restrict out, int32_t n) {
	auto& m = v.s_.metal;
	const auto& p = v.p_.e.metal;
	metalLoop(v, out, n);

	// Their filters: a high pass, a ringing band on top, and Contour's one-pole low pass closing from wide open, so the
	// top dies first
	alignas(16) std::array<float, kChunk + 4> x; // with the two before in front
	alignas(16) std::array<float, kChunk + 4> high;
	std::copy_n(m.in, 2, &x[2]);
	for (int32_t i = 0; i < n; i += 8) {
		const auto [lo, hi] = floats(vld1q_s16(out + i));
		vst1q_f32(&x[4 + i], lo);
		vst1q_f32(&x[8 + i], hi);
	}
	std::copy_n(&x[2 + n], 2, m.in);
	const float cut = p.cutLo + p.cutBy * static_cast<float>(m.brightEnv);
	m.brightEnv = after(m.brightEnv, p.brightKeep, n);
	const float left = 1.f - cut;
	const std::array<float, 4> rest{left, left * left, left * left * left, left * left * left * left};
	const float32x4_t lpFrom = vld1q_f32(rest.data());
	const float32x4_t one = vextq_f32(vdupq_n_f32(1.f), lpFrom, 3); // 1, then what's left of it
	const float32x4_t none = vdupq_n_f32(0.f);
	const float32x4_t lp0 = vmulq_n_f32(one, cut);
	const float32x4_t lp1 = vextq_f32(none, lp0, 3);
	const float32x4_t lp2 = vextq_f32(none, lp0, 2);
	const float32x4_t lp3 = vextq_f32(none, lp0, 1);
	float32x4_t lp = vdupq_n_f32(m.lp);
	// Each in a loop of its own, so all of it stays in registers
	{
		Filter hp(p.hp, m.hp);
		vst1q_f32(&high[0], hp.y);
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t x1 = vld1q_f32(&x[3 + i]);
			const float32x4_t in = vaddq_f32(vld1q_f32(&x[4 + i]), vld1q_f32(&x[2 + i]));
			vst1q_f32(&high[4 + i], hp.next(vsubq_f32(in, vaddq_f32(x1, x1))));
		}
		hp.keep(m.hp);
	}
	{
		Filter ring(p.ring, m.ring);
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t y = vld1q_f32(&high[4 + i]);
			vst1q_f32(&x[4 + i], vaddq_f32(y, ring.next(vsubq_f32(y, vld1q_f32(&high[2 + i])))));
		}
		ring.keep(m.ring);
	}
	for (int32_t i = 0; i < n; i += 4) {
		const float32x4_t y = vld1q_f32(&x[4 + i]);
		float32x4_t to = vmulq_lane_f32(lp0, vget_low_f32(y), 0);
		to = vmlaq_lane_f32(to, lp1, vget_low_f32(y), 1);
		to = vmlaq_lane_f32(to, lp2, vget_high_f32(y), 0);
		to = vmlaq_lane_f32(to, lp3, vget_high_f32(y), 1);
		lp = vmlaq_lane_f32(to, lpFrom, vget_high_f32(lp), 1);
		vst1_s16(out + i, vqmovn_s32(vcvtq_n_s32_f32(lp, 15)));
	}
	m.lp = vgetq_lane_f32(lp, 3);
}

// Cyc Perc ------------------------------------------------------------------------------------------------------------
// Two sines a major third apart (the note and 1.26 times it), the first phase modulated from just over half its pitch,
// plus a bright overtone riding on it. Toms, congas, blocks and bells.
// - Color: the overtone, coming in and climbing from 3 to 7 times the note
// - Shape: the modulation, growing sidebands around the note as the third fades: hollow to gnarly
// - Sweep: the pitch drop, slow and shallow in the middle of the knob, fast and deep at the top
// - Contour: how fast the overtone dies against the body, and the length of the pitch drop (as voiced at the default,
//   64), so it still does something with no overtone

constexpr float kPercContourDefault = 64.f / 127.f;
constexpr std::array<float, 5> kPercSweepKnob{0.f, 32.f, 64.f, 100.f, 127.f};
constexpr std::array<float, 5> kPercSweepDepth{0.f, 0.4f, 0.75f, 0.35f, 1.2f};
constexpr std::array<float, 5> kPercSweepTime{0.05f, 0.2f, 0.2f, 0.025f, 0.012f};
constexpr float kPercLevel = 0.1f;
constexpr float kPercMaxDepth = 1.25f;
constexpr float kPercMaxOvertone = 1.2f;

CYC_SMALL void startPerc(Voice& v) {
	auto& d = v.s_.perc;
	d.pitchEnv = kOne;
	d.overtoneEnv = kOne;
}

CYC_SMALL void preparePerc(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.perc;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contour = c.st.macro[3];
	constexpr float kLevel = kPercLevel * trimFor(Kind::PERC) * 0.5f;

	const float depth = interp(kPercSweepKnob, kPercSweepDepth, sweepKnob);
	const float fall = decayFor(interp(kPercSweepKnob, kPercSweepTime, sweepKnob) * 6.907755f
	                                * sweepTimeScale(contour, kPercContourDefault),
	                            c.sr);
	p.pitchKeep = keepFor(fall);
	p.index = fixed16(0.24f * shape * shape, 16);
	p.levelB = fixed16(kLevel * 0.9f * (1.f - 0.75f * shape));
	p.levelC = fixed16(kLevel * 1.2f * powf(color, 0.8f));
	p.overtoneKeep = keepFor(decayFor(0.08f + 6.f * (1.f - contour) * (1.f - contour), c.sr));
	// The note, the third, the overtone, and the modulator
	const std::array<float, 4> ratios{1.f, 1.26f, 1.f + 6.f * powf(color, 1.3f), 0.52f};
	for (size_t i = 0; i < 4; i++) {
		v.p_.inc[i] = c.incFor(c.hz * ratios[i]);
		p.sweep[i] = sweepFor(c.hz * ratios[i], depth, c.maxHz, fall, c.sr);
	}
	v.p_.half = c.hz * (std::max(1.26f, (p.levelC != 0) ? ratios[2] : 0.f) + 1.f) * (1.f + 0.5f * depth) < kDullPercHz;
}

[[gnu::noinline]] void renderPerc(Voice& v, int16_t* __restrict out, int32_t n, bool half) {
	auto& d = v.s_.perc;
	const auto& p = v.p_.e.perc;
	const int16x8_t shape = sweepShape(p.pitchKeep, half);
	const int32_t keep = half ? p.pitchKeep.by16 : p.pitchKeep.by8;
	int32_t pitchEnv = d.pitchEnv;
	auto swoop = [&](size_t k) { return Swoop(v.phase_[k], v.p_.inc[k], p.sweep[k], half); };
	Swoop note = swoop(0);
	Swoop third = swoop(1);
	Swoop overtone = swoop(2);
	Swoop mod = swoop(3);
	const bool rings = p.levelC != 0 && d.overtoneEnv != 0;
	Fade level(d.overtoneEnv, p.overtoneKeep, half, p.levelC);
	constexpr int16_t kLevelA = static_cast<int16_t>(kPercLevel * trimFor(Kind::PERC) * 16384.f);
	for (int32_t i = stepsFor(n, half); i > 0; i--, out += 8) {
		const int16x8_t pm = times(roughSine8(mod.next(pitchEnv, shape)), p.index);
		const int16x8_t a = sine8(vaddq_s16(note.next(pitchEnv, shape), pm));
		int16x8_t x = vaddq_s16(times(a, kLevelA), times(sine8(third.next(pitchEnv, shape)), p.levelB));
		if (rings) {
			const int16x8_t ride = times(a, fixed16(0.08f, 16));
			x = vaddq_s16(x, times(sine8(vaddq_s16(overtone.next(pitchEnv, shape), ride)), level.next()));
		}
		pitchEnv = kept(pitchEnv, keep);
		vst1q_s16(out, x);
	}
	const bool cut = cutsShort(n, half);
	v.phase_[0] += note.gone(cut);
	v.phase_[1] += third.gone(cut);
	v.phase_[2] += overtone.gone(cut);
	v.phase_[3] += mod.gone(cut);
	d.pitchEnv = after(d.pitchEnv, p.pitchKeep, n);
	d.overtoneEnv = after(d.overtoneEnv, p.overtoneKeep, n);
}

void settlePerc(Voice& v) {
	auto& d = v.s_.perc;
	if (under(d.pitchEnv, kSweepOver / kPercMaxDepth)) {
		d.pitchEnv = 0;
	}
	if (under(d.overtoneEnv, goneFor(Kind::PERC) / (kPercLevel * kPercMaxOvertone))) {
		d.overtoneEnv = 0; // The overtone is gone
	}
}

// Cyc Tone ------------------------------------------------------------------------------------------------------------
// Two-operator FM on the note: a sine carrier phase modulated by a sine with a little self feedback, which spreads the
// sidebands into a smooth, slowly falling series.
// - Color: the modulator's ratio, knob / 12, so every 12 steps is a whole number ratio (24 = 2, odd harmonics) and the
//   steps between are inharmonic
// - Shape: modulation index, from a pure sine to a hollow, then folded, spectrum
// - Sweep: an extra burst of index at the start that falls away
// - Contour: how fast the index fades, from never (0) to a pluck that settles on a sine (127)

constexpr std::array<float, 5> kToneShapeKnob{0.f, 32.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 5> kToneIndex{0.f, 0.07f, 0.17f, 0.5f, 1.2f}; ///< cycles
constexpr std::array<float, 4> kToneSweepKnob{0.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 4> kToneBurst{0.f, 0.1f, 1.2f, 0.12f};
constexpr std::array<float, 4> kToneBurstTime{0.05f, 0.1f, 0.05f, 2.f};
constexpr double kToneFeedback = 0.127;
constexpr std::array<float, 5> kToneContourKnob{0.f, 48.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 5> kToneIndexTime{4.6f, 3.f, -1.2f, -3.5f, -4.6f}; ///< ln(seconds to fall 60 dB)
constexpr float kToneLevel = 0.125f;
constexpr float kToneMaxIndex = 1.2f; ///< The most of the index and of the burst

/// The modulator's sine, a cycle in 512 steps
PLACE_SDRAM_RODATA constexpr std::array<int16_t, 512> kToneSine = [] {
	std::array<int16_t, 512> table{};
	for (int32_t i = 0; i < 512; i++) {
		const double x = 6.283185307179586 / 512. * ((i > 256) ? i - 512 : i);
		table[i] = static_cast<int16_t>(sine_q31::taylorSine(x) * 32767.);
	}
	return table;
}();
CYC_SMALL void startTone(Voice& v) {
	auto& d = v.s_.tone;
	d.last = 0;
	d.indexEnv = kOne;
	d.burstEnv = kOne; // the sweep's burst
}

CYC_SMALL void prepareTone(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.tone;
	const float shapeKnob = c.st.macro[1] * 127.f;
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contourKnob = c.st.macro[3] * 127.f;
	const float modHz = c.hz * c.st.macro[0] * (127.f / 12.f);

	v.p_.inc[0] = c.incFor(c.hz);
	v.p_.inc[1] = c.incFor(modHz);
	const float index = interp(kToneShapeKnob, kToneIndex, shapeKnob);
	const float burst = interp(kToneSweepKnob, kToneBurst, sweepKnob);
	p.index = fixed16(index * 0.25f, 16);
	p.indexKeep = keepFor(
	    (contourKnob < 1.f) ? 1.f : decayFor(expf(interp(kToneContourKnob, kToneIndexTime, contourKnob)), c.sr));
	p.burst = fixed16(burst * 0.25f, 16);
	p.burstKeep = keepFor(decayFor(interp(kToneSweepKnob, kToneBurstTime, sweepKnob), c.sr));
	// The half rate, once the modulation is down to what fits it
	p.restHz = c.hz + modHz * 2.f;
	p.indexHz = modHz * 6.28f * index * 4.6566129e-10f; // of an envelope in q31
	p.burstHz = modHz * 6.28f * burst * 4.6566129e-10f;
	v.p_.half = p.restHz < kDullHz;
}

bool settleTone(Voice& v) {
	auto& d = v.s_.tone;
	// The modulation moves the carrier's phase by up to idx cycles
	constexpr float kGone = goneFor(Kind::TONE) / (kToneLevel * 6.2831853f * kToneMaxIndex);
	if (under(d.indexEnv, kGone)) {
		d.indexEnv = 0;
	}
	if (under(d.burstEnv, kGone)) {
		d.burstEnv = 0;
	}
	const auto& p = v.p_.e.tone;
	return p.restHz + p.indexHz * static_cast<float>(d.indexEnv) + p.burstHz * static_cast<float>(d.burstEnv) < kDullHz;
}

[[gnu::noinline]] void renderTone(Voice& v, int16_t* __restrict out, int32_t n, bool half) {
	auto& d = v.s_.tone;
	const auto& p = v.p_.e.tone;
	constexpr int16_t kLevel = static_cast<int16_t>(kToneLevel * trimFor(Kind::TONE) * 16384.f);
	constexpr int32_t kFeedback = static_cast<int32_t>(kToneFeedback * 131072.); // of an int16, in phase
	const int32_t steps = stepsFor(n, half);
	Turn car(v.phase_[0], v.p_.inc[0], half);
	if ((p.index != 0 && d.indexEnv != 0) || (p.burst != 0 && d.burstEnv != 0)) {
		// The modulator feeds back a sample late, so its samples follow one another, at the full rate always
		uint32_t mod = v.phase_[1] + (1u << 22); // to the nearest step
		const uint32_t inc = v.p_.inc[1];
		int32_t last = d.last;
		auto next = [&]() __attribute__((always_inline)) {
			mod += inc;
			last = kToneSine[(mod + static_cast<uint32_t>(last * kFeedback)) >> 23];
			return static_cast<int16_t>(last);
		};
		if (half) {
			auto everyOther = [&](int32_t from, int32_t to) __attribute__((always_inline)) {
				for (int32_t i = from; i < to; i++) {
					out[i] = next();
					next();
				}
			};
			everyOther(0, n >> 1);
			d.last = static_cast<int16_t>(last);
			everyOther(n >> 1, steps * 8);
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				out[i] = next();
			}
			d.last = static_cast<int16_t>(last);
		}
		Fade index(d.indexEnv, p.indexKeep, half, p.index);
		Fade burst(d.burstEnv, p.burstKeep, half, p.burst);
		for (int32_t i = steps; i > 0; i--, out += 8) {
			const int16x8_t m = vld1q_s16(out);
			const int16x8_t pm = vshlq_n_s16(vaddq_s16(times(m, index.next()), times(m, burst.next())), 2);
			vst1q_s16(out, times(sine8(vaddq_s16(car.next(), pm)), kLevel));
		}
	}
	else {
		// No index: just the carrier
		for (int32_t i = steps; i > 0; i--, out += 8) {
			vst1q_s16(out, times(sine8(car.next()), kLevel));
		}
	}
	d.indexEnv = after(d.indexEnv, p.indexKeep, n);
	d.burstEnv = after(d.burstEnv, p.burstKeep, n);
}

// Cyc Chord -----------------------------------------------------------------------------------------------------------
// Four voices playing a chord from one note. Each voice is a sine bent towards a hollow, then a buzzy wave.
// - Color: the voicing, in 8 steps: unison, close, close, first inversion, dropped, second inversion, close with the
//   octave, spread
// - Shape: the chord, one of kNumChordShapes
// - Sweep: the wave, from sine through hollow (odd harmonics) to buzzy (all harmonics)
// - Contour: how fast the wave mellows back towards a sine

/// Semitones above the root for each voice. The same chords in the same order as the Cycles' CHORD machine (measured
/// from its output): three-note chords double the root.
constexpr std::array<std::array<int8_t, 4>, kNumChordShapes> kChords{{
    {0, 0, 12, 19}, // root, octave and fifth
    {0, 0, 0, 0},   // unison
    {0, 0, 0, 0},   // unison
    {0, 3, 7, 0},   // minor
    {0, 4, 7, 0},   // major
    {0, 2, 7, 0},   // sus2
    {0, 5, 7, 0},   // sus4
    {0, 3, 7, 10},  // m7
    {0, 4, 7, 10},  // 7
    {0, 3, 7, 11},  // m(maj7)
    {0, 4, 7, 11},  // maj7
    {0, 5, 7, 10},  // 7sus4
    {0, 3, 6, 9},   // dim7
    {0, 3, 7, 14},  // m(add9)
    {0, 4, 7, 14},  // add9
    {0, 3, 7, 9},   // m6
    {0, 4, 7, 9},   // 6
    {0, 3, 6, 0},   // dim
    {0, 4, 6, 0},   // (b5)
    {0, 3, 6, 10},  // m7b5
    {0, 4, 6, 10},  // 7b5
    {0, 4, 8, 0},   // aug
    {0, 3, 8, 10},  // m7#5
    {0, 4, 8, 10},  // 7#5
    {0, 3, 7, 8},   // m(b6)
    {0, 3, 10, 14}, // m9 (no 5th)
    {0, 4, 10, 14}, // 9 (no 5th)
    {0, 4, 6, 14},  // add9 b5
    {0, 4, 6, 11},  // maj7b5
    {0, 4, 10, 13}, // 7b9 (no 5th)
    {1, 5, 8, 1},   // a half step up, major
    {0, 5, 7, 8},   // sus4 b6
    {0, 4, 6, 7},   // major add b5
    {0, 4, 5, 9},   // 6 add 4
    {0, 4, 9, 11},  // 6 maj7
    {0, 4, 11, 14}, // maj9 (no 5th)
    {0, 5, 12, 17}, // fourths
    {0, 7, 12, 19}, // fifths
}};

/// Octaves added to each voice for each voicing
constexpr std::array<std::array<int8_t, 4>, 8> kVoicings{{
    {0, 0, 0, 0},   // unison: everything on the root
    {0, 0, 0, 0},   // close
    {0, 0, 0, 0},   // close
    {1, 0, 0, 0},   // first inversion: root up
    {0, -1, -1, 0}, // dropped: middle voices down
    {1, 1, 0, 0},   // second inversion
    {0, 0, 0, 1},   // close, top voice up an octave
    {0, 1, 1, 1},   // spread
}};

constexpr float kChordLevel = 0.045f;
constexpr float kChordMaxWave = 0.22f + 0.12f; ///< The most of odd and fb together
constexpr float kChordFed = 0.02f;             ///< Feedback, in cycles, from which it matters that it's a sample late

CYC_SMALL void startChord(Voice& v) {
	v.s_.chord = {.sweepEnv = kOne, .last = {}};
	spreadPhases(v);
	std::fill(v.phase_.begin() + 4, v.phase_.end(), 0); // The modulators start together
}

CYC_SMALL void prepareChord(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.chord;
	const float colorKnob = c.st.macro[0] * 127.f;
	const int32_t shape =
	    std::clamp<int32_t>(static_cast<int32_t>(c.st.macro[1] * kNumChordShapes), 0, kNumChordShapes - 1);
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];

	const int32_t voicing = std::clamp<int32_t>(static_cast<int32_t>(colorKnob / 16.f), 0, 7);
	float top = 0.f;
	for (size_t i = 0; i < 4; i++) {
		const int32_t semis = (voicing == 0) ? 0 : kChords[shape][i] + 12 * kVoicings[voicing][i];
		// Unison spreads its voices by a few cents, so it's thick rather than just loud
		const float detune = (voicing == 0) ? (static_cast<float>(i) - 1.5f) * 0.004f : 0.f;
		const float hz = std::min(c.hz * exp2f(static_cast<float>(semis) / 12.f + detune), c.maxHz);
		v.p_.inc[i] = c.incFor(hz);
		v.p_.inc[i + 4] = c.incFor(2.f * hz);
		top = std::max(top, hz);
	}
	// Sweep: odd harmonics from a modulator at twice the pitch, then all of them from feedback
	const float odd = 0.22f * std::min(sweep * 2.f, 1.f) * std::min(sweep * 2.f, 1.f);
	const float fb = 0.12f * std::max(sweep - 0.3f, 0.f) / 0.7f;
	p.odd = fixed16(odd, 16);
	p.fb = fixed16(fb, 16);
	p.fed = (fb < kChordFed) ? 0 : fixed(fb, 29);
	p.sweepKeep =
	    keepFor((contour < 0.2f) ? 1.f : decayFor(0.15f / ((contour - 0.2f) * (contour - 0.2f) + 0.002f), c.sr));
	// The half rate, when what the wave adds fits it and the feedback is slight: at once, or from this much of its
	// envelope
	auto fits = [&](float env) {
		return fb * env < kChordFed
		       && top * (1.f + ((odd > 0.f) ? 2.f + 12.57f * odd * env : 0.f) + 25.f * fb * env) < kDullHz;
	};
	v.p_.half = top < kDullHz;
	float env = 1.f;
	while (env > 1e-3f && !fits(env)) {
		env *= 0.7f;
	}
	p.halfFrom = (env == 1.f) ? INT32_MAX : fixed(fits(env) ? env : 0.f, 31);
}

/// Voices on the same pitch whose waves only differ by where they started are one, as loud as they are together. For
/// when the pitches or the phases have changed.
void gatherChord(Voice& v) {
	auto& p = v.p_.e.chord;
	constexpr float kLevel = kChordLevel * trimFor(Kind::CHORD) * 0.5f;
	p.voices = 0;
	for (size_t i = 0; i < 4; i++) {
		// Feedback bends each from its own phase: not the same wave any more, once there's enough of it
		auto same = [&](size_t k) {
			return p.fed == 0 && v.p_.inc[k] == v.p_.inc[i] && v.phase_[k + 4] == v.phase_[i + 4];
		};
		bool counted = false;
		for (size_t k = 0; k < i; k++) {
			counted |= same(k);
		}
		if (counted) {
			continue;
		}
		float re = 1.f;
		float im = 0.f;
		for (size_t k = i + 1; k < 4; k++) {
			if (same(k)) {
				const float by = static_cast<float>(static_cast<int32_t>(v.phase_[k] - v.phase_[i])) * 1.4629181e-9f;
				re += cosf(by);
				im += sinf(by);
			}
		}
		const float size = sqrtf(re * re + im * im);
		p.voice[p.voices++] = {static_cast<uint8_t>(i), fixed16(size * kLevel),
		                       static_cast<uint32_t>(fixed(atan2f(im, re) * 0.31830989f, 31))};
	}
}

/// The chord's samples, with the odd harmonics (rocked) and a little feedback (fed).
[[gnu::noinline]] void chordLoop(Voice& v, int16_t* __restrict out, int32_t n, bool half, bool rocked, bool fed) {
	const int32_t env = v.s_.chord.sweepEnv;
	const auto& p = v.p_.e.chord;
	const int32_t steps = stepsFor(n, half);
	const Fade oddFrom(env, p.sweepKeep, half, p.odd);
	const Fade fbFrom(env, p.sweepKeep, half, p.fb);
	for (int32_t k = 0; k < p.voices; k++) {
		const auto& voice = p.voice[k];
		Turn car(v.phase_[voice.of] + voice.ahead, v.p_.inc[voice.of], half);
		Turn mod(v.phase_[voice.of + 4], v.p_.inc[voice.of + 4], half);
		Fade odd = oddFrom;
		Fade fb = fbFrom;
		for (int32_t i = 0; i < steps * 8; i += 8) {
			int16x8_t at = car.next();
			if (rocked) {
				at = vaddq_s16(at, times(roughSine8(mod.next()), odd.next()));
			}
			if (fed) { // With so little, its own sine will do for the sample before
				at = vaddq_s16(at, times(roughSine8(at), fb.next()));
			}
			const int16x8_t x = times(sine8(at), voice.level);
			vst1q_s16(out + i, (k == 0) ? x : vaddq_s16(vld1q_s16(out + i), x));
		}
	}
}

/// The same with enough feedback to hear that it's a sample late: at the full rate, the four voices side by side
CYC_ONE_BY_ONE void chordFed(Voice& v, int16_t* __restrict out, int32_t n) {
	auto& d = v.s_.chord;
	const auto& p = v.p_.e.chord;
	const int16_t kLevel = fixed16(4.f * kChordLevel * trimFor(Kind::CHORD) * 0.5f);
	// Its phases go through the table on the way to sine8(): without the quarter that's ahead for, and to the nearest
	// step
	constexpr int32_t kBack = -16384 + (1 << (15 - sine_q31::kBits));
	std::array<Turn, 8> turns; // the voices, then their modulators
#pragma GCC unroll 1
	for (size_t k = 0; k < 8; k++) {
		turns[k] = Turn(v.phase_[k] + ((k < 4) ? static_cast<uint32_t>(kBack) << 16 : 0), v.p_.inc[k], false);
	}
	Fade odd(d.sweepEnv, p.sweepKeep, false, p.odd);
	auto [x0, x1, x2, x3] = d.last;
	int32_t env = d.sweepEnv;
	alignas(16) std::array<int16_t, 32> at;
	for (int32_t i = 0; i < n; i += 8) {
		const int16x8_t depth = odd.next();
		int16x8x4_t ph;
		for (size_t k = 0; k < 4; k++) {
			ph.val[k] = vaddq_s16(turns[k].next(), times(roughSine8(turns[k + 4].next()), depth));
		}
		vst4q_s16(at.data(), ph);
		const int32_t fb = kept(env, p.fed);
		env = kept(env, p.sweepKeep.by8);
		auto next = [fb](int16_t& phase, int32_t last) __attribute__((always_inline)) {
			const int32_t to = phase + (mul(last, fb) >> 12);
			phase = static_cast<int16_t>(to);
			return sine_q31::kTable[(static_cast<uint32_t>(to) >> (16 - sine_q31::kBits)) & (sine_q31::kSize - 1)];
		};
		for (size_t j = 0; j < 32; j += 4) {
			x0 = next(at[j], x0);
			x1 = next(at[j + 1], x1);
			x2 = next(at[j + 2], x2);
			x3 = next(at[j + 3], x3);
		}
		ph = vld4q_s16(at.data());
		for (int16x8_t& to : ph.val) {
			to = sine8(vsubq_s16(to, vdupq_n_s16(kBack)));
		}
		const int16x8_t low = vrhaddq_s16(ph.val[0], ph.val[1]);
		const int16x8_t high = vrhaddq_s16(ph.val[2], ph.val[3]);
		vst1q_s16(out + i, times(vrhaddq_s16(low, high), kLevel));
	}
	d.last = {x0, x1, x2, x3};
}

bool settleChord(Voice& v) {
	// The wave moves each voice's phase by up to sweepEnv * (odd + fb) cycles
	if (under(v.s_.chord.sweepEnv, goneFor(Kind::CHORD) / (4.f * kChordLevel * 6.2831853f * kChordMaxWave))) {
		v.s_.chord.sweepEnv = 0;
	}
	return v.s_.chord.sweepEnv <= v.p_.e.chord.halfFrom;
}

void renderChord(Voice& v, int16_t* out, int32_t n, bool half) {
	auto& d = v.s_.chord;
	const auto& p = v.p_.e.chord;
	const bool odd = d.sweepEnv != 0 && p.odd != 0;
	if (odd && !half && p.fed != 0) { // (There's no feedback without)
		chordFed(v, out, n);
	}
	else {
		chordLoop(v, out, n, half, odd, odd && p.fb != 0);
	}
	d.sweepEnv = after(d.sweepEnv, p.sweepKeep, n);
}

// Vtg Snr -------------------------------------------------------------------------------------------------------------
// A vintage-style snare: a two-operator FM body on the note with a pitch sweep, and a cluster of high inharmonic modes
// (fixed in pitch, around 3 to 6 kHz) roughened by noise, the snares.
// - Inharm: the body's modulator ratio, from harmonic to clangy
// - Freq Complex: how strong and dense the high cluster is against the body
// - Pitch Sweep: depth and length of the body's pitch drop
// - Mod Envelope: depth and length of the body's modulation, the knock in the attack

constexpr std::array<float, 4> kVsnrModes{2870.f, 3730.f, 4610.f, 5330.f};
constexpr float kVsnrBody = 0.3f;
constexpr float kVsnrMaxDepth = 1.f;
constexpr float kVsnrMaxModDepth = 0.25f;
/// The most the snares come to for each unit of their envelope: the top cluster level, four modes, and the noise
constexpr float kVsnrMaxSnares = 0.15f * (0.25f * 4.f + 1.5f * 3.f);

CYC_SMALL void startVsnr(Voice& v) {
	auto& d = v.s_.vsnr;
	d = {};
	d.pitchEnv = kOne;
	d.modEnv = kOne;
	d.clusterEnv = 1.f;
	for (size_t i = 0; i < 4; i++) {
		v.phase_[i + 2] = static_cast<uint32_t>(i) * 0x2545F491u; // The snares'
	}
}

CYC_SMALL void prepareVsnr(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.vsnr;
	const float inharm = c.st.macro[0];
	const float complex = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float menv = c.st.macro[3];

	const float depth = 0.75f * sweep * sweep;
	const float pitchFall = decayFor(0.02f + 0.12f * sweep * sweep, c.sr);
	const float modHz = c.hz * (1.f + 1.41f * inharm);
	p.pitchKeep = keepFor(pitchFall);
	p.modDepth = fixed16(0.25f * menv, 16);
	p.modKeep = keepFor(decayFor(0.01f + 0.15f * menv * menv, c.sr));
	v.p_.inc[0] = c.incFor(c.hz);
	v.p_.inc[1] = c.incFor(modHz);
	p.sweep = sweepFor(c.hz, depth, c.maxHz, pitchFall, c.sr);
	p.modSweep = sweepFor(modHz, depth, c.maxHz, pitchFall, c.sr);
	v.p_.half = (c.hz + modHz * (1.f + 1.57f * menv)) * (1.f + depth) < kHalfRateHz;
	// The body follows the amp decay. The snares have their own 0.25 s decay, and only feel the amp decay half as much,
	// so at short decays they ring past the body and at long ones the body rings past them.
	p.clusterFall = decayFor(0.25f, c.sr);
	p.sqrtAmpFall = sqrtf(v.p_.ampCoef);
	p.ampCoef64 = power(v.p_.ampCoef, 64);
	for (size_t i = 0; i < 4; i++) {
		v.p_.inc[i + 2] = c.incFor(kVsnrModes[i]);
	}
	p.clusterLevel = 0.15f * (0.25f + 0.75f * complex);
	p.roughness = fixed16((0.05f + 0.25f * complex) * 0.5f);
	p.bp = poles(3500.f, 0.9f, true, 1.f, c.sr);
}

void settleVsnr(Voice& v) {
	auto& d = v.s_.vsnr;
	if (under(d.pitchEnv, kSweepOver / kVsnrMaxDepth)) {
		d.pitchEnv = 0;
	}
	constexpr float gone = goneFor(Kind::VSNR);
	// The body's modulation moves its phase by up to modDepth * modEnv cycles
	if (under(d.modEnv, gone / (kVsnrBody * 6.2831853f * kVsnrMaxModDepth))) {
		d.modEnv = 0;
	}
	d.sqrtAmp = sqrtf(v.common_.amp);
	// Once the amp envelope is on them, the snares come out at min(clusterEnv, sqrt(amp)) at most
	if (kVsnrMaxSnares * std::min(d.clusterEnv, d.sqrtAmp) < gone) {
		d.clusterEnv = 0.f;
	}
}

/// The body, before its envelope
CYC_SMALL void renderVsnr(Voice& v, int16_t* __restrict out, int32_t n, bool half) {
	auto& d = v.s_.vsnr;
	const auto& p = v.p_.e.vsnr;
	const int16x8_t shape = sweepShape(p.pitchKeep, half);
	const int32_t keep = half ? p.pitchKeep.by16 : p.pitchKeep.by8;
	int32_t pitchEnv = d.pitchEnv;
	Swoop body(v.phase_[0], v.p_.inc[0], p.sweep, half);
	Swoop mod(v.phase_[1], v.p_.inc[1], p.modSweep, half);
	Fade depth(d.modEnv, p.modKeep, half, p.modDepth);
	for (int32_t i = stepsFor(n, half); i > 0; i--, out += 8) {
		const int16x8_t pm = times(roughSine8(mod.next(pitchEnv, shape)), depth.next());
		vst1q_s16(out, sine8(vaddq_s16(body.next(pitchEnv, shape), pm)));
		pitchEnv = kept(pitchEnv, keep);
	}
	v.phase_[0] += body.gone(cutsShort(n, half));
	v.phase_[1] += mod.gone(cutsShort(n, half));
	d.pitchEnv = after(d.pitchEnv, p.pitchKeep, n);
	d.modEnv = after(d.modEnv, p.modKeep, n);
}

/// The snares, and each at its own envelope. The amp envelope is in what this leaves, unless Punch comes first, which
/// wants it still to come.
CYC_SMALL void finishVsnr(Voice& v, int16_t* __restrict out, int32_t n) {
	auto& d = v.s_.vsnr;
	const auto& p = v.p_.e.vsnr;
	constexpr float kTrim = trimFor(Kind::VSNR) * 0.5f;
	const float amp = v.common_.amp;
	const float ampTo = amp * power(v.p_.ampCoef, n);
	const float clusterTo = d.clusterEnv * power(p.clusterFall, n);
	const float sqrtAmpTo = d.sqrtAmp * power(p.sqrtAmpFall, n);
	/// From one level to another, a line through n samples
	auto line = [n](float from, float to) {
		const float step = (to - from) / static_cast<float>(n);
		std::array<int16_t, 8> at;
		for (int32_t i = 0; i < 8; i++) {
			at[i] = fixed16(from + step * static_cast<float>(i));
		}
		return std::pair{vld1q_s16(at.data()), fixed16(step * 8.f)};
	};
	const bool punch = v.p_.punch;
	auto [body, bodyStep] = line(kVsnrBody * kTrim * (punch ? 1.f : amp), kVsnrBody * kTrim * (punch ? 1.f : ampTo));
	if (d.clusterEnv == 0.f) {
		for (int32_t i = 0; i < n; i += 8) {
			vst1q_s16(out + i, times(vld1q_s16(out + i), body));
			body = vaddq_s16(body, vdupq_n_s16(bodyStep));
		}
	}
	else {
		// Four modes, each phase-jittered by band passed noise. What they and the noise add up to reaches 4 at most.
		alignas(16) std::array<int16_t, kChunk> band;
		{
			Noise noise(v.common_.rng);
			Filter bp(p.bp, d.bp);
			float32x4_t before = vcombine_f32(vdup_n_f32(0.f), vld1_f32(d.in));
			for (int32_t i = 0; i < n; i += 8) {
				const auto [lo, hi] = floats(noise.next());
				const int32x4_t a = vcvtq_n_s32_f32(bp.next(vsubq_f32(lo, vextq_f32(before, lo, 2))), 14);
				const int32x4_t b = vcvtq_n_s32_f32(bp.next(vsubq_f32(hi, vextq_f32(lo, hi, 2))), 14);
				vst1q_s16(&band[i], vcombine_s16(vqmovn_s32(a), vqmovn_s32(b)));
				before = hi;
			}
			bp.keep(d.bp);
			vst1_f32(d.in, vget_high_f32(before));
			v.common_.rng = noise.state();
		}
		// (Before Punch, with the amp envelope still to come, they grow as it falls)
		float gain = p.clusterLevel * kTrim * 4.f;
		int32_t up = 0;
		for (float over = punch ? gain * std::min(d.clusterEnv, d.sqrtAmp) / std::max(amp, 1e-5f) : 0.f; over > 0.7f;
		     over *= 0.5f) {
			gain *= 0.5f;
			up++;
		}
		auto [level, levelStep] = line(gain * std::min(d.clusterEnv, d.sqrtAmp) / (punch ? std::max(amp, 1e-5f) : 1.f),
		                               gain * std::min(clusterTo, sqrtAmpTo) / (punch ? std::max(ampTo, 1e-5f) : 1.f));
		std::array<uint32_t, 4> at;
		std::array<int16x8_t, 4> spread;
		for (size_t k = 0; k < 4; k++) {
			const Turn turn(v.phase_[k + 2], v.p_.inc[k + 2], false);
			at[k] = turn.at;
			spread[k] = turn.spread;
		}
		for (int32_t i = 0; i < n; i += 8) {
			const int16x8_t nz = vld1q_s16(&band[i]);
			// Mode k is jittered by k times the noise: in phase, multiplying the offset wraps it as the phase does
			const int16x8_t jitter = vshlq_n_s16(times(nz, p.roughness), 3);
			int16x8_t by = vdupq_n_s16(0);
			int16x8_t x = vaddq_s16(vshrq_n_s16(nz, 1), vshrq_n_s16(nz, 2)); // 1.5 of it, q13
			for (size_t k = 0; k < 4; k++) {
				by = vaddq_s16(by, jitter);
				const int16x8_t phase = vaddq_s16(vdupq_n_s16(static_cast<int16_t>(at[k] >> 16)), spread[k]);
				at[k] += v.p_.inc[k + 2] << 3;
				x = vsraq_n_s16(x, roughSine8(vaddq_s16(phase, by)), 4); // a quarter of each
			}
			vst1q_s16(out + i, vqaddq_s16(times(vld1q_s16(out + i), body),
			                              vqshlq_s16(times(x, level), vdupq_n_s16(static_cast<int16_t>(up)))));
			body = vaddq_s16(body, vdupq_n_s16(bodyStep));
			level = vaddq_s16(level, vdupq_n_s16(levelStep));
		}
	}
	d.clusterEnv = clusterTo;
	d.sqrtAmp = sqrtAmpTo;
}

/// Vtg Snr's level: its snares outlast the amp envelope at short decays. It ends no later than at the amp envelope's
/// -100 dB, where every engine used to end.
float vsnrLevel(const Voice& v) {
	const float amp = v.common_.amp;
	if (amp * v.p_.e.vsnr.ampCoef64 < 1e-5f) {
		return amp;
	}
	return std::max(amp, std::min(v.s_.vsnr.clusterEnv, sqrtf(amp)));
}

// clap eng ------------------------------------------------------------------------------------------------------------
// Three quick claps of band passed noise, then a tail through a resonant body that drops fast, then rings on. The amp
// decay shapes only the tail, so the claps stay the same at any decay. The note moves the body and filters.
// - Body Char: brightness of the claps and the body's resonance, from a dull thud to a ringing box
// - Balance: the tail against the claps, from all tail to claps alone
// - Spacing Crunch: the gap between claps (6 to 24 ms), and grit in the noise as it goes up
// - Body Envelope: how fast the tail darkens

constexpr int32_t kClapBursts = 3;
/// A clap's envelope below this is over: -75 dB, under a tail that has only just begun
constexpr float kClapOver = 2e-4f;
/// Its tail under this can do without some of its top
constexpr float kClapFaint = 0.5f;

CYC_SMALL void startClap(Voice& v, const Ctx& c) {
	auto& d = v.s_.clap;
	d = {};
	d.tailEnv = kOne;
	d.bodyEnv = kOne;
	const float spacing = 0.006f + 0.018f * c.st.macro[2];
	v.common_.ampHold = (static_cast<uint32_t>(spacing * kClapBursts * c.sr) + 4) & ~7u; // in eights, as we work
}

/// The filters, for the rate they go at
CYC_SMALL void tuneClap(Voice& v) {
	auto& p = v.p_.e.clap;
	const float sr = v.p_.sampleRate * (p.halved ? 0.5f : 1.f);
	const float noise = p.halved ? 0.70711f : 1.f; // half as many samples of noise put twice the power in a band
	const float pitch = static_cast<float>(v.p_.phaseIncrement) * kPhaseToCycles * v.p_.sampleRate
	                    / 261.63f; // the note moves the filters, C4 = as measured
	const float bodyChar = v.p_.macro[0];
	p.bp = poles(1000.f * pitch, 1.1f, true, noise, sr);
	p.bp2 = poles(2400.f * pitch, 1.5f, true, noise, sr);
	p.body = poles(900.f * pitch, 1.f + 9.f * bodyChar, true, 1.f / (1.f + 4.f * bodyChar), sr); // it peaks at its Q
}

CYC_SMALL void prepareClap(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.clap;
	const float bodyChar = c.st.macro[0];
	const float balance = c.st.macro[1];
	const float crunch = c.st.macro[2];
	const float bodyEnvKnob = c.st.macro[3];
	constexpr float kTrim = trimFor(Kind::CLAP) * 0.5f;

	p.halved = v.common_.halved;
	p.spacing = static_cast<int32_t>((0.006f + 0.018f * crunch) * c.sr);
	p.burstFall = decayFor(0.022f, c.sr);
	p.bodyKeep = keepFor(decayFor(0.05f + 1.5f * (1.f - bodyEnvKnob) * (1.f - bodyEnvKnob), c.sr));
	p.burstLevel = 0.4f * (0.8f + 0.4f * balance) * kTrim;
	p.tailLevel = 0.416f * (1.f - balance * balance) * kTrim;
	p.burstBright = 0.3f + 1.5f * bodyChar * bodyChar;
	p.tailKeep = keepFor(decayFor(0.2f, c.sr));             // the tail's first drop, before the amp decay takes over
	const float grit = std::max(crunch - 0.4f, 0.f) * 1.6f; // sample-and-hold roughness
	p.holdSamples = 1 + static_cast<int32_t>(grit * 6.f);
	// Its tail, once the claps are over, if there's no grit in it and its bands are low enough
	v.p_.half = p.holdSamples == 1 && c.hz < 440.f;
	tuneClap(v);
}

/// Whether the claps are over and the tail well on its way out
bool settleClap(Voice& v) {
	return v.s_.clap.burstIndex == kClapBursts && v.s_.clap.burstEnv < kClapOver && v.common_.amp < kClapFaint;
}

/// Goes to half the rate, or back to all of it
CYC_SMALL void rateClap(Voice& v, bool half) {
	auto& d = v.s_.clap;
	v.p_.e.clap.halved = half;
	tuneClap(v);
	const float by = half ? 2.f : 0.5f; // how far they go in a sample
	slow(d.bp1, by);
	slow(d.bp2, by);
	slow(d.body, by);
}

[[gnu::noinline]] void renderClap(Voice& v, int16_t* __restrict out, int32_t whole, bool half) {
	auto& d = v.s_.clap;
	const auto& p = v.p_.e.clap;
	const int32_t n = half ? whole >> 1 : whole;
	constexpr float kQ31 = 4.6566129e-10f;
	alignas(16) std::array<float, kChunk + 4> x; // with the two before in front
	alignas(16) std::array<float, kChunk> low;
	alignas(16) std::array<float, kChunk> high;
	alignas(16) std::array<float, kChunk> mix;
	std::copy_n(d.noise, 2, &x[2]);
	if (p.holdSamples == 1) {
		Noise noise(v.common_.rng);
		for (int32_t i = 0; i < n; i += 8) {
			const auto [lo, hi] = floats(noise.next());
			vst1q_f32(&x[4 + i], lo);
			vst1q_f32(&x[8 + i], hi);
		}
		v.common_.rng = noise.state();
	}
	else {
		uint32_t& rng = v.common_.rng;
		for (int32_t i = 0; i < n; i++) {
			if (d.holdLeft-- <= 0) {
				rng ^= rng << 13;
				rng ^= rng >> 17;
				rng ^= rng << 5;
				d.held = static_cast<float>(static_cast<int32_t>(rng)) * kQ31;
				d.holdLeft = p.holdSamples - 1;
			}
			x[4 + i] = d.held;
		}
	}
	std::copy_n(&x[2 + n], 2, d.noise);
	{
		Filter one(p.bp, d.bp1);
		Filter two(p.bp2, d.bp2);
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t in = vsubq_f32(vld1q_f32(&x[4 + i]), vld1q_f32(&x[2 + i]));
			vst1q_f32(&low[i], one.next(in));
			vst1q_f32(&high[i], two.next(in));
		}
		one.keep(d.bp1);
		two.keep(d.bp2);
	}

	// The claps, until the last has died away
	int32_t tailFrom = 0;
	const bool clapping = d.burstIndex < kClapBursts || d.burstEnv >= kClapOver;
	if (clapping) {
		float burst = d.burstEnv;
		for (int32_t i = 0; i < n; i++) {
			if (d.burstIndex < kClapBursts && --d.samplesToBurst <= 0) {
				burst = p.burstLevel;
				d.burstIndex++;
				d.samplesToBurst = p.spacing;
				tailFrom = i;
			}
			mix[i] = burst;
			burst *= p.burstFall;
		}
		d.burstEnv = burst;
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t y = vmlaq_n_f32(vld1q_f32(&low[i]), vld1q_f32(&high[i]), p.burstBright);
			vst1q_f32(&mix[i], vmulq_f32(y, vld1q_f32(&mix[i])));
		}
	}

	if (d.burstIndex == kClapBursts) {
		// The tail, from the last clap on. It drops to a fifth fast, and the amp decay takes it from there.
		auto levelFor = [&p](int32_t env) { return (0.2f + 0.8f * kQ31 * static_cast<float>(env)) * p.tailLevel; };
		const float dark = 0.5f * kQ31 * static_cast<float>(d.bodyEnv); // band 2 in it, less and less
		const float from = levelFor(d.tailEnv);
		d.tailEnv = after(d.tailEnv, p.tailKeep, whole);
		d.bodyEnv = after(d.bodyEnv, p.bodyKeep, whole);
		const float32x4_t step = vdupq_n_f32((levelFor(d.tailEnv) - from) * 4.f / static_cast<float>(n));
		float32x4_t level = vdupq_n_f32(from);
		std::fill_n(low.begin(), tailFrom, 0.f);
		std::fill_n(high.begin(), tailFrom, 0.f);
		Filter body(p.body, d.body);
		float32x4_t before = vcombine_f32(vdup_n_f32(0.f), vld1_f32(d.bright));
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t bright = vmlaq_n_f32(vld1q_f32(&low[i]), vld1q_f32(&high[i]), dark);
			const float32x4_t y = vaddq_f32(bright, body.next(vsubq_f32(bright, vextq_f32(before, bright, 2))));
			float32x4_t made = vmulq_f32(y, level);
			if (clapping) {
				made = vaddq_f32(made, vld1q_f32(&mix[i]));
			}
			vst1_s16(out + i, vqmovn_s32(vcvtq_n_s32_f32(made, 15)));
			level = vaddq_f32(level, step);
			before = bright;
		}
		body.keep(d.body);
		vst1_f32(d.bright, vget_high_f32(before));
		return;
	}
	for (int32_t i = 0; i < n; i += 4) {
		vst1_s16(out + i, vqmovn_s32(vcvtq_n_s32_f32(vld1q_f32(&mix[i]), 15)));
	}
}

/// Punch: a soft clipper driven hard at the start and easing off over about 60 ms, which squares up and lifts the
/// attack like a compressor slamming. In place on n samples, its envelope going from one value to another.
[[gnu::noinline]] void punch(int16_t* buf, int32_t n, float from, float to, float trim) {
	// softClip(x * drive) * (1 + e / 2) / drive, with drive = 2 + 2e, on what the engine makes before its level trim
	const float in = (2.f / 3.f / 2.f) / trim;
	const float up = trim / 4.f;
	auto driveFor = [in](float e) { return fixed((2.f + 2.f * e) * in, 31); };
	auto levelFor = [up](float e) { return fixed((1.f + 0.5f * e) / (2.f + 2.f * e) * up, 31); };
	const float eighths = static_cast<float>(n >> 3);
	int32_t drive = driveFor(from);
	const int32_t driveStep = static_cast<int32_t>((driveFor(to) - drive) / eighths);
	int32_t level = levelFor(from);
	const int32_t levelStep = static_cast<int32_t>((levelFor(to) - level) / eighths);
	for (int32_t i = 0; i < n; i += 8) {
		const int16x8_t a = vqshlq_n_s16(times(vld1q_s16(buf + i), static_cast<int16_t>(drive >> 16)), 1);
		const int16x8_t y = times(a, clipGain8(times(a, a))); // a quarter of it
		vst1q_s16(buf + i, vqshlq_n_s16(times(y, static_cast<int16_t>(level >> 16)), 3));
		drive += driveStep;
		level += levelStep;
	}
}

/// The amp envelope and drive, so the tail cleans up as it dies away, into q31 (1 = full scale, where it clips). The
/// envelope starts at gain, drive included, and is multiplied by keep8 every eight samples.
template <bool kDriven>
[[gnu::noinline, gnu::hot]] void output(const int16_t* __restrict in, int32_t* __restrict out, int32_t n, float gain,
                                        const Keep& keep) {
	// The envelope in all 15 bits: 1 is 2 (in's top), or that over the curve's 3, down by its own shift
	gain *= kDriven ? 2.f / 3.f : 1.f;
	int32_t up = 0;
	while (gain >= 0.9999f) {
		gain *= 0.5f;
		up++;
	}
	if constexpr (!kDriven) {
		while (gain < 0.4999f && up > -16) {
			gain *= 2.f;
			up--;
		}
	}
	Fade env(fixed(gain, 31), keep, false, 32767);
	const int16x8_t up16 = vdupq_n_s16(static_cast<int16_t>(up));
	const int32x4_t up32 = vdupq_n_s32(up + 2);
	for (int32_t i = 0; i < n; i += 8) {
		const int16x8_t x = vld1q_s16(in + i);
		int32x4x2_t y;
		if constexpr (kDriven) {
			const int16x8_t a = vqshlq_s16(times(x, env.next()), up16);
			const int16x8_t g = clipGain8(times(a, a));
			y.val[0] = vqshlq_n_s32(vmull_s16(vget_low_s16(a), vget_low_s16(g)), 3);
			y.val[1] = vqshlq_n_s32(vmull_s16(vget_high_s16(a), vget_high_s16(g)), 3);
		}
		else {
			const int16x8_t e = env.next();
			y.val[0] = vqshlq_s32(vmull_s16(vget_low_s16(x), vget_low_s16(e)), up32);
			y.val[1] = vqshlq_s32(vmull_s16(vget_high_s16(x), vget_high_s16(e)), up32);
		}
		vst1q_s32(out + i, y.val[0]);
		vst1q_s32(out + i + 4, y.val[1]);
	}
}

/// The same with the drive, from the half rate: n samples from n / 2, which it leaves driven, and the three before
/// those, driven too. The curve works on half as many samples, and rise() comes after it.
[[gnu::noinline, gnu::hot]] void outputRising(int16_t* __restrict x, int32_t* __restrict out, int32_t n, float gain,
                                              const Keep& keep) {
	gain *= 2.f / 3.f;
	int32_t up = 0;
	for (; gain >= 0.9999f; up++) {
		gain *= 0.5f;
	}
	Fade env(fixed(gain, 31), keep, true, 32767);
	const int16x8_t up16 = vdupq_n_s16(static_cast<int16_t>(up));
	const int16x8_t none = vdupq_n_s16(0);
	int16x8_t before = vld1q_s16(x - 8);
	for (int32_t i = 0; i < n; i += 16, x += 8, out += 16) {
		const int16x8_t a = vqshlq_s16(times(vld1q_s16(x), env.next()), up16);
		const int16x8_t y = vqshlq_n_s16(times(a, clipGain8(times(a, a))), 2);
		vst1q_s16(x, y);
		const int16x8x2_t both = risen(before, y);
		before = y;
		if (n - i == 8) {
			const int16x4x4_t eight{vget_low_s16(none), vget_low_s16(both.val[0]), vget_low_s16(none),
			                        vget_low_s16(both.val[1])};
			vst4_s16(reinterpret_cast<int16_t*>(out), eight);
			break;
		}
		const int16x8x4_t sixteen{none, both.val[0], none, both.val[1]}; // The top halves of q31
		vst4q_s16(reinterpret_cast<int16_t*>(out), sixteen);
	}
}

/// At the start of a chunk: what has died away is let go of. Returns whether the engine can go at the half rate, if its
/// settings let it.
bool settle(Voice& v, Kind kind) {
	switch (kind) {
	case Kind::KIK:
		return settleKik(v);
	case Kind::SNR:
		settleSnr(v);
		return true;
	case Kind::METAL:
		settleMetal(v);
		return false;
	case Kind::PERC:
		settlePerc(v);
		return true;
	case Kind::TONE:
		return settleTone(v);
	case Kind::CHORD:
		return settleChord(v);
	case Kind::VSNR:
		settleVsnr(v);
		return true;
	case Kind::CLAP:
		return settleClap(v);
	default:
		return true;
	}
}

/// n samples (eight more may be written) of the part of an engine that can go at the half rate, or all of it
void render(Voice& v, Kind kind, int16_t* out, int32_t n, bool half) {
	switch (kind) {
	case Kind::KIK:
		renderKik(v, out, n, half);
		break;
	case Kind::SNR:
		renderSnr(v, out, n, half);
		break;
	case Kind::METAL:
		renderMetal(v, out, n);
		break;
	case Kind::PERC:
		renderPerc(v, out, n, half);
		break;
	case Kind::TONE:
		renderTone(v, out, n, half);
		break;
	case Kind::CHORD:
		renderChord(v, out, n, half);
		break;
	case Kind::VSNR:
		renderVsnr(v, out, n, half);
		break;
	case Kind::CLAP:
		renderClap(v, out, n, half);
		break;
	case Kind::NUM_KINDS:
		break;
	}
	// The oscillators' own way through the run: a sweep's on top is in already
	uint32x4_t turned = vdupq_n_u32(static_cast<uint32_t>(n));
	for (size_t i = 0; i < 8; i += 4) {
		vst1q_u32(&v.phase_[i], vmlaq_u32(vld1q_u32(&v.phase_[i]), vld1q_u32(&v.p_.inc[i]), turned));
	}
}

/// Every oscillator n samples on (or back)
void turnBy(Voice& v, int32_t n) {
	for (size_t i = 0; i < 8; i++) {
		v.phase_[i] += v.p_.inc[i] * static_cast<uint32_t>(n);
	}
}

} // namespace

// Voice ---------------------------------------------------------------------------------------------------------------

void Voice::reset() {
	*this = Voice{};
	kind_ = Kind::NUM_KINDS;
	pendingTrigger_ = false;
	finished_ = true;
	prepared_ = false;
}

CYC_SMALL void Voice::start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	kind_ = kind;
	finished_ = false;
	const uint32_t seed = common_.rng;
	common_ = Common{};
	common_.rng = (seed != 0) ? seed : 0x9E3779B9u;
	common_.amp = 1.f;
	common_.punchEnv = 1.f;
	common_.level = 1.f;
	phase_ = {};
	const Ctx c(settings, sampleRate, static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate);
	switch (kind) {
	case Kind::KIK:
		startKik(*this);
		break;
	case Kind::SNR:
		startSnr(*this);
		break;
	case Kind::METAL:
		startMetal(*this);
		break;
	case Kind::PERC:
		startPerc(*this);
		break;
	case Kind::TONE:
		startTone(*this);
		break;
	case Kind::CHORD:
		startChord(*this);
		break;
	case Kind::VSNR:
		startVsnr(*this);
		break;
	case Kind::CLAP:
		startClap(*this, c);
		break;
	case Kind::NUM_KINDS:
		break;
	}
}

bool Voice::preparedFor(Kind kind, uint32_t phaseIncrement, float sampleRate) const {
	return prepared_ && p_.kind == kind && p_.phaseIncrement == phaseIncrement
	       && std::bit_cast<uint32_t>(p_.sampleRate) == std::bit_cast<uint32_t>(sampleRate) && !moved_;
}

CYC_SMALL void Voice::prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	// A patch cable on a knob or on pitch changes one of these every buffer: only the part that changed is worked out
	// again. Vtg Snr's engine part follows the amp decay too.
	const bool sameAmp = prepared_ && p_.kind == kind && p_.sampleRate == sampleRate && p_.decay == settings.decay
	                     && p_.punch == settings.punch;
	moved_ = false;
	const bool sameDrive = prepared_ && p_.drive == settings.drive;
	const bool sameEngine = prepared_ && p_.kind == kind && p_.sampleRate == sampleRate && p_.macro == settings.macro
	                        && p_.phaseIncrement == phaseIncrement && (sameAmp || kind != Kind::VSNR);
	const bool sameRate = prepared_ && p_.sampleRate == sampleRate;
	const float slower = (prepared_ && phaseIncrement < p_.phaseIncrement)
	                         ? static_cast<float>(phaseIncrement) / static_cast<float>(p_.phaseIncrement)
	                         : 1.f;
	p_.macro = settings.macro;
	p_.decay = settings.decay;
	p_.drive = settings.drive;
	p_.sampleRate = sampleRate;
	p_.phaseIncrement = phaseIncrement;
	p_.kind = kind;
	p_.punch = settings.punch;
	prepared_ = true;

	if (!sameAmp) {
		const DecayCurve& curve = decayCurveFor(kind);
		const bool hold = curve.holdsAtTop && settings.decay >= kHoldKnob;
		const float punchStretch = settings.punch ? 1.25f : 1.f;
		p_.ampCoef = hold ? 1.f : decayFor(ampDecayTime(curve, settings.decay * 127.f) * punchStretch, sampleRate);
		p_.ampKeep = keepFor(p_.ampCoef);
		p_.ampCoef64 = power(p_.ampCoef, kChunk);
	}
	if (!sameDrive) {
		p_.driveGain = driveGainFor(settings.drive);
	}
	if (!sameRate) {
		p_.punchCoef = decayFor(0.18f, sampleRate);
		p_.punchCoef64 = power(p_.punchCoef, kChunk);
	}
	// (Hard driven and high up, what the curve adds would fold back)
	p_.halfDrive = !settings.punch && kind != Kind::SNR && kind != Kind::VSNR
	               && static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate * p_.driveGain < 4000.f;
	if (sameEngine) {
		return;
	}

	p_.inc = {};
	const Ctx c(settings, sampleRate, static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate);
	switch (kind) {
	case Kind::KIK:
		prepareKik(*this, c);
		break;
	case Kind::SNR:
		prepareSnr(*this, c);
		break;
	case Kind::METAL:
		prepareMetal(*this, c);
		break;
	case Kind::PERC:
		preparePerc(*this, c);
		break;
	case Kind::TONE:
		prepareTone(*this, c);
		break;
	case Kind::CHORD:
		prepareChord(*this, c);
		break;
	case Kind::VSNR:
		prepareVsnr(*this, c);
		break;
	case Kind::CLAP:
		prepareClap(*this, c);
		break;
	case Kind::NUM_KINDS:
		break;
	}
	// The filters that follow the note: at a lower pitch they'd coast far too high at the speed they had
	if (slower < 1.f) {
		if (kind == Kind::METAL) {
			slow(s_.metal.hp, slower);
			slow(s_.metal.ring, slower);
		}
		else if (kind == Kind::CLAP) {
			slow(s_.clap.bp1, slower);
			slow(s_.clap.bp2, slower);
			slow(s_.clap.body, slower);
		}
	}
}

CYC_SMALL void Voice::make(Kind kind, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples) {
	bool regather = false; // Cyc Chord's voices have new phases or pitches
	if (pendingTrigger_ || kind != kind_) {
		const bool trigger = pendingTrigger_;
		pendingTrigger_ = false;
		if (!trigger && kind_ == Kind::NUM_KINDS) {
			// Never triggered: nothing to play
			std::fill(out, out + numSamples, 0);
			return;
		}
		start(kind, settings_, phaseIncrement, sampleRate);
		regather = true;
	}
	if (finished_) {
		std::fill(out, out + numSamples, 0);
		return;
	}
	if (!preparedFor(kind, phaseIncrement, sampleRate)) {
		prepare(kind, settings_, phaseIncrement, sampleRate);
		regather = true;
	}
	if (regather && kind == Kind::CHORD) {
		gatherChord(*this);
	}

	alignas(16) std::array<int16_t, kChunk + 8> buf;            // the half rate's last step may be 8 more than wanted
	alignas(16) std::array<int16_t, 8 + kChunk / 2 + 8> halves; // with room for the last few in front
	while (numSamples > 0) {
		// Below -60 dB the voice fades out, then it's done
		if (common_.level < kEndLevel && common_.fading == 0) {
			common_.fading = kChunk;
		}
		const int32_t fading = common_.fading;
		const bool holding = common_.ampHold != 0;
		int32_t n = std::min(numSamples, (fading != 0) ? fading : kChunk);
		if (holding) {
			n = static_cast<int32_t>(std::min(common_.ampHold, static_cast<uint32_t>(n)));
			common_.ampHold -= n;
		}
		const bool half = settle(*this, kind) && p_.half;
		if (kind == Kind::CLAP) {
			if (half != p_.e.clap.halved) {
				rateClap(*this, half);
			}
		}
		else if (half && !common_.halved && common_.started) {
			// What rise() needs of the past, and from there on two samples of the half rate ahead
			turnBy(*this, -12);
			render(*this, kind, &halves[8], 16, true);
			std::copy_n(&halves[13], 3, common_.past.begin());
			common_.pastDriven = false;
		}
		else if (!half && common_.halved) {
			turnBy(*this, -4);
		}
		common_.halved = half;

		// The amp envelope, which waits out any hold, then falls from where the hold left it. Vtg Snr has it in
		// already.
		static constexpr Keep kStill{kOne, kOne, kOne};
		const bool inAlready = kind == Kind::VSNR && !p_.punch;
		const float gain = (inAlready ? 1.f : common_.amp) * p_.driveGain;
		const Keep& keep = (holding || inAlready) ? kStill : p_.ampKeep;
		// Under -20 dB the drive's curve is a straight line, to -60 dB. Vtg Snr's snares are over its envelope.
		const bool driven = p_.drive > 0.f && (kind == Kind::VSNR || gain >= 0.1f);

		// The drive at the half rate too, when nothing at the full rate goes in after the oscillators
		const bool drivenHalf = driven && common_.halved && p_.halfDrive;
		if (drivenHalf != common_.pastDriven) {
			const float by = drivenHalf ? 2.f * gain : 0.5f / std::max(gain, 1e-6f);
			for (int16_t& x : common_.past) {
				x = static_cast<int16_t>(std::clamp(static_cast<float>(x) * by, -32767.f, 32767.f));
			}
			common_.pastDriven = drivenHalf;
		}

		if (common_.halved) {
			std::copy_n(common_.past.begin(), 3, &halves[5]);
			render(*this, kind, &halves[8], n, true);
			if (drivenHalf) {
				outputRising(&halves[8], out, n, gain, keep);
			}
			else {
				rise(&halves[8], buf.data(), n);
			}
			std::copy_n(&halves[5 + (n >> 1)], 3, common_.past.begin());
		}
		else {
			render(*this, kind, buf.data(), n, false);
			if (kind == Kind::CLAP) {
				common_.past = {buf[n - 5], buf[n - 3], buf[n - 1]}; // should it go at the half rate next
				common_.pastDriven = false;
			}
		}
		if (kind == Kind::SNR) {
			finishSnr(*this, buf.data(), n);
		}
		else if (kind == Kind::VSNR) {
			finishVsnr(*this, buf.data(), n);
		}

		// Punch: the amp decay also runs a quarter longer
		if (p_.punch) {
			const float to = common_.punchEnv * ((n == kChunk) ? p_.punchCoef64 : power(p_.punchCoef, n));
			punch(buf.data(), n, common_.punchEnv, to, trimFor(kind));
			common_.punchEnv = to;
		}
		if (fading != 0) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] = static_cast<int16_t>((buf[i] * (fading - i)) / kChunk);
			}
		}

		if (!drivenHalf) {
			(driven ? output<true> : output<false>)(buf.data(), out, n, gain, keep);
		}
		if (!holding) {
			common_.amp *= (n == kChunk) ? p_.ampCoef64 : power(p_.ampCoef, n);
		}
		const float amp = common_.amp;
		common_.started = true;
		out += n;
		numSamples -= n;

		const float level = (kind == Kind::VSNR) ? vsnrLevel(*this) : amp;
		common_.fading = std::max(fading - n, int32_t{0});
		if (fading == 0) {
			common_.level = level;
		}
		else if (common_.fading != 0) {
			common_.level = level * static_cast<float>(common_.fading) * (1.f / kChunk);
		}
		else {
			std::fill(out, out + numSamples, 0);
			finished_ = true;
			common_.amp = 0.f;
			common_.level = 0.f;
			return;
		}
	}
}

float ampDecaySeconds(Kind kind, float knob, bool punch) {
	const DecayCurve& curve = decayCurveFor(kind);
	if (curve.holdsAtTop && knob / 127.f >= kHoldKnob) {
		return 1000.f;
	}
	return ampDecayTime(curve, knob) * (punch ? 1.25f : 1.f);
}

} // namespace deluge::dsp::drum_synth::cyc
