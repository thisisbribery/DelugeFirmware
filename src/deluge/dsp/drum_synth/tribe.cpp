/*
 * TRIBE. See tribe.h for what it is.
 *
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/tribe.h"
#include "dsp/drum_synth/sine_q31.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#if defined(__ARM_NEON) && !defined(TRIBE_HARNESS_PEAK)
#define TRIBE_VECTOR 1
#include <arm_neon.h>
#endif

namespace deluge::dsp::drum_synth::tribe {

#ifdef TRIBE_TUNE
#define TRIBE_END
#else
#define TRIBE_END constexpr
#endif

namespace {

using sine_q31::sinef;

// How it's built ------------------------------------------------------------------------------------------------------
// Every voice has two ends, an 808 one and a 909 one: the same list of numbers (pitches, times, levels, filter
// frequencies, wave shapes) with the values each machine's circuit gives. MORPH blends every number between them
// (times and frequencies in log, levels in line), so a half way kick is half way in every respect and the sound moves
// smoothly. The knobs then scale those numbers around where MORPH put them: 64 leaves them be.
//
// The oscillators are integer phases, 2^32 to the cycle, read from the shared q31 sine table (sine_q31.h) or turned
// into squares and triangles with a shift. Everything after is float, sample by sample, with anything that doesn't
// change worked out once when the settings or the note change (prepare), and layers that have died away skipped,
// looked at once a 64 sample chunk counted from the start of the note, so it sounds the same at any host block size.

constexpr float kFullScale = 2147483520.f; ///< The largest float below 2^31, so clipping can't wrap
constexpr int32_t kChunk = 64;
constexpr float kEndLevel = 2.5118864e-4f; ///< -72 dB: the voice fades out over a chunk and ends
constexpr float kGone = 3e-6f;             ///< A layer under this (-110 dB) is skipped
constexpr float kHoldKnob = 0.995f;        ///< Decay at or above this holds
constexpr float kSweepOver = 0x1p-20f;     ///< A pitch envelope under this has finished

// Fast maths for working out the numbers when settings change, which can be every buffer when a knob is patched or
// automated. The library's powf, expf and tanf cost hundreds of cycles each on the Deluge's ARMv7, these a few tens.
// Errors are under a millionth: well inside what any of these numbers needs.

/// 2^x, to a relative error under 2e-7
inline float fastExp2(float x) {
	x = std::clamp(x, -126.f, 126.f);
	int32_t i = static_cast<int32_t>(x);
	if (static_cast<float>(i) > x) {
		i--; // floor, without the library call
	}
	const float f = x - static_cast<float>(i);
	const float p =
	    1.f + f * (0.6931527483f + f * (0.2401531602f + f * (0.0558282898f + f * (0.0089888129f + f * 0.0018767084f))));
	return std::bit_cast<float>(std::bit_cast<int32_t>(p) + (i << 23));
}
/// log2(x) for x > 0, to under 1e-6
inline float fastLog2(float x) {
	const int32_t bits = std::bit_cast<int32_t>(x);
	const float e = static_cast<float>(((bits >> 23) & 0xFF) - 127);
	const float t = std::bit_cast<float>((bits & 0x007FFFFF) | 0x3F800000) - 1.f;
	return e
	       + t
	             * (1.4426592387f
	                + t
	                      * (-0.7204579717f
	                         + t
	                               * (0.4728909983f
	                                  + t
	                                        * (-0.324287262f
	                                           + t * (0.1922947482f + t * (-0.0783470272f + t * 0.0152479581f))))));
}
/// a^b for a > 0
inline float fastPow(float a, float b) {
	return fastExp2(b * fastLog2(a));
}
inline float fastExp(float x) {
	return fastExp2(x * 1.44269504f);
}
/// sin(x) for x from 0 to pi/2
inline float fastSin(float x) {
	const float x2 = x * x;
	return x
	       * (0.999999982761f
	          + x2 * (-0.166666515053f + x2 * (0.008332963746f + x2 * (-0.000198047374f + x2 * 2.598072e-06f))));
}
/// tan(x) for x from 0 to just under pi/2
inline float fastTan(float x) {
	const float x2 = x * x;
	const float c = 0.999999967254f
	                + x2 * (-0.499999268411f + x2 * (0.041664089706f + x2 * (-0.001385740789f + x2 * 2.3237296e-05f)));
	return fastSin(x) / c;
}

/// The knob's distance from its centre (64), -1 at 0, 0 at 64, 1 at 127
inline float centred(float knob) {
	const float v = knob * 127.f;
	return (v < 64.f) ? (v - 64.f) / 64.f : (v - 64.f) / 63.f;
}
/// A level knob: 0 at 0, 1 at 64, `top` at 127
inline float amount(float knob, float top) {
	const float v = knob * 127.f;
	return (v <= 64.f) ? v / 64.f : 1.f + (v - 64.f) / 63.f * (top - 1.f);
}
/// A time or frequency knob: range^-1 at 0, 1 at 64, range at 127
inline float around(float knob, float range) {
	return fastPow(range, centred(knob));
}
/// Morph a time or frequency (in log) and a level (in line)
inline float geo(float a, float b, float m) {
	return a * fastPow(b / a, m);
}
inline float mix(float a, float b, float m) {
	return a + (b - a) * m;
}

/// Per sample multiplier falling 60 dB in t60 seconds
inline float decayFor(float t60, float sr) {
	return (t60 <= 0.f) ? 0.f : fastExp(-6.907755f / (t60 * sr));
}
/// Per sample multiplier with a time constant (falls to 1/e) of tau seconds
inline float tauFor(float tau, float sr) {
	return (tau <= 0.f) ? 0.f : fastExp(-1.f / (tau * sr));
}
/// One-pole low pass coefficient
inline float onePole(float hz, float sr) {
	return 1.f - fastExp(-6.2831853f * std::min(hz, 0.45f * sr) / sr);
}

inline uint32_t incFor(float hz, float sr) {
	return static_cast<uint32_t>(std::clamp(hz, 0.f, 0.45f * sr) * (4294967296.f / sr));
}

/// White noise, -1 to 1: a linear congruential generator, one multiply-add a sample (its top bits, all used here, are
/// plenty random for noise)
[[gnu::always_inline]] inline float noise(uint32_t& state) {
	state = state * 1664525u + 1013904223u;
	return static_cast<float>(static_cast<int32_t>(state)) * (1.f / 2147483648.f);
}

/// A triangle, -1 to 1, in phase with sine()
[[gnu::always_inline]] inline float triangle(uint32_t phase) {
	const int32_t p = static_cast<int32_t>(phase + 0x40000000u);
	return static_cast<float>(p < 0 ? -p : p) * (2.f / 2147483648.f) - 1.f;
}

/// Sine (shape 0) to triangle (shape 1). The 808's heads are resonators ringing as sines; the 909's are triangle
/// VCOs, rounded off by a shaper towards a sine but keeping the knock of their corners.
[[gnu::always_inline]] inline float head(uint32_t phase, float shape) {
	const float s = sinef(phase);
	return s + shape * (triangle(phase) - s);
}

/// A sine from a triangle by an odd quintic (harmonics under -80 dB, no table), and the same polynomial blended to a
/// straight line for the triangle itself. WaveShape holds its coefficients for a blend between the two, and a gain
/// ahead of a clamp that squares the triangle off into a trapezoid, on towards a square (with far less aliasing than a
/// switched one).
constexpr float kSin1 = 1.5703368f;
constexpr float kSin3 = -0.6421070f;
constexpr float kSin5 = 0.0717703f;
using WaveShape = Voice::Wave;
/// shape 0 = sine, 1 = triangle; square 0 to 1 squares it off
inline WaveShape waveShape(float shape, float square) {
	const float keep = 1.f - shape;
	return {1.f + 15.f * square * square, kSin1 + shape * (1.f - kSin1), kSin3 * keep, kSin5 * keep};
}
[[gnu::always_inline]] inline float shapedWave(uint32_t phase, const WaveShape& w) {
	const float t = std::clamp(triangle(phase) * w.gain, -1.f, 1.f);
	const float t2 = t * t;
	return t * (w.c1 + t2 * (w.c3 + t2 * w.c5));
}

#ifdef TRIBE_VECTOR
// Four samples at a time (NEON, which the Deluge's Cortex-A9 has): the oscillators and anything else that doesn't feed
// back on itself sample to sample.
using F4 = float32x4_t;
using U4 = uint32x4_t;
/// The phases after each of the next four samples
[[gnu::always_inline]] inline U4 phases4(uint32_t phase, uint32_t inc) {
	static constexpr uint32_t kLanes[4] = {1, 2, 3, 4};
	return vmlaq_n_u32(vdupq_n_u32(phase), vld1q_u32(kLanes), inc);
}
[[gnu::always_inline]] inline F4 triangle4(U4 phase) {
	const int32x4_t p = vqabsq_s32(vreinterpretq_s32_u32(vaddq_u32(phase, vdupq_n_u32(0x40000000u))));
	return vmlaq_n_f32(vdupq_n_f32(-1.f), vcvtq_f32_s32(p), 2.f / 2147483648.f);
}
[[gnu::always_inline]] inline F4 clamp4(F4 x, float lo, float hi) {
	return vminq_f32(vmaxq_f32(x, vdupq_n_f32(lo)), vdupq_n_f32(hi));
}
/// The soft clip on four samples. The divide is a reciprocal estimate and two Newton steps, to a couple of bits of
/// float.
[[gnu::always_inline]] inline F4 softClip4(F4 x) {
	x = vminq_f32(vmaxq_f32(x, vdupq_n_f32(-3.f)), vdupq_n_f32(3.f));
	const F4 x2 = vmulq_f32(x, x);
	const F4 num = vmulq_f32(x, vaddq_f32(vdupq_n_f32(27.f), x2));
	const F4 den = vmlaq_n_f32(vdupq_n_f32(27.f), x2, 9.f);
	F4 r = vrecpeq_f32(den);
	r = vmulq_f32(r, vrecpsq_f32(den, r));
	r = vmulq_f32(r, vrecpsq_f32(den, r));
	return vmulq_f32(num, r);
}

[[gnu::always_inline]] inline F4 shapedWave4(U4 phase, const Voice::Wave& w) {
	const F4 t = clamp4(vmulq_n_f32(triangle4(phase), w.gain), -1.f, 1.f);
	const F4 t2 = vmulq_f32(t, t);
	return vmulq_f32(t, vmlaq_f32(vdupq_n_f32(w.c1), t2, vmlaq_n_f32(vdupq_n_f32(w.c3), t2, w.c5)));
}
#endif

/// +1 or -1, a square in phase with the oscillator
[[gnu::always_inline]] inline int32_t squareSign(uint32_t phase) {
	return static_cast<int32_t>(phase) >> 31; // 0 or -1
}

using SvfCoefs = Voice::SvfCoefs;

inline SvfCoefs svfCoefs(float hz, float q, float sr) {
	const float g = fastTan(3.14159265f * std::clamp(hz, 10.f, 0.45f * sr) / sr);
	const float k = 1.f / q;
	SvfCoefs c;
	c.a1 = 1.f / (1.f + g * (g + k));
	c.a2 = g * c.a1;
	c.a3 = g * c.a2;
	c.k = k;
	return c;
}

struct SvfOut {
	float lp, bp, hp;
};

/// A TPT state variable filter, after Andrew Simper's
[[gnu::always_inline]] inline SvfOut svf(Voice::Svf& s, const SvfCoefs& c, float x) {
	const float v3 = x - s.ic2;
	const float v1 = c.a1 * s.ic1 + c.a2 * v3;
	const float v2 = s.ic2 + c.a2 * s.ic1 + c.a3 * v3;
	s.ic1 = 2.f * v1 - s.ic1;
	s.ic2 = 2.f * v2 - s.ic2;
	return {v2, v1, x - c.k * v1 - v2};
}

/// Soft clip with unity slope at zero, reaching +-1 at +-3 and flat beyond (the Cyc engines' drive curve)
[[gnu::always_inline]] inline float softClip(float x) {
	x = std::clamp(x, -3.f, 3.f);
	return x * (27.f + x * x) / (27.f + 9.f * x * x);
}

/// Round to the nearest whole number, cheaply: a truncating convert after adding a half away from zero (std::round is
/// a library call on the Deluge's ARMv7, with no rounding instruction)
[[gnu::always_inline]] inline float roundFast(float x) {
	return static_cast<float>(static_cast<int32_t>(x + ((x < 0.f) ? -0.5f : 0.5f)));
}

/// PolyBLEP correction for a step at phase t (cycles, 0 to 1) with increment dt
[[gnu::always_inline]] inline float blep(float t, float dt, float invDt) {
	if (t < dt) {
		t *= invDt;
		return t + t - t * t - 1.f;
	}
	if (t > 1.f - dt) {
		t = (t - 1.f) * invDt;
		return t * t + t + t + 1.f;
	}
	return 0.f;
}

/// A band limited square, -1 to 1
[[gnu::always_inline]] inline float blepSquare(uint32_t phase, float dt, float invDt) {
	constexpr float kToCycles = 1.f / 4294967296.f;
	const float t = static_cast<float>(phase) * kToCycles;
	const float t2 = static_cast<float>(phase + 0x80000000u) * kToCycles;
	return ((phase < 0x80000000u) ? 1.f : -1.f) + blep(t, dt, invDt) - blep(t2, dt, invDt);
}

/// The main decay knob: t60 at 64 is the machine's, 1/6 to 6 times it either way; the top holds
inline float mainT60(float machine, float knob) {
	return (knob >= kHoldKnob) ? 1000.f : machine * around(knob, 6.f);
}
inline float mainCoef(float machine, float knob, float sr, float range = 6.f) {
	return (knob >= kHoldKnob) ? 1.f : decayFor(machine * around(knob, range), sr);
}
/// The hats' decay runs further, from the 808's closed hat (about 8) through its open one (64) and past
constexpr float kHatRange = 16.f;

// The ends ------------------------------------------------------------------------------------------------------------
// The numbers below were fitted, by rendering and measuring, to recordings of a real TR-808 (Michael Fischer's 1994
// set, every knob at five positions) and a real TR-909 (Rob Roy Recordings' 1995 set), compared on their envelope,
// their spectrum over time and their pitch track. The recordings were only measured: nothing of them is in the
// firmware.

// KICK. The 808's is a bridged-T filter rung by a 1 ms trigger pulse. For the first 4 to 6 ms a transistor shorts
// part of the filter, so it rings at about twice its pitch with a higher Q, then drops onto the note: a step, not a
// sweep. After that a slow "sigh" of about half a semitone as the ring dies. The pulse leaks through as a soft knock
// that Tone (a one-pole low pass) darkens or brightens. The 909's is a triangle VCO rounded by a shaper towards a
// sine, swept down from three or four times its pitch (its TUNE knob is how long that sweep takes, not the pitch), with
// a click of a pulse and a low passed noise burst (Attack), its VCA held open a moment before it decays.
struct KickEnd {
	float d1, tau1;   ///< Fast pitch envelope: start ratio over the note, minus 1, and time constant
	float stepHold;   ///< How long the fast envelope holds at its start before it falls (the 808's step)
	float d2, tau2;   ///< Slow pitch envelope
	float shape;      ///< Sine (0) to triangle (1)
	float pulse;      ///< Click pulse level
	float pulseTau;   ///< Its length
	float clickNoise; ///< Noise in the click
	float noiseTau;
	float clickHz; ///< The click's low pass
	float t60;     ///< Amp decay at 64
	float hold;    ///< Seconds at full level before the decay
	float even;    ///< Second harmonic: the circuits aren't quite symmetric
};
// Fitted to recordings of a real 808 (tone and decay at 5) and a real 909 (attack 0, decay 7, tune 3 and 7)
TRIBE_END KickEnd kKick808{1.728f,  0.00081f, 0.0034f, 0.414f, 0.0307f, 0.f,    1.05f,
                           0.0012f, 0.f,      0.003f,  505.f,  1.66f,   0.011f, 0.12f};
TRIBE_END KickEnd kKick909{4.06f,    0.0131f, 0.0016f, 0.088f, 0.0443f, 0.764f,  0.31f,
                           0.00071f, 0.069f,  0.0136f, 2600.f, 0.49f,   0.0071f, 0.05f};

// SNARE. The 808's: two bridged-T heads (most units 173 and 336 Hz, Q 16 and 10: nearly an octave apart, the upper
// dying in 65 ms), and white noise through a high pass, its level the Snappy knob; Tone balances the heads. The 909's:
// two triangle VCOs 1.47 apart with a 7 ms pitch drop, and noise high passed at 10 times the pitch and low passed at
// 35 times, held 40 to 70 ms before it decays.
struct SnareEnd {
	float ratio;     ///< Upper head over the lower
	float a2;        ///< Upper head level against the lower
	float t1, t2;    ///< Their decays
	float d, tau;    ///< Pitch drop
	float shape;     ///< Sine to triangle
	float noise;     ///< Snappy at 64
	float hp, lp;    ///< Noise filters
	float noiseT60;  ///< Noise decay
	float noiseHold; ///< Seconds the noise holds before decaying (the 909's)
	float pulse;     ///< Stick click
	float even;      ///< Second harmonic of the heads, and their difference tone
	float gate;      ///< The noise VCA's turn-on: the 909's single transistor shuts the tail off at about -31 dB
};
// Fitted to recordings of a real 808 (tone and snappy across their range) and a real 909 (tune 3, tone and snappy 0 to
// 10). The 909's even harmonic is real: its heads meet before their diodes, and the recordings carry the difference
// tone.
TRIBE_END SnareEnd kSnare808{1.977f, 0.470f, 0.1785f, 0.0745f, 0.f,    0.014f, 0.f, 1.80f,
                             2874.f, 3305.f, 0.241f,  0.f,     0.536f, 0.f,    0.f};
TRIBE_END SnareEnd kSnare909{1.486f, 0.160f, 0.280f, 0.359f, 2.22f, 0.00584f, 0.80f,  0.219f,
                             2893.f, 7764.f, 0.508f, 0.098f, 0.f,   0.497f,   0.0256f};

// CLAP. Both machines: white noise through a band pass (the 808's marked 1 kHz, about 1.1 kHz at Q 2), struck by a
// train of sawtooth bursts about 10 ms apart, the last starting a longer "reverb" tail of the same noise on its own
// envelope. The 909's bursts come a little faster, its noise a little brighter.
struct ClapEnd {
	float bp, q;     ///< Band pass at middle C
	float spacing;   ///< Seconds between bursts
	float bursts;    ///< How many
	float burstTau;  ///< Each burst's fall
	float tail;      ///< Tail level
	float tailT60;   ///< Tail decay
	float tailRatio; ///< Tail band pass against the bursts'
	float t60;       ///< The whole clap's decay
};
TRIBE_END ClapEnd kClap808{1600.f, 6.f, 0.01202f, 4.f, 0.01218f, 0.184f, 2.33f, 0.682f, 2.30f};
TRIBE_END ClapEnd kClap909{1545.f, 5.71f, 0.01141f, 4.f, 0.00295f, 0.247f, 0.629f, 0.668f, 3.28f};

// TOM. The 808's: a bridged-T head (90, 135, 185 Hz low to high) that starts a few semitones sharp and droops as it
// rings down, with pink-ish noise decaying a little slower than the head for "ambience". The 909's: a triangle VCO
// swept down from nearly twice its pitch, with low passed noise and a sharper stick.
struct TomEnd {
	float d, tau;
	float shape;
	float t60;
	float noise, noiseHz, noiseT60;
	float pulse;
	float over, overRatio, overT60; ///< The second mode: the 909's tom rings one about 1.8 times up for its attack
	float track; ///< How the decay follows the pitch: a resonator of one Q rings shorter the higher it's tuned
};
TRIBE_END TomEnd kTom808{0.0186f, 0.189f, 0.f, 0.342f, 0.0022f, 3933.f, 1.29f, 0.787f, 0.f, 1.78f, 0.05f, 1.f};
TRIBE_END TomEnd kTom909{0.2375f, 0.0304f, 1.f, 0.92f, 0.547f, 300.f, 0.975f, 0.619f, 0.236f, 1.863f, 0.3f, 0.f};

// RIM. The 808's: two short resonant modes (455 and 1667 Hz), gated by a very short VCA, clipped and high passed. The
// 909's: three modes and a burst of high passed noise. CHARACTER blends both towards the 808's clave: one 2.5 kHz
// mode, ringing longer.
struct RimEnd {
	std::array<float, 3> hz; ///< Modes at middle C
	std::array<float, 3> amp;
	std::array<float, 3> t60;
	float noise;
	float clip; ///< Gain into the clipper
	float hp;
};
TRIBE_END RimEnd kRim808{
    {532.f, 1846.f, 1124.f}, {0.158f, 1.863f, 1.487f}, {0.00662f, 0.01295f, 0.01229f}, 0.f, 8.f, 155.f};
TRIBE_END RimEnd kRim909{
    {220.f, 487.f, 1024.f}, {0.538f, 1.106f, 1.138f}, {0.0746f, 0.0353f, 0.0176f}, 0.0127f, 4.54f, 117.f};
TRIBE_END RimEnd kClave{{2421.f, 2421.f, 2421.f}, {1.f, 0.f, 0.f}, {0.0518f, 0.0518f, 0.0518f}, 0.f, 0.344f, 2938.f};

// METAL (HAT and CYMBAL). The 808's six square oscillators (205.3, 304.4, 369.6, 522.7, 540, 800 Hz), summed, through
// band passes at 3.44 and 7.1 kHz. Hats: the 7.1 kHz band, a "swing" VCA that passes mostly the positive half (which
// is where its ringing edge comes from), then a high pass. Cymbal: a low band with its own shorter decay and a high
// band on the decay knob. The 909 played 6-bit samples of real cymbals at about 32 kHz through analog filters and
// VCAs; here its end is the same bank spread and ring modulated in pairs for a denser spectrum, with noise for the
// sample's hash, a linear VCA, and the samples' grit: the source requantised to 6 bits and held at 32 kHz.
TRIBE_END std::array<float, 6> kMetal808{205.3f, 304.4f, 369.6f, 522.7f, 540.f, 800.f};
TRIBE_END std::array<float, 6> kMetal909{263.f, 400.f, 421.f, 474.f, 587.f, 845.f};
struct MetalEnd {
	float ring;
	float noise;
	float bp, q, hp; ///< Hat: band pass and high pass. Cymbal: the low band and the high band's high pass.
	float t60;       ///< Hat: decay at 64. Cymbal: the high band's.
	float lowT60;    ///< Cymbal: the low band's
	float low, high; ///< Cymbal: their levels
	float pulse;     ///< Stick
	float gate;      ///< The VCA's turn-on: the level falls away faster and faster to nothing, as the 808's do
	float lowHp;     ///< Cymbal: the high pass after the low band
};
constexpr float kGritRate = 32000.f; ///< The 909's cymbal sample rate
TRIBE_END MetalEnd kHat808{0.f, 0.295f, 7701.f, 3.906f, 5124.f, 1.46f, 0.f, 0.f, 0.f, 0.f, 0.5835f, 1000.f};
TRIBE_END MetalEnd kHat909{0.534f, 2.8f, 5532.f, 0.464f, 260.f, 0.942f, 0.f, 0.f, 0.f, 4.48f, 0.f, 1000.f};
TRIBE_END MetalEnd kCym808{0.f, 0.f, 8343.f, 3.923f, 2263.f, 2.666f, 2.666f, 2.586f, 0.f, 0.1365f, 0.0207f, 6000.f};
TRIBE_END MetalEnd kCym909{
    0.8222f, 0.5029f, 5132.f, 0.9309f, 6237.f,  3.f,
    2.f,     3.995f,  0.401f, 0.1774f, 0.3413f, 200.f}; // decays set by ear: the recordings stop at 0.8 s

// COWBELL. The 808's: two squares (540 and 800 Hz) through a band pass, a sharp first drop then a longer ring. The 909
// had none: its end here is what one would be built its way, the squares rounded towards triangles, ring modulated
// for clang, a brighter band and a shorter, harder hit.
struct BellEnd {
	float hz1, hz2;
	float shape, ring;
	float bp, q;
	float fast, fastTau, t60;
	float pulse;
};
TRIBE_END BellEnd kBell808{557.f, 837.f, 0.f, 0.f, 902.f, 5.65f, 0.858f, 0.0078f, 0.686f, 0.858f};
TRIBE_END BellEnd kBell909{587.f, 845.f, 0.6f, 0.45f, 3400.f, 1.8f, 0.6f, 0.006f, 0.45f, 0.3f};

/// Each voice's output level at nine points along MORPH (0, 1/8 ... 1), so every MORPH peaks about 1.5 dB under full
/// scale at the voice's defaults, before drive (measured)
constexpr int32_t kTrimPoints = 9;
TRIBE_END std::array<std::array<float, kTrimPoints>, static_cast<size_t>(Kind::NUM_KINDS)> kTrim{{
    {0.553f, 0.578f, 0.603f, 0.627f, 0.651f, 0.668f, 0.693f, 0.72f, 0.735f},      // KICK
    {0.455f, 0.4f, 0.398f, 0.388f, 0.388f, 0.395f, 0.406f, 0.421f, 0.519f},       // SNARE
    {0.696f, 0.67f, 0.736f, 0.717f, 0.837f, 0.86f, 0.701f, 0.649f, 0.807f},       // CLAP
    {0.816f, 0.795f, 0.776f, 0.767f, 0.76f, 0.756f, 0.754f, 0.704f, 0.701f},      // TOM
    {0.694f, 0.681f, 0.669f, 0.658f, 0.646f, 0.643f, 0.624f, 0.652f, 0.562f},     // RIM
    {0.684f, 0.18f, 0.128f, 0.0915f, 0.085f, 0.0867f, 0.0838f, 0.0875f, 0.0969f}, // HAT
    {0.741f, 0.454f, 0.319f, 0.267f, 0.228f, 0.225f, 0.236f, 0.232f, 0.189f},     // CYMBAL
    {0.375f, 0.678f, 0.761f, 0.766f, 0.808f, 0.869f, 0.927f, 1.02f, 1.2f},        // COWBELL
}};

/// The trim at a MORPH, in log between the nearest two points
float trimFor(Kind kind, float m) {
	const auto& t = kTrim[static_cast<size_t>(kind)];
	const float x = std::clamp(m, 0.f, 1.f) * (kTrimPoints - 1);
	const int32_t i = std::min<int32_t>(static_cast<int32_t>(x), kTrimPoints - 2);
	return geo(t[i], t[i + 1], x - static_cast<float>(i));
}

// Prepare -------------------------------------------------------------------------------------------------------------

void prepareKick(Voice& v, float m, float sr) {
	auto& p = v.p_.v.kick;
	const auto& k = v.p_.settings.knob;
	const KickEnd& a = kKick808;
	const KickEnd& b = kKick909;
	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	p.baseInc = static_cast<float>(v.p_.phaseIncrement);

	const float sweep = centred(k[SWEEP]);
	const float depthScale = (sweep < 0.f) ? 1.f + sweep : 1.f + 3.f * sweep;
	const float timeScale = around(k[SWEEP_TIME], 4.f);
	p.d1 = mix(a.d1, b.d1, m) * depthScale;
	p.d2 = mix(a.d2, b.d2, m) * depthScale;
	// The pitch moves every four samples
	p.c1 = tauFor(geo(a.tau1, b.tau1, m) * timeScale, sr * 0.25f);
	p.c2 = tauFor(geo(a.tau2, b.tau2, m) * timeScale, sr * 0.25f);
	p.stepHold = static_cast<int32_t>(mix(a.stepHold, b.stepHold, m) * timeScale * sr);

	// TONE: below 64 darker, the click dulled and the wave rounded to a sine; above it brighter, the wave pushed on
	// through a triangle to a square (the BD9's WAVE switch, as a knob)
	const float tone = centred(k[TONE]);
	const float shape =
	    mix(a.shape, b.shape, m) + ((tone < 0.f) ? tone : 2.f * tone * (1.f - mix(a.shape, b.shape, m)));
	p.wave = waveShape(std::clamp(shape, 0.f, 1.f), std::clamp(2.f * tone - 1.f, 0.f, 1.f));
	p.even = mix(a.even, b.even, m);
	const float attack = amount(k[ATTACK], 3.f);
	p.pulse = mix(a.pulse, b.pulse, m) * attack;
	p.pulseCoef = tauFor(geo(a.pulseTau, b.pulseTau, m), sr);
	p.clickNoise = mix(a.clickNoise, b.clickNoise, m) * attack;
	p.clickNoiseCoef = tauFor(geo(a.noiseTau, b.noiseTau, m), sr);
	p.clickLp = onePole(geo(a.clickHz, b.clickHz, m) * fastPow(4.f, tone), sr);
	p.clickLevel = 1.f;

	p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
	p.ampCoef4 = {p.ampCoef, p.ampCoef * p.ampCoef, p.ampCoef * p.ampCoef * p.ampCoef,
	              p.ampCoef * p.ampCoef * p.ampCoef * p.ampCoef};
	// SPREAD on the kick is its hold: the 808 boom held open, the 909's punch stretched
	const float hold = centred(k[SPREAD]);
	const float holdSec =
	    (hold < 0.f) ? mix(a.hold, b.hold, m) * (1.f + hold) : mix(a.hold, b.hold, m) + 0.25f * hold * hold;
	p.holdSamples = static_cast<uint32_t>(holdSec * sr);

	// CHARACTER: a sine wavefolder
	p.fold = 1.f + 5.f * k[CHARACTER] * std::sqrt(k[CHARACTER]);
	p.foldMix = std::min(1.f, k[CHARACTER] * 5.f);

	// NOISE, NOISE TONE, NOISE DECAY are the BD9's sub oscillator: a square off the main oscillator, its level, its
	// low pass (dark, as the BD9 ships, to raw), and its octave (0, 1 or 2 below, in thirds of the knob)
	p.sub = 0.8f * k[NOISE] * k[NOISE];
	p.subLp = onePole(60.f * fastPow(200.f, k[NOISE_TONE]), sr);
	p.subShift = std::clamp<int32_t>(2 - static_cast<int32_t>(k[NOISE_DECAY] * 3.f), 0, 2);
	p.level = 1.f;
}

void prepareSnare(Voice& v, float m, float sr) {
	auto& p = v.p_.v.snare;
	const auto& k = v.p_.settings.knob;
	const SnareEnd& a = kSnare808;
	const SnareEnd& b = kSnare909;
	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	const float hz = v.p_.hz;
	const float ratio = 1.f + (geo(a.ratio, b.ratio, m) - 1.f) * around(k[SPREAD], 2.f);
	p.inc1 = static_cast<float>(incFor(hz, sr));
	p.inc2 = static_cast<float>(incFor(hz * ratio, sr));

	const float sweep = centred(k[SWEEP]);
	p.d = mix(a.d, b.d, m) * ((sweep < 0.f) ? 1.f + sweep : 1.f + 4.f * sweep) + ((sweep > 0.f) ? 0.4f * sweep : 0.f);
	p.pc = tauFor(geo(a.tau, b.tau, m) * around(k[SWEEP_TIME], 4.f), sr * 0.25f);
	// TONE as each panel has it: the 808's balances its two heads, the 909's brightens its snappy
	const float tone = centred(k[TONE]);
	p.wave = waveShape(std::clamp(mix(a.shape, b.shape, m) + 0.3f * tone, 0.f, 1.f), 0.f);
	p.a1 = 1.f;
	p.a2 = mix(a.a2, b.a2, m) * fastPow(6.f, tone * mix(1.f, 0.3f, m));
	p.even = mix(a.even, b.even, m);
	const float decay = k[DECAY];
	p.c1 = mainCoef(geo(a.t1, b.t1, m), decay, sr);
	p.c2 = mainCoef(geo(a.t2, b.t2, m), decay, sr);
	for (int32_t i = 0; i < 4; i++) {
		p.c1x4[i] = (i == 0) ? p.c1 : p.c1x4[i - 1] * p.c1;
		p.c2x4[i] = (i == 0) ? p.c2 : p.c2x4[i - 1] * p.c2;
	}

	p.noise = mix(a.noise, b.noise, m) * amount(k[NOISE], 2.5f);
	p.noiseCoef =
	    (decay >= kHoldKnob) ? 1.f : decayFor(geo(a.noiseT60, b.noiseT60, m) * around(k[NOISE_DECAY], 4.f), sr);
	const float noiseTone = fastPow(3.f, centred(k[NOISE_TONE]) + mix(0.2f, 1.f, m) * tone);
	// CHARACTER: the Mutant Snare's snappy resonance. 0 is the stock high pass; up the knob the filter rings, and
	// its band pass comes in to sing at the cutoff
	const float res = k[CHARACTER];
	// The snappy's filters run at half the rate (its band sits well under that Nyquist), every other sample filled in
	p.noiseHp = svfCoefs(geo(a.hp, b.hp, m) * noiseTone, 0.7f + 40.f * res * res * res, sr * 0.5f);
	p.resBp = 1.5f * res;
	p.noiseLp = onePole(geo(a.lp, b.lp, m) * noiseTone, sr * 0.5f);
	p.noiseHold = static_cast<int32_t>(mix(a.noiseHold, b.noiseHold, m) * around(k[NOISE_DECAY], 4.f) * sr);
	const float gate = mix(a.gate, b.gate, m);
	p.gate = gate;
	p.gateNorm = 1.f / (1.f - gate);
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.0012f, sr);
	p.level = 1.f;
}

void prepareClap(Voice& v, float m, float sr) {
	auto& p = v.p_.v.clap;
	const auto& k = v.p_.settings.knob;
	const ClapEnd& a = kClap808;
	const ClapEnd& b = kClap909;
	const float pitch = v.p_.hz / kReferenceHz;
	const float tone = centred(k[TONE]);
	const float bp = geo(a.bp, b.bp, m) * pitch * fastPow(3.f, tone);
	const float q = geo(a.q, b.q, m) * around(k[CHARACTER], 4.f);
	p.bp = svfCoefs(bp, q, sr * 0.5f);
	p.tailBp =
	    svfCoefs(bp * geo(a.tailRatio, b.tailRatio, m) * fastPow(3.f, centred(k[NOISE_TONE])), q * 0.8f, sr * 0.5f);
	p.spacing = std::max<int32_t>(1, static_cast<int32_t>(geo(a.spacing, b.spacing, m) * around(k[SWEEP], 3.f) * sr));
	const float bursts = mix(a.bursts, b.bursts, m) + 4.f * centred(k[SWEEP_TIME]);
	p.bursts = std::clamp<int32_t>(static_cast<int32_t>(bursts + 0.5f), 1, 8);
	p.jitter = static_cast<int32_t>(k[SPREAD] * k[SPREAD] * 0.6f * static_cast<float>(p.spacing));
	p.burstCoef = tauFor(geo(a.burstTau, b.burstTau, m) * std::max(0.3f, around(k[SWEEP], 2.f)), sr);
	p.burstLevel = amount(k[ATTACK], 2.5f);
	p.tail = mix(a.tail, b.tail, m) * amount(k[NOISE], 2.5f);
	p.tailCoef = decayFor(geo(a.tailT60, b.tailT60, m) * around(k[NOISE_DECAY], 4.f), sr);
	p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
	for (int32_t i = 0; i < 4; i++) {
		p.burstx4[i] = (i == 0) ? p.burstCoef : p.burstx4[i - 1] * p.burstCoef;
		p.tailx4[i] = (i == 0) ? p.tailCoef : p.tailx4[i - 1] * p.tailCoef;
		p.ampx4[i] = (i == 0) ? p.ampCoef : p.ampx4[i - 1] * p.ampCoef;
	}
	// The band pass's gain at its peak is 1 whatever its Q: louder at high Q to make up the narrower band
	p.level = std::sqrt(q / geo(a.q, b.q, m));
}

void prepareTom(Voice& v, float m, float sr) {
	auto& p = v.p_.v.tom;
	const auto& k = v.p_.settings.knob;
	const TomEnd& a = kTom808;
	const TomEnd& b = kTom909;
	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	p.baseInc = static_cast<float>(v.p_.phaseIncrement);
	const float sweep = centred(k[SWEEP]);
	p.d = mix(a.d, b.d, m) * ((sweep < 0.f) ? 1.f + sweep : 1.f + 3.f * sweep);
	p.pc = tauFor(geo(a.tau, b.tau, m) * around(k[SWEEP_TIME], 4.f), sr);
	const float tone = centred(k[TONE]);
	p.shape = std::clamp(mix(a.shape, b.shape, m) + 0.55f * tone, 0.f, 1.f);
	p.ampCoef = mainCoef(geo(a.t60, b.t60, m) * fastPow(165.f / std::max(v.p_.hz, 20.f), mix(a.track, b.track, m)),
	                     k[DECAY], sr);
	// SPREAD: the overtone, a second mode of the head (the 909's rings for its attack), louder up the knob and its
	// ratio widening past 64, ringing longer the louder it is
	const float spread = centred(k[SPREAD]);
	p.overtone = mix(a.over, b.over, m) * amount(k[SPREAD], 2.f) + 0.4f * std::max(0.f, spread);
	p.overtoneRatio = geo(a.overRatio, b.overRatio, m) * (1.f + 0.4f * std::max(0.f, spread));
	p.overtoneCoef = decayFor(geo(a.overT60, b.overT60, m) * (1.f + 6.f * std::max(0.f, spread)), sr);
	// CHARACTER: a slow bend, down below 64 and up above it, a syndrum's sweep. 64 = none.
	const float bend = centred(k[CHARACTER]);
	p.bendSemis = 24.f * bend * std::abs(bend);
	p.bendPerChunk = static_cast<float>(kChunk) / (0.35f * sr);
	p.noise = mix(a.noise, b.noise, m) * amount(k[NOISE], 3.f);
	p.noiseCoef = decayFor(geo(a.noiseT60, b.noiseT60, m) * around(k[NOISE_DECAY], 4.f), sr);
	p.noiseLp = onePole(geo(a.noiseHz, b.noiseHz, m) * fastPow(4.f, centred(k[NOISE_TONE])), sr);
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.0008f, sr);
	p.level = 1.f;
}

void prepareRim(Voice& v, float m, float sr) {
	auto& p = v.p_.v.rim;
	const auto& k = v.p_.settings.knob;
	const float pitch = v.p_.hz / kReferenceHz;
	const float clave = k[CHARACTER];
	const float spread = around(k[SPREAD], 2.f);
	const float decay = around(k[DECAY], 4.f);
	const bool hold = k[DECAY] >= kHoldKnob;
	for (int32_t i = 0; i < 3; i++) {
		float hz = geo(kRim808.hz[i], kRim909.hz[i], m);
		float amp = mix(kRim808.amp[i], kRim909.amp[i], m);
		float t60 = geo(kRim808.t60[i], kRim909.t60[i], m);
		hz = geo(hz, kClave.hz[i], clave);
		amp = mix(amp, kClave.amp[i], clave);
		t60 = geo(t60, kClave.t60[i], clave);
		// SPREAD moves the modes apart or together around the strongest
		hz = kRim808.hz[1] * fastPow(hz / kRim808.hz[1], spread);
		p.inc[i] = incFor(hz * pitch, sr);
		p.amp[i] = amp;
		p.coef[i] = hold ? 1.f : decayFor(t60 * decay, sr);
		for (int32_t j = 0; j < 4; j++) {
			p.coefx4[i][j] = (j == 0) ? p.coef[i] : p.coefx4[i][j - 1] * p.coef[i];
		}
	}
	const float sweep = centred(k[SWEEP]);
	p.d = (sweep > 0.f) ? 2.f * sweep * sweep : 0.f;
	p.pc = tauFor(0.002f * around(k[SWEEP_TIME], 4.f), sr * 0.25f);
	p.clipGain = mix(mix(kRim808.clip, kRim909.clip, m), kClave.clip, clave) * around(k[ATTACK], 3.f);
	p.hp = onePole(geo(mix(kRim808.hp, kRim909.hp, m), kClave.hp, clave) * fastPow(4.f, centred(k[TONE])), sr);
	p.noise = mix(mix(kRim808.noise, kRim909.noise, m), 0.f, clave) * amount(k[NOISE], 3.f);
	p.noiseCoef4 = decayFor(0.02f * around(k[NOISE_DECAY], 4.f), sr * 0.25f); // stepped every four samples
	p.noiseHp = svfCoefs(4000.f * fastPow(3.f, centred(k[NOISE_TONE])), 0.7f, sr * 0.5f);
	// The clave barely touches the clipper: brought up after it to sit with the rim
	p.level = (1.f + 1.4f * clave) / std::max(0.3f, softClip(p.clipGain));
}

void prepareMetal(Voice& v, float m, float sr, bool cymbal) {
	auto& p = v.p_.v.metal;
	const auto& k = v.p_.settings.knob;
	const MetalEnd& a = cymbal ? kCym808 : kHat808;
	const MetalEnd& b = cymbal ? kCym909 : kHat909;
	const float pitch = v.p_.hz / kReferenceHz;
	// SPREAD: the six oscillators pulled together or pushed apart around their middle, in log frequency
	const float spread = around(k[SPREAD], 2.5f);
	constexpr float kMiddle = 420.f;
	for (int32_t i = 0; i < 6; i++) {
		const float hz = geo(kMetal808[i], kMetal909[i], m);
		p.inc[i] = incFor(kMiddle * fastPow(hz / kMiddle, spread) * pitch, sr);
	}
	const float sweep = centred(k[SWEEP]);
	p.d = (sweep > 0.f) ? 1.5f * sweep * sweep : 0.f;
	p.pc = tauFor(0.004f * around(k[SWEEP_TIME], 4.f), sr);
	p.ring = std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f);
	// The 808's swing VCA: four times the gain on the positive half as the negative, the 909's even
	p.swingPos = mix(1.6f, 1.f, m);
	p.swingNeg = mix(0.1f, 1.f, m);
	p.grit = m * m;
	p.gritInc = incFor(kGritRate * pitch, sr);
	p.noise = mix(a.noise, b.noise, m) * amount(k[NOISE], 2.f) + 0.6f * std::max(0.f, centred(k[NOISE]));
	p.noiseLp = onePole(14000.f * fastPow(3.f, std::min(0.f, centred(k[NOISE_TONE]))), sr);
	const float tone = fastPow(2.f, centred(k[TONE]));
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.0015f, sr);
	p.gate = mix(a.gate, b.gate, m);
	p.gateNorm = 1.f / (1.f - p.gate);
	p.lowHp = onePole(geo(a.lowHp, b.lowHp, m) * tone, sr);
	if (!cymbal) {
		p.bp = svfCoefs(geo(a.bp, b.bp, m) * tone, geo(a.q, b.q, m), sr);
		p.hp = svfCoefs(geo(a.hp, b.hp, m) * tone, 0.7f, sr);
		p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr, kHatRange);
		// NOISE DECAY: the noise against the metal, shorter or longer
		p.noiseCoef = mainCoef(geo(a.t60, b.t60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr, kHatRange);
		p.lowCoef = 0.f;
		p.low = 0.f;
		p.high = 1.f;
	}
	else {
		// TONE: the balance of the low band against the high, and both a little brighter
		const float balance = centred(k[TONE]);
		p.bp = svfCoefs(geo(a.bp, b.bp, m) * fastPow(1.5f, balance), geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
		p.hp = svfCoefs(geo(a.hp, b.hp, m) * fastPow(1.5f, balance), 0.7f, sr);
		p.low = mix(a.low, b.low, m) * fastPow(2.f, -balance);
		p.high = mix(a.high, b.high, m) * fastPow(2.f, balance);
		p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
		p.lowCoef = mainCoef(geo(a.lowT60, b.lowT60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr);
		p.noiseCoef = p.ampCoef;
	}
	p.level = 1.f;
}

void prepareBell(Voice& v, float m, float sr) {
	auto& p = v.p_.v.bell;
	const auto& k = v.p_.settings.knob;
	const BellEnd& a = kBell808;
	const BellEnd& b = kBell909;
	const float pitch = v.p_.hz / kReferenceHz;
	const float spread = around(k[SPREAD], 2.f);
	const float hz1 = geo(a.hz1, b.hz1, m) * pitch;
	const float hz2 = hz1 * fastPow(geo(a.hz2, b.hz2, m) / geo(a.hz1, b.hz1, m), spread);
	const std::array<float, 2> hz{hz1, hz2};
	for (int32_t i = 0; i < 2; i++) {
		p.inc[i] = incFor(hz[i], sr);
		p.blep[i] = std::max(1e-6f, static_cast<float>(p.inc[i]) / 4294967296.f);
		p.invInc[i] = 1.f / p.blep[i];
	}
	const float sweep = centred(k[SWEEP]);
	p.d = (sweep > 0.f) ? 1.f * sweep * sweep : 0.f;
	p.pc = tauFor(0.01f * around(k[SWEEP_TIME], 4.f), sr);
	p.shape = mix(a.shape, b.shape, m);
	p.ring = std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f);
	p.bp = svfCoefs(geo(a.bp, b.bp, m) * pitch * fastPow(2.f, centred(k[TONE])),
	                geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
	p.fast = mix(a.fast, b.fast, m) * amount(k[NOISE], 1.6f);
	p.fast = std::min(p.fast, 0.95f);
	p.fastCoef = tauFor(geo(a.fastTau, b.fastTau, m) * around(k[NOISE_DECAY], 4.f), sr);
	p.slowCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.001f, sr);
	p.level = 1.f;
}

// Render --------------------------------------------------------------------------------------------------------------
// Each fills out[] with n samples, envelopes applied, about -1 to 1, and returns the loudest of its envelopes (times
// their levels) as of the end, for when to end.

float renderKick(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.kick;
	if (chunkStart) {
		if (s.pitchFast * p.d1 + s.pitchSlow * p.d2 < kSweepOver) {
			s.pitchFast = s.pitchSlow = 0.f;
		}
		if (s.click * p.pulse < kGone && s.env[2] * p.clickNoise < kGone && std::abs(s.lp[0]) < kGone) {
			s.click = 0.f;
			s.env[2] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f || s.pitchSlow != 0.f;
	const bool clicking = s.click != 0.f || s.env[2] != 0.f;
	const bool clickNoisy = p.clickNoise != 0.f;
	const bool folded = p.foldMix != 0.f;
	const bool subbed = p.sub != 0.f;
	const WaveShape w = p.wave;
	float amp = s.env[0];
	float clickNoiseEnv = s.env[2];
	uint32_t wraps = static_cast<uint32_t>(s.burst);
	uint32_t inc = static_cast<uint32_t>(std::min(p.baseInc, p.maxInc));

#ifdef TRIBE_VECTOR
	const F4 ampSteps = vld1q_f32(p.ampCoef4.data());
	for (int32_t g = 0; g < n; g += 4) {
		if (sweeping) {
			inc =
			    static_cast<uint32_t>(std::min(p.baseInc * (1.f + p.d1 * s.pitchFast + p.d2 * s.pitchSlow), p.maxInc));
			if (s.toBurst > 0) {
				s.toBurst -= 4; // The 808's step holds
			}
			else {
				s.pitchFast *= p.c1;
			}
			s.pitchSlow *= p.c2;
		}
		const U4 ph = phases4(s.phase[0], inc);
		F4 x = shapedWave4(ph, w);
		x = vmlaq_n_f32(x, vmulq_f32(x, x), p.even);
		if (folded) {
			// A wavefolder: the wave read round a triangle, rounded by a cubic
			const F4 scaled = vmulq_n_f32(x, p.fold * 1073741824.f);
			const F4 f = triangle4(vreinterpretq_u32_s32(vcvtq_s32_f32(scaled)));
			const F4 r = vmulq_f32(f, vmlsq_n_f32(vdupq_n_f32(1.5f), vmulq_f32(f, f), 0.5f));
			x = vmlaq_n_f32(x, vsubq_f32(r, x), p.foldMix);
		}
		if (subbed) {
			// The sub flips on every wrap of the main oscillator (0 below), every second or every fourth
			std::array<uint32_t, 4> bits;
			if (p.subShift == 0) {
				vst1q_u32(bits.data(), vshrq_n_u32(ph, 31));
			}
			else {
				const U4 before = vsubq_u32(ph, vdupq_n_u32(inc));
				U4 wrapped = vshrq_n_u32(vcltq_u32(ph, before), 31); // 1 where it wrapped
				wrapped = vaddq_u32(wrapped, vextq_u32(vdupq_n_u32(0), wrapped, 3));
				wrapped = vaddq_u32(wrapped, vextq_u32(vdupq_n_u32(0), wrapped, 2)); // running count
				const U4 total = vaddq_u32(vdupq_n_u32(wraps), wrapped);
				const int32x4_t shift = vdupq_n_s32(-(p.subShift - 1));
				vst1q_u32(bits.data(), vandq_u32(vshlq_u32(total, shift), vdupq_n_u32(1)));
				wraps = vgetq_lane_u32(total, 3);
			}
			std::array<float, 4> sub;
			float lp = s.lp[1];
			for (int32_t k = 0; k < 4; k++) {
				lp += p.subLp * ((bits[k] ? -1.f : 1.f) - lp);
				sub[k] = lp;
			}
			s.lp[1] = lp;
			x = vmlaq_n_f32(x, vld1q_f32(sub.data()), p.sub);
		}
		s.phase[0] += 4 * inc;
		F4 ampV;
		if (s.hold >= 4) {
			s.hold -= 4;
			ampV = vdupq_n_f32(amp);
		}
		else if (s.hold == 0) {
			ampV = vmulq_n_f32(ampSteps, amp);
			amp = vgetq_lane_f32(ampV, 3);
		}
		else {
			std::array<float, 4> a;
			for (int32_t k = 0; k < 4; k++) {
				if (s.hold > 0) {
					s.hold--;
				}
				else {
					amp *= p.ampCoef;
				}
				a[k] = amp;
			}
			ampV = vld1q_f32(a.data());
		}
		x = vmulq_f32(x, ampV);
		vst1q_f32(out + g, x);
		if (clicking) {
			for (int32_t k = 0; k < 4; k++) {
				float c = p.pulse * s.click;
				s.click *= p.pulseCoef;
				if (clickNoisy) {
					c += p.clickNoise * clickNoiseEnv * noise(s.rng);
					clickNoiseEnv *= p.clickNoiseCoef;
				}
				s.lp[0] += p.clickLp * (c - s.lp[0]);
				out[g + k] += s.lp[0];
			}
		}
	}
#else
	for (int32_t i = 0; i < n; i++) {
		// The pitch envelopes move every four samples (counted from the note's start, as the chunks are)
		if (sweeping && (i & 3) == 0) {
			inc =
			    static_cast<uint32_t>(std::min(p.baseInc * (1.f + p.d1 * s.pitchFast + p.d2 * s.pitchSlow), p.maxInc));
			if (s.toBurst > 0) {
				s.toBurst -= 4; // The 808's step holds
			}
			else {
				s.pitchFast *= p.c1;
			}
			s.pitchSlow *= p.c2;
		}
		const uint32_t last = s.phase[0];
		s.phase[0] += inc;
		float x = shapedWave(s.phase[0], w);
		x += p.even * x * x;
		if (folded) {
			// A wavefolder: the wave read round a triangle, rounded by a cubic
			float f = triangle(static_cast<uint32_t>(static_cast<int32_t>(x * p.fold * 1073741824.f)));
			f *= 1.5f - 0.5f * f * f;
			x += p.foldMix * (f - x);
		}
		if (subbed) {
			// The sub flips on every wrap of the main oscillator (0 below), every second or every fourth
			wraps += static_cast<uint32_t>(s.phase[0] < last);
			const uint32_t bit = (p.subShift == 0) ? (s.phase[0] >> 31) : (wraps >> (p.subShift - 1)) & 1u;
			s.lp[1] += p.subLp * ((bit ? -1.f : 1.f) - s.lp[1]);
			x += p.sub * s.lp[1];
		}
		if (s.hold > 0) {
			s.hold--;
		}
		else {
			amp *= p.ampCoef;
		}
		x *= amp;
		if (clicking) {
			float c = p.pulse * s.click;
			s.click *= p.pulseCoef;
			if (clickNoisy) {
				c += p.clickNoise * clickNoiseEnv * noise(s.rng);
				clickNoiseEnv *= p.clickNoiseCoef;
			}
			s.lp[0] += p.clickLp * (c - s.lp[0]);
			x += s.lp[0];
		}
		out[i] = x;
	}
#endif
	s.env[0] = amp;
	s.env[2] = clickNoiseEnv;
	s.burst = static_cast<int32_t>(wraps);
	return std::max({amp, s.click * p.pulse, clickNoiseEnv * p.clickNoise});
}

float renderSnare(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.snare;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
		if (s.env[2] * p.noise < kGone) {
			s.env[2] = 0.f;
		}
		if (s.env[1] * p.a2 < kGone) {
			s.env[1] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool clicking = s.click != 0.f;
	const bool noisy = s.env[2] != 0.f;
	const bool upper = s.env[1] != 0.f;
	const bool resonant = p.resBp != 0.f;
	const Voice::Wave w = p.wave;
	uint32_t inc1 = static_cast<uint32_t>(std::min(p.inc1, p.maxInc));
	uint32_t inc2 = static_cast<uint32_t>(std::min(p.inc2, p.maxInc));
	for (int32_t g = 0; g < n; g += 4) {
		// The heads, four samples at a time, their pitch moving every four
		if (sweeping) {
			const float f = 1.f + p.d * s.pitchFast;
			s.pitchFast *= p.pc;
			inc1 = static_cast<uint32_t>(std::min(p.inc1 * f, p.maxInc));
			inc2 = static_cast<uint32_t>(std::min(p.inc2 * f, p.maxInc));
		}
#ifdef TRIBE_VECTOR
		F4 body = vmulq_f32(shapedWave4(phases4(s.phase[0], inc1), w), vmulq_n_f32(vld1q_f32(p.c1x4.data()), s.env[0]));
		s.env[0] *= p.c1x4[3];
		if (upper) {
			const F4 env = vmulq_n_f32(vld1q_f32(p.c2x4.data()), s.env[1] * p.a2);
			body = vmlaq_f32(body, shapedWave4(phases4(s.phase[1], inc2), w), env);
			s.env[1] *= p.c2x4[3];
		}
		vst1q_f32(out + g, vmlaq_n_f32(body, vmulq_f32(body, body), p.even));
#else
		for (int32_t k = 0; k < 4; k++) {
			s.env[0] *= p.c1;
			float body = s.env[0] * shapedWave(s.phase[0] + (k + 1) * inc1, w);
			if (upper) {
				s.env[1] *= p.c2;
				body += p.a2 * s.env[1] * shapedWave(s.phase[1] + (k + 1) * inc2, w);
			}
			out[g + k] = body + p.even * body * body;
		}
#endif
		s.phase[0] += 4 * inc1;
		if (upper) {
			s.phase[1] += 4 * inc2;
		}
		// The snappy and the stick, sample by sample
		if (noisy || clicking) {
			// The snappy's envelope: held (the 909's), then falling, through the VCA's turn-on
			std::array<float, 4> noiseEnv;
			if (noisy) {
				for (int32_t k = 0; k < 4; k++) {
					float env;
					if (s.toBurst > 0) {
						s.toBurst--;
						env = s.env[2];
					}
					else {
						s.env[2] *= p.noiseCoef;
						env = std::max(0.f, s.env[2] - p.gate) * p.gateNorm;
					}
					noiseEnv[k] = 1.4f * p.noise * env;
				}
			}
			if (noisy) {
				// Two samples at half the rate, the ones between them filled in along the line
				std::array<float, 2> half;
				for (int32_t j = 0; j < 2; j++) {
					const SvfOut o = svf(s.svf[0], p.noiseHp, noise(s.rng));
					const float filtered = resonant ? o.hp + p.resBp * o.bp : o.hp;
					s.lp[0] += p.noiseLp * (filtered - s.lp[0]);
					s.lp[2] += p.noiseLp * (s.lp[0] - s.lp[2]); // two poles: both machines fall away above 8 kHz
					half[j] = s.lp[2];
				}
				out[g] += noiseEnv[0] * 0.5f * (s.lp[1] + half[0]);
				out[g + 1] += noiseEnv[1] * half[0];
				out[g + 2] += noiseEnv[2] * 0.5f * (half[0] + half[1]);
				out[g + 3] += noiseEnv[3] * half[1];
				s.lp[1] = half[1];
			}
			if (clicking) {
				for (int32_t k = 0; k < 4; k++) {
					out[g + k] += p.pulse * s.click * (0.6f + 0.4f * noise(s.rng));
					s.click *= p.pulseCoef;
				}
			}
		}
	}
	return std::max({s.env[0], s.env[1] * p.a2, s.env[2] * p.noise, s.click * p.pulse});
}

float renderClap(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.clap;
	// env[0]: the burst, env[1]: the tail, env[2]: the whole clap. The noise's band passes run at half the rate (its
	// band sits far under that Nyquist), every other sample filled in along the line; the envelopes run at full rate.
	for (int32_t g = 0; g < n; g += 4) {
		if (s.burst < p.bursts) {
			s.toBurst -= 4;
			if (s.toBurst <= 0) {
				s.env[0] = 1.f;
				s.burst++;
				s.toBurst = p.spacing;
				if (p.jitter > 0) {
					s.toBurst +=
					    static_cast<int32_t>((s.jitter = s.jitter * 1664525u + 1013904223u) >> 16) % (2 * p.jitter + 1)
					    - p.jitter;
					s.toBurst = std::max<int32_t>(s.toBurst, 8);
				}
				if (s.burst == p.bursts) {
					s.env[1] = 1.f;
				}
			}
		}
		const bool bursting = s.env[0] > 1e-4f; // under the tail by then
		const bool tailing = s.env[1] > kGone;
		std::array<float, 2> b{0.f, 0.f};
		std::array<float, 2> t{0.f, 0.f};
		for (int32_t j = 0; j < 2; j++) {
			const float nz = noise(s.rng);
			if (bursting) {
				b[j] = svf(s.svf[0], p.bp, nz).bp;
			}
			if (tailing) {
				t[j] = svf(s.svf[1], p.tailBp, nz).bp;
			}
		}
		const std::array<float, 4> b4{0.5f * (s.lp[0] + b[0]), b[0], 0.5f * (b[0] + b[1]), b[1]};
		const std::array<float, 4> t4{0.5f * (s.lp[1] + t[0]), t[0], 0.5f * (t[0] + t[1]), t[1]};
		s.lp[0] = b[1];
		s.lp[1] = t[1];
		const float e0 = s.env[0] * p.burstLevel;
		const float e1 = s.env[1] * p.tail;
		const float e2 = s.env[2] * p.level;
		for (int32_t k = 0; k < 4; k++) {
			out[g + k] = (e0 * p.burstx4[k] * b4[k] + e1 * p.tailx4[k] * t4[k]) * e2 * p.ampx4[k];
		}
		s.env[0] *= p.burstx4[3];
		s.env[1] *= p.tailx4[3];
		s.env[2] *= p.ampx4[3];
	}
	const bool more = s.burst < p.bursts;
	return more ? s.env[2] : s.env[2] * std::max(s.env[0] * p.burstLevel, s.env[1] * p.tail);
}

float renderTom(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.tom;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
		if (s.env[1] * p.noise < kGone) {
			s.env[1] = 0.f;
		}
		if (s.env[2] * p.overtone < kGone) {
			s.env[2] = 0.f;
		}
	}
	if (chunkStart) {
		// The bend eases along a quarter sine over its time, stepped in line across each whole chunk
		const float from = s.bend;
		const float to = std::min(1.f, from + p.bendPerChunk);
		s.bend = to;
		s.bendMul = fastExp2(p.bendSemis / 12.f * fastSin(1.5707963f * from));
		s.bendStep = (fastExp2(p.bendSemis / 12.f * fastSin(1.5707963f * to)) - s.bendMul) * (1.f / kChunk);
	}
	float bendMul = s.bendMul;
	const float bendStep = s.bendStep;
	const bool sweeping = s.pitchFast != 0.f || p.bendSemis != 0.f;
	const bool clicking = s.click != 0.f;
	const bool noisy = s.env[1] != 0.f;
	const bool overtone = s.env[2] != 0.f;
	const bool shaped = p.shape != 0.f;
	for (int32_t i = 0; i < n; i++) {
		float inc = p.baseInc;
		if (sweeping) {
			inc *= (1.f + p.d * s.pitchFast) * bendMul;
			s.pitchFast *= p.pc;
			bendMul += bendStep;
		}
		inc = std::min(inc, p.maxInc);
		s.phase[0] += static_cast<uint32_t>(inc);
		float x = s.env[0] * (shaped ? head(s.phase[0], p.shape) : sinef(s.phase[0]));
		s.env[0] *= p.ampCoef;
		if (overtone) {
			s.phase[1] += static_cast<uint32_t>(std::min(inc * p.overtoneRatio, p.maxInc));
			x += p.overtone * s.env[2] * sinef(s.phase[1]);
			s.env[2] *= p.overtoneCoef;
		}
		if (noisy || clicking) {
			const float nz = noise(s.rng);
			if (noisy) {
				s.lp[0] += p.noiseLp * (nz - s.lp[0]);
				x += 1.5f * p.noise * s.env[1] * s.lp[0];
				s.env[1] *= p.noiseCoef;
			}
			if (clicking) {
				s.lp[1] += 0.5f * (nz - s.lp[1]);
				x += p.pulse * s.click * (0.5f + 0.5f * s.lp[1]);
				s.click *= p.pulseCoef;
			}
		}
		out[i] = x;
	}
	s.bendMul = bendMul;
	return std::max({s.env[0], s.env[1] * p.noise, s.env[2] * p.overtone, s.click * p.pulse});
}

float renderRim(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.rim;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		for (int32_t j = 0; j < 3; j++) {
			if (s.env[j] * p.amp[j] < kGone) {
				s.env[j] = 0.f;
			}
		}
		if (s.env[3] * p.noise < kGone) {
			s.env[3] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool third = s.env[2] != 0.f;
	const bool noisy = s.env[3] != 0.f;
	constexpr Voice::Wave kSine{1.f, kSin1, kSin3, kSin5};
	std::array<uint32_t, 3> inc = p.inc;
	for (int32_t g = 0; g < n; g += 4) {
		if (sweeping) {
			const float f = 1.f + p.d * s.pitchFast;
			s.pitchFast *= p.pc;
			for (int32_t j = 0; j < 3; j++) {
				inc[j] = static_cast<uint32_t>(static_cast<float>(p.inc[j]) * f);
			}
		}
		const int32_t modes = third ? 3 : 2;
#ifdef TRIBE_VECTOR
		F4 x = vdupq_n_f32(0.f);
		for (int32_t j = 0; j < modes; j++) {
			const F4 env = vmulq_n_f32(vld1q_f32(p.coefx4[j].data()), p.amp[j] * s.env[j]);
			x = vmlaq_f32(x, shapedWave4(phases4(s.phase[j], inc[j]), kSine), env);
			s.env[j] *= p.coefx4[j][3];
			s.phase[j] += 4 * inc[j];
		}
		if (noisy) {
			// Its high passed noise at half the rate, every other sample filled in
			const float h0 = svf(s.svf[0], p.noiseHp, noise(s.rng)).hp;
			const float h1 = svf(s.svf[0], p.noiseHp, noise(s.rng)).hp;
			const float e = p.noise * s.env[3];
			const std::array<float, 4> nz{e * 0.5f * (s.lp[1] + h0), e * h0, e * 0.5f * (h0 + h1), e * h1};
			s.lp[1] = h1;
			s.env[3] *= p.noiseCoef4;
			x = vaddq_f32(x, vld1q_f32(nz.data()));
		}
		// The 808's swing VCA clips the rim hard
		vst1q_f32(out + g, softClip4(vmulq_n_f32(x, p.clipGain)));
#else
		for (int32_t k = 0; k < 4; k++) {
			float x = 0.f;
			for (int32_t j = 0; j < modes; j++) {
				s.env[j] *= p.coef[j];
				x += p.amp[j] * s.env[j] * shapedWave(s.phase[j] + (k + 1) * inc[j], kSine);
			}
			if (noisy && (k & 1) == 0) {
				s.lp[1] = svf(s.svf[0], p.noiseHp, noise(s.rng)).hp;
				s.lp[1] = svf(s.svf[0], p.noiseHp, noise(s.rng)).hp;
			}
			if (noisy) {
				x += p.noise * s.env[3] * s.lp[1];
			}
			out[g + k] = softClip(x * p.clipGain);
		}
		if (noisy) {
			s.env[3] *= p.noiseCoef4;
		}
		for (int32_t j = 0; j < modes; j++) {
			s.phase[j] += 4 * inc[j];
		}
#endif
		// Then a high pass takes the thump out
		for (int32_t k = 0; k < 4; k++) {
			s.lp[0] += p.hp * (out[g + k] - s.lp[0]);
			out[g + k] = (out[g + k] - s.lp[0]) * p.level;
		}
	}
	return std::max({s.env[0] * p.amp[0], s.env[1] * p.amp[1], s.env[2] * p.amp[2], s.env[3] * p.noise});
}

/// The six squares, summed (ring 0) or ring modulated in pairs (ring 1), -1 to 1
[[gnu::always_inline]] inline float metalSource(const Voice::State& s, float ring) {
	const int32_t s0 = squareSign(s.phase[0]);
	const int32_t s1 = squareSign(s.phase[1]);
	const int32_t s2 = squareSign(s.phase[2]);
	const int32_t s3 = squareSign(s.phase[3]);
	const int32_t s4 = squareSign(s.phase[4]);
	const int32_t s5 = squareSign(s.phase[5]);
	const int32_t sum = 6 + 2 * (s0 + s1 + s2 + s3 + s4 + s5);         // -6 to 6
	const int32_t rings = 3 + 2 * ((s0 ^ s1) + (s2 ^ s3) + (s4 ^ s5)); // -3 to 3
	return static_cast<float>(sum) * (1.f / 6.f) * (1.f - ring) + static_cast<float>(rings) * (1.f / 3.f) * ring;
}

float renderMetal(Voice& v, float* __restrict out, int32_t n, bool chunkStart, bool cymbal) {
	auto& s = v.s_;
	const auto& p = v.p_.v.metal;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
		if (s.env[1] * p.noise < kGone) {
			s.env[1] = 0.f;
		}
		if (s.env[2] * p.low < kGone) {
			s.env[2] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool clicking = s.click != 0.f;
	const bool noisy = s.env[1] != 0.f;
	const bool low = s.env[2] != 0.f;
	const bool gritty = p.grit != 0.f;
	const bool swinging = p.swingNeg != 1.f;
	const bool gated = p.gate != 0.f;
	for (int32_t i = 0; i < n; i++) {
		if (sweeping) {
			const float f = 1.f + p.d * s.pitchFast;
			s.pitchFast *= p.pc;
			for (int32_t j = 0; j < 6; j++) {
				s.phase[j] += static_cast<uint32_t>(static_cast<float>(p.inc[j]) * f);
			}
		}
		else {
			for (int32_t j = 0; j < 6; j++) {
				s.phase[j] += p.inc[j];
			}
		}
		float metal = metalSource(s, p.ring);
		if (gritty) {
			// The 909's samples: 6 bits, held at 32 kHz
			const uint32_t before = s.jitter;
			s.jitter += p.gritInc;
			if (s.jitter < before) {
				s.lp[2] = roundFast(metal * 31.f) * (1.f / 31.f);
			}
			metal += p.grit * (s.lp[2] - metal);
		}
		float nz = 0.f;
		if (noisy || clicking) {
			const float w = noise(s.rng);
			s.lp[0] += p.noiseLp * (w - s.lp[0]);
			nz = s.lp[0];
			if (clicking) {
				metal += p.pulse * s.click * 4.f * w;
				s.click *= p.pulseCoef;
			}
		}
		float x;
		// The VCA: past its turn-on the level falls away to nothing
		const float amp = gated ? std::max(0.f, s.env[0] - p.gate) * p.gateNorm : s.env[0];
		if (!cymbal) {
			const float src = metal * amp + (noisy ? 2.f * p.noise * s.env[1] * nz : 0.f);
			float v = svf(s.svf[0], p.bp, src).bp;
			if (swinging) {
				v *= (v > 0.f) ? p.swingPos : p.swingNeg;
			}
			x = svf(s.svf[1], p.hp, v).hp;
			s.env[0] *= p.ampCoef;
			s.env[1] *= p.noiseCoef;
		}
		else {
			const float src = metal + (noisy ? 2.f * p.noise * nz : 0.f);
			float hi = amp * svf(s.svf[1], p.hp, src).hp;
			if (swinging) {
				// The swing VCA, then a DC blocker for what its lopsided gain leaves behind
				hi *= (hi > 0.f) ? p.swingPos : p.swingNeg;
				s.lp[1] += 0.01f * (hi - s.lp[1]);
				hi -= s.lp[1];
			}
			x = p.high * hi;
			if (low) {
				// The low band, then its own high pass (one pole, in the third filter's state)
				const float b = svf(s.svf[0], p.bp, src).bp;
				s.svf[2].ic1 += p.lowHp * (b - s.svf[2].ic1);
				x += p.low * s.env[2] * (b - s.svf[2].ic1);
				s.env[2] *= p.lowCoef;
			}
			s.env[0] *= p.ampCoef;
			s.env[1] *= p.noiseCoef;
		}
		out[i] = x;
	}
	// The high band (with the noise in it) at its level, the low band at its
	return std::max({s.env[0] * (cymbal ? p.high : 1.f), s.env[1] * p.noise, s.env[2] * p.low, s.click * p.pulse});
}

float renderBell(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.bell;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool clicking = s.click != 0.f;
	const bool shaped = p.shape != 0.f;
	const bool ringing = p.ring != 0.f;
	for (int32_t i = 0; i < n; i++) {
		float f = 1.f;
		if (sweeping) {
			f += p.d * s.pitchFast;
			s.pitchFast *= p.pc;
		}
		s.phase[0] += static_cast<uint32_t>(static_cast<float>(p.inc[0]) * f);
		s.phase[1] += static_cast<uint32_t>(static_cast<float>(p.inc[1]) * f);
		float a = blepSquare(s.phase[0], p.blep[0], p.invInc[0]);
		float b = blepSquare(s.phase[1], p.blep[1], p.invInc[1]);
		if (shaped) {
			a += p.shape * (triangle(s.phase[0]) - a);
			b += p.shape * (triangle(s.phase[1]) - b);
		}
		float x = 0.5f * (a + b);
		if (ringing) {
			x += p.ring * (a * b - x);
		}
		if (clicking) {
			x += p.pulse * s.click * 3.f * noise(s.rng);
			s.click *= p.pulseCoef;
		}
		const float env = p.fast * s.env[1] + (1.f - p.fast) * s.env[0];
		s.env[0] *= p.slowCoef;
		s.env[1] *= p.fastCoef;
		out[i] = env * svf(s.svf[0], p.bp, x).bp;
	}
	return std::max(p.fast * s.env[1] + (1.f - p.fast) * s.env[0], s.click * p.pulse);
}

#ifdef TRIBE_HARNESS_PEAK
} // namespace
float harnessPeak = 0.f; ///< The loudest sample before the output clamp, for the host harness
namespace {
#endif

/// What the output stage does to a chunk: the level trim, Punch (a soft clipper driven up to three times over at the
/// start, easing back to clean, made up so a full scale peak stays full scale), then the drive. Punch moves in steps of
/// four samples, which its slow ease can't hear, so it costs one divide per four.
struct OutStage {
	float trim;
	float gain;
	bool driven;
	bool punching;
	float punchEnv;   ///< Running: the punch envelope
	float punchCoef4; ///< Its fall over four samples
};

/// Level trim, then drive after the envelopes, so the tail cleans up as it dies away, then the crush
#if defined(__ARM_NEON) && !defined(TRIBE_HARNESS_PEAK)
[[gnu::always_inline]] inline void output4(const float* in, int32_t* out, OutStage& o) {
	float32x4_t x = vmulq_n_f32(vld1q_f32(in), o.trim);
	if (o.punching) {
		const float drive = 1.f + 2.f * o.punchEnv;
		x = vmulq_n_f32(softClip4(vmulq_n_f32(x, drive)), 1.f / softClip(drive));
		o.punchEnv *= o.punchCoef4;
	}
	if (o.driven) {
		x = softClip4(vmulq_n_f32(x, o.gain));
	}
	x = vminq_f32(vmaxq_f32(x, vdupq_n_f32(-1.f)), vdupq_n_f32(1.f));
	vst1q_s32(out, vcvtq_s32_f32(vmulq_n_f32(x, kFullScale)));
}

void output(const float* __restrict in, int32_t* __restrict out, int32_t n, OutStage& o) {
	const int32_t whole = n & ~3;
	for (int32_t i = 0; i < whole; i += 4) {
		output4(in + i, out + i, o);
	}
	if (whole < n) {
		std::array<float, 4> rest{};
		std::array<int32_t, 4> outRest;
		std::copy(in + whole, in + n, rest.begin());
		output4(rest.data(), outRest.data(), o);
		std::copy(outRest.begin(), outRest.begin() + (n - whole), out + whole);
	}
}
#else
void output(const float* __restrict in, int32_t* __restrict out, int32_t n, OutStage& o) {
	for (int32_t i = 0; i < n; i++) {
		float x = in[i] * o.trim;
		if (o.punching) {
			const float drive = 1.f + 2.f * o.punchEnv;
			x = softClip(x * drive) / softClip(drive);
			if ((i & 3) == 3) {
				o.punchEnv *= o.punchCoef4;
			}
		}
		if (o.driven) {
			x = softClip(x * o.gain);
		}
#ifdef TRIBE_HARNESS_PEAK
		harnessPeak = std::max(harnessPeak, std::abs(x));
#endif
		out[i] = static_cast<int32_t>(std::clamp(x, -1.f, 1.f) * kFullScale);
	}
}
#endif

} // namespace

#ifdef TRIBE_TUNE
/// Offline tuning: the ends as float arrays by name, for the fitting tools
float* tuneTable(const char* name, int* count) {
	struct Entry {
		const char* name;
		float* p;
		int n;
	};
	static const Entry kEntries[] = {
	    {"kTrim", reinterpret_cast<float*>(&kTrim), static_cast<int>(sizeof(kTrim) / sizeof(float))},
	    {"kKick808", reinterpret_cast<float*>(&kKick808), static_cast<int>(sizeof(kKick808) / sizeof(float))},
	    {"kKick909", reinterpret_cast<float*>(&kKick909), static_cast<int>(sizeof(kKick909) / sizeof(float))},
	    {"kSnare808", reinterpret_cast<float*>(&kSnare808), static_cast<int>(sizeof(kSnare808) / sizeof(float))},
	    {"kSnare909", reinterpret_cast<float*>(&kSnare909), static_cast<int>(sizeof(kSnare909) / sizeof(float))},
	    {"kClap808", reinterpret_cast<float*>(&kClap808), static_cast<int>(sizeof(kClap808) / sizeof(float))},
	    {"kClap909", reinterpret_cast<float*>(&kClap909), static_cast<int>(sizeof(kClap909) / sizeof(float))},
	    {"kTom808", reinterpret_cast<float*>(&kTom808), static_cast<int>(sizeof(kTom808) / sizeof(float))},
	    {"kTom909", reinterpret_cast<float*>(&kTom909), static_cast<int>(sizeof(kTom909) / sizeof(float))},
	    {"kRim808", reinterpret_cast<float*>(&kRim808), static_cast<int>(sizeof(kRim808) / sizeof(float))},
	    {"kRim909", reinterpret_cast<float*>(&kRim909), static_cast<int>(sizeof(kRim909) / sizeof(float))},
	    {"kClave", reinterpret_cast<float*>(&kClave), static_cast<int>(sizeof(kClave) / sizeof(float))},
	    {"kMetal808", reinterpret_cast<float*>(&kMetal808), static_cast<int>(sizeof(kMetal808) / sizeof(float))},
	    {"kMetal909", reinterpret_cast<float*>(&kMetal909), static_cast<int>(sizeof(kMetal909) / sizeof(float))},
	    {"kHat808", reinterpret_cast<float*>(&kHat808), static_cast<int>(sizeof(kHat808) / sizeof(float))},
	    {"kHat909", reinterpret_cast<float*>(&kHat909), static_cast<int>(sizeof(kHat909) / sizeof(float))},
	    {"kCym808", reinterpret_cast<float*>(&kCym808), static_cast<int>(sizeof(kCym808) / sizeof(float))},
	    {"kCym909", reinterpret_cast<float*>(&kCym909), static_cast<int>(sizeof(kCym909) / sizeof(float))},
	    {"kBell808", reinterpret_cast<float*>(&kBell808), static_cast<int>(sizeof(kBell808) / sizeof(float))},
	    {"kBell909", reinterpret_cast<float*>(&kBell909), static_cast<int>(sizeof(kBell909) / sizeof(float))},
	};
	for (const auto& e : kEntries) {
		if (std::strcmp(e.name, name) == 0) {
			*count = e.n;
			return e.p;
		}
	}
	return nullptr;
}
#endif

float decaySeconds(Kind kind, const Settings& settings) {
	const auto& k = settings.knob;
	const float m = k[MORPH];
	if (k[DECAY] >= kHoldKnob) {
		return 1000.f;
	}
	const float d = around(k[DECAY], 6.f);
	switch (kind) {
	case Kind::KICK:
		return geo(kKick808.t60, kKick909.t60, m) * d + geo(kKick808.hold, kKick909.hold, m);
	case Kind::SNARE:
		return std::max(geo(kSnare808.t1, kSnare909.t1, m) * d,
		                geo(kSnare808.noiseT60, kSnare909.noiseT60, m) * around(k[NOISE_DECAY], 4.f));
	case Kind::CLAP:
		return std::min(geo(kClap808.t60, kClap909.t60, m) * d,
		                0.05f + geo(kClap808.tailT60, kClap909.tailT60, m) * around(k[NOISE_DECAY], 4.f));
	case Kind::TOM:
		return geo(kTom808.t60, kTom909.t60, m) * d;
	case Kind::RIM:
		return 0.08f * around(k[DECAY], 4.f);
	case Kind::HAT:
		return geo(kHat808.t60, kHat909.t60, m) * around(k[DECAY], kHatRange);
	case Kind::CYMBAL:
		return geo(kCym808.t60, kCym909.t60, m) * d;
	case Kind::COWBELL:
		return geo(kBell808.t60, kBell909.t60, m) * d;
	default:
		return 1.f;
	}
}

void Voice::reset() {
	*this = Voice{};
	kind_ = Kind::NUM_KINDS;
	pendingTrigger_ = false;
	finished_ = true;
	prepared_ = false;
	level_ = 0.f;
}

void Voice::prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	p_.settings = settings;
	p_.phaseIncrement = phaseIncrement;
	p_.sampleRate = sampleRate;
	p_.kind = kind;
	prepared_ = true;
	p_.hz = static_cast<float>(phaseIncrement) * (1.f / 4294967296.f) * sampleRate;
	p_.driveGain = fastPow(10.f, 0.75f * settings.knob[DRIVE] * settings.knob[DRIVE]);
	p_.trim = trimFor(kind, settings.knob[MORPH]);
	p_.punchCoef4 = decayFor(0.18f, sampleRate * 0.25f);
	p_.crushing = settings.crush > 0.f;
	if (p_.crushing) {
		// Down to a sixth of the rate and 5 bits at the top, the 909's cymbal ROMs and worse
		const float c = settings.crush;
		const float every = 1.f + 5.f * c * c; // samples per held value
		// At the full rate the phase steps a whole turn less one, so it wraps on every sample
		p_.crushInc = (every < 1.001f) ? 0xFFFFFFFFu : static_cast<uint32_t>(4294967296.f / every);
		p_.crushStep = fastExp2(-(15.f - 10.f * c));
		p_.crushInvStep = 1.f / p_.crushStep;
	}
	const float m = settings.knob[MORPH];
	switch (kind) {
	case Kind::KICK:
		prepareKick(*this, m, sampleRate);
		break;
	case Kind::SNARE:
		prepareSnare(*this, m, sampleRate);
		break;
	case Kind::CLAP:
		prepareClap(*this, m, sampleRate);
		break;
	case Kind::TOM:
		prepareTom(*this, m, sampleRate);
		break;
	case Kind::RIM:
		prepareRim(*this, m, sampleRate);
		break;
	case Kind::HAT:
		prepareMetal(*this, m, sampleRate, false);
		break;
	case Kind::CYMBAL:
		prepareMetal(*this, m, sampleRate, true);
		break;
	case Kind::COWBELL:
		prepareBell(*this, m, sampleRate);
		break;
	case Kind::NUM_KINDS:
		break;
	}
}

void Voice::start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	kind_ = kind;
	const uint32_t seed = s_.rng;
	s_ = State{};
	s_.rng = (seed != 0) ? seed : 0x2545F491u;
	s_.jitter = 0x9E3779B9u;
	s_.pitchFast = s_.pitchSlow = 1.f;
	s_.env[0] = s_.env[1] = s_.env[2] = s_.env[3] = 1.f;
	s_.click = 1.f;
	s_.punchEnv = 1.f;
	s_.crushPhase = 0xFFFFFFFFu; // so the crush takes its first sample at once
	s_.toBurst = 1;
	if (kind == Kind::CLAP) {
		s_.env[0] = s_.env[1] = 0.f; // The bursts and tail start when they're struck
	}
	if (!prepared_ || p_.kind != kind || !(p_.settings == settings) || p_.phaseIncrement != phaseIncrement
	    || p_.sampleRate != sampleRate) {
		prepare(kind, settings, phaseIncrement, sampleRate);
	}
	if (kind == Kind::KICK) {
		s_.hold = p_.v.kick.holdSamples;
		s_.toBurst = p_.v.kick.stepHold;
	}
	else if (kind == Kind::SNARE) {
		s_.toBurst = p_.v.snare.noiseHold;
	}
	pos_ = 0;
	level_ = 1.f;
	ending_ = false;
	finished_ = false;
}

void Voice::render(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                   int32_t numSamples) {
	if (pendingTrigger_ || kind != kind_) {
		const bool trigger = pendingTrigger_;
		pendingTrigger_ = false;
		carried_ = 0; // what's left of the last note's group goes
		if (!trigger && kind_ == Kind::NUM_KINDS) {
			std::fill(out, out + numSamples, 0);
			return;
		}
		start(kind, settings, phaseIncrement, sampleRate);
	}
	// The voice runs in groups of four samples counted from the note's start, so its envelopes can step and its
	// oscillators run four at a time, and sound the same at any host block size: a group split by the host's blocks is
	// rendered whole and the rest carried to the next call.
	if (carried_ > 0) {
		const int32_t take = std::min(numSamples, carried_);
		std::copy(carry_.begin() + (4 - carried_), carry_.begin() + (4 - carried_) + take, out);
		carried_ -= take;
		out += take;
		numSamples -= take;
	}
	const int32_t whole = numSamples & ~3;
	if (whole > 0) {
		renderGroups(kind, settings, phaseIncrement, sampleRate, out, whole);
	}
	const int32_t rest = numSamples - whole;
	if (rest > 0) {
		renderGroups(kind, settings, phaseIncrement, sampleRate, carry_.data(), 4);
		std::copy(carry_.begin(), carry_.begin() + rest, out + whole);
		carried_ = 4 - rest;
	}
}

void Voice::renderGroups(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                         int32_t numSamples) {
	if (finished_) {
		std::fill(out, out + numSamples, 0);
		return;
	}
	if (!(p_.settings == settings) || p_.phaseIncrement != phaseIncrement || p_.sampleRate != sampleRate) {
		prepare(kind, settings, phaseIncrement, sampleRate);
	}

	OutStage stage{p_.trim, p_.driveGain, settings.knob[DRIVE] > 0.f, false, 0.f, p_.punchCoef4};
	float buf[kChunk];
	while (numSamples > 0) {
		const int32_t offset = static_cast<int32_t>(pos_ % kChunk);
		const int32_t n = std::min(numSamples, kChunk - offset);
		const bool chunkStart = offset == 0;
		if (chunkStart && level_ < kEndLevel) {
			ending_ = true;
		}

		float level;
		switch (kind) {
		case Kind::KICK:
			level = renderKick(*this, buf, n, chunkStart);
			break;
		case Kind::SNARE:
			level = renderSnare(*this, buf, n, chunkStart);
			break;
		case Kind::CLAP:
			level = renderClap(*this, buf, n, chunkStart);
			break;
		case Kind::TOM:
			level = renderTom(*this, buf, n, chunkStart);
			break;
		case Kind::RIM:
			level = renderRim(*this, buf, n, chunkStart);
			break;
		case Kind::HAT:
			level = renderMetal(*this, buf, n, chunkStart, false);
			break;
		case Kind::CYMBAL:
			level = renderMetal(*this, buf, n, chunkStart, true);
			break;
		case Kind::COWBELL:
			level = renderBell(*this, buf, n, chunkStart);
			break;
		default:
			std::fill(buf, buf + n, 0.f);
			level = 0.f;
			break;
		}

		if (p_.crushing) {
			// Held for a number of samples, and its bits cut
			for (int32_t i = 0; i < n; i++) {
				const uint32_t before = s_.crushPhase;
				s_.crushPhase += p_.crushInc;
				if (s_.crushPhase < before) {
					s_.crushHeld = roundFast(buf[i] * p_.crushInvStep) * p_.crushStep;
				}
				buf[i] = s_.crushHeld;
			}
		}
		if (ending_) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] *= static_cast<float>(kChunk - offset - i) * (1.f / kChunk);
			}
		}
		// Punch eases off to nothing in about a fifth of a second, then costs nothing
		stage.punching = settings.punch && s_.punchEnv > 1e-3f;
		stage.punchEnv = s_.punchEnv;
		output(buf, out, n, stage);
		s_.punchEnv = stage.punching ? stage.punchEnv : 0.f;
		pos_ += n;
		out += n;
		numSamples -= n;

		if (!ending_) {
			level_ = level;
		}
		else if (pos_ % kChunk != 0) {
			level_ = level * static_cast<float>(kChunk - offset - n) * (1.f / kChunk);
		}
		else {
			std::fill(out, out + numSamples, 0);
			finished_ = true;
			level_ = 0.f;
			return;
		}
	}
}

} // namespace deluge::dsp::drum_synth::tribe
