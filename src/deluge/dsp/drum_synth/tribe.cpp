/*
 * TRIBE. See tribe.h for what it is.
 *
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/tribe.h"
#include "dsp/drum_synth/four.h"
#include "dsp/drum_synth/whole.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

namespace deluge::dsp::drum_synth::tribe {

#ifdef TRIBE_TUNE
#define TRIBE_END
#else
#define TRIBE_END constexpr
#endif

namespace {

using namespace whole;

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

constexpr int32_t kChunk = 64;
constexpr float kEndLevel = 1e-3f;     ///< -60 dB: the voice fades out over a chunk and ends
constexpr float kGone = 3e-6f;         ///< A layer under this (-110 dB) is skipped
constexpr float kHoldKnob = 0.995f;    ///< Decay at or above this holds
constexpr float kSweepOver = 0x1p-20f; ///< A pitch envelope under this has finished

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
/// 2^x and a^b for a > 0. These and the ones below that use them are only for prepare(), dozens of times: copies of
/// them were 20 KB of fast RAM. Most knobs of most sounds sit at their middle, which is a power of nothing.
[[gnu::noinline]] float pow2(float x) {
	return (x == 0.f) ? 1.f : fastExp2(x);
}
[[gnu::noinline]] float powOf(float a, float b) {
	return (b == 0.f) ? 1.f : fastExp2(b * fastLog2(a));
}
/// a^b, a's log worked out ahead where it's a constant
[[gnu::always_inline]] inline float fastPow(float a, float b) {
	const float log = fastLog2(a);
	return __builtin_constant_p(log) ? pow2(b * log) : powOf(a, b);
}
inline float fastExp(float x) {
	return pow2(x * 1.44269504f);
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
[[gnu::noinline]] float centred(float knob) {
	const float v = knob * 127.f;
	return (v < 64.f) ? (v - 64.f) / 64.f : (v - 64.f) / 63.f;
}
/// A level knob: 0 at 0, 1 at 64, `top` at 127
[[gnu::noinline]] float amount(float knob, float top) {
	const float v = knob * 127.f;
	return (v <= 64.f) ? v / 64.f : 1.f + (v - 64.f) / 63.f * (top - 1.f);
}
/// A time or frequency knob: range^-1 at 0, 1 at 64, range at 127
[[gnu::always_inline]] inline float around(float knob, float range) {
	return fastPow(range, centred(knob));
}
/// Morph a time or frequency (in log) and a level (in line)
[[gnu::always_inline]] inline float geo(float a, float b, float m) {
	return a * fastPow(b / a, m);
}
inline float mix(float a, float b, float m) {
	return a + (b - a) * m;
}

/// Per sample multiplier falling 60 dB in t60 seconds
[[gnu::noinline]] float decayFor(float t60, float sr) {
	return (t60 <= 0.f) ? 0.f : fastExp(-6.907755f / (t60 * sr));
}
/// Per sample multiplier with a time constant (falls to 1/e) of tau seconds
[[gnu::noinline]] float tauFor(float tau, float sr) {
	return (tau <= 0.f) ? 0.f : fastExp(-1.f / (tau * sr));
}
/// One-pole low pass coefficient
[[gnu::noinline]] float onePole(float hz, float sr) {
	return 1.f - fastExp(-6.2831853f * std::min(hz, 0.45f * sr) / sr);
}

[[gnu::noinline]] uint32_t incFor(float hz, float sr) {
	return static_cast<uint32_t>(std::clamp(hz, 0.f, 0.45f * sr) * (4294967296.f / sr));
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
using Direct = Voice::Direct;

/// The band or high pass of a state variable filter, as a biquad: y = in (x - x two before) or in (x - 2 x before + x
/// two before), and y1 and y2 of its last two outputs. The band's peak is its Q.
[[gnu::noinline]] Direct filterFor(float hz, float q, float sr, bool band) {
	const float g = fastTan(3.14159265f * std::clamp(hz, 10.f, 0.45f * sr) / sr);
	const float over = 1.f / (1.f + g * (g + 1.f / q));
	const int32_t y2 = fixed((g * (1.f / q - g) - 1.f) * over, 30);
	// At a low pitch y1's last bits are everything: there it's worked out from what the two leave of a steady input
	const int32_t y1 =
	    (g > 0.5f) ? fixed(2.f * (1.f - g * g) * over, 30) : ((1 << 30) - fixed(4.f * g * g * over, 30)) - y2;
	return {fixed(band ? g * over : over, 30), y1, y2};
}
inline Direct bandPass(float hz, float q, float sr) {
	return filterFor(hz, q, sr, true);
}
inline Direct highPass(float hz, float q, float sr) {
	return filterFor(hz, q, sr, false);
}

/// g^2 / (1 + g / Q + g^2) of a filter (q32): what its poles leave of a steady input
inline float steadyOf(const Direct& f) {
	return static_cast<float>((int64_t{1} << 30) - f.y1 - f.y2);
}
/// What a filter's two states make next, from the state variable filter's own states (which a change of settings leaves
/// as they are): its output with no input, and the rest of the one after. band and high are its mix of the two.
struct FilterStates {
	float a = 1.f, b = 0.f, c = 0.f, d = 1.f;
	FilterStates() = default;
	[[gnu::noinline]] FilterStates(const Direct& f, float band, float high) {
		const float a1 = (1.f + (static_cast<float>(f.y1) - static_cast<float>(f.y2)) * 0x1p-30f) * 0.25f;
		const float a3 = steadyOf(f) * 0x1p-32f;
		const float a2 = std::sqrt(a1 * std::max(a3, 1e-9f));
		const float k = (1.f + static_cast<float>(f.y2) * 0x1p-30f) * 0.5f / a2;
		const float trace = static_cast<float>(f.y1) * 0x1p-30f;
		const float mix = band - high * k;
		a = mix * a1 - high * a2;
		b = -mix * a2 - high * (1.f - a3);
		c = a * (2.f * a1 - 1.f) + b * 2.f * a2 - trace * a;
		d = -a * 2.f * a2 + b * (1.f - 2.f * a3) - trace * b;
	}
};
/// Carries a filter on from its old settings to its new ones as the state variable filter would
[[gnu::noinline]] void carry(std::array<int32_t, 2>& state, const FilterStates& from, const FilterStates& to) {
	const float det = from.a * from.d - from.b * from.c;
	if ((state[0] | state[1]) == 0 || det == 0.f) {
		return;
	}
	const float x = static_cast<float>(state[0]) / det;
	const float y = static_cast<float>(state[1]) / det;
	const float ic1 = from.d * x - from.b * y;
	const float ic2 = from.a * y - from.c * x;
	state = {fixed(to.a * ic1 + to.b * ic2, 0), fixed(to.c * ic1 + to.d * ic2, 0)};
}

/// Soft clip with unity slope at zero, reaching +-1 at +-3 and flat beyond (the Cyc engines' drive curve)
[[gnu::noinline]] float softClip(float x) {
	x = std::clamp(x, -3.f, 3.f);
	return x * (27.f + x * x) / (27.f + 9.f * x * x);
}

/// Round to the nearest whole number, cheaply: a truncating convert after adding a half away from zero (std::round is
/// a library call on the Deluge's ARMv7, with no rounding instruction)
[[gnu::always_inline]] inline float roundFast(float x) {
	return static_cast<float>(static_cast<int32_t>(x + ((x < 0.f) ? -0.5f : 0.5f)));
}

/// The main decay knob: t60 at 64 is the machine's, 1/6 to 6 times it either way; the top holds
inline float mainT60(float machine, float knob) {
	return (knob >= kHoldKnob) ? 1000.f : machine * around(knob, 6.f);
}
[[gnu::noinline]] float mainCoef(float machine, float knob, float sr, float range = 6.f) {
	return (knob >= kHoldKnob) ? 1.f : decayFor(machine * around(knob, range), sr);
}
/// A coefficient's powers, one to four samples of it
[[gnu::noinline]] Voice::Fall4 fall4(float c) {
	return {c, c * c, c * c * c, c * c * c * c};
}
/// A pitch envelope's depth as half a phase increment at its top
[[gnu::noinline]] int32_t depth(float inc, float d) {
	return static_cast<int32_t>(std::min(inc * d, 2147483520.f));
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
constexpr float kMetalQ = 0.7f;      ///< The high passes'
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

using Knobs = std::array<float, NUM_KNOBS>;

void prepareKick(Voice& v, const Knobs& k, float m, float sr) {
	auto& p = v.p_.v.kick;
	const KickEnd& a = kKick808;
	const KickEnd& b = kKick909;
	const float inc = static_cast<float>(v.p_.phaseIncrement);
	p.halfInc = v.p_.phaseIncrement >> 1;

	const float sweep = centred(k[SWEEP]);
	const float depthScale = (sweep < 0.f) ? 1.f + sweep : 1.f + 3.f * sweep;
	const float timeScale = around(k[SWEEP_TIME], 4.f);
	p.d1 = depth(inc, mix(a.d1, b.d1, m) * depthScale);
	p.d2 = depth(inc, mix(a.d2, b.d2, m) * depthScale);
	// The pitch moves every four samples
	p.c1 = fallFor(tauFor(geo(a.tau1, b.tau1, m) * timeScale, sr * 0.25f));
	p.c2 = fallFor(tauFor(geo(a.tau2, b.tau2, m) * timeScale, sr * 0.25f));
	p.stepHold = static_cast<int32_t>(mix(a.stepHold, b.stepHold, m) * timeScale * sr);

	// TONE: below 64 darker, the click dulled and the wave rounded to a sine; above it brighter, the wave pushed on
	// through a triangle to a square (the BD9's WAVE switch, as a knob)
	const float tone = centred(k[TONE]);
	const float shape =
	    mix(a.shape, b.shape, m) + ((tone < 0.f) ? tone : 2.f * tone * (1.f - mix(a.shape, b.shape, m)));
	p.wave = waveShape(std::clamp(shape, 0.f, 1.f), std::clamp(2.f * tone - 1.f, 0.f, 1.f));
	p.even = mix(a.even, b.even, m);
	const float attack = amount(k[ATTACK], 3.f);
	p.pulse = fixed(mix(a.pulse, b.pulse, m) * attack, 27);
	p.pulseFall = fallFor(tauFor(geo(a.pulseTau, b.pulseTau, m), sr));
	p.clickNoise = fixed(mix(a.clickNoise, b.clickNoise, m) * attack, 27);
	p.clickNoiseFall = fallFor(tauFor(geo(a.noiseTau, b.noiseTau, m), sr));
	p.clickLp = fixed(onePole(geo(a.clickHz, b.clickHz, m) * fastPow(4.f, tone), sr), 31);

	p.ampFall = fall4(mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr));
	// SPREAD on the kick is its hold: the 808 boom held open, the 909's punch stretched
	const float hold = centred(k[SPREAD]);
	const float holdSec =
	    (hold < 0.f) ? mix(a.hold, b.hold, m) * (1.f + hold) : mix(a.hold, b.hold, m) + 0.25f * hold * hold;
	p.holdSamples = static_cast<int32_t>(holdSec * sr + 2.f) & ~3; // in groups of four

	// CHARACTER: a sine wavefolder
	p.fold = 1.f + 5.f * k[CHARACTER] * std::sqrt(k[CHARACTER]);
	p.foldMix = std::min(1.f, k[CHARACTER] * 5.f);

	// NOISE, NOISE TONE, NOISE DECAY are the BD9's sub oscillator: a square off the main oscillator, its level, its
	// low pass (dark, as the BD9 ships, to raw), and its octave (0, 1 or 2 below, in thirds of the knob)
	p.sub = 0.8f * k[NOISE] * k[NOISE];
	p.subLp = fixed(onePole(60.f * fastPow(200.f, k[NOISE_TONE]), sr), 31);
	p.subShift = std::clamp<int32_t>(2 - static_cast<int32_t>(k[NOISE_DECAY] * 3.f), 0, 2);
}

void prepareSnare(Voice& v, const Knobs& k, float m, float sr) {
	auto& p = v.p_.v.snare;
	const SnareEnd& a = kSnare808;
	const SnareEnd& b = kSnare909;
	const float hz = v.p_.hz;
	const float ratio = 1.f + (geo(a.ratio, b.ratio, m) - 1.f) * around(k[SPREAD], 2.f);
	const std::array<uint32_t, 2> inc{incFor(hz, sr), incFor(hz * ratio, sr)};

	const float sweep = centred(k[SWEEP]);
	const float d =
	    mix(a.d, b.d, m) * ((sweep < 0.f) ? 1.f + sweep : 1.f + 4.f * sweep) + ((sweep > 0.f) ? 0.4f * sweep : 0.f);
	for (int32_t i = 0; i < 2; i++) {
		p.halfInc[i] = inc[i] >> 1;
		p.d[i] = depth(static_cast<float>(inc[i]), d);
	}
	p.pc = fallFor(tauFor(geo(a.tau, b.tau, m) * around(k[SWEEP_TIME], 4.f), sr * 0.25f));
	// TONE as each panel has it: the 808's balances its two heads, the 909's brightens its snappy
	const float tone = centred(k[TONE]);
	p.wave = waveShape(std::clamp(mix(a.shape, b.shape, m) + 0.3f * tone, 0.f, 1.f), 0.f);
	p.a2 = mix(a.a2, b.a2, m) * fastPow(6.f, tone * mix(1.f, 0.3f, m));
	p.even = mix(a.even, b.even, m);
	const float decay = k[DECAY];
	p.fall1 = fall4(mainCoef(geo(a.t1, b.t1, m), decay, sr));
	p.fall2 = fall4(mainCoef(geo(a.t2, b.t2, m), decay, sr));

	p.noise = 1.4f * mix(a.noise, b.noise, m) * amount(k[NOISE], 2.5f);
	p.noiseFall =
	    fall4((decay >= kHoldKnob) ? 1.f : decayFor(geo(a.noiseT60, b.noiseT60, m) * around(k[NOISE_DECAY], 4.f), sr));
	const float noiseTone = fastPow(3.f, centred(k[NOISE_TONE]) + mix(0.2f, 1.f, m) * tone);
	// CHARACTER: the Mutant Snare's snappy resonance. 0 is the stock high pass; up the knob the filter rings, and
	// its band pass comes in to sing at the cutoff
	const float res = k[CHARACTER];
	// The snappy's filters run at half the rate (its band sits well under that Nyquist), every other sample filled in
	p.noiseHp = highPass(geo(a.hp, b.hp, m) * noiseTone, 0.7f + 40.f * res * res * res, sr * 0.5f);
	{
		// Its band pass mixed in with the resonance: g times the high pass's gain
		const float g =
		    fastTan(3.14159265f * std::clamp(geo(a.hp, b.hp, m) * noiseTone, 10.f, 0.225f * sr) / (sr * 0.5f));
		p.noiseBand = fixed(1.5f * res * g, 27);
		// Two one poles: both machines fall away above 8 kHz
		const float k = onePole(geo(a.lp, b.lp, m) * noiseTone, sr * 0.5f);
		p.noiseLp = {fixed(k * k, 30), fixed(2.f * (1.f - k), 30), fixed(-(1.f - k) * (1.f - k), 30)};
	}
	p.noiseHold = static_cast<int32_t>(mix(a.noiseHold, b.noiseHold, m) * around(k[NOISE_DECAY], 4.f) * sr + 2.f) & ~3;
	const float gate = mix(a.gate, b.gate, m);
	p.gate = gate;
	p.gateNorm = 1.f / (1.f - gate);
	p.pulse = fixed(mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f), 27);
	p.pulseFall = fallFor(tauFor(0.0012f, sr));
}

void prepareClap(Voice& v, const Knobs& k, float m, float sr) {
	auto& p = v.p_.v.clap;
	const ClapEnd& a = kClap808;
	const ClapEnd& b = kClap909;
	const float pitch = v.p_.hz / kReferenceHz;
	const float tone = centred(k[TONE]);
	const float bp = geo(a.bp, b.bp, m) * pitch * fastPow(3.f, tone);
	const float q = geo(a.q, b.q, m) * around(k[CHARACTER], 4.f);
	p.bp = bandPass(bp, q, sr * 0.5f);
	p.tailBp =
	    bandPass(bp * geo(a.tailRatio, b.tailRatio, m) * fastPow(3.f, centred(k[NOISE_TONE])), q * 0.8f, sr * 0.5f);
	p.spacing = std::max<int32_t>(1, static_cast<int32_t>(geo(a.spacing, b.spacing, m) * around(k[SWEEP], 3.f) * sr));
	const float bursts = mix(a.bursts, b.bursts, m) + 4.f * centred(k[SWEEP_TIME]);
	p.bursts = std::clamp<int32_t>(static_cast<int32_t>(bursts + 0.5f), 1, 8);
	p.jitter = static_cast<int32_t>(k[SPREAD] * k[SPREAD] * 0.6f * static_cast<float>(p.spacing));
	p.burstFall = fall4(tauFor(geo(a.burstTau, b.burstTau, m) * std::max(0.3f, around(k[SWEEP], 2.f)), sr));
	p.burstLevel = amount(k[ATTACK], 2.5f);
	p.tail = mix(a.tail, b.tail, m) * amount(k[NOISE], 2.5f);
	p.tailFall = fall4(decayFor(geo(a.tailT60, b.tailT60, m) * around(k[NOISE_DECAY], 4.f), sr));
	p.ampFall = fall4(mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr));
	// The band pass's gain at its peak is 1 whatever its Q: louder at high Q to make up the narrower band
	p.level = std::sqrt(q / geo(a.q, b.q, m));
}

void prepareTom(Voice& v, const Knobs& k, float m, float sr) {
	auto& p = v.p_.v.tom;
	const TomEnd& a = kTom808;
	const TomEnd& b = kTom909;
	p.halfInc = v.p_.phaseIncrement >> 1;
	const float sweep = centred(k[SWEEP]);
	// The pitch moves every four samples, by what it averages over them
	const float pc = tauFor(geo(a.tau, b.tau, m) * around(k[SWEEP_TIME], 4.f), sr);
	const float d = mix(a.d, b.d, m) * ((sweep < 0.f) ? 1.f + sweep : 1.f + 3.f * sweep);
	p.d = depth(static_cast<float>(v.p_.phaseIncrement), d * (1.f + pc * (1.f + pc * (1.f + pc))) * 0.25f);
	p.pc = fallFor(pc * pc * pc * pc);
	const float tone = centred(k[TONE]);
	p.wave = waveShape(std::clamp(mix(a.shape, b.shape, m) + 0.55f * tone, 0.f, 1.f), 0.f);
	p.ampFall = fall4(mainCoef(
	    geo(a.t60, b.t60, m) * fastPow(165.f / std::max(v.p_.hz, 20.f), mix(a.track, b.track, m)), k[DECAY], sr));
	// SPREAD: the overtone, a second mode of the head (the 909's rings for its attack), louder up the knob and its
	// ratio widening past 64, ringing longer the louder it is
	const float spread = centred(k[SPREAD]);
	p.overtone = mix(a.over, b.over, m) * amount(k[SPREAD], 2.f) + 0.4f * std::max(0.f, spread);
	p.overtoneRatio = fixed(geo(a.overRatio, b.overRatio, m) * (1.f + 0.4f * std::max(0.f, spread)), 29);
	p.overtoneFall = fall4(decayFor(geo(a.overT60, b.overT60, m) * (1.f + 6.f * std::max(0.f, spread)), sr));
	// CHARACTER: a slow bend, down below 64 and up above it, a syndrum's sweep. 64 = none.
	const float bend = centred(k[CHARACTER]);
	p.bendSemis = 24.f * bend * std::abs(bend);
	p.bendPerChunk = static_cast<float>(kChunk) / (0.35f * sr);
	p.noise = 1.5f * mix(a.noise, b.noise, m) * amount(k[NOISE], 3.f);
	p.noiseFall = fall4(decayFor(geo(a.noiseT60, b.noiseT60, m) * around(k[NOISE_DECAY], 4.f), sr));
	p.noiseLp = fixed(onePole(geo(a.noiseHz, b.noiseHz, m) * fastPow(4.f, centred(k[NOISE_TONE])), sr), 31);
	p.pulse = fixed(mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f), 27);
	p.pulseFall = fallFor(tauFor(0.0008f, sr));
}

void prepareRim(Voice& v, const Knobs& k, float m, float sr) {
	auto& p = v.p_.v.rim;
	const float pitch = v.p_.hz / kReferenceHz;
	const float clave = k[CHARACTER];
	const float spread = around(k[SPREAD], 2.f);
	const float decay = around(k[DECAY], 4.f);
	const bool hold = k[DECAY] >= kHoldKnob;
	const float sweep = centred(k[SWEEP]);
	const float d = (sweep > 0.f) ? 2.f * sweep * sweep : 0.f;
#pragma GCC unroll 3
	for (int32_t i = 0; i < 3; i++) {
		// SPREAD moves the modes apart or together around the strongest
		const float middle = kRim808.hz[1];
		const float up = mix(mix(fastLog2(kRim808.hz[i] / middle), fastLog2(kRim909.hz[i] / middle), m),
		                     fastLog2(kClave.hz[i] / middle), clave);
		const float hz = middle * pow2(up * spread);
		float amp = mix(kRim808.amp[i], kRim909.amp[i], m);
		amp = mix(amp, kClave.amp[i], clave);
		const float t60 =
		    pow2(mix(mix(fastLog2(kRim808.t60[i]), fastLog2(kRim909.t60[i]), m), fastLog2(kClave.t60[i]), clave));
		const uint32_t inc = incFor(hz * pitch, sr);
		p.halfInc[i] = inc >> 1;
		p.d[i] = depth(static_cast<float>(inc), d);
		p.amp[i] = amp;
		p.fall[i] = fall4(hold ? 1.f : decayFor(t60 * decay, sr));
	}
	p.pc = fallFor(tauFor(0.002f * around(k[SWEEP_TIME], 4.f), sr * 0.25f));
	p.clipGain = mix(mix(kRim808.clip, kRim909.clip, m), kClave.clip, clave) * around(k[ATTACK], 3.f);
	p.hp =
	    fixed(onePole(geo(mix(kRim808.hp, kRim909.hp, m), kClave.hp, clave) * fastPow(4.f, centred(k[TONE])), sr), 31);
	p.noise = mix(mix(kRim808.noise, kRim909.noise, m), 0.f, clave) * amount(k[NOISE], 3.f);
	p.noiseFall = fall4(decayFor(0.02f * around(k[NOISE_DECAY], 4.f), sr));
	p.noiseHp = highPass(4000.f * fastPow(3.f, centred(k[NOISE_TONE])), 0.7f, sr * 0.5f);
	// The clave barely touches the clipper: brought up after it to sit with the rim
	v.p_.trim *= (1.f + 1.4f * clave) / std::max(0.3f, softClip(p.clipGain));
}

void prepareMetal(Voice& v, const Knobs& k, float m, float sr, bool cymbal) {
	auto& p = v.p_.v.metal;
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
	// The pitch moves every four samples, by what it averages over them
	const float pc = tauFor(0.004f * around(k[SWEEP_TIME], 4.f), sr);
	p.d = fixed((sweep > 0.f) ? 1.5f * sweep * sweep * (1.f + pc * (1.f + pc * (1.f + pc))) * 0.25f : 0.f, 29);
	p.pc = fallFor(pc * pc * pc * pc);
	const float ring = std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f);
	p.sums = (1.f - ring) * (1.f / 3.f);
	p.rings = ring * (2.f / 3.f);
	// Every level has the voice's trim in it, as before that a hat runs to fifty times full scale
	const float trim = v.p_.trim;
	p.untrim = 1.f / trim;
	v.p_.trim = 1.f;
	// The 808's swing VCA: four times the gain on the positive half as the negative, the 909's even
	p.swingPos = fixed(mix(1.6f, 1.f, m), 30);
	p.swingNeg = fixed(mix(0.1f, 1.f, m), 30);
	p.swinging = m < 1.f;
	p.grit = m * m;
	p.gritInc = incFor(kGritRate * pitch, sr);
	const float noise =
	    2.f * mix(a.noise, b.noise, m) * amount(k[NOISE], 2.f) + 1.2f * std::max(0.f, centred(k[NOISE]));
	p.noise = noise * (cymbal ? 1.f : trim);
	p.noiseLp = fixed(onePole(14000.f * fastPow(3.f, std::min(0.f, centred(k[NOISE_TONE]))), sr), 31);
	const float tone = fastPow(2.f, centred(k[TONE]));
	p.pulse = fixed(4.f * mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f) * (cymbal ? 1.f : trim), 27);
	p.pulseFall = fallFor(tauFor(0.0015f, sr));
	p.gate = mix(a.gate, b.gate, m);
	p.gateNorm = 1.f / (1.f - p.gate);
	p.lowHp = fixed(onePole(geo(a.lowHp, b.lowHp, m) * tone, sr), 31);
	if (!cymbal) {
		p.bp = bandPass(geo(a.bp, b.bp, m) * tone, geo(a.q, b.q, m), sr);
		p.hp = highPass(geo(a.hp, b.hp, m) * tone, kMetalQ, sr);
		p.ampFall = fall4(mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr, kHatRange));
		// NOISE DECAY: the noise against the metal, shorter or longer
		p.noiseFall = mainCoef(geo(a.t60, b.t60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr, kHatRange);
		p.low = 0.f;
		p.high = trim;
	}
	else {
		// TONE: the balance of the low band against the high, and both a little brighter
		const float balance = centred(k[TONE]);
		p.bp = bandPass(geo(a.bp, b.bp, m) * fastPow(1.5f, balance), geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
		p.hp = highPass(geo(a.hp, b.hp, m) * fastPow(1.5f, balance), kMetalQ, sr);
		p.low = mix(a.low, b.low, m) * fastPow(2.f, -balance) * trim;
		p.high = mix(a.high, b.high, m) * fastPow(2.f, balance) * trim;
		const float amp = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
		p.ampFall = fall4(amp);
		p.lowFall = mainCoef(geo(a.lowT60, b.lowT60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr);
		p.noiseFall = amp;
	}
}

void prepareBell(Voice& v, const Knobs& k, float m, float sr) {
	auto& p = v.p_.v.bell;
	const BellEnd& a = kBell808;
	const BellEnd& b = kBell909;
	const float pitch = v.p_.hz / kReferenceHz;
	const float spread = around(k[SPREAD], 2.f);
	const float hz1 = geo(a.hz1, b.hz1, m) * pitch;
	const float hz2 = hz1 * fastPow(geo(a.hz2, b.hz2, m) / geo(a.hz1, b.hz1, m), spread);
	const std::array<float, 2> hz{hz1, hz2};
	// The pitch moves every four samples, by what it averages over them
	const float sweep = centred(k[SWEEP]);
	const float pc = tauFor(0.01f * around(k[SWEEP_TIME], 4.f), sr);
	const float d = (sweep > 0.f) ? sweep * sweep * (1.f + pc * (1.f + pc * (1.f + pc))) * 0.25f : 0.f;
	p.pc = fallFor(pc * pc * pc * pc);
	for (int32_t i = 0; i < 2; i++) {
		p.inc[i] = std::max<uint32_t>(4096, incFor(hz[i], sr));
		p.d[i] = depth(static_cast<float>(p.inc[i]), d);
		p.perInc[i] = 0.5f / static_cast<float>(p.inc[i]);
	}
	p.shape = mix(a.shape, b.shape, m);
	p.ring = std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f);
	p.bp = bandPass(geo(a.bp, b.bp, m) * pitch * fastPow(2.f, centred(k[TONE])),
	                geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
	p.fast = mix(a.fast, b.fast, m) * amount(k[NOISE], 1.6f);
	p.fast = std::min(p.fast, 0.95f);
	p.fastFall = fall4(tauFor(geo(a.fastTau, b.fastTau, m) * around(k[NOISE_DECAY], 4.f), sr));
	p.slowFall = fall4(mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr));
	p.pulse = fixed(3.f * mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f), 27);
	p.pulseFall = fallFor(tauFor(0.001f, sr));
}

// Render --------------------------------------------------------------------------------------------------------------
// Each fills out[] with n samples, a whole number of groups of eight, envelopes applied, and returns the loudest of its
// envelopes (times their levels) as of the end, for when to end. Nearly all of it runs four samples at a time in
// floats, two fours together so that neither waits on the other's results, and may go on up to eight samples past n:
// every buffer has room. What's made at half the rate, and noise through one pole, runs a sample at a time in whole
// numbers.

constexpr int32_t kBits = 26; ///< Whole number samples are q26, +-32: plenty over full scale for a resonating filter
constexpr float kPerOne = 1.f / (1 << kBits);
constexpr int32_t kRoom = kChunk + 8;
constexpr int32_t kGroups = kRoom / 4;
constexpr int32_t kGoneLevel = 201;          ///< kGone, q26
constexpr uint32_t kMaxHalfInc = 966367641u; ///< 0.45 of the rate

using F4 = float32x4_t;
using U4 = uint32x4_t;
using Fall4 = Voice::Fall4;
using Incs = std::array<uint32_t, kGroups>; ///< Phase increments, one for each group of four
using Phases = std::array<uint32_t, kRoom>;
using Floats = std::array<float, kRoom>;

/// White noise, q31: a linear congruential generator, one multiply-add a sample (its top bits, all used here, are
/// plenty random for noise)
[[gnu::always_inline]] inline int32_t white(uint32_t& state) {
	state = state * 1664525u + 1013904223u;
	return static_cast<int32_t>(state);
}
/// A level (q27) at an envelope (q31), q26
[[gnu::always_inline]] inline int32_t levelOf(int32_t level, int32_t env) {
	return mul(level, env);
}
/// A one-pole low pass, a sample on. The coefficient is q31.
[[gnu::always_inline]] inline int32_t onePoleOn(int32_t state, int32_t coef, int32_t x) {
	return mla(state, coef, (x - state) << 1);
}
/// White noise, q28, through a one-pole low pass. Returns the filter's state.
[[gnu::noinline, gnu::hot]] int32_t darkNoise(int32_t* __restrict out, int32_t n, uint32_t& state, int32_t lp,
                                              int32_t coef) {
	uint32_t rng = state;
	for (const int32_t* end = out + n; out < end; out += 2) {
#pragma GCC unroll 2
		for (int32_t i = 0; i < 2; i++) {
			lp = onePoleOn(lp, coef, white(rng) >> 3);
			out[i] = lp;
		}
	}
	state = rng;
	return lp;
}

/// A band pass in place, and if it's kHigh a one-pole high pass after it (coef, q31, its state in lp). As a biquad in
/// the transposed direct form II: one step waits on the one before for one multiply. Each input's own is done a step
/// early, so that it never waits its turn: it reads one sample past the end.
template <bool kHigh = false>
[[gnu::noinline, gnu::hot]] void runBand(int32_t* x, int32_t n, std::array<int32_t, 2>& state, Direct c,
                                         int32_t coef = 0, int32_t* __restrict lp = nullptr, int32_t* out = nullptr) {
	auto [s1, s2] = state;
	int32_t low = kHigh ? *lp : 0;
	int32_t in = mul(c.in, *x);
	for (const int32_t* end = x + n; x < end; x++) {
		const int32_t y = (s1 + in) << 2;
		s1 = mla(s2, c.y1, y);
		s2 = mla(-in, c.y2, y);
		in = mul(c.in, x[1]);
		if constexpr (kHigh) {
			low = onePoleOn(low, coef, y);
			*out++ = y - low;
		}
		else {
			*x = y;
		}
	}
	state = {s1, s2};
	if constexpr (kHigh) {
		*lp = low;
	}
}
/// A high pass in place, and if it's kSwing the swing VCA before it: a gain for each half, q30. It reads two samples
/// past the end.
template <bool kSwing = false>
[[gnu::noinline, gnu::hot]] void runHigh(int32_t* __restrict x, int32_t n, std::array<int32_t, 2>& state, Direct c,
                                         int32_t pos = 0, int32_t neg = 0) {
	auto [s1, s2] = state;
	auto from = [&](int32_t a) __attribute__((always_inline)) { return kSwing ? mul(a, (a > 0) ? pos : neg) << 2 : a; };
	int32_t in = mul(c.in, from(x[0]));
	int32_t next = from(x[1]);
	for (const int32_t* end = x + n; x < end; x++) {
		const int32_t y = (s1 + in) << 2;
		s1 = mla(s2 - (in << 1), c.y1, y);
		s2 = mla(in, c.y2, y);
		in = mul(c.in, next);
		next = from(x[2]);
		*x = y;
	}
	state = {s1, s2};
}
/// A low pass that takes only its last two outputs, in place
void runLow(int32_t* __restrict x, int32_t n, std::array<int32_t, 2>& state, Direct c) {
	auto [s1, s2] = state;
	for (const int32_t* end = x + n; x < end; x++) {
		const int32_t y = mla(s1, c.in, *x) << 2;
		s1 = mla(s2, c.y1, y);
		s2 = mul(c.y2, y);
		*x = y;
	}
	state = {s1, s2};
}
/// A one-pole high pass in place. Returns its state.
[[gnu::noinline, gnu::hot]] int32_t runHigh1(int32_t* __restrict x, int32_t n, int32_t low, int32_t coef) {
	for (const int32_t* end = x + n; x < end; x += 2) {
#pragma GCC unroll 2
		for (int32_t i = 0; i < 2; i++) {
			low = onePoleOn(low, coef, x[i]);
			x[i] -= low;
		}
	}
	return low;
}

/// What a render function makes: floats, or whole numbers if that's what its last step makes
struct alignas(16) Samples {
	union {
		Floats part;
		std::array<int32_t, kRoom> whole;
	};
	bool isWhole = false;
	Samples() {}
	float& operator[](int32_t i) { return part[i]; }
};

[[gnu::always_inline]] inline F4 clamp4(F4 x, float lo, float hi) {
	return vminq_f32(vmaxq_f32(x, vdupq_n_f32(lo)), vdupq_n_f32(hi));
}
/// softClip() on two fours, x (27 + x^2) / (27 + 9 x^2) as x (1 / 9 + 8 / 3 / (3 + x^2)), to 16 bits
struct SoftClip {
	F4 most = four::held(vdupq_n_f32(3.f));
	F4 least = four::held(vdupq_n_f32(-3.f));
	F4 ninth = four::held(vdupq_n_f32(1.f / 9.f));
	F4 k = four::held(vdupq_n_f32(8.f / 3.f));
	[[gnu::always_inline]] void operator()(F4& a, F4& b) const {
		a = vminq_f32(vmaxq_f32(a, least), most);
		b = vminq_f32(vmaxq_f32(b, least), most);
		const F4 ra = four::over(vmlaq_f32(most, a, a));
		const F4 rb = four::over(vmlaq_f32(most, b, b));
		a = vmulq_f32(a, vmlaq_f32(ninth, ra, k));
		b = vmulq_f32(b, vmlaq_f32(ninth, rb, k));
	}
};
constexpr Voice::Wave kSine{1.f, kSin1, kSin3, kSin5};

/// Each group's phase increment, from half the note's and what the pitch envelopes add to that
[[gnu::always_inline]] inline uint32_t incAt(uint32_t half) {
	return std::min(half, kMaxHalfInc) << 1;
}
/// The phases after each sample, and on, at one increment throughout or, where they're given, one for each group
[[gnu::noinline, gnu::hot]] void run(Phases& __restrict out, int32_t n, uint32_t& phase, uint32_t inc,
                                     const Incs* __restrict incs) {
	static constexpr uint32x4_t kLanes{1, 2, 3, 4};
	if (incs == nullptr) {
		U4 a = vmlaq_n_u32(vdupq_n_u32(phase), kLanes, inc);
		U4 b = vaddq_u32(a, vdupq_n_u32(inc * 4));
		const U4 on = vdupq_n_u32(inc * 8);
		for (int32_t i = 0; i < n; i += 8) {
			vst1q_u32(&out[i], a);
			vst1q_u32(&out[i + 4], b);
			a = vaddq_u32(a, on);
			b = vaddq_u32(b, on);
		}
		phase += inc * static_cast<uint32_t>(n);
		return;
	}
	U4 at = vdupq_n_u32(phase);
	const uint32_t* from = incs->data();
	for (int32_t i = 0; i < n; i += 4) {
		at = vmlaq_u32(vdupq_lane_u32(vget_high_u32(at), 1), kLanes, vld1q_dup_u32(from++));
		vst1q_u32(&out[i], at);
	}
	phase = out[n - 1];
}

/// An envelope over two fours, and on
struct Fall {
	F4 a, b;
	float32x2_t on;
	/// From env, whose first sample here is after one more of its falls
	[[gnu::always_inline]] Fall(float env, const Fall4& fall) {
		a = vmulq_n_f32(vld1q_f32(fall.data()), env);
		b = vmulq_n_f32(a, fall[3]);
		on = vdup_n_f32(fall[3] * fall[3]);
	}
	[[gnu::always_inline]] void next() {
		a = vmulq_lane_f32(a, on, 0);
		b = vmulq_lane_f32(b, on, 0);
	}
};
/// Two at once
inline Fall4 times(const Fall4& a, const Fall4& b) {
	return {a[0] * b[0], a[1] * b[1], a[2] * b[2], a[3] * b[3]};
}
/// An envelope after n more samples (a whole number of eights)
inline float fallenBy(float env, const Fall4& fall, int32_t n) {
	const float fall8 = fall[3] * fall[3];
	for (; n > 0; n -= 8) {
		env *= fall8;
	}
	return env;
}

/// An oscillator of a wave made from a triangle, at a falling envelope: the first into out, any others added. Returns
/// the envelope after them.
template <bool kFirst>
[[gnu::noinline, gnu::hot]] float addWave(Floats& __restrict out, int32_t n, const Phases& __restrict phases,
                                          const Voice::Wave& w, float env, float level, const Fall4& fall) {
	const four::Sine tri;
	const F4 c1 = vdupq_n_f32(w.c1);
	const F4 c3 = vdupq_n_f32(w.c3);
	const float32x2_t c5 = vdup_n_f32(w.c5);
	Fall e(env * level, fall);
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = tri.triangle(vld1q_u32(&phases[i]));
		F4 b = tri.triangle(vld1q_u32(&phases[i + 4]));
		const F4 a2 = vmulq_f32(a, a);
		const F4 b2 = vmulq_f32(b, b);
		a = vmulq_f32(a, e.a);
		b = vmulq_f32(b, e.b);
		a = vmulq_f32(a, vmlaq_f32(c1, a2, vmlaq_lane_f32(c3, a2, c5, 0)));
		b = vmulq_f32(b, vmlaq_f32(c1, b2, vmlaq_lane_f32(c3, b2, c5, 0)));
		e.next();
		if constexpr (!kFirst) {
			a = vaddq_f32(a, vld1q_f32(&out[i]));
			b = vaddq_f32(b, vld1q_f32(&out[i + 4]));
		}
		vst1q_f32(&out[i], a);
		vst1q_f32(&out[i + 4], b);
	}
	return fallenBy(env, fall, n);
}

/// The same of a sine whose pitch has settled. After its first sixteen samples each eight are the last by twice the
/// cosine of how far eight move it, less the eight before.
template <bool kFirst>
[[gnu::noinline, gnu::hot]] float addSine(Floats& __restrict out, int32_t n, uint32_t& phase, uint32_t inc, float env,
                                          float level, const Fall4& fall) {
	alignas(16) Phases phases;
	const uint32_t start = phase;
	run(phases, 16, phase, inc, nullptr);
	phase = start + inc * static_cast<uint32_t>(n);
	const four::Sine sine;
	Fall e(env * level, fall);
	F4 a0 = vmulq_f32(sine(vld1q_u32(&phases[0])), e.a);
	F4 b0 = vmulq_f32(sine(vld1q_u32(&phases[4])), e.b);
	e.next();
	F4 a1 = vmulq_f32(sine(vld1q_u32(&phases[8])), e.a);
	F4 b1 = vmulq_f32(sine(vld1q_u32(&phases[12])), e.b);
	const float32x2_t half = vget_low_f32(sine(vdupq_n_u32(inc * 4)));
	const float32x2_t cosine = vmls_n_f32(vdup_n_f32(1.f), vmul_f32(half, half), 2.f);
	const float32x2_t twice = vmul_n_f32(vmul_f32(cosine, e.on), 2.f);
	const float32x2_t less = vmul_f32(e.on, e.on);
	for (int32_t i = 0; i < n; i += 8) {
		vst1q_f32(&out[i], kFirst ? a0 : vaddq_f32(vld1q_f32(&out[i]), a0));
		vst1q_f32(&out[i + 4], kFirst ? b0 : vaddq_f32(vld1q_f32(&out[i + 4]), b0));
		const F4 a2 = vmlsq_lane_f32(vmulq_lane_f32(a1, twice, 0), a0, less, 0);
		const F4 b2 = vmlsq_lane_f32(vmulq_lane_f32(b1, twice, 0), b0, less, 0);
		a0 = a1;
		b0 = b1;
		a1 = a2;
		b1 = b2;
	}
	return fallenBy(env, fall, n);
}
/// Whichever of those is due, incs being nullptr once its pitch has settled
template <bool kFirst>
float oscillate(Floats& __restrict out, int32_t n, uint32_t& phase, uint32_t inc, const Incs* incs,
                const Voice::Wave& w, float env, float level, const Fall4& fall) {
	if (incs == nullptr && w.c5 == kSin5 && n >= 24) {
		return addSine<kFirst>(out, n, phase, inc, env, level, fall);
	}
	alignas(16) Phases phases;
	run(phases, n, phase, inc, incs);
	return addWave<kFirst>(out, n, phases, w, env, level, fall);
}

/// Four samples from two made at half the rate, the ones between filled in along the line. half points at the one
/// before.
template <int32_t kPoint>
[[gnu::always_inline]] inline F4 filledIn(const int32_t* half) {
	const int32x2_t before = vld1_s32(half);
	const int32x2_t now = vld1_s32(half + 1);
	const int32x2x2_t z = vzip_s32(vhadd_s32(before, now), now);
	return vcvtq_n_f32_s32(vcombine_s32(z.val[0], z.val[1]), kPoint);
}

/// Adds whole numbers in
void addWhole(Samples& __restrict out, const std::array<int32_t, kRoom>& __restrict x, int32_t n) {
	for (int32_t i = 0; i < n; i += 8) {
		vst1q_f32(&out[i], vaddq_f32(vld1q_f32(&out[i]), vcvtq_n_f32_s32(vld1q_s32(&x[i]), kBits)));
		vst1q_f32(&out[i + 4], vaddq_f32(vld1q_f32(&out[i + 4]), vcvtq_n_f32_s32(vld1q_s32(&x[i + 4]), kBits)));
	}
}

[[gnu::noinline, gnu::hot]] float renderKick(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.kick;
	if (chunkStart) {
		if (mul(p.d1, s.pitchFast) + mul(p.d2, s.pitchSlow) <= static_cast<int32_t>(p.halfInc >> 20)) {
			s.pitchFast = s.pitchSlow = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel && levelOf(p.clickNoise, s.clickNoise) < kGoneLevel
		    && std::abs(s.lp[0]) < kGoneLevel) {
			s.click = s.clickNoise = 0;
		}
	}
	Incs incs;
	const int32_t groups = n >> 2;
	const bool sweeping = s.pitchFast != 0 || s.pitchSlow != 0;
	if (sweeping) {
		int32_t fast = s.pitchFast;
		int32_t slow = s.pitchSlow;
		for (int32_t g = 0; g < groups; g++) {
			incs[g] = incAt(p.halfInc + mul(p.d1, fast) + mul(p.d2, slow));
			if (s.toBurst > 0) {
				s.toBurst -= 4; // The 808's step holds
			}
			else {
				fast = fall(fast, p.c1);
			}
			slow = fall(slow, p.c2);
		}
		s.pitchFast = fast;
		s.pitchSlow = slow;
	}
	const uint32_t before = s.phase[0];
	alignas(16) Phases phases;
	run(phases, n, s.phase[0], incAt(p.halfInc), sweeping ? &incs : nullptr);

	const bool subbed = p.sub != 0.f;
	std::array<int32_t, kRoom> sub;
	if (subbed) {
		// The sub flips on every wrap of the main oscillator (0 below), every second or every fourth
		uint32_t last = before;
		uint32_t wraps = static_cast<uint32_t>(s.burst);
		int32_t lp = s.lp[1];
		for (int32_t i = 0; i < n; i++) {
			const uint32_t at = phases[i];
			wraps += static_cast<uint32_t>(at < last);
			last = at;
			const uint32_t bit = (p.subShift == 0) ? (at >> 31) : (wraps >> (p.subShift - 1)) & 1u;
			lp = onePoleOn(lp, p.subLp, bit ? -(1 << kBits) : (1 << kBits));
			sub[i] = lp;
		}
		s.burst = static_cast<int32_t>(wraps);
		s.lp[1] = lp;
	}

	// The amp: held, then falling
	alignas(16) Floats env;
	{
		const int32_t held = std::min(s.hold, n);
		std::fill(env.begin(), env.begin() + held, s.env[0]);
		s.hold -= held;
		if (held < n) {
			four::fillFall(&env[held], n - held, s.env[0] * p.ampFall[0], p.ampFall[0]);
			s.env[0] = env[n - 1];
		}
	}
	auto shape = [&]<bool kPlain>() {
		const four::Sine tri;
		const F4 c1 = vdupq_n_f32(p.wave.c1);
		const F4 c3 = vdupq_n_f32(p.wave.c3);
		const float32x2_t c5{p.wave.c5, p.even};
		const float gain = p.wave.gain;
		const float fold = p.fold;
		const float foldMix = p.foldMix;
		const float subLevel = p.sub;
		for (int32_t i = 0; i < n; i += 8) {
			F4 a = tri.triangle(vld1q_u32(&phases[i]));
			F4 b = tri.triangle(vld1q_u32(&phases[i + 4]));
			if constexpr (!kPlain) {
				a = clamp4(vmulq_n_f32(a, gain), -1.f, 1.f);
				b = clamp4(vmulq_n_f32(b, gain), -1.f, 1.f);
			}
			const F4 a2 = vmulq_f32(a, a);
			const F4 b2 = vmulq_f32(b, b);
			a = vmulq_f32(a, vmlaq_f32(c1, a2, vmlaq_lane_f32(c3, a2, c5, 0)));
			b = vmulq_f32(b, vmlaq_f32(c1, b2, vmlaq_lane_f32(c3, b2, c5, 0)));
			a = vmlaq_lane_f32(a, vmulq_f32(a, a), c5, 1);
			b = vmlaq_lane_f32(b, vmulq_f32(b, b), c5, 1);
			if constexpr (!kPlain) {
				// A wavefolder: the wave read round a triangle, rounded by a cubic
				auto folded = [&](F4 x) __attribute__((always_inline)) {
					const F4 f = tri.triangle(vreinterpretq_u32_s32(vcvtq_n_s32_f32(vmulq_n_f32(x, fold), 30)));
					const F4 r = vmulq_f32(f, vmlsq_n_f32(vdupq_n_f32(1.5f), vmulq_f32(f, f), 0.5f));
					return vmlaq_n_f32(x, vsubq_f32(r, x), foldMix);
				};
				if (foldMix != 0.f) {
					a = folded(a);
					b = folded(b);
				}
				if (subbed) {
					a = vmlaq_n_f32(a, vcvtq_n_f32_s32(vld1q_s32(&sub[i]), kBits), subLevel);
					b = vmlaq_n_f32(b, vcvtq_n_f32_s32(vld1q_s32(&sub[i + 4]), kBits), subLevel);
				}
			}
			vst1q_f32(&out[i], vmulq_f32(a, vld1q_f32(&env[i])));
			vst1q_f32(&out[i + 4], vmulq_f32(b, vld1q_f32(&env[i + 4])));
		}
	};
	if (p.wave.gain == 1.f && p.foldMix == 0.f && !subbed) {
		shape.template operator()<true>();
	}
	else {
		shape.template operator()<false>();
	}

	if (s.click != 0 || s.clickNoise != 0) {
		int32_t lp = s.lp[0];
		int32_t click = s.click;
		int32_t noiseEnv = s.clickNoise;
		const bool noisy = p.clickNoise != 0;
		for (int32_t i = 0; i < n; i++) {
			int32_t c = levelOf(p.pulse, click);
			click = fall(click, p.pulseFall);
			if (noisy) {
				c += mul(levelOf(p.clickNoise, noiseEnv), white(s.rng)) << 1;
				noiseEnv = fall(noiseEnv, p.clickNoiseFall);
			}
			lp = onePoleOn(lp, p.clickLp, c);
			sub[i] = lp;
		}
		s.lp[0] = lp;
		s.click = click;
		s.clickNoise = noiseEnv;
		addWhole(out, sub, n);
	}
	return std::max({s.env[0], static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne,
	                 static_cast<float>(levelOf(p.clickNoise, s.clickNoise)) * kPerOne});
}

[[gnu::noinline, gnu::hot]] float renderSnare(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.snare;
	if (chunkStart) {
		if (mul(p.d[0], s.pitchFast) <= static_cast<int32_t>(p.halfInc[0] >> 20)) {
			s.pitchFast = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel) {
			s.click = 0;
		}
		if (s.env[2] <= p.gate || s.env[2] * p.noise < kGone) {
			s.env[2] = 0.f; // Silent from the moment its VCA shuts
		}
		if (s.env[1] * p.a2 < kGone) {
			s.env[1] = 0.f;
		}
	}
	const bool noisy = s.env[2] != 0.f;
	const bool upper = s.env[1] != 0.f;
	const int32_t groups = n >> 2;
	// The heads, their pitch moving every four samples
	const bool sweeping = s.pitchFast != 0;
	int32_t pitch = s.pitchFast;
	for (int32_t j = 0; j < (upper ? 2 : 1); j++) {
		Incs incs;
		if (sweeping) {
			pitch = s.pitchFast;
			for (int32_t g = 0; g < groups; g++) {
				incs[g] = incAt(p.halfInc[j] + mul(p.d[j], pitch));
				pitch = fall(pitch, p.pc);
			}
		}
		s.env[j] = (j == 0 ? oscillate<true> : oscillate<false>)(out.part, n, s.phase[j], incAt(p.halfInc[j]),
		                                                         sweeping ? &incs : nullptr, p.wave, s.env[j],
		                                                         (j == 0) ? 1.f : p.a2, (j == 0) ? p.fall1 : p.fall2);
	}
	s.pitchFast = pitch;

	// The snappy, two samples of every four at half the rate, q24, after the last one before
	constexpr int32_t kNoiseBits = 24;
	std::array<int32_t, kRoom / 2 + 1> half;
	const int32_t halves = n / 2;
	const bool clicking = s.click != 0;
	std::array<int32_t, kRoom> stick;
	if (clicking) {
		// The stick, on the same noise in turn: two for the snappy, four for the stick
		int32_t click = s.click;
		for (int32_t i = 0; i < n; i++) {
			if ((i & 3) == 0 && noisy) {
				half[i / 2 + 1] = white(s.rng) >> (31 - kNoiseBits);
				half[i / 2 + 2] = white(s.rng) >> (31 - kNoiseBits);
			}
			const int32_t rough = fixed(0.6f, 31) + mul(white(s.rng), fixed(0.8f, 31));
			stick[i] = mul(levelOf(p.pulse, click), rough) << 1;
			click = fall(click, p.pulseFall);
		}
		s.click = click;
	}
	else if (noisy) {
		uint32_t rng = s.rng;
		for (int32_t j = 1; j <= halves; j++) {
			half[j] = white(rng) >> (31 - kNoiseBits);
		}
		s.rng = rng;
	}
	if (noisy) {
		half[0] = s.lp[0];
		{
			auto [s1, s2] = s.filter[0];
			const Direct c = p.noiseHp;
			const int32_t band = p.noiseBand;
			for (int32_t j = 1; j <= halves; j++) {
				const int32_t in = mul(c.in, half[j]);
				const int32_t more = mul(in, band) << 5;
				const int32_t y = (s1 + in + more) << 2;
				s1 = mla(s2 - (in << 1), c.y1, y);
				s2 = mla(in - more, c.y2, y);
				half[j] = y;
			}
			s.filter[0] = {s1, s2};
		}
		runLow(&half[1], halves, s.filter[1], p.noiseLp);
		s.lp[0] = half[halves];
	}

	// The snappy's envelope: held (the 909's), then falling, through the VCA's turn-on
	alignas(16) Floats env;
	if (noisy) {
		const int32_t held = std::min(s.toBurst, n);
		std::fill(env.begin(), env.begin() + held, s.env[2]);
		s.toBurst -= held;
		if (held < n) {
			four::fillFall(&env[held], n - held, s.env[2] * p.noiseFall[0], p.noiseFall[0]);
			s.env[2] = env[n - 1];
		}
	}
	const F4 none = four::held(vdupq_n_f32(0.f));
	const F4 gate = four::held(vdupq_n_f32(p.gate));
	const float32x2_t levels = four::held(float32x2_t{p.noise * p.gateNorm, p.even});
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = vld1q_f32(&out[i]);
		F4 b = vld1q_f32(&out[i + 4]);
		a = vmlaq_lane_f32(a, vmulq_f32(a, a), levels, 1);
		b = vmlaq_lane_f32(b, vmulq_f32(b, b), levels, 1);
		if (noisy) {
			const F4 ea = vmulq_lane_f32(vmaxq_f32(vsubq_f32(vld1q_f32(&env[i]), gate), none), levels, 0);
			const F4 eb = vmulq_lane_f32(vmaxq_f32(vsubq_f32(vld1q_f32(&env[i + 4]), gate), none), levels, 0);
			a = vmlaq_f32(a, filledIn<kNoiseBits>(&half[i / 2]), ea);
			b = vmlaq_f32(b, filledIn<kNoiseBits>(&half[i / 2 + 2]), eb);
		}
		vst1q_f32(&out[i], a);
		vst1q_f32(&out[i + 4], b);
	}
	if (clicking) {
		addWhole(out, stick, n);
	}

	return std::max({s.env[0], s.env[1] * p.a2, (s.env[2] > p.gate) ? s.env[2] * p.noise * (1.f / 1.4f) : 0.f,
	                 static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne});
}

[[gnu::noinline, gnu::hot]] float renderClap(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.clap;
	// env[0]: the burst, env[1]: the tail, env[2]: the whole clap. The noise's band passes run at half the rate (its
	// band sits far under that Nyquist), every other sample filled in along the line; the envelopes run at full rate.
	const bool striking = s.burst < p.bursts;
	if (chunkStart && !striking) {
		if (s.env[0] < 1e-4f) {
			s.env[0] = 0.f; // under the tail by then
		}
		if (s.env[1] < kGone) {
			s.env[1] = 0.f;
		}
	}
	const int32_t groups = n >> 2;
	int32_t tailFrom = (s.env[1] != 0.f) ? 0 : n / 2; ///< The tail's first sample at half the rate
	std::array<std::array<float, kGroups>, 2> envs;
	std::array<std::array<int32_t, kRoom / 2 + 1>, 2> half;
	if (striking) {
		for (int32_t g = 0; g < groups; g++) {
			if (s.burst < p.bursts) {
				s.toBurst -= 4;
				if (s.toBurst <= 0) {
					s.env[0] = 1.f;
					s.burst++;
					s.toBurst = p.spacing;
					if (p.jitter > 0) {
						s.toBurst += static_cast<int32_t>((s.jitter = s.jitter * 1664525u + 1013904223u) >> 16)
						                 % (2 * p.jitter + 1)
						             - p.jitter;
						s.toBurst = std::max<int32_t>(s.toBurst, 8);
					}
					if (s.burst == p.bursts) {
						tailFrom = std::min(tailFrom, g * 2);
						s.env[1] = 1.f;
					}
				}
			}
			envs[0][g] = s.env[0] * p.burstLevel;
			envs[1][g] = s.env[1] * p.tail;
			s.env[0] *= p.burstFall[3];
			s.env[1] *= p.tailFall[3];
		}
	}
	else {
		float e0 = s.env[0] * p.burstLevel;
		float e1 = s.env[1] * p.tail;
		for (int32_t g = 0; g < groups; g++) {
			envs[0][g] = e0;
			envs[1][g] = e1;
			e0 *= p.burstFall[3];
			e1 *= p.tailFall[3];
		}
		s.env[0] = fallenBy(s.env[0], p.burstFall, n);
		s.env[1] = fallenBy(s.env[1], p.tailFall, n);
	}
	envs[0][groups] = envs[1][groups] = 0.f;
	const bool bursting = striking || s.env[0] != 0.f;
	const uint32_t seed = s.rng;
	auto band = [&](int32_t j, std::array<int32_t, 2>& state, const Direct& c, int32_t from) {
		uint32_t rng = seed;
		int32_t* const x = &half[j][1];
		half[j][0] = s.lp[j];
		for (int32_t i = 0; i < n / 2; i++) {
			const int32_t noise = white(rng) >> (31 - kBits);
			x[i] = (i < from) ? 0 : noise;
		}
		s.rng = rng;
		runBand(x, n / 2, state, c);
		s.lp[j] = half[j][n / 2];
	};
	if (bursting) {
		band(0, s.filter[0], p.bp, 0);
	}
	else {
		half[0].fill(0);
	}
	band(1, s.filter[1], p.tailBp, tailFrom);

	if (!striking) {
		Fall tail(envs[1][0] * s.env[2] * p.level, times(p.tailFall, p.ampFall));
		Fall burst(envs[0][0] * s.env[2] * p.level, times(p.burstFall, p.ampFall));
		for (int32_t i = 0; i < n; i += 8) {
			F4 a = vmulq_f32(filledIn<kBits>(&half[1][i / 2]), tail.a);
			F4 b = vmulq_f32(filledIn<kBits>(&half[1][i / 2 + 2]), tail.b);
			tail.next();
			if (bursting) {
				a = vmlaq_f32(a, filledIn<kBits>(&half[0][i / 2]), burst.a);
				b = vmlaq_f32(b, filledIn<kBits>(&half[0][i / 2 + 2]), burst.b);
				burst.next();
			}
			vst1q_f32(&out[i], a);
			vst1q_f32(&out[i + 4], b);
		}
		s.env[2] = fallenBy(s.env[2], p.ampFall, n);
		return (s.burst < p.bursts) ? s.env[2] : s.env[2] * std::max(s.env[0] * p.burstLevel, s.env[1] * p.tail);
	}
	const F4 powers0 = vld1q_f32(p.burstFall.data());
	const F4 powers1 = vld1q_f32(p.tailFall.data());
	const F4 powers2 = vld1q_f32(p.ampFall.data());
	float amp = s.env[2] * p.level;
	for (int32_t i = 0; i < n; i += 4) {
		F4 x = vmulq_f32(filledIn<kBits>(&half[1][i / 2]), vmulq_n_f32(powers1, envs[1][i >> 2]));
		if (bursting) {
			x = vmlaq_f32(x, filledIn<kBits>(&half[0][i / 2]), vmulq_n_f32(powers0, envs[0][i >> 2]));
		}
		x = vmulq_f32(x, vmulq_n_f32(powers2, amp));
		amp *= p.ampFall[3];
		vst1q_f32(&out[i], x);
	}
	s.env[2] = fallenBy(s.env[2], p.ampFall, n);
	return (s.burst < p.bursts) ? s.env[2] : s.env[2] * std::max(s.env[0] * p.burstLevel, s.env[1] * p.tail);
}

[[gnu::noinline, gnu::hot]] float renderTom(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.tom;
	const bool bent = p.bendSemis != 0.f;
	constexpr int32_t kBendBits = 28;
	if (chunkStart) {
		if (mul(p.d, s.pitchFast) <= static_cast<int32_t>(p.halfInc >> 20)) {
			s.pitchFast = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel) {
			s.click = 0;
		}
		if (s.env[1] * p.noise < kGone) {
			s.env[1] = 0.f;
		}
		if (s.env[2] * p.overtone < kGone) {
			s.env[2] = 0.f;
		}
		if (bent) {
			// The bend eases along a quarter sine over its time, stepped in line across each whole chunk
			const float from = s.bend;
			const float to = std::min(1.f, from + p.bendPerChunk);
			s.bend = to;
			s.bendMul = fixed(fastExp2(p.bendSemis / 12.f * fastSin(1.5707963f * from)), kBendBits);
			s.bendStep =
			    (fixed(fastExp2(p.bendSemis / 12.f * fastSin(1.5707963f * to)), kBendBits) - s.bendMul) / (kChunk / 4);
			s.bendMul += (s.bendStep * 3) / 8; // what it averages over four samples
		}
	}
	const bool overtone = s.env[2] != 0.f;
	const bool noisy = s.env[1] != 0.f;
	const bool clicking = s.click != 0;
	const int32_t groups = n >> 2;
	const bool moving = s.pitchFast != 0 || bent;
	Incs incs;
	if (moving) {
		for (int32_t g = 0; g < groups; g++) {
			uint32_t inc = std::min(p.halfInc + mul(p.d, s.pitchFast), kMaxHalfInc);
			s.pitchFast = fall(s.pitchFast, p.pc);
			if (bent) {
				inc = static_cast<uint32_t>(
				          std::min(mul(static_cast<int32_t>(inc), s.bendMul), static_cast<int32_t>(kMaxHalfInc >> 4)))
				      << (32 - kBendBits);
				s.bendMul += s.bendStep;
			}
			incs[g] = incAt(inc);
		}
	}
	const uint32_t rest = incAt(p.halfInc);
	const Incs* const moves = moving ? &incs : nullptr;
	s.env[0] = oscillate<true>(out.part, n, s.phase[0], rest, moves, p.wave, s.env[0], 1.f, p.ampFall);
	if (overtone) {
		auto over = [&](uint32_t inc) {
			const int32_t eighth = mul(static_cast<int32_t>(inc >> 1), p.overtoneRatio);
			return incAt(static_cast<uint32_t>(std::min(eighth, static_cast<int32_t>(kMaxHalfInc >> 3))) << 3);
		};
		if (moving) {
			for (int32_t g = 0; g < groups; g++) {
				incs[g] = over(incs[g]);
			}
		}
		s.env[2] =
		    oscillate<false>(out.part, n, s.phase[1], over(rest), moves, kSine, s.env[2], p.overtone, p.overtoneFall);
	}

	if (noisy || clicking) {
		std::array<int32_t, kRoom> skin; // q28
		const uint32_t seed = s.rng;
		s.lp[0] = darkNoise(skin.data(), n, s.rng, s.lp[0], p.noiseLp);
		if (noisy) {
			Fall e(s.env[1] * p.noise, p.noiseFall);
			for (int32_t i = 0; i < n; i += 8) {
				const F4 a = vcvtq_n_f32_s32(vld1q_s32(&skin[i]), 28);
				const F4 b = vcvtq_n_f32_s32(vld1q_s32(&skin[i + 4]), 28);
				vst1q_f32(&out[i], vmlaq_f32(vld1q_f32(&out[i]), a, e.a));
				vst1q_f32(&out[i + 4], vmlaq_f32(vld1q_f32(&out[i + 4]), b, e.b));
				e.next();
			}
			s.env[1] = fallenBy(s.env[1], p.noiseFall, n);
		}
		if (clicking) {
			// The stick, on the same noise
			uint32_t rng = seed;
			int32_t stickLp = s.lp[1];
			int32_t click = s.click;
			for (int32_t i = 0; i < n; i++) {
				stickLp += ((white(rng) >> 2) - stickLp) >> 1; // q29
				skin[i] = mul(levelOf(p.pulse, click), (1 << 30) + (stickLp << 1)) << 1;
				click = fall(click, p.pulseFall);
			}
			s.lp[1] = stickLp;
			s.click = click;
			addWhole(out, skin, n);
		}
	}
	return std::max({s.env[0], s.env[1] * p.noise * (1.f / 1.5f), s.env[2] * p.overtone,
	                 static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne});
}

[[gnu::noinline, gnu::hot]] float renderRim(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.rim;
	if (chunkStart) {
		if (mul(p.d[1], s.pitchFast) <= static_cast<int32_t>(p.halfInc[1] >> 20)) {
			s.pitchFast = 0;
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
	const bool noisy = s.env[3] != 0.f;
	const int32_t groups = n >> 2;
	const int32_t modes = (s.env[2] != 0.f) ? 3 : 2;
	const bool sweeping = s.pitchFast != 0;
	int32_t pitch = s.pitchFast;
	for (int32_t j = 0; j < modes; j++) {
		Incs incs;
		if (sweeping) {
			pitch = s.pitchFast;
			for (int32_t g = 0; g < groups; g++) {
				incs[g] = incAt(p.halfInc[j] + mul(p.d[j], pitch));
				pitch = fall(pitch, p.pc);
			}
		}
		s.env[j] = (j == 0 ? oscillate<true> : oscillate<false>)(out.part, n, s.phase[j], incAt(p.halfInc[j]),
		                                                         sweeping ? &incs : nullptr, kSine, s.env[j], p.amp[j],
		                                                         p.fall[j]);
	}
	s.pitchFast = pitch;
	if (noisy) {
		// Its high passed noise at half the rate, every other sample filled in
		std::array<int32_t, kRoom / 2 + 1> half;
		half[0] = s.lp[1];
		for (int32_t j = 1; j <= n / 2; j++) {
			half[j] = white(s.rng) >> (31 - kBits);
		}
		runHigh(&half[1], n / 2, s.filter[0], p.noiseHp);
		s.lp[1] = half[n / 2];
		Fall e(s.env[3] * p.noise, p.noiseFall);
		for (int32_t i = 0; i < n; i += 8) {
			vst1q_f32(&out[i], vmlaq_f32(vld1q_f32(&out[i]), filledIn<kBits>(&half[i / 2]), e.a));
			vst1q_f32(&out[i + 4], vmlaq_f32(vld1q_f32(&out[i + 4]), filledIn<kBits>(&half[i / 2 + 2]), e.b));
			e.next();
		}
		s.env[3] = fallenBy(s.env[3], p.noiseFall, n);
	}
	// The 808's swing VCA clips the rim hard
	const SoftClip clip;
	const F4 gain = vdupq_n_f32(p.clipGain);
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = vmulq_f32(vld1q_f32(&out[i]), gain);
		F4 b = vmulq_f32(vld1q_f32(&out[i + 4]), gain);
		clip(a, b);
		vst1q_s32(&out.whole[i], vcvtq_n_s32_f32(a, kBits));
		vst1q_s32(&out.whole[i + 4], vcvtq_n_s32_f32(b, kBits));
	}
	// Then a high pass takes the thump out
	s.lp[0] = runHigh1(out.whole.data(), n, s.lp[0], p.hp);
	out.isWhole = true;
	return std::max({s.env[0] * p.amp[0], s.env[1] * p.amp[1], s.env[2] * p.amp[2], s.env[3] * p.noise});
}

/// A square's flips, one after another
struct Square {
	uint32_t at; ///< Through the half cycle, at sample k
	int32_t k;
	uint32_t inc, per;
	int32_t low; ///< -1 in its lower half
	/// On to its next flip. A sample past the end will do for any there.
	[[gnu::always_inline]] void next(int32_t n) {
		const int32_t whole = static_cast<int32_t>((static_cast<uint64_t>(0x80000000u - at) * per) >> 52);
		k += whole;
		if (k >= n) {
			k = n + 1;
			return;
		}
		at += static_cast<uint32_t>(whole) * inc;
		do {
			at += inc;
			k++;
		} while (static_cast<int32_t>(at) >= 0 && k <= n);
		at &= 0x7FFFFFFFu;
	}
};
/// 2^52 over each of four increments, a millionth under: how many whole steps fit in what's left of a half cycle, from
/// the top of one long multiply. Never over, one under once in a blue moon.
void overIncs(uint32_t* over, const uint32_t* incs) {
	const F4 inc = vcvtq_f32_u32(vld1q_u32(incs));
	F4 r = vrecpeq_f32(inc);
	r = vmulq_f32(r, vrecpsq_f32(inc, r));
	r = vmulq_f32(r, vrecpsq_f32(inc, r));
	vst1q_u32(over, vcvtq_u32_f32(vmulq_n_f32(r, 0x1p52f * (1.f - 0x1p-20f))));
}

/// The six squares, summed and ring modulated in pairs, -1 to 1, q28. They flip only every dozens of samples, so it's
/// the flips that are worked out, not the samples.
[[gnu::noinline, gnu::hot]] void metalSource(Voice::State& s, const Voice::MetalP& p,
                                             std::array<int32_t, kRoom + 1>& __restrict out, int32_t n) {
	alignas(16) std::array<uint32_t, 8> per;
	overIncs(per.data(), &p.inc[0]);
	const std::array<uint32_t, 4> last{p.inc[4], p.inc[5], p.inc[4], p.inc[5]};
	overIncs(&per[4], last.data());
	out.fill(0);
	const int32_t sum = fixed(p.sums, 28);
	const int32_t ring = fixed(p.rings, 28);
	int32_t from = 1 << 28;
	for (int32_t j = 0; j < 6; j += 2) {
		auto square = [&](int32_t i) __attribute__((always_inline)) {
			const uint32_t phase = s.phase[i];
			s.phase[i] = phase + p.inc[i] * static_cast<uint32_t>(n);
			return Square{phase & 0x7FFFFFFFu, 0, p.inc[i], per[i], static_cast<int32_t>(phase) >> 31};
		};
		Square a = square(j);
		Square b = square(j + 1);
		from += (a.low + b.low) * sum + (a.low ^ b.low) * ring;
		a.next(n);
		b.next(n);
		while (true) {
			Square& c = (a.k <= b.k) ? a : b;
			if (c.k > n) {
				break;
			}
			// Out of its lower half is up, and into two alike is
			const int32_t alike = a.low ^ b.low;
			out[c.k - 1] += ((c.low != 0) ? sum : -sum) + ((alike != 0) ? ring : -ring);
			c.low = ~c.low;
			c.next(n);
		}
	}
	out[0] += from;
}

template <bool kCymbal>
[[gnu::noinline, gnu::hot]] float renderMetal(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.metal;
	if (chunkStart) {
		if (mul(p.d, s.pitchFast) < (1 << 8)) {
			s.pitchFast = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel) {
			s.click = 0;
		}
		if (p.noise * s.noiseEnv < kGone) {
			s.noiseEnv = 0.f;
		}
		if (p.low * s.lowEnv < kGone) {
			s.lowEnv = 0.f;
		}
	}
	const bool open = s.env[0] > p.gate; ///< Its VCA, which shuts long before the noise or the low band is done
	if constexpr (!kCymbal) {
		if (!open) {
			s.click = 0;
		}
	}
	const bool ringing = kCymbal && s.lowEnv != 0.f;
	const bool noisy = s.noiseEnv != 0.f;
	const bool clicking = s.click != 0;
	const bool sounding = open || ringing; ///< Whether the squares are heard at all
	const bool gritty = sounding && p.grit != 0.f;
	std::array<int32_t, kRoom + 1> metal; ///< Its steps, then itself, q28
	std::array<int32_t, kRoom> held;
	if (!sounding) {
		metal.fill(0);
	}
	else if (s.pitchFast != 0) {
		// The drop, moving every four samples
		int32_t last = 0;
		for (int32_t i = 0; i < n; i++) {
			const int32_t f = ((i & 3) == 0) ? mul(p.d, s.pitchFast) : last; // q28
			if ((i & 3) == 0) {
				last = f;
				s.pitchFast = fall(s.pitchFast, p.pc);
			}
			int32_t sums = 0;
			int32_t rings = 0;
			int32_t before = 0;
			for (int32_t j = 0; j < 6; j++) {
				s.phase[j] += p.inc[j] + (static_cast<uint32_t>(mul(static_cast<int32_t>(p.inc[j]), f)) << 4);
				const int32_t low = static_cast<int32_t>(s.phase[j]) >> 31;
				sums += low;
				rings += ((j & 1) != 0) ? low ^ before : 0;
				before = low;
			}
			held[i] = (1 << 28) + sums * fixed(p.sums, 28) + rings * fixed(p.rings, 28);
		}
		int32_t was = 0;
		for (int32_t i = 0; i < n; i++) {
			metal[i] = held[i] - was;
			was = held[i];
		}
	}
	else {
		metalSource(s, p, metal, n);
	}
	{
		// The steps added up. The 909's samples hold theirs at 32 kHz (and are 6 bits, below).
		int32_t now = 0;
		if (gritty) {
			// Mixed in here, some of the source as it is with some of what the sample holds, in 31 steps either way
			const int32_t dry = fixed(1.f - p.grit, 31);
			const int32_t step = fixed(p.grit * (1.f / 31.f), 28);
			auto run = [&](auto mix) __attribute__((always_inline)) {
				uint32_t phase = s.jitter;
				int32_t hold = s.held;
				int32_t mixed = 0; // Put away the next time round, one along: storing a product at once waits for it
				for (int32_t i = 0; i < n; i++) {
					now += metal[i];
					hold = __builtin_add_overflow(phase, p.gritInc, &phase) ? now : hold;
					metal[i] = mixed;
					mixed = mix(now, (hold - (hold >> 5) + (1 << 22)) >> 23);
				}
				metal[n] = mixed;
				s.jitter = phase;
				s.held = hold;
			};
			if (dry == 0) {
				run([&](int32_t, int32_t steps) __attribute__((always_inline)) { return steps * step; });
			}
			else {
				run([&](int32_t now, int32_t steps)
				        __attribute__((always_inline)) { return (mul(now, dry) << 1) + steps * step; });
			}
		}
		else if (sounding) {
			for (int32_t i = 0; i < n; i += 4) {
#pragma GCC unroll 4
				for (int32_t j = i; j < i + 4; j++) {
					now += metal[j];
					metal[j] = now;
				}
			}
		}
	}

	const int32_t* const source = &metal[gritty ? 1 : 0];
	std::array<int32_t, kRoom> dark;
	const uint32_t seed = s.rng;
	if (noisy || clicking) {
		s.lp[0] = darkNoise(dark.data(), n, s.rng, s.lp[0], p.noiseLp);
	}
	// The VCA: past its turn-on the level falls away to nothing. The hat's goes before its filters, the cymbal's after.
	alignas(16) Floats amps;
	int32_t* const x = out.whole.data();
	out.isWhole = true;
	{
		Fall e(s.env[0], p.ampFall);
		s.env[0] = fallenBy(s.env[0], p.ampFall, n);
		// The cymbal's noise has no envelope of its own but its VCA's
		const Fall4 noiseFall = fall4(kCymbal ? 1.f : p.noiseFall);
		Fall noise(noisy ? (kCymbal ? p.noise : p.noise * s.noiseEnv) : 0.f, noiseFall);
		const F4 none = four::held(vdupq_n_f32(0.f));
		const F4 gate = four::held(vdupq_n_f32(p.gate));
		const float32x2_t level{p.high * p.gateNorm, p.gateNorm};
		const bool noisy = four::kept(s.noiseEnv != 0.f);
		for (int32_t i = 0; i < n; i += 8) {
			const F4 a = vmaxq_f32(vsubq_f32(e.a, gate), none);
			const F4 b = vmaxq_f32(vsubq_f32(e.b, gate), none);
			e.next();
			F4 xa = vcvtq_n_f32_s32(vld1q_s32(source + i), 28);
			F4 xb = vcvtq_n_f32_s32(vld1q_s32(source + i + 4), 28);
			if (kCymbal || clicking) {
				vst1q_f32(&amps[i], vmulq_lane_f32(a, level, kCymbal ? 0 : 1));
				vst1q_f32(&amps[i + 4], vmulq_lane_f32(b, level, kCymbal ? 0 : 1));
			}
			if constexpr (!kCymbal) {
				xa = vmulq_f32(xa, vmulq_lane_f32(a, level, 0));
				xb = vmulq_f32(xb, vmulq_lane_f32(b, level, 0));
			}
			if (noisy) {
				xa = vmlaq_f32(xa, vcvtq_n_f32_s32(vld1q_s32(&dark[i]), 28), noise.a);
				xb = vmlaq_f32(xb, vcvtq_n_f32_s32(vld1q_s32(&dark[i + 4]), 28), noise.b);
				noise.next();
			}
			vst1q_s32(&x[i], vcvtq_n_s32_f32(xa, kBits));
			vst1q_s32(&x[i + 4], vcvtq_n_s32_f32(xb, kBits));
		}
		if (noisy) {
			s.noiseEnv = fallenBy(s.noiseEnv, kCymbal ? p.ampFall : noiseFall, n);
		}
	}
	if (clicking) {
		// The stick, on the same noise
		uint32_t rng = seed;
		int32_t click = s.click;
		for (int32_t i = 0; i < n; i++) {
			dark[i] = mul(levelOf(p.pulse, click), white(rng)) << 1;
			click = fall(click, p.pulseFall);
		}
		s.click = click;
		for (int32_t i = 0; i < n; i += 4) {
			int32x4_t c = vld1q_s32(&dark[i]);
			if constexpr (!kCymbal) {
				c = vcvtq_s32_f32(vmulq_f32(vcvtq_f32_s32(c), vld1q_f32(&amps[i])));
			}
			vst1q_s32(&x[i], vaddq_s32(vld1q_s32(&x[i]), c));
		}
	}

	if constexpr (!kCymbal) {
		runBand(x, n, s.filter[0], p.bp);
		if (p.swinging) {
			runHigh<true>(x, n, s.filter[1], p.hp, p.swingPos, p.swingNeg);
		}
		else {
			runHigh(x, n, s.filter[1], p.hp);
		}
	}
	else {
		std::array<int32_t, kRoom> low;
		if (ringing) {
			// The low band, then its own high pass
			runBand<true>(x, n, s.filter[0], p.bp, p.lowHp, &s.low, low.data());
		}
		if (open) {
			runHigh(x, n, s.filter[1], p.hp);
		}
		if (open && p.swinging) {
			// The swing VCA's gain on either half, as one on the sample and one on its size
			const float pos = static_cast<float>(p.swingPos) * 0x1p-31f;
			const float neg = static_cast<float>(p.swingNeg) * 0x1p-31f;
			const float32x2_t swing{pos + neg, pos - neg};
			for (int32_t i = 0; i < n; i += 4) {
				const F4 hi = vmulq_f32(vcvtq_f32_s32(vld1q_s32(&x[i])), vld1q_f32(&amps[i]));
				vst1q_s32(&x[i], vcvtq_s32_f32(vmlaq_lane_f32(vmulq_lane_f32(hi, swing, 0), vabsq_f32(hi), swing, 1)));
			}
			// A DC blocker for what its lopsided gain leaves behind
			s.dc = runHigh1(x, n, s.dc, fixed(0.01f, 31));
		}
		if (!open || !p.swinging || ringing) {
			const Fall4 lowFall = fall4(p.lowFall);
			Fall e(ringing ? s.lowEnv * p.low / p.lowFall : 0.f, lowFall);
			for (int32_t i = 0; i < n; i += 8) {
				F4 a = vdupq_n_f32(0.f);
				F4 b = a;
				if (open) {
					a = vcvtq_n_f32_s32(vld1q_s32(&x[i]), kBits);
					b = vcvtq_n_f32_s32(vld1q_s32(&x[i + 4]), kBits);
					if (!p.swinging) {
						a = vmulq_f32(a, vld1q_f32(&amps[i]));
						b = vmulq_f32(b, vld1q_f32(&amps[i + 4]));
					}
				}
				if (ringing) {
					a = vmlaq_f32(a, vcvtq_n_f32_s32(vld1q_s32(&low[i]), kBits), e.a);
					b = vmlaq_f32(b, vcvtq_n_f32_s32(vld1q_s32(&low[i + 4]), kBits), e.b);
					e.next();
				}
				vst1q_f32(&out[i], a);
				vst1q_f32(&out[i + 4], b);
			}
			out.isWhole = false;
			if (ringing) {
				s.lowEnv = fallenBy(s.lowEnv, lowFall, n);
			}
		}
	}
	// The high band (with the noise in it) at its level, the low band at its, as they were before the trim
	const float sourceTrim = kCymbal ? 1.f : p.untrim;
	if (kCymbal && !open && s.lowEnv == 0.f) {
		return 0.f;
	}
	return std::max({(s.env[0] > p.gate) ? s.env[0] * p.high * p.untrim : 0.f, p.low * s.lowEnv * p.untrim,
	                 p.noise * s.noiseEnv * sourceTrim * (open ? 0.5f : 1.f), // alone, it's heard to its end
	                 static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne * sourceTrim * 0.25f});
}

/// The cowbell's two band limited squares, halved, q24: softened by the square of how near the closest edge is, within
/// a sample either side. By their flips again.
[[gnu::noinline, gnu::hot]] void bellSquares(Voice::State& s, const Voice::BellP& p, int32_t* __restrict out,
                                             int32_t n) {
	const std::array<uint32_t, 4> incs{p.inc[0], p.inc[1], p.inc[0], p.inc[1]};
	alignas(16) std::array<uint32_t, 4> per;
	overIncs(per.data(), incs.data());
	std::array<int32_t, kRoom + 4> step{}; ///< from the sample before the first
	constexpr int32_t kHalf = 1 << (kBits - 3);
	int32_t now = 0;
	for (int32_t j = 0; j < 2; j++) {
		const uint32_t phase = s.phase[j];
		s.phase[j] = phase + p.inc[j] * static_cast<uint32_t>(n);
		Square a{phase & 0x7FFFFFFFu, 0, p.inc[j], per[j], static_cast<int32_t>(phase) >> 31};
		int32_t to = (a.low != 0) ? kHalf : -kHalf; ///< Where it flips to next
		now -= to;
		for (a.next(n + 1); a.k <= n + 1; a.next(n + 1)) {
			// How far past the edge its first sample is, and short of it the last one before, of 2^15
			const auto past = static_cast<int32_t>((static_cast<uint64_t>(a.at) * per[j]) >> 37);
			const int32_t left = (1 << 15) - past;
			const int32_t before = (to >> 23) * ((past * past) >> (30 - (kBits - 3)));
			const int32_t after = (to >> 23) * ((left * left) >> (30 - (kBits - 3)));
			step[a.k - 1] += before;
			step[a.k] += 2 * to - before - after;
			step[a.k + 1] += after;
			to = -to;
		}
	}
	now += step[0];
	for (int32_t i = 0; i < n; i += 4) {
#pragma GCC unroll 4
		for (int32_t j = i; j < i + 4; j++) {
			now += step[j + 1];
			out[j] = now;
		}
	}
}
/// The same while they sweep, or rounded towards triangles and ring modulated
[[gnu::noinline]] void bellWaves(Voice::State& s, const Voice::BellP& p, int32_t* __restrict out, int32_t n) {
	const bool sweeping = s.pitchFast != 0;
	int32_t pitch = s.pitchFast;
	std::array<Phases, 2> phases;
	for (int32_t j = 0; j < 2; j++) {
		Incs incs;
		if (sweeping) {
			pitch = s.pitchFast;
			for (int32_t g = 0; g < (n >> 2); g++) {
				incs[g] = p.inc[j] + (static_cast<uint32_t>(mul(p.d[j], pitch)) << 1);
				pitch = fall(pitch, p.pc);
			}
		}
		run(phases[j], n, s.phase[j], p.inc[j], sweeping ? &incs : nullptr);
	}
	s.pitchFast = pitch;
	const four::Sine tri;
	const F4 none = four::held(vdupq_n_f32(0.f));
	const U4 top = four::held(vdupq_n_u32(1u << 31));
	// How near the closest edge is: 1 at it, 0 a sample away
	const float32x2_t per = four::held(float32x2_t{p.perInc[0] * 0x1p31f, p.perInc[1] * 0x1p31f});
	const float32x2_t blend = four::held(float32x2_t{p.shape, p.ring});
	auto square = [&]<int32_t kLane>(U4 phase) __attribute__((always_inline)) {
		const F4 away = vabsq_f32(vcvtq_n_f32_s32(vreinterpretq_s32_u32(vshlq_n_u32(phase, 1)), 31));
		const F4 near = vmaxq_f32(vmlsq_lane_f32(tri.one, away, per, kLane), none);
		const F4 x = vbslq_f32(top, vreinterpretq_f32_u32(phase), vmlsq_f32(tri.one, near, near));
		return vmlaq_lane_f32(x, vsubq_f32(tri.triangle(phase), x), blend, 0);
	};
	for (int32_t i = 0; i < n; i += 4) {
		const F4 a = square.template operator()<0>(vld1q_u32(&phases[0][i]));
		const F4 b = square.template operator()<1>(vld1q_u32(&phases[1][i]));
		F4 x = vmulq_n_f32(vaddq_f32(a, b), 0.5f);
		x = vmlaq_lane_f32(x, vsubq_f32(vmulq_f32(a, b), x), blend, 1);
		vst1q_s32(&out[i], vcvtq_n_s32_f32(x, kBits - 2));
	}
}

[[gnu::noinline, gnu::hot]] float renderBell(Voice& v, Samples& __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.bell;
	if (chunkStart) {
		if (mul(p.d[0], s.pitchFast) <= static_cast<int32_t>(p.inc[0] >> 21)) {
			s.pitchFast = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel) {
			s.click = 0;
		}
	}
	// Two bits down: near the top of its range the filter rings past +-32
	int32_t* const x = out.whole.data();
	out.isWhole = false;
	if (s.pitchFast == 0 && p.shape == 0.f && p.ring == 0.f && std::max(p.inc[0], p.inc[1]) < (1u << 30)) {
		bellSquares(s, p, x, n);
	}
	else {
		bellWaves(s, p, x, n);
	}
	if (s.click != 0) {
		int32_t click = s.click;
		for (int32_t i = 0; i < n; i++) {
			x[i] += mul(levelOf(p.pulse, click), white(s.rng)) >> 1;
			click = fall(click, p.pulseFall);
		}
		s.click = click;
	}
	runBand(x, n, s.filter[0], p.bp);

	Fall slow(s.env[0] * (1.f - p.fast) / p.slowFall[0], p.slowFall);
	const bool striking = s.env[1] * p.fast > 1e-6f;
	Fall fast(s.env[1] * p.fast / p.fastFall[0], p.fastFall);
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = slow.a;
		F4 b = slow.b;
		slow.next();
		if (striking) {
			a = vaddq_f32(a, fast.a);
			b = vaddq_f32(b, fast.b);
			fast.next();
		}
		vst1q_f32(&out[i], vmulq_f32(vcvtq_n_f32_s32(vld1q_s32(&x[i]), kBits - 2), a));
		vst1q_f32(&out[i + 4], vmulq_f32(vcvtq_n_f32_s32(vld1q_s32(&x[i + 4]), kBits - 2), b));
	}
	s.env[0] = fallenBy(s.env[0], p.slowFall, n);
	s.env[1] = fallenBy(s.env[1], p.fastFall, n);
	return std::max(p.fast * s.env[1] + (1.f - p.fast) * s.env[0],
	                static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne * (1.f / 3.f));
}

/// Punch: a soft clipper driven up to three times over at the start, easing back to clean, made up so a full scale peak
/// stays full scale. It moves in steps of four samples, which its slow ease can't hear. In place, at the voice's trim,
/// returning its envelope as of the end.
float punch(Samples& __restrict buf, int32_t n, float env, float coef4, float trim) {
	const SoftClip clip;
	for (int32_t i = 0; i < n; i += 8) {
		// Its drive over two groups, and one over what that makes of full scale: d (27 + d^2) / (27 + 9 d^2) turned
		// over
		const float32x2_t envs{env, env * coef4};
		const float32x2_t drive = vmla_n_f32(vdup_n_f32(1.f), envs, 2.f);
		const float32x2_t d2 = vmul_f32(drive, drive);
		const float32x2_t under = vmul_f32(drive, vmla_f32(vdup_n_f32(27.f), d2, vdup_n_f32(1.f)));
		float32x2_t made = vrecpe_f32(under);
		made = vmul_f32(made, vrecps_f32(under, made));
		made = vmul_f32(made, vrecps_f32(under, made));
		made = vmul_n_f32(vmul_f32(made, vmla_n_f32(vdup_n_f32(27.f), d2, 9.f)), 1.f / trim);
		const float32x2_t in = vmul_n_f32(drive, trim);
		F4 a = vmulq_lane_f32(vld1q_f32(&buf[i]), in, 0);
		F4 b = vmulq_lane_f32(vld1q_f32(&buf[i + 4]), in, 1);
		clip(a, b);
		vst1q_f32(&buf[i], vmulq_lane_f32(a, made, 0));
		vst1q_f32(&buf[i + 4], vmulq_lane_f32(b, made, 1));
		env *= coef4 * coef4;
	}
	return env;
}

/// Whole numbers to floats, in place
void toFloats(Samples& x, int32_t n) {
	for (int32_t i = 0; x.isWhole && i < n; i += 4) {
		vst1q_f32(&x[i], vcvtq_n_f32_s32(vld1q_s32(&x.whole[i]), kBits));
	}
	x.isWhole = false;
}

/// The level trim, and the drive after the envelopes, so the tail cleans up as it dies away, into q31 (1 = full scale,
/// where it clips)
template <bool kDriven, bool kWhole>
[[gnu::noinline, gnu::hot]] void finish(const Samples& __restrict in, int32_t* __restrict out, int32_t n, float gain) {
	const SoftClip clip;
	const float32x2_t g = vdup_n_f32(kWhole ? gain * kPerOne : gain);
	auto at = [&](int32_t i) __attribute__((always_inline)) {
		return vmulq_lane_f32(kWhole ? vcvtq_f32_s32(vld1q_s32(&in.whole[i])) : vld1q_f32(&in.part[i]), g, 0);
	};
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = at(i);
		F4 b = at(i + 4);
		if constexpr (kDriven) {
			clip(a, b);
		}
		vst1q_s32(out + i, vcvtq_n_s32_f32(a, 31));
		vst1q_s32(out + i + 4, vcvtq_n_s32_f32(b, 31));
	}
}

} // namespace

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

/// A voice's filters
[[gnu::noinline]] static std::array<FilterStates, 2> filtersOf(const Voice::Prepared& p) {
	switch (p.kind) {
	case Kind::SNARE: {
		// The noise's high pass with its band pass mixed in, and its two one poles: the first's state adds to the
		// second's
		const auto& f = p.v.snare;
		FilterStates poles;
		poles.a = poles.b = static_cast<float>(f.noiseLp.y1) * 0x1p-31f;
		poles.a *= 1.f - poles.a;
		poles.c = 0.f;
		poles.d = -poles.b * poles.b;
		const float g = std::sqrt(steadyOf(f.noiseHp) * 0.25f / static_cast<float>(f.noiseHp.in));
		return {FilterStates(f.noiseHp, static_cast<float>(f.noiseBand) * 0x1p-27f / g, 1.f), poles};
	}
	case Kind::CLAP:
		return {FilterStates(p.v.clap.bp, 1.f, 0.f), FilterStates(p.v.clap.tailBp, 1.f, 0.f)};
	case Kind::RIM:
		return {FilterStates(p.v.rim.noiseHp, 0.f, 1.f), {}};
	case Kind::HAT:
	case Kind::CYMBAL:
		return {FilterStates(p.v.metal.bp, 1.f, 0.f), FilterStates(p.v.metal.hp, 0.f, 1.f)};
	case Kind::COWBELL:
		return {FilterStates(p.v.bell.bp, 1.f, 0.f), {}};
	default:
		return {};
	}
}

void Voice::prepare(Kind kind, uint32_t phaseIncrement, float sampleRate) {
	const Knobs& k = settings_.knob;
	const auto& f = s_.filter;
	const bool running = prepared_ && kind == p_.kind && (f[0][0] | f[0][1] | f[1][0] | f[1][1]) != 0;
	const std::array<FilterStates, 2> before = running ? filtersOf(p_) : std::array<FilterStates, 2>{};
	p_.phaseIncrement = phaseIncrement;
	p_.sampleRate = sampleRate;
	p_.kind = kind;
	prepared_ = true;
	moved_ = false;
	p_.hz = static_cast<float>(phaseIncrement) * (1.f / 4294967296.f) * sampleRate;
	p_.driven = k[DRIVE] > 0.f;
	p_.punch = settings_.punch;
	p_.driveGain = fastPow(10.f, 0.75f * k[DRIVE] * k[DRIVE]);
	p_.trim = trimFor(kind, k[MORPH]);
	p_.punchCoef4 = decayFor(0.18f, sampleRate * 0.25f);
	p_.crushing = settings_.crush > 0.f;
	if (p_.crushing) {
		// Down to a sixth of the rate and 5 bits at the top, the 909's cymbal ROMs and worse
		const float c = settings_.crush;
		const float every = 1.f + 5.f * c * c; // samples per held value
		// At the full rate the phase steps a whole turn less one, so it wraps on every sample
		p_.crushInc = (every < 1.001f) ? 0xFFFFFFFFu : static_cast<uint32_t>(4294967296.f / every);
		p_.crushStep = fastExp2(-(15.f - 10.f * c));
		p_.crushInvStep = 1.f / p_.crushStep;
	}
	const float m = k[MORPH];
	switch (kind) {
	case Kind::KICK:
		prepareKick(*this, k, m, sampleRate);
		break;
	case Kind::SNARE:
		prepareSnare(*this, k, m, sampleRate);
		break;
	case Kind::CLAP:
		prepareClap(*this, k, m, sampleRate);
		break;
	case Kind::TOM:
		prepareTom(*this, k, m, sampleRate);
		break;
	case Kind::RIM:
		prepareRim(*this, k, m, sampleRate);
		break;
	case Kind::HAT:
		prepareMetal(*this, k, m, sampleRate, false);
		break;
	case Kind::CYMBAL:
		prepareMetal(*this, k, m, sampleRate, true);
		break;
	case Kind::COWBELL:
		prepareBell(*this, k, m, sampleRate);
		break;
	case Kind::NUM_KINDS:
		break;
	}
	if (running) {
		const std::array<FilterStates, 2> after = filtersOf(p_);
		carry(s_.filter[0], before[0], after[0]);
		carry(s_.filter[1], before[1], after[1]);
	}
}

void Voice::start(Kind kind, uint32_t phaseIncrement, float sampleRate) {
	kind_ = kind;
	const uint32_t seed = s_.rng;
	s_ = State{};
	s_.rng = (seed != 0) ? seed : 0x2545F491u;
	s_.jitter = 0x9E3779B9u;
	s_.pitchFast = s_.pitchSlow = kOne;
	s_.env[0] = s_.env[1] = s_.env[2] = s_.env[3] = 1.f;
	s_.click = s_.clickNoise = kOne;
	s_.punchEnv = 1.f;
	s_.crushPhase = 0xFFFFFFFFu; // so the crush takes its first sample at once
	s_.toBurst = 1;
	if (kind == Kind::HAT || kind == Kind::CYMBAL) {
		s_.noiseEnv = s_.lowEnv = 1.f;
	}
	if (kind == Kind::CLAP) {
		s_.env[0] = s_.env[1] = 0.f; // The bursts and tail start when they're struck
	}
	if (!preparedFor(kind, phaseIncrement, sampleRate)) {
		prepare(kind, phaseIncrement, sampleRate);
	}
	if (kind == Kind::KICK) {
		s_.hold = p_.v.kick.holdSamples;
		s_.toBurst = p_.v.kick.stepHold;
	}
	else if (kind == Kind::SNARE) {
		s_.toBurst = p_.v.snare.noiseHold;
	}
	at_ = 0;
	level_ = 1.f;
	ending_ = false;
	finished_ = false;
}

void Voice::make(Kind kind, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples) {
	if (pendingTrigger_ || kind != kind_) {
		const bool trigger = pendingTrigger_;
		pendingTrigger_ = false;
		if (!trigger && kind_ == Kind::NUM_KINDS) {
			std::fill(out, out + numSamples, 0);
			return;
		}
		start(kind, phaseIncrement, sampleRate);
	}
	if (finished_) {
		std::fill(out, out + numSamples, 0);
		return;
	}
	if (!preparedFor(kind, phaseIncrement, sampleRate)) {
		prepare(kind, phaseIncrement, sampleRate);
	}
	// The voice runs in groups of four samples counted from the note's start, so its envelopes can step and its
	// oscillators run four at a time. A chunk starts with each call, so a block is one chunk and not the end of one and
	// the start of the next, unless a bend or the fade at the end is part way through its own. The snare's stick draws
	// on its snappy's noise for a whole number of chunks from the start, so each hit has the same noise.
	if (!ending_ && s_.bendStep == 0 && (kind_ != Kind::SNARE || s_.click == 0)) {
		at_ = 0;
	}
	Samples buf;
	while (numSamples > 0) {
		const int32_t offset = at_;
		const int32_t n = std::min(numSamples, kChunk - offset);
		const bool chunkStart = offset == 0;
		if (chunkStart && level_ < kEndLevel) {
			ending_ = true;
		}

		float level = 0.f;
		buf.isWhole = false;
		switch (kind_) {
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
			level = renderMetal<false>(*this, buf, n, chunkStart);
			break;
		case Kind::CYMBAL:
			level = renderMetal<true>(*this, buf, n, chunkStart);
			break;
		case Kind::COWBELL:
			level = renderBell(*this, buf, n, chunkStart);
			break;
		default:
			buf.part.fill(0.f);
			break;
		}

		const bool punching = p_.punch && s_.punchEnv > 1e-3f;
		if (p_.crushing || ending_ || punching) {
			toFloats(buf, n);
		}
		if (p_.crushing) {
			// Held for a number of samples, and its bits cut
			four::crush(buf.part.data(), n, p_.crushInvStep, p_.crushStep, s_.crushPhase, p_.crushInc, s_.crushHeld);
		}
		if (ending_) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] *= static_cast<float>(kChunk - offset - i) * (1.f / kChunk);
			}
		}
		// Punch eases off to nothing in about a fifth of a second, then costs nothing
		s_.punchEnv = punching ? punch(buf, n, s_.punchEnv, p_.punchCoef4, p_.trim) : 0.f;
		(p_.driven ? (buf.isWhole ? finish<true, true> : finish<true, false>)
		           : (buf.isWhole ? finish<false, true> : finish<false, false>))(
		    buf, out, n, p_.driven ? p_.trim * p_.driveGain : p_.trim);
		at_ = (at_ + n) % kChunk;
		out += n;
		numSamples -= n;

		if (!ending_) {
			level_ = level;
		}
		else if (at_ != 0) {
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
