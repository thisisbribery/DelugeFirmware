/*
 * TRIBE. See tribe.h for what it is.
 *
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/tribe.h"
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
/// a^b for a > 0. This and the ones below that use it are only for prepare(), dozens of times: copies of them were 20
/// KB of fast RAM.
[[gnu::noinline]] float fastPow(float a, float b) {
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
[[gnu::noinline]] float around(float knob, float range) {
	return fastPow(range, centred(knob));
}
/// Morph a time or frequency (in log) and a level (in line)
[[gnu::noinline]] float geo(float a, float b, float m) {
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
using SvfCoefs = Voice::SvfCoefs;

inline SvfCoefs svfCoefs(float hz, float q, float sr) {
	return whole::svfCoefsFrom(fastTan(3.14159265f * std::clamp(hz, 10.f, 0.45f * sr) / sr), 1.f / q);
}

/// Soft clip with unity slope at zero, reaching +-1 at +-3 and flat beyond (the Cyc engines' drive curve)
inline float softClip(float x) {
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
inline float mainCoef(float machine, float knob, float sr, float range = 6.f) {
	return (knob >= kHoldKnob) ? 1.f : decayFor(machine * around(knob, range), sr);
}
/// A coefficient's powers, one to four samples of it
inline Voice::Fall4 fall4(float c) {
	return {c, c * c, c * c * c, c * c * c * c};
}
/// A pitch envelope's depth as half a phase increment at its top
inline int32_t depth(float inc, float d) {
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
	p.noiseHp = svfCoefs(geo(a.hp, b.hp, m) * noiseTone, 0.7f + 40.f * res * res * res, sr * 0.5f);
	p.resBp = fixed(1.5f * res, 29);
	p.noiseLp = fixed(onePole(geo(a.lp, b.lp, m) * noiseTone, sr * 0.5f), 31);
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
	p.bp = svfCoefs(bp, q, sr * 0.5f);
	p.tailBp =
	    svfCoefs(bp * geo(a.tailRatio, b.tailRatio, m) * fastPow(3.f, centred(k[NOISE_TONE])), q * 0.8f, sr * 0.5f);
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
	for (int32_t i = 0; i < 3; i++) {
		float hz = geo(kRim808.hz[i], kRim909.hz[i], m);
		float amp = mix(kRim808.amp[i], kRim909.amp[i], m);
		float t60 = geo(kRim808.t60[i], kRim909.t60[i], m);
		hz = geo(hz, kClave.hz[i], clave);
		amp = mix(amp, kClave.amp[i], clave);
		t60 = geo(t60, kClave.t60[i], clave);
		// SPREAD moves the modes apart or together around the strongest
		hz = kRim808.hz[1] * fastPow(hz / kRim808.hz[1], spread);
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
	p.noiseHp = svfCoefs(4000.f * fastPow(3.f, centred(k[NOISE_TONE])), 0.7f, sr * 0.5f);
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
	p.noise = fixed(noise * (cymbal ? 1.f : trim), 27);
	p.noiseLp = fixed(onePole(14000.f * fastPow(3.f, std::min(0.f, centred(k[NOISE_TONE]))), sr), 31);
	const float tone = fastPow(2.f, centred(k[TONE]));
	p.pulse = fixed(4.f * mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f) * (cymbal ? 1.f : trim), 27);
	p.pulseFall = fallFor(tauFor(0.0015f, sr));
	p.gate = mix(a.gate, b.gate, m);
	p.gateNorm = 1.f / (1.f - p.gate);
	p.lowHp = fixed(onePole(geo(a.lowHp, b.lowHp, m) * tone, sr), 31);
	if (!cymbal) {
		p.bp = svfCoefs(geo(a.bp, b.bp, m) * tone, geo(a.q, b.q, m), sr);
		p.hp = svfCoefs(geo(a.hp, b.hp, m) * tone, 0.7f, sr);
		p.ampFall = fall4(mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr, kHatRange));
		// NOISE DECAY: the noise against the metal, shorter or longer
		p.noiseFall = fallFor(mainCoef(geo(a.t60, b.t60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr, kHatRange));
		p.lowFall = 0;
		p.low = 0;
		p.high = trim;
	}
	else {
		// TONE: the balance of the low band against the high, and both a little brighter
		const float balance = centred(k[TONE]);
		p.bp = svfCoefs(geo(a.bp, b.bp, m) * fastPow(1.5f, balance), geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
		p.hp = svfCoefs(geo(a.hp, b.hp, m) * fastPow(1.5f, balance), 0.7f, sr);
		p.low = fixed(mix(a.low, b.low, m) * fastPow(2.f, -balance) * trim, 27);
		p.high = mix(a.high, b.high, m) * fastPow(2.f, balance) * trim;
		const float amp = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
		p.ampFall = fall4(amp);
		p.lowFall = fallFor(mainCoef(geo(a.lowT60, b.lowT60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr));
		p.noiseFall = fallFor(amp);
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
	p.shape = fixed(mix(a.shape, b.shape, m), 31);
	p.ring = fixed(std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f), 31);
	p.bp = svfCoefs(geo(a.bp, b.bp, m) * pitch * fastPow(2.f, centred(k[TONE])),
	                geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
	p.fast = mix(a.fast, b.fast, m) * amount(k[NOISE], 1.6f);
	p.fast = std::min(p.fast, 0.95f);
	p.fastFall = fall4(tauFor(geo(a.fastTau, b.fastTau, m) * around(k[NOISE_DECAY], 4.f), sr));
	p.slowFall = fall4(mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr));
	p.pulse = fixed(3.f * mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f), 27);
	p.pulseFall = fallFor(tauFor(0.001f, sr));
}

// Render --------------------------------------------------------------------------------------------------------------
// Each fills out[] with n samples, a whole number of groups of four, envelopes applied, and returns the loudest of its
// envelopes (times their levels) as of the end, for when to end. What doesn't feed back on itself runs four samples at
// a time in floats, two fours together so that neither waits on the other's results, and may go on up to four samples
// past n: every buffer has room. Filters and noise run a sample at a time in whole numbers.

constexpr int32_t kBits = 26; ///< Samples are q26, +-32: plenty over full scale for a resonating filter
constexpr float kPerOne = 1.f / (1 << kBits);
constexpr int32_t kRoom = kChunk + 8;
constexpr int32_t kGroups = kRoom / 4;
constexpr int32_t kGoneLevel = 201;          ///< kGone, q26
constexpr uint32_t kMaxHalfInc = 966367641u; ///< 0.45 of the rate

using F4 = float32x4_t;
using U4 = uint32x4_t;
using Fall4 = Voice::Fall4;
using Incs = std::array<uint32_t, kGroups>; ///< Phase increments, one for each group of four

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
/// An envelope after n more samples (a whole number of groups)
inline float fallenBy(float env, const Fall4& fall, int32_t n) {
	for (; n > 0; n -= 4) {
		env *= fall[3];
	}
	return env;
}

/// The phases after each of the next four samples
[[gnu::always_inline]] inline U4 phases4(uint32_t phase, uint32_t inc) {
	static constexpr uint32x4_t kLanes{1, 2, 3, 4};
	return vmlaq_n_u32(vdupq_n_u32(phase), kLanes, inc);
}
[[gnu::always_inline]] inline F4 triangle4(U4 phase) {
	const int32x4_t p = vqabsq_s32(vreinterpretq_s32_u32(vaddq_u32(phase, vdupq_n_u32(0x40000000u))));
	return vsubq_f32(vcvtq_n_f32_s32(p, 30), vdupq_n_f32(1.f));
}
[[gnu::always_inline]] inline F4 clamp4(F4 x, float lo, float hi) {
	return vminq_f32(vmaxq_f32(x, vdupq_n_f32(lo)), vdupq_n_f32(hi));
}
/// The soft clip on four samples. The divide is a reciprocal estimate and two Newton steps, to a couple of bits of
/// float.
[[gnu::always_inline]] inline F4 softClip4(F4 x) {
	x = clamp4(x, -3.f, 3.f);
	const F4 x2 = vmulq_f32(x, x);
	const F4 num = vmulq_f32(x, vaddq_f32(vdupq_n_f32(27.f), x2));
	const F4 den = vmlaq_n_f32(vdupq_n_f32(27.f), x2, 9.f);
	F4 r = vrecpeq_f32(den);
	r = vmulq_f32(r, vrecpsq_f32(den, r));
	r = vmulq_f32(r, vrecpsq_f32(den, r));
	return vmulq_f32(num, r);
}
template <bool kSquared>
[[gnu::always_inline]] inline F4 shapedWave4(U4 phase, const Voice::Wave& w) {
	F4 t = triangle4(phase);
	if constexpr (kSquared) {
		t = clamp4(vmulq_n_f32(t, w.gain), -1.f, 1.f);
	}
	const F4 t2 = vmulq_f32(t, t);
	return vmulq_f32(t, vmlaq_f32(vdupq_n_f32(w.c1), t2, vmlaq_n_f32(vdupq_n_f32(w.c3), t2, w.c5)));
}
constexpr Voice::Wave kSine{1.f, kSin1, kSin3, kSin5};

/// Each group's phase increment, from half the note's and what the pitch envelopes add to that
[[gnu::always_inline]] inline uint32_t incAt(uint32_t half) {
	return std::min(half, kMaxHalfInc) << 1;
}
/// The phase after n samples, and an increment for the group past the end
inline uint32_t finish(uint32_t phase, Incs& incs, int32_t n) {
	const int32_t groups = n >> 2;
	for (int32_t g = 0; g < groups; g++) {
		phase += incs[g] << 2;
	}
	incs[groups] = incs[groups - 1];
	return phase;
}

/// An oscillator of a wave made from a triangle, at a falling envelope: the first into out, any others added
template <bool kFirst>
void addWave(float* __restrict out, int32_t n, uint32_t phase, const Incs& incs, const Voice::Wave& w, float env,
             const Fall4& fall) {
	const F4 powers = vld1q_f32(fall.data());
	const uint32_t* inc = incs.data();
	for (int32_t i = 0; i < n; i += 8, inc += 2) {
		const U4 phaseA = phases4(phase, inc[0]);
		phase += inc[0] << 2;
		const U4 phaseB = phases4(phase, inc[1]);
		phase += inc[1] << 2;
		F4 a = shapedWave4<false>(phaseA, w);
		F4 b = shapedWave4<false>(phaseB, w);
		a = vmulq_f32(a, vmulq_n_f32(powers, env));
		env *= fall[3];
		b = vmulq_f32(b, vmulq_n_f32(powers, env));
		env *= fall[3];
		if constexpr (!kFirst) {
			a = vaddq_f32(a, vld1q_f32(out + i));
			b = vaddq_f32(b, vld1q_f32(out + i + 4));
		}
		vst1q_f32(out + i, a);
		vst1q_f32(out + i + 4, b);
	}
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

float renderKick(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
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
	if (s.pitchFast != 0 || s.pitchSlow != 0) {
		for (int32_t g = 0; g < groups; g++) {
			incs[g] = incAt(p.halfInc + mul(p.d1, s.pitchFast) + mul(p.d2, s.pitchSlow));
			if (s.toBurst > 0) {
				s.toBurst -= 4; // The 808's step holds
			}
			else {
				s.pitchFast = fall(s.pitchFast, p.c1);
			}
			s.pitchSlow = fall(s.pitchSlow, p.c2);
		}
	}
	else {
		std::fill(incs.begin(), incs.begin() + groups, incAt(p.halfInc));
	}
	uint32_t phase = s.phase[0];
	s.phase[0] = finish(phase, incs, n);

	const bool subbed = p.sub != 0.f;
	std::array<int32_t, kRoom> sub;
	if (subbed) {
		// The sub flips on every wrap of the main oscillator (0 below), every second or every fourth
		uint32_t at = phase;
		uint32_t wraps = static_cast<uint32_t>(s.burst);
		int32_t lp = s.lp[1];
		for (int32_t i = 0; i < n; i++) {
			const uint32_t last = at;
			at += incs[i >> 2];
			wraps += static_cast<uint32_t>(at < last);
			const uint32_t bit = (p.subShift == 0) ? (at >> 31) : (wraps >> (p.subShift - 1)) & 1u;
			lp = onePoleOn(lp, p.subLp, bit ? -(1 << kBits) : (1 << kBits));
			sub[i] = lp;
		}
		s.burst = static_cast<int32_t>(wraps);
		s.lp[1] = lp;
	}

	const F4 powers = vld1q_f32(p.ampFall.data());
	float amp = s.env[0];
	int32_t hold = s.hold;
	auto run = [&]<bool kPlain>() {
		// Kept close: the compiler can't tell these stay put
		const Voice::Wave w = p.wave;
		const float even = p.even;
		const float fall4 = p.ampFall[3];
		const bool folded = !kPlain && p.foldMix != 0.f;
		const float fold = p.fold;
		const float foldMix = p.foldMix;
		const uint32_t* inc = incs.data();
		auto shape = [&](U4 ph) __attribute__((always_inline)) {
			F4 x = shapedWave4<!kPlain>(ph, w);
			x = vmlaq_n_f32(x, vmulq_f32(x, x), even);
			if (folded) {
				// A wavefolder: the wave read round a triangle, rounded by a cubic
				const F4 f = triangle4(vreinterpretq_u32_s32(vcvtq_n_s32_f32(vmulq_n_f32(x, fold), 30)));
				const F4 r = vmulq_f32(f, vmlsq_n_f32(vdupq_n_f32(1.5f), vmulq_f32(f, f), 0.5f));
				x = vmlaq_n_f32(x, vsubq_f32(r, x), foldMix);
			}
			return x;
		};
		auto envelope = [&]() __attribute__((always_inline)) {
			if (hold > 0) [[unlikely]] {
				hold -= 4;
				return vdupq_n_f32(amp);
			}
			const F4 e = vmulq_n_f32(powers, amp);
			amp *= fall4;
			return e;
		};
		for (int32_t i = 0; i < n; i += 8, inc += 2) {
			const U4 phaseA = phases4(phase, inc[0]);
			phase += inc[0] << 2;
			const U4 phaseB = phases4(phase, inc[1]);
			phase += inc[1] << 2;
			F4 a = shape(phaseA);
			F4 b = shape(phaseB);
			if (subbed) {
				a = vmlaq_n_f32(a, vcvtq_n_f32_s32(vld1q_s32(&sub[i]), kBits), p.sub);
				b = vmlaq_n_f32(b, vcvtq_n_f32_s32(vld1q_s32(&sub[i + 4]), kBits), p.sub);
			}
			a = vmulq_f32(a, envelope());
			b = vmulq_f32(b, envelope());
			vst1q_s32(out + i, vcvtq_n_s32_f32(a, kBits));
			vst1q_s32(out + i + 4, vcvtq_n_s32_f32(b, kBits));
		}
	};
	if (p.wave.gain == 1.f && p.foldMix == 0.f) {
		run.template operator()<true>();
	}
	else {
		run.template operator()<false>();
	}
	const int32_t held = std::min(s.hold, n);
	s.hold -= held;
	s.env[0] = fallenBy(s.env[0], p.ampFall, n - held);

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
			out[i] += lp;
		}
		s.lp[0] = lp;
		s.click = click;
		s.clickNoise = noiseEnv;
	}
	return std::max({s.env[0], static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne,
	                 static_cast<float>(levelOf(p.clickNoise, s.clickNoise)) * kPerOne});
}

float renderSnare(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.snare;
	if (chunkStart) {
		if (mul(p.d[0], s.pitchFast) <= static_cast<int32_t>(p.halfInc[0] >> 20)) {
			s.pitchFast = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel) {
			s.click = 0;
		}
		if (s.env[2] * p.noise < kGone) {
			s.env[2] = 0.f;
		}
		if (s.env[1] * p.a2 < kGone) {
			s.env[1] = 0.f;
		}
	}
	const bool noisy = s.env[2] != 0.f;
	const bool upper = s.env[1] != 0.f;
	const int32_t groups = n >> 2;
	// The heads, their pitch moving every four samples
	std::array<Incs, 2> incs;
	const int32_t heads = upper ? 2 : 1;
	if (s.pitchFast != 0) {
		for (int32_t g = 0; g < groups; g++) {
			for (int32_t j = 0; j < heads; j++) {
				incs[j][g] = incAt(p.halfInc[j] + mul(p.d[j], s.pitchFast));
			}
			s.pitchFast = fall(s.pitchFast, p.pc);
		}
	}
	else {
		for (int32_t j = 0; j < heads; j++) {
			std::fill(incs[j].begin(), incs[j].begin() + groups, incAt(p.halfInc[j]));
		}
	}
	alignas(16) std::array<float, kRoom> body;
	uint32_t phase = s.phase[0];
	s.phase[0] = finish(phase, incs[0], n);
	addWave<true>(body.data(), n, phase, incs[0], p.wave, s.env[0], p.fall1);
	s.env[0] = fallenBy(s.env[0], p.fall1, n);
	if (upper) {
		phase = s.phase[1];
		s.phase[1] = finish(phase, incs[1], n);
		addWave<false>(body.data(), n, phase, incs[1], p.wave, s.env[1] * p.a2, p.fall2);
		s.env[1] = fallenBy(s.env[1], p.fall2, n);
	}

	// The snappy, two samples of every four at half the rate, q24
	constexpr int32_t kNoiseBits = 24;
	std::array<int32_t, kRoom / 2 + 1> half;
	const bool clicking = s.click != 0;
	std::array<int32_t, kRoom / 2> drawn;
	if (clicking) {
		// The stick, on the same noise in turn: two for the snappy, four for the stick
		int32_t click = s.click;
		for (int32_t i = 0; i < n; i++) {
			if ((i & 3) == 0 && noisy) {
				drawn[i / 2] = white(s.rng);
				drawn[i / 2 + 1] = white(s.rng);
			}
			const int32_t rough = fixed(0.6f, 31) + mul(white(s.rng), fixed(0.8f, 31));
			out[i] = mul(levelOf(p.pulse, click), rough) << 1;
			click = fall(click, p.pulseFall);
		}
		s.click = click;
	}
	if (noisy) {
		Voice::Svf hp = s.svf[0];
		int32_t lp0 = s.lp[0];
		int32_t lp1 = s.lp[1];
		half[0] = lp1;
		for (int32_t j = 1; j <= n / 2; j++) {
			const SvfOut o = svf(hp, p.noiseHp, (clicking ? drawn[j - 1] : white(s.rng)) >> (31 - kNoiseBits));
			lp0 = onePoleOn(lp0, p.noiseLp, o.hp + (mul(p.resBp, o.bp) << 3));
			lp1 = onePoleOn(lp1, p.noiseLp, lp0); // two poles: both machines fall away above 8 kHz
			half[j] = lp1;
		}
		s.svf[0] = hp;
		s.lp[0] = lp0;
		s.lp[1] = lp1;
	}

	const F4 powers = vld1q_f32(p.noiseFall.data());
	const float even = p.even;
	const float gate = p.gate;
	const float noiseLevel = p.noise * p.gateNorm;
	float env = s.env[2];
	int32_t hold = s.toBurst;
	// The snappy's envelope: held (the 909's), then falling, through the VCA's turn-on
	auto envelope = [&]() __attribute__((always_inline)) {
		F4 e;
		if (hold > 0) {
			hold -= 4;
			e = vdupq_n_f32(env);
		}
		else {
			e = vmulq_n_f32(powers, env);
			env *= p.noiseFall[3];
		}
		return vmulq_n_f32(vmaxq_f32(vsubq_f32(e, vdupq_n_f32(gate)), vdupq_n_f32(0.f)), noiseLevel);
	};
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = vld1q_f32(&body[i]);
		F4 b = vld1q_f32(&body[i + 4]);
		a = vmlaq_n_f32(a, vmulq_f32(a, a), even);
		b = vmlaq_n_f32(b, vmulq_f32(b, b), even);
		if (noisy) {
			a = vmlaq_f32(a, filledIn<kNoiseBits>(&half[i / 2]), envelope());
			b = vmlaq_f32(b, filledIn<kNoiseBits>(&half[i / 2 + 2]), envelope());
		}
		int32x4_t outA = vcvtq_n_s32_f32(a, kBits);
		int32x4_t outB = vcvtq_n_s32_f32(b, kBits);
		if (clicking) {
			outA = vqaddq_s32(outA, vld1q_s32(out + i));
			outB = vqaddq_s32(outB, vld1q_s32(out + i + 4));
		}
		vst1q_s32(out + i, outA);
		vst1q_s32(out + i + 4, outB);
	}
	if (noisy) {
		const int32_t held = std::min(s.toBurst, n);
		s.toBurst -= held;
		s.env[2] = fallenBy(s.env[2], p.noiseFall, n - held);
	}

	return std::max({s.env[0], s.env[1] * p.a2, s.env[2] * p.noise * (1.f / 1.4f),
	                 static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne});
}

float renderClap(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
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
	auto band = [&](int32_t j, const Voice::SvfCoefs& c, int32_t from) {
		Voice::Svf bp = s.svf[j];
		uint32_t rng = seed;
		half[j][0] = s.lp[j];
		for (int32_t i = 1; i <= from; i++) {
			white(rng);
			half[j][i] = 0;
		}
		for (int32_t i = from + 1; i <= n / 2; i++) {
			half[j][i] = svf(bp, c, white(rng) >> (31 - kBits)).bp;
		}
		s.lp[j] = half[j][n / 2];
		s.svf[j] = bp;
		s.rng = rng;
	};
	if (bursting) {
		band(0, p.bp, 0);
	}
	else {
		half[0].fill(0);
	}
	band(1, p.tailBp, tailFrom);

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
		vst1q_s32(out + i, vcvtq_n_s32_f32(x, kBits));
	}
	s.env[2] = fallenBy(s.env[2], p.ampFall, n);
	return (s.burst < p.bursts) ? s.env[2] : s.env[2] * std::max(s.env[0] * p.burstLevel, s.env[1] * p.tail);
}

float renderTom(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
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
	std::array<Incs, 2> incs;
	if (s.pitchFast != 0 || bent) {
		for (int32_t g = 0; g < groups; g++) {
			uint32_t inc = std::min(p.halfInc + mul(p.d, s.pitchFast), kMaxHalfInc);
			s.pitchFast = fall(s.pitchFast, p.pc);
			if (bent) {
				inc = static_cast<uint32_t>(
				          std::min(mul(static_cast<int32_t>(inc), s.bendMul), static_cast<int32_t>(kMaxHalfInc >> 4)))
				      << (32 - kBendBits);
				s.bendMul += s.bendStep;
			}
			incs[0][g] = incAt(inc);
		}
	}
	else {
		std::fill(incs[0].begin(), incs[0].begin() + groups, incAt(p.halfInc));
	}
	alignas(16) std::array<float, kRoom> body;
	uint32_t phase = s.phase[0];
	s.phase[0] = finish(phase, incs[0], n);
	addWave<true>(body.data(), n, phase, incs[0], p.wave, s.env[0], p.ampFall);
	s.env[0] = fallenBy(s.env[0], p.ampFall, n);
	if (overtone) {
		for (int32_t g = 0; g < groups; g++) {
			const int32_t eighth = mul(static_cast<int32_t>(incs[0][g] >> 1), p.overtoneRatio);
			incs[1][g] = incAt(static_cast<uint32_t>(std::min(eighth, static_cast<int32_t>(kMaxHalfInc >> 3))) << 3);
		}
		phase = s.phase[1];
		s.phase[1] = finish(phase, incs[1], n);
		addWave<false>(body.data(), n, phase, incs[1], kSine, s.env[2] * p.overtone, p.overtoneFall);
		s.env[2] = fallenBy(s.env[2], p.overtoneFall, n);
	}

	std::array<int32_t, kRoom> skin;
	std::array<int32_t, kRoom> stick;
	if (noisy || clicking) {
		int32_t lp = s.lp[0];
		int32_t stickLp = s.lp[1];
		for (int32_t i = 0; i < n; i++) {
			const int32_t nz = white(s.rng);
			lp = onePoleOn(lp, p.noiseLp, nz >> (31 - kBits));
			skin[i] = lp;
			if (clicking) {
				stickLp += ((nz >> 2) - stickLp) >> 1; // q29
				stick[i] = mul(levelOf(p.pulse, s.click), (1 << 30) + (stickLp << 1)) << 1;
				s.click = fall(s.click, p.pulseFall);
			}
		}
		s.lp[0] = lp;
		s.lp[1] = stickLp;
	}
	const F4 powers = vld1q_f32(p.noiseFall.data());
	float env = s.env[1] * p.noise;
	for (int32_t i = 0; i < n; i += 8) {
		F4 a = vld1q_f32(&body[i]);
		F4 b = vld1q_f32(&body[i + 4]);
		if (noisy) {
			a = vmlaq_f32(a, vcvtq_n_f32_s32(vld1q_s32(&skin[i]), kBits), vmulq_n_f32(powers, env));
			env *= p.noiseFall[3];
			b = vmlaq_f32(b, vcvtq_n_f32_s32(vld1q_s32(&skin[i + 4]), kBits), vmulq_n_f32(powers, env));
			env *= p.noiseFall[3];
		}
		vst1q_s32(out + i, vcvtq_n_s32_f32(a, kBits));
		vst1q_s32(out + i + 4, vcvtq_n_s32_f32(b, kBits));
	}
	if (noisy) {
		s.env[1] = fallenBy(s.env[1], p.noiseFall, n);
	}
	if (clicking) {
		for (int32_t i = 0; i < n; i++) {
			out[i] += stick[i];
		}
	}
	return std::max({s.env[0], s.env[1] * p.noise * (1.f / 1.5f), s.env[2] * p.overtone,
	                 static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne});
}

float renderRim(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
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
	std::array<int32_t, kGroups> sweep;
	if (s.pitchFast != 0) {
		for (int32_t g = 0; g < groups; g++) {
			sweep[g] = s.pitchFast;
			s.pitchFast = fall(s.pitchFast, p.pc);
		}
	}
	else {
		std::fill(sweep.begin(), sweep.begin() + groups, 0);
	}
	alignas(16) std::array<float, kRoom> body;
	for (int32_t j = 0; j < modes; j++) {
		Incs incs;
		for (int32_t g = 0; g < groups; g++) {
			incs[g] = incAt(p.halfInc[j] + mul(p.d[j], sweep[g]));
		}
		const uint32_t phase = s.phase[j];
		s.phase[j] = finish(phase, incs, n);
		(j == 0 ? addWave<true> : addWave<false>)(body.data(), n, phase, incs, kSine, s.env[j] * p.amp[j], p.fall[j]);
		s.env[j] = fallenBy(s.env[j], p.fall[j], n);
	}
	std::array<int32_t, kRoom / 2 + 1> half;
	if (noisy) {
		// Its high passed noise at half the rate, every other sample filled in
		Voice::Svf hp = s.svf[0];
		half[0] = s.lp[1];
		for (int32_t j = 1; j <= n / 2; j++) {
			half[j] = svf(hp, p.noiseHp, white(s.rng) >> (31 - kBits)).hp;
		}
		s.lp[1] = half[n / 2];
		s.svf[0] = hp;
	}
	const F4 powers = vld1q_f32(p.noiseFall.data());
	float env = s.env[3] * p.noise;
	for (int32_t i = 0; i < n; i += 4) {
		F4 x = vld1q_f32(&body[i]);
		if (noisy) {
			x = vmlaq_f32(x, filledIn<kBits>(&half[i / 2]), vmulq_n_f32(powers, env));
			env *= p.noiseFall[3];
		}
		// The 808's swing VCA clips the rim hard
		vst1q_s32(out + i, vcvtq_n_s32_f32(softClip4(vmulq_n_f32(x, p.clipGain)), kBits));
	}
	if (noisy) {
		s.env[3] = fallenBy(s.env[3], p.noiseFall, n);
	}
	// Then a high pass takes the thump out
	int32_t lp = s.lp[0];
	const int32_t coef = p.hp;
	for (int32_t i = 0; i < n; i++) {
		lp = onePoleOn(lp, coef, out[i]);
		out[i] -= lp;
	}
	s.lp[0] = lp;
	return std::max({s.env[0] * p.amp[0], s.env[1] * p.amp[1], s.env[2] * p.amp[2], s.env[3] * p.noise});
}

/// The six squares, summed and ring modulated in pairs, -1 to 1. With the grit, their 6 bit version too.
template <bool kGritty>
void metalSource(Voice::State& s, const Voice::MetalP& p, float* __restrict out, float* __restrict rough, int32_t n,
                 const uint32_t* __restrict inc) {
	// Below 0 or not, 0 or -1, added up: six squares, and the three pairs' products. A pair at a time, eight samples of
	// it at once.
	alignas(16) std::array<int32_t, kRoom> sums;
	alignas(16) std::array<int32_t, kRoom> rings;
	const F4 sumLevel = vdupq_n_f32(p.sums);
	const F4 ringLevel = vdupq_n_f32(p.rings);
	auto pair = [&]<int32_t kPair>() __attribute__((always_inline)) {
		uint32_t& from = s.phase[kPair * 2];
		uint32_t& by = s.phase[kPair * 2 + 1];
		U4 a0 = phases4(from, inc[kPair * 2]);
		U4 b0 = phases4(by, inc[kPair * 2 + 1]);
		U4 a1 = vaddq_u32(a0, vdupq_n_u32(inc[kPair * 2] << 2));
		U4 b1 = vaddq_u32(b0, vdupq_n_u32(inc[kPair * 2 + 1] << 2));
		const U4 stepA = vdupq_n_u32(inc[kPair * 2] << 3);
		const U4 stepB = vdupq_n_u32(inc[kPair * 2 + 1] << 3);
		from += inc[kPair * 2] * static_cast<uint32_t>(n);
		by += inc[kPair * 2 + 1] * static_cast<uint32_t>(n);
		for (int32_t i = 0; i < n; i += 8) {
			const int32x4_t sa0 = vreinterpretq_s32_u32(a0);
			const int32x4_t sa1 = vreinterpretq_s32_u32(a1);
			const int32x4_t sb0 = vreinterpretq_s32_u32(b0);
			const int32x4_t sb1 = vreinterpretq_s32_u32(b1);
			int32x4_t sum0, sum1, ring0, ring1;
			if constexpr (kPair == 0) {
				sum0 = vshrq_n_s32(sa0, 31);
				sum1 = vshrq_n_s32(sa1, 31);
				ring0 = vshrq_n_s32(veorq_s32(sa0, sb0), 31);
				ring1 = vshrq_n_s32(veorq_s32(sa1, sb1), 31);
			}
			else {
				sum0 = vsraq_n_s32(vld1q_s32(&sums[i]), sa0, 31);
				sum1 = vsraq_n_s32(vld1q_s32(&sums[i + 4]), sa1, 31);
				ring0 = vsraq_n_s32(vld1q_s32(&rings[i]), veorq_s32(sa0, sb0), 31);
				ring1 = vsraq_n_s32(vld1q_s32(&rings[i + 4]), veorq_s32(sa1, sb1), 31);
			}
			sum0 = vsraq_n_s32(sum0, sb0, 31);
			sum1 = vsraq_n_s32(sum1, sb1, 31);
			a0 = vaddq_u32(a0, stepA);
			a1 = vaddq_u32(a1, stepA);
			b0 = vaddq_u32(b0, stepB);
			b1 = vaddq_u32(b1, stepB);
			if constexpr (kPair < 2) {
				vst1q_s32(&sums[i], sum0);
				vst1q_s32(&sums[i + 4], sum1);
				vst1q_s32(&rings[i], ring0);
				vst1q_s32(&rings[i + 4], ring1);
			}
			else {
				F4 x0 = vmlaq_f32(vdupq_n_f32(1.f), vcvtq_f32_s32(sum0), sumLevel);
				F4 x1 = vmlaq_f32(vdupq_n_f32(1.f), vcvtq_f32_s32(sum1), sumLevel);
				x0 = vmlaq_f32(x0, vcvtq_f32_s32(ring0), ringLevel);
				x1 = vmlaq_f32(x1, vcvtq_f32_s32(ring1), ringLevel);
				vst1q_f32(out + i, x0);
				vst1q_f32(out + i + 4, x1);
			}
		}
	};
	pair.template operator()<0>();
	pair.template operator()<1>();
	pair.template operator()<2>();
	if constexpr (kGritty) {
		for (int32_t i = 0; i < n; i += 4) {
			const F4 x = vld1q_f32(out + i);
			const int32x4_t steps = vrshrq_n_s32(vcvtq_n_s32_f32(vmulq_n_f32(x, 31.f), 16), 16);
			vst1q_f32(rough + i, vmulq_n_f32(vcvtq_f32_s32(steps), 1.f / 31.f));
		}
	}
}

template <bool kCymbal>
float renderMetal(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.metal;
	if (chunkStart) {
		if (mul(p.d, s.pitchFast) < (1 << 8)) {
			s.pitchFast = 0;
		}
		if (levelOf(p.pulse, s.click) < kGoneLevel) {
			s.click = 0;
		}
		if (levelOf(p.noise, s.pitchSlow) < kGoneLevel) {
			s.pitchSlow = 0;
		}
		if (levelOf(p.low, s.clickNoise) < kGoneLevel) {
			s.clickNoise = 0;
		}
	}
	// pitchSlow is the noise's envelope here, and clickNoise the low band's
	const bool noisy = s.pitchSlow != 0;
	const bool clicking = s.click != 0;
	const bool gritty = p.grit != 0.f;
	alignas(16) std::array<float, kRoom> metal;
	alignas(16) std::array<float, kRoom> rough;
	if (s.pitchFast != 0) {
		for (int32_t i = 0; i < n; i += 4) {
			std::array<uint32_t, 6> inc;
			const int32_t f = mul(p.d, s.pitchFast); // q28
			for (int32_t j = 0; j < 6; j++) {
				inc[j] = p.inc[j] + (static_cast<uint32_t>(mul(static_cast<int32_t>(p.inc[j]), f)) << 4);
			}
			metalSource<true>(s, p, &metal[i], &rough[i], 4, inc.data());
			s.pitchFast = fall(s.pitchFast, p.pc);
		}
	}
	else {
		(gritty ? metalSource<true> : metalSource<false>)(s, p, metal.data(), rough.data(), n, p.inc.data());
	}
	if (gritty) {
		// The 909's samples: 6 bits, held at 32 kHz
		uint32_t phase = s.jitter;
		uint32_t held = std::bit_cast<uint32_t>(s.held);
		for (int32_t i = 0; i < n; i++) {
			const uint32_t before = phase;
			const uint32_t now = std::bit_cast<uint32_t>(rough[i]);
			phase += p.gritInc;
			held = (phase < before) ? now : held;
			rough[i] = std::bit_cast<float>(held);
		}
		s.jitter = phase;
		s.held = std::bit_cast<float>(held);
	}
	// The VCA: past its turn-on the level falls away to nothing. The hat's goes before its filters, the cymbal's after.
	alignas(16) std::array<int32_t, kRoom> amps; ///< q27
	{
		const F4 powers = vld1q_f32(p.ampFall.data());
		const float level = kCymbal ? p.high * p.gateNorm : p.gateNorm;
		float env = s.env[0];
		for (int32_t i = 0; i < n; i += 4) {
			F4 a = vmulq_n_f32(powers, env);
			env *= p.ampFall[3];
			F4 x = vld1q_f32(&metal[i]);
			a = vmaxq_f32(vsubq_f32(a, vdupq_n_f32(p.gate)), vdupq_n_f32(0.f));
			a = vmulq_n_f32(a, level);
			if (gritty) {
				x = vmlaq_n_f32(x, vsubq_f32(vld1q_f32(&rough[i]), x), p.grit);
			}
			if (!kCymbal) {
				x = vmulq_f32(x, vmulq_n_f32(a, p.high));
			}
			if (kCymbal || clicking) {
				vst1q_s32(&amps[i], vcvtq_n_s32_f32(a, 27));
			}
			vst1q_s32(out + i, vcvtq_n_s32_f32(x, kBits));
		}
		s.env[0] = env;
	}
	if (noisy || clicking) {
		int32_t lp = s.lp[0];
		int32_t env = s.pitchSlow;
		const int32_t coef = p.noiseLp;
		const int32_t noiseFall = p.noiseFall;
		const int32_t level = kCymbal ? p.noise >> 1 : p.noise; // q26 for the cymbal's, whose envelope is its VCA's
		for (int32_t i = 0; i < n; i++) {
			const int32_t w = white(s.rng);
			lp = onePoleOn(lp, coef, w >> 3); // q28
			if (noisy) {
				out[i] += mul(kCymbal ? level : levelOf(level, env), lp) << 4;
			}
			env = fall(env, noiseFall);
			if (clicking) {
				int32_t c = mul(levelOf(p.pulse, s.click), w) << 1;
				if (!kCymbal) {
					c = mul(c, amps[i]) << 5;
				}
				out[i] += c;
				s.click = fall(s.click, p.pulseFall);
			}
		}
		s.lp[0] = lp;
		s.pitchSlow = noisy ? env : 0;
	}

	const int32_t swingPos = p.swingPos;
	const int32_t swingNeg = p.swingNeg;
	const bool swinging = p.swinging;
	const Voice::SvfCoefs hpc = p.hp;
	Voice::Svf hp = s.svf[1];
	if constexpr (!kCymbal) {
		const Voice::SvfCoefs bpc = p.bp;
		Voice::Svf bp = s.svf[0];
		for (int32_t i = 0; i < n; i++) {
			int32_t x = svf(bp, bpc, out[i]).bp;
			if (swinging) {
				x = mul(x, (x > 0) ? swingPos : swingNeg) << 2;
			}
			out[i] = svf(hp, hpc, x).hp;
		}
		s.svf[0] = bp;
	}
	else {
		std::array<int32_t, kRoom> low;
		const bool ringing = s.clickNoise != 0;
		if (ringing) {
			// The low band, then its own high pass (one pole)
			const Voice::SvfCoefs bpc = p.bp;
			Voice::Svf bp = s.svf[0];
			int32_t lp = s.lp[2];
			int32_t env = s.clickNoise;
			for (int32_t i = 0; i < n; i++) {
				const int32_t b = svf(bp, bpc, out[i]).bp;
				lp = onePoleOn(lp, p.lowHp, b);
				low[i] = mul(levelOf(p.low, env), b - lp) << 6;
				env = fall(env, p.lowFall);
			}
			s.svf[0] = bp;
			s.lp[2] = lp;
			s.clickNoise = env;
		}
		int32_t dc = s.lp[1];
		for (int32_t i = 0; i < n; i++) {
			int32_t hi = mul(svf(hp, hpc, out[i]).hp, amps[i]) << 5;
			if (swinging) {
				// The swing VCA, then a DC blocker for what its lopsided gain leaves behind
				hi = mul(hi, (hi > 0) ? swingPos : swingNeg) << 2;
				dc = onePoleOn(dc, fixed(0.01f, 31), hi);
				hi -= dc;
			}
			out[i] = hi;
		}
		s.lp[1] = dc;
		if (ringing) {
			for (int32_t i = 0; i < n; i++) {
				out[i] += low[i];
			}
		}
	}
	s.svf[1] = hp;
	// The high band (with the noise in it) at its level, the low band at its, as they were before the trim
	const float trims = p.untrim * kPerOne;
	const float sourceTrims = kCymbal ? kPerOne : trims;
	return std::max({s.env[0] * p.high * p.untrim, static_cast<float>(levelOf(p.low, s.clickNoise)) * trims,
	                 static_cast<float>(levelOf(p.noise, s.pitchSlow)) * sourceTrims * 0.5f,
	                 static_cast<float>(levelOf(p.pulse, s.click)) * sourceTrims * 0.25f});
}

/// A band limited square, q26: softened by the square of how near the closest edge is, within a sample either side
[[gnu::always_inline]] inline int32_t softSquare(uint32_t phase, uint32_t inc, float perInc) {
	int32_t x = (1 << kBits) ^ (static_cast<int32_t>(phase) >> 31);
	const uint32_t twice = static_cast<uint32_t>(std::abs(static_cast<int32_t>(phase << 1)));
	if (twice < inc << 1) [[unlikely]] {
		const float away = 1.f - static_cast<float>(twice) * perInc;
		const int32_t soft = static_cast<int32_t>(away * away * (1 << kBits));
		x += (x < 0) ? soft : -soft;
	}
	return x;
}

float renderBell(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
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
	const bool clicking = s.click != 0;
	const bool sweeping = s.pitchFast != 0;
	std::array<uint32_t, 2> phase{s.phase[0], s.phase[1]};
	Voice::Svf bp = s.svf[0];
	const Voice::SvfCoefs bpc = p.bp;
	auto run = [&]<bool kPlain>() {
		std::array<uint32_t, 2> inc = p.inc;
		const std::array<uint32_t, 2> edge = p.inc;
		const std::array<float, 2> perInc = p.perInc;
		for (int32_t i = 0; i < n; i++) {
			if (sweeping && (i & 3) == 0) {
				for (int32_t j = 0; j < 2; j++) {
					inc[j] = p.inc[j] + (static_cast<uint32_t>(mul(p.d[j], s.pitchFast)) << 1);
				}
				s.pitchFast = fall(s.pitchFast, p.pc);
			}
			phase[0] += inc[0];
			phase[1] += inc[1];
			int32_t a = softSquare(phase[0], edge[0], perInc[0]);
			int32_t b = softSquare(phase[1], edge[1], perInc[1]);
			if constexpr (!kPlain) {
				auto triangle = [](uint32_t ph) __attribute__((always_inline)) {
					const int32_t t = static_cast<int32_t>(ph + 0x40000000u) >> 4;
					return (t < 0 ? -t : t) - (1 << kBits); // 0 to 2^27, less 2^26
				};
				a = mla(a, p.shape, (triangle(phase[0]) - a) << 1);
				b = mla(b, p.shape, (triangle(phase[1]) - b) << 1);
			}
			int32_t x = (a + b) >> 1;
			if constexpr (!kPlain) {
				x = mla(x, p.ring, (mul(a << 3, b << 3) - x) << 1);
			}
			if (clicking) {
				x += mul(levelOf(p.pulse, s.click), white(s.rng)) << 1;
				s.click = fall(s.click, p.pulseFall);
			}
			out[i] = svf(bp, bpc, x >> 2).bp; // two bits down: near the top of its range the filter rings past +-32
		}
	};
	if (p.shape == 0 && p.ring == 0) {
		run.template operator()<true>();
	}
	else {
		run.template operator()<false>();
	}
	s.phase[0] = phase[0];
	s.phase[1] = phase[1];
	s.svf[0] = bp;

	const F4 powers0 = vmulq_n_f32(vld1q_f32(p.slowFall.data()), 1.f / p.slowFall[0]);
	const F4 powers1 = vmulq_n_f32(vld1q_f32(p.fastFall.data()), 1.f / p.fastFall[0]);
	float slow = s.env[0] * (1.f - p.fast);
	float fast = s.env[1] * p.fast;
	for (int32_t i = 0; i < n; i += 4) {
		const F4 env = vmlaq_n_f32(vmulq_n_f32(powers0, slow), powers1, fast);
		slow *= p.slowFall[3];
		fast *= p.fastFall[3];
		vst1q_s32(out + i, vcvtq_n_s32_f32(vmulq_f32(vcvtq_n_f32_s32(vld1q_s32(out + i), kBits - 2), env), kBits));
	}
	s.env[0] = fallenBy(s.env[0], p.slowFall, n);
	s.env[1] = fallenBy(s.env[1], p.fastFall, n);
	return std::max(p.fast * s.env[1] + (1.f - p.fast) * s.env[0],
	                static_cast<float>(levelOf(p.pulse, s.click)) * kPerOne * (1.f / 3.f));
}

/// Punch: a soft clipper driven up to three times over at the start, easing back to clean, made up so a full scale peak
/// stays full scale. It moves in steps of four samples, which its slow ease can't hear, so it costs one divide per
/// four. In place, at the voice's trim, returning its envelope as of the end.
float punch(int32_t* buf, int32_t n, float env, float coef4, float trim) {
	for (int32_t i = 0; i < n; i += 4) {
		const float drive = 1.f + 2.f * env;
		F4 x = vcvtq_n_f32_s32(vld1q_s32(buf + i), kBits);
		x = vmulq_n_f32(softClip4(vmulq_n_f32(x, drive * trim)), 1.f / (softClip(drive) * trim));
		vst1q_s32(buf + i, vcvtq_n_s32_f32(x, kBits));
		env *= coef4;
	}
	return env;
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

void Voice::prepare(Kind kind, uint32_t phaseIncrement, float sampleRate) {
	const Knobs& k = settings_.knob;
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
	pos_ = 0;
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
	// oscillators run four at a time, and sound the same whatever numSamples is
	alignas(16) std::array<int32_t, kRoom> buf;
	while (numSamples > 0) {
		const int32_t offset = static_cast<int32_t>(pos_ % kChunk);
		const int32_t n = std::min(numSamples, kChunk - offset);
		const bool chunkStart = offset == 0;
		if (chunkStart && level_ < kEndLevel) {
			ending_ = true;
		}

		float level = 0.f;
		switch (kind_) {
		case Kind::KICK:
			level = renderKick(*this, buf.data(), n, chunkStart);
			break;
		case Kind::SNARE:
			level = renderSnare(*this, buf.data(), n, chunkStart);
			break;
		case Kind::CLAP:
			level = renderClap(*this, buf.data(), n, chunkStart);
			break;
		case Kind::TOM:
			level = renderTom(*this, buf.data(), n, chunkStart);
			break;
		case Kind::RIM:
			level = renderRim(*this, buf.data(), n, chunkStart);
			break;
		case Kind::HAT:
			level = renderMetal<false>(*this, buf.data(), n, chunkStart);
			break;
		case Kind::CYMBAL:
			level = renderMetal<true>(*this, buf.data(), n, chunkStart);
			break;
		case Kind::COWBELL:
			level = renderBell(*this, buf.data(), n, chunkStart);
			break;
		default:
			buf.fill(0);
			break;
		}

		if (p_.crushing) {
			// Held for a number of samples, and its bits cut
			const float toSteps = p_.crushInvStep * kPerOne;
			for (int32_t i = 0; i < n; i++) {
				const uint32_t before = s_.crushPhase;
				s_.crushPhase += p_.crushInc;
				if (s_.crushPhase < before) {
					s_.crushHeld = fixed(roundFast(static_cast<float>(buf[i]) * toSteps) * p_.crushStep, kBits);
				}
				buf[i] = s_.crushHeld;
			}
		}
		if (ending_) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] = (buf[i] / kChunk) * (kChunk - offset - i);
			}
		}
		// Punch eases off to nothing in about a fifth of a second, then costs nothing
		s_.punchEnv =
		    (p_.punch && s_.punchEnv > 1e-3f) ? punch(buf.data(), n, s_.punchEnv, p_.punchCoef4, p_.trim) : 0.f;
		// Level trim, then drive after the envelopes, so the tail cleans up as it dies away
		static constexpr std::array<float, 4> kStill{1.f, 1.f, 1.f, 1.f};
		(p_.driven ? whole::output<true, false> : whole::output<false, false>)(buf.data(), out, n, p_.trim * kPerOne,
		                                                                       kStill, 1.f, p_.driveGain);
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
