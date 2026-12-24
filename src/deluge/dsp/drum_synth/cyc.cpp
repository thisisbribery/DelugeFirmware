/*
 * Cyc engines. See cyc.h for what these are.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/cyc.h"
#include "dsp/drum_synth/sine_q31.h"
#include "dsp/drum_synth/whole.h"
#include <algorithm>
#include <bit>
#include <cmath>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace deluge::dsp::drum_synth::cyc {

namespace cyc_detail {

using namespace whole;

constexpr float kPhaseToCycles = 1.f / 4294967296.f;
constexpr float kFullScale = 2147483520.f; ///< The largest float below 2^31, so clipping can't wrap

// The oscillators are integer: a phase is a uint32, 2^32 to the cycle, and a sine comes out q31. Phase modulation adds
// a fixed point offset to the phase, so the 32-bit wrap takes it into the cycle for nothing.

/// sin(2 pi phase / 2^32), q31: the drum synth's shared table (sine_q31.h)
using sine_q31::sine;

/// The same, from the nearest of the table's 1024 steps without interpolating: within 0.3% of full scale (-50 dB), for
/// modulators (where the error is a little phase noise) and for Metal's dense noise. Two instructions rather than
/// seven.
[[gnu::always_inline]] inline int32_t sineStep(uint32_t phase) {
	return sine_q31::kTable[(phase + (1u << (31 - sine_q31::kBits))) >> (32 - sine_q31::kBits)];
}

/// A phase modulation depth in cycles, under 4 either way, as q29 for pmOffset()
constexpr int32_t depthQ29(float cycles) {
	return static_cast<int32_t>(cycles * 536870912.f);
}

/// The phase offset of a modulator x (q31) at a depth (q29 cycles): x * depth cycles, wrapped into the cycle
inline uint32_t pmOffset(int32_t x, int32_t depth) {
	return static_cast<uint32_t>(static_cast<int32_t>((static_cast<int64_t>(x) * depth) >> 32)) << 4;
}

/// A pitch sweep: how far above its resting increment an oscillator is with the envelope at its top, and the most it
/// may be, both in eighths
using Sweep = Voice::Sweep;

/// for a frequency hz, swept up by depth times itself, no further than maxHz
inline Sweep sweepFor(float hz, float depth, float maxHz, float incPerHz) {
	return {fixed(hz * depth * incPerHz * 0.25f, 0), fixed(std::max(maxHz - hz, 0.f) * incPerHz * 0.125f, 0)};
}
[[gnu::always_inline]] inline uint32_t swept(uint32_t rest, int32_t env, const Sweep& s) {
	return rest + (static_cast<uint32_t>(std::min(mul(env, s.by), s.most)) << 3);
}

/// Per sample multiplier that falls by 60 dB in t60 seconds
inline float decayFor(float t60, float sampleRate) {
	if (t60 <= 0.f) {
		return 0.f;
	}
	return expf(-6.907755f / (t60 * sampleRate));
}

/// Uniform noise, q31
[[gnu::always_inline]] inline int32_t noise(uint32_t& state) {
	state ^= state << 13;
	state ^= state >> 17;
	state ^= state << 5;
	return static_cast<int32_t>(state);
}

/// A state variable filter's settings
inline SvfCoefs svfCoefs(float hz, float q, float sampleRate) {
	const float g = tanf(3.14159265f * std::clamp(hz, 10.f, 0.45f * sampleRate) / sampleRate);
	const float k = 1.f / q;
	return whole::svfCoefsFrom(g, k);
}

/// Soft clip with unity slope at zero, approaching +-1
inline float softClip(float x) {
	x = std::clamp(x, -3.f, 3.f);
	return x * (27.f + x * x) / (27.f + 9.f * x * x);
}

#if defined(__ARM_NEON)
/// 1 / d, four at a time: a reciprocal estimate and two Newton steps, to a couple of bits of float. No divide, which
/// the A9 does one at a time in 15 cycles.
[[gnu::always_inline]] inline float32x4_t recip4(float32x4_t d) {
	float32x4_t r = vrecpeq_f32(d);
	r = vmulq_f32(r, vrecpsq_f32(d, r));
	return vmulq_f32(r, vrecpsq_f32(d, r));
}
/// softClip(), four at a time
[[gnu::always_inline]] inline float32x4_t softClip4(float32x4_t x) {
	x = vminq_f32(vmaxq_f32(x, vdupq_n_f32(-3.f)), vdupq_n_f32(3.f));
	const float32x4_t x2 = vmulq_f32(x, x);
	const float32x4_t num = vmulq_f32(x, vaddq_f32(vdupq_n_f32(27.f), x2));
	return vmulq_f32(num, recip4(vmlaq_n_f32(vdupq_n_f32(27.f), x2, 9.f)));
}
#endif

/// 1, c, c^2, c^3, and c^4 into pow4, for runs of a per sample coefficient c four at a time
inline std::array<float, 4> powers(float c, float& pow4) {
	const float c2 = c * c;
	pow4 = c2 * c2;
	return {1.f, c, c2, c2 * c};
}

/// An envelope falling by those, n samples on
inline float fallen(float env, const std::array<float, 4>& pow, float pow4, int32_t n) {
	for (; n >= 4; n -= 4) {
		env *= pow4;
	}
	return env * pow[n];
}

constexpr float kHoldKnob = 0.995f;

/// Samples per chunk. Which layers still sound is looked at once a chunk, the chunks counted from the start of the
/// note, so it sounds the same at any host block size.
constexpr int32_t kChunk = 64;
/// A voice ends once its level is below -60 dB, fading out over a chunk so it doesn't click
constexpr float kEndLevel = 1e-3f;
/// An envelope times the deepest sweep below this leaves the pitch within 0.02 cents of where it settles: the sweep is
/// over, and the oscillators go on at their resting pitch
constexpr float kSweepOver = 1e-5f;
/// A layer whose part of the output has fallen below this, at full scale, is left out: -110 dB, so a few left out
/// together still come to less than -100 dB
constexpr float kInaudible = 3e-6f;
/// The most the output stage can raise an engine's output: full drive, and punch at its start
constexpr float kMaxOutputGain = 5.6234133f * 1.5f;

} // namespace cyc_detail

using namespace cyc_detail;

// Engines -------------------------------------------------------------------------------------------------------------
// Each renders mono float samples, about -1 to 1, before the common amp envelope. prepare*() works out what the
// settings make, only when they change; render*() runs a chunk or part of one, chunkStart at the start of a chunk.

namespace {

struct Ctx {
	const Settings& st;
	float sr;
	float hz; ///< The note's frequency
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

/// A part of an engine's output below this, before the level trim, is inaudible (see kInaudible)
constexpr float goneFor(Kind kind) {
	return kInaudible / (kLevelTrim[static_cast<size_t>(kind)] * kMaxOutputGain);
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

/// x^19, q31: a narrow spike at each peak of a sine
[[gnu::always_inline]] inline int32_t spike(int32_t x) {
	const int32_t x2 = mul(x, x) << 1;
	const int32_t x4 = mul(x2, x2) << 1;
	const int32_t x8 = mul(x4, x4) << 1;
	const int32_t x16 = mul(x8, x8) << 1;
	return mul(mul(x, x16) << 1, x2) << 1;
}

/// How much Contour stretches a pitch sweep's time: 0.35 times at 0, as voiced at the engine's default, 5 times at 127
float sweepTimeScale(float contour, float atDefault) {
	if (contour <= atDefault) {
		return 0.35f * powf(1.f / 0.35f, contour / atDefault);
	}
	return powf(5.f, (contour - atDefault) / (1.f - atDefault));
}
constexpr float kKikContourDefault = 24.f / 127.f;

void startKik(Voice& v, const Ctx& c) {
	auto& k = v.s_.kik;
	k = {};
	k.pitchEnv = kOne;
	k.clickEnv = kOne;
	k.body.phase = 0;
}

void prepareKik(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.kik;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contour = c.st.macro[3];

	const float hz = c.hz * 0.25f;
	const float depth = expf(interp(kKikSweepKnob, kKikSweepDepth, sweepKnob)) - 1.f;
	p.pitchFall = fallFor(decayFor(interp(kKikSweepKnob, kKikSweepTime, sweepKnob) * 6.907755f
	                                   * sweepTimeScale(contour, kKikContourDefault),
	                               c.sr));
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;
	p.sweep = sweepFor(hz, depth, maxHz, incPerHz);
	p.restInc = static_cast<uint32_t>(std::min(hz, maxHz) * incPerHz);

	// Shape: spikes, then feedback
	const float spikeAmount = interp(kKikShapeKnob, kKikSpike, shape * 127.f);
	const float spikeNoise = interp(kKikShapeKnob, kKikSpikeNoise, shape * 127.f);
	// The spikes reach the output through Color's drive (up to 6 times) and the level
	p.spikes = (std::abs(spikeAmount) + std::abs(spikeNoise)) * 1.05f * 6.f * kKikLevel >= goneFor(Kind::KIK);
	// Color: a blend from clean into a soft clipper driven harder as it comes in
	p.drive = (1.f + 5.f * color) * (1.f / (1 << kOutBits));
	p.wet = color / softClip(1.f + 5.f * color) * (kKikLevel * (1 << kOutBits));
	p.dry = (1.f - color) * kKikLevel;
	p.colored = color != 0.f;
	p.spikeAmount = fixed(spikeAmount, 29);
	p.spikeNoise = fixed(spikeNoise, 29);
	// Without Color's clipper the level goes in here
	p.norm = fixed((p.colored ? 1.f : kKikLevel) / (1.f + spikeAmount), 30);
	// Contour: knock level
	p.knock = fixed(0.04f + 0.5f * contour * contour, 31);
	p.clickFall = fallFor(decayFor(0.004f, c.sr));
}

[[gnu::always_inline]] inline void renderKik(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& k = v.s_.kik;
	const auto& p = v.p_.e.kik;
	if (chunkStart && under(k.pitchEnv, kSweepOver / kKikMaxDepth)) {
		k.pitchEnv = 0; // Over, at any Sweep
	}
	if (chunkStart && under(k.clickEnv, goneFor(Kind::KIK) / (kKikMaxKnock * 2.f))) {
		k.clickEnv = 0; // The knock is gone
	}
	uint32_t phase = k.body.phase;
	int32_t pitchEnv = k.pitchEnv;
	auto next = [&]() __attribute__((always_inline)) {
		if (pitchEnv != 0) {
			phase += swept(p.restInc, pitchEnv, p.sweep);
			pitchEnv = fall(pitchEnv, p.pitchFall);
		}
		else {
			phase += p.restInc;
		}
		return sine(phase);
	};

	alignas(16) int32_t clicks[kChunk];
	const bool full = p.spikes || k.clickEnv != 0; // Spikes or knock, both riding on the noise
	if (full) {
		uint32_t rng = v.common_.rng;
		int32_t clickEnv = k.clickEnv;
		int32_t last = k.fold;
		for (int32_t i = 0; i < n; i++) {
			const int32_t x = next();
			const int32_t nz = noise(rng);
			out[i] = mul((x >> 3) + mul(p.spikeAmount + (mul(p.spikeNoise, nz) << 1), spike(x)), p.norm) << 2;
			// The knock: noise through a one-pole high pass, dying in a few ms
			const int32_t hp = (nz >> 1) - last;
			last = nz >> 1;
			clicks[i] = mul(mul(clickEnv, p.knock), hp);
			clickEnv = fall(clickEnv, p.clickFall);
		}
		k.fold = last;
		k.clickEnv = clickEnv;
		v.common_.rng = rng;
	}
	else {
		for (int32_t i = 0; i < n; i++) {
			out[i] = mul(next(), p.norm) >> 1;
		}
	}
	k.body.phase = phase;
	k.pitchEnv = pitchEnv;

	if (p.colored) {
		// Color's soft clip, four at a time, the knock added after it
#if defined(__ARM_NEON)
		for (int32_t i = 0; i < n; i += 4) {
			const float32x4_t x = vcvtq_f32_s32(vld1q_s32(out + i));
			const float32x4_t y = vmulq_n_f32(softClip4(vmulq_n_f32(x, p.drive)), p.wet);
			vst1q_s32(out + i, vcvtq_s32_f32(vmlaq_n_f32(y, x, p.dry)));
		}
#else
		for (int32_t i = 0; i < n; i++) {
			const float x = static_cast<float>(out[i]);
			out[i] = static_cast<int32_t>(p.dry * x + softClip(p.drive * x) * p.wet);
		}
#endif
	}
	if (full) {
		for (int32_t i = 0; i < n; i++) {
			out[i] += clicks[i];
		}
	}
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
constexpr float kSnrMaxNoise = 3.f; ///< The most the high passed noise reaches

void startSnr(Voice& v, const Ctx& c) {
	auto& d = v.s_.snr;
	d = {};
	d.pitchEnv = kOne;
	d.rattleEnv = kOne;
	d.noiseEnv = fixed(kSnrBurst, 31); // These two at their level
	d.bodyEnv = fixed(kSnrBody, 31);
}

void prepareSnr(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.snr;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	p.sweep = sweepFor(c.hz, 2.2f * powf(sweep, 0.8f), maxHz, incPerHz);
	p.pitchFall = fallFor(decayFor(0.004f + 0.05f * sweep, c.sr));
	p.restInc = static_cast<uint32_t>(std::min(c.hz, maxHz) * incPerHz);
	p.modInc = static_cast<uint32_t>(std::min(2.f * c.hz, maxHz) * incPerHz);
	const float ratio = 3.f * powf(2.f, powf(color, 1.4f));
	p.carInc = static_cast<uint32_t>(std::min(ratio * c.hz, maxHz) * incPerHz);
	p.index = fixed(0.1f + 1.1f * shape * shape, 30);
	p.noiseAmount = fixed(kSnrNoise * powf(shape, 1.5f), 32);
	// Contour: the rattle's index and noise fall away, from lasting the whole hit (0) to 70 ms (127)
	p.rattleFall = fallFor((contour < 0.01f) ? 1.f : decayFor(0.07f / (contour * contour * 0.99f + 0.01f), c.sr));
	// The body cracks and dies quickly; the rattle carries the tail
	p.bodyFall = fallFor(decayFor(0.045f + 0.05f * sweep, c.sr));
	p.attackStep = fixed(1.f / (0.0015f * c.sr), 31);
	p.hp = svfCoefs(500.f, 0.7f, c.sr);
}

[[gnu::always_inline]] inline void renderSnr(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.snr;
	const auto& p = v.p_.e.snr;
	if (chunkStart) {
		if (under(d.pitchEnv, kSweepOver / kSnrMaxDepth)) {
			d.pitchEnv = 0;
		}
		const float gone = goneFor(Kind::SNR);
		if (under(d.bodyEnv, gone)) {
			d.bodyEnv = 0; // The body is gone
		}
		// The rattle's modulation moves its phase by up to index * rattleEnv cycles; the noise on it is quieter still
		if (under(d.rattleEnv, gone / (kSnrRattle * 6.2831853f * kSnrMaxIndex))) {
			d.rattleEnv = 0;
		}
		if (under(d.noiseEnv, gone / kSnrMaxNoise)) {
			d.noiseEnv = 0;
		}
	}
	constexpr int32_t kRattle = static_cast<int32_t>(kSnrRattle * (1 << 29));

	// The rattle first, then what's still going on top
	{
		uint32_t phase = d.rattle[0].phase;
		uint32_t mod = d.mod.phase;
		if (d.rattleEnv != 0) {
			int32_t env = d.rattleEnv;
			const bool noisy = p.noiseAmount != 0 || d.noiseEnv != 0;
			if (noisy) {
				uint32_t rng = v.common_.rng;
				int32_t noiseEnv = d.noiseEnv;
				Voice::Svf hp = d.noiseBp;
				for (int32_t i = 0; i < n; i++) {
					const int32_t nz = svf(hp, p.hp, noise(rng) >> 3).hp;
					mod += p.modInc;
					phase += p.carInc;
					const int32_t x = mul(sine(phase + pmOffset(sineStep(mod), mul(env, p.index))), kRattle);
					out[i] = x + (mul(nz, mla(noiseEnv, env, p.noiseAmount)) << 1);
					noiseEnv = fall(noiseEnv, p.bodyFall);
					env = fall(env, p.rattleFall);
				}
				v.common_.rng = rng;
				d.noiseEnv = noiseEnv;
				d.noiseBp = hp;
			}
			else {
				for (int32_t i = 0; i < n; i++) {
					mod += p.modInc;
					phase += p.carInc;
					out[i] = mul(sine(phase + pmOffset(sineStep(mod), mul(env, p.index))), kRattle);
					env = fall(env, p.rattleFall);
				}
			}
			d.rattleEnv = env;
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				phase += p.carInc;
				out[i] = mul(sine(phase), kRattle);
			}
			mod += p.modInc * static_cast<uint32_t>(n);
			if (d.noiseEnv != 0) {
				uint32_t rng = v.common_.rng;
				for (int32_t i = 0; i < n; i++) {
					out[i] += mul(svf(d.noiseBp, p.hp, noise(rng) >> 3).hp, d.noiseEnv) << 1;
					d.noiseEnv = fall(d.noiseEnv, p.bodyFall);
				}
				v.common_.rng = rng;
			}
		}
		d.rattle[0].phase = phase;
		d.mod.phase = mod;
	}
	if (d.bodyEnv != 0) {
		uint32_t phase = d.body.phase;
		int32_t env = d.bodyEnv;
		int32_t pitchEnv = d.pitchEnv;
		for (int32_t i = 0; i < n; i++) {
			if (pitchEnv != 0) {
				phase += swept(p.restInc, pitchEnv, p.sweep);
				pitchEnv = fall(pitchEnv, p.pitchFall);
			}
			else {
				phase += p.restInc;
			}
			out[i] += mul(sine(phase), env) >> 2;
			env = fall(env, p.bodyFall);
		}
		d.body.phase = phase;
		d.bodyEnv = env;
		d.pitchEnv = pitchEnv;
	}
	if (d.attack != kOne) {
		for (int32_t i = 0; i < n; i++) {
			d.attack = add_saturate(d.attack, p.attackStep);
			out[i] = mul(out[i], d.attack) << 1;
		}
	}
}

// Cyc Metal -----------------------------------------------------------------------------------------------------------
// Three phase modulation pairs at inharmonic ratios around five times the note, cross-coupled, driven hard enough to
// spread into a dense forest of partials, then high passed. Each pair's modulator is rocked by the last sample of the
// pair before it, so the three pairs run side by side rather than one after another. Hats at short decays, cymbals and
// bells at long ones.
// - Color: how far the ratios are pulled apart, from clustered to wide and bright
// - Shape: modulation depth, from a few metallic tones to dense noise
// - Sweep: a pitch drop on all partials at the start
// - Contour: how fast the top end dies away against the rest

constexpr std::array<float, 6> kMetalRatioLo{1.f, 1.3420f, 1.2001f, 1.6830f, 1.4513f, 2.1260f};
constexpr std::array<float, 6> kMetalRatioHi{1.f, 1.8137f, 1.5873f, 2.7461f, 2.2389f, 3.4317f};
constexpr float kMetalMaxDepth = 1.f;

void startMetal(Voice& v, const Ctx& c) {
	auto& m = v.s_.metal;
	m = {};
	m.pitchEnv = kOne;
	m.brightEnv = kOne;
	for (size_t i = 0; i < m.osc.size(); i++) {
		m.osc[i].phase = static_cast<uint32_t>(i) * 0x2545F491u; // spread the start phases
	}
}

void prepareMetal(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.metal;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;

	const float base = c.hz * 5.03f;
	for (size_t i = 0; i < p.restInc.size(); i++) {
		const float ratio = kMetalRatioLo[i] + color * (kMetalRatioHi[i] - kMetalRatioLo[i]);
		const float inc = std::min(base * ratio, 0.49f * c.sr) * incPerHz;
		p.restInc[i] = static_cast<uint32_t>(inc);
		p.sweep[i] = {fixed(inc * (0.9f * sweep * sweep) * 0.25f, 0), INT32_MAX};
	}
	const float index = 0.25f + 1.1f * shape * shape;
	p.index = depthQ29(index);
	p.halfIndex = depthQ29(0.5f * index);
	p.pitchFall = fallFor(decayFor(0.02f + 0.06f * sweep, c.sr));
	p.brightFall = fallFor((contour < 0.01f) ? 1.f : decayFor(0.03f / (contour * contour * 0.99f + 0.01f), c.sr));
	p.hp = svfCoefs(std::clamp(base * 1.5f, 300.f, 6000.f), 0.6f, c.sr);
	p.ring = svfCoefs(std::clamp(base * 2.5f, 500.f, 12000.f), 4.f, c.sr);
	// Contour's low pass closes from open to about 5 kHz
	const float cutLo = 1.f - expf(-6.2831853f * 4000.f / c.sr);
	const float cutHi = 1.f - expf(-6.2831853f * std::min(15000.f, 0.4f * c.sr) / c.sr);
	p.cutLo = fixed(cutLo, 31);
	p.cutBy = fixed(cutHi - cutLo, 32);
}

[[gnu::always_inline]] inline void renderMetal(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& m = v.s_.metal;
	const auto& p = v.p_.e.metal;
	if (chunkStart && under(m.pitchEnv, kSweepOver / kMetalMaxDepth)) {
		m.pitchEnv = 0;
	}
	int32_t x0 = m.osc[0].last;
	int32_t x1 = m.osc[2].last;
	int32_t x2 = m.osc[4].last;
	std::array<uint32_t, 6> phase;
	for (size_t k = 0; k < 6; k++) {
		phase[k] = m.osc[k].phase;
	}

	// The three pairs
	for (int32_t i = 0; i < n; i++) {
		if (m.pitchEnv != 0) {
			for (size_t k = 0; k < 6; k++) {
				phase[k] += swept(p.restInc[k], m.pitchEnv, p.sweep[k]);
			}
			m.pitchEnv = fall(m.pitchEnv, p.pitchFall);
		}
		else {
			for (size_t k = 0; k < 6; k++) {
				phase[k] += p.restInc[k];
			}
		}
		// Pairs: 1 > 0, 3 > 2, 5 > 4, and each pair's last output also rocks the next pair's modulator
		const int32_t a = sineStep(phase[1] + pmOffset(x2, p.halfIndex));
		const int32_t b = sineStep(phase[3] + pmOffset(x0, p.halfIndex));
		const int32_t d = sineStep(phase[5] + pmOffset(x1, p.halfIndex));
		x0 = sineStep(phase[0] + pmOffset(a, p.index));
		x1 = sineStep(phase[2] + pmOffset(b, p.index));
		x2 = sineStep(phase[4] + pmOffset(d, p.index));
		out[i] = (x0 >> 2) + (x1 >> 2) + (x2 >> 2);
	}
	for (size_t k = 0; k < 6; k++) {
		m.osc[k].phase = phase[k];
	}
	m.osc[0].last = x0;
	m.osc[2].last = x1;
	m.osc[4].last = x2;

	// Their filters
	constexpr int32_t kIn = static_cast<int32_t>(0.4f * 2147483648.f);
	constexpr int32_t kLevel = static_cast<int32_t>(0.14f * 2147483648.f) * 2;
	constexpr int32_t kRing = static_cast<int32_t>(0.35f * 2147483648.f);
	Voice::Svf hp = m.hp;
	Voice::Svf ring = m.ring;
	int32_t lp = m.lp;
	int32_t bright = m.brightEnv;
	for (int32_t i = 0; i < n; i++) {
		int32_t x = svf(hp, p.hp, mul(out[i], kIn)).hp;
		x += mul(svf(ring, p.ring, x >> 2).bp, kRing) << 3; // the cymbal's ringing band, with room to ring
		// Contour: a one-pole low pass closing from wide open, so the top dies first
		const int32_t cut = mla(p.cutLo, bright, p.cutBy);
		bright = fall(bright, p.brightFall);
		lp += mul(x - lp, cut) << 1;
		out[i] = mul(lp, kLevel);
	}
	m.hp = hp;
	m.ring = ring;
	m.lp = lp;
	m.brightEnv = bright;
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

void startPerc(Voice& v, const Ctx& c) {
	auto& d = v.s_.perc;
	d = {};
	d.pitchEnv = kOne;
	d.indexEnv = kOne;
}

void preparePerc(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.perc;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contour = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	const float depth = interp(kPercSweepKnob, kPercSweepDepth, sweepKnob);
	p.pitchFall = fallFor(decayFor(interp(kPercSweepKnob, kPercSweepTime, sweepKnob) * 6.907755f
	                                   * sweepTimeScale(contour, kPercContourDefault),
	                               c.sr));
	p.index = depthQ29(0.24f * shape * shape);
	p.levelB = fixed(kPercLevel * 0.9f * (1.f - 0.75f * shape), 29);
	p.levelC = fixed(kPercLevel * 1.2f * powf(color, 0.8f), 30);
	p.overtoneFall = fallFor(decayFor(0.08f + 6.f * (1.f - contour) * (1.f - contour), c.sr));
	const std::array<float, 4> ratios{1.f, 1.26f, 1.f + 6.f * powf(color, 1.3f), 0.52f};
	for (size_t i = 0; i < 4; i++) {
		const float hz = c.hz * ratios[i];
		p.restInc[i] = static_cast<uint32_t>(std::min(hz, maxHz) * incPerHz);
		p.sweep[i] = sweepFor(hz, depth, maxHz, incPerHz);
	}
}

[[gnu::always_inline]] inline void renderPerc(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.perc;
	const auto& p = v.p_.e.perc;
	if (chunkStart && under(d.pitchEnv, kSweepOver / kPercMaxDepth)) {
		d.pitchEnv = 0;
	}
	if (chunkStart && under(d.indexEnv, goneFor(Kind::PERC) / (kPercLevel * kPercMaxOvertone))) {
		d.indexEnv = 0; // The overtone is gone
	}
	constexpr int32_t kLevelA = static_cast<int32_t>(kPercLevel * (1 << 29));
	const int32_t startEnv = d.pitchEnv;

	/// An oscillator's phases through this run
	auto phases = [&](size_t which, uint32_t& phase, auto&& each) __attribute__((always_inline)) {
		uint32_t ph = phase;
		const uint32_t rest = p.restInc[which];
		if (startEnv != 0) {
			const Sweep sweep = p.sweep[which];
			int32_t env = startEnv;
			for (int32_t i = 0; i < n; i++) {
				ph += swept(rest, env, sweep);
				env = fall(env, p.pitchFall);
				each(i, ph);
			}
			d.pitchEnv = env;
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				ph += rest;
				each(i, ph);
			}
		}
		phase = ph;
	};

	// The third, the modulated note, and the overtone riding on that
	alignas(16) int32_t note[kChunk];
	phases(3, d.sub.phase, [&](int32_t i, uint32_t ph) __attribute__((always_inline)) {
		note[i] = static_cast<int32_t>(pmOffset(sineStep(ph), p.index));
	});
	phases(0, d.car.phase, [&](int32_t i, uint32_t ph) __attribute__((always_inline)) {
		note[i] = sine(ph + static_cast<uint32_t>(note[i]));
	});
	phases(1, d.mod.phase, [&](int32_t i, uint32_t ph) __attribute__((always_inline)) {
		out[i] = mla(mul(note[i], kLevelA), sine(ph), p.levelB);
	});
	if (p.levelC != 0 && d.indexEnv != 0) {
		int32_t env = d.indexEnv;
		phases(2, d.mod2.phase, [&](int32_t i, uint32_t ph) __attribute__((always_inline)) {
			const int32_t ov = sine(ph + pmOffset(note[i], depthQ29(0.08f)));
			out[i] = mla(out[i], mul(ov, env), p.levelC);
			env = fall(env, p.overtoneFall);
		});
		d.indexEnv = env;
	}
	else {
		d.mod2.phase += p.restInc[2] * static_cast<uint32_t>(n);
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
constexpr float kToneFeedback = 0.127f;
constexpr std::array<float, 5> kToneContourKnob{0.f, 48.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 5> kToneIndexTime{4.6f, 3.f, -1.2f, -3.5f, -4.6f}; ///< ln(seconds to fall 60 dB)
constexpr float kToneLevel = 0.125f;
constexpr float kToneMaxIndex = 1.2f; ///< The most of the index and of the burst

void startTone(Voice& v, const Ctx& c) {
	auto& d = v.s_.tone;
	d = {};
	d.indexEnv = kOne;
	d.pitchEnv = kOne; // the sweep's burst
}

void prepareTone(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.tone;
	const float colorKnob = c.st.macro[0] * 127.f;
	const float shapeKnob = c.st.macro[1] * 127.f;
	const float sweep = c.st.macro[2];
	const float contourKnob = c.st.macro[3] * 127.f;
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	p.carInc = static_cast<uint32_t>(std::min(c.hz, maxHz) * incPerHz);
	p.modInc = static_cast<uint32_t>(std::min(c.hz * colorKnob / 12.f, maxHz) * incPerHz);
	p.index = fixed(interp(kToneShapeKnob, kToneIndex, shapeKnob), 30);
	p.indexFall = fallFor(
	    (contourKnob < 1.f) ? 1.f : decayFor(expf(interp(kToneContourKnob, kToneIndexTime, contourKnob)), c.sr));
	p.burst = fixed(interp(kToneSweepKnob, kToneBurst, sweep * 127.f), 30);
	p.burstFall = fallFor(decayFor(interp(kToneSweepKnob, kToneBurstTime, sweep * 127.f), c.sr));
}

[[gnu::always_inline]] inline void renderTone(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.tone;
	const auto& p = v.p_.e.tone;
	if (chunkStart) {
		// The modulation moves the carrier's phase by up to idx cycles
		constexpr float kGone = goneFor(Kind::TONE) / (kToneLevel * 6.2831853f * kToneMaxIndex);
		if (under(d.indexEnv, kGone)) {
			d.indexEnv = 0;
		}
		if (under(d.pitchEnv, kGone)) {
			d.pitchEnv = 0;
		}
	}
	const bool modulated = (p.index != 0 && d.indexEnv != 0) || (p.burst != 0 && d.pitchEnv != 0);
	static_assert(kToneLevel == 0.125f); // three bits, and three from q31 to q28
	uint32_t phase = d.car.phase;

	if (modulated) {
		uint32_t mod = d.mod.phase;
		int32_t m = d.mod.last;
		int32_t indexEnv = d.indexEnv;
		int32_t burstEnv = d.pitchEnv;
		for (int32_t i = 0; i < n; i++) {
			phase += p.carInc;
			mod += p.modInc;
			const int32_t depth = mla(mul(indexEnv, p.index), burstEnv, p.burst);
			indexEnv = fall(indexEnv, p.indexFall);
			burstEnv = fall(burstEnv, p.burstFall);
			m = sine(mod + pmOffset(m, depthQ29(kToneFeedback)));
			out[i] = sine(phase + pmOffset(m, depth)) >> 6;
		}
		d.mod.phase = mod;
		d.mod.last = m;
		d.indexEnv = indexEnv;
		d.pitchEnv = burstEnv;
	}
	else {
		// No index: just the carrier
		for (int32_t i = 0; i < n; i++) {
			phase += p.carInc;
			out[i] = sine(phase) >> 6;
		}
		d.mod.phase += p.modInc * static_cast<uint32_t>(n);
	}
	d.car.phase = phase;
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

void startChord(Voice& v, const Ctx& c) {
	auto& d = v.s_.chord;
	d = {};
	d.sweepEnv = kOne;
	for (size_t i = 0; i < d.osc.size(); i++) {
		d.osc[i].phase = static_cast<uint32_t>(i) * 0x2545F491u;
	}
}

void prepareChord(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.chord;
	const float colorKnob = c.st.macro[0] * 127.f;
	const int32_t shape =
	    std::clamp<int32_t>(static_cast<int32_t>(c.st.macro[1] * kNumChordShapes), 0, kNumChordShapes - 1);
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	const int32_t voicing = std::clamp<int32_t>(static_cast<int32_t>(colorKnob / 16.f), 0, 7);
	for (size_t i = 0; i < 4; i++) {
		const int32_t semis = (voicing == 0) ? 0 : kChords[shape][i] + 12 * kVoicings[voicing][i];
		// Unison spreads its voices by a few cents, so it's thick rather than just loud
		const float detune = (voicing == 0) ? (static_cast<float>(i) - 1.5f) * 0.004f : 0.f;
		const float hz = std::min(c.hz * exp2f(static_cast<float>(semis) / 12.f + detune), maxHz);
		p.inc[i] = static_cast<uint32_t>(hz * incPerHz);
		p.inc2[i] = static_cast<uint32_t>(std::min(2.f * hz, maxHz) * incPerHz);
	}
	// Sweep: odd harmonics from a modulator at twice the pitch, then all of them from feedback
	p.odd = fixed(0.22f * std::min(sweep * 2.f, 1.f) * std::min(sweep * 2.f, 1.f), 30);
	p.fb = fixed(0.12f * std::max(sweep - 0.3f, 0.f) / 0.7f, 30);
	p.sweepFall =
	    fallFor((contour < 0.2f) ? 1.f : decayFor(0.15f / ((contour - 0.2f) * (contour - 0.2f) + 0.002f), c.sr));
}

/// The chord's samples, with the odd harmonics (kOdd) and the feedback (kFb). What's off costs nothing.
template <bool kOdd, bool kFb>
void chordLoop(Voice& v, int32_t* __restrict out, int32_t n) {
	auto& d = v.s_.chord;
	const auto& p = v.p_.e.chord;
	// The wave's envelope at the end of the run, and the way there
	const int32_t env = d.sweepEnv;
	if constexpr (kOdd || kFb) {
		for (int32_t i = 0; i < n; i++) {
			d.sweepEnv = fall(d.sweepEnv, p.sweepFall);
		}
	}
	const int32_t perSample = 65536 / n;
	auto stepOf = [&](int32_t from, int32_t to) {
		return static_cast<int32_t>((static_cast<int64_t>(to - from) * perSample) >> 16);
	};
	const int32_t oddFrom = mul(env, p.odd);
	const int32_t oddStep = kOdd ? stepOf(oddFrom, mul(d.sweepEnv, p.odd)) : 0;
	const int32_t fbFrom = mul(env, p.fb);
	const int32_t fbStep = kFb ? stepOf(fbFrom, mul(d.sweepEnv, p.fb)) : 0;
	constexpr int32_t kLevel = static_cast<int32_t>(kChordLevel * (1 << 29));
	for (size_t k = 0; k < 4; k++) {
		uint32_t phase = d.osc[k].phase;
		uint32_t mod = d.mod[k].phase;
		int32_t x = d.osc[k].last;
		int32_t odd = oddFrom;
		int32_t fb = fbFrom;
		const uint32_t inc = p.inc[k];
		const uint32_t inc2 = p.inc2[k];
		for (int32_t i = 0; i < n; i++) {
			phase += inc;
			uint32_t at = phase;
			if constexpr (kOdd) {
				mod += inc2;
				at += pmOffset(sineStep(mod), odd);
				odd += oddStep;
			}
			if constexpr (kFb) {
				at += pmOffset(x, fb);
				fb += fbStep;
			}
			x = sine(at);
			out[i] = (k == 0) ? mul(x, kLevel) : mla(out[i], x, kLevel);
		}
		d.osc[k].phase = phase;
		d.osc[k].last = x;
		d.mod[k].phase = kOdd ? mod : mod + inc2 * static_cast<uint32_t>(n);
	}
}

[[gnu::always_inline]] inline void renderChord(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.chord;
	const auto& p = v.p_.e.chord;
	// The wave moves each voice's phase by up to sweepEnv * (odd + fb) cycles
	if (chunkStart && under(d.sweepEnv, goneFor(Kind::CHORD) / (4.f * kChordLevel * 6.2831853f * kChordMaxWave))) {
		d.sweepEnv = 0;
	}
	const bool odd = d.sweepEnv != 0 && p.odd != 0;
	const bool fb = d.sweepEnv != 0 && p.fb != 0;
	if (odd) {
		fb ? chordLoop<true, true>(v, out, n) : chordLoop<true, false>(v, out, n);
	}
	else {
		fb ? chordLoop<false, true>(v, out, n) : chordLoop<false, false>(v, out, n);
	}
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

void startVsnr(Voice& v, const Ctx& c) {
	auto& d = v.s_.vsnr;
	d = {};
	d.pitchEnv = kOne;
	d.modEnv = kOne;
	d.clusterEnv = 1.f;
	for (size_t i = 0; i < d.cluster.size(); i++) {
		d.cluster[i].phase = static_cast<uint32_t>(i) * 0x2545F491u;
	}
}

void prepareVsnr(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.vsnr;
	const float inharm = c.st.macro[0];
	const float complex = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float menv = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	const float depth = 0.75f * sweep * sweep;
	p.pitchFall = fallFor(decayFor(0.02f + 0.12f * sweep * sweep, c.sr));
	const float modHz = c.hz * (1.f + 1.41f * inharm);
	p.modDepth = fixed(0.25f * menv, 30);
	p.modFall = fallFor(decayFor(0.01f + 0.15f * menv * menv, c.sr));
	p.restInc = static_cast<uint32_t>(std::min(c.hz, maxHz) * incPerHz);
	p.restModInc = static_cast<uint32_t>(std::min(modHz, maxHz) * incPerHz);
	p.sweep = sweepFor(c.hz, depth, maxHz, incPerHz);
	p.modSweep = sweepFor(modHz, depth, maxHz, incPerHz);
	// The body follows the amp decay. The snares have their own 0.25 s decay, and only feel the amp decay half as much,
	// so at short decays they ring past the body and at long ones the body rings past them. The common amp envelope is
	// applied after, so it's divided back out here: sqrt(amp) and 1 / amp are followed as envelopes of their own.
	p.clusterPow = powers(decayFor(0.25f, c.sr), p.clusterPow4);
	const float ampCoef = v.p_.ampCoef;
	p.sqrtAmpPow = powers(sqrtf(ampCoef), p.sqrtAmpPow4);
	float coef64 = ampCoef;
	for (int32_t i = 0; i < 6; i++) {
		coef64 *= coef64;
	}
	p.ampCoef64 = coef64;
	for (size_t i = 0; i < 4; i++) {
		p.modeInc[i] = static_cast<uint32_t>(std::min(kVsnrModes[i], maxHz) * incPerHz);
	}
	p.clusterLevel = 0.15f * (0.25f + 0.75f * complex);
	p.roughness = fixed(0.05f + 0.25f * complex, 31);
	p.bp = svfCoefs(3500.f, 0.9f, c.sr);
}

/// Its amp envelope is in what this leaves, unless Punch comes first, which wants it still to come
[[gnu::always_inline]] inline void renderVsnr(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.vsnr;
	const auto& p = v.p_.e.vsnr;
	const float amp = v.common_.amp;
	if (chunkStart) {
		if (under(d.pitchEnv, kSweepOver / kVsnrMaxDepth)) {
			d.pitchEnv = 0;
		}
		const float gone = goneFor(Kind::VSNR);
		// The body's modulation moves its phase by up to modDepth * modEnv cycles
		if (under(d.modEnv, gone / (kVsnrBody * 6.2831853f * kVsnrMaxModDepth))) {
			d.modEnv = 0;
		}
		d.sqrtAmp = sqrtf(amp);
		// Once the amp envelope is on them, the snares come out at min(clusterEnv, sqrt(amp)) at most
		if (kVsnrMaxSnares * std::min(d.clusterEnv, d.sqrtAmp) < gone) {
			d.clusterEnv = 0.f;
		}
	}

	{
		uint32_t phase = d.body.phase;
		uint32_t mod = d.bodyMod.phase;
		int32_t pitchEnv = d.pitchEnv;
		if (d.modEnv != 0 && p.modDepth != 0) {
			int32_t modEnv = d.modEnv;
			for (int32_t i = 0; i < n; i++) {
				if (pitchEnv != 0) {
					phase += swept(p.restInc, pitchEnv, p.sweep);
					mod += swept(p.restModInc, pitchEnv, p.modSweep);
					pitchEnv = fall(pitchEnv, p.pitchFall);
				}
				else {
					phase += p.restInc;
					mod += p.restModInc;
				}
				out[i] = sine(phase + pmOffset(sineStep(mod), mul(modEnv, p.modDepth))) >> 3;
				modEnv = fall(modEnv, p.modFall);
			}
			d.modEnv = modEnv;
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				if (pitchEnv != 0) {
					phase += swept(p.restInc, pitchEnv, p.sweep);
					pitchEnv = fall(pitchEnv, p.pitchFall);
				}
				else {
					phase += p.restInc;
				}
				out[i] = sine(phase) >> 3;
			}
			mod += p.restModInc * static_cast<uint32_t>(n);
		}
		d.body.phase = phase;
		d.bodyMod.phase = mod;
		d.pitchEnv = pitchEnv;
	}

	alignas(16) int32_t snares[kChunk];
	const bool snaresOn = d.clusterEnv != 0.f;
	if (snaresOn) {
		// The snares: four modes, each phase-jittered by band passed noise
		uint32_t rng = v.common_.rng;
		Voice::Svf bp = d.noiseBp;
		std::array<uint32_t, 4> phase{d.cluster[0].phase, d.cluster[1].phase, d.cluster[2].phase, d.cluster[3].phase};
		for (int32_t i = 0; i < n; i++) {
			const int32_t nz = svf(bp, p.bp, noise(rng) >> 3).bp;
			// Mode k is jittered by k times the noise: in phase, multiplying the offset wraps it as the phase does
			const uint32_t jitter = static_cast<uint32_t>(mul(nz, p.roughness)) << 5;
			uint32_t by = 0;
			int32_t cl = nz + (nz >> 1);
			for (size_t k = 0; k < 4; k++) {
				phase[k] += p.modeInc[k];
				by += jitter;
				cl += sineStep(phase[k] + by) >> 5; // a quarter of each
			}
			snares[i] = cl;
		}
		v.common_.rng = rng;
		d.noiseBp = bp;
		for (size_t k = 0; k < 4; k++) {
			d.cluster[k].phase = phase[k];
		}
	}

	// Together, each at its own envelope: the snares only feel the square root of the amp decay
	const float body = v.p_.punch ? kVsnrBody : kVsnrBody * amp;
	const float level = v.p_.punch ? p.clusterLevel / std::max(amp, 1e-5f) : p.clusterLevel;
#if defined(__ARM_NEON)
	const float32x4_t ampPow = v.p_.punch ? vdupq_n_f32(1.f) : vld1q_f32(v.p_.ampPow.data());
	const float32x4_t invAmpPow = v.p_.punch ? recip4(vld1q_f32(v.p_.ampPow.data())) : ampPow;
	const float bodyStep = v.p_.punch ? 1.f : v.p_.ampCoef4;
	const float invAmpStep = v.p_.punch ? 1.f / v.p_.ampCoef4 : 1.f;
	const float32x4_t clusterPow = vld1q_f32(p.clusterPow.data());
	const float32x4_t sqrtAmpPow = vld1q_f32(p.sqrtAmpPow.data());
	float bodyEnv = body;
	float levelEnv = level;
	for (int32_t i = 0; i < n; i += 4) {
		float32x4_t x = vmulq_f32(vcvtq_f32_s32(vld1q_s32(out + i)), vmulq_n_f32(ampPow, bodyEnv));
		bodyEnv *= bodyStep;
		if (snaresOn) {
			float32x4_t g = vminq_f32(vmulq_n_f32(clusterPow, d.clusterEnv), vmulq_n_f32(sqrtAmpPow, d.sqrtAmp));
			if (v.p_.punch) {
				g = vmulq_f32(g, invAmpPow);
			}
			x = vmlaq_f32(x, vcvtq_f32_s32(vld1q_s32(snares + i)), vmulq_n_f32(g, levelEnv));
			levelEnv *= invAmpStep;
		}
		vst1q_s32(out + i, vcvtq_s32_f32(x));
		if (i + 4 <= n) {
			d.clusterEnv *= p.clusterPow4;
			d.sqrtAmp *= p.sqrtAmpPow4;
		}
	}
	d.clusterEnv *= p.clusterPow[n & 3];
	d.sqrtAmp *= p.sqrtAmpPow[n & 3];
#else
#error "Vtg Snr needs NEON"
#endif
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

void startClap(Voice& v, const Ctx& c) {
	auto& d = v.s_.clap;
	d = {};
	d.burstEnv = kOne;
	d.tailEnv = kOne;
	d.bodyEnv = kOne;
	d.burstIndex = 0;
	d.samplesToBurst = 0;
	const float spacing = 0.006f + 0.018f * c.st.macro[2];
	v.common_.ampHold = static_cast<uint32_t>(spacing * kClapBursts * c.sr);
}

void prepareClap(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.clap;
	const float bodyChar = c.st.macro[0];
	const float balance = c.st.macro[1];
	const float crunch = c.st.macro[2];
	const float bodyEnvKnob = c.st.macro[3];
	const float pitch = c.hz / 261.63f; // the note moves the filters, C4 = as measured

	p.spacing = static_cast<int32_t>((0.006f + 0.018f * crunch) * c.sr);
	p.burstFall = fallFor(decayFor(0.022f, c.sr));
	p.bp = svfCoefs(1000.f * pitch, 1.1f, c.sr);
	p.bp2 = svfCoefs(2400.f * pitch, 1.5f, c.sr);
	p.body = svfCoefs(900.f * pitch, 1.f + 9.f * bodyChar, c.sr);
	p.bodyGain = fixed(1.f / (1.f + 4.f * bodyChar), 31); // a band pass peaks at its Q
	p.darkFall = fallFor(decayFor(0.05f + 1.5f * (1.f - bodyEnvKnob) * (1.f - bodyEnvKnob), c.sr));
	p.burstLevel = fixed(0.4f * (0.8f + 0.4f * balance), 31);
	p.tailLevel = fixed(0.4f * (1.f - balance * balance), 31);
	p.burstBright = fixed(0.3f + 1.5f * bodyChar * bodyChar, 30);
	p.tailFastFall = fallFor(decayFor(0.2f, c.sr));         // the tail's first drop, before the amp decay takes over
	const float grit = std::max(crunch - 0.4f, 0.f) * 1.6f; // sample-and-hold roughness
	p.holdSamples = 1 + static_cast<int32_t>(grit * 6.f);
}

[[gnu::always_inline]] inline void renderClap(Voice& v, int32_t* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.clap;
	const auto& p = v.p_.e.clap;
	(void)chunkStart;

	// The noise through its two bands
	alignas(16) int32_t band1[kChunk];
	alignas(16) int32_t band2[kChunk];
	{
		uint32_t rng = v.common_.rng;
		Voice::Svf s1 = d.bp1;
		Voice::Svf s2 = d.bp2;
		for (int32_t i = 0; i < n; i++) {
			if (d.holdLeft-- == 0) {
				d.held = noise(rng) >> 3;
				d.holdLeft = static_cast<uint32_t>(p.holdSamples - 1);
			}
			band1[i] = svf(s1, p.bp, d.held).bp;
			band2[i] = svf(s2, p.bp2, d.held).bp;
		}
		v.common_.rng = rng;
		d.bp1 = s1;
		d.bp2 = s2;
	}
	constexpr int32_t kFifth = 429496700; // under 0.2, q31, so the most this makes still fits
	int32_t i = 0;
	while (i < n) {
		if (d.burstIndex < kClapBursts && --d.samplesToBurst <= 0) {
			d.burstEnv = kOne;
			d.burstIndex++;
			d.samplesToBurst = p.spacing;
		}
		// To the next clap, or the end of the run
		int32_t end = n;
		if (d.burstIndex < kClapBursts) {
			end = std::min(n, i + d.samplesToBurst);
			d.samplesToBurst -= end - i - 1;
		}
		const bool tailOn = d.burstIndex >= kClapBursts;
		int32_t burstEnv = d.burstEnv;
		int32_t bodyEnv = d.bodyEnv;
		int32_t tailEnv = d.tailEnv;
		Voice::Svf body = d.hp;
		for (; i < end; i++) {
			const int32_t claps = band1[i] + (mul(band2[i], p.burstBright) << 2);
			int32_t x = mul(claps, mul(burstEnv, p.burstLevel)) << 2;
			burstEnv = fall(burstEnv, p.burstFall);
			if (tailOn) {
				const int32_t bright = band1[i] + mul(band2[i], bodyEnv); // half of band 2
				const int32_t rung =
				    bright + (mul(svf(body, p.body, bright >> 2).bp, p.bodyGain) << 3); // (room to ring)
				const int32_t level = kFifth + (tailEnv - (mul(tailEnv, kFifth) << 1));
				x += mul(rung, mul(level, p.tailLevel)) << 2;
				bodyEnv = fall(bodyEnv, p.darkFall);
				tailEnv = fall(tailEnv, p.tailFastFall);
			}
			out[i] = x;
		}
		d.burstEnv = burstEnv;
		d.bodyEnv = bodyEnv;
		d.tailEnv = tailEnv;
		d.hp = body;
	}
}

/// Punch: a soft clipper driven hard at the start and easing off over about 60 ms, which squares up and lifts the
/// attack like a compressor slamming. In place on n samples (in whole groups of four), its envelope starting at env.
void punch(int32_t* buf, int32_t n, float env, const std::array<float, 4>& pow, float pow4) {
#if defined(__ARM_NEON)
	const float32x4_t powers = vld1q_f32(pow.data());
	for (int32_t i = 0; i < n; i += 4) {
		// softClip(x * drive) * (1 + e / 2) / drive, with drive = 2 + 2e: one reciprocal rather than two divides
		const float32x4_t e = vmulq_n_f32(powers, env);
		env *= pow4;
		const float32x4_t drive = vmlaq_n_f32(vdupq_n_f32(2.f), e, 2.f);
		float32x4_t z = vmulq_f32(vcvtq_n_f32_s32(vld1q_s32(buf + i), kOutBits), drive);
		z = vminq_f32(vmaxq_f32(z, vdupq_n_f32(-3.f)), vdupq_n_f32(3.f));
		const float32x4_t z2 = vmulq_f32(z, z);
		const float32x4_t num =
		    vmulq_f32(vmulq_f32(z, vaddq_f32(vdupq_n_f32(27.f), z2)), vmlaq_n_f32(vdupq_n_f32(1.f), e, 0.5f));
		const float32x4_t den = vmulq_f32(vmlaq_n_f32(vdupq_n_f32(27.f), z2, 9.f), drive);
		vst1q_s32(buf + i, vcvtq_n_s32_f32(vmulq_f32(num, recip4(den)), kOutBits));
	}
#endif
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

void Voice::start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	kind_ = kind;
	finished_ = false;
	const uint32_t seed = common_.rng;
	common_ = Common{};
	common_.rng = (seed != 0) ? seed : 0x9E3779B9u;
	common_.amp = 1.f;
	common_.punchEnv = 1.f;
	common_.level = 1.f;
	const Ctx c{settings, sampleRate, static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate};
	switch (kind) {
	case Kind::KIK:
		startKik(*this, c);
		break;
	case Kind::SNR:
		startSnr(*this, c);
		break;
	case Kind::METAL:
		startMetal(*this, c);
		break;
	case Kind::PERC:
		startPerc(*this, c);
		break;
	case Kind::TONE:
		startTone(*this, c);
		break;
	case Kind::CHORD:
		startChord(*this, c);
		break;
	case Kind::VSNR:
		startVsnr(*this, c);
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

void Voice::prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	// A patch cable on a knob or on pitch changes one of these every buffer: only the part that changed is worked out
	// again. Vtg Snr's engine part follows the amp decay too.
	const bool sameAmp = prepared_ && p_.kind == kind && p_.sampleRate == sampleRate && p_.decay == settings.decay
	                     && p_.punch == settings.punch;
	moved_ = false;
	const bool sameDrive = prepared_ && p_.drive == settings.drive;
	const bool sameEngine = prepared_ && p_.kind == kind && p_.sampleRate == sampleRate && p_.macro == settings.macro
	                        && p_.phaseIncrement == phaseIncrement && (sameAmp || kind != Kind::VSNR);
	const bool sameRate = prepared_ && p_.sampleRate == sampleRate;
	p_.macro = settings.macro;
	p_.decay = settings.decay;
	p_.drive = settings.drive;
	p_.sampleRate = sampleRate;
	p_.phaseIncrement = phaseIncrement;
	p_.kind = kind;
	p_.punch = settings.punch;
	prepared_ = true;

	p_.hz = static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate;
	if (!sameAmp) {
		const DecayCurve& curve = decayCurveFor(kind);
		const bool hold = curve.holdsAtTop && settings.decay >= kHoldKnob;
		const float punchStretch = settings.punch ? 1.25f : 1.f;
		p_.ampCoef = hold ? 1.f : decayFor(ampDecayTime(curve, settings.decay * 127.f) * punchStretch, sampleRate);
		p_.ampPow = powers(p_.ampCoef, p_.ampCoef4);
	}
	if (!sameDrive) {
		p_.driveGain = driveGainFor(settings.drive);
	}
	if (!sameRate) {
		p_.punchCoef = decayFor(0.18f, sampleRate);
		p_.punchPow = powers(p_.punchCoef, p_.punchCoef4);
	}
	if (sameEngine) {
		return;
	}

	const Ctx c{settings, sampleRate, p_.hz};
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
}

void Voice::render(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                   int32_t numSamples) {
	// Added at full scale into a cleared buffer: the same samples as replacing it
	std::fill(out, out + numSamples, 0);
	use(settings);
	renderAdd(kind, phaseIncrement, sampleRate, out, numSamples, static_cast<int32_t>(kFullScale), 0);
}

void Voice::renderAdd(Kind kind, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples,
                      int32_t amplitude, int32_t amplitudeIncrement) {
	if (pendingTrigger_ || kind != kind_) {
		const bool trigger = pendingTrigger_;
		pendingTrigger_ = false;
		if (!trigger && kind_ == Kind::NUM_KINDS) {
			// Never triggered: nothing to play
			return;
		}
		start(kind, settings_, phaseIncrement, sampleRate);
	}
	if (finished_) {
		return;
	}
	if (!preparedFor(kind, phaseIncrement, sampleRate)) {
		prepare(kind, settings_, phaseIncrement, sampleRate);
	}

	const float trim = kLevelTrim[static_cast<size_t>(kind)] * (1.f / (1 << kOutBits));
	alignas(16) int32_t buf[kChunk];
	while (numSamples > 0) {
		// Chunks count from the start of the note, so a host block can start or end part way through one
		const int32_t offset = static_cast<int32_t>(common_.pos % kChunk);
		const bool holding = common_.ampHold != 0;
		int32_t n = std::min(numSamples, kChunk - offset);
		if (holding) {
			n = static_cast<int32_t>(std::min(common_.ampHold, static_cast<uint32_t>(n)));
			common_.ampHold -= n;
		}
		const bool chunkStart = offset == 0;
		// Below -60 dB the voice fades out over the next chunk, then it's done
		if (chunkStart && common_.level < kEndLevel) {
			common_.ending = true;
		}

		switch (kind) {
		case Kind::KIK:
			renderKik(*this, buf, n, chunkStart);
			break;
		case Kind::SNR:
			renderSnr(*this, buf, n, chunkStart);
			break;
		case Kind::METAL:
			renderMetal(*this, buf, n, chunkStart);
			break;
		case Kind::PERC:
			renderPerc(*this, buf, n, chunkStart);
			break;
		case Kind::TONE:
			renderTone(*this, buf, n, chunkStart);
			break;
		case Kind::CHORD:
			renderChord(*this, buf, n, chunkStart);
			break;
		case Kind::VSNR:
			renderVsnr(*this, buf, n, chunkStart);
			break;
		case Kind::CLAP:
			renderClap(*this, buf, n, chunkStart);
			break;
		case Kind::NUM_KINDS:
			std::fill(buf, buf + n, 0.f);
			break;
		}

		// What runs four at a time goes on past n to the end of a group: never junk
		for (int32_t i = n; (i & 7) != 0; i++) {
			buf[i] = 0;
		}

		// Punch: the amp decay also runs a quarter longer
		if (p_.punch) {
			punch(buf, n, common_.punchEnv, p_.punchPow, p_.punchCoef4);
			common_.punchEnv = fallen(common_.punchEnv, p_.punchPow, p_.punchCoef4, n);
		}
		if (common_.ending) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] = (buf[i] / kChunk) * (kChunk - offset - i);
			}
		}

		// The amp envelope, which waits out any hold, then falls from where the hold left it. Vtg Snr has it in
		// already.
		static constexpr std::array<float, 4> kStill{1.f, 1.f, 1.f, 1.f};
		const bool inAlready = kind == Kind::VSNR && !p_.punch;
		const bool still = holding || inAlready;
		(p_.drive > 0.f ? output<true> : output<false>)(buf, out, n, inAlready ? trim : common_.amp * trim,
		                                                still ? kStill : p_.ampPow, still ? 1.f : p_.ampCoef4,
		                                                p_.driveGain, amplitude, amplitudeIncrement);
		amplitude += amplitudeIncrement * n;
		if (!holding) {
			common_.amp = fallen(common_.amp, p_.ampPow, p_.ampCoef4, n);
		}
		const float amp = common_.amp;
		common_.pos += n;
		out += n;
		numSamples -= n;

		const float level = (kind == Kind::VSNR) ? vsnrLevel(*this) : amp;
		if (!common_.ending) {
			common_.level = level;
		}
		else if (common_.pos % kChunk != 0) {
			common_.level = level * static_cast<float>(kChunk - offset - n) * (1.f / kChunk);
		}
		else {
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
