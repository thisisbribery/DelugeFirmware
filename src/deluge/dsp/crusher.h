/*
 * Copyright © 2026 thisisbribery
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

#pragma once
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define DELUGE_CRUSHER_NEON 1
#endif

namespace deluge::dsp {

/// What the Bitcrush and Decimation knobs sound like. CLASSIC is the original Deluge code, kept so old songs
/// sound the same. The others hold each sample flat (zero-order hold) instead of drawing a line to the next one,
/// so decimation aliases like a real low sample rate instead of acting like a lowpass filter, and their bit depth
/// sweeps smoothly instead of in 8 steps.
enum class CrushType : uint8_t {
	CLASSIC,
	HARD,    // pure digital: sample and hold, rounded levels, 12 bits down to 1
	VINTAGE, // old sampler: soft input, 12-bit floor, 26 kHz-ish clock, one soft pole after the hold
	ULAW,    // companded (mu-law style segments, after Mutable Instruments Clouds/Beads): quiet tails stay grainy
	JITTER,  // unstable clock and a dithered threshold: noisy, crackly, sputtering
	DECAY,   // a dying BBD chip: dark clock, level-riding grit, sputters, stutters and sags (from Seal Eggs)
	NUM_TYPES,
};

inline constexpr const char* kCrushTypeNames[] = {"classic", "hard", "vintage", "ulaw", "jitter", "decay"};
static_assert(std::size(kCrushTypeNames) == static_cast<size_t>(CrushType::NUM_TYPES));

inline const char* crushTypeToString(CrushType type) {
	return kCrushTypeNames[static_cast<size_t>(type)];
}
inline CrushType stringToCrushType(const char* string) {
	// DATA (v1.37 to v1.39.2) is gone. Its decimation was HARD's, so files saved with it load as HARD
	if (!strcmp(string, "data")) {
		return CrushType::HARD;
	}
	for (size_t i = 0; i < std::size(kCrushTypeNames); i++) {
		if (!strcmp(string, kCrushTypeNames[i])) {
			return static_cast<CrushType>(i);
		}
	}
	return CrushType::CLASSIC;
}

/// Bitcrush + decimation for every type except CLASSIC. Works on q31 stereo in place.
class Crusher {
public:
	/// unit is the q31 level normal signals peak at: 2^26 for a sound, 2^28 for a kit, audio clip or the song.
	static constexpr float kSoundUnit = 67108864.f; // 2^26
	static constexpr float kClipUnit = 268435456.f; // 2^28

	struct State {
		float heldL = 0.f;
		float heldR = 0.f;
		float countdown = 0.f; // samples until the next grab
		float lpL = 0.f, lpR = 0.f;
		uint32_t rng = 0x9E3779B9u;
		bool active = false;
		// DECAY: the dropout generator
		uint32_t eventCountdown = 0;
		uint8_t eventState = 0; // 0 idle, 1 on, 2 off between chops
		bool sag = false;
		uint8_t chops = 0;
		uint32_t flicker = 0;
		float sagDepth = 0.f, target = 0.f, env = 0.f;
		// DECAY: the tone path's filter and peak followers, and the clock's smoothing poles
		float svf1[2] = {}, svf2[2] = {}, peak[2] = {};
		float lp2L = 0.f, lp2R = 0.f;
	};

	struct Config {
		CrushType type = CrushType::HARD;
		bool crush = false;
		bool decimate = false;
		float step = 0.f; // quantiser step, in units of normal peak level
		float invStep = 0.f;
		float muStep = 0.f; // ULAW: step as a fraction of each segment
		float invMuStep = 0.f;
		float muBias = 33.f;
		float period = 1.f;   // samples per held sample
		float jitter = 0.f;   // +- fraction of the period
		float dither = 0.f;   // +- fraction of a step added before rounding
		float lpCoef = 1.f;   // VINTAGE output filter, DECAY clock smoothing
		float amount = 0.f;   // DECAY: the bitcrush knob
		float inScale = 0.f;  // q31 -> 1 = normal peak
		float outScale = 0.f; // back to q31
	};

	/// crushKnob and rateKnob are 0..1 along the part of the knob where each is on.
	static Config configure(CrushType type, bool crush, float crushKnob, bool decimate, float rateKnob, float unit) {
		Config c;
		c.type = type;
		c.crush = crush;
		c.decimate = decimate;
		// Levels are measured in units of normal peak level; louder signals go above 1 and aren't clipped
		c.inScale = 1.f / unit;
		c.outScale = unit;
		crushKnob = std::clamp(crushKnob, 0.f, 1.f);
		rateKnob = std::clamp(rateKnob, 0.f, 1.f);

		// Bits, exponential along the knob so most of the travel is in the range that's audible
		float bits = 0.f;
		switch (type) {
		case CrushType::VINTAGE:
			// Always a 12-bit converter; the knob takes it down to 3
			bits = crush ? 12.f * std::pow(3.f / 12.f, crushKnob) : 12.f;
			c.crush = true;
			break;
		case CrushType::ULAW:
			// Bits in each segment: 5 (smooth), 4 (8-bit telephone), down to 0 (one level per octave). Towards the
			// end the bottom segments merge too, so quiet parts get coarse and gate
			c.muStep = std::exp2(-(5.f - 5.f * crushKnob));
			c.muBias = 33.f * std::exp2(6.f * crushKnob * crushKnob);
			c.invMuStep = 1.f / c.muStep;
			break;
		default:
			bits = 12.f * std::pow(1.f / 12.f, crushKnob);
			break;
		}
		c.step = 2.f * std::exp2(-bits);
		c.invStep = 1.f / c.step;

		// Clock: up to 256x down (172 Hz), shaped so the middle of the knob is around 5 kHz
		float octaves = 8.f * std::pow(rateKnob, 1.4f);
		switch (type) {
		case CrushType::VINTAGE:
			// Starts at about 26 kHz, ends around 580 Hz
			c.period = (44100.f / 26040.f) * std::exp2(5.5f * std::pow(rateKnob, 1.4f));
			// One soft pole at the held rate: rounds the edges of the steps a little, keeps the aliasing
			{
				float fc = std::min(44100.f / c.period, 16000.f);
				c.lpCoef = 1.f - std::exp(-6.2831853f * fc / 44100.f);
			}
			break;
		default:
			c.period = std::exp2(octaves);
			break;
		}
		if (type == CrushType::JITTER) {
			c.jitter = 0.5f;
			c.dither = 0.4f;
		}
		if (type == CrushType::DECAY) {
			c.amount = crush ? crushKnob : 0.f;
			// A BBD clock rather than a sampler: 1x down to 32x (1.4 kHz), and two smoothing poles at 0.35 of it, so
			// it goes dark and woolly with only a little aliasing left
			c.period = std::exp2(5.f * std::pow(rateKnob, 1.4f));
			float fc = std::min(0.35f * 44100.f / c.period, 16000.f);
			c.lpCoef = 1.f - std::exp(-6.2831853f * fc / 44100.f);
		}
		return c;
	}

	static void process(const Config& c, int32_t* interleaved, size_t numFrames, State& s) {
		if (!s.active) {
			s = State{};
			s.active = true;
		}
		switch (c.type) {
		case CrushType::VINTAGE:
			return dispatch<CrushType::VINTAGE>(c, interleaved, numFrames, s);
		case CrushType::ULAW:
			return dispatch<CrushType::ULAW>(c, interleaved, numFrames, s);
		case CrushType::JITTER:
			return dispatch<CrushType::JITTER>(c, interleaved, numFrames, s);
		case CrushType::DECAY:
			return runDecay(c, interleaved, numFrames, s);
		default:
			return dispatch<CrushType::HARD>(c, interleaved, numFrames, s);
		}
	}

	/// xorshift32, -1..1
	static float noise(uint32_t& r) {
		r ^= r << 13;
		r ^= r >> 17;
		r ^= r << 5;
		return static_cast<float>(static_cast<int32_t>(r)) * (1.f / 2147483648.f);
	}

	/// No floor instruction on the A9 (std::floor is a library call), and the values here fit an int easily
	static float fastFloor(float v) {
		int32_t i = static_cast<int32_t>(v);
		return static_cast<float>(i - (v < static_cast<float>(i)));
	}

	static int32_t toQ31(float v) { return static_cast<int32_t>(std::clamp(v, -2147483520.f, 2147483520.f)); }

	template <CrushType T>
	static float quantise(const Config& c, float x, float d) {
		if constexpr (T == CrushType::ULAW) {
			// G.711-style segments on a 13-bit scale: each octave of level gets the same number of steps
			constexpr float kScale = 8159.f;
			const float kBias = c.muBias;
			if (x == 0.f) {
				return 0.f; // otherwise silence turns into a tiny DC offset
			}
			float a = std::min(std::fabs(x), 8.f) * kScale + kBias; // up to 3 extra segments of headroom
			uint32_t e = (std::bit_cast<uint32_t>(a) >> 23) & 0xFF; // floor(log2) + 127
			float segment = std::bit_cast<float>(e << 23);          // 2^floor(log2 a)
			float invSegment = std::bit_cast<float>((254u - e) << 23);
			float step = segment * c.muStep;
			float q = (fastFloor(a * invSegment * c.invMuStep) + 0.5f) * step;
			q = std::max(q - kBias, 0.f) * (1.f / kScale);
			return std::copysign(q, x);
		}
		else {
			// Mid-tread rounding: no DC, quiet signals gate to zero at low bit depths
			return fastFloor(std::clamp(x, -64.f, 64.f) * c.invStep + 0.5f + d) * c.step;
		}
	}

	template <CrushType T>
	static float shapeIn(float x) {
		if constexpr (T == CrushType::VINTAGE) {
			// Soft converter input: unity for small signals, rounds off above normal peak level, ceiling 1.33
			x = std::clamp(x * 0.5f, -1.f, 1.f);
			return 2.f * (x - x * x * x * (1.f / 3.f));
		}
		return x;
	}

	static float u01(uint32_t& r) {
		r ^= r << 13;
		r ^= r >> 17;
		r ^= r << 5;
		return static_cast<float>(r >> 8) * (1.f / 16777216.f);
	}
	static constexpr float kSamplesPerMs = 44.1f;

	/// DECAY's dropout generator, once per sample: irregular sputters, stutter bursts and flickering sags, not synced
	/// to anything, getting denser with the amount. Returns how far the level is dipped (0 = none). After the dying
	/// chip in Seal Eggs' BBD character (also by thisisbribery).
	static float decayDropouts(float amt, State& s) {
		if (s.eventCountdown != 0) {
			s.eventCountdown--;
		}
		else {
			const float meanGap = 700.f * kSamplesPerMs / (1.f + 14.f * amt * amt);
			if (s.eventState == 1) { // end of an "on" segment
				if (s.chops > 1) {   // burst: a short ragged gap, then the next chop
					s.chops--;
					s.eventState = 2;
					s.target = 0.f;
					s.eventCountdown = static_cast<uint32_t>((1.5f + 7.f * u01(s.rng)) * kSamplesPerMs);
				}
				else { // event over: a random gap
					s.chops = 0;
					s.eventState = 0;
					s.target = 0.f;
					s.sag = false;
					s.flicker = 0;
					const float u = u01(s.rng);
					s.eventCountdown = static_cast<uint32_t>(meanGap * (0.08f + 1.84f * u * u));
				}
			}
			else if (s.eventState == 2) { // the next chop of a burst
				s.eventState = 1;
				s.target = 0.7f + 0.3f * u01(s.rng);
				s.eventCountdown = static_cast<uint32_t>((1.5f + 4.5f * u01(s.rng)) * kSamplesPerMs);
			}
			else { // a new event
				const float kind = u01(s.rng);
				s.eventState = 1;
				if (kind < 0.45f) { // sputter: one short dropout
					s.chops = 1;
					s.sag = false;
					s.target = 0.6f + 0.4f * u01(s.rng);
					s.eventCountdown = static_cast<uint32_t>((2.f + 18.f * u01(s.rng)) * kSamplesPerMs);
				}
				else if (kind < 0.8f) { // stutter burst: 2-6 chops
					s.chops = 2 + static_cast<uint8_t>(u01(s.rng) * 4.99f);
					s.sag = false;
					s.target = 0.7f + 0.3f * u01(s.rng);
					s.eventCountdown = static_cast<uint32_t>((1.5f + 4.5f * u01(s.rng)) * kSamplesPerMs);
				}
				else { // sag with flicker
					s.chops = 1;
					s.sag = true;
					s.sagDepth = 0.3f + 0.3f * u01(s.rng);
					s.target = s.sagDepth;
					s.eventCountdown = static_cast<uint32_t>((30.f + 90.f * u01(s.rng)) * kSamplesPerMs);
					s.flicker = static_cast<uint32_t>((2.f + 4.f * u01(s.rng)) * kSamplesPerMs);
				}
			}
		}
		if (s.flicker != 0 && --s.flicker == 0 && s.eventState == 1 && s.sag) {
			const float u = u01(s.rng);
			s.target = std::min(s.sagDepth * (0.3f + 0.7f * u) + (u01(s.rng) < 0.25f ? 0.35f : 0.f), 1.f);
			s.flicker = static_cast<uint32_t>((2.f + 4.f * u01(s.rng)) * kSamplesPerMs);
		}
		s.env += (s.target - s.env) * (s.sag ? 0.0128f : 0.042f);
		return s.env;
	}

	/// DECAY: BBD clock (decimation knob), then the failing chip (bitcrush knob): a level-riding quantiser that the
	/// signal's own 1 kHz band pushes around, and the dropouts.
	static void runDecay(const Config& c, int32_t* buf, size_t numFrames, State& s) {
		const float amt = c.amount;
		const float s2 = amt * (2.f - amt);
		const float wmix = s2;
		const float depth = s2 * 0.999f;
		const float drive = amt * 2.2f;
		const float stepk = 0.002f + 0.12f * amt * amt * amt;
		const float clampk = 1.8f - amt * 0.2f;
		// 2-pole state variable filter around 1 kHz (k = 1.25), for the band that drives the quantiser
		constexpr float g = 0.0715f;
		constexpr float kG = -(1.25f + g);
		constexpr float kH = 1.f / (1.f + g * (g + 1.25f));
		constexpr float kPeakFall = 0.99894f; // about 21 ms
		for (size_t i = 0; i < numFrames; i++) {
			float x[2] = {static_cast<float>(buf[2 * i]) * c.inScale, static_cast<float>(buf[2 * i + 1]) * c.inScale};

			if (c.decimate) {
				s.countdown -= 1.f;
				if (s.countdown <= 0.f) {
					s.countdown += c.period;
					if (s.countdown < 0.f) {
						s.countdown = c.period;
					}
					s.heldL = x[0];
					s.heldR = x[1];
				}
				s.lpL += (s.heldL - s.lpL) * c.lpCoef;
				s.lpR += (s.heldR - s.lpR) * c.lpCoef;
				s.lp2L += (s.lpL - s.lp2L) * c.lpCoef;
				s.lp2R += (s.lpR - s.lp2R) * c.lpCoef;
				x[0] = s.lp2L;
				x[1] = s.lp2R;
			}

			if (amt > 0.f) {
				const float gain = 1.f - depth * decayDropouts(amt, s);
				for (int32_t ch = 0; ch < 2; ch++) {
					const float in = x[ch];
					const float hp = (in + s.svf1[ch] * kG - s.svf2[ch]) * kH;
					const float bp = s.svf1[ch] + hp * g;
					const float lp = s.svf2[ch] + bp * g;
					s.svf1[ch] = 2.f * bp - s.svf1[ch];
					s.svf2[ch] = 2.f * lp - s.svf2[ch];
					float pk = std::max(std::fabs(in), s.peak[ch] * kPeakFall);
					s.peak[ch] = pk;
					float o = 0.f;
					if (pk > 1e-6f) {
						const float lim = clampk * pk;
						const float cl = std::clamp(in + drive * bp, -lim, lim);
						const float stp = stepk * pk;
						o = stp * static_cast<float>(static_cast<int32_t>(cl / stp));
					}
					x[ch] = gain * (in + wmix * (o - in));
				}
			}

			buf[2 * i] = toQ31(x[0] * c.outScale);
			buf[2 * i + 1] = toQ31(x[1] * c.outScale);
		}
	}

	template <CrushType T>
	static void dispatch(const Config& c, int32_t* buf, size_t numFrames, State& s) {
#ifdef DELUGE_CRUSHER_NEON
		if (c.decimate) {
			return runHeld<T>(c, buf, numFrames, s);
		}
		if (c.crush) {
			return runEvery<T>(c, buf, numFrames, s);
		}
#endif
		run<T>(c, buf, numFrames, s);
	}

#ifdef DELUGE_CRUSHER_NEON
	// --- NEON versions of run(): the same sums in the same order, so the same output (bit for bit). Float compares
	// are lane masks (no FPSCR waits). Without decimation every frame is quantised, 4 frames a pass. With it, the
	// clock is worked out a hold at a time: between grabs the countdown only steps down by whole samples, which is
	// exact in float, so the frames to the next grab are ceil(countdown), and only the grab's own step rounds. The
	// held frames in between are then just stores (or VINTAGE's one pole). ---

	using V = float32x4_t;

	/// A float's bits as a signed int: they order the same way as the floats do, as long as one isn't negative, so
	/// compares against a positive constant (or the sign) need no FPSCR wait
	static int32_t bits(float f) { return std::bit_cast<int32_t>(f); }

	/// Stops -ffast-math from merging the countdown's steps into one sum (the scalar code's branches keep them apart,
	/// and the rounding of each step decides which sample is grabbed)
	static float step(float f) {
#if defined(__arm__)
		asm("" : "+t"(f));
#else
		asm("" : "+w"(f));
#endif
		return f;
	}

	static V shapeInV(V x) { // VINTAGE: the scalar shapeIn()
		x = vminq_f32(vmaxq_f32(vmulq_n_f32(x, 0.5f), vdupq_n_f32(-1.f)), vdupq_n_f32(1.f));
		return vmulq_n_f32(vsubq_f32(x, vmulq_n_f32(vmulq_f32(vmulq_f32(x, x), x), 1.f / 3.f)), 2.f);
	}

	static V fastFloorV(V v) {
		int32x4_t i = vcvtq_s32_f32(v);
		return vcvtq_f32_s32(vaddq_s32(i, vreinterpretq_s32_u32(vcltq_f32(v, vcvtq_f32_s32(i)))));
	}

	/// quantise() on 4 lanes. d is the JITTER dither, per lane.
	template <CrushType T>
	static V quantiseV(const Config& c, V x, V d) {
		if constexpr (T == CrushType::ULAW) {
			constexpr float kScale = 8159.f;
			const V bias = vdupq_n_f32(c.muBias);
			V a = vaddq_f32(vmulq_n_f32(vminq_f32(vabsq_f32(x), vdupq_n_f32(8.f)), kScale), bias);
			uint32x4_t e = vandq_u32(vshrq_n_u32(vreinterpretq_u32_f32(a), 23), vdupq_n_u32(0xFF));
			V segment = vreinterpretq_f32_u32(vshlq_n_u32(e, 23));
			V invSegment = vreinterpretq_f32_u32(vshlq_n_u32(vsubq_u32(vdupq_n_u32(254), e), 23));
			V step = vmulq_n_f32(segment, c.muStep);
			V q = vmulq_f32(
			    vaddq_f32(fastFloorV(vmulq_n_f32(vmulq_f32(a, invSegment), c.invMuStep)), vdupq_n_f32(0.5f)), step);
			q = vmulq_n_f32(vmaxq_f32(vsubq_f32(q, bias), vdupq_n_f32(0.f)), 1.f / kScale);
			uint32x4_t signBit = vdupq_n_u32(0x80000000u);
			q = vreinterpretq_f32_u32(vorrq_u32(vbicq_u32(vreinterpretq_u32_f32(q), signBit),
			                                    vandq_u32(vreinterpretq_u32_f32(x), signBit))); // copysign
			return vbslq_f32(vceqq_f32(x, vdupq_n_f32(0.f)), vdupq_n_f32(0.f), q);
		}
		else {
			V v = vmulq_n_f32(vminq_f32(vmaxq_f32(x, vdupq_n_f32(-64.f)), vdupq_n_f32(64.f)), c.invStep);
			v = vaddq_f32(v, vdupq_n_f32(0.5f));
			if constexpr (T == CrushType::JITTER) {
				v = vaddq_f32(v, d);
			}
			return vmulq_n_f32(fastFloorV(v), c.step);
		}
	}

	static int32x4_t toQ31V(V v) {
		return vcvtq_s32_f32(vminq_f32(vmaxq_f32(v, vdupq_n_f32(-2147483520.f)), vdupq_n_f32(2147483520.f)));
	}

	/// No decimation, crush on: every frame quantised
	template <CrushType T>
	[[gnu::noinline]] static void runEvery(const Config& c, int32_t* buf, size_t numFrames, State& s) {
		const size_t numVector = numFrames & ~size_t{3};
		V lastB = vdupq_n_f32(0.f);
		for (size_t i = 0; i < numVector; i += 4) {
			int32_t* p = buf + 2 * i;
			V a = vmulq_n_f32(vcvtq_f32_s32(vld1q_s32(p)), c.inScale);
			V b = vmulq_n_f32(vcvtq_f32_s32(vld1q_s32(p + 4)), c.inScale);
			if constexpr (T == CrushType::VINTAGE) {
				a = shapeInV(a);
				b = shapeInV(b);
			}
			V da = vdupq_n_f32(0.f), db = da;
			if constexpr (T == CrushType::JITTER) {
				// One dither value a frame, in order: noise() four times
				const float d0 = c.dither * noise(s.rng);
				const float d1 = c.dither * noise(s.rng);
				const float d2 = c.dither * noise(s.rng);
				const float d3 = c.dither * noise(s.rng);
				da = vcombine_f32(vdup_n_f32(d0), vdup_n_f32(d1));
				db = vcombine_f32(vdup_n_f32(d2), vdup_n_f32(d3));
			}
			a = quantiseV<T>(c, a, da);
			b = quantiseV<T>(c, b, db);
			lastB = b;
			vst1q_s32(p, toQ31V(vmulq_n_f32(a, c.outScale)));
			vst1q_s32(p + 4, toQ31V(vmulq_n_f32(b, c.outScale)));
		}
		if (numVector != 0) {
			s.heldL = vgetq_lane_f32(lastB, 2);
			s.heldR = vgetq_lane_f32(lastB, 3);
		}
		if (numVector < numFrames) {
			run<T>(c, buf + 2 * numVector, numFrames - numVector, s);
		}
	}

	/// Decimation on: a hold at a time
	template <CrushType T>
	[[gnu::noinline]] static void runHeld(const Config& c, int32_t* buf, size_t numFrames, State& s) {
		float countdown = s.countdown;
		float32x2_t held = vset_lane_f32(s.heldL, vdup_n_f32(s.heldR), 0);
		float32x2_t lp = vset_lane_f32(s.lpL, vdup_n_f32(s.lpR), 0); // VINTAGE
		int32_t* p = buf;
		int32_t* const end = buf + 2 * numFrames;

		auto toQ31Pair = [&](float32x2_t v) {
			v = vmul_n_f32(v, c.outScale);
			return vcvt_s32_f32(vmin_f32(vmax_f32(v, vdup_n_f32(-2147483520.f)), vdup_n_f32(2147483520.f)));
		};
		// n frames of the held value
		auto hold = [&](size_t n) {
			if constexpr (T == CrushType::VINTAGE) {
				for (; n != 0; n--, p += 2) {
					lp = vmla_n_f32(lp, vsub_f32(held, lp), c.lpCoef);
					vst1_s32(p, toQ31Pair(lp));
				}
			}
			else {
				const int32x2_t q = toQ31Pair(held);
				for (; n != 0; n--, p += 2) {
					vst1_s32(p, q);
				}
			}
		};

		while (p != end) {
			const size_t left = (end - p) / 2;
			// Frames to the next grab, counting it: ceil(countdown), at least 1
			size_t n = 1;
			if (bits(countdown) > bits(1.f)) {
				const int32_t whole = static_cast<int32_t>(countdown);
				n = whole + (bits(static_cast<float>(whole)) < bits(countdown));
			}
			if (n > left) {
				hold(left);
				countdown = step(countdown - static_cast<float>(left));
				break;
			}
			hold(n - 1);
			// The grab: the same steps as the scalar code
			countdown = step(step(countdown - static_cast<float>(n - 1)) - 1.f);
			float period = c.period;
			if constexpr (T == CrushType::JITTER) {
				period *= 1.f + c.jitter * noise(s.rng);
			}
			countdown = step(countdown + period);
			if (bits(countdown) < 0) { // < 0 (it's never -0)
				countdown = period;
			}
			float32x2_t x = vmul_n_f32(vcvt_f32_s32(vld1_s32(p)), c.inScale);
			if constexpr (T == CrushType::VINTAGE) {
				x = vget_low_f32(shapeInV(vcombine_f32(x, x)));
			}
			if (c.crush) {
				float d = 0.f;
				if constexpr (T == CrushType::JITTER) {
					d = c.dither * noise(s.rng);
				}
				x = vget_low_f32(quantiseV<T>(c, vcombine_f32(x, x), vdupq_n_f32(d)));
			}
			held = x;
			hold(1);
		}
		s.countdown = countdown;
		s.heldL = vget_lane_f32(held, 0);
		s.heldR = vget_lane_f32(held, 1);
		if constexpr (T == CrushType::VINTAGE) {
			s.lpL = vget_lane_f32(lp, 0);
			s.lpR = vget_lane_f32(lp, 1);
		}
	}
#endif

	template <CrushType T>
	static void run(const Config& c, int32_t* buf, size_t numFrames, State& s) {
		for (size_t i = 0; i < numFrames; i++) {
			float l = shapeIn<T>(static_cast<float>(buf[2 * i]) * c.inScale);
			float r = shapeIn<T>(static_cast<float>(buf[2 * i + 1]) * c.inScale);

			bool grab = true;
			if (c.decimate) {
				s.countdown -= 1.f;
				grab = s.countdown <= 0.f;
				if (grab) {
					float period = c.period;
					if constexpr (T == CrushType::JITTER) {
						period *= 1.f + c.jitter * noise(s.rng);
					}
					s.countdown += period;
					if (s.countdown < 0.f) { // the period got shorter a lot all at once
						s.countdown = period;
					}
				}
			}

			if (grab) {
				if (c.crush) {
					float d = 0.f;
					if constexpr (T == CrushType::JITTER) {
						d = c.dither * noise(s.rng);
					}
					l = quantise<T>(c, l, d);
					r = quantise<T>(c, r, d);
				}
				s.heldL = l;
				s.heldR = r;
			}
			l = s.heldL;
			r = s.heldR;

			if constexpr (T == CrushType::VINTAGE) {
				if (c.decimate) {
					s.lpL += (l - s.lpL) * c.lpCoef;
					s.lpR += (r - s.lpR) * c.lpCoef;
					l = s.lpL;
					r = s.lpR;
				}
			}

			buf[2 * i] = toQ31(l * c.outScale);
			buf[2 * i + 1] = toQ31(r * c.outScale);
		}
	}
};

} // namespace deluge::dsp
