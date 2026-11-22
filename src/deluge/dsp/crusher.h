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
	DATA,    // corrupted 16-bit words: bit rot, stalls, flipped bits, lost signs, swapped bytes
	NUM_TYPES,
};

inline constexpr const char* kCrushTypeNames[] = {"classic", "hard", "vintage", "ulaw", "jitter", "decay", "data"};
static_assert(std::size(kCrushTypeNames) == static_cast<size_t>(CrushType::NUM_TYPES));

inline const char* crushTypeToString(CrushType type) {
	return kCrushTypeNames[static_cast<size_t>(type)];
}
inline CrushType stringToCrushType(const char* string) {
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
		// DECAY and DATA: the event generator (dropouts / corruption bursts)
		uint32_t eventCountdown = 0;
		uint8_t eventState = 0; // DECAY: 0 idle, 1 on, 2 off between chops. DATA: the burst kind, 0 = none
		bool sag = false;
		uint8_t chops = 0;
		uint32_t flicker = 0;
		float sagDepth = 0.f, target = 0.f, env = 0.f;
		// DECAY: the tone path's filter and peak followers, and the clock's smoothing poles
		float svf1[2] = {}, svf2[2] = {}, peak[2] = {};
		float lp2L = 0.f, lp2R = 0.f;
		// DATA: words while stalled, the rot mask
		int32_t stallL = 0, stallR = 0;
		uint32_t rotMask = 0;
		uint32_t rotCountdown = 0;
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
		float amount = 0.f;   // DECAY / DATA: the bitcrush knob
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
		if (type == CrushType::DECAY || type == CrushType::DATA) {
			c.amount = crush ? crushKnob : 0.f;
		}
		if (type == CrushType::DECAY) {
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
			return run<CrushType::VINTAGE>(c, interleaved, numFrames, s);
		case CrushType::ULAW:
			return run<CrushType::ULAW>(c, interleaved, numFrames, s);
		case CrushType::JITTER:
			return run<CrushType::JITTER>(c, interleaved, numFrames, s);
		case CrushType::DECAY:
			return runDecay(c, interleaved, numFrames, s);
		case CrushType::DATA:
			return runData(c, interleaved, numFrames, s);
		default:
			return run<CrushType::HARD>(c, interleaved, numFrames, s);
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

	/// DATA: the signal as 16-bit words (normal peak = half scale), read at the decimation clock and damaged by
	/// the bitcrush knob: low bits rot (in proportion to the level, so silence stays silent), and bursts of stalled
	/// words, flipped high bits, lost signs and byte-swapped words get more frequent and longer.
	enum DataBurst : uint8_t { NONE, STALL, FLIP, RECTIFY, SWAP };

	/// rot: how many low bits rot; top: the highest bit the signal's level reaches
	static int32_t dataCorrupt(int32_t w, int32_t rot, int32_t top, uint8_t burst, State& s) {
		// rot: XOR the low bits with a mask that changes every few ms
		if (rot > 0) {
			w ^= static_cast<int32_t>(s.rotMask & ((1u << rot) - 1u));
		}
		switch (burst) {
		case FLIP: // flips one of the four bits just under the level's top bit (so silence stays silent)
			if (top >= 4 && u01(s.rng) < 0.3f) {
				const int32_t bit = std::min<int32_t>(top - 3 + static_cast<int32_t>(u01(s.rng) * 3.99f), 14);
				w ^= 1 << bit;
			}
			break;
		case RECTIFY:
			w = std::abs(w);
			break;
		case SWAP: {
			const uint16_t u = static_cast<uint16_t>(w);
			w = static_cast<int16_t>(static_cast<uint16_t>((u << 8) | (u >> 8)));
			break;
		}
		default:
			break;
		}
		return std::clamp<int32_t>(w, -32768, 32767);
	}

	static void runData(const Config& c, int32_t* buf, size_t numFrames, State& s) {
		const float amt = c.amount;
		for (size_t i = 0; i < numFrames; i++) {
			const float l = static_cast<float>(buf[2 * i]) * c.inScale;
			const float r = static_cast<float>(buf[2 * i + 1]) * c.inScale;

			bool grab = true;
			if (c.decimate) {
				s.countdown -= 1.f;
				grab = s.countdown <= 0.f;
				if (grab) {
					s.countdown += c.period;
					if (s.countdown < 0.f) {
						s.countdown = c.period;
					}
				}
			}

			// the burst generator runs in real time, whatever the clock
			uint8_t burst = NONE;
			if (amt > 0.f) {
				if (s.eventCountdown != 0) {
					s.eventCountdown--;
					burst = s.eventState;
				}
				else if (s.eventState != NONE) { // burst over: a random gap
					s.eventState = NONE;
					const float u = u01(s.rng);
					s.eventCountdown = static_cast<uint32_t>(700.f * kSamplesPerMs / (1.f + 14.f * amt * amt)
					                                         * (0.08f + 1.84f * u * u));
				}
				else { // a new burst, longer with the amount
					const float kind = u01(s.rng);
					const float len = 0.3f + 0.7f * amt;
					if (kind < 0.35f) {
						s.eventState = STALL;
						s.eventCountdown = static_cast<uint32_t>((1.f + 39.f * u01(s.rng)) * len * kSamplesPerMs);
						s.stallL = s.stallR = INT32_MIN; // take the next word
					}
					else if (kind < 0.65f || amt < 0.4f) {
						s.eventState = FLIP;
						s.eventCountdown = static_cast<uint32_t>((2.f + 28.f * u01(s.rng)) * len * kSamplesPerMs);
					}
					else if (kind < 0.85f) {
						s.eventState = RECTIFY;
						s.eventCountdown = static_cast<uint32_t>((5.f + 55.f * u01(s.rng)) * len * kSamplesPerMs);
					}
					else {
						s.eventState = SWAP;
						s.eventCountdown = static_cast<uint32_t>((0.5f + 3.5f * u01(s.rng)) * len * kSamplesPerMs);
					}
					burst = s.eventState;
				}
				if (s.rotCountdown == 0) {
					s.rotMask = static_cast<uint32_t>(u01(s.rng) * 65535.f);
					s.rotCountdown = static_cast<uint32_t>((2.f + 6.f * u01(s.rng)) * kSamplesPerMs);
				}
				s.rotCountdown--;
			}

			if (grab) {
				int32_t w[2] = {static_cast<int32_t>(std::clamp(l * 16384.f, -32768.f, 32767.f)),
				                static_cast<int32_t>(std::clamp(r * 16384.f, -32768.f, 32767.f))};
				if (amt > 0.f) {
					// how many low bits rot: from 1/32 of the level up to 1/4 of it
					const float pk = std::max(std::fabs(l), std::fabs(r)) * 16384.f;
					s.env = std::max(pk, s.env * 0.9995f);
					const int32_t level = static_cast<int32_t>(s.env);
					const int32_t top = level > 0 ? 31 - std::countl_zero(static_cast<uint32_t>(level)) : -1;
					const int32_t rot = top - 6 + static_cast<int32_t>(4.f * amt);
					for (int32_t ch = 0; ch < 2; ch++) {
						if (burst == STALL) {
							int32_t& held = ch == 0 ? s.stallL : s.stallR;
							if (held == INT32_MIN) {
								held = w[ch];
							}
							w[ch] = held;
						}
						else {
							w[ch] = dataCorrupt(w[ch], rot, top, burst, s);
						}
					}
				}
				s.heldL = static_cast<float>(w[0]) * (1.f / 16384.f);
				s.heldR = static_cast<float>(w[1]) * (1.f / 16384.f);
			}
			buf[2 * i] = toQ31(s.heldL * c.outScale);
			buf[2 * i + 1] = toQ31(s.heldR * c.outScale);
		}
	}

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
