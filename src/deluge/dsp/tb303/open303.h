/*
 * Copyright © 2026 Synthstrom Audible Limited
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
 *
 * Ported from Open303 by Robin Schmidt (https://github.com/RobinSchmidt/Open303), which is released under the MIT
 * license:
 *
 *   Copyright (c) 2009 Robin Schmidt (www.rs-met.com)
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
 *   documentation files (the "Software"), to deal in the Software without restriction, including without limitation
 *   the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and
 *   to permit persons to whom the Software is furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all copies or substantial portions of
 *   the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
 *   THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 *   CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
 *   IN THE SOFTWARE.
 */
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <span>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

// A mono TB-303 voice: Open303's oscillator, filter, envelopes, accent and slide, in single precision. Notes that
// overlap slide, as on Open303 and the 303 itself; a note with velocity 100 or more is accented.
namespace deluge::dsp::tb303 {

// The render loop's arithmetic, without the Cortex-A9's slow paths. A float std::clamp is a compare whose flags go to
// the integer core (vcmp, vmrs), stalling until the compare finishes; a float divide takes 15 cycles. These give the
// same answers (the reciprocal to within a float's rounding) the quick way.

/// x held between lo and hi: NEON's min and max on one lane, as BROPHET does
[[gnu::always_inline]] inline float clampTo(float x, float lo, float hi) {
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), vdup_n_f32(hi)), 0);
#else
	return std::clamp(x, lo, hi);
#endif
}

/// 1 / d: NEON's 8 bit estimate and two Newton steps, which bring it to a float's precision
[[gnu::always_inline]] inline float reciprocal(float d) {
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	const float32x2_t v = vdup_n_f32(d);
	float32x2_t r = vrecpe_f32(v);
	r = vmul_f32(r, vrecps_f32(v, r));
	r = vmul_f32(r, vrecps_f32(v, r));
	return vget_lane_f32(r, 0);
#else
	return 1.f / d;
#endif
}

/// The soft clip the 303's clippers share: tanh-like, x (27 + x^2) / (27 + 9 x^2), flat at +-1 from +-3. x must be in
/// [-3, 3].
[[gnu::always_inline]] inline float rationalClip(float x) {
	const float x2 = x * x;
	return x * (27.f + x2) * reciprocal(27.f + 9.f * x2);
}

/// Float tests done on the bits, in the integer core. A flag from a float compare is a vcmp and vmrs that GCC does
/// again wherever the flag is used, inside the loops too; these it keeps in a register. Exact, NaN aside.
[[gnu::always_inline]] inline int32_t floatBits(float x) {
	return std::bit_cast<int32_t>(x);
}
/// x > 0
[[gnu::always_inline]] inline bool isPositive(float x) {
	return floatBits(x) > 0;
}
/// x == 0 (either sign)
[[gnu::always_inline]] inline bool isZero(float x) {
	return (std::bit_cast<uint32_t>(x) << 1) == 0;
}
/// x < limit, for limit > 0
[[gnu::always_inline]] inline bool isBelow(float x, float limit) {
	return floatBits(x) < floatBits(limit);
}

/// To int32, saturating, as the hardware's float to integer conversion does
[[gnu::always_inline]] inline int32_t toInt32Saturated(float x) {
#if defined(__arm__)
	asm("vcvt.s32.f32 %0, %0" : "+t"(x));
	return std::bit_cast<int32_t>(x);
#elif defined(__aarch64__)
	int32_t out;
	asm("fcvtzs %w0, %s1" : "=r"(out) : "w"(x));
	return out;
#else
	return (int32_t)std::clamp(x, -2147483520.f, 2147483520.f);
#endif
}

/// Band-limited 303 saw and square, one table per octave, shared by every 303 sound
namespace wavetables {
constexpr int32_t kLengthMagnitude = 11;
constexpr int32_t kLength = 1 << kLengthMagnitude;
constexpr int32_t kNumTables = 12;
enum Wave : uint8_t { SAW, SQUARE };
/// Builds the tables the first time (takes a few milliseconds). Call it from outside the audio routine.
void ensureBuilt();
bool built();
const float* get(Wave wave, int32_t table);
} // namespace wavetables

/// The filter models. DIRT is ours rather than Open303's: the TB-303 ladder with a saturating input stage.
enum class FilterMode : uint8_t { CLASSIC, LP18, DIRT };

/// Devil Fish: the accent sweep circuit's speed. NORMAL is the 303's (and Open303's).
enum class SweepSpeed : uint8_t { FAST, NORMAL, SLOW };
/// Devil Fish: the muffler, a clipper after the VCA that leaves the bass alone
enum class Muffler : uint8_t { OFF, SOFT, HARD };

/// The front panel, plus Devil Fish style extras. Times are in ms and amounts in percent, as on Open303.
struct Controls {
	float cutoff = 500.f;    // Hz, 314 to 2394 on the panel
	float resonance = 50.f;  // %
	float envMod = 25.f;     // %
	float decay = 400.f;     // ms, 200 to 2000 on the panel (about 30 to 2800 on the Deluge)
	float accent = 50.f;     // %
	float waveform = 0.f;    // 0 saw to 1 square
	float slideTime = 60.f;  // ms, the time constant of the glide, as Open303 sets it up
	float ampDecay = 1230.f; // ms
	float ampSustain = 0.f;  // 0 to 1
	float drive = 0.f;       // 0 to 1, an overdrive after the filter
	FilterMode filterMode = FilterMode::DIRT;

	// Robin Whittle's Devil Fish mods. Each default is the stock 303.
	float accentDecay = 200.f; // ms, the filter envelope's decay on accented notes
	float softAttack = 0.f;    // ms, the VCA's attack on plain notes (0 = instant)
	float tracking = 0.f;      // Filter key tracking, 1 = the cutoff follows the note an octave per octave
	float filterFm = 0.f;      // Octaves of cutoff per unit of VCA output, either sign
	SweepSpeed sweepSpeed = SweepSpeed::NORMAL;
	bool accentSweep = true;  // The accent sweep circuit in (filter and VCA lift on accents)
	bool hiResonance = false; // Feedback doubled, so the filter self-oscillates
	bool fishRange = false;   // Env mod from zero to 3x and fuller bass (the cutoff range is the caller's)
	Muffler muffler = Muffler::OFF;

	/// How many times over the oscillator, filter and drive run per output sample: 2 or 1 (Open303 ran 4)
	int32_t oversampling = 2;
};

class OnePole {
public:
	enum Mode : uint8_t { HIGHPASS, ALLPASS };
	void setup(Mode mode, float cutoff, float sampleRate);
	[[gnu::always_inline]] inline float process(float in) {
		y1 = b0 * in + b1 * x1 + a1 * y1;
		x1 = in;
		return y1;
	}
	void reset() { x1 = y1 = 0.f; }

private:
	float b0 = 1.f, b1 = 0.f, a1 = 0.f;
	float x1 = 0.f, y1 = 0.f;
};

class Biquad {
public:
	void setupLowpass(float frequency, float q, float sampleRate);
	void setupNotch(float frequency, float bandwidthOctaves, float sampleRate);
	[[gnu::always_inline]] inline float process(float in) {
		float y = b0 * in + b1 * x1 + b2 * x2 + a1 * y1 + a2 * y2;
		x2 = x1;
		x1 = in;
		y2 = y1;
		y1 = y;
		return y;
	}
	void reset() { x1 = x2 = y1 = y2 = 0.f; }

private:
	float b0 = 1.f, b1 = 0.f, b2 = 0.f, a1 = 0.f, a2 = 0.f;
	float x1 = 0.f, x2 = 0.f, y1 = 0.f, y2 = 0.f;
};

/// The 2x decimator's lowpass: a 10th order elliptic to the spec of Open303's 4x one (0.1 dB ripple to 19.9 kHz,
/// 96 dB down from 24 kHz), which is all the half band needs. Split into biquads so it holds up in single precision.
class AntiAliasFilter {
public:
	[[gnu::always_inline]] inline float process(float in) {
		float x = in;
#pragma GCC unroll 5
		for (int32_t s = 0; s < kNumSections; s++) {
			// Transposed direct form II
			const float* c = kSections[s];
			std::array<float, 2>& z = state[s];
			float y = c[0] * x + z[0];
			z[0] = c[1] * x + c[3] * y + z[1];
			z[1] = c[2] * x + c[4] * y;
			x = y;
		}
		return x;
	}
	void reset() { state = {}; }

private:
	static constexpr int32_t kNumSections = 5;
	// b0, b1, b2, -a1, -a2 for each section, from scipy.signal.ellip(10, 0.1, 96, 19869.255, fs=88200, output="sos")
	static constexpr float kSections[kNumSections][5] = {
	    {0.0027827938807907684f, 0.0052355831267349761f, 0.0027827938807907689f, 1.0823603008568117f,
	     -0.33987110827288941f},
	    {1.f, 1.235988887664109f, 1.f, 0.83705509050142057f, -0.5034760784124237f},
	    {1.f, 0.66247475173152548f, 1.f, 0.55470586887303197f, -0.69808653803085274f},
	    {1.f, 0.34482356832549166f, 1.f, 0.36257905143423175f, -0.84718697139064403f},
	    {1.f, 0.21300777179850966f, 1.f, 0.27650982059747592f, -0.95341969281014882f},
	};
	std::array<std::array<float, 2>, kNumSections> state{};
};

// TEST ONLY (the bench's kVar303CheapHalfband, off by default): a cheaper 2x decimator for an ear test. A polyphase
// IIR halfband, two chains of four allpasses, one per oversampled phase (Laurent de Soras' hiir design): flat to
// 18 kHz, -3 dB at 22.05 kHz, 103 dB down from 26.1 kHz, so whatever lands under 18 kHz is as far down as with the
// elliptic. Not the same sound: its phase near the top differs, and 18 to 22 kHz rolls off.
class HalfbandDecimator {
public:
	/// The two oversampled samples, the earlier first, in; one sample out
	[[gnu::always_inline]] inline float process(float x0, float x1) {
		// Each allpass, (c + z^-1) / (1 + c z^-1) at the output rate, as y = c x + k with k = x - c y kept for the next
		// sample: one multiply-add on the chain, the other off it. The later sample takes coefficients 0, 2, 4, 6, the
		// earlier 1, 3, 5, 7, side by side in NEON's two lanes (in d16 to d31, which leaves the scalar maths around it
		// its registers).
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
		float32x2_t v = vset_lane_f32(x0, vdup_n_f32(x1), 1);
#pragma GCC unroll 4
		for (int32_t s = 0; s < kNumStages; s++) {
			const float32x2_t c = vld1_f32(kCoefs[s]);
			const float32x2_t y = vmla_f32(state[s], c, v);
			state[s] = vmls_f32(v, c, y);
			v = y;
		}
		return 0.5f * (vget_lane_f32(v, 0) + vget_lane_f32(v, 1));
#else
		float a = x1;
		float b = x0;
#pragma GCC unroll 4
		for (int32_t s = 0; s < kNumStages; s++) {
			const float ya = kCoefs[s][0] * a + state[s][0];
			state[s][0] = a - kCoefs[s][0] * ya;
			a = ya;
			const float yb = kCoefs[s][1] * b + state[s][1];
			state[s][1] = b - kCoefs[s][1] * yb;
			b = yb;
		}
		return 0.5f * (a + b);
#endif
	}
	void reset() { state = {}; }

private:
	static constexpr int32_t kNumStages = 4;
	// hiir's compute_coefs_spec_order_tbw(8, (26100 - 18000) / 2 / 88200), in pairs: the later sample's, the earlier's
	static constexpr float kCoefs[kNumStages][2] = {
	    {0.037626514021033682f, 0.14025808959464806f},
	    {0.28292026604941256f, 0.43826926324487847f},
	    {0.58653433161680857f, 0.71885551178769624f},
	    {0.83581470660382784f, 0.94476504906938996f},
	};
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	std::array<float32x2_t, kNumStages> state{};
#else
	std::array<std::array<float, 2>, kNumStages> state{};
#endif
};

/// Open303's TeeBeeFilter: a ladder with a highpass in its feedback path. Open303 leaves it linear (its saturation is
/// commented out, as a todo), so DIRT adds one.
class TeeBeeFilter {
public:
	struct Coefficients {
		float b0, a1, k, g;
	};

	void setSampleRate(float sampleRate);
	void setResonance(float percent);
	void setMode(FilterMode mode) { mode_ = mode; }
	/// Shikaka Piranha's high resonance (the Devil Fish's): extra feedback, up to twice as much at the top of the
	/// resonance knob, through its own limiter, so the filter whistles and self-oscillates from the middle frequencies
	/// up at a set level without swamping the note
	void setHot(bool hot) {
		hot_ = hot;
		hotAmount_ = hot ? resonancePos_ * resonancePos_ : 0.f;
	}
	/// A safety limiter in the CLASSIC and LP18 loops, which are linear: on with high resonance or filter FM, where
	/// the feedback could otherwise run away
	void setLimited(bool limited) { limited_ = limited; }
	/// The lowest cutoff the coefficients go to: Open303's 200 Hz, lower on the Devil Fish range
	void setLowestCutoff(float hz) { lowestCutoff_ = hz; }
	FilterMode mode() const { return mode_; }
	Coefficients coefficientsFor(float cutoff) const;

	/// Glides the coefficients from where they are to target over the next numSamples calls to step()
	[[gnu::always_inline]] inline void glideTo(Coefficients const& target, int32_t numSamples) {
		// 1 / numSamples. The control blocks are 4 samples or fewer, so it's from a table (the same values a divide
		// gives, as both round correctly), which saves the A9 a 15 cycle divide every block.
		static constexpr float kInverse[5] = {0.f, 1.f, 1.f / 2.f, 1.f / 3.f, 1.f / 4.f};
		float scale = (numSamples <= 4) ? kInverse[numSamples] : 1.f / (float)numSamples;
		step_ = {(target.b0 - now.b0) * scale, (target.a1 - now.a1) * scale, (target.k - now.k) * scale,
		         (target.g - now.g) * scale};
	}
	/// Like glideTo(), but the first step() lands on first rather than carrying on from where the coefficients are
	[[gnu::always_inline]] inline void jumpTo(Coefficients const& first, Coefficients const& target,
	                                          int32_t numSamples) {
		now = first;
		if (numSamples > 1) {
			glideTo(target, numSamples - 1);
		}
		else {
			step_ = {};
		}
		now = {now.b0 - step_.b0, now.a1 - step_.a1, now.k - step_.k, now.g - step_.g};
	}
	/// Once per output sample, before it's processed
	[[gnu::always_inline]] inline void step() {
		now = {now.b0 + step_.b0, now.a1 + step_.a1, now.k + step_.k, now.g + step_.g};
	}

	/// plain: the caller has checked hot_ and limited_ are both off, so the loop it's in has no branches
	template <FilterMode mode, bool plain = false>
	[[gnu::always_inline]] inline float process(float in) {
		if constexpr (mode == FilterMode::CLASSIC) {
			float feedback = feedbackHighpass.process(now.k * y4);
			if (!plain && hot_) {
				feedback += hotClip(hotAmount_ * feedback, 0.1f);
			}
			float y0 = in - feedback;
			if (!plain && limited_) {
				y0 = hotClip(y0, 2.f);
			}
			y1 += 2.f * now.b0 * (y0 - y1 + y2);
			y2 += now.b0 * (y1 - 2.f * y2 + y3);
			y3 += now.b0 * (y2 - 2.f * y3 + y4);
			y4 += now.b0 * (y3 - 2.f * y4);
			return 2.f * now.g * y4;
		}
		else if constexpr (mode == FilterMode::DIRT) {
			// The classic ladder, with the input and the resonance meeting in a saturating stage, as at a diode
			// ladder's input pair. A plain note sits in the soft part of the curve, and loud resonance squashes and
			// growls instead of ringing clean.
			float feedback = feedbackHighpass.process(now.k * y4);
			float y0 = dirt(0.5f * in - feedback);
			// The extra feedback goes round the saturating stage, so the whistle can't squash the note there
			if (!plain && hot_) {
				y0 -= hotClip(hotAmount_ * feedback, 0.05f);
			}
			y1 += 2.f * now.b0 * (y0 - y1 + y2);
			y2 += now.b0 * (y1 - 2.f * y2 + y3);
			y3 += now.b0 * (y2 - 2.f * y3 + y4);
			y4 += now.b0 * (y3 - 2.f * y4);
			return 4.f * now.g * y4;
		}
		else {
			float feedback = feedbackHighpass.process(now.k * y4);
			if (!plain && hot_) {
				feedback += hotClip(hotAmount_ * feedback, 0.008f);
			}
			float y0 = 0.125f * in - feedback;
			if (!plain && limited_) {
				y0 = hotClip(y0, 0.25f);
			}
			y1 = y0 + now.a1 * (y0 - y1);
			y2 = y1 + now.a1 * (y1 - y2);
			y3 = y2 + now.a1 * (y2 - y3);
			y4 = y3 + now.a1 * (y3 - y4);
			return 8.f * y3;
		}
	}
	void reset();

private:
	/// Cubic soft clip, flat at +-1 from +-1.5, with a little offset for even harmonics (the offset's DC is taken back
	/// out, so silence stays silent)
	[[gnu::always_inline]] static inline float dirt(float x) {
		constexpr float kBias = 0.2f;
		constexpr float kBiasOut = kBias - (4.f / 27.f) * kBias * kBias * kBias;
		x = clampTo(x + kBias, -1.5f, 1.5f);
		return x - (4.f / 27.f) * x * x * x - kBiasOut;
	}

	/// Tanh-like, flat at +-limit from 3 times that. On the extra feedback, its limit sets how loud the
	/// self-oscillation gets: it settles where the limited extra makes up what the normal feedback lacks.
	[[gnu::always_inline]] static inline float hotClip(float x, float limit) {
		return limit * rationalClip(clampTo(x * (1.f / limit), -3.f, 3.f));
	}

	Coefficients now{0.f, 0.f, 0.f, 1.f};
	Coefficients step_{};
	float y1 = 0.f, y2 = 0.f, y3 = 0.f, y4 = 0.f;
	float resonanceSkewed = 0.f;
	float twoPiOverSampleRate = 0.f;
	FilterMode mode_ = FilterMode::DIRT;
	bool hot_ = false;
	bool limited_ = false;
	float hotAmount_ = 0.f;    // The extra feedback, as a share of the normal
	float resonancePos_ = 0.f; // The resonance knob, 0 to 1
	float lowestCutoff_ = 200.f;
	float highestCutoff_ = 20000.f;
	OnePole feedbackHighpass;
};

class Open303 {
public:
	static constexpr float kSampleRate = 44100.f;
	/// Output samples between filter coefficient updates. They glide in between, so the envelope doesn't zipper.
	static constexpr int32_t kControlInterval = 4;

	Open303();

	/// Picks up the latest controls. All act at once, except accent, which acts from the next note.
	void setControls(Controls const& controls);

	void noteOn(int32_t note, int32_t velocity);
	void noteOff(int32_t note);
	void allNotesOff();
	/// Stops dead and clears all state
	void reset();

	/// Semitones added to every note, for the sound's transpose
	/// A note already sounding follows a change, at the slide's speed
	void setPitchOffset(float semitones) {
		if (semitones != pitchOffset) {
			oscFreq *= std::exp(0.057762265046662109f * (semitones - pitchOffset));
			pitchOffset = semitones;
		}
	}

	bool isSounding() const { return sounding; }
	bool isNoteHeld(int32_t note) const {
		for (int32_t i = 0; i < numNotes; i++) {
			if (noteList[i] == note) {
				return true;
			}
		}
		return false;
	}

	/// Adds the voice to a mono q31 buffer, with 1.0 at full scale scaled to gain
	void render(std::span<int32_t> buffer, float gain);

private:
	/// plain: none of drive, clipper, high resonance, filter FM, soft attack or a saw/square blend, so the sample loop
	/// has no branches and the compiler can overlap its long chains of float maths. Same maths, same order.
	/// threePass (TEST ONLY, plain only): the plain loop as three passes over each block, same sound.
	/// cheapHalfband (TEST ONLY, 2x only): the HalfbandDecimator for the elliptic, or crossfading between them.
	template <FilterMode mode, int32_t oversampling, bool plain, bool threePass = false, bool cheapHalfband = false>
	void renderVoice(std::span<int32_t> buffer, float gain);
	template <int32_t oversampling>
	void renderAt(std::span<int32_t> buffer, float gain);
	/// The rate the oscillator, filter and drive run at, from the oversampling setting
	void setOversampling(int32_t oversampling);
	float oversampledRate() const { return kSampleRate * (float)oversampling_; }
	/// setControls(), redoing only the coefficients whose controls changed (all of them if all)
	void applyControls(Controls const& newControls, bool all);
	void triggerNote(int32_t note, bool accent);
	void slideToNote(int32_t note, bool accent);
	void releaseNote();
	void setAccentState(bool accent);
	void calculateEnvModScalerAndOffset();
	void setDrive(float drive);
	/// The overdrive's clipper: a tanh-like soft clip, flat at +-1 from +-3, with an offset for even harmonics (the
	/// offset's DC is taken back out, so silence stays silent)
	[[gnu::always_inline]] static inline float overdrive(float x) {
		constexpr float kBias = 0.2f;
		constexpr float kBiasOut = kBias * (27.f + kBias * kBias) / (27.f + 9.f * kBias * kBias);
		return rationalClip(clampTo(x + kBias, -3.f, 3.f)) - kBiasOut;
	}
	/// The muffler's clipper, on what's left above its bass split. A plain note's top end peaks near 0.9 and an
	/// accent's near 2.8: SOFT rounds off from about 0.6, so it barely touches plain notes and squashes accents, and
	/// HARD squares off at 0.7 for the buzz.
	template <Muffler kind>
	[[gnu::always_inline]] static inline float muffle(float x) {
		if constexpr (kind == Muffler::HARD) {
			return clampTo(x, -0.7f, 0.7f);
		}
		else {
			constexpr float t = 1.2f;
			return t * rationalClip(clampTo(x * (1.f / t), -3.f, 3.f));
		}
	}
	void setBass(bool fish);
	float noteToFrequency(int32_t note) const;

	Controls controls;

	// Notes held, most recent first, for slides back to an earlier note
	static constexpr int32_t kMaxNotes = 16;
	std::array<int8_t, kMaxNotes> noteList{};
	int32_t numNotes = 0;
	int32_t currentNote = -1;

	float pitchOffset = 0.f;
	float oscFreq = 440.f;
	float cutoffNow = 500.f; // The cutoff, glided across each render
	float envScaler = 1.f;
	float envOffset = 0.f;
	float accentGain = 0.f;
	bool accented = false; // The note playing is accented
	bool sounding = false;
	bool filterJump = true; // The next coefficient update jumps rather than glides: a new note, accent or knob move

	// Oscillator: one phase for both waves, in fractions of a cycle
	uint32_t phase = 0;
	uint32_t phaseIncrement = 0;

	// Main envelope: a pure exponential decay
	float mainEnv = 0.f;
	float mainEnvCoeff = 1.f;

	// Amp envelope: Open303's AnalogEnvelope, which with no attack or hold jumps to 1, then decays to the sustain
	// level while the note is held
	float ampEnv = 0.f;
	float ampDecayCoeff = 0.f;
	float ampReleaseCoeff = 1.f;
	float lastAmp = 0.f; // After the declicker
	bool ampAttackPending = false;
	bool ampNoteOn = false;

	// Overdrive: gain in and out, the tone lowpass's coefficient, and the state of the low shelf around the clipper
	// and of the tone lowpass
	float driveIn = 1.f;
	float driveOut = 1.f;
	float driveToneCoeff = 1.f;
	float driveLowIn = 0.f;
	float driveLowOut = 0.f;
	float driveTone = 0.f;

	// Leaky integrators
	float pitchSlew = 440.f;
	float pitchSlewCoeff = 0.f;
	float rc2 = 0.f;
	float rc2Coeff = 0.f;

	// Devil Fish
	float attackRamp = 1.f;    // The soft attack's ramp, 0 to 1
	float attackStep = 0.f;    // Per sample
	float sweepFatigue = 0.f;  // FAST sweep: how worked up it is by recent accents, which makes the next one smaller
	float sweepAmount = 0.f;   // FAST / SLOW sweep: the accent knob at the last accent, so the sweep outlasts it
	float sweepKickNow = 2.f;  // FAST / SLOW sweep: how high this accent charges it
	float fmLast = 0.f;        // The VCA's last output, for the filter FM
	float mufflerLow = 0.f;    // The muffler's bass, which goes round the clipper
	bool fishBass = false;     // The input highpasses are set for the FISH range
	int32_t oversampling_ = 2; // 1 or 2

	TeeBeeFilter filter;
	Biquad ampDeClicker;
	OnePole highpass1, highpass2, allpass;
	Biquad notch;
	AntiAliasFilter antiAlias;

	// TEST ONLY: the bench's cheaper decimator. On, the halfband replaces the elliptic. A switch runs both: the
	// incoming one, from clear, warms up unheard for kHalfbandWarmUp samples, so its start-up ringing has died down,
	// then they crossfade over 64.
	static constexpr float kHalfbandFadeStep = 1.f / 64.f;
	static constexpr int32_t kHalfbandWarmUp = 128;
	HalfbandDecimator halfband;
	float halfbandMix = 0.f;     // 0 the elliptic, 1 the halfband
	int32_t halfbandWarm = 0;    // Samples of warm-up left
	bool halfbandOn = false;     // Where the switch is heading
	bool halfbandFading = false; // Both running
	void resetHalfband() {
		halfband.reset();
		halfbandMix = 0.f;
		halfbandWarm = 0;
		halfbandOn = false;
		halfbandFading = false;
	}
};

} // namespace deluge::dsp::tb303
