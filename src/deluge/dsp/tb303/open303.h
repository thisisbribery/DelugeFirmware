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

#include "dsp/palm_feel.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <span>

// A mono TB-303 voice: Open303's oscillator, filter, envelopes, accent and slide, in single precision. Notes that
// overlap slide, as on Open303 and the 303 itself; a note with velocity 100 or more is accented.
namespace deluge::dsp::tb303 {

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

/// Band-limited 303 saw and square, one table per octave, shared by every 303 sound
namespace wavetables {
constexpr int32_t kLengthMagnitude = 11;
constexpr int32_t kLength = 1 << kLengthMagnitude;
constexpr int32_t kNumTables = 12;
enum Wave : uint8_t { SAW, SQUARE };
/// Builds the tables, and the filters' that go with them, the first time (takes a few milliseconds). Call it from
/// outside the audio routine. squares: 303 V2's squares too.
void ensureBuilt(bool squares = false);
bool built();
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

	/// 303 V2: the same voice with the 303's own output coupling, accent circuit (on SweepSpeed::NORMAL) and square,
	/// after measurements and circuit figures published by the digix0x project, and level made up as the cutoff
	/// closes, an idea from op1-workshop's BLOT. Ours throughout: none of their code or data.
	bool v2 = false;
};

/// The filters after the ladder: columns of what 1.0 in a state or an input adds to four outputs, and to the states
struct OutputFilters {
	std::array<std::array<float, 4>, 4> stateToOut, inToOut, stateToState, inToState;
	std::array<float, 4> stateToOut1; ///< And the same for one sample
	float inToOut1;
	std::array<std::array<float, 4>, 4> stateToState1;
	std::array<float, 4> inToState1;
};

/// Drive and the muffler. The coefficients and gains are in whole numbers, but for the gains in and out.
struct ShaperSetup {
	bool driven = false;
	bool muffled = false;
	bool hard = false;
	bool coupled = false;                           ///< 303 V2: the output coupling goes in front of it
	int32_t couplingLow = 0, biteLow = 0, bite = 0; ///< Its two lowpasses, and how much of the second there is
	float limit = 1.2f;                             ///< The muffler's, which its numbers are in units of
	int32_t driveLow = 0, tone = 0, mufflerLow = 0; ///< Lowpasses
	int32_t biasOut = 0;                            ///< The offset in drive's clipper, as it comes out
	int32_t driveToMuffler = 0;
	int32_t gainBase = 0, gainPerK = 0; ///< The ladder's output gain
	float levelIn = 0.f, levelInFm = 0.f, gainOut = 0.f;
};
struct ShaperState {
	int32_t lowIn = 0, lowOut = 0, tone = 0, muffler = 0;
	int32_t coupling = 0, bite = 0;
};

class Open303 {
public:
	static constexpr float kSampleRate = 44100.f;
	/// Output samples between filter coefficient updates. They glide in between, so the envelope doesn't zipper.
	static constexpr int32_t kControlInterval = 4;

	Open303();

	/// Whether any of the caller's knobs and switches, as it keeps them, has moved since the last call (or this is the
	/// first), which it asks before working out Controls from them
	static constexpr size_t kNumRawControls = 17;
	bool moved(std::array<int32_t, kNumRawControls> const& raw) {
		int32_t difference = static_cast<int32_t>(!rawKnown);
		for (size_t i = 0; i < kNumRawControls; i++) {
			difference |= raw[i] ^ rawControls[i];
		}
		if (difference == 0) [[likely]] {
			return false;
		}
		rawControls = raw;
		rawKnown = true;
		return true;
	}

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

	/// PALM: how heavy the palm is on the string, 0 (off) to 1. Before each render, whether it's moved or not
	void setPalm(float weight) {
		if (floatBits(weight) != floatBits(palm.weight)) [[unlikely]] {
			palm.weight = weight;
			feelPalm();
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
	/// A stretch rendered in one go. The oscillator, the ladder and what follows it each take it in their own pass.
	static constexpr int32_t kStretch = 32;
	/// Table positions for the ladder's coefficients: this many to the octave, with 15 bits below the point
	static constexpr float kPitchScale = 64.f * 32768.f;

	/// The ladder and its feedback, in whole numbers (scaled as LadderScale has it)
	struct Ladder {
		int32_t y1, y2, y3, y4; ///< y1 is half of what it stands for, but on LP18
		int32_t low;            ///< What the highpass in the feedback path takes off
		int32_t b, k;           ///< The coefficients now
	};
	/// What it needs that stays put through a render
	struct LadderSetup {
		int32_t lowCoeff;        ///< The feedback highpass's
		int32_t resonance;       ///< The knob, for the table's k
		int32_t hot;             ///< The extra feedback, into its limiter
		int32_t lowest, highest; ///< Table positions
	};

	/// The cutoff knob's way across a buffer, in octaves
	struct Glide {
		float from = 0.f;
		float linear = 0.f, square = 0.f; ///< In table positions
		float perSample = 0.f;            ///< 0 when it's still
		int32_t done = 0;
	};
	template <int32_t oversampling>
	void renderStretch(int32_t* buffer, int32_t n, float gain, Glide const& glide);
	void envelopes(int32_t n, Glide const& glide, float* amp, int32_t* pitch);
	void oscillator(int32_t* out, int32_t n);
	// Special, Mode and Shaped: a constant, for a loop made for it, or a value
	template <FilterMode mode, int32_t oversampling, typename Special>
	static void runLadder(Special special, Ladder& state, LadderSetup const& setup, const int32_t* pitch,
	                      const int32_t* in, int32_t* out, int32_t* kEnds, int32_t n, bool jump);
	template <int32_t oversampling, typename Mode, typename Shaped>
	void runWithFm(Mode mode, Shaped isShaped, const float* amp, const int32_t* pitch, const int32_t* in,
	               int32_t* buffer, int32_t n, float gain);
	template <int32_t oversampling>
	void shape(int32_t* y, const float* amp, const int32_t* kEnds, int32_t n);
	template <int32_t oversampling>
	void output(const int32_t* in, const float* amp, const int32_t* kEnds, float gainBase, float gainPerK,
	            int32_t* buffer, int32_t n, float gain);
	void clearFilters();
	void setFilterRates();
	void setResonance();
	void setInput();
	void setShaper();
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
	void setBass(bool fish);
	/// 303 V2's output coupling, for the resonance and whether the shaper has it
	void setCoupling();
	const OutputFilters& outputFiltersNow() const;
	float noteToFrequency(int32_t note) const;
	/// A new note under the palm: picked, or slid to
	void pickPalm(bool slide);
	/// The palm as the note playing has it
	void feelPalm();
	struct PalmLines {
		float level = 1.f, levelStep = 0.f; ///< To multiply by, and how that moves each sample
		float pull = 0.f, pullStep = 0.f;
		float dark = 0.f, darkStep = 0.f;
		float dull = 0.f; ///< The cutoff it's pulled toward, in table positions (from 1 Hz)
	};
	PalmLines movePalm(int32_t n);
	/// Whether there's anything for it to do: it's down, or it was and this note hasn't got over it
	bool palmed() const { return isPositive(palm.weight) || floatBits(palm.level) < 0 || isPositive(palm.pull); }

	Controls controls;
	std::array<int32_t, kNumRawControls> rawControls{};
	bool rawKnown = false;

	// Notes held, most recent first, for slides back to an earlier note
	static constexpr int32_t kMaxNotes = 16;
	std::array<int8_t, kMaxNotes> noteList{};
	int32_t numNotes = 0;
	int32_t currentNote = -1;

	float pitchOffset = 0.f;
	float oscFreq = 440.f;
	float cutoffNow = 500.f;        // The cutoff, glided across each render
	float cutoffPitch = 8.9657843f; // log2 of the cutoff knob's
	float envScaler = 1.f;
	float envOffset = 0.f;
	float accentGain = 0.f;
	bool accented = false; // The note playing is accented
	bool sounding = false;
	bool filterJump = true; // The next coefficient update jumps rather than glides: a new note, accent or knob move

	// Oscillator: one phase for both waves, in fractions of a cycle
	uint32_t phase = 0;
	uint32_t phaseIncrement = 0;
	float incrementOf = 0.f; // The pitch and rate it was worked out for
	int32_t incrementRate = 0;
	int32_t sawLevel = 0; // Into the ladder, as it has its numbers
	int32_t squareLevel = 0;
	int32_t inputBias = 0;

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

	// Overdrive: gain in and out. Then what it and the muffler need, and their state
	float driveIn = 1.f;
	float driveOut = 1.f;
	ShaperSetup shaperSetup;
	ShaperState shaperState;

	/// PALM, on top of the 303's own envelopes and knobs, which carry on beneath it: so a slide, which doesn't start
	/// the 303's again, can lift the palm and the note is there
	struct Palm {
		float weight = 0.f; ///< As asked for
		PalmFeel feel;      ///< As this note has it: accents and slides get less
		float level = 0.f;  ///< In octaves (6 dB): 0 at the pick, then down
		float pluck = 1.f;  ///< 1 at the pick, gone in about 20 ms
		float pull = 0.f;   ///< How much of the cutoff above dull is taken off, 0 to 1
		float dark = 0.f;   ///< And how far down it goes as the note dies, in table positions
		bool slid = false;
		bool lifting = false; ///< On its way back up for a slide
	} palm;

	// Leaky integrators
	float pitchSlew = 440.f;
	float pitchSlewCoeff = 0.f;
	float rc2 = 0.f;

	// Devil Fish
	float attackRamp = 1.f;   // The soft attack's ramp, 0 to 1
	float attackStep = 0.f;   // Per sample
	float sweepFatigue = 0.f; // FAST sweep: how worked up it is by recent accents, which makes the next one smaller
	int32_t sinceAccent = 0;  // Samples since it was last worked out
	float sweepAmount = 0.f;  // FAST / SLOW sweep: the accent knob at the last accent, so the sweep outlasts it
	float sweepKickNow = 2.f; // FAST / SLOW sweep: how high this accent charges it
	float fmLast = 0.f;       // The VCA's last output, for the filter FM
	bool fishBass = false;    // The input highpasses are set for the FISH range

	// 303 V2
	OutputFilters couplingFilters{}; ///< Its output's, as the resonance has them
	float accentReach = 0.f;         ///< How far the accent goes into the sweep circuit
	float sweepThrough = 0.f;        ///< How much of it passes the circuit's capacitor by
	float sweepCharge = 0.f;         ///< The capacitor's rates, per sample
	float sweepDrain = 0.f;
	float makeUp = 1.f; ///< The level put back as the cutoff knob closes

	// The envelopes' next four samples, for coefficients these were worked out from
	float mainPowerOf = 0.f;
	float ampPowerOf = 0.f;
	std::array<float, 4> mainPowers{};
	std::array<float, 4> ampPowers{};
	std::array<float, 4> sweepOfMain{}; ///< The NORMAL accent sweep, from the main envelope
	float trackPitch = 0.f;             ///< The filter tracking's log2, for the pitch it was worked out from
	float trackPitchOf = 0.f;

	// The filters
	float resonanceSkewed = 0.f;
	float resonancePos = 0.f; ///< The resonance knob, 0 to 1
	float gainBase = 1.f;     ///< The ladder's output gain, as this and so much of its k
	float gainPerK = 0.f;
	float feedbackHighpassGain = 1.f;
	Ladder ladder{};
	LadderSetup ladderSetup{};
	int32_t inputLow = 0; ///< What the input's highpass takes off
	int32_t inputLowCoeff = 0;
	int32_t oversampling_ = 2; ///< 1 or 2
	std::array<float, 2> declickState{};
	std::array<float, 4> outputState{};    ///< Allpass, highpass and notch
	std::array<float, 8> decimatorState{}; ///< 2x only
};

} // namespace deluge::dsp::tb303
