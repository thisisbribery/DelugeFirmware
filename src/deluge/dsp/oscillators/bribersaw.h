/*
 * Copyright (c) 2026 thisisbribery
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

// BRIBERSAW: one osc that plays a stack of up to 9 detuned saws, in the Virus Hypersaw / JP-8000 supersaw family,
// with Ripsaw-style super sync.
//
// Each saw is a DPW (differentiated parabolic waveform) saw, which is the plain ramp averaged over a sample: between
// its wraps it is a straight line, and only the one sample a wrap falls in differs. So the stack is not played saw by
// saw: all of it is one line (the sum of the ramps) and a step for each wrap, split over the two samples it touches.
// That costs about the same for 1 saw as for 9. Each buffer starts from the phases again, so nothing drifts, and pitch
// can move every buffer without a click.
//
// It rides on params a plain saw leaves idle, so they are modulatable, automatable and on the pads:
// - DETUNE is the osc's WAVE INDEX: knob bottom = all saws in unison, middle = a chorus (about half a semitone on the
//   outer pair), top = a wall (an octave).
// - SHAPE is the osc's PULSE WIDTH: 0 = saw, top = square (each saw minus itself half a cycle on), every saw together.
// - SHIFT is the osc's FEEDBACK: every saw becomes a slave hard synced to its own detuned master, and SHIFT takes the
//   slaves from the masters' pitch (0, off) up three octaves. Where a master restarts its slave, the slave steps.
// Menu settings:
// - DENSITY (1 to 9 saws): the centre saw, then the sides from the inside out. The stack is scaled by 1 / sqrt(saws),
//   so changing it keeps about the same loudness.
// - WIDTH (0 to 50): the side saws go into two groups that pan apart, keeping the same power on each side.
// - SUB (0 to 50): a saw or square an octave under the centre saw, not synced.
// A note that starts while the CPU is dire plays 3 saws at most.

#pragma once

#include <cstdint>

namespace deluge::dsp {

class Bribersaw {
public:
	static constexpr int32_t kMaxSaws = 9;
	static constexpr int32_t kMaxWidth = 50;
	static constexpr int32_t kMaxSub = 50;

	struct Settings {
		uint32_t phaseIncrement; ///< The centre saw's
		int32_t waveIndex;       ///< The osc's WAVE INDEX final value, -2^30 to 2^30: DETUNE
		uint32_t pulseWidth;     ///< As the stock oscs get it (the PULSE WIDTH final value << 1): SHAPE
		int32_t shift;           ///< The osc's FEEDBACK final value: SHIFT
		int32_t density;         ///< 1 to 9 saws
		int32_t width;           ///< 0 to 50
		int32_t subLevel;        ///< 0 (off) to 50
		bool subSquare;          ///< The sub is a square (else a saw)
	};

	/// Start a note: every saw at retriggerPhase, or (0xFFFFFFFF) each at its own random phase. cheap (the CPU is dire
	/// as the note starts): this note plays 3 saws at most, for its whole length. Decided once per note, never per
	/// render: a sound that changed as the CPU load moved would flutter (it did, with SHIFT dropping out under load and
	/// coming back an eighth of a second later). SHIFT always plays: it's the sound, not a quality setting.
	void start(uint32_t retriggerPhase, bool cheap);

	/// Add numSamples to a mono buffer, at the stock SAW's level times the amplitude, which slides by
	/// amplitudeIncrement each sample. WIDTH is left out
	void renderMono(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
	                int32_t amplitudeIncrement);
	/// The same into an interleaved stereo buffer, spread by WIDTH, each side then times its own amplitude, as Voice
	/// pans the stock oscs
	void renderStereo(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
	                  int32_t amplitudeIncrement, int32_t amplitudeL, int32_t amplitudeR);
	/// For ring mod: write (not add) them, mono, at a fixed level: about 2^29 for a full saw
	void renderPlain(int32_t* out, int32_t numSamples, const Settings& settings);

	/// The outer pair's detune in semitones for a WAVE INDEX final value
	static float detuneSemitones(int32_t waveIndex);
	/// The slaves' pitch ratio to their masters for a FEEDBACK final value: 1 (off) to 8
	static float shiftRatio(int32_t shift);

	/// A note's render is coming up: have what it reads brought into the cache meanwhile
	void fetch() const {
		const auto* at = reinterpret_cast<const char*>(heldAt());
		__builtin_prefetch(at);
		__builtin_prefetch(at + 32);
		__builtin_prefetch(at + 64);
		__builtin_prefetch(at + 96);
	}

private:
	/// The lanes the saws sit in: four for the group WIDTH sends one way, four for the other one, the centre saw, the
	/// sub and two spare
	static constexpr int32_t kLanes = 12;
	static constexpr int32_t kCentre = 8;
	static constexpr int32_t kSub = 9;

	struct Pass;
	void prepare(const Settings& settings);
	void rest(uint32_t increment, float* pitch, float* inverse);
	void syncAll(Pass& pass) const;
	/// Render up to 64 samples of the line, less its amplitude: pass.steps then holds what each adds to the one before
	void draw(Pass& pass, const Settings& settings, bool stereo);
	void hold(uint32_t increment, const Settings& settings, bool stereo);
	void letGo();
	void drawHeld(Pass& pass);
	struct Held;
	[[nodiscard]] Held& held();
	void adopt(const Settings& settings, bool stereo);
	void giveBack();
	template <bool kStereo>
	bool glide(int32_t* out, int32_t numSamples, const Settings& settings, const int32_t* amplitude,
	           const int32_t* amplitudeIncrement);
	template <typename Out>
	void passes(int32_t numSamples, const Settings& settings, bool stereo, Out&& out);

	uint32_t phase_[kLanes]; ///< Signed ramps
	float pitch_[kCentre];   ///< Each side saw's increment over the centre's, 0 for one DENSITY leaves out
	float inverse_[kCentre]; ///< and one over it (or a lot)

	// What the above and these were worked out for: kept while DETUNE, DENSITY, SHIFT and WIDTH stay the same
	int32_t cacheWaveIndex_ = 0;
	int32_t cacheShift_ = 0;
	int32_t shiftAge_ = 0; ///< Samples since
	float ratio_ = 1.f;
	float inverseRatio_ = 1.f;
	int32_t weight_ = 0;   ///< 1 / sqrt(saws), 1 = 2^30
	int32_t near_ = 0;     ///< That times the gain of the group on a side's own side
	int32_t far_ = 0;      ///< and of the other one
	int8_t cacheSaws_ = 0; ///< 0 = nothing kept
	int8_t cacheWidth_ = -1;
	// While the pitch and the settings hold (see hold())
	uint32_t lastPitch_ = 0;        ///< The last render's
	uint32_t heldPitch_ = 0;        ///< 0 = they don't
	int32_t heldSamples_ = 0;       ///< How far they've gone since phase_
	uint32_t heldWrap_[kSub + 2];   ///< When each saw next wraps, the sub, and the other step of a square sub
	uint32_t heldPeriod_[kSub + 2]; ///< and how often
	uint32_t heldLine_[2];
	int32_t heldRise_[2];
	int32_t heldSub_ = 0;
	bool heldSquare_ = false, heldStereo_ = false;
	bool cheap_ = false; ///< This note started with the CPU dire: 3 saws at most
	/// All that glide() needs, on four cache lines of its own (somewhere in here: the pool only aligns to a word or
	/// two), so that a render with no wrap in it only reads the first
	static constexpr int32_t kLine = 32;
	uint8_t heldRoom_[6 * kLine];
	[[nodiscard]] uintptr_t heldAt() const {
		return (reinterpret_cast<uintptr_t>(heldRoom_) + kLine - 1) & ~static_cast<uintptr_t>(kLine - 1);
	}
};

} // namespace deluge::dsp
