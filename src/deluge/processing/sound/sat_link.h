/*
 * Copyright © 2026 thisisbribery
 *
 * This file is part of the Bribeluge firmware, built on The Synthstrom Audible Deluge Firmware.
 *
 * This is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

#pragma once

#include <array>
#include <cstdint>
#include <string_view>

/// SYNTH MODE SAT: a synth track whose voices are a part of a hosted FM-1 (drivers/usb/bribe_sat_host.h). The track's
/// notes and knobs go to the part over USB MIDI, its audio comes back down the same cable and is rendered as the
/// sound's, before its effects. Everything here is for the audio routine and the main loop, never an interrupt.
namespace deluge::sat {

constexpr uint8_t kNumParts = 4;
constexpr int32_t kNumPatches = 200;
constexpr uint8_t kPartAuto = 0xFF; ///< The lowest part no other SAT track in the song has, when it's first needed

/// The sound's knobs the part follows. Each at its centre is the patch as it was made
enum class Knob : uint8_t {
	CUTOFF,
	RESONANCE,
	ATTACK,
	DECAY,
	SUSTAIN,
	RELEASE,
	FILTER_ATTACK,
	FILTER_DECAY,
	FILTER_SUSTAIN,
	FILTER_RELEASE,
	GLIDE,
	NUM
};
constexpr size_t kNumKnobs = static_cast<size_t>(Knob::NUM);

/// Whether an FM-1 with its four parts is there
bool linked();

std::string_view patchName(int32_t patch);

/// A SAT sound's side of the link
class State {
public:
	State() = default;
	~State();
	State(const State&) = delete;
	State& operator=(const State&) = delete;

	/// The part it plays, picked now if it has none yet
	uint8_t part();
	[[nodiscard]] uint8_t partAsStored() const { return part_; }
	void setPart(uint8_t part);
	[[nodiscard]] uint8_t patch() const { return patch_; }
	void setPatch(int32_t patch);

	/// Makes the part this sound's, and loads its patch once it's settled on. force: though another sound has the part
	/// (this one's about to play). Returns whether it is this sound's
	bool attach(bool force);
	[[nodiscard]] bool attached() const;

	/// 0 to 127 each, 64 as the patch. Only what changed is sent
	void sendKnobs(const std::array<uint8_t, kNumKnobs>& values);
	/// In semitones
	void sendBend(float semitones);

	void noteOn(int32_t note, int32_t velocity);
	void noteOff(int32_t note);
	[[nodiscard]] bool noteHeld(int32_t note) const;
	void allNotesOff();
	/// Cuts the sound off
	void silence();

	/// Whether there's a note down, one only just sent, or audio from the part still to play
	[[nodiscard]] bool sounding() const;

	// What the knobs' params were before the sound became SAT, for when it stops being one
	std::array<int32_t, kNumKnobs> savedParams{};
	bool haveSavedParams = false;
	uint32_t knobsSentAt = 0;
	int32_t transpose = 0; ///< The sound's, as the notes held now were sent

private:
	[[nodiscard]] bool anyHeld() const { return (held_[0] | held_[1] | held_[2] | held_[3]) != 0; }
	void forget();

	uint8_t part_ = kPartAuto;
	uint8_t patch_ = 0;
	bool patchSent_ = false;
	bool playedLately_ = false;
	uint8_t epoch_ = 0; ///< The link this sound's settings were sent over, 0 none
	std::array<uint8_t, kNumKnobs> knobSent_{};
	int16_t bendSent_ = 0;
	uint32_t patchChangedAt_ = 0;
	uint32_t lastNoteAt_ = 0;
	std::array<uint32_t, 4> held_{};

	friend void routine();
};

/// Main loop: keeps every SAT track's patch loaded on its part before it's needed
void routine();
/// A bit for each part a SAT track has
uint32_t claimedParts();
/// A SAT track was played with no FM-1 there: says so, once
void notePlayedUnlinked();

} // namespace deluge::sat
