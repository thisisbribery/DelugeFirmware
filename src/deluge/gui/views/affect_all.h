/*
 * Copyright © 2026 the Deluge community.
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

#include "definitions_cxx.hpp"
#include "modulation/params/param.h"
#include "util/containers.h"
#include <array>
#include <cstdint>

class AutoParam;
class Clip;
class InstrumentClip;
class ModelStackWithAutoParam;
class Output;
class Song;
class SoundDrum;

// Affect all: a temp snapshot to push the sound around and then drop back in time.
//
// SHIFT + AFFECT ENTIRE takes the snapshot (AFFECT ENTIRE flashes). SHIFT + AFFECT ENTIRE again (it flashes twice as
// fast) puts everything back where a clip launch would land, or straight away when stopped. Nothing is copied when
// the snapshot is taken: a param is remembered the first time something changes it, so it costs nothing until used.
// One snapshot at a time, in RAM only. Saving while it is on writes the values from before it.
//
// In a clip (synth, MIDI, CV or audio) it covers that clip: everything changed on it goes back.
// In a kit clip the gold knobs and the sound menu also move every sound row by the same amount, each from where it
// was and each on its own engine's control. AFFECT ENTIRE on its own swaps between all voices and the kit's FX.
// In song or arranger view it covers the whole song, and the gold knobs move that control on every track at once:
// a synth's own param, a kit's and an audio track's own FX, a MIDI or CV track's control on that same knob. The
// song's own master FX stay where they are. Changes made inside any clip while it is on go back too.
namespace deluge::affect_all {

class AffectAll {
public:
	/// What a gold knob turn needs from the view
	enum class Knob : uint8_t {
		NOT_OURS, ///< Carry on as normal
		TRACKED,  ///< Remembered: the normal knob move, but never recorded as automation
		DONE,     ///< Affect all made the change itself
	};

	/// SHIFT + AFFECT ENTIRE in a clip view: take the snapshot, or ask to put it back
	void shiftAffectEntirePressed(Clip* clip);
	/// SHIFT + AFFECT ENTIRE in song or arranger view: the whole song
	void shiftAffectEntirePressedInSong();
	/// AFFECT ENTIRE on its own in a kit clip. True if the snapshot covers it, which then swaps all voices / kit FX
	bool affectEntirePressed(InstrumentClip* clip);

	[[nodiscard]] bool isOn() const { return mode_ != Mode::OFF; }
	[[nodiscard]] bool covers(Clip const* clip) const;
	/// Whether the snapshot covers what is on screen: this clip, or with a song snapshot the song view. While it does
	/// the gold knobs are the snapshot's, and scene mode stands down
	[[nodiscard]] bool coversView() const;

	/// A gold knob turned on a param that exists
	Knob modEncoderTurned(ModelStackWithAutoParam* modelStack, int32_t whichModEncoder, int32_t offset);
	/// A gold knob turned in a kit clip with AFFECT ENTIRE on, where the kit's own FX have nothing on that knob (decay
	/// and drive, attack and release, pitch): it moves what each sound row has there instead, every row by the same
	/// number of steps. Snapshot or not. False if that isn't where the knobs are, or no row has anything there
	bool kitKnobOnRows(int32_t whichModEncoder, int32_t offset);
	/// Where that knob sits on the row the kit has selected (or the first with something there), for its LEDs.
	/// kNoKnobPos if kitKnobOnRows would do nothing
	static constexpr int32_t kNoKnobPos = INT32_MIN;
	[[nodiscard]] int32_t kitKnobPosOnRows(int32_t whichModEncoder) const;
	/// The sound menu just set a param from oldValue: in a kit, move the other rows the same way
	void menuValueChanged(ModelStackWithAutoParam const* modelStack, int32_t oldValue);
	/// From AutoParam, as anything the user does is about to change a param: remember where it was
	void paramChanging(ModelStackWithAutoParam const* modelStack, int32_t valueBefore) {
		if (mode_ != Mode::OFF && !busy_) [[unlikely]] {
			remember(modelStack, valueBefore);
		}
	}

	/// From playback, before the clips play a swung tick. Returns the ticks until it next needs one
	int32_t processTick(int64_t swungTick);
	void playbackStopped();

	/// Flash AFFECT ENTIRE while the view is covered by the snapshot. Called after the view sets the mod LEDs
	void refreshLed();

	/// Things going away while a snapshot may still point at them
	void clipGone(Clip* clip);
	void outputGone(Output* output);
	void songGone(Song* song);

	/// Saving: params the snapshot has moved are written as they were before it
	void fileOpened();
	void fileClosed() { fileOpen_ = false; }
	[[nodiscard]] int32_t valueForFile(AutoParam const* param, int32_t currentValue) const {
		return fileOpen_ ? valueBefore(param, currentValue) : currentValue;
	}

private:
	enum class Mode : uint8_t { OFF, CLIP, SONG };

	/// One param the snapshot has touched: on a clip (the track's own, or a kit's FX), or on one sound row of a kit
	/// clip. Holds where it was, so it can go back exactly, and how far past an end affect all has pushed it, so a
	/// track or row pinned at an end keeps its place against the others when you turn back.
	struct Entry {
		Clip* clip;
		Output* output;
		SoundDrum* drum;
		AutoParam const* fileParam;
		int32_t paramId;
		int32_t value;
		int64_t over;
		modulation::params::Kind kind;
	};

	struct Owner {
		Clip* clip;
		SoundDrum* drum;
	};

	[[nodiscard]] bool stillValid() const;
	[[nodiscard]] bool ownerOf(ModelStackWithAutoParam const* modelStack, Owner& owner) const;
	[[nodiscard]] int32_t valueBefore(AutoParam const* param, int32_t currentValue) const;
	void remember(ModelStackWithAutoParam const* modelStack, int32_t valueBefore);
	Entry* entryFor(Owner const& owner, ModelStackWithAutoParam const* modelStack, int32_t valueBefore);
	void moveBy(Entry& entry, ModelStackWithAutoParam* modelStack, int64_t amount);
	void rowKnobTurned(Owner const& owner, ModelStackWithAutoParam* modelStack, int32_t whichModEncoder,
	                   int32_t offset);
	void songKnobTurned(ModelStackWithAutoParam* modelStack, int32_t whichModEncoder, int32_t offset);
	[[nodiscard]] int64_t launchPoint() const;
	void start(Mode mode, Clip* clip);
	void restore();
	void leave();
	void forget();

	Mode mode_ = Mode::OFF;
	bool leaving_ = false;
	bool busy_ = false;
	bool fileOpen_ = false;
	bool affectEntireBefore_ = false;
	bool songAffectEntireForced_ = false; ///< Song view's AFFECT ENTIRE was off: turned on for the snapshot
	Clip* clip_ = nullptr;                ///< The clip covered, in clip mode
	InstrumentClip* kitClip_ = nullptr;   ///< The kit clip whose AFFECT ENTIRE the snapshot turned off, to put back
	Song* song_ = nullptr;
	int64_t restoreAt_ = 0;
	/// Steps each song view knob has been turned since the snapshot, for the display
	std::array<int16_t, kNumModButtons * kNumPhysicalModKnobs> songSteps_{};
	deluge::vector<Entry> snapshot_;
};

extern AffectAll affectAll;

} // namespace deluge::affect_all
