/*
 * Copyright © 2026 thisisbribery and the Deluge community.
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
#include "gui/colour/colour.h"
#include "model/song/scene_data.h"
#include "modulation/params/param.h"
#include "util/containers.h"
#include <algorithm>
#include <cstdint>

class AutoParam;
class Clip;
class Deserializer;
class ModelStackWithAutoParam;
class Output;
class Serializer;
class Song;
class SoundDrum;

// Scenes: eight per song, after the Octatrack's.
//
// A scene is a handful of locks: settings held at a value. Two scenes sit on a fader, A on the left end and B on the
// right. With the fader on A every lock in scene A is in force, on B every lock in scene B, and in between each
// setting slides from one to the other. A setting only one of the two scenes has locked slides to where the track
// itself has it. A setting neither has locked is never touched.
//
// A lock belongs to the track, not to a clip: it holds in whichever of the track's clips is playing, and each clip
// keeps its own value underneath for the fader to slide back to. A lock can also sit on one sound row of a kit, or on
// the song's own master FX. While a scene holds a setting it beats that setting's automation.
//
// Hold AFFECT ENTIRE and press SONG for scene mode, in song view or in a clip (as AFFECT ENTIRE + CLIP is LINK). SONG's
// LED pulses in every view while it is on. In song view the audition column becomes the eight scene pads and the top
// gold knob the fader.
//
// With scene mode on the fader blends the A and B scenes, and nothing is written into a scene unless it is held by
// hand: while AFFECT ENTIRE is held, whatever is changed in song view (the song's master FX) or in a clip is locked
// into the focus scene instead of changing the track. A gold knob, a menu, a shortcut pad's setting, a learned MIDI
// knob, Glass. Let AFFECT ENTIRE go and everything edits the track as usual. Not the arranger, performance or
// automation views. Each hold that changed a scene (AFFECT ENTIRE or a scene pad) is one step of the usual undo: BACK
// undoes it, SHIFT + BACK redoes it.
//
// The focus scene is the A or B scene last pressed, wherever the fader is (as the Octatrack's SCENE A and SCENE B
// buttons). A snapshot (SHIFT + AFFECT ENTIRE) on a setting a scene holds moves on top of the scene, so it is always
// heard, and comes back off it. A transpose (master, oscillator, FM modulator) is not a setting a scene can hold, so
// with a scene held its menu locks the pitch setting beside it instead, by as far as the menu was turned.
//   Tap a pad                      an A or B pad: makes it the focus. Any other: onto A (yellow) and the focus.
//   SHIFT + tap a pad              onto B (red) and the focus
//   Hold a pad + turn or edit      lock into that scene, whichever it is
//   Hold a pad + push the knob     take that lock out
//   Hold a pad + a track's mute    lock that track silent in the scene: it fades out towards it
//   Hold a pad + tap another       copy the scene there
//   Hold a pad + SAVE/DELETE       clear the scene. Again brings it back
//   Hold an A or B pad + AFFECT ENTIRE   mute that end of the fader
//   AFFECT ENTIRE + push a knob    take its lock out of the focus scene (SAVE/DELETE in a menu, for the setting there)
// Let AFFECT ENTIRE go untouched and it does its usual job.
// The A and B pads show where the fader is: each brightens as the fader comes its way, full at its end. The focus
// pad flashes twice every second, wherever the fader is (white where it is dim, dark where it is bright). While a scene
// is held a gold knob's LEDs show the lock it is turning, even where the fader is too far off for it to be heard.
//
// It is all saved in the song. Saving writes each held setting as the track has it, not as the fader has it now.
namespace deluge::scenes {

class Scenes {
public:
	[[nodiscard]] bool isOn() const;

	// Song view
	void toggleMode();

	/// AFFECT ENTIRE, before any view sees it: remembers what its press is about to flip
	void affectEntireButton(bool on);
	/// SONG pressed with AFFECT ENTIRE held: scene mode, on and off. True if that is what it was (song view or a
	/// clip view, nothing else open)
	bool songPressedWithAffectEntire();
	/// A scene pad, press or release
	void padAction(int32_t scene, bool on);
	[[nodiscard]] bool padHeld() const { return heldPad_ >= 0; }
	[[nodiscard]] RGB padColour(int32_t scene) const;
	/// With a scene pad held: a track's mute pad locks its level out of that scene, or back in
	void levelLockPressed(Clip* clip);
	/// Whether the held scene has this clip's track locked out
	[[nodiscard]] bool levelLocked(Clip const* clip) const;
	/// With a scene pad held: AFFECT ENTIRE mutes that end of the fader
	void muteHeldScene();
	/// With a scene pad held: SAVE/DELETE clears the scene, or brings it back
	void clearHeldScene();

	// Clip views. AFFECT ENTIRE pressed or released with scene mode on: true if its usual tap should happen now
	bool affectEntireInClip(bool on);
	/// Song view, the same. Song view's AFFECT ENTIRE is on while it is held (the knobs reach the master FX), and goes
	/// back to how it was unless this was a tap
	bool affectEntireInSong(bool on);

	// Undo
	/// A scene's locks being put back as they were (BEFORE) or as they were made (AFTER), by undo or redo
	void undoneOrRedone(Song* song);

	// Gold knobs
	/// A turn before anything else looks at it: true if it was the fader
	bool faderTurned(int32_t whichModEncoder, int32_t offset);
	/// A turn on a param that exists: true if scenes dealt with it (a lock, or a setting a scene holds)
	bool knobTurned(ModelStackWithAutoParam* modelStack, int32_t whichModEncoder, int32_t offset);
	/// A push: true if it took a lock out
	bool knobPushed(int32_t whichModEncoder);
	/// Whether a turn or an edit just now would be locked into a scene: scene mode on, with AFFECT ENTIRE or a scene
	/// pad held
	[[nodiscard]] bool arming() const;
	/// Whether a scene is being held just now: a scene pad in song view, or AFFECT ENTIRE, with scene mode on
	[[nodiscard]] bool holding() const;
	/// With a scene armed: one knob turn on a setting the knob isn't itself pointed at (each row of a kit), locked
	/// without a word. False if no scene is armed
	bool lockTurn(ModelStackWithAutoParam* modelStack, int32_t offset);
	/// With a scene held: take this setting's lock out (the menu's way, where there is no knob to push). False if no
	/// scene is held
	bool removeArmedLock(ModelStackWithAutoParam const* modelStack);
	/// If a scene holds this param: move the track's own value underneath by this much. False if none does
	bool nudgeHeld(AutoParam const* param, int64_t amount);
	/// The same, to a value
	bool setOwn(AutoParam const* param, int32_t value);
	/// A snapshot moving a setting a scene holds: it sounds at this value, on top of the scene, until the snapshot
	/// goes back. The track's own value and the scene's lock both stay as they are. False: no scene holds it
	bool rideTo(AutoParam const* param, int32_t value);
	/// The snapshot has gone: nothing rides on top of a scene any more
	void dropRides();
	/// A sound's tuning (master transpose) is not a setting a scene can hold. With a scene armed, the tuning menu's
	/// edit is locked into the scene on the sound's pitch setting instead, by as far as the menu moved it from the
	/// sound's own tuning. Both in hundredths of a semitone. False: no scene is armed, and the menu sets the tuning as
	/// ever
	bool tuningEdited(ModelStackWithAutoParam* pitch, int32_t ownTuning, int32_t wanted);
	/// What the tuning menu shows: the sound's own tuning, plus the armed scene's lock on its pitch setting
	[[nodiscard]] int32_t tuningShown(ModelStackWithAutoParam const* pitch, int32_t ownTuning);
	/// How far scenes have this param from the track's own value just now. For the 303, which takes its pitch from the
	/// tuning and not from the pitch setting: this is how a scene's pitch lock reaches it
	[[nodiscard]] int32_t shiftOn(AutoParam const* param) const {
		if (held_.empty()) [[likely]] {
			return 0;
		}
		Held const* held = findByParam(param);
		if (held == nullptr) {
			return 0;
		}
		int64_t shift = static_cast<int64_t>(held->applied) - held->base;
		return static_cast<int32_t>(std::clamp<int64_t>(shift, INT32_MIN, INT32_MAX));
	}
	/// The track's own value for this param: what sits underneath if a scene holds it, else what it is now
	[[nodiscard]] int32_t ownValue(AutoParam const* param, int32_t currentValue) const {
		if (held_.empty()) [[likely]] {
			return currentValue;
		}
		Held const* held = findByParam(param);
		return (held != nullptr) ? held->base : currentValue;
	}
	/// The value a gold knob's LEDs should show for this setting: the armed scene's lock on it, if it has one
	int32_t valueOnKnob(ModelStackWithAutoParam const* modelStack, int32_t value);
	/// Whether this knob is the fader just now, for its level LEDs
	[[nodiscard]] bool faderIsOnKnob(int32_t whichModEncoder) const;
	[[nodiscard]] int32_t faderPos() const;

	// From AutoParam
	/// Anything the user sets by another route (menu, shortcut pad, MIDI, Glass). With a scene held (a scene pad, or
	/// AFFECT ENTIRE), it is a lock into that scene. Otherwise, if a scene holds the setting, the new value is the
	/// track's own. Either way what should really be set is where the fader puts it: returns that
	int32_t userSetting(ModelStackWithAutoParam const* modelStack, int32_t newValue) {
		tookEdit_ = false;
		if (busy_ || (held_.empty() && !arming())) [[likely]] {
			return newValue;
		}
		return settingChanged(modelStack, newValue);
	}
	/// Whether scenes took the edit userSetting was last given (a lock, or a setting a scene holds): LINK leaves it
	/// alone, as a lock already holds in every clip of the track
	[[nodiscard]] bool tookEdit() const { return tookEdit_; }
	/// Whether a scene is holding this param just now: its automation waits
	[[nodiscard]] bool holds(AutoParam const* param) const {
		if (held_.empty()) [[likely]] {
			return false;
		}
		return findByParam(param) != nullptr;
	}

	// Saving
	void fileOpened();
	void fileClosed() { fileOpen_ = false; }
	[[nodiscard]] int32_t valueForFile(AutoParam const* param, int32_t currentValue) const {
		if (!fileOpen_) [[likely]] {
			return currentValue;
		}
		Held const* held = findByParam(param);
		return (held != nullptr) ? held->base : currentValue;
	}
	void writeAttributesToFile(Serializer& writer, Song* song);
	void writeLocksToFile(Serializer& writer, Song* song);
	bool readAttributeFromFile(Deserializer& reader, Song* song, char const* tagName);
	void readLocksFromFile(Deserializer& reader, Song* song);
	/// At the end of loading a song: find the tracks and rows its locks were saved against
	void resolveAfterLoad(Song* song);

	// Things coming and going
	void clipGone(Clip* clip);
	void outputGone(Output* output);
	void songGone(Song* song);
	void songBecameCurrent();
	/// A track is being given another instrument: its locks go with it where they still mean something
	void outputReplaced(Song* song, Output* oldOutput, Output* newOutput);
	/// Every few ms from the UI: catches up with a new song, new clips, deleted tracks
	void routine();

private:
	/// One param a scene is holding just now, in one clip (or the song). Remembers the clip's own value underneath
	struct Held {
		Clip* clip;       ///< nullptr: the song's own params
		Output* output;   ///< nullptr: the song's own params
		SoundDrum* drum;  ///< A kit's sound row, else nullptr
		AutoParam* param; ///< Only ever compared, never used: it can go stale
		int32_t paramId;
		int32_t base;    ///< The clip's own value: what is saved, and what the fader slides back to
		int32_t applied; ///< What scenes last set it to
		int32_t a;
		int32_t b;
		modulation::params::Kind kind;
		bool hasA;
		bool hasB;
		bool stale;
		int64_t ride; ///< A snapshot's move, on top of where the fader puts it. Gone when the snapshot goes back
	};

	struct Target {
		Clip* clip;
		Output* output;
		SoundDrum* drum;
		int32_t paramId;
		modulation::params::Kind kind;
	};

	[[nodiscard]] Held const* findByParam(AutoParam const* param) const {
		for (Held const& held : held_) {
			if (held.param == param) {
				return &held;
			}
		}
		return nullptr;
	}
	enum class LockResult : uint8_t { OK, FULL, CANT };
	int32_t settingChanged(ModelStackWithAutoParam const* modelStack, int32_t newValue);
	LockResult setLock(int32_t scene, Target const& target, AutoParam const* param, int32_t value);
	bool lockFromKnob(int32_t scene, ModelStackWithAutoParam* modelStack, Target const& target, int32_t offset,
	                  bool quiet, int32_t& newKnobPos);
	void lockGestureUsed();
	[[nodiscard]] bool targetOf(ModelStackWithAutoParam const* modelStack, Target& target) const;
	Held* heldFor(Target const& target);
	[[nodiscard]] int32_t blend(Held const& held) const;
	void write(Held& held, int32_t value);
	void applyAll();
	void rebuild();
	void ensureFresh();
	void touch(Clip* clip, Lock const& lock, bool sideB);
	void markScene(int32_t scene, bool sideB);
	void dropDeadLocks();
	Lock* findLock(int32_t scene, Target const& target);
	bool removeLock(int32_t scene, Target const& target);
	[[nodiscard]] int32_t armedScene() const;
	[[nodiscard]] int32_t heldScene() const;
	void tapped(int32_t scene, bool shift);
	void pulseLed();
	[[nodiscard]] int32_t editScene(bool& sideB) const;
	void assign(int32_t scene, bool sideB);
	void showFader();
	void redraw();
	void padDown(int32_t scene);
	void padUp();
	void sayMode();
	/// Undo: a scene is about to change. Remembers its locks as they are, once per hold
	void beginEdit(int32_t scene);
	/// Undo: the hold is over. If the scene changed, it goes into the undo history as one step
	void commitEdit();
	/// Every list of locks kept outside the song (clear's own undo, the undo history), for tracks that go or change
	template <typename F>
	void forEachKeptList(F&& f);

	deluge::vector<Held> held_;
	deluge::vector<Lock> undo_; ///< The scene SAVE/DELETE last cleared
	int8_t undoScene_ = kNoScene;
	int8_t heldPad_ = -1;
	bool padUsed_ = false; ///< The held pad did something: letting go won't put it on the fader
	bool padShift_ = false;
	bool songAffectEntireForced_ = false; ///< Song view's AFFECT ENTIRE was off: on while a pad is held, for the knobs
	bool affectEntireUsed_ = false;
	bool affectEntireArmed_ = false;
	Clip* pressClip_ = nullptr;          ///< AFFECT ENTIRE's press: the clip on screen, if one was
	bool pressKnown_ = false;            ///< AFFECT ENTIRE is down, and how things stood as it went down is below
	bool pressClipAffectEntire_ = false; ///< That clip's AFFECT ENTIRE before the press (a kit's flips on it)
	bool pressSongAffectEntire_ = false; ///< The song's, likewise
	bool dirty_ = false;                 ///< The song's clips or tracks have changed under the held table
	bool busy_ = false;
	bool fileOpen_ = false;
	bool tookEdit_ = false;
	bool ledOpposite_ = false;           ///< SONG's LED is in the short half of its pulse, the other way from usual
	bool songHoldKnown_ = false;         ///< Song view: an AFFECT ENTIRE hold is under way
	bool songHoldBefore_ = false;        ///< Song view's AFFECT ENTIRE before that hold
	int8_t pendingScene_ = kNoScene;     ///< Undo: the scene this hold is changing
	deluge::vector<Lock> pendingBefore_; ///< Undo: its locks before the hold
	int32_t clipCount_ = 0;
};

extern Scenes scenes;

} // namespace deluge::scenes
