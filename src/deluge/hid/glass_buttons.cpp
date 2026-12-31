/*
 * Glass's row of Deluge buttons. See glass_buttons.h.
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
 * License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later
 * version.
 */

#include "hid/glass_buttons.h"
#include "definitions_cxx.hpp"
#include "gui/l10n/l10n.h"
#include "gui/ui/audio_recorder.h"
#include "gui/ui/keyboard/keyboard_screen.h"
#include "gui/ui/load/load_instrument_preset_ui.h"
#include "gui/ui/load/load_song_ui.h"
#include "gui/ui/sound_editor.h"
#include "gui/ui/ui.h"
#include "gui/views/arranger_view.h"
#include "gui/views/audio_clip_view.h"
#include "gui/views/automation_view.h"
#include "gui/views/instrument_clip_view.h"
#include "gui/views/performance_view.h"
#include "gui/views/session_view.h"
#include "gui/views/view.h"
#include "hid/button.h"
#include "hid/buttons.h"
#include "hid/display/display.h"
#include "hid/hid_sysex.h"
#include "model/clip/clip.h"
#include "model/clip/clip_instance.h"
#include "model/clip/instrument_clip.h"
#include "model/instrument/instrument.h"
#include "model/output.h"
#include "model/song/song.h"
#include "playback/playback_handler.h"

namespace deluge::glass_buttons {
namespace {

namespace button = deluge::hid::button;

int32_t goal = -1;  ///< The Id being carried out, or -1
uint8_t how = 0;    ///< See How
int32_t settle = 0; ///< Runs to let a new clip's page settle (and Glass hear of it) before opening something on it
bool closedSomething = false; ///< A menu, browser or picker was closed on the way
int32_t waits = 0;            ///< Runs spent waiting for the Deluge to finish something (20 ms each)
int32_t steps = 0;            ///< Buttons pressed on the way
bool down = false;            ///< `held` is pressed, to be let go on the next run, like a finger
deluge::hid::Button held = button::BACK;

constexpr int32_t kMaxWaits = 100; ///< 2 s
constexpr int32_t kMaxSteps = 16;  ///< Browsers go up a folder per BACK
constexpr int32_t kSettle = 6;

/// Press a button. False if the card is busy: try again.
PLACE_SDRAM_TEXT bool press(deluge::hid::Button b, bool shift = false) {
	// Someone holding the real SHIFT (or a sticky one) keeps it
	const bool addShift = shift && !Buttons::isShiftButtonPressed();
	if (addShift) {
		Buttons::buttonAction(button::SHIFT, true, false);
	}
	const ActionResult result = Buttons::buttonAction(b, true, false);
	if (addShift) {
		Buttons::ignoreCurrentShiftForSticky();
		Buttons::buttonAction(button::SHIFT, false, false);
	}
	if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
		return false;
	}
	held = b;
	down = true;
	return true;
}

/// Press, and that's the job done. If the card is busy it stays the goal.
PLACE_SDRAM_TEXT void pressLast(deluge::hid::Button b, bool shift = false) {
	const int32_t was = goal;
	goal = -1; // First: the press can load from the card, which runs the UI timers
	if (!press(b, shift)) {
		goal = was;
	}
}

/// The arranger's instance of a clip, opened as a tap on it would. False if the arranger doesn't have it.
PLACE_SDRAM_TEXT bool openInArranger(Clip const* clip) {
	for (Output* o = currentSong->firstOutput; o != nullptr; o = o->next) {
		for (int32_t k = 0; k < o->clipInstances.getNumElements(); k++) {
			ClipInstance* instance = o->clipInstances.getElement(k);
			if (instance->clip == clip) {
				arrangerView.openClipInstance(o, instance);
				return true;
			}
		}
	}
	return false;
}

PLACE_SDRAM_TEXT void goToClip(UI* root) {
	Clip* clip = getCurrentClip();
	if (root == &performanceView) {
		press(button::KEYBOARD); // Back to song view or the arranger, and on from there
	}
	else if (root == &sessionView || root == &arrangerView) {
		if (clip == nullptr || playbackHandler.recording == RecordingMode::ARRANGEMENT) {
			goal = -1; // Nothing to open, or the Deluge's own CLIP would refuse too
		}
		else if (root == &sessionView) {
			pressLast(button::CLIP_VIEW);
		}
		else if (openInArranger(clip)) {
			goal = -1;
		}
		else {
			press(button::SESSION_VIEW); // A clip only song view has: go through there
		}
	}
	else if (root == &automationView && automationView.onArrangerView) {
		press(button::CLIP_VIEW); // To the arranger, and on from there
	}
	else if (closedSomething) {
		goal = -1; // The menu is closed and its clip is there, in the view it was in
	}
	else if (root == &keyboardScreen) {
		pressLast(button::KEYBOARD);
	}
	else if (root == &automationView) {
		pressLast(button::CLIP_VIEW);
	}
	else {
		goal = -1; // Already on the clip's steps
	}
}

constexpr OutputType kTypes[] = {OutputType::SYNTH, OutputType::KIT, OutputType::MIDI_OUT, OutputType::CV,
                                 OutputType::AUDIO};
constexpr deluge::hid::Button kButtons[] = {button::SYNTH, button::KIT, button::MIDI, button::CV};

/// A new track, made in song view, and then its picker or presets if that's what was asked for
PLACE_SDRAM_TEXT void newTrack(UI* root) {
	if (root == &sessionView) {
		const int32_t was = goal;
		goal = -1; // First: making a track loads from the card, which runs the UI timers
		if (sessionView.createTrackAndOpen(kTypes[was - SYNTH]) && how != NEW_TRACK && goal < 0) {
			goal = was;
			how = how == NEW_TRACK_TYPES ? THIS_TRACK_TYPES : THIS_TRACK_PRESETS;
			settle = kSettle;
		}
	}
	else if (root == &performanceView) {
		press(button::KEYBOARD);
	}
	else if (root == &automationView && automationView.onArrangerView) {
		press(button::CLIP_VIEW);
	}
	else {
		press(button::SESSION_VIEW); // From a clip the arranger opened: to the arranger, and on from there
	}
}

/// The preset browser for this clip's track, as LOAD + the button, or why not
PLACE_SDRAM_TEXT void openPresets(InstrumentClip* clip, OutputType type) {
	Output* output = clip->output;
	if (output->type != type && (output->type == OutputType::KIT || type == OutputType::KIT)
	    && (!clip->isEmpty() || !output->isEmpty())) {
		display->displayPopup(l10n::get(l10n::String::STRING_FOR_CANT_CONVERT_TYPE));
		return;
	}
	loadInstrumentPresetUI.setupLoadInstrument(type, static_cast<Instrument*>(output), clip);
	openUI(&loadInstrumentPresetUI);
}

PLACE_SDRAM_TEXT void trackType(UI* root) {
	if (how >= NEW_TRACK) {
		newTrack(root);
		return;
	}
	const int32_t which = goal - SYNTH;
	Clip* clip = getCurrentClip();
	const bool inClip = clip != nullptr
	                    && (root == &instrumentClipView || root == &keyboardScreen || root == &audioClipView
	                        || (root == &automationView && !automationView.onArrangerView));
	if (!inClip || goal == AUDIO) {
		goal = -1;
	}
	else if (clip->type == ClipType::AUDIO) {
		goal = -1;
		display->displayPopup(l10n::get(l10n::String::STRING_FOR_CANT_CONVERT_TYPE));
	}
	else if (how == THIS_TRACK_PRESETS && goal <= KIT) {
		goal = -1;
		openPresets(static_cast<InstrumentClip*>(clip), kTypes[which]);
	}
	else {
		pressLast(kButtons[which], how == THIS_TRACK_TYPES);
	}
}
} // namespace

PLACE_SDRAM_TEXT void queue(uint8_t id, uint8_t how_) {
	if (id >= NUM_IDS || how_ >= NUM_HOWS) {
		return;
	}
	goal = id;
	how = how_;
	settle = 0;
	closedSomething = false;
	waits = 0;
	steps = 0;
}

bool pending() {
	return goal >= 0 || down;
}

PLACE_SDRAM_TEXT bool run() {
	if (down) {
		if (Buttons::buttonAction(held, false, false) == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
			return true;
		}
		down = false;
		return goal >= 0;
	}
	if (goal < 0) {
		return false;
	}
	UI* root = getRootUI();
	UI* now = getCurrentUI();
	if (currentSong == nullptr || root == nullptr || now == nullptr || steps >= kMaxSteps) {
		goal = -1;
		return false;
	}
	if (goal == SELECT) {
		pressLast(button::SELECT_ENC, how == 1);
		return pending();
	}
	if (goal == UNDO || goal == REDO) {
		if (now == root) {
			pressLast(button::BACK, goal == REDO);
		}
		else {
			goal = -1; // BACK would close what's open instead
		}
		return pending();
	}
	if (goal == BACK) {
		if (now != root) {
			pressLast(button::BACK);
			return pending();
		}
		goal = root == &sessionView ? -1 : SONG;
		if (goal < 0) {
			return false;
		}
	}
	// Mid animation, a pad held, a song loading: wait for it, a while
	if (currentUIMode != UI_MODE_NONE || loadSongUI.isLoadingSong()) {
		if (++waits > kMaxWaits) {
			goal = -1;
		}
		return pending();
	}
	if (now == &audioRecorder) {
		goal = -1; // Any button there ends the recording
		return false;
	}
	if (settle > 0) {
		settle--;
		return true;
	}
	steps++;
	if (now != root && now != &soundEditor) {
		closedSomething = true;
		press(button::BACK); // A browser, a picker, the waveform...: out of it, a level at a time
	}
	else if (goal == SONG) {
		pressLast(root == &performanceView ? button::KEYBOARD : button::SESSION_VIEW);
	}
	else if (now == &soundEditor) {
		closedSomething = true;
		soundEditor.exitCompletely();
	}
	else if (goal == CLIP) {
		goToClip(root);
	}
	else {
		trackType(root);
	}
	return pending();
}

PLACE_SDRAM_TEXT bool mixerGesture() {
	if (!Buttons::isButtonPressed(button::fromXY(modButtonX[0], modButtonY[0])) || !HIDSysex::glassConnected()) {
		return false;
	}
	const bool open = HIDSysex::toggleGlassMixer();
	if (display->haveOLED()) {
		display->displayPopup(open ? "Glass mixer" : "Glass song");
	}
	else {
		display->displayPopup(open ? "MIX" : "SONG");
	}
	view.undoVUMeterToggle(); // LEVEL/PAN was the start of this, not a tap for the VU meter
	view.stopModButtonBlink();
	return true;
}

} // namespace deluge::glass_buttons
