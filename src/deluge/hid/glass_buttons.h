/*
 * Glass's row of Deluge buttons (host 03 21): SONG, CLIP, the track types, BACK, UNDO, REDO and SHIFT + SELECT.
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
 * License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later
 * version.
 */

#pragma once
#include <cstdint>

namespace deluge::glass_buttons {

/// As host 03 21 numbers them
enum Id : uint8_t {
	SONG,  ///< The SONG button, from anywhere: open browsers and pickers are backed out of first
	CLIP,  ///< To the current clip's page, from anywhere. In a menu it closes the menu
	SYNTH, ///< The track types: see How
	KIT,
	MIDI,
	CV,
	AUDIO, ///< New tracks only
	BACK,  ///< Out of a menu, browser or picker a level, else to song view. Never undo
	UNDO,  ///< Only with nothing open on top, where the Deluge's BACK is undo
	REDO,
	SELECT, ///< SELECT itself, with SHIFT if `how` is 1
	NUM_IDS,
};

/// What a track type is wanted for. The NEW ones work from anywhere, by way of song view
enum How : uint8_t {
	THIS_TRACK,         ///< Make the clip's track that type, as the button
	THIS_TRACK_TYPES,   ///< SHIFT + the button: synth types or drum machines
	THIS_TRACK_PRESETS, ///< LOAD + the button: its preset browser
	NEW_TRACK,
	NEW_TRACK_TYPES,
	NEW_TRACK_PRESETS,
	NUM_HOWS,
};

/// Press this button next time run() is called
void queue(uint8_t id, uint8_t how);
/// Whether run() has something to do
bool pending();
/// One step, from the UI timer, outside the card routine. Returns whether it wants to run again.
bool run();

/// LEVEL/PAN held + KEYBOARD in song view or the arranger: Glass opens its mixer, or closes it. False if LEVEL/PAN
/// isn't held or no Glass is connected, and KEYBOARD should do what it always does.
bool mixerGesture();

} // namespace deluge::glass_buttons
