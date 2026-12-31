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
 */

#pragma once

#include "model/drum/drum.h"
#include <cstdint>

class Drum;
class ModelStackWithAutoParam;
class Output;

/// LINK (Bribeluge): a track's clips share their sound. With LINK on, turning a gold knob, a menu value or a Glass
/// control in one clip moves the same setting by the same amount in every other clip of that track. Clips that matched
/// stay matched; clips set apart keep their difference. Where another clip automates the setting, its whole automation
/// moves by the same amount.
///
/// Switches: a synth, MIDI, CV or audio track links as a track (AFFECT ENTIRE + CLIP). A kit: with AFFECT ENTIRE on,
/// AFFECT ENTIRE + CLIP links the kit's own settings and every row that follows it (all rows, to start with). With
/// AFFECT ENTIRE off it sets the selected row: on a linked kit LINK / EXCL (excluded rows stay per clip), on an
/// unlinked kit LINK / UNLK (that row alone). All saved with the song (rows only in songs, not kit presets). Also LINK
/// CLIPS in the track's or kit's menu, and LINK (KIT / LINK / EXCL) in a row's menu.
///
/// Automation: recording, drawing, editing or deleting automation on a linked setting gives every other clip of the
/// track the same automation (repeated to fill a longer clip, cut at the end of a shorter one). A knob over automation
/// in the clip you are in (it only lasts to the next node) is not mirrored.
///
/// Not mirrored: parameter locks on held notes, kit affect all, MPE expression, and undo / redo (each clip's own
/// state comes back from the undo record).
///
/// Linking (a track, a kit and its following rows, or a row, by combo or menu) makes the clip you are on win: its
/// settings and automation go to all the other clips, and automation only they had is deleted. Unlinking changes
/// nothing.
///
/// While what the gold knobs move is linked, the CLIP LED pulses: it dips briefly every couple of seconds.
namespace deluge::link_clips {

/// A user change to a param landed (AutoParam::setCurrentValueInResponseToUserInput, before its notify).
/// skip: automation is being recorded, or this clip automates the setting
void paramChanged(ModelStackWithAutoParam const* modelStack, int32_t oldValue, int32_t newValue, bool skip);

/// A param's automation changed (ParamCollection::notifyParamModifiedInSomeWay): recorded, drawn, edited or deleted.
/// On a linked param every other clip of the track gets the same automation
void automationChanged(ModelStackWithAutoParam const* modelStack);

/// While one exists (undo / redo restoring params), nothing is mirrored
struct Suspend {
	Suspend();
	~Suspend();
	Suspend(Suspend const&) = delete;
	Suspend& operator=(Suspend const&) = delete;
};

/// While one exists (Glass's mixer moving a track's level, pan, filter or sends), a move of a clip's own settings goes
/// to the track's other clips even if it isn't linked. Values only: automation still follows the LINK switch
struct WholeTrack {
	WholeTrack();
	~WholeTrack();
	WholeTrack(WholeTrack const&) = delete;
	WholeTrack& operator=(WholeTrack const&) = delete;
};

/// AFFECT ENTIRE went down or up (Buttons, before the UI sees it)
void affectEntireButton(bool on);

/// CLIP pressed while AFFECT ENTIRE is held: toggles LINK for the clip view's track. False if not in a clip view
/// (CLIP then does its usual job)
bool clipPressedWithAffectEntire();

/// Switch LINK for a track (the menu, and the button combo), with a popup if asked. Turning it on copies the current
/// clip's settings and automation (and, on a kit, its following rows) to the track's other clips
void setLinked(Output* output, bool on, bool popup);

/// Set one kit row's LINK: follow the kit, LINK always, or EXCL. Becoming linked copies the row from the current
/// clip to the kit's other clips
void setRowLink(Drum* drum, Drum::RowLink mode, bool popup);

/// View::setModLedStates is setting the LEDs: run the LINK pulse (on CLIP) in clip views, stop it elsewhere
void refreshLed();

/// TimerName::LINK_PULSE: the CLIP LED dips briefly every couple of seconds while what the gold knobs move is linked
void pulseTimerFired();

[[nodiscard]] bool isLinked(Output const* output);

} // namespace deluge::link_clips
