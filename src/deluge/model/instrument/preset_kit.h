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
#include "dsp/drum_synth/drum_synth.h"
#include <cstdint>
#include <span>

class Drum;
class InstrumentClip;
class Kit;
class ParamManagerForTimeline;
class SoundDrum;

/// The preset kits SHIFT + KIT makes (TRIBE, Cycles, LXR, GIN), and their presets: ordinary kit files saved into
/// KITS/TRIBE, KITS/CYCLES, KITS/LXR or KITS/GIN. GIN and TRIBE also have kits built in. Every preset kit has eight
/// preset rows, in its own fixed order from the bottom, so one swaps for another row for row. A preset, or a swap to
/// another preset kit, only replaces the sounds of those rows: the pattern, and any rows added under or over them,
/// stay as they are.
namespace deluge::preset_kit {

using dsp::drum_synth::PresetKit;

/// One row of a preset kit as SHIFT + KIT first makes it
struct Row {
	dsp::drum_synth::Preset preset;
	dsp::drum_synth::Engine cycEngine; ///< NUM_ENGINES for an LXR voice
	char const* name;
	int8_t ginRow = -1;   ///< On a GIN kit, which of its kit sounds the row plays
	int8_t tribeRow = -1; ///< On a TRIBE kit, which of its kit's rows the row plays
	int8_t transpose = 0; ///< Semitones on top of the engine's own tune, for a second row on one engine
};

/// The number of preset rows every preset kit has
constexpr int32_t kNumRows = 8;

/// The rows a preset kit starts with, bottom row first
std::span<const Row> rowsFor(PresetKit kit);

/// Where a preset kit's presets are saved on the card
char const* folderFor(PresetKit kit);

/// The number of kits built into the firmware for a preset kit: GIN's sixteen, TRIBE's own, or for the others just the
/// one SHIFT + KIT makes
int32_t numBuiltInKits(PresetKit kit);

/// The name of a built in kit
char const* builtInKitName(PresetKit kit, int32_t index);

/// A new sound for a preset kit row, with its param manager set up in paramManager. nullptr if out of RAM. builtInKit:
/// which built in kit a GIN row takes its sound from.
SoundDrum* makeDrum(const Row& row, PresetKit kit, ParamManagerForTimeline& paramManager, int32_t builtInKit = 0);

/// The preset kit a kit was made as, from its rows, or NONE
PresetKit typeOf(Kit* kit);

/// Whether a drum is one of a preset kit's own rows, not a row added to it
bool isPresetRow(Drum* drum);

/// The clip's NoteRows that play the kit's preset rows, bottom first. Returns how many, up to rows.size().
int32_t presetRowsOf(InstrumentClip* clip, PresetKit kit, std::span<int32_t> rows);

/// Bring a preset kit saved with fewer rows (Cycles kits had six, LXR kits seven) up to the eight its type has now.
/// The missing rows go in straight over its top preset row, under any rows added over the kit, in every Clip of the
/// Kit, so the rows already there keep their places. Returns whether any were added.
bool topUp(Kit* kit, InstrumentClip* clip);

/// Swap a preset kit for another type in place: each preset row gets the new kit's sound for that row, as SHIFT + KIT
/// first makes it, in every Clip of the Kit. Notes stay on their rows and rows added under or over the kit aren't
/// touched. Returns false, with the kit as it was, if out of RAM.
bool changeType(Kit* kit, InstrumentClip* clip, PresetKit newType);

/// Read the preset rows' sounds from a preset file in folderFor(kit): the rows saved as preset rows, or if there are
/// none (a kit made by hand), every sound row, bottom first. Fills drums and paramManagers and returns how many were
/// read, up to drums.size(). On failure returns 0 and sets error.
int32_t loadDrums(PresetKit kit, char const* fileName, std::span<SoundDrum*> drums,
                  std::span<ParamManagerForTimeline> paramManagers, Error* error);

/// Put newDrum on the clip's NoteRow at noteRowIndex in place of the drum it has, in every Clip of the Kit.
/// paramManager: newDrum's own (a new sound); nullptr when newDrum is a sound taken off the row earlier with keepOld,
/// which gets each Clip's own param manager back. keepOld: take the old drum out of the kit but keep it, with its param
/// managers backed up, to put back later; otherwise it is deleted.
void swapDrum(Kit* kit, InstrumentClip* clip, int32_t noteRowIndex, SoundDrum* newDrum,
              ParamManagerForTimeline* paramManager, bool keepOld);

/// Delete a drum that's in no kit, and its backed up param managers
void deleteDrum(SoundDrum* drum);

} // namespace deluge::preset_kit
