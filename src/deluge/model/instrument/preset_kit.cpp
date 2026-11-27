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

#include "model/instrument/preset_kit.h"
#include "memory/general_memory_allocator.h"
#include "model/clip/instrument_clip.h"
#include "model/instrument/kit.h"
#include "model/model_stack.h"
#include "model/note/note_row.h"
#include "model/song/clip_iterators.h"
#include "model/song/song.h"
#include "modulation/params/param_manager.h"
#include "processing/sound/sound_drum.h"
#include "storage/storage_manager.h"
#include "util/d_string.h"
#include <algorithm>
#include <array>

namespace deluge::preset_kit {

using dsp::drum_synth::Engine;
using dsp::drum_synth::Preset;

namespace {
// The LXR's seven voices, and a perc on the drum voice to make eight
constexpr std::array<Row, kNumRows> kLxrRows{{
    {Preset::KICK, Engine::NUM_ENGINES, "KICK"},
    {Preset::SNARE, Engine::NUM_ENGINES, "SNARE"},
    {Preset::CLOSED_HAT, Engine::NUM_ENGINES, "CH"},
    {Preset::OPEN_HAT, Engine::NUM_ENGINES, "OH"},
    {Preset::LOW_TOM, Engine::NUM_ENGINES, "LTOM"},
    {Preset::HIGH_TOM, Engine::NUM_ENGINES, "HTOM"},
    {Preset::CYMBAL, Engine::NUM_ENGINES, "CYM"},
    {Preset::PERC, Engine::NUM_ENGINES, "PERC"},
}};
// The Cycles' usual six tracks, then a clap and a second perc a fifth up to make eight
constexpr std::array<Row, kNumRows> kCyclesRows{{
    {Preset::KICK, Engine::CYC_KIK, "KIK"},
    {Preset::KICK, Engine::CYC_SNR, "SNR"},
    {Preset::KICK, Engine::CYC_METAL, "METAL"},
    {Preset::KICK, Engine::CYC_TONE, "TONE"},
    {Preset::KICK, Engine::CYC_PERC, "PERC"},
    {Preset::KICK, Engine::CYC_CHORD, "CHORD"},
    {Preset::KICK, Engine::CLAP_ENG, "CLAP"},
    {Preset::KICK, Engine::CYC_PERC, "PERC2", -1, -1, 7},
}};
// GIN's eight: the hats choke each other
static_assert(dsp::drum_synth::gin::kNumKitSounds == kNumRows && dsp::drum_synth::kTribeKitRows == kNumRows,
              "every preset kit has kNumRows rows, so one swaps for another row for row");
constexpr std::array<Row, kNumRows> kGinRows{{
    {Preset::KICK, Engine::GIN, "KICK", dsp::drum_synth::gin::KICK},
    {Preset::KICK, Engine::GIN, "SNR", dsp::drum_synth::gin::SNARE},
    {Preset::KICK, Engine::GIN, "HAT1", dsp::drum_synth::gin::HAT1},
    {Preset::KICK, Engine::GIN, "HAT2", dsp::drum_synth::gin::HAT2},
    {Preset::KICK, Engine::GIN, "PERC1", dsp::drum_synth::gin::PERC1},
    {Preset::KICK, Engine::GIN, "PERC2", dsp::drum_synth::gin::PERC2},
    {Preset::KICK, Engine::GIN, "CLAP", dsp::drum_synth::gin::CLAP},
    {Preset::KICK, Engine::GIN, "OTHER", dsp::drum_synth::gin::OTHER},
}};
// TRIBE's eight: the hats choke each other. Each row takes its sound from the built in kit picked.
constexpr std::array<Row, kNumRows> kTribeRows{{
    {Preset::KICK, Engine::TR_KICK, "KICK", -1, 0},
    {Preset::KICK, Engine::TR_SNARE, "SNARE", -1, 1},
    {Preset::KICK, Engine::TR_HAT, "CH", -1, 2},
    {Preset::KICK, Engine::TR_HAT, "OH", -1, 3},
    {Preset::KICK, Engine::TR_RIM, "RIM", -1, 4},
    {Preset::KICK, Engine::TR_TOM, "TOM", -1, 5},
    {Preset::KICK, Engine::TR_CLAP, "CLAP", -1, 6},
    {Preset::KICK, Engine::TR_CYMBAL, "CYM", -1, 7},
}};
} // namespace

std::span<const Row> rowsFor(PresetKit kit) {
	switch (kit) {
	case PresetKit::TRIBE:
		return kTribeRows;
	case PresetKit::CYCLES:
		return kCyclesRows;
	case PresetKit::GIN:
		return kGinRows;
	default:
		return kLxrRows;
	}
}

char const* folderFor(PresetKit kit) {
	switch (kit) {
	case PresetKit::CYCLES:
		return "KITS/CYCLES";
	case PresetKit::GIN:
		return "KITS/GIN";
	case PresetKit::TRIBE:
		return "KITS/TRIBE";
	default:
		return "KITS/LXR";
	}
}

int32_t numBuiltInKits(PresetKit kit) {
	return (kit == PresetKit::GIN)     ? dsp::drum_synth::gin::kNumKits
	       : (kit == PresetKit::TRIBE) ? dsp::drum_synth::kNumTribeKits
	                                   : 1;
}

char const* builtInKitName(PresetKit kit, int32_t index) {
	if (kit == PresetKit::TRIBE) {
		return dsp::drum_synth::kTribeKits[std::clamp<int32_t>(index, 0, dsp::drum_synth::kNumTribeKits - 1)].name;
	}
	return dsp::drum_synth::gin::kKits[std::clamp<int32_t>(index, 0, dsp::drum_synth::gin::kNumKits - 1)].name;
}

SoundDrum* makeDrum(const Row& row, PresetKit kit, ParamManagerForTimeline& paramManager, int32_t builtInKit) {
	void* memory = GeneralMemoryAllocator::get().allocMaxSpeed(sizeof(SoundDrum));
	if (memory == nullptr) {
		return nullptr;
	}
	if (paramManager.setupWithPatching() != Error::NONE) {
		delugeDealloc(memory);
		return nullptr;
	}
	Sound::initParams(&paramManager);
	auto* drum = new (memory) SoundDrum();
	if (row.ginRow >= 0) {
		const auto& kitSounds =
		    dsp::drum_synth::gin::kKits[std::clamp<int32_t>(builtInKit, 0, dsp::drum_synth::gin::kNumKits - 1)].sounds;
		drum->setupAsDrumSynth(&paramManager, row.preset, row.cycEngine, &kitSounds[row.ginRow],
		                       static_cast<dsp::drum_synth::gin::KitRow>(row.ginRow));
		// The kit's balance is in each sound's GIN level; the row volume stays where the Deluge starts it
	}
	else if (row.tribeRow >= 0) {
		const auto& tribeKit =
		    dsp::drum_synth::kTribeKits[std::clamp<int32_t>(builtInKit, 0, dsp::drum_synth::kNumTribeKits - 1)];
		const auto& tribeRow = tribeKit.rows[row.tribeRow];
		drum->setupAsDrumSynth(&paramManager, row.preset, tribeRow.engine, nullptr, dsp::drum_synth::gin::KICK,
		                       &tribeRow);
	}
	else {
		drum->setupAsDrumSynth(&paramManager, row.preset, row.cycEngine);
	}
	drum->sources[0].transpose += row.transpose;
	drum->presetKit = kit;
	drum->drumName =
	    (row.tribeRow >= 0)
	        ? dsp::drum_synth::kTribeKits[std::clamp<int32_t>(builtInKit, 0, dsp::drum_synth::kNumTribeKits - 1)]
	              .rows[row.tribeRow]
	              .name
	        : row.name;
	return drum;
}

PresetKit typeOf(Kit* kit) {
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (drum->type == DrumType::SOUND && static_cast<SoundDrum*>(drum)->presetKit != PresetKit::NONE) {
			return static_cast<SoundDrum*>(drum)->presetKit;
		}
	}
	return PresetKit::NONE;
}

bool isPresetRow(Drum* drum) {
	return drum != nullptr && drum->type == DrumType::SOUND
	       && static_cast<SoundDrum*>(drum)->presetKit != PresetKit::NONE;
}

int32_t presetRowsOf(InstrumentClip* clip, PresetKit kit, std::span<int32_t> rows) {
	int32_t count = 0;
	for (int32_t i = 0; i < clip->noteRows.getNumElements() && count < static_cast<int32_t>(rows.size()); i++) {
		Drum* drum = clip->noteRows.getElement(i)->drum;
		if (isPresetRow(drum) && static_cast<SoundDrum*>(drum)->presetKit == kit) {
			rows[count++] = i;
		}
	}
	return count;
}

namespace {
/// A new NoteRow for drum in one Clip of its Kit, straight over the Clip's top preset row (at the top of the Clip if it
/// has none). paramManager: the drum's own, for the first Clip; the others (nullptr) clone that Clip's, cloneFrom.
bool insertRowOverPresetRows(Kit* kit, InstrumentClip* clip, SoundDrum* drum, ParamManagerForTimeline* paramManager,
                             InstrumentClip* cloneFrom) {
	int32_t index = clip->noteRows.getNumElements();
	for (int32_t i = index - 1; i >= 0; i--) {
		if (isPresetRow(clip->noteRows.getElement(i)->drum)) {
			index = i + 1;
			break;
		}
	}
	NoteRow* noteRow = clip->noteRows.insertNoteRowAtIndex(index);
	if (noteRow == nullptr) {
		return false;
	}
	char modelStackMemory[MODEL_STACK_MAX_SIZE];
	ModelStackWithNoteRow* modelStack = setupModelStackWithTimelineCounter(modelStackMemory, currentSong, clip)
	                                        ->addNoteRow(clip->getNoteRowId(noteRow, index), noteRow);
	noteRow->setDrum(drum, kit, modelStack, cloneFrom, paramManager);
	return true;
}
} // namespace

bool topUp(Kit* kit, InstrumentClip* clip) {
	const PresetKit type = typeOf(kit);
	if (type == PresetKit::NONE) {
		return false;
	}
	int32_t have = 0;
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		have += isPresetRow(drum) ? 1 : 0;
	}
	const auto rows = rowsFor(type);
	bool anyAdded = false;
	for (int32_t r = have; r < static_cast<int32_t>(rows.size()); r++) {
		ParamManagerForTimeline paramManager;
		SoundDrum* drum = makeDrum(rows[r], type, paramManager);
		if (drum == nullptr) {
			break;
		}
		// Its name could be on a row added to the kit already
		if (kit->getDrumFromName(drum->drumName) != nullptr) {
			String name;
			name.set(drum->drumName.c_str());
			if (kit->makeDrumNameUnique(&name, 2) == Error::NONE) {
				drum->drumName = name.get();
			}
		}
		kit->addDrum(drum);
		if (!insertRowOverPresetRows(kit, clip, drum, &paramManager, nullptr)) {
			kit->removeDrum(drum);
			drum->next = nullptr;
			paramManager.destructAndForgetParamCollections();
			deleteDrum(drum);
			break;
		}
		for (InstrumentClip* otherClip : InstrumentClips::everywhere(currentSong)) {
			if (otherClip != clip && otherClip->output == kit) {
				insertRowOverPresetRows(kit, otherClip, drum, nullptr, clip);
			}
		}
		anyAdded = true;
	}
	if (anyAdded) {
		kit->beenEdited();
	}
	return anyAdded;
}

bool changeType(Kit* kit, InstrumentClip* clip, PresetKit newType) {
	const PresetKit oldType = typeOf(kit);
	if (oldType == PresetKit::NONE || newType == PresetKit::NONE || oldType == newType) {
		return false;
	}
	topUp(kit, clip);

	std::array<int32_t, kNumRows> noteRows{};
	const auto rows = rowsFor(newType);
	const int32_t count = std::min<int32_t>(presetRowsOf(clip, oldType, noteRows), rows.size());

	// Make every sound before touching the kit, so running out of RAM leaves it as it was
	std::array<SoundDrum*, kNumRows> drums{};
	std::array<ParamManagerForTimeline, kNumRows> paramManagers{};
	for (int32_t r = 0; r < count; r++) {
		drums[r] = makeDrum(rows[r], newType, paramManagers[r]);
		if (drums[r] == nullptr) {
			for (int32_t made = 0; made < r; made++) {
				paramManagers[made].destructAndForgetParamCollections();
				deleteDrum(drums[made]);
			}
			return false;
		}
	}
	for (int32_t r = 0; r < count; r++) {
		swapDrum(kit, clip, noteRows[r], drums[r], &paramManagers[r], false);
	}
	// A preset row this Clip has no NoteRow for can't be swapped: from here it's a row added to the kit
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (isPresetRow(drum) && static_cast<SoundDrum*>(drum)->presetKit == oldType) {
			static_cast<SoundDrum*>(drum)->presetKit = PresetKit::NONE;
		}
	}
	kit->presetName.set("*");
	kit->beenEdited();
	return true;
}

int32_t loadDrums(PresetKit kit, char const* fileName, std::span<SoundDrum*> drums,
                  std::span<ParamManagerForTimeline> paramManagers, Error* error) {
	String dirPath;
	String path;
	String name;
	dirPath.set(folderFor(kit));
	path.set(folderFor(kit));
	path.concatenate("/");
	path.concatenate(fileName);
	name.set(fileName);

	FilePointer filePointer;
	if (!StorageManager::fileExists(path.get(), &filePointer)) {
		*error = Error::FILE_NOT_FOUND;
		return 0;
	}
	Instrument* instrument = nullptr;
	*error = StorageManager::loadInstrumentFromFile(currentSong, nullptr, OutputType::KIT, true, &instrument,
	                                                &filePointer, &name, &dirPath);
	if (*error != Error::NONE) {
		return 0;
	}
	auto* fileKit = static_cast<Kit*>(instrument);

	// The rows saved as preset rows, in the order they were saved (bottom first), or every sound row of a kit made by
	// hand
	const bool anyPresetRows = typeOf(fileKit) != PresetKit::NONE;
	const int32_t max = std::min(drums.size(), paramManagers.size());
	int32_t count = 0;
	for (Drum* drum = fileKit->firstDrum; drum != nullptr && count < max;) {
		Drum* next = drum->next;
		auto* soundDrum = static_cast<SoundDrum*>(drum);
		if (drum->type == DrumType::SOUND && (!anyPresetRows || soundDrum->presetKit != PresetKit::NONE)) {
			fileKit->removeDrum(soundDrum);
			soundDrum->next = nullptr;
			if (currentSong->getBackedUpParamManagerPreferablyWithClip(soundDrum, nullptr, &paramManagers[count])) {
				soundDrum->presetKit = kit;
				drums[count++] = soundDrum;
			}
			else {
				deleteDrum(soundDrum);
			}
		}
		drum = next;
	}

	// The rest of the file's kit goes
	fileKit->deleteBackedUpParamManagers(currentSong);
	void* toDealloc = dynamic_cast<void*>(instrument);
	instrument->~Instrument();
	delugeDealloc(toDealloc);

	if (count == 0) {
		*error = Error::FILE_CORRUPTED;
	}
	return count;
}

void swapDrum(Kit* kit, InstrumentClip* clip, int32_t noteRowIndex, SoundDrum* newDrum,
              ParamManagerForTimeline* paramManager, bool keepOld) {
	NoteRow* noteRow = clip->noteRows.getElement(noteRowIndex);
	auto* oldDrum = static_cast<SoundDrum*>(noteRow->drum);
	const bool wasSelected = kit->selectedDrum == oldDrum;

	// The old drum stays in the kit until every NoteRow has been moved off it, as when loading a synth onto a kit row
	kit->addDrum(newDrum);

	char modelStackMemory[MODEL_STACK_MAX_SIZE];
	ModelStackWithNoteRow* modelStack = setupModelStackWithTimelineCounter(modelStackMemory, currentSong, clip)
	                                        ->addNoteRow(clip->getNoteRowId(noteRow, noteRowIndex), noteRow);
	noteRow->stopCurrentlyPlayingNote(modelStack);
	// Backs the old drum's param manager up for this Clip, for putting it back or deleting it with the drum
	noteRow->setDrum(newDrum, kit, modelStack, nullptr, paramManager, true);

	// Every other Clip of this Kit. A new sound copies this Clip's param manager; a sound coming back gets each Clip's
	// own back.
	for (InstrumentClip* otherClip : InstrumentClips::everywhere(currentSong)) {
		if (otherClip == clip || otherClip->output != kit) {
			continue;
		}
		for (int32_t i = 0; i < otherClip->noteRows.getNumElements(); i++) {
			NoteRow* otherNoteRow = otherClip->noteRows.getElement(i);
			if (oldDrum == nullptr || otherNoteRow->drum != oldDrum) {
				continue;
			}
			char otherModelStackMemory[MODEL_STACK_MAX_SIZE];
			ModelStackWithNoteRow* otherModelStack =
			    setupModelStackWithTimelineCounter(otherModelStackMemory, currentSong, otherClip)
			        ->addNoteRow(otherClip->getNoteRowId(otherNoteRow, i), otherNoteRow);
			otherNoteRow->stopCurrentlyPlayingNote(otherModelStack);
			otherNoteRow->setDrum(newDrum, kit, otherModelStack, (paramManager != nullptr) ? clip : nullptr, nullptr,
			                      true);
		}
	}

	if (oldDrum != nullptr) {
		oldDrum->wontBeRenderedForAWhile();
		kit->drumsWithRenderingActive.deleteAtKey((int32_t)(Drum*)oldDrum);
		kit->removeDrum(oldDrum);
		oldDrum->next = nullptr;
		if (!keepOld) {
			deleteDrum(oldDrum);
		}
	}
	if (wasSelected) {
		kit->selectedDrum = newDrum;
	}
	kit->beenEdited();
}

void deleteDrum(SoundDrum* drum) {
	currentSong->deleteBackedUpParamManagersForModControllable(drum);
	void* toDealloc = dynamic_cast<void*>(drum);
	drum->~SoundDrum();
	delugeDealloc(toDealloc);
}

} // namespace deluge::preset_kit
