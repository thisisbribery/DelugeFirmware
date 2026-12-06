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

#include "gui/views/affect_all.h"
#include "gui/l10n/l10n.h"
#include "gui/ui/menus.h"
#include "gui/ui/sound_editor.h"
#include "gui/ui/ui.h"
#include "gui/views/instrument_clip_view.h"
#include "gui/views/scenes.h"
#include "gui/views/view.h"
#include "hid/display/display.h"
#include "hid/led/indicator_leds.h"
#include "model/clip/instrument_clip.h"
#include "model/instrument/cv_instrument.h"
#include "model/instrument/kit.h"
#include "model/instrument/midi_instrument.h"
#include "model/model_stack.h"
#include "model/note/note_row.h"
#include "model/song/song.h"
#include "modulation/automation/auto_param.h"
#include "modulation/params/param_collection.h"
#include "modulation/params/param_manager.h"
#include "playback/mode/session.h"
#include "playback/playback_handler.h"
#include "processing/sound/drum_synth_params.h"
#include "processing/sound/sound_drum.h"
#include <algorithm>
#include <limits>

namespace params = deluge::modulation::params;

namespace deluge::affect_all {

AffectAll affectAll{};

namespace {

/// Plenty for a performance, and it keeps the table (and every search of it) small
constexpr size_t kMaxEntries = 512;

/// A drum synth row: they all share one knob and pad layout
bool isEngineRow(Drum* drum) {
	return drum != nullptr && drum->type == DrumType::SOUND
	       && static_cast<SoundDrum*>(drum)->sources[0].oscType == OscType::DRUM_SYNTH;
}

/// The rows a kit's all voices moves: every sound row, drum synth, sample or synth (not MIDI or gate rows)
bool isSoundRow(Drum* drum) {
	return drum != nullptr && drum->type == DrumType::SOUND;
}

Drum* firstSoundRow(Kit* kit) {
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (isSoundRow(drum)) {
			return drum;
		}
	}
	return nullptr;
}

bool isKitClip(Clip const* clip) {
	return clip != nullptr && clip->type == ClipType::INSTRUMENT && clip->output != nullptr
	       && clip->output->type == OutputType::KIT;
}

/// The params all voices spreads across a kit's rows
bool isRowParam(params::Kind kind) {
	return kind == params::Kind::PATCHED || kind == params::Kind::UNPATCHED_SOUND;
}

/// The params a snapshot can remember and put back
bool isTrackable(params::Kind kind) {
	switch (kind) {
	case params::Kind::PATCHED:
	case params::Kind::UNPATCHED_SOUND:
	case params::Kind::UNPATCHED_GLOBAL:
	case params::Kind::PATCH_CABLE:
	case params::Kind::MIDI:
	case params::Kind::EXPRESSION:
		return true;
	default:
		return false;
	}
}

bool clipInSong(Clip* clip) {
	return clip != nullptr
	       && (currentSong->sessionClips.getIndexForClip(clip) >= 0
	           || currentSong->arrangementOnlyClips.getIndexForClip(clip) >= 0);
}

bool rowInKit(Kit* kit, Drum* row) {
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (drum == row) {
			return true;
		}
	}
	return false;
}

/// With no clip in the stack, setting the param never records automation: the snapshot must be able to put it all back
ModelStackWithAutoParam* withoutAutomation(ModelStackWithAutoParam* modelStack) {
	if (modelStack == nullptr || modelStack->autoParam == nullptr) {
		return nullptr;
	}
	modelStack->setTimelineCounter(nullptr);
	return modelStack;
}

/// The model stack for a sound row of this kit clip, or nullptr if the row isn't in the clip
ModelStackWithThreeMainThings* rowModelStack(void* memory, Clip* clip, SoundDrum* drum) {
	int32_t noteRowIndex;
	NoteRow* noteRow = static_cast<InstrumentClip*>(clip)->getNoteRowForDrum(drum, &noteRowIndex);
	if (noteRow == nullptr) {
		return nullptr;
	}
	return setupModelStackWithThreeMainThingsIncludingNoteRow(memory, currentSong, clip, noteRowIndex, noteRow, drum,
	                                                          &noteRow->paramManager);
}

/// The model stack for the clip's own params: a synth, MIDI or CV track's, an audio track's FX, a kit's FX
ModelStackWithThreeMainThings* clipModelStack(void* memory, Clip* clip) {
	return setupModelStackWithThreeMainThingsButNoNoteRow(memory, currentSong, clip->output->toModControllable(), clip,
	                                                      &clip->paramManager);
}

/// One param on a clip (drum nullptr) or on a sound row of a kit clip, by the kind and id a model stack gave for it.
/// The timeline counter is still set: take it off before setting anything.
ModelStackWithAutoParam* findParam(void* memory, Clip* clip, SoundDrum* drum, params::Kind kind, int32_t paramId) {
	ModelStackWithThreeMainThings* modelStack =
	    (drum != nullptr) ? rowModelStack(memory, clip, drum) : clipModelStack(memory, clip);
	if (modelStack == nullptr || modelStack->paramManager == nullptr
	    || !modelStack->paramManager->containsAnyParamCollectionsIncludingExpression()) {
		return nullptr;
	}
	switch (kind) {
	case params::Kind::PATCHED:
		return modelStack->getPatchedAutoParamFromId(paramId);
	case params::Kind::UNPATCHED_SOUND:
	case params::Kind::UNPATCHED_GLOBAL:
		return modelStack->getUnpatchedAutoParamFromId(paramId);
	case params::Kind::PATCH_CABLE:
		return modelStack->getPatchCableAutoParamFromId(paramId);
	case params::Kind::EXPRESSION:
		return modelStack->getExpressionAutoParamFromID(paramId);
	case params::Kind::MIDI:
		if (clip->output->type != OutputType::MIDI_OUT) {
			return nullptr;
		}
		return static_cast<MIDIInstrument*>(clip->output)->getParamToControlFromInputMIDIChannel(paramId, modelStack);
	default:
		return nullptr;
	}
}

/// Whatever this gold knob sets on the row, on the row's own engine, if it's a param all voices can move
ModelStackWithAutoParam* knobOnRow(void* memory, Clip* clip, SoundDrum* drum, int32_t whichModEncoder) {
	ModelStackWithThreeMainThings* modelStack = rowModelStack(memory, clip, drum);
	if (modelStack == nullptr) {
		return nullptr;
	}
	ModelStackWithAutoParam* withParam = drum->getParamFromModEncoder(whichModEncoder, modelStack, true);
	if (withParam == nullptr || withParam->autoParam == nullptr
	    || !isRowParam(withParam->paramCollection->getParamKind())) {
		return nullptr;
	}
	return withoutAutomation(withParam);
}

/// The same, with the clip still in the stack
ModelStackWithAutoParam* knobOnRowInClip(void* memory, Clip* clip, SoundDrum* drum, int32_t whichModEncoder) {
	ModelStackWithThreeMainThings* modelStack = rowModelStack(memory, clip, drum);
	if (modelStack == nullptr) {
		return nullptr;
	}
	ModelStackWithAutoParam* withParam = drum->getParamFromModEncoder(whichModEncoder, modelStack, true);
	if (withParam == nullptr || withParam->autoParam == nullptr
	    || !isRowParam(withParam->paramCollection->getParamKind())) {
		return nullptr;
	}
	return withParam;
}

/// The kit clip whose gold knobs are on the kit's own FX just now (its AFFECT ENTIRE is on), on a knob the kit's FX
/// have nothing of their own on. nullptr otherwise
Clip* kitClipWithEmptyKnob(int32_t whichModEncoder) {
	ModelStackWithThreeMainThings& active = view.activeModControllableModelStack;
	if (currentSong == nullptr || active.modControllable == nullptr || !active.timelineCounterIsSet()
	    || active.paramManager == nullptr) {
		return nullptr;
	}
	TimelineCounter* counter = active.getTimelineCounter();
	if (counter == static_cast<TimelineCounter*>(currentSong)) {
		return nullptr;
	}
	Clip* clip = static_cast<Clip*>(counter); // The only other kind there is
	if (!isKitClip(clip) || active.modControllable != clip->output->toModControllable()
	    || active.paramManager != &clip->paramManager) {
		return nullptr;
	}
	auto* kit = static_cast<Kit*>(clip->output);
	// The compressor's page has its own controls on both knobs
	int32_t modButton = *kit->getModKnobMode();
	if (modButton == 4 || kit->knobParamForModButton(modButton, whichModEncoder) != 255) {
		return nullptr;
	}
	return clip;
}

/// The param on another row doing the job a menu just edited on this one. Engines keep their controls on different
/// params, so a drum control is matched by the shortcut pad, then the gold knob, it sits on. Every other param means
/// the same on every row. kNoParamID where the other row's engine has nothing there.
uint32_t sameJobOn(SoundDrum* from, SoundDrum* to, params::Kind kind, int32_t paramId) {
	if (kind != params::Kind::PATCHED || deluge::dsp::drum_synth::drumSlotForParam(paramId) < 0) {
		return paramId;
	}
	// A drum engine's own control: only other drum engine rows have one (sample and synth rows use that param for
	// something else)
	if (!isEngineRow(from) || !isEngineRow(to)) {
		return params::kNoParamID;
	}
	if (from->sources[0].drumPatch().engine() == to->sources[0].drumPatch().engine()) {
		return paramId;
	}
	for (int32_t x = 0; x < kDisplayWidth; x++) {
		for (int32_t y = 0; y < kDisplayHeight; y++) {
			if (drumShortcutParam(from, x, y) == static_cast<uint32_t>(paramId)) {
				return drumShortcutParam(to, x, y);
			}
		}
	}
	for (int32_t mode = 0; mode < kNumModButtons; mode++) {
		for (int32_t knob = 0; knob < kNumPhysicalModKnobs; knob++) {
			if (from->modKnobs[mode][knob].paramDescriptor.isSetToParamWithNoSource(paramId)) {
				const ParamDescriptor& theirs = to->modKnobs[mode][knob].paramDescriptor;
				if (theirs.isJustAParam() && theirs.getJustTheParam() < params::UNPATCHED_START) {
					return theirs.getJustTheParam();
				}
				return params::kNoParamID;
			}
		}
	}
	return params::kNoParamID;
}

/// The control on one track that a song view gold knob stands for. A synth has its own param for each of the song's
/// (the same shortcut pad). A kit and an audio track have the song's FX params themselves. A MIDI or CV track has no
/// such thing, so it gives whatever sits on that same knob in its own clip view.
ModelStackWithAutoParam* songKnobOnTrack(void* memory, Output* output, Clip* clip, int32_t songParamId,
                                         int32_t modKnobMode, int32_t whichModEncoder) {
	ModelStackWithThreeMainThings* modelStack = clipModelStack(memory, clip);
	if (modelStack->modControllable == nullptr || modelStack->paramManager == nullptr
	    || !modelStack->paramManager->containsAnyParamCollectionsIncludingExpression()) {
		return nullptr;
	}

	ModelStackWithAutoParam* withParam = nullptr;
	switch (output->type) {
	case OutputType::SYNTH:
		// The params both have (bass, treble, bitcrush, stutter...) share one id
		if (songParamId < params::UNPATCHED_NUM_SHARED) {
			withParam = modelStack->getUnpatchedAutoParamFromId(songParamId);
			break;
		}
		for (int32_t x = 0; x < kDisplayWidth && withParam == nullptr; x++) {
			for (int32_t y = 0; y < kDisplayHeight; y++) {
				if (params::unpatchedGlobalParamShortcuts[x][y] == static_cast<uint32_t>(songParamId)) {
					if (params::patchedParamShortcuts[x][y] != params::kNoParamID) {
						withParam = modelStack->getPatchedAutoParamFromId(params::patchedParamShortcuts[x][y]);
					}
					break;
				}
			}
		}
		break;

	case OutputType::KIT:
	case OutputType::AUDIO:
		withParam = modelStack->getUnpatchedAutoParamFromId(songParamId);
		break;

	case OutputType::MIDI_OUT: {
		auto* midi = static_cast<MIDIInstrument*>(output);
		withParam = midi->getParamToControlFromInputMIDIChannel(
		    midi->modKnobCCAssignments[modKnobMode * kNumPhysicalModKnobs + whichModEncoder], modelStack);
		break;
	}

	case OutputType::CV:
		withParam = static_cast<CVInstrument*>(output)->getParamFromModEncoder(whichModEncoder, modelStack, true);
		break;

	default:
		break;
	}

	if (withParam == nullptr || withParam->autoParam == nullptr || withParam->paramCollection == nullptr
	    || !isTrackable(withParam->paramCollection->getParamKind())) {
		return nullptr;
	}
	return withoutAutomation(withParam);
}

int32_t clampToParam(int64_t value) {
	return static_cast<int32_t>(
	    std::clamp<int64_t>(value, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()));
}

/// One knob step in param value units, as this param's knob maps them
int64_t knobStep(ModelStackWithAutoParam* modelStack) {
	return (int64_t)modelStack->paramCollection->knobPosToParamValue(1, modelStack)
	       - modelStack->paramCollection->knobPosToParamValue(0, modelStack);
}

void popup(l10n::String string) {
	display->displayPopup(l10n::get(string));
}

} // namespace

bool AffectAll::covers(Clip const* clip) const {
	if (clip == nullptr || mode_ == Mode::OFF || song_ != currentSong) {
		return false;
	}
	return mode_ == Mode::SONG || clip == clip_;
}

bool AffectAll::coversView() const {
	if (mode_ == Mode::OFF || song_ != currentSong) {
		return false;
	}
	return rootUIIsClipMinderScreen() ? covers(getCurrentClip()) : (mode_ == Mode::SONG);
}

bool AffectAll::stillValid() const {
	if (mode_ == Mode::OFF || song_ != currentSong) {
		return false;
	}
	return mode_ == Mode::SONG || clipInSong(clip_);
}

void AffectAll::start(Mode mode, Clip* clip) {
	mode_ = mode;
	clip_ = clip;
	kitClip_ = nullptr;
	songAffectEntireForced_ = false;
	song_ = currentSong;
	leaving_ = false;
	songSteps_.fill(0);
}

void AffectAll::shiftAffectEntirePressed(Clip* clip) {
	if (clip == nullptr || clip->output == nullptr) {
		return;
	}
	if (mode_ != Mode::OFF && !stillValid()) {
		restore(); // Whatever it covered has gone
	}
	if (covers(clip)) {
		if (!leaving_) { // Or it's already going back
			leave();
		}
		return;
	}
	if (mode_ != Mode::OFF) {
		restore(); // Another clip had the snapshot: put it back first
	}

	start(Mode::CLIP, clip);

	if (isKitClip(clip)) {
		auto* kitClip = static_cast<InstrumentClip*>(clip);
		Kit* kit = static_cast<Kit*>(clip->output);
		Drum* firstRow = firstSoundRow(kit);
		if (firstRow != nullptr) {
			// Start on all voices: the gold knobs go to the sound rows instead of the kit's FX
			kitClip_ = kitClip;
			affectEntireBefore_ = kitClip->affectEntire;
			kitClip->affectEntire = false;
			if (!isSoundRow(kit->selectedDrum)) {
				instrumentClipView.setSelectedDrum(firstRow);
			}
			view.setActiveModControllableTimelineCounter(clip);
		}
		popup(l10n::String::STRING_FOR_AFFECT_ALL);
	}
	else {
		popup(l10n::String::STRING_FOR_AFFECT_ALL_SNAPSHOT);
	}
	refreshLed();
}

void AffectAll::shiftAffectEntirePressedInSong() {
	if (mode_ != Mode::OFF && !stillValid()) {
		restore();
	}
	if (mode_ == Mode::SONG) {
		if (!leaving_) {
			leave();
		}
		return;
	}
	if (mode_ == Mode::CLIP) {
		if (leaving_) {
			return; // On its way back already
		}
		// A clip's snapshot grows to the whole song: nothing goes back yet, and it all goes back together
		mode_ = Mode::SONG;
		clip_ = nullptr;
	}
	else {
		start(Mode::SONG, nullptr);
	}
	// The gold knobs only do anything in song view with its AFFECT ENTIRE on
	if (!songAffectEntireForced_ && !currentSong->affectEntire) {
		songAffectEntireForced_ = true;
		currentSong->affectEntire = true;
		view.setActiveModControllableTimelineCounter(currentSong);
	}
	popup(l10n::String::STRING_FOR_AFFECT_ALL_SONG);
	refreshLed();
	view.setKnobIndicatorLevels(); // Scenes: the top knob stops being the fader while the snapshot is on
}

bool AffectAll::affectEntirePressed(InstrumentClip* clip) {
	if (!covers(clip) || !isKitClip(clip)) {
		return false;
	}
	Kit* kit = static_cast<Kit*>(clip->output);
	Drum* firstRow = firstSoundRow(kit);
	if (firstRow == nullptr) {
		return false; // Nothing for all voices to move: AFFECT ENTIRE as normal
	}
	clip->affectEntire = !clip->affectEntire;
	if (!clip->affectEntire && !isSoundRow(kit->selectedDrum)) {
		instrumentClipView.setSelectedDrum(firstRow);
	}
	view.setActiveModControllableTimelineCounter(clip);
	popup(clip->affectEntire ? l10n::String::STRING_FOR_AFFECT_ALL_KIT_FX : l10n::String::STRING_FOR_AFFECT_ALL_VOICES);
	refreshLed();
	return true;
}

/// The swung tick a clip launched now would start on: the end of the loop the session would wait for
int64_t AffectAll::launchPoint() const {
	int64_t now = playbackHandler.getActualSwungTickCount();

	if (currentPlaybackMode == &session) {
		Clip* waitFor = nullptr;
		uint32_t quantization = 0;
		if (mode_ == Mode::CLIP && clip_ != nullptr) {
			// As launching this clip would: the longest playing clip its length fits with, or its own length if
			// that goes into it a whole number of times
			waitFor = currentSong->getLongestActiveClipWithMultipleOrFactorLength(clip_->loopLength);
			if (waitFor != nullptr) {
				quantization = waitFor->loopLength;
				auto ownLength = static_cast<uint32_t>(clip_->loopLength);
				if (ownLength > 0 && ownLength < quantization && (quantization % ownLength) == 0) {
					quantization = ownLength;
				}
			}
		}
		else {
			// As launching a section would: the longest playing clip
			waitFor = currentSong->getLongestClip(false, true);
			if (waitFor != nullptr) {
				quantization = waitFor->loopLength;
			}
		}
		if (waitFor != nullptr && quantization > 0) {
			uint32_t pos = waitFor->getClipToRecordTo()->getActualCurrentPosAsIfPlayingInForwardDirection();
			return now + (quantization - (pos % quantization));
		}
	}

	// The arranger, or nothing playing to wait for: the next bar
	int32_t barLength = std::max<int32_t>(currentSong->getBarLength(), 1);
	return (now / barLength + 1) * barLength;
}

void AffectAll::leave() {
	if (playbackHandler.isEitherClockActive() && !playbackHandler.ticksLeftInCountIn) {
		leaving_ = true;
		restoreAt_ = launchPoint();
		// Make sure playback actions a tick there, even if nothing else plays on it
		int64_t ticksTilThen = restoreAt_ - playbackHandler.lastSwungTickActioned;
		if (ticksTilThen > 0 && ticksTilThen < playbackHandler.swungTicksTilNextEvent) {
			playbackHandler.swungTicksTilNextEvent = static_cast<int32_t>(ticksTilThen);
			playbackHandler.scheduleSwungTick();
		}
		popup(l10n::String::STRING_FOR_AFFECT_ALL_LEAVING);
		refreshLed();
	}
	else {
		restore();
		popup(l10n::String::STRING_FOR_AFFECT_ALL_RESTORED);
	}
}

bool AffectAll::ownerOf(ModelStackWithAutoParam const* modelStack, Owner& owner) const {
	// Only this song's own clips: a song still loading has model stacks of its own
	if (modelStack->song != currentSong || !modelStack->timelineCounterIsSet() || modelStack->paramCollection == nullptr
	    || modelStack->modControllable == nullptr) {
		return false;
	}
	TimelineCounter* counter = modelStack->getTimelineCounter();
	if (counter == static_cast<TimelineCounter*>(currentSong)) {
		return false; // The song's own master FX
	}
	Clip* clip = static_cast<Clip*>(counter); // The only other kind there is
	if (!covers(clip) || clip->output == nullptr || !isTrackable(modelStack->paramCollection->getParamKind())) {
		return false;
	}

	owner.clip = clip;
	owner.drum = nullptr;

	// The clip's own params, not one note's (MPE) or one row's
	if (modelStack->modControllable == clip->output->toModControllable()) {
		return modelStack->paramManager == &clip->paramManager;
	}
	if (!isKitClip(clip)) {
		return false;
	}
	for (Drum* drum = static_cast<Kit*>(clip->output)->firstDrum; drum != nullptr; drum = drum->next) {
		if (isSoundRow(drum)
		    && static_cast<ModControllable*>(static_cast<SoundDrum*>(drum)) == modelStack->modControllable) {
			owner.drum = static_cast<SoundDrum*>(drum);
			return true;
		}
	}
	return false;
}

AffectAll::Entry* AffectAll::entryFor(Owner const& owner, ModelStackWithAutoParam const* modelStack,
                                      int32_t valueBefore) {
	params::Kind kind = modelStack->paramCollection->getParamKind();
	for (Entry& entry : snapshot_) {
		if (entry.clip == owner.clip && entry.drum == owner.drum && entry.kind == kind
		    && entry.paramId == modelStack->paramId) {
			return &entry;
		}
	}
	if (snapshot_.size() >= kMaxEntries) {
		return nullptr;
	}
	// A setting a scene holds: what the snapshot remembers, moves and puts back is the track's own value underneath
	valueBefore = deluge::scenes::scenes.ownValue(modelStack->autoParam, valueBefore);
	snapshot_.push_back(
	    {owner.clip, owner.clip->output, owner.drum, nullptr, modelStack->paramId, valueBefore, 0, kind});
	return &snapshot_.back();
}

void AffectAll::remember(ModelStackWithAutoParam const* modelStack, int32_t valueBefore) {
	Owner owner;
	if (ownerOf(modelStack, owner)) {
		entryFor(owner, modelStack, valueBefore);
	}
}

void AffectAll::moveBy(Entry& entry, ModelStackWithAutoParam* modelStack, int64_t amount) {
	// From wherever it is now. What an end cuts off is kept, up to a full sweep, and comes back first on the way back
	constexpr int64_t kFullSweep = (int64_t)1 << 32;
	auto& sceneEngine = deluge::scenes::scenes;
	AutoParam* param = modelStack->autoParam;
	int64_t wanted = (int64_t)param->getCurrentValue() + entry.over + amount;
	int32_t value = clampToParam(wanted);
	entry.over = std::clamp<int64_t>(wanted - value, -kFullSweep, kFullSweep);
	// A setting a scene holds: the move is heard on top of the scene, and the track's own value stays underneath
	if (sceneEngine.rideTo(param, value)) {
		return;
	}
	busy_ = true;
	param->setCurrentValueInResponseToUserInput(value, modelStack, false);
	busy_ = false;
}

AffectAll::Knob AffectAll::modEncoderTurned(ModelStackWithAutoParam* modelStack, int32_t whichModEncoder,
                                            int32_t offset) {
	if (mode_ == Mode::OFF || !stillValid() || modelStack->song != currentSong || !modelStack->timelineCounterIsSet()
	    || modelStack->paramCollection == nullptr) {
		return Knob::NOT_OURS;
	}
	params::Kind kind = modelStack->paramCollection->getParamKind();

	// Song view: every track's own control for this knob, and the song's master FX stay put
	if (modelStack->getTimelineCounter() == static_cast<TimelineCounter*>(currentSong)) {
		if (mode_ != Mode::SONG || kind != params::Kind::UNPATCHED_GLOBAL
		    || modelStack->modControllable != static_cast<ModControllable*>(&currentSong->globalEffectable)) {
			return Knob::NOT_OURS;
		}
		songKnobTurned(modelStack, whichModEncoder, offset);
		return Knob::DONE;
	}

	Owner owner;
	if (!ownerOf(modelStack, owner)) {
		return Knob::NOT_OURS;
	}

	// A kit's all voices: every sound row's own control on this knob moves the same number of knob steps
	if (owner.drum != nullptr && isRowParam(kind)) {
		rowKnobTurned(owner, modelStack, whichModEncoder, offset);
		return Knob::DONE;
	}

	// Anything else the snapshot covers: the normal knob move, remembered, and never recorded
	if (entryFor(owner, modelStack, modelStack->autoParam->getCurrentValue()) == nullptr) {
		return Knob::NOT_OURS;
	}
	return Knob::TRACKED;
}

void AffectAll::rowKnobTurned(Owner const& owner, ModelStackWithAutoParam* modelStack, int32_t whichModEncoder,
                              int32_t offset) {
	Kit* kit = static_cast<Kit*>(owner.clip->output);
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (!isSoundRow(drum)) {
			continue;
		}
		auto* row = static_cast<SoundDrum*>(drum);
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* onRow = knobOnRow(modelStackMemory, owner.clip, row, whichModEncoder);
		if (onRow == nullptr) {
			continue;
		}
		Entry* entry = entryFor({owner.clip, row}, onRow, onRow->autoParam->getCurrentValue());
		if (entry != nullptr) {
			moveBy(*entry, onRow, knobStep(onRow) * offset);
		}
	}

	params::Kind kind = modelStack->paramCollection->getParamKind();
	int32_t knobPos =
	    modelStack->paramCollection->paramValueToKnobPos(modelStack->autoParam->getCurrentValue(), modelStack);
	view.displayModEncoderValuePopup(kind, modelStack->paramId, knobPos);
	view.sendMidiFollowFeedback(modelStack, knobPos);
}

bool AffectAll::kitKnobOnRows(int32_t whichModEncoder, int32_t offset) {
	if (view.modLength != 0) {
		return false; // Holding a step: nothing of the kit's to parameter lock here
	}
	Clip* clip = kitClipWithEmptyKnob(whichModEncoder);
	if (clip == nullptr) {
		return false;
	}
	auto* kit = static_cast<Kit*>(clip->output);
	auto& sceneEngine = deluge::scenes::scenes;
	bool locking = sceneEngine.arming(); // Scenes: each row's control is locked into the scene instead
	bool tracked = !locking && mode_ != Mode::OFF && stillValid() && covers(clip);
	bool any = false;

	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (!isSoundRow(drum)) {
			continue;
		}
		auto* row = static_cast<SoundDrum*>(drum);
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* onRow = knobOnRowInClip(modelStackMemory, clip, row, whichModEncoder);
		if (onRow == nullptr) {
			continue;
		}
		any = true;
		if (locking) {
			sceneEngine.lockTurn(onRow, offset);
			continue;
		}
		int64_t amount = knobStep(onRow) * offset;
		if (tracked) {
			// A snapshot is on: it goes back with everything else
			Entry* entry = entryFor({clip, row}, onRow, onRow->autoParam->getCurrentValue());
			if (entry != nullptr) {
				moveBy(*entry, withoutAutomation(onRow), amount);
			}
		}
		// A setting a scene holds: the row's own value moves underneath it
		else if (sceneEngine.nudgeHeld(onRow->autoParam, amount)) {
			continue;
		}
		else {
			withoutAutomation(onRow);
			int32_t value = clampToParam((int64_t)onRow->autoParam->getCurrentValue() + amount);
			onRow->autoParam->setCurrentValueInResponseToUserInput(value, onRow, false);
		}
	}
	if (!any) {
		return false;
	}

	// Each row sits somewhere else: show the selected one's
	char modelStackMemory[MODEL_STACK_MAX_SIZE];
	SoundDrum* shown = nullptr;
	ModelStackWithAutoParam* onRow = nullptr;
	if (isSoundRow(kit->selectedDrum)) {
		shown = static_cast<SoundDrum*>(kit->selectedDrum);
		onRow = knobOnRowInClip(modelStackMemory, clip, shown, whichModEncoder);
	}
	for (Drum* drum = kit->firstDrum; drum != nullptr && onRow == nullptr; drum = drum->next) {
		if (isSoundRow(drum)) {
			shown = static_cast<SoundDrum*>(drum);
			onRow = knobOnRowInClip(modelStackMemory, clip, shown, whichModEncoder);
		}
	}
	if (onRow != nullptr) {
		params::Kind kind = onRow->paramCollection->getParamKind();
		int32_t knobPos = onRow->paramCollection->paramValueToKnobPos(onRow->autoParam->getCurrentValue(), onRow);
		view.displayModEncoderValuePopup(kind, onRow->paramId, knobPos);
		view.sendMidiFollowFeedback(onRow, knobPos);
	}
	view.setKnobIndicatorLevel(whichModEncoder);
	return true;
}

int32_t AffectAll::kitKnobPosOnRows(int32_t whichModEncoder) const {
	Clip* clip = kitClipWithEmptyKnob(whichModEncoder);
	if (clip == nullptr) {
		return kNoKnobPos;
	}
	auto* kit = static_cast<Kit*>(clip->output);
	char modelStackMemory[MODEL_STACK_MAX_SIZE];
	ModelStackWithThreeMainThings* modelStack = nullptr;
	ModelStackWithAutoParam* onRow = nullptr;
	// For the LEDs: just look, never make anything
	auto look = [&](Drum* drum) {
		auto* row = static_cast<SoundDrum*>(drum);
		modelStack = rowModelStack(modelStackMemory, clip, row);
		if (modelStack == nullptr) {
			return;
		}
		ModelStackWithAutoParam* withParam = row->getParamFromModEncoder(whichModEncoder, modelStack, false);
		if (withParam != nullptr && withParam->autoParam != nullptr
		    && isRowParam(withParam->paramCollection->getParamKind())) {
			onRow = withParam;
		}
	};
	if (isSoundRow(kit->selectedDrum)) {
		look(kit->selectedDrum);
	}
	for (Drum* drum = kit->firstDrum; drum != nullptr && onRow == nullptr; drum = drum->next) {
		if (isSoundRow(drum)) {
			look(drum);
		}
	}
	if (onRow == nullptr) {
		return kNoKnobPos;
	}
	return onRow->paramCollection->paramValueToKnobPos(onRow->autoParam->getCurrentValue(), onRow);
}

void AffectAll::songKnobTurned(ModelStackWithAutoParam* modelStack, int32_t whichModEncoder, int32_t offset) {
	int32_t modKnobMode = std::clamp<int32_t>(*currentSong->globalEffectable.getModKnobMode(), 0, kNumModButtons - 1);
	whichModEncoder = std::clamp<int32_t>(whichModEncoder, 0, kNumPhysicalModKnobs - 1);

	for (Output* output = currentSong->firstOutput; output != nullptr; output = output->next) {
		// The clip the track is playing, or would play: the one its sound comes from
		Clip* clip = output->getActiveClip();
		if (clip == nullptr || clip->output != output) {
			continue;
		}
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* onTrack =
		    songKnobOnTrack(modelStackMemory, output, clip, modelStack->paramId, modKnobMode, whichModEncoder);
		if (onTrack == nullptr) {
			continue;
		}
		Entry* entry = entryFor({clip, nullptr}, onTrack, onTrack->autoParam->getCurrentValue());
		if (entry != nullptr) {
			moveBy(*entry, onTrack, knobStep(onTrack) * offset);
		}
	}

	// Each track sits somewhere else, so show how far this knob has taken them all
	int16_t& steps = songSteps_[modKnobMode * kNumPhysicalModKnobs + whichModEncoder];
	steps = static_cast<int16_t>(std::clamp<int32_t>(steps + offset, -999, 999));
	char buffer[24];
	char* text = buffer;
	if (display->haveOLED()) {
		static const char label[] = "All tracks ";
		std::copy(label, label + sizeof(label) - 1, buffer);
		text += sizeof(label) - 1;
		if (steps > 0) {
			*text++ = '+';
		}
	}
	intToString(steps, text);
	display->displayPopup(buffer);
}

void AffectAll::menuValueChanged(ModelStackWithAutoParam const* modelStack, int32_t oldValue) {
	if (mode_ == Mode::OFF || !stillValid() || modelStack->autoParam == nullptr) {
		return;
	}
	Owner owner;
	if (!ownerOf(modelStack, owner)) {
		return;
	}
	// The menu has already set the row or track it's on: that much just needs remembering
	entryFor(owner, modelStack, oldValue);

	params::Kind kind = modelStack->paramCollection->getParamKind();
	if (owner.drum == nullptr || !isRowParam(kind)) {
		return;
	}

	// A kit's all voices: the other sound rows move the same way
	int64_t delta = (int64_t)modelStack->autoParam->getCurrentValue() - oldValue;
	Kit* kit = static_cast<Kit*>(owner.clip->output);
	for (Drum* drum = kit->firstDrum; drum != nullptr; drum = drum->next) {
		if (!isSoundRow(drum) || drum == owner.drum) {
			continue;
		}
		auto* row = static_cast<SoundDrum*>(drum);
		uint32_t paramId = sameJobOn(owner.drum, row, kind, modelStack->paramId);
		if (paramId == params::kNoParamID) {
			continue;
		}
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* onRow =
		    withoutAutomation(findParam(modelStackMemory, owner.clip, row, kind, static_cast<int32_t>(paramId)));
		if (onRow == nullptr) {
			continue;
		}
		Entry* entry = entryFor({owner.clip, row}, onRow, onRow->autoParam->getCurrentValue());
		if (entry != nullptr) {
			moveBy(*entry, onRow, delta);
		}
	}
}

void AffectAll::restore() {
	InstrumentClip* kitClip = nullptr;
	bool songAffectEntireOff = false;
	if (song_ == currentSong) {
		busy_ = true;
		for (Entry const& entry : snapshot_) {
			// The clip can have left the song (deleted, kept only for undo) or been given another instrument
			if (!clipInSong(entry.clip) || entry.clip->output != entry.output) {
				continue;
			}
			if (entry.drum != nullptr
			    && (!isKitClip(entry.clip) || !rowInKit(static_cast<Kit*>(entry.output), entry.drum))) {
				continue;
			}
			char modelStackMemory[MODEL_STACK_MAX_SIZE];
			ModelStackWithAutoParam* modelStack =
			    withoutAutomation(findParam(modelStackMemory, entry.clip, entry.drum, entry.kind, entry.paramId));
			if (modelStack == nullptr) {
				continue;
			}
			// A setting a scene holds: the snapshot's move comes off the top, and the scene sounds as it did
			if (deluge::scenes::scenes.setOwn(modelStack->autoParam, entry.value)) {
				continue;
			}
			// Only the clip a track is playing drives its sound (and sends its MIDI): any other just gets the value
			if (entry.output->getActiveClip() == entry.clip) {
				modelStack->autoParam->setCurrentValueInResponseToUserInput(entry.value, modelStack, false);
			}
			else {
				modelStack->autoParam->currentValue = entry.value;
			}
		}
		busy_ = false;
		deluge::scenes::scenes.dropRides();

		if (kitClip_ != nullptr && clipInSong(kitClip_)) {
			kitClip_->affectEntire = affectEntireBefore_;
			kitClip = kitClip_;
		}
		if (songAffectEntireForced_) {
			currentSong->affectEntire = false;
			songAffectEntireOff = true;
		}
	}

	forget();

	indicator_leds::stopLedBlinking(IndicatorLED::AFFECT_ENTIRE);
	if (getCurrentUI() == &soundEditor) {
		return;
	}
	if (kitClip != nullptr && rootUIIsClipMinderScreen() && getCurrentClip() == kitClip) {
		view.setActiveModControllableTimelineCounter(kitClip); // Knobs back to the kit's FX if they were there
	}
	else if (songAffectEntireOff && !rootUIIsClipMinderScreen() && getCurrentUI() == getRootUI()) {
		view.setActiveModControllableTimelineCounter(currentSong); // Song view's knobs back off the master FX
	}
	else {
		view.setModLedStates();
		view.setKnobIndicatorLevels();
	}
}

void AffectAll::forget() {
	mode_ = Mode::OFF;
	clip_ = nullptr;
	kitClip_ = nullptr;
	song_ = nullptr;
	leaving_ = false;
	fileOpen_ = false;
	songAffectEntireForced_ = false;
	snapshot_.clear();
}

int32_t AffectAll::processTick(int64_t swungTick) {
	if (!leaving_) {
		return std::numeric_limits<int32_t>::max();
	}
	if (swungTick >= restoreAt_) {
		restore(); // Before the clips play the first hits there
		return std::numeric_limits<int32_t>::max();
	}
	return static_cast<int32_t>(std::min<int64_t>(restoreAt_ - swungTick, std::numeric_limits<int32_t>::max()));
}

void AffectAll::playbackStopped() {
	if (leaving_) {
		restore();
	}
}

void AffectAll::refreshLed() {
	if (mode_ == Mode::OFF || song_ != currentSong) {
		return;
	}
	bool covered = rootUIIsClipMinderScreen() ? covers(getCurrentClip()) : (mode_ == Mode::SONG);
	if (covered) {
		indicator_leds::blinkLed(IndicatorLED::AFFECT_ENTIRE, 255, leaving_ ? 1 : 0);
	}
}

void AffectAll::clipGone(Clip* clip) {
	if (mode_ == Mode::OFF) {
		return;
	}
	std::erase_if(snapshot_, [clip](Entry const& entry) { return entry.clip == clip; });
	if (static_cast<Clip*>(kitClip_) == clip) {
		kitClip_ = nullptr;
	}
	if (clip_ == clip) {
		deluge::scenes::scenes.dropRides();
		forget();
		indicator_leds::stopLedBlinking(IndicatorLED::AFFECT_ENTIRE);
	}
}

void AffectAll::outputGone(Output* output) {
	if (mode_ == Mode::OFF) {
		return;
	}
	std::erase_if(snapshot_, [output](Entry const& entry) { return entry.output == output; });
}

void AffectAll::songGone(Song* song) {
	if (mode_ != Mode::OFF && song_ == song) {
		forget();
		indicator_leds::stopLedBlinking(IndicatorLED::AFFECT_ENTIRE);
	}
}

void AffectAll::fileOpened() {
	fileOpen_ = false;
	if (mode_ == Mode::OFF || song_ != currentSong || snapshot_.empty()) {
		return;
	}
	// Find each param once, so writing the file only has to compare pointers
	for (Entry& entry : snapshot_) {
		entry.fileParam = nullptr;
		if (!clipInSong(entry.clip) || entry.clip->output != entry.output) {
			continue;
		}
		if (entry.drum != nullptr
		    && (!isKitClip(entry.clip) || !rowInKit(static_cast<Kit*>(entry.output), entry.drum))) {
			continue;
		}
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* modelStack =
		    findParam(modelStackMemory, entry.clip, entry.drum, entry.kind, entry.paramId);
		if (modelStack != nullptr) {
			entry.fileParam = modelStack->autoParam;
		}
	}
	fileOpen_ = true;
}

int32_t AffectAll::valueBefore(AutoParam const* param, int32_t currentValue) const {
	for (Entry const& entry : snapshot_) {
		if (entry.fileParam == param) {
			return entry.value;
		}
	}
	return currentValue;
}

} // namespace deluge::affect_all
