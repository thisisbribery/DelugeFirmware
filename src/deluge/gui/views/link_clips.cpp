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

#include "gui/views/link_clips.h"
#include "definitions_cxx.hpp"
#include "gui/ui/ui.h"
#include "gui/ui_timer_manager.h"
#include "gui/views/affect_all.h"
#include "gui/views/view.h"
#include "hid/buttons.h"
#include "hid/display/display.h"
#include "hid/led/indicator_leds.h"
#include "model/action/action.h"
#include "model/action/action_logger.h"
#include "model/clip/clip.h"
#include "model/clip/instrument_clip.h"
#include "model/drum/drum.h"
#include "model/instrument/kit.h"
#include "model/model_stack.h"
#include "model/note/note_row.h"
#include "model/output.h"
#include "model/song/clip_iterators.h"
#include "model/song/song.h"
#include "modulation/automation/auto_param.h"
#include "modulation/midi/midi_param.h"
#include "modulation/midi/midi_param_collection.h"
#include "modulation/params/param_collection.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_node.h"
#include "modulation/params/param_set.h"
#include "modulation/patch/patch_cable_set.h"
#include <algorithm>

namespace deluge::link_clips {

namespace {

int32_t suspendCount = 0;    ///< Undo / redo is restoring params: nothing it does is a user edit to mirror
int32_t wholeTrackCount = 0; ///< A mixer move: a track's own settings go to its other clips, linked or not
bool mirroring = false;      ///< Inside a mirror or copy: the notifies it sends to the other clips are not new edits

bool affectEntireDown = false; ///< AFFECT ENTIRE is held, and holdClip / holdAffectEntire describe the press
Clip* holdClip = nullptr;      ///< The clip it went down in
bool holdAffectEntire = false; ///< That clip's AFFECT ENTIRE before the press (a kit toggles it on the press)

constexpr int32_t kPulseRestMs = 1600; ///< LED in its usual state
constexpr int32_t kPulseMs = 400;      ///< then the other way, once per cycle

bool pulseOpposite = false; ///< The LED is showing the opposite of AFFECT ENTIRE's state right now

bool instrumentClipAffectEntire(Clip* clip) {
	return clip != nullptr && clip->type == ClipType::INSTRUMENT && static_cast<InstrumentClip*>(clip)->affectEntire;
}

bool isKitClip(Clip* clip) {
	return clip != nullptr && clip->output != nullptr && clip->output->type == OutputType::KIT;
}

/// The clip on screen, if a clip view is the root UI
Clip* clipViewClip() {
	return rootUIIsClipMinderScreen() ? getCurrentClip() : nullptr;
}

/// Whether a kit row's settings are linked: its own LINK / EXCL, else the kit's
bool rowLinked(Drum const* drum, Output const* kit) {
	if (drum == nullptr) {
		return false;
	}
	switch (drum->rowLink) {
	case Drum::RowLink::LINK:
		return true;
	case Drum::RowLink::EXCLUDE:
		return false;
	default:
		return kit != nullptr && kit->linkClips;
	}
}

/// Whether what the gold knobs move right now is linked: the selected row on a kit with AFFECT ENTIRE off, else the
/// track
bool targetLinked(Clip* clip) {
	if (clip == nullptr || clip->output == nullptr) {
		return false;
	}
	if (isKitClip(clip) && !instrumentClipAffectEntire(clip)) {
		return rowLinked(static_cast<Kit*>(clip->output)->selectedDrum, clip->output);
	}
	return clip->output->linkClips;
}

/// How far an automated param can move by delta with every node and its current value staying in [low, high]. Never
/// moves the other way, even if the curve is already outside the range.
int32_t curveRoom(AutoParam* param, int64_t delta, int32_t low, int32_t high) {
	int64_t top = param->currentValue;
	int64_t bottom = param->currentValue;
	for (int32_t i = 0; i < param->nodes.getNumElements(); i++) {
		const int64_t value = param->nodes.getElement(i)->value;
		top = std::max(top, value);
		bottom = std::min(bottom, value);
	}
	if (delta > 0) {
		return static_cast<int32_t>(std::clamp<int64_t>(high - top, 0, delta));
	}
	return static_cast<int32_t>(std::clamp<int64_t>(low - bottom, delta, 0));
}

/// The clip you are on wins: every setting of a kit row (drum) or of the track itself (drum == nullptr) in
/// sourceClip goes onto the same row or track in its other clips. Values, automation (repeated to fill a longer clip,
/// cut for a shorter one; automation only the other clip had is deleted), patch cables and MIDI CCs. Called when
/// something goes from unlinked to linked.
void copyToOtherClips(Clip* sourceClip, Drum* drum) {
	if (sourceClip == nullptr || sourceClip->output == nullptr || currentSong == nullptr) {
		return;
	}
	Output* output = sourceClip->output;
	ModControllable* modControllable = nullptr;
	ParamManagerForTimeline* source = nullptr;
	int32_t sourceLength = sourceClip->loopLength;
	if (drum != nullptr) {
		if (sourceClip->type != ClipType::INSTRUMENT) {
			return;
		}
		int32_t sourceIndex = 0;
		NoteRow* sourceRow = static_cast<InstrumentClip*>(sourceClip)->getNoteRowForDrum(drum, &sourceIndex);
		if (sourceRow == nullptr) {
			return;
		}
		modControllable = drum->toModControllable();
		source = &sourceRow->paramManager;
		if (sourceRow->loopLengthIfIndependent) {
			sourceLength = sourceRow->loopLengthIfIndependent;
		}
	}
	else {
		modControllable = output->toModControllable();
		source = &sourceClip->paramManager;
	}
	if (modControllable == nullptr) {
		return;
	}

	for (Clip* other : AllClips::everywhere(currentSong)) {
		if (other == sourceClip || other->output != output) {
			continue;
		}
		NoteRow* row = nullptr;
		int32_t rowIndex = 0;
		ParamManagerForTimeline* destination = nullptr;
		int32_t length = other->loopLength;
		if (drum != nullptr) {
			if (other->type != ClipType::INSTRUMENT) {
				continue;
			}
			row = static_cast<InstrumentClip*>(other)->getNoteRowForDrum(drum, &rowIndex);
			if (row == nullptr) {
				continue;
			}
			destination = &row->paramManager;
			if (row->loopLengthIfIndependent) {
				length = row->loopLengthIfIndependent;
			}
		}
		else {
			destination = &other->paramManager;
		}

		for (int32_t s = 0; s < PARAM_COLLECTIONS_STORAGE_NUM; s++) {
			ParamCollection* from = source->summaries[s].paramCollection;
			ParamCollection* to = destination->summaries[s].paramCollection;
			if (from == nullptr || to == nullptr) {
				continue;
			}
			const auto kind = from->getParamKind();
			if (kind != to->getParamKind()) {
				continue;
			}

			// The param as the source clip has it; nullptr = the source has none (a cable or CC only this clip had)
			auto setTo = [&](int32_t paramId, AutoParam* fromParam, bool allowCreation) {
				char memory[MODEL_STACK_MAX_SIZE];
				ModelStackWithParamId* withId = setupModelStackWithSong(memory, currentSong)
				                                    ->addTimelineCounter(other)
				                                    ->addNoteRow(rowIndex, row)
				                                    ->addOtherTwoThings(modControllable, destination)
				                                    ->addParamCollectionSummary(&destination->summaries[s])
				                                    ->addParamId(paramId);
				ModelStackWithAutoParam* target = to->getAutoParamFromId(withId, allowCreation);
				if (target == nullptr || target->autoParam == nullptr) {
					return;
				}
				AutoParam* param = target->autoParam;
				const bool automatedBefore = param->isAutomated();
				const bool zeroWhenMissing = kind == modulation::params::Kind::PATCH_CABLE;
				if (fromParam == nullptr) {
					if (!automatedBefore && (!zeroWhenMissing || param->currentValue == 0)) {
						return;
					}
				}
				else if (!automatedBefore && !fromParam->isAutomated()
				         && param->currentValue == fromParam->currentValue) {
					return;
				}
				const int32_t before = param->currentValue;
				actionLogger.recordUnautomatedParamChange(target);
				param->nodes.empty();
				if (fromParam == nullptr) {
					if (zeroWhenMissing) {
						param->currentValue = 0; // The cable goes
					}
				}
				else {
					param->cloneFrom(fromParam, true);
					if (param->isAutomated() && length != sourceLength) {
						if (length > sourceLength) {
							param->generateRepeats(sourceLength, length, false);
						}
						else {
							param->trimToLength(length, nullptr, target);
						}
					}
				}
				// Every clip keeps track of which of its params are automated; only the playing one changes the sound
				mirroring = true;
				to->notifyParamModifiedInSomeWay(target, before, true, automatedBefore, param->isAutomated());
				mirroring = false;
			};

			switch (kind) {
			case modulation::params::Kind::PATCH_CABLE: {
				auto* fromCables = static_cast<PatchCableSet*>(from);
				auto* toCables = static_cast<PatchCableSet*>(to);
				for (int32_t i = 0; i < fromCables->numPatchCables; i++) {
					PatchCable& cable = fromCables->patchCables[i];
					setTo(PatchCableSet::getParamId(cable.destinationParamDescriptor, cable.from), &cable.param, true);
				}
				// Cables only this clip had go. Backwards: a cable at 0 may be deleted as we go
				for (int32_t i = toCables->numPatchCables - 1; i >= 0; i--) {
					if (i >= toCables->numPatchCables) {
						continue;
					}
					PatchCable& cable = toCables->patchCables[i];
					if (fromCables->getPatchCableIndex(cable.from, cable.destinationParamDescriptor) == 255) {
						setTo(PatchCableSet::getParamId(cable.destinationParamDescriptor, cable.from), nullptr, false);
					}
				}
				break;
			}
			case modulation::params::Kind::MIDI: {
				auto* fromCCs = static_cast<MIDIParamCollection*>(from);
				auto* toCCs = static_cast<MIDIParamCollection*>(to);
				for (int32_t i = 0; i < fromCCs->params.getNumElements(); i++) {
					MIDIParam* cc = fromCCs->params.getElement(i);
					setTo(cc->cc, &cc->param, true);
				}
				// CCs only this clip automated lose their automation. Backwards: an emptied CC may be removed as we go
				for (int32_t i = toCCs->params.getNumElements() - 1; i >= 0; i--) {
					if (i >= toCCs->params.getNumElements()) {
						continue;
					}
					const int32_t number = toCCs->params.getElement(i)->cc;
					if (fromCCs->params.getParamFromCC(number) == nullptr) {
						setTo(number, nullptr, false);
					}
				}
				break;
			}
			case modulation::params::Kind::PATCHED:
			case modulation::params::Kind::UNPATCHED_SOUND:
			case modulation::params::Kind::UNPATCHED_GLOBAL: {
				auto* fromSet = static_cast<ParamSet*>(from);
				for (int32_t p = 0; p < fromSet->getNumParams(); p++) {
					setTo(p, &fromSet->params[p], false);
				}
				break;
			}
			default:
				break; // MPE expression stays with each clip's notes
			}
		}
	}
}

/// Turning a kit's LINK on: the rows that follow it come over from this clip too
void copyFollowingRows(Clip* sourceClip) {
	if (sourceClip == nullptr || sourceClip->type != ClipType::INSTRUMENT || sourceClip->output == nullptr
	    || sourceClip->output->type != OutputType::KIT) {
		return;
	}
	for (Drum* drum = static_cast<Kit*>(sourceClip->output)->firstDrum; drum != nullptr; drum = drum->next) {
		if (drum->rowLink == Drum::RowLink::FOLLOW) {
			copyToOtherClips(sourceClip, drum);
		}
	}
}

void linkPopup(bool on, bool kit) {
	if (display->haveOLED()) {
		display->displayPopup(kit ? (on ? "Kit linked" : "Kit unlinked") : (on ? "Clips linked" : "Clips unlinked"));
	}
	else {
		display->displayPopup(on ? "LINK" : "UNLK");
	}
}

void rowPopup(Drum const* drum, Output const* kit) {
	const bool excluded = drum->rowLink == Drum::RowLink::EXCLUDE;
	const bool linked = rowLinked(drum, kit);
	if (display->haveOLED()) {
		display->displayPopup(excluded ? "Row excluded" : linked ? "Row linked" : "Row unlinked");
	}
	else {
		display->displayPopup(excluded ? "EXCL" : linked ? "LINK" : "UNLK");
	}
}

void refreshAfterChange() {
	if (rootUIIsClipMinderScreen() && getCurrentUI() == getRootUI()) {
		view.setLedStates();
	}
}

} // namespace

bool isLinked(Output const* output) {
	return output != nullptr && output->linkClips;
}

namespace {

/// The edited param, worked out from its ModelStack, if it is one LINK should mirror
struct Source {
	Clip* clip;
	Output* output;
	Drum* drum; ///< The kit row, or nullptr for the clip's own settings
	int32_t summaryIndex;
	modulation::params::Kind kind;
	int32_t loopLength; ///< The row's own length if it has one, else the clip's
};

bool findLinkedSource(ModelStackWithAutoParam const* modelStack, Source& source, bool wholeTrack = false) {
	if (suspendCount != 0 || mirroring || !modelStack->timelineCounterIsSet()) {
		return false;
	}
	// Only clips of the song that is playing. The timeline can also be a Song: the current one, or one still being
	// set up or loaded (its tempo is written before it becomes current), so never take a song for a clip.
	TimelineCounter* counter = modelStack->getTimelineCounter();
	if (currentSong == nullptr || modelStack->song != currentSong || counter == currentSong
	    || counter == modelStack->song) {
		return false;
	}
	Clip* clip = static_cast<Clip*>(counter);
	Output* output = clip->output;
	if (output == nullptr || modelStack->autoParam == nullptr) {
		return false;
	}

	ParamCollection* collection = modelStack->paramCollection;
	ParamManager* paramManager = modelStack->paramManager;
	if (collection == nullptr || paramManager == nullptr || modelStack->summary == nullptr) {
		return false;
	}
	const auto kind = collection->getParamKind();
	if (kind == modulation::params::Kind::EXPRESSION || kind == modulation::params::Kind::NONE) {
		return false;
	}
	const int32_t summaryIndex = static_cast<int32_t>(modelStack->summary - paramManager->summaries);
	if (summaryIndex < 0 || summaryIndex >= PARAM_COLLECTIONS_STORAGE_NUM) {
		return false;
	}

	// A kit row's own settings, or the clip's (a synth, the kit itself, an audio or MIDI clip)
	NoteRow* row = modelStack->getNoteRowAllowNull();
	Drum* drum = nullptr;
	int32_t loopLength = clip->loopLength;
	if (row != nullptr && paramManager == &row->paramManager) {
		drum = row->drum;
		if (drum == nullptr) {
			return false;
		}
		if (row->loopLengthIfIndependent) {
			loopLength = row->loopLengthIfIndependent;
		}
	}
	else if (paramManager != &clip->paramManager) {
		return false; // Some other ParamManager (a backup): leave it
	}
	// A kit row links on its own switch; everything else on the track's
	if (drum != nullptr ? !rowLinked(drum, output) : !(output->linkClips || wholeTrack)) {
		return false;
	}
	source = Source{clip, output, drum, summaryIndex, kind, loopLength};
	return true;
}

/// Calls fn(target, targetLoopLength, isActiveClip) for the same param in each other clip of the source's track
template <typename Fn>
void forEachTarget(ModelStackWithAutoParam const* modelStack, Source const& source, bool allowCreation, Fn fn) {
	for (Clip* other : AllClips::everywhere(currentSong)) {
		if (other == source.clip || other->output != source.output) {
			continue;
		}
		ParamManagerForTimeline* otherManager = nullptr;
		NoteRow* otherRow = nullptr;
		int32_t otherRowIndex = 0;
		int32_t loopLength = other->loopLength;
		if (source.drum != nullptr) {
			if (other->type != ClipType::INSTRUMENT) {
				continue;
			}
			otherRow = static_cast<InstrumentClip*>(other)->getNoteRowForDrum(source.drum, &otherRowIndex);
			if (otherRow == nullptr) {
				continue;
			}
			otherManager = &otherRow->paramManager;
			if (otherRow->loopLengthIfIndependent) {
				loopLength = otherRow->loopLengthIfIndependent;
			}
		}
		else {
			otherManager = &other->paramManager;
		}
		ParamCollectionSummary* summary = &otherManager->summaries[source.summaryIndex];
		if (summary->paramCollection == nullptr || summary->paramCollection->getParamKind() != source.kind) {
			continue;
		}

		char memory[MODEL_STACK_MAX_SIZE];
		ModelStackWithParamId* withId = setupModelStackWithSong(memory, currentSong)
		                                    ->addTimelineCounter(other)
		                                    ->addNoteRow(otherRowIndex, otherRow)
		                                    ->addOtherTwoThings(modelStack->modControllable, otherManager)
		                                    ->addParamCollectionSummary(summary)
		                                    ->addParamId(modelStack->paramId);
		ModelStackWithAutoParam* target = summary->paramCollection->getAutoParamFromId(withId, allowCreation);
		if (target == nullptr || target->autoParam == nullptr || target->autoParam == modelStack->autoParam) {
			continue; // Not in that clip (a patch cable it doesn't have)
		}
		fn(target, loopLength, source.output->getActiveClip() == other);
	}
}

/// Snapshot a target for undo, in the action the source's own edit went into when there is one still open
void recordForUndo(ModelStackWithAutoParam const* target) {
	Action* open = actionLogger.firstAction[BEFORE];
	if (open != nullptr && open->openForAdditions) {
		open->recordParamChangeIfNotAlreadySnapshotted(target, false);
	}
	else {
		actionLogger.recordUnautomatedParamChange(target);
	}
}

} // namespace

Suspend::Suspend() {
	suspendCount++;
}
Suspend::~Suspend() {
	suspendCount--;
}

WholeTrack::WholeTrack() {
	wholeTrackCount++;
}
WholeTrack::~WholeTrack() {
	wholeTrackCount--;
}

void paramChanged(ModelStackWithAutoParam const* modelStack, int32_t oldValue, int32_t newValue, bool skip) {
	// Recorded automation, and a knob over this clip's own automation, stay out of this path: automationChanged()
	// handles recorded automation
	Source source;
	if (skip || newValue == oldValue || !findLinkedSource(modelStack, source, wholeTrackCount != 0)) {
		return;
	}

	// The range the knob covers, so a clip near an end stops there rather than wrapping or overshooting
	ParamCollection* collection = modelStack->paramCollection;
	auto* editable = const_cast<ModelStackWithAutoParam*>(modelStack);
	int32_t low = collection->knobPosToParamValue(-64, editable);
	int32_t high = collection->knobPosToParamValue(64, editable);
	if (low > high) {
		std::swap(low, high);
	}
	const int64_t delta = static_cast<int64_t>(newValue) - oldValue;

	forEachTarget(modelStack, source, false, [&](ModelStackWithAutoParam* target, int32_t, bool active) {
		AutoParam* param = target->autoParam;
		const int32_t before = param->currentValue;
		const bool automated = param->isAutomated();

		// Into the same undo step as the clip you turned it in
		actionLogger.recordUnautomatedParamChange(target);
		if (automated) {
			// The whole curve moves, but never past the knob's ends: it goes only as far as its highest (or lowest)
			// point can, so no point is pushed over and the shape is never flattened against an end
			param->shiftValues(curveRoom(param, delta, low, high));
		}
		else {
			param->currentValue =
			    static_cast<int32_t>(std::clamp<int64_t>(static_cast<int64_t>(before) + delta, low, high));
		}

		// Only the clip the track is playing drives its sound: tell that one, leave the rest as stored values
		if (active) {
			mirroring = true;
			target->paramCollection->notifyParamModifiedInSomeWay(target, before, automated, automated, automated);
			mirroring = false;
		}
	});
}

void automationChanged(ModelStackWithAutoParam const* modelStack) {
	Source source;
	if (!findLinkedSource(modelStack, source)) {
		return;
	}
	AutoParam* from = modelStack->autoParam;
	const bool cable = source.kind == modulation::params::Kind::PATCH_CABLE;

	// Each other clip gets this clip's automation as it now is: the same curve, repeated to fill a longer clip or cut
	// at the end of a shorter one
	forEachTarget(modelStack, source, cable && from->isAutomated(),
	              [&](ModelStackWithAutoParam* target, int32_t loopLength, bool) {
		              AutoParam* to = target->autoParam;
		              const int32_t before = to->currentValue;
		              const bool automatedBefore = to->isAutomated();
		              recordForUndo(target);

		              to->nodes.empty();
		              to->cloneFrom(from, true);
		              if (to->isAutomated() && loopLength != source.loopLength) {
			              if (loopLength > source.loopLength) {
				              to->generateRepeats(source.loopLength, loopLength, false);
			              }
			              else {
				              to->trimToLength(loopLength, nullptr, target);
			              }
		              }

		              // Every clip, playing or not, so each keeps track of which of its params are automated; only the
		              // playing one changes the sound
		              mirroring = true;
		              target->paramCollection->notifyParamModifiedInSomeWay(target, before, true, automatedBefore,
		                                                                    to->isAutomated());
		              mirroring = false;
	              });
}

void affectEntireButton(bool on) {
	affectEntireDown = on;
	if (on) {
		holdClip = rootUIIsClipMinderScreen() ? getCurrentClip() : nullptr;
		holdAffectEntire = instrumentClipAffectEntire(holdClip);
	}
}

bool clipPressedWithAffectEntire() {
	if (!rootUIIsClipMinderScreen() || getCurrentUI() != getRootUI() || Buttons::isShiftButtonPressed()) {
		return false;
	}
	Clip* clip = getCurrentClip();
	if (clip == nullptr || clip->output == nullptr) {
		return false;
	}

	// AFFECT ENTIRE as it was before this press: on a kit the press flipped it, put it back, the press was for LINK
	const bool affectEntireBefore =
	    (affectEntireDown && clip == holdClip) ? holdAffectEntire : instrumentClipAffectEntire(clip);
	if (clip->type == ClipType::INSTRUMENT && instrumentClipAffectEntire(clip) != affectEntireBefore) {
		auto* instrumentClip = static_cast<InstrumentClip*>(clip);
		instrumentClip->affectEntire = affectEntireBefore;
		view.setActiveModControllableTimelineCounter(instrumentClip);
	}

	// A kit with AFFECT ENTIRE off: the selected row
	if (isKitClip(clip) && !affectEntireBefore) {
		Drum* drum = static_cast<Kit*>(clip->output)->selectedDrum;
		if (drum == nullptr) {
			display->displayPopup(display->haveOLED() ? "Select a row first" : "ROW");
			return true;
		}
		// Kit linked: rows go LINK / EXCL. Kit not linked: a row links on its own, LINK / UNLK
		Output* kit = clip->output;
		Drum::RowLink mode;
		if (kit->linkClips) {
			mode = rowLinked(drum, kit) ? Drum::RowLink::EXCLUDE : Drum::RowLink::FOLLOW;
		}
		else {
			mode = rowLinked(drum, kit) ? Drum::RowLink::FOLLOW : Drum::RowLink::LINK;
		}
		setRowLink(drum, mode, false);
		rowPopup(drum, kit);
		return true;
	}

	setLinked(clip->output, !clip->output->linkClips, true);
	return true;
}

void setLinked(Output* output, bool on, bool popup) {
	if (output == nullptr) {
		return;
	}
	const bool turningOn = on && !output->linkClips;
	output->linkClips = on;
	// Linking: the clip you are on wins, its settings and automation go to all the track's other clips
	Clip* clip = getCurrentClip();
	if (turningOn && clip != nullptr && clip->output == output) {
		copyToOtherClips(clip, nullptr);
		copyFollowingRows(clip);
	}
	if (popup) {
		linkPopup(on, output->type == OutputType::KIT);
	}
	refreshAfterChange();
}

void setRowLink(Drum* drum, Drum::RowLink mode, bool popup) {
	if (drum == nullptr) {
		return;
	}
	Output* kit = getCurrentOutput();
	const bool wasLinked = rowLinked(drum, kit);
	drum->rowLink = mode;
	// Linking the row (off EXCL, or on in an unlinked kit): the row as it is in this clip goes to all the kit's other
	// clips, automation included
	Clip* clip = getCurrentClip();
	if (!wasLinked && rowLinked(drum, kit) && clip != nullptr && clip->output == kit) {
		copyToOtherClips(clip, drum);
	}
	if (popup) {
		rowPopup(drum, kit);
	}
	refreshAfterChange();
}

void refreshLed() {
	// The view has just set the LEDs to their usual states
	pulseOpposite = false;
	if (clipViewClip() != nullptr) {
		// Runs while a clip view is up, so picking a linked row starts the pulse within a cycle
		if (!uiTimerManager.isTimerSet(TimerName::LINK_PULSE)) {
			uiTimerManager.setTimer(TimerName::LINK_PULSE, kPulseRestMs);
		}
	}
	else {
		uiTimerManager.unsetTimer(TimerName::LINK_PULSE);
	}
}

void pulseTimerFired() {
	Clip* clip = clipViewClip();
	if (clip == nullptr) {
		pulseOpposite = false;
		return; // Left the clip views: their LEDs are someone else's now
	}
	// CLIP is lit in a clip view and blinks in automation view: the pulse dips it, and leaves the blink alone
	const bool clipBlinking = indicator_leds::getLedBlinkerIndex(IndicatorLED::CLIP_VIEW) != 255;
	if (!targetLinked(clip) || clipBlinking) {
		if (pulseOpposite) {
			pulseOpposite = false;
			if (!clipBlinking) {
				indicator_leds::setLedState(IndicatorLED::CLIP_VIEW, true);
			}
		}
		uiTimerManager.setTimer(TimerName::LINK_PULSE, kPulseRestMs);
		return;
	}
	pulseOpposite = !pulseOpposite;
	indicator_leds::setLedState(IndicatorLED::CLIP_VIEW, !pulseOpposite);
	uiTimerManager.setTimer(TimerName::LINK_PULSE, pulseOpposite ? kPulseMs : kPulseRestMs);
}

} // namespace deluge::link_clips
