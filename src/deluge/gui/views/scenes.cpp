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

#include "gui/views/scenes.h"
#include "extern.h"
#include "gui/ui/sound_editor.h"
#include "gui/ui/ui.h"
#include "gui/views/affect_all.h"
#include "gui/views/arranger_view.h"
#include "gui/views/automation_view.h"
#include "gui/views/session_view.h"
#include "gui/views/view.h"
#include "hid/buttons.h"
#include "hid/display/display.h"
#include "hid/led/indicator_leds.h"
#include "hid/matrix/matrix_driver.h"
#include "memory/general_memory_allocator.h"
#include "model/action/action.h"
#include "model/action/action_logger.h"
#include "model/clip/instrument_clip.h"
#include "model/consequence/consequence.h"
#include "model/instrument/kit.h"
#include "model/instrument/midi_instrument.h"
#include "model/model_stack.h"
#include "model/note/note_row.h"
#include "model/song/song.h"
#include "modulation/automation/auto_param.h"
#include "modulation/params/param_collection.h"
#include "modulation/params/param_manager.h"
#include "processing/engines/audio_engine.h"
#include "processing/sound/sound_drum.h"
#include "storage/storage_manager.h"
#include <algorithm>
#include <cstring>
#include <limits>
#include <new>

namespace params = deluge::modulation::params;

namespace deluge::scenes {

Scenes scenes{};

namespace {

/// Every clip of every locked track gets an entry while its scene is on the fader. Plenty for a big song
constexpr size_t kMaxHeld = 2048;

/// A lock at this value on a track's level is the track locked out of the scene
constexpr int32_t kLevelOut = std::numeric_limits<int32_t>::min();

/// The table is checked against the song this often even if nothing seemed to change (rows deleted, params moved)
constexpr uint32_t kRecheckSamples = kSampleRate * 2;

/// The params a scene can lock
bool isLockable(params::Kind kind) {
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

bool isKitClip(Clip const* clip) {
	return clip != nullptr && clip->type == ClipType::INSTRUMENT && clip->output != nullptr
	       && clip->output->type == OutputType::KIT;
}

bool clipInSong(Clip* clip) {
	return clip != nullptr
	       && (currentSong->sessionClips.getIndexForClip(clip) >= 0
	           || currentSong->arrangementOnlyClips.getIndexForClip(clip) >= 0);
}

bool outputInSong(Song* song, Output const* output) {
	for (Output* thisOutput = song->firstOutput; thisOutput != nullptr; thisOutput = thisOutput->next) {
		if (thisOutput == output) {
			return true;
		}
	}
	return false;
}

/// By pointer only: the row may have been deleted
bool rowInKit(Output* output, SoundDrum const* row) {
	if (output == nullptr || output->type != OutputType::KIT) {
		return false;
	}
	for (Drum* drum = static_cast<Kit*>(output)->firstDrum; drum != nullptr; drum = drum->next) {
		if (drum->type == DrumType::SOUND && static_cast<SoundDrum*>(drum) == row) {
			return true;
		}
	}
	return false;
}

int32_t clipCount() {
	return currentSong->sessionClips.getNumElements() + currentSong->arrangementOnlyClips.getNumElements();
}

/// One param by the kind and id a model stack gave for it: the song's own (clip nullptr), a clip's, or a kit row's.
/// The timeline counter is set.
ModelStackWithAutoParam* findParam(void* memory, Clip* clip, SoundDrum* drum, params::Kind kind, int32_t paramId) {
	ModelStackWithThreeMainThings* modelStack;
	if (clip == nullptr) {
		modelStack = currentSong->setupModelStackWithSongAsTimelineCounter(memory);
	}
	else if (clip->output == nullptr) {
		return nullptr;
	}
	else if (drum != nullptr) {
		if (!isKitClip(clip)) {
			return nullptr;
		}
		int32_t noteRowIndex;
		NoteRow* noteRow = static_cast<InstrumentClip*>(clip)->getNoteRowForDrum(drum, &noteRowIndex);
		if (noteRow == nullptr) {
			return nullptr;
		}
		modelStack = setupModelStackWithThreeMainThingsIncludingNoteRow(memory, currentSong, clip, noteRowIndex,
		                                                                noteRow, drum, &noteRow->paramManager);
	}
	else {
		modelStack = setupModelStackWithThreeMainThingsButNoNoteRow(
		    memory, currentSong, clip->output->toModControllable(), clip, &clip->paramManager);
	}
	if (modelStack == nullptr || modelStack->modControllable == nullptr || modelStack->paramManager == nullptr
	    || !modelStack->paramManager->containsAnyParamCollectionsIncludingExpression()) {
		return nullptr;
	}

	ModelStackWithAutoParam* withParam = nullptr;
	switch (kind) {
	case params::Kind::PATCHED:
		// Only a sound has these: a synth track's own, or a kit's sound row
		if (drum == nullptr && (clip == nullptr || clip->output->type != OutputType::SYNTH)) {
			return nullptr;
		}
		withParam = modelStack->getPatchedAutoParamFromId(paramId);
		break;
	case params::Kind::UNPATCHED_SOUND:
		if (drum == nullptr && (clip == nullptr || clip->output->type != OutputType::SYNTH)) {
			return nullptr;
		}
		withParam = modelStack->getUnpatchedAutoParamFromId(paramId);
		break;
	case params::Kind::UNPATCHED_GLOBAL:
		// The song's FX, a kit's FX, an audio track's FX
		if (drum != nullptr || (clip != nullptr && clip->output->type == OutputType::SYNTH)) {
			return nullptr;
		}
		withParam = modelStack->getUnpatchedAutoParamFromId(paramId);
		break;
	case params::Kind::PATCH_CABLE:
		if (drum == nullptr && (clip == nullptr || clip->output->type != OutputType::SYNTH)) {
			return nullptr;
		}
		withParam = modelStack->getPatchCableAutoParamFromId(paramId);
		break;
	case params::Kind::EXPRESSION:
		if (clip == nullptr) {
			return nullptr;
		}
		withParam = modelStack->getExpressionAutoParamFromID(paramId);
		break;
	case params::Kind::MIDI:
		if (clip == nullptr || drum != nullptr || clip->output->type != OutputType::MIDI_OUT) {
			return nullptr;
		}
		withParam =
		    static_cast<MIDIInstrument*>(clip->output)->getParamToControlFromInputMIDIChannel(paramId, modelStack);
		break;
	default:
		return nullptr;
	}
	if (withParam == nullptr || withParam->autoParam == nullptr || withParam->paramCollection == nullptr) {
		return nullptr;
	}
	return withParam;
}

void say(char const* onOled, char const* on7Seg) {
	display->displayPopup(display->haveOLED() ? onOled : on7Seg);
}

/// "A 3" style text: a letter and a scene number counted from 1
void sayScene(char const* word, char letter, int32_t scene) {
	char buffer[24];
	char* text = buffer;
	if (display->haveOLED()) {
		size_t length = std::min<size_t>(strlen(word), 12);
		std::copy(word, word + length, text);
		text += length;
		*text++ = ' ';
	}
	if (letter != 0) {
		*text++ = letter;
		*text++ = ' ';
	}
	if (scene >= 0) {
		intToString(scene + 1, text);
	}
	else {
		*text++ = '-';
		*text = 0;
	}
	display->displayPopup(buffer);
}

} // namespace

namespace {

/// One undo step: a scene's locks before a hold changed them, and after. Each one alive is on a list, so a track that
/// goes for good is taken out of them too
class ConsequenceSceneLocks final : public Consequence {
public:
	ConsequenceSceneLocks(int8_t scene, deluge::vector<Lock>&& before, deluge::vector<Lock> const& after)
	    : scene_(scene) {
		locks[BEFORE] = std::move(before);
		locks[AFTER] = after;
		nextLive = first;
		if (first != nullptr) {
			first->prevLive = this;
		}
		first = this;
	}
	~ConsequenceSceneLocks() override {
		if (prevLive != nullptr) {
			prevLive->nextLive = nextLive;
		}
		else {
			first = nextLive;
		}
		if (nextLive != nullptr) {
			nextLive->prevLive = prevLive;
		}
	}
	Error revert(TimeType time, ModelStack* modelStack) override {
		Song* song = modelStack->song;
		if (song == nullptr || scene_ < 0 || scene_ >= kNumScenes) {
			return Error::NONE;
		}
		song->scenes.locks[scene_] = locks[time];
		scenes.undoneOrRedone(song);
		return Error::NONE;
	}

	deluge::vector<Lock> locks[2];
	ConsequenceSceneLocks* prevLive = nullptr;
	ConsequenceSceneLocks* nextLive = nullptr;
	static inline ConsequenceSceneLocks* first = nullptr;

private:
	int8_t scene_;
};

bool sameLocks(deluge::vector<Lock> const& x, deluge::vector<Lock> const& y) {
	return std::equal(x.begin(), x.end(), y.begin(), y.end(), [](Lock const& l, Lock const& r) {
		return l.output == r.output && l.drum == r.drum && l.paramId == r.paramId && l.value == r.value
		       && l.kind == r.kind;
	});
}

} // namespace

template <typename F>
void Scenes::forEachKeptList(F&& f) {
	f(undo_);
	for (deluge::vector<Lock>& before : pendingBefore_) {
		f(before);
	}
	for (ConsequenceSceneLocks* c = ConsequenceSceneLocks::first; c != nullptr; c = c->nextLive) {
		f(c->locks[BEFORE]);
		f(c->locks[AFTER]);
	}
}

void Scenes::beginEdit(int32_t scene) {
	if (currentSong == nullptr || scene < 0 || scene >= kNumScenes) {
		return;
	}
	uint8_t bit = static_cast<uint8_t>(1u << scene);
	if ((pendingScenes_ & bit) != 0) {
		return; // Its before is already kept
	}
	// Another scene's edit is its own step. If the card is busy that one waits, and this one's before is kept beside
	// it: both go in as one step from routine()
	commitEdit();
	pendingScenes_ |= bit;
	pendingBefore_[scene] = currentSong->scenes.locks[scene];
}

void Scenes::commitEdit() {
	if (pendingScenes_ == 0) {
		return;
	}
	if (sdRoutineLock) {
		return; // routine() stores it once the card is done: the action log must not be touched in the card routine
	}
	uint8_t pending = pendingScenes_;
	pendingScenes_ = 0;
	// Always its own step, and allowed from a menu too: a hold can turn SELECT. Scenes held back while the card was
	// busy go into the same step
	Action* action = nullptr;
	bool failed = (currentSong == nullptr);
	for (int32_t scene = 0; scene < kNumScenes; scene++) {
		if ((pending & (1u << scene)) == 0) {
			continue;
		}
		deluge::vector<Lock>& before = pendingBefore_[scene];
		if (failed || sameLocks(before, currentSong->scenes.locks[scene])) {
			before.clear();
			continue;
		}
		if (action == nullptr) {
			action = actionLogger.getNewAction(ActionType::SCENE_LOCKS, ActionAddition::NOT_ALLOWED);
			if (action == nullptr) {
				failed = true;
				before.clear();
				continue;
			}
		}
		void* memory = GeneralMemoryAllocator::get().allocLowSpeed(sizeof(ConsequenceSceneLocks));
		if (memory == nullptr) {
			before.clear();
			continue;
		}
		action->addConsequence(new (memory) ConsequenceSceneLocks(static_cast<int8_t>(scene), std::move(before),
		                                                          currentSong->scenes.locks[scene]));
		before = {};
	}
	if (action != nullptr) {
		actionLogger.closeAction(ActionType::SCENE_LOCKS);
	}
}

void Scenes::undoneOrRedone(Song* song) {
	if (song != currentSong) {
		return;
	}
	pendingScenes_ = 0;
	for (deluge::vector<Lock>& before : pendingBefore_) {
		before.clear();
	}
	dirty_ = true; // The held table catches up from routine()
	redraw();      // Undo shows its own message
}

bool Scenes::isOn() const {
	return currentSong != nullptr && currentSong->scenes.modeOn;
}

// ---------------------------------------------------------------------------------------------------------------
// The engine

bool Scenes::targetOf(ModelStackWithAutoParam const* modelStack, Target& target) const {
	// Only this song's own clips: a song still loading has model stacks of its own
	if (modelStack == nullptr || modelStack->song != currentSong || !modelStack->timelineCounterIsSet()
	    || modelStack->paramCollection == nullptr || modelStack->modControllable == nullptr
	    || modelStack->autoParam == nullptr) {
		return false;
	}
	target.kind = modelStack->paramCollection->getParamKind();
	if (!isLockable(target.kind)) {
		return false;
	}
	target.paramId = modelStack->paramId;
	target.drum = nullptr;

	TimelineCounter* counter = modelStack->getTimelineCounter();
	if (counter == static_cast<TimelineCounter*>(currentSong)) {
		// The song's own master FX
		if (modelStack->modControllable != static_cast<ModControllable*>(&currentSong->globalEffectable)) {
			return false;
		}
		target.clip = nullptr;
		target.output = nullptr;
		return true;
	}

	Clip* clip = static_cast<Clip*>(counter); // The only other kind there is
	if (clip->output == nullptr) {
		return false;
	}
	target.clip = clip;
	target.output = clip->output;

	// The clip's own params, not one note's (MPE)
	if (modelStack->modControllable == clip->output->toModControllable()) {
		return modelStack->paramManager == &clip->paramManager;
	}
	if (!isKitClip(clip)) {
		return false;
	}
	for (Drum* drum = static_cast<Kit*>(clip->output)->firstDrum; drum != nullptr; drum = drum->next) {
		if (drum->type == DrumType::SOUND
		    && static_cast<ModControllable*>(static_cast<SoundDrum*>(drum)) == modelStack->modControllable) {
			target.drum = static_cast<SoundDrum*>(drum);
			return true;
		}
	}
	return false;
}

Scenes::Held* Scenes::heldFor(Target const& target) {
	for (Held& held : held_) {
		if (held.clip == target.clip && held.drum == target.drum && held.kind == target.kind
		    && held.paramId == target.paramId) {
			return &held;
		}
	}
	return nullptr;
}

/// Where the fader puts this setting: from scene A's lock (or the clip's own value) to scene B's (or the clip's own)
int32_t Scenes::blend(Held const& held) const {
	int64_t from = held.hasA ? held.a : held.base;
	int64_t to = held.hasB ? held.b : held.base;
	int64_t pos = currentSong->scenes.fader;
	// Plus whatever a snapshot has moved it by, which sits on top until the snapshot goes back
	int64_t value = from + (to - from) * pos / kFaderMax + held.ride;
	return static_cast<int32_t>(
	    std::clamp<int64_t>(value, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()));
}

void Scenes::write(Held& held, int32_t value) {
	char modelStackMemory[MODEL_STACK_MAX_SIZE];
	ModelStackWithAutoParam* modelStack = findParam(modelStackMemory, held.clip, held.drum, held.kind, held.paramId);
	if (modelStack == nullptr) {
		held.param = nullptr;
		return;
	}
	AutoParam* param = modelStack->autoParam;
	held.param = param;
	held.applied = value;
	param->resetInterpolationIncrement(); // Its automation waits while a scene holds it
	if (param->getCurrentValue() == value) {
		return;
	}
	// Only the clip a track is playing drives its sound (and sends its MIDI): any other just gets the value, ready
	// for when it plays
	if (held.clip == nullptr || held.output->getActiveClip() == held.clip) {
		param->setCurrentValueWithNoReversionOrRecording(modelStack, value);
	}
	else {
		param->currentValue = value;
	}
}

void Scenes::applyAll() {
	busy_ = true;
	for (Held& held : held_) {
		write(held, blend(held));
	}
	busy_ = false;
}

void Scenes::dropDeadLocks() {
	auto dead = [](Lock const& lock) {
		if (lock.output == nullptr) {
			return false;
		}
		if (!outputInSong(currentSong, lock.output)) {
			return true; // Its track has gone, or been given another instrument
		}
		return lock.drum != nullptr && !rowInKit(lock.output, lock.drum);
	};
	for (auto& scene : currentSong->scenes.locks) {
		std::erase_if(scene, dead);
	}
	std::erase_if(undo_, dead);
}

void Scenes::touch(Clip* clip, Lock const& lock, bool sideB) {
	Held* held = nullptr;
	for (Held& candidate : held_) {
		if (candidate.clip == clip && candidate.drum == lock.drum && candidate.kind == lock.kind
		    && candidate.paramId == lock.paramId) {
			held = &candidate;
			break;
		}
	}
	if (held == nullptr) {
		if (held_.size() >= kMaxHeld) {
			return;
		}
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* modelStack = findParam(modelStackMemory, clip, lock.drum, lock.kind, lock.paramId);
		if (modelStack == nullptr) {
			return; // This clip has no such setting (a kit clip without that row, say)
		}
		int32_t current = modelStack->autoParam->getCurrentValue();
		int32_t base = current;
		// A clip copied from one a scene was holding carries the fader's value, not the track's own. If it sits
		// exactly where scenes put its sibling, take the sibling's own value as its own too
		for (Held const& other : held_) {
			if (other.output == lock.output && other.drum == lock.drum && other.kind == lock.kind
			    && other.paramId == lock.paramId && other.clip != clip && !other.stale && other.applied == current
			    && other.base != current) {
				base = other.base;
				break;
			}
		}
		held_.push_back({clip, lock.output, lock.drum, modelStack->autoParam, lock.paramId, base, current, 0, 0,
		                 lock.kind, false, false, false});
		held = &held_.back();
	}
	held->stale = false;
	if (sideB) {
		held->hasB = true;
		held->b = lock.value;
	}
	else {
		held->hasA = true;
		held->a = lock.value;
	}
}

void Scenes::markScene(int32_t scene, bool sideB) {
	if (scene < 0 || scene >= kNumScenes) {
		return;
	}
	// By index: touch() never changes the lock lists
	auto const& locks = currentSong->scenes.locks[scene];
	for (Lock const& lock : locks) {
		if (lock.output == nullptr) {
			touch(nullptr, lock, sideB);
			continue;
		}
		for (int32_t c = 0; c < currentSong->sessionClips.getNumElements(); c++) {
			Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
			if (clip->output == lock.output) {
				touch(clip, lock, sideB);
			}
		}
		for (int32_t c = 0; c < currentSong->arrangementOnlyClips.getNumElements(); c++) {
			Clip* clip = currentSong->arrangementOnlyClips.getClipAtIndex(c);
			if (clip->output == lock.output) {
				touch(clip, lock, sideB);
			}
		}
	}
}

/// Line the held table up with the song and the two scenes on the fader, then set every held setting.
/// Settings no longer held go back to the clip's own value.
void Scenes::rebuild() {
	dirty_ = false;
	if (currentSong == nullptr) {
		held_.clear();
		return;
	}
	clipCount_ = clipCount();
	SongScenes& s = currentSong->scenes;
	if (s.unresolved) {
		resolveAfterLoad(currentSong);
	}
	dropDeadLocks();

	// Anything whose clip has left the song or changed instrument, or whose row has gone, is just forgotten
	std::erase_if(held_, [](Held const& held) {
		if (held.clip == nullptr) {
			return false;
		}
		if (!clipInSong(held.clip) || held.clip->output != held.output) {
			return true;
		}
		return held.drum != nullptr && !rowInKit(held.output, held.drum);
	});

	for (Held& held : held_) {
		held.stale = true;
		held.hasA = false;
		held.hasB = false;
	}
	if (!s.mutedA) {
		markScene(s.a, false);
	}
	if (!s.mutedB) {
		markScene(s.b, true);
	}

	busy_ = true;
	for (Held& held : held_) {
		if (held.stale) {
			write(held, held.base);
		}
	}
	busy_ = false;
	std::erase_if(held_, [](Held const& held) { return held.stale; });

	applyAll();
}

void Scenes::ensureFresh() {
	if (currentSong != nullptr && (dirty_ || clipCount_ != clipCount())) {
		rebuild();
	}
}

void Scenes::routine() {
	if (currentSong == nullptr || sdRoutineLock) {
		return;
	}
	// A held pad whose release never got here (the view changed under it) must not leave the knobs locking
	if (heldPad_ >= 0
	    && (getRootUI() != &sessionView
	        || (!matrixDriver.isPadPressed(kDisplayWidth + 1, heldPad_)
	            && !matrixDriver.isPadPressed(kDisplayWidth, heldPad_)))) {
		padUp();
		redraw();
	}
	// Song view's AFFECT ENTIRE hold with song view gone from under it: its release won't reach song view. The hold
	// itself goes on in a clip if AFFECT ENTIRE is still down, and is stored as its undo step on the release
	if (songHoldKnown_ && getRootUI() != &sessionView) {
		endSongHold();
	}
	// An edit whose hold ended without the release reaching us (a view change) still becomes its undo step
	if (pendingScenes_ != 0 && heldPad_ < 0 && !Buttons::isButtonPressed(deluge::hid::button::AFFECT_ENTIRE)) {
		commitEdit();
	}
	pulseLed();
	static uint32_t lastCheck = 0;
	bool recheck = !held_.empty() && (AudioEngine::audioSampleTimer - lastCheck) >= kRecheckSamples;
	if (dirty_ || recheck || clipCount_ != clipCount()) {
		lastCheck = AudioEngine::audioSampleTimer;
		rebuild();
	}
}

void Scenes::lockGestureUsed() {
	padUsed_ = true;
	affectEntireUsed_ = true;
	sessionView.performActionOnPadRelease = false; // A held clip pad in song view won't open its clip now
}

/// SONG's LED while scene mode is on: its usual state (lit in song view, dark in a clip) for most of two seconds,
/// then the other way for a moment, as LINK does with CLIP. Left alone where it already blinks (the arranger)
void Scenes::pulseLed() {
	constexpr uint32_t cycle = kSampleRate * 2;
	constexpr uint32_t opposite = kSampleRate * 2 / 5;
	RootUI* root = getRootUI();
	UI* ui = getCurrentUI();
	bool ours = (root == &sessionView || rootUIIsClipMinderScreen())
	            && (ui == static_cast<UI*>(root) || ui == static_cast<UI*>(&soundEditor))
	            && !isUIModeActive(UI_MODE_HOLDING_SONG_BUTTON)
	            && indicator_leds::getLedBlinkerIndex(IndicatorLED::SESSION_VIEW) == 255;
	bool flip = ours && isOn() && (AudioEngine::audioSampleTimer % cycle) < opposite;
	if (flip != ledOpposite_) {
		ledOpposite_ = flip;
		if (ours) {
			indicator_leds::setLedState(IndicatorLED::SESSION_VIEW, (root == &sessionView) != flip);
		}
	}
}

int32_t Scenes::settingChanged(ModelStackWithAutoParam const* modelStack, int32_t newValue) {
	Target target;
	if (!targetOf(modelStack, target)) {
		return newValue;
	}

	// A lock, if a scene is armed. Not what a played note sends (MPE, aftertouch), and not while a step is held:
	// that is a parameter lock on the step, as ever
	int32_t scene = (target.kind == params::Kind::EXPRESSION || view.modLength != 0) ? -1 : armedScene();
	if (scene != -1) {
		lockGestureUsed();
		tookEdit_ = true;
		AutoParam const* param = modelStack->autoParam;
		if (scene == -2) {
			say("No scene on the fader", "NONE");
			return param->currentValue;
		}
		switch (setLock(scene, target, param, newValue)) {
		case LockResult::FULL:
			say("Scene full", "FULL");
			return param->currentValue;
		case LockResult::CANT:
			say("Can't lock that", "CANT");
			return param->currentValue;
		default:
			break;
		}
		// What sounds is where the fader puts it. A scene that isn't on the fader just keeps the lock for later
		Held const* held = heldFor(target);
		return (held != nullptr) ? held->applied : param->currentValue;
	}

	Held* held = heldFor(target);
	if (held == nullptr) {
		return newValue;
	}
	tookEdit_ = true;
	held->param = modelStack->autoParam;
	// A snapshot is on for this clip: the edit is heard, on top of the scene, and goes back with the snapshot
	if (deluge::affect_all::affectAll.covers(target.clip)) {
		held->ride = 0;
		held->ride = static_cast<int64_t>(newValue) - blend(*held);
		held->applied = newValue;
		return newValue;
	}
	// The track's own value moves underneath. What sounds is still where the fader puts it
	held->base = newValue;
	held->applied = blend(*held);
	return held->applied;
}

bool Scenes::setOwn(AutoParam const* param, int32_t value) {
	for (Held& held : held_) {
		if (held.param == param) {
			held.base = value;
			held.ride = 0;
			busy_ = true;
			write(held, blend(held));
			busy_ = false;
			return true;
		}
	}
	return false;
}

namespace {
/// A sound's pitch setting: this much is one octave (its range is four octaves each way)
constexpr int64_t kPitchOctave = 536870912;

int64_t centsToPitch(int64_t cents) {
	int64_t scaled = cents * kPitchOctave;
	return (scaled + ((scaled >= 0) ? 600 : -600)) / 1200;
}

int32_t pitchToCents(int64_t pitch) {
	int64_t scaled = pitch * 1200;
	return static_cast<int32_t>((scaled + ((scaled >= 0) ? kPitchOctave / 2 : -kPitchOctave / 2)) / kPitchOctave);
}
} // namespace

bool Scenes::tuningEdited(ModelStackWithAutoParam* pitch, int32_t ownTuning, int32_t wanted) {
	// Holding a step, or nothing armed: the menu sets the sound's tuning, as ever
	Target target;
	if (currentSong == nullptr || view.modLength != 0 || armedScene() == -1 || !targetOf(pitch, target)) {
		return false;
	}
	AutoParam* param = pitch->autoParam;
	int64_t value = static_cast<int64_t>(ownValue(param, param->getCurrentValue())) + centsToPitch(wanted - ownTuning);
	value = std::clamp<int64_t>(value, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max());
	// The usual route for a menu: it becomes the lock, and what sounds is where the fader puts it
	param->setCurrentValueInResponseToUserInput(static_cast<int32_t>(value), pitch);
	return true;
}

int32_t Scenes::tuningShown(ModelStackWithAutoParam const* pitch, int32_t ownTuning) {
	if (currentSong == nullptr) {
		return ownTuning;
	}
	int32_t scene = armedScene();
	Target target;
	if (scene < 0 || !targetOf(pitch, target)) {
		return ownTuning;
	}
	Lock const* lock = findLock(scene, target);
	if (lock == nullptr) {
		return ownTuning;
	}
	AutoParam const* param = pitch->autoParam;
	return ownTuning + pitchToCents(static_cast<int64_t>(lock->value) - ownValue(param, param->currentValue));
}

bool Scenes::rideTo(AutoParam const* param, int32_t value) {
	for (Held& held : held_) {
		if (held.param == param) {
			held.ride = 0;
			held.ride = static_cast<int64_t>(value) - blend(held);
			busy_ = true;
			write(held, value);
			busy_ = false;
			return true;
		}
	}
	return false;
}

void Scenes::dropRides() {
	for (Held& held : held_) {
		if (held.ride != 0) {
			held.ride = 0;
			dirty_ = true; // Set again from routine(): whoever calls may be half way through deleting a clip
		}
	}
}

bool Scenes::nudgeHeld(AutoParam const* param, int64_t amount) {
	for (Held& held : held_) {
		if (held.param == param) {
			held.base = static_cast<int32_t>(std::clamp<int64_t>(
			    held.base + amount, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()));
			busy_ = true;
			write(held, blend(held));
			busy_ = false;
			return true;
		}
	}
	return false;
}

Lock* Scenes::findLock(int32_t scene, Target const& target) {
	for (Lock& lock : currentSong->scenes.locks[scene]) {
		if (lock.output == target.output && lock.drum == target.drum && lock.kind == target.kind
		    && lock.paramId == target.paramId) {
			return &lock;
		}
	}
	return nullptr;
}

bool Scenes::removeLock(int32_t scene, Target const& target) {
	beginEdit(scene);
	auto& locks = currentSong->scenes.locks[scene];
	size_t before = locks.size();
	std::erase_if(locks, [&target](Lock const& lock) {
		return lock.output == target.output && lock.drum == target.drum && lock.kind == target.kind
		       && lock.paramId == target.paramId;
	});
	return locks.size() != before;
}

/// The scene a clip's AFFECT ENTIRE locks into: the end last pressed, or the other if that one has no scene on it.
/// kNoScene if neither has
int32_t Scenes::editScene(bool& sideB) const {
	SongScenes const& s = currentSong->scenes;
	sideB = s.editB;
	if ((sideB ? s.b : s.a) == kNoScene) {
		sideB = !sideB;
	}
	return sideB ? s.b : s.a;
}

/// The scene being held just now, to lock into or take a lock out of. Only by hand: with scene mode on nothing is
/// written unless AFFECT ENTIRE or a scene pad is held. -1: none. -2: AFFECT ENTIRE is held but neither end of the
/// fader has a scene on it.
int32_t Scenes::heldScene() const {
	if (!isOn()) {
		return -1;
	}
	RootUI* root = getRootUI();
	if (heldPad_ >= 0 && root == &sessionView) {
		return heldPad_;
	}
	// AFFECT ENTIRE held, in song view (the song's master FX) or a clip. Not the arranger or performance view, and not
	// the automation editor, where a turn draws automation
	if (!Buttons::isButtonPressed(deluge::hid::button::AFFECT_ENTIRE) || Buttons::isShiftButtonPressed()) {
		return -1;
	}
	if (root == &automationView || (root != &sessionView && !rootUIIsClipMinderScreen())) {
		return -1;
	}
	bool sideB;
	int32_t scene = editScene(sideB);
	return (scene == kNoScene) ? -2 : scene;
}

/// The scene a turn or an edit would lock into just now: only ever one held by hand. -1: none, everything does its
/// usual job. -2 as heldScene.
int32_t Scenes::armedScene() const {
	return heldScene();
}

bool Scenes::holding() const {
	return heldScene() != -1;
}

// ---------------------------------------------------------------------------------------------------------------
// Gold knobs

bool Scenes::faderIsOnKnob(int32_t whichModEncoder) const {
	// A song snapshot has both knobs for every track's controls: the fader waits until it has gone back
	return whichModEncoder == 1 && isOn() && heldPad_ < 0 && getCurrentUI() == &sessionView
	       && currentUIMode == UI_MODE_NONE && !deluge::affect_all::affectAll.coversView();
}

int32_t Scenes::faderPos() const {
	return (currentSong != nullptr) ? currentSong->scenes.fader : 0;
}

void Scenes::showFader() {
	SongScenes const& s = currentSong->scenes;
	if (s.fader == 0) {
		sayScene("Scene", 'A', s.a);
	}
	else if (s.fader == kFaderMax) {
		sayScene("Scene", 'B', s.b);
	}
	else {
		char buffer[24];
		char* text = buffer;
		if (display->haveOLED()) {
			static const char label[] = "Scene fader ";
			std::copy(label, label + sizeof(label) - 1, text);
			text += sizeof(label) - 1;
		}
		intToString(s.fader, text);
		display->displayPopup(buffer);
	}
}

bool Scenes::faderTurned(int32_t whichModEncoder, int32_t offset) {
	if (!faderIsOnKnob(whichModEncoder)) {
		return false;
	}
	SongScenes& s = currentSong->scenes;
	int32_t pos = std::clamp<int32_t>(s.fader + offset, 0, kFaderMax);
	if (pos != s.fader) {
		s.fader = static_cast<uint8_t>(pos);
		if (dirty_ || clipCount_ != clipCount()) {
			rebuild();
		}
		else {
			applyAll();
		}
		redraw(); // The A and B pads brighten as the fader comes their way
	}
	showFader();
	indicator_leds::setKnobIndicatorLevel(whichModEncoder, (pos >= kFaderMax) ? 128 : pos);
	return true;
}

bool Scenes::knobTurned(ModelStackWithAutoParam* modelStack, int32_t whichModEncoder, int32_t offset) {
	if (currentSong == nullptr || view.modLength != 0) {
		return false; // Holding a note: a parameter lock on that step, as ever
	}
	int32_t scene = armedScene();
	Target target;
	bool lockable = targetOf(modelStack, target);

	if (scene == -1) {
		// Not locking. If a scene holds this setting the knob moves the track's own value underneath
		if (held_.empty() || !lockable) {
			return false;
		}
		ensureFresh();
		Held* held = heldFor(target);
		if (held == nullptr) {
			return false;
		}
		// With a snapshot on for this clip the turn is heard, on top of the scene, and goes back with the snapshot
		bool riding = deluge::affect_all::affectAll.covers(target.clip);
		int32_t from = riding ? modelStack->autoParam->getCurrentValue() : held->base;
		int32_t knobPos = modelStack->paramCollection->paramValueToKnobPos(from, modelStack);
		int32_t newKnobPos = view.calculateKnobPosForModEncoderTurn(modelStack, knobPos, offset);
		view.displayModEncoderValuePopup(target.kind, target.paramId, newKnobPos);
		if (newKnobPos != knobPos) {
			int32_t newValue = modelStack->paramCollection->knobPosToParamValue(newKnobPos, modelStack);
			if (riding) {
				held->ride = 0;
				held->ride = static_cast<int64_t>(newValue) - blend(*held);
			}
			else {
				held->base = newValue;
			}
			busy_ = true;
			write(*held, blend(*held));
			busy_ = false;
			view.setKnobIndicatorLevel(whichModEncoder);
		}
		return true;
	}

	lockGestureUsed();
	if (scene == -2) {
		say("No scene on the fader", "NONE");
		return true;
	}
	if (!lockable) {
		say("Can't lock that", "CANT");
		return true;
	}
	int32_t newKnobPos;
	if (lockFromKnob(scene, modelStack, target, offset, false, newKnobPos)) {
		view.displayModEncoderValuePopup(target.kind, target.paramId, newKnobPos);
		view.setKnobIndicatorLevel(whichModEncoder);
	}
	return true;
}

/// One knob turn as a lock: from the lock's own value, or from where the setting is now if the lock is new
bool Scenes::lockFromKnob(int32_t scene, ModelStackWithAutoParam* modelStack, Target const& target, int32_t offset,
                          bool quiet, int32_t& newKnobPos) {
	Lock* lock = findLock(scene, target);
	int32_t from = (lock != nullptr) ? lock->value : modelStack->autoParam->getCurrentValue();
	int32_t knobPos = modelStack->paramCollection->paramValueToKnobPos(from, modelStack);
	newKnobPos = view.calculateKnobPosForModEncoderTurn(modelStack, knobPos, offset);
	int32_t newValue =
	    (newKnobPos == knobPos) ? from : modelStack->paramCollection->knobPosToParamValue(newKnobPos, modelStack);

	switch (setLock(scene, target, modelStack->autoParam, newValue)) {
	case LockResult::FULL:
		if (!quiet) {
			say("Scene full", "FULL");
		}
		return false;
	case LockResult::CANT:
		if (!quiet) {
			say("Can't lock that", "CANT");
		}
		return false;
	default:
		return true;
	}
}

Scenes::LockResult Scenes::setLock(int32_t scene, Target const& target, AutoParam const* param, int32_t value) {
	SongScenes& s = currentSong->scenes;
	beginEdit(scene);
	Lock* lock = findLock(scene, target);
	if (lock == nullptr) {
		if (s.locks[scene].size() >= kMaxLocksPerScene) {
			return LockResult::FULL;
		}
		// Only lock what scenes can find again by itself
		char checkMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* check = findParam(checkMemory, target.clip, target.drum, target.kind, target.paramId);
		if (check == nullptr || check->autoParam != param) {
			return LockResult::CANT;
		}
		s.locks[scene].push_back({target.output, target.drum, target.paramId, value, target.kind, -1, -1});
		rebuild();
		redraw(); // The pad may have just gone from empty to used
		return LockResult::OK;
	}

	lock->value = value;
	if (dirty_ || clipCount_ != clipCount()) {
		rebuild();
	}
	else if ((scene == s.a && !s.mutedA) || (scene == s.b && !s.mutedB)) {
		// Just this lock's value, in every clip that has it
		busy_ = true;
		for (Held& held : held_) {
			if (held.output != target.output || held.drum != target.drum || held.kind != target.kind
			    || held.paramId != target.paramId) {
				continue;
			}
			if (scene == s.a && !s.mutedA) {
				held.a = value;
			}
			if (scene == s.b && !s.mutedB) {
				held.b = value;
			}
			write(held, blend(held));
		}
		busy_ = false;
	}
	return LockResult::OK;
}

bool Scenes::arming() const {
	return armedScene() != -1;
}

bool Scenes::lockTurn(ModelStackWithAutoParam* modelStack, int32_t offset) {
	int32_t scene = armedScene();
	if (scene == -1) {
		return false;
	}
	lockGestureUsed();
	Target target;
	if (scene >= 0 && targetOf(modelStack, target)) {
		int32_t newKnobPos;
		lockFromKnob(scene, modelStack, target, offset, true, newKnobPos);
	}
	return true;
}

bool Scenes::removeArmedLock(ModelStackWithAutoParam const* modelStack) {
	int32_t scene = heldScene();
	if (scene == -1) {
		return false;
	}
	lockGestureUsed();
	if (scene == -2) {
		say("No scene on the fader", "NONE");
		return true;
	}
	Target target;
	if (targetOf(modelStack, target) && removeLock(scene, target)) {
		rebuild();
		redraw();
		view.setKnobIndicatorLevels();
		say("Lock removed", "FREE");
	}
	else {
		say("No lock here", "NONE");
	}
	return true;
}

bool Scenes::knobPushed(int32_t whichModEncoder) {
	int32_t scene = heldScene();
	if (scene == -1) {
		return false;
	}
	lockGestureUsed();
	if (scene == -2) {
		say("No scene on the fader", "NONE");
		return true;
	}
	if (view.activeModControllableModelStack.modControllable == nullptr) {
		return true;
	}
	char modelStackMemory[MODEL_STACK_MAX_SIZE];
	copyModelStack(modelStackMemory, &view.activeModControllableModelStack, sizeof(ModelStackWithThreeMainThings));
	auto* modelStack = static_cast<ModelStackWithThreeMainThings*>(static_cast<void*>(modelStackMemory));
	ModelStackWithAutoParam* withParam =
	    modelStack->modControllable->getParamFromModEncoder(whichModEncoder, modelStack, false);
	Target target;
	if (withParam == nullptr || !targetOf(withParam, target)) {
		return true;
	}
	if (removeLock(scene, target)) {
		rebuild();
		redraw();
		view.setKnobIndicatorLevels();
		say("Lock removed", "FREE");
	}
	else {
		say("No lock here", "NONE");
	}
	return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Song view

void Scenes::redraw() {
	if (getRootUI() == &sessionView) {
		uiNeedsRendering(&sessionView, 0, 0xFFFFFFFF);
	}
}

void Scenes::affectEntireButton(bool on) {
	pressKnown_ = false;
	pressClip_ = nullptr;
	if (!on) {
		// The hold is over: whatever it changed is one undo step. Song view's hold is finished by its own view
		if (heldPad_ < 0) {
			commitEdit();
		}
		return;
	}
	if (currentSong == nullptr) {
		return;
	}
	pressKnown_ = true;
	pressSongAffectEntire_ = currentSong->affectEntire;
	pressClip_ = rootUIIsClipMinderScreen() ? getCurrentClip() : nullptr;
	pressClipAffectEntire_ = pressClip_ != nullptr && pressClip_->type == ClipType::INSTRUMENT
	                         && static_cast<InstrumentClip*>(pressClip_)->affectEntire;
}

bool Scenes::songPressedWithAffectEntire() {
	if (currentSong == nullptr || heldPad_ >= 0 || Buttons::isShiftButtonPressed() || getCurrentUI() != getRootUI()
	    || currentUIMode != UI_MODE_NONE) {
		return false;
	}
	// AFFECT ENTIRE's own press may have flipped something (the song's in song view, a kit's in its clip): put it
	// back, the press was for this
	if (getRootUI() == &sessionView) {
		if (pressKnown_ && currentSong->affectEntire != pressSongAffectEntire_) {
			currentSong->affectEntire = pressSongAffectEntire_;
			view.setActiveModControllableTimelineCounter(currentSong);
		}
	}
	else if (rootUIIsClipMinderScreen()) {
		Clip* clip = getCurrentClip();
		if (pressKnown_ && clip != nullptr && clip == pressClip_ && clip->type == ClipType::INSTRUMENT) {
			auto* instrumentClip = static_cast<InstrumentClip*>(clip);
			if (instrumentClip->affectEntire != pressClipAffectEntire_) {
				instrumentClip->affectEntire = pressClipAffectEntire_;
				view.setActiveModControllableTimelineCounter(instrumentClip);
			}
		}
	}
	else {
		return false;
	}
	affectEntireUsed_ = true; // Letting AFFECT ENTIRE go won't do its usual job now
	toggleMode();
	return true;
}

void Scenes::toggleMode() {
	if (currentSong == nullptr) {
		return;
	}
	SongScenes& s = currentSong->scenes;
	commitEdit();
	s.modeOn = !s.modeOn;
	padUp();
	affectEntireArmed_ = false;
	songHoldKnown_ = false;
	// Song view's gold knobs only reach the song's master FX with its AFFECT ENTIRE on: have it on while scene mode
	// is, so there is always something there to lock, and put it back after
	if (s.modeOn && !currentSong->affectEntire) {
		s.forcedAffectEntire = true;
		currentSong->affectEntire = true;
	}
	else if (!s.modeOn && s.forcedAffectEntire) {
		s.forcedAffectEntire = false;
		currentSong->affectEntire = false;
	}
	if (getRootUI() == &sessionView && getCurrentUI() == getRootUI() && currentUIMode == UI_MODE_NONE) {
		view.setActiveModControllableTimelineCounter(currentSong);
	}
	sayMode();
	ledOpposite_ = !ledOpposite_; // SONG's LED catches up with the new state straight away
	redraw();
	view.setKnobIndicatorLevels(); // The top knob's LEDs swap between the fader and its usual setting
}

void Scenes::sayMode() {
	if (isOn()) {
		say("Scenes on", "SCEN");
	}
	else {
		say("Scenes off", "OFF");
	}
}

/// A pad tapped and let go. One already on the fader becomes the focus: the scene that edits lock into. Any other
/// goes onto A (with SHIFT, B) and is the focus too
void Scenes::tapped(int32_t scene, bool shift) {
	SongScenes& s = currentSong->scenes;
	if ((!shift && (scene == s.a || scene == s.b)) || (shift && scene == s.b)) {
		s.editB = shift || scene != s.a;
		sayScene("Focus", s.editB ? 'B' : 'A', scene);
		return;
	}
	assign(scene, shift);
}

void Scenes::assign(int32_t scene, bool sideB) {
	SongScenes& s = currentSong->scenes;
	(sideB ? s.b : s.a) = static_cast<int8_t>(scene);
	(sideB ? s.mutedB : s.mutedA) = false;
	s.editB = sideB; // The end last pressed is the focus
	rebuild();
	sayScene("Scene", sideB ? 'B' : 'A', scene);
	view.setKnobIndicatorLevels();
}

/// For a gold knob's LEDs. With a scene armed that has this setting locked, the knob is turning the lock: show that,
/// even where the fader is too far off for it to be heard
int32_t Scenes::valueOnKnob(ModelStackWithAutoParam const* modelStack, int32_t value) {
	if (currentSong == nullptr) {
		return value;
	}
	int32_t scene = armedScene();
	Target target;
	if (scene < 0 || !targetOf(modelStack, target)) {
		return value;
	}
	Lock const* lock = findLock(scene, target);
	return (lock != nullptr) ? lock->value : value;
}

void Scenes::padDown(int32_t scene) {
	heldPad_ = static_cast<int8_t>(scene);
	padUsed_ = false;
	padShift_ = Buttons::isShiftButtonPressed();
	// Pressing the A or the B scene makes it the one a clip's AFFECT ENTIRE locks into
	SongScenes& s = currentSong->scenes;
	if (scene == s.a && scene != s.b) {
		s.editB = false;
	}
	else if (scene == s.b && scene != s.a) {
		s.editB = true;
	}
	// The gold knobs only reach the song's master FX with song view's AFFECT ENTIRE on: have it on while the pad is
	// held, so there is always something to lock (a held clip pad still takes the knobs to its own track)
	if (!currentSong->affectEntire && getRootUI() == &sessionView && currentUIMode == UI_MODE_NONE) {
		songAffectEntireForced_ = true;
		currentSong->affectEntire = true;
		view.setActiveModControllableTimelineCounter(currentSong);
	}
}

void Scenes::padUp() {
	if (heldPad_ >= 0) {
		heldPad_ = -1;
		commitEdit(); // Whatever the hold changed is one undo step
	}
	if (songAffectEntireForced_) {
		songAffectEntireForced_ = false;
		if (currentSong != nullptr) {
			currentSong->affectEntire = false;
			if (getRootUI() == &sessionView && currentUIMode == UI_MODE_NONE) {
				view.setActiveModControllableTimelineCounter(currentSong);
			}
		}
	}
}

void Scenes::padAction(int32_t scene, bool on) {
	if (currentSong == nullptr || scene < 0 || scene >= kNumScenes) {
		return;
	}
	SongScenes& s = currentSong->scenes;
	if (on) {
		if (heldPad_ >= 0 && heldPad_ != scene) {
			// Holding one and tapping another: copy it there
			padUsed_ = true;
			beginEdit(scene);
			s.locks[scene] = s.locks[heldPad_];
			if (scene == s.a || scene == s.b) {
				rebuild();
			}
			say("Scene copied", "COPY");
		}
		else {
			padDown(scene);
		}
	}
	else if (scene == heldPad_) {
		padUp();
		if (!padUsed_) {
			tapped(scene, padShift_ || Buttons::isShiftButtonPressed());
		}
	}
	redraw();
	view.setKnobIndicatorLevels(); // The fader gives the top knob up while a pad is held
}

RGB Scenes::padColour(int32_t scene) const {
	using namespace deluge::gui;
	if (currentSong == nullptr || scene < 0 || scene >= kNumScenes) {
		return colours::black;
	}
	SongScenes const& s = currentSong->scenes;
	bool isA = (s.a == scene);
	bool isB = (s.b == scene);
	RGB colour = colours::blue;
	bool muted = false;
	if (isA && isB) {
		colour = colours::orange;
		muted = s.mutedA && s.mutedB;
	}
	else if (isA) {
		colour = colours::yellow;
		muted = s.mutedA;
	}
	else if (isB) {
		colour = colours::red;
		muted = s.mutedB;
	}
	if (scene == heldPad_) {
		return colour; // Full and steady while held
	}
	if (isA || isB) {
		// How far the fader is towards this pad's end: the nearer, the brighter, full at its end. Squared, so the
		// steps look even
		constexpr int32_t kFloor = 60;
		int32_t weight = isA ? (isB ? kFaderMax : kFaderMax - s.fader) : s.fader;
		int32_t level = muted ? 40 : kFloor + (255 - kFloor) * weight * weight / (kFaderMax * kFaderMax);

		// The focus scene, the one edits lock into, flashes twice every second, wherever the fader is: white where
		// the pad is dim, dark where it is bright, so it shows either way
		bool focusB;
		if (editScene(focusB) == scene && ((isA && isB) || focusB == isB)) {
			constexpr uint32_t kFlash = kSampleRate * 2 / 25; // 80 ms: flash, rest, flash
			uint32_t time = AudioEngine::audioSampleTimer % kSampleRate;
			if (time < kFlash || (time >= kFlash * 2 && time < kFlash * 3)) {
				return (level > 150) ? colours::black : colours::white_full;
			}
		}
		return colour.adjust(static_cast<uint8_t>(level), 1);
	}
	// Off the fader: scenes with locks pulse, empty ones sit dim
	return s.locks[scene].empty() ? colour.adjust(30, 1) : colour.adjust(beatPulseBrightness(), 1);
}

namespace {
/// A track's level, the setting a scene locks to take the track out
bool levelTarget(Clip* clip, params::Kind& kind, int32_t& paramId) {
	switch (clip->output->type) {
	case OutputType::SYNTH:
		kind = params::Kind::PATCHED;
		paramId = params::GLOBAL_VOLUME_POST_FX;
		return true;
	case OutputType::KIT:
	case OutputType::AUDIO:
		kind = params::Kind::UNPATCHED_GLOBAL;
		paramId = params::UNPATCHED_VOLUME;
		return true;
	default:
		return false;
	}
}
} // namespace

void Scenes::levelLockPressed(Clip* clip) {
	if (currentSong == nullptr || heldPad_ < 0 || clip == nullptr || clip->output == nullptr) {
		return;
	}
	padUsed_ = true;
	Target target{clip, clip->output, nullptr, 0, params::Kind::NONE};
	if (!levelTarget(clip, target.kind, target.paramId)) {
		say("Can't lock that", "CANT");
		return;
	}
	SongScenes& s = currentSong->scenes;
	beginEdit(heldPad_);
	Lock* lock = findLock(heldPad_, target);
	if (lock != nullptr && lock->value == kLevelOut) {
		removeLock(heldPad_, target);
		say("Track in", "IN");
	}
	else if (lock != nullptr) {
		lock->value = kLevelOut;
		say("Track out", "OUT");
	}
	else if (s.locks[heldPad_].size() >= kMaxLocksPerScene) {
		say("Scene full", "FULL");
		return;
	}
	else {
		s.locks[heldPad_].push_back({target.output, nullptr, target.paramId, kLevelOut, target.kind, -1, -1});
		say("Track out", "OUT");
	}
	rebuild();
	redraw();
}

bool Scenes::levelLocked(Clip const* clip) const {
	if (currentSong == nullptr || heldPad_ < 0 || clip == nullptr || clip->output == nullptr) {
		return false;
	}
	for (Lock const& lock : currentSong->scenes.locks[heldPad_]) {
		if (lock.output == clip->output && lock.drum == nullptr && lock.value == kLevelOut
		    && ((lock.kind == params::Kind::PATCHED && lock.paramId == params::GLOBAL_VOLUME_POST_FX)
		        || (lock.kind == params::Kind::UNPATCHED_GLOBAL && lock.paramId == params::UNPATCHED_VOLUME))) {
			return true;
		}
	}
	return false;
}

void Scenes::muteHeldScene() {
	if (currentSong == nullptr || heldPad_ < 0) {
		return;
	}
	padUsed_ = true;
	SongScenes& s = currentSong->scenes;
	bool onA = (heldPad_ == s.a);
	bool onB = (heldPad_ == s.b);
	if (!onA && !onB) {
		say("Not on the fader", "CANT");
		return;
	}
	bool muted = onA ? !s.mutedA : !s.mutedB;
	if (onA) {
		s.mutedA = muted;
	}
	if (onB) {
		s.mutedB = muted;
	}
	rebuild();
	redraw();
	if (muted) {
		say("Scene muted", "MUTE");
	}
	else {
		say("Scene unmuted", "UNMU");
	}
}

void Scenes::clearHeldScene() {
	if (currentSong == nullptr || heldPad_ < 0) {
		return;
	}
	padUsed_ = true;
	beginEdit(heldPad_);
	auto& locks = currentSong->scenes.locks[heldPad_];
	if (!locks.empty()) {
		undo_ = locks;
		undoScene_ = heldPad_;
		locks.clear();
		say("Scene cleared", "CLR");
	}
	else if (undoScene_ == heldPad_ && !undo_.empty()) {
		locks = undo_;
		undo_.clear();
		undoScene_ = kNoScene;
		say("Scene back", "UNDO");
	}
	else {
		say("Scene empty", "NONE");
		return;
	}
	rebuild();
	redraw();
}

bool Scenes::affectEntireInClip(bool on) {
	// A press or release here of a hold that began in song view (before routine() has caught up): not a tap here
	if (songHoldKnown_ && getRootUI() != &sessionView) {
		endSongHold();
	}
	if (on) {
		affectEntireUsed_ = false;
		affectEntireArmed_ = true;
		bool sideB;
		int32_t scene = editScene(sideB);
		sayScene("Lock to", sideB ? 'B' : 'A', scene);
		if (getCurrentUI() == getRootUI()) {
			view.setKnobIndicatorLevels(); // The knobs show the focus scene's locks while it is held
		}
		return false;
	}
	bool tap = affectEntireArmed_ && !affectEntireUsed_;
	affectEntireArmed_ = false;
	affectEntireUsed_ = false;
	if (getCurrentUI() == getRootUI()) {
		view.setKnobIndicatorLevels();
	}
	return tap;
}

bool Scenes::affectEntireInSong(bool on) {
	if (currentSong == nullptr) {
		return false;
	}
	if (on) {
		// The knobs only reach the song's master FX with song view's AFFECT ENTIRE on: on while held. A hold whose
		// release never came back keeps its own before, not the value it forced on
		if (!songHoldKnown_) {
			songHoldBefore_ = currentSong->affectEntire;
		}
		songHoldKnown_ = true;
		if (!currentSong->affectEntire) {
			currentSong->affectEntire = true;
			view.setActiveModControllableTimelineCounter(currentSong);
		}
		affectEntireInClip(true);
		return false;
	}
	bool tap = affectEntireInClip(false);
	if (!songHoldKnown_) {
		return false; // The hold began some other way (scene mode came on or went off part way): nothing to put back
	}
	songHoldKnown_ = false;
	// A tap: AFFECT ENTIRE's usual job, from how it was before the press. Otherwise back to how it was
	bool wanted = tap ? !songHoldBefore_ : songHoldBefore_;
	if (currentSong->affectEntire != wanted) {
		currentSong->affectEntire = wanted;
		if (getCurrentUI() == &sessionView && currentUIMode == UI_MODE_NONE) {
			view.setActiveModControllableTimelineCounter(currentSong);
		}
	}
	return tap;
}

void Scenes::endSongHold() {
	if (!songHoldKnown_) {
		return;
	}
	songHoldKnown_ = false;
	affectEntireArmed_ = false; // Its release, wherever it lands, is not a tap
	if (currentSong == nullptr || currentSong->affectEntire == songHoldBefore_) {
		return;
	}
	currentSong->affectEntire = songHoldBefore_;
	// The arranger shares the song's AFFECT ENTIRE: its knobs and LED catch up as its own toggle does. Song view
	// catches up when it comes back
	if (getRootUI() == &arrangerView && getCurrentUI() == getRootUI() && currentUIMode == UI_MODE_NONE) {
		view.setActiveModControllableTimelineCounter(currentSong);
	}
}

// ---------------------------------------------------------------------------------------------------------------
// Things coming and going

void Scenes::clipGone(Clip* clip) {
	if (held_.empty()) {
		return;
	}
	if (std::erase_if(held_, [clip](Held const& held) { return held.clip == clip; }) != 0) {
		dirty_ = true;
	}
}

void Scenes::outputGone(Output* output) {
	std::erase_if(held_, [output](Held const& held) { return held.output == output; });
	forEachKeptList([output](deluge::vector<Lock>& list) {
		std::erase_if(list, [output](Lock const& lock) { return lock.output == output; });
	});
	if (currentSong != nullptr) {
		for (auto& scene : currentSong->scenes.locks) {
			if (std::erase_if(scene, [output](Lock const& lock) { return lock.output == output; }) != 0) {
				dirty_ = true;
			}
		}
	}
}

void Scenes::outputReplaced(Song* song, Output* oldOutput, Output* newOutput) {
	if (song == nullptr || oldOutput == nullptr || newOutput == nullptr) {
		return;
	}
	if (song == currentSong) {
		// The old instrument's settings go back to their own values before it is put away
		busy_ = true;
		for (Held& held : held_) {
			if (held.output == oldOutput) {
				write(held, held.base);
			}
		}
		busy_ = false;
		std::erase_if(held_, [oldOutput](Held const& held) { return held.output == oldOutput; });
		dirty_ = true;
	}
	// The same kind of instrument has the same settings, so its locks carry over. A kit's rows are new rows
	bool sameType = (oldOutput->type == newOutput->type);
	auto gone = [oldOutput, sameType](Lock const& lock) {
		return lock.output == oldOutput && (!sameType || lock.drum != nullptr);
	};
	for (auto& scene : song->scenes.locks) {
		std::erase_if(scene, gone);
		for (Lock& lock : scene) {
			if (lock.output == oldOutput) {
				lock.output = newOutput;
			}
		}
	}
	if (song == currentSong) {
		forEachKeptList([&gone, oldOutput, newOutput](deluge::vector<Lock>& list) {
			std::erase_if(list, gone);
			for (Lock& lock : list) {
				if (lock.output == oldOutput) {
					lock.output = newOutput;
				}
			}
		});
	}
}

void Scenes::songGone(Song* song) {
	if (song == currentSong) {
		held_.clear();
		undo_.clear();
		undoScene_ = kNoScene;
		heldPad_ = -1;
		songAffectEntireForced_ = false;
		fileOpen_ = false;
		pendingScenes_ = 0;
		for (deluge::vector<Lock>& before : pendingBefore_) {
			before.clear();
		}
		songHoldKnown_ = false;
		affectEntireArmed_ = false;
	}
}

void Scenes::songBecameCurrent() {
	// Whatever the last song had held goes with it. This one's scenes go on from the UI routine
	held_.clear();
	undo_.clear();
	undoScene_ = kNoScene;
	heldPad_ = -1;
	songAffectEntireForced_ = false;
	fileOpen_ = false;
	clipCount_ = -1;
	dirty_ = true;
	pendingScenes_ = 0;
	for (deluge::vector<Lock>& before : pendingBefore_) {
		before.clear();
	}
	songHoldKnown_ = false;
	affectEntireArmed_ = false; // An AFFECT ENTIRE held through the load: its release is not a tap in this song
}

// ---------------------------------------------------------------------------------------------------------------
// The song file

void Scenes::fileOpened() {
	fileOpen_ = false;
	if (currentSong == nullptr || held_.empty()) {
		return;
	}
	// Find each param afresh, so writing the file only has to compare pointers
	for (Held& held : held_) {
		held.param = nullptr;
		if (held.clip != nullptr && (!clipInSong(held.clip) || held.clip->output != held.output)) {
			continue;
		}
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		ModelStackWithAutoParam* modelStack =
		    findParam(modelStackMemory, held.clip, held.drum, held.kind, held.paramId);
		if (modelStack != nullptr) {
			held.param = modelStack->autoParam;
		}
	}
	fileOpen_ = true;
}

void Scenes::writeAttributesToFile(Serializer& writer, Song* song) {
	SongScenes const& s = song->scenes;
	if (!s.modeOn && !s.hasLocks() && s.a == kNoScene && s.b == kNoScene) {
		return;
	}
	writer.writeAttribute("sceneMode", s.modeOn);
	writer.writeAttribute("sceneFader", s.fader);
	writer.writeAttribute("sceneA", s.a);
	writer.writeAttribute("sceneB", s.b);
	writer.writeAttribute("sceneMuteA", s.mutedA);
	writer.writeAttribute("sceneMuteB", s.mutedB);
	writer.writeAttribute("sceneEditB", s.editB);
}

bool Scenes::readAttributeFromFile(Deserializer& reader, Song* song, char const* tagName) {
	SongScenes& s = song->scenes;
	if (!strcmp(tagName, "sceneMode")) {
		s.modeOn = (reader.readTagOrAttributeValueInt() != 0);
		reader.exitTag("sceneMode");
	}
	else if (!strcmp(tagName, "sceneFader")) {
		s.fader = static_cast<uint8_t>(std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0, kFaderMax));
		reader.exitTag("sceneFader");
	}
	else if (!strcmp(tagName, "sceneA")) {
		int32_t scene = reader.readTagOrAttributeValueInt();
		s.a = (scene >= 0 && scene < kNumScenes) ? static_cast<int8_t>(scene) : kNoScene;
		reader.exitTag("sceneA");
	}
	else if (!strcmp(tagName, "sceneB")) {
		int32_t scene = reader.readTagOrAttributeValueInt();
		s.b = (scene >= 0 && scene < kNumScenes) ? static_cast<int8_t>(scene) : kNoScene;
		reader.exitTag("sceneB");
	}
	else if (!strcmp(tagName, "sceneMuteA")) {
		s.mutedA = (reader.readTagOrAttributeValueInt() != 0);
		reader.exitTag("sceneMuteA");
	}
	else if (!strcmp(tagName, "sceneMuteB")) {
		s.mutedB = (reader.readTagOrAttributeValueInt() != 0);
		reader.exitTag("sceneMuteB");
	}
	else if (!strcmp(tagName, "sceneEditB")) {
		s.editB = (reader.readTagOrAttributeValueInt() != 0);
		reader.exitTag("sceneEditB");
	}
	else {
		return false;
	}
	return true;
}

void Scenes::writeLocksToFile(Serializer& writer, Song* song) {
	SongScenes const& s = song->scenes;
	if (!s.hasLocks()) {
		return;
	}
	writer.writeArrayStart("sceneLocks");
	for (int32_t scene = 0; scene < kNumScenes; scene++) {
		for (Lock const& lock : s.locks[scene]) {
			// A track is saved as its place in the song's list, a kit row as its place in the kit
			int32_t track = -1;
			int32_t row = -1;
			if (lock.output != nullptr) {
				int32_t index = 0;
				for (Output* output = song->firstOutput; output != nullptr; output = output->next) {
					if (output == lock.output) {
						track = index;
						break;
					}
					index++;
				}
				if (track < 0) {
					continue;
				}
				if (lock.drum != nullptr) {
					if (!rowInKit(lock.output, lock.drum)) {
						continue;
					}
					row = static_cast<Kit*>(lock.output)->getDrumIndex(lock.drum);
				}
			}
			writer.writeOpeningTagBeginning("lock", true);
			writer.writeAttribute("scene", scene, false);
			writer.writeAttribute("track", track, false);
			writer.writeAttribute("row", row, false);
			writer.writeAttribute("kind", static_cast<int32_t>(lock.kind), false);
			writer.writeAttribute("param", lock.paramId, false);
			writer.writeAttribute("value", lock.value, false);
			writer.closeTag(true);
		}
	}
	writer.writeArrayEnding("sceneLocks");
}

void Scenes::readLocksFromFile(Deserializer& reader, Song* song) {
	SongScenes& s = song->scenes;
	char const* tagName;
	reader.match('[');
	while (reader.match('{') && *(tagName = reader.readNextTagOrAttributeName())) {
		if (!strcmp(tagName, "lock")) {
			int32_t scene = -1;
			int32_t track = -1;
			int32_t row = -1;
			int32_t kind = -1;
			int32_t paramId = 0;
			int32_t value = 0;
			reader.match('{'); // enter value object
			while (*(tagName = reader.readNextTagOrAttributeName())) {
				if (!strcmp(tagName, "scene")) {
					scene = reader.readTagOrAttributeValueInt();
				}
				else if (!strcmp(tagName, "track")) {
					track = reader.readTagOrAttributeValueInt();
				}
				else if (!strcmp(tagName, "row")) {
					row = reader.readTagOrAttributeValueInt();
				}
				else if (!strcmp(tagName, "kind")) {
					kind = reader.readTagOrAttributeValueInt();
				}
				else if (!strcmp(tagName, "param")) {
					paramId = reader.readTagOrAttributeValueInt();
				}
				else if (!strcmp(tagName, "value")) {
					value = reader.readTagOrAttributeValueInt();
				}
			}
			if (scene >= 0 && scene < kNumScenes && kind >= 0 && isLockable(static_cast<params::Kind>(kind))
			    && track >= -1 && track < 32767 && row >= -1 && row < 32767
			    && s.locks[scene].size() < kMaxLocksPerScene) {
				s.locks[scene].push_back({nullptr, nullptr, paramId, value, static_cast<params::Kind>(kind),
				                          static_cast<int16_t>(track), static_cast<int16_t>(row)});
				s.unresolved = true;
			}
		}
		else {
			reader.exitTag();
		}
		reader.match('}'); // end value object
		reader.match('}'); // end box
	}
	reader.match(']'); // end array
}

void Scenes::resolveAfterLoad(Song* song) {
	SongScenes& s = song->scenes;
	if (!s.unresolved) {
		return;
	}
	s.unresolved = false;
	for (auto& scene : s.locks) {
		for (Lock& lock : scene) {
			if (lock.fileTrack < 0) {
				continue; // The song's own master FX (or a lock made since)
			}
			int32_t index = lock.fileTrack;
			Output* output = song->firstOutput;
			while (output != nullptr && index > 0) {
				output = output->next;
				index--;
			}
			lock.output = output;
			lock.drum = nullptr;
			if (output != nullptr && lock.fileRow >= 0) {
				Drum* drum = (output->type == OutputType::KIT)
				                 ? static_cast<Kit*>(output)->getDrumFromIndexAllowNull(lock.fileRow)
				                 : nullptr;
				if (drum != nullptr && drum->type == DrumType::SOUND) {
					lock.drum = static_cast<SoundDrum*>(drum);
				}
				else {
					lock.output = nullptr;
				}
			}
			if (lock.output == nullptr) {
				lock.fileTrack = -2; // Not found: dropped just below
			}
			else {
				lock.fileTrack = -1;
				lock.fileRow = -1;
			}
		}
		std::erase_if(scene, [](Lock const& lock) { return lock.fileTrack == -2; });
	}
}

} // namespace deluge::scenes
