/*
 * Copyright © 2026 thisisbribery
 *
 * This file is part of the Bribeluge firmware, built on The Synthstrom Audible Deluge Firmware.
 *
 * This is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

#include "processing/sound/share_link.h"
#include "definitions_cxx.hpp"
#include "drivers/usb/bribe_sat_host.h"
#include "drivers/usb/usb_audio.h"
#include "io/midi/midi_device.h"
#include "io/midi/midi_device_manager.h"
#include "memory/general_memory_allocator.h"
#include "model/instrument/instrument.h"
#include "model/song/song.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include "modulation/patch/patch_cable_set.h"
#include "playback/playback_handler.h"
#include "processing/engines/audio_engine.h"
#include "processing/sound/sat_link.h"
#include "processing/sound/share_setup.h"
#include "processing/sound/sound_instrument.h"
#include "processing/stem_export/stem_export.h"
#include "storage/flash_storage.h"
#include "storage/storage_manager.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <new>

extern "C" {
extern uint8_t currentlyAccessingCard;
}

namespace deluge::share {

namespace params = deluge::modulation::params;

bool anyOwned = false;

namespace {

constexpr uint8_t kVersion = 1;
constexpr uint32_t kLinkTimeout = kSampleRate / 2;
constexpr uint32_t kNoteArrives = kSampleRate / 5; ///< By when a note's audio is certain to be here
constexpr uint32_t kTailQuiet = kSampleRate / 10;  ///< Silence this long is the end of a tail
constexpr uint32_t kCheckPeriod = kSampleRate / 5; ///< How often a sound's settings are looked over
constexpr uint32_t kRoutinePeriod = kSampleRate / 100;
constexpr uint32_t kSyncPeriod = kSampleRate / 20;
constexpr uint32_t kListPeriod = kSampleRate;
constexpr uint32_t kSlowValuePeriod = kSampleRate / 10;
constexpr int32_t kMultitrackShift = 3; ///< 16 bit samples come back this much louder
constexpr int32_t kTextSize = 32768;    ///< The size of a FileWriter's buffer
// A note waits behind whatever was sent just before it, and the cable takes about 130 bytes a millisecond. So anything
// long goes in pieces
constexpr int32_t kChunk = 96;
constexpr uint32_t kChunkPeriod = kSampleRate / 333;
constexpr int32_t kValuesAtOnce = 16;
constexpr int32_t kMaxTracks = 64;
// An FM-1. Its parts 3 and 4 are the track's left and right
constexpr uint32_t kSatellitePart = 2;
constexpr uint32_t kSatelliteParts = 3u << kSatellitePart;
constexpr uint32_t kSatelliteCheckPeriod = kSampleRate / 20;
/// How often a moving knob's value goes to it, at most: it glides from one to the next
constexpr uint32_t kSatelliteValuePeriod = 128;
/// SysEx bytes that may be waiting when one does. A value that waits behind older ones is a knob that lags
constexpr int32_t kSatelliteBacklog = 48;

enum Message : uint8_t { TRACKS = 1, PRESET = 2, EVENTS = 3, SYNC = 4, SETUP = 5 };
/// Events, each one's slot in the top bits
enum Event : uint8_t { TIME, NOTE_ON, NOTE_OFF, ALL_OFF, PATCHED, UNPATCHED, CABLE, EXPRESSION, LFO_PHASE, TEMPO };

struct Slot {
	SoundInstrument* owner;
	uint32_t hash;
	uint32_t lastNoteAt;
	uint32_t heardAt;
	uint32_t slowSentAt;
	uint32_t textSentAt;
	std::array<uint32_t, 4> held;
	uint8_t generation; ///< Of the preset the computer should have, 1 to 127
	uint8_t loaded;     ///< The one it has. 0 none of this sound's
	bool wantsText;
	bool played;
	bool heard;
	bool resend;  ///< Every knob, as the computer's just loaded the preset
	bool filling; ///< The FM-1 hasn't been sent every knob yet, so it can't play
	int32_t setupLength;
	std::array<uint8_t, kSetupMost> setup; ///< What the FM-1 has
	std::array<int32_t, params::kNumParams> patched;
	std::array<int32_t, params::UNPATCHED_SOUND_MAX_NUM> unpatched;
	std::array<int32_t, kMaxNumPatchCables> cables;
	std::array<int32_t, kNumExpressionDimensions + 2> expression; ///< Then the two bend ranges
	std::array<uint32_t, 2> lfoPhase;
	uint64_t tempo;
};

PLACE_SDRAM_BSS Slot slots[kNumSlots];
PLACE_SDRAM_BSS uint8_t queue[1000]; ///< Events on their way
PLACE_SDRAM_BSS uint8_t message[1100];
int32_t textLength = 0, textSent = 0;
uint32_t chunkSentAt = 0;
int32_t valuesLeft = 0; ///< That syncValues() may still send this time
uint32_t listHash = 0;
int32_t textSlot = -1;
int32_t queued = 0;
uint32_t queueTime = 0;

MIDICable* cable = nullptr;
uint32_t pingAt = 0;
bool pinged = false;
bool satellite = false;     ///< The other machine is an FM-1 that we're the host of
uint8_t satelliteEpoch = 0; ///< The link it's on (bribe_sat_host.h), 0 none
uint32_t checkedAt = 0, syncedAt = 0, listedAt = 0;
/// From the computer, until the main loop gets to it: the track for each slot plus one, 0 none
uint8_t requested[kNumSlots] = {};
volatile bool requestPending = false;

uint32_t now() {
	return AudioEngine::audioSampleTimer;
}

/// Writes a sound as its preset's XML into text, or only works out its hash
class TextWriter final : public XMLSerializer {
public:
	PLACE_SDRAM_TEXT void begin(bool store) {
		store_ = store;
		hash_ = 2166136261u;
		length_ = 0;
		reset();
	}
	PLACE_SDRAM_TEXT void write(char const* output) override {
		for (; *output != 0; output++) {
			const auto c = static_cast<uint8_t>(*output);
			hash_ = (hash_ ^ c) * 16777619u;
			if (store_ && length_ < kTextSize) {
				getBufferPtr()[length_] = (c < 0x80) ? static_cast<char>(c) : '?';
			}
			length_++;
			if ((length_ & 511) == 0) {
				AudioEngine::runRoutine(); // A whole preset takes longer than the audio can wait
			}
		}
	}
	uint32_t hash_ = 0;
	int32_t length_ = 0;

private:
	bool store_ = false;
};
TextWriter* writer = nullptr;

int32_t numSlots() {
	return satellite ? 1 : std::min<int32_t>(deluge::usb_audio::numInputs(), kNumSlots);
}

bool linked() {
	return pinged && now() - pingAt < kLinkTimeout && !stemExport.processStarted
	       && (satellite ? (bribeSatLinked() != 0 && satelliteEpoch == static_cast<uint8_t>(bribeSatEpoch()))
	                     : deluge::usb_audio::receivingFromHost());
}

Slot* slotOf(Sound const* sound) {
	for (Slot& slot : slots) {
		if (slot.owner != nullptr && static_cast<Sound const*>(slot.owner) == sound) {
			return &slot;
		}
	}
	return nullptr;
}

/// Whether to look for moved knobs now. Any that aren't sent yet go with the value they have next time
bool timeForValues() {
	static uint32_t sentAt = 0;
	if (!satellite) {
		return true;
	}
	if (now() - sentAt < kSatelliteValuePeriod || cable == nullptr
	    || static_cast<int32_t>(cable->sendBufferSpace()) < MIDI_SEND_BUFFER_LEN_RING * 3 - kSatelliteBacklog) {
		return false;
	}
	sentAt = now();
	return true;
}

bool isActive(Slot const& slot) {
	return slot.owner != nullptr && slot.loaded != 0 && !slot.filling && linked();
}

bool anyHeld(Slot const& slot) {
	return (slot.held[0] | slot.held[1] | slot.held[2] | slot.held[3]) != 0;
}

/// The files a sound plays are on our card, so it has to play them
PLACE_SDRAM_TEXT bool shareable(Sound const& sound) {
	if (sound.synthMode == SynthMode::TB303) {
		return true;
	}
	for (Source const& source : sound.sources) {
		switch (source.oscType) {
		case OscType::SAMPLE:
		case OscType::WAVETABLE:
		case OscType::INPUT_L:
		case OscType::INPUT_R:
		case OscType::INPUT_STEREO:
			return false;
		default:
			break;
		}
	}
	return true;
}

PLACE_SDRAM_TEXT uint8_t* put32(uint8_t* out, uint32_t value) {
	for (int32_t shift = 28; shift >= 0; shift -= 7) {
		*out++ = (value >> shift) & 0x7F;
	}
	return out;
}

PLACE_SDRAM_TEXT bool send(uint8_t type, uint8_t const* body, int32_t length) {
	constexpr uint8_t kHeader[] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x60};
	const int32_t total = length + static_cast<int32_t>(sizeof(kHeader)) + 2;
	if (cable == nullptr || total > static_cast<int32_t>(sizeof(message))
	    || static_cast<int32_t>(cable->sendBufferSpace()) < total + 24) {
		return false;
	}
	memcpy(message, kHeader, sizeof(kHeader));
	message[sizeof(kHeader)] = type;
	memcpy(&message[sizeof(kHeader) + 1], body, length);
	message[total - 1] = 0xF7;
	cable->sendSysex(message, total);
	return true;
}

PLACE_SDRAM_TEXT void flush() {
	if (queued > 0 && send(EVENTS, queue, queued)) {
		queued = 0;
	}
}

/// Queues an event. room: how much of the queue to leave. False if there isn't that
PLACE_SDRAM_TEXT bool push(Slot const& slot, Event event, uint8_t const* body, int32_t length, int32_t room = 0) {
	if (queued + length + 7 + room > static_cast<int32_t>(sizeof(queue))) {
		return false;
	}
	if (queued == 0 || queueTime != now()) {
		queueTime = now();
		queue[queued++] = TIME;
		put32(&queue[queued], queueTime);
		queued += 5;
	}
	queue[queued++] = event | ((&slot - slots) << 4);
	memcpy(&queue[queued], body, length);
	queued += length;
	return true;
}

/// Sends a value if it's changed
PLACE_SDRAM_TEXT void pushValue(Slot& slot, Event event, int32_t id, int32_t value, int32_t& sent) {
	if (slot.resend) {
		sent = ~value;
	}
	if (value == sent) [[likely]] {
		return;
	}
	if (valuesLeft <= 0) {
		return; // Next time
	}
	uint8_t body[10];
	uint8_t* out = body;
	if (event == CABLE) {
		out = put32(out, id);
	}
	else {
		*out++ = id;
	}
	out = put32(out, value);
	if (push(slot, event, body, out - body, 200)) {
		sent = value;
		valuesLeft--;
	}
	else {
		valuesLeft = 0; // No room for more either
	}
}

PLACE_SDRAM_TEXT void syncValues(Slot& slot, ParamManagerForTimeline* paramManager) {
	Sound& sound = *slot.owner;
	valuesLeft = kValuesAtOnce;
	for (int32_t p = 0; p < params::FIRST_GLOBAL; p++) {
		pushValue(slot, PATCHED, p, sound.getSmoothedPatchedParamValue(p, *paramManager), slot.patched[p]);
	}
	for (int32_t p : {params::GLOBAL_LFO_FREQ_1, params::GLOBAL_LFO_FREQ_2}) {
		pushValue(slot, PATCHED, p, sound.getSmoothedPatchedParamValue(p, *paramManager), slot.patched[p]);
	}
	UnpatchedParamSet* unpatched = paramManager->getUnpatchedParamSet();
	for (int32_t p = 0; p < params::UNPATCHED_SOUND_MAX_NUM; p++) {
		if (satellite && p != params::UNPATCHED_PORTAMENTO) {
			continue; // Its one voice has no use for the others
		}
		pushValue(slot, UNPATCHED, p, unpatched->getValue(p), slot.unpatched[p]);
	}
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numPatchCables; c++) {
		PatchCable& cable = cables->patchCables[c];
		pushValue(slot, CABLE, PatchCableSet::getParamId(cable.destinationParamDescriptor, cable.from),
		          cable.param.getCurrentValue(), slot.cables[c]);
	}
	for (int32_t i = 0; i < kNumExpressionDimensions; i++) {
		pushValue(slot, EXPRESSION, i, sound.monophonicExpressionValues[i], slot.expression[i]);
	}
	ExpressionParamSet* expression = paramManager->getExpressionParamSet();
	uint8_t const* bendRanges = (expression != nullptr) ? expression->bendRanges : FlashStorage::defaultBendRange;
	for (int32_t i = 0; i < 2; i++) {
		pushValue(slot, EXPRESSION, kNumExpressionDimensions + i, bendRanges[i],
		          slot.expression[kNumExpressionDimensions + i]);
	}
	if (slot.resend || now() - slot.slowSentAt >= kSlowValuePeriod) {
		slot.slowSentAt = now();
		uint8_t body[15];
		const std::array<uint32_t, 2> phases = {sound.globalLFO1.phase, sound.globalLFO3.phase};
		for (int32_t i = 0; i < 2; i++) {
			if (cables->isSourcePatchedToSomething(i == 0 ? PatchSource::LFO_GLOBAL_1 : PatchSource::LFO_GLOBAL_2)) {
				body[0] = i;
				put32(&body[1], phases[i]);
				push(slot, LFO_PHASE, body, 6, 100);
			}
		}
		const uint64_t tempo = playbackHandler.getTimePerInternalTickBig();
		if (slot.resend || tempo != slot.tempo) {
			put32(put32(put32(body, tempo >> 32), tempo), playbackHandler.getTimePerInternalTickInverse(true));
			if (push(slot, TEMPO, body, 15, 100)) {
				slot.tempo = tempo;
			}
		}
	}
	slot.resend = false;
	if (valuesLeft > 0) {
		slot.filling = false;
	}
}

PLACE_SDRAM_TEXT void release(Slot& slot) {
	if (slot.owner == nullptr) {
		return;
	}
	push(slot, ALL_OFF, nullptr, 0);
	if (satellite) {
		flush();
		send(SETUP, nullptr, 0); // Its own parts 3 and 4 come back
	}
	slot.owner = nullptr;
	slot.loaded = 0;
	slot.held = {};
	slot.played = slot.heard = false;
	if (textSlot == &slot - slots) {
		textSlot = -1;
	}
	anyOwned = std::ranges::any_of(slots, [](Slot const& s) { return s.owner != nullptr; });
}

PLACE_SDRAM_BSS uint8_t setup[kSetupMost];

/// A track's knobs. Null if it has none yet, where Output::getParamManager() would freeze
PLACE_SDRAM_TEXT ParamManagerForTimeline* knobsOf(SoundInstrument& sound) {
	if (Clip* clip = sound.getActiveClip()) {
		return &clip->paramManager;
	}
	return static_cast<ParamManagerForTimeline*>(
	    currentSong->getBackedUpParamManagerPreferablyWithClip(static_cast<ModControllableAudio*>(&sound), nullptr));
}

/// The settings the FM-1 plays a sound by, into setup. 0 if it can't
PLACE_SDRAM_TEXT int32_t setupFor(SoundInstrument& sound, ParamManagerForTimeline* paramManager) {
	if (paramManager == nullptr || !paramManager->containsAnyMainParamCollections()) {
		return 0;
	}
	ArpeggiatorSettings const* arp = sound.getArpSettings();
	return writeSetup(sound, paramManager, arp != nullptr && arp->mode != ArpMode::OFF, 0, setup);
}

/// Sends what's in setup, if it isn't what the FM-1 has
PLACE_SDRAM_TEXT void sendSetup(Slot& slot, int32_t length) {
	const bool same = length == slot.setupLength && memcmp(&setup[1], &slot.setup[1], length - 1) == 0;
	const bool lost = slot.loaded == 0 && slot.textSentAt != 0 && now() - slot.textSentAt >= kSampleRate;
	if (same && !lost) {
		return;
	}
	flush(); // What was before it stays before it
	setup[0] = (slot.generation % 127) + 1;
	if (queued > 0 || !send(SETUP, setup, length)) {
		return; // No room: next time
	}
	slot.generation = setup[0];
	memcpy(slot.setup.data(), setup, length);
	slot.setupLength = length;
	slot.textSentAt = now() | 1u;
	if (lost) {
		slot.resend = slot.filling = true; // It may have started afresh
	}
	else if (slot.loaded != 0) {
		slot.loaded = slot.generation; // It carries on playing with the change
	}
	for (int32_t& cable : slot.cables) {
		cable ^= 1; // A new cable starts at nothing there, and they may have moved along
	}
}

/// Whether a track's playing, or could be any moment
PLACE_SDRAM_TEXT bool inUse(SoundInstrument& sound) {
	Clip* clip = sound.getActiveClip();
	return (clip != nullptr && playbackHandler.isEitherClockActive() && currentSong->isClipActive(clip))
	       || sound.hasActiveVoices() || soundingSlow(&sound);
}

/// The FM-1: gives it the first track in the song it can play, and any change to that track's settings. The track keeps
/// it until it's quiet and another that it can play is in use
PLACE_SDRAM_TEXT void checkSatellite() {
	Slot& slot = slots[0];
	// A SAT track that has one of the parts keeps it
	const bool partsFree = (deluge::sat::claimedParts() & kSatelliteParts) == 0;
	SoundInstrument* owner = nullptr;  // The one that has it, if it's still here and it can still play it
	SoundInstrument* first = nullptr;  // The first it could play
	SoundInstrument* wanted = nullptr; // The first of those in use
	for (Output* output = currentSong->firstOutput; output != nullptr && partsFree; output = output->next) {
		if (output->type != OutputType::SYNTH) {
			continue;
		}
		auto* sound = static_cast<SoundInstrument*>(output);
		if (setupFor(*sound, knobsOf(*sound)) == 0) {
			continue;
		}
		first = (first == nullptr) ? sound : first;
		owner = (sound == slot.owner) ? sound : owner;
		wanted = (wanted == nullptr && inUse(*sound)) ? sound : wanted;
	}
	SoundInstrument* pick = (owner != nullptr && (wanted == nullptr || inUse(*owner))) ? owner
	                        : (wanted != nullptr)                                      ? wanted
	                                                                                   : first;
	if (pick != slot.owner) {
		if (slot.owner != nullptr) {
			release(slot);
			return; // Another may have its place next time
		}
		const uint8_t generation = slot.generation;
		slot = {};
		slot.generation = generation;
		slot.owner = pick;
		slot.filling = slot.resend = true;
		anyOwned = true;
	}
	if (pick != nullptr) {
		sendSetup(slot, setupFor(*pick, knobsOf(*pick))); // (setup has the last one looked at)
	}
}

/// What the sound is, its knobs aside
PLACE_SDRAM_TEXT uint32_t hashOf(SoundInstrument& sound, ParamManagerForTimeline* paramManager) {
	writer->begin(false);
	sound.Sound::writeToFile(*writer, false, nullptr, nullptr, nullptr);
	uint32_t hash = writer->hash_;
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numPatchCables; c++) {
		PatchCable const& cable = cables->patchCables[c];
		hash = (hash ^ cable.destinationParamDescriptor.data) * 16777619u;
		hash = (hash ^ (static_cast<uint32_t>(cable.from) << 8 | static_cast<uint32_t>(cable.polarity))) * 16777619u;
	}
	return hash;
}

PLACE_SDRAM_TEXT void writeText(int32_t s, ParamManagerForTimeline* paramManager) {
	writer->begin(true);
	writer->writeOpeningTagBeginning("sound");
	writer->writeFirmwareVersion();
	slots[s].owner->Sound::writeToFile(*writer, false, paramManager, nullptr, nullptr);
	writer->writeClosingTag("sound");
	if (writer->length_ > kTextSize) {
		release(slots[s]); // It stays here
		return;
	}
	slots[s].wantsText = false;
	textSlot = s;
	textLength = writer->length_;
	textSent = 0;
}

PLACE_SDRAM_TEXT void sendText() {
	if (textSlot >= 0 && now() - chunkSentAt >= kChunkPeriod) {
		uint8_t body[6 + kChunk];
		const int32_t n = std::min<int32_t>(textLength - textSent, kChunk);
		body[0] = textSlot;
		body[1] = slots[textSlot].generation;
		body[2] = textSent >> 7 >> 7;
		body[3] = (textSent >> 7) & 0x7F;
		body[4] = textSent & 0x7F;
		// Whether it's the last piece, and how the song's ticks count, which the sync levels in the text go by
		body[5] = ((textSent + n >= textLength) ? 1 : 0)
		          | (std::clamp<int32_t>(currentSong->getInputTickMagnitude() + 16, 0, 31) << 1);
		memcpy(&body[6], &writer->getBufferPtr()[textSent], n);
		if (!send(PRESET, body, 6 + n)) {
			return;
		}
		chunkSentAt = now();
		textSent += n;
		if (textSent >= textLength) {
			slots[textSlot].textSentAt = now();
			textSlot = -1;
		}
	}
}

/// The song's tracks: how many, then each one's number, whether it can be shared (bit 0) and is (bit 1 and up, its slot
/// plus one), and name
PLACE_SDRAM_TEXT void sendTracks() {
	uint8_t body[1000];
	int32_t n = 0, count = 0, index = 0;
	body[n++] = kVersion;
	body[n++] = numSlots();
	body[n++] = deluge::usb_audio::receivingFromHost() ? 1 : 0;
	const int32_t countAt = n++;
	for (Output* output = currentSong->firstOutput; output != nullptr && index < kMaxTracks;
	     output = output->next, index++) {
		if (output->type != OutputType::SYNTH || n > static_cast<int32_t>(sizeof(body)) - 40) {
			continue;
		}
		auto* sound = static_cast<SoundInstrument*>(output);
		Slot const* slot = slotOf(sound);
		body[n++] = index;
		body[n++] = (shareable(*sound) ? 1 : 0) | ((slot != nullptr) ? (slot - slots + 1) << 1 : 0);
		const int32_t lengthAt = n++;
		for (char const* c = output->name.get(); *c != 0 && n - lengthAt <= 30; c++) {
			body[n++] = (*c >= 0x20 && *c < 0x7F) ? *c : '?';
		}
		body[lengthAt] = n - lengthAt - 1;
		count++;
	}
	body[countAt] = count;
	uint32_t hash = 2166136261u;
	for (int32_t i = 0; i < n; i++) {
		hash = (hash ^ body[i]) * 16777619u;
	}
	// Over and over while there's nothing to hold up, then only when it's changed
	if ((hash != listHash || !playbackHandler.isEitherClockActive()) && send(TRACKS, body, n)) {
		listHash = hash;
	}
}

/// The computer's picks
PLACE_SDRAM_TEXT void takeRequest() {
	requestPending = false;
	for (int32_t s = 0; s < kNumSlots; s++) {
		SoundInstrument* pick = nullptr;
		int32_t index = 1;
		for (Output* output = currentSong->firstOutput; output != nullptr; output = output->next, index++) {
			if (index == requested[s] && s < numSlots() && output->type == OutputType::SYNTH) {
				pick = static_cast<SoundInstrument*>(output);
			}
		}
		if (pick == slots[s].owner) {
			continue;
		}
		release(slots[s]);
		if (pick != nullptr && shareable(*pick) && slotOf(pick) == nullptr) {
			const uint8_t generation = slots[s].generation;
			slots[s] = {};
			slots[s].generation = generation; // The next one's made when its settings are first looked at
			slots[s].owner = pick;
			anyOwned = true;
			checkedAt = now() - kCheckPeriod;
		}
	}
	listedAt = now() - kListPeriod;
}

PLACE_SDRAM_TEXT void checkOwners() {
	for (int32_t s = 0; s < kNumSlots; s++) {
		Slot& slot = slots[s];
		if (slot.owner == nullptr) {
			continue;
		}
		bool inSong = false;
		for (Output* output = currentSong->firstOutput; output != nullptr; output = output->next) {
			inSong = inSong || output == static_cast<Output*>(slot.owner);
		}
		if (!inSong || !shareable(*slot.owner)) {
			release(slot);
			continue;
		}
		ParamManagerForTimeline* paramManager =
		    static_cast<ParamManagerForTimeline*>(slot.owner->getParamManager(currentSong));
		if (paramManager == nullptr || !paramManager->containsAnyMainParamCollections()) {
			continue;
		}
		const uint32_t hash = hashOf(*slot.owner, paramManager);
		if (hash != slot.hash || slot.generation == 0 || slot.loaded == 0) {
			if (hash != slot.hash || slot.generation == 0) {
				slot.hash = hash;
				slot.generation = (slot.generation % 127) + 1;
				slot.wantsText = true;
			}
			else if (slot.textSentAt != 0 && textSlot != s && now() - slot.textSentAt >= kSampleRate) {
				slot.wantsText = true; // It never got it
			}
		}
		if (slot.wantsText && (textSlot < 0 || textSlot == s)) {
			writeText(s, paramManager);
		}
	}
}

} // namespace

PLACE_SDRAM_TEXT bool ownedSlow(Sound const* sound) {
	return slotOf(sound) != nullptr;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool activeSlow(Sound const* sound) {
	Slot const* slot = slotOf(sound);
	return slot != nullptr && isActive(*slot);
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool soundingSlow(Sound const* sound) {
	Slot const* slot = slotOf(sound);
	if (slot == nullptr || !isActive(*slot)) {
		return false;
	}
	if (satellite && (bribeSatPartSounding(kSatellitePart) != 0 || bribeSatPartSounding(kSatellitePart + 1) != 0)) {
		return true;
	}
	return anyHeld(*slot) || (slot->played && now() - slot->lastNoteAt < kNoteArrives)
	       || (slot->heard && now() - slot->heardAt < kTailQuiet);
}

PLACE_SDRAM_TEXT void forgetSlow(Sound const* sound) {
	if (Slot* slot = slotOf(sound)) {
		release(*slot);
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void noteOn(Sound& sound, ParamManagerForTimeline* paramManager, int32_t note,
                                               int32_t velocity, int32_t channel, bool tails) {
	Slot* slot = slotOf(&sound);
	if (slot == nullptr || note < 0 || note > 127) {
		return;
	}
	if (satellite && slot->setupLength > 0) {
		// A setting that's just been changed counts for this note
		const int32_t length = setupFor(*slot->owner, paramManager);
		if (length > 0) {
			sendSetup(*slot, length);
		}
	}
	syncValues(*slot, paramManager); // It may not have been rendering, so the computer hasn't heard about its knobs
	const uint8_t body[3] = {static_cast<uint8_t>(note), static_cast<uint8_t>(std::clamp<int32_t>(velocity, 0, 127)),
	                         static_cast<uint8_t>(std::clamp<int32_t>(channel, 0, 127))};
	if (push(*slot, NOTE_ON, body, 3) && tails) {
		slot->held[note >> 5] |= 1u << (note & 31);
	}
	slot->lastNoteAt = now();
	slot->played = true;
	flush();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void noteOff(Sound& sound, int32_t note) {
	Slot* slot = slotOf(&sound);
	if (slot == nullptr) {
		return;
	}
	if (note == ALL_NOTES_OFF) {
		for (uint8_t n = 0; n < 128; n++) { // (ALL_OFF would cut their tails)
			if (noteHeld(sound, n)) {
				push(*slot, NOTE_OFF, &n, 1);
			}
		}
		slot->held = {};
		slot->lastNoteAt = now();
		flush();
		return;
	}
	if (note < 0 || note > 127 || (!noteHeld(sound, note) && !isActive(*slot))) {
		return;
	}
	const auto body = static_cast<uint8_t>(note);
	if (!push(*slot, NOTE_OFF, &body, 1)) {
		queued = 0;               // The computer's stopped listening: better everything off than a note stuck
		for (Slot& any : slots) { // Both, as there may have been either's note offs in there
			push(any, ALL_OFF, nullptr, 0);
			any.held = {};
		}
		return;
	}
	slot->held[note >> 5] &= ~(1u << (note & 31));
	slot->lastNoteAt = now();
	flush();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool noteHeld(Sound const& sound, int32_t note) {
	Slot const* slot = anyOwned ? slotOf(&sound) : nullptr;
	return slot != nullptr && note >= 0 && note <= 127 && ((slot->held[note >> 5] >> (note & 31)) & 1u) != 0;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void silence(Sound& sound) {
	Slot* slot = anyOwned ? slotOf(&sound) : nullptr;
	if (slot == nullptr) {
		return;
	}
	if (soundingSlow(&sound)) {
		push(*slot, ALL_OFF, nullptr, 0);
		flush();
	}
	slot->held = {};
	slot->played = slot->heard = false;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void render(Sound& sound, ParamManagerForTimeline* paramManager,
                                               std::span<StereoSample> buffer) {
	Slot* slot = slotOf(&sound);
	if (slot == nullptr || !isActive(*slot)) {
		return;
	}
	if (timeForValues()) {
		syncValues(*slot, paramManager);
	}
	flush();
	if (satellite) {
		int32_t const* part = bribeSatPart(kSatellitePart, buffer.size());
		if (part != nullptr) {
			for (StereoSample& sample : buffer) { // At the level the voices have here
				sample.l = add_saturate(sample.l, part[0]);
				sample.r = add_saturate(sample.r, part[1]);
				part += BRIBE_SAT_NUM_PARTS;
			}
		}
		return;
	}

	const auto input = static_cast<uint8_t>(slot - slots);
	const auto channel = (input == 0) ? AudioInputChannel::USB : AudioInputChannel::USB_2;
	int32_t const* in = AudioEngine::getInputReadPos(channel);
	int32_t const* const end = AudioEngine::getInputBufferEnd(channel);
	AudioEngine::usbInputsMonitoredByTrack |= 1 << input; // Or it'd be heard a second time, without its effects
	const int32_t shift = deluge::usb_audio::multitrackActive() ? kMultitrackShift : 0;
	int32_t any = 0;
	for (StereoSample& sample : buffer) {
		const int32_t l = in[0] >> shift;
		const int32_t r = in[1] >> shift;
		any |= l | r;
		sample.l = add_saturate(sample.l, l);
		sample.r = add_saturate(sample.r, r);
		in += NUM_MONO_INPUT_CHANNELS;
		if (in >= end) {
			in -= SSI_RX_BUFFER_NUM_SAMPLES * NUM_MONO_INPUT_CHANNELS;
		}
	}
	if (any != 0) {
		slot->heard = true;
		slot->heardAt = now();
	}
}

PLACE_SDRAM_TEXT uint32_t satelliteParts() {
	return (satellite && slots[0].owner != nullptr && slots[0].loaded != 0) ? kSatelliteParts : 0;
}

PLACE_SDRAM_TEXT void routine() {
	static uint32_t ranAt = 0;
	if (currentSong == nullptr || currentlyAccessingCard != 0) {
		return;
	}
	const uint8_t epoch = (bribeSatLinked() != 0) ? static_cast<uint8_t>(bribeSatEpoch()) : 0;
	if (epoch != satelliteEpoch) {
		// An FM-1's been plugged in or pulled out: nothing we sent before counts
		cable = nullptr;
		queued = 0;
		for (Slot& slot : slots) {
			release(slot);
		}
		queued = 0;
		pinged = false;
		satelliteEpoch = epoch;
		satellite = epoch != 0;
	}
	if (satellite && cable == nullptr) {
		const int d = bribeSatMidiDevice();
		if (d >= 0 && d < MAX_NUM_USB_MIDI_DEVICES) {
			cable = connectedUSBMIDIDevices[0][d].cable[0];
		}
	}
	if (satellite && cable != nullptr && now() - syncedAt >= kSyncPeriod) {
		// It answers these, so we know it's one that can play a track (received())
		syncedAt = now();
		uint8_t body[5];
		put32(body, syncedAt);
		send(SYNC, body, 5);
	}
	if (!pinged) {
		return;
	}
	sendText();
	if (now() - ranAt < kRoutinePeriod) {
		return;
	}
	ranAt = now();
	if (now() - pingAt >= 4 * kLinkTimeout) {
		// The computer's gone
		pinged = false;
		queued = 0;
		for (Slot& slot : slots) {
			release(slot);
		}
		queued = 0;
		return;
	}
	if (satellite) {
		Slot& slot = slots[0];
		slot.played = slot.played && now() - slot.lastNoteAt < kNoteArrives; // (before the sample timer wraps round)
		if (now() - checkedAt >= kSatelliteCheckPeriod) {
			checkedAt = now();
			checkSatellite();
		}
		if (slot.owner != nullptr && slot.setupLength > 0) {
			ParamManagerForTimeline* paramManager = knobsOf(*slot.owner);
			if (paramManager != nullptr && paramManager->containsAnyMainParamCollections() && timeForValues()) {
				syncValues(slot, paramManager);
			}
		}
		flush();
		return;
	}
	if (writer == nullptr) {
		// Made once, then kept. FileWriter doesn't check that it gets its buffer, so see that there's room for it first
		auto& allocator = GeneralMemoryAllocator::get();
		void* memory = allocator.allocLowSpeed(sizeof(TextWriter));
		void* room = allocator.allocLowSpeed(kTextSize + 256);
		if (room != nullptr) {
			allocator.dealloc(room);
		}
		if (memory == nullptr || room == nullptr) {
			if (memory != nullptr) {
				allocator.dealloc(memory);
			}
			return;
		}
		writer = new (memory) TextWriter();
	}
	for (Slot& slot : slots) { // (before the sample timer wraps round to them)
		slot.played = slot.played && now() - slot.lastNoteAt < kNoteArrives;
		slot.heard = slot.heard && now() - slot.heardAt < kTailQuiet;
	}
	if (requestPending) {
		takeRequest();
	}
	if (anyOwned && now() - checkedAt >= kCheckPeriod) {
		checkedAt = now();
		checkOwners();
	}
	for (Slot& slot : slots) { // While it isn't rendering too, or all its knobs would go in front of its next note
		if (isActive(slot)) {
			auto* paramManager = static_cast<ParamManagerForTimeline*>(slot.owner->getParamManager(currentSong));
			if (paramManager != nullptr && paramManager->containsAnyMainParamCollections()) {
				syncValues(slot, paramManager);
			}
		}
	}
	flush();
	if (now() - syncedAt >= kSyncPeriod) {
		syncedAt = now();
		uint8_t body[5];
		put32(body, syncedAt);
		send(SYNC, body, 5);
	}
	if (now() - listedAt >= kListPeriod) {
		listedAt = now();
		sendTracks();
	}
}

PLACE_SDRAM_TEXT void received(MIDICable& from, uint8_t const* data, int32_t length) {
	if (length < 1) {
		return;
	}
	switch (data[0]) {
	case 0: // Still there. Then the preset it's playing for each slot
		if (length < 1 + kNumSlots) {
			return;
		}
		if (satellite && (&from != cable || length < 4 || data[3] != kSetupVersion)) {
			return; // Not it, or firmware that reads the settings another way
		}
		if (!pinged || cable != &from) {
			cable = &from;
			listHash = 0;
			listedAt = now() - kListPeriod;
		}
		pinged = true;
		pingAt = now();
		for (int32_t s = 0; s < kNumSlots; s++) {
			Slot& slot = slots[s];
			if (data[1 + s] == 0) {
				slot.loaded = 0;
			}
			else if (data[1 + s] == slot.generation && slot.loaded != slot.generation && slot.owner != nullptr
			         && slot.textSentAt != 0) {
				slot.loaded = slot.generation;
				slot.resend = slot.resend || !satellite; // (the FM-1 gets them with its settings)
			}
		}
		break;
	case 1: // The track for each slot plus one, 0 none
		if (length < 1 + kNumSlots) {
			return;
		}
		memcpy(requested, &data[1], kNumSlots);
		requestPending = true;
		break;
	case 2: // Going
		pingAt = now() - 4 * kLinkTimeout;
		break;
	default:
		break;
	}
}

} // namespace deluge::share
