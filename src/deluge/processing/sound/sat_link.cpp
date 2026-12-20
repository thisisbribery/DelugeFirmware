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

#include "processing/sound/sat_link.h"
#include "definitions_cxx.hpp"
#include "drivers/usb/bribe_sat_host.h"
#include "hid/display/display.h"
#include "io/midi/midi_engine.h"
#include "model/instrument/instrument.h"
#include "model/song/song.h"
#include "processing/engines/audio_engine.h"
#include "processing/sound/share_link.h"
#include "processing/sound/sound_instrument.h"
#include <algorithm>
#include <cmath>

namespace deluge::sat {

static_assert(kNumParts == BRIBE_SAT_NUM_PARTS);

namespace {

/// The controllers the SAT firmware takes for each Knob (its sat.c)
constexpr std::array<uint8_t, kNumKnobs> kKnobCCs = {74, 71, 73, 75, 79, 72, 46, 47, 48, 49, 5};
constexpr uint8_t kNotSent = 0xFF;
constexpr int32_t kBendSemitones = 24;              ///< What we set the part's bend range to, the most it takes
constexpr uint32_t kPatchSettle = kSampleRate / 12; ///< A patch being scrolled past isn't loaded
constexpr uint32_t kNoteArrives = kSampleRate / 10; ///< By when a note's audio is certain to be here

/// The sound each part plays for
std::array<State*, kNumParts> owners{};
bool playedUnlinked = false;
bool saidUnlinked = false;

void send(MIDIMessage message) {
	midiEngine.sendToSatellite(message);
}
void sendCC(uint8_t part, uint8_t cc, uint8_t value) {
	send(MIDIMessage::cc(part, cc, value));
}

/// Calls fn(SoundInstrument&, State&) for every SAT track in the song
template <typename F>
void forEachTrack(F fn) {
	if (currentSong == nullptr) {
		return;
	}
	for (Output* output = currentSong->firstOutput; output != nullptr; output = output->next) {
		if (output->type != OutputType::SYNTH) {
			continue;
		}
		auto& sound = static_cast<SoundInstrument&>(*output);
		if (State* state = sound.sat(); state != nullptr && sound.isSat()) {
			fn(sound, *state);
		}
	}
}

/// The FM-1's patches, in its order (as arrays, so the characters go to SDRAM with the table)
PLACE_SDRAM_RODATA const char kPatchNames[kNumPatches][15] = {
    "MINI LEAD",    "BROOG BASS",   "PLUCK ARP",   "PAD SWELL",   "SINE SOLO",   "SPACE DRONE",    "BLADE BRASS",
    "LUSH STRINGS", "AURA ATMOS",   "UFO",         "PROG LEAD",   "COLD LEAD",   "FUSION LEAD",    "FIFTHS",
    "RAVE ARP",     "ACID LEAD",    "PULSE HERO",  "TITAN",       "FUZZ LEAD",   "GROWL",          "LADDER FLUTE",
    "G FUNK",       "MEGA LEAD",    "PROG SOLO",   "OBOE",        "SOLO VIOLIN", "DREAMER",        "WHISTLE",
    "MELLOW PULSE", "SAX LEAD",     "MINI BASS",   "CHAMELEON",   "SUB BASS",    "WOBBLE BASS",    "OCTAVE PUMP",
    "SEQ BASS",     "REESE",        "RUBBER",      "FUZZ BASS",   "SOUL BASS",   "STRING MACHINE", "WARM PAD",
    "BRUNO PWM",    "CHOIR",        "SWEEP PAD",   "ANGELS",      "ECLIPSE",     "PULSE PAD",      "CELLOS",
    "AIR PAD",      "BROOG BRASS",  "JUMP BRASS",  "TRUMPET",     "FRENCH HORN", "BRASS STAB",     "BRASS SWELL",
    "HORN RIFF",    "TROMBONE",     "FLUGEL",      "FANFARE",     "PLUCK SAW",   "MARIMBA",        "KALIMBA",
    "FUNK ARP",     "NYLON",        "STEELDRUM",   "8-BIT ARP",   "PIZZICATO",   "POP PLUCK",      "HARP",
    "CLAV",         "PIPE ORGAN",   "SYNTH PIANO", "HARPSICHORD", "VIBES",       "REED EP",        "TUBULAR",
    "MUSIC BOX",    "ACCORDION",    "COMBO ORGAN", "DARK DRONE",  "STAR DUST",   "ALIEN CHOIR",    "GLASS HARP",
    "NORTHERN SKY", "PULSAR",       "IRON DRONE",  "GHOST SEQ",   "HORROR",      "SINGING BOWL",   "JET SWEEP",
    "THUNDER",      "WIND",         "SIREN",       "TELEPHONE",   "POWER UP",    "LASER ZAP",      "HELICOPTER",
    "ROBOT",        "CALM SEA",     "SUNRISE",     "NIGHT SWIM",  "GLASS ARP",   "I FEEL ARP",     "VELVET EP",
    "TIN WHISTLE",  "BRASS RISE",   "STACCATO",    "MONO SYNC",   "SOUL KEYS",   "OVERDRIVE",      "MACHINE",
    "SAW WALL",     "STRIKE",       "BIG HOOK",    "ANGRY BUZZ",  "CRUNCH",      "CONTROL",        "SIREN LEAD",
    "MOSQUITO",     "MELLOW MAN",   "FLUTE SOFT",  "HONEY LEAD",  "MOONLIGHT",   "SOFT CLAR",      "VOICE OOH",
    "WARM SQR",     "SILK PAD LD",  "BELL LEAD",   "DREAM FLUTE", "SUB SINE",    "ROUND 808",      "RUBBER SUB",
    "OCTAVE PLK",   "WOBBLE",       "STEP BASS",   "REED BASS",   "TUBE BASS",   "DOUBLE SAW",     "PLUCK BASS",
    "VELVET PAD",   "AURORA",       "MIST STR",    "SWELL PAD",   "OBOE PAD",    "CHOIR SOFT",     "HEAVEN",
    "GLOW PAD",     "MIDNIGHT ST",  "BREATHE",     "BIG BRASS",   "MUTE TRP",    "SAX BRASS",      "STAB 2",
    "HORN SECT",    "SYNTH HORN",   "POWER BRS",   "MUTED HRN",   "OCT BRASS",   "BRASS DRONE",    "HARP 2",
    "KOTO",         "MARIMBA 2",    "CLAV FUNK",   "STEEL PLUCK", "ACOUSTIC",    "TICK PLK",       "BANJO",
    "PLUCK ARP 2",  "CHIME BOX",    "CLAV SOFT",   "REED EP 2",   "HARPSI 2",    "DRAWBAR",        "E.PIANO",
    "ELEC PIANO",   "TAPE STRINGS", "MALLET KEY",  "CHORUS EP",   "TONEWHEEL",   "DEEP SWELL 2",   "GHOST CHOIR",
    "PULSE DRONE",  "OCEAN",        "STARFIELD",   "MOTHER",      "FOG BELLS",   "MACHINE HUM",    "VOID",
    "TIDAL",        "RISER",        "IMPACT",      "RAYGUN",      "STATIC",      "CARPET",         "SPACESHIP",
    "BEEP BOOP",    "GLITCH FX",    "TAPE STOP",   "SUB DROP",
};

} // namespace

bool linked() {
	return bribeSatLinked() != 0;
}

PLACE_SDRAM_TEXT std::string_view patchName(int32_t patch) {
	return kPatchNames[std::clamp<int32_t>(patch, 0, kNumPatches - 1)];
}

PLACE_SDRAM_TEXT State::~State() {
	forget();
}

PLACE_SDRAM_TEXT uint8_t State::part() {
	if (part_ == kPartAuto) {
		uint32_t used = 0;
		forEachTrack([&](SoundInstrument&, State& other) {
			if (&other != this && other.part_ < kNumParts) {
				used |= 1u << other.part_;
			}
		});
		part_ = 0;
		for (uint8_t p = 0; p < kNumParts; p++) {
			if ((used & (1u << p)) == 0) {
				part_ = p;
				break;
			}
		}
	}
	return part_;
}

PLACE_SDRAM_TEXT void State::setPart(uint8_t part) {
	if (part == part_ || part >= kNumParts) {
		return;
	}
	forget();
	part_ = part;
}

PLACE_SDRAM_TEXT void State::setPatch(int32_t patch) {
	patch = std::clamp<int32_t>(patch, 0, kNumPatches - 1);
	if (patch == patch_) {
		return;
	}
	patch_ = static_cast<uint8_t>(patch);
	patchSent_ = false;
	patchChangedAt_ = AudioEngine::audioSampleTimer;
}

bool State::attached() const {
	return part_ < kNumParts && owners[part_] == this && epoch_ == bribeSatEpoch() && linked();
}

/// Gives the part up, quiet
PLACE_SDRAM_TEXT void State::forget() {
	if (part_ < kNumParts && owners[part_] == this) {
		silence();
		owners[part_] = nullptr;
	}
	held_ = {};
	epoch_ = 0;
	playedLately_ = false;
}

PLACE_SDRAM_TEXT bool State::attach(bool force) {
	if (!linked()) {
		return false;
	}
	const uint8_t p = part();
	const bool fresh = !attached();
	if (fresh) {
		State* owner = owners[p];
		if (owner != nullptr && owner != this) {
			if (!force) {
				return false;
			}
			owner->forget();
		}
		owners[p] = this;
		epoch_ = static_cast<uint8_t>(bribeSatEpoch());
		held_ = {};
		knobSent_.fill(kNotSent);
		patchSent_ = false;
		// A part as if just switched on, its bend range the widest
		sendCC(p, 120, 0);
		sendCC(p, 123, 0);
		sendCC(p, 101, 0);
		sendCC(p, 100, 0);
		sendCC(p, 6, kBendSemitones);
		sendCC(p, 38, 0);
		bendSent_ = 0;
		send(MIDIMessage::pitchBend(p, 8192));
	}
	// Until a patch being scrolled to is loaded, notes play on the one before
	if (!patchSent_ && (fresh || AudioEngine::audioSampleTimer - patchChangedAt_ >= kPatchSettle)) {
		allNotesOff();
		sendCC(p, 32, patch_ >> 7);
		send(MIDIMessage::programChange(p, patch_ & 127));
		patchSent_ = true;
	}
	return true;
}

PLACE_SDRAM_TEXT void State::sendKnobs(const std::array<uint8_t, kNumKnobs>& values) {
	for (size_t k = 0; k < kNumKnobs; k++) {
		if (values[k] != knobSent_[k]) {
			knobSent_[k] = values[k];
			sendCC(part_, kKnobCCs[k], values[k]);
		}
	}
}

PLACE_SDRAM_TEXT void State::sendBend(float semitones) {
	const auto bend =
	    static_cast<int16_t>(std::clamp(std::lround(semitones * (8192.f / kBendSemitones)), -8192L, 8191L));
	if (bend != bendSent_) {
		bendSent_ = bend;
		send(MIDIMessage::pitchBend(part_, static_cast<uint16_t>(bend + 8192)));
	}
}

PLACE_SDRAM_TEXT void State::noteOn(int32_t note, int32_t velocity) {
	if (note < 0 || note > 127) {
		return;
	}
	if (noteHeld(note)) {
		noteOff(note); // the FM-1 doesn't start a note that's already down again
	}
	held_[note >> 5] |= 1u << (note & 31);
	lastNoteAt_ = AudioEngine::audioSampleTimer;
	playedLately_ = true;
	send(MIDIMessage::noteOn(part_, note, std::clamp<int32_t>(velocity, 1, 127)));
}

PLACE_SDRAM_TEXT void State::noteOff(int32_t note) {
	if (noteHeld(note)) {
		held_[note >> 5] &= ~(1u << (note & 31));
		send(MIDIMessage::noteOff(part_, note, kDefaultNoteOffVelocity));
	}
}

bool State::noteHeld(int32_t note) const {
	return note >= 0 && note <= 127 && ((held_[note >> 5] >> (note & 31)) & 1u) != 0;
}

PLACE_SDRAM_TEXT void State::allNotesOff() {
	for (int32_t note = 0; note < 128 && anyHeld(); note++) {
		noteOff(note);
	}
}

PLACE_SDRAM_TEXT void State::silence() {
	if (!attached()) {
		held_ = {};
		return;
	}
	if (sounding()) {
		allNotesOff();
		sendCC(part_, 120, 0);
	}
	playedLately_ = false;
}

bool State::sounding() const {
	if (!attached()) {
		return false;
	}
	return anyHeld() || (playedLately_ && AudioEngine::audioSampleTimer - lastNoteAt_ < kNoteArrives)
	       || bribeSatPartSounding(part_) != 0;
}

static uint32_t claimedByTracks = 0;

PLACE_SDRAM_TEXT void routine() {
	uint32_t claimed = 0;
	const bool link = linked();
	if (link) {
		saidUnlinked = playedUnlinked = false;
	}
	// A synth that's been swapped out of the song gives its part up once it's quiet
	std::array<bool, kNumParts> ownerInSong{};
	forEachTrack([&](SoundInstrument&, State& state) {
		if (state.part_ < kNumParts && owners[state.part_] == &state) {
			ownerInSong[state.part_] = true;
		}
	});
	for (uint8_t p = 0; p < kNumParts; p++) {
		if (owners[p] != nullptr && !ownerInSong[p] && !owners[p]->sounding()) {
			owners[p]->forget();
		}
	}
	forEachTrack([&](SoundInstrument& sound, State& state) {
		claimed |= 1u << state.part();
		if (!link) {
			return;
		}
		state.attach(false);
		if (state.playedLately_ && AudioEngine::audioSampleTimer - state.lastNoteAt_ >= kNoteArrives) {
			state.playedLately_ = false; // (before the sample timer wraps round to it)
		}
		// The part was played on the FM-1 itself: the track has to be rendering to hear it
		if (sound.skippingRendering && state.sounding()) {
			sound.reassessRenderSkippingStatus(nullptr);
		}
	});
	claimedByTracks = claimed;
	bribeSatSetClaimed(claimed | deluge::share::satelliteParts());

	if (playedUnlinked && !saidUnlinked && bribeSatMayUseUI()) {
		saidUnlinked = true;
		display->displayPopup("NO SAT");
	}
}

PLACE_SDRAM_TEXT uint32_t claimedParts() {
	return claimedByTracks;
}

PLACE_SDRAM_TEXT void notePlayedUnlinked() {
	playedUnlinked = true;
}

} // namespace deluge::sat
