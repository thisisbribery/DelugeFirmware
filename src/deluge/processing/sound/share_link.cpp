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
#include "gui/ui/ui.h"
#include "hid/display/display.h"
#include "hid/display/oled.h"
#include "io/midi/midi_device.h"
#include "io/midi/midi_device_manager.h"
#include "memory/general_memory_allocator.h"
#include "model/clip/instrument_clip.h"
#include "model/instrument/instrument.h"
#include "model/instrument/kit.h"
#include "model/note/note_row.h"
#include "model/song/song.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include "modulation/patch/patch_cable_set.h"
#include "playback/autofill.h"
#include "playback/playback_handler.h"
#include "processing/engines/audio_engine.h"
#include "processing/sound/share_ahead.h"
#include "processing/sound/share_fx.h"
#include "processing/sound/share_setup.h"
#include "processing/sound/sound_drum.h"
#include "processing/sound/sound_instrument.h"
#include "processing/stem_export/stem_export.h"
#include "storage/flash_storage.h"
#include "storage/storage_manager.h"
#include "util/pack.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <new>

extern "C" {
#include "RZA1/usb/r_usb_basic/r_usb_basic_if.h"
extern uint16_t g_usb_usbmode;
extern uint8_t currentlyAccessingCard;
}

namespace deluge::share {

namespace params = deluge::modulation::params;

bool anyOwned = false;
std::array<bool, kPlaces> steady{};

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
// An FM-1 has ten tracks, each a synth or a 303, and ten channels in five pairs. A track whose voices don't pan
// themselves needs just one, so two of those share a pair. A kit takes a pair, or one between all the kits that have no
// effects of their own (KitLink)
constexpr int32_t kPairs = 5;
constexpr uint8_t kNoPair = 255;
/// The version of what goes over the cable, the FM-1's fourth byte (its bribe.h BRIBE_WIRE_VERSION): 9 has the Deluge's
/// own synths, saturation and all eight of a voice's unison, 10 BRIBERING, 11 its own outputs and a 303's saturation,
/// 12 effects (share_fx.h)
constexpr uint8_t kWireVersion = 12;
/// Slot::place: its first channel, and this if that's its only one
constexpr uint8_t kOneChannel = 16;
/// Where the FM-1's answer has the settings that each of its tracks plays by
constexpr int32_t kAnswerTracks = 8;
/// The FM-1's oscillators for its synths, and what each can count on: as many as this for each a voice has in unison
constexpr int32_t kSatelliteOscs = 56;
constexpr int32_t kPolyOscs = 4, kMonoOscs = 2, kMostOscs = 28;
/// Its kits' rows. The first sixteen always have their memory there. The others lie over the oscillators, 4456 bytes on
/// 1080 (its bribe_voice.cpp Shed): so many are left beside that many rows, and the other way round
constexpr int32_t kKitRows = 32, kOwnRows = 16;
constexpr int32_t oscsBeside(int32_t count) {
	return (count <= kOwnRows) ? kSatelliteOscs
	                           : std::max<int32_t>(kSatelliteOscs - ((count - kOwnRows) * 4456 + 1079) / 1080, 0);
}
constexpr int32_t rowsBeside(int32_t oscs) {
	int32_t count = kKitRows;
	while (count > kOwnRows && oscsBeside(count) < oscs) {
		count--;
	}
	return count;
}
static_assert(oscsBeside(24) == 22 && oscsBeside(29) == 2 && rowsBeside(0) == 32 && rowsBeside(22) == 24);
constexpr uint32_t kSatelliteCheckPeriod = kSampleRate / 20;
/// How often a moving knob's value goes to it, at most: it glides from one to the next
constexpr uint32_t kSatelliteValuePeriod = 128;
/// A track with nothing moving is looked over in full every this many of those, in case something moved unannounced
constexpr uint32_t kFullLook = 8;
/// SysEx bytes that may be waiting when one does. A value that waits behind older ones is a knob that lags
constexpr int32_t kSatelliteBacklog = 48;

enum Message : uint8_t { TRACKS = 1, PRESET = 2, EVENTS = 3, SYNC = 4, ROW = 6, MIRROR = 11, NAMES = 12, TRACK = 13 };
/// Events. For the computer, each one's slot is in the top bits. For the FM-1 they say whose the next byte is
constexpr uint8_t kOfRow = 1 << 4, kOfTrack = 2 << 4;
enum Event : uint8_t {
	TIME,
	NOTE_ON,
	NOTE_OFF,
	ALL_OFF,
	PATCHED,
	UNPATCHED,
	CABLE,
	EXPRESSION,
	LFO_PHASE,
	TEMPO,
	CHOKE,
	MARK,
	PLACE, ///< A kit's (its pair, 16 more if it's shared, and then its volume, done there)
	JACK, ///< A track's or a kit's: where it comes out there (Jack). It counts as soon as it's there, whatever the time
	FX,   ///< A track's, a row's or a kit's: which of its effect chains, a word of it (FxWord), and what that is now
	ALIGN = 32 ///< (a JACK to it, of no track: alignBy())
};
constexpr uint8_t kTimeAhead = 0x40; ///< In a TIME's first byte: what follows was sent before its time

// The FM-1's kits: up to 32 drum voice rows (share_setup.h canPlayRow()) of up to ten kits, each played and mixed there
// with its level, pan and reverb send. A kit comes back as a stereo mix, added to it before its own effects, and the
// reverb sends of all as one. Kits with no effects of their own can come back as one mix too, which goes straight into
// the song. Their other rows play here, like everything the Deluge plays: never late for the FM-1
constexpr int32_t kKits = 10;
static_assert(kPlaces == kSatelliteSlots + kKitRows);
constexpr uint8_t kKitsRows = 64; ///< Plus a kit's number, for a row's: all of that kit's
/// Frames from an event to its sound coming back. The FM-1 marks the frame a MARK plays at, so this is measured, twice
/// a second. Until then: its margin (BRIBE_MARGIN), its half made ahead, and the stream (its ring and ours)
constexpr int32_t kAlignGuess = 296;
constexpr uint32_t kMarkPeriod = kSampleRate / 2;
/// The FM-1's margin and the ring here can both be at their most (about 1900). Past this a mark was held up
constexpr int32_t kAlignMost = 2000;
int32_t alignMeasured = 0;
uint32_t markSentAt = 0;
bool markOut = false;
int32_t alignBy() {
	return (alignMeasured != 0) ? alignMeasured : kAlignGuess + static_cast<int32_t>(bribeSatTargetFill());
}

/// What the other machine has been sent of a sound's knobs
struct Values {
	bool isRow; ///< A row of the FM-1's kit, not a slot
	uint8_t rowIndex;
	uint32_t slowSentAt;
	bool resend;  ///< Every knob, as the computer's just loaded the preset
	bool filling; ///< The FM-1 hasn't been sent every knob yet, so it can't play
	std::array<int32_t, params::kNumParams> patched;
	std::array<int32_t, params::UNPATCHED_SOUND_MAX_NUM> unpatched;
	std::array<int32_t, kMaxNumPatchCables> cables;
	std::array<int32_t, kNumExpressionDimensions + 2 + 3> expression; ///< Then the two bend ranges, and sentSources()
	std::array<uint32_t, 2> lfoPhase;
	uint64_t tempo;
	/// Where the song will be when what's sent now sounds, in the row or clip, for the knobs' automation
	int32_t aheadPos, aheadLength; ///< (length 0: as it is now)
	uint32_t holdUntil;            ///< Its next clip's knobs are there already: till then this one's don't count. 0 no
	uint8_t chain;                 ///< Its effects there: which of chains, plus one. 0 none
	uint8_t own;  ///< The stages of a track's or a kit's that are done there, in what's coming in now (a row's all are)
	uint8_t want; ///< The ones that should be
	uint32_t wantSince;
};

/// One of the FM-1's effect chains: what it has been sent of its words
struct Chain {
	bool taken;
	bool synced;    ///< It has them all, as they were when last looked at
	bool level;     ///< The words for the volumes too
	uint8_t memory; ///< A kit's saturation and filters: which of its few memories for them (kNoMemory)
	uint32_t at;    ///< Since when it's been taken, or free
	FxWords sent;
	CrushMemo memo;
};
constexpr uint8_t kNoMemory = 255;
constexpr uint32_t kChainRests = kSampleRate / 10;    ///< Before it's another's: the last one's tails may still use it
constexpr uint32_t kChainSettles = kSampleRate / 100; ///< From its words to the first stage that's its
constexpr uint32_t kSwapWaits = kSampleRate * 3 / 2;  ///< For a quiet moment, at most
constexpr uint32_t kSwapBackWaits = kSampleRate / 4;  ///< ... and for going back, as the FM-1's full
constexpr uint32_t kSwapAgain = kSampleRate / 7;      ///< Its mark should be back long before
constexpr uint32_t kChainIdle = kSampleRate;          ///< With nothing on, it's still the same one's for this long
/// Stages change hands one track at a time: the FM-1 marks the first frame that they're (not) done in
struct Swap {
	Values* whose; ///< Null: none is
	uint8_t to;
	bool marked; ///< It's on its way in
	bool here;   ///< It's in this render, at this frame
	int32_t at;
	uint32_t sentAt;
	uint32_t channels; ///< Its own: a bit each
};

/// A note sent before its time, until the sequencer gets to it
struct Early {
	uint8_t event;  ///< NOTE_ON, NOTE_OFF or CHOKE
	uint8_t target; ///< The slot, or kEarlyRow + the kit's row
	uint8_t note;
	bool tails;
	uint32_t due;
};
constexpr uint8_t kEarlyRow = kSatelliteSlots;
constexpr int32_t kMostEarly = 256;
constexpr int32_t kEarlySlack = 256;   ///< A note due this much later is another one
constexpr int32_t kEarlyOverdue = 128; ///< Past due by this, the sequencer isn't going to play it

/// Output::satelliteOut: a track on the FM-1's own output. It's in the stream as ever, from where the FM-1 plays it
/// too, as late as we do (its bribe_voice.cpp Jack), and we leave it out of our mix
struct Jack {
	bool told;                    ///< It's been sent where this track goes, since the track came to its place
	bool away;                    ///< Our last render left it out
	uint8_t route, hpf;           ///< As sent
	std::array<int32_t, 2> level; ///< As sent, and then as our last render had it. 1 is 2^17
	std::array<int32_t, 2> levelNow;
	uint8_t hpfNow;
	uint32_t sentAt;
};
constexpr uint32_t kJackAgain = kSampleRate / 2; ///< In case one was lost

struct Slot : Values {
	SoundInstrument* owner;
	uint32_t hash;
	uint32_t lastNoteAt;
	uint32_t heardAt;
	uint32_t valuesSentAt;
	uint8_t looks;                            ///< Counts the times it could have been looked over
	ParamManagerForTimeline const* lastKnobs; ///< Whose values it was last sent: its clip's
	uint32_t textSentAt;
	std::array<uint32_t, 4> held;
	uint8_t generation; ///< Of the preset the computer should have, 1 to 127
	uint8_t loaded;     ///< The one it has. 0 none of this sound's
	bool wantsText;
	bool played;
	bool heard;
	uint8_t place; ///< Its channels (kOneChannel)
	bool acid;     ///< It came in as a 303
	Jack jack;
	int32_t reverbAdjust; ///< The song's, from its last render
	bool jackWas, jackIs; ///< In this render, whether our mix is without it, at its start and its end (partBegins())
	uint32_t duckedAt;    ///< When its sidechain last did anything
	int32_t setupLength;
	std::array<uint8_t, kSetupMost> setup; ///< What the FM-1 has
};

struct Row : Values {
	SoundDrum* sound;                ///< Null: a free row
	ParamManagerForTimeline* params; ///< The knobs its render last had, for the kit's render after it
	std::array<int32_t, 3> levels;   ///< Its last post-FX volume, post-reverb-send volume and reverb send
	std::array<uint32_t, 4> held;
	uint32_t setupCount; ///< rowSetups when its settings were last sent
	bool live;           ///< The FM-1 has it: its notes go there
	bool lfo;            ///< One of our LFOs is patched (as of its last render)
	uint8_t kit;         ///< Whose it is
	int32_t setupLength;
	std::array<uint8_t, kSetupMost> setup;
};

struct KitLink {
	Kit* owner;
	uint32_t lastNoteAt;
	bool played;
	uint8_t next;         ///< The row whose knobs go first next time
	bool due;             ///< This render sends its rows' knobs
	uint8_t looks;        ///< Counts those renders
	Clip const* clip;     ///< The one playing at the last of them
	uint32_t sentAt;      ///< When they last went
	int32_t reverbAdjust; ///< The kit's, from its last render
	Values all;           ///< Events for every row
	uint8_t pair;         ///< Its channels, or the shared ones
	bool together;        ///< Those are shared: its volume's done there, and addTogether() has its sound
	bool plain;           ///< It has no effects of its own, so it could be
	int32_t volume;       ///< The one that was last sent, if together
	uint32_t placedAt;    ///< When that was
	uint8_t leftPair;     ///< Its own pair till just now: what's still on its way here
	uint32_t leftUntil;
	Jack jack;
	/// Its post-FX volume with its filters' gain, its post-reverb-send volume, its reverb send and its pan, last render
	std::array<int32_t, 4> levels;
	bool jackWas, jackIs;
	bool ours; ///< In this render, some of its rows are played here
};

PLACE_SDRAM_BSS Slot slots[kSatelliteSlots]; ///< The computer has the first kNumSlots
PLACE_SDRAM_BSS KitLink kits[kKits];
uint8_t togetherPair = kNoPair; ///< The channels of the kits that share, for as long as there's sound on its way
uint32_t togetherUntil = 0;
/// Channels someone's just left. What's still on its way in them is no sound of the next one's
constexpr uint32_t kClears = 2300; ///< Longer than anything takes to come back (kAlignMost)
uint32_t clearing = 0;             ///< A bit each
std::array<uint32_t, 2 * kPairs> clearAt{};
int32_t rowLimit = kOwnRows;                         ///< The rows that leave the synths their oscillators
PLACE_SDRAM_BSS Row rows[kKitRows];                  ///< Any kit's: first come, first served
uint32_t rowSetups = 0;                              ///< Rows' settings sent, ever
uint32_t rowSetupsHeard = 0;                         ///< Of those, as many as the FM-1's said it has
bool sendAdded = false;                              ///< This render has the kits' reverb send already
PLACE_SDRAM_BSS std::array<Early, kMostEarly> early; ///< In the order they were sent
PLACE_SDRAM_BSS std::array<Chain, kChains> chains;
Swap swap{};
/// What's left between the sound before the last of those and after it, on its way to nothing (FxPart::join())
constexpr int32_t kSlide = 256;
struct Slide {
	Values const* whose;
	std::array<StereoSample, 2> last; ///< What its last render ended with
	float l, r;
	int32_t left; ///< Frames
};
PLACE_SDRAM_BSS Slide slide;
/// Those whose effects are done here for now, as the FM-1 was full
struct Held {
	void const* who;
	uint32_t until;
};
std::array<Held, 12> heldBack{};
uint8_t coreLoad = 0;   ///< The FM-1's, %
bool palmThere = false; ///< Its tracks have PALM: an FM-1 from before beta 1.81.6 hasn't
int32_t numEarly = 0;
int64_t aheadTick = 0; ///< The last one looked at
bool aheadRunning = false;
std::array<uint8_t, kSatelliteSlots + kKits> aheadQuiet; ///< Per slot, then per kit: ticks until its next note
bool stamped = false;                                    ///< What's pushed now is for stampAt, not now
uint32_t stampAt = 0;
bool wasEarly = false; ///< Whether the last note on had been sent already: its sound is here now
/// Sidechain hits from notes sent to it, until their sound comes back
struct SideChainHit {
	uint32_t at;
	int32_t level;
};
std::array<SideChainHit, 16> sideChainHits{};
bool sideChainsWait = false;         ///< There may be some
PLACE_SDRAM_BSS uint8_t queue[1000]; ///< Events on their way
PLACE_SDRAM_BSS uint8_t message[1100];
int32_t textLength = 0, textSent = 0;
uint32_t chunkSentAt = 0;
int32_t valuesLeft = 0; ///< That syncValues() may still send this time
uint32_t listHash = 0;
int32_t textSlot = -1;
int32_t queued = 0;
uint32_t queueTime = 0;
uint32_t queueStamp = 0; ///< The time the queue's last events are for

MIDICable* cable = nullptr;
uint32_t pingAt = 0;
bool pinged = false;
bool satellite = false; ///< The other machine is an FM-1 that we're the host of
bool noPlace = false;   ///< A SATELLITE track is playing here, as the FM-1 has no place left
uint32_t noPlaceSince = 0;
bool saidNoPlace = false;
uint8_t cutNotes = 0,
        cutNotesSeen = 0; ///< The FM-1's count of notes it let go early to keep up (0 to 127, round again)
bool cutNotesKnown = false;
uint32_t cutNotesFrom = 0, cutNotesAt = 0;
bool saidCutNotes = false;
bool otherVersion = false, saidOtherVersion = false; ///< The FM-1's firmware isn't one for this one
// The FM-1's GLO screen: our OLED picture. A 7SEG Deluge draws one for it, as for Glass's OLED view, and its own
// display carries on. It goes over in pieces of one USB transfer, each only once nothing else is waiting: a note never
// has more than one in front of it
constexpr int32_t kMirrorSize = OLED_MAIN_WIDTH_PIXELS * OLED_MAIN_HEIGHT_PIXELS / 8;
constexpr int32_t kMirrorBlock = 8;   ///< Bytes. A piece begins at one, and has as many as fit
constexpr int32_t kMirrorBlocks = 16; ///< In a piece, at most (working out how many fit takes time)
constexpr int32_t kMirrorPacked = MIDI_SEND_BUFFER_LEN_INNER_SATELLITE * 3 - 10;
constexpr uint32_t kMirrorPeriod = kSampleRate / 500;
constexpr uint32_t kMirrorLook = kSampleRate / 100;  ///< When nothing had changed
constexpr uint32_t kMirrorAgain = kSampleRate / 10;  ///< Then a piece goes again this often, in case one was lost
constexpr uint32_t kMirrorWaits = kSampleRate / 100; ///< Behind moving knobs, at most: then behind only a few of them
PLACE_SDRAM_BSS uint8_t mirrorSent[kMirrorSize];
bool mirrorWanted = false, mirrorOn = false;
uint32_t mirrorAt = 0, mirrorLookAt = 0;
int32_t mirrorNext = 0; ///< The block after the last piece
// The FM-1's SEL screen: the SATELLITE tracks, a line each, those it plays first. Each message is short enough for one
// USB transfer, and like the picture's goes once nothing else is waiting
constexpr int32_t kMostLines = 12, kLineName = 24;
/// What a line says of its track: what the FM-1 plays it as, or why it doesn't
enum LineKind : uint8_t { LINE_POLY, LINE_MONO, LINE_303, LINE_KIT, LINE_NO_ROOM, LINE_CANT_PLAY };
struct Line {
	uint8_t kind; ///< LineKind, and 8 x Output::satelliteOut
	uint8_t rows; ///< Those of a kit that it plays
	uint8_t at;   ///< Its slot, or its kit's number
	std::array<uint8_t, kLineName> name;
	bool operator==(Line const&) const = default;
};
constexpr uint8_t kLights = 127; ///< In place of a line's number: which are sounding, 7 to a byte
constexpr uint32_t kLinesLook = kSampleRate / 10, kLineAgain = kSampleRate / 4, kLinePeriod = kSampleRate / 250;
constexpr uint32_t kLightStays = kSampleRate / 12;
PLACE_SDRAM_BSS std::array<Line, kMostLines> lines, linesSent;
bool linesWanted = false, linesOn = false;
uint8_t numLines = 0, numLinesSent = 0, nextLine = 0;
uint16_t lightsSent = 0;
uint32_t linesAt = 0, lineSentAt = 0;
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
	return satellite ? kSatelliteSlots : std::min<int32_t>(deluge::usb_audio::numInputs(), kNumSlots);
}

/// The link as it was when last looked at: every sound asks several times a render
bool linkUp = false;
std::array<bool, kKits> kitHeardNow{}; ///< (and a kit of its is sounding)

/// Looks at the link: before each render, and whenever the main loop may have changed something about it
void lookAtLink() {
	linkUp = pinged && now() - pingAt < kLinkTimeout && !stemExport.processStarted
	         && (satellite ? (bribeSatLinked() != 0 && satelliteEpoch == static_cast<uint8_t>(bribeSatEpoch()))
	                       : deluge::usb_audio::receivingFromHost());
	for (int32_t k = 0; k < kKits; k++) {
		const auto sounding = [](uint8_t pair) {
			return pair != kNoPair && (bribeSatPartSounding(2 * pair) | bribeSatPartSounding(2 * pair + 1)) != 0;
		};
		KitLink const& kit = kits[k];
		kitHeardNow[k] = linkUp && satellite && kit.owner != nullptr && (sounding(kit.pair) || sounding(kit.leftPair));
	}
	if (!linkUp) {
		steady.fill(false);
	}
}

[[gnu::always_inline]] inline bool linked() {
	return linkUp && !stemExport.processStarted; // (its renders are offline, and don't look at the link)
}

/// Sound::sharePlace: a slot's number plus one, or a kit row's plus this
constexpr uint8_t kFirstRowPlace = 1 + kSatelliteSlots;
static_assert(steady.size() == kSatelliteSlots + kKitRows);

/// Whether a track with nothing moving can be passed over this time. They take turns
[[gnu::always_inline]] inline bool mayPass(uint32_t place, uint32_t looks) {
	return steady[place] && (looks ^ place) % kFullLook != 0;
}
PLACE_SDRAM_TEXT void lookAtRows() {
	std::fill(steady.begin() + kSatelliteSlots, steady.end(), false);
}

[[gnu::always_inline]] inline Slot* slotOf(Sound const* sound) {
	const uint32_t s = sound->sharePlace - 1u;
	return (s < static_cast<uint32_t>(kSatelliteSlots)) ? &slots[s] : nullptr;
}

/// Whether to look for moved knobs now. Any that aren't sent yet go with the value they have next time
bool timeForValues(Slot& slot) {
	if (!satellite) {
		return true;
	}
	if (now() - slot.valuesSentAt < kSatelliteValuePeriod || cable == nullptr
	    || static_cast<int32_t>(cable->sendBufferSpace()) < MIDI_SEND_BUFFER_LEN_RING * 3 - kSatelliteBacklog) {
		return false;
	}
	slot.valuesSentAt = now();
	return true;
}

[[gnu::always_inline]] inline bool isActive(Slot const& slot) {
	return slot.owner != nullptr && slot.loaded != 0 && !slot.filling && linked();
}

bool anyHeld(Slot const& slot) {
	return (slot.held[0] | slot.held[1] | slot.held[2] | slot.held[3]) != 0;
}

/// Whether the other machine has PALM, if the sound wants it. (The computer's voices haven't)
bool palmPlayable(Sound const& sound) {
	return !sound.palmInUse() || (satellite && palmThere);
}

/// The files a sound plays are on our card, so it has to play them
PLACE_SDRAM_TEXT bool shareable(Sound const& sound) {
	if (!palmPlayable(sound)) {
		return false;
	}
	if (sound.synthMode == SynthMode::TB303) {
		return satellite || !sound.tb303V2; // (the computer has the first 303 only)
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

/// couldPlay(), further on
bool satelliteCould(Output& output);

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

/// Sends the next piece of the picture that's changed. (Inlined, it'd be in the fast RAM with the task that calls this)
[[gnu::noinline]] PLACE_SDRAM_TEXT void mirror() {
	if (!mirrorWanted || !linkUp) {
		mirrorOn = false;
		return;
	}
	const uint32_t time = now();
	if (static_cast<int32_t>(time - mirrorLookAt) < 0) {
		return;
	}
	hid::display::shadow_oled::keepAlive();
	if (hid::display::OLED::oledCurrentImage == nullptr) {
		return;
	}
	uint8_t* image = hid::display::OLED::oledCurrentImage[0];
	if (!mirrorOn) {
		mirrorOn = true;
		mirrorNext = 0;
		for (int32_t i = 0; i < kMirrorSize; i++) {
			mirrorSent[i] = ~image[i]; // (all of it)
		}
		mirrorAt = time;
		mirrorLookAt = time + kSampleRate / 20; // The picture there may be from the last time, until it's drawn
		return;
	}
	const int32_t waiting = MIDI_SEND_BUFFER_LEN_RING * 3 - static_cast<int32_t>(cable->sendBufferSpace());
	if (waiting > ((time - mirrorAt >= kMirrorWaits) ? kSatelliteBacklog : 0)) {
		return;
	}
	constexpr int32_t kAll = kMirrorSize / kMirrorBlock;
	int32_t from = mirrorNext, looked = 0;
	while (looked < kAll && memcmp(&image[from * kMirrorBlock], &mirrorSent[from * kMirrorBlock], kMirrorBlock) == 0) {
		from = (from + 1) % kAll;
		looked++;
	}
	if (looked == kAll && time - mirrorAt < kMirrorAgain) {
		mirrorLookAt = time + kMirrorLook;
		return;
	}
	uint8_t body[1 + kMirrorPacked];
	uint8_t* start = &image[from * kMirrorBlock];
	int32_t blocks = 1;
	while (blocks < kMirrorBlocks && from + blocks < kAll
	       && pack_8to7_rle(&body[1], kMirrorPacked, start, (blocks + 1) * kMirrorBlock) > 0) {
		blocks++;
	}
	body[0] = from;
	const int32_t packed = pack_8to7_rle(&body[1], kMirrorPacked, start, blocks * kMirrorBlock);
	if (packed > 0 && send(MIRROR, body, 1 + packed)) {
		memcpy(&mirrorSent[from * kMirrorBlock], start, blocks * kMirrorBlock);
		mirrorNext = (from + blocks) % kAll;
		mirrorAt = time;
	}
	mirrorLookAt = time + kMirrorPeriod;
}

/// Queues an event. room: how much of the queue to leave. False if there isn't that
/// The lines as they are now
PLACE_SDRAM_TEXT void lookAtLines() {
	numLines = 0;
	std::array<Output*, kMostLines> left{};
	int32_t numLeft = 0;
	const auto add = [](Output const& output, uint8_t kind, uint8_t rowsThere, uint8_t at) {
		if (numLines == kMostLines) {
			return;
		}
		Line& line = lines[numLines++];
		line = {kind, rowsThere, at, {}};
		char const* from = output.name.get();
		for (int32_t i = 0; i < kLineName && from[i] != 0; i++) {
			const auto c = static_cast<uint8_t>(from[i]);
			line.name[i] = (c < 0x20 || c > 0x7E) ? '?' : c;
		}
	};
	for (Output* output = currentSong->firstOutput; output != nullptr; output = output->next) {
		if (!output->satellite) {
			continue;
		}
		uint8_t kind = LINE_NO_ROOM, rowsThere = 0, at = 0;
		for (int32_t s = 0; s < kSatelliteSlots; s++) {
			if (slots[s].owner == output) {
				const PolyphonyMode poly = slots[s].owner->polyphonic;
				kind = slots[s].acid                                                    ? LINE_303
				       : (poly == PolyphonyMode::MONO || poly == PolyphonyMode::LEGATO) ? LINE_MONO
				                                                                        : LINE_POLY;
				at = s;
			}
		}
		for (int32_t k = 0; k < kKits; k++) {
			if (kits[k].owner == output) {
				kind = LINE_KIT;
				at = k;
				rowsThere =
				    std::ranges::count_if(rows, [k](Row const& row) { return row.sound != nullptr && row.kit == k; });
			}
		}
		if (kind != LINE_NO_ROOM) {
			add(*output, kind | (output->satelliteOut << 3), rowsThere, at);
		}
		else if (numLeft < kMostLines) {
			left[numLeft++] = output;
		}
	}
	for (int32_t i = 0; i < numLeft && numLines < kMostLines; i++) {
		add(*left[i], satelliteCould(*left[i]) ? LINE_NO_ROOM : LINE_CANT_PLAY, 0, 0);
	}
}

/// Sends the lights if they've changed, else the next line that has
[[gnu::noinline]] PLACE_SDRAM_TEXT void sendLines() {
	if (!linesWanted || !linkUp) {
		linesOn = false;
		return;
	}
	const uint32_t time = now();
	if (linesOn && time - lineSentAt < kLinePeriod) {
		return;
	}
	const int32_t waiting = MIDI_SEND_BUFFER_LEN_RING * 3 - static_cast<int32_t>(cable->sendBufferSpace());
	if (waiting > ((time - lineSentAt >= kMirrorWaits) ? kSatelliteBacklog : 0)) {
		return;
	}
	const bool fresh = !linesOn;
	if (fresh || time - linesAt >= kLinesLook) {
		linesOn = true;
		linesAt = time;
		lookAtLines();
	}
	uint16_t lights = 0;
	for (int32_t i = 0; i < numLines; i++) {
		const uint8_t kind = lines[i].kind & 7, at = lines[i].at;
		bool on = false;
		if (kind < LINE_KIT) {
			on = anyHeld(slots[at]) || (slots[at].played && time - slots[at].lastNoteAt < kLightStays);
		}
		else if (kind < LINE_NO_ROOM) {
			KitLink const& kit = kits[at];
			on = kit.played && time - kit.lastNoteAt < kLightStays;
		}
		lights |= on ? 1 << i : 0;
	}
	if (fresh || lights != lightsSent) {
		const std::array<uint8_t, 3> body{kLights, static_cast<uint8_t>(lights & 127),
		                                  static_cast<uint8_t>(lights >> 7)};
		if (send(NAMES, body.data(), body.size())) {
			lightsSent = lights;
			lineSentAt = time;
		}
		if (fresh) {
			numLinesSent = 255; // (all of them)
			nextLine = 0;
		}
		return;
	}
	if (numLinesSent != numLines) {
		linesSent.fill({255, 0, 0, {}});
		numLinesSent = numLines;
		nextLine = 0;
	}
	const int32_t count = std::max<int32_t>(numLines, 1); // (none is a message too)
	int32_t line = nextLine % count, looked = 0;
	while (looked < numLines && lines[line] == linesSent[line]) {
		line = (line + 1) % count;
		looked++;
	}
	if (looked == numLines && time - lineSentAt < kLineAgain) {
		return;
	}
	std::array<uint8_t, 4 + kLineName> body{static_cast<uint8_t>(line), numLines, 0, 0};
	int32_t length = 4;
	if (numLines != 0) {
		body[2] = lines[line].kind;
		body[3] = lines[line].rows;
		for (; length < static_cast<int32_t>(body.size()) && lines[line].name[length - 4] != 0; length++) {
			body[length] = lines[line].name[length - 4];
		}
	}
	if (send(NAMES, body.data(), length)) {
		linesSent[line] = lines[line];
		nextLine = line + 1;
		lineSentAt = time;
	}
}

PLACE_SDRAM_TEXT bool push(Values const& to, Event event, uint8_t const* body, int32_t length, int32_t room = 0) {
	if (queued + length + 14 + room > static_cast<int32_t>(sizeof(queue))) {
		return false;
	}
	if (queued == 0 || queueTime != now()) {
		queueTime = now();
		queue[queued++] = TIME;
		put32(&queue[queued], queueTime);
		queued += 5;
		queueStamp = queueTime;
	}
	const uint32_t at = stamped ? stampAt : now();
	if (queueStamp != at) { // (after one of now's own, which the FM-1 sets its clock by)
		queue[queued++] = TIME;
		put32(&queue[queued], at);
		queue[queued] |= (at != queueTime) ? kTimeAhead : 0;
		queued += 5;
		queueStamp = at;
	}
	if (event == MARK) { // (nobody's)
		queue[queued++] = event;
	}
	else if (event == ALIGN) {
		queue[queued++] = JACK | kOfTrack;
		queue[queued++] = 127;
	}
	else if (to.isRow) {
		queue[queued++] = event | kOfRow;
		queue[queued++] = to.rowIndex;
	}
	else {
		const int32_t s = static_cast<Slot const*>(&to) - slots;
		if (satellite) {
			queue[queued++] = event | kOfTrack;
			queue[queued++] = s;
		}
		else {
			queue[queued++] = event | (s << 4);
		}
	}
	memcpy(&queue[queued], body, length);
	queued += length;
	return true;
}

/// Sends a value if it's changed
PLACE_SDRAM_TEXT void pushValue(Values& slot, Event event, int32_t id, int32_t value, int32_t& sent) {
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

/// Whether any knob its voices use may have moved since it was sent: most of the time none has, and this is all it
/// takes
bool anyMoved(Values const& slot, Sound const& sound, PatchedParamSet& patched) {
	if (slot.resend || (sound.paramLPF.p != PARAM_LPF_OFF && sound.paramLPF.p < params::FIRST_GLOBAL)) {
		return true; // (a knob being turned glides)
	}
	int32_t moved = 0;
	if (slot.aheadLength == 0) {
		for (int32_t p = 0; p < params::FIRST_GLOBAL; p++) {
			moved |= patched.params[p].getCurrentValue() ^ slot.patched[p];
		}
		return moved != 0;
	}
	for (int32_t p = 0; p < params::FIRST_GLOBAL; p++) { // (an automated one's is where the song will be)
		moved |= (patched.params[p].getCurrentValue() ^ slot.patched[p]) | patched.params[p].isAutomated();
	}
	return moved != 0;
}

/// Whether its next clip's knobs are there already, so that the ones it has now don't count
bool holding(Values const& slot) {
	return slot.holdUntil != 0 && !stamped && static_cast<int32_t>(slot.holdUntil - now()) > 0;
}

[[gnu::always_inline]] inline bool& steadyOf(Values const& slot) {
	return steady[slot.isRow ? kSatelliteSlots + slot.rowIndex : static_cast<Slot const*>(&slot) - slots];
}

// --- Effects done there (share_fx.h)
// ---------------------------------------------------------------------------------------------------

PLACE_SDRAM_TEXT bool pushFx(Values const& to, int32_t word, uint32_t value) {
	uint8_t body[7] = {static_cast<uint8_t>(to.chain - 1), static_cast<uint8_t>(word)};
	put32(&body[2], value);
	return push(to, FX, body, sizeof(body), 100);
}

PLACE_SDRAM_TEXT bool anyChain() {
	return std::ranges::any_of(chains,
	                           [](Chain const& chain) { return !chain.taken && now() - chain.at >= kChainRests; });
}
PLACE_SDRAM_TEXT void leaveChain(Values& whose) {
	if (whose.chain != 0) {
		flush();
		pushFx(whose, FX_FLAGS, 0);
		Chain& chain = chains[whose.chain - 1];
		chain = {};
		chain.at = now();
	}
	if (swap.whose == &whose) {
		swap = {};
	}
	whose.chain = whose.own = whose.want = 0;
}

/// The one that's been free longest. False: there's none
PLACE_SDRAM_TEXT bool takeChain(Values& whose, bool kit = false) {
	Chain* found = nullptr;
	for (Chain& chain : chains) {
		const uint32_t rested = now() - chain.at;
		if (!chain.taken && rested >= kChainRests && (found == nullptr || rested > now() - found->at)) {
			found = &chain;
		}
	}
	if (found == nullptr) {
		return false;
	}
	uint8_t memory = kNoMemory;
	for (int32_t m = 0; kit && m < kKitChains && memory == kNoMemory; m++) {
		if (std::ranges::none_of(chains, [m](Chain const& chain) { return chain.taken && chain.memory == m; })) {
			memory = m;
		}
	}
	*found = {.taken = true, .synced = false, .level = false, .memory = memory, .at = now(), .sent = {}, .memo = {}};
	whose.chain = found - chains.data() + 1;
	whose.own = whose.want = 0;
	whose.wantSince = now();
	return true;
}

/// Sends the words that have moved, and only once those are all there its flags, by which it goes
PLACE_SDRAM_TEXT void sendFx(Values& whose, FxWords const& words) {
	Chain& chain = chains[whose.chain - 1];
	chain.synced = false;
	for (int32_t w = 1; w <= static_cast<int32_t>(words.size()); w++) {
		const int32_t word = w % words.size(); // (FX_FLAGS last)
		if (words[word] == chain.sent[word]) {
			continue;
		}
		if (valuesLeft <= 0 || !pushFx(whose, word, words[word])) {
			valuesLeft = 0;
			return; // Next time
		}
		chain.sent[word] = words[word];
		valuesLeft--;
	}
	chain.synced = true;
}

/// A sound's post-FX volume, post-reverb-send volume and reverb send as Sound::render() has them. Looking ahead, an
/// automated one is the one the song will have there: patched as it would be, by the sources as they are now
PLACE_SDRAM_TEXT std::array<int32_t, 3> volumesOf(Values const& of, Sound& sound, ParamManagerForTimeline& knobs,
                                                  int32_t reverbAdjust) {
	std::array<AutoParam*, 3> moving;
	std::array<int32_t, 3> valueNow;
	int32_t numMoving = 0;
	if (of.aheadLength != 0) {
		PatchedParamSet* set = knobs.getPatchedParamSet();
		for (int32_t p :
		     {params::GLOBAL_VOLUME_POST_FX, params::GLOBAL_VOLUME_POST_REVERB_SEND, params::GLOBAL_REVERB_AMOUNT}) {
			if (set->params[p].isAutomated()) {
				moving[numMoving++] = &set->params[p];
			}
		}
	}
	const auto finalNow = sound.paramFinalValues;
	for (int32_t i = 0; i < numMoving; i++) {
		valueNow[i] = moving[i]->currentValue;
		moving[i]->currentValue = ahead::valueAt(*moving[i], of.aheadPos, of.aheadLength);
	}
	if (numMoving != 0) {
		sound.patcher.performInitialPatching(sound, knobs);
	}
	int32_t const* final = &sound.paramFinalValues[0];
	const std::array<int32_t, 3> volumes = {
	    crushedVolume(sound, {&knobs, of.aheadPos, of.aheadLength},
	                  final[params::GLOBAL_VOLUME_POST_FX - params::FIRST_GLOBAL]),
	    final[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL],
	    multiply_32x32_rshift32_rounded(reverbAdjust, final[params::GLOBAL_REVERB_AMOUNT - params::FIRST_GLOBAL]) << 5};
	if (numMoving != 0) {
		sound.paramFinalValues = finalNow;
		for (int32_t i = 0; i < numMoving; i++) {
			moving[i]->currentValue = valueNow[i];
		}
	}
	return volumes;
}

/// Whether our mix is to be without it. An audio track that listens to it needs it here
[[gnu::always_inline]] inline bool leftOut(Jack const& jack, Output& owner) {
	return jack.route != 0 && owner.getOutputRecordingThis() == nullptr;
}

/// The pan of what's levelled there. The Deluge is mono while only its speaker plays, but not the FM-1's jack
int32_t panThere(bool left, int32_t pan) {
	return (AudioEngine::renderInStereo || left) ? pan : 0;
}

/// The words of a track's or a row's
PLACE_SDRAM_TEXT void syncFx(Values& whose, Sound& sound, ParamManagerForTimeline& knobs) {
	Chain& chain = chains[whose.chain - 1];
	FxWords words = chain.sent;
	writeFx(sound, {&knobs, whose.aheadPos, whose.aheadLength}, false, chain.memo, words);
	words[FX_FLAGS] |= static_cast<uint32_t>(sound.brunoHpfNow(&knobs));
	if (!whose.isRow) {
		auto const& slot = static_cast<Slot const&>(whose);
		words[FX_FLAGS] |= sound.hasCeiling() ? FXF_CEILING : 0;
		if (chain.level) {
			const bool left = leftOut(slot.jack, *slot.owner); // (its reverb send too, before it's first heard)
			const auto volumes = volumesOf(whose, sound, knobs, left ? 0 : slot.reverbAdjust);
			const bool one = (slot.place & kOneChannel) != 0; // (or its voices are panned)
			writeFxLevels(volumes[0], volumes[1], volumes[2],
			              one ? panThere(left, knobs.getPatchedParamSet()->getValue(params::LOCAL_PAN) >> 1) : 0, one,
			              words);
		}
	}
	sendFx(whose, words);
}

/// A kit's
PLACE_SDRAM_TEXT void syncKitFx(KitLink& kit) {
	ParamManager* params = kit.owner->getParamManager(currentSong);
	if (kit.all.chain == 0 || params == nullptr || !params->containsAnyMainParamCollections()) {
		return;
	}
	Chain& chain = chains[kit.all.chain - 1];
	const FxKnobs knobs{params, kit.all.aheadPos, kit.all.aheadLength};
	FxWords words = chain.sent;
	writeFx(*kit.owner, knobs, true, chain.memo, words);
	if (chain.memory != kNoMemory) {
		writeKitFx(*kit.owner, knobs, words);
		words[FX_FLAGS] |= static_cast<uint32_t>(chain.memory) << 28;
	}
	else {
		words[FX_FLAGS] |= static_cast<uint32_t>(FilterMode::OFF) << 15 | static_cast<uint32_t>(FilterMode::OFF) << 20;
	}
	if (chain.level) {
		const bool left = !kit.together && leftOut(kit.jack, *kit.owner);
		writeFxLevels(crushedVolume(*kit.owner, knobs, kit.levels[0]), kit.levels[1], left ? 0 : kit.levels[2],
		              panThere(left, kit.levels[3]), false, words);
	}
	sendFx(kit.all, words);
}

/// Whether a knob of its effects there moves by itself
PLACE_SDRAM_TEXT bool fxMoves(ParamManagerForTimeline& knobs) {
	uint32_t const* automated = &knobs.getUnpatchedParamSetSummary()->whichParamsAreAutomated[0];
	uint32_t any = 0;
	for (int32_t p : {params::UNPATCHED_BASS, params::UNPATCHED_TREBLE, params::UNPATCHED_BASS_FREQ,
	                  params::UNPATCHED_TREBLE_FREQ, params::UNPATCHED_SAMPLE_RATE_REDUCTION,
	                  params::UNPATCHED_BITCRUSHING, params::UNPATCHED_COMPRESSOR_THRESHOLD}) {
		any |= automated[p >> 5] >> (p & 31) & 1u;
	}
	return any != 0;
}

/// After syncValues(): whether it all went, and nothing it looks at moves by itself
PLACE_SDRAM_TEXT bool allSent(Values const& slot, Sound const& sound, ParamManagerForTimeline& knobs) {
	if (!satellite || valuesLeft <= 0 || slot.resend || slot.filling || holding(slot)
	    || sound.paramLPF.p != PARAM_LPF_OFF) {
		return false;
	}
	if (const uint32_t sent = sentSources(*knobs.getPatchCableSet())) [[unlikely]] {
		if ((sent & 3) != 0 || sound.sidechain.status != EnvelopeStage::OFF
		    || sound.sidechain.pendingHitStrength != 0) {
			return false; // (a source that moves by itself)
		}
	}
	uint32_t automated = 0;
	for (ParamCollectionSummary const* summary : {knobs.getPatchedParamSetSummary(), knobs.getPatchCableSetSummary()}) {
		for (uint32_t bits : summary->whichParamsAreAutomated) {
			automated |= bits;
		}
	}
	for (int32_t p : {(int32_t)params::UNPATCHED_PORTAMENTO, (int32_t)params::UNPATCHED_SATURATION,
	                  (int32_t)params::UNPATCHED_PALM}) {
		automated |= knobs.getUnpatchedParamSetSummary()->whichParamsAreAutomated[p >> 5] >> (p & 31) & 1u;
	}
	return automated == 0 && (slot.chain == 0 || (chains[slot.chain - 1].synced && !fxMoves(knobs)));
}

/// levels: a kit row's (Row::levels). fresh: a new budget of values
PLACE_SDRAM_TEXT void syncValues(Values& slot, Sound& sound, ParamManagerForTimeline* paramManager,
                                 int32_t const* levels = nullptr, bool fresh = true) {
	if (fresh) {
		valuesLeft = kValuesAtOnce;
	}
	steadyOf(slot) = false; // (whoever looks it over regularly says otherwise after)
	if (holding(slot)) {
		return;
	}
	PatchedParamSet* patched = paramManager->getPatchedParamSet();
	auto patchedValue = [&](int32_t p) {
		return (slot.aheadLength != 0 && patched->params[p].isAutomated())
		           ? ahead::valueAt(patched->params[p], slot.aheadPos, slot.aheadLength)
		           : sound.getSmoothedPatchedParamValue(p, *paramManager);
	};
	auto push1 = [&](Event event, int32_t id, int32_t value, int32_t& sent) {
		if (value != sent || slot.resend) [[unlikely]] {
			pushValue(slot, event, id, value, sent);
		}
	};
	if (anyMoved(slot, sound, *patched)) [[unlikely]] {
		for (int32_t p = 0; p < params::FIRST_GLOBAL; p++) {
			push1(PATCHED, p, patchedValue(p), slot.patched[p]);
		}
	}
	for (int32_t i = 0; levels != nullptr && i < 3; i++) {
		push1(PATCHED, params::FIRST_GLOBAL + i, levels[i], slot.patched[params::FIRST_GLOBAL + i]);
	}
	for (int32_t p : {params::GLOBAL_LFO_FREQ_1, params::GLOBAL_LFO_FREQ_2}) {
		push1(PATCHED, p, patchedValue(p), slot.patched[p]);
	}
	UnpatchedParamSet* unpatched = paramManager->getUnpatchedParamSet();
	for (int32_t p = 0; p < params::UNPATCHED_SOUND_MAX_NUM; p++) {
		if (p == params::UNPATCHED_PALM) {
			if (!satellite || !palmThere || levels != nullptr) {
				continue; // (a shared sound has it off, and a kit's row hasn't got it)
			}
			if (!sound.palmInUse()) {
				push1(UNPATCHED, p, deluge::dsp::PalmDamper::kOpenParam, slot.unpatched[p]);
				continue;
			}
		}
		else if (satellite && p != params::UNPATCHED_PORTAMENTO && p != params::UNPATCHED_SATURATION) {
			continue; // (the FM-1's voices have no use for the others)
		}
		AutoParam& param = unpatched->params[p];
		push1(UNPATCHED, p,
		      (slot.aheadLength != 0 && param.isAutomated()) ? ahead::valueAt(param, slot.aheadPos, slot.aheadLength)
		                                                     : param.getCurrentValue(),
		      slot.unpatched[p]);
	}
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numPatchCables; c++) {
		PatchCable& cable = cables->patchCables[c];
		const int32_t value = (slot.aheadLength != 0 && cable.param.isAutomated())
		                          ? ahead::valueAt(cable.param, slot.aheadPos, slot.aheadLength)
		                          : cable.param.getCurrentValue();
		if (value != slot.cables[c] || slot.resend) [[unlikely]] {
			pushValue(slot, CABLE, PatchCableSet::getParamId(cable.destinationParamDescriptor, cable.from), value,
			          slot.cables[c]);
		}
	}
	for (int32_t i = 0; i < kNumExpressionDimensions; i++) {
		push1(EXPRESSION, i, sound.monophonicExpressionValues[i], slot.expression[i]);
	}
	ExpressionParamSet* expression = paramManager->getExpressionParamSet();
	uint8_t const* bendRanges = (expression != nullptr) ? expression->bendRanges : FlashStorage::defaultBendRange;
	for (int32_t i = 0; i < 2; i++) {
		push1(EXPRESSION, kNumExpressionDimensions + i, bendRanges[i], slot.expression[kNumExpressionDimensions + i]);
	}
	if (const uint32_t sent = satellite ? sentSources(*cables) : 0) [[unlikely]] {
		for (int32_t i = 0; i < 3; i++) {
			if ((sent >> i & 1u) != 0) {
				const int32_t id = kNumExpressionDimensions + 2 + i;
				push1(EXPRESSION, id, sound.globalSourceValues[i], slot.expression[id]);
			}
		}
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
	if (slot.chain != 0) {
		syncFx(slot, sound, *paramManager);
	}
	slot.resend = false;
	if (valuesLeft > 0) {
		slot.filling = false;
	}
}

/// Whether the sequencer's event has been sent already
PLACE_SDRAM_TEXT bool takeEarly(uint8_t target, uint8_t event, int32_t note) {
	for (int32_t i = 0; i < numEarly; i++) {
		Early const& one = early[i];
		if (one.target == target && one.event == event && one.note == note
		    && static_cast<int32_t>(one.due - now()) < kEarlySlack) {
			std::copy(early.begin() + i + 1, early.begin() + numEarly, early.begin() + i);
			numEarly--;
			return true;
		}
	}
	return false;
}
PLACE_SDRAM_TEXT void forgetEarly(uint8_t target) {
	auto end =
	    std::remove_if(early.begin(), early.begin() + numEarly, [&](Early const& one) { return one.target == target; });
	numEarly = end - early.begin();
}

/// After a track or a kit has gone: others may still be there
PLACE_SDRAM_TEXT void countOwned() {
	auto owned = [](auto const& link) { return link.owner != nullptr; };
	anyOwned = std::ranges::any_of(kits, owned) || std::ranges::any_of(slots, owned);
}

/// Nobody's now, but not yet the next one's
PLACE_SDRAM_TEXT void leave(uint32_t channels) {
	clearing |= channels;
	for (uint32_t c = 0; c < clearAt.size(); c++) {
		if ((channels >> c & 1) != 0) {
			clearAt[c] = now() + kClears;
		}
	}
}
[[gnu::always_inline]] inline uint32_t channelsOf(Slot const& slot) {
	return ((slot.place & kOneChannel) ? 1u : 3u) << (slot.place & (kOneChannel - 1));
}

// --- The FM-1's own output
// ---------------------------------------------------------------------------------------------------

/// Sends where a track or kit comes out, and its levels if that's there. soon: a level that's moved, from a render
PLACE_SDRAM_TEXT void sendJack(Values const& to, Jack& jack, uint8_t route) {
	const bool elsewhereNow = !jack.told || route != jack.route;
	if (!elsewhereNow) {
		if (route == 0) {
			return;
		}
		const uint32_t since = now() - jack.sentAt;
		const bool same = jack.level == jack.levelNow && jack.hpf == jack.hpfNow;
		if (since < (same ? kJackAgain : kSatelliteValuePeriod) || cable == nullptr
		    || static_cast<int32_t>(cable->sendBufferSpace()) < MIDI_SEND_BUFFER_LEN_RING * 3 - kSatelliteBacklog) {
			return;
		}
	}
	std::array<uint8_t, 7> body{};
	const auto put = [&body](int32_t at, int32_t value) {
		body[at] = value >> 14 & 127;
		body[at + 1] = value >> 7 & 127;
		body[at + 2] = value & 127;
	};
	if (route != 0 && elsewhereNow) {
		put(1, alignBy());
		push(to, ALIGN, body.data(), body.size());
	}
	body[0] = route | jack.hpfNow << 2;
	put(1, route != 0 ? jack.levelNow[0] : 0);
	put(4, route != 0 ? jack.levelNow[1] : 0);
	if (!push(to, JACK, body.data(), body.size())) {
		return;
	}
	jack.told = true;
	jack.route = route;
	jack.hpf = jack.hpfNow;
	jack.level = jack.levelNow;
	jack.sentAt = now();
}

/// A track gives up its place: the next one there says its own
PLACE_SDRAM_TEXT void leaveJack(Values const& to, Jack& jack) {
	if (jack.route != 0) {
		sendJack(to, jack, 0);
	}
	jack = {};
}

/// The volume a track ends up with here, for a side. pan: its amplitude, of 2^30
int32_t jackLevel(int32_t postFXVolume, int32_t postReverbVolume, int32_t pan) {
	const int32_t volume = multiply_32x32_rshift32(postReverbVolume, postFXVolume) << 5;
	return std::clamp<int32_t>(multiply_32x32_rshift32(volume, pan) >> 8, 0, (1 << 21) - 1);
}

/// Its two levels. mono: it goes to one side only, so its pan is nothing there
PLACE_SDRAM_TEXT void setLevels(Jack& jack, uint8_t route, int32_t postFXVolume, int32_t postReverbVolume,
                                int32_t pan) {
	int32_t l, r;
	if (route != 1 || !shouldDoPanning(pan, &l, &r)) {
		l = r = 1 << 30;
	}
	jack.levelNow = {jackLevel(postFXVolume, postReverbVolume, l), jackLevel(postFXVolume, postReverbVolume, r)};
}

/// How much of the FM-1's sound to add in this render, from and to, when a track moves out or in. 1 is 2^15
struct Fade {
	int32_t at, step;
};
Fade fadeOf(bool was, bool is, int32_t n) {
	return {was ? 0 : 1 << 30, (was == is) ? 0 : ((is ? -1 : 1) << 30) / n};
}
[[gnu::always_inline]] inline int32_t faded(int32_t sample, Fade& fade) {
	const int32_t level = fade.at;
	fade.at += fade.step;
	return multiply_32x32_rshift32(sample, level) << 2;
}

PLACE_SDRAM_TEXT void release(Slot& slot) {
	if (slot.owner == nullptr) {
		return;
	}
	forgetEarly(&slot - slots);
	push(slot, ALL_OFF, nullptr, 0);
	if (satellite) {
		leaveJack(slot, slot.jack);
		leaveChain(slot);
	}
	if (satellite) {
		flush();
		const uint8_t track = &slot - slots;
		send(TRACK, &track, 1);
		leave(channelsOf(slot));
	}
	slot.owner->sharePlace = 0;
	steadyOf(slot) = false;
	slot.owner = nullptr;
	slot.loaded = 0;
	slot.held = {};
	slot.played = slot.heard = false;
	if (textSlot == &slot - slots) {
		textSlot = -1;
	}
	countOwned();
}

PLACE_SDRAM_BSS uint8_t setup[kSetupMost];
PLACE_SDRAM_BSS uint8_t setupMessage[kSetupMost + 3]; ///< It, and whose it is before it

/// A track's knobs. Null if it has none yet, where Output::getParamManager() would freeze
PLACE_SDRAM_TEXT ParamManagerForTimeline* knobsOf(SoundInstrument& sound) {
	if (Clip* clip = sound.getActiveClip()) {
		return &clip->paramManager;
	}
	return static_cast<ParamManagerForTimeline*>(
	    currentSong->getBackedUpParamManagerPreferablyWithClip(static_cast<ModControllableAudio*>(&sound), nullptr));
}

/// The settings the FM-1 plays a sound by, into setup. 0 if it can't. slot: the one it has, or null
PLACE_SDRAM_TEXT int32_t setupFor(SoundInstrument& sound, ParamManagerForTimeline* paramManager, Slot const* slot) {
	if (paramManager == nullptr || !paramManager->containsAnyMainParamCollections()) {
		return 0;
	}
	if (!palmPlayable(sound)) {
		return 0;
	}
	if (sound.synthMode == SynthMode::TB303) {
		return write303Setup(sound, paramManager, 0, setup);
	}
	ArpeggiatorSettings const* arp = sound.getArpSettings();
	const bool any =
	    slot != nullptr && slot->setupLength > kSetupVoiceAt && slot->setup[kSetupVoiceAt] == kSetupAnyVoice;
	return writeSetup(sound, paramManager, arp != nullptr && arp->mode != ArpMode::OFF, 0, setup, any);
}

/// Sends what's in setup, if it isn't what the FM-1 has
PLACE_SDRAM_TEXT void sendSetup(Slot& slot, int32_t length) {
	if ((slot.owner->synthMode == SynthMode::TB303) != slot.acid) {
		return; // It's another kind of track now, so it's about to leave (checkSatellite())
	}
	const bool same = length == slot.setupLength && memcmp(&setup[1], &slot.setup[1], length - 1) == 0;
	const bool lost = slot.loaded == 0 && slot.textSentAt != 0 && now() - slot.textSentAt >= kSampleRate;
	if (same && !lost) {
		return;
	}
	steadyOf(slot) = false;
	flush(); // What was before it stays before it
	setup[0] = (slot.generation % 127) + 1;
	setupMessage[0] = &slot - slots;
	setupMessage[1] = slot.acid ? 1 : 0;
	setupMessage[2] = slot.place;
	memcpy(&setupMessage[3], setup, length);
	if (queued > 0 || !send(TRACK, setupMessage, length + 3)) {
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

/// The FM-1 has more to play than it can, or no place for a track that's SATELLITE. Not again until it's been fine a
/// while
PLACE_SDRAM_TEXT void sayFull() {
	display->displayPopup(display->haveOLED() ? "Satellite full" : "FULL");
}

/// What a track the FM-1 can play needs there
struct Wants {
	uint8_t kitRows; ///< It's a kit, with this many rows it can play
	bool acid;       ///< It's a 303
	bool stereo;     ///< Its voices pan themselves (as a kit's do)
	uint8_t oscs;    ///< That it can count on
	bool plain;      ///< It's a kit with no effects of its own, that can share a pair with others
};
PLACE_SDRAM_TEXT Wants wantsOf(SoundInstrument& sound, ParamManagerForTimeline* knobs) {
	if (sound.synthMode == SynthMode::TB303) {
		return {.kitRows = 0, .acid = true, .stereo = false, .oscs = 0, .plain = false};
	}
	const bool one = sound.polyphonic == PolyphonyMode::MONO || sound.polyphonic == PolyphonyMode::LEGATO;
	int32_t each = std::clamp<int32_t>(sound.numUnison, 1, kSetupUnison);
	if (sound.synthMode == SynthMode::SUBTRACTIVE && sound.sources[0].oscType == OscType::DRUM_SYNTH) {
		using namespace deluge::dsp::drum_synth;
		auto patch = sound.sources[0].drumPatch();
		if (isRings(patch.engine())) { // Its strings lie over so many (ringsOscs() there)
			const auto model = static_cast<rings::Model>(patch.get(Patch::RINGS_MODEL));
			each = (model == rings::Model::MODAL || model == rings::Model::FM)            ? 1
			       : (patch.get(Patch::RINGS_POLY) != 0 && model != rings::Model::STRING) ? 8
			                                                                              : 6;
		}
	}
	return {.kitRows = 0,
	        .acid = false,
	        .stereo = needsStereo(sound, knobs),
	        .oscs = static_cast<uint8_t>(std::min(each * (one ? kMonoOscs : kPolyOscs), kMostOscs)),
	        .plain = false};
}
/// Some tracks and kits: what they need together
struct Load {
	int32_t tracks = 0, kitCount = 0, plainKits = 0, stereo = 0, oscs = 0;
	int32_t rowsTaken = 0;
	bool rowless = false; ///< A kit would have no row left
	void add(Wants const& wants) {
		if (wants.kitRows != 0) {
			kitCount++;
			plainKits += wants.plain ? 1 : 0;
			const int32_t left = rowsBeside(oscs) - rowsTaken;
			rowless = rowless || left <= 0;
			rowsTaken += std::clamp<int32_t>(left, 0, wants.kitRows); // (its others play here)
			return;
		}
		tracks++;
		stereo += wants.stereo ? 1 : 0;
		oscs += wants.oscs;
	}
	[[nodiscard]] int32_t pairs() const {
		return kitCount - plainKits + ((plainKits != 0) ? 1 : 0) + stereo + (tracks - stereo + 1) / 2;
	}
	[[nodiscard]] bool fits() const {
		return tracks <= kSatelliteSlots && kitCount <= kKits && pairs() <= kPairs && oscs <= oscsBeside(rowsTaken)
		       && !rowless;
	}
};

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
			pick->sharePlace = 1 + s;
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

// --- The FM-1's kits
// ---------------------------------------------------------------------------------------------------

[[gnu::always_inline]] inline Row* rowOf(Sound const* sound) {
	return (sound->sharePlace >= kFirstRowPlace) ? &rows[sound->sharePlace - kFirstRowPlace] : nullptr;
}

[[gnu::always_inline]] inline KitLink* linkOf(Kit const* owner) {
	for (KitLink& kit : kits) {
		if (owner == kit.owner) {
			return &kit;
		}
	}
	return nullptr;
}

[[gnu::always_inline]] inline bool rowActive(Row const& row) {
	return row.live && !row.filling && linked(); // (a row that's live has a kit)
}

bool anyHeld(Row const& row) {
	return (row.held[0] | row.held[1] | row.held[2] | row.held[3]) != 0;
}

/// A row's knobs. Null if it has none yet
PLACE_SDRAM_TEXT ParamManagerForTimeline* rowKnobs(Kit& owner, SoundDrum& drum) {
	if (Clip* clip = owner.getActiveClip()) {
		NoteRow* noteRow = static_cast<InstrumentClip*>(clip)->getNoteRowForDrum(&drum);
		return (noteRow != nullptr) ? &noteRow->paramManager : nullptr;
	}
	return static_cast<ParamManagerForTimeline*>(
	    currentSong->getBackedUpParamManagerPreferablyWithClip(static_cast<ModControllableAudio*>(&drum), nullptr));
}

/// Held back since the FM-1 was full
PLACE_SDRAM_TEXT bool isHeldBack(void const* who) {
	return std::ranges::any_of(
	    heldBack, [who](Held const& held) { return held.who == who && static_cast<int32_t>(held.until - now()) > 0; });
}
PLACE_SDRAM_TEXT void holdBack(void const* who) {
	constexpr uint32_t kHold = kSampleRate * 10;
	Held* oldest = std::ranges::min_element(heldBack, {}, [](Held const& held) {
		return static_cast<int32_t>(held.until - now()); // (long past, or never)
	});
	*oldest = {who, now() + kHold};
}

/// Which stages the FM-1 may do of a track's or a kit's, and which of those have anything to do
struct Stages {
	uint8_t may, useful;
};
/// All up to the last of these. first: the ones a kit has before
PLACE_SDRAM_TEXT uint8_t upTo(uint8_t stages, uint8_t first) {
	return ((stages & FXS_LEVEL) != 0)             ? first | FXS_CRUSH | FXS_EQ | FXS_LEVEL
	       : ((stages & FXS_EQ) != 0)              ? first | FXS_CRUSH | FXS_EQ
	       : ((stages & (FXS_CRUSH | first)) != 0) ? first | FXS_CRUSH
	                                               : 0;
}

/// Whether nothing moves a track's volume but its knob, and it has no delay: those come between the EQ and the
/// compressor, or follow what's played here
PLACE_SDRAM_TEXT bool volumeIsStill(Slot const& slot, ParamManagerForTimeline& knobs) {
	SoundInstrument& sound = *slot.owner;
	if (sound.delay.repeatsUntilAbandon != 0
	    || knobs.getPatchedParamSet()->params[params::GLOBAL_DELAY_FEEDBACK].containsSomething(NEGATIVE_ONE_Q31)) {
		return false;
	}
	PatchCableSet const& cables = *knobs.getPatchCableSet();
	for (int32_t c = 0; c < cables.numUsablePatchCables; c++) {
		PatchCable const& cable = cables.patchCables[c];
		const int32_t to = cable.destinationParamDescriptor.getJustTheParam();
		if (to != params::GLOBAL_VOLUME_POST_FX && to != params::GLOBAL_VOLUME_POST_REVERB_SEND
		    && to != params::GLOBAL_REVERB_AMOUNT && to != params::GLOBAL_DELAY_FEEDBACK) {
			continue;
		}
		if (cable.from != PatchSource::SIDECHAIN || to == params::GLOBAL_DELAY_FEEDBACK
		    || (slot.duckedAt != 0 && now() - slot.duckedAt < kSampleRate * 5)) {
			return false;
		}
	}
	return true;
}

PLACE_SDRAM_TEXT Stages trackStages(Slot const& slot, ParamManagerForTimeline& knobs) {
	SoundInstrument& sound = *slot.owner;
	const bool recorded = sound.getOutputRecordingThis() != nullptr;
	const bool jack = sound.satelliteOut != 0 && slot.jack.route != 0 && !recorded; // (nothing of ours is heard there)
	uint8_t may = FXS_CRUSH;
	if (sound.modFXType_ == ModFXType::NONE || jack) {
		may |= FXS_EQ;
		may |= (jack || volumeIsStill(slot, knobs)) ? FXS_LEVEL : 0;
	}
	return {may, upTo(may & fxParts(sound, knobs, false), 0)};
}

/// Whether all that a kit can sound is played there
PLACE_SDRAM_TEXT bool allThere(KitLink const& kit) {
	for (Drum* drum = kit.owner->firstDrum; drum != nullptr; drum = drum->next) {
		if (drum->type != DrumType::SOUND) {
			continue;
		}
		auto* sound = static_cast<SoundDrum*>(drum);
		if (Row const* row = rowOf(sound); row != nullptr && row->live) {
			if (!sound->voices().empty()) {
				return false; // (some of it's still here)
			}
			continue;
		}
		ParamManagerForTimeline* knobs = rowKnobs(*kit.owner, *sound);
		if (knobs != nullptr && knobs->containsAnyMainParamCollections()
		    && (sound->isSourceActiveEver(0, knobs) || sound->isSourceActiveEver(1, knobs))) {
			return false;
		}
	}
	return true;
}

PLACE_SDRAM_TEXT Stages kitStages(KitLink const& kit) {
	Kit& owner = *kit.owner;
	ParamManager* knobs = owner.getParamManager(currentSong);
	if (kit.together || kit.pair == kNoPair || knobs == nullptr || !knobs->containsAnyMainParamCollections()
	    || !allThere(kit)) {
		return {0, 0};
	}
	const uint8_t parts = fxParts(owner, *knobs, true);
	constexpr uint8_t kFront = FXS_DRIVE | FXS_FILTERS;
	const bool front = kit.all.chain == 0 || chains[kit.all.chain - 1].memory != kNoMemory;
	if (!front && (parts & kFront) != 0) {
		return {0, 0}; // (they come first)
	}
	auto& set = knobs->getUnpatchedParamSet()->params;
	const bool recorded = owner.getOutputRecordingThis() != nullptr;
	const bool jack = owner.satelliteOut != 0 && kit.jack.route != 0 && !recorded;
	uint8_t may = FXS_CRUSH | (front ? kFront : 0);
	if (jack || owner.noModFX(*knobs)) {
		may |= FXS_EQ;
		if (jack
		    || (!recorded && owner.delay.repeatsUntilAbandon == 0
		        && !set[params::UNPATCHED_DELAY_AMOUNT].containsSomething(NEGATIVE_ONE_Q31)
		        && !set[params::UNPATCHED_SIDECHAIN_VOLUME].containsSomething(NEGATIVE_ONE_Q31))) {
			may |= FXS_LEVEL;
		}
	}
	return {may, upTo(may & parts, front ? kFront : 0)};
}

/// Asks for the frame its stages change hands at
PLACE_SDRAM_TEXT void sendSwap(Values& whose, uint8_t to, uint32_t channels) {
	if (pushFx(whose, FX_OWN, to)) {
		flush();
		chains[whose.chain - 1].sent[FX_OWN] = to;
		swap = {
		    .whose = &whose, .to = to, .marked = false, .here = false, .at = 0, .sentAt = now(), .channels = channels};
	}
}

/// Main loop: a track or a kit gets its effects done there, or back here
PLACE_SDRAM_TEXT void tendFx(Values& whose, ModControllableAudio& of, Stages stages, uint32_t channels, bool sounds,
                             bool kit) {
	if (whose.chain == 0) {
		// (one that's been given back waits a while, and so do all while it's near full)
		if (stages.useful != 0 && !isHeldBack(&of) && coreLoad < 65) {
			takeChain(whose, kit);
		}
		return;
	}
	Chain& chain = chains[whose.chain - 1];
	const bool held = isHeldBack(&of);
	if (held) {
		stages.useful = 0;
	}
	// It keeps what it has for as long as that's right and of use
	const bool right = (whose.own & ~stages.may) == 0;
	if (stages.useful != 0) {
		chain.at = now(); // (since when it's of no use)
	}
	const bool idle = now() - chain.at >= kChainIdle;
	const uint8_t to =
	    (right && !held && !idle && whose.own != 0 && (stages.useful & ~whose.own) == 0) ? whose.own : stages.useful;
	if (to != whose.want) {
		whose.want = to;
		whose.wantSince = now();
	}
	if (const bool level = ((whose.own | whose.want) & FXS_LEVEL) != 0; level != chain.level) {
		chain.level = level;
		chain.synced = false;
	}
	if (whose.own == whose.want) {
		if (whose.own == 0 && idle) {
			leaveChain(whose);
		}
		return;
	}
	if (swap.whose != nullptr || markOut) {
		return; // (one at a time)
	}
	if (right) {
		if (!chain.synced || now() - whose.wantSince < kChainSettles
		    || (sounds && now() - whose.wantSince < (whose.want != 0 ? kSwapWaits : kSwapBackWaits))) {
			return;
		}
	}
	if ((whose.want & ~whose.own & FXS_LEVEL) != 0) { // Its compressor carries on from where ours is
		std::array<float, 3> at = of.compressor.getState();
		if (deluge::dsp::BrOtt const* ott = of.getBrOtt()) {
			at = ott->getState();
		}
		for (int32_t i = 0; i < 3; i++) {
			if (!pushFx(whose, FX_SEED + i, std::bit_cast<uint32_t>(at[i]))) {
				return;
			}
			chain.sent[FX_SEED + i] = std::bit_cast<uint32_t>(at[i]);
		}
	}
	sendSwap(whose, whose.want, channels);
}

/// Every one of them. (After checkSatellite(), which gives out the places)
PLACE_SDRAM_TEXT void tendAllFx() {
	const auto sounding = [](uint32_t part) { return bribeSatPartSounding(part) != 0; };
	for (Slot& slot : slots) {
		if (slot.owner == nullptr || slot.loaded == 0 || slot.filling
		    || stutterer.isStuttering(static_cast<ModControllableAudio*>(slot.owner))) {
			continue; // (a stutter repeats what it has: that mustn't change)
		}
		ParamManagerForTimeline* knobs = knobsOf(*slot.owner);
		if (knobs == nullptr || !knobs->containsAnyMainParamCollections()) {
			continue;
		}
		const uint32_t part = slot.place & (kOneChannel - 1);
		tendFx(slot, *slot.owner, trackStages(slot, *knobs), channelsOf(slot),
		       sounding(part) || ((slot.place & kOneChannel) == 0 && sounding(part + 1)), false);
		steadyOf(slot) = steadyOf(slot) && (slot.chain == 0 || chains[slot.chain - 1].synced);
	}
	for (KitLink& kit : kits) {
		if (kit.owner != nullptr && !stutterer.isStuttering(static_cast<ModControllableAudio*>(kit.owner))) {
			tendFx(kit.all, *kit.owner, kitStages(kit), (kit.pair < kPairs) ? 3u << (2 * kit.pair) : 0,
			       kitHeardNow[&kit - kits], true);
		}
	}
	// Full: the effects go back before it has to let notes go, one at a time, the dearest first. (Not the ones on its
	// own output, which has them from nowhere else)
	static uint32_t gaveBackAt = 0;
	if (coreLoad < 80 || now() - gaveBackAt < kSampleRate / 2) {
		return;
	}
	Values* most = nullptr;
	void const* whose = nullptr;
	int32_t cost = 0;
	const auto look = [&](Values& one, ModControllableAudio const& of, bool jack, bool two) {
		if (one.own == 0 || one.want == 0 || jack || isHeldBack(&of)) {
			return;
		}
		const uint32_t flags = chains[one.chain - 1].sent[FX_FLAGS];
		int32_t its = ((flags & (FXF_CRUSH | FXF_DECIMATE)) != 0 ? 4 : 0)
		              + ((flags & (FXF_BASS | FXF_TREBLE)) != 0 ? 1 : 0)
		              + ((flags & FXF_COMP) != 0 ? ((flags & FXF_OTT) != 0 ? 10 : 4) : 0) + (two ? 1 : 0);
		if ((one.own & FXS_FILTERS) != 0) { // (its rows are all on one core for them, too)
			its += 10 + ((flags >> 12 & 7) != 0 ? 20 : 0);
		}
		if (its > cost) {
			cost = its, most = &one, whose = &of;
		}
	};
	for (Slot& slot : slots) {
		if (slot.owner != nullptr && slot.chain != 0) {
			look(slot, *slot.owner, slot.jack.route != 0, (slot.place & kOneChannel) == 0);
		}
	}
	for (KitLink& kit : kits) {
		if (kit.owner != nullptr && kit.all.chain != 0) {
			look(kit.all, *kit.owner, kit.jack.route != 0, true);
		}
	}
	if (most == nullptr) { // Then rows that have some, which play here for a while
		for (Row& row : rows) {
			if (row.sound != nullptr && row.chain != 0 && kits[row.kit].jack.route == 0
			    && !isHeldBack(static_cast<ModControllableAudio*>(row.sound))) {
				whose = static_cast<ModControllableAudio*>(row.sound);
				break;
			}
		}
	}
	if (whose != nullptr) {
		holdBack(whose);
		gaveBackAt = now();
	}
}

/// In this render, whose stages of its effects are whose (partBegins())
PLACE_SDRAM_TEXT FxSplit splitOf(Values const& whose) {
	const bool now = swap.here && swap.whose == &whose;
	return {whose.own, now ? swap.to : whose.own, now ? swap.at : 0,
	        swap.whose == &whose || (slide.whose == &whose && slide.left > 0)};
}

/// A row's levels as Sound::render() has them, from the main loop
PLACE_SDRAM_TEXT void levelsOf(Row& row, ParamManagerForTimeline& knobs) {
	row.levels = volumesOf(row, *row.sound, knobs, kits[row.kit].reverbAdjust);
}

/// A row's knobs, with the levels it has, or will have where we're looking
PLACE_SDRAM_TEXT void syncRow(Row& row, ParamManagerForTimeline* knobs, bool fresh = true) {
	if (row.aheadLength != 0) {
		PatchedParamSet* set = knobs->getPatchedParamSet();
		for (int32_t p :
		     {params::GLOBAL_VOLUME_POST_FX, params::GLOBAL_VOLUME_POST_REVERB_SEND, params::GLOBAL_REVERB_AMOUNT}) {
			if (set->params[p].isAutomated()) {
				levelsOf(row, *knobs);
				break;
			}
		}
	}
	syncValues(row, *row.sound, knobs, row.levels.data(), fresh);
}

/// After syncRow(): whether nothing of it moves by itself, so that it needn't be looked at, or render
PLACE_SDRAM_TEXT bool rowStill(Row const& row, ParamManagerForTimeline& knobs) {
	SoundDrum const& sound = *row.sound;
	return rowActive(row) && !row.lfo && sound.sidechain.status == EnvelopeStage::OFF
	       && sound.sidechain.pendingHitStrength == 0 && sound.sourcesChanged == 0 && sound.voices().empty()
	       && allSent(row, sound, knobs);
}

/// A row's settings (in setup), if they aren't what the FM-1 has. length 0: it has no row there any more
PLACE_SDRAM_TEXT bool sendRow(Row& row, int32_t length) {
	if (length > 0 && length == row.setupLength && memcmp(&setup[1], &row.setup[1], length - 1) == 0) {
		return true;
	}
	steadyOf(row) = false;
	flush(); // What was before it stays before it
	setupMessage[0] = row.rowIndex;
	setupMessage[1] = row.kit;
	setup[0] = (rowSetups % 127) + 1;
	memcpy(&setupMessage[2], setup, length);
	if (queued > 0 || !send(ROW, setupMessage, (length > 0) ? length + 2 : 1)) {
		return false; // No room: next time
	}
	if (length == 0) {
		row.setupLength = 0; // (nothing for it to answer: the count is of settings)
		return true;
	}
	rowSetups++;
	row.setupCount = rowSetups;
	memcpy(row.setup.data(), setup, length);
	row.setupLength = length;
	for (int32_t& cable : row.cables) {
		cable ^= 1; // A new cable starts at nothing there, and they may have moved along
	}
	return true;
}

/// The row stops being the FM-1's: its next note plays here
PLACE_SDRAM_TEXT void dropRow(Row& row) {
	if (row.sound == nullptr) {
		return;
	}
	steadyOf(row) = false;
	forgetEarly(kEarlyRow + row.rowIndex);
	flush();
	if (row.setupLength > 0) {
		sendRow(row,
		        0); // (it lets the row's notes go and keeps their tails: the next hit here takes over without a gap)
	}
	if (row.chain != 0) { // (which go through its effects, and it lets go of those itself)
		chains[row.chain - 1] = {};
		chains[row.chain - 1].at = now();
	}
	row.sound->sharePlace = 0;
	row = {};
}

/// A kit to a pair, its own or the one that's shared. As loud as it was, so it can be sounding. False: no room to say
/// so
PLACE_SDRAM_TEXT bool placeKit(KitLink& kit, uint8_t pair, bool together, int32_t volume) {
	uint8_t body[6];
	body[0] = pair | (together ? 16 : 0);
	put32(&body[1], together ? volume : 0);
	if (!push(kit.all, PLACE, body, sizeof(body))) {
		return false;
	}
	kit.volume = volume;
	kit.placedAt = now();
	if (kit.pair != pair || kit.together != together) {
		if (kit.pair != kNoPair && !kit.together && kit.pair != pair) {
			kit.leftPair = kit.pair; // (it's still listened to)
			kit.leftUntil = now() + kClears;
			leave(3u << (2 * kit.pair));
		}
		kit.pair = pair;
		kit.together = together;
	}
	if (together) {
		togetherPair = pair;
	}
	togetherUntil = now() + kClears;
	return true;
}

/// What a kit's own knobs do to its sound now
PLACE_SDRAM_TEXT bool isPlain(Kit& owner, int32_t& volume) {
	ParamManager* knobs = owner.getParamManager(currentSong);
	return knobs != nullptr && knobs->containsAnyMainParamCollections() && owner.onlyVolume(*knobs, volume)
	       && owner.getOutputRecordingThis() == nullptr && owner.satelliteOut == 0
	       && (linkOf(&owner) == nullptr || linkOf(&owner)->all.chain == 0)        // (they've yet to come back)
	       && !(deluge::usb_audio::routingToTrackBuses && owner.getUSBBus() != 0); // (that has only its own sound)
}

PLACE_SDRAM_TEXT void releaseKit(KitLink& kit) {
	if (kit.owner == nullptr) {
		return;
	}
	push(kit.all, ALL_OFF, nullptr, 0);
	leaveJack(kit.all, kit.jack);
	leaveChain(kit.all);
	flush();
	send(ROW, &kit.all.rowIndex, 1);
	for (Row& row : rows) {
		if (row.sound != nullptr && row.kit == &kit - kits) {
			row.setupLength = 0; // (they've all gone there)
			dropRow(row);
		}
	}
	if (kit.pair != kNoPair && !kit.together) {
		leave(3u << (2 * kit.pair));
	}
	kit = {};
	kit.pair = kit.leftPair = kNoPair;
	countOwned();
}

PLACE_SDRAM_TEXT void releaseAll() {
	for (Slot& slot : slots) {
		release(slot);
	}
	for (KitLink& kit : kits) {
		releaseKit(kit);
	}
}

/// How many of a kit's rows the FM-1 can play. most: enough to know
PLACE_SDRAM_TEXT int32_t playableRows(Kit& owner, int32_t most) {
	int32_t count = 0;
	for (Drum* drum = owner.firstDrum; drum != nullptr && count < most; drum = drum->next) {
		if (drum->type != DrumType::SOUND) {
			continue;
		}
		auto* sound = static_cast<SoundDrum*>(drum);
		ParamManagerForTimeline* knobs = rowKnobs(owner, *sound);
		if (knobs != nullptr && knobs->containsAnyMainParamCollections() && canPlayRow(*sound, knobs)) {
			count++;
		}
	}
	return count;
}

/// Its rows: new ones get a row there, changed ones their new settings, ones it can't play any more go
PLACE_SDRAM_TEXT void updateRows(KitLink& kit) {
	Kit& owner = *kit.owner;
	const uint8_t k = &kit - kits;
	std::array<bool, kKitRows> seen{};
	for (Drum* drum = owner.firstDrum; drum != nullptr; drum = drum->next) {
		if (drum->type != DrumType::SOUND) {
			continue;
		}
		auto* sound = static_cast<SoundDrum*>(drum);
		ParamManagerForTimeline* knobs = rowKnobs(owner, *sound);
		int32_t length =
		    (knobs != nullptr && knobs->containsAnyMainParamCollections()) ? writeRowSetup(*sound, knobs, 0, setup) : 0;
		Row* row = rowOf(sound);
		const bool fx = length != 0 && fxParts(*sound, *knobs, false) != 0;
		if (fx
		    && (isHeldBack(static_cast<ModControllableAudio*>(sound))
		        || ((row == nullptr || row->chain == 0) && !anyChain()))) {
			length = 0; // There's no room for its effects, so it plays here
		}
		if (length == 0) {
			if (row != nullptr) {
				dropRow(*row);
			}
			continue;
		}
		Row* free = nullptr;
		if (row == nullptr || row->rowIndex >= kOwnRows) {
			for (int32_t r = 0; r < rowLimit && free == nullptr; r++) {
				free = (rows[r].sound == nullptr) ? &rows[r] : nullptr;
			}
			if (row != nullptr && free != nullptr && free < row) {
				dropRow(*row); // It comes in lower down: what it had may be the synths' then
				row = nullptr;
			}
		}
		if (row == nullptr) {
			row = free;
			if (row == nullptr) {
				continue; // There's no more room: it plays here
			}
			row->sound = sound;
			row->kit = k;
			row->isRow = true;
			row->rowIndex = row - rows;
			sound->sharePlace = kFirstRowPlace + row->rowIndex;
			row->resend = row->filling = true;
			row->live = false;
			steadyOf(*row) = false;
		}
		seen[row->rowIndex] = true;
		if (fx) {
			row->wantSince = now();
			if (row->chain == 0 && takeChain(*row)) {
				steadyOf(*row) = false;
			}
		}
		else if (row->chain != 0 && now() - row->wantSince >= kChainIdle) {
			leaveChain(*row);
		}
		if (sendRow(*row, length)) {
			if (!row->live && !row->filling && rowSetupsHeard >= row->setupCount
			    && (row->chain == 0 || chains[row->chain - 1].synced)) {
				row->live = true;
			}
		}
		else if (row->setupLength == 0) {
			continue; // No room for its settings yet, and without them its knobs would be lost there
		}
		// Its knobs, as the track's are sent from here too (it may not be rendering)
		if (!rowActive(*row) || (row->params == nullptr && !steadyOf(*row))) {
			levelsOf(*row, *knobs);
			syncRow(*row, knobs);
			steadyOf(*row) = rowStill(*row, *knobs);
			flush();
		}
	}
	for (Row& row : rows) {
		if (row.sound != nullptr && row.kit == k && !seen[row.rowIndex]) {
			dropRow(row);
		}
	}
}

/// Whether the FM-1 could play it, places aside
PLACE_SDRAM_TEXT bool couldPlay(Output& output, Wants& wants) {
	if (output.type == OutputType::KIT) {
		wants = {.kitRows = static_cast<uint8_t>(playableRows(static_cast<Kit&>(output), kKitRows)),
		         .acid = false,
		         .stereo = true,
		         .oscs = 0,
		         .plain = false};
		int32_t volume;
		wants.plain = wants.kitRows != 0 && isPlain(static_cast<Kit&>(output), volume);
		return wants.kitRows != 0;
	}
	if (output.type != OutputType::SYNTH) {
		return false;
	}
	auto& sound = static_cast<SoundInstrument&>(output);
	ParamManagerForTimeline* knobs = knobsOf(sound);
	if (setupFor(sound, knobs, slotOf(&sound)) == 0) {
		return false;
	}
	wants = wantsOf(sound, knobs);
	return true;
}

/// The channels that are someone's, or were till just now, a bit each
PLACE_SDRAM_TEXT uint32_t channelsTaken() {
	uint32_t taken = clearing;
	for (Slot const& slot : slots) {
		if (slot.owner != nullptr) {
			taken |= channelsOf(slot);
		}
	}
	for (KitLink const& kit : kits) {
		taken |= (kit.owner != nullptr && kit.pair != kNoPair) ? 3u << (2 * kit.pair) : 0;
	}
	return taken | ((togetherPair != kNoPair) ? 3u << (2 * togetherPair) : 0);
}
/// Channels for a synth or a 303. -1 none are free
PLACE_SDRAM_TEXT int32_t freePlace(bool stereo) {
	const uint32_t taken = channelsTaken();
	int32_t found = -1;
	for (int32_t at = 0; at < 2 * kPairs; at += 2) {
		const uint32_t pair = (taken >> at) & 3;
		if (!stereo && (pair == 1 || pair == 2)) {
			return ((pair == 1) ? at + 1 : at) | kOneChannel; // (beside another that takes one)
		}
		if (pair == 0 && found < 0) {
			found = stereo ? at : (at | kOneChannel);
		}
	}
	return found;
}
/// A pair for a kit, from the other end. kNoPair: none is free. count: how many are
PLACE_SDRAM_TEXT uint8_t freePair(int32_t* count = nullptr) {
	const uint32_t taken = channelsTaken();
	uint8_t found = kNoPair;
	for (int32_t pair = 0; pair < kPairs; pair++) {
		if (((taken >> (2 * pair)) & 3) == 0) {
			found = pair;
			if (count != nullptr) {
				(*count)++;
			}
		}
	}
	return found;
}
/// A kit with a pair to itself, and no need of it, to the shared one. False: there's none
PLACE_SDRAM_TEXT bool shareOne(uint8_t pair) {
	for (KitLink& kit : kits) {
		int32_t volume;
		if (kit.owner != nullptr && !kit.together && kit.leftPair == kNoPair && isPlain(*kit.owner, volume)) {
			placeKit(kit, pair, true, volume);
			return true;
		}
	}
	return false;
}
/// The pair of a kit that needn't have its own is the shared one from now on, if there's none and there's such a kit
PLACE_SDRAM_TEXT void openShared() {
	for (KitLink& kit : kits) {
		if (int32_t volume;
		    togetherPair == kNoPair && kit.owner != nullptr && !kit.together && isPlain(*kit.owner, volume)) {
			placeKit(kit, kit.pair, true, volume);
		}
	}
}
/// Whether there'll be another free pair in a moment
PLACE_SDRAM_TEXT bool pairComing() {
	openShared();
	return clearing != 0 || (togetherPair != kNoPair && shareOne(togetherPair));
}
/// What's gone through by now: channels that have cleared, pairs a kit has left
PLACE_SDRAM_TEXT void lookAtChannels() {
	const auto passed = [](uint32_t at) { return static_cast<int32_t>(now() - at) >= 0; };
	for (uint32_t c = 0; c < clearAt.size(); c++) {
		if (passed(clearAt[c])) {
			clearing &= ~(1u << c);
		}
	}
	bool used = false;
	for (KitLink& kit : kits) {
		used = used || (kit.owner != nullptr && kit.together);
		if (kit.leftPair != kNoPair && passed(kit.leftUntil)) {
			kit.leftPair = kNoPair;
		}
	}
	if (used) {
		togetherUntil = now() + kClears;
	}
	else if (passed(togetherUntil)) {
		togetherPair = kNoPair;
	}
}

constexpr int32_t kMostComing = 32;
constexpr uint32_t kPlaceAgain = kSampleRate / 2;
/// Whose turn it is first next time: they had a place, or were about to get one, when places were given out afresh.
/// (Only to compare with: they may be gone by then)
PLACE_SDRAM_BSS std::array<Output const*, kSatelliteSlots + kMostComing> comingBack;
int32_t numComingBack = 0;
bool waitForAll = false; ///< And not before all the channels are clear, or they'd be scattered like before

/// The FM-1: gives it the song's SATELLITE tracks, in the song's order, and any change to their settings. A track keeps
/// its place, quiet or not, until its SATELLITE is off or its sound is one the FM-1 can't play. (Inlined, it'd be in
/// the fast RAM)
[[gnu::noinline]] PLACE_SDRAM_TEXT void checkSatellite() {
	struct Candidate {
		Output* output;
		Wants wants;
	};
	std::array<Candidate, kMostComing> candidates;
	int32_t count = 0;
	lookAtChannels();
	std::array<bool, kSatelliteSlots> kept{};
	std::array<bool, kKits> keptKits{};
	std::array<Wants, kSatelliteSlots> has{};
	for (Output* output = currentSong->firstOutput; output != nullptr; output = output->next) {
		if (!output->satellite) {
			continue;
		}
		if (output->type == OutputType::KIT) {
			if (KitLink const* kit = linkOf(static_cast<Kit*>(output))) {
				keptKits[kit - kits] = playableRows(*kit->owner, 1) != 0;
				continue;
			}
		}
		Wants wants{};
		if (!couldPlay(*output, wants)) {
			continue;
		}
		Slot const* slot =
		    (output->type == OutputType::SYNTH) ? slotOf(static_cast<SoundInstrument*>(output)) : nullptr;
		if (slot != nullptr) {
			const int32_t s = slot - slots;
			kept[s] = wants.acid == slot->acid && !(wants.stereo && (slot->place & kOneChannel) != 0);
			has[s] = wants;
			continue;
		}
		if (count < kMostComing) {
			candidates[count++] = {output, wants};
		}
	}
	Load load; // as they are
	for (int32_t k = 0; k < kKits; k++) {
		KitLink& kit = kits[k];
		if (kit.owner == nullptr) {
			continue;
		}
		if (!keptKits[k]) {
			releaseKit(kit);
			return; // Another may have its place next time
		}
		int32_t volume;
		kit.plain = isPlain(*kit.owner, volume);
		updateRows(kit);
		load.kitCount++;
		load.plainKits += kit.plain ? 1 : 0;
	}
	for (Row const& row : rows) {
		load.rowsTaken = (row.sound != nullptr) ? row.rowIndex + 1 : load.rowsTaken; // (their memory, gaps and all)
	}
	for (int32_t s = 0; s < kSatelliteSlots; s++) {
		if (slots[s].owner == nullptr) {
			continue;
		}
		if (kept[s]) {
			load.add(has[s]);
			kept[s] = load.oscs <= oscsBeside(load.rowsTaken); // (its unison may have gone up)
		}
		if (!kept[s]) { // It's gone, or changed to something it can't play there
			release(slots[s]);
			return;
		}
	}
	// Shared kits that have effects of their own now: a pair to themselves, or they play here
	for (KitLink& kit : kits) {
		if (kit.owner == nullptr || kit.plain || !kit.together) {
			continue;
		}
		if (std::ranges::count_if(kits, [](KitLink const& link) { return link.owner != nullptr && link.together; })
		    == 1) { // Nobody else's in there: it's its own from now on
			if (placeKit(kit, kit.pair, false, 0)) {
				togetherPair = kNoPair;
			}
			break;
		}
		const uint8_t pair = freePair();
		if (load.pairs() > kPairs || (pair == kNoPair && !pairComing())) {
			releaseKit(kit);
			return;
		}
		if (pair != kNoPair) {
			placeKit(kit, pair, false, 0);
		}
	}
	// Who comes in: whoever still fits, those on their way back first, then in the song's order. Tracks before kits, as
	// a kit makes do with the rows they leave it
	std::array<uint8_t, kMostComing> order;
	int32_t coming = 0;
	bool none = false;
	const auto itsBack = comingBack.begin() + numComingBack;
	for (const int32_t turn : {0, 1, 2, 3}) {
		for (int32_t c = 0; c < count; c++) {
			const bool back = std::find(comingBack.begin(), itsBack, candidates[c].output) != itsBack;
			if ((back ? 0 : 2) + (candidates[c].wants.kitRows != 0 ? 1 : 0) != turn) {
				continue;
			}
			Load with = load;
			with.add(candidates[c].wants);
			if (!with.fits()) {
				none = true;
				continue;
			}
			load = with;
			order[coming++] = c;
		}
	}
	noPlace = none;
	rowLimit = rowsBeside(load.oscs); // (with those on their way back: a kit mustn't grow into their place)
	if (waitForAll && clearing != 0) {
		return;
	}
	waitForAll = false;
	numComingBack = 0;
	for (int32_t i = 0; i < coming; i++) {
		Output* output = candidates[order[i]].output;
		Wants const& wants = candidates[order[i]].wants;
		const bool isKit = output->type == OutputType::KIT;
		int32_t place = 0;
		bool together = false;
		if (isKit) { // The last free pair is for all the plain kits there'll be
			int32_t pairsLeft = 0;
			const uint8_t pair = freePair(&pairsLeft);
			if (wants.plain && pair == kNoPair) {
				openShared();
			}
			together = wants.plain && pairsLeft < 2 && (togetherPair != kNoPair || pair != kNoPair);
			place = (together && togetherPair != kNoPair) ? togetherPair : (pair != kNoPair) ? pair : -1;
		}
		else {
			place = freePlace(wants.stereo);
		}
		if (place < 0) { // There's room, but not as they are now. The ones that aren't in stereo come in afresh
			for (; i < coming; i++) {
				comingBack[numComingBack++] = candidates[order[i]].output;
			}
			waitForAll = true;
			if (pairComing()) {
				return;
			}
			for (int32_t s = 0; s < kSatelliteSlots; s++) {
				if (slots[s].owner != nullptr && !has[s].stereo) {
					comingBack[numComingBack++] = slots[s].owner;
					release(slots[s]);
				}
			}
			return;
		}
		anyOwned = true;
		if (isKit) {
			KitLink& kit =
			    *std::ranges::find_if(kits, [](KitLink const& link) { return link.owner == nullptr; }); // (it fits)
			kit = {};
			kit.pair = kit.leftPair = kNoPair;
			kit.all.isRow = true;
			kit.all.rowIndex = kKitsRows + (&kit - kits);
			int32_t volume = 0;
			kit.plain = isPlain(*static_cast<Kit*>(output), volume);
			if ((together && !kit.plain) || !placeKit(kit, place, together, volume)) {
				kit.pair = kNoPair;
				continue; // Next time
			}
			kit.owner = static_cast<Kit*>(output);
			kit.reverbAdjust = 134217728;
			updateRows(kit);
			continue;
		}
		int32_t free = 0;
		while (slots[free].owner != nullptr) {
			free++;
		}
		has[free] = wants;
		Slot& slot = slots[free];
		const uint8_t generation = slot.generation;
		slot = {};
		slot.generation = generation;
		slot.place = place;
		slot.acid = wants.acid;
		slot.reverbAdjust = 134217728;
		slot.duckedAt = now() | 1u;
		slot.owner = static_cast<SoundInstrument*>(output);
		slot.owner->sharePlace = 1 + free;
		slot.filling = slot.resend = true;
		steady[free] = false;
	}
	for (Slot& slot : slots) {
		if (slot.owner != nullptr) {
			const int32_t length = setupFor(*slot.owner, knobsOf(*slot.owner), &slot);
			if (length > 0) {
				sendSetup(slot, length);
			}
		}
	}
	// Down to the last free pair: from now on it's the shared one, while there is one
	int32_t pairsLeft = 0;
	if (const uint8_t pair = freePair(&pairsLeft); pairsLeft == 1 && togetherPair == kNoPair) {
		shareOne(pair);
	}
	for (Slot& slot : slots) { // (a track that isn't rendering says it here)
		if (slot.owner != nullptr) {
			sendJack(slot, slot.jack, slot.owner->satelliteOut);
		}
	}
	for (KitLink& kit : kits) { // (in case one was lost: a kit in another's channels)
		if (kit.owner != nullptr) {
			sendJack(kit.all, kit.jack, kit.together ? 0 : kit.owner->satelliteOut);
		}
		if (kit.owner != nullptr && now() - kit.placedAt >= kPlaceAgain) {
			placeKit(kit, kit.pair, kit.together, kit.volume);
		}
	}
}

/// Its answer: the rows' settings it has had, up to the one with this generation
PLACE_SDRAM_TEXT void rowsHeard(uint8_t generation) {
	// The last sent is the most it can have: anything sent before that it has too, as they come in order
	if (rowSetups != 0 && generation == (rowSetups - 1) % 127 + 1) {
		rowSetupsHeard = rowSetups;
	}
}

/// The audio routine: the rows' knobs that have moved, at most every kSatelliteValuePeriod
PLACE_SDRAM_TEXT void syncKit(KitLink& kit) {
	if (!kit.due) {
		return;
	}
	kit.sentAt = now();
	valuesLeft = kValuesAtOnce;
	syncKitFx(kit);
	for (int32_t i = 0; i < kKitRows && valuesLeft > 0; i++) {
		const int32_t r = (kit.next + i) % kKitRows;
		if (mayPass(kSatelliteSlots + r, kit.looks)) {
			continue;
		}
		Row& row = rows[r];
		if (row.sound != nullptr && row.kit == &kit - kits && row.params != nullptr && rowActive(row)) {
			syncRow(row, row.params, false);
			steadyOf(row) = rowStill(row, *row.params);
			row.params = nullptr; // (until it renders again)
		}
	}
	kit.next = (kit.next + 1) % kKitRows;
	flush();
}

PLACE_SDRAM_TEXT void fireSideChains() {
	if (!sideChainsWait) {
		return;
	}
	sideChainsWait = false;
	for (SideChainHit& hit : sideChainHits) {
		if (hit.level != 0 && static_cast<int32_t>(now() - hit.at) >= 0) {
			AudioEngine::registerSideChainHit(hit.level);
			hit.level = 0;
		}
		sideChainsWait = sideChainsWait || hit.level != 0;
	}
}
} // namespace

PLACE_SDRAM_TEXT bool ownedSlow(Sound const* sound) {
	return slotOf(sound) != nullptr || rowOf(sound) != nullptr;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool activeSlow(Sound const* sound) {
	Slot const* slot = slotOf(sound);
	if (slot == nullptr) {
		Row const* row = rowOf(sound);
		return row != nullptr && rowActive(*row);
	}
	return isActive(*slot);
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool soundingSlow(Sound const* sound) {
	Slot const* slot = slotOf(sound);
	if (slot == nullptr) {
		Row const* row = rowOf(sound);
		if (row == nullptr || !rowActive(*row)) {
			return false;
		}
		KitLink const& kit = kits[row->kit];
		return anyHeld(*row) || (kit.played && now() - kit.lastNoteAt < kNoteArrives) || kitHeardNow[row->kit];
	}
	if (!isActive(*slot)) {
		return false;
	}
	if (satellite) {
		const uint32_t part = slot->place & (kOneChannel - 1);
		if (bribeSatPartSounding(part) != 0
		    || ((slot->place & kOneChannel) == 0 && bribeSatPartSounding(part + 1) != 0)) {
			return true;
		}
	}
	return anyHeld(*slot) || (slot->played && now() - slot->lastNoteAt < kNoteArrives)
	       || (slot->heard && now() - slot->heardAt < kTailQuiet);
}

PLACE_SDRAM_TEXT void forgetSlow(Sound const* sound) {
	if (Slot* slot = slotOf(sound)) {
		release(*slot);
	}
	if (Row* row = rowOf(sound)) {
		dropRow(*row);
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void noteOn(Sound& sound, ParamManagerForTimeline* paramManager, int32_t note,
                                               int32_t velocity, int32_t channel, bool tails) {
	Slot* slot = slotOf(&sound);
	wasEarly = false;
	if (note < 0 || note > 127) {
		return;
	}
	if (slot == nullptr) {
		Row* row = rowOf(&sound);
		if (row == nullptr) {
			return;
		}
		KitLink& kit = kits[row->kit];
		if (takeEarly(kEarlyRow + row->rowIndex, NOTE_ON, note)) {
			wasEarly = true;
			if (tails) {
				row->held[note >> 5] |= 1u << (note & 31);
			}
			kit.lastNoteAt = now();
			kit.played = true;
			return;
		}
		// Its knobs first: it may not have been rendering
		levelsOf(*row, *paramManager);
		syncRow(*row, paramManager);
		const uint8_t body[3] = {static_cast<uint8_t>(note),
		                         static_cast<uint8_t>(std::clamp<int32_t>(velocity, 0, 127)),
		                         static_cast<uint8_t>(std::clamp<int32_t>(channel, 0, 127))};
		if (push(*row, NOTE_ON, body, 3) && tails) {
			row->held[note >> 5] |= 1u << (note & 31);
		}
		kit.lastNoteAt = now();
		kit.played = true;
		flush();
		return;
	}
	if (takeEarly(slot - slots, NOTE_ON, note)) {
		wasEarly = true;
		if (tails) {
			slot->held[note >> 5] |= 1u << (note & 31);
		}
		slot->lastNoteAt = now();
		slot->played = true;
		return;
	}
	if (satellite && slot->setupLength > 0) {
		// A setting that's just been changed counts for this note
		const int32_t length = setupFor(*slot->owner, paramManager, slot);
		if (length > 0) {
			sendSetup(*slot, length);
		}
	}
	syncValues(*slot, *slot->owner,
	           paramManager); // It may not have been rendering, so the computer hasn't heard about its knobs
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
		Row* row = rowOf(&sound);
		if (row == nullptr) {
			return;
		}
		for (uint8_t n = 0; n < 128; n++) {
			if ((note == ALL_NOTES_OFF || note == n) && ((row->held[n >> 5] >> (n & 31)) & 1u) != 0) {
				if (!takeEarly(kEarlyRow + row->rowIndex, NOTE_OFF, n)) {
					push(*row, NOTE_OFF, &n, 1);
				}
				row->held[n >> 5] &= ~(1u << (n & 31));
			}
		}
		kits[row->kit].lastNoteAt = now();
		flush();
		return;
	}
	if (note == ALL_NOTES_OFF) {
		for (uint8_t n = 0; n < 128; n++) { // (ALL_OFF would cut their tails)
			if (noteHeld(sound, n) && !takeEarly(slot - slots, NOTE_OFF, n)) {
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
	if (takeEarly(slot - slots, NOTE_OFF, note)) {
		slot->held[note >> 5] &= ~(1u << (note & 31));
		slot->lastNoteAt = now();
		return;
	}
	if (!push(*slot, NOTE_OFF, &body, 1)) {
		queued = 0;               // The computer's stopped listening: better everything off than a note stuck
		for (Slot& any : slots) { // Every track, as there may have been any's note offs in there
			if (any.owner != nullptr) {
				push(any, ALL_OFF, nullptr, 0);
				any.held = {};
			}
		}
		return;
	}
	slot->held[note >> 5] &= ~(1u << (note & 31));
	slot->lastNoteAt = now();
	flush();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool noteHeld(Sound const& sound, int32_t note) {
	if (!anyOwned || note < 0 || note > 127) {
		return false;
	}
	if (Slot const* slot = slotOf(&sound)) {
		return ((slot->held[note >> 5] >> (note & 31)) & 1u) != 0;
	}
	Row const* row = rowOf(&sound);
	return row != nullptr && ((row->held[note >> 5] >> (note & 31)) & 1u) != 0;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void silence(Sound& sound) {
	Slot* slot = anyOwned ? slotOf(&sound) : nullptr;
	if (slot == nullptr) {
		if (Row* row = anyOwned ? rowOf(&sound) : nullptr) {
			if (rowActive(*row)) {
				push(*row, ALL_OFF, nullptr, 0);
				flush();
			}
			row->held = {};
		}
		return;
	}
	if (soundingSlow(&sound)) {
		push(*slot, ALL_OFF, nullptr, 0);
		flush();
	}
	slot->held = {};
	slot->played = slot->heard = false;
}

namespace {
/// Sends what's moved on a track's knobs, from its render
[[gnu::always_inline]] inline void lookOver(Slot& slot, Sound const& sound, ParamManagerForTimeline* knobs) {
	if (!timeForValues(slot)) {
		return;
	}
	const uint32_t place = &slot - slots;
	if (mayPass(place, ++slot.looks) && slot.lastKnobs == knobs && now() - slot.slowSentAt < kSlowValuePeriod
	    && std::equal(sound.monophonicExpressionValues.begin(), sound.monophonicExpressionValues.end(),
	                  slot.expression.begin())) {
		return;
	}
	syncValues(slot, *slot.owner, knobs);
	slot.lastKnobs = knobs;
	steady[place] = allSent(slot, sound, *knobs);
}
} // namespace

[[gnu::noinline]] PLACE_SDRAM_TEXT void render(Sound& sound, ParamManagerForTimeline* paramManager,
                                               std::span<StereoSample> buffer) {
	Slot* slot = slotOf(&sound);
	if (slot == nullptr || !isActive(*slot)) {
		return;
	}
	lookOver(*slot, sound, paramManager);
	flush();
	if (satellite) {
		int32_t const* part = bribeSatPart(slot->place & (kOneChannel - 1), buffer.size());
		const bool out = leftOut(slot->jack, *slot->owner), was = std::exchange(slot->jack.away, out);
		if (out && was) {}
		else if (part != nullptr && out != was) {
			Fade fade = fadeOf(was, out, buffer.size());
			for (StereoSample& sample : buffer) {
				Fade left = fade;
				sample.l = add_saturate(sample.l, faded(part[0], left));
				sample.r = add_saturate(sample.r, faded(part[1], fade));
				part += BRIBE_SAT_STRIDE;
			}
		}
		else if (part != nullptr) {
			for (StereoSample& sample : buffer) { // At the level the voices have here
				sample.l = add_saturate(sample.l, part[0]);
				sample.r = add_saturate(sample.r, part[1]);
				part += BRIBE_SAT_STRIDE;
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

[[gnu::noinline]] PLACE_SDRAM_TEXT bool mono(Sound const* sound) {
	Slot const* slot = satellite ? slotOf(sound) : nullptr;
	return slot != nullptr && (slot->place & kOneChannel) != 0;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void renderMono(Sound& sound, ParamManagerForTimeline* paramManager,
                                                   std::span<q31_t> buffer) {
	Slot* slot = slotOf(&sound);
	if (slot == nullptr || !isActive(*slot)) {
		return;
	}
	lookOver(*slot, sound, paramManager);
	flush();
	const bool out = leftOut(slot->jack, *slot->owner), was = std::exchange(slot->jack.away, out);
	if (out && was) {
		return;
	}
	if (int32_t const* part = bribeSatPart(slot->place & (kOneChannel - 1), buffer.size())) {
		if (out != was) {
			Fade fade = fadeOf(was, out, buffer.size());
			for (q31_t& sample : buffer) {
				sample = add_saturate(sample, faded(*part, fade));
				part += BRIBE_SAT_STRIDE;
			}
			return;
		}
		for (q31_t& sample : buffer) { // At the level the voices have here
			sample = add_saturate(sample, *part);
			part += BRIBE_SAT_STRIDE;
		}
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool elsewhere(Sound const* sound) {
	Slot const* slot = satellite ? slotOf(sound) : nullptr;
	return slot != nullptr && slot->jack.away && isActive(*slot) && leftOut(slot->jack, *slot->owner);
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void renderElsewhere(Sound& sound, ParamManagerForTimeline* paramManager) {
	lookOver(*slotOf(&sound), sound, paramManager);
	flush();
}

namespace {
/// A volume of 1 in each: what jackLevel() makes 1 of
constexpr int32_t kUnity = 1 << 27;
/// Where, in a sound's stages, what's been through these comes in: after the last of them (0: before any)
constexpr uint8_t placeOf(uint8_t done) {
	return ((done & FXS_LEVEL) != 0)   ? FXS_LEVEL
	       : ((done & FXS_EQ) != 0)    ? FXS_EQ
	       : ((done & FXS_CRUSH) != 0) ? FXS_CRUSH
	                                   : 0;
}
} // namespace

[[gnu::noinline]] PLACE_SDRAM_TEXT FxSplit fxSplit(Sound const* sound) {
	Slot const* slot = satellite ? slotOf(sound) : nullptr;
	return (slot != nullptr && slot->chain != 0 && isActive(*slot)) ? splitOf(*slot) : FxSplit{};
}

[[gnu::noinline]] PLACE_SDRAM_TEXT FxSplit kitSplit(Kit const* owner, bool& ours) {
	KitLink const* kit = satellite ? linkOf(owner) : nullptr;
	const FxSplit split = (kit != nullptr && kit->all.chain != 0 && linked()) ? splitOf(kit->all) : FxSplit{};
	ours = !split.any() || kit->ours;
	return split;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void partBegins(Sound& sound, ParamManagerForTimeline* paramManager) {
	Slot& slot = *slotOf(&sound);
	lookOver(slot, sound, paramManager);
	flush();
	slot.jackIs = leftOut(slot.jack, *slot.owner);
	slot.jackWas = std::exchange(slot.jack.away, slot.jackIs);
}

PLACE_SDRAM_TEXT std::span<StereoSample> FxPart::left(uint8_t stage) const {
	if (ours) {
		return buffer;
	}
	const size_t from = ((split.was & stage) != 0) ? std::min<size_t>(split.at, buffer.size()) : 0;
	const size_t to = ((split.is & stage) != 0) ? std::min<size_t>(split.at, buffer.size()) : buffer.size();
	return (from < to) ? buffer.subspan(from, to - from) : std::span<StereoSample>{};
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void FxPart::add(uint8_t stage) const {
	const size_t at = std::min<size_t>(split.at, buffer.size());
	const size_t from = (placeOf(split.was) == stage) ? 0 : at;
	const size_t to = (placeOf(split.is) == stage) ? buffer.size() : at;
	if (from >= to) {
		return;
	}
	Slot const* slot = (sound != nullptr) ? slotOf(sound) : nullptr;
	KitLink const* link = (kit != nullptr) ? linkOf(kit) : nullptr;
	if (slot == nullptr && link == nullptr) {
		return;
	}
	const bool was = (slot != nullptr) ? slot->jackWas : link->jackWas;
	const bool is = (slot != nullptr) ? slot->jackIs : link->jackIs;
	if (was && is) {
		return; // (it comes out there)
	}
	const bool one = slot != nullptr && (slot->place & kOneChannel) != 0;
	int32_t const* in =
	    bribeSatPart((slot != nullptr) ? slot->place & (kOneChannel - 1) : 2 * link->pair, buffer.size());
	if (in == nullptr) {
		return;
	}
	in += from * BRIBE_SAT_STRIDE;
	Fade fade = fadeOf(was, is, buffer.size());
	fade.at += fade.step * static_cast<int32_t>(from);
	for (StereoSample& sample : buffer.subspan(from, to - from)) {
		int32_t l = in[0], r = one ? in[0] : in[1];
		if (one && sidePan != nullptr) {
			l = multiply_32x32_rshift32(l, sidePan[0]) << 2;
			r = multiply_32x32_rshift32(r, sidePan[1]) << 2;
		}
		if (was != is) {
			Fade left = fade;
			l = faded(l, left);
			r = faded(r, fade);
		}
		sample.l = add_saturate(sample.l, l);
		sample.r = add_saturate(sample.r, r);
		in += BRIBE_SAT_STRIDE;
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void FxPart::join() const {
	Slot const* slot = (sound != nullptr) ? slotOf(sound) : nullptr;
	KitLink const* link = (kit != nullptr) ? linkOf(kit) : nullptr;
	if ((slot == nullptr && link == nullptr) || buffer.size() < 2) {
		return;
	}
	Values const* whose = (slot != nullptr) ? static_cast<Values const*>(slot) : &link->all;
	size_t i = 0;
	if (swap.whose == whose) {
		if (swap.here) {
			i = std::min<size_t>(swap.at, buffer.size() - 1);
			const bool known = slide.whose == whose;
			const StereoSample before = (i > 0) ? buffer[i - 1] : known ? slide.last[1] : buffer[0];
			const StereoSample last = (i > 1) ? buffer[i - 2] : !known ? before : slide.last[i];
			const StereoSample now = buffer[i];
			const StereoSample next = (i + 1 < buffer.size()) ? buffer[i + 1] : now;
			// As far as it's out of line with the steps on either side of it
			const auto jump = [](int32_t last, int32_t before, int32_t now, int32_t next) {
				const auto a = static_cast<float>(before) - static_cast<float>(last);
				const auto b = static_cast<float>(next) - static_cast<float>(now);
				const auto step = static_cast<float>(before) - static_cast<float>(now);
				const float natural = std::max(std::abs(a), std::abs(b));
				const float over = std::max(std::abs(step) - natural, 0.f);
				return (step < 0.f) ? -over : over;
			};
			slide.l = jump(last.l, before.l, now.l, next.l);
			slide.r = jump(last.r, before.r, now.r, next.r);
			slide.left = (slide.l != 0.f || slide.r != 0.f) ? kSlide : 0;
		}
		else {
			slide.left = 0;
		}
		slide.whose = whose;
		slide.last = {buffer[buffer.size() - 2], buffer[buffer.size() - 1]};
		if (!swap.here) {
			return;
		}
	}
	else if (slide.whose != whose) {
		return;
	}
	for (; i < buffer.size() && slide.left > 0; i++, slide.left--) {
		const float at = static_cast<float>(slide.left) * (1.f / kSlide);
		const float much = at * at * (3.f - 2.f * at);
		buffer[i].l = add_saturate(buffer[i].l, static_cast<int32_t>(slide.l * much));
		buffer[i].r = add_saturate(buffer[i].r, static_cast<int32_t>(slide.r * much));
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void kitVolumes(Kit const* owner, int32_t postFXVolume, int32_t postReverbVolume,
                                                   int32_t reverbSendAmount, int32_t pan) {
	if (KitLink* kit = linkOf(owner)) {
		kit->levels = {postFXVolume, postReverbVolume, reverbSendAmount, pan};
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool kitHasFx(Kit const* owner) {
	KitLink const* kit = linkOf(owner);
	return kit != nullptr && kit->all.chain != 0;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void jackLevels(Sound& sound, ParamManagerForTimeline& params, int32_t postFXVolume,
                                                   int32_t postReverbVolume, int32_t pan, uint8_t hpf,
                                                   int32_t reverbAmountAdjust) {
	Slot* slot = satellite ? slotOf(&sound) : nullptr;
	if (slot == nullptr) {
		return;
	}
	slot->reverbAdjust = reverbAmountAdjust;
	if (sound.sidechain.status != EnvelopeStage::OFF) {
		slot->duckedAt = now() | 1u;
	}
	const uint8_t route = slot->owner->satelliteOut;
	if (route == 0 && slot->jack.route == 0) {
		return;
	}
	if ((slot->own & FXS_LEVEL) != 0) { // (what it does itself, it isn't to do again)
		postFXVolume = postReverbVolume = kUnity;
	}
	else if ((slot->own & FXS_CRUSH) != 0) {
		postFXVolume = crushedVolume(sound, {&params, 0, 0}, postFXVolume);
	}
	// (one in stereo has its pan already)
	setLevels(slot->jack, route, postFXVolume, postReverbVolume, (slot->place & kOneChannel) != 0 ? pan : 0);
	slot->jack.hpfNow = ((slot->own & FXS_CRUSH) != 0) ? 0 : hpf;
	sendJack(*slot, slot->jack, route);
	flush();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool kitOnJack(Kit const* owner) {
	KitLink const* kit = linkOf(owner);
	return kit != nullptr && !kit->together && (owner->satelliteOut | kit->jack.route) != 0 && linked();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void kitJackLevels(Kit const* owner, int32_t postFXVolume, int32_t postReverbVolume,
                                                      int32_t pan) {
	KitLink& kit = *linkOf(owner);
	if ((kit.all.own & FXS_LEVEL) != 0) {
		postFXVolume = postReverbVolume = kUnity;
		pan = 0;
	}
	else if (ParamManager* params = kit.owner->getParamManager(currentSong); kit.all.own != 0 && params != nullptr) {
		postFXVolume = crushedVolume(*kit.owner, {params, 0, 0}, kit.levels[0]);
	}
	setLevels(kit.jack, owner->satelliteOut, postFXVolume, postReverbVolume, pan);
	sendJack(kit.all, kit.jack, owner->satelliteOut);
	flush();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void choke(Sound& sound) {
	if (Row* row = rowOf(&sound)) {
		if (takeEarly(kEarlyRow + row->rowIndex, CHOKE, 0)) {
			return;
		}
		push(*row, CHOKE, nullptr, 0);
		flush();
	}
}

static KitLink const* rendering = nullptr; ///< The kit whose rows are rendering

[[gnu::noinline]] PLACE_SDRAM_TEXT void kitBegins(Kit const* owner) {
	if (KitLink* link = linkOf(owner)) {
		KitLink& kit = *link;
		kit.due =
		    now() - kit.sentAt >= kSatelliteValuePeriod && cable != nullptr
		    && static_cast<int32_t>(cable->sendBufferSpace()) >= MIDI_SEND_BUFFER_LEN_RING * 3 - kSatelliteBacklog;
		if (kit.due) {
			kit.looks++;
			if (Clip const* clip = owner->getActiveClip(); clip != kit.clip) { // Its rows' knobs are others now
				kit.clip = clip;
				lookAtRows();
			}
			// The song's mix has it as it is, so this is where its own knobs count
			if (int32_t volume; kit.together) {
				if (!isPlain(*kit.owner, volume)) {
					checkedAt = now() - kSatelliteCheckPeriod; // It needs a pair to itself, as soon as there's time
				}
				else if (volume != kit.volume) {
					placeKit(kit, kit.pair, true, volume);
				}
			}
		}
		rendering = link;
	}
}

PLACE_SDRAM_TEXT bool rowElsewhere(SoundDrum const& sound) {
	Row const* row = rowOf(&sound);
	return row != nullptr && (kits[row->kit].together || kits[row->kit].jack.away) && kits[row->kit].leftPair == kNoPair
	       && rowActive(*row) && sound.voices().empty();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT bool rowMayWait(SoundDrum const& sound, int32_t sideChainHitPending) {
	const uint32_t place = sound.sharePlace - 1u;
	if (steady[place]) {
		if (sideChainHitPending != 0 || sound.sourcesChanged != 0) {
			steady[place] = false;
		}
		else if (linked() && (!rendering->due || mayPass(place, rendering->looks))) {
			return true;
		}
	}
	Row const* row = rowOf(&sound);
	return row != nullptr && !kits[row->kit].due && rowActive(*row) && !row->lfo && sideChainHitPending == 0
	       && sound.sidechain.status == EnvelopeStage::OFF && sound.sidechain.pendingHitStrength == 0
	       && sound.paramLPF.p == PARAM_LPF_OFF && sound.voices().empty();
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void rowRender(Sound& sound, ParamManagerForTimeline* paramManager,
                                                  int32_t postFXVolume, int32_t postReverbVolume,
                                                  int32_t reverbSendAmount, bool lfo) {
	if (Row* row = rowOf(&sound)) {
		row->lfo = lfo;
		row->params = paramManager;
		row->levels = {crushedVolume(sound, {paramManager, row->aheadPos, row->aheadLength}, postFXVolume),
		               postReverbVolume, (kits[row->kit].reverbAdjust != 0) ? reverbSendAmount : 0};
	}
}

namespace {
/// Adds a pair of the FM-1's channels, if there's anything in them
PLACE_SDRAM_TEXT void addPair(uint8_t pair, std::span<StereoSample> buffer, Fade fade = {1 << 30, 0}) {
	if (pair == kNoPair || (fade.at | fade.step) == 0) {
		return;
	}
	if (fade.step != 0) {
		if (int32_t const* part = bribeSatPart(2 * pair, buffer.size())) {
			for (StereoSample& sample : buffer) {
				Fade left = fade;
				sample.l = add_saturate(sample.l, faded(part[0], left));
				sample.r = add_saturate(sample.r, faded(part[1], fade));
				part += BRIBE_SAT_STRIDE;
			}
		}
		return;
	}
	if (int32_t const* part = bribeSatPart(2 * pair, buffer.size())) {
		for (StereoSample& sample : buffer) {
			sample.l = add_saturate(sample.l, part[0]);
			sample.r = add_saturate(sample.r, part[1]);
			part += BRIBE_SAT_STRIDE;
		}
	}
}
/// Everything's reverb sends there are one channel, so they're added once
PLACE_SDRAM_TEXT void addSends(int32_t* reverbBuffer, size_t numSamples) {
	int32_t const* sends = bribeSatPart(BRIBE_SAT_SEND_PART, numSamples);
	if (sends == nullptr || reverbBuffer == nullptr || sendAdded) {
		return;
	}
	sendAdded = true;
	int32_t any = 0;
	for (size_t i = 0; i < numSamples; i++) {
		const int32_t send = sends[i * BRIBE_SAT_STRIDE];
		any |= send;
		reverbBuffer[i] = add_saturate(reverbBuffer[i], send);
	}
	if (any != 0) {
		AudioEngine::timeThereWasLastSomeReverb = AudioEngine::audioSampleTimer;
	}
}
} // namespace

[[gnu::noinline]] PLACE_SDRAM_TEXT bool kitRender(Kit const* owner, std::span<StereoSample> buffer,
                                                  int32_t* reverbBuffer, int32_t reverbAmountAdjust) {
	KitLink* kit = linkOf(owner);
	if (kit == nullptr) {
		return false;
	}
	if (kit->owner->satelliteOut != 0) {
		reverbAmountAdjust = 0; // (the reverb's ours)
	}
	if (kit->reverbAdjust != reverbAmountAdjust) {
		kit->reverbAdjust = reverbAmountAdjust;
		lookAtRows(); // Their sends go by it
	}
	if (!linked()) {
		return false;
	}
	syncKit(*kit);
	// The FM-1's rows, mixed. (One that's just changed pairs: what's left in the other)
	const bool out = !kit->together && leftOut(kit->jack, *kit->owner), was = std::exchange(kit->jack.away, out);
	const bool own = (!kit->together && !(out && was)) || kit->leftPair != kNoPair;
	if (kit->all.chain != 0 && splitOf(kit->all).any()) { // (then it comes in where its effects there leave off)
		kit->jackWas = was, kit->jackIs = out;
		kit->ours = std::ranges::any_of(buffer, [](StereoSample const& sample) { return (sample.l | sample.r) != 0; });
	}
	else if (!kit->together) {
		addPair(kit->pair, buffer, fadeOf(was, out, buffer.size()));
	}
	addPair(kit->leftPair, buffer);
	// Their reverb sends are all the kits' together, and so is the reverb: whichever's here first adds them
	addSends(reverbBuffer, buffer.size());
	return own && kitHeardNow[kit - kits];
}

PLACE_SDRAM_TEXT void addTogether(std::span<StereoSample> song, int32_t* reverbBuffer) {
	if (satellite && linked()) {
		addSends(reverbBuffer, song.size()); // (a track's, with no kits)
		addPair(togetherPair, song);
	}
}

namespace {
/// The delay from a note to its sound, from the mark that's come back
PLACE_SDRAM_TEXT void timeMark() {
	int32_t inFrames = 0;
	const bool marked = bribeSatMark(&inFrames) != 0;
	if (swap.whose != nullptr) {
		swap.marked = swap.marked || marked;
		if (!swap.marked && now() - swap.sentAt >= kSwapAgain && linked()) {
			sendSwap(*swap.whose, swap.to, swap.channels); // (it marks each)
		}
		return;
	}
	if (marked && markOut) {
		const int32_t late = static_cast<int32_t>(now() - markSentAt) + inFrames;
		if (late > 64 && late < kAlignMost) {
			const int32_t off = late - alignMeasured;
			alignMeasured = (alignMeasured == 0 || off > 32 || off < -32) ? late : alignMeasured + off / 4;
		}
		markOut = false;
	}
	if (now() - markSentAt >= kMarkPeriod && linked()) {
		if (std::ranges::any_of(slots, [](Slot const& slot) { return slot.jack.route != 0; })
		    || std::ranges::any_of(kits, [](KitLink const& kit) { return kit.jack.route != 0; })) {
			const int32_t align = alignBy();
			const std::array<uint8_t, 7> body{0, static_cast<uint8_t>(align >> 14 & 127),
			                                  static_cast<uint8_t>(align >> 7 & 127),
			                                  static_cast<uint8_t>(align & 127)};
			push(slots[0], ALIGN, body.data(), body.size(), 100);
		}
		if (push(slots[0], MARK, nullptr, 0, 100)) {
			markSentAt = now();
			markOut = true;
			flush();
		}
	}
}

/// Notes that were sent and aren't played after all: a mute, a stop or an edit since
PLACE_SDRAM_TEXT void cutUnplayed(bool all) {
	for (int32_t i = 0; i < numEarly;) {
		const Early one = early[i];
		if (!all && static_cast<int32_t>(now() - one.due) <= kEarlyOverdue) {
			i++;
			continue;
		}
		std::copy(early.begin() + i + 1, early.begin() + numEarly, early.begin() + i);
		numEarly--;
		if (one.event != NOTE_ON) {
			continue;
		}
		if (one.target >= kEarlyRow) {
			push(rows[one.target - kEarlyRow], CHOKE, nullptr, 0);
		}
		else if (!noteHeld(*slots[one.target].owner, one.note)) { // (or it's down by hand)
			push(slots[one.target], NOTE_OFF, &one.note, 1);
		}
	}
	flush();
}

bool addEarly(uint8_t event, uint8_t target, uint8_t note, bool tails, uint32_t due) {
	if (numEarly >= kMostEarly) {
		return false;
	}
	early[numEarly++] = {event, target, note, tails, due};
	return true;
}
/// Whether the note will be down by then
PLACE_SDRAM_TEXT bool downByThen(uint8_t target, uint8_t note, std::array<uint32_t, 4> const& held) {
	bool down = ((held[note >> 5] >> (note & 31)) & 1u) != 0;
	for (int32_t i = 0; i < numEarly; i++) {
		if (early[i].target == target && early[i].note == note) {
			down = (early[i].event == NOTE_ON) ? early[i].tails : (early[i].event == NOTE_OFF) ? false : down;
		}
	}
	return down;
}

/// An arpeggiator that leaves every note as it is
bool plain(ArpeggiatorSettings const* arp) {
	return arp == nullptr
	       || (arp->mode == ArpMode::OFF && arp->noteProbability == 0xFFFFFFFFu && arp->spreadVelocity == 0);
}

/// Its automation, where the song will be
void setPlace(Values& values, ahead::RowPlace const& at) {
	values.aheadPos = at.pos;
	values.aheadLength = at.length;
}

/// Between notes, only the knobs move on. False if it's time to look at the notes
PLACE_SDRAM_TEXT bool justMoveOn(uint8_t& quiet, std::span<Values*> all) {
	if (quiet <= 1) {
		return false;
	}
	quiet--;
	for (Values* values : all) {
		if (values->aheadLength != 0 && ++values->aheadPos >= values->aheadLength) {
			values->aheadPos = 0;
		}
	}
	return true;
}
PLACE_SDRAM_TEXT void lookAheadSlot(Slot& slot, int64_t tick, uint32_t due) {
	SoundInstrument& sound = *slot.owner;
	uint8_t& quiet = aheadQuiet[&slot - slots];
	const ahead::Place place = ahead::placeAt(sound, tick);
	quiet = place.left;
	if (place.clip == nullptr || !plain(&place.clip->arpSettings)) {
		slot.aheadLength = 0;
		return;
	}
	ParamManagerForTimeline* knobs = &place.clip->paramManager;
	if (!knobs->containsAnyMainParamCollections()) {
		slot.aheadLength = 0;
		return;
	}
	if (place.incoming) { // Its next clip. Only one that the FM-1 can play with the settings it has
		const int32_t length = setupFor(sound, knobs, &slot);
		if (length != slot.setupLength || memcmp(&setup[1], &slot.setup[1], length - 1) != 0) {
			return;
		}
	}
	setPlace(slot, {place.pos, place.clip->loopLength, 0});
	std::array<ahead::Note, ahead::kMostNotes> notes;
	int32_t quietTicks;
	const int32_t count = ahead::notesAt(place, notes, quietTicks);
	quiet = quietTicks;
	if (count == 0) {
		return;
	}
	const uint8_t target = &slot - slots;
	char memory[MODEL_STACK_MAX_SIZE];
	const bool tails = sound.allowNoteTails(setupModelStackWithSong(memory, currentSong)
	                                            ->addTimelineCounter(place.clip)
	                                            ->addOtherTwoThingsButNoNoteRow(&sound, knobs)
	                                            ->addSoundFlags(),
	                                        true);
	syncValues(slot, sound, knobs);
	slot.holdUntil = place.incoming ? (due + kEarlyOverdue) | 1u : 0;
	for (int32_t n = 0; n < count; n++) {
		if (notes[n].code < 0 || notes[n].code > 127) {
			continue;
		}
		const auto code = static_cast<uint8_t>(notes[n].code);
		if (!notes[n].on) {
			if (downByThen(target, code, slot.held) && addEarly(NOTE_OFF, target, code, false, due)
			    && !push(slot, NOTE_OFF, &code, 1)) {
				numEarly--;
			}
			continue;
		}
		const uint8_t body[3] = {code, notes[n].velocity, MIDI_CHANNEL_NONE & 127};
		if (addEarly(NOTE_ON, target, code, tails, due) && !push(slot, NOTE_ON, body, 3)) {
			numEarly--;
		}
	}
}

PLACE_SDRAM_TEXT void lookAheadKit(KitLink& kit, int64_t tick, uint32_t due) {
	const int32_t k = &kit - kits;
	uint8_t& quiet = aheadQuiet[kSatelliteSlots + k];
	const ahead::Place place = ahead::placeAt(*kit.owner, tick);
	quiet = place.left;
	const bool can =
	    place.clip != nullptr && plain(&place.clip->arpSettings) && !deluge::autofill::autofill.isPlayingFill();
	for (Row& row : rows) {
		row.aheadLength = (row.kit == k) ? 0 : row.aheadLength;
	}
	kit.all.aheadLength = 0;
	if (!can) {
		return;
	}
	auto rowFor = [&](NoteRow& noteRow) -> Row* {
		if (noteRow.drum == nullptr || noteRow.drum->type != DrumType::SOUND
		    || !noteRow.paramManager.containsAnyMainParamCollections()) {
			return nullptr;
		}
		auto* sound = static_cast<SoundDrum*>(noteRow.drum);
		Row* row = rowOf(sound);
		return (row != nullptr && rowActive(*row) && plain(&sound->arpSettings)) ? row : nullptr;
	};
	if (!place.incoming) {
		setPlace(kit.all, {place.pos, place.clip->loopLength, 0});
		for (int32_t i = 0; i < place.clip->noteRows.getNumElements(); i++) {
			NoteRow& noteRow = *place.clip->noteRows.getElement(i);
			ahead::RowPlace at;
			if (Row* row = rowFor(noteRow); row != nullptr && ahead::rowPlaceAt(place, noteRow, at)) {
				setPlace(*row, at);
			}
		}
	}
	std::array<ahead::Note, ahead::kMostNotes> notes;
	int32_t quietTicks;
	const int32_t count = ahead::notesAt(place, notes, quietTicks);
	quiet = quietTicks;
	if (count != 0 && kit.all.chain != 0) {
		valuesLeft = kValuesAtOnce;
		syncKitFx(kit);
	}
	constexpr auto code = static_cast<uint8_t>(kNoteForDrum);
	for (int32_t n = 0; n < count; n++) {
		Row* row = rowFor(*notes[n].row);
		if (row == nullptr) {
			continue;
		}
		SoundDrum& sound = *row->sound;
		const uint8_t target = kEarlyRow + row->rowIndex;
		if (!notes[n].on) {
			if (downByThen(target, code, row->held) && addEarly(NOTE_OFF, target, code, false, due)
			    && !push(*row, NOTE_OFF, &code, 1)) {
				numEarly--;
			}
			continue;
		}
		ParamManagerForTimeline* knobs = &notes[n].row->paramManager;
		if (place.incoming) {
			const int32_t length = writeRowSetup(sound, knobs, 0, setup);
			ahead::RowPlace at;
			if (length != row->setupLength || memcmp(&setup[1], &row->setup[1], length - 1) != 0
			    || !ahead::rowPlaceAt(place, *notes[n].row, at)) {
				continue;
			}
			setPlace(*row, at);
		}
		if (sound.polyphonic == PolyphonyMode::CHOKE) { // As Kit::choke() will
			for (Row& other : rows) {
				if (other.sound != nullptr && other.kit == k && rowActive(other)
				    && other.sound->polyphonic == PolyphonyMode::CHOKE && !other.sound->auditioned
				    && addEarly(CHOKE, kEarlyRow + other.rowIndex, 0, false, due) && !push(other, CHOKE, nullptr, 0)) {
					numEarly--;
				}
			}
		}
		levelsOf(*row, *knobs);
		syncRow(*row, knobs);
		row->holdUntil = place.incoming ? (due + kEarlyOverdue) | 1u : 0;
		char memory[MODEL_STACK_MAX_SIZE];
		const bool tails = sound.allowNoteTails(setupModelStackWithSong(memory, currentSong)
		                                            ->addTimelineCounter(place.clip)
		                                            ->addOtherTwoThingsButNoNoteRow(&sound, knobs)
		                                            ->addSoundFlags(),
		                                        true);
		const uint8_t body[3] = {code, notes[n].velocity, MIDI_CHANNEL_NONE & 127};
		if (addEarly(NOTE_ON, target, code, tails, due) && !push(*row, NOTE_ON, body, 3)) {
			numEarly--;
		}
		if (queued > static_cast<int32_t>(sizeof(queue)) / 2) {
			flush(); // (room for 16 rows at once)
		}
	}
}

/// Sends the FM-1 what its tracks will play, so it sounds when the song gets there
PLACE_SDRAM_TEXT void lookAhead(int32_t numSamples) {
	const bool starting = ahead::starting();
	const bool going = (starting || ahead::possible()) && linked();
	if (!going) {
		if (aheadRunning && linked() && playbackHandler.isInternalClockActive()
		    && playbackHandler.firstSwungTickPending) {
			return; // It has started, and its first tick is about to come
		}
		if (aheadRunning) {
			cutUnplayed(true);
			for (Slot& slot : slots) {
				slot.aheadLength = 0, slot.holdUntil = 0;
			}
			for (Row& row : rows) {
				row.aheadLength = 0, row.holdUntil = 0;
			}
			for (KitLink& kit : kits) {
				kit.all.aheadLength = 0;
			}
		}
		aheadRunning = false;
		return;
	}
	cutUnplayed(false);
	const int64_t done = starting ? -1 : playbackHandler.lastSwungTickActioned;
	if (!aheadRunning || aheadTick < done || aheadTick > done + 1000) {
		aheadTick = done;
		aheadRunning = true;
		aheadQuiet.fill(0);
	}
	const uint32_t align = alignBy();
	const uint32_t until = now() + align + numSamples;
	for (int32_t most = 32; most > 0; most--) {
		const uint32_t due = ahead::timeOf(aheadTick + 1);
		if (static_cast<int32_t>(due - until) >= 0) {
			break;
		}
		aheadTick++;
		stamped = true;
		stampAt = std::max<int32_t>(due - align - now(), 0) + now();
		for (Slot& slot : slots) {
			Values* values = &slot;
			if (isActive(slot) && !justMoveOn(aheadQuiet[&slot - slots], {&values, 1})) {
				lookAheadSlot(slot, aheadTick, due);
				if (queued > static_cast<int32_t>(sizeof(queue)) / 2) {
					flush(); // (room for ten tracks' chords at once)
				}
			}
		}
		for (KitLink& kit : kits) {
			std::array<Values*, kKitRows + 1> its;
			size_t count = 0;
			for (Row& row : rows) {
				if (row.sound != nullptr && row.kit == &kit - kits) {
					its[count++] = &row;
				}
			}
			its[count] = &kit.all;
			if (count != 0 && !justMoveOn(aheadQuiet[kSatelliteSlots + (&kit - kits)], {its.data(), count + 1})) {
				lookAheadKit(kit, aheadTick, due);
				if (queued > static_cast<int32_t>(sizeof(queue)) / 2) {
					flush(); // (and for 32 rows' at once)
				}
			}
		}
		stamped = false;
		flush();
	}
}
} // namespace

PLACE_SDRAM_TEXT int32_t delay() {
	return alignBy();
}

PLACE_SDRAM_TEXT void songGoing() {
	releaseAll();
	numEarly = 0;
	aheadRunning = false;
	for (SideChainHit& hit : sideChainHits) {
		hit.level = 0;
	}
	noPlace = false;
	clearing = 0;
	togetherPair = kNoPair;
	checkedAt = now() - kSatelliteCheckPeriod; // The next song's get their places straight away
}

/// What the last render before the start adds to the wait, about
constexpr int32_t kStartSlack = 4;

PLACE_SDRAM_TEXT void waitToStart(int32_t pos) {
	if (!anyOwned || !satellite || !linked() || AudioEngine::audioRoutineLocked
	    || !(std::ranges::any_of(rows, [](Row const& row) { return row.live; })
	         || std::ranges::any_of(slots, [](Slot const& slot) { return isActive(slot); }))) {
		return;
	}
	cutUnplayed(true);
	aheadRunning = false;
	ahead::start = {true, now() + alignBy() + kStartSlack, pos};
	const double giveUpAt = getSystemTime() + 3.0 * alignBy() / kSampleRate;
	while (static_cast<int32_t>(ahead::start.at - now()) > kStartSlack && getSystemTime() < giveUpAt) {
		AudioEngine::routineWithClusterLoading(); // Each render looks ahead (beforeRender())
	}
}

PLACE_SDRAM_TEXT void started() {
	ahead::start.waiting = false;
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void beforeRender(int32_t numSamples) {
	if (!pinged && !linkUp && !sideChainsWait) {
		return; // Nobody there
	}
	lookAtLink();
	sendAdded = false;
	if (swap.here) { // (the last render was the one)
		swap.whose->own = swap.to;
		swap = {};
	}
	fireSideChains(); // (before the render: the audio engine forgets a hit made in one when it ends)
	if (anyOwned && satellite) {
		timeMark();
		if (swap.marked) {
			swap.at = static_cast<int32_t>(bribeSatJoin(swap.channels, numSamples));
			swap.here = swap.at < numSamples;
		}
		lookAhead(numSamples);
	}
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void sideChainHit(int32_t level) {
	if (satellite && linked() && !wasEarly) {
		for (SideChainHit& hit : sideChainHits) {
			if (hit.level == 0) {
				hit = {now() + alignBy(), level};
				sideChainsWait = true;
				return;
			}
		}
	}
	AudioEngine::registerSideChainHit(level);
}

/// Says so when a SATELLITE track has no place there, or the FM-1's letting notes go to keep up: once each time
PLACE_SDRAM_TEXT void checkFull() {
	constexpr uint32_t kSettle = kSampleRate, kFineAgain = kSampleRate * 30;
	if (!noPlace) {
		noPlaceSince = now();
		saidNoPlace = false;
	}
	else if (UI* ui = getCurrentUI(); ui != nullptr && ui->getUIType() == UIType::CONTEXT_MENU) {
		noPlaceSince = now(); // The picker plays what it's on: once it's picked
	}
	else if (!saidNoPlace && now() - noPlaceSince >= kSettle) { // (not while one's making way for another)
		saidNoPlace = true;
		sayFull();
	}
	// It lets a drum's tail go now and then with nothing to hear, less than one a second in a full set. Too much to
	// play is several a second
	constexpr uint32_t kWindow = kSampleRate * 3;
	constexpr uint8_t kTooMany = 12;
	const uint8_t cut = cutNotes;
	if (now() - cutNotesFrom >= kWindow) {
		cutNotesFrom = now();
		cutNotesSeen = cut;
	}
	if (((cut - cutNotesSeen) & 127) >= kTooMany) {
		cutNotesAt = now();
		if (!saidCutNotes) {
			saidCutNotes = true;
			sayFull();
		}
	}
	else if (saidCutNotes && now() - cutNotesAt >= kFineAgain) {
		saidCutNotes = false;
	}
}

namespace {
PLACE_SDRAM_TEXT bool satelliteCould(Output& output) {
	Wants wants{};
	return couldPlay(output, wants);
}
} // namespace

PLACE_SDRAM_TEXT bool satelliteOffered(Output* output) {
	if (output == nullptr || currentSong == nullptr || bribeSatEnabled() == 0) {
		return false;
	}
	if (output->satellite) {
		return true; // So that it can be turned off with the FM-1 away
	}
	Wants wants{};
	return satellite && linked() && couldPlay(*output, wants);
}

PLACE_SDRAM_TEXT bool setSatellite(Output* output, bool on) {
	if (output == nullptr || output->satellite == on) {
		return true;
	}
	if (on) {
		Wants wants{};
		if (!couldPlay(*output, wants)) {
			return false;
		}
		Load load; // The rows they have, then the tracks, then the kits that have yet to get theirs
		for (Row const& row : rows) {
			load.rowsTaken = (row.sound != nullptr) ? row.rowIndex + 1 : load.rowsTaken;
		}
		for (const bool kitsNow : {false, true}) {
			for (Output* other = currentSong->firstOutput; other != nullptr; other = other->next) {
				Wants its{};
				if (other == output || !other->satellite || (other->type == OutputType::KIT) != kitsNow
				    || !couldPlay(*other, its)) {
					continue;
				}
				if (kitsNow && linkOf(static_cast<Kit*>(other)) != nullptr) {
					load.kitCount++;
					load.plainKits += its.plain ? 1 : 0;
				}
				else {
					load.add(its);
				}
			}
		}
		load.rowless = false; // (theirs, if one of them has none already)
		load.add(wants);
		if (!load.fits()) {
			sayFull();
			return false;
		}
	}
	output->satellite = on;
	return true;
}

PLACE_SDRAM_TEXT __attribute__((noinline)) void routine() {
	static uint32_t ranAt = 0;
	const uint8_t epoch = (bribeSatLinked() != 0) ? static_cast<uint8_t>(bribeSatEpoch()) : 0;
	if ((epoch | satelliteEpoch) == 0 && !pinged) {
		return; // Nobody there
	}
	if (currentSong == nullptr || currentlyAccessingCard != 0) {
		return;
	}
	if (epoch != satelliteEpoch) {
		// An FM-1's been plugged in or pulled out: nothing we sent before counts
		cable = nullptr;
		queued = 0;
		releaseAll();
		queued = 0;
		pinged = false;
		numEarly = 0;
		alignMeasured = 0;
		markOut = false;
		satelliteEpoch = epoch;
		satellite = epoch != 0;
		cutNotesKnown = saidCutNotes = saidNoPlace = false;
		mirrorWanted = mirrorOn = linesWanted = linesOn = false;
		otherVersion = saidOtherVersion = false;
		noPlace = false;
	}
	lookAtLink();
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
	if (otherVersion && !saidOtherVersion) {
		saidOtherVersion = true;
		bribeSatPopupVersion();
	}
	if (!pinged) {
		return;
	}
	sendText();
	if (satellite) {
		mirror();
		sendLines();
	}
	if (now() - ranAt < kRoutinePeriod) {
		return;
	}
	ranAt = now();
	if (now() - pingAt >= 4 * kLinkTimeout) {
		// The computer's gone
		pinged = false;
		queued = 0;
		releaseAll();
		queued = 0;
		return;
	}
	if (satellite) {
		for (Slot& slot : slots) {
			slot.played =
			    slot.played && now() - slot.lastNoteAt < kNoteArrives; // (before the sample timer wraps round)
		}
		if (now() - checkedAt >= kSatelliteCheckPeriod) {
			checkedAt = now();
			checkSatellite();
			tendAllFx();
			checkFull();
		}
		for (Slot& slot : slots) {
			if (slot.owner != nullptr && slot.setupLength > 0) {
				ParamManagerForTimeline* paramManager = knobsOf(*slot.owner);
				if (paramManager != nullptr && paramManager->containsAnyMainParamCollections() && timeForValues(slot)) {
					syncValues(slot, *slot.owner, paramManager);
				}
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
				syncValues(slot, *slot.owner, paramManager);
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
		if (satellite) {
			if (&from != cable || length < 4) {
				return; // Not it
			}
			if (data[3] != kWireVersion || length < kAnswerTracks + kSatelliteSlots) {
				otherVersion = true; // Its tracks play here
				return;
			}
		}
		else if (g_usb_usbmode == USB_HOST) {
			return; // An FM-1's last, as SATELLITE was turned off
		}
		if (!pinged || cable != &from) {
			cable = &from;
			listHash = 0;
			listedAt = now() - kListPeriod;
		}
		pinged = true;
		pingAt = now();
		if (satellite) {
			rowsHeard(data[2]); // (then its version, its load, its second core's, and the notes it's let go early)
			cutNotes = data[6];
			coreLoad = data[4];
			palmThere = (data[5] & 1) != 0; // (0 from those before, and older ones' second core's load, which never
			                                // got here: they have another version)
			mirrorWanted = data[7] == 1;    // (it's on GLO)
			linesWanted = data[7] == 2;     // (SEL)
			if (!cutNotesKnown) {           // (it may have been on, and counting, before this Deluge was)
				cutNotesKnown = true;
				cutNotesSeen = cutNotes;
				cutNotesFrom = now();
			}
		}
		for (int32_t s = 0; s < (satellite ? kSatelliteSlots : kNumSlots); s++) {
			Slot& slot = slots[s];
			const uint8_t has = data[(satellite ? kAnswerTracks : 1) + s];
			if (has == 0) {
				slot.loaded = 0;
			}
			else if (has == slot.generation && slot.loaded != slot.generation && slot.owner != nullptr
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
	lookAtLink();
}

} // namespace deluge::share
