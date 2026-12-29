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

#pragma once

#include "dsp/stereo_sample.h"
#include <array>
#include <cstdint>
#include <span>

class Kit;
class SoundDrum;
class MIDICable;
class Output;
class ParamManagerForTimeline;
class Sound;

/// Glass CPU share: a synth track's voices rendered by the computer on the USB cable, which runs this same Sound and
/// Voice code. It gets the track's preset, notes and param moves as SysEx, and its audio comes back as USB audio,
/// replacing the voices before the sound's effects. While there's no computer, or it isn't ready, the track just
/// renders here. Nothing is saved: the computer picks the tracks.
///
/// Or by an FM-1 with the Bribe Link firmware, on a Deluge that's the USB host ("satellite" below). It gets a track's
/// settings (share_setup.h, which also says which engines it has) instead of its preset. It plays the tracks whose
/// SATELLITE is on (Output::satellite): any synths, 303s and kits, until its channels, rows or voices run out. Unplug
/// it and they carry on here.
namespace deluge::share {

constexpr int32_t kNumSlots = 2; ///< One per stereo input from the host

extern bool anyOwned; ///< Whether any sound is picked for sharing, so that everything else costs one test
/// By Sound::sharePlace less one: nothing of a track the FM-1 plays is moving, and it has every value. It's then left
/// alone until moved() says so, or its turn for a full look comes
constexpr int32_t kSatelliteSlots = 10;           ///< An FM-1's tracks
constexpr int32_t kPlaces = kSatelliteSlots + 32; ///< They, then its kits' rows
extern std::array<bool, kPlaces> steady;
bool ownedSlow(Sound const* sound);
bool activeSlow(Sound const* sound);
bool soundingSlow(Sound const* sound);
void forgetSlow(Sound const* sound);

/// Whether notes for this sound go to the computer (or the FM-1) now
inline bool active(Sound const* sound); // (in sound.h, as is sounding(): they read its sharePlace)
/// Whether the computer has a note of this sound's down, or is still sounding one
inline bool sounding(Sound const* sound);
/// A knob of the sound's has moved, or its automation has changed (ParamCollection::notifyParamModifiedInSomeWay())
inline void moved(Sound const* sound);
/// The song's about to stop being the current one: its tracks give up their places, before its clips are deleted
void songGoing();
/// The sound is being deleted
inline void forget(Sound const* sound);

// For sounds that are active()
void noteOn(Sound& sound, ParamManagerForTimeline* params, int32_t note, int32_t velocity, int32_t channel,
            bool tails); ///< tails: whether there'll be a note off

// For any sound
void noteOff(Sound& sound, int32_t note); ///< note as noteOffPostArpeggiator() has it, with ALL_NOTES_OFF
bool noteHeld(Sound const& sound, int32_t note);
void silence(Sound& sound);

/// Audio routine: sends what's changed on the sound's knobs, and adds the computer's audio for this render
void render(Sound& sound, ParamManagerForTimeline* params, std::span<StereoSample> buffer);

/// Whether it comes back from an FM-1 on one channel, before its pan. Then renderMono(), not render()
bool mono(Sound const* sound);
void renderMono(Sound& sound, ParamManagerForTimeline* params, std::span<q31_t> buffer);

// Output::satelliteOut: tracks that come out of the FM-1's own jack. Its voices, volume and pan do; our effects can't
/// Whether nothing the FM-1 plays of this sound is for our own mix
bool elsewhere(Sound const* sound);
/// For one that's elsewhere(), in place of render() or renderMono(): sends what's changed on its knobs
void renderElsewhere(Sound& sound, ParamManagerForTimeline* params);
/// Its volume, as it'd have it here, its pan and BRUNO106's HPF, which the FM-1 puts on it then
void jackLevels(Sound& sound, ParamManagerForTimeline& params, int32_t postFXVolume, int32_t postReverbVolume,
                int32_t pan, uint8_t hpf, int32_t reverbAmountAdjust);
/// Whether a kit has to work out its volume for that, and the volume
bool kitOnJack(Kit const* kit);
void kitJackLevels(Kit const* kit, int32_t postFXVolume, int32_t postReverbVolume, int32_t pan);

// Effects that the FM-1 does (share_fx.h): crush, EQ and the compressor of a track or a whole kit, and a kit's
// saturation and filters. (A row's are all its business.) Its part then comes in after the last stage that it has done
/// Which stages (FxStage) those are, in the frames of this render before `at`, and from it on
struct FxSplit {
	uint8_t was = 0, is = 0;
	int32_t at = 0;
	bool joins = false; ///< Some are changing hands, or have just now: FxPart::join() has something to do
	[[nodiscard]] bool any() const { return joins || (was | is) != 0; }
};
FxSplit fxSplit(Sound const* sound);
/// ours: whether any of the kit's rows sounded here, in this render
FxSplit kitSplit(Kit const* kit, bool& ours);

/// A track or a kit with any, on its way through its effects here
struct FxPart {
	Sound const* sound;
	Kit const* kit; ///< (one or the other)
	FxSplit split;
	std::span<StereoSample> buffer;
	int32_t const* sidePan; ///< For a track on one channel: its pan. Null: it's in the middle
	bool ours;              ///< There's something in the buffer that was played here, which goes through every stage
	/// The frames that have yet to go through a stage here
	[[nodiscard]] std::span<StereoSample> left(uint8_t stage) const;
	/// A stage is done here again from left()'s first frame, in the middle of a sound: what it remembers is from long
	/// ago
	[[nodiscard]] bool returns(uint8_t stage) const { return !ours && (split.was & ~split.is & stage) != 0; }
	/// Adds the FM-1's part, for the frames where this stage is the last it has done (0: it's done none)
	void add(uint8_t stage) const;
	/// After the last stage: where stages change hands, what comes after it starts from where the sound was. A stage
	/// that's taken over in the middle of a note can't know all of what the other had heard of it
	void join() const;
};
/// Before a track's FxPart, in place of render() or renderMono(): sends what's changed on its knobs
void partBegins(Sound& sound, ParamManagerForTimeline* params);
/// Whether the FM-1 has any effects of a kit's, and what it does to its volume, for its compressor
bool kitHasFx(Kit const* kit);
void kitVolumes(Kit const* kit, int32_t postFXVolume, int32_t postReverbVolume, int32_t reverbSendAmount, int32_t pan);

// The FM-1's kits: up to 32 drum voice rows of up to ten, played and mixed there
/// A row of it is choked (SoundDrum::choke())
void choke(Sound& sound);
/// Before a kit's rows render
void kitBegins(Kit const* kit);
/// Whether there's nothing of a row's in the kit's own buffer: it sounds with the FM-1's other plain kits
/// (addTogether())
bool rowElsewhere(SoundDrum const& sound);
/// After the song's tracks: adds the kits the FM-1 has mixed into one, and any reverb sends that haven't been yet
void addTogether(std::span<StereoSample> song, int32_t* reverbBuffer);
/// Whether a row needn't render this time: it's the FM-1's, and either nothing of it has moved, or its knobs aren't
/// being looked at in this render and nothing of it moves by itself. What has moved keeps till it next renders (at most
/// kSatelliteValuePeriod on, or kFullLook of those if nothing said so)
bool rowMayWait(SoundDrum const& sound, int32_t sideChainHitPending);
/// Sound::render() for one of its rows: its levels, as it would have used them. lfo: an LFO of ours is patched
void rowRender(Sound& sound, ParamManagerForTimeline* params, int32_t postFXVolume, int32_t postReverbVolume,
               int32_t reverbSendAmount, bool lfo);
/// After a kit's rows: adds the FM-1's mix of its own and the reverb send. True if it's sounding
bool kitRender(Kit const* kit, std::span<StereoSample> buffer, int32_t* reverbBuffer, int32_t reverbAmountAdjust);
/// A sidechain hit from a note sent to the FM-1: when its sound comes back
void sideChainHit(int32_t level);
/// The audio engine, before each render: the sidechain hits whose sound is back from the FM-1 now, and the notes to
/// send it ahead (share_ahead.h)
void beforeRender(int32_t numSamples);
/// Samples from an event to its sound coming back from the FM-1
int32_t delay();
/// PLAY, before anything starts: if the FM-1 plays any of the song's tracks, sends it their first notes and waits
/// (about 11 ms) until they can sound, so that everything starts together. pos: where the song starts
void waitToStart(int32_t pos);
/// Once it has started
void started();

/// SATELLITE, a synth track's or a whole kit's: whether to offer it (an FM-1's here and can play it, or it's on
/// already)
bool satelliteOffered(Output* output);
/// Turns it on or off. False, with a popup, if the FM-1 has no place left: then it stays off
bool setSatellite(Output* output, bool on);

/// Main loop: looks after the link
void routine();
/// A 03 30 message from the computer, data starting at its command. May arrive during an SD card access
void received(MIDICable& cable, uint8_t const* data, int32_t length);

} // namespace deluge::share
