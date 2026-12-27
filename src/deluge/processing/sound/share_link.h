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
/// SATELLITE is on (Output::satellite): one kit, one 303 and two synths. Unplug it and they carry on here.
namespace deluge::share {

constexpr int32_t kNumSlots = 2; ///< One per stereo input from the host

extern bool anyOwned; ///< Whether any sound is picked for sharing, so that everything else costs one test
bool ownedSlow(Sound const* sound);
bool activeSlow(Sound const* sound);
bool soundingSlow(Sound const* sound);
void forgetSlow(Sound const* sound);

/// Whether notes for this sound go to the computer (or the FM-1) now
inline bool active(Sound const* sound); // (in sound.h, as is sounding(): they read its sharePlace)
/// Whether the computer has a note of this sound's down, or is still sounding one
inline bool sounding(Sound const* sound);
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

/// A bit for each of the FM-1's audio parts a track's voices come in on
uint32_t satelliteParts();

// The FM-1's kit (an FM-1 with kit channels): the plain TRIBE rows of one kit, played and mixed there
/// A row of it is choked (SoundDrum::choke())
void choke(Sound& sound);
/// Before a kit's rows render
void kitBegins(Kit const* kit);
/// Whether a row needn't render this time: it's the FM-1's, its knobs aren't being looked at in this render, and nothing
/// of it moves by itself. Anything that has moved keeps till it next renders (at most kSatelliteValuePeriod on)
bool rowMayWait(SoundDrum const& sound, int32_t sideChainHitPending);
/// Sound::render() for one of its rows: its levels, as it would have used them. lfo: an LFO of ours is patched
void rowRender(Sound& sound, ParamManagerForTimeline* params, int32_t postFXVolume, int32_t postReverbVolume,
               int32_t reverbSendAmount, bool lfo);
/// After the kit's rows: adds the FM-1's mix and reverb send. True if anything was added
bool kitRender(Kit const* kit, std::span<StereoSample> buffer, int32_t* reverbBuffer, int32_t reverbAmountAdjust);
/// A sidechain hit from a note sent to the FM-1: when its sound comes back
void sideChainHit(int32_t level);
/// The audio engine, before each render: the sidechain hits whose sound is back from the FM-1 now, and the notes to send
/// it ahead (share_ahead.h)
void beforeRender(int32_t numSamples);
/// Samples from an event to its sound coming back from the FM-1
int32_t delay();
/// PLAY, before anything starts: if the FM-1 plays any of the song's tracks, sends it their first notes and waits (about
/// 11 ms) until they can sound, so that everything starts together. pos: where the song starts
void waitToStart(int32_t pos);
/// Once it has started
void started();

/// SATELLITE, a synth track's or a whole kit's: whether to offer it (an FM-1's here and can play it, or it's on already)
bool satelliteOffered(Output* output);
/// Turns it on or off. False, with a popup, if the FM-1 has no place left: then it stays off
bool setSatellite(Output* output, bool on);

/// Main loop: looks after the link
void routine();
/// A 03 30 message from the computer, data starting at its command. May arrive during an SD card access
void received(MIDICable& cable, uint8_t const* data, int32_t length);

} // namespace deluge::share
