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

#include <cstdint>

class ParamManagerForTimeline;
class PatchCableSet;
class Sound;

/// What an FM-1 running the Bribe Link firmware needs to play a sound's voices, its knobs aside. It can't read a preset
/// as the computer does, so it gets the settings its engines use. fmini-1's bribe_voice.cpp reads this
namespace deluge::share {

constexpr uint8_t kSetupVersion = 4; ///< 4: the Deluge's own synths too (SUBTRACTIVE, FM, RING MOD)
constexpr int32_t kSetupFixed = 45;
constexpr int32_t kSetupEngine = 96; ///< More than an engine's settings (drum_synth::Patch::NUM_PARAMS)
constexpr int32_t kSetupVoiceAt =
    37; ///< Which of the FM-1's ways plays it: 0 BRUNO106's own, 1 to 8 a TRIBE row's, 9 any
constexpr uint8_t kSetupAnyVoice = 9;
constexpr uint8_t kSetupBribersaw = 10; ///< Oscs, not an engine. Instead of an engine's settings, kSetupSaws bytes: for
                                        ///< osc 1 and 2 each DENSITY (0: osc 2 isn't one), WIDTH, SUB, SUB SHAPE and
                                        ///< RETRIG PHASE, then osc 2's transpose and tuning
constexpr int32_t kSetupSaws = 25;
constexpr uint8_t kSetupStock = 11; ///< SUBTRACTIVE, FM or RING MOD: which and its flags, each osc's type, BRIBERSAW
                                    ///< settings and RETRIG PHASE, osc 2's transpose and tuning, and each modulator's
                                    ///< with its RETRIG PHASE
constexpr int32_t kSetupStockBytes = 52;
constexpr int32_t kSetupDx = 148; ///< After those, for each osc that's a DX7: its patch without its name, then OP
                                  ///< switches, ENGINE MODE and RANDOM DETUNE
constexpr int32_t kSetupDxCables[3] = {32, 19, 7}; ///< The cables that fit beside so many of them
constexpr int32_t kSetupCables = 32;
constexpr int32_t kSetupCable = 6;
constexpr int32_t kSetupDriveCables = 3; ///< ... and beside saturation: so many fewer
constexpr int32_t kSetupMost = 440;      ///< As much as the FM-1 reads (BRIBE_SETUP_MOST)
static_assert(kSetupFixed + kSetupEngine + kSetupCables * kSetupCable <= kSetupMost);
constexpr uint8_t kSetupSentLfo = 7; ///< A global LFO's wave: it's sent as it moves (sentSources())
constexpr int32_t kSetupUnison = 8;  ///< Its oscillators are shared between the voices

/// Writes the settings, all bytes under 128. Returns how many bytes, 0 if the FM-1 can't play this sound
/// any: BRUNO106 too on the way every engine has (it has the HPF and FEEDBACK), as a track that's been there stays
int32_t writeSetup(Sound& sound, ParamManagerForTimeline* paramManager, bool arpOn, uint8_t generation, uint8_t* out,
                   bool any);
/// The 303's
int32_t write303Setup(Sound& sound, ParamManagerForTimeline* paramManager, uint8_t generation, uint8_t* out);
/// Which of the sources that a sound's voices share are worked out here and sent as they move, a bit each in
/// PatchSource's order: a global LFO whose rate has a cable, and the sidechain, where a voice hears it
uint32_t sentSources(PatchCableSet const& cables);
/// Whether its voices pan themselves, so that it needs two channels
bool needsStereo(Sound& sound, ParamManagerForTimeline* paramManager);
/// A kit row's, for a row on a drum engine it has, with no effects of its own: bytes 37 to 39 are its TRIBE voice
/// (plus one), crush and punch. 0 if the FM-1 can't play it, and the row plays here
int32_t writeRowSetup(Sound& sound, ParamManagerForTimeline* paramManager, uint8_t generation, uint8_t* out);
/// Whether the FM-1 can play a kit row (as writeRowSetup() would give it settings)
bool canPlayRow(Sound& sound, ParamManagerForTimeline* paramManager);

} // namespace deluge::share
