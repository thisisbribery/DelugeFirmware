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
class Sound;

/// What an FM-1 running the Bribe Link firmware needs to play a sound's voices, its knobs aside. It can't read a preset
/// as the computer does, so it gets the settings its one voice (BRUNO106) uses. fmini-1's bribe_voice.cpp reads this
namespace deluge::share {

constexpr uint8_t kSetupVersion = 1;
constexpr int32_t kSetupFixed = 41;
constexpr int32_t kSetupCables = 32;
constexpr int32_t kSetupCable = 6;
constexpr int32_t kSetupMost = kSetupFixed + kSetupCables * kSetupCable;
constexpr int32_t kSetupUnison = 4; ///< Its oscillators are shared between the voices

/// Writes the settings, all bytes under 128. Returns how many bytes, 0 if the FM-1 can't play this sound
int32_t writeSetup(Sound& sound, ParamManagerForTimeline* paramManager, bool arpOn, uint8_t generation, uint8_t* out);
/// A kit row's, for a row on a TRIBE voice with no effects of its own: bytes 37 to 39 are its TRIBE voice (plus one),
/// crush and punch. 0 if the FM-1 can't play it, and the row plays here
int32_t writeRowSetup(Sound& sound, ParamManagerForTimeline* paramManager, uint8_t generation, uint8_t* out);
/// Whether the FM-1 can play a kit row (as writeRowSetup() would give it settings)
bool canPlayRow(Sound& sound, ParamManagerForTimeline* paramManager);

} // namespace deluge::share
