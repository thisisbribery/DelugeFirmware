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

#pragma once

#include "modulation/params/param.h"
#include "util/containers.h"
#include <array>
#include <cstdint>

class Output;
class SoundDrum;

// What a song keeps for its scenes (see gui/views/scenes.h). Eight scenes, each a short list of locks: one setting on
// one track (or one sound row of a kit, or the song's own master FX) and the value the scene holds it at. Nothing else
// is stored: a setting no scene has locked is left alone.
namespace deluge::scenes {

constexpr int32_t kNumScenes = 8;
constexpr int32_t kFaderMax = 127; ///< Fader fully on scene B. 0 is fully on scene A
constexpr int8_t kNoScene = -1;
constexpr size_t kMaxLocksPerScene = 128;

struct Lock {
	Output* output;  ///< The track. nullptr: the song's own master FX
	SoundDrum* drum; ///< One sound row of a kit, else nullptr
	int32_t paramId;
	int32_t value;
	modulation::params::Kind kind;
	int16_t fileTrack; ///< Read from the song file, until the song has loaded and they can be found
	int16_t fileRow;
};

struct SongScenes {
	std::array<deluge::vector<Lock>, kNumScenes> locks;
	int8_t a = kNoScene; ///< The scene on the fader's left end
	int8_t b = kNoScene; ///< The scene on the fader's right end
	uint8_t fader = 0;
	bool modeOn = false; ///< Song view shows the scene pads and the top gold knob is the fader
	bool mutedA = false;
	bool mutedB = false;
	bool forcedAffectEntire = false; ///< Scene mode turned song view's AFFECT ENTIRE on, and turns it off again
	bool editB = false; ///< The end last pressed: the scene a clip's AFFECT ENTIRE locks into, wherever the fader is
	bool unresolved = false; ///< Just read from a file: the locks still hold track numbers, not tracks

	[[nodiscard]] bool hasLocks() const {
		for (auto const& scene : locks) {
			if (!scene.empty()) {
				return true;
			}
		}
		return false;
	}
};

} // namespace deluge::scenes
