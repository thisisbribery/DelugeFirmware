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

#pragma once

#include "gui/colour/rgb.h"
#include <cstdint>

/// Bribeluge's pink acid smiley on the pads. At boot it forms and explodes outward once. As the SMILEY screensaver it
/// loops: forms, explodes, the debris drifts back together, slow and dim.
///
/// While it runs it overrides what the pads show (PadLEDs sends its frame instead of the UI's image), so the UIs keep
/// drawing into the image underneath and nothing needs restoring when it stops. Any pad or button press stops it, and
/// that press and its release go nowhere else.
namespace deluge::hid::pad_smiley {

/// Play the boot animation once
void startBoot();

/// Start the screensaver loop
void startLoop();

/// Stop whatever is showing and give the pads back to the UI
void stop();

/// Whether the smiley owns the pads right now
[[nodiscard]] bool active();

/// The colour of a main pad (x 0-15) or sidebar pad (x 16-17) in the current frame
[[nodiscard]] RGB pixel(int32_t x, int32_t y);

/// Dispatched from UITimerManager on TimerName::PAD_SMILEY: draw and send the next frame
void timerEvent();

/// A pad or button edge came in. Returns true if the smiley takes it: a press while it shows stops it, and that
/// press's release is taken too.
[[nodiscard]] bool takeInput(bool press);

/// The PIC says nothing is held: stop waiting for a release
void noPressesHappening();

} // namespace deluge::hid::pad_smiley
