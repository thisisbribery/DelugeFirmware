/*
 * Copyright © 2026 thisisbribery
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

#include "gui/l10n/language.h"
#include "hid/display/display.h"
#include "model/settings/runtime_feature_settings.h"

namespace deluge::l10n {

/// Community Features > 7SEG text = SCROLL, on a 7SEG display (real or emulated): menus show full names
inline bool sevenSegFullText() {
	return display->have7SEG()
	       && runtimeFeatureSettings.get(RuntimeFeatureSettingType::SevenSegText)
	              == RuntimeFeatureStateSevenSegText::Scroll;
}

/// While one of these is alive and full text is on, string lookups give the full (OLED) English text instead of the
/// 4-letter 7SEG text. The views it hands out stay valid afterwards: they point into the built-in tables.
class FullTextLookup {
public:
	FullTextLookup() : saved_(chosenLanguage), on_(sevenSegFullText()) {
		if (on_) {
			chosenLanguage = &built_in::english;
		}
	}
	~FullTextLookup() {
		if (on_) {
			chosenLanguage = saved_;
		}
	}
	FullTextLookup(const FullTextLookup&) = delete;
	FullTextLookup& operator=(const FullTextLookup&) = delete;

	[[nodiscard]] bool on() const { return on_; }

private:
	const Language* saved_;
	bool on_;
};

} // namespace deluge::l10n
