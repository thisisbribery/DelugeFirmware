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
#include "definitions_cxx.hpp"
#include "gui/l10n/l10n.h"
#include "gui/l10n/strings.h"
#include "gui/menu_item/integer.h"
#include "gui/menu_item/selection.h"
#include "gui/menu_item/submenu.h"
#include "hid/display/display.h"
#include "hid/display/screensaver.h"
#include "storage/flash_storage.h"

namespace deluge::gui::menu_item::defaults {

/// @brief Picks what the screensaver shows: off, blank, the starscape, the rain, or the pad smiley.
///
/// On 7SEG only OFF and SMILEY mean anything, so it offers just those two; any other saved mode shows as SMILEY there
/// (Screensaver treats it as SMILEY on 7SEG too).
///
/// @note Suffixed ...Menu to avoid colliding with the global ScreensaverMode enum.
class ScreensaverModeMenu final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override {
		if (display->haveOLED()) {
			this->setValue(FlashStorage::screensaverMode);
		}
		else {
			this->setValue(FlashStorage::screensaverMode == ::ScreensaverMode::OFF ? 0 : 1);
		}
	}
	void writeCurrentValue() override {
		if (display->haveOLED()) {
			FlashStorage::screensaverMode = this->getValue<::ScreensaverMode>();
		}
		else {
			FlashStorage::screensaverMode =
			    (this->getValue() == 0) ? ::ScreensaverMode::OFF : ::ScreensaverMode::SMILEY;
		}
		hid::display::Screensaver::settingsChanged();
	}
	/// @warning On OLED the returned strings must stay in ScreensaverMode enum order (OFF, BLANK, STARSCAPE, DELUGE,
	///          SMILEY): Selection maps the chosen option's index directly onto the enum value.
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		if (!display->haveOLED()) {
			return {l10n::getView(l10n::String::STRING_FOR_OFF),
			        l10n::getView(l10n::String::STRING_FOR_SCREENSAVER_MODE_SMILEY)};
		}
		return {l10n::getView(l10n::String::STRING_FOR_OFF),
		        l10n::getView(l10n::String::STRING_FOR_SCREENSAVER_MODE_BLANK),
		        l10n::getView(l10n::String::STRING_FOR_SCREENSAVER_MODE_STARSCAPE),
		        l10n::getView(l10n::String::STRING_FOR_SCREENSAVER_MODE_DELUGE),
		        l10n::getView(l10n::String::STRING_FOR_SCREENSAVER_MODE_SMILEY)};
	}
};

/// @brief Sets the number of minutes without physical input before the screensaver appears.
class ScreensaverTimeout final : public Integer {
public:
	using Integer::Integer;
	[[nodiscard]] int32_t getMinValue() const override { return kMinScreensaverTimeoutMinutes; }
	[[nodiscard]] int32_t getMaxValue() const override { return kMaxScreensaverTimeoutMinutes; }
	void readCurrentValue() override { this->setValue(FlashStorage::screensaverTimeoutMinutes); }
	void writeCurrentValue() override {
		FlashStorage::screensaverTimeoutMinutes = this->getValue();
		hid::display::Screensaver::settingsChanged();
	}
	const char* getUnit() override { return " MIN"; }
};

/// @brief Holds the screensaver settings. Shown on 7SEG too, for the pad smiley.
class ScreensaverSubmenu final : public Submenu {
public:
	using Submenu::Submenu;
};

} // namespace deluge::gui::menu_item::defaults
