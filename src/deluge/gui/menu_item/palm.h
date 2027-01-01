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

#include "gui/menu_item/unpatched_param.h"
#include "gui/ui/sound_editor.h"
#include "hid/display/oled.h"
#include "processing/sound/sound.h"
#include <algorithm>

namespace deluge::gui::menu_item {

/// PALM: 0 (muted) to 50 (open, the patch as it is), then one click further, OFF: the same to hear, and no work for the
/// CPU. Turned down from there it's on. A knob learned to it switches it on too (Sound::learnKnob()).
class PalmParam final : public UnpatchedParam {
public:
	using UnpatchedParam::UnpatchedParam;

	/// Synths only, the 303 among them
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return static_cast<Sound*>(modControllable)->hasPalm();
	}

	void readCurrentValue() override {
		if (soundEditor.currentSound->palmOn) {
			UnpatchedParam::readCurrentValue();
		}
		else {
			setValue(kOff);
		}
	}

	void selectEncoderAction(int32_t offset) override {
		const int32_t before = getValue();
		setValue(std::clamp<int32_t>(before + offset, kMinMenuValue, kOff));
		if (getValue() == kOff && before == kOff) {
			return; // At the end already
		}
		Number::selectEncoderAction(offset);
	}

	void writeCurrentValue() override {
		const bool on = !isOff();
		if (!on) {
			setValue(kMaxMenuValue); // Its param goes to the top with it, where a knob on it then starts from
		}
		UnpatchedParam::writeCurrentValue();
		if (!on) {
			setValue(kOff);
		}
		soundEditor.currentSound->palmOn = on; // (After the param: turned down, that switches it on by itself)
	}

	void learnKnob(MIDICable* cable, int32_t whichKnob, int32_t modKnobMode, int32_t midiChannel) override {
		UnpatchedParam::learnKnob(cable, whichKnob, modKnobMode, midiChannel);
		readValueAgain(); // It's on now
	}

	void getNotificationValue(StringBuf& value) override {
		if (isOff()) {
			value.append(l10n::get(l10n::String::STRING_FOR_OFF));
		}
		else {
			UnpatchedParam::getNotificationValue(value);
		}
	}

protected:
	void drawValue() override {
		if (isOff()) {
			display->setText(l10n::get(l10n::String::STRING_FOR_OFF));
		}
		else {
			UnpatchedParam::drawValue();
		}
	}

	void drawPixelsForOled() override {
		if (!isOff()) {
			UnpatchedParam::drawPixelsForOled();
			return;
		}
		auto& image = hid::display::OLED::main;
		image.drawStringCentred(l10n::get(l10n::String::STRING_FOR_OFF), OLED_MAIN_TOPMOST_PIXEL + 15, kTextBigSpacingX,
		                        kTextBigSizeY);
		image.drawStringCentred(l10n::get(l10n::String::STRING_FOR_PALM_HINT), OLED_MAIN_TOPMOST_PIXEL + 32,
		                        kTextSpacingX, kTextSpacingY);
	}

private:
	static constexpr int32_t kOff = kMaxMenuValue + 1;
	[[nodiscard]] bool isOff() { return getValue() == kOff; }
};

} // namespace deluge::gui::menu_item
