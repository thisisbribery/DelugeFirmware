/*
 * Copyright (c) 2014-2023 Synthstrom Audible Limited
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
#include "dsp/oscillators/chip.h"
#include "gui/menu_item/formatted_title.h"
#include "gui/menu_item/source/patched_param.h"
#include "gui/ui/sound_editor.h"
#include "hid/display/display.h"
#include "hid/display/oled.h"
#include "processing/sound/sound.h"

namespace deluge::gui::menu_item::osc::source {
class WaveIndex final : public menu_item::source::PatchedParam, public FormattedTitle {
public:
	WaveIndex(l10n::String name, l10n::String title_format_str, int32_t newP, uint8_t source_id)
	    : PatchedParam(name, newP, source_id), FormattedTitle(title_format_str, source_id + 1) {}

	/// On a BRIBERSAW osc this param is its DETUNE
	[[nodiscard]] bool isBribersaw() const {
		return soundEditor.currentSound != nullptr
		       && soundEditor.currentSound->sources[source_id_].oscType == OscType::BRIBERSAW;
	}

	/// On a CHIP osc it picks the wave: WAVE
	[[nodiscard]] bool isChip() const {
		return soundEditor.currentSound != nullptr && soundEditor.currentSound->getSynthMode() != SynthMode::FM
		       && soundEditor.currentSound->sources[source_id_].oscType == OscType::CHIP;
	}

	[[nodiscard]] std::string_view getTitle() const override {
		return isBribersaw() ? l10n::getView(l10n::String::STRING_FOR_BRIBERSAW_DETUNE)
		       : isChip()    ? l10n::getView(l10n::String::STRING_FOR_CHIP_WAVE)
		                     : FormattedTitle::title();
	}
	[[nodiscard]] std::string_view getName() const override {
		return isBribersaw() ? l10n::getView(l10n::String::STRING_FOR_BRIBERSAW_DETUNE)
		       : isChip()    ? l10n::getView(l10n::String::STRING_FOR_CHIP_WAVE)
		                     : PatchedParam::getName();
	}

	/// CHIP: the wave the value picks (the menu's 0 to 50 is the param's whole range)
	[[nodiscard]] const char* chipWaveName(bool oled) {
		const auto model = static_cast<dsp::Chip::Model>(soundEditor.currentSound->sources[source_id_].chipModel);
		const int32_t count = dsp::Chip::numWaves(model);
		const int32_t wave = std::min<int32_t>(this->getValue() * count / 50, count - 1);
		return dsp::Chip::waveName(model, wave, oled);
	}
	void drawValue() override {
		if (isChip()) {
			display->setText(chipWaveName(false), false, shouldDrawDotOnName());
			return;
		}
		PatchedParam::drawValue();
	}
	void drawPixelsForOled() override {
		if (isChip()) {
			hid::display::OLED::main.drawStringCentred(chipWaveName(true), 18 + OLED_MAIN_TOPMOST_PIXEL,
			                                           kTextBigSpacingX, kTextBigSizeY);
			return;
		}
		PatchedParam::drawPixelsForOled();
	}
	void getNotificationValue(StringBuf& value) override {
		if (isChip()) {
			value.append(chipWaveName(display->haveOLED()));
			return;
		}
		PatchedParam::getNotificationValue(value);
	}

	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		const auto sound = static_cast<Sound*>(modControllable);
		auto& source = sound->sources[source_id_];
		if (sound->getSynthMode() == SynthMode::FM) {
			return false;
		}
		return source.oscType == OscType::BRIBERSAW || source.oscType == OscType::CHIP
		       || (source.oscType == OscType::WAVETABLE && source.hasAtLeastOneAudioFileLoaded());
	}

	[[nodiscard]] RenderingStyle getRenderingStyle() const override { return SLIDER; }
};
} // namespace deluge::gui::menu_item::osc::source
