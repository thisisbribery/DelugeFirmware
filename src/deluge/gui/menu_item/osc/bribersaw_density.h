/*
 * Copyright (c) 2026 thisisbribery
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
#include "dsp/oscillators/bribersaw.h"
#include "gui/menu_item/integer.h"
#include "gui/ui/sound_editor.h"
#include "processing/sound/sound.h"

namespace deluge::gui::menu_item::osc {
/// BRIBERSAW's DENSITY: how many saws, 1 to 9
class BribersawDensity final : public Integer {
public:
	BribersawDensity(l10n::String name, uint8_t source_id) : Integer(name), source_id_(source_id) {}

	[[nodiscard]] int32_t getMinValue() const override { return 1; }
	[[nodiscard]] int32_t getMaxValue() const override { return dsp::Bribersaw::kMaxSaws; }

	void readCurrentValue() override { setValue(soundEditor.currentSound->sources[source_id_].bsDensity); }
	void writeCurrentValue() override {
		soundEditor.currentSound->sources[source_id_].bsDensity = static_cast<uint8_t>(getValue());
	}

	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		const auto sound = static_cast<Sound*>(modControllable);
		return sound->getSynthMode() != SynthMode::FM && sound->sources[source_id_].oscType == OscType::BRIBERSAW;
	}

private:
	uint8_t source_id_;
};
} // namespace deluge::gui::menu_item::osc
