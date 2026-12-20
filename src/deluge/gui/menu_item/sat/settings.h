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
#include "gui/l10n/l10n.h"
#include "gui/menu_item/selection.h"
#include "gui/menu_item/submenu.h"
#include "gui/ui/sound_editor.h"
#include "processing/sound/sat_link.h"
#include "processing/sound/sound.h"

// SYNTH MODE SAT's settings. Both are read back from the sound and applied on every turn, so a page that re-reads its
// items as it draws (OLED's horizontal menus) shows what was picked
namespace deluge::gui::menu_item::satellite {

inline bool isSat(ModControllableAudio* modControllable) {
	return modControllable != nullptr && static_cast<Sound*>(modControllable)->isSat();
}

/// Which of the FM-1's patches
class Patch final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override {
		const deluge::sat::State* state = soundEditor.currentSound->sat();
		this->setValue((state != nullptr) ? state->patch() : 0);
	}
	void writeCurrentValue() override {
		if (deluge::sat::State* state = soundEditor.currentSound->sat()) {
			state->setPatch(this->getValue());
		}
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		deluge::vector<std::string_view> options;
		options.reserve(deluge::sat::kNumPatches);
		for (int32_t i = 0; i < deluge::sat::kNumPatches; i++) {
			options.push_back(deluge::sat::patchName(i));
		}
		return options;
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		(void)whichThing;
		return isSat(modControllable);
	}
};

/// Which of the FM-1's four parts
class Part final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override {
		deluge::sat::State* state = soundEditor.currentSound->sat();
		this->setValue((state != nullptr) ? state->part() : 0);
	}
	void writeCurrentValue() override {
		if (deluge::sat::State* state = soundEditor.currentSound->sat()) {
			state->setPart(this->getValue());
		}
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		return {"1", "2", "3", "4"};
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		(void)whichThing;
		return isSat(modControllable);
	}
};

class Menu final : public Submenu {
public:
	using Submenu::Submenu;
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		(void)whichThing;
		return isSat(modControllable);
	}
};

} // namespace deluge::gui::menu_item::satellite
