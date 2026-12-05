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
#include "gui/menu_item/selection.h"
#include "gui/menu_item/toggle.h"
#include "gui/ui/sound_editor.h"
#include "gui/views/link_clips.h"
#include "hid/display/display.h"
#include "model/output.h"
#include "processing/sound/sound_drum.h"

extern Output* getCurrentOutput();
class Clip;
extern Clip* getCurrentClip();

namespace deluge::gui::menu_item {

/// LINK CLIPS, in a track's or kit's own menu: the menu way to what AFFECT ENTIRE + CLIP does (see link_clips.h). On
/// a kit it links the kit's own settings and the rows that follow it
class LinkClips final : public Toggle {
public:
	using Toggle::Toggle;
	void readCurrentValue() override {
		Output* output = getCurrentOutput();
		this->setValue(output != nullptr && output->linkClips);
	}
	void writeCurrentValue() override { deluge::link_clips::setLinked(getCurrentOutput(), this->getValue(), false); }
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return getCurrentClip() != nullptr && getCurrentOutput() != nullptr;
	}
};

/// LINK in a kit row's menu: KIT (follow the kit's LINK), LINK (always) or EXCL (never: this row stays per clip)
class LinkClipsRow final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override {
		Drum* drum = row();
		this->setValue(drum != nullptr ? static_cast<int32_t>(drum->rowLink) : 0);
	}
	void writeCurrentValue() override {
		deluge::link_clips::setRowLink(row(), static_cast<Drum::RowLink>(this->getValue()), false);
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return getCurrentClip() != nullptr && row() != nullptr;
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		if (optType == OptType::SHORT || !display->haveOLED()) {
			return {"KIT", "LINK", "EXCL"};
		}
		return {"Follow kit", "Link", "Exclude"};
	}

private:
	static Drum* row() {
		if (!soundEditor.editingKitRow() || soundEditor.currentSound == nullptr) {
			return nullptr;
		}
		return static_cast<SoundDrum*>(soundEditor.currentSound);
	}
};

} // namespace deluge::gui::menu_item
