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
// AUTOSLICE: split osc 1's sample into even slices that Custom 2 picks (per step by holding it). Second layer of the
// pulse width pad on a sample row. Changes live, while playing; nothing is written to the card.
#pragma once
#include "gui/menu_item/horizontal_menu.h"
#include "gui/menu_item/integer.h"
#include "gui/menu_item/sample/utils.h"
#include "gui/ui/sound_editor.h"
#include "gui/views/view.h"
#include "hid/display/display.h"
#include "modulation/params/param.h"
#include "processing/sample_slices.h"
#include "processing/sound/sound.h"
#include <algorithm>
#include <cstdio>

namespace deluge::gui::menu_item::sample {

class Slices final : public IntegerWithOff {
public:
	Slices(l10n::String name, uint8_t source_id) : IntegerWithOff(name), source_id_{source_id} {}

	bool isRelevant(ModControllableAudio* modControllable, int32_t) const override {
		return source_id_ == 0 && isSampleModeSample(modControllable, source_id_);
	}

	[[nodiscard]] int32_t getMaxValue() const override { return slices::kMaxSlices; }
	[[nodiscard]] int32_t getMinValue() const override { return 0; }

	// The pick waits for SELECT. On OLED the horizontal menu re-reads every item each time it draws, so the reading
	// keeps an unconfirmed pick (on this sound, while SLICES has the focus) or the redraw would put it back to OFF
	void readCurrentValue() override {
		if (pending_ && pendingSound_ == soundEditor.currentSound && (parent == nullptr || focusedOnPage())) {
			return;
		}
		pending_ = false;
		setValue(soundEditor.currentSound->sources[source_id_].sliceCount);
	}

	// Opening or focusing SLICES starts from what the row has: a pick left without SELECT is dropped. A horizontal
	// menu also refocuses the item straight after each turn (HorizontalMenu::selectEncoderAction) and as it redraws:
	// those keep it
	MenuPermission checkPermissionToBeginSession(ModControllableAudio* modControllable, int32_t whichThing,
	                                             ::MultiRange** currentRange) override {
		if (!justTurned_ && !focusedOnPage()) {
			pending_ = false;
		}
		justTurned_ = false;
		return IntegerWithOff::checkPermissionToBeginSession(modControllable, whichThing, currentRange);
	}
	void beginSession(MenuItem* navigatedBackwardFrom) override {
		pending_ = justTurned_ = false;
		IntegerWithOff::beginSession(navigatedBackwardFrom);
	}

	// OFF, then 2 to 64. The first click up from OFF lands on 16
	void selectEncoderAction(int32_t offset) override {
		int32_t current = getValue();
		int32_t target = current + offset;
		if (current == 0 && offset > 0) {
			target = slices::kDefaultSlices;
		}
		else if (target == 1) {
			target = (offset > 0) ? 2 : 0;
		}
		target = std::clamp<int32_t>(target, 0, slices::kMaxSlices);
		// Marked before the turn: on OLED it redraws (re-reading this) before returning
		pending_ = justTurned_ = true;
		pendingSound_ = soundEditor.currentSound;
		IntegerWithOff::selectEncoderAction(target - current);
	}

	// Turning only picks the number; nothing changes until SELECT confirms it (BACK leaves the slicing as it was)
	void writeCurrentValue() override {}

	MenuItem* selectButtonPress() override {
		apply();
		pending_ = justTurned_ = false;
		if (getValue() == 0) {
			display->displayPopup(l10n::get(l10n::String::STRING_FOR_DISABLED));
		}
		else {
			char buffer[16];
			snprintf(buffer, sizeof(buffer), display->haveOLED() ? "%d slices" : "%d", static_cast<int>(getValue()));
			display->displayPopup(buffer);
		}
		return nullptr; // back out of the menu
	}

private:
	/// On an OLED page, whether SLICES has the focus. The osc pages are grouped into one long menu, and then only the
	/// outermost one knows which item that is: the page's own is left where it was
	[[nodiscard]] bool focusedOnPage() const {
		HorizontalMenu const* menu = parent;
		while (menu != nullptr && menu->parent != nullptr) {
			menu = menu->parent;
		}
		return menu != nullptr && menu->getCurrentItem() == this;
	}

	void apply() {
		Sound* sound = soundEditor.currentSound;
		bool wasSliced = sound->sources[source_id_].isSliced();
		sound->sources[source_id_].setSliceCount(getValue());
		bool nowSliced = sound->sources[source_id_].isSliced();
		if (wasSliced != nowSliced) {
			setSliceKnob(sound, nowSliced);
		}
	}

public:
	/// While sliced: Custom 2 picks the slice, Custom 1 is pitch (a kit row's already is) and Custom 3 moves slice
	/// starts (whatever it's mapped to, see View::sliceKnobTurned()). Back to their usual jobs when slicing goes off
	static void setSliceKnob(Sound* sound, bool sliced) {
		namespace params = deluge::modulation::params;
		if (sliced) {
			sound->modKnobs[7][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_OSC_A_START_OFFSET);
			sound->modKnobs[6][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_PITCH_ADJUST);
		}
		else {
			sound->modKnobs[7][1].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START
			                                                         + params::UNPATCHED_SAMPLE_RATE_REDUCTION);
			if (!sound->isDrum()) {
				sound->modKnobs[6][0].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START
				                                                         + params::UNPATCHED_PORTAMENTO);
			}
		}
		view.setKnobIndicatorLevels();
		view.setModLedStates();
	}

private:
	uint8_t source_id_;
	bool pending_ = false;          ///< The value is a pick not yet confirmed with SELECT
	bool justTurned_ = false;       ///< Just turned: the horizontal menu's refocus that follows keeps the pick
	Sound* pendingSound_ = nullptr; ///< The sound it was picked on
};

} // namespace deluge::gui::menu_item::sample
