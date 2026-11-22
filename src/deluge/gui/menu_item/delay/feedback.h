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

#include "gui/menu_item/delay/amount_unpatched.h"
#include "gui/ui/sound_editor.h"
#include "model/mod_controllable/mod_controllable_audio.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"

namespace deluge::gui::menu_item::delay {

/// Delay feedback, separate from the amount. Same scale: past 24 it runs away.
class Feedback final : public Amount_Unpatched {
public:
	using Amount_Unpatched::Amount_Unpatched;

	void getColumnLabel(StringBuf& label) override { label.append(l10n::get(l10n::String::STRING_FOR_FEEDBACK_SHORT)); }

	/// An older song's feedback follows its amount until it's set, so show the amount: turning it then carries on
	/// from what is heard
	void readCurrentValue() override {
		namespace params = deluge::modulation::params;
		ParamManager* paramManager = soundEditor.currentParamManager;
		int32_t value = paramManager->getUnpatchedParamSet()->getValue(getP());
		if (value == ModControllableAudio::kDelayFeedbackFollowsAmount) {
			value = soundEditor.currentSound != nullptr
			            ? paramManager->getPatchedParamSet()->getValue(params::GLOBAL_DELAY_FEEDBACK)
			            : paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_DELAY_AMOUNT);
		}
		this->setValue(computeCurrentValueForStandardMenuItem(value));
	}
};
} // namespace deluge::gui::menu_item::delay
