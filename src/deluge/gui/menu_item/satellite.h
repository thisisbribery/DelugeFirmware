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
#include "deluge/drivers/usb/bribe_sat_host.h"
#include "gui/l10n/l10n.h"
#include "gui/menu_item/selection.h"
#include "gui/menu_item/toggle.h"
#include "gui/ui/sound_editor.h"
#include "model/output.h"
#include "processing/sound/share_link.h"

extern Output* getCurrentOutput();

namespace deluge::gui::menu_item {

/// SATELLITE, in a track's menu, a kit's own and its rows' (it's the whole kit's): an FM-1 that's plugged in plays it.
/// When the FM-1 has no place left it says so and stays off
class Satellite final : public Toggle {
public:
	using Toggle::Toggle;
	void readCurrentValue() override {
		Output* output = getCurrentOutput();
		this->setValue(output != nullptr && output->satellite);
	}
	void writeCurrentValue() override {
		touched_ = getCurrentOutput();
		deluge::share::setSatellite(touched_, this->getValue());
		readCurrentValue();
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		(void)modControllable;
		(void)whichThing;
		Output const* output = getCurrentOutput();
		return bribeSatEnabled() != 0
		       && ((output != nullptr && output == touched_) || deluge::share::satelliteOffered(getCurrentOutput()));
	}

private:
	/// The track it was last changed on (compared, never read): with the FM-1 away, turning it off mustn't take the
	/// line away from under the cursor
	Output* touched_ = nullptr;
};

/// SATELLITE OUT, right after it and only there while the track's SATELLITE is on: where it comes out while the FM-1
/// plays it, our main outs or the FM-1's own jack (outs 3 and 4)
class SatelliteOut final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override {
		Output const* output = getCurrentOutput();
		this->setValue(output != nullptr ? output->satelliteOut : 0);
	}
	void writeCurrentValue() override {
		if (Output* output = getCurrentOutput()) {
			output->satelliteOut = this->getValue();
		}
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		(void)modControllable;
		(void)whichThing;
		Output const* output = getCurrentOutput();
		return bribeSatEnabled() != 0 && output != nullptr && output->satellite;
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_SATELLITE_OUT_MAIN), l10n::getView(STRING_FOR_SATELLITE_OUT_STEREO),
		        l10n::getView(STRING_FOR_SATELLITE_OUT_3), l10n::getView(STRING_FOR_SATELLITE_OUT_4)};
	}
};

} // namespace deluge::gui::menu_item
