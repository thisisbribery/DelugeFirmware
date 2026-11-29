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

#include "dsp/reverb/reverb.hpp"
#include "gui/menu_item/integer.h"
#include "processing/engines/audio_engine.h"
#include <cmath>

namespace deluge::gui::menu_item::reverb {

/// One of the massive reverb models' own controls (TIME, WARP, DENSITY, MOD RATE, MOD DEPTH), 0..50.
/// Shown only while a massive model is picked.
class MassiveParam final : public Integer {
public:
	using Field = float dsp::reverb::Massive::Extra::*;

	MassiveParam(l10n::String name, l10n::String title, Field field) : Integer(name, title), field_(field) {}

	void readCurrentValue() override {
		this->setValue(std::round(AudioEngine::reverb.getMassiveExtra().*field_ * kMaxMenuValue));
	}
	void writeCurrentValue() override {
		auto e = AudioEngine::reverb.getMassiveExtra();
		e.*field_ = static_cast<float>(this->getValue()) / kMaxMenuValue;
		AudioEngine::reverb.setMassiveExtra(e);
	}
	[[nodiscard]] int32_t getMaxValue() const override { return kMaxMenuValue; }

	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return dsp::Reverb::isMassive(AudioEngine::reverb.getModel());
	}

private:
	Field field_;
};

} // namespace deluge::gui::menu_item::reverb
