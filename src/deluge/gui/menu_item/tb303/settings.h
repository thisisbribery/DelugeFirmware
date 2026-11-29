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
#include "gui/l10n/l10n.h"
#include "gui/menu_item/patched_param/integer.h"
#include "gui/menu_item/selection.h"
#include "gui/menu_item/submenu.h"
#include "gui/ui/sound_editor.h"
#include "processing/sound/sound.h"

// The 303 synth mode's settings
namespace deluge::gui::menu_item::tb303 {

inline bool isTb303(ModControllableAudio* modControllable) {
	return modControllable != nullptr && modControllable->isTb303();
}

/// One of the 303's knobs
class Param final : public patched_param::Integer {
public:
	using Integer::Integer;
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return isTb303(modControllable);
	}
};

/// The filter choices, in FilterMode order: the TB-303 ladder model, Open303's plain 18 dB lowpass, the ladder with
/// dirt
inline deluge::vector<std::string_view> filterOptions() {
	return {l10n::getView(l10n::String::STRING_FOR_TB303), l10n::getView(l10n::String::STRING_FOR_TB303_FILTER_LP18),
	        l10n::getView(l10n::String::STRING_FOR_TB303_FILTER_DIRT)};
}

class Filter final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override { this->setValue((int32_t)soundEditor.currentSound->tb303FilterMode); }
	void writeCurrentValue() override {
		soundEditor.currentSound->tb303FilterMode = (deluge::dsp::tb303::FilterMode)this->getValue();
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		return filterOptions();
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return isTb303(modControllable);
	}
};

/// How many times over the 303 runs per output sample: 1x or 2x (the default)
class Oversampling final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override {
		const uint8_t oversampling = soundEditor.currentSound->tb303Oversampling;
		this->setValue((oversampling >= 2) ? 1 : 0);
	}
	void writeCurrentValue() override { soundEditor.currentSound->tb303Oversampling = (this->getValue() > 0) ? 2 : 1; }
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_TB303_OVERSAMPLING_1X), l10n::getView(STRING_FOR_TB303_OVERSAMPLING_2X)};
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return isTb303(modControllable);
	}
};

/// Shikaka Piranha's switches (after the Devil Fish mod's), each a setting of the sound
enum class FishSwitch : uint8_t { CLIPPER, SWEEP, ACCENT_SWEEP, HI_RESO, RANGE };

/// Every switch's options, in its setting's order
inline deluge::vector<std::string_view> fishSwitchOptions(FishSwitch which) {
	using enum l10n::String;
	switch (which) {
	case FishSwitch::CLIPPER:
		return {l10n::getView(STRING_FOR_OFF), l10n::getView(STRING_FOR_TB303_CLIPPER_SOFT),
		        l10n::getView(STRING_FOR_TB303_CLIPPER_HARD)};
	case FishSwitch::SWEEP:
		return {l10n::getView(STRING_FOR_FAST), l10n::getView(STRING_FOR_TB303_SWEEP_NORMAL),
		        l10n::getView(STRING_FOR_SLOW)};
	case FishSwitch::RANGE:
		return {l10n::getView(STRING_FOR_TB303), l10n::getView(STRING_FOR_TB303_RANGE_SHIK)};
	default:
		return {l10n::getView(STRING_FOR_OFF), l10n::getView(STRING_FOR_ON)};
	}
}

inline int32_t fishSwitchValue(Sound* sound, FishSwitch which) {
	switch (which) {
	case FishSwitch::CLIPPER:
		return static_cast<int32_t>(sound->tb303Muffler);
	case FishSwitch::SWEEP:
		return static_cast<int32_t>(sound->tb303Sweep);
	case FishSwitch::ACCENT_SWEEP:
		return sound->tb303AccentSweep ? 1 : 0;
	case FishSwitch::HI_RESO:
		return sound->tb303HiReso ? 1 : 0;
	case FishSwitch::RANGE:
		return sound->tb303FishRange ? 1 : 0;
	}
	return 0;
}

inline void setFishSwitch(Sound* sound, FishSwitch which, int32_t value) {
	switch (which) {
	case FishSwitch::CLIPPER:
		sound->tb303Muffler = static_cast<deluge::dsp::tb303::Muffler>(std::clamp<int32_t>(value, 0, 2));
		break;
	case FishSwitch::SWEEP:
		sound->tb303Sweep = static_cast<deluge::dsp::tb303::SweepSpeed>(std::clamp<int32_t>(value, 0, 2));
		break;
	case FishSwitch::ACCENT_SWEEP:
		sound->tb303AccentSweep = value != 0;
		break;
	case FishSwitch::HI_RESO:
		sound->tb303HiReso = value != 0;
		break;
	case FishSwitch::RANGE:
		sound->tb303FishRange = value != 0;
		break;
	}
}

class Switch final : public Selection {
public:
	Switch(l10n::String name, FishSwitch which) : Selection(name), which_(which) {}
	void readCurrentValue() override { this->setValue(fishSwitchValue(soundEditor.currentSound, which_)); }
	void writeCurrentValue() override { setFishSwitch(soundEditor.currentSound, which_, this->getValue()); }
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		return fishSwitchOptions(which_);
	}
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return isTb303(modControllable);
	}

private:
	FishSwitch which_;
};

class Menu final : public Submenu {
public:
	using Submenu::Submenu;
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return isTb303(modControllable);
	}
};

} // namespace deluge::gui::menu_item::tb303
