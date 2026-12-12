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
#include "dsp/oscillators/chip.h"
#include "gui/menu_item/integer.h"
#include "gui/menu_item/selection.h"
#include "gui/ui/sound_editor.h"
#include "processing/sound/sound.h"

// CHIP's own settings in the osc menu, only there on a CHIP osc

namespace deluge::gui::menu_item::osc {

inline bool isChip(ModControllableAudio* modControllable, uint8_t source_id) {
	const auto sound = static_cast<Sound*>(modControllable);
	return sound->getSynthMode() != SynthMode::FM && sound->sources[source_id].oscType == OscType::CHIP;
}

/// A CHIP setting held in the Source, picked from a list
class ChipSelection : public Selection {
public:
	ChipSelection(l10n::String name, uint8_t source_id) : Selection(name), source_id_(source_id) {}

	bool isRelevant(ModControllableAudio* modControllable, int32_t) const override {
		return isChip(modControllable, source_id_);
	}
	void readCurrentValue() override { setValue(get(soundEditor.currentSound->sources[source_id_])); }
	void writeCurrentValue() override { set(soundEditor.currentSound->sources[source_id_], getValue()); }

protected:
	virtual int32_t get(const Source& source) const = 0;
	virtual void set(Source& source, int32_t value) const = 0;
	uint8_t source_id_;
};

/// MODEL: which chip family
class ChipModel final : public ChipSelection {
public:
	using ChipSelection::ChipSelection;
	deluge::vector<std::string_view> getOptions(OptType) override {
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_CHIP_MODEL_COMBO), l10n::getView(STRING_FOR_CHIP_MODEL_STEP),
		        l10n::getView(STRING_FOR_CHIP_MODEL_WAVE), l10n::getView(STRING_FOR_CHIP_MODEL_POLY),
		        l10n::getView(STRING_FOR_CHIP_MODEL_BUZZ)};
	}

protected:
	int32_t get(const Source& source) const override { return source.chipModel; }
	void set(Source& source, int32_t value) const override { source.chipModel = value; }
};

/// MACRO: a frame-rate arp or drum macro
class ChipMacro final : public ChipSelection {
public:
	using ChipSelection::ChipSelection;
	deluge::vector<std::string_view> getOptions(OptType) override {
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_OFF),
		        l10n::getView(STRING_FOR_CHIP_MACRO_OCT),
		        l10n::getView(STRING_FOR_CHIP_MACRO_5TH),
		        l10n::getView(STRING_FOR_CHIP_MACRO_POW),
		        l10n::getView(STRING_FOR_CHIP_MACRO_MAJ),
		        l10n::getView(STRING_FOR_CHIP_MACRO_MIN),
		        l10n::getView(STRING_FOR_CHIP_MACRO_SUS),
		        l10n::getView(STRING_FOR_CHIP_MACRO_MAJ7),
		        l10n::getView(STRING_FOR_CHIP_MACRO_MIN7),
		        l10n::getView(STRING_FOR_CHIP_MACRO_DIM),
		        l10n::getView(STRING_FOR_CHIP_MACRO_KICK),
		        l10n::getView(STRING_FOR_CHIP_MACRO_SNARE),
		        l10n::getView(STRING_FOR_CHIP_MACRO_ZAP)};
	}

protected:
	int32_t get(const Source& source) const override { return source.chipMacro; }
	void set(Source& source, int32_t value) const override { source.chipMacro = value; }
};

/// SPEED: the frame rate the macro and VOL STEPS move at, 0 to 50, shown in Hz (6 to 400)
class ChipSpeed final : public Integer {
public:
	ChipSpeed(l10n::String name, uint8_t source_id) : Integer(name), source_id_(source_id) {}

	bool isRelevant(ModControllableAudio* modControllable, int32_t) const override {
		return isChip(modControllable, source_id_);
	}
	void readCurrentValue() override { setValue(soundEditor.currentSound->sources[source_id_].chipSpeed); }
	void writeCurrentValue() override { soundEditor.currentSound->sources[source_id_].chipSpeed = getValue(); }
	[[nodiscard]] int32_t getMaxValue() const override { return dsp::Chip::kMaxSpeed; }
	int32_t getDisplayValue() override { return static_cast<int32_t>(dsp::Chip::speedHz(this->getValue()) + 0.5f); }
	const char* getUnit() override { return display->haveOLED() ? " Hz" : ""; }

private:
	uint8_t source_id_;
};

/// VOL STEPS: the voice's level moves once a frame, in steps
class ChipVolSteps final : public ChipSelection {
public:
	using ChipSelection::ChipSelection;
	deluge::vector<std::string_view> getOptions(OptType) override {
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_OFF), l10n::getView(STRING_FOR_ON)};
	}

protected:
	int32_t get(const Source& source) const override { return source.chipVolSteps; }
	void set(Source& source, int32_t value) const override { source.chipVolSteps = value != 0; }
};

} // namespace deluge::gui::menu_item::osc
