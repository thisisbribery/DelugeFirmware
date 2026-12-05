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
#include "gui/menu_item/selection.h"
#include "gui/ui/sound_editor.h"
#include "processing/sound/sound.h"

// BRIBERSAW's own settings in the osc menu, only there on a BRIBERSAW osc

namespace deluge::gui::menu_item::osc {

inline bool isBribersaw(ModControllableAudio* modControllable, uint8_t source_id) {
	const auto sound = static_cast<Sound*>(modControllable);
	return sound->getSynthMode() != SynthMode::FM && sound->sources[source_id].oscType == OscType::BRIBERSAW;
}

/// A BRIBERSAW setting held in one byte of the Source
class BribersawInteger : public Integer {
public:
	BribersawInteger(l10n::String name, uint8_t source_id) : Integer(name), source_id_(source_id) {}

	bool isRelevant(ModControllableAudio* modControllable, int32_t) const override {
		return isBribersaw(modControllable, source_id_);
	}
	void readCurrentValue() override { setValue(get(soundEditor.currentSound->sources[source_id_])); }
	void writeCurrentValue() override { set(soundEditor.currentSound->sources[source_id_], getValue()); }

protected:
	virtual int32_t get(const Source& source) const = 0;
	virtual void set(Source& source, int32_t value) const = 0;
	uint8_t source_id_;
};

/// DENSITY: how many saws, 1 to 9
class BribersawDensity final : public BribersawInteger {
public:
	using BribersawInteger::BribersawInteger;
	[[nodiscard]] int32_t getMinValue() const override { return 1; }
	[[nodiscard]] int32_t getMaxValue() const override { return dsp::Bribersaw::kMaxSaws; }

protected:
	int32_t get(const Source& source) const override { return source.bsDensity; }
	void set(Source& source, int32_t value) const override { source.bsDensity = value; }
};

/// WIDTH: how far the side saws pan apart, 0 (mono) to 50
class BribersawWidth final : public BribersawInteger {
public:
	using BribersawInteger::BribersawInteger;
	[[nodiscard]] int32_t getMaxValue() const override { return dsp::Bribersaw::kMaxWidth; }

protected:
	int32_t get(const Source& source) const override { return source.bsWidth; }
	void set(Source& source, int32_t value) const override { source.bsWidth = value; }
};

/// SUB: the level of the osc an octave under the centre saw, 0 (off) to 50
class BribersawSub final : public BribersawInteger {
public:
	using BribersawInteger::BribersawInteger;
	[[nodiscard]] int32_t getMaxValue() const override { return dsp::Bribersaw::kMaxSub; }

protected:
	int32_t get(const Source& source) const override { return source.bsSub; }
	void set(Source& source, int32_t value) const override { source.bsSub = value; }
};

/// SUB SHAPE: saw or square
class BribersawSubShape final : public Selection {
public:
	BribersawSubShape(l10n::String name, uint8_t source_id) : Selection(name), source_id_(source_id) {}

	bool isRelevant(ModControllableAudio* modControllable, int32_t) const override {
		return isBribersaw(modControllable, source_id_);
	}
	void readCurrentValue() override { setValue(soundEditor.currentSound->sources[source_id_].bsSubSquare ? 1 : 0); }
	void writeCurrentValue() override { soundEditor.currentSound->sources[source_id_].bsSubSquare = (getValue() != 0); }

	deluge::vector<std::string_view> getOptions(OptType) override {
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_SAW), l10n::getView(STRING_FOR_SQUARE)};
	}

private:
	uint8_t source_id_;
};

} // namespace deluge::gui::menu_item::osc
