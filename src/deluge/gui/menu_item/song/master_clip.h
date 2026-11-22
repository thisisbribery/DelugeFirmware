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

// SONG > MASTER: MASTER CLIP (type), CLIP DRIVE and CEILING, the clipper / limiter at the end of the song chain

#include "dsp/master_clip.h"
#include "gui/l10n/l10n.h"
#include "gui/menu_item/integer.h"
#include "gui/menu_item/selection.h"
#include "model/song/song.h"

namespace deluge::gui::menu_item::song {

class MasterClipType final : public Selection {
public:
	using Selection::Selection;
	void readCurrentValue() override { this->setValue(currentSong->masterClip.type); }
	void writeCurrentValue() override { currentSong->masterClip.type = this->getValue<dsp::MasterClipType>(); }
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		using enum l10n::String;
		return {
		    l10n::getView(STRING_FOR_DISABLED),   l10n::getView(STRING_FOR_CLIP_SOFT),
		    l10n::getView(STRING_FOR_CLIP_TANH),  l10n::getView(STRING_FOR_SAT_HARD),
		    l10n::getView(STRING_FOR_SAT_TAPE),   l10n::getView(STRING_FOR_SAT_FOLD),
		    l10n::getView(STRING_FOR_CLIP_LIMIT),
		};
	}
	void getColumnLabel(StringBuf& label) override {
		label.append(l10n::get(l10n::String::STRING_FOR_MASTER_CLIP_SHORT));
	}
};

class MasterClipDrive final : public Integer {
public:
	using Integer::Integer;
	void readCurrentValue() override { this->setValue(currentSong->masterClip.driveDb); }
	void writeCurrentValue() override { currentSong->masterClip.driveDb = this->getValue(); }
	[[nodiscard]] int32_t getMaxValue() const override { return dsp::MasterClip::kMaxDriveDb; }
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return currentSong->masterClip.type != dsp::MasterClipType::OFF;
	}
	void getColumnLabel(StringBuf& label) override {
		label.append(l10n::get(l10n::String::STRING_FOR_MASTER_CLIP_DRIVE_SHORT));
	}

protected:
	const char* getUnit() override { return "DB"; }
};

class MasterClipCeiling final : public Integer {
public:
	using Integer::Integer;
	void readCurrentValue() override { this->setValue(currentSong->masterClip.ceilingDb); }
	void writeCurrentValue() override { currentSong->masterClip.ceilingDb = this->getValue(); }
	[[nodiscard]] int32_t getMinValue() const override { return dsp::MasterClip::kMinCeilingDb; }
	[[nodiscard]] int32_t getMaxValue() const override { return 0; }
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return currentSong->masterClip.type != dsp::MasterClipType::OFF;
	}
	void getColumnLabel(StringBuf& label) override {
		label.append(l10n::get(l10n::String::STRING_FOR_MASTER_CLIP_CEILING_SHORT));
	}

protected:
	const char* getUnit() override { return "DB"; }
};

} // namespace deluge::gui::menu_item::song
