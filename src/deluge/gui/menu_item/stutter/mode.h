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
#include "gui/menu_item/integer.h"
#include "gui/menu_item/selection.h"
#include "gui/ui/sound_editor.h"
#include "model/drum/drum.h"
#include "model/fx/stutterer.h"
#include "model/instrument/kit.h"
#include "model/mod_controllable/mod_controllable_audio.h"
#include "model/song/song.h"
#include "processing/sound/sound_drum.h"

namespace deluge::gui::menu_item::stutter {

/// The stutter the sound being edited plays: its own, or the song's while it follows the song (as RATE does)
inline StutterConfig& editedStutter() {
	StutterConfig& own = soundEditor.currentModControllable->stutterConfig;
	return own.useSongStutter ? currentSong->globalEffectable.stutterConfig : own;
}

/// Writes to the stutter being edited, or with affect-entire held in a kit, to every row's own stutter (and the song's
/// once, for the rows that follow it)
template <typename Apply>
void applyToStutter(Apply apply) {
	if (currentUIMode == UI_MODE_HOLDING_AFFECT_ENTIRE_IN_SOUND_EDITOR && soundEditor.editingKitRow()) {
		Kit* kit = getCurrentKit();
		bool song = false;
		for (Drum* thisDrum = kit->firstDrum; thisDrum != nullptr; thisDrum = thisDrum->next) {
			if (thisDrum->type == DrumType::SOUND) {
				StutterConfig& c = static_cast<SoundDrum*>(thisDrum)->stutterConfig;
				if (c.useSongStutter) {
					song = true;
				}
				else {
					apply(c);
				}
			}
		}
		if (song) {
			apply(currentSong->globalEffectable.stutterConfig);
		}
	}
	else {
		apply(editedStutter());
	}
}

/// STUTTER > MODE: CLASSIC, OCTAVES, SHUFFLE, DRONE
class Mode final : public Selection {
public:
	using Selection::Selection;

	void readCurrentValue() override { this->setValue(editedStutter().mode); }
	bool usesAffectEntire() override { return true; }
	void writeCurrentValue() override {
		const auto mode = this->getValue<StutterMode>();
		applyToStutter([mode](StutterConfig& c) { c.mode = mode; });
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override {
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_STUTTER_CLASSIC), l10n::getView(STRING_FOR_STUTTER_OCTAVES),
		        l10n::getView(STRING_FOR_STUTTER_SHUFFLE), l10n::getView(STRING_FOR_STUTTER_DRONE)};
	}
	// Always shown: a sound following the song's stutter sets the song's mode, as its RATE sets the song's rate
};

/// STUTTER > VARIATION: A..D, for the micro-loop modes
class Variation final : public Selection {
public:
	using Selection::Selection;

	void readCurrentValue() override { this->setValue(editedStutter().variation); }
	bool usesAffectEntire() override { return true; }
	void writeCurrentValue() override {
		const auto variation = static_cast<uint8_t>(this->getValue());
		applyToStutter([variation](StutterConfig& c) { c.variation = variation; });
	}
	deluge::vector<std::string_view> getOptions(OptType optType) override { return {"A", "B", "C", "D"}; }
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return editedStutter().mode >= StutterMode::OCTAVES;
	}
};

/// STUTTER > MIX: the micro-loop modes' dry and wet, 0 dry only, 25 both at full, 50 wet only
class Mix final : public Integer {
public:
	using Integer::Integer;

	void readCurrentValue() override { this->setValue(editedStutter().mix); }
	bool usesAffectEntire() override { return true; }
	void writeCurrentValue() override {
		const auto mix = static_cast<uint8_t>(this->getValue());
		applyToStutter([mix](StutterConfig& c) { c.mix = mix; });
	}
	[[nodiscard]] int32_t getMaxValue() const override { return 50; }
	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		return editedStutter().mode >= StutterMode::OCTAVES;
	}
};

} // namespace deluge::gui::menu_item::stutter
