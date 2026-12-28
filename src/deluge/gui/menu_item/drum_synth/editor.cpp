/*
 * Copyright © 2026 the Deluge community.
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

#include "gui/menu_item/drum_synth/editor.h"
#include "gui/colour/palette.h"
#include "gui/l10n/l10n.h"
#include "gui/menu_item/drum_synth/param.h"
#include "gui/menu_item/enumeration.h"
#include "gui/menu_item/number.h"
#include "gui/menu_item/selection.h"
#include "gui/ui/sound_editor.h"
#include "gui/ui/ui.h"
#include "hid/buttons.h"
#include "hid/display/display.h"
#include "hid/display/oled.h"
#include "hid/led/indicator_leds.h"
#include "hid/led/pad_leds.h"
#include "processing/sound/drum_synth_params.h"
#include "processing/sound/sound.h"
#include "util/cfunctions.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace deluge::gui::menu_item::drum_synth {

using deluge::dsp::drum_synth::Engine;

namespace {

constexpr int32_t kRows = kDisplayHeight;
constexpr int32_t kTopRow = kRows - 1;

RGB groupColour(Column::Group group) {
	switch (group) {
	case Column::Group::OSC:
		return RGB(200, 200, 200);
	case Column::Group::PITCH:
		return RGB(255, 90, 0);
	case Column::Group::MOD:
		return RGB(0, 190, 255);
	case Column::Group::MOD2:
		return RGB(70, 50, 255);
	case Column::Group::NOISE:
		return RGB(170, 255, 40);
	case Column::Group::TRANSIENT:
		return RGB(255, 0, 170);
	case Column::Group::XIA_ENVELOPE:
		return RGB(255, 200, 0);
	default:
		return RGB(0, 255, 70);
	}
}

RGB scaled(RGB colour, int32_t shift) {
	return colour.transform([shift](RGB::channel_type c) { return static_cast<RGB::channel_type>(c >> shift); });
}

/// A choice with up to one option per row is drawn as a single lit pad; anything else as a level meter
bool isDot(const Column& column, int32_t optionCount) {
	return column.kind != Column::Kind::NUMBER && optionCount <= kRows;
}

/// A CHOICE or SWITCH column's option names
deluge::vector<std::string_view> optionsOf(const Column& column, Selection::OptType type) {
	if (column.kind == Column::Kind::SWITCH) {
		return static_cast<SwitchParam*>(column.item)->options(type);
	}
	return static_cast<Selection*>(column.item)->getOptions(type);
}

} // namespace

// Ranges -------------------------------------------------------------------------------------------------------------

int32_t Editor::lowest(const Column& column) {
	if (column.kind == Column::Kind::CHOICE) {
		return 0;
	}
	return static_cast<Number*>(column.item)->getMinValue();
}

int32_t Editor::highest(const Column& column) {
	if (column.kind == Column::Kind::CHOICE) {
		return static_cast<int32_t>(static_cast<Enumeration*>(column.item)->size()) - 1;
	}
	return static_cast<Number*>(column.item)->getMaxValue();
}

int32_t Editor::padLow(const Column& column) {
	return (column.padMin != column.padMax) ? column.padMin : lowest(column);
}

int32_t Editor::padHigh(const Column& column) {
	return (column.padMin != column.padMax) ? column.padMax : highest(column);
}

int32_t Editor::readColumn(const Column& column) {
	column.item->readCurrentValue();
	return column.item->getValue();
}

void Editor::writeColumn(const Column& column, int32_t value) {
	column.item->setValue(std::clamp(value, lowest(column), highest(column)));
	column.item->writeCurrentValue();
}

// Session ------------------------------------------------------------------------------------------------------------

namespace {
/// A sound whose osc (1, else 2) is a BRIBERSAW or a CHIP, as their pads see it: which, or SAW for neither
OscType bribeOscType(const Sound* sound) {
	if (sound->getSynthMode() != SynthMode::SUBTRACTIVE && sound->getSynthMode() != SynthMode::RINGMOD) {
		return OscType::SAW;
	}
	for (const auto& source : sound->sources) {
		if (source.oscType == OscType::BRIBERSAW || source.oscType == OscType::CHIP) {
			return source.oscType;
		}
	}
	return OscType::SAW;
}
} // namespace

Editor::Layout Editor::layout() const {
	const Sound* sound = soundEditor.currentSound;
	if (sound == nullptr) {
		return {};
	}
	if (sound->isTb303()) {
		return layouts_[14];
	}
	if (sound->sources[0].oscType != OscType::DRUM_SYNTH) {
		switch (bribeOscType(sound)) {
		case OscType::BRIBERSAW:
			return layouts_[15];
		case OscType::CHIP:
			return layouts_[16];
		default:
			return {};
		}
	}
	const Engine engine = sound->sources[0].drumPatch().engine();
	if (deluge::dsp::drum_synth::isTribe(engine)) {
		return layouts_[11];
	}
	if (deluge::dsp::drum_synth::isBroog(engine)) {
		return layouts_[12];
	}
	if (deluge::dsp::drum_synth::isBrash101(engine)) {
		return layouts_[13];
	}
	if (deluge::dsp::drum_synth::isBruno106(engine)) {
		return layouts_[10];
	}
	if (deluge::dsp::drum_synth::isBrophet(engine)) {
		return layouts_[9];
	}
	if (deluge::dsp::drum_synth::isRings(engine)) {
		return layouts_[8];
	}
	if (deluge::dsp::drum_synth::isUltrakik(engine)) {
		return layouts_[7];
	}
	if (deluge::dsp::drum_synth::isGin(engine)) {
		return layouts_[6];
	}
	if (deluge::dsp::drum_synth::isCyc(engine)) {
		return layouts_[5];
	}
	return layouts_[util::to_underlying(engine)];
}

bool Editor::usable(const Column& column) {
	return column.item != nullptr
	       && column.item->isRelevant(soundEditor.currentModControllable, soundEditor.currentSourceIndex);
}

bool Editor::bipolar(const Column& column) {
	return column.kind == Column::Kind::NUMBER && padLow(column) < 0 && padHigh(column) > 0
	       && column.displayDivisor == 1;
}

int32_t Editor::numPages() const {
	const int32_t size = static_cast<int32_t>(layout().size());
	return std::max<int32_t>((size + kDisplayWidth - 1) / kDisplayWidth, 1);
}

int32_t Editor::stepColumn(int32_t from, int32_t direction) const {
	const Layout columns = layout();
	for (int32_t c = from + direction; c >= 0 && c < static_cast<int32_t>(columns.size()); c += direction) {
		if (usable(columns[c])) {
			return c;
		}
	}
	return from;
}

int32_t Editor::firstUsableOn(int32_t onPage) const {
	const Layout columns = layout();
	const int32_t end = std::min<int32_t>((onPage + 1) * kDisplayWidth, static_cast<int32_t>(columns.size()));
	for (int32_t c = onPage * kDisplayWidth; c < end; c++) {
		if (usable(columns[c])) {
			return c;
		}
	}
	return -1;
}

void Editor::clampSelectedColumn() {
	const Layout columns = layout();
	const int32_t size = static_cast<int32_t>(columns.size());
	selectedColumn_ = std::clamp<int32_t>(selectedColumn_, 0, std::max<int32_t>(size - 1, 0));
	if (size > 0 && !usable(columns[selectedColumn_])) {
		// Onto the nearest usable column: on, else back
		const int32_t next = stepColumn(selectedColumn_, 1);
		selectedColumn_ = (next != selectedColumn_) ? next : stepColumn(selectedColumn_, -1);
	}
}

std::string_view Editor::columnName(const Column& column) {
	if (column.label != l10n::String::EMPTY_STRING) {
		return l10n::getView(column.label);
	}
	return column.item->getName();
}

bool Editor::isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const {
	// Sound menus are only ever opened on a Sound
	const auto* sound = static_cast<const Sound*>(modControllable);
	if (sound == nullptr) {
		return false;
	}
	return sound->sources[0].oscType == OscType::DRUM_SYNTH || sound->isTb303() || bribeOscType(sound) != OscType::SAW;
}

MenuItem* Editor::selectButtonPress() {
	const Sound* sound = soundEditor.currentSound;
	if (sound != nullptr && sound->isTb303()) {
		return tb303Menu_;
	}
	if (sound != nullptr && sound->sources[0].oscType != OscType::DRUM_SYNTH) {
		return NO_NAVIGATION; // BRIBERSAW and CHIP: their settings are in the oscillator menus
	}
	return fullMenu_;
}

std::string_view Editor::getName() const {
	const Sound* sound = soundEditor.currentSound;
	if (sound != nullptr
	    && (sound->sources[0].oscType != OscType::DRUM_SYNTH
	        || deluge::dsp::drum_synth::isSynthEngine(sound->sources[0].drumPatch().engine())
	        || deluge::dsp::drum_synth::isRings(sound->sources[0].drumPatch().engine()))) {
		return l10n::getView(l10n::String::STRING_FOR_SYNTH_EDITOR);
	}
	return MenuItem::getName();
}

std::string_view Editor::getTitle() const {
	using enum l10n::String;
	const Sound* sound = soundEditor.currentSound;
	if (sound == nullptr) {
		return l10n::getView(STRING_FOR_DRUM_SYNTH);
	}
	if (sound->isTb303()) {
		return l10n::getView(sound->tb303V2 ? STRING_FOR_TB303_V2 : STRING_FOR_TB303);
	}
	if (sound->sources[0].oscType != OscType::DRUM_SYNTH) {
		return l10n::getView(bribeOscType(sound) == OscType::CHIP ? STRING_FOR_CHIP : STRING_FOR_BRIBERSAW);
	}
	const Engine engine = sound->sources[0].drumPatch().engine();
	if (deluge::dsp::drum_synth::isCyc(engine)) {
		return l10n::getView(deluge::dsp::drum_synth::cycEngineName(engine));
	}
	if (deluge::dsp::drum_synth::isTribe(engine)) {
		return l10n::getView(deluge::dsp::drum_synth::tribeEngineName(engine));
	}
	switch (engine) {
	case Engine::RINGS:
		return l10n::getView(STRING_FOR_RINGS);
	case Engine::BROPHET:
		return l10n::getView(STRING_FOR_BROPHET);
	case Engine::BRUNO106:
		return l10n::getView(STRING_FOR_BRUNO106);
	case Engine::BROOG:
		return l10n::getView(STRING_FOR_BROOG);
	case Engine::BRASH101:
		return l10n::getView(STRING_FOR_BRASH101);
	case Engine::ULTRAKIK:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_ULTRAKIK);
	case Engine::GIN:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_GIN);
	case Engine::SNARE:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_SNARE);
	case Engine::METAL:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_METAL);
	case Engine::TIA:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_TIA);
	case Engine::IIA:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_IIA);
	default:
		return l10n::getView(STRING_FOR_DRUM_ENGINE_DRUM);
	}
}

void Editor::beginSession(MenuItem* navigatedBackwardFrom) {
	clampSelectedColumn();
	// SCALE and CROSS SCREEN step through the controls (or pages): lit, as on the OLED's menu pages
	const bool hasColumns = layout().size() > 1;
	indicator_leds::setLedState(IndicatorLED::SCALE_MODE, hasColumns);
	indicator_leds::setLedState(IndicatorLED::CROSS_SCREEN_EDIT, hasColumns);
	PadLEDs::reassessGreyout();
	uiNeedsRendering(&soundEditor, 0xFFFFFFFF, 0);
	readValueAgain();
}

void Editor::endSession() {
	MenuItem::endSession();
	indicator_leds::setLedState(IndicatorLED::SCALE_MODE, false);
	indicator_leds::setLedState(IndicatorLED::CROSS_SCREEN_EDIT, false);
	PadLEDs::reassessGreyout();
	uiNeedsRendering(&soundEditor, 0xFFFFFFFF, 0);
}

void Editor::readValueAgain() {
	if (display->haveOLED()) {
		renderUIsForOled();
	}
	else {
		drawValue();
	}
}

void Editor::changed() {
	soundEditor.markInstrumentAsEdited();
	uiNeedsRendering(&soundEditor, 0xFFFFFFFF, 0);
	readValueAgain();
}

// Controls ------------------------------------------------------------------------------------------------------------

void Editor::padAction(int32_t x, int32_t y) {
	const Layout columns = layout();
	clampSelectedColumn();
	const int32_t index = page() * kDisplayWidth + x;
	if (x < 0 || x >= kDisplayWidth || index >= static_cast<int32_t>(columns.size()) || y < 0 || y >= kRows) {
		return;
	}
	const Column& column = columns[index];
	if (!usable(column)) {
		return;
	}
	selectedColumn_ = index;

	const int32_t low = padLow(column);
	const int32_t high = padHigh(column);
	int32_t value;
	if (bipolar(column)) {
		// Rows 0-3 below 0, 4-7 above, the outer row at the end. The pad at the end of the bar now takes it to 0.
		const int32_t half = kRows / 2;
		value = (y >= half) ? high * (y - half + 1) / half : low * (half - y) / half;
		if (value == readColumn(column)) {
			value = 0;
		}
	}
	else if (isDot(column, high - low + 1)) {
		if (y > high - low) {
			readValueAgain(); // Off the end of the options: just select the column
			uiNeedsRendering(&soundEditor, 0xFFFFFFFF, 0);
			return;
		}
		value = low + y;
	}
	else {
		value = low + static_cast<int32_t>(std::lround(static_cast<double>(y) * (high - low) / kTopRow));
	}
	writeColumn(column, value);
	changed();
}

void Editor::selectEncoderAction(int32_t offset) {
	const Layout columns = layout();
	if (columns.empty()) {
		return;
	}
	clampSelectedColumn();
	const Column& column = columns[selectedColumn_];
	if (!usable(column)) {
		return;
	}
	writeColumn(column, readColumn(column) + offset * column.step);
	changed();
}

void Editor::horizontalEncoderAction(int32_t offset) {
	const int32_t size = static_cast<int32_t>(layout().size());
	if (size == 0) {
		return;
	}
	clampSelectedColumn();
	for (int32_t i = std::abs(offset); i > 0; i--) {
		selectedColumn_ = stepColumn(selectedColumn_, offset > 0 ? 1 : -1);
	}
	showSelectedColumn();
}

void Editor::showSelectedColumn() {
	const Layout columns = layout();
	if (columns.empty() || !usable(columns[selectedColumn_])) {
		return;
	}
	if (display->have7SEG()) {
		display->displayPopup(std::string{columnName(columns[selectedColumn_])}.c_str());
	}
	uiNeedsRendering(&soundEditor, 0xFFFFFFFF, 0);
	readValueAgain();
}

ActionResult Editor::buttonAction(deluge::hid::Button b, bool on, bool inCardRoutine) {
	using namespace deluge::hid::button;
	// With SHIFT held the grid is the shortcut pads' and the buttons keep their own jobs
	if ((b == SCALE_MODE || b == CROSS_SCREEN_EDIT) && !Buttons::isShiftButtonPressed()) {
		const int32_t size = static_cast<int32_t>(layout().size());
		if (on && size > kDisplayWidth) {
			// Paged: flip a page, rounding the ends, onto its first column the sound uses
			clampSelectedColumn();
			const int32_t pages = numPages();
			int32_t to = page();
			for (int32_t tries = 0; tries < pages; tries++) {
				to = (to + ((b == CROSS_SCREEN_EDIT) ? 1 : pages - 1)) % pages;
				if (const int32_t first = firstUsableOn(to); first >= 0) {
					selectedColumn_ = first;
					break;
				}
			}
			showSelectedColumn();
		}
		else if (on && size > 1) {
			// Round the ends, as the OLED's menu pages go
			clampSelectedColumn();
			const int32_t from = selectedColumn_;
			for (int32_t tries = 0; tries < size; tries++) {
				selectedColumn_ = (selectedColumn_ + ((b == CROSS_SCREEN_EDIT) ? 1 : size - 1)) % size;
				if (usable(layout()[selectedColumn_]) || selectedColumn_ == from) {
					break;
				}
			}
			showSelectedColumn();
		}
		return ActionResult::DEALT_WITH;
	}
	return MenuItem::buttonAction(b, on, inCardRoutine);
}

// Drawing -------------------------------------------------------------------------------------------------------------

void Editor::renderPads(uint32_t whichRows, RGB image[][kDisplayWidth + kSideBarWidth],
                        uint8_t occupancyMask[][kDisplayWidth + kSideBarWidth]) {
	const Layout columns = layout();
	clampSelectedColumn();
	const int32_t first = page() * kDisplayWidth;

	for (int32_t x = 0; x < kDisplayWidth; x++) {
		const int32_t index = first + x;
		const bool used = index < static_cast<int32_t>(columns.size()) && usable(columns[index]);
		RGB lit = colours::black;
		RGB unlit = colours::black;
		int32_t level = -1;
		int32_t optionCount = 0;
		bool dot = false;
		bool twoWay = false;
		int32_t signedLevel = 0;

		if (used) {
			const Column& column = columns[index];
			const RGB base = groupColour(column.group);
			const bool selected = (index == selectedColumn_);
			lit = selected ? base : scaled(base, 1);
			unlit = scaled(base, selected ? 3 : 4);

			const int32_t low = padLow(column);
			const int32_t high = padHigh(column);
			const int32_t value = readColumn(column);
			optionCount = high - low + 1;
			dot = isDot(column, optionCount);
			twoWay = bipolar(column);
			if (twoWay) {
				// Rows from the middle: up for above 0, down for below
				const int32_t half = kRows / 2;
				signedLevel = (value > 0) ? (value * half + high - 1) / high : -((value * half + low + 1) / low);
			}
			else if (dot) {
				level = value - low;
			}
			else if (high > low) {
				const double position = static_cast<double>(std::clamp(value, low, high) - low) / (high - low);
				level = static_cast<int32_t>(std::lround(position * kTopRow));
			}
		}

		for (int32_t y = 0; y < kRows; y++) {
			if (!(whichRows & (1 << y))) {
				continue;
			}
			RGB colour = colours::black;
			if (used) {
				if (twoWay) {
					const int32_t half = kRows / 2;
					const bool on = (signedLevel > 0 && y >= half && y < half + signedLevel)
					                || (signedLevel < 0 && y < half && y >= half + signedLevel);
					colour = on ? lit : unlit;
				}
				else if (dot) {
					colour = (y == level) ? lit : ((y < optionCount) ? unlit : colours::black);
				}
				else {
					colour = (y <= level) ? lit : unlit;
				}
			}
			image[y][x] = colour;
			if (occupancyMask != nullptr) {
				occupancyMask[y][x] = (colour == colours::black) ? 0 : 64;
			}
		}
	}
}

void Editor::drawPixelsForOled() {
	using deluge::hid::display::OLED;
	const Layout columns = layout();
	if (columns.empty()) {
		return;
	}
	clampSelectedColumn();
	const Column& column = columns[selectedColumn_];
	if (!usable(column)) {
		return;
	}
	const int32_t value = readColumn(column);

	auto& canvas = OLED::main;
	const int32_t nameY = OLED_MAIN_TOPMOST_PIXEL + 15;
	const std::string_view name =
	    (column.label != l10n::String::EMPTY_STRING) ? l10n::getView(column.label) : column.item->getTitle();
	canvas.drawString(name, 0, nameY, kTextSpacingX, kTextSpacingY, 0, OLED_MAIN_WIDTH_PIXELS - 42);

	// Where it is on the grid: the column, or the page and column when it has pages
	char position[12];
	char number[4];
	position[0] = 0;
	if (columns.size() > kDisplayWidth) {
		strcat(position, "P");
		intToString(page() + 1, number, 1);
		strcat(position, number);
		strcat(position, " ");
		intToString(selectedColumn_ % kDisplayWidth + 1, number, 1);
		strcat(position, number);
	}
	else {
		intToString(selectedColumn_ + 1, number, 1);
		strcat(position, number);
		strcat(position, "/");
		intToString(static_cast<int32_t>(columns.size()), number, 1);
		strcat(position, number);
	}
	canvas.drawString(position, OLED_MAIN_WIDTH_PIXELS - static_cast<int32_t>(strlen(position)) * kTextSpacingX, nameY,
	                  kTextSpacingX, kTextSpacingY);

	const int32_t valueY = nameY + kTextSpacingY + 3;
	if (column.kind != Column::Kind::NUMBER) {
		auto options = optionsOf(column, Selection::OptType::FULL);
		const auto option = options[std::clamp<int32_t>(value, 0, static_cast<int32_t>(options.size()) - 1)];
		canvas.drawString(option, 0, valueY, kTextBigSpacingX, kTextBigSizeY);
	}
	else {
		char text[12];
		intToString(value / column.displayDivisor, text, 1);
		canvas.drawString(text, 0, valueY, kTextBigSpacingX, kTextBigSizeY);

		// Level bar along the bottom
		const int32_t low = lowest(column);
		const int32_t high = highest(column);
		const int32_t barY = OLED_MAIN_HEIGHT_PIXELS - 7;
		canvas.drawRectangle(0, barY, OLED_MAIN_WIDTH_PIXELS - 1, barY + 5);
		if (high > low) {
			const int32_t width = (OLED_MAIN_WIDTH_PIXELS - 4) * (std::clamp(value, low, high) - low) / (high - low);
			if (width > 0) {
				canvas.invertArea(2, width, barY + 2, barY + 3);
			}
		}
	}
}

void Editor::drawValue() {
	const Layout columns = layout();
	if (columns.empty()) {
		return;
	}
	clampSelectedColumn();
	const Column& column = columns[selectedColumn_];
	if (!usable(column)) {
		return;
	}
	const int32_t value = readColumn(column);
	if (column.kind != Column::Kind::NUMBER) {
		auto options = optionsOf(column, Selection::OptType::SHORT);
		const auto option = options[std::clamp<int32_t>(value, 0, static_cast<int32_t>(options.size()) - 1)];
		display->setText(option);
	}
	else {
		char text[12];
		intToString(value / column.displayDivisor, text, 1);
		display->setText(text, true);
	}
}

} // namespace deluge::gui::menu_item::drum_synth
