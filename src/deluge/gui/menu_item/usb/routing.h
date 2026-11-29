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

#include "drivers/usb/usb_audio.h"
#include "gui/menu_item/selection.h"
#include "gui/menu_item/submenu.h"
#include "hid/display/display.h"
#include "model/output.h"
#include "model/song/song.h"
#include "model/usb_route.h"
#include <iterator>
#include <string>

namespace deluge::gui::menu_item::usb {

/// One of the host's channels, or pairs of them, for the current track - multitrack mode's USB routing
/// Shared by SEND and MAIN: on 7SEG, a submenu entry flashes its name, then scrolls the name with its current value
/// ("SEND 1-2", "MAIN ON"), so the routing reads at a glance without entering each setting
class RouteSelection : public Selection {
public:
	using Selection::Selection;
	void drawName() override {
		if (display->haveOLED()) {
			Selection::drawName(); // OLED submenus already show the value beside the name
			return;
		}
		readCurrentValue();
		const std::string shortName{getName()};
		const auto options = getOptions(OptType::SHORT);
		const std::string withValue = shortName + " " + std::string{options[this->getValue()]};
		display->setFlashScrollText(shortName, withValue);
	}
};

/// Where the track goes over USB: off, one of the host's eight channels (the mono sum), or one of its four pairs
/// (stereo). One destination per track. A song saved with several (USB Audio 1.0 or 2.0's toggles) shows the first and
/// keeps them all until this is changed
class Send final : public RouteSelection {
public:
	using RouteSelection::RouteSelection;

	static constexpr uint16_t kBits[] = {0,
	                                     UsbRoute::CH1,
	                                     UsbRoute::CH2,
	                                     UsbRoute::CH3,
	                                     UsbRoute::CH4,
	                                     UsbRoute::CH5,
	                                     UsbRoute::CH6,
	                                     UsbRoute::CH7,
	                                     UsbRoute::CH8,
	                                     UsbRoute::PAIR12,
	                                     UsbRoute::PAIR34,
	                                     UsbRoute::PAIR56,
	                                     UsbRoute::PAIR78};

	void readCurrentValue() override {
		Output* output = getCurrentOutput();
		uint16_t const route = (output != nullptr) ? output->usbRouting : UsbRoute::DEFAULT;
		int32_t value = 0;
		for (int32_t i = 1; i < (int32_t)std::size(kBits); i++) {
			if (route & kBits[i]) {
				value = i;
				break;
			}
		}
		this->setValue(value);
	}

	void writeCurrentValue() override {
		Output* output = getCurrentOutput();
		if (output == nullptr) {
			return;
		}
		output->usbRouting = static_cast<uint16_t>((output->usbRouting & UsbRoute::MAIN) | kBits[this->getValue()]);
	}

	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_OFF),           l10n::getView(STRING_FOR_USB_CHANNEL_1),
		        l10n::getView(STRING_FOR_USB_CHANNEL_2), l10n::getView(STRING_FOR_USB_CHANNEL_3),
		        l10n::getView(STRING_FOR_USB_CHANNEL_4), l10n::getView(STRING_FOR_USB_CHANNEL_5),
		        l10n::getView(STRING_FOR_USB_CHANNEL_6), l10n::getView(STRING_FOR_USB_CHANNEL_7),
		        l10n::getView(STRING_FOR_USB_CHANNEL_8), l10n::getView(STRING_FOR_USB_PAIR_12),
		        l10n::getView(STRING_FOR_USB_PAIR_34),   l10n::getView(STRING_FOR_USB_PAIR_56),
		        l10n::getView(STRING_FOR_USB_PAIR_78)};
	}
};

/// Whether the track is still heard on the Deluge's own outputs and headphones. OFF makes USB its only way out
class Main final : public RouteSelection {
public:
	using RouteSelection::RouteSelection;

	void readCurrentValue() override {
		Output* output = getCurrentOutput();
		this->setValue((output == nullptr || output->isInMainMix()) ? 1 : 0);
	}

	void writeCurrentValue() override {
		Output* output = getCurrentOutput();
		if (output == nullptr) {
			return;
		}
		if (this->getValue() != 0) {
			output->usbRouting |= UsbRoute::MAIN;
		}
		else {
			output->usbRouting &= static_cast<uint16_t>(~UsbRoute::MAIN);
		}
	}

	deluge::vector<std::string_view> getOptions(OptType optType) override {
		(void)optType;
		using enum l10n::String;
		return {l10n::getView(STRING_FOR_OFF), l10n::getView(STRING_FOR_ON)};
	}
};

/// Multitrack mode's per-track USB routing. Shown only in multitrack mode, and only for tracks that make audio: not
/// MIDI or CV. A kit is routed as a whole, from its menu with AFFECT ENTIRE on
class RoutingSubmenu final : public Submenu {
public:
	using Submenu::Submenu;

	bool isRelevant(ModControllableAudio* modControllable, int32_t whichThing) const override {
		OutputType const type = getCurrentOutputType();
		return usbAudioMultitrackActive() && type != OutputType::MIDI_OUT && type != OutputType::CV;
	}
};

} // namespace deluge::gui::menu_item::usb
