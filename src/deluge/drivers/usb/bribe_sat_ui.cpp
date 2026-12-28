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

// The C++ side of bribe_sat_host.c: popups.

#include "definitions.h"
#include "deluge/drivers/usb/bribe_sat_host.h"
#include "extern.h"
#include "hid/display/display.h"
#include "model/settings/runtime_feature_settings.h"

extern "C" PLACE_SDRAM_TEXT int bribeSatEnabled(void) {
	return runtimeFeatureSettings.isOn(RuntimeFeatureSettingType::Fm1Satellite);
}

extern "C" PLACE_SDRAM_TEXT int bribeSatMayUseUI(void) {
	return !sdRoutineLock && display != nullptr;
}

extern "C" PLACE_SDRAM_TEXT void bribeSatPopup(const char* text) {
	display->displayPopup(text);
}

extern "C" PLACE_SDRAM_TEXT void bribeSatPopupVersion() {
	display->displayPopup(display->haveOLED() ? "FM-1 firmware doesn't match" : "OLD");
}
