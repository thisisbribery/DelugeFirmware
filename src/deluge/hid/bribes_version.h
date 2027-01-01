/*
 * This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
 * License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later
 * version.
 */

#pragma once
#include <cstdint>

/// The Bribeluge version, as Glass is told it (FEATURES, 0x5D) to say when a newer one is out. CHANGE IT IN EVERY
/// RELEASE: left behind, Glass calls the newest firmware out of date. The release checklist has it.
constexpr uint8_t kBribesVersion[3] = {1, 81, 5};
