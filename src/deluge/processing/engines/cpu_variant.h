/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <cstdint>

namespace deluge::cpu_meter {
/// TEST BINS ONLY: code paths the bench can put back to the old ones while a song plays (host 03 40 <bits>, echoed in
/// the CPU stream), to time and hear old against new in one bin. 0 = all new. Not for a release.
inline uint8_t variant = 0;
constexpr uint8_t kOldBrunoOsc = 1;
constexpr uint8_t kOldBrunoFilter = 2;
constexpr uint8_t kOldBrunoChorus = 4;
constexpr uint8_t kNoCeiling = 8;
} // namespace deluge::cpu_meter
