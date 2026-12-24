/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <cstdint>

namespace deluge::cpu_meter {
/// TEST BINS ONLY: code paths the bench can put back to the old ones while a song plays (host 03 40 <bits>, echoed in
/// the CPU stream), to time and hear old against new in one bin. 0 = all new. Not for a release.
inline uint8_t variant = 0;
constexpr uint8_t kOldBribersaw = 1; ///< BRIBERSAW holds through its step buffer, its state spread over nine cache lines
constexpr uint8_t kNoPrefetch = 2;   ///< Nothing about a voice's own oscillator is fetched ahead of its render
constexpr uint8_t kRingsInSdram = 4; ///< BRINGS voices live in SDRAM, whatever there is on-chip (from the next note on)
constexpr uint8_t kNoCeiling = 8;
constexpr uint8_t kLongFmRuns = 64; ///< BRINGS' FM model makes 128 samples at once also while its position moves (a change is heard
                                    ///< up to 64 samples later). Can't be echoed: the stream has six bits for these
constexpr uint8_t kProbe = 32; ///< Count what the voices wait for (cpu_probe.h). It costs some CPU itself.
/// Test 10's own code: kOldBribersaw | kNoPrefetch | kRingsInSdram = 7
} // namespace deluge::cpu_meter
