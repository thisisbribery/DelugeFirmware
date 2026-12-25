/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include <cstdint>

namespace deluge::cpu_meter {
/// TEST BINS ONLY: code paths the bench can put back to the old ones while a song plays (host 03 40 <bits>, echoed in
/// the CPU stream), to time and hear old against new in one bin. 0 = all new. Not for a release.
inline uint8_t variant = 0;
constexpr uint8_t kLightStereo = 1;  ///< BRIBERSAW's stereo ladders worked out in floats (light_ladders.h). Not bit for
                                     ///< bit: for the ear to judge
constexpr uint8_t kCheaperRings = 2; ///< BRINGS' strings and modes go to half rate once nothing much is left over 8
                                     ///< kHz. Sounds a little different: for the ear to judge
constexpr uint8_t kRingsInSdram = 4; ///< BRINGS voices live in SDRAM, whatever there is on-chip (from the next note on)
constexpr uint8_t kNoCeiling = 8;
constexpr uint8_t kKeepSmooth = 16; ///< The Bribe synths never leave out the anti-aliasing at their saws' edges,
                                    ///< however short of CPU it is (stock's saw does without, from cpuDireness 1)
constexpr uint8_t kProbe = 32;     ///< Count what the voices wait for (cpu_probe.h). It costs some CPU itself.
constexpr uint8_t kCoarseMod = 64; ///< BROOG's OSC MOD, FILTER MOD and 3 > 1 FM move every four samples (by their mean
                                   ///< over the four), not every one. Not bit for bit: for the ear to judge
} // namespace deluge::cpu_meter
