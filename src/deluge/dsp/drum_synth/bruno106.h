/*
 * BRUNO106: the DCO voice of Ultramaster KR-106 as a Deluge synth engine.
 *
 * Portions Copyright (C) 2026 Karl LaRocca (Ultramaster KR-106, kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: KR-106's Juno-106 levels and curves, with the oscillator rebuilt in whole numbers
 * (bruno106_dco.h) and the Deluge's own envelopes, LFOs, glide, unison and filters around it (the IR3109 filter is
 * dsp/filter/bruno106_fast.h, in the Deluge's filter list). Not affiliated with or endorsed by Roland.
 */

#pragma once

#include <cstdint>

namespace deluge::dsp::drum_synth::bruno106 {

/// KR-106's Juno-106 sub and noise sliders (0 to 1) to their levels in the mix
float subLevel(float slider);
float noiseLevel(float slider);

} // namespace deluge::dsp::drum_synth::bruno106
