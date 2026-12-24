/*
 * BRUNO CHORUS, built to cost what the Deluge's own chorus does.
 *
 * Rates, depths and levels from Ultramaster KR-106, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The chorus of bruno106_chorus.h in whole numbers: the same two lines swept in antiphase, the same modes. The delay
 * lines' treble roll off is a three point average on the way in plus the straight line between two samples on the way
 * out; their input saturation (about 1% at normal levels) is left out. Not affiliated with or endorsed by Roland.
 */

#pragma once

#include "dsp/stereo_sample.h"
#include <cstdint>
#include <span>

namespace deluge::dsp::drum_synth::bruno106 {

class ChorusFast {
public:
	/// The delay memory it needs, in stereo samples
	static constexpr int32_t kLineLength = 512;

	/// Start clean: the caller has cleared the memory
	void reset();
	/// Chorus the buffer in place. mode 1 to 3: I, II, I+II (anything else is I). rate and depth 0 to 127, 64 = the
	/// mode's own.
	void process(std::span<StereoSample> buffer, StereoSample* memory, uint8_t mode, uint8_t rateKnob,
	             uint8_t depthKnob);

private:
	void configure(uint8_t mode, uint8_t rate, uint8_t depth);

	StereoSample last_{0, 0}, before_{0, 0}; ///< The last two inputs
	int32_t write_ = 0;
	uint32_t phase_ = 0;     ///< LFO
	uint32_t increment_ = 0; ///< its step per sample
	int32_t depth_ = 0;      ///< Sweep each way, samples x 2^16, gliding to depthTarget_
	int32_t depthTarget_ = 0;
	int32_t delayL_ = 0, delayR_ = 0;        ///< Where the lines' reads ended, samples x 2^16
	int32_t fade_ = 0;                       ///< Wet in, 0 to 2^30
	uint8_t mode_ = 0;                       ///< Running (0: none yet)
	uint8_t rate_ = 0xFF, depthKnob_ = 0xFF; ///< The knobs configure() was last given
};

} // namespace deluge::dsp::drum_synth::bruno106
