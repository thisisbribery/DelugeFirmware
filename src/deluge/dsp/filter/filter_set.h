/*
 * Copyright © 2015-2023 Synthstrom Audible Limited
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

#include "definitions_cxx.hpp"
#include "dsp/filter/broog.h"
#include "dsp/filter/brophet.h"
#include "dsp/filter/bruno106_fast.h"
#include "dsp/filter/chip_filter.h"
#include "dsp/filter/hpladder.h"
#include "dsp/filter/lpladder.h"
#include "dsp/filter/svf.h"
#include "model/mod_controllable/filters/filter_config.h"
#include "util/fixedpoint.h"
#include <cstdint>

class Sound;

namespace deluge::dsp::filter {

union LowPass {
	LpLadderFilter ladder;
	SVFilter svf;
	BrophetFilter brophet;
	Bruno106FastFilter bruno106Fast;
	BroogFilter broog;
	ChipFilter chip;
	LowPass() {}
};

union HighPass {
	HpLadderFilter ladder;
	SVFilter svf;
	HighPass() {}
};

class FilterSet {
public:
	FilterSet() { reset(); }
	void reset() { memset(this, 0, sizeof(FilterSet)); }

	int32_t setConfig(q31_t lpfFrequency, q31_t lpfResonance, FilterMode lpfmode, q31_t lpfMorph, q31_t hpfFrequency,
	                  q31_t hpfResonance, FilterMode hpfmode, q31_t hpfMorph, q31_t filterGain, FilterRoute routing,
	                  bool adjustVolumeForHPFResonance, q31_t* overallOscAmplitude);

	/// feedback: the voice FEEDBACK loop's gain (1 = 2^29), 0 for none. The loop goes round the LPF, or the HPF if
	/// only that's on, or round nothing if neither is.
	void renderLong(q31_t* startSample, q31_t* endSample, int32_t numSamples, int32_t sampleIncrememt = 1,
	                q31_t feedback = 0);

	// expects to receive an interleaved stereo stream
	void renderLongStereo(q31_t* startSample, q31_t* endSample, q31_t feedback = 0);

	// used to check whether the filter is used at all
	inline bool isLPFOn() { return LPFOn; }
	/// The LPF has just come in during a note, and the oscillators' level went from gainBefore to gainNow for it: keep
	/// the dry signal it's fading in from at the level it was
	void matchLPFDryLevel(q31_t gainBefore, q31_t gainNow) {
		const float ratio = std::min(static_cast<float>(gainBefore) / static_cast<float>(gainNow), 3.99f);
		const auto gain = static_cast<q31_t>(ratio * (1 << 29));
		if (lpfMode_ == FilterMode::SVF_BAND || lpfMode_ == FilterMode::SVF_NOTCH) {
			lpfilter.svf.dryGain = gain;
		}
		else if (lpfMode_ <= FilterMode::TRANSISTOR_24DB_DRIVE) {
			lpfilter.ladder.dryGain = gain;
		}
	}
	inline bool isHPFOn() { return HPFOn; }
	inline bool isOn() { return HPFOn || LPFOn; }

private:
	FilterMode lpfMode_;
	FilterMode lastLPFMode_;
	FilterMode hpfMode_;
	FilterMode lastHPFMode_;
	FilterRoute routing_;

	// feedback: as renderLong's, 0 when the loop isn't round this filter
	void renderLPFLong(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, q31_t feedback);
	void renderLPFLongStereo(q31_t* startSample, q31_t* endSample, q31_t feedback);
	void renderHPFLongStereo(q31_t* startSample, q31_t* endSample, q31_t feedback);
	void renderHPFLong(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, q31_t feedback);

	// all filters share a state. This is fine since they just hold plain data and initialization is handled by
	// reset/configure calls.  This is faster than using a variant at the cost of not throwing on incorrect access.
	// However since there are no invariants to uphold, the worst case scenario is an audio glitch so whatever
	// This cuts 250 bytes from the size of this class, which is fairly significant since every voice has a filterset
	LowPass lpfilter;
	HighPass hpfilter;

	bool LPFOn;
	bool HPFOn;

	// The voice FEEDBACK loop, per channel
	FeedbackChannel feedbackL_;
	FeedbackChannel feedbackR_;

	// What setConfig() was last given, and returned (community PR #5248). The stock filters only need configuring again
	// when that changes, and reset() zeroes configValid_, so the first setConfig() after it always configures. Bribes'
	// own low passes glide from the setting before to this one, so they are configured until they have arrived.
	struct ConfigArgs {
		q31_t lpfFrequency;
		q31_t lpfResonance;
		q31_t lpfMorph;
		q31_t hpfFrequency;
		q31_t hpfResonance;
		q31_t hpfMorph;
		q31_t filterGain;
		FilterMode lpfMode;
		FilterMode hpfMode;
		FilterRoute routing;
		bool driveMayOversample; // The hot ladder's oversampling also depends on AudioEngine::cpuDireness
		bool operator==(const ConfigArgs&) const = default;
	};
	ConfigArgs lastConfig_;
	q31_t lastFilterGain_;
	bool configValid_;
	[[nodiscard]] bool lowPassSettled(q31_t frequency) const;
};
} // namespace deluge::dsp::filter
