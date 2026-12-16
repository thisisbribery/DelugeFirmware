/*
 * Copyright © 2014-2023 Synthstrom Audible Limited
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
#include "dsp/drum_synth/drum_synth.h"
#include "memory/lazy_block.h"
#include "model/sample/sample_controls.h"
#include "storage/multi_range/multi_range_array.h"
#include "util/phase_increment_fine_tuner.h"

class Sound;
class ParamManagerForTimeline;
class WaveTable;
class SampleHolder;
class DxPatch;

class Source {
public:
	Source();
	~Source();

	SampleControls sampleControls;

	OscType oscType;

	// These are not valid for Samples
	int16_t transpose;
	int8_t cents;
	/// CHIP's settings, here in padding (a kit row's Sound has no room to spare): MODEL (a Chip::Model), VOL STEPS,
	/// MACRO (a Chip::Macro) and SPEED (the frame rate, 0 to Chip::kMaxSpeed, see Chip::speedHz)
	uint8_t chipModel : 3 {0};
	uint8_t chipVolSteps : 1 {0};
	uint8_t chipMacro : 4 {0};
	uint8_t chipSpeed{25};
	PhaseIncrementFineTuner fineTuner;

	MultiRangeArray ranges;

	DxPatch* dxPatch;
	bool dxPatchChanged = false;
	/// BRIBERSAW: how many saws, 1 to 9 (the centre one, then the sides from the inside out). Here, in padding, as
	/// a kit row's Sound has no room to spare
	uint8_t bsDensity : 7 {7};
	uint8_t bsSubSquare : 1 {0}; ///< BRIBERSAW: the sub is a square (else a saw)
	uint8_t bsWidth{0};          ///< BRIBERSAW: 0 (mono) to 50
	uint8_t bsSub{0};            ///< BRIBERSAW: the sub's level, 0 (off) to 50
	/// The drum engine's settings, only made for a source that uses one: a source that never has reads the defaults.
	/// Kept out of the Source so every kit row's Sound fits a 2 KB allocation.
	[[nodiscard]] const deluge::dsp::drum_synth::Patch& drumPatch() const {
		const auto* patch = drumPatch_.get();
		return patch != nullptr ? *patch : kDefaultDrumPatch;
	}
	/// The settings to change, made now if needed (if there's no memory, changes go to a scratch copy and are lost)
	deluge::dsp::drum_synth::Patch& editDrumPatch();
	/// Makes the patch if it isn't there yet. False if there's no RAM for it: editDrumPatch() then gives a scratch
	/// patch nothing keeps, so a loader must stop rather than read into it.
	[[nodiscard]] bool ensureDrumPatch() { return drumPatch_.getOrMake() != nullptr; }
	static const deluge::dsp::drum_synth::Patch kDefaultDrumPatch;
	deluge::memory::LazyBlock<deluge::dsp::drum_synth::Patch> drumPatch_;
	SampleRepeatMode repeatMode;

	/// True when this source's sample stretches with the CHOP cycle stretcher (see SampleControls::chopStretch)
	[[nodiscard]] bool isChopStretch() const {
		return oscType == OscType::SAMPLE && sampleControls.chopStretch
		       && (sampleControls.pitchAndSpeedAreIndependent || repeatMode == SampleRepeatMode::STRETCH);
	}

	int8_t timeStretchAmount;
	bool offsetWraps : 1 {true}; // When true, start offset wraps the playhead around the sample; when false, it clamps
	/// AUTOSLICE: 0 = off, else how many even slices osc 1's sample region is split into (2 to 64). The start offset
	/// param then picks the slice. In the offset byte's spare bits: a kit row's Sound has no room to spare.
	uint8_t sliceCount : 7 {0};
	[[nodiscard]] bool isSliced() const { return sliceCount >= 2; }
	/// Set the slice count and tell the sample holders, which keep the start of every slice in RAM
	void setSliceCount(int32_t count);

	int16_t defaultRangeI; // -1 means none yet

	bool renderInStereo(Sound* s, SampleHolder* sampleHolder = nullptr);
	void setCents(int32_t newCents);
	void recalculateFineTuner();
	int32_t getLengthInSamplesAtSystemSampleRate(int32_t note, bool forTimeStretching = false);
	void detachAllAudioFiles();
	Error loadAllSamples(bool mayActuallyReadFiles);
	void setReversed(bool newReversed);
	int32_t getRangeIndex(int32_t note);
	MultiRange* getRange(int32_t note);
	MultiRange* getOrCreateFirstRange();
	bool hasAtLeastOneAudioFileLoaded();
	void doneReadingFromFile(Sound* sound);
	bool hasAnyLoopEndPoint();
	OscType getOscType();
	void setOscType(OscType newType);

	DxPatch* ensureDxPatch();

private:
	void destructAllMultiRanges();
};
