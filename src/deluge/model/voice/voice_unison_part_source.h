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
#include "model/sample/sample.h"
#include <gsl/gsl>

class TimeStretcher;
class VoiceSamplePlaybackGuide;
class Source;
class Voice;
class VoiceSample;
class LivePitchShifter;
class DxVoice;
namespace deluge::dsp {
class Bribersaw;
class Chip;
} // namespace deluge::dsp

class VoiceUnisonPartSource {
public:
	VoiceUnisonPartSource() = default;
	~VoiceUnisonPartSource();
	bool noteOn(Voice* voice, Source* source, VoiceSamplePlaybackGuide* voiceSource, uint32_t samplesLate,
	            uint32_t oscPhase, bool resetEverything, SynthMode synthMode, uint8_t velocity);
	void unassign(bool deletingSong);
	bool getPitchAndSpeedParams(Source* source, VoiceSamplePlaybackGuide* voiceSource, uint32_t* phaseIncrement,
	                            uint32_t* timeStretchRatio, uint32_t* noteLengthInSamples);
	/// This part's BRIBERSAW, got now (saws at random phases) if the source became one while the note was going.
	/// nullptr if there's no memory. From the render, mayAllocate is false: an empty pool gives nullptr for this
	/// buffer and is topped up straight after the render, never from inside it.
	deluge::dsp::Bribersaw* getBribersaw(bool mayAllocate = true);
	/// This part's CHIP, got now (at a random phase) if the source became one while the note was going. nullptr if
	/// there's no memory. mayAllocate as getBribersaw()
	deluge::dsp::Chip* getChip(bool mayAllocate = true);
	/// This part's CHIP if it has one, else nullptr
	[[nodiscard]] const deluge::dsp::Chip* chipIfAny() const {
		return ownOscKind == kOwnOscChip ? static_cast<const deluge::dsp::Chip*>(ownOsc) : nullptr;
	}
	uint32_t getSpeedParamForNoSyncing(Source* source, int32_t phaseIncrement, int32_t pitchAdjustNeutralValue);

	uint32_t oscPos; // FKA phase. No longer used for Sample playback / rate conversion position. Only waves, including
	                 // wavetable.
	uint32_t phaseIncrementStoredValue;
	int32_t carrierFeedback;
	bool active;
	/// Which osc's state ownOsc holds: kOwnOscBribersaw or kOwnOscChip (here, in padding)
	uint8_t ownOscKind = 0;
	static constexpr uint8_t kOwnOscBribersaw = 0;
	static constexpr uint8_t kOwnOscChip = 1;
	VoiceSample* voiceSample = nullptr;
	LivePitchShifter* livePitchShifter = nullptr;
	gsl::owner<DxVoice*> dxVoice = nullptr;
	// Only drum synth sources get one, from a pool, so every other voice stays small
	gsl::owner<deluge::dsp::drum_synth::Voice*> drumVoice = nullptr;
	// RINGS' resonators, only on a drum synth source playing RINGS: tens of KB in SDRAM, from their own pool
	deluge::dsp::drum_synth::rings::Voice* ringsVoice = nullptr;
	// A BRIBERSAW's saw phases or a CHIP's state (ownOscKind says which), only on such a source, from a pool. One
	// pointer for both, so voices stay the size they were
	void* ownOsc = nullptr;

private:
	void releaseOwnOsc();
};
