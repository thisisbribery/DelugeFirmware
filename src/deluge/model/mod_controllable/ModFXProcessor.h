/*
 * Copyright © 2024 Mark Adams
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
#include "dsp/drum_synth/bruno106_chorus.h"
#include "dsp/drum_synth/bruno106_chorus_fast.h"
#include "dsp/freq_shift.h"
#include "dsp/stereo_sample.h"
#include "modulation/lfo.h"
#include "util/containers.h"
#include <cstdint>
#include <span>

class ModFXProcessor {

	void setupChorus(const ModFXType& modFXType, int32_t modFXDepth, int32_t* postFXVolume,
	                 UnpatchedParamSet* unpatchedParams, LFOType& modFXLFOWaveType, int32_t& modFXDelayOffset,
	                 int32_t& thisModFXDelayDepth) const;

	/// flanger, phaser, warble - generally any modulated delay tap based effect with feedback
	void setupModFXWFeedback(const ModFXType& modFXType, int32_t modFXDepth, int32_t* postFXVolume,
	                         UnpatchedParamSet* unpatchedParams, LFOType& modFXLFOWaveType, int32_t& modFXDelayOffset,
	                         int32_t& thisModFXDelayDepth, int32_t& feedback) const;
	// not grain!
	template <ModFXType modFXType>
	void processModFXBuffer(std::span<StereoSample> buffer, int32_t modFXRate, int32_t modFXDepth,
	                        LFOType& modFXLFOWaveType, int32_t modFXDelayOffset, int32_t thisModFXDelayDepth,
	                        int32_t feedback, bool stereo);

	template <ModFXType modFXType>
	std::pair<int32_t, int32_t> processModLFOs(int32_t modFXRate, LFOType modFXLFOWaveType);

	template <ModFXType modFXType, bool stereo>
	StereoSample processOneModFXSample(StereoSample sample, int32_t modFXDelayOffset, int32_t thisModFXDelayDepth,
	                                   int32_t feedback, int32_t lfoOutput, int32_t lfo2Output);
	StereoSample processOnePhaserSample(StereoSample sample, int32_t modFXDepth, int32_t feedback, int32_t lfoOutput);

public:
	ModFXProcessor() {
		// Mod FX
		ModFXProcessor::modFXBuffer = nullptr;
		ModFXProcessor::modFXBufferWriteIndex = 0;
		memset(allpassMemory, 0, sizeof(allpassMemory));
	}
	~ModFXProcessor() {
		// Free the mod fx memory
		if (modFXBuffer) {
			delugeDealloc(modFXBuffer);
		}
		disableShift();
	}
	// Phaser
	StereoSample phaserMemory{0, 0};
	StereoSample allpassMemory[kNumAllpassFiltersPhaser];
	StereoSample* modFXBuffer{nullptr};
	uint16_t modFXBufferWriteIndex{0};
	LFO modFXLFO;
	LFO modFXLFOStereo;
	/// BRUNO CHORUS: its state (its delay lines are modFXBuffer) and mode, 1 to 3 (I, II, I+II)
	union {
		deluge::dsp::drum_synth::bruno106::ChorusFast brunoChorus{};
		deluge::dsp::drum_synth::bruno106::Chorus brunoChorusOld; // TEST ONLY: for A/B (cpu_meter::variant)
	};
	uint8_t brunoChorusRunning{0}; ///< 0: neither has been reset since it was last off. 1 brunoChorus, 2 the old one
	uint8_t brunoChorusMode{1};
	/// BRUNO CHORUS's rate and depth, 0 to 127; 64 = the mode's own (the synth's fixed values), so older sounds are
	/// unchanged
	uint8_t brunoChorusRate{64};
	uint8_t brunoChorusDepth{64};
	void processModFX(std::span<StereoSample> buffer, const ModFXType& modFXType, int32_t modFXRate, int32_t modFXDepth,
	                  int32_t* postFXVolume, UnpatchedParamSet* unpatchedParams, bool anySoundComingIn);
	void resetMemory();
	void setupBuffer();
	void disableBuffer();
	/// SHIFT keeps its state and delay lines in its own heap block, only while it's the selected type
	deluge::dsp::FreqShift* freqShift{nullptr};
	void setupShift();
	void disableShift();
	void tickLFO(int32_t numSamples, int32_t phaseIncrement) {
		// Do Mod FX
		modFXLFO.tick(numSamples, phaseIncrement);
	}
};
// helper functions for the mod fx types
namespace modfx {
deluge::vector<std::string_view> getModNames();

const char* getParamName(ModFXType type, ModFXParam param, bool shortName = false);

const char* modFXToString(ModFXType type);
} // namespace modfx
