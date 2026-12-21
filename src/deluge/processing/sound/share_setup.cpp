/*
 * Copyright © 2026 thisisbribery
 *
 * This file is part of the Bribeluge firmware, built on The Synthstrom Audible Deluge Firmware.
 *
 * This is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

#include "processing/sound/share_setup.h"
#include "definitions_cxx.hpp"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include "modulation/patch/patch_cable_set.h"
#include "processing/sound/drum_synth_params.h"
#include "processing/sound/sound.h"
#include "util/misc.h"
#include <algorithm>
#include <cstring>
#include <limits>

namespace deluge::share {

namespace params = deluge::modulation::params;

namespace {
constexpr int32_t kOff = std::numeric_limits<int32_t>::min();

// The FM-1 has these numbers too. If one moves, raise kSetupVersion and move it there (bribe_voice.cpp)
static_assert(params::LOCAL_OSC_A_VOLUME == 0 && params::LOCAL_VOLUME == 2 && params::LOCAL_MODULATOR_0_VOLUME == 4
              && params::LOCAL_MODULATOR_0_FEEDBACK == 7 && params::LOCAL_CARRIER_0_FEEDBACK == 9
              && params::LOCAL_LPF_RESONANCE == 11 && params::LOCAL_ENV_0_SUSTAIN == 13 && params::LOCAL_LPF_MORPH == 17
              && params::LOCAL_PAN == 24 && params::LOCAL_LPF_FREQ == 27 && params::LOCAL_PITCH_ADJUST == 28
              && params::LOCAL_OSC_A_PITCH_ADJUST == 29 && params::LOCAL_LFO_LOCAL_FREQ_1 == 34
              && params::LOCAL_ENV_0_ATTACK == 36 && params::LOCAL_ENV_0_DECAY == 40
              && params::LOCAL_ENV_0_RELEASE == 44 && params::FIRST_GLOBAL == 48 && params::GLOBAL_LFO_FREQ_1 == 55
              && params::UNPATCHED_PORTAMENTO == 30);
static_assert(util::to_underlying(PatchSource::LFO_GLOBAL_1) == 0 && util::to_underlying(PatchSource::SIDECHAIN) == 2
              && util::to_underlying(PatchSource::ENVELOPE_0) == 3 && util::to_underlying(PatchSource::LFO_LOCAL_1) == 7
              && util::to_underlying(PatchSource::X) == 9 && util::to_underlying(PatchSource::VELOCITY) == 12
              && util::to_underlying(PatchSource::RANDOM) == 14);
static_assert(util::to_underlying(PolyphonyMode::AUTO) == 0 && util::to_underlying(PolyphonyMode::POLY) == 1
              && util::to_underlying(PolyphonyMode::MONO) == 2 && util::to_underlying(PolyphonyMode::LEGATO) == 3);
static_assert(util::to_underlying(LFOType::SINE) == 0 && util::to_underlying(LFOType::WARBLER) == 6);

PLACE_SDRAM_TEXT uint8_t* put32(uint8_t* out, uint32_t value) {
	for (int32_t shift = 28; shift >= 0; shift -= 7) {
		*out++ = (value >> shift) & 0x7F;
	}
	return out;
}
PLACE_SDRAM_TEXT uint8_t* put14(uint8_t* out, int32_t value) {
	const int32_t v = std::clamp<int32_t>(value + 8192, 0, 16383);
	*out++ = v >> 7;
	*out++ = v & 0x7F;
	return out;
}

/// Whether the FM-1 has everything the sound uses
PLACE_SDRAM_TEXT bool canPlay(Sound& sound, ParamManagerForTimeline* paramManager) {
	using deluge::dsp::drum_synth::Engine;
	if (sound.synthMode != SynthMode::SUBTRACTIVE || sound.sources[0].oscType != OscType::DRUM_SYNTH
	    || !deluge::dsp::drum_synth::isBruno106(sound.sources[0].drumPatch().engine()) || sound.numUnison > kSetupUnison
	    || (sound.lpfMode != FilterMode::BRUNO106 && sound.lpfMode != FilterMode::OFF) || sound.saturation.drive != 0) {
		return false;
	}
	PatchedParamSet* patched = paramManager->getPatchedParamSet();
	for (int32_t p : {params::LOCAL_OSC_B_VOLUME, params::LOCAL_NOISE_VOLUME, params::LOCAL_FOLD,
	                  params::LOCAL_VOICE_FEEDBACK, params::LOCAL_HPF_FREQ, params::LOCAL_HPF_MORPH}) {
		if (patched->params[p].containsSomething(kOff)) {
			return false;
		}
	}
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numUsablePatchCables; c++) {
		PatchCable const& cable = cables->patchCables[c];
		const int32_t to = cable.destinationParamDescriptor.getJustTheParam();
		if (to == params::GLOBAL_LFO_FREQ_1 || to == params::GLOBAL_LFO_FREQ_2) {
			return false;
		}
		if (to < params::FIRST_GLOBAL && (cable.from == PatchSource::SIDECHAIN || to == params::LOCAL_HPF_FREQ)) {
			return false;
		}
	}
	return true;
}

// The FM-1's kit rows read TRIBE's twelve knobs from these params, in this order (kDrumParams in bribe_voice.cpp)
static_assert(dsp::drum_synth::kDrumControlParams[0] == params::LOCAL_MODULATOR_0_VOLUME
              && dsp::drum_synth::kDrumControlParams[2] == params::LOCAL_MODULATOR_0_FEEDBACK
              && dsp::drum_synth::kDrumControlParams[4] == params::LOCAL_CARRIER_0_FEEDBACK
              && dsp::drum_synth::kDrumControlParams[6] == params::LOCAL_MODULATOR_0_PITCH_ADJUST
              && dsp::drum_synth::kDrumControlParams[8] == params::LOCAL_OSC_A_PHASE_WIDTH
              && dsp::drum_synth::kDrumControlParams[9] == params::LOCAL_OSC_A_WAVE_INDEX
              && dsp::drum_synth::kDrumControlParams[10] == params::LOCAL_OSC_B_WAVE_INDEX
              && dsp::drum_synth::kDrumControlParams[11] == params::LOCAL_OSC_A_START_OFFSET
              && params::LOCAL_MODULATOR_0_PITCH_ADJUST == 31 && params::LOCAL_OSC_A_PHASE_WIDTH == 20);

} // namespace

/// Whether the FM-1 can play a kit row: a TRIBE voice with nothing after it the row would do here (its filters open,
/// no effects of its own), so that its voice, level, pan and reverb send are the whole of it
PLACE_SDRAM_TEXT bool canPlayRow(Sound& sound, ParamManagerForTimeline* paramManager) {
	if (sound.synthMode != SynthMode::SUBTRACTIVE || sound.sources[0].oscType != OscType::DRUM_SYNTH
	    || !deluge::dsp::drum_synth::isTribe(sound.sources[0].drumPatch().engine()) || sound.numUnison != 1
	    || sound.saturation.drive != 0 || sound.modFXType_ != ModFXType::NONE || sound.hasBassAdjusted(paramManager)
	    || sound.hasTrebleAdjusted(paramManager) || sound.isBitcrushingEnabled(paramManager)
	    || sound.isSRREnabled(paramManager)) {
		return false;
	}
	ArpeggiatorSettings const* arp = sound.getArpSettings();
	if (arp != nullptr && arp->mode != ArpMode::OFF) {
		return false;
	}
	UnpatchedParamSet* unpatched = paramManager->getUnpatchedParamSet();
	if (unpatched->params[params::UNPATCHED_COMPRESSOR_THRESHOLD].containsSomething(0)) {
		return false;
	}
	PatchedParamSet* patched = paramManager->getPatchedParamSet();
	for (int32_t p : {int32_t{params::LOCAL_OSC_B_VOLUME}, int32_t{params::LOCAL_NOISE_VOLUME}, int32_t{params::LOCAL_FOLD},
	                  int32_t{params::LOCAL_VOICE_FEEDBACK}, int32_t{params::LOCAL_HPF_FREQ}, int32_t{params::LOCAL_HPF_MORPH},
	                  int32_t{params::LOCAL_LPF_MORPH}, int32_t{params::GLOBAL_DELAY_FEEDBACK}}) {
		if (patched->params[p].containsSomething(kOff)) {
			return false;
		}
	}
	// The LPF open, as Voice::render() skips it
	AutoParam& lpf = patched->params[params::LOCAL_LPF_FREQ];
	AutoParam& res = patched->params[params::LOCAL_LPF_RESONANCE];
	if (sound.lpfMode != FilterMode::TRANSISTOR_24DB || lpf.isAutomated() || lpf.getCurrentValue() < 0x7FFFFFD2
	    || res.isAutomated() || res.getCurrentValue() > 0) { // (resonance 25 or less: the open ladder is no filter)
		return false;
	}
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numUsablePatchCables; c++) {
		PatchCable const& cable = cables->patchCables[c];
		const int32_t to = cable.destinationParamDescriptor.getJustTheParam();
		if (to == params::GLOBAL_LFO_FREQ_1 || to == params::GLOBAL_LFO_FREQ_2) {
			return false;
		}
		if (to < params::FIRST_GLOBAL
		    && (cable.from == PatchSource::SIDECHAIN || to == params::LOCAL_HPF_FREQ
		        || (to == params::LOCAL_LPF_FREQ && cable.from != PatchSource::Y))) {
			return false;
		}
	}
	return true;
}

namespace {
/// The settings: the same for a track and a kit row, but a row's TRIBE voice
PLACE_SDRAM_TEXT int32_t writeAny(Sound& sound, ParamManagerForTimeline* paramManager, bool arpOn, uint8_t generation,
                                  uint8_t* out, bool row) {
	using deluge::dsp::drum_synth::Patch;
	auto patch = sound.sources[0].drumPatch();
	uint8_t* const start = out;
	*out++ = generation;
	*out++ = kSetupVersion;
	*out++ = ((patch.get(Patch::BRUNO_SAW) != 0) ? 1 : 0) | ((patch.get(Patch::BRUNO_PULSE) != 0) ? 2 : 0)
	         | ((patch.get(Patch::SNAPPY_DECAY) != 0) ? 4 : 0) | ((sound.lpfMode == FilterMode::BRUNO106) ? 8 : 0)
	         | (sound.hasFilters() ? 16 : 0) | ((arpOn || sound.envelopeHasSustainEver(0, paramManager)) ? 32 : 0)
	         | (arpOn ? 64 : 0);
	*out++ = sound.numUnison;
	*out++ = std::clamp<int32_t>(sound.unisonDetune, 0, 127);
	*out++ = std::min<int32_t>(sound.unisonStereoSpread, 127);
	*out++ = std::min<int32_t>(sound.voiceStereoSpread, 127);
	*out++ = util::to_underlying(sound.voiceSpreadMode) & 0x7F;
	*out++ = util::to_underlying(sound.polyphonic) & 0x7F;
	*out++ = std::min<int32_t>(sound.maxVoiceCount, 127);
	out = put14(out, sound.transpose);
	out = put14(out, sound.sources[0].transpose);
	out = put32(out, sound.sources[0].fineTuner.getMultiplier());
	out = put32(out, sound.fineTuner.getMultiplier());
	out = put32(out, sound.volumeNeutralValueForUnison);
	for (LFOConfig const& lfo : sound.lfoConfig) {
		*out++ = util::to_underlying(lfo.waveType) & 0x7F;
	}
	for (LFOConfig const& lfo : sound.lfoConfig) {
		const int32_t type = (lfo.syncType == SYNC_TYPE_TRIPLET) ? 1 : (lfo.syncType == SYNC_TYPE_DOTTED) ? 2 : 0;
		*out++ = (type << 4) | std::clamp<int32_t>(lfo.syncLevel, 0, 15);
	}
	while (out < start + kSetupFixed - 4) {
		*out++ = 0;
	}
	// A row's TRIBE voice: which, plus one, its crush and its punch
	*out++ = row ? static_cast<uint8_t>(util::to_underlying(deluge::dsp::drum_synth::tribeKind(patch.engine())) + 1) : 0;
	*out++ = row ? std::min<uint8_t>(patch.get(Patch::TR_CRUSH), 127) : 0;
	*out++ = (row && patch.get(Patch::XIA_PUNCH) != 0) ? 1 : 0;
	uint8_t* const countAt = out++;
	int32_t count = 0;
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numUsablePatchCables && count < kSetupCables; c++) {
		PatchCable const& cable = cables->patchCables[c];
		if (cable.destinationParamDescriptor.getJustTheParam() >= params::FIRST_GLOBAL) {
			continue; // The Deluge has those
		}
		out = put32(out, PatchCableSet::getParamId(cable.destinationParamDescriptor, cable.from));
		*out++ = (cable.polarity == Polarity::BIPOLAR) ? 1 : 0;
		count++;
	}
	*countAt = count;
	return out - start;
}
} // namespace

PLACE_SDRAM_TEXT int32_t writeSetup(Sound& sound, ParamManagerForTimeline* paramManager, bool arpOn, uint8_t generation,
                                    uint8_t* out) {
	return canPlay(sound, paramManager) ? writeAny(sound, paramManager, arpOn, generation, out, false) : 0;
}

PLACE_SDRAM_TEXT int32_t writeRowSetup(Sound& sound, ParamManagerForTimeline* paramManager, uint8_t generation,
                                       uint8_t* out) {
	return canPlayRow(sound, paramManager) ? writeAny(sound, paramManager, false, generation, out, true) : 0;
}

} // namespace deluge::share
