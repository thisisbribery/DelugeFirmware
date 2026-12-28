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
#include "dsp/dx/dx7note.h"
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
              && params::UNPATCHED_PORTAMENTO == 30 && params::UNPATCHED_SATURATION == 13);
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

/// The engines it has (tools/sync_engines.sh there)
PLACE_SDRAM_TEXT bool hasEngine(deluge::dsp::drum_synth::Engine engine) {
	using namespace deluge::dsp::drum_synth;
	return isBruno106(engine) || isBrophet(engine) || isBroog(engine) || isBrash101(engine) || isTribe(engine)
	       || isCyc(engine) || isXia(engine) || engine == Engine::DRUM || engine == Engine::SNARE
	       || engine == Engine::METAL || engine == Engine::GIN || engine == Engine::ULTRAKIK || isRings(engine);
}

/// Whether it has the cables of a sound it plays
PLACE_SDRAM_TEXT bool hasCables(ParamManagerForTimeline* paramManager) {
	PatchCableSet* cables = paramManager->getPatchCableSet();
	int32_t count = 0;
	for (int32_t c = 0; c < cables->numUsablePatchCables; c++) {
		PatchCable const& cable = cables->patchCables[c];
		if (cable.destinationParamDescriptor.getJustTheParam() < params::FIRST_GLOBAL) {
			count++;
		}
	}
	return count <= kSetupCables;
}

PLACE_SDRAM_TEXT bool isUp(ParamManagerForTimeline* paramManager, int32_t param) {
	return paramManager->getPatchedParamSet()->params[param].containsSomething(kOff);
}

/// The FM-1's number for an oscillator (fm1::Wave and StockSet there), or 127
PLACE_SDRAM_TEXT int32_t stockWave(OscType type) {
	switch (type) {
	case OscType::SINE:
		return 0;
	case OscType::TRIANGLE:
		return 1;
	case OscType::SQUARE:
		return 2;
	case OscType::ANALOG_SQUARE:
		return 3;
	case OscType::SAW:
		return 4;
	case OscType::ANALOG_SAW_2:
		return 5;
	case OscType::BRIBERSAW:
		return 6;
	case OscType::CHIP:
		return 7;
	case OscType::DX7:
		return 8;
	default:
		return 127;
	}
}

/// Whether an oscillator is heard, or needed for the other's sync
PLACE_SDRAM_TEXT bool isSourceUsed(Sound& sound, ParamManagerForTimeline* paramManager, int32_t s) {
	return sound.synthMode == SynthMode::RINGMOD || isUp(paramManager, params::LOCAL_OSC_A_VOLUME + s)
	       || (s == 0 && sound.oscillatorSync && isUp(paramManager, params::LOCAL_OSC_B_VOLUME));
}

/// One or two BRIBERSAWs and nothing else, which the FM-1 has a quicker way for
PLACE_SDRAM_TEXT bool isOnlyBribersaw(Sound& sound, ParamManagerForTimeline* paramManager) {
	return sound.synthMode == SynthMode::SUBTRACTIVE && sound.sources[0].oscType == OscType::BRIBERSAW
	       && !isUp(paramManager, params::LOCAL_NOISE_VOLUME) && !isUp(paramManager, params::LOCAL_FOLD)
	       && (sound.sources[1].oscType == OscType::BRIBERSAW || !isUp(paramManager, params::LOCAL_OSC_B_VOLUME));
}

/// SUBTRACTIVE, FM and RING MOD on oscillators the FM-1 has
PLACE_SDRAM_TEXT bool isStock(Sound& sound, ParamManagerForTimeline* paramManager) {
	if (sound.synthMode == SynthMode::FM) {
		return true;
	}
	if (sound.synthMode != SynthMode::SUBTRACTIVE && sound.synthMode != SynthMode::RINGMOD) {
		return false;
	}
	int32_t dxs = 0;
	for (int32_t s = 0; s < kNumSources; s++) {
		if (!isSourceUsed(sound, paramManager, s)) {
			continue;
		}
		Source const& source = sound.sources[s];
		if (stockWave(source.oscType) == 127
		    || (source.oscType == OscType::DX7
		        && (sound.synthMode == SynthMode::RINGMOD || source.dxPatch == nullptr))) {
			return false;
		}
		dxs += source.oscType == OscType::DX7;
	}
	return dxs == 0 || paramManager->getPatchCableSet()->numUsablePatchCables <= kSetupDxCables[dxs];
}

/// Whether the FM-1 has everything the sound's voices use
PLACE_SDRAM_TEXT bool hasVoices(Sound& sound, ParamManagerForTimeline* paramManager) {
	if (!isStock(sound, paramManager)) {
		if (sound.synthMode != SynthMode::SUBTRACTIVE || sound.sources[0].oscType != OscType::DRUM_SYNTH
		    || !hasEngine(sound.sources[0].drumPatch().engine())) {
			return false;
		}
		if (sound.numUnison != 1 && dsp::drum_synth::isRings(sound.sources[0].drumPatch().engine())) {
			return false; // (a resonator a voice there)
		}
		for (int32_t p : {params::LOCAL_OSC_B_VOLUME, params::LOCAL_NOISE_VOLUME, params::LOCAL_FOLD}) {
			if (isUp(paramManager, p)) {
				return false;
			}
		}
	}
	return hasCables(paramManager)
	       && (sound.saturation.drive == 0.f
	           || paramManager->getPatchCableSet()->numUsablePatchCables + kSetupDriveCables <= kSetupCables);
}

// The FM-1's engines read their knobs from these params, in this order (kDrumParams in bribe_voice.cpp)
static_assert(dsp::drum_synth::kDrumControlParams[0] == params::LOCAL_MODULATOR_0_VOLUME
              && dsp::drum_synth::kDrumControlParams[2] == params::LOCAL_MODULATOR_0_FEEDBACK
              && dsp::drum_synth::kDrumControlParams[4] == params::LOCAL_CARRIER_0_FEEDBACK
              && dsp::drum_synth::kDrumControlParams[6] == params::LOCAL_MODULATOR_0_PITCH_ADJUST
              && dsp::drum_synth::kDrumControlParams[8] == params::LOCAL_OSC_A_PHASE_WIDTH
              && dsp::drum_synth::kDrumControlParams[9] == params::LOCAL_OSC_A_WAVE_INDEX
              && dsp::drum_synth::kDrumControlParams[10] == params::LOCAL_OSC_B_WAVE_INDEX
              && dsp::drum_synth::kDrumControlParams[11] == params::LOCAL_OSC_A_START_OFFSET
              && dsp::drum_synth::kDrumControlParams[12] == params::LOCAL_OSC_B_PHASE_WIDTH
              && dsp::drum_synth::kDrumControlParams[13] == params::LOCAL_OSC_B_START_OFFSET
              && params::LOCAL_MODULATOR_0_PITCH_ADJUST == 31 && params::LOCAL_OSC_A_PHASE_WIDTH == 20);

} // namespace

/// Whether the FM-1 can play a kit row: a drum voice it has, with no effects of its own after its filters, so that its
/// voice, filters, level, pan and reverb send are the whole of it
PLACE_SDRAM_TEXT bool canPlayRow(Sound& sound, ParamManagerForTimeline* paramManager) {
	using namespace deluge::dsp::drum_synth;
	if (!hasVoices(sound, paramManager) || sound.numUnison != 1 || sound.modFXType_ != ModFXType::NONE
	    || sound.hasBassAdjusted(paramManager) || sound.hasTrebleAdjusted(paramManager)
	    || sound.isBitcrushingEnabled(paramManager) || sound.isSRREnabled(paramManager)) {
		return false;
	}
	if (isStock(sound, paramManager) && sound.polyphonic == PolyphonyMode::POLY) {
		return false; // (its hits ring on through each other, and a row there is one voice. A row's own is AUTO)
	}
	const Engine engine = sound.sources[0].drumPatch().engine();
	if ((!isStock(sound, paramManager)
	     && (isBruno106(engine) || isBrophet(engine) || isBroog(engine) || isBrash101(engine) || isRings(engine)))
	    || (sound.lpfMode >= FilterMode::BROPHET && sound.lpfMode <= FilterMode::BRASH101
	        && sound.lpfMode != FilterMode::CHIP)) {
		return false; // (the synths and their filters are on its other core)
	}
	ArpeggiatorSettings const* arp = sound.getArpSettings();
	if (arp != nullptr && arp->mode != ArpMode::OFF) {
		return false;
	}
	if (paramManager->getUnpatchedParamSet()->params[params::UNPATCHED_COMPRESSOR_THRESHOLD].containsSomething(0)) {
		return false;
	}
	PatchedParamSet* patched = paramManager->getPatchedParamSet();
	return !patched->params[params::LOCAL_VOICE_FEEDBACK].containsSomething(kOff)
	       && !patched->params[params::GLOBAL_DELAY_FEEDBACK].containsSomething(kOff);
}

PLACE_SDRAM_TEXT bool needsStereo(Sound& sound, ParamManagerForTimeline* paramManager) {
	if (sound.synthMode == SynthMode::SUBTRACTIVE) {
		for (int32_t s = 0; s < kNumSources; s++) {
			if (sound.sources[s].oscType == OscType::BRIBERSAW && sound.sources[s].bsWidth != 0
			    && (s == 0 || isUp(paramManager, params::LOCAL_OSC_B_VOLUME))) {
				return true;
			}
		}
	}
	return sound.voiceSpreadActive() || (sound.unisonStereoSpread != 0 && sound.numUnison > 1)
	       || paramManager->getPatchCableSet()->doesParamHaveSomethingPatchedToIt(params::LOCAL_PAN);
}

PLACE_SDRAM_TEXT uint32_t sentSources(PatchCableSet const& cables) {
	uint32_t from = 0;
	for (int32_t c = 0; c < cables.numUsablePatchCables; c++) {
		const int32_t to = cables.patchCables[c].destinationParamDescriptor.getJustTheParam();
		from |= (to == params::GLOBAL_LFO_FREQ_1) ? 1u : (to == params::GLOBAL_LFO_FREQ_2) ? 2u : 0u;
	}
	from |= 1u << util::to_underlying(PatchSource::SIDECHAIN);
	return from & cables.sourcesPatchedToAnything[GLOBALITY_LOCAL];
}

namespace {
/// The settings: the same for a track and a kit row, but a row's TRIBE voice
PLACE_SDRAM_TEXT int32_t writeAny(Sound& sound, ParamManagerForTimeline* paramManager, bool arpOn, uint8_t generation,
                                  uint8_t* out, bool row, bool any) {
	using deluge::dsp::drum_synth::Patch;
	static_assert(Patch::NUM_PARAMS <= kSetupEngine);
	static_assert(kSetupSaws <= kSetupEngine && kSetupStockBytes <= kSetupEngine);
	const bool saws = !row && isOnlyBribersaw(sound, paramManager);
	const bool stock = !saws && isStock(sound, paramManager);
	any = any || stock;
	auto patch = sound.sources[0].drumPatch();
	int32_t waves[kNumSources] = {}, dxs = 0;
	uint8_t* const start = out;
	*out++ = generation;
	*out++ = kSetupVersion;
	*out++ = ((patch.get(Patch::BRUNO_SAW) != 0) ? 1 : 0) | ((patch.get(Patch::BRUNO_PULSE) != 0) ? 2 : 0)
	         | ((!saws && !stock && patch.get(Patch::SNAPPY_DECAY) != 0) ? 4 : 0)
	         | ((sound.lpfMode == FilterMode::BRUNO106) ? 8 : 0) | (sound.hasFilters() ? 16 : 0)
	         | ((arpOn || sound.envelopeHasSustainEver(0, paramManager)) ? 32 : 0) | (arpOn ? 64 : 0);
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
	const uint32_t sent = sentSources(*paramManager->getPatchCableSet());
	for (int32_t i = 0; i < LFO_COUNT; i++) {
		const bool sentHere = (i == LFO1_ID && (sent & 1) != 0) || (i == LFO3_ID && (sent & 2) != 0);
		*out++ = sentHere ? kSetupSentLfo : util::to_underlying(sound.lfoConfig[i].waveType) & 0x7F;
	}
	for (LFOConfig const& lfo : sound.lfoConfig) {
		const int32_t type = (lfo.syncType == SYNC_TYPE_TRIPLET) ? 1 : (lfo.syncType == SYNC_TYPE_DOTTED) ? 2 : 0;
		*out++ = (type << 4) | std::clamp<int32_t>(lfo.syncLevel, 0, 15);
	}
	while (out < start + kSetupVoiceAt) {
		*out++ = 0;
	}
	// A row's TRIBE voice: which, plus one, its crush and its punch
	const bool tribeRow = row && !stock && deluge::dsp::drum_synth::isTribe(patch.engine());
	*out++ = saws    ? kSetupBribersaw
	         : stock ? kSetupStock
	         : any   ? kSetupAnyVoice
	         : tribeRow
	             ? static_cast<uint8_t>(util::to_underlying(deluge::dsp::drum_synth::tribeKind(patch.engine())) + 1)
	             : 0;
	*out++ = tribeRow ? std::min<uint8_t>(patch.get(Patch::TR_CRUSH), 127) : 0;
	static_assert(util::to_underlying(dsp::SaturationType::NUM_TYPES) <= 7);
	*out++ = ((tribeRow && patch.get(Patch::XIA_PUNCH) != 0) ? 1 : 0)
	         | ((sound.saturation.drive != 0.f) ? (util::to_underlying(sound.saturation.type) + 1) << 1 : 0);
	uint8_t* const countAt = out++;
	*out++ = util::to_underlying(sound.lpfMode);
	*out++ = util::to_underlying(sound.hpfMode);
	*out++ = util::to_underlying(sound.filterRoute);
	*out++ = saws ? kSetupSaws : stock ? kSetupStockBytes : any ? static_cast<uint8_t>(Patch::NUM_PARAMS) : 0;
	if (saws) {
		for (int32_t s = 0; s < kNumSources; s++) {
			Source const& source = sound.sources[s];
			*out++ = (source.oscType == OscType::BRIBERSAW) ? std::clamp<int32_t>(source.bsDensity, 1, 9) : 0;
			*out++ = std::min<uint8_t>(source.bsWidth, 127);
			*out++ = std::min<uint8_t>(source.bsSub, 127);
			*out++ = source.bsSubSquare;
			out = put32(out, sound.oscRetriggerPhase[s]);
		}
		out = put14(out, sound.sources[1].transpose);
		out = put32(out, sound.sources[1].fineTuner.getMultiplier());
	}
	else if (stock) {
		const bool fm = sound.synthMode == SynthMode::FM;
		*out++ = (fm                                      ? 1
		          : sound.synthMode == SynthMode::RINGMOD ? 2
		                                                  : 0)
		         | (sound.oscillatorSync ? 4 : 0) | (sound.modulator1ToModulator0 ? 8 : 0);
		for (int32_t s = 0; s < kNumSources; s++) {
			Source const& source = sound.sources[s];
			const bool unusedDx = source.oscType == OscType::DX7 && !isSourceUsed(sound, paramManager, s);
			const int32_t wave = fm ? 0 : unusedDx ? 127 : stockWave(source.oscType);
			waves[s] = wave;
			const bool sawStack = wave == 6;
			*out++ = wave;
			const bool chip = wave == 7;
			*out++ = sawStack ? std::clamp<int32_t>(source.bsDensity, 1, 9)
			         : chip   ? source.chipModel | (source.chipVolSteps << 3)
			                  : 0;
			*out++ = sawStack ? std::min<uint8_t>(source.bsWidth, 127) : chip ? source.chipMacro : 0;
			*out++ = sawStack ? std::min<uint8_t>(source.bsSub, 127)
			         : chip   ? std::min<uint8_t>(source.chipSpeed, 127)
			                  : 0;
			*out++ = sawStack ? source.bsSubSquare : 0;
			out = put32(out, sound.oscRetriggerPhase[s]);
		}
		out = put14(out, sound.sources[1].transpose);
		out = put32(out, sound.sources[1].fineTuner.getMultiplier());
		for (int32_t m = 0; m < kNumModulators; m++) {
			out = put14(out, sound.modulatorTranspose[m]);
			out = put32(out, sound.modulatorTransposers[m].getMultiplier());
			out = put32(out, sound.modulatorRetriggerPhase[m]);
		}
		for (int32_t s = 0; s < kNumSources; s++) {
			if (waves[s] == 8) {
				DxPatch const& dx = *sound.sources[s].dxPatch;
				for (int32_t i = 0; i < 145; i++) {
					*out++ = dx.params[i] & 0x7F;
				}
				*out++ = dx.params[155] & 0x3F;
				*out++ = dx.engineMode & 0x7F;
				*out++ = std::clamp<int32_t>(dx.random_detune, 0, 127);
				dxs++;
			}
		}
	}
	else if (any) {
		for (uint8_t byte : patch.bytes()) {
			*out++ = byte & 0x7F;
		}
	}
	int32_t count = 0;
	const int32_t most = kSetupDxCables[dxs] - ((sound.saturation.drive != 0.f) ? kSetupDriveCables : 0);
	PatchCableSet* cables = paramManager->getPatchCableSet();
	for (int32_t c = 0; c < cables->numUsablePatchCables && count < most; c++) {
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
                                    uint8_t* out, bool any) {
	if (!hasVoices(sound, paramManager) || sound.numUnison > kSetupUnison) {
		return 0;
	}
	PatchedParamSet* patched = paramManager->getPatchedParamSet();
	any = any || sound.saturation.drive != 0.f || isStock(sound, paramManager)
	      || !deluge::dsp::drum_synth::isBruno106(sound.sources[0].drumPatch().engine())
	      || (sound.lpfMode != FilterMode::BRUNO106 && sound.lpfMode != FilterMode::OFF)
	      || paramManager->getPatchCableSet()->doesParamHaveSomethingPatchedToIt(params::LOCAL_HPF_FREQ);
	for (int32_t p : {params::LOCAL_VOICE_FEEDBACK, params::LOCAL_HPF_FREQ, params::LOCAL_HPF_MORPH}) {
		any = any || patched->params[p].containsSomething(kOff);
	}
	return writeAny(sound, paramManager, arpOn, generation, out, false, any);
}

PLACE_SDRAM_TEXT int32_t writeRowSetup(Sound& sound, ParamManagerForTimeline* paramManager, uint8_t generation,
                                       uint8_t* out) {
	return canPlayRow(sound, paramManager)
	           ? writeAny(sound, paramManager, false, generation, out, true,
	                      isStock(sound, paramManager)
	                          || !deluge::dsp::drum_synth::isTribe(sound.sources[0].drumPatch().engine()))
	           : 0;
}

PLACE_SDRAM_TEXT int32_t write303Setup(Sound& sound, ParamManagerForTimeline* paramManager, uint8_t generation,
                                       uint8_t* out) {
	if (sound.synthMode != SynthMode::TB303) {
		return 0;
	}
	uint8_t* const start = out;
	*out++ = generation;
	*out++ = kSetupVersion;
	*out++ = util::to_underlying(sound.tb303FilterMode);
	*out++ = util::to_underlying(sound.tb303Muffler);
	*out++ = util::to_underlying(sound.tb303Sweep);
	*out++ = (sound.tb303AccentSweep ? 1 : 0) | (sound.tb303HiReso ? 2 : 0) | (sound.tb303FishRange ? 4 : 0)
	         | (sound.tb303V2 ? 8 : 0);
	*out++ = sound.tb303Oversampling;
	out = put32(out, static_cast<int32_t>(sound.tb303Pitch(paramManager) * 65536.f));
	*out++ = (sound.saturation.drive != 0.f) ? util::to_underlying(sound.saturation.type) + 1 : 0;
	return out - start;
}

} // namespace deluge::share
