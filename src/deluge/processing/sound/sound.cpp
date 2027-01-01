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

#include "processing/sound/sound.h"
#include "definitions.h"
#include "definitions_cxx.hpp"
#include "dsp/block_ops.h"
#include "dsp/dx/engine.h"
#include "dsp/oscillators/chip.h"
#include "dsp/soft_ceiling.h"
#include "dsp/timestretch/chop_stretch.h"
#include "gui/l10n/l10n.h"
#include "gui/ui/root_ui.h"
#include "gui/ui/sound_editor.h"
#include "gui/views/affect_all.h"
#include "gui/views/scenes.h"
#include "gui/views/view.h"
#include "hid/buttons.h"
#include "hid/display/display.h"
#include "hid/led/indicator_leds.h"
#include "hid/matrix/matrix_driver.h"
#include "io/midi/midi_engine.h"
#include "memory/fast_allocator.h"
#include "memory/general_memory_allocator.h"
#include "memory/make_after_render.h"
#include "model/action/action.h"
#include "model/action/action_logger.h"
#include "model/clip/instrument_clip.h"
#include "model/drum/drum_gates.h"
#include "model/instrument/kit.h"
#include "model/model_stack.h"
#include "model/sample/sample.h"
#include "model/sample/sample_low_level_reader.h"
#include "model/settings/runtime_feature_settings.h"
#include "model/song/clip_iterators.h"
#include "model/song/song.h"
#include "model/timeline_counter.h"
#include "model/voice/voice.h"
#include "model/voice/voice_sample.h"
#include "modulation/arpeggiator.h"
#include "modulation/envelope.h"
#include "modulation/params/param.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include "modulation/patch/patch_cable_set.h"
#include "modulation/patch/patcher.h"
#include "playback/playback_handler.h"
#include "processing/engines/audio_engine.h"
#include "processing/sample_slices.h"
#include "processing/sound/share_fx.h"
#include "processing/sound/share_link.h"
#include "processing/sound/sound_instrument.h"
#include "storage/audio/audio_file_manager.h"
#include "storage/flash_storage.h"
#include "storage/multi_range/multi_wave_table_range.h"
#include "storage/multi_range/multisample_range.h"
#include "storage/storage_manager.h"
#include "util/comparison.h"
#include "util/exceptions.h"
#include "util/firmware_version.h"
#include "util/functions.h"
#include "util/misc.h"
#include <algorithm>
#include <array>
#include <bits/ranges_algo.h>
#include <limits>
#include <ranges>

#include "processing/engines/cpu_meter.h"
#include "processing/sound/drum_synth_params.h"

namespace params = deluge::modulation::params;

extern "C" {
#include "RZA1/mtu/mtu.h"
#include "scheduler_api.h"
}

constexpr Patcher::Config kPatcherConfigForSound = {
    .firstParam = params::FIRST_GLOBAL,
    .firstNonVolumeParam = params::FIRST_GLOBAL_NON_VOLUME,
    .firstHybridParam = params::FIRST_GLOBAL_HYBRID,
    .firstExpParam = params::FIRST_GLOBAL_EXP,
    .endParams = params::kNumParams,
    .globality = GLOBALITY_GLOBAL,
};

Sound::Sound() : patcher(kPatcherConfigForSound, globalSourceValues, paramFinalValues) {
	unpatchedParamKind_ = params::Kind::UNPATCHED_SOUND;

	oscRetriggerPhase.fill(0xFFFFFFFF);

	modFXType_ = ModFXType::NONE;

	lpfMode = FilterMode::TRANSISTOR_24DB; // Good for samples, I think

	postReverbVolumeLastTime = -1; // Special state to make it grab the actual value the first time it's rendered

	// LFO
	modKnobs[0][1].paramDescriptor.setToHaveParamOnly(params::GLOBAL_VOLUME_POST_FX);
	modKnobs[0][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_PAN);

	modKnobs[1][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_LPF_FREQ);
	modKnobs[1][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_LPF_RESONANCE);

	modKnobs[2][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_ENV_0_ATTACK);
	modKnobs[2][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_ENV_0_RELEASE);

	modKnobs[3][1].paramDescriptor.setToHaveParamOnly(params::GLOBAL_DELAY_RATE);
	modKnobs[3][0].paramDescriptor.setToHaveParamOnly(params::GLOBAL_DELAY_FEEDBACK);

	modKnobs[4][0].paramDescriptor.setToHaveParamOnly(params::GLOBAL_REVERB_AMOUNT);

	modKnobs[5][1].paramDescriptor.setToHaveParamOnly(params::GLOBAL_LFO_FREQ_1);

	modKnobs[4][1].paramDescriptor.setToHaveParamAndSource(params::GLOBAL_VOLUME_POST_REVERB_SEND,
	                                                       PatchSource::SIDECHAIN);
	modKnobs[5][0].paramDescriptor.setToHaveParamAndSource(params::LOCAL_PITCH_ADJUST, PatchSource::LFO_GLOBAL_1);

	modKnobs[6][1].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START + params::UNPATCHED_STUTTER_RATE);
	modKnobs[6][0].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START + params::UNPATCHED_PORTAMENTO);

	modKnobs[7][1].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START
	                                                  + params::UNPATCHED_SAMPLE_RATE_REDUCTION);
	modKnobs[7][0].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START + params::UNPATCHED_BITCRUSHING);
	expressionSourcesChangedAtSynthLevel.reset();

	paramLPF.p = PARAM_LPF_OFF;

	doneReadingFromFile();
	AudioEngine::sounds.push_back(this);
}

void Sound::initParams(ParamManager* paramManager) {

	ModControllableAudio::initParams(paramManager);

	UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();
	unpatchedParams->kind = params::Kind::UNPATCHED_SOUND;

	unpatchedParams->params[params::UNPATCHED_PORTAMENTO].setCurrentValueBasicForSetup(-2147483648);
	unpatchedParams->params[params::UNPATCHED_PALM].setCurrentValueBasicForSetup(2147483647); // Open: the patch as is

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	patchedParams->params[params::LOCAL_VOLUME].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_OSC_A_VOLUME].setCurrentValueBasicForSetup(2147483647);
	patchedParams->params[params::LOCAL_OSC_B_VOLUME].setCurrentValueBasicForSetup(2147483647);
	patchedParams->params[params::GLOBAL_VOLUME_POST_FX].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::GLOBAL_VOLUME_POST_FX, kDefaultSoundVolumeUserValue));
	patchedParams->params[params::GLOBAL_VOLUME_POST_REVERB_SEND].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_FOLD].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_VOICE_FEEDBACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_HPF_RESONANCE].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_HPF_FREQ].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_HPF_MORPH].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_LPF_MORPH].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_PITCH_ADJUST].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::GLOBAL_REVERB_AMOUNT].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::GLOBAL_DELAY_RATE].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::GLOBAL_ARP_RATE].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::GLOBAL_DELAY_FEEDBACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_CARRIER_0_FEEDBACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_CARRIER_1_FEEDBACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_MODULATOR_0_FEEDBACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_MODULATOR_1_FEEDBACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_MODULATOR_0_VOLUME].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_MODULATOR_1_VOLUME].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_OSC_A_PHASE_WIDTH].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_OSC_B_PHASE_WIDTH].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_ENV_1_ATTACK].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_1_ATTACK, 20));
	patchedParams->params[params::LOCAL_ENV_1_DECAY].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_1_DECAY, 20));
	patchedParams->params[params::LOCAL_ENV_1_SUSTAIN].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_1_SUSTAIN, 25));
	patchedParams->params[params::LOCAL_ENV_1_RELEASE].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_1_RELEASE, 20));
	patchedParams->params[params::LOCAL_LFO_LOCAL_FREQ_1].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::GLOBAL_LFO_FREQ_1].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::GLOBAL_LFO_FREQ_1, 30));
	patchedParams->params[params::LOCAL_LFO_LOCAL_FREQ_2].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::GLOBAL_LFO_FREQ_2].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::GLOBAL_LFO_FREQ_2, 30));
	patchedParams->params[params::LOCAL_PAN].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_OSC_A_START_OFFSET].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_OSC_B_START_OFFSET].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_NOISE_VOLUME].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::GLOBAL_MOD_FX_DEPTH].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::GLOBAL_MOD_FX_RATE].setCurrentValueBasicForSetup(0);
	patchedParams->params[params::LOCAL_OSC_A_PITCH_ADJUST].setCurrentValueBasicForSetup(0);       // Don't change
	patchedParams->params[params::LOCAL_OSC_B_PITCH_ADJUST].setCurrentValueBasicForSetup(0);       // Don't change
	patchedParams->params[params::LOCAL_MODULATOR_0_PITCH_ADJUST].setCurrentValueBasicForSetup(0); // Don't change
	patchedParams->params[params::LOCAL_MODULATOR_1_PITCH_ADJUST].setCurrentValueBasicForSetup(0); // Don't change
}

void Sound::setupAsSample(ParamManagerForTimeline* paramManager) {

	polyphonic = PolyphonyMode::AUTO;
	lpfMode = FilterMode::TRANSISTOR_24DB;

	sources[0].oscType = OscType::SAMPLE;
	sources[1].oscType = OscType::SAMPLE;

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();

	patchedParams->params[params::LOCAL_OSC_B_VOLUME].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_ENV_0_ATTACK].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_ATTACK, 0));
	patchedParams->params[params::LOCAL_ENV_0_DECAY].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_DECAY, 20));
	patchedParams->params[params::LOCAL_ENV_0_SUSTAIN].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_SUSTAIN, 50));
	patchedParams->params[params::LOCAL_ENV_0_RELEASE].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_RELEASE, 0));

	patchedParams->params[params::LOCAL_LPF_RESONANCE].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_LPF_FREQ].setCurrentValueBasicForSetup(2147483647);

	modKnobs[6][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_PITCH_ADJUST);

	paramManager->getPatchCableSet()->numPatchCables = 1;
	paramManager->getPatchCableSet()->patchCables[0].setup(
	    PatchSource::VELOCITY, params::LOCAL_VOLUME,
	    getParamFromUserValue(params::PATCH_CABLE, kSampleDrumVelocityCableUserValue));

	setupDefaultExpressionPatching(paramManager);

	doneReadingFromFile();
}

void Sound::setupAsDrumSynth(ParamManagerForTimeline* paramManager, deluge::dsp::drum_synth::Preset preset,
                             deluge::dsp::drum_synth::Engine cycEngine,
                             const deluge::dsp::drum_synth::gin::KitSound* ginSound,
                             deluge::dsp::drum_synth::gin::KitRow ginRow,
                             const deluge::dsp::drum_synth::TribeRow* tribe) {
	using deluge::dsp::drum_synth::Preset;
	const bool gin = ginSound != nullptr || deluge::dsp::drum_synth::isGin(cycEngine);
	const bool cyc = deluge::dsp::drum_synth::isCyc(cycEngine);
	const bool ultrakik = deluge::dsp::drum_synth::isUltrakik(cycEngine);
	const deluge::dsp::drum_synth::TribeRow* tribeRow = (tribe != nullptr) ? tribe
	                                                    : deluge::dsp::drum_synth::isTribe(cycEngine)
	                                                        ? &deluge::dsp::drum_synth::tribeRow(cycEngine)
	                                                        : nullptr;
	const deluge::dsp::drum_synth::gin::KitSound& ginKitSound =
	    (ginSound != nullptr) ? *ginSound : deluge::dsp::drum_synth::gin::defaultSound();

	const deluge::dsp::drum_synth::RowSetup row =
	    gin                     ? deluge::dsp::drum_synth::rowSetupForGinSound(ginKitSound, ginRow)
	    : (tribeRow != nullptr) ? deluge::dsp::drum_synth::rowSetupForTribe(*tribeRow)
	    : (cyc || ultrakik)     ? deluge::dsp::drum_synth::rowSetupForEngine(cycEngine)
	                            : deluge::dsp::drum_synth::rowSetupFor(preset);

	polyphonic = row.choke ? PolyphonyMode::CHOKE : PolyphonyMode::AUTO;
	lpfMode = FilterMode::TRANSISTOR_24DB;
	if (row.kick) {
		sideChainSendLevel = kSideChainSendFull;
	}

	sources[0].oscType = OscType::DRUM_SYNTH;
	if (gin) {
		sources[0].editDrumPatch().setGinSound(ginKitSound);
	}
	else if (cyc) {
		sources[0].editDrumPatch().setCycPreset(cycEngine);
	}
	else if (ultrakik) {
		sources[0].editDrumPatch().setUltrakikPreset();
	}
	else if (tribeRow != nullptr) {
		sources[0].editDrumPatch().setTribe(*tribeRow);
	}
	else {
		sources[0].editDrumPatch().setPreset(preset);
	}
	sources[0].editDrumPatch().set(deluge::dsp::drum_synth::Patch::SNAPPY_DECAY,
	                               deluge::dsp::drum_synth::snappyByDefault(sources[0].drumPatch().engine()) ? 1 : 0);
	sources[0].transpose = row.transpose;
	sources[0].setCents(row.cents);
	sources[1].oscType = OscType::SINE;

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();

	patchedParams->params[params::LOCAL_OSC_B_VOLUME].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_ENV_0_ATTACK].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_ATTACK, 0));
	patchedParams->params[params::LOCAL_ENV_0_DECAY].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_DECAY, row.decay));
	patchedParams->params[params::LOCAL_ENV_0_SUSTAIN].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_SUSTAIN, row.sustain));
	patchedParams->params[params::LOCAL_ENV_0_RELEASE].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_RELEASE, row.release));

	patchedParams->params[params::LOCAL_LPF_RESONANCE].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_LPF_FREQ].setCurrentValueBasicForSetup(2147483647);
	if (row.hpf >= 0) {
		patchedParams->params[params::LOCAL_HPF_FREQ].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_HPF_FREQ, row.hpf));
	}

	// The engine's continuous settings live on Deluge params
	const auto controls = gin                     ? deluge::dsp::drum_synth::ginControlsFor(ginKitSound)
	                      : (tribeRow != nullptr) ? deluge::dsp::drum_synth::tribeControlsFor(*tribeRow)
	                                              : deluge::dsp::drum_synth::controlsFromPatch(sources[0].drumPatch());
	for (int32_t i = 0; i < deluge::dsp::drum_synth::DrumControls::NUM_SLOTS; i++) {
		patchedParams->params[deluge::dsp::drum_synth::kDrumControlParams[i]].setCurrentValueBasicForSetup(
		    controls.values[i]);
	}
	// The LXR voices' own decay shapes their hits
	if (row.engineDecay >= 0) {
		using deluge::dsp::drum_synth::DrumControls;
		patchedParams->params[deluge::dsp::drum_synth::kDrumControlParams[DrumControls::COMMON_DECAY]]
		    .setCurrentValueBasicForSetup(DrumControls::fromValue(row.engineDecay));
	}
	for (const auto& [p, userValue] : deluge::dsp::drum_synth::kDrumSynthEnvelope2) {
		patchedParams->params[p].setCurrentValueBasicForSetup(getParamFromUserValue(p, userValue));
	}

	// Custom 1 tunes the drum; Custom 2 / Custom 3 carry the engine's key settings
	setDrumSynthKnobs(sources[0].drumPatch().engine());

	paramManager->getPatchCableSet()->numPatchCables = 1;
	paramManager->getPatchCableSet()->patchCables[0].setup(
	    PatchSource::VELOCITY, params::LOCAL_VOLUME,
	    getParamFromUserValue(params::PATCH_CABLE, kSampleDrumVelocityCableUserValue));
	// TRIBE's accent: velocity also strikes harder, as an accented step on the 808 and 909 does
	if (tribeRow != nullptr) {
		paramManager->getPatchCableSet()->numPatchCables = 2;
		paramManager->getPatchCableSet()->patchCables[1].setup(
		    PatchSource::VELOCITY,
		    deluge::dsp::drum_synth::kDrumControlParams[deluge::dsp::drum_synth::DrumControls::TR_ATTACK],
		    getParamFromUserValue(params::PATCH_CABLE, deluge::dsp::drum_synth::kTribeAccentCable));
	}

	setupDefaultExpressionPatching(paramManager);

	doneReadingFromFile();
}

void Sound::setupAsDefaultSynth(ParamManager* paramManager) {

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	patchedParams->params[params::LOCAL_OSC_B_VOLUME].setCurrentValueBasicForSetup(0x47AE1457);
	patchedParams->params[params::LOCAL_LPF_RESONANCE].setCurrentValueBasicForSetup(0xA2000000);
	patchedParams->params[params::LOCAL_LPF_FREQ].setCurrentValueBasicForSetup(0x10000000);
	patchedParams->params[params::LOCAL_ENV_0_ATTACK].setCurrentValueBasicForSetup(0x80000000);
	patchedParams->params[params::LOCAL_ENV_0_DECAY].setCurrentValueBasicForSetup(0xE6666654);
	patchedParams->params[params::LOCAL_ENV_0_SUSTAIN].setCurrentValueBasicForSetup(0x7FFFFFFF);
	patchedParams->params[params::LOCAL_ENV_0_RELEASE].setCurrentValueBasicForSetup(0x851EB851);
	patchedParams->params[params::LOCAL_ENV_1_ATTACK].setCurrentValueBasicForSetup(0xA3D70A37);
	patchedParams->params[params::LOCAL_ENV_1_DECAY].setCurrentValueBasicForSetup(0xA3D70A37);
	patchedParams->params[params::LOCAL_ENV_1_SUSTAIN].setCurrentValueBasicForSetup(0xFFFFFFE9);
	patchedParams->params[params::LOCAL_ENV_1_RELEASE].setCurrentValueBasicForSetup(0xE6666654);
	patchedParams->params[params::GLOBAL_VOLUME_POST_FX].setCurrentValueBasicForSetup(0x50000000);

	paramManager->getPatchCableSet()->patchCables[0].setup(PatchSource::NOTE, params::LOCAL_LPF_FREQ, 0x08F5C28C);
	paramManager->getPatchCableSet()->patchCables[1].setup(PatchSource::ENVELOPE_1, params::LOCAL_LPF_FREQ, 0x1C28F5B8);
	paramManager->getPatchCableSet()->patchCables[2].setup(PatchSource::VELOCITY, params::LOCAL_LPF_FREQ, 0x0F5C28F0);
	paramManager->getPatchCableSet()->patchCables[3].setup(PatchSource::VELOCITY, params::LOCAL_VOLUME, 0x3FFFFFE8);

	paramManager->getPatchCableSet()->numPatchCables = 4;

	setupDefaultExpressionPatching(paramManager);

	lpfMode = FilterMode::TRANSISTOR_24DB; // Good for samples, I think

	sources[0].oscType = OscType::SAW;
	sources[1].transpose = -12;

	numUnison = 4;
	unisonDetune = 10;

	transpose = -12;

	doneReadingFromFile();
}

PLACE_SDRAM_TEXT void Sound::resetOldDrumSynthControls(ParamManager* paramManager) {
	using deluge::dsp::drum_synth::DrumControls;
	using deluge::dsp::drum_synth::kDrumControlParams;
	if (sources[0].oscType != OscType::DRUM_SYNTH || !sources[0].drumPatch().needsControlDefaults()
	    || !paramManager->containsAnyMainParamCollections()) {
		return;
	}
	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	const deluge::dsp::drum_synth::Patch& patch = sources[0].drumPatch();
	// Saved before the drive and decay controls existed: their params hold whatever they held, so start them neutral
	if (patch.savedBeforeControls()) {
		patchedParams->params[kDrumControlParams[DrumControls::COMMON_DECAY]].setCurrentValueBasicForSetup(
		    DrumControls::fromValue(127));
		patchedParams->params[kDrumControlParams[DrumControls::LXR_DRIVE]].setCurrentValueBasicForSetup(
		    DrumControls::fromValue(0));
	}
	// Saved before GIN's EQ frequency became a control: it's in the patch, and its param (osc 1's sample start offset)
	// holds whatever it held
	if (patch.savedBeforeGinEqControl()) {
		patchedParams->params[kDrumControlParams[DrumControls::GIN_EQ_FREQ]].setCurrentValueBasicForSetup(
		    deluge::dsp::drum_synth::isGin(patch.engine())
		        ? DrumControls::fromValue(patch.get(deluge::dsp::drum_synth::Patch::GIN_EQ_FREQ))
		        : 0);
	}
	// Saved before the Bribe engines' switches lived on params: their params hold whatever they held, so they follow
	// the saved switches
	if (patch.savedBeforeSwitchParams()) {
		DrumControls controls;
		for (int32_t i = 0; i < DrumControls::NUM_SLOTS; i++) {
			controls.values[i] = patchedParams->getValue(kDrumControlParams[i]);
		}
		deluge::dsp::drum_synth::clearSwitchSlots(controls, patch.engine());
		for (int32_t i = 0; i < DrumControls::NUM_SLOTS; i++) {
			patchedParams->params[kDrumControlParams[i]].setCurrentValueBasicForSetup(controls.values[i]);
		}
	}
}

void Sound::possiblySetupDefaultExpressionPatching(ParamManager* paramManager) {
	resetOldDrumSynthControls(paramManager);

	if (song_firmware_version < FirmwareVersion::official({4, 0, 0, "beta"})) {

		if (!paramManager->getPatchCableSet()->isSourcePatchedToSomethingManuallyCheckCables(PatchSource::AFTERTOUCH)
		    && !paramManager->getPatchCableSet()->isSourcePatchedToSomethingManuallyCheckCables(PatchSource::X)
		    && !paramManager->getPatchCableSet()->isSourcePatchedToSomethingManuallyCheckCables(PatchSource::Y)) {

			setupDefaultExpressionPatching(paramManager);
		}
	}
}

void Sound::setupDefaultExpressionPatching(ParamManager* paramManager) {
	PatchCableSet* patchCableSet = paramManager->getPatchCableSet();

	if (patchCableSet->numPatchCables >= kMaxNumPatchCables) {
		return;
	}
	patchCableSet->patchCables[patchCableSet->numPatchCables++].setup(PatchSource::AFTERTOUCH, params::LOCAL_VOLUME,
	                                                                  getParamFromUserValue(params::PATCH_CABLE, 33));

	if (patchCableSet->numPatchCables >= kMaxNumPatchCables) {
		return;
	}

	if (synthMode == SynthMode::FM) {
		patchCableSet->patchCables[patchCableSet->numPatchCables++].setup(
		    PatchSource::Y, params::LOCAL_MODULATOR_0_VOLUME, getParamFromUserValue(params::PATCH_CABLE, 15));
	}
	else {
		patchCableSet->patchCables[patchCableSet->numPatchCables++].setup(
		    PatchSource::Y, params::LOCAL_LPF_FREQ, getParamFromUserValue(params::PATCH_CABLE, 20));
	}
}

void Sound::setupAsBlankSynth(ParamManager* paramManager, bool is_dx) {

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	patchedParams->params[params::LOCAL_OSC_B_VOLUME].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_LPF_FREQ].setCurrentValueBasicForSetup(2147483647);
	patchedParams->params[params::LOCAL_LPF_RESONANCE].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_ENV_0_ATTACK].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[params::LOCAL_ENV_0_DECAY].setCurrentValueBasicForSetup(
	    getParamFromUserValue(params::LOCAL_ENV_0_DECAY, 20));
	patchedParams->params[params::LOCAL_ENV_0_SUSTAIN].setCurrentValueBasicForSetup(2147483647);
	if (is_dx) {
		sources[0].oscType = OscType::DX7;
		sources[0].ensureDxPatch(); // initializes DX engine if this is the first dx7patch
		// velocity is forwarded to dx7 engine, don't do master volume
		paramManager->getPatchCableSet()->numPatchCables = 0;
		patchedParams->params[params::LOCAL_ENV_0_RELEASE].setCurrentValueBasicForSetup(2147483647); // 30 ish
	}
	else {
		patchedParams->params[params::LOCAL_ENV_0_RELEASE].setCurrentValueBasicForSetup(-2147483648);

		paramManager->getPatchCableSet()->numPatchCables = 1;
		paramManager->getPatchCableSet()->patchCables[0].setup(PatchSource::VELOCITY, params::LOCAL_VOLUME,
		                                                       getParamFromUserValue(params::PATCH_CABLE, 50));
	}

	setupDefaultExpressionPatching(paramManager);

	doneReadingFromFile();
}

void Sound::sendKickToSidechain(char const* name) {
	using namespace deluge::dsp::drum_synth;
	if (sources[0].oscType != OscType::DRUM_SYNTH) {
		return;
	}
	const Engine engine = sources[0].drumPatch().engine();
	// The LXR drum voice and GIN play toms and more too, so those go by name, as kick samples do
	const bool named =
	    name != nullptr && (strcasestr(name, "kick") || strcasestr(name, "kik") || strcasestr(name, "bd"));
	if (engine == Engine::CYC_KIK || engine == Engine::TR_KICK || isUltrakik(engine)
	    || ((engine == Engine::DRUM || isGin(engine)) && named)) {
		sideChainSendLevel = kSideChainSendFull;
	}
}

PLACE_SDRAM_TEXT void Sound::setDrumSynthKnobs(deluge::dsp::drum_synth::Engine engine) {
	using deluge::dsp::drum_synth::DrumControls;
	using deluge::dsp::drum_synth::Engine;
	using deluge::dsp::drum_synth::kDrumControlParams;
	using deluge::dsp::drum_synth::lxrControlSlot;
	using deluge::dsp::drum_synth::Patch;

	if (engine == Engine::NUM_ENGINES) {
		// Not a drum synth: the Deluge's defaults
		modKnobs[2][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_ENV_0_ATTACK);
		modKnobs[2][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_ENV_0_RELEASE);
		modKnobs[5][1].paramDescriptor.setToHaveParamOnly(params::GLOBAL_LFO_FREQ_1);
		modKnobs[5][0].paramDescriptor.setToHaveParamAndSource(params::LOCAL_PITCH_ADJUST, PatchSource::LFO_GLOBAL_1);
		modKnobs[7][1].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START
		                                                  + params::UNPATCHED_SAMPLE_RATE_REDUCTION);
		modKnobs[7][0].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START + params::UNPATCHED_BITCRUSHING);
		return;
	}

	// The slots on mod rate / mod depth (the sweep: how fast, how deep) and Custom 2 / Custom 3 (voicing), as v1.11
	// laid them out. Kept when Pad Guides is off.
	struct Layout {
		int32_t rate, depth, custom2, custom3;
	};
	Layout layout;
	switch (engine) {
	case Engine::DRUM:
		layout = {lxrControlSlot(Patch::PITCH_DECAY), lxrControlSlot(Patch::PITCH_AMOUNT),
		          lxrControlSlot(Patch::FM_AMOUNT), lxrControlSlot(Patch::MOD_COARSE)};
		break;
	case Engine::SNARE:
		layout = {lxrControlSlot(Patch::PITCH_DECAY), lxrControlSlot(Patch::PITCH_AMOUNT),
		          lxrControlSlot(Patch::NOISE_MIX), lxrControlSlot(Patch::NOISE_CUTOFF)};
		break;
	case Engine::METAL:
		// No pitch sweep: the transient is its attack
		layout = {lxrControlSlot(Patch::TRANS_PITCH), lxrControlSlot(Patch::TRANS_VOLUME),
		          lxrControlSlot(Patch::FM_AMOUNT), lxrControlSlot(Patch::FM2_AMOUNT)};
		break;
	case Engine::TIA:
		// No sweep: operators 2 and 3's modulation depths shape the hit instead
		layout = {DrumControls::TIA_BLENDEX2, DrumControls::TIA_BLENDEX3, DrumControls::TIA_BLENDEX1,
		          DrumControls::TIA_FREQ1};
		break;
	case Engine::IIA:
		layout = {DrumControls::IIA_SHAPE, DrumControls::IIA_STRIKE, DrumControls::IIA_WEIGHT, DrumControls::IIA_ALLOY};
		break;
	case Engine::GIN:
		// The pitch modulation, then the tone / noise mix and the noise filter, as on GIN's own front panel
		layout = {DrumControls::GIN_MOD_RATE, DrumControls::GIN_MOD_AMOUNT, DrumControls::GIN_MIX,
		          DrumControls::GIN_NOISE_FREQ};
		break;
	case Engine::ULTRAKIK:
		// The sweep, then fold and grit
		layout = {DrumControls::UK_SWEEP_TIME, DrumControls::UK_SWEEP, DrumControls::UK_FOLD, DrumControls::UK_GRIT};
		break;
	case Engine::TR_KICK:
	case Engine::TR_SNARE:
	case Engine::TR_CLAP:
	case Engine::TR_TOM:
	case Engine::TR_RIM:
	case Engine::TR_HAT:
	case Engine::TR_CYMBAL:
	case Engine::TR_COWBELL:
		// TRIBE, as the Cycles: the sweep, then MORPH and TONE
		layout = {DrumControls::TR_SWEEP_TIME, DrumControls::TR_SWEEP, DrumControls::TR_MORPH, DrumControls::TR_TONE};
		break;
	case Engine::RINGS:
		// Bow and position, then brightness and structure: with damping on the decay knob, all of Rings' knobs
		layout = {DrumControls::RINGS_BOW, DrumControls::RINGS_POSITION, DrumControls::RINGS_BRIGHTNESS,
		          DrumControls::RINGS_STRUCTURE};
		break;
	case Engine::BROPHET:
		// A synth: mod rate / depth are the Deluge's vibrato (LFO 1 rate, LFO 1 to pitch), as on any synth. Osc B's
		// detune and osc A's pulse width on Custom 2 / 3.
		layout = {-1, -1, DrumControls::BROPHET_FINE_B, DrumControls::BROPHET_PW_A};
		break;
	case Engine::BRUNO106:
		// A synth: vibrato on mod rate / depth, as BROPHET. Sub and pulse width on Custom 2 / 3.
		layout = {-1, -1, DrumControls::BRUNO_SUB, DrumControls::BRUNO_PW};
		break;
	case Engine::BROOG:
		// A synth: vibrato on mod rate / depth, as BROPHET. Oscillator 2's FREQUENCY and the MODULATION wheel on
		// Custom 2 / 3.
		layout = {-1, -1, DrumControls::BROOG_OSC2_FREQ, DrumControls::BROOG_MOD_AMOUNT};
		break;
	case Engine::BRASH101:
		// A synth: vibrato on mod rate / depth, as BROPHET. Sub and pulse width on Custom 2 / 3, as BRUNO106.
		layout = {-1, -1, DrumControls::BRASH_SUB, DrumControls::BRASH_PW};
		break;
	default:
		// The Cyc engines: Sweep / Contour, Color / Shape
		layout = {DrumControls::CYC_MACRO3, DrumControls::CYC_MACRO4, DrumControls::CYC_MACRO1,
		          DrumControls::CYC_MACRO2};
		break;
	}

	// Pad Guides: the knobs follow the standard drum layout. Mod rate / depth are the pitch envelope's speed / amount
	// (Contour / Sweep on the Cyc engines), Custom 2 / 3 the characters. An engine without a pitch envelope leaves mod
	// rate / depth as on any sound.
	if (runtimeFeatureSettings.isOn(RuntimeFeatureSettingType::PadGuides)) {
		using deluge::dsp::drum_synth::sharedControlSlot;
		using deluge::dsp::drum_synth::StandardSlot;
		const int32_t speed = sharedControlSlot(engine, StandardSlot::PITCH_ENV_SPEED);
		const int32_t amount = sharedControlSlot(engine, StandardSlot::PITCH_ENV_AMOUNT);
		if (speed >= 0 && amount >= 0) {
			layout.rate = speed;
			layout.depth = amount;
		}
		else {
			layout.rate = layout.depth = -1;
		}
		layout.custom2 = sharedControlSlot(engine, StandardSlot::CHARACTER_A);
		layout.custom3 = sharedControlSlot(engine, StandardSlot::CHARACTER_B);
	}

	if (deluge::dsp::drum_synth::isSynthEngine(engine)) {
		// A synth: the Deluge's own attack and release
		modKnobs[2][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_ENV_0_ATTACK);
		modKnobs[2][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_ENV_0_RELEASE);
	}
	else {
		modKnobs[2][1].paramDescriptor.setToHaveParamOnly(
		    kDrumControlParams[deluge::dsp::drum_synth::driveSlot(engine)]);
		modKnobs[2][0].paramDescriptor.setToHaveParamOnly(
		    kDrumControlParams[deluge::dsp::drum_synth::decaySlot(engine)]);
	}
	if (layout.rate >= 0) {
		modKnobs[5][1].paramDescriptor.setToHaveParamOnly(kDrumControlParams[layout.rate]);
		modKnobs[5][0].paramDescriptor.setToHaveParamOnly(kDrumControlParams[layout.depth]);
	}
	else {
		modKnobs[5][1].paramDescriptor.setToHaveParamOnly(params::GLOBAL_LFO_FREQ_1);
		modKnobs[5][0].paramDescriptor.setToHaveParamAndSource(params::LOCAL_PITCH_ADJUST, PatchSource::LFO_GLOBAL_1);
	}
	modKnobs[7][1].paramDescriptor.setToHaveParamOnly(kDrumControlParams[layout.custom2]);
	modKnobs[7][0].paramDescriptor.setToHaveParamOnly(kDrumControlParams[layout.custom3]);
	// Custom 1 tunes the drum. Set here, not only in a new kit, as kit files saved without a knob layout load with a
	// synth's (Custom 1 on portamento)
	modKnobs[6][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_PITCH_ADJUST);
}

void Sound::setTb303Knobs(bool tb303) {
	constexpr int32_t kPortamento = params::UNPATCHED_START + params::UNPATCHED_PORTAMENTO;
	constexpr int32_t kDecimation = params::UNPATCHED_START + params::UNPATCHED_SAMPLE_RATE_REDUCTION;
	constexpr int32_t kBitcrush = params::UNPATCHED_START + params::UNPATCHED_BITCRUSHING;
	if (tb303) {
		// PALM stays on whichever knob it was put: this runs each time a 303 loads too
		auto put = [&](int32_t mode, int32_t upper, int32_t p) {
			ParamDescriptor& knob = modKnobs[mode][upper].paramDescriptor;
			if (!knob.isSetToParamWithNoSource(params::UNPATCHED_START + params::UNPATCHED_PALM)) {
				knob.setToHaveParamOnly(p);
			}
		};
		put(2, 1, kTb303DriveParam);
		put(2, 0, kTb303AmpDecayParam);
		put(5, 1, kTb303DecayParam);
		put(5, 0, kTb303EnvModParam);
		put(6, 0, kTb303SlideParam);
		// Custom 2 is Shikaka Piranha's filter FM (Accent was here until v1.51; it has its pad and the menu)
		put(7, 1, kTb303FilterFmParam);
		put(7, 0, kTb303WaveformParam);
		return;
	}
	// Each knob's Deluge default, put back where a 303 knob is (this layout's, or v1.7's)
	auto holds303 = [](const ParamDescriptor& descriptor) {
		for (int32_t p : {kTb303DriveParam, kTb303AmpDecayParam, kTb303DecayParam, kTb303EnvModParam, kTb303SlideParam,
		                  kTb303AccentParam, kTb303WaveformParam, kTb303FilterFmParam}) {
			if (descriptor.isSetToParamWithNoSource(p)) {
				return true;
			}
		}
		return false;
	};
	auto restore = [&](int32_t mode, int32_t upper, int32_t p) {
		if (holds303(modKnobs[mode][upper].paramDescriptor)) {
			modKnobs[mode][upper].paramDescriptor.setToHaveParamOnly(p);
		}
	};
	restore(2, 1, params::LOCAL_ENV_0_ATTACK);
	restore(2, 0, params::LOCAL_ENV_0_RELEASE);
	restore(5, 1, params::GLOBAL_LFO_FREQ_1);
	if (holds303(modKnobs[5][0].paramDescriptor)) {
		modKnobs[5][0].paramDescriptor.setToHaveParamAndSource(params::LOCAL_PITCH_ADJUST, PatchSource::LFO_GLOBAL_1);
	}
	restore(6, 0, kPortamento);
	restore(7, 1, kDecimation);
	restore(7, 0, kBitcrush);
}

PLACE_SDRAM_TEXT char const* Sound::getPatchedParamDisplayNameOverride(int32_t p) {
	using deluge::dsp::drum_synth::DrumControls;
	using deluge::dsp::drum_synth::Patch;
	using enum deluge::l10n::String;

	if (sources[0].oscType != OscType::DRUM_SYNTH) {
		return nullptr;
	}
	const int32_t slot = deluge::dsp::drum_synth::drumSlotForParam(p);
	if (slot < 0) {
		return nullptr;
	}

	const auto engine = sources[0].drumPatch().engine();
	if (deluge::dsp::drum_synth::isBrophet(engine)) {
		const auto name = deluge::dsp::drum_synth::brophetKnobName(slot);
		return (name == EMPTY_STRING) ? nullptr : deluge::l10n::get(name);
	}
	if (deluge::dsp::drum_synth::isBruno106(engine)) {
		const auto name = deluge::dsp::drum_synth::bruno106KnobName(slot);
		return (name == EMPTY_STRING) ? nullptr : deluge::l10n::get(name);
	}
	if (deluge::dsp::drum_synth::isBroog(engine)) {
		const auto name = deluge::dsp::drum_synth::broogKnobName(slot);
		return (name == EMPTY_STRING) ? nullptr : deluge::l10n::get(name);
	}
	if (deluge::dsp::drum_synth::isBrash101(engine)) {
		const auto name = deluge::dsp::drum_synth::brash101KnobName(slot);
		return (name == EMPTY_STRING) ? nullptr : deluge::l10n::get(name);
	}
	if (deluge::dsp::drum_synth::isRings(engine)) {
		const auto name = deluge::dsp::drum_synth::ringsKnobName(slot);
		return (name == EMPTY_STRING) ? nullptr : deluge::l10n::get(name);
	}
	if (deluge::dsp::drum_synth::isUltrakik(engine)) {
		return deluge::l10n::get(deluge::dsp::drum_synth::ultrakikKnobName(slot));
	}
	if (deluge::dsp::drum_synth::isTribe(engine)) {
		return deluge::l10n::get(deluge::dsp::drum_synth::tribeKnobName(engine, slot));
	}
	if (deluge::dsp::drum_synth::isGin(engine)) {
		return deluge::l10n::get(deluge::dsp::drum_synth::ginKnobName(slot));
	}
	if (deluge::dsp::drum_synth::isCyc(engine)) {
		return (slot <= DrumControls::CYC_DRIVE || slot == DrumControls::COMMON_DECAY)
		           ? deluge::l10n::get(deluge::dsp::drum_synth::cycKnobName(engine, slot))
		           : nullptr;
	}
	if (deluge::dsp::drum_synth::isLxr(engine)) {
		if (slot == DrumControls::LXR_DRIVE) {
			return deluge::l10n::get(STRING_FOR_XIA_DRIVE);
		}
		if (slot == DrumControls::COMMON_DECAY) {
			return deluge::l10n::get(STRING_FOR_XIA_DECAY);
		}
	}
	if (deluge::dsp::drum_synth::isXia(engine)) {
		const bool tia = engine == deluge::dsp::drum_synth::Engine::TIA;
		switch (slot) {
		case DrumControls::TIA_BLENDEX1:
			return deluge::l10n::get(tia ? STRING_FOR_TIA_BLENDEX1 : STRING_FOR_IIA_WEIGHT);
		case DrumControls::TIA_BLENDEX2:
			return deluge::l10n::get(tia ? STRING_FOR_TIA_BLENDEX2 : STRING_FOR_IIA_ALLOY);
		case DrumControls::TIA_BLENDEX3:
			return deluge::l10n::get(tia ? STRING_FOR_TIA_BLENDEX3 : STRING_FOR_IIA_SHAPE);
		case DrumControls::DRIVE:
			return deluge::l10n::get(STRING_FOR_XIA_DRIVE);
		case DrumControls::ENGINE_DECAY:
			return deluge::l10n::get(STRING_FOR_XIA_DECAY);
		case DrumControls::TIA_FREQ1:
			return deluge::l10n::get(tia ? STRING_FOR_TIA_FREQ1 : STRING_FOR_IIA_STRIKE);
		case DrumControls::TIA_FREQ2:
			return tia ? deluge::l10n::get(STRING_FOR_TIA_FREQ2) : nullptr;
		case DrumControls::TIA_FREQ3:
			return tia ? deluge::l10n::get(STRING_FOR_TIA_FREQ3) : nullptr;
		default:
			return nullptr;
		}
	}

	// The LXR setting this engine keeps on that slot
	for (uint8_t i = 0; i < Patch::NUM_PARAMS; i++) {
		const auto param = static_cast<Patch::Param>(i);
		if (deluge::dsp::drum_synth::lxrControlSlot(param) != slot || !Patch::isUsedBy(param, engine)) {
			continue;
		}
		switch (param) {
		case Patch::PITCH_AMOUNT:
			return deluge::l10n::get(STRING_FOR_DRUM_PITCH_AMOUNT);
		case Patch::PITCH_DECAY:
			return deluge::l10n::get(STRING_FOR_DRUM_PITCH_DECAY);
		case Patch::PITCH_SLOPE:
			return deluge::l10n::get(STRING_FOR_DRUM_PITCH_SLOPE);
		case Patch::FM_AMOUNT:
			return deluge::l10n::get(STRING_FOR_DRUM_FM_AMOUNT);
		case Patch::MOD_COARSE:
			return deluge::l10n::get(STRING_FOR_DRUM_MOD_COARSE);
		case Patch::MOD_FINE:
			return deluge::l10n::get(STRING_FOR_DRUM_MOD_FINE);
		case Patch::FM2_AMOUNT:
			return deluge::l10n::get(STRING_FOR_DRUM_FM2_AMOUNT);
		case Patch::MOD2_COARSE:
			return deluge::l10n::get(STRING_FOR_DRUM_MOD2_COARSE);
		case Patch::MOD2_FINE:
			return deluge::l10n::get(STRING_FOR_DRUM_MOD2_FINE);
		case Patch::NOISE_MIX:
			return deluge::l10n::get(STRING_FOR_DRUM_NOISE_MIX);
		case Patch::NOISE_PITCH:
			return deluge::l10n::get(STRING_FOR_DRUM_NOISE_PITCH);
		case Patch::NOISE_CUTOFF:
			return deluge::l10n::get(STRING_FOR_DRUM_NOISE_CUTOFF);
		case Patch::NOISE_RESONANCE:
			return deluge::l10n::get(STRING_FOR_DRUM_NOISE_RESONANCE);
		case Patch::TRANS_VOLUME:
			return deluge::l10n::get(STRING_FOR_DRUM_TRANSIENT_VOLUME);
		case Patch::TRANS_PITCH:
			return deluge::l10n::get(STRING_FOR_DRUM_TRANSIENT_PITCH);
		default:
			return nullptr;
		}
	}
	return nullptr;
}

ModFXType Sound::getModFXType() {
	return modFXType_;
}

// Returns false if not enough ram
bool Sound::setModFXType(ModFXType newType) {

	if (newType == ModFXType::SHIFT) {
		modfx.setupShift();
		if (modfx.freqShift == nullptr) {
			return false;
		}
	}
	else {
		modfx.disableShift();
	}

	if (util::one_of(newType, {ModFXType::FLANGER, ModFXType::CHORUS, ModFXType::CHORUS_STEREO, ModFXType::WARBLE,
	                           ModFXType::DIMENSION, ModFXType::BRUNO_CHORUS})) {
		modfx.setupBuffer();
		disableGrain();
	}
	else if (newType == ModFXType::GRAIN) {
		enableGrain();
		modfx.disableBuffer();
	}
	else {
		modfx.disableBuffer();
		disableGrain();
	}

	modFXType_ = newType;
	return true;
}

void Sound::patchedParamPresetValueChanged(uint8_t p, ModelStackWithSoundFlags* modelStack, int32_t oldValue,
                                           int32_t newValue) {

	recalculatePatchingToParam(p, (ParamManagerForTimeline*)modelStack->paramManager);

	// If we just enabled an oscillator, we need to calculate voices' phase increments
	if (oldValue == -2147483648 && newValue != -2147483648) {

		// This will make inactive any voiceSources which currently have no volume. Ideally we'd only tell it to do the
		// consideration for the oscillator in question, but oh well

		switch (p) {
		case params::LOCAL_OSC_A_VOLUME:
		case params::LOCAL_OSC_B_VOLUME:
		case params::LOCAL_MODULATOR_0_VOLUME:
		case params::LOCAL_MODULATOR_1_VOLUME:
			recalculateAllVoicePhaseIncrements(modelStack);
		}
	}
}

void Sound::recalculatePatchingToParam(uint8_t p, ParamManagerForTimeline* paramManager) {

	Destination* destination = paramManager->getPatchCableSet()->getDestinationForParam(p);
	if (destination != nullptr) {
		// Pretend those sources have changed, and the param will update - for
		// each Voice too if local.
		sourcesChanged |= destination->sources;
		return;
	}

	// Otherwise, if nothing patched there...

	// Whether global...
	if (p >= params::FIRST_GLOBAL) {
		patcher.recalculateFinalValueForParamWithNoCables(p, *this, *paramManager);
		return;
	}

	// Or local (do to each voice)...
	for (ActiveVoice& voice : voices_) {
		voice->patcher.recalculateFinalValueForParamWithNoCables(p, *this, *paramManager);
	}
}

#define ENSURE_PARAM_MANAGER_EXISTS                                                                                    \
	if (!paramManager->containsAnyMainParamCollections()) {                                                            \
		Error error = createParamManagerForLoading(paramManager);                                                      \
		if (error != Error::NONE)                                                                                      \
			return error;                                                                                              \
	}                                                                                                                  \
	ParamCollectionSummary* unpatchedParamsSummary = paramManager->getUnpatchedParamSetSummary();                      \
	UnpatchedParamSet* unpatchedParams = (UnpatchedParamSet*)unpatchedParamsSummary->paramCollection;                  \
	ParamCollectionSummary* patchedParamsSummary = paramManager->getPatchedParamSetSummary();                          \
	PatchedParamSet* patchedParams = (PatchedParamSet*)patchedParamsSummary->paramCollection;

// paramManager only required for old old song files, or for presets (because you'd be wanting to extract the
// defaultParams into it). arpSettings optional - no need if you're loading a new V2.0 song where Instruments are all
// separate from Clips and won't store any arp stuff.
Error Sound::readTagFromFileOrError(Deserializer& reader, char const* tagName, ParamManagerForTimeline* paramManager,
                                    int32_t readAutomationUpToPos, ArpeggiatorSettings* arpSettings, Song* song) {

	if (!strcmp(tagName, "osc1")) {
		reader.match('{');
		Error error = readSourceFromFile(reader, 0, paramManager, readAutomationUpToPos);
		if (error != Error::NONE) {
			return error;
		}
		reader.exitTag("osc1", true);
	}

	else if (!strcmp(tagName, "osc2")) {
		reader.match('{');
		Error error = readSourceFromFile(reader, 1, paramManager, readAutomationUpToPos);
		if (error != Error::NONE) {
			return error;
		}
		reader.exitTag("osc2", true);
	}

	else if (!strcmp(tagName, "mode")) {
		char const* contents = reader.readTagOrAttributeValue();
		if (synthMode != SynthMode::RINGMOD) { // Compatibility with old XML files
			synthMode = stringToSynthMode(contents);
		}
		if (synthMode == SynthMode::TB303 && !ensureTb303()) {
			synthMode = SynthMode::SUBTRACTIVE;
		}
		// Uart::print("synth mode set to: ");
		// Uart::println(synthMode);
		reader.exitTag("mode");
	}

	// Backwards-compatible reading of old-style oscs, from pre-mid-2016 files
	else if (!strcmp(tagName, "oscillatorA")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {

			if (!strcmp(tagName, "type")) {
				sources[0].oscType = stringToOscType(reader.readTagOrAttributeValue());
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "volume")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_VOLUME,
				                         readAutomationUpToPos);
				reader.exitTag("volume");
			}
			else if (!strcmp(tagName, "phaseWidth")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_PHASE_WIDTH,
				                         readAutomationUpToPos);
				reader.exitTag("phaseWidth");
			}
			else if (!strcmp(tagName, "note")) {
				int32_t presetNote = std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 1, 127);

				sources[0].transpose += presetNote - 60;
				sources[1].transpose += presetNote - 60;
				modulatorTranspose[0] += presetNote - 60;
				modulatorTranspose[1] += presetNote - 60;
				reader.exitTag("note");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("oscillatorA", true);
	}

	else if (!strcmp(tagName, "oscillatorB")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "type")) {
				sources[1].oscType = stringToOscType(reader.readTagOrAttributeValue());
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "volume")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_VOLUME,
				                         readAutomationUpToPos);
				reader.exitTag("volume");
			}
			else if (!strcmp(tagName, "phaseWidth")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_PHASE_WIDTH,
				                         readAutomationUpToPos);
				// setParamPresetValue(params::LOCAL_OSC_B_PHASE_WIDTH, stringToInt(reader.readTagContents()) <<
				// 1); // Special case - pw values are stored at half size in file
				reader.exitTag("phaseWidth");
			}
			else if (!strcmp(tagName, "transpose")) {
				sources[1].transpose += reader.readTagOrAttributeValueInt();
				reader.exitTag("transpose");
			}
			else if (!strcmp(tagName, "cents")) {
				sources[1].cents = reader.readTagOrAttributeValueInt();
				reader.exitTag("cents");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("oscillatorB", true);
	}

	else if (!strcmp(tagName, "modulator1")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "volume")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_0_VOLUME,
				                         readAutomationUpToPos);
				reader.exitTag("volume");
			}
			else if (!strcmp(tagName, "transpose")) {
				modulatorTranspose[0] += reader.readTagOrAttributeValueInt();
				reader.exitTag("transpose");
			}
			else if (!strcmp(tagName, "cents")) {
				modulatorCents[0] = reader.readTagOrAttributeValueInt();
				reader.exitTag("cents");
			}
			else if (!strcmp(tagName, "retrigPhase")) {
				modulatorRetriggerPhase[0] = reader.readTagOrAttributeValueInt();
				reader.exitTag("retrigPhase");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("modulator1", true);
	}

	else if (!strcmp(tagName, "modulator2")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "volume")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_1_VOLUME,
				                         readAutomationUpToPos);
				reader.exitTag("volume");
			}
			else if (!strcmp(tagName, "transpose")) {
				modulatorTranspose[1] += reader.readTagOrAttributeValueInt();
				reader.exitTag("transpose");
			}
			else if (!strcmp(tagName, "cents")) {
				modulatorCents[1] = reader.readTagOrAttributeValueInt();
				reader.exitTag("cents");
			}
			else if (!strcmp(tagName, "retrigPhase")) {
				modulatorRetriggerPhase[1] = reader.readTagOrAttributeValueInt();
				reader.exitTag("retrigPhase");
			}
			else if (!strcmp(tagName, "toModulator1")) {
				modulator1ToModulator0 = reader.readTagOrAttributeValueInt();
				if (modulator1ToModulator0 != 0) {
					modulator1ToModulator0 = 1;
				}
				reader.exitTag("toModulator1");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("modulator2", true);
	}

	else if (!strcmp(tagName, "transpose")) {
		transpose = reader.readTagOrAttributeValueInt();
		reader.exitTag("transpose");
	}
	else if (!strcmp(tagName, "cents")) {
		cents = reader.readTagOrAttributeValueInt();
		reader.exitTag("cents");
	}

	else if (!strcmp(tagName, "noiseVolume")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_NOISE_VOLUME, readAutomationUpToPos);
		reader.exitTag("noiseVolume");
	}

	else if (!strcmp(tagName,
	                 "portamento")) { // This is here for compatibility only for people (Lou and Ian) who saved songs
		                              // with firmware in September 2016
		ENSURE_PARAM_MANAGER_EXISTS
		unpatchedParams->readParam(reader, unpatchedParamsSummary, params::UNPATCHED_PORTAMENTO, readAutomationUpToPos);
		reader.exitTag("portamento");
	}

	// For backwards compatibility. If off, switch off for all operators
	else if (!strcmp(tagName, "oscillatorReset")) {
		int32_t value = reader.readTagOrAttributeValueInt();
		if (!value) {
			for (int32_t s = 0; s < kNumSources; s++) {
				oscRetriggerPhase[s] = 0xFFFFFFFF;
			}
			for (int32_t m = 0; m < kNumModulators; m++) {
				modulatorRetriggerPhase[m] = 0xFFFFFFFF;
			}
		}
		reader.exitTag("oscillatorReset");
	}

	else if (!strcmp(tagName, "unison")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "num")) {
				int32_t contents = reader.readTagOrAttributeValueInt();
				numUnison = std::max((int32_t)0, std::min((int32_t)kMaxNumVoicesUnison, contents));
				reader.exitTag("num");
			}
			else if (!strcmp(tagName, "detune")) {
				int32_t contents = reader.readTagOrAttributeValueInt();
				unisonDetune = std::clamp(contents, 0_i32, kMaxUnisonDetune);
				reader.exitTag("detune");
			}
			else if (!strcmp(tagName, "spread")) {
				int32_t contents = reader.readTagOrAttributeValueInt();
				unisonStereoSpread = std::clamp(contents, 0_i32, kMaxUnisonStereoSpread);
				reader.exitTag("spread");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("unison", true);
	}

	// PALM's switch
	else if (!strcmp(tagName, "palmOn")) {
		palmOn = reader.readTagOrAttributeValueInt() != 0 && !isDrum();
		if (palmOn) {
			(void)palmTone_.getOrMake(); // (Ready for the first note, rather than made after it)
		}
		reader.exitTag("palmOn");
	}

	// Bribes VOICE > SPREAD
	else if (!strcmp(tagName, "voiceSpread")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "amount")) {
				voiceStereoSpread = std::clamp(reader.readTagOrAttributeValueInt(), 0_i32, kMaxVoiceStereoSpread);
				reader.exitTag("amount");
			}
			else if (!strcmp(tagName, "mode")) {
				voiceSpreadMode =
				    static_cast<VoiceSpreadMode>(std::clamp(reader.readTagOrAttributeValueInt(), 0_i32,
				                                            (int32_t)util::to_underlying(VoiceSpreadMode::PING_PONG)));
				reader.exitTag("mode");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("voiceSpread", true);
	}

	else if (!strcmp(tagName, "oscAPitchAdjust")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_PITCH_ADJUST, readAutomationUpToPos);
		reader.exitTag("oscAPitchAdjust");
	}

	else if (!strcmp(tagName, "oscBPitchAdjust")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_PITCH_ADJUST, readAutomationUpToPos);
		reader.exitTag("oscBPitchAdjust");
	}

	else if (!strcmp(tagName, "mod1PitchAdjust")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_0_PITCH_ADJUST,
		                         readAutomationUpToPos);
		reader.exitTag("mod1PitchAdjust");
	}

	else if (!strcmp(tagName, "mod2PitchAdjust")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_1_PITCH_ADJUST,
		                         readAutomationUpToPos);
		reader.exitTag("mod2PitchAdjust");
	}

	// Stuff from the early-2016 format, for compatibility
	else if (!strcmp(tagName, "fileName")) {
		ENSURE_PARAM_MANAGER_EXISTS

		MultisampleRange* range = (MultisampleRange*)sources[0].getOrCreateFirstRange();
		if (!range) {
			return Error::INSUFFICIENT_RAM;
		}

		range->getAudioFileHolder()->filePath.set(reader.readTagOrAttributeValue());
		sources[0].oscType = OscType::SAMPLE;
		paramManager->getPatchedParamSet()->params[params::LOCAL_ENV_0_ATTACK].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_ENV_0_ATTACK, 0));
		paramManager->getPatchedParamSet()->params[params::LOCAL_ENV_0_DECAY].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_ENV_0_DECAY, 20));
		paramManager->getPatchedParamSet()->params[params::LOCAL_ENV_0_SUSTAIN].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_ENV_0_SUSTAIN, 50));
		paramManager->getPatchedParamSet()->params[params::LOCAL_ENV_0_RELEASE].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_ENV_0_RELEASE, 0));
		paramManager->getPatchedParamSet()->params[params::LOCAL_OSC_A_VOLUME].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_OSC_B_VOLUME, 50));
		paramManager->getPatchedParamSet()->params[params::LOCAL_OSC_B_VOLUME].setCurrentValueBasicForSetup(
		    getParamFromUserValue(params::LOCAL_OSC_B_VOLUME, 0));

		reader.exitTag("fileName");
	}

	else if (!strcmp(tagName, "cents")) {
		int8_t newCents = reader.readTagOrAttributeValueInt();
		// We don't need to call the setTranspose method here, because this will get called soon anyway, once the sample
		// rate is known
		sources[0].cents = (std::max((int8_t)-50, std::min((int8_t)50, newCents)));
		reader.exitTag("cents");
	}
	else if (!strcmp(tagName, "continuous")) {
		sources[0].repeatMode = static_cast<SampleRepeatMode>(reader.readTagOrAttributeValueInt());
		sources[0].repeatMode = std::min(sources[0].repeatMode, static_cast<SampleRepeatMode>(kNumRepeatModes - 1));
		reader.exitTag("continuous");
	}
	else if (!strcmp(tagName, "reversed")) {
		sources[0].sampleControls.reversed = reader.readTagOrAttributeValueInt();
		reader.exitTag("reversed");
	}
	else if (!strcmp(tagName, "zone")) {
		reader.match('{');
		MultisampleRange* range = (MultisampleRange*)sources[0].getOrCreateFirstRange();
		if (!range) {
			return Error::INSUFFICIENT_RAM;
		}

		range->sampleHolder.startMSec = 0;
		range->sampleHolder.endMSec = 0;
		range->sampleHolder.startPos = 0;
		range->sampleHolder.endPos = 0;
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			// Because this is for old, early-2016 format, there'll only be seconds and milliseconds in here, not
			// samples
			if (!strcmp(tagName, "startSeconds")) {
				range->sampleHolder.startMSec += reader.readTagOrAttributeValueInt() * 1000;
				reader.exitTag("startSeconds");
			}
			else if (!strcmp(tagName, "startMilliseconds")) {
				range->sampleHolder.startMSec += reader.readTagOrAttributeValueInt();
				reader.exitTag("startMilliseconds");
			}
			else if (!strcmp(tagName, "endSeconds")) {
				range->sampleHolder.endMSec += reader.readTagOrAttributeValueInt() * 1000;
				reader.exitTag("endSeconds");
			}
			else if (!strcmp(tagName, "endMilliseconds")) {
				range->sampleHolder.endMSec += reader.readTagOrAttributeValueInt();
				reader.exitTag("endMilliseconds");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("zone", true);
	}

	else if (!strcmp(tagName, "ringMod")) {
		int32_t contents = reader.readTagOrAttributeValueInt();
		if (contents == 1) {
			synthMode = SynthMode::RINGMOD;
		}
		reader.exitTag("ringMod");
	}

	else if (!strcmp(tagName, "modKnobs")) {

		int32_t k = 0;
		int32_t w = 0;
		reader.match('[');
		while (reader.match('{') && *(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "modKnob")) {
				reader.match('{');
				uint8_t p = params::GLOBAL_NONE;
				PatchSource s = PatchSource::NOT_AVAILABLE;
				PatchSource s2 = PatchSource::NOT_AVAILABLE;

				while (*(tagName = reader.readNextTagOrAttributeName())) {
					if (!strcmp(tagName, "controlsParam")) {
						p = params::fileStringToParam(params::Kind::UNPATCHED_SOUND, reader.readTagOrAttributeValue(),
						                              true);
					}
					else if (!strcmp(tagName, "patchAmountFromSource")) {
						s = stringToSource(reader.readTagOrAttributeValue());
					}
					else if (!strcmp(tagName, "patchAmountFromSecondSource")) {
						s2 = stringToSource(reader.readTagOrAttributeValue());
					}
					reader.exitTag(tagName);
				}
				reader.match('}'); // exit modKnobs value field.

				if (k < kNumModButtons) { // Ensure we're not loading more than actually fit in our array
					if (p != params::GLOBAL_NONE
					    && p != params::PLACEHOLDER_RANGE) { // Discard any unlikely "range" ones from before V3.2.0,
						                                     // for complex reasons
						ModKnob& new_knob = modKnobs[k][w];

						if (s == PatchSource::NOT_AVAILABLE) {
							new_knob.paramDescriptor.setToHaveParamOnly(p);
						}
						else if (s2 == PatchSource::NOT_AVAILABLE) {
							new_knob.paramDescriptor.setToHaveParamAndSource(p, s);
						}
						else {
							new_knob.paramDescriptor.setToHaveParamAndTwoSources(p, s, s2);
						}

						ensureKnobReferencesCorrectVolume(new_knob);
					}
				}

				w++;
				if (w == kNumPhysicalModKnobs) {
					w = 0;
					k++;
				}
			}
			reader.exitTag(NULL, true); // Exit modKnob proper
		}
		reader.exitTag("modKnobs");
		reader.match(']');
	}

	else if (!strcmp(tagName, "patchCables")) {
		ENSURE_PARAM_MANAGER_EXISTS
		paramManager->getPatchCableSet()->readPatchCablesFromFile(reader, readAutomationUpToPos);
		reader.exitTag("patchCables");
	}

	else if (!strcmp(tagName, "volume")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_VOLUME_POST_FX, readAutomationUpToPos);
		reader.exitTag("volume");
	}

	else if (!strcmp(tagName, "pan")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_PAN, readAutomationUpToPos);
		reader.exitTag("pan");
	}

	else if (!strcmp(tagName, "pitchAdjust")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_PITCH_ADJUST, readAutomationUpToPos);
		reader.exitTag("pitchAdjust");
	}

	else if (!strcmp(tagName, "modFXType")) {
		bool result =
		    setModFXType(stringToFXType(reader.readTagOrAttributeValue())); // This might not work if not enough RAM
		if (!result) {
			display->displayError(Error::INSUFFICIENT_RAM);
		}
		reader.exitTag("modFXType");
	}

	else if (!strcmp(tagName, "fx")) {
		while (*(tagName = reader.readNextTagOrAttributeName())) {

			if (!strcmp(tagName, "type")) {
				bool result = setModFXType(
				    stringToFXType(reader.readTagOrAttributeValue())); // This might not work if not enough RAM
				if (!result) {
					display->displayError(Error::INSUFFICIENT_RAM);
				}
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "rate")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_MOD_FX_RATE,
				                         readAutomationUpToPos);
				reader.exitTag("rate");
			}
			else if (!strcmp(tagName, "feedback")) {
				// This is for compatibility with old files. Some reverse calculation needs to be done.
				int32_t finalValue = reader.readTagOrAttributeValueInt();
				int32_t i =
				    (1 - pow(1 - ((float)finalValue / 2147483648), (float)1 / 3)) / 0.74 * 4294967296 - 2147483648;
				ENSURE_PARAM_MANAGER_EXISTS
				paramManager->getUnpatchedParamSet()
				    ->params[params::UNPATCHED_MOD_FX_FEEDBACK]
				    .setCurrentValueBasicForSetup(i);
				reader.exitTag("feedback");
			}
			else if (!strcmp(tagName, "offset")) {
				// This is for compatibility with old files. Some reverse calculation needs to be done.
				int32_t contents = reader.readTagOrAttributeValueInt();
				int32_t value = ((int64_t)contents << 8) - 2147483648;
				ENSURE_PARAM_MANAGER_EXISTS
				paramManager->getUnpatchedParamSet()
				    ->params[params::UNPATCHED_MOD_FX_OFFSET]
				    .setCurrentValueBasicForSetup(value);
				reader.exitTag("offset");
			}
			else if (!strcmp(tagName, "depth")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_MOD_FX_DEPTH,
				                         readAutomationUpToPos);
				reader.exitTag("depth");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("fx");
	}

	else if (!strcmp(tagName, "lfo1")) {
		// Set default values in case they are not configured.
		lfoConfig[LFO1_ID].syncLevel = SYNC_LEVEL_NONE;
		lfoConfig[LFO1_ID].syncType = SYNC_TYPE_EVEN;
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "type")) {
				lfoConfig[LFO1_ID].waveType = stringToLFOType(reader.readTagOrAttributeValue());
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "rate")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_LFO_FREQ_1,
				                         readAutomationUpToPos);
				reader.exitTag("rate");
			}
			else if (!strcmp(tagName, "syncType")) {
				lfoConfig[LFO1_ID].syncType = (SyncType)reader.readTagOrAttributeValueInt();
				reader.exitTag("syncType");
			}
			else if (!strcmp(tagName, "syncLevel")) {
				lfoConfig[LFO1_ID].syncLevel =
				    (SyncLevel)song->convertSyncLevelFromFileValueToInternalValue(reader.readTagOrAttributeValueInt());
				reader.exitTag("syncLevel");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("lfo1", true);
		resyncGlobalLFOs();
	}

	else if (!strcmp(tagName, "lfo2")) {
		// Set default values in case they are not configured.
		lfoConfig[LFO2_ID].syncLevel = SYNC_LEVEL_NONE;
		lfoConfig[LFO2_ID].syncType = SYNC_TYPE_EVEN;
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "type")) {
				lfoConfig[LFO2_ID].waveType = stringToLFOType(reader.readTagOrAttributeValue());
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "rate")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LFO_LOCAL_FREQ_1,
				                         readAutomationUpToPos);
				reader.exitTag("rate");
			}
			else if (!strcmp(tagName, "syncType")) {
				lfoConfig[LFO2_ID].syncType = (SyncType)reader.readTagOrAttributeValueInt();
				reader.exitTag("syncType");
			}
			else if (!strcmp(tagName, "syncLevel")) {
				lfoConfig[LFO2_ID].syncLevel =
				    (SyncLevel)song->convertSyncLevelFromFileValueToInternalValue(reader.readTagOrAttributeValueInt());
				reader.exitTag("syncLevel");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("lfo2", true);
		// No resync for LFO2
	}

	else if (!strcmp(tagName, "lfo3")) {
		// Set default values in case they are not configured.
		lfoConfig[LFO3_ID].syncLevel = SYNC_LEVEL_NONE;
		lfoConfig[LFO3_ID].syncType = SYNC_TYPE_EVEN;
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "type")) {
				lfoConfig[LFO3_ID].waveType = stringToLFOType(reader.readTagOrAttributeValue());
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "rate")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_LFO_FREQ_2,
				                         readAutomationUpToPos);
				reader.exitTag("rate");
			}
			else if (!strcmp(tagName, "syncType")) {
				lfoConfig[LFO3_ID].syncType = (SyncType)reader.readTagOrAttributeValueInt();
				reader.exitTag("syncType");
			}
			else if (!strcmp(tagName, "syncLevel")) {
				lfoConfig[LFO3_ID].syncLevel =
				    (SyncLevel)song->convertSyncLevelFromFileValueToInternalValue(reader.readTagOrAttributeValueInt());
				reader.exitTag("syncLevel");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("lfo3", true);
		resyncGlobalLFOs();
	}

	else if (!strcmp(tagName, "lfo4")) {
		// Set default values in case they are not configured.
		lfoConfig[LFO4_ID].syncLevel = SYNC_LEVEL_NONE;
		lfoConfig[LFO4_ID].syncType = SYNC_TYPE_EVEN;
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "type")) {
				lfoConfig[LFO4_ID].waveType = stringToLFOType(reader.readTagOrAttributeValue());
				reader.exitTag("type");
			}
			else if (!strcmp(tagName, "rate")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LFO_LOCAL_FREQ_2,
				                         readAutomationUpToPos);
				reader.exitTag("rate");
			}
			else if (!strcmp(tagName, "syncType")) {
				lfoConfig[LFO4_ID].syncType = (SyncType)reader.readTagOrAttributeValueInt();
				reader.exitTag("syncType");
			}
			else if (!strcmp(tagName, "syncLevel")) {
				lfoConfig[LFO4_ID].syncLevel =
				    (SyncLevel)song->convertSyncLevelFromFileValueToInternalValue(reader.readTagOrAttributeValueInt());
				reader.exitTag("syncLevel");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("lfo4", true);
		// No resync for LFO4
	}

	else if (!strcmp(tagName, "sideChainSend")) {
		sideChainSendLevel = reader.readTagOrAttributeValueInt();
		reader.exitTag("sideChainSend");
	}

	else if (!strcmp(tagName, "lpf")) {
		bool switchedOn = true; // For backwards compatibility with pre November 2015 files
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "status")) {
				int32_t contents = reader.readTagOrAttributeValueInt();
				switchedOn = std::max((int32_t)0, std::min((int32_t)1, contents));
				reader.exitTag("status");
			}
			else if (!strcmp(tagName, "frequency")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LPF_FREQ, readAutomationUpToPos);
				reader.exitTag("frequency");
			}
			else if (!strcmp(tagName, "morph")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LPF_MORPH, readAutomationUpToPos);
				reader.exitTag("morph");
			}
			else if (!strcmp(tagName, "resonance")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LPF_RESONANCE,
				                         readAutomationUpToPos);
				reader.exitTag("resonance");
			}
			else if (!strcmp(tagName, "mode")) { // For old, pre- October 2016 files
				lpfMode = stringToLPFType(reader.readTagOrAttributeValue());
				reader.exitTag("mode");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		if (!switchedOn) {
			ENSURE_PARAM_MANAGER_EXISTS
			paramManager->getPatchedParamSet()->params[params::LOCAL_LPF_FREQ].setCurrentValueBasicForSetup(
			    getParamFromUserValue(params::LOCAL_LPF_FREQ, 50));
		}

		reader.exitTag("lpf", true);
	}

	else if (!strcmp(tagName, "hpf")) {
		bool switchedOn = true; // For backwards compatibility with pre November 2015 files
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "status")) {
				int32_t contents = reader.readTagOrAttributeValueInt();
				switchedOn = std::max((int32_t)0, std::min((int32_t)1, contents));
				reader.exitTag("status");
			}
			else if (!strcmp(tagName, "frequency")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_HPF_FREQ, readAutomationUpToPos);
				reader.exitTag("frequency");
			}
			else if (!strcmp(tagName, "resonance")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_HPF_RESONANCE,
				                         readAutomationUpToPos);
				reader.exitTag("resonance");
			}
			else if (!strcmp(tagName, "morph")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_HPF_MORPH, readAutomationUpToPos);
				reader.exitTag("morph");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		if (!switchedOn) {
			ENSURE_PARAM_MANAGER_EXISTS
			paramManager->getPatchedParamSet()->params[params::LOCAL_HPF_FREQ].setCurrentValueBasicForSetup(
			    getParamFromUserValue(params::LOCAL_HPF_FREQ, 50));
		}

		reader.exitTag("hpf", true);
	}

	else if (!strcmp(tagName, "envelope1")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
			else {
				reader.exitTag(tagName);
			}
		}

		reader.exitTag("envelope1", true);
	}

	else if (!strcmp(tagName, "envelope2")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
			else {
				reader.exitTag(tagName);
			}
		}

		reader.exitTag("envelope2", true);
	}

	else if (!strcmp(tagName, "envelope3")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
			else {
				reader.exitTag(tagName);
			}
		}

		reader.exitTag("envelope3", true);
	}

	else if (!strcmp(tagName, "envelope4")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				ENSURE_PARAM_MANAGER_EXISTS
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
			else {
				reader.exitTag(tagName);
			}
		}

		reader.exitTag("envelope3", true);
	}

	else if (!strcmp(tagName, "tb303Filter")) {
		tb303FilterMode = (deluge::dsp::tb303::FilterMode)std::clamp<int32_t>(
		    reader.readTagOrAttributeValueInt(), 0, (int32_t)deluge::dsp::tb303::FilterMode::DIRT);
		reader.exitTag("tb303Filter");
	}
	else if (!strcmp(tagName, "tb303Clipper")) {
		tb303Muffler = (deluge::dsp::tb303::Muffler)std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0,
		                                                                (int32_t)deluge::dsp::tb303::Muffler::HARD);
		reader.exitTag("tb303Clipper");
	}
	else if (!strcmp(tagName, "tb303Sweep")) {
		tb303Sweep = (deluge::dsp::tb303::SweepSpeed)std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0,
		                                                                 (int32_t)deluge::dsp::tb303::SweepSpeed::SLOW);
		reader.exitTag("tb303Sweep");
	}
	else if (!strcmp(tagName, "tb303AccentSweep")) {
		tb303AccentSweep = reader.readTagOrAttributeValueInt() != 0;
		reader.exitTag("tb303AccentSweep");
	}
	else if (!strcmp(tagName, "tb303HiReso")) {
		tb303HiReso = reader.readTagOrAttributeValueInt() != 0;
		reader.exitTag("tb303HiReso");
	}
	else if (!strcmp(tagName, "tb303Shik")) {
		tb303FishRange = reader.readTagOrAttributeValueInt() != 0;
		reader.exitTag("tb303Shik");
	}
	else if (!strcmp(tagName, "tb303Oversample")) {
		const int32_t oversampling = reader.readTagOrAttributeValueInt();
		tb303Oversampling = (oversampling >= 2) ? 2 : 1; // test1's 4x plays at 2x
		reader.exitTag("tb303Oversample");
	}
	else if (!strcmp(tagName, "tb303V2")) {
		setTb303V2(reader.readTagOrAttributeValueInt() != 0);
		reader.exitTag("tb303V2");
	}

	else if (!strcmp(tagName, "polyphonic")) {
		polyphonic = stringToPolyphonyMode(reader.readTagOrAttributeValue());
		reader.exitTag("polyphonic");
	}

	else if (!strcmp(tagName, "maxVoices")) {
		maxVoiceCount = reader.readTagOrAttributeValueInt();
		reader.exitTag("maxVoices");
	}

	else if (!strcmp(tagName, "voicePriority")) {
		voicePriority = static_cast<VoicePriority>(reader.readTagOrAttributeValueInt());
		reader.exitTag("voicePriority");
	}

	else if (!strcmp(tagName, "reverbAmount")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_REVERB_AMOUNT, readAutomationUpToPos);
		reader.exitTag("reverbAmount");
	}

	else if (!strcmp(tagName, "defaultParams")) {
		ENSURE_PARAM_MANAGER_EXISTS
		Sound::readParamsFromFile(reader, paramManager, readAutomationUpToPos);
		reader.exitTag("defaultParams");
	}
	else if (!strcmp(tagName, "waveFold")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_FOLD, readAutomationUpToPos);
		reader.exitTag("waveFold");
	}
	else if (!strcmp(tagName, "voiceFeedback")) {
		ENSURE_PARAM_MANAGER_EXISTS
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_VOICE_FEEDBACK, readAutomationUpToPos);
		reader.exitTag("voiceFeedback");
	}
	else if (!strcmp(tagName, "midiOutput")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "channel")) {
				outputMidiChannel = reader.readTagOrAttributeValueInt();
				reader.exitTag("channel");
			}
			else if (!strcmp(tagName, "noteForDrum")) {
				outputMidiNoteForDrum = reader.readTagOrAttributeValueInt();
				reader.exitTag("noteForDrum");
			}
			else {
				reader.exitTag(tagName);
			}
		}
		reader.exitTag("midiOutput", true);
	}

	else {
		Error result = ModControllableAudio::readTagFromFile(reader, tagName, paramManager, readAutomationUpToPos,
		                                                     arpSettings, song);
		if (result == Error::NONE) {}
		else if (result != Error::RESULT_TAG_UNUSED) {
			return result;
		}
		else if (readTagFromFile(reader, tagName)) {}
		else {
			result = activeDeserializer->tryReadingFirmwareTagFromFile(tagName, false);
			if (result != Error::NONE && result != Error::RESULT_TAG_UNUSED) {
				return result;
			}
			reader.exitTag();
		}
	}

	return Error::NONE;
}

// Exists for the purpose of potentially correcting an incorrect file as it's loaded
void Sound::ensureKnobReferencesCorrectVolume(Knob& knob) {
	int32_t p = knob.paramDescriptor.getJustTheParam();

	if (p == params::GLOBAL_VOLUME_POST_REVERB_SEND || p == params::GLOBAL_VOLUME_POST_FX
	    || p == params::LOCAL_VOLUME) {
		if (knob.paramDescriptor.isJustAParam()) {
			knob.paramDescriptor.setToHaveParamOnly(params::GLOBAL_VOLUME_POST_FX);
		}
		else if (knob.paramDescriptor.getTopLevelSource() == PatchSource::SIDECHAIN) {
			knob.paramDescriptor.changeParam(params::GLOBAL_VOLUME_POST_REVERB_SEND);
		}
		else {
			knob.paramDescriptor.changeParam(params::LOCAL_VOLUME);
		}
	}
}

// p=255 means we're just querying the source to see if it can be patched to anything
PatchCableAcceptance Sound::maySourcePatchToParam(PatchSource s, uint8_t p, ParamManager* paramManager) {

	if (s == PatchSource::NOTE && isDrum()) {
		return PatchCableAcceptance::DISALLOWED;
	}

	if (p != 255 && s != PatchSource::NOT_AVAILABLE && s >= kFirstLocalSource && p >= params::FIRST_GLOBAL) {
		return PatchCableAcceptance::DISALLOWED; // Can't patch local source to global param
	}

	// A drum synth's controls live on params it has no other use for (the FM operators' among them, see
	// drum_synth_params.h), so anything can patch to them, whatever this synth mode would otherwise allow there
	if (synthMode != SynthMode::FM && sources[0].oscType == OscType::DRUM_SYNTH
	    && deluge::dsp::drum_synth::drumSlotForParam(p) >= 0) {
		return PatchCableAcceptance::ALLOWED;
	}

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();

	switch (p) {
	case params::GLOBAL_NONE:
		return PatchCableAcceptance::DISALLOWED;

	case params::LOCAL_VOLUME:
		return (
		           // No envelopes allowed to be patched to volume - this is hardcoded elsewhere
		           (s < PatchSource::ENVELOPE_0 || PatchSource::ENVELOPE_3 < s)
		           // Don't let the sidechain patch to local volume - it's supposed to go to global volume
		           && s != PatchSource::SIDECHAIN)
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::DISALLOWED;

	case params::LOCAL_OSC_A_PHASE_WIDTH:
		if (getSynthMode() == SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		// if (getSynthMode() == SynthMode::FM || (sources[0].oscType != OscType::SQUARE && sources[0].oscType !=
		// OscType::JUNO60_SUBOSC)) return PatchCableAcceptance::DISALLOWED;
		break;
	case params::LOCAL_OSC_A_VOLUME:
		if (getSynthMode() == SynthMode::RINGMOD) {
			return PatchCableAcceptance::DISALLOWED;
		}
	case params::LOCAL_OSC_A_PITCH_ADJUST:
		return (isSourceActiveEverDisregardingMissingSample(0, paramManager)) ? PatchCableAcceptance::ALLOWED
		                                                                      : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_CARRIER_0_FEEDBACK:
		// Outside FM, only a BRIBERSAW osc (as SHIFT) and a CHIP osc (as SYNC) use it
		if (synthMode != SynthMode::FM && sources[0].oscType != OscType::BRIBERSAW
		    && sources[0].oscType != OscType::CHIP) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (isSourceActiveEver(0, paramManager)
		        && patchedParams->params[params::LOCAL_CARRIER_0_FEEDBACK].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_OSC_B_PHASE_WIDTH:
		if (getSynthMode() == SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		// if (getSynthMode() == SynthMode::FM || (sources[1].oscType != OscType::SQUARE && sources[1].oscType !=
		// OscType::JUNO60_SUBOSC)) return PatchCableAcceptance::DISALLOWED;
		break;
	case params::LOCAL_OSC_B_VOLUME:
		if (getSynthMode() == SynthMode::RINGMOD) {
			return PatchCableAcceptance::DISALLOWED;
		}
	case params::LOCAL_OSC_B_PITCH_ADJUST:
		return (isSourceActiveEverDisregardingMissingSample(1, paramManager)) ? PatchCableAcceptance::ALLOWED
		                                                                      : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_CARRIER_1_FEEDBACK:
		// Outside FM, only a BRIBERSAW osc (as SHIFT) and a CHIP osc (as SYNC) use it
		if (synthMode != SynthMode::FM && sources[1].oscType != OscType::BRIBERSAW
		    && sources[1].oscType != OscType::CHIP) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (isSourceActiveEver(1, paramManager)
		        && patchedParams->params[params::LOCAL_CARRIER_1_FEEDBACK].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_NOISE_VOLUME:
		if (synthMode == SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (patchedParams->params[params::LOCAL_NOISE_VOLUME].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

		// case params::LOCAL_RANGE:
		// return (rangeAdjustedParam != params::GLOBAL_NONE); // Ideally we'd also check whether the range-adjusted
		// param actually has something patched to it

	case params::LOCAL_LPF_FREQ:
	case params::LOCAL_LPF_MORPH:
	case params::LOCAL_LPF_RESONANCE:
		if (lpfMode == FilterMode::OFF) {
			return PatchCableAcceptance::DISALLOWED;
		}
		break;

	case params::LOCAL_HPF_FREQ:
	case params::LOCAL_HPF_MORPH:
	case params::LOCAL_HPF_RESONANCE:
		if (hpfMode == FilterMode::OFF) {
			return PatchCableAcceptance::DISALLOWED;
		}
		break;

	case params::LOCAL_MODULATOR_0_VOLUME:
	case params::LOCAL_MODULATOR_0_PITCH_ADJUST:
		if (synthMode != SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (patchedParams->params[params::LOCAL_MODULATOR_0_VOLUME].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_MODULATOR_0_FEEDBACK:
		if (synthMode != SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (patchedParams->params[params::LOCAL_MODULATOR_0_VOLUME].containsSomething(-2147483648)
		        && patchedParams->params[params::LOCAL_MODULATOR_0_FEEDBACK].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_MODULATOR_1_VOLUME:
	case params::LOCAL_MODULATOR_1_PITCH_ADJUST:
		if (synthMode != SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (patchedParams->params[params::LOCAL_MODULATOR_1_VOLUME].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

	case params::LOCAL_MODULATOR_1_FEEDBACK:
		if (synthMode != SynthMode::FM) {
			return PatchCableAcceptance::DISALLOWED;
		}
		return (patchedParams->params[params::LOCAL_MODULATOR_1_VOLUME].containsSomething(-2147483648)
		        && patchedParams->params[params::LOCAL_MODULATOR_1_FEEDBACK].containsSomething(-2147483648))
		           ? PatchCableAcceptance::ALLOWED
		           : PatchCableAcceptance::EDITABLE;

	case params::GLOBAL_LFO_FREQ_1:
		return (lfoConfig[LFO1_ID].syncLevel == SYNC_LEVEL_NONE) ? PatchCableAcceptance::ALLOWED
		                                                         : PatchCableAcceptance::DISALLOWED;

	case params::GLOBAL_LFO_FREQ_2:
		return (lfoConfig[LFO3_ID].syncLevel == SYNC_LEVEL_NONE) ? PatchCableAcceptance::ALLOWED
		                                                         : PatchCableAcceptance::DISALLOWED;

		// Nothing may patch to post-fx volume. This is for manual control only. The sidechain patches to post-reverb
		// volume, and everything else patches to per-voice, "local" volume
	case params::GLOBAL_VOLUME_POST_FX:
		return PatchCableAcceptance::DISALLOWED;

	case params::LOCAL_PITCH_ADJUST:
		if (s == PatchSource::X) {
			return PatchCableAcceptance::DISALLOWED; // No patching X to pitch. This happens automatically.
		}
		break;

	case params::GLOBAL_VOLUME_POST_REVERB_SEND: // Only the sidechain can patch to here
		if (s != PatchSource::SIDECHAIN) {
			return PatchCableAcceptance::DISALLOWED;
		}
		break;

		// In a perfect world, we'd only allow patching to LFO rates if the LFO as a source is itself patched somewhere
		// usable
	}

	return PatchCableAcceptance::ALLOWED;
}

void Sound::noteOn(ModelStackWithThreeMainThings* modelStack, ArpeggiatorBase* arpeggiator, int32_t noteCodePreArp,
                   int16_t const* mpeValues, uint32_t sampleSyncLength, int32_t ticksLate, uint32_t samplesLate,
                   int32_t velocity, int32_t fromMIDIChannel) {

	ParamManagerForTimeline* paramManager = (ParamManagerForTimeline*)modelStack->paramManager;

	ModelStackWithSoundFlags* modelStackWithSoundFlags = modelStack->addSoundFlags();

	if (!((synthMode == SynthMode::RINGMOD) || (synthMode == SynthMode::TB303)
	      || (modelStackWithSoundFlags->checkSourceEverActive(0))
	      || (modelStackWithSoundFlags->checkSourceEverActive(1))
	      || (paramManager->getPatchedParamSet()->params[params::LOCAL_NOISE_VOLUME].containsSomething(-2147483648))))
	    [[unlikely]] {
		return;
	}

	UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();

	ArpeggiatorSettings* arpSettings = getArpSettings();
	if (arpSettings != nullptr) {
		arpSettings->updateParamsFromUnpatchedParamSet(unpatchedParams);
	}

	getArpBackInTimeAfterSkippingRendering(arpSettings); // Have to do this before telling the arp to noteOn()

	ArpReturnInstruction instruction;
	instruction.sampleSyncLengthOn = sampleSyncLength;

	// We used to not have to worry about the arpeggiator if one-shot samples etc. But now that we support MPE, we do
	// need to keep track of all sounding notes, even one-shot ones, and the "arpeggiator" is where this is stored.
	// These will get left here even after the note has long gone (for sequenced notes anyway), but I can't actually
	// find any negative consequence of this, or need to ever remove them en masse.
	arpeggiator->noteOn(arpSettings, noteCodePreArp, velocity, &instruction, fromMIDIChannel, mpeValues);

	bool atLeastOneNoteOn = false;
	if (instruction.arpNoteOn != nullptr) {
		for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
			if (instruction.arpNoteOn->noteCodeOnPostArp[n] == ARP_NOTE_NONE) {
				break;
			}
			atLeastOneNoteOn = true;

			// Starts its voice now, or in a later render if this one can't start any more
			DeferredNoteOns::startVoice(modelStackWithSoundFlags, *this,
			                            {
			                                .noteCodePreArp = noteCodePreArp,
			                                .noteCodePostArp = instruction.arpNoteOn->noteCodeOnPostArp[n],
			                                .velocity = instruction.arpNoteOn->velocity,
			                                .mpeValues = mpeValues,
			                                .sampleSyncLength = instruction.sampleSyncLengthOn,
			                                .ticksLate = ticksLate,
			                                .samplesLate = samplesLate,
			                                .fromMIDIChannel = fromMIDIChannel,
			                                .invertReversed = instruction.invertReversed,
			                            });
			instruction.arpNoteOn->noteStatus[n] = ArpNoteStatus::PLAYING;
		}
	}
	if (!atLeastOneNoteOn) {
		// in the case of the arpeggiator not returning a note On (could happen if Note Probability evaluates to "don't
		// play") we must at least evaluate the render-skipping if the arpeggiator is ON
		if (arpSettings != nullptr && arpeggiator->hasAnyInputNotesActive() && arpSettings->mode != ArpMode::OFF) {
			reassessRenderSkippingStatus(modelStackWithSoundFlags);
		}
	}
}

void Sound::noteOff(ModelStackWithThreeMainThings* modelStack, ArpeggiatorBase* arpeggiator, int32_t noteCode) {
	ModelStackWithSoundFlags* modelStackWithSoundFlags = modelStack->addSoundFlags();
	ArpeggiatorSettings* arpSettings = getArpSettings();

	ArpReturnInstruction instruction;
	arpeggiator->noteOff(arpSettings, noteCode, &instruction);

	for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
		if (instruction.glideNoteCodeOffPostArp[n] == ARP_NOTE_NONE) {
			break;
		}
		noteOffPostArpeggiator(modelStackWithSoundFlags, instruction.glideNoteCodeOffPostArp[n]);
	}
	for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
		if (instruction.noteCodeOffPostArp[n] == ARP_NOTE_NONE) {
			break;
		}
		noteOffPostArpeggiator(modelStackWithSoundFlags, instruction.noteCodeOffPostArp[n]);
	}

	reassessRenderSkippingStatus(modelStackWithSoundFlags);
}

void Sound::noteOnPostArpeggiator(ModelStackWithSoundFlags* modelStack, int32_t noteCodePreArp, int32_t noteCodePostArp,
                                  int32_t velocity, int16_t const* mpeValues, uint32_t sampleSyncLength,
                                  int32_t ticksLate, uint32_t samplesLate, int32_t fromMIDIChannel) {
	const ActiveVoice* voiceToReuse = nullptr;
	const ActiveVoice* voiceForLegato = nullptr;

	auto* paramManager = static_cast<ParamManagerForTimeline*>(modelStack->paramManager);

	// A kit row on a drum engine is one voice, like a drum machine: a new hit retriggers it, whatever the gate or
	// polyphony setting, so ratchets and long notes never stack voices
	const bool monoEngineRow = isDrum() && sources[0].oscType == OscType::DRUM_SYNTH;

	// If not polyphonic, stop any notes which are releasing, now
	if (!voices_.empty() && (polyphonic != PolyphonyMode::POLY || monoEngineRow)) [[unlikely]] {
		for (auto it = voices_.begin(); it != voices_.end();) {
			ActiveVoice& voice = *it;
			// if it's not MONO, and the envelope is not in release and we're allowing note tails, this is a legato
			// voice
			if (polyphonic != PolyphonyMode::MONO && !monoEngineRow
			    && voice->envelopes[0].state < EnvelopeStage::RELEASE && allowNoteTails(modelStack, true)) {
				voiceForLegato = &voice;
				break;
			}

			// If FM, or no active sources are samples, or still sounding after fast-release, unassign
			bool needs_unassign = //<
			    synthMode == SynthMode::FM || monoEngineRow
			    || std::ranges::any_of(std::views::iota(0, kNumSources),
			                           [&](int32_t s) {
				                           return isSourceActiveCurrently(s, paramManager)
				                                  && sources[s].oscType != OscType::SAMPLE;
			                           })
			    || (voice->envelopes[0].state != EnvelopeStage::FAST_RELEASE
			        && !voice->doFastRelease(SOFT_CULL_INCREMENT));

			if (needs_unassign) {
				if (voiceToReuse != nullptr) {
					// already found a voice we can reuse, discard the rest
					this->freeActiveVoice(voice, modelStack, false);
					it = voices_.erase(it);
					continue; // `it` increment happened on the line above, immediately continue the loop
				}
				voice->unassignStuff(false);
				voiceToReuse = &voice;
			}
			it++;
		}
	}

	// Glass CPU share: the computer has this track's voices
	if (deluge::share::active(this)) [[unlikely]] {
		deluge::share::noteOn(*this, paramManager, noteCodePostArp, velocity, fromMIDIChannel,
		                      allowNoteTails(modelStack, true));
		if (sideChainSendLevel != 0) {
			deluge::share::sideChainHit(sideChainSendLevel); // (an FM-1's: when its sound comes back)
		}
		reassessRenderSkippingStatus(modelStack);
	}
	// The 303 is always mono, and slides when notes overlap
	else if (synthMode == SynthMode::TB303) [[unlikely]] {
		if (tb303_) {
			tb303_->noteOn(noteCodePostArp, velocity);
			if (sideChainSendLevel != 0) {
				AudioEngine::registerSideChainHit(sideChainSendLevel);
			}
			reassessRenderSkippingStatus(modelStack);
		}
	}
	else if (polyphonic == PolyphonyMode::LEGATO && voiceForLegato) [[unlikely]] {
		(*voiceForLegato)->changeNoteCode(modelStack, noteCodePreArp, noteCodePostArp, fromMIDIChannel, mpeValues);
	}
	else {
		if (voices_.empty()) {
			palmRoute = deluge::dsp::PalmRoute::UNDECIDED;
		}
		try {
			const ActiveVoice& voice = voiceToReuse != nullptr ? *voiceToReuse : this->acquireVoice();
			int32_t envelopePositions[kNumEnvelopes];

			// VOICE > SPREAD: a fresh poly voice takes its place in the stereo field (reused mono voices keep theirs)
			if (voiceToReuse == nullptr) {
				voice->spreadPan = voiceSpreadActive() ? nextVoiceSpreadPan(noteCodePostArp) : 0;
			}

			if (voiceToReuse != nullptr) [[unlikely]] {
				// The osc phases and stuff will remain
				for (int32_t e = 0; e < kNumEnvelopes; e++) {
					envelopePositions[e] = (*voiceToReuse)->envelopes[e].settle();
				}
				if ((*voiceToReuse)->palm.damped()) {
					// The attack picks up from what was heard, not from the level the note had before PALM
					envelopePositions[0] = (*voiceToReuse)->palm.damp(envelopePositions[0]);
				}
			}
			else {
				// Since we potentially just added a voice where there were none before...
				reassessRenderSkippingStatus(modelStack);
				voice->randomizeOscPhases(*this);
			}

			if (sideChainSendLevel != 0) [[unlikely]] {
				AudioEngine::registerSideChainHit(sideChainSendLevel);
			}

			bool success = voice->noteOn(modelStack, noteCodePreArp, noteCodePostArp, velocity, sampleSyncLength,
			                             ticksLate, samplesLate, voiceToReuse == nullptr, fromMIDIChannel, mpeValues);
			if (success) {
				if (voiceToReuse != nullptr) {
					for (int32_t e = 0; e < kNumEnvelopes; e++) {
						voice->envelopes[e].resumeAttack(envelopePositions[e]);
					}
				}
			}

			else {
				this->checkVoiceExists(voice, "E199");
				this->freeActiveVoice(voice, modelStack);
			}
		} catch (deluge::exception e) {
			// If we can't acquire a voice, we can't play the note
			return;
		}
	}

	lastNoteCode = noteCodePostArp; // Store for porta. We store that at both note-on and note-off.

	gateOutNoteOn(modelStack);

	// Send midi out for sound drums
	if (outputMidiChannel != MIDI_CHANNEL_NONE) {
		int32_t outputNoteCode = noteCodePostArp;
		if (outputMidiNoteForDrum != MIDI_NOTE_NONE) {
			int32_t noteCodeDiff = noteCodePostArp - kNoteForDrum;
			outputNoteCode = outputMidiNoteForDrum + noteCodeDiff;
			if (outputNoteCode < 0) {
				outputNoteCode = 0;
			}
			else if (outputNoteCode > 127) {
				outputNoteCode = 127;
			}
		}
		midiEngine.sendNote(this, true, outputNoteCode, velocity, outputMidiChannel, 0);

		// If the note doesn't have a tail (for ONCE samples for example and if ARP is OFF), we will never get a noteOff
		// event to be called by the sequencer, so the note is ended after a trigger's length
		if (!allowNoteTails(modelStack, true)) {
			drum_gates::midiOneShot(this, outputNoteCode, outputMidiChannel);
		}
	}
}

void Sound::polyphonicExpressionEventOnChannelOrNote(int32_t newValue, int32_t expressionDimension,
                                                     int32_t channelOrNoteNumber,
                                                     MIDICharacteristic whichCharacteristic) {
	// Send midi if midi output enabled
	if (outputMidiChannel == MIDI_CHANNEL_NONE) {
		return;
	}
	// We only support mono or poly aftertouch at the moment (regular MIDI), not full MPE
	if (expressionDimension != 2) {
		return;
	}
	int32_t value7 = newValue >> 24;
	if (whichCharacteristic == MIDICharacteristic::CHANNEL) {
		// Channel aftertouch
		midiEngine.sendChannelAftertouch(this, outputMidiChannel, value7, kMIDIOutputFilterNoMPE);
	}
	// whichCharacteristic == MIDICharacteristic::NOTE
	else {
		// Polyphonic aftertouch
		if (getArp()->getArpType() == ArpType::DRUM) {
			// This is a sound drum (kit)
			ArpeggiatorForDrum* arpeggiator = (ArpeggiatorForDrum*)getArp();
			// Just one note is possible
			ArpNote arpNote = arpeggiator->active_note;
			for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
				if (arpNote.noteCodeOnPostArp[n] == ARP_NOTE_NONE) {
					break;
				}
				midiEngine.sendPolyphonicAftertouch(this, outputMidiChannel, value7, arpNote.noteCodeOnPostArp[n],
				                                    kMIDIOutputFilterNoMPE);
			}
		}
		else if (getArp()->getArpType() == ArpType::SYNTH) {
			// This is a sound instrument (synth)
			Arpeggiator* arpeggiator = (Arpeggiator*)getArp();
			// Search for the note
			int32_t i = arpeggiator->notes.search(channelOrNoteNumber, GREATER_OR_EQUAL);
			if (i < arpeggiator->notes.getNumElements()) {
				ArpNote* arpNote = (ArpNote*)arpeggiator->notes.getElementAddress(i);
				for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
					if (arpNote->noteCodeOnPostArp[n] == ARP_NOTE_NONE) {
						break;
					}
					midiEngine.sendPolyphonicAftertouch(this, outputMidiChannel, value7, arpNote->noteCodeOnPostArp[n],
					                                    kMIDIOutputFilterNoMPE);
				}
			}
		}
	}
}

void Sound::allNotesOff(ModelStackWithThreeMainThings* modelStack, ArpeggiatorBase* arpeggiator) {
	// Reset invertReversed flag so all voices get its reverse settings back to normal
	invertReversed = false;

	ModelStackWithSoundFlags* modelStackWithSoundFlags = modelStack->addSoundFlags();
	noteOffPostArpeggiator(modelStackWithSoundFlags, ALL_NOTES_OFF);

	arpeggiator->reset();
}

// noteCode = ALL_NOTES_OFF (default) means stop *any* voice, regardless of noteCode
void Sound::noteOffPostArpeggiator(ModelStackWithSoundFlags* modelStack, int32_t noteCode) {
	DeferredNoteOns::noteEnded(this, noteCode); // In case its note-on hasn't got its voice yet
	gateOutNoteOff(false);

	// Send midi note offs out for specific notes,
	// but only if the type of sound allows note tails (if not, note off was already sent right after its note on)
	if (outputMidiChannel != MIDI_CHANNEL_NONE && allowNoteTails(modelStack, true)) {
		if (noteCode == ALL_NOTES_OFF) {
			// We must send note offs for all active notes
			// so we will search for the current notes on postArp phase, if any

			// First any glide notes
			for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
				if (getArp()->glideNoteCodeCurrentlyOnPostArp[n] == ARP_NOTE_NONE) {
					break;
				}
				int32_t outputNoteCode = getArp()->glideNoteCodeCurrentlyOnPostArp[n];
				if (outputMidiNoteForDrum != MIDI_NOTE_NONE) {
					// If note for drums is set then this is a SoundDrum and we must use the relative note code
					// (relative to kNoteForDrum)
					int32_t noteCodeDiff = outputNoteCode - kNoteForDrum;
					outputNoteCode = outputMidiNoteForDrum + noteCodeDiff;
					// Correct if out of bounds
					if (outputNoteCode < 0) {
						outputNoteCode = 0;
					}
					else if (outputNoteCode > 127) {
						outputNoteCode = 127;
					}
				}
				midiEngine.sendNote(this, false, outputNoteCode, kDefaultNoteOffVelocity, outputMidiChannel, 0);

				// The "voice" related code below will switch off the voice anyway, so it is safe to clean this flag so
				// we don't send two note offs if a normal noteOff or playback stop is received later
				getArp()->glideNoteCodeCurrentlyOnPostArp[n] = ARP_NOTE_NONE;
			}

			// Then any normal notes
			for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
				if (getArp()->active_note.noteCodeOnPostArp[n] == ARP_NOTE_NONE) {
					break;
				}
				int32_t outputNoteCode = getArp()->active_note.noteCodeOnPostArp[n];
				if (outputMidiNoteForDrum != MIDI_NOTE_NONE) {
					// If note for drums is set then this is a SoundDrum and we must use the relative note code
					// (relative to kNoteForDrum)
					int32_t noteCodeDiff = outputNoteCode - kNoteForDrum;
					outputNoteCode = outputMidiNoteForDrum + noteCodeDiff;
					// Correct if out of bounds
					if (outputNoteCode < 0) {
						outputNoteCode = 0;
					}
					else if (outputNoteCode > 127) {
						outputNoteCode = 127;
					}
				}
				midiEngine.sendNote(this, false, outputNoteCode, kDefaultNoteOffVelocity, outputMidiChannel, 0);

				// The "voice" related code below will switch off the voice anyway, so it is safe to clean this flag so
				// we don't send two note offs if a normal noteOff or playback stop is received later
				getArp()->active_note.noteCodeOnPostArp[n] = ARP_NOTE_NONE;
				getArp()->active_note.noteStatus[n] = ArpNoteStatus::OFF;
			}
		}
		else {
			// We have an specific note code, so we'll directly use that.
			// This method has been called from the arp's noteOff so the handling of "noteCodeCurrentlyOnPostArp" has
			// already been done there
			int32_t outputNoteCode = noteCode;
			if (outputMidiNoteForDrum != MIDI_NOTE_NONE) {
				// If note for drums is set then this is a SoundDrum and we must use the relative note code
				// (relative to kNoteForDrum)
				int32_t noteCodeDiff = outputNoteCode - kNoteForDrum;
				outputNoteCode = outputMidiNoteForDrum + noteCodeDiff;
				// Correct if out of bounds
				if (outputNoteCode < 0) {
					outputNoteCode = 0;
				}
				else if (outputNoteCode > 127) {
					outputNoteCode = 127;
				}
			}
			midiEngine.sendNote(this, false, outputNoteCode, kDefaultNoteOffVelocity, outputMidiChannel, 0);
		}
	}
	if (outputMidiChannel != MIDI_CHANNEL_NONE && noteCode == ALL_NOTES_OFF) {
		// Besides all the previous specific note offs already sent, send also this special MIDI message,
		// just in case some other note is still playing and we didn't have track of it
		midiEngine.sendAllNotesOff(this, outputMidiChannel, kMIDIOutputFilterNoMPE);
	}

	// Glass CPU share. Then on to the voices here, as some may be left from before the computer took the track
	if (deluge::share::anyOwned) [[unlikely]] {
		deluge::share::noteOff(*this, noteCode);
	}

	if (tb303_ && synthMode == SynthMode::TB303) {
		if (noteCode == ALL_NOTES_OFF) {
			tb303_->allNotesOff();
		}
		else {
			tb303_->noteOff(noteCode);
		}
		return;
	}

	if (voices_.empty()) {
		return;
	}

	ArpeggiatorSettings* arpSettings = getArpSettings();

	for (const ActiveVoice& voice : voices_) {
		if ((voice->noteCodeAfterArpeggiation == noteCode || noteCode == ALL_NOTES_OFF)
		    && voice->envelopes[0].state < EnvelopeStage::RELEASE) { // Don't bother if it's already "releasing"

			// If we have actual arpeggiation, just switch off.
			if ((arpSettings != nullptr) && arpSettings->mode != ArpMode::OFF) {
				goto justSwitchOff;
			}

			// If we're in LEGATO or true-MONO mode and there's another note we can switch back to...
			if ((polyphonic == PolyphonyMode::LEGATO || polyphonic == PolyphonyMode::MONO) && !isDrum()
			    && allowNoteTails(modelStack)) { // If no note-tails (i.e. yes one-shot samples etc.), the
				                                 // Arpeggiator will be full of notes which
				// might not be active anymore, cos we were keeping track of them for MPE purposes.
				Arpeggiator* arpeggiator = &((SoundInstrument*)this)->arpeggiator;
				if (arpeggiator->hasAnyInputNotesActive()) {
					ArpNote* arpNote =
					    (ArpNote*)arpeggiator->notes.getElementAddress(arpeggiator->notes.getNumElements() - 1);
					int32_t newNoteCode = arpNote->inputCharacteristics[util::to_underlying(MIDICharacteristic::NOTE)];

					if (polyphonic == PolyphonyMode::LEGATO) {
						voice->changeNoteCode(
						    modelStack, newNoteCode, newNoteCode,
						    arpNote->inputCharacteristics[util::to_underlying(MIDICharacteristic::CHANNEL)],
						    arpNote->mpeValues);
						lastNoteCode = newNoteCode;
						// I think we could just return here, too?
					}
					else { // PolyphonyMode::MONO
						// Not through DeferredNoteOns: this retriggers the voice that's being released (it's reused
						// for the new note), so it's no extra voice, and waiting would leave a gap in a mono line. If
						// that note was itself still waiting for a voice, it's starting now instead
						DeferredNoteOns::forgetNote(this, newNoteCode);
						noteOnPostArpeggiator(
						    modelStack, newNoteCode, newNoteCode,
						    arpeggiator->lastVelocity, // Interesting - I've made it keep the velocity of presumably the
						                               // note we just switched off. I must have decided that sounded
						                               // best? I think I vaguely remember.
						    arpNote->mpeValues, // ... We take the MPE values from the "keypress" associated with the
						                        // new note we'll sound, though.
						    0, 0, 0, arpNote->inputCharacteristics[util::to_underlying(MIDICharacteristic::CHANNEL)]);
						return;
					}
				}
				else {
					goto justSwitchOff;
				}
			}

			else {
justSwitchOff:
				voice->noteOff(modelStack);
			}
		}
	}
}

bool Sound::allowNoteTails(ModelStackWithSoundFlags* modelStack, bool disregardSampleLoop) {
	// Return yes unless all active sources are play-once samples, or envelope 0 has no sustain

	// The 303 has its own envelopes, and plays every note to its end
	if (synthMode == SynthMode::TB303) {
		return true;
	}

	// If arp on, then definitely yes
	ArpeggiatorSettings* arpSettings = getArpSettings((InstrumentClip*)modelStack->getTimelineCounterAllowNull());
	if ((arpSettings != nullptr) && arpSettings->mode != ArpMode::OFF) {
		return true;
	}

	// If no sustain ever, we definitely can't have tails
	if (!envelopeHasSustainEver(0, (ParamManagerForTimeline*)modelStack->paramManager)) {
		return false;
	}

	// After that if not subtractive (so no samples) or there's some noise, we definitely can have tails
	if (synthMode != SynthMode::SUBTRACTIVE
	    || modelStack->paramManager->getPatchedParamSet()->params[params::LOCAL_NOISE_VOLUME].containsSomething(
	        -2147483648)) {
		return true;
	}

	// If we still don't know, just check there's at least one active oscillator that isn't a one-shot sample without a
	// loop-end point
	bool anyActiveSources = false;
	for (int32_t s = 0; s < kNumSources; s++) {
		bool sourceEverActive = modelStack->checkSourceEverActiveDisregardingMissingSample(s);

		anyActiveSources = sourceEverActive || anyActiveSources;

		if (sourceEverActive
		    && (sources[s].oscType != OscType::SAMPLE || sources[s].repeatMode != SampleRepeatMode::ONCE
		        || (!disregardSampleLoop && sources[s].hasAnyLoopEndPoint()))) {
			return true;
		}
	}

	return !anyActiveSources;
}

int32_t Sound::hasAnyTimeStretchSyncing(ParamManagerForTimeline* paramManager, bool getSampleLength, int32_t note) {

	if (synthMode == SynthMode::FM) {
		return 0;
	}

	for (int32_t s = 0; s < kNumSources; s++) {

		bool sourceEverActive = s ? isSourceActiveEver(1, paramManager) : isSourceActiveEver(0, paramManager);

		if (sourceEverActive && sources[s].oscType == OscType::SAMPLE
		    && sources[s].repeatMode == SampleRepeatMode::STRETCH) {
			if (getSampleLength) {
				return sources[s].getLengthInSamplesAtSystemSampleRate(note + transpose, true);
			}
			return 1;
		}
	}

	return 0;
}

// Returns sample length in samples
int32_t Sound::hasCutOrLoopModeSamples(ParamManagerForTimeline* paramManager, int32_t note, bool* anyLooping) {

	if (synthMode == SynthMode::FM) {
		return 0;
	}

	if (isNoiseActiveEver(paramManager)) {
		return 0;
	}

	int32_t maxLength = 0;
	if (anyLooping) {
		*anyLooping = false;
	}

	for (int32_t s = 0; s < kNumSources; s++) {
		bool sourceEverActive = s ? isSourceActiveEver(1, paramManager) : isSourceActiveEver(0, paramManager);
		if (!sourceEverActive) {
			continue;
		}

		if (sources[s].oscType != OscType::SAMPLE) {
			return 0;
		}
		else if (sources[s].repeatMode == SampleRepeatMode::CUT || sources[s].repeatMode == SampleRepeatMode::LOOP) {

			if (anyLooping && sources[s].repeatMode == SampleRepeatMode::LOOP) {
				*anyLooping = true;
			}
			int32_t length = sources[s].getLengthInSamplesAtSystemSampleRate(note);
			// AUTOSLICE: a new step on a sliced row is one slice long
			if (s == 0 && sources[s].isSliced()) {
				length /= sources[s].sliceCount;
			}

			// TODO: need a bit here to take into account the fact that the note pitch may well have lengthened or
			// shortened the sample

			maxLength = std::max(maxLength, length);
		}
	}

	return maxLength;
}

bool Sound::hasCutModeSamples(ParamManagerForTimeline* paramManager) {

	if (synthMode == SynthMode::FM) {
		return false;
	}

	if (isNoiseActiveEver(paramManager)) {
		return false;
	}

	for (int32_t s = 0; s < kNumSources; s++) {
		bool sourceEverActive = s ? isSourceActiveEver(1, paramManager) : isSourceActiveEver(0, paramManager);
		if (!sourceEverActive) {
			continue;
		}

		if (sources[s].oscType != OscType::SAMPLE || !sources[s].hasAtLeastOneAudioFileLoaded()
		    || sources[s].repeatMode != SampleRepeatMode::CUT) {
			return false;
		}
	}

	return true;
}

bool Sound::allowsVeryLateNoteStart(InstrumentClip* clip, ParamManagerForTimeline* paramManager) {

	// If arpeggiator, we can always start very late
	ArpeggiatorSettings* arpSettings = getArpSettings(clip);
	if ((arpSettings != nullptr) && arpSettings->mode != ArpMode::OFF) {
		return true;
	}

	if (synthMode == SynthMode::FM) {
		return false;
	}

	// Basically, if any wave-based oscillators active, or one-shot samples, that means no not allowed
	for (int32_t s = 0; s < kNumSources; s++) {

		bool sourceEverActive = s ? isSourceActiveEver(1, paramManager) : isSourceActiveEver(0, paramManager);
		if (!sourceEverActive) {
			continue;
		}

		switch (sources[s].oscType) {

		// Sample - generally ok, but not if one-shot
		case OscType::SAMPLE:
			if (sources[s].repeatMode == SampleRepeatMode::ONCE || !sources[s].hasAtLeastOneAudioFileLoaded()) {
				return false; // Not quite sure why the must-be-loaded requirement - maybe something would break if it
				              // tried to do a late start otherwise?
			}
			break;

		// Input - ok
		case OscType::INPUT_L:
		case OscType::INPUT_R:
		case OscType::INPUT_STEREO:
			break;

		// Wave-based - instant fail!
		default:
			return false;
		}
	}

	return true;
}

bool Sound::isSourceActiveCurrently(int32_t s, ParamManagerForTimeline* paramManager) {
	return (synthMode == SynthMode::RINGMOD
	        || getSmoothedPatchedParamValue(params::LOCAL_OSC_A_VOLUME + s, *paramManager) != -2147483648)
	       && (synthMode == SynthMode::FM || sources[s].oscType != OscType::SAMPLE
	           || sources[s].hasAtLeastOneAudioFileLoaded());
}

bool Sound::isSourceActiveEverDisregardingMissingSample(int32_t s, ParamManager* paramManager) {
	return (synthMode == SynthMode::RINGMOD
	        || paramManager->getPatchedParamSet()->params[params::LOCAL_OSC_A_VOLUME + s].containsSomething(-2147483648)
	        || renderingOscillatorSyncEver(paramManager));
}

bool Sound::isSourceActiveEver(int32_t s, ParamManager* paramManager) {
	return isSourceActiveEverDisregardingMissingSample(s, paramManager)
	       && (synthMode == SynthMode::FM || sources[s].oscType != OscType::SAMPLE
	           || sources[s].hasAtLeastOneAudioFileLoaded());
}

bool Sound::isNoiseActiveEver(ParamManagerForTimeline* paramManager) {
	return (synthMode != SynthMode::FM
	        && paramManager->getPatchedParamSet()->params[params::LOCAL_NOISE_VOLUME].containsSomething(-2147483648));
}

bool Sound::renderingOscillatorSyncCurrently(ParamManagerForTimeline* paramManager) {
	if (!oscillatorSync) {
		return false;
	}
	if (synthMode == SynthMode::FM) {
		return false;
	}
	return (getSmoothedPatchedParamValue(params::LOCAL_OSC_B_VOLUME, *paramManager) != -2147483648
	        || synthMode == SynthMode::RINGMOD);
}

bool Sound::renderingOscillatorSyncEver(ParamManager* paramManager) {
	if (!oscillatorSync) {
		return false;
	}
	if (synthMode == SynthMode::FM) {
		return false;
	}
	return (paramManager->getPatchedParamSet()->params[params::LOCAL_OSC_B_VOLUME].containsSomething(-2147483648)
	        || synthMode == SynthMode::RINGMOD);
}

void Sound::sampleZoneChanged(MarkerType markerType, int32_t s, ModelStackWithSoundFlags* modelStack) {
	if (voices_.empty()) {
		return;
	}

	if (sources[s].sampleControls.isCurrentlyReversed()) {
		markerType = static_cast<MarkerType>(kNumMarkerTypes - 1 - util::to_underlying(markerType));
	}

	for (auto it = voices_.begin(); it != voices_.end();) {
		const ActiveVoice& voice = *it;
		bool still_going = voice->sampleZoneChanged(modelStack, s, markerType);
		if (still_going) {
			it++;
			continue;
		}
		this->checkVoiceExists(voice, "E200");
		this->freeActiveVoice(voice, modelStack, false);
		it = voices_.erase(it);
	}
}

// Unlike most functions, this one accepts modelStack as NULL, because when unassigning all voices e.g. on song swap, we
// won't have it.
void Sound::reassessRenderSkippingStatus(ModelStackWithSoundFlags* modelStack, bool shouldJustCutModFX) {

	// TODO: should get the caller to provide this, cos they usually already have it. In fact, should put this on the
	// ModelStack, cos many deeper-nested functions called by this one need it too!
	ArpeggiatorSettings* arpSettings = getArpSettings();

	// A note still waiting for a voice doesn't need us rendering: DeferredNoteOns starts it, and the new voice takes us
	// out of render-skipping
	bool skippingStatusNow =
	    (voices_.empty() && !tb303Sounding() && !deluge::share::sounding(this) && (delay.repeatsUntilAbandon == 0u)
	     && !stutterer.isStuttering(this)
	     && ((arpSettings == nullptr) || !getArp()->hasAnyInputNotesActive() || arpSettings->mode == ArpMode::OFF));

	if (skippingStatusNow != skippingRendering) {

		if (skippingStatusNow) {

			// We wanna start, skipping, but if MOD fx are on...
			if ((modFXType_ != ModFXType::NONE) || compressor.getThreshold() > 0) {

				// If we didn't start the wait-time yet, start it now
				if (!startSkippingRenderingAtTime) {

					// But wait, first, maybe we actually have just been instructed to cut the MODFX tail
					if (shouldJustCutModFX) {
doCutModFXTail:
						clearModFXMemory();
						goto yupStartSkipping;
					}

					int32_t waitSamplesModfx = 0;
					switch (modFXType_) {
					case ModFXType::CHORUS:
						[[fallthrough]];
					case ModFXType::CHORUS_STEREO:
						waitSamplesModfx = 20 * 44;
						break;
					case ModFXType::GRAIN:
						waitSamplesModfx = grainFX->getSamplesToShutdown();
						break;
					default:
						waitSamplesModfx = (90 * 441);
					}
					int32_t waitSamples =
					    std::max(waitSamplesModfx, static_cast<int32_t>(compressor.getReleaseMS() * 44));
					startSkippingRenderingAtTime = AudioEngine::audioSampleTimer + waitSamples;
				}

				// Or if already waiting, see if the wait is over yet
				else {
					if ((int32_t)(AudioEngine::audioSampleTimer - startSkippingRenderingAtTime) >= 0) {
						startSkippingRenderingAtTime = 0;
						goto yupStartSkipping;
					}

					// Ok, we wanted to check that before manually cutting the MODFX tail, to save time, but that's
					// still an option...
					if (shouldJustCutModFX) {
						goto doCutModFXTail;
					}
				}
			}
			else {
yupStartSkipping:
				startSkippingRendering(modelStack);
			}
		}
		else {
			stopSkippingRendering(arpSettings);
		}
	}

	else {
		startSkippingRenderingAtTime = 0;
	}
}

void Sound::getThingWithMostReverb(Sound** soundWithMostReverb, ParamManager** paramManagerWithMostReverb,
                                   GlobalEffectableForClip** globalEffectableWithMostReverb,
                                   int32_t* highestReverbAmountFound, ParamManagerForTimeline* paramManager) {

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	if (!patchedParams->params[params::GLOBAL_REVERB_AMOUNT].isAutomated()
	    && patchedParams->params[params::GLOBAL_REVERB_AMOUNT].containsSomething(-2147483648)) {

		// We deliberately don't use the LPF'ed param here
		int32_t reverbHere = patchedParams->getValue(params::GLOBAL_REVERB_AMOUNT);
		if (*highestReverbAmountFound < reverbHere) {
			*highestReverbAmountFound = reverbHere;
			*soundWithMostReverb = this;
			*paramManagerWithMostReverb = paramManager;
			*globalEffectableWithMostReverb = nullptr;
		}
	}
}

// fromAutomation means whether the changes was caused by automation playing back - as opposed to the user turning the
// knob right now
void Sound::notifyValueChangeViaLPF(int32_t p, bool shouldDoParamLPF, ModelStackWithThreeMainThings const* modelStack,
                                    int32_t oldValue, int32_t newValue, bool fromAutomation) {

	if (skippingRendering) {
		goto dontDoLPF;
	}

	if (!shouldDoParamLPF) {
		// If param LPF was active for this param, stop it
		if (paramLPF.p == p) {
			paramLPF.p = PARAM_LPF_OFF;
		}
		goto dontDoLPF;
	}

	// If doing param LPF
	if (params::paramNeedsLPF(p, fromAutomation)) {

		// If the param LPF was already busy...
		if (paramLPF.p != PARAM_LPF_OFF) {
			// If it was a different param, tell it to stop so that we can have it
			if (paramLPF.p != p) {
				char modelStackMemory[MODEL_STACK_MAX_SIZE];
				copyModelStack(modelStackMemory, modelStack, sizeof(ModelStackWithThreeMainThings));
				ModelStackWithThreeMainThings* modelStackCopy = (ModelStackWithThreeMainThings*)modelStackMemory;

				stopParamLPF(modelStackCopy->addSoundFlags());
			}

			// Otherwise, keep its current state, and just tell it it's going somewhere new
			else {
				goto changeWhereParamLPFGoing;
			}
		}

		paramLPF.currentValue = oldValue;

changeWhereParamLPFGoing:
		paramLPF.p = p;
	}

	// Or if not doing param LPF
	else {
dontDoLPF:
		char modelStackMemory[MODEL_STACK_MAX_SIZE];
		copyModelStack(modelStackMemory, modelStack, sizeof(ModelStackWithThreeMainThings));
		ModelStackWithThreeMainThings* modelStackCopy = (ModelStackWithThreeMainThings*)modelStackMemory;

		patchedParamPresetValueChanged(p, modelStackCopy->addSoundFlags(), oldValue, newValue);
	}
}

void Sound::doParamLPF(int32_t numSamples, ModelStackWithSoundFlags* modelStack) {
	if (paramLPF.p == PARAM_LPF_OFF) {
		return;
	}

	int32_t oldValue = paramLPF.currentValue;

	int32_t diff = (modelStack->paramManager->getPatchedParamSet()->getValue(paramLPF.p) >> 8) - (oldValue >> 8);

	if (diff == 0) {
		stopParamLPF(modelStack);
	}
	else {
		int32_t amountToAdd = diff * numSamples;
		paramLPF.currentValue += amountToAdd;
		// patchedParamPresetValueChanged(paramLPF.p, notifySound, oldValue, paramLPF.currentValue);
		patchedParamPresetValueChanged(paramLPF.p, modelStack, oldValue, paramLPF.currentValue);
	}
}

// Unusually, modelStack may be supplied as NULL, because when unassigning all voices e.g. on song swap, we won't have
// it.
void Sound::stopParamLPF(ModelStackWithSoundFlags* modelStack) {
	bool wasActive = paramLPF.p != PARAM_LPF_OFF;
	if (wasActive) {
		int32_t p = paramLPF.p;
		paramLPF.p = PARAM_LPF_OFF; // Must do this first, because the below call will involve the Sound calling us back
		                            // for the current value
		if (modelStack) {
			patchedParamPresetValueChanged(p, modelStack, paramLPF.currentValue,
			                               modelStack->paramManager->getPatchedParamSet()->getValue(p));
		}
	}
}

void Sound::startArpNoteOns(ModelStackWithSoundFlags* modelStack, ArpReturnInstruction const& instruction) {
	ArpNote* arpNote = instruction.arpNoteOn;
	if (arpNote == nullptr) {
		return;
	}
	for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
		if (arpNote->noteCodeOnPostArp[n] == ARP_NOTE_NONE) {
			break;
		}
		DeferredNoteOns::startVoice(
		    modelStack, *this,
		    {
		        .noteCodePreArp = arpNote->inputCharacteristics[util::to_underlying(MIDICharacteristic::NOTE)],
		        .noteCodePostArp = arpNote->noteCodeOnPostArp[n],
		        .velocity = arpNote->velocity,
		        .mpeValues = arpNote->mpeValues,
		        .sampleSyncLength = instruction.sampleSyncLengthOn,
		        .ticksLate = 0,
		        .samplesLate = 0,
		        .fromMIDIChannel = arpNote->inputCharacteristics[util::to_underlying(MIDICharacteristic::CHANNEL)],
		        .invertReversed = instruction.invertReversed,
		    });
		arpNote->noteStatus[n] = ArpNoteStatus::PLAYING;
	}
}

static_assert(util::to_underlying(deluge::dsp::drum_synth::Engine::NUM_ENGINES) <= deluge::cpu_meter::kMaxEngines);

/// Which companion CPU stream bucket a sound's voices count in: its drum engine if it has one, else its synth mode
static int32_t cpuMeterKind(const Sound& sound) {
	namespace cpu = deluge::cpu_meter;
	if (sound.synthMode == SynthMode::FM) {
		return cpu::kKindFm;
	}
	if (sound.synthMode == SynthMode::RINGMOD) {
		return cpu::kKindRingmod;
	}
	const Source& source = sound.sources[0];
	if (source.oscType == OscType::DRUM_SYNTH) {
		return util::to_underlying(source.drumPatch().engine());
	}
	if (source.oscType == OscType::SAMPLE || source.oscType == OscType::INPUT_L || source.oscType == OscType::INPUT_R
	    || source.oscType == OscType::INPUT_STEREO) {
		return cpu::kKindSample;
	}
	return cpu::kKindSubtractive;
}

// FIXME(@stellar-aria): if we have simulataneous sounds rendering, they'll overwrite
// each other in this buffer. It probably should be object or thread-local
alignas(CACHE_LINE_SIZE) static q31_t sound_memory[SSI_TX_BUFFER_NUM_SAMPLES * 2];

[[gnu::always_inline]] inline Sound::FiltersNeeded Sound::filtersNeeded(ParamManagerForTimeline& paramManager) {
	if (!hasFilters()) {
		return {false, false};
	}
	const PatchCableSet& cables = *paramManager.getPatchCableSet();
	PatchedParamSet& patched = *paramManager.getPatchedParamSet();
	q31_t lpfMorph = getSmoothedPatchedParamValue(params::LOCAL_LPF_MORPH, patched);
	q31_t lpfFreq = getSmoothedPatchedParamValue(params::LOCAL_LPF_FREQ, patched);
	q31_t hpfMorph = getSmoothedPatchedParamValue(params::LOCAL_HPF_MORPH, patched);
	q31_t hpfFreq = getSmoothedPatchedParamValue(params::LOCAL_HPF_FREQ, patched);
	return {.lpf = lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE || cables.lpfFreqCabled || lpfFreq < 0x7FFFFFD2
	               || lpfMorph > std::numeric_limits<q31_t>::min(),
	        .hpf = cables.hpfFreqCabled || hpfFreq != std::numeric_limits<q31_t>::min()
	               || hpfMorph > std::numeric_limits<q31_t>::min()};
}

bool Sound::renderStraight(ModelStackWithSoundFlags* modelStack, std::span<StereoSample> output, int32_t* reverbBuffer,
                           int32_t reverbSendAmount, int32_t pitchAdjust) {
	namespace ds = deluge::dsp::drum_synth;
	namespace cpu = deluge::cpu_meter;
	ParamManagerForTimeline& paramManager = *(ParamManagerForTimeline*)modelStack->paramManager;
	UnpatchedParamSet& unpatched = *paramManager.getUnpatchedParamSet();
	PatchedParamSet& patched = *paramManager.getPatchedParamSet();
	const q31_t compThreshold = unpatched.getValue(params::UNPATCHED_COMPRESSOR_THRESHOLD);
	// (BRUNO106's HPF and the synth engines' ceilings are engineFx_'s, or ask for it)
	if (voices_.empty() || synthMode == SynthMode::TB303 || modFXType_ != ModFXType::NONE || modfx.brunoChorusRunning
	    || paramFinalValues[params::GLOBAL_DELAY_FEEDBACK - params::FIRST_GLOBAL] >= 256 || delay.isActive()
	    || delay.repeatsUntilAbandon != 0 || engineFx_.get() != nullptr || compThreshold > 0
	    || unpatched.getValue(params::UNPATCHED_SAMPLE_RATE_REDUCTION) != std::numeric_limits<q31_t>::min()
	    || unpatched.getValue(params::UNPATCHED_BITCRUSHING) >= -2113929216
	    || unpatched.getValue(params::UNPATCHED_BASS) != 0 || unpatched.getValue(params::UNPATCHED_TREBLE) != 0
	    || stutterer.isStuttering(this)) {
		return false;
	}
	const bool drumSynth = sources[0].oscType == OscType::DRUM_SYNTH;
	if (drumSynth && ds::isSynthEngine(sources[0].drumPatch().engine())) {
		return false;
	}
	const auto n = static_cast<int32_t>(output.size());
	std::array<int32_t, 2> sidePan;
	const bool doPanning = AudioEngine::renderInStereo
	                       && shouldDoPanning(patched.getValue(params::LOCAL_PAN) >> 1, &sidePan[0], &sidePan[1]);
	if (doPanning && reverbSendAmount != 0) {
		return false;
	}

	const auto [doLPF, doHPF] = filtersNeeded(paramManager);
	const PatchCableSet& cables = *paramManager.getPatchCableSet();
	const uint32_t cabled = cables.sourcesPatchedToAnything[GLOBALITY_LOCAL];
	constexpr uint32_t kMoving = 0b1111u << util::to_underlying(PatchSource::ENVELOPE_0)
	                             | 1u << util::to_underlying(PatchSource::LFO_LOCAL_1)
	                             | 1u << util::to_underlying(PatchSource::LFO_LOCAL_2);
	// Whether the voices may be able to do without render(): see Voice::renderStraight()
	const bool straightVoices =
	    drumSynth && synthMode == SynthMode::SUBTRACTIVE && numUnison == 1 && !oscillatorSync && saturation.drive == 0.f
	    && (cabled & kMoving) == 0 && (sourcesChanged & cabled & ~cables.sourcesPatchedToModulatorsOnly) == 0
	    && !expressionSourcesChangedAtSynthLevel.any() && !(doHPF && hpfMode != FilterMode::OFF)
	    && (!doLPF || lpfMode == FilterMode::OFF || lpfMode == FilterMode::TRANSISTOR_24DB)
	    && getSmoothedPatchedParamValue(params::LOCAL_OSC_A_VOLUME, patched) != std::numeric_limits<q31_t>::min()
	    && getSmoothedPatchedParamValue(params::LOCAL_OSC_B_VOLUME, patched) == std::numeric_limits<q31_t>::min();

	// One mono part each: only a pan of its own puts it in stereo
	if (straightVoices ? AudioEngine::renderInStereo && (cables.panCabled || voiceSpreadActive())
	                   : renderingVoicesInStereo(modelStack)) {
		return false;
	}

	const int32_t postFXVolume = paramFinalValues[params::GLOBAL_VOLUME_POST_FX - params::FIRST_GLOBAL];
	const int32_t postReverbVolume = paramFinalValues[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL];
	if (postReverbVolumeLastTime == -1) {
		postReverbVolumeLastTime = postReverbVolume;
	}

	constexpr int32_t kUnity = 1 << 27;
	Voice::Straight to{.out = sound_memory, .numSamples = n, .stereo = false, .volumeFrom = kUnity, .volumeTo = kUnity};
	if (!doPanning && reverbSendAmount == 0) {
		// addMonoWithVolume()'s: from the new volume on, by as much again as it has moved
		to.out = &output.data()->l;
		to.stereo = true;
		to.volumeFrom = to.volumeTo = multiply_32x32_rshift32(postReverbVolume, postFXVolume) << 5;
		if (postReverbVolume != postReverbVolumeLastTime) {
			to.volumeTo = add_saturate(
			    to.volumeFrom, multiply_32x32_rshift32(postReverbVolume - postReverbVolumeLastTime, postFXVolume) << 5);
		}
	}

	// What can't go straight to the output is added up in mono first
	bool monoUsed = !straightVoices || !to.stereo;
	if (monoUsed) {
		memset(sound_memory, 0, n * sizeof(q31_t));
	}

	ds::soundRender.ready = false; // The first voice to need it reads it again
	bool anyOver = false;
	for (const ActiveVoice& voice : voices_) {
		const bool timing = cpu::timingVoices();
		const uint32_t startTicks = timing ? getSystemTicks() : 0;
		auto result = straightVoices ? voice->renderStraight(modelStack, to, pitchAdjust) : Voice::StraightResult::NO;
		if (result == Voice::StraightResult::NO) {
			if (!monoUsed) {
				monoUsed = true;
				memset(sound_memory, 0, n * sizeof(q31_t));
			}
			result = voice->render(modelStack, sound_memory, n, false, false, sourcesChanged, doLPF, doHPF, pitchAdjust)
			             ? Voice::StraightResult::DONE
			             : Voice::StraightResult::OVER;
		}
		if (timing) {
			const uint32_t endTicks = getSystemTicks();
			cpu::voices.add(startTicks, endTicks, n);
			cpu::kinds[cpuMeterKind(*this)].add(startTicks, endTicks, n);
		}
		if (result == Voice::StraightResult::OVER) {
			anyOver = true;
			this->checkVoiceExists(voice, "E201");
			this->freeActiveVoice(voice, modelStack, false);
		}
	}
	if (monoUsed) {
		processPalm(std::span<q31_t>{sound_memory, output.size()}, paramManager);
		addMonoWithVolume({sound_memory, output.size()}, output, reverbBuffer, postFXVolume, postReverbVolume,
		                  reverbSendAmount, doPanning ? sidePan.data() : nullptr);
	}
	postReverbVolumeLastTime = postReverbVolume;

	// What the effects that are off leave behind in render()
	sampleRateReductionOnLastTime = false;
	if (FxState* fx = fxState_.get()) {
		fx->crusher.active = false;
	}
	if (compressor.getThreshold() != compThreshold) { // (With it off last time too, it has been reset)
		compressor.setThreshold(compThreshold);
		compressor.reset();
	}

	sourcesChanged = 0;
	expressionSourcesChangedAtSynthLevel.reset();
	for (Source& source : sources) {
		source.dxPatchChanged = false;
	}
	startSkippingRenderingAtTime = 0; // As reassessRenderSkippingStatus() does while there are voices
	if (anyOver) {
		std::erase_if(voices_, [](const ActiveVoice& voice) { return voice->shouldBeDeleted(); });
		if (voices_.empty()) {
			reassessRenderSkippingStatus(modelStack);
		}
	}
	doParamLPF(n, modelStack);
	return true;
}

void Sound::render(ModelStackWithThreeMainThings* modelStack, std::span<StereoSample> output, int32_t* reverbBuffer,
                   int32_t sideChainHitPending, int32_t reverbAmountAdjust, bool shouldLimitDelayFeedback,
                   int32_t pitchAdjust, SampleRecorder* recorder) {
	deluge::cpu_meter::Scope soundTimer(
	    deluge::cpu_meter::soundKinds[deluge::cpu_meter::timingVoices() ? cpuMeterKind(*this) : 0], output.size());

	// By the time a sound plays, everything loaded with it has been through resetOldDrumSynthControls()
	if (sources[0].drumPatch().needsControlDefaults()) {
		resetOldDrumSynthControls(modelStack->paramManager);
		sources[0].editDrumPatch().clearNeedsControlDefaults();
	}

	if (skippingRendering) {
		compressor.gainReduction = 0;
		return;
	}

	ParamManagerForTimeline* paramManager = (ParamManagerForTimeline*)modelStack->paramManager;

	// The voices and the 303 read it from here
	setSaturationDriveFromParams(paramManager);

	// CHOP samples: their time stretchers read the cycle length from here when they hop
	if (sources[0].sampleControls.chopStretch || sources[1].sampleControls.chopStretch) {
		AudioEngine::chopLengthTimes100 = deluge::dsp::timestretch::chop::paramToWindowTimes100(
		    paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_CHOP_LENGTH));
	}

	const PatchCableSet& cables = *paramManager->getPatchCableSet();
	const uint32_t cabled =
	    cables.sourcesPatchedToAnything[GLOBALITY_LOCAL] | cables.sourcesPatchedToAnything[GLOBALITY_GLOBAL];
	auto isCabled = [cabled](PatchSource s) { return (cabled & (1u << util::to_underlying(s))) != 0; };

	// Do global LFO
	if (isCabled(PatchSource::LFO_GLOBAL_1)) {
		const auto patchSourceLFOGlobalUnderlying = util::to_underlying(PatchSource::LFO_GLOBAL_1);

		int32_t old = globalSourceValues[patchSourceLFOGlobalUnderlying];
		// TODO: We don't really need to recompute phase increment unless rate, sync, or
		// playbackHandler.getTimePerInternalTickInverse() has changed. Rate and sync changes
		// already cause a resync. Maybe tempo changes do too? If so, this could be part of
		// the resync logic. Note: same issue exists with LFO2 now that it supports sync.
		globalSourceValues[patchSourceLFOGlobalUnderlying] = globalLFO1.render(
		    output.size(), lfoConfig[LFO1_ID], getGlobalLFOPhaseIncrement(LFO1_ID, params::GLOBAL_LFO_FREQ_1));
		uint32_t anyChange = (old != globalSourceValues[patchSourceLFOGlobalUnderlying]);
		sourcesChanged |= anyChange << patchSourceLFOGlobalUnderlying;
	}
	if (isCabled(PatchSource::LFO_GLOBAL_2)) {
		const auto patchSourceLFOGlobalUnderlying = util::to_underlying(PatchSource::LFO_GLOBAL_2);

		int32_t old = globalSourceValues[patchSourceLFOGlobalUnderlying];
		// TODO: We don't really need to recompute phase increment unless rate, sync, or
		// playbackHandler.getTimePerInternalTickInverse() has changed. Rate and sync changes
		// already cause a resync. Maybe tempo changes do too? If so, this could be part of
		// the resync logic. Note: same issue exists with LFO2 now that it supports sync.
		globalSourceValues[patchSourceLFOGlobalUnderlying] = globalLFO3.render(
		    output.size(), lfoConfig[LFO3_ID], getGlobalLFOPhaseIncrement(LFO3_ID, params::GLOBAL_LFO_FREQ_2));
		uint32_t anyChange = (old != globalSourceValues[patchSourceLFOGlobalUnderlying]);
		sourcesChanged |= anyChange << patchSourceLFOGlobalUnderlying;
	}

	for (int s = 0; s < kNumSources; s++) {
		if (sources[s].oscType == OscType::DX7 and sources[s].dxPatch) {
			sources[s].dxPatch->computeLfo(output.size());
		}
	}

	// Do sidechain
	if (isCabled(PatchSource::SIDECHAIN)) {
		if (sideChainHitPending) {
			sidechain.registerHit(sideChainHitPending);
		}

		const auto patchSourceSidechainUnderlying = util::to_underlying(PatchSource::SIDECHAIN);

		int32_t old = globalSourceValues[patchSourceSidechainUnderlying];
		globalSourceValues[patchSourceSidechainUnderlying] = sidechain.render(
		    output.size(), paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_SIDECHAIN_SHAPE));
		uint32_t anyChange = (old != globalSourceValues[patchSourceSidechainUnderlying]);
		sourcesChanged |= anyChange << patchSourceSidechainUnderlying;
	}

	// Perform the actual patching
	if (sourcesChanged) {
		patcher.performPatching(sourcesChanged, *this, *paramManager);
	}

	// Setup some reverb-related stuff
	int32_t reverbSendAmount =
	    multiply_32x32_rshift32_rounded(reverbAmountAdjust,
	                                    paramFinalValues[params::GLOBAL_REVERB_AMOUNT - params::FIRST_GLOBAL])
	    << 5;

	ModelStackWithSoundFlags* modelStackWithSoundFlags = modelStack->addSoundFlags();

	// A row of the FM-1's kit (share_link.h): the voice, level, pan and reverb send are there, and the kit adds the
	// mix. Only its levels are wanted here. (Voices from before it went there finish here first)
	if (deluge::share::anyOwned && voices_.empty() && isDrum() && deluge::share::active(this)) [[unlikely]] {
		const int32_t postReverbVolume =
		    paramFinalValues[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL];
		deluge::share::rowRender(*this, paramManager,
		                         paramFinalValues[params::GLOBAL_VOLUME_POST_FX - params::FIRST_GLOBAL],
		                         postReverbVolume, reverbSendAmount,
		                         isCabled(PatchSource::LFO_GLOBAL_1) || isCabled(PatchSource::LFO_GLOBAL_2));
		postReverbVolumeLastTime = postReverbVolume;
		sourcesChanged = 0;
		expressionSourcesChangedAtSynthLevel.reset();
		if (!deluge::share::sounding(this)) {
			reassessRenderSkippingStatus(modelStackWithSoundFlags);
		}
		doParamLPF(output.size(), modelStackWithSoundFlags);
		return;
	}

	// Arpeggiator

	UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();

	ArpeggiatorSettings* arpSettings = getArpSettings();
	const bool arpOn = arpSettings != nullptr && arpSettings->mode != ArpMode::OFF;
	const bool shared = deluge::share::active(this); // Another machine's playing the voices
	// (then what's left of our own here mustn't take the shortcut: it'd leave out that machine's)
	if (!arpOn && recorder == nullptr && !shared
	    && renderStraight(modelStackWithSoundFlags, output, reverbBuffer, reverbSendAmount, pitchAdjust)) {
		return;
	}

	// (While it's off, whatever reads its settings takes them from the params itself: noteOn(), the ticks)
	if (arpOn) {
		arpSettings->updateParamsFromUnpatchedParamSet(unpatchedParams);
		ArpReturnInstruction instruction;
		uint32_t gateThreshold = (uint32_t)unpatchedParams->getValue(params::UNPATCHED_ARP_GATE) + 2147483648;
		uint32_t phaseIncrement =
		    arpSettings->getPhaseIncrement(paramFinalValues[params::GLOBAL_ARP_RATE - params::FIRST_GLOBAL]);

		getArp()->render(arpSettings, &instruction, output.size(), gateThreshold, phaseIncrement);

		bool atLeastOneOff = false;
		for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
			if (instruction.glideNoteCodeOffPostArp[n] == ARP_NOTE_NONE) {
				break;
			}
			atLeastOneOff = true;
			noteOffPostArpeggiator(modelStackWithSoundFlags, instruction.glideNoteCodeOffPostArp[n]);
		}
		for (int32_t n = 0; n < ARP_MAX_INSTRUCTION_NOTES; n++) {
			if (instruction.noteCodeOffPostArp[n] == ARP_NOTE_NONE) {
				break;
			}
			atLeastOneOff = true;
			noteOffPostArpeggiator(modelStackWithSoundFlags, instruction.noteCodeOffPostArp[n]);
		}
		if (atLeastOneOff) {
			invertReversed = false;
		}
		startArpNoteOns(modelStackWithSoundFlags, instruction);
	}

	// Setup delay
	Delay::State delayWorkingState{};
	// GLOBAL_DELAY_FEEDBACK is the delay amount (wet level); the feedback has its own unpatched param
	delayWorkingState.delayAmount = paramFinalValues[params::GLOBAL_DELAY_FEEDBACK - params::FIRST_GLOBAL];
	const int32_t delayFeedbackParam = paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_DELAY_FEEDBACK);
	// Older files: the amount is the feedback too, exactly, so the delay stays on its single path
	delayWorkingState.delayFeedbackAmount =
	    delayFeedbackParam == kDelayFeedbackFollowsAmount
	        ? delayWorkingState.delayAmount
	        : getFinalParameterValueLinear(paramNeutralValues[params::GLOBAL_DELAY_FEEDBACK],
	                                       cableToLinearParamShortcut(delayFeedbackParam));
	delayWorkingState.tone = paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_DELAY_TONE);
	if (shouldLimitDelayFeedback) {
		delayWorkingState.delayAmount = std::min(delayWorkingState.delayAmount, (q31_t)(1 << 30) - (1 << 26));
		delayWorkingState.delayFeedbackAmount =
		    std::min(delayWorkingState.delayFeedbackAmount, (q31_t)(1 << 30) - (1 << 26));
	}
	delayWorkingState.userDelayRate = paramFinalValues[params::GLOBAL_DELAY_RATE - params::FIRST_GLOBAL];
	uint32_t timePerTickInverse = playbackHandler.getTimePerInternalTickInverse(true);
	// The 303 renders mono, in place of the voices
	bool renderingTb303 = synthMode == SynthMode::TB303 && tb303Sounding();
	bool anyVoicesActive = !voices_.empty() || renderingTb303 || (shared && deluge::share::sounding(this));
	// (one that comes out of the FM-1's own jack: the effects here have only what's ours of it)
	const bool elsewhere = shared && deluge::share::elsewhere(this);
	const bool heardHere = anyVoicesActive && (!elsewhere || !voices_.empty() || renderingTb303);
	if (shared) [[unlikely]] {
		deluge::share::jackLevels(*this, *paramManager,
		                          paramFinalValues[params::GLOBAL_VOLUME_POST_FX - params::FIRST_GLOBAL],
		                          paramFinalValues[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL],
		                          paramManager->getPatchedParamSet()->getValue(params::LOCAL_PAN) >> 1,
		                          static_cast<uint8_t>(brunoHpfNow(paramManager)), reverbAmountAdjust);
	}
	delay.setupWorkingState(delayWorkingState, timePerTickInverse, heardHere);
	if (elsewhere && !heardHere && !delayWorkingState.doDelay && modFXType_ != ModFXType::GRAIN && recorder == nullptr
	    && !stutterer.isStuttering(this)) [[unlikely]] {
		// Nothing of it is for this output
		deluge::share::renderElsewhere(*this, paramManager);
		if (EngineFxState* fx = engineFx_.get()) {
			fx->brunoHpf.idle();
		}
		postReverbVolumeLastTime = paramFinalValues[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL];
		sourcesChanged = 0;
		expressionSourcesChangedAtSynthLevel.reset();
		if (!anyVoicesActive) {
			reassessRenderSkippingStatus(modelStackWithSoundFlags);
		}
		doParamLPF(output.size(), modelStackWithSoundFlags);
		return;
	}
	delayWorkingState.analog_saturation = 8;

	// Render each voice into a local buffer here
	const bool sharedMono = shared && deluge::share::mono(this); // (an FM-1's, on one channel: panned here)
	// (one that has done some of its effects too: it comes in after those, further on)
	const deluge::share::FxSplit split = shared ? deluge::share::fxSplit(this) : deluge::share::FxSplit{};
	const bool playedHere = !voices_.empty() || renderingTb303;
	bool voice_rendered_in_stereo = !renderingTb303 && !sharedMono && renderingVoicesInStereo(modelStackWithSoundFlags);

	memset(sound_memory, 0, output.size() * sizeof(q31_t) * (voice_rendered_in_stereo ? 2 : 1));

	std::span sound_mono{sound_memory, output.size()};
	std::span sound_stereo{(StereoSample*)sound_memory, output.size()};

	// With nothing on that touches the samples between here and the output, they go there straight from mono
	bool straightFromMono = false;
	int32_t sidePan[2];
	bool doPanning = false;

	if (anyVoicesActive) {

		// Very often, we'll just apply panning here at the Sound level rather than the Voice level
		// VOICE > SPREAD also needs every voice to pan itself
		bool applyingPanAtVoiceLevel = !renderingTb303 && AudioEngine::renderInStereo
		                               && (voiceSpreadActive() || paramManager->getPatchCableSet()->panCabled);

		if (renderingTb303) {
			const bool timing303 = deluge::cpu_meter::timingVoices();
			const uint32_t start303 = timing303 ? getSystemTicks() : 0;
			renderTb303(paramManager, sound_mono);
			if (timing303) {
				deluge::cpu_meter::kinds[deluge::cpu_meter::kKindTb303].add(start303, getSystemTicks(),
				                                                            sound_mono.size());
			}
		}

		// Setup filters
		const auto [doLPF, doHPF] = filtersNeeded(*paramManager);
		const int32_t cpuKind = cpuMeterKind(*this);
		deluge::dsp::drum_synth::soundRender.ready = false; // The first voice to need it reads it again
		for (auto it = voices_.begin(); it != voices_.end();) {
			ActiveVoice& voice = *it;

			const bool timing = deluge::cpu_meter::timingVoices();
			uint32_t startTicks = timing ? getSystemTicks() : 0;
			bool stillGoing =
			    voice->render(modelStackWithSoundFlags, sound_mono.data(), sound_mono.size(), voice_rendered_in_stereo,
			                  applyingPanAtVoiceLevel, sourcesChanged, doLPF, doHPF, pitchAdjust);
			if (timing) {
				const uint32_t endTicks = getSystemTicks();
				deluge::cpu_meter::voices.add(startTicks, endTicks, sound_mono.size());
				deluge::cpu_meter::kinds[cpuKind].add(startTicks, endTicks, sound_mono.size());
			}
			if (!stillGoing) {
				this->checkVoiceExists(voice, "E201");
				this->freeActiveVoice(voice, modelStackWithSoundFlags, false);
			}
			++it;
		}
		if (voice_rendered_in_stereo) {
			processPalm(sound_stereo, *paramManager);
		}
		else {
			processPalm(sound_mono, *paramManager);
		}
		std::erase_if(voices_, [](const ActiveVoice& voice) { return voice->shouldBeDeleted(); });

		if (sharedMono && !split.any()) [[unlikely]] {
			deluge::share::renderMono(*this, paramManager, sound_mono);
		}

		// We know that nothing's patched to pan, so can read it in this very basic way.
		int32_t pan = paramManager->getPatchedParamSet()->getValue(params::LOCAL_PAN) >> 1;
		int32_t amplitudeL, amplitudeR;
		doPanning = AudioEngine::renderInStereo && shouldDoPanning(pan, &amplitudeL, &amplitudeR);
		sidePan[0] = amplitudeL;
		sidePan[1] = amplitudeR;
		straightFromMono =
		    !voice_rendered_in_stereo && (!shared || (sharedMono && !split.any()))
		    && !(doPanning && reverbSendAmount != 0)
		    && mayGoStraightFromMono(paramManager, delayWorkingState.doDelay, recorder != nullptr, doPanning);

		// If just rendered in mono, double that up to stereo now
		if (straightFromMono) {}
		else if (!voice_rendered_in_stereo) {
			if (doPanning) {
				// right to left because of in-place mono to stereo expansion
				std::transform(sound_mono.rbegin(), sound_mono.rend(), sound_stereo.rbegin(), [=](q31_t sample) {
					return StereoSample{
					    .l = multiply_32x32_rshift32(sample, amplitudeL) << 2,
					    .r = multiply_32x32_rshift32(sample, amplitudeR) << 2,
					};
				});
			}
			else {
				deluge::dsp::block_ops::spreadMono(sound_stereo.data(), static_cast<int32_t>(sound_mono.size()));
			}
		}

		// Or if rendered in stereo...
		// And if we're only applying pan here at the Sound level...
		else if (!applyingPanAtVoiceLevel && doPanning) {
			for (StereoSample& sample : sound_stereo) {
				sample.l = multiply_32x32_rshift32(sample.l, amplitudeL) << 2;
				sample.r = multiply_32x32_rshift32(sample.r, amplitudeR) << 2;
			}
		}
	}
	else {
		if (!delayWorkingState.doDelay) {
			reassessRenderSkippingStatus(modelStackWithSoundFlags);
		}

		if (!voice_rendered_in_stereo) {
			// Clear the non-overlapping portion of the stereo buffer (yes this is janky).
			// (data() + size(), not &operator[](size()): indexing one-past-end is UB.)
			memset(sound_mono.data() + sound_mono.size(), 0, sound_stereo.size_bytes() - sound_mono.size_bytes());
		}
	}

	if (split.any()) [[unlikely]] {
		renderApart(modelStackWithSoundFlags,
		            {.sound = this,
		             .kit = nullptr,
		             .split = split,
		             .buffer = sound_stereo,
		             .sidePan = doPanning ? sidePan : nullptr,
		             .ours = playedHere},
		            output, reverbBuffer, reverbSendAmount, delayWorkingState, heardHere, recorder);
		return;
	}
	if (shared && !sharedMono) [[unlikely]] {
		deluge::share::render(*this, paramManager, sound_stereo);
	}

	int32_t postFXVolume = paramFinalValues[params::GLOBAL_VOLUME_POST_FX - params::FIRST_GLOBAL];
	int32_t postReverbVolume = paramFinalValues[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL];

	if (postReverbVolumeLastTime == -1) {
		postReverbVolumeLastTime = postReverbVolume;
	}

	int32_t modFXDepth = paramFinalValues[params::GLOBAL_MOD_FX_DEPTH - params::FIRST_GLOBAL];
	int32_t modFXRate = paramFinalValues[params::GLOBAL_MOD_FX_RATE - params::FIRST_GLOBAL];

	// BRUNO106's HPF slider: once per track on the summed voices, before the Mod FX, as on the hardware. FLAT (and any
	// other engine) skips it altogether.
	{
		namespace ds = deluge::dsp::drum_synth;
		const ds::bruno106::Hpf hpf = brunoHpfNow(paramManager);
		if (hpf != ds::bruno106::Hpf::FLAT) {
			// Its state is made the first time it's needed, straight after this render (no allocator in the render):
			// the first buffer after switching it on goes through flat
			if (EngineFxState* fx = engineFx_.get()) {
				fx->brunoHpf.process(sound_stereo, hpf);
			}
			else {
				deluge::memory::requestMakeAfterRender(
				    this, [](void* sound) { (void)static_cast<Sound*>(sound)->engineFx_.getOrMake(); });
			}
		}
		else if (EngineFxState* fx = engineFx_.get()) {
			fx->brunoHpf.idle();
		}
	}

	processSRRAndBitcrushing(sound_stereo, &postFXVolume, paramManager);
	processFX(sound_stereo, modFXType_, modFXRate, modFXDepth, delayWorkingState, &postFXVolume, paramManager,
	          heardHere, reverbSendAmount >> 1);
	processStutter(sound_stereo, paramManager);

	// The analogue Bribe engines come out 4 to 6 dB over the stock synth with everything up, so they'd clip the codec
	// sooner. Rounded off here, ahead of the reverb send, by the volume about to go on; the compressor may put level
	// back on, so then again after it. Kit rows come out lower, through the kit's own volume.
	bool ceiling = false;
	if (!isDrum() && sources[0].oscType == OscType::DRUM_SYNTH) {
		namespace ds = deluge::dsp::drum_synth;
		const ds::Engine engine = sources[0].drumPatch().engine();
		ceiling = ds::isBruno106(engine) || ds::isBrash101(engine) || ds::isBrophet(engine) || ds::isBroog(engine);
		if (ceiling) { // (and as hasCeiling())
			const int32_t volume =
			    multiply_32x32_rshift32(std::max(postReverbVolume, postReverbVolumeLastTime), postFXVolume) << 5;
			const float clip = deluge::dsp::soft_ceiling::fullScale * 134217728.f
			                   / static_cast<float>(std::max<int32_t>(volume, 1 << 10));
			EngineFxState* fx = engineFx_.get();
			deluge::dsp::soft_ceiling::Limiter* const limiter = (fx != nullptr) ? &fx->ceiling : nullptr;
			if (straightFromMono ? deluge::dsp::soft_ceiling::process(sound_mono, clip, limiter)
			                     : deluge::dsp::soft_ceiling::process(sound_stereo, clip, limiter)) {
				// Loud for the first time: the limiter's state is made straight after this render, as the HPF's above
				deluge::memory::requestMakeAfterRender(
				    this, [](void* sound) { (void)static_cast<Sound*>(sound)->engineFx_.getOrMake(); });
			}
		}
	}

	if (straightFromMono) {
		addMonoWithVolume(sound_mono, output, reverbBuffer, postFXVolume, postReverbVolume, reverbSendAmount,
		                  doPanning ? sidePan : nullptr);
	}
	else {
		processReverbSendAndVolume(sound_stereo, reverbBuffer, postFXVolume, postReverbVolume, reverbSendAmount, 0,
		                           true);
	}

	q31_t compThreshold = paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_COMPRESSOR_THRESHOLD);
	compressor.setThreshold(compThreshold);
	if (compThreshold > 0) {
		compressor.renderVolNeutral(sound_stereo, postFXVolume, getBrOtt());
	}
	else {
		compressor.reset();
	}

	if (ceiling && compThreshold > 0) {
		EngineFxState* fx = engineFx_.get();
		(void)deluge::dsp::soft_ceiling::process(sound_stereo, deluge::dsp::soft_ceiling::fullScale,
		                                         (fx != nullptr) ? &fx->compressedCeiling : nullptr);
	}

	if (recorder && recorder->status < RecorderStatus::FINISHED_CAPTURING_BUT_STILL_WRITING) {
		// we need to double it because for reasons I don't understand audio clips max volume is half the sample volume
		recorder->feedAudio(sound_stereo, true, 2);
	}

	// add the sound to the output, i.e. output = output + sound
	if (!straightFromMono) {
		deluge::dsp::block_ops::add(sound_stereo.data(), output.data(), static_cast<int32_t>(output.size()));
	}

	postReverbVolumeLastTime = postReverbVolume;

	sourcesChanged = 0;
	expressionSourcesChangedAtSynthLevel.reset();
	for (int i = 0; i < kNumSources; i++) {
		sources[i].dxPatchChanged = false;
	}

	// Unlike all the other possible reasons we might want to start skipping rendering, delay.repeatsUntilAbandon may
	// have changed state just now.
	if (!delay.repeatsUntilAbandon || startSkippingRenderingAtTime) {
		reassessRenderSkippingStatus(modelStackWithSoundFlags);
	}

	doParamLPF(output.size(), modelStackWithSoundFlags);
}

PLACE_SDRAM_TEXT bool Sound::hasCeiling() const {
	namespace ds = deluge::dsp::drum_synth;
	if (isDrum() || sources[0].oscType != OscType::DRUM_SYNTH) {
		return false;
	}
	const ds::Engine engine = sources[0].drumPatch().engine();
	return ds::isBruno106(engine) || ds::isBrash101(engine) || ds::isBrophet(engine) || ds::isBroog(engine);
}

[[gnu::noinline]] PLACE_SDRAM_TEXT void
Sound::renderApart(ModelStackWithSoundFlags* modelStack, deluge::share::FxPart const& part,
                   std::span<StereoSample> output, int32_t* reverbBuffer, int32_t reverbSendAmount,
                   Delay::State const& delayWorkingState, bool heardHere, SampleRecorder* recorder) {
	using namespace deluge::share;
	namespace ds = deluge::dsp::drum_synth;
	auto* paramManager = static_cast<ParamManagerForTimeline*>(modelStack->paramManager);
	std::span<StereoSample> buffer = part.buffer;
	partBegins(*this, paramManager);
	part.add(0);

	int32_t postFXVolume = paramFinalValues[params::GLOBAL_VOLUME_POST_FX - params::FIRST_GLOBAL];
	const int32_t postReverbVolume = paramFinalValues[params::GLOBAL_VOLUME_POST_REVERB_SEND - params::FIRST_GLOBAL];
	if (postReverbVolumeLastTime == -1) {
		postReverbVolumeLastTime = postReverbVolume;
	}
	// BRUNO106's HPF and the crush
	EngineFxState* engineFx = engineFx_.get();
	if (std::span<StereoSample> left = part.left(FXS_CRUSH); !left.empty()) {
		if (const ds::bruno106::Hpf hpf = brunoHpfNow(paramManager);
		    hpf != ds::bruno106::Hpf::FLAT && engineFx != nullptr) {
			engineFx->brunoHpf.process(left, hpf);
		}
		int32_t itsOwn = postFXVolume;
		processSRRAndBitcrushing(left, &itsOwn, paramManager);
	}
	else if (engineFx != nullptr) {
		engineFx->brunoHpf.idle();
	}
	postFXVolume = crushedVolume(*this, {paramManager, 0, 0}, postFXVolume); // (CLASSIC's)
	part.add(FXS_CRUSH);

	processFX(buffer, modFXType_, paramFinalValues[params::GLOBAL_MOD_FX_RATE - params::FIRST_GLOBAL],
	          paramFinalValues[params::GLOBAL_MOD_FX_DEPTH - params::FIRST_GLOBAL], delayWorkingState, &postFXVolume,
	          paramManager, heardHere, reverbSendAmount >> 1, &part);
	processStutter(buffer, paramManager);

	// The ceiling, the volumes and the compressor, as in render()
	const q31_t threshold = paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_COMPRESSOR_THRESHOLD);
	compressor.setThreshold(threshold);
	if (threshold <= 0) {
		compressor.reset();
	}
	if (std::span<StereoSample> left = part.left(FXS_LEVEL); !left.empty()) {
		const bool ceiling = hasCeiling();
		if (ceiling) {
			const int32_t volume =
			    multiply_32x32_rshift32(std::max(postReverbVolume, postReverbVolumeLastTime), postFXVolume) << 5;
			const float clip = deluge::dsp::soft_ceiling::fullScale * 134217728.f
			                   / static_cast<float>(std::max<int32_t>(volume, 1 << 10));
			(void)deluge::dsp::soft_ceiling::process(left, clip, (engineFx != nullptr) ? &engineFx->ceiling : nullptr);
		}
		processReverbSendAndVolume(left, reverbBuffer + (left.data() - buffer.data()), postFXVolume, postReverbVolume,
		                           reverbSendAmount, 0, true);
		if (threshold > 0) {
			if (part.returns(FXS_LEVEL)) {
				compressor.resume(left[0], getBrOtt());
			}
			compressor.renderVolNeutral(left, postFXVolume, getBrOtt());
			if (ceiling) {
				(void)deluge::dsp::soft_ceiling::process(left, deluge::dsp::soft_ceiling::fullScale,
				                                         (engineFx != nullptr) ? &engineFx->compressedCeiling
				                                                               : nullptr);
			}
		}
	}
	else {
		compressor.gainReduction = 0;
	}
	part.add(FXS_LEVEL);
	if (part.split.joins) {
		part.join();
	}

	if (recorder != nullptr && recorder->status < RecorderStatus::FINISHED_CAPTURING_BUT_STILL_WRITING) {
		recorder->feedAudio(buffer, true, 2);
	}
	deluge::dsp::block_ops::add(buffer.data(), output.data(), static_cast<int32_t>(output.size()));

	postReverbVolumeLastTime = postReverbVolume;
	sourcesChanged = 0;
	expressionSourcesChangedAtSynthLevel.reset();
	for (Source& source : sources) {
		source.dxPatchChanged = false;
	}
	if (!delay.repeatsUntilAbandon || startSkippingRenderingAtTime) {
		reassessRenderSkippingStatus(modelStack);
	}
	doParamLPF(output.size(), modelStack);
}

/// Whether everything render() does to its samples after the voices, but for the volume, reverb send and pan, is off
bool Sound::mayGoStraightFromMono(ParamManager* paramManager, bool delayOn, bool recording, bool panning) {
	namespace ds = deluge::dsp::drum_synth;
	if (delayOn || recording || modFXType_ != ModFXType::NONE || isSRREnabled(paramManager)
	    || isBitcrushingEnabled(paramManager) || hasBassAdjusted(paramManager) || hasTrebleAdjusted(paramManager)
	    || stutterer.isStuttering(this)
	    || paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_COMPRESSOR_THRESHOLD) > 0) {
		return false;
	}
	if (sources[0].oscType != OscType::DRUM_SYNTH) {
		return true;
	}
	// These have a ceiling, which goes by the louder side, and BRUNO106 its HPF
	return !ds::isSynthEngine(sources[0].drumPatch().engine())
	       || (!panning && brunoHpfNow(paramManager) == ds::bruno106::Hpf::FLAT);
}

deluge::dsp::drum_synth::bruno106::Hpf Sound::brunoHpfSetting(ParamManager* paramManager) const {
	namespace ds = deluge::dsp::drum_synth;
	// Its param (automation and parameter locks) picks it above 0, else the saved switch
	const int32_t value = ds::DrumControls::toKnob(
	    paramManager->getPatchedParamSet()->getValue(ds::kDrumControlParams[ds::DrumControls::BRUNO_HPF_SW]));
	const int32_t option = ds::switchFromValue(std::clamp<int32_t>((value + 0x80) >> 8, 0, 127), 4);
	return static_cast<ds::bruno106::Hpf>(
	    (option >= 0) ? option : std::min<uint8_t>(sources[0].drumPatch().get(ds::Patch::BRUNO_HPF), 3));
}

// This is virtual, and gets extended by drums!
void Sound::setSkippingRendering(bool newSkipping) {
	skippingRendering = newSkipping;
}

// Unusually, modelStack may be supplied as NULL, because when unassigning all voices e.g. on song swap, we won't have
// it.
void Sound::startSkippingRendering(ModelStackWithSoundFlags* modelStack) {
	timeStartedSkippingRenderingModFX = AudioEngine::audioSampleTimer;
	timeStartedSkippingRenderingLFO = AudioEngine::audioSampleTimer;
	timeStartedSkippingRenderingArp = AudioEngine::audioSampleTimer;
	// compressor.status = EnvelopeStage::OFF; // Was this doing anything? Have removed, to make all of this completely
	// reversible without doing anything

	setSkippingRendering(true);
	if (grainFX) { // grainFX is null unless GRAIN mod-FX has been used — guard like every other access
		grainFX->startSkippingRendering();
	}
	stopParamLPF(modelStack);
}

void Sound::stopSkippingRendering(ArpeggiatorSettings* arpSettings) {
	if (skippingRendering) {

		int32_t modFXTimeOff = AudioEngine::audioSampleTimer
		                       - timeStartedSkippingRenderingModFX; // This variable is a good indicator of whether it
		                                                            // actually was skipping at all

		// If rendering was actually stopped for any length of time...
		if (modFXTimeOff) {

			// Do LFO
			globalLFO1.tick(AudioEngine::audioSampleTimer - timeStartedSkippingRenderingLFO,
			                getGlobalLFOPhaseIncrement(LFO1_ID, params::GLOBAL_LFO_FREQ_1));
			globalLFO3.tick(AudioEngine::audioSampleTimer - timeStartedSkippingRenderingLFO,
			                getGlobalLFOPhaseIncrement(LFO3_ID, params::GLOBAL_LFO_FREQ_2));

			// Do Mod FX
			modfx.tickLFO(modFXTimeOff, paramFinalValues[params::GLOBAL_MOD_FX_RATE - params::FIRST_GLOBAL]);

			// Do arp
			getArpBackInTimeAfterSkippingRendering(arpSettings);

			// Do sidechain
			// if (paramManager->getPatchCableSet()->isSourcePatchedToSomething(PatchSource::SIDECHAIN)) {
			if (AudioEngine::sizeLastSideChainHit) {
				sidechain.registerHitRetrospectively(AudioEngine::sizeLastSideChainHit,
				                                     AudioEngine::audioSampleTimer - AudioEngine::timeLastSideChainHit);
				//}
			}
			// Special state to make it grab the actual value the first time it's rendered
			postReverbVolumeLastTime = -1;

			// The soft ceiling starts afresh: a loud chord before the silence doesn't turn the next note down
			if (EngineFxState* fx = engineFx_.get()) {
				fx->ceiling = {};
				fx->compressedCeiling = {};
			}

			// clearModFXMemory(); // No need anymore, now we wait for this to basically empty before starting skipping
		}

		setSkippingRendering(false);
	}
}

void Sound::getArpBackInTimeAfterSkippingRendering(ArpeggiatorSettings* arpSettings) {

	if (skippingRendering) {
		if (arpSettings != nullptr && arpSettings->mode != ArpMode::OFF) {
			uint32_t phaseIncrement =
			    arpSettings->getPhaseIncrement(paramFinalValues[params::GLOBAL_ARP_RATE - params::FIRST_GLOBAL]);
			getArp()->gatePos +=
			    (phaseIncrement >> 8) * (AudioEngine::audioSampleTimer - timeStartedSkippingRenderingArp);

			timeStartedSkippingRenderingArp = AudioEngine::audioSampleTimer;
		}
	}
}

uint32_t Sound::getGlobalLFOPhaseIncrement(LFO_ID lfoId, deluge::modulation::params::Global param) {
	LFOConfig& config = lfoConfig[lfoId];
	if (config.syncLevel == SYNC_LEVEL_NONE) {
		return paramFinalValues[param - params::FIRST_GLOBAL];
	}
	return getSyncedLFOPhaseIncrement(config);
}

uint32_t Sound::getSyncedLFOPhaseIncrement(const LFOConfig& config) {
	uint32_t phaseIncrement =
	    (playbackHandler.getTimePerInternalTickInverse()) >> (SYNC_LEVEL_256TH - config.syncLevel);
	switch (config.syncType) {
	case SYNC_TYPE_EVEN:
		// Nothing to do
		break;
	case SYNC_TYPE_TRIPLET:
		phaseIncrement = phaseIncrement * 3 / 2;
		break;
	case SYNC_TYPE_DOTTED:
		phaseIncrement = phaseIncrement * 2 / 3;
		break;
	}
	return phaseIncrement;
}

void Sound::resyncGlobalLFOs(bool reset_state) {
	if (!playbackHandler.isEitherClockActive()) {
		return; // no clock, no sync
	}
	// TOOD: convert to a guard clause. Now avoiding re-indenting the whole function.
	if (lfoConfig[LFO1_ID].syncLevel != SYNC_LEVEL_NONE) {

		timeStartedSkippingRenderingLFO =
		    AudioEngine::audioSampleTimer; // Resets the thing where the number of samples skipped is later converted
		                                   // into LFO phase increment

		globalLFO1.setGlobalInitialPhase(lfoConfig[LFO1_ID], reset_state);

		uint32_t timeSinceLastTick;

		int64_t lastInternalTickDone = playbackHandler.getCurrentInternalTickCount(&timeSinceLastTick);

		// If we're right at the first tick, no need to do anything else!
		if (lastInternalTickDone || timeSinceLastTick) {
			uint32_t numInternalTicksPerPeriod = 3 << (SYNC_LEVEL_256TH - lfoConfig[LFO1_ID].syncLevel);
			switch (lfoConfig[LFO1_ID].syncType) {
			case SYNC_TYPE_EVEN:
				// Nothing to do
				break;
			case SYNC_TYPE_TRIPLET:
				numInternalTicksPerPeriod = numInternalTicksPerPeriod * 2 / 3;
				break;
			case SYNC_TYPE_DOTTED:
				numInternalTicksPerPeriod = numInternalTicksPerPeriod * 3 / 2;
				break;
			}
			uint32_t offsetTicks = (uint64_t)lastInternalTickDone % (uint16_t)numInternalTicksPerPeriod;

			// If we're right at a bar (or something), no need to do anyting else
			if (timeSinceLastTick || offsetTicks) {
				uint32_t timePerInternalTick = playbackHandler.getTimePerInternalTick();
				uint32_t timePerPeriod = numInternalTicksPerPeriod * timePerInternalTick;
				uint32_t offsetTime = offsetTicks * timePerInternalTick + timeSinceLastTick;
				globalLFO1.phase += (uint32_t)((float)offsetTime / timePerPeriod * 4294967296);
			}
		}
	}
	if (lfoConfig[LFO3_ID].syncLevel != SYNC_LEVEL_NONE) {

		timeStartedSkippingRenderingLFO =
		    AudioEngine::audioSampleTimer; // Resets the thing where the number of samples skipped is later converted
		                                   // into LFO phase increment

		globalLFO3.setGlobalInitialPhase(lfoConfig[LFO3_ID], reset_state);

		uint32_t timeSinceLastTick;

		int64_t lastInternalTickDone = playbackHandler.getCurrentInternalTickCount(&timeSinceLastTick);

		// If we're right at the first tick, no need to do anything else!
		if (lastInternalTickDone || timeSinceLastTick) {
			uint32_t numInternalTicksPerPeriod = 3 << (SYNC_LEVEL_256TH - lfoConfig[LFO3_ID].syncLevel);
			switch (lfoConfig[LFO3_ID].syncType) {
			case SYNC_TYPE_EVEN:
				// Nothing to do
				break;
			case SYNC_TYPE_TRIPLET:
				numInternalTicksPerPeriod = numInternalTicksPerPeriod * 2 / 3;
				break;
			case SYNC_TYPE_DOTTED:
				numInternalTicksPerPeriod = numInternalTicksPerPeriod * 3 / 2;
				break;
			}
			uint32_t offsetTicks = (uint64_t)lastInternalTickDone % (uint16_t)numInternalTicksPerPeriod;

			// If we're right at a bar (or something), no need to do anyting else
			if (timeSinceLastTick || offsetTicks) {
				uint32_t timePerInternalTick = playbackHandler.getTimePerInternalTick();
				uint32_t timePerPeriod = numInternalTicksPerPeriod * timePerInternalTick;
				uint32_t offsetTime = offsetTicks * timePerInternalTick + timeSinceLastTick;
				globalLFO3.phase += (uint32_t)((float)offsetTime / timePerPeriod * 4294967296);
			}
		}
	}
}

// ------------------------------------
// ModControllable implementation
// ------------------------------------

// whichKnob is either which physical mod knob, or which MIDI CC code.
// For mod knobs, supply midiChannel as 255
// Returns false if fail due to insufficient RAM.
int32_t Sound::palmParam(ParamManagerForTimeline& paramManager) const {
	return palmOn ? paramManager.getUnpatchedParamSet()->getValue(params::UNPATCHED_PALM)
	              : deluge::dsp::PalmDamper::kOpenParam;
}

void Sound::palmChanged(ModelStackWithAutoParam const* modelStack, int32_t value) {
	if (modelStack->paramId == params::UNPATCHED_PALM && modelStack->modControllable != nullptr
	    && modelStack->paramCollection->getParamKind() == params::Kind::UNPATCHED_SOUND
	    && !deluge::dsp::PalmDamper::isOpen(value)) {
		auto* sound = static_cast<Sound*>(modelStack->modControllable);
		sound->palmOn = !sound->isDrum();
	}
}

void Sound::choosePalmRoute(bool lpfIsOut, bool midNote) {
	using deluge::dsp::PalmRoute;
	palmRoute = PalmRoute::VOICES;
	// Drive comes after a voice's filter, and what's dulled before it still has its bite. (FM has no filter for that)
	if (!hasFilters() || (lpfIsOut && saturation.drive == 0.f)) {
		if (deluge::dsp::PalmTone* tone = palmTone_.get()) {
			tone->start(midNote);
			palmRoute = PalmRoute::TRACK;
		}
		else { // Made straight after this render (no allocator in the render): from the next pick after silence on
			deluge::memory::requestMakeAfterRender(
			    this, [](void* sound) { (void)static_cast<Sound*>(sound)->palmTone_.getOrMake(); });
		}
	}
}

template <typename Sample>
void Sound::processPalm(std::span<Sample> voices, ParamManagerForTimeline& paramManager) {
	deluge::dsp::PalmTone* tone = palmTone_.get();
	if (palmRoute != deluge::dsp::PalmRoute::TRACK || tone == nullptr || voices_.empty()) {
		return;
	}
	// The loudest string, and the highest of those picked together
	const Voice* top = nullptr;
	for (const ActiveVoice& voice : voices_) {
		const float ahead = (top != nullptr) ? voice->palm.octaves() - top->palm.octaves() : 1.f;
		if (ahead > 0.f || (ahead == 0.f && voice->noteCodeAfterArpeggiation > top->noteCodeAfterArpeggiation)) {
			top = &*voice;
		}
	}
	tone->process(voices, palmParam(paramManager), top->palm.octaves(), top->palm.pluck(),
	              top->noteCodeAfterArpeggiation + transpose);
}

bool Sound::learnKnob(MIDICable* cable, ParamDescriptor paramDescriptor, uint8_t whichKnob, uint8_t modKnobMode,
                      uint8_t midiChannel, Song* song) {
	// A knob for PALM: it's wanted. (At the top, where it starts, nothing's heard of it yet)
	if (paramDescriptor.isSetToParamWithNoSource(params::UNPATCHED_START + params::UNPATCHED_PALM) && !isDrum()) {
		palmOn = true;
	}

	// If a mod knob
	if (midiChannel >= 16) {

		// If that knob was patched to something else...
		bool overwroteExistingKnob = (modKnobs[modKnobMode][whichKnob].paramDescriptor != paramDescriptor);

		modKnobs[modKnobMode][whichKnob].paramDescriptor = paramDescriptor;

		if (overwroteExistingKnob) {
			ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(song);
		}

		return true;
	}

	// If a MIDI knob
	else {
		return ModControllableAudio::learnKnob(cable, paramDescriptor, whichKnob, modKnobMode, midiChannel, song);
	}
}

// Song may be NULL
void Sound::ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(Song* song) {

	// We gotta do this for any backedUpParamManagers too!
	int32_t i = song->backedUpParamManagers.search((uint32_t)(ModControllableAudio*)this,
	                                               GREATER_OR_EQUAL); // Search by first word only.

	while (true) {
		if (i >= song->backedUpParamManagers.getNumElements()) {
			break;
		}
		BackedUpParamManager* backedUp = (BackedUpParamManager*)song->backedUpParamManagers.getElementAddress(i);
		if (backedUp->modControllable != this) {
			break;
		}

		if (backedUp->clip) {
			char modelStackMemory[MODEL_STACK_MAX_SIZE];
			ModelStackWithThreeMainThings* modelStackWithThreeMainThings =
			    setupModelStackWithThreeMainThingsButNoNoteRow(modelStackMemory, song, this, backedUp->clip,
			                                                   &backedUp->paramManager);
			ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(modelStackWithThreeMainThings);
		}
		else {
			ensureInaccessibleParamPresetValuesWithoutKnobsAreZeroWithMinimalDetails(&backedUp->paramManager);
		}
		i++;
	}

	song->ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(this); // What does this do exactly, again?
}

const uint8_t patchedParamsWhichShouldBeZeroIfNoKnobAssigned[] = {
    params::LOCAL_PITCH_ADJUST, params::LOCAL_OSC_A_PITCH_ADJUST, params::LOCAL_OSC_B_PITCH_ADJUST,
    params::LOCAL_MODULATOR_0_PITCH_ADJUST, params::LOCAL_MODULATOR_1_PITCH_ADJUST};

/// A drum synth keeps its own settings on the FM modulators' pitch params, which mustn't be reset
static bool drumSynthKeepsParam(const Sound& sound, int32_t p) {
	return sound.sources[0].oscType == OscType::DRUM_SYNTH
	       && (p == params::LOCAL_MODULATOR_0_PITCH_ADJUST || p == params::LOCAL_MODULATOR_1_PITCH_ADJUST);
}

void Sound::ensureInaccessibleParamPresetValuesWithoutKnobsAreZeroWithMinimalDetails(ParamManager* paramManager) {
	resetOldDrumSynthControls(paramManager);

	for (int32_t i = 0; i < sizeof(patchedParamsWhichShouldBeZeroIfNoKnobAssigned); i++) {
		int32_t p = patchedParamsWhichShouldBeZeroIfNoKnobAssigned[i];
		if (drumSynthKeepsParam(*this, p)) {
			continue;
		}
		ensureParamPresetValueWithoutKnobIsZeroWithMinimalDetails(paramManager, p);
	}
}

// Song may be NULL
void Sound::ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(ModelStackWithThreeMainThings* modelStack) {
	resetOldDrumSynthControls(modelStack->paramManager);

	ModelStackWithParamCollection* modelStackWithParamCollection =
	    modelStack->paramManager->getPatchCableSet(modelStack);

	for (int32_t i = 0; i < sizeof(patchedParamsWhichShouldBeZeroIfNoKnobAssigned); i++) {
		if (drumSynthKeepsParam(*this, patchedParamsWhichShouldBeZeroIfNoKnobAssigned[i])) {
			continue;
		}
		ModelStackWithParamId* modelStackWithParamId =
		    modelStackWithParamCollection->addParamId(patchedParamsWhichShouldBeZeroIfNoKnobAssigned[i]);
		ModelStackWithAutoParam* modelStackWithAutoParam = modelStackWithParamId->paramCollection->getAutoParamFromId(
		    modelStackWithParamId, false); // Don't allow creation
		if (modelStackWithAutoParam->autoParam) {
			ensureParamPresetValueWithoutKnobIsZero(modelStackWithAutoParam);
		}
	}
}

// Only worked for patched params
void Sound::ensureParamPresetValueWithoutKnobIsZero(ModelStackWithAutoParam* modelStack) {

	// If the param is automated, we'd better not try setting it to 0 - the user probably wants the automation
	if (modelStack->autoParam->isAutomated()) {
		return;
	}

	for (int32_t k = 0; k < kNumModButtons; k++) {
		for (int32_t w = 0; w < kNumPhysicalModKnobs; w++) {
			if (modKnobs[k][w].paramDescriptor.isSetToParamWithNoSource(modelStack->paramId)) {
				return;
			}
		}
	}

	bool any_assigned = std::ranges::any_of(midi_knobs, [&](const MIDIKnob& knob) {
		return knob.paramDescriptor.isSetToParamWithNoSource(modelStack->paramId);
	});

	// No knobs were assigned to this param, so make it 0
	if (!any_assigned) {
		modelStack->autoParam->setCurrentValueWithNoReversionOrRecording(modelStack, 0);
	}
}

void Sound::ensureParamPresetValueWithoutKnobIsZeroWithMinimalDetails(ParamManager* paramManager, int32_t p) {

	AutoParam* param = &paramManager->getPatchedParamSet()->params[p];

	// If the param is automated, we'd better not try setting it to 0 - the user probably wants the automation
	if (param->isAutomated()) {
		return;
	}

	for (int32_t k = 0; k < kNumModButtons; k++) {
		for (int32_t w = 0; w < kNumPhysicalModKnobs; w++) {
			if (modKnobs[k][w].paramDescriptor.isSetToParamWithNoSource(p)) {
				return;
			}
		}
	}

	bool any_assigned = std::ranges::any_of(midi_knobs, [&](const MIDIKnob& knob) {
		return knob.paramDescriptor.isSetToParamWithNoSource(p); //<
	});

	// No knobs were assigned to this param, so make it 0
	if (!any_assigned) {
		param->setCurrentValueBasicForSetup(0);
	}
}

void Sound::doneReadingFromFile() {
	calculateEffectiveVolume();
	recalculateFineTuner();

	for (int32_t s = 0; s < kNumSources; s++) {
		sources[s].doneReadingFromFile(this);
	}

	setupUnisonDetuners(nullptr);
	setupUnisonStereoSpread();

	for (int32_t m = 0; m < kNumModulators; m++) {
		recalculateModulatorTransposer(m, nullptr);
	}

	// Drum synth sounds all use the same gold knob layout, whenever they were saved
	if (sources[0].oscType == OscType::DRUM_SYNTH) {
		setDrumSynthKnobs(sources[0].drumPatch().engine());
	}
	// So do 303s, including ones saved with v1.7's layout
	else if (synthMode == SynthMode::TB303) {
		setTb303Knobs(true);
	}
}

// Set cents for master transpose
void Sound::set_cents(int8_t new_cents) {
	cents = new_cents;
	recalculateFineTuner();
}

// Setup master transpose
void Sound::recalculateFineTuner() {
	fineTuner.setup((int32_t)cents * 42949672);
}

// Unusually, modelStack may be supplied as NULL, because when unassigning all voices e.g. on song swap, we won't have
// it.
void Sound::voiceUnassigned(ModelStackWithSoundFlags* modelStack) {
	reassessRenderSkippingStatus(modelStack);
}

// modelStack may be NULL if no voices currently active
void Sound::setupUnisonDetuners(ModelStackWithSoundFlags* modelStack) {
	if (numUnison != 1) {
		int32_t detuneScaled = (int32_t)unisonDetune * 42949672;
		int32_t lowestVoice = -(detuneScaled >> 1);
		int32_t voiceSpacing = detuneScaled / (numUnison - 1);

		for (int32_t u = 0; u < numUnison; u++) {

			// Middle unison part gets no detune
			if ((numUnison & 1) && u == ((numUnison - 1) >> 1)) {
				unisonDetuners[u].setNoDetune();
			}
			else {
				unisonDetuners[u].setup(lowestVoice + voiceSpacing * u);
			}
		}
	}
	recalculateAllVoicePhaseIncrements(modelStack); // Can handle NULL
}

void Sound::setupUnisonStereoSpread() {
	if (numUnison != 1) {
		int32_t spreadScaled = (int32_t)unisonStereoSpread * 42949672;
		int32_t lowestVoice = -(spreadScaled >> 1);
		int32_t voiceSpacing = spreadScaled / (numUnison - 1);

		for (int32_t u = 0; u < numUnison; u++) {
			// alternate the voices like -2 +1 0 -1 +2 for more balanced
			// interaction with detune
			bool isOdd = std::min(u, numUnison - 1 - u) & 1;
			int32_t sign = isOdd ? -1 : 1;

			unisonPan[u] = sign * (lowestVoice + voiceSpacing * u);
		}
	}
}

// VOICE > SPREAD: where the next voice sits, +-1073741824 = hard left / right at full spread.
// The SPREAD amount scales this live in Voice::render, so turning it moves held notes too.
int32_t Sound::nextVoiceSpreadPan(int32_t noteCode) {
	constexpr int32_t kFull = 1073741824;
	switch (voiceSpreadMode) {
	case VoiceSpreadMode::KEY:
		// Middle C in the centre, two and a half octaves either side reaches the edge
		return std::clamp<int32_t>(noteCode - 60, -30, 30) * (kFull / 30);
	case VoiceSpreadMode::RANDOM:
		return ((int32_t)getRandom255() - 128) * (kFull >> 7);
	case VoiceSpreadMode::PING_PONG:
		// Each new voice takes the other side
		voiceSpreadCounter ^= 1;
		return (voiceSpreadCounter & 1) ? -kFull : kFull;
	case VoiceSpreadMode::ALTERNATE:
	default: {
		// Eight fixed places, taken round robin: outer pair first, then inner pairs,
		// always swapping sides, so two-note chords go wide and fuller chords fill in
		static constexpr int8_t kPlaces[8] = {-7, 7, -3, 3, -5, 5, -1, 1};
		int32_t place = kPlaces[voiceSpreadCounter & 7];
		voiceSpreadCounter = (voiceSpreadCounter + 1) & 7;
		return place * (kFull / 7);
	}
	}
}

void Sound::calculateEffectiveVolume() {
	// volumeNeutralValueForUnison = (float)getParamNeutralValue(params::LOCAL_VOLUME) / sqrt(numUnison);
	volumeNeutralValueForUnison = (float)134217728 / sqrtf(numUnison);
}

// May change mod knob functions. You must update mod knob levels after calling this
void Sound::setSynthMode(SynthMode value, Song* song) {

	killAllVoices(); // This saves a lot of potential problems, to do with samples playing. E002 was being caused

	SynthMode oldSynthMode = synthMode;
	if (value == SynthMode::TB303 && !ensureTb303()) {
		display->displayError(Error::INSUFFICIENT_RAM);
		return;
	}
	synthMode = value;

	// The 303's knobs go on the gold knobs, laid out like the drum synth engines'
	if (synthMode == SynthMode::TB303 && oldSynthMode != SynthMode::TB303) {
		setTb303Knobs(true);
	}
	else if (synthMode != SynthMode::TB303 && oldSynthMode == SynthMode::TB303) {
		setTb303Knobs(false);
		// The 303 made its clips mono without their flag. A line keeps the mono sequencer on whatever engine comes
		// next: no preset was chosen, so polyphony doesn't decide it here.
		if (song != nullptr) {
			for (Clip* clip : AllClips::everywhere(song)) {
				if (clip->type != ClipType::INSTRUMENT || clip->output == nullptr
				    || clip->output->type != OutputType::SYNTH
				    || static_cast<Sound*>(static_cast<SoundInstrument*>(clip->output)) != this) {
					continue;
				}
				auto* instrumentClip = static_cast<InstrumentClip*>(clip);
				if (instrumentClip->containsAnyNotes()) {
					instrumentClip->monoMode = true;
					instrumentClip->monoParked = false;
				}
			}
		}
	}

	// Change mod knob functions over. Switching *to* FM...
	if (synthMode == SynthMode::FM && oldSynthMode != SynthMode::FM) {
		for (int32_t f = 0; f < kNumModButtons; f++) {
			if (modKnobs[f][0].paramDescriptor.isJustAParam() && modKnobs[f][1].paramDescriptor.isJustAParam()) {
				int32_t p0 = modKnobs[f][0].paramDescriptor.getJustTheParam();
				int32_t p1 = modKnobs[f][1].paramDescriptor.getJustTheParam();

				if ((p0 == params::LOCAL_LPF_RESONANCE || p0 == params::LOCAL_HPF_RESONANCE
				     || p0 == params::UNPATCHED_START + params::UNPATCHED_BASS)
				    && (p1 == params::LOCAL_LPF_FREQ || p1 == params::LOCAL_HPF_FREQ
				        || p1 == params::UNPATCHED_START + params::UNPATCHED_TREBLE)) {
					modKnobs[f][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_MODULATOR_1_VOLUME);
					modKnobs[f][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_MODULATOR_0_VOLUME);
				}
			}
		}
		// switch the filters off so they don't render unless deliberately enabled
		lpfMode = FilterMode::OFF;
		hpfMode = FilterMode::OFF;
	}

	// ... and switching *from* FM...
	if (synthMode != SynthMode::FM && oldSynthMode == SynthMode::FM) {
		for (int32_t f = 0; f < kNumModButtons; f++) {
			if (modKnobs[f][0].paramDescriptor.isSetToParamWithNoSource(params::LOCAL_MODULATOR_1_VOLUME)
			    && modKnobs[f][1].paramDescriptor.isSetToParamWithNoSource(params::LOCAL_MODULATOR_0_VOLUME)) {
				modKnobs[f][0].paramDescriptor.setToHaveParamOnly(params::LOCAL_LPF_RESONANCE);
				modKnobs[f][1].paramDescriptor.setToHaveParamOnly(params::LOCAL_LPF_FREQ);
			}
		}
		// switch the filters back on if needed
		if (lpfMode == FilterMode::OFF) {
			lpfMode = FilterMode::TRANSISTOR_24DB;
		}
		if (hpfMode == FilterMode::OFF) {
			hpfMode = FilterMode::HPLADDER;
		}
	}

	// in Sound::maySourcePatchToParam, the filter mode is checked to determine if patch cables are allowed
	// Setup patching after changing filter mode above to ensure PatchCableAcceptance is correctly determined
	setupPatchingForAllParamManagers(song);
}

void Sound::setTb303V2(bool v2) {
	if (v2) {
		deluge::dsp::tb303::wavetables::ensureBuilt(true);
	}
	tb303V2 = v2;
}

bool Sound::ensureTb303() {
	deluge::dsp::tb303::wavetables::ensureBuilt(tb303V2);
	if (!tb303_) {
		try {
			tb303_ = std::make_unique<deluge::dsp::tb303::Open303>();
		} catch (deluge::exception e) {
			return false;
		}
	}
	// The 303's knob mapping cache and saturation state, made here (menu, picker, song or preset load: every way a
	// Sound becomes a 303 comes through this) so renderTb303 never calls the allocator from the audio render. If it
	// can't be made the 303 still plays: the mapping is worked out every buffer and the saturation is skipped, as
	// before when there was no memory.
	(void)engineFx_.getOrMake();
	return true;
}

namespace {
/// A knob's position, 0 to 1
float tb303Knob(PatchedParamSet* params, int32_t p) {
	return ((float)params->getValue(p) + 2147483648.f) * (1.f / 4294967296.f);
}

int32_t tb303KnobValue(float position) {
	return (int32_t)std::clamp<double>(position * 4294967296.0 - 2147483648.0, -2147483648.0, 2147483647.0);
}

/// Exponential, like Open303's panel
float tb303ExpKnob(float position, float min, float max) {
	return min * std::pow(max / min, position);
}

float tb303ExpKnobPosition(float value, float min, float max) {
	return std::log(value / min) / std::log(max / min);
}

float tb303Decay(float position) {
	return -kTb303DecayNote / std::log(kTb303DecayLeftMin + (kTb303DecayLeftMax - kTb303DecayLeftMin) * position);
}

float tb303DecayPosition(float ms) {
	return (std::exp(-kTb303DecayNote / ms) - kTb303DecayLeftMin) / (kTb303DecayLeftMax - kTb303DecayLeftMin);
}
} // namespace

void Sound::setupTb303Defaults(ParamManager* paramManager) {
	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	auto set = [&](int32_t p, float position) {
		patchedParams->params[p].setCurrentValueBasicForSetup(tb303KnobValue(position));
	};
	set(params::LOCAL_LPF_FREQ, tb303ExpKnobPosition(500.f, kTb303CutoffMin, kTb303CutoffMax));
	set(params::LOCAL_LPF_RESONANCE, 0.65f);
	set(kTb303EnvModParam, 0.45f);
	set(kTb303DecayParam, tb303DecayPosition(400.f));
	set(kTb303AccentParam, 0.6f);
	set(kTb303WaveformParam, 0.f);
	set(kTb303SlideParam, tb303ExpKnobPosition(60.f, kTb303SlideMin, kTb303SlideMax));
	set(kTb303DriveParam, 0.f);
	set(kTb303AmpDecayParam, 0.5f);
	if (tb303V2) {
		// Snappier: the filter lower, more envelope over a shorter decay, and the 303's own slide
		set(params::LOCAL_LPF_FREQ, tb303ExpKnobPosition(400.f, kTb303CutoffMin, kTb303CutoffMax));
		set(params::LOCAL_LPF_RESONANCE, 0.7f);
		set(kTb303EnvModParam, 0.55f);
		set(kTb303DecayParam, tb303DecayPosition(170.f));
		set(kTb303AccentParam, 0.7f);
		set(kTb303SlideParam, tb303ExpKnobPosition(kTb303V2Slide, kTb303SlideMin, kTb303SlideMax));
	}
	tb303FilterMode = deluge::dsp::tb303::FilterMode::DIRT;
	// The Devil Fish's, all on the stock 303
	clearTb303FishParams(paramManager);
	tb303Muffler = deluge::dsp::tb303::Muffler::OFF;
	tb303Sweep = deluge::dsp::tb303::SweepSpeed::NORMAL;
	tb303AccentSweep = true;
	tb303HiReso = false;
	tb303FishRange = false;
	tb303Oversampling = 2;
}

void Sound::clearTb303FishParams(ParamManager* paramManager) {
	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	patchedParams->params[kTb303AccentDecayParam].setCurrentValueBasicForSetup(0);
	patchedParams->params[kTb303SoftAttackParam].setCurrentValueBasicForSetup(-2147483648);
	patchedParams->params[kTb303TrackingParam].setCurrentValueBasicForSetup(0);
	patchedParams->params[kTb303FilterFmParam].setCurrentValueBasicForSetup(0);
}

void Sound::renderTb303(ParamManagerForTimeline* paramManager, std::span<q31_t> buffer) {
	// Turning 1.0 into the level a plain Deluge saw voice sits at
	constexpr float kOutputGain = 4194304.f;

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	EngineFxState* engineFx = engineFx_.get();

	// The knobs mostly stay still, and with every one of them where it was the engine has nothing to pick up. The last
	// ones' switches go in a word. Scenes: a lock on the pitch setting (which is how a scene holds tuning) moves the
	// 303's pitch by as much. The pitch setting's own value does nothing on a 303, as ever.
	const int32_t sceneShift = deluge::scenes::scenes.shiftOn(&patchedParams->params[params::LOCAL_PITCH_ADJUST]);
	const std::array<int32_t, deluge::dsp::tb303::Open303::kNumRawControls> raw{
	    patchedParams->getValue(params::LOCAL_LPF_FREQ),
	    patchedParams->getValue(params::LOCAL_LPF_RESONANCE),
	    patchedParams->getValue(kTb303EnvModParam),
	    patchedParams->getValue(kTb303DecayParam),
	    patchedParams->getValue(kTb303AccentParam),
	    patchedParams->getValue(kTb303WaveformParam),
	    patchedParams->getValue(kTb303SlideParam),
	    patchedParams->getValue(kTb303DriveParam),
	    patchedParams->getValue(kTb303AmpDecayParam),
	    patchedParams->getValue(kTb303AccentDecayParam),
	    patchedParams->getValue(kTb303SoftAttackParam),
	    patchedParams->getValue(kTb303TrackingParam),
	    patchedParams->getValue(kTb303FilterFmParam),
	    sceneShift,
	    transpose,
	    cents,
	    static_cast<int32_t>(tb303FilterMode) | static_cast<int32_t>(tb303Muffler) << 4
	        | static_cast<int32_t>(tb303Sweep) << 8 | static_cast<int32_t>(tb303AccentSweep) << 12
	        | static_cast<int32_t>(tb303HiReso) << 13 | static_cast<int32_t>(tb303FishRange) << 14
	        | static_cast<int32_t>(tb303Oversampling) << 16 | static_cast<int32_t>(tb303V2) << 18};
	if (tb303_->moved(raw)) [[unlikely]] {
		updateTb303Controls(patchedParams, sceneShift);
	}
	const int32_t palm = palmParam(*paramManager);
	tb303_->setPalm(deluge::dsp::PalmDamper::isOpen(palm) ? 0.f : deluge::dsp::PalmFeel::weightOf(palm));
	tb303_->render(buffer, kOutputGain);

	saturateEngine(buffer);
}

/// The 303's knobs and switches, as its engine takes them
void Sound::updateTb303Controls(PatchedParamSet* patchedParams, int32_t sceneShift) {
	deluge::dsp::tb303::Controls controls;

	// The knobs with libm in their mapping, worked out again only when their values move: a still knob gives the same
	// answer it did last time. Kept in the engine state block (made by ensureTb303, never here: no allocator in
	// render); without one (no memory), worked out every time.
	EngineFxState* engineFx = engineFx_.get();
	EngineFxState::Tb303Mapping scratch;
	EngineFxState::Tb303Mapping& map = engineFx ? engineFx->tb303Mapping : scratch;
	const int32_t cutoffValue = patchedParams->getValue(params::LOCAL_LPF_FREQ);
	const int32_t decayValue = patchedParams->getValue(kTb303DecayParam);
	const int32_t accentDecayValue = patchedParams->getValue(kTb303AccentDecayParam);
	const int32_t slideValue = patchedParams->getValue(kTb303SlideParam);
	const int32_t ampDecayValue = patchedParams->getValue(kTb303AmpDecayParam);
	const int32_t softAttackValue = patchedParams->getValue(kTb303SoftAttackParam);
	const bool remap = !map.valid;
	if (remap || cutoffValue != map.cutoffKnob || tb303FishRange != map.fishRange) [[unlikely]] {
		const float cutoffKnob = tb303Knob(patchedParams, params::LOCAL_LPF_FREQ);
		map.cutoff = tb303FishRange ? tb303ExpKnob(cutoffKnob, kTb303FishCutoffMin, kTb303FishCutoffMax)
		                            : tb303ExpKnob(cutoffKnob, kTb303CutoffMin, kTb303CutoffMax);
		map.cutoffKnob = cutoffValue;
		map.fishRange = tb303FishRange;
	}
	if (remap || decayValue != map.decayKnob || accentDecayValue != map.accentDecayKnob || tb303V2 != map.v2)
	    [[unlikely]] {
		map.decay = tb303Decay(tb303Knob(patchedParams, kTb303DecayParam));
		// The Devil Fish. Accent decay: the 303's half of Decay at the knob's centre (on a V2 a fixed time, wherever
		// Decay is), an eighth of that to 8 times it.
		map.accentDecay = std::clamp((tb303V2 ? kTb303V2AccentDecay : 0.5f * map.decay)
		                                 * std::exp2(6.f * (tb303Knob(patchedParams, kTb303AccentDecayParam) - 0.5f)),
		                             10.f, 3000.f);
		map.v2 = tb303V2;
		map.decayKnob = decayValue;
		map.accentDecayKnob = accentDecayValue;
	}
	if (remap || slideValue != map.slideKnob) [[unlikely]] {
		map.slideTime = tb303ExpKnob(tb303Knob(patchedParams, kTb303SlideParam), kTb303SlideMin, kTb303SlideMax);
		map.slideKnob = slideValue;
	}
	if (remap || ampDecayValue != map.ampDecayKnob) [[unlikely]] {
		// Amp decay: 60 ms to Open303's 1230 ms at the centre, on up to holding for as long as the note does at the top
		const float ampDecay = tb303Knob(patchedParams, kTb303AmpDecayParam);
		map.ampDecay = kTb303AmpDecayMin * std::pow(kTb303AmpDecayMid / kTb303AmpDecayMin, 2.f * ampDecay);
		map.ampSustain = (ampDecay >= 0.98f) ? 1.f : 0.f;
		map.ampDecayKnob = ampDecayValue;
	}
	if (remap || softAttackValue != map.softAttackKnob) [[unlikely]] {
		// Soft attack: none at the bottom, then 0.3 to 30 ms
		const float softAttack = tb303Knob(patchedParams, kTb303SoftAttackParam);
		map.softAttack = (softAttack > 0.f) ? 0.3f * std::exp2(6.6438562f * softAttack) : 0.f;
		map.softAttackKnob = softAttackValue;
	}
	map.valid = true;

	controls.cutoff = map.cutoff;
	controls.resonance = 100.f * tb303Knob(patchedParams, params::LOCAL_LPF_RESONANCE);
	controls.envMod = 100.f * tb303Knob(patchedParams, kTb303EnvModParam);
	controls.decay = map.decay;
	controls.accent = 100.f * tb303Knob(patchedParams, kTb303AccentParam);
	controls.waveform = tb303Knob(patchedParams, kTb303WaveformParam);
	controls.slideTime = map.slideTime;
	controls.drive = tb303Knob(patchedParams, kTb303DriveParam);
	controls.ampDecay = map.ampDecay;
	controls.ampSustain = map.ampSustain;
	controls.filterMode = tb303FilterMode;
	controls.accentDecay = map.accentDecay;
	controls.softAttack = map.softAttack;
	// Tracking and filter FM are off at the centre. Tracking: right up to 150% (over-tracking), left down to -100%.
	// Filter FM: up to 8 octaves of cutoff per unit of VCA output, each side its own polarity, finer near the centre.
	const float tracking = 2.f * tb303Knob(patchedParams, kTb303TrackingParam) - 1.f;
	controls.tracking = (tracking > 0.f) ? 1.5f * tracking : tracking;
	const float fm = 2.f * tb303Knob(patchedParams, kTb303FilterFmParam) - 1.f;
	controls.filterFm = 8.f * fm * std::abs(fm);
	controls.muffler = tb303Muffler;
	controls.sweepSpeed = tb303Sweep;
	controls.accentSweep = tb303AccentSweep;
	controls.hiResonance = tb303HiReso;
	controls.fishRange = tb303FishRange;
	controls.oversampling = tb303Oversampling;
	controls.v2 = tb303V2;
	tb303_->setControls(controls);
	const float scenePitch = (float)sceneShift * (12.f / 536870912.f);
	tb303_->setPitchOffset((float)transpose + (float)cents * 0.01f + scenePitch);
}

float Sound::tb303Pitch(ParamManagerForTimeline* paramManager) {
	const float scenePitch =
	    (float)deluge::scenes::scenes.shiftOn(&paramManager->getPatchedParamSet()->params[params::LOCAL_PITCH_ADJUST])
	    * (12.f / 536870912.f);
	return (float)transpose + (float)cents * 0.01f + scenePitch;
}

// At the same point and level the voices get it
void Sound::saturateEngine(std::span<q31_t> buffer) {
	EngineFxState* fx = saturation.drive ? engineFx_.get() : nullptr;
	if (fx != nullptr) {
		if (saturation.type != deluge::dsp::SaturationType::CLASSIC) {
			getSaturator(deluge::dsp::Saturator::kVoiceUnit).process(buffer.data(), buffer.size(), fx->tb303Saturation);
		}
		else {
			int32_t shiftAmount = getShiftAmountForSaturation();
			for (q31_t& sample : buffer) {
				saturate(&sample, &fx->tb303ClassicSaturation, shiftAmount);
			}
		}
	}
}

void Sound::setModulatorTranspose(int32_t m, int32_t value, ModelStackWithSoundFlags* modelStack) {
	modulatorTranspose[m] = value;
	recalculateAllVoicePhaseIncrements(modelStack);
}

void Sound::setModulatorCents(int32_t m, int32_t value, ModelStackWithSoundFlags* modelStack) {
	modulatorCents[m] = value;
	recalculateModulatorTransposer(m, modelStack);
}

// Can handle NULL modelStack, which you'd only want to do if no Voices active
void Sound::recalculateModulatorTransposer(uint8_t m, ModelStackWithSoundFlags* modelStack) {
	modulatorTransposers[m].setup((int32_t)modulatorCents[m] * 42949672);
	recalculateAllVoicePhaseIncrements(modelStack); // Can handle NULL
}

// Can handle NULL modelStack, which you'd only want to do if no Voices active
void Sound::recalculateAllVoicePhaseIncrements(ModelStackWithSoundFlags* modelStack) {

	if (voices_.empty() || modelStack == nullptr) {
		return; // These two "should" always be false in tandem...
	}

	for (const ActiveVoice& voice : voices_) {
		voice->calculatePhaseIncrements(modelStack);
	}
}

void Sound::setNumUnison(int32_t newNum, ModelStackWithSoundFlags* modelStack) {
	int32_t oldNum = numUnison;

	numUnison = newNum;
	setupUnisonDetuners(modelStack); // Can handle NULL. Also calls recalculateAllVoicePhaseIncrements()
	setupUnisonStereoSpread();
	calculateEffectiveVolume();

	// Effective volume has changed. Need to pass that change onto Voices
	for (const ActiveVoice& voice : voices_) {
		// Parts from oldNum up weren't set up by this Voice's note-on, so their state is stale or uninitialised (the
		// count can also jump by more than one, e.g. with affect-entire on a kit). Start them like the last existing
		// part. Samples and DX7 need per-part resources (a VoiceSample, a DxVoice) that the part doesn't have, so
		// they start inactive - samples are set up below, a DX7 part sounds from the next note.
		for (int32_t u = std::max(oldNum, 1_i32); u < newNum; u++) {
			for (int32_t s = 0; s < kNumSources; s++) {
				VoiceUnisonPartSource& newPart = voice->unisonParts[u].sources[s];
				VoiceUnisonPartSource const& oldPart = voice->unisonParts[oldNum - 1].sources[s];
				bool needsOwnResources = sources[s].oscType == OscType::SAMPLE || sources[s].oscType == OscType::DX7;
				newPart.active = oldPart.active && !needsOwnResources;
				newPart.oscPos = oldPart.oscPos;
				newPart.phaseIncrementStoredValue = oldPart.phaseIncrementStoredValue;
				newPart.carrierFeedback = oldPart.carrierFeedback;
			}
		}

		if (synthMode == SynthMode::SUBTRACTIVE) {
			for (int32_t s = 0; s < kNumSources; s++) {
				bool sourceEverActive = modelStack->checkSourceEverActive(s);

				if (sourceEverActive && synthMode != SynthMode::FM && sources[s].oscType == OscType::SAMPLE
				    && voice->guides[s].audioFileHolder && voice->guides[s].audioFileHolder->audioFile) {

					// For samples, set the current play pos for each new unison part, if num unison went up
					for (int32_t u = std::max(oldNum, 1_i32); u < newNum; u++) {

						VoiceUnisonPartSource* newPart = &voice->unisonParts[u].sources[s];
						VoiceUnisonPartSource* oldPart = &voice->unisonParts[oldNum - 1].sources[s];

						newPart->active = oldPart->active;

						if (newPart->active) {
							newPart->voiceSample = AudioEngine::solicitVoiceSample();
							if (newPart->voiceSample == nullptr) {
								newPart->active = false;
								continue;
							}

							VoiceSample& newVoiceSample = *newPart->voiceSample;
							VoiceSample& oldVoiceSample = *oldPart->voiceSample;

							// Just clones the SampleLowLevelReader stuff - assign through the base subobject so this
							// can't slice via the implicit VoiceSample(SampleLowLevelReader&&) conversion and clobber
							// the derived members (timeStretcher/cache). See the matching guard in
							// TimeStretcher::hopEnd.
							static_cast<SampleLowLevelReader&>(newVoiceSample) = SampleLowLevelReader(oldVoiceSample);
							newVoiceSample.pendingSamplesLate = oldVoiceSample.pendingSamplesLate;
							newVoiceSample.doneFirstRenderYet = true;

							// Don't do any caching for new part. Old parts will stop using their cache anyway
							// because their pitch will have changed
							newVoiceSample.stopUsingCache(
							    &voice->guides[s], (Sample*)voice->guides[s].audioFileHolder->audioFile,
							    voice->getPriorityRating(),
							    voice->guides[s].getLoopingType(sources[s]) == LoopType::LOW_LEVEL);
							// TODO: should really check success of that...
						}
					}

					// Release the removed parts' samples, if num unison went down
					for (int32_t u = newNum; u < oldNum; u++) {
						for (int32_t l = 0; l < kNumClustersLoadedAhead; l++) {
							voice->unisonParts[u].sources[s].unassign(false);
						}
					}
				}
			}
		}
	}
}

void Sound::setUnisonDetune(int32_t newAmount, ModelStackWithSoundFlags* modelStack) {
	unisonDetune = newAmount;
	setupUnisonDetuners(modelStack); // Can handle NULL
}

void Sound::setUnisonStereoSpread(int32_t newAmount) {
	unisonStereoSpread = newAmount;
	setupUnisonStereoSpread();
}

bool Sound::anyNoteIsOn() {

	ArpeggiatorSettings* arpSettings = getArpSettings();

	if (arpSettings != nullptr && arpSettings->mode != ArpMode::OFF) {
		return (getArp()->hasAnyInputNotesActive());
	}

	return !voices_.empty() || tb303Sounding() || deluge::share::sounding(this);
}

bool Sound::hasFilters() {
	return (lpfMode != FilterMode::OFF || hpfMode != FilterMode::OFF);
}

void Sound::readParamsFromFile(Deserializer& reader, ParamManagerForTimeline* paramManager,
                               int32_t readAutomationUpToPos) {
	char const* tagName;
	reader.match('{');
	while (*(tagName = reader.readNextTagOrAttributeName())) {
		if (readParamTagFromFile(reader, tagName, paramManager, readAutomationUpToPos)) {}
		else {
			reader.exitTag(tagName);
		}
	}
	reader.match('}');
}

// paramManager only required for old old song files, or for presets (because you'd be wanting to extract the
// defaultParams into it) arpSettings optional - no need if you're loading a new V2.0+ song where Instruments are all
// separate from Clips and won't store any arp stuff
Error Sound::readFromFile(Deserializer& reader, ModelStackWithModControllable* modelStack,
                          int32_t readAutomationUpToPos, ArpeggiatorSettings* arpSettings) {

	modulatorTranspose[1] = 0;
	oscRetriggerPhase.fill(0);
	modulatorRetriggerPhase.fill(0);

	char const* tagName;

	ParamManagerForTimeline paramManager;

	while (*(tagName = reader.readNextTagOrAttributeName())) {
		Error result = readTagFromFileOrError(reader, tagName, &paramManager, readAutomationUpToPos, arpSettings,
		                                      modelStack->song);
		if (result == Error::NONE) {}
		else if (result != Error::RESULT_TAG_UNUSED) {
			return result;
		}
		else {
			reader.exitTag(tagName);
		}
	}

	// old FM patches can have a filter mode saved in them even though it wouldn't have rendered at the time
	if (synthMode == SynthMode::FM && song_firmware_version < FirmwareVersion::community({1, 2, 0})) {
		hpfMode = FilterMode::OFF;
		lpfMode = FilterMode::OFF;
	}

	// If we actually got a paramManager, we can do resonance compensation on it
	if (paramManager.containsAnyMainParamCollections()) {
		if (song_firmware_version < FirmwareVersion::official({1, 2, 0})) {
			compensateVolumeForResonance(modelStack->addParamManager(&paramManager));
		}

		possiblySetupDefaultExpressionPatching(&paramManager);

		// And, we file it with the Song
		modelStack->song->backUpParamManager(this, (Clip*)modelStack->getTimelineCounterAllowNull(), &paramManager,
		                                     true);
	}

	doneReadingFromFile();

	// Ensure all MIDI knobs reference correct volume...
	for (MIDIKnob& knob : midi_knobs) {
		ensureKnobReferencesCorrectVolume(knob);
	}

	return Error::NONE;
}

Error Sound::createParamManagerForLoading(ParamManagerForTimeline* paramManager) {

	Error error = paramManager->setupWithPatching();
	if (error != Error::NONE) {
		return error;
	}

	initParams(paramManager);

	paramManager->getUnpatchedParamSet()->params[params::UNPATCHED_SIDECHAIN_SHAPE].setCurrentValueBasicForSetup(
	    2147483647); // Hmm, why this here? Obviously I had some reason...
	return Error::NONE;
}

void Sound::compensateVolumeForResonance(ModelStackWithThreeMainThings* modelStack) {

	// If it was an old-firmware file, we need to compensate for resonance
	if (song_firmware_version < FirmwareVersion::official({1, 2, 0}) && synthMode != SynthMode::FM) {
		if (modelStack->paramManager->resonanceBackwardsCompatibilityProcessed) {
			return;
		}

		modelStack->paramManager->resonanceBackwardsCompatibilityProcessed = true;

		PatchedParamSet* patchedParams = modelStack->paramManager->getPatchedParamSet();

		int32_t compensation = interpolateTableSigned(patchedParams->getValue(params::LOCAL_LPF_RESONANCE) + 2147483648,
		                                              32, oldResonanceCompensation, 3);
		float compensationDB = (float)compensation / (1024 << 16);

		if (compensationDB > 0.1) {
			// Uart::print("compensating dB: ");
			// Uart::println((int32_t)(compensationDB * 100));
			patchedParams->shiftParamVolumeByDB(params::GLOBAL_VOLUME_POST_FX, compensationDB);
		}

		ModelStackWithParamCollection* modelStackWithParamCollection =
		    modelStack->paramManager->getPatchCableSet(modelStack);

		PatchCableSet* patchCableSet = (PatchCableSet*)modelStackWithParamCollection->paramCollection;

		patchCableSet->setupPatching(
		    modelStackWithParamCollection); // So that we may then call doesParamHaveSomethingPatchedToIt(), below

		// If no LPF on, and resonance is at 50%, set it to 0%
		if (!patchCableSet->doesParamHaveSomethingPatchedToIt(params::LOCAL_LPF_FREQ)
		    && !patchedParams->params[params::LOCAL_LPF_FREQ].isAutomated()
		    && patchedParams->params[params::LOCAL_LPF_FREQ].getCurrentValue() >= 2147483602
		    && !patchedParams->params[params::LOCAL_LPF_RESONANCE].isAutomated()
		    && patchedParams->params[params::LOCAL_LPF_RESONANCE].getCurrentValue() <= 0
		    && patchedParams->params[params::LOCAL_LPF_RESONANCE].getCurrentValue() >= -23) {
			patchedParams->params[params::LOCAL_LPF_RESONANCE].currentValue = -2147483648;
		}
	}
}

// paramManager only required for old old song files
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wstack-usage="
/**
 * Reads the parameters from the reader's current file into paramManager
 * stack usage would be unbounded if file contained infinite tags
 */
Error Sound::readSourceFromFile(Deserializer& reader, int32_t s, ParamManagerForTimeline* paramManager,
                                int32_t readAutomationUpToPos) {

	Source* source = &sources[s];

	char const* tagName;
	while (*(tagName = reader.readNextTagOrAttributeName())) {
		if (!strcmp(tagName, "type")) {
			source->setOscType(stringToOscType(reader.readTagOrAttributeValue()));
			reader.exitTag("type");
		}
		else if (!strcmp(tagName, "phaseWidth")) {
			ENSURE_PARAM_MANAGER_EXISTS
			patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_PHASE_WIDTH + s,
			                         readAutomationUpToPos);
			reader.exitTag("phaseWidth");
		}
		else if (!strcmp(tagName, "volume")) {
			ENSURE_PARAM_MANAGER_EXISTS
			patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_VOLUME + s,
			                         readAutomationUpToPos);
			reader.exitTag("volume");
		}
		else if (!strcmp(tagName, "transpose")) {
			source->transpose = reader.readTagOrAttributeValueInt();
			reader.exitTag("transpose");
		}
		else if (!strcmp(tagName, "cents")) {
			source->cents = reader.readTagOrAttributeValueInt();
			reader.exitTag("cents");
		}
		else if (!strcmp(tagName, "loopMode")) {
			source->repeatMode = static_cast<SampleRepeatMode>(reader.readTagOrAttributeValueInt());
			source->repeatMode = std::min(source->repeatMode, static_cast<SampleRepeatMode>(kNumRepeatModes - 1));
			reader.exitTag("loopMode");
		}
		else if (!strcmp(tagName, "oscillatorSync")) {
			int32_t value = reader.readTagOrAttributeValueInt();
			oscillatorSync = (value != 0);
			reader.exitTag("oscillatorSync");
		}
		else if (!strcmp(tagName, "reversed")) {
			source->sampleControls.reversed = reader.readTagOrAttributeValueInt();
			reader.exitTag("reversed");
		}
		else if (!strcmp(tagName, "dx7patch")) {
			DxPatch* patch = source->ensureDxPatch();
			if (patch == nullptr) {
				return Error::INSUFFICIENT_RAM;
			}
			int len = reader.readTagOrAttributeValueHexBytes(patch->params, 156);
			patch->updateEngineMode(); // the core for this voice's algorithm and feedback
			reader.exitTag("dx7patch");
		}
		else if (!strcmp(tagName, "dx7randomdetune")) {
			DxPatch* patch = source->ensureDxPatch();
			if (patch == nullptr) {
				return Error::INSUFFICIENT_RAM;
			}
			patch->random_detune = reader.readTagOrAttributeValueInt();
			reader.exitTag("dx7randomdetune");
		}
		else if (!strcmp(tagName, "drumSynth")) {
			auto& bytes = source->editDrumPatch().bytes();
			const int32_t length = reader.readTagOrAttributeValueHexBytes(bytes.data(), bytes.size());
			source->editDrumPatch().clampAll();
			source->editDrumPatch().loadedBytes(length);
			reader.exitTag("drumSynth");
		}
		else if (!strcmp(tagName, "drumSynthPatch")) {
			// Saved by the first, kick-and-tom-only test build
			uint8_t legacy[12];
			int32_t length = reader.readTagOrAttributeValueHexBytes(legacy, sizeof(legacy));
			source->editDrumPatch().readLegacyDrumBytes(legacy, length);
			source->editDrumPatch().loadedBytes(0);
			reader.exitTag("drumSynthPatch");
		}
		else if (!strcmp(tagName, "dx7enginemode")) {
			DxPatch* patch = source->ensureDxPatch();
			if (patch == nullptr) {
				return Error::INSUFFICIENT_RAM;
			}
			patch->setEngineMode(reader.readTagOrAttributeValueInt());
			reader.exitTag("dx7enginemode");
		}
		/*
		else if (!strcmp(tagName, "sampleSync")) {
		    source->sampleSync = stringToBool(reader.readTagContents());
		    reader.exitTag("sampleSync");
		}
		*/
		else if (!strcmp(tagName, "timeStretchEnable")) {
			source->sampleControls.pitchAndSpeedAreIndependent = reader.readTagOrAttributeValueInt();
			reader.exitTag("timeStretchEnable");
		}
		else if (!strcmp(tagName, "timeStretchAmount")) {
			source->timeStretchAmount = reader.readTagOrAttributeValueInt();
			reader.exitTag("timeStretchAmount");
		}
		else if (!strcmp(tagName, "chopStretch")) {
			source->sampleControls.chopStretch = reader.readTagOrAttributeValueInt();
			reader.exitTag("chopStretch");
		}
		else if (!strcmp(tagName, "offsetWraps")) {
			source->offsetWraps = reader.readTagOrAttributeValueInt();
			reader.exitTag("offsetWraps");
		}
		else if (!strcmp(tagName, "sliceStarts")) {
			// AUTOSLICE: written after fileName, so osc 1's one sample range exists by now
			uint8_t bytes[4 * deluge::slices::kMaxSlices];
			int32_t numBytes = reader.readTagOrAttributeValueHexBytes(bytes, sizeof(bytes));
			// Four bytes per slice; test4 songs wrote two (the slice count is read by now, so the length tells)
			int32_t bytesPerSlice = (source->sliceCount >= 2 && numBytes == 2 * source->sliceCount) ? 2 : 4;
			if (source->oscType == OscType::SAMPLE && source->ranges.elementSize == sizeof(MultisampleRange)
			    && source->ranges.getNumElements() == 1) {
				auto* range = static_cast<MultisampleRange*>(source->ranges.getElement(0));
				for (int32_t i = 0; i < numBytes / bytesPerSlice; i++) {
					const uint8_t* b = &bytes[bytesPerSlice * i];
					int32_t move = (bytesPerSlice == 2) ? static_cast<int16_t>((b[0] << 8) | b[1])
					                                    : static_cast<int32_t>((static_cast<uint32_t>(b[0]) << 24)
					                                                           | (b[1] << 16) | (b[2] << 8) | b[3]);
					if (move != 0) {
						range->sampleHolder.setSliceStartMove(i, move, false); // Region not read yet
					}
				}
			}
			reader.exitTag("sliceStarts");
		}
		else if (!strcmp(tagName, "sliceCount")) {
			int32_t count = reader.readTagOrAttributeValueInt();
			source->sliceCount = (count >= 2) ? std::min<int32_t>(count, deluge::slices::kMaxSlices) : 0;
			reader.exitTag("sliceCount");
		}
		else if (!strcmp(tagName, "bsDensity")) {
			source->bsDensity = std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 1, 9);
			reader.exitTag("bsDensity");
		}
		else if (!strcmp(tagName, "bsWidth")) {
			source->bsWidth = std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0, 50);
			reader.exitTag("bsWidth");
		}
		else if (!strcmp(tagName, "bsSub")) {
			source->bsSub = std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0, 50);
			reader.exitTag("bsSub");
		}
		else if (!strcmp(tagName, "bsSubSquare")) {
			source->bsSubSquare = reader.readTagOrAttributeValueInt() != 0;
			reader.exitTag("bsSubSquare");
		}
		else if (!strcmp(tagName, "chipModel")) {
			source->chipModel =
			    std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0, deluge::dsp::Chip::kNumModels - 1);
			reader.exitTag("chipModel");
		}
		else if (!strcmp(tagName, "chipMacro")) {
			source->chipMacro =
			    std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0, deluge::dsp::Chip::kNumMacros - 1);
			reader.exitTag("chipMacro");
		}
		else if (!strcmp(tagName, "chipSpeed")) {
			source->chipSpeed =
			    std::clamp<int32_t>(reader.readTagOrAttributeValueInt(), 0, deluge::dsp::Chip::kMaxSpeed);
			reader.exitTag("chipSpeed");
		}
		else if (!strcmp(tagName, "chipVolSteps")) {
			source->chipVolSteps = reader.readTagOrAttributeValueInt() != 0;
			reader.exitTag("chipVolSteps");
		}
		else if (!strcmp(tagName, "linearInterpolation")) {
			if (reader.readTagOrAttributeValueInt()) {
				source->sampleControls.interpolationMode = InterpolationMode::LINEAR;
			}
			reader.exitTag("linearInterpolation");
		}
		else if (!strcmp(tagName, "retrigPhase")) {
			oscRetriggerPhase[s] = reader.readTagOrAttributeValueInt();
			reader.exitTag("retrigPhase");
		}
		else if (!strcmp(tagName, "fileName")) {

			MultiRange* range = source->getOrCreateFirstRange();
			if (!range) {
				return Error::INSUFFICIENT_RAM;
			}

			reader.readTagOrAttributeValueString(&range->getAudioFileHolder()->filePath);

			reader.exitTag("fileName");
		}
		else if (!strcmp(tagName, "zone")) {

			MultisampleRange* range = (MultisampleRange*)source->getOrCreateFirstRange();
			if (!range) {
				return Error::INSUFFICIENT_RAM;
			}

			range->sampleHolder.startMSec = 0;
			range->sampleHolder.endMSec = 0;
			range->sampleHolder.startPos = 0;
			range->sampleHolder.endPos = 0;
			reader.match('{');

			while (*(tagName = reader.readNextTagOrAttributeName())) {
				if (!strcmp(tagName, "startSeconds")) {
					range->sampleHolder.startMSec += reader.readTagOrAttributeValueInt() * 1000;
					reader.exitTag("startSeconds");
				}
				else if (!strcmp(tagName, "startMilliseconds")) {
					range->sampleHolder.startMSec += reader.readTagOrAttributeValueInt();
					reader.exitTag("startMilliseconds");
				}
				else if (!strcmp(tagName, "endSeconds")) {
					range->sampleHolder.endMSec += reader.readTagOrAttributeValueInt() * 1000;
					reader.exitTag("endSeconds");
				}
				else if (!strcmp(tagName, "endMilliseconds")) {
					range->sampleHolder.endMSec += reader.readTagOrAttributeValueInt();
					reader.exitTag("endMilliseconds");
				}

				else if (!strcmp(tagName, "startSamplePos")) {
					range->sampleHolder.startPos = reader.readTagOrAttributeValueInt();
					reader.exitTag("startSamplePos");
				}
				else if (!strcmp(tagName, "endSamplePos")) {
					range->sampleHolder.endPos = reader.readTagOrAttributeValueInt();
					reader.exitTag("endSamplePos");
				}

				else if (!strcmp(tagName, "startLoopPos")) {
					range->sampleHolder.loopStartPos = reader.readTagOrAttributeValueInt();
					reader.exitTag("startLoopPos");
				}
				else if (!strcmp(tagName, "endLoopPos")) {
					range->sampleHolder.loopEndPos = reader.readTagOrAttributeValueInt();
					reader.exitTag("endLoopPos");
				}

				else {
					reader.exitTag(tagName);
				}
			}
			reader.exitTag("zone", true);
		}
		else if (!strcmp(tagName, "sampleRanges") || !strcmp(tagName, "wavetableRanges")) {
			reader.match('[');
			while (reader.match('{') && *(tagName = reader.readNextTagOrAttributeName())) {

				if (!strcmp(tagName, "sampleRange") || !strcmp(tagName, "wavetableRange")) {
					// is a sampleRange or wavetableRange

					char tempMemory[source->ranges.elementSize];

					MultiRange* tempRange;
					if (source->oscType == OscType::WAVETABLE) {
						tempRange = new (tempMemory) MultiWaveTableRange();
					}
					else {
						tempRange = new (tempMemory) MultisampleRange();
					}

					AudioFileHolder* holder = tempRange->getAudioFileHolder();
					reader.match('{');
					while (*(tagName = reader.readNextTagOrAttributeName())) {

						if (!strcmp(tagName, "fileName")) {
							reader.readTagOrAttributeValueString(&holder->filePath);
							reader.exitTag("fileName");
						}
						else if (!strcmp(tagName, "rangeTopNote")) {
							tempRange->topNote = reader.readTagOrAttributeValueInt();
							reader.exitTag("rangeTopNote");
						}
						else if (source->oscType != OscType::WAVETABLE) {
							if (!strcmp(tagName, "zone")) {
								reader.match('{');
								while (*(tagName = reader.readNextTagOrAttributeName())) {
									if (!strcmp(tagName, "startSamplePos")) {
										((SampleHolder*)holder)->startPos = reader.readTagOrAttributeValueInt();
										reader.exitTag("startSamplePos");
									}
									else if (!strcmp(tagName, "endSamplePos")) {
										((SampleHolder*)holder)->endPos = reader.readTagOrAttributeValueInt();
										reader.exitTag("endSamplePos");
									}

									else if (!strcmp(tagName, "startLoopPos")) {
										((SampleHolderForVoice*)holder)->loopStartPos =
										    reader.readTagOrAttributeValueInt();
										reader.exitTag("startLoopPos");
									}
									else if (!strcmp(tagName, "endLoopPos")) {
										((SampleHolderForVoice*)holder)->loopEndPos =
										    reader.readTagOrAttributeValueInt();
										reader.exitTag("endLoopPos");
									}
									else {
										reader.exitTag(tagName);
									}
								}
								reader.exitTag("zone", true);
							}
							else if (!strcmp(tagName, "transpose")) {
								((SampleHolderForVoice*)holder)->transpose = reader.readTagOrAttributeValueInt();
								reader.exitTag("transpose");
							}
							else if (!strcmp(tagName, "cents")) {
								((SampleHolderForVoice*)holder)->cents = reader.readTagOrAttributeValueInt();
								reader.exitTag("cents");
							}
							else {
								goto justExitTag;
							}
						}
						else {
justExitTag:
							reader.exitTag(tagName);
						}
					}

					int32_t i = source->ranges.search(tempRange->topNote, GREATER_OR_EQUAL);
					Error error;

					// Ensure no duplicate topNote.
					if (i < source->ranges.getNumElements()) {
						MultisampleRange* existingRange = (MultisampleRange*)source->ranges.getElementAddress(i);
						if (existingRange->topNote == tempRange->topNote) {
							error = Error::FILE_CORRUPTED;
							goto gotError;
						}
					}

					error = source->ranges.insertAtIndex(i);
					if (error != Error::NONE) {
gotError:
						tempRange->~MultiRange();
						return error;
					}

					void* destinationRange = (MultisampleRange*)source->ranges.getElementAddress(i);
					memcpy(destinationRange, tempRange, source->ranges.elementSize);
					reader.match('}');          // exit value object
					reader.exitTag(NULL, true); // exit box.
				}
				else {
					reader.exitTag();
				}
			}

			reader.exitTag();
			reader.match(']');
		}
		else {
			reader.exitTag();
		}
	}

	return Error::NONE;
}
#pragma GCC diagnostic pop

void Sound::writeSourceToFile(Serializer& writer, int32_t s, char const* tagName) {

	Source* source = &sources[s];

	writer.writeOpeningTagBeginning(tagName);

	if (synthMode != SynthMode::FM) {
		writer.writeAttribute("type", oscTypeToString(source->oscType));
		if (source->oscType == OscType::BRIBERSAW) {
			writer.writeAttribute("bsDensity", source->bsDensity);
			if (source->bsWidth != 0) {
				writer.writeAttribute("bsWidth", source->bsWidth);
			}
			if (source->bsSub != 0) {
				writer.writeAttribute("bsSub", source->bsSub);
			}
			if (source->bsSubSquare) {
				writer.writeAttribute("bsSubSquare", 1);
			}
		}
		else if (source->oscType == OscType::CHIP) {
			// Only what's not the default
			if (source->chipModel != 0) {
				writer.writeAttribute("chipModel", source->chipModel);
			}
			if (source->chipMacro != 0) {
				writer.writeAttribute("chipMacro", source->chipMacro);
			}
			if (source->chipSpeed != deluge::dsp::Chip::kDefaultSpeed) {
				writer.writeAttribute("chipSpeed", source->chipSpeed);
			}
			if (source->chipVolSteps) {
				writer.writeAttribute("chipVolSteps", 1);
			}
		}
	}

	// If (multi)sample...
	if (source->oscType == OscType::SAMPLE
	    && synthMode != SynthMode::FM) { // Don't combine this with the above "if" - there's an "else" below
		writer.writeAttribute("loopMode", util::to_underlying(source->repeatMode));
		writer.writeAttribute("reversed", source->sampleControls.reversed);
		writer.writeAttribute("timeStretchEnable", source->sampleControls.pitchAndSpeedAreIndependent);
		writer.writeAttribute("timeStretchAmount", source->timeStretchAmount);
		if (!source->offsetWraps) {
			writer.writeAttribute("offsetWraps", (int32_t)0);
		}
		if (source->sampleControls.chopStretch) {
			writer.writeAttribute("chopStretch", 1);
		}
		// AUTOSLICE: only when on, so stock firmware and older songs never see it
		if (source->sliceCount >= 2) {
			writer.writeAttribute("sliceCount", (int32_t)source->sliceCount);
		}
		if (source->sampleControls.interpolationMode == InterpolationMode::LINEAR) {
			writer.writeAttribute("linearInterpolation", 1);
		}

		int32_t numRanges = source->ranges.getNumElements();

		if (numRanges > 1) {
			writer.writeOpeningTagEnd();
			writer.writeArrayStart("sampleRanges");
		}

		for (int32_t e = 0; e < numRanges; e++) {
			MultisampleRange* range = (MultisampleRange*)source->ranges.getElement(e);

			if (numRanges > 1) {
				writer.writeOpeningTagBeginning("sampleRange", true);

				if (e != numRanges - 1) {
					writer.writeAttribute("rangeTopNote", range->topNote);
				}
			}

			writer.writeAttribute("fileName", range->sampleHolder.audioFile
			                                      ? range->sampleHolder.audioFile->filePath.get()
			                                      : range->sampleHolder.filePath.get());
			if (range->sampleHolder.transpose) {
				writer.writeAttribute("transpose", range->sampleHolder.transpose);
			}
			if (range->sampleHolder.cents) {
				writer.writeAttribute("cents", range->sampleHolder.cents);
			}
			// AUTOSLICE: Custom 3 slice start moves, four bytes per slice (big-endian samples), only once one moved
			if (numRanges == 1 && source->sliceCount >= 2 && range->sampleHolder.hasSliceStartMoves()) {
				uint8_t bytes[4 * deluge::slices::kMaxSlices];
				for (int32_t i = 0; i < source->sliceCount; i++) {
					uint32_t move = static_cast<uint32_t>(range->sampleHolder.getSliceStartMove(i));
					for (int32_t b = 0; b < 4; b++) {
						bytes[4 * i + b] = (move >> (24 - 8 * b)) & 0xFF;
					}
				}
				writer.writeAttributeHexBytes("sliceStarts", bytes, 4 * source->sliceCount);
			}

			writer.writeOpeningTagEnd();

			writer.writeOpeningTagBeginning("zone");
			writer.writeAttribute("startSamplePos", range->sampleHolder.startPos);
			writer.writeAttribute("endSamplePos", range->sampleHolder.endPos);
			if (range->sampleHolder.loopStartPos) {
				writer.writeAttribute("startLoopPos", range->sampleHolder.loopStartPos);
			}
			if (range->sampleHolder.loopEndPos) {
				writer.writeAttribute("endLoopPos", range->sampleHolder.loopEndPos);
			}
			writer.closeTag();

			if (numRanges > 1) {
				writer.writeClosingTag("sampleRange", true, true);
			}
		}

		if (numRanges > 1) {
			writer.writeArrayEnding("sampleRanges");
		}
		else if (numRanges == 0) {
			writer.writeOpeningTagEnd();
		}

		writer.writeClosingTag(tagName);
	}

	// Otherwise, if we're *not* a (multi)sample, here's the other option, which includes (multi)wavetable
	else {
		writer.writeAttribute("transpose", source->transpose);
		writer.writeAttribute("cents", source->cents);
		if (s == 1 && oscillatorSync) {
			writer.writeAttribute("oscillatorSync", oscillatorSync);
		}
		writer.writeAttribute("retrigPhase", oscRetriggerPhase[s]);

		// Sub-option for (multi)wavetable
		if (source->oscType == OscType::WAVETABLE && synthMode != SynthMode::FM) {

			int32_t numRanges = source->ranges.getNumElements();

			if (numRanges > 1) {
				writer.writeOpeningTagEnd();
				writer.writeArrayStart("wavetableRanges");
			}

			for (int32_t e = 0; e < numRanges; e++) {
				MultisampleRange* range = (MultisampleRange*)source->ranges.getElement(e);

				if (numRanges > 1) {
					writer.writeOpeningTagBeginning("wavetableRange", true);

					if (e != numRanges - 1) {
						writer.writeAttribute("rangeTopNote", range->topNote);
					}
				}

				writer.writeAttribute("fileName", range->sampleHolder.audioFile
				                                      ? range->sampleHolder.audioFile->filePath.get()
				                                      : range->sampleHolder.filePath.get());

				if (numRanges > 1) {
					writer.closeTag(true);
				}
			}

			if (numRanges > 1) {
				writer.writeArrayEnding("wavetableRanges");
				writer.writeClosingTag(tagName);
			}
			else {
				goto justCloseTag;
			}
		}
		else if (source->oscType == OscType::DX7
		         && synthMode != SynthMode::FM) { // Don't combine this with the above "if" - there's an "else" below
			if (source->dxPatch) {
				DxPatch* patch = source->dxPatch;
				writer.writeAttributeHexBytes("dx7patch", patch->params, 156);

				if (patch->engineMode != 0) {
					writer.writeAttribute("dx7enginemode", patch->engineMode);
				}

				// real extension:
				if (patch->random_detune != 0) {
					writer.writeAttribute("dx7randomdetune", patch->random_detune);
				}
			}
			goto justCloseTag;
		}
		else if (source->oscType == OscType::DRUM_SYNTH && synthMode != SynthMode::FM) {
			auto& bytes = source->drumPatch().bytes();
			writer.writeAttributeHexBytes("drumSynth", const_cast<uint8_t*>(bytes.data()), bytes.size());
			goto justCloseTag;
		}
		else {
justCloseTag:
			writer.closeTag();
		}
	}
}

bool Sound::readParamTagFromFile(Deserializer& reader, char const* tagName, ParamManagerForTimeline* paramManager,
                                 int32_t readAutomationUpToPos) {

	ParamCollectionSummary* unpatchedParamsSummary = paramManager->getUnpatchedParamSetSummary();
	UnpatchedParamSet* unpatchedParams = (UnpatchedParamSet*)unpatchedParamsSummary->paramCollection;
	ParamCollectionSummary* patchedParamsSummary = paramManager->getPatchedParamSetSummary();
	PatchedParamSet* patchedParams = (PatchedParamSet*)patchedParamsSummary->paramCollection;

	if (!strcmp(tagName, "portamento")) {
		unpatchedParams->readParam(reader, unpatchedParamsSummary, params::UNPATCHED_PORTAMENTO, readAutomationUpToPos);
		reader.exitTag("portamento");
	}
	else if (!strcmp(tagName, "palm")) {
		unpatchedParams->readParam(reader, unpatchedParamsSummary, params::UNPATCHED_PALM, readAutomationUpToPos);
		reader.exitTag("palm");
	}
	else if (!strcmp(tagName, "compressorShape")) {
		unpatchedParams->readParam(reader, unpatchedParamsSummary, params::UNPATCHED_SIDECHAIN_SHAPE,
		                           readAutomationUpToPos);
		reader.exitTag("compressorShape");
	}

	else if (!strcmp(tagName, "noiseVolume")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_NOISE_VOLUME, readAutomationUpToPos);
		reader.exitTag("noiseVolume");
	}
	else if (!strcmp(tagName, "oscAVolume")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_VOLUME, readAutomationUpToPos);
		reader.exitTag("oscAVolume");
	}
	else if (!strcmp(tagName, "oscBVolume")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_VOLUME, readAutomationUpToPos);
		reader.exitTag("oscBVolume");
	}
	else if (!strcmp(tagName, "oscAPulseWidth")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_PHASE_WIDTH, readAutomationUpToPos);
		reader.exitTag("oscAPulseWidth");
	}
	else if (!strcmp(tagName, "oscBPulseWidth")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_PHASE_WIDTH, readAutomationUpToPos);
		reader.exitTag("oscBPulseWidth");
	}
	else if (!strcmp(tagName, "oscAWavetablePosition")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_WAVE_INDEX, readAutomationUpToPos);
		reader.exitTag();
	}
	else if (!strcmp(tagName, "oscBWavetablePosition")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_WAVE_INDEX, readAutomationUpToPos);
		reader.exitTag();
	}
	else if (!strcmp(tagName, "volume")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_VOLUME_POST_FX, readAutomationUpToPos);
		reader.exitTag("volume");
	}
	else if (!strcmp(tagName, "pan")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_PAN, readAutomationUpToPos);
		reader.exitTag("pan");
	}
	else if (!strcmp(tagName, "lpfFrequency")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LPF_FREQ, readAutomationUpToPos);
		reader.exitTag("lpfFrequency");
	}
	else if (!strcmp(tagName, "lpfResonance")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LPF_RESONANCE, readAutomationUpToPos);
		reader.exitTag("lpfResonance");
	}
	else if (!strcmp(tagName, "lpfMorph")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LPF_MORPH, readAutomationUpToPos);
		reader.exitTag("lpfMorph");
	}
	else if (!strcmp(tagName, "hpfFrequency")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_HPF_FREQ, readAutomationUpToPos);
		reader.exitTag("hpfFrequency");
	}
	else if (!strcmp(tagName, "hpfResonance")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_HPF_RESONANCE, readAutomationUpToPos);
		reader.exitTag("hpfResonance");
	}
	else if (!strcmp(tagName, "hpfMorph")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_HPF_MORPH, readAutomationUpToPos);
		reader.exitTag("hpfMorph");
	}
	else if (!strcmp(tagName, "waveFold")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_FOLD, readAutomationUpToPos);
		reader.exitTag("waveFold");
	}
	else if (!strcmp(tagName, "voiceFeedback")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_VOICE_FEEDBACK, readAutomationUpToPos);
		reader.exitTag("voiceFeedback");
	}
	else if (!strcmp(tagName, "oscAStartOffset")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_START_OFFSET, readAutomationUpToPos);
		reader.exitTag("oscAStartOffset");
	}
	else if (!strcmp(tagName, "oscBStartOffset")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_START_OFFSET, readAutomationUpToPos);
		reader.exitTag("oscBStartOffset");
	}

	else if (!strcmp(tagName, "envelope1")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_0_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
		}
		reader.exitTag("envelope1", true);
	}
	else if (!strcmp(tagName, "envelope2")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_1_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
		}
		reader.exitTag("envelope2", true);
	}
	else if (!strcmp(tagName, "envelope3")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_2_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
		}
		reader.exitTag("envelope3", true);
	}
	else if (!strcmp(tagName, "envelope4")) {
		reader.match('{');
		while (*(tagName = reader.readNextTagOrAttributeName())) {
			if (!strcmp(tagName, "attack")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_ATTACK,
				                         readAutomationUpToPos);
				reader.exitTag("attack");
			}
			else if (!strcmp(tagName, "decay")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_DECAY,
				                         readAutomationUpToPos);
				reader.exitTag("decay");
			}
			else if (!strcmp(tagName, "sustain")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_SUSTAIN,
				                         readAutomationUpToPos);
				reader.exitTag("sustain");
			}
			else if (!strcmp(tagName, "release")) {
				patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_ENV_3_RELEASE,
				                         readAutomationUpToPos);
				reader.exitTag("release");
			}
		}
		reader.exitTag("envelope4", true);
	}
	else if (!strcmp(tagName, "lfo1Rate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_LFO_FREQ_1, readAutomationUpToPos);
		reader.exitTag("lfo1Rate");
	}
	else if (!strcmp(tagName, "lfo2Rate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LFO_LOCAL_FREQ_1, readAutomationUpToPos);
		reader.exitTag("lfo2Rate");
	}
	else if (!strcmp(tagName, "lfo3Rate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_LFO_FREQ_2, readAutomationUpToPos);
		reader.exitTag("lfo3Rate");
	}
	else if (!strcmp(tagName, "lfo4Rate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_LFO_LOCAL_FREQ_2, readAutomationUpToPos);
		reader.exitTag("lfo4Rate");
	}
	else if (!strcmp(tagName, "modulator1Amount")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_0_VOLUME, readAutomationUpToPos);
		reader.exitTag("modulator1Amount");
	}
	else if (!strcmp(tagName, "modulator2Amount")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_1_VOLUME, readAutomationUpToPos);
		reader.exitTag("modulator2Amount");
	}
	else if (!strcmp(tagName, "modulator1Feedback")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_0_FEEDBACK,
		                         readAutomationUpToPos);
		reader.exitTag("modulator1Feedback");
	}
	else if (!strcmp(tagName, "modulator2Feedback")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_1_FEEDBACK,
		                         readAutomationUpToPos);
		reader.exitTag("modulator2Feedback");
	}
	else if (!strcmp(tagName, "carrier1Feedback")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_CARRIER_0_FEEDBACK, readAutomationUpToPos);
		reader.exitTag("carrier1Feedback");
	}
	else if (!strcmp(tagName, "carrier2Feedback")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_CARRIER_1_FEEDBACK, readAutomationUpToPos);
		reader.exitTag("carrier2Feedback");
	}
	else if (!strcmp(tagName, "pitchAdjust")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_PITCH_ADJUST, readAutomationUpToPos);
		reader.exitTag("pitchAdjust");
	}
	else if (!strcmp(tagName, "oscAPitchAdjust")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_A_PITCH_ADJUST, readAutomationUpToPos);
		reader.exitTag("oscAPitchAdjust");
	}
	else if (!strcmp(tagName, "oscBPitchAdjust")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_OSC_B_PITCH_ADJUST, readAutomationUpToPos);
		reader.exitTag("oscBPitchAdjust");
	}
	else if (!strcmp(tagName, "mod1PitchAdjust")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_0_PITCH_ADJUST,
		                         readAutomationUpToPos);
		reader.exitTag("mod1PitchAdjust");
	}
	else if (!strcmp(tagName, "mod2PitchAdjust")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::LOCAL_MODULATOR_1_PITCH_ADJUST,
		                         readAutomationUpToPos);
		reader.exitTag("mod2PitchAdjust");
	}
	else if (!strcmp(tagName, "modFXRate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_MOD_FX_RATE, readAutomationUpToPos);
		reader.exitTag("modFXRate");
	}
	else if (!strcmp(tagName, "modFXDepth")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_MOD_FX_DEPTH, readAutomationUpToPos);
		reader.exitTag("modFXDepth");
	}
	else if (!strcmp(tagName, "delayRate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_DELAY_RATE, readAutomationUpToPos);
		reader.exitTag("delayRate");
	}
	else if (!strcmp(tagName, "delayFeedback")) {
		// The delay amount; older firmware called it feedback
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_DELAY_FEEDBACK, readAutomationUpToPos);
		setDelayFeedbackFromOldAmount(paramManager, patchedParams->getValue(params::GLOBAL_DELAY_FEEDBACK));
		reader.exitTag("delayFeedback");
	}
	else if (!strcmp(tagName, "delayRegen")) {
		unpatchedParams->readParam(reader, unpatchedParamsSummary, params::UNPATCHED_DELAY_FEEDBACK,
		                           readAutomationUpToPos);
		reader.exitTag("delayRegen");
	}
	else if (!strcmp(tagName, "delayTone")) {
		unpatchedParams->readParam(reader, unpatchedParamsSummary, params::UNPATCHED_DELAY_TONE, readAutomationUpToPos);
		reader.exitTag("delayTone");
	}
	else if (!strcmp(tagName, "reverbAmount")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_REVERB_AMOUNT, readAutomationUpToPos);
		reader.exitTag("reverbAmount");
	}
	else if (!strcmp(tagName, "arpeggiatorRate")) {
		patchedParams->readParam(reader, patchedParamsSummary, params::GLOBAL_ARP_RATE, readAutomationUpToPos);
		reader.exitTag("arpeggiatorRate");
	}
	else if (!strcmp(tagName, "patchCables")) {
		paramManager->getPatchCableSet()->readPatchCablesFromFile(reader, readAutomationUpToPos);
		reader.exitTag("patchCables");
	}
	else if (ModControllableAudio::readParamTagFromFile(reader, tagName, paramManager, readAutomationUpToPos)) {}

	else {
		return false;
	}

	return true;
}

void Sound::writeParamsToFile(Serializer& writer, ParamManager* paramManager, bool writeAutomation) {

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();
	UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();

	unpatchedParams->writeParamAsAttribute(writer, "portamento", params::UNPATCHED_PORTAMENTO, writeAutomation);
	unpatchedParams->writeParamAsAttribute(writer, "compressorShape", params::UNPATCHED_SIDECHAIN_SHAPE,
	                                       writeAutomation);
	// Only when moved or automated, so files stay as they were for everyone not using it
	// (asked of the value that will be written: a snapshot or scene can be holding it open over a track's own setting)
	if (AutoParam& palm = unpatchedParams->params[params::UNPATCHED_PALM];
	    palm.isAutomated()
	    || !deluge::dsp::PalmDamper::isOpen(deluge::affect_all::affectAll.valueForFile(
	        &palm, deluge::scenes::scenes.valueForFile(&palm, palm.getCurrentValue())))) {
		unpatchedParams->writeParamAsAttribute(writer, "palm", params::UNPATCHED_PALM, writeAutomation);
	}

	patchedParams->writeParamAsAttribute(writer, "oscAVolume", params::LOCAL_OSC_A_VOLUME, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "oscAPulseWidth", params::LOCAL_OSC_A_PHASE_WIDTH, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "oscAWavetablePosition", params::LOCAL_OSC_A_WAVE_INDEX,
	                                     writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "oscBVolume", params::LOCAL_OSC_B_VOLUME, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "oscBPulseWidth", params::LOCAL_OSC_B_PHASE_WIDTH, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "oscBWavetablePosition", params::LOCAL_OSC_B_WAVE_INDEX,
	                                     writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "noiseVolume", params::LOCAL_NOISE_VOLUME, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "volume", params::GLOBAL_VOLUME_POST_FX, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "pan", params::LOCAL_PAN, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "lpfFrequency", params::LOCAL_LPF_FREQ, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "lpfResonance", params::LOCAL_LPF_RESONANCE, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "hpfFrequency", params::LOCAL_HPF_FREQ, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "hpfResonance", params::LOCAL_HPF_RESONANCE, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "lfo1Rate", params::GLOBAL_LFO_FREQ_1, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "lfo2Rate", params::LOCAL_LFO_LOCAL_FREQ_1, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "lfo3Rate", params::GLOBAL_LFO_FREQ_2, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "lfo4Rate", params::LOCAL_LFO_LOCAL_FREQ_2, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "modulator1Amount", params::LOCAL_MODULATOR_0_VOLUME, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "modulator1Feedback", params::LOCAL_MODULATOR_0_FEEDBACK,
	                                     writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "modulator2Amount", params::LOCAL_MODULATOR_1_VOLUME, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "modulator2Feedback", params::LOCAL_MODULATOR_1_FEEDBACK,
	                                     writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "carrier1Feedback", params::LOCAL_CARRIER_0_FEEDBACK, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "carrier2Feedback", params::LOCAL_CARRIER_1_FEEDBACK, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "pitchAdjust", params::LOCAL_PITCH_ADJUST, writeAutomation, true);
	patchedParams->writeParamAsAttribute(writer, "oscAPitchAdjust", params::LOCAL_OSC_A_PITCH_ADJUST, writeAutomation,
	                                     true);
	patchedParams->writeParamAsAttribute(writer, "oscBPitchAdjust", params::LOCAL_OSC_B_PITCH_ADJUST, writeAutomation,
	                                     true);
	patchedParams->writeParamAsAttribute(writer, "mod1PitchAdjust", params::LOCAL_MODULATOR_0_PITCH_ADJUST,
	                                     writeAutomation, true);
	patchedParams->writeParamAsAttribute(writer, "mod2PitchAdjust", params::LOCAL_MODULATOR_1_PITCH_ADJUST,
	                                     writeAutomation, true);

	patchedParams->writeParamAsAttribute(writer, "modFXRate", params::GLOBAL_MOD_FX_RATE, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "modFXDepth", params::GLOBAL_MOD_FX_DEPTH, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "delayRate", params::GLOBAL_DELAY_RATE, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "delayFeedback", params::GLOBAL_DELAY_FEEDBACK, writeAutomation);
	// Must come after delayFeedback (the amount), which sets it when loading older files
	paramManager->getUnpatchedParamSet()->writeParamAsAttribute(writer, "delayRegen", params::UNPATCHED_DELAY_FEEDBACK,
	                                                            writeAutomation);
	paramManager->getUnpatchedParamSet()->writeParamAsAttribute(writer, "delayTone", params::UNPATCHED_DELAY_TONE,
	                                                            writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "reverbAmount", params::GLOBAL_REVERB_AMOUNT, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "arpeggiatorRate", params::GLOBAL_ARP_RATE, writeAutomation);

	ModControllableAudio::writeParamAttributesToFile(writer, paramManager, writeAutomation);

	// Community Firmware parameters (always write them after the official ones, just before closing the parent tag)

	patchedParams->writeParamAsAttribute(writer, "lpfMorph", params::LOCAL_LPF_MORPH, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "hpfMorph", params::LOCAL_HPF_MORPH, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "waveFold", params::LOCAL_FOLD, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "voiceFeedback", params::LOCAL_VOICE_FEEDBACK, writeAutomation);

	patchedParams->writeParamAsAttribute(writer, "oscAStartOffset", params::LOCAL_OSC_A_START_OFFSET, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "oscBStartOffset", params::LOCAL_OSC_B_START_OFFSET, writeAutomation);

	writer.writeOpeningTagEnd();

	// Envelopes
	writer.writeOpeningTagBeginning("envelope1");
	patchedParams->writeParamAsAttribute(writer, "attack", params::LOCAL_ENV_0_ATTACK, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "decay", params::LOCAL_ENV_0_DECAY, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "sustain", params::LOCAL_ENV_0_SUSTAIN, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "release", params::LOCAL_ENV_0_RELEASE, writeAutomation);
	writer.closeTag();

	writer.writeOpeningTagBeginning("envelope2");
	patchedParams->writeParamAsAttribute(writer, "attack", params::LOCAL_ENV_1_ATTACK, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "decay", params::LOCAL_ENV_1_DECAY, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "sustain", params::LOCAL_ENV_1_SUSTAIN, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "release", params::LOCAL_ENV_1_RELEASE, writeAutomation);
	writer.closeTag();

	writer.writeOpeningTagBeginning("envelope3");
	patchedParams->writeParamAsAttribute(writer, "attack", params::LOCAL_ENV_2_ATTACK, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "decay", params::LOCAL_ENV_2_DECAY, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "sustain", params::LOCAL_ENV_2_SUSTAIN, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "release", params::LOCAL_ENV_2_RELEASE, writeAutomation);
	writer.closeTag();

	writer.writeOpeningTagBeginning("envelope4");
	patchedParams->writeParamAsAttribute(writer, "attack", params::LOCAL_ENV_3_ATTACK, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "decay", params::LOCAL_ENV_3_DECAY, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "sustain", params::LOCAL_ENV_3_SUSTAIN, writeAutomation);
	patchedParams->writeParamAsAttribute(writer, "release", params::LOCAL_ENV_3_RELEASE, writeAutomation);
	writer.closeTag();

	paramManager->getPatchCableSet()->writePatchCablesToFile(writer, writeAutomation);

	ModControllableAudio::writeParamTagsToFile(writer, paramManager, writeAutomation);
}

void Sound::writeToFile(Serializer& writer, bool savingSong, ParamManager* paramManager,
                        ArpeggiatorSettings* arpSettings, const char* pathAttribute) {

	writer.writeAttribute("polyphonic", polyphonyModeToString(polyphonic));
	writer.writeAttribute("voicePriority", util::to_underlying(voicePriority));

	// Send level
	if (sideChainSendLevel != 0) {
		writer.writeAttribute("sideChainSend", sideChainSendLevel);
	}

	writer.writeAttribute("mode", (char*)synthModeToString(synthMode));
	// Always written, so a file says which filter it was made on
	if (synthMode == SynthMode::TB303) {
		writer.writeAttribute("tb303Filter", (int32_t)tb303FilterMode);
		writer.writeAttribute("tb303Clipper", (int32_t)tb303Muffler);
		writer.writeAttribute("tb303Sweep", (int32_t)tb303Sweep);
		writer.writeAttribute("tb303AccentSweep", tb303AccentSweep ? 1 : 0);
		writer.writeAttribute("tb303HiReso", tb303HiReso ? 1 : 0);
		writer.writeAttribute("tb303Shik", tb303FishRange ? 1 : 0);
		writer.writeAttribute("tb303Oversample", tb303Oversampling);
		// Only on a V2, so every 303 saves as before. Firmware without V2 plays its file as a 303.
		if (tb303V2) {
			writer.writeAttribute("tb303V2", 1);
		}
	}

	if (transpose != 0) {
		writer.writeAttribute("transpose", transpose);
	}
	if (cents != 0) {
		writer.writeAttribute("cents", cents);
	}

	ModControllableAudio::writeAttributesToFile(writer);

	// Community Firmware parameters (always write them after the official ones)
	if (pathAttribute) {
		writer.writeAttribute("path", pathAttribute);
	}
	writer.writeAttribute("maxVoices", maxVoiceCount);

	writer.writeOpeningTagEnd();

	writeSourceToFile(writer, 0, "osc1");
	writeSourceToFile(writer, 1, "osc2");

	// LFOs
	writer.writeOpeningTagBeginning("lfo1");
	writer.writeAttribute("type", lfoTypeToString(lfoConfig[LFO1_ID].waveType), false);
	writer.writeAbsoluteSyncLevelToFile(currentSong, "syncLevel", lfoConfig[LFO1_ID].syncLevel, false);
	// Community Firmware parameters (always write them after the official ones, just before closing the parent tag)
	writer.writeSyncTypeToFile(currentSong, "syncType", lfoConfig[LFO1_ID].syncType, false);
	writer.closeTag();

	writer.writeOpeningTagBeginning("lfo2");
	writer.writeAttribute("type", lfoTypeToString(lfoConfig[LFO2_ID].waveType), false);
	// Community Firmware parameters
	writer.writeAbsoluteSyncLevelToFile(currentSong, "syncLevel", lfoConfig[LFO2_ID].syncLevel, false);
	writer.writeSyncTypeToFile(currentSong, "syncType", lfoConfig[LFO2_ID].syncType, false);
	writer.closeTag();

	writer.writeOpeningTagBeginning("lfo3");
	writer.writeAttribute("type", lfoTypeToString(lfoConfig[LFO3_ID].waveType), false);
	writer.writeAbsoluteSyncLevelToFile(currentSong, "syncLevel", lfoConfig[LFO3_ID].syncLevel, false);
	// Community Firmware parameters (always write them after the official ones, just before closing the parent tag)
	writer.writeSyncTypeToFile(currentSong, "syncType", lfoConfig[LFO3_ID].syncType, false);
	writer.closeTag();

	writer.writeOpeningTagBeginning("lfo4");
	writer.writeAttribute("type", lfoTypeToString(lfoConfig[LFO4_ID].waveType), false);
	// Community Firmware parameters
	writer.writeAbsoluteSyncLevelToFile(currentSong, "syncLevel", lfoConfig[LFO4_ID].syncLevel, false);
	writer.writeSyncTypeToFile(currentSong, "syncType", lfoConfig[LFO4_ID].syncType, false);
	writer.closeTag();

	if (synthMode == SynthMode::FM) {

		writer.writeOpeningTagBeginning("modulator1");
		writer.writeAttribute("transpose", modulatorTranspose[0]);
		writer.writeAttribute("cents", modulatorCents[0]);
		writer.writeAttribute("retrigPhase", modulatorRetriggerPhase[0]);
		writer.closeTag();

		writer.writeOpeningTagBeginning("modulator2");
		writer.writeAttribute("transpose", modulatorTranspose[1]);
		writer.writeAttribute("cents", modulatorCents[1]);
		writer.writeAttribute("retrigPhase", modulatorRetriggerPhase[1]);
		writer.writeAttribute("toModulator1", modulator1ToModulator0);
		writer.closeTag();
	}

	writer.writeOpeningTagBeginning("unison");
	writer.writeAttribute("num", numUnison, false);
	writer.writeAttribute("detune", unisonDetune, false);
	// Community Firmware parameters (always write them after the official ones, just before closing the parent tag)
	writer.writeAttribute("spread", unisonStereoSpread, false);
	writer.closeTag();

	// PALM's switch, only written when it's on
	if (palmOn) {
		writer.writeTag("palmOn", 1);
	}

	// Bribes VOICE > SPREAD, only written when it's been touched
	if (voiceStereoSpread != 0 || voiceSpreadMode != VoiceSpreadMode::ALTERNATE) {
		writer.writeOpeningTagBeginning("voiceSpread");
		writer.writeAttribute("amount", voiceStereoSpread, false);
		writer.writeAttribute("mode", util::to_underlying(voiceSpreadMode), false);
		writer.closeTag();
	}

	if (paramManager) {
		writer.writeOpeningTagBeginning("defaultParams", true);
		Sound::writeParamsToFile(writer, paramManager, false);
		writer.writeClosingTag("defaultParams", true, true);
	}

	if (arpSettings != nullptr) {
		writer.writeOpeningTagBeginning("arpeggiator");
		arpSettings->writeCommonParamsToFile(writer, currentSong);
		writer.closeTag();
	}

	// Mod knobs
	writer.writeArrayStart("modKnobs");
	for (int32_t k = 0; k < kNumModButtons; k++) {
		for (int32_t w = 0; w < kNumPhysicalModKnobs; w++) {
			ModKnob* knob = &modKnobs[k][w];
			writer.writeOpeningTagBeginning("modKnob", true);
			writer.writeAttribute(
			    "controlsParam",
			    params::paramNameForFile(params::Kind::UNPATCHED_SOUND, knob->paramDescriptor.getJustTheParam()),
			    false);
			if (!knob->paramDescriptor.isJustAParam()) {
				writer.writeAttribute("patchAmountFromSource",
				                      sourceToString(knob->paramDescriptor.getTopLevelSource()), false);

				if (knob->paramDescriptor.hasSecondSource()) {
					writer.writeAttribute("patchAmountFromSecondSource",
					                      sourceToString(knob->paramDescriptor.getSecondSourceFromTop()));
				}
			}
			writer.closeTag(true);
		}
	}
	writer.writeArrayEnding("modKnobs");

	// Output MIDI note for Drums
	writer.writeOpeningTagBeginning("midiOutput");
	writer.writeAttribute("channel", outputMidiChannel);
	writer.writeAttribute("noteForDrum", outputMidiNoteForDrum);
	writer.closeTag();

	ModControllableAudio::writeTagsToFile(writer);
}

int16_t Sound::getMaxOscTranspose(InstrumentClip* clip) {

	int32_t maxRawOscTranspose = -32768;
	for (int32_t s = 0; s < kNumSources; s++) {
		if (getSynthMode() == SynthMode::FM || sources[s].oscType != OscType::SAMPLE) {
			maxRawOscTranspose = std::max<int32_t>(maxRawOscTranspose, sources[s].transpose);
		}
	}

	if (getSynthMode() == SynthMode::FM) {
		maxRawOscTranspose = std::max(maxRawOscTranspose, (int32_t)modulatorTranspose[0]);
		maxRawOscTranspose = std::max(maxRawOscTranspose, (int32_t)modulatorTranspose[1]);
	}

	if (maxRawOscTranspose == -32768) {
		maxRawOscTranspose = 0;
	}

	ArpeggiatorSettings* arpSettings = getArpSettings(clip);

	if (arpSettings != nullptr && arpSettings->mode != ArpMode::OFF) {
		maxRawOscTranspose += (arpSettings->numOctaves - 1) * 12;
	}

	return maxRawOscTranspose + transpose;
}

int16_t Sound::getMinOscTranspose() {

	int32_t minRawOscTranspose = 32767;
	for (int32_t s = 0; s < kNumSources; s++) {
		if (getSynthMode() == SynthMode::FM || sources[s].oscType != OscType::SAMPLE) {
			minRawOscTranspose = std::min<int32_t>(minRawOscTranspose, sources[s].transpose);
		}
	}

	if (getSynthMode() == SynthMode::FM) {
		minRawOscTranspose = std::min(minRawOscTranspose, (int32_t)modulatorTranspose[0]);
		minRawOscTranspose = std::min(minRawOscTranspose, (int32_t)modulatorTranspose[1]);
	}

	if (minRawOscTranspose == 32767) {
		minRawOscTranspose = 0;
	}

	return minRawOscTranspose + transpose;
}

// Returns true if more loading needed later
Error Sound::loadAllAudioFiles(bool mayActuallyReadFiles) {

	for (int32_t s = 0; s < kNumSources; s++) {
		if (sources[s].oscType == OscType::SAMPLE || sources[s].oscType == OscType::WAVETABLE) {
			Error error = sources[s].loadAllSamples(mayActuallyReadFiles);
			if (error != Error::NONE) {
				return error;
			}
		}
	}

	return Error::NONE;
}

bool Sound::envelopeHasSustainCurrently(int32_t e, ParamManagerForTimeline* paramManager) {

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();

	// These params are fetched "pre-LPF"
	return (patchedParams->getValue(params::LOCAL_ENV_0_SUSTAIN + e) != -2147483648
	        || patchedParams->getValue(params::LOCAL_ENV_0_DECAY + e)
	               > patchedParams->getValue(params::LOCAL_ENV_0_RELEASE + e));
}

bool Sound::envelopeHasSustainEver(int32_t e, ParamManagerForTimeline* paramManager) {

	PatchedParamSet* patchedParams = paramManager->getPatchedParamSet();

	return (patchedParams->params[params::LOCAL_ENV_0_SUSTAIN + e].containsSomething(-2147483648)
	        || patchedParams->params[params::LOCAL_ENV_0_DECAY + e].isAutomated()
	        || patchedParams->params[params::LOCAL_ENV_0_RELEASE + e].isAutomated()
	        || patchedParams->getValue(params::LOCAL_ENV_0_DECAY + e)
	               > patchedParams->getValue(params::LOCAL_ENV_0_RELEASE + e));
}

void Sound::modButtonAction(uint8_t whichModButton, bool on, ParamManagerForTimeline* paramManager) {
	endStutter(paramManager);

	int32_t modKnobMode = *getModKnobMode();

	ModKnob* ourModKnobTop = &modKnobs[modKnobMode][1];
	ModKnob* ourModKnobBottom = &modKnobs[modKnobMode][0];

	// mod button popup logic
	// if top knob == LPF Freq && bottom knob == LPF Reso
	// if top knob == HPF Freq && bottom knob == HPF Reso
	// if top knob == Treble && bottom knob == Bass
	// --> displayFilterSettings(on, currentFilterType);

	// if top knob == Delay Rate && bottom knob == Delay Amount
	// --> displayDelaySettings(on);

	// if top knob == Sidechain && bottom knob == Reverb Amount
	// --> displaySidechainAndReverbSettings(on);

	// else --> display param name

	if (ourModKnobTop->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_LPF_FREQ)
	    && ourModKnobBottom->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_LPF_RESONANCE)) {
		displayFilterSettings(on, FilterType::LPF);
	}
	else if (ourModKnobTop->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_HPF_FREQ)
	         && ourModKnobBottom->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_HPF_RESONANCE)) {
		displayFilterSettings(on, FilterType::HPF);
	}
	else if (ourModKnobTop->paramDescriptor.isSetToParamWithNoSource(params::UNPATCHED_START + params::UNPATCHED_TREBLE)
	         && ourModKnobBottom->paramDescriptor.isSetToParamWithNoSource(params::UNPATCHED_START
	                                                                       + params::UNPATCHED_BASS)) {
		displayFilterSettings(on, FilterType::EQ);
	}
	else if (ourModKnobTop->paramDescriptor.isSetToParamWithNoSource(params::GLOBAL_DELAY_RATE)
	         && ourModKnobBottom->paramDescriptor.isSetToParamWithNoSource(params::GLOBAL_DELAY_FEEDBACK)) {
		displayDelaySettings(on);
	}
	else if ((ourModKnobTop->paramDescriptor.hasJustOneSource()
	          && ourModKnobTop->paramDescriptor.getTopLevelSource() == PatchSource::SIDECHAIN)
	         && ourModKnobBottom->paramDescriptor.isSetToParamWithNoSource(params::GLOBAL_REVERB_AMOUNT)) {
		displaySidechainAndReverbSettings(on);
	}
	else {
		displayOtherModKnobSettings(whichModButton, on);
	}
}

ModelStackWithAutoParam* Sound::getParamFromModEncoder(int32_t whichModEncoder,
                                                       ModelStackWithThreeMainThings* modelStack, bool allowCreation) {

	// If setting up a macro by holding its encoder down, the knobs will represent macro control-amounts rather than
	// actual "params", so there's no "param".
	if (isUIModeActive(UI_MODE_MACRO_SETTING_UP)) {
		return modelStack->addParam(nullptr, nullptr, 0, nullptr); // "none"
	}

	// SHIFT + the delay amount knob sets the delay feedback, SHIFT + the delay rate knob the delay tone
	if (Buttons::isShiftButtonPressed()) {
		ParamDescriptor& knobParam = modKnobs[*getModKnobMode()][whichModEncoder].paramDescriptor;
		int32_t shiftParam =
		    knobParam.isSetToParamWithNoSource(params::GLOBAL_DELAY_FEEDBACK) ? params::UNPATCHED_DELAY_FEEDBACK
		    : knobParam.isSetToParamWithNoSource(params::GLOBAL_DELAY_RATE)   ? params::UNPATCHED_DELAY_TONE
		                                                                      : -1;
		if (shiftParam >= 0) {
			ParamCollectionSummary* summary = modelStack->paramManager->getUnpatchedParamSetSummary();
			ModelStackWithParamId* newModelStack =
			    modelStack->addParamCollectionAndId(summary->paramCollection, summary, shiftParam);
			return newModelStack->paramCollection->getAutoParamFromId(newModelStack, allowCreation);
		}
	}

	return getParamFromModEncoderDeeper(whichModEncoder, modelStack, allowCreation);
}

ModelStackWithAutoParam* Sound::getParamFromModEncoderDeeper(int32_t whichModEncoder,
                                                             ModelStackWithThreeMainThings* modelStack,
                                                             bool allowCreation) {

	int32_t paramId;
	ParamCollectionSummary* summary;

	ParamManagerForTimeline* paramManager = (ParamManagerForTimeline*)modelStack->paramManager;

	int32_t modKnobMode = *getModKnobMode();
	ModKnob* knob = &modKnobs[modKnobMode][whichModEncoder];

	if (knob->paramDescriptor.isJustAParam()) {
		int32_t p = knob->paramDescriptor.getJustTheParam();

		// Unpatched param
		if (p >= params::UNPATCHED_START) {
			paramId = p - params::UNPATCHED_START;
			summary = paramManager->getUnpatchedParamSetSummary();
		}

		// Patched param
		else {
			paramId = p;
			summary = paramManager->getPatchedParamSetSummary();
		}
	}

	// Patch cable
	else {
		paramId = knob->paramDescriptor.data;
		summary = paramManager->getPatchCableSetSummary();
	}

	ModelStackWithParamId* newModelStack1 =
	    modelStack->addParamCollectionAndId(summary->paramCollection, summary, paramId);
	return newModelStack1->paramCollection->getAutoParamFromId(newModelStack1, allowCreation);
}

bool Sound::isChopSelected() const {
	return sources[0].isChopStretch() || sources[1].isChopStretch();
}

bool Sound::modEncoderButtonAction(uint8_t whichModEncoder, bool on, ModelStackWithThreeMainThings* modelStack) {

	int32_t modKnobMode = *getModKnobMode();

	ModKnob* ourModKnob = &modKnobs[modKnobMode][whichModEncoder];

	if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::UNPATCHED_START
	                                                         + params::UNPATCHED_STUTTER_RATE)) {
		if (on) {
			beginStutter((ParamManagerForTimeline*)modelStack->paramManager);
		}
		else {
			endStutter((ParamManagerForTimeline*)modelStack->paramManager);
		}
		reassessRenderSkippingStatus(modelStack->addSoundFlags());

		return false;
	}

	// Switch delay pingpong
	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::GLOBAL_DELAY_RATE)) {
		if (on) {
			if (runtimeFeatureSettings.get(RuntimeFeatureSettingType::AltGoldenKnobDelayParams)
			    == RuntimeFeatureStateToggle::On) {
				switchDelaySyncType();

				// if mod button is pressed, update mod button pop up
				if (Buttons::isButtonPressed(
				        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
					displayDelaySettings(on);
				}
				else {
					display->displayPopup(getDelaySyncTypeDisplayName());
				}
			}
			else {
				switchDelayPingPong();

				// if mod button is pressed, update mod button pop up
				if (Buttons::isButtonPressed(
				        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
					displayDelaySettings(on);
				}
				else {
					display->displayPopup(getDelayPingPongStatusDisplayName());
				}
			}
			return true;
		}
		else {
			return false;
		}
	}

	// Switch delay analog sim
	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::GLOBAL_DELAY_FEEDBACK)) {
		if (on) {
			if (runtimeFeatureSettings.get(RuntimeFeatureSettingType::AltGoldenKnobDelayParams)
			    == RuntimeFeatureStateToggle::On) {
				switchDelaySyncLevel();

				// if mod button is pressed, update mod button pop up
				if (Buttons::isButtonPressed(
				        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
					displayDelaySettings(on);
				}
				else {
					char displayName[30];
					getDelaySyncLevelDisplayName(displayName);
					display->displayPopup(displayName);
				}
			}
			else {
				switchDelayAnalog();

				// if mod button is pressed, update mod button pop up
				if (Buttons::isButtonPressed(
				        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
					displayDelaySettings(on);
				}
				else {
					display->displayPopup(getDelayTypeDisplayName());
				}
			}
			return true;
		}
		else {
			return false;
		}
	}

	// Switch LPF mode
	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_LPF_RESONANCE)) {
		if (on) {
			switchLPFMode();
			FilterType currentFilterType = FilterType::LPF;

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displayFilterSettings(on, currentFilterType);
			}
			else {
				display->displayPopup(getFilterModeDisplayName(currentFilterType));
			}
			return true;
		}
		else {
			return false;
		}
	}
	// Switch HPF mode
	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_HPF_RESONANCE)) {
		if (on) {
			switchHPFMode();
			FilterType currentFilterType = FilterType::HPF;

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displayFilterSettings(on, currentFilterType);
			}
			else {
				display->displayPopup(getFilterModeDisplayName(currentFilterType));
			}
			return true;
		}
		else {
			return false;
		}
	}
	// Cycle through reverb presets
	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::GLOBAL_REVERB_AMOUNT)) {
		if (on) {
			view.cycleThroughReverbPresets();

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displaySidechainAndReverbSettings(on);
			}
			else {
				display->displayPopup(view.getReverbPresetDisplayName(view.getCurrentReverbPreset()));
			}
		}
		return false;
	}

	// Switch sidechain sync level
	else if (ourModKnob->paramDescriptor.hasJustOneSource()
	         && ourModKnob->paramDescriptor.getTopLevelSource() == PatchSource::SIDECHAIN) {
		if (on) {
			int32_t insideWorldTickMagnitude;
			if (currentSong) { // Bit of a hack just referring to currentSong in here...
				insideWorldTickMagnitude =
				    (currentSong->insideWorldTickMagnitude + currentSong->insideWorldTickMagnitudeOffsetFromBPM);
			}
			else {
				insideWorldTickMagnitude = FlashStorage::defaultMagnitude;
			}

			if (sidechain.syncLevel == (SyncLevel)(7 - insideWorldTickMagnitude)) {
				sidechain.syncLevel = (SyncLevel)(9 - insideWorldTickMagnitude);
			}
			else {
				sidechain.syncLevel = (SyncLevel)(7 - insideWorldTickMagnitude);
			}

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displaySidechainAndReverbSettings(on);
			}
			else {
				display->displayPopup(getSidechainDisplayName());
			}
			return true;
		}
		else {
			return false;
		}
	}

	// Switching between LPF, HPF and EQ
	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_LPF_FREQ)) {
		if (on && synthMode != SynthMode::FM) {
			ourModKnob->paramDescriptor.setToHaveParamOnly(params::LOCAL_HPF_FREQ);
			// Switch resonance too
			if (modKnobs[modKnobMode][1 - whichModEncoder].paramDescriptor.isSetToParamWithNoSource(
			        params::LOCAL_LPF_RESONANCE)) {
				modKnobs[modKnobMode][1 - whichModEncoder].paramDescriptor.setToHaveParamOnly(
				    params::LOCAL_HPF_RESONANCE);
			}
			FilterType currentFilterType = FilterType::HPF;

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displayFilterSettings(on, currentFilterType);
			}
			else {
				display->displayPopup(getFilterTypeDisplayName(currentFilterType));
			}
		}
		return false;
	}

	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::LOCAL_HPF_FREQ)) {
		if (on && synthMode != SynthMode::FM) {
			ourModKnob->paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START + params::UNPATCHED_TREBLE);
			// Switch resonance too
			if (modKnobs[modKnobMode][1 - whichModEncoder].paramDescriptor.isSetToParamWithNoSource(
			        params::LOCAL_HPF_RESONANCE)) {
				modKnobs[modKnobMode][1 - whichModEncoder].paramDescriptor.setToHaveParamOnly(params::UNPATCHED_START
				                                                                              + params::UNPATCHED_BASS);
			}
			FilterType currentFilterType = FilterType::EQ;

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displayFilterSettings(on, currentFilterType);
			}
			else {
				display->displayPopup(getFilterTypeDisplayName(currentFilterType));
			}
		}
		return false;
	}

	else if (ourModKnob->paramDescriptor.isSetToParamWithNoSource(params::UNPATCHED_START + params::UNPATCHED_TREBLE)) {
		if (on && synthMode != SynthMode::FM) {
			ourModKnob->paramDescriptor.setToHaveParamOnly(params::LOCAL_LPF_FREQ);
			// Switch resonance too
			if (modKnobs[modKnobMode][1 - whichModEncoder].paramDescriptor.isSetToParamWithNoSource(
			        params::UNPATCHED_START + params::UNPATCHED_BASS)) {
				modKnobs[modKnobMode][1 - whichModEncoder].paramDescriptor.setToHaveParamOnly(
				    params::LOCAL_LPF_RESONANCE);
			}
			FilterType currentFilterType = FilterType::LPF;

			// if mod button is pressed, update mod button pop up
			if (Buttons::isButtonPressed(
			        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
				displayFilterSettings(on, currentFilterType);
			}
			else {
				display->displayPopup(getFilterTypeDisplayName(currentFilterType));
			}
		}
		return false;
	}

	return false;
}

// modelStack may be NULL
void Sound::fastReleaseAllVoices(ModelStackWithSoundFlags* modelStack) {
	for (auto it = voices_.begin(); it != voices_.end();) {
		const ActiveVoice& voice = *it;
		bool stillGoing = voice->doFastRelease(SOFT_CULL_INCREMENT);

		if (!stillGoing) {
			this->checkVoiceExists(voice, "E212");
			this->freeActiveVoice(voice, modelStack, false); // Accepts NULL
			it = voices_.erase(it);
		}
		else {
			it++;
		}
	}
}

void Sound::prepareForHibernation() {
	wontBeRenderedForAWhile();
	detachSourcesFromAudioFiles();
}

// This can get called either for hibernation, or because drum now has no active noteRow
void Sound::wontBeRenderedForAWhile() {
	ModControllableAudio::wontBeRenderedForAWhile();

	// An FM-1's place first: its sound is still on the way back for a moment, which counts as sounding (E322 below)
	deluge::share::forget(this);
	killAllVoices(); // Can't remember if this is always necessary, but it is when this is called from
	                 // Instrumentclip::detachFromInstrument()

	getArp()->reset(); // Surely this shouldn't be quite necessary?
	sidechain.status = EnvelopeStage::OFF;

	// Tell it to just cut the MODFX tail - we needa change status urgently!
	reassessRenderSkippingStatus(nullptr, true);

	// If it still thinks it's meant to be rendering, we did something wrong
	if (ALPHA_OR_BETA_VERSION && !skippingRendering) {
		FREEZE_WITH_ERROR("E322");
	}
}

void Sound::detachSourcesFromAudioFiles() {
	for (int32_t s = 0; s < kNumSources; s++) {
		sources[s].detachAllAudioFiles();
	}
}

void Sound::deleteMultiRange(int32_t s, int32_t r) {
	// Because range storage is about to change, must unassign all voices, and make sure no more can be assigned
	// during memory allocation
	killAllVoices();
	AudioEngine::audioRoutineLocked = true;
	sources[s].ranges.getElement(r)->~MultiRange();
	sources[s].ranges.deleteAtIndex(r);
	AudioEngine::audioRoutineLocked = false;
}

// This function has to give the same outcome as Source::renderInStereo()
bool Sound::renderingVoicesInStereo(ModelStackWithSoundFlags* modelStack) {

	// audioDriver deciding we're rendering in mono overrides everything
	if (!AudioEngine::renderInStereo) {
		return false;
	}

	if (voices_.empty()) {
		return false;
	}

	// Stereo live-input
	if ((sources[0].oscType == OscType::INPUT_STEREO || sources[1].oscType == OscType::INPUT_STEREO)
	    && (AudioEngine::micPluggedIn || AudioEngine::lineInPluggedIn)) {
		return true;
	}

	if (((ParamManagerForTimeline*)modelStack->paramManager)->getPatchCableSet()->panCabled) {
		return true;
	}

	// VOICE > SPREAD pans each voice on its own
	if (voiceSpreadActive()) {
		return true;
	}

	if (unisonStereoSpread && numUnison > 1) {
		return true;
	}

	// BRIBERSAW with WIDTH
	if (synthMode == SynthMode::SUBTRACTIVE) {
		for (int32_t s = 0; s < kNumSources; s++) {
			if (sources[s].oscType == OscType::BRIBERSAW && sources[s].bsWidth != 0
			    && modelStack->checkSourceEverActive(s)) {
				return true;
			}
		}
	}

	uint32_t mustExamineSourceInEachVoice = 0;

	// Have a look at what samples, if any, are in each Source
	for (int32_t s = 0; s < kNumSources; s++) {
		Source* source = &sources[s];

		if (!modelStack->checkSourceEverActive(s)) {
			continue;
		}

		if (source->oscType == OscType::SAMPLE) { // Just SAMPLE, because WAVETABLEs can't be stereo.

			int32_t numRanges = source->ranges.getNumElements();

			// If multiple ranges, we have to come back and examine Voices to see which are in use
			if (numRanges > 1) {
				mustExamineSourceInEachVoice |= (1 << s);
			}

			// Or if just 1 range, we can examine it now
			else if (numRanges == 1) {
				MultiRange* range = source->ranges.getElement(0);
				AudioFileHolder* holder = range->getAudioFileHolder();

				if (holder->audioFile && holder->audioFile->numChannels == 2) {
					return true;
				}
			}
		}
	}

	// Ok, if that determined that either source has multiple samples (multisample ranges), we now have to
	// investigate each Voice
	if (mustExamineSourceInEachVoice) {
		for (const ActiveVoice& voice : voices_) {
			for (int32_t s = 0; s < kNumSources; s++) {
				if (mustExamineSourceInEachVoice & (1 << s)) {
					AudioFileHolder* holder = voice->guides[s].audioFileHolder;
					if (holder && holder->audioFile && holder->audioFile->numChannels == 2) {
						return true;
					}
				}
			}
		}
	}

	// No stereo stuff found - we're rendering in mono.
	return false;
}

ModelStackWithAutoParam* Sound::getParamFromMIDIKnob(MIDIKnob& knob, ModelStackWithThreeMainThings* modelStack) {

	ParamCollectionSummary* summary;
	int32_t paramId;

	if (knob.paramDescriptor.isJustAParam()) {

		int32_t p = knob.paramDescriptor.getJustTheParam();

		// Unpatched parameter
		if (p >= params::UNPATCHED_START) {
			return ModControllableAudio::getParamFromMIDIKnob(knob, modelStack);
		}

		// Actual (patched) parameter
		else {
			summary = modelStack->paramManager->getPatchedParamSetSummary();
			paramId = p;
		}
	}

	// Patch cable strength
	else {
		summary = modelStack->paramManager->getPatchCableSetSummary();
		paramId = knob.paramDescriptor.data;
	}

	ModelStackWithParamId* modelStackWithParamId =
	    modelStack->addParamCollectionAndId(summary->paramCollection, summary, paramId);

	ModelStackWithAutoParam* modelStackWithAutoParam = summary->paramCollection->getAutoParamFromId(
	    modelStackWithParamId, true); // Allow patch cable creation. TODO: think this through better...

	return modelStackWithAutoParam;
}

const Sound::ActiveVoice& Sound::acquireVoice() noexcept(false) {
	auto count_toward_voice_limit = [](const ActiveVoice& voice) { return !voice->isCullFading(); };

	if (std::ranges::count_if(voices_, count_toward_voice_limit) >= maxVoiceCount) {
		this->terminateOneActiveVoice();
	}

	const ActiveVoice* voice = nullptr;
	try {
		voices_.push_back(AudioEngine::VoicePool::get().acquire(*this));
		voice = &voices_.back();
	} catch (deluge::exception e) { // Out-of-memory exception
		if (voices_.empty()) {
			throw deluge::exception::BAD_ALLOC;
		}
		// Guaranteed to have a voice to steal at this point,
		// and it's already in the activeVoices list
		voice = &this->stealOneActiveVoice();
	}

	return *voice;
}

// **** This is the main function that enacts the unassigning of the Voice
// modelStack can be NULL if you really insist
void Sound::freeActiveVoice(const ActiveVoice& voice, ModelStackWithSoundFlags* modelStack, bool erase) {
	voice->setAsUnassigned(modelStack);
	if (erase) {
		std::erase(voices_, voice);
	}
}

void Sound::killAllVoices() {
	DeferredNoteOns::forgetSound(this); // Nor start any that are still waiting

	// Reset invertReversed flag so all voices get its reverse settings back to normal
	invertReversed = false;

	for (const ActiveVoice& voice : voices_) {
		voice->setAsUnassigned(nullptr);
	}
	voices_.clear();
	if (tb303_) {
		tb303_->reset();
	}
	if (deluge::share::anyOwned) [[unlikely]] {
		deluge::share::silence(*this);
	}
}

const Sound::ActiveVoice& Sound::getLowestPriorityVoice() const {
	// Compare by Voice priority (Voice::operator<=> on getPriorityRating()), NOT by the unique_ptr's
	// pointer value. `voices_` holds ActiveVoice == std::unique_ptr<Voice>, whose default ordering is by
	// address — so a bare max_element(voices_) selects the highest-addressed voice, which is both
	// semantically wrong (culls an arbitrary voice, not the lowest-priority one) and heap-layout-dependent
	// (it made the offline golden render depend on allocation addresses — see docs/dev/overread_hunt.md).
	return *std::ranges::max_element(voices_, [](const auto& a, const auto& b) { return *a < *b; });
}

const Sound::ActiveVoice& Sound::stealOneActiveVoice() {
	if (voices_.empty()) {
		FREEZE_WITH_ERROR("ENOV");
	};
	const ActiveVoice& voice = this->getLowestPriorityVoice();

	/// Reconstruct the voice
	this->freeActiveVoice(voice, nullptr, false);
	voice->~Voice();
	new (voice.get()) Voice(*this);

	return voice;
}

/// Force a voice to release very quickly - will be almost instant but not click
void Sound::terminateOneActiveVoice() {
	if (voices_.empty()) {
		return;
	}

	// The eligibility filter must apply to EVERY voice, including the first: seeding `best` with front()
	// unfiltered meant a just-fast-released front voice (highest rating, since FAST_RELEASE outranks every
	// sounding stage) absorbed every subsequent terminate in the same render window - so chords overran
	// maxVoiceCount and the limiter sometimes chopped held notes instead (issue #4721).
	ActiveVoice* best = nullptr;
	for (ActiveVoice& voice : voices_) {
		if (voice->isCullFading()) {
			continue;
		}
		if (best == nullptr || (*best)->getPriorityRating() < voice->getPriorityRating()) {
			best = &voice;
		}
	}

	if (best == nullptr) {
		return;
	}

	const ActiveVoice& voice = *best;
	// SOFT_CULL_INCREMENT = a 128-sample (~2.9 ms) fade, matching release 1.2's voice-limit steal. Faster rates
	// (the 4x, 32-sample sub-millisecond one) read as a pop on sustained material when a low maxVoices makes every
	// note-on steal (issue #4721).
	bool still_rendering = voice->doFastRelease(SOFT_CULL_INCREMENT);

	if (!still_rendering) {
		this->freeActiveVoice(voice);
	}
}

void Sound::forceReleaseOneActiveVoice() {
	if (voices_.empty()) {
		return;
	}

	// As in terminateOneActiveVoice: the filter must cover the first voice too, or an already-fast-releasing
	// front voice (highest rating) soaks up every call in the window.
	// Note isCullFading() only protects voices already fading at >= SOFT_CULL_INCREMENT; a voice fast-releasing
	// more slowly (increment in [4096, SOFT_CULL_INCREMENT)) is still eligible, so speedUpRelease() below doubles
	// it up to the cull-fade rate. This is intentional: a slow fade shouldn't be allowed to linger under load.
	ActiveVoice* best = nullptr;
	for (ActiveVoice& voice : voices_) {
		if (voice->isCullFading()) {
			continue;
		}
		if (best == nullptr || (*best)->getPriorityRating() < voice->getPriorityRating()) {
			best = &voice;
		}
	}

	if (best == nullptr) {
		return;
	}

	const ActiveVoice& voice = *best;

	bool still_rendering = voice->speedUpRelease();

	if (!still_rendering) {
		this->freeActiveVoice(voice);
	}
}

void Sound::checkVoiceExists(const ActiveVoice& voice, const char* error) const {
	if (std::ranges::find(voices_, voice) == voices_.end()) {
		FREEZE_WITH_ERROR(error);
	}
}

#pragma GCC diagnostic pop