/*
 * Copyright © 2016-2023 Synthstrom Audible Limited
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

#include "model/global_effectable/global_effectable_for_clip.h"
#include "definitions.h"
#include "definitions_cxx.hpp"
#include "dsp/block_ops.h"
#include "dsp/granular/GranularProcessor.h"
#include "dsp/stereo_sample.h"
#include "gui/l10n/l10n.h"
#include "gui/views/view.h"
#include "model/action/action.h"
#include "model/action/action_logger.h"
#include "model/fx/stutterer.h"
#include "model/global_effectable/output_stage_gain.h"
#include "model/sample/sample_recorder.h"
#include "processing/engines/audio_engine.h"
#include "processing/sound/share_fx.h"
#include "processing/sound/share_link.h"
#include <limits>
#include <string.h>
// #include <algorithm>
#include "hid/buttons.h"
#include "memory/general_memory_allocator.h"
#include "model/clip/clip.h"
#include "model/instrument/kit.h"
#include "model/song/song.h"
#include "modulation/params/param_set.h"
#include "playback/playback_handler.h"

extern "C" {
#include "drivers/ssi/ssi.h"
}

namespace params = deluge::modulation::params;

GlobalEffectableForClip::GlobalEffectableForClip() {
	this->postReverbVolumeLastTime = paramNeutralValues[params::GLOBAL_VOLUME_POST_REVERB_SEND];
}

// Beware - unlike usual, modelStack might have a NULL timelineCounter.
[[gnu::hot]] void GlobalEffectableForClip::renderOutput(ModelStackWithTimelineCounter* modelStack,
                                                        ParamManager* paramManagerForClip,
                                                        std::span<StereoSample> output, int32_t* reverbBuffer,
                                                        int32_t reverbAmountAdjust, int32_t sideChainHitPending,
                                                        bool shouldLimitDelayFeedback, bool isClipActive,
                                                        OutputType outputType, SampleRecorder* recorder) {
	UnpatchedParamSet* unpatchedParams = paramManagerForClip->getUnpatchedParamSet();
	setSaturationDriveFromParams(paramManagerForClip);

	// Process FX and stuff. For kits, stutter happens before reverb send
	// The >>1 is to make up for the fact that we've got the preset default to effect a multiplication of 2 already (the
	// maximum multiplication would be 4)
	int32_t volumeAdjustment = conversions.volume(unpatchedParams->getValue(params::UNPATCHED_VOLUME), [](int32_t v) {
		return getFinalParameterValueVolume(134217728, cableToLinearParamShortcut(v)) >> kClipVolumeAdjustmentShift;
	});

	int32_t volumePostFX = volumeAdjustment;

	// Make it a bit bigger so that default filter resonance doesn't reduce volume overall.
	// Unfortunately when I first implemented this for Kits, I just fudged a number which didn't give the 100% accuracy
	// that I need for AudioOutputs, and I now have to maintain both for backwards compatibility
	volumePostFX += (outputType == OutputType::AUDIO) ? multiply_32x32_rshift32_rounded(volumeAdjustment, 471633397)
	                                                  : (volumeAdjustment >> kKitPostFXBaselineShift);

	int32_t reverbAmountAdjustForDrums = multiply_32x32_rshift32_rounded(reverbAmountAdjust, volumeAdjustment) << 5;

	int32_t pitchAdjust =
	    conversions.pitchAdjust(unpatchedParams->getValue(params::UNPATCHED_PITCH_ADJUST),
	                            [](int32_t v) { return getFinalParameterValueExp(kMaxSampleValue, v >> 3); });

	alignas(CACHE_LINE_SIZE) StereoSample global_effectable_memory[SSI_TX_BUFFER_NUM_SAMPLES];
	memset(global_effectable_memory, 0, sizeof(StereoSample) * output.size());
	std::span<StereoSample> global_effectable_audio{global_effectable_memory, output.size()};

	// Render actual Drums / AudioClip. Nothing below affects this, so it comes first, to know whether the FX chain can
	// be skipped: their own render skipping makes it cheap when there's nothing to play. (Ported from community
	// #5247, Mark Adams)
	const bool renderedNow = renderGlobalEffectableForClip(
	    modelStack, global_effectable_audio, nullptr, reverbBuffer, reverbAmountAdjustForDrums, sideChainHitPending,
	    shouldLimitDelayFeedback, isClipActive, pitchAdjust, 134217728, 134217728);

	const bool recording =
	    recorder != nullptr && recorder->status < RecorderStatus::FINISHED_CAPTURING_BUT_STILL_WRITING;
	bool resumed = false;
	// The sidechain's
	const auto postReverbVolumeNow = [&] {
		int32_t volume = paramNeutralValues[params::GLOBAL_VOLUME_POST_REVERB_SEND];
		if (unpatchedParams->getValue(params::UNPATCHED_SIDECHAIN_VOLUME) != std::numeric_limits<q31_t>::min()) {
			if (sideChainHitPending != 0) {
				sidechain.registerHit(sideChainHitPending);
			}
			int32_t sidechainOutput =
			    sidechain.render(output.size(), unpatchedParams->getValue(params::UNPATCHED_SIDECHAIN_SHAPE));

			int32_t positivePatchedValue =
			    multiply_32x32_rshift32(sidechainOutput, getSidechainVolumeAmountAsPatchCableDepth(paramManagerForClip))
			    + 536870912;

			// This is tied to getParamNeutralValue(params::GLOBAL_VOLUME_POST_REVERB_SEND) returning 134217728
			volume = (positivePatchedValue >> 15) * (positivePatchedValue >> 16);
		}
		return volume;
	};
	// A kit that comes out of the FM-1's own jack: its volume and pan are put on there
	const bool onJack = outputType == OutputType::KIT && deluge::share::anyOwned
	                    && deluge::share::kitOnJack(static_cast<Kit const*>(this));
	const auto sendJackLevels = [&](int32_t postReverbVolume) {
		const int32_t raised = volumeAdjustment + (volumeAdjustment >> kKitPostFXBaselineShift);
		// (with its filters' own gain, which is there when they're off too)
		deluge::share::kitJackLevels(static_cast<Kit const*>(this),
		                             multiply_32x32_rshift32(raised, kFilterSetGainAdjust) << 1, postReverbVolume,
		                             unpatchedParams->getValue(params::UNPATCHED_PAN) >> 1);
	};
	// The effects of a kit that the FM-1 does: its part comes in after them
	deluge::share::FxPart part{.sound = nullptr,
	                           .kit = nullptr,
	                           .split = {},
	                           .buffer = global_effectable_audio,
	                           .sidePan = nullptr,
	                           .ours = true};
	const bool fxThere = outputType == OutputType::KIT && deluge::share::anyOwned
	                     && deluge::share::kitHasFx(static_cast<Kit const*>(this));
	if (fxThere) [[unlikely]] {
		part.kit = static_cast<Kit const*>(this);
		part.split = deluge::share::kitSplit(part.kit, part.ours);
	}
	const bool apart = part.split.any();
	const auto left = [&](uint8_t stage) { return apart ? part.left(stage) : global_effectable_audio; };
	const auto comesIn = [&](uint8_t stage) {
		if (apart) [[unlikely]] {
			part.add(stage);
		}
	};
	const auto sendVolumes = [&](int32_t postFX, int32_t postReverb) __attribute__((noinline, section(".sdram_text"))) {
		deluge::share::kitVolumes(
		    part.kit, postFX, postReverb,
		    getFinalParameterValueVolume(reverbAmountAdjust, cableToLinearParamShortcut(unpatchedParams->getValue(
		                                                         params::UNPATCHED_REVERB_SEND_AMOUNT))),
		    unpatchedParams->getValue(params::UNPATCHED_PAN) >> 1);
	};
	if (skippingRendering) {
		if (!renderedNow && !recording) {
			// Still nothing coming in and no tails: the chain would only turn silence into silence
			renderedLastTime = false;
			compressor.gainReduction = 0;
			if (fxThere) [[unlikely]] {
				setupFilterSetConfig(&volumePostFX, paramManagerForClip);
				sendVolumes(volumePostFX, postReverbVolumeNow());
			}
			if (onJack) [[unlikely]] {
				sendJackLevels(postReverbVolumeNow());
			}
			tickParamAutomation(modelStack, paramManagerForClip, output.size(), isClipActive);
			return;
		}
		stopSkippingRendering();
		resumed = true;
	}

	// The delay goes by whether sound came in last time, as it always has
	Delay::State delayWorkingState =
	    createDelayWorkingState(*paramManagerForClip, shouldLimitDelayFeedback, renderedLastTime);
	renderedLastTime = renderedNow;
	if (outputType == OutputType::AUDIO) {
		delayWorkingState.analog_saturation = 5;
	}

	setupFilterSetConfig(&volumePostFX, paramManagerForClip);

	int32_t reverbSendAmount = getFinalParameterValueVolume(
	    reverbAmountAdjust,
	    cableToLinearParamShortcut(unpatchedParams->getValue(params::UNPATCHED_REVERB_SEND_AMOUNT)));

	int32_t pan = unpatchedParams->getValue(params::UNPATCHED_PAN) >> 1;

	// Render sidechain
	const int32_t postReverbVolume = postReverbVolumeNow();
	if (fxThere) [[unlikely]] {
		sendVolumes(volumePostFX, postReverbVolume);
	}
	if (onJack) [[unlikely]] {
		sendJackLevels(postReverbVolume);
	}
	if (resumed) {
		postReverbVolumeLastTime = postReverbVolume; // Its last value is from before skipping: don't ramp from it
	}

	const q31_t compThreshold = unpatchedParams->getValue(params::UNPATCHED_COMPRESSOR_THRESHOLD);
	compressor.setThreshold(compThreshold);

	comesIn(0);
	// Render saturation
	if (saturation.drive != 0.f) {
		if (saturation.type == deluge::dsp::SaturationType::CLASSIC) {
			int32_t shiftAmount = getShiftAmountForSaturation();
			for (StereoSample& sample : left(deluge::share::FXS_DRIVE)) {
				sample.l = saturate(sample.l, &lastSaturationTanHWorkingValue[0], shiftAmount);
				sample.r = saturate(sample.r, &lastSaturationTanHWorkingValue[1], shiftAmount);
			}
		}
		else {
			const std::span<StereoSample> toDo = left(deluge::share::FXS_DRIVE);
			if (!toDo.empty()) {
				getSaturator(deluge::dsp::Saturator::kClipUnit)
				    .processStereo(reinterpret_cast<int32_t*>(toDo.data()), toDo.size(), saturatorChannels[0],
				                   saturatorChannels[1]);
			}
		}
	}
	else {
		if (saturatorChannels[0].prevHardness >= 0.f)
		    [[unlikely]] { // It was on: don't let it come back in from an old sample
			saturatorChannels.fill({});
		}
	}

	if (renderedLastTime) {
		// Render filters
		if (const std::span<StereoSample> toDo = left(deluge::share::FXS_FILTERS); !toDo.empty()) {
			processFilters(toDo);
		}

		// Render FX
		if (!apart) [[likely]] {
			processSRRAndBitcrushing(global_effectable_audio, &volumePostFX, paramManagerForClip,
			                         deluge::dsp::Crusher::kClipUnit);
		}
		else {
			if (const std::span<StereoSample> toDo = part.left(deluge::share::FXS_CRUSH); !toDo.empty()) {
				int32_t itsOwn = volumePostFX;
				processSRRAndBitcrushing(toDo, &itsOwn, paramManagerForClip, deluge::dsp::Crusher::kClipUnit);
			}
			volumePostFX = deluge::share::crushedVolume(*this, {paramManagerForClip, 0, 0}, volumePostFX);
		}
	}
	comesIn(deluge::share::FXS_CRUSH);

	processFXForGlobalEffectable(global_effectable_audio, &volumePostFX, paramManagerForClip, delayWorkingState,
	                             renderedLastTime, reverbSendAmount, apart ? &part : nullptr);
	processStutter(global_effectable_audio, paramManagerForClip, deluge::dsp::Crusher::kClipUnit);
	// record before pan/compression/volume to keep volumes consistent
	if (recorder != nullptr && recorder->status < RecorderStatus::FINISHED_CAPTURING_BUT_STILL_WRITING) {
		// Self-overdubs compensate for sample playback's 1/8 scaling. Standalone sampling retains its existing gain.
		recorder->feedAudio(global_effectable_audio, true, recorder->recordingOwnClip ? 3 : 2);
	}

	const std::span<StereoSample> toLevel = left(deluge::share::FXS_LEVEL);
	if (!toLevel.empty()) [[likely]] {
		processReverbSendAndVolume(toLevel, reverbBuffer + (toLevel.data() - global_effectable_audio.data()),
		                           volumePostFX, postReverbVolume, reverbSendAmount, pan, true);
	}

	if (compThreshold <= 0) {
		compressor.reset();
	}
	else if (!toLevel.empty()) {
		if (apart && part.returns(deluge::share::FXS_LEVEL)) [[unlikely]] {
			compressor.resume(toLevel[0], getBrOtt());
		}
		compressor.renderVolNeutral(toLevel, volumePostFX, getBrOtt());
	}
	else {
		compressor.gainReduction = 0;
	}
	comesIn(deluge::share::FXS_LEVEL);
	if (part.split.joins) [[unlikely]] {
		part.join();
	}

	// Add the global effectable data to the output
	deluge::dsp::block_ops::add(global_effectable_audio.data(), output.data(), static_cast<int32_t>(output.size()));

	postReverbVolumeLastTime = postReverbVolume;

	tickParamAutomation(modelStack, paramManagerForClip, output.size(), isClipActive);

	reassessRenderSkippingStatus(paramManagerForClip, recording);
}

PLACE_SDRAM_TEXT bool GlobalEffectableForClip::noModFX(ParamManager& paramManager) {
	auto& set = paramManager.getUnpatchedParamSet()->params;
	return getActiveModFXType(&paramManager) == ModFXType::NONE && !set[params::UNPATCHED_MOD_FX_DEPTH].isAutomated()
	       && !set[params::UNPATCHED_MOD_FX_FEEDBACK].isAutomated()
	       && !set[params::UNPATCHED_MOD_FX_OFFSET].isAutomated();
}

PLACE_SDRAM_TEXT bool GlobalEffectableForClip::onlyVolume(ParamManager& paramManager, int32_t& volume) {
	UnpatchedParamSet& set = *paramManager.getUnpatchedParamSet();
	constexpr int32_t kOff = NEGATIVE_ONE_Q31;
	const auto stays = [&](int32_t p, int32_t at) { return !set.params[p].containsSomething(at); };
	const int32_t adjustment =
	    getFinalParameterValueVolume(134217728, cableToLinearParamShortcut(set.getValue(params::UNPATCHED_VOLUME)))
	    >> kClipVolumeAdjustmentShift;
	// (as in renderOutput(): its filters' own gain is there when they're off too)
	volume = multiply_32x32_rshift32(adjustment + (adjustment >> kKitPostFXBaselineShift), kFilterSetGainAdjust) << 1;
	return stays(params::UNPATCHED_SATURATION, kOff) && stays(params::UNPATCHED_BASS, 0)
	       && stays(params::UNPATCHED_TREBLE, 0) && stays(params::UNPATCHED_SAMPLE_RATE_REDUCTION, kOff)
	       && !set.params[params::UNPATCHED_BITCRUSHING].isAutomated() && !isBitcrushingEnabled(&paramManager)
	       && !set.params[params::UNPATCHED_LPF_FREQ].isAutomated()
	       && set.getValue(params::UNPATCHED_LPF_FREQ) >= 2147483602 && lpfMode != FilterMode::TRANSISTOR_24DB_DRIVE
	       && stays(params::UNPATCHED_LPF_MORPH, kOff) && stays(params::UNPATCHED_HPF_FREQ, kOff)
	       && stays(params::UNPATCHED_HPF_MORPH, kOff) && noModFX(paramManager)
	       && !set.params[params::UNPATCHED_DELAY_AMOUNT].containsSomething(kOff) && delay.repeatsUntilAbandon == 0
	       && !set.params[params::UNPATCHED_REVERB_SEND_AMOUNT].containsSomething(kOff)
	       && !set.params[params::UNPATCHED_PAN].containsSomething(0)
	       && !set.params[params::UNPATCHED_SIDECHAIN_VOLUME].containsSomething(kOff)
	       && !set.params[params::UNPATCHED_COMPRESSOR_THRESHOLD].isAutomated()
	       && set.getValue(params::UNPATCHED_COMPRESSOR_THRESHOLD) <= 0 && !stutterer.isStuttering(this);
}

void GlobalEffectableForClip::tickParamAutomation(ModelStackWithTimelineCounter* modelStack,
                                                  ParamManager* paramManagerForClip, size_t numSamples,
                                                  bool isClipActive) {
	if (playbackHandler.isEitherClockActive() && (playbackHandler.ticksLeftInCountIn == 0) && isClipActive) {
		auto& interpolating_params = paramManagerForClip->getUnpatchedParamSetSummary()->whichParamsAreInterpolating;
		const bool result = (params::kMaxNumUnpatchedParams > 32)
		                        ? (interpolating_params[0] != 0u || interpolating_params[1] != 0u)
		                        : (interpolating_params[0] != 0u);
		if (result) {
			ModelStackWithThreeMainThings* modelStackWithThreeMainThings =
			    modelStack->addOtherTwoThingsButNoNoteRow(this, paramManagerForClip);
			paramManagerForClip->toForTimeline()->tickSamples(numSamples, modelStackWithThreeMainThings);
		}
	}
}

// How long the FX chain can still make sound once nothing comes in. Only grain and the compressor: the other mod FX,
// the filters and the crushers don't run on a silent block (anySoundComingIn / renderedLastTime), and the delay and
// stutter are checked separately. The compressor isn't reset while skipping (BR-OTT would fade in again, CLASSIC would
// ramp its makeup up again), so wait until its envelope has let go: 5 release time constants, under 1%
int32_t GlobalEffectableForClip::getSamplesUntilFXTailsEnd(ParamManager* paramManager) {
	int32_t samples = 0;
	if (getActiveModFXType(paramManager) == ModFXType::GRAIN && grainFX != nullptr) {
		samples = grainFX->getSamplesToShutdown();
	}
	if (compressor.getThreshold() > 0) {
		samples = std::max(samples, static_cast<int32_t>(compressor.getReleaseMS() * 44 * 5));
	}
	return samples;
}

// Skip the FX chain once nothing has rendered, nothing's stuttering or recording this, and all tails are done
void GlobalEffectableForClip::reassessRenderSkippingStatus(ParamManager* paramManager, bool recording) {
	const bool canSkip =
	    !renderedLastTime && (delay.repeatsUntilAbandon == 0u) && !stutterer.isStuttering(this) && !recording;

	if (!canSkip) {
		startSkippingRenderingAtTime = 0;
		return;
	}

	int32_t waitSamples = getSamplesUntilFXTailsEnd(paramManager);
	if (waitSamples == 0) {
		startSkippingRendering();
		return;
	}

	// If we didn't start the wait yet, start it now
	if (startSkippingRenderingAtTime == 0) {
		startSkippingRenderingAtTime = AudioEngine::audioSampleTimer + waitSamples;
		if (startSkippingRenderingAtTime == 0) {
			startSkippingRenderingAtTime = 1; // 0 means not waiting
		}
	}

	// Or if already waiting, see if the wait is over yet
	else if ((int32_t)(AudioEngine::audioSampleTimer - startSkippingRenderingAtTime) >= 0) {
		startSkippingRendering();
	}
}

void GlobalEffectableForClip::startSkippingRendering() {
	startSkippingRenderingAtTime = 0;
	skippingRendering = true;
	if (grainFX != nullptr) {
		grainFX->startSkippingRendering();
	}
}

// Catch up what would have moved on while skipping. Only the sidechain: the mod FX LFO doesn't tick on silent blocks
// anyway (ModFXProcessor::processModFX() returns before it when no sound comes in)
void GlobalEffectableForClip::stopSkippingRendering() {
	if (AudioEngine::sizeLastSideChainHit != 0) {
		sidechain.registerHitRetrospectively(AudioEngine::sizeLastSideChainHit,
		                                     AudioEngine::audioSampleTimer - AudioEngine::timeLastSideChainHit);
	}
	startSkippingRenderingAtTime = 0;
	skippingRendering = false;
}

int32_t GlobalEffectableForClip::getSidechainVolumeAmountAsPatchCableDepth(ParamManager* paramManager) {
	int32_t sidechainVolumeParam = paramManager->getUnpatchedParamSet()->getValue(params::UNPATCHED_SIDECHAIN_VOLUME);
	return (sidechainVolumeParam >> 2) + 536870912;
}

int32_t GlobalEffectableForClip::getParameterFromKnob(int32_t whichModEncoder) {

	int32_t modKnobMode = *getModKnobMode();

	if (modKnobMode == 4 && whichModEncoder) {
		return params::UNPATCHED_SIDECHAIN_VOLUME;
	}
	else if (modKnobMode == 6 && !whichModEncoder) {
		return params::UNPATCHED_PITCH_ADJUST;
	}

	return GlobalEffectable::getParameterFromKnob(whichModEncoder);
}

void GlobalEffectableForClip::modButtonAction(uint8_t whichModButton, bool on, ParamManagerForTimeline* paramManager) {
	if (whichModButton == 4) {
		displaySidechainAndReverbSettings(on);
		return;
	}

	GlobalEffectable::modButtonAction(whichModButton, on, paramManager);
}

bool GlobalEffectableForClip::modEncoderButtonAction(uint8_t whichModEncoder, bool on,
                                                     ModelStackWithThreeMainThings* modelStack) {

	if (on && !Buttons::isShiftButtonPressed()) {
		int32_t modKnobMode = *getModKnobMode();
		if (modKnobMode == 4) {
			if (whichModEncoder == 1) { // Sidechain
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
			else if (whichModEncoder == 0) { // reverb
				view.cycleThroughReverbPresets();

				// if mod button is pressed, update mod button pop up
				if (Buttons::isButtonPressed(
				        deluge::hid::button::fromXY(modButtonX[modKnobMode], modButtonY[modKnobMode]))) {
					displaySidechainAndReverbSettings(on);
				}
				else {
					display->displayPopup(view.getReverbPresetDisplayName(view.getCurrentReverbPreset()));
				}
				return true;
			}
		}
	}

	return GlobalEffectable::modEncoderButtonAction(whichModEncoder, on, modelStack);
}

// We pass activeClip into this because although each child of GlobalEffectableForClip inherits Output, one of them does
// so via Instrument, so we can't make GlobalEffectableForClip inherit directly from Output, so no access to activeClip
void GlobalEffectableForClip::getThingWithMostReverb(Clip* activeClip, Sound** soundWithMostReverb,
                                                     ParamManager** paramManagerWithMostReverb,
                                                     GlobalEffectableForClip** globalEffectableWithMostReverb,
                                                     int32_t* highestReverbAmountFound) {

	if (activeClip) {

		ParamManagerForTimeline* activeParamManager = &activeClip->paramManager;

		UnpatchedParamSet* unpatchedParams = activeParamManager->getUnpatchedParamSet();

		if (!unpatchedParams->params[params::UNPATCHED_REVERB_SEND_AMOUNT].isAutomated()
		    && unpatchedParams->params[params::UNPATCHED_REVERB_SEND_AMOUNT].containsSomething(-2147483648)) {

			int32_t reverbHere = unpatchedParams->getValue(params::UNPATCHED_REVERB_SEND_AMOUNT);
			if (*highestReverbAmountFound < reverbHere) {
				*highestReverbAmountFound = reverbHere;
				*soundWithMostReverb = nullptr;
				*paramManagerWithMostReverb = activeParamManager;
				*globalEffectableWithMostReverb = this;
			}
		}
	}
}
