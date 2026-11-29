/*
 * Copyright © 2016-2024 Synthstrom Audible Limited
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

#include "model/fx/stutterer.h"
#include "dsp/microloops/microloops.h"
#include "dsp/stereo_sample.h"
#include "memory/memory_allocator_interface.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include <algorithm>
#include <cmath>

namespace params = deluge::modulation::params;
namespace microloops = deluge::dsp::microloops;

namespace {
// The micro-loop engine's memory: 6 s of 16-bit stereo (1 MB of SDRAM), taken at the press
constexpr int32_t kMicroRingFrames = 6 * 44100;
// The press's beat division, as the micro modes measure it, stops at 2 s
constexpr int32_t kMaxDivision = 88200;
} // namespace

Stutterer stutterer{};

void Stutterer::initParams(ParamManager* paramManager) {
	paramManager->getUnpatchedParamSet()->params[params::UNPATCHED_STUTTER_RATE].setCurrentValueBasicForSetup(0);
}

int32_t Stutterer::getStutterRate(ParamManager* paramManager, int32_t magnitude, uint32_t timePerTickInverse) {
	UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();
	int32_t paramValue = unpatchedParams->getValue(params::UNPATCHED_STUTTER_RATE);

	// Quantized Stutter diff
	// Convert to knobPos (range -64 to 64) for easy operation
	int32_t knobPos = unpatchedParams->paramValueToKnobPos(paramValue, nullptr);
	// Add diff "lastQuantizedKnobDiff" (this value will be set if Quantized Stutter is On, zero if not so this will be
	// a no-op)
	knobPos = knobPos + lastQuantizedKnobDiff;
	// Avoid the param to go beyond limits
	if (knobPos < -64) {
		knobPos = -64;
	}
	else if (knobPos > 64) {
		knobPos = 64;
	}
	// Convert back to value range
	paramValue = unpatchedParams->knobPosToParamValue(knobPos, nullptr);

	int32_t rate =
	    getFinalParameterValueExp(paramNeutralValues[params::GLOBAL_DELAY_RATE], cableToExpParamShortcut(paramValue));

	if (sync != 0) {
		rate = multiply_32x32_rshift32(rate, timePerTickInverse);

		// Limit to the biggest number we can store...
		int32_t lShiftAmount = sync + 6 - magnitude;
		int32_t limit = 2147483647 >> lShiftAmount;
		rate = std::min(rate, limit);
		rate <<= lShiftAmount;
	}
	return rate;
}

Error Stutterer::beginStutter(void* source, ParamManagerForTimeline* paramManager, StutterConfig sc, int32_t magnitude,
                              uint32_t timePerTickInverse) {
	stutterConfig = sc;
	currentReverse = stutterConfig.reversed;
	if (stutterConfig.quantized) {
		UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();
		int32_t paramValue = unpatchedParams->getValue(params::UNPATCHED_STUTTER_RATE);
		int32_t knobPos = unpatchedParams->paramValueToKnobPos(paramValue, nullptr);
		if (knobPos < -39) {
			knobPos = -16; // 4ths
		}
		else if (knobPos < -14) {
			knobPos = -8; // 8ths
		}
		else if (knobPos < 14) {
			knobPos = 0; // 16ths
		}
		else if (knobPos < 39) {
			knobPos = 8; // 32nds
		}
		else {
			knobPos = 16; // 64ths
		}
		// Save current values for later recovering them
		valueBeforeStuttering = paramValue;
		lastQuantizedKnobDiff = knobPos;

		// When stuttering, we center the value at 0, so the center is the reference for the stutter rate that we
		// selected just before pressing the knob and we use the lastQuantizedKnobDiff value to calculate the relative
		// (real) value
		unpatchedParams->params[params::UNPATCHED_STUTTER_RATE].setCurrentValueBasicForSetup(0);
	}

	if (stutterConfig.mode != StutterMode::CLASSIC) {
		UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();
		pressKnobPos = stutterConfig.quantized
		                   ? 0
		                   : unpatchedParams->paramValueToKnobPos(
		                         unpatchedParams->getValue(params::UNPATCHED_STUTTER_RATE), nullptr);
		// The length classic stutter would repeat: the beat division picked at the press
		const uint32_t rate = std::max<int32_t>(getStutterRate(paramManager, magnitude, timePerTickInverse), 1);
		const int64_t length = (int64_t)DelayBuffer::kNeutralSize * kMaxSampleValue / rate;
		const int32_t n = (int32_t)std::clamp<int64_t>(length, 32, kMaxDivision);
		Error error = beginMicro(n);
		if (error == Error::NONE) {
			status = Status::PLAYING;
			stutterSource = source;
		}
		return error;
	}

	// You'd think I should apply "false" here, to make it not add extra space to the buffer, but somehow this seems to
	// sound as good if not better (in terms of ticking / crackling)...
	Error error = buffer.init(getStutterRate(paramManager, magnitude, timePerTickInverse), 0, true);
	if (error == Error::NONE) {
		status = Status::RECORDING;
		sizeLeftUntilRecordFinished = buffer.size();
		stutterSource = source;
	}
	return error;
}
void Stutterer::processStutter(std::span<StereoSample> audio, ParamManager* paramManager, int32_t magnitude,
                               uint32_t timePerTickInverse, float unit) {
	switch (stutterConfig.mode) {
	case StutterMode::CLASSIC:
		break;
	default:
		processMicro(audio, paramManager, unit);
		return;
	}

	int32_t rate = getStutterRate(paramManager, magnitude, timePerTickInverse);

	buffer.setupForRender(rate);

	if (status == Status::RECORDING) {
		for (StereoSample sample : audio) {
			int32_t strength1;
			int32_t strength2;

			if (buffer.isNative()) {
				buffer.clearAndMoveOn();
				sizeLeftUntilRecordFinished--;
			}
			else {
				strength2 = buffer.advance([&] {
					buffer.clearAndMoveOn();
					sizeLeftUntilRecordFinished--;
				});
				strength1 = 65536 - strength2;
			}

			buffer.write(sample, strength1, strength2);
		}

		if (sizeLeftUntilRecordFinished < 0) {
			if (currentReverse) {
				buffer.setCurrent(buffer.end() - 1);
			}
			else {
				buffer.setCurrent(buffer.begin());
			}
			status = Status::PLAYING;
		}
	}
	else { // PLAYING
		for (StereoSample& sample : audio) {
			int32_t strength1;
			int32_t strength2;

			if (buffer.isNative()) {
				if (currentReverse) {
					buffer.moveBack(); // move backward in the buffer
				}
				else {
					buffer.moveOn(); // move forward in the buffer
				}
				sample.l = buffer.current().l;
				sample.r = buffer.current().r;
			}
			else {
				if (currentReverse) {
					strength2 = buffer.retreat([&] { buffer.moveBack(); });
				}
				else {
					strength2 = buffer.advance([&] { buffer.moveOn(); });
				}

				strength1 = 65536 - strength2;

				// Both cursor directions return a fraction toward the next sample.
				StereoSample* nextPos = &buffer.current() + 1;
				if (nextPos == buffer.end()) {
					nextPos = buffer.begin();
				}
				StereoSample& fromDelay1 = buffer.current();
				StereoSample& fromDelay2 = *nextPos;
				sample.l = (multiply_32x32_rshift32(fromDelay1.l, strength1 << 14)
				            + multiply_32x32_rshift32(fromDelay2.l, strength2 << 14))
				           << 2;
				sample.r = (multiply_32x32_rshift32(fromDelay1.r, strength1 << 14)
				            + multiply_32x32_rshift32(fromDelay2.r, strength2 << 14))
				           << 2;
			}

			// If ping-pong is active and we're at the start or end of the buffer, reverse the direction
			if (stutterConfig.pingPong
			    && ((currentReverse && &buffer.current() == buffer.begin())
			        || (!currentReverse && &buffer.current() == buffer.end() - 1))) {
				currentReverse = !currentReverse;
			}
		}
	}
}

// paramManager is optional - if you don't send it, it won't change the stutter rate
void Stutterer::endStutter(ParamManagerForTimeline* paramManager) {
	buffer.discard();
	freeModeMemory();
	status = Status::OFF;

	bool automationOccurred = false;

	if (paramManager) {

		UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();

		if (stutterConfig.quantized) {
			// Sset back the value it had just before stuttering so orange LEDs are redrawn.
			unpatchedParams->params[params::UNPATCHED_STUTTER_RATE].setCurrentValueBasicForSetup(valueBeforeStuttering);
		}
		else {
			// Regular Stutter FX (if below middle value, reset it back to middle)
			// Normally we shouldn't call this directly, but it's ok because automation isn't allowed for stutter anyway
			if (unpatchedParams->getValue(params::UNPATCHED_STUTTER_RATE) < 0) {
				unpatchedParams->params[params::UNPATCHED_STUTTER_RATE].setCurrentValueBasicForSetup(0);
			}
		}
	}
	// Reset temporary and diff values for Quantized stutter
	lastQuantizedKnobDiff = 0;
	valueBeforeStuttering = 0;
	stutterSource = nullptr;
}

// ---- The other modes ---------------------------------------------------------------------------------------------

void Stutterer::freeModeMemory() {
	if (modeMemory != nullptr) {
		delugeDealloc(modeMemory);
		modeMemory = nullptr;
	}
}

int32_t Stutterer::knobTurn(ParamManager* paramManager) {
	UnpatchedParamSet* unpatchedParams = paramManager->getUnpatchedParamSet();
	const int32_t knobPos =
	    unpatchedParams->paramValueToKnobPos(unpatchedParams->getValue(params::UNPATCHED_STUTTER_RATE), nullptr);
	return knobPos - pressKnobPos;
}

// OCTAVES / SHUFFLE / DRONE: the micro-loop engine from Seal Eggs. It records from the press, so the loops build up
// out of what plays while the knob is held, layered over the dry sound (MIX sets how much of each). The loop length
// starts at the press's beat division; turning the knob right shortens it a division per 8 steps, left lengthens it (up
// to 2 beats).

Error Stutterer::beginMicro(int32_t length) {
	freeModeMemory();
	modeMemory = allocLowSpeed(kMicroRingFrames * sizeof(microloops::ShortFrame));
	if (modeMemory == nullptr) {
		return Error::INSUFFICIENT_RAM;
	}
	// Quantized: the press picked 4ths .. 64ths (lastQuantizedKnobDiff -16 .. 16), so the beat is that times 1 .. 16
	const int32_t step = stutterConfig.quantized ? std::clamp<int32_t>((lastQuantizedKnobDiff + 16) / 8, 0, 4) : 2;
	microPulse = static_cast<float>(length) * static_cast<float>(1 << step);
	// The engine's divisions: 1/16, 1/8, 3/16, 1/4, 3/8, 1/2, 3/4, 1, 3/2, 2 beats
	static constexpr int8_t kIndexForStep[5] = {7, 5, 3, 1, 0}; // 4ths, 8ths, 16ths, 32nds, 64ths
	microTimeIndex = kIndexForStep[step];
	microloops::Init(static_cast<microloops::ShortFrame*>(modeMemory), kMicroRingFrames, 44100.f);
	return Error::NONE;
}

void Stutterer::processMicro(std::span<StereoSample> audio, ParamManager* paramManager, float unit) {
	if (modeMemory == nullptr) {
		return;
	}
	microloops::Controls c{};
	switch (stutterConfig.mode) {
	case StutterMode::SHUFFLE:
		c.algorithm = microloops::ALGORITHM_SHUFFLE;
		break;
	case StutterMode::DRONE:
		c.algorithm = microloops::ALGORITHM_DRONE;
		break;
	default:
		c.algorithm = microloops::ALGORITHM_OCTAVES;
		break;
	}
	c.variation = std::min<int32_t>(stutterConfig.variation, 3);
	const int32_t index = std::clamp<int32_t>(microTimeIndex - knobTurn(paramManager) / 8, 0, 9);
	c.time = (static_cast<float>(index) + 0.5f) / 10.f;
	c.repeats = 0.5f;
	c.activity = 0.5f;
	c.color = 0.5f;
	c.overlap = 0.3f;
	c.scatter = 0.f;
	c.feedback = 0.f;
	c.hp_hz = 0.f;
	c.lp_hz = 1e6f;
	c.spread = 1.f;
	c.cross_feedback = false;
	c.reverse = stutterConfig.reversed;
	c.hold = false;
	c.synced = true;
	c.triplet = false;
	c.pulse = microPulse;
	c.edge = false;
	c.voice_cap = 4;

	constexpr size_t kChunk = 32;
	// MIX: both at full in the middle (the engine's own levels on Seal Eggs), the dry fading out to the right
	const float mix = static_cast<float>(std::min<int32_t>(stutterConfig.mix, 50)) / 50.f;
	const float kWet = 1.15f * std::min(1.f, 2.f * mix);
	const float kDry = 0.8f * std::min(1.f, 2.f * (1.f - mix));
	microloops::FloatFrame in[kChunk];
	microloops::FloatFrame out[kChunk];
	const float toFloat = 1.f / unit;
	for (size_t done = 0; done < audio.size(); done += kChunk) {
		const size_t n = std::min(kChunk, audio.size() - done);
		for (size_t i = 0; i < n; i++) {
			in[i].l = static_cast<float>(audio[done + i].l) * toFloat;
			in[i].r = static_cast<float>(audio[done + i].r) * toFloat;
		}
		microloops::Process(c, in, out, n);
		for (size_t i = 0; i < n; i++) {
			StereoSample& s = audio[done + i];
			s.l = static_cast<int32_t>((in[i].l * kDry + out[i].l * kWet) * unit);
			s.r = static_cast<int32_t>((in[i].r * kDry + out[i].r * kWet) * unit);
		}
	}
}
