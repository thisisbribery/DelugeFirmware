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
#include <cstdint>

class Sound;
class Voice;
class ParamManagerForTimeline;
constexpr uint32_t SOFT_CULL_INCREMENT = 65536;
class Envelope {
public:
	Envelope();

	uint32_t pos;
	EnvelopeStage state; // You may not set this directly, even from this class. Call setState()
	int32_t lastValue;
	int32_t lastValuePreCurrentStage;
	uint32_t timeEnteredState;
	bool ignoredNoteOff;
	uint32_t fastReleaseIncrement{1024};
	/// `sustain` is the level the smoothed sustain starts from
	int32_t noteOn(bool directlyToDecay, int32_t sustain);
	int32_t noteOn(uint8_t envelopeIndex, Sound* sound, Voice* voice);
	void noteOff(uint8_t envelopeIndex, Sound* sound, ParamManagerForTimeline* paramManager);
	/// snappy: decay and release follow the square of the usual curve, which has dropped twice as many dB at every
	/// point. Drum synth sounds can choose it for their amp envelope.
	int32_t render(uint32_t numSamples, uint32_t attack, uint32_t decay, uint32_t sustain, uint32_t release,
	               const uint16_t* releaseTable, bool snappy = false);
	/// Whether render() would leave everything as it is and return value, which it last returned: it has settled at its
	/// sustain (whose smoothing moves in steps of 512), or it's off
	[[nodiscard]] bool isHolding(int32_t value, uint32_t sustain) const {
		if (state == EnvelopeStage::OFF) {
			return value == INT32_MIN;
		}
		return state == EnvelopeStage::SUSTAIN && sustain != 0 && !ignoredNoteOff && !owesCurve
		       && sustain - static_cast<uint32_t>(smoothedSustain) < 512u && lastValue == smoothedSustain
		       && static_cast<uint32_t>(value) == (static_cast<uint32_t>(lastValue) - 1073741824u) << 1;
	}
	/// For a decay nobody is listening to: all render() does but looking up the curve, left for settle() to do if the
	/// value is wanted after all. False, and nothing done, in any other stage
	bool decayUnheard(uint32_t numSamples, uint32_t decay, uint32_t sustain);
	/// Do what decayUnheard() left. Returns lastValue
	int32_t settle();
	void unconditionalRelease(EnvelopeStage typeOfRelease = EnvelopeStage::RELEASE,
	                          uint32_t newFastReleaseIncrement = SOFT_CULL_INCREMENT);
	void unconditionalOff();
	void resumeAttack(int32_t oldLastValue);
	void resetTimeEntered();

private:
	void setState(EnvelopeStage newState);
	int32_t smoothedSustain{0};
	uint32_t curvePos{0};  ///< Where lastValue is still to be looked up, if
	bool owesCurve{false}; ///< it is
};
