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

#pragma once

#include "modulation/automation/auto_param.h"
#include "modulation/params/param_descriptor.h"
#include "util/fixedpoint.h"
#include <array>
#include <cstdint>

class Sound;
class ParamManagerForTimeline;
class InstrumentClip;

enum class Polarity : uint8_t {
	UNIPOLAR = 0,
	BIPOLAR = 1,
};

Polarity stringToPolarity(std::string_view string);
std::string_view polarityToString(Polarity polarity);
std::string_view polarityToStringShort(const Polarity polarity);

/// Range adjustments for the cables of the Sound being patched right now (Patcher writes entry i for the i-th
/// range-adjusting Destination). The last entry is the neutral value, for cables nothing adjusts the range of.
/// A cable keeps an index into this table instead of a pointer: PatchCable 32 -> 28 bytes, so a PatchCableSet
/// (32 cables) is 928 bytes and fits a 1 KB allocator slot instead of a 2 KB one (Bribes fast-RAM trim).
constexpr int32_t kNeutralRangeAdjustmentValue = 536870912;
constexpr uint8_t kNeutralRangeAdjustmentIndex = kMaxNumPatchCables;
extern std::array<int32_t, kMaxNumPatchCables + 1> rangeFinalValues;

class PatchCable {
public:
	PatchCable() = default;
	void setDefaultPolarity();
	static bool hasPolarity(PatchSource source);
	static Polarity getDefaultPolarity(PatchSource source);
	void setup(PatchSource newFrom, uint8_t newTo, int32_t newAmount);
	bool isActive();
	void initAmount(int32_t value);
	void makeUnusable();
	/// @brief Converts a patch cable source to the correct polarity.
	/// The source is required because some sources are stored unipolar
	int32_t toPolarity(int32_t value) {
		// aftertouch is stored unipolar, all others are stored bipolar
		if (from == PatchSource::AFTERTOUCH) {
			if (polarity == Polarity::UNIPOLAR) {
				return value;
			}
			return (value - (std::numeric_limits<int32_t>::max() / 2)) * 2; // Convert from unipolar to bipolar
		}
		// Because unipolar mod wheel and bipolar MPE y share the same mod source we can't convert :(
		if (from == PatchSource::Y || polarity == Polarity::BIPOLAR) {
			return value;
		}
		return (value / 2) + (std::numeric_limits<int32_t>::max() / 2); // Convert from bipolar to unipolar
	}
	[[gnu::always_inline]] [[nodiscard]] int32_t applyRangeAdjustment(int32_t value) const {
		int32_t small = multiply_32x32_rshift32(value, rangeFinalValues[this->rangeAdjustmentIndex]);
		return signed_saturate<32 - 5>(small) << 3; // Not sure if these limits are as wide as they could be...
	}

	PatchSource from{PatchSource::NONE};
	Polarity polarity{Polarity::BIPOLAR};
	uint8_t rangeAdjustmentIndex = kNeutralRangeAdjustmentIndex; // into rangeFinalValues; set by setupPatching()
	ParamDescriptor destinationParamDescriptor;
	AutoParam param; // Amounts have to be within +1073741824 and -1073741824
};

static_assert(sizeof(PatchCable) == 28, "PatchCable grew: PatchCableSet must stay <= 1016 bytes (1 KB slot)");
