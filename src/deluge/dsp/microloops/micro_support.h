/*
 * Copyright © 2026 thisisbribery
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

// The few small DSP helpers the micro-loop engine uses, after Emilie Gillet's stmlib (MIT): the state-variable
// filter, a soft clip, a one-pole smoother, a constrain and an LCG random source.

#pragma once

#include <cmath>
#include <cstdint>

namespace deluge::dsp::microloops {

#define MICRO_CONSTRAIN(var, lo, hi)                                                                                   \
	if ((var) < (lo)) {                                                                                                \
		(var) = (lo);                                                                                                  \
	}                                                                                                                  \
	else if ((var) > (hi)) {                                                                                           \
		(var) = (hi);                                                                                                  \
	}
#define MICRO_ONE_POLE(out, in, coefficient) (out) += (coefficient) * ((in) - (out))

inline float SoftClip(float x) {
	if (x < -3.0f) {
		return -1.0f;
	}
	if (x > 3.0f) {
		return 1.0f;
	}
	return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

inline float SemitonesToRatio(float semitones) {
	return std::exp2(semitones * (1.0f / 12.0f));
}

struct Random {
	static inline uint32_t state = 0x21;
	static uint32_t GetWord() {
		state = state * 1664525u + 1013904223u;
		return state;
	}
	static float GetFloat() { return static_cast<float>(GetWord()) / 4294967296.0f; }
};

enum FilterMode {
	FILTER_MODE_LOW_PASS,
	FILTER_MODE_BAND_PASS,
	FILTER_MODE_BAND_PASS_NORMALIZED,
	FILTER_MODE_HIGH_PASS,
};

enum FrequencyApproximation {
	FREQUENCY_EXACT,
	FREQUENCY_FAST,
};

/// Trapezoidal state-variable filter. f is the cutoff over the sample rate.
class Svf {
public:
	void Init() {
		set_f_q<FREQUENCY_FAST>(0.01f, 100.0f);
		state_1_ = state_2_ = 0.0f;
	}

	/// Take another filter's coefficients (not its state)
	void set(const Svf& other) {
		g_ = other.g_;
		r_ = other.r_;
		h_ = other.h_;
	}

	template <FrequencyApproximation approximation>
	void set_f_q(float f, float resonance) {
		g_ = tan<approximation>(f);
		r_ = 1.0f / resonance;
		h_ = 1.0f / (1.0f + r_ * g_ + g_ * g_);
	}

	template <FilterMode mode>
	float Process(float in) {
		const float hp = (in - r_ * state_1_ - g_ * state_1_ - state_2_) * h_;
		const float bp = g_ * hp + state_1_;
		state_1_ = g_ * hp + bp;
		const float lp = g_ * bp + state_2_;
		state_2_ = g_ * bp + lp;
		if constexpr (mode == FILTER_MODE_LOW_PASS) {
			return lp;
		}
		else if constexpr (mode == FILTER_MODE_BAND_PASS) {
			return bp;
		}
		else if constexpr (mode == FILTER_MODE_BAND_PASS_NORMALIZED) {
			return bp * r_;
		}
		else {
			return hp;
		}
	}

private:
	template <FrequencyApproximation approximation>
	static float tan(float f) {
		constexpr float kPi = 3.14159265358979f;
		if constexpr (approximation == FREQUENCY_EXACT) {
			return std::tan(kPi * (f < 0.497f ? f : 0.497f));
		}
		else {
			// Fitted for 16 Hz .. 16 kHz
			constexpr float a = 3.260e-01f * kPi * kPi * kPi;
			constexpr float b = 1.823e-01f * kPi * kPi * kPi * kPi * kPi;
			const float f2 = f * f;
			return f * (kPi + f2 * (a + b * f2));
		}
	}

	float g_ = 0.f;
	float r_ = 0.f;
	float h_ = 0.f;
	float state_1_ = 0.f;
	float state_2_ = 0.f;
};

} // namespace deluge::dsp::microloops
