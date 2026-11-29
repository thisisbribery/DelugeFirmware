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
#pragma once

#include "dsp/reverb/base.hpp"
#include "dsp/reverb/massive_core.h"
#include "dsp/util.hpp"
#include "memory/memory_allocator_interface.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace deluge::dsp::reverb {

/// VOID, the massive delay-reverb (see massive_core.h), as a Deluge reverb model. Its lines (2.7 MB) live in SDRAM,
/// taken when the model is picked and given back when another is. If there isn't room the reverb is silent.
///
/// The usual reverb controls: ROOM SIZE = TIME (as the Digital and Mutable models name it), DAMPING = a lowpass inside
/// the loop, WIDTH, HPF = low cut, LPF = high cut. FEEDBACK, WARP, DENSITY, MOD RATE and MOD DEPTH are its own
/// (setExtra).
class Massive : public Base {
public:
	/// The model's own controls, each 0..1 as the menus store them
	struct Extra {
		float feedback = 0.6f;
		float warp = 0.3f;
		float density = 0.3f;
		float modRate = 0.566f; // 0.01 Hz * 1000^rate: 0.5 Hz
		float modDepth = 0.2f;
		bool operator==(const Extra&) const = default;
	};

	Massive() {
		memory_ = static_cast<float*>(allocLowSpeed(massive::Core::bytesNeeded()));
		if (memory_ != nullptr) {
			core_.init(memory_);
		}
	}
	~Massive() override {
		if (memory_ != nullptr) {
			delugeDealloc(memory_);
		}
	}
	Massive(const Massive&) = delete;
	Massive& operator=(const Massive&) = delete;

	[[nodiscard]] bool ready() const { return memory_ != nullptr; }

	void process(std::span<int32_t> input, std::span<StereoSample> output) override {
		if (memory_ == nullptr) {
			return;
		}
		constexpr size_t kChunk = 64;
		float in[kChunk];
		float outL[kChunk];
		float outR[kChunk];
		constexpr float kInScale = 1.f / static_cast<float>(std::numeric_limits<int32_t>::max());
		for (size_t done = 0; done < input.size(); done += kChunk) {
			const size_t n = std::min(kChunk, input.size() - done);
			for (size_t i = 0; i < n; i++) {
				in[i] = static_cast<float>(input[done + i]) * kInScale;
			}
			core_.process(in, outL, outR, n);
			for (size_t i = 0; i < n; i++) {
				StereoSample& s = output[done + i];
				s.l += multiply_32x32_rshift32_rounded(toQ31Saturating(outL[i] * kOutputGain), getPanLeft());
				s.r += multiply_32x32_rshift32_rounded(toQ31Saturating(outR[i] * kOutputGain), getPanRight());
			}
		}
	}

	/// Same output scale as the Mutable model: the send arrives small, so the wet comes back up by this much
	static constexpr float kOutputGain = 15.f * 4294967296.f;

	void setRoomSize(float value) override {
		room_ = value;
		apply();
	}
	[[nodiscard]] float getRoomSize() const override { return room_; }

	void setDamping(float value) override {
		damping_ = value;
		apply();
	}
	[[nodiscard]] float getDamping() const override { return damping_; }

	void setWidth(float value) override {
		width_ = value;
		apply();
	}
	[[nodiscard]] float getWidth() const override { return width_; }

	void setHPF(float f) override {
		hpf_ = f;
		apply();
	}
	[[nodiscard]] float getHPF() const override { return hpf_; }

	void setLPF(float f) override {
		lpf_ = f;
		apply();
	}
	[[nodiscard]] float getLPF() const override { return lpf_; }

	void setExtra(const Extra& e) {
		extra_ = e;
		apply();
	}

	/// ROOM SIZE as TIME in milliseconds: 1 s * size^2, 250 ms at the middle
	static float timeMs(float roomSize) {
		const float t = std::clamp(roomSize, 0.f, 1.f);
		return massive::Core::kMaxTimeMs * t * t;
	}
	static float modRateHz(float rate) { return 0.01f * std::pow(1000.f, std::clamp(rate, 0.f, 1.f)); }

private:
	void apply() {
		massive::Settings s;
		s.timeMs = timeMs(room_);
		s.feedback = extra_.feedback;
		s.warp = extra_.warp;
		s.density = extra_.density;
		s.width = width_;
		s.lowCutHz = 10.f * std::pow(200.f, std::clamp(hpf_, 0.f, 1.f));
		s.highCutHz = 200.f * std::pow(100.f, std::clamp(lpf_, 0.f, 1.f));
		s.modRateHz = modRateHz(extra_.modRate);
		s.modDepth = extra_.modDepth;
		// The Deluge's default DAMPING is 36/50; squared it stays bright, as these modes are meant to be
		s.damping = damping_ * damping_;
		if (memory_ != nullptr) {
			core_.set(s);
		}
	}

	massive::Core core_;
	float* memory_ = nullptr;
	float room_ = 0.6f;
	float damping_ = 0.f;
	float width_ = 1.f;
	float hpf_ = 0.f;
	float lpf_ = 1.f;
	Extra extra_{};
};

} // namespace deluge::dsp::reverb
