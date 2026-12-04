/*
 * Copyright © 2026 Synthstrom Audible Limited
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

#include "hid/led/pad_smiley.h"
#include "definitions_cxx.hpp"
#include "gui/ui/ui.h"
#include "gui/ui_timer_manager.h"
#include "hid/led/pad_leds.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace deluge::hid::pad_smiley {

namespace {

constexpr int32_t kFrameMs = 33;

/// The face, top row first: # = face, o = eyes and mouth (dark), . = outside
constexpr std::array<const char*, 8> kFace{{
    "..####..",
    ".######.",
    "##o##o##",
    "########",
    "#o####o#",
    "##oooo##",
    ".######.",
    "..####..",
}};
/// Where the face sits on the 16 x 8 grid
constexpr int32_t kFaceLeft = 4;
constexpr float kCentreX = 7.5f;
constexpr float kCentreY = 3.5f;

constexpr float kPink[3] = {255.f, 25.f, 150.f};
constexpr float kPurple[3] = {130.f, 0.f, 255.f};

/// Boot: fade in, hold, explode
constexpr int32_t kBootFadeEnd = 10;
constexpr int32_t kBootHoldEnd = 22;
constexpr int32_t kBootExplodeEnd = 46;

/// Loop: fade in once, then hold, explode, rest apart, drift back, over and over. Slow and dim.
constexpr int32_t kLoopFade = 30;
constexpr int32_t kLoopHold = 45;
constexpr int32_t kLoopExplode = 36;
constexpr int32_t kLoopApart = 20;
constexpr int32_t kLoopReturn = 60;
constexpr int32_t kLoopCycle = kLoopHold + kLoopExplode + kLoopApart + kLoopReturn;
constexpr float kLoopBrightness = 0.35f;

enum class Mode : uint8_t { OFF, BOOT, LOOP };

Mode mode = Mode::OFF;
int32_t frame = 0;
bool waitingForRelease = false;
RGB pixels[kDisplayHeight][kDisplayWidth];

/// A repeatable 0-1 number per particle, so each one always flies the same way
float hash01(uint32_t i, uint32_t salt) {
	uint32_t h = i * 2654435761u + salt * 40503u;
	h ^= h >> 15;
	h *= 2246822519u;
	h ^= h >> 13;
	return static_cast<float>(h & 0xFFFF) * (1.f / 65535.f);
}

/// Where the animation is: p 0 = the face, 1 = blown apart; b = overall brightness
void progress(float& p, float& b) {
	if (mode == Mode::BOOT) {
		if (frame < kBootFadeEnd) {
			p = 0.f;
			b = static_cast<float>(frame) / kBootFadeEnd;
		}
		else if (frame < kBootHoldEnd) {
			p = 0.f;
			b = 1.f;
		}
		else {
			p = static_cast<float>(frame - kBootHoldEnd) / (kBootExplodeEnd - kBootHoldEnd);
			b = 1.f;
		}
		return;
	}
	b = kLoopBrightness;
	if (frame < kLoopFade) {
		p = 0.f;
		b *= static_cast<float>(frame) / kLoopFade;
		return;
	}
	int32_t c = (frame - kLoopFade) % kLoopCycle;
	if (c < kLoopHold) {
		p = 0.f;
		return;
	}
	c -= kLoopHold;
	if (c < kLoopExplode) {
		p = static_cast<float>(c) / kLoopExplode;
		return;
	}
	c -= kLoopExplode;
	if (c < kLoopApart) {
		p = 1.f;
		return;
	}
	c -= kLoopApart;
	// Drifting back: the explosion run backwards, slower
	p = 1.f - static_cast<float>(c) / kLoopReturn;
}

void draw() {
	float p;
	float b;
	progress(p, b);
	p = std::clamp(p, 0.f, 1.f);

	std::array<std::array<std::array<float, 3>, kDisplayWidth>, kDisplayHeight> acc{};

	// Fast out, easing to a stop
	const float travel = 1.f - (1.f - p) * (1.f - p);
	const float mix = std::min(p * 1.6f, 1.f);
	const float fade = b * std::pow(1.f - p, 1.3f);
	float colour[3];
	for (int32_t k = 0; k < 3; k++) {
		colour[k] = (kPink[k] + (kPurple[k] - kPink[k]) * mix) * fade;
	}

	uint32_t index = 0;
	for (int32_t row = 0; row < 8; row++) {
		for (int32_t col = 0; col < 8; col++) {
			if (kFace[row][col] != '#') {
				continue;
			}
			const float x0 = static_cast<float>(kFaceLeft + col);
			const float y0 = static_cast<float>(7 - row); // pad row 0 is the bottom
			float x = x0;
			float y = y0;
			if (p > 0.f) {
				const float angle = std::atan2(y0 - kCentreY, x0 - kCentreX) + (hash01(index, 1) - 0.5f);
				const float distance = 14.f * (0.7f + 0.6f * hash01(index, 2)) * travel;
				x += std::cos(angle) * distance;
				y += std::sin(angle) * distance;
			}
			index++;

			// Spread over the four nearest pads, so the debris moves smoothly
			const float fx = std::floor(x);
			const float fy = std::floor(y);
			const float ax = x - fx;
			const float ay = y - fy;
			const int32_t ix = static_cast<int32_t>(fx);
			const int32_t iy = static_cast<int32_t>(fy);
			const float weight[2][2] = {{(1.f - ax) * (1.f - ay), ax * (1.f - ay)}, {(1.f - ax) * ay, ax * ay}};
			for (int32_t dy = 0; dy < 2; dy++) {
				for (int32_t dx = 0; dx < 2; dx++) {
					const int32_t px = ix + dx;
					const int32_t py = iy + dy;
					if (px < 0 || px >= kDisplayWidth || py < 0 || py >= kDisplayHeight) {
						continue;
					}
					for (int32_t k = 0; k < 3; k++) {
						acc[py][px][k] += colour[k] * weight[dy][dx];
					}
				}
			}
		}
	}

	for (int32_t y = 0; y < kDisplayHeight; y++) {
		for (int32_t x = 0; x < kDisplayWidth; x++) {
			auto channel = [&](int32_t k) { return static_cast<uint8_t>(std::min(acc[y][x][k], 255.f)); };
			pixels[y][x] = RGB(channel(0), channel(1), channel(2));
		}
	}
}

void begin(Mode newMode) {
	mode = newMode;
	frame = 0;
	draw();
	PadLEDs::sendOutMainPadColours();
	PadLEDs::sendOutSidebarColours();
	uiTimerManager.setTimer(TimerName::PAD_SMILEY, kFrameMs);
}

} // namespace

void startBoot() {
	begin(Mode::BOOT);
}

void startLoop() {
	if (mode == Mode::OFF) {
		begin(Mode::LOOP);
	}
}

void stop() {
	if (mode == Mode::OFF) {
		return;
	}
	mode = Mode::OFF;
	uiTimerManager.unsetTimer(TimerName::PAD_SMILEY);
	// The UIs kept drawing into the image underneath: ask for a fresh render and send what's there now
	renderingNeededRegardlessOfUI();
	PadLEDs::sendOutMainPadColours();
	PadLEDs::sendOutSidebarColours();
}

bool active() {
	return mode != Mode::OFF;
}

RGB pixel(int32_t x, int32_t y) {
	if (x < 0 || x >= kDisplayWidth || y < 0 || y >= kDisplayHeight) {
		return RGB(0, 0, 0);
	}
	return pixels[y][x];
}

void timerEvent() {
	if (mode == Mode::OFF) {
		return;
	}
	frame++;
	if (mode == Mode::BOOT && frame >= kBootExplodeEnd) {
		stop();
		return;
	}
	if (mode == Mode::LOOP && frame >= kLoopFade + 1000 * kLoopCycle) {
		frame = kLoopFade; // keep the count small, at the top of a cycle
	}
	draw();
	PadLEDs::sendOutMainPadColours();
	PadLEDs::sendOutSidebarColours();
	uiTimerManager.setTimer(TimerName::PAD_SMILEY, kFrameMs);
}

bool takeInput(bool press) {
	if (mode != Mode::OFF) {
		stop();
		waitingForRelease = press;
		return true;
	}
	if (waitingForRelease) {
		if (!press) {
			waitingForRelease = false;
		}
		return true;
	}
	return false;
}

void noPressesHappening() {
	waitingForRelease = false;
}

} // namespace deluge::hid::pad_smiley
