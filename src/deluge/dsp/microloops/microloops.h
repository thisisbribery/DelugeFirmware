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

// Microloops: a micro-loop engine, from Bribery's Seal Eggs firmware (Seal Microloops), here as the
// OCTAVES / SHUFFLE / DRONE stutter modes. Original code.
//
// A few loop voices read a stereo ring of the recent input. Each voice plays
// a captured region over and over (REPEATS times), crossfading each cycle
// into the next (overlap), then captures fresh audio. Three algorithms:
//   OCTAVES  up to four loops at octave speeds over different lengths
//   SHUFFLE  slices of the recent past replayed in a shuffled step pattern
//   DRONE   drones: a short sample looped until it sustains, then moved
//            by a modifier (breathing length, sub-octave sweep, resonant
//            bands, or length following the input)

#pragma once

#include <cstddef>
#include <cstdint>

namespace deluge::dsp::microloops {

struct FloatFrame {
	float l;
	float r;
};
struct ShortFrame {
	int16_t l;
	int16_t r;
};

enum Algorithm {
	ALGORITHM_OCTAVES,
	ALGORITHM_SHUFFLE,
	ALGORITHM_DRONE,
};

struct Controls {
	Algorithm algorithm;
	int variation;  // 0..3 (A..D)
	float time;     // TIME, 0..1: loop length
	float repeats;  // WIDTH, 0..1: cycles per capture (top = forever);
	                // DRONE also: how long the drone rings on
	float activity; // MOD DEPTH, 0..1
	float color;    // COLOR, 0..1: bottom round, noon bell, top hard
	float overlap;  // MOD knob, 0..1
	float scatter;  // NOISE, 0..1
	float feedback; // FB, 0..1
	float hp_hz;    // 0 = off
	float lp_hz;    // >= 1e5 = off
	float spread;   // 0 = L/R (no panning), 1 = voices spread
	bool cross_feedback;
	bool reverse;
	bool hold;     // stop recording: loops keep the held audio
	bool synced;   // DELAY SYNC with a known tempo
	bool triplet;  // MOD SYNC
	float pulse;   // engine samples per clock pulse (synced only)
	bool edge;     // a clock edge or TAP this block
	int voice_cap; // load governor, 1..4
};

// `buffer` holds `frames` 16-bit stereo frames. It needn't be cleared: anything not yet written since Init/Reset
// reads as silence.
void Init(ShortFrame* buffer, size_t frames, float sample_rate);
// Forget voices and the write position (after the buffer was cleared).
void Reset();
void Process(const Controls& c, const FloatFrame* in, FloatFrame* out, size_t n);

// Debug/verification.
extern int active_heads;
extern uint32_t captures; // fresh captures (incl. SHUFFLE pools)
extern uint32_t passes;   // passes started

} // namespace deluge::dsp::microloops
