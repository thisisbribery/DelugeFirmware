/*
 * Copyright (c) 2026 thisisbribery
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

// CHIP: one osc that plays the voices of the old sound chips, after the families of 8-bit computer and console sound,
// with the tracker tricks that make them chiptune (frame-rate arps and drum macros, stepped volume).
//
// MODEL picks the chip family. Each has its own list of waves, all 12-bit and stepped like the real thing:
// - COMBO (a SID-style chip): TRI SAW T&S P&T PULS P&S PTS RING NOIS. The combined waves are the 8580's own, sampled
//   from a real chip by reSID (Dag Lem). Noise is its 23-bit shift register, clocked by the osc so it has pitch.
// - STEP (an NES-style APU): the 4-bit stepped triangle, the pulse in three duties, long noise and the 93-step metallic
//   short noise.
// - WAVE (Game Boy and wavetable-chip style): eight 4-bit, 32-step waves, plus long noise and 7-bit periodic noise.
// - POLY (an Atari POKEY-style chip): a square gated by the chip's 4, 5, 9 and 17-bit polynomial counters. Which bits
//   land on each edge depends on the pitch, as on the chip, so the timbre jumps about across the keyboard.
// - BUZZ (an AY-3-8910-style chip): the square, the envelope run at audio rate as a 16-step log-volume saw or
//   triangle (the "buzzer"), the square gating that saw, and noise.
//
// The controls ride on params a plain square leaves idle, so they are modulatable, automatable and on the pads:
// - WAVE is the osc's WAVE INDEX: steps through the model's waves.
// - DUTY is the osc's PULSE WIDTH: the pulse's width (STEP: 50, 25, 12.5%).
// - SYNC is the osc's FEEDBACK: a second, hidden osc at 1x (off) to 8x the pitch, hard synced to the note's (RING is
//   ring modulated by it instead, the SID way).
// Menu settings: MODEL, MACRO (frame arps OCT 5TH POW MAJ MIN SUS MAJ7 MIN7 DIM, and the drum macros KICK SNAR ZAP),
// SPEED (the frame rate: 25, 50, 60 or 100 Hz) and VOL STEPS (the voice's level, envelope and all, steps once a frame,
// 1.5 dB at a time: done by the voice, with stepLevel() and frameEndsWithin()).
//
// Anti-aliasing: every wave is box filtered exactly. The stepped ones from a running sum of the wave (first-order
// antiderivative anti-aliasing), so a stepped wave costs one table read a sample whatever its step count. The plain
// saw, triangle and pulse are straight lines, put right on the samples a step or corner falls in. Noise and the POLY
// counters are box filtered at their clock edges. All in whole numbers, and what follows from the settings is only
// worked out when they move.

#pragma once

#include <cstdint>

namespace deluge::dsp {

class Chip {
public:
	enum class Model : uint8_t { COMBO, STEP, WAVE, POLY, BUZZ };
	static constexpr int32_t kNumModels = 5;

	enum class Macro : uint8_t { OFF, OCT, FIFTH, POWER, MAJOR, MINOR, SUS, MAJ7, MIN7, DIM, KICK, SNARE, ZAP };
	static constexpr int32_t kNumMacros = 13;

	/// SPEED: the frame rate, 0 to 50, 6.25 Hz (a slow arp you can count) to 400 Hz (a buzzing chord), an octave every
	/// 8 1/3. 25 is 50 Hz, the old home computers' and consoles' frame
	static constexpr int32_t kMaxSpeed = 50;
	static constexpr int32_t kDefaultSpeed = 25;
	static float speedHz(int32_t speed);

	static constexpr int32_t kMaxWaves = 10;

	struct Settings {
		uint32_t phaseIncrement; ///< The note's
		int32_t waveIndex;       ///< The osc's WAVE INDEX final value, -2^30 to 2^30: WAVE
		uint32_t pulseWidth;     ///< As the stock oscs get it (the PULSE WIDTH final value << 1): DUTY
		int32_t sync;            ///< The osc's FEEDBACK final value: SYNC
		Model model;
		Macro macro;
		uint8_t speed; ///< 0 to kMaxSpeed
	};

	/// How many waves a model has
	static int32_t numWaves(Model model);
	/// The wave a WAVE INDEX final value picks
	static int32_t waveFor(Model model, int32_t waveIndex);
	/// A wave's name: 4 characters (7SEG) or longer (OLED)
	static const char* waveName(Model model, int32_t wave, bool oled);
	/// The SYNC osc's pitch ratio for a FEEDBACK final value: 1 (off) to 8
	static float syncRatio(int32_t sync);

	/// Build the running-sum tables (in SDRAM). Done once at boot; safe to call again
	static void initTables();

	/// Start a note: the osc at retriggerPhase, or (0xFFFFFFFF) a random phase. The noise, the macro and the volume
	/// steps start over
	void start(uint32_t retriggerPhase);

	/// Render numSamples. With applyAmplitude, adds the wave at the stock SAW's level (a full-scale wave at
	/// amplitude / 2) times the amplitude, which slides by amplitudeIncrement each sample. Without (ring mod), writes
	/// it at a fixed level, about 2^29 for a full wave
	void render(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
	            int32_t amplitudeIncrement, bool applyAmplitude);

	/// VOL STEPS: whether a frame ends in the next numSamples (or none has started)
	[[nodiscard]] bool frameEndsWithin(int32_t numSamples) const { return frameLeft_ <= numSamples; }
	/// VOL STEPS: a level (positive) to the nearest quarter octave, 1.5 dB
	static int32_t stepLevel(int32_t level);

private:
	uint32_t phase_;
	uint32_t lfsr_;       ///< The noise's shift register
	uint32_t poly17_;     ///< POLY's 17-bit counter
	uint32_t clockFrac_;  ///< Noise and POLY: how far into the current clock, 1 = 2^28
	uint16_t noiseValue_; ///< Noise and POLY: the output now, 0 to 4095
	uint16_t frameLeft_;  ///< Samples left in this frame (0: not started)
	uint16_t pos4_;       ///< POLY's 4, 5 and 9-bit counters' places
	uint16_t pos5_;
	uint16_t pos9_;
	uint8_t step_; ///< The macro's step
	uint8_t pokeyOut_;

	/// What the settings come to, worked out when one of them (or the macro's step) moves
	struct Plan {
		uint32_t phaseIncrement, pulseWidth; ///< What it was worked out for
		int32_t waveIndex, sync;
		uint32_t mode; ///< The model, macro and step, and a bit to say there is a plan

		// All but the pitch
		const void* wave;     ///< The WaveDef playing
		float transpose;      ///< The macro's step, as a ratio
		uint32_t wantedRatio; ///< The SYNC osc's, 1 = 2^28
		uint32_t pulseStart;  ///< The pulse is high from here to the end of the cycle
		int32_t middle;       ///< The wave's mean, at its level
		// The pitch
		uint32_t increment;  ///< The note's, after the macro
		uint32_t synced;     ///< The SYNC osc's
		uint32_t ratio16;    ///< Its ratio, held under Nyquist (65536: off)
		uint32_t reciprocal; ///< 2^62 over a sample's worth of phase (noise and POLY: of clocks), shifted up to bit 31
		uint32_t scale;      ///< The table waves: takes a sample's change in the integral to a level
		uint32_t clocks;     ///< Noise and POLY: clocks a sample, 1 = 2^28
		uint16_t d4, d5, d9; ///< POLY: how far each counter goes in a clock
	};
	Plan plan_;
	void planWave(const Settings& settings, uint32_t mode);
	void planPitch(uint32_t phaseIncrement);
	void renderNoise(int32_t* y, int32_t n);
	uint32_t clockNoise(uint32_t kind);
	uint32_t clockPoly(uint32_t kind);
};

} // namespace deluge::dsp
