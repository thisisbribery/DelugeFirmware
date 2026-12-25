/*
 * BROOG: a 1970s three oscillator monosynth's voice as a Deluge synth engine, after Idle Foundry's CA-72.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later): the waveforms' shapes, levels and duty
 * cycles, the oscillators' ranges and frequency laws, the mixer's channel law, the noise's bands and the modulation's
 * depths, all from its light voice (crates/ca72/src/light.rs), which fits them to its circuit model of the instrument.
 * Deluge integration and the Bribe mods (sync, 3 > 1 FM, slop) Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: three band-limited oscillators, noise and the modulation section at 1x, with the Deluge's
 * own envelopes, glide, LFOs and the BROOG ladder (dsp/filter/broog.h, in the Deluge's filter list) around it. Not
 * affiliated with or endorsed by Idle Foundry or Moog Music.
 */

#pragma once

#include <array>
#include <cstdint>

namespace deluge::dsp::drum_synth::broog {

/// The waveform switch. Oscillators 1 and 2 have the shark tooth where oscillator 3 has the reverse sawtooth.
enum class Wave : uint8_t { TRIANGLE, SHARK, SAW, SQUARE, WIDE, NARROW, NUM };

/// The range switch: LO is about seven octaves below 8', the rest as their footages
enum class Range : uint8_t { LO, R32, R16, R8, R4, R2, NUM };

/// The audio-rate modulation the voice hands its ladder (oscillator 3 and noise through the wheel, FILTER MOD on):
/// octaves added to the cutoff, a sample at a time. One voice renders and filters before the next, so one buffer
/// serves them all; the first unison part to render fills it, the ladder empties it.
struct FilterFm {
	static constexpr int32_t kMaxSamples = 128;
	alignas(16) std::array<float, kMaxSamples + 4> octaves;
	int32_t numSamples = 0; ///< 0 = nothing waiting
	bool held = false;      ///< The modulation is slow: the first is for the whole buffer
	bool coarse = false;    ///< One for every four samples, their mean (and the last twice)
	bool slower = false;    ///< and every eight would do
};
extern FilterFm filterFm;

/// The patch's switches, in the patch's order (Patch::BROOG_WAVE1 on)
struct Switches {
	uint8_t wave[3];
	uint8_t range[3];
	uint8_t osc3Keys; ///< OSC 3 CONTROL: oscillator 3 follows the keys
	uint8_t oscMod;
	uint8_t filterMod;
	uint8_t pink;
	uint8_t sync; ///< Bribe mod: oscillator 2 hard synced to oscillator 1
	uint8_t decay;
	uint8_t mixOff; ///< A bit for each source switched off
};
/// The controls, in the drum controls' order (DrumControls::BROOG_OSC2_FREQ on)
enum Knob : uint8_t { OSC2_FREQ, OSC3_FREQ, MIX1, MIX2, MIX3, NOISE, MOD_MIX, MOD_AMOUNT, SLOP, FM, NUM_KNOBS };

/// One voice's settings and running state. All zeros, then trigger(), is a valid start.
struct Voice {
	struct Osc {
		uint32_t phase;
		uint32_t ratio; ///< Its pitch against the key's (or A4's), 1 = 2^29
		int32_t drift;  ///< Slop's slow wander, a share of the pitch, 1 = 2^31
		float detune;   ///< Slop's fixed offset for this note, semitones
	};
	std::array<Osc, 3> osc;

	// The settings, worked out when what they came from moves
	std::array<int32_t, NUM_KNOBS> raw; ///< The controls as they were
	Switches switches;
	bool set;   ///< The settings have been worked out
	bool plain; ///< No noise, modulation or sync: just the oscillators
	bool started;
	bool holding;  ///< It's plain and the mixer's where it's going: playHeld() will do
	uint8_t solo;  ///< Which oscillator plays alone, a sawtooth (held has its settings), or kNone
	uint8_t rough; ///< A bit for each oscillator playing its steps as they are, as stock's do when the CPU runs out
	struct Held {
		uint32_t base; ///< The pitch inc is for
		uint32_t inc;
		int32_t gain; ///< Its level, up or down, 1 = 2^31
	} held;
	static constexpr uint8_t kNone = 0xFF;
	int32_t low;    ///< The output's coupling (13 Hz): what it's taking off, 1 = 2^28
	int32_t wander; ///< How far slop's wander steps
	uint32_t turn;  ///< Which oscillator wanders next
	struct Recip {
		uint32_t inc, recip;
	};
	std::array<Recip, 3> recip; ///< One over each oscillator's increment, and the one that was for
	uint8_t mods;               ///< Unless it's plain, what is on (a bit each: OSC_MOD on)
	enum Mods : uint8_t { OSC_MOD = 1, FILTER_MOD = 2, FM_ON = 4, NOISE_MODS = 8, SYNC_ON = 16, COARSE = 32 };
	std::array<int32_t, 4> target; ///< The mixer: the oscillators and the noise, 1 = 2^28
	/// The modulation through the wheel, as octaves: its rest, and its shares of oscillator 3 and of the noise
	struct Reach {
		float rest, osc3, noise;
	};
	Reach pitch, cutoff;
	float fm; ///< Bribe mod: oscillator 3 frequency modulating oscillator 1 (linear), a share of its pitch

	std::array<int32_t, 4> gain; ///< Where the last buffer left the mixer
	int32_t osc3;                ///< Oscillator 3's last sample (the modulation's source), 1 = 2^28
	int32_t spill[2][2];         ///< What their last edges have left to add, modulated
	int32_t late;                ///< Oscillator 2's last sample while it's synced
	bool along; ///< Synced, oscillator 1 left it alone last time: late and its spill are yet to be known

	uint32_t seed;
	uint32_t white[4]; ///< The noise: four samples' generators and the last three
	int32_t tail[4];
	float poles[4], band; ///< Its pink's three poles and red's, and its band
	int32_t over[4];      ///< Those come in fours: the ones the last buffer had left,
	float overRead[4];    ///< as the modulation reads them,
	int32_t left;         ///< and how many
	int32_t noiseLow;     ///< Its high pass: what that's taking off, 1 = 2^30
};

/// A new note. slop (0 to 1) spreads each oscillator's tuning and lets it wander as real ones do; seed varies per note.
void trigger(Voice& v, float slop, uint32_t seed);

/// Render n samples (up to 128), added into out (which has room for a whole four at its end), a full sawtooth at VOLUME
/// 10 reaching the amplitude (which steps by amplitudeIncrement a sample). baseIncrement is the Deluge's pitch for the
/// note, a cycle being 2^32. switches: the patch's; raw: the ten controls. The ladder's modulation goes in filterFm
/// while FILTER MOD is on and the wheel forward. (In the order Voice::renderBroog() is given them, so it can jump
/// here.)
void play(Voice& v, const uint8_t* switches, const int32_t* raw, int32_t* out, int32_t n, uint32_t baseIncrement,
          int32_t amplitude, int32_t amplitudeIncrement);
/// The same for a voice that's holding: a short way for as long as nothing moves
void playHeld(Voice& v, const uint8_t* switches, const int32_t* raw, int32_t* out, int32_t n, uint32_t baseIncrement,
              int32_t amplitude, int32_t amplitudeIncrement);

/// A mixer VOLUME knob (0 to 1) as its channel's gain for a waveform, the loaded pots' law
float channel(float volume, Wave wave);
/// The noise channel
float noiseChannel(float volume, bool pink);
/// OSC 2 / OSC 3 FREQUENCY (0 to 1, 0.5 the centre) as semitones, as the instrument's dials
float osc2Semis(float freq);
float osc3Semis(float freq);
/// OSC 3 with OSC 3 CONTROL off: semitones from A4 at FREQUENCY freq on 8'
float osc3FreeSemis(float freq);
/// The range switch as semitones from 8'
float rangeSemis(Range range);
/// The MODULATION wheel's position (0 to 1) as its depth, after the wheel's law
float wheelDepth(float wheel);

} // namespace deluge::dsp::drum_synth::broog
