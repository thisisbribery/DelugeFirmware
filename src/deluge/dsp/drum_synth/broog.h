/*
 * BROOG: a 1970s three oscillator monosynth's voice as a Deluge synth engine, after Idle Foundry's CA-72.
 *
 * Portions Copyright (C) 2026 Idle Foundry Ltd. (CA-72, GPL-3.0-or-later): the waveforms' shapes, levels and duty
 * cycles, the oscillators' ranges and frequency laws, the mixer's channel law, the noise's bands and the modulation's
 * depths, all from its light voice (crates/ca72/src/light.rs), which fits them to its circuit model of the instrument.
 * Deluge integration and the Bribe mods (sync, 3 > 1 FM, slop) Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: three band-limited oscillators, noise and the modulation section at 1x, in float, with
 * the Deluge's own envelopes, glide, LFOs and the BROOG ladder (dsp/filter/broog.h, in the Deluge's filter list)
 * around it. Not affiliated with or endorsed by Idle Foundry or Moog Music.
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
	std::array<float, kMaxSamples> octaves;
	int32_t numSamples = 0; ///< 0 = nothing waiting
};
extern FilterFm filterFm;

/// Everything a render needs, worked out from the patch and controls once per buffer
struct Settings {
	std::array<Wave, 3> wave;
	std::array<float, 3> semitones; ///< Each oscillator from the key: range, FREQUENCY (2 and 3), as the laws
	std::array<float, 3> gain;      ///< Each oscillator's mixer channel
	float noise;                    ///< Noise channel
	bool pink;                      ///< The noise switch on pink
	bool osc3Keys;                  ///< OSC 3 CONTROL: oscillator 3 follows the keys
	float osc3FreeSemis;            ///< With it off: oscillator 3's pitch from A4, semitones
	bool oscMod;                    ///< OSCILLATOR MODULATION switch
	bool filterMod;                 ///< FILTER MODULATION switch
	float modMix;                   ///< MODULATION MIX, 0 = oscillator 3, 1 = noise
	float modDepth;                 ///< The wheel's depth, 0 to 1, after its law
	bool sync;                      ///< Bribe mod: oscillator 2 hard synced to oscillator 1
	float fm;                       ///< Bribe mod: oscillator 3 frequency modulating oscillator 1 (linear), 0 to 1
};

/// One oscillator's running state
struct Osc {
	uint32_t phase;
	float drift;  ///< Slop's slow wander, semitones
	float detune; ///< Slop's fixed offset for this note, semitones
};

/// One voice's running state. All zeros, then trigger(), is a valid start.
struct Voice {
	std::array<Osc, 3> osc;
	std::array<float, 3> gain; ///< Where the last buffer ended, to ramp from
	float noiseGain;
	float osc3;     ///< Oscillator 3's last sample (the modulation's source)
	float syncHeld; ///< With sync on, oscillator 2's sample waiting to be heard (it plays a sample late)
	float hp;       ///< The output's coupling (13 Hz)
	std::array<float, 3> pink;
	float red;
	float band; ///< The noise's band limiting (low pass)
	float bandHp;
	float slop;
	uint32_t seed;
	bool started;
};

/// A new note. slop (0 to 1) spreads each oscillator's tuning and lets it wander as real ones do; seed varies per note.
void trigger(Voice& v, float slop, uint32_t seed);

/// Render n samples into out (overwriting), a full sawtooth at VOLUME 10 being 1. baseIncrement is the Deluge's pitch
/// for the note, a cycle being 2^32. fm, when not null, takes the filter's modulation (octaves a sample) while FILTER
/// MOD is on and the wheel forward; it is left alone otherwise.
void render(Voice& v, const Settings& s, uint32_t baseIncrement, float* out, int32_t n, float* fm);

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
