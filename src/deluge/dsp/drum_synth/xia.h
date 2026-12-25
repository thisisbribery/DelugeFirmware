/*
 * The TIA and IIA engines, shown on the Deluge as DXIA and DIIA. They were written from scratch, from the manuals
 * and published descriptions of Noise Engineering's BIA and IIA modules, first for the Model:Cycles (the XIA engine
 * set) and then ported here; they are distributed under the GPL-3.0 with the rest of this firmware.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Ported from the compiled Model:Cycles firmware they were written for (model-cycles_OS1.13_XIA_2lfo.syx), not from
 * source. The render code reproduces the original output sample for sample at its own block size and settings, and
 * is checked against an emulation of that firmware (see tests/unit/xia_tests.cpp).
 *
 */

#pragma once

#include <array>
#include <cstdint>
#include <type_traits>

namespace deluge::dsp::drum_synth::xia {

/// Both engines render in blocks of this many samples, with their settings read once per block
constexpr int32_t kBlockSize = 32;

/// Settings arrive in the formats the Model:Cycles hands its machines:
/// - knobs: 8.8 fixed point, 0 to 0x7F00 for knob values 0 to 127
/// - pitch: semitones in 16.16, 0 to 127 semitones, where 48 semitones plays MIDI note 48 (130.8 Hz at 48 kHz)

/// TIA: three sine oscillators and a fourth carrier, with three routings (the three Cycles variants)
struct TiaSettings {
	int32_t
	    variant; ///< 0: all three phase modulate the carrier. 1: a chain 1 > 2 > 3 > carrier. 2: a loop 1 > 2 > 3 > 1
	int32_t freq[3];    ///< Freq 1-3 (knobs), centre 0x4000 = unison, -24 to +24 semitones
	int32_t blendex[3]; ///< 0 to 0x7FFF: how much each oscillator is heard (0) or modulates the next (0x7FFF)
	int32_t lowPass;    ///< LPF (knob). At 0x7C00 and above the filter is off
	int32_t drive;      ///< Wavefold and saturation (knob)
	int32_t decay;      ///< Amp decay (knob). 0x7F00 holds forever
	int32_t pitch;      ///< 16.16 semitones
	int32_t punch;      ///< Non-zero: punchier decay and a soft clipper on the output
	int32_t gate;       ///< Non-zero: hold the envelope until release
	int32_t release;    ///< Non-zero once the note is released
};

/// TIA's running state. The layout follows the original's, which lets the tests compare it word for word.
struct TiaState {
	uint32_t phase[4]; ///< Oscillators 1-3, then the carrier
	int32_t feedback;  ///< Last output of oscillator 3, for variant 2
	int32_t envelope;  ///< Amp envelope, q31
	int32_t lowPass[4];
	int32_t declick; ///< Gain that fades a voice out over one block before it is retriggered
	int32_t active;
	int32_t held;
};

/// IIA: inharmonic partials (variants G and I add six of them, H chains eight phase modulated sines), a noise strike
/// on the attack, and variant I's falling pitch
struct IiaSettings {
	int32_t variant; ///< 0 = G, 1 = I, 2 = H
	int32_t weight;  ///< Weight (knob): picks the partial ratios
	int32_t alloy;   ///< Alloy (knob): partial levels (G, I) or modulation depth (H), and the strike's colour
	int32_t lowPass; ///< LPF (knob)
	int32_t drive;   ///< Wavefold and saturation (knob)
	int32_t shape;   ///< Shape (knob): partial waveform, sine to triangle to square to saw
	int32_t decay;   ///< Amp decay (knob)
	int32_t attack;  ///< Attack (knob). Below 0x4000 it sets the strike level instead
	int32_t pitch;   ///< 16.16 semitones
	int32_t punch;
	int32_t gate;
	int32_t release;
};

struct IiaState {
	uint32_t phase[8];  ///< Carrier, partials 1-6, then variant H's modulator
	int32_t envelope;   ///< Amp decay, q31
	int32_t attack;     ///< Attack ramp
	int32_t strike;     ///< Noise strike level
	int32_t pitchDrop;  ///< Variant I's pitch envelope
	uint32_t noiseSeed; ///< Strike noise generator
	int32_t lowPass[4];
	int32_t declick;
	int32_t active;
	int32_t held;
};

/// What the drive, and the low pass, come to
struct PostMade {
	int32_t lowPass; ///< The raw setting: the filter's off at 0x7C00 and above
	int32_t drive;   ///< The raw setting: the folder only runs above 0xFD
	int32_t foldGain;
	int32_t saturation; ///< Mix of the saturator, 0 = off
	int32_t offset;     ///< DC removed after saturating
};

/// What a voice's settings come to: everything but the pitch, the gate and the release. Only worked out again when they
/// change.
struct TiaMade {
	int32_t pitch;    ///< The pitch the steps below are for
	uint32_t step[4]; ///< Oscillators 1-3, then the carrier
	int32_t offset[3];
	int32_t depth[3];
	int16_t level[4];
	int32_t decay;
	PostMade post;
	uint8_t variant;
	bool punch;
	bool endless; ///< It never decays
};

struct IiaMade {
	int32_t pitch;
	uint32_t step[8];
	uint32_t ratio[8];
	int16_t level[6]; ///< -1 for a silent partial
	int16_t morph;
	int32_t depth;
	int32_t decay;
	int32_t attackStep; ///< 0 for no attack
	int32_t strikeLevel;
	int32_t strikeDecay;
	int32_t saturation; ///< 0 for none
	PostMade post;
	uint8_t region;
	uint8_t variant;
	bool punch;
};

/// How a block is played
struct Note {
	int32_t pitch; ///< 16.16 semitones
	bool trigger;  ///< Starts a note
	bool fadeOut;  ///< Ramps the block to silence, which the Cycles does to a sounding voice before it retriggers it
	bool held;     ///< The envelope waits for the release
};

/// Highest pitch the engines accept, 127 semitones in 16.16
constexpr int32_t kMaxPitch = 0x7F0000;

/// The 32-bit phase increment the engines use at 48 kHz for a pitch in 16.16 semitones
uint32_t phaseIncrement(int32_t pitch);

/// A voice as the kits play it: with the controls it was made from, so that nothing's worked out again until one moves
struct Held {
	std::array<int32_t, 14> controls;
	uint32_t phaseIncrement; ///< The note's, as the Deluge has it
	int32_t pitch;           ///< and as the engines do
	uint8_t variant;
	uint8_t punch;
	bool any; ///< It has been worked out
};
struct TiaVoice : TiaState {
	TiaMade made;
	Held from;
};
struct IiaVoice : IiaState {
	IiaMade made;
	Held from;
};

/// Clear a voice, as the Cycles does when a track switches to the engine
void reset(TiaState& state);
void reset(IiaState& state);

/// Work out what the settings come to
void prepare(TiaMade& made, const TiaSettings& settings);
void prepare(IiaMade& made, const IiaSettings& settings);

/// Render one block
void render(TiaState& state, TiaMade& made, const Note& note, int32_t* out);
void render(IiaState& state, IiaMade& made, const Note& note, int32_t* out);

/// The two of them in one, from the settings as the Cycles has them
template <class State, class Settings>
void render(State& state, const Settings& settings, bool trigger, bool fadeOut, int32_t* out) {
	std::conditional_t<std::is_same_v<State, TiaState>, TiaMade, IiaMade> made;
	prepare(made, settings);
	render(state, made, {settings.pitch, trigger, fadeOut, settings.gate && !(settings.release && !fadeOut)}, out);
}

} // namespace deluge::dsp::drum_synth::xia
