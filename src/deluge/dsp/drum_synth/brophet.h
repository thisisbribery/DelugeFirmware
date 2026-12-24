/*
 * BROPHET: the voice of Pro-54, Cmajor's port of Native Instruments' Pro-53, as a Deluge synth engine.
 *
 * Portions Copyright (C) 2024 Cmajor Software Ltd (Pro-54, GPL-3.0), originally Native Instruments' Pro-53.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: one voice's oscillators, poly mod and mixer, with the Deluge's own envelopes, LFOs,
 * glide, unison and filters around it (the filter itself is dsp/filter/brophet.h, in the Deluge's filter list). Not
 * affiliated with or endorsed by Native Instruments, Cmajor Software or Sequential.
 */

#pragma once

#include <array>
#include <cstdint>

namespace deluge::dsp::drum_synth::brophet {

/// Osc A's waves
enum class WaveA : uint8_t { SAW, PULSE, BOTH, NUM };
/// Osc B's waves, as its three buttons combine
enum class WaveB : uint8_t { SAW, TRIANGLE, PULSE, SAW_TRIANGLE, SAW_PULSE, TRIANGLE_PULSE, ALL, NUM };
/// Where poly mod goes: osc A's frequency, its pulse width, or both (the filter is the Deluge's, reached by cables)
enum class PolyModDest : uint8_t { FREQ_A, PW_A, BOTH, NUM };

/// Everything a render needs, worked out when a control moves. Levels: a full saw's 1 is 2^27.
struct Settings {
	int32_t sawA, pulseA;       ///< Osc A in the mix
	int32_t sawB, pulseB, triB; ///< Osc B
	int32_t noise;
	uint32_t pwA, pwB;             ///< Pulse widths as phases, 0 being half
	float pmB;                     ///< Poly mod from osc B, 0 to 3.09
	float pmEnv;                   ///< and from the envelope, 0 to 26
	float semitonesB;              ///< Osc B against osc A (or middle C when not on the keys), its low range included
	bool pmFreq, pmWidth;          ///< Where poly mod goes
	bool isSawB, isPulseB, isTriB; ///< Osc B's waves, as poly mod hears them
	bool sync;                     ///< Osc A synced to osc B
	bool keysB;                    ///< Osc B follows the keys
	// What osc B bending osc A needs
	int32_t depthB;    ///< pmB, for the loop: negative if osc B is only a pulse or triangle, as poly mod hears those
	float middleB;     ///< Where osc B's middle bends to
	int32_t mixB;      ///< Osc B's level x 2
	uint32_t steadyTo; ///< Osc A pitches that can't be bent up to half the sample rate
};
Settings settingsFor(WaveA waveA, WaveB waveB, PolyModDest dest, bool sync, bool keysB, float mixA, float mixB,
                     float noise, float pmEnv, float pmB, float pwA, float pwB, float semitonesB);

/// One voice's running state. All zeros, then trigger(), is a valid start.
struct Voice {
	Settings settings;
	std::array<int32_t, 9> rawControls; ///< What settings were worked out from
	uint32_t rawSwitches;
	uint32_t phaseA, phaseB; ///< A cycle is 2^32, Pro-54's -1 to 1 being the phase as a signed 32 bit number
	uint32_t baseFor;        ///< The pitch incA and incB are for
	int32_t pitchAge;        ///< Samples since
	uint32_t incA, incB;
	uint32_t recipA, recipB; ///< 2^62 / (inc << its leading zeros)
	uint32_t recipAFor;
	uint32_t pwA, pwB; ///< Where the last buffer ended, to ramp from
	std::array<int32_t, 5> levels;
	int32_t noiseLevel;
	int32_t tail;               ///< The second half of an edge on the last buffer's last sample
	int32_t tailSaw, tailPulse; ///< The same for osc B on its own, as poly mod hears it
	int32_t last;               ///< The mix's last sample
	std::array<uint32_t, 4> seeds;
	float ratioA, ratioB, driftB; ///< This note's analog detune
	float pmEnvRnd;               ///< This note's poly mod envelope depth, about 1
	bool settled;                 ///< settings hold
	bool still;                   ///< Levels have got to settings
	bool started;                 ///< The ramps have somewhere to start from
};

/// A new note: fresh drift (analog, 0 to 1, as Pro-53's knob), random phases. seed varies per note.
void trigger(Voice& v, float analog, uint32_t seed);

/// The controls moved
void useSettings(Voice& v, const Settings& s);

/// Add n samples (up to 128) to out: a full saw is the amplitude, which moves by amplitudeIncrement a sample.
/// baseIncrement is the Deluge's pitch for osc A (a cycle being 2^32), env the poly mod envelope (the Deluge's
/// envelope 2), 0 to 1.
void render(Voice& v, uint32_t baseIncrement, float env, int32_t* out, int32_t n, int32_t amplitude,
            int32_t amplitudeIncrement);

} // namespace deluge::dsp::drum_synth::brophet
