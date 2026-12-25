/*
 * TRIBE: an 808 / 909 style drum machine for the Deluge's drum synth. Eight voices (kick, snare, clap, tom, rim,
 * hat, cymbal, cowbell), each with a MORPH knob that runs cleanly from the 808's way of making that sound to the
 * 909's, and the same twelve knobs on every voice, each centred (64) on the authentic setting for wherever MORPH sits
 * and reaching well past it either way.
 *
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * New code, written from the published descriptions of the two machines' circuits (service notes, the circuit
 * analyses and papers on them, and the many clones and modules after them) and from general drum synthesis. No
 * samples: the 909's sampled hats and cymbals are made here the way the 808 makes its metal, pushed towards the 909's
 * sound. Not affiliated with or endorsed by Roland.
 */

#pragma once

#include "dsp/drum_synth/four.h"
#include "dsp/drum_synth/whole.h"
#include <array>
#include <cstdint>

namespace deluge::dsp::drum_synth::tribe {

enum class Kind : uint8_t {
	KICK,    ///< 808 bridged-T boom to 909 swept, shaped VCO with its click
	SNARE,   ///< Two tuned heads and a noise snare
	CLAP,    ///< Bursts of band passed noise and a tail
	TOM,     ///< Tom and conga: one head with its drop, overtone and skin noise
	RIM,     ///< Rim shot and clave: short, clipped ringing modes
	HAT,     ///< Six square oscillators through band and high pass filters. Closed and open are the decay.
	CYMBAL,  ///< The same metal, split into a low ringing band and a long bright one
	COWBELL, ///< Two square oscillators through a band pass, with a two stage decay
	NUM_KINDS,
};

/// The twelve knobs, the same on every voice (each voice names some of them its own way). 0 to 1 (knob / 127). Every
/// one but MORPH is centred on what the machine MORPH points at does: 64 is authentic, lower and higher go past it.
enum Knob : uint8_t {
	MORPH,       ///< 0 = the 808 way, 127 = the 909 way, everything between a clean blend
	TONE,        ///< Brightness: the panel's Tone, as each machine has it
	SWEEP,       ///< Pitch drop depth (clap: burst spacing)
	SWEEP_TIME,  ///< Pitch drop time (clap: number of bursts)
	DRIVE,       ///< Drive after the envelope, as on every drum synth engine
	ATTACK,      ///< The transient: click, stick, pulse
	NOISE,       ///< The noise layer: snappy, skin, sizzle, the clap's tail
	NOISE_TONE,  ///< Its colour
	NOISE_DECAY, ///< Its length
	DECAY,       ///< The main decay. The top holds while the note does.
	SPREAD,      ///< Tuning between the parts: heads, modes, oscillators
	CHARACTER,   ///< Each voice's own extra: fold, rattle, ring, bend, clave, ring mod, ping
	NUM_KNOBS,
};

struct Settings {
	std::array<float, NUM_KNOBS> knob{};
	float crush = 0.f;  ///< 0 to 1: sample rate and bit depth reduction, towards the 909's 6-bit cymbal ROMs
	bool punch = false; ///< A harder, shorter attack, as the Cyc engines' Punch

	bool operator==(const Settings&) const = default;
};

/// The note the clap, rim, hat, cymbal and cowbell are voiced at: they scale their whole spectrum by the note against
/// middle C. The kick, snare and tom put their body on the note itself.
inline constexpr float kReferenceHz = 261.6256f;

/// How long the voice's main decay takes to fall 60 dB, in seconds, at these settings. 1000 s where it holds.
float decaySeconds(Kind kind, const Settings& settings);

/// One voice's state between renders. Trivially constructible, so it can share memory with the other engines' state:
/// call reset() before first use.
class Voice {
public:
	void reset();
	/// Start a note on the next render
	void trigger() { pendingTrigger_ = true; }

	/// What the voice plays with from the next render on. Once at least before the first.
	void use(const Settings& settings) {
		settings_ = settings;
		moved_ = true;
	}
	/// The controls the settings last came from, for the caller to see when they've moved
	std::array<int32_t, NUM_KNOBS + 1> raw_;

	/// Make the next numSamples, a whole number of eights: q31, 1 = full scale. phaseIncrement is the note's pitch,
	/// 2^32 = one cycle per sample.
	void make(Kind kind, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples);

	[[nodiscard]] bool finished() const { return finished_; }
	/// The loudest envelope, 0 to 1. The voice ends once this falls below -60 dB.
	[[nodiscard]] float level() const { return finished_ ? 0.f : level_; }

	// State and prepared numbers, public for the voice functions in tribe.cpp; nothing else should touch them
	/// A wave made from a triangle: the gain ahead of its clamp (squaring it off) and the polynomial after (rounding
	/// it)
	struct Wave {
		float gain, c1, c3, c5;
	};

	/// A band or high pass filter: its gain, and what it takes of its last two outputs (q30)
	struct Direct {
		int32_t in, y1, y2;
	};

	/// Running state, shared by all the voices (each uses what it needs). Envelopes that feed a loop a sample at a time
	/// are q31, the ones multiplied in four at a time are floats.
	struct State {
		std::array<uint32_t, 6> phase;
		int32_t pitchFast; ///< Pitch envelopes, q31
		union {
			int32_t pitchSlow;
			float noiseEnv; ///< Metal
		};
		float env[4];  ///< Each voice's amplitude envelopes
		int32_t click; ///< Transient envelopes, q31
		union {
			int32_t clickNoise;
			float lowEnv; ///< Cymbal: the low band's
		};
		int32_t lp[2];                                ///< One-pole filter states
		int32_t low, dc;                              ///< and the cymbal's low band's and DC blocker's
		std::array<std::array<int32_t, 2>, 2> filter; ///< What's to come of two filters' last inputs and outputs, q24
		int32_t held;                                 ///< The metal's held sample, q28
		float bend;                                   ///< How far through the tom's bend, 0 to 1
		int32_t bendMul;                              ///< The bend's pitch multiplier now, q29
		int32_t bendStep;                             ///< and its step every four samples of this chunk
		int32_t burst;                                ///< Clap: bursts so far. Kick: the sub's count.
		int32_t toBurst; ///< Clap: samples to the next burst. Kick, snare: what's left of a hold.
		int32_t hold;    ///< Samples left before the main decay starts
		uint32_t rng;
		uint32_t jitter; ///< The clap's spacing noise, kept apart so each hit is the same. Metal: the grit's phase.
		float punchEnv;
		uint32_t crushPhase;
		float crushHeld;
	};
	/// An envelope's fall over one to four samples
	using Fall4 = std::array<float, 4>;

	struct KickP {
		uint32_t halfInc;         ///< Half the note's phase increment
		int32_t d1, d2;           ///< Pitch envelopes: their depths as phase increments,
		int32_t c1, c2;           ///< and their falls every four samples
		int32_t stepHold;         ///< Samples the fast one holds first
		int32_t pulse, pulseFall; ///< The click: its level (q27) and fall
		int32_t clickNoise, clickNoiseFall;
		int32_t clickLp; ///< Its low pass, q31
		Fall4 ampFall;
		int32_t holdSamples;
		float fold, foldMix;
		float even;       ///< Second harmonic
		Wave wave;        ///< Sine, triangle, on to a square
		float sub;        ///< Square sub oscillator level (the BD9's), 0 = off
		int32_t subShift; ///< Its octave: 0, 1 or 2 below
		int32_t subLp;    ///< Its low pass (the BD9's jumper, as a knob), q31
	};
	struct SnareP {
		std::array<uint32_t, 2> halfInc;
		std::array<int32_t, 2> d; ///< Pitch envelope, moving every four samples
		int32_t pc;
		Wave wave; ///< Sine to shaped triangle
		float a2;
		Fall4 fall1, fall2; ///< The heads'
		float noise;
		Fall4 noiseFall;
		int32_t noiseHold;
		Direct noiseHp;
		int32_t noiseBand; ///< Its band pass, mixed in with the resonance, against that
		Direct noiseLp;
		float gate, gateNorm; ///< The noise VCA's turn-on, and the gain that makes up for it
		float even;
		int32_t pulse, pulseFall;
	};
	struct ClapP {
		Direct bp, tailBp;
		int32_t spacing, bursts, jitter;
		float burstLevel, tail, level;
		Fall4 burstFall, tailFall, ampFall;
	};
	struct TomP {
		uint32_t halfInc;
		int32_t d, pc;
		Wave wave;
		Fall4 ampFall;
		float overtone;
		int32_t overtoneRatio; ///< q29
		Fall4 overtoneFall;
		float bendSemis, bendPerChunk;
		float noise;
		Fall4 noiseFall;
		int32_t noiseLp;
		int32_t pulse, pulseFall;
	};
	struct RimP {
		std::array<uint32_t, 3> halfInc;
		std::array<int32_t, 3> d;
		int32_t pc;
		std::array<float, 3> amp;
		std::array<Fall4, 3> fall;
		float clipGain;
		int32_t hp; ///< One-pole high pass coefficient, q31
		float noise;
		Fall4 noiseFall;
		Direct noiseHp;
	};
	struct MetalP {
		std::array<uint32_t, 6> inc;
		int32_t d, pc;              ///< Pitch drop of the whole bank: its depth (q29), and its fall every four samples
		float sums, rings;          ///< Summed squares to ring modulated pairs
		int32_t swingPos, swingNeg; ///< The VCA's gain on the positive and negative halves, q30
		bool swinging;
		float grit; ///< The 909 end's 6-bit, 32 kHz requantise
		uint32_t gritInc;
		float noise, noiseFall;
		int32_t noiseLp;
		Direct bp, hp;            ///< Hat: band then high pass. Cymbal: the low band, then the high band's high pass.
		Fall4 ampFall;            ///< Hat: the decay. Cymbal: the high band's.
		float lowFall;            ///< Cymbal: the low band's decay
		float low;                ///< and its level
		float high;               ///< Hat: the level. Cymbal: the high band's.
		float untrim;             ///< 1 over the voice's trim, which the levels have in them
		int32_t lowHp;            ///< Cymbal: the low band's high pass, q31
		float gate, gateNorm;     ///< The VCA's turn-on, and the gain that makes up for it
		int32_t pulse, pulseFall; ///< q27
	};
	struct BellP {
		std::array<uint32_t, 2> inc;
		std::array<float, 2> perInc; ///< 1 / (2 inc)
		std::array<int32_t, 2> d;    ///< Pitch envelope's depth, as phase increments
		int32_t pc;
		float shape; ///< Square to rounded triangle
		float ring;
		Direct bp;
		float fast;
		Fall4 fastFall, slowFall;
		int32_t pulse, pulseFall;
	};

	struct Prepared {
		uint32_t phaseIncrement;
		float sampleRate;
		Kind kind;
		float hz;
		float driveGain;
		float trim;       ///< The voice's level at this MORPH
		float punchCoef4; ///< Punch envelope fall over four samples
		bool driven, punch;
		uint32_t crushInc;
		float crushStep, crushInvStep;
		bool crushing;
		union {
			KickP kick;
			SnareP snare;
			ClapP clap;
			TomP tom;
			RimP rim;
			MetalP metal;
			BellP bell;
		} v;
	};

	State s_;
	Prepared p_;

private:
	void start(Kind kind, uint32_t phaseIncrement, float sampleRate);
	void prepare(Kind kind, uint32_t phaseIncrement, float sampleRate);
	[[nodiscard]] bool preparedFor(Kind kind, uint32_t phaseIncrement, float sampleRate) const {
		return prepared_ && !moved_ && p_.kind == kind && p_.phaseIncrement == phaseIncrement
		       && p_.sampleRate == sampleRate;
	}

	Settings settings_;
	uint32_t pos_; ///< Samples since the note started
	float level_;
	Kind kind_;
	bool ending_;
	bool pendingTrigger_;
	bool finished_;
	bool prepared_;
	bool moved_; ///< settings_ is newer than p_
};

} // namespace deluge::dsp::drum_synth::tribe
