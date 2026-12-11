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

	/// Render numSamples into out, replacing what is there, q31. phaseIncrement is the note's pitch, 2^32 = one cycle
	/// per sample.
	void render(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
	            int32_t numSamples);

	[[nodiscard]] bool finished() const { return finished_; }
	/// The loudest envelope, 0 to 1. The voice ends once this falls below -60 dB.
	[[nodiscard]] float level() const { return finished_ ? 0.f : level_; }

	// State and prepared numbers, public for the voice functions in tribe.cpp; nothing else should touch them
	struct Svf {
		float ic1, ic2;
	};
	struct SvfCoefs {
		float a1, a2, a3, k;
	};
	/// A wave made from a triangle: the gain ahead of its clamp (squaring it off) and the polynomial after (rounding
	/// it)
	struct Wave {
		float gain, c1, c3, c5;
	};

	/// Running state, shared by all the voices (each uses what it needs)
	struct State {
		std::array<uint32_t, 6> phase;
		float pitchFast, pitchSlow; ///< Pitch envelopes
		float env[4];               ///< Each voice's amplitude envelopes
		float click;                ///< Transient envelope
		float lp[3];                ///< One-pole filter states
		Svf svf[3];
		float bend;              ///< How far through the tom's bend, 0 to 1
		float bendMul, bendStep; ///< The bend's pitch multiplier now, and its step each sample of this chunk
		int32_t burst;           ///< Clap: bursts so far
		int32_t toBurst;         ///< Clap: samples to the next burst
		uint32_t hold;           ///< Samples left before the main decay starts
		uint32_t rng;
		uint32_t jitter; ///< The clap's spacing noise, kept apart so each hit is the same
		float punchEnv;
		uint32_t crushPhase;
		float crushHeld;
	};

	struct KickP {
		float incPerHz, maxInc, baseInc;
		float d1, d2, c1, c2; ///< Pitch envelopes: depth and per sample multiplier
		int32_t stepHold;     ///< Samples the fast one holds first
		float pulse, pulseCoef, clickNoise, clickNoiseCoef, clickLp, clickLevel;
		float ampCoef;
		std::array<float, 4> ampCoef4; ///< The amp's fall over one to four samples
		uint32_t holdSamples;
		float fold, foldMix;
		float even;       ///< Second harmonic
		Wave wave;        ///< Sine, triangle, on to a square
		float sub;        ///< Square sub oscillator level (the BD9's), 0 = off
		int32_t subShift; ///< Its octave: 0, 1 or 2 below
		float subLp;      ///< Its low pass (the BD9's jumper, as a knob)
		float level;
	};
	struct SnareP {
		float incPerHz, maxInc, inc1, inc2;
		float d, pc; ///< Pitch envelope, moving every four samples
		Wave wave;   ///< Sine to shaped triangle
		float a1, a2, c1, c2;
		std::array<float, 4> c1x4, c2x4; ///< The heads' fall over one to four samples
		float noise, noiseCoef;
		int32_t noiseHold;
		SvfCoefs noiseHp;
		float noiseLp;
		float resBp;          ///< Band pass mixed in with the resonance
		float gate, gateNorm; ///< The noise VCA's turn-on, and the gain that makes up for it
		float even;
		float pulse, pulseCoef;
		float level;
	};
	struct ClapP {
		SvfCoefs bp, tailBp;
		int32_t spacing, bursts, jitter;
		float burstCoef, burstLevel;
		float tail, tailCoef;
		float ampCoef;
		std::array<float, 4> burstx4, tailx4, ampx4; ///< Their falls over one to four samples
		float level;
	};
	struct TomP {
		float incPerHz, maxInc, baseInc;
		float d, pc, shape;
		float ampCoef;
		float overtone, overtoneRatio, overtoneCoef;
		float bendSemis, bendPerChunk;
		float noise, noiseCoef, noiseLp;
		float pulse, pulseCoef;
		float level;
	};
	struct RimP {
		std::array<uint32_t, 3> inc;
		std::array<float, 3> amp, coef;
		std::array<std::array<float, 4>, 3> coefx4; ///< Each mode's fall over one to four samples
		float d, pc;
		float clipGain;
		float hp;                ///< One-pole high pass coefficient
		float noise, noiseCoef4; ///< The noise, its fall stepped every four samples
		SvfCoefs noiseHp;
		float level;
	};
	struct MetalP {
		std::array<uint32_t, 6> inc;
		float d, pc;              ///< Pitch drop of the whole bank
		float ring;               ///< Summed squares to ring modulated pairs
		float swingPos, swingNeg; ///< The VCA's gain on the positive and negative halves
		float grit;               ///< The 909 end's 6-bit, 32 kHz requantise
		uint32_t gritInc;
		float noise, noiseCoef;
		float noiseLp;
		SvfCoefs bp, hp;          ///< Hat: band then high pass. Cymbal: the low band, then the high band's high pass.
		float ampCoef;            ///< Hat: the decay. Cymbal: the high band's.
		float lowCoef, low, high; ///< Cymbal: the low band's decay and both bands' levels
		float lowHp;              ///< Cymbal: the low band's high pass
		float gate, gateNorm;     ///< The VCA's turn-on, and the gain that makes up for it
		float pulse, pulseCoef;
		float level;
	};
	struct BellP {
		std::array<uint32_t, 2> inc;
		std::array<float, 2> blep; ///< PolyBLEP: increment in cycles, and its reciprocal
		std::array<float, 2> invInc;
		float d, pc;
		float shape; ///< Square to rounded triangle
		float ring;
		SvfCoefs bp;
		float fast, fastCoef, slowCoef;
		float pulse, pulseCoef;
		float level;
	};

	struct Prepared {
		Settings settings;
		uint32_t phaseIncrement;
		float sampleRate;
		Kind kind;
		float hz;
		float driveGain;
		float trim;       ///< The voice's level at this MORPH
		float punchCoef4; ///< Punch envelope fall over four samples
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
	void start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate);
	/// render() for a whole number of groups of four, starting on one
	void renderGroups(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
	                  int32_t numSamples);
	void prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate);

	std::array<int32_t, 4> carry_; ///< The last group rendered, the end of it not yet handed out
	int32_t carried_;              ///< How many of carry_ are still to hand out
	uint32_t pos_;                 ///< Samples since the note started
	float level_;
	Kind kind_;
	bool ending_;
	bool pendingTrigger_;
	bool finished_;
	bool prepared_;
};

} // namespace deluge::dsp::drum_synth::tribe
