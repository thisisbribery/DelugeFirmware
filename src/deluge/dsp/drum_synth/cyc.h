/*
 * Cyc engines: eight drum and tone engines for the Deluge's drum synth, named after the Model:Cycles machines and the
 * Syntakt machines that Modded-Cycles moved into it, which inspired them.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * These are new implementations. They were written from general synthesis principles and tuned by ear and by
 * measurement against renders of the original machines (Elektron's KICK, SNARE, METAL, PERC, TONE and CHORD, and the
 * Syntakt's SD VINTAGE and CP VINTAGE), made in an emulator. No Elektron code or table is in them, and they are not a
 * recovery of the original algorithms: the knob names follow the originals, the sound inside each knob is our own.
 */

#pragma once

#include "dsp/drum_synth/whole.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace deluge::dsp::drum_synth::cyc {

enum class Kind : uint8_t {
	KIK,   ///< Cyc Kik: pitched kick with a swept body
	SNR,   ///< Cyc Snr: tuned body plus a rattle of dense partials and noise
	METAL, ///< Cyc Metal: inharmonic phase modulation network, hats and cymbals
	PERC,  ///< Cyc Perc: small FM percussion, toms to woodblocks
	TONE,  ///< Cyc Tone: two-operator FM tone
	CHORD, ///< Cyc Chord: four-voice chord from one note
	VSNR,  ///< Vtg Snr: vintage-style snare, body plus a high inharmonic cluster
	CLAP,  ///< clap eng: a train of filtered noise bursts and a tail
	NUM_KINDS,
};

inline constexpr int32_t kNumMacros = 4;

/// How long a Cyc engine's amp decay takes to fall 60 dB, in seconds, at a decay knob of 0 to 127. Punch stretches it
/// by a quarter. Very long (1000 s) where the knob holds.
float ampDecaySeconds(Kind kind, float knob, bool punch);

/// Number of chord shapes Cyc Chord's Shape knob steps through
inline constexpr int32_t kNumChordShapes = 38;

/// The drive every drum synth engine without its own shares: knob 0 to 1 to a gain of 0 to 15 dB, steepening towards
/// the top, into driveCurve(). Louder as it goes up, pushing into hard clipping at the end.
inline float driveGainFor(float knob) {
	return std::pow(10.f, 0.75f * knob * knob);
}
/// Soft clip with unity slope at zero, reaching +-1 at +-3 and flat beyond
inline float driveCurve(float x) {
	x = std::clamp(x, -3.f, 3.f);
	return x * (27.f + x * x) / (27.f + 9.f * x * x);
}

struct Settings {
	std::array<float, kNumMacros> macro{}; ///< 0 to 1, knob value / 127
	float decay = 1.f;                     ///< Amp decay knob, 0 to 1. 1 holds
	float drive = 0.f;                     ///< Drive knob, 0 to 1
	bool punch = false;                    ///< A harder, shorter attack
};

/// Everything a voice of any Cyc engine needs between renders. Allocation free, and trivially constructible so it can
/// share memory with the XIA engines' state: call reset() before first use.
class Voice {
public:
	/// Clear everything, as when the voice is (re)assigned
	void reset();
	/// Start a note on the next render
	void trigger() { pendingTrigger_ = true; }

	/// Make the next numSamples (a multiple of 8): q31 at the level the Model:Cycles hands its mixer, 1 = full scale.
	/// phaseIncrement is the note's pitch, 2^32 = one cycle per sample.
	void make(Kind kind, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples);
	/// What make() plays from here on. Only needs calling when something moved.
	void use(const Settings& settings) {
		settings_ = settings;
		moved_ = true;
	}
	/// Whoever turns controls into settings keeps what they were made from here, to see when they move
	std::array<int32_t, kNumMacros + 3> raw_;

	/// True once the amp envelope has died away, so the Deluge voice can be freed
	[[nodiscard]] bool finished() const { return finished_; }
	/// The voice's overall level, 0 to 1: the amp envelope (and, on Vtg Snr, the snares' own), through the fade at the
	/// end. The voice ends once this falls below -60 dB.
	[[nodiscard]] float level() const { return finished_ ? 0.f : common_.level; }

	// Per-engine running state. Public for the engine functions in cyc.cpp; nothing else should touch them.
	struct Common {
		float amp;                   ///< Amp envelope, at the next sample
		float punchEnv;              ///< Punch's short boost
		float level;                 ///< What level() reports, as of the end of the last render
		uint32_t rng;                ///< Noise generator state
		uint32_t ampHold;            ///< Samples before the amp decay starts
		int32_t fading;              ///< Samples left of the fade out at its end, 0 before that
		bool started;                ///< Some of the note has been made
		bool halved;                 ///< Going at half the sample rate
		bool pastDriven;             ///< The drive is in those already
		std::array<int16_t, 3> past; ///< The last samples at that rate
	};
	/// What an envelope is multiplied by over 8, 16 and 64 samples, q31
	struct Keep {
		int32_t by8, by16, by64;
	};
	/// See cyc.cpp
	struct Sweep {
		int32_t by8, by16, most8;
	};
	/// Two poles, four samples at a time: what each sample of the input adds to it and the three after, and what the
	/// last two outputs add to the four. The input comes in as what its zeros make of it: x - x2 for a band pass, x - 2
	/// x1 + x2 for a high pass.
	struct Poles {
		struct State {
			float y2, y1; ///< The output's last two
		};
		std::array<float, 4> in, from1, from2;
	};
	struct KikState {
		int32_t pitchEnv, clickEnv;
		int16_t last; ///< Noise
	};
	struct SnrState {
		int32_t pitchEnv, rattleEnv, burstEnv;
		int16_t attack;
	};
	struct MetalState {
		std::array<int32_t, 3> last; ///< Each pair's last sample
		int32_t pitchEnv, brightEnv;
		float in[2], lp;
		Poles::State hp, ring;
	};
	struct PercState {
		int32_t pitchEnv, overtoneEnv;
	};
	struct ToneState {
		int32_t indexEnv, burstEnv;
		int16_t last; ///< The modulator's last sample
	};
	struct ChordState {
		int32_t sweepEnv;
		std::array<int32_t, 4> last; ///< Each voice's last sample, for the feedback
	};
	struct VsnrState {
		int32_t pitchEnv, modEnv;
		float clusterEnv;
		float sqrtAmp; ///< sqrt(amp), followed from the start of each chunk
		float in[2];
		Poles::State bp;
	};
	struct ClapState {
		float burstEnv; ///< At its level
		int32_t tailEnv, bodyEnv;
		int32_t burstIndex, samplesToBurst;
		Poles::State bp1, bp2, body;
		float noise[2], bright[2]; ///< The last two of what goes into the filters
		int32_t holdLeft;          ///< Samples left on the held noise value
		float held;                ///< That value
	};

	Common common_;
	std::array<uint32_t, 8> phase_; ///< Every engine's oscillators
	union {
		KikState kik;
		SnrState snr;
		MetalState metal;
		PercState perc;
		ToneState tone;
		ChordState chord;
		VsnrState vsnr;
		ClapState clap;
	} s_;

	// What each engine's settings make, worked out again only when the settings or the note change
	struct KikCoefs {
		Sweep sweep;
		Keep pitchKeep, clickKeep;
		int16_t body, spike, hiss, drive, wet, dry, knock;
		bool noisy; ///< Shape puts noise on the spikes
	};
	struct SnrCoefs {
		Sweep sweep;
		Keep pitchKeep, rattleKeep, bodyKeep;
		int16_t index, noise, attackStep;
	};
	struct MetalCoefs {
		std::array<int32_t, 8> sweepBy; ///< (Six, and room for a whole vector)
		Keep pitchKeep, brightKeep;
		float cutLo, cutBy;
		int32_t index, halfIndex;   ///< Phase modulation depths, in q29 cycles
		int32_t lineFrom, lineFall; ///< The sweep through eight samples, of its envelope at the first
		bool swept;
		Poles hp, ring;
	};
	struct PercCoefs {
		std::array<Sweep, 4> sweep;
		Keep pitchKeep, overtoneKeep;
		int16_t index, levelB, levelC;
	};
	struct ToneCoefs {
		float restHz, indexHz, burstHz; ///< Its highest partial, and what the index and the burst put on that
		Keep indexKeep, burstKeep;
		int16_t index, burst; ///< Phase modulation depths, a quarter of them
	};
	struct ChordCoefs {
		Keep sweepKeep;
		struct {
			uint8_t of; ///< The oscillator it follows
			int16_t level;
			uint32_t ahead; ///< Phase, of that oscillator
		} voice[4];
		int32_t voices;
		int32_t halfFrom; ///< The half rate will do once the sweep's envelope is under this
		int32_t fed;      ///< The feedback when there's enough to do it exactly, q29 cycles, or 0
		int16_t odd, fb;
	};
	struct VsnrCoefs {
		Sweep sweep, modSweep;
		Keep pitchKeep, modKeep;
		float clusterFall, sqrtAmpFall, clusterLevel, ampCoef64;
		int16_t modDepth, roughness;
		Poles bp;
	};
	struct ClapCoefs {
		int32_t spacing, holdSamples;
		float burstFall, burstLevel, burstBright, tailLevel;
		Keep bodyKeep, tailKeep;
		Poles bp, bp2, body; ///< At half the rate if halved
		bool halved;
	};
	struct Prepared {
		// What these were made from
		std::array<float, kNumMacros> macro;
		float decay, drive, sampleRate;
		uint32_t phaseIncrement;
		Kind kind;
		bool punch;
		// For every engine
		bool half;                   ///< Nothing much above 8 kHz: the oscillators can go at half the sample rate
		bool halfDrive;              ///< And the drive with them
		std::array<uint32_t, 8> inc; ///< The oscillators' phase increments
		float ampCoef, ampCoef64, driveGain, punchCoef, punchCoef64; ///< ...64 over that many samples
		Keep ampKeep;
		union {
			KikCoefs kik;
			SnrCoefs snr;
			MetalCoefs metal;
			PercCoefs perc;
			ToneCoefs tone;
			ChordCoefs chord;
			VsnrCoefs vsnr;
			ClapCoefs clap;
		} e;
	};
	Prepared p_;

private:
	void start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate);
	void prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate);
	[[nodiscard]] bool preparedFor(Kind kind, uint32_t phaseIncrement, float sampleRate) const;

	Kind kind_; ///< The engine s_ was started for
	bool pendingTrigger_;
	bool finished_;
	bool prepared_; ///< p_ holds something
	bool moved_;    ///< settings_ is newer than p_
	Settings settings_;
};

} // namespace deluge::dsp::drum_synth::cyc
