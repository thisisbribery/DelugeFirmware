/*
 * Drum synth voices for the Deluge, ported from the drum, snare, cymbal and hi-hat voices of the LXR-02 firmware.
 *
 * Portions Copyright (C) 2012-2026 Erica Synths (LXR firmware, GPL-3.0-only).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * This is a modified version of the LXR firmware drum voices. It is licensed under the GNU General Public License
 * version 3, with the additional terms in the LXR firmware's NOTICE.md: modified versions must be marked as
 * modified, and no rights are granted to the "Erica Synths", "LXR" or "LXR-02" trademarks.
 */

#pragma once

#include "dsp/drum_synth/brash101.h"
#include "dsp/drum_synth/brash101_vco.h"
#include "dsp/drum_synth/broog.h"
#include "dsp/drum_synth/brophet.h"
#include "dsp/drum_synth/bruno106.h"
#include "dsp/drum_synth/bruno106_dco.h"
#include "dsp/drum_synth/bruno106_hpf.h"
#include "dsp/drum_synth/cyc.h"
#include "dsp/drum_synth/gin.h"
#include "dsp/drum_synth/gin_kits.h"
#include "dsp/drum_synth/lxr.h"
#include "dsp/drum_synth/rings.h"
#include "dsp/drum_synth/tribe.h"
#include "dsp/drum_synth/ultrakik.h"
#include "dsp/drum_synth/ultrakik_presets.h"
#include "dsp/drum_synth/whole.h"
#include "dsp/drum_synth/xia.h"
#include <algorithm>
#include <array>
#include <climits>
#include <cstdint>

namespace deluge::dsp::drum_synth {

/// The three LXR voice structures, then two engines from the XIA set for the Model:Cycles (see xia.h), then the Cyc
/// engines (see cyc.h), then GIN (see gin.h), then ULTRAKIK (see ultrakik.h), then RINGS (see rings.h), then BROPHET
/// (see brophet.h), then BRUNO106 (see bruno106.h), then TRIBE's eight voices (see tribe.h), then BROOG (see broog.h).
/// New engines go on the end: the number is saved with the sound.
enum class Engine : uint8_t {
	DRUM,  ///< Kick and toms: main osc, FM or mixed mod osc, pitch envelope
	SNARE, ///< Pitched osc with pitch envelope, plus filtered sample-and-hold noise
	METAL, ///< Cymbal and hi-hat: main osc frequency modulated by two more oscs, one usually noise
	TIA,   ///< "DXIA" on the Deluge (XIA TIA): three sines phase modulating a carrier
	IIA,   ///< "DIIA" on the Deluge (XIA IIA): inharmonic partials with a noise strike
	CYC_KIK,
	CYC_SNR,
	CYC_METAL,
	CYC_PERC,
	CYC_TONE,
	CYC_CHORD,
	VTG_SNR,
	CLAP_ENG,
	GIN,      ///< The PO-32 style drum voice from SquareWave Studio's GIN for the OP-1
	ULTRAKIK, ///< The kick engine: thump, grit, 808 bends, 909 punch, destruction
	RINGS,    ///< Mutable Instruments Rings: modal and string resonators, one per voice. Not a drum: a pitched synth.
	BROPHET,  ///< Pro-54's voice (after Pro-53): two oscillators, sync, poly mod, noise. A synth, through the Deluge's
	          ///< filters (the BROPHET one being Pro-54's own) and envelopes.
	BRUNO106, ///< KR-106's DCO voice (after the Juno-106): saw, pulse with its width, sub, noise. A synth, through the
	          ///< Deluge's filters (the BRUNO106 one being KR-106's IR3109) and envelopes.
	TR_KICK,  ///< TRIBE, the 808 / 909 machine: kick
	TR_SNARE, ///< TRIBE snare
	TR_CLAP,  ///< TRIBE clap
	TR_TOM,   ///< TRIBE tom and conga
	TR_RIM,   ///< TRIBE rim shot and clave
	TR_HAT,   ///< TRIBE hat, closed or open by its decay
	TR_CYMBAL,
	TR_COWBELL,
	BROOG, ///< CA-72's light voice (after the Model D): three oscillators, noise, oscillator 3 as a modulator. A synth,
	       ///< through the Deluge's filters (the BROOG one being CA-72's ladder) and envelopes.
	BRASH101, ///< After the SH-101: one VCO's saw, pulse and locked sub, plus noise, on a source mixer. A mono synth,
	          ///< through the Deluge's filters (the BRASH101 one being the IR3109 with the SH-101's resonance loop),
	          ///< envelopes and LFO.
	NUM_ENGINES,
};

/// Whether an engine is one of the XIA engines
constexpr bool isXia(Engine engine) {
	return engine == Engine::TIA || engine == Engine::IIA;
}

/// Whether an engine is one of the Cyc engines
constexpr bool isCyc(Engine engine) {
	return engine >= Engine::CYC_KIK && engine <= Engine::CLAP_ENG;
}

/// Whether an engine is GIN
constexpr bool isGin(Engine engine) {
	return engine == Engine::GIN;
}

/// Whether an engine is ULTRAKIK
constexpr bool isUltrakik(Engine engine) {
	return engine == Engine::ULTRAKIK;
}

/// Whether an engine is RINGS
constexpr bool isRings(Engine engine) {
	return engine == Engine::RINGS;
}

/// Whether an engine is BROPHET
constexpr bool isBrophet(Engine engine) {
	return engine == Engine::BROPHET;
}

/// Whether an engine is BRUNO106
constexpr bool isBruno106(Engine engine) {
	return engine == Engine::BRUNO106;
}

/// Whether an engine is BROOG
constexpr bool isBroog(Engine engine) {
	return engine == Engine::BROOG;
}

/// Whether an engine is BRASH101
constexpr bool isBrash101(Engine engine) {
	return engine == Engine::BRASH101;
}

/// Whether an engine is a synth (not a drum): its oscillators run while the Deluge's envelope holds the note
constexpr bool isSynthEngine(Engine engine) {
	return engine == Engine::BROPHET || engine == Engine::BRUNO106 || engine == Engine::BROOG
	       || engine == Engine::BRASH101;
}

/// Whether an engine is one of TRIBE's voices
constexpr bool isTribe(Engine engine) {
	return engine >= Engine::TR_KICK && engine <= Engine::TR_COWBELL;
}

/// The TRIBE voice an engine plays (only meaningful when isTribe())
constexpr tribe::Kind tribeKind(Engine engine) {
	return static_cast<tribe::Kind>(static_cast<uint8_t>(engine) - static_cast<uint8_t>(Engine::TR_KICK));
}

/// Whether an engine is one of the three LXR voices
constexpr bool isLxr(Engine engine) {
	return engine <= Engine::METAL;
}

/// The Cyc engine an engine runs on (only meaningful when isCyc())
constexpr cyc::Kind cycKind(Engine engine) {
	return static_cast<cyc::Kind>(static_cast<uint8_t>(engine) - static_cast<uint8_t>(Engine::CYC_KIK));
}

/// Every engine's continuous settings. They live on Deluge patched params that a drum synth sound doesn't otherwise
/// use, so they can be automated, parameter locked and put on gold knobs. Each slot means something per engine: the XIA
/// engines' meanings are below, and the LXR engines' come from lxrControlSlot().
struct DrumControls {
	enum Slot : uint8_t {
		TIA_BLENDEX1 = 0, ///< Operator 1 from heard (0) to modulating (127)
		TIA_BLENDEX2 = 1,
		TIA_BLENDEX3 = 2,
		DRIVE = 3,        ///< Both engines: wavefolder, then a saturator at the top of the range
		ENGINE_DECAY = 4, ///< Both engines: their own decay on top of the Deluge envelope. 127 holds
		TIA_FREQ1 = 5,    ///< Operator 1 tuning, 64 = unison, 0 / 127 = 24 semitones down / up
		TIA_FREQ2 = 6,
		TIA_FREQ3 = 7,
		IIA_WEIGHT = 0, ///< Partial ratios
		IIA_ALLOY = 1,  ///< Partial levels, or modulation depth on H
		IIA_SHAPE = 2,  ///< Partial waveform, sine > triangle > square > saw
		IIA_STRIKE = 5, ///< Level of the noise burst at the start of each hit
		// The Cyc engines: their four knobs, as on the Model:Cycles (Color, Shape, Sweep, Contour), then drive and
		// decay
		CYC_MACRO1 = 0,
		CYC_MACRO2 = 1,
		CYC_MACRO3 = 2,
		CYC_MACRO4 = 3,
		CYC_DRIVE = 4,
		// Drive and decay for the engines without their own (the LXR voices), and the Cyc engines' decay. Added after
		// the LXR settings, on params a drum synth sound has no other use for.
		COMMON_DECAY = 9, ///< 127 holds. On GIN, moves both its decays: 64 leaves them as they are.
		LXR_DRIVE = 10,
		// GIN's continuous settings. Its choices (waves, modes, filter type), EQ and level stay in the Patch.
		GIN_MIX = 0,          ///< Tone against noise: Custom 2
		GIN_NOISE_FREQ = 1,   ///< Noise filter cutoff: Custom 3
		GIN_MOD_RATE = 2,     ///< Pitch modulation speed: mod rate knob
		GIN_MOD_AMOUNT = 3,   ///< Pitch modulation depth, 64 = none: mod depth knob
		GIN_DRIVE = 4,        ///< Shares the Cyc engines' drive slot
		GIN_NOISE_DECAY = 5,  ///< Also spaces the bursts of the modulated noise envelope
		GIN_NOISE_RES = 6,    ///< Noise filter resonance
		GIN_NOISE_ATTACK = 7, ///< Noise envelope attack
		GIN_TONE_ATTACK = 8,
		GIN_TONE_DECAY = 10,
		GIN_EQ_FREQ = 11, ///< Peak EQ frequency. Added after GIN, on a param only a sample oscillator reads.
		// ULTRAKIK's continuous settings (see ultrakik::Settings). Drive and decay share the Cyc engines' slots. Its
		// choices, crush, bend time and snap stay in the Patch.
		UK_SWEEP = 0,      ///< Pitch envelope depth: mod depth knob
		UK_SWEEP_TIME = 1, ///< Pitch envelope time: mod rate knob
		UK_FOLD = 2,       ///< Wavefolder: Custom 2
		UK_GRIT = 3,       ///< Custom 3
		UK_DRIVE = 4,
		UK_CLICK = 5,
		UK_CLICK_TONE = 6,
		UK_BEND = 7, ///< 64 = none
		UK_PUNCH = 8,
		UK_DECAY = 9,
		UK_HOLD = 10,
		UK_SUB = 11,
		// RINGS: its four knobs, bow, then drive and damping on the shared drive and decay slots
		RINGS_STRUCTURE = 0,  ///< Custom 3
		RINGS_BRIGHTNESS = 1, ///< Custom 2
		RINGS_POSITION = 2,   ///< Mod depth
		RINGS_BOW = 3,        ///< Continuous excitation: mod rate
		RINGS_DRIVE = 4,
		RINGS_DAMPING = 9,
		// BROPHET: the knobs of Pro-53's poly mod, oscillators and mixer, plus its Analog knob. The drive and decay
		// slots stay empty: the Deluge's filter and envelopes do those.
		BROPHET_PW_A = 0,     ///< Osc A pulse width: Custom 3
		BROPHET_PW_B = 1,     ///< Osc B pulse width
		BROPHET_FREQ_B = 2,   ///< Osc B against osc A, 64 = unison, 0 / 127 = two octaves down / up, in semitones
		BROPHET_FINE_B = 3,   ///< Osc B detune, 64 = none, half a semitone each way: Custom 2
		BROPHET_PM_ENV = 5,   ///< Poly mod from envelope 2
		BROPHET_PM_OSC_B = 6, ///< Poly mod from osc B
		BROPHET_MIX_A = 7,
		BROPHET_MIX_B = 8,
		BROPHET_NOISE = 10,
		BROPHET_ANALOG = 11,   ///< Drift per note, as Pro-53's Analog knob
		BROPHET_WAVE_A_SW = 4, ///< Osc A wave as a param (see switchSlot)
		BROPHET_WAVE_B_SW = 9,
		BROPHET_SYNC_SW = 12,
		// BRUNO106: the DCO's sliders, plus Slop. No drive or decay: the Deluge's filter and envelopes do those.
		BRUNO_PW = 0,       ///< Pulse width, 0 = square, 127 = narrowest (as the PWM slider on manual): Custom 3
		BRUNO_SUB = 1,      ///< Sub level: Custom 2
		BRUNO_NOISE = 2,    ///< Noise level
		BRUNO_SLOP = 3,     ///< Per note spread of tuning, pulse width and level, as real voices differ
		BRUNO_PULSE_SW = 4, ///< The pulse and saw buttons and the HPF slider as params (see switchSlot)
		BRUNO_SAW_SW = 5,
		BRUNO_HPF_SW = 6,
		// BROOG: the mixer, oscillators 2 and 3's FREQUENCY, the modulation section, plus Slop and 3 > 1 FM. No drive
		// or decay: the Deluge's filter and envelopes do those.
		BROOG_OSC2_FREQ = 0, ///< Oscillator 2's FREQUENCY dial, 64 = in tune, about 8.5 semitones each way: Custom 2
		BROOG_OSC3_FREQ = 1, ///< Oscillator 3's, likewise (with OSC 3 CONTROL off, its whole range)
		BROOG_MIX1 = 2,      ///< The mixer's VOLUMEs
		BROOG_MIX2 = 3,
		BROOG_MIX3 = 4,
		BROOG_NOISE = 5,
		BROOG_MOD_MIX = 6,    ///< MODULATION MIX: oscillator 3 (0) to noise (127)
		BROOG_MOD_AMOUNT = 7, ///< The MODULATION wheel: the Deluge's Y (mod wheel) is cabled to it. Custom 3
		BROOG_SLOP = 8,       ///< Each oscillator a little off and wandering, as real ones are
		BROOG_FM = 9,         ///< Bribe mod: oscillator 3 frequency modulating oscillator 1, linearly
		BROOG_WAVE1_SW = 10,  ///< The waveform switches and sync as params (see switchSlot)
		BROOG_WAVE2_SW = 11,
		BROOG_WAVE3_SW = 12,
		BROOG_SYNC_SW = 13,
		// BRASH101: the source mixer, the pulse width and Slop. No drive or decay: the Deluge's filter and envelopes
		// do those. PWM from the LFO or the envelope is a patch cable to BRASH_PW, as any modulation.
		BRASH_PW = 0,          ///< Pulse width, 0 = square, 127 = narrowest: Custom 3
		BRASH_SUB = 1,         ///< Sub level: Custom 2
		BRASH_NOISE = 2,       ///< Noise level
		BRASH_SLOP = 3,        ///< Per note spread of tuning and level, as a real VCO's
		BRASH_PULSE = 4,       ///< Pulse level
		BRASH_SAW = 5,         ///< Saw level
		BRASH_SUB_MODE_SW = 6, ///< The sub switch as a param (see switchSlot)
		// TRIBE: its twelve knobs, in tribe::Knob order, drive and decay on the shared slots
		TR_MORPH = 0,      ///< 808 to 909: Custom 2
		TR_TONE = 1,       ///< Custom 3
		TR_SWEEP = 2,      ///< Mod depth
		TR_SWEEP_TIME = 3, ///< Mod rate
		TR_DRIVE = 4,
		TR_ATTACK = 5,
		TR_NOISE = 6,
		TR_NOISE_TONE = 7,
		TR_NOISE_DECAY = 8,
		TR_DECAY = 9,
		TR_SPREAD = 10,
		TR_CHARACTER = 11,
		// Slots 12 and 13 were added for the Bribe engines' switches: osc 2's pulse width and sample start, which a
		// drum synth sound has no other use for
		NUM_SLOTS = 14,
	};
	/// Raw Deluge param values: the whole int32 range, centre 0
	std::array<int32_t, NUM_SLOTS> values{};

	/// Raw param value to an 8.8 knob value as the Cycles uses: 0 to 0x7F00, with the centre at exactly 0x4000 (64)
	static constexpr int32_t toKnob(int32_t raw) {
		const int64_t scale = (raw < 0) ? 0x4000 : 0x3F00;
		const int64_t offset = (static_cast<int64_t>(raw) * scale + (int64_t{1} << 30)) >> 31;
		return static_cast<int32_t>(0x4000 + offset);
	}
	/// The inverse, for setting a param to a knob value
	static constexpr int32_t fromKnob(int32_t knob) {
		const int64_t d = knob - 0x4000;
		const int64_t raw = (d << 31) / ((d < 0) ? 0x4000 : 0x3F00);
		return static_cast<int32_t>(std::clamp<int64_t>(raw, INT32_MIN, INT32_MAX));
	}
	/// A whole number knob value, 0 to 127
	static constexpr int32_t fromValue(int32_t value) { return fromKnob(value << 8); }
	/// The whole number knob value of a slot, 0 to 127
	[[nodiscard]] uint8_t value(int32_t slot) const {
		return static_cast<uint8_t>(std::clamp<int32_t>((toKnob(values[slot]) + 0x80) >> 8, 0, 127));
	}

	/// The Cycles' own defaults for an engine, as raw param values
	static DrumControls defaultsFor(Engine engine);
};

/// Every engine has a drive and a decay, on the same pads and gold knobs, though they live on different slots: the
/// XIA engines kept theirs where they were first saved
constexpr int32_t driveSlot(Engine engine) {
	return isXia(engine) ? DrumControls::DRIVE
	       : (isCyc(engine) || isGin(engine) || isUltrakik(engine) || isRings(engine) || isTribe(engine))
	           ? DrumControls::CYC_DRIVE
	           : DrumControls::LXR_DRIVE;
}
constexpr int32_t decaySlot(Engine engine) {
	return isXia(engine) ? DrumControls::ENGINE_DECAY : DrumControls::COMMON_DECAY;
}

/// The standard drum synth layout every engine follows, as far as it can: the shared slots, the same job on every
/// engine, then each engine's own extras. The shortcut pads, the gold knobs and the shift glow all read it. It only
/// arranges the controls: where each one is saved (DrumControls) doesn't change.
enum class StandardSlot : uint8_t {
	DECAY,
	DRIVE,
	PITCH,            ///< The Deluge's own tuning (osc 1 transpose), on every engine
	PITCH_ENV_AMOUNT, ///< The Cyc engines' Sweep
	PITCH_ENV_SPEED,  ///< The Cyc engines' Contour
	CHARACTER_A,      ///< The Cyc engines' Color
	CHARACTER_B,      ///< The Cyc engines' Shape
	NUM_SHARED,
	EXTRA_1 = NUM_SHARED, ///< Extras 1 to 9: each engine's own settings, on MOD1 and MOD2
	NUM_MOD_SLOTS = 16,
	OSC1_EXTRA_1 = NUM_MOD_SLOTS, ///< Four more, on the OSC1 column pads a drum synth has no use for (pulse width,
	                              ///< retrigger phase, feedback, wave index): only ULTRAKIK fills them
	NUM_SLOTS = 20,
};

enum class Wave : uint8_t { SINE, TRIANGLE, SAW, SQUARE, NOISE, NUM_WAVES };

enum class NoiseFilter : uint8_t { LOW_PASS, HIGH_PASS, BAND_PASS, OFF, NUM_FILTERS };

/// Starting points for a drum synth row, in the order a new drum synth kit lays them out
enum class Preset : uint8_t { KICK, SNARE, CLOSED_HAT, OPEN_HAT, LOW_TOM, HIGH_TOM, CYMBAL, PERC, NUM_PRESETS };

/// The kits SHIFT + KIT makes. Each row of one remembers which it came from (saved with the row), so its audition pad
/// can be tinted, and a preset or another preset kit swapped in fills those rows only, not rows added to the kit.
enum class PresetKit : uint8_t { NONE, LXR, CYCLES, GIN, TRIBE, NUM_KITS };

/// How a drum synth row sits in a kit, besides the engine's own settings: the same whether it came from a preset kit
/// or from SYNTH MODE, so an engine picked on any row sounds as it does in its kit. Every engine shapes its own hits
/// with its own decay, inside an open Deluge envelope (attack 0, sustain full) whose release is long enough for that
/// decay to ring out after the note ends: one tap plays the whole hit, gated sounds follow the note.
struct RowSetup {
	int16_t transpose; ///< Kit rows play at middle C, so the kicks and toms drop and the hats rise to their usual range
	int8_t decay;      ///< Envelope 1 decay, as a user value
	int8_t hpf;        ///< High pass cutoff as a user value, -1 = off
	bool choke;        ///< Hats choke each other
	int8_t env2Decay = 5;  ///< Envelope 2 decay, as a user value
	int8_t pitchCable = 0; ///< Envelope 2 to pitch, as a patch cable user value (about 1.9 semitones each). 0 = none
	int8_t sustain = 50;   ///< Envelope 1 sustain and release, as user values
	int8_t release = 40;
	int8_t engineDecay = -1; ///< The LXR voices' own decay (DrumControls::COMMON_DECAY, 0-127), or -1 to leave it
	int8_t cents = 0;        ///< Fine tune, for GIN rows tuned to their sound
	bool kick = false;       ///< A kick: sends full to the sidechain
};

/// Envelope 1 release (a user value) that lets a sound falling 60 dB in t60 seconds ring out after its note ends: five
/// times that, about 4 dB off untouched by the time the sound is 30 dB down, and never under the presets' 40. Held
/// sounds (t60 of 1000 s or more) are gated by the note and get 40.
int8_t envelopeReleaseFor(float t60);

/// The LXR voices' own decay at a knob of 0-127: 30 ms to 12 s to fall 60 dB, 127 holds (1000 s)
float lxrDecaySeconds(int32_t knob);

/// The LXR kit's rows
RowSetup rowSetupFor(Preset preset);

/// The preset an LXR voice starts from when picked on its own
constexpr Preset presetForLxrEngine(Engine engine) {
	return (engine == Engine::SNARE) ? Preset::SNARE : (engine == Engine::METAL) ? Preset::CYMBAL : Preset::KICK;
}

/// What DXIA and DIIA start as when picked: DXIA's three variants as kicks, DIIA's as noisy percussion. Their settings
/// (slots 0 to 7, 0-127, see DrumControls), Punch, and the row around them. Tuned by measuring renders against Cyc Kik
/// and Cyc Snr: level, pitch drop, how bright the attack and tail are, how long they ring.
struct XiaPreset {
	std::array<uint8_t, 8> slots;
	bool punch;
	RowSetup row;
};
XiaPreset xiaPresetFor(Engine engine, uint8_t variant);

/// Envelope 1 release (a user value, 0 to 50) for ULTRAKIK at its own decay and hold knobs (see envelopeReleaseFor)
int8_t ultrakikEnvelopeRelease(int32_t decayKnob, int32_t holdKnob);

/// An ULTRAKIK preset's row: tuned to the preset's note on a kit row, with the release fitted to its decay
RowSetup rowSetupForUltrakik(int32_t preset);

/// Envelope 1 release (a user value, 0 to 50) for a Cyc engine at its own decay knob (see envelopeReleaseFor)
int8_t cycEnvelopeRelease(Engine engine, int32_t decayKnob, bool punch);

/// A GIN kit sound's row: tuned to the sound's pitch, with the release fitted to its longer layer's decay. The kit row
/// it sits on decides whether it chokes (the hats) or sends to the sidechain (the kick).
RowSetup rowSetupForGinSound(const gin::KitSound& sound, gin::KitRow kitRow);

/// Any engine, as picked in SYNTH MODE (or a preset kit row), with its default settings. The LXR voices as their kit
/// rows, DXIA and DIIA as their presets. The Cyc engines play at the note, as the Cycles does at its default tune.
RowSetup rowSetupForEngine(Engine engine, uint8_t variant = 0);

/// Whether a row on this engine starts with Snappy decay on. Only BRASH101: its envelope is a synth's, and the steeper
/// decay is nearer the SH-101's. On the drums each engine's own decay shapes the hit, and the Deluge envelope only has
/// to stay out of its way.
constexpr bool snappyByDefault(Engine engine) {
	return engine == Engine::BRASH101;
}

/// Transient modes. Values from kTransientSampleFirst up pick one of the LXR transient samples.
constexpr uint8_t kTransientSnap = 0;
constexpr uint8_t kTransientOffset = 1;
constexpr uint8_t kTransientSampleFirst = 2;
constexpr uint8_t kNumTransientSamples = 12;
constexpr uint8_t kNumTransientModes = kTransientSampleFirst + kNumTransientSamples;

struct TribeRow;

/// The editable settings of one drum synth voice. Everything is stored as a small integer, mostly 0-127 like the
/// LXR stores its kits, so a whole patch saves as a short run of hex bytes. Settings an engine doesn't use are kept,
/// so switching engine and back loses nothing.
class Patch {
public:
	enum Param : uint8_t {
		ENGINE,            ///< Engine
		OSC_WAVE,          ///< Wave of the main osc
		PITCH_AMOUNT,      ///< Pitch envelope depth, up to 32x the base frequency (drum, snare)
		PITCH_DECAY,       ///< Pitch envelope decay time (drum, snare)
		PITCH_SLOPE,       ///< Pitch envelope curve, 64 = linear, lower = falls away faster (drum, snare)
		MIX_MODE,          ///< 0 = mod osc frequency modulates the main osc, 1 = the two are mixed (drum)
		FM_AMOUNT,         ///< FM depth, or mod osc level in mix mode (drum, metal)
		MOD_WAVE,          ///< Wave of the mod osc (drum, metal)
		MOD_COARSE,        ///< Mod osc semitones above the main osc, 64 = unison (drum, metal)
		MOD_FINE,          ///< Mod osc detune, 64 = none, 0 / 127 = a semitone down / up (drum, metal)
		FM2_AMOUNT,        ///< Second mod osc FM depth (metal)
		MOD2_WAVE,         ///< Wave of the second mod osc (metal)
		MOD2_COARSE,       ///< Second mod osc semitones above the main osc (metal)
		MOD2_FINE,         ///< Second mod osc detune (metal)
		NOISE_MIX,         ///< Noise level against the osc (snare)
		NOISE_PITCH,       ///< Noise sample-and-hold rate, 127 = 22 kHz (snare)
		NOISE_FILTER_TYPE, ///< NoiseFilter (snare)
		NOISE_CUTOFF,      ///< Noise filter cutoff, 30 Hz to 16 kHz (snare)
		NOISE_RESONANCE,   ///< Noise filter resonance (snare)
		TRANS_MODE,        ///< kTransientSnap, kTransientOffset, or a transient sample
		TRANS_VOLUME,      ///< Transient level
		TRANS_PITCH,       ///< Transient speed
		// XIA engines. Their continuous settings are on Deluge params: see DrumControls.
		XIA_VARIANT,      ///< The Cycles variant: TIA L, B, C or IIA G, I, H
		XIA_PUNCH,        ///< 1 = a soft clipper on the output, and a shorter engine decay. Also the Cyc engines'
		                  ///< Punch
		SNAPPY_DECAY,     ///< 1 = the Deluge amp envelope's decay and release fall away faster (any engine). On by
		                  ///< default.
		CONTROLS_VERSION, ///< 1 once the drive and decay controls exist. Sounds saved before have no byte for it.
		// GIN. Its continuous settings are on Deluge params: see DrumControls. The noise filter is NOISE_FILTER_TYPE.
		// The EQ frequency has moved to DrumControls::GIN_EQ_FREQ: this byte is only read from sounds saved before.
		GIN_WAVE,       ///< gin::Wave
		GIN_MOD_MODE,   ///< gin::ModMode
		GIN_NOISE_ENV,  ///< gin::NoiseEnv
		GIN_EQ_FREQ,    ///< Peak EQ frequency, 20 Hz to 20 kHz
		GIN_EQ_GAIN,    ///< Peak EQ gain, 64 = flat, 0 / 127 = 40 dB cut / boost
		GIN_LEVEL,      ///< GIN's level before its clipper. 102 is about -2 dB.
		GIN_EQ_CONTROL, ///< 1 once GIN's EQ frequency is a control. Sounds saved before have no byte for it.
		// ULTRAKIK. Its continuous settings are on Deluge params: see DrumControls.
		UK_WAVE,       ///< ultrakik::Wave
		UK_DRIVE_TYPE, ///< ultrakik::DriveType
		UK_CLICK_TYPE, ///< ultrakik::Click
		UK_CRUSH,      ///< 0-127
		UK_BEND_TIME,  ///< 0-127: 40 ms to 4 s
		UK_SNAP,       ///< 0-127: start phase 0 to 90 degrees
		// RINGS. Its continuous settings are on Deluge params: see DrumControls.
		RINGS_MODEL, ///< rings::Model
		RINGS_POLY,  ///< 0 = 4 voices of 2 strings, 1 = 2 voices of 4 strings (sympathetic and chord models), as Rings
		// BROPHET's switches. Its continuous settings are on Deluge params: see DrumControls.
		BROPHET_WAVE_A,  ///< brophet::WaveA
		BROPHET_WAVE_B,  ///< brophet::WaveB
		BROPHET_SYNC,    ///< 1 = osc A synced to osc B
		BROPHET_LOW_B,   ///< 1 = osc B in its low range, as an LFO
		BROPHET_FIXED_B, ///< 1 = osc B off the keys (Pro-53's keyboard button out), at middle C and its own frequency
		BROPHET_PM_DEST, ///< brophet::PolyModDest
		// BRUNO106's switches. Its continuous settings are on Deluge params: see DrumControls.
		BRUNO_SAW,   ///< 1 = saw on
		BRUNO_PULSE, ///< 1 = pulse on
		BRUNO_HPF,   ///< bruno106::Hpf: the slider, run once per track on the summed voices (see Sound::render)
		// TRIBE. Its knobs are on Deluge params (see DrumControls); Punch is XIA_PUNCH, as on the Cyc engines.
		TR_CRUSH, ///< 0-127: sample rate and bit depth, towards the 909's 6-bit cymbal ROMs and past
		// BROOG's switches. Its continuous settings are on Deluge params: see DrumControls.
		BROOG_WAVE1,      ///< broog::Wave
		BROOG_WAVE2,      ///< broog::Wave
		BROOG_WAVE3,      ///< broog::Wave (its SHARK place the reverse sawtooth)
		BROOG_RANGE1,     ///< broog::Range
		BROOG_RANGE2,     ///< broog::Range
		BROOG_RANGE3,     ///< broog::Range
		BROOG_OSC3_KEYS,  ///< OSC 3 CONTROL: 1 = oscillator 3 follows the keys
		BROOG_OSC_MOD,    ///< OSCILLATOR MODULATION: 1 = on
		BROOG_FILTER_MOD, ///< FILTER MODULATION: 1 = on
		BROOG_PINK,       ///< The noise switch: 0 white, 1 pink
		BROOG_SYNC,       ///< Bribe mod: 1 = oscillator 2 synced to oscillator 1
		BROOG_DECAY_SW,   ///< The DECAY switch as the Companion panel last set it: 1 = releases follow the decays
		BROOG_MIX_OFF,    ///< The mixer's on / off rockers, a bit each set for off: 1 osc 1, 2 osc 2, 4 osc 3, 8 noise
		// BRASH101's switch. Its continuous settings are on Deluge params: see DrumControls.
		BRASH_SUB_MODE, ///< brash101::SubMode: one octave down, two, or two as a 25% pulse
		SWITCH_PARAMS,  ///< 1 once the Bribe engines' switches live on params too. Sounds saved before have no byte.
		NUM_PARAMS,
	};

	/// A new drum synth starts on a kick, with Snappy decay on. Loading a preset afterwards keeps the Snappy setting.
	Patch() {
		setPreset(Preset::KICK);
		params_[SNAPPY_DECAY] = 1;
	}

	void setPreset(Preset preset);
	/// Switch to an XIA engine and variant. Its continuous settings are on Deluge params: see DrumControls.
	void setXiaPreset(Engine engine, uint8_t variant);
	/// Switch to a Cyc engine. Its continuous settings are on Deluge params: see DrumControls.
	void setCycPreset(Engine engine);
	/// Switch to ULTRAKIK, with a preset's choices (see ultrakik_presets.h). Its continuous settings are on Deluge
	/// params: see ultrakikControlsFor().
	void setUltrakikPreset(int32_t preset = ultrakik::kDefaultPreset);
	/// Switch to GIN, with a kit sound's choices, EQ and level. Its continuous settings are on Deluge params: see
	/// ginControlsFor().
	void setGinSound(const gin::KitSound& sound);
	/// Switch to RINGS on a model. Its continuous settings are on Deluge params: see ringsControlsFor().
	void setRingsModel(rings::Model model);
	/// Switch to BROPHET with its switches at their defaults: osc A saw, osc B saw on the keys, no sync, poly mod to
	/// osc A's frequency. Its continuous settings are on Deluge params: see brophetControlsFor().
	void setBrophet();
	/// Switch to BRUNO106 with its switches at their defaults: saw on, pulse off. Its continuous settings are on Deluge
	/// params: see bruno106ControlsFor().
	void setBruno106();
	/// Switch to BROOG with its switches at their defaults: three sawtooths, 8', 8' and 16', oscillator 3 on the keys,
	/// no modulation switched in, white noise. Its continuous settings are on Deluge params: see broogControlsFor().
	void setBroog();
	/// Switch to BRASH101 with its switch at its default: the sub one octave down. Its continuous settings are on
	/// Deluge params: see brash101ControlsFor().
	void setBrash101();
	/// Switch to a TRIBE voice, as one of TRIBE's kit rows has it (see tribeRow()). Its knobs are on Deluge params: see
	/// tribeControlsFor().
	void setTribe(const TribeRow& row);

	[[nodiscard]] uint8_t get(Param p) const { return params_[p]; }
	void set(Param p, uint8_t value);
	[[nodiscard]] Engine engine() const { return static_cast<Engine>(params_[ENGINE]); }
	[[nodiscard]] static uint8_t maxValue(Param p);
	/// Whether an engine reads this setting, for hiding the ones that do nothing
	[[nodiscard]] static bool isUsedBy(Param p, Engine engine);

	/// Raw bytes, for saving and loading. Out of range values are clamped when read.
	std::array<uint8_t, NUM_PARAMS>& bytes() { return params_; }
	[[nodiscard]] const std::array<uint8_t, NUM_PARAMS>& bytes() const { return params_; }
	void clampAll();

	/// Load the 12 bytes saved by the first, kick-and-tom-only version of the drum synth
	void readLegacyDrumBytes(const uint8_t* bytes, int32_t length);

	/// Called after reading a saved patch of length bytes. A sound saved before the drive and decay controls existed
	/// has whatever its params held on their slots, and one saved before GIN's EQ frequency became a control has it in
	/// the patch: needsControlDefaults() says to sort them out (savedBeforeControls(), savedBeforeGinEqControl()).
	void loadedBytes(int32_t length) {
		savedBeforeControls_ = length <= CONTROLS_VERSION;
		savedBeforeGinEqControl_ = length <= GIN_EQ_CONTROL;
		savedBeforeSwitchParams_ = length <= SWITCH_PARAMS;
		params_[CONTROLS_VERSION] = 1;
		params_[GIN_EQ_CONTROL] = 1;
		params_[SWITCH_PARAMS] = 1;
	}
	[[nodiscard]] bool needsControlDefaults() const {
		return savedBeforeControls_ || savedBeforeGinEqControl_ || savedBeforeSwitchParams_;
	}
	[[nodiscard]] bool savedBeforeControls() const { return savedBeforeControls_; }
	[[nodiscard]] bool savedBeforeGinEqControl() const { return savedBeforeGinEqControl_; }
	[[nodiscard]] bool savedBeforeSwitchParams() const { return savedBeforeSwitchParams_; }
	void clearNeedsControlDefaults() {
		savedBeforeControls_ = savedBeforeGinEqControl_ = savedBeforeSwitchParams_ = false;
	}

private:
	void setUltrakikBytes(const ultrakik::Preset& preset);

	std::array<uint8_t, NUM_PARAMS> params_{};
	bool savedBeforeControls_ = false;     ///< Not saved
	bool savedBeforeGinEqControl_ = false; ///< Not saved
	bool savedBeforeSwitchParams_ = false; ///< Not saved
};

// The Bribe engines' switches on params ------------------------------------------------------------------------------
// A switch (a byte of the Patch) that also lives on a control slot's param, so cables, automation and parameter locks
// reach it. The param at 0 follows the byte (sounds saved before, and every engine's defaults); above 0 it picks the
// option itself, the options spread evenly over 1 to 127. Edits write both.

/// The control slot a switch lives on, or -1 for the switches that are only bytes
int32_t switchSlot(Patch::Param p);
/// The option a slot's 0 to 127 value picks, or -1 where it follows the byte
constexpr int32_t switchFromValue(int32_t value, int32_t options) {
	return (value <= 0) ? -1 : std::min<int32_t>(((value - 1) * options) / 127, options - 1);
}
/// The 0 to 127 value at the middle of an option's span
constexpr int32_t switchToValue(int32_t option, int32_t options) {
	return std::clamp<int32_t>(1 + ((2 * option + 1) * 127) / (2 * options), 1, 127);
}
/// The switches an engine reads, overwritten by their params where those pick an option
uint32_t switchSlotsOf(Engine engine); ///< The slots of those switches, a bit each
void applySwitchControls(std::array<uint8_t, Patch::NUM_PARAMS>& effective, const DrumControls& controls,
                         Engine engine);
/// Set an engine's switch slots to follow the bytes
void clearSwitchSlots(DrumControls& controls, Engine engine);

/// The control slot an LXR setting lives on, or -1 for the choices (waves, modes, filter type), which stay in the
/// Patch. The slots are shared between the LXR engines: each engine uses its own settings' slots.
int32_t lxrControlSlot(Patch::Param param);

/// The control (DrumControls slot) an engine has on a shared standard slot, or -1 where it has none (and always for
/// PITCH, which is the Deluge's tuning). LXR Metal, DXIA and DIIA have no pitch envelope.
///
/// The Cyc engines put Sweep and Contour on the pitch envelope's slots on every machine, though they don't sweep pitch
/// on all of them. Sweep / Contour per machine: Kik pitch sweep / sweep length (and the knock), Snr pitch sweep /
/// rattle noise decay, Metal pitch sweep / top end decay, Perc pitch sweep / overtone decay and sweep length, Tone
/// index burst / index fade, Chord wave shape / wave decay, Vtg Snr pitch sweep / body FM depth, Clap spacing crunch /
/// tail decay.
int32_t sharedControlSlot(Engine engine, StandardSlot slot);

/// The controls a patch starts from: its LXR settings, or an XIA engine's defaults
DrumControls controlsFromPatch(const Patch& patch);

/// ULTRAKIK's settings from its controls and patch
ultrakik::Settings ultrakikSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls);

/// RINGS' starting knobs for a model
DrumControls ringsControlsFor(rings::Model model);

/// RINGS on a synth or kit row: at the note, envelope open, and a release that lets it ring out at its damping
RowSetup rowSetupForRings(int32_t dampingKnob);

/// BROPHET's settings from its controls and patch
brophet::Settings brophetSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls);

/// BROPHET's starting knobs: both oscillators full, osc B a few cents up, a little drift
DrumControls brophetControlsFor();

/// BRUNO106's starting knobs: square width, no sub or noise, a little slop
DrumControls bruno106ControlsFor();

/// BRASH101's starting knobs: the saw up, square width, the rest down, a little slop
DrumControls brash101ControlsFor();

/// BROOG's starting knobs: oscillators 1 and 2 full, 2 a hair sharp, oscillator 3 off, a little slop
DrumControls broogControlsFor();

/// A GIN kit sound's continuous settings, as controls
DrumControls ginControlsFor(const gin::KitSound& sound);

/// An ULTRAKIK preset's continuous settings, as controls
DrumControls ultrakikControlsFor(int32_t preset);

/// One row of a TRIBE kit: its voice, its twelve knobs (tribe::Knob order), crush and punch, and how it sits in the
/// kit
struct TribeRow {
	Engine engine;
	std::array<uint8_t, tribe::NUM_KNOBS> knobs;
	uint8_t crush;
	bool punch;
	int16_t transpose; ///< Semitones from middle C
	bool choke;        ///< The hats choke each other
	char const* name;
};

/// A TRIBE kit: a name and its eight rows, bottom first
inline constexpr int32_t kTribeKitRows = 8;
struct TribeKit {
	char const* name;
	std::array<TribeRow, kTribeKitRows> rows;
};
/// The TRIBE kits built in, the first being the one SHIFT + KIT makes
extern const TribeKit kTribeKits[];
extern const int32_t kNumTribeKits;

/// A TRIBE kit row: the voice's starting point when picked in SYNTH MODE (the first row of the first kit with that
/// voice) for row -1, else that row of the first kit
const TribeRow& tribeRow(Engine engine, int32_t row = -1);

/// TRIBE's accent: velocity to ATTACK, as a patch cable user value, on every TRIBE row a kit or SYNTH MODE sets up
inline constexpr int32_t kTribeAccentCable = 20;

/// A TRIBE row's knobs, as controls
DrumControls tribeControlsFor(const TribeRow& row);

/// A TRIBE row's place in its kit: its tuning, choke, and a release that lets its decay ring out
RowSetup rowSetupForTribe(const TribeRow& row);

/// Copy the LXR settings back from the controls into the patch, so switching engine and back keeps them
void storeControlsInPatch(const DrumControls& controls, Patch& patch);

/// What all the voices of a sound play from in one render, read once, by the first of them that needs it: they can only
/// differ in what patch cables bring to a control
struct SoundRender {
	bool ready = false; ///< Sound::render() takes this back before each round of its voices
	uint8_t numCabled = 0;
	uint32_t cabledSlots = 0; ///< The control slots with a patch cable, a bit each
	/// For each source, a number that stands for its patch and these controls, as they are now: a voice that last
	/// played from the same number has nothing to look at. 0 until a voice has found out which it is.
	std::array<uint32_t, 2> generation{};
	DrumControls controls; ///< Before any cables
	struct Cabled {
		uint8_t slot, firstCable, endCable;
	};
	std::array<Cabled, DrumControls::NUM_SLOTS> cabled{};
};
/// The sound being rendered's: only one is at a time
inline SoundRender soundRender;

/// The running state of one drum synth voice. Small and allocation-free, so every Deluge voice can carry one.
class Voice {
public:
	/// Starts a note. It begins on the next render, which brings the controls.
	void trigger(const Patch& patch);

	/// Adds numSamples of output into buffer. basePhaseIncrement is the Deluge's pitch for this note, before the
	/// drum's pitch envelope. amplitude / amplitudeIncrement are the source's gain ramp, as for the other oscillators.
	/// Not for the synth engines: see renderSynth().
	void render(const Patch& patch, const DrumControls& controls, int32_t* buffer, int32_t numSamples,
	            uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	/// Where a kit engine's samples go: added at a gain (q31, for q31 samples) to a mono buffer, or to both sides of a
	/// stereo one. The ith sample's gain is gain + i * step + i * i * curve, i from 1: two levels' straight lines
	/// multiplied
	struct Mix {
		int32_t* out;
		bool stereo;
		int32_t gain;
		int32_t step = 0;
		int32_t curve = 0;

		/// A source's level times a sound's volume (q27), for gainAt(). It has to fit()
		[[nodiscard]] static bool fits(int32_t level, int32_t volume) {
			return (static_cast<int64_t>(level) * volume) >> 32 < (1 << 23);
		}
		[[nodiscard]] static int32_t together(int32_t level, int32_t volume) {
			return static_cast<int32_t>((static_cast<int64_t>(level) * volume) >> 24);
		}
		/// The gain they come to with the voice's overall amplitude: always under 2^28, which leaves room for
		/// madeShift_
		[[nodiscard]] static int32_t gainAt(int32_t levels, int32_t overall) {
			return static_cast<int32_t>((static_cast<int64_t>(levels) * overall) >> 34);
		}
		/// From one gain to another over so many samples
		void go(int32_t levelsFrom, int32_t overallFrom, int32_t levelsTo, int32_t overallTo, int32_t numSamples) {
			gain = gainAt(levelsFrom, overallFrom);
			const int32_t change = gainAt(levelsTo, overallTo) - gain;
			const float perSample = 1.f / static_cast<float>(numSamples);
			float toStep = static_cast<float>(change) * perSample;
			if (levelsFrom != levelsTo && overallFrom != overallTo) {
				// The curve's whole numbers are coarse in a long render, so it's the step that gets the gain to its end
				const float both = (static_cast<float>(levelsTo) - static_cast<float>(levelsFrom))
				                   * static_cast<float>(overallTo - overallFrom);
				const float bend = both * (0x1p-34f * perSample * perSample);
				curve = static_cast<int32_t>(bend + ((bend < 0.f) ? -0.5f : 0.5f));
				toStep -= static_cast<float>(curve * numSamples);
			}
			step = static_cast<int32_t>(toStep);
		}
	};
	/// Whether this is a kit engine going on with its note on the same engine: what mix() and mixOn() are for
	[[nodiscard]] bool isGoing(const Patch& patch) const {
		return static_cast<Engine>(patch.bytes()[Patch::ENGINE]) == settings_.engine && settingsValid_
		       && !pendingTrigger_ && !isSynthEngine(settings_.engine) && !isRings(settings_.engine);
	}
	[[nodiscard]] bool hasMade(int32_t numSamples) const { return madeLeft() >= numSamples; }
	/// The next samples of those made (hasMade())
	void mix(Mix& to, int32_t numSamples);
	/// The same when there aren't enough: makes more, as render() does
	void mixOn(const Patch& patch, const DrumControls& controls, uint32_t basePhaseIncrement, Mix& to,
	           int32_t numSamples);

	/// render() for the engines that are synths (isSynthEngine()). controls is now.controls itself, or this voice's own
	/// if cables move any of them. source says which of now.generation goes with the patch.
	void renderSynth(const Patch& patch, SoundRender& now, int32_t source, const DrumControls& controls,
	                 int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
	                 int32_t amplitudeIncrement);
	/// The same for an engine that works ahead (the kits and RINGS, 64 samples at a time) while what it has lasts,
	/// which needs no controls: it only looks at them for its next ones. False, and nothing done, if it's time for
	/// render().
	[[nodiscard]] bool renderAhead(const Patch& patch, int32_t* buffer, int32_t numSamples, int32_t amplitude,
	                               int32_t amplitudeIncrement) {
		const auto engine = static_cast<Engine>(patch.bytes()[Patch::ENGINE]);
		if (madeLeft() >= numSamples && engine == settings_.engine && !pendingTrigger_) {
			Mix to{.out = buffer, .stereo = false, .gain = amplitude, .step = amplitudeIncrement};
			mix(to, numSamples);
			return true;
		}
		return ringsPlays_ && isRings(engine)
		       && rings::renderMade(*rings_, buffer, numSamples, amplitude, amplitudeIncrement);
	}

	/// The same, but over what's in the buffer instead of added to it
	[[nodiscard]] bool putAhead(const Patch& patch, int32_t* buffer, int32_t numSamples, int32_t amplitude,
	                            int32_t amplitudeIncrement) {
		const auto engine = static_cast<Engine>(patch.bytes()[Patch::ENGINE]);
		if (madeLeft() >= numSamples && engine == settings_.engine && !pendingTrigger_) {
			Mix to{.out = buffer, .stereo = false, .gain = amplitude, .step = amplitudeIncrement};
			__builtin_memset(buffer, 0, numSamples * sizeof(int32_t));
			mix(to, numSamples);
			return true;
		}
		return ringsPlays_ && isRings(engine)
		       && rings::putMade(*rings_, buffer, numSamples, amplitude, amplitudeIncrement);
	}

	/// True once a kit engine's own envelope has finished and been played, so the Deluge voice can be freed
	[[nodiscard]] bool finished() const { return xiaFinished_ && madeLeft() == 0; }
	/// A render is coming up: have what a synth engine's reads first brought into the cache meanwhile (three lines)
	void fetch() const {
		const auto* const hot = reinterpret_cast<const uint8_t*>(&xiaEngine_);
		__builtin_prefetch(hot);
		__builtin_prefetch(hot + 32);
		__builtin_prefetch(hot + 64);
	}
	/// True once the engine's own decay has fallen 40 dB, so culling can treat the voice like a releasing one
	[[nodiscard]] bool quiet() const;

	/// RINGS keeps its resonators (with their delay lines, tens of KB) apart from this voice: the Deluge voice gives it
	/// one, or nullptr when it's on another engine. Not owned.
	void setRings(rings::Voice* rings) {
		if (rings != rings_) {
			rings_ = rings;
			ringsReady_ = ringsPlays_ = false;
		}
	}
	[[nodiscard]] rings::Voice* ringsVoice() const { return rings_; }

	/// BROPHET's poly mod envelope: the Deluge voice's envelope 2 as a patch source (-2^31 to 2^31), before each render
	void setPolyModEnvelope(int32_t sourceValue) { polyModEnvelope_ = sourceValue; }

private:
	/// Patch values after knob offsets, turned into the numbers the render loop wants
	struct Settings {
		Engine engine;
		Wave oscWave, modWave, mod2Wave;
		bool mixMode;
		float fmDepth;               ///< The drum engine's, of its most
		std::array<float, 2> ratios; ///< The mod oscs' pitches to the note's
		float pitchDecayPerTick, pitchSlope, pitchAmount;
		float snapPerTick, snapAmount;
		int32_t mainLevel, modLevel, mod2Level; ///< q31. The snare's modLevel is its noise.
		int32_t bendUp;                         ///< How far up what modulates the main osc goes
		uint32_t noisePhaseIncrement;
		NoiseFilter noiseFilter;
		lxr::NoiseFilterCoefs filter; ///< The noise filter's coefficients
		uint8_t transientMode;
		float transientVolume;
		int16_t transientLevel; ///< The same, q15
		uint32_t transientPhaseIncrement;
	};

	struct Osc {
		uint32_t phase = 0;
		uint32_t phaseIncrement = 0;
		int32_t held = 0; ///< Current sample-and-hold value, for noise
	};

	/// The kits' engines work a block ahead. Each of these makes numSamples (a whole number of eights) of q31 into out.
	/// (makeXia: xia::kBlockSize of them.)
	void makeXia(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
	             uint32_t basePhaseIncrement);
	void startXia(Engine engine);
	void makeLxr(int32_t* out, int32_t numSamples, uint32_t basePhaseIncrement, int32_t driveKnob, int32_t decayKnob);
	void makeCyc(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
	             int32_t numSamples, uint32_t basePhaseIncrement);
	void makeGin(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
	             int32_t numSamples, uint32_t basePhaseIncrement);
	void makeUltrakik(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
	                  int32_t numSamples, uint32_t basePhaseIncrement);
	void makeTribe(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
	               int32_t numSamples, uint32_t basePhaseIncrement);
	/// The engine that plays, given its memory (clean, if another had it) and any new note
	void readyKit();
	/// Makes the next block, enough for as many of numSamples as fit in one, or a whole one with nothing moving
	void makeBlock(const DrumControls& controls, int32_t numSamples, uint32_t basePhaseIncrement, bool moving);
	/// How much of the block is still to be handed out
	[[nodiscard]] int32_t madeLeft() const { return kBlock - madeFrom_; }
	void renderRings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
	                 int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	/// BROPHET's state if another engine had its place, and a new note
	void startBrophet(const DrumControls& controls);
	void renderBrophet(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
	                   int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	void renderBruno106(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
	                    int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	/// A new note, in clean memory if another engine had it
	[[gnu::noinline]] void startBroog(const DrumControls& controls);
	void renderBroog(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
	                 int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	void renderBrash101(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
	                    int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);

	void updateSettings(const Patch& patch, const DrumControls& controls);
	void makeSettings(const Patch& patch, const DrumControls& controls);
	/// renderSynth()'s, when the generation isn't the one it had. True if nothing has moved after all.
	bool takeUp(const Patch& patch, uint32_t& generation, const DrumControls& shared, const DrumControls& own,
	            uint32_t cabledSlots);
	void startLxr();
	/// The next n samples of an LXR voice, by how long the pitch holds still
	void nextStretches(uint32_t basePhaseIncrement, int32_t n, lxr::Stretches& to);
	void play(Wave w, Osc& osc, const lxr::Stretches& s, const int32_t* bend, int16_t* out);
	template <typename Put>
	void hold(Osc& osc, uint32_t increment, int32_t from, int32_t to, Put put);

	// Each writes n samples, a whole number of eights, q15
	// (true: with a second one, both to be mixed at their levels)
	bool renderDrum(const lxr::Stretches& stretches, int32_t n, int16_t* out, int16_t* mod);
	bool renderSnare(const lxr::Stretches& stretches, int32_t n, int16_t* out, int16_t* noise);
	void renderMetal(const lxr::Stretches& stretches, int32_t n, int16_t* out);
	bool readTransient(int8_t* out, int32_t n);

	Settings settings_{};
	bool settingsValid_ = false;
	uint8_t patchPart_ = 0; ///< Which quarter of the patch updateSettings() compares next
	// The patch and controls settingsFrom_ came from, so an unchanged buffer skips working the bytes out again
	std::array<uint8_t, Patch::NUM_PARAMS> rawPatch_{};
	std::array<int32_t, DrumControls::NUM_SLOTS> rawControls_{};
	uint32_t switchSlots_ = 0; ///< The control slots that pick a switch on this engine, a bit each

	Osc main_, mod_, mod2_, noise_;
	uint32_t transientPhase_ = 0;
	int32_t fmDepth_ = 0; ///< q15, of the last tick
	float pitchEnvelope_ = 0;
	float snapEnvelope_ = 0;
	std::array<float, 2> filterState_{};
	uint32_t tickBase_ = 0xFFFFFFFFu; ///< The pitch the last tick settled at, all ones while anything still moves
	uint32_t random_ = 0x12345678;
	int32_t samplesUntilTick_ = 0;

	// From here to the engine's own state is what a synth engine's every render looks at: a cache line or two, on from
	// the end of the patch's bytes, where those engines' switches are
	std::array<uint8_t, Patch::NUM_PARAMS> settingsFrom_{}; ///< Effective bytes settings_ was built from
	Engine xiaEngine_ = Engine::DRUM;                       ///< The XIA engine xia_ holds, or DRUM for none
	bool cycReady_ = false;                                 ///< xia_ holds a Cyc engine's state
	bool ginReady_ = false;                                 ///< xia_ holds GIN's state
	bool ultrakikReady_ = false;                            ///< xia_ holds ULTRAKIK's state
	bool brophetReady_ = false;                             ///< xia_ holds BROPHET's state
	bool bruno106Ready_ = false;                            ///< xia_ holds BRUNO106's state
	bool broogReady_ = false;                               ///< xia_ holds BROOG's state
	bool brash101Ready_ = false;                            ///< xia_ holds BRASH101's state
	bool tribeReady_ = false;                               ///< xia_ holds TRIBE's state
	bool xiaFinished_ = false;
	bool pendingTrigger_ = false;
	/// The synth engines: nothing in the patch or the controls has moved since this voice's last render, so what its
	/// engine worked out from them still holds (if the engine had its memory then: see the ...Ready_ flags)
	bool held_ = false;
	bool wasCabled_ = false;       ///< Cables moved the controls it last played from
	Engine engine_ = Engine::DRUM; ///< settings_.engine again, for renderSynth() to have it here
	uint32_t generation_ = 0;      ///< The SoundRender::generation settings_ and rawControls_ are from, 0 for none
	int32_t polyModEnvelope_ = INT32_MIN; ///< BROPHET's poly mod envelope, as the Deluge gives it
	static constexpr int32_t kBlock = 64; ///< How far ahead the kits' engines work (see made_)
	int32_t madeFrom_ = kBlock;

	// Only one engine plays at a time, so their states share the memory
	union {
		xia::TiaVoice tia;
		xia::IiaVoice iia;
		cyc::Voice cyc;
		gin::Voice gin;
		ultrakik::Voice ultrakik;
		brophet::Voice brophet;
		bruno106::DcoVoice bruno106Dco;
		broog::Voice broog;
		brash101::VcoVoice brash101Vco;
		tribe::Voice tribe;
	} xia_{};
	/// What a kit engine has made ahead, q31, up to the end of the block (madeFrom_ is where the part not yet handed
	/// out starts)
	static_assert(kBlock % xia::kBlockSize == 0, "The XIA engines only make whole blocks of their own");
	alignas(16) std::array<int32_t, kBlock> made_{};
	uint32_t madePitch_ = 0;             ///< The pitch it was made at
	bool kitSettled_ = false;     ///< A kit engine's last block came from the settings, controls and note there still are
	uint8_t madeShift_ = 2;              ///< How far up the amplitude goes for it
	rings::Voice* rings_ = nullptr;      ///< RINGS' state, given by the Deluge voice
	bool ringsReady_ = false;            ///< rings_ has been reset since it was given
	int32_t lxrLevel_ = INT32_MAX;       ///< The LXR voices' decay, q31
	float lxrGain_ = 1.f;                ///< The LXR voices' drive gain
	int32_t lxrKnobs_ = -1;              ///< The drive and decay knobs that and these were worked out for:
	std::array<int16_t, 8> lxrPowers_{}; ///< The first eight samples of the decay, q15
	int32_t lxrFallEight_ = 0;           ///< whole::fall()'s step for eight samples
	int32_t lxrFallBlock_ = 0;           ///< and for a block
	int16_t lxrFall_ = 0;                ///< How much of it goes in eight, q15
	bool lxrQuiet_ = false;              ///< The LXR voices' decay has fallen 40 dB
	bool xiaTrigger_ = false;
	bool ringsPlays_ = false; ///< rings_ sounds, with no new note for it to start
};

} // namespace deluge::dsp::drum_synth
