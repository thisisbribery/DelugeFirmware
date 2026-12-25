/*
 * Drum synth voices for the Deluge, ported from the drum, snare, cymbal and hi-hat voices of the LXR-02 firmware.
 *
 * Portions Copyright (C) 2012-2026 Erica Synths (LXR firmware, GPL-3.0-only).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * This is a modified version of the LXR firmware voices (DrumVoice.c, Snare.c, CymbalVoice.c, HiHat.c,
 * Oscillator.c, Decay.c, snapEg.c and transientGenerator.c). It is licensed under the GNU General Public License
 * version 3, with the additional terms in the LXR firmware's NOTICE.md.
 *
 * What was changed for the Deluge:
 * - Oscillators run on the Deluge's 32-bit phase and q31 sample format instead of int16.
 * - The amp envelope, main filter, distortion and decimation are left to the Deluge's own Sound. Only the parts that
 *   make each LXR voice sound like itself are kept: the mod oscs and FM, the pitch envelope, the snap envelope, the
 *   transient generator, and the snare's own noise filter.
 * - The cymbal and hi-hat share one engine. Open and closed hats are two kit rows in the Deluge's choke mode, rather
 *   than one voice with two decays.
 * - Envelopes tick every 16 samples rather than every 64, with their rates scaled to match.
 * - Saw and square are naive rather than band-limited.
 * - The snare noise filter is a plain TPT state variable filter with low, high and band pass outputs.
 *
 * The TIA and IIA engines are not LXR code: they are in xia.cpp, and only hooked in here. Nor are the Cyc engines,
 * which are in cyc.cpp, GIN, in gin.cpp, ULTRAKIK, in ultrakik.cpp, or RINGS, in rings.cpp (MIT, Mutable Instruments).
 */

#include "dsp/drum_synth/drum_synth.h"
#include "definitions.h"
#include "dsp/drum_synth/dco_plain.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <limits>
#include <tuple>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

extern "C" const int8_t drumSynthTransientData[deluge::dsp::drum_synth::kNumTransientSamples][2205];
// The envelope rates, from util/lookuptables. Declared here so this file stays free of the GUI headers, and can be unit
// tested on its own.
extern const int32_t releaseRateTable64[65];

namespace deluge::dsp::drum_synth {

namespace {

constexpr float kSampleRate = 44100.f;
constexpr int32_t kTickSamples = 16;
/// The LXR runs its envelopes once per 64-sample block. We tick four times as often, so rates are scaled down.
constexpr float kTickScale = kTickSamples / 64.f;
constexpr uint32_t kTransientEnd = 2205u << 20;
constexpr uint32_t kQuarterCycle = 1u << 30;
constexpr float kMaxPhaseIncrement = 2147483647.f; // Nyquist

constexpr float kSnapMax = 24.f;
constexpr float kSnapReduction = 0.2f;
constexpr float kPitchAmountFactor = 32.f;
constexpr float kNoiseMaxRate = 22000.f;
constexpr float kNoiseGain = 0.9f;
constexpr float kCutoffMin = 30.f;
constexpr float kCutoffMax = 16000.f;
/// A voice is done once its own decay is 60 dB down, and counts as quiet for culling at 40 dB
constexpr float kEndLevel = 1e-3f;
constexpr float kQuietLevel = 0.01f;

int32_t toQ31(float f) {
	return static_cast<int32_t>(std::clamp(f, -1.f, 1.f) * 2147483647.f);
}

uint32_t toPhaseIncrement(float f) {
	return static_cast<uint32_t>(std::clamp(f, 0.f, kMaxPhaseIncrement));
}

/// LXR DecayEg_calcTime(), including its x2 for the 64-sample block size
float pitchDecayFromParam(uint8_t value) {
	constexpr float k = 2 * 0.99f / (1.f - 0.99f);
	const float v = value / 127.f;
	const float perBlock = std::min((1.f - ((1.f + k) * v / (1.f + k * v))) * 2.f, 1.f);
	return perBlock * kTickScale;
}

/// LXR DecayEg_setSlope(). Clamped so 127 doesn't divide by zero.
float pitchSlopeFromParam(uint8_t value) {
	const float amount = std::min(((value / 127.f) - 0.5f) * 2, 0.99f);
	return 2 * amount / (1 - amount);
}

float ratioFromParams(uint8_t coarse, uint8_t fine) {
	const float semitones = (coarse - 64) + (fine - 64) / 64.f;
	return exp2f(semitones / 12.f);
}

} // namespace

// Patch ---------------------------------------------------------------------------------------------------------------

void Patch::setPreset(Preset preset) {
	params_[ENGINE] = static_cast<uint8_t>(Engine::DRUM);
	params_[OSC_WAVE] = static_cast<uint8_t>(Wave::SINE);
	params_[PITCH_AMOUNT] = 0;
	params_[PITCH_DECAY] = 64;
	params_[PITCH_SLOPE] = 64;
	params_[MIX_MODE] = 0;
	params_[FM_AMOUNT] = 0;
	params_[MOD_WAVE] = static_cast<uint8_t>(Wave::SINE);
	params_[MOD_COARSE] = 64;
	params_[MOD_FINE] = 64;
	params_[FM2_AMOUNT] = 0;
	params_[MOD2_WAVE] = static_cast<uint8_t>(Wave::NOISE);
	params_[MOD2_COARSE] = 64;
	params_[MOD2_FINE] = 64;
	params_[NOISE_MIX] = 0;
	params_[NOISE_PITCH] = 127;
	params_[NOISE_FILTER_TYPE] = static_cast<uint8_t>(NoiseFilter::LOW_PASS);
	params_[NOISE_CUTOFF] = 127;
	params_[NOISE_RESONANCE] = 0;
	params_[TRANS_MODE] = kTransientSnap;
	params_[TRANS_VOLUME] = 0;
	params_[TRANS_PITCH] = 64;
	setXiaPreset(Engine::TIA, 0);
	params_[ENGINE] = static_cast<uint8_t>(Engine::DRUM);
	params_[CONTROLS_VERSION] = 1;
	params_[SWITCH_PARAMS] = 1;
	params_[GIN_WAVE] = static_cast<uint8_t>(gin::Wave::SINE);
	params_[GIN_MOD_MODE] = static_cast<uint8_t>(gin::ModMode::DECAY);
	params_[GIN_NOISE_ENV] = static_cast<uint8_t>(gin::NoiseEnv::EXP);
	params_[GIN_EQ_FREQ] = 64;
	params_[GIN_EQ_GAIN] = 64;
	params_[GIN_LEVEL] = 102;
	setUltrakikBytes(ultrakik::kPresets[ultrakik::kDefaultPreset]);

	switch (preset) {
	case Preset::KICK:
		params_[MOD_COARSE] = 64 + 12;
		params_[FM_AMOUNT] = 30;
		params_[PITCH_DECAY] = 55;
		params_[PITCH_SLOPE] = 20;
		params_[PITCH_AMOUNT] = 45;
		params_[TRANS_MODE] = kTransientSnap;
		params_[TRANS_VOLUME] = 60;
		break;

	case Preset::LOW_TOM:
		params_[MOD_COARSE] = 64 + 7;
		params_[FM_AMOUNT] = 40;
		params_[PITCH_DECAY] = 70;
		params_[PITCH_SLOPE] = 40;
		params_[PITCH_AMOUNT] = 28;
		params_[TRANS_MODE] = kTransientSampleFirst;
		params_[TRANS_VOLUME] = 40;
		params_[TRANS_PITCH] = 40;
		break;

	case Preset::HIGH_TOM:
		params_[MOD_COARSE] = 64 + 19;
		params_[FM_AMOUNT] = 36;
		params_[PITCH_DECAY] = 68;
		params_[PITCH_SLOPE] = 40;
		params_[PITCH_AMOUNT] = 24;
		params_[TRANS_MODE] = kTransientSampleFirst + 1;
		params_[TRANS_VOLUME] = 40;
		params_[TRANS_PITCH] = 60;
		break;

	case Preset::SNARE:
		params_[ENGINE] = static_cast<uint8_t>(Engine::SNARE);
		params_[OSC_WAVE] = static_cast<uint8_t>(Wave::TRIANGLE);
		params_[PITCH_AMOUNT] = 34;
		params_[PITCH_DECAY] = 58;
		params_[PITCH_SLOPE] = 30;
		params_[NOISE_MIX] = 72;
		params_[NOISE_PITCH] = 127;
		params_[NOISE_FILTER_TYPE] = static_cast<uint8_t>(NoiseFilter::HIGH_PASS);
		params_[NOISE_CUTOFF] = 85; // about 2 kHz
		params_[NOISE_RESONANCE] = 25;
		params_[TRANS_MODE] = kTransientSampleFirst + 1;
		params_[TRANS_VOLUME] = 55;
		break;

	case Preset::CLOSED_HAT:
	case Preset::OPEN_HAT:
		// Two detuned squares and a fast sample-and-hold noise, after the 808's bank of square oscs
		params_[ENGINE] = static_cast<uint8_t>(Engine::METAL);
		params_[OSC_WAVE] = static_cast<uint8_t>(Wave::SQUARE);
		params_[MOD_WAVE] = static_cast<uint8_t>(Wave::SQUARE);
		params_[MOD_COARSE] = 64 + 7;
		params_[MOD_FINE] = 115;
		params_[FM_AMOUNT] = 90;
		params_[MOD2_WAVE] = static_cast<uint8_t>(Wave::NOISE);
		params_[MOD2_COARSE] = 64 + 40;
		params_[FM2_AMOUNT] = 70;
		params_[TRANS_MODE] = kTransientOffset;
		params_[TRANS_VOLUME] = 20;
		break;

	case Preset::CYMBAL:
		params_[ENGINE] = static_cast<uint8_t>(Engine::METAL);
		params_[OSC_WAVE] = static_cast<uint8_t>(Wave::SQUARE);
		params_[MOD_WAVE] = static_cast<uint8_t>(Wave::SQUARE);
		params_[MOD_COARSE] = 64 + 5;
		params_[MOD_FINE] = 90;
		params_[FM_AMOUNT] = 100;
		params_[MOD2_WAVE] = static_cast<uint8_t>(Wave::NOISE);
		params_[MOD2_COARSE] = 64 + 40;
		params_[FM2_AMOUNT] = 70;
		params_[TRANS_MODE] = kTransientOffset;
		params_[TRANS_VOLUME] = 10;
		break;

	case Preset::PERC:
		// A short, woody block above the toms: the modulator off the harmonic series, a quick drop and a click
		params_[MOD_COARSE] = 64 + 16;
		params_[FM_AMOUNT] = 52;
		params_[PITCH_DECAY] = 40;
		params_[PITCH_SLOPE] = 40;
		params_[PITCH_AMOUNT] = 18;
		params_[TRANS_MODE] = kTransientSampleFirst + 2;
		params_[TRANS_VOLUME] = 50;
		params_[TRANS_PITCH] = 80;
		break;

	default:
		break;
	}
}

void Patch::setXiaPreset(Engine engine, uint8_t variant) {
	params_[ENGINE] = static_cast<uint8_t>(engine);
	params_[XIA_VARIANT] = std::min<uint8_t>(variant, 2);
	params_[XIA_PUNCH] = xiaPresetFor(engine, params_[XIA_VARIANT]).punch ? 1 : 0;
}

void Patch::setUltrakikBytes(const ultrakik::Preset& preset) {
	params_[UK_WAVE] = static_cast<uint8_t>(preset.wave);
	params_[UK_DRIVE_TYPE] = static_cast<uint8_t>(preset.driveType);
	params_[UK_CLICK_TYPE] = static_cast<uint8_t>(preset.clickType);
	params_[UK_CRUSH] = preset.crush;
	params_[UK_BEND_TIME] = preset.bendTime;
	params_[UK_SNAP] = preset.snap;
}

void Patch::setUltrakikPreset(int32_t preset) {
	params_[ENGINE] = static_cast<uint8_t>(Engine::ULTRAKIK);
	setUltrakikBytes(ultrakik::kPresets[std::clamp<int32_t>(preset, 0, ultrakik::kNumPresets - 1)]);
}

void Patch::setRingsModel(rings::Model model) {
	params_[ENGINE] = static_cast<uint8_t>(Engine::RINGS);
	params_[RINGS_MODEL] =
	    std::min<uint8_t>(static_cast<uint8_t>(model), static_cast<uint8_t>(rings::Model::NUM_MODELS) - 1);
}

void Patch::setBrophet() {
	params_[ENGINE] = static_cast<uint8_t>(Engine::BROPHET);
	params_[BROPHET_WAVE_A] = static_cast<uint8_t>(brophet::WaveA::SAW);
	params_[BROPHET_WAVE_B] = static_cast<uint8_t>(brophet::WaveB::SAW);
	params_[BROPHET_SYNC] = 0;
	params_[BROPHET_LOW_B] = 0;
	params_[BROPHET_FIXED_B] = 0;
	params_[BROPHET_PM_DEST] = static_cast<uint8_t>(brophet::PolyModDest::FREQ_A);
}

void Patch::setBruno106() {
	params_[ENGINE] = static_cast<uint8_t>(Engine::BRUNO106);
	params_[BRUNO_SAW] = 1;
	params_[BRUNO_PULSE] = 0;
	params_[BRUNO_HPF] = static_cast<uint8_t>(bruno106::Hpf::FLAT);
}

void Patch::setBroog() {
	params_[ENGINE] = static_cast<uint8_t>(Engine::BROOG);
	params_[BROOG_WAVE1] = static_cast<uint8_t>(broog::Wave::SAW);
	params_[BROOG_WAVE2] = static_cast<uint8_t>(broog::Wave::SAW);
	params_[BROOG_WAVE3] = static_cast<uint8_t>(broog::Wave::SAW);
	params_[BROOG_RANGE1] = static_cast<uint8_t>(broog::Range::R8);
	params_[BROOG_RANGE2] = static_cast<uint8_t>(broog::Range::R8);
	params_[BROOG_RANGE3] = static_cast<uint8_t>(broog::Range::R16);
	params_[BROOG_OSC3_KEYS] = 1;
	params_[BROOG_OSC_MOD] = 0;
	params_[BROOG_FILTER_MOD] = 0;
	params_[BROOG_PINK] = 0;
	params_[BROOG_SYNC] = 0;
	params_[BROOG_DECAY_SW] = 0;
	params_[BROOG_MIX_OFF] = 0;
}

void Patch::setBrash101() {
	params_[ENGINE] = static_cast<uint8_t>(Engine::BRASH101);
	params_[BRASH_SUB_MODE] = static_cast<uint8_t>(brash101::SubMode::OCT1);
}

void Patch::setTribe(const TribeRow& r) {
	params_[ENGINE] = static_cast<uint8_t>(r.engine);
	params_[TR_CRUSH] = r.crush;
	params_[XIA_PUNCH] = r.punch ? 1 : 0;
}

void Patch::setCycPreset(Engine engine) {
	params_[ENGINE] = static_cast<uint8_t>(engine);
	params_[XIA_PUNCH] = 0;
}

namespace {
/// A GIN setting, 0 to 1, as a knob value with the Cycles' 8.8 resolution
int32_t ginKnob(float x) {
	return static_cast<int32_t>(std::clamp(x, 0.f, 1.f) * 0x7F00 + 0.5f);
}
/// A byte setting, 0 to 127
uint8_t ginByte(float x) {
	return static_cast<uint8_t>(std::clamp(x, 0.f, 1.f) * 127.f + 0.5f);
}
} // namespace

void Patch::setGinSound(const gin::KitSound& sound) {
	params_[ENGINE] = static_cast<uint8_t>(Engine::GIN);
	params_[GIN_WAVE] = static_cast<uint8_t>(sound.wave);
	params_[GIN_MOD_MODE] = static_cast<uint8_t>(sound.modMode);
	params_[NOISE_FILTER_TYPE] = static_cast<uint8_t>(sound.noiseFilter);
	params_[GIN_NOISE_ENV] = static_cast<uint8_t>(sound.noiseEnv);
	params_[GIN_EQ_FREQ] = ginByte(sound.eqFreq);
	// 64 is exactly flat
	params_[GIN_EQ_GAIN] = (sound.eqGain <= 0.5f) ? static_cast<uint8_t>(sound.eqGain * 128.f + 0.5f)
	                                              : static_cast<uint8_t>(64 + (sound.eqGain - 0.5f) * 126.f + 0.5f);
	params_[GIN_LEVEL] = ginByte(sound.level);
}

DrumControls ginControlsFor(const gin::KitSound& sound) {
	using S = DrumControls;
	DrumControls c;
	c.values[S::GIN_MIX] = S::fromKnob(ginKnob(sound.mix));
	c.values[S::GIN_NOISE_FREQ] = S::fromKnob(ginKnob(sound.noiseFreq));
	c.values[S::GIN_MOD_RATE] = S::fromKnob(ginKnob(sound.modRate));
	const float amount = std::clamp(sound.modAmount, -1.f, 1.f);
	c.values[S::GIN_MOD_AMOUNT] =
	    S::fromKnob(0x4000 + static_cast<int32_t>(amount * ((amount < 0.f) ? 0x4000 : 0x3F00)));
	c.values[S::GIN_DRIVE] = S::fromKnob(ginKnob(sound.drive));
	c.values[S::GIN_NOISE_DECAY] = S::fromKnob(ginKnob(sound.noiseDecay));
	c.values[S::GIN_NOISE_RES] = S::fromKnob(ginKnob(sound.noiseQ));
	c.values[S::GIN_NOISE_ATTACK] = S::fromKnob(ginKnob(sound.noiseAttack));
	c.values[S::GIN_TONE_ATTACK] = S::fromKnob(ginKnob(sound.toneAttack));
	c.values[S::COMMON_DECAY] = S::fromValue(64);
	c.values[S::GIN_TONE_DECAY] = S::fromKnob(ginKnob(sound.toneDecay));
	c.values[S::GIN_EQ_FREQ] = S::fromKnob(ginKnob(sound.eqFreq));
	return c;
}

DrumControls ultrakikControlsFor(int32_t preset) {
	static_assert(static_cast<int32_t>(DrumControls::UK_SWEEP) == ultrakik::SWEEP
	                  && static_cast<int32_t>(DrumControls::UK_SUB) == ultrakik::SUB,
	              "ULTRAKIK's presets list their knobs in slot order");
	const ultrakik::Preset& p = ultrakik::kPresets[std::clamp<int32_t>(preset, 0, ultrakik::kNumPresets - 1)];
	DrumControls c;
	for (int32_t i = 0; i < ultrakik::NUM_KNOBS; i++) {
		c.values[i] = DrumControls::fromValue(p.knobs[i]);
	}
	return c;
}

RowSetup rowSetupForGinSound(const gin::KitSound& sound, gin::KitRow kitRow) {
	// Kit rows play at middle C
	const float semitones = 12.f * log2f(sound.hz / 261.6256f);
	const int32_t whole = static_cast<int32_t>(std::floor(semitones + 0.5f));
	const int32_t cents = static_cast<int32_t>(std::floor((semitones - whole) * 100.f + 0.5f));
	// The envelope opens for the engine's own envelopes, its release fitted to the longer layer heard, as for the
	// other engines (envelopeReleaseFor())
	auto attack = [](float x) { return (x <= 0.f) ? 0.f : x * 0.03981072f * powf(10.f, 2.4f * x); };
	auto decay = [](float x) { return 0.01f * powf(1000.f, x); };
	float t60 = 0.f;
	if (sound.mix < 1.f) {
		t60 = attack(sound.toneAttack) + decay(sound.toneDecay);
	}
	if (sound.mix > 0.f) {
		const float noise = attack(sound.noiseAttack) + decay(sound.noiseDecay);
		t60 = std::max(t60, (sound.noiseEnv == gin::NoiseEnv::LINEAR) ? noise * (2.f / 3.f) : noise);
	}
	const bool choke = kitRow == gin::HAT1 || kitRow == gin::HAT2;
	RowSetup row{static_cast<int16_t>(whole), 30, -1, choke, 5, 0, 50, envelopeReleaseFor(t60)};
	row.cents = static_cast<int8_t>(cents);
	row.kick = kitRow == gin::KICK;
	return row;
}

namespace {
/// Knob value that puts Cyc Chord's Shape on a chord shape
constexpr int32_t chordShapeKnob(int32_t shape) {
	return (shape * 128 + cyc::kNumChordShapes - 1) / cyc::kNumChordShapes;
}

/// The Cyc engines' starting knobs: Color, Shape, Sweep and Contour as the original machines start, then a longer amp
/// decay than theirs
constexpr std::array<std::array<uint8_t, 5>, static_cast<size_t>(cyc::Kind::NUM_KINDS)> kCycDefaults{{
    {10, 16, 16, 24, 50},                // Cyc Kik
    {0, 127, 8, 0, 60},                  // Cyc Snr
    {16, 46, 48, 0, 50},                 // Cyc Metal
    {15, 38, 100, 64, 52},               // Cyc Perc
    {24, 40, 38, 52, 64},                // Cyc Tone
    {32, chordShapeKnob(3), 43, 24, 80}, // Cyc Chord
    {0, 110, 74, 80, 60},                // Vtg Snr
    {24, 25, 46, 37, 56},                // clap eng
}};
constexpr int32_t kCycDefaultDrive = 100;

} // namespace

DrumControls DrumControls::defaultsFor(Engine engine) {
	// The Model:Cycles' own defaults, except that the engine's decay holds: the Deluge envelope does the shaping
	if (isGin(engine)) {
		return ginControlsFor(gin::defaultSound());
	}
	DrumControls c;
	if (isUltrakik(engine)) {
		return ultrakikControlsFor(ultrakik::kDefaultPreset);
	}
	if (isRings(engine)) {
		return ringsControlsFor(rings::Model::MODAL);
	}
	if (isBrophet(engine)) {
		return brophetControlsFor();
	}
	if (isBruno106(engine)) {
		return bruno106ControlsFor();
	}
	if (isBroog(engine)) {
		return broogControlsFor();
	}
	if (isBrash101(engine)) {
		return brash101ControlsFor();
	}
	if (isTribe(engine)) {
		return tribeControlsFor(tribeRow(engine));
	}
	if (isCyc(engine)) {
		// The Cyc engines start where the originals do, their own amp decay included
		const auto& d = kCycDefaults[static_cast<size_t>(cycKind(engine))];
		for (int32_t i = 0; i < cyc::kNumMacros; i++) {
			c.values[CYC_MACRO1 + i] = fromValue(d[i]);
		}
		for (int32_t i = CYC_DRIVE + 1; i < NUM_SLOTS; i++) {
			c.values[i] = fromValue(64);
		}
		c.values[CYC_DRIVE] = fromValue(kCycDefaultDrive);
		c.values[COMMON_DECAY] = fromValue(d[4]);
		c.values[LXR_DRIVE] = fromValue(0);
		return c;
	}
	c.values[DRIVE] = fromValue(0);
	c.values[ENGINE_DECAY] = fromValue(127);
	// The LXR voices' drive and decay start neutral: no drive, decay holding
	c.values[COMMON_DECAY] = fromValue(127);
	c.values[LXR_DRIVE] = fromValue(0);
	if (engine == Engine::IIA) {
		c.values[IIA_WEIGHT] = fromValue(30);
		c.values[IIA_ALLOY] = fromValue(50);
		c.values[IIA_SHAPE] = fromValue(0);
		c.values[IIA_STRIKE] = fromValue(0);
		c.values[6] = fromValue(64);
		c.values[7] = fromValue(64);
	}
	else {
		c.values[TIA_BLENDEX1] = fromValue(0);
		c.values[TIA_BLENDEX2] = fromValue(0);
		c.values[TIA_BLENDEX3] = fromValue(0);
		c.values[TIA_FREQ1] = fromValue(64);
		c.values[TIA_FREQ2] = fromValue(64);
		c.values[TIA_FREQ3] = fromValue(64);
	}
	return c;
}

uint8_t Patch::maxValue(Param p) {
	switch (p) {
	case ENGINE:
		return static_cast<uint8_t>(Engine::NUM_ENGINES) - 1;
	case OSC_WAVE:
	case MOD_WAVE:
	case MOD2_WAVE:
		return static_cast<uint8_t>(Wave::NUM_WAVES) - 1;
	case MIX_MODE:
		return 1;
	case NOISE_FILTER_TYPE:
		return static_cast<uint8_t>(NoiseFilter::NUM_FILTERS) - 1;
	case TRANS_MODE:
		return kNumTransientModes - 1;
	case XIA_VARIANT:
		return 2;
	case GIN_WAVE:
		return static_cast<uint8_t>(gin::Wave::NUM_WAVES) - 1;
	case GIN_MOD_MODE:
		return static_cast<uint8_t>(gin::ModMode::NUM_MODES) - 1;
	case GIN_NOISE_ENV:
		return static_cast<uint8_t>(gin::NoiseEnv::NUM_ENVS) - 1;
	case UK_WAVE:
		return static_cast<uint8_t>(ultrakik::Wave::NUM_WAVES) - 1;
	case UK_DRIVE_TYPE:
		return static_cast<uint8_t>(ultrakik::DriveType::NUM_TYPES) - 1;
	case UK_CLICK_TYPE:
		return static_cast<uint8_t>(ultrakik::Click::NUM_CLICKS) - 1;
	case RINGS_MODEL:
		return static_cast<uint8_t>(rings::Model::NUM_MODELS) - 1;
	case RINGS_POLY:
		return 1;
	case BROPHET_WAVE_A:
		return static_cast<uint8_t>(brophet::WaveA::NUM) - 1;
	case BROPHET_WAVE_B:
		return static_cast<uint8_t>(brophet::WaveB::NUM) - 1;
	case BROPHET_PM_DEST:
		return static_cast<uint8_t>(brophet::PolyModDest::NUM) - 1;
	case BROPHET_SYNC:
	case BROPHET_LOW_B:
	case BROPHET_FIXED_B:
	case BRUNO_SAW:
	case BRUNO_PULSE:
		return 1;
	case BRUNO_HPF:
		return static_cast<uint8_t>(bruno106::Hpf::NUM) - 1;
	case BROOG_WAVE1:
	case BROOG_WAVE2:
	case BROOG_WAVE3:
		return static_cast<uint8_t>(broog::Wave::NUM) - 1;
	case BROOG_RANGE1:
	case BROOG_RANGE2:
	case BROOG_RANGE3:
		return static_cast<uint8_t>(broog::Range::NUM) - 1;
	case BROOG_OSC3_KEYS:
	case BROOG_OSC_MOD:
	case BROOG_FILTER_MOD:
	case BROOG_PINK:
	case BROOG_SYNC:
	case BROOG_DECAY_SW:
		return 1;
	case BROOG_MIX_OFF:
		return 15;
	case BRASH_SUB_MODE:
		return static_cast<uint8_t>(brash101::SubMode::NUM) - 1;
	case XIA_PUNCH:
	case SNAPPY_DECAY:
	case CONTROLS_VERSION:
	case GIN_EQ_CONTROL:
	case SWITCH_PARAMS:
		return 1;
	default:
		return 127;
	}
}

bool Patch::isUsedBy(Param p, Engine engine) {
	switch (p) {
	case ENGINE:
	case SNAPPY_DECAY:
		return true;
	case CONTROLS_VERSION:
	case GIN_EQ_CONTROL:
	case SWITCH_PARAMS:
		return false;
	case OSC_WAVE:
	case TRANS_MODE:
	case TRANS_VOLUME:
	case TRANS_PITCH:
		return isLxr(engine);
	case XIA_PUNCH:
		return isXia(engine) || isCyc(engine) || isTribe(engine);
	case TR_CRUSH:
		return isTribe(engine);
	case PITCH_AMOUNT:
	case PITCH_DECAY:
	case PITCH_SLOPE:
		return engine == Engine::DRUM || engine == Engine::SNARE;
	case MIX_MODE:
		return engine == Engine::DRUM;
	case FM_AMOUNT:
	case MOD_WAVE:
	case MOD_COARSE:
	case MOD_FINE:
		return engine == Engine::DRUM || engine == Engine::METAL;
	case FM2_AMOUNT:
	case MOD2_WAVE:
	case MOD2_COARSE:
	case MOD2_FINE:
		return engine == Engine::METAL;
	case NOISE_FILTER_TYPE:
		return engine == Engine::SNARE || isGin(engine);
	case NOISE_MIX:
	case NOISE_PITCH:
	case NOISE_CUTOFF:
	case NOISE_RESONANCE:
		return engine == Engine::SNARE;
	case GIN_WAVE:
	case GIN_MOD_MODE:
	case GIN_NOISE_ENV:
	case GIN_EQ_GAIN:
	case GIN_LEVEL:
		return isGin(engine);
	case GIN_EQ_FREQ: // Now a control
		return false;
	case UK_WAVE:
	case UK_DRIVE_TYPE:
	case UK_CLICK_TYPE:
	case UK_CRUSH:
	case UK_BEND_TIME:
	case UK_SNAP:
		return isUltrakik(engine);
	case RINGS_MODEL:
	case RINGS_POLY:
		return isRings(engine);
	case BROPHET_WAVE_A:
	case BROPHET_WAVE_B:
	case BROPHET_SYNC:
	case BROPHET_LOW_B:
	case BROPHET_FIXED_B:
	case BROPHET_PM_DEST:
		return isBrophet(engine);
	case BRUNO_SAW:
	case BRUNO_PULSE:
	case BRUNO_HPF:
		return isBruno106(engine);
	case BROOG_WAVE1:
	case BROOG_WAVE2:
	case BROOG_WAVE3:
	case BROOG_RANGE1:
	case BROOG_RANGE2:
	case BROOG_RANGE3:
	case BROOG_OSC3_KEYS:
	case BROOG_OSC_MOD:
	case BROOG_FILTER_MOD:
	case BROOG_PINK:
	case BROOG_SYNC:
	case BROOG_DECAY_SW:
	case BROOG_MIX_OFF:
		return isBroog(engine);
	case BRASH_SUB_MODE:
		return isBrash101(engine);
	default:
		return isXia(engine);
	}
}

void Patch::set(Param p, uint8_t value) {
	params_[p] = std::min(value, maxValue(p));
}

void Patch::clampAll() {
	for (uint8_t p = 0; p < NUM_PARAMS; p++) {
		params_[p] = std::min(params_[p], maxValue(static_cast<Param>(p)));
	}
}

void Patch::readLegacyDrumBytes(const uint8_t* bytes, int32_t length) {
	// The order the first version stored its settings in
	constexpr std::array<Param, 12> kLegacyOrder{
	    OSC_WAVE,    MOD_WAVE,    MOD_COARSE,   MOD_FINE,   FM_AMOUNT,    MIX_MODE,
	    PITCH_DECAY, PITCH_SLOPE, PITCH_AMOUNT, TRANS_MODE, TRANS_VOLUME, TRANS_PITCH,
	};
	setPreset(Preset::KICK);
	for (int32_t i = 0; i < std::min<int32_t>(length, kLegacyOrder.size()); i++) {
		params_[kLegacyOrder[i]] = bytes[i];
	}
	clampAll();
}

int32_t lxrControlSlot(Patch::Param param) {
	// Settings that no engine uses together share a slot
	switch (param) {
	case Patch::PITCH_AMOUNT: // kick, snare
	case Patch::FM2_AMOUNT:   // metal
		return 0;
	case Patch::PITCH_DECAY:
	case Patch::MOD2_COARSE:
		return 1;
	case Patch::PITCH_SLOPE:
	case Patch::MOD2_FINE:
		return 2;
	case Patch::FM_AMOUNT: // kick, metal
	case Patch::NOISE_MIX: // snare
		return 3;
	case Patch::MOD_COARSE:
	case Patch::NOISE_PITCH:
		return 4;
	case Patch::MOD_FINE:
	case Patch::NOISE_CUTOFF:
		return 5;
	case Patch::TRANS_VOLUME:
		return 6;
	case Patch::TRANS_PITCH:
		return 7;
	case Patch::NOISE_RESONANCE:
		return 8;
	default:
		return -1;
	}
}

int32_t sharedControlSlot(Engine engine, StandardSlot slot) {
	struct Shared {
		int32_t pitchEnvAmount, pitchEnvSpeed, characterA, characterB;
	};
	Shared shared;
	switch (engine) {
	case Engine::DRUM:
		shared = {lxrControlSlot(Patch::PITCH_AMOUNT), lxrControlSlot(Patch::PITCH_DECAY),
		          lxrControlSlot(Patch::FM_AMOUNT), lxrControlSlot(Patch::MOD_COARSE)};
		break;
	case Engine::SNARE:
		shared = {lxrControlSlot(Patch::PITCH_AMOUNT), lxrControlSlot(Patch::PITCH_DECAY),
		          lxrControlSlot(Patch::NOISE_MIX), lxrControlSlot(Patch::NOISE_CUTOFF)};
		break;
	case Engine::METAL:
		shared = {-1, -1, lxrControlSlot(Patch::FM_AMOUNT), lxrControlSlot(Patch::FM2_AMOUNT)};
		break;
	case Engine::TIA:
		shared = {-1, -1, DrumControls::TIA_BLENDEX1, DrumControls::TIA_FREQ1};
		break;
	case Engine::IIA:
		shared = {-1, -1, DrumControls::IIA_WEIGHT, DrumControls::IIA_ALLOY};
		break;
	case Engine::GIN:
		shared = {DrumControls::GIN_MOD_AMOUNT, DrumControls::GIN_MOD_RATE, DrumControls::GIN_MIX,
		          DrumControls::GIN_NOISE_FREQ};
		break;
	case Engine::ULTRAKIK:
		shared = {DrumControls::UK_SWEEP, DrumControls::UK_SWEEP_TIME, DrumControls::UK_FOLD, DrumControls::UK_GRIT};
		break;
	case Engine::RINGS:
		// Position and bow where the pitch envelope would be, brightness and structure as the characters
		shared = {DrumControls::RINGS_POSITION, DrumControls::RINGS_BOW, DrumControls::RINGS_BRIGHTNESS,
		          DrumControls::RINGS_STRUCTURE};
		break;
	case Engine::BROPHET:
		// No pitch envelope: mod rate / depth stay the Deluge's vibrato, as on any synth. Osc B's detune and osc A's
		// pulse width as the characters. No drive or decay: the Deluge's filter and envelopes are its own.
		if (slot == StandardSlot::DECAY || slot == StandardSlot::DRIVE) {
			return -1;
		}
		shared = {-1, -1, DrumControls::BROPHET_FINE_B, DrumControls::BROPHET_PW_A};
		break;
	case Engine::BRUNO106:
		// As BROPHET: vibrato on mod rate / depth, sub and pulse width as the characters. No drive or decay.
		if (slot == StandardSlot::DECAY || slot == StandardSlot::DRIVE) {
			return -1;
		}
		shared = {-1, -1, DrumControls::BRUNO_SUB, DrumControls::BRUNO_PW};
		break;
	case Engine::BROOG:
		// As BROPHET: vibrato on mod rate / depth, oscillator 2's FREQUENCY and the MODULATION wheel as the
		// characters. No drive or decay.
		if (slot == StandardSlot::DECAY || slot == StandardSlot::DRIVE) {
			return -1;
		}
		shared = {-1, -1, DrumControls::BROOG_OSC2_FREQ, DrumControls::BROOG_MOD_AMOUNT};
		break;
	case Engine::BRASH101:
		// As BRUNO106: vibrato on mod rate / depth, sub and pulse width as the characters. No drive or decay.
		if (slot == StandardSlot::DECAY || slot == StandardSlot::DRIVE) {
			return -1;
		}
		shared = {-1, -1, DrumControls::BRASH_SUB, DrumControls::BRASH_PW};
		break;
	case Engine::TR_KICK:
	case Engine::TR_SNARE:
	case Engine::TR_CLAP:
	case Engine::TR_TOM:
	case Engine::TR_RIM:
	case Engine::TR_HAT:
	case Engine::TR_CYMBAL:
	case Engine::TR_COWBELL:
		// As the Cycles: Sweep and its time on the pitch envelope's slots, MORPH and TONE as Color and Shape
		shared = {DrumControls::TR_SWEEP, DrumControls::TR_SWEEP_TIME, DrumControls::TR_MORPH, DrumControls::TR_TONE};
		break;
	default: // The Cyc engines: Sweep, Contour, Color, Shape
		shared = {DrumControls::CYC_MACRO3, DrumControls::CYC_MACRO4, DrumControls::CYC_MACRO1,
		          DrumControls::CYC_MACRO2};
		break;
	}
	switch (slot) {
	case StandardSlot::DECAY:
		return decaySlot(engine);
	case StandardSlot::DRIVE:
		return driveSlot(engine);
	case StandardSlot::PITCH_ENV_AMOUNT:
		return shared.pitchEnvAmount;
	case StandardSlot::PITCH_ENV_SPEED:
		return shared.pitchEnvSpeed;
	case StandardSlot::CHARACTER_A:
		return shared.characterA;
	case StandardSlot::CHARACTER_B:
		return shared.characterB;
	default:
		return -1;
	}
}

namespace {
/// How long an envelope release takes at a user value, in seconds, as the Deluge works it out: the preset value through
/// the release rate table (lookupReleaseRate in util/functions), scaled by the release's neutral rate, then stepped
/// through 2^23 positions a sample
float releaseSeconds(int32_t userValue) {
	const int64_t preset = static_cast<int64_t>(userValue) * 85899345 - 2147483648LL;
	const int32_t patched = static_cast<int32_t>(preset >> 2);
	int32_t index = (patched >> 24) + 32;
	const int32_t further = static_cast<int32_t>((static_cast<uint32_t>(patched) << 7) & 2147483647u);
	int32_t rate;
	if (index < 0) {
		rate = releaseRateTable64[0];
	}
	else if (index >= 64) {
		rate = releaseRateTable64[64];
	}
	else {
		rate = (multiply_32x32_rshift32(releaseRateTable64[index + 1], further)
		        + multiply_32x32_rshift32(releaseRateTable64[index], 2147483647 - further))
		       << 1;
	}
	const int32_t perSample = multiply_32x32_rshift32(140 << 9, rate);
	return 8388608.f / static_cast<float>(std::max<int32_t>(perSample, 1)) / kSampleRate;
}
} // namespace

int8_t envelopeReleaseFor(float t60) {
	constexpr int8_t kPresetRelease = 40;
	if (t60 >= 1000.f) {
		return kPresetRelease;
	}
	// The release falls about 48 dB, steadily in dB
	const float wanted = 5.f * t60;
	for (int8_t r = kPresetRelease; r < 50; r++) {
		if (releaseSeconds(r) >= wanted) {
			return r;
		}
	}
	return 50;
}

float lxrDecaySeconds(int32_t knob) {
	return (knob >= 127) ? 1000.f : 0.03f * powf(400.f, static_cast<float>(knob) / 126.f);
}

int8_t ultrakikEnvelopeRelease(int32_t decayKnob, int32_t holdKnob) {
	const float decay = ultrakik::ampDecaySeconds(static_cast<float>(decayKnob) / 127.f);
	return envelopeReleaseFor(decay + ultrakik::holdSeconds(static_cast<float>(holdKnob) / 127.f));
}

RowSetup rowSetupForUltrakik(int32_t preset) {
	const ultrakik::Preset& p = ultrakik::kPresets[std::clamp<int32_t>(preset, 0, ultrakik::kNumPresets - 1)];
	RowSetup row{p.transpose, 30, -1, false,
	             5,           0,  50, ultrakikEnvelopeRelease(p.knobs[ultrakik::DECAY], p.knobs[ultrakik::HOLD])};
	row.kick = true;
	return row;
}

int8_t cycEnvelopeRelease(Engine engine, int32_t decayKnob, bool punch) {
	return envelopeReleaseFor(cyc::ampDecaySeconds(cycKind(engine), static_cast<float>(decayKnob), punch));
}

namespace {
/// DXIA and DIIA's own decay at a knob of 0-127, measured: the time to fall 60 dB
float xiaDecaySeconds(int32_t knob) {
	static constexpr std::array<float, 7> kKnob{60.f, 70.f, 80.f, 90.f, 100.f, 110.f, 120.f};
	static constexpr std::array<float, 7> kSeconds{0.39f, 0.64f, 1.05f, 1.7f, 2.7f, 4.1f, 5.9f};
	if (knob >= 127) {
		return 1000.f;
	}
	const float k = std::clamp(static_cast<float>(knob), kKnob.front(), kKnob.back());
	size_t i = 0;
	while (i + 2 < kKnob.size() && k > kKnob[i + 1]) {
		i++;
	}
	const float f = (k - kKnob[i]) / (kKnob[i + 1] - kKnob[i]);
	return expf(logf(kSeconds[i]) + f * (logf(kSeconds[i + 1]) - logf(kSeconds[i])));
}

/// An LXR kit row: its own decay knob sets the length (chosen to match how long the row rang in earlier versions), the
/// release lets it ring out
RowSetup lxrRow(int16_t transpose, int8_t decayKnob, int8_t hpf, bool choke) {
	return {transpose, 30, hpf, choke, 5, 0, 50, envelopeReleaseFor(lxrDecaySeconds(decayKnob)), decayKnob};
}

/// A DXIA / DIIA preset row
XiaPreset xiaPreset(std::array<uint8_t, 8> slots, int16_t transpose, int8_t env2Decay, int8_t pitchCable) {
	return {slots,
	        true,
	        {transpose, 30, -1, false, env2Decay, pitchCable, 50, envelopeReleaseFor(xiaDecaySeconds(slots[4]))}};
}
} // namespace

RowSetup rowSetupFor(Preset preset) {
	switch (preset) {
	case Preset::KICK: {
		RowSetup row = lxrRow(-29, 100, -1, false); // G1, about 49 Hz
		row.kick = true;
		return row;
	}
	case Preset::SNARE:
		return lxrRow(-6, 90, -1, false); // F#3, about 185 Hz
	case Preset::CLOSED_HAT:
		return lxrRow(13, 67, 30, true); // C#5, about 554 Hz
	case Preset::OPEN_HAT:
		return lxrRow(13, 94, 30, true);
	case Preset::LOW_TOM:
		return lxrRow(-17, 95, -1, false); // G2
	case Preset::HIGH_TOM:
		return lxrRow(-10, 92, -1, false); // D3
	case Preset::PERC:
		return lxrRow(2, 72, -1, false); // D4, about 294 Hz
	default:
		return lxrRow(8, 109, 26, false); // Cymbal, G#4
	}
}

XiaPreset xiaPresetFor(Engine engine, uint8_t variant) {
	// DXIA slots: Blendex 1-3, drive, engine decay, Freq 1-3. All three operators heard at unison is a clean sine:
	// the kick's body, dropped by envelope 2 on pitch.
	if (engine == Engine::TIA) {
		switch (variant) {
		case 1: // B: a knock, operator 1 an octave and a bit up feeding the chain
			return xiaPreset({20, 0, 0, 8, 87, 76, 64, 64}, -30, 1, 20);
		case 2: // C: long and deep, a touch more drive
			return xiaPreset({0, 0, 0, 12, 104, 64, 64, 64}, -32, 2, 16);
		default: // L: tight, a fast drop from about 200 Hz to 44 Hz
			return xiaPreset({0, 0, 0, 8, 90, 64, 64, 64}, -31, 1, 20);
		}
	}
	// DIIA slots: Weight, Alloy, Shape, drive, engine decay, Strike. A loud noise strike over the partials.
	switch (variant) {
	case 1: // I: partials falling in pitch under the strike, a zap
		return xiaPreset({53, 71, 10, 40, 75, 79, 64, 64}, 0, 5, 0);
	case 2: // H: chained sines, metallic and bright
		return xiaPreset({70, 90, 19, 20, 70, 111, 64, 64}, 0, 5, 0);
	default: // G: noise with body, a snare-ish perc
		return xiaPreset({35, 24, 65, 40, 72, 105, 64, 64}, 0, 5, 0);
	}
}

RowSetup rowSetupForEngine(Engine engine, uint8_t variant) {
	if (isLxr(engine)) {
		return rowSetupFor(presetForLxrEngine(engine));
	}
	if (isCyc(engine)) {
		const auto& d = kCycDefaults[static_cast<size_t>(cycKind(engine))];
		RowSetup row{0, 30, -1, false, 5, 0, 50, cycEnvelopeRelease(engine, d[4], false)};
		row.kick = engine == Engine::CYC_KIK;
		return row;
	}
	if (isGin(engine)) {
		return rowSetupForGinSound(gin::defaultSound(), gin::KICK);
	}
	if (isUltrakik(engine)) {
		return rowSetupForUltrakik(ultrakik::kDefaultPreset);
	}
	if (isTribe(engine)) {
		return rowSetupForTribe(tribeRow(engine));
	}
	if (isRings(engine)) {
		const DrumControls c = ringsControlsFor(
		    static_cast<rings::Model>(std::min<uint8_t>(variant, static_cast<uint8_t>(rings::Model::NUM_MODELS) - 1)));
		return rowSetupForRings(c.value(DrumControls::RINGS_DAMPING));
	}
	if (isSynthEngine(engine)) {
		// A synth's envelope, not a hit's: picking BROPHET, BRUNO106 or BROOG sets the rest up as a synth too (see
		// setDrumEngine)
		return {0, 25, -1, false, 20, 0, 40, 15};
	}
	return xiaPresetFor(engine, variant).row;
}

DrumControls controlsFromPatch(const Patch& patch) {
	const Engine engine = patch.engine();
	if (isXia(engine)) {
		DrumControls controls = DrumControls::defaultsFor(engine);
		const XiaPreset preset = xiaPresetFor(engine, patch.get(Patch::XIA_VARIANT));
		for (int32_t i = 0; i < static_cast<int32_t>(preset.slots.size()); i++) {
			controls.values[i] = DrumControls::fromValue(preset.slots[i]);
		}
		return controls;
	}
	if (isRings(engine)) {
		return ringsControlsFor(static_cast<rings::Model>(
		    std::min<uint8_t>(patch.get(Patch::RINGS_MODEL), static_cast<uint8_t>(rings::Model::NUM_MODELS) - 1)));
	}
	if (isBrophet(engine)) {
		return brophetControlsFor();
	}
	if (isBruno106(engine)) {
		return bruno106ControlsFor();
	}
	if (isBroog(engine)) {
		return broogControlsFor();
	}
	if (isBrash101(engine)) {
		return brash101ControlsFor();
	}
	if (!isLxr(engine)) {
		return DrumControls::defaultsFor(engine);
	}
	DrumControls controls = DrumControls::defaultsFor(Engine::TIA); // neutral values for the unused slots
	for (uint8_t p = 0; p < Patch::NUM_PARAMS; p++) {
		const auto param = static_cast<Patch::Param>(p);
		const int32_t slot = lxrControlSlot(param);
		if (slot >= 0 && Patch::isUsedBy(param, engine)) {
			controls.values[slot] = DrumControls::fromValue(patch.get(param));
		}
	}
	return controls;
}

void storeControlsInPatch(const DrumControls& controls, Patch& patch) {
	const Engine engine = patch.engine();
	if (!isLxr(engine)) {
		return;
	}
	for (uint8_t p = 0; p < Patch::NUM_PARAMS; p++) {
		const auto param = static_cast<Patch::Param>(p);
		const int32_t slot = lxrControlSlot(param);
		if (slot >= 0 && Patch::isUsedBy(param, engine)) {
			patch.set(param, controls.value(slot));
		}
	}
}

// Voice ---------------------------------------------------------------------------------------------------------------

namespace {
/// memcmp() == 0 for a few dozen bytes, a word at a time and inline: the library's goes byte by byte, and this runs for
/// every voice in every buffer
[[gnu::always_inline]] inline bool sameWords(const void* a, const void* b, size_t bytes) {
	const auto* x = static_cast<const uint8_t*>(a);
	const auto* y = static_cast<const uint8_t*>(b);
	uint32_t differ = 0;
	for (; bytes >= 4; bytes -= 4, x += 4, y += 4) {
		uint32_t p, q;
		__builtin_memcpy(&p, x, 4);
		__builtin_memcpy(&q, y, 4);
		differ |= p ^ q;
	}
	for (; bytes != 0; bytes--) {
		differ |= *x++ ^ *y++;
	}
	return differ == 0;
}
} // namespace

void Voice::updateSettings(const Patch& patch, const DrumControls& controls) {
	// Most buffers bring the same patch as the last one. Controls only matter here where the settings are built from
	// them: all of them on the LXR engines, the slots that pick a switch on the others. A knob an LFO moves goes
	// straight to the engine's own render, so it mustn't bring every buffer through the work below.
	// An edit made while a note sounds may land three buffers late, so there's a quarter of the patch to compare in
	// each, and the switches in one of the four. A new note, or another engine, is seen at once.
	constexpr size_t kPart = 16;
	static_assert(Patch::NUM_PARAMS > 3 * kPart);
	const size_t from = pendingTrigger_ ? 0 : (patchPart_++ & 3u) * kPart;
	const size_t length = (pendingTrigger_ || from == 3 * kPart) ? Patch::NUM_PARAMS - from : kPart;
	if (settingsValid_ && patch.bytes()[Patch::ENGINE] == rawPatch_[Patch::ENGINE]
	    && sameWords(patch.bytes().data() + from, rawPatch_.data() + from, length)) {
		if (isLxr(settings_.engine)) {
			if (sameWords(controls.values.data(), rawControls_.data(), sizeof(rawControls_))) {
				return;
			}
		}
		else {
			// (A synth engine only comes here with a cable on one of its switches: see takeUp())
			if (from != 0) {
				return;
			}
			int32_t moved = 0;
			for (uint32_t slots = switchSlots_; slots != 0; slots &= slots - 1) {
				const int32_t slot = __builtin_ctz(slots);
				moved |= controls.values[slot] ^ rawControls_[slot];
			}
			if (moved == 0) {
				return;
			}
		}
	}
	makeSettings(patch, controls);
}

void Voice::makeSettings(const Patch& patch, const DrumControls& controls) {
	rawPatch_ = patch.bytes();
	rawControls_ = controls.values;
	generation_ = 0;

	std::array<uint8_t, Patch::NUM_PARAMS> effective;
	for (uint8_t p = 0; p < Patch::NUM_PARAMS; p++) {
		const auto param = static_cast<Patch::Param>(p);
		effective[p] = std::min(patch.get(param), Patch::maxValue(param));
	}

	const Engine engine = static_cast<Engine>(effective[Patch::ENGINE]);
	// The LXR engines' continuous settings come from the controls; the patch keeps the choices
	if (isLxr(engine)) {
		for (uint8_t p = 0; p < Patch::NUM_PARAMS; p++) {
			const auto param = static_cast<Patch::Param>(p);
			const int32_t slot = lxrControlSlot(param);
			if (slot >= 0 && Patch::isUsedBy(param, engine)) {
				effective[p] = std::min(controls.value(slot), Patch::maxValue(param));
			}
		}
	}

	applySwitchControls(effective, controls, engine);
	switchSlots_ = switchSlotsOf(engine);

	if (settingsValid_ && effective == settingsFrom_) {
		return;
	}
	settingsFrom_ = effective;
	kitSettled_ = false;
	settingsValid_ = true;

	Settings& s = settings_;
	s.engine = engine_ = engine;
	if (isSynthEngine(engine)) {
		return; // The rest are the LXR engines', worked out when one of those takes over (every note starts here)
	}
	s.oscWave = static_cast<Wave>(effective[Patch::OSC_WAVE]);
	s.modWave = static_cast<Wave>(effective[Patch::MOD_WAVE]);
	s.mod2Wave = static_cast<Wave>(effective[Patch::MOD2_WAVE]);
	s.mixMode = effective[Patch::MIX_MODE] != 0;
	const float fmAmount = effective[Patch::FM_AMOUNT] / 127.f;
	s.ratios = {ratioFromParams(effective[Patch::MOD_COARSE], effective[Patch::MOD_FINE]),
	            ratioFromParams(effective[Patch::MOD2_COARSE], effective[Patch::MOD2_FINE])};
	// The LXR's wavetable carriers get four times the FM depth of its sine
	const bool deep = s.oscWave != Wave::SINE;
	s.fmDepth = 0.f;
	s.mainLevel = s.modLevel = s.mod2Level = 0;
	if (engine == Engine::METAL) {
		s.modLevel = toQ31(fmAmount);
		s.mod2Level = toQ31(effective[Patch::FM2_AMOUNT] / 127.f);
		s.bendUp = deep ? 3 : 1;
	}
	else if (engine == Engine::SNARE) {
		const float noiseMix = effective[Patch::NOISE_MIX] / 127.f;
		s.mainLevel = toQ31(1.f - noiseMix);
		s.modLevel = toQ31(noiseMix * kNoiseGain);
	}
	else {
		s.mainLevel = toQ31(1.f - fmAmount);
		s.modLevel = toQ31(fmAmount);
		// The LXR scales the mod osc by the FM amount and then the FM depth by it again
		if (!s.mixMode) {
			s.fmDepth = fmAmount * fmAmount;
		}
		s.bendUp = deep ? 4 : 2;
	}

	s.pitchDecayPerTick = pitchDecayFromParam(effective[Patch::PITCH_DECAY]);
	s.pitchSlope = pitchSlopeFromParam(effective[Patch::PITCH_SLOPE]);
	const float amount = effective[Patch::PITCH_AMOUNT] / 127.f;
	s.pitchAmount = amount * amount * kPitchAmountFactor;

	s.noisePhaseIncrement =
	    static_cast<uint32_t>(effective[Patch::NOISE_PITCH] / 127.f * kNoiseMaxRate / kSampleRate * 4294967296.f);
	s.noiseFilter = static_cast<NoiseFilter>(effective[Patch::NOISE_FILTER_TYPE]);
	const float cutoff = kCutoffMin * powf(kCutoffMax / kCutoffMin, effective[Patch::NOISE_CUTOFF] / 127.f);
	if (engine == Engine::SNARE) {
		s.filter.set(s.noiseFilter, tanf(3.14159265f * std::min(cutoff, 0.45f * kSampleRate) / kSampleRate),
		             2.f - 1.95f * (effective[Patch::NOISE_RESONANCE] / 127.f));
	}
	tickBase_ = 0xFFFFFFFFu;

	s.transientMode = effective[Patch::TRANS_MODE];
	const float transientVolume = effective[Patch::TRANS_VOLUME] / 127.f;
	s.transientVolume = transientVolume;
	s.transientLevel = static_cast<int16_t>(toQ31(transientVolume) >> 16);
	// LXR: "range about 0.25 to 4"
	const float transientPitch = 1.f + ((effective[Patch::TRANS_PITCH] / 33.9f) - 0.75f);
	s.transientPhaseIncrement = static_cast<uint32_t>(transientPitch * (1 << 20));
	s.snapPerTick = kSnapReduction * transientPitch * kTickScale;
	s.snapAmount = kSnapMax * transientVolume;
}

void Voice::trigger(const Patch& patch) {
	(void)patch;
	pendingTrigger_ = true;
	ringsPlays_ = false;
	xiaFinished_ = false;
}

void Voice::startLxr() {
	const Settings& s = settings_;
	xiaEngine_ = Engine::DRUM;

	// In offset mode the transient volume moves the start phase towards zero, softening the click an osc gets from
	// starting at its peak
	const float offset = (s.transientMode == kTransientOffset) ? 1.f - s.transientVolume : 1.f;
	main_.phase = (s.oscWave == Wave::NOISE) ? 0 : static_cast<uint32_t>(kQuarterCycle * offset);
	if (s.engine == Engine::DRUM) {
		mod_.phase = (s.modWave == Wave::NOISE) ? 0 : kQuarterCycle;
	}
	else {
		mod_.phase = 0;
	}
	mod2_.phase = 0;
	noise_.phase = 0;
	transientPhase_ = 0;
	pitchEnvelope_ = (s.engine == Engine::METAL) ? 0.f : 1.f; // The metal engine has none
	snapEnvelope_ = (s.transientMode == kTransientSnap) ? 1.f : 0.f;
	filterState_ = {};
	tickBase_ = 0xFFFFFFFFu;
	samplesUntilTick_ = 0;
}

/// Sample-and-hold noise, a new value each cycle, so it can be tuned like the LXR's. put(i, held, fresh) takes each
/// sample, fresh when the value is new.
template <typename Put>
[[gnu::always_inline]] inline void Voice::hold(Osc& osc, uint32_t increment, int32_t from, int32_t to, Put put) {
	uint32_t phase = osc.phase;
	uint32_t value = random_;
	put.fresh(osc.held);
	auto next = [&](int32_t i) __attribute__((always_inline)) {
		if (__builtin_add_overflow(phase, increment, &phase)) [[unlikely]] {
			value ^= value << 13;
			value ^= value >> 17;
			value ^= value << 5;
			put.fresh(static_cast<int32_t>(value));
		}
		put.out(i);
	};
	for (int32_t i = from; i < to; i += 2) {
		next(i);
		next(i + 1);
	}
	osc.phase = phase;
	if (value != random_) { // Each is another than the last
		random_ = value;
		osc.held = static_cast<int32_t>(value);
	}
}

namespace {
/// hold()'s top halves, as they are
struct PutHalves {
	int16_t* __restrict to;
	int32_t now = 0;
	[[gnu::always_inline]] void fresh(int32_t held) { now = held >> 16; }
	[[gnu::always_inline]] void out(int32_t i) const { to[i] = static_cast<int16_t>(now); }
};
/// The whole of it, at a level
struct PutWhole {
	int32_t* __restrict to;
	int32_t now = 0;
	[[gnu::always_inline]] void fresh(int32_t held) { now = held; }
	[[gnu::always_inline]] void out(int32_t i) const { to[i] = now; }
};
struct PutLevel {
	int32_t* __restrict to;
	int32_t level;
	int32_t now = 0;
	[[gnu::always_inline]] void fresh(int32_t held) { now = multiply_32x32_rshift32(held, level) << 1; }
	[[gnu::always_inline]] void out(int32_t i) const { to[i] = now; }
};
/// Nowhere: a noise nobody hears still takes its random numbers
struct PutNowhere {
	void fresh(int32_t) {}
	void out(int32_t) const {}
};
} // namespace

/// An oscillator, q15, its phase moved by bend if there is any (which noise takes no notice of, like the LXR's)
void Voice::play(Wave w, Osc& osc, const lxr::Stretches& s, const int32_t* bend, int16_t* out) {
	const lxr::Stretch* const part = s.part.data();
	const lxr::Stretch* const end = part + s.num;
	int32_t n = 0;
	if (w == Wave::NOISE) {
		for (const lxr::Stretch* p = part; p != end; n += p->length, p++) {
			hold(osc, p->increment, n, n + p->length, PutHalves{out});
		}
		return;
	}
	for (const lxr::Stretch* p = part; p != end; p++) {
		n += p->length;
	}
	// The shape's sine comes a quarter of a cycle early
	const uint32_t late = (w == Wave::SINE) ? kQuarterCycle : 0;
	osc.phase =
	    ((bend != nullptr) ? lxr::phases<true> : lxr::phases<false>)(osc.phase - late, part, end, bend, out) + late;
	if (w == Wave::SINE) {
		lxr::sines(out, n);
	}
	else if (w == Wave::TRIANGLE) {
		lxr::shape<lxr::Shape::TRIANGLE>(out, n);
	}
	else if (w == Wave::SQUARE) {
		lxr::shape<lxr::Shape::SQUARE>(out, n);
	}
}

/// The pitch and FM depth of the next n samples. The envelopes tick every 16.
void Voice::nextStretches(uint32_t basePhaseIncrement, int32_t n, lxr::Stretches& to) {
	// Once the pitch envelopes are over, a tick at the same pitch and settings only comes to the same again
	if (basePhaseIncrement == tickBase_) {
		samplesUntilTick_ = (samplesUntilTick_ - n) & (kTickSamples - 1);
		to.part[0] = {n, main_.phaseIncrement, 0};
		to.num = 1;
		to.bent = false;
		return;
	}
	const Settings& s = settings_;
	lxr::Stretch* part = to.part.data();
	if (samplesUntilTick_ > 0) {
		*part++ = {samplesUntilTick_, main_.phaseIncrement, fmDepth_};
		n -= samplesUntilTick_;
	}
	int32_t ticks = static_cast<uint32_t>(n + kTickSamples - 1) / kTickSamples;
	samplesUntilTick_ = ticks * kTickSamples - n;
	to.bent = to.part[0].depth != 0 && part != to.part.data();
	if (ticks > 0) {
		// The next four ticks' worth
		const float32x4_t none = vdupq_n_f32(0.f);
		const float32x4_t one = vdupq_n_f32(1.f);
		const uint32x4_t bases = vdupq_n_u32(basePhaseIncrement);
		const float32x4_t base = vcvtq_f32_u32(bases);

		// Pitch envelope: a linear decay bent by the slope curve (LXR DecayEg_calc). The metal engine's never opens.
		const float32x4_t decays =
		    vmlsq_n_f32(vdupq_n_f32(pitchEnvelope_), float32x4_t{1.f, 2.f, 3.f, 4.f}, s.pitchDecayPerTick);
		const float32x4_t falling = vmaxq_f32(decays, none);
		// At slope 0 the LXR curve is 0 / 0 on the first tick, so keep the divisor off zero
		const float32x4_t divisor = vmaxq_f32(vmlaq_n_f32(one, falling, s.pitchSlope), vdupq_n_f32(1e-6f));
		float32x4_t over = vrecpeq_f32(divisor);
		over = vmulq_f32(over, vrecpsq_f32(divisor, over));
		over = vmulq_f32(over, vrecpsq_f32(divisor, over));
		const float32x4_t envelope = vmulq_f32(vmulq_n_f32(falling, 1.f + s.pitchSlope), over);

		// Snap: a very fast pitch spike instead of a transient sample (LXR SnapEg_calc)
		const float32x4_t snap =
		    vmaxq_f32(vmlsq_n_f32(vdupq_n_f32(snapEnvelope_), float32x4_t{0.f, 1.f, 2.f, 3.f}, s.snapPerTick), none);
		const float32x4_t pitch =
		    vmlaq_n_f32(vmlaq_n_f32(one, envelope, s.pitchAmount), vmulq_f32(snap, snap), s.snapAmount);

		std::array<uint32_t, 4> increments;
		std::array<int32_t, 4> depths;
		std::array<float, 4> falls;
		std::array<float, 4> snaps;
		vst1q_u32(increments.data(), vcvtq_u32_f32(vminq_f32(vmulq_f32(base, pitch), vdupq_n_f32(kMaxPhaseIncrement))));
		vst1q_s32(depths.data(), vminq_s32(vcvtq_n_s32_f32(vmulq_n_f32(envelope, s.fmDepth), 15), vdupq_n_s32(32767)));
		vst1q_f32(falls.data(), falling);
		vst1q_f32(snaps.data(), snap);
		int32_t any = 0;
		for (int32_t i = 0; i < ticks; i++) {
			*part++ = {std::min(n, kTickSamples), increments[i], depths[i]};
			any |= depths[i];
			n -= kTickSamples;
		}
		to.bent |= any != 0;
		ticks--;
		main_.phaseIncrement = increments[ticks];
		fmDepth_ = depths[ticks];
		pitchEnvelope_ = falls[ticks];
		const bool snapped = snaps[ticks] > 0.f;
		snapEnvelope_ = snaps[ticks] - (snapped ? s.snapPerTick : 0.f);
		tickBase_ = (pitchEnvelope_ == 0.f && !snapped) ? basePhaseIncrement : 0xFFFFFFFFu;

		// The mod oscs follow the note but not its envelopes
		const float32x2_t ratios = vld1_f32(s.ratios.data());
		const uint32x2_t mods =
		    vcvt_u32_f32(vmin_f32(vmul_f32(vget_low_f32(base), ratios), vdup_n_f32(kMaxPhaseIncrement)));
		vst1_lane_u32(&mod_.phaseIncrement, mods, 0);
		vst1_lane_u32(&mod2_.phaseIncrement, mods, 1);
	}
	to.num = part - to.part.data();
}

/// Reads on through the transient's sample, 8 bits a sample. False if it's over.
bool Voice::readTransient(int8_t* __restrict out, int32_t n) {
	const uint8_t mode = settings_.transientMode;
	uint32_t phase = transientPhase_;
	if (mode < kTransientSampleFirst || phase >= kTransientEnd) {
		return false;
	}
	const int8_t* const table = drumSynthTransientData[mode - kTransientSampleFirst];
	const uint32_t step = settings_.transientPhaseIncrement;
	if (phase + step * static_cast<uint32_t>(n) <= kTransientEnd) [[likely]] {
		for (int32_t i = 0; i < n; i += 4) {
			out[i] = table[phase >> 20];
			phase += step;
			out[i + 1] = table[phase >> 20];
			phase += step;
			out[i + 2] = table[phase >> 20];
			phase += step;
			out[i + 3] = table[phase >> 20];
			phase += step;
		}
	}
	else {
		for (int32_t i = 0; i < n; i++) {
			out[i] = (phase < kTransientEnd) ? table[phase >> 20] : 0;
			phase += (phase < kTransientEnd) ? step : 0;
		}
	}
	transientPhase_ = phase;
	return true;
}

bool Voice::renderDrum(const lxr::Stretches& stretches, int32_t n, int16_t* __restrict out, int16_t* __restrict mod) {
	const Settings& s = settings_;
	if (!s.mixMode && !stretches.bent) {
		// No FM, or its envelope is over: the modulator only keeps time
		mod_.phase += mod_.phaseIncrement * static_cast<uint32_t>(n);
		play(s.oscWave, main_, stretches, nullptr, out);
		return false;
	}
	lxr::Stretches steady;
	steady.part[0] = {n, mod_.phaseIncrement, 0};
	steady.num = 1;
	play(s.modWave, mod_, steady, nullptr, mod);
	if (s.mixMode) {
		play(s.oscWave, main_, stretches, nullptr, out);
		return true;
	}
	alignas(16) lxr::Buffer<int32_t, kBlock> bend;
	lxr::bendBy(mod, stretches, s.bendUp, bend.data());
	play(s.oscWave, main_, stretches, bend.data(), out);
	return false;
}

bool Voice::renderSnare(const lxr::Stretches& stretches, int32_t n, int16_t* __restrict out,
                        int16_t* __restrict noise) {
	const Settings& s = settings_;
	play(s.oscWave, main_, stretches, nullptr, out);
	// No noise in the mix: skip its osc and filter
	if (s.modLevel == 0) {
		return false;
	}
	if (s.noiseFilter == NoiseFilter::OFF) {
		hold(noise_, s.noisePhaseIncrement, 0, n, PutHalves{noise});
		return true;
	}
	alignas(16) std::array<int32_t, kBlock> held;
	hold(noise_, s.noisePhaseIncrement, 0, n, PutWhole{held.data()});
	s.filter.run(filterState_, held.data(), n, noise);
	return true;
}

void Voice::renderMetal(const lxr::Stretches& stretches, int32_t n, int16_t* __restrict out) {
	const Settings& s = settings_;
	const bool two = s.mod2Level != 0;
	if (s.oscWave == Wave::NOISE) {
		// Nothing bends it: the mods only keep time
		for (auto [w, osc, on] : {std::tuple{s.modWave, &mod_, true}, std::tuple{s.mod2Wave, &mod2_, two}}) {
			if (w == Wave::NOISE && on) {
				hold(*osc, osc->phaseIncrement, 0, n, PutNowhere{});
			}
			else if (on) {
				osc->phase += osc->phaseIncrement * static_cast<uint32_t>(n);
			}
		}
		play(s.oscWave, main_, stretches, nullptr, out);
		return;
	}
	if (s.modWave == Wave::SQUARE && s.oscWave == Wave::SQUARE && stretches.num == 1
	    && (!two || s.mod2Wave == Wave::NOISE)) {
		// The hats and cymbals of the LXR kit
		alignas(16) std::array<int32_t, kBlock> noise;
		if (two) {
			hold(mod2_, mod2_.phaseIncrement, 0, n, PutLevel{noise.data(), s.mod2Level});
		}
		(two ? lxr::squares<true> : lxr::squares<false>)(main_.phase, stretches.part[0].increment, mod_.phase,
		                                                 mod_.phaseIncrement, s.modLevel, noise.data(), s.bendUp, n,
		                                                 out);
		return;
	}
	alignas(16) lxr::Buffer<int32_t, kBlock> bend;
	auto modulator = [&](Wave w, Osc& osc, int32_t level, int32_t* to) {
		if (w == Wave::NOISE) {
			hold(osc, osc.phaseIncrement, 0, n, PutLevel{to, level});
		}
		else if (w == Wave::SQUARE) {
			osc.phase = lxr::squareAt(osc.phase, osc.phaseIncrement, n, level, to);
		}
		else {
			alignas(16) lxr::Buffer<int16_t, kBlock> wave;
			lxr::Stretches steady;
			steady.part[0] = {n, osc.phaseIncrement, 0};
			steady.num = 1;
			play(w, osc, steady, nullptr, wave.data());
			lxr::atLevel(wave.data(), n, static_cast<int16_t>(level >> 16), to);
		}
	};
	modulator(s.modWave, mod_, s.modLevel, bend.data());
	if (two) {
		alignas(16) lxr::Buffer<int32_t, kBlock> bend2;
		modulator(s.mod2Wave, mod2_, s.mod2Level, bend2.data());
		lxr::addUp(bend.data(), bend2.data(), n, s.bendUp);
	}
	else {
		lxr::shiftUp(bend.data(), n, s.bendUp);
	}
	play(s.oscWave, main_, stretches, bend.data(), out);
}

namespace {
/// Whether two of the same are, sixteen bytes at a time
template <typename T, size_t kNum>
[[gnu::always_inline]] inline bool sameBytes(const std::array<T, kNum>& a, const std::array<T, kNum>& b) {
	constexpr size_t kBytes = sizeof(a);
	static_assert(kBytes >= 16);
	const auto* x = reinterpret_cast<const uint8_t*>(a.data());
	const auto* y = reinterpret_cast<const uint8_t*>(b.data());
	uint8x16_t differ = veorq_u8(vld1q_u8(x + kBytes - 16), vld1q_u8(y + kBytes - 16));
	for (size_t i = 0; i + 16 <= kBytes; i += 16) {
		differ = vorrq_u8(differ, veorq_u8(vld1q_u8(x + i), vld1q_u8(y + i)));
	}
	const uint32x4_t words = vreinterpretq_u32_u8(differ);
	const uint32x2_t two = vorr_u32(vget_low_u32(words), vget_high_u32(words));
	return vget_lane_u32(vpmax_u32(two, two), 0) == 0;
}
} // namespace

bool Voice::takeUp(const Patch& patch, uint32_t& generation, const DrumControls& shared, const DrumControls& own,
                   uint32_t cabledSlots) {
	static uint32_t lastGeneration = 0;
	const bool sameEngine = settingsValid_ && patch.bytes()[Patch::ENGINE] == rawPatch_[Patch::ENGINE];
	if ((cabledSlots & (sameEngine ? switchSlots_ : switchSlotsOf(patch.engine()))) != 0) {
		// A cable moves a switch, so this voice's settings are its own
		if (!sameEngine) {
			madeFrom_ = kBlock;
		}
		updateSettings(patch, own);
		generation_ = 0;
		return false;
	}
	bool same = false;
	if (sameEngine && sameBytes(patch.bytes(), rawPatch_)) {
		if (generation_ != 0 && sameBytes(shared.values, rawControls_)) {
			same = true;
			if (generation == 0) { // The first voice this render, and nothing has moved: the number stays as it was
				generation = generation_;
				return true;
			}
		}
		else {
			// A knob that isn't a switch goes straight to the engine
			int32_t moved = 0;
			for (uint32_t slots = switchSlots_; slots != 0; slots &= slots - 1) {
				const int32_t slot = __builtin_ctz(slots);
				moved |= shared.values[slot] ^ rawControls_[slot];
			}
			if (moved != 0) {
				makeSettings(patch, shared);
			}
			rawControls_ = shared.values;
		}
	}
	else {
		if (!sameEngine) {
			madeFrom_ = kBlock; // What a kit engine had made ahead isn't this one's
		}
		makeSettings(patch, shared);
	}
	if (generation == 0) {
		lastGeneration += (lastGeneration == UINT32_MAX) ? 2 : 1;
		generation = lastGeneration;
	}
	generation_ = generation;
	return same;
}

[[gnu::hot]] void Voice::renderSynth(const Patch& patch, SoundRender& now, int32_t source, const DrumControls& controls,
                                     int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement,
                                     int32_t amplitude, int32_t amplitudeIncrement) {
	const uint32_t cabledSlots = now.cabledSlots;
	bool same = generation_ == now.generation[source] && generation_ != 0;
	if (!same) [[unlikely]] {
		same = takeUp(patch, now.generation[source], now.controls, controls, cabledSlots);
	}
	held_ = same && cabledSlots == 0 && !wasCabled_;
	wasCabled_ = cabledSlots != 0;
	switch (engine_) {
	case Engine::BROPHET:
		renderBrophet(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		break;
	case Engine::BRUNO106:
		renderBruno106(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		break;
	case Engine::BROOG:
		renderBroog(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		break;
	default:
		renderBrash101(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		break;
	}
}

void Voice::render(const Patch& patch, const DrumControls& controls, int32_t* buffer, int32_t numSamples,
                   uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement) {
	if (isRings(patch.engine())) {
		updateSettings(patch, controls);
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = broogReady_ =
		    brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		renderRings(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	Mix to{.out = buffer, .stereo = false, .gain = amplitude, .step = amplitudeIncrement};
	mixOn(patch, controls, basePhaseIncrement, to, numSamples);
}

namespace {
/// a plus x at a gain (q31)
[[gnu::always_inline]] inline int32x2_t plusTimes(int32x2_t a, int32x2_t x, int32x2_t gain) {
	return vadd_s32(a, vqrdmulh_s32(x, gain));
}
} // namespace

void Voice::mixOn(const Patch& patch, const DrumControls& controls, uint32_t basePhaseIncrement, Mix& to,
                  int32_t numSamples) {
	// Before updateSettings() takes note of them. (The kits have no switches on control slots for it to miss.)
	const bool moving = !isSynthEngine(settings_.engine) // (it was one until now)
	                    && (basePhaseIncrement != madePitch_
	                        || !sameWords(controls.values.data(), rawControls_.data(), sizeof(rawControls_)));
	updateSettings(patch, controls);
	// The kits' engines work a block ahead: the end of the last one first, unless there's a new note
	if (pendingTrigger_) {
		madeFrom_ = kBlock;
	}
	if (moving) {
		madePitch_ = basePhaseIncrement;
		rawControls_ = controls.values;
		kitSettled_ = false;
	}
	while (true) {
		const int32_t n = std::min(numSamples, madeLeft());
		if (n > 0) {
			mix(to, n);
			numSamples -= n;
		}
		if (numSamples <= 0 || xiaFinished_) {
			return; // (Finished, it has all been played: finished() says so)
		}
		makeBlock(controls, numSamples, basePhaseIncrement, moving);
	}
}

void Voice::mix(Mix& to, int32_t n) {
	const int32_t* __restrict__ in = &made_[madeFrom_];
	madeFrom_ += n;
	int32_t* __restrict__ out = to.out;
	// Every drum engine comes to q30 at unity amplitude, 12 dB under a sample row at the same volume (VoiceSample
	// shifts a sample's amplitude up 3 bits; q30 here plus the << 2 at the end comes to 2 bits less than that). Up 2
	// bits, so a drum synth kit hits as hard as a factory sample kit. The amplitude comes in under 2^27, so it keeps
	// its headroom.
	// (Unsigned, as those of the samples past the last one may wrap)
	const uint32_t gain = to.gain;
	const uint32_t step = to.step;
	const uint32_t curve = to.curve;
	const uint32_t samples = n;
	to.gain = static_cast<int32_t>(gain + (step + curve * samples) * samples);
	to.step = static_cast<int32_t>(step + curve * samples * 2);
	to.out = out + (to.stereo ? n * 2 : n);
	auto all = [shift = madeShift_](uint32_t x)
	               __attribute__((always_inline)) { return vdupq_n_s32(static_cast<int32_t>(x << shift)); };
	const int32x4_t i{1, 2, 3, 4};
	int32x4_t gains = vmlaq_s32(all(gain), i, vmlaq_s32(all(step), i, all(curve)));
	int32x4_t by = vmlaq_s32(all((step + curve * 4) * 4), i, all(curve * 8));
	const int32x4_t byMore = all(curve * 32);
	if (!to.stereo) {
		for (; n >= 4; n -= 4, in += 4, out += 4) {
			vst1q_s32(out, vaddq_s32(vld1q_s32(out), vqrdmulhq_s32(vld1q_s32(in), gains)));
			gains = vaddq_s32(gains, by);
			by = vaddq_s32(by, byMore);
		}
		for (; n > 0; n--) {
			vst1_lane_s32(out, plusTimes(vld1_dup_s32(out), vld1_dup_s32(in), vget_low_s32(gains)), 0);
			gains = vextq_s32(gains, gains, 1);
			in++, out++;
		}
		return;
	}
	for (; n >= 4; n -= 4, in += 4, out += 8) {
		const int32x4_t x = vqrdmulhq_s32(vld1q_s32(in), gains);
		gains = vaddq_s32(gains, by);
		by = vaddq_s32(by, byMore);
		const int32x4x2_t both = vzipq_s32(x, x);
		const int32x4_t a = vaddq_s32(vld1q_s32(out), both.val[0]);
		const int32x4_t c = vaddq_s32(vld1q_s32(out + 4), both.val[1]);
		vst1q_s32(out, a);
		vst1q_s32(out + 4, c);
	}
	for (; n > 0; n--) {
		vst1_s32(out, plusTimes(vld1_s32(out), vld1_dup_s32(in), vdup_lane_s32(vget_low_s32(gains), 0)));
		gains = vextq_s32(gains, gains, 1);
		in++, out += 2;
	}
}

void Voice::readyKit() {
	const Engine engine = settings_.engine;
	auto take = [&](bool& ready, auto& state) {
		if (!ready) {
			tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = broogReady_ =
			    brash101Ready_ = false;
			xiaEngine_ = Engine::DRUM;
			kitSettled_ = false;
			state.reset();
			ready = true;
		}
		if (pendingTrigger_) {
			state.trigger();
		}
	};
	if (isTribe(engine)) {
		take(tribeReady_, xia_.tribe);
	}
	else if (isCyc(engine)) {
		take(cycReady_, xia_.cyc);
	}
	else if (isGin(engine)) {
		take(ginReady_, xia_.gin);
	}
	else if (isUltrakik(engine)) {
		take(ultrakikReady_, xia_.ultrakik);
	}
	else if (isXia(engine)) {
		if (pendingTrigger_
		    || engine != xiaEngine_) { // or switched while the note was sounding: start the new one fresh
			startXia(engine);
		}
	}
	else if (pendingTrigger_) {
		startLxr();
		lxrLevel_ = whole::kOne;
	}
}

void Voice::makeBlock(const DrumControls& controls, int32_t numSamples, uint32_t basePhaseIncrement, bool moving) {
	const Engine engine = settings_.engine;
	// A whole block at a time, unless something's moving the pitch or a control: then no more than this render needs,
	// in eights, so it's followed as closely as ever
	int32_t n = kBlock;
	if (pendingTrigger_) {
		static uint8_t turn = 0;
		n = std::max(((numSamples + 7) & ~7), static_cast<int32_t>((++turn & 7) + 1) * 8);
	}
	else if (moving) {
		n = (numSamples + 7) & ~7;
	}
	readyKit();
	kitSettled_ = kitSettled_ && !pendingTrigger_;
	pendingTrigger_ = false;

	n = isXia(engine) ? xia::kBlockSize : std::min(n, kBlock);
	madeFrom_ = kBlock - n;
	madeShift_ = 2;
	int32_t* const out = &made_[madeFrom_];
	if (isTribe(engine)) {
		makeTribe(settingsFrom_, controls, out, n, basePhaseIncrement);
	}
	else if (isCyc(engine)) {
		makeCyc(settingsFrom_, controls, out, n, basePhaseIncrement);
	}
	else if (isGin(engine)) {
		makeGin(settingsFrom_, controls, out, n, basePhaseIncrement);
	}
	else if (isUltrakik(engine)) {
		makeUltrakik(settingsFrom_, controls, out, n, basePhaseIncrement);
	}
	else if (isXia(engine)) {
		makeXia(settingsFrom_, controls, out, basePhaseIncrement);
	}
	else {
		makeLxr(out, n, basePhaseIncrement, controls.value(DrumControls::LXR_DRIVE),
		        controls.value(DrumControls::COMMON_DECAY));
	}
	kitSettled_ = true;
}

void Voice::makeLxr(int32_t* out, int32_t numSamples, uint32_t basePhaseIncrement, int32_t driveKnob,
                    int32_t decayKnob) {
	const int32_t knobs = (driveKnob << 8) | decayKnob;
	if (knobs != lxrKnobs_) [[unlikely]] {
		lxrKnobs_ = knobs;
		lxrGain_ = cyc::driveGainFor(static_cast<float>(driveKnob) / 127.f);
		// Decay: 30 ms to 12 s to fall 60 dB across the knob, 127 holds
		const float rate =
		    (decayKnob >= 127) ? 0.f : -6.907755f / (0.03f * powf(400.f, decayKnob / 126.f) * kSampleRate);
		for (int32_t i = 0; i < 8; i++) {
			lxrPowers_[i] = static_cast<int16_t>(whole::fixed(expf(rate * static_cast<float>(i + 1)), 31) >> 16);
		}
		const float coef8 = expf(rate * 8.f);
		lxrFall_ = static_cast<int16_t>((1.f - coef8) * 32768.f + 0.5f);
		lxrFallEight_ = whole::fallFor(coef8);
		lxrFallBlock_ = whole::fallFor(expf(rate * kBlock));
	}
	const Settings& s = settings_;
	lxr::Stretches stretches;
	nextStretches(basePhaseIncrement, numSamples, stretches);
	alignas(16) lxr::Buffer<int16_t, kBlock> wave;
	alignas(16) lxr::Buffer<int16_t, kBlock> second;
	bool withSecond = false;
	switch (s.engine) {
	case Engine::DRUM:
		withSecond = renderDrum(stretches, numSamples, wave.data(), second.data());
		break;
	case Engine::SNARE:
		withSecond = renderSnare(stretches, numSamples, wave.data(), second.data());
		break;
	default:
		renderMetal(stretches, numSamples, wave.data());
		break;
	}

	alignas(16) std::array<int8_t, kBlock> transient;
	const bool withTransient = readTransient(transient.data(), numSamples);
	const bool driven = driveKnob > 0;
	alignas(16) std::array<int32_t, kBlock> scratch;
	int16x8_t envelope = vdupq_n_s16(32767);
	int32_t fall = 0;
	int32_t down = 0;
	int32_t* to = scratch.data();
	if (!driven) {
		// The voices run to twice full scale with their transient in, which only the drive takes down: half as much
		// out, at twice the amplitude
		down = clz(lxrLevel_) - 1;
		envelope = vqrdmulhq_n_s16(vld1q_s16(lxrPowers_.data()), static_cast<int16_t>((lxrLevel_ << down) >> 16));
		fall = lxrFall_;
		to = out;
	}
	const lxr::Finish f{
	    wave.data(),
	    second.data(),
	    transient.data(),
	    {static_cast<int16_t>(s.mainLevel >> 16), static_cast<int16_t>(s.modLevel >> 16), s.transientLevel},
	    envelope,
	    static_cast<int16_t>(fall),
	    -down};
	(withTransient ? (withSecond ? lxr::finish<true, true> : lxr::finish<false, true>)
	               : (withSecond ? lxr::finish<true, false> : lxr::finish<false, false>))(f, numSamples, to);
	const float before = static_cast<float>(lxrLevel_) * (1.f / 2147483648.f);
	madeShift_ = 3;
	if (driven) {
		madeShift_ = 2;
		std::array<float, 4> powers;
		vst1q_f32(powers.data(), vcvtq_n_f32_s32(vshll_n_s16(vld1_s16(lxrPowers_.data()), 16), 31));
		whole::output<true, true>(scratch.data(), out, numSamples, before / (1 << 30), powers, powers[3], lxrGain_);
	}
	if (numSamples == kBlock) [[likely]] {
		lxrLevel_ = whole::fall(lxrLevel_, lxrFallBlock_);
	}
	else {
		for (int32_t left = numSamples; left > 0; left -= 8) {
			lxrLevel_ = whole::fall(lxrLevel_, lxrFallEight_);
		}
	}
	// Once the decay has died away, so has the voice: 60 dB down, counting the drive's gain. Holding, it's never over.
	const float level = static_cast<float>(lxrLevel_) * std::max(lxrGain_, 1.f);
	const bool holding = !driven && decayKnob >= 127;
	xiaFinished_ = !holding && level < kEndLevel * 2147483648.f;
	lxrQuiet_ = !holding && level < kQuietLevel * 2147483648.f;
}

bool Voice::quiet() const {
	if (xiaFinished_) {
		return true;
	}
	if (pendingTrigger_) {
		return false;
	}
	if (isRings(settings_.engine)) {
		return rings_ != nullptr && ringsReady_ && rings::level(*rings_) < kQuietLevel;
	}
	if (isSynthEngine(settings_.engine)) {
		return false; // Its oscillators never fade: the Deluge's envelope ends the note
	}
	if (isUltrakik(settings_.engine)) {
		return ultrakikReady_ && xia_.ultrakik.level() < kQuietLevel;
	}
	if (isTribe(settings_.engine)) {
		return tribeReady_ && xia_.tribe.level() < kQuietLevel;
	}
	if (isGin(settings_.engine)) {
		return ginReady_ && xia_.gin.quiet();
	}
	if (isCyc(settings_.engine)) {
		return cycReady_ && xia_.cyc.level() < kQuietLevel;
	}
	if (isXia(settings_.engine)) {
		constexpr int32_t kQuietQ31 = static_cast<int32_t>(kQuietLevel * 2147483648.f);
		if (xiaEngine_ == Engine::TIA) {
			return xia_.tia.envelope < kQuietQ31;
		}
		if (xiaEngine_ == Engine::IIA) {
			return xia_.iia.envelope < kQuietQ31 && xia_.iia.strike < kQuietQ31;
		}
		return false;
	}
	return lxrQuiet_;
}

// XIA engines ---------------------------------------------------------------------------------------------------------

namespace {

/// The XIA engines take their pitch in 16.16 semitones, as their own phase increment tables see it. Converting the
/// Deluge's increment through those tables plays the note at the Deluge's pitch, even though the engines were made for
/// 48 kHz and the Deluge runs at 44.1 kHz. Their envelopes and other per-block steps run about 9% slower here.
int32_t xiaPitch(uint32_t basePhaseIncrement) {
	static const float kLowest = static_cast<float>(xia::phaseIncrement(0));
	if (basePhaseIncrement == 0) {
		return 0;
	}
	const float semitones = 12.f * log2f(static_cast<float>(basePhaseIncrement) / kLowest);
	return static_cast<int32_t>(std::clamp(semitones * 65536.f, 0.f, static_cast<float>(xia::kMaxPitch)));
}

/// The Cycles scales its extra knob slots to 0-0x7FFF
int32_t fullKnob(int32_t knob) {
	return (knob * 0x7FFF) / 0x7F00;
}

/// The engines' own low pass stays open: the Deluge's filters do that job
constexpr int32_t kLowPassOff = 0x7F00;

/// IIA's attack setting below 64 sets its noise strike. Strike 0-127 runs that from none to full. (Its fade-in, the
/// setting above 64, is left to the Deluge envelope.) The Cycles never sends less than 0x100.
int32_t iiaAttackForStrike(int32_t strike) {
	return 0x4000 - (strike * 0x3EA2) / 0x7F00;
}

} // namespace

void Voice::startXia(Engine engine) {
	xiaEngine_ = engine;
	cycReady_ = false;
	ginReady_ = false;
	ultrakikReady_ = false;
	brophetReady_ = false;
	bruno106Ready_ = broogReady_ = brash101Ready_ = false;
	tribeReady_ = false;
	if (engine == Engine::TIA) {
		xia::reset(xia_.tia);
		xia_.tia.from.any = false;
	}
	else {
		xia::reset(xia_.iia);
		xia_.iia.from.any = false;
	}
	xiaTrigger_ = true;
	xiaFinished_ = false;
}

void Voice::makeXia(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
                    uint32_t basePhaseIncrement) {
	const uint8_t variant = p[Patch::XIA_VARIANT];
	const uint8_t punch = p[Patch::XIA_PUNCH];
	// Whether anything but the pitch has moved since the last block
	auto moved = [&](xia::Held& from) __attribute__((noinline)) {
		if (from.phaseIncrement != basePhaseIncrement || !from.any) {
			from.phaseIncrement = basePhaseIncrement;
			from.pitch = xiaPitch(basePhaseIncrement);
		}
		if (from.any && from.variant == variant && from.punch == punch
		    && sameWords(controls.values.data(), from.controls.data(), sizeof(from.controls))) {
			return false;
		}
		from.controls = controls.values;
		from.variant = variant;
		from.punch = punch;
		from.any = true;
		return true;
	};
	auto knob = [&](uint8_t slot) __attribute__((noinline)) {
		return std::clamp<int32_t>(DrumControls::toKnob(controls.values[slot]), 0, 0x7F00);
	};
	xia::Note note{0, xiaTrigger_, false, false};
	if (xiaEngine_ == Engine::TIA) {
		xia::TiaVoice& voice = xia_.tia;
		if (moved(voice.from)) {
			xia::prepare(voice.made, {
			                             .variant = variant,
			                             .freq = {knob(DrumControls::TIA_FREQ1), knob(DrumControls::TIA_FREQ2),
			                                      knob(DrumControls::TIA_FREQ3)},
			                             .blendex = {fullKnob(knob(DrumControls::TIA_BLENDEX1)),
			                                         fullKnob(knob(DrumControls::TIA_BLENDEX2)),
			                                         fullKnob(knob(DrumControls::TIA_BLENDEX3))},
			                             .lowPass = kLowPassOff,
			                             .drive = knob(DrumControls::DRIVE),
			                             .decay = knob(DrumControls::ENGINE_DECAY),
			                             .punch = punch,
			                         });
		}
		note.pitch = voice.from.pitch;
		xia::render(voice, voice.made, note, out);
		xiaFinished_ = !voice.active;
	}
	else {
		xia::IiaVoice& voice = xia_.iia;
		if (moved(voice.from)) {
			xia::prepare(voice.made, {
			                             .variant = variant,
			                             .weight = knob(DrumControls::IIA_WEIGHT),
			                             .alloy = knob(DrumControls::IIA_ALLOY),
			                             .lowPass = kLowPassOff,
			                             .drive = knob(DrumControls::DRIVE),
			                             .shape = knob(DrumControls::IIA_SHAPE),
			                             .decay = knob(DrumControls::ENGINE_DECAY),
			                             .attack = iiaAttackForStrike(knob(DrumControls::IIA_STRIKE)),
			                             .punch = punch,
			                         });
		}
		note.pitch = voice.from.pitch;
		xia::render(voice, voice.made, note, out);
		xiaFinished_ = !voice.active;
	}
	xiaTrigger_ = false;
	// Twice the Cycles' own voice level (it halves each voice), which puts DXIA and DIIA level with the LXR and Cyc
	// engines
	madeShift_ = 3;
}

// Cyc engines ---------------------------------------------------------------------------------------------------------

void Voice::makeCyc(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
                    int32_t numSamples, uint32_t basePhaseIncrement) {
	// The controls are converted when they move, which most buffers they don't
	const std::array<int32_t, cyc::kNumMacros + 3> raw{controls.values[DrumControls::CYC_MACRO1],
	                                                   controls.values[DrumControls::CYC_MACRO1 + 1],
	                                                   controls.values[DrumControls::CYC_MACRO1 + 2],
	                                                   controls.values[DrumControls::CYC_MACRO1 + 3],
	                                                   controls.values[DrumControls::COMMON_DECAY],
	                                                   controls.values[DrumControls::CYC_DRIVE],
	                                                   (p[Patch::XIA_PUNCH] != 0) ? 1 : 2}; // (never a fresh voice's 0)
	if (!sameWords(raw.data(), xia_.cyc.raw_.data(), sizeof(raw))) {
		xia_.cyc.raw_ = raw;
		auto knob = [&](size_t i) {
			return static_cast<float>(std::clamp<int32_t>(DrumControls::toKnob(raw[i]), 0, 0x7F00)) / 0x7F00;
		};
		cyc::Settings settings;
		for (size_t i = 0; i < cyc::kNumMacros; i++) {
			settings.macro[i] = knob(i);
		}
		settings.decay = knob(cyc::kNumMacros);
		settings.drive = knob(cyc::kNumMacros + 1);
		settings.punch = p[Patch::XIA_PUNCH] != 0;
		xia_.cyc.use(settings);
	}

	xia_.cyc.make(cycKind(static_cast<Engine>(p[Patch::ENGINE])), basePhaseIncrement, static_cast<float>(kSampleRate),
	              out, numSamples);
	xiaFinished_ = xia_.cyc.finished();
}

// GIN -----------------------------------------------------------------------------------------------------------------

namespace {
/// A knob, 0 to 1. (Out of line: they're only read when something moves.)
[[gnu::noinline, gnu::cold]] float knobOf(int32_t raw) {
	return static_cast<float>(std::clamp<int32_t>(DrumControls::toKnob(raw), 0, 0x7F00)) / 0x7F00;
}
/// A knob as -1 to 1 around its centre
[[gnu::noinline, gnu::cold]] float bipolarKnobOf(int32_t raw) {
	const int32_t d = std::clamp<int32_t>(DrumControls::toKnob(raw), 0, 0x7F00) - 0x4000;
	return static_cast<float>(d) / ((d < 0) ? 0x4000 : 0x3F00);
}
} // namespace

void Voice::makeGin(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
                    int32_t numSamples, uint32_t basePhaseIncrement) {
	if (kitSettled_) {
		xia_.gin.render(xia_.gin.settings(), basePhaseIncrement, out, numSamples);
		xiaFinished_ = xia_.gin.finished();
		return;
	}
	auto knob = [&](int32_t slot) { return knobOf(controls.values[slot]); };
	auto bipolar = [&](int32_t slot) { return bipolarKnobOf(controls.values[slot]); };
	// The Decay knob moves both decays together, up to 0.6 either way: 63 times longer or shorter
	const float decayOffset = bipolar(DrumControls::COMMON_DECAY) * 0.6f;
	const uint8_t eqGain = p[Patch::GIN_EQ_GAIN];

	gin::Settings s;
	s.wave = static_cast<gin::Wave>(p[Patch::GIN_WAVE]);
	s.modMode = static_cast<gin::ModMode>(p[Patch::GIN_MOD_MODE]);
	s.noiseFilter = static_cast<gin::NoiseFilter>(p[Patch::NOISE_FILTER_TYPE]);
	s.noiseEnv = static_cast<gin::NoiseEnv>(p[Patch::GIN_NOISE_ENV]);
	s.toneAttack = knob(DrumControls::GIN_TONE_ATTACK);
	s.toneDecay = std::clamp(knob(DrumControls::GIN_TONE_DECAY) + decayOffset, 0.f, 1.f);
	s.modRate = knob(DrumControls::GIN_MOD_RATE);
	s.modAmount = bipolar(DrumControls::GIN_MOD_AMOUNT);
	s.noiseFreq = knob(DrumControls::GIN_NOISE_FREQ);
	s.noiseQ = knob(DrumControls::GIN_NOISE_RES);
	s.noiseAttack = knob(DrumControls::GIN_NOISE_ATTACK);
	s.burstSpacing = knob(DrumControls::GIN_NOISE_DECAY);
	s.noiseDecay = std::clamp(s.burstSpacing + decayOffset, 0.f, 1.f);
	s.mix = knob(DrumControls::GIN_MIX);
	s.drive = knob(DrumControls::GIN_DRIVE);
	s.eqFreq = knob(DrumControls::GIN_EQ_FREQ);
	s.eqGain = (eqGain <= 64) ? eqGain / 128.f : 0.5f + (eqGain - 64) / 126.f;
	s.level = gin::levelGain(p[Patch::GIN_LEVEL] / 127.f);

	xia_.gin.render(s, basePhaseIncrement, out, numSamples);
	xiaFinished_ = xia_.gin.finished();
}

} // namespace deluge::dsp::drum_synth

// ULTRAKIK ------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

[[gnu::cold]] ultrakik::Settings ultrakikSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p,
                                                  const DrumControls& controls) {
	auto knob = [&](int32_t slot) { return knobOf(controls.values[slot]); };
	ultrakik::Settings s;
	s.sweep = knob(DrumControls::UK_SWEEP);
	s.sweepTime = knob(DrumControls::UK_SWEEP_TIME);
	s.fold = knob(DrumControls::UK_FOLD);
	s.grit = knob(DrumControls::UK_GRIT);
	s.drive = knob(DrumControls::UK_DRIVE);
	s.click = knob(DrumControls::UK_CLICK);
	s.clickTone = knob(DrumControls::UK_CLICK_TONE);
	s.bend = bipolarKnobOf(controls.values[DrumControls::UK_BEND]);
	s.punch = knob(DrumControls::UK_PUNCH);
	s.decay = knob(DrumControls::UK_DECAY);
	s.hold = knob(DrumControls::UK_HOLD);
	s.sub = knob(DrumControls::UK_SUB);
	s.crush = static_cast<float>(p[Patch::UK_CRUSH]) / 127.f;
	s.bendTime = static_cast<float>(p[Patch::UK_BEND_TIME]) / 127.f;
	s.snap = static_cast<float>(p[Patch::UK_SNAP]) / 127.f;
	s.wave = static_cast<ultrakik::Wave>(p[Patch::UK_WAVE]);
	s.driveType = static_cast<ultrakik::DriveType>(p[Patch::UK_DRIVE_TYPE]);
	s.clickType = static_cast<ultrakik::Click>(p[Patch::UK_CLICK_TYPE]);
	return s;
}

void Voice::makeUltrakik(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
                         int32_t numSamples, uint32_t basePhaseIncrement) {
	auto& voice = xia_.ultrakik;
	if (kitSettled_) {
		voice.render(voice.settings(), basePhaseIncrement, static_cast<float>(kSampleRate), out, numSamples);
	}
	else {
		voice.render(ultrakikSettings(p, controls), basePhaseIncrement, static_cast<float>(kSampleRate), out,
		             numSamples);
	}
	xiaFinished_ = xia_.ultrakik.finished();
}

} // namespace deluge::dsp::drum_synth

// RINGS ---------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

namespace {
/// A RINGS knob, 0 to 1, at the controls' full 8.8 resolution so automation and cables move it smoothly
float ringsKnob(const DrumControls& controls, int32_t slot) {
	return static_cast<float>(std::clamp<int32_t>(DrumControls::toKnob(controls.values[slot]), 0, 0x7F00)) / 0x7F00;
}

/// Roughly how long RINGS rings at a damping knob (0 to 1) to fall 60 dB, as Rings works out its strings' decay: 70 ms
/// to 18 s, holding from 0.95 up
float ringsDecaySeconds(float damping) {
	if (damping >= 0.95f) {
		return 1000.f;
	}
	const float lf = damping * (2.f - damping);
	return 0.07f * exp2f(lf * 8.f);
}

/// Starting knobs per model: structure, brightness, damping, position
constexpr std::array<std::array<uint8_t, 4>, static_cast<size_t>(rings::Model::NUM_MODELS)> kRingsDefaults{{
    {32, 70, 70, 40}, // Modal: near harmonic, a bell-ish bar
    {50, 64, 70, 40}, // Sympathetic
    {40, 70, 64, 40}, // String: a little dispersion
    {50, 50, 60, 30}, // FM
    {64, 64, 70, 40}, // Chord
}};
} // namespace

DrumControls ringsControlsFor(rings::Model model) {
	using S = DrumControls;
	const auto& d = kRingsDefaults[std::min<size_t>(static_cast<size_t>(model), kRingsDefaults.size() - 1)];
	DrumControls c;
	for (int32_t i = 0; i < S::NUM_SLOTS; i++) {
		c.values[i] = S::fromValue(64);
	}
	c.values[S::RINGS_STRUCTURE] = S::fromValue(d[0]);
	c.values[S::RINGS_BRIGHTNESS] = S::fromValue(d[1]);
	c.values[S::RINGS_DAMPING] = S::fromValue(d[2]);
	c.values[S::RINGS_POSITION] = S::fromValue(d[3]);
	c.values[S::RINGS_BOW] = S::fromValue(0);
	c.values[S::RINGS_DRIVE] = S::fromValue(0);
	c.values[S::LXR_DRIVE] = S::fromValue(0);
	return c;
}

RowSetup rowSetupForRings(int32_t dampingKnob) {
	// At the note, the envelope fully open while the key is down (Rings' own damping shapes each strike), and a release
	// that lets the resonator ring on after the key is let go, as a struck or plucked instrument does
	return {0, 30, -1, false, 5, 0, 50, envelopeReleaseFor(ringsDecaySeconds(static_cast<float>(dampingKnob) / 127.f))};
}

void Voice::renderRings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
                        int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                        int32_t amplitudeIncrement) {
	// The Deluge voice gives RINGS its resonators. Without them (switched to RINGS mid-note) there's nothing to play.
	if (rings_ == nullptr) {
		xiaFinished_ = true;
		return;
	}
	if (!ringsReady_) {
		rings::reset(*rings_);
		ringsReady_ = true;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		rings::trigger(*rings_);
	}
	ringsPlays_ = true;
	using S = DrumControls;
	const rings::Controls now{controls.values[S::RINGS_STRUCTURE],
	                          controls.values[S::RINGS_BRIGHTNESS],
	                          controls.values[S::RINGS_DAMPING],
	                          controls.values[S::RINGS_POSITION],
	                          controls.values[S::RINGS_BOW],
	                          controls.values[S::RINGS_DRIVE],
	                          p[Patch::RINGS_MODEL] * 256 + p[Patch::RINGS_POLY]};
	// Halved like the Cyc engines, which leaves it q30 like the LXR engines'
	xiaFinished_ = rings::render(*rings_, now, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth

// BROPHET -------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

namespace {

/// The poly float engines' (BROPHET, BRUNO106, BROOG) chunk into the voice's q31 buffer: out += chunk * amplitude,
/// the amplitude ramping a step each sample, saturating. Eight at once in NEON (two independent fours, so the A9 has
/// one to issue while the other waits), the same sums as one at a time: chunk * amplitude converted with no fraction
/// is q31_from_float(chunk * amplitude / 2^31), both saturating.
void addFloatChunk(int32_t* out, const float* chunk, int32_t n, int32_t& amplitude, int32_t amplitudeIncrement) {
	int32_t i = 0;
	if (n >= 8) {
		const int32x4_t step8 = vdupq_n_s32(amplitudeIncrement * 8);
		int32x4_t ampsA = {amplitude + amplitudeIncrement, amplitude + amplitudeIncrement * 2,
		                   amplitude + amplitudeIncrement * 3, amplitude + amplitudeIncrement * 4};
		int32x4_t ampsB = vaddq_s32(ampsA, vdupq_n_s32(amplitudeIncrement * 4));
		for (; i + 8 <= n; i += 8) {
			const float32x4_t xA = vmulq_f32(vld1q_f32(chunk + i), vcvtq_f32_s32(ampsA));
			const float32x4_t xB = vmulq_f32(vld1q_f32(chunk + i + 4), vcvtq_f32_s32(ampsB));
			const int32x4_t oA = vld1q_s32(out + i);
			const int32x4_t oB = vld1q_s32(out + i + 4);
			vst1q_s32(out + i, vqaddq_s32(oA, vcvtq_s32_f32(xA)));
			vst1q_s32(out + i + 4, vqaddq_s32(oB, vcvtq_s32_f32(xB)));
			ampsA = vaddq_s32(ampsA, step8);
			ampsB = vaddq_s32(ampsB, step8);
		}
		amplitude += amplitudeIncrement * i;
	}
	for (; i < n; i++) {
		amplitude += amplitudeIncrement;
		out[i] = add_saturate(out[i], q31_from_float(chunk[i] * static_cast<float>(amplitude) * (1.f / 2147483648.f)));
	}
}

} // namespace

// The Bribe engines' switches on params ------------------------------------------------------------------------

namespace {
struct SwitchOnSlot {
	Patch::Param param;
	uint8_t slot;
};
/// Each on a slot its engine has no other use for
constexpr SwitchOnSlot kSwitchSlots[] = {
    {Patch::BRUNO_PULSE, DrumControls::BRUNO_PULSE_SW},       {Patch::BRUNO_SAW, DrumControls::BRUNO_SAW_SW},
    {Patch::BRUNO_HPF, DrumControls::BRUNO_HPF_SW},           {Patch::BRASH_SUB_MODE, DrumControls::BRASH_SUB_MODE_SW},
    {Patch::BROPHET_WAVE_A, DrumControls::BROPHET_WAVE_A_SW}, {Patch::BROPHET_WAVE_B, DrumControls::BROPHET_WAVE_B_SW},
    {Patch::BROPHET_SYNC, DrumControls::BROPHET_SYNC_SW},     {Patch::BROOG_WAVE1, DrumControls::BROOG_WAVE1_SW},
    {Patch::BROOG_WAVE2, DrumControls::BROOG_WAVE2_SW},       {Patch::BROOG_WAVE3, DrumControls::BROOG_WAVE3_SW},
    {Patch::BROOG_SYNC, DrumControls::BROOG_SYNC_SW},
};
} // namespace

uint32_t switchSlotsOf(Engine engine) {
	uint32_t slots = 0;
	if (isBrophet(engine) || isBruno106(engine) || isBroog(engine) || isBrash101(engine)) {
		for (const SwitchOnSlot& s : kSwitchSlots) {
			if (Patch::isUsedBy(s.param, engine)) {
				slots |= 1u << s.slot;
			}
		}
	}
	return slots;
}

int32_t switchSlot(Patch::Param p) {
	for (const SwitchOnSlot& s : kSwitchSlots) {
		if (s.param == p) {
			return s.slot;
		}
	}
	return -1;
}

void applySwitchControls(std::array<uint8_t, Patch::NUM_PARAMS>& effective, const DrumControls& controls,
                         Engine engine) {
	if (!isBrophet(engine) && !isBruno106(engine) && !isBroog(engine) && !isBrash101(engine)) {
		return;
	}
	for (const SwitchOnSlot& s : kSwitchSlots) {
		if (!Patch::isUsedBy(s.param, engine)) {
			continue;
		}
		const int32_t option = switchFromValue(controls.value(s.slot), Patch::maxValue(s.param) + 1);
		if (option >= 0) {
			effective[s.param] = static_cast<uint8_t>(option);
		}
	}
}

// Only when an engine's controls are set up (a new engine or preset, an old song): kept out of the hot code
__attribute__((noinline)) PLACE_SDRAM_TEXT void clearSwitchSlots(DrumControls& controls, Engine engine) {
	for (const SwitchOnSlot& s : kSwitchSlots) {
		if (Patch::isUsedBy(s.param, engine)) {
			controls.values[s.slot] = DrumControls::fromValue(0);
		}
	}
}

brophet::Settings brophetSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls) {
	using S = DrumControls;
	using namespace brophet;
	auto knob = [&](int32_t slot) { return ringsKnob(controls, slot); };
	const auto waveA =
	    static_cast<WaveA>(std::min<uint8_t>(p[Patch::BROPHET_WAVE_A], static_cast<uint8_t>(WaveA::NUM) - 1));
	const auto waveB =
	    static_cast<WaveB>(std::min<uint8_t>(p[Patch::BROPHET_WAVE_B], static_cast<uint8_t>(WaveB::NUM) - 1));
	const auto dest = static_cast<PolyModDest>(
	    std::min<uint8_t>(p[Patch::BROPHET_PM_DEST], static_cast<uint8_t>(PolyModDest::NUM) - 1));
	// Pro-53's poly mod depths: the envelope's squared from 0.4 to 5.1, so its first half is fine and its top sweeps
	// octaves
	const float envKnob = 0.4f + 4.7f * knob(S::BROPHET_PM_ENV);
	const float pmEnv = (controls.values[S::BROPHET_PM_ENV] <= S::fromValue(0)) ? 0.f : envKnob * envKnob - 0.16f;
	// Osc B in semitone steps, two octaves each way on the keys and four off them (around middle C), as Pro-53's knob
	// doubles its range with the keyboard off; then the detune; 91.3 semitones down in the low range, as Pro-53
	const bool keysB = p[Patch::BROPHET_FIXED_B] == 0;
	const int32_t range = keysB ? 24 : 48;
	const int32_t coarse =
	    std::clamp<int32_t>((static_cast<int32_t>(controls.value(S::BROPHET_FREQ_B)) - 64) * range / 63, -range, range);
	const float semitonesB = static_cast<float>(coarse) + (knob(S::BROPHET_FINE_B) - 64.f / 127.f) * (127.f / 126.f)
	                         + ((p[Patch::BROPHET_LOW_B] != 0) ? -91.3f : 0.f);
	return settingsFor(waveA, waveB, dest, p[Patch::BROPHET_SYNC] != 0, keysB, knob(S::BROPHET_MIX_A),
	                   2.f * knob(S::BROPHET_MIX_B), 0.35f * 5.f * knob(S::BROPHET_NOISE), pmEnv,
	                   3.09f * knob(S::BROPHET_PM_OSC_B), knob(S::BROPHET_PW_A) * 2.f - 1.f,
	                   knob(S::BROPHET_PW_B) * 2.f - 1.f, semitonesB);
}

DrumControls brophetControlsFor() {
	using S = DrumControls;
	DrumControls c;
	for (int32_t i = 0; i < S::NUM_SLOTS; i++) {
		c.values[i] = S::fromValue(64);
	}
	c.values[S::BROPHET_PW_A] = S::fromValue(48);
	c.values[S::BROPHET_PW_B] = S::fromValue(48);
	c.values[S::BROPHET_FREQ_B] = S::fromValue(64);
	c.values[S::BROPHET_FINE_B] = S::fromValue(70);
	c.values[S::BROPHET_PM_ENV] = S::fromValue(0);
	c.values[S::BROPHET_PM_OSC_B] = S::fromValue(0);
	c.values[S::BROPHET_MIX_A] = S::fromValue(127);
	c.values[S::BROPHET_MIX_B] = S::fromValue(90);
	c.values[S::BROPHET_NOISE] = S::fromValue(0);
	c.values[S::BROPHET_ANALOG] = S::fromValue(42);
	c.values[S::CYC_DRIVE] = S::fromValue(0);
	c.values[S::LXR_DRIVE] = S::fromValue(0);
	clearSwitchSlots(c, Engine::BROPHET);
	return c;
}

void Voice::startBrophet(const DrumControls& controls) {
	if (!brophetReady_) {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = bruno106Ready_ = broogReady_ = brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		xia_.brophet = brophet::Voice{};
		brophetReady_ = true;
	}
	pendingTrigger_ = false;
	// Each note its own drift and phases
	static uint32_t seed = 0x2545F491;
	seed += 0x9E3779B9;
	brophet::trigger(xia_.brophet, ringsKnob(controls, DrumControls::BROPHET_ANALOG), seed);
}

void Voice::renderBrophet(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                          int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                          int32_t amplitudeIncrement) {
	if (!brophetReady_ || pendingTrigger_) [[unlikely]] {
		startBrophet(controls);
	}
	xia_.brophet.env = polyModEnvelope_;
	brophet::render(xia_.brophet, p, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth

// BRUNO106 ------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

DrumControls bruno106ControlsFor() {
	using S = DrumControls;
	DrumControls c;
	for (int32_t i = 0; i < S::NUM_SLOTS; i++) {
		c.values[i] = S::fromValue(64);
	}
	c.values[S::BRUNO_PW] = S::fromValue(0);
	c.values[S::BRUNO_SUB] = S::fromValue(0);
	c.values[S::BRUNO_NOISE] = S::fromValue(0);
	c.values[S::BRUNO_SLOP] = S::fromValue(40);
	c.values[S::CYC_DRIVE] = S::fromValue(0);
	c.values[S::LXR_DRIVE] = S::fromValue(0);
	clearSwitchSlots(c, Engine::BRUNO106);
	return c;
}

namespace {
/// A knob, 0 to 0x7F00, worked out when its raw control moves, which most buffers it doesn't
[[gnu::always_inline]] inline void convertKnob(int32_t& knob, int32_t& from, int32_t raw) {
	if (raw != from) {
		from = raw;
		knob = std::clamp<int32_t>(DrumControls::toKnob(raw), 0, 0x7F00);
	}
}

[[gnu::noinline]] void convertKnobs(bruno106::DcoVoice& v, const DrumControls& controls) {
	convertKnob(v.settings.pw, v.rawPw, controls.values[DrumControls::BRUNO_PW]);
	convertKnob(v.settings.sub, v.rawSub, controls.values[DrumControls::BRUNO_SUB]);
	convertKnob(v.settings.noise, v.rawNoise, controls.values[DrumControls::BRUNO_NOISE]);
}
} // namespace

void Voice::renderBruno106(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                           int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	bruno106::DcoVoice& v = xia_.bruno106Dco;
	if (!bruno106Ready_) [[unlikely]] {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = broogReady_ = brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		v = bruno106::DcoVoice{};
		// All to be converted
		v.rawPw = ~controls.values[DrumControls::BRUNO_PW];
		v.rawSub = ~controls.values[DrumControls::BRUNO_SUB];
		v.rawNoise = ~controls.values[DrumControls::BRUNO_NOISE];
		bruno106Ready_ = true;
		pendingTrigger_ = true;
	}
	if (pendingTrigger_) [[unlikely]] {
		pendingTrigger_ = false;
		// Each note its own slop and starting phase
		static uint32_t seed = 0x6A09E667;
		seed += 0x9E3779B9;
		bruno106::triggerDco(v, ringsKnob(controls, DrumControls::BRUNO_SLOP), seed);
	}
	const bool moved =
	    ((controls.values[DrumControls::BRUNO_PW] ^ v.rawPw) | (controls.values[DrumControls::BRUNO_SUB] ^ v.rawSub)
	     | (controls.values[DrumControls::BRUNO_NOISE] ^ v.rawNoise))
	    != 0;
	// Just the saw, or not even that, and nothing moving. (A new note isn't plain yet.)
	if (!moved && v.plain == p[Patch::BRUNO_SAW] + 1 && p[Patch::BRUNO_PULSE] == 0) {
		const int32_t amplitudeTo = amplitude + amplitudeIncrement * numSamples;
		if (!dco::tooLoudForPlain(amplitude, amplitudeTo)) [[likely]] {
			bruno106::renderPlainDco(v, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeTo);
			return;
		}
	}
	if (moved) {
		convertKnobs(v, controls);
	}
	v.settings.sawOn = p[Patch::BRUNO_SAW] != 0;
	v.settings.pulseOn = p[Patch::BRUNO_PULSE] != 0;
	bruno106::renderDco(v, v.settings, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth

// TRIBE ---------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

const TribeRow& tribeRow(Engine engine, int32_t row) {
	const TribeKit& kit = kTribeKits[0];
	if (row >= 0 && row < kTribeKitRows) {
		return kit.rows[row];
	}
	for (const TribeRow& r : kit.rows) {
		if (r.engine == engine) {
			return r;
		}
	}
	// A voice the first kit leaves out (the cowbell): the first kit that has it
	for (int32_t k = 1; k < kNumTribeKits; k++) {
		for (const TribeRow& r : kTribeKits[k].rows) {
			if (r.engine == engine) {
				return r;
			}
		}
	}
	return kit.rows[0];
}

DrumControls tribeControlsFor(const TribeRow& row) {
	DrumControls c;
	for (int32_t i = 0; i < tribe::NUM_KNOBS; i++) {
		c.values[i] = DrumControls::fromValue(row.knobs[i]);
	}
	return c;
}

RowSetup rowSetupForTribe(const TribeRow& row) {
	tribe::Settings s;
	for (int32_t i = 0; i < tribe::NUM_KNOBS; i++) {
		s.knob[i] = static_cast<float>(row.knobs[i]) / 127.f;
	}
	const float t60 = tribe::decaySeconds(tribeKind(row.engine), s);
	RowSetup setup{row.transpose, 30, -1, row.choke, 5, 0, 50, envelopeReleaseFor(t60)};
	setup.kick = row.engine == Engine::TR_KICK;
	return setup;
}

void Voice::makeTribe(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* out,
                      int32_t numSamples, uint32_t basePhaseIncrement) {
	static_assert(static_cast<int32_t>(DrumControls::TR_MORPH) == tribe::MORPH
	                  && static_cast<int32_t>(DrumControls::TR_DRIVE) == tribe::DRIVE
	                  && static_cast<int32_t>(DrumControls::TR_DECAY) == tribe::DECAY
	                  && static_cast<int32_t>(DrumControls::TR_CHARACTER) == tribe::CHARACTER,
	              "TRIBE's knobs sit on the control slots in their own order");
	// The controls are converted when they move, which most buffers they don't
	auto& voice = xia_.tribe;
	const int32_t switches =
	    (p[Patch::TR_CRUSH] << 2) | ((p[Patch::XIA_PUNCH] != 0) ? 1 : 2); // (never a fresh voice's 0)
	if (voice.raw_[tribe::NUM_KNOBS] != switches
	    || !sameWords(controls.values.data(), voice.raw_.data(), tribe::NUM_KNOBS * sizeof(int32_t))) {
		std::copy(controls.values.begin(), controls.values.begin() + tribe::NUM_KNOBS, voice.raw_.begin());
		voice.raw_[tribe::NUM_KNOBS] = switches;
		tribe::Settings s;
		for (int32_t i = 0; i < tribe::NUM_KNOBS; i++) {
			// The controls' full 8.8 resolution, so automation and cables move them smoothly
			s.knob[i] =
			    static_cast<float>(std::clamp<int32_t>(DrumControls::toKnob(controls.values[i]), 0, 0x7F00)) / 0x7F00;
		}
		s.crush = static_cast<float>(p[Patch::TR_CRUSH]) / 127.f;
		s.punch = p[Patch::XIA_PUNCH] != 0;
		voice.use(s);
	}
	voice.make(tribeKind(static_cast<Engine>(p[Patch::ENGINE])), basePhaseIncrement, static_cast<float>(kSampleRate),
	           out, numSamples);
	xiaFinished_ = xia_.tribe.finished();
}

} // namespace deluge::dsp::drum_synth

// BROOG ---------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

DrumControls broogControlsFor() {
	using S = DrumControls;
	DrumControls c;
	for (int32_t i = 0; i < S::NUM_SLOTS; i++) {
		c.values[i] = S::fromValue(64);
	}
	c.values[S::BROOG_OSC2_FREQ] = S::fromValue(65);
	c.values[S::BROOG_OSC3_FREQ] = S::fromValue(64);
	c.values[S::BROOG_MIX1] = S::fromValue(127);
	c.values[S::BROOG_MIX2] = S::fromValue(127);
	c.values[S::BROOG_MIX3] = S::fromValue(0);
	c.values[S::BROOG_NOISE] = S::fromValue(0);
	c.values[S::BROOG_MOD_MIX] = S::fromValue(0);
	c.values[S::BROOG_MOD_AMOUNT] = S::fromValue(0);
	c.values[S::BROOG_SLOP] = S::fromValue(40);
	c.values[S::BROOG_FM] = S::fromValue(0);
	c.values[S::CYC_DRIVE] = S::fromValue(0);
	c.values[S::LXR_DRIVE] = S::fromValue(0);
	clearSwitchSlots(c, Engine::BROOG);
	return c;
}

void Voice::startBroog(const DrumControls& controls) {
	if (!broogReady_) {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		xia_.broog = broog::Voice{};
		broogReady_ = true;
	}
	pendingTrigger_ = false;
	// Each note its own slop and starting phases
	static uint32_t seed = 0x3C6EF372;
	seed += 0x9E3779B9;
	broog::trigger(xia_.broog, ringsKnob(controls, DrumControls::BROOG_SLOP), seed);
}

void Voice::renderBroog(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
                        int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                        int32_t amplitudeIncrement) {
	if (!broogReady_ || pendingTrigger_) [[unlikely]] {
		startBroog(controls);
	}
	static_assert(DrumControls::BROOG_OSC2_FREQ == broog::OSC2_FREQ && DrumControls::BROOG_FM == broog::FM);
	static_assert(Patch::BROOG_MIX_OFF - Patch::BROOG_WAVE1 + 1 == sizeof(broog::Switches));
	if (numSamples <= 0) {
		return;
	}
	auto& voice = xia_.broog;
	const uint8_t* const switches = p.data() + Patch::BROOG_WAVE1;
	const int32_t* const raw = controls.values.data();
	if (voice.holding) [[likely]] {
		broog::playHeld(voice, switches, raw, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	broog::play(voice, switches, raw, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth

// BRASH101 ------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

DrumControls brash101ControlsFor() {
	using S = DrumControls;
	DrumControls c;
	for (int32_t i = 0; i < S::NUM_SLOTS; i++) {
		c.values[i] = S::fromValue(64);
	}
	c.values[S::BRASH_PW] = S::fromValue(0);
	c.values[S::BRASH_SUB] = S::fromValue(0);
	c.values[S::BRASH_NOISE] = S::fromValue(0);
	c.values[S::BRASH_SLOP] = S::fromValue(30);
	c.values[S::BRASH_PULSE] = S::fromValue(0);
	c.values[S::BRASH_SAW] = S::fromValue(127);
	c.values[S::CYC_DRIVE] = S::fromValue(0);
	c.values[S::LXR_DRIVE] = S::fromValue(0);
	clearSwitchSlots(c, Engine::BRASH101);
	return c;
}

namespace {
[[gnu::noinline]] void convertKnobs(brash101::VcoVoice& v, const DrumControls& controls) {
	convertKnob(v.settings.pulse, v.rawPulse, controls.values[DrumControls::BRASH_PULSE]);
	convertKnob(v.settings.saw, v.rawSaw, controls.values[DrumControls::BRASH_SAW]);
	convertKnob(v.settings.sub, v.rawSub, controls.values[DrumControls::BRASH_SUB]);
	convertKnob(v.settings.noise, v.rawNoise, controls.values[DrumControls::BRASH_NOISE]);
	convertKnob(v.settings.pw, v.rawPw, controls.values[DrumControls::BRASH_PW]);
}
} // namespace

void Voice::renderBrash101(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                           int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	using S = DrumControls;
	brash101::VcoVoice& v = xia_.brash101Vco;
	if (!brash101Ready_) [[unlikely]] {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = broogReady_ = false;
		xiaEngine_ = Engine::DRUM;
		v = brash101::VcoVoice{};
		// All to be converted
		v.rawPulse = ~controls.values[S::BRASH_PULSE];
		v.rawSaw = ~controls.values[S::BRASH_SAW];
		v.rawSub = ~controls.values[S::BRASH_SUB];
		v.rawNoise = ~controls.values[S::BRASH_NOISE];
		v.rawPw = ~controls.values[S::BRASH_PW];
		brash101Ready_ = true;
		pendingTrigger_ = true;
	}
	if (pendingTrigger_) [[unlikely]] {
		pendingTrigger_ = false;
		// Each note its own slop; the VCO keeps running through a mono voice's notes
		static uint32_t seed = 0xA54FF53A;
		seed += 0x9E3779B9;
		brash101::triggerVco(v, ringsKnob(controls, DrumControls::BRASH_SLOP), seed);
	}
	const bool moved = ((controls.values[S::BRASH_PULSE] ^ v.rawPulse) | (controls.values[S::BRASH_SAW] ^ v.rawSaw)
	                    | (controls.values[S::BRASH_SUB] ^ v.rawSub) | (controls.values[S::BRASH_NOISE] ^ v.rawNoise)
	                    | (controls.values[S::BRASH_PW] ^ v.rawPw))
	                   != 0;
	// Just the saw and nothing moving. (A new note isn't plain yet, and with no sub its mode can wait.)
	if (!moved && v.plain) {
		const int32_t amplitudeTo = amplitude + amplitudeIncrement * numSamples;
		if (!dco::tooLoudForPlain(amplitude, amplitudeTo)) [[likely]] {
			brash101::renderPlainVco(v, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeTo);
			return;
		}
	}
	if (moved) {
		convertKnobs(v, controls);
	}
	v.settings.subMode = static_cast<brash101::SubMode>(p[Patch::BRASH_SUB_MODE]);
	brash101::renderVco(v, v.settings, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth
