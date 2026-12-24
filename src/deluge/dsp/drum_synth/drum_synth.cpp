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
#include "processing/engines/cpu_variant.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <cmath>
#include <limits>
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

extern "C" const int8_t drumSynthTransientData[deluge::dsp::drum_synth::kNumTransientSamples][2205];
// The Deluge's 256-point sine, from util/lookuptables. Declared here rather than through util/waves.h so this file
// stays free of the GUI headers that waves.h drags in, and can be unit tested on its own.
extern const int16_t sineWaveSmall[];
// The envelope rates, also from util/lookuptables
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
/// RINGS is never over before it has had this long to sound (100 ms)
constexpr int32_t kRingsMinSamples = 4410;

int32_t toQ31(float f) {
	return static_cast<int32_t>(std::clamp(f, -1.f, 1.f) * 2147483647.f);
}

uint32_t toPhaseIncrement(float f) {
	return static_cast<uint32_t>(std::clamp(f, 0.f, kMaxPhaseIncrement));
}

/// Same as getSine() in util/waves.h: linear interpolation of the 256-point table, giving a full-range q31
[[gnu::always_inline]] inline int32_t sine(uint32_t phase) {
	const uint32_t index = phase >> 24;
	const int32_t strength2 = (phase >> 8) & 65535;
	const int32_t strength1 = 65536 - strength2;
	return sineWaveSmall[index] * strength1 + sineWaveSmall[index + 1] * strength2;
}

/// Add a chunk of an engine's q31 output into out at the Deluge's amplitude, which steps on by amplitudeIncrement
/// before each sample: halved, which leaves it q30 like the LXR engines', then up 2 bits. Four at a time where there's
/// NEON (to within 3 of the 2^31 scale of the one at a time sum).
void addAtAmplitude(int32_t* out, const int32_t* in, int32_t n, int32_t& amplitude, int32_t amplitudeIncrement) {
	int32_t i = 0;
#if defined(__ARM_NEON)
	int32x4_t amps = vaddq_s32(vdupq_n_s32(amplitude), vmulq_n_s32(int32x4_t{1, 2, 3, 4}, amplitudeIncrement));
	const int32x4_t step = vdupq_n_s32(amplitudeIncrement * 4);
	for (; i + 4 <= n; i += 4) {
		// (x * a) >> 31, the same as ((x >> 1) * a >> 32) << 2 but for its last two bits
		vst1q_s32(out + i, vaddq_s32(vld1q_s32(out + i), vqdmulhq_s32(vld1q_s32(in + i), amps)));
		amps = vaddq_s32(amps, step);
	}
	amplitude += amplitudeIncrement * i;
#endif
	for (; i < n; i++) {
		amplitude += amplitudeIncrement;
		out[i] += multiply_32x32_rshift32(in[i] >> 1, amplitude) << 2;
	}
}

/// Full-range triangle, starting at its lowest point
[[gnu::always_inline]] inline int32_t triangle(uint32_t phase) {
	const uint32_t folded = std::min<uint32_t>((phase >= 0x80000000u) ? -phase : phase, 0x7FFFFFFFu);
	return static_cast<int32_t>((folded << 1) - 0x80000000u);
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
	rawPatch_ = patch.bytes();
	rawControls_ = controls.values;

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
	settingsValid_ = true;

	Settings& s = settings_;
	s.engine = engine;
	s.oscWave = static_cast<Wave>(effective[Patch::OSC_WAVE]);
	s.modWave = static_cast<Wave>(effective[Patch::MOD_WAVE]);
	s.mod2Wave = static_cast<Wave>(effective[Patch::MOD2_WAVE]);
	s.mixMode = effective[Patch::MIX_MODE] != 0;
	s.fmAmount = effective[Patch::FM_AMOUNT] / 127.f;
	s.fm2Amount = effective[Patch::FM2_AMOUNT] / 127.f;
	s.modRatio = ratioFromParams(effective[Patch::MOD_COARSE], effective[Patch::MOD_FINE]);
	s.mod2Ratio = ratioFromParams(effective[Patch::MOD2_COARSE], effective[Patch::MOD2_FINE]);

	s.pitchDecayPerTick = pitchDecayFromParam(effective[Patch::PITCH_DECAY]);
	s.pitchSlope = pitchSlopeFromParam(effective[Patch::PITCH_SLOPE]);
	const float amount = effective[Patch::PITCH_AMOUNT] / 127.f;
	s.pitchAmount = amount * amount * kPitchAmountFactor;

	s.noiseMix = effective[Patch::NOISE_MIX] / 127.f;
	s.noisePhaseIncrement =
	    static_cast<uint32_t>(effective[Patch::NOISE_PITCH] / 127.f * kNoiseMaxRate / kSampleRate * 4294967296.f);
	s.noiseFilter = static_cast<NoiseFilter>(effective[Patch::NOISE_FILTER_TYPE]);
	const float cutoff = kCutoffMin * powf(kCutoffMax / kCutoffMin, effective[Patch::NOISE_CUTOFF] / 127.f);
	s.filter = whole::svfCoefsFrom(tanf(3.14159265f * std::min(cutoff, 0.45f * kSampleRate) / kSampleRate),
	                               2.f - 1.95f * (effective[Patch::NOISE_RESONANCE] / 127.f));
	tickBase_ = 0xFFFFFFFFu;

	s.transientMode = effective[Patch::TRANS_MODE];
	s.transientVolume = effective[Patch::TRANS_VOLUME] / 127.f;
	// LXR: "range about 0.25 to 4"
	s.transientPitch = 1.f + ((effective[Patch::TRANS_PITCH] / 33.9f) - 0.75f);
	s.transientPhaseIncrement = static_cast<uint32_t>(s.transientPitch * (1 << 20));
}

void Voice::trigger(const Patch& patch) {
	(void)patch;
	pendingTrigger_ = true;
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
	pitchEnvelope_ = 1.f;
	snapEnvelope_ = 1.f;
	filterState_ = {};
	tickBase_ = 0xFFFFFFFFu;
	samplesUntilTick_ = 0;
}

int32_t Voice::random() {
	random_ ^= random_ << 13;
	random_ ^= random_ >> 17;
	random_ ^= random_ << 5;
	return static_cast<int32_t>(random_);
}

/// Each wave has a loop of its own, so nothing is looked up twice
template <typename Offset>
[[gnu::always_inline]] inline void Voice::play(Wave w, Osc& osc, int32_t* __restrict out, int32_t n, Offset offset) {
	uint32_t phase = osc.phase;
	const uint32_t step = osc.phaseIncrement;
	switch (w) {
	case Wave::SINE:
		for (int32_t i = 0; i < n; i++, phase += step) {
			out[i] = sine(phase + offset(i));
		}
		break;
	case Wave::TRIANGLE:
		for (int32_t i = 0; i < n; i++, phase += step) {
			out[i] = triangle(phase + offset(i));
		}
		break;
	case Wave::SAW:
		for (int32_t i = 0; i < n; i++, phase += step) {
			out[i] = static_cast<int32_t>(phase + offset(i));
		}
		break;
	case Wave::SQUARE:
		for (int32_t i = 0; i < n; i++, phase += step) {
			out[i] = (static_cast<int32_t>(phase + offset(i)) >> 31) ^ std::numeric_limits<int32_t>::max();
		}
		break;
	default: {
		// Sample-and-hold noise, a new value each cycle, so it can be tuned like the LXR's
		int32_t held = osc.held;
		for (int32_t i = 0; i < n; i++) {
			const uint32_t next = phase + step;
			if (next < phase) {
				held = random();
			}
			out[i] = held;
			phase = next;
		}
		osc.held = held;
		break;
	}
	}
	osc.phase = phase;
}

void Voice::controlTick(uint32_t basePhaseIncrement) {
	// Once the pitch envelopes are over, a tick at the same pitch and settings only comes to the same again
	if (basePhaseIncrement == tickBase_) {
		return;
	}
	const Settings& s = settings_;

	// Pitch envelope: a linear decay bent by the slope curve (LXR DecayEg_calc). The metal engine has none.
	float envelope = 0;
	if (s.engine != Engine::METAL) {
		pitchEnvelope_ = std::max(pitchEnvelope_ - s.pitchDecayPerTick, 0.f);
		// At slope 0 the LXR curve is 0 / 0 on the first tick, so keep the divisor off zero
		envelope = (1 + s.pitchSlope) * pitchEnvelope_ / std::max(1 + s.pitchSlope * pitchEnvelope_, 1e-6f);
	}
	float pitchMod = 1 + envelope * s.pitchAmount;
	bool settled = envelope == 0.f;

	// Snap: a very fast pitch spike instead of a transient sample (LXR SnapEg_calc)
	if (s.transientMode == kTransientSnap && snapEnvelope_ > 0) {
		pitchMod += snapEnvelope_ * snapEnvelope_ * kSnapMax * s.transientVolume;
		snapEnvelope_ -= kSnapReduction * s.transientPitch * kTickScale;
		settled = false;
	}
	tickBase_ = settled ? basePhaseIncrement : 0xFFFFFFFFu;

	const float base = static_cast<float>(basePhaseIncrement);
	main_.phaseIncrement = toPhaseIncrement(base * pitchMod);
	// The LXR's wavetable carriers get four times the FM depth of its sine
	const float carrierDepth = (s.oscWave == Wave::SINE) ? 1.f : 4.f;

	switch (s.engine) {
	case Engine::DRUM:
		mod_.phaseIncrement = toPhaseIncrement(base * s.modRatio);
		if (s.mixMode) {
			mainLevel_ = toQ31(1.f - s.fmAmount);
			modLevel_ = toQ31(s.fmAmount);
		}
		else {
			// The LXR scales the mod osc by the FM amount and then the FM depth by it again. Depth is stored divided
			// by 8 to leave room for the x4.
			fmDepth_ = toQ31(s.fmAmount * s.fmAmount * envelope * carrierDepth / 8);
		}
		break;

	case Engine::SNARE:
		noise_.phaseIncrement = s.noisePhaseIncrement;
		mainLevel_ = toQ31(1.f - s.noiseMix);
		modLevel_ = toQ31(s.noiseMix * kNoiseGain);
		break;

	case Engine::METAL:
	default:
		// Like the LXR, the mod oscs follow the note but not the snap
		mod_.phaseIncrement = toPhaseIncrement(base * s.modRatio);
		mod2_.phaseIncrement = toPhaseIncrement(base * s.mod2Ratio);
		modLevel_ = toQ31(s.fmAmount);
		mod2Level_ = toQ31(s.fm2Amount);
		fmDepth_ = toQ31(carrierDepth / 8);
		break;
	}

	transientLevel_ = toQ31(s.transientVolume);
}

void Voice::addTransient(int32_t* out, int32_t n) {
	const uint8_t mode = settings_.transientMode;
	if (mode < kTransientSampleFirst) {
		return;
	}
	const int8_t* table = drumSynthTransientData[mode - kTransientSampleFirst];
	uint32_t phase = transientPhase_;
	for (int32_t i = 0; i < n && phase < kTransientEnd; i++) {
		const int32_t t = static_cast<int32_t>(table[phase >> 20]) << 24;
		phase += settings_.transientPhaseIncrement;
		out[i] = add_saturate(out[i], multiply_32x32_rshift32(t, transientLevel_)); // q30
	}
	transientPhase_ = phase;
}

namespace {
constexpr auto kNoOffset = [](int32_t) __attribute__((always_inline)) { return 0u; };
} // namespace

void Voice::renderDrum(int32_t* __restrict out, int32_t n) {
	const Settings& s = settings_;
	std::array<int32_t, kTickSamples> mod;
	if (s.mixMode) {
		play(s.modWave, mod_, mod.data(), n, kNoOffset);
		play(s.oscWave, main_, out, n, kNoOffset);
		const int32_t mainLevel = mainLevel_;
		const int32_t modLevel = modLevel_;
		for (int32_t i = 0; i < n; i++) {
			out[i] = multiply_32x32_rshift32(out[i], mainLevel) + multiply_32x32_rshift32(mod[i], modLevel);
		}
	}
	else {
		if (fmDepth_ == 0) {
			// The pitch envelope is over and the FM with it: the modulator only keeps time
			mod_.phase += mod_.phaseIncrement * static_cast<uint32_t>(n);
			play(s.oscWave, main_, out, n, kNoOffset);
		}
		else {
			play(s.modWave, mod_, mod.data(), n, kNoOffset);
			// fmDepth_ is index / 8, and a full-scale mod should move the phase by index cycles: x 2^5 here
			const int32_t depth = fmDepth_;
			play(s.oscWave, main_, out, n, [&](int32_t i) __attribute__((always_inline)) {
				return static_cast<uint32_t>(multiply_32x32_rshift32(mod[i], depth)) << 5;
			});
		}
		for (int32_t i = 0; i < n; i++) {
			out[i] >>= 1; // leaving headroom to add the transient
		}
	}
}

void Voice::renderSnare(int32_t* __restrict out, int32_t n) {
	const Settings& s = settings_;
	play(s.oscWave, main_, out, n, kNoOffset);
	const int32_t mainLevel = mainLevel_;
	// No noise in the mix: skip its osc and filter
	if (modLevel_ == 0) {
		for (int32_t i = 0; i < n; i++) {
			out[i] = multiply_32x32_rshift32(out[i], mainLevel);
		}
		return;
	}
	std::array<int32_t, kTickSamples> noise;
	play(Wave::NOISE, noise_, noise.data(), n, kNoOffset);
	const int32_t noiseLevel = modLevel_;
	auto mix = [&](auto filtered) __attribute__((always_inline)) {
		whole::Svf state = filterState_;
		const whole::SvfCoefs coefs = s.filter;
		for (int32_t i = 0; i < n; i++) {
			// The filter has room to ring to 32 times full scale, and clips at full scale on the way out
			const whole::SvfOut y = whole::svf(state, coefs, noise[i] >> 5);
			const int32_t x = signed_saturate<27>(filtered(y)) << 5;
			out[i] = multiply_32x32_rshift32(out[i], mainLevel) + multiply_32x32_rshift32(x, noiseLevel);
		}
		filterState_ = state;
	};
	switch (s.noiseFilter) {
	case NoiseFilter::OFF:
		for (int32_t i = 0; i < n; i++) {
			out[i] = multiply_32x32_rshift32(out[i], mainLevel) + multiply_32x32_rshift32(noise[i], noiseLevel);
		}
		break;
	case NoiseFilter::LOW_PASS:
		mix([](const whole::SvfOut& y) { return y.lp; });
		break;
	case NoiseFilter::HIGH_PASS:
		mix([](const whole::SvfOut& y) { return y.hp; });
		break;
	default:
		mix([](const whole::SvfOut& y) { return y.bp; });
		break;
	}
}

void Voice::renderMetal(int32_t* __restrict out, int32_t n) {
	const Settings& s = settings_;
	std::array<int32_t, kTickSamples> mod;
	play(s.modWave, mod_, mod.data(), n, kNoOffset);
	const int32_t level = modLevel_;
	const int32_t depth = fmDepth_;
	// mod is q30 and fmDepth_ is index / 8: x 2^6 makes a full-scale mod move the phase by index cycles
	if (mod2Level_ == 0) {
		// The second mod at zero adds nothing: skip its osc
		play(s.oscWave, main_, out, n, [&](int32_t i) __attribute__((always_inline)) {
			const int32_t m = multiply_32x32_rshift32(mod[i], level);
			return static_cast<uint32_t>(multiply_32x32_rshift32(m, depth)) << 6;
		});
	}
	else {
		std::array<int32_t, kTickSamples> mod2;
		play(s.mod2Wave, mod2_, mod2.data(), n, kNoOffset);
		const int32_t level2 = mod2Level_;
		play(s.oscWave, main_, out, n, [&](int32_t i) __attribute__((always_inline)) {
			// The two mods sum and clip like the LXR's saturating int16 add
			const int32_t m =
			    signed_saturate<31>(multiply_32x32_rshift32(mod[i], level) + multiply_32x32_rshift32(mod2[i], level2));
			return static_cast<uint32_t>(multiply_32x32_rshift32(m, depth)) << 6;
		});
	}
	for (int32_t i = 0; i < n; i++) {
		out[i] >>= 1;
	}
}

void Voice::render(const Patch& patch, const DrumControls& controls, int32_t* buffer, int32_t numSamples,
                   uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement) {
	updateSettings(patch, controls);
	if (isBrophet(settings_.engine)) {
		renderBrophet(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isBruno106(settings_.engine)) {
		renderBruno106(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isBroog(settings_.engine)) {
		renderBroog(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isBrash101(settings_.engine)) {
		renderBrash101(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isRings(settings_.engine)) {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = broogReady_ =
		    brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		renderRings(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	// Every drum engine below writes q30 at unity amplitude, 12 dB under a sample row at the same volume (VoiceSample
	// shifts a sample's amplitude up 3 bits; q30 here plus the << 2 at the end comes to 2 bits less than that). Up 2
	// bits, so a drum synth kit hits as hard as a factory sample kit. The amplitude comes in under 2^27, so it stays
	// under 2^29 and every engine's multiply keeps its headroom. The synth engines above are left as they were.
	amplitude <<= 2;
	amplitudeIncrement <<= 2;
	if (isTribe(settings_.engine)) {
		if (!tribeReady_) {
			xia_.tribe.reset();
			tribeReady_ = true;
			ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = broogReady_ = brash101Ready_ =
			    false;
			xiaEngine_ = Engine::DRUM;
		}
		if (pendingTrigger_) {
			pendingTrigger_ = false;
			xia_.tribe.trigger();
		}
		renderTribe(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isUltrakik(settings_.engine)) {
		if (!ultrakikReady_) {
			xia_.ultrakik.reset();
			ultrakikReady_ = true;
			tribeReady_ = false;
			ginReady_ = false;
			cycReady_ = false;
			brophetReady_ = false;
			bruno106Ready_ = broogReady_ = brash101Ready_ = false;
			xiaEngine_ = Engine::DRUM;
		}
		if (pendingTrigger_) {
			pendingTrigger_ = false;
			xia_.ultrakik.trigger();
		}
		renderUltrakik(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isGin(settings_.engine)) {
		if (!ginReady_) {
			xia_.gin.reset();
			ginReady_ = true;
			tribeReady_ = false;
			ultrakikReady_ = false;
			cycReady_ = false;
			brophetReady_ = false;
			bruno106Ready_ = broogReady_ = brash101Ready_ = false;
			xiaEngine_ = Engine::DRUM;
		}
		if (pendingTrigger_) {
			pendingTrigger_ = false;
			xia_.gin.trigger();
		}
		renderGin(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (isCyc(settings_.engine)) {
		if (!cycReady_) {
			xia_.cyc.reset();
			cycReady_ = true;
			tribeReady_ = false;
			ginReady_ = false;
			ultrakikReady_ = false;
			brophetReady_ = false;
			bruno106Ready_ = broogReady_ = brash101Ready_ = false;
			xiaEngine_ = Engine::DRUM;
		}
		if (pendingTrigger_) {
			pendingTrigger_ = false;
			xia_.cyc.trigger();
		}
		renderCyc(settings_.engine, settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude,
		          amplitudeIncrement);
		return;
	}
	if (isXia(settings_.engine)) {
		if (pendingTrigger_) {
			pendingTrigger_ = false;
			startXia(settings_.engine);
		}
		renderXia(settingsFrom_, controls, buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement);
		return;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		startLxr();
		lxrLevel_ = 1.f;
	}
	xiaFinished_ = false;
	lxrQuiet_ = false;

	renderLxr(buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement,
	          controls.value(DrumControls::LXR_DRIVE), controls.value(DrumControls::COMMON_DECAY));
}

void Voice::renderLxr(int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                      int32_t amplitudeIncrement, int32_t driveKnob, int32_t decayKnob) {
	const int32_t knobs = (driveKnob << 8) | decayKnob;
	if (knobs != lxrKnobs_) {
		lxrKnobs_ = knobs;
		lxrGain_ = cyc::driveGainFor(static_cast<float>(driveKnob) / 127.f);
		// Decay: 30 ms to 12 s to fall 60 dB across the knob, 127 holds
		lxrDecayCoef_ =
		    (decayKnob >= 127) ? 1.f : expf(-6.907755f / (0.03f * powf(400.f, decayKnob / 126.f) * kSampleRate));
	}
	const float coef = lxrDecayCoef_;
	const std::array<float, 4> powers{coef, coef * coef, coef * coef * coef, coef * coef * coef * coef};
	const bool driven = driveKnob > 0;
	// The voices run to twice full scale with their transient in, which only the drive takes down: half as much out,
	// at twice the amplitude
	const float scale = driven ? 1.f / (1 << 30) : 0.5f / (1 << 30);
	const int32_t doubled = driven ? 0 : 1;
	constexpr int32_t kMost = 64;
	alignas(16) std::array<int32_t, kMost + 8> scratch;
	while (numSamples > 0) {
		const int32_t n = std::min(numSamples, kMost);
		for (int32_t done = 0; done < n;) {
			if (samplesUntilTick_ <= 0) {
				controlTick(basePhaseIncrement);
				samplesUntilTick_ = kTickSamples;
			}
			const int32_t part = std::min(n - done, samplesUntilTick_);
			samplesUntilTick_ -= part;
			switch (settings_.engine) {
			case Engine::DRUM:
				renderDrum(&scratch[done], part);
				break;
			case Engine::SNARE:
				renderSnare(&scratch[done], part);
				break;
			default:
				renderMetal(&scratch[done], part);
				break;
			}
			done += part;
		}
		addTransient(scratch.data(), n);
		for (int32_t i = n; (i & 7) != 0; i++) {
			scratch[i] = 0; // the output stage runs eight at a time
		}
		(driven ? whole::output<true> : whole::output<false>)(scratch.data(), buffer, n, lxrLevel_ * scale, powers,
		                                                      powers[3], lxrGain_, amplitude << doubled,
		                                                      amplitudeIncrement << doubled);
		amplitude += amplitudeIncrement * n;
		buffer += n;
		numSamples -= n;
		for (int32_t left = n; left > 0; left -= 4) {
			lxrLevel_ *= powers[std::min<int32_t>(left, 4) - 1];
		}
	}
	// Once the decay has died away, so has the voice: 60 dB down, counting the drive's gain. Holding, it's never over.
	const float level = lxrLevel_ * std::max(lxrGain_, 1.f);
	const bool holding = !driven && decayKnob >= 127;
	xiaFinished_ = !holding && level < kEndLevel;
	lxrQuiet_ = !holding && level < kQuietLevel;
}

bool Voice::quiet() const {
	if (xiaFinished_) {
		return true;
	}
	if (pendingTrigger_) {
		return false;
	}
	if (isRings(settings_.engine)) {
		return rings_ != nullptr && ringsReady_ && ringsAge_ >= kRingsMinSamples && rings::level(*rings_) < kQuietLevel;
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
	}
	else {
		xia::reset(xia_.iia);
	}
	xiaBlockPos_ = xia::kBlockSize;
	xiaTrigger_ = true;
	xiaFinished_ = false;
}

void Voice::renderXia(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
                      int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement) {
	auto knob = [&](uint8_t slot) {
		return std::clamp<int32_t>(DrumControls::toKnob(controls.values[slot]), 0, 0x7F00);
	};
	const auto engine = static_cast<Engine>(p[Patch::ENGINE]);
	if (engine != xiaEngine_) {
		// Switched engine while the note was sounding: start the new one fresh
		startXia(engine);
	}

	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		if (xiaBlockPos_ >= xia::kBlockSize) {
			const int32_t pitch = xiaPitch(basePhaseIncrement);
			if (engine == Engine::TIA) {
				const xia::TiaSettings t{
				    .variant = p[Patch::XIA_VARIANT],
				    .freq = {knob(DrumControls::TIA_FREQ1), knob(DrumControls::TIA_FREQ2),
				             knob(DrumControls::TIA_FREQ3)},
				    .blendex = {fullKnob(knob(DrumControls::TIA_BLENDEX1)), fullKnob(knob(DrumControls::TIA_BLENDEX2)),
				                fullKnob(knob(DrumControls::TIA_BLENDEX3))},
				    .lowPass = kLowPassOff,
				    .drive = knob(DrumControls::DRIVE),
				    .decay = knob(DrumControls::ENGINE_DECAY),
				    .pitch = pitch,
				    .punch = p[Patch::XIA_PUNCH],
				    .gate = 0,
				    .release = 0,
				};
				xia::render(xia_.tia, t, xiaTrigger_, false, xiaBlock_.data());
				xiaFinished_ = !xia_.tia.active;
			}
			else {
				const xia::IiaSettings t{
				    .variant = p[Patch::XIA_VARIANT],
				    .weight = knob(DrumControls::IIA_WEIGHT),
				    .alloy = knob(DrumControls::IIA_ALLOY),
				    .lowPass = kLowPassOff,
				    .drive = knob(DrumControls::DRIVE),
				    .shape = knob(DrumControls::IIA_SHAPE),
				    .decay = knob(DrumControls::ENGINE_DECAY),
				    .attack = iiaAttackForStrike(knob(DrumControls::IIA_STRIKE)),
				    .pitch = pitch,
				    .punch = p[Patch::XIA_PUNCH],
				    .gate = 0,
				    .release = 0,
				};
				xia::render(xia_.iia, t, xiaTrigger_, false, xiaBlock_.data());
				xiaFinished_ = !xia_.iia.active;
			}
			xiaTrigger_ = false;
			xiaBlockPos_ = 0;
		}

		const int32_t n = std::min(remaining, xia::kBlockSize - xiaBlockPos_);
		const int32_t* in = &xiaBlock_[xiaBlockPos_];
		for (int32_t i = 0; i < n; i++) {
			amplitude += amplitudeIncrement;
			// Twice the Cycles' own voice level (it halves each voice), which puts DXIA and DIIA level with the LXR and
			// Cyc engines. Saturates rather than wrapping when driven and punched to full scale.
			const int64_t sample = (static_cast<int64_t>(in[i]) * amplitude) >> 30;
			out[i] += static_cast<int32_t>(std::clamp<int64_t>(sample, INT32_MIN, INT32_MAX));
		}
		out += n;
		xiaBlockPos_ += n;
		remaining -= n;
	}
}

// Cyc engines ---------------------------------------------------------------------------------------------------------

void Voice::renderCyc(Engine engine, const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                      int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                      int32_t amplitudeIncrement) {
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

	// Like the XIA engines: the Cycles' level halved, which leaves it q30 like the LXR engines'. Added straight into
	// the buffer at the Deluge's amplitude, in the engine's own output pass.
	xia_.cyc.renderAdd(cycKind(engine), basePhaseIncrement, static_cast<float>(kSampleRate), buffer, numSamples,
	                   amplitude, amplitudeIncrement);
	xiaFinished_ = xia_.cyc.finished();
}

// GIN -----------------------------------------------------------------------------------------------------------------

void Voice::renderGin(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
                      int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude, int32_t amplitudeIncrement) {
	auto knob = [&](int32_t slot) {
		return static_cast<float>(std::clamp<int32_t>(DrumControls::toKnob(controls.values[slot]), 0, 0x7F00)) / 0x7F00;
	};
	/// A knob as -1 to 1 around its centre
	auto bipolar = [&](int32_t slot) {
		const int32_t d = std::clamp<int32_t>(DrumControls::toKnob(controls.values[slot]), 0, 0x7F00) - 0x4000;
		return static_cast<float>(d) / ((d < 0) ? 0x4000 : 0x3F00);
	};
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

	constexpr int32_t kChunk = 64;
	std::array<int32_t, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		xia_.gin.render(s, basePhaseIncrement, chunk.data(), n);
		addAtAmplitude(out, chunk.data(), n, amplitude, amplitudeIncrement);
		out += n;
		remaining -= n;
	}
	xiaFinished_ = xia_.gin.finished();
}

} // namespace deluge::dsp::drum_synth

// ULTRAKIK ------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

ultrakik::Settings ultrakikSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls) {
	auto knob = [&](int32_t slot) {
		return static_cast<float>(std::clamp<int32_t>(DrumControls::toKnob(controls.values[slot]), 0, 0x7F00)) / 0x7F00;
	};
	ultrakik::Settings s;
	s.sweep = knob(DrumControls::UK_SWEEP);
	s.sweepTime = knob(DrumControls::UK_SWEEP_TIME);
	s.fold = knob(DrumControls::UK_FOLD);
	s.grit = knob(DrumControls::UK_GRIT);
	s.drive = knob(DrumControls::UK_DRIVE);
	s.click = knob(DrumControls::UK_CLICK);
	s.clickTone = knob(DrumControls::UK_CLICK_TONE);
	const int32_t bend = std::clamp<int32_t>(DrumControls::toKnob(controls.values[DrumControls::UK_BEND]), 0, 0x7F00);
	s.bend = static_cast<float>(bend - 0x4000) / ((bend < 0x4000) ? 0x4000 : 0x3F00);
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

void Voice::renderUltrakik(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                           int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	const ultrakik::Settings s = ultrakikSettings(p, controls);
	constexpr int32_t kChunk = 64;
	std::array<int32_t, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		xia_.ultrakik.render(s, basePhaseIncrement, static_cast<float>(kSampleRate), chunk.data(), n);
		for (int32_t i = 0; i < n; i++) {
			amplitude += amplitudeIncrement;
			// Halved like the Cyc engines, which leaves it q30 like the LXR engines'
			out[i] += multiply_32x32_rshift32(chunk[i] >> 1, amplitude) << 2;
		}
		out += n;
		remaining -= n;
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

rings::Settings ringsSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls) {
	rings::Settings s;
	s.model = static_cast<rings::Model>(
	    std::min<uint8_t>(p[Patch::RINGS_MODEL], static_cast<uint8_t>(rings::Model::NUM_MODELS) - 1));
	s.structure = ringsKnob(controls, DrumControls::RINGS_STRUCTURE);
	s.brightness = ringsKnob(controls, DrumControls::RINGS_BRIGHTNESS);
	s.damping = ringsKnob(controls, DrumControls::RINGS_DAMPING);
	s.position = ringsKnob(controls, DrumControls::RINGS_POSITION);
	s.bow = ringsKnob(controls, DrumControls::RINGS_BOW);
	s.drive = ringsKnob(controls, DrumControls::RINGS_DRIVE);
	s.strings = (p[Patch::RINGS_POLY] != 0) ? 4 : 2;
	return s;
}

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
		ringsAge_ = 0;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		rings::trigger(*rings_);
		ringsAge_ = 0;
	}
	const rings::Settings s = ringsSettings(p, controls);
	constexpr int32_t kChunk = 64;
	std::array<int32_t, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		rings::render(*rings_, s, basePhaseIncrement, chunk.data(), n);
		for (int32_t i = 0; i < n; i++) {
			amplitude += amplitudeIncrement;
			// Halved like the Cyc engines, which leaves it q30 like the LXR engines'
			out[i] += multiply_32x32_rshift32(chunk[i] >> 1, amplitude) << 2;
		}
		out += n;
		remaining -= n;
	}
	ringsAge_ = std::min(ringsAge_ + numSamples, kRingsMinSamples);
	// Once the resonator has died away (and nothing is bowing it), so has the voice
	xiaFinished_ = ringsAge_ >= kRingsMinSamples && s.bow <= 0.f && rings::level(*rings_) < kEndLevel;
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

void Voice::renderBrophet(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                          int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                          int32_t amplitudeIncrement) {
	if (!brophetReady_) {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = bruno106Ready_ = broogReady_ = brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		xia_.brophet = brophet::Voice{};
		brophetReady_ = true;
		pendingTrigger_ = true;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		// Each note its own drift and phases
		static uint32_t seed = 0x2545F491;
		seed += 0x9E3779B9;
		brophet::trigger(xia_.brophet, ringsKnob(controls, DrumControls::BROPHET_ANALOG), seed);
	}
	// The controls are converted when they move, which most buffers they don't
	brophet::Voice& v = xia_.brophet;
	{
		using S = DrumControls;
		static constexpr std::array<uint8_t, 9> kSlots = {S::BROPHET_PW_A,   S::BROPHET_PW_B,   S::BROPHET_FREQ_B,
		                                                  S::BROPHET_FINE_B, S::BROPHET_PM_ENV, S::BROPHET_PM_OSC_B,
		                                                  S::BROPHET_MIX_A,  S::BROPHET_MIX_B,  S::BROPHET_NOISE};
		const uint32_t switches = p[Patch::BROPHET_WAVE_A] | (p[Patch::BROPHET_WAVE_B] << 4)
		                          | (p[Patch::BROPHET_PM_DEST] << 8) | ((p[Patch::BROPHET_SYNC] != 0) << 12)
		                          | ((p[Patch::BROPHET_LOW_B] != 0) << 13) | ((p[Patch::BROPHET_FIXED_B] != 0) << 14);
		uint32_t moved = switches ^ v.rawSwitches;
		for (size_t i = 0; i < kSlots.size(); i++) {
			moved |= static_cast<uint32_t>(controls.values[kSlots[i]] ^ v.rawControls[i]);
		}
		if (moved != 0 || !v.settled) {
			v.settled = true;
			v.rawSwitches = switches;
			for (size_t i = 0; i < kSlots.size(); i++) {
				v.rawControls[i] = controls.values[kSlots[i]];
			}
			brophet::useSettings(v, brophetSettings(p, controls));
		}
	}
	const float env = (static_cast<float>(polyModEnvelope_) * (1.f / 4294967296.f)) + 0.5f;
	brophet::render(v, basePhaseIncrement, env, buffer, numSamples, amplitude, amplitudeIncrement);
}

} // namespace deluge::dsp::drum_synth

// BRUNO106 ------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

// (used by the old sound only, see cpu_meter::variant)
bruno106::Settings bruno106Settings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls) {
	using S = DrumControls;
	bruno106::Settings s{};
	s.sawOn = p[Patch::BRUNO_SAW] != 0;
	s.pulseOn = p[Patch::BRUNO_PULSE] != 0;
	s.pw = ringsKnob(controls, S::BRUNO_PW);
	s.sub = bruno106::subLevel(ringsKnob(controls, S::BRUNO_SUB));
	s.noise = bruno106::noiseLevel(ringsKnob(controls, S::BRUNO_NOISE));
	return s;
}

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

void Voice::renderBruno106(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                           int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	const bool oldSound = (cpu_meter::variant & cpu_meter::kOldBrunoOsc) != 0;
	if (!bruno106Ready_ || bruno106Old_ != oldSound) {
		bruno106Old_ = oldSound;
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = broogReady_ = brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		if (oldSound) {
			xia_.bruno106 = bruno106::Voice{};
		}
		else {
			xia_.bruno106Dco = bruno106::DcoVoice{};
		}
		bruno106Ready_ = true;
		pendingTrigger_ = true;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		// Each note its own slop and starting phase
		static uint32_t seed = 0x6A09E667;
		seed += 0x9E3779B9;
		if (oldSound) {
			bruno106::trigger(xia_.bruno106, ringsKnob(controls, DrumControls::BRUNO_SLOP), seed);
		}
		else {
			bruno106::triggerDco(xia_.bruno106Dco, ringsKnob(controls, DrumControls::BRUNO_SLOP), seed);
		}
	}
	if (!oldSound) {
		// The knobs are converted when they move, which most buffers they don't
		bruno106::DcoVoice& v = xia_.bruno106Dco;
		bruno106::DcoSettings& s = v.settings;
		const int32_t pw = controls.values[DrumControls::BRUNO_PW], sub = controls.values[DrumControls::BRUNO_SUB],
		              noise = controls.values[DrumControls::BRUNO_NOISE];
		if (((pw ^ v.rawPw) | (sub ^ v.rawSub) | (noise ^ v.rawNoise)) != 0 || !v.started) {
			auto knob = [](int32_t raw) { return std::clamp<int32_t>(DrumControls::toKnob(raw), 0, 0x7F00); };
			v.rawPw = pw;
			v.rawSub = sub;
			v.rawNoise = noise;
			s.pw = knob(pw);
			s.sub = knob(sub);
			s.noise = knob(noise);
		}
		s.sawOn = p[Patch::BRUNO_SAW] != 0;
		s.pulseOn = p[Patch::BRUNO_PULSE] != 0;
		bruno106::renderDco(v, s, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeIncrement);
		return;
	}
	const bruno106::Settings s = bruno106Settings(p, controls);

	constexpr int32_t kChunk = 64;
	std::array<float, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		bruno106::render(xia_.bruno106, s, basePhaseIncrement, chunk.data(), n);
		// A full saw lands as BROPHET's does.
		addFloatChunk(out, chunk.data(), n, amplitude, amplitudeIncrement);
		out += n;
		remaining -= n;
	}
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

void Voice::renderTribe(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
                        int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                        int32_t amplitudeIncrement) {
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
	voice.renderAdd(tribeKind(static_cast<Engine>(p[Patch::ENGINE])), basePhaseIncrement,
	                static_cast<float>(kSampleRate), buffer, numSamples, amplitude, amplitudeIncrement);
	xiaFinished_ = xia_.tribe.finished();
}

} // namespace deluge::dsp::drum_synth

// BROOG ---------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

broog::Settings broogSettings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls) {
	using S = DrumControls;
	broog::Settings s{};
	auto wave = [&](Patch::Param w) {
		return static_cast<broog::Wave>(std::min<uint8_t>(p[w], static_cast<uint8_t>(broog::Wave::NUM) - 1));
	};
	auto range = [&](Patch::Param r) {
		return static_cast<broog::Range>(std::min<uint8_t>(p[r], static_cast<uint8_t>(broog::Range::NUM) - 1));
	};
	s.wave = {wave(Patch::BROOG_WAVE1), wave(Patch::BROOG_WAVE2), wave(Patch::BROOG_WAVE3)};
	s.osc3Keys = p[Patch::BROOG_OSC3_KEYS] != 0;
	const float osc3Freq = ringsKnob(controls, S::BROOG_OSC3_FREQ);
	s.semitones = {broog::rangeSemis(range(Patch::BROOG_RANGE1)),
	               broog::rangeSemis(range(Patch::BROOG_RANGE2))
	                   + broog::osc2Semis(ringsKnob(controls, S::BROOG_OSC2_FREQ)),
	               broog::rangeSemis(range(Patch::BROOG_RANGE3)) + broog::osc3Semis(osc3Freq)};
	s.osc3FreeSemis = broog::rangeSemis(range(Patch::BROOG_RANGE3)) + broog::osc3FreeSemis(osc3Freq);
	s.gain = {broog::channel(ringsKnob(controls, S::BROOG_MIX1), s.wave[0]),
	          broog::channel(ringsKnob(controls, S::BROOG_MIX2), s.wave[1]),
	          broog::channel(ringsKnob(controls, S::BROOG_MIX3), s.wave[2])};
	s.pink = p[Patch::BROOG_PINK] != 0;
	s.noise = broog::noiseChannel(ringsKnob(controls, S::BROOG_NOISE), s.pink);
	// The mixer's rockers: a source switched off is silent whatever its volume (the oscillator still runs, so osc 3
	// keeps modulating)
	const uint8_t off = p[Patch::BROOG_MIX_OFF];
	for (int32_t i = 0; i < 3; i++) {
		if ((off >> i) & 1) {
			s.gain[i] = 0.f;
		}
	}
	if ((off & 8) != 0) {
		s.noise = 0.f;
	}
	s.oscMod = p[Patch::BROOG_OSC_MOD] != 0;
	s.filterMod = p[Patch::BROOG_FILTER_MOD] != 0;
	s.modMix = ringsKnob(controls, S::BROOG_MOD_MIX);
	s.modDepth = broog::wheelDepth(ringsKnob(controls, S::BROOG_MOD_AMOUNT));
	s.sync = p[Patch::BROOG_SYNC] != 0;
	s.fm = ringsKnob(controls, S::BROOG_FM);
	return s;
}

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

void Voice::renderBroog(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls, int32_t* buffer,
                        int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                        int32_t amplitudeIncrement) {
	if (!broogReady_) {
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = brash101Ready_ = false;
		xiaEngine_ = Engine::DRUM;
		xia_.broog = broog::Voice{};
		broogReady_ = true;
		pendingTrigger_ = true;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		// Each note its own slop and starting phases
		static uint32_t seed = 0x3C6EF372;
		seed += 0x9E3779B9;
		broog::trigger(xia_.broog, ringsKnob(controls, DrumControls::BROOG_SLOP), seed);
	}
	const broog::Settings s = broogSettings(p, controls);
	// FILTER MOD for the ladder: this voice's first unison part to render fills it, the ladder takes it (see
	// broog::FilterFm)
	auto& fm = broog::filterFm;
	float* fmOut = nullptr;
	if (s.filterMod && s.modDepth > 0.f && fm.numSamples == 0 && numSamples <= broog::FilterFm::kMaxSamples) {
		fmOut = fm.octaves.data();
	}

	constexpr int32_t kChunk = 64;
	std::array<float, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		broog::render(xia_.broog, s, basePhaseIncrement, chunk.data(), n,
		              (fmOut != nullptr) ? fmOut + (out - buffer) : nullptr);
		// A full sawtooth lands as BRUNO106's does.
		addFloatChunk(out, chunk.data(), n, amplitude, amplitudeIncrement);
		out += n;
		remaining -= n;
	}
	if (fmOut != nullptr) {
		fm.numSamples = numSamples;
	}
}

} // namespace deluge::dsp::drum_synth

// BRASH101 ------------------------------------------------------------------------------------------------------------

namespace deluge::dsp::drum_synth {

brash101::Settings brash101Settings(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls) {
	using S = DrumControls;
	brash101::Settings s{};
	// The SH-101's mixer pots are linear (100k B)
	s.pulse = ringsKnob(controls, S::BRASH_PULSE);
	s.saw = ringsKnob(controls, S::BRASH_SAW);
	s.sub = ringsKnob(controls, S::BRASH_SUB);
	s.noise = ringsKnob(controls, S::BRASH_NOISE);
	s.pw = ringsKnob(controls, S::BRASH_PW);
	s.subMode = static_cast<brash101::SubMode>(
	    std::min<uint8_t>(p[Patch::BRASH_SUB_MODE], static_cast<uint8_t>(brash101::SubMode::NUM) - 1));
	return s;
}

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

void Voice::renderBrash101(const std::array<uint8_t, Patch::NUM_PARAMS>& p, const DrumControls& controls,
                           int32_t* buffer, int32_t numSamples, uint32_t basePhaseIncrement, int32_t amplitude,
                           int32_t amplitudeIncrement) {
	const bool oldSound = (cpu_meter::variant & cpu_meter::kOldBrunoOsc) != 0;
	if (!brash101Ready_ || brash101Old_ != oldSound) {
		brash101Old_ = oldSound;
		tribeReady_ = ultrakikReady_ = ginReady_ = cycReady_ = brophetReady_ = bruno106Ready_ = broogReady_ = false;
		xiaEngine_ = Engine::DRUM;
		if (oldSound) {
			xia_.brash101 = brash101::Voice{};
		}
		else {
			xia_.brash101Vco = brash101::VcoVoice{};
		}
		brash101Ready_ = true;
		pendingTrigger_ = true;
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		// Each note its own slop; the VCO keeps running through a mono voice's notes
		static uint32_t seed = 0xA54FF53A;
		seed += 0x9E3779B9;
		if (oldSound) {
			brash101::trigger(xia_.brash101, ringsKnob(controls, DrumControls::BRASH_SLOP), seed);
		}
		else {
			brash101::triggerVco(xia_.brash101Vco, ringsKnob(controls, DrumControls::BRASH_SLOP), seed);
		}
	}
	if (!oldSound) {
		using S = DrumControls;
		auto knob = [&](int32_t slot) { return std::clamp<int32_t>(S::toKnob(controls.values[slot]), 0, 0x7F00); };
		const brash101::VcoSettings s{knob(S::BRASH_PULSE), knob(S::BRASH_SAW),
		                              knob(S::BRASH_SUB),   knob(S::BRASH_NOISE),
		                              knob(S::BRASH_PW),    static_cast<brash101::SubMode>(p[Patch::BRASH_SUB_MODE])};
		brash101::renderVco(xia_.brash101Vco, s, basePhaseIncrement, buffer, numSamples, amplitude, amplitudeIncrement);
		return;
	}
	const brash101::Settings s = brash101Settings(p, controls);

	constexpr int32_t kChunk = 64;
	std::array<float, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		brash101::render(xia_.brash101, s, basePhaseIncrement, chunk.data(), n);
		// A full sawtooth lands as BRUNO106's does.
		addFloatChunk(out, chunk.data(), n, amplitude, amplitudeIncrement);
		out += n;
		remaining -= n;
	}
}

} // namespace deluge::dsp::drum_synth
