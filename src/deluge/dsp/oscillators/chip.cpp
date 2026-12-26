/*
 * Copyright (c) 2026 thisisbribery
 *
 * This file is part of The Synthstrom Audible Deluge Firmware.
 *
 * The Synthstrom Audible Deluge Firmware is free software: you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program.
 * If not, see <https://www.gnu.org/licenses/>.
 */

#include "dsp/oscillators/chip.h"
#include "definitions.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <array>
#include <bit>
#include <cmath>
#include <iterator>

namespace deluge::dsp {

namespace {

#include "dsp/oscillators/chip_sid_waves.inc"

constexpr float kTwoTo31 = 2147483648.f;
/// SYNC's FEEDBACK final value at the top of the knob (as BRIBERSAW's SHIFT): twice the param's neutral value
constexpr float kSyncFull = 2.f * 5931642.f;
constexpr uint32_t kNoSync = 1u << 28; // Its ratio, off
constexpr int32_t kChunk = 32;
constexpr int32_t kSampleRate = 44100;
/// The level every wave is brought to (its RMS, a full wave being +-1): the stock saw's
constexpr float kTargetRms = 0.57735f;

// ---- The running-sum tables. In step k (of value v) the wave's integral up to phase s is v s + c, a straight line:
// both are in the entry, so it takes one read. All in 32 bits that may wrap, as only the change over a sample matters.

enum Table : uint8_t {
	// 4096 steps
	T_SID_TRI,
	T_SID_SAW,
	T_SID_ST,
	T_SID_PT,
	T_SID_PS,
	T_SID_PST,
	kNumBigTables,
	// 32 steps
	T_NES_TRI = kNumBigTables,
	T_WAVE_0, // Eight in a row
	T_AY_SAW = T_WAVE_0 + 8,
	T_AY_SAW_UP,
	T_AY_TRI,
	kNumTables,
};
constexpr int32_t kNumSmallTables = kNumTables - kNumBigTables;

struct Step {
	uint32_t value; ///< 0 to 4095
	uint32_t from;  ///< c, in steps
};
alignas(8) PLACE_SDRAM_BSS Step bigTables[kNumBigTables][4096];
alignas(8) PLACE_SDRAM_BSS Step smallTables[kNumSmallTables][32];

struct TableInfo {
	const Step* steps;
	uint32_t sum; ///< Of all its steps
	float mean;   ///< The mean value, 0 to 4095
	float gain;   ///< Brings it to kTargetRms
};
TableInfo tables[kNumTables];
bool tablesBuilt = false;

/// AY-3-8910's 16 volume levels (log), after Ayumi (Peter Sovietov, MIT)
constexpr float kAyLevels[16] = {0.0f,          0.00999465934f, 0.0144502937f, 0.0210574502f,
                                 0.0307011521f, 0.0455481804f,  0.0644998856f, 0.107362478f,
                                 0.126588846f,  0.20498970f,    0.292210269f,  0.372838941f,
                                 0.492530709f,  0.635324636f,   0.805584802f,  1.0f};

/// POLY's counters' bits, one period each: 4-bit (15), 5-bit (31), 9-bit (511)
uint16_t poly4Bits;
uint32_t poly5Bits;
uint32_t poly9Bits[16];

PLACE_SDRAM_TEXT void buildTable(Table id, const uint16_t* values, int32_t steps) {
	Step* table = id < kNumBigTables ? bigTables[id] : smallTables[id - kNumBigTables];
	const int32_t repeats = id < kNumBigTables ? 1 : 32 / steps; // A 16-step wave has each of its steps twice
	uint32_t sum = 0;
	double sumSquares = 0;
	for (int32_t k = 0; k < steps * repeats; k++) {
		const uint32_t value = values[k / repeats];
		table[k] = {value, sum - static_cast<uint32_t>(k) * value};
		sum += value;
	}
	const uint32_t total = sum;
	sum /= static_cast<uint32_t>(repeats);
	const float mean = static_cast<float>(sum) / static_cast<float>(steps);
	for (int32_t k = 0; k < steps; k++) {
		const float v = (static_cast<float>(values[k]) - mean) * (2.f / 4095.f);
		sumSquares += v * v;
	}
	const float rms = std::sqrt(static_cast<float>(sumSquares / steps));
	TableInfo& info = tables[id];
	info.steps = table;
	info.sum = total;
	info.mean = mean;
	info.gain = std::clamp(rms > 0.f ? kTargetRms / rms : 1.f, 0.5f, 2.f);
}

PLACE_SDRAM_TEXT uint32_t lfsrBits(uint32_t bits, uint32_t tap, int32_t length) {
	// A Fibonacci shift register of bits bits, fed back from bit 0 and bit tap: its output, one period
	uint32_t r = (1u << bits) - 1u;
	uint32_t out = 0;
	for (int32_t i = 0; i < length; i++) {
		out |= (r & 1u) << i;
		const uint32_t feedback = (r ^ (r >> tap)) & 1u;
		r = (r >> 1) | (feedback << (bits - 1));
	}
	return out;
}

// ---- The macros: a semitone offset per frame, and which frames play the model's noise

struct MacroDef {
	int8_t semitones[12];
	uint8_t length;
	uint8_t loop;   ///< Where it goes after the last step: length means hold the last
	uint16_t noise; ///< Bit per step: that frame plays noise
};
constexpr MacroDef kMacros[Chip::kNumMacros] = {
    {{0}, 1, 0, 0},                                     // OFF
    {{0, 12}, 2, 0, 0},                                 // OCT
    {{0, 7}, 2, 0, 0},                                  // 5TH
    {{0, 7, 12}, 3, 0, 0},                              // POW
    {{0, 4, 7}, 3, 0, 0},                               // MAJ
    {{0, 3, 7}, 3, 0, 0},                               // MIN
    {{0, 5, 7}, 3, 0, 0},                               // SUS
    {{0, 4, 7, 11}, 4, 0, 0},                           // MAJ7
    {{0, 3, 7, 10}, 4, 0, 0},                           // MIN7
    {{0, 3, 6}, 3, 0, 0},                               // DIM
    {{0, 0, -5, -10, -14, -18, -21, -24}, 8, 8, 0b1},   // KICK: a click of noise, then the wave falling two octaves
    {{7, 0}, 2, 1, 0b10},                               // SNAR: a blip of the wave, then noise
    {{24, 19, 15, 12, 9, 7, 5, 3, 2, 1, 0}, 11, 11, 0}, // ZAP: falling into the note
};

// ---- Each model's waves

enum class Kind : uint8_t {
	TABLE, ///< A running-sum table (param: the table)
	PULSE, ///< A pulse (param: 0 continuous, 1 three NES duties)
	GATED, ///< A table gated by the pulse (SID P&x)
	RING,  ///< The SID triangle, ring modulated by the note's osc
	BUZZ,  ///< The AY saw gated by the SYNC osc's square
	NOISE, ///< A shift register (param: Noise)
	POLY,  ///< POKEY (param: Poly)
};
enum Noise : uint8_t { N_SID, N_NES_LONG, N_NES_SHORT, N_GB_SHORT, N_AY };
enum Poly : uint8_t { P_4, P_54, P_5, P_PURE, P_9, P_17, P_517 };

struct WaveDef {
	Kind kind;
	uint8_t param;
	const char* shortName;
	const char* longName;
};

constexpr WaveDef kCombo[] = {
    {Kind::TABLE, T_SID_TRI, "TRI", "Triangle"},
    {Kind::TABLE, T_SID_SAW, "SAW", "Saw"},
    {Kind::TABLE, T_SID_ST, "T&S", "Tri + saw"},
    {Kind::GATED, T_SID_PT, "P&T", "Pulse + tri"},
    {Kind::PULSE, 0, "PULS", "Pulse"},
    {Kind::GATED, T_SID_PS, "P&S", "Pulse + saw"},
    {Kind::GATED, T_SID_PST, "PTS", "Pulse+tri+saw"},
    {Kind::RING, T_SID_TRI, "RING", "Ring"},
    {Kind::NOISE, N_SID, "NOIS", "Noise"},
};
constexpr WaveDef kStep[] = {
    {Kind::TABLE, T_NES_TRI, "TRI", "Triangle"},
    {Kind::NOISE, N_NES_SHORT, "METL", "Metal noise"},
    {Kind::PULSE, 1, "PULS", "Pulse"},
    {Kind::NOISE, N_NES_LONG, "NOIS", "Noise"},
};
constexpr WaveDef kWave[] = {
    {Kind::TABLE, T_WAVE_0 + 0, "BITE", "Bite"},      {Kind::TABLE, T_WAVE_0 + 1, "VOX", "Vox"},
    {Kind::TABLE, T_WAVE_0 + 2, "BELL", "Bell"},      {Kind::TABLE, T_WAVE_0 + 3, "HOLW", "Hollow"},
    {Kind::TABLE, T_WAVE_0 + 4, "ORGN", "Organ"},     {Kind::TABLE, T_WAVE_0 + 5, "SINE", "Sine"},
    {Kind::TABLE, T_WAVE_0 + 6, "HALF", "Half sine"}, {Kind::TABLE, T_WAVE_0 + 7, "SAW", "Saw"},
    {Kind::NOISE, N_GB_SHORT, "METL", "Metal noise"}, {Kind::NOISE, N_NES_LONG, "NOIS", "Noise"},
};
constexpr WaveDef kPoly[] = {
    {Kind::POLY, P_4, "PL4", "Poly 4"},       {Kind::POLY, P_54, "PL54", "Poly 5+4"},
    {Kind::POLY, P_5, "PL5", "Poly 5"},       {Kind::POLY, P_PURE, "PURE", "Pure"},
    {Kind::POLY, P_9, "PL9", "Poly 9"},       {Kind::POLY, P_17, "NOIS", "Noise"},
    {Kind::POLY, P_517, "P517", "Poly 5+17"},
};
constexpr WaveDef kBuzz[] = {
    {Kind::TABLE, T_AY_TRI, "TRI", "Buzz tri"},     {Kind::TABLE, T_AY_SAW_UP, "SAWU", "Buzz saw up"},
    {Kind::TABLE, T_AY_SAW, "SAW", "Buzz saw"},     {Kind::PULSE, 0, "SQR", "Square"},
    {Kind::BUZZ, T_AY_SAW, "SQSW", "Square + saw"}, {Kind::NOISE, N_AY, "NOIS", "Noise"},
};
struct ModelDef {
	const WaveDef* waves;
	uint8_t count;
	uint8_t noise; ///< The wave the drum macros' noise frames play
};
constexpr ModelDef kModels[Chip::kNumModels] = {
    {kCombo, std::size(kCombo), 8}, {kStep, std::size(kStep), 3}, {kWave, std::size(kWave), 9},
    {kPoly, std::size(kPoly), 5},   {kBuzz, std::size(kBuzz), 5},
};
static_assert(std::size(kWave) <= Chip::kMaxWaves && std::size(kCombo) <= Chip::kMaxWaves);

/// A noise's clocks per cycle of the osc (so it has pitch), and its level's gain
struct NoiseDef {
	uint32_t clocks;
	float gain;
};
constexpr NoiseDef kNoises[] = {
    {16, 1.2f},  // SID: clocked by accumulator bit 19, 16 times a cycle
    {32, 0.6f},  // NES long
    {93, 0.6f},  // NES short: one 93-step loop a cycle, so it plays the note
    {127, 0.6f}, // Game Boy 7-bit: one 127-step loop a cycle
    {32, 0.6f},  // AY
};

// ---- Helpers

/// 2^p (cubic fit, within 0.02%)
float pow2(float p) {
	p = std::clamp(p, -126.f, 126.f);
	int32_t whole = static_cast<int32_t>(p);
	whole -= (p < static_cast<float>(whole)) ? 1 : 0;
	const float f = p - static_cast<float>(whole);
	const float scale = std::bit_cast<float>(static_cast<uint32_t>(whole + 127) << 23);
	return scale * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + 0.9998124567f);
}

inline int32_t toInt(float x) {
	return static_cast<int32_t>(std::clamp(x, -2147483520.f, 2147483520.f));
}

[[gnu::always_inline]] inline uint32_t mulHighU(uint32_t a, uint32_t b) {
	return static_cast<uint32_t>((static_cast<uint64_t>(a) * b) >> 32);
}

/// SPEED's frames, in samples
std::array<uint16_t, Chip::kMaxSpeed + 1> frameLengths;

/// The pulse's switch point: high from P to the end of the cycle
uint32_t pulseStart(uint32_t pulseWidth, bool nesDuties) {
	const auto width = static_cast<int32_t>(pulseWidth);
	const uint32_t d = std::min<uint32_t>(width < 0 ? 0u - pulseWidth : pulseWidth, 0x7FFFFFFFu); // 1 = 2^31
	if (nesDuties) {
		return d < 715827883u ? 0x80000000u : d < 1431655766u ? 0xC0000000u : 0xE0000000u; // 50, 25, 12.5%
	}
	return 0x80000000u + d - (d >> 5); // 50% to 1.6%
}

} // namespace

// ---- Tables

/// Built once, at boot: in SDRAM, out of the way
PLACE_SDRAM_TEXT void Chip::initTables() {
	if (tablesBuilt) {
		return;
	}
	PLACE_SDRAM_BSS static uint16_t values[4096];

	// SID triangle and saw (reSID's): the accumulator's top 12 bits
	for (uint32_t k = 0; k < 4096; k++) {
		const uint32_t accumulator = k << 12;
		const uint32_t msb = accumulator & 0x800000u;
		values[k] = static_cast<uint16_t>(((accumulator ^ (msb ? 0xFFFFFFu : 0u)) >> 11) & 0xFFEu);
	}
	buildTable(T_SID_TRI, values, 4096);
	for (uint32_t k = 0; k < 4096; k++) {
		values[k] = static_cast<uint16_t>(k);
	}
	buildTable(T_SID_SAW, values, 4096);
	const uint8_t* combined[4] = {kSid8580_ST, kSid8580_P_T, kSid8580_PS, kSid8580_PST};
	for (int32_t c = 0; c < 4; c++) {
		for (int32_t k = 0; k < 4096; k++) {
			values[k] = static_cast<uint16_t>(combined[c][k] << 4);
		}
		buildTable(static_cast<Table>(T_SID_ST + c), values, 4096);
	}

	// NES triangle: 15 down to 0, 0 up to 15
	for (int32_t k = 0; k < 32; k++) {
		values[k] = static_cast<uint16_t>((k < 16 ? 15 - k : k - 16) * 273);
	}
	buildTable(T_NES_TRI, values, 32);

	// WAVE's eight 4-bit waves: harmonic recipes, quantised to 16 levels
	constexpr float kHarmonics[8][8] = {
	    {0.f},                                                    // BITE (made below)
	    {1.f, 0.5f, 0.9f, 0.8f, 0.3f, 0.2f, 0.1f, 0.05f},         // VOX: a formant around the 3rd and 4th
	    {1.f, 0.f, 0.f, 0.f, 0.7f, 0.f, 0.f, 0.f},                // BELL: the 5th harmonic ringing
	    {1.f, 0.f, 0.333f, 0.f, 0.2f, 0.f, 0.143f, 0.f},          // HOLW: odd harmonics
	    {1.f, 0.5f, 0.f, 0.25f, 0.f, 0.f, 0.f, 0.125f},           // ORGN: 8', 4', 2', 1'
	    {1.f},                                                    // SINE
	    {0.f},                                                    // HALF (made below)
	    {1.f, 0.5f, 0.333f, 0.25f, 0.2f, 0.167f, 0.143f, 0.125f}, // SAW
	};
	for (int32_t w = 0; w < 8; w++) {
		float shape[32];
		float low = 1e9f;
		float high = -1e9f;
		for (int32_t k = 0; k < 32; k++) {
			const float x = (static_cast<float>(k) + 0.5f) * (2.f * 3.14159265f / 32.f);
			float v = 0.f;
			if (w == 0) {
				v = static_cast<float>(((k * 5) ^ (k >> 1)) & 15); // BITE: a glitchy bit pattern
			}
			else if (w == 6) {
				v = std::max(0.f, std::sin(x));
			}
			else {
				for (int32_t h = 0; h < 8; h++) {
					v += kHarmonics[w][h] * std::sin(x * static_cast<float>(h + 1));
				}
			}
			shape[k] = v;
			low = std::min(low, v);
			high = std::max(high, v);
		}
		for (int32_t k = 0; k < 32; k++) {
			const int32_t level = static_cast<int32_t>(std::lround((shape[k] - low) / (high - low) * 15.f));
			values[k] = static_cast<uint16_t>(std::clamp<int32_t>(level, 0, 15) * 273);
		}
		buildTable(static_cast<Table>(T_WAVE_0 + w), values, 32);
	}

	// AY envelope at audio rate: 16 log-volume steps down (saw), up, and down then up (triangle)
	for (int32_t k = 0; k < 16; k++) {
		values[k] = static_cast<uint16_t>(std::lround(kAyLevels[15 - k] * 4095.f));
	}
	buildTable(T_AY_SAW, values, 16);
	for (int32_t k = 0; k < 16; k++) {
		values[k] = static_cast<uint16_t>(std::lround(kAyLevels[k] * 4095.f));
	}
	buildTable(T_AY_SAW_UP, values, 16);
	for (int32_t k = 0; k < 32; k++) {
		values[k] = static_cast<uint16_t>(std::lround(kAyLevels[k < 16 ? 15 - k : k - 16] * 4095.f));
	}
	buildTable(T_AY_TRI, values, 32);

	for (int32_t speed = 0; speed <= kMaxSpeed; speed++) {
		frameLengths[speed] = static_cast<uint16_t>(static_cast<float>(kSampleRate) / speedHz(speed));
	}

	// POLY's counters: x^4+x^3+1, x^5+x^3+1, x^9+x^5+1
	poly4Bits = static_cast<uint16_t>(lfsrBits(4, 1, 15));
	poly5Bits = lfsrBits(5, 2, 31);
	{
		uint32_t r = 0x1FF;
		for (int32_t i = 0; i < 511; i++) {
			if (r & 1u) {
				poly9Bits[i >> 5] |= 1u << (i & 31);
			}
			const uint32_t feedback = (r ^ (r >> 4)) & 1u;
			r = (r >> 1) | (feedback << 8);
		}
	}

	tablesBuilt = true;
}

namespace {
/// Built at boot, before any note
struct TableBuilder {
	TableBuilder() { Chip::initTables(); }
} tableBuilder;
} // namespace

// ---- Names and controls

int32_t Chip::numWaves(Model model) {
	return kModels[std::min<int32_t>(static_cast<int32_t>(model), kNumModels - 1)].count;
}

int32_t Chip::waveFor(Model model, int32_t waveIndex) {
	const int32_t count = numWaves(model);
	const float x = std::clamp((static_cast<float>(waveIndex) + 1073741824.f) * (1.f / kTwoTo31), 0.f, 1.f);
	return std::min(static_cast<int32_t>(x * static_cast<float>(count)), count - 1);
}

PLACE_SDRAM_TEXT const char* Chip::waveName(Model model, int32_t wave, bool oled) {
	const ModelDef& m = kModels[std::min<int32_t>(static_cast<int32_t>(model), kNumModels - 1)];
	const WaveDef& w = m.waves[std::clamp<int32_t>(wave, 0, m.count - 1)];
	return oled ? w.longName : w.shortName;
}

int32_t Chip::stepLevel(int32_t level) {
	if (level <= 1) {
		return 0;
	}
	const float a = static_cast<float>(level);
	const float log2a = static_cast<float>(std::bit_cast<int32_t>(a) - 0x3f800000) * (1.f / 8388608.f);
	return toInt(pow2(std::round(log2a * 4.f) * 0.25f));
}

float Chip::syncRatio(int32_t sync) {
	const float s = std::clamp(static_cast<float>(sync) * (1.f / kSyncFull), 0.f, 1.f);
	return pow2(3.f * s); // Three octaves, even in pitch across the knob
}

// ---- Render

void Chip::start(uint32_t retriggerPhase) {
	static uint32_t randomState = 0x9E3779B9u;
	if (retriggerPhase == 0xFFFFFFFF) {
		uint32_t x = randomState;
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		randomState = x;
		phase_ = x;
	}
	else {
		phase_ = retriggerPhase;
	}
	lfsr_ = 0x7FFFF8u;
	poly17_ = 0x1FFFFu;
	clockFrac_ = 0;
	plan_.mode = 0;
	noiseValue_ = 2048;
	frameLeft_ = 0;
	pos4_ = 0;
	pos5_ = 0;
	pos9_ = 0;
	step_ = 0;
	pokeyOut_ = 0;
}

namespace {

// Each of these writes n samples of a wave, a full one being +-2^29 here

/// What one chunk plays
struct Part {
	uint32_t* phase;
	uint32_t increment;  ///< The note's (after the macro)
	uint32_t synced;     ///< The SYNC osc's
	uint32_t ratio16;    ///< The SYNC osc's ratio, 16.16 (65536: off)
	uint32_t pulseStart; ///< High from here to the end of the cycle
	uint32_t reciprocal; ///< See Chip::Plan
	uint32_t scale;
	int32_t middle;
};
constexpr uint32_t kUnsynced = 65536;
constexpr float k2p29 = 536870912.f;

inline uint32_t syncedPhase(uint32_t m, uint32_t ratio16) {
	return ratio16 == kUnsynced ? m : static_cast<uint32_t>((static_cast<uint64_t>(m) * ratio16) >> 16);
}

uint32_t reciprocalOf(uint32_t x) {
	return static_cast<uint32_t>(4611686018427387904.f / static_cast<float>(x << std::countl_zero(x)));
}
/// How much of a sample a stretch of phase is
struct Fraction {
	uint32_t shift;
	uint32_t reciprocal;
	Fraction(uint32_t increment, uint32_t reciprocal)
	    : shift(static_cast<uint32_t>(std::countl_zero(increment))), reciprocal(reciprocal) {}
	/// The whole sample being 2^30
	[[gnu::always_inline]] uint32_t of(uint32_t phase) const { return mulHighU(phase << shift, reciprocal); }
};

/// The saw: a line, but for the sample its step falls in
void renderSaw(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment;
	const uint32_t half = increment >> 1;
	const Fraction fraction(increment, v.reciprocal);
	do {
		const uint32_t next = m + increment;
		int32_t out = static_cast<int32_t>(next - half - 0x80000000u) >> 2;
		if (next < m) [[unlikely]] {
			out = (static_cast<int32_t>(next - half) >> 2) + (1 << 29) - static_cast<int32_t>(fraction.of(next));
		}
		*y++ = out;
		m = next;
	} while (--n != 0);
	*v.phase = m;
}

/// The same, synced: lines too, but for the sample in which the note's osc starts the synced one over
void renderSyncedSaw(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment, synced = v.synced;
	const uint32_t half = synced >> 1;
	const Fraction fraction(synced, v.reciprocal);
	uint32_t s = syncedPhase(m, v.ratio16);
	do {
		const uint32_t next = m + increment;
		if (next < m) [[unlikely]] {
			// The saw's integral is (f^2 - f) / 2, f its phase, and nothing over a whole cycle
			auto integral = [](uint32_t phase) {
				const float f = static_cast<float>(phase) * (1.f / 4294967296.f);
				return f * f - f;
			};
			s = static_cast<uint32_t>((static_cast<uint64_t>(next) * v.ratio16) >> 16);
			const float change = integral(v.ratio16 << 16)
			                     - integral(static_cast<uint32_t>((static_cast<uint64_t>(m) * v.ratio16) >> 16))
			                     + integral(s);
			*y++ = static_cast<int32_t>(change * 2305843009213693952.f / static_cast<float>(synced));
		}
		else {
			s += synced;
			int32_t out = static_cast<int32_t>(s - half - 0x80000000u) >> 2;
			if (s < synced) [[unlikely]] {
				out = (static_cast<int32_t>(s - half) >> 2) + (1 << 29) - static_cast<int32_t>(fraction.of(s));
			}
			*y++ = out;
		}
		m = next;
	} while (--n != 0);
	*v.phase = m;
}

/// The triangle: two lines, but for the samples its corners fall in
void renderTriangle(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase - (v.increment >> 1);
	const uint32_t increment = v.increment;
	const Fraction fraction(increment, v.reciprocal);
	do {
		m += increment; // The middle of this sample
		const uint32_t folded = m ^ static_cast<uint32_t>(static_cast<int32_t>(m) >> 31);
		int32_t out = static_cast<int32_t>(folded >> 1) - (1 << 29);
		if ((m << 1) + increment < increment << 1) [[unlikely]] {
			// 0 and half way are corners: how much of the sample is past it, squared, rounds it off
			const int32_t past =
			    static_cast<int32_t>(increment - static_cast<uint32_t>(std::abs(static_cast<int32_t>(m << 1))));
			const int32_t round =
			    multiply_32x32_rshift32(past, static_cast<int32_t>(fraction.of(static_cast<uint32_t>(past)))) >> 1;
			out += (m + 0x40000000u) < 0x80000000u ? round : -round;
		}
		*y++ = out;
	} while (--n != 0);
	*v.phase = m + (increment >> 1);
}

/// The pulse: one of two levels, but for the samples its edges fall in
void renderPulse(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment;
	const uint32_t p = v.pulseStart;
	const int32_t low = -static_cast<int32_t>((0u - p) >> 2); // Its mean taken off
	const int32_t high = low + (1 << 30);
	const Fraction fraction(increment, v.reciprocal);
	do {
		const uint32_t next = m + increment;
		if (m >= p && next >= m) {
			*y++ = high;
		}
		else if (next >= m && next <= p) {
			*y++ = low;
		}
		else [[unlikely]] {
			const uint32_t from = std::max(m, p), to = std::max(next, p);
			*y++ = low + static_cast<int32_t>(fraction.of(next < m ? to - p - from : to - from));
		}
		m = next;
	} while (--n != 0);
	*v.phase = m;
}

// The table waves' phases come down until a sample's change (up to 4095 of them) fits 32 bits, or if they move very
// slowly the change goes up
inline uint32_t phaseDown(uint32_t synced) {
	return static_cast<uint32_t>(std::max(0, 12 - std::countl_zero(synced)));
}
inline uint32_t changeUp(uint32_t synced) {
	return static_cast<uint32_t>(std::max(0, std::countl_zero(synced) - 12));
}

/// A table wave (optionally gated by the pulse, or just the pulse), box filtered: the change in its running integral
/// over each sample. With SYNC, the integral follows the synced osc, which starts again from 0 each time the note's osc
/// does
template <bool kConstant, bool kGated, int32_t kShift>
void renderIntegral(int32_t* y, int32_t n, const Part& v, const TableInfo* t) {
	const uint32_t down = kConstant ? 0u : phaseDown(v.synced);
	const uint32_t up = kConstant ? static_cast<uint32_t>(std::countl_zero(v.synced)) : changeUp(v.synced);
	const uint32_t shiftFrom = static_cast<uint32_t>(kShift) - down;
	const Step* const steps = kConstant ? nullptr : t->steps;
	auto integral = [&](uint32_t s) __attribute__((always_inline)) -> uint32_t {
		if constexpr (kConstant) {
			return s;
		}
		const Step& step = steps[s >> kShift];
		return step.value * (s >> down) + (step.from << shiftFrom);
	};
	const uint32_t p = kGated ? v.pulseStart : 0u;
	const uint32_t atP = kGated ? integral(p) : 0u;
	const uint32_t cycle = (kConstant ? 0u : t->sum << shiftFrom) - atP; // Over one cycle of the synced osc
	auto gated = [&](uint32_t s) __attribute__((always_inline)) -> uint32_t {
		if constexpr (kConstant) {
			return std::max(s, p);
		}
		const uint32_t g = integral(s);
		return (kGated && s < p) ? atP : g;
	};
	const uint32_t scale = v.scale;
	const int32_t middle = v.middle;

	uint32_t m = *v.phase;
	const uint32_t increment = v.increment;
	uint32_t s = syncedPhase(m, v.ratio16);
	uint32_t last = gated(s);
	auto put = [&](uint32_t change) __attribute__((always_inline)) {
		*y++ = static_cast<int32_t>(mulHighU(change << up, scale) << 1) - middle;
	};
	if (v.ratio16 == kUnsynced) {
		do {
			const uint32_t next = s + increment;
			if (next < s) {
				last -= cycle;
			}
			s = next;
			const uint32_t now = gated(s);
			put(now - last);
			last = now;
		} while (--n != 0);
		*v.phase = s;
		return;
	}
	const uint32_t synced = v.synced;
	do {
		const uint32_t next = m + increment;
		if (next < m) [[unlikely]] {
			// Out to where the synced osc is when the note's osc starts its cycle, then from 0 to where it is now
			const uint64_t end = static_cast<uint64_t>(v.ratio16) << 16;
			const uint64_t from = (static_cast<uint64_t>(m) * v.ratio16) >> 16;
			const uint64_t to = (static_cast<uint64_t>(next) * v.ratio16) >> 16;
			uint32_t change = gated(static_cast<uint32_t>(end)) - gated(static_cast<uint32_t>(from));
			change += cycle * static_cast<uint32_t>((end >> 32) - (from >> 32));
			s = static_cast<uint32_t>(to);
			last = gated(s);
			change += last - atP + cycle * static_cast<uint32_t>(to >> 32);
			put(change);
		}
		else {
			const uint32_t moved = s + synced;
			if (moved < s) {
				last -= cycle;
			}
			s = moved;
			const uint32_t now = gated(s);
			put(now - last);
			last = now;
		}
		m = next;
	} while (--n != 0);
	*v.phase = m;
}

/// RING: the triangle, its top bit flipped where the note's osc is in its first half, as the SID does. Four points a
/// sample, averaged
void renderRing(int32_t* y, int32_t n, const Part& v) {
	const uint32_t increment = v.increment, quarter = increment >> 2, first = *v.phase + (increment >> 3);
	uint32x4_t point = {first, first + quarter, first + 2 * quarter, first + 3 * quarter};
	const uint32x4_t step = vdupq_n_u32(increment);
	*v.phase += increment * static_cast<uint32_t>(n);
	/// Half the four points, averaged two and two, s being where the synced osc is: the triangle, |s|, is a quarter
	/// cycle from its middle at 2^30, and the other way up in the note's first half
	const int32x4_t middle = vdupq_n_s32(1 << 30);
	auto halves = [&](uint32x4_t at, uint32x4_t s) __attribute__((always_inline)) -> int32x2_t {
		const int32x4_t flip = vshrq_n_s32(vreinterpretq_s32_u32(at), 31);
		const int32x4_t half = veorq_s32(vhsubq_s32(middle, vqabsq_s32(vreinterpretq_s32_u32(s))), flip);
		return vhadd_s32(vget_low_s32(half), vget_high_s32(half));
	};
	const bool isSynced = v.ratio16 != kUnsynced;
	uint32x4_t s = point;
	if (isSynced) {
		const uint32x2_t ratio = vdup_n_u32(v.ratio16);
		s = vcombine_u32(vshrn_n_u64(vmull_u32(vget_low_u32(point), ratio), 16),
		                 vshrn_n_u64(vmull_u32(vget_high_u32(point), ratio), 16));
	}
	const uint32x4_t synced = vdupq_n_u32(v.synced);
	// The same, in the sample where the note's osc starts it over
	const uint32x4_t restarted = vdupq_n_u32(v.synced - (isSynced ? v.ratio16 << 16 : 0u));
	/// To the next sample's points
	auto move = [&]() __attribute__((always_inline)) {
		point = vaddq_u32(point, step);
		s = vaddq_u32(s, vbslq_u32(vcltq_u32(point, step), restarted, synced));
	};
	for (; n > 1; n -= 2) { // Two at a time, as each has a lot to wait for
		const int32x2_t first = halves(point, s);
		move();
		const int32x2_t second = halves(point, s);
		move();
		vst1_s32(y, vshr_n_s32(vpadd_s32(first, second), 1));
		y += 2;
	}
	if (n != 0) {
		const int32x2_t last = halves(point, s);
		vst1_lane_s32(y, vshr_n_s32(vpadd_s32(last, last), 1), 0);
	}
}

/// BUZZ's SQSW: the envelope's saw where the SYNC osc's square is high. Four points a sample, averaged
void renderBuzz(int32_t* y, int32_t n, const Part& v, const TableInfo& t) {
	const uint32_t increment = v.increment, quarter = increment >> 2, p = v.pulseStart, ratio16 = v.ratio16;
	uint32_t point = *v.phase + (increment >> 3);
	*v.phase += increment * static_cast<uint32_t>(n);
	// The gate leaves about a quarter of the saw's power
	const float gain = t.gain * 2.5f;
	const int32_t scale = static_cast<int32_t>(gain * (2.f / 4095.f) * 0.25f * k2p29);
	const int32_t middle = static_cast<int32_t>(gain * (t.mean * 0.5f) * (2.f / 4095.f) * k2p29);
	const Step* const steps = t.steps;
	do {
		int32_t sum = 0;
#pragma GCC unroll 4
		for (int32_t j = 0; j < 4; j++) {
			if (syncedPhase(point, ratio16) >= p) {
				sum += static_cast<int32_t>(steps[point >> 27].value);
			}
			point += quarter;
		}
		*y++ = sum * scale - middle;
	} while (--n != 0);
}

/// Adds y at half the amplitude, which moves by amplitudeIncrement each sample
void addAtLevel(int32_t* out, const int32_t* y, int32_t n, int32_t amplitude, int32_t amplitudeIncrement) {
	const int32x4_t k1234 = {1, 2, 3, 4};
	int32x4_t amp = vmlaq_n_s32(vdupq_n_s32(amplitude), k1234, amplitudeIncrement);
	const int32x4_t step = vdupq_n_s32(static_cast<int32_t>(static_cast<uint32_t>(amplitudeIncrement) << 2));
	while (n >= 4) {
		const int32x4_t x = vqdmulhq_s32(vld1q_s32(y), amp);
		amp = vaddq_s32(amp, step);
		vst1q_s32(out, vqaddq_s32(vld1q_s32(out), vqaddq_s32(x, x)));
		out += 4;
		y += 4;
		n -= 4;
	}
	int32x2_t left = vget_low_s32(amp);
	for (int32_t i = 0; i < n; i++) {
		const int32x2_t x = vqdmulh_s32(vld1_dup_s32(y + i), left);
		vst1_lane_s32(out + i, vqadd_s32(vld1_dup_s32(out + i), vqadd_s32(x, x)), 0);
		left = vadd_s32(left, vdup_n_s32(amplitudeIncrement));
	}
}

} // namespace

float Chip::speedHz(int32_t speed) {
	return 6.25f * exp2f(static_cast<float>(std::clamp<int32_t>(speed, 0, kMaxSpeed)) * (6.f / kMaxSpeed));
}

/// One clock of a noise register, and whether its output is high (SID: its 12 bits)
template <Noise kKind>
[[gnu::always_inline]] inline uint32_t clockNoise(uint32_t& reg) {
	if constexpr (kKind == N_SID) {
		reg = ((reg << 1) | (((reg >> 22) ^ (reg >> 17)) & 1u)) & 0x7FFFFFu;
		return (((reg >> 22) & 1u) << 11) | (((reg >> 20) & 1u) << 10) | (((reg >> 16) & 1u) << 9)
		       | (((reg >> 13) & 1u) << 8) | (((reg >> 11) & 1u) << 7) | (((reg >> 7) & 1u) << 6)
		       | (((reg >> 4) & 1u) << 5) | (((reg >> 2) & 1u) << 4);
	}
	else if constexpr (kKind == N_NES_SHORT) {
		reg = (reg >> 1) | (((reg ^ (reg >> 6)) & 1u) << 14);
		return ~reg & 1u;
	}
	else if constexpr (kKind == N_GB_SHORT) {
		const uint32_t feedback = (reg ^ (reg >> 1)) & 1u;
		reg = (((reg >> 1) | (feedback << 14)) & ~0x40u) | (feedback << 6);
		const uint32_t high = ~reg & 1u;
		if (reg == 0) [[unlikely]] {
			reg = 1; // A register stuck at zero stays silent: start it again
		}
		return high;
	}
	else if constexpr (kKind == N_AY) {
		reg = (reg >> 1) | (((reg ^ (reg >> 3)) & 1u) << 16);
		return reg & 1u;
	}
	else { // N_NES_LONG
		reg = (reg >> 1) | (((reg ^ (reg >> 1)) & 1u) << 14);
		return ~reg & 1u;
	}
}

/// The same for POLY's counters
inline uint32_t Chip::clockPoly(uint32_t kind) {
	const uint32_t d4 = plan_.d4, d5 = plan_.d5, d9 = plan_.d9;
	pos4_ = static_cast<uint16_t>(pos4_ + d4 >= 15u ? pos4_ + d4 - 15u : pos4_ + d4);
	pos5_ = static_cast<uint16_t>(pos5_ + d5 >= 31u ? pos5_ + d5 - 31u : pos5_ + d5);
	pos9_ = static_cast<uint16_t>(pos9_ + d9 >= 511u ? pos9_ + d9 - 511u : pos9_ + d9);
	const uint32_t p17 = poly17_;
	poly17_ = (p17 >> 1) | (((p17 ^ (p17 >> 3)) & 1u) << 16);
	const uint32_t b4 = (poly4Bits >> pos4_) & 1u;
	const uint32_t b5 = (poly5Bits >> pos5_) & 1u;
	const uint32_t b9 = (poly9Bits[pos9_ >> 5] >> (pos9_ & 31u)) & 1u;
	const uint32_t b17 = poly17_ & 1u;
	uint32_t o = pokeyOut_;
	switch (static_cast<Poly>(kind)) {
	case P_PURE:
		o ^= 1u;
		break;
	case P_5:
		o ^= b5;
		break;
	case P_4:
		o = b4;
		break;
	case P_54:
		o = b5 ? b4 : o;
		break;
	case P_9:
		o = b9;
		break;
	case P_17:
		o = b17;
		break;
	default: // P_517
		o = b5 ? b17 : o;
		break;
	}
	pokeyOut_ = static_cast<uint8_t>(o);
	return o ? 4095u : 0u;
}

/// Noise and POLY: a value held from one clock to the next, box filtered on the samples clocks fall in
void Chip::renderNoise(int32_t* y, int32_t n) {
	const WaveDef& wave = *static_cast<const WaveDef*>(plan_.wave);
	const bool poly = wave.kind == Kind::POLY;
	const uint32_t kind = wave.param;
	phase_ += plan_.synced * static_cast<uint32_t>(n);
	const float gain = poly ? 0.7f : kNoises[kind].gain;
	const int32_t scale = static_cast<int32_t>(gain * (2.f / 4095.f) * k2p29);
	const int32_t low = -static_cast<int32_t>(gain * k2p29);
	const int32_t high = 4095 * scale + low;
	int32_t value = static_cast<int32_t>(noiseValue_) * scale + low;
	constexpr uint32_t kClock = 1u << 28;
	const uint32_t clocks = plan_.clocks;
	const Fraction fraction(clocks, plan_.reciprocal);
	// clock(): the next value
	auto run = [&](auto&& clock) __attribute__((always_inline)) {
		if (clocks > 4 * kClock) {
			// Faster than this, one new value a sample sounds the same and keeps the cost bounded
			do {
				value = clock();
				*y++ = value;
			} while (--n != 0);
			return;
		}
		uint32_t position = clockFrac_;
		do {
			position += clocks;
			int32_t out = value;
			while (position >= kClock) {
				position -= kClock;
				const int32_t next = clock();
				// What's left of the sample has the new value
				out += multiply_32x32_rshift32(next - value, static_cast<int32_t>(fraction.of(position))) << 2;
				value = next;
			}
			*y++ = out;
		} while (--n != 0);
		clockFrac_ = position;
	};
	auto settle = [&] {
		// (it's neither until the first clock)
		noiseValue_ = (value == high) ? 4095 : (value == low) ? 0 : noiseValue_;
	};
	if (poly) {
		run([&] { return (clockPoly(kind) != 0) ? high : low; });
		settle();
		return;
	}
	// The register stays in a register, and each kind has its own loop: at high notes this clocks four times a sample
	const uint32_t bits = (kind == N_SID) ? 0x7FFFFFu : (kind == N_AY) ? 0x1FFFFu : 0x7FFFu;
	uint32_t reg = lfsr_ & bits;
	if (reg == 0) [[unlikely]] {
		reg = 1; // Stuck at zero it would stay silent
	}
	if (kind == N_SID) {
		uint32_t bits12 = noiseValue_;
		run([&] {
			bits12 = clockNoise<N_SID>(reg);
			return static_cast<int32_t>(bits12) * scale + low;
		});
		noiseValue_ = static_cast<uint16_t>(bits12);
	}
	else {
		auto binary = [&]<Noise kKind>() __attribute__((always_inline)) {
			run([&] { return (clockNoise<kKind>(reg) != 0) ? high : low; });
		};
		switch (static_cast<Noise>(kind)) {
		case N_NES_SHORT:
			binary.template operator()<N_NES_SHORT>();
			break;
		case N_GB_SHORT:
			binary.template operator()<N_GB_SHORT>();
			break;
		case N_AY:
			binary.template operator()<N_AY>();
			break;
		default:
			binary.template operator()<N_NES_LONG>();
			break;
		}
		settle();
	}
	lfsr_ = reg;
}

/// Chip::syncRatio in whole numbers: SYNC can move every buffer. 1 = 2^28
uint32_t syncRatio28(int32_t sync) {
	constexpr auto kPerStep = static_cast<uint32_t>(3. * 9007199254740992. / static_cast<double>(kSyncFull)); // 2^53
	const uint64_t octaves =
	    static_cast<uint64_t>(static_cast<uint32_t>(std::clamp<int32_t>(sync, 0, static_cast<int32_t>(kSyncFull))))
	    * kPerStep;
	const auto whole = static_cast<uint32_t>(octaves >> 53);
	const auto f = static_cast<uint32_t>(octaves >> 21);
	constexpr auto k = [](double x) { return static_cast<uint32_t>(x * 1073741824.); };
	const uint32_t ratio =
	    k(0.9998124567) + mulHighU(k(0.6968362422) + mulHighU(k(0.2241283727) + mulHighU(k(0.0790204128), f), f), f);
	return std::max((ratio >> 2) << whole, kNoSync);
}

/// All that doesn't follow the pitch
void Chip::planWave(const Settings& settings, uint32_t mode) {
	const uint32_t newMode = mode ^ plan_.mode;
	const uint32_t newWave = newMode | static_cast<uint32_t>(settings.waveIndex ^ plan_.waveIndex);
	if ((newMode | static_cast<uint32_t>(settings.sync ^ plan_.sync)) != 0) {
		plan_.sync = settings.sync;
		plan_.wantedRatio = settings.sync <= 0 ? kNoSync : syncRatio28(settings.sync);
	}
	if ((newWave | (settings.pulseWidth ^ plan_.pulseWidth)) == 0) {
		return;
	}
	const auto model = static_cast<Model>(mode & 0xFFu);
	const uint32_t step = (mode >> 16) & 0xFFu;
	const MacroDef& macro = kMacros[(mode >> 8) & 0xFFu];
	if (newMode != 0) {
		plan_.mode = mode;
		plan_.transpose =
		    macro.semitones[step] != 0 ? pow2(static_cast<float>(macro.semitones[step]) * (1.f / 12.f)) : 1.f;
	}
	if (newWave != 0) {
		plan_.waveIndex = settings.waveIndex;
		const ModelDef& modelDef = kModels[static_cast<int32_t>(model)];
		plan_.wave =
		    &modelDef.waves[((macro.noise >> step) & 1u) ? modelDef.noise : waveFor(model, settings.waveIndex)];
	}
	const WaveDef& wave = *static_cast<const WaveDef*>(plan_.wave);
	plan_.pulseWidth = settings.pulseWidth;
	const uint32_t p = pulseStart(settings.pulseWidth, model == Model::STEP);
	plan_.pulseStart = p;
	if (wave.kind == Kind::PULSE) {
		plan_.middle = static_cast<int32_t>((0u - p) >> 2);
	}
	else if (wave.kind == Kind::TABLE || wave.kind == Kind::GATED) {
		const TableInfo& t = tables[wave.param];
		float mean = t.mean;
		if (wave.kind == Kind::GATED) {
			// What's left of the wave from P on
			const Step& at = t.steps[p >> 20];
			const float before = static_cast<float>(at.value) * static_cast<float>(p) * (1.f / 1048576.f)
			                     + static_cast<float>(static_cast<int32_t>(at.from));
			mean = (static_cast<float>(t.sum) - before) * (1.f / 4096.f);
		}
		plan_.middle = static_cast<int32_t>(t.gain * mean * (2.f / 4095.f) * k2p29);
	}
}

/// x != 1 without the wait for the FPU's flags
[[gnu::always_inline]] inline bool notOne(float x) {
	return std::bit_cast<uint32_t>(x) != 0x3F800000u;
}

/// What does: each buffer, with vibrato
void Chip::planPitch(uint32_t phaseIncrement) {
	constexpr uint32_t kMaxIncrement = 2104533975u; // 0.49 of the sample rate
	plan_.phaseIncrement = phaseIncrement;
	uint32_t increment = std::clamp<uint32_t>(phaseIncrement, 1u, kMaxIncrement);
	if (notOne(plan_.transpose)) {
		increment = static_cast<uint32_t>(
		    std::clamp(static_cast<float>(increment) * plan_.transpose, 1.f, static_cast<float>(kMaxIncrement)));
	}
	uint32_t ratio16 = kUnsynced;
	uint32_t synced = increment;
	uint32_t clocked = increment; // What noise and POLY go by: to the last bit, as POLY's timbre hangs on it
	uint32_t ratio28 = plan_.wantedRatio;
	if (ratio28 != kNoSync) {
		// Held under Nyquist. Up to an eighth of it not even all three octaves get there
		if (increment > (kMaxIncrement >> 3) && ((static_cast<uint64_t>(increment) * ratio28) >> 28) > kMaxIncrement)
		    [[unlikely]] {
			ratio28 = std::max(kNoSync, static_cast<uint32_t>(static_cast<float>(kMaxIncrement) * 268435456.f
			                                                  / static_cast<float>(increment)));
		}
		clocked = static_cast<uint32_t>((static_cast<uint64_t>(increment) * ratio28) >> 28);
		if (ratio28 >= 268972327u) { // 1.002
			ratio16 = ratio28 >> 12;
			synced = static_cast<uint32_t>((static_cast<uint64_t>(increment) * ratio16) >> 16);
		}
	}
	plan_.increment = increment;
	plan_.synced = synced;
	plan_.ratio16 = ratio16;

	const WaveDef& wave = *static_cast<const WaveDef*>(plan_.wave);
	if (wave.kind == Kind::NOISE || wave.kind == Kind::POLY) {
		// Clocked by the (synced) osc's pitch
		const bool poly = wave.kind == Kind::POLY;
		const uint64_t clocks = (static_cast<uint64_t>(clocked) * (poly ? 2u : kNoises[wave.param].clocks)) >> 4;
		plan_.clocks = static_cast<uint32_t>(std::clamp<uint64_t>(clocks, 1u, 5u << 28));
		plan_.reciprocal = reciprocalOf(plan_.clocks);
		if (poly) {
			// The chip clock's cycles between two edges, as each counter sees them
			constexpr float kCycles = 1789773.f * 0.5f * 4294967296.f / kSampleRate;
			const uint32_t cycles =
			    static_cast<uint32_t>(kCycles / static_cast<float>(std::max<uint32_t>(clocked, 100u)));
			plan_.d4 = static_cast<uint16_t>(cycles % 15u);
			plan_.d5 = static_cast<uint16_t>(cycles % 31u);
			plan_.d9 = static_cast<uint16_t>(cycles % 511u);
		}
		return;
	}
	if ((wave.kind == Kind::TABLE && wave.param == T_SID_SAW)
	    || (ratio16 == kUnsynced
	        && (wave.kind == Kind::PULSE || (wave.kind == Kind::TABLE && wave.param == T_SID_TRI)))) {
		plan_.reciprocal = reciprocalOf(synced);
	}
	else if (wave.kind == Kind::PULSE) {
		plan_.scale = reciprocalOf(synced) >> 1;
	}
	else if (wave.kind == Kind::TABLE || wave.kind == Kind::GATED) {
		const float change = static_cast<float>((synced >> phaseDown(synced)) << changeUp(synced)) * 4095.f;
		plan_.scale = static_cast<uint32_t>(tables[wave.param].gain * 2305843009213693952.f / change);
	}
}

void Chip::render(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                  int32_t amplitudeIncrement, bool applyAmplitude) {
	if (!tablesBuilt) {
		initTables();
	}
	const uint32_t model = std::min<uint32_t>(static_cast<uint32_t>(settings.model), kNumModels - 1);
	const uint32_t macroNumber = std::min<uint32_t>(static_cast<uint32_t>(settings.macro), kNumMacros - 1);
	const MacroDef& macro = kMacros[macroNumber];
	const uint16_t frameLength = frameLengths[std::min<int32_t>(settings.speed, kMaxSpeed)];
	if (frameLeft_ == 0 || frameLeft_ > frameLength) {
		frameLeft_ = frameLength;
	}

	while (numSamples > 0) {
		const int32_t n = std::min<int32_t>({kChunk, numSamples, frameLeft_});
		const uint32_t stepNow = std::min<uint32_t>(step_, macro.length - 1u);
		const uint32_t mode = model | (macroNumber << 8) | (stepNow << 16) | 0x80000000u;
		const uint32_t moved = (mode ^ plan_.mode) | (settings.pulseWidth ^ plan_.pulseWidth)
		                       | static_cast<uint32_t>(settings.waveIndex ^ plan_.waveIndex)
		                       | static_cast<uint32_t>(settings.sync ^ plan_.sync);
		if (moved != 0) {
			planWave(settings, mode);
		}
		if ((moved | (settings.phaseIncrement ^ plan_.phaseIncrement)) != 0) {
			planPitch(settings.phaseIncrement);
		}
		const WaveDef& wave = *static_cast<const WaveDef*>(plan_.wave);
		const Part v{&phase_,          plan_.increment,  plan_.synced, plan_.ratio16,
		             plan_.pulseStart, plan_.reciprocal, plan_.scale,  plan_.middle};
		const bool synced = plan_.ratio16 != kUnsynced;

		alignas(16) int32_t chunk[kChunk];
		int32_t* const y = applyAmplitude ? chunk : out;
		switch (wave.kind) {
		case Kind::TABLE:
			if (wave.param == T_SID_SAW) {
				synced ? renderSyncedSaw(y, n, v) : renderSaw(y, n, v);
			}
			else if (wave.param == T_SID_TRI && !synced) {
				renderTriangle(y, n, v);
			}
			else if (wave.param < kNumBigTables) {
				renderIntegral<false, false, 20>(y, n, v, &tables[wave.param]);
			}
			else {
				renderIntegral<false, false, 27>(y, n, v, &tables[wave.param]);
			}
			break;
		case Kind::GATED:
			renderIntegral<false, true, 20>(y, n, v, &tables[wave.param]);
			break;
		case Kind::PULSE:
			synced ? renderIntegral<true, true, 20>(y, n, v, nullptr) : renderPulse(y, n, v);
			break;
		case Kind::RING:
			renderRing(y, n, v);
			break;
		case Kind::BUZZ:
			renderBuzz(y, n, v, tables[wave.param]);
			break;
		case Kind::NOISE:
		case Kind::POLY:
			renderNoise(y, n);
			break;
		}
		if (applyAmplitude) {
			addAtLevel(out, chunk, n, amplitude, amplitudeIncrement);
			amplitude += amplitudeIncrement * n;
		}

		out += n;
		numSamples -= n;
		frameLeft_ = static_cast<uint16_t>(frameLeft_ - n);
		if (frameLeft_ == 0) {
			frameLeft_ = frameLength;
			if (step_ + 1 < macro.length) {
				step_++;
			}
			else if (macro.loop < macro.length) {
				step_ = macro.loop;
			}
		}
	}
}

} // namespace deluge::dsp
