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
#include <algorithm>
#include <bit>
#include <cmath>
#include <iterator>

namespace deluge::dsp {

namespace {

#include "dsp/oscillators/chip_sid_waves.inc"

constexpr float kTwoTo31 = 2147483648.f;
/// SYNC's FEEDBACK final value at the top of the knob (as BRIBERSAW's SHIFT): twice the param's neutral value
constexpr float kSyncFull = 2.f * 5931642.f;
constexpr int32_t kChunk = 32;
constexpr int32_t kSampleRate = 44100;
/// The level every wave is brought to (its RMS, a full wave being +-1): the stock saw's
constexpr float kTargetRms = 0.57735f;

// ---- The running-sum tables: entry k is the sum of the wave's first k steps (12-bit values), so the wave's integral
// up to any phase is one entry, plus the step it's in times how far in

enum Table : uint8_t {
	// 4096 steps
	T_SID_TRI,
	T_SID_SAW,
	T_SID_ST,
	T_SID_PT,
	T_SID_PS,
	T_SID_PST,
	kNumBigTables,
	// 32 or 16 steps
	T_NES_TRI = kNumBigTables,
	T_WAVE_0, // Eight in a row
	T_AY_SAW = T_WAVE_0 + 8,
	T_AY_SAW_UP,
	T_AY_TRI,
	kNumTables,
};
constexpr int32_t kNumSmallTables = kNumTables - kNumBigTables;
constexpr int32_t kSmallSize = 33;

PLACE_SDRAM_BSS uint32_t bigSums[kNumBigTables][4097];
PLACE_SDRAM_BSS uint32_t smallSums[kNumSmallTables][kSmallSize];

struct TableInfo {
	const uint32_t* sums;
	uint8_t shift; ///< 32 - log2(steps)
	float mean;    ///< The mean value, 0 to 4095
	float gain;    ///< Brings it to kTargetRms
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
	uint32_t* sums = id < kNumBigTables ? bigSums[id] : smallSums[id - kNumBigTables];
	uint32_t sum = 0;
	double sumSquares = 0;
	for (int32_t k = 0; k < steps; k++) {
		sums[k] = sum;
		sum += values[k];
	}
	sums[steps] = sum;
	const float mean = static_cast<float>(sum) / static_cast<float>(steps);
	for (int32_t k = 0; k < steps; k++) {
		const float v = (static_cast<float>(values[k]) - mean) * (2.f / 4095.f);
		sumSquares += v * v;
	}
	const float rms = std::sqrt(static_cast<float>(sumSquares / steps));
	TableInfo& info = tables[id];
	info.sums = sums;
	info.shift = static_cast<uint8_t>(32 - std::countr_zero(static_cast<uint32_t>(steps)));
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
	float clocks;
	float gain;
};
constexpr NoiseDef kNoises[] = {
    {16.f, 1.2f},  // SID: clocked by accumulator bit 19, 16 times a cycle
    {32.f, 0.6f},  // NES long
    {93.f, 0.6f},  // NES short: one 93-step loop a cycle, so it plays the note
    {127.f, 0.6f}, // Game Boy 7-bit: one 127-step loop a cycle
    {32.f, 0.6f},  // AY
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

inline float toFloat(uint64_t x) {
	return static_cast<float>(static_cast<uint32_t>(x >> 12)) * 4096.f
	       + static_cast<float>(static_cast<uint32_t>(x) & 0xFFFu);
}

inline int32_t toInt(float x) {
	return static_cast<int32_t>(std::clamp(x, -2147483520.f, 2147483520.f));
}

inline int32_t addSaturating(int32_t a, int32_t b) {
	int32_t r;
	if (__builtin_add_overflow(a, b, &r)) {
		return b > 0 ? INT32_MAX : INT32_MIN;
	}
	return r;
}

/// The integral of a table's wave from phase 0 to s, in value x phase units
inline uint64_t integral(const TableInfo& t, uint32_t s) {
	const uint32_t k = s >> t.shift;
	const uint32_t frac = s & ((1u << t.shift) - 1u);
	const uint32_t below = t.sums[k];
	return (static_cast<uint64_t>(below) << t.shift) + static_cast<uint64_t>(t.sums[k + 1] - below) * frac;
}
inline uint32_t valueAt(const TableInfo& t, uint32_t s) {
	const uint32_t k = s >> t.shift;
	return t.sums[k + 1] - t.sums[k];
}

/// The pulse's switch point: high from P to the end of the cycle
uint32_t pulseStart(uint32_t pulseWidth, bool nesDuties) {
	const float d =
	    std::min(std::abs(static_cast<float>(static_cast<int32_t>(pulseWidth))), kTwoTo31) * (1.f / kTwoTo31);
	if (nesDuties) {
		return d < (1.f / 3.f) ? 0x80000000u : d < (2.f / 3.f) ? 0xC0000000u : 0xE0000000u; // 50, 25, 12.5%
	}
	return 0x80000000u + static_cast<uint32_t>(d * (kTwoTo31 - 67108864.f)); // 50% to 1.6%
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
	clockFrac_ = 0.f;
	noiseValue_ = 2048;
	frameLeft_ = 0;
	pos4_ = 0;
	pos5_ = 0;
	pos9_ = 0;
	step_ = 0;
	pokeyOut_ = 0;
}

namespace {

/// What one chunk plays
struct Voice {
	uint32_t* phase;
	uint32_t increment; ///< The note's (after the macro)
	uint32_t ratio16;   ///< The SYNC osc's ratio, 16.16 (65536: off)
	uint32_t pulseStart;
};

inline uint32_t syncedPhase(uint32_t m, uint32_t ratio16) {
	return ratio16 == 65536u ? m : static_cast<uint32_t>((static_cast<uint64_t>(m) * ratio16) >> 16);
}

/// A table wave (optionally gated by the pulse), box filtered: the change in its running integral over each sample.
/// With SYNC, the integral follows the synced osc, which starts again from 0 each time the note's osc does
void renderTable(float* y, int32_t n, const Voice& v, const TableInfo& t, bool gated, bool constant) {
	const uint32_t p = gated ? v.pulseStart : 0u;
	auto f = [&](uint32_t s) -> uint64_t { return constant ? static_cast<uint64_t>(s) * 4095u : integral(t, s); };
	const uint64_t fFull = constant ? (static_cast<uint64_t>(4095) << 32)
	                                : (static_cast<uint64_t>(t.sums[1u << (32 - t.shift)]) << t.shift);
	const uint64_t fStart = p != 0 ? f(p) : 0;
	const uint64_t cycle = fFull - fStart; // The integral over one cycle of the synced osc
	// The integral up to S, an unwrapped synced osc phase (cycles in the top word)
	auto g = [&](uint64_t s) -> uint64_t {
		const uint32_t low = static_cast<uint32_t>(s);
		const uint64_t within = low >= p ? f(low) - fStart : 0u;
		return within + cycle * static_cast<uint32_t>(s >> 32);
	};
	const uint32_t ratio16 = v.ratio16;
	auto unwrapped = [&](uint32_t m) -> uint64_t {
		return ratio16 == 65536u ? static_cast<uint64_t>(m) : (static_cast<uint64_t>(m) * ratio16) >> 16;
	};
	const uint64_t gEnd = g(static_cast<uint64_t>(ratio16) << 16); // At the end of the note's cycle
	const float syncedIncrement = static_cast<float>(v.increment) * (static_cast<float>(ratio16) * (1.f / 65536.f));
	const float mean = static_cast<float>(cycle) * (1.f / 4294967296.f);
	const float gain = constant ? 1.f : t.gain;
	const float a = gain * (2.f / 4095.f) / syncedIncrement;
	const float b = gain * mean * (2.f / 4095.f);

	uint32_t m = *v.phase;
	const uint32_t increment = v.increment;
	uint64_t gLast = g(unwrapped(m));
	for (int32_t i = 0; i < n; i++) {
		const uint32_t next = m + increment;
		const uint64_t gNext = g(unwrapped(next));
		const uint64_t change = next < m ? (gEnd - gLast) + gNext : gNext - gLast;
		y[i] = toFloat(change) * a - b;
		gLast = gNext;
		m = next;
	}
	*v.phase = m;
}

/// RING and BUZZ's SQSW: four points a sample, averaged
void renderFour(float* y, int32_t n, const Voice& v, const TableInfo& t, bool ring) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment;
	const uint32_t quarter = increment >> 2;
	const uint32_t p = v.pulseStart;
	// SQSW: the gate leaves about a quarter of the saw's power
	const float gain = ring ? t.gain : t.gain * 2.5f;
	const float mean = ring ? t.mean : t.mean * 0.5f;
	const float a = gain * (2.f / 4095.f) * 0.25f;
	const float b = gain * mean * (2.f / 4095.f);
	for (int32_t i = 0; i < n; i++) {
		uint32_t sum = 0;
		uint32_t point = m + (increment >> 3);
		for (int32_t j = 0; j < 4; j++) {
			const uint32_t s = syncedPhase(point, v.ratio16);
			if (ring) {
				// SID ring mod: the triangle's top bit flipped where the note's osc is in its first half
				sum += valueAt(t, s ^ ((point & 0x80000000u) ? 0u : 0x80000000u));
			}
			else {
				sum += s >= p ? valueAt(t, point) : 0u;
			}
			point += quarter;
		}
		y[i] = static_cast<float>(sum) * a - b;
		m += increment;
	}
	*v.phase = m;
}

} // namespace

float Chip::speedHz(int32_t speed) {
	return 6.25f * exp2f(static_cast<float>(std::clamp<int32_t>(speed, 0, kMaxSpeed)) * (6.f / kMaxSpeed));
}

void Chip::render(int32_t* out, int32_t numSamples, const Settings& settings, int32_t amplitude,
                  int32_t amplitudeIncrement, bool applyAmplitude) {
	if (!tablesBuilt) {
		initTables();
	}
	const Model model = static_cast<Model>(std::min<int32_t>(static_cast<int32_t>(settings.model), kNumModels - 1));
	const ModelDef& modelDef = kModels[static_cast<int32_t>(model)];
	const int32_t chosenWave = waveFor(model, settings.waveIndex);
	const MacroDef& macro = kMacros[std::min<int32_t>(static_cast<int32_t>(settings.macro), kNumMacros - 1)];
	const uint16_t frameLength = static_cast<uint16_t>(static_cast<float>(kSampleRate) / speedHz(settings.speed));
	if (frameLeft_ == 0 || frameLeft_ > frameLength) {
		frameLeft_ = frameLength;
	}
	const float ratio = syncRatio(settings.sync);

	float amp = static_cast<float>(amplitude);
	const float ampStep = static_cast<float>(amplitudeIncrement);

	for (int32_t done = 0; done < numSamples;) {
		const int32_t n = std::min<int32_t>({kChunk, numSamples - done, frameLeft_});
		const int32_t stepNow = std::min<int32_t>(step_, macro.length - 1);
		const bool noiseFrame = (macro.noise >> stepNow) & 1u;
		const WaveDef& wave = modelDef.waves[noiseFrame ? modelDef.noise : chosenWave];

		// The macro's pitch, held under Nyquist
		float increment = static_cast<float>(settings.phaseIncrement);
		if (macro.semitones[stepNow] != 0) {
			increment *= pow2(static_cast<float>(macro.semitones[stepNow]) * (1.f / 12.f));
		}
		increment = std::clamp(increment, 1.f, 0.49f * 4294967296.f);
		const float r = std::max(1.f, std::min(ratio, 0.49f * 4294967296.f / increment));
		Voice v{
		    .phase = &phase_,
		    .increment = static_cast<uint32_t>(increment),
		    .ratio16 = r < 1.002f ? 65536u : static_cast<uint32_t>(r * 65536.f),
		    .pulseStart = pulseStart(settings.pulseWidth, model == Model::STEP),
		};

		alignas(16) float y[kChunk];
		switch (wave.kind) {
		case Kind::TABLE:
			renderTable(y, n, v, tables[wave.param], false, false);
			break;
		case Kind::GATED:
			renderTable(y, n, v, tables[wave.param], true, false);
			break;
		case Kind::PULSE:
			renderTable(y, n, v, tables[0], true, true);
			break;
		case Kind::RING:
			renderFour(y, n, v, tables[wave.param], true);
			break;
		case Kind::BUZZ:
			renderFour(y, n, v, tables[wave.param], false);
			break;
		case Kind::NOISE:
		case Kind::POLY: {
			// Clocked by the (synced) osc's pitch, box filtered at each clock
			const bool poly = wave.kind == Kind::POLY;
			const NoiseDef& noise = poly ? NoiseDef{2.f, 0.7f} : kNoises[wave.param];
			const float syncedIncrement = increment * r;
			const float clocks = syncedIncrement * (1.f / 4294967296.f) * noise.clocks; // Per sample
			phase_ += static_cast<uint32_t>(syncedIncrement) * static_cast<uint32_t>(n);
			// POLY: the chip clock's cycles between two edges, as each counter sees them
			uint32_t d4 = 0, d5 = 0, d9 = 0;
			if (poly) {
				const uint32_t cycles = static_cast<uint32_t>(
				    std::min(1789773.f * 0.5f * 4294967296.f / kSampleRate / std::max(syncedIncrement, 1.f), 1e9f));
				d4 = cycles % 15u;
				d5 = cycles % 31u;
				d9 = cycles % 511u;
			}
			auto clock = [&]() -> uint32_t {
				uint32_t reg = lfsr_;
				uint32_t value;
				if (poly) {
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
					switch (static_cast<Poly>(wave.param)) {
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
				switch (static_cast<Noise>(wave.param)) {
				case N_SID: {
					reg = ((reg << 1) | (((reg >> 22) ^ (reg >> 17)) & 1u)) & 0x7FFFFFu;
					value = (((reg >> 22) & 1u) << 11) | (((reg >> 20) & 1u) << 10) | (((reg >> 16) & 1u) << 9)
					        | (((reg >> 13) & 1u) << 8) | (((reg >> 11) & 1u) << 7) | (((reg >> 7) & 1u) << 6)
					        | (((reg >> 4) & 1u) << 5) | (((reg >> 2) & 1u) << 4);
					break;
				}
				case N_NES_SHORT:
					reg &= 0x7FFFu;
					reg = (reg >> 1) | (((reg ^ (reg >> 6)) & 1u) << 14);
					value = (reg & 1u) ? 0u : 4095u;
					break;
				case N_GB_SHORT: {
					reg &= 0x7FFFu;
					const uint32_t feedback = (reg ^ (reg >> 1)) & 1u;
					reg = (((reg >> 1) | (feedback << 14)) & ~0x40u) | (feedback << 6);
					value = (reg & 1u) ? 0u : 4095u;
					break;
				}
				case N_AY:
					reg &= 0x1FFFFu;
					reg = (reg >> 1) | (((reg ^ (reg >> 3)) & 1u) << 16);
					value = (reg & 1u) ? 4095u : 0u;
					break;
				default: // N_NES_LONG
					reg &= 0x7FFFu;
					reg = (reg >> 1) | (((reg ^ (reg >> 1)) & 1u) << 14);
					value = (reg & 1u) ? 0u : 4095u;
					break;
				}
				if (reg == 0) {
					reg = 1; // A register stuck at zero stays silent: start it again
				}
				lfsr_ = reg;
				return value;
			};
			const float a = noise.gain * (2.f / 4095.f);
			const float b = noise.gain;
			float value = noiseValue_;
			float position = clockFrac_;
			if (clocks > 4.f) {
				// Faster than this, one new value a sample sounds the same and keeps the cost bounded
				for (int32_t i = 0; i < n; i++) {
					value = static_cast<float>(clock());
					y[i] = value * a - b;
				}
			}
			else {
				const float perClock = 1.f / clocks;
				for (int32_t i = 0; i < n; i++) {
					float left = clocks;
					float sum = 0.f;
					while (position + left >= 1.f) {
						const float part = 1.f - position;
						sum += value * part;
						left -= part;
						position = 0.f;
						value = static_cast<float>(clock());
					}
					sum += value * left;
					position += left;
					y[i] = sum * perClock * a - b;
				}
			}
			noiseValue_ = static_cast<uint16_t>(value);
			clockFrac_ = position;
			break;
		}
		}

		// Out
		int32_t* o = out + done;
		if (!applyAmplitude) {
			for (int32_t i = 0; i < n; i++) {
				o[i] = toInt(y[i] * 536870912.f);
			}
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				amp += ampStep;
				o[i] = addSaturating(o[i], toInt(y[i] * amp * 0.5f));
			}
		}

		done += n;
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
