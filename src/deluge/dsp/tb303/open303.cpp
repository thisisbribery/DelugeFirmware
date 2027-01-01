/*
 * Copyright © 2026 Synthstrom Audible Limited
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
 *
 * Ported from Open303 by Robin Schmidt (MIT license, see open303.h).
 */
#include "dsp/tb303/open303.h"
#include "definitions.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>
#include <complex>

// How the render is laid out for the Cortex-A9. The ladder is a chain in which every sum waits for the last, twice a
// sample, and a float sum keeps the next one waiting for 4 to 9 cycles. So everything on that chain is a whole number,
// which waits 1 to 5. What comes after it (drive, decimator, highpasses, level) only ever looks back at itself, so it
// goes through NEON four samples at a time, each filter written as what its state and its four inputs add to its four
// outputs. The two halves meet in memory, never in a register: moving one across mid-loop stalls the A9.
//
// Don't let the compiler copy each loop again for every on/off switch inside it. The switches are steady through a
// buffer, so their branches cost next to nothing, while the copies push other audio code out of the instruction cache.
// Pushed and popped, as this file is built inside a unity file with others after it.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("no-unswitch-loops", "no-tree-slp-vectorize")
#endif

namespace deluge::dsp::tb303 {

namespace {
constexpr double kPi = 3.1415926535897932384626433832795;
constexpr float kPiF = 3.14159265358979f;

/// a x b / 2^32
[[gnu::always_inline]] inline int32_t mul(int32_t a, int32_t b) {
	return multiply_32x32_rshift32_rounded(a, b);
}
/// sum + a x b / 2^32
[[gnu::always_inline]] inline int32_t mla(int32_t sum, int32_t a, int32_t b) {
	return multiply_accumulate_32x32_rshift32_rounded(sum, a, b);
}
/// sum + a x b, of their low 16 bits
[[gnu::always_inline]] inline int32_t mla16(int32_t sum, int32_t a, int32_t b) {
#if defined(__arm__)
	asm("smlabb %0, %1, %2, %0" : "+r"(sum) : "r"(a), "r"(b));
	return sum;
#else
	return sum + (int32_t)(int16_t)a * (int32_t)(int16_t)b;
#endif
}
/// sum + a x b's low 16 bits / 2^16
[[gnu::always_inline]] inline int32_t mlaWide(int32_t sum, int32_t a, int32_t b) {
#if defined(__arm__)
	asm("smlawb %0, %1, %2, %0" : "+r"(sum) : "r"(a), "r"(b));
	return sum;
#else
	return sum + (int32_t)(((int64_t)a * (int16_t)b) >> 16);
#endif
}
/// Held to a signed number of this many bits
template <int32_t bits>
[[gnu::always_inline]] inline int32_t saturate(int32_t x) {
#if defined(__arm__)
	asm("ssat %0, %1, %0" : "+r"(x) : "I"(bits));
	return x;
#else
	return std::clamp(x, -(1 << (bits - 1)), (1 << (bits - 1)) - 1);
#endif
}
/// x with this many bits below the point
int32_t fixed(double x, int32_t bits) {
	return (int32_t)std::clamp(std::round(std::ldexp(x, bits)), -2147483648., 2147483647.);
}

/// Open303's LeakyIntegrator coefficient for a time constant in ms
float leakyCoeff(float tauMs, float sampleRate) {
	return (tauMs > 0.f) ? std::exp(-1.f / (sampleRate * 0.001f * tauMs)) : 0.f;
}

/// Open303's AnalogEnvelope coefficient for a stage time in ms
float envelopeCoeff(float timeMs, float sampleRate) {
	return (timeMs > 0.f) ? 1.f - std::exp(-1.f / (sampleRate * 0.001f * timeMs)) : 1.f;
}

// Tables. Each entry of a curve is a point and the way to the next one in a word, so reading between them is one load
// and one multiply: the point in the top half, 1.0 being kCurveOne, and the step in the bottom.
constexpr int32_t kCurveOne = 16000;
constexpr double kCurveUnit = kCurveOne * 32768.; ///< What readCurve() gives for 1.0

/// 15 bits of the way (0 to 32767) from a point to the next
[[gnu::always_inline]] inline int32_t readCurve(int32_t entry, int32_t way) {
	return mla16(entry >> 1, entry, way);
}
int32_t curveEntry(double here, double next, int32_t one = kCurveOne) {
	const auto step = (int32_t)std::lround((next - here) * one);
	// The step's bits sit under the point's, so they count towards it
	const auto point = (int32_t)std::lround(here * one - (double)(step & 0xFFFF) / 65536.);
	return (int32_t)(((uint32_t)point << 16) | (uint32_t)(step & 0xFFFF));
}

/// The soft clip the 303's clippers share: tanh-like, x (27 + x^2) / (27 + 9 x^2), flat at +-1 from +-3
double softClip(double x) {
	x = std::clamp(x, -3., 3.);
	return x * (27. + x * x) / (27. + 9. * x * x);
}
/// It as a curve, for the limiters, from -4 to 4: each entry as a wave's, but with 1.0 as 2^14
constexpr int32_t kClipMagnitude = 8;
std::array<int32_t, 1 << kClipMagnitude> clipCurve;
/// x has this many bits below the point, and what comes out 9 more
template <int32_t bits>
[[gnu::always_inline]] inline int32_t limiter(const int32_t* middle, int32_t x) {
	constexpr int32_t kWay = bits - (kClipMagnitude - 3); // From one entry to the next
	x = saturate<bits + 3>(x);
	const int32_t entry = middle[x >> kWay];
	return mla16(entry >> (16 - kWay), entry, x & ((1 << kWay) - 1));
}

constexpr int32_t kShaperBits = 19;                     ///< Below the point, in drive and the muffler
constexpr int32_t kShaperBias = (1 << kShaperBits) / 5; ///< The offset in drive's clipper

/// The ladders' coefficients by cutoff, evenly in octaves of the rate they run at, from kLowestPitch
struct Coefficients {
	int32_t b; ///< The poles', in 32 bits (31 on LP18)
	int32_t k; ///< The feedback at full resonance, in 25 bits (27 on LP18)
};
constexpr double kLowestPitch = -11.25;
constexpr int32_t kPitchesPerOctave = 64;
constexpr int32_t kNumPitches = 562;
PLACE_SDRAM_BSS Coefficients coefficients[2][kNumPitches]; // The CLASSIC and DIRT ladder's, and LP18's

[[gnu::always_inline]] inline Coefficients coefficientsAt(const Coefficients* table, int32_t pitch) {
	const Coefficients* at = table + (pitch >> 15);
	const int32_t way = pitch & 32767;
	return {mlaWide(at[0].b, (at[1].b - at[0].b) << 1, way), mlaWide(at[0].k, (at[1].k - at[0].k) << 1, way)};
}

PLACE_SDRAM_TEXT void buildCoefficients() {
	for (int32_t i = 0; i < kNumPitches; i++) {
		const double rate = std::exp2(kLowestPitch + (double)i / kPitchesPerOctave); // Cutoff over sample rate
		// Ala mystran and kunn, from the KVR thread
		const double fx = rate * 0.70710678;
		const double b0 = (0.00045522346 + 6.1922189 * fx) / (1. + 12.358354 * fx + 4.4156345 * (fx * fx));
		const double k =
		    fx * (fx * (fx * (fx * (fx * (fx + 7198.6997) - 5837.7917) - 476.47308) + 614.95611) + 213.87126)
		    + 16.998792;
		coefficients[0][i] = {fixed(b0, 32), fixed(k, 25)};

		// 12th order polynomial for the one-pole coefficient, and 8th order for the resonance scale
		const double wc = 2. * kPi * rate;
		const double wc2 = wc * wc;
		double tmp = wc2 * -1.341281325101042e-02 + 8.168739417977708e-02 * wc + -2.365036766021623e-01;
		tmp = wc2 * tmp + 4.439739664918068e-01 * wc + -6.297350825423579e-01;
		tmp = wc2 * tmp + 7.529691648678890e-01 * wc + -8.249882473764324e-01;
		tmp = wc2 * tmp + 8.736418933533319e-01 * wc + -9.164580250284832e-01;
		tmp = wc2 * tmp + 9.583192455599817e-01 * wc + -9.999994950291231e-01;
		const double a1 = wc2 * tmp + 9.999999927726119e-01 * wc + -9.999999999857464e-01;
		tmp = wc2 * -4.554677015609929e-05 + -2.022131730719448e-05 * wc + 2.784706718370008e-03;
		tmp = wc2 * tmp + 2.079921151733780e-03 * wc + -8.333236384240325e-02;
		tmp = wc2 * tmp + -1.666668203490468e-01 * wc + 1.000000012124230e+00;
		tmp = wc2 * tmp + 3.999999999650040e+00 * wc + 4.000000000000113e+00;
		coefficients[1][i] = {fixed(1. + a1, 31), fixed(tmp, 27)};
	}
}

/// The ladders' whole numbers. y: the poles' bits below the point. feedback: the feedback's, and the input's. hotShift:
/// how far the feedback goes up on its way into the high resonance's limiter. most: what y
/// can start from, and mostLast, y4. shapeUp and shapeUpAfter: how far the output goes up on its way into Shaper,
/// before the level goes on and after. outputGain: the bits of the gain that goes by k, with filter FM.
template <FilterMode mode>
struct LadderScale;
template <>
struct LadderScale<FilterMode::CLASSIC> {
	static constexpr int32_t y = 24, feedback = 19, hotShift = 6;
	static constexpr double input = 1., unit = 1., output = 2., hotLimit = 0.1, most = 15., mostLast = 15.;
	static constexpr int32_t shapeUp = 3, shapeUpAfter = 4, outputGain = 28;
};
template <>
struct LadderScale<FilterMode::LP18> {
	static constexpr int32_t y = 27, feedback = 23, hotShift = 6;
	static constexpr double input = 0.125, unit = 1., output = 8., hotLimit = 0.008, most = 3., mostLast = 3.;
	static constexpr int32_t shapeUp = 2, shapeUpAfter = 2, outputGain = 30;
};
template <>
struct LadderScale<FilterMode::DIRT> { // In its clipper's units: 1.5, where that goes flat, is 1
	static constexpr int32_t y = 27, feedback = 22, hotShift = 4;
	static constexpr double input = 0.5, unit = 1.5, output = 4., hotLimit = 0.05, most = 3.9, mostLast = 1.9;
	static constexpr int32_t shapeUp = 3, shapeUpAfter = 2, outputGain = 28;
};
/// f(LadderScale<mode>{}) for this mode
template <typename F>
[[gnu::always_inline]] inline void withScale(FilterMode mode, F f) {
	switch (mode) {
	case FilterMode::CLASSIC:
		f(LadderScale<FilterMode::CLASSIC>{});
		break;
	case FilterMode::LP18:
		f(LadderScale<FilterMode::LP18>{});
		break;
	case FilterMode::DIRT:
		f(LadderScale<FilterMode::DIRT>{});
		break;
	}
}

// DIRT's cubic soft clip, flat at +-1 from +-1.5, with a little offset for even harmonics (the offset's DC is taken
// back out, so silence stays silent)
constexpr double kDirtBias = 0.2;
constexpr int32_t kDirtBiasOut = 0x1972C8E; // kBias - 4 / 27 kBias^3, with 27 bits below the point

// The filters after the ladder never change, so what four samples of them do is worked out once. Each is a set of
// columns: what 1.0 in a state or an input adds to the four outputs, and to the states after them. OutputFilters:
// allpass, highpass and notch.
struct Declicker { ///< On the VCA's level
	std::array<std::array<float, 4>, 2> stateToOut;
	std::array<std::array<float, 4>, 4> inToOut;
	std::array<std::array<float, 2>, 2> stateToState;
	std::array<std::array<float, 2>, 4> inToState;
	float b0, b1, b2, a1, a2;
	/// And the same for one sample
	void one(float in, float& s1, float& s2) const {
		const float out = b0 * in + s1;
		s1 = b1 * in + a1 * out + s2;
		s2 = b2 * in + a2 * out;
	}
};
std::array<OutputFilters, 2> outputFilters; // As a 303, and with FISH bass

// 303 V2's: the output's coupling capacitors, then the notch. Two highpasses side by side, the second (the bite) by the
// resonance, so the bass thins and the squeal comes forward as it goes up. How much of the second only scales columns:
// a set without it, and what 1.0 of it adds. FLAT is for when the shaper has had the coupling.
constexpr double kCouplingHz = 62.5;
constexpr double kFishCouplingHz = 12.;
constexpr double kBiteHz = 162.3;
constexpr float kBite = 2.18f; // The second's level at full resonance
// What takes the level it adds back off, so the resonance knob is as loud as the 303's all the way
constexpr float kBiteLevel = 1.15f, kBiteMakeDown = 1.7f;
enum CouplingSet : uint8_t { FLAT, COUPLED, BITE };
PLACE_SDRAM_BSS OutputFilters couplingSets[2][3];
constexpr float kAccentFloor = 0.362f; // Where the accent sweep circuit starts to take the accent in
// The level it makes up as the cutoff knob closes: from this cutoff (log2) down, in octaves of level per octave
constexpr float kMakeUpFrom = 9.7f;
constexpr float kMakeUpPerOctave = 0.2f;

// PALM on a 303. Its feel is every synth's (PalmFeel); these are what a 303 does with it
constexpr float kPalmAccent = 0.25f;     // How much lighter it is on an accent, with the accent knob at the top
constexpr float kPalmSlide = 0.7f;       // How heavy it is on a slid note
constexpr float kPalmLift = 0.05f;       // Octaves of level a sample, up, for a slide: 7 ms from the very bottom
constexpr float kPalmFloor = -16.f;      // 96 dB down
constexpr float kPalmDull = 8.813781f;   // The cutoff it pulls toward, log2: 450 Hz
constexpr float kPalmDullOverNote = 2.f; // or four times the note, for notes over 112 Hz
constexpr size_t kOutputFilterFloats = sizeof(OutputFilters) / sizeof(float);
Declicker declicker;

/// The columns, by trying each state and input
template <size_t numStates, typename Step>
void findColumns(Step step, auto& stateToOut, auto& inToOut, auto& stateToState, auto& inToState) {
	for (size_t c = 0; c < numStates + 4; c++) {
		std::array<double, numStates> state{};
		if (c < numStates) {
			state[c] = 1.;
		}
		for (size_t i = 0; i < 4; i++) {
			const auto out = (float)step(state, (c == numStates + i) ? 1. : 0.);
			(c < numStates ? stateToOut[c % numStates] : inToOut[(c - numStates) % 4])[i] = out;
		}
		for (size_t s = 0; s < numStates; s++) {
			(c < numStates ? stateToState[c % numStates] : inToState[(c - numStates) % 4])[s] = (float)state[s];
		}
	}
}

/// A biquad's sample
struct BiquadCoeffs {
	double b0, b1, b2, a1, a2;
	double operator()(double in, double& s1, double& s2) const {
		const double out = b0 * in + s1;
		s1 = b1 * in + a1 * out + s2;
		s2 = b2 * in + a2 * out;
		return out;
	}
};

/// All of an output filter's columns, from its sample
template <typename Step>
void findOutputFilters(Step step, OutputFilters& f) {
	findColumns<4>(step, f.stateToOut, f.inToOut, f.stateToState, f.inToState);
	for (int32_t c = 0; c < 5; c++) {
		std::array<double, 4> s{};
		if (c < 4) {
			s[c] = 1.;
		}
		(c < 4 ? f.stateToOut1[c & 3] : f.inToOut1) = (float)step(s, (c == 4) ? 1. : 0.);
		for (int32_t i = 0; i < 4; i++) {
			(c < 4 ? f.stateToState1[c & 3] : f.inToState1)[i] = (float)s[i];
		}
	}
}

PLACE_SDRAM_TEXT void buildFilters() {
	constexpr double rate = Open303::kSampleRate;
	const double t = std::tan(kPi * 14.008 / rate);
	const double allpass = (t - 1.) / (t + 1.);
	// The notch
	double w = 2. * kPi * 7.5164 / rate;
	double alpha = std::sin(w) * std::sinh(0.5 * std::log(2.) * 4.7 * w / std::sin(w));
	double scale = 1. / (1. + alpha);
	const BiquadCoeffs notch{scale, -2. * std::cos(w) * scale, scale, 2. * std::cos(w) * scale, (alpha - 1.) * scale};
	for (int32_t fish = 0; fish < 2; fish++) {
		// The Devil Fish's bass: 32 Hz down 1 dB rather than 5. Open303's input and output highpasses, lowered.
		const double pole = std::exp(-2. * kPi * (fish ? 12. : 24.167) / rate);
		auto step = [&](std::array<double, 4>& s, double in) {
			double x = allpass * in + s[0];
			s[0] = in - allpass * x;
			const double y = 0.5 * (1. + pole) * x + s[1];
			s[1] = -0.5 * (1. + pole) * x + pole * y;
			return notch(y, s[2], s[3]);
		};
		findOutputFilters(step, outputFilters[fish]);

		// 303 V2's, each highpass as its input less a lowpass
		const double coupling = 1. - std::exp(-2. * kPi * (fish ? kFishCouplingHz : kCouplingHz) / rate);
		const double biteRate = 1. - std::exp(-2. * kPi * kBiteHz / rate);
		for (int32_t set = 0; set < 3; set++) {
			auto coupled = [&](std::array<double, 4>& s, double in) {
				s[0] += coupling * (in - s[0]);
				s[1] += biteRate * (in - s[1]);
				const double x = in - (set != FLAT ? s[0] : 0.) + (set == BITE ? in - s[1] : 0.);
				return notch(x, s[2], s[3]);
			};
			findOutputFilters(coupled, couplingSets[fish][set]);
		}
		auto* with = reinterpret_cast<float*>(&couplingSets[fish][BITE]);
		const auto* without = reinterpret_cast<const float*>(&couplingSets[fish][COUPLED]);
		for (size_t i = 0; i < kOutputFilterFloats; i++) {
			with[i] -= without[i];
		}
	}
	// The declicker: a 200 Hz lowpass
	w = 2. * kPi * 200. / rate;
	alpha = std::sin(w) / (2. * 0.70710678);
	scale = 1. / (1. + alpha);
	const double b1 = (1. - std::cos(w)) * scale;
	const BiquadCoeffs lowpass{0.5 * b1, b1, 0.5 * b1, 2. * std::cos(w) * scale, (alpha - 1.) * scale};
	findColumns<2>([&](std::array<double, 2>& s, double in) { return lowpass(in, s[0], s[1]); }, declicker.stateToOut,
	               declicker.inToOut, declicker.stateToState, declicker.inToState);
	declicker.b0 = (float)lowpass.b0;
	declicker.b1 = (float)lowpass.b1;
	declicker.b2 = (float)lowpass.b2;
	declicker.a1 = (float)lowpass.a1;
	declicker.a2 = (float)lowpass.a2;
	for (int32_t i = 0; i < (1 << kClipMagnitude); i++) {
		const double x = (i - (1 << (kClipMagnitude - 1))) / 32.;
		clipCurve[i] = curveEntry(softClip(x), softClip(x + 1. / 32.), 1 << 14);
	}
}

// The 2x decimator: a polyphase IIR halfband, two chains of four allpasses, one per oversampled phase (Laurent de
// Soras' hiir design): flat to 18 kHz, -3 dB at 22.05 kHz, 103 dB down from 26.1 kHz. Here as the sum it comes to: for
// each phase, a share of its input and four one-pole filters side by side, which don't wait for each other as the chain
// does.
struct Decimator {
	std::array<float, 2> direct; ///< The earlier sample's share of the output, and the later's
	std::array<float, 8> pole;   ///< The earlier's four, and the later's
	std::array<float, 8> inToPole;
};
constexpr Decimator makeDecimator() {
	// hiir's compute_coefs_spec_order_tbw(8, (26100 - 18000) / 2 / 88200): the earlier sample's, the later's
	constexpr double coefs[2][4] = {
	    {0.14025808959464806, 0.43826926324487847, 0.71885551178769624, 0.94476504906938996},
	    {0.037626514021033682, 0.28292026604941256, 0.58653433161680857, 0.83581470660382784}};
	Decimator d{};
	for (int32_t p = 0; p < 2; p++) {
		double direct = 0.5;
		for (int32_t i = 0; i < 4; i++) {
			const double c = coefs[p][i];
			direct *= c;
			double residue = c - 1. / c;
			for (int32_t j = 0; j < 4; j++) {
				if (j != i) {
					residue *= (coefs[p][j] - 1. / c) / (1. - coefs[p][j] / c);
				}
			}
			d.pole[p * 4 + i] = (float)-c;
			d.inToPole[p * 4 + i] = (float)(-0.5 * residue * c);
		}
		d.direct[p] = (float)direct;
	}
	return d;
}
constexpr Decimator kDecimator = makeDecimator();

/// The FAST / SLOW accent sweep's charge and discharge coefficients, leakyCoeff() of fixed times, worked out once with
/// the wavetables rather than in every render
struct SweepCoeffs {
	float upFast, downFast, upSlow, downSlow;
	float normal;                      ///< NORMAL's: Open303's leaky integrator
	std::array<float, 4> normalPowers; ///< and its next four samples
};
SweepCoeffs sweepCoeffs{};
} // namespace

// Wavetables

namespace wavetables {
namespace {
PLACE_SDRAM_BSS int32_t tables[2][kNumTables][kLength]; // As curveEntry() has them
PLACE_SDRAM_BSS std::complex<double> spectrum[kLength];
PLACE_SDRAM_BSS std::complex<double> work[kLength];
PLACE_SDRAM_BSS double prototype[kLength];
bool isBuilt = false;

// 303 V2's square. The 303 makes it from the saw in one transistor, so its shape goes by the pitch: the high part is
// two thirds of the cycle at the bottom, half at C2 and a third at the top, and both parts sag. A table every quarter
// octave up to 1.4 kHz, then one an octave, for each oversampling.
constexpr int32_t kShapedOctaves = 6; ///< From 21.5 Hz
constexpr int32_t kNumSquares = kShapedOctaves * 4 + 6;
PLACE_SDRAM_BSS int32_t squares[2][kNumSquares][kLength];
bool squaresBuilt = false;

/// The table for an oscillator step. Steps are the pitch's at 2x, so 1x's are halved to find it.
[[gnu::always_inline]] inline const int32_t* squareFor(uint32_t step, bool twice) {
	const uint32_t at = std::max<uint32_t>(twice ? step : step >> 1, 1u << 20); // 21.5 Hz
	const int32_t top = 31 - __builtin_clz(at);
	const int32_t octave = top - 20;
	const int32_t table = (octave < kShapedOctaves)
	                          ? octave * 4 + (int32_t)((at >> (top - 2)) & 3)
	                          : std::min<int32_t>(kShapedOctaves * 4 + octave - kShapedOctaves, kNumSquares - 1);
	return squares[twice ? 0 : 1][table];
}

/// Two of the saw's band-limited tables, one shifted, make a pulse with the same harmonics, and a slow highpass run
/// round the cycle until it repeats sags it
PLACE_SDRAM_TEXT void buildSquares() {
	for (int32_t rate = 0; rate < 2; rate++) {
		for (int32_t t = 0; t < kNumSquares; t++) {
			const int32_t octave = (t < kShapedOctaves * 4) ? t >> 2 : t - kShapedOctaves * 3;
			const int32_t quarter = (t < kShapedOctaves * 4) ? t & 3 : 0;
			// The middle of what this table plays
			const float hz = 21.533203f * (float)(1 << octave) * (1.125f + 0.25f * (float)quarter);
			const float note = std::min(12.f * std::log2(hz * (1.f / 440.f)) + 69.f, 78.f);
			const float below = std::max(31.f - note, 0.f);
			const float high = 0.5f - 0.0037f * (note - 41.f) + 0.00022f * below * below;
			const auto shift = (int32_t)std::lround(high * (float)kLength);
			const int32_t* const saw = tables[SAW][std::min<int32_t>(octave + rate, kNumTables - 1)];
			const float sag = 1.f - std::exp(-1.f / (0.02f * hz * (float)kLength));
			auto wave = [&](int32_t n) {
				return (float)((saw[n] >> 16) - (saw[(n + shift) & (kLength - 1)] >> 16)) * (1.f / kCurveOne);
			};
			float low = 0.f;
			for (int32_t n = 0; n < kLength; n++) {
				low += sag * (wave(n) - low);
			}
			low /= 1.f - std::exp(-1.f / (0.02f * hz)); // Where it starts, once it repeats
			auto next = [&](int32_t n) {
				const float x = wave(n & (kLength - 1));
				low += sag * (x - low);
				return x - low;
			};
			float here = next(0);
			for (int32_t n = 0; n < kLength; n++) {
				const float then = next(n + 1);
				squares[rate][t][n] = curveEntry(here, then);
				here = then;
			}
		}
	}
}

// In-place radix-2 FFT. inverse leaves out the 1/N.
PLACE_SDRAM_TEXT void fft(std::complex<double>* x, bool inverse) {
	for (int32_t i = 1, j = 0; i < kLength; i++) {
		int32_t bit = kLength >> 1;
		for (; j & bit; bit >>= 1) {
			j ^= bit;
		}
		j ^= bit;
		if (i < j) {
			std::swap(x[i], x[j]);
		}
	}
	for (int32_t len = 2; len <= kLength; len <<= 1) {
		double angle = 2 * kPi / len * (inverse ? 1 : -1);
		std::complex<double> step(std::cos(angle), std::sin(angle));
		for (int32_t i = 0; i < kLength; i += len) {
			std::complex<double> w(1.0, 0.0);
			for (int32_t j = 0; j < len / 2; j++) {
				std::complex<double> u = x[i + j];
				std::complex<double> v = x[i + j + len / 2] * w;
				x[i + j] = u + v;
				x[i + j + len / 2] = u - v;
				w *= step;
			}
		}
	}
}

// Open303's 303 saw: rises from 0 to 1 over the first half, jumps to -1 and rises back to 0
PLACE_SDRAM_TEXT void fillSaw() {
	constexpr int32_t n1 = 1024; // roundToInt(0.5 * (kLength - 1))
	constexpr int32_t n2 = kLength - n1;
	for (int32_t n = 0; n < n1; n++) {
		prototype[n] = (double)n / (n1 - 1);
	}
	for (int32_t n = n1; n < kLength; n++) {
		prototype[n] = -1.0 + (double)(n - n1) / n2;
	}
}

// Open303's 303 square: the saw, through a tanh with an offset, half a cycle out
PLACE_SDRAM_TEXT void fillSquare() {
	const double drive = std::exp(36.9 * 0.11512925464970228);
	constexpr double offset = 4.37;
	fillSaw();
	for (double& sample : prototype) {
		sample = -std::tanh(drive * sample + offset);
	}
	std::rotate(prototype, prototype + kLength / 2, prototype + kLength);
}

// Like Open303: table 0 is the waveform as drawn, and each table after it keeps half the harmonics of the one before
PLACE_SDRAM_TEXT void buildMipMap(int32_t (*mipMap)[kLength]) {
	for (int32_t n = 0; n < kLength; n++) {
		mipMap[0][n] = curveEntry(prototype[n], prototype[(n + 1) % kLength]);
		spectrum[n] = prototype[n];
	}
	fft(spectrum, false);

	for (int32_t t = 1; t < kNumTables; t++) {
		int32_t numHarmonics = kLength >> (t + 1);
		std::fill(work, work + kLength, std::complex<double>(0.0, 0.0));
		for (int32_t h = 1; h < numHarmonics; h++) {
			work[h] = spectrum[h];
			work[kLength - h] = spectrum[kLength - h];
		}
		fft(work, true);
		for (int32_t n = 0; n < kLength; n++) {
			mipMap[t][n] = curveEntry(work[n].real() / kLength, work[(n + 1) % kLength].real() / kLength);
		}
	}
}
} // namespace

namespace {
PLACE_SDRAM_TEXT void buildAll() {
	sweepCoeffs = {.upFast = leakyCoeff(3.f, Open303::kSampleRate),
	               .downFast = leakyCoeff(15.f, Open303::kSampleRate),
	               .upSlow = leakyCoeff(60.f, Open303::kSampleRate),
	               .downSlow = leakyCoeff(400.f, Open303::kSampleRate),
	               .normal = leakyCoeff(15.f, Open303::kSampleRate),
	               .normalPowers = {}};
	float power = 1.f;
	for (float& p : sweepCoeffs.normalPowers) {
		p = power *= sweepCoeffs.normal;
	}
	buildCoefficients();
	buildFilters();
	fillSaw();
	buildMipMap(tables[SAW]);
	fillSquare();
	buildMipMap(tables[SQUARE]);
	isBuilt = true;
}
} // namespace

PLACE_SDRAM_TEXT void ensureBuilt(bool withSquares) {
	if (!isBuilt) {
		buildAll();
	}
	if (withSquares && !squaresBuilt) {
		buildSquares();
		squaresBuilt = true;
	}
}

bool built() {
	return isBuilt;
}
} // namespace wavetables

// The voice

Open303::Open303() {
	setFilterRates();
	applyControls(controls, true);
	setAccentState(false);
	reset();
}

void Open303::setBass(bool fish) {
	fishBass = fish;
	setFilterRates();
}

/// Everything about the filters that goes by the rate they run at
void Open303::setFilterRates() {
	const float rate = oversampledRate();
	inputLowCoeff = fixed(1. - std::exp(-2. * kPi * (fishBass ? 12. : 44.486) / rate), 32);
	const double feedbackPole = std::exp(-2. * kPi * 150. / rate);
	ladderSetup.lowCoeff = fixed(1. - feedbackPole, 32);
	feedbackHighpassGain = (float)(0.5 * (1. + feedbackPole));
	// The ladder's coefficients are a fit that holds, and stays stable at full resonance, up to about 0.17 of the rate:
	// 2x tops out at 15 kHz and 1x at 7.5 kHz. The bottom is Open303's 200 Hz, lower on the Devil Fish range.
	const float perOctave = kPitchScale;
	ladderSetup.lowest =
	    (int32_t)((std::log2((controls.fishRange ? 40.f : 200.f) / rate) - (float)kLowestPitch) * perOctave);
	ladderSetup.highest = (int32_t)((std::log2(0.17f) - (float)kLowestPitch) * perOctave);
	setResonance();
	setInput();
	setCoupling();
}

const OutputFilters& Open303::outputFiltersNow() const {
	return controls.v2 ? couplingFilters : outputFilters[fishBass];
}

void Open303::setCoupling() {
	shaperSetup.coupled = controls.v2;
	if (!controls.v2) {
		return;
	}
	const float bite = kBite * resonancePos;
	const float perSample = 2.f * kPiF / oversampledRate();
	shaperSetup.couplingLow = fixed((float)(fishBass ? kFishCouplingHz : kCouplingHz) * perSample, 32);
	shaperSetup.biteLow = fixed((float)kBiteHz * perSample, 32);
	shaperSetup.bite = fixed(bite, 29);
	// The shaper comes after the coupling, so when it's on it does it, and the output's filters have only the notch
	// left
	const bool shaped = isPositive(controls.drive) || controls.muffler != Muffler::OFF;
	const auto* base = reinterpret_cast<const float*>(&couplingSets[fishBass][shaped ? FLAT : COUPLED]);
	const auto* more = reinterpret_cast<const float*>(&couplingSets[fishBass][BITE]);
	auto* to = reinterpret_cast<float*>(&couplingFilters);
	const float much = shaped ? 0.f : bite;
	for (size_t i = 0; i < kOutputFilterFloats; i++) {
		to[i] = base[i] + much * more[i];
	}
}

/// The oscillator's levels into the ladder
void Open303::setInput() {
	withScale(controls.filterMode, [&](auto scale) {
		using Scale = decltype(scale);
		const double level = -0.5 * (1. + std::exp(-2. * kPi * (fishBass ? 12. : 44.486) / oversampledRate()))
		                     * Scale::input / Scale::unit / kCurveUnit;
		sawLevel = fixed(level * (1.f - controls.waveform), Scale::feedback + 32);
		squareLevel = fixed(level * 0.5f * controls.waveform, Scale::feedback + 32);
		inputBias = (Scale::unit != 1.) ? fixed(kDirtBias / Scale::unit, Scale::feedback) : 0;
	});
}

void Open303::setOversampling(int32_t oversampling) {
	oversampling_ = oversampling;
	setFilterRates();
	// The decimator's state belongs to the old rate. The filter's coefficients jump to the new one.
	decimatorState = {};
	filterJump = true;
}

/// The ladder's settings that go by the resonance and its mode
void Open303::setResonance() {
	const float r = 0.01f * controls.resonance;
	resonancePos = std::clamp(r, 0.f, 1.f);
	resonanceSkewed = (1.f - std::exp(-3.f * r)) / (1.f - std::exp(-3.f));
	const float s = resonanceSkewed;
	const float hotAmount = controls.hiResonance ? resonancePos * resonancePos : 0.f;
	// 303 V2's accent sweep: with the resonance down more goes straight through and the capacitor charges slower
	const float open = 1.f - resonancePos;
	sweepThrough = 0.394f * open;
	sweepCharge = 1.87e-4f - 7.83e-5f * open;
	sweepDrain = 1.905e-4f - 5.22e-5f * open;
	const float outputLevel = controls.v2 ? kBiteLevel / (1.f + kBiteMakeDown * resonancePos) : 1.f;
	withScale(controls.filterMode, [&](auto scale) {
		using Scale = decltype(scale);
		ladderSetup.resonance = fixed(s * feedbackHighpassGain / Scale::unit, 31);
		ladderSetup.hot = fixed(hotAmount * Scale::unit / Scale::hotLimit, 20 - Scale::feedback - Scale::hotShift + 32);
		const auto toFloat = (float)std::ldexp(Scale::output, -Scale::y);
		if (Scale::output == LadderScale<FilterMode::LP18>::output) {
			gainBase = toFloat;
			gainPerK = 0.f;
			gainBase *= outputLevel;
		}
		else {
			// (1 + r) (1 + r (k / 17 - 1)), in terms of the k with the resonance in it
			gainBase = (1.f + s) * (1.f - s) * toFloat;
			gainPerK = (1.f + s) * (1.f / 17.f) * toFloat * (float)std::ldexp(Scale::unit / feedbackHighpassGain, -24);
			gainBase *= outputLevel;
			gainPerK *= outputLevel;
		}
	});
}

namespace {
/// 303 V2: some of the level the cutoff knob takes off as it closes, put back. octaves: log2 of the cutoff.
float makeUpFor(float octaves) {
	return std::exp2(kMakeUpPerOctave * std::clamp(kMakeUpFrom - octaves, 0.f, 4.f));
}
} // namespace

void Open303::setControls(Controls const& newControls) {
	applyControls(newControls, false);
}

void Open303::applyControls(Controls const& newControls, bool all) {
	// It's called every buffer with the knobs mostly still, so only what changed is worked out again (each one is the
	// same sum as ever, so it lands on the same value). Compared on the bits, which keeps the float compares (a vmrs
	// each) out of it: a value that only changes its bits, -0 to 0, is just worked out again.
	auto changed = [](float a, float b) { return floatBits(a) != floatBits(b); };
	const int32_t oversampling = (newControls.oversampling >= 2) ? 2 : 1;
	const bool rateChanged = oversampling != oversampling_;
	const bool driveChanged = all || rateChanged || changed(newControls.drive, controls.drive);
	const bool decayChanged =
	    all || changed(newControls.decay, controls.decay) || changed(newControls.accentDecay, controls.accentDecay);
	const bool slideChanged = all || changed(newControls.slideTime, controls.slideTime);
	const bool ampDecayChanged = all || changed(newControls.ampDecay, controls.ampDecay);
	const bool cutoffChanged = all || changed(newControls.cutoff, controls.cutoff);
	const bool envModChanged =
	    cutoffChanged || changed(newControls.envMod, controls.envMod) || newControls.fishRange != controls.fishRange;
	const bool modeChanged = newControls.filterMode != controls.filterMode;
	const bool resonanceChanged = all || modeChanged || changed(newControls.resonance, controls.resonance)
	                              || newControls.hiResonance != controls.hiResonance;
	// Open303 applies these at once, so the filter jumps to them rather than gliding. The cutoff knob counts too, as it
	// moves the envelope's scaling and offset.
	if (resonanceChanged || envModChanged) {
		filterJump = true;
	}
	const bool fishChanged = newControls.fishRange != controls.fishRange;
	const bool waveformChanged = changed(newControls.waveform, controls.waveform);
	const bool mufflerChanged = newControls.muffler != controls.muffler;
	const FilterMode oldMode = controls.filterMode;
	if (newControls.v2 != controls.v2) {
		// The other voice: everything afresh, and what only one of them keeps cleared
		controls.v2 = newControls.v2;
		rc2 = 0.f;
		outputState = {};
		all = true;
	}
	controls = newControls;
	if (rateChanged) {
		setOversampling(oversampling);
	}
	if (fishChanged) {
		setBass(controls.fishRange);
	}
	if (modeChanged) {
		// The state carries over, in the new mode's units
		double was = 0., wasFeedback = 0., wasInput = 0.;
		withScale(oldMode, [&](auto scale) {
			using Scale = decltype(scale);
			was = std::ldexp(1., -Scale::y);
			wasFeedback = std::ldexp(Scale::unit, -Scale::feedback);
			wasInput = std::ldexp(Scale::unit / Scale::input, -Scale::feedback);
		});
		withScale(controls.filterMode, [&](auto scale) {
			using Scale = decltype(scale);
			// y1 is halved but on LP18
			const double half = (oldMode == FilterMode::LP18)               ? 0.5
			                    : (controls.filterMode == FilterMode::LP18) ? 2.
			                                                                : 1.;
			// One mode's loudest whistle can be more than the next has room for
			auto carry = [&](int32_t y, double most) { return fixed(std::clamp(y * was, -most, most), Scale::y); };
			ladder.y1 = carry((int32_t)(ladder.y1 * half), Scale::most);
			ladder.y2 = carry(ladder.y2, Scale::most);
			ladder.y3 = carry(ladder.y3, Scale::most);
			ladder.y4 = carry(ladder.y4, Scale::mostLast);
			ladder.low = fixed(ladder.low * wasFeedback / Scale::unit, Scale::feedback);
			inputLow = fixed(inputLow * wasInput * Scale::input / Scale::unit, Scale::feedback);
		});
	}
	if (resonanceChanged) {
		setResonance();
	}
	if (all || modeChanged || waveformChanged) {
		setInput();
	}
	if (cutoffChanged) {
		cutoffPitch = std::log2(controls.cutoff);
		makeUp = controls.v2 ? makeUpFor(cutoffPitch) : 1.f;
	}
	if (driveChanged) {
		setDrive(controls.drive);
	}
	if (driveChanged || resonanceChanged || mufflerChanged) {
		setShaper();
		setCoupling();
	}
	if (decayChanged) {
		mainEnvCoeff = std::exp(-1.f / (0.001f * (accented ? controls.accentDecay : controls.decay) * kSampleRate));
	}
	if (slideChanged) {
		pitchSlewCoeff = leakyCoeff(controls.slideTime, kSampleRate);
	}
	if (ampDecayChanged) {
		ampDecayCoeff = envelopeCoeff(controls.ampDecay, kSampleRate);
	}
	if (envModChanged) {
		calculateEnvModScalerAndOffset();
	}
}

void Open303::calculateEnvModScalerAndOffset() {
	// Open303's mapping, measured from a real 303
	constexpr float c0 = 3.138152786059267e+002f; // lowest nominal cutoff
	constexpr float c1 = 2.394411986817546e+003f; // highest nominal cutoff
	constexpr float oF = 0.048292930943553f;
	constexpr float oC = 0.294391201442418f;
	constexpr float sLoF = 3.773996325111173f;
	constexpr float sLoC = 0.736965594166206f;
	constexpr float sHiF = 4.194548788411135f;
	constexpr float sHiC = 0.864344900642434f;

	float e = 0.01f * controls.envMod;
	float c = std::log(controls.cutoff / c0) / std::log(c1 / c0);
	if (controls.fishRange) {
		// The Devil Fish's env mod: from none at all, the 303's least near the middle, its most near three quarters,
		// and on up to about 2.5 times that
		c = std::clamp(c, 0.f, 1.f);
		envScaler = 2.5f * e * e * e * ((1.f - c) * (sLoF + sLoC) + c * (sHiF + sHiC));
		envOffset = oF * c + oC;
		return;
	}
	float sLo = sLoF * e + sLoC;
	float sHi = sHiF * e + sHiC;
	envScaler = (1.f - c) * sLo + c * sHi;
	envOffset = oF * c + oC;
}

float Open303::noteToFrequency(int32_t note) const {
	return 8.1757989156437073f * std::exp(0.057762265046662109f * ((float)note + pitchOffset));
}

void Open303::setDrive(float drive) {
	// Up to 30 dB into the clipper, evenly in dB. At 0 a plain note peaks near 0.4, barely touching the curve, and an
	// accent near 1.2. The level out undoes the gain while the clipper is soft, then levels off as it flattens, so the
	// pattern's level holds, and 3 dB goes on top over the knob.
	driveIn = 0.4f * std::pow(10.f, 1.5f * drive);
	driveOut = std::sqrt(1.f / (driveIn * driveIn) + 0.35f * 0.35f) * std::pow(10.f, 0.15f * drive);
}

/// Everything the shaper needs that goes by the drive, the muffler, the filter and the rate
void Open303::setShaper() {
	ShaperSetup& s = shaperSetup;
	const float limitWas = s.limit;
	s.driven = isPositive(controls.drive);
	s.muffled = controls.muffler != Muffler::OFF;
	s.hard = controls.muffler == Muffler::HARD;
	s.limit = s.hard ? 0.7f : 1.2f;
	shaperState.muffler = (int32_t)((float)shaperState.muffler * (limitWas / s.limit));
	const float perSample = 2.f * kPiF / oversampledRate();
	s.driveLow = fixed(250.f * perSample, 32);
	s.mufflerLow = fixed(200.f * perSample, 32);
	// Drive's tone lowpass closes from 12 kHz to 4 kHz as it goes up, to keep the fizz down
	s.tone = fixed(1.f - std::exp(-12000.f * std::pow(1.f / 3.f, controls.drive) * perSample), 31);
	s.biasOut = limiter<kShaperBits>(clipCurve.data() + (1 << (kClipMagnitude - 1)), kShaperBias);
	s.driveToMuffler = fixed(driveOut / s.limit, 32 + kShaperBits - (kShaperBits + 9));
	s.gainOut = s.muffled ? std::ldexp(s.limit, -kShaperBits) : std::ldexp(driveOut, -(kShaperBits + 9));
	const float gainIn = s.driven ? driveIn : 1.f / s.limit;
	withScale(controls.filterMode, [&](auto scale) {
		using Scale = decltype(scale);
		s.levelIn = std::ldexp(gainIn, kShaperBits + 32 - Scale::shapeUp - Scale::shapeUpAfter);
		// With filter FM the level is this one's by the ladder's output gain, which is in whole numbers too
		s.levelInFm = s.levelIn * (float)std::ldexp(Scale::output, -Scale::y + 32 - Scale::outputGain);
		const auto toWhole = (float)std::ldexp(1. / Scale::output, Scale::y + Scale::outputGain - 4);
		s.gainBase = (int32_t)(gainBase * toWhole);
		s.gainPerK = fixed(gainPerK * toWhole, 32);
	});
}

void Open303::setAccentState(bool accent) {
	accented = accent;
	accentGain = accent ? 0.01f * controls.accent : 0.f;
	// 303 V2: the sweep circuit takes nothing in below about a third of the accent's range, so the knob starts there
	accentReach = accent ? kAccentFloor + (1.f - kAccentFloor) * accentGain : 0.f;
	// Accented notes' filter decay is the ACC DECAY knob's: by default half the Decay knob's, 200 ms at its default,
	// as on a 303
	mainEnvCoeff = std::exp(-1.f / (0.001f * (accent ? controls.accentDecay : controls.decay) * kSampleRate));
	if (accent) {
		// The FAST and SLOW sweeps hold the accent level past the note, as the sweep circuit's capacitor does. FAST
		// kicks hard from rest, less with each accent close behind: it cools off over about a quarter second.
		sweepFatigue *= std::exp((float)sinceAccent * (-1.f / (0.25f * kSampleRate)));
		sinceAccent = 0;
		sweepAmount = 0.01f * controls.accent;
		sweepKickNow = (controls.sweepSpeed == SweepSpeed::FAST) ? 2.5f / (1.f + sweepFatigue) : 2.f;
		sweepFatigue = std::min(sweepFatigue + 1.f, 4.f);
	}
	ampReleaseCoeff = envelopeCoeff(accent ? 50.f : 1.f, kSampleRate);
	// The accent's jump in envelope, or a new note's, lands at once, as on Open303
	filterJump = true;
}

void Open303::clearFilters() {
	ladder.y1 = ladder.y2 = ladder.y3 = ladder.y4 = ladder.low = 0;
	inputLow = 0;
	outputState = {};
	decimatorState = {};
	declickState = {};
	shaperState = {};
	fmLast = 0.f;
}

void Open303::triggerNote(int32_t note, bool accent) {
	// Only start the filters afresh from silence, to avoid clicks. The oscillator runs free, as on a 303.
	if (!sounding) {
		clearFilters();
	}
	setAccentState(accent);
	// Devil Fish soft attack: plain notes fade in, accents stay instant
	if (!accent && controls.softAttack > 0.f) {
		attackRamp = 0.f;
		attackStep = 1.f / (0.001f * controls.softAttack * kSampleRate);
	}
	else {
		attackRamp = 1.f;
	}
	oscFreq = noteToFrequency(note);
	pitchSlew = oscFreq;
	pickPalm(false);
	mainEnv = 1.f / mainEnvCoeff;
	ampAttackPending = true;
	ampNoteOn = true;
	sounding = true;
}

void Open303::slideToNote(int32_t note, bool accent) {
	oscFreq = noteToFrequency(note);
	setAccentState(accent);
	pickPalm(true);
	sounding = true;
}

PLACE_SDRAM_TEXT void Open303::feelPalm() {
	// Accents poke through, by as much as the accent knob has them, and a slid note rings on
	const float lighter = (1.f - kPalmAccent * accentGain) * (palm.slid ? kPalmSlide : 1.f);
	palm.feel = isPositive(palm.weight) ? PalmFeel::of(palm.weight * lighter) : PalmFeel{};
}

PLACE_SDRAM_TEXT [[gnu::noinline]] void Open303::pickPalm(bool slide) {
	palm.slid = slide;
	palm.lifting = slide;
	feelPalm();
	if (!slide) {
		palm.level = 0.f;
		palm.dark = 0.f;
		palm.pluck = 1.f;
		palm.pull = palm.feel.weight * (1.f - palm.feel.pluck);
	}
}

/// Moves the palm on by the next n samples. Its level and its pull on the cutoff go in straight lines across them
PLACE_SDRAM_TEXT [[gnu::noinline]] Open303::PalmLines Open303::movePalm(int32_t n) {
	const auto samples = (float)n;
	const float perSample = 1.f / samples;
	PalmLines lines{.level = palmPow2(palm.level), .pull = palm.pull, .dark = palm.dark};
	if (palm.lifting) {
		palm.level += samples * kPalmLift;
		if (floatBits(palm.level) >= 0) {
			palm.level = 0.f;
			palm.lifting = false;
		}
	}
	else if (!isBelow(attackRamp, 1.f)) { // It only starts to die once it's swelled in
		palm.level = std::max(palm.level - samples * palm.feel.rate, kPalmFloor);
	}
	palm.pluck -= palm.pluck * (samples * PalmFeel::kPluckFade);
	const float pull = palm.feel.weight * (1.f - palm.feel.pluck * palm.pluck);
	const float dark = palm.level * palm.feel.weight * (PalmFeel::kDarkening * kPitchScale);
	const float some = samples * PalmFeel::kSmoothing;
	palm.pull += (pull - palm.pull) * some;
	palm.dark += (dark - palm.dark) * some;
	if (!isPositive(palm.weight) && isBelow(palm.pull, 0.001f)) {
		palm.pull = 0.f; // Off the string
	}
	lines.levelStep = (palmPow2(palm.level) - lines.level) * perSample;
	lines.pullStep = (palm.pull - lines.pull) * perSample;
	lines.darkStep = (palm.dark - lines.dark) * perSample;
	lines.dull = std::max(kPalmDull, std::log2(oscFreq) + kPalmDullOverNote) * kPitchScale;
	return lines;
}

void Open303::releaseNote() {
	if (numNotes == 0) {
		ampNoteOn = false;
	}
	else {
		// Slide back to the latest note still held
		oscFreq = noteToFrequency(currentNote);
	}
}

void Open303::noteOn(int32_t note, int32_t velocity) {
	if (velocity <= 0) {
		noteOff(note);
		return;
	}
	bool accent = velocity >= 100;
	if (numNotes == 0) {
		triggerNote(note, accent);
	}
	else {
		slideToNote(note, accent);
	}
	currentNote = note;

	// Newest first. When full, the oldest falls off the end.
	numNotes = std::min(numNotes + 1, kMaxNotes);
	for (int32_t i = numNotes - 1; i > 0; i--) {
		noteList[i] = noteList[i - 1];
	}
	noteList[0] = (int8_t)note;
}

void Open303::noteOff(int32_t note) {
	int32_t kept = 0;
	for (int32_t i = 0; i < numNotes; i++) {
		if (noteList[i] != note) {
			noteList[kept++] = noteList[i];
		}
	}
	if (kept == numNotes) {
		return; // Wasn't playing
	}
	numNotes = kept;
	if (numNotes != 0 && noteList[0] != currentNote) {
		pickPalm(true); // A pull-off sounds the string as a slide does
	}
	currentNote = numNotes ? noteList[0] : -1;
	releaseNote();
}

void Open303::allNotesOff() {
	numNotes = 0;
	currentNote = -1;
	ampNoteOn = false;
}

void Open303::reset() {
	allNotesOff();
	sounding = false;
	ampEnv = 0.f;
	lastAmp = 0.f;
	mainEnv = 0.f;
	rc2 = 0.f;
	phase = 0;
	clearFilters();
	attackRamp = 1.f;
	sweepFatigue = 0.f;
	sweepAmount = 0.f;
	palm.level = 0.f;
	palm.dark = 0.f;
	palm.pull = 0.f;
}

// The ladder

namespace {
/// The same number, worked out before what comes after it: the ladder is one long chain of sums that each wait for the
/// last, and the compiler would otherwise put the parts that could be done early into the chain
[[gnu::always_inline]] inline int32_t first(int32_t x) {
#if defined(__arm__)
	asm("" : "+r"(x));
#endif
	return x;
}

/// The four poles, each with the next one's load on it. y1 is held halved. bias comes off the input.
template <typename L>
[[gnu::always_inline]] inline void poles(L& s, int32_t y0, int32_t bias, int32_t b) {
	const int32_t to1 = first(s.y2 - (s.y1 << 1) - bias);
	const int32_t to2 = first(s.y3 - (s.y2 << 1));
	const int32_t to3 = first(s.y4 - (s.y3 << 1));
	s.y1 = mla(s.y1, b, y0 + to1);
	s.y2 = mla(s.y2, b, to2 + (s.y1 << 1));
	s.y3 = mla(s.y3, b, s.y2 + to3);
	s.y4 = mla(s.y4, b, s.y3 - (s.y4 << 1));
}

/// One pass round the ladder: the input in, and the pole the output is taken from out. special: with the high
/// resonance's extra feedback, and the safety limiter in the CLASSIC and LP18 loops, which are linear (with filter FM
/// as well, where the feedback could otherwise run away).
template <FilterMode mode, typename Special, typename L>
[[gnu::always_inline]] inline int32_t ladderStep(Special special, L& s, int32_t in, int32_t b, int32_t k,
                                                 int32_t lowCoeff, int32_t hot, const int32_t* clip) {
	using Scale = LadderScale<mode>;
	constexpr auto limit = [](double level, int32_t bits) consteval {
		return (int32_t)(level * (double)(1LL << (bits + 32 - 29)) + 0.5); // limiter<20>()'s 1.0 has 29
	};
	if constexpr (mode == FilterMode::DIRT) {
		// The classic ladder, with the input and the resonance meeting in a saturating stage, as at a diode ladder's
		// input pair. A plain note sits in the soft part of the curve, and loud resonance squashes and growls instead
		// of ringing clean. In units of 1.5, the clip is where the number itself is held, and the cubic x - x^3 / 3.
		const int32_t before = first(in + s.low);
		const int32_t bent = mul(s.y4 << 3, k);
		const int32_t feedback = bent - s.low;
		const int32_t x = saturate<Scale::feedback + 1>(before - bent) << 7;
		s.low = mla(s.low, feedback, lowCoeff);
		int32_t y0 = mul(x, 0x60000000 - (mul(x, x) << 3));
		if (special) {
			// The extra feedback goes round the saturating stage, so the whistle can't squash the note there
			y0 -= mul(limiter<20>(clip, mul(saturate<32 - Scale::hotShift>(feedback) << Scale::hotShift, hot)),
			          limit(Scale::hotLimit, Scale::y));
		}
		poles(s, y0, kDirtBiasOut, b);
		return s.y4;
	}
	else if constexpr (mode == FilterMode::CLASSIC) {
		int32_t feedback = mul(s.y4 << 3, k) - s.low;
		s.low = mla(s.low, feedback, lowCoeff);
		if (special) {
			feedback += mul(limiter<20>(clip, mul(saturate<32 - Scale::hotShift>(feedback) << Scale::hotShift, hot)),
			                limit(Scale::hotLimit, Scale::feedback));
		}
		int32_t y0 = in - feedback;
		if (special) {
			y0 = mul(limiter<20>(clip, y0), limit(2., Scale::y));
		}
		else {
			y0 = saturate<32 - (Scale::y - Scale::feedback)>(y0) << (Scale::y - Scale::feedback);
		}
		poles(s, y0, 0, b);
		return s.y4;
	}
	else {
		int32_t feedback = mul(s.y4 << 2, k) - s.low;
		s.low = mla(s.low, feedback, lowCoeff);
		if (special) {
			feedback += mul(limiter<20>(clip, mul(saturate<32 - Scale::hotShift>(feedback) << Scale::hotShift, hot)),
			                limit(Scale::hotLimit, Scale::feedback));
		}
		int32_t y0 = in - feedback;
		if (special) {
			y0 = mul(limiter<20>(clip, y0 >> 1), limit(0.25, Scale::y));
		}
		else {
			y0 = saturate<32 - 1 - (Scale::y - Scale::feedback)>(y0) << (Scale::y - Scale::feedback);
		}
		s.y1 = mla(s.y1, b, (y0 - s.y1) << 1);
		s.y2 = mla(s.y2, b, (s.y1 - s.y2) << 1);
		s.y3 = mla(s.y3, b, (s.y2 - s.y3) << 1);
		s.y4 = mla(s.y4, b, (s.y3 - s.y4) << 1);
		return s.y3;
	}
}

[[gnu::always_inline]] inline int32_t within(int32_t x, int32_t lowest, int32_t highest) {
	return std::min(std::max(x, lowest), highest);
}
} // namespace

/// The ladder over n output samples. Its coefficients are worked out for the last of every four and glide there from
/// the last ones, or from the first sample's if it's to jump. kEnds gets the k at the start and after every four.
template <FilterMode mode, int32_t oversampling, typename Special>
[[gnu::noinline]] void Open303::runLadder(Special special, Ladder& state, LadderSetup const& setup,
                                          const int32_t* pitch, const int32_t* in, int32_t* out, int32_t* kEnds,
                                          int32_t n, bool jump) {
	Ladder s = state;
	const Coefficients* const table = coefficients[mode == FilterMode::LP18];
	const int32_t* const clip = clipCurve.data() + (1 << (kClipMagnitude - 1));
	const int32_t lowCoeff = setup.lowCoeff;
	const int32_t hot = setup.hot;
	*kEnds++ = s.k;
	while (n > 0) {
		const int32_t now = std::min(n, kControlInterval);
		Coefficients to = coefficientsAt(table, pitch[now - 1]);
		to.k = mul(to.k, setup.resonance);
		int32_t bStep = to.b - s.b;
		int32_t kStep = to.k - s.k;
		if (jump) [[unlikely]] {
			Coefficients from = coefficientsAt(table, pitch[0]);
			from.k = mul(from.k, setup.resonance);
			// The first sample lands on it. The step before that may be out of range, but only for as long as it takes
			// to be added back on; the output's gain has it held.
			const int32_t steps = std::max<int32_t>(now - 1, 1);
			bStep = (to.b - from.b) / steps;
			kStep = (to.k - from.k) / steps;
			s.b = (int32_t)((uint32_t)from.b - (uint32_t)bStep);
			s.k = (int32_t)((uint32_t)from.k - (uint32_t)kStep);
			kEnds[-1] = (int32_t)std::clamp<int64_t>((int64_t)from.k - kStep, 0, INT32_MAX);
			jump = false;
		}
		else if (now == kControlInterval) [[likely]] {
			bStep >>= 2;
			kStep >>= 2;
		}
		else {
			bStep /= now;
			kStep /= now;
		}
		for (int32_t i = 0; i < now; i++) {
			s.b = (int32_t)((uint32_t)s.b + (uint32_t)bStep);
			s.k = (int32_t)((uint32_t)s.k + (uint32_t)kStep);
#pragma GCC unroll 2
			for (int32_t j = 0; j < oversampling; j++) {
				*out++ = ladderStep<mode>(special, s, *in++, s.b, s.k, lowCoeff, hot, clip);
			}
		}
		s.b = to.b;
		s.k = to.k;
		*kEnds++ = to.k;
		pitch += now;
		n -= now;
	}
	state = s;
}

// What comes after the ladder

namespace {
/// How far the ladder's output goes up on its way into Shaper, and how far after the level's been put on
struct ShapeShifts {
	int32_t up, after;
};
[[gnu::always_inline]] constexpr ShapeShifts shapeShifts(FilterMode mode) {
	switch (mode) {
	case FilterMode::CLASSIC:
		return {LadderScale<FilterMode::CLASSIC>::shapeUp, LadderScale<FilterMode::CLASSIC>::shapeUpAfter};
	case FilterMode::LP18:
		return {LadderScale<FilterMode::LP18>::shapeUp, LadderScale<FilterMode::LP18>::shapeUpAfter};
	default:
		return {LadderScale<FilterMode::DIRT>::shapeUp, LadderScale<FilterMode::DIRT>::shapeUpAfter};
	}
}

/// Drive and the muffler, after the VCA: a sample at a time at the ladder's rate, so they don't alias, in whole
/// numbers. What comes in has 19 bits below the point, in units of the muffler's limit if drive is off.
struct Shaper {
	ShaperSetup setup;
	ShaperState state;
	const int32_t* clip;

	/// Drive: an overdrive pedal after the filter. The lows are cut 6 dB on the way into the clipper and put back after
	/// it, so the bass stays full but doesn't turn to mush, and accents, louder, bite first. A plain note peaks near 1
	/// and an accent near 3. The clipper is a tanh-like soft clip with an offset for even harmonics (the offset's DC is
	/// taken back out, so silence stays silent). It comes out with 28 bits.
	[[gnu::always_inline]] int32_t drive(int32_t x) {
		state.lowIn = mla(state.lowIn, x - state.lowIn, setup.driveLow);
		x = limiter<kShaperBits>(clip, x - (state.lowIn >> 1) + kShaperBias);
		x += (state.lowOut >> 1) - setup.biasOut;
		state.lowOut = mla(state.lowOut, x - state.lowOut, setup.driveLow);
		state.tone = mla(state.tone, (x - state.tone) << 1, setup.tone);
		return state.tone;
	}

	/// 303 V2: the output's coupling, as couplingSets has it
	[[gnu::always_inline]] int32_t couple(int32_t x) {
		state.coupling = mla(state.coupling, x - state.coupling, setup.couplingLow);
		state.bite = mla(state.bite, x - state.bite, setup.biteLow);
		return mla(x - state.coupling, (x - state.bite) << 3, setup.bite);
	}

	/// The muffler's clipper, on what's left above its bass split: the bass goes round it. A plain note's top end peaks
	/// near 0.9 and an accent's near 2.8: SOFT rounds off from about 0.6, so it barely touches plain notes and squashes
	/// accents, and HARD squares off at 0.7 for the buzz.
	template <bool hard>
	[[gnu::always_inline]] int32_t muffle(int32_t x) {
		state.muffler = mla(state.muffler, x - state.muffler, setup.mufflerLow);
		x -= state.muffler;
		return state.muffler + (hard ? saturate<kShaperBits + 1>(x) : limiter<kShaperBits>(clip, x) >> 9);
	}

	/// Whichever are on
	[[gnu::always_inline]] int32_t operator()(int32_t x) {
		if (setup.coupled) {
			x = couple(x);
		}
		if (setup.driven) {
			x = drive(x);
		}
		if (setup.muffled) {
			if (setup.driven) {
				x = mul(x, setup.driveToMuffler);
			}
			x = setup.hard ? muffle<true>(x) : muffle<false>(x);
		}
		return x;
	}
};

/// Each sample's share of the way from one k to the next, for a block of this many (up to four)
[[gnu::always_inline]] inline float32x4_t shares(int32_t n) {
	const float32x4_t oneToFour = {1.f, 2.f, 3.f, 4.f};
	constexpr std::array<float, 5> kShare{0.f, 1.f, 1.f / 2.f, 1.f / 3.f, 1.f / 4.f};
	return vmulq_n_f32(oneToFour, kShare[std::min<int32_t>(n, 4)]);
}

/// The decimator, a pair of samples in, the earlier first, and one out, as two floats to be summed
struct DecimatorState {
	float32x4_t earlier, later;
	[[gnu::always_inline]] float32x2_t operator()(float32x2_t x) {
		const float32x4_t sum = vaddq_f32(earlier, later);
		step(x);
		return vmla_f32(vpadd_f32(vget_low_f32(sum), vget_high_f32(sum)), vld1_f32(kDecimator.direct.data()), x);
	}
	[[gnu::always_inline]] void step(float32x2_t x) {
		earlier = vmlaq_f32(vmulq_lane_f32(vld1q_f32(kDecimator.inToPole.data()), x, 0), earlier,
		                    vld1q_f32(kDecimator.pole.data()));
		later = vmlaq_f32(vmulq_lane_f32(vld1q_f32(kDecimator.inToPole.data() + 4), x, 1), later,
		                  vld1q_f32(kDecimator.pole.data() + 4));
	}
};

/// The decimator and the output's filters for one output sample: for filter FM, which needs each before the next, and
/// for what's left over from a run of fours
template <int32_t oversampling>
struct OneSample {
	DecimatorState decimator;
	float32x4_t filters;
	OutputFilters const& f;

	/// What they bring to the next sample, which can be worked out before it comes
	float32x2_t ahead, decimatorAhead;
	[[gnu::always_inline]] void lookAhead() {
		const float32x4_t fromState = vmulq_f32(filters, vld1q_f32(f.stateToOut1.data()));
		ahead = vpadd_f32(vget_low_f32(fromState), vget_high_f32(fromState));
		ahead = vpadd_f32(ahead, ahead);
		if constexpr (oversampling == 2) {
			const float32x4_t sum = vaddq_f32(decimator.earlier, decimator.later);
			decimatorAhead = vpadd_f32(vget_low_f32(sum), vget_high_f32(sum));
			decimatorAhead = vpadd_f32(decimatorAhead, decimatorAhead);
		}
	}

	/// x: the sample, or the pair of them
	[[gnu::always_inline]] float32x2_t operator()(float32x2_t x) {
		if constexpr (oversampling == 2) {
			const float32x2_t direct = vmul_f32(vld1_f32(kDecimator.direct.data()), x);
			decimator.step(x);
			x = vadd_f32(vpadd_f32(direct, direct), decimatorAhead);
		}
		const float32x2_t out = vmla_f32(ahead, x, vld1_dup_f32(&f.inToOut1));
		float32x4_t next = vmulq_lane_f32(vld1q_f32(f.stateToState1[0].data()), vget_low_f32(filters), 0);
		next = vmlaq_lane_f32(next, vld1q_f32(f.stateToState1[1].data()), vget_low_f32(filters), 1);
		next = vmlaq_lane_f32(next, vld1q_f32(f.stateToState1[2].data()), vget_high_f32(filters), 0);
		next = vmlaq_lane_f32(next, vld1q_f32(f.stateToState1[3].data()), vget_high_f32(filters), 1);
		filters = vmlaq_lane_f32(next, vld1q_f32(f.inToState1.data()), x, 0);
		lookAhead();
		return out;
	}
};
/// Onto what's there
[[gnu::always_inline]] inline void addTo(int32_t* buffer, float32x2_t x) {
	vst1_lane_s32(buffer, vadd_s32(vld1_dup_s32(buffer), vcvt_s32_f32(x)), 0);
}
} // namespace

/// Drive and the muffler over a stretch of the ladder's output, with the ladder's gain and the VCA put on first
template <int32_t oversampling>
[[gnu::noinline]] void Open303::shape(int32_t* y, const float* amp, const int32_t* kEnds, int32_t n) {
	alignas(16) std::array<int32_t, kStretch * oversampling> levels;
	const float32x2_t scale = vdup_n_f32(shaperSetup.levelIn);
	const float32x4_t base = vdupq_n_f32(gainBase);
	const float32x2_t perK = vdup_n_f32(gainPerK);
	for (int32_t i = 0; i < n; i += 4) {
		const float32x2_t k = vcvt_f32_s32(vld1_s32(kEnds + (i >> 2)));
		const float32x4_t kNow =
		    vmlaq_lane_f32(vdupq_lane_f32(k, 0), shares(n - i), vsub_f32(vdup_lane_f32(k, 1), k), 0);
		const float32x4_t level = vmulq_f32(vmlaq_lane_f32(base, kNow, perK, 0), vld1q_f32(amp + i));
		const int32x4_t whole = vcvtq_s32_f32(vmulq_lane_f32(level, scale, 0));
		if constexpr (oversampling == 2) {
			const int32x4x2_t each = vzipq_s32(whole, whole);
			vst1q_s32(levels.data() + 2 * i, each.val[0]);
			vst1q_s32(levels.data() + 2 * i + 4, each.val[1]);
		}
		else {
			vst1q_s32(levels.data() + i, whole);
		}
	}

	Shaper shaper{shaperSetup, shaperState, clipCurve.data() + (1 << (kClipMagnitude - 1))};
	const auto [up, after] = shapeShifts(controls.filterMode);
	const int32_t* const end = levels.data() + n * oversampling;
	const int32_t* level = levels.data();
	int32_t* at = y;
	if (shaper.setup.coupled) {
		do {
			*at = shaper.couple(mul(*at << up, *level++) << after);
			at++;
		} while (level != end);
		if (shaper.setup.driven) {
			const int32_t* const last = at;
			at = y;
			do {
				*at = shaper.drive(*at);
				at++;
			} while (at != last);
		}
	}
	else if (shaper.setup.driven) {
		do {
			*at = shaper.drive(mul(*at << up, *level++) << after);
			at++;
		} while (level != end);
	}
	else {
		do {
			*at = mul(*at << up, *level++) << after;
			at++;
		} while (level != end);
	}
	if (shaper.setup.muffled) {
		const int32_t* const last = at;
		auto muffle = [&](auto hard) __attribute__((always_inline)) {
			at = y;
			do {
				const int32_t x = shaper.setup.driven ? mul(*at, shaper.setup.driveToMuffler) : *at;
				*at++ = shaper.muffle<hard.value>(x);
			} while (at != last);
		};
		if (shaper.setup.hard) {
			muffle(std::true_type{});
		}
		else {
			muffle(std::false_type{});
		}
	}
	shaperState = shaper.state;
}

/// The gain, the decimator, the output's filters and the VCA
template <int32_t oversampling>
[[gnu::noinline]] void Open303::output(const int32_t* in, const float* amp, const int32_t* kEnds, float gainBase,
                                       float gainPerK, int32_t* buffer, int32_t n, float gain) {
	OutputFilters const& f = outputFiltersNow();
	OneSample<oversampling> one{
	    {vld1q_f32(decimatorState.data()), vld1q_f32(decimatorState.data() + 4)}, vld1q_f32(outputState.data()), f};
	alignas(16) std::array<float, (kStretch + 4) * oversampling> x;
	const int32_t fours = n & ~3;
	const float32x4_t base = vdupq_n_f32(gainBase);
	const float32x2_t perK = vdup_n_f32(gainPerK);

	for (int32_t i = 0; i < n; i += 4) {
		// The ladder's output gain goes by its k, and glides with it
		const float32x2_t k = vcvt_f32_s32(vld1_s32(kEnds + (i >> 2)));
		const float32x4_t kNow =
		    vmlaq_lane_f32(vdupq_lane_f32(k, 0), shares(n - i), vsub_f32(vdup_lane_f32(k, 1), k), 0);
		const float32x4_t level = vmlaq_lane_f32(base, kNow, perK, 0);
		if constexpr (oversampling == 2) {
			const float32x4x2_t each = vzipq_f32(level, level);
			vst1q_f32(x.data() + 2 * i, vmulq_f32(vcvtq_f32_s32(vld1q_s32(in + 2 * i)), each.val[0]));
			vst1q_f32(x.data() + 2 * i + 4, vmulq_f32(vcvtq_f32_s32(vld1q_s32(in + 2 * i + 4)), each.val[1]));
		}
		else {
			vst1q_f32(x.data() + i, vmulq_f32(vcvtq_f32_s32(vld1q_s32(in + i)), level));
		}
	}

	if constexpr (oversampling == 2) {
		for (int32_t i = 0; i < fours; i += 4) {
			const float* pair = x.data() + 2 * i;
			const float32x2_t a = one.decimator(vld1_f32(pair));
			const float32x2_t b = one.decimator(vld1_f32(pair + 2));
			const float32x2_t c = one.decimator(vld1_f32(pair + 4));
			const float32x2_t d = one.decimator(vld1_f32(pair + 6));
			vst1q_f32(x.data() + i, vcombine_f32(vpadd_f32(a, b), vpadd_f32(c, d)));
		}
	}

	// Allpass, highpass and notch, then the VCA
	float32x2_t last = vdup_n_f32(fmLast);
	const float32x2_t gains = vdup_n_f32(gain);
	for (int32_t i = 0; i < fours; i += 4) {
		const float32x4_t v = vld1q_f32(x.data() + i);
		const float32x4_t s = one.filters;
		float32x4_t out = vmulq_lane_f32(vld1q_f32(f.stateToOut[0].data()), vget_low_f32(s), 0);
		float32x4_t next = vmulq_lane_f32(vld1q_f32(f.stateToState[0].data()), vget_low_f32(s), 0);
		out = vmlaq_lane_f32(out, vld1q_f32(f.stateToOut[1].data()), vget_low_f32(s), 1);
		next = vmlaq_lane_f32(next, vld1q_f32(f.stateToState[1].data()), vget_low_f32(s), 1);
		out = vmlaq_lane_f32(out, vld1q_f32(f.stateToOut[2].data()), vget_high_f32(s), 0);
		next = vmlaq_lane_f32(next, vld1q_f32(f.stateToState[2].data()), vget_high_f32(s), 0);
		out = vmlaq_lane_f32(out, vld1q_f32(f.stateToOut[3].data()), vget_high_f32(s), 1);
		next = vmlaq_lane_f32(next, vld1q_f32(f.stateToState[3].data()), vget_high_f32(s), 1);
		out = vmlaq_lane_f32(out, vld1q_f32(f.inToOut[0].data()), vget_low_f32(v), 0);
		next = vmlaq_lane_f32(next, vld1q_f32(f.inToState[0].data()), vget_low_f32(v), 0);
		out = vmlaq_lane_f32(out, vld1q_f32(f.inToOut[1].data()), vget_low_f32(v), 1);
		next = vmlaq_lane_f32(next, vld1q_f32(f.inToState[1].data()), vget_low_f32(v), 1);
		out = vmlaq_lane_f32(out, vld1q_f32(f.inToOut[2].data()), vget_high_f32(v), 0);
		next = vmlaq_lane_f32(next, vld1q_f32(f.inToState[2].data()), vget_high_f32(v), 0);
		out = vmlaq_lane_f32(out, vld1q_f32(f.inToOut[3].data()), vget_high_f32(v), 1);
		one.filters = vmlaq_lane_f32(next, vld1q_f32(f.inToState[3].data()), vget_high_f32(v), 1);
		out = vmulq_f32(out, vld1q_f32(amp + i));
		last = vget_high_f32(out);
		const int32x4_t whole = vcvtq_s32_f32(vmulq_lane_f32(out, gains, 0));
		vst1q_s32(buffer + i, vaddq_s32(vld1q_s32(buffer + i), whole));
	}

	if (fours != n) [[unlikely]] {
		one.lookAhead();
		for (int32_t i = fours; i < n; i++) {
			const float* at = x.data() + ((oversampling == 2) ? fours * 2 + (i - fours) * 2 : i);
			last = vmul_f32(one((oversampling == 2) ? vld1_f32(at) : vld1_dup_f32(at)), vld1_dup_f32(amp + i));
			last = vdup_lane_f32(last, 0);
			addTo(buffer + i, vmul_f32(last, gains));
		}
	}
	vst1_lane_f32(&fmLast, last, 1);
	vst1q_f32(decimatorState.data(), one.decimator.earlier);
	vst1q_f32(decimatorState.data() + 4, one.decimator.later);
	vst1q_f32(outputState.data(), one.filters);
}

/// The ladder and everything after it, a sample at a time, with the filter FM: the VCA's output into the cutoff, at
/// audio rate
template <int32_t oversampling, typename Mode, typename Shaped>
[[gnu::noinline]] void Open303::runWithFm(Mode mode, Shaped isShaped, const float* amp, const int32_t* pitch,
                                          const int32_t* in, int32_t* buffer, int32_t n, float gain) {
	OneSample<oversampling> one{{vld1q_f32(decimatorState.data()), vld1q_f32(decimatorState.data() + 4)},
	                            vld1q_f32(outputState.data()),
	                            outputFiltersNow()};
	const Coefficients* const table = coefficients[mode == FilterMode::LP18];
	const int32_t* const clip = clipCurve.data() + (1 << (kClipMagnitude - 1));
	const LadderSetup setup = ladderSetup;
	Ladder s = ladder;
	auto step = [&](int32_t x, int32_t b, int32_t k) __attribute__((always_inline)) {
		constexpr std::true_type special;
		if (mode == FilterMode::DIRT) {
			return ladderStep<FilterMode::DIRT>(special, s, x, b, k, setup.lowCoeff, setup.hot, clip);
		}
		if (mode == FilterMode::CLASSIC) {
			return ladderStep<FilterMode::CLASSIC>(special, s, x, b, k, setup.lowCoeff, setup.hot, clip);
		}
		return ladderStep<FilterMode::LP18>(special, s, x, b, k, setup.lowCoeff, setup.hot, clip);
	};
	Shaper shaper{shaperSetup, shaperState, clip};
	const ShapeShifts shifts = shapeShifts(mode);
	alignas(16) std::array<int32_t, kStretch> levels;
	if (isShaped) {
		// The VCA comes before the shaper, which is in whole numbers
		const float32x2_t scale = vdup_n_f32(shaper.setup.levelInFm);
		for (int32_t i = 0; i < n; i += 4) {
			vst1q_s32(levels.data() + i, vcvtq_s32_f32(vmulq_lane_f32(vld1q_f32(amp + i), scale, 0)));
		}
	}
	const float32x2_t base = vdup_n_f32(isShaped ? shaper.setup.gainOut : gainBase);
	const float32x2_t perK = vdup_n_f32(gainPerK);
	const float32x2_t gains = vdup_n_f32(gain);
	const float32x2_t depth = vdup_n_f32(controls.filterFm * kPitchScale);
	float32x2_t last = vdup_n_f32(fmLast);
	one.lookAhead();
	for (int32_t i = 0; i < n; i++) {
		// At most 8 octaves either way
		const int32_t swing = saturate<25>(vget_lane_s32(vcvt_s32_f32(vmul_f32(last, depth)), 0));
		static_assert(kPitchScale == (float)(1 << (24 - 3)));
		const Coefficients c = coefficientsAt(table, within(pitch[i] + swing, setup.lowest, setup.highest));
		const int32_t k = mul(c.k, setup.resonance);
		int32_t level = 0;
		if (isShaped) {
			level = mul(mla(shaper.setup.gainBase, k, shaper.setup.gainPerK) << 4, levels[i]);
		}
		auto sample = [&]() __attribute__((always_inline)) {
			int32_t y = step(*in++, c.b, k);
			if (isShaped) {
				y = shaper(mul(y << shifts.up, level) << shifts.after);
			}
			return y;
		};
		int32x2_t y = vdup_n_s32(sample());
		if constexpr (oversampling == 2) {
			const int32_t later = sample();
			y = vset_lane_s32(later, y, 1);
		}
		const float32x2_t outGain = isShaped ? base : vmla_f32(base, perK, vcvt_f32_s32(vdup_n_s32(k)));
		last = one(vmul_f32(vcvt_f32_s32(y), outGain));
		if (!isShaped) {
			last = vmul_f32(last, vld1_dup_f32(amp + i));
		}
		addTo(buffer + i, vmul_f32(last, gains));
		s.b = c.b;
		s.k = k;
	}
	vst1_lane_f32(&fmLast, last, 0);
	vst1q_f32(decimatorState.data(), one.decimator.earlier);
	vst1q_f32(decimatorState.data() + 4, one.decimator.later);
	vst1q_f32(outputState.data(), one.filters);
	shaperState = shaper.state;
	ladder = s;
}

// What comes before it

/// The amplitude, with the declicker on it, and the ladder's cutoff as a table position, for each of n samples (and up
/// to the next four)
[[gnu::noinline]] void Open303::envelopes(int32_t n, Glide const& glide, float* amp, int32_t* pitch) {
	// Each envelope is an exponential, so four samples of it are its value times four powers, kept until they change
	if (floatBits(mainEnvCoeff) != floatBits(mainPowerOf)) [[unlikely]] {
		mainPowerOf = mainEnvCoeff;
		float power = 1.f;
		float sweep = 0.f;
		for (int32_t i = 0; i < 4; i++) {
			mainPowers[i] = power *= mainEnvCoeff;
			sweepOfMain[i] = sweep = sweepCoeffs.normal * sweep + (1.f - sweepCoeffs.normal) * power;
		}
	}
	const float ampCoeff = ampNoteOn ? ampDecayCoeff : ampReleaseCoeff;
	if (floatBits(ampCoeff) != floatBits(ampPowerOf)) [[unlikely]] {
		ampPowerOf = ampCoeff;
		float power = 1.f;
		for (float& p : ampPowers) {
			p = power *= 1.f - ampCoeff;
		}
	}
	const float target = ampNoteOn ? controls.ampSustain : 0.f;
	if (ampAttackPending) {
		// Jumps to 1 on the first sample
		ampEnv = target + (1.f - target) / ampPowers[0];
		ampAttackPending = false;
	}

	// Devil Fish. The accent sweep: off, Open303's (NORMAL), or a charge that outlasts the note (FAST, SLOW).
	const bool accentOn = isPositive(accentGain);
	const bool sweepHeld = controls.accentSweep && controls.sweepSpeed != SweepSpeed::NORMAL;
	const bool v2 = controls.v2;
	const bool sweepCircuit = v2 && controls.accentSweep && !sweepHeld;
	const bool sweepNormal = !v2 && controls.accentSweep && !sweepHeld;
	const float32x4_t sweepPowers = sweepNormal ? vld1q_f32(sweepCoeffs.normalPowers.data()) : vdupq_n_f32(1.f);
	const float32x4_t fromMain = (sweepNormal && accentOn) ? vld1q_f32(sweepOfMain.data()) : vdupq_n_f32(0.f);
	// The VCA: the main envelope lifts it, and more on an accent while the sweep circuit is in
	const float vcaEnvelope = ampNoteOn ? 0.45f + (controls.accentSweep ? 4.f * accentGain : 0.f) : 0.f;
	const float32x4_t vca = vdupq_n_f32(vcaEnvelope);

	// The cutoff in octaves: the knob's, the main envelope's and, on accents, its smoothed copy's. In table positions.
	const float rateOctaves = (oversampling_ == 2) ? 16.4284908f : 15.4284908f; // log2 of the ladder's rate
	const float base = glide.from - rateOctaves - (float)kLowestPitch - envScaler * envOffset;
	const float32x4_t oneToFour = {1.f, 2.f, 3.f, 4.f};
	const float32x4_t start = vdupq_n_f32(base * kPitchScale);
	const float32x4_t mainOctaves = vdupq_n_f32(envScaler * kPitchScale);
	const float32x4_t sweepOctaves = vdupq_n_f32((sweepHeld      ? sweepAmount
	                                              : sweepNormal  ? accentGain
	                                              : sweepCircuit ? 11.92f
	                                                             : 0.f)
	                                             * kPitchScale);
	// Filter FM has its own say after this, so they're held to the table there
	const bool fmOn = !isZero(controls.filterFm);
	const int32x4_t lowest = vdupq_n_s32(fmOn ? INT32_MIN : ladderSetup.lowest);
	const int32x4_t highest = vdupq_n_s32(fmOn ? INT32_MAX : ladderSetup.highest);

	const bool gliding = !isZero(glide.perSample);

	// Filter tracking, from the note through the slide, centred on C2 as on the Devil Fish's bottom octave
	const bool tracking = !isZero(controls.tracking);
	float slew = pitchSlew;

	const float32x4_t mainPow = vld1q_f32(mainPowers.data());
	const float32x4_t ampPow = vld1q_f32(ampPowers.data());
	const float32x4_t targets = vdupq_n_f32(target);
	float32x2_t mainNow = vdup_n_f32(mainEnv); // These three are in the top lane
	float32x2_t away = vdup_n_f32(ampEnv - target);
	float32x2_t sweepNow = vdup_n_f32(rc2);
	float32x2_t state = vld1_f32(declickState.data());
	float charge = rc2; // 303 V2's

	const bool palming = palmed();
	PalmLines palmLines;
	if (palming) [[unlikely]] {
		palmLines = movePalm(n);
		palmLines.dull -= (rateOctaves + (float)kLowestPitch) * kPitchScale;
	}

	// Most of the time none of these is on, and the loop below is one straight line
	const bool more = gliding || sweepHeld || tracking || isBelow(attackRamp, 1.f);

	for (int32_t i = 0; i < n; i += 4) {
		const float32x4_t main = vmulq_lane_f32(mainPow, mainNow, 1);
		const float32x4_t fall = vmulq_lane_f32(ampPow, away, 1);
		float32x4_t octaves = vmlaq_f32(start, main, mainOctaves);
		float32x4_t level = vmlaq_f32(vaddq_f32(targets, fall), main, vca);
		float32x4_t sweep = vmlaq_lane_f32(vmulq_lane_f32(sweepPowers, sweepNow, 1), fromMain, mainNow, 1);
		if (more) [[unlikely]] {
			const int32_t now = std::min<int32_t>(n - i, 4);
			if (gliding) {
				const float32x4_t way =
				    vmulq_n_f32(vaddq_f32(vdupq_n_f32((float)(glide.done + i)), oneToFour), glide.perSample);
				octaves = vmlaq_f32(octaves, way, vmlaq_n_f32(vdupq_n_f32(glide.linear), way, glide.square));
			}
			if (sweepHeld) {
				// Below the target: charging
				const bool fast = controls.sweepSpeed == SweepSpeed::FAST;
				const float up = fast ? sweepCoeffs.upFast : sweepCoeffs.upSlow;
				const float down = fast ? sweepCoeffs.downFast : sweepCoeffs.downSlow;
				std::array<float, 4> each;
				vst1q_f32(each.data(), main);
				float charge = vget_lane_f32(sweepNow, 1);
				for (float& e : each) {
					const float to = accentOn ? sweepKickNow * e : 0.f;
					const float from = charge - to;
					charge = to + ((floatBits(from) < 0) ? up : down) * from;
					e = charge;
				}
				sweep = vld1q_f32(each.data());
			}
			if (tracking) {
				if (floatBits(slew) != floatBits(trackPitchOf)) {
					trackPitchOf = slew;
					trackPitch = std::log2(slew * (1.f / 65.406f));
				}
				octaves = vaddq_f32(octaves, vdupq_n_f32(controls.tracking * trackPitch * kPitchScale));
				for (int32_t k = 0; k < now; k++) {
					slew = oscFreq + pitchSlewCoeff * (slew - oscFreq);
				}
			}
			if (isBelow(attackRamp, 1.f)) {
				// The soft attack
				const float32x4_t ramp = vmlaq_n_f32(vdupq_n_f32(attackRamp), oneToFour, attackStep);
				level = vmulq_f32(level, vminq_f32(ramp, vdupq_n_f32(1.f)));
				attackRamp = std::min(1.f, attackRamp + (float)now * attackStep);
			}
		}
		if (v2) {
			level = vmulq_n_f32(level, makeUp);
			if (sweepCircuit) {
				// The accent's envelope charges a capacitor, which takes longer than a note to empty: accents close
				// together climb, and the notes after them open too. It moves slowly enough to do once for the four.
				const auto now = (float)std::min<int32_t>(n - i, 4);
				const float32x4_t over = vmaxq_f32(
				    vsubq_f32(vmulq_n_f32(main, accentReach), vdupq_n_f32(kAccentFloor + charge)), vdupq_n_f32(0.f));
				sweep = vmlaq_n_f32(vdupq_n_f32(charge), over, sweepThrough);
				charge += now * (sweepCharge * vgetq_lane_f32(over, 3) - sweepDrain * charge);
			}
		}
		octaves = vmlaq_f32(octaves, sweep, sweepOctaves);
		if (palming) [[unlikely]] {
			const float32x4_t at = vaddq_f32(vdupq_n_f32((float)i), oneToFour);
			level = vmulq_f32(level, vmlaq_n_f32(vdupq_n_f32(palmLines.level), at, palmLines.levelStep));
			const float32x4_t above = vmaxq_f32(vsubq_f32(octaves, vdupq_n_f32(palmLines.dull)), vdupq_n_f32(0.f));
			octaves = vmlsq_f32(octaves, above, vmlaq_n_f32(vdupq_n_f32(palmLines.pull), at, palmLines.pullStep));
			octaves = vaddq_f32(octaves, vmlaq_n_f32(vdupq_n_f32(palmLines.dark), at, palmLines.darkStep));
		}
		vst1q_s32(pitch + i, vminq_s32(vmaxq_s32(vcvtq_s32_f32(octaves), lowest), highest));

		float32x2_t next = vmul_lane_f32(vld1_f32(declicker.stateToState[0].data()), state, 0);
		next = vmla_lane_f32(next, vld1_f32(declicker.stateToState[1].data()), state, 1);
		next = vmla_lane_f32(next, vld1_f32(declicker.inToState[0].data()), vget_low_f32(level), 0);
		next = vmla_lane_f32(next, vld1_f32(declicker.inToState[1].data()), vget_low_f32(level), 1);
		next = vmla_lane_f32(next, vld1_f32(declicker.inToState[2].data()), vget_high_f32(level), 0);
		next = vmla_lane_f32(next, vld1_f32(declicker.inToState[3].data()), vget_high_f32(level), 1);
		float32x4_t out = vmulq_lane_f32(vld1q_f32(declicker.stateToOut[0].data()), state, 0);
		out = vmlaq_lane_f32(out, vld1q_f32(declicker.stateToOut[1].data()), state, 1);
		out = vmlaq_lane_f32(out, vld1q_f32(declicker.inToOut[0].data()), vget_low_f32(level), 0);
		out = vmlaq_lane_f32(out, vld1q_f32(declicker.inToOut[1].data()), vget_low_f32(level), 1);
		out = vmlaq_lane_f32(out, vld1q_f32(declicker.inToOut[2].data()), vget_high_f32(level), 0);
		out = vmlaq_lane_f32(out, vld1q_f32(declicker.inToOut[3].data()), vget_high_f32(level), 1);
		vst1q_f32(amp + i, out);

		if (n - i >= 4) [[likely]] {
			state = next;
			mainNow = vget_high_f32(main);
			away = vget_high_f32(fall);
			sweepNow = vget_high_f32(sweep);
		}
		else {
			// Cut short, to three or fewer: everything as it was at the last of them
			const int32_t at = n - i - 1;
			auto pick = [at](float32x4_t from) {
				std::array<float, 4> each;
				vst1q_f32(each.data(), from);
				return vdup_n_f32(each[at]);
			};
			mainNow = pick(main);
			away = pick(fall);
			sweepNow = pick(sweep);
			std::array<float, 4> in;
			std::array<float, 2> s;
			vst1q_f32(in.data(), level);
			vst1_f32(s.data(), state);
			for (int32_t k = 0; k <= at; k++) {
				declicker.one(in[k], s[0], s[1]);
			}
			state = vld1_f32(s.data());
		}
	}
	vst1_lane_f32(&mainEnv, mainNow, 1);
	if (sweepCircuit) {
		rc2 = charge;
	}
	else {
		vst1_lane_f32(&rc2, sweepNow, 1);
	}
	vst1_f32(declickState.data(), state);
	vst1_lane_f32(&ampEnv, vadd_f32(away, vdup_n_f32(target)), 1);
	lastAmp = amp[n - 1];
}

namespace {
/// A wave, or two of them mixed, through the input's highpass
template <bool two>
[[gnu::always_inline]] inline int32_t* playWave(int32_t* out, int32_t count, const int32_t* waveA, const int32_t* waveB,
                                                int32_t levelA, int32_t levelB, uint32_t& phase, uint32_t step,
                                                int32_t& state, int32_t lowCoeff, int32_t bias) {
	constexpr int32_t kIndexShift = 32 - wavetables::kLengthMagnitude;
	uint32_t at = phase;
	int32_t low = state;
	const int32_t* const end = out + count;
	do {
		const uint32_t index = at >> kIndexShift;
		const int32_t way = (at >> (kIndexShift - 15)) & 32767;
		at += step;
		int32_t x = mul(readCurve(waveA[index], way), levelA);
		if constexpr (two) {
			x = mla(x, readCurve(waveB[index], way), levelB);
		}
		x -= low;
		low = mla(low, x, lowCoeff);
		*out++ = x + bias;
	} while (out != end);
	phase = at;
	state = low;
	return out;
}
} // namespace

/// The oscillator and the input's highpass, as the ladder takes it
[[gnu::noinline]] void Open303::oscillator(int32_t* out, int32_t n) {
	constexpr int32_t kIndexShift = 32 - wavetables::kLengthMagnitude;
	const float perHz = (oversampling_ == 2) ? 4294967296.f / (kSampleRate * 2) : 4294967296.f / kSampleRate;
	const int32_t oversampling = oversampling_;
	const int32_t lowCoeff = inputLowCoeff;
	const int32_t bias = inputBias;
	const int32_t sawIn = sawLevel;
	const int32_t squareIn = squareLevel;
	uint32_t at = phase;
	uint32_t step = phaseIncrement;
	int32_t low = inputLow;

	// Like Open303: choose the table from the increment, with an octave of headroom. At 2x that keeps the harmonics
	// between 22 and 44 kHz, for the decimator to take off. 1x has no decimator, so the octave holds them under 22 kHz:
	// from 11 kHz at the bottom of each octave.
	auto play = [&](int32_t count) {
		const int32_t octave = (31 - __builtin_clz(step | 1)) - kIndexShift;
		const int32_t table = std::clamp<int32_t>(octave + 1, 0, wavetables::kNumTables - 1);
		const int32_t* const wave = wavetables::tables[(squareIn != 0) ? wavetables::SQUARE : wavetables::SAW][table];
		if (sawIn == 0 || squareIn == 0) {
			// Fully saw or fully square only needs the one wavetable
			out = playWave<false>(out, count, wave, wave, sawIn + squareIn, 0, at, step, low, lowCoeff, bias);
		}
		else {
			out = playWave<true>(out, count, wave, wavetables::tables[wavetables::SAW][table], squareIn, sawIn, at,
			                     step, low, lowCoeff, bias);
		}
	};
	auto inRange = [](float hz) { return isPositive(hz) && isBelow(hz, 20000.f); };

	if (std::abs(floatBits(pitchSlew) - floatBits(oscFreq)) < 32) [[likely]] {
		// Not sliding, or within a hair of there
		if (floatBits(pitchSlew) != floatBits(oscFreq) || floatBits(oscFreq) != floatBits(incrementOf)
		    || oversampling != incrementRate) {
			pitchSlew = oscFreq;
			incrementOf = oscFreq;
			incrementRate = oversampling;
			if (inRange(oscFreq)) {
				step = (uint32_t)(oscFreq * perHz);
			}
		}
		play(n * oversampling);
	}
	else {
		incrementOf = 0.f;
		while (n > 0) {
			// Through the slide in straight lines of four samples
			const int32_t now = std::min(n, kControlInterval);
			const float from = pitchSlew;
			for (int32_t i = 0; i < now; i++) {
				pitchSlew = oscFreq + pitchSlewCoeff * (pitchSlew - oscFreq);
			}
			if (inRange(from) && inRange(pitchSlew)) {
				const auto start = (int32_t)(from * perHz);
				const int32_t change = ((int32_t)(pitchSlew * perHz) - start) / now;
				step = (uint32_t)start;
				for (int32_t i = 0; i < now; i++) {
					step += (uint32_t)change;
					play(oversampling);
				}
			}
			else {
				if (inRange(pitchSlew)) {
					step = (uint32_t)(pitchSlew * perHz);
				}
				play(now * oversampling);
			}
			n -= now;
		}
	}
	phase = at;
	phaseIncrement = step;
	inputLow = low;
}

template <int32_t oversampling>
void Open303::renderStretch(int32_t* buffer, int32_t n, float gain, Glide const& glide) {
	std::array<float, kStretch> amp;
	std::array<int32_t, kStretch> pitch;
	std::array<int32_t, kStretch * oversampling> in;
	envelopes(n, glide, amp.data(), pitch.data());
	oscillator(in.data(), n);
	// At 2x, where it usually is, there's a loop for each way of having it, and at 1x they share, to keep the code
	// small
	const bool fm = !isZero(controls.filterFm);
	const bool isShaped = shaperSetup.driven || shaperSetup.muffled;
	if constexpr (oversampling == 1) {
		if (fm) {
			runWithFm<1>(controls.filterMode, isShaped, amp.data(), pitch.data(), in.data(), buffer, n, gain);
			return;
		}
	}
	std::array<int32_t, kStretch / kControlInterval + 1> kEnds;
	auto run = [&](auto mode) {
		auto ladderFor = [&](auto special) {
			runLadder<mode.value, oversampling>(special, ladder, ladderSetup, pitch.data(), in.data(), in.data(),
			                                    kEnds.data(), n, filterJump);
		};
		if constexpr (oversampling == 1) {
			ladderFor(controls.hiResonance);
		}
		else if (fm) {
			if (isShaped) {
				runWithFm<2>(mode, std::true_type{}, amp.data(), pitch.data(), in.data(), buffer, n, gain);
			}
			else {
				runWithFm<2>(mode, std::false_type{}, amp.data(), pitch.data(), in.data(), buffer, n, gain);
			}
		}
		else if (controls.hiResonance) {
			ladderFor(std::true_type{});
		}
		else {
			ladderFor(std::false_type{});
		}
	};
	switch (controls.filterMode) {
	case FilterMode::CLASSIC:
		run(std::integral_constant<FilterMode, FilterMode::CLASSIC>{});
		break;
	case FilterMode::LP18:
		run(std::integral_constant<FilterMode, FilterMode::LP18>{});
		break;
	case FilterMode::DIRT:
		run(std::integral_constant<FilterMode, FilterMode::DIRT>{});
		break;
	}
	filterJump = false;
	if (!fm) {
		if (isShaped) {
			shape<oversampling>(in.data(), amp.data(), kEnds.data(), n);
			amp.fill(1.f); // It's had it
			output<oversampling>(in.data(), amp.data(), kEnds.data(), shaperSetup.gainOut, 0.f, buffer, n, gain);
		}
		else {
			output<oversampling>(in.data(), amp.data(), kEnds.data(), gainBase, gainPerK, buffer, n, gain);
		}
	}
}

void Open303::render(std::span<int32_t> buffer, float gain) {
	if (!sounding || !wavetables::built()) {
		return;
	}
	auto left = (int32_t)buffer.size();
	int32_t* out = buffer.data();
	sinceAccent = std::min<int32_t>(sinceAccent, 1 << 24) + left;

	// Glide the cutoff across the buffer so turning the knob doesn't zipper: evenly in Hz, so in octaves it's a curve,
	// through its middle
	Glide glide{.from = cutoffPitch};
	if (floatBits(controls.cutoff) != floatBits(cutoffNow)) [[unlikely]] {
		const float from = std::log2(cutoffNow);
		const float middle = std::log2(0.5f * (cutoffNow + controls.cutoff));
		glide = {.from = from,
		         .linear = (4.f * middle - 3.f * from - cutoffPitch) * kPitchScale,
		         .square = (2.f * from + 2.f * cutoffPitch - 4.f * middle) * kPitchScale,
		         .perSample = 1.f / (float)left};
		cutoffNow = controls.cutoff;
	}
	while (left > 0) {
		const int32_t n = std::min(left, kStretch);
		if (oversampling_ == 2) {
			renderStretch<2>(out, n, gain, glide);
		}
		else {
			renderStretch<1>(out, n, gain, glide);
		}
		glide.done += n;
		out += n;
		left -= n;
	}

	// Gone quiet, so stop rendering until the next note
	if (!ampNoteOn && ampEnv < 1e-5f && std::abs(lastAmp) < 1e-5f) {
		sounding = false;
	}
}

} // namespace deluge::dsp::tb303

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
