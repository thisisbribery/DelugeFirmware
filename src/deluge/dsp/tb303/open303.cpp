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
#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>

// The render loops (three filters at two rates, plain or not): don't let the compiler copy each one again for every
// on/off switch inside it. The switches are steady through a buffer, so their branches cost next to nothing, while the
// copies would push the rest of the audio code out of the instruction cache. And no SLP vectorising: on the A9 it packs
// scalar state (a biquad's, the filter coefficients a call returns) through the stack into NEON registers, and a 64 bit
// load of two 32 bit stores just made waits for them to reach the cache. Pushed and popped, as this file is built
// inside a unity file with others after it.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("no-unswitch-loops", "no-tree-slp-vectorize")
#endif

// TEST ONLY: the bench's code path switch, processing/engines/cpu_meter.h's. That header can't be included from the dsp
// library (its scheduler include isn't on this library's path), so its variable is declared again here: an inline
// variable, so the linker makes the two one object. The bits must match cpu_meter.h's VariantBit.
namespace deluge::cpu_meter {
inline uint32_t variant = 0;
} // namespace deluge::cpu_meter

namespace deluge::dsp::tb303 {

namespace {
// TEST ONLY: cpu_meter::kVar303CheapHalfband and kVar303ThreePass
constexpr uint32_t kVarCheapHalfband = 1u << 0;
constexpr uint32_t kVarThreePass = 1u << 1;
[[gnu::always_inline]] inline bool variantOn(uint32_t bit) {
	return (deluge::cpu_meter::variant & bit) != 0;
}

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr float kPiF = 3.14159265358979f;

/// Open303's LeakyIntegrator coefficient for a time constant in ms
float leakyCoeff(float tauMs, float sampleRate) {
	return (tauMs > 0.f) ? std::exp(-1.f / (sampleRate * 0.001f * tauMs)) : 0.f;
}

/// Open303's AnalogEnvelope coefficient for a stage time in ms
float envelopeCoeff(float timeMs, float sampleRate) {
	return (timeMs > 0.f) ? 1.f - std::exp(-1.f / (sampleRate * 0.001f * timeMs)) : 1.f;
}

/// 2 to the x, to within 2e-7: the whole part straight into the exponent, and a polynomial for the fraction
[[gnu::always_inline]] inline float fastExp2(float x) {
	x = clampTo(x, -126.f, 126.f);
	// Round down: truncating x + 128, never negative, does it without a compare (a near-zero negative x can land on 0
	// rather than -1, leaving a fraction just below 0, where the polynomial is still right)
	int32_t whole = (int32_t)(x + 128.f) - 128;
	float f = x - (float)whole;
	float p = 1.8775767e-3f;
	p = p * f + 8.9893406e-3f;
	p = p * f + 5.5826318e-2f;
	p = p * f + 2.4015361e-1f;
	p = p * f + 6.9315308e-1f;
	p = p * f + 9.9999994e-1f;
	return p * std::bit_cast<float>((whole + 127) << 23);
}

/// Linear interpolation into a wavetable
[[gnu::always_inline]] inline float readTable(const float* table, int32_t index, float frac) {
	return table[index] + frac * (table[index + 1] - table[index]);
}
} // namespace

// Wavetables

/// The FAST / SLOW accent sweep's charge and discharge coefficients, leakyCoeff() of fixed times, worked out once with
/// the wavetables rather than in every render
namespace {
struct SweepCoeffs {
	float upFast, downFast, upSlow, downSlow;
};
SweepCoeffs sweepCoeffs{};
} // namespace

namespace wavetables {
namespace {
constexpr int32_t kStride = kLength + 4; // 4 extra samples so interpolation never wraps

PLACE_SDRAM_BSS float tables[2][kNumTables][kStride];
PLACE_SDRAM_BSS std::complex<double> spectrum[kLength];
PLACE_SDRAM_BSS std::complex<double> work[kLength];
PLACE_SDRAM_BSS double prototype[kLength];
bool isBuilt = false;

// In-place radix-2 FFT. inverse leaves out the 1/N.
void fft(std::complex<double>* x, bool inverse) {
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
void fillSaw() {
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
void fillSquare() {
	const double drive = std::exp(36.9 * 0.11512925464970228);
	constexpr double offset = 4.37;
	fillSaw();
	for (double& sample : prototype) {
		sample = -std::tanh(drive * sample + offset);
	}
	std::rotate(prototype, prototype + kLength / 2, prototype + kLength);
}

void addGuardSamples(float* table) {
	for (int32_t i = 0; i < 4; i++) {
		table[kLength + i] = table[i];
	}
}

// Like Open303: table 0 is the waveform as drawn, and each table after it keeps half the harmonics of the one before
void buildMipMap(float (*mipMap)[kStride]) {
	for (int32_t n = 0; n < kLength; n++) {
		mipMap[0][n] = (float)prototype[n];
		spectrum[n] = prototype[n];
	}
	addGuardSamples(mipMap[0]);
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
			mipMap[t][n] = (float)(work[n].real() / kLength);
		}
		addGuardSamples(mipMap[t]);
	}
}
} // namespace

void ensureBuilt() {
	if (isBuilt) {
		return;
	}
	sweepCoeffs = {leakyCoeff(3.f, Open303::kSampleRate), leakyCoeff(15.f, Open303::kSampleRate),
	               leakyCoeff(60.f, Open303::kSampleRate), leakyCoeff(400.f, Open303::kSampleRate)};
	fillSaw();
	buildMipMap(tables[SAW]);
	fillSquare();
	buildMipMap(tables[SQUARE]);
	isBuilt = true;
}

bool built() {
	return isBuilt;
}

const float* get(Wave wave, int32_t table) {
	return tables[wave][table];
}
} // namespace wavetables

// Filters

void OnePole::setup(Mode mode, float cutoff, float sampleRate) {
	if (mode == HIGHPASS) {
		float x = std::exp(-2.f * kPiF * cutoff / sampleRate);
		b0 = 0.5f * (1.f + x);
		b1 = -b0;
		a1 = x;
	}
	else {
		float t = std::tan(kPiF * cutoff / sampleRate);
		float x = (t - 1.f) / (t + 1.f);
		b0 = x;
		b1 = 1.f;
		a1 = -x;
	}
}

void Biquad::setupLowpass(float frequency, float q, float sampleRate) {
	float w = 2.f * kPiF * frequency / sampleRate;
	float s = std::sin(w);
	float c = std::cos(w);
	float alpha = s / (2.f * q);
	float scale = 1.f / (1.f + alpha);
	a1 = 2.f * c * scale;
	a2 = (alpha - 1.f) * scale;
	b1 = (1.f - c) * scale;
	b0 = 0.5f * b1;
	b2 = b0;
}

void Biquad::setupNotch(float frequency, float bandwidthOctaves, float sampleRate) {
	// In double: the notch sits a few Hz up, where single precision cos() is too coarse
	double w = 2 * kPi * frequency / sampleRate;
	double s = std::sin(w);
	double c = std::cos(w);
	double alpha = s * std::sinh(0.5 * std::log(2.0) * bandwidthOctaves * w / s);
	double scale = 1.0 / (1.0 + alpha);
	a1 = (float)(2.0 * c * scale);
	a2 = (float)((alpha - 1.0) * scale);
	b0 = (float)scale;
	b1 = (float)(-2.0 * c * scale);
	b2 = (float)scale;
}

void TeeBeeFilter::setSampleRate(float sampleRate) {
	twoPiOverSampleRate = 2.f * kPiF / sampleRate;
	// The ladder's coefficients are a fit that holds, and stays stable at full resonance, up to about 0.17 of the rate:
	// 20 kHz at 4x is well inside it, while 2x tops out at 15 kHz and 1x at 7.5 kHz
	highestCutoff_ = std::min(20000.f, 0.17f * sampleRate);
	feedbackHighpass.setup(OnePole::HIGHPASS, 150.f, sampleRate);
}

void TeeBeeFilter::setResonance(float percent) {
	float r = 0.01f * percent;
	resonancePos_ = std::clamp(r, 0.f, 1.f);
	setHot(hot_);
	resonanceSkewed = (1.f - std::exp(-3.f * r)) / (1.f - std::exp(-3.f));
}

TeeBeeFilter::Coefficients TeeBeeFilter::coefficientsFor(float cutoff) const {
	float wc = twoPiOverSampleRate * clampTo(cutoff, lowestCutoff_, highestCutoff_);
	float r = resonanceSkewed;

	if (mode_ != FilterMode::LP18) {
		// Ala mystran and kunn, from the KVR thread
		float fx = wc * (0.70710678f / (2.f * kPiF));
		float b0 = (0.00045522346f + 6.1922189f * fx) * reciprocal(1.f + 12.358354f * fx + 4.4156345f * (fx * fx));
		float k = fx * (fx * (fx * (fx * (fx * (fx + 7198.6997f) - 5837.7917f) - 476.47308f) + 614.95611f) + 213.87126f)
		          + 16.998792f;
		float g = k * (1.f / 17.f);
		g = (g - 1.f) * r + 1.f;
		g = g * (1.f + r);
		return {b0, 0.f, k * r, g};
	}

	// 12th order polynomial for the one-pole coefficient, and 8th order for the resonance scale
	float wc2 = wc * wc;
	float tmp = wc2 * -1.341281325101042e-02f + 8.168739417977708e-02f * wc + -2.365036766021623e-01f;
	tmp = wc2 * tmp + 4.439739664918068e-01f * wc + -6.297350825423579e-01f;
	tmp = wc2 * tmp + 7.529691648678890e-01f * wc + -8.249882473764324e-01f;
	tmp = wc2 * tmp + 8.736418933533319e-01f * wc + -9.164580250284832e-01f;
	tmp = wc2 * tmp + 9.583192455599817e-01f * wc + -9.999994950291231e-01f;
	float a1 = wc2 * tmp + 9.999999927726119e-01f * wc + -9.999999999857464e-01f;

	tmp = wc2 * -4.554677015609929e-05f + -2.022131730719448e-05f * wc + 2.784706718370008e-03f;
	tmp = wc2 * tmp + 2.079921151733780e-03f * wc + -8.333236384240325e-02f;
	tmp = wc2 * tmp + -1.666668203490468e-01f * wc + 1.000000012124230e+00f;
	tmp = wc2 * tmp + 3.999999999650040e+00f * wc + 4.000000000000113e+00f;
	return {1.f + a1, a1, r * tmp, 1.f};
}

void TeeBeeFilter::reset() {
	feedbackHighpass.reset();
	y1 = y2 = y3 = y4 = 0.f;
}

// The voice

Open303::Open303() {
	filter.setSampleRate(oversampledRate());
	setBass(false);
	allpass.setup(OnePole::ALLPASS, 14.008f, kSampleRate);
	notch.setupNotch(7.5164f, 4.7f, kSampleRate);
	ampDeClicker.setupLowpass(200.f, 0.70710678f, kSampleRate);
	rc2Coeff = leakyCoeff(15.f, kSampleRate);
	applyControls(controls, true);
	setAccentState(false);
	reset();
}

void Open303::setBass(bool fish) {
	// The Devil Fish's bass: 32 Hz down 1 dB rather than 5. Open303's input and output highpasses, lowered.
	fishBass = fish;
	highpass1.setup(OnePole::HIGHPASS, fish ? 12.f : 44.486f, oversampledRate());
	highpass2.setup(OnePole::HIGHPASS, fish ? 12.f : 24.167f, kSampleRate);
}

void Open303::setOversampling(int32_t oversampling) {
	oversampling_ = oversampling;
	filter.setSampleRate(oversampledRate());
	highpass1.setup(OnePole::HIGHPASS, fishBass ? 12.f : 44.486f, oversampledRate());
	// The decimator's state belongs to the old rate. The filter's coefficients jump to the new one.
	antiAlias.reset();
	resetHalfband(); // TEST ONLY
	filterJump = true;
}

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
	if (rateChanged) {
		setOversampling(oversampling);
	}
	const bool driveChanged = all || rateChanged || changed(newControls.drive, controls.drive);
	const bool decayChanged =
	    all || changed(newControls.decay, controls.decay) || changed(newControls.accentDecay, controls.accentDecay);
	const bool slideChanged = all || changed(newControls.slideTime, controls.slideTime);
	const bool ampDecayChanged = all || changed(newControls.ampDecay, controls.ampDecay);
	const bool envModChanged = all || changed(newControls.envMod, controls.envMod)
	                           || changed(newControls.cutoff, controls.cutoff)
	                           || newControls.fishRange != controls.fishRange;
	bool resonanceChanged = changed(newControls.resonance, controls.resonance);
	if (newControls.hiResonance != controls.hiResonance || newControls.fishRange != controls.fishRange) {
		filterJump = true;
	}
	// Open303 applies these at once, so the filter jumps to them rather than gliding. The cutoff knob counts too, as it
	// moves the envelope's scaling and offset.
	if (resonanceChanged || changed(newControls.cutoff, controls.cutoff) || changed(newControls.envMod, controls.envMod)
	    || newControls.filterMode != controls.filterMode) {
		filterJump = true;
	}
	controls = newControls;
	if (resonanceChanged || !sounding) {
		filter.setResonance(controls.resonance);
	}
	filter.setMode(controls.filterMode);
	filter.setHot(controls.hiResonance);
	filter.setLimited(controls.hiResonance || !isZero(controls.filterFm));
	filter.setLowestCutoff(controls.fishRange ? 40.f : 200.f);
	if (controls.fishRange != fishBass) {
		setBass(controls.fishRange);
	}
	if (driveChanged) {
		setDrive(controls.drive);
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
	// pattern's level holds, and 3 dB goes on top over the knob. The tone lowpass closes from 12 kHz to 4 kHz as it
	// goes up, to keep the fizz down.
	driveIn = 0.4f * std::pow(10.f, 1.5f * drive);
	driveOut = std::sqrt(1.f / (driveIn * driveIn) + 0.35f * 0.35f) * std::pow(10.f, 0.15f * drive);
	driveToneCoeff = 1.f - std::exp(-2.f * kPiF * 12000.f * std::pow(1.f / 3.f, drive) / oversampledRate());
}

void Open303::setAccentState(bool accent) {
	accented = accent;
	accentGain = accent ? 0.01f * controls.accent : 0.f;
	// Accented notes' filter decay is the ACC DECAY knob's: by default half the Decay knob's, 200 ms at its default,
	// as on a 303
	mainEnvCoeff = std::exp(-1.f / (0.001f * (accent ? controls.accentDecay : controls.decay) * kSampleRate));
	if (accent) {
		// The FAST and SLOW sweeps hold the accent level past the note, as the sweep circuit's capacitor does. FAST
		// kicks hard from rest, less with each accent close behind.
		sweepAmount = 0.01f * controls.accent;
		sweepKickNow = (controls.sweepSpeed == SweepSpeed::FAST) ? 2.5f / (1.f + sweepFatigue) : 2.f;
		sweepFatigue = std::min(sweepFatigue + 1.f, 4.f);
	}
	ampReleaseCoeff = envelopeCoeff(accent ? 50.f : 1.f, kSampleRate);
	// The accent's jump in envelope, or a new note's, lands at once, as on Open303
	filterJump = true;
}

void Open303::triggerNote(int32_t note, bool accent) {
	// Only start the filters afresh from silence, to avoid clicks. The oscillator runs free, as on a 303.
	if (!sounding) {
		filter.reset();
		highpass1.reset();
		highpass2.reset();
		allpass.reset();
		notch.reset();
		antiAlias.reset();
		halfband.reset(); // TEST ONLY
		ampDeClicker.reset();
		driveLowIn = driveLowOut = driveTone = 0.f;
		mufflerLow = 0.f;
		fmLast = 0.f;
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
	mainEnv = 1.f / mainEnvCoeff;
	ampAttackPending = true;
	ampNoteOn = true;
	sounding = true;
}

void Open303::slideToNote(int32_t note, bool accent) {
	oscFreq = noteToFrequency(note);
	setAccentState(accent);
	sounding = true;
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
	filter.reset();
	highpass1.reset();
	highpass2.reset();
	allpass.reset();
	notch.reset();
	antiAlias.reset();
	resetHalfband(); // TEST ONLY
	ampDeClicker.reset();
	driveLowIn = driveLowOut = driveTone = 0.f;
	mufflerLow = 0.f;
	fmLast = 0.f;
	attackRamp = 1.f;
	sweepFatigue = 0.f;
	sweepAmount = 0.f;
}

template <FilterMode mode, int32_t oversampling, bool plain, bool threePass, bool cheapHalfband>
void Open303::renderVoice(std::span<int32_t> buffer, float gain) {
	static_assert(!threePass || (plain && !cheapHalfband), "TEST ONLY paths: three passes are for the plain loop only");
	static_assert(!cheapHalfband || oversampling > 1, "TEST ONLY paths: the halfband is a 2x decimator");
	// Glide the cutoff across the buffer so turning the knob doesn't zipper
	const int32_t size = (int32_t)buffer.size();
	const float cutoffStep = (controls.cutoff - cutoffNow) / (float)size;

	// Drive: an overdrive pedal after the filter, run oversampled so it doesn't alias. The lows are cut 6 dB on the way
	// into the clipper and put back after it, so the bass stays full but doesn't turn to mush, and accents, louder,
	// bite first. A plain note peaks near 1 and an accent near 3.
	constexpr float kDriveLowCut = 0.5f;
	constexpr float kDriveLowCoeff = 2.f * kPiF * 250.f / (kSampleRate * oversampling);
	const bool driven = isPositive(controls.drive);
	const float drivePre = driveIn;
	const float drivePost = driveOut;
	const float toneCoeff = driveToneCoeff;
	float lowIn = driveLowIn;
	float lowOut = driveLowOut;
	float tone = driveTone;

	// Fully saw or fully square only needs the one wavetable
	const float blend = controls.waveform;
	const bool sawOnly = isZero(blend);
	const bool squareOnly = floatBits(blend) == floatBits(1.f);
	const float sawLevel = 1.f - blend;
	const float squareLevel = 0.5f * blend;

	// Devil Fish. The accent sweep: off, Open303's (NORMAL), or a charge that outlasts the note (FAST, SLOW).
	enum : uint8_t { kSweepOff, kSweepNormal, kSweepHeld } sweepMode =
	    !controls.accentSweep                         ? kSweepOff
	    : controls.sweepSpeed == SweepSpeed::NORMAL ? kSweepNormal
	                                                  : kSweepHeld;
	const bool fast = controls.sweepSpeed == SweepSpeed::FAST;
	const float sweepKick = sweepKickNow;
	const bool accentOn = isPositive(accentGain); // Set by the note, so tested here rather than every sample
	const float sweepUp = fast ? sweepCoeffs.upFast : sweepCoeffs.upSlow;
	const float sweepDown = fast ? sweepCoeffs.downFast : sweepCoeffs.downSlow;
	// The FAST sweep cools off over about a quarter second: -1 / (250 ms) in log2 per sample
	constexpr float kFatigueLog2 = -1.4426950f / (0.25f * kSampleRate);
	// The VCA: the main envelope lifts it, and more on an accent while the sweep circuit is in
	const float vcaEnvelope = 0.45f + ((sweepMode != kSweepOff) ? 4.f * accentGain : 0.f);
	// Filter tracking, from the note through the slide, centred on C2 as on the Devil Fish's bottom octave
	const bool tracking = !isZero(controls.tracking);
	// Filter FM from the VCA's output, at audio rate, so the coefficients are worked out every sample
	const bool fmOn = !isZero(controls.filterFm);
	const float fmDepth = controls.filterFm;
	const Muffler muffler = controls.muffler;
	const bool muffled = muffler != Muffler::OFF;
	constexpr float kMufflerCoeff = 2.f * kPiF * 200.f / (kSampleRate * oversampling);
	float mLow = mufflerLow;

	// The state the oversampled loop works on, in locals so it can stay in registers. It goes back at the end.
	uint32_t phaseNow = phase;
	uint32_t increment = phaseIncrement;
	OnePole inputHighpass = highpass1;
	TeeBeeFilter ladder = filter;
	AntiAliasFilter decimator = antiAlias;
	float amp = lastAmp;
	// TEST ONLY: the cheaper decimator, and the crossfade to or from it
	HalfbandDecimator halfbandNow = halfband;
	float mix = halfbandMix;
	int32_t warm = halfbandWarm;
	const bool fading = halfbandFading;
	const float mixStep = halfbandOn ? kHalfbandFadeStep : -kHalfbandFadeStep;

	// The plain loop's amplitude: the note steady through the buffer, so its decay or release as one sum. A note just
	// started jumps to 1, held there for its first sample by a coefficient of 0.
	const float ampTarget = ampNoteOn ? controls.ampSustain : 0.f;
	const float ampCoeff = ampNoteOn ? ampDecayCoeff : ampReleaseCoeff;
	const float vcaAmount = ampNoteOn ? vcaEnvelope : 0.f;
	float ampCoeffNow = ampCoeff;
	if (plain && ampAttackPending) {
		ampEnv = 1.f;
		ampAttackPending = false;
		ampCoeffNow = 0.f;
	}
	// And the one wave it reads, at the level the general loop gives it
	const wavetables::Wave waveOnly = sawOnly ? wavetables::SAW : wavetables::SQUARE;
	const float waveLevel = sawOnly ? 1.f : 0.5f;
	Biquad deClicker = ampDeClicker;
	OnePole allpassNow = allpass;
	OnePole highpass2Now = highpass2;
	Biquad notchNow = notch;

	constexpr int32_t fracBits = 32 - wavetables::kLengthMagnitude;
	int32_t* sample = buffer.data();

	for (int32_t done = 0; done < size;) {
		const int32_t n = std::min(kControlInterval, size - done);

		// The cutoff, from the main envelope and, on accents, its smoothed copy, through the block. It moves slowly, so
		// the filter coefficients are worked out for the block's last sample only, and glide there from the last
		// block's.
		std::array<float, kControlInterval> envelope;
		std::array<float, kControlInterval> cutoffs; // Each sample's, for the filter FM
		float firstCutoff = 0.f;
		float exponent = 0.f;
		const float trackExp = tracking ? controls.tracking * std::log2(pitchSlew * (1.f / 65.406f)) : 0.f;
		for (int32_t i = 0; i < n; i++) {
			cutoffNow += cutoffStep;
			mainEnv *= mainEnvCoeff;
			float sweep = 0.f;
			if (sweepMode == kSweepNormal) {
				rc2 = (accentOn ? mainEnv : 0.f) * (1.f - rc2Coeff) + rc2Coeff * rc2;
				sweep = accentGain * rc2;
			}
			else if (sweepMode == kSweepHeld) {
				float target = accentOn ? sweepKick * mainEnv : 0.f;
				const float fromTarget = rc2 - target; // Below the target (sign set): charging
				rc2 = target + ((floatBits(fromTarget) < 0) ? sweepUp : sweepDown) * fromTarget;
				sweep = sweepAmount * rc2;
			}
			envelope[i] = mainEnv;
			exponent = envScaler * (mainEnv - envOffset) + sweep + trackExp;
			if (fmOn) {
				cutoffs[i] = cutoffNow * fastExp2(exponent);
			}
			if (i == 0 && filterJump) {
				firstCutoff = cutoffNow * fastExp2(exponent);
			}
		}
		if (isPositive(sweepFatigue)) {
			sweepFatigue *= fastExp2((float)n * kFatigueLog2);
		}
		done += n;

		if (fmOn) {
			filterJump = false;
		}
		else {
			const float lastCutoff = cutoffNow * fastExp2(exponent);
			// Asked of filter rather than ladder, which has the same settings, so ladder never has its address taken
			TeeBeeFilter::Coefficients target = filter.coefficientsFor(lastCutoff);
			if (filterJump) {
				ladder.jumpTo(filter.coefficientsFor(firstCutoff), target, n);
				filterJump = false;
			}
			else {
				ladder.glideTo(target, n);
			}
		}

		if constexpr (threePass) {
			// TEST ONLY (kVar303ThreePass): the plain loop's sums in the same order, in three passes over the block.
			// The A9 issues float instructions in order, and the ladder is one long chain of dependent maths that
			// leaves it waiting most of the time when it shares a loop with everything else: on its own it runs at the
			// speed of that chain, and the passes either side (the oscillator, then the decimator, the output filters
			// and the VCA) are short chains that overlap each other.
			std::array<float, kControlInterval * oversampling> stageOut;
			std::array<float, kControlInterval> amps;
			for (int32_t i = 0; i < n; i++) {
				// Amplitude: the note's decay, or the release (the same sum with a target of 0), and on the first
				// sample of a note a coefficient of 0, which leaves the envelope on the 1 it starts at
				ampEnv += ampCoeffNow * (ampTarget - ampEnv);
				ampCoeffNow = ampCoeff;
				amps[i] = deClicker.process(ampEnv + vcaAmount * envelope[i]);

				pitchSlew = oscFreq + pitchSlewCoeff * (pitchSlew - oscFreq);
				if (isPositive(pitchSlew) && isBelow(pitchSlew, 20000.f)) {
					increment = (uint32_t)(pitchSlew * (4294967296.f / (kSampleRate * oversampling)));
				}
				int32_t octave = (31 - __builtin_clz(increment | 1)) - (32 - wavetables::kLengthMagnitude);
				int32_t table = std::clamp<int32_t>(octave + 1, 0, wavetables::kNumTables - 1);
				const float* wave = wavetables::tables[waveOnly][table];

#pragma GCC unroll 2
				for (int32_t j = 0; j < oversampling; j++) {
					int32_t index = phaseNow >> fracBits;
					float frac = (float)(phaseNow & ((1u << fracBits) - 1)) * (1.f / (1u << fracBits));
					phaseNow += increment;
					float out = waveLevel * readTable(wave, index, frac);
					stageOut[i * oversampling + j] = inputHighpass.process(-out);
				}
			}
			for (int32_t i = 0; i < n; i++) {
				ladder.step();
#pragma GCC unroll 2
				for (int32_t j = 0; j < oversampling; j++) {
					stageOut[i * oversampling + j] = ladder.process<mode, true>(stageOut[i * oversampling + j]);
				}
			}
			auto finishSample = [&](int32_t i) __attribute__((always_inline)) {
				float out;
				if constexpr (oversampling > 1) {
					decimator.process(stageOut[2 * i]);
					out = decimator.process(stageOut[2 * i + 1]);
				}
				else {
					out = stageOut[i];
				}
				out = allpassNow.process(out);
				out = highpass2Now.process(out);
				out = notchNow.process(out);
				out *= amps[i];
				fmLast = out;
				out *= gain;
				*sample++ += toInt32Saturated(out);
			};
			// Two at a time, so one's output filters overlap the next one's decimator
			int32_t i = 0;
			for (; i + 1 < n; i += 2) {
				finishSample(i);
				finishSample(i + 1);
			}
			if (i < n) {
				finishSample(i);
			}
			amp = amps[n - 1];
		}
		else if constexpr (plain) {
			// The same sums in the same order as the general loop below, with every switch the plain case leaves off
			// taken out, so the whole sample is one run of code with no branches for the A9 to schedule across.
			// Amplitude: the note's decay, or the release (the same sum with a target of 0), and on the first sample of
			// a note a coefficient of 0, which leaves the envelope on the 1 it starts at.
			for (int32_t i = 0; i < n; i++) {
				ampEnv += ampCoeffNow * (ampTarget - ampEnv);
				ampCoeffNow = ampCoeff;
				amp = deClicker.process(ampEnv + vcaAmount * envelope[i]);

				pitchSlew = oscFreq + pitchSlewCoeff * (pitchSlew - oscFreq);
				if (isPositive(pitchSlew) && isBelow(pitchSlew, 20000.f)) {
					increment = (uint32_t)(pitchSlew * (4294967296.f / (kSampleRate * oversampling)));
				}
				int32_t octave = (31 - __builtin_clz(increment | 1)) - (32 - wavetables::kLengthMagnitude);
				int32_t table = std::clamp<int32_t>(octave + 1, 0, wavetables::kNumTables - 1);
				const float* wave = wavetables::tables[waveOnly][table];

				ladder.step();
				float out = 0.f;
				float x0 = 0.f; // TEST ONLY: the halfband's first sample
#pragma GCC unroll 2
				for (int32_t j = 0; j < oversampling; j++) {
					int32_t index = phaseNow >> fracBits;
					float frac = (float)(phaseNow & ((1u << fracBits) - 1)) * (1.f / (1u << fracBits));
					phaseNow += increment;
					float x = waveLevel * readTable(wave, index, frac);
					x = inputHighpass.process(-x);
					x = ladder.process<mode, true>(x);
					if constexpr (cheapHalfband) { // TEST ONLY
						if (j == 0) {
							x0 = x;
						}
						else {
							out = halfbandNow.process(x0, x);
						}
					}
					else {
						out = (oversampling > 1) ? decimator.process(x) : x;
					}
				}
				out = allpassNow.process(out);
				out = highpass2Now.process(out);
				out = notchNow.process(out);
				out *= amp;
				fmLast = out;
				out *= gain;
				*sample++ += toInt32Saturated(out);
			}
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				// Oscillator pitch, through the slide
				pitchSlew = oscFreq + pitchSlewCoeff * (pitchSlew - oscFreq);
				if (isPositive(pitchSlew) && isBelow(pitchSlew, 20000.f)) {
					increment = (uint32_t)(pitchSlew * (4294967296.f / (kSampleRate * oversampling)));
				}

				// Amplitude
				if (ampAttackPending) {
					ampEnv = 1.f;
					ampAttackPending = false;
				}
				else if (ampNoteOn) {
					ampEnv += ampDecayCoeff * (controls.ampSustain - ampEnv);
				}
				else {
					ampEnv -= ampReleaseCoeff * ampEnv;
				}
				amp = ampEnv;
				if (ampNoteOn) {
					amp += vcaEnvelope * envelope[i];
				}
				if (isBelow(attackRamp, 1.f)) {
					attackRamp = clampTo(attackRamp + attackStep, 0.f, 1.f);
					amp *= attackRamp;
				}
				amp = ampDeClicker.process(amp);

				// Like Open303: choose the table from the increment, with an octave of headroom. At 2x that keeps the
				// harmonics between 22 and 44 kHz, for the decimator to take off. 1x has no decimator, so the octave
				// holds them under 22 kHz: from 11 kHz at the bottom of each octave.
				int32_t octave = (31 - __builtin_clz(increment | 1)) - (32 - wavetables::kLengthMagnitude);
				int32_t table = std::clamp<int32_t>(octave + 1, 0, wavetables::kNumTables - 1);
				const float* saw = wavetables::tables[wavetables::SAW][table];
				const float* square = wavetables::tables[wavetables::SQUARE][table];

				if (fmOn) {
					float swing = clampTo(fmDepth * fmLast, -8.f, 8.f);
					TeeBeeFilter::Coefficients c = filter.coefficientsFor(cutoffs[i] * fastExp2(swing));
					ladder.jumpTo(c, c, 1);
				}
				ladder.step();
				float out = 0.f;
				float x0 = 0.f; // TEST ONLY: the halfband's first sample
				for (int32_t j = 0; j < oversampling; j++) {
					int32_t index = phaseNow >> fracBits;
					float frac = (float)(phaseNow & ((1u << fracBits) - 1)) * (1.f / (1u << fracBits));
					phaseNow += increment;
					if (sawOnly) {
						out = readTable(saw, index, frac);
					}
					else if (squareOnly) {
						out = 0.5f * readTable(square, index, frac);
					}
					else {
						out = sawLevel * readTable(saw, index, frac) + squareLevel * readTable(square, index, frac);
					}
					out = inputHighpass.process(-out);
					out = ladder.process<mode>(out);
					if (driven) {
						float x = out * amp * drivePre;
						lowIn += kDriveLowCoeff * (x - lowIn);
						x = overdrive(x - kDriveLowCut * lowIn);
						x += kDriveLowCut * lowOut;
						lowOut += kDriveLowCoeff * (x - lowOut);
						tone += toneCoeff * (x - tone);
						out = tone * drivePost;
					}
					else if (muffled) {
						out *= amp;
					}
					if (muffled) {
						// The bass goes round the clipper
						mLow += kMufflerCoeff * (out - mLow);
						float high = out - mLow;
						high = (muffler == Muffler::HARD) ? muffle<Muffler::HARD>(high) : muffle<Muffler::SOFT>(high);
						out = mLow + high;
					}
					if constexpr (cheapHalfband) { // TEST ONLY
						if (j == 0) {
							x0 = out;
						}
						else {
							const float cheap = halfbandNow.process(x0, out);
							if (fading) {
								decimator.process(x0);
								const float elliptic = decimator.process(out);
								out = elliptic + mix * (cheap - elliptic);
								if (warm > 0) {
									warm--;
								}
								else {
									mix = clampTo(mix + mixStep, 0.f, 1.f);
								}
							}
							else {
								out = cheap;
							}
						}
					}
					else if constexpr (oversampling > 1) {
						out = decimator.process(out);
					}
				}
				out = allpass.process(out);
				out = highpass2.process(out);
				out = notch.process(out);
				if (!driven && !muffled) {
					out *= amp;
				}
				fmLast = out;
				out *= gain;
				*sample++ += toInt32Saturated(out);
			}
		}
	}

	if constexpr (cheapHalfband) { // TEST ONLY
		halfband = halfbandNow;
		halfbandMix = mix;
		halfbandWarm = warm;
		if (fading && warm == 0 && floatBits(mix) == floatBits(halfbandOn ? 1.f : 0.f)) {
			halfbandFading = false;
		}
	}
	if constexpr (plain) {
		ampDeClicker = deClicker;
		allpass = allpassNow;
		highpass2 = highpass2Now;
		notch = notchNow;
	}
	phase = phaseNow;
	phaseIncrement = increment;
	highpass1 = inputHighpass;
	filter = ladder;
	antiAlias = decimator;
	lastAmp = amp;
	driveLowIn = lowIn;
	driveLowOut = lowOut;
	driveTone = tone;
	mufflerLow = mLow;
	cutoffNow = controls.cutoff;
}

template <int32_t oversampling>
void Open303::renderAt(std::span<int32_t> buffer, float gain) {
	// Plain: what a stock 303 patch uses. Anything else takes the general loop. Only at 2x: at 1x the plain loop saves
	// too little to be worth another 10 KB of code.
	const float blend = controls.waveform;
	const bool plain = oversampling > 1 && !isPositive(controls.drive) && controls.muffler == Muffler::OFF
	                   && !controls.hiResonance && isZero(controls.filterFm) && !isBelow(attackRamp, 1.f)
	                   && (isZero(blend) || floatBits(blend) == floatBits(1.f));
	// TEST ONLY: the bench's switches, read once a buffer. The cheaper decimator takes over from the elliptic (or hands
	// back) through a crossfade in the general loop, with both running, the incoming one from clear. With it on, the
	// three-pass loop is off.
	bool cheap = false;
	bool threePass = false;
	if constexpr (oversampling > 1) {
		const bool wantCheap = variantOn(kVarCheapHalfband);
		if (wantCheap != halfbandOn) {
			if (!halfbandFading) {
				if (wantCheap) {
					halfband.reset();
				}
				else {
					antiAlias.reset();
				}
				halfbandWarm = kHalfbandWarmUp;
			}
			else {
				// Turned back mid-switch: both are warm already
				halfbandWarm = 0;
			}
			halfbandOn = wantCheap;
			halfbandFading = true;
		}
		cheap = halfbandOn || halfbandFading;
		threePass = variantOn(kVarThreePass);
	}
	auto run = [&](auto modeTag) {
		constexpr FilterMode mode = decltype(modeTag)::value;
		if constexpr (oversampling > 1) {
			if (cheap) { // TEST ONLY
				if (plain && !halfbandFading) {
					renderVoice<mode, oversampling, true, false, true>(buffer, gain);
				}
				else {
					renderVoice<mode, oversampling, false, false, true>(buffer, gain);
				}
				return;
			}
			if (plain) {
				if (threePass) { // TEST ONLY
					renderVoice<mode, oversampling, true, true>(buffer, gain);
					return;
				}
				renderVoice<mode, oversampling, true>(buffer, gain);
				return;
			}
		}
		renderVoice<mode, oversampling, false>(buffer, gain);
	};
	switch (filter.mode()) {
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
}

void Open303::render(std::span<int32_t> buffer, float gain) {
	if (!sounding || !wavetables::built()) {
		return;
	}

	if (oversampling_ == 2) {
		renderAt<2>(buffer, gain);
	}
	else {
		renderAt<1>(buffer, gain);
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
