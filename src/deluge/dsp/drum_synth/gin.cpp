/*
 * GIN drum voice. See gin.h for what this is, where it comes from, and the MIT notices of the code it is derived from.
 *
 * Deluge port Copyright © 2026 thisisbribery and the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Portions derived from libpo32 (Copyright (c) 2026 Eric Lewis) and the GIN synthesis core (Copyright (c) 2026
 * SquareWave Studio), both MIT licensed: see gin.h.
 */

#include "dsp/drum_synth/gin.h"
#include "dsp/drum_synth/four.h"
#include <algorithm>
#include <cmath>

namespace deluge::dsp::drum_synth::gin {

namespace {

constexpr float kSampleRate = 44100.f;
constexpr float kInvSampleRate = 1.f / kSampleRate;
constexpr float kTwoPi = 6.283185307f;
constexpr float kPhaseToCycles = 1.f / 4294967296.f;

constexpr float kEnvFloor = 0.001f; ///< Envelopes run from here to 1 and back: 60 dB
constexpr float kEnvSpan = 1.f / kEnvFloor;
/// Envelope time to 60 dB down: where the voice is called finished
constexpr float kEndScale = 1.f;
/// And for 40 dB, where culling treats it like a releasing voice
constexpr float kQuietScale = 40.f / 60.f;
constexpr float kOneThird = 1.f / 3.f;
constexpr float kTwoThirds = 2.f / 3.f;

// libpo32's control maps
// -----------------------------------------------------------------------------------------------

float attackSeconds(float x) {
	return (x <= 0.f) ? 0.f : x * 0.03981071706f * std::pow(10.f, 2.4f * x);
}

float decaySeconds(float x) {
	return 0.01f * std::pow(1000.f, x);
}

/// 20 Hz to 20 kHz
float paramToHz(float x) {
	return 20.f * std::pow(1000.f, x);
}

float modHz(float rate, bool sine) {
	return (sine ? 2000.f : 20000.f) * rate * std::pow(10.f, (sine ? 3.5f : 4.f) * (rate - 1.f));
}

float dbToGain(float db) {
	return std::pow(10.f, db * 0.05f);
}

/// The mix control as a pan between the two layers, each dipping 25 dB as it goes
float mixOscGain(float mix) {
	const float pan = mix * 2.f - 1.f;
	return (pan < 0.f) ? 1.f : (1.f - pan) * dbToGain(-25.f * pan);
}
float mixNoiseGain(float mix) {
	const float pan = mix * 2.f - 1.f;
	return (pan >= 0.f) ? 1.f : (1.f + pan) * dbToGain(25.f * pan);
}

// Filters: the RBJ cookbook's responses, as libpo32 has them
// ----------------------------------------------------------

void noiseFilterFor(four::Pole2& f, NoiseFilter type, float hz, float q) {
	const float k = 1.f / q;
	const four::Tpt t(std::tan(kTwoPi * 0.5f * hz * kInvSampleRate), k);
	switch (type) {
	case NoiseFilter::LOW_PASS:
		return four::makeTpt(f, t, 0.f, 0.f, 1.f);
	case NoiseFilter::BAND_PASS:
		return four::makeTpt(f, t, 0.f, k, 0.f);
	case NoiseFilter::HIGH_PASS:
		return four::makeTpt(f, t, 1.f, -k, -1.f);
	default: // Off: the noise as it is
		return;
	}
}

void peakFor(four::Pole2& f, float hz, float db) {
	const float a = std::pow(10.f, db / 40.f);
	four::makeTpt(f, four::Tpt(std::tan(kTwoPi * 0.5f * hz * kInvSampleRate), 1.f / a), 1.f, a - 1.f / a, 0.f);
}

/// libpo32's noise: a linear congruential generator, 0 to 1
inline float randomUnit(uint32_t& state) {
	state = state * 1103515245u + 12345u;
	return static_cast<float>(state & 0x7fffffffu) * (1.f / 2147483647.f);
}

using namespace four;
using Noise = four::Lcg<1103515245u, 12345u>;
constexpr int32_t kChunk = 64;
constexpr int32_t kRoom = kChunk + 8;
using Buffer = std::array<float, kRoom>;

/// An envelope n samples on (in eights), from its coefficient over eight
inline float fallenBy(float env, float coef8, int32_t n) {
	for (; n > 0; n -= 8) {
		env *= coef8;
	}
	return env;
}
inline float eighth(float coef) {
	coef *= coef;
	coef *= coef;
	return coef * coef;
}
/// How many samples are before a time
inline int32_t samplesTo(float seconds) {
	const float n = seconds * kSampleRate;
	const int32_t whole = static_cast<int32_t>(n);
	return whole + (static_cast<float>(whole) < n);
}
} // namespace

float levelGain(float level) {
	if (level < 1.0e-4f) {
		return 0.f;
	}
	const float db = 60.f * level - 49.f - 1.f / level;
	return (db < -500.f) ? 0.f : dbToGain(db);
}

float levelForDb(float db) {
	// 60 L - 49 - 1 / L = db, solved for L
	const float b = 49.f + db;
	return std::clamp((b + std::sqrt(b * b + 240.f)) / 120.f, 0.f, 1.f);
}

void Voice::reset() {
	prepared_ = false;
	pendingTrigger_ = false;
	finished_ = true;
	noiseFilter_ = eq_ = {};
	start();
	finished_ = true;
}

void Voice::start() {
	n_ = 0;
	phase_ = 0;
	rand_ = 123456789u;
	oscEnv_ = kEnvFloor;
	oscSynced_ = false;
	nEnv_ = kEnvFloor;
	nSynced_ = false;
	modEnv_ = 1.f;
	modPhase_ = 0x40000000u; // It starts at its top
	modState_ = 0.f;
	if (prepared_ && preparedFor_.modMode == ModMode::NOISE) {
		modState_ = randomUnit(rand_) * 2.f - 1.f;
	}
	nz_ = ez_ = {};
	finished_ = false;
}

void Voice::prepare(const Settings& s) {
	preparedFor_ = s;
	prepared_ = true;

	oscAtk_ = attackSeconds(s.toneAttack);
	oscDcy_ = decaySeconds(s.toneDecay);
	nAtk_ = attackSeconds(s.noiseAttack);
	nDcy_ = decaySeconds(s.noiseDecay);

	oscAtkCoef_ = (oscAtk_ > 0.f) ? std::pow(kEnvSpan, kInvSampleRate / oscAtk_) : 1.f;
	oscDcyCoef_ = std::pow(kEnvFloor, kInvSampleRate / oscDcy_);
	nAtkCoef_ = (nAtk_ > 0.f) ? std::pow(kEnvSpan, kInvSampleRate / nAtk_) : 1.f;
	nDcyCoef_ = std::pow(kEnvFloor, kInvSampleRate / nDcy_);

	linAtk_ = nAtk_ * kTwoThirds;
	linDcy_ = nDcy_ * kTwoThirds;
	invLinAtk_ = (linAtk_ > 0.f) ? 1.f / linAtk_ : 0.f;
	invLinDcy_ = 1.f / linDcy_;

	// Pitch modulation. The sweep reaches 8 octaves, the LFO and noise 4.
	const bool decayMod = s.modMode == ModMode::DECAY;
	const float amount = std::clamp(s.modAmount, -1.f, 1.f);
	modPitchScale_ = amount * std::abs(amount) * (decayMod ? 8.f : 4.f);
	const float rate = std::clamp(s.modRate, 0.f, 1.f);
	const float hz = modHz(rate, s.modMode != ModMode::NOISE);
	modAlpha_ = std::clamp(1.f - std::exp(-kTwoPi * hz * kInvSampleRate), 0.f, 1.f);
	// The sweep's rate zero holds its starting pitch
	modDcyCoef_ = (decayMod && rate > 0.f) ? std::pow(kEnvFloor, kInvSampleRate * 3.f * rate / (1.03f - rate)) : 1.f;
	modDcyCoef8_ = eighth(modDcyCoef_);
	modStep_ = static_cast<uint32_t>(hz * (4294967296.f * kInvSampleRate));

	// The modulated noise envelope's bursts
	ringPeriod_ = 0.f;
	ringGain_ = 1.f;
	if (s.noiseEnv == NoiseEnv::MOD && s.burstSpacing > 1.0e-4f) {
		ringPeriod_ = (s.burstSpacing * kInvSampleRate) * std::pow(10000.f, s.burstSpacing);
		if (ringPeriod_ < 1.5e-3f) {
			ringPeriod_ *= 8.f;
			ringGain_ = std::sqrt(0.5f / ringPeriod_);
		}
		else {
			ringPeriod_ *= 2.f;
		}
	}
	invRingPeriod_ = (ringPeriod_ > 0.f) ? 1.f / ringPeriod_ : 0.f;

	oscGain_ = mixOscGain(s.mix);
	noiseGain_ = mixNoiseGain(s.mix);

	const float maxHz = 0.45f * kSampleRate;
	four::remakePole2(noiseFilter_, nz_, [&](four::Pole2& f) {
		noiseFilterFor(f, s.noiseFilter, std::min(paramToHz(s.noiseFreq), maxHz), 0.1f * std::pow(100000.f, s.noiseQ));
	});
	filterNoise_ = s.noiseFilter != NoiseFilter::OFF;

	// A boost takes half its dB off the whole channel
	const float eqDb = (s.eqGain - 0.5f) * 80.f;
	level_ = s.level;
	if (eqDb > 0.f) {
		level_ *= dbToGain(-0.5f * eqDb);
	}
	useEq_ = std::abs(eqDb) > 0.5f;
	if (useEq_) {
		four::remakePole2(eq_, ez_, [&](four::Pole2& f) { peakFor(f, std::min(paramToHz(s.eqFreq), maxHz), eqDb); });
	}

	// Distortion: gentle below a drive of 1, a folding clipper above
	distDrive_ = 200.f * s.drive * s.drive * s.drive;
	if (s.drive <= 0.01f || distDrive_ <= 0.f) {
		distDrive_ = 0.f;
	}
	else if (distDrive_ < 1.f) {
		distGain_ = 1.f - distDrive_ * (1.f / 30.f);
		distClip_ = (1.f + std::sqrt((distDrive_ + 3.f) / distDrive_)) * kOneThird;
		distBias_ = (-2.f / 27.f) * distDrive_ - 9.f / 27.f;
	}
	else {
		distGain_ = 0.2f / (distDrive_ - 0.4827586f) + 0.58f;
		distBias_ = -11.f / 27.f;
	}

	// Done once each layer that can be heard is 60 dB down, and quiet at 40 dB
	float end = 0.f;
	float quiet = 0.f;
	if (oscGain_ > 0.f) {
		end = oscAtk_ + oscDcy_ * kEndScale;
		quiet = oscAtk_ + oscDcy_ * kQuietScale;
	}
	if (noiseGain_ > 0.f) {
		const bool linear = s.noiseEnv == NoiseEnv::LINEAR;
		end = std::max(end, linear ? linAtk_ + linDcy_ : nAtk_ + nDcy_ * kEndScale);
		quiet = std::max(quiet, linear ? linAtk_ + linDcy_ * 0.99f : nAtk_ + nDcy_ * kQuietScale);
	}
	endTime_ = end;
	quietTime_ = quiet;
}

void Voice::render(const Settings& s, uint32_t phaseIncrement, int32_t* out, int32_t numSamples) {
	static_assert(sizeof(Settings) == 4 + 14 * sizeof(float)); // No gaps in it
	if (!prepared_ || !four::sameWords(&s, &preparedFor_, sizeof(Settings) / 4)) {
		prepare(s);
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		start();
	}
	if (finished_) {
		std::fill(out, out + numSamples, 0);
		return;
	}
	while (numSamples > 0) {
		const int32_t n = std::min(numSamples, kChunk);
		renderChunk(static_cast<float>(phaseIncrement), out, n);
		n_ += static_cast<uint32_t>(n);
		out += n;
		numSamples -= n;
	}
	finished_ = static_cast<float>(n_) * kInvSampleRate > endTime_;
}

/// An exponential attack from -60 dB, then an exponential decay
void Voice::envelope(float* out, int32_t n, float& env, bool& synced, float attack, float decay, float attackCoef,
                     float decayCoef) const {
	const int32_t rising = std::clamp<int32_t>(samplesTo(attack) - static_cast<int32_t>(n_), 0, n);
	if (rising > 0) {
		env = fillFall(out, rising, env, attackCoef);
	}
	if (rising < n) {
		if (!synced) {
			env = std::pow(kEnvFloor, (static_cast<float>(n_ + rising) * kInvSampleRate - attack) / decay);
			synced = true;
		}
		env = fillFall(out + rising, n - rising, env, decayCoef);
	}
}

/// The phases of n samples as the pitch falls (or rises) back to the note: step 2^(x coef^i), added up. Returns the
/// last. power is coef^8. Over eight samples the power hardly moves, so it's the power at their start by a cubic, and
/// what that adds up to after each of them another whose coefficients stay the same.
[[gnu::noinline, gnu::hot]] uint32_t fallingPhases(uint32_t* __restrict out, int32_t n, uint32_t phase, float step,
                                                   float x, float coef, float power) {
	// coef^j - 1 is j d + j (j - 1) / 2 d^2 + ..., and these are the sums over j of each term, of half its square's and
	// of a sixth of its cube's
	alignas(16) static constexpr float kSums[6][8] = {
	    {0.f, 1.f, 3.f, 6.f, 10.f, 15.f, 21.f, 28.f},
	    {0.f, 0.f, 1.f, 4.f, 10.f, 20.f, 35.f, 56.f},
	    {0.f, 0.f, 0.f, 1.f, 5.f, 15.f, 35.f, 70.f},
	    {0.f, 0.5f, 2.5f, 7.f, 15.f, 27.5f, 45.5f, 70.f},
	    {0.f, 0.f, 2.f, 11.f, 35.f, 85.f, 175.f, 322.f},
	    {0.f, 1.f / 6.f, 1.5f, 6.f, 100.f / 6.f, 37.5f, 73.5f, 784.f / 6.f},
	};
	const float d1 = coef - 1.f;
	const F4 ds{d1, d1 * d1, d1 * d1 * d1, 0.f};
	auto sums = [&](int32_t at) __attribute__((always_inline)) {
		auto times = [&](int32_t k) __attribute__((always_inline)) { return vld1q_f32(&kSums[k][at]); };
		float32x4x3_t of;
		of.val[0] = vmulq_lane_f32(times(0), vget_low_f32(ds), 0);
		of.val[0] = vmlaq_lane_f32(of.val[0], times(1), vget_low_f32(ds), 1);
		of.val[0] = vmlaq_lane_f32(of.val[0], times(2), vget_high_f32(ds), 0);
		of.val[1] = vmulq_lane_f32(times(3), vget_low_f32(ds), 1);
		of.val[1] = vmlaq_lane_f32(of.val[1], times(4), vget_high_f32(ds), 0);
		of.val[2] = vmulq_lane_f32(times(5), vget_high_f32(ds), 0);
		return of;
	};
	const auto [oneA, twoA, threeA] = sums(0).val;
	const auto [oneB, twoB, threeB] = sums(4).val;
	const float d = power - 1.f;
	const F4 countA{1.f, 2.f, 3.f, 4.f}, countB{5.f, 6.f, 7.f, 8.f};
	const F4 on{1.f, d, d * d * 0.5f, d * d * d * (1.f / 6.f)}; // The power eight samples on
	const F4 fall{1.f, power, power * power, power * power * power};
	const float y = x * 0.693147181f;
	F4 ys{1.f, y, y * y, y * y * y};
	// In eighths of a cycle, as eight samples can be four
	float32x2_t now = vget_low_f32(vmulq_n_f32(four::Exp2()(vdupq_n_f32(x)), step * 0.125f));
	U4 at = vdupq_n_u32(phase);
	for (const uint32_t* end = out + n; out < end; out += 8) {
		const F4 by = vmulq_lane_f32(ys, now, 0);
		ys = vmulq_f32(ys, fall);
		F4 a = vmulq_lane_f32(countA, vget_low_f32(by), 0);
		F4 b = vmulq_lane_f32(countB, vget_low_f32(by), 0);
		a = vmlaq_lane_f32(a, oneA, vget_low_f32(by), 1);
		b = vmlaq_lane_f32(b, oneB, vget_low_f32(by), 1);
		const F4 next = vmulq_f32(by, on);
		a = vmlaq_lane_f32(a, twoA, vget_high_f32(by), 0);
		b = vmlaq_lane_f32(b, twoB, vget_high_f32(by), 0);
		now = vpadd_f32(vget_low_f32(next), vget_high_f32(next));
		a = vmlaq_lane_f32(a, threeA, vget_high_f32(by), 1);
		b = vmlaq_lane_f32(b, threeB, vget_high_f32(by), 1);
		now = vpadd_f32(now, now);
		const U4 pa = vaddq_u32(at, vshlq_n_u32(vcvtq_u32_f32(a), 3));
		const U4 pb = vaddq_u32(at, vshlq_n_u32(vcvtq_u32_f32(b), 3));
		vst1q_u32(out, pa);
		vst1q_u32(out + 4, pb);
		at = vdupq_lane_u32(vget_high_u32(pb), 1);
	}
	return vgetq_lane_u32(at, 0);
}

/// The phase of each of the next n samples, bent by the pitch modulation, and all of them turned on by turn
void Voice::phases(uint32_t* __restrict out, float* __restrict noise, float baseStep, int32_t n, uint32_t turn) {
	alignas(16) Buffer mod;
	const float scale = modPitchScale_;
	switch (preparedFor_.modMode) {
	case ModMode::DECAY:
		if (std::abs(modEnv_ * scale) < 0x1p-20f) {
			modEnv_ = fallenBy(modEnv_, modDcyCoef8_, n);
			break; // It has got there
		}
		if (const float x = modEnv_ * scale; std::abs(x) * (1.f - modDcyCoef8_) < 0.12f && modDcyCoef8_ > 0.88f
		                                     && x < 30.f && baseStep * exp2f(std::max(x, 0.f)) < 2147483520.f) {
			phase_ = fallingPhases(out, n, phase_ + turn, baseStep, x, modDcyCoef_, modDcyCoef8_) - turn;
			modEnv_ = fallenBy(modEnv_, modDcyCoef8_, n);
			return;
		}
		modEnv_ = fillFall(mod.data(), n, modEnv_, modDcyCoef_);
		goto bent;
	case ModMode::SINE: {
		static constexpr uint32x4_t kLanes{0, 1, 2, 3};
		const four::Sine sine;
		U4 a = vmlaq_n_u32(vdupq_n_u32(modPhase_), kLanes, modStep_);
		const U4 on = vdupq_n_u32(modStep_ * 8);
		U4 b = vaddq_u32(a, vdupq_n_u32(modStep_ * 4));
		for (int32_t i = 0; i < n; i += 8) {
			const F4 one = sine(a);
			const F4 two = sine(b);
			vst1q_f32(&mod[i], one);
			vst1q_f32(&mod[i + 4], two);
			a = vaddq_u32(a, on);
			b = vaddq_u32(b, on);
		}
		modPhase_ += modStep_ * static_cast<uint32_t>(n);
		goto bent;
	}
	default:
		if (noiseGain_ > 0.f) {
			// In turn with the noise layer's: this one's first
			alignas(16) std::array<float, 2 * kRoom> both;
			rand_ = Noise::fill<1>(both.data(), 2 * n, rand_);
			for (int32_t i = 0; i < n; i += 4) {
				const float32x4x2_t x = vld2q_f32(&both[2 * i]);
				vst1q_f32(&mod[i], x.val[0]);
				vst1q_f32(noise + i, x.val[1]);
			}
		}
		else {
			rand_ = Noise::fill<1>(mod.data(), n, rand_);
		}
		modState_ = runPole1<false>(modAlpha_, modState_, mod.data(), n);
bent:
		if (scale == 0.f) {
			break;
		}
		uint32x2_t phase = vdup_n_u32(phase_ + turn);
		const four::Exp2 exp2;
		const F4 most = four::held(vdupq_n_f32(2147483520.f));
		const float32x2_t scales = four::held(float32x2_t{scale, baseStep});
		for (int32_t i = 0; i < n; i += 8) {
			F4 a = exp2(vmulq_lane_f32(vld1q_f32(&mod[i]), scales, 0));
			F4 b = exp2(vmulq_lane_f32(vld1q_f32(&mod[i + 4]), scales, 0));
			a = vminq_f32(vmulq_lane_f32(a, scales, 1), most);
			b = vminq_f32(vmulq_lane_f32(b, scales, 1), most);
			U4 pa = vcvtq_u32_f32(a);
			U4 pb = vcvtq_u32_f32(b);
			sumPhases(phase, pa, pb);
			vst1q_u32(out + i, pa);
			vst1q_u32(out + i + 4, pb);
		}
		phase_ = vget_lane_u32(phase, 1) - turn;
		return;
	}
	static constexpr uint32x4_t kLanes{1, 2, 3, 4};
	const uint32_t step = static_cast<uint32_t>(std::min(baseStep, 2147483520.f));
	U4 a = vmlaq_n_u32(vdupq_n_u32(phase_ + turn), kLanes, step);
	const U4 on = vdupq_n_u32(step * 4);
	for (int32_t i = 0; i < n; i += 4) {
		vst1q_u32(out + i, a);
		a = vaddq_u32(a, on);
	}
	phase_ += step * static_cast<uint32_t>(n);
}

void Voice::renderChunk(float baseStep, int32_t* __restrict out, int32_t n) {
	// A layer the mix has turned all the way off isn't rendered: hats and claps are all noise, many kicks all tone.
	// Its envelope still runs, so it comes in right if the mix moves.
	// So with one that has died away, -140 dB before a distortion that turns it up. (Not a tone that takes the noise's
	// random numbers in turn with it.)
	const float gone = 1e-7f / (1.f + distDrive_);
	const bool toneOn =
	    oscGain_ > 0.f && !(oscSynced_ && oscEnv_ * oscGain_ < gone && preparedFor_.modMode != ModMode::NOISE);
	const bool noiseOn = noiseGain_ > 0.f
	                     && !(preparedFor_.noiseEnv == NoiseEnv::EXP && nSynced_ && nEnv_ * noiseGain_ < gone
	                          && preparedFor_.modMode != ModMode::NOISE);
	alignas(16) Buffer x;
	alignas(16) Buffer env;
	alignas(16) Buffer noise;
	envelope(env.data(), n, oscEnv_, oscSynced_, oscAtk_, oscDcy_, oscAtkCoef_, oscDcyCoef_);
	if (toneOn) {
		alignas(16) std::array<uint32_t, kRoom> phase;
		const Wave wave = preparedFor_.wave;
		// A sine starts at its middle, on its way up; the others half way round
		phases(phase.data(), noise.data(), baseStep, n, (wave == Wave::SINE) ? 0x40000000u : 0x80000000u);
		auto each = [&](auto made) __attribute__((always_inline)) {
			for (int32_t i = 0; i < n; i += 8) {
				const F4 a = made(vreinterpretq_s32_u32(vld1q_u32(&phase[i])), vld1q_f32(&env[i]));
				const F4 b = made(vreinterpretq_s32_u32(vld1q_u32(&phase[i + 4])), vld1q_f32(&env[i + 4]));
				vst1q_f32(&x[i], a);
				vst1q_f32(&x[i + 4], b);
			}
		};
		if (wave == Wave::SINE) {
			const four::Sine sine(oscGain_);
			each([&](I4 p, F4 e) __attribute__((always_inline)) {
				return vmulq_f32(sine.round(vsubq_f32(vcvtq_n_f32_s32(vqabsq_s32(p), 30), sine.one)), e);
			});
		}
		else {
			const float32x2_t gain = four::held(vdup_n_f32(oscGain_));
			const F4 one = four::held(vdupq_n_f32(1.f));
			if (wave == Wave::TRIANGLE) {
				each([&](I4 p, F4 e) __attribute__((always_inline)) {
					return vmulq_f32(vsubq_f32(vcvtq_n_f32_s32(vqabsq_s32(p), 30), one), vmulq_lane_f32(e, gain, 0));
				});
			}
			else {
				each([&](I4 p, F4 e) __attribute__((always_inline)) {
					return vmulq_f32(vcvtq_n_f32_s32(p, 31), vmulq_lane_f32(e, gain, 0));
				});
			}
		}
	}

	const NoiseEnv shapeOf = preparedFor_.noiseEnv;
	if (shapeOf == NoiseEnv::EXP) {
		envelope(env.data(), n, nEnv_, nSynced_, nAtk_, nDcy_, nAtkCoef_, nDcyCoef_);
	}
	else if (shapeOf == NoiseEnv::MOD) {
		noiseBursts(env.data(), n);
	}
	else {
		static constexpr float32x4_t kLanes{0.f, 1.f, 2.f, 3.f};
		F4 t = vmulq_n_f32(vaddq_f32(vdupq_n_f32(static_cast<float>(n_)), kLanes), kInvSampleRate);
		for (int32_t i = 0; i < n; i += 4) {
			const F4 up = vmulq_n_f32(t, invLinAtk_);
			const F4 down = vmlsq_n_f32(vdupq_n_f32(1.f), vsubq_f32(t, vdupq_n_f32(linAtk_)), invLinDcy_);
			vst1q_f32(&env[i], vbslq_f32(vcltq_f32(t, vdupq_n_f32(linAtk_)), up, vmaxq_f32(down, vdupq_n_f32(0.f))));
			t = vaddq_f32(t, vdupq_n_f32(4.f * kInvSampleRate));
		}
	}
	if (noiseOn) {
		if (!(toneOn && preparedFor_.modMode == ModMode::NOISE)) {
			rand_ = Noise::fill<1>(noise.data(), n, rand_);
		}
		// With the filter off its biquad passes the noise straight through, so skip it
		if (filterNoise_) {
			runPole2(noiseFilter_, nz_.data(), noise.data(), n);
		}
		const float32x2_t gain = vdup_n_f32(noiseGain_);
		for (int32_t i = 0; i < n; i += 8) {
			const F4 a = vmulq_lane_f32(vld1q_f32(&env[i]), gain, 0);
			const F4 b = vmulq_lane_f32(vld1q_f32(&env[i + 4]), gain, 0);
			const F4 na = vld1q_f32(&noise[i]);
			const F4 nb = vld1q_f32(&noise[i + 4]);
			vst1q_f32(&x[i], toneOn ? vmlaq_f32(vld1q_f32(&x[i]), na, a) : vmulq_f32(na, a));
			vst1q_f32(&x[i + 4], toneOn ? vmlaq_f32(vld1q_f32(&x[i + 4]), nb, b) : vmulq_f32(nb, b));
		}
	}

	if (!toneOn && !noiseOn) {
		x.fill(0.f);
	}
	if (distDrive_ > 0.f) {
		distort(x.data(), n);
	}
	if (useEq_) {
		runPole2(eq_, ez_.data(), x.data(), n);
	}
	for (int32_t i = 0; i < n; i += 8) {
		vst1q_s32(out + i, vcvtq_n_s32_f32(vmulq_n_f32(vld1q_f32(&x[i]), level_), 31)); // It clips at 1
		vst1q_s32(out + i + 4, vcvtq_n_s32_f32(vmulq_n_f32(vld1q_f32(&x[i + 4]), level_), 31));
	}
}

void Voice::distort(float* __restrict x, int32_t n) const {
	const F4 third = vdupq_n_f32(kOneThird);
	if (distDrive_ < 1.f) {
		const F4 top = vdupq_n_f32(distClip_);
		const F4 bottom = vnegq_f32(top);
		const F4 bias = vdupq_n_f32(-distBias_ * distGain_);
		const float32x2_t gains{distGain_, distDrive_ * distGain_};
		for (int32_t i = 0; i < n; i += 8) {
			F4 a = vminq_f32(vmaxq_f32(vsubq_f32(vld1q_f32(x + i), third), bottom), top);
			F4 b = vminq_f32(vmaxq_f32(vsubq_f32(vld1q_f32(x + i + 4), third), bottom), top);
			const F4 cubeA = vmulq_f32(a, vmlsq_f32(vabsq_f32(a), a, a));
			const F4 cubeB = vmulq_f32(b, vmlsq_f32(vabsq_f32(b), b, b));
			a = vmlaq_lane_f32(vmlaq_lane_f32(bias, a, gains, 0), cubeA, gains, 1);
			b = vmlaq_lane_f32(vmlaq_lane_f32(bias, b, gains, 0), cubeB, gains, 1);
			vst1q_f32(x + i, a);
			vst1q_f32(x + i + 4, b);
		}
		return;
	}
	// Both halves of it, whose biases cancel
	const F4 one = vdupq_n_f32(1.f);
	const F4 minus = vdupq_n_f32(-1.f);
	const float32x2_t gains{distDrive_, 0.5f * distGain_};
	auto half = [&](F4 c) __attribute__((always_inline)) {
		c = vminq_f32(vmaxq_f32(c, minus), one);
		return vmlaq_f32(c, c, vmlsq_f32(vabsq_f32(c), c, c));
	};
	for (int32_t i = 0; i < n; i += 4) {
		const F4 a = vmulq_lane_f32(vld1q_f32(x + i), gains, 0);
		const F4 pos = half(vsubq_f32(a, third));
		const F4 neg = half(vaddq_f32(a, third)); // the other way up
		vst1q_f32(x + i, vmulq_lane_f32(vaddq_f32(pos, neg), gains, 1));
	}
}

/// The modulated noise envelope: held through its attack, then falling in bursts
void Voice::noiseBursts(float* __restrict out, int32_t n) {
	const int32_t held = std::clamp<int32_t>(samplesTo(nAtk_) - static_cast<int32_t>(n_), 0, n);
	if (held < n) {
		const float dt = static_cast<float>(n_ + held) * kInvSampleRate - nAtk_;
		if (!nSynced_) {
			nEnv_ = std::pow(kEnvFloor, dt / nDcy_);
			nSynced_ = true;
		}
		nEnv_ = fillFall(out + held, n - held, nEnv_, nDcyCoef_);
		if (ringPeriod_ > 0.f) {
			// A cosine through each burst period: a burst at each end
			auto turn = [](float cycles) {
				return static_cast<uint32_t>((cycles - static_cast<float>(static_cast<int32_t>(cycles)))
				                             * 4294967040.f);
			};
			const four::Sine sine;
			const uint32_t step = turn(kInvSampleRate * invRingPeriod_);
			static constexpr uint32x4_t kLanes{0, 1, 2, 3};
			U4 a = vmlaq_n_u32(vdupq_n_u32(0x40000000u + turn(dt * invRingPeriod_)), kLanes, step);
			U4 b = vaddq_u32(a, vdupq_n_u32(step * 4));
			const U4 on = vdupq_n_u32(step * 8);
			for (int32_t i = held; i < n; i += 8) {
				const F4 ca = vmulq_n_f32(sine(a), ringGain_);
				const F4 cb = vmulq_n_f32(sine(b), ringGain_);
				vst1q_f32(out + i, vmulq_f32(vld1q_f32(out + i), ca));
				vst1q_f32(out + i + 4, vmulq_f32(vld1q_f32(out + i + 4), cb));
				a = vaddq_u32(a, on);
				b = vaddq_u32(b, on);
			}
		}
	}
	std::fill(out, out + held, 1.f);
}

bool Voice::quiet() const {
	return finished_ || static_cast<float>(n_) * kInvSampleRate > quietTime_;
}

} // namespace deluge::dsp::drum_synth::gin
