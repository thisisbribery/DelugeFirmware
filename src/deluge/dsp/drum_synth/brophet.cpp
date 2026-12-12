/*
 * BROPHET: the voice of Pro-54, Cmajor's port of Native Instruments' Pro-53, as a Deluge synth engine.
 *
 * Portions Copyright (C) 2024 Cmajor Software Ltd (Pro-54, GPL-3.0), originally Native Instruments' Pro-53.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The oscillators below are Pro-54's "old" oscillators (the ones it plays: its newer ones are switched off), with its
 * anti-aliasing, osc A's sync to osc B, and poly mod, translated from Cmajor line for line. Modified: the wheel mod,
 * LFO, envelopes, glide, unison, filter and delay are gone (the Deluge has its own); osc B's DC is taken out of the
 * mix; the phases run as 32 bit integers (a cycle 2^32, as the Deluge's oscillators), so the per sample tests (wrap,
 * pulse edge, triangle bottom) are integer compares: on the A9 each float compare waits for its flags.
 */

#include "dsp/drum_synth/brophet.h"
#include <algorithm>
#include <arm_neon.h>
#include <bit>
#include <cmath>

namespace deluge::dsp::drum_synth::brophet {

namespace {

/// min / max through NEON: no compare, so no wait for the compare's flags (VFP has no scalar min or max)
[[gnu::always_inline]] inline float fastClamp(float x, float lo, float hi) {
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), vdup_n_f32(hi)), 0);
}
[[gnu::always_inline]] inline float fastMax(float x, float lo) {
	return vget_lane_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), 0);
}

[[gnu::always_inline]] inline float sgn(float x) {
	return x >= 0 ? 1.0f : -1.0f;
}

[[gnu::always_inline]] inline float getPhase(float ph2) {
	if (ph2 >= 1.0f) {
		return ph2 - 2.0f;
	}
	if (ph2 <= -1.0f) {
		return ph2 + 2.0f;
	}
	return ph2;
}

/// The 32-bit noise shift register Pro-54 uses
[[gnu::always_inline]] inline uint32_t nextNoise(uint32_t w) {
	const uint32_t feedback = ((w ^ (w >> 5) ^ (w >> 13)) & 1u) << 31;
	return (w >> 1) | feedback;
}

float unitRandom(uint32_t& seed) {
	seed = seed * 1664525u + 1013904223u;
	return static_cast<float>(seed >> 8) * (1.f / 8388608.f) - 1.f; // -1 to 1
}

/// Middle C as a phase increment, for osc B off the keys
constexpr float kMiddleCIncrement = 261.625565f / 44100.f * 4294967296.f;

/// A phase (a cycle 2^32) as Pro-54's -1 to 1, and back
[[gnu::always_inline]] inline float phaseF(uint32_t p) {
	return static_cast<float>(static_cast<int32_t>(p)) * (1.f / 2147483648.f);
}
[[gnu::always_inline]] inline uint32_t phaseI(float ph) {
	return static_cast<uint32_t>(static_cast<int32_t>(fastClamp(ph, -1.f, 0.99999994f) * 2147483648.f));
}
/// Pro-54's f (a cycle being 2) as a phase step; 1 or more (the oscillator stops) as 2^31 or more
[[gnu::always_inline]] inline uint32_t stepI(float f) {
	return std::max<uint32_t>(static_cast<uint32_t>(fastClamp(f, 0.f, 1.5f) * 2147483648.f), 1u);
}
/// 0 < d < inc, d and inc as signed phases: Pro-54's x * (x - f) < 0, for x within the last step
[[gnu::always_inline]] inline bool within(uint32_t d, uint32_t inc) {
	return d - 1u < inc - 1u;
}
/// sgn(a - b) >= 0 for two phases (a - b not wrapped)
[[gnu::always_inline]] inline bool notBelow(uint32_t a, uint32_t b) {
	return static_cast<int32_t>(a) >= static_cast<int32_t>(b);
}
constexpr float kSignF[2] = {-1.f, 1.f};
/// x != 0 as an integer test: a float compare in the loop would wait on the FPU's flags
[[gnu::always_inline]] inline bool nonZero(float x) {
	return (std::bit_cast<uint32_t>(x) << 1) != 0u;
}

/// mixDc() with its clamps and tests done without float compares (each waits on the FPU's flags on the A9)
[[gnu::always_inline]] inline float mixDcNoFlags(const Settings& s) {
	const float pulseA = s.oscillatorA_PulseActive ? -s.mixerOscillatorA * fastClamp(s.pwA, -1.f, 1.f) : 0.f;
	const float pulseB = nonZero(s.oscillatorB_PulseA) ? 0.5f + 0.5f * fastClamp(s.pwB, -1.f, 1.f) : 0.f;
	return (pulseA + s.mixerOscillatorB * (s.oscillatorB_SawA - pulseB)) * (1.f - 0.171f);
}

/// x > 0 as an integer test, for x not negative zero or NaN
[[gnu::always_inline]] inline bool positive(float x) {
	return std::bit_cast<int32_t>(x) > 0;
}

/// Phases (a cycle 2^32) as Pro-54's -1 to 1, four at a time (as phaseF)
[[gnu::always_inline]] inline float32x4_t phaseF4(uint32x4_t p) {
	return vcvtq_n_f32_s32(vreinterpretq_s32_u32(p), 31);
}
/// Pro-54's -1 to 1 as phases, four at a time (as phaseI)
[[gnu::always_inline]] inline uint32x4_t phaseI4(float32x4_t ph) {
	const float32x4_t c = vminq_f32(vmaxq_f32(ph, vdupq_n_f32(-1.f)), vdupq_n_f32(0.99999994f));
	return vreinterpretq_u32_s32(vcvtq_n_s32_f32(c, 31));
}
/// within() four at a time: all ones where 0 < d < inc (incMinus1 = inc - 1)
[[gnu::always_inline]] inline uint32x4_t within4(uint32x4_t d, uint32x4_t incMinus1) {
	return vcltq_u32(vsubq_u32(d, vdupq_n_u32(1u)), incMinus1);
}
/// +1 where a >= b (as signed phases), else -1: kSignF[notBelow(a, b)] four at a time
[[gnu::always_inline]] inline float32x4_t sign4(uint32x4_t a, uint32x4_t b) {
	return vbslq_f32(vcgeq_s32(vreinterpretq_s32_u32(a), vreinterpretq_s32_u32(b)), vdupq_n_f32(1.f),
	                 vdupq_n_f32(-1.f));
}
/// {x, 0, 0, 0}
[[gnu::always_inline]] inline float32x4_t first(float x) {
	return vsetq_lane_f32(x, vdupq_n_f32(0.f), 0);
}
} // namespace

void trigger(Voice& v, float analog, uint32_t seed) {
	// Pro-53's Analog knob: up to about a quarter tone of drift on each oscillator and 10x as much on the poly mod
	// depth (it also drifts the filter, which here is the Deluge's)
	const float tune = (analog > 0.f) ? expf(5.f * analog) * 0.19205f : 0.f;
	v.driftA = 0.01f * tune * unitRandom(seed);
	v.driftB = 0.01f * tune * unitRandom(seed);
	v.pmEnvRnd = 1.f + 0.1f * tune * unitRandom(seed);
	// Free running oscillators: each note catches them somewhere
	v.phaseA = phaseI(unitRandom(seed) * 0.999f);
	v.phaseB = phaseI(unitRandom(seed) * 0.999f);
	v.oscillatorA_Saw_AA2 = v.oscillatorA_Pulse_AA2 = 0.f;
	v.oscillatorB_Saw_AA2 = v.oscillatorB_Pulse_AA2 = 0.f;
	v.eqLast = 0.f;
	v.noise = seed | 1u;
	v.started = false;
}

float mixDc(const Settings& s) {
	// Over a cycle osc A's pulse averages -pw (its saw 0); osc B's saw 0.5, its pulse 0.5 + 0.5 pw, its triangle 0, and
	// its pulse and triangle are subtracted. Then the EQ, whose gain at DC is 1 - 0.171.
	const float pulseA = s.oscillatorA_PulseActive ? -s.mixerOscillatorA * std::clamp(s.pwA, -1.f, 1.f) : 0.f;
	const float pulseB = (s.oscillatorB_PulseA != 0.f) ? 0.5f + 0.5f * std::clamp(s.pwB, -1.f, 1.f) : 0.f;
	return (pulseA + s.mixerOscillatorB * (s.oscillatorB_SawA - pulseB)) * (1.f - 0.171f);
}

Pitch pitchFor(const Voice& v, const Settings& settings, uint32_t baseIncrement) {
	// Osc A at the Deluge's pitch, osc B against it (or against middle C off the keys); a cycle is 2 here
	const float baseA = static_cast<float>(baseIncrement) * (1.f / 2147483648.f);
	const float baseB = (settings.keysB ? static_cast<float>(baseIncrement) : kMiddleCIncrement) * (1.f / 2147483648.f);
	return {baseA * exp2f(v.driftA * (1.f / 12.f)), baseB * exp2f((settings.semitonesB + v.driftB) * (1.f / 12.f))};
}

// The per sample code (step1 below) is v1.63's, unchanged. Runs of four samples in which no oscillator edge falls (no
// wrap, pulse edge, triangle bottom or sync, osc A running) go four at a time in NEON lanes instead: the same
// arithmetic in the same order in each lane, so the output is the same to the bit. The four are worked out first and
// then tested: on an edge they are thrown away and run one at a time. On the A9 each sample of the per sample code is
// one long chain (osc B, poly mod, osc A's pulse width back to an integer, its sign, the mixer); four lanes share one
// chain. No loop unswitching: GCC would copy the loops once per setting (29 KB of code); the settings are tested per
// four.
[[gnu::noinline, gnu::hot, gnu::optimize("no-unswitch-loops")]] void
render(Voice& voice, const Settings& settings, Pitch pitch, float env, float* out, int32_t n) {
	// Work on a copy: out is floats too, so writing it could (as far as the compiler knows) change the voice, which
	// would make it reload and store every phase and anti-aliasing term each sample. A local stays in registers.
	Voice v = voice;
	v.oscillatorA_F = pitch.a;
	v.oscillatorB_F = pitch.b;

	// The mixer levels and pulse widths ramp across the buffer, as Pro-54 smooths its knobs
	const float sawA = settings.mixerOscillatorA * settings.sawActiveA;
	if (!v.started) {
		v.mixA = settings.mixerOscillatorA;
		v.sawA = sawA;
		v.mixB = settings.mixerOscillatorB;
		v.pwA = settings.pwA;
		v.pwB = settings.pwB;
		v.started = true;
	}
	const float step = (n > 0) ? 1.f / static_cast<float>(n) : 0.f;
	const float dMixA = (settings.mixerOscillatorA - v.mixA) * step;
	const float dSawA = (sawA - v.sawA) * step;
	const float dMixB = (settings.mixerOscillatorB - v.mixB) * step;
	const float dPwA = (settings.pwA - v.pwA) * step;
	// The saws' anti-aliasing lands each wrap a sample late, which leaves a DC of their phase step: taken out too
	const float dc =
	    mixDcNoFlags(settings)
	    + (1.f - 0.171f)
	          * (sawA * v.oscillatorA_F + settings.mixerOscillatorB * settings.oscillatorB_SawA * v.oscillatorB_F);

	float mixA = v.mixA;
	float sawLevelA = v.sawA;
	float mixerB = v.mixB;
	float pwA = v.pwA;
	const float polymodB = settings.polymodOscillatorB;
	const float polymodEnv = settings.polymodEnvelopeF * env * v.pmEnvRnd;
	const float mixerNoise = settings.mixerNoise;

	// Everything the loop tests that holds for the buffer, worked out here
	const bool pulseA = settings.oscillatorA_PulseActive;
	const bool syncOn = settings.oscillatorSyncActive;
	const float fmPm = settings.oscillatorA_FM_PM;
	const float pwPm = settings.oscillatorA_PW_PM;
	const float sawB = settings.oscillatorB_SawA;
	const bool triB = settings.oscillatorB_TriA;
	const bool pulseB = nonZero(settings.oscillatorB_PulseA);
	const bool noiseOn = nonZero(mixerNoise);

	// Osc B: its frequency holds for the buffer. It runs when heard, when it poly mods osc A or when osc A syncs to it;
	// otherwise its phase just moves on.
	const float fB = fastMax(v.oscillatorB_F, 0.f);
	const bool bStopped = std::bit_cast<int32_t>(fB) >= std::bit_cast<int32_t>(1.f); // fB >= 1 (fB is 0 or more)
	const bool runB =
	    !bStopped
	    && (syncOn || nonZero(polymodB)
	        || ((nonZero(v.mixB) || nonZero(settings.mixerOscillatorB)) && (nonZero(sawB) || triB || pulseB)));
	const uint32_t incB = bStopped ? 0u : stepI(fB);
	const float rcpB = positive(fB) ? 1.f / fB : 0.f; // one divide here, not one per pulse edge
	// Osc B's pulse width as a phase, ramped (the knob is -1 to 1 already)
	const uint32_t pwBFrom = phaseI(v.pwB);
	const int32_t dPwB = static_cast<int32_t>(
	    (fastClamp(settings.pwB, -1.f, 0.99999994f) - fastClamp(v.pwB, -1.f, 0.99999994f)) * step * 2147483648.f);

	// Osc A's frequency moves every sample only when osc B poly mods it; its pulse width likewise, or while its knob
	// moves
	const bool fmPerSample = nonZero(fmPm) && nonZero(polymodB);
	const bool pwPerSample = pulseA && ((nonZero(pwPm) && nonZero(polymodB)) || nonZero(dPwA));
	const float fAHeld = fastMax(v.oscillatorA_F * (1.0f + fmPm * polymodEnv), 0.0f);
	const uint32_t incAHeld = stepI(fAHeld);
	const float rcpAHeld = positive(fAHeld) ? 1.f / fAHeld : 0.f;
	const uint32_t pwAHeld = phaseI(pwA + pwPm * polymodEnv);

	uint32_t pA = v.phaseA, pB = v.phaseB, pwBI = pwBFrom;
	float sawAA2A = v.oscillatorA_Saw_AA2, pulseAA2A = v.oscillatorA_Pulse_AA2;
	float sawAA2B = v.oscillatorB_Saw_AA2, pulseAA2B = v.oscillatorB_Pulse_AA2;
	float eqLast = v.eqLast;
	uint32_t noise = v.noise;

	if (!runB) {
		pB = bStopped ? 0u : pB + incB * static_cast<uint32_t>(n);
		sawAA2B = pulseAA2B = 0.f;
	}

	// One sample, as v1.63's loop
	auto step1 = [&](int32_t i) __attribute__((always_inline)) {
		mixA += dMixA;
		sawLevelA += dSawA;
		mixerB += dMixB;
		pwA += dPwA;

		float OscB_Saw = 0.f, OscB_Pulse = 0.f, OscB_Tri = 0.f, OscA_Saw, OscA_Pulse = 0.f;
		bool oscillatorSyncNow = false;
		float Osc_Sync_x = 0.f;

		// Oscillator B
		if (runB) {
			const float f = fB;
			const uint32_t before = pB;
			pB += incB;
			pwBI += static_cast<uint32_t>(dPwB);
			const float ph = phaseF(pB);
			if (static_cast<int32_t>(pB) < static_cast<int32_t>(before)) [[unlikely]] { // ph_mask_p=1, dn_mask=1
				oscillatorSyncNow = syncOn;                                             // Sync OSC-A now if sync is on

				float d = 1.0f + ph; // float d = 1 - ph_abs;
				float x = d * rcpB;
				float x_1 = x - 1.0f;
				Osc_Sync_x = x;

				const float aa_dn_1 = (2.0f - x * x); // first part of anti-aliasing
				const float y_saw = ph + sawAA2B + aa_dn_1;
				const float aa_dn_2 = x_1 * x_1;
				sawAA2B = aa_dn_2;                // second part of anti-aliasing, use once then reset
				OscB_Saw = sawB * (y_saw + 1.0f); // add one to give correct modulation DC offset

				if (pulseB) {
					const float ph2_sign = kSignF[notBelow(pB, pwBI)];
					const uint32_t ph3 = pB - pwBI; // getPhase(ph - pw)
					if (within(ph3, incB)) {        // up_mask=1
						const float x3 = phaseF(ph3) * rcpB;
						const float x3_1 = x3 - 1.0f;
						const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
						const float aa_up_2 = x3_1 * x3_1;
						const float y_pulse = ph2_sign + pulseAA2B + aa_dn_1 - aa_up_1;
						pulseAA2B = aa_dn_2 - aa_up_2;      // second part of anti-aliasing, use once then reset
						OscB_Pulse = 0.5f - 0.5f * y_pulse; // add one to give correct modulation DC offset
					}
					else {
						const float y_pulse = ph2_sign + pulseAA2B + aa_dn_1;
						pulseAA2B = aa_dn_2;                // second part of anti-aliasing, reset
						OscB_Pulse = 0.5f - 0.5f * y_pulse; // add one to give correct modulation DC offset
					}
				}

				if (triB) {
					const float aa_top = (x * (2.0f - x) - 1.0f);
					if (within(pB, incB)) { // btm_mask=1
						const float aa_btm = (1.0f - rcpB * (2.0f + rcpB));
						OscB_Tri = 0.5f - (0.5f * f - ph) - f * (aa_top - aa_btm);
					}
					else { // btm_mask=0
						OscB_Tri = 0.5f - (0.5f * f - ph) - f * (aa_top);
					}
				}
			}
			else {
				const float y_saw = ph + sawAA2B;
				sawAA2B = 0;                      // second part of anti-aliasing, reset
				OscB_Saw = sawB * (y_saw + 1.0f); // add one to give correct modulation DC offset

				if (pulseB) {
					const float ph2_sign = kSignF[notBelow(pB, pwBI)];
					const uint32_t ph3 = pB - pwBI;
					float y_pulse = ph2_sign + pulseAA2B;
					pulseAA2B = 0;                        // second part of anti-aliasing, reset
					if (within(ph3, incB)) [[unlikely]] { // up_mask=1
						const float x3 = phaseF(ph3) * rcpB;
						const float x3_1 = x3 - 1.0f;
						y_pulse -= (2.0f - x3 * x3); // first part of anti-aliasing
						pulseAA2B = -(x3_1 * x3_1);  // second part of anti-aliasing, use once then reset
					}
					OscB_Pulse = 0.5f - 0.5f * y_pulse;
				}

				if (triB) {
					const float ph_sign = kSignF[static_cast<int32_t>(pB) >= 0]; // for tri
					OscB_Tri = 0.5f + ph_sign * (0.5f * f - ph);
					if (within(pB, incB)) [[unlikely]] { // btm_mask=1
						const float x5 = ph * rcpB;
						OscB_Tri += f * (x5 * (2.0f - x5) - 1.0f);
					}
				}
			}
		}

		// Poly Mod
		const float OscB_PulseTri = OscB_Pulse + OscB_Tri;
		const float PolyMod = polymodB * (OscB_Saw + OscB_PulseTri) + polymodEnv;

		// Oscillator A
		{
			float f = fAHeld;
			uint32_t incA = incAHeld;
			if (fmPerSample) {
				f = fastMax(v.oscillatorA_F * (1.0f + fmPm * PolyMod), 0.0f);
				incA = stepI(f);
			}
			uint32_t pwAI = pwAHeld;
			if (pwPerSample) {
				pwAI = phaseI(pwA + pwPm * PolyMod);
			}

			if (incA >= 0x80000000u) [[unlikely]] { // f_mask=0
				pA = 0;
				OscA_Saw = 0.0f;
				OscA_Pulse = 0.0f;
			}
			else if (oscillatorSyncNow) [[unlikely]] {
				// Rare (once a cycle of osc B): Pro-54's float maths, then back to the integer phase
				float ph = phaseF(pA) + f;
				const float ph_pwm = phaseF(pwAI);
				const float x_snc = Osc_Sync_x;
				const float x_snc_1 = x_snc - 1.0f;
				const float d_snc = x_snc * f;
				const float snc_ph = d_snc - 1.0f;
				const float ph_adj = ph - d_snc;

				if (ph_adj >= 1.0f) //  ph_mask_p=1, dn_mask=1
				{
					ph = ph - 2.0f;

					const float ph_abs = std::fabs(ph);
					const float d = 1.0f - ph_abs;
					const float f_rcp = 1.0f / f; // reciprocal estimate operator
					const float x = d * f_rcp;
					const float x_1 = x - 1.0f;

					float ph2 = ph;
					const float ph_snc_change = (snc_ph - ph);
					ph = ph + ph_snc_change;

					const float snc_aa_amp = (-0.5f) * ph_snc_change;

					const float aa_dn_1 = (2.0f - x * x);          // first part of anti-aliasing
					const float aa_snc_1 = (2.0f - x_snc * x_snc); // first part of anti-aliasing
					const float aa_snc_1_saw = aa_snc_1 * snc_aa_amp;

					const float aa_dn_2 = x_1 * x_1;          // second part of anti-aliasing, use once then reset
					const float aa_snc_2 = x_snc_1 * x_snc_1; // second part of anti-aliasing, use once then reset
					const float aa_snc_2_saw =
					    aa_snc_2 * snc_aa_amp; // second part of anti-aliasing, use once then reset

					const float y_saw = ph + sawAA2A + aa_dn_1 + aa_snc_1_saw;
					sawAA2A = aa_dn_2 + aa_snc_2_saw;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						ph2 = ph2 - ph_pwm;

						const float ph3 = getPhase(ph2);
						float ph4 = ph2 + ph_snc_change;

						float aa_up_snc_1 = 0.0f, aa_up_snc_2 = 0.0f; // Cmajor starts a variable at 0
						if (ph4 * (ph4 + ph_snc_change - f) < 0.0f)   // up_snc_mask=1
						{
							float x4 = std::fabs(ph4) * f_rcp;
							float x4_1 = x4 - 1.0f;
							aa_up_snc_1 = (2.0f - x4 * x4); // first part of anti-aliasing
							aa_up_snc_2 = x4_1 * x4_1;      // second part of anti-aliasing, use once then reset
						}

						float aa_snc_1_pulse = 0.0f, aa_snc_2_pulse = 0.0f;
						if ((ph2 - d_snc) > 0.0f) // snc_pulse_mask=1
						{
							aa_snc_1_pulse = aa_snc_1;
							aa_snc_2_pulse = aa_snc_2;
						}

						const float ph2_sign = sgn(ph - ph_pwm);
						float pulse_aa_2 = pulseAA2A;

						if ((ph3 - d_snc) * (ph3 - f) < 0.0f) // up_mask=1
						{
							const float ph3_abs = std::fabs(ph3);
							const float x3 = ph3_abs * f_rcp;
							const float x3_1 = x3 - 1.0f;
							const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
							const float aa_up_2 = x3_1 * x3_1;      // second part of anti-aliasing, use once then reset
							const float y_pulse =
							    ph2_sign + pulse_aa_2 + aa_dn_1 - aa_up_1 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 = aa_dn_2 - aa_up_2 - aa_up_snc_2
							             + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						else {
							const float y_pulse = ph2_sign + pulse_aa_2 + aa_dn_1 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 = aa_dn_2 - aa_up_snc_2
							             + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						pulseAA2A = pulse_aa_2;
					}
				}
				else // dn_mask=0
				{
					float ph2 = ph;
					const float ph_snc_change = (snc_ph - ph);
					ph = ph + ph_snc_change;

					const float snc_aa_amp = (-0.5f) * ph_snc_change;

					const float aa_snc_1 = (2.0f - x_snc * x_snc); // first part of anti-aliasing
					const float aa_snc_1_saw = aa_snc_1 * snc_aa_amp;

					const float aa_snc_2 = x_snc_1 * x_snc_1; // second part of anti-aliasing, use once then reset
					const float aa_snc_2_saw =
					    aa_snc_2 * snc_aa_amp; // second part of anti-aliasing, use once then reset

					const float y_saw = ph + sawAA2A + aa_snc_1_saw;
					sawAA2A = aa_snc_2_saw;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						ph2 = ph2 - ph_pwm;

						const float ph3 = getPhase(ph2);
						const float ph4 = ph2 + ph_snc_change;
						float aa_up_snc_1 = 0.0f, aa_up_snc_2 = 0.0f; // Cmajor starts a variable at 0

						if (ph4 * (ph4 + ph_snc_change - f) < 0.0f) // up_snc_mask=1
						{
							const float x4 = std::fabs(ph4) / f;
							const float x4_1 = x4 - 1.0f;
							aa_up_snc_1 = (2.0f - x4 * x4); // first part of anti-aliasing
							aa_up_snc_2 = x4_1 * x4_1;      // second part of anti-aliasing, use once then reset
						}

						float aa_snc_1_pulse = 0.0f, aa_snc_2_pulse = 0.0f;
						if ((ph2 - d_snc) > 0.0f) // snc_pulse_mask=1
						{
							aa_snc_1_pulse = aa_snc_1;
							aa_snc_2_pulse = aa_snc_2;
						}

						const float ph2_sign = sgn(ph - ph_pwm);
						float pulse_aa_2 = pulseAA2A;

						if ((ph3 - d_snc) * (ph3 - f) < 0.0f) // up_mask=1
						{
							const float ph3_abs = std::fabs(ph3);
							const float x3 = ph3_abs / f;
							const float x3_1 = x3 - 1.0f;
							const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
							const float aa_up_2 = x3_1 * x3_1;      // second part of anti-aliasing, use once then reset
							const float y_pulse = ph2_sign + pulse_aa_2 - aa_up_1 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 = -aa_up_2 - aa_up_snc_2
							             + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						else {
							const float y_pulse = ph2_sign + pulse_aa_2 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 =
							    -aa_up_snc_2 + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}

						pulseAA2A = pulse_aa_2;
					}
				}
				pA = phaseI(ph); // the sync's new phase, snc_ph
			}
			else // no sync
			{
				const uint32_t before = pA;
				pA += incA;
				const float ph = phaseF(pA);
				if (static_cast<int32_t>(pA) < static_cast<int32_t>(before)) [[unlikely]] { // ph_mask_p=1, dn_mask=1
					const float d = 1.0f + ph;                                              // float d = 1 - ph_abs;
					const float f_rcp = fmPerSample ? 1.0f / f : rcpAHeld; // reciprocal estimate operator
					const float x = d * f_rcp;
					const float x_1 = x - 1.0f;
					const float aa_dn_1 = (2.0f - x * x); // first part of anti-aliasing
					const float aa_dn_2 = x_1 * x_1;      // second part of anti-aliasing, use once then reset

					const float y_saw = ph + sawAA2A + aa_dn_1;
					sawAA2A = aa_dn_2;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						const float ph2_sign = kSignF[notBelow(pA, pwAI)];
						const uint32_t ph3 = pA - pwAI; // getPhase(ph - pw)
						float pulse_aa_2 = pulseAA2A;

						if (within(ph3, incA)) // up_mask=1
						{
							const float x3 = phaseF(ph3) * f_rcp;
							const float x3_1 = x3 - 1.0f;
							const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
							const float aa_up_2 = x3_1 * x3_1;      // second part of anti-aliasing, use once then reset
							const float y_pulse = ph2_sign + pulse_aa_2 + aa_dn_1 - aa_up_1;
							pulse_aa_2 = aa_dn_2 - aa_up_2; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						else {
							const float y_pulse = ph2_sign + pulse_aa_2 + aa_dn_1;
							pulse_aa_2 = aa_dn_2; // second part of anti-aliasing, reset
							OscA_Pulse = mixA * y_pulse;
						}
						pulseAA2A = pulse_aa_2;
					}
				}
				else // dn_mask=0
				{
					const float y_saw = ph + sawAA2A;
					sawAA2A = 0;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						const float ph2_sign = kSignF[notBelow(pA, pwAI)];
						const uint32_t ph3 = pA - pwAI;
						float y_pulse = ph2_sign + pulseAA2A;
						pulseAA2A = 0;                        // second part of anti-aliasing, use once then reset
						if (within(ph3, incA)) [[unlikely]] { // up_mask=1
							const float x3 = phaseF(ph3) * (fmPerSample ? 1.0f / f : rcpAHeld);
							const float x3_1 = x3 - 1.0f;
							y_pulse -= (2.0f - x3 * x3); // first part of anti-aliasing
							pulseAA2A = -(x3_1 * x3_1);  // second part of anti-aliasing, use once then reset
						}
						OscA_Pulse = mixA * y_pulse;
					}
				}
			}
		}

		// EQ: boosts the top (up to 3.1 dB at Nyquist) to make up for the anti-aliasing
		const float EQ_In = OscA_Pulse + OscA_Saw + mixerB * (OscB_Saw - OscB_PulseTri);
		float y = EQ_In + -0.171f * eqLast - dc;
		eqLast = EQ_In;

		// Noise, then the mixer (no noise heard: its register rests)
		if (noiseOn) {
			noise = nextNoise(noise);
			y += mixerNoise * (-0.5f + static_cast<float>(noise & 1u));
		}
		out[i] = y;
	};

	// Four at a time, unless osc A is held stopped (its frequency at or above the sample rate's half). Four samples
	// with an edge, and the last few of the buffer, go one at a time (step1).
	const bool quad = fmPerSample || incAHeld < 0x80000000u;
	const bool ramps = nonZero(dMixA) || nonZero(dSawA) || nonZero(dMixB) || nonZero(dPwA);
	// A level held at zero is left out: its term would only add a zero (x + 0 is x)
	const bool sawAHeard = ramps || nonZero(sawLevelA);
	const bool mixBHeard = ramps || nonZero(mixerB);
	const uint32x4_t k1234 = {1u, 2u, 3u, 4u};
	const uint32x4_t incB4 = vmulq_n_u32(k1234, incB);
	const uint32x4_t incA4 = vmulq_n_u32(k1234, incAHeld);
	const uint32x4_t dPwB4 = vmulq_n_u32(k1234, static_cast<uint32_t>(dPwB));
	const float halfFB = 0.5f * fB;
	int32_t i = 0;
	while (true) {
		if (quad && i + 4 <= n) {
			// Into the lanes: what the last sample left (an anti-aliasing term lands on the first sample only)
			float32x4_t aaSawA = first(sawAA2A), aaPulseA = first(pulseAA2A);
			float32x4_t aaSawB = first(sawAA2B), aaPulseB = first(pulseAA2B);
			float32x4_t eqPrev = vdupq_n_f32(eqLast); // lane 3: the sample before
			uint32x4_t pAPrev = vdupq_n_u32(pA);      // lane 3: osc A's phase
			uint32x4_t pBPrev = vdupq_n_u32(pB);      // lane 3: osc B's phase
			float32x4_t mixA4 = vdupq_n_f32(mixA), sawLevel4 = vdupq_n_f32(sawLevelA);
			float32x4_t mixB4 = vdupq_n_f32(mixerB), pwA4 = vdupq_n_f32(pwA);
			bool moved = false;
			do {
				float mixAN = mixA, sawLevelAN = sawLevelA, mixerBN = mixerB, pwAN = pwA;
				if (ramps) {
					// Four sums in a row, as the per sample code
					const float a1 = mixA + dMixA, a2 = a1 + dMixA, a3 = a2 + dMixA, a4 = a3 + dMixA;
					const float s1 = sawLevelA + dSawA, s2 = s1 + dSawA, s3 = s2 + dSawA, s4 = s3 + dSawA;
					const float b1 = mixerB + dMixB, b2 = b1 + dMixB, b3 = b2 + dMixB, b4 = b3 + dMixB;
					const float w1 = pwA + dPwA, w2 = w1 + dPwA, w3 = w2 + dPwA, w4 = w3 + dPwA;
					mixA4 = float32x4_t{a1, a2, a3, a4};
					sawLevel4 = float32x4_t{s1, s2, s3, s4};
					mixB4 = float32x4_t{b1, b2, b3, b4};
					pwA4 = float32x4_t{w1, w2, w3, w4};
					mixAN = a4, sawLevelAN = s4, mixerBN = b4, pwAN = w4;
				}

				// Oscillator B
				const float32x4_t zero = vdupq_n_f32(0.f);
				float32x4_t oscBSaw = zero, oscBPulse = zero, oscBTri = zero;
				uint32x4_t edge = vdupq_n_u32(0u);
				uint32x4_t pB4 = pBPrev;
				if (runB) {
					pB4 = vaddq_u32(vdupq_lane_u32(vget_high_u32(pBPrev), 1), incB4);
					edge = vcltq_s32(vreinterpretq_s32_u32(pB4), vreinterpretq_s32_u32(vextq_u32(pBPrev, pB4, 3)));
					const uint32x4_t incBm1 = vdupq_n_u32(incB - 1u);
					const float32x4_t ph = phaseF4(pB4);
					oscBSaw = vmulq_n_f32(vaddq_f32(vaddq_f32(ph, aaSawB), vdupq_n_f32(1.f)), sawB);
					if (pulseB) {
						const uint32x4_t pw = vaddq_u32(vdupq_n_u32(pwBI), dPwB4);
						edge = vorrq_u32(edge, within4(vsubq_u32(pB4, pw), incBm1));
						const float32x4_t yPulse = vaddq_f32(sign4(pB4, pw), aaPulseB);
						oscBPulse = vsubq_f32(vdupq_n_f32(0.5f), vmulq_n_f32(yPulse, 0.5f));
					}
					if (triB) {
						edge = vorrq_u32(edge, within4(pB4, incBm1));
						const float32x4_t phSign = sign4(pB4, vdupq_n_u32(0u));
						oscBTri = vaddq_f32(vdupq_n_f32(0.5f), vmulq_f32(phSign, vsubq_f32(vdupq_n_f32(halfFB), ph)));
					}
				}

				// Poly Mod
				const float32x4_t pulseTri = vaddq_f32(oscBPulse, oscBTri);
				const float32x4_t polyMod =
				    vaddq_f32(vmulq_n_f32(vaddq_f32(oscBSaw, pulseTri), polymodB), vdupq_n_f32(polymodEnv));

				// Oscillator A
				uint32x4_t incA, pA4;
				if (fmPerSample) {
					const float32x4_t f = vmaxq_f32(
					    vmulq_n_f32(vaddq_f32(vdupq_n_f32(1.f), vmulq_n_f32(polyMod, fmPm)), v.oscillatorA_F), zero);
					incA = vmaxq_u32(vcvtq_n_u32_f32(vminq_f32(vmaxq_f32(f, zero), vdupq_n_f32(1.5f)), 31),
					                 vdupq_n_u32(1u));
					edge = vorrq_u32(edge, vcgeq_u32(incA, vdupq_n_u32(0x80000000u))); // stopped
					uint32x4_t sum = vaddq_u32(incA, vextq_u32(vdupq_n_u32(0u), incA, 3));
					sum = vaddq_u32(sum, vextq_u32(vdupq_n_u32(0u), sum, 2));
					pA4 = vaddq_u32(vdupq_lane_u32(vget_high_u32(pAPrev), 1), sum);
				}
				else {
					incA = vdupq_n_u32(incAHeld);
					pA4 = vaddq_u32(vdupq_lane_u32(vget_high_u32(pAPrev), 1), incA4);
				}
				edge = vorrq_u32(
				    edge, vcltq_s32(vreinterpretq_s32_u32(pA4), vreinterpretq_s32_u32(vextq_u32(pAPrev, pA4, 3))));
				float32x4_t eqIn = zero;
				if (pulseA) {
					const uint32x4_t pw =
					    pwPerSample ? phaseI4(vaddq_f32(pwA4, vmulq_n_f32(polyMod, pwPm))) : vdupq_n_u32(pwAHeld);
					edge = vorrq_u32(edge, within4(vsubq_u32(pA4, pw), vsubq_u32(incA, vdupq_n_u32(1u))));
					eqIn = vmulq_f32(mixA4, vaddq_f32(sign4(pA4, pw), aaPulseA));
				}
				if (sawAHeard) {
					eqIn = vaddq_f32(eqIn, vmulq_f32(sawLevel4, vaddq_f32(phaseF4(pA4), aaSawA)));
				}

				// EQ, noise
				if (mixBHeard) {
					eqIn = vaddq_f32(eqIn, vmulq_f32(mixB4, vsubq_f32(oscBSaw, pulseTri)));
				}
				float32x4_t y =
				    vsubq_f32(vaddq_f32(eqIn, vmulq_n_f32(vextq_f32(eqPrev, eqIn, 3), -0.171f)), vdupq_n_f32(dc));
				if (noiseOn) {
					// After k steps of the shift register its bottom bit is bit k of where it started (k < 32)
					const int32x4_t shifts = {-1, -2, -3, -4};
					const uint32x4_t bits = vandq_u32(vshlq_u32(vdupq_n_u32(noise), shifts), vdupq_n_u32(1u));
					y = vaddq_f32(y, vmulq_n_f32(vaddq_f32(vdupq_n_f32(-0.5f), vcvtq_f32_u32(bits)), mixerNoise));
				}
				vst1q_f32(out + i, y);

				const uint32x2_t e = vorr_u32(vget_low_u32(edge), vget_high_u32(edge));
				if (vget_lane_u32(vpmax_u32(e, e), 0) != 0u) [[unlikely]] {
					break; // an edge (or osc A stopped): these four go one at a time
				}
				// On to the next four: what these leave
				moved = true;
				pAPrev = pA4;
				pBPrev = pB4;
				eqPrev = eqIn;
				aaSawA = aaPulseA = aaSawB = aaPulseB = zero;
				if (runB) {
					pwBI += 4u * static_cast<uint32_t>(dPwB);
				}
				if (noiseOn) {
					noise = nextNoise(nextNoise(nextNoise(nextNoise(noise))));
				}
				mixA = mixAN, sawLevelA = sawLevelAN, mixerB = mixerBN, pwA = pwAN;
				i += 4;
			} while (i + 4 <= n);
			// Out of the lanes
			if (moved) {
				pA = vgetq_lane_u32(pAPrev, 3);
				pB = vgetq_lane_u32(pBPrev, 3);
				eqLast = vgetq_lane_f32(eqPrev, 3);
				sawAA2A = 0.f;
				if (pulseA) {
					pulseAA2A = 0.f;
				}
				if (runB) {
					sawAA2B = 0.f;
					if (pulseB) {
						pulseAA2B = 0.f;
					}
				}
			}
		}
		if (i >= n) {
			break;
		}
		for (const int32_t stop = std::min(i + 4, n); i < stop; i++) {
			step1(i);
		}
	}

	v.phaseA = pA;
	v.phaseB = pB;
	v.oscillatorA_Saw_AA2 = sawAA2A;
	v.oscillatorA_Pulse_AA2 = pulseAA2A;
	v.oscillatorB_Saw_AA2 = sawAA2B;
	v.oscillatorB_Pulse_AA2 = pulseAA2B;
	v.eqLast = eqLast;
	v.noise = noise;
	v.mixA = settings.mixerOscillatorA;
	v.sawA = sawA;
	v.mixB = settings.mixerOscillatorB;
	v.pwA = settings.pwA;
	v.pwB = settings.pwB;
	voice = v;
}

// TEST ONLY: removed at release. v1.63's render, unchanged, for the bench's A/B (cpu_meter kVarOldBrophet).
void renderV163(Voice& voice, const Settings& settings, uint32_t baseIncrement, float env, float* out, int32_t n) {
	// Work on a copy: out is floats too, so writing it could (as far as the compiler knows) change the voice, which
	// would make it reload and store every phase and anti-aliasing term each sample. A local stays in registers.
	Voice v = voice;
	// Osc A at the Deluge's pitch, osc B against it (or against middle C off the keys); a cycle is 2 here
	const float baseA = static_cast<float>(baseIncrement) * (1.f / 2147483648.f);
	const float baseB = (settings.keysB ? static_cast<float>(baseIncrement) : kMiddleCIncrement) * (1.f / 2147483648.f);
	v.oscillatorA_F = baseA * exp2f(v.driftA * (1.f / 12.f));
	v.oscillatorB_F = baseB * exp2f((settings.semitonesB + v.driftB) * (1.f / 12.f));

	// The mixer levels and pulse widths ramp across the buffer, as Pro-54 smooths its knobs
	const float sawA = settings.mixerOscillatorA * settings.sawActiveA;
	if (!v.started) {
		v.mixA = settings.mixerOscillatorA;
		v.sawA = sawA;
		v.mixB = settings.mixerOscillatorB;
		v.pwA = settings.pwA;
		v.pwB = settings.pwB;
		v.started = true;
	}
	const float step = (n > 0) ? 1.f / static_cast<float>(n) : 0.f;
	const float dMixA = (settings.mixerOscillatorA - v.mixA) * step;
	const float dSawA = (sawA - v.sawA) * step;
	const float dMixB = (settings.mixerOscillatorB - v.mixB) * step;
	const float dPwA = (settings.pwA - v.pwA) * step;
	// The saws' anti-aliasing lands each wrap a sample late, which leaves a DC of their phase step: taken out too
	const float dc =
	    mixDc(settings)
	    + (1.f - 0.171f)
	          * (sawA * v.oscillatorA_F + settings.mixerOscillatorB * settings.oscillatorB_SawA * v.oscillatorB_F);

	float mixA = v.mixA;
	float sawLevelA = v.sawA;
	float mixerB = v.mixB;
	float pwA = v.pwA;
	const float polymodB = settings.polymodOscillatorB;
	const float polymodEnv = settings.polymodEnvelopeF * env * v.pmEnvRnd;
	const float mixerNoise = settings.mixerNoise;

	// Everything the loop tests that holds for the buffer, worked out here
	const bool pulseA = settings.oscillatorA_PulseActive;
	const bool syncOn = settings.oscillatorSyncActive;
	const float fmPm = settings.oscillatorA_FM_PM;
	const float pwPm = settings.oscillatorA_PW_PM;
	const float sawB = settings.oscillatorB_SawA;
	const bool triB = settings.oscillatorB_TriA;
	const bool pulseB = nonZero(settings.oscillatorB_PulseA);
	const bool noiseOn = nonZero(mixerNoise);

	// Osc B: its frequency holds for the buffer. It runs when heard, when it poly mods osc A or when osc A syncs to it;
	// otherwise its phase just moves on.
	const float fB = std::max(v.oscillatorB_F, 0.f);
	const bool bStopped = fB >= 1.f;
	const bool runB =
	    !bStopped
	    && (syncOn || nonZero(polymodB)
	        || ((nonZero(v.mixB) || nonZero(settings.mixerOscillatorB)) && (nonZero(sawB) || triB || pulseB)));
	const uint32_t incB = bStopped ? 0u : stepI(fB);
	const float rcpB = (fB > 0.f) ? 1.f / fB : 0.f; // one divide here, not one per pulse edge
	// Osc B's pulse width as a phase, ramped (the knob is -1 to 1 already)
	const uint32_t pwBFrom = phaseI(v.pwB);
	const int32_t dPwB = static_cast<int32_t>(
	    (fastClamp(settings.pwB, -1.f, 0.99999994f) - fastClamp(v.pwB, -1.f, 0.99999994f)) * step * 2147483648.f);

	// Osc A's frequency moves every sample only when osc B poly mods it; its pulse width likewise, or while its knob
	// moves
	const bool fmPerSample = nonZero(fmPm) && nonZero(polymodB);
	const bool pwPerSample = pulseA && ((nonZero(pwPm) && nonZero(polymodB)) || nonZero(dPwA));
	const float fAHeld = fastMax(v.oscillatorA_F * (1.0f + fmPm * polymodEnv), 0.0f);
	const uint32_t incAHeld = stepI(fAHeld);
	const float rcpAHeld = (fAHeld > 0.f) ? 1.f / fAHeld : 0.f;
	const uint32_t pwAHeld = phaseI(pwA + pwPm * polymodEnv);

	uint32_t pA = v.phaseA, pB = v.phaseB, pwBI = pwBFrom;
	float sawAA2A = v.oscillatorA_Saw_AA2, pulseAA2A = v.oscillatorA_Pulse_AA2;
	float sawAA2B = v.oscillatorB_Saw_AA2, pulseAA2B = v.oscillatorB_Pulse_AA2;
	float eqLast = v.eqLast;
	uint32_t noise = v.noise;

	if (!runB) {
		pB = bStopped ? 0u : pB + incB * static_cast<uint32_t>(n);
		sawAA2B = pulseAA2B = 0.f;
	}

	for (int32_t i = 0; i < n; i++) {
		mixA += dMixA;
		sawLevelA += dSawA;
		mixerB += dMixB;
		pwA += dPwA;

		float OscB_Saw = 0.f, OscB_Pulse = 0.f, OscB_Tri = 0.f, OscA_Saw, OscA_Pulse = 0.f;
		bool oscillatorSyncNow = false;
		float Osc_Sync_x = 0.f;

		// Oscillator B
		if (runB) {
			const float f = fB;
			const uint32_t before = pB;
			pB += incB;
			pwBI += static_cast<uint32_t>(dPwB);
			const float ph = phaseF(pB);
			if (static_cast<int32_t>(pB) < static_cast<int32_t>(before)) [[unlikely]] { // ph_mask_p=1, dn_mask=1
				oscillatorSyncNow = syncOn;                                             // Sync OSC-A now if sync is on

				float d = 1.0f + ph; // float d = 1 - ph_abs;
				float x = d * rcpB;
				float x_1 = x - 1.0f;
				Osc_Sync_x = x;

				const float aa_dn_1 = (2.0f - x * x); // first part of anti-aliasing
				const float y_saw = ph + sawAA2B + aa_dn_1;
				const float aa_dn_2 = x_1 * x_1;
				sawAA2B = aa_dn_2;                // second part of anti-aliasing, use once then reset
				OscB_Saw = sawB * (y_saw + 1.0f); // add one to give correct modulation DC offset

				if (pulseB) {
					const float ph2_sign = kSignF[notBelow(pB, pwBI)];
					const uint32_t ph3 = pB - pwBI; // getPhase(ph - pw)
					if (within(ph3, incB)) {        // up_mask=1
						const float x3 = phaseF(ph3) * rcpB;
						const float x3_1 = x3 - 1.0f;
						const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
						const float aa_up_2 = x3_1 * x3_1;
						const float y_pulse = ph2_sign + pulseAA2B + aa_dn_1 - aa_up_1;
						pulseAA2B = aa_dn_2 - aa_up_2;      // second part of anti-aliasing, use once then reset
						OscB_Pulse = 0.5f - 0.5f * y_pulse; // add one to give correct modulation DC offset
					}
					else {
						const float y_pulse = ph2_sign + pulseAA2B + aa_dn_1;
						pulseAA2B = aa_dn_2;                // second part of anti-aliasing, reset
						OscB_Pulse = 0.5f - 0.5f * y_pulse; // add one to give correct modulation DC offset
					}
				}

				if (triB) {
					const float aa_top = (x * (2.0f - x) - 1.0f);
					if (within(pB, incB)) { // btm_mask=1
						const float aa_btm = (1.0f - rcpB * (2.0f + rcpB));
						OscB_Tri = 0.5f - (0.5f * f - ph) - f * (aa_top - aa_btm);
					}
					else { // btm_mask=0
						OscB_Tri = 0.5f - (0.5f * f - ph) - f * (aa_top);
					}
				}
			}
			else {
				const float y_saw = ph + sawAA2B;
				sawAA2B = 0;                      // second part of anti-aliasing, reset
				OscB_Saw = sawB * (y_saw + 1.0f); // add one to give correct modulation DC offset

				if (pulseB) {
					const float ph2_sign = kSignF[notBelow(pB, pwBI)];
					const uint32_t ph3 = pB - pwBI;
					float y_pulse = ph2_sign + pulseAA2B;
					pulseAA2B = 0;                        // second part of anti-aliasing, reset
					if (within(ph3, incB)) [[unlikely]] { // up_mask=1
						const float x3 = phaseF(ph3) * rcpB;
						const float x3_1 = x3 - 1.0f;
						y_pulse -= (2.0f - x3 * x3); // first part of anti-aliasing
						pulseAA2B = -(x3_1 * x3_1);  // second part of anti-aliasing, use once then reset
					}
					OscB_Pulse = 0.5f - 0.5f * y_pulse;
				}

				if (triB) {
					const float ph_sign = kSignF[static_cast<int32_t>(pB) >= 0]; // for tri
					OscB_Tri = 0.5f + ph_sign * (0.5f * f - ph);
					if (within(pB, incB)) [[unlikely]] { // btm_mask=1
						const float x5 = ph * rcpB;
						OscB_Tri += f * (x5 * (2.0f - x5) - 1.0f);
					}
				}
			}
		}

		// Poly Mod
		const float OscB_PulseTri = OscB_Pulse + OscB_Tri;
		const float PolyMod = polymodB * (OscB_Saw + OscB_PulseTri) + polymodEnv;

		// Oscillator A
		{
			float f = fAHeld;
			uint32_t incA = incAHeld;
			if (fmPerSample) {
				f = fastMax(v.oscillatorA_F * (1.0f + fmPm * PolyMod), 0.0f);
				incA = stepI(f);
			}
			uint32_t pwAI = pwAHeld;
			if (pwPerSample) {
				pwAI = phaseI(pwA + pwPm * PolyMod);
			}

			if (incA >= 0x80000000u) [[unlikely]] { // f_mask=0
				pA = 0;
				OscA_Saw = 0.0f;
				OscA_Pulse = 0.0f;
			}
			else if (oscillatorSyncNow) [[unlikely]] {
				// Rare (once a cycle of osc B): Pro-54's float maths, then back to the integer phase
				float ph = phaseF(pA) + f;
				const float ph_pwm = phaseF(pwAI);
				const float x_snc = Osc_Sync_x;
				const float x_snc_1 = x_snc - 1.0f;
				const float d_snc = x_snc * f;
				const float snc_ph = d_snc - 1.0f;
				const float ph_adj = ph - d_snc;

				if (ph_adj >= 1.0f) //  ph_mask_p=1, dn_mask=1
				{
					ph = ph - 2.0f;

					const float ph_abs = std::fabs(ph);
					const float d = 1.0f - ph_abs;
					const float f_rcp = 1.0f / f; // reciprocal estimate operator
					const float x = d * f_rcp;
					const float x_1 = x - 1.0f;

					float ph2 = ph;
					const float ph_snc_change = (snc_ph - ph);
					ph = ph + ph_snc_change;

					const float snc_aa_amp = (-0.5f) * ph_snc_change;

					const float aa_dn_1 = (2.0f - x * x);          // first part of anti-aliasing
					const float aa_snc_1 = (2.0f - x_snc * x_snc); // first part of anti-aliasing
					const float aa_snc_1_saw = aa_snc_1 * snc_aa_amp;

					const float aa_dn_2 = x_1 * x_1;          // second part of anti-aliasing, use once then reset
					const float aa_snc_2 = x_snc_1 * x_snc_1; // second part of anti-aliasing, use once then reset
					const float aa_snc_2_saw =
					    aa_snc_2 * snc_aa_amp; // second part of anti-aliasing, use once then reset

					const float y_saw = ph + sawAA2A + aa_dn_1 + aa_snc_1_saw;
					sawAA2A = aa_dn_2 + aa_snc_2_saw;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						ph2 = ph2 - ph_pwm;

						const float ph3 = getPhase(ph2);
						float ph4 = ph2 + ph_snc_change;

						float aa_up_snc_1 = 0.0f, aa_up_snc_2 = 0.0f; // Cmajor starts a variable at 0
						if (ph4 * (ph4 + ph_snc_change - f) < 0.0f)   // up_snc_mask=1
						{
							float x4 = std::fabs(ph4) * f_rcp;
							float x4_1 = x4 - 1.0f;
							aa_up_snc_1 = (2.0f - x4 * x4); // first part of anti-aliasing
							aa_up_snc_2 = x4_1 * x4_1;      // second part of anti-aliasing, use once then reset
						}

						float aa_snc_1_pulse = 0.0f, aa_snc_2_pulse = 0.0f;
						if ((ph2 - d_snc) > 0.0f) // snc_pulse_mask=1
						{
							aa_snc_1_pulse = aa_snc_1;
							aa_snc_2_pulse = aa_snc_2;
						}

						const float ph2_sign = sgn(ph - ph_pwm);
						float pulse_aa_2 = pulseAA2A;

						if ((ph3 - d_snc) * (ph3 - f) < 0.0f) // up_mask=1
						{
							const float ph3_abs = std::fabs(ph3);
							const float x3 = ph3_abs * f_rcp;
							const float x3_1 = x3 - 1.0f;
							const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
							const float aa_up_2 = x3_1 * x3_1;      // second part of anti-aliasing, use once then reset
							const float y_pulse =
							    ph2_sign + pulse_aa_2 + aa_dn_1 - aa_up_1 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 = aa_dn_2 - aa_up_2 - aa_up_snc_2
							             + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						else {
							const float y_pulse = ph2_sign + pulse_aa_2 + aa_dn_1 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 = aa_dn_2 - aa_up_snc_2
							             + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						pulseAA2A = pulse_aa_2;
					}
				}
				else // dn_mask=0
				{
					float ph2 = ph;
					const float ph_snc_change = (snc_ph - ph);
					ph = ph + ph_snc_change;

					const float snc_aa_amp = (-0.5f) * ph_snc_change;

					const float aa_snc_1 = (2.0f - x_snc * x_snc); // first part of anti-aliasing
					const float aa_snc_1_saw = aa_snc_1 * snc_aa_amp;

					const float aa_snc_2 = x_snc_1 * x_snc_1; // second part of anti-aliasing, use once then reset
					const float aa_snc_2_saw =
					    aa_snc_2 * snc_aa_amp; // second part of anti-aliasing, use once then reset

					const float y_saw = ph + sawAA2A + aa_snc_1_saw;
					sawAA2A = aa_snc_2_saw;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						ph2 = ph2 - ph_pwm;

						const float ph3 = getPhase(ph2);
						const float ph4 = ph2 + ph_snc_change;
						float aa_up_snc_1 = 0.0f, aa_up_snc_2 = 0.0f; // Cmajor starts a variable at 0

						if (ph4 * (ph4 + ph_snc_change - f) < 0.0f) // up_snc_mask=1
						{
							const float x4 = std::fabs(ph4) / f;
							const float x4_1 = x4 - 1.0f;
							aa_up_snc_1 = (2.0f - x4 * x4); // first part of anti-aliasing
							aa_up_snc_2 = x4_1 * x4_1;      // second part of anti-aliasing, use once then reset
						}

						float aa_snc_1_pulse = 0.0f, aa_snc_2_pulse = 0.0f;
						if ((ph2 - d_snc) > 0.0f) // snc_pulse_mask=1
						{
							aa_snc_1_pulse = aa_snc_1;
							aa_snc_2_pulse = aa_snc_2;
						}

						const float ph2_sign = sgn(ph - ph_pwm);
						float pulse_aa_2 = pulseAA2A;

						if ((ph3 - d_snc) * (ph3 - f) < 0.0f) // up_mask=1
						{
							const float ph3_abs = std::fabs(ph3);
							const float x3 = ph3_abs / f;
							const float x3_1 = x3 - 1.0f;
							const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
							const float aa_up_2 = x3_1 * x3_1;      // second part of anti-aliasing, use once then reset
							const float y_pulse = ph2_sign + pulse_aa_2 - aa_up_1 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 = -aa_up_2 - aa_up_snc_2
							             + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						else {
							const float y_pulse = ph2_sign + pulse_aa_2 - aa_up_snc_1 + aa_snc_1_pulse;
							pulse_aa_2 =
							    -aa_up_snc_2 + aa_snc_2_pulse; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}

						pulseAA2A = pulse_aa_2;
					}
				}
				pA = phaseI(ph); // the sync's new phase, snc_ph
			}
			else // no sync
			{
				const uint32_t before = pA;
				pA += incA;
				const float ph = phaseF(pA);
				if (static_cast<int32_t>(pA) < static_cast<int32_t>(before)) [[unlikely]] { // ph_mask_p=1, dn_mask=1
					const float d = 1.0f + ph;                                              // float d = 1 - ph_abs;
					const float f_rcp = fmPerSample ? 1.0f / f : rcpAHeld; // reciprocal estimate operator
					const float x = d * f_rcp;
					const float x_1 = x - 1.0f;
					const float aa_dn_1 = (2.0f - x * x); // first part of anti-aliasing
					const float aa_dn_2 = x_1 * x_1;      // second part of anti-aliasing, use once then reset

					const float y_saw = ph + sawAA2A + aa_dn_1;
					sawAA2A = aa_dn_2;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						const float ph2_sign = kSignF[notBelow(pA, pwAI)];
						const uint32_t ph3 = pA - pwAI; // getPhase(ph - pw)
						float pulse_aa_2 = pulseAA2A;

						if (within(ph3, incA)) // up_mask=1
						{
							const float x3 = phaseF(ph3) * f_rcp;
							const float x3_1 = x3 - 1.0f;
							const float aa_up_1 = (2.0f - x3 * x3); // first part of anti-aliasing
							const float aa_up_2 = x3_1 * x3_1;      // second part of anti-aliasing, use once then reset
							const float y_pulse = ph2_sign + pulse_aa_2 + aa_dn_1 - aa_up_1;
							pulse_aa_2 = aa_dn_2 - aa_up_2; // second part of anti-aliasing, use once then reset
							OscA_Pulse = mixA * y_pulse;
						}
						else {
							const float y_pulse = ph2_sign + pulse_aa_2 + aa_dn_1;
							pulse_aa_2 = aa_dn_2; // second part of anti-aliasing, reset
							OscA_Pulse = mixA * y_pulse;
						}
						pulseAA2A = pulse_aa_2;
					}
				}
				else // dn_mask=0
				{
					const float y_saw = ph + sawAA2A;
					sawAA2A = 0;
					OscA_Saw = sawLevelA * y_saw;

					if (pulseA) {
						const float ph2_sign = kSignF[notBelow(pA, pwAI)];
						const uint32_t ph3 = pA - pwAI;
						float y_pulse = ph2_sign + pulseAA2A;
						pulseAA2A = 0;                        // second part of anti-aliasing, use once then reset
						if (within(ph3, incA)) [[unlikely]] { // up_mask=1
							const float x3 = phaseF(ph3) * (fmPerSample ? 1.0f / f : rcpAHeld);
							const float x3_1 = x3 - 1.0f;
							y_pulse -= (2.0f - x3 * x3); // first part of anti-aliasing
							pulseAA2A = -(x3_1 * x3_1);  // second part of anti-aliasing, use once then reset
						}
						OscA_Pulse = mixA * y_pulse;
					}
				}
			}
		}

		// EQ: boosts the top (up to 3.1 dB at Nyquist) to make up for the anti-aliasing
		const float EQ_In = OscA_Pulse + OscA_Saw + mixerB * (OscB_Saw - OscB_PulseTri);
		float y = EQ_In + -0.171f * eqLast - dc;
		eqLast = EQ_In;

		// Noise, then the mixer (no noise heard: its register rests)
		if (noiseOn) {
			noise = nextNoise(noise);
			y += mixerNoise * (-0.5f + static_cast<float>(noise & 1u));
		}
		out[i] = y;
	}

	v.phaseA = pA;
	v.phaseB = pB;
	v.oscillatorA_Saw_AA2 = sawAA2A;
	v.oscillatorA_Pulse_AA2 = pulseAA2A;
	v.oscillatorB_Saw_AA2 = sawAA2B;
	v.oscillatorB_Pulse_AA2 = pulseAA2B;
	v.eqLast = eqLast;
	v.noise = noise;
	v.mixA = settings.mixerOscillatorA;
	v.sawA = sawA;
	v.mixB = settings.mixerOscillatorB;
	v.pwA = settings.pwA;
	v.pwB = settings.pwB;
	voice = v;
}

} // namespace deluge::dsp::drum_synth::brophet
