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

void render(Voice& voice, const Settings& settings, uint32_t baseIncrement, float env, float* out, int32_t n) {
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
