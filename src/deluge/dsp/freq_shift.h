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

// SHIFT mod FX: a three-band frequency shifter, ported from the SHIFT motion type in KALI SMASH (also by
// thisisbribery).
//
// Per side: DC blocker -> Hilbert allpass pair (the analytic signal, re + j im) -> two crossovers applied to re and im
// alike (250 Hz and 2.5 kHz; low = LP, high = HP of the rest, mid = what's left, so the bands sum back exactly) ->
// each band multiplied by its own complex oscillator -> real part. A positive offset moves every frequency in the band
// up by that many Hz, so harmonics stop lining up; a negative one moves them down, and past 0 Hz they fold back.
//
// Controls (all from the normal mod FX knobs):
//  DEPTH    the amount: 0 = dry, the shift grows over the whole travel, the wet comes in over the first quarter
//  RATE     glide time towards a new amount, 30 ms .. 2.4 s
//  FEEDBACK runs the output back in through 30 ms, so each pass shifts again; comes in with DEPTH
//  OFFSET   morphs between two sets of band offsets: A = +90 / -300 / -1500 Hz, B = -190 / +900 / +2500 Hz
// In stereo, R's oscillators run 90 degrees ahead of L's.
//
// It lives in its own heap block (about 17 kB), allocated only while a sound or clip has SHIFT selected.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

#include "dsp/stereo_sample.h"

namespace deluge::dsp {

class FreqShift {
public:
	struct Controls {
		float amount;   // 0..1
		float glide;    // 0..1
		float feedback; // 0..1
		float morph;    // 0..1
	};

	FreqShift() { reset(); }

	void reset() {
		for (int32_t c = 0; c < 2; c++) {
			hil_[c] = Hilbert{};
			dcX_[c] = dcY_[c] = 0.f;
			for (int32_t k = 0; k < 2; k++) {
				xoLo_[c][k] = Svf2{};
				xoHi_[c][k] = Svf2{};
			}
			std::fill(std::begin(buf_[c]), std::end(buf_[c]), 0.f);
		}
		for (int32_t b = 0; b < 3; b++) {
			oscC_[b] = 1.f;
			oscS_[b] = 0.f;
			shiftCur_[b] = 0.f;
		}
		w_ = 0;
		wet_ = fb_ = 0.f;
		started = true;
	}

	/// unit: the buffer's level that counts as a full-scale signal (only the soft clip in the feedback path cares)
	void process(std::span<StereoSample> buffer, const Controls& k, bool stereo, float unit) {
		const float a = std::clamp(k.amount, 0.f, 1.f);
		const float wetTarget = a < 0.01f ? 0.f : std::clamp((a - 0.01f) * 4.f, 0.f, 1.f);
		const float fbTarget = std::clamp(k.feedback, 0.f, 1.f) * 0.9f * std::clamp(a * 2.f, 0.f, 1.f);
		const float morph = std::clamp(k.morph, 0.f, 1.f);
		float shiftTgt[3];
		for (int32_t b = 0; b < 3; b++) {
			shiftTgt[b] = a * (kShiftA[b] + (kShiftB[b] - kShiftA[b]) * morph);
		}
		const float glideSec = 0.03f * std::exp(std::clamp(k.glide, 0.f, 1.f) * 4.38202663f); // 30 ms * 80^g
		const float glideCoef = 1.f - std::exp(-1.f / (glideSec * kSampleRate));
		// R's oscillators turned 90 degrees
		constexpr float rotC = 0.f;
		constexpr float rotS = 1.f;

		const float toF = 1.f / unit;
		const float invToF = unit;
		const float wInc = 2.f * 3.14159265f / kSampleRate;
		const int32_t channels = stereo ? 2 : 1;

		// wet and feedback glide per block (about 50 ms to settle); their level corrections follow them
		wet_ += (wetTarget - wet_) * blockGlide(buffer.size());
		fb_ += (fbTarget - fb_) * blockGlide(buffer.size());
		// shifted copies don't cancel like a comb does, so feedback piles up power: take it back out
		const float fbQ = std::sqrt(1.f - fb_ * fb_);
		const float fbComp = fbQ * std::sqrt(fbQ); // (1 - fb^2)^0.75
		// dry and shifted are unrelated, so a straight crossfade dips 3 dB halfway: hold the power instead
		const float blendG = 1.f / std::sqrt(1.f - 2.f * wet_ + 2.f * wet_ * wet_);

		for (StereoSample& s : buffer) {
			// glide each band towards its offset, then step its oscillator (sin/cos of the step by series,
			// renormalised every sample so it never drifts)
			for (int32_t b = 0; b < 3; b++) {
				shiftCur_[b] += (shiftTgt[b] - shiftCur_[b]) * glideCoef;
				const float d = shiftCur_[b] * wInc;
				const float d2 = d * d;
				const float cd = 1.f - d2 * (0.5f - d2 * 0.0416667f);
				const float sd = d * (1.f - d2 * (0.1666667f - d2 * 0.0083333f));
				const float c = oscC_[b] * cd - oscS_[b] * sd;
				const float sn = oscC_[b] * sd + oscS_[b] * cd;
				const float g = 1.5f - 0.5f * (c * c + sn * sn);
				oscC_[b] = c * g;
				oscS_[b] = sn * g;
			}
			const int32_t rd = (w_ - kFeedbackDelay) & (kLen - 1);

			float x[2] = {static_cast<float>(s.l) * toF, static_cast<float>(s.r) * toF};
			float out[2];
			for (int32_t c = 0; c < channels; c++) {
				// DC blocker (~10 Hz): DC would otherwise come out as a steady tone at the low band's offset
				const float xd = x[c] - dcX_[c] + 0.9987f * dcY_[c];
				dcX_[c] = x[c];
				dcY_[c] = xd;
				const float u = xd + fb_ * fastTanh(buf_[c][rd]);
				float re, im;
				hil_[c].process(u, re, im);
				float lr, li, hr, hi, dummy;
				xoLo_[c][0].process(re, lo_, lr, dummy);
				xoLo_[c][1].process(im, lo_, li, dummy);
				const float rr = re - lr;
				const float ri = im - li;
				xoHi_[c][0].process(rr, hi_, dummy, hr);
				xoHi_[c][1].process(ri, hi_, dummy, hi);
				const float br[3] = {lr, rr - hr, hr};
				const float bi[3] = {li, ri - hi, hi};
				float y = 0.f;
				for (int32_t b = 0; b < 3; b++) {
					float oc = oscC_[b];
					float os = oscS_[b];
					if (c != 0) {
						const float t = oc * rotC - os * rotS;
						os = oc * rotS + os * rotC;
						oc = t;
					}
					y += br[b] * oc + bi[b] * os;
				}
				buf_[c][w_] = y;
				y *= fbComp;
				out[c] = (x[c] + wet_ * (y - x[c])) * blendG;
			}
			if (!stereo) {
				out[1] = out[0];
			}
			s.l = toQ31(out[0] * invToF);
			s.r = toQ31(out[1] * invToF);
			w_ = (w_ + 1) & (kLen - 1);
		}
	}

	bool started = false;

private:
	static constexpr float kSampleRate = 44100.f;
	static constexpr int32_t kLen = 2048;
	static constexpr int32_t kFeedbackDelay = 1323; // 30 ms
	static constexpr float kShiftA[3] = {90.f, -300.f, -1500.f};
	static constexpr float kShiftB[3] = {-190.f, 900.f, 2500.f};

	static float fastTanh(float x) {
		if (x > 3.f) {
			return 1.f;
		}
		if (x < -3.f) {
			return -1.f;
		}
		const float x2 = x * x;
		return x * (27.f + x2) / (27.f + 9.f * x2);
	}

	/// the per-block step of a one-pole that settles in about 50 ms
	static float blockGlide(size_t n) { return std::min(static_cast<float>(n) * (1.f / 2205.f), 1.f); }

	static int32_t toQ31(float v) { return static_cast<int32_t>(std::clamp(v, -2147483520.f, 2147483520.f)); }

	struct Hilbert {
		// Olli Niemitalo's 4+4 allpass 90-degree pair, coefficients squared. Path A carries a 1-sample delay.
		float ax1[4] = {}, ax2[4] = {}, ay1[4] = {}, ay2[4] = {};
		float bx1[4] = {}, bx2[4] = {}, by1[4] = {}, by2[4] = {};
		float aDel = 0.f;
		void process(float x, float& re, float& im) {
			static constexpr float ca[4] = {0.4794009f, 0.8762185f, 0.9765976f, 0.9974993f};
			static constexpr float cb[4] = {0.1617585f, 0.7330289f, 0.9453497f, 0.9905992f};
			float a = x;
			float b = x;
			for (int32_t k = 0; k < 4; k++) {
				const float ya = ca[k] * (a + ay2[k]) - ax2[k];
				ax2[k] = ax1[k];
				ax1[k] = a;
				ay2[k] = ay1[k];
				ay1[k] = ya;
				a = ya;
				const float yb = cb[k] * (b + by2[k]) - bx2[k];
				bx2[k] = bx1[k];
				bx1[k] = b;
				by2[k] = by1[k];
				by1[k] = yb;
				b = yb;
			}
			re = aDel;
			aDel = a;
			im = b;
		}
	};

	struct SvfCoefs {
		float a1, a2, a3; // a1 = 1 / (1 + g (g + sqrt 2)), a2 = g a1, a3 = g a2, with g = tan(pi f / 44100)
	};

	// 2-pole TPT state variable filter (Butterworth), lowpass and highpass outputs
	struct Svf2 {
		float ic1 = 0.f, ic2 = 0.f;
		void process(float x, const SvfCoefs& k, float& lp, float& hp) {
			const float v3 = x - ic2;
			const float v1 = k.a1 * ic1 + k.a2 * v3;
			const float v2 = ic2 + k.a2 * ic1 + k.a3 * v3;
			ic1 = 2.f * v1 - ic1;
			ic2 = 2.f * v2 - ic2;
			lp = v2;
			hp = x - 1.4142136f * v1 - v2;
		}
	};

	// the crossovers
	static constexpr SvfCoefs lo_ = {0.975128072f, 0.0173683623f, 0.000309354247f}; // 250 Hz
	static constexpr SvfCoefs hi_ = {0.777023785f, 0.139865792f, 0.0251761146f};    // 2.5 kHz

	Hilbert hil_[2];
	Svf2 xoLo_[2][2], xoHi_[2][2];
	float dcX_[2], dcY_[2];
	float oscC_[3], oscS_[3], shiftCur_[3];
	float buf_[2][kLen];
	int32_t w_ = 0;
	float wet_ = 0.f, fb_ = 0.f;
};

} // namespace deluge::dsp
