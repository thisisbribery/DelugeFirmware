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

// Master clipper / limiter at the very end of the song chain, after the master compressor and before the codec.
// The clip curves come from the SQUASH section of KALI SMASH (also by thisisbribery). Without it, anything over
// full scale hits the plain integer clip on the way to the codec.
//
// DRIVE pushes 0..+24 dB in, CEILING sets where the output stops (-12..0 dBFS). The curves run at 2x (linear-phase
// halfband up and down) so the clipping harmonics don't fold back down. LIMIT is a peak limiter with 0.7 ms lookahead
// instead of a curve, with a hard clip at the ceiling after it for the little it lets through. Every type has the same
// latency (51 samples, 1.2 ms), so changing type mid-song is seamless; turning it on or off crossfades over 12 ms from
// filters already primed with the last few samples, so that doesn't click either. OFF touches nothing, so old songs
// sound exactly as before.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>

#include "dsp/stereo_sample.h"

namespace deluge::dsp {

enum class MasterClipType : uint8_t { OFF, SOFT, TANH, HARD, TAPE, FOLD, LIMIT };
constexpr int32_t kNumMasterClipTypes = 7;

class MasterClip {
public:
	static constexpr int32_t kMinCeilingDb = -12;
	static constexpr int32_t kMaxDriveDb = 24;
	/// Full scale in the song's rendering buffer: the output stage halves it and shifts left 8 into the codec's 32 bits
	static constexpr float kUnit = 16777216.f;

	MasterClipType type = MasterClipType::OFF;
	int32_t driveDb = 0;    // 0..24
	int32_t ceilingDb = -1; // -12..0

	static const char* getName(MasterClipType t) {
		static const char* const names[] = {"off", "soft", "tanh", "hard", "tape", "fold", "limit"};
		return names[static_cast<int32_t>(t)];
	}
	static MasterClipType fromName(const char* s) {
		for (int32_t i = 0; i < kNumMasterClipTypes; i++) {
			if (!strcmp(s, getName(static_cast<MasterClipType>(i)))) {
				return static_cast<MasterClipType>(i);
			}
		}
		return MasterClipType::OFF;
	}

	void process(std::span<StereoSample> buffer) {
		const bool active = type != MasterClipType::OFF;
		if (!active && fade_ <= 0.f) {
			running_ = false;
			remember(buffer);
			return;
		}
		if (active) {
			activeType_ = type;
		}
		const MasterClipType t = activeType_;

		const float driveTarget = dbToGain(static_cast<float>(std::clamp<int32_t>(driveDb, 0, kMaxDriveDb)));
		const float ceilTarget =
		    dbToGain(static_cast<float>(std::clamp<int32_t>(ceilingDb, kMinCeilingDb, 0))) * 0.999f;
		if (!running_) {
			// coming on from OFF: start the drive and ceiling where they're set, and prime the lookahead and filters
			// with the last samples that went past, so the processed path is already up to speed for the crossfade
			drive_ = driveTarget;
			ceil_ = ceilTarget;
			reset();
			float pl[kHistory], pr[kHistory], ol[kHistory], orr[kHistory];
			for (int32_t i = 0; i < kHistory; i++) {
				const int32_t j = (histPos_ + i) % kHistory;
				pl[i] = histL_[j] * drive_;
				pr[i] = histR_[j] * drive_;
			}
			for (int32_t i = 0; i < kHistory; i += kMaxBlock) {
				chain(t, pl + i, pr + i, ol + i, orr + i, kMaxBlock, ceil_);
			}
			running_ = true;
		}

		const float fadeStep = active ? kFadeStep : -kFadeStep;
		size_t done = 0;
		while (done < buffer.size()) {
			const int32_t n = static_cast<int32_t>(std::min<size_t>(kMaxBlock, buffer.size() - done));
			StereoSample* s = &buffer[done];

			// drive glides per sample, the ceiling per block (it only moves in 1 dB menu steps)
			const float dStep = (driveTarget - drive_) / static_cast<float>(n);
			ceil_ += (ceilTarget - ceil_) * 0.25f;
			if (std::fabs(ceilTarget - ceil_) < 1e-6f) {
				ceil_ = ceilTarget;
			}

			float inL[kMaxBlock], inR[kMaxBlock];
			constexpr float kIn = 1.f / kUnit;
			for (int32_t i = 0; i < n; i++) {
				drive_ += dStep;
				inL[i] = static_cast<float>(s[i].l) * kIn * drive_;
				inR[i] = static_cast<float>(s[i].r) * kIn * drive_;
			}

			float outL[kMaxBlock], outR[kMaxBlock];
			chain(t, inL, inR, outL, outR, n, ceil_);

			// the filters ring a hair over the ceiling on hard edges, so a last plain clamp
			const float lim = ceil_ * kUnit;
			if (fade_ >= 1.f && active) {
				for (int32_t i = 0; i < n; i++) {
					s[i].l = static_cast<int32_t>(std::clamp(outL[i] * kUnit, -lim, lim));
					s[i].r = static_cast<int32_t>(std::clamp(outR[i] * kUnit, -lim, lim));
				}
			}
			else { // crossfading with the untouched signal, on the way in or out
				for (int32_t i = 0; i < n; i++) {
					fade_ = std::clamp(fade_ + fadeStep, 0.f, 1.f);
					const float wet = fade_ * fade_ * (3.f - 2.f * fade_);
					const float pl = std::clamp(outL[i] * kUnit, -lim, lim);
					const float pr = std::clamp(outR[i] * kUnit, -lim, lim);
					s[i].l = static_cast<int32_t>(static_cast<float>(s[i].l) + wet * (pl - static_cast<float>(s[i].l)));
					s[i].r = static_cast<int32_t>(static_cast<float>(s[i].r) + wet * (pr - static_cast<float>(s[i].r)));
				}
			}
			done += n;
		}
	}

private:
	static constexpr int32_t kMaxBlock = 32;        // keeps the stack buffers under 1.3 kB
	static constexpr int32_t kLookahead = 32;       // 0.73 ms
	static constexpr int32_t kHistory = 64;         // more than the lookahead plus the filters' 19 samples
	static constexpr float kFadeStep = 1.f / 512.f; // 12 ms

	/// lookahead (and the limiter, for LIMIT), 2x up, the curve, 2x down
	void chain(MasterClipType t, float* inL, float* inR, float* outL, float* outR, int32_t n, float c) {
		const float invC = 1.f / c;
		limit(inL, inR, n, c, t == MasterClipType::LIMIT);

		float upL[2 * kMaxBlock], upR[2 * kMaxBlock];
		up_.process(inL, inR, upL, upR, n);
		switch (t) {
		case MasterClipType::SOFT:
			shapeBlock<MasterClipType::SOFT>(upL, upR, 2 * n, c, invC);
			break;
		case MasterClipType::TANH:
			shapeBlock<MasterClipType::TANH>(upL, upR, 2 * n, c, invC);
			break;
		case MasterClipType::TAPE:
			shapeBlock<MasterClipType::TAPE>(upL, upR, 2 * n, c, invC);
			break;
		case MasterClipType::FOLD:
			shapeBlock<MasterClipType::FOLD>(upL, upR, 2 * n, c, invC);
			break;
		default: // HARD, and the safety clip after LIMIT
			shapeBlock<MasterClipType::HARD>(upL, upR, 2 * n, c, invC);
			break;
		}
		down_.process(upL, upR, outL, outR, n);
	}

	/// While OFF: keep the last kHistory samples (at no gain) to prime the filters with when it comes back on
	void remember(std::span<StereoSample> buffer) {
		constexpr float kIn = 1.f / kUnit;
		const size_t start = buffer.size() > kHistory ? buffer.size() - kHistory : 0;
		for (size_t i = start; i < buffer.size(); i++) {
			histL_[histPos_] = static_cast<float>(buffer[i].l) * kIn;
			histR_[histPos_] = static_cast<float>(buffer[i].r) * kIn;
			histPos_ = (histPos_ + 1) % kHistory;
		}
	}

	static float dbToGain(float db) { return std::exp(db * 0.11512925465f); }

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

	// (15z - 10z^3 + 3z^5) / 8 on [-1, 1]
	static float quinticClip(float x) {
		const float z = x * (8.f / 15.f);
		if (z >= 1.f) {
			return 1.f;
		}
		if (z <= -1.f) {
			return -1.f;
		}
		const float z2 = z * z;
		return z * (1.875f + z2 * (-1.25f + 0.375f * z2));
	}

	static float cubic(float z) { return z * (1.5f - 0.5f * z * z); }

	template <MasterClipType T>
	static void shapeBlock(float* l, float* r, int32_t n, float c, float invC) {
		for (int32_t i = 0; i < n; i++) {
			l[i] = shape<T>(l[i] * invC) * c;
			r[i] = shape<T>(r[i] * invC) * c;
		}
	}

	/// u is the signal in units of the ceiling; returns the same units, never past 1
	template <MasterClipType T>
	static float shape(float u) {
		const float au = std::fabs(u);
		float y;
		switch (T) {
		case MasterClipType::SOFT: // linear to 0.8, cubic knee into the ceiling
			y = au < 0.8f ? au : (au < 1.1f ? 0.8f + 0.2f * cubic((au - 0.8f) / 0.3f) : 1.f);
			break;
		case MasterClipType::TANH: // linear to 0.7, tanh shoulder
			y = au < 0.7f ? au : 0.7f + 0.3f * fastTanh((au - 0.7f) / 0.3f);
			break;
		case MasterClipType::TAPE: // earlier, rounder bend
			y = au < 0.5f ? au : 0.5f + 0.5f * quinticClip((au - 0.5f) * 2.f);
			break;
		case MasterClipType::FOLD: { // folds back down from the ceiling (triangle of period 4, au >= 0)
			if (au < 1.f) {
				y = au;
				break;
			}
			float v = au + 1.f;
			v -= 4.f * static_cast<float>(static_cast<int32_t>(v * 0.25f));
			y = std::fabs(v < 2.f ? v - 1.f : 3.f - v);
			break;
		}
		default: // HARD
			y = au < 1.f ? au : 1.f;
			break;
		}
		return u < 0.f ? -y : y;
	}

	/// Lookahead delay, and the peak limiter for LIMIT: gain needed for each incoming sample, held for the lookahead,
	/// reached by the time that sample comes out of the delay; 80 ms release.
	void limit(float* l, float* r, int32_t n, float ceil, bool limiting) {
		constexpr float kAttack = 0.145f;    // 1 - e^(-5/32): 99% of the way within the lookahead
		constexpr float kRelease = 0.00026f; // ~80 ms
		for (int32_t i = 0; i < n; i++) {
			const float pk = std::max(std::fabs(l[i]), std::fabs(r[i]));
			// the only divide, and only while over; the other types just get the delay (the gain eases back to 1)
			const float need = (limiting && pk > ceil) ? ceil / pk : 1.f;
			if (need <= held_) {
				held_ = need;
				holdLeft_ = kLookahead;
			}
			else if (holdLeft_ > 0) {
				holdLeft_--;
			}
			else {
				held_ = need;
			}
			gain_ += (held_ - gain_) * (held_ < gain_ ? kAttack : kRelease);

			const float dl = delayL_[delayPos_];
			const float dr = delayR_[delayPos_];
			delayL_[delayPos_] = l[i];
			delayR_[delayPos_] = r[i];
			delayPos_ = (delayPos_ + 1) % kLookahead;
			l[i] = dl * gain_;
			r[i] = dr * gain_;
		}
	}

	void reset() {
		up_ = {};
		down_ = {};
		std::fill(std::begin(delayL_), std::end(delayL_), 0.f);
		std::fill(std::begin(delayR_), std::end(delayR_), 0.f);
		delayPos_ = 0;
		held_ = gain_ = 1.f;
		holdLeft_ = 0;
	}

	// Kaiser halfband, 39 taps (beta 6.5) at 96 kHz: -0.16 dB at 20 kHz, -67 dB stopband. Even-index taps, doubled
	// for the interpolator's gain; the centre tap is 0.5.
	static constexpr int32_t kHbLen = 39;
	static constexpr int32_t kHbTaps = (kHbLen + 1) / 2; // 20
	static constexpr int32_t kHbHalf = kHbTaps / 2;      // 10
	static constexpr int32_t kHbK = (kHbLen - 3) / 4;    // 9
	static constexpr float kHb[kHbHalf] = {-0.000315222069f, 0.00158999396f, -0.00447230511f, 0.0099596253f,
	                                       -0.0194072471f,   0.0348199745f,  -0.0598166679f,  0.103173537f,
	                                       -0.196884858f,    0.631359872f};

	struct Up2 {
		float hl[2 * kHbTaps] = {}, hr[2 * kHbTaps] = {};
		int32_t pos = 0;
		void process(const float* inL, const float* inR, float* outL, float* outR, int32_t n) {
			for (int32_t i = 0; i < n; i++) {
				pos = pos == 0 ? kHbTaps - 1 : pos - 1;
				hl[pos] = hl[pos + kHbTaps] = inL[i];
				hr[pos] = hr[pos + kHbTaps] = inR[i];
				const float* wl = &hl[pos];
				const float* wr = &hr[pos];
				float al = 0.f, ar = 0.f;
				for (int32_t j = 0; j < kHbHalf; j++) {
					al += kHb[j] * (wl[j] + wl[kHbTaps - 1 - j]);
					ar += kHb[j] * (wr[j] + wr[kHbTaps - 1 - j]);
				}
				outL[2 * i] = al;
				outR[2 * i] = ar;
				outL[2 * i + 1] = wl[kHbK];
				outR[2 * i + 1] = wr[kHbK];
			}
		}
	};

	struct Down2 {
		float el[2 * kHbTaps] = {}, er[2 * kHbTaps] = {}, ol[2 * kHbTaps] = {}, orr[2 * kHbTaps] = {};
		int32_t pos = 0;
		void process(const float* inL, const float* inR, float* outL, float* outR, int32_t n) {
			for (int32_t i = 0; i < n; i++) {
				pos = pos == 0 ? kHbTaps - 1 : pos - 1;
				el[pos] = el[pos + kHbTaps] = inL[2 * i];
				er[pos] = er[pos + kHbTaps] = inR[2 * i];
				ol[pos] = ol[pos + kHbTaps] = inL[2 * i + 1];
				orr[pos] = orr[pos + kHbTaps] = inR[2 * i + 1];
				const float* wl = &el[pos];
				const float* wr = &er[pos];
				float al = 0.f, ar = 0.f;
				for (int32_t j = 0; j < kHbHalf; j++) {
					al += kHb[j] * (wl[j] + wl[kHbTaps - 1 - j]);
					ar += kHb[j] * (wr[j] + wr[kHbTaps - 1 - j]);
				}
				outL[i] = 0.5f * (al + ol[pos + kHbK + 1]);
				outR[i] = 0.5f * (ar + orr[pos + kHbK + 1]);
			}
		}
	};

	MasterClipType activeType_ = MasterClipType::TANH;
	bool running_ = false;
	float fade_ = 0.f;
	float histL_[kHistory] = {}, histR_[kHistory] = {};
	int32_t histPos_ = 0;
	float drive_ = 1.f, ceil_ = 0.89f * 0.999f;
	Up2 up_;
	Down2 down_;
	float delayL_[kLookahead] = {}, delayR_[kLookahead] = {};
	int32_t delayPos_ = 0, holdLeft_ = 0;
	float held_ = 1.f, gain_ = 1.f;
};

} // namespace deluge::dsp
