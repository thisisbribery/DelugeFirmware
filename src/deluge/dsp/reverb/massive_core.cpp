/*
 * Copyright © 2026 thisisbribery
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

// See massive_core.h. Laws from David Braun's model in the Faust libraries (reverbs.lib, MIT):
//   line i: D * SR * r^k(i) + 33 samples (the first stage +32), r = 1 - warp^3 / sqrt(8)
//   read through a moving first-order Thiran allpass; the loop's own sample is taken off the length
//   LFO: one quadrature sine, lowpassed at 0.25 Hz, excursion (500 / 48000) * SR * depth^2 samples
//   scattering: R(theta) x R(theta) on 4 lanes; theta = pi * density / 4
//   allpass coefficient 0.91 * feedback; the global loop's gain = feedback
//
// Speed: the model works sample by sample. Here every loop is at least kBlock + 1 samples long, so a whole block can
// be read from each line before anything is written: per line the read delay ramps linearly over the block and the
// Thiran coefficient is interpolated between its block-edge values (exact per-sample maths only while TIME glides
// fast), and the scattering runs over the block's samples, which the compiler can vectorise. The LFO and the TIME
// glide run once per block.

#include "dsp/reverb/massive_core.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace deluge::dsp::reverb::massive {

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kSqrt8Inv = 0.35355339f;
constexpr float kMaxModSamples = (500.f / 48000.f) * Core::kSampleRate;
constexpr int B = Core::kBlock;
// Each line's modulation quadrant, from the model
constexpr uint8_t kQuadrant[16] = {0, 2, 1, 3, 1, 3, 0, 2, 2, 0, 3, 1, 3, 1, 2, 0};

constexpr int32_t kLineSize =
    static_cast<int32_t>(Core::kMaxTimeMs * 0.001f * Core::kSampleRate + 33.f + 32.f + kMaxModSamples) + 2 * B + 8;

inline float thiran(float fd) {
	return (1.f - fd) / (1.f + fd);
}

/// R(theta) x R(theta) on four lanes, over n samples
inline void scatter4(float* __restrict a, float* __restrict b, float* __restrict c, float* __restrict d, float cs,
                     float sn, int n) {
	const float cc = cs * cs;
	const float ss = sn * sn;
	const float k = cs * sn;
	for (int t = 0; t < n; t++) {
		const float va = a[t], vb = b[t], vc = c[t], vd = d[t];
		a[t] = cc * va - k * vb - k * vc + ss * vd;
		b[t] = k * va + cc * vb - ss * vc - k * vd;
		c[t] = k * va - ss * vb + cc * vc - k * vd;
		d[t] = ss * va + k * vb + k * vc + cc * vd;
	}
}

/// One-pole damping over a block, in place (state carried in lp)
inline void damp(float* v, float& lp, float k, int n) {
	if (k == 0.f) {
		lp = v[n - 1];
		return;
	}
	float s = lp;
	for (int t = 0; t < n; t++) {
		s = v[t] + k * (s - v[t]);
		v[t] = s;
	}
	lp = s;
}

} // namespace

size_t Core::bytesNeeded() {
	return static_cast<size_t>(kLines) * static_cast<size_t>(kLineSize) * sizeof(float);
}

void Core::init(float* memory) {
	for (int i = 0; i < kLines; i++) {
		lines_[i] = {};
		lines_[i].buf = memory + static_cast<size_t>(i) * kLineSize;
		lines_[i].size = kLineSize;
	}

	// Each line's modulation phase, as the model sets it: modulation = msin * cos(phase) + mcos * sin(phase)
	for (int i = 0; i < kLines; i++) {
		const float phase = kPi * static_cast<float>(kQuadrant[i]) / 2.f;
		float c = std::cos(phase);
		float s = std::sin(phase);
		lines_[i].modSin = std::fabs(c) < 1e-6f ? 0.f : c;
		lines_[i].modCos = std::fabs(s) < 1e-6f ? 0.f : s;
	}

	// LFO smoothing: fi.lowpass(1, 0.25), the bilinear first-order lowpass, run at the block rate
	const float blockRate = kSampleRate / static_cast<float>(B);
	const float wc = std::tan(kPi * 0.25f / blockRate);
	lpB0_ = wc / (1.f + wc);
	lpA1_ = (wc - 1.f) / (wc + 1.f);
	// TIME glides over ~60 ms, and never faster than half a sample per sample, so the pitch bend stays musical
	glideCoef_ = 1.f - std::exp(-1.f / (0.06f * blockRate));
	maxGlide_ = 0.5f * static_cast<float>(B);

	clear();
	primed_ = false;
	set(settings_);
}

void Core::clear() {
	for (int i = 0; i < kLines; i++) {
		std::memset(lines_[i].buf, 0, static_cast<size_t>(lines_[i].size) * sizeof(float));
		lines_[i].y1 = 0.f;
		lines_[i].lp = 0.f;
		lines_[i].pos = 0;
		lines_[i].d = 0.f; // set from the first block's target
	}
	std::memset(fb_, 0, sizeof(fb_));
	std::memset(apY_, 0, sizeof(apY_));
	std::memset(apX_, 0, sizeof(apX_));
	std::memset(hpX1_, 0, sizeof(hpX1_));
	std::memset(hpY1_, 0, sizeof(hpY1_));
	std::memset(lpY1_, 0, sizeof(lpY1_));
	std::memset(inBuf_, 0, sizeof(inBuf_));
	std::memset(outBufL_, 0, sizeof(outBufL_));
	std::memset(outBufR_, 0, sizeof(outBufR_));
	fill_ = 0;
	xPrev_ = 0.f;
	sinX1_ = sinY1_ = cosX1_ = cosY1_ = 0.f;
	primed_ = false;
}

void Core::set(const Settings& s) {
	settings_ = s;
	const float w = std::clamp(s.warp, 0.f, 1.f);
	ratio_ = 1.f - w * w * w * kSqrt8Inv;
	const float theta = kPi * std::clamp(s.density, 0.f, 1.f) / 4.f;
	cosT_ = std::cos(theta);
	sinT_ = std::sin(theta);
	dsmpTarget_ = std::clamp(s.timeMs, 0.f, kMaxTimeMs) * 0.001f * kSampleRate;

	const float fb = std::clamp(s.feedback, 0.f, 1.f);
	apgain_ = 0.91f * fb;
	gg_ = fb;

	hpPole_ = std::exp(-2.f * kPi * std::clamp(s.lowCutHz, 10.f, 2000.f) / kSampleRate);
	lpPole_ = std::exp(-2.f * kPi * std::clamp(s.highCutHz, 200.f, 20000.f) / kSampleRate);
	damp_ = std::clamp(s.damping, 0.f, 1.f) * 0.92f;

	// Wet only: width rotates the pair by (1 - width) * pi / 4
	const float wt = (1.f - std::clamp(s.width, -1.f, 1.f)) * kPi / 4.f;
	cw_ = std::cos(wt);
	sw_ = std::sin(wt);

	const float rate = std::clamp(s.modRateHz, 0.01f, 10.f);
	phaseStep_ = static_cast<uint32_t>(rate * 1073741824.f / kSampleRate + 0.5f);
	const float depth = std::clamp(s.modDepth, 0.f, 1.f);
	amount_ = kMaxModSamples * depth * depth;

	setupLines();
}

void Core::setupLines() {
	for (int i = 0; i < kLines; i++) {
		lineMul_[i] = std::pow(ratio_, static_cast<float>(i));
		lineOff_[i] = i % 4 == 0 ? 65.f : 33.f; // The first stage's lines are 32 samples longer
	}
}

bool Core::fastRead(const Line& l, float dEnd, FastRead& f) {
	const int32_t id = static_cast<int32_t>(l.d - 0.49999f);
	const float fd0 = l.d - static_cast<float>(id);
	const float fd1 = dEnd - static_cast<float>(id);
	// One integer delay holds for the block while the fraction stays well inside the Thiran's happy range
	if (!(fd1 > 0.1f && fd1 < 1.9f)) {
		return false;
	}
	f.a = thiran(fd0);
	f.a1 = thiran(fd1);
	int32_t r = l.pos - id;
	if (r < 0) {
		r += l.size;
	}
	f.r = r;
	return true;
}

void Core::readBlock(Line& l, float dEnd, float* y, int n) {
	const float d0 = l.d;
	const float d1 = dEnd;
	float y1 = l.y1;
	const float* buf = l.buf;
	const int32_t size = l.size;
	FastRead f;
	if (fastRead(l, dEnd, f)) {
		float a = f.a;
		const float da = (f.a1 - a) / static_cast<float>(n);
		int32_t r = f.r;
		int32_t r1 = r == 0 ? size - 1 : r - 1;
		for (int t = 0; t < n; t++) {
			a += da;
			const float v = a * buf[r] + buf[r1] - a * y1;
			y1 = v;
			y[t] = v;
			r1 = r;
			if (++r == size) {
				r = 0;
			}
		}
	}
	else {
		// TIME is gliding: per-sample delay, exact coefficient
		const float step = (d1 - d0) / static_cast<float>(n);
		float d = d0;
		int32_t p = l.pos;
		for (int t = 0; t < n; t++) {
			d += step;
			const int32_t i = static_cast<int32_t>(d - 0.49999f);
			const float a = thiran(d - static_cast<float>(i));
			int32_t r = p - i;
			if (r < 0) {
				r += size;
			}
			const int32_t r1 = r == 0 ? size - 1 : r - 1;
			const float v = a * buf[r] + buf[r1] - a * y1;
			y1 = v;
			y[t] = v;
			if (++p == size) {
				p = 0;
			}
		}
	}
	l.d = d1;
	l.y1 = y1;
}

void Core::readLines(const float* dEnd, float (*y)[kBlock], int n) {
	// Four lines at a time, interleaved: each line's Thiran is a serial chain, so running four side by side lets
	// the FPU pipeline them instead of waiting on one
	int i = 0;
	for (; i + 4 <= kLines; i += 4) {
		FastRead f[4];
		bool fast = true;
		for (int k = 0; k < 4; k++) {
			fast = fastRead(lines_[i + k], dEnd[i + k], f[k]) && fast;
		}
		if (!fast) {
			for (int k = 0; k < 4; k++) {
				readBlock(lines_[i + k], dEnd[i + k], y[i + k], n);
			}
			continue;
		}
		const float invN = 1.f / static_cast<float>(n);
		const float* b0 = lines_[i].buf;
		const float* b1 = lines_[i + 1].buf;
		const float* b2 = lines_[i + 2].buf;
		const float* b3 = lines_[i + 3].buf;
		const int32_t size = lines_[i].size; // every line of a mode is the same size
		int32_t r0 = f[0].r, r1 = f[1].r, r2 = f[2].r, r3 = f[3].r;
		float a0 = f[0].a, a1 = f[1].a, a2 = f[2].a, a3 = f[3].a;
		const float da0 = (f[0].a1 - a0) * invN, da1 = (f[1].a1 - a1) * invN;
		const float da2 = (f[2].a1 - a2) * invN, da3 = (f[3].a1 - a3) * invN;
		float z0 = lines_[i].y1, z1 = lines_[i + 1].y1, z2 = lines_[i + 2].y1, z3 = lines_[i + 3].y1;
		float p0 = b0[r0 == 0 ? size - 1 : r0 - 1];
		float p1 = b1[r1 == 0 ? size - 1 : r1 - 1];
		float p2 = b2[r2 == 0 ? size - 1 : r2 - 1];
		float p3 = b3[r3 == 0 ? size - 1 : r3 - 1];
		float* y0 = y[i];
		float* y1 = y[i + 1];
		float* y2 = y[i + 2];
		float* y3 = y[i + 3];
		for (int t = 0; t < n; t++) {
			a0 += da0;
			a1 += da1;
			a2 += da2;
			a3 += da3;
			const float c0 = b0[r0], c1 = b1[r1], c2 = b2[r2], c3 = b3[r3];
			z0 = a0 * (c0 - z0) + p0;
			z1 = a1 * (c1 - z1) + p1;
			z2 = a2 * (c2 - z2) + p2;
			z3 = a3 * (c3 - z3) + p3;
			y0[t] = z0;
			y1[t] = z1;
			y2[t] = z2;
			y3[t] = z3;
			p0 = c0;
			p1 = c1;
			p2 = c2;
			p3 = c3;
			if (++r0 == size) {
				r0 = 0;
			}
			if (++r1 == size) {
				r1 = 0;
			}
			if (++r2 == size) {
				r2 = 0;
			}
			if (++r3 == size) {
				r3 = 0;
			}
		}
		lines_[i].y1 = z0;
		lines_[i + 1].y1 = z1;
		lines_[i + 2].y1 = z2;
		lines_[i + 3].y1 = z3;
		for (int k = 0; k < 4; k++) {
			lines_[i + k].d = dEnd[i + k];
		}
	}
	for (; i < kLines; i++) {
		readBlock(lines_[i], dEnd[i], y[i], n);
	}
}

void Core::writeBlock(Line& l, const float* in, int n) {
	int32_t p = l.pos;
	const int32_t first = std::min<int32_t>(n, l.size - p);
	std::memcpy(l.buf + p, in, static_cast<size_t>(first) * sizeof(float));
	if (first < n) {
		std::memcpy(l.buf, in + first, static_cast<size_t>(n - first) * sizeof(float));
	}
	p += n;
	if (p >= l.size) {
		p -= l.size;
	}
	l.pos = p;
}

void Core::finish(const float* wetL, const float* wetR, float* outL, float* outR) {
	constexpr int n = B;
	float hx0 = hpX1_[0], hy0 = hpY1_[0], ly0 = lpY1_[0];
	float hx1 = hpX1_[1], hy1 = hpY1_[1], ly1 = lpY1_[1];
	const float hp = hpPole_;
	const float lp = lpPole_;
	const float lpIn = 1.f - lp;
	for (int t = 0; t < n; t++) {
		// One-pole-one-zero highpass, then a unity-DC one-pole lowpass
		const float h0 = (wetL[t] - hx0) + hp * hy0;
		hx0 = wetL[t];
		hy0 = h0;
		ly0 = h0 * lpIn + lp * ly0;
		const float h1 = (wetR[t] - hx1) + hp * hy1;
		hx1 = wetR[t];
		hy1 = h1;
		ly1 = h1 * lpIn + lp * ly1;
		outL[t] = cw_ * ly0 + sw_ * ly1;
		outR[t] = cw_ * ly1 + sw_ * ly0;
	}
	hpX1_[0] = hx0;
	hpY1_[0] = hy0;
	lpY1_[0] = ly0;
	hpX1_[1] = hx1;
	hpY1_[1] = hy1;
	lpY1_[1] = ly1;
}

void Core::block(const float* x, float* outL, float* outR) {
	constexpr int n = B;
	const float cs = cosT_;
	const float sn = sinT_;

	// LFO and TIME, once per block
	phase_ = (phase_ + phaseStep_ * static_cast<uint32_t>(n)) & 0x3FFFFFFFu;
	const float angle = 2.f * kPi * static_cast<float>(phase_) * (1.f / 1073741824.f);
	const float s0 = std::sin(angle);
	const float c0 = std::cos(angle);
	sinY1_ = lpB0_ * (s0 + sinX1_) - lpA1_ * sinY1_;
	sinX1_ = s0;
	cosY1_ = lpB0_ * (c0 + cosX1_) - lpA1_ * cosY1_;
	cosX1_ = c0;
	const float msin = sinY1_ * amount_;
	const float mcos = cosY1_ * amount_;
	if (!primed_) {
		dsmp_ = dsmpTarget_;
	}
	else {
		const float want = glideCoef_ * (dsmpTarget_ - dsmp_);
		dsmp_ += std::clamp(want, -maxGlide_, maxGlide_);
	}

	float y[kLines][B];
	float dEnd[kLines];
	const float dMin = static_cast<float>(B + 1);
	for (int i = 0; i < kLines; i++) {
		Line& l = lines_[i];
		const float dMax = static_cast<float>(l.size - B - 4);
		dEnd[i] = std::clamp(dsmp_ * lineMul_[i] + lineOff_[i] + msin * l.modSin + mcos * l.modCos - 1.f, dMin, dMax);
		if (!primed_) {
			l.d = dEnd[i];
		}
	}
	readLines(dEnd, y, n);
	primed_ = true;

	// The send one sample late (the model's x')
	float xs[B];
	xs[0] = xPrev_;
	for (int t = 1; t < n; t++) {
		xs[t] = x[t - 1];
	}
	xPrev_ = x[n - 1];

	// A plain stage fed by the global loop, then three matrix allpass stages: v = S(L(apgain * y' + x')),
	// y = v - apgain * x. Lane i of stage k is line 4i + k.
	float u[4][B];
	float yk[4][B];
	for (int i = 0; i < 4; i++) {
		damp(y[4 * i], lines_[4 * i].lp, damp_, n);
	}
	scatter4(y[0], y[4], y[8], y[12], cs, sn, n);
	for (int i = 0; i < 4; i++) {
		std::memcpy(u[i], y[4 * i], static_cast<size_t>(n) * sizeof(float));
	}

	for (int k = 0; k < kStages; k++) {
		float* rows[4];
		for (int i = 0; i < 4; i++) {
			const int li = 4 * i + k + 1;
			rows[i] = y[li];
			damp(rows[i], lines_[li].lp, damp_, n);
		}
		scatter4(rows[0], rows[1], rows[2], rows[3], cs, sn, n);
		for (int i = 0; i < 4; i++) {
			for (int t = 0; t < n; t++) {
				yk[i][t] = rows[i][t] - apgain_ * u[i][t];
			}
			// This stage's line inputs, one sample late: apgain * y' + x'
			rows[i][0] = apgain_ * apY_[k][i] + apX_[k][i];
			for (int t = 1; t < n; t++) {
				rows[i][t] = apgain_ * yk[i][t - 1] + u[i][t - 1];
			}
			apY_[k][i] = yk[i][n - 1];
			apX_[k][i] = u[i][n - 1];
			std::memcpy(u[i], yk[i], static_cast<size_t>(n) * sizeof(float));
		}
	}

	float wetL[B];
	float wetR[B];
	for (int t = 0; t < n; t++) {
		wetL[t] = u[0][t];
		wetR[t] = u[1][t];
	}
	// The first stage's inputs: the network's output one sample late, times feedback, plus the send
	for (int i = 0; i < 4; i++) {
		float* row = y[4 * i];
		row[0] = gg_ * fb_[i] + xs[0];
		for (int t = 1; t < n; t++) {
			row[t] = gg_ * u[i][t - 1] + xs[t];
		}
		fb_[i] = u[i][n - 1];
	}

	for (int i = 0; i < kLines; i++) {
		writeBlock(lines_[i], y[i], n);
	}

	finish(wetL, wetR, outL, outR);
}

void Core::process(const float* in, float* outL, float* outR, size_t n) {
	for (size_t i = 0; i < n; i++) {
		outL[i] = outBufL_[fill_];
		outR[i] = outBufR_[fill_];
		inBuf_[fill_] = in[i];
		if (++fill_ < B) {
			continue;
		}
		fill_ = 0;
		block(inBuf_, outBufL_, outBufR_);
	}
}

} // namespace deluge::dsp::reverb::massive
