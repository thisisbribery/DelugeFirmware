/*
 * BRUNO CHORUS, built to cost what the Deluge's own chorus does.
 *
 * Rates, depths and levels from Ultramaster KR-106, Copyright (C) 2026 Karl LaRocca (kayrockscreenprinting, GPL-3.0).
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/bruno106_chorus_fast.h"
#include "dsp/drum_synth/per_sample.h"
#include "util/fixedpoint.h"
#include "util/functions.h"
#include <algorithm>
#include <cmath>

namespace deluge::dsp::drum_synth::bruno106 {

namespace {
constexpr float kFs = 44100.f;
constexpr int32_t kMask = ChorusFast::kLineLength - 1;

// KR-106's chorus, measured on hardware (KR106Chorus.h), as bruno106_chorus.cpp
constexpr float kRates[3] = {0.514f, 0.842f, 7.85f};    // Hz
constexpr float kDepths[3] = {2.13f, 1.71f, 0.236f};    // ms each way
constexpr float kSamplesPerMs = kFs * 0.001f * 65536.f; // samples x 2^16
/// Less the sample the average on the way in takes
constexpr int32_t kCentre = static_cast<int32_t>(3.30f * kSamplesPerMs) - 65536;
constexpr int32_t kClockTrim = 64421888; // the lines' clocks 1.5% each way, of 2^32
constexpr int32_t kShortest = 4 << 16;   // samples
constexpr int32_t kLongest = 500 << 16;
constexpr float kDry = 0.863f, kWet = 1.257f, kGainTrim = 0.04f;
/// A slower clock loses a little more charge: the wet's gain falls 0.079% a sample of delay past 3.2 ms (and gains as
/// much short of it). Of 2^30, per sample x 2^16.
constexpr int32_t kLoss = 13;
constexpr int32_t kNoLoss = static_cast<int32_t>(3.2f * kSamplesPerMs);
constexpr int32_t kOne = 1 << 30;

constexpr int32_t gain(float x) {
	return static_cast<int32_t>(x * static_cast<float>(kOne));
}
} // namespace

void ChorusFast::reset() {
	*this = ChorusFast{};
}

void ChorusFast::configure(uint8_t mode, uint8_t rate, uint8_t depth) {
	mode_ = mode;
	rate_ = rate;
	depthKnob_ = depth;
	// Rate: two octaves each way of 64. Depth: none to just under twice.
	increment_ = static_cast<uint32_t>(kRates[mode - 1]
	                                   * std::exp2((static_cast<float>(std::min<uint8_t>(rate, 127)) - 64.f) / 32.f)
	                                   * (4294967296.f / kFs));
	depthTarget_ = static_cast<int32_t>(kDepths[mode - 1] * kSamplesPerMs
	                                    * static_cast<float>(std::min<uint8_t>(depth, 127)) / 64.f);
}

void ChorusFast::process(std::span<StereoSample> buffer, StereoSample* memory, uint8_t mode, uint8_t rateKnob,
                         uint8_t depthKnob) {
	const auto n = static_cast<int32_t>(buffer.size());
	if (n <= 0 || n > kMaxRampSamples) {
		return;
	}
	mode = (mode >= 1 && mode <= 3) ? mode : 1;
	const bool fresh = mode_ == 0;
	if (mode != mode_ || rateKnob != rate_ || depthKnob != depthKnob_) {
		// The new sweep glides in over a few ms (below), so a change of mode needs no gap
		configure(mode, rateKnob, depthKnob);
	}

	// The LFO once a buffer, the reads sliding straight from where they were to where it now says. I+II is a fast
	// vibrato on a sine, the others triangles.
	phase_ += increment_ * static_cast<uint32_t>(n);
	const uint32_t fromMiddle = (phase_ < 0x80000000u) ? 0x80000000u - phase_ : phase_ - 0x80000000u;
	int32_t lfo = static_cast<int32_t>(0x7FFFFFFFu - std::min<uint32_t>(fromMiddle, 0x7FFFFFFFu) * 2u);
	if (mode_ == 3) {
		// A sine from the triangle: x (3 - x^2) / 2 is within 2% of sin(pi x / 2)
		const int32_t square = multiply_32x32_rshift32(lfo, lfo);
		lfo = lshiftAndSaturate<1>((lfo >> 1) + (lfo >> 2) - multiply_32x32_rshift32(lfo, square));
	}
	const int32_t glide = std::min(n << 23, INT32_MAX); // about 5 ms
	depth_ = fresh ? depthTarget_ : depth_ + (multiply_32x32_rshift32(depthTarget_ - depth_, glide) << 1);
	const int32_t sweep = multiply_32x32_rshift32(lfo, depth_) << 1;
	int32_t toL = kCentre + sweep, toR = kCentre - sweep;
	toL = std::clamp(toL - multiply_32x32_rshift32(toL, kClockTrim), kShortest, kLongest);
	toR = std::clamp(toR + multiply_32x32_rshift32(toR, kClockTrim), kShortest, kLongest);
	if (fresh) {
		delayL_ = toL;
		delayR_ = toR;
	}
	const int32_t slideL = rampStep(delayL_, toL, n);
	const int32_t slideR = rampStep(delayR_, toR, n);

	// Levels: dry down and wet up over the first 5 ms
	fade_ = std::min(fade_ + n * (kOne / 221), kOne);
	const int32_t dry = kOne - (multiply_32x32_rshift32(fade_, gain(1.f - kDry)) << 2);
	auto wetFor = [&](int32_t most, int32_t delay) {
		return multiply_32x32_rshift32(multiply_32x32_rshift32(most, kOne - (delay - kNoLoss) * kLoss) << 2, fade_)
		       << 2;
	};
	const int32_t wetL = wetFor(gain(kWet * (1.f + kGainTrim)), toL);
	const int32_t wetR = wetFor(gain(kWet * (1.f - kGainTrim)), toR);

	StereoSample last = last_, before = before_;
	int32_t write = write_;
	int32_t delayL = delayL_, delayR = delayR_;
	for (StereoSample& s : buffer) {
		const StereoSample in = s;
		// In through 1/4, 1/2, 1/4
		memory[write].l = (last.l >> 1) + (in.l >> 2) + (before.l >> 2);
		memory[write].r = (last.r >> 1) + (in.r >> 2) + (before.r >> 2);
		before = last;
		last = in;

		delayL += slideL;
		delayR += slideR;
		// Out on the straight line between the two samples round the read
		const int32_t atL = write - (delayL >> 16);
		const int32_t atR = write - (delayR >> 16);
		const int32_t l0 = memory[atL & kMask].l >> 1;
		const int32_t r0 = memory[atR & kMask].r >> 1;
		const int32_t l1 = memory[(atL - 1) & kMask].l >> 1;
		const int32_t r1 = memory[(atR - 1) & kMask].r >> 1;
		const int32_t l = l0 + (multiply_32x32_rshift32(l1 - l0, (delayL & 0xFFFF) << 15) << 1);
		const int32_t r = r0 + (multiply_32x32_rshift32(r1 - r0, (delayR & 0xFFFF) << 15) << 1);
		write = (write + 1) & kMask;

		s.l = lshiftAndSaturate<2>(multiply_32x32_rshift32(in.l, dry) + (multiply_32x32_rshift32(l, wetL) << 1));
		s.r = lshiftAndSaturate<2>(multiply_32x32_rshift32(in.r, dry) + (multiply_32x32_rshift32(r, wetR) << 1));
	}
	last_ = last;
	before_ = before;
	write_ = write;
	delayL_ = delayL;
	delayR_ = delayR;
}

} // namespace deluge::dsp::drum_synth::bruno106
