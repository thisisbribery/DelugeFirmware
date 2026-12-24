/*
 * Copyright © 2015-2023 Synthstrom Audible Limited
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
#include "dsp/filter/hpladder.h"
#include "processing/engines/cpu_variant.h"

namespace deluge::dsp::filter {

q31_t HpLadderFilter::setConfig(q31_t hpfFrequency, q31_t hpfResonance, FilterMode lpfMode, q31_t lpfMorph,
                                q31_t filterGain) {
	int32_t extraFeedback = 1200000000;
	morph_ = lpfMorph;
	curveFrequency(hpfFrequency);

	int32_t resonanceUpperLimit = 536870911;
	int32_t resonance = ONE_Q31 - (std::min(hpfResonance, resonanceUpperLimit) << 2); // Limits it

	resonance = multiply_32x32_rshift32_rounded(resonance, resonance) << 1;

	// ONE_Q31 - rawResonance2; // Always between 0 and 2. 1 represented as 1073741824
	hpfProcessedResonance = ONE_Q31 - resonance;

	hpfProcessedResonance = std::max(hpfProcessedResonance, (int32_t)134217728); // Set minimum resonance amount

	int32_t hpfProcessedResonanceUnaltered = hpfProcessedResonance;

	// Extra feedback
	hpfProcessedResonance = multiply_32x32_rshift32(hpfProcessedResonance, extraFeedback) << 1;

	hpfDivideByProcessedResonance = (q31_t)(2147483648.0 / (double)(hpfProcessedResonance >> (23)));

	// 1 = 536870912
	int32_t moveabilityTimesProcessedResonance = multiply_32x32_rshift32(hpfProcessedResonanceUnaltered, fc);

	// 1 = 268435456
	int32_t moveabilitySquaredTimesProcessedResonance = multiply_32x32_rshift32(moveabilityTimesProcessedResonance, fc);

	hpfHPF3Feedback = -multiply_32x32_rshift32_rounded(fc, divideBy1PlusTannedFrequency);
	hpfLPF1Feedback = divideBy1PlusTannedFrequency >> 1;

	uint32_t toDivideBy =
	    ((int32_t)268435456 - (moveabilityTimesProcessedResonance >> 1) + moveabilitySquaredTimesProcessedResonance);
	divideByTotalMoveability = (int32_t)((double)hpfProcessedResonance * 67108864.0 / (double)toDivideBy);

	hpfDoAntialiasing = (hpfProcessedResonance > 900000000);

	// Adjust volume for HPF resonance
	q31_t rawResonance = std::min(hpfResonance, (q31_t)ONE_Q31 >> 2) << 2;
	q31_t squared = multiply_32x32_rshift32(rawResonance, rawResonance) << 1;

	// Make bigger to have more of a volume cut happen at high resonance
	squared = (multiply_32x32_rshift32(squared, squared) >> 4) * 19;
	filterGain = multiply_32x32_rshift32(filterGain, ONE_Q31 - squared) << 1;

	return filterGain;
}
// Performance notes for doFilter()/doFilterStereo(). Same approach as LpLadderFilter, see the notes in lpladder.cpp.
//
// Design: the per-sample loops are doFilterT()/doFilterStereoT(), templated on two loop-invariant conditions picked
// once per buffer by dispatch():
//  - kSaturation: 2 for the antialiased tanh (hpfProcessedResonance > 900000000), 1 for the plain tanh (> 750000000),
//    0 for none. The thresholds are the ones the per-sample branch used to check.
//  - kMorph: false when morph_ == 0. smmlar(fc, x, 0) is exactly fc, so the per-sample cutoff modulation goes and the
//    cutoff is just max(fc, lower_limit).
// The loops work on local copies of the coefficients and the filter state, written back once per buffer. Stores
// through the q31_t* sample buffer could otherwise alias the q31_t members, so GCC reloaded all of them and stored the
// state back on every sample. hpfLastWorkingValue is still worked out every sample in the non-antialiased variants
// (now without a store), so a later buffer that crosses into the antialiased variant starts from the same value as
// before. Only the last sample's value matters there, so it could be worked out once per buffer instead; not done.
//
// Alternatives considered:
//  - Only the locals, keeping the saturation branch inside the loop. Most of the gain is the loads and stores, but the
//    branch is loop invariant and both tanh paths make the loop bigger than it needs to be.
//  - Templating on morph sign as well, or folding the 6 variants down to fewer to save code size. Not done: only one
//    variant is hot per voice.
//  - Interleaving two voices to hide smmulr latency, as left and right are in doFilterStereoT(). Not done.
template <typename F>
[[gnu::always_inline]] inline void HpLadderFilter::dispatch(F&& f) {
	bool morph = morph_ != 0;
	if (hpfProcessedResonance > 900000000) { // 890551738
		morph ? f.template operator()<2, true>() : f.template operator()<2, false>();
	}
	else if (hpfProcessedResonance > 750000000) { // 400551738
		morph ? f.template operator()<1, true>() : f.template operator()<1, false>();
	}
	else {
		morph ? f.template operator()<0, true>() : f.template operator()<0, false>();
	}
}
[[gnu::hot]] void HpLadderFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	dispatch([&]<int kSaturation, bool kMorph>() {
		doFilterT<kSaturation, kMorph>(startSample, endSample, sampleIncrement);
	});
}
// filter an interleaved stereo buffer
[[gnu::hot]] void HpLadderFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	if (lightStereo && morph_ == 0 && hpfProcessedResonance <= 750000000) {
		const q31_t move = std::max(fc, -(ONE_Q31 >> 8));
		std::abs(move) < kLowMove ? lightLoop<true>(startSample, endSample, move)
		                          : lightLoop<false>(startSample, endSample, move);
		return;
	}
	if ((cpu_meter::variant & cpu_meter::kStereoInTurn) != 0) [[unlikely]] { // TEST BINS ONLY
		dispatch([&]<int kSaturation, bool kMorph>() {
			doFilterStereoInTurnT<kSaturation, kMorph>(startSample, endSample);
		});
		return;
	}
	dispatch([&]<int kSaturation, bool kMorph>() { doFilterStereoT<kSaturation, kMorph>(startSample, endSample); });
}
template <int kSaturation, bool kMorph>
[[gnu::hot]] void HpLadderFilter::doFilterT(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	const Coeffs c = getCoeffs();
	HPLadderState s = l;
	q31_t* currentSample = startSample;
	do {
		*currentSample = doHPF<kSaturation, kMorph>(*currentSample, s, c);
		currentSample += sampleIncrement;
	} while (currentSample < endSample);
	l = s;
}
/// Both channels side by side, bit for bit what doHPF() makes of them (see LADDER_IN_ORDER). The feedback for the next
/// sample is worked out as each pole gets there.
template <int kSaturation, bool kMorph>
LADDER_IN_ORDER void HpLadderFilter::doFilterStereoT(q31_t* startSample, q31_t* endSample) {
	constexpr q31_t kLowest = -(ONE_Q31 >> 8); // (as in doHPF())
	const Coeffs c = getCoeffs();
	const q31_t back3 = c.hpfHPF3Feedback, back1 = c.hpfLPF1Feedback;
	const q31_t divide = c.divideByTotalMoveability, level = c.hpfDivideByProcessedResonance;
	q31_t l1 = l.hpfHPF1.memory, l2 = l.hpfHPF3.memory, l3 = l.hpfLPF1.memory;
	q31_t r1 = r.hpfHPF1.memory, r2 = r.hpfHPF3.memory, r3 = r.hpfLPF1.memory;
	uint32_t lastL = l.hpfLastWorkingValue, lastR = r.hpfLastWorkingValue;
	q31_t aL, aR;
	q31_t backL = multiply_32x32_rshift32_rounded(l2, back3);
	q31_t backR = multiply_32x32_rshift32_rounded(r2, back3);
	backL = multiply_accumulate_32x32_rshift32_rounded(backL, l3, back1);
	backR = multiply_accumulate_32x32_rshift32_rounded(backR, r3, back1);
	q31_t moveL = std::max(c.fc, kLowest), moveR = moveL;
	q31_t* sample = startSample;
	do {
		const q31_t inL = sample[0], inR = sample[1];
		if constexpr (kMorph) {
			moveL = std::max(multiply_accumulate_32x32_rshift32_rounded(c.fc, up<4>(inL), c.morph), kLowest);
			moveR = std::max(multiply_accumulate_32x32_rshift32_rounded(c.fc, up<4>(inR), c.morph), kLowest);
		}
		q31_t xL = inL, xR = inR;
		poleBoth(xL, xR, l1, r1, moveL, moveR, []() {});
		aL = plus(minus(inL, xL), up<2>(backL));
		aR = plus(minus(inR, xR), up<2>(backR));
		aL = up<5>(multiply_32x32_rshift32_rounded(divide, aL));
		aR = up<5>(multiply_32x32_rshift32_rounded(divide, aR));
		q31_t outL = aL, outR = aR;
		if constexpr (kSaturation == 2) {
			outL = getTanHAntialiased(aL, &lastL, 1);
			outR = getTanHAntialiased(aR, &lastR, 1);
		}
		else if constexpr (kSaturation == 1) {
			tanHBoth<2>(outL, outR);
		}
		xL = outL, xR = outR;
		q31_t madeL, madeR;
		poleBoth(xL, xR, l2, r2, moveL, moveR, [&]() {
			madeL = multiply_32x32_rshift32_rounded(outL, level);
			madeR = multiply_32x32_rshift32_rounded(outR, level);
		});
		xL = minus(outL, xL);
		xR = minus(outR, xR);
		sample[0] = up<7>(madeL);
		sample[1] = up<7>(madeR);
		poleBoth(xL, xR, l3, r3, moveL, moveR, [&]() {
			backL = multiply_32x32_rshift32_rounded(l2, back3);
			backR = multiply_32x32_rshift32_rounded(r2, back3);
		});
		backL = multiply_accumulate_32x32_rshift32_rounded(backL, l3, back1);
		backR = multiply_accumulate_32x32_rshift32_rounded(backR, r3, back1);
		sample += 2;
	} while (sample < endSample);
	l.hpfHPF1.memory = l1, l.hpfHPF3.memory = l2, l.hpfLPF1.memory = l3;
	r.hpfHPF1.memory = r1, r.hpfHPF3.memory = r2, r.hpfLPF1.memory = r3;
	if constexpr (kSaturation != 2) {
		// Only the last one is ever read: by the first anti-aliased render
		lastL = static_cast<uint32_t>(lshiftAndSaturate<2>(aL)) + 2147483648u;
		lastR = static_cast<uint32_t>(lshiftAndSaturate<2>(aR)) + 2147483648u;
	}
	l.hpfLastWorkingValue = lastL;
	r.hpfLastWorkingValue = lastR;
}
/// doFilterStereoT<0, false>(), lighter (see lightStereo)
template <bool kLow>
LADDER_AS_WRITTEN void HpLadderFilter::lightLoop(q31_t* sample, q31_t* endSample, q31_t move) {
	q31_t l1 = l.hpfHPF1.memory, l2 = l.hpfHPF3.memory, l3 = l.hpfLPF1.memory;
	q31_t r1 = r.hpfHPF1.memory, r2 = r.hpfHPF3.memory, r3 = r.hpfLPF1.memory;
	const uint32_t backs = two(up<4>(multiply_32x32_rshift32(divideByTotalMoveability, hpfHPF3Feedback)),
	                           up<4>(multiply_32x32_rshift32(divideByTotalMoveability, hpfLPF1Feedback)));
	const uint32_t scales = two(up<2>(divideByTotalMoveability), up<2>(hpfDivideByProcessedResonance));
	const uint32_t moves = two(0, kLow ? up<3>(move) : move);
	q31_t aL, aR;
	do {
		q31_t xL = minus(sample[0], l1);
		q31_t xR = minus(sample[1], r1);
		aL = timesLow(l2, backs);
		aR = timesLow(r2, backs);
		q31_t byL = timesHigh(xL, moves);
		q31_t byR = timesHigh(xR, moves);
		aL = plusTimesHigh(aL, l3, backs);
		aR = plusTimesHigh(aR, r3, backs);
		if constexpr (kLow) {
			xL = minus(xL, byL >> 2);
			xR = minus(xR, byR >> 2);
			l1 = plus(l1, byL >> 1);
			r1 = plus(r1, byR >> 1);
		}
		else {
			xL = minus(xL, up<1>(byL));
			xR = minus(xR, up<1>(byR));
			l1 = plus(l1, up<2>(byL));
			r1 = plus(r1, up<2>(byR));
		}
		aL = plusTimesLow(aL, xL, scales);
		aR = plusTimesLow(aR, xR, scales);
		aL = up<3>(aL);
		aR = up<3>(aR);
		xL = minus(aL, l2);
		xR = minus(aR, r2);
		byL = timesHigh(xL, moves);
		byR = timesHigh(xR, moves);
		const q31_t madeL = timesHigh(aL, scales);
		const q31_t madeR = timesHigh(aR, scales);
		if constexpr (kLow) {
			xL = minus(xL, byL >> 2);
			xR = minus(xR, byR >> 2);
			l2 = plus(l2, byL >> 1);
			r2 = plus(r2, byR >> 1);
		}
		else {
			xL = minus(xL, up<1>(byL));
			xR = minus(xR, up<1>(byR));
			l2 = plus(l2, up<2>(byL));
			r2 = plus(r2, up<2>(byR));
		}
		xL = timesHigh(minus(xL, l3), moves);
		xR = timesHigh(minus(xR, r3), moves);
		sample[0] = up<5>(madeL);
		sample[1] = up<5>(madeR);
		sample += 2;
		l3 = plus(l3, kLow ? xL >> 1 : up<2>(xL));
		r3 = plus(r3, kLow ? xR >> 1 : up<2>(xR));
	} while (sample < endSample);
	l.hpfHPF1.memory = l1, l.hpfHPF3.memory = l2, l.hpfLPF1.memory = l3;
	r.hpfHPF1.memory = r1, r.hpfHPF3.memory = r2, r.hpfLPF1.memory = r3;
	l.hpfLastWorkingValue = static_cast<uint32_t>(lshiftAndSaturate<2>(aL)) + 2147483648u;
	r.hpfLastWorkingValue = static_cast<uint32_t>(lshiftAndSaturate<2>(aR)) + 2147483648u;
}
/// TEST BINS ONLY, for timing against
template <int kSaturation, bool kMorph>
void HpLadderFilter::doFilterStereoInTurnT(q31_t* startSample, q31_t* endSample) {
	const Coeffs c = getCoeffs();
	HPLadderState sl = l;
	HPLadderState sr = r;
	q31_t* currentSample = startSample;
	do {
		currentSample[0] = doHPF<kSaturation, kMorph>(currentSample[0], sl, c);
		currentSample[1] = doHPF<kSaturation, kMorph>(currentSample[1], sr, c);
		currentSample += 2;
	} while (currentSample < endSample);
	l = sl;
	r = sr;
}
template <int kSaturation, bool kMorph>
[[gnu::always_inline]] inline q31_t HpLadderFilter::doHPF(q31_t input, HPLadderState& state, const Coeffs& c) {
	// inputs are only 16 bit so this is pretty small
	// this limit was found experimentally as about the lowest fc can get without sounding broken
	q31_t constexpr lower_limit = -(ONE_Q31 >> 8);
	// With morph 0 the multiply-accumulate adds exactly 0, so this is fc
	q31_t temp_fc = kMorph
	                    ? std::max(multiply_accumulate_32x32_rshift32_rounded(c.fc, input << 4, c.morph), lower_limit)
	                    : std::max(c.fc, lower_limit);

	q31_t firstHPFOutput = input - state.hpfHPF1.doFilter(input, temp_fc);

	q31_t feedbacksValue =
	    state.hpfHPF3.getFeedbackOutput(c.hpfHPF3Feedback) + state.hpfLPF1.getFeedbackOutput(c.hpfLPF1Feedback);

	q31_t a = multiply_32x32_rshift32_rounded(c.divideByTotalMoveability, firstHPFOutput + feedbacksValue) << (4 + 1);

	// Only saturate / anti-alias if lots of resonance
	if constexpr (kSaturation == 2) {
		a = getTanHAntialiased(a, &state.hpfLastWorkingValue, 1);
	}
	else {
		state.hpfLastWorkingValue = (uint32_t)lshiftAndSaturate<2>(a) + 2147483648u;
		if constexpr (kSaturation == 1) {
			a = getTanHUnknown(a, 2);
		}
	}

	state.hpfLPF1.doFilter(a - state.hpfHPF3.doFilter(a, temp_fc), temp_fc);

	// Normalization
	a = multiply_32x32_rshift32_rounded(a, c.hpfDivideByProcessedResonance) << (8 - 1);

	return a;
}

// A sample at a time, whatever the settings: what the FEEDBACK loop uses, to keep its code small
[[gnu::always_inline]] inline q31_t HpLadderFilter::doHPFAny(q31_t input, HPLadderState& state) {
	// inputs are only 16 bit so this is pretty small
	// this limit was found experimentally as about the lowest fc can get without sounding broken
	q31_t constexpr lower_limit = -(ONE_Q31 >> 8);
	q31_t temp_fc = std::max(multiply_accumulate_32x32_rshift32_rounded(fc, input << 4, morph_), lower_limit);

	q31_t firstHPFOutput = input - state.hpfHPF1.doFilter(input, temp_fc);

	q31_t feedbacksValue =
	    state.hpfHPF3.getFeedbackOutput(hpfHPF3Feedback) + state.hpfLPF1.getFeedbackOutput(hpfLPF1Feedback);

	q31_t a = multiply_32x32_rshift32_rounded(divideByTotalMoveability, firstHPFOutput + feedbacksValue) << (4 + 1);

	// Only saturate / anti-alias if lots of resonance
	if (hpfProcessedResonance > 900000000) { // 890551738
		a = getTanHAntialiased(a, &state.hpfLastWorkingValue, 1);
	}
	else {
		state.hpfLastWorkingValue = (uint32_t)lshiftAndSaturate<2>(a) + 2147483648u;
		if (hpfProcessedResonance > 750000000) { // 400551738
			a = getTanHUnknown(a, 2);
		}
	}

	state.hpfLPF1.doFilter(a - state.hpfHPF3.doFilter(a, temp_fc), temp_fc);

	// Normalization
	a = multiply_32x32_rshift32_rounded(a, hpfDivideByProcessedResonance) << (8 - 1);

	return a;
}

// The same filter inside the voice FEEDBACK loop (see FeedbackChannel)
[[gnu::hot]] void HpLadderFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement,
                                                   FeedbackChannel& fb, q31_t gain) {
	feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [this](q31_t x) { return doHPFAny(x, l); });
}

[[gnu::hot]] void HpLadderFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                                         FeedbackChannel& fbR, q31_t gain) {
	feedbackLoopStereo(
	    startSample, endSample, fbL, fbR, gain, [this](q31_t x) { return doHPFAny(x, l); },
	    [this](q31_t x) { return doHPFAny(x, r); });
}
} // namespace deluge::dsp::filter
