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
#include "dsp/filter/lpladder.h"
#include "processing/engines/audio_engine.h"
#include "processing/engines/cpu_variant.h"
#include "util/waves.h"

namespace deluge::dsp::filter {
const int16_t resonanceThresholdsForOversampling[] = {
    16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384,
    16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384,
    16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384,
    16384, // 48
    16384, // 49
    16384, // 50
    16384,
    15500, // 52
    20735, // 14848,
    17000, // 12800, // 54
    9000,  // 4300,
    9000,  // 56
    9000,  9000,  9000,  9000,  9000,  9000,  9000,  9000,
};

const int16_t resonanceLimitTable[] = {
    32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767,
    32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767,
    32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767, 32767,
    32767, // 48
    32767, // 49
    32767, // 50
    32767,
    28415, // 30000, // 52
    20000, // 23900,
    17000, // 19000, // 54
    17000, // 19000,
    17000, // 19000, // 56
    17000, 17000, 17000, 17000, 17000, 17000, 17000, 17000,
};

q31_t LpLadderFilter::setConfig(q31_t lpfFrequency, q31_t lpfResonance, FilterMode lpfmode, q31_t lpfMorph,
                                q31_t filterGain) {
	lpfMode = lpfmode;
	morph = lpfMorph;
	// Hot transistor ladder - needs oversampling and stuff
	if (lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE) {

		int32_t resonance = ONE_Q31 - (lpfResonance << 2); // Limits it
		processedResonance = ONE_Q31 - resonance;          // Always between 0 and 2. 1 represented as 1073741824

		int32_t logFreq = quickLog(lpfFrequency);

		doOversampling = false; // StorageManager::devVarA;

		logFreq = std::min(logFreq, (int32_t)63 << 24);

		if (AudioEngine::cpuDireness < 14 && (logFreq >> 24) > 51) {
			int32_t resonanceThreshold = interpolateTableSigned(logFreq, 30, resonanceThresholdsForOversampling, 6);
			doOversampling = (processedResonance > resonanceThreshold);
		}

		if (doOversampling) {

			lpfFrequency >>= 1;

			logFreq -= 33554432;

			// Adjustment for how the oversampling shifts the frequency just slightly
			lpfFrequency -= (multiply_32x32_rshift32_rounded(logFreq, lpfFrequency) >> 8) * 34;
			// + (lpfFrequency >> 8) * StorageManager::devVarB;

			// Enforce a max frequency. Otherwise we'll generate stuff which will cause problems for down-sampling
			// again. But only if resonance is high. If it's low, we need to be able to get the freq high, to let all
			// the HF through that we want to hear
			lpfFrequency = std::min((int32_t)39056384, lpfFrequency);

			int32_t resonanceLimit = interpolateTableSigned(logFreq, 30, resonanceLimitTable, 6);

			processedResonance = std::min(processedResonance, resonanceLimit);
		}
	}

	// Cold transistor ladder
	if ((lpfMode == FilterMode::TRANSISTOR_24DB) || (lpfMode == FilterMode::TRANSISTOR_12DB)) {
		// Some long-winded stuff to make it so if frequency goes really low, resonance goes down. This is tuned a bit,
		// but isn't perfect

		int32_t howMuchToKeep = ONE_Q31 - 1 * 33;

		int32_t resonanceUpperLimit = 510000000; // Prone to feeding back lots

		int32_t resonance = ONE_Q31 - (std::min(lpfResonance, resonanceUpperLimit) << 2); // Limits it
		resonance = multiply_32x32_rshift32_rounded(resonance, resonance) << 1;

		// ONE_Q31 - rawResonance2;
		// Always between 0 and 2. 1 represented as 1073741824
		processedResonance = ONE_Q31 - resonance;
		processedResonance = multiply_32x32_rshift32_rounded(processedResonance, howMuchToKeep) << 1;
	}

	curveFrequency(lpfFrequency);
	// for backwards compatibility, equivalent to prior lower limit on tan
	moveability = std::max(fc, (q31_t)4317840);
	// min moveability is 4317840
	//  Half ladder
	if (lpfMode == FilterMode::TRANSISTOR_12DB) {
		// Between -2 and 0. 1 represented as 1073741824
		int32_t moveabilityNegative = moveability - 1073741824;
		lpf2Feedback = multiply_32x32_rshift32_rounded(moveabilityNegative, divideBy1PlusTannedFrequency) << 1;
		lpf1Feedback = multiply_32x32_rshift32_rounded(lpf2Feedback, moveability) << 1;
		divideByTotalMoveabilityAndProcessedResonance =
		    (int64_t)67108864 * 1073741824
		    / (67108864
		       + multiply_32x32_rshift32_rounded(
		           processedResonance,
		           multiply_32x32_rshift32_rounded(moveabilityNegative,
		                                           multiply_32x32_rshift32_rounded(moveability, moveability))));
	}

	// Full ladder
	else {
		lpf3Feedback = multiply_32x32_rshift32_rounded(divideBy1PlusTannedFrequency, moveability);
		lpf2Feedback = multiply_32x32_rshift32_rounded(lpf3Feedback, moveability) << 1;
		lpf1Feedback = multiply_32x32_rshift32_rounded(lpf2Feedback, moveability) << 1;

		// 1 represented as 67108864
		int32_t onePlusThing =
		    67108864
		    + (multiply_32x32_rshift32_rounded(
		        moveability,
		        multiply_32x32_rshift32_rounded(
		            moveability, multiply_32x32_rshift32_rounded(
		                             moveability, multiply_32x32_rshift32_rounded(moveability, processedResonance)))));
		divideByTotalMoveabilityAndProcessedResonance = (q31_t)(72057594037927936.0 / (double)onePlusThing);
	}

	if (lpfMode != FilterMode::TRANSISTOR_24DB_DRIVE) { // Cold transistor ladder only
		// Extra feedback - but only if freq isn't too high. Otherwise we get aliasing
		if (tannedFrequency <= 304587486) {
			processedResonance = multiply_32x32_rshift32_rounded(processedResonance, 1150000000) << 1;
		}
		else {
			processedResonance >>= 1;
		}

		int32_t a = std::min(lpfResonance, (int32_t)536870911);
		a = 536870912 - a;
		a = multiply_32x32_rshift32(a, a) << 3;
		a = 536870912 - a;
		int32_t gainModifier = 268435456 + a;
		filterGain = multiply_32x32_rshift32(filterGain, gainModifier) << 3;
	}

	// Drive filter - increase output amplitude
	else {
		// overallOscAmplitude <<= 2;
		filterGain *= 0.8;
	}
	return filterGain;
}

// Performance notes for doFilter(), from community PR #5160 (doFilterStereo() has our own way: see stereoLoop())
//
// The per-sample loops are doFilterT(), templated on two loop-invariant conditions picked once per buffer here:
//  - kSaturate: morph > 0 || processedResonance > 510000000 (the tanh on the scaled input)
//  - kFeedback: false only when processedResonance == 0 and divideByTotalMoveabilityAndProcessedResonance == 1 << 30,
//    which is what setConfig() gives with the resonance knob at minimum. The feedback term is then exactly 0 and the
//    input scaling is exactly a round to a multiple of 4, so the 5 multiplies can go. The divisor is checked as well
//    as the resonance, so this stays exact whatever setConfig() computes.
// The loops work on local copies of the coefficients, the ladder state and the noise seed (jcong), written back once
// per buffer. Stores through the q31_t* sample buffer could otherwise alias the q31_t members and the global seed, so
// GCC reloaded all of them and stored the state back on every sample.
[[gnu::hot]] void LpLadderFilter::doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	if (morph > 0 || processedResonance > 510000000) {
		doFilterT<true, true>(startSample, endSample, sampleIncrement);
	}
	else if (processedResonance != 0 || divideByTotalMoveabilityAndProcessedResonance != (1 << 30)) {
		doFilterT<false, true>(startSample, endSample, sampleIncrement);
	}
	else {
		doFilterT<false, false>(startSample, endSample, sampleIncrement);
	}
}

// For the analog-ness, the cutoff gets some heavily lowpassed noise. Same LCG as getNoise(), on a local copy of the
// seed.
[[gnu::always_inline]] static inline q31_t noisyMoveability(q31_t moveability, q31_t& noiseLastValue, uint32_t& seed) {
	seed = 69069 * seed + 1234567;
	q31_t noise = (int32_t)seed >> 2;
	q31_t distanceToGo = noise - noiseLastValue;
	noiseLastValue += distanceToGo >> 7;
	return moveability + multiply_32x32_rshift32(moveability, noiseLastValue);
}

template <bool kSaturate, bool kFeedback>
[[gnu::always_inline]] inline q31_t LpLadderFilter::do12dBLPFOnSample(q31_t input, LpLadderState& state,
                                                                      const Coeffs& c, uint32_t& seed) {
	q31_t noisy_m = noisyMoveability(c.moveability, state.noiseLastValue, seed);

	q31_t feedbacksSum = 0;
	if constexpr (kFeedback) {
		feedbacksSum = state.lpfLPF1.getFeedbackOutput(c.lpf1Feedback) + state.lpfLPF2.getFeedbackOutput(c.lpf2Feedback)
		               + state.lpfLPF3.getFeedbackOutput(c.lpf4Feedback);
	}
	q31_t x = scaleInput<kSaturate, kFeedback>(input, feedbacksSum, c);

	return state.lpfLPF3.doAPF(state.lpfLPF2.doFilter(state.lpfLPF1.doFilter(x, noisy_m), noisy_m), noisy_m) << 1;
}

template <bool kSaturate, bool kFeedback>
[[gnu::always_inline]] inline q31_t LpLadderFilter::do24dBLPFOnSample(q31_t input, LpLadderState& state,
                                                                      const Coeffs& c, uint32_t& seed) {
	q31_t noisy_m = noisyMoveability(c.moveability, state.noiseLastValue, seed);

	q31_t feedbacksSum = 0;
	if constexpr (kFeedback) {
		feedbacksSum = (state.lpfLPF1.getFeedbackOutputWithoutLshift(c.lpf1Feedback)
		                + state.lpfLPF2.getFeedbackOutputWithoutLshift(c.lpf2Feedback)
		                + state.lpfLPF3.getFeedbackOutputWithoutLshift(c.lpf3Feedback)
		                + state.lpfLPF4.getFeedbackOutputWithoutLshift(c.lpf4Feedback))
		               << 2;
		// Note: in the line above, we "should" halve filterSetConfig->divideBy1plusg to get it into the
		// 1=1073741824 range. But it doesn't sound as good. Primarily it stops us getting to full resonance. But even
		// if we allow further resonance increase, the sound just doesn't quite compare. Lucky I discovered this by
		// mistake
	}

	q31_t x = scaleInput<kSaturate, kFeedback>(input, feedbacksSum, c);

	return state.lpfLPF4.doFilter(
	           state.lpfLPF3.doFilter(state.lpfLPF2.doFilter(state.lpfLPF1.doFilter(x, noisy_m), noisy_m), noisy_m),
	           noisy_m)
	       << 1;
}

template <bool kSaturate, bool kFeedback>
[[gnu::always_inline]] inline q31_t LpLadderFilter::doDriveLPFOnSample(q31_t input, LpLadderState& state,
                                                                       const Coeffs& c, uint32_t& seed) {
	q31_t noisy_m = noisyMoveability(c.moveability, state.noiseLastValue, seed);

	q31_t feedbacksSum = 0;
	if constexpr (kFeedback) {
		feedbacksSum = (state.lpfLPF1.getFeedbackOutputWithoutLshift(c.lpf1Feedback)
		                + state.lpfLPF2.getFeedbackOutputWithoutLshift(c.lpf2Feedback)
		                + state.lpfLPF3.getFeedbackOutputWithoutLshift(c.lpf3Feedback)
		                + state.lpfLPF4.getFeedbackOutputWithoutLshift(c.lpf4Feedback))
		               << 2;
		// Saturate feedback
		feedbacksSum = getTanHUnknown(feedbacksSum, 7);
	}

	// We don't saturate the input anymore, because that's the place where we'd get the most aliasing!
	q31_t x = scaleInput<kSaturate, kFeedback>(input, feedbacksSum, c);

	q31_t a = state.lpfLPF1.doFilter(x, noisy_m);
	q31_t b = state.lpfLPF2.doFilter(a, noisy_m);
	q31_t cc = state.lpfLPF3.doFilter(b, noisy_m);
	q31_t d = state.lpfLPF4.doFilter(cc, noisy_m) << 1;
	return d;
}

template <bool kSaturate, bool kFeedback>
[[gnu::hot]] void LpLadderFilter::doFilterT(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement) {
	const Coeffs c = getCoeffs();
	LpLadderState s = l;
	uint32_t seed = jcong;
	q31_t* currentSample = startSample;

	// Half ladder
	if (lpfMode == FilterMode::TRANSISTOR_12DB) {
		do {
			*currentSample = do12dBLPFOnSample<kSaturate, kFeedback>(*currentSample, s, c, seed);
			currentSample += sampleIncrement;
		} while (currentSample < endSample);
	}

	// Full ladder (regular)
	else if (lpfMode == FilterMode::TRANSISTOR_24DB) {
		do {
			*currentSample = do24dBLPFOnSample<kSaturate, kFeedback>(*currentSample, s, c, seed);
			currentSample += sampleIncrement;
		} while (currentSample < endSample);
	}

	// Full ladder (drive)
	else if (lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE) {
		if (doOversampling) {
			do {
				// Linear interpolation works surprisingly well here - it doesn't lead to audible aliasing. But its big
				// problem is that it kills the highest frequencies, which is especially noticeable when resonance is
				// low. This is because it'll turn all your high sine waves into triangles whose fundamental is lower in
				// amplitude. Now, if we immediately downsampled that again with no filtering, no problem, because those
				// new really high harmonics that make it triangular are still there. But after running it through the
				// ladder filter, those get doubly filtered out, leaving just the reduced-amplitude (fundamental) sine
				// waves where our old ones were. So instead, we need to do just a little bit more and take one extra,
				// previous sample into account in our interpolation. This is enough to make the HF loss inaudible
				// - although we can still see it on the spectrum analysis.

				// Insanely just doubling up our input values to oversample works better than fancy 3-sample
				// interpolation. And even, making our "interpolated" sample just a 0 and doubling the amplitude of the
				// actual sample works very nearly as well as this, but gives a little bit more aliasing on high notes
				// fed in.
				q31_t input = *currentSample;
				doDriveLPFOnSample<kSaturate, kFeedback>(input, s, c, seed);

				// Crude downsampling - just take every second sample, with no anti-aliasing filter. Works fine cos the
				// ladder LPF filter takes care of lots of those high harmonics!
				q31_t outputSampleToKeep = doDriveLPFOnSample<kSaturate, kFeedback>(input, s, c, seed);

				// Only perform the final saturation stage on this one sample, which we want to keep
				*currentSample = getTanHUnknown(outputSampleToKeep, 4);

				currentSample += sampleIncrement;
			} while (currentSample < endSample);
		}

		else {
			do {
				q31_t outputSampleToKeep = doDriveLPFOnSample<kSaturate, kFeedback>(*currentSample, s, c, seed);
				*currentSample = getTanHUnknown(outputSampleToKeep, 4);
				currentSample += sampleIncrement;
			} while (currentSample < endSample);
		}
	}
	else {
		return;
	}
	l = s;
	jcong = seed;
}

namespace {
/// Stereo samples at a time
constexpr int32_t kStereoChunk = 32;
/// What CONG multiplies by and adds
constexpr uint32_t kCongTimes = 69069, kCongMore = 1234567;

} // namespace

/// Both channels a step at a time, bit for bit what doFilterStereoInTurn() makes of them one after the other. Most of
/// what one channel takes on the A9 is waiting for its own multiplies: each needs the last. The other channel's fit in
/// between, so the two take little longer than one.
template <LpLadderFilter::Slope kSlope, LpLadderFilter::Input kInput>
LADDER_IN_ORDER void LpLadderFilter::stereoLoop(q31_t* startSample, q31_t* endSample) {
	constexpr bool kDrive = kSlope == Slope::DRIVE || kSlope == Slope::DRIVE_OVERSAMPLED;
	constexpr int32_t kTimes = (kSlope == Slope::DRIVE_OVERSAMPLED) ? 2 : 1;
	q31_t* sample = startSample;
	q31_t l1 = l.lpfLPF1.memory, l2 = l.lpfLPF2.memory, l3 = l.lpfLPF3.memory, l4 = l.lpfLPF4.memory;
	q31_t r1 = r.lpfLPF1.memory, r2 = r.lpfLPF2.memory, r3 = r.lpfLPF3.memory, r4 = r.lpfLPF4.memory;
	// The feedback for the next sample adds up as each pole gets there
	const q31_t back1 = lpf1Feedback, back2 = lpf2Feedback;
	const q31_t back3 = (kSlope == Slope::HALF) ? divideBy1PlusTannedFrequency : lpf3Feedback;
	const q31_t back4 = divideBy1PlusTannedFrequency;
	const q31_t resonance = processedResonance, divide = divideByTotalMoveabilityAndProcessedResonance;
	q31_t backL = multiply_32x32_rshift32_rounded(l1, back1);
	q31_t backR = multiply_32x32_rshift32_rounded(r1, back1);
	backL = multiply_accumulate_32x32_rshift32_rounded(backL, l2, back2);
	backR = multiply_accumulate_32x32_rshift32_rounded(backR, r2, back2);
	backL = multiply_accumulate_32x32_rshift32_rounded(backL, l3, back3);
	backR = multiply_accumulate_32x32_rshift32_rounded(backR, r3, back3);
	if constexpr (kSlope != Slope::HALF) {
		backL = multiply_accumulate_32x32_rshift32_rounded(backL, l4, back4);
		backR = multiply_accumulate_32x32_rshift32_rounded(backR, r4, back4);
	}
	do {
		// How far the poles move: the setting, wandering a little with the noise. Left's and right's turn about
		q31_t moves[2 * kTimes * kStereoChunk];
		const int32_t frames = std::min<int32_t>((endSample - sample + 1) >> 1, kStereoChunk);
		{
			const q31_t move = moveability;
			q31_t wanderL = l.noiseLastValue, wanderR = r.noiseLastValue;
			// The next one of CONG's, and this many ahead of it
			constexpr auto times = [](int32_t n) {
				return n == 1 ? kCongTimes : n == 2 ? kCongTimes * kCongTimes : kCongTimes * kCongTimes * kCongTimes;
			};
			constexpr auto more = [](int32_t n) {
				return kCongMore * (n == 1 ? 1 : n == 2 ? 1 + kCongTimes : 1 + kCongTimes + kCongTimes * kCongTimes);
			};
			uint32_t noiseL = jcong * times(1) + more(1);
			uint32_t noiseR = noiseL * times(kTimes) + more(kTimes);
			q31_t* to = moves;
			q31_t* const end = moves + 2 * kTimes * frames;
			// (the next noise is under way before what this one makes is worked out: they'd wait in line otherwise)
			const auto step = [&]<int32_t kAhead>() {
				const auto hereL = static_cast<q31_t>(noiseL), hereR = static_cast<q31_t>(noiseR);
				if (kAhead != 0) {
					noiseL = noiseL * times(kAhead) + more(kAhead);
					noiseR = noiseR * times(kAhead) + more(kAhead);
					asm("" : "+r"(noiseL), "+r"(noiseR), "+r"(wanderL), "+r"(wanderR)); // (and stays there)
				}
				wanderL += ((hereL >> 2) - wanderL) >> 7;
				wanderR += ((hereR >> 2) - wanderR) >> 7;
				const q31_t moveL = multiply_accumulate_32x32_rshift32(move, move, wanderL);
				const q31_t moveR = multiply_accumulate_32x32_rshift32(move, move, wanderR);
				to[0] = moveL;
				to[1] = moveR;
				to += 2;
			};
			q31_t* const last = end - 2 * kTimes;
			while (to != last) {
				if constexpr (kTimes == 2) {
					step.template operator()<1>();
				}
				step.template operator()<kTimes + 1>();
			}
			if constexpr (kTimes == 2) {
				step.template operator()<1>();
			}
			step.template operator()<0>();
			jcong = noiseR;
			l.noiseLastValue = wanderL;
			r.noiseLastValue = wanderR;
		}

		const q31_t* move = moves;
		q31_t* const end = sample + 2 * frames;
		do {
			q31_t xL, xR;
#pragma GCC unroll 2
			for (int32_t time = 0; time < kTimes; time++) {
				backL = up<2>(backL);
				backR = up<2>(backR);
				if constexpr (kDrive) {
					tanHBoth<7>(backL, backR);
				}
				backL = multiply_32x32_rshift32_rounded(backL, resonance);
				backR = multiply_32x32_rshift32_rounded(backR, resonance);
				xL = sample[0];
				xR = sample[1];
				q31_t moreL = 0, moreR = 0;
				if constexpr (kInput == Input::MORPHED) {
					moreL = multiply_32x32_rshift32(xL, morph);
					moreR = multiply_32x32_rshift32(xR, morph);
				}
				xL = minus(xL, up<3>(backL));
				xR = minus(xR, up<3>(backR));
				xL = up<2>(multiply_32x32_rshift32_rounded(xL, divide));
				xR = up<2>(multiply_32x32_rshift32_rounded(xR, divide));
				if constexpr (kInput == Input::MORPHED) {
					xL = plus(xL, up<1>(moreL));
					xR = plus(xR, up<1>(moreR));
				}
				if constexpr (kInput != Input::CLEAN) {
					tanHBoth<2>(xL, xR);
				}
				const q31_t moveL = move[0], moveR = move[1];
				move += 2;
				poleBoth(xL, xR, l1, r1, moveL, moveR, []() {});
				poleBoth(xL, xR, l2, r2, moveL, moveR, [&]() {
					backL = multiply_32x32_rshift32_rounded(l1, back1);
					backR = multiply_32x32_rshift32_rounded(r1, back1);
				});
				const q31_t inL = xL, inR = xR;
				poleBoth(xL, xR, l3, r3, moveL, moveR, [&]() {
					backL = multiply_accumulate_32x32_rshift32_rounded(backL, l2, back2);
					backR = multiply_accumulate_32x32_rshift32_rounded(backR, r2, back2);
				});
				if constexpr (kSlope == Slope::HALF) {
					backL = multiply_accumulate_32x32_rshift32_rounded(backL, l3, back3);
					backR = multiply_accumulate_32x32_rshift32_rounded(backR, r3, back3);
					// The last is an all pass
					xL = minus(up<1>(xL), inL);
					xR = minus(up<1>(xR), inR);
				}
				else {
					poleBoth(xL, xR, l4, r4, moveL, moveR, [&]() {
						backL = multiply_accumulate_32x32_rshift32_rounded(backL, l3, back3);
						backR = multiply_accumulate_32x32_rshift32_rounded(backR, r3, back3);
					});
					backL = multiply_accumulate_32x32_rshift32_rounded(backL, l4, back4);
					backR = multiply_accumulate_32x32_rshift32_rounded(backR, r4, back4);
				}
				xL = up<1>(xL);
				xR = up<1>(xR);
			}
			if constexpr (kDrive) {
				tanHBoth<4>(xL, xR);
			}
			sample[0] = xL;
			sample[1] = xR;
			sample += 2;
		} while (sample != end);
	} while (sample < endSample);
	l.lpfLPF1.memory = l1, l.lpfLPF2.memory = l2, l.lpfLPF3.memory = l3, l.lpfLPF4.memory = l4;
	r.lpfLPF1.memory = r1, r.lpfLPF2.memory = r2, r.lpfLPF3.memory = r3, r.lpfLPF4.memory = r4;
}

/// stereoLoop<Slope::FULL>(), lighter (see lightStereo)
template <LpLadderFilter::Input kInput, bool kLow>
LADDER_IN_ORDER void LpLadderFilter::lightLoop(q31_t* sample, q31_t* endSample, q31_t move) {
	q31_t l1 = l.lpfLPF1.memory, l2 = l.lpfLPF2.memory, l3 = l.lpfLPF3.memory, l4 = l.lpfLPF4.memory;
	q31_t r1 = r.lpfLPF1.memory, r2 = r.lpfLPF2.memory, r3 = r.lpfLPF3.memory, r4 = r.lpfLPF4.memory;
	// The resonance and what the input is divided by go into the four feedbacks here, not into their sum every sample
	const q31_t all = multiply_32x32_rshift32(processedResonance, divideByTotalMoveabilityAndProcessedResonance);
	const auto back = [all](q31_t feedback) { return minus(0, up<3>(multiply_32x32_rshift32(feedback, all))); };
	const uint32_t backs12 = two(back(lpf1Feedback), back(lpf2Feedback));
	const uint32_t backs34 = two(back(lpf3Feedback), back(divideBy1PlusTannedFrequency));
	const uint32_t moves = two(divideByTotalMoveabilityAndProcessedResonance >> 2, kLow ? up<3>(move) : move);
	do {
		q31_t xL = timesLow(l1, backs12);
		q31_t xR = timesLow(r1, backs12);
		xL = plusTimesHigh(xL, l2, backs12);
		xR = plusTimesHigh(xR, r2, backs12);
		const q31_t inL = sample[0], inR = sample[1];
		xL = plusTimesLow(xL, l3, backs34);
		xR = plusTimesLow(xR, r3, backs34);
		xL = plusTimesHigh(xL, l4, backs34);
		xR = plusTimesHigh(xR, r4, backs34);
		xL = plusTimesLow(xL, inL, moves);
		xR = plusTimesLow(xR, inR, moves);
		if constexpr (kInput == Input::CLEAN) {
			xL = minus(up<4>(xL), l1);
			xR = minus(up<4>(xR), r1);
		}
		else {
			xL = up<4>(xL);
			xR = up<4>(xR);
			if constexpr (kInput == Input::MORPHED) {
				xL = plus(xL, up<1>(multiply_32x32_rshift32(inL, morph)));
				xR = plus(xR, up<1>(multiply_32x32_rshift32(inR, morph)));
			}
			tanHBoth<2>(xL, xR);
			xL = minus(xL, l1);
			xR = minus(xR, r1);
		}
		lightPoleBoth<kLow>(xL, xR, l1, r1, moves);
		xL = minus(xL, l2);
		xR = minus(xR, r2);
		lightPoleBoth<kLow>(xL, xR, l2, r2, moves);
		xL = minus(xL, l3);
		xR = minus(xR, r3);
		lightPoleBoth<kLow>(xL, xR, l3, r3, moves);
		xL = minus(xL, l4);
		xR = minus(xR, r4);
		lightPoleBoth<kLow>(xL, xR, l4, r4, moves);
		sample[0] = up<1>(xL);
		sample[1] = up<1>(xR);
		sample += 2;
	} while (sample < endSample);
	l.lpfLPF1.memory = l1, l.lpfLPF2.memory = l2, l.lpfLPF3.memory = l3, l.lpfLPF4.memory = l4;
	r.lpfLPF1.memory = r1, r.lpfLPF2.memory = r2, r.lpfLPF3.memory = r3, r.lpfLPF4.memory = r4;
}

/// False if this mode has none
[[gnu::always_inline]] inline bool LpLadderFilter::lightStereoLoops(q31_t* startSample, q31_t* endSample) {
	if (lpfMode != FilterMode::TRANSISTOR_24DB) {
		return false;
	}
	const q31_t wander = wanderOn(l.noiseLastValue, (endSample - startSample) >> 1);
	const q31_t move = multiply_accumulate_32x32_rshift32(moveability, moveability, wander);
	const bool low = move < kLowMove;
	if (morph <= 0 && processedResonance <= 510000000) { // (scaleInput()'s own question)
		low ? lightLoop<Input::CLEAN, true>(startSample, endSample, move)
		    : lightLoop<Input::CLEAN, false>(startSample, endSample, move);
	}
	else if (morph == 0) {
		low ? lightLoop<Input::SATURATED, true>(startSample, endSample, move)
		    : lightLoop<Input::SATURATED, false>(startSample, endSample, move);
	}
	else {
		low ? lightLoop<Input::MORPHED, true>(startSample, endSample, move)
		    : lightLoop<Input::MORPHED, false>(startSample, endSample, move);
	}
	return true;
}

template <LpLadderFilter::Slope kSlope>
[[gnu::always_inline]] inline void LpLadderFilter::stereoBySettings(q31_t* startSample, q31_t* endSample) {
	// What scaleInput() asks each time
	if (kSlope
	        != Slope::DRIVE_OVERSAMPLED // (only ever with more resonance than that: resonanceThresholdsForOversampling)
	    && morph <= 0 && processedResonance <= 510000000) {
		stereoLoop<kSlope == Slope::DRIVE_OVERSAMPLED ? Slope::DRIVE : kSlope, Input::CLEAN>(startSample, endSample);
	}
	else if (morph == 0) {
		stereoLoop<kSlope, Input::SATURATED>(startSample, endSample);
	}
	else {
		stereoLoop<kSlope, Input::MORPHED>(startSample, endSample);
	}
}

[[gnu::hot]] void LpLadderFilter::doFilterStereo(q31_t* startSample, q31_t* endSample) {
	if (lightStereo && lightStereoLoops(startSample, endSample)) {
		return;
	}
	if ((cpu_meter::variant & cpu_meter::kStereoInTurn) != 0) [[unlikely]] { // TEST BINS ONLY
		doFilterStereoInTurn(startSample, endSample);
	}
	else if (lpfMode == FilterMode::TRANSISTOR_24DB) {
		stereoBySettings<Slope::FULL>(startSample, endSample);
	}
	else if (lpfMode == FilterMode::TRANSISTOR_12DB) {
		stereoBySettings<Slope::HALF>(startSample, endSample);
	}
	else if (lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE) {
		if (doOversampling) {
			stereoBySettings<Slope::DRIVE_OVERSAMPLED>(startSample, endSample);
		}
		else {
			stereoBySettings<Slope::DRIVE>(startSample, endSample);
		}
	}
}

/// TEST BINS ONLY, for timing against
void LpLadderFilter::doFilterStereoInTurn(q31_t* startSample, q31_t* endSample) {

	// Half ladder
	if (lpfMode == FilterMode::TRANSISTOR_12DB) {

		q31_t* currentSample = startSample;
		do {
			*currentSample = do12dBLPFAny(*currentSample, l);
			currentSample += 1;
			*currentSample = do12dBLPFAny(*currentSample, r);
			currentSample += 1;
		} while (currentSample < endSample);
	}

	// Full ladder (regular)
	else if (lpfMode == FilterMode::TRANSISTOR_24DB) {
		q31_t* currentSample = startSample;
		do {
			*currentSample = do24dBLPFAny(*currentSample, l);

			currentSample += 1;
			*currentSample = do24dBLPFAny(*currentSample, r);

			currentSample += 1;
		} while (currentSample < endSample);
	}

	// Full ladder (drive)
	else if (lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE) {
		if (doOversampling) {
			q31_t* currentSample = startSample;
			do {
				// Linear interpolation works surprisingly well here - it doesn't lead to audible aliasing. But its big
				// problem is that it kills the highest frequencies, which is especially noticeable when resonance is
				// low. This is because it'll turn all your high sine waves into triangles whose fundamental is lower in
				// amplitude. Now, if we immediately downsampled that again with no filtering, no problem, because those
				// new really high harmonics that make it triangular are still there. But after running it through the
				// ladder filter, those get doubly filtered out, leaving just the reduced-amplitude (fundamental) sine
				// waves where our old ones were. So instead, we need to do just a little bit more and take one extra,
				// previous sample into account in our interpolation. This is enough to make the HF loss inaudible
				// - although we can still see it on the spectrum analysis.

				// Insanely just doubling up our input values to oversample works better than fancy 3-sample
				// interpolation. And even, making our "interpolated" sample just a 0 and doubling the amplitude of the
				// actual sample works very nearly as well as this, but gives a little bit more aliasing on high notes
				// fed in.

				doDriveLPFAny(*currentSample, l);

				// Crude downsampling - just take every second sample, with no anti-aliasing filter. Works fine cos the
				// ladder LPF filter takes care of lots of those high harmonics!
				q31_t outputSampleToKeep = doDriveLPFAny(*currentSample, l);

				// Only perform the final saturation stage on this one sample, which we want to keep
				*currentSample = getTanHUnknown(outputSampleToKeep, 4);

				currentSample += 1;
				doDriveLPFAny(*currentSample, r);

				// Crude downsampling - just take every second sample, with no anti-aliasing filter. Works fine cos the
				// ladder LPF filter takes care of lots of those high harmonics!
				outputSampleToKeep = doDriveLPFAny(*currentSample, r);

				// Only perform the final saturation stage on this one sample, which we want to keep
				*currentSample = getTanHUnknown(outputSampleToKeep, 4);

				currentSample += 1;
			} while (currentSample < endSample);
		}

		else {
			q31_t* currentSample = startSample;
			do {
				q31_t outputSampleToKeep = doDriveLPFAny(*currentSample, l);
				*currentSample = getTanHUnknown(outputSampleToKeep, 4);

				currentSample += 1;
				outputSampleToKeep = doDriveLPFAny(*currentSample, r);
				*currentSample = getTanHUnknown(outputSampleToKeep, 4);

				currentSample += 1;
			} while (currentSample < endSample);
		}
	}
}
// A sample at a time, whatever the settings: what the FEEDBACK loop uses, to keep its code small
[[gnu::always_inline]] inline q31_t LpLadderFilter::do12dBLPFAny(q31_t input, LpLadderState& state) {
	// For drive filter, apply some heavily lowpassed noise to the filter frequency, to add analog-ness
	q31_t noise = getNoise() >> 2; // StorageManager::devVarA;// 2;
	q31_t distanceToGo = noise - state.noiseLastValue;
	state.noiseLastValue += distanceToGo >> 7; // StorageManager::devVarB;
	q31_t noisy_m = moveability + multiply_32x32_rshift32(moveability, state.noiseLastValue);

	q31_t feedbacksSum = state.lpfLPF1.getFeedbackOutput(lpf1Feedback) + state.lpfLPF2.getFeedbackOutput(lpf2Feedback)
	                     + state.lpfLPF3.getFeedbackOutput(divideBy1PlusTannedFrequency);
	q31_t x = scaleInputAny(input, feedbacksSum);

	// Only saturate if resonance is high enough. Surprisingly, saturation makes no audible difference until very near
	// the point of feedback if (processedResonance > 510000000) { // Re-check this? 	x = getTanHUnknown(x, 1); //
	// Saturation
	// }

	return state.lpfLPF3.doAPF(state.lpfLPF2.doFilter(state.lpfLPF1.doFilter(x, noisy_m), noisy_m), noisy_m) << 1;
}
[[gnu::always_inline]] inline q31_t LpLadderFilter::do24dBLPFAny(q31_t input, LpLadderState& state) {

	// For drive filter, apply some heavily lowpassed noise to the filter frequency, to add analog-ness
	q31_t noise = getNoise() >> 2; // StorageManager::devVarA;// 2;
	q31_t distanceToGo = noise - state.noiseLastValue;
	state.noiseLastValue += distanceToGo >> 7; // StorageManager::devVarB;
	q31_t noisy_m = moveability + multiply_32x32_rshift32(moveability, state.noiseLastValue);

	q31_t feedbacksSum = (state.lpfLPF1.getFeedbackOutputWithoutLshift(lpf1Feedback)
	                      + state.lpfLPF2.getFeedbackOutputWithoutLshift(lpf2Feedback)
	                      + state.lpfLPF3.getFeedbackOutputWithoutLshift(lpf3Feedback)
	                      + state.lpfLPF4.getFeedbackOutputWithoutLshift(divideBy1PlusTannedFrequency))
	                     << 2;

	// Note: in the line above, we "should" halve filterSetConfig->divideBy1plusg to get it into the 1=1073741824 range.
	// But it doesn't sound as good. Primarily it stops us getting to full resonance. But even if we allow further
	// resonance increase, the sound just doesn't quite compare. Lucky I discovered this by mistake

	q31_t x = scaleInputAny(input, feedbacksSum);

	// Only saturate if resonance is high enough. Surprisingly, saturation makes no audible difference until very near
	// the point of feedback

	// if (processedResonance > 900000000) {
	// 	x = getTanHUnknown(x, 1);
	// }

	return state.lpfLPF4.doFilter(
	           state.lpfLPF3.doFilter(state.lpfLPF2.doFilter(state.lpfLPF1.doFilter(x, noisy_m), noisy_m), noisy_m),
	           noisy_m)
	       << 1;
}

[[gnu::always_inline]] inline q31_t LpLadderFilter::doDriveLPFAny(q31_t input, LpLadderState& state) {

	// For drive filter, apply some heavily lowpassed noise to the filter frequency, to add analog-ness
	q31_t noise = getNoise() >> 2; // StorageManager::devVarA;// 2;
	q31_t distanceToGo = noise - state.noiseLastValue;
	state.noiseLastValue += distanceToGo >> 7; // StorageManager::devVarB;
	q31_t noisy_m = moveability + multiply_32x32_rshift32(moveability, state.noiseLastValue);

	q31_t feedbacksSum = (state.lpfLPF1.getFeedbackOutputWithoutLshift(lpf1Feedback)
	                      + state.lpfLPF2.getFeedbackOutputWithoutLshift(lpf2Feedback)
	                      + state.lpfLPF3.getFeedbackOutputWithoutLshift(lpf3Feedback)
	                      + state.lpfLPF4.getFeedbackOutputWithoutLshift(divideBy1PlusTannedFrequency))
	                     << 2;

	// Note: in the line above, we "should" halve filterSetConfig->divideBy1plusg to get it into the 1=1073741824 range.
	// But it doesn't sound as good. Primarily it stops us getting to full resonance. But even if we allow further
	// resonance increase, the sound just doesn't quite compare. Lucky I discovered this by mistake

	// Saturate feedback
	feedbacksSum = getTanHUnknown(feedbacksSum, 7);

	// We don't saturate the input anymore, because that's the place where we'd get the most aliasing!
	q31_t x = scaleInputAny(input, feedbacksSum);

	q31_t a = state.lpfLPF1.doFilter(x, noisy_m);

	q31_t b = state.lpfLPF2.doFilter(a, noisy_m);

	q31_t c = state.lpfLPF3.doFilter(b, noisy_m);

	q31_t d = state.lpfLPF4.doFilter(c, noisy_m) << 1;

	return d;
}

// The same filters inside the voice FEEDBACK loop (see FeedbackChannel)
[[gnu::hot]] void LpLadderFilter::doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement,
                                                   FeedbackChannel& fb, q31_t gain) {
	if (lpfMode == FilterMode::TRANSISTOR_12DB) {
		feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain,
		                 [this](q31_t x) { return do12dBLPFAny(x, l); });
	}
	else if (lpfMode == FilterMode::TRANSISTOR_24DB) {
		feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain,
		                 [this](q31_t x) { return do24dBLPFAny(x, l); });
	}
	else if (lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE) {
		if (doOversampling) {
			feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain, [this](q31_t x) {
				doDriveLPFAny(x, l);
				return getTanHUnknown(doDriveLPFAny(x, l), 4);
			});
		}
		else {
			feedbackLoopMono(startSample, endSample, sampleIncrement, fb, gain,
			                 [this](q31_t x) { return getTanHUnknown(doDriveLPFAny(x, l), 4); });
		}
	}
}

[[gnu::hot]] void LpLadderFilter::doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL,
                                                         FeedbackChannel& fbR, q31_t gain) {
	if (lpfMode == FilterMode::TRANSISTOR_12DB) {
		feedbackLoopStereo(
		    startSample, endSample, fbL, fbR, gain, [this](q31_t x) { return do12dBLPFAny(x, l); },
		    [this](q31_t x) { return do12dBLPFAny(x, r); });
	}
	else if (lpfMode == FilterMode::TRANSISTOR_24DB) {
		feedbackLoopStereo(
		    startSample, endSample, fbL, fbR, gain, [this](q31_t x) { return do24dBLPFAny(x, l); },
		    [this](q31_t x) { return do24dBLPFAny(x, r); });
	}
	else if (lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE) {
		if (doOversampling) {
			feedbackLoopStereo(
			    startSample, endSample, fbL, fbR, gain,
			    [this](q31_t x) {
				    doDriveLPFAny(x, l);
				    return getTanHUnknown(doDriveLPFAny(x, l), 4);
			    },
			    [this](q31_t x) {
				    doDriveLPFAny(x, r);
				    return getTanHUnknown(doDriveLPFAny(x, r), 4);
			    });
		}
		else {
			feedbackLoopStereo(
			    startSample, endSample, fbL, fbR, gain,
			    [this](q31_t x) { return getTanHUnknown(doDriveLPFAny(x, l), 4); },
			    [this](q31_t x) { return getTanHUnknown(doDriveLPFAny(x, r), 4); });
		}
	}
}
} // namespace deluge::dsp::filter
