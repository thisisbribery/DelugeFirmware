/*
 * BROPHET filter: the "old" filter of Pro-54, Cmajor's port of Native Instruments' Pro-53.
 *
 * Portions Copyright (C) 2024 Cmajor Software Ltd (Pro-54, GPL-3.0), originally Native Instruments' Pro-53.
 * Deluge integration Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * This is a modified version: the filter alone, lowpass only, with the Deluge's cutoff, resonance and drive, in whole
 * numbers. Not affiliated with or endorsed by Native Instruments, Cmajor Software or Sequential.
 */

#pragma once

#include "dsp/filter/filter.h"
#include "util/fixedpoint.h"

namespace deluge::dsp::filter {

/// Two cascaded state variable stages (24 dB), the resonance on both, the output fed back to the input through a soft
/// clipper, and a sub-audio DC blocker on the output. Its passband drops as the resonance rises, as Pro-53's does.
/// Runs in whole numbers, Pro-54's 1 (a loud oscillator, 2^27 in the voice buffer) being 2^23: room for 256.
/// The input stops at 8, which at full resonance can reach 213.
class BrophetFilter : public Filter<BrophetFilter> {
public:
	BrophetFilter() = default;
	q31_t setConfig(q31_t frequency, q31_t resonance, FilterMode mode, q31_t morph, q31_t filterGain);
	void doFilter(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement);
	void doFilterStereo(q31_t* startSample, q31_t* endSample);
	void doFilterFeedback(q31_t* startSample, q31_t* endSample, int32_t sampleIncrement, FeedbackChannel& fb,
	                      q31_t gain);
	void doFilterStereoFeedback(q31_t* startSample, q31_t* endSample, FeedbackChannel& fbL, FeedbackChannel& fbR,
	                            q31_t gain);
	/// Whether setConfig() with these same settings again would change nothing
	[[nodiscard]] bool settled() const { return cached_ && f_ == fBefore_; }
	void resetFilter() {
		l = {};
		r = {};
		primed_ = false;
		cached_ = false;
	}

	/// One channel's state. All zeros is a valid start.
	struct State {
		q31_t bpf, lpf;   ///< First stage
		q31_t nbpf, nlpf; ///< Second stage
		q31_t dc;         ///< The DC blocker's running low pass
		bool fine;        ///< All but silent, and both stages kFineBits finer
	};
	/// What holds for a buffer but the cutoff
	struct Fixed {
		uint32_t damping; ///< Bottom half: the stages' damping. Top half: the output's gain
		q31_t driveGain;  ///< Into the drive's clipper, whose curve ends at 1
		q31_t clean;      ///< The input's share that skips the clipper (all of it at no drive)
		q31_t wet;        ///< The clipper's output, at its ceiling
		bool drive;
	};

private:
	template <bool kDrive>
	void run(q31_t* sample, int32_t n, int32_t increment, State& state) const;
	bool runSilent(q31_t* sample, int32_t n, int32_t increment, State& state) const;

	State l;
	State r;
	Fixed fixed_;
	q31_t f_;       ///< The stages' frequency (2 pi fc / fs, clamped for stability), 1 = 2^30
	q31_t fBefore_; ///< The last buffer's
	bool primed_;   ///< f_ holds a cutoff
	bool cached_;   ///< The last knobs below hold
	q31_t lastResonance_, lastMorph_;
	q31_t bend_; ///< For lastResonance_: how much it raises the cutoff
	q31_t fmax_; ///< The same: the highest stable frequency, 1 = 2^27
};

} // namespace deluge::dsp::filter
