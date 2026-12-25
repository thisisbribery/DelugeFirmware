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


#include "dsp/filter/light_ladders.h"
#include "util/fixedpoint.h"
#include "util/functions.h"
#include "util/waves.h"
#include <algorithm>
#include <arm_neon.h>

namespace deluge::dsp::filter {

namespace {

/// The wander's next step, for a render of this many samples: about as far and as fast as a step a sample takes it
[[gnu::always_inline]] inline q31_t wanderOn(q31_t& wander, int32_t samples) {
	// 2^14 over the square root of 1, 2 to 3, 4 to 7...
	static constexpr int16_t kRoots[8] = {16384, 10362, 7100, 4950, 3480, 2456, 1736, 1448};
	samples = std::clamp<int32_t>(samples, 1, 128);
	jcong = 69069 * jcong + 1234567;
	const q31_t to = multiply_32x32_rshift32(static_cast<q31_t>(jcong), kRoots[31 - clz(samples)] << 16);
	wander += ((to - wander) >> 7) * samples;
	return wander;
}

/// Two whole numbers as fractions of 2^31
[[gnu::always_inline]] inline float32x2_t fractions(int32_t low, int32_t high) {
	return vcvt_n_f32_s32(vcreate_s32(static_cast<uint32_t>(low) | (static_cast<uint64_t>(high) << 32)), 31);
}

/// x to x^4, of the first of x
[[gnu::always_inline]] inline float32x4_t powers(float32x2_t x) {
	const float32x2_t square = vmul_f32(x, x);
	const float32x2_t both = vtrn_f32(x, square).val[0];
	return vcombine_f32(both, vmul_lane_f32(both, square, 0));
}

/// The ladder's tanh gets to 1 at a sixteenth of the range
constexpr float kTop = 1 << 27;
/// tanh(x) as x / sqrt(1 + x^2 (kBend + kBend2 x^2)), held from kMost: within 0.0075, and right for the small
constexpr float kBend = 0.73006653f, kBend2 = 0.01942467f, kMost = 2.7f;

/// What to multiply x with for its tanh
[[gnu::always_inline]] inline float32x2_t bent(float32x2_t x) {
	const float32x2_t square = vmin_f32(vmul_f32(x, x), vdup_n_f32(kMost * kMost));
	const float32x2_t by = vadd_f32(
	    vmul_f32(vadd_f32(vmul_f32(square, vdup_n_f32(kBend2)), vdup_n_f32(kBend)), square), vdup_n_f32(1.f));
	return vrsqrte_f32(by); // (8 bits will do)
}

} // namespace

bool LightLadders::fits(const LpLadderFilter& low, const HpLadderFilter* high) {
	return low.lpfMode == FilterMode::TRANSISTOR_24DB && low.dryFade < 0.001f
	       && (high == nullptr
	           || (high->morph_ == 0 && high->hpfProcessedResonance <= 750000000 && high->dryFade < 0.001f));
}

/// The low pass. Each pole is, with a = 1 - 2 G and G how far it moves,
///     out = (was + is) / 2,   is = a was + 2 G in
/// So with every state over 2 G^n, and what one adds to the next summed on the way, only a is left to multiply with.
/// What is fed back goes straight into the first.
///
/// The high pass is one pole, taken from its input, then two in a loop: made = K (that + what is fed back), of which
/// the second takes in what is over its state, and the third what is left of that. Their states are over what each
/// takes in for 1.
///
/// The saturation bends what goes into the first pole. How far is worked out a sample ahead, from the input and what
/// was fed back into the sample before: that moves far less than the input does.
template <bool kHigh, bool kSaturate>
[[gnu::hot, gnu::noinline]] void LightLadders::play(LpLadderFilter& low, HpLadderFilter* high, q31_t* sample,
                                                    q31_t* const end) {
	const q31_t wander = wanderOn(low.l.noiseLastValue, (end - sample) >> 1);
	const float32x2_t one = vdup_n_f32(1.f);
	const float32x2_t moveAndDivide =
	    fractions(multiply_accumulate_32x32_rshift32(low.moveability, low.moveability, wander),
	              low.divideByTotalMoveabilityAndProcessedResonance);
	const float32x2_t resonanceAndMorph = fractions(low.processedResonance, low.morph);
	float32x4_t backs = vcombine_f32(fractions(low.lpf1Feedback, low.lpf2Feedback),
	                                 fractions(low.lpf3Feedback, low.divideBy1PlusTannedFrequency));
	const float32x4_t gs = powers(moveAndDivide);
	const float32x2_t twices = vadd_f32(moveAndDivide, moveAndDivide);
	const float32x2_t stay = vsub_f32(one, twices); // a
	const float32x2_t back = vmul_f32(vmul_lane_f32(twices, resonanceAndMorph, 0), vdup_n_f32(-16.f));
	float32x2_t level = twices; // (in the second)
	if constexpr (kSaturate) {
		level = vadd_f32(level, resonanceAndMorph); // MORPH is some more of the input, for it to saturate
	}
	backs = vmulq_f32(vmulq_lane_f32(backs, back, 1), gs);

	// The high pass
	float32x2_t twice{}, hb{}, e1{}, e2{}, e3{}, scalesH{};
	if constexpr (kHigh) {
		const float32x2_t moveH = fractions(std::max<q31_t>(high->fc, 1 << 10), 0);
		const float32x2_t both = vadd_f32(moveH, moveH);
		const float32x2_t left = vsub_f32(one, moveH);
		const float32x2_t divideAndLevel =
		    vmul_f32(fractions(high->divideByTotalMoveability, high->hpfDivideByProcessedResonance),
		             vcreate_f32(0x4280000041800000)); // 16, 64
		const float32x2_t takes = vtrn_f32(one, vmul_f32(both, left)).val[0];
		twice = vtrn_f32(both, vsub_f32(one, both)).val[0];
		hb = vmul_lane_f32(fractions(high->hpfHPF3Feedback, high->hpfLPF1Feedback),
		                   vadd_f32(divideAndLevel, divideAndLevel), 0);
		hb = vsub_f32(vmul_f32(hb, takes), vcreate_f32(0x000000003F800000)); // 1, 0
		const float32x2_t scale = vmul_f32(divideAndLevel, left);
		level = vmul_f32(level, vdup_lane_f32(vmul_lane_f32(scale, divideAndLevel, 1), 0));
		scalesH = vmul_lane_f32(takes, scale, 0);
	}

	// What a state is over, and one over that
	float32x2_t gain{};
	if constexpr (kSaturate) {
		gain = vtrn_f32(vmul_n_f32(vdup_lane_f32(level, 1), 1.f / kTop), vdup_n_f32(kBend2)).val[0];
		level = vdup_n_f32(kTop);
	}
	const float32x2_t into = vadd_f32(level, level);
	const float32x4_t scales = vmulq_lane_f32(gs, into, 1);
	const float32x4_t of = vcombine_f32(vext_f32(into, moveAndDivide, 1), scalesH);
	float32x4_t over = vrecpeq_f32(of);
	over = vmulq_f32(over, vrecpsq_f32(of, over));
	over = vmulq_f32(over, vrecpsq_f32(of, over));
	const float32x4_t overs = vmulq_lane_f32(powers(vrev64_f32(vget_low_f32(over))), vget_low_f32(over), 0);

	int32_t* const statesL = &low.l.lpfLPF1.memory;
	int32_t* const statesR = &low.r.lpfLPF1.memory;
	const float32x4x2_t was = vzipq_f32(vmulq_f32(vcvtq_f32_s32(vld1q_s32(statesL)), overs),
	                                    vmulq_f32(vcvtq_f32_s32(vld1q_s32(statesR)), overs));
	const float32x2_t s1 = vget_low_f32(was.val[0]), s2 = vget_high_f32(was.val[0]), s3 = vget_low_f32(was.val[1]);
	float32x2_t t4 = vget_high_f32(was.val[1]);

	float32x2_t r{};
	if constexpr (kHigh) {
		e1 = vcvt_f32_s32(
		    vld1_lane_s32(&high->r.hpfHPF1.memory, vld1_dup_s32(&high->l.hpfHPF1.memory), 1));
		e2 = vcvt_f32_s32(
		    vld1_lane_s32(&high->r.hpfHPF3.memory, vld1_dup_s32(&high->l.hpfHPF3.memory), 1));
		e3 = vcvt_f32_s32(
		    vld1_lane_s32(&high->r.hpfLPF1.memory, vld1_dup_s32(&high->l.hpfLPF1.memory), 1));
		e2 = vmul_lane_f32(e2, vget_high_f32(over), 0);
		e3 = vmul_lane_f32(e3, vget_high_f32(over), 1);
		r = vmla_lane_f32(vmul_lane_f32(e2, hb, 0), e3, hb, 1);
	}

	const float32x2_t as = vtrn_f32(stay, vdup_lane_f32(vget_high_f32(scales), 1)).val[0];
	// With q what the second to fourth states will be before the first's new one is added to all of them:
	float32x2_t q1 = vmul_lane_f32(s1, as, 0), q2 = vadd_f32(vmul_lane_f32(s2, as, 0), s1),
	            q3 = vadd_f32(vmul_lane_f32(s3, as, 0), s2), q4 = vadd_f32(vmul_lane_f32(t4, as, 0), s3);
	// What is fed back, from the states as they are
	float32x2_t w = vmla_lane_f32(vmla_lane_f32(vmla_lane_f32(vmul_lane_f32(s1, vget_low_f32(backs), 0), s2,
	                                                          vget_low_f32(backs), 1),
	                                            s3, vget_high_f32(backs), 0),
	                              t4, vget_high_f32(backs), 1);
	// and from here on, from the first's new one and those
	const float32x4_t zero = vdupq_n_f32(0.f);
	backs = vaddq_f32(backs, vextq_f32(backs, zero, 1));
	backs = vaddq_f32(backs, vextq_f32(backs, zero, 2));
	float32x2_t cl = vget_low_f32(backs);
	const float32x2_t ch = vget_high_f32(backs);
	if constexpr (!kSaturate) {
		cl = vadd_f32(cl, vtrn_f32(stay, vget_low_f32(zero)).val[0]); // (its own staying goes in with it)
		w = vadd_f32(w, q1);
	}

	const q31_t* from = sample;
	const auto next = [&]() {
		float32x2_t x = vcvt_f32_s32(vld1_s32(from));
		from += 2;
		if constexpr (kHigh) {
			x = vsub_f32(x, e1);
			e1 = vmla_lane_f32(e1, x, twice, 0);
			x = vadd_f32(x, r);
			const float32x2_t made = vadd_f32(x, e2);
			e2 = vmla_lane_f32(e2, x, twice, 0);
			e3 = vadd_f32(vmul_lane_f32(e3, twice, 1), x);
			r = vmla_lane_f32(vmul_lane_f32(e2, hb, 0), e3, hb, 1);
			x = made;
		}
		return kSaturate ? vmul_lane_f32(x, gain, 0) : x;
	};
	const float32x2_t most = vdup_n_f32(kMost), least = vdup_n_f32(-kMost);
	float32x2_t t1, t2, t3, b = one;
	float32x2_t u = vadd_f32(w, next());
	if constexpr (kSaturate) {
		b = bent(u);
	}
	const auto move = [&]() {
		t1 = kSaturate ? vmla_f32(q1, vmax_f32(vmin_f32(u, most), least), b) : u;
		t2 = vadd_f32(q2, t1);
		t3 = vadd_f32(q3, t2);
		const float32x2_t before = t4;
		t4 = vadd_f32(q4, t3);
		vst1_s32(sample, vcvt_s32_f32(vmul_lane_f32(vadd_f32(before, t4), as, 1)));
		sample += 2;
	};
#if defined(__arm__)
	// The loop below in the order that leaves the A9 the least to wait for (a search over the orders its figures allow)
		const float32x2_t most2 = vdup_n_f32(kMost * kMost), bend = vdup_n_f32(kBend);
	if (from == end) [[unlikely]] {}
	else if constexpr (kSaturate && kHigh) {
		float32x4_t q12 = vcombine_f32(q1, q2), q34 = vcombine_f32(q3, q4), t4w = vcombine_f32(t4, w), ub = vcombine_f32(u, b), e12 = vcombine_f32(e1, e2), e3r = vcombine_f32(e3, r);
		float32x4_t t23, mo, sx;
		const float32x4_t c = vcombine_f32(cl, ch), ag = vcombine_f32(as, gain), th = vcombine_f32(twice, hb), ends = vcombine_f32(most, least), bends = vcombine_f32(most2, bend);
		asm volatile(
		    "1:\n"
		    "vld1.32 {%f[sx]}, [%[from]]!\n"
		    "vmin.f32 %e[ub], %e[ub], %e[ends]\n"
		    "vcvt.f32.s32 %f[sx], %f[sx]\n"
		    "vsub.f32 %f[sx], %f[sx], %e[e12]\n"
		    "vadd.f32 %f[mo], %f[q34], %e[t4w]\n"
		    "vmax.f32 %e[ub], %e[ub], %f[ends]\n"
		    "vmla.f32 %e[e12], %f[sx], %e[th][0]\n"
		    "vadd.f32 %f[sx], %f[sx], %f[e3r]\n"
		    "vadd.f32 %e[mo], %f[sx], %f[e12]\n"
		    "vmla.f32 %e[q12], %e[ub], %f[ub]\n"
		    "vmul.f32 %e[e3r], %e[e3r], %e[th][1]\n"
		    "vmul.f32 %e[mo], %e[mo], %f[ag][0]\n"
		    "vadd.f32 %e[e3r], %e[e3r], %f[sx]\n"
		    "vmla.f32 %f[e12], %f[sx], %e[th][0]\n"
		    "vadd.f32 %e[sx], %f[t4w], %e[mo]\n"
		    "vmul.f32 %f[t4w], %f[q12], %e[c][1]\n"
		    "vadd.f32 %e[t23], %f[q12], %e[q12]\n"
		    "vmul.f32 %e[sx], %e[sx], %e[sx]\n"
		    "vmla.f32 %f[t4w], %e[q34], %f[c][0]\n"
		    "vmul.f32 %f[q12], %e[t23], %e[ag][0]\n"
		    "vadd.f32 %f[t23], %e[q34], %e[t23]\n"
		    "vmin.f32 %e[sx], %e[sx], %e[bends]\n"
		    "vmul.f32 %f[e3r], %f[e12], %f[th][0]\n"
		    "vadd.f32 %e[t4w], %f[q34], %f[t23]\n"
		    "vmla.f32 %f[t4w], %f[q34], %f[c][1]\n"
		    "vmul.f32 %f[ub], %e[sx], %f[ag][1]\n"
		    "vadd.f32 %f[mo], %f[mo], %f[t23]\n"
		    "vmul.f32 %e[q34], %f[t23], %e[ag][0]\n"
		    "vmul.f32 %f[q34], %e[t4w], %e[ag][0]\n"
		    "vadd.f32 %f[ub], %f[ub], %f[bends]\n"
		    "vmul.f32 %f[mo], %f[mo], %e[ag][1]\n"
		    "vmla.f32 %f[t4w], %e[q12], %e[c][0]\n"
		    "vadd.f32 %e[q34], %e[q34], %e[t23]\n"
		    "vmul.f32 %f[ub], %f[ub], %e[sx]\n"
		    "vadd.f32 %f[q12], %f[q12], %e[q12]\n"
		    "vmul.f32 %e[q12], %e[q12], %e[ag][0]\n"
		    "vadd.f32 %f[q34], %f[q34], %f[t23]\n"
		    "vcvt.s32.f32 %f[mo], %f[mo]\n"
		    "vadd.f32 %f[ub], %f[ub], %P[one]\n"
		    "vmla.f32 %f[e3r], %e[e3r], %f[th][1]\n"
		    "vadd.f32 %e[ub], %f[t4w], %e[mo]\n"
		    "vst1.32 {%f[mo]}, [%[sample]]!\n"
		    "vrsqrte.f32 %f[ub], %f[ub]\n"
		    "cmp %[from], %[end]\n"
		    "bne 1b\n"
		    : [from] "+r"(from), [sample] "+r"(sample), [q12] "+w"(q12), [q34] "+w"(q34), [t4w] "+w"(t4w), [ub] "+w"(ub), [e12] "+w"(e12), [e3r] "+w"(e3r), [t23] "=&w"(t23), [mo] "=&w"(mo), [sx] "=&w"(sx)
		    : [end] "r"(end), [c] "t"(c), [ag] "t"(ag), [th] "t"(th), [ends] "w"(ends), [bends] "w"(bends), [one] "w"(one)
		    : "cc", "memory");
		q1 = vget_low_f32(q12);
		q2 = vget_high_f32(q12);
		q3 = vget_low_f32(q34);
		q4 = vget_high_f32(q34);
		t4 = vget_low_f32(t4w);
		w = vget_high_f32(t4w);
		u = vget_low_f32(ub);
		b = vget_high_f32(ub);
		e1 = vget_low_f32(e12);
		e2 = vget_high_f32(e12);
		e3 = vget_low_f32(e3r);
		r = vget_high_f32(e3r);
	}
	else if constexpr (kSaturate) {
		float32x4_t q12 = vcombine_f32(q1, q2), q34 = vcombine_f32(q3, q4), t4w = vcombine_f32(t4, w), ub = vcombine_f32(u, b);
		float32x4_t t23, mo, sx;
		const float32x4_t c = vcombine_f32(cl, ch), ag = vcombine_f32(as, gain), ends = vcombine_f32(most, least), bends = vcombine_f32(most2, bend);
		asm volatile(
		    "1:\n"
		    "vld1.32 {%e[mo]}, [%[from]]!\n"
		    "vmin.f32 %e[ub], %e[ub], %e[ends]\n"
		    "vcvt.f32.s32 %e[mo], %e[mo]\n"
		    "vmax.f32 %e[ub], %e[ub], %f[ends]\n"
		    "vadd.f32 %f[mo], %f[q34], %e[t4w]\n"
		    "vmul.f32 %e[mo], %e[mo], %f[ag][0]\n"
		    "vmla.f32 %e[q12], %e[ub], %f[ub]\n"
		    "vadd.f32 %e[sx], %f[t4w], %e[mo]\n"
		    "vmul.f32 %f[t4w], %f[q12], %e[c][1]\n"
		    "vmul.f32 %e[sx], %e[sx], %e[sx]\n"
		    "vmla.f32 %f[t4w], %e[q34], %f[c][0]\n"
		    "vadd.f32 %e[t23], %f[q12], %e[q12]\n"
		    "vmin.f32 %e[sx], %e[sx], %e[bends]\n"
		    "vadd.f32 %f[t23], %e[q34], %e[t23]\n"
		    "vmul.f32 %f[q12], %e[t23], %e[ag][0]\n"
		    "vmla.f32 %f[t4w], %f[q34], %f[c][1]\n"
		    "vmul.f32 %f[ub], %e[sx], %f[ag][1]\n"
		    "vadd.f32 %f[mo], %f[mo], %f[t23]\n"
		    "vadd.f32 %e[t4w], %f[q34], %f[t23]\n"
		    "vmul.f32 %e[q34], %f[t23], %e[ag][0]\n"
		    "vadd.f32 %f[ub], %f[ub], %f[bends]\n"
		    "vmul.f32 %f[mo], %f[mo], %e[ag][1]\n"
		    "vmla.f32 %f[t4w], %e[q12], %e[c][0]\n"
		    "vadd.f32 %f[q12], %f[q12], %e[q12]\n"
		    "vmul.f32 %f[ub], %f[ub], %e[sx]\n"
		    "vmul.f32 %f[q34], %e[t4w], %e[ag][0]\n"
		    "vadd.f32 %e[q34], %e[q34], %e[t23]\n"
		    "vmul.f32 %e[q12], %e[q12], %e[ag][0]\n"
		    "vcvt.s32.f32 %f[mo], %f[mo]\n"
		    "vadd.f32 %f[ub], %f[ub], %P[one]\n"
		    "vadd.f32 %f[q34], %f[q34], %f[t23]\n"
		    "vadd.f32 %e[ub], %f[t4w], %e[mo]\n"
		    "vst1.32 {%f[mo]}, [%[sample]]!\n"
		    "vrsqrte.f32 %f[ub], %f[ub]\n"
		    "cmp %[from], %[end]\n"
		    "bne 1b\n"
		    : [from] "+r"(from), [sample] "+r"(sample), [q12] "+w"(q12), [q34] "+w"(q34), [t4w] "+w"(t4w), [ub] "+w"(ub), [t23] "=&w"(t23), [mo] "=&w"(mo), [sx] "=&w"(sx)
		    : [end] "r"(end), [c] "t"(c), [ag] "t"(ag), [ends] "w"(ends), [bends] "w"(bends), [one] "w"(one)
		    : "cc", "memory");
		q1 = vget_low_f32(q12);
		q2 = vget_high_f32(q12);
		q3 = vget_low_f32(q34);
		q4 = vget_high_f32(q34);
		t4 = vget_low_f32(t4w);
		w = vget_high_f32(t4w);
		u = vget_low_f32(ub);
		b = vget_high_f32(ub);
	}
	else if constexpr (kHigh) {
		float32x4_t q12 = vcombine_f32(q1, q2), q34 = vcombine_f32(q3, q4), t4w = vcombine_f32(t4, w), ub = vcombine_f32(u, b), e12 = vcombine_f32(e1, e2), e3r = vcombine_f32(e3, r);
		float32x4_t t23, mo, sx;
		const float32x4_t c = vcombine_f32(cl, ch), ag = vcombine_f32(as, gain), th = vcombine_f32(twice, hb);
		asm volatile(
		    "1:\n"
		    "vmul.f32 %f[t4w], %e[ub], %e[c][0]\n"
		    "vld1.32 {%f[sx]}, [%[from]]!\n"
		    "vadd.f32 %e[t23], %f[q12], %e[ub]\n"
		    "vmla.f32 %f[t4w], %f[q12], %e[c][1]\n"
		    "vadd.f32 %f[mo], %f[q34], %e[t4w]\n"
		    "vcvt.f32.s32 %f[sx], %f[sx]\n"
		    "vadd.f32 %f[t23], %e[q34], %e[t23]\n"
		    "vmul.f32 %f[q12], %e[t23], %e[ag][0]\n"
		    "vmul.f32 %e[e3r], %e[e3r], %e[th][1]\n"
		    "vsub.f32 %f[sx], %f[sx], %e[e12]\n"
		    "vmla.f32 %f[t4w], %e[q34], %f[c][0]\n"
		    "vadd.f32 %e[t4w], %f[q34], %f[t23]\n"
		    "vadd.f32 %f[mo], %f[mo], %f[t23]\n"
		    "vmla.f32 %e[e12], %f[sx], %e[th][0]\n"
		    "vadd.f32 %f[sx], %f[sx], %f[e3r]\n"
		    "vmul.f32 %e[q34], %f[t23], %e[ag][0]\n"
		    "vmul.f32 %f[mo], %f[mo], %e[ag][1]\n"
		    "vmla.f32 %f[t4w], %f[q34], %f[c][1]\n"
		    "vadd.f32 %e[mo], %f[sx], %f[e12]\n"
		    "vmla.f32 %f[e12], %f[sx], %e[th][0]\n"
		    "vmul.f32 %f[q34], %e[t4w], %e[ag][0]\n"
		    "vcvt.s32.f32 %f[mo], %f[mo]\n"
		    "vadd.f32 %e[q34], %e[q34], %e[t23]\n"
		    "vadd.f32 %e[e3r], %e[e3r], %f[sx]\n"
		    "vadd.f32 %f[q12], %f[q12], %e[ub]\n"
		    "vadd.f32 %f[q34], %f[q34], %f[t23]\n"
		    "vadd.f32 %e[ub], %f[t4w], %e[mo]\n"
		    "vst1.32 {%f[mo]}, [%[sample]]!\n"
		    "vmul.f32 %f[e3r], %f[e12], %f[th][0]\n"
		    "vmla.f32 %f[e3r], %e[e3r], %f[th][1]\n"
		    "cmp %[from], %[end]\n"
		    "bne 1b\n"
		    : [from] "+r"(from), [sample] "+r"(sample), [q12] "+w"(q12), [q34] "+w"(q34), [t4w] "+w"(t4w), [ub] "+w"(ub), [e12] "+w"(e12), [e3r] "+w"(e3r), [t23] "=&w"(t23), [mo] "=&w"(mo), [sx] "=&w"(sx)
		    : [end] "r"(end), [c] "t"(c), [ag] "t"(ag), [th] "t"(th)
		    : "cc", "memory");
		q2 = vget_high_f32(q12);
		q3 = vget_low_f32(q34);
		q4 = vget_high_f32(q34);
		t4 = vget_low_f32(t4w);
		u = vget_low_f32(ub);
		e1 = vget_low_f32(e12);
		e2 = vget_high_f32(e12);
		e3 = vget_low_f32(e3r);
		r = vget_high_f32(e3r);
	}
	else {
		float32x4_t q12 = vcombine_f32(q1, q2), q34 = vcombine_f32(q3, q4), t4w = vcombine_f32(t4, w), ub = vcombine_f32(u, b);
		float32x4_t t23, mo;
		const float32x4_t c = vcombine_f32(cl, ch), ag = vcombine_f32(as, gain);
		asm volatile(
		    "1:\n"
		    "vmul.f32 %f[t4w], %f[q12], %e[c][1]\n"
		    "vadd.f32 %e[t23], %f[q12], %e[ub]\n"
		    "vmla.f32 %f[t4w], %e[q34], %f[c][0]\n"
		    "vld1.32 {%e[mo]}, [%[from]]!\n"
		    "vadd.f32 %f[mo], %f[q34], %e[t4w]\n"
		    "vadd.f32 %f[t23], %e[q34], %e[t23]\n"
		    "vmul.f32 %f[q12], %e[t23], %e[ag][0]\n"
		    "vmla.f32 %f[t4w], %f[q34], %f[c][1]\n"
		    "vcvt.f32.s32 %e[mo], %e[mo]\n"
		    "vadd.f32 %f[mo], %f[mo], %f[t23]\n"
		    "vadd.f32 %e[t4w], %f[q34], %f[t23]\n"
		    "vmul.f32 %e[q34], %f[t23], %e[ag][0]\n"
		    "vmla.f32 %f[t4w], %e[ub], %e[c][0]\n"
		    "vmul.f32 %f[mo], %f[mo], %e[ag][1]\n"
		    "vmul.f32 %f[q34], %e[t4w], %e[ag][0]\n"
		    "vadd.f32 %e[q34], %e[q34], %e[t23]\n"
		    "vadd.f32 %f[q12], %f[q12], %e[ub]\n"
		    "vcvt.s32.f32 %f[mo], %f[mo]\n"
		    "vadd.f32 %f[q34], %f[q34], %f[t23]\n"
		    "vadd.f32 %e[ub], %f[t4w], %e[mo]\n"
		    "vst1.32 {%f[mo]}, [%[sample]]!\n"
		    "cmp %[from], %[end]\n"
		    "bne 1b\n"
		    : [from] "+r"(from), [sample] "+r"(sample), [q12] "+w"(q12), [q34] "+w"(q34), [t4w] "+w"(t4w), [ub] "+w"(ub), [t23] "=&w"(t23), [mo] "=&w"(mo)
		    : [end] "r"(end), [c] "t"(c), [ag] "t"(ag)
		    : "cc", "memory");
		q2 = vget_high_f32(q12);
		q3 = vget_low_f32(q34);
		q4 = vget_high_f32(q34);
		t4 = vget_low_f32(t4w);
		u = vget_low_f32(ub);
	}
	(void)most2, (void)bend;
#else
	while (from != end) {
		const float32x2_t m = next();
		const float32x2_t ahead = kSaturate ? bent(vadd_f32(w, m)) : m;
		w = vmla_lane_f32(vmla_lane_f32(vmul_lane_f32(q2, cl, 1), q3, ch, 0), q4, ch, 1);
		move();
		w = vmla_lane_f32(w, t1, cl, 0);
		q1 = vmul_lane_f32(t1, as, 0);
		q2 = vadd_f32(vmul_lane_f32(t2, as, 0), t1);
		q3 = vadd_f32(vmul_lane_f32(t3, as, 0), t2);
		q4 = vadd_f32(vmul_lane_f32(t4, as, 0), t3);
		u = vadd_f32(w, m);
		b = ahead;
	}
#endif
	move();

	const float32x4x2_t is = vuzpq_f32(vcombine_f32(t1, t2), vcombine_f32(t3, t4));
	vst1q_s32(statesL, vcvtq_s32_f32(vmulq_f32(is.val[0], scales)));
	vst1q_s32(statesR, vcvtq_s32_f32(vmulq_f32(is.val[1], scales)));
	if constexpr (kHigh) {
		const int32x2_t h1 = vcvt_s32_f32(e1), h2 = vcvt_s32_f32(vmul_lane_f32(e2, scalesH, 0)),
		                h3 = vcvt_s32_f32(vmul_lane_f32(e3, scalesH, 1));
		vst1_lane_s32(&high->l.hpfHPF1.memory, h1, 0);
		vst1_lane_s32(&high->l.hpfHPF3.memory, h2, 0);
		vst1_lane_s32(&high->l.hpfLPF1.memory, h3, 0);
		vst1_lane_s32(&high->r.hpfHPF1.memory, h1, 1);
		vst1_lane_s32(&high->r.hpfHPF3.memory, h2, 1);
		vst1_lane_s32(&high->r.hpfLPF1.memory, h3, 1);
	}
}

void LightLadders::render(LpLadderFilter& low, HpLadderFilter* high, q31_t* sample, q31_t* end) {
	const bool saturates = low.morph > 0 || low.processedResonance > 510000000;
	if (high != nullptr) {
		saturates ? play<true, true>(low, high, sample, end) : play<true, false>(low, high, sample, end);
	}
	else {
		saturates ? play<false, true>(low, high, sample, end) : play<false, false>(low, high, sample, end);
	}
}

} // namespace deluge::dsp::filter
