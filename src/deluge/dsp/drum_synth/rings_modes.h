/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
// The resonator's inner loops, included by rings.cpp in its own namespace. Each does what modePass() does, four samples
// a turn, in an order worked out for the A9 (the unit takes one vector instruction at a time, two cycles each, and a
// multiply-add's result is nine cycles away). y2 = -a2 y2 + b0 dx + c1 y1 in place, so the two states swap roles.
#pragma once

/// Eight modes side by side, the gains still
template <bool kFirst, bool kInput>
[[gnu::noinline]] void modesEight(Voice& v, int32_t ka, int32_t kb, const float* dx, float* acc) {
	const float* from = acc;
	const float* const end = acc + 4 * kRun;
	const int32_t oa = 4 * ka, ob = 4 * kb;
	register float32x4_t ya1 asm("q8") = vld1q_f32(v.y1 + oa);
	register float32x4_t ya2 asm("q9") = vld1q_f32(v.y2 + oa);
	register float32x4_t yb1 asm("q10") = vld1q_f32(v.y1 + ob);
	register float32x4_t yb2 asm("q11") = vld1q_f32(v.y2 + ob);
	register float32x4_t ca asm("q12") = vld1q_f32(v.c1 + oa);
	register float32x4_t cb asm("q13") = vld1q_f32(v.c1 + ob);
	register float32x4_t na asm("q14") = vnegq_f32(vld1q_f32(v.a2 + oa));
	register float32x4_t nb asm("q15") = vnegq_f32(vld1q_f32(v.a2 + ob));
	register float32x4_t ba asm("q4") = vld1q_f32(v.b0 + oa);
	register float32x4_t bb asm("q5") = vld1q_f32(v.b0 + ob);
	register float32x4_t ga asm("q6") = vld1q_f32(v.gain + oa);
	register float32x4_t gb asm("q7") = vld1q_f32(v.gain + ob);
	if constexpr (kFirst && kInput) {
		asm volatile("1:\n"
		             "vld1.32 {d0-d1}, [%[dx]]!\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q9, q4, d0[0]\n"
		             "vmla.f32 q11, q5, d0[0]\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmla.f32 q8, q4, d0[1]\n"
		             "vmul.f32 q1, q6, q9\n"
		             "vmla.f32 q10, q5, d0[1]\n"
		             "vmla.f32 q1, q7, q11\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q11, q5, d1[0]\n"
		             "vmul.f32 q2, q6, q8\n"
		             "vmla.f32 q9, q4, d1[0]\n"
		             "vmla.f32 q2, q7, q10\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d1[1]\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmla.f32 q10, q5, d1[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q3, q6, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vst1.32 {d2-d5}, [%[acc]]!\n"
		             "vmla.f32 q3, q7, q11\n"
		             "vmul.f32 q1, q6, q8\n"
		             "vmla.f32 q1, q7, q10\n"
		             "vst1.32 {d6-d7}, [%[acc]]!\n"
		             "vst1.32 {d2-d3}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(yb1), "+w"(yb2)
		             : [end] "r"(end), "w"(ca), "w"(cb), "w"(na), "w"(nb), "w"(ba), "w"(bb), "w"(ga), "w"(gb)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7");
	}
	else if constexpr (kFirst && !kInput) {
		asm volatile("1:\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmul.f32 q1, q6, q9\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vmla.f32 q1, q7, q11\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q2, q6, q8\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q2, q7, q10\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vmul.f32 q3, q6, q9\n"
		             "vmla.f32 q3, q7, q11\n"
		             "vst1.32 {d2-d5}, [%[acc]]!\n"
		             "vmul.f32 q1, q6, q8\n"
		             "vmla.f32 q1, q7, q10\n"
		             "vst1.32 {d6-d7}, [%[acc]]!\n"
		             "vst1.32 {d2-d3}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(yb1), "+w"(yb2)
		             : [end] "r"(end), "w"(ca), "w"(cb), "w"(na), "w"(nb), "w"(ga), "w"(gb)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7");
	}
	else if constexpr (!kFirst && kInput) {
		asm volatile("1:\n"
		             "vld1.32 {d0-d1}, [%[dx]]!\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d0[0]\n"
		             "vmla.f32 q11, q5, d0[0]\n"
		             "vld1.32 {d2-d5}, [%[from]]!\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d0[1]\n"
		             "vmla.f32 q1, q6, q9\n"
		             "vmla.f32 q10, q5, d0[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q1, q7, q11\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vmla.f32 q9, q4, d1[0]\n"
		             "vmla.f32 q2, q6, q8\n"
		             "vld1.32 {d6-d7}, [%[from]]!\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q2, q7, q10\n"
		             "vmla.f32 q11, q5, d1[0]\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d1[1]\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmla.f32 q10, q5, d1[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vst1.32 {d2-d5}, [%[acc]]!\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vmla.f32 q3, q6, q9\n"
		             "vld1.32 {d2-d3}, [%[from]]!\n"
		             "vmla.f32 q1, q6, q8\n"
		             "vmla.f32 q3, q7, q11\n"
		             "vmla.f32 q1, q7, q10\n"
		             "vst1.32 {d6-d7}, [%[acc]]!\n"
		             "vst1.32 {d2-d3}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(yb1), "+w"(yb2)
		             : [end] "r"(end), "w"(ca), "w"(cb), "w"(na), "w"(nb), "w"(ba), "w"(bb), "w"(ga), "w"(gb)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7");
	}
	else {
		asm volatile("1:\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vld1.32 {d2-d5}, [%[from]]!\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vld1.32 {d6-d7}, [%[from]]!\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q1, q6, q9\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q1, q7, q11\n"
		             "vmul.f32 q11, q15, q11\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmla.f32 q2, q6, q8\n"
		             "vmla.f32 q11, q13, q10\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q2, q7, q10\n"
		             "vmul.f32 q10, q15, q10\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q3, q6, q9\n"
		             "vmla.f32 q10, q13, q11\n"
		             "vst1.32 {d2-d5}, [%[acc]]!\n"
		             "vld1.32 {d2-d3}, [%[from]]!\n"
		             "vmla.f32 q1, q6, q8\n"
		             "vmla.f32 q3, q7, q11\n"
		             "vmla.f32 q1, q7, q10\n"
		             "vst1.32 {d6-d7}, [%[acc]]!\n"
		             "vst1.32 {d2-d3}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(yb1), "+w"(yb2)
		             : [end] "r"(end), "w"(ca), "w"(cb), "w"(na), "w"(nb), "w"(ga), "w"(gb)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7");
	}
	vst1q_f32(v.y1 + oa, ya1);
	vst1q_f32(v.y2 + oa, ya2);
	vst1q_f32(v.y1 + ob, yb1);
	vst1q_f32(v.y2 + ob, yb2);
}

/// Four modes, the gains still
template <bool kFirst, bool kInput>
[[gnu::noinline]] void modesFour(Voice& v, int32_t ka, const float* dx, float* acc) {
	const float* from = acc;
	const float* const end = acc + 4 * kRun;
	const int32_t oa = 4 * ka;
	register float32x4_t ya1 asm("q8") = vld1q_f32(v.y1 + oa);
	register float32x4_t ya2 asm("q9") = vld1q_f32(v.y2 + oa);
	register float32x4_t ca asm("q12") = vld1q_f32(v.c1 + oa);
	register float32x4_t na asm("q14") = vnegq_f32(vld1q_f32(v.a2 + oa));
	register float32x4_t ba asm("q4") = vld1q_f32(v.b0 + oa);
	register float32x4_t ga asm("q6") = vld1q_f32(v.gain + oa);
	if constexpr (kFirst && kInput) {
		asm volatile("1:\n"
		             "vld1.32 {d10-d11}, [%[dx]]!\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d10[0]\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d10[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q0, q6, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d11[0]\n"
		             "vmul.f32 q1, q6, q8\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d11[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q2, q6, q9\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vmul.f32 q3, q6, q8\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(ba), "w"(ga)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	else if constexpr (kFirst && !kInput) {
		asm volatile("1:\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q0, q6, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q1, q6, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q2, q6, q9\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vmul.f32 q3, q6, q8\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(ga)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	else if constexpr (!kFirst && kInput) {
		asm volatile("1:\n"
		             "vld1.32 {d10-d11}, [%[dx]]!\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d10[0]\n"
		             "vld1.32 {d0-d3}, [%[from]]!\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d10[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q0, q6, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d11[0]\n"
		             "vmla.f32 q1, q6, q8\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d11[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vld1.32 {d4-d7}, [%[from]]!\n"
		             "vmla.f32 q2, q6, q9\n"
		             "vmla.f32 q3, q6, q8\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(ba), "w"(ga)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	else {
		asm volatile("1:\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vld1.32 {d0-d3}, [%[from]]!\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q0, q6, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmla.f32 q1, q6, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vld1.32 {d4-d7}, [%[from]]!\n"
		             "vmla.f32 q2, q6, q9\n"
		             "vmla.f32 q3, q6, q8\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(ga)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	vst1q_f32(v.y1 + oa, ya1);
	vst1q_f32(v.y2 + oa, ya2);
}

/// Four modes, the gains a step on each sample
template <bool kFirst, bool kInput>
[[gnu::noinline]] void modesFourMoving(Voice& v, int32_t ka, const float* dx, float* acc, const float* gainStep) {
	const float* from = acc;
	const float* const end = acc + 4 * kRun;
	const int32_t oa = 4 * ka;
	register float32x4_t ya1 asm("q8") = vld1q_f32(v.y1 + oa);
	register float32x4_t ya2 asm("q9") = vld1q_f32(v.y2 + oa);
	register float32x4_t ca asm("q12") = vld1q_f32(v.c1 + oa);
	register float32x4_t na asm("q14") = vnegq_f32(vld1q_f32(v.a2 + oa));
	register float32x4_t ba asm("q4") = vld1q_f32(v.b0 + oa);
	register float32x4_t ga asm("q6") = vld1q_f32(v.gain + oa);
	register float32x4_t gs asm("q7") = vld1q_f32(gainStep + oa);
	if constexpr (kFirst && kInput) {
		asm volatile("1:\n"
		             "vld1.32 {d10-d11}, [%[dx]]!\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d10[0]\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d10[1]\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q0, q6, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q9, q4, d11[0]\n"
		             "vmul.f32 q1, q6, q8\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d11[1]\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q2, q6, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vmul.f32 q3, q6, q8\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(ga)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(ba), "w"(gs)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	else if constexpr (kFirst && !kInput) {
		asm volatile("1:\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q0, q6, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q1, q6, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmul.f32 q2, q6, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmul.f32 q3, q6, q8\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(ga)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(gs)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	else if constexpr (!kFirst && kInput) {
		asm volatile("1:\n"
		             "vld1.32 {d10-d11}, [%[dx]]!\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q4, d10[0]\n"
		             "vld1.32 {d0-d3}, [%[from]]!\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d10[1]\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q0, q6, q9\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q9, q4, d11[0]\n"
		             "vmla.f32 q1, q6, q8\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vmla.f32 q8, q4, d11[1]\n"
		             "vld1.32 {d4-d7}, [%[from]]!\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q2, q6, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q3, q6, q8\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(ga)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(ba), "w"(gs)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	else {
		asm volatile("1:\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vld1.32 {d0-d3}, [%[from]]!\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q0, q6, q9\n"
		             "vld1.32 {d4-d7}, [%[from]]!\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmul.f32 q9, q14, q9\n"
		             "vmla.f32 q9, q12, q8\n"
		             "vmla.f32 q1, q6, q8\n"
		             "vmul.f32 q8, q14, q8\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q8, q12, q9\n"
		             "vmla.f32 q2, q6, q9\n"
		             "vadd.f32 q6, q6, q7\n"
		             "vmla.f32 q3, q6, q8\n"
		             "vst1.32 {d0-d3}, [%[acc]]!\n"
		             "vst1.32 {d4-d7}, [%[acc]]!\n"
		             "cmp %[acc], %[end]\n"
		             "bne 1b\n"
		             : [acc] "+r"(acc), [from] "+r"(from), [dx] "+r"(dx), "+w"(ya1), "+w"(ya2), "+w"(ga)
		             : [end] "r"(end), "w"(ca), "w"(na), "w"(gs)
		             : "cc", "memory", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d10", "d11");
	}
	vst1q_f32(v.y1 + oa, ya1);
	vst1q_f32(v.y2 + oa, ya2);
}
