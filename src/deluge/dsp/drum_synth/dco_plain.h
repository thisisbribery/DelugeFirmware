/*
 * A plain saw on BRUNO106's and BRASH101's oscillators: no pulse, sub or noise, and nothing moving but the pitch and
 * the amplitude. It's what most held notes are, so it has its own short way through. Bit for bit what the full one
 * (dco_parts.h) makes of it.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "dsp/drum_synth/brash101_vco.h"
#include "dsp/drum_synth/bruno106_dco.h"
#include "dsp/drum_synth/dco_parts.h"
#include "dsp/drum_synth/per_sample.h"
#include "dsp/oscillators/basic_waves.h"
#include "processing/engines/audio_engine.h"
#include "processing/engines/cpu_variant.h"
#include "util/fixedpoint.h"
#include <algorithm>
#include <cstdint>

namespace deluge::dsp::drum_synth::dco {

/// While the CPU is overloaded, the notes the Deluge's own saw plays as a bare ramp go without their edges smoothed too
[[gnu::always_inline]] inline bool leaveRough(uint32_t inc) {
	const int32_t direness = AudioEngine::cpuDireness;
	return direness > 0 && (cpu_meter::variant & cpu_meter::kKeepSmooth) == 0 && getTableNumber(inc).first < direness + 6;
}

/// The saw's steps, for the few buffers with one in reach. before is the phase two samples before the first.
[[gnu::noinline]] inline void smoothSaw(int32_t* out, int32_t n, uint32_t before, uint32_t inc, int32_t half,
                                        Reciprocal& r) {
	if (leaveRough(inc)) {
		return;
	}
	r.setFor(inc);
	forEachWrap(before, inc, r.recip, r.shift, n, [&](int32_t k, int32_t f) { addStep(out, n, k, f, half); });
}

/// Too loud for plainSaw()'s one more bit
[[gnu::always_inline]] inline bool tooLoudForPlain(int32_t amplitude, int32_t amplitudeTo) {
	return (static_cast<uint32_t>(amplitude | amplitudeTo) >> 29) != 0;
}

/// Adds a saw to n samples. x is the first one's phase, the top bit flipped, and gain twice the saw's peak there; it
/// goes up by step a sample if kRamp. One multiply a sample, on the integer side: at a buffer's 15 or so samples that
/// beats NEON, and the steps don't wait for NEON's stores.
template <bool kRamp>
[[gnu::always_inline]] inline void addRamps(int32_t* p, int32_t n, uint32_t x, uint32_t inc, int32_t gain,
                                            int32_t step) {
	n -= 4;
#if defined(__arm__)
	if (n >= 0) [[likely]] {
		// By hand, as the compiler won't load four at once, and takes them through NEON and the stack
		if constexpr (kRamp) {
			asm("1:	ldm %[p], {r4-r7}\n"
			    "	smmlar r4, %[x], %[gain], r4\n	add %[x], %[x], %[inc]\n	add %[gain], %[gain], %[step]\n"
			    "	smmlar r5, %[x], %[gain], r5\n	add %[x], %[x], %[inc]\n	add %[gain], %[gain], %[step]\n"
			    "	smmlar r6, %[x], %[gain], r6\n	add %[x], %[x], %[inc]\n	add %[gain], %[gain], %[step]\n"
			    "	smmlar r7, %[x], %[gain], r7\n	add %[x], %[x], %[inc]\n	add %[gain], %[gain], %[step]\n"
			    "	subs %[n], %[n], #4\n"
			    "	stm %[p]!, {r4-r7}\n"
			    "	bge 1b\n"
			    : [p] "+&r"(p), [n] "+&r"(n), [x] "+&r"(x), [gain] "+&r"(gain)
			    : [inc] "r"(inc), [step] "r"(step)
			    : "r4", "r5", "r6", "r7", "cc", "memory");
		}
		else {
			asm("1:	ldm %[p], {r4-r7}\n"
			    "	smmlar r4, %[x], %[gain], r4\n	add %[x], %[x], %[inc]\n"
			    "	smmlar r5, %[x], %[gain], r5\n	add %[x], %[x], %[inc]\n"
			    "	smmlar r6, %[x], %[gain], r6\n	add %[x], %[x], %[inc]\n"
			    "	smmlar r7, %[x], %[gain], r7\n	add %[x], %[x], %[inc]\n"
			    "	subs %[n], %[n], #4\n"
			    "	stm %[p]!, {r4-r7}\n"
			    "	bge 1b\n"
			    : [p] "+&r"(p), [n] "+&r"(n), [x] "+&r"(x)
			    : [inc] "r"(inc), [gain] "r"(gain)
			    : "r4", "r5", "r6", "r7", "cc", "memory");
		}
	}
#endif
	for (n += 4; n > 0; n--) {
		*p = multiply_accumulate_32x32_rshift32_rounded(*p, static_cast<int32_t>(x), gain);
		p++;
		x += inc;
		if constexpr (kRamp) {
			gain += step;
		}
	}
}

/// Add n samples of a saw at level (1 = 2^29) to out. phase is the last buffer's last.
[[gnu::always_inline]] inline void plainSaw(int32_t* out, int32_t n, uint32_t phase, uint32_t inc, int32_t level,
                                            int32_t amplitude, int32_t amplitudeTo, Reciprocal& r) {
	const int32_t to = gainOf(level, amplitudeTo);
	// A phase with its top bit flipped is 2 x phase - 1 as a signed number
	const uint32_t x = (phase ^ 0x80000000u) + inc;
	if (amplitude == amplitudeTo) [[likely]] {
		addRamps<false>(out, n, x, inc, to * 2, 0);
	}
	else {
		const int32_t from = gainOf(level, amplitude);
		const int32_t step = rampStep(from, to, n) * 2;
		addRamps<true>(out, n, x, inc, from * 2 + step, step);
	}
	// A step reaches two samples each way: is there one from two before the first to one past the last?
	const uint32_t before = phase - inc;
	if (static_cast<uint64_t>(inc) * static_cast<uint32_t>(n + 3) > static_cast<uint64_t>(~before)) {
		smoothSaw(out, n, before, inc, -to, r);
	}
}

} // namespace deluge::dsp::drum_synth::dco

namespace deluge::dsp::drum_synth::bruno106 {

/// renderDco(), if v.plain and the settings are still the last buffer's and it isn't dco::tooLoudForPlain()
[[gnu::always_inline]] inline void renderPlainDco(DcoVoice& v, uint32_t baseIncrement, int32_t* out, int32_t n,
                                                  int32_t amplitude, int32_t amplitudeTo) {
	if (baseIncrement != v.baseFor) {
		v.baseFor = baseIncrement;
		v.inc = dco::incrementOf<2>(baseIncrement, v.pitchMul);
	}
	const uint32_t inc = v.inc, phase = v.subPhase;
	v.subPhase = phase + (inc >> 1) * static_cast<uint32_t>(n);
	dco::plainSaw(out, n, phase << 1, inc, v.saw, amplitude, amplitudeTo, v.reciprocal);
}

} // namespace deluge::dsp::drum_synth::bruno106

namespace deluge::dsp::drum_synth::brash101 {

/// renderVco(), if v.plain and the settings are still the last buffer's and it isn't dco::tooLoudForPlain()
[[gnu::always_inline]] inline void renderPlainVco(VcoVoice& v, uint32_t baseIncrement, int32_t* out, int32_t n,
                                                  int32_t amplitude, int32_t amplitudeTo) {
	if (baseIncrement != v.baseFor) {
		v.baseFor = baseIncrement;
		v.inc = dco::incrementOf<4>(baseIncrement, v.pitchMul);
	}
	const uint32_t inc = v.inc, phase4 = v.phase4;
	v.phase4 = phase4 + (inc >> 2) * static_cast<uint32_t>(n);
	dco::plainSaw(out, n, phase4 << 2, inc, v.saw, amplitude, amplitudeTo, v.reciprocal);
}

} // namespace deluge::dsp::drum_synth::brash101
