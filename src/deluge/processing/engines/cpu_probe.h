/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once
#include "processing/engines/cpu_variant.h"
#include <cstdint>

/// TEST BINS ONLY: what the Cortex-A9 itself counted while voices rendered (its performance monitors), for the bench.
/// On with kProbe, and then the CPU stream goes out as version 3 with these where that has its stages.
namespace deluge::cpu_meter {
constexpr int32_t kProbeSets = 2;
constexpr int32_t kProbeEvents = 6;
/// Cortex-A9 TRM r4p1, table 11-5. Both sets count cycles as well
inline constexpr uint8_t kProbeEvent[kProbeSets][kProbeEvents] = {
    {0x61, 0x60, 0x66, 0x67, 0x81, 0x03}, ///< Stalled on data, on code, nothing issued, nothing to issue, on writes; data lines fetched
    {0x62, 0x80, 0x10, 0x01, 0x74, 0x73}, ///< Stalled on the TLB, on prefetches; branches mispredicted; code lines fetched; NEON, float instructions
};
constexpr int32_t kProbeSteps = 4;
/// Where the oscillator step's cycles go in BRINGS: getting to it, adding made samples, and in making a run its set-up,
/// what goes into the model (bow, pluck, exciter), the model, and the limiter and drive
enum ProbePart : int32_t { kPartWrapper, kPartAdd, kPartSetup, kPartInput, kPartModel, kPartOutput, kProbeParts };
struct Probe {
	uint32_t counted[kProbeSets][1 + kProbeEvents]; ///< Cycles, then the events
	uint32_t samples[kProbeSets];
	/// Cycles up to the oscillators, in them, in the filter, and after it
	uint32_t steps[kProbeSteps];
	uint32_t parts[kProbeParts];
	uint32_t last;
	uint32_t lastPart;
	uint32_t from[1 + kProbeEvents];
	uint32_t renders;
	int32_t set;
	bool ready;

	[[gnu::always_inline]] static uint32_t cycles() {
		uint32_t c = 0;
#if defined(__arm__)
		asm volatile("isb\n mrc p15, 0, %0, c9, c13, 0" : "=r"(c));
#endif
		return c;
	}
	[[gnu::always_inline]] static uint32_t event(uint32_t i) {
		uint32_t c;
		asm volatile("mcr p15, 0, %1, c9, c12, 5\n isb\n mrc p15, 0, %0, c9, c13, 2" : "=&r"(c) : "r"(i));
		return c;
	}
	[[gnu::noinline]] void choose() {
		set = static_cast<int32_t>((renders >> 6) & 1);
		for (uint32_t i = 0; i < kProbeEvents; i++) {
			asm volatile("mcr p15, 0, %0, c9, c12, 5\n isb\n mcr p15, 0, %1, c9, c13, 1" : : "r"(i), "r"(static_cast<uint32_t>(kProbeEvent[set][i])));
		}
		if (!ready) {
			asm volatile("mcr p15, 0, %0, c9, c12, 1" : : "r"(0x8000003Fu)); // These six and the cycles
			uint32_t control;
			asm volatile("mrc p15, 0, %0, c9, c12, 0" : "=r"(control));
			control = (control & ~(1u << 3)) | 1u; // On, every cycle
			asm volatile("mcr p15, 0, %0, c9, c12, 0" : : "r"(control));
			ready = true;
		}
		asm volatile("isb");
	}
	[[gnu::noinline]] void begin() {
		if ((renders & 63) == 0 || !ready) {
			choose();
		}
		renders++;
		for (uint32_t i = 0; i < kProbeEvents; i++) {
			from[1 + i] = event(i);
		}
		from[0] = last = cycles();
	}
	[[gnu::noinline]] void mark(int32_t step) {
		const uint32_t c = cycles();
		if (step == 1) {
			parts[kPartWrapper] += c - lastPart;
		}
		steps[step] += c - last;
		last = lastPart = c;
	}
	/// Inside the oscillator step: what's gone since the last of these was this part's
	[[gnu::noinline]] void markPart(int32_t part) {
		const uint32_t c = cycles();
		parts[part] += c - lastPart;
		lastPart = c;
	}
	[[gnu::noinline]] void end(uint32_t numSamples) {
		const uint32_t c = cycles();
		steps[kProbeSteps - 1] += c - last;
		counted[set][0] += c - from[0];
		for (uint32_t i = 0; i < kProbeEvents; i++) {
			counted[set][1 + i] += event(i) - from[1 + i];
		}
		samples[set] += numSamples;
	}
};
inline Probe probe{};
[[nodiscard]] inline bool probing() {
	return (variant & kProbe) != 0;
}
/// At the end of a step of Voice::render
[[gnu::always_inline]] inline void probeStep(int32_t step) {
	if (probing()) [[unlikely]] {
		probe.mark(step);
	}
}
/// At the end of a part of the oscillator step
[[gnu::always_inline]] inline void probePart(int32_t part) {
	if (probing()) [[unlikely]] {
		probe.markPart(part);
	}
}
} // namespace deluge::cpu_meter
