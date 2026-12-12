/*
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

// TEST ONLY: removed at release (the whole file). The bench's code-path switch, cpu_meter::kVarOldBruno, which picks
// BRUNO106's v1.63 render and filter loop. processing/engines/cpu_meter.h includes scheduler_api.h, which isn't on the
// dsp library's include path, so there the switch is declared here (the variable itself is cpu_meter.h's).

#pragma once

#include <cstdint>

#if __has_include("scheduler_api.h")
#include "processing/engines/cpu_meter.h"
#else
namespace deluge::cpu_meter {
extern uint32_t variant;
enum VariantBit : uint32_t {
	kVarOldBruno = 1u << 2,
};
[[gnu::always_inline]] inline bool variantOn(uint32_t bit) {
	return (variant & bit) != 0;
}
} // namespace deluge::cpu_meter
#endif
