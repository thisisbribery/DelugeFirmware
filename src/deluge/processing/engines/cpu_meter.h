/*
 * Copyright © 2026 the Deluge community.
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

#pragma once

#include "scheduler_api.h"
#include <cstdint>

/// Running totals of time spent in the audio render, for the CPU load menu. Times are getSystemTicks() counts
/// (33.33 MHz) and are left to wrap: readers only ever look at the difference between two snapshots.
/// Everything here is written by the audio routine and read by the UI, which run on the same thread.
namespace deluge::cpu_meter {

struct Counter {
	uint32_t ticks = 0;
	uint32_t samples = 0;

	void add(uint32_t startTicks, uint32_t endTicks, uint32_t numSamples) {
		ticks += endTicks - startTicks;
		samples += numSamples;
	}
};

/// Whole audio render. samples = output samples.
inline Counter audio;
/// Every synth voice, including its filters and envelopes. samples = voice-samples.
inline Counter voices;
/// The drum synth oscillator alone. samples = voice-samples.
inline Counter drumSynth;

/// Timing every voice reads the timer twice per voice per render, so voices and drumSynth only count while the CPU
/// load menu keeps asking for them: it tops this up, and each render takes one off.
inline int32_t rendersToTimeVoices = 0;

/// TEST BINS ONLY (stripped before release): code paths the bench switches at run time over USB (host 03 40 <bits>),
/// so one bin can time an old and a new path on the same song without reflashing. Echoed in the CPU stream's flags
/// byte (bits 1-6). 0 = the new code everywhere, every option off.
enum VariantBit : uint32_t {
	kVar303CheapHalfband = 1u << 0, ///< 303: cheaper polyphase decimator (changes the sound: ear check)
	kVar303ThreePass = 1u << 1,     ///< 303: three-pass plain loop
	/// BRUNO106 owns bits 2 and 3, four states (B A):
	///   00 new oscillator + new scalar filter loop (the best guess)
	///   01 new oscillator + v1.63 filter loop
	///   10 v1.63 oscillator + new scalar filter loop
	///   11 v1.63 oscillator + v1.63 filter loop (= v1.63 exactly)
	kVarBrunoA = 1u << 2, ///< BRUNO106: v1.63 filter loop (Bruno106Filter::doFilter, mono)
	kVarBrunoB = 1u << 3, ///< BRUNO106: v1.63 oscillator (bruno106::render)
	/// BROOG, four states over two bits:
	///   neither  scalar ladder (batched coefficients, NEON input/output passes) + shared setConfig answer
	///   B        v1.63 ladder + shared setConfig answer
	///   A        round 3 NEON ladder (ec60bb8cf) + shared setConfig answer
	///   A + B    v1.63 everything (as v1.63 exactly)
	kVarBroogA = 1u << 4,
	kVarBroogB = 1u << 5,
	/// Retired after test1 (BROPHET and DX7 MkI won on hardware): never set, so the v1.63 copies are unreachable
	kVarOldBrophet = 0,
	kVarOldDx7 = 0,
};
inline uint32_t variant = 0;
[[gnu::always_inline]] inline bool variantOn(uint32_t bit) {
	return (variant & bit) != 0;
}

/// Whole voice time by kind of sound, for the companion CPU stream: drum_synth engines by their Engine number, then the
/// kinds below. samples = voice-samples (output samples for the 303, which has no voices).
constexpr int32_t kMaxEngines = 40;
enum Kind : int32_t {
	kKindSample = kMaxEngines, ///< Sample oscillators (and audio input)
	kKindSubtractive,          ///< Deluge oscillators: saw, square, wavetable, DX7 and the rest
	kKindFm,
	kKindRingmod,
	kKindTb303,
	kNumKinds,
};
inline Counter kinds[kNumKinds];

/// Whole Sound::render per kind (the row or synth track's own processing around its voices, plus the voices), so the
/// time outside voices = soundKinds - kinds
inline Counter soundKinds[kNumKinds];

/// Parts of the render, for the companion CPU stream. samples = output samples.
enum Section : int32_t {
	kSecTrackSynth, ///< Synth tracks, whole (their Sound, voices, track FX)
	kSecTrackKit,   ///< Kit tracks, whole (rows, kit FX)
	kSecTrackAudio, ///< Audio tracks
	kSecTrackOther, ///< MIDI and CV tracks
	kSecKitRows,    ///< Inside kit tracks: rendering the rows (each row's Sound), so kit FX = kit - rows - param ticks
	kSecKitParamTicks, ///< Inside kit tracks: ticking interpolating row params while playing
	kSecReverb,
	kSecSongFx,  ///< Song LPF / HPF / stutter / master chain
	kSecPreview, ///< Sample browser preview
	kSecMetronome,
	kNumSections,
};
inline Counter sections[kNumSections];

/// Times a block into a counter while voices are being timed (CPU load menu or companion stream), else costs a check
struct Scope {
	Counter& counter;
	uint32_t numSamples;
	uint32_t start;
	bool on;
	Scope(Counter& c, uint32_t n) : counter(c), numSamples(n), on(rendersToTimeVoices > 0) {
		start = on ? getSystemTicks() : 0;
	}
	~Scope() {
		if (on) {
			counter.add(start, getSystemTicks(), numSamples);
		}
	}
	Scope(const Scope&) = delete;
	Scope& operator=(const Scope&) = delete;
};

/// Voices cut by the CPU cull, ever (left to wrap)
inline uint32_t culls = 0;

/// Slowest render (per sample) since the reader last cleared it, from renders of 32 samples or more, and the longest
/// render. Only kept while voices are being timed.
inline uint32_t peakTicks = 0;
inline uint32_t peakSamples = 0;
inline uint32_t maxRenderSamples = 0;
inline void notePeak(uint32_t ticks, uint32_t numSamples) {
	if (numSamples > maxRenderSamples) {
		maxRenderSamples = numSamples;
	}
	if (numSamples >= 32 && uint64_t{ticks} * peakSamples >= uint64_t{peakTicks} * numSamples) {
		peakTicks = ticks;
		peakSamples = numSamples;
	}
}
inline void clearPeak() {
	peakTicks = 0;
	peakSamples = 0;
	maxRenderSamples = 0;
}

[[nodiscard]] inline bool timingVoices() {
	return rendersToTimeVoices > 0;
}
/// Enough renders to last until the menu's next refresh, even at the smallest buffers
constexpr int32_t kRendersPerRefresh = 8192;

constexpr uint32_t kTicksPerSecond = 33330000;
constexpr uint32_t kSampleRate = 44100;

} // namespace deluge::cpu_meter
