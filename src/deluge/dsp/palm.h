/*
 * Copyright © 2026 thisisbribery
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

#include "dsp/filter/lpladder.h"
#include "dsp/stereo_sample.h"
#include <algorithm>
#include <cstdint>
#include <span>

namespace deluge::dsp {

/// PALM: a synth played like guitar strings under the palm of the picking hand. The param at the top is the patch as it
/// is; turned down, the palm lies heavier on the strings, so each note dies sooner and gets duller, more so as it dies.
///
/// It works as damping on top of the patch's own envelope, not by changing the envelope's settings: a level that starts
/// full at each pick and falls at the rate PALM sets, from wherever the note is. So it reaches any patch, and turning
/// PALM down on a note that's ringing damps it with no click.
///
/// The level is each voice's own (PalmDamper). The dulling comes one of two ways (PalmRoute): a patch with its LPF open
/// gets one filter for the whole track (PalmTone), however many voices there are; one whose LPF is in use anyway has
/// its own cutoff pulled down, and so has one with drive, as the strings are dulled before the amp and not after it.
class PalmDamper {
public:
	/// The param's top, off. The same margin the filters use for a fully open knob
	static constexpr int32_t kOpenParam = 0x7FFFFFD2;
	static constexpr bool isOpen(int32_t param) { return param >= kOpenParam; }

	/// A new pick: the string at full level again
	void pick() {
		octaves_ = 0.f;
		pluck_ = 1.f;
		gain_ = INT32_MAX;
	}
	/// A new voice: a pick with no note before it to move on smoothly from
	void reset() {
		pick();
		dark_ = 0.f;
		ratio_ = INT32_MAX;
		sinceCutoff_ = 0;
		started_ = false;
	}

	/// Whether there's anything to do: PALM is down, or it was, and the note hasn't got over it yet
	[[nodiscard]] bool active(int32_t param) const { return busy() || !isOpen(param); }
	/// It was down, and this note hasn't got over it yet
	[[nodiscard]] bool busy() const { return gain_ != INT32_MAX || ratio_ != INT32_MAX; }

	/// Moves the level on by one render. The string only starts to die once the attack is over (`attackOver`), so a
	/// slow patch still swells in
	void step(int32_t param, int32_t numSamples, bool attackOver);
	/// Then, for a voice that does its own dulling: the cutoff to use for the one it has (its param's final value).
	/// `noteCode` keeps high notes from being dulled away to nothing
	int32_t cutoff(int32_t param, int32_t numSamples, int32_t noteCode, int32_t lpfFrequency);

	/// Whether the note has died at all under the palm
	[[nodiscard]] bool damped() const { return gain_ != INT32_MAX; }
	/// The voice's level under the palm
	[[nodiscard]] int32_t damp(int32_t level) const {
		return static_cast<int32_t>((static_cast<int64_t>(level) * gain_) >> 31);
	}
	/// The least decay rate (an envelope's position increment) that dies as fast as the string does, for envelope 2
	[[nodiscard]] static uint32_t envelopeRate(int32_t param);

	/// 80 dB down: the voice is over
	[[nodiscard]] bool silent() const { return octaves_ < -13.3f; }
	/// 40 dB down: the first to go when voices are culled
	[[nodiscard]] bool quiet() const { return octaves_ < -6.6f; }

	[[nodiscard]] float octaves() const { return octaves_; }
	[[nodiscard]] float pluck() const { return pluck_; }

private:
	float octaves_{0.f};      ///< The string's level, in doublings (6 dB): 0 at the pick, then down
	float pluck_{1.f};        ///< The plectrum's snap at the front of a closed note: 1 at the pick, gone in about 20 ms
	int32_t gain_{INT32_MAX}; ///< The same level, to multiply by
	float dark_{0.f};         ///< How far the cutoff is pulled down, in octaves (0 or less), smoothed
	int32_t ratio_{INT32_MAX}; ///< The same, to multiply by
	int32_t sinceCutoff_{0};   ///< Samples since the cutoff was last worked out
	bool started_{false};
};

/// Where a track's dulling happens. Settled as PALM first bites on a note, and kept until there's silence
enum class PalmRoute : uint8_t { UNDECIDED, VOICES, TRACK };

/// The one filter for a track whose voices leave their LPFs out
class PalmTone {
public:
	/// Before the first process(). `midNote`: something's sounding already, so it fades in
	void start(bool midNote);
	/// The loudest string's level and pluck, and the note on it: the palm's on them all at once
	void process(std::span<int32_t> mono, int32_t param, float octaves, float pluck, int32_t noteCode);
	void process(std::span<StereoSample> stereo, int32_t param, float octaves, float pluck, int32_t noteCode);

private:
	void configure(int32_t param, int32_t numSamples, float octaves, float pluck, int32_t noteCode);

	filter::LpLadderFilter filter_;
	float dark_{0.f};
	bool started_{false};
};

} // namespace deluge::dsp
