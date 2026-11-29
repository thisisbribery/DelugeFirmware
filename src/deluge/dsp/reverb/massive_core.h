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

// VOID: a huge delay-reverb. Sixteen lines up to 1 s: a plain 4-lane scattering stage and three 4-lane matrix
// allpasses, all inside one global feedback loop, moved by one slow quadrature LFO. Ported from one mode of David
// Braun's six-mode delay/reverb model in the Faust libraries (grame-cncm/faustlibraries, reverbs.lib, MIT licence;
// notice below), built from published diagrams. The structure, laws and constants are his; this is a float C++
// rewrite for the Deluge: the send is mono, the output is wet only, and a DAMPING one-pole can sit inside every loop
// (off = the model as written).
//
// The ported model: author David Braun, licence MIT. Permission is hereby granted, free of charge, to any person
// obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software
// without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute,
// sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so,
// subject to the following conditions: The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
// EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE
// AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
// SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//
// Plain C++ with no Deluge headers, so the host harness can build it as is. Memory comes from the caller.

#pragma once

#include <cstddef>
#include <cstdint>

namespace deluge::dsp::reverb::massive {

struct Settings {
	float timeMs = 500.f;      // base delay, 0..Core::kMaxTimeMs
	float feedback = 0.6f;     // 0..1
	float warp = 0.3f;         // 0..1: spreads the line lengths below timeMs
	float density = 0.3f;      // 0..1: scattering angle
	float width = 1.f;         // 0..1: 0 mono, 1 full
	float lowCutHz = 10.f;     // 10..2000
	float highCutHz = 20000.f; // 200..20000
	float modRateHz = 0.5f;    // 0.01..10
	float modDepth = 0.2f;     // 0..1
	float damping = 0.f;       // 0..1: one-pole lowpass inside the loop, 0 = off
};

class Core {
public:
	static constexpr int kLines = 16;
	static constexpr int kStages = 3; ///< Matrix allpass stages after the plain one
	/// Longest base delay: 1 s keeps the sixteen lines' memory under 3 MB
	static constexpr float kMaxTimeMs = 1000.f;
	static constexpr float kSampleRate = 44100.f;
	/// Samples per inner block. Every loop is longer than this (lines never read under kBlock + 1 samples), so a
	/// block's reads only touch audio written in earlier blocks: each line reads its whole block, the network runs
	/// on the block, then each line writes it.
	static constexpr int kBlock = 16;

	/// Bytes of delay memory (all the lines, at the longest time)
	static size_t bytesNeeded();

	/// memory must hold bytesNeeded() bytes, float aligned. It's cleared here.
	void init(float* memory);
	void clear();

	void set(const Settings& s);

	/// Mono send in, stereo wet out (both in the float scale the caller chose). Any n: it gathers whole blocks of
	/// kBlock, so the wet comes out kBlock samples late (nothing next to the model's own 33).
	void process(const float* in, float* outL, float* outR, size_t n);

private:
	struct Line {
		float* buf;
		int32_t size; // samples
		int32_t pos;  // write position of the next block
		float y1;     // Thiran allpass state
		float d;      // read delay at the end of the last block
		float modSin; // modulation = msin * modSin + mcos * modCos
		float modCos;
		float lp; // damping state
	};

	void block(const float* x, float* outL, float* outR);
	struct FastRead {
		float a, a1; // Thiran coefficient at the block's start and end
		int32_t r;   // first read index
	};
	static bool fastRead(const Line& l, float dEnd, FastRead& f);
	void readBlock(Line& l, float dEnd, float* y, int n);
	void readLines(const float* dEnd, float (*y)[kBlock], int n);
	void writeBlock(Line& l, const float* in, int n);
	void finish(const float* wetL, const float* wetR, float* outL, float* outR);
	void setupLines();

	Line lines_[kLines]{};
	float lineMul_[kLines]{}; // base = dsmp * lineMul + lineOff
	float lineOff_[kLines]{};

	Settings settings_{};
	float dsmpTarget_ = 0.f; // base delay in samples
	float dsmp_ = 0.f;       // glides toward the target
	float glideCoef_ = 0.f;  // per block
	float maxGlide_ = 0.f;   // samples per block
	bool primed_ = false;
	float ratio_ = 1.f;
	float apgain_ = 0.f, gg_ = 0.f;
	float cosT_ = 1.f, sinT_ = 0.f;
	float hpPole_ = 0.f, lpPole_ = 0.f, damp_ = 0.f;
	float cw_ = 1.f, sw_ = 0.f;
	float amount_ = 0.f;

	// LFO: 30-bit phase accumulator, its sine and cosine lowpassed at 0.25 Hz as in the model (run per block)
	uint32_t phase_ = 0;
	uint32_t phaseStep_ = 0; // per block
	float lpB0_ = 0.f, lpA1_ = 0.f;
	float sinX1_ = 0.f, sinY1_ = 0.f, cosX1_ = 0.f, cosY1_ = 0.f;

	// Loop state carried between blocks
	float fb_[4]{};                           // the loop's output at the last sample of the previous block
	float xPrev_ = 0.f;                       // the send at the last sample of the previous block (the model's x')
	float apY_[kStages][4]{};                 // each matrix allpass stage: its last y
	float apX_[kStages][4]{};                 // and its last input
	float hpX1_[2]{}, hpY1_[2]{}, lpY1_[2]{}; // the output cuts

	// Gathering whole blocks
	float inBuf_[kBlock]{};
	float outBufL_[kBlock]{};
	float outBufR_[kBlock]{};
	int fill_ = 0;
};

} // namespace deluge::dsp::reverb::massive
