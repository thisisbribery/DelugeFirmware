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

// Microloops engine (see microloops.h). Ported from Bribery's Seal Eggs firmware, where it runs at 46.875 kHz;
// here at the Deluge's 44.1 kHz, as the stutter's micro-loop modes.
//
// Building blocks:
//   ring   16-bit stereo memory of the recent input (+ feedback), 16.8 s.
//   head   one pass over a ring region at some speed, under a window. A
//          region is a loop of C samples plus a pre-roll of overlap * C
//          before it, so consecutive passes crossfade the loop's end into
//          the audio just before its start (the classic crossfading loop).
//   voice  a loop: spawns a head per cycle, repeats a capture REPEATS times,
//          then captures the newest audio again (optionally from further
//          back: scatter).
//
// Everything reads only the past, so speeds up to 4x never overtake the
// write head; a capture is renewed before the ring can overwrite it.

#include "dsp/microloops/microloops.h"

#include <algorithm>
#include <cmath>

#include "dsp/microloops/micro_support.h"

namespace deluge::dsp::microloops {

int active_heads = 0;
uint32_t captures = 0;
uint32_t passes = 0;

namespace {

const int kVoices = 4;
const int kHeads = 3; // per voice: current pass, the tail of the last, a stolen one
const float kMinFadeSeconds = 0.0025f;
const float kStealSamples = 96.0f;
const float kMaxCycleSeconds = 2.0f;
const float kMaxScatterSeconds = 1.5f;
const float kPhaseWrap = 1536.0f; // pulses; a multiple of every grid period used

struct Head {
	bool active;
	bool reverse;
	bool spawned_next; // the next pass of this voice has started
	bool dying;
	int32_t a;   // region start, ring index
	float span;  // region length (content samples)
	float cycle; // content samples until the next pass starts
	float q;     // progress through the region
	float speed;
	float inv_span;
	float fade; // fade-in/out fraction of the window, each side
	float inv_fade;
	float round; // 0 = smoothstep fades, 1 = squared (rounder)
	float gain;
	float release; // 1, falling to 0 when stolen
	float pan_l, pan_r;
	// Per-step colour (SHUFFLE, DRONE C).
	bool filter;
	bool band;      // band-pass (normalised) instead of low-pass,
	float band_dry; // blended over the unfiltered sample
	float band_wet;
	float power_in, power_band; // band level matched to the sample's
	float band_gain;            // the match, refreshed every 16 samples
	float f_start, f_end;       // low-pass cutoff (normalised) over the pass
	float resonance;
	Svf svf[2];
	int crush_hold; // sample-and-hold length; 1 = off
	int crush_count;
	float crush_step; // quantiser step; 0 = off
	FloatFrame held;
};

struct Voice {
	Head head[kHeads];
	int32_t start; // loop start (the pre-roll sits before it)
	float cycle;   // C of the current capture
	int cycles_left;
	bool captured;
	bool partial;    // captured before enough audio was recorded
	float countdown; // free running: samples until the first pass
	int32_t grid_last;
	float gain; // smoothed
	float target;
	float pan;
	float speed;
	// SHUFFLE layer.
	uint8_t pattern[8];
	int step;
	float step_countdown;
	float step_length; // free running: the step the countdown is measured in
	float ratchet_countdown;
	float ratchet_content;
	int ratchet_slice;
	bool ratchet_reverse;
	float tone; // DRONE C: band-pass centre (normalised)
};

ShortFrame* ring;
int32_t ring_size;
int32_t write_index;
uint32_t recorded; // samples recorded since the memory was cleared or paused
int32_t written;   // samples written since Init/Reset, up to the ring size: older memory reads as silence
bool paused;       // nothing written last sample (hold, or DRONE silence)
float rate;

Voice voices[kVoices];
Voice pad;    // SHUFFLE B: soft sustainer under the steps
int32_t pool; // SHUFFLE: slices are taken back from here
int pool_slices;
int pool_passes;
bool pool_partial;
float pool_base;   // the step length the pool was sliced at
float phase;       // pulses (synced)
float drone_lfo;   // DRONE A/B, 0..1
float input_env;   // DRONE: input level, fast (gates the memory)
float input_level; // DRONE D: input level, slow
bool quiet;        // DRONE: no input, so the memory pauses and the drone fades
float sustain;     // DRONE: drone level
Svf sweep[2];      // DRONE B
Algorithm last_algorithm;
int last_variation;
FloatFrame previous; // the engine's last output: feedback
float feedback_dc[2];
Svf hp[2], lp[2];

// --- Ring ---

inline int32_t Wrap(int32_t i) {
	while (i < 0)
		i += ring_size;
	while (i >= ring_size)
		i -= ring_size;
	return i;
}

inline int32_t Age(int32_t index) { // samples since `index` was written
	return Wrap(write_index - index);
}

inline FloatFrame ReadFrame(int32_t i) {
	FloatFrame f;
	// The memory isn't cleared before use (it's big, and taken fresh on each stutter): what hasn't been written yet
	// reads as silence.
	if (written < ring_size) {
		int32_t age = write_index - i;
		if (age <= 0) {
			age += ring_size;
		}
		if (age > written) {
			f.l = f.r = 0.0f;
			return f;
		}
	}
	const ShortFrame& s = ring[i];
	f.l = float(s.l) * (1.0f / 32768.0f);
	f.r = float(s.r) * (1.0f / 32768.0f);
	return f;
}

// Hermite interpolation at region start a + offset (offset >= 0).
inline FloatFrame Read(int32_t a, float offset) {
	const int32_t integral = int32_t(offset);
	const float t = offset - float(integral);
	int32_t i1 = a + integral;
	if (i1 >= ring_size)
		i1 -= ring_size;
	// Whole-sample positions (speeds 1, 2 and 4 from a whole start) need no interpolation
	if (t == 0.0f) {
		return ReadFrame(i1);
	}
	int32_t i0 = i1 - 1;
	if (i0 < 0)
		i0 += ring_size;
	int32_t i2 = i1 + 1;
	if (i2 >= ring_size)
		i2 -= ring_size;
	int32_t i3 = i2 + 1;
	if (i3 >= ring_size)
		i3 -= ring_size;
	const FloatFrame x0 = ReadFrame(i0), x1 = ReadFrame(i1);
	const FloatFrame x2 = ReadFrame(i2), x3 = ReadFrame(i3);
	FloatFrame y;
	{
		const float c = (x2.l - x0.l) * 0.5f;
		const float v = x1.l - x2.l;
		const float w = c + v;
		const float a3 = w + v + (x3.l - x1.l) * 0.5f;
		const float b = w + a3;
		y.l = (((a3 * t) - b) * t + c) * t + x1.l;
	}
	{
		const float c = (x2.r - x0.r) * 0.5f;
		const float v = x1.r - x2.r;
		const float w = c + v;
		const float a3 = w + v + (x3.r - x1.r) * 0.5f;
		const float b = w + a3;
		y.r = (((a3 * t) - b) * t + c) * t + x1.r;
	}
	return y;
}

// --- Windows ---

inline float Smooth(float x) {
	return x * x * (3.0f - 2.0f * x);
}

inline float Window(const Head& h, float x) {
	float e = 1.0f;
	if (x < h.fade) {
		e = Smooth(x * h.inv_fade);
	}
	else if (x > 1.0f - h.fade) {
		e = Smooth((1.0f - x) * h.inv_fade);
	}
	return e * (1.0f - h.round + h.round * e);
}

// COLOR: top half = hard (fades shrink to the crossfade the overlap needs, at
// least 2.5 ms); noon = bell over the whole pass; bottom half = rounder still.
void Shape(Head* h, float color, float overlap_fraction, float output_samples) {
	const float minimum =
	    std::max(overlap_fraction, std::min(kMinFadeSeconds * rate / std::max(output_samples, 1.0f), 0.5f));
	if (color >= 0.5f) {
		const float hard = (color - 0.5f) * 2.0f;
		h->fade = 0.5f + (minimum - 0.5f) * hard;
		h->round = 0.0f;
	}
	else {
		h->fade = 0.5f;
		h->round = (0.5f - color) * 2.0f;
	}
	h->fade = std::max(std::min(h->fade, 0.5f), minimum);
	h->inv_fade = 1.0f / h->fade;
	// Level: keep the power of overlapping passes near a steady loop's.
	float sum = 0.0f;
	for (int i = 0; i < 32; ++i) {
		const float w = Window(*h, (float(i) + 0.5f) * (1.0f / 32.0f));
		sum += w * w;
	}
	const float passes = h->span / std::max(h->cycle, 1.0f); // passes sounding at once
	const float power = std::max(sum * (1.0f / 32.0f) * passes, 0.3f);
	h->gain *= std::min(1.0f / sqrtf(power), 1.8f);
}

// --- Voices and heads ---

inline void Pan(Head* h, float pan) {
	h->pan_l = pan > 0.0f ? 1.0f - pan : 1.0f;
	h->pan_r = pan < 0.0f ? 1.0f + pan : 1.0f;
}

// A free slot for a new pass. If that leaves all three sounding, the oldest
// of the others is faded out quickly (2 ms) so a slot is ready next time.
// With every slot busy, the slot that is already fading (or else the
// oldest) is taken over.
Head* FreeHead(Voice* v) {
	Head* slot = NULL;
	Head* oldest = NULL;
	int busy = 0;
	for (int i = 0; i < kHeads; ++i) {
		Head* h = &v->head[i];
		if (!h->active) {
			if (!slot)
				slot = h;
			continue;
		}
		++busy;
		if (!oldest || (h->dying && !oldest->dying)
		    || (h->dying == oldest->dying && h->q * h->inv_span > oldest->q * oldest->inv_span)) {
			oldest = h;
		}
	}
	if (!slot) {
		return oldest;
	}
	if (busy == kHeads - 1 && oldest) {
		oldest->dying = true;
	}
	return slot;
}

struct StepColour {
	bool filter;
	float f_start, f_end, resonance;
	int crush_hold;
	float crush_step;
	bool band;
	float band_dry, band_wet;
};

const StepColour kPlain = {false, 0.0f, 0.0f, 0.7f, 1, 0.0f, false, 0.0f, 0.0f};

// Starts a pass over [loop_start - overlap * content, loop_start + content].
void Spawn(Voice* v, const Controls& c, int32_t loop_start, float content, float speed, bool reverse, float gain,
           const StepColour& colour) {
	Head* h = FreeHead(v);
	++passes;
	const float overlap = c.overlap;
	const float pre = overlap * content;
	h->active = true;
	h->dying = false;
	h->release = 1.0f;
	h->spawned_next = false;
	h->reverse = reverse;
	h->a = Wrap(loop_start - int32_t(pre));
	h->cycle = std::max(content, 2.0f);
	h->span = std::max(content + float(int32_t(pre)), 4.0f);
	h->inv_span = 1.0f / h->span;
	h->q = 0.0f;
	h->speed = speed;
	h->gain = gain;
	Shape(h, c.color, pre / h->span, h->span / std::max(speed, 0.25f));
	Pan(h, v->pan * c.spread);
	h->filter = colour.filter;
	h->band = colour.band;
	h->band_dry = colour.band_dry;
	h->band_wet = colour.band_wet;
	h->power_in = h->power_band = 0.0f;
	h->band_gain = 0.0f;
	h->f_start = colour.f_start;
	h->f_end = colour.f_end;
	h->resonance = colour.resonance;
	if (h->filter) {
		h->svf[0].Init();
		h->svf[1].Init();
		h->svf[0].set_f_q<FREQUENCY_FAST>(h->f_start, h->resonance);
		h->svf[1].set(h->svf[0]);
	}
	h->crush_hold = colour.crush_hold;
	h->crush_count = 0;
	h->crush_step = colour.crush_step;
	h->held.l = h->held.r = 0.0f;
}

inline float CycleLength(const Controls& c, float multiplier) {
	float cycle;
	if (c.synced) {
		static const float kDivisions[10] = {0.0625f, 0.125f, 0.1875f, 0.25f, 0.375f, 0.5f, 0.75f, 1.0f, 1.5f, 2.0f};
		int i = int(c.time * 10.0f);
		MICRO_CONSTRAIN(i, 0, 9);
		cycle = kDivisions[i] * c.pulse * (c.triplet ? 0.6666667f : 1.0f);
	}
	else {
		// 25 ms .. 2 s, exponential (12 * log2(80) semitones).
		cycle = 0.025f * rate * SemitonesToRatio(c.time * 75.86314f);
	}
	return std::min(cycle * multiplier, kMaxCycleSeconds * rate);
}

inline int RepeatCount(const Controls& c) {
	static const int kRepeats[10] = {1, 2, 3, 4, 6, 8, 12, 16, 32, 64};
	int i = int(c.repeats * 10.0f);
	MICRO_CONSTRAIN(i, 0, 9);
	return kRepeats[i];
}

inline float ScatterDelay(const Controls& c, float cycle) {
	if (c.scatter <= 0.0f) {
		return 0.0f;
	}
	const float reach = std::min(4.0f * cycle, kMaxScatterSeconds * rate);
	return c.scatter * reach * Random::GetFloat();
}

// A capture can be repeated while it would still be intact at the end of the
// next pass (and that pass's tail), read at half speed at worst.
inline bool CaptureFresh(const Voice& v, const Controls& c, float min_speed) {
	const float span = v.cycle * (1.0f + c.overlap);
	const float needed = 2.0f * span / min_speed + 0.25f * rate;
	return float(Age(Wrap(v.start - int32_t(c.overlap * v.cycle)))) + needed < float(ring_size);
}

// Before the next pass of a looping voice: keep its capture, or capture the
// newest audio (from further back with scatter). True for a fresh capture.
bool Capture(Voice* v, const Controls& c, float cycle, float min_speed) {
	if (!v->captured || v->partial || --v->cycles_left <= 0 || !CaptureFresh(*v, c, min_speed)) {
		const float delay = ScatterDelay(c, cycle);
		v->cycle = cycle;
		v->start = Wrap(write_index - int32_t(delay) - int32_t(cycle));
		// Just after entering (or a clear), the memory is still mostly empty:
		// such a capture is renewed on the next pass instead of repeated.
		v->partial = float(recorded) < delay + cycle * (1.0f + c.overlap);
		int repeats = RepeatCount(c);
		if (c.scatter > 0.0f && repeats > 1) {
			repeats += int(float(repeats) * 0.5f * c.scatter * (Random::GetFloat() - 0.5f));
		}
		v->cycles_left = std::max(repeats, 1);
		v->captured = true;
		++captures;
		return true;
	}
	return false;
}

void NextPass(Voice* v, const Controls& c, float cycle, float speed, float min_speed) {
	Capture(v, c, cycle, min_speed);
	Spawn(v, c, v->start, v->cycle, speed, c.reverse, 1.0f, kPlain);
}

// Advances every head of a voice by one sample and returns its output.
inline FloatFrame RenderVoice(Voice* v, bool* cycle_done) {
	FloatFrame out = {0.0f, 0.0f};
	for (int k = 0; k < kHeads; ++k) {
		Head* h = &v->head[k];
		if (!h->active) {
			continue;
		}
		const float x = h->q * h->inv_span;
		float w = Window(*h, x) * h->gain;
		if (h->dying) {
			h->release -= 1.0f / kStealSamples;
			if (h->release <= 0.0f) {
				h->active = false;
				continue;
			}
			w *= h->release;
		}
		FloatFrame s = Read(h->a, h->reverse ? h->span - h->q : h->q);
		if (h->crush_hold > 1 || h->crush_step > 0.0f) {
			if (h->crush_count-- <= 0) {
				h->crush_count = h->crush_hold - 1;
				if (h->crush_step > 0.0f) {
					s.l = h->crush_step * floorf(s.l / h->crush_step + 0.5f);
					s.r = h->crush_step * floorf(s.r / h->crush_step + 0.5f);
				}
				h->held = s;
			}
			s = h->held;
		}
		if (h->filter) {
			if ((int32_t(h->q) & 15) == 0) {
				const float f = h->f_start + (h->f_end - h->f_start) * x;
				h->svf[0].set_f_q<FREQUENCY_FAST>(f, h->resonance);
				h->svf[1].set(h->svf[0]);
			}
			if (h->band) {
				const float bl = h->svf[0].Process<FILTER_MODE_BAND_PASS_NORMALIZED>(s.l);
				const float br = h->svf[1].Process<FILTER_MODE_BAND_PASS_NORMALIZED>(s.r);
				h->power_in += (s.l * s.l + s.r * s.r - h->power_in) * 0.001f;
				h->power_band += (bl * bl + br * br - h->power_band) * 0.001f;
				// The level match moves slowly (0.001 per sample): its square root only every 16 samples
				if ((int32_t(h->q) & 15) == 0 || h->band_gain <= 0.0f) {
					h->band_gain =
					    h->band_wet * std::min(sqrtf((h->power_in + 1e-9f) / (h->power_band + 1e-9f)), 12.0f);
				}
				const float g = h->band_gain;
				s.l = s.l * h->band_dry + bl * g;
				s.r = s.r * h->band_dry + br * g;
			}
			else {
				s.l = h->svf[0].Process<FILTER_MODE_LOW_PASS>(s.l);
				s.r = h->svf[1].Process<FILTER_MODE_LOW_PASS>(s.r);
			}
		}
		out.l += s.l * w * h->pan_l;
		out.r += s.r * w * h->pan_r;
		h->q += h->speed;
		if (!h->spawned_next && !h->dying && h->q >= h->cycle) {
			h->spawned_next = true;
			*cycle_done = true;
		}
		if (h->q >= h->span) {
			h->active = false;
		}
	}
	return out;
}

// No pass sounding (or only fading ones): a looping voice must start again
// rather than wait for a cycle end that will never come.
inline bool Idle(const Voice& v) {
	for (int k = 0; k < kHeads; ++k) {
		if (v.head[k].active && !v.head[k].dying) {
			return false;
		}
	}
	return true;
}

void SetSpeed(Voice* v, float speed) {
	v->speed = speed;
	for (int k = 0; k < kHeads; ++k) {
		v->head[k].speed = speed;
	}
}

void ReleaseAll(Voice* v) {
	for (int k = 0; k < kHeads; ++k) {
		if (v->head[k].active) {
			v->head[k].dying = true;
		}
	}
	v->captured = false;
	v->countdown = 0.0f;
}

void ResetVoice(Voice* v, int index) {
	for (int k = 0; k < kHeads; ++k) {
		v->head[k].active = false;
	}
	v->captured = false;
	v->partial = false;
	v->cycles_left = 0;
	v->countdown = 0.0f;
	v->grid_last = -1;
	v->gain = 0.0f;
	v->target = 0.0f;
	v->step = 0;
	v->step_countdown = 0.0f;
	v->step_length = 0.0f;
	v->ratchet_countdown = -1.0f;
	static const float kPans[kVoices] = {-0.25f, 0.6f, -0.6f, 0.25f};
	v->pan = kPans[index];
	v->speed = 1.0f;
	v->tone = 900.0f / rate;
}

// Grid: true when the clock phase enters a new period (synced only).
inline bool GridCrossed(Voice* v, float period_pulses, float offset) {
	float p = phase - offset;
	if (p < 0.0f)
		p += kPhaseWrap;
	const int32_t index = int32_t(p / period_pulses);
	if (index != v->grid_last) {
		const bool first = v->grid_last < 0;
		v->grid_last = index;
		return !first;
	}
	return false;
}

// --- OCTAVES: up to four loops, octave speed sets, different lengths ---

const float kOctaveSpeeds[4][kVoices] = {
    {1.0f, 2.0f, 1.0f, 2.0f}, // A  normal + double
    {1.0f, 0.5f, 1.0f, 0.5f}, // B  normal + half
    {2.0f, 2.0f, 2.0f, 2.0f}, // C  all double
    {0.5f, 1.0f, 2.0f, 4.0f}, // D  half .. quad
};
const float kOctaveLengths[kVoices] = {1.0f, 2.0f, 0.5f, 1.5f};

void Octaves(const Controls& c, int voice_count) {
	for (int k = 0; k < kVoices; ++k) {
		Voice* v = &voices[k];
		float target = k == 0 ? 1.0f : c.activity * 3.0f - float(k - 1);
		MICRO_CONSTRAIN(target, 0.0f, 1.0f);
		if (k >= voice_count) {
			target = 0.0f;
		}
		v->target = target;
	}
}

// Several loops add in power: scale by 1 / sqrt(sum of gains squared).
inline FloatFrame Normalised(FloatFrame x, float power) {
	const float g = power > 1.0f ? 1.0f / sqrtf(power) : 1.0f;
	x.l *= g;
	x.r *= g;
	return x;
}

FloatFrame OctavesSample(const Controls& c) {
	FloatFrame out = {0.0f, 0.0f};
	float power = 0.0f;
	for (int k = 0; k < kVoices; ++k) {
		Voice* v = &voices[k];
		const float speed = kOctaveSpeeds[c.variation][k];
		const float cycle = CycleLength(c, kOctaveLengths[k]);
		bool cycle_done = false;
		const FloatFrame s = RenderVoice(v, &cycle_done);
		bool spawn = false;
		if (v->target > 0.0f || v->gain > 0.001f) {
			if (c.synced) {
				spawn = GridCrossed(v, cycle / (speed * c.pulse), 0.0f);
			}
			else if (!v->captured) {
				v->countdown -= 1.0f;
				spawn = v->countdown <= 0.0f;
			}
			else {
				spawn = cycle_done || Idle(*v);
			}
		}
		if (spawn && v->target > 0.0f) {
			NextPass(v, c, cycle, speed, 0.5f);
		}
		if (v->target <= 0.0f && v->gain < 0.001f && v->captured) {
			ReleaseAll(v);
			v->countdown = float(k) * 0.25f * cycle;
		}
		MICRO_ONE_POLE(v->gain, v->target, 0.002f);
		out.l += s.l * v->gain;
		out.r += s.r * v->gain;
		power += v->gain * v->gain;
	}
	return Normalised(out, power);
}

// --- SHUFFLE: slices of the recent past in a shuffled step pattern ---

void NewPattern(Voice* v) {
	uint8_t order[8];
	for (int i = 0; i < pool_slices; ++i) {
		order[i] = uint8_t(i);
	}
	for (int i = pool_slices - 1; i > 0; --i) {
		const int j = int(Random::GetFloat() * float(i + 1)) % (i + 1);
		std::swap(order[i], order[j]);
	}
	for (int i = 0; i < 8; ++i) {
		v->pattern[i] =
		    i < pool_slices ? order[i] : uint8_t(int(Random::GetFloat() * float(pool_slices)) % pool_slices);
	}
}

void NewPool(const Controls& c, float slice) {
	pool = write_index;
	pool_base = slice;
	pool_slices = int(5.5f * rate / std::max(slice, 1.0f));
	MICRO_CONSTRAIN(pool_slices, 2, 8);
	// Only slices that have been recorded; until there are enough, the pool is
	// renewed every step (so the first steps replay what was just played).
	const int recorded_slices = int(float(recorded) / std::max(slice * (1.0f + c.overlap), 1.0f));
	pool_partial = recorded_slices < pool_slices;
	pool_slices = std::max(std::min(pool_slices, recorded_slices), 1);
	pool_passes = RepeatCount(c);
	for (int k = 0; k < 3; ++k) {
		NewPattern(&voices[k]);
	}
	++captures;
}

inline bool PoolFresh(const Controls& c, float slice) {
	const float oldest = float(pool_slices) * slice + c.overlap * slice;
	const float needed = 2.0f * slice * (1.0f + c.overlap) / 0.5f + 0.25f * rate;
	return float(Age(pool)) + oldest + needed < float(ring_size);
}

// Per variation: layers sounding (by activity), step length and speed per
// layer, and what each step adds (filter, crush).
struct LayerPlan {
	float target;
	float step;   // in base steps
	float offset; // grid offset, in base steps
	float speed;
};

void ShufflePlan(const Controls& c, LayerPlan plan[3]) {
	const float a = c.activity;
	for (int k = 0; k < 3; ++k) {
		plan[k].target = k == 0 ? 1.0f : 0.0f;
		plan[k].step = 1.0f;
		plan[k].offset = 0.0f;
		plan[k].speed = 1.0f;
	}
	if (c.variation == 2) { // C: overlapping layers with sweeps
		plan[1].target = std::min(a * 2.0f, 1.0f);
		plan[2].target = std::max(std::min(a * 2.0f - 1.0f, 1.0f), 0.0f);
		plan[1].offset = 1.0f / 3.0f;
		plan[2].offset = 2.0f / 3.0f;
	}
	else if (c.variation == 3) { // D: interlocking layers, crushed
		plan[1].target = std::min(a * 2.0f, 1.0f);
		plan[1].step = 0.5f;
		plan[2].target = a > 0.75f ? (a - 0.75f) * 4.0f : 0.0f;
		plan[2].step = 2.0f;
		plan[2].speed = 0.5f; // sub-octave
	}
}

StepColour ShuffleColour(const Controls& c, int layer) {
	StepColour s = kPlain;
	const float a = c.activity;
	if (c.variation == 0 && a > 0.01f) {                  // A: a random filter per step
		const float down = Random::GetFloat() * a * 6.0f; // octaves below 18 kHz
		s.filter = true;
		s.f_start = s.f_end = std::min(18000.0f * SemitonesToRatio(-12.0f * down) / rate, 0.45f);
		s.resonance = 0.7f + 1.3f * a * Random::GetFloat();
	}
	else if (c.variation == 2) { // C: a sweep per step
		const float depth = (0.4f + 0.6f * a) * 5.0f;
		const float hi = std::min(16000.0f / rate, 0.45f);
		const float lo = std::min(16000.0f * SemitonesToRatio(-12.0f * depth) / rate, 0.45f);
		const bool down = Random::GetFloat() < 0.7f;
		s.filter = true;
		s.f_start = down ? hi : lo;
		s.f_end = down ? lo : hi;
		s.resonance = 1.2f + 1.5f * a;
	}
	else if (c.variation == 3 && a > 0.01f) { // D: bit-crush
		s.crush_hold = 1 + int(a * (layer == 2 ? 7.0f : 4.0f));
		s.crush_step = 1.0f / (2.0f * SemitonesToRatio(12.0f * (11.0f - 7.0f * a))); // 11 .. 4 bits
	}
	return s;
}

void ShuffleStep(Voice* v, const Controls& c, const LayerPlan& plan, int layer, float base) {
	const float step_samples = base * plan.step;
	const int slot = v->step & 7;
	if (layer == 0 && slot == 0 && v->step > 0) {
		// WIDTH turned down takes effect now, not after the old repeats run out.
		pool_passes = std::min(pool_passes, RepeatCount(c));
		if (--pool_passes <= 0 || !PoolFresh(c, base)) {
			NewPool(c, base);
		}
	}
	else if (layer == 0 && (pool_partial || base > 1.25f * pool_base || base < 0.8f * pool_base)) {
		// TIME moved: slice fresh audio at the new step length (the old slices
		// could reach back past what was recorded, or far into the past).
		NewPool(c, base);
	}
	++v->step;
	const int slice = v->pattern[slot] % pool_slices;
	// Chaos (NOISE): rests, ratchets and reversed steps.
	const float m = c.scatter;
	if (m > 0.0f && Random::GetFloat() < 0.3f * m && slot != 0) {
		return; // rest
	}
	float speed = plan.speed;
	if (c.variation == 1 && Random::GetFloat() < 0.7f * c.activity) {
		speed *= 0.5f; // B: half-speed steps
	}
	bool reverse = c.reverse;
	if (m > 0.0f && Random::GetFloat() < 0.25f * m) {
		reverse = !reverse;
	}
	float content = step_samples * speed;
	const bool ratchet = m > 0.0f && Random::GetFloat() < 0.35f * m;
	if (ratchet) {
		content *= 0.5f;
		v->ratchet_countdown = 0.5f * step_samples;
		v->ratchet_content = content;
		v->ratchet_slice = slice;
		v->ratchet_reverse = reverse;
	}
	v->speed = speed; // for a ratchet's second half
	const int32_t start = Wrap(pool - int32_t(float(slice + 1) * base));
	Spawn(v, c, start, content, speed, reverse, 1.0f, ShuffleColour(c, layer));
}

FloatFrame ShuffleSample(const Controls& c, const LayerPlan plan[3], int voice_count) {
	FloatFrame out = {0.0f, 0.0f};
	float power = 0.0f;
	const float base = CycleLength(c, 1.0f);
	if (pool_slices == 0) {
		NewPool(c, base);
	}
	for (int k = 0; k < 3; ++k) {
		Voice* v = &voices[k];
		v->target = k < voice_count ? plan[k].target : 0.0f;
		bool unused = false;
		const FloatFrame s = RenderVoice(v, &unused);
		if (v->target <= 0.0f && v->gain < 0.001f) {
			v->captured = false; // layer off
		}
		if (v->target > 0.0f) {
			bool step = false;
			const float step_samples = base * plan[k].step;
			if (!v->captured) {
				// A layer joining runs offset from the first layer's steps.
				v->captured = true;
				v->step_countdown =
				    k == 0 ? 0.0f : fmodf(voices[0].step_countdown + plan[k].offset * base, step_samples);
				v->step_length = step_samples;
			}
			if (c.synced) {
				step = GridCrossed(v, step_samples / c.pulse, plan[k].offset * base / c.pulse);
			}
			else {
				// TIME moved. Shorter: the step under way shrinks with it, so a long
				// step never holds up a short one. Longer: it ends as it was (stretching
				// it would leave a gap after its short slice). The other layers lock
				// back onto the first at their offsets.
				if (step_samples != v->step_length) {
					if (k > 0) {
						v->step_countdown = fmodf(voices[0].step_countdown + plan[k].offset * base, step_samples);
					}
					else if (v->step_length > 0.0f && step_samples < v->step_length) {
						v->step_countdown *= step_samples / v->step_length;
					}
					v->step_length = step_samples;
				}
				v->step_countdown -= 1.0f;
				if (v->step_countdown <= 0.0f) {
					step = true;
					v->step_countdown += step_samples;
					if (v->step_countdown < 1.0f) {
						v->step_countdown = step_samples;
					}
				}
			}
			if (step) {
				ShuffleStep(v, c, plan[k], k, base);
			}
			else if (v->ratchet_countdown >= 0.0f) {
				v->ratchet_countdown -= 1.0f;
				if (v->ratchet_countdown < 0.0f) {
					const int32_t start = Wrap(pool - int32_t(float(v->ratchet_slice + 1) * base));
					Spawn(v, c, start, v->ratchet_content, v->speed, v->ratchet_reverse, 1.0f, ShuffleColour(c, k));
				}
			}
		}
		MICRO_ONE_POLE(v->gain, v->target, 0.002f);
		out.l += s.l * v->gain;
		out.r += s.r * v->gain;
		power += v->gain * v->gain;
	}
	out = Normalised(out, power);
	// B, Activity at the top: a soft sustainer under the sequence.
	pad.target = c.variation == 1 && c.activity > 0.9f ? (c.activity - 0.9f) * 10.0f : 0.0f;
	if (pad.target > 0.0f || pad.gain > 0.001f) {
		bool cycle_done = false;
		const FloatFrame s = RenderVoice(&pad, &cycle_done);
		if (pad.target > 0.0f && (cycle_done || !pad.captured || Idle(pad))) {
			Controls soft = c;
			soft.overlap = 1.0f;
			soft.color = 0.0f;
			soft.reverse = false;
			const float cycle = std::min(base * 2.0f, kMaxCycleSeconds * rate);
			pad.cycle = cycle;
			pad.start = Wrap(write_index - int32_t(cycle));
			pad.captured = true;
			StepColour colour = kPlain;
			colour.filter = true;
			colour.f_start = colour.f_end = 1500.0f / rate;
			colour.resonance = 0.6f;
			Spawn(&pad, soft, pad.start, cycle, 0.5f, false, 1.0f, colour);
		}
		MICRO_ONE_POLE(pad.gain, pad.target, 0.001f);
		out.l += 0.4f * s.l * pad.gain;
		out.r += 0.4f * s.r * pad.gain;
	}
	return out;
}

// --- DRONE: drones from a looping sample ---
//
// Two loops (1x and 1.5x TIME) each repeat one short sample until it
// sustains. While the input is silent the memory pauses (there is nothing new
// to capture), the loops keep their sample and the drone fades over a time
// set by WIDTH (never at the top). Playing again takes over within a cycle.
// New samples are taken near the input's recent peak, never from a gap.
// Activity sets how far the variation's modifier goes:
//   A  loop length breathes (shrinks to a quarter and back)
//   B  sub-octave drone under a resonant low-pass sweep
//   C  each sample through a resonant band-pass, a new band per capture
//   D  loop length follows the input: playing harder shrinks it

const float kDroneLengths[2] = {1.0f, 1.5f};

FloatFrame DroneSample(const Controls& c, int voice_count, float squeeze) {
	FloatFrame out = {0.0f, 0.0f};
	float power = 0.0f;
	for (int k = 0; k < 2; ++k) {
		Voice* v = &voices[k];
		v->target = k >= voice_count ? 0.0f : (k == 0 ? 1.0f : (c.variation == 1 ? 0.5f : 0.7f));
		const float speed = c.variation == 1 && k == 0 ? 0.5f : 1.0f;
		const float cycle = CycleLength(c, kDroneLengths[k]);
		bool cycle_done = false;
		const FloatFrame s = RenderVoice(v, &cycle_done);
		if (v->target > 0.0f && (cycle_done || !v->captured || Idle(*v))) {
			// Keep the sample through silence, and through a gap between hits:
			// a fresh one is taken only near the recent peak.
			if ((quiet || input_env < 0.3f * input_level) && v->captured && !v->partial) {
				v->cycles_left = std::max(v->cycles_left, 2);
			}
			if (Capture(v, c, cycle, 0.5f)) {
				v->tone = 300.0f * SemitonesToRatio(36.0f * Random::GetFloat()) / rate; // 300 Hz .. 2.4 kHz
			}
			StepColour colour = kPlain;
			if (c.variation == 2 && c.activity > 0.01f) {
				colour.filter = colour.band = true;
				colour.f_start = colour.f_end = std::min(v->tone, 0.45f);
				colour.resonance = 2.0f + 10.0f * c.activity;
				// Blend with the band at the sample's level, the pair kept at unit power.
				const float dry = 1.0f - 0.85f * c.activity;
				const float norm = 1.0f / sqrtf(dry * dry + c.activity * c.activity);
				colour.band_dry = dry * norm;
				colour.band_wet = c.activity * norm;
			}
			Spawn(v, c, v->start, std::max(v->cycle * squeeze, 64.0f), speed, c.reverse, 1.0f, colour);
		}
		if (v->target <= 0.0f && v->gain < 0.001f && v->captured) {
			ReleaseAll(v);
		}
		MICRO_ONE_POLE(v->gain, v->target, 0.002f);
		out.l += s.l * v->gain;
		out.r += s.r * v->gain;
		power += v->gain * v->gain;
	}
	return Normalised(out, power);
}

} // namespace

void Init(ShortFrame* buffer, size_t frames, float sample_rate) {
	ring = buffer;
	ring_size = int32_t(frames);
	rate = sample_rate;
	Reset();
}

void Reset() {
	write_index = 0;
	recorded = 0;
	written = 0;
	paused = false;
	for (int k = 0; k < kVoices; ++k) {
		ResetVoice(&voices[k], k);
		voices[k].countdown = float(k) * 0.05f * rate;
	}
	ResetVoice(&pad, 0);
	pad.pan = 0.0f;
	pool = 0;
	pool_slices = 0;
	pool_passes = 0;
	pool_partial = false;
	pool_base = 0.0f;
	phase = 0.0f;
	drone_lfo = 0.0f;
	input_env = input_level = 0.0f;
	quiet = true;
	sustain = 0.0f;
	last_algorithm = ALGORITHM_OCTAVES;
	last_variation = 0;
	previous.l = previous.r = 0.0f;
	feedback_dc[0] = feedback_dc[1] = 0.0f;
	for (int i = 0; i < 2; ++i) {
		hp[i].Init();
		lp[i].Init();
		sweep[i].Init();
	}
	active_heads = 0;
}

void Process(const Controls& c_in, const FloatFrame* in, FloatFrame* out, size_t n) {
	Controls c = c_in;
	MICRO_CONSTRAIN(c.variation, 0, 3);
	MICRO_CONSTRAIN(c.overlap, 0.0f, 1.0f);
	MICRO_CONSTRAIN(c.scatter, 0.0f, 1.0f);
	MICRO_CONSTRAIN(c.activity, 0.0f, 1.0f);
	MICRO_CONSTRAIN(c.color, 0.0f, 1.0f);
	const int voice_count = std::max(std::min(c.voice_cap, kVoices), 1);
	if (c.algorithm != last_algorithm) {
		// Hand over gently: the old passes fade out, the new algorithm starts
		// from fresh captures.
		for (int k = 0; k < kVoices; ++k) {
			ReleaseAll(&voices[k]);
			voices[k].grid_last = -1;
			voices[k].step = 0;
			voices[k].step_countdown = 0.0f;
			voices[k].step_length = 0.0f;
			voices[k].ratchet_countdown = -1.0f;
			voices[k].gain = 0.0f;
			voices[k].countdown = float(k) * 0.25f * CycleLength(c, kOctaveLengths[k]);
		}
		ReleaseAll(&pad);
		pool_slices = 0;
		last_algorithm = c.algorithm;
	}
	last_variation = c.variation;

	// Feedback gain: FB squared, just above unity at the top (soft limited).
	const float feedback = 1.1f * c.feedback * c.feedback;
	const float hp_f = c.hp_hz / rate;
	const float lp_f = c.lp_hz / rate;
	const bool use_hp = hp_f > 0.0004f;
	const bool use_lp = lp_f < 0.42f;
	for (int i = 0; i < 2; ++i) {
		hp[i].set_f_q<FREQUENCY_EXACT>(std::min(hp_f, 0.45f), 0.6f);
		lp[i].set_f_q<FREQUENCY_EXACT>(std::min(lp_f, 0.45f), 0.6f);
	}
	const float phase_increment = c.synced && c.pulse > 0.0f ? 1.0f / c.pulse : 0.0f;
	if (c.synced && c.edge) {
		// Pull the grid halfway onto the clock edge (as Seal Eggs does).
		phase += 0.5f * (floorf(phase + 0.5f) - phase);
	}
	LayerPlan plan[3];
	const bool drone = c.algorithm == ALGORITHM_DRONE;
	float squeeze = 1.0f;
	// DRONE WIDTH: the drone fades over 0.4 .. 21 s once the input stops;
	// at the top it never does.
	const float fade = c.repeats > 0.95f ? 0.0f : 1.0f / (0.4f * rate * SemitonesToRatio(72.0f * c.repeats));
	if (drone) {
		// A/B modifier: a slow breath (A 10 s, B 16 s; synced 16 / 32 pulses).
		const float period = c.variation == 1 ? 16.0f : 10.0f;
		if (c.synced) {
			const float p = phase / (c.variation == 1 ? 32.0f : 16.0f);
			drone_lfo = p - floorf(p);
		}
		else {
			drone_lfo += float(n) / (period * rate);
			if (drone_lfo >= 1.0f)
				drone_lfo -= 1.0f;
		}
		const float triangle = drone_lfo < 0.5f ? 2.0f * drone_lfo : 2.0f - 2.0f * drone_lfo;
		const float breath = Smooth(triangle); // close to a raised cosine
		if (c.variation == 0) {
			squeeze = SemitonesToRatio(-24.0f * c.activity * breath);
		}
		else if (c.variation == 3) {
			squeeze = SemitonesToRatio(-24.0f * c.activity * std::min(input_level * 4.0f, 1.0f));
		}
		else if (c.variation == 1) {
			// Low-pass from 8 kHz down to 125 Hz at full Activity.
			const float f = 8000.0f * SemitonesToRatio(-72.0f * c.activity * breath) / rate;
			sweep[0].set_f_q<FREQUENCY_FAST>(std::min(f, 0.45f), 1.2f + 1.8f * c.activity);
			sweep[1].set(sweep[0]);
		}
	}
	if (c.algorithm == ALGORITHM_OCTAVES) {
		Octaves(c, voice_count);
	}
	else if (c.algorithm == ALGORITHM_SHUFFLE) {
		ShufflePlan(c, plan);
	}

	for (size_t i = 0; i < n; ++i) {
		if (phase_increment > 0.0f) {
			phase += phase_increment;
			if (phase >= kPhaseWrap) {
				phase -= kPhaseWrap;
				for (int k = 0; k < kVoices; ++k) {
					voices[k].grid_last = -1; // re-arm; the first crossing after is skipped
				}
			}
		}
		// DRONE: follow the input level; silence pauses the memory.
		if (drone) {
			const float e = std::max(fabsf(in[i].l), fabsf(in[i].r));
			input_env += (e - input_env) * (e > input_env ? 0.01f : 0.0005f);
			input_level += (e - input_level) * (e > input_level ? 0.002f : 0.00007f);
			if (quiet && input_env > 0.003f) {
				quiet = false;
			}
			else if (!quiet && input_env < 0.0015f) {
				quiet = true;
			}
			if (!quiet) {
				MICRO_ONE_POLE(sustain, 1.0f, 0.0005f);
			}
			else {
				sustain -= sustain * fade;
			}
		}
		// Per-algorithm make-up, so all three sit near the dry level (measured
		// with a plucked phrase: steps leave gaps).
		FloatFrame s;
		if (c.algorithm == ALGORITHM_OCTAVES) {
			s = OctavesSample(c);
		}
		else if (c.algorithm == ALGORITHM_SHUFFLE) {
			s = ShuffleSample(c, plan, voice_count);
			s.l *= 1.4f;
			s.r *= 1.4f;
		}
		else {
			s = DroneSample(c, voice_count, squeeze);
			if (c.variation == 1) {
				s.l = sweep[0].Process<FILTER_MODE_LOW_PASS>(s.l);
				s.r = sweep[1].Process<FILTER_MODE_LOW_PASS>(s.r);
			}
			// Drones hold their sample through quieter moments; B's sub-octave stacks up.
			const float makeup = sustain * (c.variation == 1 ? 1.0f : 1.25f);
			s.l *= makeup;
			s.r *= makeup;
		}
		if (use_hp) {
			s.l = hp[0].Process<FILTER_MODE_HIGH_PASS>(s.l);
			s.r = hp[1].Process<FILTER_MODE_HIGH_PASS>(s.r);
		}
		if (use_lp) {
			s.l = lp[0].Process<FILTER_MODE_LOW_PASS>(s.l);
			s.r = lp[1].Process<FILTER_MODE_LOW_PASS>(s.r);
		}
		out[i] = s;

		// Record: input plus feedback (DC-blocked, cross-fed when CROSS FB is on).
		if (c.hold || (drone && quiet)) {
			paused = true;
		}
		else {
			if (paused) {
				paused = false;
				recorded = 0; // what is behind the write head now is old
			}
			FloatFrame fb = previous;
			if (c.cross_feedback) {
				std::swap(fb.l, fb.r);
			}
			MICRO_ONE_POLE(feedback_dc[0], fb.l, 0.0013f);
			MICRO_ONE_POLE(feedback_dc[1], fb.r, 0.0013f);
			float l = SoftClip(in[i].l + feedback * (fb.l - feedback_dc[0]));
			float r = SoftClip(in[i].r + feedback * (fb.r - feedback_dc[1]));
			ring[write_index].l = int16_t(l * 32767.0f);
			ring[write_index].r = int16_t(r * 32767.0f);
			if (++write_index >= ring_size) {
				write_index = 0;
			}
			if (recorded < 0x7fffffff) {
				++recorded;
			}
			if (written < ring_size) {
				++written;
			}
		}
		previous = s;
	}
	int heads = 0;
	for (int k = 0; k < kVoices; ++k) {
		for (int h = 0; h < kHeads; ++h) {
			heads += voices[k].head[h].active;
		}
	}
	for (int h = 0; h < kHeads; ++h) {
		heads += pad.head[h].active;
	}
	active_heads = heads;
}

} // namespace deluge::dsp::microloops
