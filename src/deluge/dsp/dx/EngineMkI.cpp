/*
 * Copyright (C) 2015-2017 Pascal Gauthier.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software Foundation,
 * Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301  USA
 *
 * The code is based on ppplay https://github.com/stohrendorf/ppplay and opl3
 * math documentation :
 * https://github.com/gtaylormb/opl3_fpga/blob/master/docs/opl3math/opl3math.pdf
 *
 */

#include "EngineMkI.h"
#include <cmath>
#include <cstdlib>

#include "math_lut.h"
#include <algorithm>

using std::max;
using std::min;

const int32_t __attribute__((aligned(16))) zeros[DX_MAX_N] = {0};

static const uint16_t NEGATIVE_BIT = 0x8000;
static const uint16_t ENV_BITDEPTH = 14;

static const uint16_t SINLOG_BITDEPTH = 10;
static const uint16_t SINLOG_TABLESIZE = 1 << SINLOG_BITDEPTH;
static uint16_t sinLogTable[SINLOG_TABLESIZE];

static const uint16_t SINEXP_BITDEPTH = 10;
static const uint16_t SINEXP_TABLESIZE = 1 << SINEXP_BITDEPTH;
static uint16_t sinExpTable[SINEXP_TABLESIZE];

const uint16_t ENV_MAX = 1 << ENV_BITDEPTH;

static inline uint16_t sinLog(uint16_t phi) {
	const uint16_t SINLOG_TABLEFILTER = SINLOG_TABLESIZE - 1;
	const uint16_t index = (phi & SINLOG_TABLEFILTER);

	switch ((phi & (SINLOG_TABLESIZE * 3))) {
	case 0:
		return sinLogTable[index];
	case SINLOG_TABLESIZE:
		return sinLogTable[index ^ SINLOG_TABLEFILTER];
	case SINLOG_TABLESIZE * 2:
		return sinLogTable[index] | NEGATIVE_BIT;
	default:
		return sinLogTable[index ^ SINLOG_TABLEFILTER] | NEGATIVE_BIT;
	}
}

EngineMkI::EngineMkI() {
	float bitReso = SINLOG_TABLESIZE;

	for (int i = 0; i < SINLOG_TABLESIZE; i++) {
		float x1 = sin(((0.5 + i) / bitReso) * M_PI / 2.0);
		sinLogTable[i] = round(-1024 * log2(x1));
	}

	bitReso = SINEXP_TABLESIZE;
	for (int i = 0; i < SINEXP_TABLESIZE; i++) {
		float x1 = (pow(2, float(i) / bitReso) - 1) * 4096;
		sinExpTable[i] = round(x1);
	}

	for (int i = 0; i < 2048; i++) {
		const int index = (i & 1024) ? (i & 1023) ^ 1023 : (i & 1023);
		tables_.sinLogHalf[i] = sinLogTable[index];
	}
	for (int i = 0; i < 1024; i++) {
		tables_.sinExpRev[i] = 4096 + sinExpTable[i ^ 1023];
	}
}

inline int32_t mkiSin(int32_t phase, uint16_t env) {
	uint16_t expVal = sinLog(phase >> (22 - SINLOG_BITDEPTH)) + (env);
	// int16_t expValShow = expVal;

	const bool isSigned = expVal & NEGATIVE_BIT;
	expVal &= ~NEGATIVE_BIT;

	const uint16_t SINEXP_FILTER = 0x3FF;
	uint16_t result = 4096 + sinExpTable[(expVal & SINEXP_FILTER) ^ SINEXP_FILTER];

	// uint16_t resultB4 = result;
	result >>= (expVal >> 10); // exp

	if (isSigned)
		return (-result - 1) << 13;
	else
		return result << 13;
}

// The kernels render() uses. Same output as mkiSin() and the member computes below, bit for bit, made cheaper for the
// A9 (about 12 instructions a sine instead of about 25, and no branches):
// - the sine is read from a half wave table, not a quarter wave picked by a switch (FM moves the quadrant every few
//   samples, so the compare chain kept mispredicting); the exp table is stored reversed with its 4096 added; the sign
//   is an XOR, as (-result - 1) is ~result
// - frequencies stay in registers (the output store made the compiler reload them every sample)
// - no read of the zeros table when not adding
namespace {

using Tables = EngineMkI::Tables;

[[gnu::always_inline]] inline uint16_t readTable(const uint16_t* table, uint32_t byteOffset) {
	return *reinterpret_cast<const uint16_t*>(reinterpret_cast<const uint8_t*>(table) + byteOffset);
}

struct TablePointers {
	const uint16_t* log;
	const uint16_t* exp;
};

/// The two table addresses, each held in a register for the whole loop: GCC otherwise rebuilds them from `this` plus
/// a constant at every read (two instructions a read)
[[gnu::always_inline]] inline TablePointers tablePointers(const Tables& t) {
	TablePointers p{t.sinLogHalf, t.sinExpRev};
	asm("" : "+r"(p.log), "+r"(p.exp));
	return p;
}

[[gnu::always_inline]] inline int32_t mkiSinFast(TablePointers t, int32_t phase, int32_t env) {
	// sinLog(): phase bits 12-22 pick the half wave sample, bit 23 is the sign (table values are under 0x8000, so
	// OR-ing the sign in is adding it). Offsets are in bytes so each read is one ldrh
	const uint32_t p = static_cast<uint32_t>(phase);
	const uint32_t logSin = readTable(t.log, (p >> 11) & 0xFFE) + ((p >> 8) & NEGATIVE_BIT);
	// As the uint16_t sum (env is passed truncated to 16 bits there): only the low 16 bits count
	const uint32_t expVal = logSin + static_cast<uint32_t>(env);
	const uint32_t signMask = static_cast<uint32_t>(static_cast<int32_t>(expVal << 16) >> 31);
	const uint32_t result = readTable(t.exp, (expVal << 1) & 0x7FE) >> ((expVal >> 10) & 31);
	return static_cast<int32_t>((result ^ signMask) << 13);
}

template <bool kAdd>
[[gnu::always_inline]] inline void mkiComputeFast(const Tables& tables, int32_t* output, int n, const int32_t* input,
                                                  int32_t phase, const int32_t freq, int32_t gain,
                                                  const int32_t dgain) {
	const TablePointers t = tablePointers(tables);
	// input can be output (an op modulating its own bus), so element by element as before
	for (int i = 0; i < n; i++) {
		gain += dgain;
		int32_t y = mkiSinFast(t, phase + input[i], gain);
		if constexpr (kAdd) {
			y += output[i];
		}
		output[i] = y;
		phase += freq;
	}
}

template <bool kAdd>
[[gnu::always_inline]] inline void mkiComputePureFast(const Tables& tables, int32_t* output, int n, int32_t phase,
                                                      const int32_t freq, int32_t gain, const int32_t dgain) {
	const TablePointers t = tablePointers(tables);
	for (int i = 0; i < n; i++) {
		gain += dgain;
		int32_t y = mkiSinFast(t, phase, gain);
		if constexpr (kAdd) {
			y += output[i];
		}
		output[i] = y;
		phase += freq;
	}
}

template <bool kAdd>
[[gnu::always_inline]] inline void mkiComputeFbFast(const Tables& tables, int32_t* output, int n, int32_t phase,
                                                    const int32_t freq, int32_t gain, const int32_t dgain,
                                                    int32_t* fb_buf, const int fb_shift) {
	const TablePointers t = tablePointers(tables);
	int32_t y0 = fb_buf[0];
	int32_t y = fb_buf[1];
	const int shift = fb_shift + 1;
	for (int i = 0; i < n; i++) {
		gain += dgain;
		const int32_t scaled_fb = (y0 + y) >> shift;
		y0 = y;
		y = mkiSinFast(t, phase + scaled_fb, gain);
		output[i] = kAdd ? y + output[i] : y;
		phase += freq;
	}
	fb_buf[0] = y0;
	fb_buf[1] = y;
}

// ALGO 6 with feedback: ops 0 and 1, the pair in the loop
void mkiComputeFb2Fast(const Tables& tables, int32_t* output, int n, FmOpParams* parms, int32_t gain01,
                       const int32_t dgain0, int32_t* fb_buf, const int fb_shift) {
	const TablePointers t = tablePointers(tables);
	int32_t y0 = fb_buf[0];
	int32_t y = fb_buf[1];
	int32_t phase0 = parms[0].phase;
	int32_t phase1 = parms[1].phase;
	const int32_t freq0 = parms[0].freq;
	const int32_t freq1 = parms[1].freq;

	parms[1].gain_out = (ENV_MAX - (parms[1].level_in >> (28 - ENV_BITDEPTH)));

	int32_t gain0 = gain01;
	int32_t gain1 = parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out;
	const int32_t dgain1 = (parms[1].gain_out - (parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out));

	const int shift = fb_shift + 1;
	for (int i = 0; i < n; i++) {
		const int32_t scaled_fb = (y0 + y) >> shift;
		gain0 += dgain0;
		y0 = y;
		y = mkiSinFast(t, phase0 + scaled_fb, gain0);
		phase0 += freq0;
		gain1 += dgain1;
		y = mkiSinFast(t, phase1 + y, gain1);
		phase1 += freq1;
		output[i] = y;
	}
	fb_buf[0] = y0;
	fb_buf[1] = y;
}

// ALGO 4 with feedback: ops 0, 1 and 2, the three in the loop
void mkiComputeFb3Fast(const Tables& tables, int32_t* output, int n, FmOpParams* parms, int32_t gain01,
                       const int32_t dgain0, int32_t* fb_buf, const int fb_shift) {
	const TablePointers t = tablePointers(tables);
	int32_t y0 = fb_buf[0];
	int32_t y = fb_buf[1];
	int32_t phase0 = parms[0].phase;
	int32_t phase1 = parms[1].phase;
	int32_t phase2 = parms[2].phase;
	const int32_t freq0 = parms[0].freq;
	const int32_t freq1 = parms[1].freq;
	const int32_t freq2 = parms[2].freq;

	parms[1].gain_out = (ENV_MAX - (parms[1].level_in >> (28 - ENV_BITDEPTH)));
	parms[2].gain_out = (ENV_MAX - (parms[2].level_in >> (28 - ENV_BITDEPTH)));

	int32_t gain0 = gain01;
	int32_t gain1 = parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out;
	int32_t gain2 = parms[2].gain_out == 0 ? (ENV_MAX - 1) : parms[2].gain_out;
	const int32_t dgain1 = (parms[1].gain_out - (parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out));
	const int32_t dgain2 = (parms[2].gain_out - (parms[2].gain_out == 0 ? (ENV_MAX - 1) : parms[2].gain_out));

	const int shift = fb_shift + 1;
	for (int i = 0; i < n; i++) {
		const int32_t scaled_fb = (y0 + y) >> shift;
		gain0 += dgain0;
		y0 = y;
		y = mkiSinFast(t, phase0 + scaled_fb, gain0);
		phase0 += freq0;
		gain1 += dgain1;
		y = mkiSinFast(t, phase1 + y, gain1);
		phase1 += freq1;
		gain2 += dgain2;
		y = mkiSinFast(t, phase2 + y, gain2);
		phase2 += freq2;
		output[i] = y;
	}
	fb_buf[0] = y0;
	fb_buf[1] = y;
}

} // namespace

void EngineMkI::compute(int32_t* output, int n, const int32_t* input, int32_t phase0, int32_t freq, int32_t gain1,
                        int32_t gain2, int32_t dgain, bool add) {
	int32_t gain = gain1;
	int32_t phase = phase0;
	const int32_t* adder = add ? output : zeros;

	for (int i = 0; i < n; i++) {
		gain += dgain;
		int32_t y = mkiSin((phase + input[i]), gain);
		output[i] = y + adder[i];
		phase += freq;
	}
}

void EngineMkI::compute_pure(int32_t* output, int n, int32_t phase0, int32_t freq, int32_t gain1, int32_t gain2,
                             int32_t dgain, bool add) {
	int32_t gain = gain1;
	int32_t phase = phase0;
	const int32_t* adder = add ? output : zeros;

	for (int i = 0; i < n; i++) {
		gain += dgain;
		int32_t y = mkiSin(phase, gain);
		output[i] = y + adder[i];
		phase += freq;
	}
}

void EngineMkI::compute_fb(int32_t* output, int n, int32_t phase0, int32_t freq, int32_t gain1, int32_t gain2,
                           int32_t dgain, int32_t* fb_buf, int fb_shift, bool add) {
	int32_t gain = gain1;
	int32_t phase = phase0;
	const int32_t* adder = add ? output : zeros;
	int32_t y0 = fb_buf[0];
	int32_t y = fb_buf[1];

	for (int i = 0; i < n; i++) {
		gain += dgain;
		int32_t scaled_fb = (y0 + y) >> (fb_shift + 1);
		y0 = y;
		y = mkiSin((phase + scaled_fb), gain);
		output[i] = y + adder[i];
		phase += freq;
	}

	fb_buf[0] = y0;
	fb_buf[1] = y;
}

// exclusively used for ALGO 6 with feedback
void EngineMkI::compute_fb2(int32_t* output, int n, FmOpParams* parms, int32_t gain01, int32_t gain02, int32_t dgain0,
                            int32_t* fb_buf, int fb_shift) {
	int32_t dgain[2];
	int32_t gain[2];
	int32_t phase[2];
	int32_t y0 = fb_buf[0];
	int32_t y = fb_buf[1];

	phase[0] = parms[0].phase;
	phase[1] = parms[1].phase;

	parms[1].gain_out = (ENV_MAX - (parms[1].level_in >> (28 - ENV_BITDEPTH)));

	gain[0] = gain01;
	gain[1] = parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out;

	dgain[0] = dgain0;
	dgain[1] = (parms[1].gain_out - (parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out));

	for (int i = 0; i < n; i++) {
		int32_t scaled_fb = (y0 + y) >> (fb_shift + 1);

		// op 0
		gain[0] += dgain[0];
		y0 = y;
		y = mkiSin(phase[0] + scaled_fb, gain[0]);
		phase[0] += parms[0].freq;

		// op 1
		gain[1] += dgain[1];
		y = mkiSin(phase[1] + y, gain[1]);
		phase[1] += parms[1].freq;

		output[i] = y;
	}
	fb_buf[0] = y0;
	fb_buf[1] = y;
}

// exclusively used for ALGO 4 with feedback
void EngineMkI::compute_fb3(int32_t* output, int n, FmOpParams* parms, int32_t gain01, int32_t gain02, int32_t dgain0,
                            int32_t* fb_buf, int fb_shift) {
	int32_t dgain[3];
	int32_t gain[3];
	int32_t phase[3];
	int32_t y0 = fb_buf[0];
	int32_t y = fb_buf[1];

	phase[0] = parms[0].phase;
	phase[1] = parms[1].phase;
	phase[2] = parms[2].phase;

	parms[1].gain_out = (ENV_MAX - (parms[1].level_in >> (28 - ENV_BITDEPTH)));
	parms[2].gain_out = (ENV_MAX - (parms[2].level_in >> (28 - ENV_BITDEPTH)));

	gain[0] = gain01;
	gain[1] = parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out;
	gain[2] = parms[2].gain_out == 0 ? (ENV_MAX - 1) : parms[2].gain_out;

	dgain[0] = dgain0;
	dgain[1] = (parms[1].gain_out - (parms[1].gain_out == 0 ? (ENV_MAX - 1) : parms[1].gain_out));
	dgain[2] = (parms[2].gain_out - (parms[2].gain_out == 0 ? (ENV_MAX - 1) : parms[2].gain_out));

	for (int i = 0; i < n; i++) {
		int32_t scaled_fb = (y0 + y) >> (fb_shift + 1);

		// op 0
		gain[0] += dgain[0];
		y0 = y;
		y = mkiSin(phase[0] + scaled_fb, gain[0]);
		phase[0] += parms[0].freq;

		// op 1
		gain[1] += dgain[1];
		y = mkiSin(phase[1] + y, gain[1]);
		phase[1] += parms[1].freq;

		// op 2
		gain[2] += dgain[2];
		y = mkiSin(phase[2] + y, gain[2]);
		phase[2] += parms[2].freq;

		output[i] = y;
	}
	fb_buf[0] = y0;
	fb_buf[1] = y;
}

void EngineMkI::render(int32_t* output, int n, FmOpParams* params, int algorithm, int32_t* fb_buf,
                       int32_t feedback_shift) {
	if (mkiV163ForBench) { // TEST ONLY: removed at release
		renderV163(output, n, params, algorithm, fb_buf, feedback_shift);
		return;
	}

	const int kLevelThresh = ENV_MAX - 100;
	FmAlgorithm alg = algorithms[algorithm];
	bool has_contents[3] = {true, false, false};
	bool fb_on = feedback_shift < 16;
	const int inv_n = (1 << 30) / n;

	switch (algorithm) {
	case 3:
	case 5:
		if (fb_on)
			alg.ops[0] = 0xc4;
	}

	for (int op = 0; op < 6; op++) {
		int flags = alg.ops[op];
		bool add = (flags & OUT_BUS_ADD) != 0;
		FmOpParams& param = params[op];
		int inbus = (flags >> 4) & 3;
		int outbus = flags & 3;
		int32_t* outptr = (outbus == 0) ? output : buf_[outbus - 1].get();
		int32_t gain1 = param.gain_out == 0 ? (ENV_MAX - 1) : param.gain_out;
		int32_t gain2 = ENV_MAX - (param.level_in >> (28 - ENV_BITDEPTH));
		param.gain_out = gain2;
		int32_t dgain = div_n(gain2 - gain1 + (n >> 1), inv_n);

		if (gain1 <= kLevelThresh || gain2 <= kLevelThresh) {

			if (!has_contents[outbus]) {
				add = false;
			}

			if (inbus == 0 || !has_contents[inbus]) {
				// PG: this is my 'dirty' implementation of FB for 2 and 3 operators...
				if ((flags & 0xc0) == 0xc0 && fb_on) {
					switch (algorithm) {
					// three operator feedback, process exception for ALGO 4
					case 3:
						mkiComputeFb3Fast(tables_, outptr, n, params, gain1, dgain, fb_buf,
						                  min((feedback_shift + 2), (int32_t)16));
						params[1].phase += params[1].freq * n; // hack, we already processed op-5 - op-4
						params[2].phase += params[2].freq * n; // yuk yuk
						op += 2;                               // ignore the 2 other operators
						break;
					// two operator feedback, process exception for ALGO 6
					case 5:
						mkiComputeFb2Fast(tables_, outptr, n, params, gain1, dgain, fb_buf,
						                  min((feedback_shift + 2), (int32_t)16));
						params[1].phase += params[1].freq * n; // yuk, hack, we already processed op-5
						op++;                                  // ignore next operator;
						break;
					default: {
						// one operator feedback: ALGO 32's is two steps gentler
						const int shift =
						    (algorithm == 31) ? min((feedback_shift + 2), (int32_t)16) : (int)feedback_shift;
						if (add) {
							mkiComputeFbFast<true>(tables_, outptr, n, param.phase, param.freq, gain1, dgain, fb_buf,
							                       shift);
						}
						else {
							mkiComputeFbFast<false>(tables_, outptr, n, param.phase, param.freq, gain1, dgain, fb_buf,
							                        shift);
						}
						break;
					}
					}
				}
				else if (add) {
					mkiComputePureFast<true>(tables_, outptr, n, param.phase, param.freq, gain1, dgain);
				}
				else {
					mkiComputePureFast<false>(tables_, outptr, n, param.phase, param.freq, gain1, dgain);
				}
			}
			else if (add) {
				mkiComputeFast<true>(tables_, outptr, n, buf_[inbus - 1].get(), param.phase, param.freq, gain1, dgain);
			}
			else {
				mkiComputeFast<false>(tables_, outptr, n, buf_[inbus - 1].get(), param.phase, param.freq, gain1, dgain);
			}

			has_contents[outbus] = true;
		}
		else if (!add) {
			has_contents[outbus] = false;
		}
		param.phase += param.freq * n;
	}
}

// TEST ONLY: removed at release (with the member computes above and zeros[], which only it uses)
void EngineMkI::renderV163(int32_t* output, int n, FmOpParams* params, int algorithm, int32_t* fb_buf,
                           int32_t feedback_shift) {
	const int kLevelThresh = ENV_MAX - 100;
	FmAlgorithm alg = algorithms[algorithm];
	bool has_contents[3] = {true, false, false};
	bool fb_on = feedback_shift < 16;
	const int inv_n = (1 << 30) / n;

	switch (algorithm) {
	case 3:
	case 5:
		if (fb_on)
			alg.ops[0] = 0xc4;
	}

	for (int op = 0; op < 6; op++) {
		int flags = alg.ops[op];
		bool add = (flags & OUT_BUS_ADD) != 0;
		FmOpParams& param = params[op];
		int inbus = (flags >> 4) & 3;
		int outbus = flags & 3;
		int32_t* outptr = (outbus == 0) ? output : buf_[outbus - 1].get();
		int32_t gain1 = param.gain_out == 0 ? (ENV_MAX - 1) : param.gain_out;
		int32_t gain2 = ENV_MAX - (param.level_in >> (28 - ENV_BITDEPTH));
		param.gain_out = gain2;
		int32_t dgain = div_n(gain2 - gain1 + (n >> 1), inv_n);

		if (gain1 <= kLevelThresh || gain2 <= kLevelThresh) {

			if (!has_contents[outbus]) {
				add = false;
			}

			if (inbus == 0 || !has_contents[inbus]) {
				// PG: this is my 'dirty' implementation of FB for 2 and 3 operators...
				if ((flags & 0xc0) == 0xc0 && fb_on) {
					switch (algorithm) {
					// three operator feedback, process exception for ALGO 4
					case 3:
						compute_fb3(outptr, n, params, gain1, gain2, dgain, fb_buf,
						            min((feedback_shift + 2), (int32_t)16));
						params[1].phase += params[1].freq * n; // hack, we already processed op-5 - op-4
						params[2].phase += params[2].freq * n; // yuk yuk
						op += 2;                               // ignore the 2 other operators
						break;
					// two operator feedback, process exception for ALGO 6
					case 5:
						compute_fb2(outptr, n, params, gain1, gain2, dgain, fb_buf,
						            min((feedback_shift + 2), (int32_t)16));
						params[1].phase += params[1].freq * n; // yuk, hack, we already processed op-5
						op++;                                  // ignore next operator;
						break;
					case 31:
						// one operator feedback, process exception for ALGO 32
						compute_fb(outptr, n, param.phase, param.freq, gain1, gain2, dgain, fb_buf,
						           min((feedback_shift + 2), (int32_t)16), add);
						break;
					default:
						// one operator feedback, normal process
						compute_fb(outptr, n, param.phase, param.freq, gain1, gain2, dgain, fb_buf, feedback_shift,
						           add);
						break;
					}
				}
				else {
					compute_pure(outptr, n, param.phase, param.freq, gain1, gain2, dgain, add);
				}
			}
			else {
				compute(outptr, n, buf_[inbus - 1].get(), param.phase, param.freq, gain1, gain2, dgain, add);
			}

			has_contents[outbus] = true;
		}
		else if (!add) {
			has_contents[outbus] = false;
		}
		param.phase += param.freq * n;
	}
}
