/*
 * Copyright 2014 Pascal Gauthier.
 * Copyright 2012 Google Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include "aligned_buf.h"
#include "fm_core.h"
#include "fm_op_kernel.h"

/// TEST ONLY: removed at release. deluge::cpu_meter::variantOn(kVarOldDx7), copied here by the bench switch (host 03
/// 40) as dsp code can't include cpu_meter.h: true renders the MkI core the v1.63 way
inline bool mkiV163ForBench = false;

class EngineMkI : public FmCore {
public:
	EngineMkI();

	void render(int32_t* output, int n, FmOpParams* params, int algorithm, int32_t* fb_buf,
	            int32_t feedback_shift) override;

	// TEST ONLY: removed at release. The v1.63 render, for the bench's kVarOldDx7 A/B
	void renderV163(int32_t* output, int n, FmOpParams* params, int algorithm, int32_t* fb_buf, int32_t feedback_shift);

	void compute(int32_t* output, int n, const int32_t* input, int32_t phase0, int32_t freq, int32_t gain1,
	             int32_t gain2, int32_t dgain, bool add);

	void compute_pure(int32_t* output, int n, int32_t phase0, int32_t freq, int32_t gain1, int32_t gain2, int32_t dgain,
	                  bool add);

	void compute_fb(int32_t* output, int n, int32_t phase0, int32_t freq, int32_t gain1, int32_t gain2, int32_t dgain,
	                int32_t* fb_buf, int fb_gain, bool add);

	void compute_fb2(int32_t* output, int n, FmOpParams* params, int32_t gain01, int32_t gain02, int32_t dgain0,
	                 int32_t* fb_buf, int fb_shift);

	void compute_fb3(int32_t* output, int n, FmOpParams* params, int32_t gain01, int32_t gain02, int32_t dgain0,
	                 int32_t* fb_buf, int fb_shift);

	/// render()'s tables, made from the stock ones so the output is the same bit for bit: the log sine over half a
	/// wave (the mirrored quarter baked in), and the exp table read backwards with its 4096 added
	struct Tables {
		uint16_t sinLogHalf[2048];
		uint16_t sinExpRev[1024];
	};

private:
	Tables tables_;
};
