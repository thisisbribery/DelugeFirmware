/*
 * Copyright © 2026 the Deluge community. SPDX-License-Identifier: GPL-3.0-or-later
 */
// The strings and the bowed modes at half the sample rate, included by rings.cpp in its own namespace.
//
// Once a string has settled there's next to nothing over 8 kHz left in most sounds, and every second sample tells all
// there is to know. A voice starts at the full rate, and goes over when what it plays says that it may: when the
// samples between every two can be worked out from those around them (wouldMiss()). Every line and state is taken over
// to the other rate where it is, so nothing is heard of it, and any strike or turned knob (or, for strings, any change
// of pitch) takes it back first. The loops' delays are worked out again so the note is in tune to a tenth of a cent,
// and the losses in them so each partial dies as fast.
//
// What the voice sends out is filled in to the full rate before the limiter and drive, a run behind.
#pragma once

/// Ahead of what's been played, in half samples: filling in needs four, and a whole run (kRun samples) keeps them in
/// step
constexpr int32_t kHalfAhead = kRun / 2;
/// How much of the samples between may be off, of the power: 50 dB down for strings, 34 for modes
constexpr float kStringsMiss = 1e-5f;         ///< More is over 10 kHz or so, and what's a little under that dies sooner
constexpr float kModesMiss = 4e-4f;           ///< Those under that are the same as ever
constexpr int32_t kHalfWait = 8;              ///< Runs that nothing moves in before it's looked at
constexpr float kMostOff = 2.f;               ///< dB, for any partial up to 3.5 kHz
constexpr int32_t kHalfKept = kHalfAhead + 8; ///< What's kept of the last run, to fill in from
[[gnu::always_inline]] inline int32_t stringsOf(const Voice& v) {
	return (v.model == Model::STRING) ? 1 : v.strung;
}

/// Filling in between two samples: the share of each pair around it, nearest first. Flat to 8 kHz.
constexpr float kFill[4] = {0.62516667f, -0.17508876f, 0.07143824f, -0.02151615f};

/// A string's loop at half rate
struct HalfString {
	alignas(16) float taps[8]; ///< Its interpolation with its damping's FIR in it: six, oldest first
	LowPass damping;
	int32_t delay, allPass;
};

/// What a voice keeps at half rate, where the plucker (at rest then) has its comb
struct HalfRate {
	float last[kHalfKept];
	float high[4];   ///< and its peaks, of every eight
	int32_t allPass; ///< The full rate one's length
	HalfString strings[4];
};
static_assert(sizeof(HalfRate) <= sizeof(Voice::plComb));
[[gnu::always_inline]] inline HalfRate& halfRate(Voice& v) {
	return *reinterpret_cast<HalfRate*>(v.plComb);
}

/// n (a multiple of 16) samples from half as many: each second one is one of them, from h[1] on, the others are filled
/// in. Reads from h[-3] up to h[n / 2 + 4].
RINGS_IN_ORDER void fillIn(const float* h, float* out, int32_t n) {
	const float* const end = out + n;
	h -= 3;
#if defined(__arm__)
	register float32x2_t k01 asm("d0") = vld1_f32(kFill);
	register float32x2_t k23 asm("d1") = vld1_f32(kFill + 2);
	asm volatile("1:\n"
	             "vld1.32 {d12-d15}, [%[h]], %[one]\n"
	             "vld1.32 {d16-d19}, [%[h]], %[one]\n"
	             "vld1.32 {d20-d23}, [%[h]], %[one]\n"
	             "vld1.32 {d24-d27}, [%[h]], %[one]\n"
	             "vld1.32 {d6-d7}, [%[h]], %[four]\n"
	             "vld1.32 {d10-d11}, [%[h]], %[back]\n"
	             "vadd.f32 q2, q12, q3\n"
	             "vadd.f32 q4, q13, q5\n"
	             "vld1.32 {d24-d27}, [%[h]], %[one]\n"
	             "vmul.f32 q2, q2, d0[0]\n"
	             "vmul.f32 q4, q4, d0[0]\n"
	             "vld1.32 {d28-d31}, [%[h]], %[one]\n"
	             "vadd.f32 q10, q10, q12\n"
	             "vadd.f32 q11, q11, q13\n"
	             "vmla.f32 q2, q10, d0[1]\n"
	             "vmla.f32 q4, q11, d0[1]\n"
	             "vld1.32 {d20-d23}, [%[h]], %[one]\n"
	             "vadd.f32 q9, q9, q15\n"
	             "vadd.f32 q8, q8, q14\n"
	             "vadd.f32 q6, q6, q10\n"
	             "vmla.f32 q2, q8, d1[0]\n"
	             "vadd.f32 q7, q7, q11\n"
	             "vmla.f32 q4, q9, d1[0]\n"
	             "vmla.f32 q2, q6, d1[1]\n"
	             "vmla.f32 q4, q7, d1[1]\n"
	             "vst2.32 {d4-d7}, [%[out]]!\n"
	             "vst2.32 {d8-d11}, [%[out]]!\n"
	             "cmp %[out], %[end]\n"
	             "bne 1b\n"
	             : [h] "+r"(h), [out] "+r"(out)
	             : [end] "r"(end), [one] "r"(4), [four] "r"(16), [back] "r"(-12), "w"(k01), "w"(k23)
	             : "cc", "memory", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q11", "q12", "q13", "q14",
	               "q15");
#else
	do {
		for (int32_t i = 0; i < 2; i++, h += 4, out += 8) {
			float32x4x2_t y;
			y.val[1] = vld1q_f32(h + 4);
			y.val[0] = vmulq_n_f32(vaddq_f32(vld1q_f32(h + 3), y.val[1]), kFill[0]);
			y.val[0] = vmlaq_n_f32(y.val[0], vaddq_f32(vld1q_f32(h + 2), vld1q_f32(h + 5)), kFill[1]);
			y.val[0] = vmlaq_n_f32(y.val[0], vaddq_f32(vld1q_f32(h + 1), vld1q_f32(h + 6)), kFill[2]);
			y.val[0] = vmlaq_n_f32(y.val[0], vaddq_f32(vld1q_f32(h), vld1q_f32(h + 7)), kFill[3]);
			vst2q_f32(out, y);
		}
	} while (out != end);
#endif
}

/// Would a run miss anything at half rate? Fills in some of its samples from those around them, to compare.
RINGS_SELDOM bool wouldMiss(const float* x, int32_t n, float most) {
	float32x4_t missed = vdupq_n_f32(0.f), all = missed;
	for (int32_t i = 0; i + 23 < n; i += 8) {
		// Those between i + 7 and i + 15, from i on
		const float32x4x2_t a = vld2q_f32(x + i), b = vld2q_f32(x + i + 8), c = vld2q_f32(x + i + 16);
		const float32x4_t e0 = a.val[0], e4 = b.val[0], e8 = c.val[0];
		float32x4_t y = vmulq_n_f32(vaddq_f32(vextq_f32(e0, e4, 3), e4), kFill[0]);
		y = vmlaq_n_f32(y, vaddq_f32(vextq_f32(e0, e4, 2), vextq_f32(e4, e8, 1)), kFill[1]);
		y = vmlaq_n_f32(y, vaddq_f32(vextq_f32(e0, e4, 1), vextq_f32(e4, e8, 2)), kFill[2]);
		y = vmlaq_n_f32(y, vaddq_f32(e0, vextq_f32(e4, e8, 3)), kFill[3]);
		const float32x4_t real = vextq_f32(a.val[1], b.val[1], 3);
		const float32x4_t off = vsubq_f32(real, y);
		missed = vmlaq_f32(missed, off, off);
		all = vmlaq_f32(all, real, real);
	}
	const float32x2_t m = vadd_f32(vget_low_f32(missed), vget_high_f32(missed));
	const float32x2_t t = vadd_f32(vget_low_f32(all), vget_high_f32(all));
	const float32x2_t both = vpadd_f32(m, t);
	return vget_lane_f32(both, 0) > most * vget_lane_f32(both, 1);
}

/// The newest 2 k samples of a line up to wp, every second one, up to wp again. k a multiple of 4.
RINGS_SELDOM void halveLine(float* line, uint32_t wp, uint32_t mask, int32_t k) {
	for (int32_t j = 0; j < k; j += 4) {
		vst1q_f32(line + ((wp - j - 4) & mask), vld2q_f32(line + ((wp - 2 * j - 8) & mask)).val[1]);
	}
}

/// And back: 2 k samples from k, filled in, less the kHalfAhead that haven't been played
RINGS_SELDOM void doubleLine(float* line, uint32_t wp, uint32_t mask, int32_t k) {
	constexpr int32_t kApart = kHalfAhead + 4, kNewest = 2 * kApart + 8;
	alignas(16) float newest[kNewest]; // The first are written over before they're all read
	for (int32_t i = 0; i < kNewest; i += 4) {
		vst1q_f32(newest + i, vld1q_f32(line + ((wp - kNewest + i) & mask)));
	}
	for (int32_t j = k - 4; j >= 0; j -= 4) {
		const float* const h =
		    ((j <= kApart) ? newest + kNewest - kApart - j : line + ((wp - kApart - j - 4) & mask) + 4);
		float32x4x2_t y;
		y.val[1] = vld1q_f32(h);
		y.val[0] = vmulq_n_f32(vaddq_f32(vld1q_f32(h - 1), y.val[1]), kFill[0]);
		y.val[0] = vmlaq_n_f32(y.val[0], vaddq_f32(vld1q_f32(h - 2), vld1q_f32(h + 1)), kFill[1]);
		y.val[0] = vmlaq_n_f32(y.val[0], vaddq_f32(vld1q_f32(h - 3), vld1q_f32(h + 2)), kFill[2]);
		y.val[0] = vmlaq_n_f32(y.val[0], vaddq_f32(vld1q_f32(h - 4), vld1q_f32(h + 3)), kFill[3]);
		vst2q_f32(line + ((wp - 2 * j - 8) & mask), y);
	}
}

/// A sine as it goes round: how much of it, and how far
struct Turn {
	float re, im;
	Turn operator*(Turn b) const { return {re * b.re - im * b.im, re * b.im + im * b.re}; }
	Turn operator*(float b) const { return {re * b, im * b}; }
	Turn operator+(Turn b) const { return {re + b.re, im + b.im}; }
	Turn operator+(float b) const { return {re + b, im}; }
	Turn operator/(Turn b) const { return Turn{re * b.re + im * b.im, im * b.re - re * b.im} * reciprocal(b.power()); }
	[[nodiscard]] float power() const { return re * re + im * im; }
};
[[gnu::always_inline]] inline Turn turned(float angle) {
	return {std::cos(angle), std::sin(angle)};
}
/// What a low pass makes of a sine, z one sample's turn back
Turn responseOf(const LowPass& p, Turn z) {
	const Turn z2 = z * z;
	return ((z * p.middle + z2 + 1.f) * p.gain) / (z * -p.one + z2 * -p.two + 1.f);
}
/// and the dispersion's all pass, late its whole length's
Turn responseOf(float gain, Turn late) {
	return (late + -gain) / (late * -gain + 1.f);
}

/// Works out a string's half rate loop from its full rate one: six taps that make each of its partials that count die
/// as fast and sit as high as they did, the ones that ring the longest above all. It fails if they'd be off by more
/// than kMostOff before they're 30 dB down, or in three seconds, or if anything would grow.
///
/// It takes as long as a whole render has, so it's done a step at a time, each a fraction of a voice's run, by
/// whichever voice comes along. It keeps all it needs, for the string may be gone by then.
class Halver {
public:
	const Voice* voice = nullptr; ///< Whose string it is, or was
	int32_t string = 0;
	enum class State : uint8_t { AT_WORK, DONE, FAILED } state = State::AT_WORK;
	HalfString to;

	RINGS_SELDOM void begin(const Voice& v, int32_t l) {
		voice = &v;
		string = l;
		state = State::AT_WORK;
		damping = v.damping[l];
		std::copy_n(v.heldTaps[l], 4, h);
		delay = v.heldDelay[l];
		allPass = (v.model == Model::STRING) ? v.heldAllPass : 0;
		by = v.dispersion.apGain;
		// The two pole low pass, q 1/2, is (1 / (1 + j x))^2 with x = tan(w / 2) / g. At twice the w a sample, twice
		// the g has the same x, up to where the tangent bends.
		const float sum = std::max(damping.gain + 0.5f * damping.one, 1e-5f); // h, of g^2 h and (1 - g^2) h
		to.damping.set(2.f * std::sqrt(std::max(damping.gain * reciprocal(sum), 1e-6f)), 2.f);
		to.allPass = allPass >> 1;
		to.taps[6] = to.taps[7] = 0.f;
		w = v.sFreq[l] * (2.f * kPi);
		// The first partial's says how long the taps are to be, in half samples
		const Turn first = fullLoop(w) / bareLoop(w, turned(-2.f * w));
		const float further =
		    std::remainder(-std::atan2(first.im, first.re) - w * static_cast<float>(delay + allPass), 2.f * kPi);
		// The newest tap's
		to.delay = static_cast<int32_t>(0.5f * (static_cast<float>(delay + allPass) + further / w)) - 2;
		if (to.delay < 8) {
			state = State::FAILED;
		}
		std::memset(sums, 0, sizeof(sums));
		numPoints = others = tries = numGrid = 0;
		partial = 1.f;
	}

	/// The next step
	RINGS_SELDOM void step() {
		constexpr int32_t kPointsAStep = 4;
		if (partial * w < 6000.f * kPerHz && numPoints < kMostPoints) {
			for (int32_t i = 0; i < kPointsAStep && partial * w < 6000.f * kPerHz && numPoints < kMostPoints; i++) {
				points[numPoints] = look(partial * w, 0.f);
				want(points[numPoints++], 1.f);
				partial = std::max(partial + 1.f, std::floor(partial * 1.15f));
			}
		}
		else if (others < 7) {
			for (int32_t i = 0; i < kPointsAStep && others < 7; i++, others++) {
				if (others == 0) {
					want(look(0.f, 0.f), 1.f); // No partial, but it goes round like one
				}
				else if (others == 1) {
					want(look(0.5f * w, 1.f), 1.f);
				}
				else {
					want(look((0.95f + 0.15f * static_cast<float>(others - 2)), 0.03f), 1.f);
				}
			}
		}
		else if (numGrid < kGrid) {
			// What the low pass does to all there is, for nothing may grow
			const Turn onward = turned(-2.f * 0.0385f);
			Turn at = (numGrid == 0) ? turned(-2.f * 0.02f) : gridZ[numGrid - 1] * onward;
			for (int32_t i = 0; i < kGrid / 2; i++, numGrid++) {
				gridZ[numGrid] = at;
				gridBare[numGrid] = responseOf(to.damping, at).power();
				at = at * onward;
			}
		}
		else if (tryTaps()) {
			state = State::DONE;
		}
		else if (++tries == 8) {
			state = State::FAILED;
		}
	}

private:
	static constexpr float kPerHz = 2.f * kPi / kSampleRate;
	static constexpr int32_t kTaps = 6;
	static constexpr int32_t kMostPoints = 40;
	static constexpr int32_t kGrid = 40;
	struct Point {
		float at, weight; ///< No weight: by how long it rings
		Turn y;           ///< What the taps are to do to it,
		Turn z;           ///< half a sample's turn back,
		float bare, was;  ///< and what the rest does and all of it did, squared
	};
	LowPass damping;
	float h[4];
	int32_t delay, allPass;
	float by, w;
	float partial;
	int32_t numPoints, others, numGrid, tries;
	double sums[kTaps][kTaps + 1];
	Point points[kMostPoints];
	Turn gridZ[kGrid];
	float gridBare[kGrid];

	// One turn of the loop is what's left of a partial, and how far it's round: at the full rate, and at half without
	// taps
	[[gnu::noinline]] Turn fullLoop(float at) const {
		const Turn z = turned(-at);
		const Turn taps = ((z * h[0] + h[1]) * z + h[2]) * z + h[3];
		const Turn once = taps * turned(-at * static_cast<float>(delay)) * responseOf(damping, z);
		return (allPass != 0) ? once * responseOf(by, turned(-at * static_cast<float>(allPass))) : once;
	}
	[[gnu::noinline]] Turn bareLoop(float at, Turn z) const {
		const Turn y = responseOf(to.damping, z);
		return (to.allPass != 0) ? y * responseOf(by, turned(-2.f * at * static_cast<float>(to.allPass))) : y;
	}
	[[gnu::noinline]] Point look(float at, float weight) const {
		Point p{at, weight, fullLoop(at), turned(-2.f * at), 0.f, 0.f};
		const Turn bare = bareLoop(at, p.z);
		p.was = p.y.power();
		p.bare = bare.power();
		if (weight == 0.f) {
			const float lost = 1.f - std::sqrt(p.was) + 0.7f / kSampleRate * (2.f * kPi) / w;
			const float high = at * (1.f / (kPerHz * 3000.f));
			const float higher = high * high * high;
			p.weight = reciprocal(lost * lost * (1.f + higher * higher));
		}
		p.y = p.y / bare * turned(2.f * at * static_cast<float>(to.delay));
		return p;
	}
	/// Least squares, each partial by how long it rings
	[[gnu::noinline]] void want(const Point& p, float times) {
		const float weight = p.weight * p.bare * times; // It's what goes round that is to be right
		Turn taps[kTaps];
		taps[kTaps - 1] = {1.f, 0.f};
		for (int32_t i = kTaps - 2; i >= 0; i--) {
			taps[i] = taps[i + 1] * p.z;
		}
		for (int32_t i = 0; i < kTaps; i++) {
			const Turn t = taps[i] * weight;
			for (int32_t k = i; k < kTaps; k++) {
				sums[i][k] += static_cast<double>(t.re * taps[k].re + t.im * taps[k].im);
			}
			sums[i][kTaps] += static_cast<double>(t.re * p.y.re + t.im * p.y.im);
		}
	}
	[[nodiscard]] float passes(Turn z) const { // Squared
		Turn y{to.taps[0], 0.f};
		for (int32_t i = 1; i < kTaps; i++) {
			y = y * z + to.taps[i];
		}
		return y.power();
	}
	/// The taps that do best by the sums. False if they won't do, with more weight on what was off
	RINGS_SELDOM bool tryTaps() {
		double m[kTaps][kTaps + 1];
		std::memcpy(m, sums, sizeof(m));
		for (int32_t i = 0; i < kTaps; i++) { // It's symmetric and positive: half of it will do, and no pivots
			const double over = 1. / m[i][i];
			for (int32_t k = i + 1; k < kTaps; k++) {
				const double f = m[i][k] * over;
				for (int32_t j = k; j <= kTaps; j++) {
					m[k][j] -= f * m[i][j];
				}
			}
		}
		for (int32_t i = kTaps - 1; i >= 0; i--) {
			double y = m[i][kTaps];
			for (int32_t k = i + 1; k < kTaps; k++) {
				y -= m[i][k] * static_cast<double>(to.taps[k]);
			}
			to.taps[i] = static_cast<float>(y / m[i][i]);
		}
		float highest = 0.f;
		int32_t where = 0;
		for (int32_t i = 0; i < kGrid; i++) {
			const float g = passes(gridZ[i]) * gridBare[i];
			if (g > highest) {
				highest = g;
				where = i;
			}
		}
		if (highest > 1.f) {
			Point p = look(0.02f + 0.0385f * static_cast<float>(where), 0.f);
			p.y = p.y * std::min(0.999f * reciprocal(std::sqrt(p.was)), 1.f);
			want(p, 1.f);
			return false;
		}
		bool right = true;
		for (int32_t i = 0; i < numPoints && points[i].at < 3500.f * kPerHz; i++) {
			const Point& p = points[i];
			const float turns =
			    std::min(30.f / 4.34f / std::max(1.f - p.was, 1e-7f), 3.f * kSampleRate / (2.f * kPi) * w);
			const float off = std::fabs(passes(p.z) * p.bare - p.was) * reciprocal(p.was) * 4.34f * turns; // dB
			if (off > kMostOff) {
				right = false;
				want(p, std::min(off * (1.f / kMostOff), 8.f));
			}
		}
		return right;
	}
};
PLACE_SDRAM_BSS Halver halver; // Cleared before anything else, which is how it starts

/// Something moved: whatever was worked out for it is no longer so
void restartHalf(Voice& v) {
	v.halfWait = v.halfReady = 0;
	if (halver.voice == &v) {
		halver.voice = nullptr;
	}
}

/// What the damping's low pass had in and out last, from the line (at either rate): the string's taps, count of them,
/// on what they read. What came in from outside is too little of it to matter. But a filter that's open wide would ring
/// at half the sample rate from the least bit off: that one's what makes what came out, had it been smooth.
RINGS_SELDOM void recallDamping(Voice& v, int32_t l, const float* taps, int32_t count, int32_t newest,
                                int32_t allPass) {
	const float* const line = v.line[l];
	const LowPass& p = v.damping[l];
	const float g2 = p.gain * reciprocal(std::max(p.gain + 0.5f * p.one, 1e-6f));
	const float slow = (g2 > 0.5f) ? 0.25f * reciprocal(std::sqrt(g2)) : 0.f;
	for (int32_t i = 0; i < 2; i++) { // The one before last, the last
		const uint32_t w = v.wp - 2 + i;
		float in = 0.f;
		if (slow != 0.f) {
			// 1 / (1 + D / g)^2 the other way round, D the slope over two
			auto y = [&](int32_t k) { return line[(w - k) & v.lineMask]; };
			auto slope = [&](int32_t k) { return 3.f * y(k) - 4.f * y(k + 1) + y(k + 2); };
			in = y(0) + slow * (2.f * slope(0) + slow * (3.f * slope(0) - 4.f * slope(1) + slope(2)));
		}
		else if (allPass != 0) {
			in = v.stretch[(w - allPass) & kStretchMask] - v.dispersion.apGain * v.stretch[w & kStretchMask];
		}
		else {
			for (int32_t k = 0; k < count; k++) {
				in += taps[k] * line[(w - newest - (count - 1) + k) & v.lineMask];
			}
		}
		v.lpState[l][i] = in * v.damping[l].gain;
		v.lpState[l][2 + i] = line[w & v.lineMask];
	}
}

/// What its start is again after its end, for reads across it
void guardStrings(Voice& v, int32_t numStrings) {
	for (int32_t l = 0; l < numStrings; l++) {
		std::memcpy(v.line[l] + v.lineMask + 1, v.line[l], kLineGuard * sizeof(float));
	}
	std::memcpy(v.stretch + kStretchSize, v.stretch, kLongRun * sizeof(float));
}

/// Are the strings long enough for half rate?
bool longEnough(const Voice& v) {
	const int32_t allPass = (v.model == Model::STRING) ? v.heldAllPass : 0;
	int32_t longest = 0;
	for (int32_t l = 0; l < stringsOf(v); l++) {
		if (v.heldDelay[l] < 24) {
			return false;
		}
		longest = std::max(longest, v.heldDelay[l]);
	}
	return (allPass == 0 || allPass >= 32) && v.valid >= longest + allPass + 48;
}

/// As much of the lines as every second sample can come from
[[gnu::always_inline]] inline int32_t halfLine(const Voice& v) {
	return static_cast<int32_t>((v.lineMask + 1) / 2) - 16;
}

/// Takes the strings to half rate. Every one holds still, and is worked out.
RINGS_SELDOM void halveStrings(Voice& v) {
	const int32_t numStrings = stringsOf(v);
	HalfRate& h = halfRate(v);
	h.allPass = (v.model == Model::STRING) ? v.heldAllPass : 0;
	const int32_t longest = *std::max_element(v.heldDelay, v.heldDelay + numStrings);
	// Room for an octave down when it goes back
	const int32_t k = std::min({longest + (longest >> 4) + 48, halfLine(v), v.valid >> 1}) & ~3;
	for (int32_t l = 0; l < numStrings; l++) {
		halveLine(v.line[l], v.wp, v.lineMask, k);
		v.sComb[l] = (v.sComb[l] + kPlace) >> 1; // A sample less than that is what it reads back
		v.heldLast[l] = false;
		v.damping[l] = h.strings[l].damping;
		v.heldDelay[l] = h.strings[l].delay;
	}
	if (h.allPass != 0) {
		halveLine(v.stretch, v.wp, kStretchMask, std::min(k, kStretchSize / 2 - 16));
	}
	v.heldAllPass = h.strings[0].allPass;
	guardStrings(v, numStrings);
	v.valid = k;
	for (int32_t l = 0; l < numStrings; l++) {
		recallDamping(v, l, h.strings[l].taps, 6, v.heldDelay[l], (l == 0) ? v.heldAllPass : 0);
	}
}

/// And back
RINGS_SELDOM void doubleStrings(Voice& v) {
	const int32_t numStrings = stringsOf(v);
	const int32_t k = std::min((v.valid - kHalfAhead - 4) & ~3, halfLine(v));
	for (int32_t l = 0; l < numStrings; l++) {
		doubleLine(v.line[l], v.wp, v.lineMask, k);
		v.sComb[l] = 2 * v.sComb[l] - kPlace;
	}
	if (halfRate(v).allPass != 0) {
		doubleLine(v.stretch, v.wp, kStretchMask, std::min(k, kStretchSize / 2 - 32));
	}
	guardStrings(v, numStrings);
	v.valid = 2 * k;
	tuneDamping(v, numStrings);
	for (int32_t l = 0; l < numStrings; l++) {
		v.heldDelay[l] = static_cast<int32_t>(v.hermiteAt[l]);
		v.heldLast[l] = true; // Its FIR's to be worked out from the line
		recallDamping(v, l, v.heldTaps[l], 4, v.heldDelay[l], (l == 0) ? halfRate(v).allPass : 0);
	}
	// What the others heard of the struck one last
	const int32_t ci = v.sComb[0] >> kPlaceBits;
	const float f = static_cast<float>(v.sComb[0] & (kPlace - 1)) * (1.f / kPlace);
	for (int32_t i = 0; i < 2; i++) {
		const uint32_t w = v.wp - 2 + i;
		const float past = v.line[0][(w - ci) & v.lineMask], near = v.line[0][(w - ci + 1) & v.lineMask];
		v.sympPrev[i] = v.line[0][w & v.lineMask] - near - f * (past - near);
	}
	v.steady = false;
	v.stringsNote = -1.f;
}

/// n (a multiple of 8) samples of a string at half rate up to its damping's low pass, as holdSamples() does with four
/// taps
template <bool kStretched, bool kInput>
RINGS_IN_ORDER void holdSix(const float* p, const float* taps, float moreBy, const float* x, const float* s, float* sw,
                            float* u, int32_t n) {
#if defined(__arm__)
	if ((n & 15) == 0) [[likely]] {
		register float32x2_t k01 asm("d0") = vld1_f32(taps);
		register float32x2_t k23 asm("d1") = vld1_f32(taps + 2);
		register float32x2_t k45 asm("d2") = vld1_f32(taps + 4);
		register float32x2_t more asm("d3") = vdup_n_f32(moreBy);
		if constexpr (!kStretched && !kInput) {
			asm volatile("1:\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmul.f32 q8, q2, d0[0]\n"
			             "vmul.f32 q9, q3, d0[0]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmla.f32 q8, q4, d0[1]\n"
			             "vmla.f32 q9, q5, d0[1]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[on]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmla.f32 q8, q6, d1[0]\n"
			             "vmul.f32 q11, q5, d0[0]\n"
			             "vmla.f32 q9, q7, d1[0]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmul.f32 q10, q4, d0[0]\n"
			             "vmla.f32 q9, q13, d1[1]\n"
			             "vmla.f32 q8, q12, d1[1]\n"
			             "vmla.f32 q10, q6, d0[1]\n"
			             "vmla.f32 q9, q15, d2[0]\n"
			             "vmla.f32 q11, q7, d0[1]\n"
			             "vmla.f32 q8, q14, d2[0]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vmla.f32 q10, q12, d1[0]\n"
			             "vmla.f32 q9, q3, d2[1]\n"
			             "vmla.f32 q11, q13, d1[0]\n"
			             "vmla.f32 q10, q14, d1[1]\n"
			             "vmla.f32 q8, q2, d2[1]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vmla.f32 q11, q15, d1[1]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[on]\n"
			             "vmla.f32 q11, q3, d2[0]\n"
			             "vmla.f32 q10, q2, d2[0]\n"
			             "vmla.f32 q11, q5, d2[1]\n"
			             "vmla.f32 q10, q4, d2[1]\n"
			             "vst1.32 {d16-d19}, [%[u]]!\n"
			             "vst1.32 {d20-d23}, [%[u]]!\n"
			             "subs %[n], %[n], #16\n"
			             "bne 1b\n"
			             : [p] "+r"(p), [u] "+r"(u), [n] "+r"(n), [x] "+r"(x), [s] "+r"(s), [sw] "+r"(sw)
			             : [one] "r"(4), [on] "r"(12), "w"(k01), "w"(k23), "w"(k45), "w"(more)
			             : "cc", "memory", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q11", "q12", "q13",
			               "q14", "q15");
		}
		else if constexpr (!kStretched && kInput) {
			asm volatile("1:\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmul.f32 q9, q3, d0[0]\n"
			             "vmul.f32 q8, q2, d0[0]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmla.f32 q8, q4, d0[1]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q5, d0[1]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q7, d1[0]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[on]\n"
			             "vmla.f32 q9, q13, d1[1]\n"
			             "vmla.f32 q8, q6, d1[0]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q15, d2[0]\n"
			             "vmul.f32 q11, q7, d0[0]\n"
			             "vmla.f32 q8, q12, d1[1]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vmla.f32 q8, q14, d2[0]\n"
			             "vmla.f32 q11, q13, d0[1]\n"
			             "vmul.f32 q10, q6, d0[0]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vmla.f32 q10, q12, d0[1]\n"
			             "vmla.f32 q9, q3, d2[1]\n"
			             "vmla.f32 q8, q2, d2[1]\n"
			             "vmla.f32 q11, q15, d1[0]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vmla.f32 q10, q14, d1[0]\n"
			             "vld1.32 {d8-d11}, [%[x]]!\n"
			             "vmla.f32 q10, q2, d1[1]\n"
			             "vmla.f32 q11, q3, d1[1]\n"
			             "vmla.f32 q8, q4, d3[0]\n"
			             "vmla.f32 q9, q5, d3[0]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[on]\n"
			             "vmla.f32 q10, q4, d2[0]\n"
			             "vmla.f32 q11, q5, d2[0]\n"
			             "vld1.32 {d24-d27}, [%[x]]!\n"
			             "vmla.f32 q10, q6, d2[1]\n"
			             "vmla.f32 q11, q7, d2[1]\n"
			             "vmla.f32 q10, q12, d3[0]\n"
			             "vmla.f32 q11, q13, d3[0]\n"
			             "vst1.32 {d16-d19}, [%[u]]!\n"
			             "vst1.32 {d20-d23}, [%[u]]!\n"
			             "subs %[n], %[n], #16\n"
			             "bne 1b\n"
			             : [p] "+r"(p), [u] "+r"(u), [n] "+r"(n), [x] "+r"(x), [s] "+r"(s), [sw] "+r"(sw)
			             : [one] "r"(4), [on] "r"(12), "w"(k01), "w"(k23), "w"(k45), "w"(more)
			             : "cc", "memory", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q11", "q12", "q13",
			               "q14", "q15");
		}
		else if constexpr (kStretched && !kInput) {
			asm volatile("1:\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmul.f32 q8, q2, d0[0]\n"
			             "vmla.f32 q8, q4, d0[1]\n"
			             "vmul.f32 q9, q3, d0[0]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q5, d0[1]\n"
			             "vmla.f32 q8, q6, d1[0]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q7, d1[0]\n"
			             "vmla.f32 q8, q12, d1[1]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q13, d1[1]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[on]\n"
			             "vmla.f32 q9, q15, d2[0]\n"
			             "vmla.f32 q8, q14, d2[0]\n"
			             "vld1.32 {d8-d11}, [%[s]]!\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q3, d2[1]\n"
			             "vmla.f32 q8, q2, d2[1]\n"
			             "vmul.f32 q11, q7, d0[0]\n"
			             "vmla.f32 q9, q5, d3[0]\n"
			             "vmla.f32 q8, q4, d3[0]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vmul.f32 q10, q6, d0[0]\n"
			             "vmla.f32 q10, q12, d0[1]\n"
			             "vmla.f32 q11, q13, d0[1]\n"
			             "vmls.f32 q4, q8, d3[0]\n"
			             "vmls.f32 q5, q9, d3[0]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vmla.f32 q11, q15, d1[0]\n"
			             "vst1.32 {d8-d11}, [%[u]]!\n"
			             "vmla.f32 q11, q3, d1[1]\n"
			             "vmla.f32 q10, q14, d1[0]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmla.f32 q10, q2, d1[1]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[on]\n"
			             "vmla.f32 q11, q5, d2[0]\n"
			             "vmla.f32 q10, q4, d2[0]\n"
			             "vld1.32 {d24-d27}, [%[s]]!\n"
			             "vmla.f32 q11, q7, d2[1]\n"
			             "vmla.f32 q10, q6, d2[1]\n"
			             "vmla.f32 q11, q13, d3[0]\n"
			             "vmla.f32 q10, q12, d3[0]\n"
			             "vst1.32 {d16-d19}, [%[sw]]!\n"
			             "vmls.f32 q13, q11, d3[0]\n"
			             "vmls.f32 q12, q10, d3[0]\n"
			             "vst1.32 {d20-d23}, [%[sw]]!\n"
			             "vst1.32 {d24-d27}, [%[u]]!\n"
			             "subs %[n], %[n], #16\n"
			             "bne 1b\n"
			             : [p] "+r"(p), [u] "+r"(u), [n] "+r"(n), [x] "+r"(x), [s] "+r"(s), [sw] "+r"(sw)
			             : [one] "r"(4), [on] "r"(12), "w"(k01), "w"(k23), "w"(k45), "w"(more)
			             : "cc", "memory", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q11", "q12", "q13",
			               "q14", "q15");
		}
		else {
			asm volatile("1:\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmul.f32 q8, q2, d0[0]\n"
			             "vmla.f32 q8, q4, d0[1]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmul.f32 q9, q3, d0[0]\n"
			             "vmla.f32 q8, q6, d1[0]\n"
			             "vmla.f32 q9, q5, d0[1]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q7, d1[0]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q13, d1[1]\n"
			             "vmla.f32 q8, q12, d1[1]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[on]\n"
			             "vmla.f32 q8, q14, d2[0]\n"
			             "vmla.f32 q9, q15, d2[0]\n"
			             "vld1.32 {d8-d11}, [%[s]]!\n"
			             "vmla.f32 q9, q3, d2[1]\n"
			             "vmla.f32 q8, q2, d2[1]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[one]\n"
			             "vmla.f32 q9, q5, d3[0]\n"
			             "vld1.32 {d28-d31}, [%[p]], %[one]\n"
			             "vmla.f32 q8, q4, d3[0]\n"
			             "vld1.32 {d4-d7}, [%[p]], %[one]\n"
			             "vmul.f32 q11, q13, d0[0]\n"
			             "vmul.f32 q10, q12, d0[0]\n"
			             "vmls.f32 q4, q8, d3[0]\n"
			             "vmls.f32 q5, q9, d3[0]\n"
			             "vld1.32 {d12-d15}, [%[x]]!\n"
			             "vmla.f32 q11, q15, d0[1]\n"
			             "vadd.f32 q4, q4, q6\n"
			             "vadd.f32 q5, q5, q7\n"
			             "vmla.f32 q11, q3, d1[0]\n"
			             "vst1.32 {d8-d11}, [%[u]]!\n"
			             "vmla.f32 q10, q14, d0[1]\n"
			             "vld1.32 {d8-d11}, [%[p]], %[one]\n"
			             "vmla.f32 q10, q2, d1[0]\n"
			             "vld1.32 {d12-d15}, [%[p]], %[one]\n"
			             "vmla.f32 q10, q4, d1[1]\n"
			             "vmla.f32 q11, q5, d1[1]\n"
			             "vld1.32 {d24-d27}, [%[p]], %[on]\n"
			             "vmla.f32 q11, q7, d2[0]\n"
			             "vmla.f32 q10, q6, d2[0]\n"
			             "vld1.32 {d28-d31}, [%[s]]!\n"
			             "vmla.f32 q10, q12, d2[1]\n"
			             "vmla.f32 q11, q13, d2[1]\n"
			             "vmla.f32 q10, q14, d3[0]\n"
			             "vmla.f32 q11, q15, d3[0]\n"
			             "vld1.32 {d4-d7}, [%[x]]!\n"
			             "vmls.f32 q14, q10, d3[0]\n"
			             "vmls.f32 q15, q11, d3[0]\n"
			             "vst1.32 {d16-d19}, [%[sw]]!\n"
			             "vadd.f32 q14, q14, q2\n"
			             "vadd.f32 q15, q15, q3\n"
			             "vst1.32 {d20-d23}, [%[sw]]!\n"
			             "vst1.32 {d28-d31}, [%[u]]!\n"
			             "subs %[n], %[n], #16\n"
			             "bne 1b\n"
			             : [p] "+r"(p), [u] "+r"(u), [n] "+r"(n), [x] "+r"(x), [s] "+r"(s), [sw] "+r"(sw)
			             : [one] "r"(4), [on] "r"(12), "w"(k01), "w"(k23), "w"(k45), "w"(more)
			             : "cc", "memory", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q11", "q12", "q13",
			               "q14", "q15");
		}
		return;
	}
#endif
	for (int32_t i = 0; i < n; i += 4) {
		float32x4_t y = vmulq_n_f32(vld1q_f32(p + i), taps[0]);
		for (int32_t k = 1; k < 6; k++) {
			y = vmlaq_n_f32(y, vld1q_f32(p + i + k), taps[k]);
		}
		if constexpr (kStretched) {
			const float32x4_t r = vld1q_f32(s + i);
			y = vmlaq_n_f32(y, r, moreBy);
			vst1q_f32(sw + i, y);
			y = vmlsq_n_f32(r, y, moreBy);
		}
		if constexpr (kInput) {
			y = kStretched ? vaddq_f32(y, vld1q_f32(x + i)) : vmlaq_n_f32(y, vld1q_f32(x + i), moreBy);
		}
		vst1q_f32(u + i, y);
	}
}

/// A run of a string at half rate
void holdHalf(Voice& v, int32_t l, StringIn in) {
	const int32_t di = v.heldDelay[l], allPass = (l == 0) ? v.heldAllPass : 0;
	const int32_t reach = (allPass != 0) ? std::min(di, allPass) : di;
	// As much at once as the string (and the all pass) wrote before
	const int32_t n = (reach >= kRun) ? kRun : (reach >= 32) ? 32 : (reach >= 16) ? 16 : 8;
	float* const line = v.line[l];
	const LowPass& damping = v.damping[l];
	const float gain = damping.gain;
	alignas(16) float u[kRun + 8];
	alignas(16) float taps[8];
	const float* const given = halfRate(v).strings[l].taps;
	const float scale = (allPass != 0) ? 1.f : gain; // Without an all pass, the low pass's gain goes in here
	vst1q_f32(taps, vmulq_n_f32(vld1q_f32(given), scale));
	vst1q_f32(taps + 4, vmulq_n_f32(vld1q_f32(given + 4), scale));
	uint32_t w = v.wp;
	const uint32_t end = w + kRun;
	do {
		const uint32_t to = w & v.lineMask;
		const float* const p = line + ((w - di - 5) & v.lineMask);
		if (allPass == 0) {
			(in.x != nullptr) ? holdSix<false, true>(p, taps, in.gain * gain, in.x, nullptr, nullptr, u, n)
			                  : holdSix<false, false>(p, taps, 0.f, nullptr, nullptr, nullptr, u, n);
			damping.run<true>(v.lpState[l], u, gain, line + to, n);
		}
		else {
			const uint32_t at = w & kStretchMask;
			const float* const s = v.stretch + ((w - allPass) & kStretchMask);
			float* const sw = v.stretch + at;
			(in.x != nullptr) ? holdSix<true, true>(p, taps, v.dispersion.apGain, in.x, s, sw, u, n)
			                  : holdSix<true, false>(p, taps, v.dispersion.apGain, nullptr, s, sw, u, n);
			if (at < kLongRun) [[unlikely]] {
				std::memcpy(sw + kStretchSize, sw, n * sizeof(float));
			}
			damping.run<false>(v.lpState[l], u, gain, line + to, n);
		}
		guardLine(line, v.lineMask, to, n);
		in.x = (in.x != nullptr) ? in.x + n : nullptr;
		w += n;
	} while (w != end);
}

/// A run of strings at half rate, kRun samples of it
[[gnu::noinline]] void halfStrings(Voice& v, const Settings& s, float* out, float* peaks) {
	const int32_t numStrings = stringsOf(v);
	const bool chain = v.model != Model::STRING;
	alignas(16) float x[kRun + 8];
	const float level = (numStrings == 1) ? 0.70710678f : (numStrings == 2) ? 0.5f : 0.35355339f;
	const bool hasInput = excite(v, bowGain(s.bow) * level * kHalfNoise, 0.f, x);
	deluge::cpu_meter::probePart(deluge::cpu_meter::kPartInput);
	alignas(16) int32_t pickup[4];
	if (chain || bitsOf(s.position) != bitsOf(v.pickedAt)) {
		v.pickedAt = s.position;
		movePickups(v, s, numStrings, kLongRun, pickup);
		vst1q_s32(pickup, vshrq_n_s32(vaddq_s32(vld1q_s32(pickup), vdupq_n_s32(kPlace)), 1));
	}
	else {
		pickup[0] = v.sComb[0];
	}
	StringIn in{hasInput ? x : nullptr, 1.f};
	holdHalf(v, 0, in);
	if (!chain) {
		pickUp<false, true>(v, 0, pickup[0], nullptr, out, peaks);
	}
	else {
		// The others hear the struck one half as many samples late: one
		alignas(16) float struck[4 + kRun];
		struck[3] = v.sympPrev[1];
		pickUp<false, false>(v, 0, pickup[0], nullptr, struck + 4, nullptr);
		const float share = (numStrings == 4) ? 0.2f / 4.f : 0.2f / 2.f;
		for (int32_t l = 1; l < numStrings; l++) {
			holdHalf(v, l, {struck + 3, share * (v.laneH[l][1] + 2.f * v.laneH[l][0])});
			const float* const from = (l == 1) ? struck + 4 : out;
			(l == numStrings - 1) ? pickUp<true, true>(v, l, pickup[l], from, out, peaks)
			                      : pickUp<true, false>(v, l, pickup[l], from, out, nullptr);
		}
		v.sympPrev[0] = v.sympPrev[1] = struck[3 + kRun];
	}
	advanceStrings(v);
}

[[gnu::always_inline]] inline float32x4_t reciprocalRoot(float32x4_t x) {
	float32x4_t y = vrsqrteq_f32(x);
	y = vmulq_f32(y, vrsqrtsq_f32(vmulq_f32(x, y), y));
	return vmulq_f32(y, vrsqrtsq_f32(vmulq_f32(x, y), y));
}

/// Works out the modes' half rate settings from their full rate ones: every pole squared
void squareModes(Voice& v) {
	// What the excitation filter lets through of each, x = tan(w / 2) / g: 1 / ((1 - x^2)^2 + (x / 1.5)^2)
	const float32x4_t one = vdupq_n_f32(1.f);
	const float was = reciprocal(tanDirty(v.excCutoff)), is = reciprocal(halfRateG(v.excCutoff));
	auto shuts = [one](float32x4_t x) {
		const float32x4_t x2 = vmulq_f32(x, x), y = vsubq_f32(one, x2);
		return vmlaq_n_f32(vmulq_f32(y, y), x2, 1.f / 2.25f);
	};
	for (int32_t i = 0; i < 4 * v.numGroups; i += 4) {
		const float32x4_t c = vld1q_f32(v.c1 + i), a = vld1q_f32(v.a2 + i);
		// As loud at its peak: b (1 + r) / r 2 r cos w, r near 1
		const float32x4_t by = vmlaq_n_f32(vdupq_n_f32(2.5f), a, -0.5f);
		// Its own tangent, and that of twice as much
		const float32x4_t f = vminq_f32(vmulq_n_f32(vld1q_f32(v.partial + i), v.modalFrequency), vdupq_n_f32(kHalfTop));
		const float32x4_t f2 = vmulq_f32(f, f);
		const float32x4_t t = vmulq_f32(f, vmlaq_f32(vdupq_n_f32(kPi), f2,
		                                             vmlaq_n_f32(vdupq_n_f32(0.326f * kPi * kPi * kPi), f2,
		                                                         0.1823f * kPi * kPi * kPi * kPi * kPi)));
		const float32x4_t t2 = vmulq_f32(vaddq_f32(t, t), reciprocal(vmlsq_f32(one, t, t)));
		const float32x4_t more = vmulq_f32(shuts(vmulq_n_f32(t2, is)), reciprocal(shuts(vmulq_n_f32(t, was))));
		const float32x4_t root = vmulq_f32(more, reciprocalRoot(more));
		vst1q_f32(v.b0 + i, vmulq_f32(vmulq_f32(vmulq_f32(vld1q_f32(v.b0 + i), c), by), root));
		vst1q_f32(v.c1 + i, vsubq_f32(vmulq_f32(c, c), vaddq_f32(a, a)));
		vst1q_f32(v.a2 + i, vmulq_f32(a, a));
	}
	const float32x4_t e1 = vld1q_f32(v.e1), e2 = vld1q_f32(v.e2);
	vst1q_f32(v.e1, vsubq_f32(vmulq_f32(e1, vsubq_f32(vdupq_n_f32(4.f), e1)), vaddq_f32(e2, e2)));
	vst1q_f32(v.e2, vmulq_f32(e2, vsubq_f32(vdupq_n_f32(2.f), e2)));
}

/// Takes the bowed modes to half rate
RINGS_SELDOM void halveModes(Voice& v) {
	tuneModes(v, v.modalFrequency, kHalfTop);
	for (int32_t i = 0; i < 4 * v.numGroups; i += 4) {
		// The sample before last, from the last two
		const float32x4_t y1 = vld1q_f32(v.y1 + i), y2 = vld1q_f32(v.y2 + i);
		vst1q_f32(v.y2 + i,
		          vmulq_f32(vsubq_f32(vmulq_f32(vld1q_f32(v.c1 + i), y2), y1), reciprocal(vld1q_f32(v.a2 + i))));
	}
	squareModes(v);
}

/// And back
RINGS_SELDOM void doubleModes(Voice& v) {
	alignas(16) float turn[kMaxModes];
	for (int32_t i = 0; i < 4 * v.numGroups; i++) {
		turn[i] = v.c1[i] * reciprocal(std::sqrt(v.a2[i])); // Without the losses, which the bow made up for
	}
	const int32_t groups = v.numGroups;
	tuneModes(v, v.modalFrequency, kModesTop);
	for (int32_t i = 0; i < 4 * groups; i += 4) {
		float32x4_t y1 = vld1q_f32(v.y1 + i), y2 = vld1q_f32(v.y2 + i);
		const float32x4_t by = vld1q_f32(turn + i);
		for (int32_t k = 0; k < kHalfAhead; k += 2) { // To where it has been played
			y1 = vsubq_f32(vmulq_f32(by, y2), y1);
			y2 = vsubq_f32(vmulq_f32(by, y1), y2);
		}
		const float32x4_t c = vmaxq_f32(vld1q_f32(v.c1 + i), vdupq_n_f32(0.1f)); // (Those over a quarter are at rest)
		vst1q_f32(v.y1 + i, y1);
		vst1q_f32(v.y2 + i, vmulq_f32(vmlaq_f32(y1, vld1q_f32(v.a2 + i), y2), reciprocal(c)));
	}
}

constexpr int32_t kStepBetween = 256;  ///< Samples all the voices make between two steps of working a string out
constexpr int32_t kHalfGivenUp = 8192; ///< and before it's given up that the voice it's for comes for it
int32_t halfSince = kStepBetween;      ///< Samples all the voices have made since the last step

/// Takes the voice over to half rate if what it has just played (x, n samples) would miss nothing by it. The strings
/// are worked out first, a step at a time.
RINGS_SELDOM void toHalf(Voice& v, const Settings& s, float f0, const float* x, int32_t n) {
	if (v.model == Model::MODAL) {
		if ((v.halfWait & 3) != 0 || wouldMiss(x, n, kModesMiss)) {
			return;
		}
		halveModes(v);
	}
	else {
		int32_t& ready = v.halfReady;
		if (ready != stringsOf(v)) {
			const bool mine = halver.voice == &v && halver.string == ready;
			if (halver.voice != nullptr && halver.state == Halver::State::AT_WORK) {
				if (halfSince >= kStepBetween) { // A step is a part of a run's work, so whatever plays they're apart
					halfSince = 0;
					halver.step();
				}
			}
			else if (mine) {
				if (halver.state == Halver::State::DONE) {
					halfRate(v).strings[ready++] = halver.to;
				}
				else {
					v.halfWait = -1000; // Before it's worth another look
				}
				halver.voice = nullptr;
			}
			else if (halver.voice == nullptr || halfSince >= kHalfGivenUp) {
				if (longEnough(v)) {
					halver.begin(v, ready);
					halfSince = 0;
				}
				else {
					v.halfWait = -1000;
				}
			}
			return;
		}
		if ((v.halfWait & 3) != 0 || wouldMiss(x, n, kStringsMiss)) {
			return;
		}
		halveStrings(v);
	}
	HalfRate& h = halfRate(v);
	vst1q_f32(h.last + kHalfKept - 4, vld2q_f32(x + n - 8).val[1]); // All that the first run needs
	v.half = true;
	v.halfNote = f0;
	v.halfNew = true;
	v.excNote = -1.f;
	tuneExciter(v, f0, s.brightness, (v.model == Model::MODAL) ? Entry{} : entryOf(v.laneH[0], kHalfEntry));
}

/// and back. What had been worked out ahead is worked out again.
RINGS_SELDOM void toFull(Voice& v) {
	(v.model == Model::MODAL) ? doubleModes(v) : doubleStrings(v);
	v.half = false;
	restartHalf(v);
	v.excNote = -1.f;
	v.moved = true;
	std::memset(v.plComb, 0, sizeof(HalfRate));
}

/// A run at half rate, filled in: v.run samples of it, two runs' worth but for the first
[[gnu::noinline]] void renderHalf(Voice& v, const Settings& s, float f0, float* out, float* peaks) {
	HalfRate& kept = halfRate(v);
	alignas(16) float h[kHalfKept + kRun];
	alignas(16) float high[8];
	std::memcpy(h, kept.last, sizeof(kept.last));
	v.run = kRun;
	if (v.model == Model::MODAL) {
		renderModal(v, s, f0, false, h + kHalfKept);
		findPeaks(h + kHalfKept, high, kRun);
	}
	else {
		halfStrings(v, s, h + kHalfKept, high);
	}
	std::memcpy(kept.last, h + kRun, sizeof(kept.last));
	const int32_t from = v.halfNew ? kHalfKept - 1 : kHalfKept - 1 - kHalfAhead;
	v.run = v.halfNew ? kRun : kLongRun;
	fillIn(h + from, out, v.run);
	// Every eight of these are four of those, and eight of those have their highest
	const float32x4_t a = vld1q_f32(high), b = vld1q_f32(kept.high);
	const float32x4x2_t p = vzipq_f32(a, a), q = vzipq_f32(b, b);
	vst1q_f32(kept.high, vld1q_f32(high + 4));
	if (!v.halfNew) {
		vst1q_f32(peaks, q.val[0]);
		vst1q_f32(peaks + 4, q.val[1]);
		peaks += 8;
	}
	vst1q_f32(peaks, p.val[0]);
	vst1q_f32(peaks + 4, p.val[1]);
	v.halfNew = false;
}
