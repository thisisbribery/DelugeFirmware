#include "CppUTest/TestHarness.h"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/drum_synth/tribe.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace deluge::dsp::drum_synth;

namespace {

constexpr float kSampleRate = 44100.f;
constexpr int32_t kNumKinds = static_cast<int32_t>(tribe::Kind::NUM_KINDS);

uint32_t incrementForHz(double hz) {
	return static_cast<uint32_t>(hz / kSampleRate * 4294967296.0);
}

/// A kit row's knobs as settings
tribe::Settings settingsFor(const TribeRow& row) {
	tribe::Settings s;
	for (int32_t i = 0; i < tribe::NUM_KNOBS; i++) {
		s.knob[i] = static_cast<float>(row.knobs[i]) / 127.f;
	}
	s.crush = static_cast<float>(row.crush) / 127.f;
	s.punch = row.punch;
	return s;
}

/// Every knob at 64 (the machine's own setting), MORPH at m, no drive, and the extras off: the kick's noise layer and
/// fold, the snare's rattle and the rim's clave at 0, every other voice's CHARACTER centred
tribe::Settings centred(float m, tribe::Kind kind = tribe::Kind::HAT) {
	tribe::Settings s;
	s.knob.fill(64.f / 127.f);
	s.knob[tribe::MORPH] = m;
	s.knob[tribe::DRIVE] = 0.f;
	if (kind == tribe::Kind::KICK || kind == tribe::Kind::SNARE || kind == tribe::Kind::RIM) {
		s.knob[tribe::CHARACTER] = 0.f;
	}
	if (kind == tribe::Kind::KICK) {
		s.knob[tribe::NOISE] = 0.f;
	}
	return s;
}

/// Each voice's note in the TRIBE kit
double noteHz(tribe::Kind kind) {
	switch (kind) {
	case tribe::Kind::KICK:
		return 55.;
	case tribe::Kind::SNARE:
		return 174.6;
	case tribe::Kind::TOM:
		return 138.6;
	default:
		return 261.6256;
	}
}

/// RMS over 2 ms windows: the shape of the hit, whatever the phases inside it
std::vector<double> envelope(const std::vector<int32_t>& x) {
	// 10 ms windows: shorter ones measure the cymbal's six beating oscillators, which drift apart with any change
	constexpr int32_t kWindow = 441;
	std::vector<double> e;
	for (size_t i = 0; i + kWindow <= x.size(); i += kWindow) {
		double sum = 0.;
		for (int32_t j = 0; j < kWindow; j++) {
			const double v = static_cast<double>(x[i + j]) / 2147483648.;
			sum += v * v;
		}
		e.push_back(std::sqrt(sum / kWindow));
	}
	return e;
}

double rowHz(const TribeRow& row) {
	return 261.6256 * std::pow(2.0, row.transpose / 12.0);
}

std::vector<int32_t> renderNote(tribe::Kind kind, const tribe::Settings& s, double hz, int32_t length, int32_t block,
                                bool* finished = nullptr) {
	tribe::Voice voice;
	voice.reset();
	voice.trigger();
	std::vector<int32_t> out(length);
	for (int32_t i = 0; i < length; i += block) {
		voice.render(kind, s, incrementForHz(hz), kSampleRate, out.data() + i, std::min(block, length - i));
	}
	if (finished != nullptr) {
		*finished = voice.finished();
	}
	return out;
}

float peak(const std::vector<int32_t>& x, int32_t from = 0, int32_t to = -1) {
	int64_t m = 0;
	for (int32_t i = from; i < ((to < 0) ? static_cast<int32_t>(x.size()) : to); i++) {
		m = std::max<int64_t>(m, std::abs(static_cast<int64_t>(x[i])));
	}
	return static_cast<float>(m) / 2147483648.f;
}

/// The pitch over a stretch, from its upward zero crossings
double pitchBetween(const std::vector<int32_t>& x, int32_t from, int32_t to) {
	int32_t first = -1;
	int32_t last = -1;
	int32_t count = 0;
	for (int32_t i = from + 1; i < to; i++) {
		if (x[i - 1] <= 0 && x[i] > 0) {
			if (first < 0) {
				first = i;
			}
			else {
				count++;
			}
			last = i;
		}
	}
	return (count > 0) ? kSampleRate * count / (last - first) : 0.;
}

} // namespace

TEST_GROUP(Tribe){};

TEST(Tribe, sameAtAnyHostBlockSize) {
	for (int32_t k = 0; k < kNumKinds; k++) {
		for (float m : {0.f, 0.5f, 1.f}) {
			tribe::Settings s = centred(m);
			s.knob[tribe::CHARACTER] = 0.7f; // the tom's bend, every voice's own extra
			s.knob[tribe::DRIVE] = 0.5f;
			const auto reference = renderNote(static_cast<tribe::Kind>(k), s, 200., 22050, 128);
			CHECK(renderNote(static_cast<tribe::Kind>(k), s, 200., 22050, 7) == reference);
			CHECK(renderNote(static_cast<tribe::Kind>(k), s, 200., 22050, 64) == reference);
		}
	}
}

TEST(Tribe, everyVoiceLevelAcrossMorph) {
	// Every MORPH peaks within a few dB of full scale at the centred knobs, without the clamp
	for (int32_t k = 0; k < kNumKinds; k++) {
		for (int32_t i = 0; i <= 10; i++) {
			const auto kind = static_cast<tribe::Kind>(k);
			const auto out = renderNote(kind, centred(i / 10.f, kind), noteHz(kind), 44100, 128);
			const float p = peak(out);
			CHECK(p > 0.4f);
			CHECK(p < 0.999f);
		}
	}
}

TEST(Tribe, everyVoiceEnds) {
	for (int32_t k = 0; k < kNumKinds; k++) {
		for (float m : {0.f, 1.f}) {
			bool finished = false;
			renderNote(static_cast<tribe::Kind>(k), centred(m), 200., 10 * 44100, 128, &finished);
			CHECK(finished);
		}
	}
}

TEST(Tribe, decayAtTheTopHolds) {
	tribe::Settings s = centred(0.f);
	s.knob[tribe::DECAY] = 1.f;
	bool finished = true;
	const auto out = renderNote(tribe::Kind::KICK, s, 55., 3 * 44100, 128, &finished);
	CHECK_FALSE(finished);
	CHECK(peak(out, 2 * 44100) > 0.3f);
	CHECK(tribe::decaySeconds(tribe::Kind::KICK, s) >= 1000.f);
}

TEST(Tribe, kickSettlesOnTheNoteAtBothEnds) {
	for (float m : {0.f, 1.f}) {
		const auto out = renderNote(tribe::Kind::KICK, centred(m, tribe::Kind::KICK), 55., 44100, 128);
		const double hz = pitchBetween(out, 8820, 22050); // 200 to 500 ms in
		CHECK(std::abs(hz / 55. - 1.) < 0.02);
	}
}

TEST(Tribe, the909KickSweepsFurtherThanThe808) {
	const auto k808 = renderNote(tribe::Kind::KICK, centred(0.f, tribe::Kind::KICK), 55., 4410, 128);
	const auto k909 = renderNote(tribe::Kind::KICK, centred(1.f, tribe::Kind::KICK), 55., 4410, 128);
	// Over the first 30 ms the 909 runs far above its note. The 808, after its step, sits a little sharp and sighs
	// down (a real one measured 1.15 to 1.25 times its note from 10 to 50 ms)
	CHECK(pitchBetween(k909, 0, 1323) > 1.4 * 55.);
	const double hz808 = pitchBetween(k808, 441, 2205);
	CHECK(hz808 > 1.02 * 55.);
	CHECK(hz808 < 1.35 * 55.);
	CHECK(hz808 < pitchBetween(k909, 441, 2205));
}

TEST(Tribe, morphMovesSmoothly) {
	// One step of the knob changes the shape of the hit by far less than the whole sweep does
	for (int32_t k = 0; k < kNumKinds; k++) {
		const auto kind = static_cast<tribe::Kind>(k);
		auto distance = [&](float a, float b) {
			const auto x = envelope(renderNote(kind, centred(a, kind), noteHz(kind), 22050, 128));
			const auto y = envelope(renderNote(kind, centred(b, kind), noteHz(kind), 22050, 128));
			double d = 0.;
			for (size_t i = 0; i < x.size(); i++) {
				d += std::abs(x[i] - y[i]);
			}
			return d;
		};
		const double whole = distance(0.f, 1.f);
		CHECK(whole > 0.);
		if (k != static_cast<int32_t>(tribe::Kind::CLAP)) { // The clap's burst count steps
			CHECK(distance(0.5f, 0.5f + 1.f / 127.f) < whole * 0.2);
		}
	}
}

TEST(Tribe, everyKitRowSoundsAndEnds) {
	for (int32_t k = 0; k < kNumTribeKits; k++) {
		for (const TribeRow& row : kTribeKits[k].rows) {
			CHECK(isTribe(row.engine));
			bool finished = false;
			const tribe::Settings s = settingsFor(row);
			const auto out = renderNote(tribeKind(row.engine), s, rowHz(row), 12 * 44100, 128, &finished);
			CHECK(peak(out) > 0.2f);
			CHECK(finished || s.knob[tribe::DECAY] >= 0.995f);
		}
	}
}

TEST(Tribe, everyVoiceSoundsThroughTheDrumSynth) {
	for (int32_t e = static_cast<int32_t>(Engine::TR_KICK); e <= static_cast<int32_t>(Engine::TR_COWBELL); e++) {
		const Engine engine = static_cast<Engine>(e);
		Patch patch;
		patch.setTribe(tribeRow(engine));
		CHECK(patch.engine() == engine);
		const DrumControls controls = controlsFromPatch(patch);
		CHECK(controls.values == tribeControlsFor(tribeRow(engine)).values);
		Voice voice;
		std::array<int32_t, 4480> out{};
		// The voice plays another engine first: TRIBE shares its memory
		Patch kik;
		kik.setCycPreset(Engine::CYC_KIK);
		voice.trigger(kik);
		voice.render(kik, DrumControls::defaultsFor(Engine::CYC_KIK), out.data(), 128, incrementForHz(100.), 1 << 30,
		             0);
		out.fill(0);
		voice.trigger(patch);
		for (int32_t i = 0; i < static_cast<int32_t>(out.size()); i += 128) {
			voice.render(patch, controls, out.data() + i, 128, incrementForHz(200.), 1 << 30, 0);
		}
		int32_t m = 0;
		for (int32_t x : out) {
			m = std::max(m, std::abs(x));
		}
		CHECK(m > (1 << 30) / 8);
	}
}

TEST(Tribe, sharedSlotsFollowTheCycles) {
	CHECK(sharedControlSlot(Engine::TR_KICK, StandardSlot::CHARACTER_A) == DrumControls::TR_MORPH);
	CHECK(sharedControlSlot(Engine::TR_HAT, StandardSlot::CHARACTER_B) == DrumControls::TR_TONE);
	CHECK(sharedControlSlot(Engine::TR_SNARE, StandardSlot::PITCH_ENV_AMOUNT) == DrumControls::TR_SWEEP);
	CHECK(sharedControlSlot(Engine::TR_CLAP, StandardSlot::DRIVE) == DrumControls::CYC_DRIVE);
	CHECK(sharedControlSlot(Engine::TR_COWBELL, StandardSlot::DECAY) == DrumControls::COMMON_DECAY);
	CHECK(Patch::isUsedBy(Patch::TR_CRUSH, Engine::TR_RIM));
	CHECK(Patch::isUsedBy(Patch::XIA_PUNCH, Engine::TR_KICK));
	CHECK_FALSE(Patch::isUsedBy(Patch::TR_CRUSH, Engine::CYC_KIK));
}
