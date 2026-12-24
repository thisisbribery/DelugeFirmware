/*
 * Copyright © 2014-2023 Synthstrom Audible Limited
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

#include "model/voice/voice_unison_part_source.h"
#include "dsp/dx/dx7note.h"
#include "dsp/dx/engine.h"
#include "dsp/oscillators/bribersaw.h"
#include "dsp/oscillators/chip.h"
#include "memory/general_memory_allocator.h"
#include "model/sample/sample_cache.h"
#include "model/song/song.h"
#include "model/voice/voice.h"
#include "model/voice/voice_sample.h"
#include "playback/playback_handler.h"
#include "processing/engines/audio_engine.h"
#include "processing/engines/cpu_variant.h"
#include "processing/live/live_pitch_shifter.h"
#include "processing/source.h"
#include "storage/multi_range/multisample_range.h"

/// Kit rows on a drum engine play one voice each (Sound::noteOnPostArpeggiator), so this only ever needs one per engine
/// row sounding at once: start with enough for an 8-row kit and keep the peak, rather than 48 up front (48 KB on-chip)
using DrumVoicePool =
    deluge::memory::ObjectPool<deluge::dsp::drum_synth::Voice, deluge::memory::fast_allocator, 8, true>;

/// BRIBERSAW's saws (under half a KB each): one per BRIBERSAW source per unison part sounding. Start with enough for 16 and
/// keep the peak
using BribersawPool = deluge::memory::ObjectPool<deluge::dsp::Bribersaw, deluge::memory::fast_allocator, 16, true>;

/// CHIP's state (32 B each): one per CHIP source per unison part sounding. Start with enough for 16 and keep the peak
using ChipPool = deluge::memory::ObjectPool<deluge::dsp::Chip, deluge::memory::fast_allocator, 16, true>;

namespace {
/// RINGS' resonators: a voice's state (10 KB) and two pairs of delay lines (20 KB each), three blocks. A run of a voice
/// goes through a few KB of those, and by its next one the other voices and tracks have had the caches: from SDRAM,
/// half of what a BRINGS voice cost was waiting for that. So what the patch plays from goes on-chip while there's
/// plenty free there, and the rest in SDRAM. Freed blocks are kept for the next notes, up to a handful; the on-chip ones
/// only while BRINGS plays. rings::reset() sets a voice up from scratch.
class RingsVoicePool {
public:
	using RingsVoice = deluge::dsp::drum_synth::rings::Voice;

	static RingsVoice* acquire(const deluge::dsp::drum_synth::Patch& patch) {
		namespace ds = deluge::dsp::drum_synth;
		const auto model = static_cast<ds::rings::Model>(patch.get(ds::Patch::RINGS_MODEL));
		const bool strings = model != ds::rings::Model::MODAL && model != ds::rings::Model::FM;
		const bool four = strings && model != ds::rings::Model::STRING && patch.get(ds::Patch::RINGS_POLY) != 0;
		void* const state = states_.acquire(ds::rings::voiceSize(), true);
		if (state == nullptr) {
			return nullptr;
		}
		void* const first = lines_.acquire(ds::rings::linesSize(), strings);
		void* const second = (first != nullptr) ? lines_.acquire(ds::rings::linesSize(), four) : nullptr;
		if (second == nullptr) {
			if (first != nullptr) {
				lines_.recycle(first, false);
			}
			states_.recycle(state, false);
			return nullptr;
		}
		auto* const voice = static_cast<RingsVoice*>(state);
		ds::rings::giveLines(*voice, 0, static_cast<float*>(first));
		ds::rings::giveLines(*voice, 1, static_cast<float*>(second));
		live_++;
		return voice;
	}

	static void recycle(RingsVoice* voice) {
		live_--;
		const bool keepFast = live_ > 0;
		lines_.recycle(deluge::dsp::drum_synth::rings::linesOf(*voice, 0), keepFast);
		lines_.recycle(deluge::dsp::drum_synth::rings::linesOf(*voice, 1), keepFast);
		states_.recycle(voice, keepFast);
		if (!keepFast) {
			lines_.dropFast();
			states_.dropFast();
		}
	}

private:
	/// On-chip memory that BRINGS leaves for everything else that wants it, and what the lines leave on top of that for
	/// eight more states, which every model reads in every render
	static constexpr uint32_t kLeave = 160 * 1024;
	static constexpr uint32_t kLeaveStates = 96 * 1024;
	static constexpr uintptr_t kAlign = 32;

	[[nodiscard]] static bool isFast(const void* block) {
		const auto& region = GeneralMemoryAllocator::get().regions[MEMORY_REGION_INTERNAL];
		const auto at = reinterpret_cast<uint32_t>(block);
		return at >= region.start && at < region.end;
	}

	[[nodiscard]] static bool roomFor(uint32_t size, uint32_t leave) {
		auto& spaces = GeneralMemoryAllocator::get().regions[MEMORY_REGION_INTERNAL].emptySpaces;
		uint32_t total = 0, largest = 0;
		for (int32_t i = 0; i < spaces.getNumElements(); i++) {
			const uint32_t length = static_cast<EmptySpaceRecord*>(spaces.getElementAddress(i))->length;
			total += length;
			largest = std::max(largest, length);
		}
		return largest >= size + 64 && total >= size + leave;
	}

	/// Blocks of one size
	template <int32_t kKeep, uint32_t kLeaves>
	struct Blocks {
		std::array<void*, kKeep> free[2]; ///< Zero to begin with, as statics are. In SDRAM and on-chip
		int32_t given[2]; ///< Notes that got one in SDRAM, and on-chip, ever: for the emulator to look at
		int32_t numFree[2];

		void* acquire(uint32_t size, bool fast) {
			fast = fast && (deluge::cpu_meter::variant & deluge::cpu_meter::kRingsInSdram) == 0;
			if (fast && numFree[1] > 0) {
				given[1]++;
				return free[1][--numFree[1]];
			}
			// Cache line aligned (NEON wants 16), with the allocation's own address just below to free it by
			const uint32_t whole = size + kAlign + sizeof(void*);
			auto& allocator = GeneralMemoryAllocator::get();
			if (fast && roomFor(whole, kLeaves)) {
				if (void* raw = allocator.allocMaxSpeed(whole); raw != nullptr) {
					given[isFast(raw) ? 1 : 0]++;
					return align(raw);
				}
			}
			given[0]++;
			if (numFree[0] > 0) {
				return free[0][--numFree[0]];
			}
			void* const raw = allocator.allocLowSpeed(whole);
			return (raw != nullptr) ? align(raw) : nullptr;
		}

		void recycle(void* block, bool keepFast) {
			const int32_t kind = isFast(block) ? 1 : 0;
			if (numFree[kind] < kKeep && (kind == 0 || keepFast)) {
				free[kind][numFree[kind]++] = block;
				return;
			}
			delugeDealloc(static_cast<void**>(block)[-1]);
		}

		void dropFast() {
			while (numFree[1] > 0) {
				delugeDealloc(static_cast<void**>(free[1][--numFree[1]])[-1]);
			}
		}

		static void* align(void* raw) {
			const uintptr_t aligned =
			    (reinterpret_cast<uintptr_t>(raw) + sizeof(void*) + kAlign - 1) & ~(kAlign - 1);
			reinterpret_cast<void**>(aligned)[-1] = raw;
			return reinterpret_cast<void*>(aligned);
		}
	};
	static inline Blocks<8, kLeave> states_;
	static inline Blocks<16, kLeave + kLeaveStates> lines_;
	static inline int32_t live_ = 0;
};
} // namespace

void VoiceUnisonPartSource::fetchAhead() const {
	if (ownOsc != nullptr) {
		if (ownOscKind == kOwnOscChip) {
			__builtin_prefetch(ownOsc);
		}
		else {
			static_cast<const deluge::dsp::Bribersaw*>(ownOsc)->fetch();
		}
	}
	else if (ringsVoice != nullptr) {
		deluge::dsp::drum_synth::rings::fetch(*ringsVoice);
	}
}

void VoiceUnisonPartSource::fetchAheadMore() const {
	if (ringsVoice != nullptr) {
		deluge::dsp::drum_synth::rings::fetchMade(*ringsVoice);
	}
}

void VoiceUnisonPartSource::releaseOwnOsc() {
	if (ownOsc == nullptr) {
		return;
	}
	if (ownOscKind == kOwnOscChip) {
		ChipPool::recycle(static_cast<deluge::dsp::Chip*>(ownOsc));
	}
	else {
		BribersawPool::recycle(static_cast<deluge::dsp::Bribersaw*>(ownOsc));
	}
	ownOsc = nullptr;
}

deluge::dsp::Bribersaw* VoiceUnisonPartSource::getBribersaw() {
	if (ownOsc == nullptr || ownOscKind != kOwnOscBribersaw) {
		releaseOwnOsc();
		deluge::dsp::Bribersaw* bribersaw;
		try {
			bribersaw = BribersawPool::get().acquire().release();
		} catch (deluge::exception e) {
			return nullptr;
		}
		bribersaw->start(0xFFFFFFFF, false);
		ownOsc = bribersaw;
		ownOscKind = kOwnOscBribersaw;
	}
	return static_cast<deluge::dsp::Bribersaw*>(ownOsc);
}

deluge::dsp::Chip* VoiceUnisonPartSource::getChip() {
	if (ownOsc == nullptr || ownOscKind != kOwnOscChip) {
		releaseOwnOsc();
		deluge::dsp::Chip* chip;
		try {
			chip = ChipPool::get().acquire().release();
		} catch (deluge::exception e) {
			return nullptr;
		}
		chip->start(0xFFFFFFFF);
		ownOsc = chip;
		ownOscKind = kOwnOscChip;
	}
	return static_cast<deluge::dsp::Chip*>(ownOsc);
}

VoiceUnisonPartSource::~VoiceUnisonPartSource() {
	unassign(false);
}

bool VoiceUnisonPartSource::noteOn(Voice* voice, Source* source, VoiceSamplePlaybackGuide* guide, uint32_t samplesLate,
                                   uint32_t oscRetriggerPhase, bool resetEverything, SynthMode synthMode,
                                   uint8_t velocity) {

	if (synthMode != SynthMode::FM && source->oscType == OscType::SAMPLE) {

		if ((guide->audioFileHolder == nullptr) || (guide->audioFileHolder->audioFile == nullptr)
		    || ((Sample*)guide->audioFileHolder->audioFile)->unplayable) {
			return true; // We didn't succeed, but don't want to stop the whole Voice from sounding necessarily
		}

		if (voiceSample == nullptr) { // We might actually already have one, and just be restarting this voice
			voiceSample = AudioEngine::solicitVoiceSample();
			if (voiceSample == nullptr) [[unlikely]] {
				return false;
			}
		}
		else {
			// if we're restarting a voice we need to clear it's reasons,
			// otherwise we'll increase now but only reduce by one at note off
			// not quite thread safe - if the sample is shorter than 64k
			// an allocation before setupClustersForInitialPlay could steal it
			voiceSample->beenUnassigned(false);
		}
		voiceSample->noteOn(guide, samplesLate, voice->getPriorityRating());
		if (samplesLate != 0u) {
			return true; // We're finished in this case
		}
		if (!voiceSample->setupClusersForInitialPlay(guide, (Sample*)guide->audioFileHolder->audioFile, 0, false, 1)) {
			if (!guide->hasStartOffset) {
				return false;
			}
			// The start offset may have moved playback outside the pre-loaded region, so the first cluster may not
			// be loaded yet. Defer to the late-start mechanism, which retries each render.
			voiceSample->pendingSamplesLate = 1;
		}
		return true;
	}

	if (synthMode != SynthMode::FM
	    && (source->oscType == OscType::SAMPLE || source->oscType == OscType::INPUT_L
	        || source->oscType == OscType::INPUT_R || source->oscType == OscType::INPUT_STEREO)) {
		// oscPos = 0;
	}
	else if (synthMode != SynthMode::FM && source->oscType == OscType::DX7) [[unlikely]] {
		DxPatch* patch = source->ensureDxPatch();
		if (patch == nullptr) {
			return false;
		}
		if (dxVoice == nullptr) { // We might actually already have one, and just be restarting this voice
			// ensureDxPatch() succeeding means the engine exists
			dxVoice = getDxEngine()->solicitDxVoice();
			if (dxVoice == nullptr) {
				return false;
			}
		}

		dxVoice->init(*patch, voice->noteCodeAfterArpeggiation, velocity);
	}
	else if (synthMode != SynthMode::FM && source->oscType == OscType::DRUM_SYNTH) {
		if (drumVoice == nullptr) { // We might already have one, and just be restarting this voice
			try {
				drumVoice = DrumVoicePool::get().acquire().release();
			} catch (deluge::exception e) {
				return false;
			}
		}
		// RINGS needs its resonators too. A voice restarted on the same note keeps them ringing, as Rings does when
		// struck again; a new voice starts them from silence.
		if (deluge::dsp::drum_synth::isRings(source->drumPatch().engine())) {
			if (ringsVoice == nullptr) {
				ringsVoice = RingsVoicePool::acquire(source->drumPatch());
				if (ringsVoice == nullptr) {
					return false;
				}
			}
		}
		else if (ringsVoice != nullptr) {
			RingsVoicePool::recycle(ringsVoice);
			ringsVoice = nullptr;
		}
		drumVoice->setRings(ringsVoice);
		drumVoice->trigger(source->drumPatch());
	}
	else if (synthMode != SynthMode::FM && source->oscType == OscType::BRIBERSAW) {
		// We might already have one, and just be restarting this voice
		deluge::dsp::Bribersaw* bribersaw = getBribersaw();
		if (bribersaw == nullptr) {
			return false;
		}
		// Thinner for its whole length if the CPU is dire now (never switched mid-note)
		bribersaw->start(oscRetriggerPhase, AudioEngine::cpuDireness >= 7);
	}
	else if (synthMode != SynthMode::FM && source->oscType == OscType::CHIP) {
		deluge::dsp::Chip* chip = getChip();
		if (chip == nullptr) {
			return false;
		}
		chip->start(oscRetriggerPhase);
	}
	else {
		if (oscRetriggerPhase != 0xFFFFFFFF) {
			oscPos = getOscInitialPhaseForZero(source->oscType) + oscRetriggerPhase;
		}
	}

	if (resetEverything) {
		carrierFeedback = 0;
	}

	return true;
}

void VoiceUnisonPartSource::unassign(bool deletingSong) {
	active = false;
	if (voiceSample != nullptr) {
		voiceSample->beenUnassigned(deletingSong);
		AudioEngine::voiceSampleUnassigned(voiceSample);
		voiceSample = nullptr;
	}

	if (dxVoice != nullptr) {
		dxEngine->dxVoiceUnassigned(dxVoice);
		dxVoice = nullptr;
	}

	if (drumVoice != nullptr) {
		DrumVoicePool::recycle(drumVoice);
		drumVoice = nullptr;
	}

	if (ringsVoice != nullptr) {
		RingsVoicePool::recycle(ringsVoice);
		ringsVoice = nullptr;
	}

	releaseOwnOsc();

	if (livePitchShifter != nullptr) {
		livePitchShifter->~LivePitchShifter();
		delugeDealloc(livePitchShifter);
		livePitchShifter = nullptr;
	}
}

bool VoiceUnisonPartSource::getPitchAndSpeedParams(Source* source, VoiceSamplePlaybackGuide* guide,
                                                   uint32_t* phaseIncrement, uint32_t* timeStretchRatio,
                                                   uint32_t* noteLengthInSamples) {

	int32_t pitchAdjustNeutralValue = ((SampleHolder*)guide->audioFileHolder)->neutralPhaseIncrement;

	// If syncing...
	if (guide->sequenceSyncLengthTicks) {

		*timeStretchRatio = kMaxSampleValue;

		// That is, after converted to 44.1kHz
		uint32_t sampleLengthInSamples =
		    ((SampleHolder*)guide->audioFileHolder)->getLengthInSamplesAtSystemSampleRate(true);
		*noteLengthInSamples = (playbackHandler.getTimePerInternalTickBig() * guide->sequenceSyncLengthTicks)
		                       >> 32; // No rounding. Should be fine?

		// To stop things getting insane, limit to 32x speed
		if ((sampleLengthInSamples >> 5) > *noteLengthInSamples) {
			return false;
		}

		// If time stretch, achieve syncing that way
		if (source->sampleControls.pitchAndSpeedAreIndependent) {
			*timeStretchRatio = (uint64_t)kMaxSampleValue * (uint64_t)sampleLengthInSamples / *noteLengthInSamples;

			// And if pitch was manually adjusted too, that's fine - counteract that by adjusting the time-stretch
			// amount more
			if (*phaseIncrement != pitchAdjustNeutralValue) {
				*timeStretchRatio = ((uint64_t)*timeStretchRatio * pitchAdjustNeutralValue) / (uint32_t)*phaseIncrement;
			}

			// Or if no manual pitch adjustment...
			else {

				// If we'd only be time-stretching a tiiiny bit (1/10th of an octave either direction)...
				if (*timeStretchRatio >= 15653696 && *timeStretchRatio < 17981375) {

					// And if we're less than 7.8mS out of sync...
					int32_t numSamplesLaggingBehindSync = guide->getNumSamplesLaggingBehindSync(voiceSample);
					int32_t numSamplesDrift = std::abs(numSamplesLaggingBehindSync);

					if (numSamplesDrift < (((Sample*)guide->audioFileHolder->audioFile)->sampleRate >> 7)) {

						// We can just not time-stretch... for now
						*timeStretchRatio = kMaxSampleValue;
					}
				}
			}
		}

		// Or if pitch-stretch, achieve syncing that way
		else {

			// But first, if pitch was manually adjusted as well, counteract that by adjusting the time-stretch amount
			// more
			bool furtherPitchShifting = (*phaseIncrement != pitchAdjustNeutralValue);
			if (furtherPitchShifting) {
				*timeStretchRatio = ((uint64_t)pitchAdjustNeutralValue << 24) / (uint32_t)*phaseIncrement;
			}
			*phaseIncrement = (uint64_t)*phaseIncrement * (uint64_t)sampleLengthInSamples / *noteLengthInSamples;

			// If we're not time stretching / pitch shifting
			if (!furtherPitchShifting) {
				*phaseIncrement = guide->adjustPitchToCorrectDriftFromSync(voiceSample, *phaseIncrement);
			}
		}
	}

	// Or if no syncing...
	else {

		*timeStretchRatio = getSpeedParamForNoSyncing(source, *phaseIncrement, pitchAdjustNeutralValue);
	}

	return true;
}

// This normally only gets called from the getPitchAndSpeedParams() function, above, but occasionally we'll also call it
// from Voice::renderBasicSource() when doing a "late start" on a Sample and we need to disregard any pitch modulation,
// so send this the non-modulated phaseIncrement.
uint32_t VoiceUnisonPartSource::getSpeedParamForNoSyncing(Source* source, int32_t phaseIncrement,
                                                          int32_t pitchAdjustNeutralValue) {

	uint32_t timeStretchRatio = kMaxSampleValue;

	// If pitch and time being treated independently, then achieve this by adjusting stretch to counteract pitch
	if (source->sampleControls.pitchAndSpeedAreIndependent) {
		if (phaseIncrement != pitchAdjustNeutralValue) {
			timeStretchRatio = ((uint64_t)pitchAdjustNeutralValue << 24) / (uint32_t)phaseIncrement;
		}
	}

	// And whether or not that was the case, if there's a manual adjustment to time-stretch, apply that now
	if (source->timeStretchAmount != 0) {
		timeStretchRatio = ((uint64_t)timeStretchRatio * timeStretchAdjustTable[source->timeStretchAmount + 48]) >> 24;
	}

	return timeStretchRatio;
}
