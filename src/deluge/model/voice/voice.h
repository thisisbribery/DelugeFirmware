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

#pragma once

#include "definitions_cxx.hpp"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/filter/filter_set.h"
#include "dsp/palm.h"
#include "dsp/saturator.h"
#include "model/voice/voice_sample_playback_guide.h"
#include "model/voice/voice_unison_part.h"
#include "modulation/envelope.h"
#include "modulation/lfo.h"
#include "modulation/params/param.h"
#include "modulation/patch/patcher.h"
#include <bitset>
#include <compare>
#include <memory>

class StereoSample;
class ModelStackWithSoundFlags;
using namespace deluge;
class Voice final {
public:
	Voice(Sound& sound);
	~Voice() { setAsUnassigned(nullptr); }
	Patcher patcher;

	// Stores all oscillator positions and stuff, for each Source within each Unison too
	std::array<VoiceUnisonPart, kMaxNumVoicesUnison> unisonParts;

	// Stores overall info on each Source (basically just sample memory bounds), for the play-through associated with
	// this Voice right now.
	std::array<VoiceSamplePlaybackGuide, kNumSources> guides;

	Sound& sound; // This is a reference to the Sound that owns this Voice

	///
	/// This is just for the *local* params, specific to this Voice only
	///
	std::array<int32_t, deluge::modulation::params::LOCAL_LAST> paramFinalValues;

	// At the start of this list are local copies of the "global" ones. It's cheaper to copy them here than to pick and
	// choose where the Patcher looks for them
	std::array<int32_t, kNumPatchSources> sourceValues;

	std::bitset<kNumExpressionDimensions> expressionSourcesCurrentlySmoothing;
	std::bitset<kNumExpressionDimensions> expressionSourcesFinalValueChanged;
	std::array<int32_t, kNumExpressionDimensions> localExpressionSourceValuesBeforeSmoothing;

	std::array<Envelope, kNumEnvelopes> envelopes;
	LFO lfo2;
	LFO lfo4;

	dsp::filter::FilterSet filterSet;

	// Contains what used to be called noteCodeBeforeArpeggiation, and fromMIDIChannel
	std::array<int32_t, 2> inputCharacteristics;
	int32_t noteCodeAfterArpeggiation;

	uint32_t portaEnvelopePos;
	int32_t portaEnvelopeMaxAmplitude;

	std::array<uint32_t, 2> lastSaturationTanHWorkingValue;
	std::array<dsp::Saturator::Channel, 2> saturatorChannels;

	int32_t overallOscAmplitudeLastTime;
	std::array<int32_t, kNumSources> sourceAmplitudesLastTime;
	std::array<int32_t, kNumModulators> modulatorAmplitudeLastTime;
	std::array<uint32_t, kNumSources> sourceWaveIndexesLastTime;
	std::array<int32_t, kNumSources> lastAppliedStartOffset{};
	// Samples until a moving start offset may re-seek this source again (it reloads every reader, so not every block)
	std::array<int32_t, kNumSources> startOffsetSettleSamples{};
	static constexpr int32_t kStartOffsetFade = 64;
	std::array<bool, kNumSources> startOffsetSeekPending{};  // Fading out, to jump once silent
	std::array<int32_t, kNumSources> startOffsetFadeLevel{}; // Up to kStartOffsetFade, which is full level

	int32_t filterGainLastTime;
	bool doneFirstRender;
	bool previouslyIgnoredNoteOff;

	uint32_t orderSounded;

	int32_t overrideAmplitudeEnvelopeReleaseRate;

	// PALM's hold on this voice
	dsp::PalmDamper palm;

	// VOICE > SPREAD offset added to this voice's pan (+-1073741824 = full width), set at note-on
	int32_t spreadPan{0};

	bool justCreated{false};

	uint32_t getLocalLFOPhaseIncrement(LFO_ID lfoId, deluge::modulation::params::Local param);
	void setAsUnassigned(ModelStackWithSoundFlags* modelStack, bool deletingSong = false);
	bool render(ModelStackWithSoundFlags* modelStack, int32_t* soundBuffer, int32_t numSamples,
	            bool soundRenderingInStereo, bool applyingPanAtVoiceLevel, uint32_t sourcesChanged, bool doLPF,
	            bool doHPF, int32_t externalPitchAdjust);

	/// Where Sound::renderStraight() wants a voice: added to a mono buffer or to both sides of the output, there at the
	/// sound's volume, which goes from one to the other over the samples
	struct Straight {
		int32_t* out;
		int32_t numSamples;
		bool stereo;
		int32_t volumeFrom; ///< q27
		int32_t volumeTo;
	};
	enum class StraightResult : uint8_t {
		NO /**< and nothing done */,
		DONE,
		OVER /**< Done, and it wants unassigning */
	};
	/// render() for a kit engine that's going on with its note and has nothing between it and the output but levels.
	/// Sound::renderStraight() has seen to all that goes for the whole sound
	StraightResult renderStraight(ModelStackWithSoundFlags* modelStack, const Straight& to,
	                              int32_t externalPitchAdjust);
	void calculatePhaseIncrements(ModelStackWithSoundFlags* modelStack);
	bool sampleZoneChanged(ModelStackWithSoundFlags* modelStack, int32_t s, MarkerType markerType);
	bool noteOn(ModelStackWithSoundFlags* modelStack, int32_t newNoteCodeBeforeArpeggiation,
	            int32_t newNoteCodeAfterArpeggiation, uint8_t velocity, uint32_t newSampleSyncLength, int32_t ticksLate,
	            uint32_t samplesLate, bool resetEnvelopes, int32_t fromMIDIChannel, const int16_t* mpeValues);
	void noteOff(ModelStackWithSoundFlags* modelStack, bool allowReleaseStage = true);

	void randomizeOscPhases(const Sound& sound);
	void changeNoteCode(ModelStackWithSoundFlags* modelStack, int32_t newNoteCodeBeforeArpeggiation,
	                    int32_t newNoteCodeAfterArpeggiation, int32_t newInputMIDIChannel, const int16_t* newMPEValues);
	bool hasReleaseStage();
	void unassignStuff(bool deletingSong);
	[[nodiscard]] uint32_t getPriorityRating() const;
	/// The envelope state getPriorityRating() ranks by
	[[nodiscard]] uint32_t stateForPriority() const;
	void expressionEventImmediate(const Sound& sound, int32_t voiceLevelValue, int32_t s);
	void expressionEventSmooth(int32_t newValue, int32_t s);

	/// Release immediately with provided release rate
	/// Returns whether voice should still be left active
	bool doFastRelease(uint32_t releaseIncrement);

	/// Sets envelope to off (will interpolate through this render window).
	/// Returns whether voice should still be left active
	bool doImmediateRelease();

	/// Already fading at (or faster than) the soft-cull rate. Cull victim selection and the voice limit
	/// must treat such a voice as already gone, or it soaks up culls meant for live voices (issue #4721).
	[[nodiscard]] bool isCullFading() const {
		return envelopes[0].state >= EnvelopeStage::FAST_RELEASE
		       && envelopes[0].fastReleaseIncrement >= SOFT_CULL_INCREMENT;
	}

	bool speedUpRelease(uint32_t minFastReleaseIncrement = SOFT_CULL_INCREMENT);
	bool shouldBeDeleted() { return delete_this_voice_; }

	// This compares based on the priority of two voices
	[[nodiscard]] std::strong_ordering operator<=>(const Voice& other) const {
		return this->getPriorityRating() <=> other.getPriorityRating();
	}

private:
	// inline int32_t doFM(uint32_t *carrierPhase, uint32_t* lastShiftedPhase, uint32_t carrierPhaseIncrement, uint32_t
	// phaseShift);
	bool delete_this_voice_{false};

	void playBribersaw(const Source& source, int32_t s, VoiceUnisonPartSource& part, int32_t* oscBuffer,
	                   int32_t numSamples, bool stereoBuffer, int32_t amplitude, int32_t amplitudeIncrement,
	                   uint32_t phaseIncrement, int32_t amplitudeL, int32_t amplitudeR);
	void renderBribersaw(const Source& source, int32_t s, int32_t* oscBuffer, int32_t numSamples, bool stereoBuffer,
	                     int32_t amplitude, int32_t amplitudeIncrement, int32_t overallPitchAdjust);
	enum class PlainDrumSynth : uint8_t { NO, DONE, OVER /**< Done, and its part has finished */ };
	PlainDrumSynth playPlainDrumSynth(ParamManagerForTimeline& paramManager, int32_t* buffer, int32_t numSamples,
	                                  int32_t overallPitchAdjust, int32_t amplitude, int32_t amplitudeIncrement);
	void renderPolyModEnvelope(ParamManagerForTimeline& paramManager, int32_t numSamples);
	/// The patched pitch with that from outside (the Kit's) and the bends
	int32_t bentPitch(ParamManagerForTimeline& paramManager, int32_t externalPitchAdjust) const;
	/// With filterSet off and nothing else in the way, whether the LPF, a 24 dB ladder, is open enough to leave out
	[[nodiscard]] bool lpfIsOpen(int32_t frequency) const;
	void playSynthEngine(ParamManagerForTimeline& paramManager, int32_t s, const deluge::dsp::drum_synth::Patch& patch,
	                     deluge::dsp::drum_synth::Voice& drumVoice, int32_t* buffer, int32_t numSamples,
	                     uint32_t phaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	bool playDrumSynth(ParamManagerForTimeline& paramManager, int32_t s, VoiceUnisonPartSource& part, int32_t* buffer,
	                   int32_t numSamples, uint32_t phaseIncrement, int32_t amplitude, int32_t amplitudeIncrement);
	void renderBasicSource(Sound& sound, ParamManagerForTimeline* paramManager, int32_t s, int32_t* oscBuffer,
	                       int32_t numSamples, bool stereoBuffer, int32_t sourceAmplitude,
	                       bool* unisonPartBecameInactive, int32_t overallPitchAdjust, bool doOscSync,
	                       uint32_t* oscSyncPos, uint32_t* oscSyncPhaseIncrements, int32_t amplitudeIncrement,
	                       uint32_t* getPhaseIncrements, bool getOutAfterPhaseIncrements, int32_t waveIndexIncrement);
	static bool adjustPitch(uint32_t& phaseIncrement, int32_t adjustment);

	void renderSineWaveWithFeedback(int32_t* thisSample, int32_t numSamples, uint32_t* phase, int32_t amplitude,
	                                uint32_t phaseIncrement, int32_t feedbackAmount, int32_t* lastFeedbackValue,
	                                bool add, int32_t amplitudeIncrement);
	void renderFMWithFeedback(int32_t* thisSample, int32_t numSamples, int32_t* fmBuffer, uint32_t* phase,
	                          int32_t amplitude, uint32_t phaseIncrement, int32_t feedbackAmount,
	                          int32_t* lastFeedbackValue, int32_t amplitudeIncrement);
	void renderFMWithFeedbackAdd(int32_t* thisSample, int32_t numSamples, int32_t* fmBuffer, uint32_t* phase,
	                             int32_t amplitude, uint32_t phaseIncrement, int32_t feedbackAmount,
	                             int32_t* lastFeedbackValue, int32_t amplitudeIncrement);
	bool areAllUnisonPartsInactive(ModelStackWithSoundFlags& modelStack) const;
	void setupPorta(const Sound& sound);
	int32_t combineExpressionValues(const Sound& sound, int32_t expressionDimension) const;
	void applyStartOffsetToGuide(VoiceSamplePlaybackGuide& guide, const Source& source, int32_t startOffsetParam);
	void applySliceToGuide(VoiceSamplePlaybackGuide& guide, const Source& source, int32_t startOffsetParam,
	                       const Sound& sound);
};
