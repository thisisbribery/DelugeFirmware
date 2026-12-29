/*
 * Copyright © 2016-2023 Synthstrom Audible Limited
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
#include "deluge/dsp/granular/GranularProcessor.h"
#include "dsp/compressor/rms_feedback.h"
#include "dsp/crusher.h"
#include "dsp/delay/delay.h"
#include "dsp/saturator.h"
#include "dsp/stereo_sample.h"
#include "hid/button.h"
#include "memory/lazy_block.h"
#include "model/fx/stutterer.h"
#include "model/mod_controllable/ModFXProcessor.h"
#include "model/mod_controllable/filters/filter_config.h"
#include "model/mod_controllable/mod_controllable.h"
#include "modulation/knob.h"
#include "modulation/lfo.h"
#include "modulation/midi/midi_knob_array.h"
#include "modulation/params/param_descriptor.h"
#include "modulation/params/param_set.h"
#include "modulation/sidechain/sidechain.h"

namespace deluge::share {
struct FxPart;
}
class Clip;
class Knob;
class MIDICable;
class ModelStack;
class ModelStackWithTimelineCounter;
class ParamManager;
class Serializer;
class Serializer;
class Deserializer;

class ModControllableAudio : public ModControllable {
public:
	ModControllableAudio();
	virtual ~ModControllableAudio();
	virtual void cloneFrom(ModControllableAudio* other);

	/// unit: Crusher::kSoundUnit for a sound, kClipUnit for a kit, audio clip or the song
	void processStutter(std::span<StereoSample> buffer, ParamManager* paramManager,
	                    float unit = deluge::dsp::Crusher::kSoundUnit);
	void processReverbSendAndVolume(std::span<StereoSample> buffer, int32_t* reverbBuffer, int32_t postFXVolume,
	                                int32_t postReverbVolume, int32_t reverbSendAmount, int32_t pan = 0,
	                                bool doAmplitudeIncrement = false);
	/// processReverbSendAndVolume(), and adding to the output, straight from mono samples nothing else has to touch.
	/// sidePan is each side's level (q30), if there's a pan; then there can't be a reverb send.
	void addMonoWithVolume(std::span<const q31_t> mono, std::span<StereoSample> output, int32_t* reverbBuffer,
	                       int32_t postFXVolume, int32_t postReverbVolume, int32_t reverbSendAmount,
	                       const int32_t* sidePan);
	void writeAttributesToFile(Serializer& writer);
	void writeTagsToFile(Serializer& writer);
	virtual Error readTagFromFile(Deserializer& reader, char const* tagName, ParamManagerForTimeline* paramManager,
	                              int32_t readAutomationUpToPos, ArpeggiatorSettings* arpSettings, Song* song);
	/// unit: deluge::dsp::Crusher::kSoundUnit for a sound, kClipUnit for a kit, audio clip or the song
	void processSRRAndBitcrushing(std::span<StereoSample> buffer, int32_t* postFXVolume, ParamManager* paramManager,
	                              float unit = deluge::dsp::Crusher::kSoundUnit);
	static void writeParamAttributesToFile(Serializer& writer, ParamManager* paramManager, bool writeAutomation,
	                                       int32_t* valuesForOverride = nullptr);
	static void writeParamTagsToFile(Serializer& writer, ParamManager* paramManager, bool writeAutomation,
	                                 int32_t* valuesForOverride = nullptr);
	static bool readParamTagFromFile(Deserializer& reader, char const* tagName, ParamManagerForTimeline* paramManager,
	                                 int32_t readAutomationUpToPos);
	static void initParams(ParamManager* paramManager);
	/// Files from before the separate delay feedback: feedback follows the amount, as it did there, until the
	/// feedback is set. Marks the feedback param with kDelayFeedbackFollowsAmount, which saves and loads like any
	/// value. Call straight after reading the amount; a saved feedback is read after it and wins.
	static void setDelayFeedbackFromOldAmount(ParamManager* paramManager, int32_t amount);
	/// The delay feedback param's value while it follows the delay amount (older files). One step above the minimum,
	/// which a knob or menu never lands on.
	static constexpr int32_t kDelayFeedbackFollowsAmount = -2147483647;
	virtual void wontBeRenderedForAWhile();
	void beginStutter(ParamManagerForTimeline* paramManager);
	void endStutter(ParamManagerForTimeline* paramManager);
	virtual ModFXType getModFXType() = 0;
	/// A name to show for a patched param instead of its usual one, or nullptr. Lets a sound that repurposes a param
	/// (like the drum synth does with osc PW and wave index) say what it actually does.
	virtual char const* getPatchedParamDisplayNameOverride(int32_t p) { return nullptr; }
	/// A Sound playing its 303 voice, whose knobs take the 303's names
	[[nodiscard]] virtual bool isTb303() const { return false; }
	virtual bool setModFXType(ModFXType newType);
	bool offerReceivedCCToLearnedParamsForClip(MIDICable& cable, uint8_t channel, uint8_t ccNumber, uint8_t value,
	                                           ModelStackWithTimelineCounter* modelStack, int32_t noteRowIndex = -1);
	bool offerReceivedCCToLearnedParamsForSong(MIDICable& cable, uint8_t channel, uint8_t ccNumber, uint8_t value,
	                                           ModelStackWithThreeMainThings* modelStackWithThreeMainThings);
	bool offerReceivedPitchBendToLearnedParams(MIDICable& cable, uint8_t channel, uint8_t data1, uint8_t data2,
	                                           ModelStackWithTimelineCounter* modelStack, int32_t noteRowIndex = -1);
	/// Learna knob to a particular parameter.
	///
	/// @param cable The source MIDI cable, or null if learning a mod knob
	virtual bool learnKnob(MIDICable* cable, ParamDescriptor paramDescriptor, uint8_t whichKnob, uint8_t modKnobMode,
	                       uint8_t midiChannel, Song* song);
	bool unlearnKnobs(ParamDescriptor paramDescriptor, Song* song);
	virtual void ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(Song* song) {} // Song may be NULL
	bool isBitcrushingEnabled(ParamManager* paramManager);
	bool isSRREnabled(ParamManager* paramManager);
	bool hasBassAdjusted(ParamManager* paramManager);
	bool hasTrebleAdjusted(ParamManager* paramManager);
	ModelStackWithAutoParam* getParamFromMIDIKnob(MIDIKnob& knob, ModelStackWithThreeMainThings* modelStack) override;

	// EQ
	int32_t bassFreq{}; // These two should eventually not be variables like this
	int32_t trebleFreq{};

	int32_t withoutTrebleL;
	int32_t bassOnlyL;
	int32_t withoutTrebleR;
	int32_t bassOnlyR;

	// Delay
	Delay delay;
	StutterConfig stutterConfig;

	bool sampleRateReductionOnLastTime;
	// What Bitcrush and Decimation sound like. New sounds get HARD; files without the setting load as CLASSIC if
	// they have either effect on (resolveLoadedCrushType), so old songs sound the same.
	deluge::dsp::CrushType crushType = deluge::dsp::CrushType::HARD;
	bool crushTypeInFile = false;
	void resolveLoadedCrushType(ParamManager* paramManager);
	// Saturation. Song doesn't use this, only sounds, kits and audio clips. The drive is the UNPATCHED_SATURATION
	// param, copied in by setSaturationDriveFromParams() before each render.
	deluge::dsp::SaturationSettings saturation;
	void setSaturationDriveFromParams(ParamManager* paramManager);
	/// The old 1..15 amount, for the CLASSIC type. Worked out with the drive, as it's read per sample.
	int32_t getLegacyClippingAmount() const { return legacyClippingAmount_; }
	int32_t legacyClippingAmount_ = 0;
	/// Drive read from a file saved before saturation was a param (-1 = none). Song::applyLoadedSaturationDrives()
	/// puts it in every param manager this was loaded with, then clears it.
	int32_t loadedSaturationDrive = -1;
	void applyLoadedSaturationDrive(ParamManager* paramManager);
	/// Saturator set up for the current settings, only recalculated when they change.
	/// unit is Saturator::kVoiceUnit for a synth voice, kClipUnit for a whole kit or audio clip.
	const deluge::dsp::Saturator& getSaturator(float unit) {
		FxState* fx = fxState_.get();
		if (fx != nullptr && saturation == fx->saturatorConfiguredFor && unit == fx->saturatorConfiguredUnit)
		    [[likely]] {
			return fx->saturator;
		}
		return configureSaturator(unit);
	}
	/// getSaturator() when the settings changed or it hasn't been made yet
	const deluge::dsp::Saturator& configureSaturator(float unit);
	/// The new crush types' state, the configured saturator and the compressor's BR-OTT: made the first time one is
	/// used, so a sound without them doesn't carry them (keeping a kit row's Sound inside a 2 KB allocation)
	struct FxState {
		deluge::dsp::Crusher::State crusher;
		deluge::dsp::Saturator saturator;
		deluge::dsp::SaturationSettings saturatorConfiguredFor{.drive = -1.f}; // forces the first configure
		float saturatorConfiguredUnit = 0.f;
		deluge::dsp::BrOtt brOtt; ///< the compressor's BR-OTT mode
	};
	deluge::memory::LazyBlock<FxState> fxState_;
	/// The state the compressor needs in BR-OTT mode (made now if needed), or nullptr in CLASSIC
	deluge::dsp::BrOtt* getBrOtt() {
		if (compressor.getMode() != deluge::dsp::CompMode::BR_OTT) {
			return nullptr;
		}
		FxState* fx = fxState_.getOrMake();
		return (fx != nullptr) ? &fx->brOtt : nullptr;
	}
	FilterMode lpfMode;
	FilterMode hpfMode;
	FilterRoute filterRoute;

	// Mod FX
	ModFXType modFXType_;
	ModFXProcessor modfx{};
	RMSFeedbackCompressor compressor;
	GranularProcessor* grainFX{nullptr};

	uint32_t lowSampleRatePos{};
	uint32_t highSampleRatePos{};
	StereoSample lastSample;
	StereoSample grabbedSample;
	StereoSample lastGrabbedSample;

	SideChain sidechain; // Song doesn't use this, despite extending this class

	deluge::fast_vector<MIDIKnob> midi_knobs;
	int32_t postReverbVolumeLastTime{};

protected:
	void processFX(std::span<StereoSample> buffer, ModFXType modFXType, int32_t modFXRate, int32_t modFXDepth,
	               const Delay::State& delayWorkingState, int32_t* postFXVolume, ParamManager* paramManager,
	               bool anySoundComingIn, q31_t reverbSendAmount, deluge::share::FxPart const* part = nullptr);
	void switchDelayPingPong();
	void switchDelayAnalog();
	void switchDelaySyncType();
	void switchDelaySyncLevel();
	void switchLPFMode();
	void switchHPFMode();
	void clearModFXMemory();

	/// What kind of unpatched parameters this ModControllable uses.
	///
	/// This should be UNPATCHED_GLOBAL for GlobalEffectable and UNPATCHED_SOUND for Sound. If a new ModControllable
	/// subclass is
	deluge::modulation::params::Kind unpatchedParamKind_;

	char const* getFilterTypeDisplayName(FilterType currentFilterType);
	char const* getFilterModeDisplayName(FilterType currentFilterType);
	char const* getLPFModeDisplayName();
	char const* getHPFModeDisplayName();
	char const* getDelayTypeDisplayName();
	char const* getDelayPingPongStatusDisplayName();
	char const* getDelaySyncTypeDisplayName();
	void getDelaySyncLevelDisplayName(char* displayName);
	char const* getSidechainDisplayName();

	void displayFilterSettings(bool on, FilterType currentFilterType);
	void displayDelaySettings(bool on);
	void displaySidechainAndReverbSettings(bool on);
	void displayOtherModKnobSettings(uint8_t whichModButton, bool on);

protected:
	// returns whether it succeeded
	bool enableGrain();
	void disableGrain();

private:
	void doEQ(bool doBass, bool doTreble, int32_t* inputL, int32_t* inputR, int32_t bassAmount, int32_t trebleAmount);
	ModelStackWithThreeMainThings* addNoteRowIndexAndStuff(ModelStackWithTimelineCounter* modelStack,
	                                                       int32_t noteRowIndex);
	void switchHPFModeWithOff();
	void switchLPFModeWithOff();

	void processGrainFX(std::span<StereoSample> buffer, int32_t modFXRate, int32_t modFXDepth, int32_t* postFXVolume,
	                    UnpatchedParamSet* unpatchedParams, bool anySoundComingIn, q31_t verbAmount);
};
