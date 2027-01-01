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
#include "dsp/drum_synth/bruno106_hpf.h"
#include "dsp/palm.h"
#include "dsp/soft_ceiling.h"
#include "dsp/tb303/open303.h"
#include "memory/lazy_block.h"
#include "model/clip/deferred_note_ons.h"
#include "model/mod_controllable/mod_controllable_audio.h"
#include "model/sample/sample_recorder.h"
#include "model/voiced.h"
#include "modulation/arpeggiator.h"
#include "modulation/knob.h"
#include "modulation/lfo.h"
#include "modulation/params/param.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include "modulation/patch/patcher.h"
#include "modulation/sidechain/sidechain.h"
#include "processing/engines/audio_engine.h"
#include "processing/sound/share_link.h"
#include "processing/source.h"
#include "util/misc.h"
#include <bitset>
#include <memory>

struct CableGroup;
class StereoSample;
class Voice;

// How VOICE > SPREAD places each new voice
enum class VoiceSpreadMode : uint8_t {
	ALTERNATE, // round robin over 8 fixed places, alternating sides, like a poly synth's voice slots
	KEY,       // low notes left, high notes right
	RANDOM,    // a new random place per note
	PING_PONG, // hard left, hard right, alternating, widening with the amount
};
constexpr int32_t kMaxVoiceStereoSpread = 50;
class Kit;
class ParamManagerForTimeline;
class TimelineCounter;
class Clip;
class GlobalEffectableForClip;
class ModelStackWithThreeMainThings;
class ModelStackWithSoundFlags;
class ModelStackWithModControllable;

#define PARAM_LPF_OFF (-1)

struct ParamLPF {
	int32_t p; // PARAM_LPF_OFF means none
	int32_t currentValue;
};

#define NUM_MOD_SOURCE_SELECTION_BUTTONS 2

/*
 * Sound can be either an Instrument or a Drum, in the form of SoundInstrument or SoundDrum respectively.
 * These classes are implemented using “multiple inheritance”, which is sacrilegious to many C++ programmers.
 * I (Rohan) consider it to be a more or less appropriate solution in this case and a few others in the Deluge codebase
 * where it’s used. It’s a little while though since I’ve sat and thought about what the alternatives could be and
 * whether anything else would be appropriate.
 *
 * Anyway, Sound (which may be named a bit too broadly) basically means a synth or sample, or any combination of the
 * two. And, to reiterate the above, it can exist as a “synth” as the melodic Output of one entire Clip(s), or as just a
 * Drum - one of the many items in a Kit, normally associated with a row of notes.
 */

/// The default volume every Sound gets from Sound::initParams(), as a user value (0-50).
constexpr int32_t kDefaultSoundVolumeUserValue = 40;
/// The depth of the VELOCITY -> LOCAL_VOLUME patch cable that Sound::setupAsSample() installs, as a user value.
constexpr int32_t kSampleDrumVelocityCableUserValue = 50;

// 303 mode's knobs. Cutoff and resonance are the LPF's; the rest sit on the FM operators' params, which 303 mode
// doesn't otherwise use, and take their grid shortcuts.
constexpr int32_t kTb303EnvModParam = deluge::modulation::params::LOCAL_MODULATOR_0_VOLUME;
constexpr int32_t kTb303DecayParam = deluge::modulation::params::LOCAL_MODULATOR_1_VOLUME;
constexpr int32_t kTb303AccentParam = deluge::modulation::params::LOCAL_CARRIER_0_FEEDBACK;
constexpr int32_t kTb303WaveformParam = deluge::modulation::params::LOCAL_CARRIER_1_FEEDBACK;
constexpr int32_t kTb303SlideParam = deluge::modulation::params::LOCAL_MODULATOR_0_FEEDBACK;
// Added in v1.11. Drive starts at 0 on the param's default (its minimum); amp decay at the knob's centre, Open303's own
// 1230 ms, which an osc 1 wavetable position left at its default gives older 303 sounds.
constexpr int32_t kTb303DriveParam = deluge::modulation::params::LOCAL_MODULATOR_1_FEEDBACK;
constexpr int32_t kTb303AmpDecayParam = deluge::modulation::params::LOCAL_OSC_A_WAVE_INDEX;
// Ranges, in Hz and ms. Cutoff is the 303 panel's.
constexpr float kTb303CutoffMin = 314.f;
constexpr float kTb303CutoffMax = 2394.f;
// Decay sets how much of the filter envelope is left at the end of a 16th at 130 bpm: 3% at the bottom (about 30 ms)
// to 96% at the top (about 2.8 s), so it changes a pattern evenly across the knob. On the 303 panel's exponential
// 200 to 2000 ms, everything from the middle up sounded the same on 16ths.
constexpr float kTb303DecayNote = 115.f;
constexpr float kTb303DecayLeftMin = 0.03f;
constexpr float kTb303DecayLeftMax = 0.96f;
constexpr float kTb303SlideMin = 10.f;
constexpr float kTb303SlideMax = 300.f;
constexpr float kTb303AmpDecayMin = 60.f;
constexpr float kTb303AmpDecayMid = 1230.f;
// Added in v1.51, the Devil Fish's extra knobs, on oscillator params a 303 doesn't otherwise use. Each one's param
// default is the stock 303, so sounds saved before them sound the same: ACC DECAY, TRACKING and FILTER FM sit at their
// centre, SOFT ATTACK at its bottom.
constexpr int32_t kTb303AccentDecayParam = deluge::modulation::params::LOCAL_OSC_B_WAVE_INDEX;
constexpr int32_t kTb303SoftAttackParam = deluge::modulation::params::LOCAL_NOISE_VOLUME;
constexpr int32_t kTb303TrackingParam = deluge::modulation::params::LOCAL_OSC_A_PHASE_WIDTH;
constexpr int32_t kTb303FilterFmParam = deluge::modulation::params::LOCAL_OSC_B_PHASE_WIDTH;
// The Devil Fish range's cutoff knob, in Hz: lower than the 303's, and up to 5 kHz
constexpr float kTb303FishCutoffMin = 100.f;
// 303 V2: an accented note's filter decay with ACC DECAY centred, and a fresh one's slide, in ms
constexpr float kTb303V2AccentDecay = 71.f;
constexpr float kTb303V2Slide = 22.f;
constexpr float kTb303FishCutoffMax = 5000.f;

class Sound : public ModControllableAudio, public virtual Voiced {
public:
	using ActiveVoice = AudioEngine::VoicePool::pointer_type;

	Sound();
	~Sound() override {
		deluge::share::forget(this);
		DeferredNoteOns::forgetSound(this);
		std::erase(AudioEngine::sounds, this);
	}

	Patcher patcher;

	ParamLPF paramLPF{};

	Source sources[kNumSources];

	// This is for the *global* params only, and begins with FIRST_GLOBAL_PARAM, so subtract that from your p value
	// before accessing this array!
	std::array<int32_t, deluge::modulation::params::kNumParams - deluge::modulation::params::FIRST_GLOBAL>
	    paramFinalValues{};
	std::array<int32_t, util::to_underlying(kFirstLocalSource)> globalSourceValues{};

	uint32_t sourcesChanged{}; // Applies from first source up to FIRST_UNCHANGEABLE_SOURCE

	LFO globalLFO1;
	LFO globalLFO3;
	LFOConfig lfoConfig[LFO_COUNT];

	bool invertReversed{}; // Used by the arpeggiator to invert the reverse flag just for the current voice

	// December 3, 2024
	// @todo
	// Commit 6534979986d465a0acf01018e066e1d7ca1d170e
	// From PR #2004 (LFO: cleanups in preparation for LFO2 sync support)
	// (https://github.com/SynthstromAudible/DelugeFirmware/pull/2004)
	// Removed four uint8_t lfo variables from this section and replaced them with the LFOConfig
	// definition above. This unknowingly introduced a "release" bug which changed the sound of the
	// Deluge synth engine compared to 1.1 as reported in issue #2660:
	// (https://github.com/SynthstromAudible/DelugeFirmware/issues/2660)
	// As a solution modKnobs is aligned to 8 bytes. I don't know why this fixes the problem but it seems to work even
	// with other changes to the class. We think the issue relates to the use of "offsetof" in the
	// param and patcher system (related to the paramFinalValues / globalSourceValues definitions above)

	alignas(8) ModKnob modKnobs[kNumModButtons][kNumPhysicalModKnobs];

	int32_t sideChainSendLevel = 0;
	static constexpr int32_t kSideChainSendFull = 2147483647;

	PolyphonyMode polyphonic = PolyphonyMode::POLY;
	uint8_t maxVoiceCount = 8;

	int16_t transpose = 0;
	int8_t cents = 0;
	PhaseIncrementFineTuner fineTuner;

	uint8_t numUnison = 1;
	int8_t unisonDetune = 8;
	uint8_t unisonStereoSpread = 0;

	// Bribes VOICE > SPREAD: each new poly voice gets its own place in the stereo field at note-on,
	// like a poly synth's voice pan spread. 0 = off (everything stays on the pan knob).
	uint8_t voiceStereoSpread = 0;
	VoiceSpreadMode voiceSpreadMode = VoiceSpreadMode::ALTERNATE;
	uint8_t voiceSpreadCounter = 0;
	/// Whether this sound plays several notes at once, so SPREAD has voices to place: POLY, or AUTO on a synth track
	/// (which plays chords too; a kit row's AUTO is one hit after another)
	[[nodiscard]] bool canSpreadVoices() const {
		return synthMode != SynthMode::TB303
		       && (polyphonic == PolyphonyMode::POLY || (polyphonic == PolyphonyMode::AUTO && !isDrum()));
	}
	[[nodiscard]] bool voiceSpreadActive() const { return voiceStereoSpread != 0 && canSpreadVoices(); }
	int32_t nextVoiceSpreadPan(int32_t noteCode);

	/// PALM's switch, the sound's own (its amount is a param, each clip's). Off until asked for: turned down in its
	/// menu, a knob learned to it, or a knob or automation that has it turned down
	bool palmOn = false;
	/// PALM as the voices are to take it: open while it's off
	[[nodiscard]] int32_t palmParam(ParamManagerForTimeline& paramManager) const;
	/// A change to a sound's PALM param by hand: below the top, it wants PALM on
	static void palmChanged(ModelStackWithAutoParam const* modelStack, int32_t value);
	/// Synths only: a kit row hasn't got PALM. (The 303 has its own, inside: see Open303)
	[[nodiscard]] bool hasPalm() const { return !isDrum(); }
	/// Whether its voices need PALM, on or not at the top: then no other machine can play them (share_link.h)
	[[nodiscard]] bool palmInUse() const { return palmOn && hasPalm(); }
	deluge::dsp::PalmRoute palmRoute = deluge::dsp::PalmRoute::UNDECIDED;
	/// Settles palmRoute, from the first voice PALM bites on. `lpfIsOut`: that voice does without its LPF
	void choosePalmRoute(bool lpfIsOut, bool midNote);

	// For sending MIDI notes for SoundDrums
	uint8_t outputMidiChannel = MIDI_CHANNEL_NONE;
	uint8_t outputMidiNoteForDrum = MIDI_NOTE_NONE;

	int16_t modulatorTranspose[kNumModulators] = {0, -12};
	int8_t modulatorCents[kNumModulators] = {0, 0};

	PhaseIncrementFineTuner modulatorTransposers[kNumModulators];

	PhaseIncrementFineTuner unisonDetuners[kMaxNumVoicesUnison];
	int32_t unisonPan[kMaxNumVoicesUnison]{};

	SynthMode synthMode = SynthMode::SUBTRACTIVE;
	bool modulator1ToModulator0 = false;
	/// Its place on the FM-1 or the computer, 0 none. share_link.cpp's: nothing else writes it
	uint8_t sharePlace = 0;

	int32_t volumeNeutralValueForUnison{0};

	int32_t lastNoteCode = std::numeric_limits<int32_t>::min();

	bool oscillatorSync = false;

	VoicePriority voicePriority = VoicePriority::MEDIUM;

	bool skippingRendering = true;

	std::bitset<kNumExpressionDimensions> expressionSourcesChangedAtSynthLevel{0};

	// I really didn't want to store these here, since they're stored in the ParamManager, but.... complications! Always
	// 0 for Drums - that was part of the problem - a Drum's main ParamManager's expression data has been sent to the
	// "polyphonic" bit, and we don't want it to get referred to twice. These get manually refreshed in setActiveClip().
	std::array<int32_t, kNumExpressionDimensions> monophonicExpressionValues{};

	std::array<uint32_t, kNumSources> oscRetriggerPhase{}; // 4294967295 means "off"
	std::array<uint32_t, kNumModulators> modulatorRetriggerPhase{};

	uint32_t timeStartedSkippingRenderingModFX{0};
	uint32_t timeStartedSkippingRenderingLFO{0};
	uint32_t timeStartedSkippingRenderingArp{0};
	uint32_t startSkippingRenderingAtTime = 0; // Valid when not 0. Allows a wait-time before render skipping starts,
	                                           // for if mod fx are on

	virtual ArpeggiatorSettings* getArpSettings(InstrumentClip* clip = nullptr) = 0;
	virtual void setSkippingRendering(bool newSkipping);

	ModFXType getModFXType() override;
	char const* getPatchedParamDisplayNameOverride(int32_t p) override;
	bool setModFXType(ModFXType newType) final;

	void patchedParamPresetValueChanged(uint8_t p, ModelStackWithSoundFlags* modelStack, int32_t oldValue,
	                                    int32_t newValue);
	void render(ModelStackWithThreeMainThings* modelStack, std::span<StereoSample> output, int32_t* reverbBuffer,
	            int32_t sideChainHitPending, int32_t reverbAmountAdjust = 134217728,
	            bool shouldLimitDelayFeedback = false, int32_t pitchAdjust = kMaxSampleValue,
	            SampleRecorder* recorder = nullptr);

	void ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(Song* song) final; // Song may be NULL
	void ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(ModelStackWithThreeMainThings* modelStack);
	void ensureInaccessibleParamPresetValuesWithoutKnobsAreZeroWithMinimalDetails(ParamManager* paramManager);
	void ensureParamPresetValueWithoutKnobIsZero(ModelStackWithAutoParam* modelStack);
	void ensureParamPresetValueWithoutKnobIsZeroWithMinimalDetails(ParamManager* paramManager, int32_t p);

	PatchCableAcceptance maySourcePatchToParam(PatchSource s, uint8_t p, ParamManager* paramManager);

	void resyncGlobalLFOs(bool reset_state = false);

	int8_t getKnobPos(uint8_t p, ParamManagerForTimeline* paramManager, uint32_t timePos, TimelineCounter* counter);
	int32_t getKnobPosBig(int32_t p, ParamManagerForTimeline* paramManager, uint32_t timePos, TimelineCounter* counter);
	bool learnKnob(MIDICable* cable, ParamDescriptor paramDescriptor, uint8_t whichKnob, uint8_t modKnobMode,
	               uint8_t midiChannel, Song* song) final;

	bool hasFilters();
	bool mayGoStraightFromMono(ParamManager* paramManager, bool delayOn, bool recording, bool panning);
	/// The rest of render(), once the global patching is done, for a sound of mono voices with nothing on after them
	/// but its volume, and a pan or reverb send. False, and nothing done, if that's not what it is
	bool renderStraight(ModelStackWithSoundFlags* modelStack, std::span<StereoSample> output, int32_t* reverbBuffer,
	                    int32_t reverbSendAmount, int32_t pitchAdjust);
	/// Whether the voices need their filters: they may be there but wide open
	struct FiltersNeeded {
		bool lpf;
		bool hpf;
	};
	FiltersNeeded filtersNeeded(ParamManagerForTimeline& paramManager);
	/// BRUNO106's HPF slider as it is now, FLAT on any other engine
	[[nodiscard]] deluge::dsp::drum_synth::bruno106::Hpf brunoHpfNow(ParamManager* paramManager) const {
		const bool isBruno = sources[0].oscType == OscType::DRUM_SYNTH
		                     && deluge::dsp::drum_synth::isBruno106(sources[0].drumPatch().engine());
		return isBruno ? brunoHpfSetting(paramManager) : deluge::dsp::drum_synth::bruno106::Hpf::FLAT;
	}
	[[nodiscard]] deluge::dsp::drum_synth::bruno106::Hpf brunoHpfSetting(ParamManager* paramManager) const;
	/// Whether it's one of the analogue Bribe engines, which are rounded off before they'd clip the codec
	[[nodiscard]] bool hasCeiling() const;
	/// The rest of render(), after the voices, for one that the FM-1 does effects of (share_link.h FxPart)
	void renderApart(ModelStackWithSoundFlags* modelStack, deluge::share::FxPart const& part,
	                 std::span<StereoSample> output, int32_t* reverbBuffer, int32_t reverbSendAmount,
	                 Delay::State const& delayWorkingState, bool heardHere, SampleRecorder* recorder);

	void sampleZoneChanged(MarkerType markerType, int32_t s, ModelStackWithSoundFlags* modelStack);
	void setNumUnison(int32_t newNum, ModelStackWithSoundFlags* modelStack);
	void setUnisonDetune(int32_t newAmount, ModelStackWithSoundFlags* modelStack);
	void setUnisonStereoSpread(int32_t newAmount);
	void setModulatorTranspose(int32_t m, int32_t value, ModelStackWithSoundFlags* modelStack);
	void setModulatorCents(int32_t m, int32_t value, ModelStackWithSoundFlags* modelStack);
	Error readFromFile(Deserializer& reader, ModelStackWithModControllable* modelStack, int32_t readAutomationUpToPos,
	                   ArpeggiatorSettings* arpSettings);
	void writeToFile(Serializer& writer, bool savingSong, ParamManager* paramManager, ArpeggiatorSettings* arpSettings,
	                 const char* pathAttribute = NULL);

	void voiceUnassigned(ModelStackWithSoundFlags* modelStack);
	bool isSourceActiveCurrently(int32_t s, ParamManagerForTimeline* paramManager);
	bool isSourceActiveEverDisregardingMissingSample(int32_t s, ParamManager* paramManager);
	bool isSourceActiveEver(int32_t s, ParamManager* paramManager);
	bool isNoiseActiveEver(ParamManagerForTimeline* paramManager);
	void noteOn(ModelStackWithThreeMainThings* modelStack, ArpeggiatorBase* arpeggiator, int32_t noteCode,
	            int16_t const* mpeValues, uint32_t sampleSyncLength = 0, int32_t ticksLate = 0,
	            uint32_t samplesLate = 0, int32_t velocity = 64, int32_t fromMIDIChannel = 16);
	void noteOff(ModelStackWithThreeMainThings* modelStack, ArpeggiatorBase* arpeggiator, int32_t noteCode);
	void allNotesOff(ModelStackWithThreeMainThings* modelStack, ArpeggiatorBase* arpeggiator);

	void noteOffPostArpeggiator(ModelStackWithSoundFlags* modelStack, int32_t noteCode = -32768);
	void noteOnPostArpeggiator(ModelStackWithSoundFlags* modelStack, int32_t newNoteCodeBeforeArpeggiation,
	                           int32_t newNoteCodeAfterArpeggiation, int32_t velocity, int16_t const* mpeValues,
	                           uint32_t sampleSyncLength, int32_t ticksLate, uint32_t samplesLate,
	                           int32_t fromMIDIChannel = 16);
	void polyphonicExpressionEventOnChannelOrNote(int32_t newValue, int32_t expressionDimension,
	                                              int32_t channelOrNoteNumber,
	                                              MIDICharacteristic whichCharacteristic) override;

	int16_t getMaxOscTranspose(InstrumentClip* clip);
	int16_t getMinOscTranspose();
	void setSynthMode(SynthMode value, Song* song);
	[[nodiscard]] SynthMode getSynthMode() const { return synthMode; }

	[[nodiscard]] virtual bool isDrum() const { return false; }
	/// Kit gate out (SoundDrum): a note of this sound began / ended after the arpeggiator
	virtual void gateOutNoteOn(ModelStackWithSoundFlags* modelStack) {}
	virtual void gateOutNoteOff(bool force) {}
	void setupAsSample(ParamManagerForTimeline* paramManager);
	/// A kit row on an LXR voice from preset, or, given a Cyc engine, on that engine at the note as the Cycles plays
	/// it, or given a GIN kit sound (or Engine::GIN for the default one), on GIN tuned to that sound, as it sits on
	/// ginRow of its kit
	/// tribe: a TRIBE kit row to set up as, in place of the engine's own starting point
	void setupAsDrumSynth(ParamManagerForTimeline* paramManager, deluge::dsp::drum_synth::Preset preset,
	                      deluge::dsp::drum_synth::Engine cycEngine = deluge::dsp::drum_synth::Engine::NUM_ENGINES,
	                      const deluge::dsp::drum_synth::gin::KitSound* ginSound = nullptr,
	                      deluge::dsp::drum_synth::gin::KitRow ginRow = deluge::dsp::drum_synth::gin::KICK,
	                      const deluge::dsp::drum_synth::TribeRow* tribe = nullptr);
	/// A preset just loaded from a file: a kick drum synth (Cyc Kik, ULTRAKIK, or an LXR drum or GIN sound named as a
	/// kick) sends full to the sidechain
	void sendKickToSidechain(char const* name);
	/// The gold knobs every drum synth engine shares, laid out like the Cycles': attack / release = drive / decay, mod
	/// rate / depth = the sweep's speed and depth, Custom 2 / Custom 3 = two voicing settings. Any other engine value
	/// puts the Deluge's defaults back.
	void setDrumSynthKnobs(deluge::dsp::drum_synth::Engine engine);
	/// The 303's gold knobs, in the drum synth layout: attack / release = drive / amp decay, mod rate / depth = filter
	/// envelope decay / env mod, portamento = slide, Custom 2 / Custom 3 = accent / waveform. false puts back the
	/// Deluge's defaults wherever a 303 knob is.
	void setTb303Knobs(bool tb303);
	void recalculateAllVoicePhaseIncrements(ModelStackWithSoundFlags* modelStack);
	void set_cents(int8_t new_cents);
	Error loadAllAudioFiles(bool mayActuallyReadFiles);
	bool envelopeHasSustainCurrently(int32_t e, ParamManagerForTimeline* paramManager);
	bool envelopeHasSustainEver(int32_t e, ParamManagerForTimeline* paramManager);
	bool renderingOscillatorSyncCurrently(ParamManagerForTimeline* paramManager);
	bool renderingOscillatorSyncEver(ParamManager* paramManager);
	void setupAsBlankSynth(ParamManager* paramManager, bool is_dx = false);
	void setupAsDefaultSynth(ParamManager* paramManager);
	void modButtonAction(uint8_t whichModButton, bool on, ParamManagerForTimeline* paramManager) final;
	/// True when a sample source is in CHOP (PITCH/SPEED pressed twice then opens Chop length)
	[[nodiscard]] bool isChopSelected() const;
	bool modEncoderButtonAction(uint8_t whichModEncoder, bool on, ModelStackWithThreeMainThings* modelStack) final;
	static void writeParamsToFile(Serializer& writer, ParamManager* paramManager, bool writeAutomation);
	static void readParamsFromFile(Deserializer& reader, ParamManagerForTimeline* paramManager,
	                               int32_t readAutomationUpToPos);
	static bool readParamTagFromFile(Deserializer& reader, char const* tagName, ParamManagerForTimeline* paramManager,
	                                 int32_t readAutomationUpToPos);
	static void initParams(ParamManager* paramManager);
	static Error createParamManagerForLoading(ParamManagerForTimeline* paramManager);
	int32_t hasAnyTimeStretchSyncing(ParamManagerForTimeline* paramManager, bool getSampleLength = false,
	                                 int32_t note = 0);
	int32_t hasCutOrLoopModeSamples(ParamManagerForTimeline* paramManager, int32_t note, bool* anyLooping = nullptr);
	bool hasCutModeSamples(ParamManagerForTimeline* paramManager);
	bool allowsVeryLateNoteStart(InstrumentClip* clip, ParamManagerForTimeline* paramManager);
	void fastReleaseAllVoices(ModelStackWithSoundFlags* modelStack);
	void recalculatePatchingToParam(uint8_t p, ParamManagerForTimeline* paramManager);
	void doneReadingFromFile();
	virtual void setupPatchingForAllParamManagers(Song* song) {}
	void compensateVolumeForResonance(ModelStackWithThreeMainThings* modelStack);
	// void channelAftertouchReceivedFromInputMIDIChannel(int32_t newValue);
	ModelStackWithAutoParam* getParamFromModEncoder(int32_t whichModEncoder, ModelStackWithThreeMainThings* modelStack,
	                                                bool allowCreation = true) final;
	void reassessRenderSkippingStatus(ModelStackWithSoundFlags* modelStack, bool shouldJustCutModFX = false);
	void getThingWithMostReverb(Sound** soundWithMostReverb, ParamManager** paramManagerWithMostReverb,
	                            GlobalEffectableForClip** globalEffectableWithMostReverb,
	                            int32_t* highestReverbAmountFound, ParamManagerForTimeline* paramManager);
	virtual bool readTagFromFile(Deserializer& reader, char const* tagName) = 0;
	void detachSourcesFromAudioFiles();

	// Yup, inlining this helped a tiny bit.
	[[gnu::always_inline]] int32_t getSmoothedPatchedParamValue(int32_t p, ParamManager& paramManager) const {
		if (paramLPF.p == p) {
			return paramLPF.currentValue;
		}
		return paramManager.getPatchedParamSet()->getValue(p);
	}
	[[gnu::always_inline]] int32_t getSmoothedPatchedParamValue(int32_t p, PatchedParamSet& patched) const {
		return (paramLPF.p == p) ? paramLPF.currentValue : patched.getValue(p);
	}

	void notifyValueChangeViaLPF(int32_t p, bool shouldDoParamLPF, ModelStackWithThreeMainThings const* modelStack,
	                             int32_t oldValue, int32_t newValue, bool fromAutomation);
	void deleteMultiRange(int32_t s, int32_t r);
	void wontBeRenderedForAWhile() override;
	ModelStackWithAutoParam* getParamFromMIDIKnob(MIDIKnob& knob, ModelStackWithThreeMainThings* modelStack) final;
	virtual ArpeggiatorBase* getArp() = 0;
	void possiblySetupDefaultExpressionPatching(ParamManager* paramManager);
	/// A drum synth sound saved before its drive and decay controls existed gets them at neutral
	void resetOldDrumSynthControls(ParamManager* paramManager);

	int32_t getShiftAmountForSaturation() const {
		int32_t legacy = getLegacyClippingAmount();
		return (legacy >= 2) ? (legacy - 2) : 0;
	}

	///	Classic saturation only. Drive must be greater than 0! Check before calling
	/// Shift amount is givben by getShiftAmountForSaturation
	[[gnu::always_inline]] void saturate(int32_t* data, uint32_t* workingValue, int32_t shiftAmount) {
		// Clipping
		//*data = getTanHUnknown(*data, 5 + clippingAmount) << (shiftAmount);
		*data = getTanHAntialiased(*data, workingValue, 5 + getLegacyClippingAmount()) << (shiftAmount);
	}
	uint32_t getSyncedLFOPhaseIncrement(const LFOConfig& config);

	/// @brief Does this sound have any active voices? A 303 counts while it sounds.
	[[nodiscard]] bool hasActiveVoices() const override { return !voices_.empty() || tb303Sounding(); }

	// 303 mode: one mono Open303 voice, played from this sound's knobs, in place of the Deluge's voices

	[[nodiscard]] bool isTb303() const override { return synthMode == SynthMode::TB303; }
	[[nodiscard]] bool tb303Sounding() const { return tb303_ && tb303_->isSounding(); }
	[[nodiscard]] bool tb303NoteHeld(int32_t noteCode) const { return tb303_ && tb303_->isNoteHeld(noteCode); }
	/// Makes the 303 voice and its wavetables. Call from outside the audio routine. False if out of memory.
	bool ensureTb303();
	/// Its transpose and any scene's tuning, in semitones
	[[nodiscard]] float tb303Pitch(ParamManagerForTimeline* paramManager);
	/// Sets this sound's 303 knobs, and the gold knobs, to a starting acid sound
	void setupTb303Defaults(ParamManager* paramManager);
	// The TB-303 ladder model, Open303's plain 18 dB lowpass, or the ladder with dirt. Every 303 starts on DIRT,
	// including ones saved before it.
	deluge::dsp::tb303::FilterMode tb303FilterMode = deluge::dsp::tb303::FilterMode::DIRT;
	// The Devil Fish's switches. Each default is the stock 303, which a file without them gets.
	deluge::dsp::tb303::Muffler tb303Muffler = deluge::dsp::tb303::Muffler::OFF;
	deluge::dsp::tb303::SweepSpeed tb303Sweep = deluge::dsp::tb303::SweepSpeed::NORMAL;
	bool tb303AccentSweep = true;
	bool tb303HiReso = false;
	bool tb303FishRange = false;
	// How many times over the 303 runs per output sample: 4 (Open303's, and every 303 saved before), 2 or 1
	uint8_t tb303Oversampling = 2;
	/// 303 V2: the same knobs and switches on the engine's second voice. Set it with setTb303V2(), which makes what it
	/// needs, before the synth mode if it isn't a 303 yet.
	bool tb303V2 = false;
	/// Call from outside the audio routine
	void setTb303V2(bool v2);
	/// The Devil Fish's 303 params, put back to their defaults (leaving 303 mode, so a soft attack doesn't become
	/// noise)
	static void clearTb303FishParams(ParamManager* paramManager);

	/// @brief Get the number of active voices
	[[nodiscard]] size_t numActiveVoices() const { return voices_.size(); }

	/// @brief Immediately ends all active voices
	void killAllVoices() override;

	/// @brief Get the voice with the lowest priority
	/// @return The voice with the lowest priority
	[[nodiscard]] const ActiveVoice& getLowestPriorityVoice() const;

	/// @brief Get the voices for this sound
	[[nodiscard]] const deluge::fast_vector<ActiveVoice>& voices() const { return voices_; }

	/// @brief Releases a given voice from the Sound
	/// @param voice The voice to release
	/// @param modelStack The model stack to use for the release
	/// @param erase Whether to erase the voice from the list of active voices (default: true)
	void freeActiveVoice(const ActiveVoice& voice, ModelStackWithSoundFlags* modelStack = nullptr, bool erase = true);

	// Voiced overrides
	bool anyNoteIsOn() override;
	bool allowNoteTails(ModelStackWithSoundFlags* modelStack, bool disregardSampleLoop = false) override;
	void prepareForHibernation() override;
	/// Start (or queue, see DeferredNoteOns) the voices for the note-ons an arpeggiator returned
	void startArpNoteOns(ModelStackWithSoundFlags* modelStack, ArpReturnInstruction const& instruction);

	virtual const char* getName() { return nullptr; }

private:
	/// State only the 303 and BRUNO106 use, made the first time one renders, so it isn't in every sound (keeping a kit
	/// row's Sound inside a 2 KB allocation)
	struct EngineFxState {
		deluge::dsp::drum_synth::bruno106::HpfState brunoHpf; ///< BRUNO106's HPF slider, on the summed voices
		// The 303's saturation state, as each voice keeps its own
		deluge::dsp::Saturator::Channel tb303Saturation{};
		uint32_t tb303ClassicSaturation = 2147483648u;
		/// The 303's knob mapping (its powf, logf and exp2f), kept from the last render with the knob values it came
		/// from, so a buffer with those knobs still skips it
		struct Tb303Mapping {
			int32_t cutoffKnob, decayKnob, accentDecayKnob, slideKnob, ampDecayKnob, softAttackKnob;
			float cutoff, decay, accentDecay, slideTime, ampDecay, ampSustain, softAttack;
			bool fishRange;
			bool v2;
			bool valid = false;
		} tb303Mapping;
		/// The soft ceiling on the analogue Bribe engines (dsp/soft_ceiling.h), and on what their compressor puts back
		deluge::dsp::soft_ceiling::Limiter ceiling, compressedCeiling;
	};
	deluge::memory::LazyBlock<EngineFxState> engineFx_;
	/// PALM's filter on the summed voices, made the first time it's needed
	deluge::memory::LazyBlock<deluge::dsp::PalmTone> palmTone_;
	/// PALM on the summed voices, mono or stereo, if that's where it is
	template <typename Sample>
	void processPalm(std::span<Sample> voices, ParamManagerForTimeline& paramManager);
	uint32_t getGlobalLFOPhaseIncrement(LFO_ID lfoId, deluge::modulation::params::Global param);
	void recalculateFineTuner();
	void recalculateModulatorTransposer(uint8_t m, ModelStackWithSoundFlags* modelStack);
	void setupUnisonDetuners(ModelStackWithSoundFlags* modelStack);
	void setupUnisonStereoSpread();
	void calculateEffectiveVolume();
	void ensureKnobReferencesCorrectVolume(Knob& knob);
	Error readTagFromFileOrError(Deserializer& reader, char const* tagName, ParamManagerForTimeline* paramManager,
	                             int32_t readAutomationUpToPos, ArpeggiatorSettings* arpSettings, Song* song);

	void writeSourceToFile(Serializer& writer, int32_t s, char const* tagName);
	Error readSourceFromFile(Deserializer& reader, int32_t s, ParamManagerForTimeline* paramManager,
	                         int32_t readAutomationUpToPos);
	void stopSkippingRendering(ArpeggiatorSettings* arpSettings);
	void startSkippingRendering(ModelStackWithSoundFlags* modelStack);
	void getArpBackInTimeAfterSkippingRendering(ArpeggiatorSettings* arpSettings);
	void doParamLPF(int32_t numSamples, ModelStackWithSoundFlags* modelStack);
	void stopParamLPF(ModelStackWithSoundFlags* modelStack);

	bool renderingVoicesInStereo(ModelStackWithSoundFlags* modelStack);
	void setupDefaultExpressionPatching(ParamManager* paramManager);
	void pushSwitchActionOnEncoderForParam(int32_t p, bool on, ModelStackWithThreeMainThings* modelStack);
	ModelStackWithAutoParam* getParamFromModEncoderDeeper(int32_t whichModEncoder,
	                                                      ModelStackWithThreeMainThings* modelStack,
	                                                      bool allowCreation = true);

	/// @brief the list of active voices for this sound
	// O(n) lookup is fine when most of the time we're iterating over all voices anyways.
	// Went with a vector instead of a list so that we don't need to always allocate if
	// we're constantly cycling between a minimum and maximum number of voices.
	deluge::fast_vector<ActiveVoice> voices_;

	std::unique_ptr<deluge::dsp::tb303::Open303> tb303_;
	void renderTb303(ParamManagerForTimeline* paramManager, std::span<q31_t> buffer);
	/// The sound's saturation on an engine that renders mono in place of the voices, where each voice gets it
	void saturateEngine(std::span<q31_t> buffer);
	void updateTb303Controls(PatchedParamSet* patchedParams, int32_t sceneShift);

	/// @brief Acquire a voice for use by a note
	/// Internally this will either acquire a new voice or steal an existing one
	/// @return The acquired voice
	const ActiveVoice& acquireVoice() noexcept(false); // throws an exception if no memory is available

	/// @brief Check if a voice exists in the list of active voices
	void checkVoiceExists(const ActiveVoice& voice, const char* error) const;

	/// @brief Steals a currently-in-use voice for use by another note
	/// @return The stolen voice
	const ActiveVoice& stealOneActiveVoice();

	/// @brief Force a voice to release very quickly - will be almost instant but click-free
	void terminateOneActiveVoice();

	/// @brief Force a voice to release, or speed up its release if it's already releasing
	void forceReleaseOneActiveVoice();
};

namespace deluge::share {
inline bool active(Sound const* sound) {
	return sound->sharePlace != 0 && activeSlow(sound);
}
inline bool sounding(Sound const* sound) {
	return sound->sharePlace != 0 && soundingSlow(sound);
}
inline void moved(Sound const* sound) {
	if (sound->sharePlace != 0) [[unlikely]] {
		steady[sound->sharePlace - 1] = false;
	}
}
inline void forget(Sound const* sound) {
	if (sound->sharePlace != 0) [[unlikely]] {
		forgetSlow(sound);
	}
}
} // namespace deluge::share
