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
#include "model/drum/drum.h"
#include "modulation/arpeggiator.h"
#include "processing/sound/sound.h"
#include "util/d_string.h"

class ModelStackWithTimelineCounter;

class SoundDrum final : public Sound, public Drum {
public:
	String path;
	bool nameIsDiscardable = false;
	/// The preset kit (SHIFT + KIT) this row was made by, or NONE for a row added any other way. Saved with the row.
	deluge::dsp::drum_synth::PresetKit presetKit = deluge::dsp::drum_synth::PresetKit::NONE;

	/// Kit gate out, which gate this row fires: GATE_BY_ROW (rows 1-4 = gates 1-4), GATE_OFF, or 2-5 = gates 1-4.
	/// Saved with the row.
	static constexpr uint8_t GATE_BY_ROW = 0;
	static constexpr uint8_t GATE_OFF = 1;
	uint8_t gateOutChoice = GATE_BY_ROW;
	/// The gate out (0-3) this row fires as it sounds, or -1
	int32_t gateOutGate();

	SoundDrum() : Drum(DrumType::SOUND) {}

	using Sound::allowNoteTails;
	using Sound::anyNoteIsOn;
	using Sound::hasActiveVoices;
	using Sound::prepareForHibernation;
	void killAllVoices() override;

	[[nodiscard]] bool isDrum() const override { return true; }
	void gateOutNoteOn(ModelStackWithSoundFlags* modelStack) override;
	void gateOutNoteOff(bool force) override;
	void noteOn(ModelStackWithThreeMainThings* modelStack, uint8_t velocity, int16_t const* mpeValues,
	            int32_t fromMIDIChannel = MIDI_CHANNEL_NONE, uint32_t sampleSyncLength = 0, int32_t ticksLate = 0,
	            uint32_t samplesLate = 0) override;
	void noteOff(ModelStackWithThreeMainThings* modelStack, int32_t velocity = kDefaultLiftValue) override;

	void setupPatchingForAllParamManagers(Song* song) override;
	bool readTagFromFile(Deserializer& reader, char const* tagName) override;
	Error loadAllSamples(bool mayActuallyReadFiles) override;
	void writeToFile(Serializer& writer, bool savingSong, ParamManager* paramManager) override;
	void writeToFileAsInstrument(bool savingSong, ParamManager* paramManager);
	std::string getDrumName() override;
	Error readFromFile(Deserializer& reader, Song* song, Clip* clip, int32_t readAutomationUpToPos) override;
	void choke(ModelStackWithSoundFlags* modelStack) override;
	void setSkippingRendering(bool newSkipping) override;
	uint8_t* getModKnobMode() override;
	void drumWontBeRenderedForAWhile() override;
	ModControllable* toModControllable() override { return this; }

	void expressionEvent(int32_t newValue, int32_t expressionDimension) override;
	void polyphonicExpressionEventOnChannelOrNote(int32_t newValue, int32_t expressionDimension,
	                                              int32_t channelOrNoteNumber,
	                                              MIDICharacteristic whichCharacteristic) override;

	ArpeggiatorBase* getArp() override { return &arpeggiator; }
	ArpeggiatorSettings* getArpSettings(InstrumentClip* clip = nullptr) override { return &arpSettings; }
	void resetTimeEnteredState();
	const char* getName() override { return drumName.c_str(); }
};
