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
#include "gui/ui/keyboard/state_data.h"
#include "gui/views/instrument_clip_view.h"
#include "model/note/note_row_vector.h"
#include "modulation/arpeggiator.h"

class Song;

class NoteRow;
class InstrumentClip;
class Instrument;
class ModControllable;
class Drum;
class StereoSample;
class ParamManagerForTimeline;
class Sound;
class Note;
class Action;
class ParamManagerForTimeline;
class TimelineView;
class ModelStackWithTimelineCounter;
class ModelStackWithModControllable;
class ModelStackWithNoteRow;

struct PendingNoteOn;

enum class VerticalNudgeType { ROW, OCTAVE };

class InstrumentClip final : public Clip {
public:
	/// Autofill: plays a kit row's drum now, as if a note had started on it, and stops it again
	/// semitones shifts just this hit, for drums that are sounds
	void playAutofillHit(ModelStackWithTimelineCounter* modelStack, int32_t noteRowId, int32_t velocity,
	                     int32_t semitones = 0);
	void stopAutofillHit(ModelStackWithTimelineCounter* modelStack, int32_t noteRowId);

	explicit InstrumentClip(Song* song = nullptr);
	~InstrumentClip() override;
	void increaseLengthWithRepeats(ModelStackWithTimelineCounter* modelStack, int32_t newLength,
	                               IndependentNoteRowLengthIncrease independentNoteRowInstruction,
	                               bool completelyRenderOutIterationDependence = false,
	                               Action* action = nullptr) override;
	void halveNoteRowsWithIndependentLength(ModelStackWithTimelineCounter* modelStack);
	void repeatOrChopToExactLength(ModelStackWithTimelineCounter* modelStack, int32_t newLength);
	void processCurrentPos(ModelStackWithTimelineCounter* modelStack, uint32_t posIncrement) override;
	/// Send a note-on from one of this Clip's NoteRows to the Output
	void sendPendingNoteOn(ModelStackWithTimelineCounter* modelStack, PendingNoteOn* pendingNoteOn);
	bool renderAsSingleRow(ModelStackWithTimelineCounter* modelStack, TimelineView* editorScreen, int32_t xScroll,
	                       uint32_t xZoom, RGB* image, uint8_t occupancyMask[], bool addUndefinedArea,
	                       int32_t noteRowIndexStart = 0, int32_t noteRowIndexEnd = 2147483647, int32_t xStart = 0,
	                       int32_t xEnd = kDisplayWidth, bool allowBlur = true, bool drawRepeats = false) override;
	void toggleNoteRowMute(ModelStackWithNoteRow* modelStack);
	RGB getMainColourFromY(int32_t yNote, int8_t);
	void stopAllNotesPlaying(ModelStackWithTimelineCounter* modelStack, bool actuallySoundChange = true);
	void resumePlayback(ModelStackWithTimelineCounter* modelStack, bool mayMakeSound = true) override;
	void setPos(ModelStackWithTimelineCounter* modelStack, int32_t newPos,
	            bool useActualPosForParamManagers = true) override;
	void replaceMusicalMode(const ScaleChange& changes, ModelStackWithTimelineCounter* modelStack);
	void seeWhatNotesWithinOctaveArePresent(NoteSet&, MusicalKey);
	void transpose(int32_t, ModelStackWithTimelineCounter* modelStack);
	/// Returns false, changing nothing, if the transpose would leave the playable note range.
	bool nudgeNotesVertically(int32_t direction, VerticalNudgeType, ModelStackWithTimelineCounter* modelStack);
	void expectNoFurtherTicks(Song* song, bool actuallySoundChange = true) override;
	Error clone(ModelStackWithTimelineCounter* modelStack, bool shouldFlattenReversing = false) const override;
	NoteRow* createNewNoteRowForYVisual(int32_t, Song* song);
	int32_t getYVisualFromYNote(int32_t, Song* song);
	int32_t getYNoteFromYVisual(int32_t, Song* song);
	int32_t getYNoteFromYDisplay(int32_t yDisplay, Song* song);
	int32_t guessRootNote(Song* song, int32_t previousRoot);
	int32_t getNumNoteRows();
	void ensureInaccessibleParamPresetValuesWithoutKnobsAreZero(ModelStackWithTimelineCounter* modelStack,
	                                                            Sound* sound);
	bool deleteSoundsWhichWontSound(Song* song) override;
	void setBackedUpParamManagerMIDI(ParamManagerForTimeline* newOne);
	void restoreBackedUpParamManagerMIDI(ModelStackWithModControllable* modelStack);
	int32_t getNoteRowId(NoteRow* noteRow, int32_t noteRowIndex);
	NoteRow* getNoteRowFromId(int32_t id);
	/// Return true if successfully shifted. Instrument clips always succeed
	bool shiftHorizontally(ModelStackWithTimelineCounter* modelStack, int32_t amount, bool shiftAutomation,
	                       bool shiftSequenceAndMPE) override;
	bool isEmpty(bool displayPopup = true) override;
	bool containsAnyNotes();
	ModelStackWithNoteRow* getNoteRowOnScreen(int32_t yDisplay, ModelStackWithTimelineCounter* modelStack);
	NoteRow* getNoteRowOnScreen(int32_t yDisplay, Song* song, int32_t* getIndex = nullptr);
	bool currentlyScrollableAndZoomable() override;
	void recordNoteOn(ModelStackWithNoteRow* modelStack, int32_t velocity, bool forcePos0 = false,
	                  int16_t const* mpeValuesOrNull = nullptr, int32_t fromMIDIChannel = MIDI_CHANNEL_NONE);
	void recordNoteOff(ModelStackWithNoteRow* modelStack, int32_t velocity = kDefaultLiftValue);

	void copyBasicsFrom(Clip const* otherClip) override;

	ArpeggiatorSettings arpSettings;

	ParamManagerForTimeline backedUpParamManagerMIDI;

	bool inScaleMode; // Probably don't quiz this directly - call isScaleModeClip() instead

	int32_t yScroll;

	// TODO: Unscope this once namespacing is done
	deluge::gui::ui::keyboard::KeyboardState keyboardState;

	int32_t ticksTilNextNoteRowEvent{};
	int32_t noteRowsNumTicksBehindClip{};

	LearnedMIDI soundMidiCommand; // This is now handled by the Instrument, but for loading old songs, we need to
	                              // capture and store this

	NoteRowVector noteRows;

	bool wrapEditing;
	uint32_t wrapEditLevel{};

	// Mono sequencer, for synth, MIDI and CV clips: 8 fixed rows of the scale from its root, one note per column, and
	// an octave offset on each note (kept in the note's lift). On CV, CUSTOM sends a set voltage for each row.
	static constexpr int32_t kMonoNumRows = 8;
	static constexpr int32_t kMonoMaxOctave = 4;
	bool monoMode = false;
	/// A poly synth swapped in parked the mono line (mono off): the next mono synth, MIDI or CV brings it back
	bool monoParked = false;
	bool monoCustom = false;
	uint8_t monoGatePercent = 100; // Each note sounds for this much of its length
	std::array<int16_t, kMonoNumRows> monoCustomMillivolts{0, 167, 333, 417, 583, 750, 917, 1000}; // A major scale
	bool isMono() const;
	/// Whether this instrument plays a mono line: a 303, a synth set to MONO or LEGATO, or a MIDI or CV track
	static bool instrumentPlaysMono(Instrument const* instrument);
	/// Whether a note's velocity may become the instrument's default for new notes. On mono clips an accent never
	/// does, so new steps come in plain whatever accented step was touched last.
	bool takesVelocityAsDefault(int32_t velocity) const { return !isMono() || velocity < kMonoAccentVelocity; }
	/// After a swap to another instrument: a line keeps the mono sequencer on a mono instrument and parks on a poly one
	void keepMonoLineAfterSwap(bool wasMono, Song* song);
	bool isMonoCV() const;
	/// Synth and MIDI mono clips move a note by its octave in its note code. CV puts the octave in the voltage.
	bool monoShiftsNoteCode() const;
	/// The yScroll that puts the scale's root on the bottom row
	int32_t getMonoYScroll(Song* song);
	/// The notes on the bottom and top rows of the mono grid in this octave
	int32_t getMonoGridBottom(int32_t octave, Song* song);
	int32_t getMonoGridTop(int32_t octave, Song* song);
	/// The lowest and highest playable notes of the line. False if it has none.
	bool getMonoNoteRange(int32_t& lowest, int32_t& highest);
	/// How many notes the mono grid shows in this octave, and the octave where it shows the most
	int32_t countMonoGridNotes(int32_t octave, Song* song);
	int32_t getFullestMonoGridOctave(Song* song);
	/// How many octaves above (or, negative, below) its row on the mono grid this note is. 0 if it's on the grid.
	int32_t getMonoOctavesOffGrid(int32_t yNote, Song* song);
	/// Whether the row has room for the note, start to end
	static bool monoNoteFitsRow(Note* note, NoteRow* noteRow, int32_t loopLength);
	/// Puts notes from outside the mono grid's 8 rows onto them, each with the octave shift that keeps its pitch. A
	/// note that would run into another one stays where it is. Undoable, as part of the edit it's called from.
	void foldMonoNotes(ModelStackWithTimelineCounter* modelStack);
	/// A mono clip with no notes yet: moves the grid an octave (direction's sign), so the rows and audition pads play
	/// there and the first notes land there. False, changing nothing, past the ends of the note range.
	bool shiftEmptyMonoGridOctave(int32_t direction, Song* song);
	/// A mono clip's 8 rows are steps of the scale, so a mono clip out of scale mode goes into it, the way pressing
	/// SCALE does. Returns whether it changed. Clips sending chromatic MIDI transpose can't be in scale mode.
	bool ensureMonoScaleMode(Song* song);
	/// Octaves the mono grid sits above the root's default one. Only moves when the notes no longer fit the grid, so
	/// editing never shifts it.
	int32_t monoGridOctave = 0;
	/// The octave offset, -kMonoMaxOctave to kMonoMaxOctave, a note carries in a mono CV clip
	static int32_t getMonoOctave(int32_t lift);
	/// Whether a mono note slides into the next one. Slide notes keep their lift kMonoSlideLift higher.
	static bool isMonoSlide(int32_t lift);
	static int32_t getMonoLift(int32_t octave, bool slide) {
		return kDefaultLiftValue + octave + (slide ? kMonoSlideLift : 0);
	}
	/// Whether a lift is one the mono sequencer writes, rather than a recorded release velocity
	static bool isMonoLift(int32_t lift) { return lift == getMonoLift(getMonoOctave(lift), isMonoSlide(lift)); }
	static constexpr int32_t kMonoSlideLift = 32;
	/// A mono note at this velocity or more is accented: the 303 accents it (Open303::noteOn), the pads show it
	static constexpr int32_t kMonoAccentVelocity = 100;
	/// The velocity the accent toggle gives a note
	static constexpr int32_t kMonoAccentOnVelocity = 127;
	/// How long a note sounds, after the mono gate %. A slide note sounds for all of its length.
	int32_t getGateLength(Note* note) const;

	// A slide note's note-off waits until the notes starting on the same tick have been sent, so it overlaps the next
	// note. Synths, the 303 and MIDI slide when notes overlap; CV keeps its gate open.
	bool deferMonoSlideOff(NoteRow* noteRow, int32_t noteRowId, int32_t noteCode);
	/// If a slide note held back is the same note as the one now starting, it just carries on, like a tie
	bool cancelMonoSlideOff(int32_t noteCode);
	void sendMonoSlideOffs(ModelStackWithTimelineCounter* modelStack);
	struct MonoSlideOff {
		NoteRow* noteRow;
		int32_t noteRowId;
		int32_t noteCode;
	};
	std::array<MonoSlideOff, 4> monoSlideOffs{};
	int32_t numMonoSlideOffs = 0;

	// These *only* store a valid preset number for the instrument-types that the Clip is not currently on
	int8_t backedUpInstrumentSlot[4]{};
	int8_t backedUpInstrumentSubSlot[4]{};
	String backedUpInstrumentName[2];
	String backedUpInstrumentDirPath[2];

	bool affectEntire;

	bool onKeyboardScreen;

	uint8_t midiBank; // 128 means none
	uint8_t midiSub;  // 128 means none
	uint8_t midiPGM;  // 128 means none

	OutputType outputTypeWhileLoading; // For use only while loading song

	void lengthChanged(ModelStackWithTimelineCounter* modelStack, int32_t oldLength, Action* action = nullptr) override;
	NoteRow* createNewNoteRowForKit(ModelStackWithTimelineCounter* modelStack, bool atStart,
	                                int32_t* getIndex = nullptr);
	Error changeInstrument(ModelStackWithTimelineCounter* modelStack, Instrument* newInstrument,
	                       ParamManagerForTimeline* paramManager, InstrumentRemoval instrumentRemovalInstruction,
	                       InstrumentClip* favourClipForCloningParamManager = nullptr,
	                       bool keepNoteRowsWithMIDIInput = true, bool giveMidiAssignmentsToNewInstrument = false);
	void detachFromOutput(ModelStackWithTimelineCounter* modelStack, bool shouldRememberDrumName,
	                      bool shouldDeleteEmptyNoteRowsAtEndOfList = false, bool shouldRetainLinksToSounds = false,
	                      bool keepNoteRowsWithMIDIInput = true, bool shouldGrabMidiCommands = false,
	                      bool shouldBackUpExpressionParamsToo = true) override;
	void assignDrumsToNoteRows(ModelStackWithTimelineCounter* modelStack, bool shouldGiveMIDICommandsToDrums = false,
	                           int32_t numNoteRowsPreviouslyDeletedFromBottom = 0);
	void unassignAllNoteRowsFromDrums(ModelStackWithTimelineCounter* modelStack, bool shouldRememberDrumNames,
	                                  bool shouldRetainLinksToSounds, bool shouldGrabMidiCommands,
	                                  bool shouldBackUpExpressionParamsToo);
	Error readFromFile(Deserializer& reader, Song* song) override;
	void writeDataToFile(Serializer& writer, Song* song) override;
	void prepNoteRowsForExitingKitMode(Song* song);
	void deleteNoteRow(ModelStackWithTimelineCounter* modelStack, int32_t i);
	int16_t getTopYNote();
	int16_t getBottomYNote();
	uint32_t getWrapEditLevel();
	ModelStackWithNoteRow* getNoteRowForYNote(int32_t yNote, ModelStackWithTimelineCounter* modelStack);
	NoteRow* getNoteRowForYNote(int32_t, int32_t* getIndex = nullptr);
	ModelStackWithNoteRow* getNoteRowForSelectedDrum(ModelStackWithTimelineCounter* modelStack);
	ModelStackWithNoteRow* getNoteRowForDrum(ModelStackWithTimelineCounter* modelStack, Drum* drum);
	NoteRow* getNoteRowForDrum(Drum* drum, int32_t* getIndex = nullptr);
	ModelStackWithNoteRow* getOrCreateNoteRowForYNote(int32_t yNote, ModelStackWithTimelineCounter* modelStack,
	                                                  Action* action = nullptr, bool* scaleAltered = nullptr);

	bool hasSameInstrument(InstrumentClip* otherClip);
	bool isScaleModeClip();
	bool allowNoteTails(ModelStackWithNoteRow* modelStack);
	Error setAudioInstrument(Instrument* newInstrument, Song* song, bool shouldNotifyInstrument,
	                         ParamManager* newParamManager, InstrumentClip* favourClipForCloningParamManager = nullptr);

	void expectEvent() override;
	int32_t getDistanceToNextNote(Note* givenNote, ModelStackWithNoteRow* modelStack);
	void reGetParameterAutomation(ModelStackWithTimelineCounter* modelStack) override;
	void stopAllNotesForMIDIOrCV(ModelStackWithTimelineCounter* modelStack);
	void sendMIDIPGM();
	void noteRemovedFromMode(int32_t yNoteWithinOctave, Song* song);
	void clear(Action* action, ModelStackWithTimelineCounter* modelStack, bool clearAutomation,
	           bool clearSequenceAndMPE) override;
	bool doesProbabilityExist(int32_t apartFromPos, int32_t probability, int32_t secondProbability = -1);
	void clearArea(ModelStackWithTimelineCounter* modelStack, int32_t startPos, int32_t endPos, Action* action);
	ScaleType getScaleType();
	void backupPresetSlot();
	void setPosForParamManagers(ModelStackWithTimelineCounter* modelStack, bool useActualPos = true) override;
	ModelStackWithNoteRow* getNoteRowForDrumName(ModelStackWithTimelineCounter* modelStack, char const* name);
	void compensateVolumeForResonance(ModelStackWithTimelineCounter* modelStack);
	Error undoDetachmentFromOutput(ModelStackWithTimelineCounter* modelStack) override;
	Error setNonAudioInstrument(Instrument* newInstrument, Song* song, ParamManager* newParamManager = nullptr);
	Error setInstrument(Instrument* newInstrument, Song* song, ParamManager* newParamManager,
	                    InstrumentClip* favourClipForCloningParamManager = nullptr);
	void deleteOldDrumNames();
	void ensureScrollWithinKitBounds();
	bool isScrollWithinRange(int32_t scrollAmount, int32_t newYNote);
	Error appendClip(ModelStackWithTimelineCounter* thisModelStack,
	                 ModelStackWithTimelineCounter* otherModelStack) override;
	void instrumentBeenEdited() override;
	Instrument* changeOutputType(ModelStackWithTimelineCounter* modelStack, OutputType newOutputType);
	Error transferVoicesToOriginalClipFromThisClone(ModelStackWithTimelineCounter* modelStackOriginal,
	                                                ModelStackWithTimelineCounter* modelStackClone) override;
	void getSuggestedParamManager(Clip* newClip, ParamManagerForTimeline** suggestedParamManager,
	                              Sound* sound) override;
	ParamManagerForTimeline* getCurrentParamManager() override;
	Error claimOutput(ModelStackWithTimelineCounter* modelStack) override;
	char const* getXMLTag() override { return "instrumentClip"; }
	void finishLinearRecording(ModelStackWithTimelineCounter* modelStack, Clip* nextPendingLoop,
	                           int32_t buttonLatencyForTempolessRecord) override;
	Error beginLinearRecording(ModelStackWithTimelineCounter* modelStack, int32_t buttonPressLatency) override;
	Clip* cloneAsNewOverdub(ModelStackWithTimelineCounter* modelStack, OverDubType newOverdubNature) override;
	bool isAbandonedOverdub() override;
	void quantizeLengthForArrangementRecording(ModelStackWithTimelineCounter* modelStack, int32_t lengthSoFar,
	                                           uint32_t timeRemainder, int32_t suggestedLength,
	                                           int32_t alternativeLongerLength) override;
	void setupAsNewKitClipIfNecessary(ModelStackWithTimelineCounter* modelStack);
	bool getCurrentlyRecordingLinearly() override;
	void abortRecording() override;
	void yDisplayNoLongerAuditioning(int32_t yDisplay, Song* song);
	void shiftOnlyOneNoteRowHorizontally(ModelStackWithNoteRow* modelStack, int32_t shiftAmount, bool shiftAutomation,
	                                     bool shiftSequenceAndMPE);
	int32_t getMaxLength() override;
	bool hasAnyPitchExpressionAutomationOnNoteRows();
	ModelStackWithNoteRow* duplicateModelStackForClipBeingRecordedFrom(ModelStackWithNoteRow* modelStack,
	                                                                   char* otherModelStackMemory);
	void incrementPos(ModelStackWithTimelineCounter* modelStack, int32_t numTicks) override;

	// ----- TimelineCounter implementation -------
	void getActiveModControllable(ModelStackWithTimelineCounter* modelStack) override;

	bool renderSidebar(uint32_t whichRows = 0, RGB image[][kDisplayWidth + kSideBarWidth] = nullptr,
	                   uint8_t occupancyMask[][kDisplayWidth + kSideBarWidth] = nullptr) override {
		return instrumentClipView.renderSidebar(whichRows, image, occupancyMask);
	};

protected:
	void posReachedEnd(ModelStackWithTimelineCounter* modelStack) override;
	bool wantsToBeginLinearRecording(Song* song) override;
	bool cloneOutput(ModelStackWithTimelineCounter* modelStack) override;
	void pingpongOccurred(ModelStackWithTimelineCounter* modelStack) override;

private:
	InstrumentClip* instrumentWasLoadedByReferenceFromClip{};

	void deleteEmptyNoteRowsAtEitherEnd(bool onlyIfNoDrum, ModelStackWithTimelineCounter* modelStack,
	                                    bool mustKeepLastOne = true, bool keepOnesWithMIDIInput = true);
	Error undoUnassignmentOfAllNoteRowsFromDrums(ModelStackWithTimelineCounter* modelStack);
	void deleteBackedUpParamManagerMIDI();
	bool possiblyDeleteEmptyNoteRow(NoteRow* noteRow, bool onlyIfNoDrum, Song* song, bool onlyIfNonNumeric = false,
	                                bool keepIfHasMIDIInput = true);
	void actuallyDeleteEmptyNoteRow(ModelStackWithNoteRow* modelStack);
	void prepareToEnterKitMode(Song* song);
	Error readMIDIParamsFromFile(Deserializer& reader, int32_t readAutomationUpToPos);

	bool lastProbabilities[kNumProbabilityValues]{};
	int32_t lastProbabiltyPos[kNumProbabilityValues]{};
	bool currentlyRecordingLinearly;
};
