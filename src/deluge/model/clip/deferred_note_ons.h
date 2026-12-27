/*
 * Copyright © 2026 Synthstrom Audible Limited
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

#include <cstdint>

class InstrumentClip;
class ModelStackWithSoundFlags;
class NoteRow;
class Sound;
struct PendingNoteOn;

/// Note-ons that can't start a voice in the current render, held until one that can.
///
/// A voice start is expensive, so voices only start while the time they take fits in the current render
/// (AudioEngine::wouldRefuseVoiceStart()), and a big chord's notes may start over several renders. Every voice start a
/// Sound makes goes through startVoice(): it starts now if this render still may, and otherwise it's queued here. Once
/// per render, after the song tick and before the song renders, sendWhatCanStart() starts as many queued notes as that
/// render may, oldest first. A queued note always starts at the start of a render, and never before a note queued
/// earlier for the same Sound.
///
/// There are two kinds of entry:
/// - A voice start (startVoice()): a note the Sound has already been told about - its arpeggiator, voice priority
///   and choke have all been dealt with - just waiting for its voice. This covers every source of note-ons: sequenced
///   notes, auditioning, MIDI input, and the notes the synth, kit and drum arpeggiators generate.
/// - A sequenced note (tryDefer()): a note the song tick holds back before it even reaches its Output, when it couldn't
///   start a voice anyway. With a 20-note step, the instrument, kit-arp and arpeggiator bookkeeping of the notes that
///   can't start is most of the tick's cost, and the tick comes on top of the render it precedes. Holding them back
///   spreads that work over the renders that start their voices. Only for notes that just start a voice on a Sound
///   (polyphonic or auto voice priority, arpeggiators off, not a choke drum); everything else goes through the Output
///   at once and, if need be, waits as a voice start.
///
/// A queued note whose note-off comes before it could start isn't lost: it starts all the same, and is released at once
/// (a sequenced note goes to its Output first, so everything from there on sees its note-on and note-off in order).
/// It's dropped only when nothing should sound any more (all-notes-off, choke, playback stopping) or something it
/// refers to goes away (Sound, Clip, NoteRow).
namespace DeferredNoteOns {

/// A voice start that a Sound has decided on: the arguments of Sound::noteOnPostArpeggiator()
struct VoiceStart {
	int32_t noteCodePreArp;
	int32_t noteCodePostArp;
	int32_t velocity;
	int16_t const* mpeValues;
	uint32_t sampleSyncLength;
	int32_t ticksLate;
	uint32_t samplesLate;
	int32_t fromMIDIChannel;
	bool invertReversed; ///< The arpeggiator's reverse flip for this note, see Sound::invertReversed
};

/// Start a voice on the Sound now, or queue it if this render can't start another (or the Sound already has notes
/// waiting, which must start first). The only way a Sound starts a voice for a new note
void startVoice(ModelStackWithSoundFlags* modelStack, Sound& sound, VoiceStart const& start);

/// Called by the song tick instead of sending a sequenced note-on to its Output. Returns whether the note was queued;
/// if not, send it as usual
bool tryDefer(InstrumentClip* clip, PendingNoteOn const& note);

/// Start what can start in this render. Call once per render, after the song tick and before rendering
void sendWhatCanStart();

/// Whether any are queued
bool anyWaiting();

/// The NoteRow's sequenced note has reached its end: if it's still held back, send it to its Output now, before its
/// note-off
void noteRowEnded(NoteRow const* noteRow);

/// The NoteRow's sequenced note is being cut (muted, edited, its Clip stopped), or the NoteRow is going away
void forgetNoteRow(NoteRow const* noteRow);

/// The Clip is going away
void forgetClip(InstrumentClip const* clip);

/// A note-off for this post-arpeggiator note code reached the Sound: if it's still waiting, it's to be released as soon
/// as it has started. For ALL_NOTES_OFF, the same as forgetSound()
void noteEnded(Sound const* sound, int32_t noteCodePostArp);

/// This post-arpeggiator note code has been started some other way
void forgetNote(Sound const* sound, int32_t noteCodePostArp);

/// Nothing queued for this Sound may start any more: all its notes are cut, choked, or it's going away
void forgetSound(Sound const* sound);

/// While true, voices start at once whatever the budget says: for a note whose Sound is only set up for it (autofill's
/// pitched hits) while its note-on is sent
void setStartAtOnce(bool on);

/// Playback stopped: sequenced notes still waiting mustn't start, nor any that have ended (voice starts from
/// auditioning or MIDI input that's still held stay)
void playbackStopped();

} // namespace DeferredNoteOns
