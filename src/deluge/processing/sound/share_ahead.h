/*
 * Copyright © 2026 thisisbribery
 *
 * This file is part of the Bribeluge firmware, built on The Synthstrom Audible Deluge Firmware.
 *
 * This is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

#pragma once

#include <array>
#include <cstdint>

class AutoParam;
class InstrumentClip;
class NoteRow;
class Output;

/// What the sequencer is about to play: for share_link.cpp, which sends an FM-1 the notes of its tracks ahead by as
/// long as their sound takes to come back. Only reads the song. The sequencer still plays every note at its time, and
/// what it does then is what counts: a note it doesn't play after all is cut, one that isn't foreseen here goes then
namespace deluge::share::ahead {

/// Whether anything can be foreseen now: playing, on our own clock, past the count-in
bool possible();
/// PLAY has been pressed, and the song starts when its first notes can sound on the FM-1 too (share_link.h
/// waitToStart())
struct Start {
	bool waiting = false;
	uint32_t at = 0; ///< As AudioEngine::audioSampleTimer
	int32_t pos = 0; ///< In the song
};
extern Start start;
/// Whether the song is about to start: that wait, or a count-in. Then ticks are counted from its start, as they will be
/// once it has
bool starting();
/// When a tick of the song will come, as AudioEngine::audioSampleTimer. For possible() and starting() only
uint32_t timeOf(int64_t swungTick);

/// The most ticks a track goes without being looked at (a note put in since then goes late, once)
constexpr int32_t kMostQuiet = 12;
/// Where a track will be at a tick
struct Place {
	InstrumentClip* clip = nullptr; ///< Null: nothing plays, or it can't be told
	int32_t pos = 0;                ///< In the clip, without its own rows' lengths
	int32_t repeat = 0;
	int64_t ticksIn = 0; ///< Since the clip started, for one that hasn't yet or in the arranger; otherwise from now
	bool absolute = false;
	bool incoming = false; ///< It isn't playing yet
	bool ending = false;
	int32_t left = kMostQuiet; ///< Ticks until another clip can start or this one stop, kMostQuiet at most
};
Place placeAt(Output& output, int64_t swungTick);
/// A row's own position there, and its length
struct RowPlace {
	int32_t pos, length, repeat;
};
bool rowPlaceAt(Place const& place, NoteRow const& row, RowPlace& out);

struct Note {
	NoteRow* row;
	int16_t code;
	uint8_t velocity;
	bool on;
};
constexpr int32_t kMostNotes = 48;
/// The notes that stop and start at that place, in the order the sequencer has them. Those that depend on chance are
/// left out. quiet: how many ticks from there none can, kMostQuiet at most
int32_t notesAt(Place const& place, std::array<Note, kMostNotes>& notes, int32_t& quiet);

/// A setting's automation at a place in its row or clip
int32_t valueAt(AutoParam& param, int32_t pos, int32_t length);

} // namespace deluge::share::ahead
