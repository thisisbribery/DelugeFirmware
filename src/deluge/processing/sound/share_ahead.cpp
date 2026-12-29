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

#include "processing/sound/share_ahead.h"
#include "definitions_cxx.hpp"
#include "gui/views/scenes.h"
#include "model/clip/clip_instance.h"
#include "model/clip/instrument_clip.h"
#include "model/drum/drum.h"
#include "model/instrument/melodic_instrument.h"
#include "model/note/note.h"
#include "model/note/note_row.h"
#include "model/song/song.h"
#include "modulation/automation/auto_param.h"
#include "modulation/params/param_node.h"
#include "playback/mode/arrangement.h"
#include "playback/mode/session.h"
#include "playback/playback_handler.h"
#include "processing/engines/audio_engine.h"
#include "util/misc.h"
#include <algorithm>

namespace deluge::share::ahead {

PLACE_SDRAM_TEXT bool possible() {
	return currentSong != nullptr && preLoadedSong == nullptr && playbackHandler.isInternalClockActive()
	       && !playbackHandler.firstSwungTickPending && playbackHandler.ticksLeftInCountIn == 0
	       && playbackHandler.nextTimerTickScheduled > playbackHandler.lastTimerTickActioned;
}

Start start;

PLACE_SDRAM_TEXT bool starting() {
	if (start.waiting) {
		return currentSong != nullptr && preLoadedSong == nullptr;
	}
	return currentSong != nullptr && preLoadedSong == nullptr && playbackHandler.isInternalClockActive()
	       && !playbackHandler.firstSwungTickPending && playbackHandler.ticksLeftInCountIn > 0
	       && playbackHandler.nextTimerTickScheduled > playbackHandler.lastTimerTickActioned;
}

/// As PlaybackHandler::scheduleSwungTickFromInternalClock() has it, for this swing block and those after
PLACE_SDRAM_TEXT uint32_t timeOf(int64_t swungTick) {
	Song& song = *currentSong;
	const uint64_t perTick = song.timePerTimerTickBig;
	int64_t blockStart = playbackHandler.lastTimerTickActioned;
	int64_t blockEnd = playbackHandler.nextTimerTickScheduled;
	uint64_t startTime = playbackHandler.timeLastTimerTickBig;
	uint64_t endTime = playbackHandler.timeNextTimerTickBig;
	if (start.waiting) {
		blockStart = 0;
		blockEnd = song.getSwingBlockLength();
		startTime = static_cast<uint64_t>(start.at) << 32;
		endTime = startTime + perTick * blockEnd;
	}
	else if (playbackHandler.ticksLeftInCountIn > 0) {
		swungTick += playbackHandler.lastSwungTickActioned + playbackHandler.ticksLeftInCountIn;
	}
	while (swungTick >= blockEnd) {
		const uint32_t block = song.getSwingBlockLength();
		blockStart = blockEnd;
		blockEnd += block;
		startTime = endTime;
		endTime += perTick * block;
	}
	const uint32_t in = static_cast<uint32_t>(std::max<int64_t>(swungTick - blockStart, 0));
	if (in == 0) {
		return startTime >> 32;
	}
	if (song.hasSwingStyle()) {
		const uint64_t unswung = song.swungToUnswung(in); // 1/65536ths of a tick
		return (startTime + perTick * (unswung >> 16) + (perTick >> 16) * (unswung & 65535)) >> 32;
	}
	if (song.hasAnySwing()) {
		const uint32_t half = 3u << std::max<int32_t>(9 - song.swingInterval, 0);
		if (in <= half) {
			return (startTime + perTick * in * static_cast<uint32_t>(50 + song.swingAmount) / 50) >> 32;
		}
		return (endTime - perTick * ((half << 1) - in) * static_cast<uint32_t>(50 - song.swingAmount) / 50) >> 32;
	}
	return (startTime + in * perTick) >> 32;
}

namespace {

PLACE_SDRAM_TEXT bool forward(InstrumentClip const& clip) {
	return clip.sequenceDirectionMode == SequenceDirection::FORWARD && !clip.currentlyPlayingReversed;
}

/// A clip that begins at a tick, ticksIn before the one asked about
PLACE_SDRAM_TEXT Place placeIn(Clip* clip, int64_t ticksIn, bool incoming) {
	Place place;
	if (clip == nullptr || clip->type != ClipType::INSTRUMENT || clip->loopLength <= 0 || ticksIn < 0) {
		return place;
	}
	auto* instrumentClip = static_cast<InstrumentClip*>(clip);
	if (!forward(*instrumentClip)) {
		return place;
	}
	place.clip = instrumentClip;
	place.pos = ticksIn % clip->loopLength;
	place.repeat = ticksIn / clip->loopLength;
	place.ticksIn = ticksIn;
	place.absolute = true;
	place.incoming = incoming;
	return place;
}

PLACE_SDRAM_TEXT int32_t startPos() {
	return start.waiting ? start.pos : playbackHandler.posToNextContinuePlaybackFrom;
}

PLACE_SDRAM_TEXT Place sessionPlace(Output& output, int64_t swungTick) {
	Clip* active = output.getActiveClip();
	if (active != nullptr && !currentSong->isClipActive(active)) {
		active = nullptr;
	}
	const int64_t launchAt = session.launchEventAtSwungTickCount;
	if (starting()) { // As Session::resetPlayPos() will put it
		return (launchAt == 0) ? placeIn(active, startPos() + swungTick, false) : Place{};
	}
	const bool launching = launchAt != 0 && session.numRepeatsTilLaunch <= 1;
	if (launching && swungTick >= launchAt) {
		Clip* incoming = nullptr;
		for (int32_t c = 0; c < currentSong->sessionClips.getNumElements(); c++) {
			Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
			if (clip->armState == ArmState::ON_TO_SOLO || clip->soloingInSessionMode) {
				return {}; // Who plays after that is a longer story
			}
			if (clip->output == &output && clip->armState == ArmState::ON_NORMAL && !currentSong->isClipActive(clip)) {
				incoming = clip;
			}
		}
		if (incoming != nullptr) {
			if (incoming->launchStyle == LaunchStyle::FILL) {
				return {};
			}
			return placeIn(incoming, swungTick - launchAt, true);
		}
		if (active != nullptr && active->armState != ArmState::OFF) {
			return {}; // It stops
		}
	}
	if (active == nullptr || active->type != ClipType::INSTRUMENT || active->loopLength <= 0
	    || active->fillEventAtTickCount > 0) {
		return {};
	}
	auto* clip = static_cast<InstrumentClip*>(active);
	if (!forward(*clip)) {
		return {};
	}
	Place place;
	place.clip = clip;
	place.ticksIn = swungTick - playbackHandler.lastSwungTickActioned;
	const int64_t at = clip->lastProcessedPos + place.ticksIn;
	if (at < 0) {
		return {};
	}
	place.pos = at % clip->loopLength;
	place.repeat = clip->repeatCount + at / clip->loopLength;
	// As InstrumentClip::processCurrentPos() has it, for iterance
	place.ending =
	    launching && clip->armState == ArmState::ON_NORMAL && launchAt - swungTick <= clip->loopLength - place.pos;
	return place;
}

PLACE_SDRAM_TEXT Place arrangementPlace(Output& output, int64_t swungTick) {
	const bool isStarting = starting();
	const int32_t from = isStarting ? startPos() : arrangement.lastProcessedPos;
	const int64_t at = from + (isStarting ? swungTick : swungTick - playbackHandler.lastSwungTickActioned);
	const int32_t i = output.clipInstances.search(static_cast<int32_t>(at) + 1, LESS);
	int32_t left = kMostQuiet;
	if (i + 1 < output.clipInstances.getNumElements()) {
		left = std::min<int64_t>(left, output.clipInstances.getElement(i + 1)->pos - at);
	}
	ClipInstance* instance = (i >= 0) ? output.clipInstances.getElement(i) : nullptr;
	Place place;
	if (instance != nullptr && instance->clip != nullptr && at < instance->pos + instance->length
	    && currentSong->isOutputActiveInArrangement(&output)) {
		place = placeIn(instance->clip, at - instance->pos, false);
		left = std::min<int64_t>(left, instance->pos + instance->length - at);
	}
	place.left = left;
	if (place.clip != nullptr) {
		place.incoming = output.getActiveClip() != instance->clip || !currentSong->isClipActive(instance->clip)
		                 || instance->pos > from;
		place.ending = instance->pos + instance->length - at <= place.clip->loopLength - place.pos;
	}
	return place;
}
} // namespace

PLACE_SDRAM_TEXT Place placeAt(Output& output, int64_t swungTick) {
	if (currentPlaybackMode == &arrangement) {
		return arrangementPlace(output, swungTick);
	}
	Place place = sessionPlace(output, swungTick);
	if (const int64_t launch = session.launchEventAtSwungTickCount; launch > swungTick) {
		place.left = std::min<int64_t>(place.left, launch - swungTick);
	}
	return place;
}

PLACE_SDRAM_TEXT bool rowPlaceAt(Place const& place, NoteRow const& row, RowPlace& out) {
	if (row.sequenceDirectionMode != SequenceDirection::OBEY_PARENT
	    && row.sequenceDirectionMode != SequenceDirection::FORWARD) {
		return false;
	}
	out.length = (row.loopLengthIfIndependent != 0) ? row.loopLengthIfIndependent : place.clip->loopLength;
	if (row.loopLengthIfIndependent == 0 && row.sequenceDirectionMode == SequenceDirection::OBEY_PARENT) {
		out.pos = place.pos;
		out.repeat = place.repeat;
		return true;
	}
	int64_t at = place.ticksIn;
	out.repeat = 0;
	if (!place.absolute) {
		if (row.currentlyPlayingReversedIfIndependent) {
			return false;
		}
		at += row.lastProcessedPosIfIndependent + place.clip->noteRowsNumTicksBehindClip;
		out.repeat = row.repeatCountIfIndependent;
	}
	if (at < 0) {
		return false;
	}
	out.pos = at % out.length;
	out.repeat += at / out.length;
	return true;
}

PLACE_SDRAM_TEXT int32_t notesAt(Place const& place, std::array<Note, kMostNotes>& notes, int32_t& quiet) {
	InstrumentClip& clip = *place.clip;
	const bool isKit = clip.output->type == OutputType::KIT;
	const bool mono = !isKit && clip.isMono();
	const bool shifts = !isKit && clip.monoShiftsNoteCode();
	int32_t count = 0, numOns = 0, numSlides = 0;
	quiet = place.left;
	auto soon = [&](int32_t in) { quiet = std::min(quiet, std::max<int32_t>(in, 1)); };
	std::array<Note, 16> ons;
	std::array<Note, 8> slides;
	for (int32_t i = 0; i < clip.noteRows.getNumElements(); i++) {
		NoteRow& row = *clip.noteRows.getElement(i);
		const int32_t numNotes = row.notes.getNumElements();
		RowPlace at;
		if (numNotes == 0 || row.muted || (isKit && row.drum == nullptr) || !rowPlaceAt(place, row, at)) {
			continue;
		}
		if (!place.incoming
		    && (isKit ? row.drum->auditioned
		              : static_cast<MelodicInstrument*>(clip.output)->notesAuditioned.contains(row.y))) {
			continue;
		}
		soon(at.length - at.pos); // (where it wraps, the sums below start again)
		const int32_t next = row.notes.search(at.pos, GREATER_OR_EQUAL);
		// The one before it ends?
		int32_t before = next - 1;
		int32_t wrapped = 0;
		if (before < 0) {
			before = numNotes - 1;
			wrapped = at.length;
		}
		auto codeOf = [&](::Note* note) {
			return static_cast<int16_t>(row.getNoteCode()
			                            + (shifts ? 12 * InstrumentClip::getMonoOctave(note->getLift()) : 0));
		};
		if (next < numNotes) {
			::Note* coming = row.notes.getElement(next);
			soon((coming->pos != at.pos) ? coming->pos - at.pos
			                             : std::min(clip.getGateLength(coming), int32_t{1} << 20));
			if (coming->pos == at.pos && next + 1 < numNotes) {
				soon(row.notes.getElement(next + 1)->pos - at.pos);
			}
		}
		::Note* ends = row.notes.getElement(before);
		if (ends->isDrone(at.length)) {
			continue; // It just carries on
		}
		const int32_t endsIn = ends->pos + clip.getGateLength(ends) - wrapped - at.pos;
		if (endsIn > 0) {
			soon(endsIn);
		}
		if (endsIn == 0) {
			const Note off = {&row, codeOf(ends), 0, false};
			if (mono && InstrumentClip::isMonoSlide(ends->getLift())
			    && numSlides < static_cast<int32_t>(slides.size())) {
				slides[numSlides++] = off;
			}
			else if (count < kMostNotes) {
				notes[count++] = off;
			}
		}
		if (next >= numNotes) {
			continue;
		}
		::Note* starts = row.notes.getElement(next);
		if (starts->pos != at.pos || static_cast<uint32_t>(at.pos) < row.ignoreNoteOnsBefore_
		    || starts->getProbability() != kNumProbabilityValues || numOns >= static_cast<int32_t>(ons.size())) {
			continue;
		}
		const Iterance iterance = starts->getIterance();
		if (iterance != kDefaultIteranceValue && !iterance.passesCheck(at.repeat, place.ending)) {
			continue;
		}
		if ((starts->getFill() == FillMode::FILL && !currentSong->isFillModeActive())
		    || (starts->getFill() == FillMode::NOT_FILL && currentSong->isFillModeActive())) {
			continue;
		}
		ons[numOns++] = {&row, codeOf(starts), static_cast<uint8_t>(starts->getVelocity()), true};
	}
	for (int32_t n = 0; n < numOns && count < kMostNotes; n++) {
		// Sliding into the same note: it carries on, like a tie
		bool tied = false;
		for (int32_t s = 0; s < numSlides; s++) {
			if (slides[s].code == ons[n].code) {
				slides[s] = slides[--numSlides];
				tied = true;
				break;
			}
		}
		if (!tied) {
			notes[count++] = ons[n];
		}
	}
	for (int32_t s = 0; s < numSlides && count < kMostNotes; s++) {
		notes[count++] = slides[s];
	}
	return count;
}

/// AutoParam::getValueAtPos(), forwards
PLACE_SDRAM_TEXT int32_t valueAt(AutoParam& param, int32_t pos, int32_t length) {
	const int32_t count = param.nodes.getNumElements();
	if (count == 0 || param.renewedOverridingAtTime != 0 || deluge::scenes::scenes.holds(&param)) {
		return param.getCurrentValue();
	}
	int32_t right = param.nodes.search(pos + 1, GREATER_OR_EQUAL);
	right = (right >= count) ? 0 : right;
	ParamNode const* to = param.nodes.getElement(right);
	ParamNode const* from = param.nodes.getElement((right > 0) ? right - 1 : count - 1);
	int32_t in = pos - from->pos;
	if (!to->interpolated || in == 0) {
		return from->value;
	}
	in += (in < 0) ? length : 0;
	int32_t between = to->pos - from->pos;
	between += (between <= 0) ? length : 0;
	return from->value + (static_cast<int64_t>(to->value) - from->value) * in / between;
}

} // namespace deluge::share::ahead
