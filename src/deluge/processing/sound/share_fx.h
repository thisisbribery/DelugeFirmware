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

#include "definitions_cxx.hpp"
#include <array>
#include <cstdint>

class GlobalEffectableForClip;
class ModControllableAudio;
class ParamManager;

/// The effects an FM-1 with the Bribe Link firmware puts on a track, a kit row or a whole kit, in place of us: what our
/// knobs come to, as the numbers it works with. Its fx.h has the same words, flags and stages
namespace deluge::share {

enum FxWord : uint8_t {
	FX_FLAGS,
	FX_OWN, ///< The stages that are its (FxStage). A row's all are
	FX_CRUSH_A,
	FX_CRUSH_B,
	FX_CRUSH_C,
	FX_BASS,
	FX_TREBLE,
	FX_BASS_FREQ,
	FX_TREBLE_FREQ,
	FX_THRESHOLD,
	FX_RATIO,
	FX_ATTACK,
	FX_RELEASE,
	FX_BLEND,
	FX_SIDE_HPF,
	FX_LOUD,
	FX_VOL_L,
	FX_VOL_R,
	FX_SEND,
	FX_CLIP,
	FX_DRIVE,
	FX_FILTERS,
	FX_SEED = FX_FILTERS + 6, ///< Where our compressor is as it hands over
	kFxWords = FX_SEED + 3
};
enum FxFlag : uint32_t {
	FXF_CRUSH = 1u << 2,
	FXF_DECIMATE = 1u << 3,
	FXF_BASS = 1u << 7,
	FXF_TREBLE = 1u << 8,
	FXF_COMP = 1u << 9,
	FXF_OTT = 1u << 10,
	FXF_CEILING = 1u << 11,
	FXF_KIT = 1u << 27,
	FXF_HERE = 1u << 31
};
/// In the order a sound goes through them. The first two are a kit's
enum FxStage : uint8_t { FXS_CRUSH = 1, FXS_EQ = 2, FXS_LEVEL = 4, FXS_DRIVE = 8, FXS_FILTERS = 16 };

constexpr int32_t kChains = 28;   ///< Its BRIBE_FXS: tracks, rows and kits with effects there at once
constexpr int32_t kKitChains = 5; ///< Its BRIBE_KIT_FXS

/// What a crush knob came to last time: working it out takes a few powers
struct CrushMemo {
	int32_t crush, rate;
	uint8_t type;
	bool kit, known;
	std::array<uint32_t, 3> words;
};

/// Where a song's knobs are for this: as they are now, or, for an automated one, where they'll be
struct FxKnobs {
	ParamManager* params;
	int32_t aheadPos, aheadLength; ///< (length 0: as they are now)
	[[nodiscard]] int32_t operator()(int32_t p) const;
};

using FxWords = std::array<uint32_t, kFxWords>;

/// The stages that have something on, or that may come on by itself
uint8_t fxParts(ModControllableAudio const& of, ParamManager& params, bool kit);
/// Crush, bass and treble, and the compressor: their words, and their flags into FX_FLAGS
void writeFx(ModControllableAudio const& of, FxKnobs const& knobs, bool kit, CrushMemo& memo, FxWords& out);
/// A kit's saturation and filters, as well
void writeKitFx(GlobalEffectableForClip& of, FxKnobs const& knobs, FxWords& out);
/// What a track's or a kit's volume, pan and reverb send do to a sample there. mono: it has one channel, and its pan is
/// ours
void writeFxLevels(int32_t postFXVolume, int32_t postReverbVolume, int32_t send, int32_t pan, bool mono, FxWords& out);
/// CLASSIC's crush turns the volume down too, so that's done here wherever the crush is
int32_t crushedVolume(ModControllableAudio const& of, FxKnobs const& knobs, int32_t postFXVolume);

} // namespace deluge::share
