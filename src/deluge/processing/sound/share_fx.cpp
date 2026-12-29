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

#include "processing/sound/share_fx.h"
#include "dsp/crusher.h"
#include "dsp/saturator.h"
#include "dsp/soft_ceiling.h"
#include "model/global_effectable/global_effectable_for_clip.h"
#include "modulation/params/param_manager.h"
#include "modulation/params/param_set.h"
#include "processing/sound/share_ahead.h"
#include "util/fixedpoint.h"
#include "util/functions.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace params = deluge::modulation::params;

namespace deluge::share {
namespace {
constexpr int32_t kOff = NEGATIVE_ONE_Q31;
constexpr int32_t kCrushFrom = -2113929216; ///< ModControllableAudio::isBitcrushingEnabled()
constexpr float kPer31 = 1.f / 2147483648.f;

uint32_t word(float value) {
	return std::bit_cast<uint32_t>(value);
}
} // namespace

PLACE_SDRAM_TEXT int32_t FxKnobs::operator()(int32_t p) const {
	AutoParam& param = params->getUnpatchedParamSet()->params[p];
	return (aheadLength != 0 && param.isAutomated()) ? ahead::valueAt(param, aheadPos, aheadLength)
	                                                 : param.getCurrentValue();
}

PLACE_SDRAM_TEXT uint8_t fxParts(ModControllableAudio const& of, ParamManager& params, bool kit) {
	auto& set = params.getUnpatchedParamSet()->params;
	const auto on = [&](int32_t p, int32_t off) { return set[p].containsSomething(off); };
	uint8_t parts = 0;
	if (set[params::UNPATCHED_BITCRUSHING].isAutomated()
	    || set[params::UNPATCHED_BITCRUSHING].getCurrentValue() >= kCrushFrom
	    || on(params::UNPATCHED_SAMPLE_RATE_REDUCTION, kOff)) {
		parts |= FXS_CRUSH;
	}
	if (on(params::UNPATCHED_BASS, 0) || on(params::UNPATCHED_TREBLE, 0)) {
		parts |= FXS_EQ;
	}
	if (set[params::UNPATCHED_COMPRESSOR_THRESHOLD].isAutomated()
	    || set[params::UNPATCHED_COMPRESSOR_THRESHOLD].getCurrentValue() > 0) {
		parts |= FXS_LEVEL;
	}
	if (kit) {
		parts |= on(params::UNPATCHED_SATURATION, kOff) ? FXS_DRIVE : 0;
		if (set[params::UNPATCHED_LPF_FREQ].isAutomated()
		    || set[params::UNPATCHED_LPF_FREQ].getCurrentValue() < 2147483602
		    || of.lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE || on(params::UNPATCHED_LPF_MORPH, kOff)
		    || on(params::UNPATCHED_HPF_FREQ, kOff) || on(params::UNPATCHED_HPF_MORPH, kOff)) {
			parts |= FXS_FILTERS;
		}
	}
	return parts;
}

PLACE_SDRAM_TEXT void writeFx(ModControllableAudio const& of, FxKnobs const& knobs, bool kit, CrushMemo& memo,
                              FxWords& out) {
	uint32_t flags = FXF_HERE | (kit ? FXF_KIT : 0);
	// processSRRAndBitcrushing()
	const int32_t crushAt = knobs(params::UNPATCHED_BITCRUSHING);
	const int32_t rateAt = knobs(params::UNPATCHED_SAMPLE_RATE_REDUCTION);
	const bool crush = crushAt >= kCrushFrom, decimate = rateAt != kOff;
	if (crush || decimate) {
		const auto type = static_cast<uint8_t>(of.crushType);
		if (!memo.known || memo.crush != crushAt || memo.rate != rateAt || memo.type != type || memo.kit != kit) {
			memo = {.crush = crushAt, .rate = rateAt, .type = type, .kit = kit, .known = true, .words = {}};
			if (of.crushType == dsp::CrushType::CLASSIC) {
				memo.words[0] = 19 + ((static_cast<uint32_t>(crushAt) + 2147483648u) >> 29);
				const int32_t down = getExp(4194304, (static_cast<uint32_t>(rateAt) + 2147483648u) >> 3);
				memo.words[1] = down;
				memo.words[2] = (0xFFFFFFFFu / static_cast<uint32_t>(down >> 6)) << 6;
			}
			else {
				const float crushKnob =
				    static_cast<float>(static_cast<int64_t>(crushAt) + 2113929216) * (1.f / 4261412863.f);
				const float rateKnob =
				    static_cast<float>(static_cast<uint32_t>(rateAt) ^ 0x80000000u) * (1.f / 4294967295.f);
				const auto c = dsp::Crusher::configure(of.crushType, crush, crushKnob, decimate, rateKnob,
				                                       kit ? dsp::Crusher::kClipUnit : dsp::Crusher::kSoundUnit);
				const bool law = of.crushType == dsp::CrushType::ULAW;
				memo.words[0] = word(law ? c.muStep : of.crushType == dsp::CrushType::DECAY ? c.amount : c.step);
				memo.words[1] = word(c.period);
				memo.words[2] = word(law ? c.muBias : c.lpCoef);
			}
		}
		std::ranges::copy(memo.words, &out[FX_CRUSH_A]);
		flags |= (crush || of.crushType == dsp::CrushType::VINTAGE ? FXF_CRUSH : 0) | (decimate ? FXF_DECIMATE : 0)
		         | static_cast<uint32_t>(type) << 4;
	}
	// processFX()
	if (const int32_t bass = knobs(params::UNPATCHED_BASS); bass != 0) {
		const int32_t positive = (bass >> 1) + 1073741824;
		const int32_t amount = (multiply_32x32_rshift32_rounded(positive, positive) << 1) - 536870912;
		out[FX_BASS] = word(static_cast<float>(amount) * (1.f / 536870912.f));
		out[FX_BASS_FREQ] = word(static_cast<float>(getExp(120000000, (knobs(params::UNPATCHED_BASS_FREQ) >> 5) * 6))
		                         * (kPer31 * 0.5f));
		flags |= FXF_BASS;
	}
	if (const int32_t treble = knobs(params::UNPATCHED_TREBLE); treble != 0) {
		const int32_t positive = (treble >> 1) + 1073741824;
		const int32_t amount = multiply_32x32_rshift32_rounded(positive, positive) << 1;
		out[FX_TREBLE] = word(static_cast<float>(amount) * (1.f / 536870912.f));
		out[FX_TREBLE_FREQ] =
		    word(static_cast<float>(getExp(700000000, (knobs(params::UNPATCHED_TREBLE_FREQ) >> 5) * 6)) * kPer31);
		flags |= FXF_TREBLE;
	}
	// RMSFeedbackCompressor
	if (const int32_t threshold = knobs(params::UNPATCHED_COMPRESSOR_THRESHOLD); threshold > 0) {
		RMSFeedbackCompressor const& comp = of.compressor;
		const bool ott = comp.getMode() == dsp::CompMode::BR_OTT;
		const float amount = static_cast<float>(threshold) * kPer31;
		out[FX_THRESHOLD] = word(ott ? amount : 1.f - 0.8f * amount);
		out[FX_RATIO] =
		    word(ott ? comp.getUpwardForDisplay() : 0.5f + static_cast<float>(comp.getRatio()) * (kPer31 * 0.5f));
		out[FX_ATTACK] = word(comp.getAttackMS());
		out[FX_RELEASE] = word(comp.getReleaseMS());
		out[FX_BLEND] = word(static_cast<float>(comp.getBlend()) * kPer31);
		const float side = comp.getSidechainForDisplay() * (1.f / kSampleRate);
		out[FX_SIDE_HPF] = word(side / (1.f + side));
		flags |= FXF_COMP | (ott ? FXF_OTT : 0);
	}
	out[FX_FLAGS] = flags;
}

PLACE_SDRAM_TEXT void writeKitFx(GlobalEffectableForClip& of, FxKnobs const& knobs, FxWords& out) {
	uint32_t flags = 0;
	if (const int32_t drive = knobs(params::UNPATCHED_SATURATION); drive != kOff) {
		out[FX_DRIVE] = drive;
		flags |= (static_cast<uint32_t>(of.saturation.type) + 1) << 12;
	}
	// setupFilterSetConfig()
	const int32_t lpf = knobs(params::UNPATCHED_LPF_FREQ), lpfMorph = knobs(params::UNPATCHED_LPF_MORPH);
	const int32_t hpf = knobs(params::UNPATCHED_HPF_FREQ), hpfMorph = knobs(params::UNPATCHED_HPF_MORPH);
	const bool low = of.lpfMode == FilterMode::TRANSISTOR_24DB_DRIVE || lpf < 2147483602 || lpfMorph > kOff;
	const bool high = hpf > kOff || hpfMorph > kOff;
	if (low) {
		out[FX_FILTERS] =
		    getFinalParameterValueExp(paramNeutralValues[params::LOCAL_LPF_FREQ], cableToExpParamShortcut(lpf));
		out[FX_FILTERS + 1] =
		    getFinalParameterValueLinear(paramNeutralValues[params::LOCAL_LPF_RESONANCE],
		                                 cableToLinearParamShortcut(knobs(params::UNPATCHED_LPF_RES)));
		out[FX_FILTERS + 2] = getFinalParameterValueLinear(paramNeutralValues[params::LOCAL_LPF_MORPH],
		                                                   cableToExpParamShortcut(lpfMorph));
	}
	if (high) {
		out[FX_FILTERS + 3] =
		    getFinalParameterValueExp(paramNeutralValues[params::LOCAL_HPF_FREQ], cableToExpParamShortcut(hpf));
		out[FX_FILTERS + 4] =
		    getFinalParameterValueLinear(paramNeutralValues[params::LOCAL_HPF_RESONANCE],
		                                 cableToLinearParamShortcut(knobs(params::UNPATCHED_HPF_RES)));
		out[FX_FILTERS + 5] = getFinalParameterValueLinear(paramNeutralValues[params::LOCAL_HPF_MORPH],
		                                                   cableToExpParamShortcut(hpfMorph));
	}
	static_assert(util::to_underlying(FilterMode::OFF) < 32);
	flags |= static_cast<uint32_t>(low ? of.lpfMode : FilterMode::OFF) << 15
	         | static_cast<uint32_t>(high ? of.hpfMode : FilterMode::OFF) << 20
	         | static_cast<uint32_t>(of.filterRoute) << 25;
	out[FX_FLAGS] |= flags;
}

PLACE_SDRAM_TEXT void writeFxLevels(int32_t postFXVolume, int32_t postReverbVolume, int32_t send, int32_t pan,
                                    bool mono, FxWords& out) {
	const int32_t volume = multiply_32x32_rshift32(postReverbVolume, postFXVolume) << 5;
	int32_t l, r;
	if (!shouldDoPanning(pan, &l, &r)) {
		l = r = 1 << 30;
	}
	constexpr float kPer30 = 1.f / 1073741824.f;
	const float left = static_cast<float>(l) * kPer30, right = static_cast<float>(r) * kPer30;
	const float level = static_cast<float>(volume) * (1.f / 134217728.f);
	float sent = static_cast<float>(multiply_32x32_rshift32(postFXVolume, send) << 5) * kPer31;
	if (mono) { // (panned here, after it, but the reverb hears it panned)
		sent *= left + right;
	}
	out[FX_VOL_L] = word(mono ? level : level * left);
	out[FX_VOL_R] = word(mono ? level : level * right);
	out[FX_SEND] = word(sent);
	out[FX_LOUD] = word(std::log(static_cast<float>(postFXVolume >> 3) + 1e-10f));
	out[FX_CLIP] =
	    word(dsp::soft_ceiling::fullScale * 134217728.f / static_cast<float>(std::max<int32_t>(volume, 1 << 10)));
}

PLACE_SDRAM_TEXT int32_t crushedVolume(ModControllableAudio const& of, FxKnobs const& knobs, int32_t postFXVolume) {
	if (of.crushType != dsp::CrushType::CLASSIC) {
		return postFXVolume;
	}
	const int32_t at = knobs(params::UNPATCHED_BITCRUSHING);
	const int32_t preset = (static_cast<uint32_t>(at) + 2147483648u) >> 29;
	return (at >= kCrushFrom && preset > 4) ? postFXVolume >> (preset - 4) : postFXVolume;
}
} // namespace deluge::share
