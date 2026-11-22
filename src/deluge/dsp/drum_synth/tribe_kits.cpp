/*
 * TRIBE's built in kits.
 *
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/drum_synth.h"

namespace deluge::dsp::drum_synth {

namespace {
// Knob order: MORPH, TONE, SWEEP, SWEEP TIME, DRIVE, ATTACK, NOISE, NOISE TONE, NOISE DECAY, DECAY, SPREAD, CHARACTER.
// 64 is the machine's own setting for every knob but MORPH, DRIVE, CHARACTER and the kick's NOISE (its sub). Where
// the machines' own knobs land, measured against recordings of them: the 808 kick's decay at 5 is 64 here, at 0 about
// 20; the 909 kick's tune 0, 3, 7 and 10 are SWEEP TIME 30, 50, 78 and 100; the 808's closed hat is HAT DECAY 8 and
// its open hat 16 to 64; the 909's closed hat 12 to 44, its open hat 48 to 64.
using K = std::array<uint8_t, tribe::NUM_KNOBS>;
/// The kicks sit on G1 (49 Hz), where both machines' kicks measured
constexpr TribeRow kick(K k, int16_t transpose = -29, uint8_t crush = 0, bool punch = false) {
	return {Engine::TR_KICK, k, crush, punch, transpose, false, "KICK"};
}
constexpr TribeRow snare(K k, int16_t transpose = -7, uint8_t crush = 0, bool punch = false) {
	return {Engine::TR_SNARE, k, crush, punch, transpose, false, "SNARE"};
}
constexpr TribeRow clap(K k, int16_t transpose = 0, uint8_t crush = 0) {
	return {Engine::TR_CLAP, k, crush, false, transpose, false, "CLAP"};
}
constexpr TribeRow tom(K k, int16_t transpose = -11, char const* name = "TOM") {
	return {Engine::TR_TOM, k, 0, false, transpose, false, name};
}
constexpr TribeRow rim(K k, int16_t transpose = 0, char const* name = "RIM") {
	return {Engine::TR_RIM, k, 0, false, transpose, false, name};
}
constexpr TribeRow hat(K k, char const* name, int16_t transpose = 0, uint8_t crush = 0) {
	return {Engine::TR_HAT, k, crush, false, transpose, true, name};
}
constexpr TribeRow cymbal(K k, int16_t transpose = 0, uint8_t crush = 0, char const* name = "CYM") {
	return {Engine::TR_CYMBAL, k, crush, false, transpose, false, name};
}
constexpr TribeRow cowbell(K k, int16_t transpose = 0) {
	return {Engine::TR_COWBELL, k, 0, false, transpose, false, "BELL"};
}
} // namespace

const TribeKit kTribeKits[] = {
    // TRIBE: the hybrid. An 808 body with some of the 909's sweep and click on the kick, a 909 snare, an 808 clap,
    // rim and tom, 909-leaning hats and cymbal.
    {"TRIBE",
     {{
         kick({40, 64, 64, 64, 40, 64, 0, 64, 64, 50, 64, 0}),
         snare({100, 64, 64, 64, 30, 64, 64, 64, 64, 64, 64, 0}),
         hat({110, 64, 64, 64, 20, 64, 64, 64, 64, 28, 64, 64}, "CH"),
         hat({110, 64, 64, 64, 20, 64, 64, 64, 64, 60, 64, 64}, "OH"),
         rim({20, 64, 64, 64, 30, 64, 64, 64, 64, 64, 64, 0}),
         tom({50, 64, 64, 64, 30, 64, 64, 64, 64, 64, 64, 64}),
         clap({30, 64, 64, 64, 30, 64, 64, 64, 64, 64, 64, 64}),
         cymbal({90, 64, 64, 64, 20, 64, 64, 64, 64, 64, 64, 64}),
     }}},
    // 808: every voice at the 808 end and its knobs at the machine's middle, the cowbell in for the cymbal
    {"808",
     {{
         kick({0, 64, 64, 64, 0, 64, 0, 64, 64, 64, 64, 0}),
         snare({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 0}),
         hat({0, 64, 64, 64, 0, 64, 64, 64, 64, 8, 64, 64}, "CH"),
         hat({0, 64, 64, 64, 0, 64, 64, 64, 64, 48, 64, 64}, "OH"),
         rim({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 0}),
         tom({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 64}),
         clap({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 64}),
         cowbell({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 64}),
     }}},
    // 909: every voice at the 909 end
    {"909",
     {{
         kick({127, 64, 64, 64, 20, 64, 0, 64, 64, 64, 64, 0}),
         snare({127, 64, 64, 64, 10, 64, 64, 64, 64, 64, 64, 0}),
         hat({127, 64, 64, 64, 0, 64, 64, 64, 64, 34, 64, 64}, "CH"),
         hat({127, 64, 64, 64, 0, 64, 64, 64, 64, 58, 64, 64}, "OH"),
         rim({127, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 0}),
         tom({127, 64, 64, 64, 10, 64, 64, 64, 64, 64, 64, 64}),
         clap({127, 64, 64, 64, 10, 64, 64, 64, 64, 64, 64, 64}),
         cymbal({127, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 64}),
     }}},
    // MIAMI: the long 808 boom, a bright snappy snare, the clave for the rim, the tom up as a conga
    {"MIAMI",
     {{
         kick({0, 60, 64, 64, 20, 64, 0, 64, 64, 96, 80, 0}),
         snare({0, 90, 64, 64, 20, 64, 90, 70, 64, 64, 64, 0}, -5),
         hat({0, 64, 64, 64, 0, 64, 64, 64, 64, 8, 64, 64}, "CH"),
         hat({0, 64, 64, 64, 0, 64, 64, 64, 64, 30, 64, 64}, "OH"),
         rim({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 127}, 0, "CLAV"),
         tom({0, 64, 64, 64, 0, 64, 0, 64, 64, 50, 64, 64}, 7, "CONGA"),
         clap({0, 64, 64, 64, 20, 64, 80, 64, 70, 64, 64, 64}),
         cowbell({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 64}),
     }}},
    // TECHNO: a driven 909 kick tuned long, a dark square sub at its own pitch under it, 909 snare and clap, hats
    // tight and bright, the ride
    {"TECHNO",
     {{
         kick({127, 60, 64, 72, 75, 85, 45, 20, 100, 56, 64, 0}, -29, 0, true),
         snare({127, 64, 64, 64, 40, 64, 80, 64, 64, 64, 64, 0}),
         hat({127, 72, 64, 64, 20, 64, 64, 64, 64, 30, 64, 64}, "CH"),
         hat({127, 72, 64, 64, 20, 64, 64, 64, 64, 56, 64, 64}, "OH"),
         rim({127, 64, 64, 64, 20, 64, 64, 64, 64, 64, 64, 0}),
         tom({127, 64, 70, 64, 30, 64, 64, 64, 64, 64, 64, 64}, -17, "LTOM"),
         clap({127, 70, 64, 64, 40, 64, 90, 64, 64, 64, 64, 64}),
         cymbal({127, 40, 64, 64, 10, 64, 40, 80, 50, 80, 50, 90}, 0, 0, "RIDE"),
     }}},
    // HOUSE: the 909 with Punch on the kick, a loose clap, an open hat for the offbeats, a crash
    {"HOUSE",
     {{
         kick({120, 70, 64, 64, 40, 70, 0, 64, 64, 64, 64, 0}, -29, 0, true),
         snare({110, 64, 64, 64, 30, 64, 64, 64, 64, 64, 64, 0}),
         hat({127, 64, 64, 64, 10, 64, 64, 64, 64, 32, 64, 64}, "CH"),
         hat({127, 64, 64, 64, 10, 64, 64, 64, 64, 60, 64, 64}, "OH"),
         rim({110, 64, 64, 64, 10, 64, 64, 64, 64, 64, 64, 0}),
         tom({110, 64, 64, 64, 20, 64, 64, 64, 64, 64, 64, 64}),
         clap({110, 64, 64, 64, 30, 64, 70, 64, 64, 64, 40, 64}),
         cymbal({127, 90, 64, 64, 10, 64, 90, 64, 64, 76, 64, 64}, 0, 0, "CRASH"),
     }}},
    // ELECTRO: a short, droopy 808 kick, a high snappy snare, a syndrum zap on the tom
    {"ELECTRO",
     {{
         kick({0, 80, 100, 50, 30, 90, 0, 64, 64, 30, 64, 0}),
         snare({0, 100, 64, 64, 30, 64, 100, 80, 64, 64, 64, 0}, -3),
         hat({0, 64, 64, 64, 0, 64, 64, 64, 64, 8, 64, 64}, "CH"),
         hat({0, 64, 64, 64, 0, 64, 64, 64, 64, 28, 64, 64}, "OH"),
         rim({0, 64, 64, 64, 20, 64, 64, 64, 64, 64, 64, 0}),
         tom({0, 64, 64, 64, 20, 64, 30, 64, 64, 70, 64, 20}, -7, "ZAP"),
         clap({0, 64, 64, 64, 20, 64, 64, 64, 64, 64, 64, 64}),
         cowbell({0, 64, 64, 64, 10, 64, 64, 64, 64, 64, 64, 64}),
     }}},
    // TRAP: an 808 that holds and rings with a sub an octave under it, a cracking hybrid snare, a wide clap,
    // rapid-fire 909 hats
    {"TRAP",
     {{
         kick({10, 50, 70, 64, 60, 64, 35, 30, 64, 104, 96, 15}),
         snare({40, 90, 64, 64, 50, 80, 110, 80, 60, 50, 64, 0}, -4),
         hat({120, 90, 64, 64, 10, 80, 64, 64, 64, 24, 64, 64}, "CH"),
         hat({120, 90, 64, 64, 10, 64, 64, 64, 64, 52, 64, 64}, "OH"),
         rim({0, 64, 64, 64, 0, 64, 64, 64, 64, 64, 64, 127}, 0, "CLAV"),
         tom({0, 64, 64, 64, 0, 64, 0, 64, 64, 50, 64, 64}, 5, "CONGA"),
         clap({20, 64, 64, 64, 30, 64, 90, 64, 64, 64, 30, 64}),
         cymbal({20, 64, 64, 64, 0, 64, 64, 64, 64, 60, 64, 64}),
     }}},
    // HARDGROOVE: everything 909 and driven, a square sub growling under the kick, the snare's snappy ringing, the
    // hats crushed a little
    {"HARDGROOVE",
     {{
         kick({127, 70, 70, 64, 105, 100, 60, 25, 100, 52, 64, 25}, -29, 0, true),
         snare({127, 70, 64, 64, 90, 80, 80, 64, 64, 60, 64, 40}),
         hat({127, 80, 64, 64, 50, 80, 80, 64, 64, 28, 64, 64}, "CH", 0, 30),
         hat({127, 80, 64, 64, 50, 64, 80, 64, 64, 56, 64, 64}, "OH", 0, 30),
         rim({127, 64, 64, 64, 80, 80, 64, 64, 64, 64, 64, 0}),
         tom({127, 64, 80, 64, 60, 70, 64, 64, 64, 64, 64, 50}, -15, "LTOM"),
         clap({127, 64, 64, 64, 70, 80, 70, 64, 64, 64, 30, 64}),
         cymbal({127, 50, 64, 64, 40, 64, 60, 80, 50, 76, 50, 100}, 0, 30, "RIDE"),
     }}},
    // LOFI: half way between the machines and through the crusher, as if sampled off a tape of both
    {"LOFI",
     {{
         kick({64, 50, 64, 64, 50, 64, 0, 64, 64, 56, 64, 0}, -29, 50),
         snare({64, 50, 64, 64, 40, 64, 70, 40, 64, 64, 64, 0}, -7, 70),
         hat({64, 50, 64, 64, 20, 64, 64, 40, 64, 20, 64, 64}, "CH", 0, 80),
         hat({64, 50, 64, 64, 20, 64, 64, 40, 64, 54, 64, 64}, "OH", 0, 80),
         {Engine::TR_RIM, {64, 64, 64, 64, 30, 64, 64, 64, 64, 64, 64, 0}, 70, false, 0, false, "RIM"},
         {Engine::TR_TOM, {64, 50, 64, 64, 30, 64, 64, 40, 64, 64, 64, 64}, 60, false, -12, false, "TOM"},
         clap({64, 40, 64, 64, 30, 64, 64, 40, 64, 64, 50, 64}, 0, 70),
         cymbal({64, 50, 64, 64, 20, 64, 64, 64, 64, 64, 64, 64}, 0, 80),
     }}},
    // INDUSTRIAL: past both machines: a square kick folded and subbed, the snare's snappy self-ringing, ring
    // modulated metal, all driven into the stops
    {"INDUSTRIAL",
     {{
         kick({100, 110, 110, 80, 127, 127, 80, 60, 70, 70, 90, 90}, -29, 30, true),
         snare({127, 100, 110, 64, 127, 110, 127, 90, 80, 70, 100, 110}, -7, 40, true),
         hat({127, 100, 110, 50, 120, 100, 110, 100, 64, 30, 110, 127}, "CH", 0, 60),
         hat({127, 100, 110, 50, 120, 90, 110, 100, 64, 60, 110, 127}, "OH", 0, 60),
         rim({100, 100, 110, 64, 127, 110, 110, 90, 90, 80, 110, 60}),
         tom({100, 90, 120, 90, 120, 110, 100, 80, 80, 80, 110, 10}, -12, "TOM"),
         clap({90, 90, 100, 100, 120, 110, 110, 100, 90, 64, 100, 110}, 0, 50),
         cowbell({127, 90, 110, 64, 120, 110, 100, 100, 90, 70, 100, 127}),
     }}},
};

const int32_t kNumTribeKits = sizeof(kTribeKits) / sizeof(kTribeKits[0]);

} // namespace deluge::dsp::drum_synth
