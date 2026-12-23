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

#include <stdint.h>

// Bribe Link SAT: audio back from a hosted USB synth.
//
// When the Deluge is the USB host and the device it hosts has a UAC1 audio stream to the host (isochronous IN) next to
// its MIDI port, the Deluge selects that stream. Two kinds:
//  - 4 channels of 32 bits: an FM-1 running the SAT firmware, a channel per part. Each part is rendered by the synth
//    track in SYNTH MODE SAT that plays it (sat_link.h, Sound::renderSat); parts no track plays are mixed into USB
//    input 1, so the FM-1's own keys are still heard
//  - 16-bit stereo (any class-compliant full-speed synth): USB input 1 (usb_audio.cpp's ring, which nothing else uses
//    while the Deluge is a host), mixed into the outputs or into an audio track set to it
//
// The packets are read from the USB FIFO in the USB interrupt (D1FIFO, which the host stack never uses), into a ring.
// The synth's clock and ours differ by some ppm, so the audio routine reads the ring at a rate steered by how full it
// is (4-point Hermite interpolation, a few hundred ppm at most). Pipe 2 is the iso pipe: host MIDI receive starts at
// pipe 3 instead (r_usb_hmidi_config.h).

#define BRIBE_SAT_NUM_PARTS 4u
// A frame of the parts as bribeSatPart() gives them: the four parts, then (7-channel streams, an FM-1 with Bribe Link kit
// rows) a kit's left, right and reverb send, at the Deluge's own sample level, then nothing
#define BRIBE_SAT_STRIDE 8u
#define BRIBE_SAT_KIT_PART 4u

#ifdef __cplusplus
extern "C" {
#endif

struct usb_utr;

// From the host MIDI driver (task context)
void bribeSatConfigured(struct usb_utr* ptr, uint16_t devadr, const uint8_t* configDescriptor, int midiDeviceNum);
void bribeSatDetached(uint16_t devadr);

// From the USB interrupt: is the iso pipe running, and read its packets
extern volatile uint8_t bribeSatIsoOn;
void bribeSatIsoBrdy(void);

// Main loop (MIDIDeviceManager::slowRoutine)
void bribeSatRoutine(void);

// Whether a stream is running, whether it's an FM-1's four parts, and whether it has a kit's three channels too
int bribeSatStreaming(void);
int bribeSatLinked(void);
int bribeSatKitChannels(void);
// Counts the links made since power-on (1 up; 0 before any): a new one means the synth knows nothing we sent it before
uint32_t bribeSatEpoch(void);
// The hosted MIDI device it is (an index into connectedUSBMIDIDevices[0]), -1 if none
int bribeSatMidiDevice(void);

// Audio routine (usb_audio fillInputRing): fills the next numFrames of USB input 1, interleaved L/R q31 like the SSI
// RX buffer, and of the parts. Returns 0 if it wrote nothing, and the caller fills silence
int bribeSatFill(int32_t* in, uint32_t numFrames);
// How many frames of it are held back, for the USB's unevenness: part of the delay from a note to its sound
uint32_t bribeSatTargetFill(void);
// Whether the FM-1 has marked a frame since last asked, and how many after the start of the render under way it plays
int bribeSatMark(int32_t* inFrames);
// A part's numFrames q31 samples for the render under way, BRIBE_SAT_STRIDE apart. NULL: no audio this render
const int32_t* bribeSatPart(uint32_t part, uint32_t numFrames);
// After the render: the parts have been played (so an offline render never gets them)
void bribeSatEndRender(void);
// Whether a part's stream has anything but digital silence coming up
int bribeSatPartSounding(uint32_t part);
// The parts synth tracks play: kept out of USB input 1
void bribeSatSetClaimed(uint32_t partMask);

// C++ side (bribe_sat_ui.cpp)
void bribeSatPopup(const char* text);
int bribeSatMayUseUI(void);

#ifdef __cplusplus
}
#endif
