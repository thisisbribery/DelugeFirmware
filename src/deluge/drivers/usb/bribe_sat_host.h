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
//  - 11 channels of 16 bits: an FM-1 running the Bribe Link firmware, one or two for each track it plays and each kit
//    (share_link.cpp says which). Each is played by the track itself (share_link.h)
//  - 4 channels of 32 bits: an FM-1's own firmware for this, its keys only. Heard as one, like the next
//  - 16-bit stereo (any class-compliant full-speed synth): USB input 1 (usb_audio.cpp's ring, which nothing else uses
//    while the Deluge is a host), mixed into the outputs or into an audio track set to it
//
// The USB interrupt starts the DMA on each packet (from D1FIFO, which the host stack never uses), and the audio routine
// unpacks them into a ring.
// The synth's clock and ours differ by some ppm, so the audio routine reads the ring at a rate steered by how full it
// is (4-point Hermite interpolation, a few hundred ppm at most). Pipe 2 is the iso pipe: host MIDI receive starts at
// pipe 3 instead (r_usb_hmidi_config.h).

// The channels of an FM-1's stream, at the Deluge's own sample level. By fours, so that a set of them with nothing
// sounding costs nothing. (The stereo ones' right is the next)
#define BRIBE_SAT_NUM_PARTS 11u
#define BRIBE_SAT_SEND_PART 10u // every kit's reverb send. Before it, five pairs for whatever it plays
#define BRIBE_SAT_STRIDE 4u     // from a sample of a part to its next, as bribeSatPart() gives them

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
// SATELLITE in the community features: off, a device's audio stream is left alone and pipe 2 is MIDI's if it needs it
int bribeSatEnabled(void);

// Whether a stream is running, and whether it's an FM-1's parts
int bribeSatStreaming(void);
int bribeSatLinked(void);
// Counts the links made since power-on (1 up; 0 before any): a new one means the synth knows nothing we sent it before
uint32_t bribeSatEpoch(void);
// The hosted MIDI device that FM-1 is (an index into connectedUSBMIDIDevices[0]), -1 if none
int bribeSatMidiDevice(void);

// Audio routine (usb_audio fillInputRing): fills the next numFrames of USB input 1, interleaved L/R q31 like the SSI
// RX buffer, or of the parts. Returns 0 if it wrote nothing, and the caller fills silence
int bribeSatFill(int32_t* in, uint32_t numFrames);
// The first of this render's frames that's from the last marked one on (numFrames: none is; bribeSatMark() says when
// there's been one). What these parts (a bit each) have is of another kind from there, so the frames about it are made
// again, each only of what's on its own side
uint32_t bribeSatJoin(uint32_t parts, uint32_t numFrames);
// How many frames of it are held back, for the USB's unevenness: part of the delay from a note to its sound
uint32_t bribeSatTargetFill(void);
// Whether the FM-1 has marked a frame since last asked, and how many after the start of the render under way it plays
int bribeSatMark(int32_t* inFrames);
// A part's numFrames q31 samples for the render under way, BRIBE_SAT_STRIDE apart. NULL: silence
const int32_t* bribeSatPart(uint32_t part, uint32_t numFrames);
// After the render: the parts have been played (so an offline render never gets them)
void bribeSatEndRender(void);
// Whether a part's stream has anything but digital silence coming up
int bribeSatPartSounding(uint32_t part);

// C++ side (bribe_sat_ui.cpp)
void bribeSatPopup(const char* text);
void bribeSatPopupVersion(void); // the FM-1's firmware and this one don't go together
int bribeSatMayUseUI(void);

#ifdef __cplusplus
}
#endif
