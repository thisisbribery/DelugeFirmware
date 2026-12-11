/*
 * Copyright © 2024 Synthstrom Audible Limited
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

#include "usb_common.h"
#include "io/midi/midi_engine.h"
#include "timers_interrupts/timers_interrupts.h"

void MIDICableUSB::connectedNow(int32_t midiDeviceNum) {
	connectionFlags |= (1 << midiDeviceNum);
	needsToSendMCMs = 2;
}

void MIDICableUSB::sendMCMsNowIfNeeded() {
	if (needsToSendMCMs) {
		needsToSendMCMs--;
		if (!needsToSendMCMs) {
			sendAllMCMs();
		}
	}
}

void MIDICableUSB::sendMessage(MIDIMessage message) {
	if (!connectionFlags) {
		return;
	}

	int32_t ip = 0;

	uint32_t fullMessage = setupUSBMessage(message);

	for (int32_t d = 0; d < MAX_NUM_USB_MIDI_DEVICES; d++) {
		if (connectionFlags & (1 << d)) {
			ConnectedUSBMIDIDevice* connectedDevice = &connectedUSBMIDIDevices[ip][d];
			if (connectedDevice->canHaveMIDISent) {
				uint32_t channeledMessage = fullMessage | (portNumber << 4);
				// The MIDI/gate output timer ISR writes to this buffer too
				CriticalSectionGuard guard;
				connectedDevice->bufferMessage(channeledMessage);
			}
		}
	}
}

size_t MIDICableUSB::sendBufferSpace() const {
	int32_t ip = 0;
	ConnectedUSBMIDIDevice* connectedDevice = nullptr;

	// find the connected device for this specific device. Note that virtual
	// port number is specified as part of the message, implemented below.
	for (int32_t d = 0; d < MAX_NUM_USB_MIDI_DEVICES; d++) {
		if (connectionFlags & (1 << d)) {
			connectedDevice = &connectedUSBMIDIDevices[ip][d];
			break;
		}
	}

	if (!connectedDevice) {
		return 0;
	}

	return connectedDevice->sendBufferSpace();
}

extern bool developerSysexCodeReceived;

void MIDICableUSB::sendSysex(const uint8_t* data, int32_t len) {
	if (len < 6 || data[0] != 0xf0 || data[len - 1] != 0xf7) {
		return;
	}

	int32_t ip = 0;
	ConnectedUSBMIDIDevice* connectedDevice = nullptr;

	// find the connected device for this specific device. Note that virtual
	// port number is specified as part of the message, implemented below.
	for (int32_t d = 0; d < MAX_NUM_USB_MIDI_DEVICES; d++) {
		if (connectionFlags & (1 << d)) {
			connectedDevice = &connectedUSBMIDIDevices[ip][d];
			break;
		}
	}

	if (!connectedDevice) {
		return;
	}

	// While we are standardizing on using the 4 byte Synthstrom Deluge in our messages, it is possible that client
	// programs have not been updated yet, so if we get a SysEx request with 0x7D as the ID, we respond in-kind. This
	// involves skipping the the first 5 bytes and sending 0xF0, 0x7D instead.
	const bool developerId = developerSysexCodeReceived && (data[1] != 0x7D);

	// The whole message goes into the send ring under one lock: the MIDI/gate output timer ISR writes to the same ring
	// (clock, notes), and a packet of its landing inside a sysex, or the ring filling part way through one, cut
	// messages short on the host. If there isn't room for all of it, none of it is sent.
	CriticalSectionGuard guard;
	connectedDevice->bufferSysex(data, len, portNumber << 4, developerId);
}

bool MIDICableUSB::wantsToOutputMIDIOnChannel(MIDIMessage message, int32_t filter) const {
	if (message.isSystemMessage()) {
		return sendClock;
	}
	else {
		return MIDICable::wantsToOutputMIDIOnChannel(message, filter);
	}
}
