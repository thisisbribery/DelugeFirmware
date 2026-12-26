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

// See bribe_sat_host.h.

#include "deluge/drivers/usb/bribe_sat_host.h"
#include "RZA1/system/iodefine.h"
#include "RZA1/usb/r_usb_basic/r_usb_basic_if.h"
#include "RZA1/usb/r_usb_basic/src/driver/inc/r_usb_extern.h"
#include "RZA1/usb/r_usb_basic/src/driver/inc/r_usb_typedef.h"
#include "RZA1/usb/r_usb_basic/src/hw/inc/r_usb_bitdefine.h"
#include "definitions.h"
#include <arm_neon.h>

#define SAT_PIPE 2u
#define SAT_PIPE_BIT (1u << SAT_PIPE)
#define SAT_PARTS BRIBE_SAT_STRIDE // a ring frame: the 4 parts, the kit's 3 channels and a spare word
#define SAT_RING_WORDS 16384u        // power of two: 2048 frames of parts (46 ms), 16384 of 16-bit stereo
#define SAT_RING_MASK (SAT_RING_WORDS - 1u)
#define SAT_RING_FRAMES (SAT_RING_WORDS / satWordsPerFrame)
// Frames in the ring at the start of a render: 4.4 ms, and 1.5 ms more each time it runs dry, up to 8.7 ms. (A render
// takes up to 128, a packet brings 44)
#define SAT_TARGET_LEAST 192
#define SAT_TARGET_STEP 64
#define SAT_TARGET_MOST 384
#define SAT_MAX_PPM 1000.0f
#define SAT_MAX_PACKET 1023u

enum {
	SAT_IDLE = 0,
	SAT_FOUND,    // the device has a stream we can use: SET_INTERFACE to send
	SAT_SETTING,  // SET_INTERFACE sent
	SAT_STARTING, // the pipe runs, no packet yet
	SAT_STREAMING,
	SAT_FAILED,
};

// The stream we found
static uint16_t satDevAddr;
static uint8_t satInterface, satAlt, satEndpoint, satWordsPerFrame = 1; // 1: 16-bit stereo, SAT_PARTS: parts
static uint8_t satChannels; // the stream's: 2, 4 (32-bit parts), 7 (24-bit parts and a kit) or 11 (16-bit, 4 spare)
// An 11-channel stream's sample is a q31 >> this, rounded (the FM-1's usb.c UA_S16_SHIFT): -12 dBFS full scale
#define SAT_S16_SHIFT 14
static uint8_t satMidiDevice;                                           // which hosted MIDI device it is
static uint16_t satMaxPacket;
static volatile uint8_t satState;

// Interrupt -> audio routine
volatile uint8_t bribeSatIsoOn;
// A frame is 1 word, L16 | R16 << 16 (a stereo synth), or SAT_PARTS, one q31 sample of each part (an FM-1)
__attribute__((__section__(".sdram_bss"), aligned(32))) static uint32_t satRing[SAT_RING_WORDS];
static volatile uint32_t satWrite;             // frames ever written
static volatile uint32_t satLoudAt[SAT_PARTS]; // satWrite after the last packet with sound in it, per part
// The lowest of the last channel's 24 bits: the FM-1 sets it in the frame a MARK plays at (its usb.c UA_MARK)
#define SAT_MARK 0x100u
static volatile uint32_t satMarkAt, satMarks; // the frame, and how many so far
static uint32_t satMarksSeen, satRenderFrom; // satRead as this render began
static volatile uint8_t satEverLoud;           // a bit per part: satLoudAt means something
static volatile uint32_t satPackets, satNotReady, satZeroLength;

// Audio routine
static uint8_t satPrimed;
static uint32_t satRead, satFrac, satPrimeFrom, satSamplesWaiting;
static float satFillAverage;
static uint32_t satResyncs;
static uint32_t satTargetFill = SAT_TARGET_LEAST;
static uint32_t satPrimedFrames; // played since it was last primed
// The parts for the render under way, resampled to our clock: frame by frame, a q31 sample of each
__attribute__((__section__(".sdram_bss"), aligned(32))) static int32_t satParts[SSI_TX_BUFFER_NUM_SAMPLES * SAT_PARTS];
static uint32_t satPartsFrames;
static uint32_t satClaimed;
static volatile uint8_t satEpoch;

// UI
static uint8_t satShownState = SAT_IDLE, satNoPacketsShown;

// SET_INTERFACE
static usb_utr_t satCtrlUtr;
static uint16_t satSetup[5];
static uint8_t satCtrlDummy[4];

// ---- descriptors -------------------------------------------------------------------------------------------------

// The first alternate setting of an audio streaming interface with 16-bit stereo or 4 channels of 32-bit PCM (SAT's
// parts) and an isochronous IN endpoint
PLACE_SDRAM_TEXT void bribeSatConfigured(struct usb_utr* ptr, uint16_t devadr, const uint8_t* cfg, int midiDeviceNum) {
	(void)ptr;
	if (satState != SAT_IDLE) {
		return; // one at a time (a second synth on a hub is plain MIDI)
	}
	if (!cfg || cfg[1] != USB_DT_CONFIGURATION) {
		return;
	}
	uint32_t total = cfg[2] | ((uint32_t)cfg[3] << 8);
	if (total > USB_CONFIGSIZE) {
		total = USB_CONFIGSIZE;
	}

	uint8_t inStreaming = 0, formatOk = 0, ifNum = 0, alt = 0, channels = 0;
	uint32_t i = 0;
	while (i + 2 <= total && cfg[i] >= 2 && i + cfg[i] <= total) {
		const uint8_t* d = &cfg[i];
		if (d[1] == USB_DT_INTERFACE && d[0] >= 9) {
			ifNum = d[2];
			alt = d[3];
			inStreaming = (d[5] == 0x01 && d[6] == 0x02 && alt != 0); // audio, streaming, not the zero-bandwidth one
			formatOk = 0;
		}
		else if (inStreaming && d[1] == 0x24 && d[0] >= 8 && d[2] == 0x02) {
			// FORMAT_TYPE: type I, channels, subframe size, bits
			channels = d[4];
			formatOk =
			    (d[3] == 0x01
			     && ((channels == 2 && d[5] == 2 && d[6] == 16)
			         || (channels == BRIBE_SAT_NUM_PARTS && d[5] == 4 && d[6] == 32)
			         || (channels == 7 && d[5] == 3 && d[6] == 24) || (channels == 11 && d[5] == 2 && d[6] == 16)));
		}
		else if (inStreaming && formatOk && d[1] == USB_DT_ENDPOINT && d[0] >= 7 && (d[2] & 0x80)
		         && (d[3] & 0x03) == 0x01) {
			uint16_t maxp = d[4] | ((uint16_t)d[5] << 8);
			if (maxp >= 4 && maxp <= SAT_MAX_PACKET) {
				satDevAddr = devadr;
				satInterface = ifNum;
				satAlt = alt;
				satEndpoint = d[2] & 0x0F;
				satMaxPacket = maxp;
				satWordsPerFrame = (channels == 2) ? 1 : SAT_PARTS;
				satChannels = channels;
				satMidiDevice = (uint8_t)midiDeviceNum;
				satState = SAT_FOUND;
				return;
			}
		}
		i += cfg[i];
	}
}

// ---- the iso pipe ------------------------------------------------------------------------------------------------

PLACE_SDRAM_TEXT static void satPipeStop(void) {
	bribeSatIsoOn = 0;
	USB200.BRDYENB &= (uint16_t)~SAT_PIPE_BIT;
	USB200.NRDYENB &= (uint16_t)~SAT_PIPE_BIT;
	USB200.PIPE2CTR = USB_PID_NAK;
	for (int i = 0; i < 10000 && (USB200.PIPE2CTR & USB_PBUSY); i++) {}
	USB200.D1FIFOSEL = USB_MBW_32; // let go of the pipe
	USB200.PIPE2CTR = USB_ACLRM;
	USB200.PIPE2CTR = 0;
	USB200.BRDYSTS = (uint16_t)(~SAT_PIPE_BIT & BRDYSTS_MASK);
}

PLACE_SDRAM_TEXT static void satPipeStart(void) {
	satPipeStop();

	USB200.PIPESEL = SAT_PIPE;
	USB200.PIPECFG = USB_TYPFIELD_ISO | USB_DBLB | satEndpoint; // DIR 0: in
	USB200.PIPEBUF = USB_BUF_SIZE(1024u) | USB_BUF_NUMB(16u);   // 2 x 1024 bytes: blocks 16..47, clear of the MIDI
	                                                            // pipes' 0..12
	USB200.PIPEMAXP = (uint16_t)((satDevAddr << 12) | satMaxPacket);
	USB200.PIPEPERI = 0; // every frame
	USB200.PIPESEL = 0;

	USB200.PIPE2CTR = USB_ACLRM;
	USB200.PIPE2CTR = 0;

	USB200.D1FIFOSEL = USB_MBW_32 | SAT_PIPE;
	for (int i = 0; i < 1000 && (USB200.D1FIFOSEL & USB_CURPIPE) != SAT_PIPE; i++) {}

	satWrite = 0;
	satPackets = 0;
	satNotReady = 0;
	satZeroLength = 0;
	satPrimed = 0;
	satPrimeFrom = 0;
	satSamplesWaiting = 0;
	satResyncs = 0;
	satEverLoud = 0;
	satNoPacketsShown = 0;

	satState = SAT_STARTING;
	USB200.BRDYSTS = (uint16_t)(~SAT_PIPE_BIT & BRDYSTS_MASK);
	bribeSatIsoOn = 1;
	USB200.BRDYENB |= SAT_PIPE_BIT;
	USB200.PIPE2CTR = USB_PID_BUF;
}

// USB interrupt, BRDY for pipe 2 (status already cleared): up to two packets waiting (double buffer)
void bribeSatIsoBrdy(void) {
	for (int packet = 0; packet < 2; packet++) {
		uint16_t ctr = USB200.D1FIFOCTR;
		if (!(ctr & USB_FRDY)) {
			if (!packet) {
				satNotReady++;
			}
			return;
		}
		uint32_t length = ctr & USB_DTLN;
		if (!length) {
			USB200.D1FIFOCTR = USB_BCLR; // a zero-length packet: release the buffer
			satZeroLength++;
			continue;
		}
		uint32_t w = satWrite;
		uint32_t words = length >> 2;
		uint32_t frames = (satChannels == 2)    ? words
		                  : (satChannels == 7)  ? length / 21u
		                  : (satChannels == 11) ? length / 22u
		                                        : words / 4u; // whole ones
		uint32_t* to = &satRing[(w * satWordsPerFrame) & SAT_RING_MASK];
		w += frames;
		if (satChannels == 11) {
			// 11 x 16 bits: the packet into words, then the first 7 samples back to q31 (the 4 spares: no use yet)
			__attribute__((__section__(".sdram_bss"))) static uint32_t staged16[(SAT_MAX_PACKET + 3u) / 4u];
			for (uint32_t n = 0; n < (length + 3u) >> 2; n++) {
				staged16[n] = USB200.D1FIFO.UINT32;
			}
			const int16_t* s = (const int16_t*)staged16;
			uint32_t any[7] = {};
			for (uint32_t n = frames; n; n--, s += 11) {
				for (uint32_t c = 0; c < 7u; c++) {
					const uint32_t v = (uint32_t)((int32_t)s[c] << SAT_S16_SHIFT);
					to[c] = v;
					any[c] |= v;
				}
				to[7] = 0;
				to += SAT_PARTS;
				if (to == &satRing[SAT_RING_WORDS]) {
					to = satRing;
				}
			}
			for (uint32_t p = 0; p < 7u; p++) {
				if (any[p]) {
					satLoudAt[p] = w;
					satEverLoud |= (uint8_t)(1u << p);
				}
			}
			__asm__ volatile("" ::: "memory");
			satWrite = w;
			satPackets++;
			continue;
		}
		if (satChannels == 7) {
			// 7 x 24 bits: the packet into words, then each sample to the top of a q31
			__attribute__((__section__(".sdram_bss"))) static uint32_t staged[(SAT_MAX_PACKET + 3u) / 4u];
			for (uint32_t n = 0; n < (length + 3u) >> 2; n++) {
				staged[n] = USB200.D1FIFO.UINT32;
			}
			const uint8_t* b = (const uint8_t*)staged;
			// (a frame at a time: 21 bytes looked up into 8 words, where 255 gives a 0. The interrupt handler keeps
			// the vector registers)
			static const uint8_t kPick[32] = {255, 0,  1,  2,  255, 3,  4,  5,  255, 6,  7,  8,  255, 9,   10,  11,
			                                  255, 12, 13, 14, 255, 15, 16, 17, 255, 18, 19, 20, 255, 255, 255, 255};
			const uint8x8_t pick0 = vld1_u8(kPick), pick1 = vld1_u8(kPick + 8), pick2 = vld1_u8(kPick + 16),
			                pick3 = vld1_u8(kPick + 24);
			uint32x4_t anyLow = vdupq_n_u32(0), anyHigh = vdupq_n_u32(0);
			uint32_t* const first = to;
			for (uint32_t n = frames; n; n--, b += 21) {
				const uint8x8x3_t in = {{vld1_u8(b), vld1_u8(b + 8), vld1_u8(b + 16)}};
				const uint32x4_t low = vreinterpretq_u32_u8(vcombine_u8(vtbl3_u8(in, pick0), vtbl3_u8(in, pick1)));
				const uint32x4_t high = vreinterpretq_u32_u8(vcombine_u8(vtbl3_u8(in, pick2), vtbl3_u8(in, pick3)));
				vst1q_u32(to, low);
				vst1q_u32(to + 4, high);
				anyLow = vorrq_u32(anyLow, low);
				anyHigh = vorrq_u32(anyHigh, high);
				to += SAT_PARTS;
				if (to == &satRing[SAT_RING_WORDS]) {
					to = satRing;
				}
			}
			uint32_t any[8];
			vst1q_u32(any, anyLow);
			vst1q_u32(any + 4, anyHigh);
			if (any[6] & SAT_MARK) { // (twice a second)
				to = first;
				for (uint32_t n = frames; n; n--) {
					if (to[6] & SAT_MARK) {
						to[6] &= ~SAT_MARK;
						satMarkAt = w - n;
						satMarks++;
					}
					to += SAT_PARTS;
					if (to == &satRing[SAT_RING_WORDS]) {
						to = satRing;
					}
				}
			}
			any[6] &= ~SAT_MARK;
			for (uint32_t p = 0; p < 7u; p++) {
				if (any[p]) {
					satLoudAt[p] = w;
					satEverLoud |= (uint8_t)(1u << p);
				}
			}
			__asm__ volatile("" ::: "memory");
			satWrite = w;
			satPackets++;
			continue;
		}
		if (satWordsPerFrame == SAT_PARTS) {
			uint32_t any0 = 0, any1 = 0, any2 = 0, any3 = 0;
			for (uint32_t n = frames; n; n--) {
				any0 |= to[0] = USB200.D1FIFO.UINT32;
				any1 |= to[1] = USB200.D1FIFO.UINT32;
				any2 |= to[2] = USB200.D1FIFO.UINT32;
				any3 |= to[3] = USB200.D1FIFO.UINT32;
				to[4] = to[5] = to[6] = to[7] = 0;
				to += SAT_PARTS;
				if (to == &satRing[SAT_RING_WORDS]) {
					to = satRing;
				}
			}
			const uint32_t any[4] = {any0, any1, any2, any3};
			for (uint32_t p = 0; p < 4u; p++) {
				if (any[p]) {
					satLoudAt[p] = w;
					satEverLoud |= (uint8_t)(1u << p);
				}
			}
		}
		else {
			for (uint32_t n = frames; n; n--) {
				*to++ = USB200.D1FIFO.UINT32;
				if (to == &satRing[SAT_RING_WORDS]) {
					to = satRing;
				}
			}
		}
		for (uint32_t n = words - frames * (satChannels == 2 ? 1u : 4u) + ((length & 3u) ? 1u : 0u); n; n--) {
			(void)USB200.D1FIFO.UINT32; // a part frame at the end: dropped
		}
		__asm__ volatile("" ::: "memory");
		satWrite = w;
		satPackets++;
	}
}

// ---- SET_INTERFACE -------------------------------------------------------------------------------------------------

PLACE_SDRAM_TEXT static void satSetInterfaceDone(usb_utr_t* mess, uint16_t unused1, uint16_t unused2) {
	(void)unused1;
	(void)unused2;
	if (satState != SAT_SETTING) {
		return; // detached meanwhile
	}
	if (mess->status == USB_CTRL_END) {
		satPipeStart();
	}
	else {
		satState = SAT_FAILED;
	}
}

PLACE_SDRAM_TEXT static void satSendSetInterface(void) {
	satSetup[0] = USB_SET_INTERFACE | USB_HOST_TO_DEV | USB_STANDARD | USB_INTERFACE;
	satSetup[1] = satAlt;
	satSetup[2] = satInterface;
	satSetup[3] = 0;
	satSetup[4] = satDevAddr;

	satCtrlUtr.p_tranadr = satCtrlDummy;
	satCtrlUtr.complete = (usb_cb_t)&satSetInterfaceDone;
	satCtrlUtr.tranlen = 0;
	satCtrlUtr.keyword = USB_PIPE0;
	satCtrlUtr.p_setup = satSetup;
	satCtrlUtr.segment = USB_TRAN_END;
	satCtrlUtr.ip = USB_CFG_USE_USBIP;
	satCtrlUtr.ipp = usb_hstd_get_usb_ip_adr(USB_CFG_USE_USBIP);

	satState = SAT_SETTING;
	if (usb_hstd_transfer_start(&satCtrlUtr) != USB_OK) {
		satState = SAT_FOUND; // pipe 0 busy: next time round
	}
}

PLACE_SDRAM_TEXT void bribeSatDetached(uint16_t devadr) {
	if (satState == SAT_IDLE || devadr != satDevAddr) {
		return;
	}
	satPipeStop();
	satState = SAT_IDLE;
}

// ---- main loop -----------------------------------------------------------------------------------------------------

PLACE_SDRAM_TEXT void bribeSatRoutine(void) {
	uint8_t state = satState;
	if (state == SAT_FOUND) {
		satSendSetInterface();
		state = satState;
	}
	else if (state == SAT_STARTING && satPackets) {
		satEpoch++;
		if (!satEpoch) {
			satEpoch = 1; // 0 is never a link (share_link.h)
		}
		satState = state = SAT_STREAMING;
	}

	if (!bribeSatMayUseUI()) {
		return;
	}
	if (state != satShownState) {
		if (state == SAT_STREAMING) {
			bribeSatPopup("SAT");
		}
		else if (state == SAT_FAILED) {
			bribeSatPopup("SATE");
		}
		satShownState = state;
	}
	if (state == SAT_STARTING && !satNoPacketsShown && satSamplesWaiting > 44100u) {
		bribeSatPopup("SATN"); // a second with the pipe running and nothing arriving
		satNoPacketsShown = 1;
	}
}

// ---- audio routine -------------------------------------------------------------------------------------------------

int bribeSatStreaming(void) {
	return satState == SAT_STREAMING;
}

int bribeSatLinked(void) {
	return satState == SAT_STREAMING && satWordsPerFrame == SAT_PARTS;
}
int bribeSatKitChannels(void) {
	return bribeSatLinked() && (satChannels == 7 || satChannels == 11);
}
uint32_t bribeSatEpoch(void) {
	return satEpoch;
}
int bribeSatMidiDevice(void) {
	return (satState == SAT_IDLE) ? -1 : satMidiDevice;
}
void bribeSatSetClaimed(uint32_t partMask) {
	satClaimed = partMask;
}

void bribeSatEndRender(void) {
	satPartsFrames = 0;
}
const int32_t* bribeSatPart(uint32_t part, uint32_t numFrames) {
	return (part < SAT_PARTS && numFrames <= satPartsFrames) ? &satParts[part] : 0;
}
int bribeSatPartSounding(uint32_t part) {
	// Anything but digital silence from where we're reading on (and the resampler's few frames before)
	return bribeSatLinked() && satPrimed && ((satEverLoud >> part) & 1u)
	       && (int32_t)(satLoudAt[part] - satRead) > -(int32_t)SSI_TX_BUFFER_NUM_SAMPLES - 4;
}

// Left (shift 0) or right (16) of frame f of a stereo stream
static inline float satSample(uint32_t f, uint32_t shift) {
	return (float)(int16_t)((satRing[f & SAT_RING_MASK] >> shift) & 0xFFFFu);
}
// 4-point Hermite, as the weights of the frames at -1, 0, 1 and 2
static inline void satWeights(float t, float* w) {
	const float t2 = t * t, t3 = t2 * t;
	w[0] = -0.5f * t + t2 - 0.5f * t3;
	w[1] = 1.0f - 2.5f * t2 + 1.5f * t3;
	w[2] = 0.5f * t + 2.0f * t2 - 1.5f * t3;
	w[3] = 0.5f * (t3 - t2);
}
static inline float32x4_t satPartsFrame(uint32_t f, uint32_t half) {
	return vcvtq_f32_s32(vld1q_s32((const int32_t*)&satRing[(f * SAT_PARTS + half * 4u) & SAT_RING_MASK]));
}

// Every part at once (four lanes, then the kit's four when the stream has them). in: the parts no track claims,
// summed, for the USB input
static void satFillParts(int32_t* in, uint32_t numFrames, uint64_t step) {
	int32_t* out = &satParts[satPartsFrames * SAT_PARTS];
	const uint32_t unclaimed = ~satClaimed & ((1u << BRIBE_SAT_NUM_PARTS) - 1u); // (never the kit's channels)
	const uint32_t halves = (satChannels == 7 || satChannels == 11) ? 2u : 1u;
	uint32_t r = satRead, frac = satFrac;
	float32x4_t am1 = satPartsFrame(r - 1, 0), a0 = satPartsFrame(r, 0), a1 = satPartsFrame(r + 1, 0),
	            a2 = satPartsFrame(r + 2, 0);
	if (halves == 2u) {
		float32x4_t bm1 = satPartsFrame(r - 1, 1), b0 = satPartsFrame(r, 1), b1 = satPartsFrame(r + 1, 1),
		            b2 = satPartsFrame(r + 2, 1);
		for (uint32_t i = 0; i < numFrames; i++) {
			float w[4];
			satWeights((float)frac * (1.0f / 4294967296.0f), w);
			float32x4_t y = vmulq_n_f32(a0, w[1]), z = vmulq_n_f32(b0, w[1]);
			y = vmlaq_n_f32(y, am1, w[0]);
			z = vmlaq_n_f32(z, bm1, w[0]);
			y = vmlaq_n_f32(y, a1, w[2]);
			z = vmlaq_n_f32(z, b1, w[2]);
			y = vmlaq_n_f32(y, a2, w[3]);
			z = vmlaq_n_f32(z, b2, w[3]);
			vst1q_s32(out, vcvtq_s32_f32(y)); // (saturates: Hermite can overshoot)
			vst1q_s32(out + 4, vcvtq_s32_f32(z));
			out += SAT_PARTS;
			const uint64_t next = (uint64_t)frac + step;
			frac = (uint32_t)next;
			for (uint32_t n = (uint32_t)(next >> 32); n; n--) {
				r++;
				am1 = a0, a0 = a1, a1 = a2;
				bm1 = b0, b0 = b1, b1 = b2;
				a2 = satPartsFrame(r + 2, 0);
				b2 = satPartsFrame(r + 2, 1);
			}
		}
	}
	else {
		for (uint32_t i = 0; i < numFrames; i++) {
			float w[4];
			satWeights((float)frac * (1.0f / 4294967296.0f), w);
			float32x4_t y = vmulq_n_f32(a0, w[1]);
			y = vmlaq_n_f32(y, am1, w[0]);
			y = vmlaq_n_f32(y, a1, w[2]);
			y = vmlaq_n_f32(y, a2, w[3]);
			vst1q_s32(out, vcvtq_s32_f32(y));
			vst1q_s32(out + 4, vdupq_n_s32(0));
			out += SAT_PARTS;
			const uint64_t next = (uint64_t)frac + step;
			frac = (uint32_t)next;
			for (uint32_t n = (uint32_t)(next >> 32); n; n--) {
				r++;
				am1 = a0, a0 = a1, a1 = a2;
				a2 = satPartsFrame(r + 2, 0);
			}
		}
	}
	satRead = r;
	satFrac = frac;

	out = &satParts[satPartsFrames * SAT_PARTS];
	for (uint32_t i = 0; i < numFrames; i++) {
		int64_t sum = 0;
		if (unclaimed) {
			for (uint32_t p = 0; p < BRIBE_SAT_NUM_PARTS; p++) {
				sum += ((unclaimed >> p) & 1u) ? out[i * SAT_PARTS + p] : 0;
			}
			sum *= 2; // (the parts come with 18 dB of headroom)
			sum = (sum > INT32_MAX) ? INT32_MAX : (sum < INT32_MIN) ? INT32_MIN : sum;
		}
		in[2 * i] = in[2 * i + 1] = (int32_t)sum;
	}
	satPartsFrames += numFrames;
}

// 16-bit stereo -> q31, as a USB host's 16-bit audio lands in the input ring
PLACE_SDRAM_TEXT static void satFillStereo(int32_t* in, uint32_t numFrames, uint64_t step) {
	uint32_t r = satRead, frac = satFrac;
	for (uint32_t i = 0; i < numFrames; i++) {
		float w[4];
		satWeights((float)frac * (1.0f / 4294967296.0f), w);
		for (uint32_t shift = 0; shift <= 16; shift += 16) {
			const float y = w[0] * satSample(r - 1, shift) + w[1] * satSample(r, shift) + w[2] * satSample(r + 1, shift)
			                + w[3] * satSample(r + 2, shift);
			*in++ = (int32_t)(y * 65536.0f); // (float to int saturates on the A9)
		}
		const uint64_t next = (uint64_t)frac + step;
		r += (uint32_t)(next >> 32);
		frac = (uint32_t)next;
	}
	satRead = r;
	satFrac = frac;
}

int bribeSatMark(int32_t* inFrames) {
	const uint32_t marks = satMarks;
	if (marks == satMarksSeen) {
		return 0;
	}
	satMarksSeen = marks;
	*inFrames = (int32_t)(satMarkAt - satRenderFrom);
	return satPrimed;
}
uint32_t bribeSatTargetFill(void) {
	return satTargetFill;
}

int bribeSatFill(int32_t* in, uint32_t numFrames) {
	uint8_t state = satState;
	if (state != SAT_STREAMING && state != SAT_STARTING) {
		return 0;
	}
	uint32_t w = satWrite;
	__asm__ volatile("" ::: "memory");

	if (!satPrimed) {
		satSamplesWaiting += numFrames;
		if ((int32_t)(w - satPrimeFrom) < (int32_t)satTargetFill + 64) {
			return 0;
		}
		satRead = w - satTargetFill;
		satFrac = 0;
		satFillAverage = (float)satTargetFill;
		satPrimed = 1;
		satPrimedFrames = 0;
	}

	int32_t fill = (int32_t)(w - satRead);
	if (fill < (int32_t)numFrames + 4 || fill > (int32_t)SAT_RING_FRAMES - 256) {
		satResyncs++; // ran dry or overflowed: start again from the latest audio
		// (not in its first second: a stream starts unevenly)
		if (fill < (int32_t)numFrames + 4 && satPrimedFrames > 44100 && satTargetFill < SAT_TARGET_MOST) {
			satTargetFill += SAT_TARGET_STEP;
		}
		satPrimed = 0;
		satPrimeFrom = w;
		return 0;
	}

	satPrimedFrames += numFrames;
	if (satPartsFrames == 0) { // (it comes in two where the input ring wraps)
		satRenderFrom = satRead;
	}
	satFillAverage += 0.02f * ((float)fill - satFillAverage);
	float ppm = satFillAverage - (float)satTargetFill; // 1 ppm per frame off target
	if (ppm > SAT_MAX_PPM) {
		ppm = SAT_MAX_PPM;
	}
	else if (ppm < -SAT_MAX_PPM) {
		ppm = -SAT_MAX_PPM;
	}
	const uint64_t step = 0x100000000ull + (int64_t)(ppm * 4294.967296f);

	if (satWordsPerFrame == SAT_PARTS) {
		if (satPartsFrames + numFrames > SSI_TX_BUFFER_NUM_SAMPLES) {
			return 0; // (never: a render is at most that long)
		}
		satFillParts(in, numFrames, step);
	}
	else {
		satFillStereo(in, numFrames, step);
	}
	return 1;
}
