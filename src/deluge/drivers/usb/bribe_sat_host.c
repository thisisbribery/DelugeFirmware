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
#include "OSLikeStuff/timers_interrupts/timers_interrupts.h"
#include "RZA1/cache/cache.h"
#include "RZA1/compiler/asm/inc/asm.h"
#include "RZA1/cpu_specific.h"
#include "RZA1/system/iodefine.h"
#include "RZA1/usb/r_usb_basic/r_usb_basic_if.h"
#include "RZA1/usb/r_usb_basic/src/driver/inc/r_usb_extern.h"
#include "RZA1/usb/r_usb_basic/src/driver/inc/r_usb_typedef.h"
#include "RZA1/usb/r_usb_basic/src/hw/inc/r_usb_bitdefine.h"
#include "definitions.h"
#include "deluge/drivers/dmac/dmac.h"
#include <arm_neon.h>

extern uint16_t g_usb_hstd_use_pipe[]; // a bit for each pipe a MIDI device has

#define SAT_PIPE 2u
#define SAT_PIPE_BIT (1u << SAT_PIPE)
#define SAT_PARTS BRIBE_SAT_NUM_PARTS
#define SAT_FRAME 16u         // a ring frame of parts, in 16-bit samples: the parts, then nothing
#define SAT_GROUPS 3u         // the parts by fours, as they're resampled: one with nothing sounding is left out
#define SAT_RING_WORDS 16384u // power of two: 2048 frames of parts (46 ms), 16384 of 16-bit stereo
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
	SAT_OTHER, // an FM-1 whose Bribe Link firmware is older than this: its tracks play here
};

// The stream we found
static uint16_t satDevAddr;
static uint8_t satInterface, satAlt, satEndpoint, satWordsPerFrame = 1; // 1: 16-bit stereo, SAT_FRAME / 2: parts
static uint8_t satChannels;   // the stream's: 2, 4 (32 bits: an FM-1's own parts, heard as one) or SAT_PARTS (16 bits)
static uint8_t satMidiDevice; // which hosted MIDI device it is
static uint16_t satMaxPacket;
static volatile uint8_t satState;

// Interrupt -> audio routine
volatile uint8_t bribeSatIsoOn;
// A frame is 1 word, L16 | R16 << 16 (a stereo synth), or SAT_FRAME samples of 16 bits (an FM-1's parts)
__attribute__((__section__(".sdram_bss"), aligned(32))) static uint32_t satRing[SAT_RING_WORDS];
static volatile uint32_t satWrite;             // frames ever written
static volatile uint32_t satLoudAt[SAT_PARTS]; // satWrite after the last packet with sound in it, per part
// The lowest bit of the last part's samples (BRIBE_SAT_SEND_PART): the FM-1 sets it in the frame a MARK plays at (its
// usb.c UA_MARK), and clears it in every other
#define SAT_MARK 1
static volatile uint32_t satMarkAt, satMarks; // the frame, and how many so far
static uint32_t satMarksSeen, satRenderFrom;  // satRead as this render began
static volatile uint16_t satEverLoud;         // a bit per part: satLoudAt means something
static volatile uint32_t satPackets;

// Packets, moved here as they come and unpacked into the ring by bribeSatFill(). The DMA moves them (USB audio's
// channel for audio from a host, which nothing uses while we're the host): reading the FIFO a word at a time held the
// CPU up for the whole packet, every ms. Should it ever get stuck, the CPU reads them instead from then on. Room for 64
// ms of them, more than the ring has
#define SAT_QUEUE 64u
#define SAT_QUEUE_WORDS 256u
__attribute__((__section__(".sdram_bss"), aligned(32))) static uint32_t satQueue[SAT_QUEUE][SAT_QUEUE_WORDS];
static uint16_t satLengths[SAT_QUEUE];           // in bytes
static volatile uint32_t satQueued, satUnpacked; // packets ever
static volatile uint8_t satMoving;               // the DMA has a packet
static uint8_t satCpuReads;                      // the DMA got stuck once
static uint32_t satMovingFor;                    // samples
#define SAT_STUCK 441u
#define SAT_DMA DMACn(USB_AUDIO_RX_DMA_CHANNEL)

// Audio routine
static uint8_t satPrimed;
static uint32_t satRead, satFrac, satPrimeFrom, satSamplesWaiting;
static float satFillAverage;
static uint32_t satResyncs;
static uint32_t satTargetFill = SAT_TARGET_LEAST;
static uint32_t satPrimedFrames; // played since it was last primed
static uint8_t satRanDry; // the ring did: more of a cushion once there's more to play (none comes after an unplug)
// The parts for the render under way, resampled to our clock: by group, then frame by frame, a q31 sample of each
__attribute__((__section__(".sdram_bss"),
               aligned(32))) static int32_t satParts[SAT_GROUPS][SSI_TX_BUFFER_NUM_SAMPLES * BRIBE_SAT_STRIDE];
__attribute__((__section__(".sdram_bss"), aligned(32))) static float satWeight[SSI_TX_BUFFER_NUM_SAMPLES][4];
static uint32_t satPartsFrames;
// Where they were read from, in the one or two pieces that render came in (bribeSatJoin())
static struct {
	uint32_t from, read, frac;
	uint64_t step;
} satPieces[2];
static uint8_t satGroupsOn; // a bit for each that has anything in it, this render
static volatile uint8_t satEpoch;

// UI
static uint8_t satShownState = SAT_IDLE, satNoPacketsShown;

// SET_INTERFACE
static usb_utr_t satCtrlUtr;
static uint16_t satSetup[5];
static uint8_t satCtrlDummy[4];

// ---- descriptors -------------------------------------------------------------------------------------------------

// The first alternate setting of an audio streaming interface with 16-bit stereo, an FM-1's parts or 4 channels of
// 32-bit PCM (its plain firmware's) and an isochronous IN endpoint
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
			formatOk = (d[3] == 0x01
			            && ((channels == 2 && d[5] == 2 && d[6] == 16) || (channels == 4 && d[5] == 4 && d[6] == 32)
			                || (channels == SAT_PARTS && d[5] == 2 && d[6] == 16)));
			if (channels == 7 && d[5] == 3) { // the FM-1's stream up to fm1-sat11
				satDevAddr = devadr;
				satState = SAT_OTHER;
				return;
			}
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
				satWordsPerFrame = (channels == SAT_PARTS) ? SAT_FRAME / 2u : 1;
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

PLACE_SDRAM_TEXT static void satDmaStop(void) {
	USB200.D1FIFOSEL &= (uint16_t)~USB_DREQE;
	SAT_DMA.CHCTRL_n = DMAC0_CHCTRL_n_CLREN | DMAC0_CHCTRL_n_CLRRQ;
	for (int i = 0; i < 10000 && (SAT_DMA.CHSTAT_n & (DMAC0_CHSTAT_n_EN | DMAC0_CHSTAT_n_TACT)); i++) {}
	SAT_DMA.CHCTRL_n = DMAC0_CHCTRL_n_SWRST;
	satMoving = 0;
}

PLACE_SDRAM_TEXT static void satPipeStop(void) {
	bribeSatIsoOn = 0;
	USB200.BRDYENB &= (uint16_t)~SAT_PIPE_BIT;
	USB200.NRDYENB &= (uint16_t)~SAT_PIPE_BIT;
	USB200.PIPE2CTR = USB_PID_NAK;
	for (int i = 0; i < 10000 && (USB200.PIPE2CTR & USB_PBUSY); i++) {}
	satDmaStop();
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
	if (!satCpuReads) {
		setDMARS(USB_AUDIO_RX_DMA_CHANNEL, 0x87); // D1FIFO's requests
		SAT_DMA.CHITVL_n = 0;
		SAT_DMA.CHEXT_n = 0;
		// As usb_audio.cpp's, but a packet at a time: no end interrupt, the source fixed, 32 bits at both ends, bus
		// cycle mode, level-detected, active high
		SAT_DMA.CHCFG_n = (1u << 24) | (1u << 20) | (2u << 16) | (2u << 12) | (2u << 8) | (1u << 6) | (1u << 5)
		                  | (USB_AUDIO_RX_DMA_CHANNEL & 7u);
		USB200.D1FIFOSEL |= USB_DREQE;
	}

	satWrite = 0;
	satPackets = 0;
	satQueued = 0;
	satUnpacked = 0;
	satPrimed = 0;
	satPrimeFrom = 0;
	satTargetFill = SAT_TARGET_LEAST;
	satRanDry = 0;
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

// With the USB interrupt off, or in it: takes the packet the DMA has finished, and starts it on the next
static void satTakePackets(void) {
	if (satMoving) {
		if (SAT_DMA.CHSTAT_n & DMAC0_CHSTAT_n_EN) {
			return;
		}
		satMoving = 0;
		satQueued++;
		satPackets++;
	}
	for (int packet = 0; packet < 2; packet++) { // (double buffer)
		const uint16_t ctr = USB200.D1FIFOCTR;
		if (!(ctr & USB_FRDY)) {
			return;
		}
		const uint32_t length = ctr & USB_DTLN;
		if (!length || satQueued - satUnpacked >= SAT_QUEUE) {
			USB200.D1FIFOCTR = USB_BCLR; // a zero-length packet, or no audio routine for 64 ms: release the buffer
			continue;
		}
		const uint32_t words = (length + 3u) >> 2, slot = satQueued & (SAT_QUEUE - 1u);
		uint32_t* to = satQueue[slot];
		satLengths[slot] = (uint16_t)length;
		if (!satCpuReads) {
			SAT_DMA.CHCTRL_n = DMAC0_CHCTRL_n_SWRST; // (clears the last one's status)
			SAT_DMA.N0SA_n = (uint32_t)&USB200.D1FIFO.UINT32;
			SAT_DMA.N0DA_n = (uint32_t)to;
			SAT_DMA.N0TB_n = words * 4u;
			SAT_DMA.CHCTRL_n = DMAC0_CHCTRL_n_SETEN;
			satMovingFor = 0;
			satMoving = 1;
			return;
		}
		for (uint32_t n = 0; n < words; n++) {
			to[n] = USB200.D1FIFO.UINT32;
		}
		satQueued++;
		satPackets++;
	}
}

// USB interrupt, BRDY for pipe 2 (status already cleared)
void bribeSatIsoBrdy(void) {
	satTakePackets();
}

// A packet of parts into the ring. Its frames are 22 bytes, there they're 32
static void satUnpackParts(const uint32_t* words, uint32_t length) {
	const uint32_t frames = length / (SAT_PARTS * 2u); // whole ones
	uint32_t w = satWrite;
	int16_t* const ring = (int16_t*)satRing;
	int16_t* to = &ring[(w * SAT_FRAME) & (SAT_RING_WORDS * 2u - 1u)];
	int16_t* const first = to;
	w += frames;
	const uint8_t* b = (const uint8_t*)words;
	static const uint16_t kLast[8] = {0xFFFF, 0xFFFF, 0xFFFF, 0, 0, 0, 0, 0};
	const int16x8_t last = vreinterpretq_s16_u16(vld1q_u16(kLast));
	int16x8_t anyLow = vdupq_n_s16(0), anyHigh = vdupq_n_s16(0);
	for (uint32_t n = frames; n; n--, b += SAT_PARTS * 2u) {
		const int16x8_t low = vreinterpretq_s16_u8(vld1q_u8(b));
		const int16x8_t high =
		    vandq_s16(vreinterpretq_s16_u8(vld1q_u8(b + 16)), last); // (a slot is longer than any packet)
		vst1q_s16(to, low);
		vst1q_s16(to + 8, high);
		anyLow = vorrq_s16(anyLow, low);
		anyHigh = vorrq_s16(anyHigh, high);
		to += SAT_FRAME;
		if (to == &ring[SAT_RING_WORDS * 2u]) {
			to = ring;
		}
	}
	int16_t any[SAT_FRAME];
	vst1q_s16(any, anyLow);
	vst1q_s16(any + 8, anyHigh);
	if (any[BRIBE_SAT_SEND_PART] & SAT_MARK) { // (twice a second)
		to = first + BRIBE_SAT_SEND_PART;
		for (uint32_t n = frames; n; n--) {
			if (*to & SAT_MARK) {
				*to &= ~SAT_MARK;
				satMarkAt = w - n;
				satMarks++;
			}
			to += SAT_FRAME;
			if (to >= &ring[SAT_RING_WORDS * 2u]) {
				to -= SAT_RING_WORDS * 2u;
			}
		}
		any[BRIBE_SAT_SEND_PART] &= ~SAT_MARK;
	}
	for (uint32_t p = 0; p < SAT_PARTS; p++) {
		if (any[p]) {
			satLoudAt[p] = w;
			satEverLoud |= (uint16_t)(1u << p);
		}
	}
	satWrite = w;
}

// A packet of 4 x 32 bits: the FM-1's own keys, as one in 16-bit stereo. (Its parts have 18 dB of headroom)
PLACE_SDRAM_TEXT static void satUnpackOwn(const uint32_t* words, uint32_t length) {
	uint32_t w = satWrite;
	for (uint32_t n = length / 16u; n; n--, words += 4) {
		const int32x4_t in = vshrq_n_s32(vreinterpretq_s32_u32(vld1q_u32(words)), 2);
		const int32x2_t two = vqadd_s32(vget_low_s32(in), vget_high_s32(in));
		const int32_t sum = vget_lane_s32(vqshl_n_s32(vqadd_s32(two, vrev64_s32(two)), 3), 0);
		satRing[w++ & SAT_RING_MASK] = ((uint32_t)sum >> 16) * 0x10001u;
	}
	satWrite = w;
}

// Audio routine: the packets that have come since last time, into the ring
static void satUnpack(uint32_t numFrames) {
	// An interrupt per packet starts the DMA on it. One that came while it still had the last (the interrupt was held
	// up) is started from here
	ENTER_CRITICAL_SECTION();
	satTakePackets();
	EXIT_CRITICAL_SECTION();
	if (satMoving) {
		satMovingFor += numFrames;
		if (satMovingFor > SAT_STUCK) { // 10 ms, for some 30 us of work: never seen, but then the CPU takes over
			satCpuReads = 1;
			const uint8_t state = satState;
			ENTER_CRITICAL_SECTION();
			satPipeStart();
			satState = state;
			EXIT_CRITICAL_SECTION();
		}
	}
	const uint32_t queued = satQueued;
	for (uint32_t n = satUnpacked; n != queued; n++) {
		const uint32_t* packet = satQueue[n & (SAT_QUEUE - 1u)];
		const uint32_t length = satLengths[n & (SAT_QUEUE - 1u)];
		if (!satCpuReads) {
			// Whatever the caches fetched of it before the DMA wrote it. (We never write there: nothing to write back)
			L2CacheCleanInvalidateRange((uintptr_t)packet, (uintptr_t)packet + ((length + 31u) & ~31u));
			v7_dma_inv_range((uintptr_t)packet, (uintptr_t)packet + ((length + 31u) & ~31u));
		}
		if (satChannels == SAT_PARTS) {
			satUnpackParts(packet, length);
		}
		else if (satChannels == 4) {
			satUnpackOwn(packet, length);
		}
		else {
			uint32_t w = satWrite;
			for (uint32_t i = 0; i < length >> 2; i++) {
				satRing[w++ & SAT_RING_MASK] = packet[i];
			}
			satWrite = w;
		}
		satUnpacked = n + 1u;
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
	if (bribeSatIsoOn) { // (or the pipe may be a MIDI device's)
		satPipeStop();
	}
	satState = SAT_IDLE;
}

// ---- main loop -----------------------------------------------------------------------------------------------------

PLACE_SDRAM_TEXT void bribeSatRoutine(void) {
	uint8_t state = satState;
	if (!bribeSatEnabled()) {
		if (state == SAT_STARTING || state == SAT_STREAMING) {
			// Just turned off. (Found again if it's turned back on)
			ENTER_CRITICAL_SECTION();
			satPipeStop();
			satState = SAT_FOUND;
			EXIT_CRITICAL_SECTION();
		}
		else if (state == SAT_FAILED) {
			satState = SAT_FOUND;
		}
		satShownState = SAT_IDLE;
		return;
	}
	if (state == SAT_FOUND) {
		if (g_usb_hstd_use_pipe[USB_CFG_USE_USBIP] & SAT_PIPE_BIT) {
			satState = SAT_FAILED; // a fourth MIDI device got it while this was off
		}
		else {
			satSendSetInterface();
		}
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
		else if (state == SAT_OTHER) {
			bribeSatPopupVersion();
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
	return satState == SAT_STREAMING && satChannels == SAT_PARTS;
}
uint32_t bribeSatEpoch(void) {
	return satEpoch;
}
int bribeSatMidiDevice(void) {
	return bribeSatLinked() ? satMidiDevice : -1;
}

void bribeSatEndRender(void) {
	satPartsFrames = 0;
}
const int32_t* bribeSatPart(uint32_t part, uint32_t numFrames) {
	return (numFrames <= satPartsFrames && ((satGroupsOn >> (part / 4u)) & 1u)) ? &satParts[part / 4u][part & 3u] : 0;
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
// A part's sample has the sign, 3 bits of exponent and 12 of mantissa of its size + 2^22 (the FM-1's usb.c ua_code()):
// put where a float has them, that's what it is
static inline float32x4_t satGroupFrame(uint32_t f, uint32_t group) {
	const uint16_t* const from = &((const uint16_t*)satRing)[(f * SAT_FRAME + group * 4u) & (SAT_RING_WORDS * 2u - 1u)];
	const uint32x4_t in = vshll_n_u16(vld1_u16(from), 11);
	const uint32x4_t sign = vshlq_n_u32(vshrq_n_u32(in, 26), 31);
	const uint32x4_t size = vaddq_u32(vbicq_u32(in, vdupq_n_u32(1u << 26)), vdupq_n_u32((127u + 22u) << 23));
	const float32x4_t v = vsubq_f32(vreinterpretq_f32_u32(size), vdupq_n_f32(4194304.0f));
	return vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(v), sign));
}

// The parts, by fours: those with nothing sounding cost nothing
static void satFillParts(uint32_t numFrames, uint64_t step) {
	const uint32_t first = satPartsFrames;
	uint32_t frac = satFrac;
	satPieces[first ? 1 : 0].from = first;
	satPieces[first ? 1 : 0].read = satRead;
	satPieces[first ? 1 : 0].frac = frac;
	satPieces[first ? 1 : 0].step = step;
	if (!first) {
		satPieces[1].from = SSI_TX_BUFFER_NUM_SAMPLES;
	}
	for (uint32_t i = 0; i < numFrames; i++) {
		satWeights((float)frac * (1.0f / 4294967296.0f), satWeight[i]);
		frac += (uint32_t)step; // (only the fraction, here)
	}
	uint32_t on = first ? satGroupsOn : 0;
	for (uint32_t p = 0; p < SAT_PARTS; p++) {
		if (!((on >> (p / 4u)) & 1u) && bribeSatPartSounding(p)) {
			on |= 1u << (p / 4u);
			for (uint32_t i = 0; i < first * BRIBE_SAT_STRIDE;
			     i++) { // (the render's in two pieces: silent in the first)
				satParts[p / 4u][i] = 0;
			}
		}
	}
	satGroupsOn = (uint8_t)on;
	for (uint32_t group = 0; group < SAT_GROUPS; group++) {
		if (!((on >> group) & 1u)) {
			continue;
		}
		int32_t* out = &satParts[group][first * BRIBE_SAT_STRIDE];
		uint32_t r = satRead;
		frac = satFrac;
		float32x4_t am1 = satGroupFrame(r - 1, group), a0 = satGroupFrame(r, group), a1 = satGroupFrame(r + 1, group),
		            a2 = satGroupFrame(r + 2, group);
		for (uint32_t i = 0; i < numFrames; i++) {
			const float32x4_t w = vld1q_f32(satWeight[i]);
			float32x4_t y = vmulq_lane_f32(a0, vget_low_f32(w), 1);
			y = vmlaq_lane_f32(y, am1, vget_low_f32(w), 0);
			y = vmlaq_lane_f32(y, a1, vget_high_f32(w), 0);
			y = vmlaq_lane_f32(y, a2, vget_high_f32(w), 1);
			vst1q_s32(out, vcvtq_s32_f32(y)); // (saturates: Hermite can overshoot)
			out += BRIBE_SAT_STRIDE;
			const uint64_t next = (uint64_t)frac + step;
			frac = (uint32_t)next;
			for (uint32_t n = (uint32_t)(next >> 32); n; n--) {
				r++;
				am1 = a0, a0 = a1, a1 = a2;
				a2 = satGroupFrame(r + 2, group);
			}
		}
	}
	const uint64_t at = (((uint64_t)satRead << 32) | satFrac) + step * numFrames;
	satRead = (uint32_t)(at >> 32);
	satFrac = (uint32_t)at;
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
// One sample, as satGroupFrame() has it
PLACE_SDRAM_TEXT static float satPartSample(uint32_t f, uint32_t part) {
	const uint32_t in = ((const uint16_t*)satRing)[(f * SAT_FRAME + part) & (SAT_RING_WORDS * 2u - 1u)];
	const union {
		uint32_t bits;
		float value;
	} size = {((in & 0x7FFFu) << 11) + ((127u + 22u) << 23)};
	return (in >> 15) ? 4194304.0f - size.value : size.value - 4194304.0f;
}
PLACE_SDRAM_TEXT uint32_t bribeSatJoin(uint32_t parts, uint32_t numFrames) {
	const uint32_t mark = satMarkAt;
	if (numFrames > satPartsFrames) {
		return numFrames;
	}
	for (uint32_t p = 0; p < 2; p++) {
		const uint32_t end = p ? numFrames : (satPieces[1].from < numFrames ? satPieces[1].from : numFrames);
		// (a frame here is a frame there, all but: it starts looking a little before)
		const int32_t near = (int32_t)(mark - satPieces[p].read) - 4;
		for (uint32_t i = satPieces[p].from + (near > 0 ? (uint32_t)near : 0u); i < end; i++) {
			const uint64_t at =
			    (((uint64_t)satPieces[p].read << 32) | satPieces[p].frac) + satPieces[p].step * (i - satPieces[p].from);
			const uint32_t r = (uint32_t)(at >> 32);
			const int32_t past = (int32_t)(r - mark); // 0 or more: from the mark on
			if (past > 0) {
				return i;
			}
			if (past >= -2) { // one of the four it's made of is from the other side
				float w[4];
				satWeights((float)(uint32_t)at * (1.0f / 4294967296.0f), w);
				for (uint32_t part = 0; part < SAT_PARTS; part++) {
					if (!((parts >> part) & 1u) || !((satGroupsOn >> (part / 4u)) & 1u)) {
						continue;
					}
					const float a0 = satPartSample(r, part);
					float am1 = satPartSample(r - 1, part), a1 = satPartSample(r + 1, part);
					float a2 = satPartSample(r + 2, part);
					if (past == 0) {
						am1 = a0 + (a0 - a1);
					}
					else {
						a1 = (past == -1) ? a0 + (a0 - am1) : a1;
						a2 = a1 + (a1 - a0);
					}
					const float y = w[0] * am1 + w[1] * a0 + w[2] * a1 + w[3] * a2;
					satParts[part / 4u][i * BRIBE_SAT_STRIDE + (part & 3u)] = (int32_t)y; // (saturates)
				}
			}
			if (past == 0) {
				return i;
			}
		}
	}
	return numFrames;
}
uint32_t bribeSatTargetFill(void) {
	return satTargetFill;
}

int bribeSatFill(int32_t* in, uint32_t numFrames) {
	uint8_t state = satState;
	if (state != SAT_STREAMING && state != SAT_STARTING) {
		return 0;
	}
	satUnpack(numFrames);
	uint32_t w = satWrite;

	if (!satPrimed) {
		satSamplesWaiting += numFrames;
		if (satRanDry && w != satPrimeFrom) {
			satRanDry = 0;
			if (satTargetFill < SAT_TARGET_MOST) {
				satTargetFill += SAT_TARGET_STEP;
			}
		}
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
		if (fill < (int32_t)numFrames + 4 && satPrimedFrames > 44100) {
			satRanDry = 1;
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

	if (satChannels == SAT_PARTS) {
		if (satPartsFrames + numFrames <= SSI_TX_BUFFER_NUM_SAMPLES) { // (always: a render is at most that long)
			satFillParts(numFrames, step);
		}
		return 0; // (the tracks have it: nothing for the USB input)
	}
	satFillStereo(in, numFrames, step);
	return 1;
}
