/*
 * Bribeluge: unpacks the SDRAM part of the firmware image at startup.
 *
 * scripts/pack_image.py deflates everything that lives in SDRAM (UI code, load/save, strings, unwind tables), so the
 * .bin the boot loader copies into on-chip RAM stays below the boot loader's own stack. An .elf loaded directly isn't
 * packed: imageUnpack() then returns false and resetprg copies the sections as before.
 *
 * Runs before constructors and before any SDRAM code exists: it must stay in on-chip RAM and call nothing.
 *
 * This file is part of The Synthstrom Audible Deluge Firmware, GPL v3 or later (see LICENSE).
 */
#include "image_unpack.h"

#define MAX_BITS 15

#define FAST_BITS 10 // Codes up to this long are looked up in one go

struct Huffman {
	uint16_t count[MAX_BITS + 1];
	uint16_t symbol[288];
	uint16_t fast[1 << FAST_BITS]; ///< By the next bits: length << 9 | symbol, or 0 for a longer code
};

struct Stream {
	uint8_t const* in;
	uint8_t const* inEnd;
	uint8_t* out;
	uint8_t* outStart;
	uint8_t* outEnd;
	uint32_t hold;
	uint32_t have;
	uint32_t bad;
};

static inline void refill(struct Stream* s) {
	while (s->have <= 24 && s->in < s->inEnd) {
		s->hold |= (uint32_t)*s->in++ << s->have;
		s->have += 8;
	}
}

static inline uint32_t bits(struct Stream* s, uint32_t need) {
	if (s->have < need) {
		refill(s);
		if (s->have < need) {
			s->bad = 1;
			return 0;
		}
	}
	const uint32_t value = s->hold & ((1u << need) - 1);
	s->hold >>= need;
	s->have -= need;
	return value;
}

static int32_t decodeSlow(struct Stream* s, struct Huffman const* h) {
	int32_t code = 0;
	int32_t first = 0;
	int32_t index = 0;
	for (uint32_t len = 1; len <= MAX_BITS; len++) {
		code |= (int32_t)bits(s, 1);
		const int32_t count = h->count[len];
		if (code - count < first) {
			return h->symbol[index + (code - first)];
		}
		index += count;
		first = (first + count) << 1;
		code <<= 1;
	}
	s->bad = 1;
	return 256;
}

static inline int32_t decode(struct Stream* s, struct Huffman const* h) {
	if (s->have < MAX_BITS) {
		refill(s);
	}
	const uint32_t entry = h->fast[s->hold & ((1 << FAST_BITS) - 1)];
	if (entry != 0 && (entry >> 9) <= s->have) {
		s->hold >>= entry >> 9;
		s->have -= entry >> 9;
		return (int32_t)(entry & 511);
	}
	return decodeSlow(s, h);
}

static void construct(struct Huffman* h, uint8_t const* length, uint32_t n) {
	uint16_t offsets[MAX_BITS + 1];
	for (uint32_t len = 0; len <= MAX_BITS; len++) {
		h->count[len] = 0;
	}
	for (uint32_t i = 0; i < n; i++) {
		h->count[length[i]]++;
	}
	offsets[1] = 0;
	for (uint32_t len = 1; len < MAX_BITS; len++) {
		offsets[len + 1] = offsets[len] + h->count[len];
	}
	for (uint32_t i = 0; i < n; i++) {
		if (length[i] != 0) {
			h->symbol[offsets[length[i]]++] = (uint16_t)i;
		}
	}
	h->count[0] = 0;

	for (uint32_t i = 0; i < (1 << FAST_BITS); i++) {
		h->fast[i] = 0;
	}
	uint32_t code = 0;
	uint32_t index = 0;
	for (uint32_t len = 1; len <= FAST_BITS; len++) {
		for (uint32_t i = 0; i < h->count[len]; i++, code++) {
			// Codes arrive top bit first: turn them round, then fill every entry that starts with this one
			uint32_t reversed = 0;
			for (uint32_t bit = 0; bit < len; bit++) {
				reversed |= ((code >> bit) & 1) << (len - 1 - bit);
			}
			const uint16_t entry = (uint16_t)(len << 9 | h->symbol[index++]);
			for (uint32_t at = reversed; at < (1 << FAST_BITS); at += 1u << len) {
				h->fast[at] = entry;
			}
		}
		code <<= 1;
	}
}

static void codes(struct Stream* s, struct Huffman const* lengths, struct Huffman const* distances) {
	static const uint16_t lengthBase[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
	                                        31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
	static const uint8_t lengthExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
	                                        2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
	static const uint16_t distBase[30] = {1,    2,    3,    4,    5,    7,    9,    13,    17,    25,
	                                      33,   49,   65,   97,   129,  193,  257,  385,   513,   769,
	                                      1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
	static const uint8_t distExtra[30] = {0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
	                                      6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
	while (!s->bad) {
		int32_t symbol = decode(s, lengths);
		if (symbol == 256) {
			return;
		}
		if (symbol < 256) {
			if (s->out >= s->outEnd) {
				s->bad = 1;
				return;
			}
			*s->out++ = (uint8_t)symbol;
			continue;
		}
		symbol -= 257;
		if (symbol >= 29) {
			s->bad = 1;
			return;
		}
		uint32_t len = lengthBase[symbol] + bits(s, lengthExtra[symbol]);
		symbol = decode(s, distances);
		if (symbol >= 30) {
			s->bad = 1;
			return;
		}
		const uint32_t dist = distBase[symbol] + bits(s, distExtra[symbol]);
		if (s->bad || dist > (uint32_t)(s->out - s->outStart) || len > (uint32_t)(s->outEnd - s->out)) {
			s->bad = 1;
			return;
		}
		uint8_t const* from = s->out - dist;
		while (len--) {
			*s->out++ = *from++;
		}
	}
}

static void storedBlock(struct Stream* s) {
	bits(s, s->have & 7); // On to the next whole byte
	const uint32_t len = bits(s, 16);
	const uint32_t check = bits(s, 16);
	if (s->bad || len != (check ^ 0xFFFF) || len > (uint32_t)(s->outEnd - s->out)) {
		s->bad = 1;
		return;
	}
	for (uint32_t i = 0; i < len; i++) {
		*s->out++ = (uint8_t)bits(s, 8);
	}
}

static void fixedBlock(struct Stream* s) {
	uint8_t length[288];
	struct Huffman lengths;
	struct Huffman distances;
	for (uint32_t i = 0; i < 288; i++) {
		length[i] = (i < 144) ? 8 : (i < 256) ? 9 : (i < 280) ? 7 : 8;
	}
	construct(&lengths, length, 288);
	for (uint32_t i = 0; i < 30; i++) {
		length[i] = 5;
	}
	construct(&distances, length, 30);
	codes(s, &lengths, &distances);
}

static void dynamicBlock(struct Stream* s) {
	static const uint8_t order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
	uint8_t length[320];
	struct Huffman lengths;
	struct Huffman distances;
	const uint32_t numLengths = bits(s, 5) + 257;
	const uint32_t numDistances = bits(s, 5) + 1;
	const uint32_t numCodes = bits(s, 4) + 4;
	if (numLengths > 286 || numDistances > 30) {
		s->bad = 1;
		return;
	}
	for (uint32_t i = 0; i < 19; i++) {
		length[order[i]] = (i < numCodes) ? (uint8_t)bits(s, 3) : 0;
	}
	construct(&lengths, length, 19);
	for (uint32_t i = 0; i < numLengths + numDistances && !s->bad;) {
		const int32_t symbol = decode(s, &lengths);
		if (symbol < 16) {
			length[i++] = (uint8_t)symbol;
			continue;
		}
		uint8_t value = 0;
		uint32_t repeat;
		if (symbol == 16) {
			if (i == 0) {
				s->bad = 1;
				return;
			}
			value = length[i - 1];
			repeat = 3 + bits(s, 2);
		}
		else if (symbol == 17) {
			repeat = 3 + bits(s, 3);
		}
		else {
			repeat = 11 + bits(s, 7);
		}
		if (i + repeat > numLengths + numDistances) {
			s->bad = 1;
			return;
		}
		while (repeat--) {
			length[i++] = value;
		}
	}
	if (s->bad) {
		return;
	}
	construct(&lengths, length, numLengths);
	construct(&distances, length + numLengths, numDistances);
	codes(s, &lengths, &distances);
}

bool imageUnpack(struct PackedImage const* image, uint8_t* out, uint32_t outSize) {
	if (image->magic != PACKED_IMAGE_MAGIC || image->unpackedSize != outSize
	    || image->packedSize != ~image->packedSizeCheck) {
		return false;
	}
	struct Stream s = {image->data, image->data + image->packedSize, out, out, out + outSize, 0, 0, 0};
	uint32_t last;
	do {
		last = bits(&s, 1);
		switch (bits(&s, 2)) {
		case 0:
			storedBlock(&s);
			break;
		case 1:
			fixedBlock(&s);
			break;
		case 2:
			dynamicBlock(&s);
			break;
		default:
			s.bad = 1;
		}
	} while (!last && !s.bad);

	uint32_t a = 1;
	uint32_t b = 0;
	for (uint8_t const* p = out; p < s.out; p++) {
		a += *p;
		if (a >= 65521) {
			a -= 65521;
		}
		b += a;
		if (b >= 65521) {
			b -= 65521;
		}
	}
	if (s.bad || s.out != s.outEnd || ((b << 16) | a) != image->checksum) {
		// A damaged image: stop here rather than run it. Flashing again fixes it (the boot loader is untouched).
		while (1) {
			__asm__ volatile("nop");
		}
	}
	return true;
}
