#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PACKED_IMAGE_MAGIC 0x315A5242u // "BRZ1"

/// What scripts/pack_image.py leaves where the first SDRAM section's load image would be
struct PackedImage {
	uint32_t magic;
	uint32_t unpackedSize;
	uint32_t packedSize;
	uint32_t packedSizeCheck; ///< ~packedSize
	uint32_t checksum;        ///< Adler-32 of the unpacked bytes
	uint8_t data[];           ///< Raw deflate
};

/// Unpack to out. False (nothing touched) if this image isn't packed. Never returns if it is damaged.
bool imageUnpack(struct PackedImage const* image, uint8_t* out, uint32_t outSize);
