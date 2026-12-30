#!/usr/bin/env python3
"""Bribeluge: deflate the SDRAM part of the firmware image. pack_image.py deluge.elf deluge.bin

The boot loader copies the .bin into on-chip RAM and has its own stack near the top of it, so an image that ends too
high never starts. Everything that lives in SDRAM is only passing through on-chip RAM: pack it, and src/image_unpack.c
unpacks it straight to where it runs. Rewrites the .bin in place; fails the build if the packed image is still too big."""

import struct
import sys
import zlib
from pathlib import Path

LAST_END = 0x202EDFD1  # Highest image end known to start
END_STEP = 0xFFFF  # As ". = ALIGN(0xFFFF)" in the linker script
MAGIC = 0x315A5242
SDRAM = range(0x0C000000, 0x10000000)

elf_path, bin_path = sys.argv[1:3]
elf, image = Path(elf_path).read_bytes(), Path(bin_path).read_bytes()
(phoff,) = struct.unpack_from("<I", elf, 0x1C)
phsize, phnum = struct.unpack_from("<HH", elf, 0x2A)
segments = []
for i in range(phnum):
    kind, offset, vaddr, paddr, filesz = struct.unpack_from(
        "<5I", elf, phoff + i * phsize
    )
    if kind == 1 and filesz and vaddr in SDRAM:
        segments.append((vaddr, paddr, elf[offset : offset + filesz]))
base, top = min(s[0] for s in segments), max(s[0] + len(s[2]) for s in segments)
raw = bytearray(top - base)
for vaddr, _, data in segments:
    raw[vaddr - base : vaddr - base + len(data)] = data
raw = bytes(raw)

Path(bin_path).unlink()  # Never leave a plain one behind if anything below fails
start, end = struct.unpack_from("<II", image, 0x20)
load = min(s[1] for s in segments)
assert image[0x2C:0x40] == b".BootLoad_ValidProgr", "no boot signature in the .bin"
head = image[: load - start]
assert (
    image[load - start : load - start + 64]
    == segments[[s[1] for s in segments].index(load)][2][:64]
), "layout changed"


def deflate(level, mem, strategy):
    c = zlib.compressobj(level, zlib.DEFLATED, -15, mem, strategy)
    return c.compress(raw) + c.flush()


packed = min(
    (
        deflate(9, m, s)
        for m in (8, 9)
        for s in (zlib.Z_DEFAULT_STRATEGY, zlib.Z_FILTERED)
    ),
    key=len,
)
assert zlib.decompress(packed, -15) == raw
out = bytearray(
    head
    + struct.pack(
        "<5I",
        MAGIC,
        len(raw),
        len(packed),
        ~len(packed) & 0xFFFFFFFF,
        zlib.adler32(raw),
    )
    + packed
)
out += bytes(-len(out) % 4)
new_end = -(-(start + len(out)) // END_STEP) * END_STEP
struct.pack_into("<I", out, 0x24, new_end)
print(
    f"Packed image: {len(image):,} -> {len(out):,} bytes, ends at 0x{start + len(out):X} (0x{new_end:X}), "
    f"{LAST_END - start - len(out):,} bytes free"
)
if new_end > LAST_END:
    sys.exit(
        f"Image too big: ends at 0x{new_end:X}, the boot loader can't start past 0x{LAST_END:X}"
    )
Path(bin_path).write_bytes(out)
