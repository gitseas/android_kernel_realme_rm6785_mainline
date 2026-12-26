#!/usr/bin/env python3
"""Wrap a Linux arm64 Image (text_offset=0) with a 0x180000 stub so MT6785 LK
(which jumps to 0x40080000) enters the kernel at 2 MiB-aligned 0x40200000
while preserving x0 (FDT pointer).
"""
import gzip
import struct
import sys
from pathlib import Path

PAD = 0x180000
LOAD_ADDR = 0x40080000
RAMDISK_ADDR = 0x47C80000

def main() -> int:
    if len(sys.argv) != 3:
        print(f"usage: {sys.argv[0]} <Image> <out_Image.lk.gz>", file=sys.stderr)
        return 2
    img_path, out_path = Path(sys.argv[1]), Path(sys.argv[2])
    kernel = img_path.read_bytes()
    text_off, image_size, flags = struct.unpack_from("<QQQ", kernel, 8)
    magic = kernel[56:60]
    assert magic == b"ARMd", f"unexpected ARM64 magic: {magic!r}"
    assert text_off == 0, f"expected text_offset=0, got {hex(text_off)}"
    assert image_size >= len(kernel), f"image_size {hex(image_size)} < file {hex(len(kernel))}"
    assert LOAD_ADDR + PAD + image_size < RAMDISK_ADDR, "wrapped kernel overlaps ramdisk"
    assert (LOAD_ADDR + PAD) % 0x200000 == 0, "entry address not 2 MiB aligned"

    # AArch64 unconditional branch: B #PAD preserves x0..x30.
    branch_insn = 0x14000000 | (PAD // 4)
    prefix = struct.pack("<IIQQQ24x4sI", branch_insn, 0, 0x80000, image_size + PAD, flags, b"ARMd", 0)
    wrapped = prefix.ljust(PAD, b"\0") + kernel
    gz = gzip.compress(wrapped, compresslevel=6, mtime=0)
    out_path.write_bytes(gz)
    print(f"branch={hex(branch_insn)} entry={hex(LOAD_ADDR + PAD)} image_size={hex(image_size + PAD)} gz={len(gz)}")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
