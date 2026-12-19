#!/usr/bin/env python3
"""Convert a raw binary into an RP2040 UF2 file (no picotool required).

Usage: bin2uf2.py <input.bin> <output.uf2> [base_addr]
Default base address is 0x10000000 (RP2040 XIP flash).
"""
import struct
import sys

UF2_MAGIC0 = 0x0A324655
UF2_MAGIC1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID = 0x00002000
RP2040_FAMILY_ID = 0xE48BFF56
FLASH_BASE = 0x10000000
PAYLOAD_SIZE = 256


def convert(bin_path, uf2_path, base=FLASH_BASE):
    data = open(bin_path, "rb").read()
    if not data:
        raise SystemExit("input binary is empty")
    if len(data) % PAYLOAD_SIZE:
        data += b"\x00" * (PAYLOAD_SIZE - len(data) % PAYLOAD_SIZE)

    num_blocks = len(data) // PAYLOAD_SIZE
    out = bytearray()
    for i in range(num_blocks):
        payload = data[i * PAYLOAD_SIZE:(i + 1) * PAYLOAD_SIZE]
        target = base + i * PAYLOAD_SIZE
        header = struct.pack(
            "<8I",
            UF2_MAGIC0,
            UF2_MAGIC1,
            UF2_FLAG_FAMILY_ID,
            target,
            PAYLOAD_SIZE,
            i,
            num_blocks,
            RP2040_FAMILY_ID,
        )
        block = header + payload + b"\x00" * (476 - len(payload)) + struct.pack("<I", UF2_MAGIC_END)
        assert len(block) == 512, len(block)
        out += block

    with open(uf2_path, "wb") as f:
        f.write(out)
    print(f"wrote {uf2_path}: {num_blocks} blocks, {len(data)} bytes, base 0x{base:08X}")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    base = int(sys.argv[3], 0) if len(sys.argv) > 3 else FLASH_BASE
    convert(sys.argv[1], sys.argv[2], base)
