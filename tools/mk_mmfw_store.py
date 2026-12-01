#!/usr/bin/env python3
"""
Split the MM6108 firmware (mm6108.mbin) into the two flash store halves the ECU loads it from.

Usage: mk_mmfw_store.py mm6108.mbin outdir   ->  outdir/mmfw_half0.bin, outdir/mmfw_half1.bin

Each half = 32-byte header + payload, flashed at 0x080CC000 / 0x081CC000 (flash_mmfw target). Header, little endian:
magic 'MMFW' (0x57464D4D), version 1, half index, payload length, total length, CRC-32 (zlib) of the whole firmware,
8 reserved bytes 0xFF. Half 0 holds the first min(total, REGION_SIZE-32) bytes, half 1 the rest.
Constants must match ecu_platform/Core/Inc/mm_fw_store.h. Python standard library only.
"""
import os
import struct
import sys
import zlib

MAGIC = 0x57464D4D
VERSION = 1
HDR_SIZE = 32
REGION_SIZE = 0x34000          # 208 KB per bank (MM_FW_STORE_REGION_SIZE)
MAX_PAYLOAD = REGION_SIZE - HDR_SIZE


def build(fw: bytes):
    if len(fw) > 2 * MAX_PAYLOAD:
        raise ValueError(f"firmware is {len(fw)} bytes, store holds at most {2 * MAX_PAYLOAD}")
    crc = zlib.crc32(fw) & 0xFFFFFFFF
    parts = [fw[:MAX_PAYLOAD], fw[MAX_PAYLOAD:]]
    return [struct.pack("<6I8s", MAGIC, VERSION, i, len(p), len(fw), crc, b"\xff" * 8) + p
            for i, p in enumerate(parts)]


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    fw = open(sys.argv[1], "rb").read()
    outdir = sys.argv[2]
    try:
        halves = build(fw)
    except ValueError as e:
        sys.exit(f"error: {e}")
    os.makedirs(outdir, exist_ok=True)
    for i, h in enumerate(halves):
        path = os.path.join(outdir, f"mmfw_half{i}.bin")
        with open(path, "wb") as f:
            f.write(h)
        print(f"{path}: {len(h)} bytes ({len(h) - HDR_SIZE} payload)")


if __name__ == "__main__":
    main()
