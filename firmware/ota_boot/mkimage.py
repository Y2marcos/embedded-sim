#!/usr/bin/env python3
"""Wrap a raw app binary (linked at slot + 0x100) into an OTA slot image:
256-byte header {magic, version, size, crc32, entry} + payload."""
import struct, sys, zlib

raw, version, entry, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3], 0), sys.argv[4]
payload = open(raw, "rb").read()
payload += b"\xff" * (-len(payload) % 4)
header = struct.pack("<5I", 0x3141544F, version, len(payload), zlib.crc32(payload), entry)
open(out, "wb").write(header + b"\xff" * (0x100 - len(header)) + payload)
