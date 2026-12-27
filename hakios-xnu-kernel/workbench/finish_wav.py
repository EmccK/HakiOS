#!/usr/bin/env python3
"""Fill in the sizes that QEMU's WAV backend left zero (QEMU 11.1.4, macOS).

Python's wave module rejects the file when RIFF/data sizes are zero.  The samples
and their format are already there; only these two lengths need writing.
"""
import struct
import sys


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: finish_wav.py FILE")
    path = sys.argv[1]
    with open(path, "r+b") as f:
        b = bytearray(f.read())
        if b[:4] != b"RIFF" or b[8:12] != b"WAVE":
            raise SystemExit(f"{path}: not a RIFF/WAVE file")
        if struct.unpack_from("<I", b, 4)[0] == 0:
            struct.pack_into("<I", b, 4, len(b) - 8)
        at = b.find(b"data", 12)
        if at < 0:
            raise SystemExit(f"{path}: no data chunk")
        if struct.unpack_from("<I", b, at + 4)[0] == 0:
            struct.pack_into("<I", b, at + 4, len(b) - (at + 8))
        f.seek(0)
        f.write(b)


if __name__ == "__main__":
    main()
