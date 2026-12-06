#!/usr/bin/env python3
"""Build the `bitbox02` board's flash image from a released BitBox02 firmware.

usage: scripts/bitbox02-image.py firmware-bitbox02-*.signed.bin out.img

    rsemu run bitbox02 --media firmware=out.img

The layout is the one machines/bitbox02.machine describes ("The image"): the
application (the signed binary minus its 588-byte header) at 0x10000, its
first 0x400 bytes again at zero so the core boots straight into it, and the
flash a BitBox02 factory leaves behind -- the shared chunk at 0xe000 with the
MCU's key halves, chunk 0 at 0xe8000 marked factory-installed with the other
halves, chunk 1 at 0xea000 with a salt root and noise static key -- so that
the firmware's keys agree with the ones in the board's secure chip. Offsets
and field layouts are from BitBox's own Apache-2.0 sources (`src/flags.h`,
`src/memory/memory.c`, `src/memory/memory_shared.h`). The keys are fixed and
public; an emulated BitBox02 is not a wallet.

tests/bitbox02_board.rs builds the same bytes in Rust; keep the two in step.
"""
import sys

HEADER = 588
FLASH_SHARED = 0xE000
CHUNK_0 = 0xE8000
CHUNK_1 = 0xEA000
CHUNK = 0x2000
END = CHUNK_1 + CHUNK

IO_KEY = bytes(range(0x00, 0x20))
AUTH_KEY = bytes(range(0x20, 0x40))
ENC_KEY = bytes(range(0x40, 0x60))
SALT_ROOT = bytes(range(0x60, 0x80))
NOISE_KEY = bytes(range(0x80, 0xA0))


def build(signed: bytes) -> bytes:
    app = signed[HEADER:]
    image = bytearray(b'\xff' * max(0x10000 + len(app), END))
    image[0:0x400] = app[0:0x400]
    image[0x10000:0x10000 + len(app)] = app
    # Shared chunk: four flag bytes left erased, then the three key halves.
    image[FLASH_SHARED + 4:FLASH_SHARED + 100] = bytes(96)
    # Chunk 0: factory_setup_done, optiga config version and two reserved
    # bytes left erased, then the other halves (the keys, the halves being 0).
    image[CHUNK_0] = 0x55
    image[CHUNK_0 + 4:CHUNK_0 + 100] = IO_KEY + AUTH_KEY + ENC_KEY
    # Chunk 1: four bytes erased, the noise static private key, five remote
    # pubkey slots erased (160 bytes), then the salt root.
    image[CHUNK_1 + 4:CHUNK_1 + 36] = NOISE_KEY
    image[CHUNK_1 + 196:CHUNK_1 + 228] = SALT_ROOT
    return bytes(image)


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    with open(sys.argv[1], 'rb') as f:
        signed = f.read()
    with open(sys.argv[2], 'wb') as f:
        f.write(build(signed))


if __name__ == '__main__':
    main()
