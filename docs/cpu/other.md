# Other architectures

Candidates for after the IR stabilises (`ROADMAP.md` §6, "later"). Each is a
short project once the IR and the framework exist; the work is a frontend lifter
plus a machine description.

| Architecture | Primary documentation | Notes |
| --- | --- | --- |
| Motorola 68000 | see [`m68k.md`](m68k.md) — the 68000, 68010 and 68020 are implemented | Amiga, Atari ST, Genesis, early Macs |
| MIPS | see [`mips.md`](mips.md) — the R3000A core is implemented | PlayStation, N64, routers |
| PowerPC | *PowerPC Architecture Book* I–III; NXP hosts the classic PPC manuals | Mac, GameCube/Wii, embedded |
| SuperH (SH-2/SH-4) | Renesas SH-2 and SH-4 hardware manuals; the SH-4A core (`cpu-sh4a`) is implemented from the *SH-4A Software Manual* (REJ09B0003) | Saturn, Dreamcast, R-Car realtime cores |
| 65816 | see [`65816.md`](65816.md) — the W65C816S core is implemented | SNES, Apple IIGS |
| V850 | Renesas/NEC V850 architecture manuals | Automotive; see `../ghidra_v850` |
| Xtensa (LX6/LX7) | Tensilica *Xtensa ISA Reference Manual* (2010) and Cadence *Xtensa ISA Summary* (2022); Espressif's ESP32/ESP32-S3 TRMs for the interrupt table; the core (`cpu-xtensa`) is implemented in the ESP32 and ESP32-S3 configurations — see `src/cpu/xtensa/mod.rs` | ESP32 hardware wallets (Blockstream Jade, Jade Plus) |
| Z80 / 8080 | see [`z80-sm83.md`](z80-sm83.md) | |

## General

[bitsavers.org](https://bitsavers.org/) and its
[Internet Archive mirror](https://archive.org/details/bitsavers) hold scanned
original manuals for essentially every processor of the 1970s–90s, which is
often the *only* remaining primary source. [Ken Shirriff's blog](https://www.righto.com/)
carries die-level analyses that settle undocumented-behaviour arguments no
manual answers.
