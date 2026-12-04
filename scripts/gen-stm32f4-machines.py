#!/usr/bin/env python3
"""Derive machines/stm32f427.machine from machines/stm32f407.machine.

Usage: scripts/gen-stm32f4-machines.py machines
       scripts/gen-stm32f4-machines.py --check machines

RM0090 covers the F405/415/407/417 and the F427/437/429/439 as one family,
and an F427 is an F407 with more of everything: the same core, buses,
peripheral addresses and vector numbers for everything the F407 has, plus
SRAM3, a second flash bank, the FMC where the FSMC was, and the extra
peripherals above vector 81. So the F427 board is *the F407 board, edited*:
this script reads stm32f407.machine and applies the F427's differences to
it, each one an exact-match replacement that must match exactly once.

That is the point of doing it this way rather than keeping two hand-written
files. A fix to the F407 board's shared wiring reaches the F427 the next time
this runs, and an edit to stm32f407.machine that moves text one of the
replacements below depends on stops this script with the anchor it lost,
rather than letting the two drift silently. A `.machine` file has no include
the catalog can resolve (see gen-stm32wb-machines.py), so the derivation
happens here.

Edit this script, not machines/stm32f427.machine.

`--check` writes nothing: it derives the file in memory and fails if what is
on disk differs, so the script and its output cannot drift apart without a
red check.
"""
import sys

HEADER = """\
# stm32f427 — an STMicroelectronics STM32F427VIT6, with a parallel TFT on
# its FMC.
#
#   rsemu run stm32f427 --media firmware=app.bin
#
# A Cortex-M4F at 168 MHz, **2 MiB of dual-bank flash**, 112 + 16 + 64 KiB of
# SRAM (SRAM1, SRAM2 and SRAM3, 192 KiB contiguous) plus 64 KiB of
# core-coupled memory, in the LQFP100 — the F407VG's package, pin for pin.
# It is the part of the Trezor Model T, and the panel on its FMC below is
# there for the reason that board has one.
#
# Derived from machines/stm32f407.machine by scripts/gen-stm32f4-machines.py:
# everything the two parts share — the core, the clock tree, the timers, the
# DMA request matrix, EXTI, the watchdogs, the RTC, USART2, I2C1 and SDIO, at
# the same addresses and the same vector numbers — is that file's, and is
# explained there. Edit the script, not this file.
#
# Sources: ST **RM0090** (reference manual for STM32F405/415, F407/417,
# F427/437 and F429/439) — §2.3 Table 1 for the memory map (SRAM3 at
# 0x20020000, the FMC registers at 0xA0000000 and bank 1 at 0x60000000, DMA2D
# at 0x4002B000), §3 for the dual-bank flash (Table 6, `SNB`, `MER1`,
# `DB1M`), §5 for PWR's over-drive, §6.3.10 for `AHB1ENR.DMA2DEN`, §11 for
# DMA2D, §37 for the FMC, Table 62 for the vector table (`FMC` at position 48,
# `DMA2D` at 90), and the DBGMCU chapter for `DEV_ID` 0x419. ST's **STM32F427xx /
# STM32F429xx datasheet** for what the LQFP100 bonds, and the CMSIS device
# header `stm32f427xx.h` (Apache-2.0) for every base address, checked against
# RM0090. The Sitronix **ST7789V** datasheet for the panel's 8080-I interface.
# No emulator source of any licence was consulted (ROADMAP.md §1).
#
# ---------------------------------------------------------------------------
# What is different from machines/stm32f407.machine
# ---------------------------------------------------------------------------
#
# * **IDCODE.** `DBGMCU_IDCODE.DEV_ID` is 0x419, the F42x/F43x's, which is how
#   ST's DFU loader and every flashing tool tell this part from an F407.
# * **SRAM3**, 64 KiB at 0x20020000 directly above SRAM2, on the bus matrix
#   like the other two — so DMA reaches it — while CCM still is not.
# * **2 MiB of flash in two banks** (`st.flash` `variant = "f42x"`): sectors
#   0–11 at 0x08000000 and 12–23 at 0x08100000, named by a five-bit `SNB`,
#   bank 2 mass-erased by `MER1`. `DB1M` matters on a 1 MiB F427VG
#   (`-p flash=1M`), where it splits the array into two 512 KiB banks.
#   Bank 2's option bytes answer at 0x1FFEC000 (`eflash.options2`, RM0090
#   Table 15), and the signature's flash size follows `flash`.
# * **The FMC instead of the FSMC** (`st.fmc` `variant = "f42x"`): its
#   registers at 0xA0000000, NOR/PSRAM bank 1 at 0x60000000, its interrupt at
#   position 48. The SDRAM controller's registers are there and no SDRAM is:
#   the LQFP100 does not bond the SDRAM pins (the datasheet's pinout), and
#   nothing answers at 0xC0000000.
# * **The panel on NE1.** See the FMC section below: an ST7789V on the FMC's
#   first chip select, `D/CX` on `FMC_A16`, so a command is a store to
#   0x60000000 and a parameter or pixel a store to the address with A16 set.
# * **PWR is `"f42x"`**: the over-drive bits and `VOS[1:0]`.
# * **DMA2D**, the Chrom-ART accelerator (RM0090 §11), at 0x4002B000: the
#   F427/437 have it as well as the F429/439. A bus master on `dmabus`, its
#   interrupt at position 90, its clock `AHB1ENR.DMA2DEN`.
# * **None of the F407 board's add-ons.** The EEPROM, the NFC tag, the secure
#   element and the keypad on that board are, as its own comments say, not
#   on the part; they are not here either. I2C1 is placed with nothing on
#   its bus yet — a touch controller is a board's to add.
#
# What is still absent: the peripherals the F427 adds over the F407 — UART4/5,
# USART6, UART7/8, SPI4–6, SAI1, and the F429's LTDC — and the
# CRYP/HASH an F437 would have. `SYSCFG` is the F407's block: `MEMRMP`'s
# `FB_MODE` and `SWP_FMC` read back zero and swap nothing. The clock tree is
# the F407 board's 168 MHz configuration; 180 MHz needs over-drive, which PWR
# answers but nothing re-rates.
"""

# DMA2D, which the F407 does not have: placed after the two DMA controllers.
DMA2D = """\

  # -- the Chrom-ART accelerator ---------------------------------------------
  #
  # DMA2D (RM0090 §11), which the F427/437 carry as well as the F429/439: a
  # blitter that fills, copies, converts and blends rectangles of pixels as a
  # bus master. It masters `dmabus` — the bus matrix as a master sees it, so
  # CCM is out of its reach as it is on the part — and it is lazily advanced
  # on HCLK, a pixel costing a cycle per memory access plus `AMTCR`'s dead
  # time (src/dev/stm32/dma2d.rs). Its interrupt is position 90
  # (`DMA2D_IRQn`), and its clock is `RCC_AHB1ENR.DMA2DEN`, bit 23: until the
  # firmware sets it, the block reads zero and drops writes.
  param dma2d-off = 0xb000       # AHB1 + 0xB000
  object dma2d "st.dma2d" { clock = hse * 21, space = dmabus, variant = "f4" }
  wire dma2d.irq     -> cpu.irq90     # DMA2D
  wire rcc.ahb1en23  -> dma2d.enable  # DMA2DEN
  wire rcc.ahb1rst23 -> dma2d.reset   # DMA2DRST
"""

# (old, new): each `old` must occur exactly once in stm32f407.machine.
EDITS = [
    ('machine "stm32f407" {', 'machine "stm32f427" {'),
    (
        "  # How much flash the part has: 1 MiB on the -VG suffix, 512 KiB on a -VE.\n"
        "  param flash = 1M\n",
        "  # How much flash the part has: 2 MiB on the -VI suffix, 1 MiB on a -VG\n"
        "  # (where `DB1M` decides whether that megabyte is one bank or two).\n"
        "  param flash = 2M\n",
    ),
    (
        "  # The three RAM banks, separately because they are separately reachable:\n"
        "  # SRAM1 and SRAM2 are contiguous and on the bus matrix, while CCM is\n"
        "  # core-coupled and **not reachable by DMA** — a distinction that costs a\n"
        "  # driver author an afternoon and is a property of the map, so it is modelled\n"
        "  # as three regions rather than one.\n"
        "  param sram1 = 112K\n"
        "  param sram2 = 16K\n"
        "  param ccm   = 64K\n",
        "  # The four RAM banks, separately because they are separately reachable:\n"
        "  # SRAM1, SRAM2 and SRAM3 are contiguous and on the bus matrix, while CCM is\n"
        "  # core-coupled and **not reachable by DMA** — a distinction that costs a\n"
        "  # driver author an afternoon and is a property of the map, so it is modelled\n"
        "  # as four regions rather than one.\n"
        "  param sram1 = 112K\n"
        "  param sram2 = 16K\n"
        "  param sram3 = 64K\n"
        "  param ccm   = 64K\n",
    ),
    (
        "    clock   = hse\n"
        '    variant = "f4"\n'
        "    size    = flash\n",
        "    clock   = hse\n"
        '    variant = "f42x"\n'
        "    size    = flash\n",
    ),
    (
        '  object ram2   "ram" { size = sram2 }\n',
        '  object ram2   "ram" { size = sram2 }\n'
        '  object ram3   "ram" { size = sram3 }\n',
    ),
    (
        "  # first. `variant = \"f4\"` is the plain F405/F407 block — `CR` and `CSR` and\n"
        "  # nothing else. An F427/F429 is `\"f42x\"`, which adds the over-drive bits.\n"
        "  object pwr \"st.pwr\" {\n"
        "    clock   = hse\n"
        '    variant = "f4"\n',
        "  # first. `variant = \"f42x\"` is the F427/F429 block: the F405/F407's `CR`\n"
        "  # and `CSR` plus the over-drive bits, which answer `ODRDY`/`ODSWRDY` so a\n"
        "  # driver's 180 MHz path runs to completion.\n"
        "  object pwr \"st.pwr\" {\n"
        "    clock   = hse\n"
        '    variant = "f42x"\n',
    ),
    (
        "  # HASH -- which this part does not carry; the F415/417 do. RM0090 §24.\n",
        "  # HASH -- which this part does not carry; the F437/439 do. RM0090 §24.\n",
    ),
    (
        "  # F405/407/415/417's `0x413` (RM0090 S38.6.1) and `rev-id` is revision A --\n",
        "  # F427/437/429/439's `0x419` (RM0090's DBGMCU_IDCODE) and `rev-id` is\n"
        "  # revision A --\n",
    ),
    (
        '  object dbgmcu "st.dbgmcu" { dev-id = 0x413, rev-id = 0x1000 }\n',
        '  object dbgmcu "st.dbgmcu" { dev-id = 0x419, rev-id = 0x1000 }\n',
    ),
    (
        "  # (RM0090 §9.2.1). Two of the four are `0`, which means \"this board has no\n"
        "  # such memory\": there is no system-bootloader image in this tree and an\n"
        "  # F407VG in an LQFP100 bonds no FSMC. Firmware that selects either gets a bus\n"
        "  # fault at zero, which is honest — the alternative is a silent alias to the\n"
        "  # wrong memory.\n",
        "  # (RM0090 §9.2.1). The system bootloader is `0`, which means \"this board has\n"
        "  # no such memory\": there is no bootloader image in this tree, and firmware\n"
        "  # that selects it gets a bus fault at zero rather than a silent alias to\n"
        "  # the wrong memory. `10` is the FMC's bank 1, which this part has, so\n"
        "  # remapping it to zero reaches NE1 — the panel, on this board.\n",
    ),
    (
        "    boot-sources = [ flash-base, 0, 0, sram-base ]\n",
        "    boot-sources = [ flash-base, 0, fmc-bank1, sram-base ]\n",
    ),
    (
        "  map mem sram-base + sram1    size sram2 = ram2     # SRAM2 abuts SRAM1\n",
        "  map mem sram-base + sram1    size sram2 = ram2     # SRAM2 abuts SRAM1\n"
        "  map mem sram-base + sram1 + sram2 size sram3 = ram3   # and SRAM3 SRAM2\n",
    ),
    (
        "  map mem 0x1fffc000 size 16   = eflash.options   # RM0090 Table 15: the option bytes\n",
        "  map mem 0x1fffc000 size 16   = eflash.options   # RM0090 Table 15: the option bytes\n"
        "  map mem 0x1ffec000 size 16   = eflash.options2  # and bank 2's, an F42x's alone\n",
    ),
    (
        "  map dmabus sram-base + sram1    size sram2 = ram2\n",
        "  map dmabus sram-base + sram1    size sram2 = ram2\n"
        "  map dmabus sram-base + sram1 + sram2 size sram3 = ram3\n",
    ),
    (
        "  map mem ahb2-base + rng-off size 0x0c = rng\n",
        "  map mem ahb2-base + rng-off size 0x0c = rng\n"
        "\n"
        "  # The FMC: its registers on AHB3 at 0xA0000000 — through `SDSR` at 0x158 —\n"
        "  # and the NOR/PSRAM window at 0x60000000, four 64 MiB chip selects.\n"
        "  map mem fmc-regs  size 0x15c = fmc\n"
        "  map mem fmc-bank1 size 256M  = fmc.bank1\n",
    ),
    (
        "  map dmabus ahb2-base + rng-off size 0x0c = rng\n",
        "  map dmabus ahb2-base + rng-off size 0x0c = rng\n"
        "  # The FMC's bank 1, because a DMA stream feeding the panel's data address\n"
        "  # is how a driver pushes a frame without the core.\n"
        "  map dmabus fmc-bank1 size 256M = fmc.bank1\n",
    ),
    (
        "  wire rng.irq -> cpu.irq80       # HASH_RNG\n",
        "  wire rng.irq -> cpu.irq80       # HASH_RNG\n"
        "\n"
        "  # The FMC's interrupt is position 48 (`FMC_IRQn`): the NAND/PC-card\n"
        "  # banks' edge detectors, which nothing on this board drives.\n"
        "  wire fmc.irq -> cpu.irq48       # FMC\n",
    ),
    (
        "  # PD12–PD15 are the Discovery board's four LEDs — green, orange, red, blue.\n"
        "  # They are outputs of the port and this board has nothing to wire them to, so\n"
        "  # they are left unwired and a test reads them through `GPIOD`'s `IDR`, which\n"
        "  # is what a scope on the pin would see. A board with a panel or an LED matrix\n"
        "  # wires `gpiod.p12` into it.\n",
        "  # The FMC's pins — `FMC_D[15:0]`, `FMC_A16`, `NE1`, `NOE`, `NWE` on ports D\n"
        "  # and E through AF12 — are not wired either, for the reason USART2's are\n"
        "  # not: the FMC's data path is the `fmcbus` address space, not levels on\n"
        "  # wires. Firmware still has to put those pins in alternate function for the\n"
        "  # panel to work on the part; here it does not, and nothing checks.\n",
    ),
    (
        '  object dma2 "st.dma" { clock = hse * 21 / 4, space = dmabus, variant = "stream" }\n',
        '  object dma2 "st.dma" { clock = hse * 21 / 4, space = dmabus, variant = "stream" }\n'
        + DMA2D,
    ),
    (
        "  map mem ahb1-base + dma-off + dma-stride * 1 size 0xd0 = dma2\n",
        "  map mem ahb1-base + dma-off + dma-stride * 1 size 0xd0 = dma2\n"
        "  map mem ahb1-base + dma2d-off size 0xc00 = dma2d   # both CLUTs at +0x400/+0x800\n",
    ),
]

# (start, end): delete from `start` up to, not including, `end`. Each pair
# must match exactly once, in that order.
CUTS = [
    (
        "  # -- the EEPROM, which the Discovery board does not have",
        "  # -- where everything is",
    ),
    ("  # -- the keypad ---", "  # The mux's sixteen outputs into EXTI"),
]

# Everything from this anchor to the end of the file is replaced by TAIL.
TAIL_FROM = "  # -- I2C: the interrupt pair, then the two open-drain nets"

TAIL = """\
  # -- I2C -------------------------------------------------------------------
  #
  # The interrupt pair. The bus is `i2cbus`, with nothing on it yet: a board
  # that carries a touch controller or a sensor adds it there and draws its
  # SCL/SDA nets the way machines/stm32f407.machine draws its EEPROM's.
  wire i2c1.ev -> cpu.irq31
  wire i2c1.er -> cpu.irq32
}
"""

# The FMC and the panel: placed after the CRC unit's object, ahead of the
# memory map.
FMC_ANCHOR = "  # -- the memory map ---"

FMC = """\
  # -- the FMC and the panel on it -------------------------------------------
  #
  # The flexible memory controller, `variant = "f42x"`: RM0090 §37's register
  # file — NOR/PSRAM `BCR`/`BTR`/`BWTR`, NAND/PC-card banks 2–4, and the SDRAM
  # controller's registers with no SDRAM behind them. What is wired to its
  # pins is the address space `fmcbus`, at the offset the access had in the
  # bank-1 window: NE1's device at 0, NE2's at 64M (src/dev/stm32/fmc.rs).
  #
  # **The panel is an ST7789V on NE1**, strapped for the 8080-I MCU bus with
  # `D/CX` on `FMC_A16`. It is a *device* on that bus, not memory: its `i8080`
  # region turns every cycle the FMC makes into a `WRX` or `RDX` strobe and
  # reads `D/CX` off the offset (src/bus/i8080). So a command is a store to
  # 0x60000000 and a parameter or a pixel a store to the same chip select
  # with A16 set, and `mirror()` repeats the pair across all 64 MiB of NE1,
  # because the panel decodes no other address line.
  #
  # Which byte-offset bit A16 is depends on `BCR1.MWID`: on an eight-bit bank
  # the FMC drives `HADDR` unshifted and A16 is bit 16 (data at 0x60010000);
  # on a sixteen-bit bank it drives `HADDR[25:1]` and A16 is bit 17 (data at
  # 0x60020000). `lcd-interface` and `lcd-dcx-bit` change together, and the
  # firmware's `MWID` has to agree with them, as the copper has to on a real
  # board. The defaults are the eight-bit bus.
  #
  # 240x240 glass on the ST7789V's 240x320 of frame memory, at its top. A
  # board that mounts it rotated sets `MADCTL`, as the firmware does.
  param fmc-regs      = 0xA0000000
  param fmc-bank1     = 0x60000000
  param lcd-interface = "i8080-8"
  param lcd-dcx-bit   = 16

  space fmcbus { width = 28, unassigned = read-as-zeros }
  object fmc "st.fmc" {
    variant = "f42x"
    bus     = "fmcbus"
  }
  object lcd "sitronix.st77xx" {
    variant   = "st7789v"
    interface = lcd-interface
    dcx-bit   = lcd-dcx-bit
    width     = 240
    height    = 240
  }
  map fmcbus 0 size 64M = mirror(lcd.i8080)   # NE1

"""


def derive(src):
    machine_at = src.index('machine "stm32f407" {')
    body = src[machine_at:]
    for old, new in EDITS:
        n = body.count(old)
        if n != 1:
            sys.exit(f"stm32f407.machine no longer has exactly one of:\n{old}\n(found {n})")
        body = body.replace(old, new)
    for start, end in CUTS:
        if body.count(start) != 1 or body.count(end) != 1:
            sys.exit(f"stm32f407.machine lost the cut {start!r} .. {end!r}")
        a, b = body.index(start), body.index(end)
        if b < a:
            sys.exit(f"the cut {start!r} .. {end!r} runs backwards")
        body = body[:a] + body[b:]
    if body.count(TAIL_FROM) != 1:
        sys.exit(f"stm32f407.machine lost {TAIL_FROM!r}")
    body = body[: body.index(TAIL_FROM)] + TAIL
    if body.count(FMC_ANCHOR) != 1:
        sys.exit(f"stm32f407.machine lost {FMC_ANCHOR!r}")
    at = body.index(FMC_ANCHOR)
    body = body[:at] + FMC + body[at:]
    return HEADER + "\n" + body


def main():
    args = sys.argv[1:]
    check = bool(args) and args[0] == "--check"
    if check:
        args = args[1:]
    if len(args) != 1:
        sys.exit(__doc__)
    with open(f"{args[0]}/stm32f407.machine", encoding="utf-8") as f:
        src = f.read()
    path = f"{args[0]}/stm32f427.machine"
    text = derive(src)
    if check:
        try:
            with open(path, encoding="utf-8") as f:
                on_disk = f.read()
        except FileNotFoundError:
            on_disk = None
        if on_disk != text:
            sys.exit(f"{path} is not what scripts/gen-stm32f4-machines.py writes")
        return
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


if __name__ == "__main__":
    main()
