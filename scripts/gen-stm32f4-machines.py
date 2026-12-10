#!/usr/bin/env python3
"""Derive machines/stm32f427.machine from machines/stm32f407.machine, and
machines/stm32f469.machine from the F427 that derives.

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

The STM32F469 (RM0386) is the F427 grown again — the same core, buses,
peripheral addresses and vector numbers, with more SRAM, a bigger package,
SDRAM, QUADSPI, the LTDC and a DSI Host — so it is the F427's text edited the same
way, by `derive_f469` below.

Edit this script, not machines/stm32f427.machine or stm32f469.machine.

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
# `DMA2D` at 90, the U(S)ARTs, SPIs and I2Cs below), §6.3 for the `xxENR`/
# `xxRSTR` bits that gate them, Tables 42 and 43 for their DMA requests, and
# the DBGMCU chapter for `DEV_ID` 0x419. ST's **STM32F427xx /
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
# * **Every generic serial block on the die** (issue #105): USART1/3/6,
#   UART4/5/7/8, SPI1–SPI6 and I2C2/I2C3, beside the F407 board's USART2 and
#   I2C1, and the GPIOF, G, I, J and K register blocks — each at its Table 1
#   address, on its Table 62 positions, deaf until its `RCC_xxENR` bit is set,
#   and with its DMA requests in the stream matrix. See the end of the file.
# * **None of the F407 board's add-ons.** The EEPROM, the NFC tag, the secure
#   element and the keypad on that board are, as its own comments say, not
#   on the part; they are not here either. I2C1 is placed with nothing on
#   its bus yet — a touch controller is a board's to add.
#
# What is still absent: SAI1, the ADCs, the DAC, CAN, Ethernet, the F429's
# LTDC, and the CRYP/HASH an F437 would have. The DCMI is the F407 board's,
# with no sensor fitted. GPIOF–K's pins reach
# no EXTI line: the LQFP100 bonds none of them (SYSCFG keeps `ports = 8`), so
# a board on a bigger package wires the ones it has. `SYSCFG` is the F407's
# block: `MEMRMP`'s `FB_MODE` and `SWP_FMC` read back zero and swap nothing.
# The clock tree is the F407 board's: RCC re-rates the core and both APB
# clocks to what the firmware programs, from the HSI out of reset. 180 MHz
# needs over-drive, which PWR answers; RCC re-rates to it either way.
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
  object dma2d "st.dma2d" { clock = hclk, space = dmabus, variant = "f4" }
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
        '    clock-hz = 8000000\n'
        '    variant = "f4"\n'
        "    size    = flash\n",
        '    clock-hz = 8000000\n'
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
        "    clock   = hse * 8000000 / hse-hz\n"
        '    variant = "f4"\n',
        "  # first. `variant = \"f42x\"` is the F427/F429 block: the F405/F407's `CR`\n"
        "  # and `CSR` plus the over-drive bits, which answer `ODRDY`/`ODSWRDY` so a\n"
        "  # driver's 180 MHz path runs to completion.\n"
        "  object pwr \"st.pwr\" {\n"
        "    clock   = hse * 8000000 / hse-hz\n"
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
        '  object dma2 "st.dma" { clock = hclk / 4, space = dmabus, variant = "stream" }\n',
        '  object dma2 "st.dma" { clock = hclk / 4, space = dmabus, variant = "stream" }\n'
        + DMA2D,
    ),
    (
        "  map mem ahb1-base + dma-off + dma-stride * 1 size 0xd0 = dma2\n",
        "  map mem ahb1-base + dma-off + dma-stride * 1 size 0xd0 = dma2\n"
        "  map mem ahb1-base + dma2d-off size 0xc00 = dma2d   # both CLUTs at +0x400/+0x800\n",
    ),
    (
        "  # then H, which is 7. F, G and I exist on the die and have no pins in this\n"
        "  # package. Then CRC, RCC, and the two DMA controllers.\n",
        "  # then H, which is 7. F, G, I, J and K exist on the die and have no pins in\n"
        "  # this package; they are mapped with the F42x's other additions at the end\n"
        "  # of this file. Then CRC, RCC, and the two DMA controllers.\n",
    ),
    (
        "  # `st.dcmi` (`dma`). The ADC, DAC, SPI, USART, I²C, CRYP and HASH rows are\n"
        "  # absent because those models drive nothing yet, not because the table omits them;\n",
        "  # `st.dcmi` (`dma`) — and the SPI and U(S)ART rows, which are at the end of\n"
        "  # this file with the blocks they belong to. The ADC, DAC, I²C, CRYP and\n"
        "  # HASH rows are absent because those models drive nothing yet, not because\n"
        "  # the table omits them;\n",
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

# The rest of the die's generic peripherals (issue #105), appended to the
# tail: the U(S)ARTs, SPIs and I2Cs the F407 board does not place, and the
# GPIO ports the LQFP100 does not bond. Addresses are RM0090 Table 1 and
# `stm32f427xx.h`'s `*_BASE`; positions Table 62; enable and reset bits
# §6.3 (`RCC_AHB1ENR`/`APB1ENR`/`APB2ENR` and their `RSTR`s, the same bit in
# each); DMA requests Tables 42 (DMA1) and 43 (DMA2).
SERIAL = """\

  # -- the rest of the serial blocks, and ports F to K -----------------------
  #
  # What the F427 carries beyond the F407 board's USART2 and I2C1, placed the
  # way machines/stm32f205.machine places its own, and for the reason issue
  # #105 gives: firmware for a real F427 board — the OneKey Classic 1S's
  # bootloader is the one that found it — configures SPI1, I2C2 and GPIOI
  # before it does anything else, and an unplaced block is a BusFault at the
  # first store. Each is the class the F407 board already uses for its
  # sibling, at RM0090 Table 1's address.
  #
  # **Every one of them is behind its RCC clock gate**, unlike the F407
  # board's own blocks, which predate `st.rcc`'s gate pins and are left
  # ungated so as not to move them under existing firmware: until the
  # firmware sets the `xxENR` bit the block reads zero and drops writes
  # (RM0090 §6.3.10 ff., src/dev/stm32/gate.rs), and its `xxRSTR` bit puts it
  # back to its reset values.
  #
  # Nothing is attached to any of them. The U(S)ARTs each open a character
  # port named after themselves; the SPIs are `wired` masters with no slave on
  # their pins, so a transfer completes against a MISO nobody drives; the
  # I2Cs meet the named buses `i2c2` and `i2c3`, empty, so an address is not
  # acknowledged. A board adds what its copper carries.
  #
  # The clocks are this board's APB rates — APB1 at SYSCLK/4, 42 MHz, and
  # APB2 at SYSCLK/2, 84 MHz (RM0090 §6.2) — and USART2's character can.
  param usart1-off = 0x1000        # APB2 + 0x1000
  param usart6-off = 0x1400        # APB2 + 0x1400
  param spi1-off   = 0x3000        # APB2 + 0x3000
  param spi4-off   = 0x3400        # APB2 + 0x3400
  param spi5-off   = 0x5000        # APB2 + 0x5000
  param spi6-off   = 0x5400        # APB2 + 0x5400
  param spi2-off   = 0x3800        # APB1 + 0x3800
  param spi3-off   = 0x3c00        # APB1 + 0x3c00
  param usart3-off = 0x4800        # APB1 + 0x4800
  param uart4-off  = 0x4c00        # APB1 + 0x4c00
  param uart5-off  = 0x5000        # APB1 + 0x5000
  param i2c2-off   = 0x5800        # APB1 + 0x5800
  param i2c3-off   = 0x5c00        # APB1 + 0x5c00
  param uart7-off  = 0x7800        # APB1 + 0x7800
  param uart8-off  = 0x7c00        # APB1 + 0x7c00

  object usart1 "st.usart" { clock = uartclk / 160, variant = "f4", port = "usart1" }
  object usart3 "st.usart" { clock = uartclk / 160, variant = "f4", port = "usart3" }
  object uart4  "st.usart" { clock = uartclk / 160, variant = "f4", port = "uart4" }
  object uart5  "st.usart" { clock = uartclk / 160, variant = "f4", port = "uart5" }
  object usart6 "st.usart" { clock = uartclk / 160, variant = "f4", port = "usart6" }
  object uart7  "st.usart" { clock = uartclk / 160, variant = "f4", port = "uart7" }
  object uart8  "st.usart" { clock = uartclk / 160, variant = "f4", port = "uart8" }

  object spi1 "stm32.spi" { clock = pclk2, variant = "f4", link = "wired" }
  object spi2 "stm32.spi" { clock = pclk1, variant = "f4", link = "wired" }
  object spi3 "stm32.spi" { clock = pclk1, variant = "f4", link = "wired" }
  object spi4 "stm32.spi" { clock = pclk2, variant = "f4", link = "wired" }
  object spi5 "stm32.spi" { clock = pclk2, variant = "f4", link = "wired" }
  object spi6 "stm32.spi" { clock = pclk2, variant = "f4", link = "wired" }

  object i2c2 "st.i2c" { clock = pclk1, link = i2clink, bus = "i2c2" }
  object i2c3 "st.i2c" { clock = pclk1, link = i2clink, bus = "i2c3" }

  # GPIOF–K: register files on the die and no pins in the LQFP100 (the
  # datasheet's pinout), so nothing outside drives them and none of their
  # pins reaches EXTI — SYSCFG's mux stops at port H here. Firmware built for
  # the family still writes them, as the OneKey bootloader writes GPIOI's
  # `BSRR`, and on the part those writes land in a real register file.
  object gpiof "st.gpio" { }
  object gpiog "st.gpio" { }
  object gpioi "st.gpio" { }
  object gpioj "st.gpio" { }
  object gpiok "st.gpio" { }

  # Each block at its own size and the rest of its kilobyte a hole, as above:
  # a U(S)ART's F4 face stops at `GTPR` (+0x18), an SPI's at `I2SPR` (+0x20),
  # an I2C's at `FLTR` (+0x24), a port's at `AFRH` (+0x24).
  map mem apb2-base + usart1-off size 0x1c = usart1 { bridge = "apb2" }
  map mem apb2-base + usart6-off size 0x1c = usart6 { bridge = "apb2" }
  map mem apb2-base + spi1-off   size 0x24 = spi1 { bridge = "apb2" }
  map mem apb2-base + spi4-off   size 0x24 = spi4 { bridge = "apb2" }
  map mem apb2-base + spi5-off   size 0x24 = spi5 { bridge = "apb2" }
  map mem apb2-base + spi6-off   size 0x24 = spi6 { bridge = "apb2" }
  map mem apb1-base + spi2-off   size 0x24 = spi2 { bridge = "apb1" }
  map mem apb1-base + spi3-off   size 0x24 = spi3 { bridge = "apb1" }
  map mem apb1-base + usart3-off size 0x1c = usart3 { bridge = "apb1" }
  map mem apb1-base + uart4-off  size 0x1c = uart4 { bridge = "apb1" }
  map mem apb1-base + uart5-off  size 0x1c = uart5 { bridge = "apb1" }
  map mem apb1-base + i2c2-off   size 0x28 = i2c2 { bridge = "apb1" }
  map mem apb1-base + i2c3-off   size 0x28 = i2c3 { bridge = "apb1" }
  map mem apb1-base + uart7-off  size 0x1c = uart7 { bridge = "apb1" }
  map mem apb1-base + uart8-off  size 0x1c = uart8 { bridge = "apb1" }
  map mem ahb1-base + gpio-stride * 5  size 0x28 = gpiof
  map mem ahb1-base + gpio-stride * 6  size 0x28 = gpiog
  map mem ahb1-base + gpio-stride * 8  size 0x28 = gpioi
  map mem ahb1-base + gpio-stride * 9  size 0x28 = gpioj
  map mem ahb1-base + gpio-stride * 10 size 0x28 = gpiok

  # And in the masters' view, because a DMA stream's peripheral end is a data
  # register on one of these.
  map dmabus apb2-base + usart1-off size 0x1c = usart1
  map dmabus apb2-base + usart6-off size 0x1c = usart6
  map dmabus apb2-base + spi1-off   size 0x24 = spi1
  map dmabus apb2-base + spi4-off   size 0x24 = spi4
  map dmabus apb2-base + spi5-off   size 0x24 = spi5
  map dmabus apb2-base + spi6-off   size 0x24 = spi6
  map dmabus apb1-base + spi2-off   size 0x24 = spi2
  map dmabus apb1-base + spi3-off   size 0x24 = spi3
  map dmabus apb1-base + usart3-off size 0x1c = usart3
  map dmabus apb1-base + uart4-off  size 0x1c = uart4
  map dmabus apb1-base + uart5-off  size 0x1c = uart5
  map dmabus apb1-base + i2c2-off   size 0x28 = i2c2
  map dmabus apb1-base + i2c3-off   size 0x28 = i2c3
  map dmabus apb1-base + uart7-off  size 0x1c = uart7
  map dmabus apb1-base + uart8-off  size 0x1c = uart8
  map dmabus ahb1-base + gpio-stride * 5  size 0x28 = gpiof
  map dmabus ahb1-base + gpio-stride * 6  size 0x28 = gpiog
  map dmabus ahb1-base + gpio-stride * 8  size 0x28 = gpioi
  map dmabus ahb1-base + gpio-stride * 9  size 0x28 = gpioj
  map dmabus ahb1-base + gpio-stride * 10 size 0x28 = gpiok

  # Their positions in Table 62.
  wire i2c2.ev    -> cpu.irq33    # I2C2_EV
  wire i2c2.er    -> cpu.irq34    # I2C2_ER
  wire spi1.irq   -> cpu.irq35    # SPI1
  wire spi2.irq   -> cpu.irq36    # SPI2
  wire usart1.irq -> cpu.irq37    # USART1
  wire usart3.irq -> cpu.irq39    # USART3
  wire spi3.irq   -> cpu.irq51    # SPI3
  wire uart4.irq  -> cpu.irq52    # UART4
  wire uart5.irq  -> cpu.irq53    # UART5
  wire usart6.irq -> cpu.irq71    # USART6
  wire i2c3.ev    -> cpu.irq72    # I2C3_EV
  wire i2c3.er    -> cpu.irq73    # I2C3_ER
  wire uart7.irq  -> cpu.irq82    # UART7
  wire uart8.irq  -> cpu.irq83    # UART8
  wire spi4.irq   -> cpu.irq84    # SPI4
  wire spi5.irq   -> cpu.irq85    # SPI5
  wire spi6.irq   -> cpu.irq86    # SPI6

  # Their DMA requests: the SPI and U(S)ART cells of RM0090 Table 42 (DMA1)
  # and Table 43 (DMA2), read as the timers' rows above are — `reqNcM` is
  # stream N, channel M. USART2's own cells are here too, because the F407
  # board leaves them out. `st.i2c` publishes no request, so the I2C cells
  # (DMA1 channels 1, 3 and 7) stay empty, as do the I2S extension blocks'.
  wire spi3.dma-rx   -> dma1.req0c0
  wire spi3.dma-rx   -> dma1.req2c0
  wire spi2.dma-rx   -> dma1.req3c0
  wire spi2.dma-tx   -> dma1.req4c0
  wire spi3.dma-tx   -> dma1.req5c0
  wire spi3.dma-tx   -> dma1.req7c0
  wire uart5.dma-rx  -> dma1.req0c4
  wire usart3.dma-rx -> dma1.req1c4
  wire uart4.dma-rx  -> dma1.req2c4
  wire usart3.dma-tx -> dma1.req3c4
  wire uart4.dma-tx  -> dma1.req4c4
  wire usart2.dma-rx -> dma1.req5c4
  wire usart2.dma-tx -> dma1.req6c4
  wire uart5.dma-tx  -> dma1.req7c4
  wire uart8.dma-tx  -> dma1.req0c5
  wire uart7.dma-tx  -> dma1.req1c5
  wire uart7.dma-rx  -> dma1.req3c5
  wire uart8.dma-rx  -> dma1.req6c5
  wire usart3.dma-tx -> dma1.req4c7
  wire spi6.dma-tx   -> dma2.req5c1
  wire spi6.dma-rx   -> dma2.req6c1
  wire spi5.dma-rx   -> dma2.req3c2
  wire spi5.dma-tx   -> dma2.req4c2
  wire spi1.dma-rx   -> dma2.req0c3
  wire spi1.dma-rx   -> dma2.req2c3
  wire spi1.dma-tx   -> dma2.req3c3
  wire spi1.dma-tx   -> dma2.req5c3
  wire spi4.dma-rx   -> dma2.req0c4
  wire spi4.dma-tx   -> dma2.req1c4
  wire usart1.dma-rx -> dma2.req2c4
  wire usart1.dma-rx -> dma2.req5c4
  wire usart1.dma-tx -> dma2.req7c4
  wire usart6.dma-rx -> dma2.req1c5
  wire usart6.dma-rx -> dma2.req2c5
  wire spi4.dma-rx   -> dma2.req3c5
  wire spi4.dma-tx   -> dma2.req4c5
  wire usart6.dma-tx -> dma2.req6c5
  wire usart6.dma-tx -> dma2.req7c5
  wire spi5.dma-rx   -> dma2.req5c7
  wire spi5.dma-tx   -> dma2.req6c7

  # Their clock gates: `RCC_AHB1ENR`, `APB1ENR` and `APB2ENR` (RM0090
  # §6.3.10, §6.3.13, §6.3.14), and the `RSTR` bit at the same position
  # (§6.3.5, §6.3.8, §6.3.9).
  wire rcc.ahb1en5   -> gpiof.enable    # GPIOFEN
  wire rcc.ahb1rst5  -> gpiof.reset
  wire rcc.ahb1en6   -> gpiog.enable    # GPIOGEN
  wire rcc.ahb1rst6  -> gpiog.reset
  wire rcc.ahb1en8   -> gpioi.enable    # GPIOIEN
  wire rcc.ahb1rst8  -> gpioi.reset
  wire rcc.ahb1en9   -> gpioj.enable    # GPIOJEN
  wire rcc.ahb1rst9  -> gpioj.reset
  wire rcc.ahb1en10  -> gpiok.enable    # GPIOKEN
  wire rcc.ahb1rst10 -> gpiok.reset
  wire rcc.apb1en14  -> spi2.enable     # SPI2EN
  wire rcc.apb1rst14 -> spi2.reset
  wire rcc.apb1en15  -> spi3.enable     # SPI3EN
  wire rcc.apb1rst15 -> spi3.reset
  wire rcc.apb1en18  -> usart3.enable   # USART3EN
  wire rcc.apb1rst18 -> usart3.reset
  wire rcc.apb1en19  -> uart4.enable    # UART4EN
  wire rcc.apb1rst19 -> uart4.reset
  wire rcc.apb1en20  -> uart5.enable    # UART5EN
  wire rcc.apb1rst20 -> uart5.reset
  wire rcc.apb1en22  -> i2c2.enable     # I2C2EN
  wire rcc.apb1rst22 -> i2c2.reset
  wire rcc.apb1en23  -> i2c3.enable     # I2C3EN
  wire rcc.apb1rst23 -> i2c3.reset
  wire rcc.apb1en30  -> uart7.enable    # UART7EN
  wire rcc.apb1rst30 -> uart7.reset
  wire rcc.apb1en31  -> uart8.enable    # UART8EN
  wire rcc.apb1rst31 -> uart8.reset
  wire rcc.apb2en4   -> usart1.enable   # USART1EN
  wire rcc.apb2rst4  -> usart1.reset
  wire rcc.apb2en5   -> usart6.enable   # USART6EN
  wire rcc.apb2rst5  -> usart6.reset
  wire rcc.apb2en12  -> spi1.enable     # SPI1EN
  wire rcc.apb2rst12 -> spi1.reset
  wire rcc.apb2en13  -> spi4.enable     # SPI4EN
  wire rcc.apb2rst13 -> spi4.reset
  wire rcc.apb2en20  -> spi5.enable     # SPI5EN
  wire rcc.apb2rst20 -> spi5.reset
  wire rcc.apb2en21  -> spi6.enable     # SPI6EN
  wire rcc.apb2rst21 -> spi6.reset
"""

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
""" + SERIAL + "}\n"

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


# ---------------------------------------------------------------------------
# The STM32F469NI, from the F427
# ---------------------------------------------------------------------------

HEADER_F469 = """\
# stm32f469 — an STMicroelectronics STM32F469NIH6 on an STM32F469I-DISCO:
# SDRAM on the FMC, and a 480x800 MIPI DSI panel behind the LTDC and the DSI
# Host.
#
#   rsemu run stm32f469 --media firmware=app.bin
#
# A Cortex-M4F at 168 MHz, **2 MiB of dual-bank flash**, 160 + 32 + 128 KiB of
# SRAM (SRAM1, SRAM2 and SRAM3, 320 KiB contiguous) plus 64 KiB of
# core-coupled memory, in the TFBGA216. It is the board Specter DIY is built
# on, and the display path below is there for the reason that firmware has
# one: DMA2D draws into SDRAM, the LTDC composes a frame out of it, and the
# DSI Host carries the frame to an Orise OTM8009A.
#
# Derived from machines/stm32f427.machine — itself derived from the F407 board
# — by scripts/gen-stm32f4-machines.py: everything the parts share is that
# file's, and is explained there. Edit the script, not this file.
#
# Sources: ST **RM0386** (reference manual for STM32F469xx/F479xx) — the
# memory map (SRAM1 at 0x20000000, SRAM2 at 0x20028000, SRAM3 at 0x20030000,
# the LTDC at 0x40016800, the DSI Host at 0x40016C00, SDRAM bank 1 at
# 0xC0000000, QUADSPI at 0xA0001000 and 0x90000000), the FMC, QUADSPI and
# DSI Host chapters, the vector table (`LTDC` 88, `LTDC_ER` 89, `DMA2D` 90,
# `QUADSPI` 91, `DSI` 92) and the RCC chapter's `APB2ENR.LTDCEN` (26) and
# `DSIEN` (27) and `AHB3ENR.FMCEN` (0) and `QSPIEN` (1); ST's
# **DS11189** (STM32F469xx datasheet) for the part's memories and `DEV_ID`;
# ST's **UM1932** (the STM32F469I-DISCO user manual) for what the board
# fits — the 128-Mbit 32-bit SDRAM on `SDNE0`, the N25Q128A on QUADSPI, the
# DSI display module, the
# FT6x06 touch controller on I2C1 with its interrupt on PJ5; and the CMSIS
# device header `stm32f469xx.h` (Apache-2.0) for every base address and bit,
# checked against RM0386. The panel controller's facts are in
# src/dev/dsipanel.rs. No emulator source of any licence was consulted
# (ROADMAP.md §1).
#
# ---------------------------------------------------------------------------
# What is different from machines/stm32f427.machine
# ---------------------------------------------------------------------------
#
# * **IDCODE.** `DBGMCU_IDCODE.DEV_ID` is 0x434, the F469/F479's.
# * **More SRAM**: 160 KiB of SRAM1, 32 KiB of SRAM2 and 128 KiB of SRAM3.
# * **Every GPIO port reaches EXTI**: the TFBGA216 bonds ports A to K, so
#   SYSCFG has `ports = 11` and every pin of every port is wired to its mux.
# * **SDRAM on the FMC**: 16 MiB on `SDNE0` (`-p sdram=0` for none), at
#   0xC0000000 in both views, answering once firmware has run the controller's
#   initialisation sequence (src/dev/stm32/fmc.rs). The FMC's clock is gated
#   by `RCC_AHB3ENR.FMCEN`. No panel on NE1: the F427 board's ST7789V is gone.
# * **The LTDC** (`st.ltdc`) at 0x40016800, scanning out of `dmabus` on a fixed
#   pixel clock, and **the DSI Host** (`st.dsi`) at 0x40016C00 feeding the
#   **OTM8009A** (`orise.otm8009a`). The host shows the panel, not the LTDC.
# * **The touch controller**, an FT6x06 on I2C1 with `INT` on PJ5.
#
# * **QUADSPI** (`stm32.quadspi`) with a 16 MiB NOR flash on it, the
#   N25Q128A's JEDEC ID, its window at 0x90000000.
#
# The DCMI is the F427 board's, with no camera fitted. What is still absent:
# SAI1 and its
# CS43L22, CAN, Ethernet, the ADCs and the DAC; the panel's reset line
# (PH7 on the board) drives nothing. The clock tree is the F427 board's,
# re-rated by RCC, and the PLLSAI that makes the LTDC's clock and the
# DSI PLL that makes the lane byte clock are not modelled: both rates are
# fixed below.
"""

FMC_F469 = """\
  # -- the FMC and the SDRAM on it -------------------------------------------
  #
  # The flexible memory controller, `variant = "f42x"` (RM0386's FMC is the
  # F42x's): the NOR/PSRAM and NAND banks' registers, and an SDRAM controller
  # with a part behind it. UM1932 fits a 128-Mbit, 32-bit SDRAM on `SDNE0`:
  # 16 MiB at 0xC0000000, which firmware initialises — clock enable, PALL,
  # auto-refresh, load mode register — before anything reads it, and which is
  # write-protected until `SDCR1.WP` is cleared. `sdram` is its size; 0 fits
  # none. Nothing is on the NOR/PSRAM bus (`fmcbus`).
  param fmc-regs   = 0xA0000000
  param fmc-bank1  = 0x60000000
  param sdram-base = 0xC0000000
  param sdram      = 16M

  space fmcbus { width = 28, unassigned = read-as-zeros }
  object fmc "st.fmc" {
    variant = "f42x"
    bus     = "fmcbus"
    sdram1  = sdram
  }

  # -- QUADSPI and the NOR flash on it --------------------------------------
  #
  # QUADSPI (`stm32.quadspi`, RM0386's QUADSPI chapter, the H7's block in the
  # same words): indirect, status-polling and memory-mapped modes, its
  # registers at `QSPI_R_BASE` 0xA0001000 and its window at 0x90000000, where
  # a read is a real frame to the flash. UM1932 fits a Micron N25Q128A, 16
  # MiB, on its chip select 0: here a `flash.spinor` answering with the
  # N25Q128A's JEDEC ID (20h BAh 18h) and its command set (`family`): quad
  # reads with no QE bit, and dummy clocks from its volatile configuration
  # register, 10 for Quad I/O Fast Read (EBh) by default. The array comes
  # from the optional `qspi` media slot and is erased (all ones) without it.
  param qspi-bus = "qspi"
  param qspi     = 16M

  object quadspi "stm32.quadspi" { link = "transactional", bus = qspi-bus, window = qspi }
  object qspiflash "flash.spinor" {
    size         = qspi
    bus          = qspi-bus
    cs           = 0
    manufacturer = 0x20
    type         = 0xba
    capacity     = 0x18
    family       = "n25q"
    image        = "qspi?"
  }

  # -- the display: LTDC, DSI Host and the panel ------------------------------
  #
  # The LTDC (`st.ltdc`, RM0386's LTDC chapter, the F429's block) composes its
  # two layers out of `dmabus` — SDRAM, where the frame buffers live on this
  # board — at its pixel clock. On the part that clock is PLLSAI's R output
  # divided by `DCKCFGR.PLLSAIDIVR`, which the RCC model computes and drives
  # nothing with; it is fixed here at 8 MHz x 417 / 80 = 41.7 MHz. `width` and
  # `height` are the controller's own glass, which on this board nobody looks
  # at: the picture goes to the DSI Host.
  #
  # The DSI Host (`st.dsi`, src/dev/stm32/dsi.rs) carries the LTDC's output —
  # as a video stream, or a frame at a time in adapted command mode — and the
  # generic/DCS packets firmware writes, to the panel it names. Its clock
  # domain is the lane byte clock, fixed at 62.5 MHz (8 MHz x 125 / 16): the
  # DSI PLL's `NDIV`/`IDF`/`ODF` are stored, not run, and a PLL programmed for
  # 500 Mbit/s a lane gives exactly that.
  #
  # The panel is an **Orise OTM8009A** (`orise.otm8009a`), 480 x 800 of its own
  # frame memory, declared after the LTDC so that it is the screen a host
  # shows. A later DISCO revision carries a Novatek NT35510, which answers
  # `RDID2` with 80h where the OTM8009A answers `RDID1` with 40h: `lcd-id1`,
  # `lcd-id2` and `lcd-id3` set what the read-ID registers say, so `-p
  # lcd-id1=0 -p lcd-id2=0x80` is the board a driver takes for an NT35510.
  param ltdc-off = 0x6800          # APB2 + 0x6800
  param dsi-off  = 0x6c00          # APB2 + 0x6C00
  param lcd-id1  = 0x40
  param lcd-id2  = 0x00
  param lcd-id3  = 0x00

  object ltdc "st.ltdc" {
    clock  = hse * 41700000 / hse-hz
    space  = dmabus
    width  = 480
    height = 800
  }
  object dsi "st.dsi" {
    clock = hse * 62500000 / hse-hz
    panel = lcd
    ltdc  = ltdc
  }
  object lcd "orise.otm8009a" {
    id1 = lcd-id1
    id2 = lcd-id2
    id3 = lcd-id3
  }

"""

EXTRA_MAPS_F469 = """\

  # SDRAM bank 1, SDNE0; the LTDC (its registers end with layer 2's
  # `L2CLUTWR` at +0x144, the rest of its kilobyte a hole) and the DSI Host
  # (the host to `TDCCR` at +0x190, the wrapper from `WCFGR` at +0x400 to
  # `WRPCR` at +0x430).
  map mem sdram-base size 256M = fmc.sdram1
  map mem apb2-base + ltdc-off size 0x400 = ltdc { bridge = "apb2" }
  map mem apb2-base + dsi-off  size 0x800 = dsi { bridge = "apb2" }

  # QUADSPI: `QSPI_R_BASE`, and the flash at `QSPI_BASE`, which code may run
  # out of.
  map mem 0xa0001000 size 0x34 = quadspi
  map mem 0x90000000 size qspi = quadspi.mem { perms = "r-x" }
"""

EXTRA_DMA_MAPS_F469 = """\
  # SDRAM, which DMA2D draws into and the LTDC scans out of.
  map dmabus sdram-base size 256M = fmc.sdram1
"""

EXTRA_WIRES_F469 = """\

  # The display's interrupts, RM0386's vector table: `LTDC_IRQn` 88,
  # `LTDC_ER_IRQn` 89, `DSI_IRQn` 92.
  wire ltdc.irq -> cpu.irq88       # LTDC
  wire ltdc.err -> cpu.irq89       # LTDC_ER
  wire dsi.irq  -> cpu.irq92       # DSI
  wire quadspi.irq -> cpu.irq91    # QUADSPI

  # Their clocks, and the FMC's: `RCC_APB2ENR.LTDCEN` (26) and `DSIEN` (27),
  # `RCC_AHB3ENR.FMCEN` (0), and the `RSTR` bits at the same positions.
  wire rcc.apb2en26  -> ltdc.enable    # LTDCEN
  wire rcc.apb2rst26 -> ltdc.reset
  wire rcc.apb2en27  -> dsi.enable     # DSIEN
  wire rcc.apb2rst27 -> dsi.reset
  wire rcc.ahb3en0   -> fmc.enable     # FMCEN
  wire rcc.ahb3rst0  -> fmc.reset
  wire rcc.ahb3en1   -> quadspi.enable # QSPIEN
  wire rcc.ahb3rst1  -> quadspi.reset
"""

TOUCH_F469 = """\
  # -- I2C -------------------------------------------------------------------
  #
  # The interrupt pair, and the board's touch controller on `i2cbus`: an
  # FT6x06-class part (UM1932) reporting the panel's 480 x 800, its two
  # open-drain nets drawn as machines/stm32f407.machine draws its EEPROM's.
  # Its address is the part's 0x38 (`touch-address` for a board strapped
  # otherwise). `INT` is on PJ5, to the port's input and the EXTI mux, pulled
  # up as the open-drain line is on the board.
  param touch-address = 0x38

  object touch "focaltech.ft6x06" {
    clock   = hse * 1000000 / hse-hz
    address = touch-address
    width   = 480
    height  = 800
  }
  wire i2c1.ev -> cpu.irq31
  wire i2c1.er -> cpu.irq32
  wire i2c1.scl  -> touch.scl
  wire touch.scl -> i2c1.scl
  wire i2c1.sda  -> touch.sda
  wire touch.sda -> i2c1.sda
  wire touch.int -> gpioj.in5 { pull = "up" }
  wire touch.int -> syscfg.pj5
"""


def exti_wires():
    """PH2-PH15 and every pin of ports F, G, I, J and K into SYSCFG's mux:
    the TFBGA216 bonds them all."""
    out = []
    for n in range(2, 16):
        out.append(f"  wire gpioh.p{n:<2} -> syscfg.ph{n}\n")
    for port in "fgijk":
        for n in range(16):
            out.append(f"  wire gpio{port}.p{n:<2} -> syscfg.p{port}{n}\n")
    return "".join(out)


# (old, new): each `old` must occur exactly once in the derived F427 body.
EDITS_F469 = [
    ('machine "stm32f427" {', 'machine "stm32f469" {'),
    (
        "  # How much flash the part has: 2 MiB on the -VI suffix, 1 MiB on a -VG\n",
        "  # How much flash the part has: 2 MiB on the -NI suffix, 1 MiB on an -NG\n",
    ),
    (
        "  param sram1 = 112K\n  param sram2 = 16K\n  param sram3 = 64K\n",
        "  param sram1 = 160K\n  param sram2 = 32K\n  param sram3 = 128K\n",
    ),
    (
        "  # F427/437/429/439's `0x419` (RM0090's DBGMCU_IDCODE) and `rev-id` is\n",
        "  # F469/F479's `0x434` (RM0386's DBGMCU_IDCODE) and `rev-id` is\n",
    ),
    (
        '  object dbgmcu "st.dbgmcu" { dev-id = 0x419, rev-id = 0x1000 }\n',
        '  object dbgmcu "st.dbgmcu" { dev-id = 0x434, rev-id = 0x1000 }\n',
    ),
    (
        "  # remapping it to zero reaches NE1 — the panel, on this board.\n",
        "  # remapping it to zero reaches NE1, with nothing on it on this board.\n",
    ),
    ("    ports        = 8\n", "    ports        = 11\n"),
    (
        "  # GPIOH is two lines rather than sixteen: the LQFP100 bonds PH0 and PH1 (the\n"
        "  # OSC_IN/OSC_OUT pair) and nothing else of port H, so there are no other pins\n"
        "  # to be an interrupt source.\n",
        "  # The TFBGA216 bonds all eleven ports, so every pin of every one is here:\n"
        "  # A to E and PH0/PH1 as on the F427 board, then the rest of H and ports F,\n"
        "  # G, I, J and K after them.\n",
    ),
    (
        "  wire gpioh.p1  -> syscfg.ph1\n",
        "  wire gpioh.p1  -> syscfg.ph1\n" + "@EXTI@",
    ),
    (
        "for the\n  # panel to work on the part; here it does not, and nothing checks.\n",
        "for the\n  # SDRAM to work on the part; here it does not, and nothing checks.\n",
    ),
    (
        "  map mem fmc-bank1 size 256M  = fmc.bank1\n",
        "  map mem fmc-bank1 size 256M  = fmc.bank1\n" + EXTRA_MAPS_F469,
    ),
    (
        "  # The FMC's bank 1, because a DMA stream feeding the panel's data address\n"
        "  # is how a driver pushes a frame without the core.\n"
        "  map dmabus fmc-bank1 size 256M = fmc.bank1\n",
        "  # The FMC's bank 1, because a DMA stream is how a driver moves a block to\n"
        "  # or from a device on NE1 without the core.\n"
        "  map dmabus fmc-bank1 size 256M = fmc.bank1\n" + EXTRA_DMA_MAPS_F469,
    ),
    (
        "  wire fmc.irq -> cpu.irq48       # FMC\n",
        "  wire fmc.irq -> cpu.irq48       # FMC\n" + EXTRA_WIRES_F469,
    ),
]


def derive_f469(f427):
    """The F469 board's text, from the F427 board's."""
    body = f427[f427.index('machine "stm32f427" {'):]
    # The FMC section: from its heading to the memory map's.
    start = "  # -- the FMC and the panel on it ---"
    if body.count(start) != 1 or body.count(FMC_ANCHOR) != 1:
        sys.exit("the derived F427 board lost its FMC section")
    a, b = body.index(start), body.index(FMC_ANCHOR)
    body = body[:a] + FMC_F469 + body[b:]
    for old, new in EDITS_F469:
        n = body.count(old)
        if n != 1:
            sys.exit(f"the derived F427 board no longer has exactly one of:\n{old}\n(found {n})")
        body = body.replace(old, new)
    body = body.replace("@EXTI@", exti_wires())
    # The I2C section, which the F427 board leaves with nothing on the bus.
    i2c = "  # -- I2C ---"
    serial = "  # -- the rest of the serial blocks, and ports F to K ---"
    if body.count(i2c) != 1 or body.count(serial) != 1:
        sys.exit("the derived F427 board lost its I2C section")
    a, b = body.index(i2c), body.index(serial)
    body = body[:a] + TOUCH_F469 + "\n" + body[b:]
    return HEADER_F469 + "\n" + body


def main():
    args = sys.argv[1:]
    check = bool(args) and args[0] == "--check"
    if check:
        args = args[1:]
    if len(args) != 1:
        sys.exit(__doc__)
    with open(f"{args[0]}/stm32f407.machine", encoding="utf-8") as f:
        src = f.read()
    f427 = derive(src)
    outputs = {
        f"{args[0]}/stm32f427.machine": f427,
        f"{args[0]}/stm32f469.machine": derive_f469(f427),
    }
    for path, text in outputs.items():
        if check:
            try:
                with open(path, encoding="utf-8") as f:
                    on_disk = f.read()
            except FileNotFoundError:
                on_disk = None
            if on_disk != text:
                sys.exit(f"{path} is not what scripts/gen-stm32f4-machines.py writes")
            continue
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)


if __name__ == "__main__":
    main()
