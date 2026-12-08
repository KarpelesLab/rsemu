#!/usr/bin/env python3
"""Generate machines/stm32c011.machine and machines/stm32c011-chip.machine.

Usage: scripts/gen-stm32c0-machines.py machines

One chip, written twice from one description:

* `stm32c011.machine` is the catalog board — the chip on its own, every
  knob a `param`, every object at the top level (`cpu`, `rcc`, `gpioa`).
* `stm32c011-chip.machine` is the same chip as a `template`, for a board that
  carries it next to something else — a second machine on the same bus. A
  board `include`s it and writes `instance copro = stm32c011(...)`; every
  object, space and oscillator of the chip is then `copro.cpu`,
  `copro.mem`, `copro.hsi48`, and the knobs are the template's arguments.
  machines/tests/stm32c011-pair.machine is the worked example.

The knobs have the same names in both, so the body below is written once and
references them identically. A `.machine` file has no include the catalog
can resolve, which is why the catalog board is not itself an instance.
"""
import sys

PORTS = "abcf"
PORT_INDEX = {"a": 0, "b": 1, "c": 2, "f": 5}

# (name, default, meaning) — a `param` in the board, a template argument in
# the fragment.
KNOBS = [
    ("firmware", '"firmware"', "the media slot the flash image comes from"),
    ("console", '"console"', "USART2's character port"),
    ("usart1-port", '"usart1"', "USART1's character port"),
    ("flash", "32K", "the flash array: 32K on a C011x6, 16K on a C011x4"),
    ("seed", "1", "what the 96-bit UID is drawn from"),
    ("i2c1-bus", '"i2c1"', "the named I2C bus I2C1 is on"),
    ("spi1-bus", '"spi1"', "the named SPI bus SPI1 drives"),
    (
        "boot0",
        "false",
        "the BOOT0 pin's level; it counts only with FLASH_OPTR.nBOOT_SEL clear",
    ),
    (
        "system-reset",
        "true",
        "a reset cause resets the whole machine (true) or the core alone",
    ),
    (
        "spi1-link",
        '"transactional"',
        "SPI1 on spi1-bus (transactional) or on its sck/mosi/nss pins (wired)",
    ),
]


def body():
    out = []
    w = out.append
    w("""  # The memory map: `FLASH_BASE`, `SRAM_BASE`, `APBPERIPH_BASE`,
  # `AHBPERIPH_BASE` and `IOPORT_BASE` of stm32c011xx.h.
  #
  # The clock tree hangs off the 48 MHz RC. There is no crystal: a C011
  # can take an HSE on PC14/PC15, and this board does not fit one. Out of
  # reset HSIDIV is /4, so SYSCLK is 12 MHz; RCC re-rates these nodes as
  # the firmware moves HSIDIV, HPRE and PPRE.
  osc hsi48 = 48000000 Hz
  osc lsi   = 32000 Hz
  # One tick of a USART's domain is one character time: 115200 baud, 10
  # bits a character. The baud rate the firmware programs is not modelled.
  osc uartclk = 11520 Hz

  object sysclk  "clock" { clock = hsi48 / 4 }
  object hclk    "clock" { clock = sysclk }
  object pclk    "clock" { clock = hclk }
  object timclk  "clock" { clock = pclk }
  # The system bootloader counts in microseconds: a 1 MHz node, off the RC
  # and not re-rated by RCC, so a flash write takes DS13866's time whatever
  # the application did to HSIDIV.
  object blclk   "clock" { clock = hsi48 / 48 }

  space mem { width = 32 }

  # A Cortex-M0+ r0p1 with the MPU and VTOR (`__MPU_PRESENT` and
  # `__VTOR_PRESENT` are 1, `__NVIC_PRIO_BITS` 2). VTOR resets to zero and
  # the core fetches its vectors through the boot alias there.
  object cpu "cpu.arm.v7m" {
    clock         = hclk
    space         = mem
    part          = "cortex-m0plus"
    priority-bits = 2
  }

  object eflash "st.flash" {
    clock   = hclk
    variant = "c0"
    size    = flash
    image   = firmware
  }
  # System memory and the bootloader in it, as a behavioural model of ST's
  # ROM (AN4221, AN2606 §5): it decides what boots (RM0490 Table 9, the empty
  # check included) and tells SYSCFG before SYSCFG's own reset, so it is
  # declared first; it answers AN4221 on I2C1's bus at 0x64; and Go hands the
  # core to the application through the core's reset.
  object sysboot "st.sysboot" {
    clock = blclk
    space = mem
    flash = eflash
    bus   = i2c1-bus
    boot0 = boot0
  }
  # 6 KiB with parity (DS13866 §3.5); `SRAM_SIZE_MAX` is 0x1800.
  object sram "ram" { size = 6K }

  # Links, not quoted names, for the clock outputs: inside a template a
  # bare name resolves to the instance's own object.
  object rcc "st.rcc" {
    clock   = hsi48
    variant = "c0"
    hse     = 0
    hsi     = 48000000
    lsi     = 32000
    lse     = 32768
    sysclk  = sysclk, hclk = hclk
    pclk1   = pclk, pclk2 = pclk
    timclk1 = timclk, timclk2 = timclk
    system-reset = system-reset
  }
  object pwr "st.pwr" { clock = hsi48, variant = "c0" }

  # SYSCFG_CFGR1.MEM_MODE: 00 main flash, 01 system flash, 10 main flash,
  # 11 SRAM (RM0490 §9.1.1). It resets to what BOOT0, the option bytes and
  # the empty check select, which `sysboot` works out and drives onto
  # `mem-mode0`/`mem-mode1`.
  object syscfg "st.syscfg" {
    variant      = "c0"
    ports        = 6
    space        = mem
    boot-size    = flash
    boot-sources = [ 0x08000000, 0x1fff0000, 0x08000000, 0x20000000 ]
  }
  # The C0's EXTI is the U5's map: RPR1/FPR1, EXTICR1-4 at 0x60, IMR1 at
  # 0x80. Ports A, B, C and F (EXTICR field 0, 1, 2, 5). IMR1 "Reset value:
  # 0xFFF8 0000" (RM0490 §14.5.12).
  object exti "st.exti" { variant = "u5", lines = 32, ports = 6, imr-reset = 0xfff80000 }

  # The factory signature: PCKR at PACKAGE_BASE 0x1FFF7500 (PKG = 0100,
  # TSSOP20), the UID at UID_BASE (+0x50), FSIZER at FLASHSIZE_BASE
  # (+0xA0), RM0490 §31.
  object devinfo "st.devinfo" {
    size = 0xa2, flash-kb = flash / 1024, seed = seed, package = 0x4
    package-offset = 0x0, uid-offset = 0x50, flash-size-offset = 0xa0
  }
  # DBG_IDCODE: DEV_ID 0x443 (RM0490 Table 178). The register file is the
  # F4's (IDCODE, CR, APBFZ1, APBFZ2 at the same offsets) and the watchdog
  # freeze bits are at the F4's positions (DBG_APB_FZ1 11 and 12).
  object dbgmcu "st.dbgmcu" { variant = "f4", dev-id = 0x443, rev-id = 0x1000 }

  # GPIO A, B, C and F: the WB's register file, through BRR at 0x28
  # (`GPIO_TypeDef`). Reset values RM0490 §8.5.1-§8.5.4: port A's SWD pins
  # PA13/PA14 in alternate function with their pulls.
  object gpioa "st.gpio" { variant = "wb", moder-reset = 0xebffffff, ospeedr-reset = 0x0c000000, pupdr-reset = 0x24000000 }
  object gpiob "st.gpio" { variant = "wb", moder-reset = 0xffffffff }
  object gpioc "st.gpio" { variant = "wb", moder-reset = 0xffffffff }
  object gpiof "st.gpio" { variant = "wb", moder-reset = 0xffffffff }

  # USART1 has the FIFO and PRESC (`USART_CR1_FIFOEN`, `USART_PRESC`):
  # the u5 register file. USART2 is the console.
  object usart1 "st.usart" { clock = uartclk, variant = "u5", port = usart1-port }
  object usart2 "st.usart" { clock = uartclk, variant = "u5", port = console }

  # Timers on the C0 map (F4 offsets through DMAR, CCMR3..TISEL at
  # 0x54-0x68). TIM1 is the advanced one; TIM3 has four channels; TIM14,
  # TIM16 and TIM17 one each, the last two with RCR and BDTR.
  object tim1  "st.tim" { clock = timclk, variant = "advanced", layout = "c0", channels = 4 }
  object tim3  "st.tim" { clock = timclk, variant = "general", layout = "c0", channels = 4 }
  object tim14 "st.tim" { clock = timclk, variant = "general", layout = "c0", channels = 1 }
  object tim16 "st.tim" { clock = timclk, variant = "advanced", layout = "c0", channels = 1 }
  object tim17 "st.tim" { clock = timclk, variant = "advanced", layout = "c0", channels = 1 }

  # IWDG with WINR (`IWDG_WINR_WIN`); WWDG_CFR.WDGTB is three bits at 13:11.
  object iwdg "st.iwdg" { clock = lsi, window = true }
  object wwdg "st.wwdg" { clock = pclk, wdgtb-shift = 11, wdgtb-width = 3 }
  # DR, IDR (32 bits on a C0), CR, INIT, POL: the U5's CRC.
  object crc  "st.crc"  { variant = "u5" }

  # I2C1: the v2 block, on a named bus a board shares with whatever else is
  # on those two wires. SPI1: the 4-to-16-bit block with the FIFO, on its
  # named bus or, `wired`, on its `sck`/`mosi`/`nss` pins, which a board
  # takes through the GPIO alternate-function inputs to a panel another
  # chip also drives.
  object i2c1 "st.i2c-v2" { clock = pclk, link = "transactional", bus = i2c1-bus }
  object spi1 "stm32.spi" { clock = pclk, variant = "f7", link = spi1-link, bus = spi1-bus }

  # The AHB-to-APB bridge (RM0490 §2.1, Figure 1), on PCLK: everything at
  # APBPERIPH_BASE (0x4000_0000-0x4001_FFFF) sits behind it, so an access
  # costs the core SETUP + ACCESS, two PCLK cycles from the first PCLK edge
  # after it (ARM IHI 0024 §3). The Cortex-M0+ has no write buffer, so a
  # store waits for its transfer as a load does (`posted-writes = false`,
  # src/dev/apb_bridge.rs): firmware that polls SPI1's FIFO empty and then
  # raises a chip select relies on the store landing a transfer later.
  object apb "amba.apb-bridge" { clock = pclk, posted-writes = false }

  # ---------------------------------------------------------------------
  # The map
  # ---------------------------------------------------------------------
  map mem 0x00000000 size flash = syscfg.boot
  map mem 0x08000000 size flash = eflash.array
  map mem 0x20000000 size 6K    = sram
  map mem 0x1fff0000 size 6K    = sysboot
  map mem 0x1fff7500 size 0xa2  = devinfo

  map mem 0x40000400 size 0x6c  = tim3 { bridge = "apb" }
  map mem 0x40002000 size 0x6c  = tim14 { bridge = "apb" }
  map mem 0x40002c00 size 0x0c  = wwdg { bridge = "apb" }
  map mem 0x40003000 size 0x14  = iwdg { bridge = "apb" }
  map mem 0x40004400 size 0x30  = usart2 { bridge = "apb" }
  map mem 0x40005400 size 0x2c  = i2c1 { bridge = "apb" }
  map mem 0x40007000 size 0x80  = pwr { bridge = "apb" }
  map mem 0x40010000 size 0x100 = syscfg { bridge = "apb" }
  map mem 0x40012c00 size 0x6c  = tim1 { bridge = "apb" }
  map mem 0x40013000 size 0x24  = spi1 { bridge = "apb" }
  map mem 0x40013800 size 0x30  = usart1 { bridge = "apb" }
  map mem 0x40014400 size 0x6c  = tim16 { bridge = "apb" }
  map mem 0x40014800 size 0x6c  = tim17 { bridge = "apb" }
  map mem 0x40015800 size 0x10  = dbgmcu { bridge = "apb" }
  map mem 0x40021000 size 0x64  = rcc
  map mem 0x40021800 size 0x88  = exti
  map mem 0x40022000 size 0x84  = eflash
  map mem 0x40023000 size 0x18  = crc
  map mem 0x50000000 size 0x2c  = gpioa
  map mem 0x50000400 size 0x2c  = gpiob
  map mem 0x50000800 size 0x2c  = gpioc
  map mem 0x50001400 size 0x2c  = gpiof

  # ---------------------------------------------------------------------
  # Interrupts: `IRQn_Type` in stm32c011xx.h, interrupt n -> cpu.irq{n}
  # ---------------------------------------------------------------------
  wire wwdg.ewi      -> cpu.irq0    # WWDG
  wire eflash.irq    -> cpu.irq3    # FLASH
  wire rcc.irq       -> cpu.irq4    # RCC
  wire exti.irq0     -> cpu.irq5    # EXTI0_1
  wire exti.irq1     -> cpu.irq5
  wire exti.irq2     -> cpu.irq6    # EXTI2_3
  wire exti.irq3     -> cpu.irq6
  for n in 4..16 {
    wire exti.irq${n} -> cpu.irq7   # EXTI4_15
  }
  wire tim1.irq      -> cpu.irq13   # TIM1_BRK_UP_TRG_COM
  wire tim1.irq-up   -> cpu.irq13
  wire tim1.irq-trg  -> cpu.irq13
  wire tim1.irq-cc   -> cpu.irq14   # TIM1_CC
  wire tim3.irq      -> cpu.irq16   # TIM3
  wire tim14.irq     -> cpu.irq19   # TIM14
  wire tim16.irq     -> cpu.irq21   # TIM16
  wire tim16.irq-up  -> cpu.irq21
  wire tim16.irq-trg -> cpu.irq21
  wire tim16.irq-cc  -> cpu.irq21
  wire tim17.irq     -> cpu.irq22   # TIM17
  wire tim17.irq-up  -> cpu.irq22
  wire tim17.irq-trg -> cpu.irq22
  wire tim17.irq-cc  -> cpu.irq22
  wire i2c1.ev       -> cpu.irq23   # I2C1: event and error share it
  wire i2c1.er       -> cpu.irq23
  wire spi1.irq      -> cpu.irq25   # SPI1
  wire usart1.irq    -> cpu.irq27   # USART1
  wire usart2.irq    -> cpu.irq28   # USART2
""")
    w("  # Every pin of every port into the EXTI mux; EXTICR picks one per line.")
    for port in PORTS:
        w(f"  for n in 0..16 {{ wire gpio{port}.p${{n}} -> exti.p{port}${{n}} }}")
    w("""
  # ---------------------------------------------------------------------
  # Clock enables and resets, RCC -> peripheral: `RCC_IOPENR_*_Pos`,
  # `RCC_AHBENR_*_Pos`, `RCC_APBENR1_*_Pos`, `RCC_APBENR2_*_Pos`.
  # ---------------------------------------------------------------------""")
    gates = [
        ("iop", 0, "gpioa"),
        ("iop", 1, "gpiob"),
        ("iop", 2, "gpioc"),
        ("iop", 5, "gpiof"),
        ("ahb1", 12, "crc"),
        ("apb1", 1, "tim3"),
        ("apb1", 17, "usart2"),
        ("apb1", 21, "i2c1"),
        ("apb1", 28, "pwr"),
        ("apb2", 0, "syscfg"),
        ("apb2", 11, "tim1"),
        ("apb2", 12, "spi1"),
        ("apb2", 14, "usart1"),
        ("apb2", 15, "tim14"),
        ("apb2", 17, "tim16"),
        ("apb2", 18, "tim17"),
    ]
    for bank, bit, dev in gates:
        w(f"  wire rcc.{bank}en{bit} -> {dev}.enable")
        w(f"  wire rcc.{bank}rst{bit} -> {dev}.reset")
    w("  wire rcc.apb1en11 -> wwdg.enable")
    w("""
  # Resets. Each source latches its own cause in RCC_CSR2; they also meet
  # at a wire.or into the core, which is the whole reset on a board that
  # sets `system-reset = false` (see the header).
  object sysreset "wire.or" { inputs = 5 }
  wire cpu.sysresetreq -> rcc.sftrst
  wire cpu.sysresetreq -> sysreset.in0
  wire iwdg.reset      -> rcc.iwdgrst
  wire iwdg.reset      -> sysreset.in1
  wire wwdg.reset      -> rcc.wwdgrst
  wire wwdg.reset      -> sysreset.in2
  wire eflash.reset    -> rcc.oblrst
  wire eflash.reset    -> sysreset.in3
  wire sysboot.core-reset -> sysreset.in4    # Go: the application's vectors
  wire sysreset.out    -> cpu.reset
  # NRST, the reset pad (RM0490 §6.1.2): `rcc.nrst`, active low. Pulled
  # up when nothing drives it. Its falling edge sets PINRSTF and resets the
  # chip, core and peripherals, and nothing outside it; while it stays low
  # the core is held, and it boots from reset when the pad rises.
  wire rcc.hold        -> cpu.hold
  wire dbgmcu.iwdg     -> iwdg.freeze
  wire dbgmcu.wwdg     -> wwdg.freeze

  # The boot decision, latched by SYSCFG at its reset.
  wire sysboot.mem-mode0 -> syscfg.mem-mode0
  wire sysboot.mem-mode1 -> syscfg.mem-mode1""")
    return "\n".join(out)


HEADER = """# {name} — an STMicroelectronics STM32C011F6 (TSSOP20).
#
#   {usage}
#
# A Cortex-M0+ at up to 48 MHz with 32 KiB of flash (16 KiB on an F4) and
# 6 KiB of SRAM: ST's smallest Cortex-M0+ line. It runs from its 48 MHz RC
# divided by HSIDIV — 12 MHz out of reset, 48 MHz once firmware clears it —
# and has no PLL.
#
# Generated, with its sibling, by scripts/gen-stm32c0-machines.py:
# machines/stm32c011.machine is the chip as a board of its own and
# machines/stm32c011-chip.machine the same chip as a `template` a larger
# board instantiates. Edit the script, not this file.
#
# Sources: ST **RM0490** Rev 6 (STM32C0 reference manual) for the memory map,
# every register and reset value modelled; ST **DS13866** Rev 5 (the
# STM32C011x4/x6 datasheet) for the memory sizes and the package. ST's CMSIS
# device header `stm32c011xx.h` (Apache-2.0, cmsis-device-c0 v1.4.1) for every
# base address and for the vector table (`IRQn_Type`), which is where each
# `cpu.irqN` number below comes from. The ARMv6-M Architecture Reference
# Manual (DDI 0419E) and the Cortex-M0+ TRM for the core. No emulator source
# of any licence was consulted (ROADMAP.md §1). docs/platforms/stm32c0.md has
# the full account.
#
# * **Boot.** The core fetches its vectors at zero, through SYSCFG's alias,
#   which follows `CFGR1.MEM_MODE`. What `MEM_MODE` resets to is RM0490
#   Table 9's decision — BOOT0, the option bits, and the empty check that
#   sends a blank part to the bootloader — which `sysboot` makes.
# * **The system bootloader.** `st.sysboot` is ST's I2C bootloader as a
#   behavioural model written from AN4221 and AN2606 (no ROM image): Get,
#   Get Version, Get ID, Read Memory, Go, Write Memory and Erase with their
#   No-Stretch forms, at 0x64 on I2C1's bus, programming `eflash` and
#   handing the core to the application on Go. USART1 is not modelled.
# * **Not placed:** the ADC, the RTC/TAMP, DMA1 and DMAMUX, and the
#   kernel-clock selections in `RCC_CCIPR`. Their addresses are unmapped and
#   an access to one faults.
# * **`system-reset`.** With it a reset cause — `SYSRESETREQ`, a watchdog,
#   `OBL_LAUNCH` — resets the whole machine, as it resets the whole chip.
#   A board that carries this chip beside another one sets it false, or one
#   chip's watchdog would reset the other: the cause then resets this core,
#   and its peripherals keep their state.
# * **NRST.** `rcc.nrst` is the reset pad, active low: a board that drives
#   it writes `wire main.gpioe.p6 -> copro.rcc.nrst {{ pull = "up" }}`. Low
#   resets this chip alone — core and peripherals, PINRSTF set — and holds
#   it until the pad rises. Undriven it is pulled up and does nothing.
"""


def emit_board():
    text = HEADER.format(
        name="stm32c011", usage="rsemu run stm32c011 --media firmware=app.bin"
    )
    text += '\nmachine "stm32c011" {\n'
    for name, default, meaning in KNOBS:
        text += f"  param {name} = {default}   # {meaning}\n"
    text += "\n" + body() + "\n}\n"
    return text


def emit_chip():
    text = HEADER.format(
        name="stm32c011-chip",
        usage='include "stm32c011-chip.machine"  then  instance copro = stm32c011()',
    )
    text += """#
# This file is a fragment: a `template` and no `machine`. The arguments are
# the catalog board's `param`s:
#
"""
    for name, default, meaning in KNOBS:
        text += f"#   {name} (default {default}): {meaning}\n"
    args = ", ".join(f"{n} = {d}" for n, d, _ in KNOBS)
    text += f"\ntemplate stm32c011({args}) {{\n" + body() + "\n}\n"
    return text


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = sys.argv[1]
    with open(f"{out}/stm32c011.machine", "w") as f:
        f.write(emit_board())
    with open(f"{out}/stm32c011-chip.machine", "w") as f:
        f.write(emit_chip())


if __name__ == "__main__":
    main()
