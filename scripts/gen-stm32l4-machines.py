#!/usr/bin/env python3
"""Generate the STM32L4 and L4+ machines: stm32l476, stm32l496, stm32l4s5.

Usage: scripts/gen-stm32l4-machines.py machines
       scripts/gen-stm32l4-machines.py --check machines

The STM32L47x/L48x and L49x/L4Ax are one reference manual (RM0351) and one
die family, so a second part is a second entry in PARTS: a `.machine` file has
no include the catalog can resolve, and a file written from a table cannot
drift from its siblings. `line` says which a part is — "l47" for the
L47x/L48x, "l49" for the L49x/L4Ax, "l4p" for the L4+ (RM0432) — and every
difference the manuals draw hangs off it. The L4+ is a different die, but its
peripherals sit at the L4's addresses with the L4's timers, I2Cs, SPIs,
watchdogs and RTC, so it shares this script rather than copying it: what it
changes (DMAMUX instead of CSELR, the SDMMC with its own DMA, two OCTOSPIs and
their I/O manager, HASH, SRAM3, the vector table) is the `l4p` branches.
docs/platforms/stm32l4.md has the inventory this is drawn from, the manual
sections each fact was read in, and the short list of what was not checked
against the manual.

`--check` writes nothing: it regenerates every file in memory and fails,
naming the file, if what is on disk differs — the script and its output
cannot drift apart without a red check.
"""
import sys

# Every port any of the CMSIS headers defines: `GPIOA_BASE`…`GPIOH_BASE` on
# the L476, and `GPIOI_BASE` as well on the L496 and the L4S5.
ALL_PORTS = "abcdefghi"

PARTS = {
    "stm32l476": dict(
        line="l47",
        title="STMicroelectronics STM32L476RGT6",
        board="NUCLEO-L476RG",
        package="LQFP64",
        # `LL_UTILS_PACKAGETYPE_LQFP64` in stm32l4xx_ll_utils.h.
        package_code=0x00,
        flash="1M",
        flash_kb=1024,
        sram1="96K",
        sram2="32K",
        ports="abcdefgh",
        header_file="stm32l476xx.h",
    ),
    "stm32l496": dict(
        line="l49",
        title="STMicroelectronics STM32L496RGT6",
        board=None,
        package="LQFP64",
        # RM0351 Rev 11 §49.3, PKG[4:0]: "00000: LQFP64".
        package_code=0x00,
        flash="1M",
        flash_kb=1024,
        sram1="256K",
        sram2="64K",
        ports="abcdefghi",
        header_file="stm32l496xx.h",
    ),
    "stm32l4s5": dict(
        line="l4p",
        title="STMicroelectronics STM32L4S5VIT6",
        board=None,
        package="LQFP100",
        # RM0432 Rev 9 §58.3 ("For STM32L4Rxxx and STM32L4Sxxx devices"),
        # PKG[4:0]: "00010: LQFP100 without DSI".
        package_code=0x02,
        flash="2M",
        flash_kb=2048,
        sram1="192K",
        sram2="64K",
        sram3="384K",
        ports="abcdefghi",
        header_file="stm32l4s5xx.h",
    ),
}

# Reset values, RM0351 Rev 11 §8.5.1 (MODER: "0xABFF FFFF (for port A)",
# "0xFFFF FEBF (for port B)", "On STM32L47x/L48x: … 0xFFFF FFFF (for ports
# C..G) … 0x0000 000F (for port H)" and "On STM32L49x/L4Ax: … 0xFFFF FFFF (for
# ports C..H) … 0x00FF FFFF (for port I)"), §8.5.3 (OSPEEDR: "0x0C00 0000
# (for port A)", zero for the others) and §8.5.4 (PUPDR: "0x6400 0000 (for
# port A)", "0x0000 0100 (for port B)", zero for the others). Every pin is
# analog but the five debug pins; an L47x's port H is the two pins it has,
# an L49x's the full sixteen and its port I twelve.
GPIO_RESET = {
    "a": "moder-reset = 0xabffffff, ospeedr-reset = 0x0c000000, pupdr-reset = 0x64000000",
    "b": "moder-reset = 0xfffffebf, pupdr-reset = 0x00000100",
}
# RM0432 Rev 9 §8.4.1, the L4+: "0xFFFF FFFF (for ports C..G), I" and
# "0x0000 000F (for port H)"; OSPEEDR and PUPDR as on the L4 (§8.4.3, §8.4.4).
GPIO_RESET_LINE = {
    "l47": {"h": "moder-reset = 0x0000000f"},
    "l49": {"i": "moder-reset = 0x00ffffff"},
    "l4p": {"h": "moder-reset = 0x0000000f"},
}
GPIO_RESET_OTHER = "moder-reset = 0xffffffff"


def gpio_reset(p, c):
    return GPIO_RESET.get(c) or GPIO_RESET_LINE[p["line"]].get(c, GPIO_RESET_OTHER)


def size(s):
    """`96K` as prose: `96 KiB`."""
    return f"{s[:-1]} {s[-1]}iB"


def intro(name, p):
    if p["line"] == "l4p":
        return f"""# A Cortex-M4 with FPv4-SP-D16 at up to 120 MHz — the STM32L4+ die of
# RM0432 — with {size(p['flash'])} of dual-bank flash, {size(p['sram1'])} of SRAM1, {size(p['sram2'])} of SRAM2 and
# {size(p['sram3'])} of SRAM3 in one run from 0x20000000, in the {p['package']} package
# with USART2 as the console. It boots on the 4 MHz MSI through the alias at
# zero, and `st.rcc` re-rates the clock tree as firmware programs it. The
# firewall is in the core's bus path, and both OCTOSPIs are placed behind
# their I/O manager, whose port 1 is the named SPI bus `ospi-p1`: a board
# puts its serial memory there.
"""
    if p["line"] == "l47":
        return f"""# A Cortex-M4 with FPv4-SP-D16, {size(p['flash'])} of flash, {size(p['sram1'])} of SRAM1 and {size(p['sram2'])}
# of SRAM2, in the {p['package']} package used on ST's {p['board']}, with USART2
# — the ST-LINK virtual COM port on that board — as the console. It boots on
# the 4 MHz MSI through the alias at zero, and `st.rcc` re-rates the clock
# tree as firmware programs it.
"""
    return f"""# A Cortex-M4 with FPv4-SP-D16, {size(p['flash'])} of flash, {size(p['sram1'])} of SRAM1 and {size(p['sram2'])}
# of SRAM2 — the STM32L49x/L4Ax half of RM0351 — in the {p['package']} package,
# with USART2 as the console. SRAM2 answers at 0x10000000 and again at
# 0x20040000, straight after SRAM1. It boots on the 4 MHz MSI through the
# alias at zero, and `st.rcc` re-rates the clock tree as firmware programs it.
# The firewall is placed, in the core's bus path: the core and the DMA
# controllers reach the memory map through it.
"""


def sources(name, p):
    if p["line"] == "l4p":
        return """# Sources. ST **RM0432** Rev 9 (the STM32L4+ reference manual) — its
# "STM32L4Rxxx and STM32L4Sxxx" rows wherever it gives two — for the memory
# map (Table 1) and SRAM2's alias at 0x20030000 (§2.4), the flash and its
# option bytes (§3), `MEM_MODE` (§9.2.1), the vector table (Table 76), the
# EXTI lines (Table 78) and their mask reset values (§16.5.1, §16.5.7), the
# DMAMUX request map (Table 54), the GPIO reset values (§8.4), the RCC
# (§6.4), the PWR's CR5 (§5.4.26), the firewall (§4), the OCTOSPI I/O
# manager (§20), the SDMMC (§54), the HASH (§35), the AES (§36), the
# DBGMCU (§57.6.1: "0x470 for STM32L4Rxxx and STM32L4Sxxx devices", REV_ID
# "0x101F: Revision V") and the package code (§58.3). ST **DS12024** Rev 4 (the
# STM32L4S5xx/S7xx/S9xx datasheet) for the memory sizes (§3.5: "192 Kbytes
# mapped at address 0x2000 0000 (SRAM1)", "64 Kbytes located at address
# 0x1000 0000 … also mapped at address 0x2003 0000", "384 Kbytes mapped at
# address 0x2004 0000 - (SRAM3)"; Table 128: "V = 100 pins", "I = 2 Mbytes
# of Flash memory"), Table 2 (on the S5VI: one OctoSPI port and FMC bank 1
# only) and the LQFP100 pinout (Figure 16). ST's CMSIS device header
# `stm32l4s5xx.h` (cmsis-device-l4 v1.7.5, Apache-2.0) for every base
# address, `IRQn_Type` and `RCC_*ENR_*EN_Pos` below, each checked against
# Table 1 and Table 76. docs/platforms/stm32l4.md has the account. No
# emulator source of any licence was consulted (ROADMAP.md §1).
"""
    if p["line"] == "l47":
        return """# Sources. ST **RM0351** Rev 11 (the STM32L47x/L48x/L49x/L4Ax reference
# manual) for the memory map (Figure 3, Table 1), the flash organisation and
# OTP area (Table 8), the boot modes (§2.6.1, Table 4) and `MEM_MODE`
# (§9.2.1), the vector table (Table 61), the EXTI lines (Table 62) and their
# mask reset values (§14.5.1, §14.5.7), the DMA request map (Tables 46 and
# 47), the GPIO reset values (§8.5) and the DBGMCU (§48.6.1, §48.16). ST
# **DS10198** Rev 11 (the STM32L476xx datasheet) for the memory sizes (§3.5:
# "96 Kbyte mapped at address 0x2000 0000 (SRAM1)", "32 Kbyte located at
# address 0x1000 0000 … (SRAM2)"; Table 134: "G = 1 MB of flash memory",
# "R = 64 pins"), the LQFP64 pinout (Figure 16) and the LSI (Table 61's
# fLSI, 31.04 to 32.96 kHz at 30 °C). ST's CMSIS device header
# `stm32l476xx.h` (cmsis-device-l4 v1.7.5, commit dc04e41a, Apache-2.0) for
# every base address, `IRQn_Type` and `RCC_*ENR_*EN_Pos` below — each base
# and vector was then checked against Table 1 and Table 61. ST's L4 HAL and
# LL drivers (stm32l4xx-hal-driver v1.13.6, BSD-3-Clause; read, not copied)
# for the package code (`LL_UTILS_PACKAGETYPE_LQFP64`) and the HSE value
# (`stm32l4xx_hal_conf_template.h`). docs/platforms/stm32l4.md quotes the
# lines relied on and lists what was not verified against the manual. No
# emulator source of any licence was consulted (ROADMAP.md §1).
"""
    return """# Sources. ST **RM0351** Rev 11 (the STM32L47x/L48x/L49x/L4Ax reference
# manual) — its "STM32L49x/L4Ax" rows wherever it gives two — for the memory
# map (Figure 4, Table 2) and SRAM2's alias at 0x20040000 (§2.4: "On
# STM32L49x/L4Ax devices, the SRAM2 is aliased at address 0x2004 0000,
# offering a continuous address space with the SRAM1"), the flash
# organisation and OTP area (Table 8), `MEM_MODE` (§9.2.1), the vector table
# (Table 61, positions 82–90 for this line), the EXTI lines (Table 62, line
# 40 for I2C4) and their mask reset values (§14.5.1; §14.5.7: "0x0000 0187
# for STM32L49x/L4Ax devices"), the DMA request map (Tables 46 and 47), the
# GPIO reset values (§8.5), the RCC reset values and `CRRCR` (§6.4), the
# firewall (§4) and the DBGMCU (§48.6.1: "0x461 for STM32L49x/L4Ax
# devices", REV_ID "0x2000: Rev B"; §48.16), and the package code (§49.3).
# ST **DS11585** Rev 20 (the STM32L496xx datasheet) for the memory sizes
# (§3.5: "256 Kbyte mapped at address 0x2000 0000 (SRAM1)", "64 Kbyte
# located at address 0x1000 0000 with hardware parity check (SRAM2)"; Table
# 135: "G = 1 MByte of flash memory", "R = 64 pins") and the LQFP64 pinout
# (Figure 18). ST's CMSIS device header `stm32l496xx.h` (cmsis-device-l4
# v1.7.5, Apache-2.0) for every base address, `IRQn_Type` and
# `RCC_*ENR_*EN_Pos` below, each checked against Table 2 and Table 61. The
# HSE value is the HAL configuration template's, as on the stm32l476.
# docs/platforms/stm32l4.md has the account. No emulator source of any
# licence was consulted (ROADMAP.md §1).
"""


def not_here(name, p):
    if p["line"] == "l4p":
        return """# DAC1, OPAMP1/2, COMP1/2, VREFBUF, CAN1, LPTIM1/2, SAI1/2, DFSDM1, DCMI,
# DMA2D and GFXMMU: none has a class in the tree, and an access to any of
# their addresses is a BusFault. PKA is not on this die
# (`stm32l4s5xx.h` has no PKA_BASE). The HSI48 answers `CRRCR.HSI48RDY`
# (`st.rcc`, `variant = "l4plus"`) and drives nothing; the CRS is placed
# with no sync source, so its trim is storage. The USB OTG FS is
# placed (`usb.dwc2`, `variant = "l4"`, at the end of this file), with its
# 48 MHz clock a fixed domain. The system memory at 0x1FFF0000 is a fixed
# fill, not ST's boot loader (see `sysmem` below), and
# `SYSCFG_MEMRMP.FB_MODE` (the bank swap) is
# not modelled. I2C1–4 and SPI1–3 are placed with nothing on their buses,
# SDMMC1 with an empty card slot. The U(S)ARTs', the I2Cs', the SPIs', the
# HASH's and the AES's DMA requests reach DMA1/DMA2 through the DMAMUX; the
# timers' do not,
# and the OCTOSPI model's `DMAEN` is inert.
# OCTOSPI2 has no pins on the LQFP100 (DS12024 Table 2: "OctoSPI 1" on the
# S5VI): it is on the die and placed, and its port is a bus nothing is on.
# DBGMCU's freeze bits are the L47x's.
"""
    if p["line"] == "l47":
        return """# DAC1, OPAMP1/2, COMP1/2, VREFBUF, CAN1, LCD, LPTIM1/2, SWPMI1,
# SAI1/2, DFSDM1 and QUADSPI: none has a class in the tree, and an
# access to any of their addresses is a BusFault. The USB OTG FS is
# placed (`usb.dwc2`, `variant = "l4"`, at the end of this file), with its
# 48 MHz clock a fixed domain: `RCC_CCIPR.CLK48SEL` is not modelled. The
# firewall has a class (`st.firewall`) and is not placed: it sits in the
# core's bus, and docs/platforms/stm32l4.md says why this board leaves it
# out. The system memory at 0x1FFF0000 is a fixed fill, not ST's boot
# loader (see `sysmem` below).
# I2C1–3 and SPI1–3 are placed with nothing on their buses, SDMMC1 with an
# empty card slot. The U(S)ARTs', the I2Cs', the SPIs' and SDMMC1's DMA
# requests are wired; the timers' are not (Tables 46 and 47's timer rows do
# not survive text extraction legibly).
"""
    return """# DAC1, OPAMP1/2, COMP1/2, VREFBUF, CAN1/2, LCD, LPTIM1/2, SWPMI1, SAI1/2,
# DFSDM1, QUADSPI, DCMI and DMA2D: none has a class in the tree, and an
# access to any of their addresses is a BusFault. The HSI48 answers
# `CRRCR.HSI48RDY` (`st.rcc`, `variant = "l49"`) and drives nothing; the CRS
# is placed with no sync source, so its trim is storage. The USB OTG FS is
# placed (`usb.dwc2`, `variant = "l4"`, at the end of this file), with its 48
# MHz clock a fixed domain: `RCC_CCIPR.CLK48SEL` is not modelled. The system
# memory at 0x1FFF0000 is a fixed fill, not ST's boot loader (see `sysmem`
# below). I2C1–4 and SPI1–3
# are placed with nothing on their buses, SDMMC1 with an empty card slot. The
# U(S)ARTs', the I2Cs', the SPIs' and SDMMC1's DMA requests are wired; the
# timers' are not. DBGMCU's freeze bits are the L47x's: `DBG_CAN2_STOP` and
# `DBG_I2C4_STOP` are not stored. The SRAM2 write protection
# (`SYSCFG_SWPR`/`SWPR2`) and its parity check are not modelled.
"""


def header(name, p):
    return f"""# {name} — an {p['title']}.
#
#   rsemu run {name} --media firmware=app.bin
#
{intro(name, p)}#
# Generated by scripts/gen-stm32l4-machines.py. Edit the script, not this
# file.
#
{sources(name, p)}#
# ---------------------------------------------------------------------------
# What is not here
# ---------------------------------------------------------------------------
#
{not_here(name, p)}#
# The FMC is placed, as its NOR/PSRAM controller: the NAND bank's memory
# (0x80000000) is not mapped, and nothing is attached to the external bus.
"""


def otg_fs(p):
    """The USB OTG FS block: object, region, vector and RCC gate together.

    One section rather than a row in each of the lists above, so that it
    reads — and merges — as one thing.
    """
    if p["line"] == "l4p":
        return [
            "",
            "  # ---------------------------------------------------------------------",
            "  # USB OTG FS (RM0432 Rev 9 §56)",
            "  # ---------------------------------------------------------------------",
            "  # The L4's core and the L4's numbers — \"Up to 12 host channels\", six",
            "  # bidirectional device endpoints, \"a dedicated RAM of 1.25 Kbytes\"",
            "  # (§56.3) — but OTG_CID's \"Reset value: 0x0000 3000\" (§56.15.16). On",
            "  # the named USB bus `usb`, its 48 MHz a fixed domain as on the L476",
            "  # (the comments in machines/stm32l476.machine say what that leaves out).",
            "  object otgfs \"usb.dwc2\" {",
            "    clock     = hse * 48000000 / hse-hz",
            "    bus       = \"usb\"",
            "    variant   = \"l4\"",
            "    channels  = 12",
            "    endpoints = 6",
            "    fifo      = 320",
            "    cid       = 0x3000",
            "  }",
            "  # `USB_OTG_FS_PERIPH_BASE`, 0x50000000 (Table 1); `OTG_FS_IRQn`, 67",
            "  # (Table 76); `RCC_AHB2ENR_OTGFSEN_Pos` and `..._OTGFSRST_Pos`, 12.",
            "  map mem ahb2-base + 0x08000000 size 256K = otgfs",
            "  wire otgfs.irq -> cpu.irq67",
            "  wire rcc.ahb2en12 -> otgfs.enable",
            "  wire rcc.ahb2rst12 -> otgfs.reset",
        ]
    return [
        "",
        "  # ---------------------------------------------------------------------",
        "  # USB OTG FS (RM0351 Rev 11 §47; docs/platforms/stm32l4.md has the",
        "  # register-by-register comparison with the model)",
        "  # ---------------------------------------------------------------------",
        "  # The part's instance of the core: \"Up to 12 host channels\" (§47.2.2),",
        "  # \"Device bidirectional endpoints (including EP0): 6\" (Table 322), \"a",
        "  # dedicated RAM of 1.25 Kbytes\" (§47.2.1) — 320 words — and OTG_CID's",
        "  # \"Reset value: 0x0000 2000\" (§47.15.16). It plugs its device half into",
        "  # port 0 of the named USB bus `usb`; a host, or a test, opens the same",
        "  # name to be the other end of the cable.",
        "  #",
        "  # Its clock is the 48 MHz domain (§47.4.3: \"The USB OTG_FS receives the",
        "  # 48 MHz clock from the reset and clock controller\"), a fixed 48 MHz. It",
        "  # is a fixed domain: RCC_CCIPR.CLK48SEL — which of PLLSAI1 \"Q\", PLL \"Q\"",
        "  # or the MSI supplies it, and \"no clock selected\" at its reset value",
        "  # (§6.4.28) — is not modelled, so the block has its 48 MHz whatever",
        "  # CCIPR holds and whether or not the selected source is running. Only",
        "  # the host role counts it (HFIR's frame interval); the device role has",
        "  # no timer in this model.",
        "  object otgfs \"usb.dwc2\" {",
        "    clock     = hse * 48000000 / hse-hz",
        "    bus       = \"usb\"",
        "    variant   = \"l4\"",
        "    channels  = 12",
        "    endpoints = 6",
        "    fifo      = 320",
        "    cid       = 0x2000",
        "  }",
        "  # `USB_OTG_FS_PERIPH_BASE`, 0x50000000; RM0351 Table 1: \"0x5000 0000 -",
        "  # 0x5003 FFFF 256 KB OTG_FS\".",
        "  map mem ahb2-base + 0x08000000 size 256K = otgfs",
        "  # `OTG_FS_IRQn`; RM0351 Table 61, position 67: \"OTG_FS global",
        "  # interrupt\". The wake-up is EXTI's direct line 17 (Table 62), which",
        "  # nothing drives: the model raises no wake-up from Stop.",
        "  wire otgfs.irq -> cpu.irq67",
        "  # `RCC_AHB2ENR_OTGFSEN_Pos` and `RCC_AHB2RSTR_OTGFSRST_Pos`, both 12.",
        "  # PWR_CR2.USV (\"Setting this bit is mandatory to use the USB OTG_FS",
        "  # peripheral\", RM0351 §5.4.2) is stored by `st.pwr` and gates nothing",
        "  # here: the VDDUSB isolation is not modelled.",
        "  wire rcc.ahb2en12 -> otgfs.enable",
        "  wire rcc.ahb2rst12 -> otgfs.reset",
    ]


def tsc(p):
    """The touch sensing controller: object, region, vector and RCC gate.

    Every part here has one, at one address, on one vector and one gate bit:
    RM0351 Tables 1 and 2 and RM0432 Table 1 put it at 0x4002 4000 (1 KB),
    RM0351 Table 61 and RM0432 Table 76 at position 77 ("TSC global
    interrupt", 0x0000 0174), and both RCC chapters at bit 16 of
    AHB1ENR/AHB1RSTR.
    """
    manual = "RM0432 Rev 9 §31" if p["line"] == "l4p" else "RM0351 Rev 11 §26"
    return [
        "",
        "  # ---------------------------------------------------------------------",
        f"  # TSC, the touch sensing controller ({manual}; src/dev/stm32/tsc.rs)",
        "  # ---------------------------------------------------------------------",
        "  # Eight analog I/O groups, timed on HCLK. What its electrodes read is the",
        "  # host object `tsc` (`dev::stm32::tsc::touch`): untouched, every channel",
        "  # counts a flat 1000; a full finger takes 200 off. `keys` names keys over",
        "  # the electrodes for the host keyboard. The AF9 pins are not modelled:",
        "  # the electrodes are the host object, not the GPIO pads.",
        "  object tsc \"st.tsc\" { clock = hclk, port = \"tsc\", keys = tsc-keys }",
        "  # `TSC_BASE`, 0x40024000: \"0x4002 4000 - 0x4002 43FF 1 KB TSC\".",
        "  map mem ahb1-base + 0x4000 size 0x54 = tsc",
        "  # `TSC_IRQn`, position 77: \"TSC global interrupt\".",
        "  wire tsc.irq -> cpu.irq77",
        "  # `RCC_AHB1ENR_TSCEN_Pos` and `RCC_AHB1RSTR_TSCRST_Pos`, both 16.",
        "  wire rcc.ahb1en16 -> tsc.enable",
        "  wire rcc.ahb1rst16 -> tsc.reset",
    ]


def firewall(p):
    """The firewall, in the core's bus path: spaces, object, maps and wires.

    One section, like the OTG FS, so that a part without it differs by a
    whole block and not by a line in each list.
    """
    l4p = p["line"] == "l4p"
    manual = "RM0432 Rev 9" if l4p else "RM0351 Rev 11"
    table = "Table 1" if l4p else "Table 2"
    line = "an L4+" if l4p else "an L49x/L4Ax"
    return [
        "",
        "  # ---------------------------------------------------------------------",
        f"  # The firewall ({manual} §4; src/dev/stm32/firewall.rs)",
        "  # ---------------------------------------------------------------------",
        "  # It is not beside the bus but in it. The core's space, `cpubus`, holds",
        "  # nothing but the firewall's window over the real map, so every fetch",
        "  # and every load is judged before it is forwarded to `mem`: the call",
        "  # gate is a sequence of *fetches* (§4.3.6), and leaving the protected",
        "  # code is a fetch outside it. DMA1 and DMA2 reach `mem` through the",
        "  # other window, `dmabus`, where every protected segment is a reset",
        "  # \"whatever the Firewall state\" (§4.3.4). Until firmware clears",
        "  # SYSCFG_CFGR1.FWDIS nothing is checked; the cost of the indirection is",
        "  # paid by every firmware all the same (docs/platforms/stm32l4.md).",
        "  #",
        f"  # `vds-bits = 18`: FW_VDSSA/FW_VDSL carry ADD[17:6] on {line} (§4.4.5,",
        "  # §4.4.6), where an L47x has ADD[16:6].",
        "  object firewall \"st.firewall\" {",
        "    space      = mem",
        "    flash-base = flash-base",
        "    sram-base  = sram1-base",
        "    vds-bits   = 18",
        f"    # What it snoops ({manual.split()[0]} §4.3.1): the flash, its boot alias at",
        "    # zero, and SRAM1 -- not SRAM2, nor SRAM2's alias after SRAM1.",
        "    flash-size = flash",
        f"    sram-size  = {p['sram1']}",
        "  }",
        "  map cpubus 0 size 4G = firewall.bus",
        "  map dmabus 0 size 4G = firewall.dma",
        f"  # `FIREWALL_BASE`, 0x40011C00; {manual.split()[0]} {table}: 0x4001 1C00 -",
        "  # 0x4001 1FFF, the firewall.",
        "  map mem apb2-base + 0x1c00 size 0x24 = firewall",
        "  # SYSCFG_CFGR1.FWDIS (§9.2.2) is the enable, high meaning off;",
        "  # RCC_APB2ENR.FWEN (bit 7, §6.4.21) is the register block's clock and",
        "  # step 1 of §4.3.5; and a violation is a system reset whose cause is",
        "  # RCC_CSR.FWRSTF (§6.4.30). There is no interrupt (§4.3.2).",
        "  wire syscfg.fwdis   -> firewall.fwdis",
        "  wire rcc.apb2en7    -> firewall.clken",
        "  wire firewall.reset -> rcc.fwrst",
    ]


def octospi():
    """The two OCTOSPIs and their I/O manager: objects, regions, vectors, gates.

    The L4+ only. One section for the reason the OTG FS is one.
    """
    return [
        "",
        "  # ---------------------------------------------------------------------",
        "  # OCTOSPI1, OCTOSPI2 and the OCTOSPI I/O manager (RM0432 Rev 9 §19, §20)",
        "  # ---------------------------------------------------------------------",
        "  # Each controller masters an SPI bus of its own, `ospi1` and `ospi2`,",
        "  # and the I/O manager is the one slave on both: it forwards a frame to",
        "  # whichever port its matrix gives that controller's chip select and",
        "  # clock — port 1 to OCTOSPI1 and port 2 to OCTOSPI2 out of reset",
        "  # (§20.4.2). The ports are the named SPI buses `ospi-p1` and `ospi-p2`,",
        "  # which a board's serial memory joins on chip select 0:",
        "  #",
        "  #   object psram \"psram.qspi\" { bus = \"ospi-p1\", cs = 0, size = 8M }",
        "  #",
        "  # The memory-mapped windows are `OCTOSPI1_BASE`, 0x90000000, and",
        "  # `OCTOSPI2_BASE`, 0x70000000, 256 MiB each (Table 1).",
        "  object ospi1 \"stm32.octospi\" { link = \"transactional\", bus = \"ospi1\" }",
        "  object ospi2 \"stm32.octospi\" { link = \"transactional\", bus = \"ospi2\" }",
        "  object ospim \"st.octospim\" {",
        "    bus1  = \"ospi1\", bus2  = \"ospi2\"",
        "    port1 = ospi-port1, port2 = ospi-port2",
        "  }",
        "  map mem 0xA0001000 size 1K   = ospi1        # OCTOSPI1_R_BASE",
        "  map mem 0xA0001400 size 1K   = ospi2        # OCTOSPI2_R_BASE",
        "  map mem 0x90000000 size 256M = ospi1.mem    # OCTOSPI1_BASE",
        "  map mem 0x70000000 size 256M = ospi2.mem    # OCTOSPI2_BASE",
        "  map mem ahb2-base + 0x08061c00 size 0x0c = ospim   # OCTOSPIM_BASE, 0x50061C00",
        "  # `OCTOSPI1_IRQn` 71, `OCTOSPI2_IRQn` 76.",
        "  wire ospi1.irq -> cpu.irq71",
        "  wire ospi2.irq -> cpu.irq76",
        "  # `RCC_AHB3ENR_OSPI1EN_Pos` 8, `RCC_AHB3ENR_OSPI2EN_Pos` 9,",
        "  # `RCC_AHB2ENR_OSPIMEN_Pos` 20, and the RSTR bits at the same places.",
        "  wire rcc.ahb3en8  -> ospi1.enable",
        "  wire rcc.ahb3rst8 -> ospi1.reset",
        "  wire rcc.ahb3en9  -> ospi2.enable",
        "  wire rcc.ahb3rst9 -> ospi2.reset",
        "  wire rcc.ahb2en20  -> ospim.enable",
        "  wire rcc.ahb2rst20 -> ospim.reset",
    ]


def body(name, p):
    l47 = p["line"] == "l47"
    l49 = p["line"] == "l49"
    l4p = p["line"] == "l4p"
    # The parts with the firewall in the core's bus path.
    fw = not l47
    out = []
    w = out.append
    w(f'machine "{name}" {{')
    if not l47:
        w('  param console = "console"     # USART2')
    else:
        w('  param console = "console"     # USART2 — the ST-LINK virtual COM port')
    w(f"  param flash   = {p['flash']}")
    w("  param seed    = 1")
    w("  # SDMMC1's card slot. Empty unless a host opens it; an empty socket")
    w("  # answers every command with CTIMEOUT.")
    w('  param sd-slot = "sd0"')
    w("  # Which execution engine the core runs on: `interp`, `jit` or `jit-host`")
    w("  # (`cpu.arm.v7m`'s `engine`, which needs `cpu-arm-v7m-lift` and `jit`).")
    w("  # All three reach the same state hash; the interpreter is the oracle.")
    w('  param engine  = "interp"')
    w("  # The keys a board lays over the touch sensing controller's electrodes,")
    w("  # `name=Gx_IOy+Gx_IOy, ...` (`st.tsc`'s `keys`; see \"TSC\" below).")
    w("  # Empty: the electrodes are there, touched by channel, with no names.")
    w('  param tsc-keys = ""')
    if l4p:
        w("  # The SPI buses the OCTOSPI I/O manager's two ports are. A board's")
        w("  # serial memory goes on one of them (see \"OCTOSPI1, OCTOSPI2\" below).")
        w('  param ospi-port1 = "ospi-p1"')
        w('  param ospi-port2 = "ospi-p2"')
    w("")
    w("  # The memory map: `FLASH_BASE`, `SRAM1_BASE`, `SRAM2_BASE` and the")
    w(f"  # `xxxPERIPH_BASE` definitions of {p['header_file']}.")
    w("  param flash-base  = 0x08000000")
    w("  param sram1-base  = 0x20000000")
    w("  param sram2-base  = 0x10000000")
    if l4p:
        w("  param sram3-base  = 0x20040000")
    w("  param apb1-base   = 0x40000000")
    w("  param apb2-base   = 0x40010000")
    w("  param ahb1-base   = 0x40020000")
    w("  param ahb2-base   = 0x48000000")
    w("  param dbgmcu-base = 0xE0042000")
    w("")
    w("  # The HSE crystal, in Hz: 8 MHz is `HSE_VALUE` in ST's HAL configuration")
    w("  # template. A board with another one overrides this and nothing else —")
    w("  # `st.rcc` takes the crystal from the `osc` it is clocked from")
    w("  # (rsemu#238).")
    w("  param hse-hz = 8000000")
    w("")
    w("  # The reference oscillator. Every internal source is an exact ratio of")
    w("  # it (docs/techniques/clock-control.md, \"It does not reparent\"),")
    w("  # written `hse * RATE / hse-hz` so that its rate does not move with the")
    w("  # crystal: the MSI's reset 4 MHz is hse * 4000000 / hse-hz.")
    w("  osc hse = hse-hz Hz")
    w("  osc lsi = 32000 Hz")
    w("  osc lse = 32768 Hz")
    w("  # One tick of a USART's domain is one character time: 115200 baud, 10")
    w("  # bits a character. The baud rate the firmware programs is not modelled.")
    w("  osc uartclk = 11520 Hz")
    w("")
    w("  # The clock tree RCC drives, at its reset values: SYSCLK on the MSI at")
    w("  # 4 MHz, every prescaler at /1. RCC re-rates these.")
    w("  object sysclk  \"clock\" { clock = hse * 4000000 / hse-hz }")
    w("  object hclk    \"clock\" { clock = sysclk }")
    w("  object pclk1   \"clock\" { clock = hclk }")
    w("  object pclk2   \"clock\" { clock = hclk }")
    w("  object timclk1 \"clock\" { clock = pclk1 }")
    w("  object timclk2 \"clock\" { clock = pclk2 }")
    w("  # RTCCLK, what `RCC_BDCR.RTCSEL` picks: LSE, LSI or HSE / 32 (RM0351")
    w("  # §6.2.14). It hangs off the LSE, the RTC's own can; RCC re-rates it to")
    w("  # the source chosen and holds `rtcen` low until `RTCEN` is set and that")
    w("  # source runs, which out of a backup-domain reset is never.")
    w("  object rtcclk  \"clock\" { clock = lse }")
    w("")
    w("  space mem { width = 32 }")
    if fw:
        w("  # What the core and the bus masters are given: the firewall's two")
        w("  # windows over `mem` (see \"The firewall\" below).")
        w("  space cpubus { width = 32 }")
        w("  space dmabus { width = 32 }")
    w("")
    w("  # `__NVIC_PRIO_BITS` is 4 and `__FPU_PRESENT` 1; the last `IRQn_Type`")
    if l49:
        w("  # is DMA2D_IRQn, 90.")
    elif l4p:
        w("  # is DMAMUX1_OVR_IRQn, 94.")
    else:
        w("  # is FPU_IRQn, 81.")
    # SysTick's external reference is HCLK / 8 from the RCC (RM0351 §6.2,
    # RM0432 §6.2), and SYST_CALIB is "0x4000270F" (RM0351 §13.2: 1 ms at
    # 10 MHz) or "0x4000 3A97" (RM0432 §15.2: 1 ms at 15 MHz).
    w("  object cpu \"cpu.arm.v7m\" {")
    w("    clock         = hclk")
    w(f"    space         = {'cpubus' if fw else 'mem'}")
    w("    part          = \"cortex-m4f\"")
    w("    priority-bits = 4")
    w("    systick-ref-div = 8              # CLKSOURCE = 0 counts HCLK / 8")
    w(f"    syst-calib    = {'0x40003a97' if l4p else '0x4000270f'}")
    w("    engine        = engine")
    w("  }")
    w("")
    w("  object eflash \"st.flash\" {")
    w("    clock   = hclk")
    w(f"    variant = \"{'l4plus' if l4p else 'l4'}\"")
    w("    size    = flash")
    w("    image   = \"firmware\"")
    w("  }")
    w(f"  object sram1 \"ram\" {{ size = {p['sram1']} }}")
    w(f"  object sram2 \"ram\" {{ size = {p['sram2']} }}")
    if l4p:
        w(f"  object sram3 \"ram\" {{ size = {p['sram3']} }}")
    w("")
    w("  # Clocked from the HSE, which is how it knows the crystal: no `hse`.")
    w("  object rcc \"st.rcc\" {")
    w("    clock   = hse")
    w(f"    variant = \"{'l4plus' if l4p else 'l49' if l49 else 'l4'}\"")
    w("    lsi     = 32000")
    w("    lse     = 32768")
    w("    sysclk  = \"sysclk\", hclk = \"hclk\"")
    w("    pclk1   = \"pclk1\", pclk2 = \"pclk2\"")
    w("    timclk1 = \"timclk1\", timclk2 = \"timclk2\"")
    w("    rtcclk  = \"rtcclk\"")
    w("    # The reset controller: a cause resets the whole chip, not the core alone.")
    w("    system-reset = true")
    w("  }")
    if l4p:
        w("  # `CR5.R1MODE`, the range 1 boost mode 120 MHz needs (RM0432 §5.4.26).")
        w("  object pwr \"st.pwr\" { clock = hse * 8000000 / hse-hz, variant = \"l4plus\" }")
    else:
        w("  object pwr \"st.pwr\" { clock = hse * 8000000 / hse-hz, variant = \"l4\" }")
    w("")
    if l4p:
        w("  # MEM_MODE (RM0432 §9.2.1): 000 main flash, 001 system flash, 010 FMC")
        w("  # bank 1, 011 SRAM1, 100 OCTOSPI1, 101 OCTOSPI2. This board always")
        w("  # boots from main flash. The system memory holds a fill rather than")
        w("  # ST's boot loader, and FMC bank 1 and the OCTOSPIs are not offered as")
        w("  # boot sources, so those are 0 (\"no such memory\") and a fetch")
        w("  # through them faults.")
    else:
        w("  # MEM_MODE (RM0351 §9.2.1): 000 main flash, 001 system flash, 010 FMC")
        w("  # bank 1, 011 SRAM1, 110 QUADSPI. It resets to what BOOT0 and nBOOT1")
        w("  # select (Table 4); this board always boots from main flash, BOOT0 = 0.")
        w("  # The system memory holds a fill rather than ST's boot loader, there")
        w("  # is no QUADSPI here and FMC bank 1 is not offered as a boot source,")
        w("  # so those are 0 (\"no such memory\") and a fetch through them faults.")
    w("  object syscfg \"st.syscfg\" {")
    w("    variant      = \"l4\"")
    w(f"    ports        = {len(p['ports'])}")
    w("    space        = mem")
    w("    boot-size    = flash")
    w("    boot-sources = [ flash-base, 0, 0, sram1-base ]")
    w("  }")
    if l4p:
        w("  # Forty-one lines, 0–40: line 40 is I2C4's wake-up, 34 and 39 are")
        w("  # reserved (RM0432 Table 78). The masks reset with the direct lines")
        w("  # enabled: IMR1 \"Reset value: 0xFF82 0000\" (§16.5.1), IMR2 \"Reset")
        w("  # value: 0x0000 0187\" (§16.5.7).")
        w("  object exti \"st.exti\" {")
        w("    variant = \"l4\", lines = 41, imr-reset = 0xff820000, imr2-reset = 0x187")
        w("  }")
    elif l49:
        w("  # Forty-one lines, 0–40: line 40 is I2C4's wake-up, \"Only for")
        w("  # STM32L49x/L4Ax devices\" (RM0351 Table 62). The masks reset with the")
        w("  # direct lines enabled: IMR1 \"Reset value: 0xFF82 0000\" (§14.5.1), IMR2")
        w("  # \"0x0000 0187 for STM32L49x/L4Ax devices\" (§14.5.7).")
        w("  object exti \"st.exti\" {")
        w("    variant = \"l4\", lines = 41, imr-reset = 0xff820000, imr2-reset = 0x187")
        w("  }")
    else:
        w("  # Forty lines, 0–39 (RM0351 Table 62). The masks reset with the direct")
        w("  # lines enabled: IMR1 \"Reset value: 0xFF82 0000\" (§14.5.1), IMR2")
        w("  # \"0x0000 0087 for STM32L47x/L48x devices\" (§14.5.7).")
        w("  object exti \"st.exti\" {")
        w("    variant = \"l4\", lines = 40, imr-reset = 0xff820000, imr2-reset = 0x87")
        w("  }")
    w("")
    w("  # The factory signature at `PACKAGE_BASE` 0x1FFF7500: the package code")
    w("  # (+0), the 96-bit UID at `UID_BASE` (+0x90) and the flash size in KiB at")
    w("  # `FLASHSIZE_BASE` (+0xE0). The UID is drawn from `seed`. The ADC's")
    w("  # VREFINT_CAL at 0x1FFF75AA (+0xAA, ST's LL ADC `VREFINT_CAL_ADDR`), its")
    w("  # typical value. The block runs to 0x1FFF75E4, a word past the flash")
    w("  # size: ST's LL `LL_GetFlashSize()` reads the 16-bit field with a 32-bit")
    w("  # load and masks the low half (issue #158).")
    w("  object devinfo \"st.devinfo\" {")
    w(f"    size = 0xe4, flash-kb = {p['flash_kb']}, seed = seed, package = 0x{p['package_code']:02x}")
    w("    package-offset = 0x0, uid-offset = 0x90, flash-size-offset = 0xe0, vrefint-cal-offset = 0xaa")
    w("  }")
    if l4p:
        w("  # DEV_ID \"0x470 for STM32L4Rxxx and STM32L4Sxxx devices\", REV_ID")
        w("  # \"0x101F: Revision V\", the last listed (RM0432 §57.6.1). The L47x's")
        w("  # register file and freeze bits.")
        w("  object dbgmcu \"st.dbgmcu\" { variant = \"l4\", dev-id = 0x470, rev-id = 0x101f }")
    elif l49:
        w("  # DEV_ID \"0x461 for STM32L49x/L4Ax devices\", REV_ID \"0x2000: Rev B\"")
        w("  # (RM0351 §48.6.1). The L47x's register file and freeze bits.")
        w("  object dbgmcu \"st.dbgmcu\" { variant = \"l4\", dev-id = 0x461, rev-id = 0x2000 }")
    else:
        w("  # DEV_ID 0x415, REV_ID 0x1000 (\"Rev 1\"): RM0351 §48.6.1, the defaults.")
        w("  object dbgmcu \"st.dbgmcu\" { variant = \"l4\" }")
    w("")
    if l4p:
        w(f"  # GPIO {', '.join(c.upper() for c in p['ports'])}: every port of the die (RM0432 Table 1). The {p['package']}")
        w("  # bonds out PA0–15, PB0–15, PC0–15, PD0–15, PE0–15, PH0, PH1 and")
        w("  # PH3-BOOT0 (DS12024 Figure 16); the other pins are pads with nothing")
        w("  # attached, and their registers answer. Reset values: RM0432")
        w("  # §8.4.1–§8.4.4. (`variant = \"l4\"` decodes the L47x's ASCR at +0x2C,")
        w("  # which this die does not have.)")
    elif l49:
        w(f"  # GPIO {', '.join(c.upper() for c in p['ports'])}: every port of the die (RM0351 Table 2). The {p['package']}")
        w("  # bonds out PA0–15, PB0–15, PC0–15, PD2, PH0, PH1 and PH3-BOOT0 (DS11585")
        w("  # Figure 18); the other pins are pads with nothing attached, and their")
        w("  # registers answer. Reset values: RM0351 §8.5.1–§8.5.4.")
    else:
        w(f"  # GPIO {', '.join(c.upper() for c in p['ports'])}: every port of the die (RM0351 Table 1). The {p['package']}")
        w("  # bonds out PA0–15, PB0–15, PC0–15, PD2, PH0 and PH1 (DS10198 Figure")
        w("  # 16); the other pins are pads with nothing attached, and their")
        w("  # registers answer. Reset values: RM0351 §8.5.1–§8.5.4.")
    for c in p["ports"]:
        w(f"  object gpio{c} \"st.gpio\" {{ variant = \"l4\", {gpio_reset(p, c)} }}")
    w("")
    w("  # USART2 is the console. The others open named ports of their own, which")
    if l4p:
        uv = "u5"
        w("  # go nowhere unless a host connects them. `u5` is the FIFO-and-PRESC")
        w("  # block, which is what `USART_TypeDef` is here (PRESC at +0x2C); its")
        w("  # AUTOCR at +0x30 is past the mapping.")
    else:
        uv = "f7"
        w("  # go nowhere unless a host connects them. `f7` is the ISR/RDR/TDR register")
        w("  # file with no FIFO and no PRESC, which is what `USART_TypeDef` is here.")
    w(f"  object usart1  \"st.usart\" {{ clock = uartclk, variant = \"{uv}\", port = \"usart1\" }}")
    w(f"  object usart2  \"st.usart\" {{ clock = uartclk, variant = \"{uv}\", port = console }}")
    w(f"  object usart3  \"st.usart\" {{ clock = uartclk, variant = \"{uv}\", port = \"usart3\" }}")
    w(f"  object uart4   \"st.usart\" {{ clock = uartclk, variant = \"{uv}\", port = \"uart4\" }}")
    w(f"  object uart5   \"st.usart\" {{ clock = uartclk, variant = \"{uv}\", port = \"uart5\" }}")
    w(f"  object lpuart1 \"st.usart\" {{ clock = uartclk, variant = \"{uv}\", port = \"lpuart1\", lpuart = true }}")
    w("")
    w("  # Timers, on the F4/L4 register map. TIM2 and TIM5 are the 32-bit ones;")
    w("  # TIM15–17 have RCR and BDTR in `TIM_TypeDef`, so they are advanced")
    w("  # timers with two channels and one. `OR1`/`OR2` are not modelled, and")
    w("  # `OR3` (+0x64, TIM1 and TIM8) is past the block's end.")
    w("  object tim1  \"st.tim\" { clock = timclk2, variant = \"advanced\", channels = 4 }")
    w("  object tim8  \"st.tim\" { clock = timclk2, variant = \"advanced\", channels = 4 }")
    w("  object tim2  \"st.tim\" { clock = timclk1, variant = \"general\", channels = 4, width = 32 }")
    w("  object tim3  \"st.tim\" { clock = timclk1, variant = \"general\", channels = 4 }")
    w("  object tim4  \"st.tim\" { clock = timclk1, variant = \"general\", channels = 4 }")
    w("  object tim5  \"st.tim\" { clock = timclk1, variant = \"general\", channels = 4, width = 32 }")
    w("  object tim6  \"st.tim\" { clock = timclk1, variant = \"basic\" }")
    w("  object tim7  \"st.tim\" { clock = timclk1, variant = \"basic\" }")
    w("  object tim15 \"st.tim\" { clock = timclk2, variant = \"advanced\", channels = 2 }")
    w("  object tim16 \"st.tim\" { clock = timclk2, variant = \"advanced\", channels = 1 }")
    w("  object tim17 \"st.tim\" { clock = timclk2, variant = \"advanced\", channels = 1 }")
    w("")
    w("  # `IWDG_WINR` exists; `WWDG_CFR.WDGTB` is two bits at 8:7, the class's")
    w("  # default (`WWDG_CFR_WDGTB_Pos`).")
    w("  object iwdg \"st.iwdg\" { clock = lsi, window = true }")
    w("  object wwdg \"st.wwdg\" { clock = pclk1 }")
    w("  # The programmable CRC unit with an eight-bit IDR (`CRC_IDR_IDR_Msk`).")
    w("  object crc  \"st.crc\"  { variant = \"v2\" }")
    if l4p:
        w("  # `RNG_CR` has CED at 5 (`RNG_CR_CED_Pos`). The RNG has its own clock;")
        w("  # its numbers come from `seed`, not the host.")
        w("  object rng  \"st.rng\"  { clock = hse * 8000000 / hse-hz, seed = seed, ced = true }")
        w("  # The HASH processor: SHA-1, SHA-224, SHA-256, MD5 and HMAC (RM0432 §35,")
        w("  # the block `variant = \"v2\"` models).")
        w("  object hash \"st.hash\" { variant = \"v2\" }")
        w("  # The AES hardware accelerator: ECB, CBC, CTR, GCM, GMAC and CCM with")
        w("  # 128- or 256-bit keys (RM0432 §36). A Coldcard Mk4's boot loader")
        w("  # stores its seed through it.")
        w("  object aes  \"st.aes\" { }")
    else:
        w("  # `RNG_CR` is RNGEN and IE alone: no CED. The RNG has its own clock; its")
        w("  # numbers come from `seed`, not the host.")
        w("  object rng  \"st.rng\"  { clock = hse * 8000000 / hse-hz, seed = seed }")
    w("  object rtc  \"st.rtc\"  { clock = rtcclk, epoch = \"2024-01-01T00:00:00\" }")
    w("")
    if l4p:
        w("  # ADC1 alone, and its common registers at +0x300 (`ADC1_BASE`,")
        w("  # `ADC1_COMMON_BASE`): the L4+ has one ADC. Every wait is over at the")
        w("  # write that starts it, and a channel converts a fixed level: VREFINT")
        w("  # on channel 0 at the 3.0 V supply `devinfo`'s VREFINT_CAL was taken")
        w("  # at, every other channel mid-scale. A board sets `adc1-mv` for the")
        w("  # levels on its pins.")
        w("  object adc \"st.adc\" { adcs = 1 }")
    else:
        w("  # ADC1-3 and their common registers, one kilobyte at `ADC1_BASE`")
        w("  # (ADC2 +0x100, ADC3 +0x200, `ADC123_COMMON_BASE` +0x300). Every wait is")
        w("  # over at the write that starts it, and a channel converts a fixed level:")
        w("  # VREFINT on ADC1's channel 0 at the 3.0 V supply `devinfo`'s VREFINT_CAL")
        w("  # was taken at, every other channel mid-scale. A board sets `adc1-mv` and")
        w("  # its siblings for the levels on its pins.")
        w("  object adc \"st.adc\" { }")
    if not l47:
        w("  # The clock recovery system that trims the HSI48 (`CRS_BASE`,")
        w(f"  # 0x40006000; {'RM0432 Table 1' if l4p else 'RM0351 Table 2'}). No sync source is connected: a")
        w("  # software sync is answered as an ideal oscillator would answer it,")
        w("  # and `TRIM` and `CFGR` are storage.")
        w("  object crs \"st.crs\" { }")
    w("")
    w("  # I2C1–3 (the v2 block, TIMINGR) and SPI1–3 (the 4-to-16-bit block,")
    w("  # `SPI_CR2_DS`): placed with nothing on their buses, so a driver")
    w("  # initialises them and a transfer finds an empty bus, as on a bare board.")
    for n in (1, 2, 3):
        w(f"  object i2c{n} \"st.i2c-v2\" {{ clock = pclk1, link = \"wired\" }}")
    if l49:
        w("  # I2C4, the L49x's fourth: the same block, on APB1 (`I2C4_BASE`,")
        w("  # 0x40008400; RM0351 Table 2).")
        w("  object i2c4 \"st.i2c-v2\" { clock = pclk1, link = \"wired\" }")
    if l4p:
        w("  # I2C4: the same block, on APB1 (`I2C4_BASE`, 0x40008400; RM0432 Table 1).")
        w("  object i2c4 \"st.i2c-v2\" { clock = pclk1, link = \"wired\" }")
    w("  object spi1 \"stm32.spi\" { clock = pclk2, variant = \"f7\", link = \"wired\" }")
    w("  object spi2 \"stm32.spi\" { clock = pclk1, variant = \"f7\", link = \"wired\" }")
    w("  object spi3 \"stm32.spi\" { clock = pclk1, variant = \"f7\", link = \"wired\" }")
    w("")
    if l4p:
        w("  # The 1 KiB OTP area of the information block (RM0432 Table 6, bank 1:")
    else:
        w("  # The 1 KiB OTP area of the information block (RM0351 Table 8:")
    w("  # 0x1FFF 7000 - 0x1FFF 73FF) is `eflash.otp`: blank (0xFF) as a part")
    w("  # leaves the factory, programmed a double word at a time through")
    w("  # `FLASH_CR.PG` as the main memory is, each double word once, and erased")
    w("  # by nothing (RM0351 §3.3.7).")
    w("")
    manual = "RM0432 Table 6" if l4p else "RM0351 Table 8"
    w(f"  # The system memory, bank 1 ({manual}: \"0x1FFF 0000 - 0x1FFF 6FFF")
    w("  # 28 K\"), where ST's ROM boot loader lives on the part. rsemu does not")
    w("  # ship ST's code, so it reads a fixed fill — 0xFF, as an erased block")
    w("  # does, so a jump into it faults rather than runs — which is what a")
    w("  # boot loader that hashes the area needs: the same bytes every run.")
    w("  # Bind a dump of your own part to the optional slot (`--media")
    w("  # sysmem=dump.bin`, 28 KiB at most) and it reads that instead. Writes")
    w("  # are dropped. Bank 2's copy at 0x1FFF8000 is not mapped.")
    w("  object sysmem \"rom\" { size = 28K, fill = 0xff, image = \"sysmem?\" }")
    w("")
    dspace = "dmabus" if fw else "mem"
    if l4p:
        w("  # SDMMC1: the block with its own DMA (IDMA), at 0x50062400 on AHB2")
        w("  # (RM0432 §54). It masters the bus through the firewall's DMA window.")
        w("  # `clock` is its 48 MHz kernel clock (RCC_CCIPR2.SDMMCSEL = 0, RM0432): a polled")
        w("  # card-to-host transfer crosses DAT at `SDMMC_CK`, that clock /")
        w("  # (2 x CLKDIV).")
        w(f"  object sdmmc1 \"stm32.sdmmc\" {{ clock = hse * 48000000 / hse-hz, slot = sd-slot, space = {dspace} }}")
    else:
        w("  # SDMMC1: the older SDIO block under its L4 name. `clock` is its 48 MHz")
        w("  # kernel clock (RM0351 §45.3): a polled card-to-host transfer crosses")
        w("  # DAT at `SDMMC_CK`, that clock / (CLKDIV + 2).")
        w("  object sdmmc1 \"stm32.sdio\" { clock = hse * 48000000 / hse-hz, slot = sd-slot }")
    w("")
    if l4p:
        w("  # DMA1/DMA2, seven channels each, with no `CSELR`: their requests come")
        w("  # through DMAMUX1, whose channels 0–6 drive DMA1's 1–7 and 7–13 drive")
        w("  # DMA2's (RM0432 §12.3.2). `requests` is `DMAREQ_ID`'s 128.")
        w(f"  object dma1   \"st.dma\"    {{ clock = hclk, space = {dspace}, variant = \"channel\" }}")
        w(f"  object dma2   \"st.dma\"    {{ clock = hclk, space = {dspace}, variant = \"channel\" }}")
        w("  object dmamux \"st.dmamux\" { channels = 14 }")
    else:
        w("  # DMA1/DMA2, seven channels each, with `CSELR` at +0xA8")
        w("  # (`DMA1_CSELR_BASE`), which picks one request per channel.")
        w(f"  object dma1 \"st.dma\" {{ clock = hclk, space = {dspace}, variant = \"channel\" }}")
        w(f"  object dma2 \"st.dma\" {{ clock = hclk, space = {dspace}, variant = \"channel\" }}")
    w("")
    if l4p:
        w("  # The FMC. Its registers are at `FMC_R_BASE`, 0xA0000000 (RM0432 Table 1:")
        w("  # \"0xA000 0000 - 0xA000 03FF 1 KB FSMC registers\"), and bank 1's memory")
        w("  # at `FMC_BASE`, 0x60000000 (Figure 47: \"4 x 64 Mbyte\"), one 64 MiB")
    else:
        w("  # The FMC. Its registers are at `FMC_R_BASE`, 0xA0000000 (RM0351 Figure")
        w("  # 3: \"FMC registers\" at \"0xA000 0000\"), and bank 1's memory at")
        w("  # `FMC_BASE`, 0x60000000 (Figure 37: \"Bank 1 4 x 64 Mbyte\"), one 64 MiB")
    w("  # sub-bank per chip select NE1-NE4. `fmcbus` is the external bus: what a")
    w("  # board solders to the FMC's pins is mapped into it, NE1's device at 0,")
    w("  # NE2's at 0x04000000, NE3's at 0x08000000 and NE4's at 0x0C000000, by")
    w("  # HADDR (a byte address: on a 16-bit device pin FMC_A[n] is bit n + 1).")
    w("  # Nothing is mapped here, so an enabled sub-bank reads zero and drops")
    if l4p:
        w("  # writes; the manual cannot say what floating pins read. The LQFP100")
        w("  # bonds out bank 1's NE1 alone (DS12024 Table 2: \"For the LQFP100")
        w("  # package, only FMC bank1 and NAND bank are available. Bank1 can only")
        w("  # support a multiplexed NOR/PSRAM memory using the NE1 chip select\"),")
        w("  # and this is where an embedder attaches one (src/dev/stm32/fmc.rs has")
        w("  # the example).")
    elif l49:
        w("  # writes; the manual cannot say what floating pins read. The LQFP64 bonds")
        w("  # out none of these pins (DS11585 §1: the FSMC is \"for devices with")
        w("  # packages of 100 pins and more\") -- the controller is on the die all")
        w("  # the same, and this is where an embedder attaches a parallel LCD or a")
        w("  # memory (src/dev/stm32/fmc.rs has the example).")
    else:
        w("  # writes; the manual cannot say what floating pins read. The LQFP64 bonds")
        w("  # out none of these pins (DS10198 Table 2: \"External memory controller")
        w("  # for static memories\" is \"No\" for the L476Rx) -- the controller is on")
        w("  # the die all the same, and this is where an embedder attaches a")
        w("  # parallel LCD or a memory (src/dev/stm32/fmc.rs has the example).")
    w("  space fmcbus { width = 28, unassigned = read-as-zeros }")
    w("  object fmc \"st.fmc\" { bus = \"fmcbus\" }")
    w("")
    w("  # ---------------------------------------------------------------------")
    w("  # The map")
    w("  # ---------------------------------------------------------------------")
    w("  map mem 0x00000000  size flash = syscfg.boot")
    w("  map mem flash-base  size flash = eflash.array")
    w(f"  map mem sram1-base  size {p['sram1']}   = sram1")
    w(f"  map mem sram2-base  size {p['sram2']}   = sram2")
    if l49:
        w(f"  map mem sram1-base + {p['sram1']} size {p['sram2']} = sram2   # RM0351 §2.4: SRAM2's alias")
    if l4p:
        w(f"  map mem sram1-base + {p['sram1']} size {p['sram2']} = sram2   # RM0432 §2.4: SRAM2's alias")
        w(f"  map mem sram3-base  size {p['sram3']}  = sram3")
    w(f"  map mem 0x1fff7000  size 1K    = eflash.otp # {'RM0432 Table 6' if l4p else 'RM0351 Table 8'}: the OTP area")
    w("  map mem 0x1fff7500  size 0xe4  = devinfo   # PACKAGE_BASE")
    w(f"  map mem 0x1fff0000  size 28K   = sysmem    # {manual}: the system memory")
    # The option bytes, each word followed by its complement, mirroring what
    # the last OPTSTRT stored (src/dev/stm32/flash.rs, "The option-byte
    # areas"). RM0432 Rev 9 contradicts itself on the L4+: §3.4.1 Table 14
    # and Tables 7-12 move them to 0x1FF00000/0x1FF01000, while the memory
    # map (Figures 2 and 3) keeps the L4's 0x1FFF7800/0x1FFFF800. Silicon
    # answers at both: the stock Coldcard Mk4 bootloader hashes 0x28 bytes
    # at each of the Figure 2 addresses on every boot (issue #158), so both
    # pairs are read-only views of one array.
    if l4p:
        w("  map mem 0x1ff00000  size 0x28  = eflash.options    # RM0432 Table 14: option bytes, bank 1")
        w("  map mem 0x1ff01000  size 0x28  = eflash.options2   # and bank 2")
        w("  map mem 0x1fff7800  size 0x28  = eflash.options    # RM0432 Figure 2: the same, at the L4's address")
        w("  map mem 0x1ffff800  size 0x28  = eflash.options2   # Figure 3: and bank 2's")
    else:
        w("  map mem 0x1fff7800  size 0x28  = eflash.options    # RM0351 Table 13: option bytes, bank 1")
        w("  map mem 0x1ffff800  size 0x28  = eflash.options2   # and bank 2")
    w("")
    apb1 = [
        (0x0000, "0x64", "tim2"),
        (0x0400, "0x64", "tim3"),
        (0x0800, "0x64", "tim4"),
        (0x0C00, "0x64", "tim5"),
        (0x1000, "0x64", "tim6"),
        (0x1400, "0x64", "tim7"),
        (0x2800, "0xd0", "rtc"),
        (0x2C00, "0x0c", "wwdg"),
        (0x3000, "0x14", "iwdg"),
        (0x3800, "0x400", "spi2"),
        (0x3C00, "0x400", "spi3"),
        (0x4400, "0x2c", "usart2"),
        (0x4800, "0x2c", "usart3"),
        (0x4C00, "0x2c", "uart4"),
        (0x5000, "0x2c", "uart5"),
        (0x5400, "0x2c", "i2c1"),
        (0x5800, "0x2c", "i2c2"),
        (0x5C00, "0x2c", "i2c3"),
        # Through CR5 at +0x80 on an L4+ (RM0432 §5.4.26).
        (0x7000, "0x84" if l4p else "0x60", "pwr"),
        (0x8000, "0x2c", "lpuart1"),
    ]
    if l4p:
        # PRESC at +0x2C (`USART_TypeDef` in stm32l4s5xx.h).
        apb1 = [(o, "0x30" if d.startswith(("usart", "uart", "lpuart")) else sz, d) for o, sz, d in apb1]
    if not l47:
        apb1.append((0x6000, "0x10", "crs"))
        apb1.append((0x8400, "0x2c", "i2c4"))
        apb1.sort()
    apb2 = [
        (0x0000, "0x2c", "syscfg"),
        (0x0400, "0x38", "exti"),
        *([] if l4p else [(0x2800, "0x400", "sdmmc1")]),
        (0x2C00, "0x64", "tim1"),
        (0x3000, "0x400", "spi1"),
        (0x3400, "0x64", "tim8"),
        (0x3800, "0x2c", "usart1"),
        (0x4000, "0x64", "tim15"),
        (0x4400, "0x64", "tim16"),
        (0x4800, "0x64", "tim17"),
    ]
    if l4p:
        apb2 = [(o, "0x30" if d == "usart1" else sz, d) for o, sz, d in apb2]
    ahb1 = [
        # Through CSELR at +0xA8; an L4+ has none.
        (0x0000, "0xa8" if l4p else "0xac", "dma1"),
        (0x0400, "0xa8" if l4p else "0xac", "dma2"),
        # Through the request generators' clear register, RGCFR at +0x144.
        *([(0x0800, "0x148", "dmamux")] if l4p else []),
        # Through CSR on an L47x; through CRRCR and CCIPR2 (RM0351 §6.4.31,
        # §6.4.32: "present on L496/L4A6 devices only") on an L49x; through
        # DLYCFGR (RM0432 §6.4.33) on an L4+.
        (0x1000, "0xa8" if l4p else "0xa0" if l49 else "0x98", "rcc"),
        (0x2000, "0x54", "eflash"),
        (0x3000, "0x18", "crc"),
    ]
    for base, rows in (("apb1-base", apb1), ("apb2-base", apb2), ("ahb1-base", ahb1)):
        for off, size, dev in rows:
            w(f"  map mem {base} + 0x{off:04x} size {size:<5} = {dev}")
    for i, c in enumerate(ALL_PORTS):
        if c in p["ports"]:
            w(f"  map mem ahb2-base + 0x{0x400 * i:04x} size 0x30  = gpio{c}")
    w("  map mem ahb2-base + 0x08040000 size 0x400 = adc  # ADC1_BASE, 0x50040000")
    w("  map mem ahb2-base + 0x08060800 size 0x0c = rng   # RNG_BASE, 0x50060800")
    if l4p:
        w("  map mem ahb2-base + 0x08060000 size 0x400 = aes      # AES_BASE, 0x50060000")
        w("  map mem ahb2-base + 0x08060400 size 0x330 = hash     # HASH_BASE, 0x50060400")
        w("  map mem ahb2-base + 0x08062400 size 0x400 = sdmmc1   # SDMMC1_BASE, 0x50062400")
    w("  map mem dbgmcu-base        size 0x14  = dbgmcu")
    w("  map mem 0xA0000000         size 0x120 = fmc         # FMC_R_BASE")
    w("  map mem 0x60000000         size 256M  = fmc.bank1   # FMC_BASE: NE1-NE4")
    w("")
    w("  # ---------------------------------------------------------------------")
    w(f"  # Interrupts: `IRQn_Type` in {p['header_file']}, interrupt n -> cpu.irq{{n}}")
    w("  # ---------------------------------------------------------------------")
    irqs = [
        ("wwdg.ewi", 0, "WWDG"),
        ("exti.irq19", 2, "TAMP_STAMP"),
        ("exti.irq20", 3, "RTC_WKUP"),
        ("eflash.irq", 4, "FLASH"),
        ("rcc.irq", 5, "RCC"),
    ]
    for n in range(5):
        irqs.append((f"exti.irq{n}", 6 + n, f"EXTI{n}"))
    for n in range(7):
        irqs.append((f"dma1.irq{n + 1}", 11 + n, f"DMA1_Channel{n + 1}"))
    irqs += [
        ("adc.adc1-irq", 18, "ADC1" if l4p else "ADC1_2"),
        *([] if l4p else [("adc.adc2-irq", 18, "ADC1_2")]),
    ]
    for n in range(5, 10):
        irqs.append((f"exti.irq{n}", 23, "EXTI9_5"))
    irqs += [
        ("tim1.irq", 24, "TIM1_BRK_TIM15"),
        ("tim1.irq-up", 25, "TIM1_UP_TIM16"),
        ("tim1.irq-trg", 26, "TIM1_TRG_COM_TIM17"),
        ("tim1.irq-cc", 27, "TIM1_CC"),
    ]
    for t, v in (("tim15", 24), ("tim16", 25), ("tim17", 26)):
        for pin in ("irq", "irq-up", "irq-trg", "irq-cc"):
            irqs.append((f"{t}.{pin}", v, f"shared with TIM1 ({t.upper()})"))
    irqs += [
        ("tim2.irq", 28, "TIM2"),
        ("tim3.irq", 29, "TIM3"),
        ("tim4.irq", 30, "TIM4"),
        ("i2c1.ev", 31, "I2C1_EV"),
        ("i2c1.er", 32, "I2C1_ER"),
        ("i2c2.ev", 33, "I2C2_EV"),
        ("i2c2.er", 34, "I2C2_ER"),
        ("spi1.irq", 35, "SPI1"),
        ("spi2.irq", 36, "SPI2"),
        ("usart1.irq", 37, "USART1"),
        ("usart2.irq", 38, "USART2"),
        ("usart3.irq", 39, "USART3"),
    ]
    for n in range(10, 16):
        irqs.append((f"exti.irq{n}", 40, "EXTI15_10"))
    irqs += [
        ("exti.irq18", 41, "RTC_Alarm"),
        ("tim8.irq", 43, "TIM8_BRK"),
        ("tim8.irq-up", 44, "TIM8_UP"),
        ("tim8.irq-trg", 45, "TIM8_TRG_COM"),
        ("tim8.irq-cc", 46, "TIM8_CC"),
        *([] if l4p else [("adc.adc3-irq", 47, "ADC3")]),
        ("fmc.irq", 48, "FMC"),
        ("sdmmc1.irq", 49, "SDMMC1"),
        ("tim5.irq", 50, "TIM5"),
        ("spi3.irq", 51, "SPI3"),
        ("uart4.irq", 52, "UART4"),
        ("uart5.irq", 53, "UART5"),
        ("tim6.irq", 54, "TIM6_DAC"),
        ("tim7.irq", 55, "TIM7"),
    ]
    for n in range(5):
        irqs.append((f"dma2.irq{n + 1}", 56 + n, f"DMA2_Channel{n + 1}"))
    irqs += [
        ("dma2.irq6", 68, "DMA2_Channel6"),
        ("dma2.irq7", 69, "DMA2_Channel7"),
        ("lpuart1.irq", 70, "LPUART1"),
        ("i2c3.ev", 72, "I2C3_EV"),
        ("i2c3.er", 73, "I2C3_ER"),
        ("rng.irq", 80, "RNG"),
    ]
    if l4p:
        # The two I2C4 vectors are the other way round from the L49x's:
        # `I2C4_ER_IRQn = 83`, `I2C4_EV_IRQn = 84` in stm32l4s5xx.h, as RM0432
        # Table 76 has them.
        irqs += [
            ("aes.irq", 79, "AES"),
            ("hash.irq", 82, "HASH_CRS"),
            ("crs.irq", 82, "HASH_CRS"),
            ("i2c4.er", 83, "I2C4_ER"),
            ("i2c4.ev", 84, "I2C4_EV"),
            ("dmamux.irq", 94, "DMAMUX1_OVR"),
        ]
    if l49:
        irqs += [
            ("crs.irq", 82, "CRS"),
            ("i2c4.ev", 83, "I2C4_EV"),
            ("i2c4.er", 84, "I2C4_ER"),
        ]
    width = max(len(s) for s, _, _ in irqs)
    for src, n, label in irqs:
        w(f"  wire {src.ljust(width)} -> cpu.irq{n:<3} # {label}")
    w("")
    w("  # The RTC's three events are EXTI lines 18 (\"RTC alarms\"), 19 (\"RTC")
    w("  # tamper or timestamp or CSS_LSE\") and 20 (\"RTC wakeup timer\"), all")
    w(f"  # configurable lines ({'RM0432 Table 78' if l4p else 'RM0351 Table 62'}).")
    w("  wire rtc.alarm  -> exti.line18")
    w("  wire rtc.stamp  -> exti.line19")
    w("  wire rtc.wakeup -> exti.line20")
    w("")
    w("  # The GPIO mux: every pin into SYSCFG, EXTICR picks one port per line.")
    for c in p["ports"]:
        w(f"  for n in 0..16 {{ wire gpio{c}.p${{n}} -> syscfg.p{c}${{n}} }}")
    w("  for n in 0..16 { wire syscfg.exti${n} -> exti.line${n} }")
    w("")
    if l4p:
        w("  # DMA requests, through DMAMUX1: its channel n drives DMA1 channel")
        w("  # n + 1 and its channel 7 + n DMA2 channel n + 1 (RM0432 §12.3.2), and")
        w("  # a peripheral's request is DMAMUX input `req{DMAREQ_ID}` as Table 54")
        w("  # numbers them. The timers' requests are not wired.")
        w("  for n in 0..7 { wire dmamux.ch${n} -> dma1.req${n + 1} }")
        w("  for n in 0..7 { wire dmamux.ch${n + 7} -> dma2.req${n + 1} }")
        # RM0432 Rev 9 Table 54 is the L4R/L4S numbering and the one these
        # are. Table 55 (L4P5/L4Q5) inserts ADC2 at input 6, which moves the
        # SPI, I2C and U(S)ART inputs up by one (SPI1_RX is 11 there), so an
        # L4P5 board takes its own list rather than this one.
        mux = [
            ("spi1.dma-rx", 10), ("spi1.dma-tx", 11),
            ("spi2.dma-rx", 12), ("spi2.dma-tx", 13),
            ("spi3.dma-rx", 14), ("spi3.dma-tx", 15),
            ("i2c1.rx-drq", 16), ("i2c1.tx-drq", 17),
            ("i2c2.rx-drq", 18), ("i2c2.tx-drq", 19),
            ("i2c3.rx-drq", 20), ("i2c3.tx-drq", 21),
            ("i2c4.rx-drq", 22), ("i2c4.tx-drq", 23),
            ("usart1.dma-rx", 24), ("usart1.dma-tx", 25),
            ("usart2.dma-rx", 26), ("usart2.dma-tx", 27),
            ("usart3.dma-rx", 28), ("usart3.dma-tx", 29),
            ("uart4.dma-rx", 30), ("uart4.dma-tx", 31),
            ("uart5.dma-rx", 32), ("uart5.dma-tx", 33),
            ("lpuart1.dma-rx", 34), ("lpuart1.dma-tx", 35),
            ("aes.dma-in", 91), ("aes.dma-out", 92),
            ("hash.dma", 93),
        ]
        mwidth = max(len(a) for a, _ in mux)
        for a, n in mux:
            w(f"  wire {a.ljust(mwidth)} -> dmamux.req{n}")
    dma = [] if l4p else [
        ("spi1.dma-rx", "dma1.req2c1"),
        ("spi1.dma-tx", "dma1.req3c1"),
        ("spi2.dma-rx", "dma1.req4c1"),
        ("spi2.dma-tx", "dma1.req5c1"),
        ("usart3.dma-tx", "dma1.req2c2"),
        ("usart3.dma-rx", "dma1.req3c2"),
        ("usart1.dma-tx", "dma1.req4c2"),
        ("usart1.dma-rx", "dma1.req5c2"),
        ("usart2.dma-rx", "dma1.req6c2"),
        ("usart2.dma-tx", "dma1.req7c2"),
        ("i2c3.tx-drq", "dma1.req2c3"),
        ("i2c3.rx-drq", "dma1.req3c3"),
        ("i2c2.tx-drq", "dma1.req4c3"),
        ("i2c2.rx-drq", "dma1.req5c3"),
        ("i2c1.tx-drq", "dma1.req6c3"),
        ("i2c1.rx-drq", "dma1.req7c3"),
        ("spi3.dma-rx", "dma2.req1c3"),
        ("spi3.dma-tx", "dma2.req2c3"),
        ("spi1.dma-rx", "dma2.req3c4"),
        ("spi1.dma-tx", "dma2.req4c4"),
        ("uart5.dma-tx", "dma2.req1c2"),
        ("uart5.dma-rx", "dma2.req2c2"),
        ("uart4.dma-tx", "dma2.req3c2"),
        ("uart4.dma-rx", "dma2.req5c2"),
        ("usart1.dma-tx", "dma2.req6c2"),
        ("usart1.dma-rx", "dma2.req7c2"),
        ("lpuart1.dma-tx", "dma2.req6c4"),
        ("lpuart1.dma-rx", "dma2.req7c4"),
        ("i2c1.rx-drq", "dma2.req6c5"),
        ("i2c1.tx-drq", "dma2.req7c5"),
        ("sdmmc1.dma", "dma2.req4c7"),
        ("sdmmc1.dma", "dma2.req5c7"),
    ]
    if l49:
        # Table 47, CxS = 0000: "I2C4_RX(1)" on channel 1 and "I2C4_TX(1)" on
        # channel 2, "1. Only available on STM32L49x/L4Ax devices".
        dma += [
            ("i2c4.rx-drq", "dma2.req1c0"),
            ("i2c4.tx-drq", "dma2.req2c0"),
        ]
    dwidth = max((len(a) for a, _ in dma), default=0)
    if not l4p:
        w("  # DMA requests, as `CSELR` selects them (RM0351 Table 46 for DMA1,")
        w("  # Table 47 for DMA2): `req{channel}c{CxS}`. A request that the table")
        w("  # offers on two channels is wired to both, and only the channel whose")
        w("  # CxS names it hears it. The timers' requests are not wired.")
    for a, b in dma:
        w(f"  wire {a.ljust(dwidth)} -> {b}")
    w("")
    w("  # ---------------------------------------------------------------------")
    w("  # Clock enables and resets, RCC -> peripheral. Bit numbers are the")
    w("  # header's RCC_xxxENR_yyyEN_Pos and RCC_xxxRSTR_yyyRST_Pos. EXTI has no")
    w("  # enable bit, the flash interface's (AHB1ENR.FLASHEN, set out of reset)")
    w("  # gates nothing here, and the IWDG runs on the LSI.")
    w("  # ---------------------------------------------------------------------")
    gates = [
        ("ahb1", 0, "dma1", True),
        ("ahb1", 1, "dma2", True),
        *([("ahb1", 2, "dmamux", True)] if l4p else []),
        ("ahb1", 12, "crc", True),
    ]
    for i, c in enumerate(ALL_PORTS):
        if c in p["ports"]:
            gates.append(("ahb2", i, f"gpio{c}", True))
    if l4p:
        gates += [
            ("ahb2", 16, "aes", True),
            ("ahb2", 17, "hash", True),
        ]
    gates += [
        ("ahb2", 13, "adc", True),
        ("ahb2", 18, "rng", True),
        *([("ahb2", 22, "sdmmc1", True)] if l4p else []),
        # RCC_AHB3ENR.FMCEN and RCC_AHB3RSTR.FMCRST, both bit 0.
        ("ahb3", 0, "fmc", True),
        ("apb1", 0, "tim2", True),
        ("apb1", 1, "tim3", True),
        ("apb1", 2, "tim4", True),
        ("apb1", 3, "tim5", True),
        ("apb1", 4, "tim6", True),
        ("apb1", 5, "tim7", True),
        # WWDG has an enable bit and no reset bit.
        ("apb1", 11, "wwdg", False),
        ("apb1", 14, "spi2", True),
        ("apb1", 15, "spi3", True),
        ("apb1", 17, "usart2", True),
        ("apb1", 18, "usart3", True),
        ("apb1", 19, "uart4", True),
        ("apb1", 20, "uart5", True),
        ("apb1", 21, "i2c1", True),
        ("apb1", 22, "i2c2", True),
        ("apb1", 23, "i2c3", True),
        *([("apb1", 24, "crs", True)] if not l47 else []),
        ("apb1", 28, "pwr", True),
        ("apb1b", 0, "lpuart1", True),
        *([("apb1b", 1, "i2c4", True)] if not l47 else []),
        ("apb2", 0, "syscfg", True),
        *([] if l4p else [("apb2", 10, "sdmmc1", True)]),
        ("apb2", 11, "tim1", True),
        ("apb2", 12, "spi1", True),
        ("apb2", 13, "tim8", True),
        ("apb2", 14, "usart1", True),
        ("apb2", 16, "tim15", True),
        ("apb2", 17, "tim16", True),
        ("apb2", 18, "tim17", True),
    ]
    # `apb1b` is the second APB1 word (`APB1ENR2`), whose pins take a `b`:
    # `apb1enb0`, `apb1rstb0`.
    for bus, bit, dev, has_reset in gates:
        second = bus.endswith("b")
        stem = bus[:-1] if second else bus
        suffix = "b" if second else ""
        w(f"  wire rcc.{stem}en{suffix}{bit} -> {dev}.enable")
        if has_reset:
            w(f"  wire rcc.{stem}rst{suffix}{bit} -> {dev}.reset")
    w("")
    w("  # The RTC: BDCR.RTCEN and the backup-domain reset.")
    w("  wire rcc.rtcen -> rtc.rtcen")
    w("  wire rcc.bdrst -> rtc.bdrst")
    w("")
    w("  # Backup-domain write protection: PWR_CR1.DBP.")
    w("  wire pwr.dbp -> rcc.dbp")
    w("")
    w("  # Resets. Every source of a system reset goes to the RCC, which latches")
    w("  # its cause in RCC_CSR — with PINRSTF, as `st.rcc` documents — and resets")
    w("  # the machine, warm: every peripheral back to its reset state with the")
    w("  # core, RAM and the backup domain kept. SYSRESETREQ is the software")
    w("  # reset; OBL_LAUNCH reloads the option bytes, which is a reset too.")
    w("  wire cpu.sysresetreq -> rcc.sftrst")
    w("  wire iwdg.reset      -> rcc.iwdgrst")
    w("  wire wwdg.reset      -> rcc.wwdgrst")
    w("  wire eflash.reset    -> rcc.oblrst")
    w("  # DBG_IWDG_STOP and DBG_WWDG_STOP: a breakpoint does not reset the part.")
    w("  wire dbgmcu.iwdg -> iwdg.freeze")
    w("  wire dbgmcu.wwdg -> wwdg.freeze")
    out.extend(otg_fs(p))
    out.extend(tsc(p))
    if fw:
        out.extend(firewall(p))
    if l4p:
        out.extend(octospi())
    w("}")
    return "\n".join(out) + "\n"


def render(name, p):
    return header(name, p) + "\n" + body(name, p)


def main():
    args = sys.argv[1:]
    check = bool(args) and args[0] == "--check"
    if check:
        args = args[1:]
    if len(args) != 1:
        sys.exit(__doc__)
    stale = []
    for name, p in PARTS.items():
        path = f"{args[0]}/{name}.machine"
        text = render(name, p)
        if check:
            try:
                with open(path, encoding="utf-8") as f:
                    if f.read() != text:
                        stale.append(path)
            except FileNotFoundError:
                stale.append(path)
            continue
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
    if stale:
        for path in stale:
            print(f"{path} is not what scripts/gen-stm32l4-machines.py writes", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
