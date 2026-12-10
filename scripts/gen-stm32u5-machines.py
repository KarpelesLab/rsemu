#!/usr/bin/env python3
"""Generate machines/stm32u575.machine, machines/stm32u585.machine,
machines/stm32u585-tz.machine and machines/stm32u5g9-tz.machine.

Usage: scripts/gen-stm32u5-machines.py [--check] machines

With --check, write nothing and fail if a file differs from what would be
written (scripts/check.sh's `fast` stage runs that).

The parts share everything but the crypto blocks and the TrustZone option
bit, and a `.machine` file has no include the catalog can resolve, so all
three are written from here. The STM32U5G9 is the larger die: 4 MiB of
flash, SRAM5 and SRAM6, and the graphics blocks (LTDC, DSI, GFXMMU, GPU2D,
JPEG, DCACHE2) on top of everything the U585 has; `g9` below adds them.
"""
import sys

PARTS = {
    "stm32u575": dict(
        title="STMicroelectronics STM32U575ZIT6Q",
        board="ST's NUCLEO-U575ZI-Q",
        package="LQFP144",
        hash=False,
        tz=False,
        g9=False,
    ),
    "stm32u585": dict(
        title="STMicroelectronics STM32U585AII6Q",
        board="ST's B-U585I-IOT02A Discovery kit",
        package="UFBGA169",
        hash=True,
        tz=False,
        g9=False,
    ),
    "stm32u585-tz": dict(
        title="STMicroelectronics STM32U585AII6Q",
        board="ST's B-U585I-IOT02A Discovery kit",
        package="UFBGA169",
        hash=True,
        tz=True,
        g9=False,
    ),
    "stm32u5g9-tz": dict(
        title="STMicroelectronics STM32U5G9 (xJ: 4 MiB of flash)",
        board="the Trezor Safe 7",
        package="",
        hash=True,
        tz=True,
        g9=True,
    ),
}

# Securable peripherals and the GTZC instance whose TZSC gates them
# (RM0456 Table 4; `GTZC_CFGRx_*_Pos`). A name not here is TrustZone-aware
# (Table 5) or not securable, and is mapped straight at both aliases.
GTZC1_GATED = {
    "tim2", "tim3", "tim4", "tim5", "tim6", "tim7", "wwdg", "iwdg",
    "spi2", "usart2", "usart3", "uart4", "uart5", "i2c1", "i2c2", "i2c4",
    "tim1", "spi1", "tim8", "usart1", "tim15", "tim16", "tim17", "crc",
    "icache", "dcache1", "otgfs", "hash", "rng", "saes", "pka", "fmc", "dma2d",
    "sdmmc1", "crs", "ramcfg",
}
GTZC2_GATED = {"spi3", "lpuart1", "i2c3", "lptim1", "lptim3", "lptim4"}

# The U5G9's graphics blocks, behind GTZC1 too (RM0456 Table 4, the
# U5Fx/5Gx column; `GTZC_CFGR2_LTDCUSB_Pos`, `_DSI_Pos`,
# `GTZC_CFGR3_GPU2D_Pos`, `_GFXMMU_REG_Pos`, `_DCACHE2_REG_Pos`,
# `_JPEG_Pos` in stm32u5g9xx.h). The GFXMMU's virtual buffers are a gate of
# their own, `gfxmmu-vb` (`GTZC_CFGR3_GFXMMU_Pos`).
GTZC1_GATED_G9 = {"ltdc", "dsi", "gfxmmu", "gpu2d", "jpeg", "dcache2"}

# The gate a GTZC names differently from the object behind it: GTZC's
# `otg` port (`GTZC_CFGR3_OTG_Pos`) is the `otgfs` object.
GATE_NAME = {"otgfs": "otg"}

PORTS = "abcdefghi"


def ports(p):
    """The GPIO ports part `p` bonds: A-I, and J on the U5Fx/5Gx's larger
    packages (`GPIOJ_BASE_NS`, `RCC_AHB2ENR1_GPIOJEN_Pos` 9 in
    stm32u5g9xx.h), which the Safe 7's firmware drives."""
    return PORTS + ("j" if p["g9"] else "")


def gated1(p):
    """GTZC1's securable peripherals on part `p`."""
    return GTZC1_GATED | (GTZC1_GATED_G9 if p["g9"] else set())


def header(name, p):
    if p["g9"]:
        return header_g9(name, p)
    if p["tz"]:
        return header_tz(name, p)
    other = "stm32u585" if name == "stm32u575" else "stm32u575"
    crypto = (
        "It is the U575 plus the HASH processor (SHA-1/SHA-224/SHA-256/MD5,\n"
        "# HMAC) at AHB2 + 0xa0400, the secure AES coprocessor (SAES) at AHB2 +\n"
        "# 0xa0c00, its boot hardware key in TAMP's backup registers, and the\n"
        "# public key accelerator (PKA) at AHB2 + 0xa2000. The AES and OTFDEC\n"
        "# units the U585 also has are not modelled; their addresses are unmapped."
        if p["hash"]
        else "The U585 is the same die with the crypto blocks bonded out: see\n"
        f"# machines/{other}.machine, which adds the HASH unit, SAES and PKA."
    )
    return f"""# {name} — an {p['title']}.
#
#   rsemu run {name} --media firmware=app.bin
#
# A Cortex-M33 with FPv5-SP-D16 and the DSP extension, 2 MiB of flash in two
# 1 MiB banks, 768 KiB of SRAM in four blocks plus 2 KiB of backup SRAM, in
# the {p['package']} package used on {p['board']}.
# {crypto}
#
# Generated, with its sibling, by scripts/gen-stm32u5-machines.py: the two
# parts differ only in their crypto blocks, so both files come from one
# description and cannot drift. Edit the script, not this file.
#
# Sources: ST **RM0456** (STM32U5 reference manual) for the memory map, the
# reset and clock controller, the flash interface, EXTI and every peripheral
# placed below. ST's CMSIS device header `stm32u585xx.h` (Apache-2.0,
# cmsis-device-u5 v1.4.3) for every base address and for the vector table
# (`IRQn_Type`), which is where each `cpu.irqN` number below comes from. The
# Armv8-M Architecture Reference Manual, Arm DDI 0553, and the Cortex-M33
# TRM for the core. No emulator source of any licence was consulted
# (ROADMAP.md §1). docs/platforms/stm32u5.md has the full account.
#
# ---------------------------------------------------------------------------
# What is different from machines/stm32f407.machine
# ---------------------------------------------------------------------------
#
# * **TrustZone is off.** The silicon has it; the TZEN option bit is clear
#   out of the factory, and that is the part modelled: everything is
#   non-secure, firmware uses the non-secure aliases (flash at 0x08000000,
#   SRAM at 0x20000000, peripherals at 0x40000000), and the core is a v8-M
#   Mainline core without the Security Extension. The secure aliases at
#   0x0c000000, 0x30000000 and 0x50000000 are unmapped.
# * **Nothing is mapped at zero.** An F4 aliases its boot memory at
#   0x00000000; a U5 starts the core with VTOR already pointing at the boot
#   address (NSBOOTADD0, 0x08000000 out of the factory), so `cpu.vtor` is the
#   boot alias here and the code region below 0x08000000 is empty.
# * **The clock tree is live.** `st.rcc` drives the scheduler: the board comes
#   out of reset on MSIS at 4 MHz, as the part does, and runs at whatever
#   the firmware programs PLL1 to — 160 MHz for every Cube example. The
#   `clock` objects below are the nodes of that tree.
# * **The peripheral clocks are gated.** Every peripheral whose enable bit
#   resets to zero has its `enable` and `reset` pins wired from RCC, so a
#   driver that forgets `__HAL_RCC_xxx_CLK_ENABLE()` talks to a dead block,
#   exactly as on the silicon.
# * **EXTI owns the GPIO mux.** On a U5 the EXTICR registers are in EXTI, not
#   in SYSCFG, so every pin of every port is wired straight into `exti`, and
#   each of EXTI0..EXTI15 has its own vector (11..26). What is left of
#   SYSCFG (`st.syscfg`, `variant = "u5"`, RM0456 §15) is latches, the
#   CPU lock bits and the I/O compensation cells, at APB3 + 0x400.
"""


def header_tz(name, p):
    return f"""# {name} — an {p['title']} with TrustZone enabled.
#
#   rsemu run {name} --media firmware=secure.bin
#
# machines/stm32u585.machine with the TZEN option bit set: the part as a
# product that runs a Secure boot image leaves it. The Cortex-M33 has the
# whole Security Extension and resets Secure, through the vector table at
# SECBOOTADD0 (0x0C000000, the flash's Secure alias, out of the factory; the
# `boot` parameter moves it). Flash, SRAM and peripherals answer at both of
# their aliases, and the global TrustZone controller decides who reaches
# what.
#
# Generated, with its siblings, by scripts/gen-stm32u5-machines.py. Edit the
# script, not this file.
#
# Sources: ST **RM0456** Rev 7 — §2.2 (TrustZone, Tables 3–5), §2.3 (the
# memory map), §3.5 (the IDAU/SAU split), §5 (GTZC) — and ST's CMSIS
# `stm32u585xx.h` (Apache-2.0) for the `*_BASE_NS`/`*_BASE_S` addresses and
# `IRQn_Type`; Arm DDI 0553 for the Security Extension. No emulator, HAL or
# TF-M source was consulted (ROADMAP.md §1). docs/platforms/stm32u5.md has
# the full account.
#
# ---------------------------------------------------------------------------
# What is different from machines/stm32u585.machine
# ---------------------------------------------------------------------------
#
# * **The core** is `security = "trustzone"` with eight SAU regions and the
#   STM32U5 IDAU (`idau = "stm32u5"`): 0x0C000000-0x0FFFFFFF, 0x30000000-
#   0x3FFFFFFF and 0x50000000-0x5FFFFFFF are Non-secure-callable, everything
#   else Non-secure, and the SAU — fully Secure out of reset — decides the
#   rest (RM0456 Tables 3 and 8). Every access carries the security state
#   and privilege it was made with.
# * **The Secure aliases are mapped**: flash at 0x0C000000, SRAM at
#   0x30000000 and 0x38000000, peripherals at 0x50000000. Which alias an
#   access uses only matters to the core's attribution; the bus behind it is
#   one bus.
# * **GTZC1 and GTZC2** (`st.gtzc`) are at 0x40032400 and 0x46023000. Every
#   securable peripheral modelled here, and SRAM1–4, is mapped through a
#   gate of theirs rather than directly: a Non-secure access to a peripheral
#   made Secure in `GTZC_TZSC_SECCFGRx`, or to a Secure SRAM block, reads
#   zero, is ignored and raises its TZIC flag (and GTZC_IRQn, 8, when
#   enabled); an unprivileged one to a privileged resource is refused
#   silently; a fetch that breaks the rules is a bus error. Out of reset
#   every SRAM block is Secure and privileged (§5.4.6), so the Secure image
#   has to open what its Non-secure world uses.
# * **The flash interface** has its Secure half (`tzen = true` on `st.flash`,
#   RM0456 §7.5): SECKEYR, SECSR and SECCR beside the Non-secure set, each
#   with its own keys, lock, flags and interrupt (FLASH_S_IRQn, 7), and the
#   SECWMx watermarks — every page Secure from the factory — deciding which
#   pages each set may program and erase.
# * **TAMP** has its TrustZone half (`tzen = true` on `st.tamp`, RM0456
#   §64.4.5): TAMPSEC, CNT1SEC and the backup registers' Secure zones.
# * **The RTC** has its TrustZone half (`tzen = true` on `st.rtc`, RM0456
#   §63.3.4): SECCFGR's SEC and per-function bits, and RTC_S_IRQn (3) for
#   the Secure functions' flags.
# * **SYSCFG** has its TrustZone half (`tzen = true` on `st.syscfg`, RM0456
#   §15.2.2): SYSCFG_SECCFGR takes Secure writes only, and its SYSCFGSEC,
#   CLASSBSEC and FPUSEC bits make the registers they name Secure-only.
# * **Not modelled**: the other TrustZone-aware peripherals' own Secure
#   registers (GPIO, RCC, PWR, EXTI) — they answer both worlds as on the
#   TZEN = 0 part — and the watermark controllers' hold on the external
#   memories and the backup SRAM.
"""


def header_g9(name, p):
    return f"""# {name} — an {p['title']} with TrustZone enabled.
#
#   rsemu run {name} --media firmware=secure.bin
#
# The larger STM32U5: machines/stm32u585-tz.machine — the Cortex-M33 with
# the whole Security Extension, booting Secure at SECBOOTADD0 (0x0C000000),
# every memory and peripheral at both aliases, GTZC1 and GTZC2 deciding who
# reaches what — on the STM32U5Fx/5Gx die, which is what {p['board']}'s
# published images name: their stacks sit in SRAM3 and SRAM5, past the
# U585's end, and their bootloader names a Secure flash address only a
# 4 MiB part has.
#
# Generated, with its siblings, by scripts/gen-stm32u5-machines.py. Edit the
# script, not this file.
#
# Sources: ST **RM0456** Rev 7 — §2 (Table 4, the securable peripherals,
# and Table 6, the memory map), §5 (GTZC), §7 (the flash), §21 (GFXMMU),
# §43 (LTDC), §44 (DSI Host), §45 (GPU2D), §46 (JPEG) — and ST's CMSIS
# `stm32u5g9xx.h` (cmsis-device-u5 v1.4.3, Apache-2.0) for the
# `*_BASE_NS`/`*_BASE_S` addresses, `SRAMx_SIZE`, `IRQn_Type`, the RCC
# enable bits and the GTZC bit positions. No emulator, HAL or TF-M source
# was consulted (ROADMAP.md §1). docs/platforms/stm32u5.md has the full
# account.
#
# ---------------------------------------------------------------------------
# What is different from machines/stm32u585-tz.machine
# ---------------------------------------------------------------------------
#
# * **4 MiB of flash** in two 2 MiB banks of 256 8 KiB pages; the page
#   fields (`PNB`, the watermarks, the WRP areas) are eight bits wide.
# * **SRAM** (`SRAMx_BASE_NS`, `SRAMx_SIZE`): SRAM1 768 KiB at 0x20000000,
#   SRAM2 64 KiB at 0x200C0000, SRAM3 832 KiB at 0x200D0000, SRAM5 832 KiB
#   at 0x201A0000 and SRAM6 512 KiB at 0x20270000, contiguous; SRAM4 16 KiB
#   at 0x28000000. Each is behind its MPCBB: MPCBB1, 2, 3, 5 and 6 in GTZC1
#   (`variant = "u5g9-gtzc1"`), MPCBB4 in GTZC2.
# * **The graphics blocks**, each a securable peripheral behind GTZC1:
#   the LTDC (`st.ltdc`, 0x40016800) scanning out on `pixclk`; the DSI Host
#   (`st.dsi`, `variant = "u5"`, 0x40016C00) with the LTDC as its pixel
#   source and no panel — the board's display is a board fragment's, which
#   `replace`s `dsi` with its `panel` named; the GFXMMU (`st.gfxmmu`,
#   0x4002C000) and its four virtual buffers at 0x24000000; the GPU2D
#   (`st.gpu2d`, 0x4002F000), registers only — RM0456 documents none of its
#   commands; the DMA2D as on the U585 with the YCbCr input; the JPEG
#   codec (`st.jpeg`, 0x4002A000), the H7's block, on GPDMA1 requests
#   124/125; DCACHE2 (0x40031800), the GPU2D's data cache, as DCACHE1.
# * **DBGMCU_IDCODE.DEV_ID** is 0x476 (RM0456 §75.12.4) and FLASH_SIZE
#   reads 4096.
# * **USB** is OTG_HS on this die; the model is the U585's OTG_FS core at
#   the same address and vector, with the full-speed core's identity.
# * **GPIOJ** (0x42022400, RCC_AHB2ENR1.GPIOJEN bit 9), which the larger
#   packages bond, and EXTI's mux with it (`ports = 10`).
# * **SYSCFG** is `variant = "u5g9"`: the HSPI I/O compensation cell,
#   CFGR1's ENDCAP and SRAMCACHED, and the OTG_HS PHY registers
#   (RM0456 §15.3.12-13), which are storage.
"""


def body(name, p):
    tz = p["tz"]
    g9 = p["g9"]
    L = []
    w = L.append
    w(f'machine "{name}" {{')
    w('  param console = "console"     # USART1 — the ST-LINK virtual COM port')
    w(f"  param flash   = {'4M' if g9 else '2M'}")
    w("  param seed    = 1")
    w("  # SDMMC1's card slot. Empty unless a host opens it.")
    w("  param sd-slot = \"sd0\"")
    w("")
    w("  # The memory map, RM0456 §2.3 and the CMSIS header's *_BASE_NS.")
    w("  param flash-base   = 0x08000000")
    if g9:
        w("  # SRAM1 768K, SRAM2 64K, SRAM3 832K, SRAM5 832K, SRAM6 512K: contiguous.")
        w("  param sram1-base   = 0x20000000")
    else:
        w("  param sram1-base   = 0x20000000   # SRAM1 192K, SRAM2 64K, SRAM3 512K: contiguous")
    w("  param sram4-base   = 0x28000000")
    w("  param apb1-base    = 0x40000000")
    w("  param apb2-base    = 0x40010000")
    w("  param ahb1-base    = 0x40020000")
    w("  param ahb2-base    = 0x42020000")
    w("  param apb3-base    = 0x46000000")
    w("  param ahb3-base    = 0x46020000")
    w("  param dbgmcu-base  = 0xE0044000")
    if g9:
        w("  # GFXMMU_VIRTUAL_BUFFERS_BASE_NS: four 4 MiB virtual frame buffers.")
        w("  param gfxmmu-vb-base = 0x24000000")
        w("  # The display the LTDC drives, in pixels: the glass a host shows. A")
        w("  # board sets its own.")
        w("  param lcd-width  = 480")
        w("  param lcd-height = 800")
    if tz:
        w("  # SECBOOTADD0's factory value: the flash's Secure alias.")
        w("  param boot         = 0x0C000000")
    w("")
    w("  # The HSE crystal, in Hz: the Discovery kit fits 16 MHz. A board with")
    w("  # another one overrides this and nothing else — `st.rcc` takes the")
    w("  # crystal from the `osc` it is clocked from (rsemu#238).")
    w("  param hse-hz = 16000000")
    w("")
    w("  # The reference oscillator. Every internal source is an exact ratio of")
    w("  # it (docs/techniques/clock-control.md, \"It does not reparent\"),")
    w("  # written `hse * RATE / hse-hz` so that its rate does not move with")
    w("  # the crystal: MSIS's 4 MHz is hse * 4000000 / hse-hz.")
    w("  osc hse = hse-hz Hz")
    w("  osc lsi = 32000 Hz")
    w("  # The 32.768 kHz LSE crystal both boards fit, the RTC's own can.")
    w("  osc lse = 32768 Hz")
    w("  # One tick of a USART's domain is one character time: 115200 baud, 10")
    w("  # bits a character. The baud rate the firmware programs is not modelled.")
    w("  osc uartclk = 11520 Hz")
    w("")
    w("  # The clock tree RCC drives, at its reset values: SYSCLK on MSIS, every")
    w("  # prescaler at /1. RCC re-rates these as the firmware reprograms it.")
    w("  object sysclk  \"clock\" { clock = hse * 4000000 / hse-hz }")
    w("  object hclk    \"clock\" { clock = sysclk }")
    w("  object pclk1   \"clock\" { clock = hclk }")
    w("  object pclk2   \"clock\" { clock = hclk }")
    w("  object pclk3   \"clock\" { clock = hclk }")
    w("  object timclk1 \"clock\" { clock = pclk1 }")
    w("  object timclk2 \"clock\" { clock = pclk2 }")
    w("  # The LPTIM kernel clocks, what RCC_CCIPR3.LPTIM1SEL and LPTIM34SEL")
    w("  # pick (MSIK, LSI, HSI16, LSE; RM0456 §11.8). Out of reset both are")
    w("  # MSIK at 4 MHz, which is PCLK3's rate; RCC re-rates them.")
    w("  object lptim1clk  \"clock\" { clock = pclk3 }")
    w("  object lptim34clk \"clock\" { clock = pclk3 }")
    w("  # RTCCLK, what RCC_BDCR.RTCSEL picks: LSE, LSI (or LSI / 128) or")
    w("  # HSE / 32 (RM0456 §11.4.14). RCC re-rates it and holds `rtcen` low until")
    w("  # RTCEN is set and that source runs, which out of a backup-domain")
    w("  # reset is never.")
    w("  object rtcclk  \"clock\" { clock = lse }")
    if g9:
        w("  # The LTDC's pixel clock (RCC_CCIPR2.LTDCSEL: PLL3R or PLL2R) and the")
        w("  # DSI's lane byte clock (its own D-PHY PLL, WRPCR): fixed domains, not")
        w("  # derived from what firmware programs. 25 MHz and 62.5 MHz, a 500")
        w("  # Mbit/s lane.")
        w("  object pixclk  \"clock\" { clock = hse * 25000000 / hse-hz }")
        w("  object laneclk \"clock\" { clock = hse * 62500000 / hse-hz }")
    w("")
    w("  space mem { width = 32 }")
    w("")
    w("  object cpu \"cpu.arm.v7m\" {")
    w("    clock         = hclk")
    w("    space         = mem")
    w("    part          = \"cortex-m33f\"   # FPv5-SP-D16 and DSP, the U5's configuration")
    w("    priority-bits = 4               # __NVIC_PRIO_BITS")
    # RM0456 §6.2: the RCC feeds SysTick's external clock HCLK / 8 (or the
    # LSE or LSI, which `RCC_CCIPR1.SYSTICKSEL` picks and is not modelled);
    # §22.2: STCALIB is 0x3E8.
    w("    systick-ref-div = 8             # CLKSOURCE = 0: HCLK / 8")
    w("    syst-calib    = 0x3e8           # RM0456 §22.2")
    if tz:
        w("    security      = \"trustzone\"     # TZEN = 1")
        w("    idau          = \"stm32u5\"       # RM0456 Table 3")
        w("    sau-regions   = 8")
        w("    mpu-regions   = 8")
        w("    vtor          = boot            # SECBOOTADD0")
    else:
        w("    vtor          = flash-base      # NSBOOTADD0's factory value")
    w("  }")
    w("")
    w("  # The flash interface counts its program and erase times in ticks: a")
    w("  # fixed 16 MHz, whatever the crystal.")
    w("  object eflash \"st.flash\" {")
    w("    clock   = hse * 16000000 / hse-hz")
    w("    variant = \"u5\"")
    w("    size    = flash")
    w("    image   = \"firmware\"")
    if tz:
        w("    tzen    = true   # SECKEYR/SECSR/SECCR and the SECWM watermarks")
    w("  }")
    if g9:
        w("  object sram1 \"ram\" { size = 768K }")
        w("  object sram2 \"ram\" { size = 64K }")
        w("  object sram3 \"ram\" { size = 832K }")
        w("  object sram5 \"ram\" { size = 832K }")
        w("  object sram6 \"ram\" { size = 512K }")
    else:
        w("  object sram1 \"ram\" { size = 192K }")
        w("  object sram2 \"ram\" { size = 64K }")
        w("  object sram3 \"ram\" { size = 512K }")
    w("  object sram4 \"ram\" { size = 16K }")
    w("  object bkpsram \"ram\" { size = 2K }")
    w("")
    w("  # Clocked from the HSE, which is how it knows the crystal: no `hse`.")
    w("  object rcc \"st.rcc\" {")
    w("    clock   = hse")
    w("    variant = \"u5\"")
    w("    lsi     = 32000, lse = 32768")
    w("    sysclk  = \"sysclk\", hclk = \"hclk\"")
    w("    pclk1   = \"pclk1\", pclk2 = \"pclk2\", pclk3 = \"pclk3\"")
    w("    timclk1 = \"timclk1\", timclk2 = \"timclk2\"")
    w("    lptim1clk = \"lptim1clk\", lptim34clk = \"lptim34clk\"")
    w("    rtcclk  = \"rtcclk\"")
    w("    # The reset controller: a cause resets the whole chip, not the core alone.")
    w("    system-reset = true")
    w("  }")
    w("  object pwr \"st.pwr\" { clock = hse * 16000000 / hse-hz, variant = \"u5\" }")
    w("  object icache \"st.icache\" { clock = hclk, variant = \"icache\" }")
    w("  object dcache1 \"st.icache\" { clock = hclk, variant = \"dcache\" }")
    if g9:
        w("  # DCACHE2, the GPU2D's data cache (RM0456 §9): DCACHE1's register block.")
        w("  object dcache2 \"st.icache\" { clock = hclk, variant = \"dcache\" }")
    w("  # The factory signature in system memory: FLASH_SIZE (which the HAL's")
    w("  # page arithmetic reads), the 96-bit UID (drawn from `seed`) and the")
    w("  # package word, which reads zero: its encoding was not checked against")
    w("  # RM0456 and a guessed code would be worse than an obviously blank one.")
    w("  object devinfo \"st.devinfo\" {")
    w(f"    size = 0x2a4, flash-kb = {4096 if g9 else 2048}, seed = seed")
    w("    package-offset = 0x0, uid-offset = 0x200, flash-size-offset = 0x2a0")
    w("  }")
    if g9:
        w("  object exti \"st.exti\" { variant = \"u5\", ports = 10 }   # A-J")
    else:
        w("  object exti \"st.exti\" { variant = \"u5\" }")
    w("  # SYSCFG (RM0456 §15): no EXTICR on a U5, which EXTI has; the latches,")
    w("  # the CPU lock bits and the I/O compensation cells, ready once enabled.")
    w(f"  object syscfg \"st.syscfg\" {{ variant = \"{'u5g9' if g9 else 'u5'}\", tzen = {'true' if tz else 'false'} }}")
    if g9:
        w("  # DEV_ID 0x476: STM32U5Fx/5Gx (RM0456 §75.12.4).")
        w("  object dbgmcu \"st.dbgmcu\" { variant = \"u5\", dev-id = 0x476 }")
    else:
        w("  object dbgmcu \"st.dbgmcu\" { variant = \"u5\" }")
    w("")
    w(f"  # GPIO A–{ports(p)[-1].upper()}. Out of reset every pin is analog (MODER all ones) except the")
    w("  # debug pins: PA13/PA14 (SWD) and PA15, PB3, PB4 (JTAG) in alternate")
    w("  # function, with their pulls (RM0456 §13.4).")
    w("  object gpioa \"st.gpio\" { variant = \"u5\", moder-reset = 0xabffffff, ospeedr-reset = 0x0c000000, pupdr-reset = 0x64000000 }")
    w("  object gpiob \"st.gpio\" { variant = \"u5\", moder-reset = 0xfffffebf, ospeedr-reset = 0x000000c0, pupdr-reset = 0x00000100 }")
    for c in ports(p)[2:]:
        w(f"  object gpio{c} \"st.gpio\" {{ variant = \"u5\", moder-reset = 0xffffffff }}")
    w("")
    w("  # The U(S)ARTs. USART1 is the console: PA9/PA10, the ST-LINK VCP.")
    usarts = [
        ("usart1", "console", ""),
        ("usart2", '"usart2"', ""),
        ("usart3", '"usart3"', ""),
        ("uart4", '"uart4"', ""),
        ("uart5", '"uart5"', ""),
        ("lpuart1", '"lpuart1"', ", lpuart = true"),
    ]
    for n, port, extra in usarts:
        w(f"  object {n:<7} \"st.usart\" {{ clock = uartclk, variant = \"u5\", port = {port}{extra} }}")
    w("")
    w("  # Timers, all on the U5 register layout (CCR5/CCR6..OR1 at 0x48, DCR/DMAR")
    w("  # at 0x3dc). TIM2 and TIM5 are 32-bit.")
    tims = [
        ("tim1", "timclk2", "advanced", 4, None),
        ("tim2", "timclk1", "general", 4, 32),
        ("tim3", "timclk1", "general", 4, None),
        ("tim4", "timclk1", "general", 4, None),
        ("tim5", "timclk1", "general", 4, 32),
        ("tim6", "timclk1", "basic", None, None),
        ("tim7", "timclk1", "basic", None, None),
        ("tim8", "timclk2", "advanced", 4, None),
        ("tim15", "timclk2", "general", 2, None),
        ("tim16", "timclk2", "general", 1, None),
        ("tim17", "timclk2", "general", 1, None),
    ]
    for n, clk, var, ch, width in tims:
        s = f"  object {n:<5} \"st.tim\" {{ clock = {clk}, variant = \"{var}\", layout = \"u5\""
        if ch:
            s += f", channels = {ch}"
        if width:
            s += f", width = {width}"
        w(s + " }")
    w("")
    w("  # LPTIM1, LPTIM3 and LPTIM4 (RM0456 §56), on APB3, each counting its")
    w("  # kernel clock: LPTIM1 on its own, LPTIM3 and LPTIM4 sharing one.")
    w("  object lptim1 \"st.lptim\" { clock = lptim1clk }")
    w("  object lptim3 \"st.lptim\" { clock = lptim34clk }")
    w("  object lptim4 \"st.lptim\" { clock = lptim34clk }")
    w("  object iwdg \"st.iwdg\" { clock = lsi, variant = \"u5\" }")
    w("  # WWDG_CFR.WDGTB is three bits at 13:11 on a U5 (two at 8:7 on an F4).")
    w("  object wwdg \"st.wwdg\" { clock = pclk1, wdgtb-shift = 11, wdgtb-width = 3 }")
    w("  object crc  \"st.crc\"  { variant = \"u5\" }")
    w("  # RAMCFG (RM0456 §6): a register set per SRAM, whose erase clears the")
    w("  # `ram` each link names.")
    w("  object ramcfg \"st.ramcfg\" {")
    w("    sram1 = sram1, sram2 = sram2, sram3 = sram3, sram4 = sram4, bkpsram = bkpsram")
    if g9:
        w("    sram5 = sram5, sram6 = sram6")
    w("  }")
    w("  # The RNG runs on HSI48. Its numbers come from `seed`, not from the host:")
    w("  # docs/platforms/stm32f407.md has why.")
    w("  object rng  \"st.rng\"  { clock = hse * 48000000 / hse-hz, seed = seed, variant = \"u5\" }")
    w("  # The clock recovery system (RM0456, its CRS chapter): HSI48's trim")
    w("  # against the USB start of frame, the block firmware that clocks USB")
    w("  # from HSI48 configures. The U5's TRIM is 7 bits, resetting to 64.")
    w("  object crs  \"st.crs\"  { variant = \"u5\" }")
    w("")
    w("  # I2C1-I2C4 (RM0456 §65): the v2 block with the U5's AUTOCR and its")
    w("  # control-event DMA request. Each drives a named transactional bus,")
    w("  # `i2c1`..`i2c4`, which a board fragment puts its parts on: a touch")
    w("  # controller, a secure element. The kernel clock is PCLK, the RCC")
    w("  # default (CCIPR1/CCIPR3 `I2CxSEL = 00`).")
    for n, clk in (("i2c1", "pclk1"), ("i2c2", "pclk1"), ("i2c3", "pclk3"), ("i2c4", "pclk1")):
        w(f"  object {n} \"st.i2c-v2\" {{ clock = {clk}, variant = \"u5\", link = \"transactional\", bus = \"{n}\" }}")
    w("")
    w("  # SPI1-SPI3 (RM0456 §68): the H7's IP one revision on. Each masters a")
    w("  # named transactional bus, `spi1`..`spi3`, for a board fragment's")
    w("  # display or flash. SPI3 is the limited instance: an 8-byte FIFO,")
    w("  # 8- or 16-bit frames (Table 696). PCLK is the kernel clock, the RCC")
    w("  # default (CCIPR1/CCIPR2/CCIPR3 `SPIxSEL = 00`).")
    for n, clk, fifo in (("spi1", "pclk2", 16), ("spi2", "pclk1", 16), ("spi3", "pclk3", 8)):
        w(f"  object {n} \"stm32.spi-h7\" {{ clock = {clk}, variant = \"u5\", fifo = {fifo}, link = \"transactional\", bus = \"{n}\" }}")
    w("")
    w("  # USB OTG_FS (RM0456 §72): the DWC2 core in the U5's revision -- twelve")
    w("  # host channels, six endpoints, 1.25 KiB of FIFO, CID 0x3000 -- on the")
    w("  # named bus `usb`, its 48 MHz a fixed domain (HSI48).")
    w("  object otgfs \"usb.dwc2\" { clock = hse * 48000000 / hse-hz, bus = \"usb\", variant = \"u5\" }")
    w("  # TAMP (RM0456 §64): the backup registers and tamper detection the U5's")
    w("  # RTC no longer carries, in the backup domain. TAMP_IN1 is PC13")
    w("  # (§63.3.3); the other tamper pins are the board's to wire.")
    w(f"  object tamp \"st.tamp\" {{ tzen = {'true' if tz else 'false'} }}")
    w("  # The RTC (RM0456 §63): the U5's register layout, its binary and mixed")
    w("  # modes and its TrustZone, in the backup domain beside TAMP.")
    w(f"  object rtc  \"st.rtc\"  {{ clock = rtcclk, variant = \"u5\", tzen = {'true' if tz else 'false'} }}")
    if p["hash"]:
        w("  object hash \"st.hash\" { variant = \"u5\" }")
        w("  # SAES (RM0456 §50): its RHUK, and so its DHUK, from `seed`; its boot")
        w("  # hardware key from TAMP_BKP0R..BKP7R over the dedicated bus.")
        w("  object saes \"st.saes\" { seed = seed, tamp = tamp }")
        w("  # PKA (RM0456 §53): RSA/DH and prime-field ECC on its 5 KiB RAM.")
        w("  object pka \"st.pka\" { }")
    w("  # GPDMA1: sixteen channels, a beat per HCLK cycle, mastering the same")
    w("  # bus as the core.")
    w(f"  object gpdma1 \"st.gpdma\" {{ clock = hclk, space = mem, tzen = {'true' if tz else 'false'} }}")
    w("  # DMA2D, the Chrom-ART accelerator (RM0456, its DMA2D chapter): a bus")
    if g9:
        w("  # master on the same bus, a pixel access per HCLK cycle. The U585's")
        w("  # block plus the H7's YCbCr foreground for the JPEG codec's output")
        w("  # (`stm32u5g9xx.h` has `DMA2D_FGPFCCR_CSS`, `stm32u585xx.h` does not):")
        w("  # the \"h7\" variant.")
    else:
        w("  # master on the same bus, a pixel access per HCLK cycle.")
    if tz:
        w("  # Not TrustZone-aware: GTZC1's TZSC says whether its accesses are")
        w("  # Secure and privileged (SECCFGR3/PRIVCFGR3 bit 5), through the link")
        w("  # below.")
    variant = "h7" if g9 else "u5"
    w(f"  object dma2d \"st.dma2d\" {{ clock = hclk, space = mem, variant = \"{variant}\" }}")
    w("  # The FSMC (RM0456 §27): its registers at FMC_R_BASE and bank 1's four")
    w("  # sub-banks at 0x60000000, forwarded into `fmcbus`, the pins. Nothing is")
    w("  # soldered to them here; a board fragment maps a panel or an SRAM there.")
    w("  space fmcbus { width = 28, unassigned = read-as-zeros }")
    w("  object fmc \"st.fmc\" { variant = \"u5\", bus = \"fmcbus\" }")
    if g9:
        w("")
        w("  # The graphics blocks of the U5Fx/5Gx. The LTDC (RM0456 §43), scanning")
        w("  # out on `pixclk`.")
        if tz:
            w("  # It reads its frame buffers as debug accesses, which no GTZC gate")
            w("  # judges (src/dev/stm32/ltdc.rs).")
        w("  object ltdc \"st.ltdc\" {")
        w("    clock = pixclk, space = mem")
        w("    width = lcd-width, height = lcd-height")
        w("  }")
        w("  # The DSI Host (RM0456 §44): no regulator, the U5's D-PHY registers.")
        w("  # Its pixel source is the LTDC; its panel is a board's, so a board")
        w("  # fragment `replace`s this object with `panel = ...` added.")
        w("  object dsi \"st.dsi\" { clock = laneclk, variant = \"u5\", ltdc = ltdc }")
        w("  # The GFXMMU (RM0456 §21): its virtual buffers at gfxmmu-vb-base, mapped")
        w("  # line by line onto `mem` through its look-up table. A master: the")
        if tz:
            w("  # TZSC's GFXMMUSEC/PRIV say what its accesses carry.")
        else:
            w("  # accesses go out as it makes them.")
        w("  object gfxmmu \"st.gfxmmu\" { space = mem }")
        w("  # The GPU2D (RM0456 §45): its register block, storage only. The manual")
        w("  # documents no register and no command; nothing here draws.")
        w("  object gpu2d \"st.gpu2d\" { }")
        w("  # The JPEG codec (RM0456 §46): the H7's block, but its input and output")
        w("  # FIFO requests are GPDMA1 requests 124 and 125, gated by CR.IDMAEN and")
        w("  # CR.ODMAEN as the H7's MDMA triggers are not (`stm32u5g9xx.h` has")
        w("  # JPEG_CR_IDMAEN/ODMAEN, `stm32h747xx.h` does not): the \"u5\" variant.")
        w("  object jpeg \"st.jpeg\" { clock = hclk, variant = \"u5\" }")
    w("  # SDMMC1 (RM0456 §31): the H7's host controller with the U5's linked-list")
    w("  # internal DMA, mastering the same bus as the core; its card is whatever")
    w("  # a host puts in `sd-slot`.")
    if tz:
        w("  # Not TrustZone-aware: GTZC1's TZSC says whether its IDMA's accesses")
        w("  # are Secure and privileged (SECCFGR3/PRIVCFGR3 bit 17).")
    w("  # `clock` is its 48 MHz kernel clock (ICLK, RCC_CCIPR2.SDMMCSEL = 0, RM0456")
    w("  # §11.8): a polled card-to-host transfer crosses DAT at `SDMMC_CK`, that")
    w("  # clock / (2 x CLKDIV).")
    w("  object sdmmc1 \"stm32.sdmmc\" { clock = hse * 48000000 / hse-hz, space = mem, variant = \"u5\", slot = sd-slot }")
    if tz:
        w("")
        w("  # The global TrustZone controller: TZSC, TZIC and the MPCBBs. Each")
        w("  # link names the object behind the gate region of the same name.")
        g1 = sorted(gated1(p) - (set() if p["hash"] else {"hash", "saes", "pka"}))
        w("  object gtzc1 \"st.gtzc\" {")
        w(f"    variant = \"{'u5g9-gtzc1' if g9 else 'u5-gtzc1'}\", tzen = true")
        line = "   "
        srams = ["sram1", "sram2", "sram3"] + (["sram5", "sram6"] if g9 else [])
        links = [(GATE_NAME.get(n, n), n) for n in g1]
        if g9:
            links.append(("gfxmmu-vb", "gfxmmu"))
        for gate, n in sorted(links) + [(n, n) for n in srams]:
            item = f" {gate} = {n},"
            if len(line) + len(item) > 76:
                w(line.rstrip(","))
                line = "   "
            line += item
        w(line.rstrip(","))
        w("  }")
        w("  object gtzc2 \"st.gtzc\" {")
        w("    variant = \"u5-gtzc2\", tzen = true")
        line = "   "
        for n in sorted(GTZC2_GATED) + ["sram4"]:
            item = f" {n} = {n},"
            if len(line) + len(item) > 76:
                w(line.rstrip(","))
                line = "   "
            line += item
        w(line.rstrip(","))
        w("  }")
        w("  # Both TZICs raise the one GTZC_IRQn.")
        w("  object gtzcirq \"wire.or\" { inputs = 2 }")
    w("")
    w("  # ---------------------------------------------------------------------")
    w("  # The map")
    w("  # ---------------------------------------------------------------------")
    if tz:
        w("  # Each memory at its Non-secure alias, then at its Secure one. The")
        w("  # SRAMs are reached through their MPCBBs.")
        w("  map mem flash-base              size flash = eflash.array")
        w("  map mem flash-base + 0x04000000 size flash = eflash.array")
        for alias in ("", " + 0x10000000"):
            if g9:
                for base, size, target in (
                    ("sram1-base", "768K", "gtzc1.sram1"),
                    ("sram1-base + 0x0c0000", "64K", "gtzc1.sram2"),
                    ("sram1-base + 0x0d0000", "832K", "gtzc1.sram3"),
                    ("sram1-base + 0x1a0000", "832K", "gtzc1.sram5"),
                    ("sram1-base + 0x270000", "512K", "gtzc1.sram6"),
                    ("sram4-base", "16K", "gtzc2.sram4"),
                ):
                    w(f"  map mem {base + alias:<34} size {size:<4} = {target}")
            else:
                w(f"  map mem sram1-base{alias:<13}           size 192K = gtzc1.sram1")
                w(f"  map mem sram1-base + 0x30000{alias:<13} size 64K  = gtzc1.sram2")
                w(f"  map mem sram1-base + 0x40000{alias:<13} size 512K = gtzc1.sram3")
                w(f"  map mem sram4-base{alias:<13}           size 16K  = gtzc2.sram4")
        if g9:
            w("  # The GFXMMU's virtual buffers, behind their own gate, at both aliases.")
            for alias in ("", " + 0x10000000"):
                w(f"  map mem {'gfxmmu-vb-base' + alias:<34} size 16M  = gtzc1.gfxmmu-vb")
    else:
        w("  map mem flash-base size flash = eflash.array")
        w("  map mem sram1-base             size 192K = sram1")
        w("  map mem sram1-base + 0x30000   size 64K  = sram2")
        w("  map mem sram1-base + 0x40000   size 512K = sram3")
        w("  map mem sram4-base             size 16K  = sram4")
    w("  map mem 0x0bfa0000             size 512   = eflash.otp # the OTP area")
    if tz:
        w("  map mem 0x0ffa0000             size 512   = eflash.otp # its alias")
    w("  map mem 0x0bfa0500             size 0x2a4 = devinfo   # PACKAGE_BASE")
    w("")
    maps = [
        ("apb1-base + 0x0000", "0x3e4", "tim2"),
        ("apb1-base + 0x0400", "0x3e4", "tim3"),
        ("apb1-base + 0x0800", "0x3e4", "tim4"),
        ("apb1-base + 0x0c00", "0x3e4", "tim5"),
        ("apb1-base + 0x1000", "0x3e4", "tim6"),
        ("apb1-base + 0x1400", "0x3e4", "tim7"),
        ("apb1-base + 0x2c00", "0x0c", "wwdg"),
        ("apb1-base + 0x3000", "0x18", "iwdg"),
        ("apb1-base + 0x3800", "0x50", "spi2"),
        ("apb1-base + 0x4400", "0x34", "usart2"),
        ("apb1-base + 0x4800", "0x34", "usart3"),
        ("apb1-base + 0x4c00", "0x34", "uart4"),
        ("apb1-base + 0x5000", "0x34", "uart5"),
        ("apb1-base + 0x5400", "0x30", "i2c1"),
        ("apb1-base + 0x5800", "0x30", "i2c2"),
        ("apb1-base + 0x6000", "0x10", "crs"),
        ("apb1-base + 0x8400", "0x30", "i2c4"),
        ("apb2-base + 0x2c00", "0x3e4", "tim1"),
        ("apb2-base + 0x3000", "0x50", "spi1"),
        ("apb2-base + 0x3400", "0x3e4", "tim8"),
        ("apb2-base + 0x3800", "0x34", "usart1"),
        ("apb2-base + 0x4000", "0x3e4", "tim15"),
        ("apb2-base + 0x4400", "0x3e4", "tim16"),
        ("apb2-base + 0x4800", "0x3e4", "tim17"),
        ("ahb1-base + 0x0000", "0x1000", "gpdma1"),
        # Through PRIVBB2R8 (+0x10C), reserved below a 4 MiB part.
        ("ahb1-base + 0x2000", "0x110", "eflash"),
        ("ahb1-base + 0x3000", "0x18", "crc"),
        # Seven register sets on the U5Fx/5Gx, five (no SRAM5/SRAM6) below.
        ("ahb1-base + 0x6000", "0x1c0" if g9 else "0x140", "ramcfg"),
        ("ahb1-base + 0xb000", "0xc00", "dma2d"),
    ]
    if g9:
        maps += [
            ("ahb1-base + 0xa000", "4K", "jpeg"),
            ("ahb1-base + 0xc000", "0x3000", "gfxmmu"),
            ("ahb1-base + 0xf000", "4K", "gpu2d"),
            ("ahb1-base + 0x11800", "0x30", "dcache2"),
            ("apb2-base + 0x6800", "0x400", "ltdc"),
            ("apb2-base + 0x6c00", "4K", "dsi"),
        ]
    maps += [
        ("ahb1-base + 0x10400", "0x30", "icache"),
        ("ahb1-base + 0x11400", "0x30", "dcache1"),
        ("ahb1-base + 0x16400", "2K", "bkpsram"),
    ]
    for i, c in enumerate(ports(p)):
        maps.append((f"ahb2-base + 0x{i * 0x400:04x}", "0x34", f"gpio{c}"))
    if p["hash"]:
        maps.append(("ahb2-base + 0xa0400", "0x330", "hash"))
        maps.append(("ahb2-base + 0xa0c00", "0x400", "saes"))
        maps.append(("ahb2-base + 0xa2000", "0x2000", "pka"))
    maps.append(("ahb2-base + 0x20000", "256K", "otgfs"))
    maps.append(("ahb2-base + 0xb0400", "0x120", "fmc"))
    maps.append(("ahb2-base + 0xa8000", "0x400", "sdmmc1"))
    maps += [
        ("ahb2-base + 0xa0800", "0x14", "rng"),
        # SYSCFG is TrustZone-aware (RM0456 Table 5): no GTZC gate.
        ("apb3-base + 0x0400", "0x400", "syscfg"),
        ("apb3-base + 0x2000", "0x50", "spi3"),
        ("apb3-base + 0x2400", "0x34", "lpuart1"),
        ("apb3-base + 0x2800", "0x30", "i2c3"),
        ("apb3-base + 0x4400", "0x38", "lptim1"),
        ("apb3-base + 0x4800", "0x38", "lptim3"),
        ("apb3-base + 0x4c00", "0x38", "lptim4"),
        ("apb3-base + 0x7800", "0x400", "rtc"),
        ("apb3-base + 0x7c00", "0x400", "tamp"),
        ("ahb3-base + 0x0800", "0x98", "pwr"),
        ("ahb3-base + 0x0c00", "0x118", "rcc"),
        ("ahb3-base + 0x2000", "0x88", "exti"),
        ("dbgmcu-base", "0x20", "dbgmcu"),
    ]
    if tz:
        maps.insert(maps.index(("ahb1-base + 0x16400", "2K", "bkpsram")),
                    ("ahb1-base + 0x12400", "0x1c00" if g9 else "0x1400", "gtzc1"))
        maps.insert(maps.index(("dbgmcu-base", "0x20", "dbgmcu")),
                    ("ahb3-base + 0x3000", "0xc00", "gtzc2"))
    for base, size, dev in maps:
        if not tz:
            w(f"  map mem {base:<20} size {size:<5} = {dev}")
            if dev == "fmc":
                w("  map mem 0x60000000           size 256M  = fmc.bank1   # NE1-NE4")
            continue
        target = dev
        if dev in gated1(p):
            target = f"gtzc1.{GATE_NAME.get(dev, dev)}"
        elif dev in GTZC2_GATED:
            target = f"gtzc2.{GATE_NAME.get(dev, dev)}"
        w(f"  map mem {base:<33} size {size:<6} = {target}")
        # DBGMCU is beside the PPB, which has no Secure alias.
        if dev != "dbgmcu":
            w(f"  map mem {base + ' + 0x10000000':<33} size {size:<6} = {target}")
        if dev == "fmc":
            # The external memories have no Secure alias (Table 3).
            w("  map mem 0x60000000                        size 256M   = fmc.bank1")
    w("")
    w("  # ---------------------------------------------------------------------")
    w("  # Interrupts: `IRQn_Type` in stm32u585xx.h, interrupt n -> cpu.irq{n}")
    w("  # ---------------------------------------------------------------------")
    irqs = [
        ("wwdg.ewi", 0, "WWDG"),
        ("eflash.irq", 6, "FLASH"),
        ("rtc.irq", 2, "RTC"),
        ("rtc.irq-s", 3, "RTC_S"),
        ("tamp.irq", 4, "TAMP"),
        ("rcc.irq", 9, "RCC"),
        ("iwdg.irq", 27, "IWDG (early wakeup)"),
    ]
    irqs += [(f"gpdma1.irq{c}", 29 + c, f"GPDMA1_Channel{c}") for c in range(8)]
    irqs += [(f"gpdma1.irq{c}", 72 + c, f"GPDMA1_Channel{c}") for c in range(8, 16)]
    irqs += [
        ("tim1.irq-up", 42, "TIM1_UP"),
        ("tim1.irq-trg", 43, "TIM1_TRG_COM"),
        ("tim1.irq-cc", 44, "TIM1_CC"),
        ("tim2.irq", 45, "TIM2"),
        ("tim3.irq", 46, "TIM3"),
        ("tim4.irq", 47, "TIM4"),
        ("tim5.irq", 48, "TIM5"),
        ("tim6.irq", 49, "TIM6"),
        ("tim7.irq", 50, "TIM7"),
        ("tim8.irq-up", 52, "TIM8_UP"),
        ("tim8.irq-trg", 53, "TIM8_TRG_COM"),
        ("tim8.irq-cc", 54, "TIM8_CC"),
        ("i2c1.ev", 55, "I2C1_EV"),
        ("i2c1.er", 56, "I2C1_ER"),
        ("i2c2.ev", 57, "I2C2_EV"),
        ("i2c2.er", 58, "I2C2_ER"),
        ("i2c3.ev", 88, "I2C3_EV"),
        ("i2c3.er", 89, "I2C3_ER"),
        ("i2c4.er", 100, "I2C4_ER"),
        ("i2c4.ev", 101, "I2C4_EV"),
        ("otgfs.irq", 73, "OTG_FS"),
        ("crs.irq", 74, "CRS"),
        ("spi1.irq", 59, "SPI1"),
        ("spi2.irq", 60, "SPI2"),
        ("spi3.irq", 99, "SPI3"),
        ("usart1.irq", 61, "USART1"),
        ("usart2.irq", 62, "USART2"),
        ("usart3.irq", 63, "USART3"),
        ("uart4.irq", 64, "UART4"),
        ("uart5.irq", 65, "UART5"),
        ("lpuart1.irq", 66, "LPUART1"),
        ("lptim1.irq", 67, "LPTIM1"),
        ("lptim3.irq", 98, "LPTIM3"),
        ("lptim4.irq", 110, "LPTIM4"),
        ("fmc.irq", 75, "FMC"),
        ("sdmmc1.irq", 78, "SDMMC1"),
        ("tim15.irq", 69, "TIM15"),
        ("tim16.irq", 70, "TIM16"),
        ("tim17.irq", 71, "TIM17"),
        ("rng.irq", 94, "RNG"),
        ("dma2d.irq", 118, "DMA2D"),
        ("icache.irq", 107, "ICACHE"),
        ("dcache1.irq", 111, "DCACHE1"),
    ]
    if p["hash"]:
        irqs.append(("hash.irq", 96, "HASH"))
        irqs.append(("saes.irq", 28, "SAES"))
        irqs.append(("pka.irq", 97, "PKA"))
    if g9:
        irqs += [
            ("gpu2d.irq", 132, "GPU2D"),
            ("gpu2d.irq-sys", 133, "GPU2D_ER"),
            ("gfxmmu.irq", 134, "GFXMMU"),
            ("ltdc.irq", 135, "LTDC"),
            ("ltdc.err", 136, "LTDC_ER"),
            ("dsi.irq", 137, "DSI"),
            ("dcache2.irq", 138, "DCACHE2"),
            ("jpeg.irq", 140, "JPEG"),
        ]
    if tz:
        irqs.append(("eflash.irq-s", 7, "FLASH_S"))
        irqs.append(("gtzcirq.out", 8, "GTZC"))
    irqs.sort(key=lambda t: t[1])
    for src, n, label in irqs:
        w(f"  wire {src:<13} -> cpu.irq{n:<4} # {label}")
    if tz:
        w("  wire gtzc1.irq     -> gtzcirq.in0")
        w("  wire gtzc2.irq     -> gtzcirq.in1")
    w("  # EXTI0..EXTI15 each have their own vector on a U5.")
    w("  for n in 0..16 {")
    w("    wire exti.irq${n} -> cpu.irq${n + 11}")
    w("  }")
    w("")
    w("  # ---------------------------------------------------------------------")
    w("  # GPDMA1's request lines: RM0456 Table 137, `CxTR2.REQSEL` n -> req<n>.")
    w("  # Each is a level the peripheral holds while it wants service.")
    w("  # ---------------------------------------------------------------------")
    reqs = [("tim6.dma-up", 4, "tim6_upd"), ("tim7.dma-up", 5, "tim7_upd")]
    for i, n in enumerate(("spi1", "spi2", "spi3")):
        reqs += [(f"{n}.dma-rx", 6 + 2 * i, f"{n}_rx"), (f"{n}.dma-tx", 7 + 2 * i, f"{n}_tx")]
    for i, n in enumerate(("i2c1", "i2c2", "i2c3", "i2c4")):
        reqs += [
            (f"{n}.rx-drq", 12 + 3 * i, f"{n}_rx"),
            (f"{n}.tx-drq", 13 + 3 * i, f"{n}_tx"),
            (f"{n}.evc-drq", 14 + 3 * i, f"{n}_evc"),
        ]
    for i, n in enumerate(("usart1", "usart2", "usart3", "uart4", "uart5", "lpuart1")):
        reqs += [(f"{n}.dma-rx", 24 + 2 * i, f"{n}_rx"), (f"{n}.dma-tx", 25 + 2 * i, f"{n}_tx")]
    # TIMx_COM has a request of its own on the part (48, 55, 81); st.tim
    # folds commutation into its trigger and drives no `dma-com`.
    for tim, first, chans, extra in (
        ("tim1", 42, 4, (("dma-up", "upd"), ("dma-trg", "trg"))),
        ("tim8", 49, 4, (("dma-up", "upd"), ("dma-trg", "trg"))),
        ("tim2", 56, 4, (("dma-up", "upd"),)),
        ("tim3", 61, 4, (("dma-up", "upd"), ("dma-trg", "trg"))),
        ("tim4", 67, 4, (("dma-up", "upd"),)),
        ("tim5", 72, 4, (("dma-up", "upd"), ("dma-trg", "trg"))),
        ("tim15", 78, 1, (("dma-up", "upd"), ("dma-trg", "trg"))),
        ("tim16", 82, 1, (("dma-up", "upd"),)),
        ("tim17", 84, 1, (("dma-up", "upd"),)),
    ):
        k = first
        for c in range(1, chans + 1):
            reqs.append((f"{tim}.dma-ch{c}", k, f"{tim}_cc{c}"))
            k += 1
        for pin, label in extra:
            reqs.append((f"{tim}.{pin}", k, f"{tim}_{label}"))
            k += 1
    if p["hash"]:
        reqs += [
            ("hash.dma", 89, "hash_in"),
            ("saes.dma-in", 103, "saes_in"),
            ("saes.dma-out", 104, "saes_out"),
        ]
    if g9:
        # RM0456 §46.3.3: a request while the input FIFO is at least half
        # empty (IFTF, with IDMAEN) and while the output FIFO is at least half
        # full (OFTF, with ODMAEN).
        reqs += [("jpeg.ift", 124, "jpeg_rx"), ("jpeg.oft", 125, "jpeg_tx")]
    reqs.sort(key=lambda t: t[1])
    for src, n, label in reqs:
        w(f"  wire {src:<16} -> gpdma1.req{n:<3} # {label}_dma")
    w("")
    w("  # Every pin of every port into the EXTI mux; EXTICR picks one per line.")
    for c in ports(p):
        w(f"  for n in 0..16 {{ wire gpio{c}.p${{n}} -> exti.p{c}${{n}} }}")
    w("")
    w("  # ---------------------------------------------------------------------")
    w("  # Clock enables and resets, RCC -> peripheral. Bit numbers are the")
    w("  # header's RCC_xxxENR_yyyEN_Pos; RCC names the second register of a pair")
    w("  # with a `b` (AHB2ENR2 is `ahb2enb`, APB1ENR2 is `apb1enb`).")
    w("  # ---------------------------------------------------------------------")
    gates = [
        ("ahb3", 2, "pwr"),
        ("ahb1", 0, "gpdma1"),
        ("ahb1", 12, "crc"),
        ("ahb1", 17, "ramcfg"),
        ("ahb1", 18, "dma2d"),
    ]
    gates += [("ahb2", i, f"gpio{c}") for i, c in enumerate(ports(p))]
    if p["hash"]:
        gates.append(("ahb2", 17, "hash"))
        gates.append(("ahb2", 20, "saes"))
        gates.append(("ahb2", 19, "pka"))
    if g9:
        gates += [
            ("ahb1", 15, "jpeg"),
            ("ahb1", 19, "gfxmmu"),
            ("ahb1", 20, "gpu2d"),
            ("ahb1", 21, "dcache2"),
            ("apb2", 26, "ltdc"),
            ("apb2", 27, "dsi"),
        ]
    gates.append(("ahb2", 14, "otgfs"))
    gates.append(("ahb2", 18, "rng"))
    gates.append(("ahb2", 27, "sdmmc1"))
    gates += [("apb1", i, f"tim{i + 2}") for i in range(6)]
    gates += [
        ("apb1", 14, "spi2"),
        ("apb1", 17, "usart2"),
        ("apb1", 18, "usart3"),
        ("apb1", 19, "uart4"),
        ("apb1", 20, "uart5"),
        ("apb1", 21, "i2c1"),
        ("apb1", 22, "i2c2"),
        ("apb1", 24, "crs"),
        ("apb1b", 1, "i2c4"),
        ("apb2", 11, "tim1"),
        ("apb2", 12, "spi1"),
        ("apb2", 13, "tim8"),
        ("apb2", 14, "usart1"),
        ("apb2", 16, "tim15"),
        ("apb2", 17, "tim16"),
        ("apb2", 18, "tim17"),
        ("apb3", 1, "syscfg"),
        ("apb3", 5, "spi3"),
        ("apb3", 6, "lpuart1"),
        ("apb3", 7, "i2c3"),
        ("apb3", 11, "lptim1"),
        ("apb3", 12, "lptim3"),
        ("apb3", 13, "lptim4"),
        # RTCAPBEN clocks the RTC's and TAMP's APB; it has no reset bit.
        ("apb3", 21, "rtc"),
        ("apb3", 21, "tamp"),
        ("ahb2b", 0, "fmc"),
    ]
    for bus, bit, dev in gates:
        # `ahb2b` is the second register of the pair: `ahb2enb`/`ahb2rstb`.
        en, rst = (f"{bus[:-1]}enb", f"{bus[:-1]}rstb") if bus.endswith("b") else (f"{bus}en", f"{bus}rst")
        w(f"  wire rcc.{en}{bit:<2} -> {dev}.enable")
        # PWR has no reset bit in AHB3RSTR.
        if dev not in ("pwr", "rtc", "tamp"):
            w(f"  wire rcc.{rst}{bit:<2} -> {dev}.reset")
    w("")
    w("  # Backup-domain write protection: PWR_DBPR.DBP unlocks RCC_BDCR.")
    w("  wire pwr.dbp -> rcc.dbp")
    w("  wire pwr.dbp -> tamp.dbp")
    w("  wire pwr.dbp -> rtc.dbp")
    w("  # RCC_BDCR.BDRST resets the backup domain, the RTC and TAMP with it;")
    w("  # RTCEN (with its source running) is what lets the calendar count.")
    w("  wire rcc.bdrst -> tamp.bdrst")
    w("  wire rcc.bdrst -> rtc.bdrst")
    w("  wire rcc.rtcen -> rtc.rtcen")
    w("  # PC13 is TAMP_IN1 and RTC_TS whatever the port does with it (§63.3.3).")
    w("  wire gpioc.p13 -> tamp.in1")
    w("  wire gpioc.p13 -> rtc.ts")
    w("")
    w("  # Resets. Each source latches its own cause in RCC_CSR — they stay on")
    w("  # separate nets, so firmware can still tell which one rebooted it — and")
    w("  # the RCC, with `system-reset = true`, resets the machine, warm: \"all")
    w("  # registers to their reset values except the reset flags in the clock")
    w("  # controller CSR register and the registers in the Backup domain\"")
    w("  # (RM0456 §11). SYSRESETREQ is the software reset (`NVIC_SystemReset()`,")
    w("  # RCC_CSR.SFTRSTF); OBL_LAUNCH reloads the option bytes, which is a reset")
    w("  # too.")
    w("  wire cpu.sysresetreq -> rcc.sftrst")
    w("  wire iwdg.reset      -> rcc.iwdgrst")
    w("  wire wwdg.reset      -> rcc.wwdgrst")
    w("  wire eflash.reset    -> rcc.oblrst")
    w("  wire dbgmcu.iwdg  -> iwdg.freeze")
    w("  wire dbgmcu.wwdg  -> wwdg.freeze")
    w("}")
    return "\n".join(L) + "\n"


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
            print(f"{path} is not what scripts/gen-stm32u5-machines.py writes", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
