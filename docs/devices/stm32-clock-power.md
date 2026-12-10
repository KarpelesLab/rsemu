# STM32 clock and power: `st.rcc`, `st.pwr` and `st.icache`

Consumed by: `src/dev/stm32/rcc.rs`, `src/dev/stm32/pwr.rs`,
`src/dev/stm32/icache.rs`. Every other STM32
peripheral consumes the *interfaces* below, so this page is a source register
first and an interface contract second.

## Sources

| Document | Answers | Where |
| --- | --- | --- |
| ST **RM0090** rev 21, §7 "Reset and clock control" | The F4 clock tree (§7.2) and the whole register map with reset values (§7.3) | st.com, `DM00031020` |
| ST **RM0090** rev 21, §5 "Power control" | `PWR_CR`/`PWR_CSR`, `DBP` and the backup domain (§5.1.4), the regulator and the F42x over-drive (§5.1.5) | same |
| ST **RM0351** rev 9, §6 "Reset and clock control" | The L4 tree (§6.2), the MSI, the register map (§6.4) | st.com, `DM00083560` |
| ST **RM0351** rev 9, §5 "Power control" | `CR1`…`CR4`, `SR1`/`SR2`, `SCR`, the `PUCRx`/`PDCRx` pulls | same |
| ST **DS8626** rev 9 (F407VG datasheet) | Which crystal a package expects, and the HSE/LSE limits | st.com |
| ST **RM0456** (STM32U5), §11 "Reset and clock control", §10 "Power control", and the ICACHE/DCACHE chapters | The U5 tree, MSI ranges (§11.4), RCC map (§11.8); `VOSR`/`SVMSR`, EPOD boost, SMPS/LDO; the cache control blocks | st.com |
| ST CMSIS **`stm32u585xx.h`** (cmsis-device-u5, Apache-2.0) | `RCC_TypeDef`, `PWR_TypeDef`, `ICACHE_TypeDef`, `DCACHE_TypeDef` offsets, every `_Pos`/`_Msk` | github.com/STMicroelectronics/cmsis-device-u5 |
| ST **STM32U5 HAL** (stm32u5xx-hal-driver, BSD-3-Clause) | Which flags firmware spins on; `HAL_RCC_DeInit`'s reset values; `SystemCoreClockUpdate`'s PLL1 formula | github.com/STMicroelectronics/stm32u5xx-hal-driver |
| ST **RM0434** rev 16 (STM32WB55/WB35), §6 "Reset and clock control" and §5 "Power control" | The WB's two-CPU clock tree (§6.2), every RCC register and reset value (§6.4, Table 38), the SMPS (§5.1), CPU2 boot (§5.3, §2.4), every PWR register (§5.6, Table 33) | st.com |
| ST **DS11929** rev 18 (STM32WB55xx/WB35xx datasheet), §3.10 "Clocks and startup" | The 4 MHz MSI start, MSI ranges, HSE 32 MHz, LSI1/LSI2, the 64 MHz ceiling | st.com |
| ST CMSIS **`stm32wb55xx.h`** (cmsis-device-wb, Apache-2.0) | `RCC_TypeDef`, `PWR_TypeDef` offsets, every `_Pos`/`_Msk` — cross-checked against RM0434 | github.com/STMicroelectronics/cmsis-device-wb |
| ST SVD **`STM32WB55_CM4.svd`** (Apache-2.0) | A second reading of the reset values; RM0434 overrules it twice (`AHB1ENR`, `C2AHB1SMENR`) | ST's SVD pack (mirrored in cmsis-svd-data) |
| ST **STM32WB HAL/LL** (stm32wbxx-hal-driver, BSD-3-Clause) and `system_stm32wbxx.c` | Which flags firmware spins on (`HPREF`, `C2HPREF`, `SHDHPREF`, `VOSF`, `REGLPF`, `SMPSF`/`SMPSBF`); `AHBPrescTable`; the `HSECR` key; `HAL_RCC_GetSysClockFreq`'s `HSEPRE` | github.com/STMicroelectronics/stm32wbxx-hal-driver |

Nothing here was written from an emulator of any licence (`ROADMAP.md` §1).
Reset values, bit positions and divider tables are facts from the manuals
above; the register *file* layouts in the two device modules are transcriptions
of §7.3.23 and §6.4.31.

## Why these two exist at all

`SystemInit` and `SystemClock_Config` — the two functions every STM32 project
starts with, vendor HAL or not — are a sequence of **spins on hardware-set
bits**:

```
CR.HSEON = 1;      while (!CR.HSERDY) ;
PLLCFGR  = …;
CR.PLLON = 1;      while (!CR.PLLRDY) ;
PWR.CR.VOS = …;    while (!PWR.CSR.VOSRDY) ;      /* F4  */
                   while ( PWR.SR2.VOSF ) ;       /* L4  */
CFGR.SW  = PLL;    while (CFGR.SWS != PLL) ;
```

A RAM window reads back what was written, so **every one of those loops is
infinite** on a board that maps `rcc` as RAM. That is the whole reason these
two devices are the first STM32 peripherals after the GPIO and the USART:
nothing a vendor HAL calls during startup can work until they exist.

## The interfaces another peripheral codes against

### Clock rates — `ExportId::CLOCK_TREE`

The RCC publishes an `Arc<rcc::Clocks>`. A consumer names its controller in the
machine file as a link-valued property and asks for it at bind time:

```rust
// in the machine file:  object usart2 "st.usart" { rcc = "rcc" }
let clocks = ctx.export_as::<rcc::Clocks>("rcc", ExportId::CLOCK_TREE)?;
```

and then:

| Call | Answers |
| --- | --- |
| `clocks.rate(ClockOutput::PCLK1)` | an exact `core::clock::Rational` in hertz; **zero** when that output is stopped |
| `clocks.generation()` | a counter that increases whenever any rate changes |

`ClockOutput` has `SYSCLK`, `HCLK`, `PCLK1`, `PCLK2`, `TIMCLK1`, `TIMCLK2`,
`RTCCLK` and `PLL48`. `TIMCLKx` is already doubled where the APB prescaler is
not one, so a timer model does not repeat that rule.

Rates are **exact rationals, never floats**: a PLL multiplier and a prescaler
are integers and the ratio between them is exact by construction
(`CLAUDE.md`, *Determinism*). 8 MHz ÷ 8 × 336 ÷ 2 is `168000000/1`.

Cache a derived number — a baud divisor, a prescaler reload — against the
generation you computed it at, and recompute when the generation moves. That is
cheaper than recomputing per access and it cannot go stale.

**A rate of zero means "the guest has not switched this on".** It is
distinguishable from every real frequency, and a peripheral that divides by it
should report a configuration the guest can see rather than panicking.

### Gates and resets — wires

Every `xxENR` and `xxRSTR` bit is an output pin. The pin name is the bank
prefix plus the bit number, so a board writes the number from the reference
manual in the board file, exactly as it already writes `cpu.irq38`:

```
#  RM0090 §7.3.13: APB1ENR bit 17 is USART2EN, APB1RSTR bit 17 is USART2RST.
wire rcc.apb1en17  -> usart2.enable
wire rcc.apb1rst17 -> usart2.reset
```

Banks, by pin prefix:

| Prefix | F4 register | L4 register |
| --- | --- | --- |
| `ahb1en`, `ahb2en`, `ahb3en` | `AHB1ENR`… | `AHB1ENR`… |
| `apb1en` | `APB1ENR` | `APB1ENR1` |
| `apb1enb` | — | `APB1ENR2` |
| `apb2en` | `APB2ENR` | `APB2ENR` |
| `ahb1rst`, `ahb2rst`, `ahb3rst`, `apb1rst`, `apb1rstb`, `apb2rst` | the matching `xxRSTR` | the matching `xxRSTR` |

The L4's second APB1 word is `apb1enb` rather than `apb1en2` because a bank pin
is a prefix followed by decimal digits: `apb1en21` would otherwise be two pins
with one spelling.

**What a peripheral implements**, through `src/dev/stm32/gate.rs` — one
`ClockGate` beside its register state and two input pins, both levels:

| Pin | High means | What the peripheral does |
| --- | --- | --- |
| `enable` | the clock is running | low: every register reads as zero, writes are dropped, and anything the block counts stops where it is |
| `reset` | the reset line is pulled | on the rising edge, the register file goes back to its reset values; the block stays deaf while the level stands |

Both are `Device::sink`, and both are safe to receive with no lock held — the
RCC drives them *after* its own critical section. **A peripheral whose `enable`
nobody wired is clocked**, which is what keeps every board written before the
gate working and lets peripherals adopt the pins one at a time; it is
`st.firewall`'s `clken` rule, generalised.

Not a bus fault: ST's note under each `xxENR` register is that the registers
are not readable — zero comes back — and that accesses are not effective, so a
firmware that forgets one `RCC_AHB1ENR` write sees a port that will not
configure rather than a HardFault that would have said why. Removing a clock is
**not** a reset: the values behind the registers survive it, and `xxRSTR` is
the pin that clears them.

The gate's level is deliberately **not** in any device's snapshot. `Rcc::load`
restores `xxENR`/`xxRSTR` and republishes every connected gate pin, and no
peripheral's `load` touches its gate, so the two cannot disagree whichever
order the chunks load in — and adopting the gate moved no device's encoding.

**Who has the pins**, and who has something else instead:

| Class | `enable` | `reset` | Notes |
| --- | --- | --- | --- |
| `st.gpio`, `st.usart`, `st.tim`, `st.dma`, `st.dmamux`, `st.crc`, `st.fmc`, `st.rng`, `st.syscfg`, `st.i2c`, `st.i2c-v2`, `stm32.spi`, `stm32.spi-h7`, `st.octospi`, `stm32.quadspi`, `stm32.sdio`, `stm32.sdmmc`, `st.hash`, `st.cryp`, `st.aes`, `st.pwr`, `st.ipcc`, `st.hsem`, `st.crs`, `st.adc` | yes | yes | |
| `st.wwdg` | yes | — | its `reset` is the watchdog's **output**, and two opposite things cannot share a pin name; `APB1RSTR.WWDGRST` has no input here |
| `st.firewall` | `clken` | — | predates this module: `FWEN` is write-once and its level is inside that device's snapshot |
| `st.rtc` | `rtcen` | `bdrst` | the RTC's gate is `BDCR.RTCEN` with a running `RTCSEL` source behind it, not an `xxENR` bit |
| `st.iwdg`, `st.exti`, `st.dbgmcu` | — | — | the part gives them no `xxENR` bit: the IWDG runs from the LSI whatever RCC says |
| `st.flash` | — | — | not yet gated |

What a gated peripheral does with its **level outputs** — an `irq` line, a DMA
request — is not uniform yet, and the manuals do not settle it. A block with no
clock cannot change its flip-flops, which argues for the line holding what it
had; a request line stuck high at a controller that *is* clocked drains a
stream into a peripheral that is switched off, which argues for dropping it.
`stm32.sdio`, `stm32.sdmmc` and `st.hash` drop `irq`/`dma` on the first gated
access; everything else holds. Closing that properly wants a `Gated`
notification on the enable pin's edge, which this round did not add.

Two more named outputs: `rtcen` and `bdrst` (`BDCR.BDRST`), for an RTC model
to watch. `rtcen` is high while RTCCLK exists — `BDCR.RTCEN` set **and** the
source `RTCSEL` selects running (LSE or LSI ready, HSE ready behind its
divider; RM0351 §6.2.14) — because an RTC whose selected oscillator is not
running has no clock whatever `RTCEN` says. The rate is the `rtcclk` output,
a domain like `pclk1` except that it hangs off the LSE crystal rather than
the HSE (LSI and HSE / n are exact ratios of it), so a board writes

```
osc lse = 32768 Hz
object rtcclk "clock" { clock = lse }
object rcc "st.rcc" { …, lse = 32768, rtcclk = "rtcclk" }
object rtc "st.rtc" { clock = rtcclk }
wire rcc.rtcen -> rtc.rtcen
```

and the calendar counts LSE, LSI or HSE / 32 at the rate the guest chose.

### The clock interrupt — a wire out

`CIR` (F4) and `CIER`/`CIFR`/`CICR` (L4) are live: a ready bit coming true
while its `xxRDYIE` stands sets the matching flag and raises the `irq` output,
which an F4 board wires to NVIC position 5 (`wire rcc.irq -> cpu.irq5`).

The flag is set only when the enable is — "set by hardware when the … clock
becomes stable **and** `xxRDYIE` is set" (RM0090 §7.3.5, RM0351 §6.4.6) — so a
firmware that polls `CR` never finds one of these appear behind it. `CSSF` is
the one flag nothing sets: a failing HSE is not modelled, and on the part it
takes the NMI rather than this line.

### `PWR_CR.DBP` — a wire, not a handle

```
wire pwr.dbp -> rcc.dbp
```

The backup domain — `BDCR`'s `LSEON`, `LSEBYP`, `RTCSEL`, `RTCEN`, `BDRST` — is
write-protected until firmware sets `PWR_CR.DBP` (RM0090 §7.3.20). On the die
that protection is a signal from the power block, so a level on a net is the
honest model; it is also the model that keeps the two devices from ever nesting
one `LockRank::DEVICE` lock inside another. PWR drives the level after its
critical section; the RCC's `dbp` sink stores it in an atomic, and the `BDCR`
write path samples that atomic without calling into PWR at all.

An RCC whose `dbp` pin is **unwired** treats the backup domain as unprotected.
A board with no `st.pwr` has nothing modelling the protection, and a domain
that could never be opened would be a board bug wearing a device bug's clothes.

### Reset causes — wires in

`CSR`'s `xxRSTF` flags are latched by a rising edge on an input pin, and cleared
by `RMVF`. The pins are `borrst`, `pinrst`, `porrst` (F4 only), `sftrst`,
`iwdgrst`, `wwdgrst`, `lpwrrst`, and on an L4 `fwrst` and `oblrst`. A watchdog
or a reset controller drives one; the RCC does not guess. A U5 has `oblrst`,
`pinrst`, `borrst`, `sftrst`, `iwdgrst`, `wwdgrst`, `lpwrrst` (no `porrst`, no
`fwrst`), with `RMVF` at bit 23.

## The U5 (`variant = "u5"`)

### `st.rcc`

Map: RM0456 §11.8 / `RCC_TypeDef`, decoding `0x118` bytes at `0x4602_0C00`.

- **Boot**: `CR` = `0x35` (MSIS and MSIK on and ready), `SW` = `SWS` = MSIS at
  4 MHz, `CSR` = `0x0C00_4400` (PIN + BOR, both standby MSI ranges 4 MHz),
  `PLLxDIVR` = `0x0101_0280`, `ICSCR1` = `0x4400_0000`.
- **MSIS** comes from `CSR.MSISSRANGE[15:12]` until `ICSCR1.MSIRGSEL` (23)
  selects `ICSCR1.MSISRANGE[31:28]`. Sixteen ranges, four RCs ÷ 1/2/3/4, kept
  as exact rationals (range 6 is 4 MHz ÷ 3; ST's `MSIRangeTable` rounds).
- **Switch**: `CFGR1.SW[1:0]`/`SWS[3:2]`, 00 MSIS, 01 HSI16, 10 HSE, 11 PLL1,
  refused while the source is not ready.
- **Prescalers**: `CFGR2.HPRE[3:0]`, `PPRE1[6:4]`, `PPRE2[10:8]`;
  `CFGR3.PPRE3[6:4]`. `ClockOutput::PCLK3` (property `pclk3`, parent `hclk`)
  is new and zero on the F4/L4.
- **PLL1**: `src / (M+1) × (N+1 + FRACN/8192)`, `R+1` behind `PLL1REN` for
  `SYSCLK`, `Q+1` behind `PLL1QEN` for `pll48`; FRACN only while `PLL1FRACEN`.
  `PLL1MBOOST` divides the EPOD booster's clock, not the VCO input.
- **Ready bits** (twelve): `CR` MSIS 0→2, MSIK 4→5, HSI 8→10, HSI48 12→13,
  SHSI 14→15, HSE 16→17, PLL1 24→25, PLL2 26→27, PLL3 28→29; `BDCR` LSE 0→1,
  LSESYS 7→11, **LSI 26→27** (in the backup domain on a U5, so behind `DBP`).
  `CIER`/`CIFR`/`CICR` at `0x50/0x54/0x58`, flags `0x1DFF`. NVIC 9.
- **Gate pins** (`<n>` = the header's `_Pos`):

  | enable | register | reset | register |
  | --- | --- | --- | --- |
  | `ahb1en<n>` | `AHB1ENR` | `ahb1rst<n>` | `AHB1RSTR` |
  | `ahb2en<n>` | `AHB2ENR1` | `ahb2rst<n>` | `AHB2RSTR1` |
  | `ahb2enb<n>` | `AHB2ENR2` | `ahb2rstb<n>` | `AHB2RSTR2` |
  | `ahb3en<n>` | `AHB3ENR` | `ahb3rst<n>` | `AHB3RSTR` |
  | `apb1en<n>` | `APB1ENR1` | `apb1rst<n>` | `APB1RSTR1` |
  | `apb1enb<n>` | `APB1ENR2` | `apb1rstb<n>` | `APB1RSTR2` |
  | `apb2en<n>` | `APB2ENR` | `apb2rst<n>` | `APB2RSTR` |
  | `apb3en<n>` | `APB3ENR` | `apb3rst<n>` | `APB3RSTR` |

  The second word of a pair takes a letter, as the L4's `apb1enb` did, so
  `ahb2en21` can only mean `AHB2ENR1` bit 21. Examples: PWR `ahb3en2`, GPIOA
  `ahb2en0`, USART1 `apb2en14`, USART2 `apb1en17`, LPUART1 `apb3en6`,
  DCACHE1 `ahb1en30`.

### `st.pwr`

Map: RM0456 §10 / `PWR_TypeDef`, `0x98` bytes at `0x4602_0800`.

| firmware writes | and waits for | model |
| --- | --- | --- |
| `VOSR.VOS[17:16]` | `VOSR.VOSRDY` (15), `SVMSR.ACTVOSRDY` (15) | a change clears both; `ready-delay` ticks later both set and `SVMSR.ACTVOS` copies `VOS` |
| `VOSR.BOOSTEN` (18) | `VOSR.BOOSTRDY` (14) | set after `ready-delay`, cleared with `BOOSTEN` |
| `CR3.REGSEL` (1) | `SVMSR.REGS` (1) | follows after `ready-delay` |
| `DBPR.DBP` (0) | read-back | drives the `dbp` output to `rcc.dbp` |

Reset: range 4 on the LDO, `VOSR` = `SVMSR` = `0x8000`. Supply monitors
(`SVMCR` 24–27) report their supply present at once; `SR.CSSF` and `WUSCR`
clear; `UCPDR`, `SECCFGR`, `PRIVCFGR`, `APCR`, the pulls are storage. The gate
is `rcc.ahb3en2 -> pwr.enable`; there is no `PWRRST`, so no `reset` wire.

### `st.icache`

The ICACHE (`variant = "icache"`, `0x4003_0400`, NVIC 107) and DCACHE1
(`variant = "dcache"`, `0x4003_1400`, NVIC 111) control blocks, `0x30` bytes
each. No caching; the flags firmware polls are live. `CR.CACHEINV` — and the
ICACHE's `EN` falling — sets `SR.BUSYF`, which clears after `busy-delay`
ticks (default 16; 0 = inside the write) with `BSYENDF` set and `CACHEINV`
cleared. The DCACHE's `STARTCMD` with a non-zero `CACHECMD` runs `BUSYCMDF`
to `CMDENDF`. `irq` = `SR & IER`; `FCR` is write-one-to-clear; the monitors
read zero; `WAYSEL` and `CRRx` are frozen while `EN` is set. Lazily advanced
like the RCC, with `enable`/`reset` gate inputs (`rcc.ahb1en30` for DCACHE1;
the ICACHE has no enable bit, so leave it undrawn).

## The WB (`variant = "wb"`)

### `st.rcc`

Map: RM0434 §6.4 and Table 38, decoding `0x188` bytes (through
`C2APB3SMENR`) at `0x5800_0000`. The module documentation of `src/dev/stm32/rcc.rs` has the
full account; in short:

- **Boot**: MSI range 6, 4 MHz, `CR` = `0x63` (§6.4.1's `0x61` with
  `MSIRDY`, which "is read 1 once the MSI is ready"); `CFGR` = `0x0007_0000`
  and `EXTCFGR` = `0x0003_0000` (every prescaler ÷1 and applied); `PLLCFGR`
  = `0x2204_0100`; `CSR` = `0x0C00_0000`. Every `*SMENR`/`C2*SMENR` word
  takes its §6.4.23–§6.4.28/§6.4.42–§6.4.48 value — the only variant that
  does. `MSIRANGE` 12…15 is write-protected (§6.4.1).
- **Clocks**: `SYSCLK`; `HCLK` (CPU1, `CFGR.HPRE`); new `ClockOutput::HCLK2`
  (CPU2, `EXTCFGR.C2HPRE[7:4]`, property `hclk2`) and `ClockOutput::HCLK4`
  (shared AHB4/flash, `EXTCFGR.SHDHPRE[3:0]`, property `hclk4`), both off
  `SYSCLK`; `PCLK1`/`PCLK2` and the timer clocks off `HCLK`; `pll48` is PLLQ.
  The AHB prescalers use the WB table (÷3, ÷5, ÷6, ÷10, ÷32 in the `0xxx`
  half). `CR.HSEPRE` halves the 32 MHz HSE into `SYSCLK` and the PLL.
- **PLL**: `src / (M+1) × N / (R+1)`, `PLLM[6:4]`, `PLLN[14:8]`, `PLLR[31:29]`
  behind `PLLREN[28]`, `PLLQ[27:25]` behind `PLLQEN[24]`.
- **Handshakes**: changing `HPRE`/`PPRE1`/`PPRE2` clears `HPREF`/`PPRE1F`/
  `PPRE2F`, changing `C2HPRE`/`SHDHPRE` clears `C2HPREF`/`SHDHPREF`; all come
  back one tick later. The rates move at once.
- **Ready bits** (ten): `CR` MSI 0→1, HSI 8→10, HSIKER 9→12, HSE 16→17, PLL
  24→25, PLLSAI1 26→27; `BDCR` LSE 0→1; `CSR` LSI1 0→1, LSI2 2→3; `CRRCR`
  HSI48 0→1. `CIFR` flags `0xF7F` (HSI48 at 10, LSI2 at 11). NVIC 5.
- `SMPSCR.SMPSSWS` (§6.4.9) is `11` while `PWR_CR5.SMPSEN` is clear — it
  arrives on the new **`smpsen`** input, `wire pwr.smpsen -> rcc.smpsen` —
  `10` whenever the HSE runs, else the running HSI16/MSI `SMPSSEL` names.
  `HSECR` unlocks for one write after `0xCAFE_CAFE` (§6.4.33); `CSR.RFRSTS`
  reads `APB3RSTR.RFRST` (§6.4.16); `LSI2ON` selects LSI2 as the LSI
  (§6.4.31); `RFWKPSEL`, `CCIPR` and `PLLSAI1CFGR` are storage.
- **Gate pins**: CPU1's are the L4's names at the L4's offsets, plus
  `apb3rst<n>` (`APB3RSTR`, `+0x44`, the radio's `RFRST` at 0) and no
  `apb3en`. CPU2's enable words are `c2ahb1en<n>` (`+0x148`), `c2ahb2en<n>`
  (`+0x14c`), `c2ahb3en<n>` (`+0x150`), `c2apb1en<n>` (`+0x158`),
  `c2apb1enb<n>` (`+0x15c`), `c2apb2en<n>` (`+0x160`), `c2apb3en<n>`
  (`+0x164`); there are no CPU2 reset words. A peripheral both CPUs can
  clock gets both bits wired to its `enable` — the gate ORs its inputs.
  Examples: HSEM `ahb3en19`/`c2ahb3en19` (on out of reset), IPCC
  `ahb3en20`/`c2ahb3en20`, FLASH `ahb3en25`, BLE `c2apb3en0`.

### `st.pwr`

Map: RM0434 §5.6 and Table 33, `0x8c` bytes (through `EXTSCR`) at
`0x5800_0400`. The L4's logic at the L4's offsets, plus:

| firmware writes | and waits for | model |
| --- | --- | --- |
| `CR1.VOS[10:9]` | `SR2.VOSF` (10) clear | set on a change, clear after `ready-delay` |
| `CR1.LPR` (14) | `SR2.REGLPF` (9) | follows `LPR` after `ready-delay` |
| `CR5.SMPSEN` (15) | `SR2.SMPSF` (1) / `SMPSBF` (0) | `SMPSF` = `SMPSEN`, `SMPSBF` = its complement, after `ready-delay`; the bit itself drives the new **`smpsen`** output to `rcc.smpsen` |
| `CR1.DBP` (8) | read-back (the WB RCC HAL polls it) | drives `dbp` |
| `CR4.C2BOOT` (15) | — | drives the new **`c2boot`** output |

`c2boot` is high exactly while `CR4.C2BOOT` reads one. RM0434 §5.3: CPU2 "boots
only once the CPU1 has set the C2BOOT bit", and the bit is consulted again at a
Stop/Standby exit; nothing stops a running CPU2 when it is cleared (CPU1 clears
it routinely before CSTOP). So the CPU2 model takes the **rising edge** as its
release and ignores a fall; the register reads back what was written. A reset
clears the bit and the level. `SCR` clears `SR1` (bits 0–4,
7–14) and reads zero; `EXTSCR`'s `C1CSSF`/`C2CSSF`/`CCRPF` clear the CPU1/CPU2
stop-standby flags and `CRPF`. `CR2`, `CR3`, `CR4`'s other bits, `CR5`'s
trims, the pulls (A–E, H) and CPU2's `C2CR1`/`C2CR3` are storage. Reset
values are RM0434's (`CR1` `0x200`, `CR3` = `C2CR3` = `0x8000`, `CR5`
`0x427X` with the factory trim as 0) except `SR2`, which resets to `SMPSBF`
(bypass): §5.1 says the SMPS is in Bypass mode after a POR and `SMPSEN`
resets clear, where §5.6.6 gives `0x2` (`SMPSF`). `EXTSCR.C2DS` reads 0
(it would read 1 while CPU2 is held, which is the CPU2 model's state). The radio and CPU2 event flags have
no source. A WB's PWR has no `PWREN`: no `enable`/`reset` wire.

## Implementation notes

- **Ready bits are time, and the scheduler owns time.** Both devices are
  lazily advanced (`Device::is_lazy`): they hold their own tick in their own
  clock domain, and the guest access that polls the flag is what catches them
  up. `ready-delay` is a count of *those* ticks, so a board writes `clock = hse`
  on the object and the delay is in crystal periods. Neither device sleeps and
  neither reads the host clock.
- **The ready-bit delay is deliberately short** (16 ticks for the RCC, 8 for
  the PWR). A real crystal takes milliseconds; nothing observable depends on
  which it is except how much *virtual* time a startup spends, and a board that
  wants the datasheet figure writes the property.
- **`SWS` is what the tree is computed from, not `SW`.** They differ for one
  tick after an accepted switch, and that is the difference between "firmware
  asked" and "the hardware did it".
- **A `SW` write naming a source that is not ready is dropped**, field and all,
  so `SWS` never moves. Firmware that polls `xxxRDY` first — every vendor
  sequence — never notices.
- **`VOSRDY` and `VOSF` have opposite polarity.** An F4 sets `CSR.VOSRDY` when
  the regulator arrives; an L4 sets `SR2.VOSF` while it is *changing* and
  clears it on arrival. A model that averaged the two would hang one family.
- The backup domain survives `ResetKind::Warm` and not `ResetKind::Cold`,
  which is what "battery-backed" means; the `CSR` reset flags go with it.

## Open

- **The LSE is still told twice**: once as the `osc` a machine file declares
  and once as the `lse` property. The HSE no longer is — with no `hse`
  property the controller takes it from its own clock domain, the `osc` it is
  clocked from, and the STM32 machine files take it as one parameter,
  `hse-hz` (rsemu#238). Both are checked at bind: a driven `sysclk` (or
  `rtcclk`) whose parent domain does not run at the `hse` (or `lse`) it is
  rated against is a build error, not a silently scaled PLL.
- **No board in `machines/` names a clock output yet**, so on every shipped
  board the rates are still fixed at what the machine file declares and only
  the published [`Clocks`] table moves. Rewriting one is a behavioural change:
  a part comes out of reset on its internal RC, so a board that hands `SYSCLK`
  to `st.rcc` runs at 16 MHz until its firmware configures the PLL.
- **An output of zero does not stop its domain.** `SWS` naming a source that is
  not running leaves the domain at the rate it had; gating belongs with the
  peripheral clock-enable half of the problem.
- **A rating is measured against the domain's parent**, so a controller cannot
  say *which* crystal an output came from: a board with one high-speed
  oscillator models HSI and the PLL as exact ratios of HSE. The rate a guest
  measures is exact; the independence of the two cans is not modelled.
- **U5 enable registers reset to zero**, as do its `*SMENR`; RM0456 has some
  SRAM and flash-interface clocks on out of reset. `CCIPR1`…`CCIPR3`, PLL2/3,
  MSIK, HSI48 and SHSI answer their ready bits and drive nothing, and the U5's
  `SECCFGR`/`PRIVCFGR` are storage (TrustZone off).
- The F4 `*LPENR` and L4 `*SMENR` low-power gate registers reset to zero rather
  than to the manual's "every implemented peripheral enabled" constants, which
  were not to hand to check. Nothing in a startup path reads them.
- **The clock security system raises nothing.** `CSSON` is stored and a failing
  HSE is not modelled, so `CSSF` — and the NMI it takes on the part — is the
  one interrupt source here that no path sets. The eight ready flags are live.
- **No shipped board wires a gate pin.** The classes have `enable` and `reset`;
  `machines/stm32f407.machine` draws neither, so on that board every peripheral
  is clocked from the first instruction as it was before. Wiring it is a
  behavioural change that belongs in its own commit: the part's peripherals
  come out of reset gated, so the board's nine hand-assembled test programs and
  the demo firmware `rsemu run stm32f407` ships would each have to enable their
  own clocks first, exactly as vendor firmware does.
  `machines/tests/stm32f4-gated.machine` is the board that does wire them.
