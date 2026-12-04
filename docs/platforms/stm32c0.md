# STM32C011: `stm32c011`, and the chip as a template

ST's smallest Cortex-M0+ line: an **STM32C011F6** in TSSOP20, up to 48 MHz,
32 KiB of flash (16 KiB on an F4), 6 KiB of SRAM with parity.

```
rsemu run stm32c011 --media firmware=app.bin
```

Two files, generated together by `scripts/gen-stm32c0-machines.py` from one
description so they cannot drift:

| File | What it is |
| --- | --- |
| `machines/stm32c011.machine` | the catalog board: the chip on its own, every object at the top level (`cpu`, `rcc`, `gpioa`) and every knob a `param` |
| `machines/stm32c011-chip.machine` | the same chip as `template stm32c011(...)`, for a board that carries it beside another one |

## Sources

* ST **RM0490** Rev 6, the STM32C0 reference manual — every register, reset
  value and table cited in the device modules.
* ST **DS13866** Rev 5, the STM32C011x4/x6 datasheet — memory sizes and the
  package.
* ST's CMSIS device header **`stm32c011xx.h`** (cmsis-device-c0 v1.4.1,
  Apache-2.0) — every base address, every `_Pos`, and `IRQn_Type`, which is
  where each `cpu.irqN` comes from.
* The ARMv6-M Architecture Reference Manual (DDI 0419E) and the Cortex-M0+
  TRM for the core.

No emulator source of any licence was consulted (`ROADMAP.md` §1).

## What is at each address

| Base | Block | Class | Notes |
| --- | --- | --- | --- |
| `0x0000_0000` | boot alias | `st.syscfg` `boot` | follows `SYSCFG_CFGR1.MEM_MODE`: 00 and 10 main flash, 11 SRAM; 01 (system flash) has nothing behind it |
| `0x0800_0000` | flash | `st.flash` `c0` | 2 KiB pages, double-word programming, `CFGBSY`, CPU mass erase |
| `0x1FFF_7500` | `PCKR`, `UID`, `FSIZER` | `st.devinfo` | `PKG` = 4 (TSSOP20); the UID is drawn from `seed` |
| `0x2000_0000` | SRAM | `ram` | 6 KiB; parity is not modelled |
| `0x4000_0400` | TIM3 | `st.tim` `c0` | four channels |
| `0x4000_2000` | TIM14 | `st.tim` `c0` | one channel |
| `0x4000_2C00` | WWDG | `st.wwdg` | `WDGTB` at 13:11 |
| `0x4000_3000` | IWDG | `st.iwdg` | with `WINR` |
| `0x4000_4400` | USART2 | `st.usart` `u5` | the console |
| `0x4000_5400` | I2C1 | `st.i2c-v2` | transactional, on the bus `i2c1-bus` names |
| `0x4000_7000` | PWR | `st.pwr` `c0` | no voltage scaling, no `DBP` |
| `0x4001_0000` | SYSCFG | `st.syscfg` `c0` | `CFGR1`, `CFGR2`, `CFGR3`; `ITLINEx` read zero |
| `0x4001_2C00` | TIM1 | `st.tim` `c0` | advanced, four channels |
| `0x4001_3000` | SPI1 | `stm32.spi` `f7` | transactional, on the bus `spi1-bus` names |
| `0x4001_3800` | USART1 | `st.usart` `u5` | FIFO and `PRESC` |
| `0x4001_4400`, `0x4001_4800` | TIM16, TIM17 | `st.tim` `c0` | one channel, `RCR` and `BDTR` |
| `0x4001_5800` | DBG | `st.dbgmcu` `f4` | `DEV_ID` 0x443 |
| `0x4002_1000` | RCC | `st.rcc` `c0` | HSI48 ÷ `HSIDIV`, no PLL |
| `0x4002_1800` | EXTI | `st.exti` `u5` | the U5's map, which is the C0's: `RPR1`/`FPR1`, `EXTICR` at 0x60, `IMR1` at 0x80 |
| `0x4002_2000` | FLASH interface | `st.flash` `c0` | |
| `0x4002_3000` | CRC | `st.crc` `u5` | 32-bit `IDR` |
| `0x5000_0000`… | GPIOA, B, C, F | `st.gpio` `wb` | the register file through `BRR`; RM0490 §8.5's reset values |

**Not placed:** the ADC, the RTC and TAMP, DMA1 and DMAMUX, and the
kernel-clock selections in `RCC_CCIPR`. Their addresses are unmapped and an
access faults.

## The clock tree

The board's root oscillator is the 48 MHz RC, `osc hsi48`; there is no
crystal (a C011 can take an HSE on PC14/PC15, and this board does not fit
one — `hse = 0`, so `HSEON` never brings `HSERDY`). Out of reset `HSIDIV` is
÷4 and `SYSCLK` is 12 MHz. `st.rcc` re-rates `sysclk`, `hclk`, `pclk` and
`timclk` as firmware moves `HSIDIV`, `HPRE` and the one APB prescaler
`PPRE`; the timers count `PCLK` doubled when `PPRE` divides.

## The system bootloader

ST's system memory at `0x1FFF_0000` holds ST's bootloader, which is ST's
code and is not available. `MEM_MODE` = 01 therefore has nothing behind it,
and a firmware update is whatever the application programs through the
flash interface — the `c0` variant models that interface's whole program
and erase path, including the key sequences and their bus errors.

## Two chips on one board

rsemu puts two chips on one board as **one machine with two of everything**,
the shape `machines/tests/heterogeneous.machine` set down: two clock roots,
two address spaces, two cores, and whatever the chips share named rather than
mapped. The template is what makes the C011 a part another board can carry:

```text
include "stm32c011-chip.machine"

machine "two-chips" {
  instance main  = stm32c011(firmware = "main",  i2c1-bus = "board-i2c", system-reset = false, …)
  instance copro = stm32c011(firmware = "copro", i2c1-bus = "board-i2c", system-reset = false, …)
}
```

* Every declaration of an instance is namespaced: `copro.cpu`, `copro.mem`,
  `copro.hsi48`. Each instance has its own `hsi48`, so the two chips are two
  independent oscillators ordered against each other on the cross-tree
  timeline, and each RCC re-rates only its own tree.
* The I2C and SPI buses are rendezvous by name. Giving both instances the
  same `i2c1-bus` puts both I2C1 blocks on one bus: either may be the master,
  and the other answers on its own address through its slave face. A board
  that puts the C011 next to a different chip names that chip's bus the same
  way.
* Every other port takes an argument per instance — `firmware`, `console`,
  `usart1-port`, `spi1-bus` — so that nothing meets by accident.
* `system-reset = false` keeps a reset on its chip. With `true` (the catalog
  board's default) a watchdog, `SYSRESETREQ` or `OBL_LAUNCH` resets the whole
  machine, which for a one-chip board is the whole chip and for a two-chip
  board would be both chips. With `false` the cause resets that chip's core
  through a `wire.or`, its peripherals keep their state, and `RCC_CSR2`
  records the cause either way. That is a known deviation from the part.
* The `include` needs a loader: `rsemu::machine::build_with_includes` with a
  `MemoryLoader` holding `stm32c011-chip.machine`, or a filesystem one.

`st.rcc`'s clock outputs take a link (`sysclk = sysclk`) as well as a quoted
name: a quoted name is a plain string and would name the machine-level
object, where a bare one resolves inside the instance first.

`machines/tests/stm32c011-pair.machine` is the worked example and
`tests/stm32c0_board.rs` runs it: a master on `main` writes four bytes to a
slave on `copro`, whose firmware keeps them, and reads four back, which that
firmware sends inverted. Building it found a defect in `st.i2c-v2` — a slave
transmitter held SCL after the master's final NACK, so a read between two of
these blocks never ended — which is fixed.

## Known deviations

* `DBG_IDCODE[15:12]` reads 0, where RM0490 says 0b0110; the freeze bits are
  the F4's, which agree with the C0's for the two watchdogs and TIM3 and not
  for TIM1, TIM14, TIM16 and TIM17.
* `SYSCFG_ITLINEx` read zero; `PA11_RMP`/`PA12_RMP` and `CFGR3`'s pin
  multiplexing are storage — which GPIO reaches a package pin is the board's
  wiring here.
* The flash's securable area (`SECR.SEC_SIZE`, `CR.SEC_PROT`) is storage.
* `EXTI_IMR1`'s direct-line bits read as ones however they are written; on
  the part they are read-write with a reset value of one. Nothing drives a
  direct line on this board.
* The core is the shared v6-M model, which charges a Cortex-M0's cycle
  counts; the M0+'s two-stage pipeline is not modelled
  (`src/cpu/arm/v7m/v6m.rs`).
