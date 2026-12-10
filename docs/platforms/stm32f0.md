# STM32F042: `stm32f042`, and the chip as a template

An **STM32F042K6**: a Cortex-M0 at up to 48 MHz, 32 KiB of flash, 6 KiB of
SRAM, and a crystal-less USB full-speed device whose HSI48 the CRS trims from
the host's SOF. It is the "MCU" of the Ledger Nano S, where it owns USB, the
screen and the buttons and talks to an ST31H320 secure element over ISO 7816
on USART1 in Smartcard mode.

```
rsemu run stm32f042 --media firmware=app.bin
```

| File | What it is |
| --- | --- |
| `machines/stm32f042-chip.machine` | the chip as `template stm32f042(...)`, for a board that carries it beside another one; `catalog::templates()` ships it, so `include "stm32f042-chip.machine"` resolves with no filesystem |
| `machines/stm32f042.machine` | the catalog board: the template on its own, with `system-reset = true` |

## Sources

* ST **RM0091** Rev 10, the STM32F0x1/x2/x8 reference manual — the memory
  map, every register file and reset value, the reset circuit (§6.1.2), the
  device electronic signature (§33).
* ST's CMSIS device header **`stm32f042x6.h`** (Apache-2.0) — every base
  address and `IRQn_Type`, which is where each `cpu.irqN` comes from.
* The ARMv6-M Architecture Reference Manual (DDI 0419E) for the core.

No emulator source of any licence was consulted (`ROADMAP.md` §1). The two
F0-only classes were first written for the ledger_nanos_emu project (MIT,
ours) from the same manual.

## Template arguments

| Argument | Default | What it is |
| --- | --- | --- |
| `firmware` | `"firmware"` | the media slot the flash image comes from |
| `console` | `"console"` | USART2's character port |
| `usart1-link` | `"iso7816"` | the uart link USART1 is on, end `a` |
| `usb-bus` | `"usb"` | the named USB bus the USB device plugs into |
| `spi1-bus` | `"spi1"` | the named SPI bus SPI1 drives |
| `spi1-link` | `"transactional"` | SPI1 on `spi1-bus`, or `"wired"` on its `sck`/`mosi`/`nss` pins |
| `seed` | `1` | what the 96-bit UID is drawn from |
| `system-reset` | `false` | a reset cause resets the whole machine, or (false) only this core |

## What is at each address

| Base | Block | Class | Notes |
| --- | --- | --- | --- |
| `0x0000_0000` | boot alias | `st.syscfg` `f4` | follows `CFGR1.MEM_MODE`: 00 and 10 main flash, 11 SRAM; 01 (system memory) has nothing behind it |
| `0x0800_0000` | flash | `st.flash-f0` | 1 KiB pages, half-word programming, page erase through `AR`, mass erase |
| `0x1FFF_F780` | signature | `st.devinfo` | the UID at `0x1FFF_F7AC`, `FLASH_SIZE` at `0x1FFF_F7CC` |
| `0x2000_0000` | SRAM | `ram` | 6 KiB |
| `0x4000_0000` | TIM2 | `st.tim` | 32-bit, four channels |
| `0x4000_0400` | TIM3 | `st.tim` | four channels |
| `0x4000_2000` | TIM14 | `st.tim` | one channel |
| `0x4000_3000` | IWDG | `st.iwdg` | with `WINR` |
| `0x4000_4400` | USART2 | `st.usart` `f7` | the console |
| `0x4000_5C00` | USB | `st.usbfs` | registers, and the 1 KiB packet memory at `0x4000_6000` |
| `0x4000_6C00` | CRS | `st.crs` `l4` | |
| `0x4000_7000` | PWR | `st.pwr` `f2` | `CR`/`CSR`, no `VOS` |
| `0x4001_0000` | SYSCFG | `st.syscfg` `f4` | `CFGR1.MEM_MODE` and `EXTICR1-4` at the F4's offsets |
| `0x4001_0400` | EXTI | `st.exti` `f4` | `IMR` resets to `0x0F94_0000` |
| `0x4001_3000` | SPI1 | `stm32.spi` `f7` | |
| `0x4001_3800` | USART1 | `st.usart` `f7` | on a uart link, frames timed from `BRR` on PCLK; the Smartcard echo |
| `0x4001_4400` | TIM16, TIM17 | `st.tim` | advanced, one channel |
| `0x4001_5800` | DBGMCU | `st.dbgmcu` | `DEV_ID` `0x445` |
| `0x4002_0000` | DMA1 | `st.dma` `channel` | |
| `0x4002_1000` | RCC | `st.rcc-f0` | |
| `0x4002_2000` | flash interface | `st.flash-f0` | |
| `0x4002_3000` | CRC | `st.crc` `v2` | |
| `0x4800_0000` | GPIO A, B, C, F | `st.gpio` `wb` | `BRR` at `0x28`; port A's SWD pins in alternate function |

## The clock tree

Out of reset SYSCLK is HSI, 8 MHz. `st.rcc-f0` re-rates the board's
`sysclk`, `hclk`, `pclk` and `timclk` nodes as firmware moves `SW`, `HPRE`
and `PPRE`; the PLL takes HSI/2 or a `PREDIV`'d HSI, HSE or HSI48. Every
oscillator is ready the moment it is switched on, and HSE never is, because
the board fits no crystal. The tree hangs off HSI48.

## Resets

`SYSRESETREQ` and the IWDG each latch their cause, and `PINRSTF` with it, in
`RCC_CSR` (RM0091 §6.1.2: every internal source acts through NRST), and
restart the core. With `system-reset = true` they also reset the whole
machine, warm, at the instant of the cause — the round ends at the `AIRCR`
store — so the core comes out of one reset, with the chip. A board
that carries this chip beside another leaves it false.

## Not modelled

* The ST bootloader in system memory, and the boot decision (BOOT0,
  `nBOOT1`, `BOOT_SEL`, the empty check): the part always boots main flash.
* ADC, DAC, comparators, TSC, CEC, CAN, RTC, WWDG, TIM1, I2C1: unmapped, an
  access faults.
* The option-byte area and its programming: `FLASH_OBR` reads the factory
  values, and `OPTPG`/`OPTER` change nothing.
* Flash timing: a program or erase completes at once and `BSY` never reads 1.
* No TRNG: the F042 has none.

## The Ledger Nano S pairing

`tests/stm32f042_board.rs` builds a board from both catalog templates:

```
include "stm32f042-chip.machine"
include "st31h320-chip.machine"

machine "f042-st31" {
  instance mcu = stm32f042(firmware = "mcu-flash", usart1-link = "iso7816")
  instance se  = st31h320(link = "iso7816", side = "b", ext-hz = 12000000)
  wire mcu.gpioa.p10 -> se.sec.rst-pin { pull = "down" }
}
```

The F042 drives PA10 high to release the SE's RST and sends a byte from
USART1 in Smartcard mode; the ST31, asleep in standby, wakes on it and
receives it.
