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
| `machines/stm32c011-chip.machine` | the same chip as `template stm32c011(...)`, for a board that carries it beside another one; `catalog::templates()` ships it, so `include "stm32c011-chip.machine"` resolves with no filesystem, and `catalog::template("stm32c011")` returns its text |

## Sources

* ST **RM0490** Rev 6, the STM32C0 reference manual — every register, reset
  value and table cited in the device modules.
* ST **DS13866** Rev 5, the STM32C011x4/x6 datasheet — memory sizes and the
  package.
* ST's CMSIS device header **`stm32c011xx.h`** (cmsis-device-c0 v1.4.1,
  Apache-2.0) — every base address, every `_Pos`, and `IRQn_Type`, which is
  where each `cpu.irqN` comes from.
* ST **AN4221** Rev 16 (the I2C bootloader protocol) and **AN2606** Rev 71
  §5 (the C011's bootloader: entry, address, version) for `st.sysboot`; ST
  **DS13866** Table 42 for how long its flash writes and erases take.
* The ARMv6-M Architecture Reference Manual (DDI 0419E) and the Cortex-M0+
  TRM for the core.

No emulator source of any licence was consulted (`ROADMAP.md` §1).

## What is at each address

| Base | Block | Class | Notes |
| --- | --- | --- | --- |
| `0x0000_0000` | boot alias | `st.syscfg` `boot` | follows `SYSCFG_CFGR1.MEM_MODE`: 00 and 10 main flash, 01 system memory, 11 SRAM; out of reset, what `sysboot` decided |
| `0x0800_0000` | flash | `st.flash` `c0` | 2 KiB pages, double-word programming, `CFGBSY`, CPU mass erase |
| `0x1FFF_0000` | system memory | `st.sysboot` | 6 KiB: the I2C bootloader, as a behavioural model; bootloader ID 0x51 at `0x1FFF_17FE` |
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

Everything at `APBPERIPH_BASE` (`0x4000_0000`–`0x4001_FFFF`: the timers,
the watchdogs, the USARTs, I2C1, PWR, SYSCFG, SPI1 and DBGMCU) sits behind
the AHB-to-APB bridge (RM0490 §2.1, Figure 1), an `amba.apb-bridge` on
`pclk` (`{ bridge = "apb" }`). An access holds the core for the APB
transfer, two `PCLK` cycles from the first `PCLK` edge after it (ARM IHI
0024 §3). The Cortex-M0+ has no write buffer, so a store waits for its
transfer as a load does (`posted-writes = false`) — where an M3/M4 board's
bridge posts it. Firmware that waits for SPI1's `FTLVL == 00` and then
raises a chip select relies on that time for the last byte to finish
shifting out (rsemu#217). RCC, EXTI, the flash interface and CRC are on the
AHB and the GPIO ports on the IOPORT bus; they are not bridged.

## The system bootloader

ST's system memory at `0x1FFF_0000` holds ST's bootloader, which is ST's
code and is not here. `st.sysboot` is what it does, written from the
application notes that describe it from the outside (AN4221 for the I2C
protocol, AN2606 §5 for the C011's) — a device, not guest code.

* **Entry.** At every reset it evaluates RM0490 Table 9: `BOOT_LOCK`,
  `nBOOT_SEL`, `nBOOT0`, `nBOOT1`, the BOOT0 pin (the `boot0` argument, or a
  wire to `sysboot.boot0`) and, for a part booting from main flash,
  `FLASH_ACR.EMPTY` — the empty check that sends a **blank part** to the
  bootloader. The flash runs that check only at option-byte loading — a
  power-on reset or `OBL_LAUNCH` — and a system reset (NRST, `SYSRESETREQ`)
  keeps whatever software last wrote to `EMPTY` (RM0490 §3.1.4, §4.7.1), so
  an application that sets it and resets comes back up in the bootloader.
  It drives the answer onto `syscfg.mem-mode0`/`mem-mode1`, which
  is `CFGR1.MEM_MODE`'s reset value. With system memory at zero the core
  boots into two instructions of this crate's own (`WFI; B .-4`) and idles;
  an application that jumps into system memory starts the bootloader the
  same way.
* **The protocol.** AN4221 on I2C1's bus at 0x64 (AN2606 Table 11),
  protocol V1.1: Get, Get Version, Get ID (0x443), Read Memory, Go, Write
  Memory and Erase — pages, or `0xFFFF` for the mass erase — with the
  No-Stretch forms of Write and Erase. Write and erase take DS13866's
  typical times on a 1 MHz clock of their own (85 µs a double word, 22 ms a
  page, 22.1 ms the mass erase): a No-Stretch command answers `BUSY` (0x76)
  until then, a regular one stretches SCL. The flash is programmed through
  `st.flash`'s own store and rules. Get answers V1.1's seventeen codes
  (N = 0x11, AN4221 §2.1; V1.1 per AN2606 Table 3) — not V1.2's `0xA1`,
  which the C071 has and the C011 does not. Every ACK and data frame is
  its own read transaction (AN4221 §2, Note): a host that reads past a
  frame's end gets `0xFF`, and the next frame waits for its next read.
* **Exit.** Go checks the address, ACKs, and once the host has read the
  ACK resets the core with the application's stack pointer and reset vector
  in system memory's first two words for that one reset. The core starts the
  application; `MEM_MODE` stays 01 and `VTOR` 0, as AN4221 §2.5 says, so an
  application that takes interrupts sets `VTOR` itself.

`tests/stm32c0_board.rs` has the other chip of the pair be the host: it
mass-erases a blank copro, writes a two-block image (block 0 last), reads it
back, sends Go, and the copro blinks PA5.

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
* **NRST** is `rcc.nrst`, active low: a board that drives the pad writes
  `wire main.gpioe.p6 -> copro.rcc.nrst { pull = "up" }`. Its falling edge
  sets `PINRSTF` and resets that chip — core and peripherals, every device
  under `copro.`, warm, as RM0490 §6.1.2 describes the pin — and nothing
  outside it, whatever `system-reset` says; while it stays low `rcc.hold`
  holds the core, which boots from its vectors when the pad rises. Undriven
  it is pulled up and does nothing, which is the catalog board.
* The `include` resolves through `catalog::ShippedIncludes`, the loader
  `rsemu::machine::build` uses, in any build with `machine-stm32c011`; a
  board with a loader of its own can hand it `catalog::template("stm32c011")`.

`st.rcc`'s clock outputs take a link (`sysclk = sysclk`) as well as a quoted
name: a quoted name is a plain string and would name the machine-level
object, where a bare one resolves inside the instance first.

`machines/tests/stm32c011-pair.machine` is the worked example and
`tests/stm32c0_board.rs` runs it: a master on `main` writes four bytes to a
slave on `copro`, whose firmware keeps them, and reads four back, which that
firmware sends inverted. Building it found a defect in `st.i2c-v2` — a slave
transmitter held SCL after the master's final NACK, so a read between two of
these blocks never ended — which is fixed.

## Beside a different chip, sharing a panel

`machines/tests/stm32l4s5-gpu.machine` is the Coldcard Q's arrangement
(rsemu#184): an STM32L4S5 main MCU with this chip as its display
co-processor, one machine, one scheduler. The main chip is the base board
and the C011 an instance:

```text
include "stm32l4s5.machine"
include "stm32c011-chip.machine"

machine "stm32l4s5-gpu" extends "stm32l4s5" {
  instance gpu = stm32c011(
    firmware = "gpu-firmware", i2c1-bus = "gpu-i2c", spi1-bus = "gpu-spi1",
    spi1-link = "wired", system-reset = false, …
  )
  object gpui2c "i2c.bridge" { clock = gpu.blclk, bus = "gpu-i2c" }
  wire gpiob.p6 -> gpui2c.scl { pull = "up" }
  wire gpui2c.scl -> gpiob.in6
  …
  wire gpioa.p5     -> lcd.sck { pull = "down" }
  wire gpu.gpioa.p5 -> lcd.sck
  …
}
```

* **I2C, bit-banged.** The main chip drives PB6/PB7 as open-drain GPIO, not
  through an I2C block. `i2c.bridge` is the C011's two pads on those nets: it
  forwards what the host clocks onto them to `gpu-i2c`, where the bootloader
  answers at 0x64 and I2C1's slave face at its own address, and turns a
  stretching bus into SCL held low (`docs/buses/low-speed.md`).
* **One panel, two masters.** `spi1-link = "wired"` (default
  `"transactional"`) puts SPI1 on its `sck`/`mosi`/`nss` pins, which the board
  takes through the GPIO alternate-function inputs. Each panel line is one
  resolved net with both chips' pads on it: a pad in input mode is not
  driving, so the panel follows whichever chip drives, and two pads fighting
  is counted on the net (`Wire::contention`) and resolves as the wire does —
  nothing panics. Who drives is the firmware's protocol, here the Q's
  `G_CTRL`/`G_BUSY` pair on two more nets.
* `tests/stm32l4s5_gpu_board.rs` runs it: the main chip installs the C011's
  firmware through the bootloader over the bit-banged bus (Get ID, the
  bootloader ID, the mass erase, two blocks, a page read back, Go), both chips
  draw on the ST7789 in turn with the frame hashed after each, and a snapshot
  between the two owners resumes into the same state.

The C011's reset line (`G_RESET`) is not wired on that board: a reset cause on
the L4S5 resets the machine, the C011 included. A board that wires it takes
the main chip's pin to `gpu.rcc.nrst` with a pull-up, as above.

## Known deviations

* The bootloader's protection commands (Write Protect/Unprotect, Readout
  Protect/Unprotect) answer NACK, as does a Write Memory into the option
  bytes; under `RDP` level 1 only Get, Get Version and Get ID are taken.
  What the ROM drives for a read past a frame's end is not documented; the
  model returns `0xFF`.
  USART1, AN2606's 2-second I2C timeout and its system reset are not
  modelled, and the bootloader never reconfigures RCC, I2C1 or the GPIOs —
  it answers the bus itself — so an application finds them at their reset
  values, which on the part is what the bootloader restores before Go.
* With `system-reset = false` a core-only reset does not re-evaluate the
  boot configuration: `MEM_MODE` and the bootloader keep the state they had.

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
