//! The STM32 system configuration controller.
//!
//! One class, `st.syscfg`. Most of it is a handful of latches nobody looks at
//! twice; the part that matters is `EXTICR1`…`EXTICR4`, the **pin multiplexer
//! in front of [`st.exti`](super::exti)**. EXTI line *n* is not wired to a
//! port: it is wired to whichever port's pin *n* these four registers select,
//! and a driver that enables an interrupt without writing them gets an
//! interrupt from the wrong pin — which is the single most common way an
//! STM32 button handler is wrong on real hardware.
//!
//! # The registers
//!
//! Written from three manuals, because ST changed the block between families
//! and `variant` selects which (RM0090 §9.2 for `"f4"`, RM0351 §9.2 for
//! `"l4"`, RM0434 §11.2 for `"wb"`):
//!
//! | Offset | `"f4"` | `"l4"` | `"wb"` |
//! | --- | --- | --- | --- |
//! | `0x00` | `MEMRMP` | `MEMRMP` | `MEMRMP` |
//! | `0x04` | `PMC` | `CFGR1` | `CFGR1` |
//! | `0x08`–`0x14` | `EXTICR1`–`EXTICR4` | `EXTICR1`–`EXTICR4` | `EXTICR1`–`EXTICR4` |
//! | `0x18` | — | `SCSR` | `SCSR` |
//! | `0x1c` | — | `CFGR2` | `CFGR2` |
//! | `0x20` | `CMPCR` | `SWPR` | `SWPR1` |
//! | `0x24` | — | `SKR` | `SKR` |
//! | `0x28` | — | `SWPR2` | `SWPR2` |
//! | `0x30`/`0x34` | — | — | `VREFBUF_CSR`/`VREFBUF_CCR` |
//! | `0x100`–`0x10c` | — | — | `IMR1`, `IMR2`, `C2IMR1`, `C2IMR2` |
//! | `0x110` | — | — | `SIPCR` |
//!
//! # The WB
//!
//! The STM32WB55/WB35 block (RM0434 §11; `SYSCFG_TypeDef` in ST CMSIS
//! `stm32wb55xx.h`, Apache-2.0) is the L4's with a second CPU's worth of
//! registers on top. What `variant = "wb"` changes:
//!
//! * **`EXTICR` fields are three bits** (`EXTI0[2:0]`…), so bit 3 of each
//!   nibble reads zero; field `7` is port **H** and `5`/`6` are reserved — a
//!   board gives `ports = 8` and simply wires no `pf`/`pg` pins, so those
//!   encodings select nothing.
//! * `MEMRMP.MEM_MODE` is three bits and alone (no `FB_MODE`); `CFGR1`
//!   resets to `0x7C00_0001` (`FPU_IE[4:0]` set) and has no firewall bit —
//!   bit 0 is reserved and reads one, and `fwdis` is refused.
//! * **`SCSR`**: `SRAM2ER` can only be set "after the correct key sequence is
//!   written in the SYSCFG_SKR register" (`0xCA`, then `0x53`; a wrong key
//!   "reactivates the write protection"). The erase completes at once and,
//!   as on the L4, erases nothing — SRAM2 belongs to another object — so
//!   `SRAM2BSY` always reads zero. `C2RFD` (bit 31) is set-only until a reset.
//! * **The interrupt pre-masks.** `IMR1`/`IMR2` mask peripheral interrupts
//!   on their way to CPU1, `C2IMR1`/`C2IMR2` to CPU2 (RM0434 §11.2.12–15, and
//!   Table 72's "(C1IMR1\[25:21\])" annotations). They are **stored, not
//!   enforced**: every interrupt in this tree wires straight to its NVIC. A
//!   reset value of zero is "forwarded", which is what such a board does.
//! * **`SIPCR`** "can only be written by the CPU2. A write access from the
//!   CPU1 is ignored and a bus error is generated" (§11.2.16): this model is
//!   CPU1's view, so a write is a bus error and the register reads zero.
//! * **VREFBUF lives in this window** — `VREFBUF_BASE` is `SYSCFG_BASE +
//!   0x30` in `stm32wb55xx.h` — so its two registers are decoded here rather
//!   than overlapping a second device's map: `CSR` (`ENVR`, `HIZ` reset one,
//!   `VRS`, and `VRR`, which reads as `ENVR` because there is no settling time
//!   to wait out) and `CCR.TRIM[5:0]` (the factory trim is not modelled;
//!   it resets to zero). RM0434 §20.5.
//!
//! `EXTICR{k}` holds four four-bit fields, one per line, each naming a port:
//! `0` is A, `1` is B, and so on up to `ports - 1`. A field naming a port the
//! package does not have selects nothing and the line stays low, which is what
//! the die does with a pin that was never bonded.
//!
//! # How a pin reaches a line
//!
//! ```text
//! wire gpioa.p0     -> syscfg.pa0     # every port that may drive line 0
//! wire gpiob.p0     -> syscfg.pb0
//! wire syscfg.exti0 -> exti.line0     # whichever of them EXTICR1 selected
//! ```
//!
//! The mux is here rather than in `st.exti` because `EXTICR` is a `SYSCFG`
//! register: the selection is this block's state, it is what a snapshot has to
//! carry, and EXTI's own input is then one plain level per line whether that
//! line is a GPIO or the RTC alarm.
//!
//! Writing `EXTICR` **republishes** the newly selected port's level straight
//! away, so a firmware that points a line at a pin already sitting high
//! produces a rising edge on that line if it was low before. That is what the
//! hardware does and it is worth knowing: the classic symptom is one spurious
//! interrupt immediately after `HAL_GPIO_Init`.
//!
//! # The C0
//!
//! `variant = "c0"` is RM0490 Rev 6 §9 (`SYSCFG_TypeDef` in ST CMSIS
//! `stm32c011xx.h`, Apache-2.0). ST folded `MEMRMP` into `CFGR1`:
//!
//! | Offset | Register | Here |
//! | --- | --- | --- |
//! | `0x00` | `CFGR1` | `MEM_MODE[1:0]` drives the boot alias as `MEMRMP` does elsewhere; `PA11_RMP`/`PA12_RMP`, `IR_POL`/`IR_MOD` and the Fm+ bits are storage |
//! | `0x18` | `CFGR2` | `LOCKUP_LOCK`, storage |
//! | `0x3c` | `CFGR3` | the `PINMUXx` selections of pins shared between GPIOs, storage |
//! | `0x80`–`0xfc` | `ITLINE0`–`ITLINE31` | read zero |
//!
//! `MEM_MODE` is `00` main flash, `01` system flash, `10` main flash again and
//! `11` SRAM (RM0490 §9.1.1), so a board writes four `boot-sources`. Its
//! reset value is "the memory mode selected by the actual boot mode
//! configuration" — BOOT0, three option bits, `BOOT_LOCK` and the flash's
//! empty check (RM0490 Table 9) — which a board's boot decoder (`st.sysboot`)
//! works out and drives onto the inputs `mem-mode0` and `mem-mode1`. Wired,
//! they replace `memrmp-reset`'s low two bits at every reset, and only then. There is
//! **no `EXTICR`** here: the C0's port mux is in `st.exti`, as on a U5. The
//! `ITLINEx` words are the interrupt-line status a C0 offers for its shared
//! vectors; nothing in this tree reads them and computing them would mean
//! this block watching every peripheral's request, so they read zero — a
//! handler that dispatches on them sees no source and should poll the
//! peripherals instead. `PA11_RMP`/`PA12_RMP` and `CFGR3` change which GPIO
//! reaches a package pin, which on this model is the board's wiring.
//!
//! # The H7
//!
//! `variant = "h7"` is RM0433 Rev 9 §12 (`SYSCFG_TypeDef` in ST CMSIS
//! `stm32h743xx.h`, Apache-2.0), the STM32H742/H743/H753's block at
//! `0x5800_0400`. It has no `MEMRMP`: the boot address is `BOOT_ADD0`/
//! `BOOT_ADD1` in the flash's option bytes, so `+0x00` is reserved and there
//! is no `boot` alias.
//!
//! | Offset | Register | Here |
//! | --- | --- | --- |
//! | `0x04` | `PMCR` | the fast-mode-plus drives, `BOOSTEN`, `EPIS_SEL`, the analog switches: storage |
//! | `0x08`–`0x14` | `EXTICR1`–`EXTICR4` | the F4's four-bit fields, A–K |
//! | `0x18` | `CFGR` | the ECC-error lock bits, **set-only** ("cleared only by a system reset", §12.3.6) |
//! | `0x20` | `CCCSR` | `EN`, `CS`, `HSLV`; `READY` reads as `EN` — no settling time and no check of the CSI the cell needs |
//! | `0x24` | `CCVR` | reads zero: the cell's own code is not computed |
//! | `0x28` | `CCCR` | `PCC`/`NCC`, storage |
//! | `0x2c` | `PWRCR` | `ODEN`, storage — the over-drive that takes VCORE to VOS0 is not modelled by `st.pwr` |
//! | `0x124` | `PKGR` | the `package` property (0 LQFP100, 2 TQFP144, …) |
//! | `0x300`–`0x344` | `UR0`–`UR17` | the factory option bytes: `RDP` 0xAA and `BKS` in `UR0`, `BOOT_ADD0` 0x0800 in `UR2`, `BOOT_ADD1` 0x1FF0 in `UR3`, the rest zero |
//!
//! The `UR` words are fixed: they mirror option bytes `st.flash-h7` holds,
//! and a guest that reprograms those sees the change there, not here.
//!
//! A dual-core H7 (STM32H745/747/755/757, RM0399 §13) has the same block and
//! a boot address per core, so `cores = 2` changes three mirrors to RM0399
//! Table 20's factory values: `UR1` carries `BCM4` (bit 0) and `BCM7` (16),
//! both set; `UR3`'s high half is `BCM4_ADD0` = `0x0810` beside `BCM7_ADD1`;
//! `UR4`'s low half is `BCM4_ADD1` = `0x1000` (`SYSCFG_UR1_BCM4_Pos` …
//! `SYSCFG_UR4_BCM4_ADD1_Pos` in `stm32h747xx.h`). `boot-cm4 = false`
//! clears `BCM4`, to agree with an `st.flash-h7` given the same.
//!
//! # `MEMRMP`, and why the boot alias is a window rather than a mapping
//!
//! `MEMRMP.MEM_MODE` picks what answers at address zero: the main flash, the
//! system bootloader, an external memory, or SRAM. A board that wants that to
//! work gives this object the space it lives in and the address of each
//! encoding's memory, and maps the block's **`boot` region** where the alias
//! belongs:
//!
//! ```text
//! object syscfg "st.syscfg" {
//!   space        = mem
//!   boot-size    = 1M
//!   boot-sources = [ 0x08000000, 0, 0, 0x20000000 ]   # index = MEM_MODE
//! }
//! map mem 0 size 1M = syscfg.boot
//! ```
//!
//! The `boot` region is a **decoder, not a mapping**: an access to it is
//! forwarded to `boot-sources[MEM_MODE]` plus the offset. That is deliberate
//! and it is not the obvious implementation, which would be to retopologise the
//! space from the `MEMRMP` write handler. It cannot be: that write arrives
//! *through* the space, so the topology lock is already held for reading on
//! this very thread, and [`AddressSpace::topology`] would deadlock against it
//! while [`AddressSpace::try_topology`] can only ever fail. The documented
//! alternative — a [`Deferred`](crate::core::device::Deferred) action — is
//! drained after a scheduler *event*, a whole quantum after the `LDR` that the
//! remap was supposed to redirect. A decoder has neither problem, and it is
//! also what the die is: the alias at zero is address decoding, not a second
//! copy of the flash.
//!
//! The sources are resolved once, at bind, into a private space of their own,
//! so a later retopology of the machine's map is not seen through the alias.
//! Nothing on an STM32 retopologises anything, and the alternative was to hold
//! a foreign space's read guard inside an MMIO handler.
//!
//! An encoding whose entry is `0` has no memory behind it — the F407 has
//! neither a system bootloader image nor an FSMC here — and reads back as a
//! bus fault, which is what an unmapped alias does. A board that gives no
//! `boot-sources` at all publishes no `boot` region and `MEMRMP` is then a
//! latch, as it was.
//!
//! # The clock
//!
//! Two *inputs* arrive from the reset and clock controller — `enable`, which
//! is `RCC_APB2ENR.SYSCFGEN`, bit 14 (RM0090 §7.3.14), and `reset`, which is
//! `RCC_APB2RSTR.SYSCFGRST`, the same bit of the APB2 peripheral reset
//! register. A board draws them or it does not; an undrawn `enable` leaves the
//! block clocked. [`gate`] has the rules. Forgetting the
//! `SYSCFGEN` write is the classic EXTI bug — `EXTICR` will not take a value,
//! so every line stays pointed at port A — and with the wire drawn a board
//! reproduces it exactly.
//!
//! Two things here are deliberately **not** gated.
//!
//! * The **boot alias** (`BootAlias`) is an address decoder the core fetches
//!   through, not a register. The alias at zero answers the reset vector fetch
//!   — before any software has enabled any clock — so a window that went dead
//!   without `SYSCFGEN` would make a machine unable to start at all. What
//!   *does* stop is moving it: `MEMRMP` is a register, so a gated block drops
//!   the write and the window stays where the BOOT pins left it.
//! * A **pin level arriving** on `p{x}{n}` still crosses the mux to its EXTI
//!   line. The selection cannot change while the gate is shut, since `EXTICR`
//!   is one of the registers that has gone deaf, so the mux is a frozen piece
//!   of combinational routing between two devices that have clocks of their
//!   own. Dropping the level instead would leave this block's record of what
//!   the ports are driving quietly wrong, with nothing to re-announce it when
//!   the clock returned — the same reason [`Device::reset`] keeps those levels
//!   rather than inventing low ones for them.
//!
//! # What is here and not modelled
//!
//! * **`SCSR`'s SRAM2 erase completes instantly and erases nothing**, because
//!   the RAM belongs to another object. `SRAM2BSY` therefore always reads zero
//!   and a polling loop finishes.
//! * **`SWPR`/`SWPR2`/`SKR` latch but do not protect.** The bits are set-only
//!   as the manual says and survive into a snapshot; no write to SRAM2 is
//!   refused because of them.
//!
//! # Sources
//!
//! ST **RM0090** rev 21 §9 "System configuration controller (SYSCFG)", ST
//! **RM0351** rev 9 §9 for the L4 block, and ST **RM0434** rev 16 §11 and §20
//! with ST CMSIS `stm32wb55xx.h` v1.12.4 (Apache-2.0) for the WB, and ST **RM0433**
//! Rev 9 §12 with `stm32h743xx.h` (Apache-2.0) for the H7. No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).
//!
//! [`AddressSpace::topology`]: crate::core::space::AddressSpace::topology
//! [`AddressSpace::try_topology`]: crate::core::space::AddressSpace::try_topology

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::BusError;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, Mapping, MemAttrs, MemOps, MemResult, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::realize::BindCtx;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.syscfg";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many GPIO lines the mux covers. One per pin of a port.
pub const LINES: u32 = 16;

/// The port letters `EXTICR` can name, in field-value order.
///
/// `0` is A and `10` is K, which is as far as any STM32 goes (RM0090 §9.2.3
/// stops at I; RM0090's F429 adds J and K).
const PORT_LETTERS: &[u8] = b"abcdefghijk";

/// How many ports the widest part has.
pub const MAX_PORTS: u32 = 11;

/// How many `MEM_MODE` encodings the widest variant decodes.
///
/// Two bits on an F407 and three on an L4, so the table is eight long and an
/// F407 simply never selects past index 3.
pub const MEM_MODES: usize = 8;

/// The `boot-sources` entry that means "this encoding has no memory".
///
/// Spelled `0` in a machine file, because address zero is where the alias
/// *is*: an encoding that aliased the alias would be the one address a board
/// can never mean.
const NO_SOURCE: u64 = u64::MAX;

/// How many bytes an F4's registers occupy: up to and including `CMPCR`.
const F4_BYTES: u64 = 0x24;

/// How many bytes an L4's occupy: up to and including `SWPR2`.
const L4_BYTES: u64 = 0x2c;

/// How many bytes a WB's occupy: up to and including `SIPCR` at `+0x110`.
const WB_BYTES: u64 = 0x114;
/// A C0 decodes through `ITLINE31` at `0xfc` (RM0490 Table 41).
const C0_BYTES: u64 = 0x100;
/// A C0's `CFGR1` bits (`SYSCFG_CFGR1_*_Msk`, `stm32c011xx.h`).
const C0_CFGR1_MASK: u32 = 0x3 | (0x7 << 3) | (0x3 << 6) | (0x1f << 16) | (0x7 << 22);
/// A C0's `CFGR2`: `LOCKUP_LOCK` (`CLL`), bit 0.
const C0_CFGR2_MASK: u32 = 1;
/// A C0's `CFGR3`: `PINMUX0`…`PINMUX5`, two bits each.
const C0_CFGR3_MASK: u32 = 0x0fff;

/// An H7's block is the kilobyte at `SYSCFG_BASE` (0x5800_0400; `SPI6_BASE`
/// is the next peripheral but one, and `EXTI_BASE` the one before): `UR17` at
/// `+0x344` is the last register.
const H7_BYTES: u64 = 0x400;
/// H7 `PMCR`'s bits (`SYSCFG_PMCR_*_Pos` in `stm32h743xx.h`): the `I2Cx_FMP`
/// and `I2C_PBx_FMP` fast-mode-plus drives (7:0), `BOOSTEN` 8,
/// `BOOSTVDDSEL` 9, `EPIS_SEL` 23:21 and the analog switches `PA0SO`,
/// `PA1SO`, `PC2SO`, `PC3SO` (27:24).
const H7_PMCR_MASK: u32 = 0x0fe0_03ff;
/// H7 `CFGR`'s ECC-error lock bits (`PVDL` 2, `FLASHL` 3, `CM7L` 6, `BKRAML`
/// 7, `SRAM4L` 9 … `AXISRAML` 15): "set by software and cleared only by a
/// system reset" (RM0433 §12.3.6).
const H7_CFGR_MASK: u32 = 0xfecc;
/// H7 `CCCSR`: `EN` 0, `CS` 1 and `HSLV` 16 are written; `READY` 8 is the
/// cell's (RM0433 §12.3.7).
const H7_CCCSR_RW: u32 = 0x0001_0003;
/// `CCCSR.READY`.
const H7_CCCSR_READY: u32 = 1 << 8;
/// H7 `CCCR`: `PCC[3:0]` and `NCC[3:0]` (RM0433 §12.3.9).
const H7_CCCR_MASK: u32 = 0xff;
/// What `UR0`…`UR17` read: the factory option bytes they mirror. `UR0` is
/// `RDP` = `0xAA` (level 0) and `BKS` = 1 (banks not swapped); `UR2` is
/// `BOOT_ADD0` = `0x0800` (flash, 0x0800_0000) with `BORH` off; `UR3` is
/// `BOOT_ADD1` = `0x1FF0` (the system memory); everything else zero, which
/// is no protected area, no secure area and no write protection (RM0433
/// §12.3.12–§12.3.28 for the fields, §4.4 and Table 21 for the factory
/// values).
/// A dual-core H7's mirrors, with `BCM4` as given: `UR1`'s `BCM4` and
/// `BCM7`, `UR3`'s `BCM4_ADD0`, `UR4`'s `BCM4_ADD1` (RM0399 §13 and Table
/// 20), the rest as the single-core part's.
const fn h7_dual_ur(bcm4: bool) -> [u32; 18] {
    let mut ur = H7_UR;
    ur[1] = (1 << 16) | if bcm4 { 1 } else { 0 };
    ur[3] |= 0x0810 << 16;
    ur[4] = 0x1000;
    ur
}

const H7_UR: [u32; 18] = [
    0x00aa_0001,
    0,
    0x0800_0000,
    0x0000_1ff0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
];

/// WB `CFGR1` out of reset: `FPU_IE[4:0]` and the reserved bit 0 (RM0434
/// §11.2.2, "Reset value: 0x7C00 0001").
const WB_CFGR1_RESET: u32 = 0x7c00_0001;

/// WB `EXTICRx`: four three-bit fields (`EXTI0[2:0]` at 2:0 … `EXTI3[2:0]` at
/// 14:12; RM0434 §11.2.3).
const WB_EXTICR_MASK: u32 = 0x7777;

/// WB `SCSR.C2RFD`: CPU2 may not fetch from SRAM.
const WB_SCSR_C2RFD: u32 = 1 << 31;

/// The `SKR` key sequence that unlocks `SRAM2ER` (RM0434 §11.2.10).
const SKR_KEY1: u32 = 0xca;
/// Its second half.
const SKR_KEY2: u32 = 0x53;

/// The WB pre-mask registers' defined bits, in register order: `IMR1`
/// (EXTI5–15, TIM1/16/17), `IMR2` (PVM1, PVM3, PVD), `C2IMR1`, `C2IMR2`
/// (RM0434 §11.2.12–15).
const WB_IMR_MASKS: [u32; 4] = [0xffe0_e000, 0x0015_0000, 0xffff_1f79, 0x0075_ff7f];

/// WB `VREFBUF_CSR`: `ENVR`, `HIZ`, `VRS` writable; `VRR` read-only.
const VREF_CSR_RW: u32 = 0b0111;
/// `VREFBUF_CSR.VRR`: the buffer output is ready.
const VREF_CSR_VRR: u32 = 1 << 3;
/// `VREFBUF_CSR` out of reset: `HIZ` (RM0434 §20.5.1, "0x0000 0002").
const VREF_CSR_RESET: u32 = 1 << 1;
/// `VREFBUF_CCR.TRIM[5:0]`.
const VREF_CCR_TRIM: u32 = 0x3f;

/// `CFGR2`'s single-write-one-to-clear flag: SRAM2 parity error (RM0351
/// §9.2.6).
const CFGR2_SPF: u32 = 1 << 8;

/// `CFGR2`'s four lock bits, which software can set and only a reset clears.
const CFGR2_LOCKS: u32 = 0xf;

/// `CMPCR`'s I/O compensation cell power-down bit (RM0090 §9.2.8).
const CMPCR_CMP_PD: u32 = 1 << 0;

/// `CMPCR`'s ready flag, read-only.
const CMPCR_READY: u32 = 1 << 8;

/// `CFGR1`'s firewall-disable bit on an L4: reset high, and software may only
/// ever clear it.
const CFGR1_FWDIS: u32 = 1 << 0;

/// `MEMRMP`'s `MEM_MODE` field — two bits on an F4, three on an L4, and the
/// wider mask everywhere because the narrow variant's own mask has already cut
/// bit 2 off before this is applied.
const MEM_MODE_MASK: u32 = 0x7;

/// The pin `CFGR1.FWDIS` is published on, for a firewall to watch.
const FWDIS_PIN: &str = "fwdis";

/// The inputs that decide `MEM_MODE` out of reset, bit 0 and bit 1:
/// `mem-mode0` and `mem-mode1`.
pub const MEM_MODE_PIN: &str = "mem-mode";

// ---------------------------------------------------------------------------
// Variants
// ---------------------------------------------------------------------------

/// Which family's `SYSCFG` this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// The F2/F4 block: `MEMRMP`, `PMC`, `EXTICR`, `CMPCR`.
    F4,
    /// The L4 block: `MEMRMP`, `CFGR1`, `EXTICR`, `SCSR`, `CFGR2`, `SWPR`,
    /// `SKR`, `SWPR2`.
    L4,
    /// The WB block: the L4's, three-bit `EXTICR` fields, the CPU1/CPU2
    /// interrupt pre-masks, `SIPCR`, and VREFBUF in the same window.
    Wb,
    /// The C0 block: `CFGR1` at `0x00` with `MEM_MODE` in it, `CFGR2`,
    /// `CFGR3` and the `ITLINEx` status words — and no `EXTICR`, which a C0
    /// keeps in EXTI.
    C0,
    /// The H7 block (RM0433 §12): no `MEMRMP` (the boot address is an option
    /// byte), `PMCR`, `EXTICR`, `CFGR`, the I/O compensation cell, `PWRCR`'s
    /// over-drive, `PKGR` and the read-only `UR0`…`UR17`.
    H7,
}

impl Variant {
    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::F4 => "f4",
            Variant::L4 => "l4",
            Variant::Wb => "wb",
            Variant::C0 => "c0",
            Variant::H7 => "h7",
        }
    }

    /// Whether this map has the L4's `SCSR`…`SWPR2` block, which the WB keeps.
    const fn has_sram2(self) -> bool {
        matches!(self, Variant::L4 | Variant::Wb)
    }

    /// How many bytes of registers the block decodes.
    #[must_use]
    pub const fn register_bytes(self) -> u64 {
        match self {
            Variant::F4 => F4_BYTES,
            Variant::L4 => L4_BYTES,
            Variant::Wb => WB_BYTES,
            Variant::C0 => C0_BYTES,
            Variant::H7 => H7_BYTES,
        }
    }

    /// `MEMRMP`'s writable bits.
    ///
    /// `MEM_MODE[1:0]` on an F407; an F42x/F43x adds `FB_MODE` and `SWP_FMC`
    /// and an L4 has a three-bit `MEM_MODE` plus `FB_MODE`. The narrower mask
    /// is the F407's, which is the part `machines/stm32f407.machine` models.
    #[must_use]
    const fn memrmp_mask(self) -> u32 {
        match self {
            Variant::F4 => 0x0000_0003,
            Variant::L4 => 0x0000_0107,
            // `MEM_MODE[2:0]` and nothing else (RM0434 §11.2.1).
            Variant::Wb => 0x0000_0007,
            // The whole of a C0's `CFGR1`: `MEM_MODE[1:0]`, `PA11_RMP`,
            // `PA12_RMP`, `IR_POL`, `IR_MOD[1:0]`, the `I2C_Px_FMP` bits and
            // `I2C1_FMP` (`SYSCFG_CFGR1_*_Pos` in `stm32c011xx.h`).
            Variant::C0 => C0_CFGR1_MASK,
            // `+0x00` is reserved on an H7: the boot address is
            // `BOOT_ADD0`/`BOOT_ADD1`, which the flash's option bytes hold.
            Variant::H7 => 0,
        }
    }

    /// The writable bits of the register at `0x04`.
    ///
    /// `PMC` on an F4: `ADCxDC2[18:16]` and `MII_RMII_SEL` at 23. `CFGR1` on
    /// an L4: `FWDIS` (handled separately), `BOOSTEN` at 8, the fast-mode-plus
    /// bits at 22:16 and `FPU_IE[31:26]`.
    #[must_use]
    const fn cfgr1_mask(self) -> u32 {
        match self {
            Variant::F4 => 0x0087_0000,
            Variant::L4 => 0xfc7f_0100,
            // `FPU_IE[5:0]`, `I2C3_FMP`, `I2C1_FMP`, `I2C_PB9..PB6_FMP`,
            // `BOOSTEN` (RM0434 §11.2.2) — no `I2C2_FMP`, no firewall.
            Variant::Wb => 0xfc5f_0100,
            // `+0x04` is reserved on a C0.
            Variant::C0 => 0,
            // `PMCR` (RM0433 §12.3.1).
            Variant::H7 => H7_PMCR_MASK,
        }
    }

    /// `EXTICRx`'s writable bits: four four-bit fields, or the WB's three.
    const fn exticr_mask(self) -> u32 {
        match self {
            Variant::F4 | Variant::L4 | Variant::H7 => 0xffff,
            Variant::Wb => WB_EXTICR_MASK,
            // A C0's `EXTICR` is in EXTI (RM0490 §14.5.11).
            Variant::C0 => 0,
        }
    }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Everything the guest can see or change, plus the mux's input levels.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    memrmp: u32,
    /// `PMC` on an F4, `CFGR1` on an L4.
    cfgr1: u32,
    exticr: [u32; 4],
    /// `CMPCR.CMP_PD` on an F4; unused on an L4.
    cmp_pd: bool,
    cfgr2: u32,
    swpr: u32,
    swpr2: u32,
    /// WB `SCSR.C2RFD`, the one stored bit of `SCSR`.
    c2rfd: bool,
    /// WB `SKR`: how far through the key sequence the guest is (0, 1), and
    /// whether it has unlocked `SRAM2ER`.
    skr_step: u8,
    skr_unlocked: bool,
    /// WB `IMR1`, `IMR2`, `C2IMR1`, `C2IMR2`.
    imr: [u32; 4],
    /// WB `VREFBUF_CSR` (its writable bits) and `VREFBUF_CCR`.
    vref_csr: u32,
    vref_ccr: u32,
    /// One bit per pin, per port: the level that port is driving pin *n* at.
    ///
    /// **Saved**, and for the reason `st.exti` saves its own input latch: this
    /// is the level the mux *republishes* when `EXTICR` changes, so a snapshot
    /// that dropped it would have the next `EXTICR` write publish a low that
    /// is not what the port is at — a phantom falling edge on an EXTI line,
    /// arriving some indeterminate time after the restore.
    inputs: [u16; MAX_PORTS as usize],
}

// ---------------------------------------------------------------------------
// The boot alias
// ---------------------------------------------------------------------------

/// The window `MEMRMP` points: an address decoder, not a second mapping.
///
/// See the module documentation for why this forwards rather than
/// retopologising.
#[derive(Debug)]
struct BootAlias {
    /// What each `MEM_MODE` encoding aliases, or [`NO_SOURCE`].
    sources: [u64; MEM_MODES],
    /// Those sources, resolved at bind into a space of this block's own.
    ///
    /// Cloned out and the lock released before the forwarded access, because
    /// that access takes a [`LockRank::TOPOLOGY`] guard and this one is a leaf
    /// — holding it across would invert the ladder.
    space: Mutex<Option<Arc<AddressSpace>>>,
    /// Where `MEM_MODE` currently points. An atomic and not the register lock:
    /// this is read on every fetch the core makes through the alias.
    base: AtomicU64,
}

impl BootAlias {
    /// A decoder for `sources`, with every encoding empty until `select`.
    fn new(sources: [u64; MEM_MODES]) -> BootAlias {
        BootAlias {
            sources,
            space: Mutex::with_rank(LockRank::LEAF, None),
            base: AtomicU64::new(NO_SOURCE),
        }
    }

    /// Whether a board asked for a boot alias at all.
    fn configured(&self) -> bool {
        self.sources.iter().any(|s| *s != NO_SOURCE)
    }

    /// Point the window at what `MEM_MODE` selects.
    fn select(&self, mode: u32) {
        let base = self
            .sources
            .get(mode as usize)
            .copied()
            .unwrap_or(NO_SOURCE);
        self.base.store(base, Ordering::Relaxed);
    }

    /// The space and base an access should be forwarded to.
    fn target(&self) -> Option<(Arc<AddressSpace>, u64)> {
        let base = self.base.load(Ordering::Relaxed);
        if base == NO_SOURCE {
            return None;
        }
        let space = self.space.lock().clone()?;
        Some((space, base))
    }
}

impl MemOps for BootAlias {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        // `attrs` travels unchanged, `MemAttrs::debug` included: a decoder has
        // no state to disturb and the memory behind it makes its own decision.
        let Some((space, base)) = self.target() else {
            return Err(BusError::Unassigned);
        };
        space.read_bytes(base.wrapping_add(offset), dst, attrs)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some((space, base)) = self.target() else {
            return Err(BusError::Unassigned);
        };
        space.write_bytes(base.wrapping_add(offset), src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        // Whatever is on the far side decides; a decoder that imposed a width
        // of its own would refuse accesses the aliased memory accepts.
        AccessConstraints::ANY
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    variant: Variant,
    /// How many ports this package bonds.
    ports: u32,
    /// `MEMRMP`'s reset value — the BOOT pins decide it, and a board says
    /// which.
    memrmp_reset: u32,
    /// H7 `PKGR.PKG`: which package the die is bonded in.
    package: u32,
    /// What an H7's `UR0`…`UR17` read.
    ur: [u32; 18],
    /// The sixteen line outputs, connected at realize time.
    out: Mutex<[Option<WireSource>; LINES as usize]>,
    /// What `MEMRMP` points at address zero.
    boot: Arc<BootAlias>,
    /// `CFGR1.FWDIS`, as a level a firewall can watch.
    fwdis_out: Mutex<Option<WireSource>>,
    /// `RCC_APB2ENR.SYSCFGEN` and `RCC_APB2RSTR.SYSCFGRST`, as a board's wires
    /// deliver them.
    gate: ClockGate,
    /// Every `p{x}{n}` input handed out, so a pin with more than one can be
    /// wired-OR across them (see [`PortPin`]). Weak: the device keeps the
    /// strong references, and a pin holds these registers.
    port_pins: Mutex<Vec<Weak<PortPin>>>,
    /// The levels on `mem-mode0`/`mem-mode1`, bit for bit, and whether either
    /// is wired. When one is, `MEM_MODE` comes out of every reset as these
    /// levels say rather than as `memrmp-reset` does.
    boot_mode: AtomicU64,
    boot_mode_wired: AtomicBool,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("variant", &self.variant)
            .field("ports", &self.ports);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// The reset state (RM0090 §9.2, RM0351 §9.2).
    fn reset_state(&self) -> State {
        let memrmp = if self.boot_mode_wired.load(Ordering::Relaxed) {
            // RM0490 §9.1.1: "After reset these bits take the value selected
            // by the actual boot mode configuration" — which the board's
            // boot decoder computed and is driving.
            (self.memrmp_reset & !0b11) | (self.boot_mode.load(Ordering::Relaxed) as u32 & 0b11)
        } else {
            self.memrmp_reset
        };
        State {
            memrmp: memrmp & self.variant.memrmp_mask(),
            // An L4 comes out of reset with the firewall disabled; an F4's
            // `PMC` is all zero.
            cfgr1: match self.variant {
                Variant::F4 => 0,
                Variant::L4 => CFGR1_FWDIS,
                Variant::Wb => WB_CFGR1_RESET,
                Variant::C0 | Variant::H7 => 0,
            },
            vref_csr: if self.variant == Variant::Wb {
                VREF_CSR_RESET
            } else {
                0
            },
            ..State::default()
        }
    }

    /// Which port `EXTICR` has selected for line `n`, or `None` if it names one
    /// this package does not have.
    fn selected_port(&self, state: &State, n: u32) -> Option<u32> {
        let field = (state.exticr[(n / 4) as usize] >> ((n % 4) * 4)) & 0xf;
        (field < self.ports).then_some(field)
    }

    /// What each of the sixteen line outputs should be at.
    fn line_levels(&self, state: &State) -> u32 {
        let mut out = 0u32;
        for n in 0..LINES {
            let Some(port) = self.selected_port(state, n) else {
                continue;
            };
            if state.inputs[port as usize] & (1 << n) != 0 {
                out |= 1 << n;
            }
        }
        out
    }

    /// Drive the line outputs.
    ///
    /// Called with **no lock held**: an EXTI told a line moved will raise an
    /// interrupt from inside this call and the core may read back into this
    /// block, so the outward call happens after the critical section
    /// (`CLAUDE.md`, "Concurrency").
    fn drive(&self, levels: u32) {
        let sources: [Option<WireSource>; LINES as usize] = self.out.lock().clone();
        for (n, source) in sources.iter().enumerate() {
            let Some(source) = source else { continue };
            source.set(Level::from_bool(levels & (1 << n) != 0));
        }
    }

    /// Republish `FWDIS` on its pin.
    ///
    /// The level **is** the bit: high is the reset value and means the
    /// firewall is off. A level on a wire rather than an export because that
    /// is what it is on the die, and because a snapshot then restores it the
    /// way every other wire is restored (`ROADMAP.md` §4.3).
    fn drive_fwdis(&self) {
        let (source, high) = {
            let source = self.fwdis_out.lock().clone();
            let state = self.state.lock();
            (source, state.cfgr1 & CFGR1_FWDIS != 0)
        };
        if let Some(source) = source {
            source.set(Level::from_bool(high));
        }
    }

    /// Republish every line output from whatever the state now says.
    fn refresh(&self) {
        let levels = {
            let state = self.state.lock();
            self.line_levels(&state)
        };
        self.drive(levels);
    }

    /// A port drove one of its pins.
    fn set_pin(&self, port: u32, pin: u32, high: bool) {
        if port >= self.ports || pin >= LINES {
            return;
        }
        let levels = {
            let mut state = self.state.lock();
            let bit = 1u16 << pin;
            if high {
                state.inputs[port as usize] |= bit;
            } else {
                state.inputs[port as usize] &= !bit;
            }
            self.line_levels(&state)
        };
        self.drive(levels);
    }

    /// Read one register.
    fn read_register(&self, offset: u64) -> u32 {
        let state = self.state.lock();
        match (self.variant, offset) {
            // The H7 keeps `CFGR` in the L4's `CFGR2` field, `CCCSR`'s
            // written bits in `SWPR`'s, `CCCR` in `SWPR2`'s and
            // `PWRCR.ODEN` in `CMPCR`'s power-down latch, as the C0 does
            // with its own registers: the chunk keeps one shape.
            (Variant::H7, 0x00) => 0,
            (Variant::H7, 0x18) => state.cfgr2,
            (Variant::H7, 0x20) => {
                // `READY` follows `EN`: the cell has no settling time here,
                // and the CSI it needs is not checked (RM0433 §12.3.7).
                let ready = if state.swpr & 1 != 0 {
                    H7_CCCSR_READY
                } else {
                    0
                };
                state.swpr | ready
            }
            // `CCVR`: the cell's own code, which this model does not
            // compute; a driver only copies it into `CCCR`.
            (Variant::H7, 0x24) => 0,
            (Variant::H7, 0x28) => state.swpr2,
            (Variant::H7, 0x2c) => u32::from(state.cmp_pd),
            (Variant::H7, 0x124) => self.package,
            (Variant::H7, 0x300..=0x344) => self.ur[((offset - 0x300) / 4) as usize],
            (Variant::H7, 0x08..=0x14) | (Variant::H7, 0x04) => match offset {
                0x04 => state.cfgr1,
                _ => state.exticr[((offset - 0x08) / 4) as usize],
            },
            (Variant::H7, _) => 0,
            (_, 0x00) => state.memrmp,
            // A C0 keeps `CFGR2` (`+0x18`) in the L4's `CFGR2` field and
            // `CFGR3` (`+0x3c`) in `SWPR`'s, which it has no other use for.
            // `ITLINE0`…`ITLINE31` read zero: see the module header.
            (Variant::C0, 0x18) => state.cfgr2,
            (Variant::C0, 0x3c) => state.swpr,
            (Variant::C0, _) => 0,
            (_, 0x04) => state.cfgr1,
            (_, 0x08..=0x14) if offset.is_multiple_of(4) => {
                state.exticr[((offset - 0x08) / 4) as usize]
            }
            (Variant::F4, 0x20) => {
                // "READY: compensation cell ready flag" — the cell is ready
                // once it has been powered, and this model has no settling
                // time to wait out.
                if state.cmp_pd {
                    CMPCR_CMP_PD | CMPCR_READY
                } else {
                    0
                }
            }
            // SRAM2ER self-clears the moment the erase is done, and here the
            // erase is not done at all, so both it and SRAM2BSY read zero.
            (Variant::L4, 0x18) => 0,
            (Variant::Wb, 0x18) => {
                if state.c2rfd {
                    WB_SCSR_C2RFD
                } else {
                    0
                }
            }
            (v, 0x1c) if v.has_sram2() => state.cfgr2,
            (v, 0x20) if v.has_sram2() => state.swpr,
            // "SKR: SRAM2 write protection key register" is write-only.
            (v, 0x24) if v.has_sram2() => 0,
            (v, 0x28) if v.has_sram2() => state.swpr2,
            (Variant::Wb, 0x30) => {
                // `VRR` follows `ENVR`: the buffer is ready the moment it is
                // enabled, there being no settling time to model.
                let vrr = if state.vref_csr & 1 != 0 {
                    VREF_CSR_VRR
                } else {
                    0
                };
                state.vref_csr | vrr
            }
            (Variant::Wb, 0x34) => state.vref_ccr,
            (Variant::Wb, 0x100..=0x10c) => state.imr[((offset - 0x100) / 4) as usize],
            // `SIPCR`: CPU1 can never have set a bit of it.
            _ => 0,
        }
    }

    /// Write one register. Returns whether a line output may have moved.
    fn write_register(&self, offset: u64, value: u32) -> bool {
        let mut state = self.state.lock();
        match (self.variant, offset) {
            (Variant::H7, 0x00) => {}
            // Set-only: "cleared only by a system reset".
            (Variant::H7, 0x18) => state.cfgr2 |= value & H7_CFGR_MASK,
            (Variant::H7, 0x20) => state.swpr = value & H7_CCCSR_RW,
            (Variant::H7, 0x28) => state.swpr2 = value & H7_CCCR_MASK,
            (Variant::H7, 0x2c) => state.cmp_pd = value & 1 != 0,
            (Variant::H7, 0x04) => state.cfgr1 = value & H7_PMCR_MASK,
            (Variant::H7, 0x08..=0x14) => {
                state.exticr[((offset - 0x08) / 4) as usize] = value & self.variant.exticr_mask();
                return true;
            }
            // `CCVR`, `PKGR` and `URx` are read-only.
            (Variant::H7, _) => {}
            (_, 0x00) => {
                state.memrmp = value & self.variant.memrmp_mask();
                // Moving the window is a relaxed store into the decoder, so it
                // is safe under the register lock and it lands before this
                // write's own bus cycle ends — which is what firmware that
                // remaps and branches to zero depends on.
                self.boot.select(state.memrmp & MEM_MODE_MASK);
            }
            (Variant::C0, 0x18) => state.cfgr2 = value & C0_CFGR2_MASK,
            (Variant::C0, 0x3c) => state.swpr = value & C0_CFGR3_MASK,
            (Variant::C0, _) => {}
            (_, 0x04) => {
                let mut next = value & self.variant.cfgr1_mask();
                if self.variant == Variant::L4 {
                    // "FWDIS … this bit is cleared by software writing 0. It
                    // can only be set by a system reset." So the latch is one
                    // way and a write of one to an already-cleared bit does
                    // nothing.
                    next |= state.cfgr1 & CFGR1_FWDIS & value;
                }
                if self.variant == Variant::Wb {
                    // Bit 0 is reserved on a WB and "must be kept at reset
                    // value", which is one.
                    next |= WB_CFGR1_RESET & 1;
                }
                let moved = next != state.cfgr1;
                state.cfgr1 = next;
                if moved && self.variant == Variant::L4 {
                    // Out of the critical section before the outward call, as
                    // the re-entrancy contract asks: a firewall told `FWDIS`
                    // has gone low starts judging accesses immediately.
                    drop(state);
                    self.drive_fwdis();
                    return false;
                }
            }
            (_, 0x08..=0x14) if offset.is_multiple_of(4) => {
                state.exticr[((offset - 0x08) / 4) as usize] = value & self.variant.exticr_mask();
                return true;
            }
            (Variant::F4, 0x20) => state.cmp_pd = value & CMPCR_CMP_PD != 0,
            // The erase is a no-op, so there is nothing to start.
            (Variant::L4, 0x18) => {}
            (Variant::Wb, 0x18) => {
                // `C2RFD`: "Software writing 'b0 has no effect." `SRAM2ER` is
                // honoured only after the key, and an honoured erase finishes
                // at once and erases nothing (see the module header) — so
                // either way it reads back zero and `SRAM2BSY` never holds.
                state.c2rfd |= value & WB_SCSR_C2RFD != 0;
            }
            (v, 0x1c) if v.has_sram2() => {
                // The four lock bits are set-only; `SPF` is write-one-to-clear.
                let locks = (state.cfgr2 | value) & CFGR2_LOCKS;
                let spf = state.cfgr2 & CFGR2_SPF & !(value & CFGR2_SPF);
                state.cfgr2 = locks | spf;
            }
            (v, 0x20) if v.has_sram2() => state.swpr |= value,
            (Variant::L4, 0x24) => {}
            (Variant::Wb, 0x24) => {
                // "Write 0xCA … write 0x53 … Writing a wrong key reactivates
                // the write protection" (RM0434 §11.2.10).
                let key = value & 0xff;
                match (state.skr_step, key) {
                    (0, SKR_KEY1) => state.skr_step = 1,
                    (1, SKR_KEY2) => {
                        state.skr_step = 0;
                        state.skr_unlocked = true;
                    }
                    _ => {
                        state.skr_step = 0;
                        state.skr_unlocked = false;
                    }
                }
            }
            (v, 0x28) if v.has_sram2() => state.swpr2 |= value,
            (Variant::Wb, 0x30) => state.vref_csr = value & VREF_CSR_RW,
            (Variant::Wb, 0x34) => state.vref_ccr = value & VREF_CCR_TRIM,
            (Variant::Wb, 0x100..=0x10c) => {
                let index = ((offset - 0x100) / 4) as usize;
                state.imr[index] = value & WB_IMR_MASKS[index];
            }
            _ => {}
        }
        false
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_APB2RSTR.SYSCFGRST`: the register file goes back to its reset
        // values, which is what `Device::reset` does and with the same two
        // consequences — the boot window follows `MEMRMP` back to what the
        // BOOT pins chose, and the pin levels survive, because they are what
        // the ports are driving and a mux that invented a level for its own
        // input would publish an edge nothing made.
        let memrmp = {
            let mut state = self.state.lock();
            let inputs = state.inputs;
            *state = self.reset_state();
            state.inputs = inputs;
            state.memrmp
        };
        self.boot.select(memrmp & MEM_MODE_MASK);
        self.drive_fwdis();
        self.refresh();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if !self.gate.live() {
            // No `RCC_APB2ENR.SYSCFGEN`, or `SYSCFGRST` standing: the block is
            // not readable and the value that comes back is zero
            // ([`gate`](super::gate)). A debug read sees the same nothing,
            // because that is what the bus itself returns. Only the
            // *registers* are gated — the boot alias has a `MemOps` of its own
            // and the core fetches through it.
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        // Nothing here clears or advances on a read, so a debug read is the
        // same read (`ROADMAP.md` §15, invariant 5).
        let bytes = self.read_register(offset & !3).to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `EXTICR` would move a line and could post an
            // interrupt; one to `CFGR1` would latch the firewall shut for
            // good. Neither has a harmless version.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: the write is lost, so `EXTICR` keeps pointing
            // every line where it pointed and `MEMRMP` leaves the boot window
            // where the BOOT pins put it. This is the missing `SYSCFGEN`
            // write, as firmware experiences it.
            return Ok(());
        }
        if self.variant == Variant::Wb && offset & !3 == 0x110 {
            // `SIPCR`: "A write access from the CPU1 is ignored and a bus error
            // is generated" (RM0434 §11.2.16).
            return Err(BusError::Protected);
        }
        let value = u32::from_le_bytes([*a, *b, *c, *d]);
        if self.write_register(offset & !3, value) {
            self.refresh();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 system configuration controller.
#[derive(Debug)]
pub struct Syscfg {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The boot alias, when a board asked for one.
    boot_region: Option<RegionRef>,
    /// The input pins the machine layer has taken; the device keeps the strong
    /// reference because a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<PortPin>>>,
    /// The `mem-mode` inputs, held for the same reason.
    boot_pins: Mutex<Vec<Arc<BootModePin>>>,
}

impl Syscfg {
    /// Validate `props` and build the controller.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Syscfg> {
        let mut r = props.reader();
        let variant = match r.or_str("variant", "f4")? {
            "f4" => Variant::F4,
            "l4" => Variant::L4,
            "wb" => Variant::Wb,
            "c0" => Variant::C0,
            "h7" => Variant::H7,
            other => {
                return Err(Error::Property(format!(
                    "`variant` is `f4`, `l4`, `wb`, `c0` or `h7`, not `{other}`"
                )));
            }
        };
        let ports = r.or_range("ports", u64::from(MAX_PORTS), 1..=u64::from(MAX_PORTS))? as u32;
        let memrmp = r.or_range("memrmp-reset", 0u64, 0..=u64::from(u32::MAX))? as u32;
        let package = r.optional::<u64>("package")?;
        let cores = r.or("cores", 1u64)?;
        let boot_cm4 = r.optional::<bool>("boot-cm4")?;
        let boot_size = r.or_size("boot-size", 0)?;
        let mut sources = [NO_SOURCE; MEM_MODES];
        if let Some(list) = r.optional_list("boot-sources")? {
            if list.len() > MEM_MODES {
                return Err(Error::Property(format!(
                    "`boot-sources` is indexed by MEM_MODE, so it has at most {MEM_MODES} \
                     entries, not {}",
                    list.len()
                )));
            }
            for (mode, value) in list.iter().enumerate() {
                let addr = value.to_addr("boot-sources")?;
                if addr != 0 {
                    sources[mode] = addr;
                }
            }
        }
        r.finish()?;
        if sources.iter().any(|s| *s != NO_SOURCE) && boot_size == 0 {
            return Err(Error::Property(String::from(
                "`boot-sources` names memory for the alias at zero but `boot-size` is 0, so the \
                 alias has no window to decode: give it the size of the widest source",
            )));
        }
        let package = match package {
            None => 0,
            Some(p) if variant == Variant::H7 && p <= 0xf => p as u32,
            Some(p) => {
                return Err(Error::Property(format!(
                    "`package` is the H7's four-bit `PKGR.PKG` (RM0433 §12.3.11), not {p} on \
                     a `{}` SYSCFG",
                    variant.name()
                )));
            }
        };
        let ur = match (variant, cores, boot_cm4) {
            (Variant::H7, 1, None) => H7_UR,
            (Variant::H7, 2, bcm4) => h7_dual_ur(bcm4.unwrap_or(true)),
            (_, 1, None) => H7_UR,
            _ => {
                return Err(Error::Property(String::from(
                    "`cores` is 1 or 2, and `cores = 2` and `boot-cm4` are the dual-core H7's \
                     option-byte mirrors (RM0399): they need `variant = \"h7\"`",
                )));
            }
        };
        let syscfg = Syscfg::build_full(variant, ports, memrmp, boot_size, sources, (package, ur));
        Ok(syscfg)
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn build(variant: Variant, ports: u32, memrmp_reset: u32) -> Syscfg {
        Syscfg::build_full(
            variant,
            ports,
            memrmp_reset,
            0,
            [NO_SOURCE; MEM_MODES],
            (0, H7_UR),
        )
    }

    /// Build one with a boot alias of `boot_size` bytes over `sources`.
    ///
    /// `sources` is indexed by `MEM_MODE`; [`NO_SOURCE`] is an encoding with no
    /// memory behind it.
    #[cfg(test)]
    fn build_with_boot(
        variant: Variant,
        ports: u32,
        memrmp_reset: u32,
        boot_size: u64,
        sources: [u64; MEM_MODES],
    ) -> Syscfg {
        Syscfg::build_full(variant, ports, memrmp_reset, boot_size, sources, (0, H7_UR))
    }

    /// The same, with the H7's `PKGR.PKG` (zero on every other map) and the
    /// option-byte mirrors its `UR` words read.
    fn build_full(
        variant: Variant,
        ports: u32,
        memrmp_reset: u32,
        boot_size: u64,
        sources: [u64; MEM_MODES],
        (package, ur): (u32, [u32; 18]),
    ) -> Syscfg {
        let ports = ports.clamp(1, MAX_PORTS);
        let boot = Arc::new(BootAlias::new(sources));
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            variant,
            ports,
            memrmp_reset,
            package,
            ur,
            out: Mutex::with_rank(LockRank::WIRE, [const { None }; LINES as usize]),
            boot: Arc::clone(&boot),
            fwdis_out: Mutex::with_rank(LockRank::WIRE, None),
            gate: ClockGate::new(),
            port_pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            boot_mode: AtomicU64::new(0),
            boot_mode_wired: AtomicBool::new(false),
        });
        *regs.state.lock() = regs.reset_state();
        boot.select(regs.state.lock().memrmp & MEM_MODE_MASK);
        let region = Arc::new(Region::io(
            "syscfg",
            variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let boot_region = (boot_size > 0)
            .then(|| Arc::new(Region::io("boot", boot_size, boot as Arc<dyn MemOps>)) as RegionRef);
        Syscfg {
            regs,
            region,
            boot_region,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
            boot_pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        }
    }

    /// Which family's block this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.regs.variant
    }

    /// How many ports the mux can select between.
    #[must_use]
    pub fn ports(&self) -> u32 {
        self.regs.ports
    }

    /// Drive port `port`'s pin `pin` — the route a test takes when there is no
    /// wire. Ports are numbered A = 0.
    pub fn set_pin(&self, port: u32, pin: u32, high: bool) {
        self.regs.set_pin(port, pin, high);
    }

    /// What line `n` is currently publishing to EXTI.
    #[must_use]
    pub fn line_level(&self, n: u32) -> bool {
        if n >= LINES {
            return false;
        }
        let state = self.regs.state.lock();
        self.regs.line_levels(&state) & (1 << n) != 0
    }

    /// Which port `EXTICR` has line `n` pointed at, or `None` for a field
    /// naming a port this package does not have.
    #[must_use]
    pub fn selected_port(&self, n: u32) -> Option<u32> {
        if n >= LINES {
            return None;
        }
        let state = self.regs.state.lock();
        self.regs.selected_port(&state, n)
    }

    /// `MEMRMP`'s `MEM_MODE` field — which memory answers at address zero.
    #[must_use]
    pub fn mem_mode(&self) -> u32 {
        self.regs.state.lock().memrmp & MEM_MODE_MASK
    }

    /// Resolve `boot-sources` against `space` and arm the alias.
    ///
    /// Normally done by [`Instance::bind`] from the object's `space =`
    /// property; a test that builds its own space calls this.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if an entry names an address `space` has nothing
    /// mapped at — the entry is the *base* of the memory the alias points at,
    /// so an address inside a region does not count.
    pub fn attach_boot_sources(&self, at: &str, space: &Arc<AddressSpace>) -> Result<()> {
        if !self.regs.boot.configured() {
            return Ok(());
        }
        // Resolve first, with only the machine's space held, and build the
        // private one afterwards: both guards are `LockRank::TOPOLOGY`, and
        // taking the second inside the first is the same rank twice.
        let mut found: Vec<Mapping> = Vec::new();
        {
            let view = space.view();
            for base in self.regs.boot.sources {
                if base == NO_SOURCE || found.iter().any(|m| m.base == base) {
                    continue;
                }
                let Some((_, mapping)) = view.mappings().find(|(_, m)| m.base == base) else {
                    return Err(Error::Config {
                        at: String::from(at),
                        message: format!(
                            "`boot-sources` names {base:#x}, and `{}` has nothing mapped there — \
                             the entry is the *base* of the memory the alias points at, not an \
                             address inside it",
                            space.name()
                        ),
                    });
                };
                found.push(mapping.clone());
            }
        }

        let sources = AddressSpace::new(format!("{at}.boot-sources"), space.bits());
        {
            let mut topo = sources.topology();
            for mapping in found {
                topo.map_with(mapping)?;
            }
        }
        *self.regs.boot.space.lock() = Some(Arc::new(sources));
        Ok(())
    }

    /// The guest address the boot alias currently forwards to, if any.
    ///
    /// `None` for an encoding this board gave no memory, and for a block with
    /// no `boot-sources` at all.
    #[must_use]
    pub fn boot_target(&self) -> Option<u64> {
        let base = self.regs.boot.base.load(Ordering::Relaxed);
        (base != NO_SOURCE).then_some(base)
    }
}

/// Port `letter` of `ports`, and the pin index, for a sink named `port`.
fn parse_pin(port: &str, ports: u32) -> Option<(u32, u32)> {
    for (index, letter) in PORT_LETTERS.iter().take(ports as usize).enumerate() {
        let prefix = format!("p{}", *letter as char);
        if let Some(pin) = port_index(port, &prefix, LINES) {
            return Some((index as u32, pin));
        }
    }
    None
}

impl Device for Syscfg {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region and the wire
        // graph brings the pins.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds: `SYSCFG` is on the APB and has no battery behind it.
        // The pin levels survive, because they are what the ports are driving
        // and each port will keep driving them (`ROADMAP.md` §4.5) — this is
        // the mux, not the pad, and a mux that invented a level for its own
        // input would publish a falling edge nothing made.
        let memrmp = {
            let mut state = self.regs.state.lock();
            let inputs = state.inputs;
            *state = self.regs.reset_state();
            state.inputs = inputs;
            state.memrmp
        };
        // The BOOT pins decide what is at zero out of reset, so the window goes
        // back with the register.
        self.regs.boot.select(memrmp & MEM_MODE_MASK);
        self.regs.drive_fwdis();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u8(match self.regs.variant {
            Variant::F4 => 0,
            Variant::L4 => 1,
            Variant::Wb => 2,
            Variant::C0 => 3,
            Variant::H7 => 4,
        })?;
        w.write_u32(self.regs.ports)?;
        w.write_u32(state.memrmp)?;
        w.write_u32(state.cfgr1)?;
        for value in state.exticr {
            w.write_u32(value)?;
        }
        w.write_bool(state.cmp_pd)?;
        w.write_u32(state.cfgr2)?;
        w.write_u32(state.swpr)?;
        w.write_u32(state.swpr2)?;
        w.write_seq_len(u64::from(MAX_PORTS))?;
        for value in state.inputs {
            w.write_u16(value)?;
        }
        if self.regs.variant == Variant::Wb {
            // Only a WB writes these, so the F4 and L4 chunks keep their shape.
            w.write_bool(state.c2rfd)?;
            w.write_u8(state.skr_step)?;
            w.write_bool(state.skr_unlocked)?;
            for value in state.imr {
                w.write_u32(value)?;
            }
            w.write_u32(state.vref_csr)?;
            w.write_u32(state.vref_ccr)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let variant = match r.read_u8()? {
            0 => Variant::F4,
            1 => Variant::L4,
            2 => Variant::Wb,
            3 => Variant::C0,
            4 => Variant::H7,
            other => {
                return Err(Error::State(format!(
                    "snapshot has SYSCFG variant {other}, which this build does not know"
                )));
            }
        };
        let ports = r.read_u32()?;
        if variant != self.regs.variant || ports != self.regs.ports {
            return Err(Error::State(format!(
                "snapshot has a `{}` SYSCFG with {ports} port(s), this one is `{}` with {}",
                variant.name(),
                self.regs.variant.name(),
                self.regs.ports
            )));
        }
        let mut state = State {
            memrmp: r.read_u32()?,
            cfgr1: r.read_u32()?,
            ..State::default()
        };
        for value in &mut state.exticr {
            *value = r.read_u32()?;
        }
        state.cmp_pd = r.read_bool()?;
        state.cfgr2 = r.read_u32()?;
        state.swpr = r.read_u32()?;
        state.swpr2 = r.read_u32()?;
        let count = r.read_seq_len(2)?;
        if count != u64::from(MAX_PORTS) {
            return Err(Error::State(format!(
                "snapshot has {count} port(s) of pin levels, this build keeps {MAX_PORTS}"
            )));
        }
        for value in &mut state.inputs {
            *value = r.read_u16()?;
        }
        if variant == Variant::Wb {
            state.c2rfd = r.read_bool()?;
            state.skr_step = r.read_u8()?;
            state.skr_unlocked = r.read_bool()?;
            for value in &mut state.imr {
                *value = r.read_u32()?;
            }
            state.vref_csr = r.read_u32()?;
            state.vref_ccr = r.read_u32()?;
        }
        *self.regs.state.lock() = state;
        // The window is derived state and is never in the chunk: it is
        // recomputed from the `MEMRMP` that just came back.
        self.regs.boot.select(state.memrmp & MEM_MODE_MASK);
        self.regs.drive_fwdis();
        self.regs.refresh();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "boot" => self.boot_region.clone(),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == FWDIS_PIN {
            if self.regs.variant != Variant::L4 {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: String::from(
                        "`fwdis` is `CFGR1`'s bit 0, and an F4 has `PMC` there and no firewall to \
                         switch on",
                    ),
                });
            }
            *self.regs.fwdis_out.lock() = Some(source);
            self.regs.drive_fwdis();
            return Ok(());
        }
        let n = port_index(port, "exti", LINES).ok_or_else(|| Error::Config {
            at: port.to_string(),
            message: String::from("a SYSCFG drives `exti0`…`exti15` and, on an L4, `fwdis`"),
        })?;
        self.regs.out.lock()[n as usize] = Some(source);
        self.regs.refresh();
        Ok(())
    }

    fn announce(&self, port: &str) {
        // The mux's output is a function of its inputs, so it has to drive
        // here: a line pointed at a pin that is already high comes up high.
        if port_index(port, "exti", LINES).is_some() {
            self.regs.refresh();
        } else if port == FWDIS_PIN {
            self.regs.drive_fwdis();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.regs, port, sources) {
            return Some(pin);
        }
        if let Some(bit) = port_index(port, MEM_MODE_PIN, 2) {
            self.regs.boot_mode_wired.store(true, Ordering::Relaxed);
            let sink = Arc::new(BootModePin {
                regs: Arc::clone(&self.regs),
                bit,
                inputs: FanIn::new(sources),
            });
            self.boot_pins.lock().push(Arc::clone(&sink));
            return Some(SinkPin { sink, line: bit });
        }
        let (index, pin) = parse_pin(port, self.regs.ports)?;
        let sink = Arc::new(PortPin {
            regs: Arc::clone(&self.regs),
            port: index,
            pin,
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&sink));
        self.regs.port_pins.lock().push(Arc::downgrade(&sink));
        Some(SinkPin { sink, line: pin })
    }
}

/// The machine layer's half: the boot alias has to be told what it aliases.
impl Instance for Syscfg {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if !self.regs.boot.configured() {
            return Ok(());
        }
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "`boot-sources` names memory in the space this block lives in, so the object has \
                 to declare one: add `space = mem`",
            ),
        })?;
        self.attach_boot_sources(ctx.path(), space)
    }
}

/// The `st.syscfg` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 system configuration controller: MEMRMP, PMC/CFGR1 and the EXTICR pin mux",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "which family's register map: `f4` (default), `l4`, `wb` (RM0434), `c0` \
                      (RM0490) or `h7` (RM0433)",
        },
        PropertySpec {
            name: "package",
            kind: ValueKind::Uint,
            required: false,
            summary: "H7 only: what PKGR.PKG reads — 0 LQFP100, 2 TQFP144, 5 TQFP176/UFBGA176, \
                      8 LQFP208/TFBGA240 (default 0)",
        },
        PropertySpec {
            name: "cores",
            kind: ValueKind::Uint,
            required: false,
            summary: "H7 only: 2 for a dual-core part (RM0399), whose UR1/UR3/UR4 mirror BCM4, \
                      BCM7 and the M4's boot addresses (default 1)",
        },
        PropertySpec {
            name: "boot-cm4",
            kind: ValueKind::Bool,
            required: false,
            summary: "a dual-core H7's BCM4 as UR1 mirrors it (default true, the factory value)",
        },
        PropertySpec {
            name: "ports",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many GPIO ports EXTICR can select between, A upwards",
        },
        PropertySpec {
            name: "memrmp-reset",
            kind: ValueKind::Uint,
            required: false,
            summary: "MEMRMP's reset value, which the BOOT pins decide",
        },
        PropertySpec {
            name: "boot-size",
            kind: ValueKind::Size,
            required: false,
            summary: "how many bytes the `boot` alias decodes; 0 publishes no alias",
        },
        PropertySpec {
            name: "boot-sources",
            kind: ValueKind::List,
            required: false,
            summary: "what each MEM_MODE aliases, by base address, indexed by MEM_MODE; 0 is none",
        },
    ],
    construct: |props| Ok(Box::new(Syscfg::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Syscfg::new(props)?)))
}

/// What the validator should know about `st.syscfg`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["f4", "l4", "wb", "c0", "h7"]))
        .prop(PropSchema::new("package", ValueKind::Uint).range(0, 0xf))
        .prop(PropSchema::new("cores", ValueKind::Uint).range(1, 2))
        .prop(PropSchema::new("boot-cm4", ValueKind::Bool))
        .prop(PropSchema::new("ports", ValueKind::Uint).range(1, u64::from(MAX_PORTS)))
        .prop(PropSchema::new("memrmp-reset", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .prop(PropSchema::new("boot-size", ValueKind::Size))
        .prop(PropSchema::new("boot-sources", ValueKind::List))
        .region("")
        .region("regs")
        .region("boot")
        .port_bank("exti", PortDir::Out, LINES)
        .port(FWDIS_PIN, PortDir::Out)
        // What `MEM_MODE` is out of reset, from the board's boot decoder.
        .port_bank(MEM_MODE_PIN, PortDir::In, 2);
    // One bank per port letter. The schema declares every letter the widest
    // part has, because it cannot see what `ports` was set to; the device
    // refuses a pin of a port this package does not bond.
    for letter in PORT_LETTERS {
        schema = schema.port_bank(format!("p{}", *letter as char), PortDir::In, LINES);
    }
    // `RCC_APB2ENR.SYSCFGEN` and `RCC_APB2RSTR.SYSCFGRST`.
    gate::ports(schema)
}

// ---------------------------------------------------------------------------
// Input pins
// ---------------------------------------------------------------------------

/// One port's pin, as something a wire can drive.
///
/// Keeps a [`FanIn`] and wire-ORs its sources, because a wire hands each sink
/// the level of the *driver that changed* rather than the resolved level of
/// the net (`ROADMAP.md` §4.3).
///
/// A pin can be handed out more than once — the port's own wire, and the
/// copper of something outside the chip a board drives into the mux (a button
/// on a GPIO input: the port's wire carries the pin's *drive*, which for an
/// input is nothing) — and the pin is the wired-OR of all of them. Each
/// input recording only its own level and writing it outright made the last
/// writer win: a port re-publishing its pin dropped a button held since power
/// on, and the release then made no edge at the EXTI.
#[derive(Debug)]
pub struct PortPin {
    regs: Arc<Registers>,
    port: u32,
    pin: u32,
    inputs: FanIn,
}

impl PortPin {
    /// Which port this pin belongs to, A = 0.
    #[must_use]
    pub fn port(&self) -> u32 {
        self.port
    }

    /// Which pin of that port it is.
    #[must_use]
    pub fn pin(&self) -> u32 {
        self.pin
    }

    /// The per-source levels currently seen.
    #[must_use]
    pub fn inputs(&self) -> &FanIn {
        &self.inputs
    }
}

/// `mem-mode0` or `mem-mode1`: one bit of what `MEM_MODE` resets to.
///
/// RM0490 §9.1.1: `CFGR1`'s reset value is "0x0000 000X (X is the memory mode
/// selected by the actual boot mode configuration)". The configuration is
/// BOOT0, three option bits, `BOOT_LOCK` and the flash's empty check (RM0490
/// Table 9), none of which is this block's, so a board computes it elsewhere
/// (`st.sysboot`, on a C0) and drives the answer here. The level is
/// **latched at reset only**: moving it later changes nothing until the next
/// one, as on the part, where the boot configuration "is latched after a
/// reset".
///
/// Not in the snapshot: the source re-drives it at every reset, and is
/// declared before this block so that its reset runs first.
#[derive(Debug)]
struct BootModePin {
    regs: Arc<Registers>,
    bit: u32,
    inputs: FanIn,
}

impl WireSink for BootModePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let mask = 1u64 << self.bit;
        if self.inputs.resolve(Resolve::Or).is_high() {
            self.regs.boot_mode.fetch_or(mask, Ordering::Relaxed);
        } else {
            self.regs.boot_mode.fetch_and(!mask, Ordering::Relaxed);
        }
    }
}

impl WireSink for PortPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high() || self.regs.pin_held(self);
        self.regs.set_pin(self.port, self.pin, high);
    }
}

impl Registers {
    /// Whether another input on `pin`'s port pin is holding it high.
    fn pin_held(&self, pin: &PortPin) -> bool {
        self.port_pins
            .lock()
            .iter()
            .filter_map(Weak::upgrade)
            .any(|other| {
                !core::ptr::eq(other.as_ref(), pin)
                    && other.port == pin.port
                    && other.pin == pin.pin
                    && other.inputs.resolve(Resolve::Or).is_high()
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Value;
    use crate::core::registry::Registry;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireIdAllocator};

    /// An F407's: the F4 map and the nine ports RM0090 §9.2.3 lists.
    fn syscfg() -> Syscfg {
        Syscfg::build(Variant::F4, 9, 0)
    }

    fn peek(s: &Syscfg, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        s.regs
            .read(offset, &mut word, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(word)
    }

    fn poke(s: &Syscfg, offset: u64, value: u32) {
        s.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    /// Point line `n` at port `port` (A = 0).
    fn select(s: &Syscfg, n: u32, port: u32) {
        let offset = 0x08 + u64::from(n / 4) * 4;
        let shift = (n % 4) * 4;
        let value = (peek(s, offset) & !(0xf << shift)) | (port << shift);
        poke(s, offset, value);
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
        changes: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
            self.changes.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn watch(s: &Syscfg, port: &str) -> Arc<Probe> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(s, port, WireSource::new(wire, id)).expect("a pin this device drives");
        probe
    }

    fn high(p: &Probe) -> bool {
        p.level.load(Ordering::Relaxed) == 1
    }

    #[test]
    fn exticr_picks_which_port_drives_a_line() {
        let s = syscfg();
        let line0 = watch(&s, "exti0");
        // Reset is port A for every line.
        assert_eq!(s.selected_port(0), Some(0));
        s.set_pin(1, 0, true); // PB0 high
        assert!(!high(&line0), "line 0 is watching port A");
        s.set_pin(0, 0, true); // PA0 high
        assert!(high(&line0));

        // Point it at B; A goes low but B is high, so the line stays high.
        s.set_pin(0, 0, false);
        assert!(!high(&line0));
        select(&s, 0, 1);
        assert_eq!(s.selected_port(0), Some(1));
        assert!(high(&line0), "switching the mux republishes at once");
    }

    #[test]
    fn each_line_selects_its_own_pin_of_the_selected_port() {
        let s = syscfg();
        let line5 = watch(&s, "exti5");
        select(&s, 5, 2); // port C
        s.set_pin(2, 4, true);
        assert!(!high(&line5), "line 5 is pin 5, not pin 4");
        s.set_pin(2, 5, true);
        assert!(high(&line5));
        assert!(s.line_level(5));
    }

    #[test]
    fn exticr_fields_are_four_bits_and_four_to_a_register() {
        let s = syscfg();
        poke(&s, 0x08, 0x0000_3210);
        assert_eq!(peek(&s, 0x08), 0x3210);
        for n in 0..4 {
            assert_eq!(s.selected_port(n), Some(n));
        }
        // EXTICR2 covers lines 4–7, EXTICR3 8–11, EXTICR4 12–15.
        poke(&s, 0x14, 0x0000_0004);
        assert_eq!(s.selected_port(12), Some(4));
        // Only the low half-word is writable.
        poke(&s, 0x0c, 0xffff_ffff);
        assert_eq!(peek(&s, 0x0c), 0xffff);
    }

    #[test]
    fn a_port_this_package_does_not_bond_selects_nothing() {
        // An F407VG in an LQFP100 has A–E and H. Naming port J is a field the
        // die decodes and the package has no pin for.
        let s = syscfg();
        let line0 = watch(&s, "exti0");
        s.set_pin(0, 0, true);
        assert!(high(&line0));
        select(&s, 0, 9); // port J, past `ports = 9`
        assert_eq!(s.selected_port(0), None);
        assert!(!high(&line0));
        assert!(Device::sink(&s, "pj0", &[WireId::new(1)]).is_none());
        assert!(Device::sink(&s, "pi0", &[WireId::new(1)]).is_some());
    }

    #[test]
    fn a_pin_reaches_the_mux_through_a_wire() {
        let s = syscfg();
        let line3 = watch(&s, "exti3");
        select(&s, 3, 3); // port D
        let src = WireId::new(1);
        let pin = Device::sink(&s, "pd3", &[src]).expect("pd3");
        assert_eq!(pin.line, 3);
        // A net holds its sinks weakly, so the device has to own this one.
        let weak = Arc::downgrade(&pin.sink);
        drop(pin);
        let alive = weak.upgrade().expect("the controller still owns it");
        alive.set_level(src, 0, Level::High);
        assert!(high(&line3));
        alive.set_level(src, 0, Level::Low);
        assert!(!high(&line3));
    }

    #[test]
    fn memrmp_reads_back_and_only_mem_mode_is_writable() {
        let s = Syscfg::build(Variant::F4, 9, 0);
        assert_eq!(peek(&s, 0x00), 0);
        poke(&s, 0x00, 0x3);
        assert_eq!(peek(&s, 0x00), 0x3, "MEM_MODE = SRAM at zero");
        assert_eq!(s.mem_mode(), 3);
        poke(&s, 0x00, 0xffff_ffff);
        assert_eq!(peek(&s, 0x00), 0x3, "and only MEM_MODE is writable");

        // A board whose BOOT pins select the system bootloader says so.
        let boot = Syscfg::build(Variant::F4, 9, 1);
        assert_eq!(peek(&boot, 0x00), 1);
        poke(&boot, 0x00, 0);
        Device::reset(&boot, ResetKind::Cold);
        assert_eq!(peek(&boot, 0x00), 1);
    }

    /// An F407-shaped board: 64 KiB of "flash" at 0x08000000 and 16 KiB of
    /// "SRAM" at 0x20000000, with the alias over both at zero.
    ///
    /// Small stores rather than the part's real sizes, because what is being
    /// tested is the decode and not the geometry.
    fn boot_rig() -> (Arc<Syscfg>, Arc<AddressSpace>) {
        use crate::core::space::RamStore;

        const FLASH: u64 = 0x0800_0000;
        const SRAM: u64 = 0x2000_0000;
        let s = Arc::new(Syscfg::build_with_boot(
            Variant::F4,
            9,
            0,
            0x1_0000,
            [
                FLASH, NO_SOURCE, NO_SOURCE, SRAM, NO_SOURCE, NO_SOURCE, NO_SOURCE, NO_SOURCE,
            ],
        ));
        let space = Arc::new(AddressSpace::new("mem", 32));
        {
            let mut topo = space.topology();
            topo.map(
                Arc::new(Region::ram("flash", Arc::new(RamStore::new(0x1_0000)))) as RegionRef,
                FLASH,
            )
            .expect("flash maps");
            topo.map(
                Arc::new(Region::ram("sram", Arc::new(RamStore::new(0x4000)))) as RegionRef,
                SRAM,
            )
            .expect("sram maps");
            topo.map(Device::region(s.as_ref(), "boot").expect("a boot alias"), 0)
                .expect("the alias maps");
            topo.map(Arc::clone(&s.region), 0x4001_3800)
                .expect("the registers map");
        }
        (s, space)
    }

    /// Bind `s` to `space` the way the machine layer would.
    fn bind_boot(s: &Syscfg, space: &Arc<AddressSpace>) {
        s.attach_boot_sources("syscfg", space)
            .expect("the sources resolve");
    }

    #[test]
    fn memrmp_switches_the_boot_alias_to_sram() {
        // The whole point of the register: what is at zero changes.
        let (s, space) = boot_rig();
        bind_boot(&s, &space);

        let attrs = MemAttrs::DEFAULT;
        space
            .write(0x0800_0010, Width::U32, 0xf1a5_4001, attrs)
            .expect("flash is writable in this rig");
        space
            .write(0x2000_0010, Width::U32, 0x5a5a_0001, attrs)
            .expect("sram");

        assert_eq!(s.boot_target(), Some(0x0800_0000));
        assert_eq!(space.read(0x10, Width::U32, attrs).ok(), Some(0xf1a5_4001));

        // MEM_MODE = 11: SRAM1 at zero (RM0090 §9.2.1).
        space
            .write(0x4001_3800, Width::U32, 3, attrs)
            .expect("MEMRMP is writable");
        assert_eq!(s.boot_target(), Some(0x2000_0000));
        assert_eq!(
            space.read(0x10, Width::U32, attrs).ok(),
            Some(0x5a5a_0001),
            "0x00000000 still reads flash after a remap to SRAM"
        );

        // And it is the same memory, not a copy: a store through the alias is
        // visible at SRAM's own address.
        space
            .write(0x20, Width::U32, 0xdead_beef, attrs)
            .expect("the alias is writable");
        assert_eq!(
            space.read(0x2000_0020, Width::U32, MemAttrs::DEBUG).ok(),
            Some(0xdead_beef)
        );

        // Back to flash, and a reset takes the window back with the register.
        space
            .write(0x4001_3800, Width::U32, 0, attrs)
            .expect("back");
        assert_eq!(space.read(0x10, Width::U32, attrs).ok(), Some(0xf1a5_4001));
        space
            .write(0x4001_3800, Width::U32, 3, attrs)
            .expect("sram");
        Device::reset(s.as_ref(), ResetKind::Cold);
        assert_eq!(s.boot_target(), Some(0x0800_0000));
    }

    #[test]
    fn a_mem_mode_this_board_gave_no_memory_faults_rather_than_aliasing_the_wrong_thing() {
        // MEM_MODE = 01 is the system bootloader and 10 the FSMC; an F407VG in
        // an LQFP100 has neither modelled here, and a silent alias to flash
        // would be a board that lies about what it is.
        let (s, space) = boot_rig();
        bind_boot(&s, &space);
        space
            .write(0x4001_3800, Width::U32, 1, MemAttrs::DEFAULT)
            .expect("MEMRMP");
        assert_eq!(s.boot_target(), None);
        assert!(space.read(0x10, Width::U32, MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn an_unbound_alias_and_a_bad_source_are_both_refused_rather_than_silent() {
        // Nothing bound: the window has no space to forward into.
        let (_s, space) = boot_rig();
        assert!(space.read(0x10, Width::U32, MemAttrs::DEFAULT).is_err());

        // A `boot-sources` entry naming an address the space has nothing at is
        // a machine-file bug, and bind is where it is caught.
        let other = Arc::new(Syscfg::build_with_boot(
            Variant::F4,
            9,
            0,
            0x1000,
            [
                0xdead_0000,
                NO_SOURCE,
                NO_SOURCE,
                NO_SOURCE,
                NO_SOURCE,
                NO_SOURCE,
                NO_SOURCE,
                NO_SOURCE,
            ],
        ));
        assert!(other.attach_boot_sources("syscfg", &space).is_err());

        // And a block with no `boot-sources` publishes no alias at all.
        assert!(Device::region(&syscfg(), "boot").is_none());
    }

    #[test]
    fn boot_sources_without_a_window_is_a_property_error() {
        let props = Props::new().with(
            "boot-sources",
            Value::from(alloc::vec![Value::from(0x0800_0000u64)]),
        );
        assert!(Syscfg::new(&props).is_err(), "no `boot-size`");
        let sized = Props::new()
            .with(
                "boot-sources",
                Value::from(alloc::vec![Value::from(0x0800_0000u64)]),
            )
            .with("boot-size", Value::from(0x1000u64));
        assert!(Syscfg::new(&sized).is_ok());
    }

    #[test]
    fn the_f4_compensation_cell_is_ready_once_it_is_powered() {
        let s = syscfg();
        assert_eq!(peek(&s, 0x20), 0);
        poke(&s, 0x20, CMPCR_CMP_PD);
        assert_eq!(peek(&s, 0x20), CMPCR_CMP_PD | CMPCR_READY);
        // READY is read-only: writing it without CMP_PD leaves it clear.
        poke(&s, 0x20, CMPCR_READY);
        assert_eq!(peek(&s, 0x20), 0);
    }

    #[test]
    fn the_l4_map_is_a_different_map() {
        let s = Syscfg::build(Variant::L4, 8, 0);
        assert_eq!(s.variant().register_bytes(), L4_BYTES);
        // FWDIS comes up set and software may only ever clear it.
        assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, CFGR1_FWDIS);
        poke(&s, 0x04, 0);
        assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, 0);
        poke(&s, 0x04, CFGR1_FWDIS);
        assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, 0, "only a reset sets it");
        Device::reset(&s, ResetKind::Cold);
        assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, CFGR1_FWDIS);

        // CFGR2's locks are set-only and SPF is write-one-to-clear.
        poke(&s, 0x1c, CFGR2_LOCKS);
        assert_eq!(peek(&s, 0x1c), CFGR2_LOCKS);
        poke(&s, 0x1c, 0);
        assert_eq!(peek(&s, 0x1c), CFGR2_LOCKS);

        // SWPR and SWPR2 are set-only; SKR is write-only.
        poke(&s, 0x20, 0x0000_00f0);
        poke(&s, 0x20, 0x0000_0003);
        assert_eq!(peek(&s, 0x20), 0x0000_00f3);
        poke(&s, 0x28, 0x8000_0000);
        assert_eq!(peek(&s, 0x28), 0x8000_0000);
        poke(&s, 0x24, 0xca);
        assert_eq!(peek(&s, 0x24), 0, "SKR is write-only");
        // And the erase never leaves SRAM2 busy, so a polling loop finishes.
        poke(&s, 0x18, 1);
        assert_eq!(peek(&s, 0x18), 0);
    }

    #[test]
    fn an_f4_does_not_decode_the_l4_s_registers() {
        let s = syscfg();
        assert_eq!(s.variant().register_bytes(), F4_BYTES);
        poke(&s, 0x1c, 0xffff_ffff);
        assert_eq!(peek(&s, 0x1c), 0, "CFGR2 is not an F4 register");
    }

    #[test]
    fn a_debug_write_is_refused_and_a_debug_read_is_free() {
        let s = syscfg();
        s.set_pin(1, 0, true);
        assert_eq!(
            s.regs.write(0x08, &1u32.to_le_bytes(), MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(s.selected_port(0), Some(0), "the mux did not move");
        let mut word = [0u8; 4];
        s.regs
            .read(0x08, &mut word, MemAttrs::DEBUG)
            .expect("a peek at EXTICR1 is free");
        assert_eq!(u32::from_le_bytes(word), 0);
    }

    #[test]
    fn a_reset_clears_the_mux_but_not_the_levels_the_ports_are_driving() {
        let s = syscfg();
        let line0 = watch(&s, "exti0");
        select(&s, 0, 1);
        s.set_pin(1, 0, true);
        s.set_pin(0, 0, true);
        assert!(high(&line0));
        Device::reset(&s, ResetKind::Warm);
        assert_eq!(s.selected_port(0), Some(0), "back to port A");
        assert!(high(&line0), "PA0 is still being held high by its port");
    }

    #[test]
    fn only_a_full_word_is_a_legal_access() {
        let s = syscfg();
        let mut byte = [0u8; 1];
        assert_eq!(
            s.regs.read(0x08, &mut byte, MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        assert_eq!(
            s.regs.constraints(),
            AccessConstraints::word(Width::U32, Endian::Little)
        );
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Syscfg::build(Variant::L4, 8, 1);
        poke(&saved, 0x00, 0x7);
        poke(&saved, 0x04, 0x0080_0100);
        poke(&saved, 0x08, 0x0000_1234);
        poke(&saved, 0x0c, 0x0000_5670);
        poke(&saved, 0x10, 0x0000_0007);
        poke(&saved, 0x14, 0x0000_0021);
        poke(&saved, 0x1c, 0x5);
        poke(&saved, 0x20, 0x0f0f_0f0f);
        poke(&saved, 0x28, 0x1234_5678);
        // EXTICR1 = 0x1234 points line 2 at port C, and EXTICR4's top field
        // is zero, so line 15 is still watching port A.
        saved.set_pin(2, 2, true);
        saved.set_pin(0, 15, true);

        let mut shape = MachineShape::new();
        shape.add_device("syscfg", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();

        let restored = Syscfg::build(Variant::L4, 8, 1);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();

        let offsets = [
            0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28,
        ];
        let before: Vec<u32> = offsets.iter().map(|o| peek(&saved, *o)).collect();
        let after: Vec<u32> = offsets.iter().map(|o| peek(&restored, *o)).collect();
        assert_eq!(before, after);
        // And the levels came across: the mux publishes the same lines.
        let lines_before: Vec<bool> = (0..LINES).map(|n| saved.line_level(n)).collect();
        let lines_after: Vec<bool> = (0..LINES).map(|n| restored.line_level(n)).collect();
        assert_eq!(lines_before, lines_after);
        assert!(lines_after.iter().any(|v| *v), "something was high");
    }

    #[test]
    fn a_snapshot_of_another_variant_is_refused() {
        let saved = Syscfg::build(Variant::L4, 8, 0);
        let mut shape = MachineShape::new();
        shape.add_device("syscfg", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        assert!(Device::load(&syscfg(), &mut chunk.reader()).is_err());
    }

    #[test]
    fn a_property_this_class_does_not_know_is_a_typo() {
        let props = Props::new().with("variant", Value::from("l4"));
        assert_eq!(Syscfg::new(&props).unwrap().variant(), Variant::L4);
        assert!(Syscfg::new(&Props::new().with("variant", Value::from("f7"))).is_err());
        assert!(Syscfg::new(&Props::new().with("port-count", Value::from(9u64))).is_err());
        assert_eq!(Syscfg::new(&Props::new()).unwrap().ports(), MAX_PORTS);
    }

    #[test]
    fn the_class_is_registrable_and_constructs_through_the_registry() {
        let mut reg = Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err(), "twice is a collision");
        let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert_eq!(device.class().name, CLASS_NAME);
    }

    // -----------------------------------------------------------------------
    // The clock gate
    // -----------------------------------------------------------------------

    #[test]
    fn a_block_whose_clock_is_disabled_reads_as_zero_and_drops_writes() {
        // GitHub issue #14, and the classic EXTI bug in one test: with
        // `RCC_APB2ENR.SYSCFGEN` clear the block is not readable — every
        // register answers zero — and `EXTICR` will not take a value, so every
        // line stays pointed where it was.
        let s = syscfg();
        select(&s, 4, 1);
        poke(&s, 0x04, 0x0004_0000);

        let id = WireId::new(1);
        let pin = Device::sink(&s, gate::ENABLE_PIN, &[id]).expect("a SYSCFG has `enable`");
        // Drawing the wire is the assertion that the clock is RCC's to give,
        // and an `xxENR` bit resets low.
        assert_eq!(peek(&s, 0x08), 0, "the whole block reads as zero");
        assert_eq!(peek(&s, 0x04), 0, "PMC included");
        let mut word = [0u8; 4];
        s.regs
            .read(0x08, &mut word, MemAttrs::DEBUG)
            .expect("a debug read of a gated block is answered");
        assert_eq!(u32::from_le_bytes(word), 0, "and so does a debug read");

        select(&s, 4, 2);
        assert_eq!(
            s.selected_port(4),
            Some(1),
            "the write was not effective, so the mux did not move"
        );

        pin.sink.set_level(id, 0, Level::High);
        // The registers kept their values across the gating: removing a clock
        // is not a reset, and `SYSCFGRST` is the pin that resets.
        assert_eq!(peek(&s, 0x0c) & 0xf, 1, "EXTICR2's line 4 field");
        assert_eq!(peek(&s, 0x04), 0x0004_0000);
        select(&s, 4, 2);
        assert_eq!(s.selected_port(4), Some(2), "and now the clock is running");
    }

    #[test]
    fn a_pin_handed_out_twice_is_the_wired_or_of_both() {
        // The port's own wire and a button's copper on one GPIO input: the
        // port re-publishing its pin (nothing, for an input) must not drop
        // the button, or its release makes no edge.
        let s = syscfg();
        let line2 = watch(&s, "exti2");
        let (port, button) = (WireId::new(1), WireId::new(2));
        let from_port = Device::sink(&s, "pa2", &[port]).expect("pa2");
        let from_button = Device::sink(&s, "pa2", &[button]).expect("pa2 again");
        from_button.sink.set_level(button, 2, Level::High);
        assert!(high(&line2), "pressed");
        from_port.sink.set_level(port, 2, Level::Low);
        assert!(high(&line2), "the port's low does not overrule the button");
        from_button.sink.set_level(button, 2, Level::Low);
        assert!(!high(&line2), "released");
        from_port.sink.set_level(port, 2, Level::High);
        assert!(high(&line2), "either input alone raises it");
    }

    #[test]
    fn a_gated_mux_still_forwards_a_pin_to_its_line() {
        // The mux between two clocked devices is combinational routing, and
        // `EXTICR` cannot move while the gate is shut, so a level arriving
        // from a port reaches its EXTI line as it did. Dropping it would leave
        // this block's record of what the ports drive quietly wrong, with
        // nothing to re-announce it when the clock came back.
        let s = syscfg();
        let line0 = watch(&s, "exti0");
        let _enable = Device::sink(&s, gate::ENABLE_PIN, &[WireId::new(1)]);
        let src = WireId::new(2);
        let pa0 = Device::sink(&s, "pa0", &[src]).expect("pa0");
        pa0.sink.set_level(src, 0, Level::High);
        assert!(high(&line0), "the line followed the pin");
        assert_eq!(peek(&s, 0x08), 0, "though the block cannot be read to see");
        pa0.sink.set_level(src, 0, Level::Low);
        assert!(!high(&line0));
    }

    #[test]
    fn the_boot_alias_is_not_gated() {
        // The alias at zero answers the reset vector fetch, which happens
        // before any software has enabled any clock, so a window that went
        // dead without `SYSCFGEN` would be a machine that cannot start. What
        // *does* stop is moving it: `MEMRMP` is a register like any other.
        let (s, space) = boot_rig();
        bind_boot(&s, &space);
        let attrs = MemAttrs::DEFAULT;
        space
            .write(0x0800_0010, Width::U32, 0xf1a5_4001, attrs)
            .expect("flash is writable in this rig");

        let _enable =
            Device::sink(s.as_ref(), gate::ENABLE_PIN, &[WireId::new(1)]).expect("`enable`");
        assert_eq!(
            space.read(0x10, Width::U32, attrs).ok(),
            Some(0xf1a5_4001),
            "the core still fetches through the alias"
        );
        assert_eq!(
            space.read(0x4001_3800, Width::U32, attrs).ok(),
            Some(0),
            "while the registers beside it answer nothing"
        );
        // MEM_MODE = 11 would put SRAM at zero, if the write reached anything.
        space
            .write(0x4001_3800, Width::U32, 3, attrs)
            .expect("a gated write is dropped, not faulted");
        assert_eq!(
            s.boot_target(),
            Some(0x0800_0000),
            "the window did not move"
        );
    }

    #[test]
    fn an_unwired_enable_leaves_the_block_clocked() {
        // Every board written before the gate existed draws no `enable` wire,
        // and none of them may go deaf because this landed.
        let s = syscfg();
        select(&s, 7, 3);
        assert_eq!(s.selected_port(7), Some(3));
    }

    #[test]
    fn the_reset_pin_puts_the_register_file_back() {
        // `RCC_APB2RSTR.SYSCFGRST`, as a level: the block is deaf while it
        // stands and comes back at its reset values when it is let go.
        let s = syscfg();
        let line0 = watch(&s, "exti0");
        s.set_pin(1, 0, true); // PB0 high
        select(&s, 0, 1);
        assert!(high(&line0));

        let id = WireId::new(2);
        let pin = Device::sink(&s, gate::RESET_PIN, &[id]).expect("a SYSCFG has `reset`");
        pin.sink.set_level(id, 0, Level::High);
        assert_eq!(peek(&s, 0x08), 0, "held in reset, the block is deaf");
        assert_eq!(
            s.selected_port(0),
            Some(0),
            "and every line is back on port A"
        );
        assert!(!high(&line0), "which nothing is driving");
        select(&s, 0, 1);
        pin.sink.set_level(id, 0, Level::Low);
        assert_eq!(peek(&s, 0x08), 0, "what it kept is the reset value");
        // The pin levels survived, so pointing a line back at PB0 finds it
        // still high rather than publishing an edge nothing made.
        select(&s, 0, 1);
        assert!(high(&line0));
    }

    #[test]
    fn the_schema_and_the_device_agree_about_pins_and_regions() {
        let s = Syscfg::build(Variant::F4, MAX_PORTS, 0);
        let schema = schema();
        let src = WireId::new(1);
        for name in ["pa0", "pb15", "pk7"] {
            assert!(schema.port_named(name).is_some(), "{name}");
            assert!(Device::sink(&s, name, &[src]).is_some(), "{name}");
        }
        assert!(schema.port_named("pl0").is_none());
        assert!(schema.port_named("pa16").is_none());
        for n in [0u32, 15] {
            assert!(schema.port_named(&format!("exti{n}")).is_some());
        }
        assert!(schema.port_named("exti16").is_none());
        // And the two the clock gate brings.
        for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
            assert!(schema.port_named(pin).is_some());
            assert!(Device::sink(&s, pin, &[src]).is_some());
        }
        assert!(Device::region(&s, "").is_some());
        assert!(Device::region(&s, "regs").is_some());
        assert!(Device::region(&s, "mux").is_none());
    }

    // -- the WB -------------------------------------------------------------

    /// A wire with one source, so an output has something to drive.
    fn dummy_source() -> WireSource {
        let id = WireId::new(9);
        WireSource::new(Wire::builder().source(id).build_shared(), id)
    }

    /// A WB55's SYSCFG: ports A–H behind the mux (F and G are never wired).
    fn wb() -> Syscfg {
        Syscfg::build(Variant::Wb, 8, 0)
    }

    #[test]
    fn a_wb_has_the_rm0434_map_and_reset_values() {
        let s = wb();
        assert_eq!(s.variant().register_bytes(), 0x114, "through SIPCR");
        assert_eq!(peek(&s, 0x04), 0x7c00_0001, "CFGR1: FPU_IE[4:0], bit 0");
        assert_eq!(peek(&s, 0x30), 0x0000_0002, "VREFBUF_CSR: HIZ");
        for offset in [0x00, 0x18, 0x1c, 0x34, 0x100, 0x104, 0x108, 0x10c, 0x110] {
            assert_eq!(peek(&s, offset), 0, "{offset:#x}");
        }
        // MEM_MODE is three bits and alone; CFGR1 keeps its reserved bit 0.
        poke(&s, 0x00, u32::MAX);
        assert_eq!(peek(&s, 0x00), 0x7);
        poke(&s, 0x04, 0);
        assert_eq!(peek(&s, 0x04), 1);
        poke(&s, 0x04, u32::MAX);
        assert_eq!(peek(&s, 0x04), 0xfc5f_0101);
        // There is no firewall to switch on.
        assert!(s.connect(FWDIS_PIN, dummy_source()).is_err());
        let built = Syscfg::new(&Props::new().with("variant", Value::from("wb")));
        assert_eq!(built.map(|s| s.variant()).ok(), Some(Variant::Wb));
    }

    #[test]
    fn wb_exticr_fields_are_three_bits_and_seven_is_port_h() {
        let s = wb();
        poke(&s, 0x08, 0xffff_ffff);
        assert_eq!(peek(&s, 0x08), 0x7777, "EXTI0[2:0]…EXTI3[2:0]");
        poke(&s, 0x08, 0x0007);
        assert_eq!(s.selected_port(0), Some(7), "PH0");
        s.set_pin(7, 0, true);
        assert!(s.line_level(0));
    }

    #[test]
    fn wb_sram2_erase_needs_the_key_and_c2rfd_is_set_only() {
        let s = wb();
        // Without the key the erase does not start; with it, it is done at
        // once, so SRAM2BSY never holds a polling loop.
        poke(&s, 0x18, 1);
        assert_eq!(peek(&s, 0x18), 0);
        poke(&s, 0x24, 0xca);
        poke(&s, 0x24, 0x53);
        assert!(s.regs.state.lock().skr_unlocked);
        poke(&s, 0x18, 1);
        assert_eq!(peek(&s, 0x18) & 0b11, 0);
        // A wrong key re-protects it.
        poke(&s, 0x24, 0x11);
        assert!(!s.regs.state.lock().skr_unlocked);
        poke(&s, 0x18, 1 << 31);
        poke(&s, 0x18, 0);
        assert_eq!(peek(&s, 0x18), 1 << 31, "C2RFD: writing 0 has no effect");
        Device::reset(&s, ResetKind::Warm);
        assert_eq!(peek(&s, 0x18), 0);
    }

    #[test]
    fn wb_premasks_keep_their_defined_bits_and_sipcr_is_cpu2_s() {
        let s = wb();
        for (offset, mask) in [
            (0x100, 0xffe0_e000u32),
            (0x104, 0x0015_0000),
            (0x108, 0xffff_1f79),
            (0x10c, 0x0075_ff7f),
        ] {
            poke(&s, offset, u32::MAX);
            assert_eq!(peek(&s, offset), mask, "{offset:#x}");
        }
        assert_eq!(
            s.regs
                .write(0x110, &u32::MAX.to_le_bytes(), MemAttrs::DEFAULT),
            Err(BusError::Protected),
            "CPU1 may not write SIPCR"
        );
        assert_eq!(peek(&s, 0x110), 0);
    }

    #[test]
    fn wb_vrefbuf_is_ready_as_soon_as_it_is_enabled() {
        let s = wb();
        // HAL_SYSCFG_EnableVREFBUF: clear HIZ, set ENVR, wait for VRR.
        poke(&s, 0x30, 0b0001);
        assert_eq!(peek(&s, 0x30), 0b1001);
        poke(&s, 0x30, u32::MAX);
        assert_eq!(peek(&s, 0x30), 0b1111);
        poke(&s, 0x34, u32::MAX);
        assert_eq!(peek(&s, 0x34), 0x3f, "TRIM[5:0]");
        poke(&s, 0x30, 0);
        assert_eq!(peek(&s, 0x30), 0);
    }

    #[test]
    fn a_wb_snapshot_round_trips_to_identical_state() {
        let saved = wb();
        poke(&saved, 0x04, 0x0010_0100);
        poke(&saved, 0x0c, 0x0000_7071);
        poke(&saved, 0x18, 1 << 31);
        poke(&saved, 0x20, 0x0000_ff00);
        poke(&saved, 0x24, 0xca);
        poke(&saved, 0x30, 0b0101);
        poke(&saved, 0x34, 0x21);
        poke(&saved, 0x100, 0x0020_e000);
        poke(&saved, 0x10c, 0x0040_0001);
        saved.set_pin(7, 7, true);

        let save = |s: &Syscfg| {
            let mut shape = MachineShape::new();
            shape.add_device("syscfg", CLASS_NAME).unwrap();
            let mut w = StateWriter::new(shape);
            {
                let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
                Device::save(s, &mut chunk).unwrap();
            }
            w.to_vec().unwrap()
        };
        let load = |s: &Syscfg, bytes: &[u8]| {
            let reader = StateReader::new(bytes).unwrap();
            let chunk = reader
                .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
                .unwrap();
            Device::load(s, &mut chunk.reader())
        };
        let bytes = save(&saved);
        let restored = wb();
        load(&restored, &bytes).unwrap();
        assert_eq!(save(&restored), bytes, "identical state");
        for offset in [
            0x04, 0x0c, 0x18, 0x20, 0x30, 0x34, 0x100, 0x104, 0x108, 0x10c,
        ] {
            assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
        }
        // Half a key sequence came across too.
        poke(&restored, 0x24, 0x53);
        assert!(restored.regs.state.lock().skr_unlocked);
        // An L4 does not load it.
        assert!(load(&Syscfg::build(Variant::L4, 8, 0), &bytes).is_err());
    }

    #[test]
    fn a_c0_has_cfgr1_at_zero_and_no_exticr() {
        let s = Syscfg::build(Variant::C0, 6, 0);
        assert_eq!(s.variant().register_bytes(), 0x100, "through ITLINE31");
        for offset in (0..0x100).step_by(4) {
            assert_eq!(peek(&s, offset), 0, "{offset:#x}");
        }
        poke(&s, 0x00, u32::MAX);
        assert_eq!(peek(&s, 0x00), C0_CFGR1_MASK, "CFGR1's defined bits");
        assert_eq!(C0_CFGR1_MASK, 0x01df_00fb);
        poke(&s, 0x08, u32::MAX);
        assert_eq!(peek(&s, 0x08), 0, "no EXTICR on a C0");
        poke(&s, 0x18, u32::MAX);
        assert_eq!(peek(&s, 0x18), 1, "CFGR2: LOCKUP_LOCK");
        poke(&s, 0x3c, u32::MAX);
        assert_eq!(peek(&s, 0x3c), 0x0fff, "CFGR3: PINMUX0..5");
        poke(&s, 0x80, u32::MAX);
        assert_eq!(peek(&s, 0x80), 0, "ITLINE0 is read-only");
        let built = Syscfg::new(&Props::new().with("variant", Value::from("c0")));
        assert_eq!(built.map(|s| s.variant()).ok(), Some(Variant::C0));
    }

    #[test]
    fn the_mem_mode_inputs_set_the_reset_value_and_only_at_a_reset() {
        let s = Syscfg::build(Variant::C0, 6, 0);
        let ids = WireIdAllocator::new();
        let (a, b) = (ids.alloc(), ids.alloc());
        let bit0 = Device::sink(&s, "mem-mode0", &[a]).expect("mem-mode0");
        let bit1 = Device::sink(&s, "mem-mode1", &[b]).expect("mem-mode1");
        assert!(Device::sink(&s, "mem-mode2", &[a]).is_none());
        // System memory: 01.
        bit0.sink.set_level(a, bit0.line, Level::High);
        assert_eq!(s.mem_mode(), 0, "latched at reset, not on the edge");
        Device::reset(&s, ResetKind::Warm);
        assert_eq!(s.mem_mode(), 1);
        // SRAM: 11, again only from the next reset.
        bit1.sink.set_level(b, bit1.line, Level::High);
        assert_eq!(s.mem_mode(), 1);
        Device::reset(&s, ResetKind::Cold);
        assert_eq!(s.mem_mode(), 3);
        // Software still moves it after reset (RM0490 §3.1.1).
        poke(&s, 0x00, 0);
        assert_eq!(s.mem_mode(), 0);
        // Unwired, `memrmp-reset` decides as before.
        let plain = Syscfg::build(Variant::C0, 6, 3);
        Device::reset(&plain, ResetKind::Cold);
        assert_eq!(plain.mem_mode(), 3);
    }

    #[test]
    fn a_c0_mem_mode_moves_the_boot_alias() {
        use crate::core::space::RamStore;

        const FLASH: u64 = 0x0800_0000;
        const SRAM: u64 = 0x2000_0000;
        let s = Arc::new(Syscfg::build_with_boot(
            Variant::C0,
            6,
            0,
            0x1000,
            [
                FLASH, NO_SOURCE, FLASH, SRAM, NO_SOURCE, NO_SOURCE, NO_SOURCE, NO_SOURCE,
            ],
        ));
        let space = Arc::new(AddressSpace::new("mem", 32));
        {
            let mut topo = space.topology();
            topo.map(
                Arc::new(Region::ram("flash", Arc::new(RamStore::new(0x1000)))) as RegionRef,
                FLASH,
            )
            .unwrap();
            topo.map(
                Arc::new(Region::ram("sram", Arc::new(RamStore::new(0x1000)))) as RegionRef,
                SRAM,
            )
            .unwrap();
            topo.map(Device::region(s.as_ref(), "boot").unwrap(), 0)
                .unwrap();
            topo.map(Arc::clone(&s.region), 0x4001_0000).unwrap();
        }
        bind_boot(&s, &space);
        assert_eq!(s.boot_target(), Some(FLASH));
        let attrs = MemAttrs::DEFAULT;
        // MEM_MODE = 11, with PA11_RMP beside it: SRAM at zero.
        space.write(0x4001_0000, Width::U32, 0x0b, attrs).unwrap();
        assert_eq!(s.boot_target(), Some(SRAM));
        // 10 is the main flash again (RM0490 §9.1.1).
        space.write(0x4001_0000, Width::U32, 0x02, attrs).unwrap();
        assert_eq!(s.boot_target(), Some(FLASH));
    }

    #[test]
    fn a_c0_snapshot_round_trips_to_identical_state() {
        let saved = Syscfg::build(Variant::C0, 6, 0);
        poke(&saved, 0x00, 0x0010_0018);
        poke(&saved, 0x18, 1);
        poke(&saved, 0x3c, 0x0a5);
        let save = |s: &Syscfg| {
            let mut shape = MachineShape::new();
            shape.add_device("syscfg", CLASS_NAME).unwrap();
            let mut w = StateWriter::new(shape);
            {
                let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
                Device::save(s, &mut chunk).unwrap();
            }
            w.to_vec().unwrap()
        };
        let bytes = save(&saved);
        let restored = Syscfg::build(Variant::C0, 6, 0);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        assert_eq!(save(&restored), bytes, "identical state");
        for offset in [0x00, 0x18, 0x3c] {
            assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
        }
        // Another variant does not load it.
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        assert!(Device::load(&Syscfg::build(Variant::Wb, 6, 0), &mut chunk.reader()).is_err());
    }

    #[test]
    fn an_h7_has_pmcr_exticr_the_compensation_cell_and_the_user_registers() {
        let s = Syscfg::new(
            &Props::new()
                .with("variant", Value::from("h7"))
                .with("package", Value::from(2u64)),
        )
        .expect("an H7 SYSCFG");
        assert_eq!(s.variant(), Variant::H7);
        assert_eq!(s.variant().register_bytes(), 0x400);
        // No MEMRMP: the boot address is an option byte.
        poke(&s, 0x00, u32::MAX);
        assert_eq!(peek(&s, 0x00), 0);
        poke(&s, 0x04, u32::MAX);
        assert_eq!(peek(&s, 0x04), 0x0fe0_03ff, "PMCR's bits");
        // EXTICR is where an F4 has it, four bits a line.
        poke(&s, 0x14, 0x2000);
        assert_eq!(peek(&s, 0x14), 0x2000);
        assert_eq!(s.selected_port(15), Some(2));
        // CFGR's locks are set-only.
        poke(&s, 0x18, 0x8000);
        poke(&s, 0x18, 0);
        assert_eq!(peek(&s, 0x18), 0x8000);
        // The compensation cell is ready once it is enabled, which is what
        // HAL_EnableCompensationCell waits on.
        assert_eq!(peek(&s, 0x20), 0);
        poke(&s, 0x20, 1);
        assert_eq!(peek(&s, 0x20), 0x101);
        poke(&s, 0x28, 0x1ff);
        assert_eq!(peek(&s, 0x28), 0xff);
        // PWRCR.ODEN, on the way to VOS0.
        poke(&s, 0x2c, 1);
        assert_eq!(peek(&s, 0x2c), 1);
        // Read-only identification.
        assert_eq!(peek(&s, 0x124), 2, "TQFP144");
        poke(&s, 0x124, 0);
        assert_eq!(peek(&s, 0x124), 2);
        assert_eq!(peek(&s, 0x300), 0x00aa_0001, "RDP level 0, banks unswapped");
        assert_eq!(peek(&s, 0x308) >> 16, 0x0800, "BOOT_ADD0");
        assert_eq!(peek(&s, 0x30c), 0x1ff0, "BOOT_ADD1");
        // `package` belongs to the H7.
        assert!(Syscfg::new(&Props::new().with("package", Value::from(2u64))).is_err());
    }

    #[test]
    fn an_h7_snapshot_round_trips_to_identical_state() {
        let saved = Syscfg::build(Variant::H7, 11, 0);
        poke(&saved, 0x04, 0x0000_0101);
        poke(&saved, 0x08, 0x4321);
        poke(&saved, 0x18, 0x0004);
        poke(&saved, 0x20, 0x0001_0001);
        poke(&saved, 0x28, 0x77);
        poke(&saved, 0x2c, 1);
        let save = |s: &Syscfg| {
            let mut shape = MachineShape::new();
            shape.add_device("syscfg", CLASS_NAME).unwrap();
            let mut w = StateWriter::new(shape);
            {
                let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
                Device::save(s, &mut chunk).unwrap();
            }
            w.to_vec().unwrap()
        };
        let bytes = save(&saved);
        let restored = Syscfg::build(Variant::H7, 11, 0);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        assert_eq!(save(&restored), bytes, "identical state");
        for offset in [0x04, 0x08, 0x18, 0x20, 0x28, 0x2c] {
            assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
        }
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        assert!(Device::load(&Syscfg::build(Variant::F4, 11, 0), &mut chunk.reader()).is_err());
    }

    #[test]
    fn a_dual_core_h7_mirrors_bcm4_bcm7_and_the_m4s_boot_addresses() {
        use crate::core::props::Value;
        let h7 = |cores: u64| {
            Props::new()
                .with("variant", Value::from("h7"))
                .with("cores", Value::from(cores))
        };
        let s = Syscfg::new(&h7(2)).unwrap();
        assert_eq!(peek(&s, 0x304), 0x0001_0001, "UR1: BCM7, BCM4");
        assert_eq!(peek(&s, 0x30c), 0x0810_1ff0, "UR3: BCM4_ADD0, BCM7_ADD1");
        assert_eq!(peek(&s, 0x310), 0x0000_1000, "UR4: BCM4_ADD1");
        assert_eq!(peek(&s, 0x308), 0x0800_0000, "UR2: BCM7_ADD0, as BOOT_ADD0");
        let held = Syscfg::new(&h7(2).with("boot-cm4", Value::from(false))).unwrap();
        assert_eq!(peek(&held, 0x304), 0x0001_0000, "UR1: BCM7 alone");
        // The single-core part's mirrors are unchanged, and the dual-core
        // properties are the H7's.
        let single = Syscfg::new(&h7(1)).unwrap();
        assert_eq!(peek(&single, 0x304), 0);
        assert_eq!(peek(&single, 0x30c), 0x0000_1ff0);
        assert!(Syscfg::new(&h7(1).with("boot-cm4", Value::from(true))).is_err());
        assert!(Syscfg::new(&h7(3)).is_err());
        let f4 = Props::new()
            .with("variant", Value::from("f4"))
            .with("cores", Value::from(2u64));
        assert!(Syscfg::new(&f4).is_err());
    }
}
