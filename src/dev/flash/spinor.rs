//! SPI NOR flash: a Winbond **W25Q**-class serial part, on the SPI bus — or,
//! with `family = "n25q"`, a Micron **N25Q**-class one (see *The Micron N25Q*
//! below).
//!
//! This is the same silicon as [`super::cfi`] with a different front door. The
//! three properties that make a NOR part a *device* rather than memory with
//! another name are unchanged, and a model that drops any one of them lets
//! firmware succeed at something the chip would have refused:
//!
//! 1. **A program can only clear bits.** Writing `0xf0` over `0x0f` leaves
//!    `0x00`. Every fault-tolerant-write scheme depends on it.
//! 2. **Setting bits takes an erase, and an erase takes a whole granule** — a
//!    4 KiB sector, a 32 KiB half block, a 64 KiB block, or the chip.
//! 3. **The array is not always what a read returns.** After `05h` the part
//!    answers with its status register until the chip select rises, and
//!    firmware polls exactly that window.
//!
//! What is different is the *interface*. A CFI part is a parallel bus: an
//! address and a data word arrive together and a command is a write cycle.
//! A serial part has neither — it has one chip select, one clock and one data
//! line, and **a command is a frame**: an opcode byte, some address bytes, some
//! dummy bytes, then a data stream, all delimited by the chip select. So the
//! interesting state here is a *position in a frame*, and the interesting rule
//! is the datasheet's own:
//!
//! > If the chip select is driven high before the instruction is complete, the
//! > instruction is not executed.
//!
//! which is why every mutating command is **staged** while the frame runs and
//! applied in [`SpiSlave::select`] when CS rises, never when its last byte
//! lands. A snapshot taken mid-frame therefore carries a page-program buffer
//! that has been latched and not committed, exactly as the silicon would hold
//! it.
//!
//! # This is an [`SpiSlave`], not a bus device
//!
//! It has no memory-mapped region of its own. It answers whatever clocks it —
//! the generic [`spi.controller`](crate::bus::spi::controller), an
//! [`stm32.spi`](crate::dev::stm32::spi), an
//! [`stm32.octospi`](crate::dev::stm32::octospi) in either of its modes, or a
//! guest bit-banging GPIO pins — because [`SlavePins`] gives the word-level
//! model its bit-level front end for free (`docs/buses/low-speed.md`).
//!
//! # Lines, clocks and bytes
//!
//! The dual and quad commands (`3Bh`, `BBh`, `6Bh`, `EBh`) exist on this part
//! because everything real uses them, and they are decoded here: the opcode is
//! accepted, the address, mode and dummy phases are consumed, the `QE` bit
//! gates the quad ones on a W25Q, and the **byte stream is exactly right**.
//! What is not modelled is that their address and data phases take a half or
//! a quarter of the clocks, so every command here costs single-line time.
//!
//! The fabric moves bytes, and [`SpiSlave::transfer_wide`] says how many lines
//! each one went out on. Every opcode here is a one-line opcode and an address
//! or data byte is a byte at any width, so only the **mode and dummy phases**
//! read it: the datasheet counts them in *clocks*, and a byte on `n` lines is
//! `8 / n` clocks. Counting clocks is what keeps this part agreeing with every
//! controller about where the data starts, whatever width the controller
//! clocks its dummy phase at — `stm32.quadspi` and `stm32.octospi` at the data
//! phase's width, `k210.spi` and `samd51.qspi` at the address phase's, a
//! one-line controller at one (§8.1.3, Instruction Set Table 2):
//!
//! | Command | Datasheet | Clocks here | Bytes, quad / dual / single |
//! | --- | --- | --- | --- |
//! | `0Bh`, `3Bh`, `6Bh` | 8 dummy clocks | 8 | 4 / 2 / 1 |
//! | `BBh` | 4 mode clocks on two lines, no dummy | 4 | — / 1 / — |
//! | `EBh` | 2 mode clocks on four lines, then 4 dummy clocks | 6 | 3 / — / — |
//!
//! A byte that runs past the last dummy clock still ends the phase: a
//! controller that agrees with the datasheet never sends one.
//!
//! **`M7-M0` has no effect on this part.** The `JV` generation dropped the
//! `FV`'s continuous-read latch: the datasheet's only statements about the
//! mode byte are the three notes saying it "should be set to `Fxh`", and there
//! is no paragraph anywhere letting a following frame omit its opcode. It is
//! consumed and discarded here, and a model that latched it would be inventing
//! an `FV` behaviour this part does not have.
//!
//! # The Micron N25Q
//!
//! `family = "n25q"`, which is also what `manufacturer = 0x20` means when the
//! machine file names no family. The array, the framing and the shared
//! instructions are the same; what differs is what firmware written for the
//! part depends on:
//!
//! * **No `QE` bit.** The quad and dual reads (`6Bh`, `EBh`, `3Bh`, `BBh`) and
//!   programs (`32h`, `12h`, `A2h`, `D2h`) are always accepted, each in the
//!   protocols the Command Set table gives it: the dual ones not in quad I/O,
//!   the quad ones not in dual I/O, `03h` and `9Eh`/`9Fh` in extended SPI
//!   only.
//! * **Dummy clocks from the volatile configuration register.** VCR bits 7:4
//!   (`85h`/`81h`), `0000` and `1111` both meaning the default: 8 clocks, or
//!   10 for `EBh` and for every fast read in quad I/O protocol (Command Set
//!   table, note 5; the SFDP table's 1-4-4 entry, nine dummy clocks and one
//!   mode clock, agrees). There is no separate mode byte; the clocks count as
//!   on a W25Q, so `EBh`'s default ten are the one quad alternate byte (two
//!   clocks) and eight dummy cycles a driver programs.
//! * **XIP.** With VCR bit 3 clear, a fast read whose first dummy clock has
//!   `0` on DQ0 (the XIP confirmation bit, bit `8 - lines` of the first dummy
//!   byte) makes every following frame that read with no instruction: the
//!   address comes first. A `1` there ends it and sets VCR bit 3 again. NVCR
//!   bits 11:9 start the part in XIP at power-on and reset.
//! * **The protocol bits.** EVCR bits 7 and 6 (`65h`/`61h`) select quad or
//!   dual I/O at once; the opcode is still one byte here, so what they change
//!   is the data width, the default dummy count and which commands are taken.
//! * **The nonvolatile configuration register** (`B5h`/`B1h`, two bytes, least
//!   significant first) is what a reset loads the volatile pair from, and
//!   bit 0 clear locks it for good. It survives [`Device::reset`].
//! * **One status register.** `01h` takes one byte, bits 7:2: `SRWD`, `BP3`,
//!   `TB`, `BP2..BP0`; the protected area is 2^(n-1) 64 KiB sectors at the top
//!   or, with `TB`, the bottom. `70h` reads the flag status register — ready,
//!   and the program, erase and protection error bits a refused program or
//!   erase sets — and `50h` clears it rather than enabling a volatile status
//!   write. VCR bits 1:0 wrap a read inside 16, 32 or 64 bytes.
//!
//! Not modelled on an N25Q: the 20-byte `9Fh` answer (three bytes repeat, as
//! on a W25Q), `AFh`, the lock register (`E8h`/`E5h`), the OTP array (`4Bh` is
//! ignored), suspend and resume, the 4-4-4 instruction phase (an opcode is one
//! byte whatever the protocol), "basic XIP" parts, and `RST#`.
//!
//! # Time
//!
//! **Deliberately zero**, as [`super::cfi`] chose and for one more reason
//! besides. A program or an erase completes inside the frame that commits it,
//! so `BUSY` reads clear the moment firmware polls it.
//!
//! * The polling loop firmware actually writes — `05h` until bit 0 clears —
//!   terminates immediately here instead of after the datasheet's 400 ms, and
//!   nothing else a guest can do tells the difference.
//! * A busy window needs a scheduler event, and an event needs a clock domain.
//!   The part has no clock input worth the name: `SCK` is the *master's*, and
//!   the internal program/erase timer is an on-die oscillator no board wires
//!   and no device tree describes. Giving this device a domain would mean
//!   inventing a crystal for it.
//! * And a serial slave is reached **from inside its controller's own
//!   catch-up** — [`SpiSlave::transfer`] runs under [`Device::advance_to`] — so
//!   a busy window would have to arm an event from a re-entrant position the
//!   lazy seam deliberately refuses. That is not a thing to work around
//!   quietly.
//!
//! The status register still reports what a real part would, and a guest that
//! needs a real busy window should say so and this device will grow a domain.
//!
//! # Where the bytes live between runs
//!
//! As [`super::cfi`], and through the same seam. The machine file names a
//! media slot (`image = "firmware"`) and the run decides what is behind it:
//!
//! * `--media firmware=app.bin` copies the file's bytes into the array. What
//!   the guest programs stays in the session (and in a machine snapshot) and
//!   the file is never touched — the default, and the safe one;
//! * `--drive firmware=flash.bin` installs the file as a
//!   [`Medium`]. The array is filled from it, and
//!   [`Device::flush`] — what a run ends with — writes the array back if a
//!   program or an erase changed it. The file is the whole part, so it has to
//!   be exactly the part's size (`,new=4M` creates one); a file opened `,ro`
//!   that the guest then programs is an error at the end of the run rather
//!   than a silent loss.
//!
//! The array stays a [`RamStore`] either way, because a controller may map
//! it as memory ([`SpiSlave::memory`]) and execute from it.
//!
//! # Sources
//!
//! * **Winbond W25Q128JV** *3V 128M-bit serial flash memory with dual/quad SPI*,
//!   **revision F (27 March 2018)**, cross-checked against revision H — the
//!   instruction set tables (§8.1.2, §8.1.3), the identification bytes
//!   (§8.1.1), the three status registers (§7.1) and their protection table
//!   (§7.1.9), the page-program wrap rule (§8.2.13), the erase instructions
//!   (§8.2.15-§8.2.18), the "instruction is not executed" framing rule (§8 and
//!   §8.2.13), what a busy part answers (§8.2.6), deep power-down (§8.2.21),
//!   the `66h`/`99h` reset (§8.2.37) and the power-up state (§6.5). The
//!   W25Q64JV/W25Q32JV/W25Q16JV differ only in the density and the capacity
//!   byte, which are properties here.
//!
//!   Two of that datasheet's facts are easy to get backwards and are asserted
//!   in the tests: the legacy device id `90h` returns is **one less** than the
//!   capacity byte `9Fh` returns (`17h` against `18h`), and the memory-type
//!   byte is an **ordering option rather than a density** — `40h` is the
//!   `-IQ`/`-JQ` part whose `QE` bit is fixed set, `70h` the `-IM`/`-JM` part
//!   whose `QE` powers up clear and is programmable (§11, Ordering
//!   Information).
//! * **Micron N25Q128A** *128Mb, Multiple I/O Serial Flash Memory*,
//!   `n25q_128mb_1_8v_65nm.pdf` Rev. M (06/2013) — the 1.8 V sibling of the
//!   3 V N25Q128A on the STM32F469I-DISCO, with the same command set and
//!   registers: the Command Set table and its notes, the status, flag status,
//!   nonvolatile, volatile and enhanced volatile configuration register
//!   tables, the Protected Area Sizes tables, the read command figures, the
//!   SFDP parameter table, and the XIP Mode chapter.
//! * **JEDEC JEP106** for the manufacturer identifiers, `EFh` (bank 1) for
//!   Winbond and `20h` for Micron.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{
    BitOrder, ChipSelect, Format, Lines, MAX_CHIP_SELECTS, MemoryArray, Mode, SlavePins, SpiSlave,
    buses, pin as spi_pin,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::RamStore;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{WireId, WireSource};
use crate::dev::medium::{self, Medium, Snapshot};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "flash.spinor";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// v2 appended the [`SlavePins`] shift register (`ROADMAP.md` §4.5). v1 saved
/// the command decoder and the array and left the bit-level shifter at
/// power-on, so a snapshot taken part way through a word restored a part that
/// had forgotten the bits already clocked in. [`migrations`] carries v1 chunks
/// forward.
///
/// v3 appended an N25Q's configuration registers, its flag status and the XIP
/// latch, after the shifter; a v2 chunk gets the factory values.
const STATE_VERSION: u32 = 3;

/// Winbond's JEDEC manufacturer identifier (JEP106, bank 1 code `EFh`).
pub const WINBOND: u8 = 0xef;

/// The memory-type byte a W25Q…JV returns in standard SPI: `40h`.
pub const TYPE_W25Q: u8 = 0x40;

/// The programming page, in bytes. Every W25Q part uses 256.
pub const PAGE: u64 = 256;

/// The smallest erase granule: the 4 KiB sector of `20h`.
pub const SECTOR: u64 = 4 * 1024;

/// The 32 KiB half block of `52h`.
pub const HALF_BLOCK: u64 = 32 * 1024;

/// The 64 KiB block of `D8h`.
pub const BLOCK: u64 = 64 * 1024;

/// The size a machine file gets when it does not say: 16 MiB, a W25Q128.
pub const DEFAULT_SIZE: u64 = 16 * 1024 * 1024;

// ---------------------------------------------------------------------------
// the instruction set (W25Q128JV §8.1)
// ---------------------------------------------------------------------------

/// Write Enable: sets `WEL`, without which nothing can be programmed or erased.
const CMD_WRITE_ENABLE: u8 = 0x06;
/// Volatile SR Write Enable: `01h` after this writes the volatile status bits.
const CMD_VOLATILE_SR_WRITE_ENABLE: u8 = 0x50;
/// Write Disable: clears `WEL`.
const CMD_WRITE_DISABLE: u8 = 0x04;
/// Read Status Register-1.
const CMD_READ_STATUS1: u8 = 0x05;
/// Read Status Register-2.
const CMD_READ_STATUS2: u8 = 0x35;
/// Read Status Register-3.
const CMD_READ_STATUS3: u8 = 0x15;
/// Write Status Register-1. One or two data bytes; the second is SR-2.
const CMD_WRITE_STATUS1: u8 = 0x01;
/// Write Status Register-2.
const CMD_WRITE_STATUS2: u8 = 0x31;
/// Write Status Register-3.
const CMD_WRITE_STATUS3: u8 = 0x11;
/// Read Data: address, then the array at full speed.
const CMD_READ: u8 = 0x03;
/// Fast Read: address, eight dummy clocks, then the array.
const CMD_FAST_READ: u8 = 0x0b;
/// Fast Read Dual Output.
const CMD_FAST_READ_DUAL_OUT: u8 = 0x3b;
/// Fast Read Dual I/O: address on two lines, then a mode byte.
const CMD_FAST_READ_DUAL_IO: u8 = 0xbb;
/// Fast Read Quad Output. Needs `QE`.
const CMD_FAST_READ_QUAD_OUT: u8 = 0x6b;
/// Fast Read Quad I/O: address on four lines, a mode byte, then dummies.
const CMD_FAST_READ_QUAD_IO: u8 = 0xeb;
/// Page Program: address, then up to a page of data.
const CMD_PAGE_PROGRAM: u8 = 0x02;
/// Quad Input Page Program. Same bytes, four lines.
const CMD_QUAD_PAGE_PROGRAM: u8 = 0x32;
/// Sector Erase, 4 KiB.
const CMD_SECTOR_ERASE: u8 = 0x20;
/// Block Erase, 32 KiB.
const CMD_HALF_BLOCK_ERASE: u8 = 0x52;
/// Block Erase, 64 KiB.
const CMD_BLOCK_ERASE: u8 = 0xd8;
/// Chip Erase.
const CMD_CHIP_ERASE: u8 = 0xc7;
/// The alternate encoding of Chip Erase.
const CMD_CHIP_ERASE_ALT: u8 = 0x60;
/// Read JEDEC ID: manufacturer, memory type, capacity.
const CMD_JEDEC_ID: u8 = 0x9f;
/// Read Manufacturer / Device ID, with a three-byte address.
const CMD_DEVICE_ID: u8 = 0x90;
/// The dual-I/O encoding of the same.
const CMD_DEVICE_ID_DUAL: u8 = 0x92;
/// The quad-I/O encoding of the same.
const CMD_DEVICE_ID_QUAD: u8 = 0x94;
/// Read Unique ID: four dummy bytes, then a 64-bit factory serial.
const CMD_UNIQUE_ID: u8 = 0x4b;
/// Read SFDP Register (JESD216).
const CMD_READ_SFDP: u8 = 0x5a;
/// Power-down.
const CMD_POWER_DOWN: u8 = 0xb9;
/// Release Power-down / Device ID.
const CMD_RELEASE_POWER_DOWN: u8 = 0xab;
/// Enable Reset. Only `99h` immediately after it resets the part.
const CMD_ENABLE_RESET: u8 = 0x66;
/// Reset Device.
const CMD_RESET: u8 = 0x99;
/// Enter 4-byte address mode, on parts larger than 128 Mbit.
const CMD_ENTER_4B: u8 = 0xb7;
/// Exit 4-byte address mode.
const CMD_EXIT_4B: u8 = 0xe9;

// -- the Micron N25Q's own instructions (N25Q128A, Command Set table) --------

/// `9Eh`, the N25Q's other READ ID code.
const CMD_READ_ID_ALT: u8 = 0x9e;
/// READ FLAG STATUS REGISTER.
const CMD_READ_FLAG_STATUS: u8 = 0x70;
/// CLEAR FLAG STATUS REGISTER: the N25Q's meaning of `50h`.
const CMD_CLEAR_FLAG_STATUS: u8 = 0x50;
/// READ NONVOLATILE CONFIGURATION REGISTER: two bytes, least significant first.
const CMD_READ_NVCR: u8 = 0xb5;
/// WRITE NONVOLATILE CONFIGURATION REGISTER.
const CMD_WRITE_NVCR: u8 = 0xb1;
/// READ VOLATILE CONFIGURATION REGISTER.
const CMD_READ_VCR: u8 = 0x85;
/// WRITE VOLATILE CONFIGURATION REGISTER.
const CMD_WRITE_VCR: u8 = 0x81;
/// READ ENHANCED VOLATILE CONFIGURATION REGISTER.
const CMD_READ_EVCR: u8 = 0x65;
/// WRITE ENHANCED VOLATILE CONFIGURATION REGISTER.
const CMD_WRITE_EVCR: u8 = 0x61;
/// DUAL INPUT FAST PROGRAM (1-1-2).
const CMD_DUAL_INPUT_PROGRAM: u8 = 0xa2;
/// EXTENDED DUAL INPUT FAST PROGRAM (1-2-2).
const CMD_EXT_DUAL_INPUT_PROGRAM: u8 = 0xd2;
/// EXTENDED QUAD INPUT FAST PROGRAM (1-4-4).
const CMD_EXT_QUAD_INPUT_PROGRAM: u8 = 0x12;

/// VCR bits 7:4, the dummy clock count; `0000` and `1111` both mean "the
/// default" (Volatile Configuration Register table, note 2).
const VCR_DUMMY_SHIFT: u32 = 4;
/// VCR bit 3, XIP: `0` enables it.
const VCR_XIP: u8 = 1 << 3;
/// VCR bit 2: reserved, "0b = Fixed value".
const VCR_FIXED_ZERO: u8 = 1 << 2;
/// VCR bits 1:0, the read wrap: `11` is sequential.
const VCR_WRAP_MASK: u8 = 0x03;
/// EVCR bit 7, quad I/O protocol: `0` enables it.
const EVCR_QUAD: u8 = 1 << 7;
/// EVCR bit 6, dual I/O protocol: `0` enables it.
const EVCR_DUAL: u8 = 1 << 6;
/// EVCR bit 5: reserved, "0b = Fixed value".
const EVCR_FIXED_ZERO: u8 = 1 << 5;
/// NVCR bit 0: `0` locks the register for good.
const NVCR_UNLOCKED: u16 = 1 << 0;
/// The NVCR a part leaves the factory with: every bit erased (`FFFFh`).
const NVCR_FACTORY: u16 = 0xffff;
/// The N25Q status-register bits `01h` may change: `SRWD`, `BP3`, `TB` and
/// `BP2..BP0` (bits 7:2). Bits 1:0 are `WEL` and `WIP`.
const N25Q_SR_WRITABLE: u8 = 0xfc;
/// N25Q status bit 6, `BP3`.
const N25Q_SR_BP3: u8 = 1 << 6;
/// Flag status bit 7: the program/erase controller is ready.
const FSR_READY: u8 = 1 << 7;
/// Flag status bit 5: an erase failed or hit a protected sector.
const FSR_ERASE_ERROR: u8 = 1 << 5;
/// Flag status bit 4: a program failed or hit a protected sector.
const FSR_PROGRAM_ERROR: u8 = 1 << 4;
/// Flag status bit 1: a program or erase hit the protected area.
const FSR_PROTECTION_ERROR: u8 = 1 << 1;

// -- status register bits (W25Q128JV §7.1) ----------------------------------

/// SR-1 bit 0, `BUSY`: an erase or program is in progress. See the module docs
/// for why this model never leaves it set.
const SR1_BUSY: u8 = 1 << 0;
/// SR-1 bit 1, `WEL`: a write is enabled. Cleared by every completed write.
const SR1_WEL: u8 = 1 << 1;
/// SR-1 bits 4:2, `BP2..BP0`: how much of the array is protected.
const SR1_BP_SHIFT: u32 = 2;
/// And their mask, once shifted down.
const SR1_BP_MASK: u8 = 0x07;
/// SR-1 bit 5, `TB`: the protected range is at the bottom rather than the top.
const SR1_TB: u8 = 1 << 5;
/// SR-1 bit 6, `SEC`: the protected range is counted in 4 KiB sectors.
const SR1_SEC: u8 = 1 << 6;
/// SR-1 bit 7, `SRP` (S7): with `WP#` low, the status register itself is
/// locked. The datasheet calls it `SRP`, not `SRP0` — `SRP0`/`SRP1` is other
/// vendors' spelling, and §7.1.1's companion bit is `SRL` in SR-2.
const SR1_SRP: u8 = 1 << 7;
/// The SR-1 bits `01h` may change. `BUSY` and `WEL` are the part's own.
const SR1_WRITABLE: u8 = SR1_BP_MASK << SR1_BP_SHIFT | SR1_TB | SR1_SEC | SR1_SRP;

/// SR-2 bit 0, `SRL` (S8): status-register lock.
const SR2_SRL: u8 = 1 << 0;
/// SR-2 bit 1, `QE` (S9): quad enable. Without it `6Bh`, `EBh` and `32h` are
/// refused.
const SR2_QE: u8 = 1 << 1;
/// SR-2 bit 6, `CMP` (S14): complement the protected range.
const SR2_CMP: u8 = 1 << 6;
/// The SR-2 bits `31h` may change: `SRL`, `QE`, the three security-register
/// lock bits and `CMP`. `SUS` (S15) is the part's own status.
const SR2_WRITABLE: u8 = 0x7f;

/// SR-3 bit 0, `ADS`: the part is in 4-byte address mode. Read-only; `B7h` and
/// `E9h` move it.
///
/// **Not a W25Q128JV bit.** That part is 24-bit addressed and its §7.1 shows
/// S16 and S17 reserved; `ADS`/`ADP` belong to the 256 Mbit and larger family
/// members. They are here because `size` may name one of those, and a part
/// configured for three-byte addressing simply never sets them.
const SR3_ADS: u8 = 1 << 0;
/// SR-3 bit 1, `ADP`: the mode the part powers up in. See [`SR3_ADS`].
const SR3_ADP: u8 = 1 << 1;
/// SR-3 bit 2, `WPS` (S18): write protection selection — the individual block
/// locks rather than the `BP` scheme. Stored and read back; this model always
/// applies the `BP` scheme, and says so in the class summary.
const SR3_WPS: u8 = 1 << 2;
/// SR-3 bits 6:5, `DRV1`/`DRV0` (S22, S21): output drive strength. `11` is the
/// factory default and means 25% (§7.1.6).
const SR3_DRV: u8 = 3 << 5;
/// The SR-3 bits `11h` may change: the drive strength and `WPS`. `ADS` is a
/// status rather than a setting, and the rest is reserved.
const SR3_WRITABLE: u8 = SR3_DRV | SR3_WPS;

/// What an undriven, pulled-up MISO reads as, and what this part presents when
/// it has nothing to say.
const IDLE_BYTE: u8 = 0xff;

/// Which vendor's command set and register file the part has.
///
/// The two families share the frame shape, the array semantics and most
/// opcodes, and differ in exactly the places firmware notices: how the quad
/// commands are enabled, where the dummy count comes from, and what `50h` and
/// `01h` mean.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Family {
    /// Winbond W25Q: three status registers, quad commands gated on `QE`,
    /// fixed dummy counts.
    W25q,
    /// Micron N25Q: one status register, a flag status register, quad and
    /// dual commands always accepted, dummy clocks from the volatile
    /// configuration register, XIP, and the protocol bits of the enhanced
    /// volatile configuration register.
    N25q,
}

impl Family {
    /// The `family` property's spelling.
    fn parse(name: &str) -> Option<Family> {
        match name {
            "w25q" => Some(Family::W25q),
            "n25q" => Some(Family::N25q),
            _ => None,
        }
    }
}

/// Micron's JEDEC manufacturer identifier (JEP106, bank 1 code `20h`): what
/// picks the N25Q command set when the machine file names no `family`.
pub const MICRON: u8 = 0x20;

fn config(message: String) -> Error {
    Error::Config {
        at: CLASS_NAME.to_string(),
        message,
    }
}

// ---------------------------------------------------------------------------
// where a frame is
// ---------------------------------------------------------------------------

/// Which part of the current frame the next byte belongs to.
///
/// This is the whole difference between a serial part and a parallel one: a
/// command is a *position*, and the position is what a snapshot has to carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Waiting for the instruction byte.
    Opcode,
    /// Collecting address bytes.
    Address,
    /// Consuming mode or dummy bytes.
    Dummy,
    /// Streaming data, in whichever direction [`Stream`] says.
    Data,
    /// An instruction this part does not implement. Everything to the next
    /// rising edge of CS is discarded, which is what the silicon does.
    Ignored,
}

impl Phase {
    const fn tag(self) -> u8 {
        match self {
            Phase::Opcode => 0,
            Phase::Address => 1,
            Phase::Dummy => 2,
            Phase::Data => 3,
            Phase::Ignored => 4,
        }
    }

    fn from_tag(tag: u8) -> Result<Phase> {
        match tag {
            0 => Ok(Phase::Opcode),
            1 => Ok(Phase::Address),
            2 => Ok(Phase::Dummy),
            3 => Ok(Phase::Data),
            4 => Ok(Phase::Ignored),
            other => Err(Error::State(format!("{other} is not an SPI flash phase"))),
        }
    }
}

/// What the data phase of the current frame carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stream {
    /// Nothing; the part drives the idle level.
    None,
    /// The array, from `addr` upwards, wrapping at the end of the part.
    Array,
    /// One status register, repeated for as long as the master clocks.
    Status(u8),
    /// Manufacturer, memory type, capacity — repeating (`9Fh`).
    JedecId,
    /// Manufacturer and device id, alternating (`90h`).
    DeviceId,
    /// The 64-bit factory serial (`4Bh`).
    UniqueId,
    /// The SFDP window. See [`Stream::Sfdp`]'s use below: this part reports no
    /// table.
    Sfdp,
    /// Incoming page-program data.
    Program,
    /// Incoming status-register bytes.
    StatusIn,
    /// The device id alone, repeated — what `ABh` answers with after its three
    /// dummy bytes. Distinct from [`Stream::DeviceId`], which alternates with
    /// the manufacturer because `90h` does.
    JustDeviceId,
}

impl Stream {
    const fn tag(self) -> u8 {
        match self {
            Stream::None => 0,
            Stream::Array => 1,
            Stream::Status(_) => 2,
            Stream::JedecId => 3,
            Stream::DeviceId => 4,
            Stream::UniqueId => 5,
            Stream::Sfdp => 6,
            Stream::Program => 7,
            Stream::StatusIn => 8,
            Stream::JustDeviceId => 9,
        }
    }

    fn from_tag(tag: u8, which: u8) -> Result<Stream> {
        match tag {
            0 => Ok(Stream::None),
            1 => Ok(Stream::Array),
            2 => Ok(Stream::Status(which)),
            3 => Ok(Stream::JedecId),
            4 => Ok(Stream::DeviceId),
            5 => Ok(Stream::UniqueId),
            6 => Ok(Stream::Sfdp),
            7 => Ok(Stream::Program),
            8 => Ok(Stream::StatusIn),
            9 => Ok(Stream::JustDeviceId),
            other => Err(Error::State(format!("{other} is not an SPI flash stream"))),
        }
    }
}

/// A command that has been received in full and will take effect when the chip
/// select rises — and only then.
///
/// The datasheet's rule, and the reason this type exists rather than the
/// commands applying where their last byte lands: an instruction interrupted by
/// CS going high **is not executed**. A snapshot in the middle of one restores
/// a part with the same half-issued command, which is what the silicon holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Staged {
    /// Nothing to do.
    None,
    /// `06h` — set `WEL`.
    WriteEnable,
    /// `50h` — set `WEL` for a volatile status-register write. Modelled
    /// identically: this part has no separate non-volatile status latch.
    VolatileWriteEnable,
    /// `04h` — clear `WEL`.
    WriteDisable,
    /// `02h`/`32h` — program the staged page at this base.
    Program {
        /// The start of the 256-byte page the frame addressed.
        base: u64,
    },
    /// `20h`/`52h`/`D8h`/`C7h` — erase this span, aligned down.
    Erase {
        /// Where the granule starts.
        base: u64,
        /// How long it is. The whole part, for a chip erase.
        span: u64,
    },
    /// `01h`/`31h`/`11h` — take the staged bytes into the status registers.
    WriteStatus {
        /// Which register the opcode named, 1 to 3.
        first: u8,
    },
    /// `B9h`.
    PowerDown,
    /// `ABh`.
    ReleasePowerDown,
    /// `66h` — arm the reset. Only `99h` immediately after it does anything.
    EnableReset,
    /// `99h`.
    Reset,
    /// `B7h`/`E9h` — enter or leave 4-byte address mode.
    AddressBytes {
        /// 3 or 4.
        bytes: u8,
    },
    /// `50h` on an N25Q — clear the flag status register's error bits.
    ClearFlagStatus,
}

impl Staged {
    const fn tag(self) -> u8 {
        match self {
            Staged::None => 0,
            Staged::WriteEnable => 1,
            Staged::VolatileWriteEnable => 2,
            Staged::WriteDisable => 3,
            Staged::Program { .. } => 4,
            Staged::Erase { .. } => 5,
            Staged::WriteStatus { .. } => 6,
            Staged::PowerDown => 7,
            Staged::ReleasePowerDown => 8,
            Staged::EnableReset => 9,
            Staged::Reset => 10,
            Staged::AddressBytes { .. } => 11,
            Staged::ClearFlagStatus => 12,
        }
    }
}

/// The 256-byte page-program latch.
///
/// Held as an accumulator rather than a list of latched bytes so that its size
/// is bounded whatever the master clocks: the datasheet says a program that
/// runs past the end of a page **wraps to the start of the same page**, so a
/// master that clocks a megabyte writes the same 256 bytes over and over. AND
/// is idempotent and commutes, so accumulating is not merely a compression of
/// the byte list — it is the same answer.
#[derive(Clone)]
struct PageLatch {
    /// What each byte of the page will be ANDed with.
    data: [u8; PAGE as usize],
    /// Which of them the frame actually latched. An untouched byte is left
    /// alone, which is what a short page program does.
    touched: [bool; PAGE as usize],
    /// Where the next byte lands. Wraps within the page.
    at: u8,
    /// How many bytes have been latched, saturating. Only "was there at least
    /// one" matters, and a `bool` would read as if it did not count.
    latched: u32,
}

impl fmt::Debug for PageLatch {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PageLatch")
            .field("at", &self.at)
            .field("latched", &self.latched)
            .finish_non_exhaustive()
    }
}

impl PageLatch {
    fn new() -> PageLatch {
        PageLatch {
            data: [0xff; PAGE as usize],
            touched: [false; PAGE as usize],
            at: 0,
            latched: 0,
        }
    }

    fn reset(&mut self, start: u8) {
        self.data = [0xff; PAGE as usize];
        self.touched = [false; PAGE as usize];
        self.at = start;
        self.latched = 0;
    }

    fn push(&mut self, byte: u8) {
        let at = usize::from(self.at);
        self.data[at] &= byte;
        self.touched[at] = true;
        self.at = self.at.wrapping_add(1);
        self.latched = self.latched.saturating_add(1);
    }
}

// ---------------------------------------------------------------------------
// the part
// ---------------------------------------------------------------------------

/// Everything the guest can see or change.
#[derive(Debug, Clone)]
struct State {
    phase: Phase,
    stream: Stream,
    /// The byte the part is presenting on MISO *now*. Full duplex: what
    /// [`SpiSlave::transfer`] returns is what was already here when the word
    /// began, never a reply to it.
    out: u8,
    /// The address the frame is working at.
    addr: u64,
    /// How many address bytes have arrived.
    got: u8,
    /// How many mode or dummy **clocks** are still to come. A byte on `n`
    /// lines is `8 / n` of them.
    dummy: u8,
    /// The granule an erase opcode named, waiting for its address. Zero when
    /// the frame is not an erase — which is also why an erase whose address
    /// never finished stages nothing.
    span: u64,
    /// How far into a repeating identifier response the master has clocked.
    count: u64,
    sr1: u8,
    sr2: u8,
    sr3: u8,
    /// Deep power-down. Only `ABh` is answered while it is set.
    powered_down: bool,
    /// `66h` was the last completed frame, so `99h` will reset the part.
    reset_armed: bool,
    /// What the rising edge of CS will do.
    staged: Staged,
    /// Status-register bytes latched by `01h`/`31h`/`11h`.
    sr_in: [u8; 3],
    /// How many of them arrived.
    sr_in_len: u8,
    /// The page-program latch.
    page: PageLatch,
    // -- the N25Q's registers; inert on a W25Q --------------------------------
    /// The volatile configuration register (`85h`/`81h`).
    vcr: u8,
    /// The enhanced volatile configuration register (`65h`/`61h`).
    evcr: u8,
    /// The nonvolatile configuration register (`B5h`/`B1h`). Survives a
    /// reset; it is what the volatile pair is loaded from.
    nvcr: u16,
    /// The flag status register's error bits (`70h`, cleared by `50h`). Bit 7,
    /// ready, is always reported set: see the module docs on time.
    fsr: u8,
    /// The fast-read opcode XIP is running, or 0 when XIP is off: a frame
    /// then starts at its address, with no instruction.
    xip: u8,
    /// The fast-read opcode of the current frame, or 0.
    read_cmd: u8,
    /// The next dummy byte is the first, the one carrying the XIP
    /// confirmation bit.
    first_dummy: bool,
}

impl State {
    fn new(addr_bytes: u8, qe_fixed: bool, nvcr: u16) -> State {
        let mut state = State {
            phase: Phase::Opcode,
            stream: Stream::None,
            out: IDLE_BYTE,
            addr: 0,
            got: 0,
            dummy: 0,
            span: 0,
            count: 0,
            sr1: 0,
            // A `-IQ`/`-JQ` part has `QE` fixed set; a `-IM`/`-JM` part powers
            // up with it clear (§11, and §7.1.4's note).
            sr2: if qe_fixed { SR2_QE } else { 0 },
            // The drive strength powers up at `11`, 25% (§7.1.6). `ADP`
            // records the mode the part powers up in and `ADS` reports the one
            // it is in, so a part configured for four-byte addressing powers
            // up already there.
            sr3: SR3_DRV
                | if addr_bytes == 4 {
                    SR3_ADS | SR3_ADP
                } else {
                    0
                },
            powered_down: false,
            reset_armed: false,
            staged: Staged::None,
            sr_in: [0; 3],
            sr_in_len: 0,
            page: PageLatch::new(),
            vcr: 0,
            evcr: 0,
            nvcr,
            fsr: 0,
            xip: 0,
            read_cmd: 0,
            first_dummy: false,
        };
        state.load_configuration();
        state
    }

    /// Power-on or reset: the volatile configuration comes from the
    /// nonvolatile one (the internal configuration register figure). The
    /// dummy count is NVCR bits 15:12, XIP is on if bits 11:9 name a read,
    /// the wrap is sequential, and the protocol bits are NVCR bits 3 and 2.
    fn load_configuration(&mut self) {
        let nvcr = self.nvcr;
        let xip = match (nvcr >> 9) & 7 {
            0b000 => CMD_FAST_READ,
            0b001 => CMD_FAST_READ_DUAL_OUT,
            0b010 => CMD_FAST_READ_DUAL_IO,
            0b011 => CMD_FAST_READ_QUAD_OUT,
            0b100 => CMD_FAST_READ_QUAD_IO,
            _ => 0,
        };
        self.xip = xip;
        self.vcr = ((nvcr >> 12) as u8) << VCR_DUMMY_SHIFT
            | if xip == 0 { VCR_XIP } else { 0 }
            | VCR_WRAP_MASK;
        // EVCR bit 7 is NVCR bit 3, bit 6 bit 2, bit 4 (reset/hold) bit 4,
        // bit 3 (VPP accelerator) powers up disabled, and bits 2:0 are the
        // drive strength of NVCR bits 8:6.
        self.evcr = (((nvcr >> 3) & 1) as u8) << 7
            | (((nvcr >> 2) & 1) as u8) << 6
            | (((nvcr >> 4) & 1) as u8) << 4
            | 1 << 3
            | ((nvcr >> 6) & 7) as u8;
    }

    /// How many lines the N25Q's current protocol puts every phase on: 4 in
    /// quad I/O, 2 in dual I/O, 1 in extended SPI. Quad wins if both bits
    /// are clear (EVCR table, note 2).
    const fn protocol_lines(&self) -> u8 {
        if self.evcr & EVCR_QUAD == 0 {
            4
        } else if self.evcr & EVCR_DUAL == 0 {
            2
        } else {
            1
        }
    }

    /// How many address bytes a frame carries right now.
    const fn addr_bytes(&self) -> u8 {
        if self.sr3 & SR3_ADS != 0 { 4 } else { 3 }
    }

    /// Start a fresh frame, keeping everything that survives a chip select.
    fn begin_frame(&mut self) {
        self.phase = Phase::Opcode;
        self.stream = Stream::None;
        self.addr = 0;
        self.got = 0;
        self.dummy = 0;
        self.span = 0;
        self.count = 0;
        self.staged = Staged::None;
        self.sr_in_len = 0;
        self.out = IDLE_BYTE;
        self.read_cmd = 0;
        self.first_dummy = false;
    }
}

/// Everything both halves of the device reach.
struct Shared {
    /// The contents. A [`RamStore`] for the same reasons [`super::cfi`] uses
    /// one: byte addressed, `Sync` without `unsafe`, never handed out as a
    /// slice, so it can live in a `SharedArrayBuffer`.
    array: Arc<RamStore>,
    size: u64,
    /// The host medium the contents came from and go back to, if the run
    /// installed one (module docs, "Where the bytes live between runs").
    media: Option<Arc<dyn Medium>>,
    /// A program or an erase has changed the array since it last agreed
    /// with the medium.
    dirty: AtomicBool,
    /// How this part frames a word on the wire.
    format: Format,
    /// Manufacturer, memory type, capacity — what `9Fh` answers with.
    jedec: [u8; 3],
    /// What `90h` and `ABh` answer with.
    device_id: u8,
    /// The factory serial `4Bh` reports.
    unique_id: u64,
    /// Whether the part powers up in 4-byte address mode.
    addr_bytes: u8,
    /// Whether `QE` is fixed set, as it is on the `-IQ`/`-JQ` ordering option
    /// the `40h` memory-type byte names.
    qe_fixed: bool,
    /// `WP#` tied low: the status register cannot be written while `SRP0` is
    /// set, which is how a board makes its protection stick.
    write_protect: bool,
    /// Whose command set this is.
    family: Family,
    /// Whether the part is on a named [`SpiBus`](crate::bus::spi::SpiBus) as
    /// well as its pins: a transactional master or a mapper may then reach
    /// it there, and see it between a wired master's frames
    /// ([`SpiSlave::seen_only_through_master`]).
    on_bus: bool,
    state: Mutex<State>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("SpiNor");
        s.field("size", &self.size).field("jedec", &self.jedec);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

impl Shared {
    /// One byte of the array. Off the end reads as erased, which is what a
    /// part with fewer address pins than the master drove would return from
    /// somewhere else in the array; wrapping is the modelled behaviour and
    /// this is only the belt.
    fn byte(&self, addr: u64) -> u8 {
        self.array.read_u8(addr % self.size.max(1)).unwrap_or(0xff)
    }

    /// The protected span the status register currently describes, if any.
    ///
    /// The W25Q's status-register memory protection: `BP2..BP0` select a power
    /// of two fraction of the array — one sixty-fourth at `BP = 1`, doubling
    /// to the whole part at `BP = 7` — `TB` puts it at the bottom instead of
    /// the top, `SEC` counts it in 4 KiB sectors instead of 64 KiB blocks, and
    /// `CMP` inverts whatever the other four decided.
    fn protection(&self, state: &State) -> Option<(u64, u64)> {
        if self.family == Family::N25q {
            return self.n25q_protection(state);
        }
        let bp = (state.sr1 >> SR1_BP_SHIFT) & SR1_BP_MASK;
        let sec = state.sr1 & SR1_SEC != 0;
        let bottom = state.sr1 & SR1_TB != 0;
        let complement = state.sr2 & SR2_CMP != 0;
        let len = if bp == 0 {
            0
        } else if sec {
            // Sector granularity tops out at a 64 KiB block: BP 5, 6 and 7 all
            // protect the same amount.
            (SECTOR << (bp - 1)).min(BLOCK).min(self.size)
        } else {
            (self.size >> (7 - u32::from(bp))).min(self.size)
        };
        let plain = if len == 0 {
            None
        } else if bottom {
            Some((0, len))
        } else {
            Some((self.size - len, len))
        };
        if !complement {
            return plain;
        }
        // The complement of nothing is everything, and of everything nothing;
        // otherwise it is the rest of the array, which is contiguous because
        // the plain range always touches one end.
        match plain {
            None => Some((0, self.size)),
            Some((_, len)) if len >= self.size => None,
            Some((0, len)) => Some((len, self.size - len)),
            Some((base, _)) => Some((0, base)),
        }
    }

    /// The N25Q's scheme (Protected Area Sizes tables): `BP3..BP0` protect
    /// 2^(n-1) 64 KiB sectors — the upper 256th of a 128 Mbit part at `0001`,
    /// doubling to all of it — at the top, or at the bottom with `TB` set.
    fn n25q_protection(&self, state: &State) -> Option<(u64, u64)> {
        let bp = u32::from((state.sr1 >> SR1_BP_SHIFT) & SR1_BP_MASK)
            | if state.sr1 & N25Q_SR_BP3 != 0 { 8 } else { 0 };
        if bp == 0 {
            return None;
        }
        let len = BLOCK
            .checked_shl(bp - 1)
            .unwrap_or(self.size)
            .min(self.size);
        Some(if state.sr1 & SR1_TB != 0 {
            (0, len)
        } else {
            (self.size - len, len)
        })
    }

    /// Whether `[base, base + span)` may be programmed or erased.
    fn writable(&self, state: &State, base: u64, span: u64) -> bool {
        match self.protection(state) {
            None => true,
            Some((p_base, p_len)) => base >= p_base + p_len || base + span <= p_base,
        }
    }

    /// Present the byte the part will drive during the next word.
    fn present(&self, state: &mut State) {
        state.out = match state.stream {
            Stream::Array => self.byte(state.addr),
            // `BUSY` never sets: see the module docs.
            Stream::Status(1) => state.sr1 & !SR1_BUSY,
            Stream::Status(2) => state.sr2,
            Stream::Status(3) => state.sr3,
            Stream::Status(STATUS_FLAG) => state.fsr | FSR_READY,
            Stream::Status(STATUS_VCR) => state.vcr,
            Stream::Status(STATUS_EVCR) => state.evcr,
            // Sixteen bits, least significant byte first, then zeros
            // (READ NONVOLATILE CONFIGURATION REGISTER).
            Stream::Status(STATUS_NVCR) => match state.count {
                0 => state.nvcr as u8,
                1 => (state.nvcr >> 8) as u8,
                _ => 0,
            },
            Stream::Status(_) => IDLE_BYTE,
            Stream::JedecId => self.jedec[(state.count % 3) as usize],
            Stream::DeviceId => {
                if state.count.is_multiple_of(2) {
                    self.jedec[0]
                } else {
                    self.device_id
                }
            }
            Stream::UniqueId => (self.unique_id >> (8 * (7 - (state.count % 8)))) as u8,
            // No SFDP table. A part that has one answers JESD216 DWORDs here,
            // and inventing DWORDs this model has not verified against the
            // standard would be worse than saying there is none: a driver that
            // reads all-ones falls back to the JEDEC id, which this part
            // answers correctly.
            Stream::Sfdp => IDLE_BYTE,
            Stream::JustDeviceId => self.device_id,
            Stream::None | Stream::Program | Stream::StatusIn => IDLE_BYTE,
        };
    }

    /// One word has been exchanged: fold `mosi` into the frame.
    fn step(&self, state: &mut State, mosi: u8, lines: u8) {
        match state.phase {
            Phase::Opcode => self.opcode(state, mosi),
            Phase::Address => {
                state.addr = (state.addr << 8) | u64::from(mosi);
                state.got += 1;
                if state.got >= state.addr_bytes() {
                    self.addressed(state);
                }
            }
            Phase::Dummy => {
                // On a W25Q the first dummy byte of a dual/quad I/O read is
                // the `M7-M0` mode byte, consumed with no effect — see the
                // module docs for why latching it would be inventing an `FV`
                // behaviour this part does not have. On an N25Q its first
                // clock carries the XIP confirmation bit.
                if state.first_dummy {
                    state.first_dummy = false;
                    if self.family == Family::N25q {
                        confirm_xip(state, mosi, lines);
                    }
                }
                // A byte on `lines` wires is `8 / lines` clocks. A byte that
                // runs past the last dummy clock still ends the phase here:
                // the fabric moves whole bytes, and a controller that agrees
                // with the datasheet never sends one.
                let clocks = 8 / lines.clamp(1, 8);
                state.dummy = state.dummy.saturating_sub(clocks);
                if state.dummy == 0 {
                    state.phase = Phase::Data;
                    state.count = 0;
                    self.present(state);
                }
            }
            Phase::Data => match state.stream {
                Stream::Program => {
                    state.page.push(mosi);
                    if !matches!(state.staged, Staged::Program { .. }) {
                        state.staged = Staged::Program {
                            base: state.addr & !(PAGE - 1),
                        };
                    }
                }
                Stream::StatusIn => {
                    let at = usize::from(state.sr_in_len);
                    if at < state.sr_in.len() {
                        state.sr_in[at] = mosi;
                        state.sr_in_len += 1;
                    }
                }
                _ => {
                    state.count = state.count.saturating_add(1);
                    if state.stream == Stream::Array {
                        state.addr = self.next_read_addr(state);
                    } else if state.stream == Stream::Sfdp {
                        state.addr = (state.addr + 1) % self.size.max(1);
                    }
                    self.present(state);
                }
            },
            Phase::Ignored => {}
        }
    }

    /// The instruction byte of a fresh frame.
    fn opcode(&self, state: &mut State, cmd: u8) {
        // Deep power-down answers exactly one instruction, which is how
        // firmware that forgot to wake the part sees the fault it caused.
        if state.powered_down && cmd != CMD_RELEASE_POWER_DOWN {
            state.phase = Phase::Ignored;
            return;
        }
        // `99h` resets only when `66h` was the frame before it.
        let armed = state.reset_armed;
        state.reset_armed = false;
        let writes_enabled = state.sr1 & SR1_WEL != 0;
        if self.family == Family::N25q && self.n25q_opcode(state, cmd, writes_enabled) {
            return;
        }
        match cmd {
            CMD_WRITE_ENABLE => {
                state.staged = Staged::WriteEnable;
                state.phase = Phase::Ignored;
            }
            CMD_VOLATILE_SR_WRITE_ENABLE => {
                state.staged = Staged::VolatileWriteEnable;
                state.phase = Phase::Ignored;
            }
            CMD_WRITE_DISABLE => {
                state.staged = Staged::WriteDisable;
                state.phase = Phase::Ignored;
            }
            CMD_READ_STATUS1 | CMD_READ_STATUS2 | CMD_READ_STATUS3 => {
                state.stream = Stream::Status(match cmd {
                    CMD_READ_STATUS1 => 1,
                    CMD_READ_STATUS2 => 2,
                    _ => 3,
                });
                state.phase = Phase::Data;
                state.count = 0;
                self.present(state);
            }
            CMD_WRITE_STATUS1 | CMD_WRITE_STATUS2 | CMD_WRITE_STATUS3 => {
                if !writes_enabled {
                    state.phase = Phase::Ignored;
                    return;
                }
                state.stream = Stream::StatusIn;
                state.phase = Phase::Data;
                state.sr_in_len = 0;
                state.staged = Staged::WriteStatus {
                    first: match cmd {
                        CMD_WRITE_STATUS1 => 1,
                        CMD_WRITE_STATUS2 => 2,
                        _ => 3,
                    },
                };
            }
            CMD_READ => start_read(state, 0),
            CMD_FAST_READ | CMD_FAST_READ_DUAL_OUT => start_read(state, 8),
            CMD_FAST_READ_QUAD_OUT => {
                if state.sr2 & SR2_QE == 0 {
                    state.phase = Phase::Ignored;
                } else {
                    start_read(state, 8);
                }
            }
            // The I/O forms carry the `M7-M0` mode bits where the dummy would
            // be — four clocks on two lines for `BBh`, two on four for `EBh`,
            // which then has four dummy clocks more (§8.1.3, Table 2).
            CMD_FAST_READ_DUAL_IO => start_read(state, 4),
            CMD_FAST_READ_QUAD_IO => {
                if state.sr2 & SR2_QE == 0 {
                    state.phase = Phase::Ignored;
                } else {
                    start_read(state, 6);
                }
            }
            CMD_PAGE_PROGRAM | CMD_QUAD_PAGE_PROGRAM => {
                if !writes_enabled {
                    state.phase = Phase::Ignored;
                    return;
                }
                if cmd == CMD_QUAD_PAGE_PROGRAM && state.sr2 & SR2_QE == 0 {
                    state.phase = Phase::Ignored;
                    return;
                }
                state.stream = Stream::Program;
                state.phase = Phase::Address;
            }
            CMD_SECTOR_ERASE | CMD_HALF_BLOCK_ERASE | CMD_BLOCK_ERASE => {
                if !writes_enabled {
                    state.phase = Phase::Ignored;
                    return;
                }
                state.stream = Stream::None;
                state.phase = Phase::Address;
                state.span = erase_span(cmd).unwrap_or(SECTOR);
            }
            CMD_CHIP_ERASE | CMD_CHIP_ERASE_ALT => {
                if !writes_enabled {
                    state.phase = Phase::Ignored;
                    return;
                }
                state.staged = Staged::Erase {
                    base: 0,
                    span: self.size,
                };
                state.phase = Phase::Ignored;
            }
            CMD_JEDEC_ID => {
                state.stream = Stream::JedecId;
                state.phase = Phase::Data;
                state.count = 0;
                self.present(state);
            }
            CMD_DEVICE_ID | CMD_DEVICE_ID_DUAL | CMD_DEVICE_ID_QUAD => {
                // Three address bytes even on a four-byte-address part: `90h`
                // takes a fixed 24-bit address, and the datasheet's is 000000h.
                state.stream = Stream::DeviceId;
                state.phase = Phase::Address;
                // Force three, whatever `ADS` says.
                state.got = state.addr_bytes().saturating_sub(3);
            }
            CMD_UNIQUE_ID => {
                state.stream = Stream::UniqueId;
                state.phase = Phase::Dummy;
                // Four dummy bytes: 32 clocks.
                state.dummy = 32;
            }
            CMD_READ_SFDP => {
                state.stream = Stream::Sfdp;
                state.phase = Phase::Address;
                state.got = state.addr_bytes().saturating_sub(3);
                state.dummy = 8;
            }
            CMD_POWER_DOWN => {
                state.staged = Staged::PowerDown;
                state.phase = Phase::Ignored;
            }
            CMD_RELEASE_POWER_DOWN => {
                state.staged = Staged::ReleasePowerDown;
                // Three dummy bytes, then the device id — or nothing at all if
                // the master raises CS straight away, which is the ordinary
                // wake-up. Both are the same frame.
                state.stream = Stream::JustDeviceId;
                state.phase = Phase::Dummy;
                // Three dummy bytes: 24 clocks.
                state.dummy = 24;
            }
            CMD_ENABLE_RESET => {
                state.staged = Staged::EnableReset;
                state.phase = Phase::Ignored;
            }
            CMD_RESET => {
                state.staged = if armed { Staged::Reset } else { Staged::None };
                state.phase = Phase::Ignored;
            }
            CMD_ENTER_4B | CMD_EXIT_4B => {
                state.staged = Staged::AddressBytes {
                    bytes: if cmd == CMD_ENTER_4B { 4 } else { 3 },
                };
                state.phase = Phase::Ignored;
            }
            _ => state.phase = Phase::Ignored,
        }
    }

    /// The address after `state.addr` in an array read: sequential, or
    /// wrapping inside an aligned 16, 32 or 64 bytes when an N25Q's VCR bits
    /// 1:0 say so (Sequence of Bytes During Wrap table).
    fn next_read_addr(&self, state: &State) -> u64 {
        let wrap = state.vcr & VCR_WRAP_MASK;
        if self.family == Family::N25q && wrap != VCR_WRAP_MASK {
            let span = 16u64 << wrap;
            (state.addr & !(span - 1)) | ((state.addr + 1) & (span - 1))
        } else {
            (state.addr + 1) % self.size.max(1)
        }
    }

    /// The instructions where an N25Q differs from a W25Q. Returns whether
    /// `cmd` was one of them; everything else takes the shared decoder.
    ///
    /// Micron N25Q128A, the Command Set table: the quad and dual commands
    /// need no enable bit, but each is accepted only in the protocols whose
    /// column says Yes — the dual ones not in quad I/O, the quad ones not in
    /// dual I/O, and `03h` in extended SPI alone.
    fn n25q_opcode(&self, state: &mut State, cmd: u8, writes_enabled: bool) -> bool {
        let protocol = state.protocol_lines();
        let ignore = |state: &mut State| state.phase = Phase::Ignored;
        match cmd {
            CMD_READ => {
                if protocol == 1 {
                    start_read(state, 0);
                } else {
                    ignore(state);
                }
            }
            CMD_FAST_READ
            | CMD_FAST_READ_DUAL_OUT
            | CMD_FAST_READ_DUAL_IO
            | CMD_FAST_READ_QUAD_OUT
            | CMD_FAST_READ_QUAD_IO => {
                if !n25q_start_fast_read(state, cmd) {
                    ignore(state);
                }
            }
            CMD_PAGE_PROGRAM
            | CMD_QUAD_PAGE_PROGRAM
            | CMD_EXT_QUAD_INPUT_PROGRAM
            | CMD_DUAL_INPUT_PROGRAM
            | CMD_EXT_DUAL_INPUT_PROGRAM => {
                let quad = matches!(cmd, CMD_QUAD_PAGE_PROGRAM | CMD_EXT_QUAD_INPUT_PROGRAM);
                let dual = matches!(cmd, CMD_DUAL_INPUT_PROGRAM | CMD_EXT_DUAL_INPUT_PROGRAM);
                if !writes_enabled || (quad && protocol == 2) || (dual && protocol == 4) {
                    ignore(state);
                } else {
                    state.stream = Stream::Program;
                    state.phase = Phase::Address;
                }
            }
            CMD_READ_ID_ALT => {
                if protocol == 1 {
                    state.stream = Stream::JedecId;
                    state.phase = Phase::Data;
                    state.count = 0;
                    self.present(state);
                } else {
                    ignore(state);
                }
            }
            // READ ID is an extended-SPI command; MULTIPLE I/O READ ID is
            // not modelled.
            CMD_JEDEC_ID if protocol != 1 => ignore(state),
            CMD_READ_FLAG_STATUS | CMD_READ_VCR | CMD_READ_EVCR | CMD_READ_NVCR => {
                state.stream = Stream::Status(match cmd {
                    CMD_READ_FLAG_STATUS => STATUS_FLAG,
                    CMD_READ_VCR => STATUS_VCR,
                    CMD_READ_EVCR => STATUS_EVCR,
                    _ => STATUS_NVCR,
                });
                state.phase = Phase::Data;
                state.count = 0;
                self.present(state);
            }
            CMD_CLEAR_FLAG_STATUS => {
                state.staged = Staged::ClearFlagStatus;
                ignore(state);
            }
            CMD_WRITE_STATUS1 | CMD_WRITE_VCR | CMD_WRITE_EVCR | CMD_WRITE_NVCR => {
                // Every one of them "must" follow WRITE ENABLE (note 8).
                if !writes_enabled {
                    ignore(state);
                    return true;
                }
                state.stream = Stream::StatusIn;
                state.phase = Phase::Data;
                state.sr_in_len = 0;
                state.staged = Staged::WriteStatus {
                    first: match cmd {
                        CMD_WRITE_STATUS1 => 1,
                        CMD_WRITE_VCR => STATUS_VCR,
                        CMD_WRITE_EVCR => STATUS_EVCR,
                        _ => STATUS_NVCR,
                    },
                };
            }
            // Winbond instructions an N25Q does not have: the second and
            // third status registers, `50h`'s volatile write enable (above,
            // `50h` clears the flags), the 32 KiB erase, `60h`, the legacy
            // device ids and `4Bh`, which on an N25Q reads the OTP array.
            CMD_READ_STATUS2 | CMD_READ_STATUS3 | CMD_WRITE_STATUS2 | CMD_WRITE_STATUS3
            | CMD_HALF_BLOCK_ERASE | CMD_CHIP_ERASE_ALT | CMD_DEVICE_ID | CMD_DEVICE_ID_DUAL
            | CMD_DEVICE_ID_QUAD | CMD_UNIQUE_ID => ignore(state),
            _ => return false,
        }
        true
    }

    /// The address phase finished.
    fn addressed(&self, state: &mut State) {
        state.addr %= self.size.max(1);
        match state.stream {
            Stream::Array | Stream::Sfdp => {
                if state.dummy > 0 {
                    state.phase = Phase::Dummy;
                } else {
                    state.phase = Phase::Data;
                    state.count = 0;
                    self.present(state);
                }
            }
            Stream::DeviceId => {
                state.phase = Phase::Data;
                state.count = 0;
                self.present(state);
            }
            Stream::Program => {
                state.phase = Phase::Data;
                state.page.reset((state.addr % PAGE) as u8);
            }
            // An erase: the address *is* the whole instruction, so it is
            // staged the moment the last address byte lands — and not before,
            // which is what makes a frame cut short stage nothing.
            _ => {
                if state.span > 0 {
                    state.staged = Staged::Erase {
                        base: state.addr & !(state.span - 1),
                        span: state.span,
                    };
                }
                state.phase = Phase::Ignored;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// the SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        self.format
    }

    fn select(&self, selected: bool) {
        let mut state = self.state.lock();
        if selected {
            state.begin_frame();
            // In XIP the frame is the read's address and nothing before it.
            let xip = state.xip;
            if xip != 0 && !state.powered_down {
                n25q_start_fast_read(&mut state, xip);
            }
            self.present(&mut state);
            return;
        }
        // The rising edge. Everything that changes the part happens here, and
        // nowhere else.
        let staged = core::mem::replace(&mut state.staged, Staged::None);
        self.commit(&mut state, staged);
        state.phase = Phase::Opcode;
        state.stream = Stream::None;
        state.out = IDLE_BYTE;
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let mut state = self.state.lock();
        // Full duplex: what goes out is what was already in the shift register
        // when this word began, which is what `present` last put there.
        let presented = state.out;
        self.step(&mut state, mosi as u8, 1);
        u32::from(presented)
    }

    /// The same exchange, knowing how many lines the controller clocked it
    /// on. Only the mode and dummy phases care: they are counted in clocks,
    /// and a byte on `n` lines is `8 / n` of them.
    fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
        let mut state = self.state.lock();
        let presented = state.out;
        self.step(&mut state, mosi as u8, lines.count());
        u32::from(presented)
    }

    fn peek(&self) -> u32 {
        u32::from(self.state.lock().out)
    }

    /// Yes: the part's whole state is its array and its command decoder,
    /// moved by the order of the bits and by nothing timed, and its one
    /// output is MISO (`crate::bus::spi`, *Frame-level delivery*).
    fn frame_level(&self) -> bool {
        true
    }

    /// Yes, when the part is reached through its pins alone. Its time is
    /// zero (module docs, *Time*): a program or an erase is complete inside
    /// the frame that commits it, so no busy window, write-enable timeout or
    /// power-down delay starts at a frame and nothing needs the frame's tick.
    /// `WP#` is a property and there is no `HOLD#` or ready pin, so MISO is
    /// its one output. The host sees the array at a snapshot, which catches
    /// the master up, and at [`Device::flush`], which does so itself. On a
    /// named bus a second master or a mapper ([`SpiSlave::memory`]) could
    /// look between a wired master's frames, so there it says no.
    fn seen_only_through_master(&self) -> bool {
        !self.on_bus
    }

    fn memory(&self) -> Option<MemoryArray> {
        // Read-only to a mapper: the array changes through a program or an
        // erase frame and nothing else.
        Some(MemoryArray {
            store: Arc::clone(&self.array),
            writable: false,
        })
    }
}

impl Shared {
    /// Apply what the frame staged, at the rising edge of the chip select.
    fn commit(&self, state: &mut State, staged: Staged) {
        match staged {
            Staged::None => {}
            Staged::WriteEnable | Staged::VolatileWriteEnable => state.sr1 |= SR1_WEL,
            Staged::WriteDisable => state.sr1 &= !SR1_WEL,
            Staged::Program { base } => {
                if state.page.latched > 0 && !self.writable(state, base, PAGE) {
                    state.fsr |= FSR_PROGRAM_ERROR | FSR_PROTECTION_ERROR;
                }
                if state.page.latched > 0 && self.writable(state, base, PAGE) {
                    for i in 0..PAGE as usize {
                        if !state.page.touched[i] {
                            continue;
                        }
                        let at = base + i as u64;
                        let Ok(old) = self.array.read_u8(at) else {
                            continue;
                        };
                        // The rule the device exists to enforce: a program
                        // clears bits and never sets one.
                        let _ = self.array.write_u8(at, old & state.page.data[i]);
                    }
                    self.dirty.store(true, Ordering::Relaxed);
                }
                state.sr1 &= !SR1_WEL;
                state.page.reset(0);
            }
            Staged::Erase { base, span } => {
                if self.writable(state, base, span) {
                    let _ = self.array.fill(base, span.min(self.size - base), 0xff);
                    self.dirty.store(true, Ordering::Relaxed);
                } else {
                    state.fsr |= FSR_ERASE_ERROR | FSR_PROTECTION_ERROR;
                }
                state.sr1 &= !SR1_WEL;
            }
            Staged::WriteStatus { first } if self.family == Family::N25q => {
                self.n25q_write_register(state, first);
                state.sr1 &= !SR1_WEL;
            }
            Staged::ClearFlagStatus => state.fsr = 0,
            Staged::WriteStatus { first } => {
                // §7.1.1's two locks. `SRP` set with `WP#` low is hardware
                // protection; `SRL` set is the power-supply lock-down, which
                // nothing but a power cycle lifts — and a power cycle is
                // `Device::reset`, which rebuilds this state from scratch.
                // Either way the status register itself refuses to change,
                // which is what makes a locked-down board stay locked down.
                let locked =
                    state.sr2 & SR2_SRL != 0 || (state.sr1 & SR1_SRP != 0 && self.write_protect);
                if locked {
                    state.sr1 &= !SR1_WEL;
                    return;
                }
                for i in 0..usize::from(state.sr_in_len) {
                    let value = state.sr_in[i];
                    match first + i as u8 {
                        1 => state.sr1 = (state.sr1 & !SR1_WRITABLE) | (value & SR1_WRITABLE),
                        2 => state.sr2 = (state.sr2 & !SR2_WRITABLE) | (value & SR2_WRITABLE),
                        3 => state.sr3 = (state.sr3 & !SR3_WRITABLE) | (value & SR3_WRITABLE),
                        _ => {}
                    }
                }
                if self.qe_fixed {
                    state.sr2 |= SR2_QE;
                }
                state.sr1 &= !SR1_WEL;
            }
            Staged::PowerDown => state.powered_down = true,
            Staged::ReleasePowerDown => state.powered_down = false,
            Staged::EnableReset => state.reset_armed = true,
            Staged::Reset => {
                // A software reset returns the *volatile* machinery to its
                // power-on state: it does not un-protect the part, and it
                // certainly does not erase it. `ADS` is a status rather than a
                // setting, so it goes back to whatever `ADP` says the part
                // powers up as — which is exactly what makes `E9h` undone by a
                // reset and `B7h` not survive one.
                let (sr1, sr2, sr3) = (state.sr1 & self.sr1_writable(), state.sr2, state.sr3);
                // RESET MEMORY reloads the volatile configuration from the
                // nonvolatile one and ends XIP, as a power cycle would.
                *state = State::new(self.addr_bytes, self.qe_fixed, state.nvcr);
                state.sr1 = sr1;
                state.sr2 = sr2;
                state.sr3 |= sr3 & SR3_WRITABLE;
            }
            Staged::AddressBytes { bytes } => {
                if bytes == 4 {
                    state.sr3 |= SR3_ADS;
                } else {
                    state.sr3 &= !SR3_ADS;
                }
            }
        }
    }
}

impl Shared {
    /// The status-register bits a write may change.
    const fn sr1_writable(&self) -> u8 {
        match self.family {
            Family::W25q => SR1_WRITABLE,
            Family::N25q => N25Q_SR_WRITABLE,
        }
    }

    /// An N25Q write-register frame at the rising edge of CS.
    fn n25q_write_register(&self, state: &mut State, first: u8) {
        if state.sr_in_len == 0 {
            return;
        }
        let value = state.sr_in[0];
        match first {
            // One byte (the Command Set table), bits 7:2, refused while
            // `SRWD` is set and `W#` is low (Status Register table).
            1 => {
                if state.sr1 & SR1_SRP != 0 && self.write_protect {
                    return;
                }
                state.sr1 = (state.sr1 & !N25Q_SR_WRITABLE) | (value & N25Q_SR_WRITABLE);
            }
            STATUS_VCR => state.vcr = value & !VCR_FIXED_ZERO,
            // The protocol bits take effect at once (EVCR table, note 2).
            STATUS_EVCR => state.evcr = value & !EVCR_FIXED_ZERO,
            // Two bytes, least significant first, and only while bit 0 has
            // not locked the register. It acts at the next power-on or reset.
            STATUS_NVCR if state.sr_in_len >= 2 && state.nvcr & NVCR_UNLOCKED != 0 => {
                state.nvcr = u16::from_le_bytes([state.sr_in[0], state.sr_in[1]]);
            }
            _ => {}
        }
    }
}

/// The [`Stream::Status`] and [`Staged::WriteStatus`] numbers past the three
/// W25Q status registers: an N25Q's flag status and configuration registers.
const STATUS_FLAG: u8 = 4;
/// The volatile configuration register.
const STATUS_VCR: u8 = 5;
/// The enhanced volatile configuration register.
const STATUS_EVCR: u8 = 6;
/// The nonvolatile configuration register.
const STATUS_NVCR: u8 = 7;

/// Begin an N25Q fast read, `cmd` being its opcode or the one XIP runs.
/// Returns false if the current protocol does not take it.
///
/// The dummy clocks are VCR bits 7:4, or by default 8 — 10 for `EBh`, and for
/// every fast read in quad I/O protocol (Command Set table, note 5; the SFDP
/// table's 1-4-4 entry is nine dummy clocks and one mode clock, the same
/// ten). They are counted in clocks, like every dummy phase here.
fn n25q_start_fast_read(state: &mut State, cmd: u8) -> bool {
    let protocol = state.protocol_lines();
    let own = match cmd {
        CMD_FAST_READ => 1,
        CMD_FAST_READ_DUAL_OUT | CMD_FAST_READ_DUAL_IO => 2,
        _ => 4,
    };
    // The dual commands are not quad-protocol commands and the quad ones not
    // dual-protocol ones; `0Bh` is everyone's.
    if (own == 2 && protocol == 4) || (own == 4 && protocol == 2) {
        return false;
    }
    let setting = state.vcr >> VCR_DUMMY_SHIFT;
    let clocks: u32 = if setting == 0 || setting == 0x0f {
        if cmd == CMD_FAST_READ_QUAD_IO || protocol == 4 {
            10
        } else {
            8
        }
    } else {
        u32::from(setting)
    };
    state.stream = Stream::Array;
    state.phase = Phase::Address;
    state.dummy = clocks as u8;
    state.read_cmd = cmd;
    state.first_dummy = true;
    true
}

/// The XIP confirmation bit: DQ0 in the first dummy clock (XIP Mode,
/// Confirmation Bit Settings). A byte on `lines` wires carries that clock
/// in its top `lines` bits, so DQ0 is bit `8 - lines`.
///
/// `0` with XIP enabled (VCR bit 3 clear) or already running makes the next
/// frame this read without its opcode; `1` while it runs ends it, and the
/// part sets VCR bit 3 again.
fn confirm_xip(state: &mut State, first: u8, lines: u8) {
    if state.read_cmd == 0 {
        return;
    }
    let xb = (first >> (8 - u32::from(lines.clamp(1, 8)))) & 1;
    if xb == 0 {
        if state.xip != 0 || state.vcr & VCR_XIP == 0 {
            state.xip = state.read_cmd;
        }
    } else if state.xip != 0 {
        state.xip = 0;
        state.vcr |= VCR_XIP;
    }
}

// ---------------------------------------------------------------------------
// the erase granule
// ---------------------------------------------------------------------------

/// Begin an array read: `dummy` clocks between the address and the data.
fn start_read(state: &mut State, dummy: u8) {
    state.stream = Stream::Array;
    state.phase = Phase::Address;
    state.dummy = dummy;
}

/// The span an erase opcode covers, or `None` if it is not an erase.
///
/// The datasheet names "a 24-bit sector address" and "a 24-bit block address"
/// and never says which address bits are ignored; the alignment below is
/// derived from the memory organisation of §1 and §7.1.8 — 4,096 sectors, 256
/// blocks, one flat 24-bit space — so any address inside a granule selects it.
const fn erase_span(cmd: u8) -> Option<u64> {
    match cmd {
        CMD_SECTOR_ERASE => Some(SECTOR),
        CMD_HALF_BLOCK_ERASE => Some(HALF_BLOCK),
        CMD_BLOCK_ERASE => Some(BLOCK),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// A Winbond W25Q-class SPI NOR flash.
#[derive(Debug)]
pub struct SpiNor {
    shared: Arc<Shared>,
    pins: Arc<SlavePins>,
}

impl SpiNor {
    /// Validate `props`, allocate the array, and copy in the initial image.
    ///
    /// Properties:
    ///
    /// * `size` — how many bytes the part holds. Defaults to 16 MiB, a
    ///   W25Q128. Must be a power of two of at least one 64 KiB block, because
    ///   the capacity byte `9Fh` reports is its base-two logarithm.
    /// * `image` — the media slot holding the initial contents.
    /// * `bus`, `cs` — the named SPI bus and the chip select to answer on.
    /// * `mode` — 0 or 3. The part accepts both and the seam names one; see
    ///   the class summary.
    /// * `manufacturer`, `type`, `capacity`, `device` — the identifier bytes,
    ///   for a board modelling a part other than the default.
    /// * `unique-id` — the 64-bit factory serial `4Bh` reports.
    /// * `address-bytes` — 3 or 4. Parts above 128 Mbit power up in either.
    /// * `readonly` — `WP#` tied low.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] for an
    /// impossible size, an unsupported mode, or a chip select out of range.
    pub fn new(props: &Props) -> Result<SpiNor> {
        let mut r = props.reader();
        let size = r.or_size("size", DEFAULT_SIZE)?;
        let media = r.optional_media("image")?;
        let slot = media.map(crate::core::props::Media::name);
        let image = media.map(crate::core::props::Media::to_bytes);
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs = r.or_range("cs", 0u64, 0..=(MAX_CHIP_SELECTS as u64 - 1))?;
        let mode = r.or_range("mode", 0u64, 0..=3)?;
        let manufacturer = r.or_range("manufacturer", u64::from(WINBOND), 0..=0xff)?;
        let kind = r.or_range("type", u64::from(TYPE_W25Q), 0..=0xff)?;
        let unique_id: u64 = r.or("unique-id", 0)?;
        let addr_bytes = r.or_range("address-bytes", 3u64, 3..=4)?;
        let write_protect = r.or("readonly", false)?;
        let family = match r.optional_str("family")? {
            Some(name) => Family::parse(name).ok_or_else(|| {
                config(format!(
                    "`family` is `{name}`; a serial NOR here is \"w25q\" (Winbond) or \"n25q\" \
                     (Micron)"
                ))
            })?,
            None if manufacturer == u64::from(MICRON) => Family::N25q,
            None => Family::W25q,
        };
        // The capacity byte is the density's logarithm, so it falls out of
        // `size` — but a board modelling a part whose byte disagrees with its
        // array can say so.
        let capacity = r.or_range("capacity", log2(size), 0..=0xff)?;
        // `90h`'s device id is one less than the capacity byte across the
        // whole W25Q family: 18h/17h for the 128 Mbit part, 17h/16h for the
        // 64 Mbit one.
        let device_id = r.or_range("device", capacity.saturating_sub(1), 0..=0xff)?;
        r.finish()?;

        if size < BLOCK || !size.is_power_of_two() {
            return Err(config(format!(
                "a serial flash of {size} byte(s): the capacity byte `9Fh` reports is a \
                 base-two logarithm, so the part is a power of two of at least one {BLOCK}-byte \
                 block"
            )));
        }
        if usize::try_from(size).is_err() {
            return Err(config(format!(
                "a flash of {size} byte(s) is larger than this host's address space"
            )));
        }
        if mode != 0 && mode != 3 {
            return Err(config(format!(
                "`mode` is {mode}; a W25Q samples on the rising edge of a clock that idles \
                 either low or high, which is SPI mode 0 or mode 3"
            )));
        }
        if let Some(image) = &image
            && image.len() as u64 > size
        {
            return Err(config(format!(
                "the bound image is {} byte(s) and the flash is {size}",
                image.len()
            )));
        }

        let array = Arc::new(RamStore::try_new(size)?);
        // Erased, not zeroed: an unwritten part reads all ones, and firmware
        // that finds zeroes concludes the whole array has been programmed.
        array
            .fill(0, size, 0xff)
            .map_err(|_| config(String::from("the flash array could not be erased")))?;
        // A medium the *host* installed under this part's media slot name —
        // `--drive firmware=flash.bin`. It wins over the media table's bytes,
        // as it does for a drive: a run that named a file meant it.
        let supplied = match (props.hosts(), slot) {
            (Some(hosts), Some(name)) => medium::get(hosts, name)?.and_then(|slot| slot.take()),
            _ => None,
        };
        if let Some(medium) = &supplied {
            // Exactly the part's size: `flush` writes the whole array back,
            // and a shorter file would silently keep a prefix of it.
            if medium.capacity() != size {
                return Err(config(format!(
                    "the medium bound to this flash holds {} byte(s) and the part is {size}; a \
                     part and its backing file are the same size or it cannot be written back",
                    medium.capacity()
                )));
            }
            copy_from(medium, &array, size).map_err(|e| config(format!("{e}")))?;
        } else if let Some(image) = image {
            array
                .write_at(0, &image)
                .map_err(|_| config(String::from("the flash refused its initial image")))?;
        }

        let addr_bytes = addr_bytes as u8;
        // An N25Q has no `QE` bit at all: its quad commands are always there.
        let qe_fixed = family == Family::W25q && kind as u8 == TYPE_W25Q;
        let shared = Arc::new(Shared {
            array,
            size,
            media: supplied,
            dirty: AtomicBool::new(false),
            format: Format::new(
                // Mode 0 and mode 3 both sample on the rising edge; they
                // differ only in where SCK rests between frames.
                if mode == 3 { Mode::Mode3 } else { Mode::Mode0 },
                8,
                BitOrder::MsbFirst,
            ),
            jedec: [manufacturer as u8, kind as u8, capacity as u8],
            device_id: device_id as u8,
            unique_id,
            addr_bytes,
            // The memory-type byte is an ordering option, not a density: `40h`
            // is the `-IQ`/`-JQ` part whose `QE` is fixed set, `70h` the
            // `-IM`/`-JM` part whose `QE` is programmable and clear at
            // power-up (§11, Ordering Information).
            qe_fixed,
            write_protect,
            family,
            on_bus: bus_name.is_some(),
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State::new(addr_bytes, qe_fixed, NVCR_FACTORY),
            ),
        });
        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        let part = SpiNor { shared, pins };
        if let Some(name) = bus_name {
            let bus = buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&part.shared) as Arc<dyn SpiSlave>,
            )?;
        }
        Ok(part)
    }

    /// How many bytes the part holds.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.shared.size
    }

    /// The three bytes `9Fh` answers with.
    #[must_use]
    pub fn jedec_id(&self) -> [u8; 3] {
        self.shared.jedec
    }

    /// Whether this part's SCK rests high between frames.
    ///
    /// The `mode` property picks it: mode 0 idles low, mode 3 idles high. The
    /// snapshot stores SCK relative to this so that "power-on" has one
    /// encoding whatever the mode; see `save`.
    fn idle_sck(&self) -> bool {
        self.shared.format.mode.idle_level().is_high()
    }

    /// The part's wire pins, for a controller that drives them directly.
    #[must_use]
    pub fn pins(&self) -> &Arc<SlavePins> {
        &self.pins
    }

    /// This part as a bus slave, for a test or an embedder that wires its own
    /// [`SpiBus`](crate::bus::spi::SpiBus).
    #[must_use]
    pub fn slave(&self) -> Arc<dyn SpiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SpiSlave>
    }

    /// The contents, for a test, a debugger, or a host that persists them.
    ///
    /// Never has a side effect and never touches the frame state machine —
    /// this is the side door [`crate::core::space::MemAttrs::debug`] would use
    /// if a serial part had an address window to read through.
    ///
    /// # Errors
    ///
    /// [`Error::State`] if the range runs off the end of the part.
    pub fn read_contents(&self, offset: u64, dst: &mut [u8]) -> Result<()> {
        self.shared
            .array
            .read_at(offset, dst)
            .map_err(|_| Error::State(format!("{offset:#x} is outside this flash")))
    }

    /// The whole contents as a fresh vector.
    #[must_use]
    pub fn contents(&self) -> Vec<u8> {
        let mut out = alloc::vec![0u8; self.shared.size as usize];
        let _ = self.shared.array.read_at(0, &mut out);
        out
    }

    /// Put `bytes` into the array at `offset`, ignoring flash semantics.
    ///
    /// The *loader's* door, not the guest's: how an initial image gets in, and
    /// deliberately not reachable over SPI, where a write can only clear bits.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if the image runs off the end of the part.
    pub fn load_image(&self, offset: u64, bytes: &[u8]) -> Result<()> {
        self.shared.array.write_at(offset, bytes).map_err(|_| {
            config(format!(
                "an image of {} byte(s) at {offset:#x} does not fit in a flash of {}",
                bytes.len(),
                self.shared.size
            ))
        })
    }

    /// The medium the contents came from, if the run installed one.
    #[must_use]
    pub fn medium(&self) -> Option<&Arc<dyn Medium>> {
        self.shared.media.as_ref()
    }

    /// Write the array back to its medium, if it has one and a program or an
    /// erase changed it.
    ///
    /// # Errors
    ///
    /// [`Error::State`] if the medium is read only, or refused a write or
    /// the flush.
    pub fn write_back(&self) -> Result<()> {
        let Some(media) = &self.shared.media else {
            return Ok(());
        };
        if !self.shared.dirty.load(Ordering::Relaxed) {
            return Ok(());
        }
        if media.is_read_only() {
            return Err(Error::State(format!(
                "this flash's medium ({}) is read only and the guest programmed it",
                media.describe()
            )));
        }
        let size = self.shared.size;
        let mut chunk = alloc::vec![0u8; COPY_CHUNK.min(size) as usize];
        let mut at = 0u64;
        while at < size {
            let take = COPY_CHUNK.min(size - at) as usize;
            self.read_contents(at, &mut chunk[..take])?;
            media
                .write_at(at, &chunk[..take])
                .map_err(|e| medium::error_at(at, e))?;
            at += take as u64;
        }
        media.flush().map_err(|e| medium::error_at(0, e))?;
        self.shared.dirty.store(false, Ordering::Relaxed);
        Ok(())
    }

    /// Status register 1, 2 or 3, for a test.
    #[must_use]
    pub fn status(&self, which: u8) -> u8 {
        let state = self.shared.state.lock();
        match which {
            1 => state.sr1,
            2 => state.sr2,
            3 => state.sr3,
            _ => 0,
        }
    }

    /// An N25Q's volatile, enhanced volatile and nonvolatile configuration
    /// registers, for a test or a debugger. Inert on a W25Q.
    #[must_use]
    pub fn configuration(&self) -> (u8, u8, u16) {
        let state = self.shared.state.lock();
        (state.vcr, state.evcr, state.nvcr)
    }
}

/// How many bytes move between the array and a medium at a time.
const COPY_CHUNK: u64 = 64 * 1024;

/// Fill `array` from the first `size` bytes of `medium`.
fn copy_from(medium: &Arc<dyn Medium>, array: &RamStore, size: u64) -> Result<()> {
    let mut chunk = alloc::vec![0u8; COPY_CHUNK.min(size) as usize];
    let mut at = 0u64;
    while at < size {
        let take = COPY_CHUNK.min(size - at) as usize;
        medium
            .read_at(at, &mut chunk[..take])
            .map_err(|e| medium::error_at(at, e))?;
        array
            .write_at(at, &chunk[..take])
            .map_err(|_| Error::State(format!("{at:#x} is outside this flash")))?;
        at += take as u64;
    }
    Ok(())
}

/// The base-two logarithm of a power of two, saturating at 63.
fn log2(value: u64) -> u64 {
    u64::from(63 - value.max(1).leading_zeros())
}

impl Device for SpiNor {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the part is already on its bus and a `wire`
        // statement connects its pins.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds, and the **contents survive both**. Flash is non-volatile:
        // that is the whole reason this device exists rather than a `ram`
        // object on a chip select.
        {
            let mut state = self.shared.state.lock();
            // The nonvolatile configuration register is nonvolatile: it is
            // what the power-on state is loaded from.
            let nvcr = state.nvcr;
            *state = State::new(self.shared.addr_bytes, self.shared.qe_fixed, nvcr);
        }
        self.pins.reset();
    }

    fn flush(&self) -> Result<()> {
        // What a run ends with: nothing else is going to write these bytes
        // to the file they came from. A master delivering frames late may
        // still owe the part the frame that committed the last program — a
        // machine flush, unlike a snapshot, catches nothing up — so it is
        // brought to the present first (`SpiSlave::seen_only_through_master`).
        self.pins.catch_up();
        self.write_back()
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // What the contents chunk *is* belongs to the medium, as in
        // `flash.cfi`: bytes behind a media slot are captured, a host file
        // is referenced — and brought up to date first, so that the
        // reference means what the guest had programmed by now.
        let policy = self
            .shared
            .media
            .as_ref()
            .map_or(Snapshot::Capture, |m| m.snapshot());
        match (policy, &self.shared.media) {
            (Snapshot::Reference, Some(media)) => {
                self.write_back()?;
                w.write_bytes(media.describe().as_bytes())?;
            }
            (Snapshot::Refuse, Some(media)) => {
                return Err(Error::State(format!(
                    "this flash's medium ({}) refuses to be snapshotted",
                    media.describe()
                )));
            }
            _ => w.write_bytes(&self.contents())?,
        }
        // The shifter first, though it is written last: its lock ranks *above*
        // a device's own state (`bus::spi::SHIFTER_RANK` against
        // `LockRank::DEVICE`), so taking it while holding the state lock would
        // climb the ladder backwards.
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        let state = self.shared.state.lock();
        w.write_u8(state.phase.tag())?;
        w.write_u8(state.stream.tag())?;
        w.write_u8(match state.stream {
            Stream::Status(n) => n,
            _ => 0,
        })?;
        w.write_u8(state.out)?;
        w.write_u64(state.addr)?;
        w.write_u8(state.got)?;
        w.write_u8(state.dummy)?;
        w.write_u64(state.span)?;
        w.write_u64(state.count)?;
        w.write_u8(state.sr1)?;
        w.write_u8(state.sr2)?;
        w.write_u8(state.sr3)?;
        w.write_bool(state.powered_down)?;
        w.write_bool(state.reset_armed)?;
        // The staged command. A snapshot taken between a page program's last
        // data byte and the rising edge of CS is a snapshot with a program
        // pending, and restoring it as idle would silently swallow the write.
        w.write_u8(state.staged.tag())?;
        let (a, b) = match state.staged {
            Staged::Program { base } => (base, 0),
            Staged::Erase { base, span } => (base, span),
            Staged::WriteStatus { first } => (u64::from(first), 0),
            Staged::AddressBytes { bytes } => (u64::from(bytes), 0),
            _ => (0, 0),
        };
        w.write_u64(a)?;
        w.write_u64(b)?;
        w.write_u8(state.sr_in_len)?;
        for byte in state.sr_in {
            w.write_u8(byte)?;
        }
        w.write_u8(state.page.at)?;
        w.write_u32(state.page.latched)?;
        w.write_bytes(&state.page.data)?;
        let mut touched = alloc::vec![0u8; PAGE as usize / 8];
        for (i, set) in state.page.touched.iter().enumerate() {
            if *set {
                touched[i / 8] |= 1 << (i % 8);
            }
        }
        w.write_bytes(&touched)?;
        // The bit-level shifter (v2). Everything above is a *byte* machine, and
        // the bits that have arrived since its last whole word live in the
        // `SlavePins` this part holds; a snapshot without them restores a
        // decoder that disagrees with the wire about where the frame is.
        // `stm32.spi` on the other end of the bus saves the same seven fields.
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        // SCK **relative to this part's idle level**, not the absolute level.
        // The `mode` property decides whether idle is high or low, so an
        // absolute bit has no power-on value a static function could name —
        // and `migrations`, which has to write exactly that value for a v1
        // chunk, is a static function. Encoding the difference makes power-on
        // `false` for a mode-0 and a mode-3 part alike.
        w.write_bool(sck != self.idle_sck())?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)?;
        // MISO is not saved: it is a level *this* part drives, and
        // `SlavePins::restore` republishes it from the shifter.
        // The N25Q registers and the XIP latch (v3).
        w.write_u8(state.vcr)?;
        w.write_u8(state.evcr)?;
        w.write_u16(state.nvcr)?;
        w.write_u8(state.fsr)?;
        w.write_u8(state.xip)?;
        w.write_u8(state.read_cmd)?;
        w.write_bool(state.first_dummy)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bytes: &[u8] = r.read_bytes()?;
        let policy = self
            .shared
            .media
            .as_ref()
            .map_or(Snapshot::Capture, |m| m.snapshot());
        match (policy, &self.shared.media) {
            (Snapshot::Reference, Some(media)) => {
                // The chunk says *which* medium, and the bytes are still in
                // it.
                let want = media.describe();
                if bytes != want.as_bytes() {
                    return Err(Error::State(format!(
                        "the snapshot references a different medium: it names `{}` and this \
                         flash holds `{want}`",
                        String::from_utf8_lossy(&bytes[..bytes.len().min(120)])
                    )));
                }
                copy_from(media, &self.shared.array, self.shared.size)?;
                self.shared.dirty.store(false, Ordering::Relaxed);
            }
            (Snapshot::Refuse, Some(media)) => {
                return Err(Error::State(format!(
                    "this flash's medium ({}) refuses to be snapshotted",
                    media.describe()
                )));
            }
            _ => {
                if bytes.len() as u64 != self.shared.size {
                    return Err(Error::State(format!(
                        "snapshot has {} byte(s) of flash, this part has {}",
                        bytes.len(),
                        self.shared.size
                    )));
                }
                self.shared.array.write_at(0, bytes).map_err(|_| {
                    Error::State(String::from("the flash array refused the snapshot"))
                })?;
                // A captured snapshot restored over a file-backed part: the
                // file no longer holds what the array does.
                self.shared.dirty.store(true, Ordering::Relaxed);
            }
        }
        let phase = Phase::from_tag(r.read_u8()?)?;
        let stream_tag = r.read_u8()?;
        let which = r.read_u8()?;
        let stream = Stream::from_tag(stream_tag, which)?;
        let out = r.read_u8()?;
        let addr = r.read_u64()?;
        let got = r.read_u8()?;
        let dummy = r.read_u8()?;
        let span = r.read_u64()?.min(self.shared.size);
        let count = r.read_u64()?;
        let sr1 = r.read_u8()?;
        let sr2 = r.read_u8()?;
        let sr3 = r.read_u8()?;
        let powered_down = r.read_bool()?;
        let reset_armed = r.read_bool()?;
        let staged_tag = r.read_u8()?;
        let a = r.read_u64()?;
        let b = r.read_u64()?;
        let staged = match staged_tag {
            0 => Staged::None,
            1 => Staged::WriteEnable,
            2 => Staged::VolatileWriteEnable,
            3 => Staged::WriteDisable,
            4 => Staged::Program {
                base: a % self.shared.size,
            },
            5 => Staged::Erase {
                base: a % self.shared.size,
                span: b.min(self.shared.size),
            },
            6 => Staged::WriteStatus {
                first: (a as u8).clamp(1, STATUS_NVCR),
            },
            7 => Staged::PowerDown,
            8 => Staged::ReleasePowerDown,
            9 => Staged::EnableReset,
            10 => Staged::Reset,
            11 => Staged::AddressBytes {
                bytes: if a == 4 { 4 } else { 3 },
            },
            12 => Staged::ClearFlagStatus,
            other => {
                return Err(Error::State(format!(
                    "{other} is not an SPI flash staged command"
                )));
            }
        };
        let sr_in_len = r.read_u8()?.min(3);
        let mut sr_in = [0u8; 3];
        for byte in &mut sr_in {
            *byte = r.read_u8()?;
        }
        let page_at = r.read_u8()?;
        let latched = r.read_u32()?;
        let data: &[u8] = r.read_bytes()?;
        if data.len() != PAGE as usize {
            return Err(Error::State(format!(
                "a page-program latch of {} byte(s), and a page is {PAGE}",
                data.len()
            )));
        }
        let touched_bits: &[u8] = r.read_bytes()?;
        if touched_bits.len() != PAGE as usize / 8 {
            return Err(Error::State(String::from(
                "the page-program latch's coverage map is the wrong length",
            )));
        }
        let mut page = PageLatch::new();
        page.at = page_at;
        page.latched = latched;
        page.data.copy_from_slice(data);
        for i in 0..PAGE as usize {
            page.touched[i] = touched_bits[i / 8] & (1 << (i % 8)) != 0;
        }

        let shifter = (
            r.read_u32()?,
            r.read_u32()?,
            r.read_u8()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
        );
        let vcr = r.read_u8()?;
        let evcr = r.read_u8()?;
        let nvcr = r.read_u16()?;
        let fsr = r.read_u8()?;
        let xip = r.read_u8()?;
        let read_cmd = r.read_u8()?;
        let first_dummy = r.read_bool()?;

        {
            let mut state = self.shared.state.lock();
            *state = State {
                phase,
                stream,
                out,
                addr: addr % self.shared.size,
                got,
                dummy,
                span,
                count,
                sr1,
                sr2,
                sr3,
                powered_down,
                reset_armed,
                staged,
                sr_in,
                sr_in_len,
                page,
                vcr,
                evcr,
                nvcr,
                fsr,
                xip,
                read_cmd,
                first_dummy,
            };
        }
        // Outside the state lock, and after it: `SlavePins::restore` takes the
        // shifter lock, which ranks *above* a device's own state
        // (`bus::spi::SHIFTER_RANK`), and republishes MISO, which is an
        // outward call (`CLAUDE.md`, the re-entrancy contract).
        let (rx, tx, count, selected, sck_rel, mosi, loaded) = shifter;
        self.pins.restore((
            rx,
            tx,
            count,
            selected,
            sck_rel != self.idle_sck(),
            mosi,
            loaded,
        ));
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            spi_pin::SCK_NAME => spi_pin::SCK,
            spi_pin::MOSI_NAME => spi_pin::MOSI,
            spi_pin::CS_NAME => spi_pin::CS,
            _ => return None,
        };
        Some(SinkPin {
            sink: self.pins.sink(line),
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != spi_pin::MISO_NAME {
            return Err(Error::Config {
                at: String::from(port),
                message: format!("a serial flash drives only `{}`", spi_pin::MISO_NAME),
            });
        }
        self.pins.connect_miso(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == spi_pin::MISO_NAME {
            self.pins.publish_miso();
        }
    }
}

impl Instance for SpiNor {}

/// The `flash.spinor` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Winbond W25Q- or Micron N25Q-class SPI NOR flash: JEDEC id, fast/dual/quad \
              reads, page program, sector and block erase, the W25Q's three status registers \
              or the N25Q's configuration registers and XIP",
    properties: &[
        PropertySpec {
            name: "size",
            kind: ValueKind::Size,
            required: false,
            summary: "how many bytes the part holds, a power of two (default 16M, a W25Q128)",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "the media slot holding the initial contents; the rest stays erased",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus to attach to, for a transactional link",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "mode",
            kind: ValueKind::Uint,
            required: false,
            summary: "SPI mode 0 or 3; the part accepts both and the fabric names one",
        },
        PropertySpec {
            name: "manufacturer",
            kind: ValueKind::Uint,
            required: false,
            summary: "the JEP106 manufacturer byte `9Fh` returns (default 0xef, Winbond)",
        },
        PropertySpec {
            name: "type",
            kind: ValueKind::Uint,
            required: false,
            summary: "the memory-type byte `9Fh` returns (default 0x40, W25Q in standard SPI)",
        },
        PropertySpec {
            name: "capacity",
            kind: ValueKind::Uint,
            required: false,
            summary: "the capacity byte `9Fh` returns (default log2 of `size`)",
        },
        PropertySpec {
            name: "device",
            kind: ValueKind::Uint,
            required: false,
            summary: "the device id `90h` and `ABh` return (default one less than `capacity`)",
        },
        PropertySpec {
            name: "unique-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "the 64-bit factory serial `4Bh` reports",
        },
        PropertySpec {
            name: "address-bytes",
            kind: ValueKind::Uint,
            required: false,
            summary: "3 or 4; which mode the part powers up in (default 3)",
        },
        PropertySpec {
            name: "readonly",
            kind: ValueKind::Bool,
            required: false,
            summary: "hold WP# low, so a status register with SRP0 set cannot be changed",
        },
        PropertySpec {
            name: "family",
            kind: ValueKind::Str,
            required: false,
            summary: "\"w25q\" (Winbond) or \"n25q\" (Micron) command set; default n25q when \
                      `manufacturer` is 0x20, else w25q",
        },
    ],
    construct: |props| Ok(Box::new(SpiNor::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(SpiNor::new(props)?)))
}

/// Register this class's snapshot upgrade steps.
///
/// `crate::machine::default_migrations` calls this, so a save state written by
/// an older build loads through [`Machine::load`](crate::machine::Machine::load)
/// with nothing for the caller to arrange.
///
/// # v1 -> v2: the shifter that v1 never wrote
///
/// v1 ended after the page-program latch's coverage map; v2 appends the seven
/// [`SlavePins`] shifter fields. The v1 encoding is therefore a *prefix* of the
/// v2 one, and the step is a verbatim copy followed by the shifter a v1 restore
/// left behind — the power-on one, because that is what `SpiNor::reset` puts
/// there and v1 never overwrote it.
///
/// That is the honest limit of this migration, and worth saying out loud: a v1
/// snapshot taken part way through a word does not carry the bits already
/// clocked in, so no upgrade can produce them. What the step guarantees is what
/// v1 *meant* — a part between frames restores exactly, and one caught mid-word
/// restores to the same wrong place v1 restored it to, rather than refusing to
/// load at all.
///
/// The copy is verbatim rather than field-by-field on purpose. Re-decoding
/// every field only to re-encode it identically would be a second copy of
/// `load` that nothing forces to stay in step, and it would reject bytes that
/// the v2 `load` — the real parser, which runs immediately afterwards — is
/// going to check anyway. Copying bounded by the input cannot itself be made to
/// panic or over-allocate, which is the property a migration owes an untrusted
/// snapshot (`fuzz/fuzz_targets/state_decoder.rs`).
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        // rx, tx, count: nothing shifted.
        out.write_u32(0)?;
        out.write_u32(0)?;
        out.write_u8(0)?;
        // selected: `SpiNor::reset` deasserts. sck: idle, which is what the
        // relative encoding calls `false` in either mode — the reason `save`
        // stores it relative at all. mosi: low. loaded: nothing preloaded.
        out.write_bool(false)?;
        out.write_bool(false)?;
        out.write_bool(false)?;
        out.write_bool(false)
    })?;
    // v2 -> v3: the same shape of step. v2 ended at the shifter; v3 appends
    // what a part leaves the factory with — the factory NVCR, the volatile
    // pair loaded from it, no flags, no XIP and no read in flight — which is
    // what every v2 part, W25Q or N25Q, was running with.
    //
    // v3 also counts the dummy field in clocks where v2 counted bytes. A v2
    // part can only have been caught inside a dummy phase by a controller
    // that stops mid-frame — a bit-banged link or a hand-driven chip select,
    // one line both — where a byte is eight clocks, so the field is scaled
    // by eight. It sits after the length-prefixed contents and phase, stream,
    // status number, output byte, a u64 address and the address count.
    migrations.register(CLASS_NAME, 2, |r, out| {
        let body = r.take(r.remaining())?;
        let start = out.len();
        out.extend_from_slice(body);
        if let Some(len) = body.get(..8) {
            let len = u64::from_le_bytes(len.try_into().unwrap_or([0xff; 8]));
            let at = usize::try_from(len)
                .ok()
                .and_then(|len| len.checked_add(8 + 4 + 8 + 1));
            if let Some(byte) = at.and_then(|at| out.get_mut(start + at)) {
                *byte = byte.saturating_mul(8);
            }
        }
        let factory = State::new(3, false, NVCR_FACTORY);
        out.write_u8(factory.vcr)?;
        out.write_u8(factory.evcr)?;
        out.write_u16(factory.nvcr)?;
        out.write_u8(0)?;
        out.write_u8(0)?;
        out.write_u8(0)?;
        out.write_bool(false)
    })
}

/// What the validator should know about `flash.spinor`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("size", ValueKind::Size))
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("mode", ValueKind::Uint).range(0, 3))
        .prop(PropSchema::new("manufacturer", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("type", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("capacity", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("device", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("unique-id", ValueKind::Uint))
        .prop(PropSchema::new("address-bytes", ValueKind::Uint).range(3, 4))
        .prop(PropSchema::new("readonly", ValueKind::Bool))
        .prop(PropSchema::new("family", ValueKind::Str))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
}

#[cfg(test)]
mod tests;
