//! The STM32 system-memory bootloader, over I2C, as a behavioural model.
//!
//! Every STM32 leaves the factory with a bootloader in *system memory*: a
//! ROM that lets a host program the flash over a serial interface without a
//! debugger. ST's ROM is ST's code and is not here. `st.sysboot` is what that
//! ROM **does**, written from the two application notes that describe it from
//! the outside — the protocol on the wire, which memory it reaches, and what it
//! leaves behind — as a device: it answers the bus, programs the flash and
//! hands the core over, and no guest code runs any of it.
//!
//! # Sources
//!
//! * ST **AN4221** Rev 16, *How to use I2C protocol in bootloader on STM32
//!   MCUs*: the command set (§2, Table 2), each command's frames (§2.1–§2.7,
//!   §2.12, §2.13) and the ACK/NACK/BUSY bytes.
//! * ST **AN2606** Rev 71, *STM32 microcontroller system memory boot mode*:
//!   §5 for the STM32C011 — Table 11 (the I2C1 target address
//!   `0b1100100x`, 0x64), Table 12 (bootloader V5.1) — Table 2's Pattern 11
//!   (how it is entered), Table 3 (I2C protocol V1.1, bootloader ID 0x51 at
//!   `0x1FFF17FE`) and Table 243 (the I2C timings).
//! * ST **RM0490** Rev 6 §3.1 (Table 9, the boot modes, and §3.1.4, the empty
//!   check) and §4 for the flash it programs; ST **DS13866** Rev 5 Table 42
//!   for how long that takes.
//!
//! No ROM image, driver, HAL, host tool or emulator source of any licence was
//! read (`ROADMAP.md` §1).
//!
//! # What the model is
//!
//! Three things the silicon does with one ROM, done here by one device:
//!
//! * **The boot decision.** At every reset the device evaluates RM0490
//!   Table 9 — `BOOT_LOCK`, `nBOOT_SEL`, `nBOOT0`, `nBOOT1` and the BOOT0 pin,
//!   and `FLASH_ACR.EMPTY` for the empty check of a blank part — and drives
//!   the answer onto `mem-mode0`/`mem-mode1`, which `st.syscfg` latches as
//!   `CFGR1.MEM_MODE`'s reset value. A board declares this object before
//!   SYSCFG so that its reset runs first.
//! * **System memory.** The `rom` region, 6 KiB at `0x1FFF_0000`, is what the
//!   boot alias shows at zero when `MEM_MODE` is 01. Its vector table points
//!   the core at two instructions of this crate's own — `WFI; B .-4` — so the
//!   core idles while the device does the work, exactly as a core waiting on
//!   a ROM's I2C polling loop does nothing a program can see. Byte `0x17FE`
//!   is AN2606 Table 3's bootloader ID, 0x51. A **fetch** from the region (a
//!   reset into it, or an application jumping to it) is what makes the
//!   bootloader live; a debugger's read is not.
//! * **The protocol**, on the named I2C bus at AN2606's address. A frame is
//!   parsed as its bytes arrive and acted on when it is complete; each answer
//!   waits in a queue for the host's next read. AN4221 §2's Note makes every
//!   frame — "Wait for ACK/NACK frame", "Receive Data frame" — an I2C
//!   communication of its own, so a read transaction reads **one** frame:
//!   a host that reads past its end gets `0xFF` for the extra bytes, and the
//!   next frame (Get's closing ACK, say) waits for its next transaction. A
//!   host that reads Get's data frame into a buffer one byte too long still
//!   finds the ACK where AN4221 Figure 2 puts it.
//!
//! # Commands
//!
//! The C011's bootloader speaks I2C protocol V1.1 (AN2606 Rev 71 Table 3,
//! "I2C1(V1.1)", bootloader V5.1 per Table 12), so Get reports N = 17
//! (0x11), version `0x11` and the seventeen commands AN4221 Rev 16 §2.1
//! lists for V1.1, in its order. V1.2 (the C071, AN2606 Table 3) adds `0xA1`,
//! No-Stretch Get Memory Checksum (AN4221 Table 3); the Special and Extended
//! Special commands (`0x50`/`0x51`) appear in no V1.x list. None of those is
//! the C011's, so they are NACKed as unknown (AN4221 Table 2, note 1). Of the
//! seventeen:
//!
//! | Code | Command | Here |
//! | --- | --- | --- |
//! | `0x00` | Get | the V1.1 list |
//! | `0x01` | Get Version | `0x11` |
//! | `0x02` | Get ID | the product ID, `0x0443` (RM0490 Table 178's `DEV_ID`) |
//! | `0x11` | Read Memory | flash, SRAM, system memory, the information block at `0x1FFF_7000` |
//! | `0x21` | Go | flash or SRAM; see below |
//! | `0x31`/`0x32` | Write Memory, No-Stretch | flash (through [`FlashPort`]) or SRAM, up to 256 bytes |
//! | `0x44`/`0x45` | Erase, No-Stretch | pages by number, or `0xFFFF` for the mass erase |
//! | `0x63`/`0x64`, `0x73`/`0x74`, `0x82`/`0x83`, `0x92`/`0x93` | the protection commands | **NACK**: not modelled |
//!
//! While `RDP` is not level 0, only Get, Get Version and Get ID are accepted
//! (AN4221 Table 2, note 2); everything else is NACKed.
//!
//! # Time: ACK, NACK and BUSY
//!
//! A write or an erase **takes effect at once** and its answer waits for the
//! time it took, counted on this device's clock — a 1 MHz domain, so the
//! `program-time`, `erase-time` and `mass-erase-time` properties are
//! microseconds, DS13866 Table 42's typical 85 µs a double word, 22 ms a page
//! and 22.1 ms for the mass erase by default. Until then:
//!
//! * after a **No-Stretch** command (`0x32`, `0x45`) the host's poll reads
//!   `BUSY` (0x76), and reads again until it gets ACK or NACK (AN4221 §2.12);
//! * after a **regular** one (`0x31`, `0x44`) the device **stretches SCL**
//!   once the host has addressed it for the answer, so the read completes
//!   when the work does (AN4221 §2, "instead of stretching the I2C line").
//!
//! A write transaction that addresses the device while it is busy is NACKed:
//! the bootloader is not listening yet. The host only ever loses time by it.
//!
//! # Go, and what is left behind
//!
//! On Go the device checks the address, reads the application's initial
//! stack pointer and reset vector from it, and ACKs. Once the host has read
//! that ACK it **pulses `core-reset`**, and the next two vector reads the
//! core makes from system memory return the application's two words: the core
//! comes out of reset with the application's `MSP` and starts at its reset
//! handler. That is AN4221 §2.5's "initializes the registers of the
//! peripherals used by the bootloader to their default reset values;
//! initializes the user application main stack pointer; jumps to the memory
//! location programmed in the received address + 4", done by the reset the
//! core already has.
//!
//! What stays is what AN4221 says stays: `MEM_MODE` is still 01, so system
//! memory is at zero and `VTOR` is zero — "Jumping to the application only
//! works if the user application correctly sets the vector table to point to
//! the application address" (§2.5, note). An application that takes an
//! interrupt without moving `VTOR` reaches this region's vectors and parks.
//!
//! # Known deviations
//!
//! * What the ROM drives for a read past the end of a frame is not in
//!   AN4221; the model returns `0xFF` and consumes nothing.
//! * The protection commands (Write Protect/Unprotect, Readout
//!   Protect/Unprotect and their No-Stretch forms) answer NACK, and a Write
//!   Memory into the option bytes is NACKed: neither is needed to install an
//!   application. Get still lists them, as the part does.
//! * The bootloader never touches RCC, I2C1 or the GPIOs: on the part it runs
//!   the core at 24 MHz with I2C1 in target mode on PB6/PB7 (AN2606 Table
//!   11) and puts them back before Go. Here the device answers the bus
//!   directly, so the application finds those registers at their reset
//!   values either way, which is what AN4221 promises.
//! * USART1 (the 0x7F autobaud handshake of AN2606 Figure 13) and the I2C
//!   timeout of AN2606 Table 243 (2 s between frames, then a system reset)
//!   are not modelled.
//! * The 3.5 KiB of SRAM the ROM uses (AN2606 Table 11) is not touched, so a
//!   host that writes there is not overwritten.
//!
//! # Wiring
//!
//! ```text
//! object sysboot "st.sysboot" { clock = blclk, space = mem, flash = eflash, bus = "i2c1" }
//! map  mem 0x1fff0000 size 6K = sysboot
//! wire sysboot.mem-mode0  -> syscfg.mem-mode0
//! wire sysboot.mem-mode1  -> syscfg.mem-mode1
//! wire sysboot.core-reset -> sysreset.in4      # the core's reset, through the board's OR
//! ```
//!
//! `boot0` is an input for the BOOT0 pin, and a property for a board that
//! straps it.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{
    Device, DeviceClass, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::RegionRef;
use crate::core::space::{AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::flash::FlashPort;
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.sysboot";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 3;

/// The read window's encodings in a snapshot: the timed answer, a frame
/// with so many bytes left, and a v2 snapshot's "derive it".
const WINDOW_ANSWER: u8 = 0;
const WINDOW_FRAME: u8 = 1;
const WINDOW_LEGACY: u8 = 2;
/// The frame count a v2 snapshot migrates with: one frame, whatever is queued.
const LEGACY_FRAMES: u32 = u32::MAX;

/// "ACK = 0x79" (AN4221 §2).
pub const ACK: u8 = 0x79;
/// "NACK = 0x1F".
pub const NACK: u8 = 0x1f;
/// "BUSY = 0x76", a No-Stretch command's answer while it runs.
pub const BUSY: u8 = 0x76;

/// I2C protocol V1.1, the C011's (AN2606 Table 3).
pub const PROTOCOL_VERSION: u8 = 0x11;

/// What Get lists after the version for protocol V1.1, in AN4221 §2.1's order.
pub const COMMANDS: [u8; 17] = [
    0x00, 0x01, 0x02, 0x11, 0x21, 0x31, 0x44, 0x63, 0x73, 0x82, 0x92, 0x32, 0x45, 0x64, 0x74, 0x83,
    0x93,
];

/// The C011's seven-bit target address, `0b1100100x` (AN2606 Table 11).
pub const DEFAULT_ADDRESS: u8 = 0x64;

/// Where system memory is (RM0490 §3.1, AN2606 Table 11).
pub const ROM_BASE: u64 = 0x1fff_0000;

/// "6 Kbytes, starting from address 0x1FFF0000 contain the bootloader
/// firmware" (AN2606 Table 11).
pub const ROM_SIZE: u64 = 6 * 1024;

/// AN2606 Table 3: the bootloader ID's "Memory location", as an offset.
const ID_OFFSET: u64 = 0x17fe;

/// AN2606 Table 3's bootloader ID for the STM32C011xx.
pub const BOOTLOADER_ID: u8 = 0x51;

/// The product ID Get ID answers: `DBG_IDCODE.DEV_ID` (RM0490 Table 178).
pub const DEFAULT_PID: u16 = 0x443;

/// The initial stack pointer system memory's vector table gives: the top of
/// the "3.5 Kbytes, starting from address 0x20000000" the bootloader uses
/// (AN2606 Table 11). Nothing is pushed there; it is what a core reading the
/// table sees.
const STACK: u32 = 0x2000_0e00;

/// Where the idle loop sits: past a Cortex-M0+'s sixteen system vectors and
/// thirty-two interrupts.
const PARK_OFFSET: u64 = 0xc0;

/// `WFI` and `B .-4` (ARMv6-M ARM, DDI 0419E, A6.7.79 and A6.7.10 T2), the
/// two halfwords every vector of system memory points at.
const PARK: [u16; 2] = [0xbf30, 0xe7fd];

/// The main flash and SRAM, where the C0 has them (RM0490 §2.2).
const FLASH_BASE: u64 = 0x0800_0000;
const SRAM_BASE: u64 = 0x2000_0000;

/// The information block: OTP, engineering bytes and option bytes (RM0490
/// Table 6), which Read Memory may read wherever the board maps something.
const INFO_BASE: u64 = 0x1fff_7000;
const INFO_SIZE: u64 = 0x1000;

/// The flash interface registers the boot decision reads (RM0490 §4.7).
const FLASH_ACR: u64 = 0x00;
const FLASH_OPTR: u64 = 0x20;
const FLASH_SECR: u64 = 0x80;
/// `FLASH_ACR.EMPTY` (RM0490 §4.7.1).
const ACR_EMPTY: u32 = 1 << 16;
/// `FLASH_SECR.BOOT_LOCK` (RM0490 §4.7.17).
const SECR_BOOT_LOCK: u32 = 1 << 16;
/// `FLASH_OPTR.NBOOT_SEL`, `NBOOT1`, `NBOOT0` (RM0490 §4.7.6).
const OPTR_NBOOT_SEL: u32 = 1 << 24;
const OPTR_NBOOT1: u32 = 1 << 25;
const OPTR_NBOOT0: u32 = 1 << 26;
/// `RDP` level 0 (RM0490 §4.5.1).
const RDP_LEVEL0: u32 = 0xaa;

/// DS13866 Table 42, typical: a double word, a 2 KiB page, the mass erase,
/// in microseconds.
const DEFAULT_PROGRAM_US: u64 = 85;
const DEFAULT_ERASE_US: u64 = 22_000;
const DEFAULT_MASS_ERASE_US: u64 = 22_100;

/// "The maximum number of pages or sectors that can be erased in the same
/// command is 512" (AN4221 §2.7).
const MAX_ERASE_PAGES: u32 = 512;

/// How long after the host has read Go's ACK the core is handed over, in
/// ticks: the instructions the ROM runs to get there.
const GO_DELAY: u64 = 1;

/// The output pins.
const MEM_MODE_PIN: &str = "mem-mode";
const CORE_RESET_PIN: &str = "core-reset";
/// The BOOT0 input.
const BOOT0_PIN: &str = "boot0";

/// Which memory the boot configuration selects (RM0490 Table 9).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum BootArea {
    /// The main flash, aliased at zero.
    MainFlash,
    /// System memory: the bootloader.
    SystemMemory,
    /// The embedded SRAM.
    Sram,
}

impl BootArea {
    /// The `SYSCFG_CFGR1.MEM_MODE` encoding that maps it at zero (RM0490
    /// §9.1.1).
    #[must_use]
    pub const fn mem_mode(self) -> u32 {
        match self {
            BootArea::MainFlash => 0b00,
            BootArea::SystemMemory => 0b01,
            BootArea::Sram => 0b11,
        }
    }

    /// RM0490 Table 9 and §3.1.4: what boots, from the flash interface's
    /// `OPTR`, `SECR` and `ACR` and the level on the BOOT0 pin.
    #[must_use]
    pub const fn select(optr: u32, secr: u32, acr: u32, boot0_pin: bool) -> BootArea {
        if secr & SECR_BOOT_LOCK != 0 {
            // "Setting the BOOT_LOCK bit forces the boot from a unique entry
            // point in the main flash memory, regardless of the boot mode
            // configuration pin, bits, and the EMPTY flag" (§3.1.3).
            return BootArea::MainFlash;
        }
        // nBOOT_SEL picks where BOOT0 comes from: the pin (legacy) or the
        // inverse of nBOOT0.
        let boot0 = if optr & OPTR_NBOOT_SEL != 0 {
            optr & OPTR_NBOOT0 == 0
        } else {
            boot0_pin
        };
        if !boot0 {
            // "Boot forced to system memory when EMPTY flag ... is set."
            return if acr & ACR_EMPTY != 0 {
                BootArea::SystemMemory
            } else {
                BootArea::MainFlash
            };
        }
        if optr & OPTR_NBOOT1 != 0 {
            BootArea::SystemMemory
        } else {
            BootArea::Sram
        }
    }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// What the next bytes the host writes are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// A command code and its complement.
    Command,
    /// Four address bytes, most significant first, and their XOR.
    Address,
    /// Read Memory's count less one and its complement.
    ReadCount,
    /// Write Memory's count less one, the data and the XOR of both.
    WriteData,
    /// Erase's two-byte count less one, or a special erase, and its XOR.
    EraseCount,
    /// That many page numbers, two bytes each, and their XOR.
    ErasePages(u16),
}

impl Stage {
    /// How many bytes complete a frame of this stage, given what has arrived.
    fn frame_len(self, rx: &[u8]) -> usize {
        match self {
            Stage::Command | Stage::ReadCount => 2,
            Stage::Address => 5,
            Stage::EraseCount => 3,
            Stage::ErasePages(n) => 2 * usize::from(n) + 1,
            Stage::WriteData => rx.first().map_or(usize::MAX, |n| usize::from(*n) + 3),
        }
    }

    fn encode(self) -> (u8, u16) {
        match self {
            Stage::Command => (0, 0),
            Stage::Address => (1, 0),
            Stage::ReadCount => (2, 0),
            Stage::WriteData => (3, 0),
            Stage::EraseCount => (4, 0),
            Stage::ErasePages(n) => (5, n),
        }
    }

    fn decode(tag: u8, n: u16) -> Option<Stage> {
        Some(match tag {
            0 => Stage::Command,
            1 => Stage::Address,
            2 => Stage::ReadCount,
            3 => Stage::WriteData,
            4 => Stage::EraseCount,
            5 if u32::from(n) >= 1 && u32::from(n) <= MAX_ERASE_PAGES => Stage::ErasePages(n),
            _ => return None,
        })
    }
}

/// The last answer of a command that takes time: what it will be, the tick
/// it is ready on, and whether the host waits by stretching or by polling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Answer {
    byte: u8,
    at: u64,
    stretch: bool,
}

/// Where a Go is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Go {
    /// No Go in progress.
    Idle,
    /// The address was good and the ACK is queued; the hand-over follows
    /// the host's read of it.
    Armed { sp: u32, pc: u32 },
    /// The ACK was read; the core is reset on `at`.
    Due { at: u64, sp: u32, pc: u32 },
    /// The core was reset; its next reads of vectors 0 and 1 from system
    /// memory get the application's, once each.
    Vectors { sp: Option<u32>, pc: Option<u32> },
}

/// Everything a snapshot carries.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// Domain ticks simulated.
    tick: u64,
    /// Whether the core is in the bootloader, so the device answers the bus.
    active: bool,
    stage: Stage,
    /// The command whose frames are arriving.
    cmd: u8,
    /// The address its address frame gave.
    addr: u32,
    /// The frame being collected.
    rx: Vec<u8>,
    /// Bytes queued for the host's reads, and how far it has read.
    tx: Vec<u8>,
    tx_pos: usize,
    /// Where each queued frame ends in `tx`, ascending; the last is
    /// `tx.len()`. AN4221 §2's Note makes every frame its own I2C
    /// communication, so a read transaction reads one frame and no further.
    tx_ends: Vec<usize>,
    /// What the read transaction in progress may still take: `Some(n)`, the
    /// `n` bytes left of the queued frame it began on; `None`, the timed
    /// answer, because it began with nothing queued.
    window: Option<usize>,
    answer: Option<Answer>,
    go: Go,
    /// Whether the device is addressed, and for a read.
    addressed: bool,
    reading: bool,
    /// Whether the byte the last read put on the bus was one its acknowledge
    /// consumes: a queued byte or a ready answer, and not a BUSY.
    ///
    /// The acknowledge comes nine clocks after the byte was put out, and on a
    /// wired bus — a host bit-banging through `i2c.bridge` — time passes in
    /// between. Deciding again at the acknowledge would let an answer that
    /// fell due in those nine clocks be consumed by the acknowledge of the
    /// BUSY that went out before it, and the host's next poll would read the
    /// pull-up. A transactional read takes both in one instant, where the two
    /// decisions agree.
    presented: bool,
}

impl State {
    fn fresh(tick: u64, active: bool) -> State {
        State {
            tick,
            active,
            stage: Stage::Command,
            cmd: 0,
            addr: 0,
            rx: Vec::new(),
            tx: Vec::new(),
            tx_pos: 0,
            tx_ends: Vec::new(),
            window: Some(0),
            answer: None,
            go: Go::Idle,
            addressed: false,
            reading: false,
            presented: false,
        }
    }

    /// Back to waiting for a command, with the protocol forgotten.
    fn restart(&mut self) {
        *self = State::fresh(self.tick, self.active);
    }

    /// Queue frames for the host's reads, each read on its own.
    fn queue(&mut self, frames: Vec<Vec<u8>>) {
        for frame in frames.into_iter().filter(|f| !f.is_empty()) {
            self.tx.extend_from_slice(&frame);
            self.tx_ends.push(self.tx.len());
        }
    }

    /// Forget whatever is queued.
    fn drop_queue(&mut self) {
        self.tx.clear();
        self.tx_ends.clear();
        self.tx_pos = 0;
    }

    /// A read transaction begins: it may take the rest of the frame at the
    /// head of the queue, or the timed answer if nothing is queued.
    fn open_window(&mut self) {
        self.window = self
            .tx_ends
            .iter()
            .find(|&&end| end > self.tx_pos)
            .map(|&end| end - self.tx_pos);
    }

    /// The byte a read would return at `now`, and whether reading it
    /// consumes it.
    fn next_byte(&self, now: u64) -> (u8, bool) {
        match self.window {
            // A read past the frame's end in the same transaction: AN4221
            // does not say what the ROM puts on the bus, and the next frame
            // is the next transaction's. The released line reads as ones.
            Some(0) => (0xff, false),
            Some(_) => match self.tx.get(self.tx_pos) {
                Some(&b) => (b, true),
                None => (0xff, false),
            },
            None => match self.answer {
                Some(a) if now >= a.at => (a.byte, true),
                Some(_) => (BUSY, false),
                None => (0xff, false),
            },
        }
    }
}

/// What a complete frame asks of the world outside the device.
#[derive(Debug)]
enum Work {
    /// Nothing: the answer is known.
    None,
    /// Read Memory: `len` bytes at `addr`.
    Read { addr: u32, len: usize },
    /// Go: fetch the vectors at `addr`.
    Go { addr: u32 },
    /// Write Memory.
    Write {
        addr: u32,
        data: Vec<u8>,
        stretch: bool,
    },
    /// Erase: pages, or every page.
    Erase {
        pages: Option<Vec<u16>>,
        stretch: bool,
    },
}

/// What [`Shared::decide`] settles under the lock.
struct Decision {
    /// Frames, each read in a transaction of its own.
    reply: Vec<Vec<u8>>,
    next: Stage,
    work: Work,
}

impl Decision {
    fn nack() -> Decision {
        Decision {
            reply: alloc::vec![alloc::vec![NACK]],
            next: Stage::Command,
            work: Work::None,
        }
    }

    fn ack(next: Stage) -> Decision {
        Decision {
            reply: alloc::vec![alloc::vec![ACK]],
            next,
            work: Work::None,
        }
    }
}

/// The finished work: bytes to queue, a timed answer, and a Go to arm.
struct Outcome {
    reply: Vec<Vec<u8>>,
    answer: Option<(u8, u64, bool)>,
    go: Option<(u32, u32)>,
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// Everything the bus face, the ROM region and the device share.
struct Shared {
    state: Mutex<State>,
    address: u8,
    pid: u16,
    rom_base: u64,
    ram_size: u64,
    program_us: u64,
    erase_us: u64,
    mass_erase_us: u64,
    /// The BOOT0 strap, and the pin's level when one is wired.
    boot0_strap: bool,
    boot0_wired: AtomicBool,
    boot0_level: AtomicBool,
    /// What the last reset decided, as a `MEM_MODE` encoding.
    mem_mode: AtomicU32,
    flash: Mutex<Option<FlashPort>>,
    /// Weak: the space holds system memory, which holds this.
    space: Mutex<Option<Weak<AddressSpace>>>,
    mem_mode_out: Mutex<[Option<WireSource>; 2]>,
    core_reset_out: Mutex<Option<WireSource>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Sysboot");
        s.field("address", &self.address);
        match self.state.try_lock() {
            Some(state) => s
                .field("active", &state.active)
                .field("stage", &state.stage)
                .field("go", &state.go),
            None => s.field("state", &"<in use>"),
        };
        s.finish()
    }
}

/// No event pending.
const NO_EVENT: u64 = u64::MAX;

impl Shared {
    fn publish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = match state.go {
            Go::Due { at, .. } => at.max(state.tick.saturating_add(1)),
            _ => NO_EVENT,
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Where this device's domain has got to: the scheduler's published
    /// present, not a catch-up, for the re-entrancy reason `atmel.at24c`
    /// gives — the bus calls arrive from inside another device's event.
    fn now(&self, state: &State) -> u64 {
        let handle = self.lazy.lock().clone();
        match handle {
            Some(handle) => handle.present_tick().max(state.tick),
            None => state.tick,
        }
    }

    fn flash(&self) -> Option<FlashPort> {
        self.flash.lock().clone()
    }

    fn space(&self) -> Option<Arc<AddressSpace>> {
        self.space.lock().as_ref().and_then(Weak::upgrade)
    }

    /// Whether `RDP` is above level 0, which leaves only Get, Get Version and
    /// Get ID (AN4221 Table 2, note 2).
    fn protected(&self) -> bool {
        self.flash()
            .is_some_and(|f| f.register(FLASH_OPTR) & 0xff != RDP_LEVEL0)
    }

    fn flash_size(&self) -> u64 {
        self.flash().map_or(0, |f| f.size())
    }

    /// Whether `[addr, addr + len)` lies wholly inside one of `areas`.
    fn inside(areas: &[(u64, u64)], addr: u64, len: u64) -> bool {
        areas
            .iter()
            .any(|&(base, size)| addr >= base && addr.saturating_add(len) <= base + size)
    }

    /// Where Write Memory and Go may go: the flash and the SRAM.
    fn writable(&self) -> [(u64, u64); 2] {
        [(FLASH_BASE, self.flash_size()), (SRAM_BASE, self.ram_size)]
    }

    /// Where Read Memory may read.
    fn readable(&self) -> [(u64, u64); 4] {
        [
            (FLASH_BASE, self.flash_size()),
            (SRAM_BASE, self.ram_size),
            (self.rom_base, ROM_SIZE),
            (INFO_BASE, INFO_SIZE),
        ]
    }

    /// Settle what a complete frame means, under the lock: the bytes to queue
    /// at once, the stage after it, and any work outside the device.
    fn decide(&self, state: &mut State, frame: &[u8], protected: bool) -> Decision {
        let xor = |bytes: &[u8]| bytes.iter().fold(0u8, |a, b| a ^ b);
        match state.stage {
            Stage::Command => {
                let (cmd, check) = (frame[0], frame[1]);
                if cmd ^ check != 0xff {
                    return Decision::nack();
                }
                if !matches!(cmd, 0x00..=0x02) && protected {
                    return Decision::nack();
                }
                state.cmd = cmd;
                match cmd {
                    0x00 => {
                        // AN4221 §2.1, Figures 2 and 3: an ACK frame, the
                        // data frame (N, the version, the codes), an ACK frame.
                        let mut data = alloc::vec![COMMANDS.len() as u8, PROTOCOL_VERSION];
                        data.extend_from_slice(&COMMANDS);
                        Decision {
                            reply: alloc::vec![alloc::vec![ACK], data, alloc::vec![ACK]],
                            next: Stage::Command,
                            work: Work::None,
                        }
                    }
                    0x01 => Decision {
                        // AN4221 §2.2, Figures 4 and 5.
                        reply: alloc::vec![
                            alloc::vec![ACK],
                            alloc::vec![PROTOCOL_VERSION],
                            alloc::vec![ACK],
                        ],
                        next: Stage::Command,
                        work: Work::None,
                    },
                    0x02 => {
                        let [hi, lo] = self.pid.to_be_bytes();
                        Decision {
                            // AN4221 §2.3, Figures 6 and 7.
                            reply: alloc::vec![
                                alloc::vec![ACK],
                                alloc::vec![0x01, hi, lo],
                                alloc::vec![ACK],
                            ],
                            next: Stage::Command,
                            work: Work::None,
                        }
                    }
                    0x11 | 0x21 | 0x31 | 0x32 => Decision::ack(Stage::Address),
                    0x44 | 0x45 => Decision::ack(Stage::EraseCount),
                    // The protection commands, and anything unknown.
                    _ => Decision::nack(),
                }
            }
            Stage::Address => {
                if xor(frame) != 0 {
                    return Decision::nack();
                }
                let addr = u32::from_be_bytes([frame[0], frame[1], frame[2], frame[3]]);
                let at = u64::from(addr);
                state.addr = addr;
                match state.cmd {
                    0x11 if Self::inside(&self.readable(), at, 1) => {
                        Decision::ack(Stage::ReadCount)
                    }
                    0x21 if Self::inside(&self.writable(), at, 8) => Decision {
                        reply: Vec::new(),
                        next: Stage::Command,
                        work: Work::Go { addr },
                    },
                    0x31 | 0x32 if Self::inside(&self.writable(), at, 1) => {
                        Decision::ack(Stage::WriteData)
                    }
                    _ => Decision::nack(),
                }
            }
            Stage::ReadCount => {
                if frame[0] ^ frame[1] != 0xff {
                    return Decision::nack();
                }
                let len = usize::from(frame[0]) + 1;
                if !Self::inside(&self.readable(), u64::from(state.addr), len as u64) {
                    return Decision::nack();
                }
                Decision {
                    reply: Vec::new(),
                    next: Stage::Command,
                    work: Work::Read {
                        addr: state.addr,
                        len,
                    },
                }
            }
            Stage::WriteData => {
                if xor(frame) != 0 {
                    return Decision::nack();
                }
                let data = frame[1..frame.len() - 1].to_vec();
                if !Self::inside(&self.writable(), u64::from(state.addr), data.len() as u64) {
                    return Decision::nack();
                }
                Decision {
                    reply: Vec::new(),
                    next: Stage::Command,
                    work: Work::Write {
                        addr: state.addr,
                        data,
                        stretch: state.cmd == 0x31,
                    },
                }
            }
            Stage::EraseCount => {
                if xor(frame) != 0 {
                    return Decision::nack();
                }
                let count = u16::from_be_bytes([frame[0], frame[1]]);
                match count {
                    0xffff => Decision {
                        reply: Vec::new(),
                        next: Stage::Command,
                        work: Work::Erase {
                            pages: None,
                            stretch: state.cmd == 0x44,
                        },
                    },
                    // The bank erases mean nothing on a one-bank part and
                    // 0xFFF0-0xFFFC are reserved: "Requested Special Erase
                    // command is NACK-ed if not supported" (AN4221 Figure 15).
                    0xfff0..=0xfffe => Decision::nack(),
                    n if u32::from(n) < MAX_ERASE_PAGES => Decision::ack(Stage::ErasePages(n + 1)),
                    _ => Decision::nack(),
                }
            }
            Stage::ErasePages(n) => {
                if xor(frame) != 0 {
                    return Decision::nack();
                }
                let pages: Vec<u16> = frame[..2 * usize::from(n)]
                    .chunks(2)
                    .map(|p| u16::from_be_bytes([p[0], p[1]]))
                    .collect();
                Decision {
                    reply: Vec::new(),
                    next: Stage::Command,
                    work: Work::Erase {
                        pages: Some(pages),
                        stretch: state.cmd == 0x44,
                    },
                }
            }
        }
    }

    /// Do the work a frame asked for. Called with no lock of ours held: it
    /// reaches the flash interface and the address space.
    fn perform(&self, work: Work) -> Outcome {
        let nack = || Outcome {
            reply: alloc::vec![alloc::vec![NACK]],
            answer: None,
            go: None,
        };
        let space = self.space();
        match work {
            Work::None => Outcome {
                reply: Vec::new(),
                answer: None,
                go: None,
            },
            Work::Read { addr, len } => {
                let mut data = alloc::vec![0u8; len];
                let ok = space.is_some_and(|s| {
                    s.read_bytes(u64::from(addr), &mut data, MemAttrs::DEBUG)
                        .is_ok()
                });
                if !ok {
                    return nack();
                }
                // The ACK frame, then the data frame (AN4221 §2.4).
                Outcome {
                    reply: alloc::vec![alloc::vec![ACK], data],
                    answer: None,
                    go: None,
                }
            }
            Work::Go { addr } => {
                let mut words = [0u8; 8];
                let ok = space.is_some_and(|s| {
                    s.read_bytes(u64::from(addr), &mut words, MemAttrs::DEBUG)
                        .is_ok()
                });
                if !ok {
                    return nack();
                }
                let sp = u32::from_le_bytes([words[0], words[1], words[2], words[3]]);
                let pc = u32::from_le_bytes([words[4], words[5], words[6], words[7]]);
                Outcome {
                    reply: alloc::vec![alloc::vec![ACK]],
                    answer: None,
                    go: Some((sp, pc)),
                }
            }
            Work::Write {
                addr,
                data,
                stretch,
            } => {
                let at = u64::from(addr);
                if at >= FLASH_BASE && at < FLASH_BASE + self.flash_size() {
                    let Some(flash) = self.flash() else {
                        return nack();
                    };
                    let first = (at - FLASH_BASE) & !7;
                    let end = at - FLASH_BASE + data.len() as u64;
                    let double_words = (end - first).div_ceil(8);
                    let byte = match flash.program(at - FLASH_BASE, &data) {
                        Ok(()) => ACK,
                        Err(_) => NACK,
                    };
                    Outcome {
                        reply: Vec::new(),
                        answer: Some((byte, double_words * self.program_us, stretch)),
                        go: None,
                    }
                } else {
                    let ok =
                        space.is_some_and(|s| s.write_bytes(at, &data, MemAttrs::DEBUG).is_ok());
                    Outcome {
                        reply: alloc::vec![alloc::vec![if ok { ACK } else { NACK }]],
                        answer: None,
                        go: None,
                    }
                }
            }
            Work::Erase { pages, stretch } => {
                let Some(flash) = self.flash() else {
                    return nack();
                };
                let (ok, time) = match pages {
                    None => (flash.mass_erase().is_ok(), self.mass_erase_us),
                    Some(pages) => {
                        let count = flash.size() / flash.page_size();
                        if pages.iter().any(|p| u64::from(*p) >= count) {
                            return nack();
                        }
                        let ok = pages
                            .iter()
                            .all(|p| flash.erase_page(u64::from(*p)).is_ok());
                        (ok, pages.len() as u64 * self.erase_us)
                    }
                };
                Outcome {
                    reply: Vec::new(),
                    answer: Some((if ok { ACK } else { NACK }, time, stretch)),
                    go: None,
                }
            }
        }
    }

    /// A frame is complete: decide, do, and queue the answer.
    fn complete_frame(&self) {
        // Asked before our lock is taken: it reads the flash interface, whose
        // lock ranks with ours.
        let protected = self.protected();
        let work = {
            let mut state = self.state.lock();
            let frame = core::mem::take(&mut state.rx);
            let decision = self.decide(&mut state, &frame, protected);
            state.stage = decision.next;
            state.queue(decision.reply);
            decision.work
        };
        if matches!(work, Work::None) {
            return;
        }
        let outcome = self.perform(work);
        let mut state = self.state.lock();
        let now = self.now(&state);
        state.queue(outcome.reply);
        if let Some((byte, time, stretch)) = outcome.answer {
            state.answer = Some(Answer {
                byte,
                at: now.saturating_add(time),
                stretch,
            });
        }
        if let Some((sp, pc)) = outcome.go {
            state.go = Go::Armed { sp, pc };
        }
    }

    /// Drive `mem-mode0`/`mem-mode1` with what the last reset decided.
    fn drive_mem_mode(&self) {
        let mode = self.mem_mode.load(Ordering::Relaxed);
        let outs = self.mem_mode_out.lock().clone();
        for (bit, out) in outs.iter().enumerate() {
            if let Some(out) = out {
                out.set(if mode & (1 << bit) != 0 {
                    Level::High
                } else {
                    Level::Low
                });
            }
        }
    }

    /// RM0490 Table 9, from the flash interface and the BOOT0 pin.
    fn boot_area(&self) -> BootArea {
        let Some(flash) = self.flash() else {
            return BootArea::MainFlash;
        };
        let pin = if self.boot0_wired.load(Ordering::Relaxed) {
            self.boot0_level.load(Ordering::Relaxed)
        } else {
            self.boot0_strap
        };
        BootArea::select(
            flash.register(FLASH_OPTR),
            flash.register(FLASH_SECR),
            flash.register(FLASH_ACR),
            pin,
        )
    }

    /// Simulate forward; hand the core over if a Go is due.
    fn advance_to(&self, target: u64) {
        let pulse = {
            let mut state = self.state.lock();
            if target <= state.tick {
                return;
            }
            state.tick = target;
            let pulse = match state.go {
                Go::Due { at, sp, pc } if at <= target => {
                    state.go = Go::Vectors {
                        sp: Some(sp),
                        pc: Some(pc),
                    };
                    state.active = false;
                    state.stage = Stage::Command;
                    state.rx.clear();
                    state.drop_queue();
                    state.answer = None;
                    true
                }
                _ => false,
            };
            self.publish(&state);
            pulse
        };
        if pulse {
            // Outside the critical section: the core's reset input.
            let out = self.core_reset_out.lock().clone();
            if let Some(out) = out {
                out.pulse(Level::High);
            }
        }
    }

    /// The bytes of system memory at `offset`, as the image has them.
    fn rom_byte(&self, offset: u64) -> u8 {
        let word = |value: u32, at: u64| value.to_le_bytes()[(at & 3) as usize];
        let park = (self.rom_base + PARK_OFFSET) as u32 | 1;
        match offset {
            0..=3 => word(STACK, offset),
            4..PARK_OFFSET => word(park, offset),
            o if (PARK_OFFSET..PARK_OFFSET + 4).contains(&o) => {
                let half = PARK[((o - PARK_OFFSET) / 2) as usize];
                half.to_le_bytes()[(o & 1) as usize]
            }
            ID_OFFSET => BOOTLOADER_ID,
            _ => 0,
        }
    }
}

impl I2cSlave for Shared {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut state = self.state.lock();
        if address != Address::Seven(self.address) || !state.active {
            state.addressed = false;
            state.reading = false;
            return Ack::Nack;
        }
        if dir == Direction::Write {
            let now = self.now(&state);
            if state.answer.is_some_and(|a| now < a.at) {
                // Still writing or erasing: not listening yet.
                state.addressed = false;
                return Ack::Nack;
            }
            // The host has moved on: whatever it did not read is dropped,
            // and a Go whose ACK it never collected does not happen.
            state.drop_queue();
            state.answer = None;
            if matches!(state.go, Go::Armed { .. }) {
                state.go = Go::Idle;
            }
        }
        state.addressed = true;
        state.reading = dir == Direction::Read;
        if state.reading {
            state.open_window();
        }
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let complete = {
            let mut state = self.state.lock();
            if !state.addressed || state.reading {
                return Ack::Nack;
            }
            state.rx.push(byte);
            state.rx.len() >= state.stage.frame_len(&state.rx)
        };
        if complete {
            self.complete_frame();
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let mut state = self.state.lock();
        if !state.addressed || !state.reading {
            return 0xff;
        }
        let now = self.now(&state);
        let (byte, consumed) = state.next_byte(now);
        state.presented = consumed;
        byte
    }

    fn read_ack(&self, _ack: Ack) {
        let moved = {
            let mut state = self.state.lock();
            if !state.addressed || !state.reading {
                return;
            }
            let now = self.now(&state);
            if !core::mem::take(&mut state.presented) {
                return;
            }
            if let Some(left) = state.window {
                state.window = Some(left - 1);
                state.tx_pos += 1;
                if state.tx_pos == state.tx.len() {
                    state.drop_queue();
                    if let Go::Armed { sp, pc } = state.go {
                        // The ACK is out: the ROM jumps.
                        state.go = Go::Due {
                            at: now.saturating_add(GO_DELAY),
                            sp,
                            pc,
                        };
                        self.publish(&state);
                        true
                    } else {
                        false
                    }
                } else {
                    false
                }
            } else {
                state.answer = None;
                false
            }
        };
        if moved {
            let handle = self.lazy.lock().clone();
            if let Some(handle) = handle {
                handle.event_moved();
            }
        }
    }

    fn stop(&self) {
        let mut state = self.state.lock();
        state.addressed = false;
        state.reading = false;
    }

    fn stretching(&self) -> bool {
        let state = self.state.lock();
        if !state.addressed || !state.reading || state.window.is_some() {
            return false;
        }
        match state.answer {
            Some(a) if a.stretch => self.now(&state) < a.at,
            _ => false,
        }
    }

    fn peek(&self) -> u8 {
        let state = self.state.lock();
        if !state.addressed || !state.reading {
            return 0xff;
        }
        let now = self.now(&state);
        state.next_byte(now).0
    }
}

/// System memory, as the address space sees it.
#[derive(Debug)]
struct Rom {
    shared: Arc<Shared>,
}

impl MemOps for Rom {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if offset.saturating_add(dst.len() as u64) > ROM_SIZE {
            return Err(BusError::Unassigned);
        }
        if attrs.debug {
            // A debugger sees the image and moves nothing.
            for (i, b) in dst.iter_mut().enumerate() {
                *b = self.shared.rom_byte(offset + i as u64);
            }
            return Ok(());
        }
        let mut state = self.shared.state.lock();
        for (i, b) in dst.iter_mut().enumerate() {
            *b = self.shared.rom_byte(offset + i as u64);
        }
        if let Go::Vectors { sp, pc } = &mut state.go {
            // The reset Go asked for: the core's two vector reads get the
            // application's words, once each.
            let slot = match offset {
                _ if attrs.is_fetch() || dst.len() != 4 => None,
                0 => Some(&mut *sp),
                4 => Some(&mut *pc),
                _ => None,
            };
            if let Some(v) = slot.and_then(Option::take) {
                dst.copy_from_slice(&v.to_le_bytes());
            }
            if sp.is_none() && pc.is_none() {
                state.go = Go::Idle;
            }
            return Ok(());
        }
        if attrs.is_fetch() && !state.active {
            // The core is running the ROM: the bootloader is live.
            state.active = true;
            state.restart();
        }
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        // System memory is a ROM.
        Err(BusError::Protected)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
    }
}

/// The BOOT0 pin.
#[derive(Debug)]
struct Boot0Pin {
    shared: Arc<Shared>,
    inputs: FanIn,
}

impl WireSink for Boot0Pin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        self.shared.boot0_level.store(
            self.inputs.resolve(Resolve::Or).is_high(),
            Ordering::Relaxed,
        );
    }
}

/// The `st.sysboot` device: an STM32 system-memory bootloader on I2C.
#[derive(Debug)]
pub struct Sysboot {
    shared: Arc<Shared>,
    rom: RegionRef,
    bus: Option<Arc<I2cBus>>,
    /// The `flash` link: the object whose [`FlashPort`] it programs.
    flash_path: String,
    pins: Mutex<Vec<Arc<Boot0Pin>>>,
}

impl Sysboot {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property.
    pub fn new(props: &Props) -> Result<Sysboot> {
        let mut r = props.reader();
        let bus = r.optional_str("bus")?;
        let flash_path = r.require_link("flash")?.as_str().to_string();
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0x08..=0x77)? as u8;
        let pid = r.or_range("pid", u64::from(DEFAULT_PID), 0..=0xffff)? as u16;
        let rom_base = r.or_addr("rom-base", ROM_BASE)?;
        let ram_size = r.or_size("ram-size", 6 * 1024)?;
        let program_us = r.or("program-time", DEFAULT_PROGRAM_US)?;
        let erase_us = r.or("erase-time", DEFAULT_ERASE_US)?;
        let mass_erase_us = r.or("mass-erase-time", DEFAULT_MASS_ERASE_US)?;
        let boot0 = r.or("boot0", false)?;
        r.finish()?;
        let bus = bus.map(|name| buses::attach(props, name)).transpose()?;
        Ok(Sysboot::build(
            bus,
            flash_path,
            Config {
                address,
                pid,
                rom_base,
                ram_size,
                program_us,
                erase_us,
                mass_erase_us,
                boot0,
            },
        ))
    }

    fn build(bus: Option<Arc<I2cBus>>, flash_path: String, config: Config) -> Sysboot {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, false)),
            address: config.address,
            pid: config.pid,
            rom_base: config.rom_base,
            ram_size: config.ram_size,
            program_us: config.program_us,
            erase_us: config.erase_us,
            mass_erase_us: config.mass_erase_us,
            boot0_strap: config.boot0,
            boot0_wired: AtomicBool::new(false),
            boot0_level: AtomicBool::new(false),
            mem_mode: AtomicU32::new(0),
            flash: Mutex::with_rank(LockRank::LEAF, None),
            space: Mutex::with_rank(LockRank::LEAF, None),
            mem_mode_out: Mutex::with_rank(LockRank::WIRE, [None, None]),
            core_reset_out: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
        });
        let rom = Arc::new(Region::io(
            "sysboot",
            ROM_SIZE,
            Arc::new(Rom {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Sysboot {
            shared,
            rom,
            bus,
            flash_path,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        }
    }

    /// The bus-facing side, for a test or a board that attaches it by hand.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.shared) as Arc<dyn I2cSlave>
    }

    /// Give it the flash and the space by hand — what `bind` does from the
    /// `flash` link and `space`.
    pub fn attach(&self, flash: FlashPort, space: Arc<AddressSpace>) {
        *self.shared.flash.lock() = Some(flash);
        *self.shared.space.lock() = Some(Arc::downgrade(&space));
    }

    /// Whether the core is in the bootloader, so it answers the bus.
    #[must_use]
    pub fn active(&self) -> bool {
        self.shared.state.lock().active
    }

    /// What the last reset decided boots.
    #[must_use]
    pub fn boot_area(&self) -> BootArea {
        match self.shared.mem_mode.load(Ordering::Relaxed) {
            0b01 => BootArea::SystemMemory,
            0b11 => BootArea::Sram,
            _ => BootArea::MainFlash,
        }
    }

    /// The device's tick, for a test driving it without a scheduler.
    pub fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }
}

/// The construction-time numbers, gathered.
#[derive(Debug, Clone, Copy)]
struct Config {
    address: u8,
    pid: u16,
    rom_base: u64,
    ram_size: u64,
    program_us: u64,
    erase_us: u64,
    mass_erase_us: u64,
    boot0: bool,
}

impl Device for Sysboot {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds: the boot configuration is "latched after a reset"
        // (RM0490 §3.1), and the ROM starts from the top either way.
        let area = self.shared.boot_area();
        self.shared
            .mem_mode
            .store(area.mem_mode(), Ordering::Relaxed);
        {
            let mut state = self.shared.state.lock();
            *state = State::fresh(state.tick, area == BootArea::SystemMemory);
            self.shared.publish(&state);
        }
        self.shared.drive_mem_mode();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        w.write_u64(s.tick)?;
        w.write_bool(s.active)?;
        let (tag, n) = s.stage.encode();
        w.write_u8(tag)?;
        w.write_u16(n)?;
        w.write_u8(s.cmd)?;
        w.write_u32(s.addr)?;
        w.write_bytes(&s.rx)?;
        w.write_bytes(&s.tx)?;
        w.write_u32(s.tx_pos as u32)?;
        match s.answer {
            Some(a) => {
                w.write_bool(true)?;
                w.write_u8(a.byte)?;
                w.write_u64(a.at)?;
                w.write_bool(a.stretch)?;
            }
            None => {
                w.write_bool(false)?;
                w.write_u8(0)?;
                w.write_u64(0)?;
                w.write_bool(false)?;
            }
        }
        let (tag, at, sp, pc, sp_due, pc_due) = match s.go {
            Go::Idle => (0u8, 0, 0, 0, false, false),
            Go::Armed { sp, pc } => (1, 0, sp, pc, false, false),
            Go::Due { at, sp, pc } => (2, at, sp, pc, false, false),
            Go::Vectors { sp, pc } => (
                3,
                0,
                sp.unwrap_or(0),
                pc.unwrap_or(0),
                sp.is_some(),
                pc.is_some(),
            ),
        };
        w.write_u8(tag)?;
        w.write_u64(at)?;
        w.write_u32(sp)?;
        w.write_u32(pc)?;
        w.write_bool(sp_due)?;
        w.write_bool(pc_due)?;
        w.write_bool(s.addressed)?;
        w.write_bool(s.reading)?;
        w.write_bool(s.presented)?;
        w.write_u32(s.tx_ends.len() as u32)?;
        for &end in &s.tx_ends {
            w.write_u32(end as u32)?;
        }
        let (tag, left) = match s.window {
            None => (WINDOW_ANSWER, 0),
            Some(n) => (WINDOW_FRAME, n as u32),
        };
        w.write_u8(tag)?;
        w.write_u32(left)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bad = |what: &str| Error::State(format!("st.sysboot: {what}"));
        let tick = r.read_u64()?;
        let active = r.read_bool()?;
        let tag = r.read_u8()?;
        let n = r.read_u16()?;
        let stage = Stage::decode(tag, n).ok_or_else(|| bad("an unknown protocol stage"))?;
        let cmd = r.read_u8()?;
        let addr = r.read_u32()?;
        let rx = r.read_bytes()?.to_vec();
        let tx = r.read_bytes()?.to_vec();
        let tx_pos = r.read_u32()? as usize;
        if tx_pos > tx.len() || rx.len() > 260 {
            return Err(bad("a frame out of range"));
        }
        let has_answer = r.read_bool()?;
        let answer = Answer {
            byte: r.read_u8()?,
            at: r.read_u64()?,
            stretch: r.read_bool()?,
        };
        let go_tag = r.read_u8()?;
        let at = r.read_u64()?;
        let sp = r.read_u32()?;
        let pc = r.read_u32()?;
        let sp_due = r.read_bool()?;
        let pc_due = r.read_bool()?;
        let go = match go_tag {
            0 => Go::Idle,
            1 => Go::Armed { sp, pc },
            2 => Go::Due { at, sp, pc },
            3 => Go::Vectors {
                sp: sp_due.then_some(sp),
                pc: pc_due.then_some(pc),
            },
            _ => return Err(bad("an unknown Go state")),
        };
        let addressed = r.read_bool()?;
        let reading = r.read_bool()?;
        let presented = r.read_bool()?;
        let count = r.read_u32()?;
        let tx_ends = if count == LEGACY_FRAMES {
            // A v2 snapshot: what was queued is read as one frame, as a v2
            // device read it.
            if tx.is_empty() {
                Vec::new()
            } else {
                alloc::vec![tx.len()]
            }
        } else {
            if count as usize > tx.len() {
                return Err(bad("more frames than bytes"));
            }
            let mut ends = Vec::with_capacity(count as usize);
            for _ in 0..count {
                ends.push(r.read_u32()? as usize);
            }
            let ascending = ends.windows(2).all(|w| w[0] < w[1]);
            if !ascending
                || ends.first().is_some_and(|&e| e == 0)
                || ends.last().copied().unwrap_or(0) != tx.len()
            {
                return Err(bad("frame ends out of order"));
            }
            ends
        };
        let tag = r.read_u8()?;
        let left = r.read_u32()? as usize;
        let window = match tag {
            WINDOW_ANSWER => None,
            WINDOW_FRAME if tx_pos + left <= tx.len() => Some(left),
            WINDOW_LEGACY => (tx_pos < tx.len()).then(|| tx.len() - tx_pos),
            _ => return Err(bad("a read window out of range")),
        };
        let state = State {
            tick,
            active,
            stage,
            cmd,
            addr,
            rx,
            tx,
            tx_pos,
            tx_ends,
            window,
            answer: has_answer.then_some(answer),
            go,
            addressed,
            reading,
            presented,
        };
        let mut held = self.shared.state.lock();
        *held = state;
        self.shared.publish(&held);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "rom" => Some(Arc::clone(&self.rom)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == CORE_RESET_PIN {
            *self.shared.core_reset_out.lock() = Some(source);
            return Ok(());
        }
        if let Some(bit) = port_index(port, MEM_MODE_PIN, 2) {
            self.shared.mem_mode_out.lock()[bit as usize] = Some(source);
            self.shared.drive_mem_mode();
            return Ok(());
        }
        Err(Error::Config {
            at: port.to_string(),
            message: format!(
                "a system bootloader drives `{MEM_MODE_PIN}0`, `{MEM_MODE_PIN}1` and \
                 `{CORE_RESET_PIN}`, not `{port}`"
            ),
        })
    }

    fn announce(&self, port: &str) {
        if port_index(port, MEM_MODE_PIN, 2).is_some() {
            self.shared.drive_mem_mode();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port != BOOT0_PIN {
            return None;
        }
        self.shared.boot0_wired.store(true, Ordering::Relaxed);
        let pin = Arc::new(Boot0Pin {
            shared: Arc::clone(&self.shared),
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    /// Yes: a write or an erase takes time, and a Go hands over on a tick.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.shared.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.lazy.lock() = Some(handle);
    }

    /// Yes (#219). The one event is a Go's hand-over to the jumped-to code;
    /// short of it a catch-up moves the tick and nothing else. A Go is armed
    /// by the host's I²C read of the last answer byte, which says so
    /// (`LazyHandle::event_moved`), placed where the domain stands rather
    /// than where the device was last caught up. `BOOT0` is a level read at
    /// reset.
    fn quiet_between_events(&self) -> bool {
        true
    }
}

/// The machine layer's half: the flash it programs and the space it reads.
impl Instance for Sysboot {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let flash = ctx.export_as::<FlashPort>(&self.flash_path, ExportId::FLASH_PORT)?;
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the bootloader reads, writes and jumps into the chip's memory: add \
                 `space = mem`",
            ),
        })?;
        self.attach((*flash).clone(), Arc::clone(space));
        Ok(())
    }
}

/// The `st.sysboot` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 system-memory bootloader on I2C, as a behavioural model (AN4221, AN2606): \
              the boot decision, system memory, and Get/Read/Go/Write/Erase",
    properties: &[
        PropertySpec {
            name: "flash",
            kind: ValueKind::Link,
            required: true,
            summary: "the `st.flash` object it programs",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named I2C bus it answers on",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit I2C address (default 0x64, AN2606's for the C011)",
        },
        PropertySpec {
            name: "pid",
            kind: ValueKind::Uint,
            required: false,
            summary: "the product ID Get ID answers (default 0x443)",
        },
        PropertySpec {
            name: "rom-base",
            kind: ValueKind::Uint,
            required: false,
            summary: "where the board maps system memory (default 0x1FFF0000)",
        },
        PropertySpec {
            name: "ram-size",
            kind: ValueKind::Size,
            required: false,
            summary: "the SRAM at 0x20000000 Write Memory and Go may reach (default 6K)",
        },
        PropertySpec {
            name: "program-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks to program a double word (default 85: microseconds of a 1 MHz clock)",
        },
        PropertySpec {
            name: "erase-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks to erase a page (default 22000)",
        },
        PropertySpec {
            name: "mass-erase-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks for the mass erase (default 22100)",
        },
        PropertySpec {
            name: "boot0",
            kind: ValueKind::Bool,
            required: false,
            summary: "the BOOT0 strap, when no wire drives the `boot0` input (default low)",
        },
    ],
    construct: |props| Ok(Box::new(Sysboot::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sysboot::new(props)?)))
}

/// Register the snapshot migrations for `st.sysboot`.
///
/// * v1 → v2 appends `presented` as false: no read is waiting for its
///   acknowledge. A v1 device decided again at the acknowledge, which is
///   what a v2 device does for a read it has not presented.
/// * v2 → v3 appends the frame boundaries and the read window, marked as
///   unknown: what a v2 device had queued is one frame, and a read in
///   progress may take the rest of it, which is what a v2 device read.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_bool(false)
    })?;
    migrations.register(CLASS_NAME, 2, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u32(LEGACY_FRAMES)?;
        out.write_u8(WINDOW_LEGACY)?;
        out.write_u32(0)
    })
}

/// What the validator should know about `st.sysboot`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("flash", ValueKind::Link).required())
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0x08, 0x77))
        .prop(PropSchema::new("pid", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("rom-base", ValueKind::Uint))
        .prop(PropSchema::new("ram-size", ValueKind::Size))
        .prop(PropSchema::new("program-time", ValueKind::Uint))
        .prop(PropSchema::new("erase-time", ValueKind::Uint))
        .prop(PropSchema::new("mass-erase-time", ValueKind::Uint))
        .prop(PropSchema::new("boot0", ValueKind::Bool))
        .region("")
        .region("rom")
        .port_bank(MEM_MODE_PIN, PortDir::Out, 2)
        .port(CORE_RESET_PIN, PortDir::Out)
        .port(BOOT0_PIN, PortDir::In)
}

#[cfg(test)]
mod tests;
