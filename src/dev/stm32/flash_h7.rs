//! The STM32H7 embedded flash interface: two banks, 128 KiB sectors, and a
//! 256-bit flash word with its ECC.
//!
//! `st.flash-h7` is RM0433 §4's controller for the STM32H742/743/750/753. It
//! is a class of its own rather than a `variant` of `st.flash`
//! because the two do not share a shape: every other family has one `KEYR`,
//! one `CR` and one `SR`, and the H7 has a set **per bank** (`KEYR1`/`CR1`/
//! `SR1`/`CCR1` at `+0x04`…, `KEYR2`/`CR2`/`SR2`/`CCR2` at `+0x104`…), a
//! write buffer per bank that gathers a whole 32-byte flash word before it
//! programs anything, and an option block that is read through `_CUR`
//! registers and written through `_PRG` ones. A `variant` would have been a
//! second device sharing a name.
//!
//! The array is served as `st.flash` serves its own, and for the same reasons
//! (that module's header has the argument): one container region,
//! `flash.array`, whose read-and-execute half is a [`RamStore`] — so a fetch
//! never calls this device — and whose write half is the controller.
//!
//! # Programming
//!
//! RM0433 §4.3.9: "only write operations by 256 bits are executed in the
//! non-volatile memory". A store into the array with `CR.PG` set goes into
//! the bank's 32-byte write buffer, any width from a byte to a double word;
//! `SR.WBNE` says the buffer is partly filled. The store that fills it hands
//! the flash word to the bank's queue — `SR.QW` and `SR.BSY` stand for
//! `program-time` ticks — and then the cells are programmed: each bit can
//! only go from 1 to 0, and `SR.EOP` is set. `CR.FW` force-writes a partly
//! filled buffer with the bytes not written as `0xFF` ("the unwritten bits are
//! automatically set to 1"). One flash word may wait behind the one being
//! programmed, as the manual's queue allows; a buffer that fills while both
//! are taken is refused with `PGSERR`.
//!
//! The errors, §4.7: a store with `PG` clear, or with `PGSERR`/`INCERR` still
//! standing, is `PGSERR` and is dropped — no bus error. A store into a
//! different flash word while the buffer is partly filled is `INCERR`, and
//! the buffer is flushed. A byte written twice in one buffer is `STRBERR`, and
//! the new byte replaces the old. A program or erase that reaches a sector
//! `WPSN_CUR` write-protects (`WRPSn` = 0) is `WRPERR` and changes nothing.
//!
//! # ECC
//!
//! "It is not recommended to overwrite a flash word that is not virgin. The
//! result may lead to an inconsistent ECC code that will be systematically
//! reported" (§4.3.9). The model keeps one bit per flash word saying its ECC
//! no longer matches: set when a word that was not all ones is programmed
//! again, cleared when its sector is erased. With **`read-guard = true`** the
//! array's read half is the controller rather than the store, and a read of
//! such a word does what §4.7.7 says of a double error: `SR.DBECCERR`, the
//! word's index in `ECC_FA` (the first one only, "only the first address
//! that generated an ECC error is saved"), and a bus error. Without it the
//! read is served from the store, fast, with the cells as programmed and no
//! report — which is why a board that wants to catch firmware rewriting flash
//! words opts in, as `st.flash`'s `read-guard` does for `PCROP`. Single-error
//! correction never happens: there is no bit decay to correct.
//! `ECC_FA` clears with the flag that set it.
//!
//! # Erase
//!
//! `CR.SER` with `SNB[10:8]` and `START` erases one 128 KiB sector of the
//! bank; `CR.BER` with `START` the whole bank; `OPTCR.MER` (the option lock
//! open) both banks. Each holds `QW`/`BSY` for `erase-time` or
//! `mass-erase-time` ticks and then reads back as `0xFF`.
//!
//! # Locks and options
//!
//! `KEYRx` takes `0x45670123` then `0xCDEF89AB` to clear `CRx.LOCK`;
//! `OPTKEYR` takes `0x08192A3B` then `0x4C5D6E7F` to clear `OPTCR.OPTLOCK`.
//! A wrong key, or an unlock of a register already unlocked, leaves it
//! "locked until the next system reset" (§4.5.1, §4.9.2). Writing `LOCK` or
//! `OPTLOCK` locks again. `CRx` takes writes only while unlocked.
//!
//! The option bytes are `OPTSR`, `PRARx`, `SCARx`, `WPSNx` and `BOOT`: each a
//! `_CUR` register that reads what the part runs with and a `_PRG` register
//! that firmware writes; `OPTCR.OPTSTART` copies `_PRG` to `_CUR`, and the
//! `_CUR` values survive every reset — they are flash. Their factory values
//! are Table 21's: `OPTSR` `0x0006_AAF0` (`RDP` level 0, the watchdog in
//! software mode, both reset-on-low-power options off), `BOOT` `0x1FF0_0800`
//! (`BOOT_ADD0` = `0x0800_0000`), `PRARx` and `SCARx` empty (start above end;
//! `DMES` set), `WPSNx` `0xFF` (nothing write-protected). `RDP`, `PCROP`
//! (`PRAR`) and the secure areas (`SCAR`) are stored and **not enforced**, and
//! `SWAP_BANK` is stored and swaps nothing.
//!
//! # The dual-core parts: `cores = 2`
//!
//! The STM32H745/747/755/757 (RM0399 §4) have the same interface with a boot
//! address per core: `BOOT7_CUR`/`BOOT7_PRG` at `+0x40`/`+0x44` (the
//! H743's `BOOT_CUR`/`BOOT_PRG`, now the Cortex-M7's) and **`BOOT4_CUR`/
//! `BOOT4_PRG` at `+0x48`/`+0x4C`** for the Cortex-M4, and `OPTSR` gains
//! **`BCM4`** (22) and **`BCM7`** (23) — whether each core boots or is held
//! until the other sets its `RCC_GCR.BOOT_Cx` — with `IWDG2_SW` (5),
//! `NRST_STOP_D2` (24) and `NRST_STBY_D2` (25) for the second domain. With
//! `cores = 2` those are option bytes like the rest, and their factory
//! values are RM0399 Table 20's: `OPTSR` `0x03C6_AAF0` (both cores boot, the
//! D2 reset-on-low-power options off) and `BOOT4` `0x1000_0810` (`BOOT_CM4_ADD0`
//! = `0x0810_0000`, bank 2; `ADD1` the SRAM at `0x1000_0000`). `boot-cm4 =
//! false` fits a part whose `BCM4` was cleared — the M7 alone boots and the
//! M4 waits for `BOOT_C2`. The bits are stored: which core runs is the
//! board's to model, not this controller's.
//!
//! # What is not modelled
//!
//! The flash CRC unit (`CRCCRx`, `CRCSADDx`, `CRCEADDx`, `CRCDATA` are
//! storage and `CRC_BUSY`/`CRCEND` never set); the read and write latencies
//! (`ACR.LATENCY`/`WRHIGHFREQ` read back and cost no time); `PSIZE` (any
//! parallelism programs the same); the system memory and its bootloader
//! (not in this array); the bus stall a store sees while the queue is full —
//! it is `PGSERR` instead; and `OPERR`, `RDPERR`, `RDSERR`, which nothing
//! here can cause.
//!
//! # Sources
//!
//! ST **RM0433** Rev 9 §4 (the embedded flash memory: §4.3.9 programming,
//! §4.3.10 erase, §4.4.4 Table 21 the option bytes and their factory values,
//! §4.5.1 the locks, §4.7 the errors, §4.9 every register and reset value),
//! and ST's CMSIS header `stm32h743xx.h` (`FLASH_TypeDef`, `FLASH_*_Pos`;
//! Apache-2.0), which agree. ST **RM0399** Rev 5 §4.4 (Table 20) and §4.9
//! with CMSIS `stm32h747xx.h` (`FLASH_TypeDef`'s `BOOT7_*`/`BOOT4_*`,
//! `FLASH_OPTSR_BCM4_Pos`/`BCM7_Pos`) for the dual-core option bytes. No
//! emulator source of any licence was consulted
//! (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, FlashLayout, Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region,
    RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.flash-h7";

/// The snapshot chunk version. Version 2 added the M4's boot address.
const STATE_VERSION: u32 = 2;

/// The interrupt output: any bank's flag with its enable set.
pub const IRQ_PIN: &str = "irq";

/// A sector: "128 Kbytes" (RM0433 §4.3.4, Table 7).
pub const SECTOR: u64 = 128 * 1024;
/// A flash word: 256 bits.
pub const FLASH_WORD: usize = 32;
/// How many bytes of the interface decode: through `ECC_FA2R` at `+0x160`.
pub const REGISTER_BYTES: u64 = 0x164;

/// "Nothing is running."
const NO_DEADLINE: u64 = u64::MAX;
/// Default program time, in ticks of this device's clock domain.
const DEFAULT_PROGRAM_TIME: u64 = 8;
/// Default sector erase time.
const DEFAULT_ERASE_TIME: u64 = 64;
/// Default bank or mass erase time.
const DEFAULT_MASS_ERASE_TIME: u64 = 512;

// -- keys (RM0433 §4.9.2, §4.9.3) --------------------------------------------

const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;
const OPTKEY1: u32 = 0x0819_2A3B;
const OPTKEY2: u32 = 0x4C5D_6E7F;

// -- register offsets (`FLASH_TypeDef`) ---------------------------------------

/// `ACR`, at `+0x000` and again at `+0x100`.
const ACR: u64 = 0x00;
/// `KEYR1`; `KEYR2` is `+0x100` above it, as every banked register is.
const KEYR: u64 = 0x04;
/// `OPTKEYR`, shared.
const OPTKEYR: u64 = 0x08;
const CR: u64 = 0x0c;
const SR: u64 = 0x10;
const CCR: u64 = 0x14;
/// `OPTCR`, shared.
const OPTCR: u64 = 0x18;
const OPTSR_CUR: u64 = 0x1c;
const OPTSR_PRG: u64 = 0x20;
const OPTCCR: u64 = 0x24;
const PRAR_CUR: u64 = 0x28;
const PRAR_PRG: u64 = 0x2c;
const SCAR_CUR: u64 = 0x30;
const SCAR_PRG: u64 = 0x34;
const WPSN_CUR: u64 = 0x38;
const WPSN_PRG: u64 = 0x3c;
const BOOT_CUR: u64 = 0x40;
const BOOT_PRG: u64 = 0x44;
/// A dual-core part's `BOOT4_CUR`/`BOOT4_PRG`: the Cortex-M4's boot address.
const BOOT4_CUR: u64 = 0x48;
const BOOT4_PRG: u64 = 0x4c;
const CRCCR: u64 = 0x50;
const CRCSADD: u64 = 0x54;
const CRCEADD: u64 = 0x58;
const CRCDATA: u64 = 0x5c;
const ECC_FA: u64 = 0x60;
/// Where bank 2's copies start.
const BANK2: u64 = 0x100;

// -- bits ---------------------------------------------------------------------

const CR_LOCK: u32 = 1 << 0;
const CR_PG: u32 = 1 << 1;
const CR_SER: u32 = 1 << 2;
const CR_BER: u32 = 1 << 3;
const CR_FW: u32 = 1 << 6;
const CR_START: u32 = 1 << 7;
/// `PG`, `SER`, `BER`, `PSIZE`, `SNB`, `CRC_EN` and the interrupt enables:
/// what a write to an unlocked `CR` keeps. `FW` and `START` are strobes.
const CR_STORED: u32 = 0x1fef_873e;
/// `CR`'s reset value: locked, `PSIZE` = 64 bits (§4.9.4, "0x0000 0031").
const CR_RESET: u32 = 0x0000_0031;

const SR_BSY: u32 = 1 << 0;
const SR_WBNE: u32 = 1 << 1;
const SR_QW: u32 = 1 << 2;
const SR_EOP: u32 = 1 << 16;
const SR_WRPERR: u32 = 1 << 17;
const SR_PGSERR: u32 = 1 << 18;
const SR_STRBERR: u32 = 1 << 19;
const SR_INCERR: u32 = 1 << 21;
const SR_SNECCERR: u32 = 1 << 25;
const SR_DBECCERR: u32 = 1 << 26;
/// Every flag `CCR` clears, which is also every flag an enable in `CR` can
/// turn into an interrupt: bits 16–28 less 20.
const SR_FLAGS: u32 = 0x1fef_0000;

const OPTCR_OPTLOCK: u32 = 1 << 0;
const OPTCR_OPTSTART: u32 = 1 << 1;
const OPTCR_MER: u32 = 1 << 4;
const OPTCR_OPTCHANGEERRIE: u32 = 1 << 30;

/// `OPTSR`'s writable option bits: `BOR_LEV`, `IWDG1_SW`, `NRST_STOP_D1`,
/// `NRST_STBY_D1`, `RDP`, `FZ_IWDG_STOP`, `FZ_IWDG_SDBY`, `ST_RAM_SIZE`,
/// `SECURITY`, `IO_HSLV`, `SWAP_BANK_OPT`.
const OPTSR_WRITABLE: u32 = 0xa03e_ffdc;
/// What a dual-core part adds: `IWDG2_SW` (5), `BCM4` (22), `BCM7` (23),
/// `NRST_STOP_D2` (24), `NRST_STBY_D2` (25) (RM0399 §4.9.8).
const OPTSR_DUAL: u32 = 0x03c0_0020;
/// `OPTSR.BCM4`: the Cortex-M4 boots without waiting for `BOOT_C2`.
const OPTSR_BCM4: u32 = 1 << 22;

// -- factory option bytes (RM0433 §4.4.4, Table 21) ---------------------------

const OPTSR_FACTORY: u32 = 0x0006_aaf0;
const BOOT_FACTORY: u32 = 0x1ff0_0800;
/// A dual-core part's (RM0399 §4.4.4, Table 20): `BCM4`, `BCM7`,
/// `NRST_STOP_D2` and `NRST_STBY_D2` set beside the single-core part's.
const OPTSR_DUAL_FACTORY: u32 = 0x03c6_aaf0;
/// `BOOT_CM4_ADD1` = `0x1000`, `BOOT_CM4_ADD0` = `0x0810` (Table 20).
const BOOT4_FACTORY: u32 = 0x1000_0810;

/// Which option-byte block the part has, and the values it leaves the
/// factory with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Options {
    /// A dual-core part: `BOOT4` and the second core's `OPTSR` bits.
    dual: bool,
    optsr: u32,
}

impl Options {
    const SINGLE: Options = Options {
        dual: false,
        optsr: OPTSR_FACTORY,
    };

    /// A dual-core part, `BCM4` as given.
    fn dual(bcm4: bool) -> Options {
        Options {
            dual: true,
            optsr: if bcm4 {
                OPTSR_DUAL_FACTORY
            } else {
                OPTSR_DUAL_FACTORY & !OPTSR_BCM4
            },
        }
    }

    /// `OPTSR`'s option bits a guest can program.
    fn writable(self) -> u32 {
        if self.dual {
            OPTSR_WRITABLE | OPTSR_DUAL
        } else {
            OPTSR_WRITABLE
        }
    }
}
const PRAR_FACTORY: u32 = 0x0000_00ff;
const SCAR_FACTORY: u32 = 0x8000_00ff;
const WPSN_FACTORY: u32 = 0x0000_00ff;

/// One bank's half of the interface.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Bank {
    /// `CR`.
    cr: u32,
    /// `SR`'s flags; `BSY`, `QW` and `WBNE` are derived.
    sr: u32,
    /// How far through the key sequence `KEYR` is: 0 none, 1 `KEY1` seen.
    key: u8,
    /// A wrong key, or a second unlock: locked until the next reset.
    fused: bool,
    /// `PRAR_CUR`, `SCAR_CUR`, `WPSN_CUR` — option bytes, so non-volatile.
    prar_cur: u32,
    scar_cur: u32,
    wpsn_cur: u32,
    /// Their `_PRG` halves.
    prar_prg: u32,
    scar_prg: u32,
    wpsn_prg: u32,
    /// `CRCCR`, `CRCSADD`, `CRCEADD`, `CRCDATA`: storage.
    crc: [u32; 4],
    /// `ECC_FA.FAIL_ECC_ADDR`.
    ecc_fa: u32,
    /// The write buffer: the flash word it is gathering, its bytes, and which
    /// of them have been written.
    buf_word: u64,
    buf: [u8; FLASH_WORD],
    buf_mask: u32,
    /// What the bank is doing, and what waits behind it.
    busy: Op,
    queued: Op,
    /// When `busy` finishes.
    done_at: u64,
}

/// One queued operation, by array offset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    /// Nothing.
    Idle,
    /// Program the flash word at `at` with `data`.
    Program { at: u64, data: [u8; FLASH_WORD] },
    /// Erase `len` bytes from `at`.
    Erase { at: u64, len: u64 },
}

impl Bank {
    fn new() -> Bank {
        Bank {
            cr: CR_RESET,
            sr: 0,
            key: 0,
            fused: false,
            prar_cur: PRAR_FACTORY,
            scar_cur: SCAR_FACTORY,
            wpsn_cur: WPSN_FACTORY,
            prar_prg: PRAR_FACTORY,
            scar_prg: SCAR_FACTORY,
            wpsn_prg: WPSN_FACTORY,
            crc: [0; 4],
            ecc_fa: 0,
            buf_word: 0,
            buf: [0xff; FLASH_WORD],
            buf_mask: 0,
            busy: Op::Idle,
            queued: Op::Idle,
            done_at: NO_DEADLINE,
        }
    }

    /// The same bank after a system reset: everything volatile back to its
    /// reset value, the option bytes kept.
    fn reset(&self) -> Bank {
        Bank {
            prar_cur: self.prar_cur,
            scar_cur: self.scar_cur,
            wpsn_cur: self.wpsn_cur,
            prar_prg: self.prar_cur,
            scar_prg: self.scar_cur,
            wpsn_prg: self.wpsn_cur,
            ..Bank::new()
        }
    }

    /// `SR` as the guest reads it.
    fn sr(&self) -> u32 {
        let mut sr = self.sr;
        if self.busy != Op::Idle {
            sr |= SR_BSY | SR_QW;
        }
        if self.buf_mask != 0 {
            sr |= SR_WBNE;
        }
        sr
    }

    fn locked(&self) -> bool {
        self.cr & CR_LOCK != 0
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    acr: u32,
    optcr: u32,
    optkey: u8,
    optfused: bool,
    /// `OPTSR_CUR`, `BOOT_CUR`, `BOOT4_CUR` — non-volatile.
    optsr_cur: u32,
    boot_cur: u32,
    optsr_prg: u32,
    boot_prg: u32,
    /// A dual-core part's `BOOT4_CUR` and `BOOT4_PRG`; on a single-core one
    /// they hold the factory value and nothing reads them.
    boot4_cur: u32,
    boot4_prg: u32,
    banks: [Bank; 2],
    /// One bit per flash word: its ECC no longer matches its cells.
    poisoned: Vec<u64>,
    /// The tick this device has been advanced to.
    tick: u64,
}

impl State {
    fn new(words: usize, options: Options) -> State {
        State {
            // "0x0000 0037": seven wait states, `WRHIGHFREQ` = 3 (§4.9.1).
            acr: 0x37,
            optcr: OPTCR_OPTLOCK,
            optkey: 0,
            optfused: false,
            optsr_cur: options.optsr,
            boot_cur: BOOT_FACTORY,
            optsr_prg: options.optsr,
            boot_prg: BOOT_FACTORY,
            boot4_cur: BOOT4_FACTORY,
            boot4_prg: BOOT4_FACTORY,
            banks: [Bank::new(), Bank::new()],
            poisoned: vec![0; words.div_ceil(64)],
            tick: 0,
        }
    }

    fn is_poisoned(&self, word: usize) -> bool {
        self.poisoned[word / 64] & (1 << (word % 64)) != 0
    }

    fn set_poisoned(&mut self, word: usize, on: bool) {
        if on {
            self.poisoned[word / 64] |= 1 << (word % 64);
        } else {
            self.poisoned[word / 64] &= !(1 << (word % 64));
        }
    }
}

/// The device's shared half: the state, the array, and the lazy surface.
struct Shared {
    state: Mutex<State>,
    array: Arc<RamStore>,
    size: u64,
    /// The option-byte block: single- or dual-core, and its factory values.
    options: Options,
    program_time: u64,
    erase_time: u64,
    mass_erase_time: u64,
    irq: Mutex<Option<WireSource>>,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("size", &self.size)
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn bank_size(&self) -> u64 {
        self.size / 2
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = state.banks[0].done_at.min(state.banks[1].done_at);
        let next = if next <= state.tick { u64::MAX } else { next };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Whether the interrupt line should be high: a flag and its enable in
    /// either bank, or `OPTCHANGEERR` with its enable.
    fn irq_level(state: &State) -> bool {
        state.banks.iter().any(|b| b.sr & b.cr & SR_FLAGS != 0)
            || (state.optsr_cur & (1 << 30) != 0 && state.optcr & OPTCR_OPTCHANGEERRIE != 0)
    }

    /// Drive `irq`. No lock held.
    fn refresh_irq(&self) {
        let level = Shared::irq_level(&self.state.lock());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(level));
        }
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            state.tick = tick;
            for n in 0..2 {
                while state.banks[n].done_at <= tick {
                    let at = state.banks[n].done_at;
                    self.complete(&mut state, n, at);
                }
            }
            self.republish(&state);
        }
        self.refresh_irq();
    }

    /// Bank `n`'s running operation finishes at `at`; the queued one starts.
    fn complete(&self, state: &mut State, n: usize, at: u64) {
        let op = core::mem::replace(&mut state.banks[n].busy, Op::Idle);
        state.banks[n].done_at = NO_DEADLINE;
        match op {
            Op::Idle => {}
            Op::Program { at: offset, data } => {
                let word = (offset / FLASH_WORD as u64) as usize;
                let mut cells = [0u8; FLASH_WORD];
                let _ = self.array.read_at(offset, &mut cells);
                // A word that is not virgin gets an ECC that no longer
                // matches (§4.3.9): the cells can only lose ones.
                let virgin = cells.iter().all(|b| *b == 0xff);
                let changes = cells.iter().zip(&data).any(|(c, d)| c & d != *c);
                for (c, d) in cells.iter_mut().zip(&data) {
                    *c &= d;
                }
                let _ = self.array.write_at(offset, &cells);
                if !virgin && changes {
                    state.set_poisoned(word, true);
                }
                state.banks[n].sr |= SR_EOP;
            }
            Op::Erase { at: offset, len } => {
                let _ = self.array.fill(offset, len, 0xff);
                let first = (offset / FLASH_WORD as u64) as usize;
                for word in first..first + (len / FLASH_WORD as u64) as usize {
                    state.set_poisoned(word, false);
                }
                state.banks[n].sr |= SR_EOP;
            }
        }
        let next = core::mem::replace(&mut state.banks[n].queued, Op::Idle);
        if next != Op::Idle {
            self.begin(state, n, next, at);
        }
    }

    /// Start `op` on bank `n` at `now`, checking write protection as the part
    /// does: at the queue's output, not when the request arrives.
    fn begin(&self, state: &mut State, n: usize, op: Op, now: u64) {
        let (offset, len, time) = match op {
            Op::Idle => return,
            Op::Program { at, .. } => (at, FLASH_WORD as u64, self.program_time),
            Op::Erase { at, len } => (
                at,
                len,
                if len > SECTOR {
                    self.mass_erase_time
                } else {
                    self.erase_time
                },
            ),
        };
        let bank = &mut state.banks[n];
        let base = n as u64 * self.size / 2;
        let first = (offset - base) / SECTOR;
        let last = (offset - base + len - 1) / SECTOR;
        if (first..=last).any(|s| bank.wpsn_cur & (1 << s) == 0) {
            // "The operation is rejected and nothing is changed."
            bank.sr |= SR_WRPERR;
            return;
        }
        bank.busy = op;
        bank.done_at = now.saturating_add(time);
    }

    /// Hand `op` to bank `n`'s queue. `false` if both places are taken.
    fn submit(&self, state: &mut State, n: usize, op: Op) -> bool {
        let now = state.tick;
        if state.banks[n].busy == Op::Idle {
            self.begin(state, n, op, now);
            true
        } else if state.banks[n].queued == Op::Idle {
            state.banks[n].queued = op;
            true
        } else {
            false
        }
    }

    /// Commit bank `n`'s write buffer as a flash word, the unwritten bytes as
    /// ones.
    fn flush_buffer(&self, state: &mut State, n: usize) {
        let bank = &mut state.banks[n];
        if bank.buf_mask == 0 {
            return;
        }
        let op = Op::Program {
            at: bank.buf_word,
            data: bank.buf,
        };
        bank.buf = [0xff; FLASH_WORD];
        bank.buf_mask = 0;
        if !self.submit(state, n, op) {
            state.banks[n].sr |= SR_PGSERR;
        }
    }

    /// A guest store into the array.
    fn program(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let end = offset
            .checked_add(src.len() as u64)
            .filter(|e| *e <= self.size)
            .ok_or(BusError::BadAccess)?;
        if attrs.debug {
            // The loader's door: a debugger programs through SWD, not the AXI
            // write channel, and moves no status bit.
            return self.array.write_at(offset, src);
        }
        let n = usize::from(offset >= self.bank_size());
        let word = offset & !(FLASH_WORD as u64 - 1);
        if (end - 1) & !(FLASH_WORD as u64 - 1) != word {
            // A store across two flash words: a wrap burst over the boundary.
            self.state.lock().banks[n].sr |= SR_INCERR;
            self.refresh_irq();
            return Ok(());
        }
        {
            let mut state = self.state.lock();
            let bank = &mut state.banks[n];
            if bank.cr & CR_PG == 0 || bank.locked() || bank.sr & (SR_PGSERR | SR_INCERR) != 0 {
                // "Any write access requested while the PG1/2 bit is cleared
                // to 0 is rejected. In this case, no error is generated on
                // the bus, but the PGSERR1/2 flag is raised."
                bank.sr |= SR_PGSERR;
            } else if bank.buf_mask != 0 && bank.buf_word != word {
                // §4.7.5: a new write to a different flash word before the
                // buffer is full.
                bank.sr |= SR_INCERR;
                bank.buf = [0xff; FLASH_WORD];
                bank.buf_mask = 0;
            } else {
                bank.buf_word = word;
                let at = (offset - word) as usize;
                for (k, byte) in src.iter().enumerate() {
                    let bit = 1u32 << (at + k);
                    if bank.buf_mask & bit != 0 {
                        // §4.7.4: written twice; the new byte wins.
                        bank.sr |= SR_STRBERR;
                    }
                    bank.buf[at + k] = *byte;
                    bank.buf_mask |= bit;
                }
                if bank.buf_mask == u32::MAX {
                    self.flush_buffer(&mut state, n);
                }
            }
            self.republish(&state);
        }
        self.refresh_irq();
        Ok(())
    }

    /// A read of the array through the controller (`read-guard`): the cells,
    /// unless the flash word's ECC no longer matches them.
    fn read_array(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if offset + dst.len() as u64 > self.size {
            return Err(BusError::BadAccess);
        }
        if !attrs.debug {
            let first = (offset / FLASH_WORD as u64) as usize;
            let last = ((offset + dst.len().max(1) as u64 - 1) / FLASH_WORD as u64) as usize;
            let mut state = self.state.lock();
            if let Some(word) = (first..=last).find(|w| state.is_poisoned(*w)) {
                let n = usize::from(word as u64 * FLASH_WORD as u64 >= self.bank_size());
                let bank = &mut state.banks[n];
                if bank.sr & (SR_SNECCERR | SR_DBECCERR) == 0 {
                    let within = word as u64 - n as u64 * self.bank_size() / FLASH_WORD as u64;
                    bank.ecc_fa = within as u32 & 0x7fff;
                }
                bank.sr |= SR_DBECCERR;
                drop(state);
                self.refresh_irq();
                // "When DBECCERR1/2 flag is raised, a bus error is generated."
                return Err(BusError::BadAccess);
            }
        }
        self.array.read_at(offset, dst)
    }

    /// Which bank a register offset belongs to, and its bank-1 offset; `None`
    /// for one that does not decode.
    fn decode(offset: u64) -> Option<(usize, u64)> {
        let (n, reg) = if offset >= BANK2 {
            (1, offset - BANK2)
        } else {
            (0, offset)
        };
        (reg <= ECC_FA).then_some((n, reg))
    }

    fn read_register(&self, offset: u64) -> u32 {
        let Some((n, reg)) = Shared::decode(offset) else {
            return 0;
        };
        let state = self.state.lock();
        let bank = &state.banks[n];
        match reg {
            ACR => state.acr,
            // Write-only.
            KEYR | OPTKEYR | CCR | OPTCCR => 0,
            CR => bank.cr,
            SR => bank.sr(),
            OPTCR => {
                state.optcr
                    | if state.optsr_cur & (1 << 31) != 0 {
                        1 << 31
                    } else {
                        0
                    }
            }
            OPTSR_CUR => state.optsr_cur,
            OPTSR_PRG => state.optsr_prg,
            PRAR_CUR => bank.prar_cur,
            PRAR_PRG => bank.prar_prg,
            SCAR_CUR => bank.scar_cur,
            SCAR_PRG => bank.scar_prg,
            WPSN_CUR => bank.wpsn_cur,
            WPSN_PRG => bank.wpsn_prg,
            BOOT_CUR => state.boot_cur,
            BOOT_PRG => state.boot_prg,
            BOOT4_CUR if self.options.dual => state.boot4_cur,
            BOOT4_PRG if self.options.dual => state.boot4_prg,
            CRCCR => bank.crc[0],
            CRCSADD => bank.crc[1],
            CRCEADD => bank.crc[2],
            CRCDATA => bank.crc[3],
            ECC_FA => bank.ecc_fa,
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32) {
        let Some((n, reg)) = Shared::decode(offset) else {
            return;
        };
        {
            let mut state = self.state.lock();
            match reg {
                // `LATENCY[3:0]` and `WRHIGHFREQ[5:4]`.
                ACR => state.acr = value & 0x3f,
                KEYR => {
                    let bank = &mut state.banks[n];
                    match (bank.key, value) {
                        _ if bank.fused || !bank.locked() => bank.fused = true,
                        (0, KEY1) => bank.key = 1,
                        (1, KEY2) => {
                            bank.key = 0;
                            bank.cr &= !CR_LOCK;
                        }
                        _ => bank.fused = true,
                    }
                }
                OPTKEYR => match (state.optkey, value) {
                    _ if state.optfused || state.optcr & OPTCR_OPTLOCK == 0 => {
                        state.optfused = true;
                    }
                    (0, OPTKEY1) => state.optkey = 1,
                    (1, OPTKEY2) => {
                        state.optkey = 0;
                        state.optcr &= !OPTCR_OPTLOCK;
                    }
                    _ => state.optfused = true,
                },
                CR => self.write_cr(&mut state, n, value),
                CCR => {
                    let bank = &mut state.banks[n];
                    bank.sr &= !(value & SR_FLAGS);
                    if value & (SR_SNECCERR | SR_DBECCERR) != 0 {
                        // "FAIL_ECC_ADDR1 is reset when the flag error … is
                        // reset."
                        bank.ecc_fa = 0;
                    }
                }
                OPTCR => self.write_optcr(&mut state, value),
                OPTSR_PRG => state.optsr_prg = value & self.options.writable(),
                // `CLR_OPTCHANGEERR`.
                OPTCCR => state.optsr_cur &= !(value & (1 << 30)),
                PRAR_PRG => state.banks[n].prar_prg = value & 0x8fff_0fff,
                SCAR_PRG => state.banks[n].scar_prg = value & 0x8fff_0fff,
                WPSN_PRG => state.banks[n].wpsn_prg = value & 0xff,
                BOOT_PRG => state.boot_prg = value,
                BOOT4_PRG if self.options.dual => state.boot4_prg = value,
                CRCCR => state.banks[n].crc[0] = value,
                CRCSADD => state.banks[n].crc[1] = value,
                CRCEADD => state.banks[n].crc[2] = value,
                CRCDATA => state.banks[n].crc[3] = value,
                // The `_CUR` registers, `SR` and `ECC_FA` are read-only.
                _ => {}
            }
            self.republish(&state);
        }
        self.refresh_irq();
    }

    fn write_cr(&self, state: &mut State, n: usize, value: u32) {
        let bank = &mut state.banks[n];
        if bank.locked() {
            // "can be programmed only when LOCK1 is cleared to 0".
            return;
        }
        let was = bank.cr;
        bank.cr = value & (CR_STORED | CR_LOCK);
        if was & CR_PG != 0 && value & CR_PG == 0 {
            // Disabling writes empties the buffer (§4.3.9, WBNE).
            bank.buf = [0xff; FLASH_WORD];
            bank.buf_mask = 0;
        }
        if value & CR_FW != 0 {
            self.flush_buffer(state, n);
        }
        if value & CR_START != 0 {
            let base = n as u64 * self.bank_size();
            let op = if value & CR_BER != 0 {
                Some(Op::Erase {
                    at: base,
                    len: self.bank_size(),
                })
            } else if value & CR_SER != 0 {
                let snb = u64::from((value >> 8) & 0x7);
                (snb * SECTOR < self.bank_size()).then_some(Op::Erase {
                    at: base + snb * SECTOR,
                    len: SECTOR,
                })
            } else {
                None
            };
            if let Some(op) = op
                && !self.submit(state, n, op)
            {
                state.banks[n].sr |= SR_PGSERR;
            }
        }
    }

    fn write_optcr(&self, state: &mut State, value: u32) {
        if value & OPTCR_OPTLOCK != 0 {
            state.optcr |= OPTCR_OPTLOCK;
            return;
        }
        if state.optcr & OPTCR_OPTLOCK != 0 {
            return;
        }
        state.optcr = value & OPTCR_OPTCHANGEERRIE;
        if value & OPTCR_OPTSTART != 0 {
            // Program the option bytes: `_PRG` becomes `_CUR`.
            let writable = self.options.writable();
            state.optsr_cur = (state.optsr_cur & !writable) | state.optsr_prg;
            state.boot_cur = state.boot_prg;
            state.boot4_cur = state.boot4_prg;
            for bank in &mut state.banks {
                bank.prar_cur = bank.prar_prg;
                bank.scar_cur = bank.scar_prg;
                bank.wpsn_cur = bank.wpsn_prg;
            }
        }
        if value & OPTCR_MER != 0 {
            for n in 0..2 {
                let op = Op::Erase {
                    at: n as u64 * self.bank_size(),
                    len: self.bank_size(),
                };
                if !self.submit(state, n, op) {
                    state.banks[n].sr |= SR_PGSERR;
                }
            }
        }
    }

    fn layout(&self) -> FlashLayout {
        FlashLayout::uniform(self.size, SECTOR)
    }
}

/// The register window.
struct Registers {
    shared: Arc<Shared>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers").finish_non_exhaustive()
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        self.shared.sync(attrs);
        let bytes = self.shared.read_register(offset & !3).to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        self.shared.settle();
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `KEYR` would unlock and one to `CR` erase.
            return Err(BusError::BadAccess);
        }
        self.shared.sync(attrs);
        self.shared
            .write_register(offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
        self.shared.settle();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The array's write half.
struct Program {
    shared: Arc<Shared>,
}

impl fmt::Debug for Program {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Program").finish_non_exhaustive()
    }
}

impl MemOps for Program {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        self.shared.array.read_at(offset, dst)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.shared.sync(attrs);
        let res = self.shared.program(offset, src, attrs);
        self.shared.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        // A byte to a double word, each a store into the write buffer.
        AccessConstraints::IO
    }

    fn flash_layout(&self) -> Option<FlashLayout> {
        Some(self.shared.layout())
    }
}

/// The array's read half under `read-guard`.
struct Guarded {
    shared: Arc<Shared>,
}

impl fmt::Debug for Guarded {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Guarded").finish_non_exhaustive()
    }
}

impl MemOps for Guarded {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.shared.read_array(offset, dst, attrs)
    }

    fn steady_read(&self, _offset: u64, _len: u64) -> bool {
        // The cells change only by a program or an erase, which a store
        // starts; a poisoned word's read raises a flag, which is a side
        // effect, but one a polling loop repeats identically.
        true
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.shared.program(offset, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
    }
}

/// An STM32H7 embedded flash interface and its array.
#[derive(Debug)]
pub struct FlashH7 {
    shared: Arc<Shared>,
    regs: RegionRef,
    array: RegionRef,
}

fn config(message: String) -> Error {
    Error::Config {
        at: String::from(CLASS_NAME),
        message,
    }
}

impl FlashH7 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or ill-typed property,
    /// [`Error::Config`] for a size that is not two banks of whole sectors or
    /// an image that does not fit.
    pub fn new(props: &Props) -> Result<FlashH7> {
        let mut r = props.reader();
        let size = r.require_size("size")?;
        let image = r
            .optional_media("image")?
            .map(crate::core::props::Media::to_bytes);
        let read_guard = r.or("read-guard", false)?;
        let program_time = r.or("program-time", DEFAULT_PROGRAM_TIME)?;
        let erase_time = r.or("erase-time", DEFAULT_ERASE_TIME)?;
        let mass_erase_time = r.or("mass-erase-time", DEFAULT_MASS_ERASE_TIME)?;
        let cores = r.or("cores", 1u64)?;
        let boot_cm4 = r.optional::<bool>("boot-cm4")?;
        r.finish()?;
        let options = match (cores, boot_cm4) {
            (1, None) => Options::SINGLE,
            (1, Some(_)) => {
                return Err(Error::Property(String::from(
                    "st.flash-h7: `boot-cm4` is a dual-core part's option byte; it needs \
                     `cores = 2`",
                )));
            }
            (2, bcm4) => Options::dual(bcm4.unwrap_or(true)),
            (n, _) => {
                return Err(Error::Property(format!(
                    "st.flash-h7: `cores` is 1 or 2, not {n}"
                )));
            }
        };
        let device = FlashH7::build(
            size,
            read_guard,
            [program_time, erase_time, mass_erase_time],
            options,
        )?;
        if let Some(image) = image {
            device.load_image(0, &image)?;
        }
        Ok(device)
    }

    /// Build one directly — the route a test takes. `times` is the program,
    /// sector-erase and bank-erase time in ticks.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] for a size that is not two banks of whole sectors,
    /// at most eight each.
    pub fn with_config(size: u64, read_guard: bool, times: [u64; 3]) -> Result<FlashH7> {
        FlashH7::build(size, read_guard, times, Options::SINGLE)
    }

    /// A dual-core part's interface (`cores = 2`), built directly: the
    /// M4's boot address in `BOOT4`, and `OPTSR.BCM4` as `boot_cm4` says.
    ///
    /// # Errors
    ///
    /// As [`FlashH7::with_config`].
    pub fn dual_core(
        size: u64,
        read_guard: bool,
        times: [u64; 3],
        boot_cm4: bool,
    ) -> Result<FlashH7> {
        FlashH7::build(size, read_guard, times, Options::dual(boot_cm4))
    }

    fn build(size: u64, read_guard: bool, times: [u64; 3], options: Options) -> Result<FlashH7> {
        if size == 0 || !size.is_multiple_of(2 * SECTOR) || size / 2 / SECTOR > 8 {
            return Err(config(format!(
                "an H7 array is two banks of up to eight 128 KiB sectors (RM0433 §4.3.4), and \
                 {size} byte(s) is not"
            )));
        }
        let store = Arc::new(RamStore::new(size));
        store
            .fill(0, size, 0xff)
            .map_err(|_| config(String::from("the array could not be erased")))?;
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State::new((size / FLASH_WORD as u64) as usize, options),
            ),
            array: Arc::clone(&store),
            size,
            options,
            program_time: times[0],
            erase_time: times[1],
            mass_erase_time: times[2],
            irq: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            lazy: LazyLink::new(),
        });
        let regs: RegionRef = Arc::new(Region::io(
            "flash.regs",
            REGISTER_BYTES,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let read_side: RegionRef = if read_guard {
            Arc::new(Region::io(
                "flash.guarded",
                size,
                Arc::new(Guarded {
                    shared: Arc::clone(&shared),
                }) as Arc<dyn MemOps>,
            ))
        } else {
            Arc::new(Region::ram("flash.array", store))
        };
        let write_side: RegionRef = Arc::new(Region::io(
            "flash.program",
            size,
            Arc::new(Program {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let array: RegionRef = Arc::new(Region::container(
            "flash",
            size,
            vec![
                Mapping::new(read_side, 0).with_perms(Perms::RX),
                Mapping::new(write_side, 0).with_perms(Perms::WRITE),
            ],
        ));
        Ok(FlashH7 {
            shared,
            regs,
            array,
        })
    }

    /// How many bytes of array there are.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.shared.size
    }

    /// `ACR.LATENCY`.
    #[must_use]
    pub fn latency(&self) -> u32 {
        self.shared.state.lock().acr & 0xf
    }

    /// The array, for a test or a loader. No side effect.
    #[must_use]
    pub fn contents(&self) -> Vec<u8> {
        let mut out = vec![0u8; self.shared.size as usize];
        let _ = self.shared.array.read_at(0, &mut out);
        out
    }

    /// Put `bytes` into the array at `offset`, ignoring flash semantics: the
    /// loader's door.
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

    /// Read one register as the guest would, for a test.
    #[must_use]
    pub fn peek(&self, offset: u64) -> u32 {
        self.shared.read_register(offset & !3)
    }

    /// Write one register as the guest would, for a test.
    pub fn poke(&self, offset: u64, value: u32) {
        self.shared.write_register(offset & !3, value);
    }

    /// Store into the array as the guest would, for a test.
    ///
    /// # Errors
    ///
    /// [`BusError::BadAccess`] for an access off the end of the array.
    pub fn store(&self, offset: u64, src: &[u8]) -> MemResult {
        self.shared.program(offset, src, MemAttrs::DEFAULT)
    }

    /// Read the array as the guest would through a `read-guard` read half,
    /// for a test.
    ///
    /// # Errors
    ///
    /// [`BusError::BadAccess`] where the part raises a bus error.
    pub fn load(&self, offset: u64, dst: &mut [u8]) -> MemResult {
        self.shared.read_array(offset, dst, MemAttrs::DEFAULT)
    }
}

impl Device for FlashH7 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Every kind: the array and the option bytes survive (they are
        // flash), everything else is back to its reset value — a program or
        // erase in flight is lost, as a reset aborts it on the part.
        {
            let mut state = self.shared.state.lock();
            let mut fresh = State::new(0, self.shared.options);
            fresh.tick = state.tick;
            fresh.optsr_cur = state.optsr_cur;
            fresh.optsr_prg = state.optsr_cur;
            fresh.boot_cur = state.boot_cur;
            fresh.boot_prg = state.boot_cur;
            fresh.boot4_cur = state.boot4_cur;
            fresh.boot4_prg = state.boot4_cur;
            fresh.banks = [state.banks[0].reset(), state.banks[1].reset()];
            fresh.poisoned = core::mem::take(&mut state.poisoned);
            *state = fresh;
            self.shared.republish(&state);
        }
        self.shared.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let mut array = vec![0u8; self.shared.size as usize];
        let _ = self.shared.array.read_at(0, &mut array);
        w.write_bytes(&array)?;
        let state = self.shared.state.lock().clone();
        for v in [
            state.acr,
            state.optcr,
            state.optsr_cur,
            state.optsr_prg,
            state.boot_cur,
            state.boot_prg,
            state.boot4_cur,
            state.boot4_prg,
        ] {
            w.write_u32(v)?;
        }
        w.write_u8(state.optkey)?;
        w.write_bool(state.optfused)?;
        for bank in &state.banks {
            for v in [
                bank.cr,
                bank.sr,
                bank.prar_cur,
                bank.scar_cur,
                bank.wpsn_cur,
                bank.prar_prg,
                bank.scar_prg,
                bank.wpsn_prg,
                bank.crc[0],
                bank.crc[1],
                bank.crc[2],
                bank.crc[3],
                bank.ecc_fa,
                bank.buf_mask,
            ] {
                w.write_u32(v)?;
            }
            w.write_u8(bank.key)?;
            w.write_bool(bank.fused)?;
            w.write_u64(bank.buf_word)?;
            w.write_all(&bank.buf)?;
            for op in [bank.busy, bank.queued] {
                save_op(w, op)?;
            }
            w.write_u64(bank.done_at)?;
        }
        for word in &state.poisoned {
            w.write_u64(*word)?;
        }
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let array = r.read_bytes()?;
        if array.len() as u64 != self.shared.size {
            return Err(Error::State(format!(
                "st.flash-h7: a {}-byte array in a snapshot of a {}-byte part",
                array.len(),
                self.shared.size
            )));
        }
        let mut state = State::new(
            (self.shared.size / FLASH_WORD as u64) as usize,
            self.shared.options,
        );
        state.acr = r.read_u32()? & 0x3f;
        state.optcr = r.read_u32()?;
        state.optsr_cur = r.read_u32()?;
        state.optsr_prg = r.read_u32()?;
        state.boot_cur = r.read_u32()?;
        state.boot_prg = r.read_u32()?;
        state.boot4_cur = r.read_u32()?;
        state.boot4_prg = r.read_u32()?;
        state.optkey = r.read_u8()? & 1;
        state.optfused = r.read_bool()?;
        for bank in &mut state.banks {
            let mut v = [0u32; 14];
            for x in &mut v {
                *x = r.read_u32()?;
            }
            bank.cr = v[0];
            bank.sr = v[1] & SR_FLAGS;
            bank.prar_cur = v[2];
            bank.scar_cur = v[3];
            bank.wpsn_cur = v[4];
            bank.prar_prg = v[5];
            bank.scar_prg = v[6];
            bank.wpsn_prg = v[7];
            bank.crc = [v[8], v[9], v[10], v[11]];
            bank.ecc_fa = v[12];
            bank.buf_mask = v[13];
            bank.key = r.read_u8()? & 1;
            bank.fused = r.read_bool()?;
            bank.buf_word = r.read_u64()?;
            bank.buf.copy_from_slice(r.take(FLASH_WORD)?);
            bank.busy = load_op(r, self.shared.size)?;
            bank.queued = load_op(r, self.shared.size)?;
            bank.done_at = r.read_u64()?;
        }
        for word in &mut state.poisoned {
            *word = r.read_u64()?;
        }
        state.tick = r.read_u64()?;
        self.shared
            .array
            .write_at(0, array)
            .map_err(|_| Error::State("st.flash-h7: the array would not load".to_string()))?;
        {
            let mut held = self.shared.state.lock();
            *held = state;
            self.shared.republish(&held);
        }
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "array" => Some(Arc::clone(&self.array)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("an H7 flash interface drives `{IRQ_PIN}`, not `{port}`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.shared.refresh_irq();
        }
    }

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
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

fn save_op(w: &mut ChunkWriter<'_>, op: Op) -> Result<()> {
    match op {
        Op::Idle => w.write_u8(0),
        Op::Program { at, data } => {
            w.write_u8(1)?;
            w.write_u64(at)?;
            w.write_all(&data)
        }
        Op::Erase { at, len } => {
            w.write_u8(2)?;
            w.write_u64(at)?;
            w.write_u64(len)
        }
    }
}

fn load_op(r: &mut ChunkReader<'_>, size: u64) -> Result<Op> {
    let op = match r.read_u8()? {
        0 => return Ok(Op::Idle),
        1 => {
            let at = r.read_u64()?;
            let mut data = [0u8; FLASH_WORD];
            data.copy_from_slice(r.take(FLASH_WORD)?);
            (at, FLASH_WORD as u64, Op::Program { at, data })
        }
        2 => {
            let at = r.read_u64()?;
            let len = r.read_u64()?;
            (at, len, Op::Erase { at, len })
        }
        other => {
            return Err(Error::State(format!(
                "st.flash-h7: operation kind {other} is not one"
            )));
        }
    };
    let (at, len, op) = op;
    if at.checked_add(len).is_none_or(|end| end > size) {
        return Err(Error::State(format!(
            "st.flash-h7: an operation at {at:#x}+{len:#x} is off the array"
        )));
    }
    Ok(op)
}

impl Instance for FlashH7 {}

/// The `st.flash-h7` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32H7 embedded flash: two banks of 128 KiB sectors, the 256-bit write buffer, \
              the per-bank locks and the option bytes",
    properties: &[
        PropertySpec {
            name: "size",
            kind: ValueKind::Uint,
            required: true,
            summary: "how many bytes of array: two banks of up to eight 128 KiB sectors",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "a media slot whose bytes the array starts out holding",
        },
        PropertySpec {
            name: "read-guard",
            kind: ValueKind::Bool,
            required: false,
            summary: "judge every array read in the controller, so a flash word programmed twice \
                      reads as a double ECC error and a bus error (default false: reads are served \
                      from the store)",
        },
        PropertySpec {
            name: "program-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks of this device's clock domain a flash word takes (default 8)",
        },
        PropertySpec {
            name: "erase-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks a sector erase takes (default 64)",
        },
        PropertySpec {
            name: "mass-erase-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks a bank or mass erase takes (default 512)",
        },
        PropertySpec {
            name: "cores",
            kind: ValueKind::Uint,
            required: false,
            summary: "2 for a dual-core part (RM0399): BOOT4 and OPTSR's BCM4/BCM7 and D2 \
                      options (default 1)",
        },
        PropertySpec {
            name: "boot-cm4",
            kind: ValueKind::Bool,
            required: false,
            summary: "a dual-core part's OPTSR.BCM4: false holds the M4 until the M7 sets \
                      RCC_GCR.BOOT_C2 (default true, the factory value)",
        },
    ],
    construct: |props| Ok(Box::new(FlashH7::new(props)?)),
};

/// The upgrade steps for `st.flash-h7` snapshots.
///
/// v1 -> v2: `BOOT4_CUR` and `BOOT4_PRG` follow `BOOT_PRG`. A v1 chunk came
/// from a single-core part, where nothing reads them, so they take the
/// factory value a fresh part holds.
///
/// # Errors
///
/// If a step for this class is already registered.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let array = r.read_bytes()?;
        out.write_bytes(array)?;
        // ACR, OPTCR, OPTSR_CUR/PRG, BOOT_CUR/PRG.
        out.extend_from_slice(r.take(6 * 4)?);
        out.write_u32(BOOT4_FACTORY)?;
        out.write_u32(BOOT4_FACTORY)?;
        out.extend_from_slice(r.take(r.remaining())?);
        Ok(())
    })
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(FlashH7::new(props)?)))
}

/// What the validator should know about `st.flash-h7`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("size", ValueKind::Uint).required())
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("read-guard", ValueKind::Bool))
        .prop(PropSchema::new("program-time", ValueKind::Uint))
        .prop(PropSchema::new("erase-time", ValueKind::Uint))
        .prop(PropSchema::new("mass-erase-time", ValueKind::Uint))
        .prop(PropSchema::new("cores", ValueKind::Uint))
        .prop(PropSchema::new("boot-cm4", ValueKind::Bool))
        .region("")
        .region("regs")
        .region("array")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    fn flash() -> FlashH7 {
        FlashH7::with_config(2 * 1024 * 1024, true, [8, 64, 512]).unwrap()
    }

    fn tick(f: &FlashH7, n: u64) {
        let now = Device::current_tick(f);
        Device::advance_to(f, now + n);
    }

    fn unlock(f: &FlashH7, bank: u64) {
        f.poke(KEYR + bank * BANK2, KEY1);
        f.poke(KEYR + bank * BANK2, KEY2);
    }

    fn program_word(f: &FlashH7, at: u64, fill: u32) {
        for k in 0..8 {
            f.store(at + k * 4, &fill.to_le_bytes()).unwrap();
        }
    }

    #[test]
    fn the_reset_values_are_rm0433s() {
        let f = flash();
        assert_eq!(f.peek(ACR), 0x37);
        assert_eq!(f.peek(CR), CR_RESET);
        assert_eq!(f.peek(CR + BANK2), CR_RESET);
        assert_eq!(f.peek(OPTCR), OPTCR_OPTLOCK);
        assert_eq!(f.peek(OPTSR_CUR), OPTSR_FACTORY);
        assert_eq!(f.peek(BOOT_CUR), BOOT_FACTORY);
        assert_eq!(f.peek(WPSN_CUR + BANK2), 0xff);
        // ACR is visible at both offsets.
        assert_eq!(f.peek(BANK2), 0x37);
        assert!(f.contents().iter().all(|b| *b == 0xff));
    }

    #[test]
    fn a_flash_word_programs_when_the_buffer_fills() {
        let f = flash();
        unlock(&f, 0);
        assert_eq!(f.peek(CR) & CR_LOCK, 0);
        f.poke(CR, CR_PG | (0b11 << 4));
        for k in 0..7u64 {
            f.store(0x40 + k * 4, &0x1234_5678u32.to_le_bytes())
                .unwrap();
            assert_eq!(f.peek(SR) & SR_WBNE, SR_WBNE);
        }
        f.store(0x40 + 28, &0xaabb_ccddu32.to_le_bytes()).unwrap();
        assert_eq!(f.peek(SR) & (SR_QW | SR_BSY | SR_WBNE), SR_QW | SR_BSY);
        assert_eq!(f.contents()[0x40], 0xff, "not before the program finishes");
        tick(&f, 8);
        assert_eq!(f.peek(SR) & (SR_QW | SR_BSY | SR_EOP), SR_EOP);
        assert_eq!(&f.contents()[0x40..0x44], &[0x78, 0x56, 0x34, 0x12]);
        assert_eq!(&f.contents()[0x5c..0x60], &[0xdd, 0xcc, 0xbb, 0xaa]);
        f.poke(CCR, SR_EOP);
        assert_eq!(f.peek(SR) & SR_EOP, 0);
    }

    #[test]
    fn a_store_without_pg_is_a_sequence_error_and_writes_nothing() {
        let f = flash();
        f.store(0, &[0]).unwrap();
        assert_eq!(f.peek(SR) & SR_PGSERR, SR_PGSERR);
        unlock(&f, 0);
        f.poke(CR, CR_PG);
        // PGSERR blocks new programs until cleared.
        program_word(&f, 0, 0);
        assert_eq!(f.peek(SR) & (SR_QW | SR_WBNE), 0);
        f.poke(CCR, SR_PGSERR);
        program_word(&f, 0, 0);
        tick(&f, 8);
        assert_eq!(f.contents()[0], 0);
    }

    #[test]
    fn force_write_fills_the_rest_with_ones_and_errors_are_flagged() {
        let f = flash();
        unlock(&f, 1);
        let bank2 = f.size() / 2;
        f.poke(CR + BANK2, CR_PG);
        f.store(bank2 + 0x20, &[0x11]).unwrap();
        f.store(bank2 + 0x20, &[0x22]).unwrap();
        assert_eq!(f.peek(SR + BANK2) & SR_STRBERR, SR_STRBERR);
        // A different flash word before this one is full.
        f.store(bank2 + 0x40, &[0x33]).unwrap();
        assert_eq!(f.peek(SR + BANK2) & (SR_INCERR | SR_WBNE), SR_INCERR);
        f.poke(CCR + BANK2, SR_INCERR | SR_STRBERR);
        f.store(bank2 + 0x20, &[0x22]).unwrap();
        f.poke(CR + BANK2, CR_PG | CR_FW);
        tick(&f, 8);
        let c = f.contents();
        assert_eq!(c[(bank2 + 0x20) as usize], 0x22);
        assert!(
            c[(bank2 + 0x21) as usize..(bank2 + 0x40) as usize]
                .iter()
                .all(|b| *b == 0xff)
        );
        // Bank 1 is still locked.
        assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
    }

    #[test]
    fn a_sector_erase_takes_time_and_respects_write_protection() {
        let f = flash();
        unlock(&f, 0);
        f.poke(CR, CR_PG);
        program_word(&f, SECTOR, 0);
        program_word(&f, 2 * SECTOR, 0);
        tick(&f, 16);
        assert_eq!(f.contents()[SECTOR as usize], 0);
        f.poke(CR, CR_SER | (1 << 8) | CR_START);
        assert_eq!(f.peek(SR) & SR_BSY, SR_BSY);
        tick(&f, 64);
        assert_eq!(f.peek(SR) & SR_BSY, 0);
        assert_eq!(f.contents()[SECTOR as usize], 0xff);
        assert_eq!(f.contents()[2 * SECTOR as usize], 0);
        // Write-protect sector 2 through the option bytes.
        f.poke(OPTKEYR, OPTKEY1);
        f.poke(OPTKEYR, OPTKEY2);
        assert_eq!(f.peek(OPTCR) & OPTCR_OPTLOCK, 0);
        f.poke(WPSN_PRG, 0xff & !(1 << 2));
        f.poke(OPTCR, OPTCR_OPTSTART);
        assert_eq!(f.peek(WPSN_CUR), 0xfb);
        f.poke(CR, CR_SER | (2 << 8) | CR_START);
        assert_eq!(f.peek(SR) & (SR_WRPERR | SR_BSY), SR_WRPERR);
        assert_eq!(f.contents()[2 * SECTOR as usize], 0);
        // The option bytes survive a reset; the unlock does not.
        Device::reset(&f, ResetKind::Warm);
        assert_eq!(f.peek(WPSN_CUR), 0xfb);
        assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
    }

    #[test]
    fn a_wrong_key_locks_until_reset() {
        let f = flash();
        f.poke(KEYR, 0xdead_beef);
        unlock(&f, 0);
        assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
        Device::reset(&f, ResetKind::Warm);
        unlock(&f, 0);
        assert_eq!(f.peek(CR) & CR_LOCK, 0);
        // A second unlock of an unlocked register fuses it too.
        unlock(&f, 0);
        f.poke(CR, CR_LOCK);
        unlock(&f, 0);
        assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
    }

    #[test]
    fn a_word_programmed_twice_reads_as_a_double_ecc_error() {
        let f = flash();
        unlock(&f, 0);
        f.poke(CR, CR_PG);
        program_word(&f, 0x100, 0xffff_0000);
        tick(&f, 8);
        let mut b = [0u8; 4];
        f.load(0x100, &mut b).unwrap();
        program_word(&f, 0x100, 0x0000_ffff);
        tick(&f, 8);
        assert_eq!(f.load(0x104, &mut b), Err(BusError::BadAccess));
        assert_eq!(f.peek(SR) & SR_DBECCERR, SR_DBECCERR);
        assert_eq!(f.peek(ECC_FA), 0x100 / 32);
        f.poke(CCR, SR_DBECCERR);
        assert_eq!(f.peek(ECC_FA), 0);
        // A neighbouring word is fine, and an erase heals the sector.
        f.load(0x120, &mut b).unwrap();
        f.poke(CR, CR_SER | CR_START);
        tick(&f, 64);
        f.load(0x100, &mut b).unwrap();
        assert_eq!(b, [0xff; 4]);
    }

    #[test]
    fn a_mass_erase_clears_both_banks() {
        let f = flash();
        f.load_image(0, &[0u8; 64]).unwrap();
        f.load_image(f.size() / 2, &[0u8; 64]).unwrap();
        f.poke(OPTKEYR, OPTKEY1);
        f.poke(OPTKEYR, OPTKEY2);
        f.poke(OPTCR, OPTCR_MER);
        assert_eq!(f.peek(SR) & SR_BSY, SR_BSY);
        assert_eq!(f.peek(SR + BANK2) & SR_BSY, SR_BSY);
        tick(&f, 512);
        assert!(f.contents().iter().all(|b| *b == 0xff));
    }

    #[test]
    fn the_state_round_trips() {
        let f = flash();
        unlock(&f, 0);
        f.poke(CR, CR_PG);
        program_word(&f, 0, 0x0102_0304);
        f.store(0x20, &[7]).unwrap();
        f.poke(ACR, 0x24);
        let save = |d: &FlashH7| {
            let mut shape = MachineShape::new();
            shape.add_device("f", CLASS.name).unwrap();
            let mut w = StateWriter::new(shape);
            {
                let mut c = w.chunk("f", CLASS.name, CLASS.version).unwrap();
                Device::save(d, &mut c).unwrap();
            }
            w.to_vec().unwrap()
        };
        let bytes = save(&f);
        let g = flash();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("f", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        Device::load(&g, &mut chunk.reader()).unwrap();
        assert_eq!(save(&g), bytes);
        assert_eq!(g.peek(SR) & (SR_QW | SR_WBNE), SR_QW | SR_WBNE);
        tick(&g, 8);
        assert_eq!(&g.contents()[0..4], &[4, 3, 2, 1]);
        assert_eq!(g.latency(), 4);
    }

    #[test]
    fn a_size_that_is_not_two_banks_of_sectors_is_refused() {
        assert!(FlashH7::with_config(3 * SECTOR, false, [1, 1, 1]).is_err());
        assert!(FlashH7::with_config(18 * SECTOR, false, [1, 1, 1]).is_err());
        assert!(FlashH7::with_config(2 * SECTOR, false, [1, 1, 1]).is_ok());
    }
    fn dual(boot_cm4: bool) -> FlashH7 {
        FlashH7::dual_core(2 * 1024 * 1024, false, [8, 64, 512], boot_cm4).unwrap()
    }

    fn unlock_options(f: &FlashH7) {
        f.poke(OPTKEYR, OPTKEY1);
        f.poke(OPTKEYR, OPTKEY2);
    }

    #[test]
    fn a_dual_core_part_has_rm0399s_factory_options_and_the_m4s_boot_address() {
        let f = dual(true);
        assert_eq!(
            f.peek(OPTSR_CUR),
            0x03c6_aaf0,
            "BCM4, BCM7 and the D2 options set"
        );
        assert_eq!(f.peek(BOOT_CUR), BOOT_FACTORY, "BOOT_CM7_ADD0 = 0x0800");
        assert_eq!(f.peek(BOOT4_CUR), 0x1000_0810, "BOOT_CM4_ADD0 = 0x0810");
        assert_eq!(f.peek(BOOT4_PRG), 0x1000_0810);
        // The M4 held: BCM4 clear, the rest as the factory leaves it.
        assert_eq!(dual(false).peek(OPTSR_CUR), 0x0386_aaf0);
        // A single-core part has no BOOT4.
        let single = flash();
        assert_eq!(single.peek(BOOT4_CUR), 0);
        single.poke(BOOT4_PRG, 0x1234_5678);
        assert_eq!(single.peek(BOOT4_PRG), 0);
    }

    #[test]
    fn a_dual_core_part_programs_bcm4_and_boot4_and_keeps_them_over_a_reset() {
        let f = dual(true);
        unlock_options(&f);
        f.poke(OPTSR_PRG, f.peek(OPTSR_CUR) & !OPTSR_BCM4);
        f.poke(BOOT4_PRG, 0x1000_0820);
        assert_eq!(f.peek(BOOT4_CUR), 0x1000_0810, "not before OPTSTART");
        f.poke(OPTCR, OPTCR_OPTSTART);
        assert_eq!(f.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
        assert_eq!(f.peek(BOOT4_CUR), 0x1000_0820);
        Device::reset(&f, ResetKind::Cold);
        assert_eq!(f.peek(OPTSR_CUR) & OPTSR_BCM4, 0, "option bytes are flash");
        assert_eq!(f.peek(BOOT4_CUR), 0x1000_0820);
        assert_eq!(f.peek(BOOT4_PRG), 0x1000_0820);
        // On a single-core part the same bit is reserved and does not take.
        let single = flash();
        unlock_options(&single);
        single.poke(OPTSR_PRG, single.peek(OPTSR_CUR) | OPTSR_BCM4);
        single.poke(OPTCR, OPTCR_OPTSTART);
        assert_eq!(single.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
    }

    #[test]
    fn a_dual_core_snapshot_round_trips_its_boot4() {
        let saved = dual(false);
        unlock_options(&saved);
        saved.poke(BOOT4_PRG, 0x1000_0830);
        saved.poke(OPTCR, OPTCR_OPTSTART);
        let mut shape = MachineShape::new();
        shape.add_device("flash", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("flash", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let restored = dual(true);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        let held = saved.shared.state.lock().clone();
        assert_eq!(held, *restored.shared.state.lock());
        assert_eq!(restored.peek(BOOT4_CUR), 0x1000_0830);
        assert_eq!(restored.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
    }

    #[test]
    fn boot_cm4_needs_two_cores() {
        use crate::core::props::Value;
        let base = || Props::new().with("size", Value::from(2u64 * 1024 * 1024));
        assert!(FlashH7::new(&base().with("boot-cm4", Value::from(false))).is_err());
        assert!(FlashH7::new(&base().with("cores", Value::from(3u64))).is_err());
        let f = FlashH7::new(
            &base()
                .with("cores", Value::from(2u64))
                .with("boot-cm4", Value::from(false)),
        )
        .unwrap();
        assert_eq!(f.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
    }

    /// `dev`'s snapshot chunk body, as this build writes it.
    fn mig_body(dev: &dyn Device) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("d", dev.class().name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("d", dev.class().name, dev.class().version).unwrap();
            dev.save(&mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load(
                "d",
                dev.class().name,
                dev.class().version,
                &Migrations::new(),
            )
            .unwrap();
        let mut r = chunk.reader();
        r.take(r.remaining()).unwrap().to_vec()
    }

    /// `body` as a chunk of `version`, loaded into `into` through the shipped
    /// migration table — the route `Machine::load` takes.
    fn mig_load(into: &dyn Device, version: u32, body: &[u8]) {
        let mut shape = MachineShape::new();
        shape.add_device("d", into.class().name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("d", into.class().name, version).unwrap();
            chunk.write_all(body).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let table = crate::machine::default_migrations().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("d", into.class().name, into.class().version, &table)
            .unwrap();
        into.load(&mut chunk.reader()).unwrap();
    }

    #[test]
    fn a_v1_snapshot_of_a_single_core_part_loads() {
        let saved = flash();
        unlock(&saved, 0);
        saved.poke(CR, CR_PG | (0b11 << 4));
        program_word(&saved, 0x40, 0x1234_5678);
        tick(&saved, 8);
        let v2 = mig_body(&saved);
        // v1: the same, without BOOT4_CUR/PRG after the six option words.
        let at = 8 + saved.contents().len() + 6 * 4;
        let mut v1 = v2[..at].to_vec();
        v1.extend_from_slice(&v2[at + 8..]);
        let restored = flash();
        mig_load(&restored, 1, &v1);
        let held = saved.shared.state.lock().clone();
        assert_eq!(held, *restored.shared.state.lock());
        assert_eq!(restored.contents(), saved.contents());
        assert_eq!(mig_body(&restored), v2, "and it saves as v2");
    }
}
