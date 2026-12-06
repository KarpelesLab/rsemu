//! The SAM D5x non-volatile memory controller, with the flash and the
//! auxiliary space it programs (`samd51.nvmctrl`; DS60001507N §25, §9).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `AUTOWS`, `SUSPEN`, `WMODE` (5:4), `PRM`, `RWS`, cache controls; reset `0x0004` |
//! | `0x04` | `CTRLB`: `CMD` (6:0), `CMDEX` (15:8) = `0xa5` |
//! | `0x08` | `PARAM`: `NVMP` pages, `PSZ` = 512 bytes, `SEE` |
//! | `0x0c`, `0x0e`, `0x10` | `INTENCLR`, `INTENSET`, `INTFLAG` (16 bits each) |
//! | `0x12` | `STATUS`: `READY`, `PRM`, `LOAD`, `SUSP`, `AFIRST`, `BPDIS`, `BOOTPROT` (11:8) |
//! | `0x14` | `ADDR` |
//! | `0x18` | `RUNLOCK`: a one per *unlocked* region |
//! | `0x1c`, `0x20` | `PBLDATA0`, `PBLDATA1` |
//! | `0x24`…`0x2c` | `ECCERR`, `DBGCTRL`, `SEECFG`, `SEESTAT` |
//!
//! # The arrays
//!
//! The device publishes three regions besides its registers: `flash`, the
//! main array (1 MiB on a J20A, mapped at zero), and `aux`, the 32 KiB
//! auxiliary space at `0x00800000` (§25.6.2): the calibration page (CB) at
//! `+0x0000` with the software calibration area at `+0x80` (§9.5), the
//! **user row** at `+0x4000` (§9.4), and the factory signature pages at
//! `+0x6000`, which hold the 128-bit serial number (§9.6: words at
//! `0x008061fc`, `0x00806010`, `0x00806014`, `0x00806018`). Each region is a
//! RAM store that answers reads and fetches, overlapped by a write-only
//! handler that applies the controller's rules — the shape `nrf.nvmc` and
//! `st.flash` use. The third, `seeprom`, is the SmartEEPROM window (below).
//!
//! # Programming (§25.6.6)
//!
//! A 32-bit store to the main array or the user row loads the **page
//! buffer**, through the 64-bit `PBLDATA` holding register exactly as the
//! section's examples walk it (a store into another 64-bit section resets
//! the holding register to ones, so a lone word programs its neighbour to
//! ones), sets `STATUS.LOAD`, and leaves its address in `ADDR`. Narrower
//! stores are refused (the part raises a PAC error; here they are dropped).
//! Then:
//!
//! * `WP` writes the page buffer to the page at `ADDR`, `WQW` the quad word;
//!   programming only clears bits, so the array keeps `old & new`, and the
//!   buffer is cleared to ones after either.
//! * With `CTRLA.WMODE` = `ADW`, `AQW` or `AP` the store that completes a
//!   double word, a quad word or a page issues the write itself; on the user
//!   row `AP` behaves as `AQW`, which is the only write it supports.
//! * `EB` erases the 8 KiB block (sixteen pages) at `ADDR`; `EP` erases the
//!   user row, the only page `EP` supports.
//! * A write or erase into a locked region (`RUNLOCK`) or into the
//!   bootloader section — the first `(15 − BOOTPROT) × 8 KiB`, unless
//!   `STATUS.BPDIS` — sets `LOCKE` and `PROGE` and does nothing; a command
//!   at an address its space does not support sets `PROGE`, and an address
//!   in neither space `ADDRE`.
//! * `LR`/`UR` lock and unlock a region (1/32 of the array) until the next
//!   reset; `SBPDIS`/`CBPDIS` set and clear `BPDIS`; `PBC` clears the
//!   buffer; `SPRM`/`CPRM` set and clear `PRM`; `CELCK`/`CEULCK` are kept.
//! * `SSB` sets the **security bit**. It is a fuse: it survives every reset,
//!   and takes effect (the `secured` output, which the DSU reads as
//!   `STATUSB.PROT`) at the next reset or `SWRST`, as §25.6.10.1 says.
//! * `SWRST` replays the start-up sequence: the registers back to their
//!   reset values, `BOOTPROT` and `RUNLOCK` reloaded from the user row.
//! * `BKSWRST` swaps the two banks — the halves of the array — and resets
//!   the machine.
//!
//! Every command completes at once: `READY` never falls, and `DONE` is set
//! by each command, including the automatic writes. The ECC is not
//! modelled: no error is ever corrected or logged.
//!
//! # The SmartEEPROM (§25.6.8)
//!
//! `seeprom` is the 128 KiB `SEEPROM` window (`0x44000000` on the part): the
//! virtual EEPROM's data at zero, as big as Table 25-6 makes `SBLK` and
//! `PSZ`, and the 20-byte register area at `0x10000`. Both fields come from
//! the user row's second word (bits 3:0 and 6:4, Table 9-2) at start-up and
//! read back in `SEESTAT`; an `SBLK` of zero, or above ten, configures none.
//! An access past the data, or past the register area, is a bus fault
//! ("throws an hardfault exception", §25.6.8.4).
//!
//! The data lives in the two sectors (SEES) of `SBLK` blocks each at the
//! end of the main array (`PARAM.NVMP × 512 − 2 × SBLK × 8192`, §25.6.2 —
//! the end of whichever bank is on top, which is the end of the array
//! either way). **The format in them is this model's own**: the DS describes
//! the algorithm (virtual pages mapped onto SEEPs by an index, a fresh SEEP
//! whenever a page needs a bit set again) but not the bytes, so here the
//! active sector holds the virtual data **flat**, byte *n* at offset *n*,
//! and erased bytes read as `0xff`. The data therefore persists with the
//! flash image, and a firmware that reads the raw sectors directly (which
//! the part forbids) sees something else than on silicon. What is kept of
//! the algorithm is its accounting, because that is what firmware can see:
//!
//! * a write that only clears bits of a virtual page with a SEEP stays in
//!   place; any other change takes a new SEEP, of Table 25-7's half (the
//!   wear-levelling factor is "two times the maximum SEEP number");
//! * when the sector's SEEPs are used up it is **reallocated** — the other
//!   sector erased, the data copied over, `ASEES` swapped (§25.6.8.7) —
//!   unless `SEECFG.APRDIS`, which raises `SEESFULL` instead; then a change
//!   finding no SEEP is lost with `SEESOVF` until `SEERALOC`;
//! * `SEECFG.WMODE` buffered holds one NVM page's worth of changes in the
//!   page buffer (`SEESTAT.LOAD`) until a store to another page or
//!   `SEEFLUSH`; a reset or a `SEERALOC` loses it, as the DS warns.
//!   `SEEWRC` is raised by every completed store.
//!
//! `ASEES0`/`ASEES1` set the active-sector fuse and `LSEE`/`USEE` the data
//! lock (`SEESTAT.LOCK`), both non-volatile across resets; `LSEER`/`USEER`
//! the volatile register-area lock (`RLOCK`). A store to locked data is
//! discarded with a bus fault, as is one to the register area under either
//! lock. The register area's contents are not described by the DS: it reads
//! zero and keeps nothing. A flash image carries the sectors but not the
//! `ASEES` fuse, so at power-on it is recovered from them: sector 1 if it
//! holds data and sector 0 is erased, which is what a reallocation into
//! sector 1 leaves (the vacated sector is erased at once here, where the
//! part waits for the next reallocation). Which pages hold a SEEP is
//! likewise rebuilt from the active sector at start-up.
//!
//! A command whose `ADDR` lands in the sectors is discarded with `ADDRE`,
//! and a store to them through the main array is a bus fault (§25.6.2). A
//! *load* there is not refused: the array is a plain store so that code
//! fetches stay fast, and refusing loads would mean remapping it whenever
//! the user row changes. `BUSY` never rises. `BKSWRST` keeps the sectors at
//! the end of the array. A debugger's read of buffered data flushes nothing
//! (the part's does, §25.5.5) and a debugger's store writes the sector
//! directly.
//!
//! # Start-up from the user row
//!
//! At every reset `STATUS.BOOTPROT` and `RUNLOCK` are loaded from the user
//! row (bits 29:26 of word 0, word 2) — a new value written there takes
//! effect at the next reset, as on the part. The user row starts as the
//! factory default of Table 9-2 (`BOOTPROT` = 15, every region unlocked,
//! the watchdog fields at their defaults) unless the `user-image` media
//! slot supplies it; the BOD12 calibration bits, factory trim the table
//! does not give, read zero. The calibration area holds Table 9-3's default
//! values; the temperature log reads erased. The serial number is derived
//! from the board's `seed` and the object's path.
//!
//! A debugger's store ([`MemAttrs::debug`]) is a direct write into the
//! array: the loader's door.
//!
//! Sources: the DS sections above; offsets, reset values and command codes
//! from the SAMD51 DFP's `component/nvmctrl.h` and the address map in
//! `samd51j20a.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence was consulted.

use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, MachineReset, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::space::{
    Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.nvmctrl";
const STATE_VERSION: u32 = 2;

/// A page.
pub const PAGE: u64 = 512;
/// An erase block: sixteen pages.
pub const BLOCK: u64 = 16 * PAGE;
/// The auxiliary space.
pub const AUX_BYTES: u64 = 0x8000;
/// Where the auxiliary space sits in the NVM address space.
pub const AUX_BASE: u32 = 0x0080_0000;
/// The user row, within the auxiliary space.
pub const USER: u64 = 0x4000;

const KEY: u32 = 0xa5;

// Commands.
const EP: u32 = 0x00;
const EB: u32 = 0x01;
const WP: u32 = 0x03;
const WQW: u32 = 0x04;
const SWRST: u32 = 0x10;
const LR: u32 = 0x11;
const UR: u32 = 0x12;
const SPRM: u32 = 0x13;
const CPRM: u32 = 0x14;
const PBC: u32 = 0x15;
const SSB: u32 = 0x16;
const BKSWRST: u32 = 0x17;
const CELCK: u32 = 0x18;
const CEULCK: u32 = 0x19;
const SBPDIS: u32 = 0x1a;
const CBPDIS: u32 = 0x1b;
const ASEES0: u32 = 0x30;
const ASEES1: u32 = 0x31;
const SEERALOC: u32 = 0x32;
const SEEFLUSH: u32 = 0x33;
const LSEE: u32 = 0x34;
const USEE: u32 = 0x35;
const LSEER: u32 = 0x36;
const USEER: u32 = 0x37;

// INTFLAG.
const DONE: u32 = 1 << 0;
const ADDRE: u32 = 1 << 1;
const PROGE: u32 = 1 << 2;
const LOCKE: u32 = 1 << 3;
const SEESFULL: u32 = 1 << 8;
const SEESOVF: u32 = 1 << 9;
const SEEWRC: u32 = 1 << 10;
const INT_MASK: u32 = 0x07ff;

// STATUS.
const READY: u32 = 1 << 0;
const S_PRM: u32 = 1 << 1;
const LOAD: u32 = 1 << 2;
const AFIRST: u32 = 1 << 4;
const BPDIS: u32 = 1 << 5;

/// The factory user row's first five words (Table 9-2): BOD33 disabled at
/// level 0x1c, action 1, hysteresis 2, `BOOTPROT` 15; SmartEEPROM off, RAM
/// ECC disabled, the watchdog off with its periods at 0xb; every region
/// unlocked; the user word and the reserved word erased.
const USER_DEFAULT: [u32; 5] = [
    0xfc00_1000 | 0x200 | 0x1c << 1 | 1,
    0x8000_0000 | 0xb << 26 | 0xb << 22 | 0xb << 18 | 0xff << 8 | 0x80,
    0xffff_ffff,
    0xffff_ffff,
    0xffff_ffff,
];

/// The calibration area's first two words (Table 9-3's defaults; reserved
/// bits read as erased).
const SW0_DEFAULT: [u32; 2] = [
    0xfe00_f800 | 7 << 22 | 7 << 19 | 7 << 16 | 7 << 8 | 7 << 5 | 7 << 2 | 1,
    0xffff_e000 | 6 << 10 | 0x19 << 5 | 0x09,
];

/// The SmartEEPROM window's size (`SEEPROM_SIZE`): the data area at zero
/// and the register area at [`SEE_REGS`].
pub const SEE_WINDOW: u64 = 0x2_0000;
/// Where the SmartEEPROM register area starts in the window (§25.6.8.2).
pub const SEE_REGS: u64 = 0x1_0000;
/// The register area's size: "20B" (§25.6.8.2).
const SEE_REGS_BYTES: u64 = 20;
/// The most virtual pages a SmartEEPROM has (§25.6.8.3).
const SEE_MAX_PAGES: usize = 128;

/// Table 25-6: the virtual size in bytes, by `SBLK` (row) and `PSZ`
/// (column, 4 to 512 bytes).
const SEE_VIRTUAL: [[u32; 8]; 11] = [
    [0; 8],
    [512, 1024, 2048, 4096, 4096, 4096, 4096, 4096],
    [512, 1024, 2048, 4096, 8192, 8192, 8192, 8192],
    [512, 1024, 2048, 4096, 8192, 16384, 16384, 16384],
    [512, 1024, 2048, 4096, 8192, 16384, 16384, 16384],
    [512, 1024, 2048, 4096, 8192, 16384, 32768, 32768],
    [512, 1024, 2048, 4096, 8192, 16384, 32768, 32768],
    [512, 1024, 2048, 4096, 8192, 16384, 32768, 32768],
    [512, 1024, 2048, 4096, 8192, 16384, 32768, 32768],
    [512, 1024, 2048, 4096, 8192, 16384, 32768, 65536],
    [512, 1024, 2048, 4096, 8192, 16384, 32768, 65536],
];

/// Table 25-7 halved: the SmartEEPROM pages (SEEP) one sector holds, by
/// `SBLK` and `PSZ`. The table gives the wear-levelling factor, "two times
/// the maximum SEEP number" (§25.6.8.5); Table 25-8's free pages after a
/// reallocation are exactly this less the virtual pages, which is the check
/// that the halving reads it right.
const SEE_SEEP: [[u32; 8]; 11] = [
    [0; 8],
    [144, 144, 144, 144, 95, 47, 23, 11],
    [144, 144, 144, 144, 144, 111, 55, 27],
    [144, 144, 144, 144, 144, 144, 87, 43],
    [144, 144, 144, 144, 144, 144, 119, 59],
    [144, 144, 144, 144, 144, 144, 119, 75],
    [144, 144, 144, 144, 144, 144, 119, 91],
    [144, 144, 144, 144, 144, 144, 119, 107],
    [144, 144, 144, 144, 144, 144, 119, 123],
    [144, 144, 144, 144, 144, 144, 144, 139],
    [144, 144, 144, 144, 144, 144, 144, 144],
];

/// Where the serial number's four words are, within the auxiliary space.
pub const SERIAL: [u64; 4] = [0x61fc, 0x6010, 0x6014, 0x6018];

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ints: Ints,
    addr: u32,
    status: u32,
    runlock: u32,
    dbgctrl: u32,
    seecfg: u32,
    buffer: Vec<u8>,
    /// The holding register and the 64-bit section it holds.
    pbl: [u32; 2],
    pbl_section: Option<u32>,
    /// The security bit as programmed (a fuse) and as in effect.
    ssb: bool,
    secured: bool,
    celck: bool,
    see: See,
}

/// The SmartEEPROM's state beside the flash it keeps its data in.
#[derive(Debug, Clone, PartialEq, Eq)]
struct See {
    /// `SEESTAT.SBLK` and `SEESTAT.PSZ`, loaded from the user row at start-up.
    sblk: u32,
    psz: u32,
    /// The active sector (`SEESTAT.ASEES`) and the data lock
    /// (`SEESTAT.LOCK`): fuses, kept through every reset.
    asees: bool,
    lock: bool,
    /// `SEESTAT.RLOCK`: volatile.
    rlock: bool,
    /// The NVM page (of the data area) the page buffer holds in buffered
    /// mode, and its bytes as they will be written; `SEESTAT.LOAD` is
    /// whether there is one.
    pending: Option<(u32, Vec<u8>)>,
    /// Which virtual pages have a SEEP in the active sector, and how many
    /// SEEPs the sector has used.
    alloc: Vec<bool>,
    used: u32,
}

impl See {
    fn fresh() -> See {
        See {
            sblk: 0,
            psz: 0,
            asees: false,
            lock: false,
            rlock: false,
            pending: None,
            alloc: vec![false; SEE_MAX_PAGES],
            used: 0,
        }
    }

    /// `SBLK`, or zero where it configures no SmartEEPROM ("0 < SBLK < 11",
    /// §25.6.7).
    fn blocks(&self) -> u64 {
        if (1..=10).contains(&self.sblk) {
            u64::from(self.sblk)
        } else {
            0
        }
    }

    /// The data area's size (Table 25-6).
    fn virtual_size(&self) -> u64 {
        u64::from(SEE_VIRTUAL[self.blocks() as usize][self.psz as usize & 7])
    }

    /// A virtual page's size: 4 << `PSZ` (Table 25-11).
    fn page(&self) -> u64 {
        4 << (self.psz & 7)
    }

    /// The SEEPs a sector holds.
    fn seeps(&self) -> u32 {
        SEE_SEEP[self.blocks() as usize][self.psz as usize & 7]
    }

    fn seestat(&self) -> u32 {
        u32::from(self.asees)
            | u32::from(self.pending.is_some()) << 1
            | u32::from(self.lock) << 3
            | u32::from(self.rlock) << 4
            | (self.sblk & 0xf) << 8
            | (self.psz & 7) << 16
    }
}

impl State {
    fn fresh() -> State {
        State {
            ctrla: 0x0004,
            ints: Ints::default(),
            addr: 0,
            status: READY | AFIRST | 0xf << 8,
            runlock: u32::MAX,
            dbgctrl: 0,
            seecfg: 0,
            buffer: vec![0xff; PAGE as usize],
            pbl: [u32::MAX; 2],
            pbl_section: None,
            ssb: false,
            secured: false,
            celck: false,
            see: See::fresh(),
        }
    }

    fn clear_buffer(&mut self) {
        self.buffer.fill(0xff);
        self.pbl = [u32::MAX; 2];
        self.pbl_section = None;
        self.status &= !LOAD;
    }

    fn bootprot(&self) -> u32 {
        self.status >> 8 & 0xf
    }

    /// A 32-bit store of `value` at NVM address `addr` into the page buffer,
    /// through `PBLDATA` (§25.6.6.2).
    fn load(&mut self, addr: u32, value: u32) {
        let section = addr & !7;
        if self.pbl_section != Some(section) {
            self.pbl = [u32::MAX; 2];
            self.pbl_section = Some(section);
        }
        self.pbl[(addr >> 2 & 1) as usize] = value;
        let at = (section as u64 % PAGE) as usize;
        self.buffer[at..at + 4].copy_from_slice(&self.pbl[0].to_le_bytes());
        self.buffer[at + 4..at + 8].copy_from_slice(&self.pbl[1].to_le_bytes());
        self.addr = addr;
        self.status |= LOAD;
    }
}

/// The arrays and what the write handlers reach.
#[derive(Debug)]
struct Arrays {
    flash: Arc<RamStore>,
    aux: Arc<RamStore>,
}

impl Arrays {
    fn fill(store: &RamStore, at: u64, len: u64, byte: u8) {
        let bytes = vec![byte; len as usize];
        let _ = store.write_at(at, &bytes);
    }

    /// Program `src` at `at`: bits only clear.
    fn program(store: &RamStore, at: u64, src: &[u8]) {
        let mut old = vec![0u8; src.len()];
        if store.read_at(at, &mut old).is_err() {
            return;
        }
        for (o, n) in old.iter_mut().zip(src) {
            *o &= *n;
        }
        let _ = store.write_at(at, &old);
    }

    fn word(store: &RamStore, at: u64) -> u32 {
        let mut b = [0u8; 4];
        let _ = store.read_at(at, &mut b);
        u32::from_le_bytes(b)
    }
}

/// Where an NVM address lands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Space {
    Main(u64),
    User(u64),
    /// The SmartEEPROM's raw data, which no command may name.
    See,
    Elsewhere,
}

/// A SAM D5x NVMCTRL with its arrays.
#[derive(Debug)]
pub struct Nvmctrl {
    arrays: Arc<Arrays>,
    seed: u64,
    state: Mutex<State>,
    machine: Mutex<Option<Arc<MachineReset>>>,
    /// The `flash`, `aux` and `seeprom` regions, built by
    /// [`Peripheral::attached`] once there is a shared half for their
    /// handlers to reach.
    regions: Mutex<Option<[RegionRef; 3]>>,
}

/// The write side of one array.
#[derive(Debug)]
struct Program {
    nvm: alloc::sync::Weak<periph::Shared<Nvmctrl>>,
    aux: bool,
}

impl MemOps for Program {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // Never reached: the read side is the store.
        dst.fill(0xff);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some(shared) = self.nvm.upgrade() else {
            return Ok(());
        };
        let nvm = &shared.p;
        if attrs.debug {
            let store = if self.aux { &nvm.arrays.aux } else { &nvm.arrays.flash };
            return store.write_at(offset, src);
        }
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Ok(());
        }
        if self.aux && !(USER..USER + PAGE).contains(&offset) {
            return Ok(());
        }
        if !self.aux && nvm.space(&nvm.state.lock(), offset as u32) == Space::See {
            // "Any AHB access throws a Hardfault exception" (§25.6.2).
            return Err(BusError::Protected);
        }
        let addr = if self.aux { AUX_BASE + offset as u32 } else { offset as u32 };
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        shared.input(|p, ctx| p.store(ctx, addr, value));
        Ok(())
    }
}

fn split(name: &str, store: &Arc<RamStore>, program: Program) -> RegionRef {
    let size = store.len();
    Arc::new(Region::container(
        String::from(name),
        size,
        vec![
            Mapping::new(Arc::new(Region::ram(format!("{name}.array"), Arc::clone(store))), 0)
                .with_perms(Perms::RX),
            Mapping::new(
                Arc::new(Region::io(format!("{name}.program"), size, Arc::new(program))),
                0,
            )
            .with_perms(Perms::WRITE),
        ],
    ))
}

/// The SmartEEPROM window (`SEEPROM`, at `0x44000000` on the part): the
/// virtual data at zero and the register area at [`SEE_REGS`].
#[derive(Debug)]
struct SeeWindow {
    nvm: alloc::sync::Weak<periph::Shared<Nvmctrl>>,
}

impl MemOps for SeeWindow {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let Some(shared) = self.nvm.upgrade() else {
            dst.fill(0);
            return Ok(());
        };
        let nvm = &shared.p;
        let s = nvm.state.lock();
        let end = offset + dst.len() as u64;
        if end <= s.see.virtual_size() {
            nvm.see_read(&s, offset, dst);
            Ok(())
        } else if offset >= SEE_REGS && end <= SEE_REGS + SEE_REGS_BYTES {
            dst.fill(0);
            Ok(())
        } else {
            // "Trying to read or write outside the boundaries throws an
            // hardfault exception" (§25.6.8.4).
            Err(BusError::Unassigned)
        }
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some(shared) = self.nvm.upgrade() else {
            return Ok(());
        };
        let end = offset + src.len() as u64;
        {
            let nvm = &shared.p;
            let mut s = nvm.state.lock();
            if offset >= SEE_REGS && end <= SEE_REGS + SEE_REGS_BYTES {
                return if s.see.lock || s.see.rlock {
                    Err(BusError::Protected)
                } else {
                    Ok(())
                };
            }
            if end > s.see.virtual_size() {
                return Err(BusError::Unassigned);
            }
            if attrs.debug {
                nvm.see_poke(&mut s, offset, src);
                return Ok(());
            }
            if s.see.lock {
                // "Writes are discarded and a hardfault exception is
                // thrown" (§25.6.8.6).
                return Err(BusError::Protected);
            }
        }
        shared.input(|p, _ctx| {
            let mut s = p.state.lock();
            let flags = p.see_store(&mut s, offset, src);
            s.ints.flag |= flags;
        });
        Ok(())
    }
}

impl Nvmctrl {
    fn new(size: u64, seed: u64, image: Option<&[u8]>, user: Option<&[u8]>) -> Result<Nvmctrl> {
        let flash = Arc::new(RamStore::try_new(size)?);
        let aux = Arc::new(RamStore::try_new(AUX_BYTES)?);
        Arrays::fill(&flash, 0, size, 0xff);
        Arrays::fill(&aux, 0, AUX_BYTES, 0xff);
        let refuse = |what: &str| Error::Config {
            at: String::from(CLASS_NAME),
            message: format!("the {what} image does not fit"),
        };
        if let Some(image) = image {
            flash.write_at(0, image).map_err(|_| refuse("flash"))?;
        }
        for (i, w) in SW0_DEFAULT.iter().enumerate() {
            let _ = aux.write_at(0x80 + 4 * i as u64, &w.to_le_bytes());
        }
        match user {
            Some(image) => {
                if image.len() as u64 > PAGE {
                    return Err(refuse("user row"));
                }
                let _ = aux.write_at(USER, image);
            }
            None => {
                for (i, w) in USER_DEFAULT.iter().enumerate() {
                    let _ = aux.write_at(USER + 4 * i as u64, &w.to_le_bytes());
                }
            }
        }
        let nvm = Nvmctrl {
            arrays: Arc::new(Arrays { flash, aux }),
            seed,
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh()),
            machine: Mutex::with_rank(LockRank::WIRE, None),
            regions: Mutex::with_rank(LockRank::WIRE, None),
        };
        nvm.startup();
        nvm.find_active_sector();
        Ok(nvm)
    }

    /// The main array, for a test or a loader.
    #[must_use]
    pub fn flash(&self) -> &Arc<RamStore> {
        &self.arrays.flash
    }

    /// The auxiliary space, for a test.
    #[must_use]
    pub fn aux(&self) -> &Arc<RamStore> {
        &self.arrays.aux
    }

    /// Whether the security bit is in effect.
    #[must_use]
    pub fn secured(&self) -> bool {
        self.state.lock().secured
    }

    /// Load `BOOTPROT`, `RUNLOCK` and the SmartEEPROM's `SBLK` and `PSZ`
    /// from the user row, and put the security bit into effect: the start-up
    /// sequence.
    fn startup(&self) {
        let w0 = Arrays::word(&self.arrays.aux, USER);
        let w1 = Arrays::word(&self.arrays.aux, USER + 4);
        let locks = Arrays::word(&self.arrays.aux, USER + 8);
        let mut s = self.state.lock();
        s.status = s.status & !(0xf << 8) | (w0 >> 26 & 0xf) << 8;
        s.runlock = locks;
        s.secured = s.ssb;
        s.see.sblk = w1 & 0xf;
        s.see.psz = w1 >> 4 & 7;
        self.see_recount(&mut s);
    }

    /// Put the registers back to their reset values and replay the start-up
    /// sequence, keeping what is non-volatile: the security fuse, the bank
    /// order and the SmartEEPROM's fuses. The page buffer is lost.
    fn restart(&self, keep_celck: bool) {
        {
            let mut s = self.state.lock();
            let kept = (s.ssb, s.celck, s.status & AFIRST, s.see.asees, s.see.lock);
            *s = State::fresh();
            s.ssb = kept.0;
            if keep_celck {
                s.celck = kept.1;
            }
            s.status = s.status & !AFIRST | kept.2;
            s.see.asees = kept.3;
            s.see.lock = kept.4;
        }
        self.startup();
    }

    /// Where the SmartEEPROM's raw data starts in the main array, and one
    /// sector's size: `PARAM.NVMP × 512 − 2 × SBLK × 8192` (§25.6.2), the
    /// last blocks of whichever bank is not at zero — which, the banks being
    /// the two halves, is the end of the array either way.
    fn see_layout(&self, see: &See) -> (u64, u64) {
        let sector = see.blocks() * BLOCK;
        (self.arrays.flash.len() - 2 * sector, sector)
    }

    /// Where the active sector starts in the main array.
    fn see_sector(&self, see: &See) -> u64 {
        let (base, sector) = self.see_layout(see);
        base + if see.asees { sector } else { 0 }
    }

    fn erased(&self, at: u64, len: u64) -> bool {
        let mut bytes = vec![0u8; len as usize];
        let _ = self.arrays.flash.read_at(at, &mut bytes);
        bytes.iter().all(|b| *b == 0xff)
    }

    /// At power-on, the `ASEES` fuse: the sector holding data. A flash image
    /// carries the sectors but not the fuse, so the fuse is recovered from
    /// them — sector 1 when it holds data and sector 0 is erased, which is
    /// the state a reallocation into sector 1 leaves.
    fn find_active_sector(&self) {
        let mut s = self.state.lock();
        let (base, sector) = self.see_layout(&s.see);
        if sector != 0 && self.erased(base, sector) && !self.erased(base + sector, sector) {
            s.see.asees = true;
            self.see_recount(&mut s);
        }
    }

    /// Rebuild which virtual pages hold a SEEP from the active sector: one
    /// holding anything but erased bytes.
    fn see_recount(&self, s: &mut State) {
        let page = s.see.page();
        let pages = s.see.virtual_size() / page;
        let at = self.see_sector(&s.see);
        let mut used = 0;
        for vp in 0..SEE_MAX_PAGES as u64 {
            let held = vp < pages && !self.erased(at + vp * page, page);
            s.see.alloc[vp as usize] = held;
            used += u32::from(held);
        }
        s.see.used = used;
    }

    /// Read the virtual data at `at`, as the page buffer and the active
    /// sector hold it between them.
    fn see_read(&self, s: &State, at: u64, dst: &mut [u8]) {
        let _ = self.arrays.flash.read_at(self.see_sector(&s.see) + at, dst);
        if let Some((page, bytes)) = &s.see.pending {
            for (i, d) in dst.iter_mut().enumerate() {
                let a = at + i as u64;
                if a / PAGE == u64::from(*page) {
                    *d = bytes[(a % PAGE) as usize];
                }
            }
        }
    }

    /// A debugger's store into the virtual data: straight into the sector
    /// (and the page buffer, if it holds the page), with no allocation.
    fn see_poke(&self, s: &mut State, at: u64, src: &[u8]) {
        let _ = self.arrays.flash.write_at(self.see_sector(&s.see) + at, src);
        if let Some((page, bytes)) = &mut s.see.pending {
            for (i, b) in src.iter().enumerate() {
                let a = at + i as u64;
                if a / PAGE == u64::from(*page) {
                    bytes[(a % PAGE) as usize] = *b;
                }
            }
        }
        self.see_recount(s);
    }

    /// An AHB store into the virtual data: through the page buffer in
    /// buffered mode, straight to the sector otherwise. The flags it raises.
    fn see_store(&self, s: &mut State, at: u64, src: &[u8]) -> u32 {
        if s.seecfg & 1 == 0 {
            return self.see_commit(s, at, src) | SEEWRC;
        }
        let mut flags = SEEWRC;
        for (i, b) in src.iter().enumerate() {
            let a = at + i as u64;
            let page = (a / PAGE) as u32;
            if s.see.pending.as_ref().is_none_or(|(p, _)| *p != page) {
                // A store to another NVM page writes the buffer out first.
                flags |= self.see_flush(s);
                let mut bytes = vec![0u8; PAGE as usize];
                let _ = self
                    .arrays
                    .flash
                    .read_at(self.see_sector(&s.see) + u64::from(page) * PAGE, &mut bytes);
                s.see.pending = Some((page, bytes));
            }
            if let Some((_, bytes)) = &mut s.see.pending {
                bytes[(a % PAGE) as usize] = *b;
            }
        }
        flags
    }

    /// `SEEFLUSH`: write out the page buffer, if it holds anything.
    fn see_flush(&self, s: &mut State) -> u32 {
        match s.see.pending.take() {
            Some((page, bytes)) => self.see_commit(s, u64::from(page) * PAGE, &bytes),
            None => 0,
        }
    }

    /// Write `src` into the virtual data at `at` the way the algorithm does
    /// (§25.6.8.1): a virtual page whose new bytes only clear bits keeps its
    /// SEEP; any other change takes a fresh one. A sector out of SEEPs
    /// reallocates, or with `SEECFG.APRDIS` raises `SEESFULL`, and a change
    /// that finds no SEEP is lost with `SEESOVF`. The flags raised.
    fn see_commit(&self, s: &mut State, at: u64, src: &[u8]) -> u32 {
        let manual = s.seecfg & 2 != 0;
        let page = s.see.page();
        let mut flags = 0;
        let mut i = 0usize;
        while i < src.len() {
            let a = at + i as u64;
            let vp = (a / page) as usize;
            let end = (((a / page + 1) * page - at) as usize).min(src.len());
            let chunk = &src[i..end];
            i = end;
            let place = self.see_sector(&s.see) + a;
            let mut old = vec![0u8; chunk.len()];
            let _ = self.arrays.flash.read_at(place, &mut old);
            if old == chunk {
                continue;
            }
            let in_place = s.see.alloc.get(vp).copied().unwrap_or(false)
                && old.iter().zip(chunk).all(|(o, n)| n & !o == 0);
            if !in_place {
                if s.see.used >= s.see.seeps() {
                    flags |= SEESOVF;
                    continue;
                }
                s.see.used += 1;
                if let Some(slot) = s.see.alloc.get_mut(vp) {
                    *slot = true;
                }
            }
            let _ = self.arrays.flash.write_at(place, chunk);
            if !in_place && s.see.used >= s.see.seeps() {
                if manual {
                    flags |= SEESFULL;
                } else {
                    self.see_reallocate(s);
                }
            }
        }
        flags
    }

    /// Sector reallocation (§25.6.8.7): the other sector erased, the valid
    /// data copied into it, and `ASEES` swapped. The sector left behind is
    /// erased at once here, where the part erases it at the next
    /// reallocation; nothing can read it either way, and an erased sector is
    /// what lets [`Nvmctrl::find_active_sector`] find the active one.
    fn see_reallocate(&self, s: &mut State) {
        let (base, sector) = self.see_layout(&s.see);
        if sector == 0 {
            return;
        }
        let from = self.see_sector(&s.see);
        let to = if s.see.asees { base } else { base + sector };
        let mut data = vec![0u8; s.see.virtual_size() as usize];
        let _ = self.arrays.flash.read_at(from, &mut data);
        Arrays::fill(&self.arrays.flash, to, sector, 0xff);
        let _ = self.arrays.flash.write_at(to, &data);
        Arrays::fill(&self.arrays.flash, from, sector, 0xff);
        s.see.asees = !s.see.asees;
        s.see.used = s.see.alloc.iter().filter(|a| **a).count() as u32;
    }

    fn space(&self, s: &State, addr: u32) -> Space {
        let a = u64::from(addr);
        if a < self.arrays.flash.len() {
            let (base, sector) = self.see_layout(&s.see);
            if sector != 0 && a >= base {
                return Space::See;
            }
            Space::Main(a)
        } else if a >= u64::from(AUX_BASE) + USER && a < u64::from(AUX_BASE) + USER + PAGE {
            Space::User(a - u64::from(AUX_BASE))
        } else {
            Space::Elsewhere
        }
    }

    /// Whether a write or erase at main-array offset `at` is refused.
    fn locked(&self, s: &State, at: u64) -> bool {
        let region = at / (self.arrays.flash.len() / 32).max(1);
        let boot = u64::from(15 - s.bootprot()) * BLOCK;
        s.runlock >> region & 1 == 0 || (at < boot && s.status & BPDIS == 0)
    }

    /// An AHB store into an array: the page buffer, then the automatic
    /// write if the mode asks for one.
    fn store(&self, ctx: &mut Ctx<'_>, addr: u32, value: u32) {
        let (wmode, user) = {
            let mut s = self.state.lock();
            s.load(addr, value);
            (s.ctrla >> 4 & 3, matches!(self.space(&s, addr), Space::User(_)))
        };
        let last = match wmode {
            1 => addr & 7 == 4,
            2 => addr & 15 == 12,
            3 if user => addr & 15 == 12,
            3 => u64::from(addr) % PAGE == PAGE - 4,
            _ => false,
        };
        if last {
            let cmd = if wmode == 3 && !user { WP } else { WQW };
            self.command(ctx, cmd);
        }
    }

    /// Run `cmd` at `ADDR`.
    fn command(&self, _ctx: &mut Ctx<'_>, cmd: u32) {
        let mut reset_machine = false;
        let mut startup = false;
        {
            let mut s = self.state.lock();
            let addr = s.addr;
            let space = self.space(&s, addr);
            let mut flags = DONE;
            match cmd {
                EP => match space {
                    Space::User(_) => Arrays::fill(&self.arrays.aux, USER, PAGE, 0xff),
                    Space::Main(_) => flags |= PROGE,
                    Space::See | Space::Elsewhere => flags |= ADDRE,
                },
                EB => match space {
                    Space::Main(a) if self.locked(&s, a) => flags |= LOCKE | PROGE,
                    Space::Main(a) => Arrays::fill(&self.arrays.flash, a - a % BLOCK, BLOCK, 0xff),
                    Space::User(_) => flags |= PROGE,
                    Space::See | Space::Elsewhere => flags |= ADDRE,
                },
                WP | WQW => {
                    let len = if cmd == WP { PAGE } else { 16 };
                    match space {
                        Space::Main(a) if self.locked(&s, a) => flags |= LOCKE | PROGE,
                        Space::Main(a) => {
                            let at = a - a % len;
                            let from = (at % PAGE) as usize;
                            Arrays::program(&self.arrays.flash, at, &s.buffer[from..from + len as usize]);
                            s.clear_buffer();
                        }
                        Space::User(a) if cmd == WQW => {
                            let at = a - a % 16;
                            let from = (at % PAGE) as usize;
                            Arrays::program(&self.arrays.aux, at, &s.buffer[from..from + 16]);
                            s.clear_buffer();
                        }
                        Space::User(_) => flags |= PROGE,
                        Space::See | Space::Elsewhere => flags |= ADDRE,
                    }
                }
                SWRST => startup = true,
                LR | UR => match space {
                    Space::Main(a) => {
                        let region = a / (self.arrays.flash.len() / 32).max(1);
                        if cmd == LR {
                            s.runlock &= !(1 << region);
                        } else {
                            s.runlock |= 1 << region;
                        }
                    }
                    _ => flags |= ADDRE,
                },
                SPRM => s.status |= S_PRM,
                CPRM => s.status &= !S_PRM,
                PBC => s.clear_buffer(),
                SSB => s.ssb = true,
                BKSWRST => reset_machine = true,
                CELCK => s.celck = true,
                CEULCK => s.celck = false,
                SBPDIS => s.status |= BPDIS,
                CBPDIS => s.status &= !BPDIS,
                ASEES0 => s.see.asees = false,
                ASEES1 => s.see.asees = true,
                SEERALOC => {
                    // "The content of the pagebuffer will be lost" unless
                    // it was flushed first (§25.6.8.7).
                    s.see.pending = None;
                    self.see_reallocate(&mut s);
                }
                SEEFLUSH => flags |= self.see_flush(&mut s),
                LSEE => s.see.lock = true,
                USEE => s.see.lock = false,
                LSEER => s.see.rlock = true,
                USEER => s.see.rlock = false,
                _ => flags |= PROGE,
            }
            s.ints.flag |= flags;
        }
        if startup {
            self.restart(true);
            self.state.lock().ints.flag |= DONE;
        }
        if reset_machine {
            // The SmartEEPROM's data stays where it is, at the end of the
            // array: BKSWRST "reallocate[s] SMEE data into the opposite
            // BANK" (the DFP's description of the command), which is the
            // bank that ends up on top.
            let base = self.see_layout(&self.state.lock().see).0;
            let mut raw = vec![0u8; (self.arrays.flash.len() - base) as usize];
            let _ = self.arrays.flash.read_at(base, &mut raw);
            let half = self.arrays.flash.len() / 2;
            let mut a = vec![0u8; half as usize];
            let mut b = vec![0u8; half as usize];
            let _ = self.arrays.flash.read_at(0, &mut a);
            let _ = self.arrays.flash.read_at(half, &mut b);
            let _ = self.arrays.flash.write_at(0, &b);
            let _ = self.arrays.flash.write_at(half, &a);
            let _ = self.arrays.flash.write_at(base, &raw);
            {
                let mut s = self.state.lock();
                s.status ^= AFIRST;
            }
            let machine = self.machine.lock().clone();
            if let Some(machine) = machine {
                machine.request();
            }
        }
    }
}

impl Peripheral for Nvmctrl {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§25.5.6).
        periph::exempt_ranges(offset, &[(0x10, 0x12)])
    }

    fn attached(&self, shared: &Arc<periph::Shared<Self>>) {
        let program = |aux| Program {
            nvm: Arc::downgrade(shared),
            aux,
        };
        let see: RegionRef = Arc::new(Region::io(
            "seeprom",
            SEE_WINDOW,
            Arc::new(SeeWindow {
                nvm: Arc::downgrade(shared),
            }),
        ));
        *self.regions.lock() = Some([
            split("flash", &self.arrays.flash, program(false)),
            split("aux", &self.arrays.aux, program(true)),
            see,
        ]);
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            0x00 => s.ctrla,
            0x08 => {
                let pages = (self.arrays.flash.len() / PAGE) as u32;
                1 << 31 | 6 << 16 | (pages & 0xffff)
            }
            // INTENCLR (0x0c) and INTENSET (0x0e).
            0x0c => s.ints.en | s.ints.en << 16,
            // INTFLAG (0x10) and STATUS (0x12).
            0x10 => s.ints.flag | s.status << 16,
            0x14 => s.addr,
            0x18 => s.runlock,
            0x1c => s.pbl[0],
            0x20 => s.pbl[1],
            // DBGCTRL (0x28) and SEECFG (0x2a).
            0x28 => s.dbgctrl | s.seecfg << 16,
            0x2c => s.see.seestat(),
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        match offset {
            0x00 => {
                let mut s = self.state.lock();
                s.ctrla = merge(s.ctrla, value, mask) & 0xfffc;
            }
            0x04 => {
                if mask & 0xffff != 0xffff {
                    // CMD and CMDEX must arrive together.
                    self.state.lock().ints.flag |= PROGE;
                    return;
                }
                if value >> 8 & 0xff != KEY {
                    self.state.lock().ints.flag |= PROGE;
                    return;
                }
                self.command(ctx, value & 0x7f);
            }
            0x0c => {
                let mut s = self.state.lock();
                if mask & 0xffff != 0 {
                    s.ints.clear_enable(value & INT_MASK);
                }
                if mask & 0xffff_0000 != 0 {
                    s.ints.set_enable(value >> 16, INT_MASK);
                }
            }
            0x10 if mask & 0xffff != 0 => self.state.lock().ints.ack(value & 0xffff),
            0x14 => {
                let mut s = self.state.lock();
                s.addr = merge(s.addr, value, mask) & 0x00ff_ffff;
            }
            0x28 => {
                let mut s = self.state.lock();
                if mask & 0xff != 0 {
                    s.dbgctrl = value & 3;
                }
                if mask & 0x00ff_0000 != 0 {
                    s.seecfg = value >> 16 & 3;
                }
            }
            _ => {}
        }
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["irq0", "irq1"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().ints.pending();
        u32::from(p & 0xff != 0) | u32::from(p & 0x700 != 0) << 1
    }

    fn outputs(&self) -> &[&'static str] {
        &["secured"]
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        ctx.drive(0, Level::from_bool(self.secured()));
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        let regions = self.regions.lock();
        let [flash, aux, see] = regions.as_ref()?;
        match name {
            "flash" => Some(Arc::clone(flash)),
            "aux" => Some(Arc::clone(aux)),
            "seeprom" => Some(Arc::clone(see)),
            _ => None,
        }
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.machine.lock() = Some(ctx.machine_reset()?);
        // The serial number: a factory constant, drawn once from the seed.
        let mut stream = Stream::new(derive_seed(self.seed, ctx.path()));
        for at in SERIAL {
            let _ = self.arrays.aux.write_at(at, &stream.next_u32().to_le_bytes());
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The arrays and the fuses are non-volatile.
        self.restart(false);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        w.write_u32(s.ctrla)?;
        s.ints.save(w)?;
        w.write_u32(s.addr)?;
        w.write_u32(s.status)?;
        w.write_u32(s.runlock)?;
        w.write_u32(s.dbgctrl)?;
        w.write_u32(s.seecfg)?;
        w.write_bytes(&s.buffer)?;
        w.write_u32(s.pbl[0])?;
        w.write_u32(s.pbl[1])?;
        w.write_u32(s.pbl_section.unwrap_or(u32::MAX))?;
        w.write_bool(s.ssb)?;
        w.write_bool(s.secured)?;
        w.write_bool(s.celck)?;
        w.write_bool(s.see.asees)?;
        w.write_bool(s.see.lock)?;
        w.write_bool(s.see.rlock)?;
        match &s.see.pending {
            Some((page, bytes)) => {
                w.write_u32(*page)?;
                w.write_bytes(bytes)?;
            }
            None => w.write_u32(u32::MAX)?,
        }
        for store in [&self.arrays.flash, &self.arrays.aux] {
            let mut bytes = vec![0u8; store.len() as usize];
            store.read_at(0, &mut bytes).map_err(|_| Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from("the array could not be read for a snapshot"),
            })?;
            w.write_bytes(&bytes)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh();
        s.ctrla = r.read_u32()? & 0xfffc;
        s.ints = Ints::load(r, INT_MASK)?;
        s.addr = r.read_u32()? & 0x00ff_ffff;
        s.status = r.read_u32()? & 0x0f3f;
        s.runlock = r.read_u32()?;
        s.dbgctrl = r.read_u32()? & 3;
        s.seecfg = r.read_u32()? & 3;
        let buffer = r.read_bytes()?;
        if buffer.len() as u64 != PAGE {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from("the snapshot's page buffer is another size"),
            });
        }
        s.buffer = buffer.to_vec();
        s.pbl = [r.read_u32()?, r.read_u32()?];
        s.pbl_section = match r.read_u32()? {
            u32::MAX => None,
            at => Some(at),
        };
        s.ssb = r.read_bool()?;
        s.secured = r.read_bool()?;
        s.celck = r.read_bool()?;
        s.see.asees = r.read_bool()?;
        s.see.lock = r.read_bool()?;
        s.see.rlock = r.read_bool()?;
        s.see.pending = match r.read_u32()? {
            u32::MAX => None,
            page => {
                let bytes = r.read_bytes()?;
                if bytes.len() as u64 != PAGE || u64::from(page) >= SEE_REGS / PAGE {
                    return Err(Error::Config {
                        at: String::from(CLASS_NAME),
                        message: String::from("the snapshot's SmartEEPROM page buffer is malformed"),
                    });
                }
                Some((page, bytes.to_vec()))
            }
        };
        for store in [&self.arrays.flash, &self.arrays.aux] {
            let bytes = r.read_bytes()?;
            if bytes.len() as u64 != store.len() {
                return Err(Error::Config {
                    at: String::from(CLASS_NAME),
                    message: String::from("the snapshot's array is another size"),
                });
            }
            let _ = store.write_at(0, bytes);
        }
        // SBLK and PSZ are the user row's, which the arrays just restored,
        // and the allocation is the active sector's: both derived.
        let w1 = Arrays::word(&self.arrays.aux, USER + 4);
        s.see.sblk = w1 & 0xf;
        s.see.psz = w1 >> 4 & 7;
        self.see_recount(&mut s);
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.nvmctrl` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x NVMCTRL: the page buffer, write/erase/lock commands, BOOTPROT, the security bit, \
              the flash and auxiliary space as `flash` and `aux`, and the SmartEEPROM as `seeprom`",
    properties: &[
        PropertySpec {
            name: "size",
            kind: ValueKind::Size,
            required: true,
            summary: "the main array's size (1M on an ATSAMD51J20A)",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "a media slot whose bytes the flash starts out holding",
        },
        PropertySpec {
            name: "user-image",
            kind: ValueKind::Media,
            required: false,
            summary: "a media slot whose bytes the user row starts out holding (else the factory default)",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed, from which the serial number is derived",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Nvmctrl>> {
    periph::build(props, |r, _| {
        let size = r.require_size("size")?;
        if size == 0 || size % (2 * BLOCK) != 0 || size > 0x0080_0000 {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: format!("a {size}-byte array is not two banks of whole 8 KiB blocks"),
            });
        }
        let image = r.optional_media("image")?.map(crate::core::props::Media::to_bytes);
        let user = r.optional_media("user-image")?.map(crate::core::props::Media::to_bytes);
        let seed = r.or("seed", 1u64)?;
        Nvmctrl::new(size, seed, image.as_deref(), user.as_deref())
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &["irq0", "irq1"])
        .prop(PropSchema::new("size", ValueKind::Size).required())
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("user-image", ValueKind::Media))
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .region("flash")
        .region("aux")
        .region("seeprom")
        .port("secured", PortDir::Out)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn nvm() -> Block<Nvmctrl> {
        build(&Props::new().with("size", 0x10_0000u64)).unwrap()
    }

    fn store(n: &Block<Nvmctrl>, region: &str, at: u64, value: u32) {
        let r = n.region(region).unwrap();
        let c = r.as_container().unwrap();
        periph::io_of(&c.children()[1].region)
            .write(at, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn word(store: &RamStore, at: u64) -> u32 {
        Arrays::word(store, at)
    }

    fn cmd(n: &Block<Nvmctrl>, c: u32) {
        n.poke_n(0x04, 2, KEY << 8 | c);
    }

    fn flags(n: &Block<Nvmctrl>) -> u32 {
        n.peek_n(0x10, 2)
    }

    #[test]
    fn a_page_is_loaded_written_and_erased() {
        let n = nvm();
        let flash = Arc::clone(n.peripheral().flash());
        for i in 0..128u32 {
            store(&n, "flash", 0x4000 + 4 * u64::from(i), 0x1000_0000 | i);
        }
        assert_eq!(word(&flash, 0x4000), 0xffff_ffff, "only buffered so far");
        assert_eq!(n.peek_n(0x12, 2) & LOAD, LOAD);
        assert_eq!(n.peek(0x14), 0x41fc, "ADDR follows the stores");
        cmd(&n, WP);
        assert_eq!(flags(&n) & (DONE | PROGE), DONE);
        assert_eq!(word(&flash, 0x4000), 0x1000_0000);
        assert_eq!(word(&flash, 0x41fc), 0x1000_007f);
        assert_eq!(n.peek_n(0x12, 2) & LOAD, 0, "the buffer is clear again");
        // Programming only clears bits.
        store(&n, "flash", 0x4000, 0x0000_ffff);
        cmd(&n, WQW);
        assert_eq!(word(&flash, 0x4000), 0x1000_0000 & 0x0000_ffff);
        assert_eq!(word(&flash, 0x4004), 0x1000_0001, "the rest of the quad was ones");
        n.poke(0x14, 0x5000);
        cmd(&n, EB);
        assert_eq!(word(&flash, 0x4000), 0xffff_ffff, "the whole 8 KiB block");
        assert_eq!(word(&flash, 0x5ffc), 0xffff_ffff);
    }

    #[test]
    fn pbldata_resets_across_a_64_bit_boundary() {
        let n = nvm();
        // Random access, as §25.6.6.2's second example.
        store(&n, "flash", 8, 1);
        store(&n, "flash", 4, 2);
        store(&n, "flash", 12, 3);
        let buffer = n.peripheral().state.lock().buffer.clone();
        let words: Vec<u32> = (0..4)
            .map(|i| u32::from_le_bytes(buffer[4 * i..4 * i + 4].try_into().unwrap()))
            .collect();
        assert_eq!(words, [0xffff_ffff, 2, 0xffff_ffff, 3]);
    }

    #[test]
    fn automatic_quad_word_mode_writes_on_the_fourth_word() {
        let n = nvm();
        n.poke_n(0x00, 2, 0x0004 | 2 << 4);
        for i in 0..3 {
            store(&n, "flash", 0x100 + 4 * i, 0x55);
        }
        assert_eq!(word(n.peripheral().flash(), 0x100), 0xffff_ffff);
        store(&n, "flash", 0x10c, 0x55);
        assert_eq!(word(n.peripheral().flash(), 0x100), 0x55);
        assert_eq!(word(n.peripheral().flash(), 0x10c), 0x55);
    }

    #[test]
    fn locked_regions_and_the_bootloader_section_refuse() {
        let n = nvm();
        n.poke(0x14, 0x8000);
        cmd(&n, LR);
        assert_eq!(n.peek(0x18), !(1 << 1), "region 1 of 32 KiB");
        cmd(&n, EB);
        assert_eq!(flags(&n) & (LOCKE | PROGE), LOCKE | PROGE);
        n.poke_n(0x10, 2, 0xffff);
        cmd(&n, UR);
        cmd(&n, EB);
        assert_eq!(flags(&n) & LOCKE, 0);
        // BOOTPROT = 13 in the user row protects 16 KiB, after a reset.
        n.poke(0x14, AUX_BASE + USER as u32);
        cmd(&n, EP);
        let w0 = USER_DEFAULT[0] & !(0xf << 26) | 13 << 26;
        store(&n, "aux", USER, w0);
        store(&n, "aux", USER + 4, USER_DEFAULT[1]);
        store(&n, "aux", USER + 8, USER_DEFAULT[2]);
        store(&n, "aux", USER + 12, USER_DEFAULT[3]);
        cmd(&n, WQW);
        assert_eq!(word(n.peripheral().aux(), USER), w0);
        n.reset(ResetKind::Warm);
        assert_eq!(n.peek_n(0x12, 2) >> 8 & 0xf, 13);
        n.poke(0x14, 0x2000);
        cmd(&n, EB);
        assert_eq!(flags(&n) & LOCKE, LOCKE);
        n.poke_n(0x10, 2, 0xffff);
        cmd(&n, SBPDIS);
        cmd(&n, EB);
        assert_eq!(flags(&n) & LOCKE, 0);
    }

    #[test]
    fn the_security_bit_takes_effect_at_reset_and_survives_it() {
        let n = nvm();
        cmd(&n, SSB);
        assert!(!n.peripheral().secured());
        n.reset(ResetKind::Warm);
        assert!(n.peripheral().secured());
        n.reset(ResetKind::Cold);
        assert!(n.peripheral().secured(), "a fuse");
    }

    #[test]
    fn a_bad_key_or_an_unknown_command_is_a_programming_error() {
        let n = nvm();
        n.poke_n(0x04, 2, 0x5a00 | WP);
        assert_eq!(flags(&n) & PROGE, PROGE);
        n.poke_n(0x10, 2, 0xffff);
        cmd(&n, 0x2f);
        assert_eq!(flags(&n) & (PROGE | DONE), PROGE | DONE);
    }

    #[test]
    fn the_calibration_area_and_user_row_hold_the_factory_defaults() {
        let n = nvm();
        let aux = n.peripheral().aux();
        let sw1 = word(aux, 0x84);
        assert_eq!(sw1 & 0x1f, 0x09, "USB TRANSN");
        assert_eq!(sw1 >> 5 & 0x1f, 0x19, "USB TRANSP");
        assert_eq!(sw1 >> 10 & 7, 6, "USB TRIM");
        assert_eq!(word(aux, USER) >> 26 & 0xf, 0xf, "BOOTPROT");
        assert_eq!(word(aux, USER + 8), u32::MAX, "NVM LOCKS");
        assert_eq!(n.peek_n(0x12, 2) & (READY | AFIRST), READY | AFIRST);
        assert_eq!(n.peek(0x08), 1 << 31 | 6 << 16 | 2048);
    }

    #[test]
    fn a_snapshot_round_trips_the_arrays() {
        let a = nvm();
        store(&a, "flash", 0x10, 0);
        cmd(&a, WQW);
        store(&a, "flash", 0x200, 0x1234);
        let b = nvm();
        periph::round_trip(&a, &b);
        assert_eq!(word(b.peripheral().flash(), 0x10), 0);
        assert_eq!(b.peek_n(0x12, 2) & LOAD, LOAD);
    }

    /// A 1 MiB part with the SmartEEPROM configured in the user row as
    /// `SBLK` blocks per sector of `4 << psz`-byte pages, after a reset.
    fn see_nvm(sblk: u32, psz: u32) -> Block<Nvmctrl> {
        let n = nvm();
        let w1 = USER_DEFAULT[1] & !0x7f | psz << 4 | sblk;
        n.peripheral().aux().write_at(USER + 4, &w1.to_le_bytes()).unwrap();
        n.reset(ResetKind::Cold);
        n
    }

    fn see_write(n: &Block<Nvmctrl>, at: u64, bytes: &[u8]) -> MemResult {
        periph::io_of(&n.region("seeprom").unwrap()).write(at, bytes, MemAttrs::DEFAULT)
    }

    fn see_read(n: &Block<Nvmctrl>, at: u64, attrs: MemAttrs) -> MemResult<u32> {
        let mut b = [0u8; 4];
        periph::io_of(&n.region("seeprom").unwrap()).read(at, &mut b, attrs)?;
        Ok(u32::from_le_bytes(b))
    }

    /// Sector 0 of an `SBLK` = 1 SmartEEPROM on a 1 MiB part.
    const SEES0: u64 = 0x10_0000 - 2 * BLOCK;

    #[test]
    fn the_smarteeprom_reads_back_what_was_written_and_keeps_it() {
        let n = see_nvm(1, 3);
        assert_eq!(n.peek(0x2c), 1 << 8 | 3 << 16, "SEESTAT: SBLK and PSZ");
        assert_eq!(see_read(&n, 0x10, MemAttrs::DEFAULT), Ok(u32::MAX), "erased");
        see_write(&n, 0x10, &0x1234_5678u32.to_le_bytes()).unwrap();
        see_write(&n, 0x15, &[0xab]).unwrap();
        assert_eq!(see_read(&n, 0x10, MemAttrs::DEFAULT), Ok(0x1234_5678));
        assert_eq!(see_read(&n, 0x14, MemAttrs::DEFAULT), Ok(0xffff_abff));
        assert_eq!(flags(&n) & SEEWRC, SEEWRC);
        // Unbuffered: the sector holds it at once, and keeps it through a
        // reset; a 1 changed back from 0 is no harder than any other write.
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x10), 0x1234_5678);
        see_write(&n, 0x10, &u32::MAX.to_le_bytes()).unwrap();
        n.reset(ResetKind::Warm);
        assert_eq!(see_read(&n, 0x10, MemAttrs::DEFAULT), Ok(u32::MAX));
        assert_eq!(see_read(&n, 0x14, MemAttrs::DEFAULT), Ok(0xffff_abff));
        // 4 KiB of data (Table 25-6, SBLK 1, PSZ 32): past it is a fault.
        assert!(see_read(&n, 0xffc, MemAttrs::DEFAULT).is_ok());
        assert_eq!(see_read(&n, 0x1000, MemAttrs::DEFAULT), Err(BusError::Unassigned));
        assert_eq!(see_write(&n, 0x1000, &[0]), Err(BusError::Unassigned));
        // Unconfigured, there is no data at all.
        let off = nvm();
        assert_eq!(see_read(&off, 0, MemAttrs::DEFAULT), Err(BusError::Unassigned));
    }

    #[test]
    fn buffered_mode_holds_a_page_until_a_flush_or_another_page() {
        let n = see_nvm(1, 7);
        n.poke_n(0x2a, 1, 1);
        see_write(&n, 0x20, &0x55u32.to_le_bytes()).unwrap();
        assert_eq!(see_read(&n, 0x20, MemAttrs::DEFAULT), Ok(0x55));
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x20), u32::MAX, "only buffered");
        assert_eq!(n.peek(0x2c) & 2, 2, "SEESTAT.LOAD");
        // A debugger's read sees the data and flushes nothing.
        assert_eq!(see_read(&n, 0x20, MemAttrs::DEBUG), Ok(0x55));
        assert_eq!(n.peek(0x2c) & 2, 2);
        // A store into the next NVM page writes the first one out.
        see_write(&n, 0x200, &0x66u32.to_le_bytes()).unwrap();
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x20), 0x55);
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x200), u32::MAX);
        cmd(&n, SEEFLUSH);
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x200), 0x66);
        assert_eq!(n.peek(0x2c) & 2, 0);
        // A reset loses what the buffer held.
        see_write(&n, 0x24, &0x77u32.to_le_bytes()).unwrap();
        n.reset(ResetKind::Warm);
        assert_eq!(see_read(&n, 0x24, MemAttrs::DEFAULT), Ok(u32::MAX));
    }

    #[test]
    fn the_locks_refuse_writes_and_the_data_lock_is_a_fuse() {
        let n = see_nvm(1, 3);
        cmd(&n, LSEE);
        assert_eq!(n.peek(0x2c) & 8, 8);
        assert_eq!(see_write(&n, 0, &[1]), Err(BusError::Protected));
        assert_eq!(see_read(&n, 0, MemAttrs::DEFAULT), Ok(u32::MAX), "discarded");
        n.reset(ResetKind::Warm);
        assert_eq!(n.peek(0x2c) & 8, 8, "SEESTAT.LOCK is non-volatile");
        cmd(&n, USEE);
        assert!(see_write(&n, 0, &[1]).is_ok());
        cmd(&n, LSEER);
        assert_eq!(n.peek(0x2c) & 0x10, 0x10);
        assert_eq!(see_write(&n, SEE_REGS, &[1]), Err(BusError::Protected));
        assert!(see_write(&n, 0, &[2]).is_ok(), "RLOCK leaves the data alone");
        n.reset(ResetKind::Warm);
        assert_eq!(n.peek(0x2c) & 0x10, 0, "RLOCK is volatile");
        assert!(see_write(&n, SEE_REGS, &[1]).is_ok());
        assert_eq!(see_write(&n, SEE_REGS + SEE_REGS_BYTES, &[1]), Err(BusError::Unassigned));
    }

    #[test]
    fn a_full_sector_reallocates_or_with_aprdis_overflows() {
        // SBLK 1, 512-byte pages: eight virtual pages, eleven SEEPs.
        let n = see_nvm(1, 7);
        see_write(&n, 0x400, &[0x42]).unwrap();
        for i in 0..10u8 {
            // Each write sets bits the last one cleared, so takes a new SEEP.
            see_write(&n, 0, &[if i % 2 == 0 { 0x0f } else { 0xf0 }]).unwrap();
        }
        assert_eq!(n.peek(0x2c) & 1, 1, "the eleventh SEEP moved it to sector 1");
        assert_eq!(see_read(&n, 0x400, MemAttrs::DEFAULT), Ok(0xffff_ff42));
        assert_eq!(see_read(&n, 0, MemAttrs::DEFAULT), Ok(0xffff_fff0));
        assert_eq!(word(n.peripheral().flash(), SEES0 + BLOCK + 0x400), 0xffff_ff42);
        assert_eq!(word(n.peripheral().flash(), SEES0 + 0x400), u32::MAX, "sector 0 erased");
        // Clearing bits on a page that has a SEEP is free.
        let used = n.peripheral().state.lock().see.used;
        see_write(&n, 0x400, &[0x40]).unwrap();
        assert_eq!(n.peripheral().state.lock().see.used, used);

        let m = see_nvm(1, 7);
        m.poke_n(0x2a, 1, 2);
        for i in 0..11u8 {
            see_write(&m, 0, &[if i % 2 == 0 { 0x0f } else { 0xf0 }]).unwrap();
        }
        assert_eq!(flags(&m) & (SEESFULL | SEESOVF), SEESFULL);
        assert_eq!(m.peek(0x2c) & 1, 0, "no automatic reallocation");
        see_write(&m, 0, &[0xf0]).unwrap();
        assert_eq!(flags(&m) & SEESOVF, SEESOVF);
        assert_eq!(see_read(&m, 0, MemAttrs::DEFAULT), Ok(0xffff_ff0f), "lost");
        cmd(&m, SEERALOC);
        assert_eq!(m.peek(0x2c) & 1, 1);
        see_write(&m, 0, &[0xf0]).unwrap();
        assert_eq!(see_read(&m, 0, MemAttrs::DEFAULT), Ok(0xffff_fff0));
    }

    #[test]
    fn the_raw_sectors_are_out_of_reach_of_commands_and_stores() {
        let n = see_nvm(1, 3);
        n.poke(0x14, SEES0 as u32);
        cmd(&n, EB);
        assert_eq!(flags(&n) & (DONE | ADDRE), DONE | ADDRE);
        let r = n.region("flash").unwrap();
        let c = r.as_container().unwrap();
        let program = periph::io_of(&c.children()[1].region);
        assert_eq!(
            program.write(SEES0, &[0; 4], MemAttrs::DEFAULT),
            Err(BusError::Protected)
        );
        assert!(program.write(SEES0 - 4, &[0; 4], MemAttrs::DEFAULT).is_ok());
    }

    #[test]
    fn the_active_sector_is_found_in_a_flash_image() {
        let n = see_nvm(1, 3);
        let flash = n.peripheral().flash();
        flash.write_at(SEES0 + BLOCK, &0xa5u32.to_le_bytes()).unwrap();
        n.peripheral().find_active_sector();
        assert_eq!(n.peek(0x2c) & 1, 1);
        assert_eq!(see_read(&n, 0, MemAttrs::DEFAULT), Ok(0xa5));
    }

    #[test]
    fn a_snapshot_round_trips_the_smarteeprom() {
        let a = see_nvm(1, 7);
        a.poke_n(0x2a, 1, 1);
        see_write(&a, 0x30, &7u32.to_le_bytes()).unwrap();
        cmd(&a, ASEES1);
        cmd(&a, LSEER);
        let b = nvm();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x2c), a.peek(0x2c));
        assert_eq!(b.peek(0x2c) & 0x13, 0x13, "ASEES, LOAD and RLOCK");
        cmd(&b, ASEES0);
        assert_eq!(see_read(&b, 0x30, MemAttrs::DEFAULT), Ok(7), "from the page buffer");
    }
}
