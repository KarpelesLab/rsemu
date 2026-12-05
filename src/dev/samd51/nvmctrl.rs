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
//! The device publishes two regions besides its registers: `flash`, the
//! main array (1 MiB on a J20A, mapped at zero), and `aux`, the 32 KiB
//! auxiliary space at `0x00800000` (§25.6.2): the calibration page (CB) at
//! `+0x0000` with the software calibration area at `+0x80` (§9.5), the
//! **user row** at `+0x4000` (§9.4), and the factory signature pages at
//! `+0x6000`, which hold the 128-bit serial number (§9.6: words at
//! `0x008061fc`, `0x00806010`, `0x00806014`, `0x00806018`). Each region is a
//! RAM store that answers reads and fetches, overlapped by a write-only
//! handler that applies the controller's rules — the shape `nrf.nvmc` and
//! `st.flash` use.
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
//! by each command, including the automatic writes. The SmartEEPROM
//! commands complete and do nothing; the SmartEEPROM itself and the ECC are
//! not modelled.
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
use crate::core::error::{Error, Result};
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
const STATE_VERSION: u32 = 1;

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

// INTFLAG.
const DONE: u32 = 1 << 0;
const ADDRE: u32 = 1 << 1;
const PROGE: u32 = 1 << 2;
const LOCKE: u32 = 1 << 3;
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
    Elsewhere,
}

/// A SAM D5x NVMCTRL with its arrays.
#[derive(Debug)]
pub struct Nvmctrl {
    arrays: Arc<Arrays>,
    seed: u64,
    state: Mutex<State>,
    machine: Mutex<Option<Arc<MachineReset>>>,
    /// The `flash` and `aux` regions, built by [`Peripheral::attached`]
    /// once there is a shared half for their write handlers to reach.
    regions: Mutex<Option<(RegionRef, RegionRef)>>,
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

    /// Load `BOOTPROT` and `RUNLOCK` from the user row, and put the
    /// security bit into effect: the start-up sequence.
    fn startup(&self) {
        let w0 = Arrays::word(&self.arrays.aux, USER);
        let locks = Arrays::word(&self.arrays.aux, USER + 8);
        let mut s = self.state.lock();
        s.status = s.status & !(0xf << 8) | (w0 >> 26 & 0xf) << 8;
        s.runlock = locks;
        s.secured = s.ssb;
    }

    fn space(&self, addr: u32) -> Space {
        let a = u64::from(addr);
        if a < self.arrays.flash.len() {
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
        let wmode = {
            let mut s = self.state.lock();
            s.load(addr, value);
            s.ctrla >> 4 & 3
        };
        let user = matches!(self.space(addr), Space::User(_));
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
            let space = self.space(addr);
            let mut flags = DONE;
            match cmd {
                EP => match space {
                    Space::User(_) => Arrays::fill(&self.arrays.aux, USER, PAGE, 0xff),
                    Space::Main(_) => flags |= PROGE,
                    Space::Elsewhere => flags |= ADDRE,
                },
                EB => match space {
                    Space::Main(a) if self.locked(&s, a) => flags |= LOCKE | PROGE,
                    Space::Main(a) => Arrays::fill(&self.arrays.flash, a - a % BLOCK, BLOCK, 0xff),
                    Space::User(_) => flags |= PROGE,
                    Space::Elsewhere => flags |= ADDRE,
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
                        Space::Elsewhere => flags |= ADDRE,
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
                // The SmartEEPROM commands: accepted, and nothing to do.
                0x30..=0x37 => {}
                _ => flags |= PROGE,
            }
            s.ints.flag |= flags;
        }
        if startup {
            {
                let mut s = self.state.lock();
                let kept = (s.ssb, s.celck, s.status & AFIRST);
                *s = State::fresh();
                s.ssb = kept.0;
                s.celck = kept.1;
                s.status = s.status & !AFIRST | kept.2;
                s.ints.flag |= DONE;
            }
            self.startup();
        }
        if reset_machine {
            let half = self.arrays.flash.len() / 2;
            let mut a = vec![0u8; half as usize];
            let mut b = vec![0u8; half as usize];
            let _ = self.arrays.flash.read_at(0, &mut a);
            let _ = self.arrays.flash.read_at(half, &mut b);
            let _ = self.arrays.flash.write_at(0, &b);
            let _ = self.arrays.flash.write_at(half, &a);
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

    fn attached(&self, shared: &Arc<periph::Shared<Self>>) {
        let program = |aux| Program {
            nvm: Arc::downgrade(shared),
            aux,
        };
        *self.regions.lock() = Some((
            split("flash", &self.arrays.flash, program(false)),
            split("aux", &self.arrays.aux, program(true)),
        ));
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
        let (flash, aux) = regions.as_ref()?;
        match name {
            "flash" => Some(Arc::clone(flash)),
            "aux" => Some(Arc::clone(aux)),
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
        // The arrays and the security fuse are non-volatile.
        {
            let mut s = self.state.lock();
            let kept = (s.ssb, s.status & AFIRST);
            *s = State::fresh();
            s.ssb = kept.0;
            s.status = s.status & !AFIRST | kept.1;
        }
        self.startup();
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
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.nvmctrl` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x NVMCTRL: the page buffer, write/erase/lock commands, BOOTPROT, the security bit, \
              and the flash and auxiliary space as `flash` and `aux`",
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
}
