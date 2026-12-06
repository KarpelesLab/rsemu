//! The SAM D5x quad SPI interface (`samd51.qspi`; DS60001507N §37).
//!
//! A host on a [`bus::spi`](crate::bus::spi) bus (`spi`, at chip select
//! `cs`), in either of the modes `CTRLB.MODE` picks.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `LASTXFER` (24) |
//! | `0x04` | `CTRLB`: `MODE`, `LOOPEN`, `WDRBT`, `SMEMREG`, `CSMODE`, `DATALEN`, `DLYBCT`, `DLYCS` |
//! | `0x08` | `BAUD`: `CPOL`, `CPHA`, `BAUD`, `DLYBS` |
//! | `0x0c`, `0x10` | `RXDATA`, `TXDATA` |
//! | `0x14`…`0x1c` | `INTENCLR`, `INTENSET`, `INTFLAG`: `RXC`, `DRE`, `TXC`, `ERROR`, `CSRISE`, `INSTREND` |
//! | `0x20` | `STATUS`: `ENABLE`, `CSSTATUS` (9, set while the chip select is *not* asserted) |
//! | `0x30`…`0x38` | `INSTRADDR`, `INSTRCTRL` (`INSTR`, `OPTCODE`), `INSTRFRAME` |
//! | `0x40`, `0x44` | `SCRAMBCTRL` (`ENABLE`, `RANDOMDIS`), `SCRAMBKEY` (write-only) |
//!
//! # SPI mode (§37.6.7)
//!
//! A write of `TXDATA` loads the shifter if it is idle — asserting the chip
//! select first — and sets `DRE`; a word written while one is shifting waits
//! in `TXDATA`. A word takes `DATALEN + 8` bits of `BAUD + 1` ticks of the
//! object's clock (`CLK_QSPI_AHB`), plus `DLYBS` after the chip select falls
//! (half a bit when it is zero) and `DLYBCT × 32` after it. At its end the
//! word that came back lands in `RXDATA` with `RXC` (`ERROR` if the last one
//! was never read); then either the next word starts, or `TXC` sets and
//! `CSMODE` decides the chip select: `NORELOAD` raises it because nothing was
//! reloaded in time, `LASTXFER` once `CTRLA.LASTXFER` has been written, and
//! `SYSTEMATICALLY` after every word, between back-to-back words too. Each
//! rise sets `CSRISE`. `WDRBT` holds the next word until `RXDATA` is read.
//! `LOOPEN` returns the word sent. The time is real because `NORELOAD` is
//! defined by it: a firmware that reloads `TXDATA` within the word keeps the
//! chip select low, one that waits for `TXC` does not.
//!
//! # Serial memory mode (§37.6.8)
//!
//! The 16 MiB window at `0x04000000` (region `mem`) is the serial memory.
//! `INSTRFRAME` describes the frame: an instruction (`INSTREN`), an address
//! of 24 or 32 bits (`ADDREN`, `ADDRLEN`), an option code of 1, 2, 4 or 8
//! bits (`OPTCODEEN`, `OPTCODELEN`), `DUMMYLEN` dummy cycles, and data
//! (`DATAEN`), each phase on the lines `WIDTH` gives it (Table 37-3).
//!
//! * Without data, writing `INSTRFRAME` sends the frame — the address from
//!   `INSTRADDR` — raises the chip select and sets `INSTREND` and `CSRISE`.
//! * With data, the first access to the window sends the header with the
//!   access's own address and moves the access's bytes; `TFRTYPE` 0
//!   (`READ`) and 2 (`WRITE`) then move each later access's bytes in the same
//!   frame whatever its address, as the DS says. `TFRTYPE` 1
//!   (`READMEMORY`) starts a new frame whenever an access is not at the next
//!   address, so the window reads as the memory; with `CRMODE` every frame
//!   after the first leaves the instruction out. `TFRTYPE` 3
//!   (`WRITEMEMORY`) is `WRITE` with scrambling. `CTRLA.LASTXFER` ends the
//!   frame: chip select up, `INSTREND`, `CSRISE`.
//! * With `SMEMREG` the data goes through the registers instead: writing
//!   `INSTRFRAME` sends the header with `INSTRADDR` and, for a read, clocks
//!   the first byte into `RXDATA`; each read of `RXDATA` clocks the next, each
//!   write of `TXDATA` sends one.
//!
//! The bus moves bytes, so the option code and the dummy cycles go out as
//! whole bytes: `OPTCODELEN` bits plus `DUMMYLEN` cycles on the
//! address/option lines, rounded up to a byte — two mode clocks and four
//! dummy clocks of a quad `EBh` are three bytes, eight dummy clocks of a
//! single-line `0Bh` or `6Bh` one, which is how `flash.spinor` counts them.
//! A memory-window access is a bus access the CPU waits for, so it takes no
//! modelled time; `DDREN` changes nothing but the record.
//!
//! **Scrambling** (§37.6.9): the DS gives no algorithm — only that it keys
//! on `SCRAMBKEY`, plus a per-device value unless `RANDOMDIS` — so with
//! `SCRAMBCTRL.ENABLE` the data of `READMEMORY` and `WRITEMEMORY` frames is
//! XORed with a keystream of this model's own, a function of the key, the
//! byte's address and (without `RANDOMDIS`) the `seed` property. A memory
//! written through the window reads back through it; the bytes on the wire
//! are not what a part would have put there.
//!
//! A debugger's read of the window takes the bytes from the part's array
//! (`SpiSlave::memory`) with no frame, or reads zero from a part that has
//! none; a debugger's read of `RXDATA` clocks nothing.
//!
//! The DMA requests are `dma-rx` (`RXC`) and `dma-tx` (`DRE`), wired to
//! triggers `QSPI_DMAC_ID_RX`/`TX` (83, 84).
//!
//! Sources: the DS chapter above; register offsets, bit positions and reset
//! values from the SAMD51 DFP's `component/qspi.h`, the trigger numbers from
//! `instance/qspi.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence, and no vendor driver, was consulted.

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::spi::{self, ChipSelect, Lines, SpiBus};
use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.qspi";
const STATE_VERSION: u32 = 1;

/// The serial memory window, `0x04000000`–`0x04ffffff`.
pub const WINDOW_BYTES: u64 = 0x0100_0000;

// CTRLA.
const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const LASTXFER: u32 = 1 << 24;

// CTRLB.
const MODE_MEMORY: u32 = 1 << 0;
const LOOPEN: u32 = 1 << 1;
const WDRBT: u32 = 1 << 2;
const SMEMREG: u32 = 1 << 3;
const CTRLB_MASK: u32 = 0xffff_0f3f;
const BAUD_MASK: u32 = 0x00ff_ff03;

// INTFLAG.
const RXC: u32 = 1 << 0;
const DRE: u32 = 1 << 1;
const TXC: u32 = 1 << 2;
const ERROR: u32 = 1 << 3;
const CSRISE: u32 = 1 << 8;
const INSTREND: u32 = 1 << 10;
const INT_VALID: u32 = RXC | DRE | TXC | ERROR | CSRISE | INSTREND;

// STATUS.
const ST_ENABLE: u32 = 1 << 1;
const ST_CSSTATUS: u32 = 1 << 9;

// INSTRFRAME.
const INSTREN: u32 = 1 << 4;
const ADDREN: u32 = 1 << 5;
const OPTCODEEN: u32 = 1 << 6;
const DATAEN: u32 = 1 << 7;
const ADDRLEN: u32 = 1 << 10;
const CRMODE: u32 = 1 << 14;
const INSTRCTRL_MASK: u32 = 0x00ff_00ff;
const INSTRFRAME_MASK: u32 = 0x001f_f7f7;

// TFRTYPE.
const TFR_READMEMORY: u32 = 1;
const TFR_WRITEMEMORY: u32 = 3;

/// What the shifter is doing in SPI mode: the word that came back, and the
/// tick its last bit lands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Shift {
    rx: u16,
    end: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    enabled: bool,
    ctrlb: u32,
    baud: u32,
    rxdata: u32,
    ints: Ints,
    instraddr: u32,
    instrctrl: u32,
    instrframe: u32,
    scrambctrl: u32,
    scrambkey: u32,
    /// The chip select is asserted.
    cs: bool,
    /// SPI mode: `LASTXFER` written, waiting for the shifter to empty.
    lastxfer: bool,
    /// SPI mode: the word in `TXDATA`, not yet in the shifter.
    hold: Option<u16>,
    shift: Option<Shift>,
    /// Memory mode: a frame is in its data phase.
    open: bool,
    /// Memory mode: the address the next sequential access would have.
    next: u32,
    /// Memory mode: a `CRMODE` frame has been sent since `INSTRFRAME` was
    /// written, so later ones leave the instruction out.
    crm: bool,
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            enabled: false,
            ctrlb: 0,
            baud: 0,
            rxdata: 0,
            ints: Ints::default(),
            instraddr: 0,
            instrctrl: 0,
            instrframe: 0,
            scrambctrl: 0,
            scrambkey: 0,
            cs: false,
            lastxfer: false,
            hold: None,
            shift: None,
            open: false,
            next: 0,
            crm: false,
            tick,
        }
    }

    fn memory(&self) -> bool {
        self.ctrlb & MODE_MEMORY != 0
    }

    fn tfrtype(&self) -> u32 {
        self.instrframe >> 12 & 3
    }

    fn reads(&self) -> bool {
        self.tfrtype() <= TFR_READMEMORY
    }

    /// The lines of the instruction, the address/option and the data
    /// phases (Table 37-3).
    fn widths(&self) -> (Lines, Lines, Lines) {
        let (s, d, q) = (Lines::SINGLE, Lines::DUAL, Lines::QUAD);
        match self.instrframe & 7 {
            1 => (s, s, d),
            2 => (s, s, q),
            3 => (s, d, d),
            4 => (s, q, q),
            5 => (d, d, d),
            6 => (q, q, q),
            _ => (s, s, s),
        }
    }

    /// The data bits of an SPI-mode word.
    fn datalen(&self) -> u32 {
        (self.ctrlb >> 8 & 0xf).min(8) + 8
    }

    /// The ticks one SPI-mode word takes, the delay before the clock if the
    /// chip select has just fallen.
    fn word_ticks(&self, first: bool) -> u64 {
        let per_bit = u64::from(self.baud >> 8 & 0xff) + 1;
        let mut t = u64::from(self.datalen()) * per_bit;
        if first {
            let dlybs = u64::from(self.baud >> 16 & 0xff);
            t += if dlybs == 0 { per_bit.div_ceil(2) } else { dlybs };
        }
        t + 32 * u64::from(self.ctrlb >> 16 & 0xff)
    }

    fn scrambling(&self) -> bool {
        self.scrambctrl & 1 != 0
            && matches!(self.tfrtype(), TFR_READMEMORY | TFR_WRITEMEMORY)
    }

    /// The DMA requests: `(rx, tx)`.
    fn dma(&self) -> (bool, bool) {
        let regs = !self.memory() || self.ctrlb & SMEMREG != 0;
        let f = self.ints.flag;
        (
            self.enabled && regs && f & RXC != 0,
            self.enabled && regs && f & DRE != 0,
        )
    }
}

/// One step of an SPI-mode transfer, decided under the state lock and done
/// on the bus after it is released.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Idle,
    Rise,
    Load { word: u16, reselect: bool },
}

/// A SAM D5x QSPI.
#[derive(Debug)]
pub struct Qspi {
    spi: Option<(Arc<SpiBus>, ChipSelect)>,
    /// The per-device value scrambling mixes in without `RANDOMDIS`.
    device_key: u64,
    state: Mutex<State>,
    driven: Mutex<(bool, bool)>,
}

/// SplitMix64's finaliser: the mixing step of the scrambling keystream.
const fn mix(mut x: u64) -> u64 {
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

impl Qspi {
    fn select(&self, on: bool) {
        if let Some((bus, cs)) = &self.spi {
            bus.select(on.then_some(*cs));
        }
    }

    fn xfer(&self, byte: u8, lines: Lines) -> u8 {
        match &self.spi {
            Some((bus, _)) => bus.transfer_wide(u32::from(byte), lines) as u8,
            None => 0xff,
        }
    }

    /// The keystream byte for the memory byte at `addr`.
    fn keystream(&self, s: &State, addr: u32) -> u8 {
        let salt = if s.scrambctrl & 2 != 0 { 0 } else { self.device_key };
        let word = mix((u64::from(s.scrambkey) << 32 | u64::from(addr & !3)) ^ salt);
        (word >> (8 * (addr & 3))) as u8
    }

    /// The bytes of a frame's header — instruction, address, option and
    /// dummy — with the lines each goes out on.
    fn header(s: &State, addr: u32, instruction: bool) -> Vec<(u8, Lines)> {
        let (il, al, _) = s.widths();
        let f = s.instrframe;
        let mut out = Vec::new();
        if f & INSTREN != 0 && instruction {
            out.push((s.instrctrl as u8, il));
        }
        if f & ADDREN != 0 {
            let n = if f & ADDRLEN != 0 { 4 } else { 3 };
            for i in (0..n).rev() {
                out.push(((addr >> (8 * i)) as u8, al));
            }
        }
        let optbits = if f & OPTCODEEN != 0 { 1u32 << (f >> 8 & 3) } else { 0 };
        let bits = optbits + (f >> 16 & 0x1f) * u32::from(al.count());
        for i in 0..bits.div_ceil(8) {
            let byte = if i == 0 && optbits != 0 {
                let code = s.instrctrl >> 16 & 0xff;
                // The option code's bits lead; what is left of the byte is
                // dummy, which the host does not drive.
                ((code << (8 - optbits)) | ((1 << (8 - optbits)) - 1)) as u8
            } else {
                0xff
            };
            out.push((byte, al));
        }
        out
    }

    fn send(&self, bytes: &[(u8, Lines)]) {
        for &(b, lines) in bytes {
            self.xfer(b, lines);
        }
    }

    /// Raise the chip select of a memory-mode frame that is open.
    fn close_frame(&self, flags: u32) {
        let was = {
            let mut s = self.state.lock();
            let was = s.cs;
            s.cs = false;
            s.open = false;
            s.ints.flag |= flags | if was { CSRISE } else { 0 };
            was
        };
        if was {
            self.select(false);
        }
    }

    /// Open a memory-mode frame at `addr`: chip select down, the header out.
    fn open_frame(&self, addr: u32) {
        let header = {
            let mut s = self.state.lock();
            let crm = s.instrframe & CRMODE != 0 && s.tfrtype() == TFR_READMEMORY;
            let header = Self::header(&s, addr, !(crm && s.crm));
            s.crm |= crm;
            s.cs = true;
            s.open = true;
            s.next = addr;
            header
        };
        self.select(true);
        self.send(&header);
    }

    /// A data access of `len` bytes at `addr` in the window; the bytes read,
    /// little-endian, for a read.
    fn window_access(&self, addr: u32, len: usize, write: Option<u32>) -> u32 {
        let (go, open, sequential) = {
            let s = self.state.lock();
            let go = s.enabled
                && s.memory()
                && s.ctrlb & SMEMREG == 0
                && s.instrframe & DATAEN != 0
                && s.reads() == write.is_none();
            (go, s.open, s.next == addr)
        };
        if !go {
            return 0;
        }
        let memory = self.state.lock().tfrtype() == TFR_READMEMORY;
        if memory && open && !sequential {
            self.close_frame(0);
            self.open_frame(addr);
        } else if !open {
            self.open_frame(addr);
        }
        let (dl, scramble, base) = {
            let s = self.state.lock();
            (s.widths().2, s.scrambling(), s.next)
        };
        let mut v = 0u32;
        for i in 0..len {
            let at = base.wrapping_add(i as u32);
            let ks = if scramble {
                self.keystream(&self.state.lock(), at)
            } else {
                0
            };
            match write {
                Some(w) => {
                    self.xfer((w >> (8 * i)) as u8 ^ ks, dl);
                }
                None => v |= u32::from(self.xfer(0xff, dl) ^ ks) << (8 * i),
            }
        }
        self.state.lock().next = base.wrapping_add(len as u32);
        v
    }

    /// A debugger's look at the window: the part's array, unscrambled, or
    /// zero.
    fn window_peek(&self, addr: u32, len: usize) -> u32 {
        let Some(array) = self.spi.as_ref().and_then(|(bus, cs)| bus.slave(*cs)?.memory()) else {
            return 0;
        };
        let s = self.state.lock().clone();
        let size = array.store.len();
        let mut v = 0u32;
        for i in 0..len {
            let at = addr.wrapping_add(i as u32);
            let mut b = [0u8; 1];
            if size == 0 || array.store.read_at(u64::from(at) % size, &mut b).is_err() {
                return 0;
            }
            let ks = if s.scrambling() { self.keystream(&s, at) } else { 0 };
            v |= u32::from(b[0] ^ ks) << (8 * i);
        }
        v
    }

    /// A write of `INSTRFRAME` in serial memory mode.
    fn instrframe_written(&self) {
        let (open, f, smemreg, addr) = {
            let mut s = self.state.lock();
            s.crm = false;
            (s.open || s.cs, s.instrframe, s.ctrlb & SMEMREG != 0, s.instraddr)
        };
        if open {
            self.close_frame(0);
        }
        if f & DATAEN == 0 {
            self.open_frame(addr);
            self.close_frame(INSTREND);
        } else if smemreg {
            self.open_frame(addr);
            self.clock_rx();
        }
    }

    /// `SMEMREG`: clock one byte of a read frame into `RXDATA`.
    fn clock_rx(&self) {
        let (go, dl) = {
            let s = self.state.lock();
            (s.open && s.reads(), s.widths().2)
        };
        if go {
            let b = self.xfer(0xff, dl);
            let mut s = self.state.lock();
            s.rxdata = u32::from(b);
            s.ints.flag |= RXC;
        }
    }

    /// What the SPI-mode shifter should do next.
    fn decide(s: &mut State) -> Step {
        if s.memory() || s.shift.is_some() {
            return Step::Idle;
        }
        if let Some(word) = s.hold
            && s.enabled
            && !(s.ctrlb & WDRBT != 0 && s.ints.flag & RXC != 0)
        {
            s.hold = None;
            s.ints.flag |= DRE;
            let reselect = s.cs && s.ctrlb >> 4 & 3 == 2;
            return Step::Load { word, reselect };
        }
        if s.cs && s.hold.is_none() {
            let rise = match s.ctrlb >> 4 & 3 {
                1 => s.lastxfer,
                _ => true,
            };
            if rise {
                s.lastxfer = false;
                s.cs = false;
                s.ints.flag |= CSRISE;
                return Step::Rise;
            }
        }
        Step::Idle
    }

    /// Run the SPI-mode shifter as far as it goes without time passing.
    fn pump(&self) {
        loop {
            let step = Self::decide(&mut self.state.lock());
            match step {
                Step::Idle => return,
                Step::Rise => self.select(false),
                Step::Load { word, reselect } => {
                    let first = {
                        let s = self.state.lock();
                        !s.cs || reselect
                    };
                    if reselect {
                        self.select(false);
                        self.state.lock().ints.flag |= CSRISE;
                    }
                    if first {
                        self.select(true);
                    }
                    let rx = match &self.spi {
                        Some((bus, _)) => bus.transfer(u32::from(word)) as u16,
                        None => 0xffff,
                    };
                    let mut s = self.state.lock();
                    s.cs = true;
                    let rx = if s.ctrlb & LOOPEN != 0 { word } else { rx };
                    let mask = ((1u32 << s.datalen()) - 1) as u16;
                    let end = s.tick + s.word_ticks(first);
                    s.shift = Some(Shift { rx: rx & mask, end });
                }
            }
        }
    }

    fn drive_dma(&self, ctx: &mut Ctx<'_>, force: bool) {
        let (rx, tx) = self.state.lock().dma();
        let mut driven = self.driven.lock();
        if force || driven.0 != rx {
            ctx.drive(0, Level::from_bool(rx));
        }
        if force || driven.1 != tx {
            ctx.drive(1, Level::from_bool(tx));
        }
        *driven = (rx, tx);
    }

    fn write_ctrla(&self, v: u32) {
        if v & SWRST != 0 {
            let was = {
                let mut s = self.state.lock();
                let was = s.cs;
                *s = State::fresh(s.tick);
                was
            };
            if was {
                self.select(false);
            }
            return;
        }
        let (memory, cs) = {
            let mut s = self.state.lock();
            let on = v & ENABLE != 0;
            if on && !s.enabled {
                s.ints.flag |= DRE;
            } else if !on {
                s.ints.flag &= !DRE;
                s.hold = None;
            }
            s.enabled = on;
            if v & LASTXFER != 0 && !s.memory() {
                s.lastxfer = true;
            }
            (s.memory(), s.cs)
        };
        if v & LASTXFER != 0 && memory {
            self.close_frame(INSTREND);
        } else if cs && v & ENABLE == 0 && memory {
            self.close_frame(0);
        }
        self.pump();
    }
}

impl Peripheral for Qspi {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // CTRLA, TXDATA and INTFLAG (§37.5.8).
        periph::exempt_ranges(offset, &[(0x00, 0x04), (0x10, 0x14), (0x1c, 0x20)])
    }

    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
        let v = {
            let mut s = self.state.lock();
            match offset {
                0x00 => u32::from(s.enabled) * ENABLE,
                0x04 => s.ctrlb,
                0x08 => s.baud,
                0x0c => {
                    let v = s.rxdata;
                    if !debug && mask & 0xff != 0 {
                        s.ints.flag &= !RXC;
                    }
                    v
                }
                0x14 | 0x18 => s.ints.en,
                0x1c => s.ints.flag,
                0x20 => {
                    (u32::from(s.enabled) * ST_ENABLE) | (u32::from(!s.cs) * ST_CSSTATUS)
                }
                0x30 => s.instraddr,
                0x34 => s.instrctrl,
                0x38 => s.instrframe,
                0x40 => s.scrambctrl,
                _ => 0,
            }
        };
        if offset == 0x0c && !debug && mask & 0xff != 0 {
            let (memory, smemreg) = {
                let s = self.state.lock();
                (s.memory(), s.ctrlb & SMEMREG != 0)
            };
            if memory && smemreg {
                self.clock_rx();
            } else {
                self.pump();
            }
            self.drive_dma(ctx, false);
        }
        v
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        match offset {
            0x00 => self.write_ctrla(value & mask),
            0x10 => {
                let (memory, smemreg, write_frame, dl) = {
                    let mut s = self.state.lock();
                    let old = u32::from(s.hold.unwrap_or(0));
                    let word = merge(old, value, mask) as u16;
                    if s.memory() {
                        (true, s.ctrlb & SMEMREG != 0, s.open && !s.reads(), s.widths().2)
                    } else {
                        if s.enabled {
                            s.hold = Some(word);
                            s.ints.flag &= !(DRE | TXC);
                        }
                        (false, false, false, Lines::SINGLE)
                    }
                };
                if memory {
                    if smemreg && write_frame {
                        self.xfer(value as u8, dl);
                        self.state.lock().ints.flag |= TXC | DRE;
                    }
                } else {
                    self.pump();
                }
            }
            0x38 => {
                let memory = {
                    let mut s = self.state.lock();
                    s.instrframe = merge(s.instrframe, value, mask) & INSTRFRAME_MASK;
                    s.enabled && s.memory()
                };
                if memory {
                    self.instrframe_written();
                }
            }
            _ => {
                let mut s = self.state.lock();
                match offset {
                    0x04 => s.ctrlb = merge(s.ctrlb, value, mask) & CTRLB_MASK,
                    0x08 => s.baud = merge(s.baud, value, mask) & BAUD_MASK,
                    0x14 => s.ints.clear_enable(value),
                    0x18 => s.ints.set_enable(value, INT_VALID),
                    0x1c => s.ints.ack(value & !DRE),
                    0x30 => s.instraddr = merge(s.instraddr, value, mask),
                    0x34 => s.instrctrl = merge(s.instrctrl, value, mask) & INSTRCTRL_MASK,
                    0x40 => s.scrambctrl = merge(s.scrambctrl, value, mask) & 3,
                    0x44 => s.scrambkey = merge(s.scrambkey, value, mask),
                    _ => {}
                }
            }
        }
        self.drive_dma(ctx, false);
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn steady(&self, offset: u32) -> bool {
        matches!(offset, 0x04 | 0x08 | 0x30 | 0x34 | 0x38 | 0x40)
    }

    fn windows(&self) -> &[(&'static str, u64)] {
        &[("mem", WINDOW_BYTES)]
    }

    fn window_read(&self, ctx: &mut Ctx<'_>, _window: usize, offset: u32, mask: u32, debug: bool) -> u32 {
        let at = mask.trailing_zeros() / 8;
        let len = (mask.count_ones() / 8) as usize;
        let addr = offset + at;
        let v = if debug {
            self.window_peek(addr, len)
        } else {
            self.window_access(addr, len, None)
        };
        self.drive_dma(ctx, false);
        v << (8 * at)
    }

    fn window_write(&self, ctx: &mut Ctx<'_>, _window: usize, offset: u32, value: u32, mask: u32) {
        let at = mask.trailing_zeros() / 8;
        let len = (mask.count_ones() / 8) as usize;
        self.window_access(offset + at, len, Some(value >> (8 * at)));
        self.drive_dma(ctx, false);
    }

    fn outputs(&self) -> &[&'static str] {
        &["dma-rx", "dma-tx"]
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        self.drive_dma(ctx, true);
    }

    fn reset(&self, _kind: ResetKind) {
        let was = {
            let mut s = self.state.lock();
            let was = s.cs;
            *s = State::fresh(s.tick);
            was
        };
        if was {
            self.select(false);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        w.write_bool(s.enabled)?;
        for v in [
            s.ctrlb,
            s.baud,
            s.rxdata,
            s.ints.en,
            s.ints.flag,
            s.instraddr,
            s.instrctrl,
            s.instrframe,
            s.scrambctrl,
            s.scrambkey,
            s.next,
        ] {
            w.write_u32(v)?;
        }
        w.write_bool(s.cs)?;
        w.write_bool(s.lastxfer)?;
        w.write_bool(s.open)?;
        w.write_bool(s.crm)?;
        w.write_u32(s.hold.map_or(u32::MAX, u32::from))?;
        match s.shift {
            Some(sh) => {
                w.write_bool(true)?;
                w.write_u32(u32::from(sh.rx))?;
                w.write_u64(sh.end)?;
            }
            None => w.write_bool(false)?,
        }
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.enabled = r.read_bool()?;
        s.ctrlb = r.read_u32()? & CTRLB_MASK;
        s.baud = r.read_u32()? & BAUD_MASK;
        s.rxdata = r.read_u32()? & 0xffff;
        s.ints = Ints {
            en: r.read_u32()? & INT_VALID,
            flag: r.read_u32()? & INT_VALID,
        };
        s.instraddr = r.read_u32()?;
        s.instrctrl = r.read_u32()? & INSTRCTRL_MASK;
        s.instrframe = r.read_u32()? & INSTRFRAME_MASK;
        s.scrambctrl = r.read_u32()? & 3;
        s.scrambkey = r.read_u32()?;
        s.next = r.read_u32()?;
        s.cs = r.read_bool()?;
        s.lastxfer = r.read_bool()?;
        s.open = r.read_bool()?;
        s.crm = r.read_bool()?;
        let hold = r.read_u32()?;
        s.hold = (hold != u32::MAX).then_some(hold as u16);
        if r.read_bool()? {
            let rx = r.read_u32()? as u16;
            let end = r.read_u64()?;
            s.shift = Some(Shift { rx, end });
        }
        s.tick = r.read_u64()?;
        if let Some((bus, cs)) = &self.spi
            && s.cs
        {
            bus.restore_select(Some(*cs));
        }
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.shift.map(|sh| sh.end.max(s.tick + 1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            match s.shift {
                Some(sh) if sh.end <= to => {
                    s.tick = sh.end.max(s.tick);
                    s.shift = None;
                    if s.ints.flag & RXC != 0 {
                        s.ints.flag |= ERROR;
                    }
                    s.rxdata = u32::from(sh.rx);
                    s.ints.flag |= RXC;
                    if s.hold.is_none() {
                        s.ints.flag |= TXC;
                    }
                }
                _ => {
                    s.tick = to;
                    return;
                }
            }
        }
        self.pump();
        self.drive_dma(ctx, false);
    }
}

/// The `samd51.qspi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x QSPI: an SPI host or a serial-memory controller with a memory-mapped window, on an SPI bus",
    properties: &[
        PropertySpec {
            name: "spi",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus the QSPI drives",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "its chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the per-device value scrambling mixes in without RANDOMDIS (default 0)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Qspi>> {
    periph::build(props, |r, props| {
        let cs = r.or_range("cs", 0u64, 0..=(spi::MAX_CHIP_SELECTS as u64 - 1))? as u8;
        let spi = match r.optional_str("spi")? {
            Some(name) => Some((spi::buses::attach(props, name)?, ChipSelect(cs))),
            None => None,
        };
        let seed: u64 = r.or("seed", 0)?;
        Ok(Qspi {
            spi,
            device_key: mix(seed ^ 0x5153_5049),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            driven: Mutex::with_rank(LockRank::DEVICE, (false, false)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .region("mem")
        .prop(PropSchema::new("spi", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint))
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .port("dma-rx", PortDir::Out)
        .port("dma-tx", PortDir::Out)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::core::device::Device;
    use crate::core::hosts::HostObjects;

    /// A slave that records every byte and select, and answers a counter.
    #[derive(Debug, Default)]
    struct Log {
        log: Mutex<Vec<(char, u32, u8)>>,
        next: Mutex<u8>,
    }

    impl SpiSlave for Log {
        fn format(&self) -> Format {
            Format::DEFAULT
        }
        fn select(&self, on: bool) {
            self.log.lock().push((if on { 'S' } else { 'D' }, 0, 0));
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.transfer_wide(mosi, Lines::SINGLE)
        }
        fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
            self.log.lock().push(('T', mosi, lines.count()));
            let mut n = self.next.lock();
            *n = n.wrapping_add(1);
            u32::from(*n)
        }
    }

    fn rig() -> (Block<Qspi>, Arc<Log>) {
        let hosts = Arc::new(HostObjects::new());
        let bus = spi::buses::open(&hosts, "q").unwrap();
        let log = Arc::new(Log::default());
        bus.attach(ChipSelect(0), Arc::clone(&log) as Arc<dyn SpiSlave>)
            .unwrap();
        let q = build(&Props::new().with_hosts(hosts).with("spi", "q")).unwrap();
        (q, log)
    }

    fn mem_read(q: &Block<Qspi>, addr: u32, len: usize) -> u32 {
        let r = q.region("mem").unwrap();
        let mut b = [0u8; 4];
        periph::io_of(&r)
            .read(u64::from(addr), &mut b[..len], crate::core::space::MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn an_instruction_without_data_is_sent_on_the_instrframe_write() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY);
        q.poke(0x00, ENABLE);
        q.poke(0x34, 0x06); // WREN
        q.poke(0x38, INSTREN);
        assert_eq!(
            *log.log.lock(),
            [('S', 0, 0), ('T', 6, 1), ('D', 0, 0)]
        );
        assert_eq!(q.peek(0x1c) & (INSTREND | CSRISE), INSTREND | CSRISE);
        assert_eq!(q.peek(0x20), ST_ENABLE | ST_CSSTATUS);
    }

    #[test]
    fn a_quad_read_memory_frame_follows_the_window() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY);
        q.poke(0x00, ENABLE);
        // EBh: WIDTH 4, address and an 8-bit option code on four lines, four
        // dummy cycles, READMEMORY.
        q.poke(0x34, 0xa0 << 16 | 0xeb);
        q.poke(0x38, 4 | INSTREN | ADDREN | OPTCODEEN | DATAEN | 3 << 8 | 1 << 12 | 4 << 16);
        assert!(log.log.lock().is_empty(), "nothing until the first access");
        let v = mem_read(&q, 0x12_3456, 2);
        let l = log.log.lock().clone();
        assert_eq!(l[0], ('S', 0, 0));
        assert_eq!(l[1], ('T', 0xeb, 1));
        assert_eq!(&l[2..5], [('T', 0x12, 4), ('T', 0x34, 4), ('T', 0x56, 4)]);
        assert_eq!(&l[5..8], [('T', 0xa0, 4), ('T', 0xff, 4), ('T', 0xff, 4)]);
        assert_eq!(l.len(), 10);
        assert_eq!(v, 0x0908, "the data bytes (the eighth and ninth), little-endian");
        // The next address continues the frame; another starts a new one.
        mem_read(&q, 0x12_3458, 1);
        assert_eq!(log.log.lock().len(), 11);
        mem_read(&q, 0x100, 1);
        let l = log.log.lock().clone();
        assert_eq!(l[11], ('D', 0, 0));
        assert_eq!(l[12], ('S', 0, 0));
        assert_eq!(q.peek(0x1c) & CSRISE, CSRISE);
        q.poke(0x00, ENABLE | LASTXFER);
        assert_eq!(log.log.lock().last(), Some(&('D', 0, 0)));
        assert_eq!(q.peek(0x1c) & INSTREND, INSTREND);
    }

    #[test]
    fn spi_mode_keeps_the_chip_select_for_a_reload_in_time() {
        let (q, log) = rig();
        q.poke(0x08, 1 << 8); // two ticks a bit: sixteen a byte, plus one
        q.poke(0x00, ENABLE);
        assert_eq!(q.peek(0x1c) & DRE, DRE);
        q.poke(0x10, 0x9f);
        assert_eq!(q.peek(0x1c) & (DRE | TXC | RXC), DRE);
        q.poke(0x10, 0x00); // reloaded while the first shifts
        periph::run_for(&q, 17);
        assert_eq!(q.peek(0x0c), 1);
        periph::run_for(&q, 16);
        assert_eq!(q.peek(0x1c) & TXC, TXC);
        let l = log.log.lock().clone();
        assert_eq!(
            l,
            [('S', 0, 0), ('T', 0x9f, 1), ('T', 0, 1), ('D', 0, 0)],
            "one selection for both words, raised when nothing was reloaded"
        );
    }

    #[test]
    fn lastxfer_mode_holds_the_chip_select_until_told() {
        let (q, log) = rig();
        q.poke(0x04, 1 << 4);
        q.poke(0x00, ENABLE);
        q.poke(0x10, 1);
        periph::run_for(&q, 100);
        assert_eq!(q.peek(0x20) & ST_CSSTATUS, 0, "still asserted");
        q.poke(0x00, ENABLE | LASTXFER);
        assert_eq!(q.peek(0x20) & ST_CSSTATUS, ST_CSSTATUS);
        assert_eq!(log.log.lock().last(), Some(&('D', 0, 0)));
    }

    #[test]
    fn an_unread_word_is_an_overrun() {
        let (q, _log) = rig();
        q.poke(0x00, ENABLE);
        q.poke(0x10, 1);
        periph::run_for(&q, 100);
        q.poke(0x10, 2);
        periph::run_for(&q, 100);
        assert_eq!(q.peek(0x1c) & ERROR, ERROR);
    }

    #[test]
    fn a_debug_read_of_rxdata_clocks_nothing() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY | SMEMREG);
        q.poke(0x00, ENABLE);
        q.poke(0x34, 0x9f);
        q.poke(0x38, INSTREN | DATAEN);
        let n = log.log.lock().len();
        assert_eq!(q.debug_peek_n(0x0c, 4), 2, "the byte after the instruction");
        assert_eq!(log.log.lock().len(), n);
        assert_eq!(q.peek(0x1c) & RXC, RXC, "a debugger leaves RXC");
        assert_eq!(q.peek(0x0c), 2);
        assert_eq!(log.log.lock().len(), n + 1, "a read clocks the next byte");
        assert_eq!(q.peek(0x0c), 3);
    }

    #[test]
    fn scrambled_writes_read_back_and_differ_on_the_wire() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY);
        q.poke(0x00, ENABLE);
        q.poke(0x44, 0x1234_5678);
        q.poke(0x40, 1);
        q.poke(0x34, 0x02);
        q.poke(0x38, INSTREN | ADDREN | DATAEN | 3 << 12);
        let r = q.region("mem").unwrap();
        periph::region_poke(&r, 0x40, 0);
        let l = log.log.lock().clone();
        let wire: Vec<u8> = l[5..9].iter().map(|e| e.1 as u8).collect();
        let s = q.peripheral().state.lock().clone();
        let ks: Vec<u8> = (0..4).map(|i| q.peripheral().keystream(&s, 0x40 + i)).collect();
        assert_eq!(wire, ks, "zero data goes out as the keystream");
        assert_ne!(wire, [0; 4]);
    }

    #[test]
    fn the_dma_requests_follow_dre_and_rxc() {
        let (q, _log) = rig();
        let dma = || q.peripheral().state.lock().dma();
        assert_eq!(dma(), (false, false), "disabled");
        q.poke(0x00, ENABLE);
        assert_eq!(dma(), (false, true), "TXDATA empty");
        q.poke(0x10, 0x9f);
        q.poke(0x10, 0x00);
        assert_eq!(dma(), (false, false), "TXDATA full behind the shifter");
        periph::run_for(&q, 100);
        assert_eq!(dma(), (true, true), "a word in RXDATA, TXDATA empty again");
        let _ = q.peek(0x0c);
        assert_eq!(dma(), (false, true), "read");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, _l) = rig();
        a.poke(0x04, 1 << 4 | 0x0300);
        a.poke(0x08, 0x0002_0300);
        a.poke(0x00, ENABLE);
        a.poke(0x10, 0x55);
        a.poke(0x10, 0x66);
        a.poke(0x44, 7);
        a.poke(0x34, 0x00aa_00bb);
        let (b, _l2) = rig();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x34), 0x00aa_00bb);
        assert_eq!(b.peek(0x20) & ST_CSSTATUS, 0, "mid-transfer, selected");
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x20), ST_CSSTATUS);
    }
}
