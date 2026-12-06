//! The SAM D5x SD/MMC host controller (`samd51.sdhc`; DS60001507N §40).
//!
//! An SD Host Controller Specification 3.00 register set at `0x45000000`
//! (SDHC0) driving the `sd.card` in the socket `slot` names
//! ([`crate::dev::sd::slots`]), by programmed I/O through `BDPR`, by SDMA or
//! by 32-bit ADMA2.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `SSAR`: the SDMA address, or Auto CMD23's argument |
//! | `0x04`, `0x06` | `BSR` (`BLKSIZE`, `BOUNDARY`), `BCR` (`BLKCNT`, counting down) |
//! | `0x08` | `ARG1R` |
//! | `0x0c`, `0x0e` | `TMR` (`DMAEN`, `BCEN`, `ACMDEN`, `DTDSEL`, `MSBSEL`), `CR` — a write of `CR`'s upper byte issues the command |
//! | `0x10`…`0x1c` | `RR0`…`RR3` |
//! | `0x20` | `BDPR`, the data port |
//! | `0x24` | `PSR`, computed |
//! | `0x28`…`0x2f` | `HC1R`, `PCR`, `BGCR`, `WCR`, `CCR`, `TCR`, `SRR` |
//! | `0x30`…`0x3a` | `NISTR`, `EISTR`, their status enables and signal enables |
//! | `0x3c`, `0x3e` | `ACESR`, `HC2R` |
//! | `0x40`…`0x48` | `CA0R`, `CA1R`, `MCCAR` |
//! | `0x50`…`0x58` | `FERACES`, `FEREIS`, `AESR`, `ASAR` |
//! | `0x60`…`0x6e` | `PVR0`…`PVR7` |
//! | `0xfc`, `0xfe` | `SISR`, `HCVR` (`0x1802`: version 3.00) |
//! | `0x200`…`0x234` | `APSR`, `MC1R`, `MC2R`, `ACR`, `CC2R`, `CACR`, `DBGR` |
//!
//! Registers are packed 8-, 16- and 32-bit fields and decoded by byte lane
//! ([`periph`]).
//!
//! # Commands
//!
//! Writing `CR`'s upper byte sends `CMDIDX` with `ARG1R` to the card. The
//! response lands as the specification lays it out (Table in §40.8.7): a
//! 48-bit one's payload in `RR0`, a 136-bit one's bits 127:8 — CRC stripped —
//! across `RR0`…`RR3`, Auto CMD12's and Auto CMD23's in `RR3`. `CMDC` sets;
//! no card, or silence when `RESPTYP` expected a response, is `CMDTEO`;
//! `CMDICEN` checks the echoed index (`CMDIDX`). An R1b command without data
//! sets `TRFC` too, its busy period being over. `ACMDEN = 2` sends CMD23
//! with `SSAR` first; a silent CMD23 is `ACMDTEO` in `ACESR` and the command
//! is not sent. `CMDTYP = 3` (abort) ends any transfer.
//!
//! # Data
//!
//! `DPSEL` opens a data phase of one block, `BLKCNT` blocks (`MSBSEL` and
//! `BCEN`), or blocks until a CMD12 (`MSBSEL` alone), of `BLKSIZE` bytes,
//! read (`DTDSEL`) or written. By PIO a read stages a block and raises
//! `BRDRDY`, a write raises `BWRRDY` and hands the card the block once
//! `BDPR` has filled it. With `DMAEN` the controller moves the data itself
//! inside the write of `CR`:
//!
//! * **SDMA** from `SSAR`, stopping at every `4 KiB << BOUNDARY` boundary
//!   with `DMAINT` and `SSAR` at the next address, until `SSAR` is written
//!   again;
//! * **ADMA2** (32-bit, `HC1R.DMASEL = 2`) by the descriptor table at
//!   `ASAR`: 64-bit lines of `Valid`, `End`, `Int`, `Act` (`Nop`, `Tran`,
//!   `Link`), a 16-bit length (zero is 65536) and an address, as SD Host
//!   Controller Simplified Specification 3.00 §1.13 defines them. `Int`
//!   raises `DMAINT`; an invalid line is an `ADMA` error with `AESR.ERRST =
//!   ST_FDS`; a table whose `End` comes before `BLKCNT × BLKSIZE` bytes, or
//!   whose length is not whole blocks, is an `ADMA` error with `LMIS`.
//!
//! After the last block, `ACMDEN = 1` sends CMD12, and `TRFC` sets.
//! `BGCR.STPBGR` stops a transfer at the next block gap (`BLKGE`, `TRFC`)
//! and `CONTR` resumes it. A card that stops giving or taking data is
//! `DATTEO`; a bus fault under DMA is an `ADMA` error (`ST_TRF`) for ADMA
//! and `DATTEO` for SDMA.
//!
//! # Time
//!
//! **Zero**, as the card model's ([`crate::dev::sd::card`]): a command
//! completes inside the write that issues it, a DMA transfer inside the same
//! write. `INTCLKS` follows `INTCLKEN`, the dividers are stored, and
//! `HC2R.EXTUN` completes at once with `SCLKSEL` set.
//!
//! # Card detect
//!
//! `PSR.CARDINS` is whether the socket holds a card (or `HC1R.CARDDTL` with
//! `CARDDSEL`), always debounced (`CARDSS`); a change seen at the next
//! access sets `CINS` or `CREM`, and a removal clears `SDBPWR` and
//! `SDCLKEN`. `WRPPL` reads "write enabled".
//!
//! # Debug reads
//!
//! A debugger's read of `BDPR` returns the next word without consuming it,
//! whatever `DBGR.NIDBG` says; nothing else has a read side effect.
//!
//! Sources: the DS chapter above and the SD Association's *SD Host
//! Controller Simplified Specification* 3.00 it defers to (§40.6.1);
//! register offsets, bit positions and reset values from the SAMD51 DFP's
//! `component/sdhc.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence, and no vendor driver, was consulted.

use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, Place, read_regs, write_regs};
use crate::dev::sd::card::{Data, Reply, SdCard};
use crate::dev::sd::slots::{self, Slot};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "samd51.sdhc";
const STATE_VERSION: u32 = 1;

/// The register block: `SDHC0_SIZE`.
pub const BLOCK_BYTES: u64 = 0xc00;

/// The state lock's place in the SD ladder: below the card's own state,
/// which a command reaches with the registers held, above the socket.
const REGS_RANK: LockRank = LockRank::new(0x4d00);

// Registers, by offset (an identifier is its offset).
const SSAR: u32 = 0x00;
const BSR: u32 = 0x04;
const BCR: u32 = 0x06;
const ARG1R: u32 = 0x08;
const TMR: u32 = 0x0c;
const CR: u32 = 0x0e;
const RR0: u32 = 0x10;
const BDPR: u32 = 0x20;
const PSR: u32 = 0x24;
const HC1R: u32 = 0x28;
const PCR: u32 = 0x29;
const BGCR: u32 = 0x2a;
const WCR: u32 = 0x2b;
const CCR: u32 = 0x2c;
const TCR: u32 = 0x2e;
const SRR: u32 = 0x2f;
const NISTR: u32 = 0x30;
const EISTR: u32 = 0x32;
const NISTER: u32 = 0x34;
const EISTER: u32 = 0x36;
const NISIER: u32 = 0x38;
const EISIER: u32 = 0x3a;
const ACESR: u32 = 0x3c;
const HC2R: u32 = 0x3e;
const CA0R: u32 = 0x40;
const CA1R: u32 = 0x44;
const FERACES: u32 = 0x50;
const FEREIS: u32 = 0x52;
const AESR: u32 = 0x54;
const ASAR: u32 = 0x58;
const PVR0: u32 = 0x60;
const SISR: u32 = 0xfc;
const HCVR: u32 = 0xfe;
const APSR: u32 = 0x200;
const MC1R: u32 = 0x204;
const ACR: u32 = 0x208;
const CC2R: u32 = 0x20c;
const CACR: u32 = 0x230;
const DBGR: u32 = 0x234;

/// Where each register sits: `(id, offset, width)`.
fn layout(offset: u32) -> Option<Place> {
    let (base, width) = match offset {
        0x00..=0x03 => (SSAR, 4),
        0x04..=0x05 => (BSR, 2),
        0x06..=0x07 => (BCR, 2),
        0x08..=0x0b => (ARG1R, 4),
        0x0c..=0x0d => (TMR, 2),
        0x0e..=0x0f => (CR, 2),
        0x10..=0x27 => (offset & !3, 4),
        0x28..=0x2b => (offset, 1),
        0x2c..=0x2d => (CCR, 2),
        0x2e | 0x2f => (offset, 1),
        0x30..=0x3f => (offset & !1, 2),
        0x40..=0x4b => (offset & !3, 4),
        0x50..=0x53 => (offset & !1, 2),
        0x54 => (AESR, 1),
        0x58..=0x5b => (ASAR, 4),
        0x60..=0x6f => (offset & !1, 2),
        0xfc..=0xff => (offset & !1, 2),
        0x200..=0x203 => (APSR, 4),
        0x204 | 0x205 => (offset, 1),
        0x208..=0x20f => (offset & !3, 4),
        0x230..=0x233 => (CACR, 4),
        0x234 => (DBGR, 1),
        _ => return None,
    };
    Some((base, base, width))
}

// TMR.
const DMAEN: u32 = 1 << 0;
const BCEN: u32 = 1 << 1;
const DTDSEL: u32 = 1 << 4;
const MSBSEL: u32 = 1 << 5;

// NISTR.
const CMDC: u32 = 1 << 0;
const TRFC: u32 = 1 << 1;
const BLKGE: u32 = 1 << 2;
const DMAINT: u32 = 1 << 3;
const BWRRDY: u32 = 1 << 4;
const BRDRDY: u32 = 1 << 5;
const CINS: u32 = 1 << 6;
const CREM: u32 = 1 << 7;
const ERRINT: u32 = 1 << 15;
const NIST_VALID: u32 = 0x41ff;

// EISTR.
const CMDTEO: u32 = 1 << 0;
const CMDIDX: u32 = 1 << 3;
const DATTEO: u32 = 1 << 4;
const ACMD: u32 = 1 << 8;
const ADMA: u32 = 1 << 9;
const EIST_VALID: u32 = 0x13ff;

// ACESR.
const ACMDTEO: u32 = 1 << 1;
const ACES_VALID: u32 = 0x9f;

// AESR.
const LMIS: u32 = 1 << 2;
const ST_FDS: u32 = 1;
const ST_TRF: u32 = 3;

// PSR.
const CMDINHD: u32 = 1 << 1;
const DLACT: u32 = 1 << 2;
const WTACT: u32 = 1 << 8;
const RTACT: u32 = 1 << 9;
const BUFWREN: u32 = 1 << 10;
const BUFRDEN: u32 = 1 << 11;
const CARDINS: u32 = 1 << 16;
const CARDSS: u32 = 1 << 17;
const CARDDPL: u32 = 1 << 18;
const WRPPL: u32 = 1 << 19;
const DATLL: u32 = 0xf << 20;
const CMDLL: u32 = 1 << 24;

// HC1R, PCR, BGCR, CCR, HC2R.
const CARDDTL: u32 = 1 << 6;
const CARDDSEL: u32 = 1 << 7;
const SDBPWR: u32 = 1 << 0;
const STPBGR: u32 = 1 << 0;
const CONTR: u32 = 1 << 1;
const INTCLKEN: u32 = 1 << 0;
const SDCLKEN: u32 = 1 << 2;
const EXTUN: u32 = 1 << 6;
const SCLKSEL: u32 = 1 << 7;

const CA0R_RESET: u32 = 0x27e8_0080;
const CA1R_RESET: u32 = 0x70;
const HCVR_VALUE: u32 = 0x1802;
const PCR_RESET: u32 = 0x0e;

/// The longest descriptor chain one ADMA run follows before it calls the
/// table malformed: a `Link` loop must not hang the host.
const ADMA_LIMIT: u32 = 0x1_0000;

/// Which way a data phase moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dir {
    Read,
    Write,
}

/// How a transfer's data moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Engine {
    Pio,
    /// SDMA at `SSAR`, paused at a boundary until `SSAR` is written.
    Sdma { paused: bool },
    /// ADMA2: the descriptor being worked on, as `(address, bytes left,
    /// int, end)`, or none between lines.
    Adma {
        line: Option<(u32, u32, bool, bool)>,
    },
}

/// A data phase in flight.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Transfer {
    dir: Dir,
    /// The current block: staged from the card (read), or filling (write).
    buf: Vec<u8>,
    /// Read: the next byte to hand out.
    pos: usize,
    /// Blocks after the current one; `None` runs until a CMD12.
    left: Option<u32>,
    auto_stop: bool,
    block: usize,
    /// `BLKCNT` counts down.
    counted: bool,
    engine: Engine,
    /// Stopped at a block gap by `STPBGR`.
    stopped: bool,
    /// ADMA2: the table's `End` line has been worked off.
    last: bool,
}

impl Transfer {
    fn wants_service(&self) -> bool {
        !self.stopped
            && self.engine == Engine::Pio
            && match self.dir {
                Dir::Read => self.pos < self.buf.len(),
                Dir::Write => self.buf.len() < self.block,
            }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ssar: u32,
    bsr: u32,
    bcr: u32,
    arg1: u32,
    tmr: u32,
    cr: u32,
    rr: [u32; 4],
    hc1r: u32,
    pcr: u32,
    bgcr: u32,
    wcr: u32,
    ccr: u32,
    tcr: u32,
    nistr: u32,
    eistr: u32,
    nister: u32,
    eister: u32,
    nisier: u32,
    eisier: u32,
    acesr: u32,
    hc2r: u32,
    ca0r: u32,
    ca1r: u32,
    aesr: u32,
    asar: u32,
    pvr: [u32; 8],
    mc1r: u32,
    acr: u32,
    cc2r: u32,
    cacr: u32,
    dbgr: u32,
    /// The card-detect level last seen, for `CINS`/`CREM`.
    seen: Option<bool>,
    xfer: Option<Transfer>,
}

impl State {
    fn new() -> State {
        State {
            ssar: 0,
            bsr: 0,
            bcr: 0,
            arg1: 0,
            tmr: 0,
            cr: 0,
            rr: [0; 4],
            hc1r: 0,
            pcr: PCR_RESET,
            bgcr: 0,
            wcr: 0,
            ccr: 0,
            tcr: 0,
            nistr: 0,
            eistr: 0,
            nister: 0,
            eister: 0,
            nisier: 0,
            eisier: 0,
            acesr: 0,
            hc2r: 0,
            ca0r: CA0R_RESET,
            ca1r: CA1R_RESET,
            aesr: 0,
            asar: 0,
            pvr: [0; 8],
            mc1r: 0,
            acr: 0,
            cc2r: 0,
            cacr: 0,
            dbgr: 0,
            seen: None,
            xfer: None,
        }
    }

    /// `SWRSTALL`: everything but the card detection and the capabilities'
    /// key.
    fn reset_all(&mut self) {
        let (seen, ca0r, ca1r) = (self.seen, self.ca0r, self.ca1r);
        *self = State::new();
        self.seen = seen;
        // The capability registers are the part's, not the session's.
        self.ca0r = ca0r;
        self.ca1r = ca1r;
    }

    fn raise(&mut self, flags: u32) {
        self.nistr |= flags & self.nister & NIST_VALID;
    }

    fn raise_err(&mut self, flags: u32) {
        self.eistr |= flags & self.eister & EIST_VALID;
    }

    fn nistr(&self) -> u32 {
        self.nistr | (u32::from(self.eistr != 0) * ERRINT)
    }

    fn irq(&self) -> bool {
        self.nistr & self.nisier != 0 || self.eistr & self.eisier != 0
    }

    fn present(&self, card: bool) -> bool {
        if self.hc1r & CARDDSEL != 0 {
            self.hc1r & CARDDTL != 0
        } else {
            card
        }
    }

    fn psr(&self, card: bool) -> u32 {
        let mut v = CARDSS | WRPPL | DATLL;
        if self.present(card) {
            v |= CARDINS | CARDDPL | CMDLL;
        }
        if let Some(t) = &self.xfer
            && !t.stopped
        {
            v |= CMDINHD | DLACT;
            v |= match t.dir {
                Dir::Read => RTACT,
                Dir::Write => WTACT,
            };
            if t.wants_service() {
                v |= match t.dir {
                    Dir::Read => BUFRDEN,
                    Dir::Write => BUFWREN,
                };
            }
        }
        v
    }

    fn boundary(&self) -> u32 {
        0x1000 << (self.bsr >> 12 & 7)
    }
}

/// What the DMA engine needs from the bus next.
#[derive(Debug)]
enum Need {
    Done,
    Fetch(u32),
    Store(u32, Vec<u8>),
    Load(u32, usize),
}

/// A SAM D5x SDHC.
pub struct Sdhc {
    slot: Arc<Slot>,
    slot_name: String,
    state: Mutex<State>,
}

impl core::fmt::Debug for Sdhc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Sdhc")
            .field("slot", &self.slot_name)
            .finish_non_exhaustive()
    }
}

impl Sdhc {
    /// Note a card-detect change since the last access.
    fn detect(s: &mut State, card: bool) {
        let now = s.present(card);
        match s.seen {
            Some(was) if was != now => {
                s.raise(if now { CINS } else { CREM });
                if !now {
                    s.pcr &= !SDBPWR;
                    s.ccr &= !SDCLKEN;
                }
            }
            _ => {}
        }
        s.seen = Some(now);
    }

    /// Issue the command `CR` holds; whether a DMA transfer has started.
    fn issue(s: &mut State, card: Option<&Arc<SdCard>>) -> bool {
        let cr = s.cr;
        let index = (cr >> 8 & 0x3f) as u8;
        let rsp = cr & 3;
        let data = cr & (1 << 5) != 0;
        let abort = cr >> 6 & 3 == 3;
        if (abort || data)
            && s.xfer.take().is_some()
            && let Some(card) = card
        {
            card.abort();
        }
        let Some(card) = card.filter(|_| s.present(true)) else {
            if rsp == 0 {
                s.raise(CMDC);
            } else {
                s.raise_err(CMDTEO);
            }
            return false;
        };
        let auto = s.tmr >> 2 & 3;
        if data && auto == 2 {
            match card.command(23, s.ssar) {
                Reply::Short { value, .. } => s.rr[3] = value,
                _ => {
                    s.acesr |= ACMDTEO;
                    s.raise_err(ACMD);
                    return false;
                }
            }
        }
        match card.command(index, s.arg1) {
            Reply::None => {
                if rsp == 0 {
                    s.rr = [0; 4];
                    s.raise(CMDC);
                } else {
                    s.raise_err(CMDTEO);
                }
                return false;
            }
            Reply::Short {
                index: echoed,
                value,
                ..
            } => {
                s.rr[0] = value;
                if cr & (1 << 4) != 0 && echoed != 0x3f && echoed != index {
                    s.raise_err(CMDIDX);
                }
            }
            Reply::Long(words) => {
                let wide = (u128::from(words[0]) << 96)
                    | (u128::from(words[1]) << 64)
                    | (u128::from(words[2]) << 32)
                    | u128::from(words[3]);
                let shifted = wide >> 8;
                s.rr = [
                    shifted as u32,
                    (shifted >> 32) as u32,
                    (shifted >> 64) as u32,
                    (shifted >> 96) as u32,
                ];
            }
        }
        s.raise(CMDC);
        if !data {
            if rsp == 3 {
                s.raise(TRFC);
            }
            return false;
        }
        let multi = s.tmr & MSBSEL != 0;
        let counted = multi && s.tmr & BCEN != 0;
        let blocks = if counted { s.bcr } else { 1 };
        let block = (s.bsr & 0x3ff) as usize;
        if blocks == 0 || block == 0 {
            s.raise(TRFC);
            return false;
        }
        let engine = if s.tmr & DMAEN == 0 {
            Engine::Pio
        } else if s.hc1r >> 3 & 3 == 2 {
            Engine::Adma { line: None }
        } else {
            Engine::Sdma { paused: false }
        };
        let mut t = Transfer {
            dir: if s.tmr & DTDSEL != 0 {
                Dir::Read
            } else {
                Dir::Write
            },
            buf: Vec::new(),
            pos: 0,
            left: if multi && !counted {
                None
            } else {
                Some(blocks - 1)
            },
            auto_stop: multi && auto == 1,
            block,
            counted,
            engine,
            stopped: false,
            last: false,
        };
        match t.dir {
            Dir::Read => {
                if !Self::fill(card, &mut t) {
                    s.raise_err(DATTEO);
                    return false;
                }
                if engine == Engine::Pio {
                    s.raise(BRDRDY);
                }
            }
            Dir::Write => {
                if engine == Engine::Pio {
                    s.raise(BWRRDY);
                }
            }
        }
        s.xfer = Some(t);
        engine != Engine::Pio
    }

    /// Stage the next block of a read.
    fn fill(card: &SdCard, t: &mut Transfer) -> bool {
        t.buf.clear();
        t.buf.resize(t.block, 0);
        t.pos = 0;
        card.read_data(&mut t.buf) == Data::Moved
    }

    /// The transfer's last block has moved.
    fn finish(s: &mut State, card: Option<&Arc<SdCard>>, auto_stop: bool) {
        if auto_stop && let Some(card) = card {
            match card.command(12, 0) {
                Reply::Short { value, .. } => s.rr[3] = value,
                _ => {
                    s.acesr |= ACMDTEO;
                    s.raise_err(ACMD);
                }
            }
        }
        s.xfer = None;
        s.raise(TRFC);
    }

    /// A whole block has moved through the buffer: on to the next, a block
    /// gap, or done.
    fn block_done(s: &mut State, card: Option<&Arc<SdCard>>) {
        let Some(mut t) = s.xfer.take() else {
            return;
        };
        if t.dir == Dir::Write && !card.is_some_and(|c| c.write_data(&t.buf) == Data::Moved) {
            s.raise_err(DATTEO);
            return;
        }
        if t.counted {
            s.bcr = s.bcr.saturating_sub(1);
        }
        if t.last && t.counted && t.left != Some(0) {
            // An ADMA table that ended short of BLKCNT blocks.
            s.aesr = LMIS | ST_TRF;
            s.raise_err(ADMA);
            return;
        }
        let more = match t.left {
            _ if t.last => false,
            Some(0) => false,
            Some(n) => {
                t.left = Some(n - 1);
                true
            }
            None => true,
        };
        if !more {
            Self::finish(s, card, t.auto_stop);
            return;
        }
        t.buf.clear();
        t.pos = 0;
        if s.bgcr & STPBGR != 0 {
            t.stopped = true;
            s.xfer = Some(t);
            s.raise(BLKGE | TRFC);
            return;
        }
        Self::next_block(s, card, t);
    }

    /// Start the block after a gap.
    fn next_block(s: &mut State, card: Option<&Arc<SdCard>>, mut t: Transfer) {
        let pio = t.engine == Engine::Pio;
        match t.dir {
            Dir::Read => {
                if !card.is_some_and(|c| Self::fill(c, &mut t)) {
                    s.raise_err(DATTEO);
                    return;
                }
                if pio {
                    s.raise(BRDRDY);
                }
            }
            Dir::Write => {
                if pio {
                    s.raise(BWRRDY);
                }
            }
        }
        s.xfer = Some(t);
    }

    fn read_port(s: &mut State, card: Option<&Arc<SdCard>>, mask: u32) -> u32 {
        let Some(t) = s.xfer.as_mut().filter(|t| t.dir == Dir::Read && t.wants_service()) else {
            return 0;
        };
        let mut v = 0u32;
        for lane in 0..4 {
            if mask >> (8 * lane) & 0xff != 0
                && let Some(b) = t.buf.get(t.pos)
            {
                v |= u32::from(*b) << (8 * lane);
                t.pos += 1;
            }
        }
        if t.pos >= t.buf.len() {
            Self::block_done(s, card);
        }
        v
    }

    fn peek_port(s: &State) -> u32 {
        s.xfer
            .as_ref()
            .filter(|t| t.dir == Dir::Read && t.wants_service())
            .map_or(0, |t| {
                (0..4).fold(0u32, |acc, i| {
                    acc | t.buf.get(t.pos + i).map_or(0, |b| u32::from(*b) << (8 * i))
                })
            })
    }

    fn write_port(s: &mut State, card: Option<&Arc<SdCard>>, v: u32, mask: u32) {
        let Some(t) = s.xfer.as_mut().filter(|t| t.dir == Dir::Write && t.wants_service()) else {
            return;
        };
        for lane in 0..4 {
            if mask >> (8 * lane) & 0xff != 0 && t.buf.len() < t.block {
                t.buf.push((v >> (8 * lane)) as u8);
            }
        }
        if t.buf.len() >= t.block {
            Self::block_done(s, card);
        }
    }

    /// Decide the DMA engine's next bus access, moving through block
    /// boundaries as it goes.
    fn plan(s: &mut State, card: Option<&Arc<SdCard>>) -> Need {
        loop {
            let boundary = s.boundary();
            let ssar = s.ssar;
            let Some(t) = s.xfer.as_mut() else {
                return Need::Done;
            };
            if t.stopped {
                return Need::Done;
            }
            // A block fully moved: hand it on before anything else.
            let block_full = match t.dir {
                Dir::Read => t.pos >= t.buf.len(),
                Dir::Write => t.buf.len() >= t.block,
            };
            if block_full {
                Self::block_done(s, card);
                continue;
            }
            let room = match t.dir {
                Dir::Read => t.buf.len() - t.pos,
                Dir::Write => t.block - t.buf.len(),
            } as u32;
            let (addr, n) = match &mut t.engine {
                Engine::Pio => return Need::Done,
                Engine::Sdma { paused } => {
                    if *paused {
                        return Need::Done;
                    }
                    let to_edge = boundary - (ssar & (boundary - 1));
                    (ssar, room.min(to_edge))
                }
                Engine::Adma { line } => match line {
                    None => return Need::Fetch(s.asar),
                    Some((addr, left, _, _)) => (*addr, room.min(*left)),
                },
            };
            return match t.dir {
                Dir::Read => {
                    let bytes = t.buf[t.pos..t.pos + n as usize].to_vec();
                    Need::Store(addr, bytes)
                }
                Dir::Write => Need::Load(addr, n as usize),
            };
        }
    }

    /// `n` bytes have moved at the engine's address: advance it.
    fn moved(s: &mut State, n: u32) {
        let boundary = s.boundary();
        let Some(t) = s.xfer.as_mut() else {
            return;
        };
        match &mut t.engine {
            Engine::Sdma { paused } => {
                s.ssar = s.ssar.wrapping_add(n);
                if s.ssar & (boundary - 1) == 0 {
                    // Paused at a boundary, unless the transfer is ending.
                    let last = match t.dir {
                        Dir::Read => t.pos + n as usize >= t.buf.len(),
                        Dir::Write => t.buf.len() + n as usize >= t.block,
                    } && t.left == Some(0);
                    if !last {
                        *paused = true;
                        s.nistr |= DMAINT & s.nister;
                    }
                }
            }
            Engine::Adma { line } => {
                if let Some((addr, left, int, end)) = line {
                    *addr = addr.wrapping_add(n);
                    *left -= n;
                    if *left == 0 {
                        let (int, end) = (*int, *end);
                        *line = None;
                        Self::line_done(s, int, end);
                    }
                }
            }
            Engine::Pio => {}
        }
    }

    /// An ADMA line has been worked off.
    fn line_done(s: &mut State, int: bool, end: bool) {
        if int {
            s.raise(DMAINT);
        }
        if end && let Some(t) = s.xfer.as_mut() {
            // The table says the transfer is over, which must fall on a
            // block boundary; `block_done` checks it was as many as BLKCNT.
            let full = match t.dir {
                Dir::Read => t.pos >= t.buf.len(),
                Dir::Write => t.buf.len() >= t.block,
            };
            if full {
                t.last = true;
            } else {
                s.aesr = LMIS | ST_TRF;
                s.raise_err(ADMA);
                s.xfer = None;
            }
        }
    }

    /// Run the DMA engine until it finishes, pauses or fails.
    fn run_dma(&self, ctx: &Ctx<'_>) {
        let card = self.slot.card();
        let mut lines = 0u32;
        loop {
            let need = Self::plan(&mut self.state.lock(), card.as_ref());
            match need {
                Need::Done => return,
                Need::Fetch(at) => {
                    lines += 1;
                    let mut d = [0u8; 8];
                    let ok = ctx.bus_read(at, &mut d);
                    let mut s = self.state.lock();
                    let lo = u32::from_le_bytes([d[0], d[1], d[2], d[3]]);
                    let addr = u32::from_le_bytes([d[4], d[5], d[6], d[7]]);
                    if !ok || lo & 1 == 0 || lines > ADMA_LIMIT {
                        s.aesr = if ok { ST_FDS } else { ST_TRF };
                        s.raise_err(ADMA);
                        s.xfer = None;
                        return;
                    }
                    let (end, int, act) = (lo & 2 != 0, lo & 4 != 0, lo >> 4 & 3);
                    let len = match lo >> 16 {
                        0 => 0x1_0000,
                        n => n,
                    };
                    match act {
                        3 => s.asar = addr & !3,
                        2 => {
                            s.asar = s.asar.wrapping_add(8);
                            if let Some(t) = s.xfer.as_mut() {
                                t.engine = Engine::Adma {
                                    line: Some((addr, len, int, end)),
                                };
                            }
                        }
                        _ => {
                            s.asar = s.asar.wrapping_add(8);
                            Self::line_done(&mut s, int, end);
                        }
                    }
                }
                Need::Store(at, bytes) => {
                    let ok = ctx.bus_write(at, &bytes);
                    let mut s = self.state.lock();
                    if !ok {
                        Self::dma_fault(&mut s);
                        return;
                    }
                    if let Some(t) = s.xfer.as_mut() {
                        t.pos += bytes.len();
                    }
                    Self::moved(&mut s, bytes.len() as u32);
                }
                Need::Load(at, n) => {
                    let mut bytes = alloc::vec![0u8; n];
                    let ok = ctx.bus_read(at, &mut bytes);
                    let mut s = self.state.lock();
                    if !ok {
                        Self::dma_fault(&mut s);
                        return;
                    }
                    if let Some(t) = s.xfer.as_mut() {
                        t.buf.extend_from_slice(&bytes);
                    }
                    Self::moved(&mut s, n as u32);
                }
            }
        }
    }

    fn dma_fault(s: &mut State) {
        let adma = matches!(s.xfer.as_ref().map(|t| t.engine), Some(Engine::Adma { .. }));
        s.xfer = None;
        if adma {
            s.aesr = ST_TRF;
            s.raise_err(ADMA);
        } else {
            s.raise_err(DATTEO);
        }
    }

    fn get(s: &State, card: bool, id: u32) -> u32 {
        match id {
            SSAR => s.ssar,
            BSR => s.bsr,
            BCR => s.bcr,
            ARG1R => s.arg1,
            TMR => s.tmr,
            CR => s.cr,
            0x10 | 0x14 | 0x18 | 0x1c => s.rr[((id - RR0) / 4) as usize],
            PSR => s.psr(card),
            HC1R => s.hc1r,
            PCR => s.pcr,
            BGCR => s.bgcr,
            WCR => s.wcr,
            CCR => s.ccr | (s.ccr & INTCLKEN) << 1,
            TCR => s.tcr,
            NISTR => s.nistr(),
            EISTR => s.eistr,
            NISTER => s.nister,
            EISTER => s.eister,
            NISIER => s.nisier,
            EISIER => s.eisier,
            ACESR => s.acesr,
            HC2R => s.hc2r,
            CA0R => s.ca0r,
            CA1R => s.ca1r,
            AESR => s.aesr,
            ASAR => s.asar,
            0x60..=0x6e => s.pvr[((id - PVR0) / 2) as usize],
            SISR => u32::from(s.irq()),
            HCVR => HCVR_VALUE,
            APSR => 0xf,
            MC1R => s.mc1r,
            ACR => s.acr,
            CC2R => s.cc2r,
            CACR => s.cacr & 1,
            DBGR => s.dbgr,
            _ => 0,
        }
    }

    /// A write of `v` (`m` the written bits) to register `id`; whether a DMA
    /// transfer is to run.
    fn put(s: &mut State, card: Option<&Arc<SdCard>>, id: u32, v: u32, m: u32) -> bool {
        let mrg = |old: u32| (old & !m) | (v & m);
        let busy = s.xfer.as_ref().is_some_and(|t| !t.stopped);
        match id {
            SSAR => {
                s.ssar = mrg(s.ssar);
                if let Some(t) = s.xfer.as_mut()
                    && let Engine::Sdma { paused } = &mut t.engine
                    && *paused
                {
                    *paused = false;
                    return true;
                }
            }
            BSR if !busy => s.bsr = mrg(s.bsr) & 0x73ff,
            BCR if !busy => s.bcr = mrg(s.bcr) & 0xffff,
            ARG1R => s.arg1 = mrg(s.arg1),
            TMR if !busy => s.tmr = mrg(s.tmr) & 0x3f,
            CR => {
                s.cr = mrg(s.cr) & 0x3ffb;
                if m & 0xff00 != 0 {
                    return Self::issue(s, card);
                }
            }
            BDPR => Self::write_port(s, card, v, m),
            HC1R => s.hc1r = mrg(s.hc1r) & 0xdf,
            PCR => s.pcr = mrg(s.pcr) & 0x0f,
            BGCR => {
                s.bgcr = mrg(s.bgcr) & 0x0f & !CONTR;
                if v & m & CONTR != 0
                    && s.bgcr & STPBGR == 0
                    && let Some(mut t) = s.xfer.take()
                {
                    if t.stopped {
                        t.stopped = false;
                        let dma = t.engine != Engine::Pio;
                        Self::next_block(s, card, t);
                        return dma;
                    }
                    s.xfer = Some(t);
                }
            }
            WCR => s.wcr = mrg(s.wcr) & 0x07,
            CCR => s.ccr = mrg(s.ccr) & 0xffc5,
            TCR => s.tcr = mrg(s.tcr) & 0x0f,
            SRR => {
                let r = v & m;
                if r & 1 != 0 {
                    if s.xfer.is_some()
                        && let Some(card) = card
                    {
                        card.abort();
                    }
                    s.reset_all();
                    return false;
                }
                if r & 4 != 0 {
                    if s.xfer.take().is_some()
                        && let Some(card) = card
                    {
                        card.abort();
                    }
                    s.bgcr &= !(STPBGR | CONTR);
                    s.nistr &= !(BRDRDY | BWRRDY | DMAINT | BLKGE | TRFC);
                }
                if r & 2 != 0 {
                    s.nistr &= !CMDC;
                }
            }
            NISTR => s.nistr &= !(v & m & NIST_VALID & !(1 << 8)),
            EISTR => s.eistr &= !(v & m & EIST_VALID),
            NISTER => {
                s.nister = mrg(s.nister) & NIST_VALID;
                // A flag whose latch is turned off reads clear.
                s.nistr &= s.nister;
            }
            EISTER => {
                s.eister = mrg(s.eister) & EIST_VALID;
                s.eistr &= s.eister;
            }
            NISIER => s.nisier = mrg(s.nisier) & NIST_VALID,
            EISIER => s.eisier = mrg(s.eisier) & EIST_VALID,
            HC2R => {
                s.hc2r = mrg(s.hc2r) & 0xc0ff;
                if s.hc2r & EXTUN != 0 {
                    // Tuning completes at once (see "Time").
                    s.hc2r = (s.hc2r & !EXTUN) | SCLKSEL;
                }
            }
            CA0R if s.cacr & 1 != 0 => s.ca0r = mrg(s.ca0r),
            CA1R if s.cacr & 1 != 0 => s.ca1r = mrg(s.ca1r),
            FERACES => {
                s.acesr |= v & m & ACES_VALID;
                if v & m & ACES_VALID != 0 {
                    s.raise_err(ACMD);
                }
            }
            FEREIS => s.raise_err(v & m),
            ASAR => s.asar = mrg(s.asar),
            0x60..=0x6e => {
                let i = ((id - PVR0) / 2) as usize;
                s.pvr[i] = mrg(s.pvr[i]) & 0xc7ff;
            }
            MC1R => s.mc1r = mrg(s.mc1r) & 0xfb,
            ACR => s.acr = mrg(s.acr) & 3,
            CC2R => s.cc2r = mrg(s.cc2r) & 1,
            CACR => {
                if m & 0xff00 != 0 && v >> 8 & 0xff == 0x46 && m & 1 != 0 {
                    s.cacr = v & 1;
                }
            }
            DBGR => s.dbgr = mrg(s.dbgr) & 1,
            _ => {}
        }
        false
    }
}

impl Peripheral for Sdhc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn size(&self) -> u64 {
        BLOCK_BYTES
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
        let card = self.slot.card();
        let mut s = self.state.lock();
        if !debug {
            Self::detect(&mut s, card.is_some());
        }
        let present = card.is_some();
        read_regs(offset, mask, layout, |id| {
            if id == BDPR {
                if debug {
                    Self::peek_port(&s)
                } else {
                    Self::read_port(&mut s, card.as_ref(), mask)
                }
            } else {
                Self::get(&s, present, id)
            }
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let card = self.slot.card();
        let dma = {
            let mut s = self.state.lock();
            Self::detect(&mut s, card.is_some());
            let mut dma = false;
            write_regs(offset, value, mask, layout, |id, v, m| {
                dma |= Self::put(&mut s, card.as_ref(), id, v, m);
            });
            dma
        };
        if dma {
            self.run_dma(ctx);
        }
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().irq())
    }

    fn steady(&self, offset: u32) -> bool {
        matches!(offset, 0x40 | 0x44 | 0x48 | 0x58 | 0x200 | 0x208 | 0x20c)
    }

    fn reset(&self, _kind: ResetKind) {
        let had = {
            let mut s = self.state.lock();
            let had = s.xfer.is_some();
            *s = State::new();
            had
        };
        if had && let Some(card) = self.slot.card() {
            card.abort();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        for v in [
            s.ssar, s.bsr, s.bcr, s.arg1, s.tmr, s.cr, s.rr[0], s.rr[1], s.rr[2], s.rr[3], s.hc1r,
            s.pcr, s.bgcr, s.wcr, s.ccr, s.tcr, s.nistr, s.eistr, s.nister, s.eister, s.nisier,
            s.eisier, s.acesr, s.hc2r, s.ca0r, s.ca1r, s.aesr, s.asar, s.mc1r, s.acr, s.cc2r,
            s.cacr, s.dbgr,
        ] {
            w.write_u32(v)?;
        }
        for v in s.pvr {
            w.write_u32(v)?;
        }
        w.write_u32(match s.seen {
            None => 0,
            Some(false) => 1,
            Some(true) => 2,
        })?;
        match &s.xfer {
            None => w.write_bool(false)?,
            Some(t) => {
                w.write_bool(true)?;
                w.write_bool(t.dir == Dir::Read)?;
                w.write_bytes(&t.buf)?;
                w.write_u64(t.pos as u64)?;
                w.write_u32(t.left.unwrap_or(u32::MAX))?;
                w.write_bool(t.auto_stop)?;
                w.write_u32(t.block as u32)?;
                w.write_bool(t.counted)?;
                w.write_bool(t.stopped)?;
                w.write_bool(t.last)?;
                let (kind, a, b, c) = match t.engine {
                    Engine::Pio => (0, 0, 0, 0),
                    Engine::Sdma { paused } => (1, u32::from(paused), 0, 0),
                    Engine::Adma { line: None } => (2, 0, 0, 0),
                    Engine::Adma {
                        line: Some((addr, left, int, end)),
                    } => (3, addr, left, u32::from(int) | u32::from(end) << 1),
                };
                for v in [kind, a, b, c] {
                    w.write_u32(v)?;
                }
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new();
        let mut w = [0u32; 33];
        for v in &mut w {
            *v = r.read_u32()?;
        }
        [
            s.ssar, s.bsr, s.bcr, s.arg1, s.tmr, s.cr, s.rr[0], s.rr[1], s.rr[2], s.rr[3], s.hc1r,
            s.pcr, s.bgcr, s.wcr, s.ccr, s.tcr, s.nistr, s.eistr, s.nister, s.eister, s.nisier,
            s.eisier, s.acesr, s.hc2r, s.ca0r, s.ca1r, s.aesr, s.asar, s.mc1r, s.acr, s.cc2r,
            s.cacr, s.dbgr,
        ] = w;
        for v in &mut s.pvr {
            *v = r.read_u32()?;
        }
        s.seen = match r.read_u32()? {
            0 => None,
            1 => Some(false),
            _ => Some(true),
        };
        if r.read_bool()? {
            let dir = if r.read_bool()? { Dir::Read } else { Dir::Write };
            let buf = r.read_bytes()?.to_vec();
            let pos = r.read_u64()? as usize;
            let left = r.read_u32()?;
            let auto_stop = r.read_bool()?;
            let block = (r.read_u32()? as usize).min(0x3ff);
            let counted = r.read_bool()?;
            let stopped = r.read_bool()?;
            let last = r.read_bool()?;
            let kind = r.read_u32()?;
            let (a, b, c) = (r.read_u32()?, r.read_u32()?, r.read_u32()?);
            let engine = match kind {
                1 => Engine::Sdma { paused: a != 0 },
                2 => Engine::Adma { line: None },
                3 => Engine::Adma {
                    line: Some((a, b, c & 1 != 0, c & 2 != 0)),
                },
                _ => Engine::Pio,
            };
            s.xfer = Some(Transfer {
                dir,
                pos: pos.min(buf.len()),
                buf,
                left: (left != u32::MAX).then_some(left),
                auto_stop,
                block,
                counted,
                engine,
                stopped,
                last,
            });
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.sdhc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x SDHC: an SD Host Controller 3.00 with SDMA and ADMA2, driving a sd.card",
    properties: &[PropertySpec {
        name: "slot",
        kind: ValueKind::Str,
        required: false,
        summary: "the card socket this controller drives, by name (default \"sd0\")",
    }],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Sdhc>> {
    periph::build(props, |r, props| {
        let slot_name = r.or("slot", String::from(crate::dev::sd::DEFAULT_SLOT))?;
        Ok(Sdhc {
            slot: slots::attach(props, &slot_name)?,
            slot_name,
            state: Mutex::with_rank(REGS_RANK, State::new()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN]).prop(PropSchema::new("slot", ValueKind::Str))
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{AddressSpace, RequesterId};
    use crate::dev::sd::card::{BusMode, Identity, IdentityText};

    fn card() -> Arc<SdCard> {
        let id = Identity::new(
            1 << 20,
            true,
            false,
            IdentityText {
                manufacturer: 3,
                oem: "RE",
                product: "RSEMU",
                revision: 0x10,
                serial: 7,
                year: 2024,
                month: 1,
            },
        )
        .unwrap();
        let c = Arc::new(SdCard::with_identity(id, BusMode::Sd, 1).unwrap());
        let image: Vec<u8> = (0..2048u32).map(|i| (i * 7 + 1) as u8).collect();
        c.load_image(0, &image).unwrap();
        c
    }

    fn rig(with_card: bool) -> (Block<Sdhc>, Option<Arc<SdCard>>) {
        let hosts = Arc::new(HostObjects::new());
        let c = with_card.then(card);
        if let Some(c) = &c {
            slots::open(&hosts, "sd0")
                .unwrap()
                .insert(Arc::clone(c))
                .unwrap();
        }
        let b = build(&Props::new().with_hosts(hosts)).unwrap();
        b.poke_n(NISTER, 2, NIST_VALID);
        b.poke_n(EISTER, 2, EIST_VALID);
        (b, c)
    }

    /// Send `cmd` with `arg`, `cr` the rest of `CR`'s low byte.
    fn cmd(b: &Block<Sdhc>, idx: u32, arg: u32, cr: u32) {
        b.poke(ARG1R, arg);
        b.poke_n(CR, 2, idx << 8 | cr);
    }

    /// Bring the card to the transfer state at address 1.
    fn init(b: &Block<Sdhc>) {
        cmd(b, 0, 0, 0);
        cmd(b, 8, 0x1aa, 2);
        for _ in 0..4 {
            cmd(b, 55, 0, 2);
            cmd(b, 41, 0x4030_0000, 2);
        }
        cmd(b, 2, 0, 1);
        cmd(b, 3, 0, 2);
        let rca = b.peek(RR0) >> 16;
        cmd(b, 7, rca << 16, 3);
        b.poke_n(NISTR, 2, 0xffff);
        b.poke_n(EISTR, 2, 0xffff);
    }

    #[test]
    fn capabilities_and_version_are_the_dfps() {
        let (b, _) = rig(false);
        assert_eq!(b.peek(CA0R), CA0R_RESET);
        assert_eq!(b.peek(CA1R), CA1R_RESET);
        assert_eq!(b.peek_n(HCVR, 2), 0x1802);
        assert_eq!(b.peek(PSR) & CARDINS, 0, "an empty socket");
        cmd(&b, 0, 0, 0);
        assert_eq!(b.peek_n(NISTR, 2) & CMDC, CMDC);
        cmd(&b, 8, 0x1aa, 2);
        assert_eq!(b.peek_n(EISTR, 2) & CMDTEO, CMDTEO, "nobody answers");
        assert_eq!(b.peek_n(NISTR, 2) & ERRINT, ERRINT);
    }

    #[test]
    fn a_block_reads_by_pio() {
        let (b, c) = rig(true);
        assert_eq!(b.peek(PSR) & (CARDINS | CARDSS), CARDINS | CARDSS);
        init(&b);
        b.poke_n(BSR, 2, 512);
        b.poke_n(TMR, 2, DTDSEL);
        cmd(&b, 17, 0, 2 | 1 << 5);
        assert_eq!(b.peek_n(NISTR, 2) & (CMDC | BRDRDY), CMDC | BRDRDY);
        assert_eq!(b.peek(PSR) & BUFRDEN, BUFRDEN);
        // A debugger's look consumes nothing.
        assert_eq!(b.debug_peek_n(BDPR, 4), b.debug_peek_n(BDPR, 4));
        let mut got = Vec::new();
        for _ in 0..128 {
            got.extend_from_slice(&b.peek(BDPR).to_le_bytes());
        }
        let mut want = alloc::vec![0u8; 512];
        c.unwrap().read_media(0, &mut want).unwrap();
        assert_eq!(got, want);
        assert_eq!(b.peek_n(NISTR, 2) & TRFC, TRFC);
        assert_eq!(b.peek(PSR) & (CMDINHD | BUFRDEN), 0);
    }

    fn bus() -> Arc<AddressSpace> {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let ram = Arc::new(crate::core::space::RamStore::new(0x1_0000));
        space
            .topology()
            .map(crate::core::space::Region::ram("ram", ram), 0)
            .unwrap();
        space
    }

    #[test]
    fn adma2_reads_two_blocks_through_a_linked_table() {
        let (b, c) = rig(true);
        let space = bus();
        b.attach_bus(&space, RequesterId(1));
        init(&b);
        // Line 0 at 0x100: Tran 512 bytes to 0x1000, Int. Then a Link to
        // 0x200, whose line moves 512 bytes to 0x3000 and Ends.
        let line = |attr: u32, len: u32, addr: u32| {
            let mut v = (len << 16 | attr).to_le_bytes().to_vec();
            v.extend_from_slice(&addr.to_le_bytes());
            v
        };
        let a = crate::core::space::MemAttrs::DEFAULT;
        space.write_bytes(0x100, &line(0x25, 512, 0x1000), a).unwrap();
        space.write_bytes(0x108, &line(0x31, 0, 0x200), a).unwrap();
        space.write_bytes(0x200, &line(0x23, 512, 0x3000), a).unwrap();
        b.poke(ASAR, 0x100);
        b.poke_n(HC1R, 1, 2 << 3);
        b.poke_n(BSR, 2, 512);
        b.poke_n(BCR, 2, 2);
        b.poke_n(TMR, 2, DMAEN | BCEN | 1 << 2 | DTDSEL | MSBSEL);
        cmd(&b, 18, 0, 2 | 1 << 5);
        let n = b.peek_n(NISTR, 2);
        assert_eq!(n & (CMDC | TRFC | DMAINT), CMDC | TRFC | DMAINT, "{n:#x}");
        assert_eq!(b.peek_n(EISTR, 2), 0);
        let mut want = alloc::vec![0u8; 1024];
        c.unwrap().read_media(0, &mut want).unwrap();
        let mut got = alloc::vec![0u8; 512];
        space.read_bytes(0x1000, &mut got, a).unwrap();
        assert_eq!(got, want[..512]);
        space.read_bytes(0x3000, &mut got, a).unwrap();
        assert_eq!(got, want[512..]);
        assert_eq!(b.peek_n(BCR, 2), 0);
    }

    #[test]
    fn sdma_pauses_at_its_boundary_and_resumes_on_ssar() {
        let (b, c) = rig(true);
        let space = bus();
        b.attach_bus(&space, RequesterId(1));
        init(&b);
        // Two blocks into 0x0f00: the 4 KiB boundary at 0x1000 falls in the
        // first block.
        b.poke(SSAR, 0x0f00);
        b.poke_n(BSR, 2, 512);
        b.poke_n(BCR, 2, 2);
        b.poke_n(TMR, 2, DMAEN | BCEN | 1 << 2 | DTDSEL | MSBSEL);
        cmd(&b, 18, 0, 2 | 1 << 5);
        assert_eq!(b.peek_n(NISTR, 2) & (DMAINT | TRFC), DMAINT);
        assert_eq!(b.peek(SSAR), 0x1000);
        b.poke_n(NISTR, 2, DMAINT);
        b.poke(SSAR, 0x1000);
        assert_eq!(b.peek_n(NISTR, 2) & TRFC, TRFC);
        let mut want = alloc::vec![0u8; 1024];
        c.unwrap().read_media(0, &mut want).unwrap();
        let mut got = alloc::vec![0u8; 1024];
        space.read_bytes(0x0f00, &mut got, crate::core::space::MemAttrs::DEFAULT).unwrap();
        assert_eq!(got, want);
    }

    #[test]
    fn a_block_writes_by_pio() {
        let (b, c) = rig(true);
        init(&b);
        b.poke_n(BSR, 2, 512);
        b.poke_n(TMR, 2, 0);
        cmd(&b, 24, 1, 2 | 1 << 5); // block 1: a high-capacity card counts blocks
        assert_eq!(b.peek_n(NISTR, 2) & BWRRDY, BWRRDY);
        for i in 0..128u32 {
            b.poke(BDPR, i);
        }
        assert_eq!(b.peek_n(NISTR, 2) & TRFC, TRFC);
        let mut got = [0u8; 8];
        c.unwrap().read_media(512, &mut got).unwrap();
        assert_eq!(got, [0, 0, 0, 0, 1, 0, 0, 0]);
    }

    #[test]
    fn capabilities_are_writable_only_under_the_key() {
        let (b, _) = rig(false);
        b.poke(CA0R, 0);
        assert_eq!(b.peek(CA0R), CA0R_RESET);
        b.poke(CACR, 0x46 << 8 | 1);
        b.poke(CA0R, 0x1234);
        assert_eq!(b.peek(CA0R), 0x1234);
        assert_eq!(b.peek(CACR), 1, "KEY reads zero");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, _c) = rig(true);
        init(&a);
        a.poke_n(BSR, 2, 512);
        a.poke_n(TMR, 2, DTDSEL);
        cmd(&a, 17, 0, 2 | 1 << 5);
        let _ = a.peek(BDPR);
        let (b, _c2) = rig(true);
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(PSR) & BUFRDEN, BUFRDEN);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(PSR) & BUFRDEN, 0);
    }
}
