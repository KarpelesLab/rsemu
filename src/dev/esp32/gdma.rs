//! The ESP32-S3's general DMA controller, GDMA (`0x6003f000`, 4 KiB).
//!
//! ESP32-S3 TRM v1.8 chapter 3 (GDMA Controller) for what it does;
//! `soc/gdma_reg.h` for every offset, bit and reset value. Five receive and
//! five transmit channels, each connected by `GDMA_PERI_IN_SEL_CHn` /
//! `GDMA_PERI_OUT_SEL_CHn` to one of the peripherals of TRM Table 3.4-1
//! ([`Peripheral`]), each walking a linked list of three-word descriptors
//! (§3.4.1, `dmadesc.rs`).
//!
//! # What is modelled
//!
//! * **Per channel**: `IN_CONF0/1` and `OUT_CONF0/1` — the channel resets
//!   (`*_RST`), `MEM_TRANS_EN`, `*_CHECK_OWNER`, `OUT_AUTO_WRBACK`, the rest
//!   stored; `IN_LINK`/`OUT_LINK` — the descriptor address (the low 20 bits of
//!   an internal-RAM address, so the list is at `0x3fc00000 | ADDR`), `START`,
//!   `STOP` and `RESTART` (self-clearing, §3.4.5), and `PARK`; the
//!   peripheral selection; the priority and weight registers, stored (there
//!   is no arbitration to apply them to, see below).
//! * **The descriptor walk** (§3.4.1, §3.4.6, §3.4.7): the owner check when
//!   `*_CHECK_OWNER` is set and the buffer-address check of §3.4.6
//!   (`0x3fc88000`-`0x3fcfffff` or `0x3c000000`-`0x3dffffff`), either failing
//!   with `*_DSCR_ERR` and halting the channel; receive write-back (owner
//!   cleared, length, `suc_eof`); transmit write-back with
//!   `OUT_AUTO_WRBACK`; `IN_SUC_EOF_DES_ADDR`, `OUT_EOF_DES_ADDR` and
//!   `OUT_EOF_BFR_DES_ADDR`; the restart that re-reads the last descriptor's
//!   next pointer.
//! * **The interrupt quartets** (§3.5): `IN_DONE`, `IN_SUC_EOF`,
//!   `IN_DSCR_ERR`, `IN_DSCR_EMPTY`, and `OUT_DONE`, `OUT_EOF`,
//!   `OUT_DSCR_ERR`, `OUT_TOTAL_EOF`, with `INT_RAW` (also write-one-to-clear,
//!   as the header's `R/WTC/SS` says), `INT_ST`, `INT_ENA`, `INT_CLR`. Each
//!   channel drives its own output, `in-irq0..4` and `out-irq0..4`: the
//!   interrupt matrix's sources 66-70 and 71-75.
//! * **State and debug registers**: `IN_STATE`/`OUT_STATE`'s descriptor
//!   address, `*_DSCR`, `*_DSCR_BF0`, `*_DSCR_BF1` from the walk; the FIFO
//!   status registers read empty, always.
//! * **Memory-to-memory** (§3.4.3): with `MEM_TRANS_EN` on receive channel
//!   `n`, starting either list of pair `n` runs transmit channel `n` into
//!   receive channel `n` at once, carrying each transmit descriptor's EOF.
//!
//! # What is not
//!
//! Time. A transfer is complete when the peripheral's call returns: no
//! bandwidth, no burst, no FIFO levels (they read empty), no channel
//! arbitration (the priorities and weights are stored), and so
//! `OUT_EOF_MODE` makes no difference. The FIFO push/pop debug registers, the
//! external-RAM permission areas and `EXTMEM_REJECT` (§3.4.10, which belongs
//! to the PMS), `IN_ERR_EOF` (UHCI only) and the FIFO overflow interrupts are
//! stored or never raised. The block-size alignment of external-RAM
//! descriptors (§3.4.9) is not checked.
//!
//! # The peripheral seam
//!
//! A peripheral model reaches the controller by name through [`GdmaLink`],
//! a rendezvous host object: the GDMA's `link` property and the
//! peripheral's own property name the same link (default
//! [`DEFAULT_LINK`]), whichever is built first creates it, and the GDMA
//! plugs itself in at realize. The peripheral then:
//!
//! * **receives** — [`GdmaLink::push`] hands bytes to the receive channel
//!   whose `PERI_IN_SEL` names it, with an end-of-frame mark that closes
//!   the descriptor the last byte lands in with `suc_eof` and raises
//!   `IN_SUC_EOF`;
//! * **transmits** — [`GdmaLink::pull`] takes bytes from the transmit channel
//!   whose `PERI_OUT_SEL` names it, never past a descriptor with `suc_eof`,
//!   and says whether the bytes end at one ([`TxChunk::eof`]).
//!
//! Both are synchronous and complete before they return: the bytes are in
//! (or out of) memory, the descriptors written back and the interrupt
//! outputs driven. Call them with no lock of your own held, because they
//! master the bus and drive wires. See [`GdmaLink`] for the details a
//! peripheral author needs.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use super::dmadesc::{self, Rules, Walker, cause};
use super::{Block, OutPin, Window, merge, port_index};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::hosts::{HostKind, HostObjects};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AddressSpace, MemAttrs, MemOps, Region, RegionRef, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::WireSource;
use crate::machine::realize::{BindCtx, Instance};

/// The class name.
pub const CLASS_NAME: &str = "esp32s3.gdma";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

/// Receive channels, and as many transmit channels.
pub const CHANNELS: usize = 5;

/// The distance between two channels' register groups.
pub const CHANNEL_STRIDE: u32 = 0xc0;

/// The high bits of a link address: `*LINK_ADDR` holds the low 20 bits of a
/// descriptor in internal RAM (TRM Register 3.4).
pub const LINK_BASE: u32 = 0x3fc0_0000;

/// The link a GDMA and its peripherals meet at when the machine file names
/// none.
pub const DEFAULT_LINK: &str = "gdma";

/// The kind a link is filed under: a rendezvous, nothing crosses from the
/// host.
pub const KIND: HostKind = HostKind::rendezvous("gdma");

/// Bytes a memory-to-memory start may move before it stops, so that a ring
/// of descriptors on both sides cannot hang the emulator.
const M2M_LIMIT: usize = 1 << 20;

// -- one channel's registers, at n * 0xc0 ----------------------------------

const IN_CONF0: u32 = 0x00;
const IN_CONF1: u32 = 0x04;
const IN_INT_RAW: u32 = 0x08;
const IN_INT_ST: u32 = 0x0c;
const IN_INT_ENA: u32 = 0x10;
const IN_INT_CLR: u32 = 0x14;
const INFIFO_STATUS: u32 = 0x18;
const IN_POP: u32 = 0x1c;
const IN_LINK: u32 = 0x20;
const IN_STATE: u32 = 0x24;
const IN_SUC_EOF_DES_ADDR: u32 = 0x28;
const IN_ERR_EOF_DES_ADDR: u32 = 0x2c;
const IN_DSCR: u32 = 0x30;
const IN_DSCR_BF0: u32 = 0x34;
const IN_DSCR_BF1: u32 = 0x38;
const IN_PERI_SEL: u32 = 0x48;
const OUT_CONF0: u32 = 0x60;
const OUT_CONF1: u32 = 0x64;
const OUT_INT_RAW: u32 = 0x68;
const OUT_INT_ST: u32 = 0x6c;
const OUT_INT_ENA: u32 = 0x70;
const OUT_INT_CLR: u32 = 0x74;
const OUTFIFO_STATUS: u32 = 0x78;
const OUT_LINK: u32 = 0x80;
const OUT_STATE: u32 = 0x84;
const OUT_EOF_DES_ADDR: u32 = 0x88;
const OUT_EOF_BFR_DES_ADDR: u32 = 0x8c;
const OUT_DSCR: u32 = 0x90;
const OUT_DSCR_BF0: u32 = 0x94;
const OUT_DSCR_BF1: u32 = 0x98;
const OUT_PERI_SEL: u32 = 0xa8;

const CONF0_RST: u32 = 1 << 0;
const OUT_AUTO_WRBACK: u32 = 1 << 2;
const MEM_TRANS_EN: u32 = 1 << 4;
const CHECK_OWNER: u32 = 1 << 12;

const LINK_ADDR: u32 = 0x000f_ffff;
const INLINK_AUTO_RET: u32 = 1 << 20;
const INLINK_STOP: u32 = 1 << 21;
const INLINK_START: u32 = 1 << 22;
const INLINK_RESTART: u32 = 1 << 23;
const INLINK_PARK: u32 = 1 << 24;
const OUTLINK_STOP: u32 = 1 << 20;
const OUTLINK_START: u32 = 1 << 21;
const OUTLINK_RESTART: u32 = 1 << 22;
const OUTLINK_PARK: u32 = 1 << 23;

/// `GDMA_IN_DONE_CHn_INT`.
pub const IN_DONE: u32 = 1 << 0;
/// `GDMA_IN_SUC_EOF_CHn_INT`.
pub const IN_SUC_EOF: u32 = 1 << 1;
/// `GDMA_IN_DSCR_ERR_CHn_INT`.
pub const IN_DSCR_ERR: u32 = 1 << 3;
/// `GDMA_IN_DSCR_EMPTY_CHn_INT`.
pub const IN_DSCR_EMPTY: u32 = 1 << 4;
const IN_INT_MASK: u32 = 0x3ff;
/// `GDMA_OUT_DONE_CHn_INT`.
pub const OUT_DONE: u32 = 1 << 0;
/// `GDMA_OUT_EOF_CHn_INT`.
pub const OUT_EOF: u32 = 1 << 1;
/// `GDMA_OUT_DSCR_ERR_CHn_INT`.
pub const OUT_DSCR_ERR: u32 = 1 << 2;
/// `GDMA_OUT_TOTAL_EOF_CHn_INT`.
pub const OUT_TOTAL_EOF: u32 = 1 << 3;
const OUT_INT_MASK: u32 = 0xff;

const EXTMEM_REJECT_INT_RAW: u32 = 0x3fc;
const EXTMEM_REJECT_INT_ST: u32 = 0x400;
const EXTMEM_REJECT_INT_CLR: u32 = 0x408;

/// The FIFO status registers' empty reading (`soc/gdma_reg.h` defaults).
const INFIFO_EMPTY: u32 = 0x0f00_003a;
const OUTFIFO_EMPTY: u32 = 0x0780_002a;
/// `INFIFO_RDATA`'s reset value.
const IN_POP_IDLE: u32 = 0x800;

/// Register offset `reg` of channel `n`.
#[must_use]
pub const fn reg(n: usize, reg: u32) -> u32 {
    n as u32 * CHANNEL_STRIDE + reg
}

/// A peripheral's number in `GDMA_PERI_IN_SEL_CHn` / `GDMA_PERI_OUT_SEL_CHn`
/// (TRM Table 3.4-1). Values 10 to 63 select nothing.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Peripheral(pub u8);

impl Peripheral {
    /// SPI2.
    pub const SPI2: Peripheral = Peripheral(0);
    /// SPI3.
    pub const SPI3: Peripheral = Peripheral(1);
    /// UHCI0 (UART DMA).
    pub const UHCI0: Peripheral = Peripheral(2);
    /// I2S0.
    pub const I2S0: Peripheral = Peripheral(3);
    /// I2S1.
    pub const I2S1: Peripheral = Peripheral(4);
    /// LCD_CAM.
    pub const LCD_CAM: Peripheral = Peripheral(5);
    /// AES.
    pub const AES: Peripheral = Peripheral(6);
    /// SHA.
    pub const SHA: Peripheral = Peripheral(7);
    /// The SAR ADC.
    pub const ADC: Peripheral = Peripheral(8);
    /// RMT.
    pub const RMT: Peripheral = Peripheral(9);
    /// The reset value of the selection registers: no peripheral.
    pub const NONE: Peripheral = Peripheral(0x3f);

    /// Whether this names a peripheral of Table 3.4-1.
    #[must_use]
    pub const fn is_valid(self) -> bool {
        self.0 <= 9
    }
}

/// What [`GdmaLink::pull`] took from a transmit list.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TxChunk {
    /// The bytes, at most what was asked for.
    pub data: Vec<u8>,
    /// The last byte ends a descriptor whose `suc_eof` is set: the end of a
    /// transfer phase (TRM §3.4.1). The pull stopped there.
    pub eof: bool,
}

/// The default registers (`soc/gdma_reg.h`).
fn reset_words() -> Vec<u32> {
    let mut w = alloc::vec![0u32; WORDS];
    for n in 0..CHANNELS {
        let at = |r: u32| (reg(n, r) / 4) as usize;
        w[at(IN_CONF1)] = 0x0000_000c; // INFIFO_FULL_THRS
        w[at(IN_LINK)] = INLINK_AUTO_RET;
        w[at(0x3c)] = 0x0000_0f00; // IN_WIGHT
        w[at(IN_PERI_SEL)] = 0x3f;
        w[at(OUT_CONF0)] = 0x0000_0008; // OUT_EOF_MODE
        w[at(0x9c)] = 0x0000_0f00; // OUT_WIGHT
        w[at(OUT_PERI_SEL)] = 0x3f;
        w[(0x3cc / 4) + 2 * n] = 14; // IN_SRAM_SIZE
        w[(0x3d0 / 4) + 2 * n] = 14; // OUT_SRAM_SIZE
    }
    w[0x3c4 / 4] = 0x0000_0020; // PD_CONF: DMA_RAM_FORCE_PU
    w[0x40c / 4] = 0x0210_1180; // DATE
    w
}

/// §3.4.6: the buffers the GDMA may use.
fn s3_buffer_ok(addr: u32) -> bool {
    (0x3fc8_8000..=0x3fcf_ffff).contains(&addr) || (0x3c00_0000..=0x3dff_ffff).contains(&addr)
}

/// The controller's state and its bus side.
struct Engine {
    /// Every register's stored value, the interrupt raw bits included.
    words: Mutex<Vec<u32>>,
    /// The receive walks. Never locked together with `words`.
    rx: [Mutex<Walker>; CHANNELS],
    /// The transmit walks. Never locked together with `words`.
    tx: [Mutex<Walker>; CHANNELS],
    bus: Mutex<Option<Weak<AddressSpace>>>,
    requester: AtomicU32,
    in_irq: [OutPin; CHANNELS],
    out_irq: [OutPin; CHANNELS],
}

impl fmt::Debug for Engine {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Engine").finish_non_exhaustive()
    }
}

impl Engine {
    fn new() -> Engine {
        Engine {
            words: Mutex::with_rank(LockRank::DEVICE, reset_words()),
            rx: core::array::from_fn(|_| Mutex::with_rank(LockRank::DEVICE, Walker::default())),
            tx: core::array::from_fn(|_| Mutex::with_rank(LockRank::DEVICE, Walker::default())),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            requester: AtomicU32::new(RequesterId::ANONYMOUS.0),
            in_irq: Default::default(),
            out_irq: Default::default(),
        }
    }

    fn word(&self, offset: u32) -> u32 {
        self.words.lock()[(offset / 4) as usize]
    }

    /// The space and the attributes the controller masters it with.
    fn bus(&self) -> Option<(Arc<AddressSpace>, MemAttrs)> {
        let bus = self.bus.lock().as_ref().and_then(Weak::upgrade)?;
        let id = RequesterId(self.requester.load(Ordering::Relaxed));
        Some((bus, MemAttrs::DEFAULT.with_requester(id)))
    }

    fn rx_rules(&self, n: usize) -> Rules {
        Rules {
            check_owner: self.word(reg(n, IN_CONF1)) & CHECK_OWNER != 0,
            buffer_ok: s3_buffer_ok,
            write_back: false,
        }
    }

    fn tx_rules(&self, n: usize) -> Rules {
        let (conf0, conf1) = {
            let w = self.words.lock();
            (
                w[(reg(n, OUT_CONF0) / 4) as usize],
                w[(reg(n, OUT_CONF1) / 4) as usize],
            )
        };
        Rules {
            check_owner: conf1 & CHECK_OWNER != 0,
            buffer_ok: s3_buffer_ok,
            write_back: conf0 & OUT_AUTO_WRBACK != 0,
        }
    }

    /// The lowest receive channel connected to `peri`.
    fn rx_channel(&self, peri: Peripheral) -> Option<usize> {
        if !peri.is_valid() {
            return None;
        }
        let w = self.words.lock();
        (0..CHANNELS).find(|&n| {
            w[(reg(n, IN_PERI_SEL) / 4) as usize] & 0x3f == u32::from(peri.0)
                && w[(reg(n, IN_CONF0) / 4) as usize] & MEM_TRANS_EN == 0
        })
    }

    /// The lowest transmit channel connected to `peri`.
    fn tx_channel(&self, peri: Peripheral) -> Option<usize> {
        if !peri.is_valid() {
            return None;
        }
        let w = self.words.lock();
        (0..CHANNELS).find(|&n| {
            w[(reg(n, OUT_PERI_SEL) / 4) as usize] & 0x3f == u32::from(peri.0)
                && w[(reg(n, IN_CONF0) / 4) as usize] & MEM_TRANS_EN == 0
        })
    }

    fn raise_in(&self, n: usize, causes: u32) {
        let mut bits = 0;
        for (c, b) in [
            (cause::DONE, IN_DONE),
            (cause::EOF, IN_SUC_EOF),
            (cause::DSCR_ERR, IN_DSCR_ERR),
            (cause::DSCR_EMPTY, IN_DSCR_EMPTY),
        ] {
            if causes & c != 0 {
                bits |= b;
            }
        }
        if bits != 0 {
            self.words.lock()[(reg(n, IN_INT_RAW) / 4) as usize] |= bits;
            self.refresh();
        }
    }

    fn raise_out(&self, n: usize, causes: u32) {
        let mut bits = 0;
        for (c, b) in [
            (cause::DONE, OUT_DONE),
            (cause::EOF, OUT_EOF),
            (cause::DSCR_ERR, OUT_DSCR_ERR),
            (cause::TOTAL_EOF, OUT_TOTAL_EOF),
        ] {
            if causes & c != 0 {
                bits |= b;
            }
        }
        if bits != 0 {
            self.words.lock()[(reg(n, OUT_INT_RAW) / 4) as usize] |= bits;
            self.refresh();
        }
    }

    fn receive(&self, n: usize, data: &[u8], eof: bool) -> usize {
        let Some((bus, attrs)) = self.bus() else {
            return 0;
        };
        let rules = self.rx_rules(n);
        let (accepted, causes) = dmadesc::receive(&self.rx[n], &bus, attrs, &rules, data, eof);
        self.raise_in(n, causes);
        accepted
    }

    fn transmit(&self, n: usize, max: usize) -> TxChunk {
        let Some((bus, attrs)) = self.bus() else {
            return TxChunk::default();
        };
        let rules = self.tx_rules(n);
        let (data, eof, causes) = dmadesc::transmit(&self.tx[n], &bus, attrs, &rules, max);
        self.raise_out(n, causes);
        TxChunk { data, eof }
    }

    /// Run pair `n` memory to memory, if its receive side asks for it.
    fn mem_to_mem(&self, n: usize) {
        if self.word(reg(n, IN_CONF0)) & MEM_TRANS_EN == 0 {
            return;
        }
        let mut moved = 0usize;
        while moved < M2M_LIMIT {
            let chunk = self.transmit(n, 4096);
            if chunk.data.is_empty() && !chunk.eof {
                break;
            }
            moved += chunk.data.len().max(1);
            self.receive(n, &chunk.data, chunk.eof);
        }
    }

    /// Drive every interrupt output from the registers. No lock held.
    fn refresh(&self) {
        let (ins, outs) = {
            let w = self.words.lock();
            let level = |n: usize, raw: u32, ena: u32, mask: u32| {
                w[(reg(n, raw) / 4) as usize] & w[(reg(n, ena) / 4) as usize] & mask != 0
            };
            let ins: [bool; CHANNELS] =
                core::array::from_fn(|n| level(n, IN_INT_RAW, IN_INT_ENA, IN_INT_MASK));
            let outs: [bool; CHANNELS] =
                core::array::from_fn(|n| level(n, OUT_INT_RAW, OUT_INT_ENA, OUT_INT_MASK));
            (ins, outs)
        };
        for n in 0..CHANNELS {
            self.in_irq[n].drive(ins[n]);
            self.out_irq[n].drive(outs[n]);
        }
    }

    fn forget(&self) {
        for p in self.in_irq.iter().chain(&self.out_irq) {
            p.forget();
        }
    }

    fn reset(&self) {
        *self.words.lock() = reset_words();
        for w in self.rx.iter().chain(&self.tx) {
            let mut w = w.lock();
            let epoch = w.epoch.wrapping_add(1);
            *w = Walker {
                epoch,
                ..Walker::default()
            };
        }
        self.refresh();
    }

    fn write_in_link(&self, n: usize, value: u32, mask: u32) {
        let addr = {
            let mut w = self.words.lock();
            let slot = &mut w[(reg(n, IN_LINK) / 4) as usize];
            *slot = merge(*slot, value, mask & (LINK_ADDR | INLINK_AUTO_RET));
            *slot & LINK_ADDR
        };
        let bits = value & mask;
        let kick = {
            let mut w = self.rx[n].lock();
            if bits & INLINK_STOP != 0 {
                w.stop();
            }
            if bits & INLINK_START != 0 {
                w.start(LINK_BASE | addr);
            }
            if bits & INLINK_RESTART != 0 {
                w.restart();
            }
            bits & (INLINK_START | INLINK_RESTART) != 0
        };
        if kick {
            self.mem_to_mem(n);
        }
    }

    fn write_out_link(&self, n: usize, value: u32, mask: u32) {
        let addr = {
            let mut w = self.words.lock();
            let slot = &mut w[(reg(n, OUT_LINK) / 4) as usize];
            *slot = merge(*slot, value, mask & LINK_ADDR);
            *slot & LINK_ADDR
        };
        let bits = value & mask;
        let kick = {
            let mut w = self.tx[n].lock();
            if bits & OUTLINK_STOP != 0 {
                w.stop();
            }
            if bits & OUTLINK_START != 0 {
                w.start(LINK_BASE | addr);
            }
            if bits & OUTLINK_RESTART != 0 {
                w.restart();
            }
            bits & (OUTLINK_START | OUTLINK_RESTART) != 0
        };
        if kick {
            self.mem_to_mem(n);
        }
    }
}

impl Block for Engine {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        // Nothing here has a read side effect, so a debug read is a read.
        if offset >= reg(CHANNELS, 0) {
            let w = self.words.lock();
            return match offset {
                EXTMEM_REJECT_INT_ST => {
                    w[(EXTMEM_REJECT_INT_RAW / 4) as usize] & w[(0x404 / 4) as usize] & 1
                }
                EXTMEM_REJECT_INT_CLR => 0,
                _ => w[(offset / 4) as usize],
            };
        }
        let n = (offset / CHANNEL_STRIDE) as usize;
        let r = offset % CHANNEL_STRIDE;
        let walk = |w: &Mutex<Walker>| w.lock().clone();
        match r {
            IN_INT_ST => self.word(reg(n, IN_INT_RAW)) & self.word(reg(n, IN_INT_ENA)),
            OUT_INT_ST => self.word(reg(n, OUT_INT_RAW)) & self.word(reg(n, OUT_INT_ENA)),
            IN_INT_CLR | OUT_INT_CLR => 0,
            INFIFO_STATUS => INFIFO_EMPTY,
            OUTFIFO_STATUS => OUTFIFO_EMPTY,
            IN_POP => IN_POP_IDLE,
            IN_LINK => {
                let park = if self.rx[n].lock().parked() {
                    INLINK_PARK
                } else {
                    0
                };
                self.word(offset) | park
            }
            OUT_LINK => {
                let park = if self.tx[n].lock().parked() {
                    OUTLINK_PARK
                } else {
                    0
                };
                self.word(offset) | park
            }
            IN_STATE | OUT_STATE => {
                let w = walk(if r == IN_STATE {
                    &self.rx[n]
                } else {
                    &self.tx[n]
                });
                let addr = if w.next != 0 { w.next } else { w.current() };
                addr & 0x3_ffff
            }
            IN_SUC_EOF_DES_ADDR => walk(&self.rx[n]).eof_addr,
            IN_ERR_EOF_DES_ADDR => 0,
            OUT_EOF_DES_ADDR => walk(&self.tx[n]).eof_addr,
            OUT_EOF_BFR_DES_ADDR => walk(&self.tx[n]).eof_bfr,
            IN_DSCR => walk(&self.rx[n]).next,
            IN_DSCR_BF0 => walk(&self.rx[n]).current(),
            IN_DSCR_BF1 => walk(&self.rx[n]).prev,
            OUT_DSCR => walk(&self.tx[n]).next,
            OUT_DSCR_BF0 => walk(&self.tx[n]).current(),
            OUT_DSCR_BF1 => walk(&self.tx[n]).prev,
            _ => self.word(offset),
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        if offset >= reg(CHANNELS, 0) {
            {
                let mut w = self.words.lock();
                match offset {
                    EXTMEM_REJECT_INT_RAW | EXTMEM_REJECT_INT_CLR => {
                        w[(EXTMEM_REJECT_INT_RAW / 4) as usize] &= !(value & mask);
                    }
                    0x3f4 | 0x3f8 | EXTMEM_REJECT_INT_ST => {}
                    _ => {
                        let slot = &mut w[(offset / 4) as usize];
                        *slot = merge(*slot, value, mask);
                    }
                }
            }
            return;
        }
        let n = (offset / CHANNEL_STRIDE) as usize;
        let r = offset % CHANNEL_STRIDE;
        match r {
            IN_INT_RAW | IN_INT_CLR => {
                self.words.lock()[(reg(n, IN_INT_RAW) / 4) as usize] &= !(value & mask);
                self.refresh();
            }
            OUT_INT_RAW | OUT_INT_CLR => {
                self.words.lock()[(reg(n, OUT_INT_RAW) / 4) as usize] &= !(value & mask);
                self.refresh();
            }
            IN_INT_ENA | OUT_INT_ENA => {
                {
                    let mut w = self.words.lock();
                    let slot = &mut w[(offset / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
                self.refresh();
            }
            IN_LINK => self.write_in_link(n, value, mask),
            OUT_LINK => self.write_out_link(n, value, mask),
            IN_CONF0 | OUT_CONF0 => {
                {
                    let mut w = self.words.lock();
                    let slot = &mut w[(offset / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
                if value & mask & CONF0_RST != 0 {
                    let walker = if r == IN_CONF0 {
                        &self.rx[n]
                    } else {
                        &self.tx[n]
                    };
                    walker.lock().reset();
                }
            }
            // Read-only: status, state, descriptor addresses, POP's data.
            IN_INT_ST | OUT_INT_ST | INFIFO_STATUS | OUTFIFO_STATUS | IN_STATE | OUT_STATE
            | IN_SUC_EOF_DES_ADDR | IN_ERR_EOF_DES_ADDR | OUT_EOF_DES_ADDR
            | OUT_EOF_BFR_DES_ADDR | IN_DSCR | IN_DSCR_BF0 | IN_DSCR_BF1 | OUT_DSCR
            | OUT_DSCR_BF0 | OUT_DSCR_BF1 => {}
            _ => {
                let mut w = self.words.lock();
                let slot = &mut w[(offset / 4) as usize];
                *slot = merge(*slot, value, mask);
            }
        }
    }
}

/// Where a peripheral model meets the GDMA: a named rendezvous.
///
/// # For a peripheral author
///
/// Take a property naming the link (call it `dma`, default
/// [`DEFAULT_LINK`]) and open it in `new` with [`attach`]; keep the
/// `Arc<GdmaLink>`. Nothing is plugged in until the GDMA realizes, and a link
/// no GDMA ever plugs into accepts nothing and yields nothing, so a
/// peripheral works (without DMA) on a board that has no GDMA.
///
/// Name yourself with your [`Peripheral`] number. The guest connects a
/// channel to you by writing that number into `GDMA_PERI_IN_SEL_CHn` (for
/// [`push`](GdmaLink::push)) or `GDMA_PERI_OUT_SEL_CHn` (for
/// [`pull`](GdmaLink::pull)); the lowest-numbered channel so set is used,
/// and none is while the guest has selected none. Ask
/// [`rx_armed`](GdmaLink::rx_armed) / [`tx_armed`](GdmaLink::tx_armed)
/// whether a started list is waiting, if your model needs to know before it
/// commits data (a SPI transaction with DMA enabled does).
///
/// Every call is synchronous and complete when it returns — memory written
/// or read, descriptors written back, `IN_*`/`OUT_*` interrupts raised and
/// driven. Call with **no lock of your own held**: the GDMA masters the bus
/// and drives its interrupt wires from inside the call. The GDMA models no
/// bandwidth; pace the calls yourself on your own clock (a line, a word, a
/// transaction at a time) if the guest can see the difference.
///
/// Receive: [`push`](GdmaLink::push) stores bytes and returns how many were
/// stored. Fewer than given means the list ran out (`IN_DSCR_EMPTY` was
/// raised), a descriptor failed its checks (`IN_DSCR_ERR`, the channel has
/// halted), or no started channel is connected to you; the rest is dropped,
/// as a peripheral's FIFO overflows on silicon. `eof = true` marks the end
/// of a frame or transfer: the descriptor the last byte lands in is closed
/// with `suc_eof` and `IN_SUC_EOF` is raised, so pass it with the last bytes
/// rather than in a separate empty call (an empty call with `eof` closes the
/// descriptor in use, or takes the next one and closes it empty).
///
/// Transmit: [`pull`](GdmaLink::pull) returns at most `max` bytes and never
/// crosses a descriptor whose `suc_eof` is set; [`TxChunk::eof`] says the
/// bytes end at one (and `OUT_EOF`/`OUT_TOTAL_EOF` were raised). A short
/// chunk without `eof` means the list ran dry, is not started, or no channel
/// is connected to you. Pull again after an EOF to start on the next
/// descriptor, if the list goes on.
pub struct GdmaLink {
    engine: Mutex<Option<Weak<Engine>>>,
}

impl fmt::Debug for GdmaLink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("GdmaLink")
            .field("plugged", &self.attached())
            .finish()
    }
}

impl Default for GdmaLink {
    fn default() -> GdmaLink {
        GdmaLink::new()
    }
}

impl GdmaLink {
    /// A link no GDMA is plugged into yet.
    #[must_use]
    pub fn new() -> GdmaLink {
        GdmaLink {
            engine: Mutex::with_rank(LockRank::LEAF, None),
        }
    }

    fn plug(&self, engine: &Arc<Engine>) {
        *self.engine.lock() = Some(Arc::downgrade(engine));
    }

    fn engine(&self) -> Option<Arc<Engine>> {
        self.engine.lock().as_ref().and_then(Weak::upgrade)
    }

    /// Whether a GDMA is plugged in.
    #[must_use]
    pub fn attached(&self) -> bool {
        self.engine().is_some()
    }

    /// The receive channel connected to `peri`, if any.
    #[must_use]
    pub fn rx_channel(&self, peri: Peripheral) -> Option<usize> {
        self.engine()?.rx_channel(peri)
    }

    /// The transmit channel connected to `peri`, if any.
    #[must_use]
    pub fn tx_channel(&self, peri: Peripheral) -> Option<usize> {
        self.engine()?.tx_channel(peri)
    }

    /// Whether the receive channel connected to `peri` is started, not
    /// halted, and has not run off the end of its list.
    #[must_use]
    pub fn rx_armed(&self, peri: Peripheral) -> bool {
        self.engine()
            .and_then(|e| e.rx_channel(peri).map(|n| !e.rx[n].lock().parked()))
            .unwrap_or(false)
    }

    /// Whether the transmit channel connected to `peri` is started, not
    /// halted, and has not run off the end of its list.
    #[must_use]
    pub fn tx_armed(&self, peri: Peripheral) -> bool {
        self.engine()
            .and_then(|e| e.tx_channel(peri).map(|n| !e.tx[n].lock().parked()))
            .unwrap_or(false)
    }

    /// Store `data`, received by `peri`, through its receive channel; with
    /// `eof`, the last byte ends a frame. Returns the bytes stored. See the
    /// type's documentation.
    pub fn push(&self, peri: Peripheral, data: &[u8], eof: bool) -> usize {
        let Some(e) = self.engine() else {
            return 0;
        };
        match e.rx_channel(peri) {
            Some(n) => e.receive(n, data, eof),
            None => 0,
        }
    }

    /// Take up to `max` bytes for `peri` to send from its transmit channel.
    /// See the type's documentation.
    pub fn pull(&self, peri: Peripheral, max: usize) -> TxChunk {
        let Some(e) = self.engine() else {
            return TxChunk::default();
        };
        match e.tx_channel(peri) {
            Some(n) => e.transmit(n, max),
            None => TxChunk::default(),
        }
    }
}

/// The link `name` in the build `props` belong to, creating it on first
/// mention; a `Props` of no build gets a private one.
///
/// # Errors
///
/// [`Error::Config`] if the name is already another kind of object.
pub fn attach(props: &Props, name: &str) -> Result<Arc<GdmaLink>> {
    props.host(KIND, name, GdmaLink::new)
}

/// The link `name` in `hosts`, creating it on first mention.
///
/// # Errors
///
/// As [`attach`].
pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<GdmaLink>> {
    hosts.open(KIND, name, GdmaLink::new)
}

/// The ESP32-S3 GDMA controller.
pub struct Gdma {
    engine: Arc<Engine>,
    link: Arc<GdmaLink>,
    region: RegionRef,
}

impl fmt::Debug for Gdma {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Gdma").finish_non_exhaustive()
    }
}

impl Gdma {
    /// Build one from properties: `link`, the name its peripherals meet it
    /// by (default [`DEFAULT_LINK`]). The space it masters is the object's
    /// `space = …`.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on an unknown property; [`Error::Config`] if the
    /// link name is another kind of host object.
    pub fn new(props: &Props) -> Result<Gdma> {
        let mut r = props.reader();
        let name = r.or_str("link", DEFAULT_LINK)?.to_string();
        r.finish()?;
        Ok(Gdma::with_link(attach(props, &name)?))
    }

    /// A controller that will plug into `link` at realize.
    #[must_use]
    pub fn with_link(link: Arc<GdmaLink>) -> Gdma {
        let engine = Arc::new(Engine::new());
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&engine))) as Arc<dyn MemOps>,
        ));
        Gdma {
            engine,
            link,
            region,
        }
    }

    /// The link its peripherals reach it by.
    #[must_use]
    pub fn link(&self) -> &Arc<GdmaLink> {
        &self.link
    }

    /// Give it the space it masters (what `bind` does from a machine file).
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        *self.engine.bus.lock() = Some(Arc::downgrade(space));
    }

    /// Plug into the link now (what `realize` does).
    pub fn plug(&self) {
        self.link.plug(&self.engine);
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.engine.read(offset & !3, true)
    }

    /// A register write, as the guest makes it.
    pub fn poke(&self, offset: u32, value: u32) {
        self.engine.write(offset & !3, value, !0);
    }
}

/// The `esp32s3.gdma` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 GDMA (TRM ch. 3): five RX and five TX channels walking linked-list \
              descriptors for SPI2/3, I2S, LCD_CAM, AES, SHA and the rest, plus memory to memory",
    properties: &[PropertySpec {
        name: "link",
        kind: ValueKind::Str,
        required: false,
        summary: "the name its peripherals reach it by (default \"gdma\")",
    }],
    construct: |props| Ok(Box::new(Gdma::new(props)?)),
};

impl Device for Gdma {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.plug();
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.engine.reset();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if let Some(n) = port_index(port, "in-irq", CHANNELS) {
            self.engine.in_irq[n].connect(source);
        } else if let Some(n) = port_index(port, "out-irq", CHANNELS) {
            self.engine.out_irq[n].connect(source);
        } else {
            return Err(super::no_port(
                CLASS_NAME,
                port,
                "`in-irq0`..`in-irq4` and `out-irq0`..`out-irq4`",
            ));
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.engine.forget();
        self.engine.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let words = self.engine.words.lock().clone();
        w.write_seq_len(words.len() as u64)?;
        for v in words {
            w.write_u32(v)?;
        }
        for walker in self.engine.rx.iter().chain(&self.engine.tx) {
            let walker = walker.lock().clone();
            walker.save(w)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let n = r.read_seq_len(4)?;
        if n != WORDS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {WORDS}"
            )));
        }
        let mut words = Vec::with_capacity(WORDS);
        for _ in 0..WORDS {
            words.push(r.read_u32()?);
        }
        let mut walkers = Vec::with_capacity(2 * CHANNELS);
        for _ in 0..2 * CHANNELS {
            walkers.push(Walker::load(r)?);
        }
        *self.engine.words.lock() = words;
        for (slot, w) in self.engine.rx.iter().chain(&self.engine.tx).zip(walkers) {
            *slot.lock() = w;
        }
        self.engine.forget();
        self.engine.refresh();
        Ok(())
    }
}

impl Instance for Gdma {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the GDMA is a bus master and needs the space it moves data in (`space = mem`)",
            ),
        })?;
        self.attach_space(space);
        self.engine
            .requester
            .store(ctx.requester().0, Ordering::Relaxed);
        Ok(())
    }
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gdma::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut s = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("link", ValueKind::Str))
        .region("")
        .region("regs");
    for n in 0..CHANNELS {
        s = s.port(alloc::format!("in-irq{n}"), PortDir::Out);
        s = s.port(alloc::format!("out-irq{n}"), PortDir::Out);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::RamStore;
    use crate::core::value::Width;
    use crate::dev::esp32::dmadesc::{OWNER, SUC_EOF};
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    const RAM: u32 = 0x3fc8_8000;

    fn board() -> (Gdma, Arc<AddressSpace>) {
        let ram = Arc::new(RamStore::new(0x1_0000));
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", ram), u64::from(RAM))
            .unwrap();
        let g = Gdma::with_link(Arc::new(GdmaLink::new()));
        g.attach_space(&space);
        g.plug();
        (g, space)
    }

    fn put(s: &AddressSpace, addr: u32, v: u32) {
        s.write(u64::from(addr), Width::U32, u64::from(v), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn get(s: &AddressSpace, addr: u32) -> u32 {
        s.read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
            .unwrap() as u32
    }

    /// A descriptor at `at`: `dw0`, a buffer, the next.
    fn dscr(s: &AddressSpace, at: u32, dw0: u32, buf: u32, next: u32) {
        put(s, at, dw0);
        put(s, at + 4, buf);
        put(s, at + 8, next);
    }

    #[test]
    fn a_peripheral_push_walks_the_list_writes_back_and_interrupts() {
        let (g, s) = board();
        let irq = Probe::new();
        g.connect("in-irq2", probe_wire(&irq)).unwrap();
        g.announce("");
        dscr(&s, RAM, OWNER | 8, RAM + 0x100, RAM + 0x10);
        dscr(&s, RAM + 0x10, OWNER | 8, RAM + 0x108, 0);
        let link = Arc::clone(g.link());
        assert_eq!(
            link.push(Peripheral::LCD_CAM, &[1, 2, 3], false),
            0,
            "unrouted"
        );
        g.poke(reg(2, IN_PERI_SEL), u32::from(Peripheral::LCD_CAM.0));
        g.poke(reg(2, IN_CONF1), CHECK_OWNER);
        g.poke(reg(2, IN_INT_ENA), IN_SUC_EOF | IN_DSCR_EMPTY);
        assert_eq!(link.rx_channel(Peripheral::LCD_CAM), Some(2));
        assert!(!link.rx_armed(Peripheral::LCD_CAM));
        assert_ne!(g.peek(reg(2, IN_LINK)) & INLINK_PARK, 0);
        g.poke(reg(2, IN_LINK), INLINK_START | (RAM & LINK_ADDR));
        assert!(link.rx_armed(Peripheral::LCD_CAM));
        assert_eq!(g.peek(reg(2, IN_LINK)) & INLINK_START, 0, "self-clearing");

        let data: Vec<u8> = (1..=12).collect();
        assert_eq!(link.push(Peripheral::LCD_CAM, &data, true), 12);
        assert_eq!(get(&s, RAM), (8 << 12) | 8, "full, owner cleared");
        assert_eq!(get(&s, RAM + 0x10), SUC_EOF | (4 << 12) | 8);
        assert_eq!(get(&s, RAM + 0x100), 0x0403_0201);
        assert_eq!(get(&s, RAM + 0x108), 0x0c0b_0a09);
        assert_eq!(g.peek(reg(2, IN_INT_RAW)), IN_DONE | IN_SUC_EOF);
        assert_eq!(g.peek(reg(2, IN_INT_ST)), IN_SUC_EOF);
        assert_eq!(g.peek(reg(2, IN_SUC_EOF_DES_ADDR)), RAM + 0x10);
        assert!(irq.high());
        g.poke(reg(2, IN_INT_CLR), IN_SUC_EOF);
        assert!(!irq.high());

        assert_eq!(link.push(Peripheral::LCD_CAM, &[9], false), 0);
        assert_eq!(g.peek(reg(2, IN_INT_RAW)) & IN_DSCR_EMPTY, IN_DSCR_EMPTY);
        assert!(irq.high());
        assert!(!link.rx_armed(Peripheral::LCD_CAM));
    }

    #[test]
    fn a_bad_buffer_or_owner_is_a_descriptor_error() {
        let (g, s) = board();
        g.poke(reg(0, IN_PERI_SEL), u32::from(Peripheral::SPI2.0));
        dscr(&s, RAM, OWNER | 8, 0x4000_0000, 0);
        g.poke(reg(0, IN_LINK), INLINK_START | (RAM & LINK_ADDR));
        assert_eq!(g.link().push(Peripheral::SPI2, &[1], false), 0);
        assert_eq!(g.peek(reg(0, IN_INT_RAW)), IN_DSCR_ERR, "outside §3.4.6");

        g.poke(reg(0, OUT_PERI_SEL), u32::from(Peripheral::SPI2.0));
        g.poke(reg(0, OUT_CONF1), CHECK_OWNER);
        dscr(&s, RAM + 0x20, (4 << 12) | 4, RAM + 0x100, 0);
        g.poke(reg(0, OUT_LINK), OUTLINK_START | ((RAM + 0x20) & LINK_ADDR));
        let chunk = g.link().pull(Peripheral::SPI2, 16);
        assert!(chunk.data.is_empty() && !chunk.eof);
        assert_eq!(g.peek(reg(0, OUT_INT_RAW)), OUT_DSCR_ERR, "CPU-owned");
    }

    #[test]
    fn a_pull_stops_at_eof_and_writes_back_when_asked() {
        let (g, s) = board();
        g.poke(reg(1, OUT_PERI_SEL), u32::from(Peripheral::SPI3.0));
        g.poke(reg(1, OUT_CONF0), OUT_AUTO_WRBACK);
        put(&s, RAM + 0x100, 0x4433_2211);
        put(&s, RAM + 0x104, 0x8877_6655);
        dscr(
            &s,
            RAM,
            OWNER | SUC_EOF | (5 << 12) | 8,
            RAM + 0x100,
            RAM + 0x10,
        );
        dscr(&s, RAM + 0x10, OWNER | (2 << 12) | 4, RAM + 0x104, 0);
        g.poke(reg(1, OUT_LINK), OUTLINK_START | (RAM & LINK_ADDR));
        let link = g.link();
        assert!(link.tx_armed(Peripheral::SPI3));
        let c = link.pull(Peripheral::SPI3, 64);
        assert_eq!(c.data, alloc::vec![0x11, 0x22, 0x33, 0x44, 0x55]);
        assert!(c.eof);
        assert_eq!(get(&s, RAM) & OWNER, 0, "written back");
        assert_eq!(g.peek(reg(1, OUT_EOF_DES_ADDR)), RAM);
        assert_eq!(g.peek(reg(1, OUT_EOF_BFR_DES_ADDR)), RAM + 0x100);
        assert_eq!(
            g.peek(reg(1, OUT_INT_RAW)),
            OUT_DONE | OUT_EOF | OUT_TOTAL_EOF
        );
        let c = link.pull(Peripheral::SPI3, 64);
        assert_eq!((c.data, c.eof), (alloc::vec![0x55, 0x66], false));
        assert!(!link.tx_armed(Peripheral::SPI3), "the list ended");
    }

    #[test]
    fn memory_to_memory_carries_the_transmit_eof() {
        let (g, s) = board();
        for i in 0..4 {
            put(&s, RAM + 0x200 + 4 * i, 0x0101_0101 * (i + 1));
        }
        dscr(&s, RAM, OWNER | SUC_EOF | (16 << 12) | 16, RAM + 0x200, 0);
        dscr(&s, RAM + 0x20, OWNER | 32, RAM + 0x300, 0);
        g.poke(reg(3, IN_CONF0), MEM_TRANS_EN);
        g.poke(reg(3, IN_LINK), INLINK_START | ((RAM + 0x20) & LINK_ADDR));
        g.poke(reg(3, OUT_LINK), OUTLINK_START | (RAM & LINK_ADDR));
        for i in 0..4 {
            assert_eq!(get(&s, RAM + 0x300 + 4 * i), 0x0101_0101 * (i + 1));
        }
        assert_eq!(get(&s, RAM + 0x20), SUC_EOF | (16 << 12) | 32);
        assert_eq!(g.peek(reg(3, IN_INT_RAW)), IN_DONE | IN_SUC_EOF);
        assert_eq!(g.peek(reg(3, OUT_INT_RAW)) & OUT_TOTAL_EOF, OUT_TOTAL_EOF);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (g, s) = board();
        g.poke(reg(4, IN_PERI_SEL), 3);
        g.poke(reg(4, IN_INT_ENA), 0x1f);
        dscr(&s, RAM, OWNER | 64, RAM + 0x100, 0);
        g.poke(reg(4, IN_LINK), INLINK_START | (RAM & LINK_ADDR));
        assert_eq!(g.link().push(Peripheral::I2S0, &[1, 2, 3], false), 3);
        let (restored, _s2) = board();
        snapshot_round_trip(&g, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(reg(4, IN_DSCR_BF0)), RAM);
        assert_eq!(restored.peek(reg(4, IN_INT_ENA)), 0x1f);
        assert_eq!(restored.peek(0x40c), 0x0210_1180);
    }
}
