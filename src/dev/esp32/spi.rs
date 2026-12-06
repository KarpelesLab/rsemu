//! The SPI controllers as masters: user-defined transactions, the flash
//! commands, and the ESP32's SPI DMA.
//!
//! # Three register layouts, one transaction engine
//!
//! * `layout = "esp32"` — every ESP32 SPI controller (SPI0/1, the flash's,
//!   and SPI2/3, the general-purpose ones) has one register map (ESP32 TRM
//!   v5.9 chapter 20; `soc/spi_reg.h`).
//! * `layout = "esp32s3"` — the S3's general-purpose SPI2/SPI3 (TRM v1.8
//!   chapter 30, "GP-SPI"; `soc/spi_reg.h`).
//! * `layout = "esp32s3-mem"` — the S3's memory SPI controllers SPI0/SPI1
//!   (TRM v1.8 chapter 30's "SPI0 and SPI1"; `soc/spi_mem_reg.h`).
//!
//! # A user transaction (`SPI_USR`)
//!
//! Writing `SPI_USR` (ESP32 and the S3's memory controllers: `SPI_CMD`
//! bit 18; the S3's GP-SPI: bit 24) runs the phases `SPI_USER` enables, in
//! order, with the chip select of the first `CSn_DIS` bit that is clear held
//! for the whole transaction:
//!
//! * **command** (`USR_COMMAND`): `USR_COMMAND_BITLEN + 1` bits of
//!   `USR_COMMAND_VALUE`, low byte first — the order in which the value's
//!   bytes leave the controller — in whole bytes: a command phase shorter
//!   than a byte is a delay ESP-IDF's PSRAM driver inserts at 80 MHz ("this
//!   two bits is used to delay 2 clock cycle", `esp_psram_impl_quad.c`),
//!   which a model with no clock skew does without;
//! * **address** (`USR_ADDR`): `USR_ADDR_BITLEN + 1` bits of `SPI_ADDR`,
//!   most significant first. On the ESP32 the register holds the address
//!   MSB-aligned (the low bits of a short address are unused); on the S3 it
//!   is the value itself;
//! * **dummy** (`USR_DUMMY`): `USR_DUMMY_CYCLELEN + 1` cycles, clocked as
//!   zero bytes, rounded *down* to whole bytes: the cycles past a whole byte
//!   are the input-delay compensation ESP-IDF adds at speed (`extra_dummy`,
//!   from `hal/spi_flash_hal.c`'s `get_dummy_n`), which on silicon absorbs
//!   the pads' delay and in a model without that delay would shift every
//!   byte read by a bit;
//! * **write data** (`USR_MOSI`): the MOSI bit length, from `W0` upward (or
//!   `W8` with `USR_MOSI_HIGHPART`), byte 0 of `W0` first — or, on the
//!   ESP32 with an out-link started, from SPI DMA;
//! * **read data** (`USR_MISO`): into `W0` upward (or `W8`), or the ESP32's
//!   SPI DMA in-link. With `DOUTDIN` (full duplex) the bytes read while
//!   writing are what lands in the buffer.
//!
//! The transaction then clears `SPI_USR` and signals done: the ESP32's
//! `SPI_SLAVE.TRANS_DONE` (an interrupt with `INT_EN` bit 4, its reset
//! value), the S3's `SPI_TRANS_DONE_INT_RAW` in the GP-SPI's DMA interrupt
//! quartet. It completes **in the write that started it**: the bit clock
//! is not modelled, so a transfer takes no virtual time.
//!
//! # The flash commands (`SPI_CMD`'s upper bits, SPI0/1 on both parts)
//!
//! `FLASH_READ` (31), `FLASH_WREN` (30), `FLASH_WRDI` (29), `FLASH_RDID`
//! (28), `FLASH_RDSR` (27), `FLASH_WRSR` (26), `FLASH_PP` (25), `FLASH_SE`
//! (24), `FLASH_BE` (23), `FLASH_CE` (22), `FLASH_DP` (21), `FLASH_RES` (20)
//! send the flash's standard opcodes (`06h`, `04h`, `9Fh`, `05h`, `01h`,
//! `02h`, `20h`, `D8h`, `C7h`, `B9h`, `ABh`; `03h` for a read) with a 24-bit
//! address from `SPI_ADDR` bits 23:0 where the opcode takes one. A page
//! program sends `SPI_ADDR` bits 31:24 bytes from `W0`; `RDSR` and `RDID`
//! answer into `RD_STATUS` and `W0`; `WRSR` sends `RD_STATUS`'s low byte.
//! The command bit clears when done. The flash part (`flash.spinor`) applies
//! its own rules — write enable, busy, protection — as on the board.
//!
//! # The ESP32's SPI DMA (TRM v5.9 §2.5, the linked lists of §2.3)
//!
//! `SPI_DMA_OUT_LINK.OUTLINK_START` with `OUTLINK_ADDR` (20 bits of an
//! address in `0x3ff0_0000`..) arms an out-link: the next transaction's write
//! data comes from the descriptors — owner/eof/length/size, buffer, next —
//! walked until `eof`, with `OUT_DONE`, `OUT_EOF` and `OUT_TOTAL_EOF` raised
//! and the owner bits handed back to the CPU. `INLINK_START` likewise takes
//! the read data into the in-link's buffers, with `IN_DONE` and `IN_SUC_EOF`.
//! The DMA interrupt quartet is at `0x110`. The device masters the address
//! space named by `space` for this.
//!
//! # The S3's GP-SPI DMA (TRM v1.8 §30.5, through GDMA, chapter 3)
//!
//! With `dma = "gdma"` (and `dma-peripheral` 0 for SPI2, 1 for SPI3), a
//! transaction with `SPI_DMA_CONF.DMA_TX_ENA` (bit 28) set pulls its write
//! data from the GDMA TX channel whose `PERI_OUT_SEL` names the controller,
//! until the phase's length or the list's `suc_eof`; with `DMA_RX_ENA` (bit
//! 27) its read data is pushed into the RX channel, closing the descriptor
//! with `suc_eof`. The GDMA walks the descriptors, writes them back and
//! raises its own interrupts.
//!
//! Everything else — clock dividers, the I/O modes (dual/quad lines are
//! carried to the slave, but bit timing is not), slave mode, CRC — is
//! stored.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use super::gdma::{self, GdmaLink, Peripheral};
use super::{Block, IntBits, OutPin, Window, merge};
use crate::bus::spi::{ChipSelect, Lines, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AddressSpace, MemAttrs, MemOps, Region, RegionRef, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::WireSource;
use crate::machine::{BindCtx, Instance};

/// The class name.
pub const CLASS_NAME: &str = "esp32.spi";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x400;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

/// Which register map.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Layout {
    /// The ESP32's SPI0–3.
    Esp32,
    /// The ESP32-S3's GP-SPI2/3.
    Esp32S3,
    /// The ESP32-S3's memory SPI0/1.
    Esp32S3Mem,
}

impl Layout {
    /// Every spelling a machine file may use.
    pub const NAMES: &'static [&'static str] = &["esp32", "esp32s3", "esp32s3-mem"];

    fn from_name(name: &str) -> Layout {
        match name {
            "esp32s3" => Layout::Esp32S3,
            "esp32s3-mem" => Layout::Esp32S3Mem,
            _ => Layout::Esp32,
        }
    }
}

/// Where a layout's registers and fields are.
#[derive(Debug, Clone, Copy)]
struct Map {
    usr_bit: u32,
    flash_cmds: bool,
    addr: u32,
    user: u32,
    user1: u32,
    user2: u32,
    /// `(MOSI length register, MISO length register, field mask)`.
    dlen: (u32, u32, u32),
    addr_bitlen_shift: u32,
    dummy_mask: u32,
    msb_aligned: bool,
    /// The register holding `CSn_DIS`, and how many.
    cs_dis: (u32, u8),
    rd_status: Option<u32>,
    w0: u32,
    /// The ESP32's `SPI_SLAVE` (`TRANS_DONE` bit 4).
    slave: Option<u32>,
    /// The S3's DMA interrupt quartet: `(ena, clr, raw, st)`.
    s3_ints: Option<(u32, u32, u32, u32)>,
    /// The ESP32's SPI DMA.
    esp32_dma: bool,
    date: (u32, u32),
    resets: &'static [(u32, u32)],
}

const ESP32_MAP: Map = Map {
    usr_bit: 18,
    flash_cmds: true,
    addr: 0x04,
    user: 0x1c,
    user1: 0x20,
    user2: 0x24,
    dlen: (0x28, 0x2c, 0x00ff_ffff),
    addr_bitlen_shift: 26,
    dummy_mask: 0xff,
    msb_aligned: true,
    cs_dis: (0x34, 3),
    rd_status: Some(0x10),
    w0: 0x80,
    slave: Some(0x38),
    s3_ints: None,
    esp32_dma: true,
    date: (0x3fc, 0x0160_4270),
    // `soc/spi_reg.h` reset values: CTRL, CTRL1, CTRL2, CLOCK, USER
    // (USR_COMMAND, CS_HOLD), USER1 (24-bit address, 8 dummy cycles), USER2
    // (8-bit command), PIN (CS1/CS2 disabled), SLAVE (INT_EN bit 4), SLAVE1,
    // CACHE_SCTRL, EXT0, EXT1, DMA_CONF.
    resets: &[
        (0x008, 0x0020_a400),
        (0x00c, 0x5fff_0000),
        (0x014, 0x0000_0011),
        (0x018, 0x8000_3043),
        (0x01c, 0x8000_0040),
        (0x020, 0x5c00_0007),
        (0x024, 0x7000_0000),
        (0x034, 0x0000_0006),
        (0x038, 0x0000_0200),
        (0x03c, 0x0200_0000),
        (0x054, 0x15c0_4030),
        (0x0f0, 0x800a_0050),
        (0x0f4, 0x800f_0000),
        (0x100, 0x0000_0200),
    ],
};

const S3_MAP: Map = Map {
    usr_bit: 24,
    flash_cmds: false,
    addr: 0x04,
    user: 0x10,
    user1: 0x14,
    user2: 0x18,
    dlen: (0x1c, 0x1c, 0x0003_ffff),
    addr_bitlen_shift: 27,
    dummy_mask: 0xff,
    msb_aligned: false,
    cs_dis: (0x20, 6),
    rd_status: None,
    w0: 0x98,
    slave: None,
    s3_ints: Some((0x34, 0x38, 0x3c, 0x40)),
    esp32_dma: false,
    date: (0xf0, 0x0210_1190),
    resets: &[
        (0x008, 0x003c_0000),
        (0x00c, 0x8000_3043),
        (0x010, 0x8000_00c0),
        (0x014, 0xb841_0007),
        (0x018, 0x7800_0000),
        (0x020, 0x0000_003e),
        (0x030, 0x0000_0003),
        (0x0e0, 0x0280_0000),
    ],
};

const S3_MEM_MAP: Map = Map {
    usr_bit: 18,
    flash_cmds: true,
    addr: 0x04,
    user: 0x18,
    user1: 0x1c,
    user2: 0x20,
    dlen: (0x24, 0x28, 0x3ff),
    addr_bitlen_shift: 26,
    dummy_mask: 0x3f,
    msb_aligned: false,
    cs_dis: (0x34, 2),
    rd_status: Some(0x2c),
    w0: 0x58,
    slave: None,
    s3_ints: None,
    esp32_dma: false,
    date: (0x3fc, 0x0210_1040),
    resets: &[
        (0x008, 0x002c_a000),
        (0x00c, 0x0000_0ffc),
        (0x010, 0x0000_2c21),
        (0x014, 0x0003_0103),
        (0x018, 0x8000_0000),
        (0x01c, 0x5c00_0007),
        (0x020, 0x7000_0000),
        (0x034, 0x0000_0002),
        (0x038, 0xffff_ffff),
        (0x040, 0x0055_c070),
        (0x050, 0x0003_0103),
        (0x098, 0x0000_0014),
        (0x0a0, 0x0000_eaf4),
        (0x0cc, 0x0000_000a),
        (0x0dc, 0x0000_b084),
        (0x0e0, 0x0000_3020),
        (0x0e4, 0x0000_3020),
        (0x0e8, 0x0000_0001),
    ],
};

const fn map(layout: Layout) -> Map {
    match layout {
        Layout::Esp32 => ESP32_MAP,
        Layout::Esp32S3 => S3_MAP,
        Layout::Esp32S3Mem => S3_MEM_MAP,
    }
}

/// `SPI_CTRL` / `SPI_MEM_CTRL`: the read mode, at the same offset on both
/// parts' flash controllers.
const CTRL: u32 = 0x08;

// The ESP32 SPI DMA registers and interrupt bits.
const DMA_OUT_LINK: u32 = 0x104;
const DMA_IN_LINK: u32 = 0x108;
const DMA_INT_ENA: u32 = 0x110;
const DMA_INT_RAW: u32 = 0x114;
const DMA_INT_ST: u32 = 0x118;
const DMA_INT_CLR: u32 = 0x11c;
const LINK_START: u32 = 1 << 29;
const IN_DONE: u32 = 1 << 3;
const IN_SUC_EOF: u32 = 1 << 5;
const OUT_DONE: u32 = 1 << 6;
const OUT_EOF: u32 = 1 << 7;
const OUT_TOTAL_EOF: u32 = 1 << 8;
const TRANS_DONE: u32 = 1 << 4;
const S3_TRANS_DONE: u32 = 1 << 12;
/// The S3 GP-SPI's `SPI_DMA_CONF_REG`.
const S3_DMA_CONF: u32 = 0x30;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    /// The ESP32 SPI DMA's interrupt bits, or the S3 GP-SPI's.
    dma_ints: IntBits,
}

impl State {
    fn reset(layout: Layout) -> State {
        let m = map(layout);
        let mut regs = alloc::vec![0u32; WORDS];
        for &(off, v) in m.resets {
            regs[(off / 4) as usize] = v;
        }
        regs[(m.date.0 / 4) as usize] = m.date.1;
        State {
            regs,
            dma_ints: IntBits::default(),
        }
    }

    fn reg(&self, off: u32) -> u32 {
        self.regs[(off / 4) as usize]
    }

    fn set(&mut self, off: u32, v: u32) {
        self.regs[(off / 4) as usize] = v;
    }

    /// The `W` buffer as bytes, from word `first`.
    fn buffer(&self, m: Map, first: u32, len: usize) -> Vec<u8> {
        (0..len)
            .map(|i| {
                let w = self.reg(m.w0 + 4 * (first + (i / 4) as u32) % 64);
                (w >> (8 * (i % 4))) as u8
            })
            .collect()
    }

    fn fill(&mut self, m: Map, first: u32, bytes: &[u8]) {
        for (i, b) in bytes.iter().enumerate() {
            let word = first + (i / 4) as u32;
            if word >= 16 {
                break;
            }
            let off = m.w0 + 4 * word;
            let shift = 8 * (i % 4);
            let v = (self.reg(off) & !(0xff << shift)) | (u32::from(*b) << shift);
            self.set(off, v);
        }
    }

    /// The first chip select whose `CSn_DIS` is clear.
    fn chip_select(&self, m: Map) -> Option<ChipSelect> {
        let dis = self.reg(m.cs_dis.0);
        (0..m.cs_dis.1)
            .find(|n| dis & (1 << n) == 0)
            .map(ChipSelect)
    }

    /// The level of the interrupt output.
    fn irq(&self, m: Map) -> bool {
        if let Some(slave) = m.slave {
            let s = self.reg(slave);
            if s & TRANS_DONE != 0 && s & (1 << 9) != 0 {
                return true;
            }
        }
        self.dma_ints.level()
    }
}

/// One ESP32 DMA descriptor (TRM v5.9 §2.3).
#[derive(Debug, Clone, Copy)]
struct Descriptor {
    at: u32,
    word0: u32,
    buf: u32,
    next: u32,
}

impl Descriptor {
    fn size(&self) -> u32 {
        self.word0 & 0xfff
    }
    fn length(&self) -> u32 {
        (self.word0 >> 12) & 0xfff
    }
    fn eof(&self) -> bool {
        self.word0 & (1 << 30) != 0
    }
}

struct Shared {
    layout: Layout,
    bus: Arc<SpiBus>,
    state: Mutex<State>,
    irq: OutPin,
    // Weak: the space maps these registers, so holding it strongly would
    // close a cycle through `Shared` and keep the machine alive after it is
    // dropped (tests/machine_teardown.rs).
    space: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    space_name: Option<String>,
    /// The S3 GP-SPI's GDMA link and its peripheral number.
    gdma: Option<(Arc<GdmaLink>, Peripheral)>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("layout", &self.layout)
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn map(&self) -> Map {
        map(self.layout)
    }

    fn attrs(requester: RequesterId) -> MemAttrs {
        MemAttrs::DEFAULT.with_requester(requester)
    }

    /// The space the DMA masters, while the machine that owns it lives.
    fn space(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let (space, req) = self.space.lock().clone()?;
        Some((space.upgrade()?, req))
    }

    fn read_word(&self, at: u32) -> Option<u32> {
        let space = self.space()?;
        space
            .0
            .read(u64::from(at), Width::U32, Self::attrs(space.1))
            .ok()
            .map(|v| v as u32)
    }

    fn write_word(&self, at: u32, v: u32) {
        let space = self.space();
        if let Some((space, req)) = space {
            let _ = space.write(u64::from(at), Width::U32, u64::from(v), Self::attrs(req));
        }
    }

    fn descriptor(&self, at: u32) -> Option<Descriptor> {
        Some(Descriptor {
            at,
            word0: self.read_word(at)?,
            buf: self.read_word(at.wrapping_add(4))?,
            next: self.read_word(at.wrapping_add(8))?,
        })
    }

    /// Walk an out-link, collecting its bytes and handing the descriptors
    /// back to the CPU.
    fn gather(&self, first: u32) -> Vec<u8> {
        let space = self.space();
        let Some((space, req)) = space else {
            return Vec::new();
        };
        let mut out = Vec::new();
        let mut at = first;
        for _ in 0..4096 {
            let Some(d) = self.descriptor(at) else {
                break;
            };
            let mut buf = alloc::vec![0u8; d.length() as usize];
            let _ = space.read_bytes(u64::from(d.buf), &mut buf, Self::attrs(req));
            out.extend_from_slice(&buf);
            self.write_word(d.at, d.word0 & !(1 << 31));
            if d.eof() || d.next == 0 {
                break;
            }
            at = d.next;
        }
        out
    }

    /// Scatter `bytes` into an in-link's buffers, writing the lengths back.
    fn scatter(&self, first: u32, bytes: &[u8]) {
        let space = self.space();
        let Some((space, req)) = space else {
            return;
        };
        let mut at = first;
        let mut rest = bytes;
        for _ in 0..4096 {
            let Some(d) = self.descriptor(at) else {
                break;
            };
            let n = (d.size() as usize).min(rest.len());
            let _ = space.write_bytes(u64::from(d.buf), &rest[..n], Self::attrs(req));
            rest = &rest[n..];
            let last = rest.is_empty();
            let word0 = (d.word0 & !(1 << 31) & !(0xfff << 12) & !(1 << 30))
                | ((n as u32) << 12)
                | (u32::from(last) << 30);
            self.write_word(d.at, word0);
            if last || d.next == 0 {
                break;
            }
            at = d.next;
        }
    }

    /// One frame on the bus: `tx` out, the bytes read back returned.
    fn frame(&self, cs: Option<ChipSelect>, tx: &[u8], rx_len: usize, duplex: bool) -> Vec<u8> {
        self.frame_wide(cs, tx, rx_len, duplex, None)
    }

    /// [`Self::frame`], with the bytes of `tx` in `wide`'s range clocked on
    /// its lines: the dummy phase of a dual or quad flash read, which a
    /// serial part counts in clocks, so a quad dummy byte is two of them.
    fn frame_wide(
        &self,
        cs: Option<ChipSelect>,
        tx: &[u8],
        rx_len: usize,
        duplex: bool,
        wide: Option<(core::ops::Range<usize>, Lines)>,
    ) -> Vec<u8> {
        let Some(cs) = cs else {
            return alloc::vec![0; rx_len];
        };
        self.bus.select(Some(cs));
        let mut rx = Vec::with_capacity(rx_len);
        let mut echoed = Vec::new();
        for (i, b) in tx.iter().enumerate() {
            let r = match &wide {
                Some((range, lines)) if range.contains(&i) => {
                    self.bus.transfer_wide(u32::from(*b), *lines) as u8
                }
                _ => self.bus.transfer(u32::from(*b)) as u8,
            };
            if duplex {
                echoed.push(r);
            }
        }
        if duplex {
            rx = echoed;
            rx.resize(rx_len, 0);
        } else {
            for _ in 0..rx_len {
                rx.push(self.bus.transfer(0) as u8);
            }
        }
        self.bus.select(None);
        rx
    }

    /// Run a user transaction on a copy of the state, with no lock held.
    fn user(&self, s: &mut State) {
        let m = self.map();
        let user = s.reg(m.user);
        let user1 = s.reg(m.user1);
        let user2 = s.reg(m.user2);
        let mut tx = Vec::new();
        // The dummy phase's bytes and the lines they go out on.
        let mut dummy = None;
        if user & (1 << 31) != 0 {
            let bits = ((user2 >> 28) & 0xf) + 1;
            let value = user2 & 0xffff;
            for i in 0..bits / 8 {
                tx.push((value >> (8 * i)) as u8);
            }
        }
        if user & (1 << 30) != 0 {
            let bits =
                ((user1 >> m.addr_bitlen_shift) & ((1 << (32 - m.addr_bitlen_shift)) - 1)) + 1;
            let bits = bits.min(32);
            let raw = s.reg(m.addr);
            let value = if m.msb_aligned && bits < 32 {
                raw >> (32 - bits)
            } else if bits < 32 {
                raw & ((1 << bits) - 1)
            } else {
                raw
            };
            let bytes = bits.div_ceil(8);
            for i in (0..bytes).rev() {
                tx.push((value >> (8 * i)) as u8);
            }
        }
        if user & (1 << 29) != 0 {
            let cycles = (user1 & m.dummy_mask) + 1;
            // A flash controller's dummy phase runs as wide as its read
            // mode: CTRL's FREAD_QIO (bit 24) or FREAD_DIO (bit 23) put the
            // address, the mode bits and the dummy cycles on four or two
            // lines (ESP-IDF's `spi_mem_reg.h` and `spi_reg.h`), so the six
            // cycles ESP-IDF gives a quad I/O read (`EBh`) are the mode
            // byte and two dummy bytes a quad part expects.
            let ctrl = s.reg(CTRL);
            let lines = if !m.flash_cmds {
                1
            } else if ctrl & (1 << 24) != 0 {
                4
            } else if ctrl & (1 << 23) != 0 {
                2
            } else {
                1
            };
            let start = tx.len();
            tx.extend(core::iter::repeat_n(0u8, (cycles * lines / 8) as usize));
            dummy = Some((start..tx.len(), Lines(lines as u8)));
        }
        let duplex = user & 1 != 0;
        let mosi_bits = if user & (1 << 27) != 0 {
            (s.reg(m.dlen.0) & m.dlen.2) + 1
        } else {
            0
        };
        let miso_bits = if user & (1 << 28) != 0 {
            (s.reg(m.dlen.1) & m.dlen.2) + 1
        } else {
            0
        };
        let mosi_len = mosi_bits.div_ceil(8) as usize;
        let miso_len = miso_bits.div_ceil(8) as usize;
        let out_link = s.reg(DMA_OUT_LINK);
        let in_link = s.reg(DMA_IN_LINK);
        let dma_out = m.esp32_dma && out_link & LINK_START != 0 && mosi_len > 0;
        let dma_in = m.esp32_dma && in_link & LINK_START != 0 && miso_len > 0;
        // The S3 GP-SPI's DMA_CONF: DMA_TX_ENA (bit 28) and DMA_RX_ENA (27).
        let gdma = self.gdma.as_ref().filter(|_| m.s3_ints.is_some());
        let conf = s.reg(S3_DMA_CONF);
        let gdma_tx = gdma.filter(|_| conf & (1 << 28) != 0 && mosi_len > 0);
        let gdma_rx = gdma.filter(|_| conf & (1 << 27) != 0 && miso_len > 0);
        let lead = tx.len();
        if mosi_len > 0 {
            if let Some((link, peri)) = gdma_tx {
                // Pull until the phase's length or the list's end.
                let mut data = Vec::with_capacity(mosi_len);
                while data.len() < mosi_len {
                    let chunk = link.pull(*peri, mosi_len - data.len());
                    let short = chunk.data.is_empty();
                    data.extend_from_slice(&chunk.data);
                    if chunk.eof || short {
                        break;
                    }
                }
                data.resize(mosi_len, 0);
                tx.extend_from_slice(&data);
            } else if dma_out {
                let mut data = self.gather(0x3ff0_0000 | (out_link & 0xf_ffff));
                data.resize(mosi_len, 0);
                tx.extend_from_slice(&data);
                s.set(DMA_OUT_LINK, out_link & !LINK_START);
                s.dma_ints.raw |= OUT_DONE | OUT_EOF | OUT_TOTAL_EOF;
            } else {
                let first = if user & (1 << 25) != 0 { 8 } else { 0 };
                tx.extend_from_slice(&s.buffer(m, first, mosi_len));
            }
        }
        let cs = s.chip_select(m);
        let rx = if duplex {
            let all = self.frame_wide(cs, &tx, tx.len(), true, dummy);
            all[lead.min(all.len())..].to_vec()
        } else {
            self.frame_wide(cs, &tx, miso_len, false, dummy)
        };
        if miso_len > 0 || duplex {
            let data = &rx[..rx.len().min(if duplex {
                mosi_len.max(miso_len)
            } else {
                miso_len
            })];
            if let Some((link, peri)) = gdma_rx {
                link.push(*peri, data, true);
            } else if dma_in {
                self.scatter(0x3ff0_0000 | (in_link & 0xf_ffff), data);
                s.set(DMA_IN_LINK, in_link & !LINK_START);
                s.dma_ints.raw |= IN_DONE | IN_SUC_EOF;
            } else {
                let first = if user & (1 << 24) != 0 { 8 } else { 0 };
                s.fill(m, first, data);
            }
        }
        if let Some(slave) = m.slave {
            let v = s.reg(slave) | TRANS_DONE;
            s.set(slave, v);
        }
        if m.s3_ints.is_some() {
            s.dma_ints.raw |= S3_TRANS_DONE;
        }
    }

    /// Run whichever flash commands are set in `cmd`.
    fn flash(&self, s: &mut State, cmd: u32) {
        let m = self.map();
        let cs = s.chip_select(m);
        let addr = s.reg(m.addr);
        let a24 = [(addr >> 16) as u8, (addr >> 8) as u8, addr as u8];
        let simple = |op: u8| {
            self.frame(cs, &[op], 0, false);
        };
        if cmd & (1 << 30) != 0 {
            simple(0x06);
        }
        if cmd & (1 << 29) != 0 {
            simple(0x04);
        }
        if cmd & (1 << 28) != 0 {
            let id = self.frame(cs, &[0x9f], 3, false);
            s.fill(m, 0, &id);
        }
        if cmd & (1 << 27) != 0 {
            let st = self.frame(cs, &[0x05], 1, false);
            if let Some(off) = m.rd_status {
                let v = (s.reg(off) & !0xff) | u32::from(st[0]);
                s.set(off, v);
            }
        }
        if cmd & (1 << 26) != 0 {
            let v = m.rd_status.map_or(0, |off| s.reg(off));
            self.frame(cs, &[0x01, v as u8], 0, false);
        }
        if cmd & (1 << 25) != 0 {
            let n = ((addr >> 24) as usize).min(64);
            let mut tx = alloc::vec![0x02];
            tx.extend_from_slice(&a24);
            tx.extend_from_slice(&s.buffer(m, 0, n));
            self.frame(cs, &tx, 0, false);
        }
        for (bit, op) in [(24, 0x20u8), (23, 0xd8)] {
            if cmd & (1 << bit) != 0 {
                self.frame(cs, &[op, a24[0], a24[1], a24[2]], 0, false);
            }
        }
        if cmd & (1 << 22) != 0 {
            simple(0xc7);
        }
        if cmd & (1 << 21) != 0 {
            simple(0xb9);
        }
        if cmd & (1 << 20) != 0 {
            simple(0xab);
        }
        if cmd & (1 << 31) != 0 {
            let n = ((s.reg(m.dlen.1) & m.dlen.2) + 1).div_ceil(8) as usize;
            let data = self.frame(cs, &[0x03, a24[0], a24[1], a24[2]], n.min(64), false);
            s.fill(m, 0, &data);
        }
    }
}

struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let sh = &self.0;
        let m = sh.map();
        let s = sh.state.lock();
        if m.esp32_dma {
            match offset {
                DMA_INT_ENA => return s.dma_ints.ena,
                DMA_INT_RAW => return s.dma_ints.raw,
                DMA_INT_ST => return s.dma_ints.st(),
                DMA_INT_CLR => return 0,
                _ => {}
            }
        }
        if let Some((ena, clr, raw, st)) = m.s3_ints {
            match offset {
                o if o == ena => return s.dma_ints.ena,
                o if o == raw => return s.dma_ints.raw,
                o if o == st => return s.dma_ints.st(),
                o if o == clr => return 0,
                _ => {}
            }
        }
        s.reg(offset)
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let sh = &self.0;
        let m = sh.map();
        let run = {
            let mut s = sh.state.lock();
            let mut handled = false;
            if m.esp32_dma {
                handled = true;
                match offset {
                    DMA_INT_ENA => s.dma_ints.ena = merge(s.dma_ints.ena, value, mask),
                    DMA_INT_CLR => s.dma_ints.raw &= !(value & mask),
                    DMA_INT_RAW | DMA_INT_ST => {}
                    _ => handled = false,
                }
            }
            if let Some((ena, clr, raw, st)) = m.s3_ints {
                if offset == ena {
                    s.dma_ints.ena = merge(s.dma_ints.ena, value, mask);
                    handled = true;
                } else if offset == clr {
                    s.dma_ints.raw &= !(value & mask);
                    handled = true;
                } else if offset == raw || offset == st {
                    handled = true;
                } else if offset == st + 4 {
                    // DMA_INT_SET: software raises the bits.
                    s.dma_ints.raw |= value & mask;
                    handled = true;
                }
            }
            if offset == m.date.0 {
                handled = true;
            }
            if handled {
                None
            } else if offset == 0 {
                Some((merge(s.reg(0), value, mask), s.clone()))
            } else {
                let v = merge(s.reg(offset), value, mask);
                s.set(offset, v);
                None
            }
        };
        if let Some((v, mut st)) = run {
            // SPI_CMD: run what was asked with no lock of ours held -- the
            // bus fabric and the DMA's memory rank below a device lock --
            // then clear it. The S3 GP-SPI's UPDATE (bit 23) only
            // synchronises registers.
            let usr = 1 << m.usr_bit;
            let flash = if m.flash_cmds {
                v & 0xfff8_0000 & !(1 << 19)
            } else {
                0
            };
            if flash != 0 {
                sh.flash(&mut st, flash);
            }
            if v & usr != 0 {
                sh.user(&mut st);
            }
            let mut kept = v & !usr & !(1 << 23);
            if m.flash_cmds {
                // The command bits, and bit 17 with them: the S3's
                // SPI_MEM_FLASH_PE, set with SPI_MEM_USR for a user-mode
                // program or erase and "cleared once the operation done"
                // (ESP-IDF's `spi_mem_reg.h`), the ESP32's FLASH_PER
                // likewise; ESP-IDF waits for the whole register to read 0.
                kept &= !0xfffa_0000;
            }
            st.set(0, kept);
            *sh.state.lock() = st;
        }
        let level = sh.state.lock().irq(m);
        sh.irq.drive(level);
    }
}

/// One SPI controller.
pub struct Spi {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for Spi {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Spi")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl Spi {
    /// A controller with `layout` on `bus`.
    #[must_use]
    pub fn with_bus(layout: Layout, bus: Arc<SpiBus>) -> Spi {
        Spi::build(layout, bus, None, None)
    }

    fn build(
        layout: Layout,
        bus: Arc<SpiBus>,
        space_name: Option<String>,
        gdma: Option<(Arc<GdmaLink>, Peripheral)>,
    ) -> Spi {
        let shared = Arc::new(Shared {
            layout,
            bus,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(layout)),
            irq: OutPin::default(),
            space: Mutex::new(None),
            space_name,
            gdma,
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::new(Regs(Arc::clone(&shared))))) as Arc<dyn MemOps>,
        ));
        Spi { shared, region }
    }

    /// Build one from properties: `layout`, `bus` (the SPI bus name),
    /// `space` (the address space the ESP32's SPI DMA masters; optional),
    /// and for the S3's GP-SPI `dma` (the GDMA link, e.g. `"gdma"`) and
    /// `dma-peripheral` (0 for SPI2, 1 for SPI3).
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Spi> {
        let mut r = props.reader();
        let layout = Layout::from_name(r.or_enum("layout", "esp32", Layout::NAMES)?);
        let bus_name = r.require_str("bus")?.to_string();
        let space_name = r.optional_str("space")?.map(ToString::to_string);
        let dma = r.optional_str("dma")?.map(ToString::to_string);
        let peripheral = r.or_range("dma-peripheral", 0u64, 0..=1)? as u8;
        r.finish()?;
        let bus = buses::attach(props, &bus_name)?;
        let gdma = match dma {
            Some(name) => Some((gdma::attach(props, &name)?, Peripheral(peripheral))),
            None => None,
        };
        Ok(Spi::build(layout, bus, space_name, gdma))
    }

    /// Give the DMA its address space.
    pub fn attach_space(&self, space: Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.space.lock() = Some((Arc::downgrade(&space), requester));
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        Regs(Arc::clone(&self.shared)).read(offset & !3, true)
    }
}

/// The `esp32.spi` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 SPI controller: user transactions, the flash commands, the ESP32's SPI DMA",
    properties: &[
        PropertySpec {
            name: "layout",
            kind: ValueKind::Str,
            required: false,
            summary: "the register map: `esp32` (default), `esp32s3` (GP-SPI) or `esp32s3-mem` (SPI0/1)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the SPI bus the controller masters",
        },
        PropertySpec {
            name: "space",
            kind: ValueKind::Str,
            required: false,
            summary: "the address space its DMA reads and writes (ESP32 layout)",
        },
        PropertySpec {
            name: "dma",
            kind: ValueKind::Str,
            required: false,
            summary: "the GDMA link the S3's GP-SPI moves data through",
        },
        PropertySpec {
            name: "dma-peripheral",
            kind: ValueKind::Uint,
            required: false,
            summary: "its GDMA peripheral number: 0 for SPI2, 1 for SPI3",
        },
    ],
    construct: |props| Ok(Box::new(Spi::new(props)?)),
};

impl Device for Spi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.shared.state.lock() = State::reset(self.shared.layout);
        self.shared.irq.drive(false);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(super::no_port(CLASS_NAME, port, "`irq`"));
        }
        self.shared.irq.connect(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.irq.forget();
        let level = self.shared.state.lock().irq(self.shared.map());
        self.shared.irq.drive(level);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        w.write_u32(s.dma_ints.raw)?;
        w.write_u32(s.dma_ints.ena)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(self.shared.layout);
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        s.dma_ints.raw = r.read_u32()?;
        s.dma_ints.ena = r.read_u32()?;
        let level = s.irq(self.shared.map());
        *self.shared.state.lock() = s;
        self.shared.irq.forget();
        self.shared.irq.drive(level);
        Ok(())
    }
}

impl Instance for Spi {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = match &self.shared.space_name {
            Some(name) => Some(ctx.space_named(name).ok_or_else(|| Error::Config {
                at: ctx.path().to_string(),
                message: alloc::format!("no address space named `{name}`"),
            })?),
            None => ctx.space(),
        };
        if let Some(space) = space {
            self.attach_space(Arc::clone(space), ctx.requester());
        }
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Spi::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("layout", ValueKind::Str).values(Layout::NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("space", ValueKind::Str))
        .prop(PropSchema::new("dma", ValueKind::Str))
        .prop(PropSchema::new("dma-peripheral", ValueKind::Uint).range(0, 1))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::core::space::{RamStore, Region as SpaceRegion};
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    /// A slave that records what it is sent and answers a counter.
    #[derive(Debug, Default)]
    struct Recorder {
        seen: Mutex<Vec<u8>>,
        frames: Mutex<u32>,
        next: Mutex<u8>,
    }

    impl SpiSlave for Recorder {
        fn format(&self) -> Format {
            Format::default()
        }
        fn select(&self, selected: bool) {
            if selected {
                *self.frames.lock() += 1;
            }
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.seen.lock().push(mosi as u8);
            let mut n = self.next.lock();
            *n = n.wrapping_add(1);
            u32::from(*n)
        }
    }

    fn rig(layout: Layout) -> (Spi, Arc<Recorder>) {
        let bus = Arc::new(SpiBus::new());
        let rec = Arc::new(Recorder::default());
        bus.attach(ChipSelect(0), Arc::clone(&rec) as Arc<dyn SpiSlave>)
            .unwrap();
        (Spi::with_bus(layout, bus), rec)
    }

    fn w(s: &Spi, off: u32, v: u32) {
        Regs(Arc::clone(&s.shared)).write(off, v, !0);
    }

    #[test]
    fn a_user_transaction_sends_command_address_and_buffer() {
        let (s, rec) = rig(Layout::Esp32);
        let m = ESP32_MAP;
        // 8-bit command 0x2c, 24-bit address 0x123456 (MSB-aligned), 3
        // bytes of data.
        w(&s, m.user, (1 << 31) | (1 << 30) | (1 << 27));
        w(&s, m.user1, 23 << 26);
        w(&s, m.user2, (7 << 28) | 0x2c);
        w(&s, m.addr, 0x1234_5600);
        w(&s, m.dlen.0, 23);
        w(&s, m.w0, 0x00cc_bbaa);
        let done = Probe::new();
        s.connect("irq", probe_wire(&done)).unwrap();
        w(&s, 0, 1 << 18);
        assert_eq!(*rec.seen.lock(), [0x2c, 0x12, 0x34, 0x56, 0xaa, 0xbb, 0xcc]);
        assert_eq!(*rec.frames.lock(), 1, "one chip-select assertion");
        assert_eq!(s.peek(0), 0, "SPI_USR clears");
        assert_ne!(s.peek(0x38) & TRANS_DONE, 0);
        assert!(done.high(), "INT_EN bit 4 resets set");
    }

    #[test]
    fn a_read_lands_in_the_buffer_and_the_s3_raises_trans_done() {
        let (s, _rec) = rig(Layout::Esp32S3);
        let m = S3_MAP;
        w(&s, m.user, 1 << 28);
        w(&s, m.dlen.1, 31);
        w(&s, 0x34, S3_TRANS_DONE);
        let irq = Probe::new();
        s.connect("irq", probe_wire(&irq)).unwrap();
        w(&s, 0, 1 << 24);
        assert_eq!(s.peek(m.w0), 0x0403_0201);
        assert!(irq.high());
        w(&s, 0x38, S3_TRANS_DONE);
        assert!(!irq.high());
    }

    #[test]
    fn the_flash_commands_send_the_standard_opcodes() {
        let (s, rec) = rig(Layout::Esp32S3Mem);
        let m = S3_MEM_MAP;
        w(&s, 0, 1 << 30);
        w(&s, m.addr, (2 << 24) | 0x01_0203);
        w(&s, m.w0, 0xbeef);
        w(&s, 0, 1 << 25);
        w(&s, 0, 1 << 24);
        assert_eq!(
            *rec.seen.lock(),
            [
                0x06, 0x02, 0x01, 0x02, 0x03, 0xef, 0xbe, 0x20, 0x01, 0x02, 0x03
            ]
        );
        w(&s, 0, 1 << 27);
        assert_eq!(s.peek(0x2c) & 0xff, u32::from(*rec.next.lock()));
        assert_eq!(s.peek(0), 0);
        // A user-mode program or erase sets SPI_MEM_FLASH_PE (bit 17) with
        // SPI_MEM_USR, and ESP-IDF waits for the whole register to clear.
        w(&s, 0, (1 << 18) | (1 << 17));
        assert_eq!(s.peek(0), 0, "SPI_MEM_FLASH_PE clears with SPI_MEM_USR");
    }

    #[test]
    fn the_esp32_spi_dma_walks_an_out_link() {
        let (s, rec) = rig(Layout::Esp32);
        let ram = Arc::new(RamStore::new(0x1_0000));
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(SpaceRegion::ram("dram", Arc::clone(&ram)), 0x3ffb_0000)
            .unwrap();
        s.attach_space(Arc::clone(&space), RequesterId(3));
        // Two descriptors: 2 bytes, then 3 bytes with eof, owner = DMA.
        let d0 = 0x3ffb_0100u32;
        let d1 = 0x3ffb_0110u32;
        let put = |at: u32, v: u32| {
            ram.write_at(u64::from(at - 0x3ffb_0000), &v.to_le_bytes())
                .unwrap()
        };
        put(d0, (1 << 31) | (2 << 12) | 4);
        put(d0 + 4, 0x3ffb_0200);
        put(d0 + 8, d1);
        put(d1, (1 << 31) | (1 << 30) | (3 << 12) | 4);
        put(d1 + 4, 0x3ffb_0204);
        put(d1 + 8, 0);
        ram.write_at(0x200, &[1, 2, 0, 0, 3, 4, 5]).unwrap();
        let m = ESP32_MAP;
        w(&s, m.user, 1 << 27);
        w(&s, m.dlen.0, 39);
        w(&s, DMA_OUT_LINK, LINK_START | (d0 & 0xf_ffff));
        w(&s, 0, 1 << 18);
        assert_eq!(*rec.seen.lock(), [1, 2, 3, 4, 5]);
        let mut b = [0u8; 4];
        ram.read_at(0x100, &mut b).unwrap();
        assert_eq!(u32::from_le_bytes(b) >> 31, 0, "owner handed back");
        assert_eq!(s.peek(DMA_INT_RAW) & OUT_TOTAL_EOF, OUT_TOTAL_EOF);
        assert_eq!(s.peek(DMA_OUT_LINK) & LINK_START, 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (s, _) = rig(Layout::Esp32);
        w(&s, ESP32_MAP.w0 + 8, 0x1234);
        w(&s, DMA_INT_ENA, 0x40);
        let (restored, _) = rig(Layout::Esp32);
        snapshot_round_trip(&s, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(ESP32_MAP.w0 + 8), 0x1234);
    }
}
