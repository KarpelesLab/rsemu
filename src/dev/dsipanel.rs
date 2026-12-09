//! MIPI DSI panel controllers: the **Orise OTM8009A** and the **Novatek
//! NT35510**, 480 × 800 TFT drivers with their own frame memory, on a DSI
//! link.
//!
//! The STM32F469I-DISCO's display module (UM1932: the KM-040TMP-02-A, 4"
//! 480 × 800) carries an OTM8009A; later revisions of the board carry an
//! NT35510. Firmware tells them apart by reading an ID register, so one model
//! with a [`Variant`] answers as either — the two share the MIPI DCS command
//! set and differ in their IDs and in how their manufacturer registers are
//! reached.
//!
//! # Sources
//!
//! * The MIPI DCS command numbers as the Orise OTM8009A and Novatek NT35510
//!   datasheets restate them, and as ST's component drivers name them —
//!   `otm8009a_reg.h`, `otm8009a.h`, `nt35510_reg.h` and `nt35510.h`
//!   (STMicroelectronics, BSD-3-Clause, read for facts only): `RDID1`-`RDID3`
//!   at `DAh`-`DCh`, `RDDID` at `04h`, `COLMOD` `55h` for RGB565 and `77h` for
//!   RGB888, `MADCTL` `00h` portrait and `60h` landscape (`MX`, `MV`), the
//!   480 × 800 and 800 × 480 geometries, **`OTM8009A_ID` = `40h`** read back
//!   through `RDID1`, and **`NT35510_ID` = `80h`** read back through `RDID2`.
//!   The OTM8009A's manufacturer registers are reached through the address
//!   shift — a `00h` command whose parameter is the low byte of the next
//!   register's address — and the NT35510's through the `F0h` page select
//!   (`55h AAh 52h 08h` and the page number).
//! * [`crate::bus::dsi`] for the link and the data types.
//!
//! **No emulator source of any licence was consulted**, and nothing of the
//! drivers' code was taken: only the numbers above.
//!
//! # What is modelled
//!
//! *Visible in a picture:* frame memory and the `CASET`/`PASET` window with
//! its wrap, `RAMWR`/`RAMWRC`, `MADCTL`'s `MY`/`MX`/`MV` and `BGR`, `COLMOD`
//! at 16, 18 and 24 bits, `SLPIN`/`SLPOUT`, `DISPON`/`DISPOFF`,
//! `INVON`/`INVOFF`, `SWRESET`, and **video mode**: while a DSI host streams
//! a [`VideoFeed`] the glass shows the stream, in the link's coding, and
//! frame memory is bypassed — a video-mode panel is the "dumb" kind.
//!
//! *Answered:* `RDDID`, `RDID1`-`RDID3`, `RDDPM`, `RDDMADCTL`, `RDDCOLMOD`,
//! `RDDSM`'s tearing-effect bits, `RDDISBV`, `RDCTRLD`, `RDCABC`,
//! `RDCABCMB`, and a read of any manufacturer register written before, each
//! cut to the maximum return packet size the host set (one byte out of
//! reset, as MIPI DSI defines it).
//!
//! *Stored and inert:* every manufacturer register (gamma, power, timing —
//! analogue settings with no digital consequence), `TEON`'s mode, `STESL`,
//! `WRDISBV`, `WRCTRLD`, `WRCABC`, `WRCABCMB`, idle and partial mode.
//! `TEON` turns the tearing-effect report on for a host that asks
//! ([`DsiPeripheral::tearing_effect`]); the scan that would time it is not
//! modelled.
//!
//! # Choices this model makes
//!
//! * `COLMOD` resets to `77h` (24 bits) and the window to the whole glass;
//!   both drivers program them before they draw.
//! * The OTM8009A's address shift applies to the one command after it, and
//!   a manufacturer register is stored under `(command << 8) | shift`. Its
//!   `RDID2`/`RDID3` and the NT35510's `RDID1`/`RDID3` read zero unless a
//!   board says otherwise (`id1`, `id2`, `id3`): the drivers read only the
//!   one byte each.
//! * A generic write is taken as the DCS write it would be on the wire — the
//!   first byte the command, the rest its parameters — which is how both
//!   parts' manufacturer commands arrive.
//! * Frame memory reads (`RAMRD`) answer nothing.
//! * Power-on clears frame memory; a reset line or `SWRESET` keeps it.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::dsi::{DataType, DsiPeripheral, DsiPort, Packet, Response, VideoFeed, dcs, expand};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

/// The OTM8009A's class name.
pub const OTM8009A_CLASS_NAME: &str = "orise.otm8009a";
/// The NT35510's class name.
pub const NT35510_CLASS_NAME: &str = "novatek.nt35510";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// The glass: 480 × 800, portrait.
pub const WIDTH: u32 = 480;
/// The glass's height.
pub const HEIGHT: u32 = 800;

/// `OTM8009A_ID`: what `RDID1` reads on an OTM8009A.
pub const OTM8009A_ID: u8 = 0x40;
/// `NT35510_ID`: what `RDID2` reads on an NT35510.
pub const NT35510_ID: u8 = 0x80;

/// `MADCTL` bits.
const MADCTL_MY: u8 = 1 << 7;
const MADCTL_MX: u8 = 1 << 6;
const MADCTL_MV: u8 = 1 << 5;
const MADCTL_BGR: u8 = 1 << 3;

/// The OTM8009A's address-shift command, which DCS calls `NOP`.
const OTM_SHIFT: u8 = 0x00;

/// Which part this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// Orise OTM8009A.
    Otm8009a,
    /// Novatek NT35510.
    Nt35510,
}

impl Variant {
    /// The class name a machine file writes for it.
    #[must_use]
    pub const fn class_name(self) -> &'static str {
        match self {
            Variant::Otm8009a => OTM8009A_CLASS_NAME,
            Variant::Nt35510 => NT35510_CLASS_NAME,
        }
    }

    /// `RDID1`-`RDID3` out of the box.
    #[must_use]
    pub const fn ids(self) -> [u8; 3] {
        match self {
            Variant::Otm8009a => [OTM8009A_ID, 0, 0],
            Variant::Nt35510 => [0, NT35510_ID, 0],
        }
    }
}

/// Everything a snapshot carries.
#[derive(Clone, PartialEq, Eq)]
struct State {
    /// Frame memory, 24 bits a pixel, row-major in the glass's own frame.
    gram: Vec<[u8; 3]>,
    sleeping: bool,
    display_on: bool,
    inverted: bool,
    idle: bool,
    partial: bool,
    madctl: u8,
    colmod: u8,
    /// `CASET` and `PASET`: inclusive start and end.
    columns: [u16; 2],
    pages: [u16; 2],
    /// The write pointer, in the window's own frame.
    cursor: (u16, u16),
    /// Bytes of a pixel a packet ended in the middle of.
    pending: Vec<u8>,
    te_on: bool,
    te_mode: u8,
    tear_line: u16,
    brightness: u8,
    ctrl_display: u8,
    cabc: u8,
    cabc_min: u8,
    /// The maximum return packet size, in bytes.
    max_return: u16,
    /// The OTM8009A's address shift for the next command.
    shift: u8,
    /// Manufacturer registers, by `(command << 8) | shift`.
    vendor: BTreeMap<u16, Vec<u8>>,
    /// Content changes, for [`Panel::generation`].
    generation: u64,
}

impl fmt::Debug for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("State")
            .field("sleeping", &self.sleeping)
            .field("display_on", &self.display_on)
            .field("madctl", &self.madctl)
            .field("colmod", &self.colmod)
            .field("generation", &self.generation)
            .finish_non_exhaustive()
    }
}

impl State {
    fn new() -> State {
        State {
            gram: vec![[0; 3]; (WIDTH * HEIGHT) as usize],
            sleeping: true,
            display_on: false,
            inverted: false,
            idle: false,
            partial: false,
            madctl: 0,
            colmod: 0x77,
            columns: [0, (WIDTH - 1) as u16],
            pages: [0, (HEIGHT - 1) as u16],
            cursor: (0, 0),
            pending: Vec::new(),
            te_on: false,
            te_mode: 0,
            tear_line: 0,
            brightness: 0,
            ctrl_display: 0,
            cabc: 0,
            cabc_min: 0,
            max_return: 1,
            shift: 0,
            vendor: BTreeMap::new(),
            generation: 0,
        }
    }

    /// Back to the reset values, keeping frame memory and its count.
    fn soft_reset(&mut self) {
        let gram = core::mem::take(&mut self.gram);
        let generation = self.generation + 1;
        *self = State::new();
        self.gram = gram;
        self.generation = generation;
    }

    /// Bytes a pixel takes in the interface format `COLMOD`'s low three bits
    /// name: `5` is 16 bits, `6` 18 and `7` 24.
    fn pixel_bytes(&self) -> usize {
        if self.colmod & 0x7 == 0x5 { 2 } else { 3 }
    }

    fn decode(&self, bytes: &[u8]) -> [u8; 3] {
        match self.colmod & 0x7 {
            0x5 => {
                let v = u16::from_be_bytes([bytes[0], bytes[1]]);
                [
                    expand((v >> 11) as u8, 5),
                    expand((v >> 5) as u8 & 0x3f, 6),
                    expand(v as u8 & 0x1f, 5),
                ]
            }
            0x6 => [
                expand(bytes[0] >> 2, 6),
                expand(bytes[1] >> 2, 6),
                expand(bytes[2] >> 2, 6),
            ],
            _ => [bytes[0], bytes[1], bytes[2]],
        }
    }

    /// Store one pixel at the cursor and advance it through the window.
    fn put(&mut self, rgb: [u8; 3]) {
        let (cx, cy) = self.cursor;
        let (a, b) = if self.madctl & MADCTL_MV != 0 {
            (u32::from(cy), u32::from(cx))
        } else {
            (u32::from(cx), u32::from(cy))
        };
        if a < WIDTH && b < HEIGHT {
            let px = if self.madctl & MADCTL_MX != 0 {
                WIDTH - 1 - a
            } else {
                a
            };
            let py = if self.madctl & MADCTL_MY != 0 {
                HEIGHT - 1 - b
            } else {
                b
            };
            self.gram[(py * WIDTH + px) as usize] = rgb;
        }
        let (mut x, mut y) = self.cursor;
        if x >= self.columns[1] {
            x = self.columns[0];
            y = if y >= self.pages[1] {
                self.pages[0]
            } else {
                y + 1
            };
        } else {
            x += 1;
        }
        self.cursor = (x, y);
    }

    fn write_pixels(&mut self, data: &[u8]) {
        let step = self.pixel_bytes();
        let mut bytes = core::mem::take(&mut self.pending);
        bytes.extend_from_slice(data);
        let whole = bytes.len() - bytes.len() % step;
        for chunk in bytes[..whole].chunks_exact(step) {
            let rgb = self.decode(chunk);
            self.put(rgb);
        }
        self.pending = bytes[whole..].to_vec();
        if whole > 0 {
            self.generation += 1;
        }
    }

    fn power_mode(&self) -> u8 {
        let mut v = 0x08; // normal mode
        if !self.sleeping {
            v |= 0x80 | 0x10; // booster on, sleep out
        }
        if self.idle {
            v |= 0x40;
        }
        if self.partial {
            v |= 0x20;
            v &= !0x08;
        }
        if self.display_on {
            v |= 0x04;
        }
        v
    }
}

/// Latch a 16-bit start/end pair from `CASET`/`PASET`'s four parameters,
/// keeping whatever a short packet did not reach.
fn latch_pair(pair: &mut [u16; 2], params: &[u8]) {
    let mut bytes = [
        (pair[0] >> 8) as u8,
        pair[0] as u8,
        (pair[1] >> 8) as u8,
        pair[1] as u8,
    ];
    for (slot, byte) in bytes.iter_mut().zip(params) {
        *slot = *byte;
    }
    *pair = [
        u16::from_be_bytes([bytes[0], bytes[1]]),
        u16::from_be_bytes([bytes[2], bytes[3]]),
    ];
}

/// The controller: what the link and the host's display both hold.
struct Inner {
    variant: Variant,
    ids: [u8; 3],
    state: Mutex<State>,
    /// The video stream, while a host feeds one. Wiring, not chip state.
    feed: Mutex<Option<VideoFeed>>,
}

impl fmt::Debug for Inner {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Inner")
            .field("variant", &self.variant)
            .finish_non_exhaustive()
    }
}

impl Inner {
    /// A write: a command and its parameters.
    fn command(&self, cmd: u8, params: &[u8]) {
        let mut st = self.state.lock();
        let shift = core::mem::take(&mut st.shift);
        match cmd {
            OTM_SHIFT if self.variant == Variant::Otm8009a && !params.is_empty() => {
                st.shift = params[0];
            }
            dcs::NOP => {}
            dcs::SWRESET => st.soft_reset(),
            dcs::SLPIN => {
                st.sleeping = true;
                st.generation += 1;
            }
            dcs::SLPOUT => {
                st.sleeping = false;
                st.generation += 1;
            }
            dcs::PTLON => st.partial = true,
            dcs::NORON => st.partial = false,
            dcs::INVOFF | dcs::INVON => {
                st.inverted = cmd == dcs::INVON;
                st.generation += 1;
            }
            dcs::DISPOFF | dcs::DISPON => {
                st.display_on = cmd == dcs::DISPON;
                st.generation += 1;
            }
            dcs::CASET => latch_pair(&mut st.columns, params),
            dcs::PASET => latch_pair(&mut st.pages, params),
            dcs::RAMWR => {
                st.cursor = (st.columns[0], st.pages[0]);
                st.pending.clear();
                st.write_pixels(params);
            }
            dcs::RAMWRC => st.write_pixels(params),
            dcs::TEOFF => st.te_on = false,
            dcs::TEON => {
                st.te_on = true;
                st.te_mode = params.first().copied().unwrap_or(0) & 1;
            }
            dcs::MADCTL => {
                if let Some(&v) = params.first() {
                    st.madctl = v;
                    st.generation += 1;
                }
            }
            dcs::IDMOFF | dcs::IDMON => st.idle = cmd == dcs::IDMON,
            dcs::COLMOD => {
                if let Some(&v) = params.first() {
                    st.colmod = v;
                }
            }
            dcs::STESL => {
                let mut pair = [st.tear_line, 0];
                latch_pair(&mut pair, params);
                st.tear_line = pair[0];
            }
            dcs::WRDISBV => st.brightness = params.first().copied().unwrap_or(st.brightness),
            dcs::WRCTRLD => st.ctrl_display = params.first().copied().unwrap_or(st.ctrl_display),
            dcs::WRCABC => st.cabc = params.first().copied().unwrap_or(st.cabc),
            dcs::WRCABCMB => st.cabc_min = params.first().copied().unwrap_or(st.cabc_min),
            // The manufacturer command set: stored, as the drivers' gamma,
            // power and timing tables are. The NT35510's page select is one
            // of these too.
            0xb0..=0xff => {
                let key = (u16::from(cmd) << 8) | u16::from(shift);
                st.vendor.insert(key, params.to_vec());
            }
            _ => {}
        }
    }

    /// A read: the bytes `cmd` answers with, before the return-size cut.
    fn read(&self, cmd: u8) -> Vec<u8> {
        let mut st = self.state.lock();
        let shift = core::mem::take(&mut st.shift);
        match cmd {
            dcs::RDDID => self.ids.to_vec(),
            dcs::RDID1 => vec![self.ids[0]],
            dcs::RDID2 => vec![self.ids[1]],
            dcs::RDID3 => vec![self.ids[2]],
            dcs::RDDPM => vec![st.power_mode()],
            dcs::RDDMADCTL => vec![st.madctl],
            dcs::RDDCOLMOD => vec![st.colmod],
            // `RDDSM`: `TE` on in bit 7, its mode in bit 6.
            0x0e => vec![(u8::from(st.te_on) << 7) | (st.te_mode << 6)],
            dcs::RDDISBV => vec![st.brightness],
            dcs::RDCTRLD => vec![st.ctrl_display],
            dcs::RDCABC => vec![st.cabc],
            dcs::RDCABCMB => vec![st.cabc_min],
            0xb0..=0xff => st
                .vendor
                .get(&((u16::from(cmd) << 8) | u16::from(shift)))
                .cloned()
                .unwrap_or_else(|| vec![0]),
            _ => Vec::new(),
        }
    }
}

impl DsiPeripheral for Inner {
    fn packet(&self, packet: &Packet) -> Response {
        let dt = packet.dt;
        let data = &packet.data;
        if dt == DataType::SET_MAX_RETURN_SIZE {
            let lo = data.first().copied().unwrap_or(0);
            let hi = data.get(1).copied().unwrap_or(0);
            self.state.lock().max_return = u16::from_le_bytes([lo, hi]);
            return Response::None;
        }
        if dt.is_read() {
            let Some(&cmd) = data.first() else {
                return Response::None;
            };
            let mut bytes = self.read(cmd);
            let max = usize::from(self.state.lock().max_return).max(1);
            bytes.truncate(max);
            return if bytes.is_empty() {
                Response::None
            } else {
                Response::Read(bytes)
            };
        }
        match dt {
            DataType::DCS_SHORT_WRITE_0
            | DataType::DCS_SHORT_WRITE_1
            | DataType::DCS_LONG_WRITE
            | DataType::GENERIC_SHORT_WRITE_1
            | DataType::GENERIC_SHORT_WRITE_2
            | DataType::GENERIC_LONG_WRITE => {
                if let Some((&cmd, params)) = data.split_first() {
                    self.command(cmd, params);
                }
            }
            _ => {}
        }
        Response::None
    }

    fn video(&self, feed: Option<VideoFeed>) {
        *self.feed.lock() = feed;
        self.state.lock().generation += 1;
    }

    fn tearing_effect(&self) -> bool {
        self.state.lock().te_on
    }
}

impl Panel for Inner {
    fn geometry(&self) -> (u32, u32) {
        (WIDTH, HEIGHT)
    }

    fn generation(&self) -> u64 {
        let own = self.state.lock().generation;
        // Taken out first, as `read_row` does: the source's count takes its
        // own locks (an `st.ltdc` counts its frames forward to the present).
        let feed = self.feed.lock().clone();
        let fed = feed.map_or(0, |f| f.source.generation());
        own.wrapping_add(fed)
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        if y >= HEIGHT {
            return;
        }
        let width = (WIDTH as usize).min(dst.len());
        let (dark, inverted, bgr) = {
            let st = self.state.lock();
            (
                st.sleeping || !st.display_on,
                st.inverted,
                st.madctl & MADCTL_BGR != 0,
            )
        };
        if dark {
            dst[..width].fill([0; 3]);
            return;
        }
        let feed = self.feed.lock().clone();
        if let Some(feed) = feed {
            // Video mode: the stream, as the link carried it.
            dst[..width].fill([0; 3]);
            let (w, h) = feed.source.active_size();
            if y < h {
                let n = (w as usize).min(width);
                feed.source.read_line(y, &mut dst[..n]);
                for px in &mut dst[..n] {
                    *px = feed.coding.quantize(*px);
                }
            }
        } else {
            let st = self.state.lock();
            let row = (y * WIDTH) as usize;
            dst[..width].copy_from_slice(&st.gram[row..row + width]);
        }
        for px in &mut dst[..width] {
            if bgr {
                px.swap(0, 2);
            }
            if inverted {
                *px = [!px[0], !px[1], !px[2]];
            }
        }
    }
}

/// A DSI panel controller, as the machine holds it.
#[derive(Debug)]
pub struct DsiPanel {
    inner: Arc<Inner>,
}

impl DsiPanel {
    /// Validate `props` and build one of `variant`.
    ///
    /// * `id1`, `id2`, `id3` — what `RDID1`-`RDID3` (and `RDDID`) answer;
    ///   the part's own values by default ([`Variant::ids`]).
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or mistyped property.
    pub fn new(variant: Variant, props: &Props) -> Result<DsiPanel> {
        let mut r = props.reader();
        let mut ids = variant.ids();
        for (i, name) in ["id1", "id2", "id3"].iter().enumerate() {
            ids[i] = r.or_range(name, u64::from(ids[i]), 0..=0xff)? as u8;
        }
        r.finish()?;
        Ok(DsiPanel::with_ids(variant, ids))
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn with_ids(variant: Variant, ids: [u8; 3]) -> DsiPanel {
        DsiPanel {
            inner: Arc::new(Inner {
                variant,
                ids,
                state: Mutex::with_rank(LockRank::DEVICE, State::new()),
                feed: Mutex::with_rank(LockRank::LEAF, None),
            }),
        }
    }

    /// Which part this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.inner.variant
    }

    /// The link side, for a host to hold.
    #[must_use]
    pub fn peripheral(&self) -> Arc<dyn DsiPeripheral> {
        Arc::clone(&self.inner) as Arc<dyn DsiPeripheral>
    }

    /// The picture side, for a display to hold.
    #[must_use]
    pub fn panel(&self) -> Arc<dyn Panel> {
        Arc::clone(&self.inner) as Arc<dyn Panel>
    }

    /// A manufacturer register as last written, by `(command << 8) | shift`.
    #[must_use]
    pub fn vendor_register(&self, key: u16) -> Option<Vec<u8>> {
        self.inner.state.lock().vendor.get(&key).cloned()
    }
}

fn class_of(variant: Variant) -> &'static DeviceClass {
    match variant {
        Variant::Otm8009a => &OTM8009A_CLASS,
        Variant::Nt35510 => &NT35510_CLASS,
    }
}

impl Device for DsiPanel {
    fn class(&self) -> &'static DeviceClass {
        class_of(self.inner.variant)
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        let mut st = self.inner.state.lock();
        if kind.is_power_on() {
            let generation = st.generation + 1;
            *st = State::new();
            st.generation = generation;
        } else {
            st.soft_reset();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.inner.state.lock().clone();
        let gram: Vec<u8> = st.gram.iter().flatten().copied().collect();
        w.write_bytes(&gram)?;
        for flag in [
            st.sleeping,
            st.display_on,
            st.inverted,
            st.idle,
            st.partial,
            st.te_on,
        ] {
            w.write_bool(flag)?;
        }
        for byte in [
            st.madctl,
            st.colmod,
            st.te_mode,
            st.brightness,
            st.ctrl_display,
            st.cabc,
            st.cabc_min,
            st.shift,
        ] {
            w.write_u8(byte)?;
        }
        for half in st.columns.iter().chain(&st.pages) {
            w.write_u16(*half)?;
        }
        w.write_u16(st.cursor.0)?;
        w.write_u16(st.cursor.1)?;
        w.write_u16(st.tear_line)?;
        w.write_u16(st.max_return)?;
        w.write_bytes(&st.pending)?;
        w.write_u32(st.vendor.len() as u32)?;
        for (key, value) in &st.vendor {
            w.write_u16(*key)?;
            w.write_bytes(value)?;
        }
        w.write_u64(st.generation)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::new();
        let gram = r.read_bytes()?;
        if gram.len() != st.gram.len() * 3 {
            return Err(Error::State(String::from(
                "a DSI panel's frame memory is 480 x 800 x 3 bytes",
            )));
        }
        for (px, bytes) in st.gram.iter_mut().zip(gram.as_chunks::<3>().0) {
            *px = *bytes;
        }
        for flag in [
            &mut st.sleeping,
            &mut st.display_on,
            &mut st.inverted,
            &mut st.idle,
            &mut st.partial,
            &mut st.te_on,
        ] {
            *flag = r.read_bool()?;
        }
        for byte in [
            &mut st.madctl,
            &mut st.colmod,
            &mut st.te_mode,
            &mut st.brightness,
            &mut st.ctrl_display,
            &mut st.cabc,
            &mut st.cabc_min,
            &mut st.shift,
        ] {
            *byte = r.read_u8()?;
        }
        st.te_mode &= 1;
        st.columns = [r.read_u16()?, r.read_u16()?];
        st.pages = [r.read_u16()?, r.read_u16()?];
        st.cursor = (r.read_u16()?, r.read_u16()?);
        st.tear_line = r.read_u16()?;
        st.max_return = r.read_u16()?;
        st.pending = r.read_bytes()?.to_vec();
        st.pending.truncate(2);
        let n = r.read_u32()?;
        for _ in 0..n {
            let key = r.read_u16()?;
            st.vendor.insert(key, r.read_bytes()?.to_vec());
        }
        st.generation = r.read_u64()?;
        *self.inner.state.lock() = st;
        Ok(())
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == ExportId::DSI_PERIPHERAL).then(|| {
            Export::Opaque(
                Arc::new(DsiPort(self.peripheral())) as Arc<dyn core::any::Any + Send + Sync>
            )
        })
    }
}

impl Instance for DsiPanel {}

const PROPERTIES: &[PropertySpec] = &[
    PropertySpec {
        name: "id1",
        kind: ValueKind::Uint,
        required: false,
        summary: "what RDID1 (DAh) answers; the part's own by default",
    },
    PropertySpec {
        name: "id2",
        kind: ValueKind::Uint,
        required: false,
        summary: "what RDID2 (DBh) answers",
    },
    PropertySpec {
        name: "id3",
        kind: ValueKind::Uint,
        required: false,
        summary: "what RDID3 (DCh) answers",
    },
];

/// The `orise.otm8009a` device class.
pub static OTM8009A_CLASS: DeviceClass = DeviceClass {
    name: OTM8009A_CLASS_NAME,
    version: STATE_VERSION,
    summary: "Orise OTM8009A: a 480x800 MIPI DSI TFT controller with its own frame memory \
              (DCS, the address-shift manufacturer registers, video and command mode)",
    properties: PROPERTIES,
    construct: |props| Ok(Box::new(DsiPanel::new(Variant::Otm8009a, props)?)),
};

/// The `novatek.nt35510` device class.
pub static NT35510_CLASS: DeviceClass = DeviceClass {
    name: NT35510_CLASS_NAME,
    version: STATE_VERSION,
    summary: "Novatek NT35510: a 480x800 MIPI DSI TFT controller with its own frame memory \
              (DCS, the F0h-paged manufacturer registers, video and command mode)",
    properties: PROPERTIES,
    construct: |props| Ok(Box::new(DsiPanel::new(Variant::Nt35510, props)?)),
};

fn built(variant: Variant, props: &Props) -> Result<Built> {
    let device = Arc::new(DsiPanel::new(variant, props)?);
    let panel = device.panel();
    Ok(Built {
        instance: device as Arc<dyn Instance>,
        panel,
    })
}

/// The OTM8009A's picture-owning half, for `host::display::panel`.
pub static OTM8009A_PANEL: PanelClass = PanelClass {
    name: OTM8009A_CLASS_NAME,
    construct: |props| built(Variant::Otm8009a, props),
};

/// The NT35510's picture-owning half.
pub static NT35510_PANEL: PanelClass = PanelClass {
    name: NT35510_CLASS_NAME,
    construct: |props| built(Variant::Nt35510, props),
};

/// Add both classes to a registry.
///
/// # Errors
///
/// If something already claimed a name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&OTM8009A_CLASS)?;
    registry.add(&NT35510_CLASS)
}

/// Bind both classes into the machine graph.
///
/// # Errors
///
/// If a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(OTM8009A_CLASS_NAME, |props| {
        Ok(Arc::new(DsiPanel::new(Variant::Otm8009a, props)?))
    })?;
    bindings.bind(NT35510_CLASS_NAME, |props| {
        Ok(Arc::new(DsiPanel::new(Variant::Nt35510, props)?))
    })
}

/// What the validator should know about both classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    [OTM8009A_CLASS_NAME, NT35510_CLASS_NAME]
        .iter()
        .map(|name| {
            ClassSchema::new(*name)
                .prop(PropSchema::new("id1", ValueKind::Uint).range(0, 0xff))
                .prop(PropSchema::new("id2", ValueKind::Uint).range(0, 0xff))
                .prop(PropSchema::new("id3", ValueKind::Uint).range(0, 0xff))
        })
        .collect()
}

#[cfg(test)]
mod tests;
