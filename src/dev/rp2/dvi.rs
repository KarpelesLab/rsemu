//! A DVI monitor on the HSTX pins (`rp.dvi-sink`).
//!
//! Not a block of the chip: the thing on the other end of the cable, for a
//! board that wires GPIO 12–19 to a DVI or HDMI socket through resistors —
//! a Pico DVI Sock, a Pico 2 with an HSTX-to-DVI adapter. It takes the word
//! stream [`hstx`](super::hstx) publishes, pulls three serial TMDS lanes out
//! of it the way the crossbar is set to send them, decodes each ten-bit
//! character (DVI 1.0 §3.3.3) and assembles a picture from what a monitor
//! goes by: the control characters of the blanking periods and the HSYNC
//! and VSYNC bits lane 0 carries in them.
//!
//! ```text
//! object monitor "rp.dvi-sink" { source = hstx }
//! ```
//!
//! # What it decodes
//!
//! * **The lanes.** `d0`, `d1` and `d2` are the HSTX *outputs* (0–7, GPIO
//!   12–19) carrying the positive half of each pair; the defaults, 0, 6 and
//!   4, are the Pico DVI Sock's pinout that pico-examples'
//!   `dvi_out_hstx_encoder` uses. The clock pair is not looked at: the word
//!   stream is already in character-sized loads. A crossbar that does not
//!   give those outputs exactly ten bits a load is not DVI, and nothing is
//!   decoded until it does.
//! * **Blanking and sync.** A load whose lane 0 is one of the four control
//!   characters is blanking, and its `C0`/`C1` are HSYNC and VSYNC, either
//!   polarity. Any other is a pixel: lane 2 red, lane 1 green, lane 0 blue.
//! * **Lines and frames.** A run of pixels is a line; the blanking after it
//!   ends it. A frame ends at the first VSYNC edge after any line, and is
//!   then *the picture*: [`DviSink::generation`] counts frames,
//!   [`DviSink::read_row`] reads the last complete one, and
//!   [`DviSink::timing`] says what its lines and frame measured in pixels
//!   and lines. The picture is `width` × `height` (default 640 × 480); a
//!   larger mode is cropped and a smaller one leaves the rest black.
//!
//! Decoding costs a table lookup per lane per pixel on the stream's own
//! catch-up, and nothing is scheduled. `enabled = false` is a monitor that
//! is not plugged in: it never registers, the HSTX collects no words, and
//! the object costs nothing — which is how the catalog board carries one
//! behind a parameter.
//!
//! # Not modelled
//!
//! Everything analogue: the pixel clock's frequency (a monitor would refuse
//! a mode far from a standard one; this takes any), character alignment
//! (the stream arrives aligned), the HDMI data islands and guard bands, DDC
//! and hot-plug detect.
//!
//! # Snapshots
//!
//! The picture, the frame in progress and the decoder's position are state
//! and are saved; a disabled monitor saves a few bytes.
//!
//! Sources: the DVI 1.0 specification (DDWG, 1999) §2.2, §3.2 and §3.3;
//! pico-examples `hstx/dvi_out_hstx_encoder` (BSD-3-Clause) for the pinout.
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::dev::rp2::hstx::{HSTX_STREAM, Hub, Layout, Run, StreamSink, Tmds, tmds_decode};
use crate::machine::validate::{ClassSchema, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.dvi-sink";
const STATE_VERSION: u32 = 1;

/// The Pico DVI Sock's lanes, as HSTX outputs: D0+ on GPIO 12, D1+ on 18,
/// D2+ on 16.
const DEFAULT_LANES: [u64; 3] = [0, 6, 4];

/// A table entry for a control character: its `C1 << 1 | C0` in the low
/// bits.
const CONTROL: u16 = 0x100;

/// What the last complete frame measured, in pixel times and lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Timing {
    /// Pixels in the longest line.
    pub h_active: u32,
    /// Pixel times from one HSYNC leading edge to the next.
    pub h_total: u32,
    /// Pixel times HSYNC is asserted for.
    pub h_sync: u32,
    /// Lines with pixels in them.
    pub v_active: u32,
    /// Lines from one VSYNC leading edge to the next.
    pub v_total: u32,
    /// Lines VSYNC is asserted for.
    pub v_sync: u32,
    /// The level HSYNC is asserted at.
    pub h_polarity: bool,
    /// The level VSYNC is asserted at.
    pub v_polarity: bool,
}

/// How one lane's ten bits lie in a loaded word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lane {
    /// Ten consecutive bits from this one up: a shift and a mask.
    Field(u8),
    /// Anything else the crossbar can describe.
    Taps([u8; 10]),
}

impl Lane {
    fn of(layout: &Layout, output: usize) -> Option<(Lane, bool)> {
        if layout.is_clock(output) {
            return None;
        }
        let (taps, invert) = layout.taps(output);
        let taps: [u8; 10] = taps.try_into().ok()?;
        let field = taps
            .iter()
            .enumerate()
            .all(|(k, &tap)| usize::from(tap) == usize::from(taps[0]) + k);
        let lane = if field { Lane::Field(taps[0]) } else { Lane::Taps(taps) };
        Some((lane, invert))
    }

    #[inline]
    fn symbol(&self, word: u32) -> u16 {
        match self {
            Lane::Field(base) => ((word >> base) & 0x3ff) as u16,
            Lane::Taps(taps) => taps
                .iter()
                .enumerate()
                .fold(0, |s, (k, tap)| s | ((((word >> tap) & 1) as u16) << k)),
        }
    }
}

/// The decoder's position, and what it has measured so far.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Scan {
    /// Where the next pixel goes.
    x: u32,
    y: u32,
    /// The last load was a pixel.
    in_line: bool,
    /// HSYNC and VSYNC as last seen, and the level each idles at — the one
    /// it has spent longer at.
    hsync: bool,
    vsync: bool,
    /// Pixel times since HSYNC last changed to its present level.
    h_since: u64,
    /// The two most recent stretches of HSYNC, by level.
    h_spans: [u64; 2],
    /// Lines (HSYNC periods) since VSYNC last changed to its present level,
    /// and the two most recent stretches by level.
    v_since: u32,
    v_spans: [u32; 2],
    /// The widest line of the frame in progress.
    widest: u32,
    /// A control character has been seen since the stream last started.
    synced: bool,
}

#[derive(Debug)]
struct Picture {
    width: u32,
    height: u32,
    /// `d0`, `d1`, `d2`.
    outputs: [usize; 3],
    /// Ten-bit character to byte, or [`CONTROL`] and the control bits.
    table: Vec<u16>,
    inner: Mutex<Inner>,
    /// Complete frames so far.
    frames: AtomicU64,
}

#[derive(Debug)]
struct Inner {
    /// The layout the lanes were worked out for, and the lanes: `None`
    /// while the crossbar is not sending DVI.
    layout: Option<Layout>,
    lanes: Option<[(Lane, bool); 3]>,
    scan: Scan,
    timing: Timing,
    /// The frame being received and the last complete one, row-major.
    back: Vec<[u8; 3]>,
    front: Vec<[u8; 3]>,
}

impl Picture {
    fn new(width: u32, height: u32, outputs: [usize; 3]) -> Picture {
        let table = (0..1024u16)
            .map(|symbol| match tmds_decode(symbol) {
                Tmds::Data(d) => u16::from(d),
                Tmds::Control(c) => CONTROL | u16::from(c),
            })
            .collect();
        let pixels = width as usize * height as usize;
        Picture {
            width,
            height,
            outputs,
            table,
            inner: Mutex::with_rank(
                LockRank::DEVICE,
                Inner {
                    layout: None,
                    lanes: None,
                    scan: Scan::default(),
                    timing: Timing::default(),
                    back: vec![[0; 3]; pixels],
                    front: vec![[0; 3]; pixels],
                },
            ),
            frames: AtomicU64::new(0),
        }
    }

    /// A line of pixels ended.
    fn end_line(scan: &mut Scan) {
        if scan.in_line {
            scan.in_line = false;
            scan.widest = scan.widest.max(scan.x);
            scan.x = 0;
            scan.y += 1;
        }
    }

    /// `loads` pixel times of blanking with these sync levels.
    fn blank(&self, inner: &mut Inner, h: bool, v: bool, loads: u64) {
        Picture::end_line(&mut inner.scan);
        let scan = &mut inner.scan;
        if !scan.synced {
            // The first control character: nothing has been measured, and
            // the levels are simply taken.
            scan.synced = true;
            scan.hsync = h;
            scan.vsync = v;
        }
        if h != scan.hsync {
            scan.h_spans[usize::from(scan.hsync)] = scan.h_since;
            scan.h_since = 0;
            scan.hsync = h;
            // A line is counted on the edge that ends HSYNC's shorter
            // stretch — its trailing edge, whichever the polarity.
            if scan.h_spans[usize::from(!h)] <= scan.h_spans[usize::from(h)] {
                scan.v_since += 1;
            }
        }
        scan.h_since += loads;
        if v != scan.vsync {
            scan.v_spans[usize::from(scan.vsync)] = scan.v_since;
            scan.v_since = 0;
            scan.vsync = v;
            if scan.y > 0 {
                self.frame(inner);
            }
        }
    }

    /// VSYNC moved after a frame's worth of lines: that frame is the picture.
    fn frame(&self, inner: &mut Inner) {
        let scan = &mut inner.scan;
        let h_sync = scan.h_spans[0].min(scan.h_spans[1]);
        let v_sync = scan.v_spans[0].min(scan.v_spans[1]);
        inner.timing = Timing {
            h_active: scan.widest,
            h_total: (scan.h_spans[0] + scan.h_spans[1]).min(u64::from(u32::MAX)) as u32,
            h_sync: h_sync.min(u64::from(u32::MAX)) as u32,
            v_active: scan.y,
            v_total: scan.v_spans[0] + scan.v_spans[1],
            v_sync,
            h_polarity: scan.h_spans[1] < scan.h_spans[0],
            v_polarity: scan.v_spans[1] < scan.v_spans[0],
        };
        scan.y = 0;
        scan.widest = 0;
        inner.front.copy_from_slice(&inner.back);
        // What the next frame does not cover is black, not this frame.
        inner.back.fill([0; 3]);
        self.frames.fetch_add(1, Ordering::AcqRel);
    }

    /// `loads` pixels of one colour.
    fn pixels(&self, inner: &mut Inner, rgb: [u8; 3], loads: u64) {
        let scan = &mut inner.scan;
        scan.in_line = true;
        scan.h_since += loads;
        if scan.y < self.height && scan.x < self.width {
            let n = loads.min(u64::from(self.width - scan.x)) as usize;
            let at = scan.y as usize * self.width as usize + scan.x as usize;
            inner.back[at..at + n].fill(rgb);
        }
        scan.x = scan.x.saturating_add(loads.min(u64::from(u32::MAX)) as u32);
    }

    fn geometry(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    fn generation(&self) -> u64 {
        self.frames.load(Ordering::Acquire)
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        if y >= self.height {
            return;
        }
        let inner = self.inner.lock();
        let at = y as usize * self.width as usize;
        let n = dst.len().min(self.width as usize);
        dst[..n].copy_from_slice(&inner.front[at..at + n]);
    }
}

impl StreamSink for Picture {
    fn stream(&self, layout: &Layout, runs: &[Run]) {
        let mut inner = self.inner.lock();
        if inner.layout != Some(*layout) {
            inner.layout = Some(*layout);
            inner.lanes = (|| {
                Some([
                    Lane::of(layout, self.outputs[0])?,
                    Lane::of(layout, self.outputs[1])?,
                    Lane::of(layout, self.outputs[2])?,
                ])
            })();
        }
        let Some(lanes) = inner.lanes else {
            return;
        };
        let character = |n: usize, word: u32| {
            let (lane, invert) = &lanes[n];
            let symbol = lane.symbol(word) ^ if *invert { 0x3ff } else { 0 };
            self.table[usize::from(symbol)]
        };
        for run in runs {
            let blue = character(0, run.word);
            if blue & CONTROL != 0 {
                self.blank(&mut inner, blue & 1 != 0, blue & 2 != 0, run.loads);
            } else {
                let rgb = [
                    character(2, run.word) as u8,
                    character(1, run.word) as u8,
                    blue as u8,
                ];
                self.pixels(&mut inner, rgb, run.loads);
            }
        }
    }

    fn stopped(&self) {
        // The cable went quiet: what was half received is not a frame.
        self.inner.lock().scan = Scan::default();
    }
}

#[cfg(any(feature = "dev-ssd1306", feature = "dev-ssd16xx", feature = "dev-st77xx", feature = "dev-uc81xx"))]
impl crate::dev::lcd::panel::Panel for Picture {
    fn geometry(&self) -> (u32, u32) {
        Picture::geometry(self)
    }

    fn generation(&self) -> u64 {
        Picture::generation(self)
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        Picture::read_row(self, y, dst);
    }
}

/// A DVI monitor on the HSTX's word stream.
pub struct DviSink {
    picture: Arc<Picture>,
    /// The `source` property: the `rp.hstx` whose stream this decodes.
    source: Option<String>,
    enabled: bool,
}

impl fmt::Debug for DviSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DviSink")
            .field("geometry", &self.geometry())
            .field("frames", &self.generation())
            .field("enabled", &self.enabled)
            .finish_non_exhaustive()
    }
}

impl DviSink {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or out of
    /// range, or is one this class does not know.
    pub fn new(props: &Props) -> Result<DviSink> {
        let mut r = props.reader();
        let source = r.optional_link("source")?.map(|l| String::from(l.as_str()));
        let enabled = r.or("enabled", true)?;
        let width = r.or_range("width", 640u64, 1..=4096)? as u32;
        let height = r.or_range("height", 480u64, 1..=4096)? as u32;
        let mut outputs = [0usize; 3];
        for (n, slot) in outputs.iter_mut().enumerate() {
            *slot = r.or_range(&format!("d{n}"), DEFAULT_LANES[n], 0..=7)? as usize;
        }
        r.finish()?;
        // A monitor that is not plugged in holds no picture.
        let (width, height) = if enabled { (width, height) } else { (0, 0) };
        Ok(DviSink {
            picture: Arc::new(Picture::new(width, height, outputs)),
            source,
            enabled,
        })
    }

    /// Plug the monitor into `hub`'s stream.
    pub fn attach(&self, hub: &Hub) {
        hub.attach(Arc::downgrade(&self.picture) as Weak<dyn StreamSink>);
    }

    /// The picture's size in pixels.
    #[must_use]
    pub fn geometry(&self) -> (u32, u32) {
        self.picture.geometry()
    }

    /// How many complete frames have been received.
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.picture.generation()
    }

    /// Fill `dst` with row `y` of the last complete frame, as RGB. No side
    /// effects.
    pub fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        self.picture.read_row(y, dst);
    }

    /// What the last complete frame measured.
    #[must_use]
    pub fn timing(&self) -> Timing {
        self.picture.inner.lock().timing
    }

    /// The picture, as the seam a host display captures.
    #[cfg(any(feature = "dev-ssd1306", feature = "dev-ssd16xx", feature = "dev-st77xx", feature = "dev-uc81xx"))]
    #[must_use]
    pub fn panel(&self) -> Arc<dyn crate::dev::lcd::panel::Panel> {
        Arc::clone(&self.picture) as Arc<dyn crate::dev::lcd::panel::Panel>
    }
}

impl Device for DviSink {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // A monitor is not reset with the board. It loses the frame it was
        // half way through when the stream stops, which the HSTX says.
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let inner = self.picture.inner.lock();
        w.write_u32(self.picture.width)?;
        w.write_u32(self.picture.height)?;
        w.write_u64(self.picture.frames.load(Ordering::Acquire))?;
        let scan = &inner.scan;
        w.write_u32(scan.x)?;
        w.write_u32(scan.y)?;
        w.write_bool(scan.in_line)?;
        w.write_bool(scan.hsync)?;
        w.write_bool(scan.vsync)?;
        w.write_u64(scan.h_since)?;
        w.write_u64(scan.h_spans[0])?;
        w.write_u64(scan.h_spans[1])?;
        w.write_u32(scan.v_since)?;
        w.write_u32(scan.v_spans[0])?;
        w.write_u32(scan.v_spans[1])?;
        w.write_u32(scan.widest)?;
        w.write_bool(scan.synced)?;
        let t = &inner.timing;
        for field in [t.h_active, t.h_total, t.h_sync, t.v_active, t.v_total, t.v_sync] {
            w.write_u32(field)?;
        }
        w.write_bool(t.h_polarity)?;
        w.write_bool(t.v_polarity)?;
        for buffer in [&inner.front, &inner.back] {
            w.write_bytes(buffer.as_flattened())?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let (width, height) = (r.read_u32()?, r.read_u32()?);
        if (width, height) != self.geometry() {
            return Err(Error::State(format!(
                "snapshot has a {width}x{height} DVI picture and this monitor is {}x{}",
                self.picture.width, self.picture.height
            )));
        }
        let frames = r.read_u64()?;
        let scan = Scan {
            x: r.read_u32()?,
            y: r.read_u32()?,
            in_line: r.read_bool()?,
            hsync: r.read_bool()?,
            vsync: r.read_bool()?,
            h_since: r.read_u64()?,
            h_spans: [r.read_u64()?, r.read_u64()?],
            v_since: r.read_u32()?,
            v_spans: [r.read_u32()?, r.read_u32()?],
            widest: r.read_u32()?,
            synced: r.read_bool()?,
        };
        let timing = Timing {
            h_active: r.read_u32()?,
            h_total: r.read_u32()?,
            h_sync: r.read_u32()?,
            v_active: r.read_u32()?,
            v_total: r.read_u32()?,
            v_sync: r.read_u32()?,
            h_polarity: r.read_bool()?,
            v_polarity: r.read_bool()?,
        };
        let mut inner = self.picture.inner.lock();
        let inner = &mut *inner;
        for buffer in [&mut inner.front, &mut inner.back] {
            let bytes = r.read_bytes()?;
            if bytes.len() != buffer.len() * 3 {
                return Err(Error::State(format!(
                    "snapshot has {} byte(s) of DVI picture where {} belong",
                    bytes.len(),
                    buffer.len() * 3
                )));
            }
            buffer.as_flattened_mut().copy_from_slice(bytes);
        }
        inner.scan = scan;
        inner.timing = timing;
        // The lanes are derived from the layout the stream next arrives
        // with.
        inner.layout = None;
        inner.lanes = None;
        self.picture.frames.store(frames, Ordering::Release);
        Ok(())
    }
}

impl Instance for DviSink {
    /// Resolve `source` to the HSTX it names and plug in.
    ///
    /// # Errors
    ///
    /// If `source` names something that publishes no HSTX stream.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let (Some(path), true) = (&self.source, self.enabled) {
            let hub = ctx.export_as::<Hub>(path, HSTX_STREAM)?;
            self.attach(&hub);
        }
        Ok(())
    }
}

/// The `rp.dvi-sink` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a DVI monitor on an RP2350's HSTX outputs: TMDS decoded into frames by the sync \
              it carries",
    properties: &[
        PropertySpec {
            name: "source",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.hstx object whose outputs the monitor is plugged into",
        },
        PropertySpec {
            name: "enabled",
            kind: ValueKind::Bool,
            required: false,
            summary: "default true; false is a monitor that is not plugged in, and costs nothing",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the picture's width in pixels (default 640)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the picture's height in pixels (default 480)",
        },
        PropertySpec {
            name: "d0",
            kind: ValueKind::Uint,
            required: false,
            summary: "the HSTX output (0-7) carrying lane 0's positive half (default 0, GPIO 12)",
        },
        PropertySpec {
            name: "d1",
            kind: ValueKind::Uint,
            required: false,
            summary: "the HSTX output carrying lane 1's positive half (default 6, GPIO 18)",
        },
        PropertySpec {
            name: "d2",
            kind: ValueKind::Uint,
            required: false,
            summary: "the HSTX output carrying lane 2's positive half (default 4, GPIO 16)",
        },
    ],
    construct: |props| Ok(Box::new(DviSink::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
#[cfg(any(feature = "dev-ssd1306", feature = "dev-ssd16xx", feature = "dev-st77xx", feature = "dev-uc81xx"))]
pub static DVI_PANEL: crate::dev::lcd::panel::PanelClass = crate::dev::lcd::panel::PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(DviSink::new(props)?);
        let panel = device.panel();
        Ok(crate::dev::lcd::panel::Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(DviSink::new(props)?)))
}

/// What the validator should know about `rp.dvi-sink`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("source", ValueKind::Link))
        .prop(PropSchema::new("enabled", ValueKind::Bool))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, 4096))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, 4096));
    for n in 0..3 {
        schema = schema.prop(PropSchema::new(format!("d{n}"), ValueKind::Uint).range(0, 7));
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::rp2::hstx::{TMDS_CONTROL, tmds_encode};

    /// The crossbar of pico-examples' `dvi_out_hstx_encoder`.
    fn layout() -> Layout {
        let mut bit = [0u32; 8];
        for (lane, output) in [0usize, 6, 4].into_iter().enumerate() {
            let sel = (lane as u32 * 10) | ((lane as u32 * 10 + 1) << 8);
            bit[output] = sel;
            bit[output + 1] = sel | (1 << 16);
        }
        bit[2] = 1 << 17;
        bit[3] = (1 << 17) | (1 << 16);
        Layout {
            csr: (5 << 28) | (5 << 16) | (2 << 8) | 3,
            bit,
        }
    }

    fn sync(h: bool, v: bool, loads: u64) -> Run {
        let c0 = u32::from(TMDS_CONTROL[usize::from(h) | (usize::from(v) << 1)]);
        let idle = u32::from(TMDS_CONTROL[0]);
        Run {
            word: c0 | (idle << 10) | (idle << 20),
            loads,
        }
    }

    /// One frame of a small mode with negative sync, every pixel distinct.
    fn frame(cnt: &mut [i8; 3], shade: u8) -> Vec<Run> {
        let mut runs = Vec::new();
        // 8×4 active, lines of 2 + 3 + 4 + 8, frames of 1 + 2 + 3 + 4.
        for line in 0..10u32 {
            let v = !(1..3).contains(&line);
            runs.push(sync(true, v, 2));
            runs.push(sync(false, v, 3));
            if line < 6 {
                runs.push(sync(true, v, 12));
                continue;
            }
            runs.push(sync(true, v, 4));
            for x in 0..8u32 {
                let rgb = [(line * 16 + x) as u8, shade, 255 - x as u8];
                let word = u32::from(tmds_encode(rgb[2], &mut cnt[0]))
                    | (u32::from(tmds_encode(rgb[1], &mut cnt[1])) << 10)
                    | (u32::from(tmds_encode(rgb[0], &mut cnt[2])) << 20);
                runs.push(Run { word, loads: 1 });
            }
        }
        runs
    }

    fn monitor() -> DviSink {
        DviSink::new(&Props::new().with("width", 8u64).with("height", 4u64)).unwrap()
    }

    fn rows(dev: &DviSink) -> Vec<Vec<[u8; 3]>> {
        (0..dev.geometry().1)
            .map(|y| {
                let mut row = vec![[0u8; 3]; dev.geometry().0 as usize];
                dev.read_row(y, &mut row);
                row
            })
            .collect()
    }

    #[test]
    fn frames_are_assembled_from_the_sync_in_the_stream() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        dev.picture.stream(&layout(), &frame(&mut cnt, 1));
        assert_eq!(dev.generation(), 0, "no VSYNC after the pixels yet");
        dev.picture.stream(&layout(), &frame(&mut cnt, 2));
        assert_eq!(dev.generation(), 1);
        let picture = rows(&dev);
        for (y, row) in picture.iter().enumerate() {
            for (x, pixel) in row.iter().enumerate() {
                let line = y as u32 + 6;
                assert_eq!(*pixel, [(line * 16 + x as u32) as u8, 1, 255 - x as u8]);
            }
        }
        dev.picture.stream(&layout(), &frame(&mut cnt, 3));
        assert_eq!(dev.generation(), 2);
        assert_eq!(rows(&dev)[3][7][1], 2, "the second frame, complete");
        assert_eq!(
            dev.timing(),
            Timing {
                h_active: 8,
                h_total: 17,
                h_sync: 3,
                v_active: 4,
                v_total: 10,
                v_sync: 2,
                h_polarity: false,
                v_polarity: false,
            }
        );
    }

    #[test]
    fn a_crossbar_that_is_not_dvi_decodes_nothing() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        let mut wrong = layout();
        wrong.csr = (wrong.csr & !(0x1f << 16)) | (4 << 16);
        for _ in 0..3 {
            dev.picture.stream(&wrong, &frame(&mut cnt, 1));
        }
        assert_eq!(dev.generation(), 0);
        // Inverted pairs swapped: the monitor is told which output is
        // positive, and reads the negative one right if told that instead.
        let swapped = DviSink::new(
            &Props::new()
                .with("width", 8u64)
                .with("height", 4u64)
                .with("d0", 1u64)
                .with("d1", 7u64)
                .with("d2", 5u64),
        )
        .unwrap();
        let inverted: Vec<Run> = frame(&mut cnt, 9)
            .into_iter()
            .map(|run| Run {
                word: run.word ^ 0x3fff_ffff,
                loads: run.loads,
            })
            .collect();
        for _ in 0..2 {
            swapped.picture.stream(&layout(), &inverted);
        }
        assert_eq!(swapped.generation(), 1);
        assert_eq!(rows(&swapped)[0][0], [96, 9, 255]);
    }

    #[test]
    fn a_stopped_stream_drops_the_frame_in_progress() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        let runs = frame(&mut cnt, 1);
        dev.picture.stream(&layout(), &runs[..runs.len() - 4]);
        dev.picture.stopped();
        dev.picture.stream(&layout(), &frame(&mut cnt, 2));
        assert_eq!(dev.generation(), 0, "the half frame did not complete");
        dev.picture.stream(&layout(), &frame(&mut cnt, 3));
        assert_eq!(dev.generation(), 1);
        assert_eq!(rows(&dev)[0][0][1], 2);
    }

    #[test]
    fn a_snapshot_round_trips_mid_frame() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        dev.picture.stream(&layout(), &frame(&mut cnt, 1));
        let next = frame(&mut cnt, 2);
        dev.picture.stream(&layout(), &next);
        let third = frame(&mut cnt, 3);
        dev.picture.stream(&layout(), &third[..third.len() - 5]);

        let restored = monitor();
        crate::dev::rp2::round_trip(&dev, &restored);
        assert_eq!(restored.generation(), dev.generation());
        assert_eq!(rows(&restored), rows(&dev));
        assert_eq!(restored.timing(), dev.timing());
        // One device lock at a time.
        let progress = |monitor: &DviSink| {
            let inner = monitor.picture.inner.lock();
            (inner.scan, inner.back.clone())
        };
        assert_eq!(progress(&restored), progress(&dev));
        // Both finish the frame the same way.
        let mut cnt2 = cnt;
        for (monitor, cnt) in [(&dev, &mut cnt), (&restored, &mut cnt2)] {
            monitor.picture.stream(&layout(), &third[third.len() - 5..]);
            monitor.picture.stream(&layout(), &frame(cnt, 4));
        }
        assert_eq!(restored.generation(), 3);
        assert_eq!(rows(&restored), rows(&dev));

        // A monitor that is not plugged in is a few bytes, and loads only
        // into another like it.
        let off = DviSink::new(&Props::new().with("enabled", false)).unwrap();
        assert_eq!(off.geometry(), (0, 0));
        let off2 = DviSink::new(&Props::new().with("enabled", false)).unwrap();
        crate::dev::rp2::round_trip(&off, &off2);
    }
}
