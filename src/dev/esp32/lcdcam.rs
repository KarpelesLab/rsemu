//! The ESP32-S3's LCD and camera controller, LCD_CAM (`0x60041000`, 4 KiB):
//! the camera side.
//!
//! ESP32-S3 TRM v1.8 chapter 29 (LCD and Camera Controller) for what it
//! does; `soc/lcd_cam_reg.h` for every offset, bit and reset value.
//!
//! # The camera
//!
//! A DVP slave receiver (§29.3.2, camera slave RX mode): the sensor drives
//! `PCLK`, `VSYNC` and `DE` (`HREF`), and what the camera latches goes
//! through the GDMA receive channel whose `GDMA_PERI_IN_SEL_CHn` is LCD_CAM
//! (5) into memory, through [`GdmaLink`]. Frames come from a `camera.sensor`
//! through the DVP port named by the `sensor` property, on the timeline of
//! `camrx.rs`: this device's clock domain is the pixel clock, one tick
//! a `PCLK`, so a board writes
//!
//! ```text
//!   object cam "esp32s3.lcd-cam" { clock = pclk, sensor = "dvp0", dma = "gdma" }
//! ```
//!
//! and nothing reads the host clock. What it models:
//!
//! * `LCD_CAM_CAM_START` (`CAM_CTRL1[29]`) starts following the sensor —
//!   "receiving data starts after the master provides clock signal and
//!   control signal" (§29.4.3): the first frame begins after one vertical
//!   blanking — and clearing it stops at once, dropping the frame in
//!   progress.
//! * Each line is handed to the GDMA when its data phase ends, formatted per
//!   Table 29.3-3: in 8-bit mode one byte a `PCLK` (`D[7:0]`; a 10-bit
//!   sensor's `D[9:2]`), in 16-bit mode (`CAM_2BYTE_EN`) two, low byte first
//!   unless `CAM_BYTE_ORDER`; `CAM_BIT_ORDER` reverses the bits of each byte.
//! * The end of frame (§29.7, `CAM_VS_EOF_EN`): with it set, `VSYNC` closes
//!   the GDMA descriptor with `suc_eof` (the EOF travels with the frame's
//!   last line, which ends on the `VSYNC` tick); with it clear, an EOF is
//!   marked every `CAM_REC_DATA_BYTELEN + 1` bytes, the count running across
//!   lines and frames until `CAM_RESET`.
//! * The interrupts (§29.5): `CAM_VSYNC_INT` at each `VSYNC` while started,
//!   `CAM_HS_INT` when the lines received since the last one (or since
//!   `VSYNC`) reach `CAM_LINE_INT_NUM + 1` with `CAM_LINE_INT_EN` set, in
//!   `LC_DMA_INT_RAW`/`ST`/`ENA`/`CLR`, with `LCD_VSYNC_INT` and
//!   `LCD_TRANS_DONE_INT` never raised. One `irq` output: interrupt-matrix
//!   source 24.
//! * `CAM_RESET` drops the frame in progress and the line and byte counts
//!   (re-synchronising to the next frame if started); `CAM_AFIFO_RESET` has
//!   nothing to empty, because bytes go straight to the GDMA. Both read 0.
//!   `CAM_UPDATE` reads back 0: every field is taken live, since the TRM
//!   does not say which ones it latches and its own procedure writes
//!   `CAM_REC_DATA_BYTELEN` after setting it (§29.4.3 steps 4 and 7).
//!
//! Stored and without effect: the camera clock generator (`CAM_CLK_SEL`,
//! the dividers — the pixel clock is the `clock` domain), the `VSYNC` filter,
//! the sync inversions and `CAM_VH_DE_MODE_EN` (the guest is taken to have
//! matched the sensor's polarity, see `camrx.rs`), `CAM_CLK_INV`,
//! `CAM_STOP_EN` (bytes the GDMA has no descriptor for are dropped either
//! way, with `IN_DSCR_EMPTY` raised there), and the YUV-RGB converter
//! (§29.3.6: data passes through unconverted whatever `CAM_RGB_YUV` says).
//!
//! # The LCD
//!
//! **Not modelled.** Its registers are stored with their reset values so a
//! driver's configuration reads back, `LCD_UPDATE`, `LCD_RESET` and
//! `LCD_AFIFO_RESET` read 0, and nothing is ever sent: `LCD_START` does not
//! clear itself and `LCD_TRANS_DONE_INT` is never raised.

use alloc::boxed::Box;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::camrx::{Due, Lazy, Timeline, sample8};
use super::gdma::{self, GdmaLink, Peripheral};
use super::{Block, IntBits, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{MemAttrs, MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::dev::camera::dvp::{self, DvpPort};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32s3.lcd-cam";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// The registers decoded: `0x000`-`0x0fc`; the rest of the window reads 0.
const REGS: usize = 64;

/// `LCD_CAM_LCD_CLOCK_REG`.
pub const LCD_CLOCK: u32 = 0x00;
/// `LCD_CAM_CAM_CTRL_REG`.
pub const CAM_CTRL: u32 = 0x04;
/// `LCD_CAM_CAM_CTRL1_REG`.
pub const CAM_CTRL1: u32 = 0x08;
/// `LCD_CAM_LCD_USER_REG`.
pub const LCD_USER: u32 = 0x14;
/// `LCD_CAM_LCD_MISC_REG`.
pub const LCD_MISC: u32 = 0x18;
/// `LCD_CAM_LC_DMA_INT_ENA_REG`.
pub const LC_DMA_INT_ENA: u32 = 0x64;
/// `LCD_CAM_LC_DMA_INT_RAW_REG`.
pub const LC_DMA_INT_RAW: u32 = 0x68;
/// `LCD_CAM_LC_DMA_INT_ST_REG`.
pub const LC_DMA_INT_ST: u32 = 0x6c;
/// `LCD_CAM_LC_DMA_INT_CLR_REG`.
pub const LC_DMA_INT_CLR: u32 = 0x70;
/// `LCD_CAM_LC_REG_DATE_REG`.
pub const LC_REG_DATE: u32 = 0xfc;

/// `CAM_CTRL`: `CAM_UPDATE`, self-clearing.
pub const CAM_UPDATE: u32 = 1 << 4;
/// `CAM_CTRL`: `CAM_BYTE_ORDER`.
pub const CAM_BYTE_ORDER: u32 = 1 << 5;
/// `CAM_CTRL`: `CAM_BIT_ORDER`.
pub const CAM_BIT_ORDER: u32 = 1 << 6;
/// `CAM_CTRL`: `CAM_LINE_INT_EN`.
pub const CAM_LINE_INT_EN: u32 = 1 << 7;
/// `CAM_CTRL`: `CAM_VS_EOF_EN`.
pub const CAM_VS_EOF_EN: u32 = 1 << 8;
/// `CAM_CTRL1`: `CAM_REC_DATA_BYTELEN`, bits 15:0.
pub const CAM_REC_DATA_BYTELEN: u32 = 0xffff;
/// `CAM_CTRL1`: `CAM_LINE_INT_NUM`'s shift (six bits).
pub const CAM_LINE_INT_NUM_SHIFT: u32 = 16;
/// `CAM_CTRL1`: `CAM_2BYTE_EN`.
pub const CAM_2BYTE_EN: u32 = 1 << 24;
/// `CAM_CTRL1`: `CAM_START`.
pub const CAM_START: u32 = 1 << 29;
/// `CAM_CTRL1`: `CAM_RESET`, write-only.
pub const CAM_RESET: u32 = 1 << 30;
/// `CAM_CTRL1`: `CAM_AFIFO_RESET`, write-only.
pub const CAM_AFIFO_RESET: u32 = 1 << 31;
const LCD_UPDATE: u32 = 1 << 20;
const LCD_RESET: u32 = 1 << 28;
const LCD_AFIFO_RESET: u32 = 1 << 27;

/// `LCD_CAM_LCD_VSYNC_INT`.
pub const LCD_VSYNC_INT: u32 = 1 << 0;
/// `LCD_CAM_LCD_TRANS_DONE_INT`.
pub const LCD_TRANS_DONE_INT: u32 = 1 << 1;
/// `LCD_CAM_CAM_VSYNC_INT`.
pub const CAM_VSYNC_INT: u32 = 1 << 2;
/// `LCD_CAM_CAM_HS_INT`.
pub const CAM_HS_INT: u32 = 1 << 3;
const INT_MASK: u32 = 0xf;

fn reset_words() -> [u32; REGS] {
    let mut w = [0u32; REGS];
    w[(LCD_MISC / 4) as usize] = 17 << 1; // LCD_AFIFO_THRESHOLD_NUM
    w[(LC_REG_DATE / 4) as usize] = 0x0200_3020;
    w
}

#[derive(Debug, Clone)]
struct State {
    words: [u32; REGS],
    ints: IntBits,
    tl: Timeline,
    /// Bytes since the last EOF, for `CAM_REC_DATA_BYTELEN`.
    rec_count: u32,
    /// Lines since the last `CAM_HS_INT` or `VSYNC`.
    lines: u32,
}

impl State {
    fn reset(ticks: u64) -> State {
        let mut tl = Timeline::new();
        tl.ticks = ticks;
        State {
            words: reset_words(),
            ints: IntBits::default(),
            tl,
            rec_count: 0,
            lines: 0,
        }
    }

    fn word(&self, offset: u32) -> u32 {
        self.words[(offset / 4) as usize]
    }

    /// Line `index`'s bytes as they go to the GDMA (Table 29.3-3), split at
    /// each EOF, with the counts and interrupts of the line's end applied.
    fn end_line(&mut self, index: u32, last: bool) -> Vec<(Vec<u8>, bool)> {
        let ctrl = self.word(CAM_CTRL);
        let ctrl1 = self.word(CAM_CTRL1);
        let mut bytes = Vec::new();
        if let Some((samples, bus_bits)) = self.tl.line(index) {
            let flip = |b: u8| {
                if ctrl & CAM_BIT_ORDER != 0 {
                    b.reverse_bits()
                } else {
                    b
                }
            };
            if ctrl1 & CAM_2BYTE_EN != 0 {
                bytes.reserve(2 * samples.len());
                for &s in samples {
                    let (lo, hi) = (flip(s as u8), flip((s >> 8) as u8));
                    if ctrl & CAM_BYTE_ORDER != 0 {
                        bytes.extend_from_slice(&[hi, lo]);
                    } else {
                        bytes.extend_from_slice(&[lo, hi]);
                    }
                }
            } else {
                bytes.extend(samples.iter().map(|&s| flip(sample8(s, bus_bits))));
            }
        }
        let mut out = Vec::new();
        if ctrl & CAM_VS_EOF_EN != 0 {
            out.push((bytes, last));
        } else {
            let limit = (ctrl1 & CAM_REC_DATA_BYTELEN) + 1;
            let mut rest = bytes.as_slice();
            while !rest.is_empty() {
                let take = (limit - self.rec_count.min(limit - 1)).min(rest.len() as u32);
                self.rec_count += take;
                let eof = self.rec_count >= limit;
                if eof {
                    self.rec_count = 0;
                }
                out.push((rest[..take as usize].to_vec(), eof));
                rest = &rest[take as usize..];
            }
        }
        self.lines += 1;
        let num = (ctrl1 >> CAM_LINE_INT_NUM_SHIFT) & 0x3f;
        if ctrl & CAM_LINE_INT_EN != 0 && self.lines > num {
            self.ints.raw |= CAM_HS_INT;
            self.lines = 0;
        }
        if last {
            self.vsync();
        }
        out
    }

    /// `VSYNC`: the start of the vertical blanking.
    fn vsync(&mut self) {
        self.ints.raw |= CAM_VSYNC_INT;
        self.lines = 0;
    }
}

struct Shared {
    state: Mutex<State>,
    port: Arc<DvpPort>,
    dma: Arc<GdmaLink>,
    irq: OutPin,
    lazy: Lazy,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Shared {
    fn drive(&self) {
        let level = self.state.lock().ints.level();
        self.irq.drive(level);
    }

    /// Run to `target`, one thing due at a time, handing each line to the
    /// GDMA with nothing of ours locked.
    fn advance_to(&self, target: u64) {
        let was = self.lazy.enter(true);
        loop {
            let due = {
                let mut s = self.state.lock();
                let due = s.tl.take(target);
                if due.is_none() {
                    self.lazy.publish(&s.tl);
                }
                due
            };
            let pushes = match due {
                None => break,
                Some(Due::Begin) => {
                    // The sensor is asked with nothing of ours held.
                    let frame = self.port.frame();
                    let mut s = self.state.lock();
                    let empty = s.tl.begin(frame);
                    let mut pushes = Vec::new();
                    if empty {
                        s.vsync();
                        if s.word(CAM_CTRL) & CAM_VS_EOF_EN != 0 {
                            pushes.push((Vec::new(), true));
                        }
                    }
                    self.lazy.publish(&s.tl);
                    pushes
                }
                Some(Due::Line { index, last }) => {
                    let mut s = self.state.lock();
                    let pushes = s.end_line(index, last);
                    self.lazy.publish(&s.tl);
                    pushes
                }
            };
            for (bytes, eof) in pushes {
                self.dma.push(Peripheral::LCD_CAM, &bytes, eof);
            }
            self.drive();
        }
        self.lazy.enter(was);
    }

    fn read_reg(&self, offset: u32) -> u32 {
        let s = self.state.lock();
        match offset {
            LC_DMA_INT_RAW => s.ints.raw,
            LC_DMA_INT_ST => s.ints.st(),
            LC_DMA_INT_ENA => s.ints.ena,
            LC_DMA_INT_CLR => 0,
            o if (o as usize / 4) < REGS => s.word(o),
            _ => 0,
        }
    }

    fn write_reg(&self, offset: u32, value: u32, mask: u32) {
        let bits = value & mask;
        // Starting needs the sensor's blanking, asked before our lock.
        let frame = (offset == CAM_CTRL1 && bits & (CAM_START | CAM_RESET) != 0)
            .then(|| self.port.frame())
            .flatten();
        let mut moved = false;
        {
            let mut s = self.state.lock();
            match offset {
                LC_DMA_INT_ENA => s.ints.ena = merge(s.ints.ena, value, mask) & INT_MASK,
                LC_DMA_INT_CLR => s.ints.raw &= !(bits & INT_MASK),
                LC_DMA_INT_RAW | LC_DMA_INT_ST => {}
                CAM_CTRL => {
                    let slot = &mut s.words[(CAM_CTRL / 4) as usize];
                    *slot = merge(*slot, value, mask) & !CAM_UPDATE;
                }
                CAM_CTRL1 => {
                    let was = s.word(CAM_CTRL1);
                    let now = merge(was, value, mask) & !(CAM_RESET | CAM_AFIFO_RESET);
                    s.words[(CAM_CTRL1 / 4) as usize] = now;
                    if bits & CAM_RESET != 0 {
                        s.rec_count = 0;
                        s.lines = 0;
                        s.tl.stop();
                        if now & CAM_START != 0 {
                            s.tl.start(frame.as_deref());
                        }
                        moved = true;
                    } else if was & CAM_START == 0 && now & CAM_START != 0 {
                        s.tl.start(frame.as_deref());
                        moved = true;
                    } else if was & CAM_START != 0 && now & CAM_START == 0 {
                        s.tl.stop();
                        moved = true;
                    }
                }
                LCD_USER => {
                    let slot = &mut s.words[(LCD_USER / 4) as usize];
                    *slot = merge(*slot, value, mask) & !(LCD_UPDATE | LCD_RESET);
                }
                LCD_MISC => {
                    let slot = &mut s.words[(LCD_MISC / 4) as usize];
                    *slot = merge(*slot, value, mask) & !LCD_AFIFO_RESET;
                }
                o if (o as usize / 4) < REGS => {
                    let slot = &mut s.words[(o / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
                _ => {}
            }
            self.lazy.publish(&s.tl);
        }
        self.drive();
        if moved {
            self.lazy.moved();
        }
    }
}

impl Block for Shared {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        self.lazy.sync(MemAttrs::DEFAULT.with_debug(debug));
        self.read_reg(offset)
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        self.lazy.sync(MemAttrs::DEFAULT);
        self.write_reg(offset, value, mask);
    }
}

/// The ESP32-S3 LCD_CAM controller (its camera side).
pub struct LcdCam {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for LcdCam {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LcdCam").finish_non_exhaustive()
    }
}

impl LcdCam {
    /// Build one from properties: `sensor`, the DVP port its camera drives
    /// (default `"dvp0"`), and `dma`, the GDMA link (default `"gdma"`).
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on an unknown property; [`Error::Config`] if a
    /// name is already another kind of host object.
    pub fn new(props: &Props) -> Result<LcdCam> {
        let mut r = props.reader();
        let sensor = r.or_str("sensor", dvp::DEFAULT_PORT)?.to_string();
        let dma = r.or_str("dma", gdma::DEFAULT_LINK)?.to_string();
        r.finish()?;
        Ok(LcdCam::with_parts(
            dvp::attach(props, &sensor)?,
            gdma::attach(props, &dma)?,
        ))
    }

    /// A controller on `port`, writing through `dma`.
    #[must_use]
    pub fn with_parts(port: Arc<DvpPort>, dma: Arc<GdmaLink>) -> LcdCam {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            port,
            dma,
            irq: OutPin::default(),
            lazy: Lazy::new(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        LcdCam { shared, region }
    }

    /// The port its sensor drives.
    #[must_use]
    pub fn port(&self) -> &Arc<DvpPort> {
        &self.shared.port
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.shared.read_reg(offset & !3)
    }

    /// A register write, as the guest makes it (without a scheduler).
    pub fn poke(&self, offset: u32, value: u32) {
        self.shared.write_reg(offset & !3, value, !0);
    }

    /// Run to `tick` of the pixel clock, as the scheduler does.
    pub fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }
}

/// The `esp32s3.lcd-cam` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 LCD_CAM (TRM ch. 29): the DVP camera receiver into the GDMA, with its \
              VSYNC and line interrupts; the LCD side is registers only",
    properties: &[
        PropertySpec {
            name: "sensor",
            kind: ValueKind::Str,
            required: false,
            summary: "the DVP port its camera sensor drives (default \"dvp0\")",
        },
        PropertySpec {
            name: "dma",
            kind: ValueKind::Str,
            required: false,
            summary: "the GDMA link it writes through (default \"gdma\")",
        },
    ],
    construct: |props| Ok(Box::new(LcdCam::new(props)?)),
};

impl Device for LcdCam {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The sensor plugs into the port and the GDMA into the link.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.shared.state.lock();
            *s = State::reset(s.tl.ticks);
            self.shared.lazy.publish(&s.tl);
        }
        self.shared.drive();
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
        self.shared.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        w.write_seq_len(REGS as u64)?;
        for v in s.words {
            w.write_u32(v)?;
        }
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)?;
        w.write_u32(s.rec_count)?;
        w.write_u32(s.lines)?;
        s.tl.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let n = r.read_seq_len(4)?;
        if n != REGS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {REGS}"
            )));
        }
        let mut words = [0u32; REGS];
        for v in &mut words {
            *v = r.read_u32()?;
        }
        let ints = IntBits {
            raw: r.read_u32()? & INT_MASK,
            ena: r.read_u32()? & INT_MASK,
        };
        let rec_count = r.read_u32()?;
        let lines = r.read_u32()?;
        let tl = Timeline::load(r)?;
        {
            let mut s = self.shared.state.lock();
            *s = State {
                words,
                ints,
                tl,
                rec_count,
                lines,
            };
            self.shared.lazy.publish(&s.tl);
        }
        self.shared.irq.forget();
        self.shared.drive();
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.lazy.ticks()
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.lazy.next_event()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

impl Instance for LcdCam {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(LcdCam::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("sensor", ValueKind::Str))
        .prop(PropSchema::new("dma", ValueKind::Str))
        .port("irq", PortDir::Out)
        .region("")
        .region("regs")
}

#[cfg(test)]
mod tests;
