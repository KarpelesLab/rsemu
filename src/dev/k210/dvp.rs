//! The K210 digital video port (`k210.dvp`, `DVP_BASE_ADDR` 0x50430000).
//!
//! The camera interface: it clocks a parallel-bus image sensor, talks to it
//! over SCCB, and writes each captured frame into memory as an RGB565
//! display image, as three planar R, G and B byte images for the KPU, or
//! both. The register block is the SDK's `dvp_t` (`dvp.h`):
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `dvp_cfg` | start/finish interrupt enables (0, 1), AI output (2), display output (3), auto (4), 4-beat burst (8), format (10:9: RGB, YUV, Y), `HREF_BURST_NUM` (19:12), `LINE_NUM` (29:20) |
//! | `0x04` `0x08` `0x0c` | `r_addr` `g_addr` `b_addr` | the AI planes |
//! | `0x10` | `cmos_cfg` | XCLK divider (7:0), XCLK enable (8), sensor `RESET` pin (16, active low), `PWDN` pin (24) |
//! | `0x14` | `sccb_cfg` | byte count (1:0), SCL low and high counts (15:8, 23:16), read data (31:24, RO) |
//! | `0x18` | `sccb_ctl` | device address (7:0, bit 0 = write), register address (15:8), write data bytes (23:16, 31:24) |
//! | `0x1c` | `axi` | AXI burst length (7:0) — storage |
//! | `0x20` | `sts` | frame start (0), frame finish (8), `DVP_EN` (16), `SCCB_EN` (24), each with a write enable one bit above |
//! | `0x24` | `reverse` | storage |
//! | `0x28` | `rgb_addr` | the display image |
//!
//! # Frames
//!
//! **Time is the block's clock domain**: a machine file gives the block a
//! `clock` and a `frame-period` in ticks of it (default 1 000 000 `[?]`; a
//! real sensor's rate is its own configuration). The sensor streams while
//! `cmos_cfg` has XCLK enabled, `RESET` released (bit set) and `PWDN`
//! clear — which is where `dvp_init`'s power-down and reset pulses leave it.
//! The first frame starts one period after streaming begins; each frame
//! then has a **start event** at the top of its period, which sets
//! `FRAME_START`, and a **finish event** seven eighths of a period later
//! `[?]` (the rest is vertical blanking).
//!
//! A frame is **captured** if `DVP_EN` is set at its finish event, or
//! `dvp_cfg.AUTO` is: the whole image is written to memory there, then
//! `FRAME_FINISH` is set, and `DVP_EN` is cleared unless in auto mode
//! `[?]`. Sampling at the end rather than the start is what lets both SDK
//! flows work — `dvp_get_image` sets `DVP_EN` just after it sees a frame
//! start, and the interrupt-driven demos set it from the frame-start
//! interrupt — at the cost of capturing a frame whose start was missed,
//! which hardware would capture partially. Firmware that waits for
//! `FRAME_START` before arming, as all of the SDK does, sees no difference.
//!
//! `sts` flags are write-one-to-clear *through their write enable*:
//! `FRAME_START | FRAME_START_WE` clears the flag, a write without the
//! enable leaves it alone (so `dvp_clear_interrupt`'s read-modify-write
//! cannot disturb the others). `DVP_EN | DVP_EN_WE` sets `DVP_EN`;
//! `DVP_EN_WE` alone clears it `[?]`.
//!
//! `irq` (PLIC 24) is `(FRAME_START && START_INT_ENABLE) || (FRAME_FINISH
//! && FINISH_INT_ENABLE)`, a level.
//!
//! ## Size and format
//!
//! `LINE_NUM` is the height. `dvp_set_image_size` writes `HREF_BURST_NUM`
//! as `width / 8 / 4` with 4-beat bursts and `width / 8` without, so the
//! width is `HREF_BURST_NUM × 32` or `× 8`. The format field says what the
//! sensor sends, two bytes per pixel: RGB565 high byte first `[?]`, or
//! YUV 4:2:2 as Y0 U Y1 V `[?]` (converted with the integer BT.601
//! equations); Y keeps only the luma, as grey `[?]`.
//!
//! ## Where pixels go
//!
//! * **Display** (`DISPLAY_OUTPUT_ENABLE`): RGB565 at `rgb_addr`, two
//!   pixels per 32-bit word **with the first pixel in the high half**:
//!   word `k` is `(p[2k] << 16) | p[2k + 1]`, stored little-endian. That is
//!   the order the SDK's LCD path sends — `lcd_draw_picture` streams the
//!   buffer as 32-bit SPI frames, most significant bit first, and the
//!   early SDK's `lcd_ram_draw_string` builds its own images the same way
//!   — so a captured frame can go to the panel untouched.
//! * **AI** (`AI_OUTPUT_ENABLE`): one byte per pixel at each of `r_addr`,
//!   `g_addr` and `b_addr`, row-major `[?]`; a five- or six-bit RGB565
//!   channel is widened by replicating its top bits `[?]`.
//!
//! Writes go to the space the block masters (`space = mem`); a write that
//! faults is dropped `[?]` (there is no error register).
//!
//! ## The sensor seam
//!
//! Another device can supply the pixels. A sensor model implements
//! [`FrameSource`] and plugs itself into the [`SensorPort`] named by this
//! block's `sensor` property (default `"dvp"`), through [`sensors`] — the
//! same named-rendezvous pattern as [`crate::bus::i2c::buses`]. With nothing
//! plugged in, the frame is a **built-in test pattern**: eight vertical
//! colour bars (white, yellow, cyan, green, magenta, red, blue, black) at
//! the configured size, encoded in the configured format, so it goes
//! through exactly the decoding a sensor's bytes would.
//!
//! The `camera` property plugs in a `camera.sensor` (`src/dev/camera`)
//! instead: it names the typed DVP port the sensor drives (`port`), and at
//! each capture the sensor's frame — its active lines, a sample a byte —
//! is what the block decodes. An empty port is the test pattern again. With
//! a `camera` the block streams whenever XCLK runs (`cmos_cfg` bit 8): the
//! sensor's own `resetb` and `pwdn` pins, wired from this block's `reset`
//! and `pwdn` outputs (`cmos_cfg` bits 16 and 24, the levels the register
//! holds), decide whether it answers SCCB and drives frames, so a driver
//! that probes for the pins' polarity — MaixPy does — finds the sensor's.
//! Without one, the test pattern streams only with `RESET` set and `PWDN`
//! clear, as for a sensor whose reset is active low.
//!
//! # SCCB
//!
//! The SCCB master drives the I²C bus named by `sccb` (default `"sccb"`,
//! [`crate::bus::i2c`]), so a sensor's register file attached there answers
//! `dvp_sccb_send_data` and `dvp_sccb_receive_data`. Writing
//! `SCCB_EN | SCCB_EN_WE` to `sts` runs one transaction:
//!
//! * `sccb_ctl` bit 0 set — a **write**: the ID byte (`sccb_ctl & 0xfe`)
//!   followed by `register address`, `wdata byte 0`, `wdata byte 1` up to
//!   the byte count (`sccb_cfg[1:0]` = 1, 2, 3 for 2, 3, 4 bytes including
//!   the ID; 0 sends the ID alone `[?]`). That is a 3-phase write, or the
//!   2-phase write that sets the register pointer before a read.
//! * bit 0 clear — a **read**: the ID with the read bit, one byte back
//!   (acknowledged with NA, SCCB's "not acknowledge"), into
//!   `sccb_cfg[31:24]`.
//!
//! The ninth bit of every byte is "don't care" to an SCCB master (SCCB
//! specification §3.2.1.3), so the transaction runs to its end whether or
//! not anybody answers; a read nobody answers returns 0xff, the idle bus.
//! The bus traffic happens at the write; `SCCB_EN` then reads 1 for as long
//! as the bits would take at the SCL counts in `sccb_cfg` (low + high ticks
//! per bit, START, nine bits per byte and STOP as [`crate::bus::i2c`]
//! prices them), and the SDK's polling loop waits that long.
//!
//! # Not modelled
//!
//! * The XCLK output itself: `cmos_cfg`'s divider is storage, and the frame
//!   rate is the property rather than a function of it.
//! * Partial frames, HREF/VSYNC polarity, the `reverse` and `axi`
//!   registers' effects, and the `dma_dbg` register some documents mention
//!   (it is not in `dvp_t`; 0x2c reads 0).
//!
//! Sources: the Kendryte standalone SDK (Copyright 2018 Canaan Inc.,
//! Apache-2.0) `lib/drivers/include/dvp.h` for the register layout and
//! `lib/drivers/dvp.c` for how firmware drives it; the same SDK's early
//! `lib/firmware/lcd.c` for the display pixel order; the OmniVision *Serial
//! Camera Control Bus Functional Specification* for SCCB; ITU-R BT.601 for
//! the colour conversion. None of the SDK's code is reproduced.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{
    Ack, Address, BYTE_HALF_PERIODS, Direction, I2cBus, START_HALF_PERIODS, STOP_HALF_PERIODS,
    buses,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "k210.dvp";
const STATE_VERSION: u32 = 1;

const BLOCK_BYTES: u64 = 0x100;

const CFG: u64 = 0x00;
const R_ADDR: u64 = 0x04;
const G_ADDR: u64 = 0x08;
const B_ADDR: u64 = 0x0c;
const CMOS_CFG: u64 = 0x10;
const SCCB_CFG: u64 = 0x14;
const SCCB_CTL: u64 = 0x18;
const AXI: u64 = 0x1c;
const STS: u64 = 0x20;
const REVERSE: u64 = 0x24;
const RGB_ADDR: u64 = 0x28;

const CFG_START_INT: u32 = 1 << 0;
const CFG_FINISH_INT: u32 = 1 << 1;
const CFG_AI_OUTPUT: u32 = 1 << 2;
const CFG_DISPLAY_OUTPUT: u32 = 1 << 3;
const CFG_AUTO: u32 = 1 << 4;
const CFG_BURST_4: u32 = 1 << 8;
const CFG_FORMAT_SHIFT: u32 = 9;
const CFG_HREF_SHIFT: u32 = 12;
const CFG_LINE_SHIFT: u32 = 20;
/// Every defined `dvp_cfg` bit.
const CFG_MASK: u32 = 0x3fff_f71f;

const CMOS_CLK_ENABLE: u32 = 1 << 8;
const CMOS_RESET: u32 = 1 << 16;
const CMOS_POWER_DOWN: u32 = 1 << 24;
const CMOS_MASK: u32 = 0x0101_01ff;

/// `sccb_cfg`'s writable bits; 31:24 is the read data.
const SCCB_CFG_MASK: u32 = 0x00ff_ff03;

const STS_FRAME_START: u32 = 1 << 0;
const STS_FRAME_START_WE: u32 = 1 << 1;
const STS_FRAME_FINISH: u32 = 1 << 8;
const STS_FRAME_FINISH_WE: u32 = 1 << 9;
const STS_DVP_EN: u32 = 1 << 16;
const STS_DVP_EN_WE: u32 = 1 << 17;
const STS_SCCB_EN: u32 = 1 << 24;
const STS_SCCB_EN_WE: u32 = 1 << 25;

const NO_EVENT: u64 = u64::MAX;

/// The interrupt output.
const IRQ_PIN: &str = "irq";
/// The sensor's reset pin, `cmos_cfg` bit 16: the level the register holds.
const RESET_PIN: &str = "reset";
/// The sensor's power-down pin, `cmos_cfg` bit 24.
const PWDN_PIN: &str = "pwdn";

const DEFAULT_FRAME_PERIOD: u64 = 1_000_000;

// ---------------------------------------------------------------------------
// The sensor seam
// ---------------------------------------------------------------------------

/// What a sensor sends on the DVP data bus, as `dvp_cfg`'s format field says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PixelFormat {
    /// RGB565, high byte first.
    Rgb565,
    /// YUV 4:2:2, Y0 U Y1 V.
    Yuv422,
    /// Luma only: a YUV 4:2:2 stream of which the block keeps the Y bytes.
    Y,
}

impl PixelFormat {
    fn from_cfg(cfg: u32) -> PixelFormat {
        match (cfg >> CFG_FORMAT_SHIFT) & 3 {
            0 => PixelFormat::Rgb565,
            3 => PixelFormat::Y,
            // 1 is YUV; 2 is undefined and taken as YUV [?].
            _ => PixelFormat::Yuv422,
        }
    }
}

/// A source of frames: what a camera sensor model implements to feed the
/// DVP.
///
/// Called at a frame's finish event, with no lock of the DVP's held.
pub trait FrameSource: Send + Sync + fmt::Debug {
    /// Append one frame of `width × height` pixels to `out` as the sensor
    /// puts it on the data bus: two bytes per pixel, row-major, in `format`.
    /// Fewer bytes than that leave the rest of the frame black.
    fn frame(&self, width: u32, height: u32, format: PixelFormat, out: &mut Vec<u8>);
}

/// A `camera.sensor` (`src/dev/camera`) on the typed DVP port its `port`
/// names, as a [`FrameSource`]: the `camera` property. Each active line's
/// samples are the bytes on the data bus (the top eight bits of a 10-bit
/// bus), cut or padded to the row the DVP was told to expect, and a frame
/// with fewer lines leaves the rest black. A JPEG stream, or a sensor
/// driving nothing (powered down, in reset or standby), gives no bytes; a
/// port nothing is plugged into gives the test pattern, as no `camera` does.
#[cfg(feature = "dev-camera")]
#[derive(Debug)]
struct CameraPort(Arc<crate::dev::camera::dvp::DvpPort>);

#[cfg(feature = "dev-camera")]
impl FrameSource for CameraPort {
    fn frame(&self, width: u32, height: u32, format: PixelFormat, out: &mut Vec<u8>) {
        // An empty socket is the board without a camera: the test pattern.
        let Some(sensor) = self.0.sensor() else {
            test_pattern(width, height, format, out);
            return;
        };
        let Some(frame) = sensor.frame() else {
            return;
        };
        if frame.jpeg {
            return;
        }
        let shift = u32::from(frame.bus_bits.saturating_sub(8));
        let row = 2 * width as usize;
        for line in frame.lines.iter().take(height as usize) {
            let start = out.len();
            out.extend(line.iter().take(row).map(|s| (s >> shift) as u8));
            out.resize(start + row, 0);
        }
    }
}

/// Where a sensor plugs into a DVP: a named rendezvous both find through
/// [`sensors`].
pub struct SensorPort {
    source: Mutex<Option<Arc<dyn FrameSource>>>,
}

impl SensorPort {
    /// An empty port.
    #[must_use]
    pub fn new() -> SensorPort {
        SensorPort {
            source: Mutex::with_rank(LockRank::LEAF, None),
        }
    }

    /// Plug `source` in, replacing whatever was.
    pub fn plug(&self, source: Arc<dyn FrameSource>) {
        *self.source.lock() = Some(source);
    }

    /// Unplug the sensor: the test pattern again.
    pub fn unplug(&self) {
        *self.source.lock() = None;
    }

    fn source(&self) -> Option<Arc<dyn FrameSource>> {
        self.source.lock().clone()
    }
}

impl Default for SensorPort {
    fn default() -> SensorPort {
        SensorPort::new()
    }
}

impl fmt::Debug for SensorPort {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let plugged = self.source.try_lock().map(|s| s.is_some());
        f.debug_struct("SensorPort")
            .field("plugged", &plugged)
            .finish()
    }
}

/// The named rendezvous between a DVP and a sensor model.
pub mod sensors {
    use super::SensorPort;
    use alloc::sync::Arc;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;

    /// The kind a sensor port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::rendezvous("dvp-sensor");

    /// The port `name` refers to in `hosts`, creating it on first mention.
    ///
    /// # Errors
    ///
    /// If another kind of host object is already open under that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<SensorPort>> {
        hosts.open(KIND, name, SensorPort::new)
    }

    /// The port `name` refers to in the build these properties are being
    /// read for — what a device's `new(props)` calls.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<SensorPort>> {
        props.host(KIND, name, SensorPort::new)
    }
}

// ---------------------------------------------------------------------------
// Pixels
// ---------------------------------------------------------------------------

/// The test pattern's bars, left to right.
const BARS: [[u8; 3]; 8] = [
    [255, 255, 255],
    [255, 255, 0],
    [0, 255, 255],
    [0, 255, 0],
    [255, 0, 255],
    [255, 0, 0],
    [0, 0, 255],
    [0, 0, 0],
];

fn rgb565(rgb: [u8; 3]) -> u16 {
    (u16::from(rgb[0] >> 3) << 11) | (u16::from(rgb[1] >> 2) << 5) | u16::from(rgb[2] >> 3)
}

fn expand565(v: u16) -> [u8; 3] {
    let r = ((v >> 11) & 0x1f) as u8;
    let g = ((v >> 5) & 0x3f) as u8;
    let b = (v & 0x1f) as u8;
    [
        (r << 3) | (r >> 2),
        (g << 2) | (g >> 4),
        (b << 3) | (b >> 2),
    ]
}

fn clamp(v: i32) -> u8 {
    v.clamp(0, 255) as u8
}

/// BT.601, full range, in integers scaled by 256.
fn to_yuv(rgb: [u8; 3]) -> (u8, u8, u8) {
    let [r, g, b] = rgb.map(i32::from);
    let y = (77 * r + 150 * g + 29 * b) >> 8;
    let u = ((-43 * r - 85 * g + 128 * b) >> 8) + 128;
    let v = ((128 * r - 107 * g - 21 * b) >> 8) + 128;
    (clamp(y), clamp(u), clamp(v))
}

fn from_yuv(y: u8, u: u8, v: u8) -> [u8; 3] {
    let (y, u, v) = (i32::from(y), i32::from(u) - 128, i32::from(v) - 128);
    [
        clamp(y + ((359 * v) >> 8)),
        clamp(y - ((88 * u + 183 * v) >> 8)),
        clamp(y + ((454 * u) >> 8)),
    ]
}

/// The built-in test pattern, as a sensor would send it.
fn test_pattern(width: u32, height: u32, format: PixelFormat, out: &mut Vec<u8>) {
    let bar = |x: u32| BARS[(x as u64 * 8 / u64::from(width.max(1))) as usize];
    for _ in 0..height {
        match format {
            PixelFormat::Rgb565 => {
                for x in 0..width {
                    out.extend_from_slice(&rgb565(bar(x)).to_be_bytes());
                }
            }
            _ => {
                for x in (0..width).step_by(2) {
                    let (y0, u0, v0) = to_yuv(bar(x));
                    let (y1, u1, v1) = to_yuv(bar(x + 1));
                    let u = ((u16::from(u0) + u16::from(u1)) / 2) as u8;
                    let v = ((u16::from(v0) + u16::from(v1)) / 2) as u8;
                    out.extend_from_slice(&[y0, u, y1, v]);
                }
            }
        }
    }
}

/// Bus bytes to RGB565 and RGB888 per pixel.
fn decode(bytes: &[u8], pixels: usize, format: PixelFormat) -> Vec<(u16, [u8; 3])> {
    let byte = |i: usize| bytes.get(i).copied().unwrap_or(0);
    let mut out = Vec::with_capacity(pixels);
    for p in 0..pixels {
        match format {
            PixelFormat::Rgb565 => {
                let v = u16::from_be_bytes([byte(2 * p), byte(2 * p + 1)]);
                out.push((v, expand565(v)));
            }
            PixelFormat::Yuv422 | PixelFormat::Y => {
                let pair = 4 * (p / 2);
                let y = byte(pair + 2 * (p % 2));
                let rgb = if format == PixelFormat::Y {
                    [y; 3]
                } else if bytes.len() < pair + 4 {
                    [0; 3]
                } else {
                    from_yuv(y, byte(pair + 1), byte(pair + 3))
                };
                out.push((rgb565(rgb), rgb));
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The block
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cfg: u32,
    r_addr: u32,
    g_addr: u32,
    b_addr: u32,
    cmos: u32,
    sccb_cfg: u32,
    rdata: u8,
    sccb_ctl: u32,
    axi: u32,
    reverse: u32,
    rgb_addr: u32,
    frame_start: bool,
    frame_finish: bool,
    dvp_en: bool,
    /// When the SCCB transaction in flight ends, or [`NO_EVENT`].
    sccb_done: u64,
    /// The next frame start, or [`NO_EVENT`] while the sensor is stopped.
    next_start: u64,
    /// The finish of the frame in progress, or [`NO_EVENT`].
    finish_at: u64,
    /// Where the block stands in its clock domain.
    tick: u64,
}

impl State {
    const POWER_ON: State = State {
        cfg: 0,
        r_addr: 0,
        g_addr: 0,
        b_addr: 0,
        cmos: 0,
        sccb_cfg: 0,
        rdata: 0,
        sccb_ctl: 0,
        axi: 0,
        reverse: 0,
        rgb_addr: 0,
        frame_start: false,
        frame_finish: false,
        dvp_en: false,
        sccb_done: NO_EVENT,
        next_start: NO_EVENT,
        finish_at: NO_EVENT,
        tick: 0,
    };

    /// Whether frames come. A board with a `camera` streams whenever XCLK
    /// runs: whether the sensor drives anything is the sensor's own state,
    /// which its `pwdn` and `resetb` pins (wired from `pwdn` and `reset`)
    /// decide. Without one, the test pattern stands in for a sensor whose
    /// reset is active low and power-down active high.
    fn streaming(&self, camera: bool) -> bool {
        if camera {
            return self.cmos & CMOS_CLK_ENABLE != 0;
        }
        self.cmos & (CMOS_CLK_ENABLE | CMOS_RESET | CMOS_POWER_DOWN) == CMOS_CLK_ENABLE | CMOS_RESET
    }

    fn next_event(&self) -> u64 {
        self.sccb_done.min(self.next_start).min(self.finish_at)
    }

    fn sts(&self) -> u32 {
        let mut v = 0;
        if self.frame_start {
            v |= STS_FRAME_START;
        }
        if self.frame_finish {
            v |= STS_FRAME_FINISH;
        }
        if self.dvp_en {
            v |= STS_DVP_EN;
        }
        if self.sccb_done != NO_EVENT {
            v |= STS_SCCB_EN;
        }
        v
    }

    fn irq(&self) -> bool {
        (self.frame_start && self.cfg & CFG_START_INT != 0)
            || (self.frame_finish && self.cfg & CFG_FINISH_INT != 0)
    }

    fn width(&self) -> u32 {
        let bursts = (self.cfg >> CFG_HREF_SHIFT) & 0xff;
        bursts * if self.cfg & CFG_BURST_4 != 0 { 32 } else { 8 }
    }

    fn height(&self) -> u32 {
        (self.cfg >> CFG_LINE_SHIFT) & 0x3ff
    }

    fn read(&self, reg: u64) -> u32 {
        match reg {
            CFG => self.cfg,
            R_ADDR => self.r_addr,
            G_ADDR => self.g_addr,
            B_ADDR => self.b_addr,
            CMOS_CFG => self.cmos,
            SCCB_CFG => self.sccb_cfg | (u32::from(self.rdata) << 24),
            SCCB_CTL => self.sccb_ctl,
            AXI => self.axi,
            STS => self.sts(),
            REVERSE => self.reverse,
            RGB_ADDR => self.rgb_addr,
            _ => 0,
        }
    }
}

/// What a frame's finish event asks for, carried out of the lock.
#[derive(Debug, Clone, Copy)]
struct Capture {
    width: u32,
    height: u32,
    format: PixelFormat,
    display: Option<u32>,
    ai: Option<[u32; 3]>,
}

/// One SCCB transaction, carried out of the lock.
#[derive(Debug, Clone, Copy)]
struct Sccb {
    ctl: u32,
    bytes: u32,
}

#[derive(Debug)]
struct Binding {
    // Weak: the space maps this block's registers, so a strong reference
    // here would close a cycle through `Registers` and keep the whole
    // machine alive after it is dropped (tests/machine_teardown.rs).
    space: Option<Weak<AddressSpace>>,
    requester: RequesterId,
}

struct Registers {
    period: u64,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    /// The sensor's `reset` and `pwdn` pins, `cmos_cfg` bits 16 and 24.
    pins: Mutex<[Option<WireSource>; 2]>,
    /// Whether a `camera` is configured: what decides [`State::streaming`].
    camera: bool,
    binding: Mutex<Binding>,
    sccb: Arc<I2cBus>,
    sensor: Arc<SensorPort>,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("period", &self.period);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.field("sensor", &self.sensor).finish()
    }
}

impl Registers {
    fn active(&self) -> u64 {
        (self.period - self.period / 8).max(1)
    }

    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        self.next_event.store(state.next_event(), Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive `irq`, `reset` and `pwdn`. Called with no lock held.
    fn refresh(&self) {
        let (level, cmos) = {
            let s = self.state.lock();
            (s.irq(), s.cmos)
        };
        let line = self.irq.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(level));
        }
        let pins = self.pins.lock().clone();
        for (pin, bit) in pins.into_iter().zip([CMOS_RESET, CMOS_POWER_DOWN]) {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(cmos & bit != 0));
            }
        }
    }

    /// Run every event up to `tick`.
    fn advance_to(&self, tick: u64) {
        loop {
            let capture = {
                let mut s = self.state.lock();
                if tick <= s.tick && s.next_event() > s.tick {
                    return;
                }
                let at = s.next_event();
                if at > tick {
                    s.tick = s.tick.max(tick);
                    self.republish(&s);
                    break;
                }
                s.tick = at;
                let mut capture = None;
                if s.sccb_done == at {
                    s.sccb_done = NO_EVENT;
                }
                if s.finish_at == at {
                    s.finish_at = NO_EVENT;
                    let auto = s.cfg & CFG_AUTO != 0;
                    if s.dvp_en || auto {
                        if !auto {
                            s.dvp_en = false;
                        }
                        capture = Some(Capture {
                            width: s.width(),
                            height: s.height(),
                            format: PixelFormat::from_cfg(s.cfg),
                            display: (s.cfg & CFG_DISPLAY_OUTPUT != 0).then_some(s.rgb_addr),
                            ai: (s.cfg & CFG_AI_OUTPUT != 0)
                                .then_some([s.r_addr, s.g_addr, s.b_addr]),
                        });
                    }
                }
                if s.next_start == at {
                    s.frame_start = true;
                    s.finish_at = at.saturating_add(self.active());
                    s.next_start = at.saturating_add(self.period);
                }
                self.republish(&s);
                capture
            };
            if let Some(capture) = capture {
                self.capture(capture);
                self.state.lock().frame_finish = true;
            }
            self.refresh();
        }
        self.refresh();
    }

    /// Write one frame to memory. Called with no lock held.
    fn capture(&self, c: Capture) {
        let pixels = c.width as usize * c.height as usize;
        let mut bytes = Vec::with_capacity(2 * pixels);
        match self.sensor.source() {
            Some(source) => source.frame(c.width, c.height, c.format, &mut bytes),
            None => test_pattern(c.width, c.height, c.format, &mut bytes),
        }
        let pixels = decode(&bytes, pixels, c.format);
        let (space, requester) = {
            let b = self.binding.lock();
            (b.space.as_ref().and_then(Weak::upgrade), b.requester)
        };
        let Some(space) = space else {
            return;
        };
        let attrs = MemAttrs::DEFAULT.with_requester(requester);
        if let Some(addr) = c.display {
            let mut image = vec![0u8; 2 * pixels.len()];
            for (i, (v, _)) in pixels.iter().enumerate() {
                // The first pixel of each pair in the word's high half.
                let at = 2 * (i ^ 1);
                if at + 2 <= image.len() {
                    image[at..at + 2].copy_from_slice(&v.to_le_bytes());
                }
            }
            // A fault is dropped: there is nowhere to report it.
            let _ = space.write_bytes(u64::from(addr), &image, attrs);
        }
        if let Some(planes) = c.ai {
            for (channel, addr) in planes.into_iter().enumerate() {
                let plane: Vec<u8> = pixels.iter().map(|(_, rgb)| rgb[channel]).collect();
                let _ = space.write_bytes(u64::from(addr), &plane, attrs);
            }
        }
    }

    /// Run an SCCB transaction on the bus. Called with no lock held; returns
    /// the byte a read got.
    fn sccb(&self, t: Sccb) -> Option<u8> {
        let bus = &self.sccb;
        // An 8-bit ID; bit 0 is the direction, so the address is the top 7.
        let address = Address::Seven(((t.ctl & 0xfe) >> 1) as u8);
        if t.ctl & 1 != 0 {
            // SCCB's ninth bit is don't-care: send every byte regardless.
            let _ = bus.start(address, Direction::Write);
            for n in 1..t.bytes {
                let _ = bus.write((t.ctl >> (8 * n)) as u8);
            }
            bus.stop();
            None
        } else {
            let ack = bus.start(address, Direction::Read);
            let byte = if ack.is_ack() {
                bus.read(Ack::Nack)
            } else {
                0xff
            };
            bus.stop();
            Some(byte)
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn write_reg(&self, reg: u64, value: u32, writer: Option<u64>) {
        let sccb = {
            let mut s = self.state.lock();
            let now = writer.map_or(s.tick, |w| w.max(s.tick));
            let mut sccb = None;
            match reg {
                CFG => s.cfg = value & CFG_MASK,
                R_ADDR => s.r_addr = value,
                G_ADDR => s.g_addr = value,
                B_ADDR => s.b_addr = value,
                CMOS_CFG => {
                    let was = s.streaming(self.camera);
                    s.cmos = value & CMOS_MASK;
                    match (was, s.streaming(self.camera)) {
                        (false, true) => s.next_start = now.saturating_add(self.period),
                        (true, false) => {
                            s.next_start = NO_EVENT;
                            s.finish_at = NO_EVENT;
                        }
                        _ => {}
                    }
                }
                SCCB_CFG => s.sccb_cfg = value & SCCB_CFG_MASK,
                SCCB_CTL => s.sccb_ctl = value,
                AXI => s.axi = value,
                REVERSE => s.reverse = value,
                RGB_ADDR => s.rgb_addr = value,
                STS => {
                    if value & STS_FRAME_START_WE != 0 && value & STS_FRAME_START != 0 {
                        s.frame_start = false;
                    }
                    if value & STS_FRAME_FINISH_WE != 0 && value & STS_FRAME_FINISH != 0 {
                        s.frame_finish = false;
                    }
                    if value & STS_DVP_EN_WE != 0 {
                        s.dvp_en = value & STS_DVP_EN != 0;
                    }
                    if value & STS_SCCB_EN_WE != 0
                        && value & STS_SCCB_EN != 0
                        && s.sccb_done == NO_EVENT
                    {
                        let bytes = (s.sccb_cfg & 3) + 1;
                        let read = s.sccb_ctl & 1 == 0;
                        let carried = if read { 2 } else { bytes };
                        let half = u64::from(
                            START_HALF_PERIODS + carried * BYTE_HALF_PERIODS + STOP_HALF_PERIODS,
                        );
                        let scl = u64::from((s.sccb_cfg >> 8) & 0xff)
                            + u64::from((s.sccb_cfg >> 16) & 0xff);
                        let ticks = (half * scl / 2).max(1);
                        s.sccb_done = now.saturating_add(ticks);
                        sccb = Some(Sccb {
                            ctl: s.sccb_ctl,
                            bytes,
                        });
                    }
                }
                _ => {}
            }
            self.republish(&s);
            sccb
        };
        if let Some(t) = sccb
            && let Some(byte) = self.sccb(t)
        {
            self.state.lock().rdata = byte;
        }
    }

    fn reset_registers(&self) {
        {
            let mut s = self.state.lock();
            let tick = s.tick;
            *s = State::POWER_ON;
            s.tick = tick;
            self.republish(&s);
        }
        self.refresh();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        // No read has a side effect: a debug read only looks.
        let value = self.state.lock().read(offset & !3);
        self.settle();
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || offset & 3 != 0 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Writes start transfers and clear flags: refused.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let writer = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        self.write_reg(
            offset,
            u32::from_le_bytes([src[0], src[1], src[2], src[3]]),
            writer,
        );
        self.refresh();
        self.settle();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The K210 digital video port.
#[derive(Debug)]
pub struct Dvp {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Dvp {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on an unknown, malformed or out-of-range
    /// property; [`Error::Config`] if a name is already some other kind of
    /// host object.
    pub fn new(props: &Props) -> Result<Dvp> {
        let mut r = props.reader();
        let sccb = r.or_str("sccb", "sccb")?;
        let sensor = r.or_str("sensor", "dvp")?;
        let camera = r.optional_str("camera")?;
        let period = r.or_range("frame-period", DEFAULT_FRAME_PERIOD, 8..=(1u64 << 48))?;
        r.finish()?;
        let sccb = buses::attach(props, sccb)?;
        let sensor = sensors::attach(props, sensor)?;
        if let Some(camera) = camera {
            #[cfg(feature = "dev-camera")]
            sensor.plug(Arc::new(CameraPort(crate::dev::camera::dvp::attach(
                props, camera,
            )?)));
            #[cfg(not(feature = "dev-camera"))]
            return Err(Error::Property(format!(
                "`camera = \"{camera}\"` needs the `dev-camera` feature, which this build lacks"
            )));
        }
        Ok(Dvp::with(period, sccb, sensor, camera.is_some()))
    }

    fn with(period: u64, sccb: Arc<I2cBus>, sensor: Arc<SensorPort>, camera: bool) -> Dvp {
        let regs = Arc::new(Registers {
            period,
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            pins: Mutex::with_rank(LockRank::WIRE, [None, None]),
            camera,
            binding: Mutex::with_rank(
                LockRank::DEVICE,
                Binding {
                    space: None,
                    requester: RequesterId::ANONYMOUS,
                },
            ),
            sccb,
            sensor,
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
        });
        let region = Arc::new(Region::io(
            "dvp",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Dvp { regs, region }
    }
}

impl Device for Dvp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for word in [
            s.cfg, s.r_addr, s.g_addr, s.b_addr, s.cmos, s.sccb_cfg, s.sccb_ctl, s.axi, s.reverse,
            s.rgb_addr,
        ] {
            w.write_u32(word)?;
        }
        w.write_u8(s.rdata)?;
        w.write_bool(s.frame_start)?;
        w.write_bool(s.frame_finish)?;
        w.write_bool(s.dvp_en)?;
        w.write_u64(s.sccb_done)?;
        w.write_u64(s.next_start)?;
        w.write_u64(s.finish_at)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::POWER_ON;
        s.cfg = r.read_u32()? & CFG_MASK;
        s.r_addr = r.read_u32()?;
        s.g_addr = r.read_u32()?;
        s.b_addr = r.read_u32()?;
        s.cmos = r.read_u32()? & CMOS_MASK;
        s.sccb_cfg = r.read_u32()? & SCCB_CFG_MASK;
        s.sccb_ctl = r.read_u32()?;
        s.axi = r.read_u32()?;
        s.reverse = r.read_u32()?;
        s.rgb_addr = r.read_u32()?;
        s.rdata = r.read_u8()?;
        s.frame_start = r.read_bool()?;
        s.frame_finish = r.read_bool()?;
        s.dvp_en = r.read_bool()?;
        s.sccb_done = r.read_u64()?;
        s.next_start = r.read_u64()?;
        s.finish_at = r.read_u64()?;
        s.tick = r.read_u64()?;
        if (s.next_start == NO_EVENT) == s.streaming(self.regs.camera)
            || (s.finish_at != NO_EVENT && s.next_start == NO_EVENT)
        {
            return Err(Error::State(format!(
                "K210 DVP snapshot's frame timing (next start {:#x}, finish {:#x}) does not \
                 match its sensor pins ({:#x})",
                s.next_start, s.finish_at, s.cmos
            )));
        }
        {
            let mut held = self.regs.state.lock();
            *held = s;
            self.regs.republish(&held);
        }
        self.regs.refresh();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_PIN => *self.regs.irq.lock() = Some(source),
            RESET_PIN => self.regs.pins.lock()[0] = Some(source),
            PWDN_PIN => self.regs.pins.lock()[1] = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "the K210 DVP drives `{IRQ_PIN}`, `{RESET_PIN}` and `{PWDN_PIN}`"
                    ),
                });
            }
        }
        self.regs.refresh();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | RESET_PIN | PWDN_PIN) {
            self.regs.refresh();
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // Frames start and finish, and SCCB completes, only at events.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that a write can be placed where its writer stands.
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Dvp {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: ctx.path().to_string(),
            message: String::from("the DVP needs the space it writes frames into (`space = mem`)"),
        })?;
        let mut binding = self.regs.binding.lock();
        binding.space = Some(Arc::downgrade(space));
        binding.requester = ctx.requester();
        Ok(())
    }
}

/// The `k210.dvp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 digital video port: frames from a plugged-in sensor or a colour-bar \
              test pattern into RGB565 and planar AI buffers, frame interrupts, the SCCB master",
    properties: &[
        PropertySpec {
            name: "sccb",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus the SCCB master drives (default `sccb`)",
        },
        PropertySpec {
            name: "sensor",
            kind: ValueKind::Str,
            required: false,
            summary: "the sensor port a camera model plugs into (default `dvp`)",
        },
        PropertySpec {
            name: "camera",
            kind: ValueKind::Str,
            required: false,
            summary: "a `camera.sensor`'s DVP port to take frames from (feature `dev-camera`)",
        },
        PropertySpec {
            name: "frame-period",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks of the block's clock per frame (default 1000000)",
        },
    ],
    construct: |props| Ok(Box::new(Dvp::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dvp::new(props)?)))
}

/// What the validator should know about `k210.dvp`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(RESET_PIN, PortDir::Out)
            .port(PWDN_PIN, PortDir::Out)
            .prop(PropSchema::new("sccb", ValueKind::Str))
            .prop(PropSchema::new("sensor", ValueKind::Str))
            .prop(PropSchema::new("camera", ValueKind::Str))
            .prop(PropSchema::new("frame-period", ValueKind::Uint).range(8, 1 << 48)),
    ]
}

#[cfg(test)]
mod tests;
