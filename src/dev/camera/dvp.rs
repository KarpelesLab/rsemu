//! The parallel camera port, as a typed interface rather than pins.
//!
//! On the board a DVP sensor drives eight to ten data lines, `PCLK`, `HREF`
//! (or `HSYNC`) and `VSYNC`, and a receiver — the STM32's DCMI, an ESP32's
//! I2S camera mode or LCD_CAM, a K210's DVP — latches the data on one `PCLK`
//! edge while the two syncs say a line and a frame are valid. Nothing in this
//! tree watches those edges one at a time, so the port is a **frame**: the
//! receiver asks for one at its own frame boundary ([`CameraSensor::frame`])
//! and gets the active lines' samples plus everything it needs to know about
//! the signalling — the blanking that sets the timing, which level of each
//! sync means "valid", which `PCLK` edge the data is stable on, and whether
//! the sensor embeds ITU-R BT.656 sync codes in the data instead.
//!
//! The receiver owns time. Its clock domain is the pixel clock, one tick a
//! `PCLK` cycle, so a line is `samples + h_blank` ticks and a frame
//! `(lines + v_blank)` lines; what it latched and when is its business.
//!
//! # Finding each other
//!
//! By name, through the build's host-object table, exactly as an SD card and
//! its controller meet in a slot: the sensor's `port` property and the
//! receiver's `sensor` property name the same [`DvpPort`], whichever is built
//! first creates it, and the sensor plugs itself in at realize. It is a
//! rendezvous — nothing crosses from the host here; the picture does that
//! through [`super::scene`].

use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::error::Result;
use crate::core::hosts::{HostKind, HostObjects};
use crate::core::props::Props;
use crate::core::sync::{LockRank, Mutex};

/// The port a receiver and a sensor meet at when the machine file names none.
pub const DEFAULT_PORT: &str = "dvp0";

/// How a sensor signals its frame, beyond the data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct DvpTiming {
    /// `PCLK` cycles of horizontal blanking after each line's samples.
    pub h_blank: u32,
    /// Lines of vertical blanking after the last active line.
    pub v_blank: u32,
    /// `HREF`/`HSYNC` is high while a line's data is valid (low otherwise).
    pub hsync_high_valid: bool,
    /// `VSYNC` is high during vertical blanking (low during the frame).
    pub vsync_high_blank: bool,
    /// The data is stable on the rising `PCLK` edge (else the falling one).
    pub pclk_rising: bool,
    /// The sensor embeds BT.656 `SAV`/`EAV` codes in the data stream.
    pub embedded: bool,
}

impl DvpTiming {
    /// The common OmniVision default: `HREF` high for valid data, `VSYNC`
    /// pulsing high in the vertical blanking, data latched on the rising
    /// edge, no embedded codes, with the blanking given.
    #[must_use]
    pub const fn new(h_blank: u32, v_blank: u32) -> DvpTiming {
        DvpTiming {
            h_blank,
            v_blank,
            hsync_high_valid: true,
            vsync_high_blank: true,
            pclk_rising: true,
            embedded: false,
        }
    }

    /// The same with the sync polarities given.
    #[must_use]
    pub const fn with_polarity(mut self, hsync_high_valid: bool, vsync_high_blank: bool) -> Self {
        self.hsync_high_valid = hsync_high_valid;
        self.vsync_high_blank = vsync_high_blank;
        self
    }

    /// The same with the data latched on the `rising` edge or not.
    #[must_use]
    pub const fn with_pclk_rising(mut self, rising: bool) -> Self {
        self.pclk_rising = rising;
        self
    }

    /// The same with BT.656 codes embedded or not.
    #[must_use]
    pub const fn with_embedded(mut self, embedded: bool) -> Self {
        self.embedded = embedded;
        self
    }
}

/// The ITU-R BT.656 `XY` bytes a sensor in embedded-sync mode sends after
/// `FF 00 00` (Recommendation BT.656-5, Table 2, field 1): start and end of
/// active video in an active line, and in a blanking line.
pub mod bt656 {
    /// `SAV` in an active line: `F = 0, V = 0, H = 0`.
    pub const SAV_ACTIVE: u8 = 0x80;
    /// `EAV` in an active line: `H = 1`.
    pub const EAV_ACTIVE: u8 = 0x9d;
    /// `SAV` in a vertical-blanking line: `V = 1`.
    pub const SAV_BLANK: u8 = 0xab;
    /// `EAV` in a vertical-blanking line: `V = 1, H = 1`.
    pub const EAV_BLANK: u8 = 0xb6;
}

/// One frame as a sensor drives it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct DvpFrame {
    /// The signalling.
    pub timing: DvpTiming,
    /// Data bus width: 8 or 10.
    pub bus_bits: u8,
    /// The samples of each active line, one per `PCLK` with `HREF` valid.
    pub lines: Vec<Vec<u16>>,
    /// `PCLK`s a full line's data phase takes: the longest line. A JPEG's
    /// last line is shorter than the others, and the line period does not
    /// change for it.
    pub line_samples: u32,
    /// The frame is a JPEG stream, whose line count and lengths are the
    /// stream's rather than the window's.
    pub jpeg: bool,
}

impl DvpFrame {
    /// A frame of `lines`, with `timing`, on an 8- or 10-bit bus.
    #[must_use]
    pub fn new(timing: DvpTiming, bus_bits: u8, lines: Vec<Vec<u16>>, jpeg: bool) -> DvpFrame {
        let line_samples = lines.iter().map(|l| l.len() as u32).max().unwrap_or(0);
        DvpFrame {
            timing,
            bus_bits,
            lines,
            line_samples,
            jpeg,
        }
    }

    /// The same, with the data phase of a line held at `samples` `PCLK`s
    /// however short the lines are (a JPEG's lines are its own chunks).
    #[must_use]
    pub fn with_line_samples(mut self, samples: u32) -> DvpFrame {
        self.line_samples = self.line_samples.max(samples);
        self
    }

    /// `PCLK` cycles from one line's start to the next.
    #[must_use]
    pub fn line_period(&self) -> u64 {
        (u64::from(self.line_samples) + u64::from(self.timing.h_blank)).max(1)
    }

    /// `PCLK` cycles from one frame's first active line to the next frame's.
    #[must_use]
    pub fn frame_period(&self) -> u64 {
        (self.lines.len() as u64 + u64::from(self.timing.v_blank)).max(1) * self.line_period()
    }
}

/// A camera a receiver pulls frames from.
pub trait CameraSensor: Send + Sync + fmt::Debug {
    /// The frame the sensor drives starting now, or `None` while it drives
    /// nothing — powered down, held in reset, in standby, or with its outputs
    /// disabled. Called by the receiver at its own frame boundary, with no
    /// lock of the receiver's held.
    fn frame(&self) -> Option<Arc<DvpFrame>>;
}

/// The socket a sensor plugs into and a receiver reads from.
pub struct DvpPort {
    sensor: Mutex<Option<Arc<dyn CameraSensor>>>,
}

impl fmt::Debug for DvpPort {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DvpPort")
            .field("plugged", &self.sensor.lock().is_some())
            .finish()
    }
}

impl Default for DvpPort {
    fn default() -> DvpPort {
        DvpPort::new()
    }
}

impl DvpPort {
    /// An empty port.
    #[must_use]
    pub fn new() -> DvpPort {
        DvpPort {
            sensor: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    /// Plug `sensor` in, replacing whatever was there.
    pub fn plug(&self, sensor: Arc<dyn CameraSensor>) {
        *self.sensor.lock() = Some(sensor);
    }

    /// The sensor plugged in, if any.
    #[must_use]
    pub fn sensor(&self) -> Option<Arc<dyn CameraSensor>> {
        self.sensor.lock().clone()
    }

    /// The next frame of the sensor plugged in, if there is one and it is
    /// driving.
    #[must_use]
    pub fn frame(&self) -> Option<Arc<DvpFrame>> {
        self.sensor()?.frame()
    }
}

/// The kind a port is filed under: a rendezvous, nothing crosses from the host.
pub const KIND: HostKind = HostKind::rendezvous("dvp");

/// The port `name` in the build `props` belong to, creating it on first
/// mention; a `Props` of no build gets a private one.
///
/// # Errors
///
/// [`crate::Error::Config`] if the name is already another kind of object.
pub fn attach(props: &Props, name: &str) -> Result<Arc<DvpPort>> {
    props.host(KIND, name, DvpPort::new)
}

/// The port `name` in `hosts`, creating it on first mention.
///
/// # Errors
///
/// As [`attach`].
pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<DvpPort>> {
    hosts.open(KIND, name, DvpPort::new)
}

/// Every open port name, in order.
#[must_use]
pub fn names(hosts: &HostObjects) -> Vec<alloc::string::String> {
    hosts.names(KIND)
}
