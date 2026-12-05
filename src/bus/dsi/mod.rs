//! MIPI DSI, at the transaction level: a host controller, the peripheral
//! on the far end of its link, and the two things that cross it — packets
//! and a video stream.
//!
//! # What is modelled, and what is not
//!
//! A DSI link is one clock lane and one to four data lanes of D-PHY, each
//! switching between high-speed differential signalling and low-power
//! single-ended escape sequences, with a bus turnaround whenever the
//! peripheral has to answer. **None of that is visible to a guest** past
//! the host controller's own status bits: firmware writes a packet header
//! and a payload into the host's FIFOs, and reads an answer back out. So
//! this module carries what the protocol carries and nothing below it:
//!
//! * a [`Packet`] — virtual channel, data type and payload — for every
//!   command, read request and memory write the host sends;
//! * a [`Response`] for the ones that ask for one;
//! * a [`VideoFeed`] for video mode, where the host streams a display
//!   controller's pixels continuously and the peripheral, a "dumb" panel in
//!   the specification's sense, shows them as they arrive.
//!
//! The data-type codes are MIPI DSI's, as ST restates them in RM0386's DSI
//! Host chapter (the `DT` field of `DSI_GHCR`) and as both panel datasheets
//! use them; the DCS command numbers in [`dcs`] are MIPI DCS's, which the
//! Orise OTM8009A and Novatek NT35510 datasheets restate and ST's
//! BSD-3-Clause component drivers name (`otm8009a_reg.h`, `nt35510_reg.h`).
//!
//! # The handles
//!
//! A peripheral publishes a [`DsiPort`] as
//! [`ExportId::DSI_PERIPHERAL`](crate::core::device::ExportId::DSI_PERIPHERAL),
//! and a display controller that can feed a link publishes a [`SourcePort`]
//! as [`ExportId::PIXEL_SOURCE`](crate::core::device::ExportId::PIXEL_SOURCE).
//! The host names both in its machine-file object (`panel = lcd`, `ltdc =
//! ltdc`) and takes them at bind.
//!
//! `no_std + alloc`, no dependencies.

use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

/// A DSI packet's data type: the low six bits of its header's first byte.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DataType(pub u8);

impl DataType {
    /// Generic short write, no parameters.
    pub const GENERIC_SHORT_WRITE_0: DataType = DataType(0x03);
    /// Generic short write, one parameter.
    pub const GENERIC_SHORT_WRITE_1: DataType = DataType(0x13);
    /// Generic short write, two parameters.
    pub const GENERIC_SHORT_WRITE_2: DataType = DataType(0x23);
    /// Generic read, no parameters.
    pub const GENERIC_READ_0: DataType = DataType(0x04);
    /// Generic read, one parameter.
    pub const GENERIC_READ_1: DataType = DataType(0x14);
    /// Generic read, two parameters.
    pub const GENERIC_READ_2: DataType = DataType(0x24);
    /// DCS short write: a command and no parameter.
    pub const DCS_SHORT_WRITE_0: DataType = DataType(0x05);
    /// DCS short write: a command and one parameter.
    pub const DCS_SHORT_WRITE_1: DataType = DataType(0x15);
    /// DCS read: a command whose answer comes back.
    pub const DCS_READ: DataType = DataType(0x06);
    /// Set maximum return packet size: two bytes, least significant first.
    pub const SET_MAX_RETURN_SIZE: DataType = DataType(0x37);
    /// Null packet, long.
    pub const NULL: DataType = DataType(0x09);
    /// Blanking packet, long.
    pub const BLANKING: DataType = DataType(0x19);
    /// Generic long write.
    pub const GENERIC_LONG_WRITE: DataType = DataType(0x29);
    /// DCS long write: a command and its parameters, or a memory write and
    /// its pixels.
    pub const DCS_LONG_WRITE: DataType = DataType(0x39);

    /// Whether a packet of this type is long — a word count and a payload —
    /// rather than short, two data bytes in the header. MIPI DSI puts the
    /// long types at `0x09`-`0x39` with the low nibble `9`, `0xA`-`0xE`, and
    /// the pixel stream types; of those a host's generic interface sends
    /// only the ones named above, so the rule is the low nibble.
    #[must_use]
    pub const fn is_long(self) -> bool {
        matches!(self.0 & 0x0f, 0x09..=0x0e)
    }

    /// Whether the peripheral is expected to answer.
    #[must_use]
    pub const fn is_read(self) -> bool {
        matches!(self.0, 0x04 | 0x14 | 0x24 | 0x06)
    }

    /// How many of a short packet's two data bytes carry something.
    #[must_use]
    pub const fn short_len(self) -> usize {
        match self.0 {
            0x03 | 0x04 => 0,
            0x13 | 0x14 | 0x05 | 0x06 => 1,
            _ => 2,
        }
    }
}

/// One packet from the host: its virtual channel, its data type, and what it
/// carries — a short packet's data bytes (as many as [`DataType::short_len`]
/// says) or a long packet's payload.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Packet {
    /// The virtual channel, 0-3.
    pub vc: u8,
    /// The data type.
    pub dt: DataType,
    /// The data bytes or the payload.
    pub data: Vec<u8>,
}

impl Packet {
    /// A packet on channel `vc`.
    #[must_use]
    pub fn new(vc: u8, dt: DataType, data: Vec<u8>) -> Packet {
        Packet {
            vc: vc & 3,
            dt,
            data,
        }
    }
}

/// What a peripheral answers a packet with.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Response {
    /// Nothing: a write, or a read nobody answers.
    None,
    /// The bytes of a read response, short or long — the host puts them in
    /// its read FIFO whichever packet carried them.
    Read(Vec<u8>),
    /// An acknowledge-and-error report, the sixteen error bits.
    Error(u16),
}

/// How a host packs a pixel on the link: `DSI_LCOLCR.COLC`'s codings,
/// reduced to what reaches the peripheral.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum ColorCoding {
    /// Sixteen bits, 5-6-5.
    Rgb565,
    /// Eighteen bits, 6-6-6.
    Rgb666,
    /// Twenty-four bits, 8-8-8.
    #[default]
    Rgb888,
}

impl ColorCoding {
    /// What a pixel looks like after it has been through this coding: the
    /// bits the link drops are gone, and the panel's expansion back to eight
    /// bits replicates the top ones into them.
    #[must_use]
    pub const fn quantize(self, rgb: [u8; 3]) -> [u8; 3] {
        match self {
            ColorCoding::Rgb565 => [
                expand(rgb[0] >> 3, 5),
                expand(rgb[1] >> 2, 6),
                expand(rgb[2] >> 3, 5),
            ],
            ColorCoding::Rgb666 => [
                expand(rgb[0] >> 2, 6),
                expand(rgb[1] >> 2, 6),
                expand(rgb[2] >> 2, 6),
            ],
            ColorCoding::Rgb888 => rgb,
        }
    }

    /// Append one pixel to a DCS memory write's payload, as MIPI DCS packs
    /// it: 16 bpp as `RRRRRGGG GGGBBBBB`, 18 bpp as three bytes with each
    /// channel in the top six bits, 24 bpp as R, G, B.
    pub fn pack(self, rgb: [u8; 3], out: &mut Vec<u8>) {
        match self {
            ColorCoding::Rgb565 => {
                let v = (u16::from(rgb[0] >> 3) << 11)
                    | (u16::from(rgb[1] >> 2) << 5)
                    | u16::from(rgb[2] >> 3);
                out.extend_from_slice(&v.to_be_bytes());
            }
            ColorCoding::Rgb666 => {
                out.extend_from_slice(&[rgb[0] & 0xfc, rgb[1] & 0xfc, rgb[2] & 0xfc])
            }
            ColorCoding::Rgb888 => out.extend_from_slice(&rgb),
        }
    }
}

/// Widen a `bits`-bit channel to eight by replicating its top bits into the
/// low ones, so full scale stays full scale.
#[must_use]
pub const fn expand(value: u8, bits: u32) -> u8 {
    let v = (value as u32) & ((1 << bits) - 1);
    let wide = (v << (8 - bits)) | (v >> (2 * bits - 8));
    wide as u8
}

/// A display controller's output, as a link that carries it sees it.
///
/// The LTDC is the one in this tree: in video mode the host streams it, and
/// in adapted command mode it sends one frame of it as DCS memory writes.
pub trait PixelSource: Send + Sync + fmt::Debug {
    /// The active area, `(width, height)`, as the controller is programmed
    /// now — `(0, 0)` when it is not running.
    fn active_size(&self) -> (u32, u32);

    /// Frames the controller has completed; monotonic.
    fn generation(&self) -> u64;

    /// Fill `dst` with active line `y` as RGB intensities. **No side
    /// effects**: the [`MemAttrs::debug`](crate::core::space::MemAttrs::debug)
    /// rule applied to a picture.
    fn read_line(&self, y: u32, dst: &mut [[u8; 3]]);
}

/// The video stream a host feeds a peripheral in video mode.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct VideoFeed {
    /// Where the pixels come from.
    pub source: Arc<dyn PixelSource>,
    /// How the link packs them.
    pub coding: ColorCoding,
}

impl VideoFeed {
    /// A feed of `source`'s pixels, packed as `coding`.
    #[must_use]
    pub fn new(source: Arc<dyn PixelSource>, coding: ColorCoding) -> VideoFeed {
        VideoFeed { source, coding }
    }
}

/// A DSI peripheral: what a host on the other end of the link can do to it.
///
/// `Send + Sync` like every device-facing trait. Every method is called with
/// **no lock of the host's held**, so an implementation may take its own.
pub trait DsiPeripheral: Send + Sync + fmt::Debug {
    /// Deliver one packet; answer it if it is a read.
    fn packet(&self, packet: &Packet) -> Response;

    /// Start (`Some`) or stop (`None`) a video-mode stream.
    fn video(&self, feed: Option<VideoFeed>);

    /// Whether the peripheral's tearing-effect report is on — what a host
    /// that asks for one (`DSI_CMCR.TEARE`) gets an answer to.
    fn tearing_effect(&self) -> bool;
}

/// The handle a DSI peripheral publishes as
/// [`ExportId::DSI_PERIPHERAL`](crate::core::device::ExportId::DSI_PERIPHERAL).
#[derive(Debug, Clone)]
pub struct DsiPort(pub Arc<dyn DsiPeripheral>);

/// The handle a display controller publishes as
/// [`ExportId::PIXEL_SOURCE`](crate::core::device::ExportId::PIXEL_SOURCE).
#[derive(Debug, Clone)]
pub struct SourcePort(pub Arc<dyn PixelSource>);

/// MIPI DCS command numbers, as the OTM8009A and NT35510 datasheets restate
/// them.
pub mod dcs {
    /// No operation.
    pub const NOP: u8 = 0x00;
    /// Software reset.
    pub const SWRESET: u8 = 0x01;
    /// Read display identification: three bytes, ID1-ID3.
    pub const RDDID: u8 = 0x04;
    /// Read display power mode.
    pub const RDDPM: u8 = 0x0a;
    /// Read display `MADCTL`.
    pub const RDDMADCTL: u8 = 0x0b;
    /// Read display pixel format.
    pub const RDDCOLMOD: u8 = 0x0c;
    /// Sleep in.
    pub const SLPIN: u8 = 0x10;
    /// Sleep out.
    pub const SLPOUT: u8 = 0x11;
    /// Partial mode on.
    pub const PTLON: u8 = 0x12;
    /// Normal display mode on.
    pub const NORON: u8 = 0x13;
    /// Display inversion off.
    pub const INVOFF: u8 = 0x20;
    /// Display inversion on.
    pub const INVON: u8 = 0x21;
    /// Display off.
    pub const DISPOFF: u8 = 0x28;
    /// Display on.
    pub const DISPON: u8 = 0x29;
    /// Column address set.
    pub const CASET: u8 = 0x2a;
    /// Page (row) address set.
    pub const PASET: u8 = 0x2b;
    /// Memory write.
    pub const RAMWR: u8 = 0x2c;
    /// Memory read.
    pub const RAMRD: u8 = 0x2e;
    /// Tearing effect line off.
    pub const TEOFF: u8 = 0x34;
    /// Tearing effect line on.
    pub const TEON: u8 = 0x35;
    /// Memory data access control.
    pub const MADCTL: u8 = 0x36;
    /// Idle mode off.
    pub const IDMOFF: u8 = 0x38;
    /// Idle mode on.
    pub const IDMON: u8 = 0x39;
    /// Interface pixel format.
    pub const COLMOD: u8 = 0x3a;
    /// Memory write continue.
    pub const RAMWRC: u8 = 0x3c;
    /// Memory read continue.
    pub const RAMRDC: u8 = 0x3e;
    /// Set tearing effect scan line.
    pub const STESL: u8 = 0x44;
    /// Write display brightness.
    pub const WRDISBV: u8 = 0x51;
    /// Read display brightness.
    pub const RDDISBV: u8 = 0x52;
    /// Write CTRL display.
    pub const WRCTRLD: u8 = 0x53;
    /// Read CTRL display.
    pub const RDCTRLD: u8 = 0x54;
    /// Write content adaptive brightness control.
    pub const WRCABC: u8 = 0x55;
    /// Read content adaptive brightness control.
    pub const RDCABC: u8 = 0x56;
    /// Write CABC minimum brightness.
    pub const WRCABCMB: u8 = 0x5e;
    /// Read CABC minimum brightness.
    pub const RDCABCMB: u8 = 0x5f;
    /// Read ID1.
    pub const RDID1: u8 = 0xda;
    /// Read ID2.
    pub const RDID2: u8 = 0xdb;
    /// Read ID3.
    pub const RDID3: u8 = 0xdc;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn data_types_classify_as_the_specification_lays_them_out() {
        assert!(DataType::DCS_LONG_WRITE.is_long());
        assert!(DataType::GENERIC_LONG_WRITE.is_long());
        assert!(!DataType::DCS_SHORT_WRITE_1.is_long());
        assert!(!DataType::SET_MAX_RETURN_SIZE.is_long());
        assert!(DataType::DCS_READ.is_read());
        assert!(DataType::GENERIC_READ_2.is_read());
        assert!(!DataType::DCS_SHORT_WRITE_0.is_read());
        assert_eq!(DataType::DCS_SHORT_WRITE_1.short_len(), 2);
        assert_eq!(DataType::DCS_SHORT_WRITE_0.short_len(), 1);
        assert_eq!(DataType::GENERIC_SHORT_WRITE_0.short_len(), 0);
    }

    #[test]
    fn codings_pack_and_quantize_as_dcs_does() {
        let mut out = Vec::new();
        ColorCoding::Rgb565.pack([0xff, 0x00, 0xff], &mut out);
        assert_eq!(out, [0xf8, 0x1f]);
        out.clear();
        ColorCoding::Rgb666.pack([0x13, 0xff, 0x80], &mut out);
        assert_eq!(out, [0x10, 0xfc, 0x80]);
        assert_eq!(ColorCoding::Rgb565.quantize([0xff, 0xff, 0xff]), [0xff; 3]);
        assert_eq!(
            ColorCoding::Rgb565.quantize([0x08, 0x04, 0x00]),
            [0x08, 0x04, 0]
        );
        assert_eq!(ColorCoding::Rgb888.quantize([1, 2, 3]), [1, 2, 3]);
        assert_eq!(expand(0x1f, 5), 0xff);
        assert_eq!(expand(0x3f, 6), 0xff);
        assert_eq!(expand(0, 6), 0);
    }
}
