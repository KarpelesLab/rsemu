//! GalaxyCore GC0308: 640×480, Blockstream Jade's camera.
//!
//! # Source
//!
//! GalaxyCore, *GC0308 DataSheet* ("1/6.5'' VGA CMOS Image Sensor"), 2010:
//! the device address (write `0x42`, read `0x43`, §5), and the register list
//! (§6): `Chip_ID` P0:0x00, blanking `Hb` 0x01 / `Vb` 0x02 with their high
//! nibbles in 0x0F, the window height 0x09/0x0A and width 0x0B/0x0C (488 and
//! 648 by default, "win_width = final output width + 8", §5's timing),
//! `CISCTL_Mode1` 0x14 (bit 1 upside down, bit 0 mirror), `Output_format`
//! 0x24 (`[4:0]` the output data mode), `output_en` 0x25 (`data_en`,
//! `pclk_en`, `hsync_en`, `vsync_en`, all off at reset), `sync_mode` 0x26
//! (bit 2 `PCLK` polarity, bit 1 `HSYNC` and bit 0 `VSYNC` "high valid"),
//! `Debug_mode2` 0x2E (bit 0 test image), the crop window 0x46–0x4C, and the
//! page select and soft reset in 0xFE.
//!
//! The datasheet's `Chip_ID` default is `0x9A`. Production parts read `0x9B`,
//! which is what a driver probes for (OpenMV's `sensor.h`, MIT, as
//! `GC0308_PID`), so that is the default here; `chip-id = 0x9a` gives the
//! datasheet's.
//!
//! # Reading "valid"
//!
//! The datasheet's timing section (§5, "VSYNC is LOW active and HSYNC is HIGH
//! active") and the GC2145's matching figure define `VSYNC`'s active level as
//! the frame's, not the blanking's: `Bt`, the blank time, is "VSYNC no active
//! time". So `sync_mode[0] = 1` puts `VSYNC` high during the frame and low in
//! the blanking, and `[1] = 1` puts `HSYNC` high with valid data.

use super::dvp::DvpTiming;
use super::sensor::{Decoded, Regs, Spec};
use super::{Bayer, Model, PixelFormat, Render, YuvOrder};

pub(super) static SPEC: Spec = Spec {
    model: Model::Gc0308,
    address: 0x21,
    pages: 2,
    page_select: Some((0xfe, 0x01)),
    shared_from: None,
    chip_id: 0x9b,
    id_regs: &[(0, 0x00)],
    defaults,
    read_only,
    soft_reset,
    decode,
};

fn defaults(page: usize, r: &mut [u8; 256]) {
    if page != 0 {
        return;
    }
    for &(reg, v) in &[
        (0x01, 0x6a),
        (0x02, 0x70),
        (0x04, 0x96),
        (0x09, 0x01),
        (0x0a, 0xe8),
        (0x0b, 0x02),
        (0x0c, 0x88),
        (0x0d, 0x02),
        (0x0e, 0x04),
        (0x10, 0x22),
        (0x11, 0x0d),
        (0x12, 0x42),
        (0x15, 0x0a),
        (0x20, 0xff),
        (0x21, 0xff),
        (0x22, 0x40),
        (0x24, 0xa2),
        (0x26, 0x3f),
        (0x2f, 0x01),
        (0x49, 0x01),
        (0x4a, 0xe0),
        (0x4b, 0x02),
        (0x4c, 0x80),
    ] {
        r[reg] = v;
    }
}

fn read_only(page: usize, reg: u8) -> bool {
    page == 0 && reg == 0x00
}

/// `0xFE[7]`, `soft_reset`, in any page.
pub(super) fn soft_reset(_page: usize, reg: u8, value: u8) -> bool {
    reg == 0xfe && value & 0x80 != 0
}

/// The GalaxyCore "output data mode" field (GC0308 0x24, GC0328 0x44, GC2145
/// 0x84, bits 4:0), which the three datasheets number alike.
pub(super) fn format(mode: u8) -> PixelFormat {
    match mode & 0x1f {
        0x00 => PixelFormat::Yuv422(YuvOrder::Uyvy),
        0x01 => PixelFormat::Yuv422(YuvOrder::Vyuy),
        0x03 => PixelFormat::Yuv422(YuvOrder::Yvyu),
        // RGB565, and the 555/444 modes, which this model sends as 565.
        0x06..=0x0a => PixelFormat::Rgb565 { swap: false },
        0x0b => PixelFormat::Raw8(Bayer::Bggr),
        0x0c => PixelFormat::Raw8(Bayer::Rggb),
        0x0d => PixelFormat::Raw8(Bayer::Gbrg),
        0x0e => PixelFormat::Raw8(Bayer::Grbg),
        0x0f => PixelFormat::Raw10(Bayer::Rggb),
        0x11 => PixelFormat::Y8,
        0x17 => PixelFormat::Raw8(Bayer::Rggb),
        _ => PixelFormat::Yuv422(YuvOrder::Yuyv),
    }
}

/// The GalaxyCore `sync_mode` byte as signalling, with the blanking given.
pub(super) fn timing(sync: u8, h_blank: u32, v_blank: u32) -> DvpTiming {
    DvpTiming::new(h_blank.max(1), v_blank.max(1))
        .with_polarity(sync & 0x02 != 0, sync & 0x01 == 0)
        .with_pclk_rising(sync & 0x04 != 0)
}

fn decode(regs: &Regs) -> Decoded {
    let (width, height) = if regs.bit(0, 0x46, 7) {
        (regs.r16(0, 0x4b, 0x03, 0x4c), regs.r16(0, 0x49, 0x01, 0x4a))
    } else {
        (
            regs.r16(0, 0x0b, 0x03, 0x0c).saturating_sub(8),
            regs.r16(0, 0x09, 0x01, 0x0a).saturating_sub(8),
        )
    };
    let mode1 = regs.r(0, 0x14);
    let hi = regs.r(0, 0x0f);
    let hb = (u32::from(hi & 0x0f) << 8) | u32::from(regs.r(0, 0x01));
    let vb = (u32::from(hi >> 4) << 8) | u32::from(regs.r(0, 0x02));
    Decoded {
        render: Render::new(format(regs.r(0, 0x24)), width.max(1), height.max(1))
            .oriented(mode1 & 0x01 != 0, mode1 & 0x02 != 0)
            .with_test_pattern(regs.bit(0, 0x2e, 0)),
        timing: timing(regs.r(0, 0x26), hb, vb),
        streaming: regs.r(0, 0x25) & 0x0f == 0x0f,
    }
}
