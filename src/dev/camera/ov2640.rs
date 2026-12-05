//! OmniVision OV2640: 1600×1200, a DSP bank and a sensor bank, and a JPEG
//! engine whose output here is the host's own JPEG, passed through.
//!
//! # Source
//!
//! OmniVision, *OV2640 Color CMOS UXGA (2.0 MegaPixel) CameraChip
//! Implementation Guide / datasheet*, version 1.6 (2006): the SCCB address
//! (write `0x60`, read `0x61`, §"Register Set"), the two banks selected by
//! `0xFF` (`RA_DLMT`), Table 12 (bank 0, the DSP: `R_BYPASS` 0x05, `ZMOW`/
//! `ZMOH`/`ZMHH` 0x5A–0x5C, `IMAGE_MODE` 0xDA, `RESET` 0xE0) and Table 13
//! (bank 1, the sensor: `REG04` 0x04, `COM2` 0x09, `PIDH`/`PIDL` 0x0A/0x0B,
//! `COM7` 0x12, `COM10` 0x15, `MIDH`/`MIDL` 0x1C/0x1D). Defaults are that
//! table's. `PIDL` reads `0x41` in the datasheet; a later silicon revision is
//! commonly reported as `0x42`, which a board sets with `chip-id = 0x2642`.
//!
//! # What decodes
//!
//! With `R_BYPASS.0` set — its default — the DSP is bypassed and the sensor's
//! 10-bit Bayer data comes out at the `COM7` window: UXGA 1600×1200, SVGA
//! 800×600 or CIF 400×296. With the DSP on, `IMAGE_MODE` selects JPEG, Y8,
//! YUV422 (`YUYV`, or `UYVY` with the byte swap), RAW10 or RGB565 (byte swap
//! likewise), at the zoom output size `OUTW × OUTH` (both "real/4").
//! `REG04[7]` mirrors, `REG04[6]` flips, `COM7[1]` shows colour bars, and
//! `COM2[4]` is standby. `COM10` gives the sync polarities and the `PCLK`
//! edge. The blanking is this model's choice — 128 `PCLK`s a line and 32
//! lines a frame — because the dummy-pixel and dummy-line arithmetic of the
//! part is not decoded: the frame rate follows from the board's pixel clock.

use super::dvp::DvpTiming;
use super::sensor::{Decoded, Regs, Spec};
use super::{Bayer, Model, PixelFormat, Render, YuvOrder};

const DSP: usize = 0;
const SENSOR: usize = 1;

pub(super) static SPEC: Spec = Spec {
    model: Model::Ov2640,
    address: 0x30,
    pages: 2,
    page_select: Some((0xff, 0x01)),
    shared_from: None,
    chip_id: 0x2641,
    id_regs: &[(SENSOR, 0x0a), (SENSOR, 0x0b)],
    defaults,
    read_only,
    soft_reset,
    decode,
};

fn defaults(page: usize, r: &mut [u8; 256]) {
    let set: &[(u8, u8)] = if page == DSP {
        &[
            (0x05, 0x01),
            (0x44, 0x0c),
            (0x51, 0x40),
            (0x52, 0xf0),
            (0x55, 0x08),
            (0x5a, 0x58),
            (0x5b, 0x48),
            (0xc0, 0x80),
            (0xc1, 0x60),
            (0xc3, 0xff),
            (0xd3, 0x82),
            (0xe0, 0x04),
            (0xf0, 0x04),
        ]
    } else {
        &[
            (0x03, 0x0f),
            (0x04, 0x20),
            (0x08, 0x40),
            (0x0c, 0x38),
            (0x0d, 0x07),
            (0x10, 0x33),
            (0x13, 0xc7),
            (0x14, 0x50),
            (0x17, 0x11),
            (0x18, 0x75),
            (0x19, 0x01),
            (0x1a, 0x97),
            (0x1c, 0x7f),
            (0x1d, 0xa2),
            (0x24, 0x78),
        ]
    };
    for &(reg, v) in set {
        r[usize::from(reg)] = v;
    }
}

fn read_only(page: usize, reg: u8) -> bool {
    page == SENSOR && matches!(reg, 0x0a | 0x0b | 0x1c | 0x1d)
}

/// `COM7[7]`, `SRST`: "all registers are set to factory default values".
fn soft_reset(page: usize, reg: u8, value: u8) -> bool {
    page == SENSOR && reg == 0x12 && value & 0x80 != 0
}

/// The sensor window `COM7[6:4]` selects.
fn window(regs: &Regs) -> (u32, u32) {
    match (regs.r(SENSOR, 0x12) >> 4) & 7 {
        0b001 => (400, 296),
        0b100 => (800, 600),
        _ => (1600, 1200),
    }
}

fn decode(regs: &Regs) -> Decoded {
    let (ww, wh) = window(regs);
    let (format, width, height) = if regs.bit(DSP, 0x05, 0) {
        (PixelFormat::Raw10(Bayer::Bggr), ww, wh)
    } else {
        let mode = regs.r(DSP, 0xda);
        let swap = mode & 1 != 0;
        let format = if mode & 0x10 != 0 {
            PixelFormat::Jpeg
        } else if mode & 0x40 != 0 {
            PixelFormat::Y8
        } else {
            match (mode >> 2) & 3 {
                0b01 => PixelFormat::Raw10(Bayer::Bggr),
                0b10 => PixelFormat::Rgb565 { swap },
                _ => PixelFormat::Yuv422(if swap { YuvOrder::Uyvy } else { YuvOrder::Yuyv }),
            }
        };
        let zmhh = regs.r(DSP, 0x5c);
        let w = ((u32::from(zmhh & 0x03) << 8) | u32::from(regs.r(DSP, 0x5a))) * 4;
        let h = ((u32::from((zmhh >> 2) & 1) << 8) | u32::from(regs.r(DSP, 0x5b))) * 4;
        (
            format,
            if w == 0 { ww } else { w },
            if h == 0 { wh } else { h },
        )
    };
    let reg04 = regs.r(SENSOR, 0x04);
    let com10 = regs.r(SENSOR, 0x15);
    Decoded {
        render: Render::new(format, width, height)
            .oriented(reg04 & 0x80 != 0, reg04 & 0x40 != 0)
            .with_test_pattern(regs.bit(SENSOR, 0x12, 1)),
        // `COM10[3]` negative HREF, `[1]` negative VSYNC, `[4]` data updated on
        // the rising edge — and so latched on the falling one.
        timing: DvpTiming::new(128, 32)
            .with_polarity(com10 & 0x08 == 0, com10 & 0x02 == 0)
            .with_pclk_rising(com10 & 0x10 == 0),
        streaming: !regs.bit(SENSOR, 0x09, 4),
    }
}
