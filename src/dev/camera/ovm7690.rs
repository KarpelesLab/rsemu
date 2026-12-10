//! OmniVision OVM7690: the 640×480 OV7690 CameraCube, Foundation Passport's
//! QR camera.
//!
//! # Sources, and how far they go
//!
//! OmniVision's *OV7690 product brief* (VGA 640×480 at 30 fps, QVGA by
//! subsampling, 8-bit YUV/RGB/RAW output on a DVP port, SCCB control) and
//! the OmniVision register conventions every part of this line shares: the
//! SCCB address `0x42`/`0x43` (seven-bit 0x21), the product ID at `PIDH`
//! 0x0A = 0x76 and `PIDL` 0x0B = 0x91, the manufacturer ID at 0x1C/0x1D =
//! 0x7F/0xA2, `REG12` (0x12) bit 7 as the soft reset, and `REG0C` (0x0C) bit 6
//! mirror and bit 7 flip.
//!
//! **The full register datasheet was not available**, so beyond those this
//! map is a reading, flagged as such: `REG12[2]` selects RGB (RGB565 here)
//! and `REG12[0]` RAW, as on the OV76xx line; the output size is `0xCC[1:0]
//! :0xCD` wide and `0xCE[0]:0xCF` high (640×480 by default).
//!
//! # The scaler's window (a reading)
//!
//! The scaler's *input* size is `0xC8[1:0]:0xC9` wide and `0xCA[0]:0xCB`
//! high (640×480 by default: no scaling), laid out like the output size it
//! sits beside. The scene fills the 640×480 array (the product brief's
//! active array); the scaler takes its input window of the array and scales
//! it to the output size, area-averaged ([`super::render`]). Passport
//! programs 576×480 in and 396×330 out: a 0.6875 scale both ways, the 1.2:1
//! frame keeping square pixels.
//!
//! **Where the window sits is this model's choice: centred on the array.**
//! The registers `0x17`–`0x1A` (`HSTART`, `HSIZE`, `VSTART`, `VSIZE` on the
//! OmniVision parts that name them) are the sensor's readout window in
//! array timing units, dark and border pixels included — Passport's values
//! (`0x69`, `0xA4`, `0x0C`, `0xF6`) read as a 656×492 readout, the whole
//! array and its margin — and no document available here says how the
//! scaler's input is placed inside that readout. They are stored and read
//! back, and the input window is centred. Passport's init table is
//! otherwise opaque storage. Blanking is this model's choice (128
//! `PCLK`s, 16 lines); the polarities are the OmniVision default.

use super::dvp::DvpTiming;
use super::sensor::{Decoded, Regs, Spec};
use super::{Bayer, Crop, Model, PixelFormat, Render, YuvOrder};

/// The active pixel array (*OV7690 product brief*: 640×480 VGA).
const ARRAY: (u32, u32) = (640, 480);

pub(super) static SPEC: Spec = Spec {
    model: Model::Ovm7690,
    address: 0x21,
    pages: 1,
    page_select: None,
    shared_from: None,
    chip_id: 0x7691,
    id_regs: &[(0, 0x0a), (0, 0x0b)],
    defaults,
    read_only,
    soft_reset,
    decode,
};

fn defaults(_page: usize, r: &mut [u8; 256]) {
    for &(reg, v) in &[
        (0x1c, 0x7f),
        (0x1d, 0xa2),
        (0xc8, 0x02),
        (0xc9, 0x80),
        (0xca, 0x01),
        (0xcb, 0xe0),
        (0xcc, 0x02),
        (0xcd, 0x80),
        (0xce, 0x01),
        (0xcf, 0xe0),
    ] {
        r[reg] = v;
    }
}

fn read_only(_page: usize, reg: u8) -> bool {
    matches!(reg, 0x0a | 0x0b | 0x1c | 0x1d)
}

fn soft_reset(_page: usize, reg: u8, value: u8) -> bool {
    reg == 0x12 && value & 0x80 != 0
}

fn decode(regs: &Regs) -> Decoded {
    let reg12 = regs.r(0, 0x12);
    let format = if reg12 & 0x01 != 0 {
        PixelFormat::Raw8(Bayer::Bggr)
    } else if reg12 & 0x04 != 0 {
        PixelFormat::Rgb565 { swap: false }
    } else {
        PixelFormat::Yuv422(YuvOrder::Yuyv)
    };
    let width = regs.r16(0, 0xcc, 0x03, 0xcd);
    let height = regs.r16(0, 0xce, 0x01, 0xcf);
    let crop = Crop::centred(
        ARRAY.0,
        ARRAY.1,
        regs.r16(0, 0xc8, 0x03, 0xc9).max(1),
        regs.r16(0, 0xca, 0x01, 0xcb).max(1),
    );
    let reg0c = regs.r(0, 0x0c);
    Decoded {
        render: Render::new(format, width.max(1), height.max(1))
            .oriented(reg0c & 0x40 != 0, reg0c & 0x80 != 0)
            .with_crop(crop),
        timing: DvpTiming::new(128, 16),
        streaming: true,
    }
}
