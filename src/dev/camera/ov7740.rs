//! OmniVision OV7740: 656×488 array, VGA out, 8/10-bit RAW or 8-bit YUV.
//!
//! # Sources, and how far they go
//!
//! The OmniVision *OV7740 product brief* for the part's formats (RAW RGB and
//! YUV422, VGA/QVGA and windows below), and the register facts a published
//! driver relies on: Sipeed's MaixPy (`components/micropython/port/src/omv/
//! ov7740.c` and `include/ov7740.h`, MIT/Apache-2.0 per the repository's
//! `LICENSE.md`, © 2013–2014 Ibrahim Abdelkader / OpenMV and © 2019 Sipeed),
//! read for register facts only: `REG12` (0x12) bit 7 is the soft reset,
//! `REG0C` (0x0C) bit 6 mirrors and bit 7 flips, `HOutSize` 0x31 is the
//! output width over four and `VOutSize` 0x32 the height over two (VGA is
//! `0xA0`/`0xF0`), and 0x84 bit 1 turns on the colour bar. The ID — `PIDH`
//! 0x0A = 0x77, `PIDL` 0x0B = 0x40 — and the OmniVision manufacturer ID at
//! 0x1C/0x1D (0x7F, 0xA2) are the register defaults Microchip's ASF header
//! `ov7740.h` lists for the part.
//!
//! **Not verified against the full datasheet**, which was not available: the
//! two size LSBs in `REG34` (0x34, bits 1:0 the width's and bit 2 the
//! height's), and `REG12[0]` as the RAW-output select. Both are read the way
//! the OmniVision parts of the same generation lay them out, and nothing else
//! here depends on them. The blanking is this model's choice (128 `PCLK`s, 16
//! lines); the polarities are the OmniVision default.

use super::dvp::DvpTiming;
use super::sensor::{Decoded, Regs, Spec};
use super::{Bayer, Model, PixelFormat, Render, YuvOrder};

pub(super) static SPEC: Spec = Spec {
    model: Model::Ov7740,
    address: 0x21,
    pages: 1,
    page_select: None,
    shared_from: None,
    chip_id: 0x7740,
    id_regs: &[(0, 0x0a), (0, 0x0b)],
    defaults,
    read_only,
    soft_reset,
    decode,
};

fn defaults(_page: usize, r: &mut [u8; 256]) {
    for &(reg, v) in &[(0x1c, 0x7f), (0x1d, 0xa2), (0x31, 0xa0), (0x32, 0xf0)] {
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
    let lsb = regs.r(0, 0x34);
    let width = (u32::from(regs.r(0, 0x31)) << 2) | u32::from(lsb & 3);
    let height = (u32::from(regs.r(0, 0x32)) << 1) | u32::from((lsb >> 2) & 1);
    let format = if regs.bit(0, 0x12, 0) {
        PixelFormat::Raw8(Bayer::Bggr)
    } else {
        PixelFormat::Yuv422(YuvOrder::Yuyv)
    };
    let reg0c = regs.r(0, 0x0c);
    Decoded {
        render: Render::new(format, width.max(1), height.max(1))
            .oriented(reg0c & 0x40 != 0, reg0c & 0x80 != 0)
            .with_test_pattern(regs.bit(0, 0x84, 1)),
        timing: DvpTiming::new(128, 16),
        streaming: true,
    }
}
