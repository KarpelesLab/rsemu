//! GalaxyCore GC2145: 1616×1232 array, 1600×1200 out.
//!
//! # Source
//!
//! GalaxyCore, *GC2145 CSP DataSheet*, release V1.0 (2013-12-01): the device
//! address (write `0x78`, read `0x79`, §6), the timing of §7.1.1 (`VSYNC`
//! "active" is the frame, `Bt` the blank time "VSYNC no active time"), and the
//! register list of §8 — the system registers `0xF0`–`0xFE` shared by every
//! page (`chip_ID` 0xF0/0xF1, `pad_vb_hiz_mode` 0xF2 whose low nibble makes
//! the sync and data pads outputs, `I2C_device_ID` 0xFB, `Reset related`
//! 0xFE with `soft_reset` in bit 7 and the page in bits 2:0), and in page 0
//! `Hb` 0x05/0x06, `Vb` 0x07/0x08, the window 0x09–0x10, `Analog mode1` 0x17
//! (bit 1 up-down, bit 0 mirror), `Output format` 0x84, `Sync mode` 0x86,
//! `debug_mode2` 0x8C (bit 0, the test image) and the crop window
//! 0x90–0x98.
//!
//! The datasheet lists `chip_ID` as `0x21`, `0x55`. Production parts read
//! `0x2145` — what a driver probes for (OpenMV's `cambus.c` and `sensor.h`,
//! MIT, compare against `0x2145`) — so that is the default here, and
//! `chip-id = 0x2155` gives the datasheet's.
//!
//! The output is 1600×1200 (§7.1.1's UXGA, the window less its eight-pixel
//! margins) unless the crop window (`0x90[0]`) is on, when it is
//! `out_win_width × out_win_height`.

use super::sensor::{Decoded, Regs, Spec};
use super::{Model, Render, gc0308};

pub(super) static SPEC: Spec = Spec {
    model: Model::Gc2145,
    address: 0x3c,
    pages: 4,
    page_select: Some((0xfe, 0x07)),
    shared_from: Some(0xf0),
    chip_id: 0x2145,
    id_regs: &[(0, 0xf0), (0, 0xf1)],
    defaults,
    read_only,
    soft_reset: gc0308::soft_reset,
    decode,
};

fn defaults(page: usize, r: &mut [u8; 256]) {
    if page != 0 {
        return;
    }
    for &(reg, v) in &[
        (0x06, 0xaa),
        (0x08, 0x0c),
        (0x0c, 0x04),
        (0x0d, 0x04),
        (0x0e, 0xd0),
        (0x0f, 0x03),
        (0x10, 0x28),
        (0x18, 0x0a),
        (0x24, 0x55),
        (0x81, 0x28),
        (0x84, 0x02),
        (0x85, 0x60),
        (0x86, 0x0f),
        (0x88, 0x03),
        (0x89, 0x03),
        (0x8d, 0x01),
        (0x95, 0x04),
        (0x96, 0xb0),
        (0x97, 0x06),
        (0x98, 0x40),
        (0xf2, 0x0f),
        (0xf3, 0x01),
        (0xf7, 0x05),
        (0xf8, 0x81),
        (0xf9, 0xfe),
        (0xfa, 0x11),
        (0xfb, 0x78),
        (0xfc, 0x06),
    ] {
        r[reg] = v;
    }
}

fn read_only(page: usize, reg: u8) -> bool {
    page == 0 && matches!(reg, 0xf0 | 0xf1 | 0xfb)
}

fn decode(regs: &Regs) -> Decoded {
    let (width, height) = if regs.bit(0, 0x90, 0) {
        (regs.r16(0, 0x97, 0x07, 0x98), regs.r16(0, 0x95, 0x07, 0x96))
    } else {
        (1600, 1200)
    };
    let mode = regs.r(0, 0x17);
    let hb = regs.r16(0, 0x05, 0x0f, 0x06);
    let vb = regs.r16(0, 0x07, 0x1f, 0x08);
    Decoded {
        render: Render::new(gc0308::format(regs.r(0, 0x84)), width.max(1), height.max(1))
            .oriented(mode & 0x01 != 0, mode & 0x02 != 0)
            .with_test_pattern(regs.bit(0, 0x8c, 0)),
        timing: gc0308::timing(regs.r(0, 0x86), hb, vb),
        streaming: regs.r(0, 0xf2) & 0x0f == 0x0f,
    }
}
