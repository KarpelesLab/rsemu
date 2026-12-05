//! GalaxyCore GC0328: 640×480, the camera on Krux's Maix Amigo and Dock.
//!
//! # Sources, and how far they go
//!
//! GalaxyCore's GC0328 datasheet was not reachable, so this map stands on two
//! permissively licensed readings of the part, used for register facts only:
//!
//! * OpenMV's `cambus.c` as carried in Sipeed's MaixPy
//!   (`components/micropython/port/src/omv/cambus.c`, MIT, © 2013–2014
//!   Ibrahim Abdelkader): the probe selects page 0 through `0xFE` and reads
//!   the chip ID `0x9D` from `0xF0`.
//! * Canaan's `gc0328.c`/`gc0328.h` in the same tree (Apache-2.0, © 2018
//!   Canaan Inc.): the SCCB address 0x21, the soft reset `0xFE = 0x80`, pages
//!   0 and 1 through `0xFE`, the window height `0x0D`/`0x0E` and width
//!   `0x0F`/`0x10` (488 and 648, as on the GC0308), mirror and flip in
//!   `0x17` bits 0 and 1, the crop window enable `0x50` bit 0 with its start
//!   `0x51`–`0x54`, height `0x55`/`0x56` and width `0x57`/`0x58`, and the
//!   subsample ratio in `0x59` (`0x11` full, `0x22` half, `0x44` quarter).
//!
//! What is the GalaxyCore family's rather than this part's documented own:
//! the output data mode in `0x44[4:0]` is numbered as the GC0308's `0x24`
//! and the GC2145's `0x84` (both datasheets agree), and `0x46` is read as
//! those parts' `sync_mode`; the blanking registers `0x05`–`0x08` are read
//! as the GC2145's `Hb`/`Vb`. Register defaults not named above are zero
//! except the format (`0x02`, `Y Cb Y Cr`, the GC0308's) and the window.

use super::sensor::{Decoded, Regs, Spec};
use super::{Model, Render, gc0308};

pub(super) static SPEC: Spec = Spec {
    model: Model::Gc0328,
    address: 0x21,
    pages: 2,
    page_select: Some((0xfe, 0x01)),
    shared_from: Some(0xf0),
    chip_id: 0x9d,
    id_regs: &[(0, 0xf0)],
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
        (0x06, 0x6a),
        (0x08, 0x0c),
        (0x0d, 0x01),
        (0x0e, 0xe8),
        (0x0f, 0x02),
        (0x10, 0x88),
        (0x44, 0x02),
        (0x46, 0x03),
        (0x59, 0x11),
    ] {
        r[reg] = v;
    }
}

fn read_only(page: usize, reg: u8) -> bool {
    page == 0 && reg == 0xf0
}

fn decode(regs: &Regs) -> Decoded {
    let (width, height) = if regs.bit(0, 0x50, 0) {
        (regs.r16(0, 0x57, 0x03, 0x58), regs.r16(0, 0x55, 0x01, 0x56))
    } else {
        let sub = regs.r(0, 0x59);
        let rows = u32::from(sub >> 4).max(1);
        let cols = u32::from(sub & 0x0f).max(1);
        (
            regs.r16(0, 0x0f, 0x03, 0x10).saturating_sub(8) / cols,
            regs.r16(0, 0x0d, 0x01, 0x0e).saturating_sub(8) / rows,
        )
    };
    let flip = regs.r(0, 0x17);
    let hb = regs.r16(0, 0x05, 0x0f, 0x06);
    let vb = regs.r16(0, 0x07, 0x1f, 0x08);
    Decoded {
        render: Render::new(gc0308::format(regs.r(0, 0x44)), width.max(1), height.max(1))
            .oriented(flip & 0x01 != 0, flip & 0x02 != 0),
        timing: gc0308::timing(regs.r(0, 0x46), hb, vb),
        streaming: true,
    }
}
