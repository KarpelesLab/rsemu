//! The VGA's display memory as the processor sees it: four 64 KiB planes
//! behind a 128 KiB window, the graphics controller's write pipeline, its two
//! read modes and the four latches between them.
//!
//! # Sources
//!
//! * **IBM *Personal System/2 Display Adapter Technical Reference*** (the VGA
//!   technical reference), the sequencer and graphics controller register
//!   descriptions — every rule below is one of that chapter's register bits.
//! * **FreeVGA** ("Hardware Level VGA and SVGA Video Programming
//!   Information", J. D. Neal), the pages *Accessing the VGA Display Memory*,
//!   *Graphics Registers*, *Sequencer Registers* and *CRT Controller
//!   Registers*, which quote IBM's register text and add what was measured on
//!   real cards. It documents hardware; it is not an emulator.
//!
//! No emulator source was consulted (`CLAUDE.md`, provenance).
//!
//! # Where the planes are
//!
//! In [`Shared::vram`](super::Shared), interleaved: byte `o` of plane `p` is at
//! `o × 4 + p`. That makes the latch load — "a read from display memory also
//! loads a 32 bit latch register, one byte from each plane" (FreeVGA, *Reading
//! from Display Memory*) — one four-byte read, and it is also how a linear
//! framebuffer sees the same memory: byte `n` of the aperture is plane `n & 3`
//! at offset `n >> 2`.
//!
//! # The three addressing modes, and the one reading that had to be chosen
//!
//! *Chain 4* (sequencer memory mode bit 3): the two low address bits select
//! the plane (FreeVGA, *Sequencer Memory Mode Register*). FreeVGA's memory page
//! says the address "is mapped to memory MOD 4 (shifted right 2 places)", and
//! its CRT controller page says a double-word display fetch *shifts the
//! counter left* by two. Both cannot be literal — a byte written at `4` would
//! land at plane offset 1 while the display fetched offset 4 — and the display
//! side is the one IBM's own register text states (CRTC register 14h bit 6,
//! quoted there). So the plane offset is the address with its two low bits
//! cleared, which is the reading under which mode 13h shows what it is sent,
//! and which is also why the well-known fact holds that mode 13h reaches only
//! a quarter of the memory.
//!
//! *Odd/even* (memory mode bit 2 clear for writes, graphics mode bit 4 set for
//! reads): "even system addresses access maps 0 and 2, while odd system
//! addresses access maps 1 and 3". With the graphics controller's *Chain O/E*
//! bit (register 6 bit 1) set, address bit 0 is "replaced by a higher-order
//! bit" — IBM does not say which. This model takes bit 16 of the window offset
//! under the 128 KiB map, which FreeVGA describes as the map meant for chained
//! odd/even use, and zero under the 32 KiB and 64 KiB ones, so the text page
//! at B8000 fills the even bytes of planes 0 and 1: exactly the addresses the
//! display fetches in word mode (CRTC register 17h bit 6 clear, bit 5 set).
//! The miscellaneous output's *odd/even page* bit is latched and not used,
//! because IBM's mode 3 sets it while its word-mode fetch reads even offsets;
//! taken literally it would hide the BIOS's own text page.
//!
//! *Normal*: the address is the plane offset and the map mask picks planes.

use super::{GC_REGISTERS, SEQ_REGISTERS, State};

/// How big one plane is.
pub(super) const PLANE_LEN: u64 = 64 * 1024;

/// How many planes a VGA has.
pub(super) const PLANES: usize = 4;

/// The four planes, as bytes of video memory: everything a legacy mode can
/// address.
pub(super) const PLANAR_LEN: u64 = PLANE_LEN * PLANES as u64;

/// How many registers the VGA's CRT controller has: 00h-18h.
pub(super) const CRTC_REGISTERS: usize = 25;

// -- the mode the adapter comes up in ----------------------------------------
//
// IBM's register values for mode 03h on a VGA — 80x25 text in a 9x16 cell,
// 720x400 at 70 Hz — which is where firmware leaves the card and therefore
// where a device with no firmware yet should be, for the reason the 6845
// model's `CRTC_DEFAULTS` gives.

/// CRT controller registers 00h-18h for mode 03h.
///
/// One deliberate difference from the table a video BIOS loads: the cursor
/// occupies scan lines 14-15 of the cell (registers 0Ah/0Bh) rather than 13-14,
/// so that the text console this adapter draws is the one the 6845 model has
/// always drawn, pixel for pixel.
pub(super) const MODE3_CRTC: [u8; CRTC_REGISTERS] = [
    0x5f, 0x4f, 0x50, 0x82, 0x55, 0x81, 0xbf, 0x1f, // 00-07: 100 x 449 total
    0x00, 0x4f, 0x0e, 0x0f, 0x00, 0x00, 0x00, 0x00, // 08-0F: 16-line cell
    0x9c, 0x8e, 0x8f, 0x28, 0x1f, 0x96, 0xb9, 0xa3, // 10-17: 400 displayed
    0xff, //                                           18: no split
];

/// Sequencer registers 00h-04h for mode 03h: nine-dot cells, planes 0 and 1
/// writable, odd/even addressing.
pub(super) const MODE3_SEQ: [u8; SEQ_REGISTERS] = [0x03, 0x00, 0x03, 0x00, 0x02];

/// Graphics controller registers 00h-08h for mode 03h: odd/even reads, chained
/// odd/even, the B8000 map, every bit written.
pub(super) const MODE3_GC: [u8; GC_REGISTERS] =
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x0e, 0x00, 0xff];

/// Attribute controller registers 00h-14h for mode 03h.
///
/// The palette is the EGA-compatible one — colour 6 is `0x14` and colours 8-15
/// are `0x38`-`0x3f` — so the sixteen text colours reach the DAC entries that
/// the 64-colour EGA set puts brown and the bright colours in (see
/// [`ega_dac`]). Mode control `0x0c` is line graphics and blink; pixel panning
/// `0x08` is "no shift" on a nine-dot cell.
pub(super) const MODE3_ATTR: [u8; 21] = [
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x14, 0x07, 0x38, 0x39, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f,
    0x0c, 0x00, 0x0f, 0x08, 0x00,
];

/// The miscellaneous output for mode 03h: colour addressing, RAM enabled, the
/// 28.322 MHz clock, the odd/even page bit, and the sync polarities that make a
/// 400-line monitor.
pub(super) const MODE3_MISC: u8 = 0x67;

/// DAC entry `i` of the EGA's 64-colour set, in six bits a gun.
///
/// The index is `rgbRGB`: bits 2, 1, 0 are the primary red, green and blue and
/// bits 5, 4, 3 the secondary ones, and each gun is `2 × primary + secondary`
/// thirds of full scale — which is what makes `0x14` brown and `0x38` dark grey
/// (IBM EGA technical reference, attribute controller palette registers; the
/// VGA keeps the encoding for compatibility).
#[must_use]
pub(super) const fn ega_dac(i: u8) -> [u8; 3] {
    const fn gun(i: u8, primary: u32, secondary: u32) -> u8 {
        ((i >> primary) & 1) * 0x2a + ((i >> secondary) & 1) * 0x15
    }
    [gun(i, 2, 5), gun(i, 1, 4), gun(i, 0, 3)]
}

// -- the extension registers --------------------------------------------------

/// The first sequencer index of rsemu's extension registers.
///
/// `docs/devices/pc-video.md` is the specification. They sit in the
/// sequencer's index space, where every SVGA vendor put its own, rather than at
/// a port of their own, so a board needs no new decode; and at `E0h`-`EFh`,
/// above every index the common chip-detection probes touch.
pub(super) const EXT_BASE: u8 = 0xe0;

/// How many there are.
pub(super) const EXT_REGISTERS: usize = 16;

/// `SR E0h` — write [`EXT_KEY`] to unlock the rest; any other value locks
/// them. Reads `1` unlocked, `0` locked.
pub(super) const EXT_LOCK: usize = 0x0;
/// `SR E1h` — read-only identification.
pub(super) const EXT_ID: usize = 0x1;
/// `SR E2h` — read-only interface revision.
pub(super) const EXT_REVISION: usize = 0x2;
/// `SR E3h` — control: bit 0 enables the linear mode.
pub(super) const EXT_CONTROL: usize = 0x3;
/// `SR E4h`/`E5h` — width in pixels, low byte first.
pub(super) const EXT_WIDTH: usize = 0x4;
/// `SR E6h`/`E7h` — height in lines.
pub(super) const EXT_HEIGHT: usize = 0x6;
/// `SR E8h` — bits per pixel: 8, 15, 16, 24 or 32.
pub(super) const EXT_BPP: usize = 0x8;
/// `SR E9h`/`EAh` — bytes from one line to the next.
pub(super) const EXT_PITCH: usize = 0x9;
/// `SR EBh`-`EDh` — the byte offset of the top left pixel, 24 bits.
pub(super) const EXT_START: usize = 0xb;
/// `SR EEh` — which 64 KiB of video memory the A0000 window shows in the linear
/// mode.
pub(super) const EXT_BANK: usize = 0xe;
/// `SR EFh` — read-only: video memory in 256 KiB units.
pub(super) const EXT_MEMORY: usize = 0xf;

/// What unlocks the extension registers: `'r'`.
pub(super) const EXT_KEY: u8 = 0x72;
/// What `SR E1h` reads: `'R'`.
pub(super) const EXT_ID_VALUE: u8 = 0x52;
/// What `SR E2h` reads.
pub(super) const EXT_REVISION_VALUE: u8 = 0x01;

/// `SR E3h` bit 0: the linear mode is on.
pub(super) const EXT_CONTROL_LINEAR: u8 = 0x01;

/// The geometry the extension registers describe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Linear {
    pub width: u32,
    pub height: u32,
    pub bpp: u8,
    pub pitch: u64,
    pub start: u64,
}

impl State {
    /// Whether the linear mode is on.
    #[inline]
    pub(super) fn linear_enabled(&self) -> bool {
        self.ext[EXT_CONTROL] & EXT_CONTROL_LINEAR != 0
    }

    /// The linear mode's geometry, from `SR E4h`-`EDh`.
    pub(super) fn linear(&self) -> Linear {
        let word = |at: usize| u16::from(self.ext[at]) | (u16::from(self.ext[at + 1]) << 8);
        Linear {
            width: u32::from(word(EXT_WIDTH)),
            height: u32::from(word(EXT_HEIGHT)),
            bpp: self.ext[EXT_BPP],
            pitch: u64::from(word(EXT_PITCH)),
            start: u64::from(self.ext[EXT_START])
                | (u64::from(self.ext[EXT_START + 1]) << 8)
                | (u64::from(self.ext[EXT_START + 2]) << 16),
        }
    }

    /// Read extension register `index` (`0`-`15`, i.e. `SR E0h` + index).
    pub(super) fn ext_read(&self, index: usize, vram_len: u64) -> u8 {
        let unlocked = self.ext[EXT_LOCK] != 0;
        match index {
            EXT_LOCK => u8::from(unlocked),
            _ if !unlocked => 0,
            EXT_ID => EXT_ID_VALUE,
            EXT_REVISION => EXT_REVISION_VALUE,
            EXT_MEMORY => (vram_len / PLANAR_LEN).min(255) as u8,
            _ => self.ext.get(index).copied().unwrap_or(0),
        }
    }

    /// Write extension register `index`.
    pub(super) fn ext_write(&mut self, index: usize, value: u8) {
        match index {
            EXT_LOCK => self.ext[EXT_LOCK] = u8::from(value == EXT_KEY),
            _ if self.ext[EXT_LOCK] == 0 => {}
            // Read-only.
            EXT_ID | EXT_REVISION | EXT_MEMORY => {}
            EXT_CONTROL => self.ext[EXT_CONTROL] = value & EXT_CONTROL_LINEAR,
            _ => {
                if let Some(slot) = self.ext.get_mut(index) {
                    *slot = value;
                }
            }
        }
    }
}

// -- the window ---------------------------------------------------------------

/// The graphics controller's memory map select (register 6 bits 3-2) as the
/// part of the 128 KiB window at A0000 it decodes: `(first, length)` in window
/// offsets. FreeVGA, *Miscellaneous Graphics Register*.
#[inline]
#[must_use]
pub(super) fn map_range(gc6: u8) -> (u64, u64) {
    match (gc6 >> 2) & 0x03 {
        0 => (0x00000, 0x20000),
        1 => (0x00000, 0x10000),
        2 => (0x10000, 0x08000),
        _ => (0x18000, 0x08000),
    }
}

/// Where one processor byte lands: which planes, and at what plane offset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Target {
    /// The planes a write may touch, before the map mask.
    planes: u8,
    /// The plane a read-mode-0 read returns.
    read_plane: usize,
    /// The offset within every plane.
    offset: u64,
}

impl State {
    /// Resolve map-relative address `a` under the current addressing mode.
    fn target(&self, a: u64, map_is_128k: bool) -> Target {
        let seq4 = self.vga.seq[4];
        let gc5 = self.vga.gc[5];
        let gc6 = self.vga.gc[6];
        if seq4 & 0x08 != 0 {
            // Chain 4: the two low bits pick the plane, for reads and writes.
            let plane = (a & 3) as usize;
            return Target {
                planes: 1 << plane,
                read_plane: plane,
                offset: (a & !3) & (PLANE_LEN - 1),
            };
        }
        let odd = a & 1 != 0;
        let offset = if gc6 & 0x02 != 0 {
            let high = if map_is_128k { (a >> 16) & 1 } else { 0 };
            (a & !1) | high
        } else {
            a
        } & (PLANE_LEN - 1);
        let write_odd_even = seq4 & 0x04 == 0;
        let read_odd_even = gc5 & 0x10 != 0;
        let select = usize::from(self.vga.gc[4] & 0x03);
        Target {
            planes: if write_odd_even {
                if odd { 0b1010 } else { 0b0101 }
            } else {
                0b1111
            },
            read_plane: if read_odd_even {
                (select & 2) | usize::from(odd)
            } else {
                select
            },
            offset,
        }
    }

    /// One processor write of `value` at map-relative address `a`, through the
    /// graphics controller's pipeline. Returns the planes to store and the
    /// bytes to store in them.
    ///
    /// The pipeline is FreeVGA's *Writing to Display Memory*, stage by stage:
    /// rotate, set/reset, logical operation, bit mask, map mask. Which stages a
    /// write mode uses is the graphics mode register's description (register 5
    /// bits 1-0), and in particular **write mode 3 has no logical operation**:
    /// the data rotate register's function field "is used in Write Mode 0 and
    /// Write Mode 2" only.
    pub(super) fn pipeline_write(
        &self,
        a: u64,
        value: u8,
        map_is_128k: bool,
    ) -> (u64, u8, [u8; 4]) {
        let t = self.target(a, map_is_128k);
        let gc = &self.vga.gc;
        let set_reset = gc[0] & 0x0f;
        let enable_sr = gc[1] & 0x0f;
        let rotate = u32::from(gc[3] & 0x07);
        let function = (gc[3] >> 3) & 0x03;
        let bit_mask = gc[8];
        let latch = self.latch;
        let expand = |bit: u8, p: usize| if bit & (1 << p) != 0 { 0xffu8 } else { 0x00 };
        let alu = |data: u8, latch: u8| match function {
            0 => data,
            1 => data & latch,
            2 => data | latch,
            _ => data ^ latch,
        };
        let mut out = [0u8; 4];
        for (p, slot) in out.iter_mut().enumerate() {
            *slot = match gc[5] & 0x03 {
                0 => {
                    let rotated = value.rotate_right(rotate);
                    let data = if enable_sr & (1 << p) != 0 {
                        expand(set_reset, p)
                    } else {
                        rotated
                    };
                    (alu(data, latch[p]) & bit_mask) | (latch[p] & !bit_mask)
                }
                1 => latch[p],
                2 => {
                    let data = expand(value, p);
                    (alu(data, latch[p]) & bit_mask) | (latch[p] & !bit_mask)
                }
                _ => {
                    let mask = value.rotate_right(rotate) & bit_mask;
                    (expand(set_reset, p) & mask) | (latch[p] & !mask)
                }
            };
        }
        // The map mask is the last stage (FreeVGA: "the fifth stage").
        let planes = t.planes & self.vga.seq[2] & 0x0f;
        (t.offset, planes, out)
    }

    /// One processor read at map-relative address `a`, given the four bytes at
    /// the resolved offset. Returns the offset (so the caller can load the
    /// latches from it) and the byte the read returns.
    ///
    /// Read mode 0 returns one plane; read mode 1 returns the colour compare —
    /// a bit is set where every plane the colour don't care register includes
    /// matches the colour compare register (graphics controller registers 2,
    /// 5 bit 3 and 7).
    pub(super) fn pipeline_read(&self, a: u64, map_is_128k: bool) -> (u64, usize) {
        let t = self.target(a, map_is_128k);
        (t.offset, t.read_plane)
    }

    /// Read mode 1's answer for the four bytes `planes`.
    #[inline]
    pub(super) fn colour_compare(&self, planes: [u8; 4]) -> u8 {
        let compare = self.vga.gc[2];
        let care = self.vga.gc[7];
        let mut result = 0xffu8;
        for (p, byte) in planes.iter().enumerate() {
            if care & (1 << p) != 0 {
                let want = if compare & (1 << p) != 0 { 0xff } else { 0x00 };
                result &= !(byte ^ want);
            }
        }
        result
    }
}

#[cfg(test)]
mod tests;
