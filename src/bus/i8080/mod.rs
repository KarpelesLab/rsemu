//! The Intel 8080-series **MCU parallel interface**: a peripheral that sits on
//! a microcontroller's external memory bus and is told command from data by
//! one address line.
//!
//! This is how a TFT controller with its own frame memory — an ST7789, an
//! ILI9341, an SSD1963 — hangs off an STM32's FMC/FSMC, an NXP SEMC, a PIC32
//! PMP or a plain 8080-style CPU bus. The controller has eight or sixteen data
//! lines `D[n:0]`, a write strobe `WRX`, a read strobe `RDX`, a chip select
//! `CSX` and a data/command select `D/CX`. The board wires `CSX` to a chip
//! select, `WRX`/`RDX` to the bus's write and read enables, and **`D/CX` to one
//! address line**, so "write a command" and "write a parameter" are two stores
//! to two addresses.
//!
//! # Sources
//!
//! Sitronix **ST7789V** datasheet v1.0, the MCU parallel interface section
//! (8080-I series: "`D/CX` = 0 … command", "`D/CX` = 1 … display data or
//! parameter", data latched on the rising edge of `WRX`, driven while `RDX` is
//! low) and the IM-pin interface table. ST **RM0090**'s FMC chapter for how an
//! 8080 device appears on a NOR/SRAM bank: one address line as `D/CX`, the bus
//! width chosen by `MWID`, an access wider than that split into consecutive
//! cycles. No emulator source of any licence was consulted (`ROADMAP.md` §1).
//!
//! # Two front ends, one slave
//!
//! A part with no external memory controller drives the same panel from GPIO:
//! its firmware toggles `CSX`, `D/CX`, `WRX` and `RDX` and moves `D[n:0]`
//! itself. [`Pins`] is that front end — a set of wire inputs (and data-line
//! outputs, for reads) around the same [`I8080Slave`] a [`Port`] takes — so a
//! panel model never knows which one a board chose. The [`pins`] module has
//! the edges, the wiring and why the nets want pulls.
//!
//! # The attachment
//!
//! A peripheral implements [`I8080Slave`] — one call per strobe, with the
//! level of `D/CX` and the data lines — and exposes a [`Port`] as a region. A
//! [`Port`] is a [`MemOps`]: it is mapped into whatever address space stands
//! for the external bus, exactly like a RAM, and turns each access that
//! reaches it into strobes. The only board fact it needs is **which bit of the
//! byte offset within the mapping is `D/CX`**.
//!
//! ```text
//! # An ST7789V on the FMC's NE1, D/CX on FMC_A16, sixteen data lines.
//! space fmcbus { width = 28, unassigned = read-as-zeros }
//! object fmc "st.fmc" { variant = "f42x", bus = "fmcbus" }
//! object lcd "sitronix.st77xx" { interface = "i8080-16", dcx-bit = 17 }
//! map fmcbus 0 size 64M = mirror(lcd.i8080)
//! ```
//!
//! **Nothing about this is FMC-specific.** Whatever forwards a cycle into that
//! space — `st.fmc`, a future FSMC, an SEMC, a CPU whose own bus *is* the
//! external one — delivers an offset and a width, and that is all a port reads.
//! Which address line is `D/CX` is fixed by the board's wiring; which *bit of
//! the byte offset* that line is depends on how the controller drives its
//! address pins. On an STM32 NOR/SRAM bank of sixteen-bit width, `FMC_A[n]` is
//! byte-address bit `n + 1` — for a sixteen-bit memory the controller drives
//! `HADDR[25:1]` onto `FMC_A[24:0]` (RM0090's NOR/PSRAM address-mapping table,
//! and `crate::dev::stm32::fmc` quotes RM0351's identical note) — so `A16` is
//! `dcx-bit = 17` and the panel's data register is at `+0x2_0000`; on an
//! eight-bit bank it is bit 16. That is why the property names a bit of the *offset* and not a pin.
//!
//! # Widths
//!
//! A port is [`BusWidth::D8`] or [`BusWidth::D16`] — what the IM pins strap.
//! An access of the bus width or narrower is **one strobe**, with the value on
//! the low data lines; an access wider than the bus is split into bus-width
//! strobes, lowest address first — which is what the FMC does to a 32-bit
//! store into a sixteen-bit bank before the port ever sees it, and what the
//! port does itself for anything that maps it without such a controller in
//! front. Each strobe's `D/CX` is read from *that strobe's* offset.
//!
//! A byte strobe to a sixteen-bit port drives `D[7:0]` and leaves `D[15:8]`
//! at zero. A parallel panel has no byte lanes; what it latches from lines
//! nobody drove is not stated by any datasheet, and zero is this model's
//! choice. Commands and non-pixel parameters only ever use `D[7:0]`, so a
//! driver that writes them a byte at a time sees no difference.
//!
//! # Debug accesses
//!
//! A [`MemAttrs::debug`] read calls [`I8080Slave::peek`], which must not
//! consume anything — a debugger reading the panel's data register does not
//! advance `RAMRD`. A debug **write** is refused with
//! [`BusError::BadAccess`]: a strobe is a strobe, and there is no way to make
//! one harmless.
//!
//! # What is not modelled
//!
//! The strobe timing (`tWC`, `tRDL`…), on either front end. On a [`Port`],
//! `CSX` as a level too: a chip select is the mapping, and a strobe's cost is
//! whatever the forwarding controller charges. [`Pins`] has `CSX` as a wire.
//! The 9- and 18-bit buses: they exist on the same parts (IM pins) and slot in
//! as two more [`BusWidth`] values once a target needs them.

use alloc::sync::Arc;
use core::fmt;

use crate::core::error::BusError;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult};
use crate::core::value::{Endian, Width};

pub mod pins;

pub use pins::{Pins, pin};

#[cfg(test)]
mod tests;

/// How many data lines the interface has — what the panel's IM pins strap.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BusWidth {
    /// `D[7:0]`: 8080-I eight-bit.
    D8,
    /// `D[15:0]`: 8080-I sixteen-bit.
    D16,
}

impl BusWidth {
    /// How many bytes one strobe carries.
    #[must_use]
    pub const fn bytes(self) -> usize {
        match self {
            BusWidth::D8 => 1,
            BusWidth::D16 => 2,
        }
    }

    /// The data lines, as a mask over a strobe's value.
    #[must_use]
    pub const fn mask(self) -> u16 {
        match self {
            BusWidth::D8 => 0x00ff,
            BusWidth::D16 => 0xffff,
        }
    }
}

/// A peripheral on an 8080-series parallel bus: one call per strobe.
///
/// `dcx` is the level of `D/CX` for that strobe — `false` a command, `true` a
/// parameter or display data. `data` is the data lines, masked to the bus
/// width.
pub trait I8080Slave: fmt::Debug + Send + Sync {
    /// One `WRX` strobe: the slave latches `data`.
    fn write(&self, dcx: bool, data: u16);

    /// One `RDX` strobe: the slave drives the data lines, and whatever the
    /// read consumes is consumed.
    fn read(&self, dcx: bool) -> u16;

    /// What a [`read`](I8080Slave::read) would drive **now**, with no side
    /// effect at all — the debugger's view (`ROADMAP.md` §15, invariant 5).
    fn peek(&self, dcx: bool) -> u16;
}

/// The memory-mapped face of an [`I8080Slave`]: an address window whose
/// `dcx_bit`-th offset bit is `D/CX`.
///
/// Map it (usually through `mirror()`, to fill a whole chip select) into the
/// address space that stands for the external bus. See the module docs.
pub struct Port {
    slave: Arc<dyn I8080Slave>,
    width: BusWidth,
    dcx_bit: u32,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Port")
            .field("width", &self.width)
            .field("dcx_bit", &self.dcx_bit)
            .finish_non_exhaustive()
    }
}

/// The highest `D/CX` offset bit a port accepts: an address line beyond a
/// 4 GiB window is not a parallel bus anyone builds.
pub const MAX_DCX_BIT: u32 = 31;

impl Port {
    /// A port for `slave`, `width` data lines wide, with `D/CX` on byte-offset
    /// bit `dcx_bit` (clamped to [`MAX_DCX_BIT`]).
    #[must_use]
    pub fn new(slave: Arc<dyn I8080Slave>, width: BusWidth, dcx_bit: u32) -> Port {
        Port {
            slave,
            width,
            dcx_bit: dcx_bit.min(MAX_DCX_BIT),
        }
    }

    /// The window's natural length: one span with `D/CX` low and one with it
    /// high, `2 << dcx_bit` bytes. A board maps it with `mirror()` to repeat
    /// it across a chip select, which is what the undecoded address lines do.
    #[must_use]
    pub const fn len(&self) -> u64 {
        2u64 << self.dcx_bit
    }

    /// Never empty: a port is at least the two bytes either side of `D/CX`.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }

    /// The level of `D/CX` for a strobe at `offset`.
    #[inline]
    #[must_use]
    pub const fn dcx(&self, offset: u64) -> bool {
        (offset >> self.dcx_bit) & 1 != 0
    }

    /// How many data lines the port has.
    #[must_use]
    pub const fn width(&self) -> BusWidth {
        self.width
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let step = self.width.bytes();
        for (i, chunk) in dst.chunks_mut(step).enumerate() {
            let at = offset.wrapping_add((i * step) as u64);
            let dcx = self.dcx(at);
            let data = if attrs.debug {
                self.slave.peek(dcx)
            } else {
                self.slave.read(dcx)
            } & self.width.mask();
            let bytes = data.to_le_bytes();
            chunk.copy_from_slice(&bytes[..chunk.len()]);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A `WRX` strobe advances a write pointer or replaces a command;
            // there is no harmless one to make.
            return Err(BusError::BadAccess);
        }
        let step = self.width.bytes();
        for (i, chunk) in src.chunks(step).enumerate() {
            let at = offset.wrapping_add((i * step) as u64);
            let mut bytes = [0u8; 2];
            bytes[..chunk.len()].copy_from_slice(chunk);
            self.slave
                .write(self.dcx(at), u16::from_le_bytes(bytes) & self.width.mask());
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // The AHB sizes, naturally aligned; anything wider than the bus is
        // split above.
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}
