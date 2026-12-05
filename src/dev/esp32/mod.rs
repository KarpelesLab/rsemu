//! Espressif ESP32 and ESP32-S3 on-chip peripherals: the SoCs of the
//! Blockstream Jade (ESP32-D0WDQ6-V3) and Jade Plus (ESP32-S3-PICO-1-N8R8).
//!
//! The two parts share most of their peripheral designs — the same UART, the
//! same timer groups, the same eFuse controller idea, the same interrupt
//! matrix — at different addresses and with registers moved about, so one
//! class serves both where the behaviour is the same and a `chip` property
//! (`"esp32"` or `"esp32s3"`) picks the register layout. Where the parts
//! really differ (the ESP32's DPORT against the S3's SYSTEM and separate
//! interrupt matrix, the two cache MMUs) each has its own class.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`intmatrix`] | `esp32s3.intmatrix` | the interrupt matrix: peripheral sources routed to each core's 32 interrupt inputs (the ESP32's lives in [`dport`]) |
//! | [`dport`] | `esp32.dport` | the ESP32's DPORT: the APP CPU's reset, clock gate, stall and boot address, the cross-core interrupts, the interrupt matrix, cache control |
//! | [`system`] | `esp32s3.system` | the ESP32-S3's SYSTEM: core 1's control, the cross-core interrupts, clock and reset enables |
//!
//! # Sources
//!
//! Espressif, *ESP32 Technical Reference Manual* v5.9 and *ESP32-S3
//! Technical Reference Manual* v1.8, cited by section in each file, for what
//! the blocks do; and ESP-IDF v5.2's `soc/*_reg.h` headers for both parts
//! (Copyright 2015-2022 Espressif Systems (Shanghai) CO LTD, Apache-2.0) for
//! register offsets, bit positions and reset values, read as data — no code
//! was taken from them. The app image format is ESP-IDF's
//! `esp_app_format.h` (same copyright and licence), likewise read as data.
//! No emulator source of any licence, no ROM disassembly and no GPL toolchain
//! source was opened.

use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::error::{BusError, Error, Result};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireSource};
use crate::machine::validate::ClassSchema;

pub mod dport;
pub mod intmatrix;
pub mod system;

/// Which part a shared class is laid out for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Chip {
    /// The ESP32 (Xtensa LX6, two cores): Jade's part.
    Esp32,
    /// The ESP32-S3 (Xtensa LX7, two cores): Jade Plus's part.
    Esp32S3,
}

impl Chip {
    /// Every spelling a machine file may use.
    pub const NAMES: &'static [&'static str] = &["esp32", "esp32s3"];

    /// The part a machine file names.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Chip> {
        match name {
            "esp32" => Some(Chip::Esp32),
            "esp32s3" => Some(Chip::Esp32S3),
            _ => None,
        }
    }

    /// The spelling a machine file uses.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Chip::Esp32 => "esp32",
            Chip::Esp32S3 => "esp32s3",
        }
    }

    /// Read the `chip` property, defaulting to the ESP32.
    pub(crate) fn from_reader(r: &mut crate::core::props::Reader<'_>) -> Result<Chip> {
        let name = r.or_enum("chip", "esp32", Chip::NAMES)?;
        Ok(Chip::from_name(name).unwrap_or(Chip::Esp32))
    }
}

/// A block of 32-bit registers, as [`Window`] presents it to the bus.
///
/// Every Espressif register is a 32-bit word and the TRMs describe nothing
/// narrower, but C code does write a byte now and then. So a narrow read sees
/// its lanes of the word, and a narrow write arrives as the word with a lane
/// `mask`: a plain register merges it, a register whose write has a side
/// effect decides for itself what a partial write means.
#[doc(hidden)]
pub trait Block: Send + Sync + fmt::Debug + 'static {
    /// The word at `offset`, a multiple of four. A `debug` read must change
    /// nothing — no FIFO popped, no flag cleared.
    fn read(&self, offset: u32, debug: bool) -> u32;

    /// A write of `value` to the word at `offset`, of the lanes in `mask`
    /// (`0xffff_ffff` for a whole-word store).
    fn write(&self, offset: u32, value: u32, mask: u32);
}

/// The bus side of a [`Block`]: any width up to a word, inside one word.
#[doc(hidden)]
pub struct Window<B: Block> {
    block: Arc<B>,
}

impl<B: Block> Window<B> {
    /// A window onto `block`.
    pub fn new(block: Arc<B>) -> Window<B> {
        Window { block }
    }
}

impl<B: Block> fmt::Debug for Window<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Window")
            .field("block", &self.block)
            .finish()
    }
}

/// Where an access of `len` bytes at `offset` sits in its word, if it fits.
fn lanes(offset: u64, len: usize) -> Option<(u32, u32)> {
    let shift = (offset & 3) as u32 * 8;
    if len == 0 || len > 4 || (offset & 3) as usize + len > 4 {
        return None;
    }
    Some(((offset & !3) as u32, shift))
}

impl<B: Block> MemOps for Window<B> {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let (word, shift) = lanes(offset, dst.len()).ok_or(BusError::BadAccess)?;
        let v = self.block.read(word, attrs.debug) >> shift;
        for (i, b) in dst.iter_mut().enumerate() {
            *b = (v >> (8 * i)) as u8;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debugger write would be a guest write with a different
            // requester; none of these blocks has a register it is harmless
            // to poke behind the guest's back.
            return Err(BusError::BadAccess);
        }
        let (word, shift) = lanes(offset, src.len()).ok_or(BusError::BadAccess)?;
        let mut v = 0u32;
        let mut mask = 0u32;
        for (i, b) in src.iter().enumerate() {
            v |= u32::from(*b) << (8 * i);
            mask |= 0xff << (8 * i);
        }
        self.block.write(word, v << shift, mask << shift);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// Merge the lanes `mask` of `value` into `old`.
#[inline]
#[must_use]
pub(crate) const fn merge(old: u32, value: u32, mask: u32) -> u32 {
    (old & !mask) | (value & mask)
}

/// The raw/status/enable/clear quartet nearly every Espressif peripheral
/// has: a source sets a bit in `raw`, `st = raw & ena` is what interrupts,
/// a one written to `clr` clears `raw`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct IntBits {
    pub raw: u32,
    pub ena: u32,
}

impl IntBits {
    /// The masked status.
    #[inline]
    pub(crate) const fn st(&self) -> u32 {
        self.raw & self.ena
    }

    /// Whether the interrupt output is high.
    #[inline]
    pub(crate) const fn level(&self) -> bool {
        self.st() != 0
    }
}

/// One output wire, driven only when its level changes (or when asked to
/// announce).
pub(crate) struct OutPin {
    source: Mutex<Option<WireSource>>,
    level: Mutex<Option<bool>>,
}

impl fmt::Debug for OutPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("OutPin").finish_non_exhaustive()
    }
}

impl Default for OutPin {
    fn default() -> OutPin {
        OutPin {
            source: Mutex::with_rank(LockRank::WIRE, None),
            level: Mutex::with_rank(LockRank::WIRE, None),
        }
    }
}

impl OutPin {
    /// Connect the wire.
    pub(crate) fn connect(&self, source: WireSource) {
        *self.source.lock() = Some(source);
        *self.level.lock() = None;
    }

    /// Drive `high`, if it is not what the wire already carries. Never call
    /// with a register lock held.
    pub(crate) fn drive(&self, high: bool) {
        let source = self.source.lock().clone();
        let Some(source) = source else {
            return;
        };
        {
            let mut level = self.level.lock();
            if *level == Some(high) {
                return;
            }
            *level = Some(high);
        }
        source.set(Level::from_bool(high));
    }

    /// Forget what was driven, so the next [`drive`](OutPin::drive) is
    /// delivered whatever it is — an announce, or a snapshot restore.
    pub(crate) fn forget(&self) {
        *self.level.lock() = None;
    }
}

/// An error naming a port this class does not have.
pub(crate) fn no_port(class: &str, port: &str, have: &str) -> Error {
    Error::Config {
        at: String::from(port),
        message: alloc::format!("`{port}` is not a port of `{class}`; it has {have}"),
    }
}

/// The number at the end of `port` after `prefix`, if below `limit`.
pub(crate) fn port_index(port: &str, prefix: &str, limit: usize) -> Option<usize> {
    let n: usize = port.strip_prefix(prefix)?.parse().ok()?;
    (n < limit).then_some(n)
}

/// Add every class here to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    dport::register(registry)?;
    intmatrix::register(registry)?;
    system::register(registry)?;
    Ok(())
}

/// Bind every class here into the machine graph.
///
/// # Errors
///
/// If one of the names is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    dport::bind(bindings)?;
    intmatrix::bind(bindings)?;
    system::bind(bindings)?;
    Ok(())
}

/// Every class's validator schema.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut all = Vec::new();
    all.push(dport::schema());
    all.push(intmatrix::schema());
    all.push(system::schema());
    all
}

#[cfg(test)]
pub(crate) mod testutil;
