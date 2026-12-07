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
//! | [`aes`] | `esp32.aes` | the AES accelerator: one AES-128/192/256 block per start, the ESP32's key and text byte orders; the S3's Typical mode |
//! | [`anactl`] | `esp32.ana-ctl` | the analog-control registers at `0x6000e000`: `ANA_CONFIG` and the S3's analog I2C master, stored, the BBPLL reading calibrated |
//! | [`boot`] | `esp32.boot` | the mask ROM's part done in the open: a stand-in ROM, and a direct boot of an app image off the flash |
//! | [`cache`] | `esp32.cache`, `esp32s3.cache` | the flash and PSRAM caches' MMUs: virtual pages onto the SPI flash and PSRAM arrays |
//! | [`dport`] | `esp32.dport` | the ESP32's DPORT: the APP CPU's reset, clock gate, stall and boot address, the cross-core interrupts, the interrupt matrix, cache control |
//! | [`efuse`] | `esp32.efuse` | the eFuse controller: the blocks as data (MAC, chip revision, keys), read and program commands |
//! | [`extmem`] | `esp32s3.extmem` | the ESP32-S3's cache control registers: stored, every operation done at once, both caches idle |
//! | [`gdma`] | `esp32s3.gdma` | the ESP32-S3's general DMA: five RX and five TX channels walking linked-list descriptors, and the [`gdma::GdmaLink`] seam its peripherals push to and pull from |
//! | [`gpio`] | `esp32.gpio` | GPIO: pins as wires both ways, the output and enable latches, pin interrupts, the matrix's select registers |
//! | [`i2c`] | `esp32.i2c` | an I2C controller in master mode: the command list, the 32-byte TX/RX FIFOs, the interrupts, on a [`crate::bus::i2c`] bus (both parts) |
//! | [`i2s`] | `esp32.i2s` | the ESP32's I2S0/I2S1 in camera slave mode: DVP frames through the in-link DMA (audio and the out-link are registers only) |
//! | [`intmatrix`] | `esp32s3.intmatrix` | the interrupt matrix: peripheral sources routed to each core's 32 interrupt inputs (the ESP32's lives in [`dport`]) |
//! | [`lcdcam`] | `esp32s3.lcd-cam` | the ESP32-S3's LCD_CAM: the DVP camera receiver into the GDMA, with its VSYNC and line interrupts (the LCD side is registers only) |
//! | [`ledc`] | `esp32.ledc` | the LED PWM controller: timers and channels as registers, duty updates and fades, a level per channel for a backlight (both parts) |
//! | [`rng`] | `esp32.rng` | the random number register, a seeded stream |
//! | [`rsa`] | `esp32.rsa` | the RSA accelerator: Montgomery modular exponentiation and multiplication, big-number multiplication |
//! | [`rtc`] | `esp32.rtc-cntl` | RTC_CNTL: reset reasons, software resets and stalls, the RTC watchdog and timer, retention registers, a minimal sleep |
//! | [`sha`] | `esp32.sha` | the SHA accelerator: SHA-1, SHA-2 and (S3) SHA-512/t, one block per start, the chaining state hidden (ESP32) or in registers (S3) |
//! | [`spi`] | `esp32.spi` | the SPI controllers as masters: user transactions, the flash commands, the ESP32's SPI DMA |
//! | [`syscon`] | `esp32.syscon` | SYSCON/APB_CTRL: stored clock configuration, the ESP32's ECO revision bit |
//! | [`system`] | `esp32s3.system` | the ESP32-S3's SYSTEM: core 1's control, the cross-core interrupts, clock and reset enables |
//! | [`systimer`] | `esp32s3.systimer` | the ESP32-S3's system timer: two 52-bit counters, three comparators |
//! | [`timg`] | `esp32.timg` | a timer group: two 64-bit timers with alarms, the main watchdog, slow-clock calibration |
//! | [`uart`] | `esp32.uart` | UART0–2: 128-byte FIFOs on a character port, the interrupt registers |
//! | [`usj`] | `esp32s3.usb-serial-jtag` | the ESP32-S3's USB Serial/JTAG controller's serial endpoint, on a character port |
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
use crate::core::hosts::HostKind;
use crate::core::props::Props;
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult};
use crate::core::sync::{AtomicU32, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::machine::validate::ClassSchema;

pub mod aes;
pub mod anactl;
pub mod boot;
pub mod cache;
mod camrx;
mod dmadesc;
pub mod dport;
pub mod efuse;
pub mod extmem;
pub mod gdma;
pub mod gpio;
pub mod i2c;
pub mod i2s;
pub mod intmatrix;
pub mod lcdcam;
pub mod ledc;
pub mod rng;
#[cfg(feature = "cpu-xtensa")]
pub(crate) mod rom;
pub mod rsa;
pub mod rtc;
pub mod sha;
pub mod spi;
pub mod syscon;
pub mod system;
pub mod systimer;
pub mod timg;
pub mod uart;
pub mod usj;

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
    // For the classes both parts share; none in this build reads it yet.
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

/// Why each core last left reset, as `RTC_CNTL_RESET_STATE_REG` reports it
/// (`soc/reset_reasons.h`: 1 power-on, 3 software system reset, 7/8 a timer
/// group's watchdog resetting the digital core, 0x0b/0x11 one resetting a
/// CPU, 0x0c a software CPU reset, 0x0d/0x10 the RTC watchdog).
///
/// The devices that reset something write the code here before they act,
/// and `esp32.rtc-cntl` reads it: a rendezvous of the machine
/// ([`Props::machine_host`]), because the watchdogs live in the timer groups
/// and the register in RTC_CNTL. It is guest-visible state, saved in
/// RTC_CNTL's snapshot chunk, so it is the machine's own and not the build
/// options' — two ESP32s built from one set would otherwise report each
/// other's reset causes.
#[derive(Debug)]
#[doc(hidden)]
pub struct ResetCause {
    cause: [AtomicU32; 2],
}

impl Default for ResetCause {
    fn default() -> ResetCause {
        ResetCause {
            cause: [AtomicU32::new(POWER_ON), AtomicU32::new(POWER_ON)],
        }
    }
}

/// `RESET_REASON_CHIP_POWER_ON`.
pub const POWER_ON: u32 = 0x01;

impl ResetCause {
    /// The kind the rendezvous is filed under.
    pub const KIND: HostKind = HostKind::rendezvous("esp32-reset-cause");

    /// The machine's one record.
    ///
    /// # Errors
    ///
    /// If another kind of host object holds the name.
    pub fn attach(props: &Props) -> Result<Arc<ResetCause>> {
        props.machine_host(Self::KIND, "reset-cause", ResetCause::default)
    }

    /// Core `core`'s last reset reason.
    #[must_use]
    pub fn get(&self, core: usize) -> u32 {
        self.cause[core & 1].load(Ordering::Relaxed)
    }

    /// Record `code` for core `core`.
    pub fn set(&self, core: usize, code: u32) {
        self.cause[core & 1].store(code, Ordering::Relaxed);
    }

    /// Record `code` for both cores.
    pub fn set_all(&self, code: u32) {
        self.set(0, code);
        self.set(1, code);
    }
}

/// The scheduler side of a lazily advanced block: the tick reached, the next
/// event, and the handle a register access catches up through.
#[derive(Debug)]
pub(crate) struct Lazy {
    handle: Mutex<Option<LazyHandle>>,
    tick: AtomicU64,
    next: AtomicU64,
}

/// "No event" for [`Lazy::publish`].
pub(crate) const NEVER: u64 = u64::MAX;

impl Default for Lazy {
    fn default() -> Lazy {
        Lazy {
            handle: Mutex::new(None),
            tick: AtomicU64::new(0),
            next: AtomicU64::new(NEVER),
        }
    }
}

impl Lazy {
    /// Catch the device up to the guest's position, before an access. Call
    /// with no lock of the device's held.
    pub(crate) fn sync(&self, debug: bool) {
        let handle = self.handle.lock().clone();
        if let Some(handle) = handle {
            let kind = if debug {
                AccessKind::Debug
            } else {
                AccessKind::Guest
            };
            let _ = handle.sync(kind);
        }
    }

    /// The tick reached.
    pub(crate) fn now(&self) -> u64 {
        self.tick.load(Ordering::Relaxed)
    }

    /// Record the tick reached.
    pub(crate) fn set_now(&self, tick: u64) {
        self.tick.store(tick, Ordering::Relaxed);
    }

    /// Publish the next event's tick ([`NEVER`] for none).
    pub(crate) fn publish(&self, next: u64) {
        self.next.store(next, Ordering::Relaxed);
    }

    /// The next event, for `Device::next_event_tick`.
    pub(crate) fn next(&self) -> Option<u64> {
        let n = self.next.load(Ordering::Relaxed);
        (n != NEVER).then_some(n)
    }

    /// Keep the scheduler's handle.
    pub(crate) fn attach(&self, handle: LazyHandle) {
        *self.handle.lock() = Some(handle);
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

pub mod machines;

/// Register the ESP32 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-esp32`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-esp32", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        machines::register(c)?;
        Ok(())
    })
}

/// Add every class here to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
    aes::register(registry)?;
    anactl::register(registry)?;
    boot::register(registry)?;
    cache::register(registry)?;
    dport::register(registry)?;
    efuse::register(registry)?;
    extmem::register(registry)?;
    gdma::register(registry)?;
    gpio::register(registry)?;
    i2c::register(registry)?;
    i2s::register(registry)?;
    intmatrix::register(registry)?;
    lcdcam::register(registry)?;
    ledc::register(registry)?;
    rng::register(registry)?;
    rsa::register(registry)?;
    rtc::register(registry)?;
    sha::register(registry)?;
    spi::register(registry)?;
    syscon::register(registry)?;
    system::register(registry)?;
    systimer::register(registry)?;
    timg::register(registry)?;
    uart::register(registry)?;
    usj::register(registry)?;
    Ok(())
}

/// Bind every class here into the machine graph.
///
/// # Errors
///
/// If one of the names is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    aes::bind(bindings)?;
    anactl::bind(bindings)?;
    boot::bind(bindings)?;
    cache::bind(bindings)?;
    dport::bind(bindings)?;
    efuse::bind(bindings)?;
    extmem::bind(bindings)?;
    gdma::bind(bindings)?;
    gpio::bind(bindings)?;
    i2c::bind(bindings)?;
    i2s::bind(bindings)?;
    intmatrix::bind(bindings)?;
    lcdcam::bind(bindings)?;
    ledc::bind(bindings)?;
    rng::bind(bindings)?;
    rsa::bind(bindings)?;
    rtc::bind(bindings)?;
    sha::bind(bindings)?;
    spi::bind(bindings)?;
    syscon::bind(bindings)?;
    system::bind(bindings)?;
    systimer::bind(bindings)?;
    timg::bind(bindings)?;
    uart::bind(bindings)?;
    usj::bind(bindings)?;
    Ok(())
}

/// Every class's validator schema.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut all = alloc::vec![
        aes::schema(),
        anactl::schema(),
        boot::schema(),
        dport::schema(),
        efuse::schema(),
        extmem::schema(),
        gdma::schema(),
        gpio::schema(),
        i2c::schema(),
        i2s::schema(),
        intmatrix::schema(),
        lcdcam::schema(),
        ledc::schema(),
        rng::schema(),
        rsa::schema(),
        rtc::schema(),
        sha::schema(),
        spi::schema(),
        syscon::schema(),
        system::schema(),
        systimer::schema(),
        timg::schema(),
        uart::schema(),
        usj::schema(),
    ];
    all.extend(cache::schemas());
    all
}

#[cfg(test)]
pub(crate) mod testutil;
