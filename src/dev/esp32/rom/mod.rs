//! The behavioural model of Espressif's mask ROM: the ROM functions ESP-IDF's
//! second-stage bootloader, its apps and Jade's firmware call, done natively
//! at the addresses the ROM exports them from.
//!
//! # Why a model
//!
//! An ESP-IDF image links hundreds of ROM functions by address — the
//! `ets_*` console and timing helpers, the cache and MMU helpers, the SPI
//! flash driver, the CRC, MD5 and SHA routines, most of libgcc and, on the
//! ESP32, a good part of newlib. rsemu cannot ship the ROM, and nothing here
//! is derived from it. Instead the stand-in ROM is all zeros — `ILL` at every
//! address — and this module, installed on both cores as their
//! [`Native`] handler, answers an illegal instruction at a ROM function's
//! address by doing what the function is *documented* to do and returning to
//! the caller ([`crate::cpu::xtensa::native`] has the calling convention).
//!
//! # Sources
//!
//! * **Where** each function is: Espressif's ROM linker scripts,
//!   `components/esp_rom/<chip>/ld/*.ld` in ESP-IDF (Copyright Espressif
//!   Systems (Shanghai) CO LTD, Apache-2.0), turned into
//!   [`syms_esp32`] and [`syms_esp32s3`] by `scripts/gen-esp32-romsyms.py` —
//!   symbol addresses, read as data.
//! * **What** each does: the prototypes and comments of ESP-IDF's ROM
//!   headers (`components/esp_rom/include/**`, Apache-2.0), the public
//!   `esp_rom_*` API documentation, the ESP32 TRM v5.9 and ESP32-S3 TRM v1.8
//!   for the registers a function drives, the C standard for the C library
//!   functions, the GCC internals manual's "Library Calls" chapter for
//!   libgcc's, RFC 1321 for MD5 and FIPS 180-4 for SHA. Struct layouts a
//!   function reads or writes in guest memory come from the same headers.
//!
//! No ROM image, ROM disassembly or emulator source was opened.
//!
//! # What an unmodelled function does
//!
//! Calling a ROM address this model has no function for prints a line on
//! the console UART naming the address and the symbol there (or the nearest
//! symbol below it), records it ([`Rom::diagnostics`]), and takes the
//! illegal-instruction exception, so the guest's own panic handler reports
//! the call site — never a silent wrong answer.
//!
//! # State
//!
//! Most functions keep their state where the ROM does, in guest memory: the
//! ESP32's `g_ticks_per_us_pro`/`_app`, the SPI flash driver's
//! `esp_rom_spiflash_chip_t`, an MD5 or SHA context. What the ROM keeps in
//! places nothing documents — the installed `putc` callbacks, the console
//! UART, the analog I2C registers — is [`RomState`], saved in the boot
//! device's snapshot chunk.

mod cache;
mod callout;
mod flash;
mod hash;
mod inflate;
mod libc;
mod libgcc;
mod newlib;
mod opi;
mod printf;
mod syms_esp32;
mod syms_esp32s3;
mod sys;

use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::Chip;
use crate::bus::spi::SpiBus;
use crate::core::error::Result;
use crate::core::space::{AddressSpace, MemAttrs};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::cpu::xtensa::native::{Native, NativeCall, Outcome};

/// A modelled ROM function.
type Func = fn(&Rom, &mut NativeCall<'_, '_>) -> Outcome;

/// `putc` slot value: the ROM's own UART output.
pub(super) const PUTC_UART: u32 = 1;

/// What the ROM keeps that no document places in guest memory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RomState {
    /// `ets_install_putc1`/`putc2`: 0 none, [`PUTC_UART`], or a guest function.
    pub(crate) putc: [u32; 2],
    /// The UART `ets_printf` writes to (`uart_tx_switch`).
    pub(crate) console: u32,
    /// The S3's ticks per microsecond, per core (the ESP32 keeps them in RAM).
    pub(crate) ticks_per_us: [u32; 2],
    /// The analog blocks' internal I2C registers, by `block << 16 | host << 8 | reg`.
    pub(crate) regi2c: BTreeMap<u32, u8>,
    /// `rand`'s state.
    pub(crate) rand: u64,
    /// The ESP32 `ets_sha_*` context the ROM keeps in the accelerator: the
    /// type, the chaining state, the pending bytes.
    pub(crate) sha: Option<(u32, [u64; 8], Vec<u8>)>,
    /// `PS` as `ets_intr_lock` found it, per core.
    pub(crate) intr_ps: [u32; 2],
    /// The S3's octal PSRAM's mode registers ([`opi`]).
    pub(crate) opi_mr: [u8; 9],
    /// The S3's split of its MMU table between the instruction and data
    /// buses, `Cache_Set_IDROM_MMU_Size`'s two sizes in bytes of table.
    pub(crate) idrom: [u32; 2],
    /// Each `tinfl_decompress` stream in progress, by its decompressor's
    /// address: the input given so far and the output handed out.
    pub(crate) tinfl: BTreeMap<u32, (Vec<u8>, u64)>,
    /// The call-out helper's frames in progress, by the helper's stack
    /// pointer ([`callout`]).
    pub(crate) callouts: BTreeMap<u32, [u32; callout::WORDS]>,
}

impl RomState {
    fn new(chip: Chip) -> RomState {
        RomState {
            putc: [PUTC_UART, 0],
            console: 0,
            ticks_per_us: [boot_ticks_per_us(chip); 2],
            regi2c: BTreeMap::new(),
            rand: 1,
            sha: None,
            intr_ps: [0; 2],
            opi_mr: opi::MODE_REGS,
            idrom: [0x400, 0x400],
            tinfl: BTreeMap::new(),
            callouts: BTreeMap::new(),
        }
    }
}

/// What the ROM runs the CPU at when it hands over: the 40 MHz crystal.
const fn boot_ticks_per_us(_chip: Chip) -> u32 {
    40
}

/// Where rsemu's own helper code sits in the stand-in ROM, past every
/// symbol Espressif publishes.
const fn helper_base(chip: Chip) -> u32 {
    match chip {
        Chip::Esp32 => 0x4006_f000,
        Chip::Esp32S3 => 0x4005_e000,
    }
}

/// The ROM model for one chip.
pub(crate) struct Rom {
    chip: Chip,
    base: u32,
    end: u32,
    funcs: BTreeMap<u32, (&'static str, Func)>,
    helpers: callout::Helpers,
    code: Vec<u8>,
    bus: Arc<SpiBus>,
    state: Mutex<RomState>,
    diags: Mutex<Vec<String>>,
    /// The boot the ROM runs whenever the PRO CPU starts: the address of its
    /// trap (the trampoline's first instruction) and the boot itself.
    reboot: Mutex<Option<(u32, Reboot)>>,
}

/// The boot device's load, run from the PRO CPU's start trap: `true` if
/// there was an image to start.
pub(crate) type Reboot = Arc<dyn Fn(&AddressSpace, MemAttrs) -> bool + Send + Sync>;

impl fmt::Debug for Rom {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Rom")
            .field("chip", &self.chip)
            .field("functions", &self.funcs.len())
            .finish_non_exhaustive()
    }
}

/// Every function this model has, by its ROM symbol name. A name the
/// chip's ROM does not export is skipped.
fn table() -> Vec<(&'static str, Func)> {
    let mut t: Vec<(&'static str, Func)> = Vec::new();
    libc::functions(&mut t);
    newlib::functions(&mut t);
    libgcc::functions(&mut t);
    hash::functions(&mut t);
    sys::functions(&mut t);
    flash::functions(&mut t);
    cache::functions(&mut t);
    opi::functions(&mut t);
    inflate::functions(&mut t);
    t
}

/// The symbol table for `chip`.
fn symbols(chip: Chip) -> &'static [(u32, &'static str)] {
    match chip {
        Chip::Esp32 => syms_esp32::SYMBOLS,
        Chip::Esp32S3 => syms_esp32s3::SYMBOLS,
    }
}

/// The address `chip`'s ROM exports `name` at.
#[must_use]
pub(crate) fn address_of(chip: Chip, name: &str) -> Option<u32> {
    symbols(chip)
        .iter()
        .find(|(_, n)| *n == name)
        .map(|(a, _)| *a)
}

/// The symbol at or below `addr`, and how far past it `addr` is.
#[must_use]
pub(crate) fn symbol_at(chip: Chip, addr: u32) -> Option<(&'static str, u32)> {
    let syms = symbols(chip);
    let i = syms.partition_point(|(a, _)| *a <= addr);
    let (a, n) = *syms.get(i.checked_sub(1)?)?;
    Some((n, addr - a))
}

impl Rom {
    /// The model for `chip`'s ROM of `rom_len` bytes from `0x4000_0000`,
    /// reaching the flash on `bus` at chip select 0.
    pub(crate) fn new(chip: Chip, rom_len: u32, bus: Arc<SpiBus>) -> Rom {
        let mut funcs = BTreeMap::new();
        for (name, f) in table() {
            for &(addr, sym) in symbols(chip) {
                if sym == name {
                    funcs.entry(addr).or_insert((sym, f));
                }
            }
        }
        let (helpers, code) = callout::assemble(helper_base(chip));
        Rom {
            chip,
            base: 0x4000_0000,
            end: 0x4000_0000 + rom_len,
            funcs,
            helpers,
            code,
            bus,
            state: Mutex::with_rank(LockRank::DEVICE, RomState::new(chip)),
            diags: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
            reboot: Mutex::with_rank(LockRank::DEVICE, None),
        }
    }

    /// Run `boot` whenever the PRO CPU reaches `at`, the trampoline's trap.
    pub(crate) fn set_reboot(&self, at: u32, boot: Reboot) {
        *self.reboot.lock() = Some((at, boot));
    }

    /// The chip.
    pub(crate) fn chip(&self) -> Chip {
        self.chip
    }

    /// The helper code and where it goes, for the stand-in image.
    pub(crate) fn helper_code(&self) -> (u32, &[u8]) {
        (helper_base(self.chip), &self.code)
    }

    /// How many ROM functions are modelled.
    pub(crate) fn modelled(&self) -> usize {
        self.funcs.len()
    }

    /// Every diagnostic so far: calls into the ROM this model could not
    /// answer.
    pub(crate) fn diagnostics(&self) -> Vec<String> {
        self.diags.lock().clone()
    }

    /// The flash bus.
    fn bus(&self) -> &SpiBus {
        &self.bus
    }

    /// Run `f` on the state.
    fn with_state<T>(&self, f: impl FnOnce(&mut RomState) -> T) -> T {
        f(&mut self.state.lock())
    }

    /// Back to the state the ROM's own boot leaves, and the RAM it
    /// initialises: called by the boot stand-in before it starts a core.
    pub(crate) fn boot_init(&self, space: &AddressSpace, attrs: MemAttrs) {
        *self.state.lock() = RomState::new(self.chip);
        sys::boot_init(self, space, attrs);
        flash::boot_init(self, space, attrs);
    }

    /// Save [`RomState`].
    pub(crate) fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock();
        w.write_u32(s.putc[0])?;
        w.write_u32(s.putc[1])?;
        w.write_u32(s.console)?;
        w.write_u32(s.ticks_per_us[0])?;
        w.write_u32(s.ticks_per_us[1])?;
        w.write_u64(s.rand)?;
        w.write_u32(s.intr_ps[0])?;
        w.write_u32(s.intr_ps[1])?;
        w.write_bytes(&s.opi_mr)?;
        w.write_u32(s.idrom[0])?;
        w.write_u32(s.idrom[1])?;
        w.write_u32(s.tinfl.len() as u32)?;
        for (&k, (input, out)) in &s.tinfl {
            w.write_u32(k)?;
            w.write_bytes(input)?;
            w.write_u64(*out)?;
        }
        w.write_u32(s.callouts.len() as u32)?;
        for (&sp, words) in &s.callouts {
            w.write_u32(sp)?;
            for v in words {
                w.write_u32(*v)?;
            }
        }
        w.write_u32(s.regi2c.len() as u32)?;
        for (&k, &v) in &s.regi2c {
            w.write_u32(k)?;
            w.write_u8(v)?;
        }
        match &s.sha {
            None => w.write_u32(u32::MAX)?,
            Some((kind, h, pending)) => {
                w.write_u32(*kind)?;
                for v in h {
                    w.write_u64(*v)?;
                }
                w.write_bytes(pending)?;
            }
        }
        Ok(())
    }

    /// Load what [`Rom::save`] wrote.
    pub(crate) fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = RomState::new(self.chip);
        s.putc = [r.read_u32()?, r.read_u32()?];
        s.console = r.read_u32()?;
        s.ticks_per_us = [r.read_u32()?, r.read_u32()?];
        s.rand = r.read_u64()?;
        s.intr_ps = [r.read_u32()?, r.read_u32()?];
        let mr = r.read_bytes()?;
        for (d, v) in s.opi_mr.iter_mut().zip(mr) {
            *d = *v;
        }
        s.idrom = [r.read_u32()?, r.read_u32()?];
        let n = r.read_u32()?;
        for _ in 0..n.min(64) {
            let k = r.read_u32()?;
            let input = r.read_bytes()?.to_vec();
            let out = r.read_u64()?;
            s.tinfl.insert(k, (input, out));
        }
        let n = r.read_u32()?;
        for _ in 0..n.min(4096) {
            let sp = r.read_u32()?;
            let mut words = [0u32; callout::WORDS];
            for v in &mut words {
                *v = r.read_u32()?;
            }
            s.callouts.insert(sp, words);
        }
        let n = r.read_u32()?;
        for _ in 0..n.min(4096) {
            let k = r.read_u32()?;
            let v = r.read_u8()?;
            s.regi2c.insert(k, v);
        }
        let kind = r.read_u32()?;
        if kind != u32::MAX {
            let mut h = [0u64; 8];
            for v in &mut h {
                *v = r.read_u64()?;
            }
            let pending = r.read_bytes()?.to_vec();
            s.sha = Some((kind, h, pending));
        }
        *self.state.lock() = s;
        Ok(())
    }

    /// Say that the guest reached `pc` and this model cannot answer it.
    fn unmodelled(&self, c: &mut NativeCall<'_, '_>, pc: u32) -> Outcome {
        let ret = c.a(c.callinc() * 4) & 0x3fff_ffff | (pc & 0xc000_0000);
        let what = match symbol_at(self.chip, pc) {
            Some((name, 0)) => format!("the ROM function `{name}` ({pc:#010x}) is not modelled"),
            Some((name, off)) => format!(
                "execution reached {pc:#010x} in the stand-in ROM, {off:#x} bytes into \
                 `{name}`, which has no model"
            ),
            None => format!("execution reached {pc:#010x} in the stand-in ROM, which has no model"),
        };
        let line = format!(
            "rsemu: {what} (called from about {ret:#010x}); supply a ROM image with \
             `--media rom=` to run Espressif's own"
        );
        self.console_line(c, &line);
        let mut d = self.diags.lock();
        if d.len() < 256 {
            d.push(line);
        }
        Outcome::Raise
    }

    /// A line on the console UART, `\r\n`-terminated, written to its FIFO as
    /// the ROM's own output would be.
    fn console_line(&self, c: &mut NativeCall<'_, '_>, line: &str) {
        let uart = sys::uart_base(self.chip, self.with_state(|s| s.console));
        let (space, attrs) = c.space();
        for b in b"\r\n".iter().chain(line.as_bytes()).chain(b"\r\n") {
            let _ = space.write(u64::from(uart), Width::U32, u64::from(*b), attrs);
        }
    }

    /// A trap in rsemu's own helper code.
    fn helper(&self, c: &mut NativeCall<'_, '_>, pc: u32) -> Outcome {
        if callout::trap(self, c, pc) {
            Outcome::Done
        } else {
            self.unmodelled(c, pc)
        }
    }
}

impl Native for Rom {
    fn covers(&self, pc: u32) -> bool {
        (self.base..self.end).contains(&pc)
            || self.reboot.lock().as_ref().is_some_and(|r| r.0 == pc)
    }

    fn call(&self, c: &mut NativeCall<'_, '_>) -> Outcome {
        let pc = c.pc();
        let reboot = self.reboot.lock().clone();
        if let Some((at, boot)) = reboot
            && at == pc
        {
            // What the ROM does at every reset of the PRO CPU: load what
            // the flash holds, then on into the trampoline — or park at the
            // reset vector's `j .` if there was nothing to load.
            let (space, attrs) = c.space();
            if boot(space, attrs) {
                c.jump(pc + 3);
            } else {
                c.jump(0x4000_0400);
            }
            return Outcome::Done;
        }
        if let Some(&(_, f)) = self.funcs.get(&pc) {
            return f(self, c);
        }
        let hb = helper_base(self.chip);
        if (hb..hb + self.code.len() as u32).contains(&pc) {
            return self.helper(c, pc);
        }
        self.unmodelled(c, pc)
    }
}

/// Read a NUL-terminated string at `addr`, at most `max` bytes, with no
/// accesses charged per byte (the caller charges).
pub(super) fn read_cstr(c: &mut NativeCall<'_, '_>, addr: u32, max: usize) -> Vec<u8> {
    let mut out = Vec::new();
    let (space, attrs) = c.space();
    let mut at = addr;
    while out.len() < max {
        let Ok(b) = space.read(u64::from(at), Width::U8, attrs) else {
            break;
        };
        if b == 0 {
            break;
        }
        out.push(b as u8);
        at = at.wrapping_add(1);
    }
    let n = out.len() as u64;
    c.charge(n / 4 + 1);
    out
}

/// `(symbol, address)` for every function modelled on `chip`.
#[cfg(test)]
pub(crate) fn modelled_names(chip: Chip) -> Vec<(&'static str, u32)> {
    let rom = table();
    let mut out = Vec::new();
    for (name, _) in rom {
        if let Some(a) = address_of(chip, name) {
            out.push((name, a));
        }
    }
    out
}

#[cfg(test)]
mod tests;
