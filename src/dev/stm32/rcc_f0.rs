//! The STM32F0 reset and clock controller, `st.rcc-f0`.
//!
//! rsemu's `st.rcc` covers the F2/F4, L4, U5, WB, C0 and H7 register files;
//! the F0's is its own (ST **RM0091** Rev 10 §6.4, "RCC registers"), so it is
//! its own class, written in rsemu's shape: the same per-bit `enable`/`reset`
//! outputs to every block's clock gate, and the same re-rating of the board's
//! clock nodes through [`ClockControl`].
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x00` | `RCC_CR` | `0x0000_0083` (`HSION`, `HSIRDY`, `HSITRIM` = 16) |
//! | `0x04` | `RCC_CFGR` | 0 |
//! | `0x08` | `RCC_CIR` | 0 |
//! | `0x0C` | `RCC_APB2RSTR` | 0 |
//! | `0x10` | `RCC_APB1RSTR` | 0 |
//! | `0x14` | `RCC_AHBENR` | `0x14` (`SRAMEN`, `FLITFEN`) |
//! | `0x18` | `RCC_APB2ENR` | 0 |
//! | `0x1C` | `RCC_APB1ENR` | 0 |
//! | `0x20` | `RCC_BDCR` | 0 |
//! | `0x24` | `RCC_CSR` | `0x0C00_0000` after power-on (`PORRSTF`, `PINRSTF`) |
//! | `0x28` | `RCC_AHBRSTR` | 0 |
//! | `0x2C` | `RCC_CFGR2` | 0 (`PREDIV`) |
//! | `0x30` | `RCC_CFGR3` | 0 |
//! | `0x34` | `RCC_CR2` | `0x80` (`HSI14TRIM` = 16) |
//!
//! # Oscillators
//!
//! Every oscillator is ready the instant it is switched on (`HSI`, `HSE`,
//! `PLL`, `HSI14`, `HSI48`, `LSI`, `LSE`): the `xxRDY` bits follow the `xxON`
//! bits, and `SWS` follows `SW`. An `HSE` the board does not fit (`hse = 0`,
//! the default: an F042 is crystal-less on USB) never becomes ready, and
//! selecting it leaves `SWS` where it was.
//!
//! # Rates
//!
//! `SYSCLK` is HSI (8 MHz), HSE, the PLL or HSI48 by `SW`; the PLL takes
//! HSI/2, HSI/`PREDIV`, HSE/`PREDIV` or HSI48/`PREDIV` by `PLLSRC` and
//! multiplies by `PLLMUL + 2` (at most 16). `HCLK` is `SYSCLK / HPRE`,
//! `PCLK` is `HCLK / PPRE`, and the timers run at `PCLK`, or twice it when
//! `PPRE` divides. The board names its clock nodes (`sysclk`, `hclk`, `pclk`,
//! `timclk`) and each is re-rated against its parent in that order —
//! `sysclk` against the reference oscillator the board hangs the tree off,
//! which is HSI48 (`reference-hz`, default 48 MHz). As in `st.rcc`, a rate of
//! zero leaves its domain alone.
//!
//! # Reset causes
//!
//! A rising edge on the `sftrst`, `iwdgrst` or `wwdgrst` input latches
//! `SFTRSTF` (28), `IWDGRSTF` (29) or `WWDGRSTF` (30) in `CSR`, and `PINRSTF`
//! (26) with it: every internal source acts through the NRST pad (RM0091
//! §6.1.2 and its reset-circuit figure), so firmware reading `CSR` after
//! `NVIC_SystemReset()` finds `SFTRSTF | PINRSTF`, as `st.rcc` does. `RMVF`
//! (24) clears them all; nothing but a power-on reset does otherwise
//! (§6.4.10: "reset flags … by power reset only").
//!
//! With `system-reset = true` that edge also resets the whole machine, warm,
//! as the pulse resets the whole chip: a `SYSRESETREQ` ends the core's round
//! at the instruction that wrote it, and the machine is reset there, before
//! the core takes the reset its own pin latched. A board
//! that carries this chip beside another leaves it false, or one chip's
//! watchdog would reset the other, and resets the core by wiring the same
//! source to `cpu.reset`.
//!
//! # Outputs
//!
//! `ahben{n}`, `apb1en{n}`, `apb2en{n}` and `ahbrst{n}`, `apb1rst{n}`,
//! `apb2rst{n}`: one level per register bit, for a block's `enable` and
//! `reset` inputs.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::clock::{ClockControl, DomainId, Rational};
use crate::core::device::{
    Device, DeviceClass, MachineReset, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.rcc-f0";
const STATE_VERSION: u32 = 1;
/// The register window (RM0091 Table 23: through `CR2`).
pub const REGISTER_BYTES: u64 = 0x38;

const HSI_HZ: u64 = 8_000_000;
const HSI48_HZ: u64 = 48_000_000;

/// The register file, as an array indexed by offset / 4.
const REGS: usize = 14;
const CR: usize = 0;
const CFGR: usize = 1;
const CIR: usize = 2;
const APB2RSTR: usize = 3;
const APB1RSTR: usize = 4;
const AHBENR: usize = 5;
const APB2ENR: usize = 6;
const APB1ENR: usize = 7;
const BDCR: usize = 8;
const CSR: usize = 9;
const AHBRSTR: usize = 10;
const CFGR2: usize = 11;
#[allow(dead_code)]
const CFGR3: usize = 12;
const CR2: usize = 13;

const RESET: [u32; REGS] = [0x83, 0, 0, 0, 0, 0x14, 0, 0, 0, 0x0c00_0000, 0, 0, 0, 0x80];

/// The banks whose bits drive outputs: (register, enable or reset, name).
const BANKS: [(usize, &str); 6] = [
    (AHBENR, "ahben"),
    (APB1ENR, "apb1en"),
    (APB2ENR, "apb2en"),
    (AHBRSTR, "ahbrst"),
    (APB1RSTR, "apb1rst"),
    (APB2RSTR, "apb2rst"),
];

/// The clock outputs, parent first.
const OUTPUTS: [&str; 4] = ["sysclk", "hclk", "pclk", "timclk"];

fn hpre_div(v: u32) -> u64 {
    match v & 0xf {
        0..=7 => 1,
        8 => 2,
        9 => 4,
        10 => 8,
        11 => 16,
        12 => 64,
        13 => 128,
        14 => 256,
        _ => 512,
    }
}

fn ppre_div(v: u32) -> u64 {
    match v & 0x7 {
        0..=3 => 1,
        4 => 2,
        5 => 4,
        6 => 8,
        _ => 16,
    }
}

struct Regs {
    r: Mutex<[u32; REGS]>,
    hse: u64,
    reference: u64,
    system_reset: bool,
    machine: Mutex<Option<Arc<MachineReset>>>,
    outputs: Mutex<Vec<(usize, u32, WireSource)>>,
    named: Vec<(usize, String)>,
    domains: Mutex<Vec<(usize, DomainId)>>,
    control: Mutex<Option<Arc<ClockControl>>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    /// `CR`/`CR2`/`BDCR`/`CSR` with the ready bits following the on bits.
    fn settle(&self, r: &mut [u32; REGS]) {
        let on = |reg: u32, on: u32, rdy: u32, ok: bool| {
            if reg & (1 << on) != 0 && ok {
                reg | (1 << rdy)
            } else {
                reg & !(1 << rdy)
            }
        };
        r[CR] = on(r[CR], 0, 1, true);
        r[CR] = on(r[CR], 16, 17, self.hse != 0);
        r[CR] = on(r[CR], 24, 25, true);
        r[CR2] = on(r[CR2], 0, 1, true);
        r[CR2] = on(r[CR2], 16, 17, true);
        r[BDCR] = on(r[BDCR], 0, 1, true);
        r[CSR] = on(r[CSR], 0, 1, true);
        // SWS follows SW when the selected source is running.
        let sw = r[CFGR] & 3;
        let ready = match sw {
            0 => r[CR] & 2 != 0,
            1 => r[CR] & (1 << 17) != 0,
            2 => r[CR] & (1 << 25) != 0,
            _ => r[CR2] & (1 << 17) != 0,
        };
        if ready {
            r[CFGR] = (r[CFGR] & !0xc) | (sw << 2);
        }
    }

    fn rates(&self, r: &[u32; REGS]) -> [u64; 4] {
        let prediv = u64::from(r[CFGR2] & 0xf) + 1;
        let pll_in = match (r[CFGR] >> 15) & 3 {
            0 => HSI_HZ / 2,
            1 => HSI_HZ / prediv,
            2 => self.hse / prediv,
            _ => HSI48_HZ / prediv,
        };
        let pll = pll_in * (u64::from((r[CFGR] >> 18) & 0xf) + 2).min(16);
        let sysclk = match (r[CFGR] >> 2) & 3 {
            0 => HSI_HZ,
            1 => self.hse,
            2 => pll,
            _ => HSI48_HZ,
        };
        let hclk = sysclk / hpre_div(r[CFGR] >> 4);
        let ppre = ppre_div(r[CFGR] >> 8);
        let pclk = hclk / ppre;
        let timclk = if ppre == 1 { pclk } else { pclk * 2 };
        [sysclk, hclk, pclk, timclk]
    }

    fn drive_domains(&self) {
        let control = self.control.lock().clone();
        let Some(control) = control else { return };
        let rates = self.rates(&self.r.lock());
        let domains = self.domains.lock().clone();
        for (out, domain) in domains {
            let hz = rates[out];
            if hz == 0 {
                continue;
            }
            let parent = if out == 0 {
                self.reference
            } else {
                rates[out - 1]
            };
            if parent == 0 {
                continue;
            }
            if let Some(ratio) = Rational::integer(hz).checked_div(Rational::integer(parent)) {
                control.request_ratio(domain, ratio);
            }
        }
    }

    fn drive_outputs(&self) {
        let r = *self.r.lock();
        let outputs = self.outputs.lock().clone();
        for (reg, bit, src) in outputs {
            src.set(Level::from_bool(r[reg] >> bit & 1 != 0));
        }
    }

    fn store(&self, index: usize, value: u32) {
        {
            let mut r = self.r.lock();
            match index {
                CR => r[CR] = (r[CR] & 0xff00) | (value & 0x010d_00f9),
                CFGR => r[CFGR] = (r[CFGR] & 0xc) | (value & 0xff3f_fff3),
                CIR => r[CIR] = value & 0x0000_3f00,
                CSR => {
                    if value & (1 << 24) != 0 {
                        r[CSR] &= 0x00ff_ffff;
                    }
                    r[CSR] = (r[CSR] & !1) | (value & 1);
                }
                CR2 => r[CR2] = (r[CR2] & 0xff00_ff02 & !(1 << 17)) | (value & 0x0001_00fd),
                i => r[i] = value,
            }
            let mut copy = *r;
            self.settle(&mut copy);
            *r = copy;
        }
        self.drive_domains();
        self.drive_outputs();
    }

    fn flag(&self, bit: u32) {
        self.r.lock()[CSR] |= (1 << bit) | (1 << 26);
        // The outward half, with the register lock released.
        let machine = self.machine.lock().clone();
        if let Some(machine) = machine {
            machine.request();
        }
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let i = (offset / 4) as usize;
        if i >= REGS {
            return Err(BusError::BadAccess);
        }
        let v = self.r.lock()[i] >> (8 * (offset & 3));
        for (k, b) in dst.iter_mut().enumerate() {
            *b = (v >> (8 * k)) as u8;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let i = (offset / 4) as usize;
        if i >= REGS {
            return Err(BusError::BadAccess);
        }
        // A narrow write merges into the register.
        let shift = 8 * (offset & 3);
        let mut mask = 0u32;
        let mut val = 0u32;
        for (k, b) in src.iter().enumerate() {
            mask |= 0xff << (shift + 8 * k as u64);
            val |= u32::from(*b) << (shift + 8 * k as u64);
        }
        let cur = self.r.lock()[i];
        self.store(i, (cur & !mask) | val);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The STM32F0 RCC.
#[derive(Debug)]
pub struct RccF0 {
    regs: Arc<Regs>,
    region: RegionRef,
    pins: Mutex<Vec<Arc<FlagPin>>>,
}

impl RccF0 {
    /// Validate `props` and build the controller.
    ///
    /// # Errors
    ///
    /// A property of the wrong kind, or an unknown one.
    pub fn new(props: &Props) -> Result<RccF0> {
        let mut r = props.reader();
        let hse: u64 = r.or("hse", 0u64)?;
        let reference: u64 = r.or("reference-hz", HSI48_HZ)?;
        let system_reset = r.or("system-reset", false)?;
        let mut named = Vec::new();
        for (i, name) in OUTPUTS.iter().enumerate() {
            if let Some(v) = r.touch(name) {
                let s = v
                    .as_link()
                    .map(|l| String::from(l.as_str()))
                    .or_else(|| v.as_str().map(String::from))
                    .ok_or_else(|| {
                        Error::Property(alloc::format!("`{name}` names a clock node"))
                    })?;
                named.push((i, s));
            }
        }
        r.touch("clock");
        r.finish()?;
        let regs = Arc::new(Regs {
            r: Mutex::with_rank(LockRank::DEVICE, RESET),
            hse,
            reference,
            system_reset,
            machine: Mutex::with_rank(LockRank::DEVICE, None),
            outputs: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            named,
            domains: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
            control: Mutex::with_rank(LockRank::DEVICE, None),
        });
        let region = Arc::new(Region::io(
            "rcc",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Ok(RccF0 {
            regs,
            region,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        })
    }

    /// `SYSCLK`, `HCLK`, `PCLK` and the timer clock as the registers say.
    #[must_use]
    pub fn rates(&self) -> [u64; 4] {
        self.regs.rates(&self.regs.r.lock())
    }
}

impl Device for RccF0 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward but the machine's reset request, taken by a
        // controller asked to be one.
        if self.regs.system_reset {
            *self.regs.machine.lock() = Some(ctx.machine_reset()?);
        }
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut r = self.regs.r.lock();
            let csr = r[CSR];
            *r = RESET;
            if !kind.is_power_on() {
                // The reset flags survive anything but a power-on; the rest
                // of CSR (LSION) is a system-reset register.
                r[CSR] = csr & 0xff00_0000;
            }
        }
        self.regs.drive_domains();
        self.regs.drive_outputs();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for v in self.regs.r.lock().iter() {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        {
            let mut regs = self.regs.r.lock();
            for v in regs.iter_mut() {
                *v = r.read_u32()?;
            }
        }
        self.regs.drive_domains();
        self.regs.drive_outputs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        for (reg, prefix) in BANKS {
            if let Some(bit) = port
                .strip_prefix(prefix)
                .and_then(|n| n.parse::<u32>().ok())
                && bit < 32
            {
                self.regs.outputs.lock().push((reg, bit, source));
                return Ok(());
            }
        }
        Err(Error::Config {
            at: String::from(port),
            message: String::from(
                "`st.rcc-f0` drives ahben/apb1en/apb2en{n} and ahbrst/apb1rst/apb2rst{n}",
            ),
        })
    }

    fn announce(&self, _port: &str) {
        self.regs.drive_outputs();
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let bit = match port {
            "sftrst" => 28,
            "iwdgrst" => 29,
            "wwdgrst" => 30,
            _ => return None,
        };
        let pin = Arc::new(FlagPin {
            regs: Arc::downgrade(&self.regs),
            bit,
            inputs: FanIn::new(sources),
            high: AtomicBool::new(false),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        *self.regs.control.lock() = Some(control);
        self.regs.drive_domains();
    }
}

impl Instance for RccF0 {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let mut resolved = Vec::new();
        for (out, name) in &self.regs.named {
            let peer = ctx.peer(name)?;
            let domain = peer.domain().ok_or_else(|| Error::Config {
                at: String::from(ctx.path()),
                message: alloc::format!(
                    "`{}` names `{name}`, which has no clock domain",
                    OUTPUTS[*out]
                ),
            })?;
            resolved.push((*out, domain));
        }
        *self.regs.domains.lock() = resolved;
        Ok(())
    }
}

/// A reset-cause input.
pub struct FlagPin {
    regs: alloc::sync::Weak<Regs>,
    bit: u32,
    inputs: FanIn,
    /// The resolved level last seen, so only a rising edge latches.
    high: AtomicBool,
}

impl fmt::Debug for FlagPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FlagPin")
            .field("bit", &self.bit)
            .finish_non_exhaustive()
    }
}

impl WireSink for FlagPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        let was = self.high.swap(high, Ordering::AcqRel);
        if high
            && !was
            && let Some(regs) = self.regs.upgrade()
        {
            regs.flag(self.bit);
        }
    }
}

/// The `st.rcc-f0` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32F0 reset and clock controller (RM0091 §6): oscillators, PLL, prescalers, gates",
    properties: &[
        PropertySpec {
            name: "hse",
            kind: ValueKind::Uint,
            required: false,
            summary: "the HSE crystal in Hz, 0 (default) for none",
        },
        PropertySpec {
            name: "system-reset",
            kind: ValueKind::Bool,
            required: false,
            summary: "a reset cause resets the whole machine (true) or only latches (false, default)",
        },
        PropertySpec {
            name: "reference-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the oscillator the board hangs `sysclk` off (default 48 MHz: HSI48)",
        },
        PropertySpec {
            name: "sysclk",
            kind: ValueKind::Link,
            required: false,
            summary: "the SYSCLK clock node to re-rate",
        },
        PropertySpec {
            name: "hclk",
            kind: ValueKind::Link,
            required: false,
            summary: "the HCLK clock node",
        },
        PropertySpec {
            name: "pclk",
            kind: ValueKind::Link,
            required: false,
            summary: "the PCLK clock node",
        },
        PropertySpec {
            name: "timclk",
            kind: ValueKind::Link,
            required: false,
            summary: "the timer clock node",
        },
    ],
    construct: |props| Ok(Box::new(RccF0::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(RccF0::new(props)?)))
}

/// What the validator should know about `st.rcc-f0`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut s = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("hse", ValueKind::Uint))
        .prop(PropSchema::new("reference-hz", ValueKind::Uint))
        .prop(PropSchema::new("system-reset", ValueKind::Bool))
        .prop(PropSchema::new("clock", ValueKind::Link))
        .region("")
        .region("regs")
        .port("sftrst", PortDir::In)
        .port("iwdgrst", PortDir::In)
        .port("wwdgrst", PortDir::In);
    for out in OUTPUTS {
        s = s.prop(PropSchema::new(out, ValueKind::Link));
    }
    for (_, prefix) in BANKS {
        s = s.port_bank(prefix, PortDir::Out, 32);
    }
    s
}

#[cfg(test)]
mod tests;
