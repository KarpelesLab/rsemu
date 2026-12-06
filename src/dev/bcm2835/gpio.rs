//! The BCM2835 GPIO block: fifty-four pins, their function select, output
//! latch, level, event detection and pulls.
//!
//! # Register map (*BCM2835 ARM Peripherals* §6.1, Table 6-1)
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00`–`0x14` | `GPFSEL0`–`5` | ten 3-bit function fields a register (54 pins) |
//! | `0x1c`, `0x20` | `GPSET0`/`1` | write 1 to set the output latch (write-only, read 0) |
//! | `0x28`, `0x2c` | `GPCLR0`/`1` | write 1 to clear it |
//! | `0x34`, `0x38` | `GPLEV0`/`1` | the pins' levels (read-only, errata p96) |
//! | `0x40`, `0x44` | `GPEDS0`/`1` | event detected; write 1 to clear |
//! | `0x4c`, `0x50` | `GPREN0`/`1` | rising edge detect enable |
//! | `0x58`, `0x5c` | `GPFEN0`/`1` | falling edge detect enable |
//! | `0x64`, `0x68` | `GPHEN0`/`1` | high level detect enable |
//! | `0x70`, `0x74` | `GPLEN0`/`1` | low level detect enable |
//! | `0x7c`, `0x80` | `GPAREN0`/`1` | "asynchronous" rising edge detect enable |
//! | `0x88`, `0x8c` | `GPAFEN0`/`1` | "asynchronous" falling edge detect enable |
//! | `0x94` | `GPPUD` | the pull control signal |
//! | `0x98`, `0x9c` | `GPPUDCLK0`/`1` | the pull clocks |
//! | `0xb0` | test | stored |
//!
//! The block is at bus address `0x7e200000` (ARM `0x20200000`); its registers
//! end at `0xb4` and the block answers the whole 4 KiB page, as a `mmap` of
//! `/dev/gpiomem` sees it. Past the test register, every word reads
//! [`UNIMPLEMENTED`], `0x6770696f` — the block's name, "gpio", in ASCII — and
//! ignores writes: that is what the part answers there, and user-space GPIO
//! libraries read the BCM2711's pull registers (`0xe4`–`0xf0`) and compare
//! against it to tell a BCM2711 from its predecessors. Learnt from the
//! hardware's observed behaviour, which the Raspberry Pi community documents;
//! a bus fault there kills SeedSigner's button handling at start-up. The
//! reserved gaps inside the documented map read zero. 32-bit accesses only
//! (§6.1: "All accesses are assumed to be 32-bit"). Bits for pins past 53 read
//! zero and ignore writes.
//!
//! # Pins and levels
//!
//! Every pin is a wire both ways: `in0`–`in53` are what the board drives
//! (a button, a chip's interrupt line), and `out0`–`out53` are what the pin
//! drives. The level of a pin — what `GPLEV` reads, and what edge and level
//! detection see — is:
//!
//! * the output latch, while its function is "output" (`GPFSEL` code `001`):
//!   an output pin reads back what it drives, whatever is wired to `inN`;
//! * otherwise the net on `inN` if something is wired to it;
//! * otherwise its pull: high for a pull-up, low for a pull-down or none.
//!
//! `outN` drives the latch while the pin is an output, and the pin's pull
//! otherwise (high for a pull-up) — the weak level an undriven pad presents
//! to whatever is connected to it. Alternate functions do not drive the
//! pin wires: a peripheral reaches its device over its own bus, and the
//! function select is published through [`Gpio::function`] for a board or a
//! test that wants to know the mux.
//!
//! `GPSET`/`GPCLR` write the latch whatever the function, which is §6.1's
//! "if the pin is subsequently defined as an output then the bit will be set
//! according to the last set/clear operation".
//!
//! # Pulls
//!
//! The pull state cannot be read back (§6.1, `GPPUD`). It changes by the
//! documented sequence: write the control signal to `GPPUD`, then assert the
//! clock for the chosen pins in `GPPUDCLK0`/`1`. The pull is latched on the
//! clock's **rising edge** — a bit going from 0 to 1 — so steps 5 and 6 of
//! the sequence (remove the control signal with the clock still asserted,
//! then remove the clock) leave the new pull in place, as they must. The
//! 150-cycle set-up and hold waits are not enforced. Code `11` is reserved
//! and changes nothing.
//!
//! Out of power-on reset each pin has Table 6-31's pull: the `pulls`
//! property is the pull-up mask (default: pins 0–8, 34–36 and 46–53, the
//! "High" rows); every other pin is pulled down or floating, both of which
//! read low here. "GPIO pull-ups are maintained even in power-down mode", so
//! a warm reset keeps the pulls software last set and resets the registers.
//!
//! # Events and interrupts
//!
//! `GPEDS` bit *n* is set by a rising edge on a pin with `GPREN` or
//! `GPAREN`, a falling edge with `GPFEN` or `GPAFEN`, or — continuously — a
//! high level with `GPHEN` or a low one with `GPLEN`: "If the pin is still
//! high when an attempt is made to clear the status bit in GPEDSn then the
//! status bit will remain set." The synchronous and asynchronous edge
//! detectors are the same thing here, because a wire level change is already
//! a clean edge: there is no glitch for the synchronous sampler to suppress
//! and none so short only the asynchronous one could see it. An output pin's
//! own latch changes are edges like any other, as a pad's are.
//!
//! §6 says there are three interrupt lines: "Each GPIO bank can generate an
//! independent interrupt. The third line generates a single interrupt
//! whenever any bit is set." The banks are the register banks: pins 0–31
//! and 32–53. The interrupt controller lists four GPIO sources
//! (`gpio_int[0..3]`, GPU IRQs 49–52), so the outputs are:
//!
//! | Output | Interrupt controller | High while |
//! | --- | --- | --- |
//! | `irq0` | GPU IRQ 49 | a `GPEDS0` bit (pins 0–31) is set |
//! | `irq1` | GPU IRQ 50 | a `GPEDS1` bit (pins 32–53) is set |
//! | `irq2` | GPU IRQ 51 | any `GPEDS` bit is set |
//! | `irq3` | GPU IRQ 52 | any `GPEDS` bit is set (the document lists the line but gives it no bank; it is driven as a second "any") |
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 6 ("General Purpose
//! I/O (GPIO)"): §6.1 for the registers, §6.2 Table 6-31 for the reset
//! pulls; chapter 7 §7.5 for the interrupt numbers; the public BCM2835
//! datasheet errata (elinux.org), entries p96 and p98. No Linux driver,
//! firmware or emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.gpio";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers: one 4 KiB page, `GPFSEL0`
/// through the test register and then [`UNIMPLEMENTED`].
pub const REGISTER_WINDOW_LEN: u64 = 0x1000;

/// What a word past the documented registers reads: "gpio", little-endian.
pub const UNIMPLEMENTED: u32 = 0x6770_696f;

/// How many pins there are.
pub const PINS: u32 = 54;

/// The interrupt outputs (see the module docs for which pins each covers).
pub const IRQ_PINS: [&str; 4] = ["irq0", "irq1", "irq2", "irq3"];

/// Table 6-31's pull-ups: pins 0–8, 34–36 and 46–53.
pub const DEFAULT_PULL_UPS: u64 = 0x003f_c01c_0000_01ff;

/// Every pin.
const ALL: u64 = (1 << PINS) - 1;

/// The `GPFSEL` code for "output".
pub const FSEL_OUTPUT: u8 = 0b001;

const GPFSEL0: u64 = 0x00;
const GPFSEL5: u64 = 0x14;
const GPSET0: u64 = 0x1c;
const GPCLR0: u64 = 0x28;
const GPLEV0: u64 = 0x34;
const GPEDS0: u64 = 0x40;
const GPREN0: u64 = 0x4c;
const GPFEN0: u64 = 0x58;
const GPHEN0: u64 = 0x64;
const GPLEN0: u64 = 0x70;
const GPAREN0: u64 = 0x7c;
const GPAFEN0: u64 = 0x88;
const GPPUD: u64 = 0x94;
const GPPUDCLK0: u64 = 0x98;
const TEST: u64 = 0xb0;

/// The guest-visible state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    fsel: [u32; 6],
    latch: u64,
    eds: u64,
    ren: u64,
    fen: u64,
    hen: u64,
    len: u64,
    aren: u64,
    afen: u64,
    pud: u32,
    pudclk: u64,
    test: u32,
    /// Pins pulled up; every other pin reads low when undriven.
    pull_up: u64,
    /// The nets on the input pins.
    net: u64,
    /// Which input pins are wired.
    wired: u64,
    /// The levels edge detection last saw.
    last: u64,
}

impl State {
    fn reset(pull_up: u64, net: u64, wired: u64) -> State {
        let mut s = State {
            pull_up: pull_up & ALL,
            net,
            wired,
            ..State::default()
        };
        s.last = s.level();
        s
    }

    fn function(&self, pin: u32) -> u8 {
        ((self.fsel[(pin / 10) as usize] >> ((pin % 10) * 3)) & 7) as u8
    }

    fn outputs(&self) -> u64 {
        (0..PINS)
            .filter(|&p| self.function(p) == FSEL_OUTPUT)
            .fold(0, |m, p| m | (1 << p))
    }

    /// What `GPLEV` reads: see the module docs.
    fn level(&self) -> u64 {
        let out = self.outputs();
        let input = (self.net & self.wired) | (self.pull_up & !self.wired);
        ((self.latch & out) | (input & !out)) & ALL
    }

    /// What the `out` wires drive.
    fn drive_levels(&self) -> u64 {
        let out = self.outputs();
        ((self.latch & out) | (self.pull_up & !out)) & ALL
    }

    /// Fold the current levels into the event detect status.
    fn detect(&mut self) {
        let now = self.level();
        let changed = now ^ self.last;
        let rising = changed & now;
        let falling = changed & !now;
        self.eds |= (rising & (self.ren | self.aren)) | (falling & (self.fen | self.afen));
        self.eds |= (now & self.hen) | (!now & self.len);
        self.eds &= ALL;
        self.last = now;
    }

    fn irqs(&self) -> [bool; 4] {
        let any = self.eds != 0;
        [self.eds as u32 != 0, self.eds >> 32 != 0, any, any]
    }

    fn read(&self, offset: u64) -> u32 {
        let half = |v: u64, bank: u64| (v >> (32 * bank)) as u32;
        match offset {
            GPFSEL0..=GPFSEL5 => self.fsel[(offset / 4) as usize],
            o @ (GPLEV0 | 0x38) => half(self.level(), (o - GPLEV0) / 4),
            o @ (GPEDS0 | 0x44) => half(self.eds, (o - GPEDS0) / 4),
            o @ (GPREN0 | 0x50) => half(self.ren, (o - GPREN0) / 4),
            o @ (GPFEN0 | 0x5c) => half(self.fen, (o - GPFEN0) / 4),
            o @ (GPHEN0 | 0x68) => half(self.hen, (o - GPHEN0) / 4),
            o @ (GPLEN0 | 0x74) => half(self.len, (o - GPLEN0) / 4),
            o @ (GPAREN0 | 0x80) => half(self.aren, (o - GPAREN0) / 4),
            o @ (GPAFEN0 | 0x8c) => half(self.afen, (o - GPAFEN0) / 4),
            GPPUD => self.pud,
            o @ (GPPUDCLK0 | 0x9c) => half(self.pudclk, (o - GPPUDCLK0) / 4),
            TEST => self.test,
            // Past the documented registers the block answers its name.
            o if o > TEST => UNIMPLEMENTED,
            // GPSET and GPCLR are write-only; the gaps are reserved.
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, v: u32) {
        /// The bits of a 64-bit pin mask register `bank` covers.
        fn place(v: u32, bank: u64) -> (u64, u64) {
            let shift = 32 * bank;
            (
                (u64::from(v) << shift) & ALL,
                (0xffff_ffffu64 << shift) & ALL,
            )
        }
        fn store(reg: &mut u64, v: u32, bank: u64) {
            let (bits, mask) = place(v, bank);
            *reg = (*reg & !mask) | bits;
        }
        match offset {
            GPFSEL0..=GPFSEL5 => {
                let mask = if offset == GPFSEL5 {
                    0xfff
                } else {
                    0x3fff_ffff
                };
                self.fsel[(offset / 4) as usize] = v & mask;
            }
            o @ (GPSET0 | 0x20) => self.latch |= place(v, (o - GPSET0) / 4).0,
            o @ (GPCLR0 | 0x2c) => self.latch &= !place(v, (o - GPCLR0) / 4).0,
            o @ (GPEDS0 | 0x44) => self.eds &= !place(v, (o - GPEDS0) / 4).0,
            o @ (GPREN0 | 0x50) => store(&mut self.ren, v, (o - GPREN0) / 4),
            o @ (GPFEN0 | 0x5c) => store(&mut self.fen, v, (o - GPFEN0) / 4),
            o @ (GPHEN0 | 0x68) => store(&mut self.hen, v, (o - GPHEN0) / 4),
            o @ (GPLEN0 | 0x74) => store(&mut self.len, v, (o - GPLEN0) / 4),
            o @ (GPAREN0 | 0x80) => store(&mut self.aren, v, (o - GPAREN0) / 4),
            o @ (GPAFEN0 | 0x8c) => store(&mut self.afen, v, (o - GPAFEN0) / 4),
            GPPUD => self.pud = v & 3,
            o @ (GPPUDCLK0 | 0x9c) => {
                let bank = (o - GPPUDCLK0) / 4;
                let old = self.pudclk;
                store(&mut self.pudclk, v, bank);
                // The pull is latched on the clock's rising edge.
                let clocked = self.pudclk & !old;
                match self.pud {
                    0b01 | 0b00 => self.pull_up &= !clocked,
                    0b10 => self.pull_up |= clocked,
                    // 0b11 is reserved.
                    _ => {}
                }
            }
            TEST => self.test = v,
            // GPLEV is read-only (errata p96); the gaps are reserved.
            _ => {}
        }
        self.detect();
    }
}

struct Registers {
    /// The `pulls` property: the power-on pull-ups.
    pulls: u64,
    state: Mutex<State>,
    irqs: Mutex<[Option<WireSource>; 4]>,
    outs: Mutex<Vec<Option<WireSource>>>,
    /// The output levels and interrupt levels last driven, so a change that
    /// moves nothing drives nothing.
    driven: Mutex<Option<(u64, [bool; 4])>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers")
            .field("pulls", &self.pulls)
            .finish_non_exhaustive()
    }
}

impl Registers {
    /// Drive the interrupt and output pins from the state. Called with no
    /// lock held.
    fn refresh(&self, force: bool) {
        let (levels, irqs) = {
            let s = self.state.lock();
            (s.drive_levels(), s.irqs())
        };
        let (changed, irq_changed) = {
            let mut last = self.driven.lock();
            let r = match *last {
                Some((prev, prev_irq)) if !force => (prev ^ levels, prev_irq != irqs),
                _ => (ALL, true),
            };
            *last = Some((levels, irqs));
            r
        };
        if irq_changed {
            let outs = self.irqs.lock().clone();
            for (out, level) in outs.iter().zip(irqs) {
                if let Some(out) = out {
                    out.set(Level::from_bool(level));
                }
            }
        }
        if changed == 0 {
            return;
        }
        let pins = self.outs.lock().clone();
        for (n, pin) in pins.iter().enumerate() {
            if changed & (1 << n) != 0
                && let Some(out) = pin
            {
                out.set(Level::from_bool(levels & (1 << n) != 0));
            }
        }
    }

    fn drive(&self, pin: u32, high: bool) {
        {
            let mut s = self.state.lock();
            let bit = 1u64 << pin;
            s.wired |= bit;
            if high {
                s.net |= bit;
            } else {
                s.net &= !bit;
            }
            s.detect();
        }
        self.refresh(false);
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        // No register has a read side effect, so a debugger's read is the
        // guest's.
        let v = self.state.lock().read(offset & !3);
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.state.lock().write(offset & !3, v);
        self.refresh(false);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, crate::core::value::Endian::Little)
    }
}

/// One input pin's sink; `line` carries the pin number.
struct InputPin {
    regs: Arc<Registers>,
}

impl fmt::Debug for InputPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("InputPin")
    }
}

impl WireSink for InputPin {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        if line < PINS {
            self.regs.drive(line, level.is_high());
        }
    }
}

/// The BCM2835 GPIO block.
#[derive(Debug)]
pub struct Gpio {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The input sinks handed out, kept alive here: a net holds its sinks
    /// weakly.
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl Gpio {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a property of the wrong kind or one this class
    /// does not know.
    pub fn new(props: &Props) -> Result<Gpio> {
        let mut r = props.reader();
        let pulls = r.or_range("pulls", DEFAULT_PULL_UPS, 0..=ALL)?;
        r.finish()?;
        Ok(Gpio::with_pulls(pulls))
    }

    /// A block whose power-on pull-ups are `pulls`, one bit per pin.
    #[must_use]
    pub fn with_pulls(pulls: u64) -> Gpio {
        let regs = Arc::new(Registers {
            pulls: pulls & ALL,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(pulls, 0, 0)),
            irqs: Mutex::with_rank(LockRank::LEAF, [const { None }; 4]),
            outs: Mutex::with_rank(LockRank::LEAF, alloc::vec![None; PINS as usize]),
            driven: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Gpio {
            regs,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Pin `pin`'s `GPFSEL` code: `0b000` input, `0b001` output, `0b100`
    /// ALT0, `0b101` ALT1, `0b110` ALT2, `0b111` ALT3, `0b011` ALT4,
    /// `0b010` ALT5 (§6.1). Zero for a pin past 53.
    #[must_use]
    pub fn function(&self, pin: u32) -> u8 {
        if pin >= PINS {
            return 0;
        }
        self.regs.state.lock().function(pin)
    }

    /// Pin `pin`'s level, as `GPLEV` reads it.
    #[must_use]
    pub fn level(&self, pin: u32) -> bool {
        pin < PINS && self.regs.state.lock().level() & (1 << pin) != 0
    }

    /// Drive input pin `pin` from outside, as a test or a host would.
    pub fn set_input(&self, pin: u32, high: bool) {
        if pin < PINS {
            self.regs.drive(pin, high);
        }
    }

    /// Which of `irq0`..`irq3` are asserted.
    #[must_use]
    pub fn irqs(&self) -> [bool; 4] {
        self.regs.state.lock().irqs()
    }
}

fn pin_number(port: &str, prefix: &str) -> Option<u32> {
    let n: u32 = port.strip_prefix(prefix)?.parse().ok()?;
    (n < PINS).then_some(n)
}

/// The `bcm2835.gpio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 GPIO: 54 pins, function select, latch, event detection, pulls",
    properties: &[PropertySpec {
        name: "pulls",
        kind: ValueKind::Uint,
        required: false,
        summary: "the power-on pull-ups, one bit per pin (default: Table 6-31's, pins 0-8, 34-36, 46-53)",
    }],
    construct: |props| Ok(Box::new(Gpio::new(props)?)),
};

impl Device for Gpio {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut s = self.regs.state.lock();
            // The pins keep what the machine drives on them. The pulls are
            // kept through anything but a power cycle (§6.1, GPPUD).
            let pulls = if kind.is_power_on() {
                self.regs.pulls
            } else {
                s.pull_up
            };
            *s = State::reset(pulls, s.net, s.wired);
        }
        self.regs.refresh(true);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = pin_number(port, "in")?;
        {
            // A wired pin reads its net, and a fresh net idles low until its
            // driver announces otherwise.
            let mut s = self.regs.state.lock();
            s.wired |= 1 << line;
            s.net &= !(1 << line);
            s.last = s.level();
        }
        let pin = Arc::new(InputPin {
            regs: Arc::clone(&self.regs),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if let Some(n) = IRQ_PINS.iter().position(|p| *p == port) {
            self.regs.irqs.lock()[n] = Some(source);
            return Ok(());
        }
        let Some(n) = pin_number(port, "out") else {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the GPIO block drives `irq0`..`irq3` and `out0`..`out53`"),
            });
        };
        self.regs.outs.lock()[n as usize] = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh(true);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for v in s.fsel {
            w.write_u32(v)?;
        }
        for v in [
            s.latch, s.eds, s.ren, s.fen, s.hen, s.len, s.aren, s.afen, s.pudclk, s.pull_up, s.net,
            s.wired, s.last,
        ] {
            w.write_u64(v)?;
        }
        w.write_u32(s.pud)?;
        w.write_u32(s.test)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::default();
        for v in &mut s.fsel {
            *v = r.read_u32()?;
        }
        for v in [
            &mut s.latch,
            &mut s.eds,
            &mut s.ren,
            &mut s.fen,
            &mut s.hen,
            &mut s.len,
            &mut s.aren,
            &mut s.afen,
            &mut s.pudclk,
            &mut s.pull_up,
            &mut s.net,
            &mut s.wired,
            &mut s.last,
        ] {
            *v = r.read_u64()? & ALL;
        }
        s.pud = r.read_u32()? & 3;
        s.test = r.read_u32()?;
        *self.regs.state.lock() = s;
        self.regs.refresh(true);
        Ok(())
    }
}

impl Instance for Gpio {}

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
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpio::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut s = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("pulls", ValueKind::Uint).range(0, ALL))
        .region("")
        .region("regs");
    for p in IRQ_PINS {
        s = s.port(p, PortDir::Out);
    }
    for n in 0..PINS {
        s = s
            .port(alloc::format!("in{n}"), PortDir::In)
            .port(alloc::format!("out{n}"), PortDir::Out);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireIdAllocator};

    fn w(g: &Gpio, off: u64, v: u32) {
        g.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(g: &Gpio, off: u64) -> u32 {
        let mut b = [0u8; 4];
        g.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn probe(g: &Gpio, port: &str) -> Arc<Probe> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        g.connect(port, WireSource::new(wire, id)).unwrap();
        g.announce(port);
        probe
    }

    fn up(p: &Probe) -> bool {
        p.level.load(Ordering::Relaxed) != 0
    }

    #[test]
    fn past_the_registers_the_page_reads_the_block_name() {
        let g = Gpio::with_pulls(0);
        let mut word = [0u8; 4];
        for at in [0xb4, 0xe4, 0xf0, 0xffc] {
            g.regs.read(at, &mut word, MemAttrs::DEFAULT).unwrap();
            assert_eq!(u32::from_le_bytes(word), UNIMPLEMENTED, "{at:#x}");
            assert_eq!(&word, b"oipg", "\"gpio\" as a little-endian word");
        }
        g.regs
            .write(0xf0, &[1, 2, 3, 4], MemAttrs::DEFAULT)
            .unwrap();
        g.regs.read(0xf0, &mut word, MemAttrs::DEFAULT).unwrap();
        assert_eq!(
            u32::from_le_bytes(word),
            UNIMPLEMENTED,
            "writes are ignored"
        );
    }

    #[test]
    fn reset_levels_are_table_6_31s_pulls() {
        let g = Gpio::with_pulls(DEFAULT_PULL_UPS);
        assert_eq!(r(&g, GPLEV0), 0x0000_01ff);
        assert_eq!(r(&g, 0x38), 0x003f_c01c);
        for off in [GPFSEL0, 0x04, 0x08, 0x0c, 0x10, GPFSEL5] {
            assert_eq!(r(&g, off), 0, "every pin resets to input");
        }
    }

    #[test]
    fn an_output_pin_drives_and_reads_its_latch() {
        let g = Gpio::with_pulls(0);
        let out = probe(&g, "out47");
        // GPIO 47: FSEL47 is bits 23:21 of GPFSEL4.
        w(&g, GPSET0 + 4, 1 << 15);
        assert!(!g.level(47), "an input ignores the latch");
        w(&g, 0x10, 0b001 << 21);
        assert_eq!(g.function(47), FSEL_OUTPUT);
        assert!(g.level(47), "the last set/clear takes effect");
        assert!(up(&out));
        w(&g, GPCLR0 + 4, 1 << 15);
        assert!(!g.level(47));
        assert!(!up(&out));
        assert_eq!(r(&g, GPSET0), 0, "write-only");
    }

    #[test]
    fn function_codes_decode_as_the_alternate_table() {
        let g = Gpio::with_pulls(0);
        w(&g, 0x04, 0b100 << 12 | 0b100 << 15); // GPIO 14/15: ALT0 (TXD0/RXD0)
        assert_eq!(g.function(14), 0b100);
        assert_eq!(g.function(15), 0b100);
        assert_eq!(g.function(16), 0);
        w(&g, GPFSEL5, u32::MAX);
        assert_eq!(r(&g, GPFSEL5), 0xfff, "only pins 50-53 exist");
    }

    #[test]
    fn edges_latch_in_eds_and_raise_the_bank_and_shared_lines() {
        let g = Gpio::with_pulls(0);
        let irqs: Vec<_> = IRQ_PINS.iter().map(|p| probe(&g, p)).collect();
        w(&g, GPFEN0, 1 << 17);
        g.set_input(17, true);
        assert_eq!(r(&g, GPEDS0), 0, "a rising edge, falling enabled");
        g.set_input(17, false);
        assert_eq!(r(&g, GPEDS0), 1 << 17);
        assert!(up(&irqs[0]) && !up(&irqs[1]) && up(&irqs[2]) && up(&irqs[3]));
        w(&g, GPEDS0, 1 << 17);
        assert_eq!(r(&g, GPEDS0), 0);
        assert!(!up(&irqs[0]) && !up(&irqs[2]));

        w(&g, GPAREN0 + 4, 1 << 8); // pin 40, asynchronous rising
        g.set_input(40, true);
        assert_eq!(r(&g, GPEDS0 + 4), 1 << 8);
        assert!(!up(&irqs[0]) && up(&irqs[1]) && up(&irqs[3]));
    }

    #[test]
    fn a_level_detect_survives_clearing_while_the_level_holds() {
        let g = Gpio::with_pulls(0);
        w(&g, GPLEN0, 1 << 5);
        assert_eq!(r(&g, GPEDS0), 1 << 5, "the pin is low now");
        w(&g, GPEDS0, 1 << 5);
        assert_eq!(r(&g, GPEDS0), 1 << 5, "and still low");
        g.set_input(5, true);
        w(&g, GPEDS0, 1 << 5);
        assert_eq!(r(&g, GPEDS0), 0);
    }

    #[test]
    fn the_pull_sequence_latches_on_the_clock_edge() {
        let g = Gpio::with_pulls(0);
        w(&g, GPPUD, 0b10);
        w(&g, GPPUDCLK0, 1 << 4);
        assert!(g.level(4), "pulled up");
        w(&g, GPPUD, 0); // step 5, the clock still asserted
        assert!(g.level(4), "no new edge, no change");
        w(&g, GPPUDCLK0, 0);
        assert!(g.level(4));
        w(&g, GPPUD, 0b01);
        w(&g, GPPUDCLK0, 1 << 4);
        assert!(!g.level(4), "pulled down");
        // A warm reset keeps the pull; a power-on restores the table's.
        w(&g, GPPUD, 0b10);
        w(&g, GPPUDCLK0, 0);
        w(&g, GPPUDCLK0, 1 << 4);
        g.reset(ResetKind::Warm);
        assert!(g.level(4));
        g.reset(ResetKind::Cold);
        assert!(!g.level(4));
    }

    #[test]
    fn a_wired_input_reads_its_net_not_its_pull() {
        let g = Gpio::with_pulls(1 << 2);
        let pin = g.sink("in2", &[]).unwrap();
        assert!(!g.level(2), "a fresh net idles low");
        pin.sink.set_level(WireId(0), pin.line, Level::High);
        assert!(g.level(2));
    }

    #[test]
    fn a_debug_write_is_refused() {
        let g = Gpio::with_pulls(0);
        assert!(
            g.regs
                .write(GPFSEL0, &[1, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(r(&g, GPFSEL0), 0);
    }

    #[test]
    fn state_round_trips() {
        let save = |d: &Gpio| {
            let mut shape = MachineShape::new();
            shape.add_device("g", CLASS_NAME).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut c = wr.chunk("g", CLASS_NAME, STATE_VERSION).unwrap();
                d.save(&mut c).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let g = Gpio::with_pulls(DEFAULT_PULL_UPS);
        w(&g, 0x08, 0b001 << 15); // GPIO 25 output
        w(&g, GPSET0, 1 << 25);
        w(&g, GPREN0, 1 << 3);
        w(&g, GPHEN0 + 4, 1);
        g.set_input(3, true);
        let bytes = save(&g);
        let other = Gpio::with_pulls(DEFAULT_PULL_UPS);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("g", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&other), bytes);
        assert_eq!(r(&other, GPLEV0), r(&g, GPLEV0));
        assert_eq!(r(&other, GPEDS0), r(&g, GPEDS0));
        assert_eq!(other.irqs(), g.irqs());
    }
}
