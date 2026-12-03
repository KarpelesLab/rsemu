//! The RP2350 subsystem reset controller (`RESETS`, datasheet §7.5).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x0` | `RESET` | one bit per peripheral; set holds it in reset. Resets to all ones |
//! | `0x4` | `WDSEL` | which peripherals a watchdog event resets |
//! | `0x8` | `RESET_DONE` | read-only: the peripheral has come out of reset |
//!
//! A peripheral leaves reset in the cycle its bit clears, so `RESET_DONE` is
//! the complement of `RESET`. The boot ROM and the SDK's `unreset_block_wait`
//! both clear bits through the CLR alias and spin until the same bits read
//! back set in `RESET_DONE`.
//!
//! # The reset lines
//!
//! Each bit of `RESET` is a level output pin, **named after its field in the
//! register, lower-cased** ([`NAMES`]): `adc` (bit 0), `busctrl`, `dma`,
//! `hstx`, `i2c0`, `i2c1`, `io_bank0`, `io_qspi`, `jtag`, `pads_bank0`,
//! `pads_qspi`, `pio0`, `pio1`, `pio2`, `pll_sys`, `pll_usb`, `pwm`,
//! `sha256`, `spi0`, `spi1`, `syscfg`, `sysinfo`, `tbman`, `timer0`,
//! `timer1`, `trng`, `uart0`, `uart1`, `usbctrl` (bit 28). High means the
//! block is held in reset. A board wires each to the `reset` input of the
//! block it names ([`resetin`](super::resetin) is that end, and says what a
//! held block does):
//!
//! ```text
//! wire resets.uart0 -> uart0.reset
//! wire resets.io_bank0 -> io_bank0.reset
//! ```
//!
//! A pin moves on every change of its bit — a plain write or one through the
//! XOR, SET or CLR alias — and is driven **after** this block's own critical
//! section, in ascending bit order, so a sink may take its device lock. At
//! power-on and after any reset of this block every line is high: `RESET`
//! resets to all ones. A pin nothing is wired to costs nothing, which is
//! what `hstx`, `jtag` and `usbctrl` are on a machine that models none of
//! the three.
//!
//! The pins are **not** driven from `load`: a restored machine delivers
//! every wire's level again once all its devices are back, and driving them
//! earlier would reset a neighbour half-way through its own restore.
//!
//! # The watchdog, and the power-on state machine
//!
//! Two pulsed inputs ([`Strobed`]), for the reset tree
//! [`rp.psm`](super::psm) describes:
//!
//! | | |
//! | --- | --- |
//! | `watchdog` | the watchdog fired: every bit set in `WDSEL` is set in `RESET`, so those blocks are reset and stay held until software releases them — under processors that keep running, unless the state machine restarts those too. `WDSEL` itself is unchanged |
//! | `restart` | the state machine's `RESETS` stage restarted: the block returns to its reset state, `RESET` all ones and `WDSEL` zero (§7.5.2: "If you reset the power-on state machine, the entire reset controller will reset, which includes every component") |
//!
//! ```text
//! wire watchdog.reset -> resets.watchdog
//! wire psm.resets     -> resets.restart
//! ```
//!
//! # Non-secure code
//!
//! "The reset controls for a given peripheral in the RESETS block are
//! Non-secure-accessible if and only if the peripheral itself is
//! Non-secure-accessible" (§10.6.2.2). [`rp.accessctrl`](super::sysctl),
//! given `resets = resets`, says which bits that is for a Non-secure,
//! privileged access and for an unprivileged one ([`NsAccess`], the
//! [`RESETS_NS`] export); to Non-secure code the other bits read zero and
//! ignore writes, in all three registers and every alias. Without that the
//! block is unfiltered. Whether Non-secure code reaches the block at all is
//! its own bus access register's business.
//!
//! # Not modelled
//!
//! * `RESET_DONE` has no delay: it is the complement of `RESET` in the same
//!   access.
//!
//! Sources: the RP2350 datasheet §7.5; pico-sdk `hardware/regs/resets.h`
//! (BSD-3-Clause) for the masks and the bit order. No emulator source of any
//! licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "rp.resets";
const STATE_VERSION: u32 = 1;

const RESET: u64 = 0x0;
const WDSEL: u64 = 0x4;
const RESET_DONE: u64 = 0x8;

/// How many reset lines there are: one per bit of `RESET`.
pub const LINES: usize = 29;

/// The reset lines in bit order, ADC (0) to USBCTRL (28): the name of each
/// one's output pin, which is its `RESETS_RESET_*` field name in lower case.
pub const NAMES: [&str; LINES] = [
    "adc",
    "busctrl",
    "dma",
    "hstx",
    "i2c0",
    "i2c1",
    "io_bank0",
    "io_qspi",
    "jtag",
    "pads_bank0",
    "pads_qspi",
    "pio0",
    "pio1",
    "pio2",
    "pll_sys",
    "pll_usb",
    "pwm",
    "sha256",
    "spi0",
    "spi1",
    "syscfg",
    "sysinfo",
    "tbman",
    "timer0",
    "timer1",
    "trng",
    "uart0",
    "uart1",
    "usbctrl",
];

/// The implemented bits: `RESETS_RESET_BITS`, ADC (0) to USBCTRL (28).
const MASK: u32 = (1 << LINES) - 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    reset: u32,
    wdsel: u32,
}

impl State {
    const POWER_ON: State = State {
        reset: MASK,
        wdsel: 0,
    };
}

/// The export an `rp.resets` publishes its [`NsAccess`] under.
pub const RESETS_NS: ExportId = ExportId(0x5220);

/// Which `RESET` bits Non-secure code reaches: what `rp.accessctrl` keeps
/// in line with its bus access registers. Derived state, never saved.
#[derive(Debug)]
pub struct NsAccess {
    /// For a Non-secure privileged access, then an unprivileged one.
    bits: [AtomicU32; 2],
}

impl NsAccess {
    fn open() -> NsAccess {
        NsAccess {
            bits: [AtomicU32::new(MASK), AtomicU32::new(MASK)],
        }
    }

    /// Let Non-secure privileged code reach the bits in `privileged`, and
    /// unprivileged code those in `unprivileged`.
    pub fn set(&self, privileged: u32, unprivileged: u32) {
        self.bits[0].store(privileged & MASK, Ordering::Relaxed);
        self.bits[1].store(unprivileged & MASK, Ordering::Relaxed);
    }

    /// The bits an access with `attrs` reaches.
    fn visible(&self, attrs: MemAttrs) -> u32 {
        if attrs.secure {
            MASK
        } else {
            self.bits[usize::from(!attrs.privileged)].load(Ordering::Relaxed)
        }
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    /// What Non-secure code reaches.
    ns: Arc<NsAccess>,
    /// The per-bit output pins.
    outs: Mutex<[Option<WireSource>; LINES]>,
    /// The `restart` and `watchdog` inputs.
    strobes: Strobes,
}

/// The input the watchdog's `reset` output drives.
pub const WATCHDOG_PIN: &str = "watchdog";

const STROBE_RESTART: u32 = 0;
const STROBE_WATCHDOG: u32 = 1;

impl Strobed for Registers {
    fn strobe(&self, which: u32) {
        let moved = {
            let mut state = self.state.lock();
            let old = state.reset;
            match which {
                STROBE_RESTART => *state = State::POWER_ON,
                STROBE_WATCHDOG => state.reset |= state.wdsel,
                _ => {}
            }
            old ^ state.reset
        };
        // Outward, after the critical section.
        self.publish(moved);
    }
}

impl Registers {
    /// Drive the lines in `which` to what `RESET` says. Called with **no
    /// lock held**: a sink resets its block, which takes that block's lock.
    fn publish(&self, which: u32) {
        if which == 0 {
            return;
        }
        let reset = self.state.lock().reset;
        let outs = self.outs.lock().clone();
        for (bit, out) in outs.iter().enumerate() {
            if which & (1 << bit) != 0
                && let Some(out) = out
            {
                out.set(Level::from_bool(reset & (1 << bit) != 0));
            }
        }
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let state = *self.state.lock();
        let visible = self.ns.visible(attrs);
        Ok(visible
            & match offset {
                RESET => state.reset,
                WDSEL => state.wdsel,
                RESET_DONE => !state.reset & MASK,
                _ => 0,
            })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        let visible = self.ns.visible(attrs);
        let moved = {
            let mut state = self.state.lock();
            let put = |old: u32| (op.apply(old, wdata) & MASK & visible) | (old & !visible);
            match offset {
                RESET => {
                    let old = state.reset;
                    state.reset = put(old);
                    old ^ state.reset
                }
                WDSEL => {
                    state.wdsel = put(state.wdsel);
                    0
                }
                _ => 0,
            }
        };
        // Outward, after the critical section.
        self.publish(moved);
        Ok(())
    }
}

/// The RP2350 reset controller.
#[derive(Debug)]
pub struct Resets {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Resets {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<Resets> {
        props.reader().finish()?;
        Ok(Resets::default())
    }
}

impl Default for Resets {
    fn default() -> Resets {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            ns: Arc::new(NsAccess::open()),
            outs: Mutex::with_rank(LockRank::WIRE, [const { None }; LINES]),
            strobes: Strobes::new(),
        });
        let region = Arc::new(Region::io(
            "resets",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Resets { regs, region }
    }
}

impl Device for Resets {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Every kind: the block is on the switched core. Every line goes
        // high, so every wired block is reset with it.
        *self.regs.state.lock() = State::POWER_ON;
        self.regs.publish(MASK);
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let which = match port {
            RESTART_PIN => STROBE_RESTART,
            WATCHDOG_PIN => STROBE_WATCHDOG,
            _ => return None,
        };
        Some(self.regs.strobes.sink(&self.regs, which, sources))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.reset)?;
        w.write_u32(state.wdsel)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            reset: r.read_u32()? & MASK,
            wdsel: r.read_u32()? & MASK,
        };
        *self.regs.state.lock() = state;
        // The pins are not driven here: see the module documentation.
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == RESETS_NS).then(|| Export::Opaque(Arc::clone(&self.regs.ns) as _))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(bit) = NAMES.iter().position(|n| *n == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!(
                    "the reset controller drives one line per RESET bit: {}",
                    NAMES.join(", ")
                ),
            });
        };
        self.regs.outs.lock()[bit] = Some(source);
        self.regs.publish(1 << bit);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if let Some(bit) = NAMES.iter().position(|n| *n == port) {
            self.regs.publish(1 << bit);
        }
    }
}

impl Instance for Resets {}

/// The `rp.resets` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 subsystem reset controller: RESET, WDSEL, a RESET_DONE that follows, and a \
              reset line per bit",
    properties: &[],
    construct: |props| Ok(Box::new(Resets::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Resets::new(props)?)))
}

/// What the validator should know about `rp.resets`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(RESTART_PIN, PortDir::In)
        .port(WATCHDOG_PIN, PortDir::In);
    for name in NAMES {
        schema = schema.port(name, PortDir::Out);
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    fn read(dev: &Resets, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    #[test]
    fn reset_done_follows_a_release_through_the_clr_alias() {
        let dev = Resets::default();
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, RESET_DONE), 0);
        // What the boot ROM does for TRNG, SHA256 and SYSINFO: 0x40023000.
        let ops = Aliased(Arc::clone(&dev.regs));
        ops.write(0x3000, &0x0222_0000u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RESET_DONE), 0x0222_0000);
        ops.write(0x2000, &0x0020_0000u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RESET_DONE), 0x0202_0000);
        // RESET_DONE is read-only, and bits 29-31 do not exist.
        ops.write(RESET_DONE, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
        ops.write(RESET, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, RESET_DONE), 0);
    }

    #[test]
    fn the_watchdog_asserts_what_wdsel_names_and_a_restart_asserts_everything() {
        use crate::dev::rp2::resetin::testkit::strobe;

        let dev = Resets::default();
        let (_w1, pwm) = watch(&dev, "pwm");
        let (_w2, uart0) = watch(&dev, "uart0");
        let ops = Aliased(Arc::clone(&dev.regs));
        // Everything released, as `runtime_init` leaves it.
        ops.write(RESET, &0u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert!(!pwm.is_high() && !uart0.is_high());

        // Nothing selected: a watchdog event resets no peripheral.
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, RESET), 0);

        // PWM (bit 16) selected: it is reset and held; UART0 carries on.
        ops.write(WDSEL, &(1u32 << 16).to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, RESET), 1 << 16);
        assert!(pwm.is_high() && !uart0.is_high());
        assert_eq!(read(&dev, WDSEL), 1 << 16, "the selection is not consumed");

        // The power-on state machine's RESETS stage: the whole block.
        strobe(&dev, RESTART_PIN);
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, WDSEL), 0);
        assert!(pwm.is_high() && uart0.is_high());
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Resets::default();
        saved
            .regs
            .write_reg(RESET, 0x0123_4567, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        saved
            .regs
            .write_reg(WDSEL, 0x0000_ffff, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        let restored = Resets::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        // One lock at a time: both are DEVICE rank.
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let dev = Resets::default();
        dev.regs
            .write_reg(RESET, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
    }

    #[test]
    fn the_names_are_the_headers_bit_order() {
        // `RESETS_RESET_*_LSB` in pico-sdk's `resets.h`.
        for (name, bit) in [
            ("adc", 0),
            ("busctrl", 1),
            ("dma", 2),
            ("hstx", 3),
            ("i2c0", 4),
            ("io_bank0", 6),
            ("jtag", 8),
            ("pads_bank0", 9),
            ("pio0", 11),
            ("pll_sys", 14),
            ("pwm", 16),
            ("sha256", 17),
            ("spi0", 18),
            ("syscfg", 20),
            ("sysinfo", 21),
            ("tbman", 22),
            ("timer0", 23),
            ("trng", 25),
            ("uart0", 26),
            ("usbctrl", 28),
        ] {
            assert_eq!(NAMES[bit], name);
        }
        assert_eq!(MASK, 0x1fff_ffff);
    }

    #[test]
    fn a_line_follows_its_bit_through_every_alias_and_a_reset() {
        let dev = Resets::default();
        let (_w0, uart1) = watch(&dev, "uart1");
        let (_w1, adc) = watch(&dev, "adc");
        assert!(uart1.is_high(), "every line starts asserted");
        assert!(adc.is_high());

        let ops = Aliased(Arc::clone(&dev.regs));
        let w = |offset: u64, value: u32| {
            ops.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };
        w(0x3000, 1 << 27); // CLR
        assert!(!uart1.is_high());
        assert!(adc.is_high(), "and no other line moved");
        w(0x2000, 1 << 27); // SET
        assert!(uart1.is_high());
        assert_eq!(uart1.rises(), 2);
        w(0x1000, (1 << 27) | 1); // XOR
        assert!(!uart1.is_high());
        assert!(!adc.is_high());
        w(RESET, 1); // a plain write
        assert!(adc.is_high());
        w(WDSEL, MASK);
        assert!(!uart1.is_high(), "WDSEL is storage");

        Device::reset(&dev, ResetKind::Warm);
        assert!(uart1.is_high(), "RESET resets to all ones");
        assert_eq!(uart1.rises(), 3);
    }

    #[test]
    fn a_load_does_not_drive_the_lines() {
        let saved = Resets::default();
        saved
            .regs
            .write_reg(RESET, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        let restored = Resets::default();
        let (_wire, line) = watch(&restored, "dma");
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(read(&restored, RESET), 0);
        assert!(line.is_high(), "the machine redelivers the wires");
        // Which is an announce of each source.
        restored.announce("dma");
        assert!(!line.is_high());
    }
}
