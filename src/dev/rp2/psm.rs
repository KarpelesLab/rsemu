//! The RP2350 power-on state machine (`PSM`, datasheet §7.4): the sequencer
//! of the *system* resets, and the root of the reset tree a watchdog event
//! walks.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x0` | `FRCE_ON` | storage: "a development feature that does nothing in production devices" (§7.4.2) |
//! | `0x4` | `FRCE_OFF` | force a stage into reset |
//! | `0x8` | `WDSEL` | which stages a watchdog event restarts |
//! | `0xc` | `DONE` | every stage that is not forced off |
//!
//! One bit per stage, in sequence order: `PROC_COLD` (0), `OTP`, `ROSC`,
//! `XOSC`, `RESETS`, `CLOCKS`, `PSM_READY`, `BUSFABRIC`, `ROM`, `BOOTRAM`,
//! `SRAM0`…`SRAM9`, `XIP`, `SIO`, `ACCESSCTRL`, `PROC0`, `PROC1` (24).
//!
//! # The reset tree
//!
//! The chip has three reset controllers, each with a `WDSEL` (§7.1: "The
//! watchdog can be programmed to trigger any of the above categories"), and
//! the machine file draws the tree between them as wires:
//!
//! ```text
//! wire watchdog.reset     -> psm.watchdog       # the watchdog fired
//! wire watchdog.reset     -> resets.watchdog
//! wire psm.chip-watchdog  -> powman.watchdog    # … and PSM.WDSEL reaches CLOCKS or earlier
//! wire powman.chip-reset  -> psm.chip-reset     # a chip-level reset
//! wire powman.chip-reset  -> watchdog.chip-reset
//! wire psm.rosc    -> rosc.restart              # one line per stage
//! wire psm.clocks  -> clocks.restart
//! wire psm.resets  -> resets.restart            # which asserts every RESETS line
//! wire psm.proc0   -> cpu0.reset
//! wire psm.proc1   -> cpu1.reset
//! wire psm.proc1-off -> cpu1.hold
//! ```
//!
//! Every stage is an output of that name (lower case), **pulsed** when the
//! stage restarts: the sequencer asserts a stage's reset and releases it
//! itself once the stage reports `rst_done`, so no software ever runs
//! between the two edges and the far end is an edge input
//! ([`resetin::Strobed`]). Three things restart stages:
//!
//! * **The watchdog** (`watchdog` input): exactly the stages `WDSEL` names.
//!   Bit by bit, not "from the earliest selected stage on": pico-sdk's
//!   `watchdog_enable` selects everything *but* `ROSC` and `XOSC` so that
//!   the oscillators run on through the reboot, which a cascade from
//!   `PROC_COLD` would make meaningless. A stage that is not selected keeps
//!   its registers — with `WDSEL = SIO` alone the clocks, the reset
//!   controller's peripherals and the processors carry on and only the SIO
//!   comes back blank. If the selection includes `CLOCKS` or an earlier
//!   stage, `chip-watchdog` is pulsed first: POWMAN's own `WDSEL` only
//!   counts for such an event (`POWMAN.WDSEL`'s description).
//! * **`FRCE_OFF`**: a bit going from 0 to 1 pulses its stage. The stage is
//!   then reported not `DONE` until the bit is cleared. For the two
//!   processors the level is also an output, `proc0-off` and `proc1-off`,
//!   for a core's `hold` input: the boot ROM takes core 1 out of the way
//!   with `FRCE_OFF.PROC1` while it sets up secure boot, and again as it
//!   enters its USB bootloader (`varm_boot_path.c`, `varm_nsboot.c`).
//! * **A chip-level reset** (`chip-reset` input): every stage, and the
//!   registers here return to zero — `WDSEL` included (§7.3.1: "All
//!   chip-level reset sources … also reset the Power-on State Machine").
//!
//! # `WDSEL` survives the restart it selects
//!
//! It is the register that says what a watchdog event restarts, so that
//! restart cannot be what clears it, and the boot ROM reads it back *after*
//! a watchdog reset to learn how deep the reset went: `varm_boot_path.c`
//! will not start its USB bootloader with `WATCHDOG.REASON` set unless
//! `WDSEL` still names `ROSC` or an earlier stage, and reboots through its
//! own `reboot` — which writes `WDSEL = ~PROC_COLD` — to get there. Only a
//! chip-level reset or a power-on clears it. `FRCE_ON` and `FRCE_OFF` are
//! not touched by a watchdog restart either.
//!
//! # A whole-machine reset
//!
//! [`Device::reset`] is the machine being reset from outside — power-on, or
//! an embedder's warm reset, which reaches every device by itself. No stage
//! line is pulsed for it. `WDSEL` survives a warm one, as above.
//!
//! # Not modelled
//!
//! * A stage forced off is restarted once, not held: its block answers the
//!   bus while `FRCE_OFF` names it. Only the processors have a level
//!   (`procN-off`).
//! * The sequence takes no time: `DONE` never reads a stage as still coming
//!   up, and a restarted processor is at its reset vector by its next
//!   instruction.
//! * `PROC_COLD`, `PSM_READY`, `BUSFABRIC`, `ROM` and the `SRAM` stages have
//!   outputs with nothing for a board to wire them to: the debug logic is
//!   not modelled, and memory keeps its contents through a reset.
//!
//! Sources: the RP2350 datasheet §7.1–§7.4 and §6.4 (`POWMAN.WDSEL`);
//! pico-sdk `hardware/regs/psm.h` and `hardware_watchdog/watchdog.c`
//! (BSD-3-Clause); pico-bootrom-rp2350 (BSD-3-Clause) for what the ROM
//! writes and reads back. No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, Strobed, Strobes};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "rp.psm";
// 3: its own module; the chunk is the three registers and nothing else.
const STATE_VERSION: u32 = 3;

const FRCE_ON: u64 = 0x0;
const FRCE_OFF: u64 = 0x4;
const WDSEL: u64 = 0x8;
const DONE: u64 = 0xc;

/// How many stages the sequencer has.
pub const STAGES: usize = 25;
/// `PSM_FRCE_ON_BITS`: `PROC_COLD` (0) to `PROC1` (24).
const MASK: u32 = (1 << STAGES) - 1;
/// `CLOCKS` and every stage before it: a watchdog event that restarts one of
/// these is one POWMAN listens to.
const CLOCKS_OR_EARLIER: u32 = 0x3f;
const PROC0: usize = 23;
const PROC1: usize = 24;

/// The stage outputs, by bit.
pub const NAMES: [&str; STAGES] = [
    "proc_cold",
    "otp",
    "rosc",
    "xosc",
    "resets",
    "clocks",
    "psm_ready",
    "busfabric",
    "rom",
    "bootram",
    "sram0",
    "sram1",
    "sram2",
    "sram3",
    "sram4",
    "sram5",
    "sram6",
    "sram7",
    "sram8",
    "sram9",
    "xip",
    "sio",
    "accessctrl",
    "proc0",
    "proc1",
];

/// The level outputs: `FRCE_OFF.PROC0` and `FRCE_OFF.PROC1`.
pub const HOLD_NAMES: [&str; 2] = ["proc0-off", "proc1-off"];
/// The output pulsed when a watchdog event restarts `CLOCKS` or earlier.
pub const CHIP_WATCHDOG_PIN: &str = "chip-watchdog";
/// The input the watchdog's `reset` output drives.
pub const WATCHDOG_PIN: &str = "watchdog";
/// The input a chip-level reset arrives on.
pub const CHIP_RESET_PIN: &str = "chip-reset";

const STROBE_WATCHDOG: u32 = 0;
const STROBE_CHIP_RESET: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    frce_on: u32,
    frce_off: u32,
    wdsel: u32,
}

#[derive(Debug, Default)]
struct Outs {
    stages: [Option<WireSource>; STAGES],
    holds: [Option<WireSource>; 2],
    chip_watchdog: Option<WireSource>,
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    outs: Mutex<Outs>,
    strobes: Strobes,
}

impl Registers {
    /// Pulse the stage lines in `which`, in sequence order. Called with **no
    /// lock held**: a sink restarts its block, which takes that block's lock.
    fn restart(&self, which: u32) {
        if which == 0 {
            return;
        }
        let stages = self.outs.lock().stages.clone();
        for (bit, out) in stages.iter().enumerate() {
            if which & (1 << bit) != 0
                && let Some(out) = out
            {
                resetin::pulse(out);
            }
        }
    }

    /// Drive the two processor hold lines to what `FRCE_OFF` says. Called
    /// with **no lock held**.
    fn publish_holds(&self) {
        let frce_off = self.state.lock().frce_off;
        let holds = self.outs.lock().holds.clone();
        for (out, bit) in holds.iter().zip([PROC0, PROC1]) {
            if let Some(out) = out {
                out.set(Level::from_bool(frce_off & (1 << bit) != 0));
            }
        }
    }
}

impl Strobed for Registers {
    fn strobe(&self, which: u32) {
        match which {
            STROBE_WATCHDOG => {
                let selected = self.state.lock().wdsel;
                if selected & CLOCKS_OR_EARLIER != 0 {
                    // First: a chip-level reset it leads to comes back in
                    // through `chip-reset` and restarts everything, and the
                    // stages selected here are then restarted over that.
                    let out = self.outs.lock().chip_watchdog.clone();
                    if let Some(out) = out {
                        resetin::pulse(&out);
                    }
                }
                self.restart(selected);
            }
            STROBE_CHIP_RESET => {
                *self.state.lock() = State::default();
                self.publish_holds();
                self.restart(MASK);
            }
            _ => {}
        }
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let state = *self.state.lock();
        Ok(match offset {
            FRCE_ON => state.frce_on,
            FRCE_OFF => state.frce_off,
            WDSEL => state.wdsel,
            DONE => MASK & !state.frce_off,
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        let forced = {
            let mut state = self.state.lock();
            match offset {
                FRCE_ON => {
                    state.frce_on = op.apply(state.frce_on, wdata) & MASK;
                    None
                }
                FRCE_OFF => {
                    let old = state.frce_off;
                    state.frce_off = op.apply(old, wdata) & MASK;
                    Some(state.frce_off & !old)
                }
                WDSEL => {
                    state.wdsel = op.apply(state.wdsel, wdata) & MASK;
                    None
                }
                _ => None,
            }
        };
        // Outward, after the critical section — and never for a debugger,
        // whose write must not reset anything.
        if let Some(rising) = forced
            && !attrs.debug
        {
            // The hold first, so that a processor forced off is held from
            // the edge that resets it.
            self.publish_holds();
            self.restart(rising);
        }
        Ok(())
    }
}

/// The RP2350 power-on state machine.
#[derive(Debug)]
pub struct Psm {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Psm {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Psm> {
        props.reader().finish()?;
        Ok(Psm::default())
    }
}

impl Default for Psm {
    fn default() -> Psm {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            outs: Mutex::with_rank(LockRank::WIRE, Outs::default()),
            strobes: Strobes::new(),
        });
        let region = Arc::new(Region::io(
            "psm",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Psm { regs, region }
    }
}

impl Device for Psm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            // The selection outlives a reset it could have selected (module
            // docs); only the supply coming up clears it.
            let wdsel = state.wdsel;
            *state = State::default();
            if !kind.is_power_on() {
                state.wdsel = wdsel;
            }
        }
        self.regs.publish_holds();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.frce_on)?;
        w.write_u32(state.frce_off)?;
        w.write_u32(state.wdsel)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            frce_on: r.read_u32()? & MASK,
            frce_off: r.read_u32()? & MASK,
            wdsel: r.read_u32()? & MASK,
        };
        *self.regs.state.lock() = state;
        // The pins are not driven here: a restored machine delivers every
        // wire's level once all devices are back (`announce`).
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        {
            let mut outs = self.regs.outs.lock();
            if let Some(bit) = NAMES.iter().position(|n| *n == port) {
                outs.stages[bit] = Some(source);
            } else if let Some(n) = HOLD_NAMES.iter().position(|n| *n == port) {
                outs.holds[n] = Some(source);
            } else if port == CHIP_WATCHDOG_PIN {
                outs.chip_watchdog = Some(source);
            } else {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "the power-on state machine drives one line per stage ({}), \
                         `{}`, `{}` and `{CHIP_WATCHDOG_PIN}`",
                        NAMES.join(", "),
                        HOLD_NAMES[0],
                        HOLD_NAMES[1],
                    ),
                });
            }
        }
        self.announce(port);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let which = match port {
            WATCHDOG_PIN => STROBE_WATCHDOG,
            CHIP_RESET_PIN => STROBE_CHIP_RESET,
            _ => return None,
        };
        Some(self.regs.strobes.sink(&self.regs, which, sources))
    }

    fn announce(&self, port: &str) {
        if HOLD_NAMES.contains(&port) {
            self.regs.publish_holds();
            return;
        }
        // A pulse line idles low.
        let out = {
            let outs = self.regs.outs.lock();
            match NAMES.iter().position(|n| *n == port) {
                Some(bit) => outs.stages[bit].clone(),
                None if port == CHIP_WATCHDOG_PIN => outs.chip_watchdog.clone(),
                None => None,
            }
        };
        if let Some(out) = out {
            out.set(Level::Low);
        }
    }
}

impl Instance for Psm {}

/// The `rp.psm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 power-on state machine: FRCE_OFF and WDSEL restart the stages they name \
              through one output each, DONE follows, and a chip-level reset restarts them all",
    properties: &[],
    construct: |props| Ok(Box::new(Psm::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Psm::new(props)?)))
}

/// What the validator should know about `rp.psm`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(WATCHDOG_PIN, PortDir::In)
        .port(CHIP_RESET_PIN, PortDir::In)
        .port(CHIP_WATCHDOG_PIN, PortDir::Out);
    for name in NAMES.iter().chain(&HOLD_NAMES) {
        schema = schema.port(*name, PortDir::Out);
    }
    alloc::vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::core::wire::Wire;
    use crate::dev::rp2::resetin::testkit::strobe;
    use crate::dev::rp2::tickin::probe::{Probe, watch};

    fn read(dev: &Psm, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Psm, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// Wire a probe to output `port`; the wire is kept alive beside it.
    fn probe(dev: &Psm, port: &str, _n: u32) -> (Arc<Probe>, Arc<Wire>) {
        let (wire, probe) = watch(dev, port);
        (probe, wire)
    }

    #[test]
    fn done_reflects_frce_off_as_the_boot_rom_checks_it() {
        let dev = Psm::default();
        assert_eq!(read(&dev, DONE), MASK);
        assert_eq!(read(&dev, WDSEL), 0);
        // The ROM: set PROC1 through the SET alias, require it to read
        // back, clear it through the CLR alias.
        write(&dev, FRCE_OFF + 0x2000, 1 << 24);
        assert_eq!(read(&dev, FRCE_OFF), 1 << 24);
        assert_eq!(read(&dev, DONE), MASK & !(1 << 24));
        write(&dev, FRCE_OFF + 0x3000, 1 << 24);
        assert_eq!(read(&dev, FRCE_OFF), 0);
        assert_eq!(read(&dev, DONE), MASK);
        for offset in [FRCE_ON, FRCE_OFF, WDSEL] {
            write(&dev, offset, u32::MAX);
            assert_eq!(read(&dev, offset), MASK, "{offset:#x}");
        }
        assert_eq!(read(&dev, DONE), 0);
    }

    #[test]
    fn the_watchdog_restarts_exactly_the_stages_wdsel_names() {
        let dev = Psm::default();
        let probes: Vec<_> = NAMES
            .iter()
            .enumerate()
            .map(|(n, name)| probe(&dev, name, n as u32))
            .collect();
        let (chip, _chip_wire) = probe(&dev, CHIP_WATCHDOG_PIN, 99);

        // pico-sdk's `watchdog_enable`: everything but the oscillators.
        let sdk = MASK & !(0b1100);
        write(&dev, WDSEL, sdk);
        assert!(probes.iter().all(|(p, _)| p.rises() == 0), "a write restarts nothing");
        strobe(&dev, WATCHDOG_PIN);
        for (bit, (p, _)) in probes.iter().enumerate() {
            assert_eq!(p.rises(), u32::from(sdk & (1 << bit) != 0), "{}", NAMES[bit]);
            assert!(!p.is_high(), "{}: a pulse", NAMES[bit]);
        }
        assert_eq!(chip.rises(), 1, "CLOCKS or earlier was selected");
        assert_eq!(read(&dev, WDSEL), sdk, "the selection survives its restart");

        // Only a late stage: POWMAN does not hear of it.
        write(&dev, WDSEL, 1 << 21);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(probes[21].0.rises(), 2);
        assert_eq!(probes[5].0.rises(), 1);
        assert_eq!(chip.rises(), 1);

        // Nothing selected: nothing happens.
        write(&dev, WDSEL, 0);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(probes[21].0.rises(), 2);
    }

    #[test]
    fn frce_off_restarts_a_stage_once_and_holds_a_processor() {
        let dev = Psm::default();
        let (proc1, _w1) = probe(&dev, "proc1", 1);
        let (hold1, _w2) = probe(&dev, "proc1-off", 2);
        let (hold0, _w3) = probe(&dev, "proc0-off", 3);
        let (sio, _w4) = probe(&dev, "sio", 4);

        write(&dev, FRCE_OFF + 0x2000, 1 << 24);
        assert_eq!(proc1.rises(), 1);
        assert!(hold1.is_high() && !hold0.is_high());
        // Setting it again is not another edge.
        write(&dev, FRCE_OFF + 0x2000, 1 << 24);
        assert_eq!(proc1.rises(), 1);
        write(&dev, FRCE_OFF + 0x3000, 1 << 24);
        assert!(!hold1.is_high());
        assert_eq!(proc1.rises(), 1, "releasing is not a restart");

        write(&dev, FRCE_OFF, 1 << 21);
        assert_eq!(sio.rises(), 1);

        // A debugger's write resets nothing.
        Aliased(Arc::clone(&dev.regs))
            .write(FRCE_OFF, &MASK.to_le_bytes(), MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(proc1.rises(), 1);
    }

    #[test]
    fn a_chip_level_reset_restarts_everything_and_clears_the_registers() {
        let dev = Psm::default();
        let probes: Vec<_> = NAMES
            .iter()
            .enumerate()
            .map(|(n, name)| probe(&dev, name, n as u32))
            .collect();
        let (hold1, _w) = probe(&dev, "proc1-off", 50);
        write(&dev, WDSEL, 0x1234);
        write(&dev, FRCE_OFF, 1 << 24);
        write(&dev, FRCE_ON, 7);
        strobe(&dev, CHIP_RESET_PIN);
        for offset in [FRCE_ON, FRCE_OFF, WDSEL] {
            assert_eq!(read(&dev, offset), 0, "{offset:#x}");
        }
        assert!(!hold1.is_high());
        assert_eq!(probes[24].0.rises(), 2, "FRCE_OFF, then the chip reset");
        assert_eq!(probes[0].0.rises(), 1);
    }

    /// The boot ROM's `reboot` writes `WDSEL = ~PROC_COLD` and, on the far
    /// side of the reset, will not enter BOOTSEL unless the register still
    /// names `ROSC` or an earlier stage.
    #[test]
    fn wdsel_survives_a_warm_reset_and_not_a_power_on() {
        let dev = Psm::default();
        write(&dev, WDSEL, !1);
        write(&dev, FRCE_OFF, 5);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, WDSEL), MASK & !1);
        assert_eq!(read(&dev, FRCE_OFF), 0);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(read(&dev, WDSEL), 0);
        write(&dev, WDSEL, MASK);
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, WDSEL), 0);
    }

    #[test]
    fn snapshot_round_trip_restores_every_register() {
        let saved = Psm::default();
        write(&saved, FRCE_ON, 0x0012_3456);
        write(&saved, FRCE_OFF, 1 << 24);
        write(&saved, WDSEL, 0x01ff_fff3);
        let restored = Psm::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let a = *saved.regs.state.lock();
        let b = *restored.regs.state.lock();
        assert_eq!(a, b);
        let (hold1, _w) = probe(&restored, "proc1-off", 1);
        assert!(hold1.is_high(), "the hold is announced from the restored register");
    }
}
