//! The nRF52 GPIO ports and GPIOTE (`nrf.gpio`; nRF52832 PS v1.4 §19–20,
//! nRF52840 PS v1.7 §6.8–6.9).
//!
//! One class for the pins and the block that drives them, because GPIOTE is
//! not a client of the ports but part of their output path: a channel in task
//! mode *owns* its pin ("the pin is driven by the GPIOTE task, the OUT
//! register has no effect"), and one in event mode watches it. The device's
//! main region is GPIOTE at `0x40006000`; the ports are two more windows,
//! `p0` and `p1`, each mapped at the port's base plus `0x500` and decoding
//! `OUT` (`0x504`) to `PIN_CNF[31]` (`0x77c`) — the two ports' bases are only
//! `0x300` apart (`0x50000000`, `0x50000300`) and nothing lives below `0x500`.
//!
//! | GPIOTE | |
//! | --- | --- |
//! | `0x000`, `0x030`, `0x060` + 4n | `TASKS_OUT[n]`, `TASKS_SET[n]`, `TASKS_CLR[n]` |
//! | `0x100 + 4n`, `0x17c` | `EVENTS_IN[n]`, `EVENTS_PORT` |
//! | `0x510 + 4n` | `CONFIG[n]`: `MODE` 1:0, `PSEL` 12:8, `PORT` 13, `POLARITY` 17:16, `OUTINIT` 20 |
//!
//! | Port (offset from base) | |
//! | --- | --- |
//! | `0x504`…`0x50c` | `OUT`, `OUTSET`, `OUTCLR` |
//! | `0x510` | `IN`: the pin levels, for pins whose input buffer is connected |
//! | `0x514`…`0x51c` | `DIR`, `DIRSET`, `DIRCLR` (the `DIR` bits of `PIN_CNF`) |
//! | `0x520`, `0x524` | `LATCH` (write one to clear), `DETECTMODE` |
//! | `0x700 + 4n` | `PIN_CNF[n]`: `DIR` 0, `INPUT` 1 (1 = disconnected; the reset value), `PULL` 3:2, `DRIVE` 10:8, `SENSE` 17:16 |
//!
//! # Pins
//!
//! Every pin is an output wire, `p0_N` and `p1_N`, carrying its level, and an
//! input, `in0_N` and `in1_N`, something outside drives. A pin's level is, in
//! order: the GPIOTE task channel's, if one owns it; `OUT`, if `DIR` makes it
//! an output; the input wire, if one is connected; else its pull (up is high,
//! none and down are low).
//!
//! `EVENTS_IN[n]` is generated on the edge `POLARITY` names. `EVENTS_PORT` is
//! the rising edge of `DETECT`: the OR over every pin whose `SENSE` level
//! matches, or — with `DETECTMODE` set — of `LATCH`, which keeps each match
//! until firmware clears it. A `LATCH` bit cleared while its pin still matches
//! sets again at once, which is the PS's way of producing a new `DETECT` edge.
//!
//! Not modelled: drive strength, which changes no level here, and the
//! 52840's `DETECTMODE_SEC` and the port's secure aliases, which have none.
//!
//! Sources: the PS sections above; offsets and field layouts from
//! `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, © Nordic Semiconductor ASA). No
//! emulator source of any licence was consulted.

use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "nrf.gpio";
const STATE_VERSION: u32 = 1;

/// GPIOTE channels.
pub const CHANNELS: usize = 8;

const TASKS_OUT: u32 = 0x000;
const TASKS_SET: u32 = 0x030;
const TASKS_CLR: u32 = 0x060;
const EVENTS_IN: u32 = 0x100;
const EVENTS_PORT: u32 = 0x17c;
const CONFIG: u32 = 0x510;

/// Port register offsets, from the port's base.
const OUT: u32 = 0x504;
const OUTSET: u32 = 0x508;
const OUTCLR: u32 = 0x50c;
const IN: u32 = 0x510;
const DIR: u32 = 0x514;
const DIRSET: u32 = 0x518;
const DIRCLR: u32 = 0x51c;
const LATCH: u32 = 0x520;
const DETECTMODE: u32 = 0x524;
const PIN_CNF: u32 = 0x700;
/// Where a port window starts, from the port's base.
pub const WINDOW_BASE: u32 = 0x500;
/// How many bytes a port window decodes.
pub const WINDOW_BYTES: u64 = 0x300;

const PIN_CNF_RESET: u32 = 0x2;

const MODE_EVENT: u32 = 1;
const MODE_TASK: u32 = 3;

/// The output pin names: `p0_0`…`p0_31`, then `p1_0`…`p1_31`.
const OUTPUTS: [&str; 64] = [
    "p0_0", "p0_1", "p0_2", "p0_3", "p0_4", "p0_5", "p0_6", "p0_7", "p0_8", "p0_9", "p0_10",
    "p0_11", "p0_12", "p0_13", "p0_14", "p0_15", "p0_16", "p0_17", "p0_18", "p0_19", "p0_20",
    "p0_21", "p0_22", "p0_23", "p0_24", "p0_25", "p0_26", "p0_27", "p0_28", "p0_29", "p0_30",
    "p0_31", "p1_0", "p1_1", "p1_2", "p1_3", "p1_4", "p1_5", "p1_6", "p1_7", "p1_8", "p1_9",
    "p1_10", "p1_11", "p1_12", "p1_13", "p1_14", "p1_15", "p1_16", "p1_17", "p1_18", "p1_19",
    "p1_20", "p1_21", "p1_22", "p1_23", "p1_24", "p1_25", "p1_26", "p1_27", "p1_28", "p1_29",
    "p1_30", "p1_31",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Port {
    out: u32,
    pin_cnf: [u32; 32],
    latch: u32,
    detectmode: u32,
    /// The levels the input wires drive, and which pins have one.
    ext: u32,
    wired: u32,
}

impl Port {
    const RESET: Port = Port {
        out: 0,
        pin_cnf: [PIN_CNF_RESET; 32],
        latch: 0,
        detectmode: 0,
        ext: 0,
        wired: 0,
    };

    fn dir(&self) -> u32 {
        (0..32).fold(0, |m, n| m | (self.pin_cnf[n] & 1) << n)
    }

    fn set_dir(&mut self, dir: u32) {
        for (n, cnf) in self.pin_cnf.iter_mut().enumerate() {
            *cnf = (*cnf & !1) | (dir >> n) & 1;
        }
    }

    /// The pins `SENSE` is watching that are at the level it watches for.
    fn sensed(&self, level: u32) -> u32 {
        (0..32).fold(0, |m, n| {
            let hit = match (self.pin_cnf[n] >> 16) & 3 {
                2 => level >> n & 1 == 1,
                3 => level >> n & 1 == 0,
                _ => false,
            };
            m | u32::from(hit) << n
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ports: [Port; 2],
    config: [u32; CHANNELS],
    /// The level each task-mode channel drives.
    task_level: [bool; CHANNELS],
    /// The pin levels as last worked out, and `DETECT` with them.
    level: [u32; 2],
    detect: bool,
}

impl State {
    const RESET: State = State {
        ports: [Port::RESET; 2],
        config: [0; CHANNELS],
        task_level: [false; CHANNELS],
        level: [0; 2],
        detect: false,
    };

    /// Which port and pin channel `n` names.
    fn pin_of(&self, n: usize) -> (usize, u32) {
        let c = self.config[n];
        (((c >> 13) & 1) as usize, (c >> 8) & 0x1f)
    }

    fn mode(&self, n: usize) -> u32 {
        self.config[n] & 3
    }

    /// Every pin's level, worked out from scratch.
    fn levels(&self) -> [u32; 2] {
        let mut out = [0u32; 2];
        for (p, port) in self.ports.iter().enumerate() {
            let mut level = 0;
            for pin in 0..32 {
                let cnf = port.pin_cnf[pin];
                let high = if cnf & 1 != 0 {
                    port.out >> pin & 1 == 1
                } else if port.wired >> pin & 1 == 1 {
                    port.ext >> pin & 1 == 1
                } else {
                    (cnf >> 2) & 3 == 3
                };
                level |= u32::from(high) << pin;
            }
            out[p] = level;
        }
        // A task channel owns its pin whatever DIR says.
        for n in 0..CHANNELS {
            if self.mode(n) == MODE_TASK {
                let (p, pin) = self.pin_of(n);
                out[p] = (out[p] & !(1 << pin)) | u32::from(self.task_level[n]) << pin;
            }
        }
        out
    }

    /// What `IN` reads: the levels of pins whose input buffer is connected,
    /// or that a GPIOTE event channel watches.
    fn input(&self, p: usize) -> u32 {
        let port = &self.ports[p];
        let mut connected = (0..32).fold(0, |m, n| m | u32::from(port.pin_cnf[n] & 2 == 0) << n);
        for n in 0..CHANNELS {
            if self.mode(n) == MODE_EVENT && self.pin_of(n).0 == p {
                connected |= 1 << self.pin_of(n).1;
            }
        }
        self.level[p] & connected
    }
}

/// The nRF52's GPIO ports and GPIOTE.
#[derive(Debug)]
pub struct Gpio {
    /// How many pins port 1 has: 0 on a 52832, 16 on a 52840.
    p1_pins: u32,
    state: Mutex<State>,
}

impl Gpio {
    fn new(p1_pins: u32) -> Gpio {
        Gpio {
            p1_pins,
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        }
    }

    fn pins(&self, port: usize) -> u32 {
        if port == 0 { 32 } else { self.p1_pins }
    }

    fn mask(&self, port: usize) -> u32 {
        match self.pins(port) {
            32 => u32::MAX,
            n => (1u32 << n) - 1,
        }
    }

    /// The level of pin `pin` of port `port`, for a test.
    #[must_use]
    pub fn level(&self, port: usize, pin: u32) -> bool {
        self.state.lock().level[port] >> pin & 1 == 1
    }

    /// Work the levels out again and report what changed: the pins that moved,
    /// the GPIOTE edges and the `DETECT` edge.
    fn update(&self, s: &mut State, ctx: &mut Ctx<'_>, force: bool) {
        let before = s.level;
        let after = s.levels();
        s.level = after;
        for p in 0..2 {
            let changed = if force { self.mask(p) } else { (before[p] ^ after[p]) & self.mask(p) };
            let mut bits = changed;
            while bits != 0 {
                let pin = bits.trailing_zeros();
                bits &= bits - 1;
                ctx.drive(p as u32 * 32 + pin, Level::from_bool(after[p] >> pin & 1 == 1));
            }
        }
        for n in 0..CHANNELS {
            if s.mode(n) != MODE_EVENT {
                continue;
            }
            let (p, pin) = s.pin_of(n);
            let was = before[p] >> pin & 1 == 1;
            let is = after[p] >> pin & 1 == 1;
            let hit = match (s.config[n] >> 16) & 3 {
                1 => !was && is,
                2 => was && !is,
                3 => was != is,
                _ => false,
            };
            if hit {
                ctx.fire(EVENTS_IN + 4 * n as u32);
            }
        }
        let mut detect = false;
        for p in 0..2 {
            let sensed = s.ports[p].sensed(after[p]) & self.mask(p);
            s.ports[p].latch |= sensed;
            detect |= if s.ports[p].detectmode & 1 != 0 {
                s.ports[p].latch != 0
            } else {
                sensed != 0
            };
        }
        if detect && !s.detect {
            ctx.fire(EVENTS_PORT);
        }
        s.detect = detect;
    }
}

impl Peripheral for Gpio {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        let n = ((offset % 0x30) / 4) as usize;
        if offset >= 0x90 || n >= CHANNELS || s.mode(n) != MODE_TASK {
            return;
        }
        s.task_level[n] = match offset - 4 * n as u32 {
            TASKS_OUT => match (s.config[n] >> 16) & 3 {
                1 => true,
                2 => false,
                3 => !s.task_level[n],
                _ => s.task_level[n],
            },
            TASKS_SET => true,
            TASKS_CLR => false,
            _ => return,
        };
        self.update(&mut s, ctx, false);
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            CONFIG..0x530 => s.config[((offset - CONFIG) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        let mut s = self.state.lock();
        if let CONFIG..0x530 = offset {
            let n = ((offset - CONFIG) / 4) as usize;
            let mask = if self.p1_pins > 0 { 0x0013_3f03 } else { 0x0013_1f03 };
            s.config[n] = value & mask;
            if s.mode(n) == MODE_TASK {
                s.task_level[n] = value >> 20 & 1 == 1;
            }
            self.update(&mut s, ctx, false);
        }
    }

    fn windows(&self) -> &[(&'static str, u64)] {
        if self.p1_pins > 0 {
            &[("p0", WINDOW_BYTES), ("p1", WINDOW_BYTES)]
        } else {
            &[("p0", WINDOW_BYTES)]
        }
    }

    fn window_read(&self, window: usize, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        let port = &s.ports[window];
        let mask = self.mask(window);
        let offset = offset + WINDOW_BASE;
        match offset {
            OUT | OUTSET | OUTCLR => port.out,
            IN => s.input(window),
            DIR | DIRSET | DIRCLR => port.dir() & mask,
            LATCH => port.latch,
            DETECTMODE => port.detectmode,
            PIN_CNF..0x780 => {
                let n = (offset - PIN_CNF) / 4;
                if n < self.pins(window) { port.pin_cnf[n as usize] } else { 0 }
            }
            _ => 0,
        }
    }

    fn window_write(&self, ctx: &mut Ctx<'_>, window: usize, offset: u32, value: u32) {
        let mut s = self.state.lock();
        let mask = self.mask(window);
        let port = &mut s.ports[window];
        match offset + WINDOW_BASE {
            OUT => port.out = value & mask,
            OUTSET => port.out |= value & mask,
            OUTCLR => port.out &= !value,
            DIR => port.set_dir(value & mask),
            DIRSET => port.set_dir(port.dir() | (value & mask)),
            DIRCLR => port.set_dir(port.dir() & !value),
            LATCH => port.latch &= !value,
            DETECTMODE => port.detectmode = value & 1,
            o @ PIN_CNF..0x780 => {
                let n = (o - PIN_CNF) / 4;
                if n < self.pins(window) {
                    port.pin_cnf[n as usize] = value & 0x0003_070f;
                }
            }
            _ => return,
        }
        self.update(&mut s, ctx, false);
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS[..32 + self.p1_pins as usize]
    }

    fn input(&self, port: &str) -> Option<u32> {
        let (p, rest) = if let Some(rest) = port.strip_prefix("in0_") {
            (0, rest)
        } else {
            (1, port.strip_prefix("in1_")?)
        };
        let pin: u32 = rest.parse().ok()?;
        (pin < self.pins(p) && format!("{pin}") == rest).then_some(p as u32 * 32 + pin)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        let port = &mut s.ports[(line / 32) as usize];
        let bit = 1 << (line % 32);
        port.wired |= bit;
        port.ext = (port.ext & !bit) | u32::from(level.is_high()) << (line % 32);
        self.update(&mut s, ctx, false);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let mut s = self.state.lock();
        self.update(&mut s, ctx, true);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        // What the outside world drives is not the chip's to reset.
        let ext = [(s.ports[0].ext, s.ports[0].wired), (s.ports[1].ext, s.ports[1].wired)];
        *s = State::RESET;
        for (p, (e, w)) in ext.into_iter().enumerate() {
            s.ports[p].ext = e;
            s.ports[p].wired = w;
        }
        s.level = s.levels();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for port in &s.ports {
            w.write_u32(port.out)?;
            for cnf in port.pin_cnf {
                w.write_u32(cnf)?;
            }
            w.write_u32(port.latch)?;
            w.write_u32(port.detectmode)?;
            // Driven from outside, so saved: load order is nobody's to rely on.
            w.write_u32(port.ext)?;
            w.write_u32(port.wired)?;
        }
        for n in 0..CHANNELS {
            w.write_u32(s.config[n])?;
            w.write_bool(s.task_level[n])?;
        }
        w.write_bool(s.detect)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        for port in &mut s.ports {
            port.out = r.read_u32()?;
            for cnf in &mut port.pin_cnf {
                *cnf = r.read_u32()? & 0x0003_070f;
            }
            port.latch = r.read_u32()?;
            port.detectmode = r.read_u32()? & 1;
            port.ext = r.read_u32()?;
            port.wired = r.read_u32()?;
        }
        for n in 0..CHANNELS {
            s.config[n] = r.read_u32()? & 0x0013_3f03;
            s.task_level[n] = r.read_bool()?;
        }
        s.detect = r.read_bool()?;
        s.level = s.levels();
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `nrf.gpio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 GPIO ports P0 (and P1) with GPIOTE: pin configuration, SENSE/LATCH/DETECT, eight task and event channels",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "p1-pins",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many pins port P1 has: 0 (nRF52832, the default) to 32; 16 on an nRF52840",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Gpio>> {
    periph::build(props, |r, _| {
        let p1 = r.or_range("p1-pins", 0u64, 0..=32)? as u32;
        Ok(Gpio::new(p1))
    })
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If the name is taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(build(props)?)))
}

/// What the validator should know about `nrf.gpio`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let schema = periph::schema(CLASS_NAME)
        .prop(PropSchema::new("p1-pins", ValueKind::Uint).range(0, 32))
        .region("p0")
        .region("p1")
        .port_bank(String::from("p0_"), PortDir::Out, 32)
        .port_bank(String::from("p1_"), PortDir::Out, 32)
        .port_bank(String::from("in0_"), PortDir::In, 32)
        .port_bank(String::from("in1_"), PortDir::In, 32);
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn gpio() -> Block<Gpio> {
        build(&Props::new().with("p1-pins", 16u64)).unwrap()
    }

    fn port_write(g: &Block<Gpio>, port: &str, offset: u32, value: u32) {
        periph::region_poke(&g.region(port).unwrap(), offset - WINDOW_BASE, value);
    }

    fn port_read(g: &Block<Gpio>, port: &str, offset: u32) -> u32 {
        periph::region_peek(&g.region(port).unwrap(), offset - WINDOW_BASE)
    }

    #[test]
    fn out_drives_an_output_and_in_needs_its_buffer_connected() {
        let g = gpio();
        assert_eq!(port_read(&g, "p0", PIN_CNF + 4 * 17), 2, "input, disconnected");
        port_write(&g, "p0", DIRSET, 1 << 17);
        port_write(&g, "p0", OUTSET, 1 << 17);
        assert!(g.peripheral().level(0, 17));
        assert_eq!(port_read(&g, "p0", IN), 0, "the buffer is disconnected");
        port_write(&g, "p0", PIN_CNF + 4 * 17, 1);
        assert_eq!(port_read(&g, "p0", IN), 1 << 17);
        assert_eq!(port_read(&g, "p0", DIR), 1 << 17);
        // A pull-up on an input reads high.
        port_write(&g, "p1", PIN_CNF + 4 * 3, 0xc);
        assert_eq!(port_read(&g, "p1", IN), 1 << 3);
        port_write(&g, "p1", PIN_CNF + 4 * 20, 0xc);
        assert_eq!(port_read(&g, "p1", PIN_CNF + 4 * 20), 0, "P1 has sixteen pins");
    }

    #[test]
    fn a_task_channel_owns_its_pin_and_an_event_channel_sees_the_edge() {
        let g = gpio();
        // Channel 0: task, toggle, P0.13, starting high.
        g.poke(CONFIG, MODE_TASK | 13 << 8 | 3 << 16 | 1 << 20);
        assert!(g.peripheral().level(0, 13));
        g.poke(TASKS_OUT, 1);
        assert!(!g.peripheral().level(0, 13));
        g.poke(TASKS_SET, 1);
        assert!(g.peripheral().level(0, 13));
        // Channel 1 watches the same pin for a falling edge.
        g.poke(CONFIG + 4, MODE_EVENT | 13 << 8 | 2 << 16);
        g.poke(0x304, 1 << 1);
        g.poke(TASKS_CLR, 1);
        assert_eq!(g.peek(EVENTS_IN + 4), 1);
        assert!(g.shared().common().irq());
        // OUT has no say over an owned pin.
        port_write(&g, "p0", DIRSET, 1 << 13);
        port_write(&g, "p0", OUTSET, 1 << 13);
        assert!(!g.peripheral().level(0, 13));
    }

    #[test]
    fn sense_latches_and_raises_port() {
        let g = gpio();
        // P0.4 pulled up, sensing low; LDETECT.
        port_write(&g, "p0", PIN_CNF + 16, 0xc | 3 << 16);
        port_write(&g, "p0", DETECTMODE, 1);
        assert_eq!(g.peek(EVENTS_PORT), 0);
        port_write(&g, "p0", PIN_CNF + 16, 0x4 | 3 << 16);
        assert_eq!(g.peek(EVENTS_PORT), 1);
        assert_eq!(port_read(&g, "p0", LATCH), 1 << 4);
        g.poke(EVENTS_PORT, 0);
        // Still low: clearing the latch sets it again, with a new edge.
        port_write(&g, "p0", LATCH, 1 << 4);
        assert_eq!(port_read(&g, "p0", LATCH), 1 << 4);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = gpio();
        a.poke(CONFIG + 8, MODE_TASK | 5 << 8 | 1 << 13 | 1 << 16);
        port_write(&a, "p0", OUT, 0xdead_beef);
        port_write(&a, "p1", PIN_CNF, 3 << 16 | 1);
        let b = gpio();
        periph::round_trip(&a, &b);
        assert!(b.peripheral().level(1, 5) == a.peripheral().level(1, 5));
    }
}
