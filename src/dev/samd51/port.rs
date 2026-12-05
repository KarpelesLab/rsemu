//! The SAM D5x I/O pin controller (`samd51.port`; DS60001507N §32).
//!
//! One register set per pin group, `0x80` apart (group A at `+0x00`, B at
//! `+0x80`):
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00`, `0x04`, `0x08`, `0x0c` | `DIR`, `DIRCLR`, `DIRSET`, `DIRTGL` |
//! | `0x10`, `0x14`, `0x18`, `0x1c` | `OUT`, `OUTCLR`, `OUTSET`, `OUTTGL` |
//! | `0x20` | `IN` |
//! | `0x24` | `CTRL`: `SAMPLING` |
//! | `0x28` | `WRCONFIG`: write-only; configures sixteen pins at once |
//! | `0x2c` | `EVCTRL` |
//! | `0x30 + n/2` | `PMUXn`: `PMUXE` (3:0), `PMUXO` (7:4) |
//! | `0x40 + n` | `PINCFGn`: `PMUXEN` (0), `INEN` (1), `PULLEN` (2), `DRVSTR` (6) |
//!
//! # Pins
//!
//! Each pin is an output wire, `pa0`…`pa31` and `pb0`…`pb31`, at the level
//! the pad would have (Table 32-2): `OUT` while `DIR` is set, else what
//! drives it from outside — the `in_pa*`/`in_pb*` inputs — or, with
//! `PULLEN`, the pull `OUT` selects, or low. `IN` reads the pad's level for
//! every pin whose input buffer is enabled (`PINCFG.INEN`), and zero for the
//! rest (§32.6.1: "If … INEN is '0', the input value will not be sampled");
//! `CTRL.SAMPLING`'s two-cycle synchroniser delay is not modelled. A pin
//! handed to a peripheral (`PMUXEN`) is not driven by `OUT` — the peripheral
//! signals are not routed through the pins here; a SERCOM, say, talks to its
//! bus directly.
//!
//! The one peripheral function that *is* routed is the EIC's, because
//! firmware decides at run time which pin raises which external interrupt:
//! the outputs `extint0`…`extint15` and `nmi` carry, for every pin whose
//! `PMUXEN` is set with function A selected, the pad's level to the external
//! interrupt line the pin has — `EXTINT[n % 16]` for pin *n* of either group,
//! and the NMI for PA08 (the I/O multiplexing table, as the DFP's
//! `pio/samd51j20a.h` lists it). A board wires them to `samd51.eic`.
//!
//! The event inputs (`EVCTRL`) are storage: no event system user drives the
//! pins. A J-package part has two groups; the `groups` property says how
//! many are decoded.
//!
//! Sources: the DS section above; offsets from the SAMD51 DFP's
//! `component/port.h` and the EIC pin functions from `pio/samd51j20a.h`
//! (Apache-2.0, © Microchip Technology Inc.). No emulator source of any
//! licence was consulted.

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.port";
const STATE_VERSION: u32 = 1;

/// The most pin groups decoded.
pub const MAX_GROUPS: usize = 2;
const GROUP_BYTES: u32 = 0x80;

const PMUXEN: u8 = 1 << 0;
const INEN: u8 = 1 << 1;
const PULLEN: u8 = 1 << 2;
const PINCFG_MASK: u8 = 0x47;

/// The output wires: the pins, then the EIC's lines.
const OUTPUTS: [&str; 81] = [
    "pa0", "pa1", "pa2", "pa3", "pa4", "pa5", "pa6", "pa7", "pa8", "pa9", "pa10", "pa11", "pa12",
    "pa13", "pa14", "pa15", "pa16", "pa17", "pa18", "pa19", "pa20", "pa21", "pa22", "pa23",
    "pa24", "pa25", "pa26", "pa27", "pa28", "pa29", "pa30", "pa31", "pb0", "pb1", "pb2", "pb3",
    "pb4", "pb5", "pb6", "pb7", "pb8", "pb9", "pb10", "pb11", "pb12", "pb13", "pb14", "pb15",
    "pb16", "pb17", "pb18", "pb19", "pb20", "pb21", "pb22", "pb23", "pb24", "pb25", "pb26",
    "pb27", "pb28", "pb29", "pb30", "pb31", "extint0", "extint1", "extint2", "extint3",
    "extint4", "extint5", "extint6", "extint7", "extint8", "extint9", "extint10", "extint11",
    "extint12", "extint13", "extint14", "extint15", "nmi",
];
const EXTINT_LINE: u32 = 64;
const NMI_LINE: u32 = 80;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Group {
    dir: u32,
    out: u32,
    ctrl: u32,
    evctrl: u32,
    pmux: [u8; 16],
    pincfg: [u8; 32],
    /// The levels driven onto the pins from outside.
    ext: u32,
}

impl Group {
    const RESET: Group = Group {
        dir: 0,
        out: 0,
        ctrl: 0,
        evctrl: 0,
        pmux: [0; 16],
        pincfg: [0; 32],
        ext: 0,
    };

    /// Each pin's pad level.
    fn pads(&self) -> u32 {
        let mut level = 0;
        for pin in 0..32 {
            let bit = 1u32 << pin;
            let cfg = self.pincfg[pin];
            let high = if self.dir & bit != 0 && cfg & PMUXEN == 0 {
                self.out & bit != 0
            } else if self.ext & bit != 0 {
                true
            } else {
                cfg & PULLEN != 0 && self.out & bit != 0
            };
            if high {
                level |= bit;
            }
        }
        level
    }

    fn input(&self) -> u32 {
        let enabled = (0..32)
            .filter(|&p| self.pincfg[p] & INEN != 0)
            .fold(0u32, |m, p| m | 1 << p);
        self.pads() & enabled
    }

    fn pmux(&self, pin: usize) -> u8 {
        self.pmux[pin / 2] >> (4 * (pin % 2)) & 0xf
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    groups: [Group; MAX_GROUPS],
}

impl State {
    /// Every output line's level: the pads, then the EXTINT lines and NMI.
    fn lines(&self, groups: usize) -> ([u32; MAX_GROUPS], u32, bool) {
        let mut pads = [0; MAX_GROUPS];
        let mut extint = 0u32;
        let mut nmi = false;
        for (g, group) in self.groups.iter().enumerate().take(groups) {
            pads[g] = group.pads();
            for pin in 0..32 {
                if group.pincfg[pin] & PMUXEN == 0 || group.pmux(pin) != 0 {
                    continue;
                }
                let high = pads[g] >> pin & 1 != 0;
                if g == 0 && pin == 8 {
                    nmi |= high;
                } else if high {
                    extint |= 1 << (pin % 16);
                }
            }
        }
        (pads, extint, nmi)
    }
}

/// A SAM D5x PORT.
#[derive(Debug)]
pub struct Port {
    groups: usize,
    state: Mutex<State>,
}

impl Port {
    /// Pin `pin` of group `group`'s pad level, for a test.
    #[must_use]
    pub fn pad(&self, group: usize, pin: u32) -> bool {
        self.state.lock().groups[group].pads() >> pin & 1 != 0
    }

    /// Drive every line whose level `before` does not match now.
    fn update(&self, ctx: &mut Ctx<'_>, before: ([u32; MAX_GROUPS], u32, bool), force: bool) {
        let after = self.state.lock().lines(self.groups);
        for g in 0..self.groups {
            let changed = if force { u32::MAX } else { before.0[g] ^ after.0[g] };
            for pin in 0..32 {
                if changed >> pin & 1 != 0 {
                    ctx.drive(g as u32 * 32 + pin, Level::from_bool(after.0[g] >> pin & 1 != 0));
                }
            }
        }
        let changed = if force { 0xffff } else { before.1 ^ after.1 };
        for n in 0..16 {
            if changed >> n & 1 != 0 {
                ctx.drive(EXTINT_LINE + n, Level::from_bool(after.1 >> n & 1 != 0));
            }
        }
        if force || before.2 != after.2 {
            ctx.drive(NMI_LINE, Level::from_bool(after.2));
        }
    }

    fn write_group(g: &mut Group, offset: u32, value: u32, mask: u32) {
        let v = value & mask;
        match offset {
            0x00 => g.dir = merge(g.dir, value, mask),
            0x04 => g.dir &= !v,
            0x08 => g.dir |= v,
            0x0c => g.dir ^= v,
            0x10 => g.out = merge(g.out, value, mask),
            0x14 => g.out &= !v,
            0x18 => g.out |= v,
            0x1c => g.out ^= v,
            0x24 => g.ctrl = merge(g.ctrl, value, mask),
            0x28 if mask == u32::MAX => {
                // WRCONFIG (§32.8.11): a 32-bit write configures the pins
                // PINMASK selects, in the half HWSEL picks.
                let base = if value >> 31 != 0 { 16 } else { 0 };
                for i in 0..16 {
                    if value >> i & 1 == 0 {
                        continue;
                    }
                    let pin = base + i;
                    if value >> 30 & 1 != 0 {
                        g.pincfg[pin] = (value >> 16) as u8 & PINCFG_MASK;
                    }
                    if value >> 28 & 1 != 0 {
                        let shift = 4 * (pin % 2);
                        let slot = &mut g.pmux[pin / 2];
                        *slot = *slot & !(0xf << shift) | ((value >> 24) as u8 & 0xf) << shift;
                    }
                }
            }
            0x2c => g.evctrl = merge(g.evctrl, value, mask),
            o @ 0x30..=0x3c => {
                for b in 0..4 {
                    if mask >> (8 * b) & 0xff != 0 {
                        g.pmux[(o - 0x30 + b) as usize] = (value >> (8 * b)) as u8;
                    }
                }
            }
            o @ 0x40..=0x5c => {
                for b in 0..4 {
                    if mask >> (8 * b) & 0xff != 0 {
                        g.pincfg[(o - 0x40 + b) as usize] = (value >> (8 * b)) as u8 & PINCFG_MASK;
                    }
                }
            }
            _ => {}
        }
    }

    fn read_group(g: &Group, offset: u32) -> u32 {
        let bytes = |b: &[u8], at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        match offset {
            0x00..=0x0c => g.dir,
            0x10..=0x1c => g.out,
            0x20 => g.input(),
            0x24 => g.ctrl,
            0x2c => g.evctrl,
            o @ 0x30..=0x3c => bytes(&g.pmux, (o - 0x30) as usize),
            o @ 0x40..=0x5c => bytes(&g.pincfg, (o - 0x40) as usize),
            _ => 0,
        }
    }
}

impl Peripheral for Port {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn size(&self) -> u64 {
        0x200
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let g = (offset / GROUP_BYTES) as usize;
        if g >= self.groups {
            return 0;
        }
        Port::read_group(&self.state.lock().groups[g], offset % GROUP_BYTES)
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let g = (offset / GROUP_BYTES) as usize;
        if g >= self.groups {
            return;
        }
        let before = {
            let mut s = self.state.lock();
            let before = s.lines(self.groups);
            Port::write_group(&mut s.groups[g], offset % GROUP_BYTES, value, mask);
            before
        };
        self.update(ctx, before, false);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &[]
    }

    fn irq(&self) -> u32 {
        0
    }

    fn steady(&self, offset: u32) -> bool {
        // Everything but IN, which follows the pins' outside drivers.
        offset % GROUP_BYTES != 0x20
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        let (g, rest) = if let Some(rest) = port.strip_prefix("in_pa") {
            (0, rest)
        } else {
            (1, port.strip_prefix("in_pb")?)
        };
        let pin: u32 = rest.parse().ok()?;
        (g < self.groups && pin < 32 && alloc::format!("{pin}") == rest).then_some(g as u32 * 32 + pin)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let before = {
            let mut s = self.state.lock();
            let before = s.lines(self.groups);
            let g = &mut s.groups[(line / 32) as usize];
            let bit = 1 << (line % 32);
            if level.is_high() {
                g.ext |= bit;
            } else {
                g.ext &= !bit;
            }
            before
        };
        self.update(ctx, before, false);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let now = self.state.lock().lines(self.groups);
        self.update(ctx, now, true);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        for g in &mut s.groups {
            let ext = g.ext;
            *g = Group::RESET;
            g.ext = ext;
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for g in &s.groups {
            w.write_u32(g.dir)?;
            w.write_u32(g.out)?;
            w.write_u32(g.ctrl)?;
            w.write_u32(g.evctrl)?;
            w.write_bytes(&g.pmux)?;
            w.write_bytes(&g.pincfg)?;
            w.write_u32(g.ext)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State {
            groups: [Group::RESET; MAX_GROUPS],
        };
        for g in &mut s.groups {
            g.dir = r.read_u32()?;
            g.out = r.read_u32()?;
            g.ctrl = r.read_u32()?;
            g.evctrl = r.read_u32()?;
            let pmux = r.read_bytes()?;
            let pincfg = r.read_bytes()?;
            if pmux.len() != 16 || pincfg.len() != 32 {
                return Err(crate::core::error::Error::Config {
                    at: alloc::string::String::from(CLASS_NAME),
                    message: alloc::string::String::from("the snapshot's pin tables are another size"),
                });
            }
            g.pmux.copy_from_slice(pmux);
            for (d, v) in g.pincfg.iter_mut().zip(pincfg) {
                *d = v & PINCFG_MASK;
            }
            g.ext = r.read_u32()?;
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.port` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PORT: direction, output, input, pull and pin multiplexing per pin, a wire per pin, \
              and the EIC lines the multiplexed pins feed",
    properties: &[PropertySpec {
        name: "groups",
        kind: ValueKind::Uint,
        required: false,
        summary: "how many pin groups the package has: 2 (A and B, a J package; the default) or 1",
    }],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Port>> {
    periph::build(props, |r, _| {
        let groups = r.or_range("groups", 2u64, 1..=MAX_GROUPS as u64)? as usize;
        Ok(Port {
            groups,
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    groups: [Group::RESET; MAX_GROUPS],
                },
            ),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[])
        .prop(PropSchema::new("groups", ValueKind::Uint).range(1, MAX_GROUPS as u64))
        .port_bank(alloc::string::String::from("pa"), PortDir::Out, 32)
        .port_bank(alloc::string::String::from("pb"), PortDir::Out, 32)
        .port_bank(alloc::string::String::from("extint"), PortDir::Out, 16)
        .port("nmi", PortDir::Out)
        .port_bank(alloc::string::String::from("in_pa"), PortDir::In, 32)
        .port_bank(alloc::string::String::from("in_pb"), PortDir::In, 32)
);

#[cfg(test)]
mod tests {
    use super::*;

    fn port() -> Block<Port> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn an_output_pin_follows_out_and_in_reads_it_once_enabled() {
        let p = port();
        p.poke(0x08, 1 << 5); // DIRSET
        p.poke(0x18, 1 << 5); // OUTSET
        assert!(p.peripheral().pad(0, 5));
        assert_eq!(p.peek(0x20) & 1 << 5, 0, "INEN is off");
        p.poke_n(0x45, 1, u32::from(INEN));
        assert_eq!(p.peek(0x20) & 1 << 5, 1 << 5);
        p.poke(0x1c, 1 << 5); // OUTTGL
        assert!(!p.peripheral().pad(0, 5));
        // Group B is 0x80 on.
        p.poke(0x88, 1);
        p.poke(0x98, 1);
        assert!(p.peripheral().pad(1, 0));
    }

    #[test]
    fn a_pull_holds_a_floating_input_and_an_outside_driver_wins() {
        let p = port();
        p.poke_n(0x43, 1, u32::from(INEN | PULLEN));
        p.poke(0x18, 1 << 3);
        assert_eq!(p.peek(0x20) & 1 << 3, 1 << 3, "pulled up");
        p.poke(0x14, 1 << 3);
        assert_eq!(p.peek(0x20) & 1 << 3, 0, "pulled down");
        p.shared().run(|port, ctx| port.set_input(ctx, 3, Level::High));
        assert_eq!(p.peek(0x20) & 1 << 3, 1 << 3);
    }

    #[test]
    fn wrconfig_sets_the_pins_it_masks() {
        let p = port();
        // Pins 16 and 17 (HWSEL): PMUXEN | INEN, function D.
        p.poke(0x28, 1 << 31 | 1 << 30 | 1 << 28 | 3 << 24 | u32::from(PMUXEN | INEN) << 16 | 3);
        assert_eq!(p.peek_n(0x50, 2), u32::from(PMUXEN | INEN) * 0x101);
        assert_eq!(p.peek_n(0x38, 1), 0x33);
        assert_eq!(p.peek(0x28), 0, "write-only");
    }

    #[test]
    fn a_pin_on_function_a_feeds_its_extint_line() {
        let p = port();
        // PA20 as EXTINT4, input, driven high from outside.
        p.poke_n(0x54, 1, u32::from(PMUXEN | INEN));
        p.shared().run(|port, ctx| port.set_input(ctx, 20, Level::High));
        let (_, extint, nmi) = p.peripheral().state.lock().lines(2);
        assert_eq!(extint, 1 << 4);
        assert!(!nmi);
        // PA08 is the NMI.
        p.poke_n(0x48, 1, u32::from(PMUXEN | INEN));
        p.shared().run(|port, ctx| port.set_input(ctx, 8, Level::High));
        assert!(p.peripheral().state.lock().lines(2).2);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = port();
        a.poke(0x08, 0xff);
        a.poke(0x10, 0x5a);
        a.poke_n(0x31, 1, 0x21);
        let b = port();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x10), 0x5a);
        assert_eq!(b.peek_n(0x31, 1), 0x21);
    }
}
