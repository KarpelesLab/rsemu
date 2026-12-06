//! The SAM D5x external interrupt controller (`samd51.eic`; DS60001507N §23).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `CKSEL` (4) |
//! | `0x01` | `NMICTRL`: `NMISENSE` (2:0), `NMIFILTEN`, `NMIASYNCH` |
//! | `0x02` | `NMIFLAG` (16 bits): `NMI` (0) |
//! | `0x04` | `SYNCBUSY`: always zero |
//! | `0x08` | `EVCTRL` |
//! | `0x0c`, `0x10`, `0x14` | `INTENCLR`, `INTENSET`, `INTFLAG`: `EXTINT[15:0]` |
//! | `0x18` | `ASYNCH` |
//! | `0x1c`, `0x20` | `CONFIG0`, `CONFIG1`: `SENSEx` (3 bits) and `FILTENx` per line |
//! | `0x30`, `0x34`, `0x38` | `DEBOUNCEN`, `DPRESCALER`, `PINSTATE` |
//!
//! Each of the sixteen `extint` inputs is the level of whatever pin the PORT
//! routes to that line (a board wires `port.extintN` to `eic.extintN`), and
//! the `nmi` input PA08's. With the EIC enabled, a line whose `SENSE` is an
//! edge (1 rising, 2 falling, 3 both) sets its `INTFLAG.EXTINT` bit on that
//! edge; a level sense (4 high, 5 low) sets it while the level holds, so
//! clearing the flag with the level still there sets it again at once
//! (§23.6.3). The NMI is the same with `NMICTRL.NMISENSE` and `NMIFLAG`,
//! and is armed by `NMISENSE` alone — "the EIC is not required to be
//! enabled" (§23.6.4.1); its flag drives the `nmi-out` output a board wires
//! to the core's NMI.
//!
//! Detection is immediate: the majority-vote filter, the debouncer and the
//! synchronous detection's latency of a few EIC clocks (Table 23-2) are not
//! modelled, so `FILTEN`, `ASYNCH`, `DEBOUNCEN` and `DPRESCALER` are storage,
//! and `PINSTATE` reads the pins as they are.
//!
//! The event outputs `ev-extint0`…`ev-extint15` are the generators
//! `EIC_EXTINTx` (§23.6.7): with `EVCTRL.EXTINTEOx` set and the EIC
//! enabled, a line on an edge sense pulses its output on each edge `SENSE`
//! selects, and a line on a level sense holds its output high while the
//! level does — the event system's asynchronous path carries that level to
//! its users.
//!
//! Each line is its own interrupt, `irq0`…`irq15`, as the NVIC table
//! gives them (EIC_EXTINT_0 … 15, IRQ 12 to 27).
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/eic.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.eic";
const STATE_VERSION: u32 = 1;

/// The outputs: the NMI, then the event generators.
const OUTPUTS: [&str; 17] = [
    "nmi-out", "ev-extint0", "ev-extint1", "ev-extint2", "ev-extint3", "ev-extint4", "ev-extint5",
    "ev-extint6", "ev-extint7", "ev-extint8", "ev-extint9", "ev-extint10", "ev-extint11",
    "ev-extint12", "ev-extint13", "ev-extint14", "ev-extint15",
];
/// The first event output's line.
const L_EV: u32 = 1;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CKSEL: u32 = 1 << 4;

const SENSE_RISE: u32 = 1;
const SENSE_FALL: u32 = 2;
const SENSE_BOTH: u32 = 3;
const SENSE_HIGH: u32 = 4;
const SENSE_LOW: u32 = 5;

/// The interrupt lines, NVIC 12 to 27.
const IRQS: [&str; 16] = [
    "irq0", "irq1", "irq2", "irq3", "irq4", "irq5", "irq6", "irq7", "irq8", "irq9", "irq10",
    "irq11", "irq12", "irq13", "irq14", "irq15",
];
/// The NMI input is line 16.
const NMI_INPUT: u32 = 16;

const R_CTRLA: u32 = 0;
const R_NMICTRL: u32 = 1;
const R_NMIFLAG: u32 = 2;
const R_SYNCBUSY: u32 = 3;
const R_EVCTRL: u32 = 4;
const R_INTENCLR: u32 = 5;
const R_INTENSET: u32 = 6;
const R_INTFLAG: u32 = 7;
const R_ASYNCH: u32 = 8;
const R_CONFIG0: u32 = 9;
const R_CONFIG1: u32 = 10;
const R_DEBOUNCEN: u32 = 11;
const R_DPRESCALER: u32 = 12;
const R_PINSTATE: u32 = 13;

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 => (R_CTRLA, 0x00, 1),
        0x01 => (R_NMICTRL, 0x01, 1),
        0x02 | 0x03 => (R_NMIFLAG, 0x02, 2),
        0x04..=0x07 => (R_SYNCBUSY, 0x04, 4),
        0x08..=0x0b => (R_EVCTRL, 0x08, 4),
        0x0c..=0x0f => (R_INTENCLR, 0x0c, 4),
        0x10..=0x13 => (R_INTENSET, 0x10, 4),
        0x14..=0x17 => (R_INTFLAG, 0x14, 4),
        0x18..=0x1b => (R_ASYNCH, 0x18, 4),
        0x1c..=0x1f => (R_CONFIG0, 0x1c, 4),
        0x20..=0x23 => (R_CONFIG1, 0x20, 4),
        0x30..=0x33 => (R_DEBOUNCEN, 0x30, 4),
        0x34..=0x37 => (R_DPRESCALER, 0x34, 4),
        0x38..=0x3b => (R_PINSTATE, 0x38, 4),
        _ => return None,
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    nmictrl: u32,
    nmiflag: bool,
    evctrl: u32,
    inten: u32,
    intflag: u32,
    asynch: u32,
    config: [u32; 2],
    debouncen: u32,
    dprescaler: u32,
    /// The input lines' levels: bits 15:0 the EXTINTs, 16 the NMI.
    pins: u32,
}

impl State {
    const RESET: State = State {
        ctrla: 0,
        nmictrl: 0,
        nmiflag: false,
        evctrl: 0,
        inten: 0,
        intflag: 0,
        asynch: 0,
        config: [0; 2],
        debouncen: 0,
        dprescaler: 0,
        pins: 0,
    };

    fn sense(&self, line: u32) -> u32 {
        self.config[(line / 8) as usize] >> (4 * (line % 8)) & 7
    }

    fn enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    /// Whether `sense` fires for a line that went from `was` to `now`, or
    /// that simply is at `now` for a level sense.
    fn fires(sense: u32, was: bool, now: bool) -> bool {
        match sense {
            SENSE_RISE => now && !was,
            SENSE_FALL => !now && was,
            SENSE_BOTH => now != was,
            SENSE_HIGH => now,
            SENSE_LOW => !now,
            _ => false,
        }
    }

    /// The event outputs a level sense holds high, bit *n* for line *n*.
    fn event_levels(&self) -> u32 {
        if !self.enabled() {
            return 0;
        }
        (0..16)
            .filter(|&line| {
                let now = self.pins >> line & 1 != 0;
                let sense = self.sense(line);
                self.evctrl >> line & 1 != 0
                    && (sense == SENSE_HIGH || sense == SENSE_LOW)
                    && State::fires(sense, now, now)
            })
            .fold(0, |m, line| m | 1 << line)
    }

    /// Set the flags the lines' current levels hold for the level senses.
    fn levels(&mut self) {
        if self.enabled() {
            for line in 0..16 {
                let now = self.pins >> line & 1 != 0;
                let sense = self.sense(line);
                if (sense == SENSE_HIGH || sense == SENSE_LOW) && State::fires(sense, now, now) {
                    self.intflag |= 1 << line;
                }
            }
        }
        let nmi = self.pins >> NMI_INPUT & 1 != 0;
        let sense = self.nmictrl & 7;
        if (sense == SENSE_HIGH || sense == SENSE_LOW) && State::fires(sense, nmi, nmi) {
            self.nmiflag = true;
        }
    }
}

/// A SAM D5x EIC.
#[derive(Debug)]
pub struct Eic {
    state: Mutex<State>,
}

impl Eic {
    /// Hold each event output at the level its level sense says; an edge
    /// sense's output rests low between pulses.
    fn drive_events(ctx: &mut Ctx<'_>, levels: u32) {
        for line in 0..16 {
            ctx.drive(L_EV + line, Level::from_bool(levels >> line & 1 != 0));
        }
    }
}

impl Peripheral for Eic {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // NMIFLAG and INTFLAG (§23.5.8).
        periph::exempt_ranges(offset, &[(0x02, 0x04), (0x14, 0x18)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            R_CTRLA => s.ctrla,
            R_NMICTRL => s.nmictrl,
            R_NMIFLAG => u32::from(s.nmiflag),
            R_EVCTRL => s.evctrl,
            R_INTENCLR | R_INTENSET => s.inten,
            R_INTFLAG => s.intflag,
            R_ASYNCH => s.asynch,
            R_CONFIG0 => s.config[0],
            R_CONFIG1 => s.config[1],
            R_DEBOUNCEN => s.debouncen,
            R_DPRESCALER => s.dprescaler,
            R_PINSTATE => s.pins & 0xffff,
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let nmi = {
            let mut s = self.state.lock();
            let protected = s.enabled();
            write_regs(offset, value, mask, layout, |id, v, m| match id {
                R_CTRLA => {
                    if v & SWRST != 0 {
                        let pins = s.pins;
                        *s = State::RESET;
                        s.pins = pins;
                    } else {
                        let writable = if protected { ENABLE } else { ENABLE | CKSEL };
                        s.ctrla = merge(s.ctrla, v, m & writable);
                    }
                }
                R_NMICTRL => s.nmictrl = v & 0x1f,
                R_NMIFLAG => {
                    if v & 1 != 0 {
                        s.nmiflag = false;
                    }
                }
                R_EVCTRL if !protected => s.evctrl = merge(s.evctrl, v, m) & 0xffff,
                R_INTENCLR => s.inten &= !v,
                R_INTENSET => s.inten |= v & 0xffff,
                R_INTFLAG => s.intflag &= !v,
                R_ASYNCH if !protected => s.asynch = merge(s.asynch, v, m) & 0xffff,
                R_CONFIG0 if !protected => s.config[0] = merge(s.config[0], v, m),
                R_CONFIG1 if !protected => s.config[1] = merge(s.config[1], v, m),
                R_DEBOUNCEN if !protected => s.debouncen = merge(s.debouncen, v, m) & 0xffff,
                R_DPRESCALER if !protected => {
                    s.dprescaler = merge(s.dprescaler, v, m) & 0x0001_00ff;
                }
                _ => {}
            });
            s.levels();
            (s.nmiflag, s.event_levels())
        };
        ctx.drive(0, Level::from_bool(nmi.0));
        Eic::drive_events(ctx, nmi.1);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &IRQS
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        s.intflag & s.inten
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        if port == "nmi" {
            return Some(NMI_INPUT);
        }
        let n: u32 = port.strip_prefix("extint")?.parse().ok()?;
        (n < 16 && alloc::format!("extint{n}") == port).then_some(n)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let nmi = {
            let mut s = self.state.lock();
            let bit = 1 << line;
            let was = s.pins & bit != 0;
            let now = level.is_high();
            if now {
                s.pins |= bit;
            } else {
                s.pins &= !bit;
            }
            if line == NMI_INPUT {
                if State::fires(s.nmictrl & 7, was, now) {
                    s.nmiflag = true;
                }
            } else if s.enabled() && State::fires(s.sense(line), was, now) {
                s.intflag |= bit;
                let sense = s.sense(line);
                if s.evctrl & bit != 0 && sense != SENSE_HIGH && sense != SENSE_LOW {
                    ctx.pulse(L_EV + line);
                }
            }
            (s.nmiflag, s.event_levels())
        };
        ctx.drive(0, Level::from_bool(nmi.0));
        Eic::drive_events(ctx, nmi.1);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let (nmi, events) = {
            let s = self.state.lock();
            (s.nmiflag, s.event_levels())
        };
        ctx.drive(0, Level::from_bool(nmi));
        Eic::drive_events(ctx, events);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let pins = s.pins;
        *s = State::RESET;
        s.pins = pins;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla,
            s.nmictrl,
            u32::from(s.nmiflag),
            s.evctrl,
            s.inten,
            s.intflag,
            s.asynch,
            s.config[0],
            s.config[1],
            s.debouncen,
            s.dprescaler,
            s.pins,
        ] {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            ctrla: r.read_u32()? & (ENABLE | CKSEL),
            nmictrl: r.read_u32()? & 0x1f,
            nmiflag: r.read_u32()? & 1 != 0,
            evctrl: r.read_u32()? & 0xffff,
            inten: r.read_u32()? & 0xffff,
            intflag: r.read_u32()? & 0xffff,
            asynch: r.read_u32()? & 0xffff,
            config: [r.read_u32()?, r.read_u32()?],
            debouncen: r.read_u32()? & 0xffff,
            dprescaler: r.read_u32()? & 0x0001_00ff,
            pins: r.read_u32()? & 0x1_ffff,
        };
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.eic` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x EIC: sixteen external interrupt lines and the NMI, edge or level sensed",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Eic>> {
    periph::build(props, |_, _| {
        Ok(Eic {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &IRQS)
        .port_bank(alloc::string::String::from("extint"), PortDir::In, 16)
        .port("nmi", PortDir::In)
        .port("nmi-out", PortDir::Out)
        .port_bank(alloc::string::String::from("ev-extint"), PortDir::Out, 16)
);

#[cfg(test)]
mod tests {
    use super::*;

    fn eic() -> Block<Eic> {
        build(&Props::new()).unwrap()
    }

    fn pin(e: &Block<Eic>, line: u32, high: bool) {
        e.shared().run(|p, ctx| p.set_input(ctx, line, Level::from_bool(high)));
    }

    #[test]
    fn event_outputs_pulse_on_edges_and_follow_levels() {
        let e = eic();
        // EXTINT2 rising, EXTINT3 high level; both event outputs on.
        e.poke(0x1c, SENSE_RISE << 8 | SENSE_HIGH << 12);
        e.poke(0x08, 1 << 2 | 1 << 3);
        e.poke_n(0x00, 1, ENABLE);
        let drives = e.shared().run(|p, ctx| {
            p.set_input(ctx, 2, Level::High);
            p.set_input(ctx, 3, Level::High);
            alloc::format!("{ctx:?}")
        });
        assert!(drives.contains("(3, High), (3, Low)"), "a pulse on ev-extint2: {drives}");
        assert_eq!(e.peripheral().state.lock().event_levels(), 1 << 3);
    }

    #[test]
    fn a_rising_edge_sets_the_flag_and_raises_the_lines_interrupt() {
        let e = eic();
        // EXTINT4 rising (CONFIG0 bits 18:16), enabled.
        e.poke(0x1c, SENSE_RISE << 16);
        e.poke(0x10, 1 << 4);
        e.poke_n(0x00, 1, ENABLE);
        e.poke(0x1c, 0);
        assert_eq!(e.peek(0x1c), SENSE_RISE << 16, "CONFIG is enable-protected");
        pin(&e, 4, true);
        assert_eq!(e.peek(0x14), 1 << 4);
        assert_eq!(e.irq(), 1 << 4);
        e.poke(0x14, 1 << 4);
        assert_eq!(e.irq(), 0, "cleared, and the level alone does not set it");
        pin(&e, 4, false);
        assert_eq!(e.peek(0x14), 0);
    }

    #[test]
    fn a_level_sense_sets_the_flag_again_while_the_level_holds() {
        let e = eic();
        // EXTINT9 low (CONFIG1 bits 6:4).
        e.poke(0x20, SENSE_LOW << 4);
        e.poke_n(0x00, 1, ENABLE);
        assert_eq!(e.peek(0x14), 1 << 9, "the pin is low already");
        e.poke(0x14, 1 << 9);
        assert_eq!(e.peek(0x14), 1 << 9, "and still is");
        pin(&e, 9, true);
        e.poke(0x14, 1 << 9);
        assert_eq!(e.peek(0x14), 0);
    }

    #[test]
    fn the_nmi_needs_only_its_sense() {
        let e = eic();
        e.poke_n(0x01, 1, SENSE_FALL);
        pin(&e, NMI_INPUT, true);
        pin(&e, NMI_INPUT, false);
        assert_eq!(e.peek_n(0x02, 2), 1);
        e.poke_n(0x02, 2, 1);
        assert_eq!(e.peek_n(0x02, 2), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = eic();
        a.poke(0x1c, 0x0001_2345);
        a.poke_n(0x00, 1, ENABLE);
        pin(&a, 3, true);
        let b = eic();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x38), 1 << 3);
    }
}
