//! The SAM D5x watchdog timer (`samd51.wdt`; DS60001507N §20).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `ENABLE` (1), `WEN` (2), `ALWAYSON` (7) |
//! | `0x01` | `CONFIG`: `PER` (3:0), `WINDOW` (7:4); reset `0xbb` |
//! | `0x02` | `EWCTRL`: `EWOFFSET` (3:0); reset `0x0b` |
//! | `0x04`, `0x05`, `0x06` | `INTENCLR`, `INTENSET`, `INTFLAG`: `EW` (0) |
//! | `0x08` | `SYNCBUSY`: always zero |
//! | `0x0c` | `CLEAR`: write `0xa5` |
//!
//! The counter runs on `CLK_WDT_OSC`, the 1.024 kHz output of OSCULP32K
//! (§20.5.3): one of its cycles is 32 ticks of the object's `clock`, which a
//! board gives as the 32.768 kHz oscillator itself — a domain that coarse
//! would hold every scheduling round to a millisecond. A period field *n* is
//! `8 << n` cycles (8 ms to 16 s, §20.8.2).
//!
//! * **Normal mode**: the watchdog resets the system `PER` cycles after it
//!   was last cleared, and raises the early warning `EWOFFSET` cycles after.
//! * **Window mode** (`WEN`): a closed window of `WINDOW` cycles, in which a
//!   clear resets the system, then an open window of `PER` cycles; the early
//!   warning comes at the start of the open window (§20.6.2.5).
//! * Writing anything but `0xa5` to `CLEAR` "will issue an immediate system
//!   reset" (§20.6.2.4).
//!
//! `CTRLA` except `ENABLE`, `CONFIG` and `EWCTRL` are enable-protected, and
//! with `ALWAYSON` the watchdog cannot be disabled until a reset. The
//! configurable reset values the part loads from the NVM user row after a
//! power-on (§20.6.2.2) are not loaded: the watchdog comes up disabled, as a
//! factory user row leaves it.
//!
//! A reset is the `reset` output going high, which a board wires to
//! `samd51.rstc`'s `wdt` input; the machine reset that follows puts it back
//! low.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/wdt.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.wdt";
const STATE_VERSION: u32 = 1;

const ENABLE: u32 = 1 << 1;
const WEN: u32 = 1 << 2;
const ALWAYSON: u32 = 1 << 7;
const EW: u32 = 1;
const KEY: u32 = 0xa5;

/// Ticks of the 32.768 kHz clock in one cycle of `CLK_WDT_OSC`.
const TICKS_PER_CYCLE: u64 = 32;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    config: u32,
    ewctrl: u32,
    ints: Ints,
    /// The tick of the last clear (or of the enable).
    start: u64,
    /// The early warning of this period has been raised.
    warned: bool,
    /// The reset output is high.
    fired: bool,
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            config: 0xbb,
            ewctrl: 0x0b,
            ints: Ints::default(),
            start: tick,
            warned: false,
            fired: false,
            tick,
        }
    }

    fn enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    fn window(&self) -> bool {
        self.ctrla & WEN != 0
    }

    /// Clock ticks in a period field's `8 << n` cycles of 1.024 kHz.
    fn cycles(field: u32) -> u64 {
        (8 << (field & 0xf).min(11)) * TICKS_PER_CYCLE
    }

    /// Cycles from a clear to the reset.
    fn timeout(&self) -> u64 {
        let per = State::cycles(self.config);
        if self.window() {
            State::cycles(self.config >> 4) + per
        } else {
            per
        }
    }

    /// Cycles from a clear to the early warning.
    fn warning(&self) -> u64 {
        if self.window() {
            State::cycles(self.config >> 4)
        } else {
            State::cycles(self.ewctrl)
        }
    }

    fn next(&self) -> Option<u64> {
        if !self.enabled() || self.fired {
            return None;
        }
        let reset = self.start + self.timeout();
        let at = if !self.warned && self.warning() < self.timeout() {
            (self.start + self.warning()).min(reset)
        } else {
            reset
        };
        Some(at.max(self.tick + 1))
    }
}

/// A SAM D5x WDT.
#[derive(Debug)]
pub struct Wdt {
    state: Mutex<State>,
}

impl Wdt {
    fn fire(s: &mut State, ctx: &mut Ctx<'_>) {
        if !s.fired {
            s.fired = true;
            ctx.drive(0, Level::High);
        }
    }

    /// Whether the reset output is high, for a test.
    #[must_use]
    pub fn fired(&self) -> bool {
        self.state.lock().fired
    }
}

impl Peripheral for Wdt {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§20.5.8).
        periph::exempt_ranges(offset, &[(0x06, 0x07)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            0x00 => s.ctrla | s.config << 8 | s.ewctrl << 16,
            0x04 => s.ints.en | s.ints.en << 8 | s.ints.flag << 16,
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            0x00 => {
                if mask & 0xff != 0 {
                    let v = value & 0x86;
                    if s.enabled() {
                        // Only ENABLE may change, and not while ALWAYSON.
                        if v & ENABLE == 0 && s.ctrla & ALWAYSON == 0 {
                            s.ctrla &= !ENABLE;
                        }
                    } else {
                        s.ctrla = v;
                        if s.enabled() {
                            s.start = s.tick;
                            s.warned = false;
                        }
                    }
                }
                if !s.enabled() {
                    if mask & 0xff00 != 0 {
                        s.config = value >> 8 & 0xff;
                    }
                    if mask & 0x00ff_0000 != 0 {
                        s.ewctrl = value >> 16 & 0x0f;
                    }
                }
            }
            0x04 => {
                if mask & 0xff != 0 {
                    s.ints.clear_enable(value & EW);
                }
                if mask & 0xff00 != 0 {
                    s.ints.set_enable(value >> 8, EW);
                }
                if mask & 0x00ff_0000 != 0 {
                    s.ints.ack(value >> 16 & EW);
                }
            }
            0x0c if mask & 0xff != 0 => {
                let key = value & 0xff;
                if key != KEY {
                    Wdt::fire(&mut s, ctx);
                } else if s.enabled() {
                    if s.window() && s.tick < s.start + State::cycles(s.config >> 4) {
                        // A clear in the closed window.
                        Wdt::fire(&mut s, ctx);
                    } else {
                        s.start = s.tick;
                        s.warned = false;
                    }
                }
            }
            _ => {}
        }
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn outputs(&self) -> &[&'static str] {
        &["reset"]
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        ctx.drive(0, Level::from_bool(self.state.lock().fired));
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.ctrla)?;
        w.write_u32(s.config)?;
        w.write_u32(s.ewctrl)?;
        s.ints.save(w)?;
        w.write_u64(s.start)?;
        w.write_bool(s.warned)?;
        w.write_bool(s.fired)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & 0x86;
        s.config = r.read_u32()? & 0xff;
        s.ewctrl = r.read_u32()? & 0x0f;
        s.ints = Ints::load(r, EW)?;
        s.start = r.read_u64()?;
        s.warned = r.read_bool()?;
        s.fired = r.read_bool()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        self.state.lock().next()
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        match s.next() {
            Some(at) if at <= to => {
                s.tick = at;
                if !s.warned && at == s.start + s.warning() && s.warning() < s.timeout() {
                    s.warned = true;
                    s.ints.flag |= EW;
                }
                if at >= s.start + s.timeout() {
                    Wdt::fire(&mut s, ctx);
                }
            }
            _ => s.tick = to,
        }
    }
}

/// The `samd51.wdt` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x watchdog: normal and window modes on the 1.024 kHz CLK_WDT_OSC, early warning, the reset output",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Wdt>> {
    periph::build(props, |_, _| {
        Ok(Wdt {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN]).port("reset", PortDir::Out)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn wdt() -> Block<Wdt> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn normal_mode_warns_then_resets_unless_cleared() {
        let w = wdt();
        // PER = 1 (16 cycles), EWOFFSET = 0 (8 cycles).
        w.poke_n(0x01, 1, 0x01);
        w.poke_n(0x02, 1, 0x00);
        w.poke_n(0x05, 1, EW);
        w.poke_n(0x00, 1, ENABLE);
        periph::run_for(&w, 8 * TICKS_PER_CYCLE);
        assert_eq!(w.irq(), 1, "the early warning");
        w.poke_n(0x0c, 1, KEY);
        periph::run_for(&w, 16 * TICKS_PER_CYCLE - 1);
        assert!(!w.peripheral().fired(), "cleared in time");
        periph::run_for(&w, 1);
        assert!(w.peripheral().fired());
    }

    #[test]
    fn a_wrong_key_resets_at_once() {
        let w = wdt();
        w.poke_n(0x00, 1, ENABLE);
        w.poke_n(0x0c, 1, 0x5a);
        assert!(w.peripheral().fired());
        w.reset(ResetKind::Warm);
        assert!(!w.peripheral().fired());
        assert_eq!(w.peek_n(0, 1), 0, "disabled after the reset");
    }

    #[test]
    fn a_clear_in_the_closed_window_resets() {
        let w = wdt();
        // WINDOW = 0 (8 cycles closed), PER = 0 (8 open).
        w.poke_n(0x01, 1, 0x00);
        w.poke_n(0x00, 1, ENABLE | WEN);
        periph::run_for(&w, 4 * TICKS_PER_CYCLE);
        w.poke_n(0x0c, 1, KEY);
        assert!(w.peripheral().fired());
    }

    #[test]
    fn configuration_is_enable_protected_and_alwayson_sticks() {
        let w = wdt();
        w.poke_n(0x00, 1, ENABLE | ALWAYSON);
        w.poke_n(0x01, 1, 0x00);
        assert_eq!(w.peek_n(0x01, 1), 0xbb);
        w.poke_n(0x00, 1, 0);
        assert_eq!(w.peek_n(0x00, 1), ENABLE | ALWAYSON);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = wdt();
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, 100);
        let b = wdt();
        periph::round_trip(&a, &b);
        assert_eq!(b.current_tick(), a.current_tick());
    }
}
