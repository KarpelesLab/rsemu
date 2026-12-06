//! The SAM D5x peripheral access controller (`samd51.pac`; DS60001507N
//! §27).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `WRCTRL`: `PERID` (15:0), `KEY` (23:16): 0 none, 1 clear, 2 set, 3 set and lock |
//! | `0x04` | `EVCTRL`: `ERREO` |
//! | `0x08`, `0x09` | `INTENCLR`, `INTENSET`: `ERR` |
//! | `0x10` | `INTFLAGAHB`: the AHB clients' errors, write one to clear |
//! | `0x14`…`0x20` | `INTFLAGA`…`INTFLAGD`: one bit per peripheral, set by an access error, write one to clear |
//! | `0x34`…`0x40` | `STATUSA`…`STATUSD`: one bit per peripheral, set while it is write-protected |
//!
//! # Protection
//!
//! `WRCTRL` keeps the protection state the way §27.5.2.4 describes it:
//! `PERID` is 32 × bridge + the peripheral's index on it (the DFP's `ID_*`
//! numbers), `CLR` unprotects, `SET` protects, `SETLCK` protects until the
//! next reset. `STATUSx` read it back, starting from their reset values
//! (§27.7): the DSU protected, and bit 16 of `STATUSA`, which names no
//! peripheral, set. §27.5.2.5's errors all set the PAC's
//! own flag (`INTFLAGA.PAC`) and change nothing: a store to `WRCTRL` that is
//! not a whole word, an unknown key or `PERID`, a `SET` of a protected
//! peripheral or a `CLR` of an unprotected one (the "double write"
//! checks), a `SETLCK` of a protected one, and anything aimed at a locked
//! one.
//!
//! # Enforcement
//!
//! A protected peripheral refuses a CPU or DMA store: "data will not be
//! written and peripheral returns an access error. The corresponding
//! interrupt flag bit in the INTFLAGn register will be set" (§27.5.2.3).
//! The access error is a bus fault here ([`BusError::Protected`]), which the
//! core takes as a BusFault or HardFault. The check is made by the
//! peripheral's own register decode ([`periph`]), not by a region in front
//! of it: a block given `pac = pac` and its `perid` asks [`Pac::protected`]
//! on every store and reports a refusal through [`Pac::report`], and each
//! class says which of its registers its chapter leaves unprotected
//! ([`periph::Peripheral::pac_exempt`] — an `INTFLAG`, a SERCOM's `DATA`, a
//! TC's compare registers, …), so firmware can still acknowledge an
//! interrupt of a locked block. A debugger's store is never refused
//! (§27.4.8). Doing it in the decode keeps RAM and flash out of it entirely:
//! no filter sits in any memory path, and only peripheral stores pay a
//! lookup.
//!
//! **Not modelled**: `INTFLAGAHB` (the bridges' and AHB clients' errors for
//! an access to an address nothing answers) never sets, because an
//! unassigned access is the address space's fault and never reaches a
//! device; the synchronised-write and illegal-register errors never occur,
//! because no write is ever waiting for synchronisation here and an
//! unimplemented register reads zero.
//!
//! The output `ev-accerr` is the event generator `PAC_ACCERR`: with
//! `EVCTRL.ERREO` set, each access error that raises a flag — a refused store, or an illegal
//! `WRCTRL` write — pulses it (§27.5.2.7).
//!
//! Sources: the DS section above; offsets, key values, reset values and the
//! `ID_*` peripheral identifiers from the SAMD51 DFP's `component/pac.h`
//! and `samd51j20a.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use alloc::sync::{Arc, Weak};

use crate::core::device::{DeviceClass, Export, ExportId, ResetKind};
#[cfg(any(doc, test))]
use crate::core::error::BusError;
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, Shared};

const CLASS_NAME: &str = "samd51.pac";
const STATE_VERSION: u32 = 2;

/// What a `samd51.pac` publishes for the blocks it guards: the
/// `Arc<periph::Shared<Pac>>` their `pac` link resolves to.
pub const PAC_PORT: ExportId = ExportId(0x5600);

/// `STATUSA`…`STATUSD` at reset.
const STATUS_RESET: [u32; 4] = [0x1_0000, 0x02, 0, 0];

/// The PAC's own bit in `INTFLAGA`: its own register errors.
const PAC_FLAG: u32 = 1;

// WRCTRL.KEY.
const KEY_OFF: u32 = 0;
const KEY_CLR: u32 = 1;
const KEY_SET: u32 = 2;
const KEY_SETLCK: u32 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    evctrl: u32,
    inten: u32,
    status: [u32; 4],
    locked: [u32; 4],
    flags: [u32; 4],
    ahb: u32,
}

impl State {
    const RESET: State = State {
        evctrl: 0,
        inten: 0,
        status: STATUS_RESET,
        locked: [0; 4],
        flags: [0; 4],
        ahb: 0,
    };

    /// A `WRCTRL` store of `value`: whether it was legal.
    fn wrctrl(&mut self, value: u32) -> bool {
        let perid = value & 0xffff;
        let key = value >> 16 & 0xff;
        let (word, bit) = ((perid / 32) as usize, 1 << (perid % 32));
        if key == KEY_OFF {
            return true;
        }
        if word >= 4 || key > KEY_SETLCK || self.locked[word] & bit != 0 {
            return false;
        }
        let protected = self.status[word] & bit != 0;
        match key {
            KEY_CLR if protected => self.status[word] &= !bit,
            KEY_SET | KEY_SETLCK if !protected => {
                self.status[word] |= bit;
                if key == KEY_SETLCK {
                    self.locked[word] |= bit;
                }
            }
            _ => return false,
        }
        true
    }
}

/// A SAM D5x PAC.
#[derive(Debug)]
pub struct Pac {
    state: Mutex<State>,
    /// The shared half, for [`PAC_PORT`].
    me: Mutex<Weak<Shared<Pac>>>,
}

impl Pac {
    /// Whether peripheral `perid` is write-protected.
    #[must_use]
    pub fn protected(&self, perid: u32) -> bool {
        let s = self.state.lock();
        s.status.get((perid / 32) as usize).is_some_and(|w| w >> (perid % 32) & 1 != 0)
    }

    /// Peripheral `perid` refused an access: raise its flag in `INTFLAGn`,
    /// and the `ACCERR` event if `ERREO` is set.
    pub fn report(&self, ctx: &mut Ctx<'_>, perid: u32) {
        let mut s = self.state.lock();
        if let Some(w) = s.flags.get_mut((perid / 32) as usize) {
            *w |= 1 << (perid % 32);
        }
        if s.evctrl & 1 != 0 {
            ctx.pulse(0);
        }
    }
}

impl Peripheral for Pac {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        *self.me.lock() = Arc::downgrade(shared);
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            0x04 => s.evctrl,
            0x08 => s.inten | s.inten << 8,
            0x10 => s.ahb,
            o @ 0x14..=0x20 => s.flags[((o - 0x14) / 4) as usize],
            o @ 0x34..=0x40 => s.status[((o - 0x34) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            // "Only word-wise writes to the WRCTRL register will effectively
            // change the access protection" (§27.5.2.5).
            0x00 => {
                if mask != u32::MAX || !s.wrctrl(value) {
                    s.flags[0] |= PAC_FLAG;
                    if s.evctrl & 1 != 0 {
                        ctx.pulse(0);
                    }
                }
            }
            0x04 if mask & 0xff != 0 => s.evctrl = value & 1,
            0x08 => {
                if mask & 0xff != 0 && value & 1 != 0 {
                    s.inten = 0;
                }
                if mask & 0xff00 != 0 && value >> 8 & 1 != 0 {
                    s.inten = 1;
                }
            }
            0x10 => s.ahb &= !(value & mask & 0x7fff),
            o @ 0x14..=0x20 => s.flags[((o - 0x14) / 4) as usize] &= !(value & mask),
            _ => {}
        }
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // WRCTRL, INTFLAGAHB and INTFLAGn (§27.4.8).
        periph::exempt_ranges(offset, &[(0x00, 0x04), (0x10, 0x24)])
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        u32::from(s.inten != 0 && (s.ahb != 0 || s.flags.iter().any(|f| *f != 0)))
    }

    fn steady(&self, _offset: u32) -> bool {
        true
    }

    fn outputs(&self) -> &[&'static str] {
        &["ev-accerr"]
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        ctx.drive(0, crate::core::wire::Level::Low);
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which != PAC_PORT {
            return None;
        }
        let me = self.me.lock().upgrade()?;
        Some(Export::Opaque(me))
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.evctrl)?;
        w.write_u32(s.inten)?;
        for v in s.status.iter().chain(&s.locked).chain(&s.flags) {
            w.write_u32(*v)?;
        }
        w.write_u32(s.ahb)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.evctrl = r.read_u32()? & 1;
        s.inten = r.read_u32()? & 1;
        for v in s.status.iter_mut().chain(s.locked.iter_mut()).chain(s.flags.iter_mut()) {
            *v = r.read_u32()?;
        }
        s.ahb = r.read_u32()? & 0x7fff;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pac` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PAC: write protection per peripheral, enforced by the blocks that name it, \
              and the access-error flags",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pac>> {
    periph::build(props, |_, _| {
        Ok(Pac {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            me: Mutex::with_rank(LockRank::WIRE, Weak::new()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .port("ev-accerr", crate::machine::validate::PortDir::Out)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    /// SERCOM2 is peripheral 9 on bridge B: PERID 41.
    const SERCOM2: u32 = 41;

    #[test]
    fn an_access_error_is_an_event_with_erreo() {
        let p = build(&Props::new()).unwrap();
        let quiet = p.shared().run(|p, ctx| {
            p.report(ctx, 41);
            alloc::format!("{ctx:?}")
        });
        assert!(!quiet.contains("High"), "ERREO off: {quiet}");
        p.poke(0x04, 1);
        let loud = p.shared().run(|p, ctx| {
            p.report(ctx, 41);
            alloc::format!("{ctx:?}")
        });
        assert!(loud.contains("(0, High), (0, Low)"), "ev-accerr pulsed: {loud}");
    }

    #[test]
    fn set_clear_and_lock_follow_wrctrl() {
        let p = build(&Props::new()).unwrap();
        assert_eq!(p.peek(0x34), 0x1_0000);
        p.poke(0x00, KEY_SET << 16 | SERCOM2);
        assert!(p.peripheral().protected(SERCOM2));
        assert_eq!(p.peek(0x38), 0x02 | 1 << 9);
        p.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert!(!p.peripheral().protected(SERCOM2));
        assert_eq!(p.peek(0x14), 0, "no error so far");
        p.poke(0x00, KEY_SETLCK << 16 | SERCOM2);
        p.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert!(p.peripheral().protected(SERCOM2), "locked until reset");
        assert_eq!(p.peek(0x14) & PAC_FLAG, PAC_FLAG, "a write to a locked protection");
        p.reset(ResetKind::Warm);
        assert!(!p.peripheral().protected(SERCOM2));
    }

    #[test]
    fn wrctrl_errors_set_the_pac_flag_and_change_nothing() {
        let p = build(&Props::new()).unwrap();
        let errs = |p: &Block<Pac>| {
            let e = p.peek(0x14) & PAC_FLAG;
            p.poke(0x14, PAC_FLAG);
            e
        };
        // The DSU (33) starts protected: a second SET is a double write.
        p.poke(0x00, KEY_SET << 16 | 33);
        assert_eq!(errs(&p), PAC_FLAG);
        p.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert_eq!(errs(&p), PAC_FLAG, "a double clear");
        p.poke_n(0x00, 2, SERCOM2);
        assert_eq!(errs(&p), PAC_FLAG, "a halfword store");
        p.poke(0x00, 7 << 16 | SERCOM2);
        assert_eq!(errs(&p), PAC_FLAG, "an unknown key");
        p.poke(0x00, KEY_OFF << 16 | SERCOM2);
        assert_eq!(errs(&p), 0);
        assert!(!p.peripheral().protected(SERCOM2));
    }

    #[test]
    fn a_report_raises_the_flag_and_the_interrupt() {
        let p = build(&Props::new()).unwrap();
        p.shared().run(|p, ctx| p.report(ctx, SERCOM2));
        assert_eq!(p.peek(0x18), 1 << 9);
        assert_eq!(p.irq(), 0, "ERR not enabled");
        p.poke_n(0x09, 1, 1);
        p.shared().refresh_irq();
        assert_eq!(p.irq(), 1);
        p.poke(0x18, 1 << 9);
        assert_eq!(p.irq(), 0);
        // INTFLAGn stay writable under the PAC's own protection.
        assert_eq!(p.peripheral().pac_exempt(0x18), u32::MAX);
        assert_eq!(p.peripheral().pac_exempt(0x04), 0);
    }

    #[test]
    fn a_protected_block_refuses_stores_but_not_its_exempt_registers() {
        use crate::core::space::MemAttrs;
        use crate::dev::samd51::sercom;

        let pac = build(&Props::new()).unwrap();
        let s2 = sercom::build(&Props::new()).unwrap();
        s2.attach_pac(pac.shared(), Some(SERCOM2));
        let regs = s2.region("regs").unwrap();
        let ops = periph::io_of(&regs);
        let store = |at: u64, v: u32, attrs| ops.write(at, &v.to_le_bytes(), attrs);
        assert!(store(0x0c, 0x55, MemAttrs::DEFAULT).is_ok(), "unprotected: BAUD lands");
        pac.poke(0x00, KEY_SET << 16 | SERCOM2);
        assert_eq!(store(0x0c, 0x66, MemAttrs::DEFAULT), Err(BusError::Protected));
        assert_eq!(s2.peek_n(0x0c, 2), 0x55, "the write is discarded");
        assert_eq!(pac.peek(0x18), 1 << 9, "INTFLAGB.SERCOM2");
        // INTFLAG and DATA stay writable; a debugger is never refused.
        assert!(ops.write(0x18, &[0xff], MemAttrs::DEFAULT).is_ok());
        assert!(store(0x28, 0x41, MemAttrs::DEFAULT).is_ok());
        assert!(store(0x0c, 0x77, MemAttrs::DEBUG).is_ok());
        assert_eq!(s2.peek_n(0x0c, 2), 0x77);
        pac.poke(0x00, KEY_CLR << 16 | SERCOM2);
        assert!(store(0x0c, 0x88, MemAttrs::DEFAULT).is_ok());
        assert_eq!(s2.peek_n(0x0c, 2), 0x88);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x00, KEY_SETLCK << 16 | 70);
        a.shared().run(|p, ctx| p.report(ctx, 70));
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert!(b.peripheral().protected(70));
        assert_eq!(b.peek(0x1c), 1 << 6);
    }
}
