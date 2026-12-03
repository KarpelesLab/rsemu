//! An RP2350 PLL (`PLL_SYS`, `PLL_USB`; datasheet §8.6).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CS` | `REFDIV`, `BYPASS`, read-only `LOCK`, write-one-to-clear `LOCK_N` |
//! | `0x04` | `PWR` | `PD`, `DSMPD`, `POSTDIVPD`, `VCOPD`; resets to all powered down |
//! | `0x08` | `FBDIV_INT` | the feedback divisor |
//! | `0x0c` | `PRIM` | `POSTDIV1`, `POSTDIV2` |
//! | `0x10`–`0x1c` | `INTR`/`INTE`/`INTF`/`INTS` | the `LOCK_N_STICKY` interrupt |
//!
//! # What is modelled
//!
//! * **`CS.LOCK`** reads one while the VCO is powered (`PWR.PD` and
//!   `PWR.VCOPD` both clear), `REFDIV` is not zero and `FBDIV_INT` is inside
//!   the 16–320 the datasheet allows. It asserts in the same write that makes
//!   that true: the lock time is not modelled. pico-sdk's `pll_init` loads
//!   `CS` and `FBDIV_INT`, clears the two power-down bits and spins on
//!   `LOCK`; the boot ROM's USB boot path wants 255 consecutive reads of it.
//! * **The output**, published as a multiple of the reference input (see
//!   [`clksrc`]): `FBDIV / (REFDIV × POSTDIV1 ×
//!   POSTDIV2)` once locked with the post dividers powered, exactly. With
//!   `BYPASS` set it is the reference itself, `1`. Otherwise nothing.
//!   `rp.clocks` turns that into hertz and into the rate of whichever clock
//!   domains are muxed to this PLL.
//! * The `irq` output is `INTS`.
//!
//! # What is not
//!
//! * **The VCO's 750–1600 MHz range is not checked**: the block is not told
//!   its reference frequency, and an out-of-range VCO locks.
//! * **Lock is never lost**, so `CS.LOCK_N` and `INTR.LOCK_N_STICKY` never
//!   set by themselves; `INTF` is the only way to raise the interrupt.
//! * A post divider of zero is undefined on the part and gives no output
//!   here. `PWR.DSMPD` is storage.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.PLL_SYS`/`PLL_USB` (bits 14 and
//! 15; [`resetin`]), which `pll_init` pulses before
//! it programs anything. Its rising edge puts every register back to its
//! reset value — powered down, so **the output stops** and the clock
//! generators are told so — and drops `irq`; a held block reads zero (so
//! `CS.LOCK` reads clear, which is what `pll_init`'s "already configured?"
//! check sees on a first boot) and drops writes. A generator still running
//! from a PLL that is reset loses its clock, as it does on the part.
//!
//! Sources: the RP2350 datasheet §8.6; pico-sdk `hardware/regs/pll.h` and
//! `hardware_pll/pll.c` (BSD-3-Clause) for the masks and for what firmware
//! polls.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::clock::Rational;
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::dev::rp2::clksrc::{self, ClockSource, IRQ_PIN, IrqOut, STOPPED};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "rp.pll";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

const CS: u64 = 0x00;
const PWR: u64 = 0x04;
const FBDIV_INT: u64 = 0x08;
const PRIM: u64 = 0x0c;
const INTR: u64 = 0x10;
const INTE: u64 = 0x14;
const INTF: u64 = 0x18;
const INTS: u64 = 0x1c;

const CS_LOCK: u32 = 1 << 31;
const CS_LOCK_N: u32 = 1 << 30;
const CS_BYPASS: u32 = 1 << 8;
const CS_REFDIV: u32 = 0x3f;
/// The read/write part of `CS`.
const CS_RW: u32 = CS_BYPASS | CS_REFDIV;

const PWR_MASK: u32 = 0x2d;
const PWR_VCOPD: u32 = 1 << 5;
const PWR_POSTDIVPD: u32 = 1 << 3;
const PWR_PD: u32 = 1 << 0;

const FBDIV_MASK: u32 = 0xfff;
const PRIM_MASK: u32 = 0x0007_7000;

/// `INTR`/`INTE`/`INTF`/`INTS`: `LOCK_N_STICKY`.
const INT_MASK: u32 = 1;

/// The feedback divisors the datasheet allows (§8.6.5, `CS`).
const FBDIV_RANGE: core::ops::RangeInclusive<u32> = 16..=320;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `CS` less `LOCK`, which is derived. `LOCK_N` is kept so that the
    /// snapshot has a place for it should lock loss ever be modelled.
    cs: u32,
    pwr: u32,
    fbdiv: u32,
    prim: u32,
    inte: u32,
    intf: u32,
}

impl State {
    const POWER_ON: State = State {
        cs: 1,
        pwr: PWR_MASK,
        fbdiv: 0,
        prim: PRIM_MASK,
        inte: 0,
        intf: 0,
    };

    fn locked(&self) -> bool {
        self.pwr & (PWR_PD | PWR_VCOPD) == 0
            && self.cs & CS_REFDIV != 0
            && FBDIV_RANGE.contains(&self.fbdiv)
    }

    /// The raw interrupt: `LOCK_N_STICKY`, which follows `CS.LOCK_N`.
    fn intr(&self) -> u32 {
        u32::from(self.cs & CS_LOCK_N != 0)
    }

    fn ints(&self) -> u32 {
        (self.intr() & self.inte) | self.intf
    }

    /// The output as a multiple of the reference input.
    fn factor(&self) -> Rational {
        if self.pwr & PWR_PD != 0 {
            return STOPPED;
        }
        if self.cs & CS_BYPASS != 0 {
            return Rational::ONE;
        }
        if !self.locked() || self.pwr & PWR_POSTDIVPD != 0 {
            return STOPPED;
        }
        let refdiv = u64::from(self.cs & CS_REFDIV);
        let post1 = u64::from((self.prim >> 16) & 7);
        let post2 = u64::from((self.prim >> 12) & 7);
        clksrc::ratio(u64::from(self.fbdiv), refdiv * post1 * post2)
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    source: Arc<ClockSource>,
    irq: IrqOut,
    /// The `RESETS` line.
    reset: ResetInput,
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        *self.state.lock() = State::POWER_ON;
        self.refresh();
    }
}

impl Registers {
    /// Publish the output and drive `irq`. No lock held on entry.
    fn refresh(&self) {
        let state = *self.state.lock();
        self.irq.drive(state.ints() != 0);
        self.source.publish(state.factor());
    }
}

impl RegBlock for Registers {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let state = *self.state.lock();
        Ok(match offset {
            CS => state.cs | if state.locked() { CS_LOCK } else { 0 },
            PWR => state.pwr,
            FBDIV_INT => state.fbdiv,
            PRIM => state.prim,
            INTR => state.intr(),
            INTE => state.inte,
            INTF => state.intf,
            INTS => state.ints(),
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        {
            let mut state = self.state.lock();
            match offset {
                CS => {
                    let rw = op.apply(state.cs, wdata) & CS_RW;
                    // `LOCK_N` is write-one-to-clear: the written ones clear
                    // it whichever alias carried them (`alias`).
                    let lock_n = state.cs & CS_LOCK_N & !wdata;
                    state.cs = rw | lock_n;
                }
                PWR => state.pwr = op.apply(state.pwr, wdata) & PWR_MASK,
                FBDIV_INT => state.fbdiv = op.apply(state.fbdiv, wdata) & FBDIV_MASK,
                PRIM => state.prim = op.apply(state.prim, wdata) & PRIM_MASK,
                INTE => state.inte = op.apply(state.inte, wdata) & INT_MASK,
                INTF => state.intf = op.apply(state.intf, wdata) & INT_MASK,
                _ => {}
            }
        }
        self.refresh();
        Ok(())
    }
}

/// An RP2350 PLL.
#[derive(Debug)]
pub struct Pll {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Pll {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<Pll> {
        props.reader().finish()?;
        Ok(Pll::default())
    }

    /// The output this PLL publishes: its multiple of the reference input.
    #[must_use]
    pub fn source(&self) -> Arc<ClockSource> {
        Arc::clone(&self.regs.source)
    }
}

impl Default for Pll {
    fn default() -> Pll {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            source: ClockSource::new(STOPPED),
            irq: IrqOut::new(),
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            "pll",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Pll { regs, region }
    }
}

impl Device for Pll {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::POWER_ON;
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let state = *self.regs.state.lock();
        w.write_u32(state.cs)?;
        w.write_u32(state.pwr)?;
        w.write_u32(state.fbdiv)?;
        w.write_u32(state.prim)?;
        w.write_u32(state.inte)?;
        w.write_u32(state.intf)
        // The published output is derived and the `irq` wire is wiring.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let state = State {
            cs: r.read_u32()? & (CS_RW | CS_LOCK_N),
            pwr: r.read_u32()? & PWR_MASK,
            fbdiv: r.read_u32()? & FBDIV_MASK,
            prim: r.read_u32()? & PRIM_MASK,
            inte: r.read_u32()? & INT_MASK,
            intf: r.read_u32()? & INT_MASK,
        };
        *self.regs.state.lock() = state;
        self.regs.refresh();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == ExportId::CLOCK_TREE)
            .then(|| Export::Opaque(Arc::clone(&self.regs.source) as Arc<_>))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        self.regs.irq.connect(port, source)?;
        self.regs.refresh();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh();
        }
    }
}

impl Instance for Pll {}

/// The `rp.pll` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 PLL: REFDIV, FBDIV and the post dividers, a LOCK that follows the power \
              bits, and the output ratio rp.clocks reads",
    properties: &[],
    construct: |props| Ok(Box::new(Pll::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pll::new(props)?)))
}

/// What the validator should know about `rp.pll`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::dev::rp2::clksrc::testing::watch_irq;

    fn read(dev: &Pll, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    pub(crate) fn write(dev: &Pll, offset: u64, value: u32, op: AliasOp) {
        dev.regs
            .write_reg(offset, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    /// pico-sdk's `pll_init`, register for register, asserting its one wait
    /// loop ends. `hardware_pll/pll.c`.
    pub(crate) fn sdk_pll_init(dev: &Pll, refdiv: u32, fbdiv: u32, post1: u32, post2: u32) {
        write(dev, CS, refdiv, AliasOp::Write);
        write(dev, FBDIV_INT, fbdiv, AliasOp::Write);
        assert_eq!(read(dev, CS) & CS_LOCK, 0, "locked before the VCO has power");
        write(dev, PWR, PWR_PD | PWR_VCOPD, AliasOp::Clear);
        assert_ne!(read(dev, CS) & CS_LOCK, 0, "`pll_init` spins on CS.LOCK");
        write(dev, PRIM, (post1 << 16) | (post2 << 12), AliasOp::Write);
        write(dev, PWR, PWR_POSTDIVPD, AliasOp::Clear);
    }

    #[test]
    fn power_on_values_and_no_output() {
        let pll = Pll::default();
        assert_eq!(read(&pll, CS), 1);
        assert_eq!(read(&pll, PWR), 0x2d);
        assert_eq!(read(&pll, FBDIV_INT), 0);
        assert_eq!(read(&pll, PRIM), 0x0007_7000);
        assert!(pll.source().rate().is_zero());
    }

    #[test]
    fn the_sdk_sequence_locks_and_gives_the_exact_ratio() {
        // PLL_SYS on a Pico 2: 12 MHz × 125 = 1500 MHz, / 5 / 2 = 150 MHz.
        let pll = Pll::default();
        sdk_pll_init(&pll, 1, 125, 5, 2);
        assert_eq!(pll.source().rate(), Rational::new(25, 2).unwrap());
        // PLL_USB: × 100 = 1200 MHz, / 5 / 5 = 48 MHz.
        let usb = Pll::default();
        sdk_pll_init(&usb, 1, 100, 5, 5);
        assert_eq!(usb.source().rate(), Rational::integer(4));
        // `pll_deinit`.
        write(&usb, PWR, PWR_MASK, AliasOp::Write);
        assert_eq!(read(&usb, CS) & CS_LOCK, 0);
        assert!(usb.source().rate().is_zero());
    }

    #[test]
    fn no_output_before_the_post_dividers_have_power_and_no_lock_out_of_range() {
        let pll = Pll::default();
        write(&pll, FBDIV_INT, 125, AliasOp::Write);
        write(&pll, PWR, PWR_PD | PWR_VCOPD, AliasOp::Clear);
        assert_ne!(read(&pll, CS) & CS_LOCK, 0);
        assert!(pll.source().rate().is_zero());
        write(&pll, CS, CS_BYPASS, AliasOp::Set);
        assert_eq!(pll.source().rate(), Rational::ONE);
        write(&pll, CS, CS_BYPASS, AliasOp::Clear);
        write(&pll, FBDIV_INT, 15, AliasOp::Write);
        assert_eq!(read(&pll, CS) & CS_LOCK, 0);
        write(&pll, FBDIV_INT, 321, AliasOp::Write);
        assert_eq!(read(&pll, CS) & CS_LOCK, 0);
    }

    #[test]
    fn intf_raises_the_irq() {
        let pll = Pll::default();
        let (_wire, probe) = watch_irq(&pll);
        assert!(!probe.is_high());
        write(&pll, INTE, 1, AliasOp::Write);
        assert!(!probe.is_high());
        write(&pll, INTF, 1, AliasOp::Set);
        assert_eq!(read(&pll, INTS), 1);
        assert_eq!(read(&pll, INTR), 0);
        assert!(probe.is_high());
        write(&pll, INTF, 1, AliasOp::Clear);
        assert!(!probe.is_high());
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Pll::default();
        sdk_pll_init(&saved, 1, 125, 5, 2);
        write(&saved, INTE, 1, AliasOp::Write);
        let restored = Pll::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        assert_eq!(restored.source().rate(), saved.source().rate());
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let pll = Pll::default();
        sdk_pll_init(&pll, 1, 125, 5, 2);
        Device::reset(&pll, ResetKind::Cold);
        assert_eq!(*pll.regs.state.lock(), State::POWER_ON);
        assert!(pll.source().rate().is_zero());
    }


    #[test]
    fn the_resets_line_powers_the_pll_down_and_stops_its_output() {
        use crate::dev::rp2::resetin::testkit as line;

        let pll = Pll::default();
        let (_wire, irq) = watch_irq(&pll);
        // Held from the first cycle, as on the chip: `pll_init` reads `CS`
        // to see whether the PLL is already configured, and gets zero.
        let pin = line::wire(&pll);
        assert_eq!(line::rd(&pll, CS), 0);
        line::wr(&pll, FBDIV_INT, 125);
        line::set(&pin, false);
        assert_eq!(read(&pll, FBDIV_INT), 0, "the held write was dropped");
        assert_eq!(read(&pll, CS), 1);

        sdk_pll_init(&pll, 1, 125, 5, 2);
        write(&pll, INTE, 1, AliasOp::Write);
        write(&pll, INTF, 1, AliasOp::Write);
        assert!(irq.is_high());
        assert_eq!(pll.source().rate(), Rational::new(25, 2).unwrap());

        // `reset_block(RESET_PLL_SYS)`.
        line::set(&pin, true);
        assert!(!irq.is_high());
        assert!(pll.source().rate().is_zero(), "no output from a PLL in reset");
        line::set(&pin, false);
        line::assert_reset_registers(&pll, &Pll::default());
        assert_eq!(read(&pll, PWR), 0x2d);
        assert_eq!(read(&pll, PRIM), 0x0007_7000);
        // And `pll_init` brings it back.
        sdk_pll_init(&pll, 1, 100, 5, 5);
        assert_eq!(pll.source().rate(), Rational::integer(4));
    }
}
