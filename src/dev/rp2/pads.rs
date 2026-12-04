//! The RP2350 pad control blocks (`PADS_BANK0` and `PADS_QSPI`, datasheet
//! §9.11.3 and §9.11.4).
//!
//! One class, `rp.pads`, instantiated twice; `bank` says which register file
//! it is.
//!
//! | `bank = "bank0"` | | `bank = "qspi"` | |
//! | --- | --- | --- | --- |
//! | `0x00` | `VOLTAGE_SELECT` | `0x00` | `VOLTAGE_SELECT` |
//! | `0x04 + 4n` | `GPIOn`, n = 0–47 | `0x04` | `GPIO_QSPI_SCLK` |
//! | `0xc4` | `SWCLK` | `0x08`–`0x14` | `GPIO_QSPI_SD0`–`SD3` |
//! | `0xc8` | `SWD` | `0x18` | `GPIO_QSPI_SS` |
//!
//! Every pad register has the same nine bits:
//!
//! | Bit | Field | In this model |
//! | --- | --- | --- |
//! | 8 | `ISO` | the isolation latch: while set, the pad keeps the controls it had |
//! | 7 | `OD` | output disable: the pad's stage is off whatever the function says |
//! | 6 | `IE` | input enable: without it the pin reads 0 |
//! | 5:4 | `DRIVE` | stored |
//! | 3 | `PUE` | pull-up; with `PDE`, the bus keeper |
//! | 2 | `PDE` | pull-down |
//! | 1 | `SCHMITT` | stored |
//! | 0 | `SLEWFAST` | stored |
//!
//! Reset values, from the datasheet's tables: `0x116` for every Bank 0 pad
//! (isolated, input off, pulled down), `0x156` for QSPI `SCLK`, `SD0` and
//! `SD1` (isolated, input on, pulled down), `0x15a` for `SD2`, `SD3` and
//! `SS` (the same, pulled up), `0x05a` for `SWCLK` and `SWD`.
//!
//! **This class is a view.** The pad controls of a pin belong to the pin, so
//! they live in the [`PinBank`] of the IO block that
//! owns the pins, which `io = <object>` names; a register here reads and
//! writes that bank. [`pins`](super::pins) says what each bit does to a pin
//! and what is not modelled. `VOLTAGE_SELECT`, `SWCLK` and `SWD` are this
//! block's own and are storage: there is no pin behind the debug pads.
//!
//! Without `io` the block keeps a bank of its own, so it still reads and
//! writes like the hardware — and moves no pin anyone can see. Its snapshot
//! carries the pad registers either way; restoring it beside the IO block's
//! writes the same values twice.
//!
//! # Non-secure code
//!
//! A pad register is "read-only zero" to Non-secure code — or to the core
//! `FORCE_CORE_NS` names — unless `ACCESSCTRL.GPIO_NSMASK` grants its pin
//! (§10.6.1); the mask is the bank's ([`PinBank::set_security`]). On A2
//! silicon in the QFN-60 package (`revision = 2`, the default, for
//! `bank = "bank0"`) erratum RP2350-E3 applies: register `n` is governed by
//! the `GPIO_NSMASK` bit the erratum's concatenation puts there, not by
//! pin `n`'s. `revision = 3` (A4) is fixed.
//!
//! # The `RESETS` line
//!
//! The block has a `reset` input for `RESETS.RESET.PADS_BANK0` (bit 9) or
//! `PADS_QSPI` (bit 10) ([`resetin`]). Its rising edge puts
//! `VOLTAGE_SELECT`, `SWCLK`, `SWD` and every pad register back to the reset
//! values above **except the `ISO` bits**, which §9.7 says this reset does
//! not reach: a pad firmware had un-isolated reads `0x016`, not `0x116`,
//! after `reset_block(RESET_PADS_BANK0)`, and an isolated pad's pin does not
//! move. [`PinBank::reset_pads`] has the rest. While the line is high the
//! block reads zero and drops writes — the boot ROM's `ISO` writes to pads
//! still in reset on a first boot among them, which its own comment calls
//! harmless.
//!
//! # The switched core's isolation signal
//!
//! "The `ISO` control bits … are reset by the top-level switched core domain
//! isolation signal, which is asserted by POWMAN before powering down the
//! switched core domain and de-asserted after it is powered up" (§9.7). That
//! signal is the `isolate` input, a pulse ([`resetin::Strobed`]) that
//! [`rp.powman`](super::powman) drives when the switched core is powered
//! down or reset: every `ISO` bit is set — so every pin keeps the output
//! enable, level and pulls it had — and then the rest of each pad register
//! returns to its reset value behind the latch. Firmware coming back up finds
//! every pad isolated and its pins unmoved until it clears `ISO` pad by pad.
//!
//! ```text
//! wire powman.isolate -> pads_bank0.isolate
//! ```
//!
//! ```text
//! object pads_bank0 "rp.pads" { bank = "bank0", io = io_bank0 }
//! object pads_qspi  "rp.pads" { bank = "qspi",  io = io_qspi }
//! map mem 0x40038000 size 0x4000 = pads_bank0
//! map mem 0x40040000 size 0x4000 = pads_qspi
//! ```
//!
//! Sources: the RP2350 datasheet §9.6, §9.7, §9.11.3, §9.11.4; pico-sdk
//! `hardware/regs/pads_bank0.h`, `pads_qspi.h` (BSD-3-Clause). No emulator
//! source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{
    Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::core::wire::WireId;
use crate::dev::rp2::pins::{PAD_ISO, PAD_MASK, PIN_BANK, PinBank};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable, Strobed, Strobes};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.pads";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

const VOLTAGE_SELECT: u64 = 0x00;
const SWCLK: u64 = 0xc4;
const SWD: u64 = 0xc8;

/// `SWCLK` and `SWD` at reset: input enabled, 4 mA, pulled up, Schmitt on,
/// not isolated.
const DEBUG_PAD_RESET: u32 = 0x05a;

/// Which pad register file this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// `PADS_BANK0`: the 48 user pads, `SWCLK` and `SWD`.
    Bank0,
    /// `PADS_QSPI`: the six QSPI pads.
    Qspi,
}

impl Variant {
    /// Which pin of the bank the pad register at `offset` controls.
    fn pin(self, offset: u64) -> Option<usize> {
        match self {
            Variant::Bank0 => (0x04..=0xc0).contains(&offset).then(|| (offset as usize - 4) / 4),
            // The register order is SCLK, SD0–SD3, SS; the pin order is
            // DP, DM, SCLK, SS, SD0–SD3.
            Variant::Qspi => match offset {
                0x04 => Some(2),
                0x08 => Some(4),
                0x0c => Some(5),
                0x10 => Some(6),
                0x14 => Some(7),
                0x18 => Some(3),
                _ => None,
            },
        }
    }

    /// The pins whose pad registers this block has, in snapshot order.
    fn pins(self) -> core::ops::Range<usize> {
        match self {
            Variant::Bank0 => 0..48,
            Variant::Qspi => 2..8,
        }
    }

    fn detached(self) -> Arc<PinBank> {
        match self {
            Variant::Bank0 => PinBank::bank0(48),
            Variant::Qspi => PinBank::qspi(),
        }
    }
}

/// The registers that are this block's own.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Own {
    voltage_select: u32,
    swclk: u32,
    swd: u32,
}

impl Own {
    const POWER_ON: Own = Own {
        voltage_select: 0,
        swclk: DEBUG_PAD_RESET,
        swd: DEBUG_PAD_RESET,
    };
}

/// Erratum RP2350-E3 (A2 silicon, QFN-60): which `GPIO_NSMASK` bit — in
/// `IO_BANK0`'s 48-bit pin order — decides Non-secure access to
/// `PADS_BANK0` register `n`, for `n` from 0 to 29. "PADS_BANK0 registers
/// 29 through 0 are controlled by the concatenation of GPIO_NSMASK bits 47
/// through 44, 39 through 33, 30 through 28, 24 through 17 and 15 through 8."
const E3_PAD_BIT: [u8; 30] = [
    8, 9, 10, 11, 12, 13, 14, 15, // registers 0-7
    17, 18, 19, 20, 21, 22, 23, 24, // 8-15
    28, 29, 30, // 16-18
    33, 34, 35, 36, 37, 38, 39, // 19-25
    44, 45, 46, 47, // 26-29
];

#[derive(Debug)]
struct Registers {
    variant: Variant,
    /// The part has erratum RP2350-E3: an A2 (`revision` 2 or less) in the
    /// QFN-60 package, for `PADS_BANK0`.
    e3: AtomicBool,
    own: Mutex<Own>,
    /// The bank the pad registers live in. A leaf: it is cloned out and
    /// released before the bank is called.
    bank: Mutex<Arc<PinBank>>,
    /// The `RESETS` line.
    reset: ResetInput,
    /// The `isolate` input.
    strobes: Strobes,
}

/// The input POWMAN's switched-core isolation signal arrives on.
pub const ISOLATE_PIN: &str = "isolate";

impl Strobed for Registers {
    fn strobe(&self, _which: u32) {
        let bank = self.bank();
        for n in self.variant.pins() {
            bank.pad_write(n, AliasOp::Set, PAD_ISO);
        }
        *self.own.lock() = Own::POWER_ON;
        // Everything but `ISO`, which is now set: no pin moves.
        bank.reset_pads();
    }
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        *self.own.lock() = Own::POWER_ON;
        self.bank().reset_pads();
    }
}

impl Registers {
    fn bank(&self) -> Arc<PinBank> {
        Arc::clone(&self.bank.lock())
    }

    /// Whether an access with `attrs` reaches pad register `n` of `bank`:
    /// always for Secure code; for Non-secure code when its pin is granted
    /// in `GPIO_NSMASK` (§10.6.1) — or, on a part with RP2350-E3, the bit
    /// the erratum wires to that register instead.
    fn reaches(&self, bank: &PinBank, n: usize, attrs: MemAttrs) -> bool {
        if !bank.non_secure(attrs) {
            return true;
        }
        let bit = if self.e3.load(Ordering::Relaxed) {
            match E3_PAD_BIT.get(n) {
                Some(&bit) => u32::from(bit),
                // Registers 30-47 have no pad on QFN-60, and the erratum
                // names nothing for them: the pin's own bit.
                None => n as u32,
            }
        } else {
            n as u32
        };
        bank.ns_mask() >> bit & 1 != 0
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if let Some(n) = self.variant.pin(offset) {
            let bank = self.bank();
            // "Otherwise it is read-only zero" (§10.6.1).
            return Ok(if self.reaches(&bank, n, attrs) {
                bank.pad(n)
            } else {
                0
            });
        }
        let own = *self.own.lock();
        Ok(match (self.variant, offset) {
            (_, VOLTAGE_SELECT) => own.voltage_select,
            (Variant::Bank0, SWCLK) => own.swclk,
            (Variant::Bank0, SWD) => own.swd,
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if let Some(n) = self.variant.pin(offset) {
            let bank = self.bank();
            if self.reaches(&bank, n, attrs) {
                bank.pad_write(n, op, wdata);
            }
            return Ok(());
        }
        let mut own = self.own.lock();
        match (self.variant, offset) {
            (_, VOLTAGE_SELECT) => own.voltage_select = op.apply(own.voltage_select, wdata) & 1,
            (Variant::Bank0, SWCLK) => own.swclk = op.apply(own.swclk, wdata) & PAD_MASK,
            (Variant::Bank0, SWD) => own.swd = op.apply(own.swd, wdata) & PAD_MASK,
            _ => {}
        }
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

/// An RP2350 pad control block.
#[derive(Debug)]
pub struct Pads {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The machine-file path of the IO block whose pins these pads are.
    io: Option<String>,
}

impl Pads {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a `bank` that is neither `bank0` nor `qspi`,
    /// or a property this class does not know.
    pub fn new(props: &Props) -> Result<Pads> {
        let mut r = props.reader();
        let variant = match r.or_enum("bank", "bank0", &["bank0", "qspi"])? {
            "qspi" => Variant::Qspi,
            _ => Variant::Bank0,
        };
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let revision = r.or_range("revision", 2u64, 0..=15)?;
        r.finish()?;
        let mut pads = Pads::build(variant);
        pads.io = io;
        if variant == Variant::Bank0 && revision <= 2 {
            pads.set_erratum_e3(true);
        }
        Ok(pads)
    }

    /// Build one with a bank of its own; [`Pads::attach`] gives it a real one.
    #[must_use]
    pub fn build(variant: Variant) -> Pads {
        let regs = Arc::new(Registers {
            variant,
            e3: AtomicBool::new(false),
            own: Mutex::with_rank(LockRank::DEVICE, Own::POWER_ON),
            bank: Mutex::with_rank(LockRank::LEAF, variant.detached()),
            reset: ResetInput::new(),
            strobes: Strobes::new(),
        });
        let name = match variant {
            Variant::Bank0 => "pads_bank0",
            Variant::Qspi => "pads_qspi",
        };
        let region = Arc::new(Region::io(
            name,
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Pads {
            regs,
            region,
            io: None,
        }
    }

    /// Give the block erratum RP2350-E3 (the module docs, "Non-secure code"), or take it away.
    /// Only `PADS_BANK0` has it.
    pub fn set_erratum_e3(&self, e3: bool) {
        self.regs
            .e3
            .store(e3 && self.regs.variant == Variant::Bank0, Ordering::Relaxed);
    }

    /// The register block behind its aliases, as the region dispatches to it.
    #[cfg(test)]
    pub(crate) fn mem(&self) -> impl crate::core::space::MemOps {
        Aliased(Arc::clone(&self.regs))
    }

    /// Make these the pads of `bank`'s pins. Returns `false`, changing
    /// nothing, for a bank of the other shape.
    pub fn attach(&self, bank: Arc<PinBank>) -> bool {
        if bank.shape().decoded != self.regs.variant.detached().shape().decoded {
            return false;
        }
        *self.regs.bank.lock() = bank;
        true
    }
}

impl Device for Pads {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.own.lock() = Own::POWER_ON;
        // The pad registers are the bank's, and its owner resets them. A
        // block with a bank of its own is that owner.
        if self.io.is_none() {
            self.regs.bank().reset();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let own = *self.regs.own.lock();
        w.write_u32(own.voltage_select)?;
        w.write_u32(own.swclk)?;
        w.write_u32(own.swd)?;
        let bank = self.regs.bank();
        for n in self.regs.variant.pins() {
            w.write_u16(bank.pad(n) as u16)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let own = Own {
            voltage_select: r.read_u32()? & 1,
            swclk: r.read_u32()? & PAD_MASK,
            swd: r.read_u32()? & PAD_MASK,
        };
        *self.regs.own.lock() = own;
        let bank = self.regs.bank();
        // Whichever of this block and the IO block is restored first: a pad
        // register written here must not sample the pins (`PinBank::load`).
        bank.begin_load();
        for n in self.regs.variant.pins() {
            bank.pad_write(n, AliasOp::Write, u32::from(r.read_u16()?));
        }
        Ok(())
    }

    fn after_load(&self) {
        self.regs.bank().after_load();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == ISOLATE_PIN {
            return Some(self.regs.strobes.sink(&self.regs, 0, sources));
        }
        resetin::sink(&self.regs, port, sources)
    }
}

impl Instance for Pads {
    /// Fetch the bank of the IO block `io` names.
    ///
    /// # Errors
    ///
    /// If `io` names something that publishes no pin bank, or the bank of
    /// the other IO block.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let Some(path) = &self.io else {
            return Ok(());
        };
        let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
        if !self.attach(bank) {
            return Err(Error::Config {
                at: String::from(ctx.path()),
                message: format!(
                    "`io` names `{path}`, whose pins are not the ones a `bank = \"{}\"` pad \
                     block controls",
                    match self.regs.variant {
                        Variant::Bank0 => "bank0",
                        Variant::Qspi => "qspi",
                    }
                ),
            });
        }
        Ok(())
    }
}

/// The `rp.pads` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 pad control (PADS_BANK0 or PADS_QSPI): pulls, input enable, output disable, isolation",
    properties: &[
        PropertySpec {
            name: "bank",
            kind: ValueKind::Str,
            required: false,
            summary: "which register file: bank0 (default; 48 pads, SWCLK, SWD) or qspi (6 pads)",
        },
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 or rp.io-qspi object whose pins these pads are",
        },
        PropertySpec {
            name: "revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "the silicon revision, as SYSINFO's nibble: 2 (default, A2) has erratum RP2350-E3 on bank 0",
        },
    ],
    construct: |props| Ok(Box::new(Pads::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pads::new(props)?)))
}

/// What the validator should know about `rp.pads`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![resetin::port(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("bank", ValueKind::Str).values(&["bank0", "qspi"]))
            .prop(PropSchema::new("io", ValueKind::Link))
            .prop(PropSchema::new("revision", ValueKind::Uint).range(0, 15))
            .region("")
            .region("regs")
            .port(ISOLATE_PIN, PortDir::In),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{MemOps, RequesterId};
    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::testkit::*;
    use crate::dev::rp2::pins::{PAD_IE, PAD_OD, PAD_PDE, PAD_PUE};

    #[test]
    fn the_pads_come_up_at_the_datasheets_reset_values() {
        let bank0 = Pads::build(Variant::Bank0);
        assert_eq!(rd(&*bank0.regs, VOLTAGE_SELECT), 0);
        for n in 0..48 {
            assert_eq!(rd(&*bank0.regs, 4 + 4 * n), 0x116, "GPIO{n}");
        }
        assert_eq!(rd(&*bank0.regs, SWCLK), 0x05a);
        assert_eq!(rd(&*bank0.regs, SWD), 0x05a);
        assert_eq!(rd(&*bank0.regs, 0xcc), 0);

        let qspi = Pads::build(Variant::Qspi);
        let resets = [0x156, 0x156, 0x156, 0x15a, 0x15a, 0x15a];
        for (i, reset) in resets.into_iter().enumerate() {
            assert_eq!(rd(&*qspi.regs, 4 + 4 * i as u64), reset, "SCLK, SD0-3, SS");
        }
        assert_eq!(rd(&*qspi.regs, 0x1c), 0);
        assert_eq!(rd(&*qspi.regs, SWCLK), 0, "the QSPI block has no debug pads");
    }

    #[test]
    fn the_boot_rom_isolates_bank0_and_releases_qspi_through_the_aliases() {
        // NOTES-bootrom §1.3 step 11: 0x100 to the SET alias of all 48 Bank 0
        // pads, then to the CLR alias of the six QSPI pads.
        let bank0 = Pads::build(Variant::Bank0);
        let ops = Aliased(Arc::clone(&bank0.regs));
        for n in 0..48u64 {
            ops.write(0x2004 + 4 * n, &0x100u32.to_le_bytes(), A).unwrap();
            assert_eq!(rd(&*bank0.regs, 4 + 4 * n), 0x116);
        }
        let qspi = Pads::build(Variant::Qspi);
        let ops = Aliased(Arc::clone(&qspi.regs));
        for n in 0..6u64 {
            // A halfword store, as the ROM's `strh` is: replicated on the bus.
            ops.write(0x3004 + 4 * n, &0x100u16.to_le_bytes(), A).unwrap();
            assert_eq!(rd(&*qspi.regs, 4 + 4 * n) & PAD_ISO, 0);
        }
        assert_eq!(rd(&*qspi.regs, 0x18), 0x05a, "SS: still pulled up, input on");
    }

    /// §10.6.1, and erratum RP2350-E3 on A2: which pad register a
    /// `GPIO_NSMASK` bit opens to Non-secure code.
    #[test]
    fn non_secure_code_reaches_the_pads_gpio_nsmask_grants_or_e3_says() {
        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        let ns = A.with_secure(false);
        // GPIO8's bit: pad 8 on a fixed part, pad 0 on an A2.
        io.bank().set_security(1 << 8, RequesterId::ANONYMOUS);
        let pad = |n: u64| pads.regs.read_reg(4 + 4 * n, ns).unwrap();
        assert_eq!((pad(0), pad(8)), (0, 0x116));
        pads.regs
            .write_reg(4, 0, AliasOp::Write, ns)
            .unwrap();
        assert_eq!(rd(&*pads.regs, 4), 0x116, "pad 0 not granted");
        pads.set_erratum_e3(true);
        assert_eq!((pad(0), pad(8)), (0x116, 0));
        pads.regs
            .write_reg(4, 0, AliasOp::Write, ns)
            .unwrap();
        assert_eq!(rd(&*pads.regs, 4), 0);
        // Pad 29 is GPIO_NSMASK bit 47 on an A2; Secure code reaches all.
        io.bank().set_security(1 << 47, RequesterId::ANONYMOUS);
        assert_eq!((pad(29), pad(0)), (0x116, 0));
        assert_eq!(rd(&*pads.regs, 8 * 4 + 4), 0x116);
        // The class: `revision` 2 has it, 3 does not, `qspi` never.
        let a4 = Pads::new(&Props::new().with("revision", 3u64)).unwrap();
        assert!(!a4.regs.e3.load(Ordering::Relaxed));
        let a2 = Pads::new(&Props::new()).unwrap();
        assert!(a2.regs.e3.load(Ordering::Relaxed));
        let q = Pads::new(&Props::new().with("bank", "qspi")).unwrap();
        assert!(!q.regs.e3.load(Ordering::Relaxed));
    }

    #[test]
    fn the_registers_store_their_nine_bits() {
        let pads = Pads::build(Variant::Bank0);
        for offset in [0x04, 0xc0, SWCLK, SWD] {
            wr(&*pads.regs, offset, 0xffff_ffff);
            assert_eq!(rd(&*pads.regs, offset), 0x1ff);
            alias(&*pads.regs, offset, AliasOp::Clear, PAD_OD | PAD_ISO);
            assert_eq!(rd(&*pads.regs, offset), 0x07f);
        }
        wr(&*pads.regs, VOLTAGE_SELECT, 0xffff_ffff);
        assert_eq!(rd(&*pads.regs, VOLTAGE_SELECT), 1);
        // hw_write_masked, as gpio_set_pulls spells it.
        write_masked(&*pads.regs, 0x08, PAD_PUE, PAD_PUE | PAD_PDE);
        assert_eq!(rd(&*pads.regs, 0x08), 0x11a);
    }

    #[test]
    fn attached_pads_are_the_io_blocks_pins() {
        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        assert!(!Pads::build(Variant::Qspi).attach(Arc::clone(io.bank())));
        // Input on, isolation off, pull-up instead of pull-down: GPIO6 floats
        // high, and the IO block's own registers say so.
        let pad = 4 + 4 * 6;
        write_masked(&*pads.regs, pad, PAD_IE, PAD_IE | PAD_OD);
        alias(&*pads.regs, pad, AliasOp::Clear, PAD_ISO);
        assert_eq!(io.bank().inputs(A), 0);
        write_masked(&*pads.regs, pad, PAD_PUE, PAD_PUE | PAD_PDE);
        assert_eq!(io.bank().inputs(A), 1 << 6);
        assert_eq!(io.bank().pad(6), rd(&*pads.regs, pad));
    }

    #[test]
    fn the_qspi_registers_map_onto_the_banks_pin_order() {
        let pads = Pads::build(Variant::Qspi);
        let bank = pads.regs.bank();
        // SS is the last register and the fourth pin.
        wr(&*pads.regs, 0x18, 0x040);
        assert_eq!(bank.pad(3), 0x040);
        assert_eq!(bank.inputs(A) & (1 << 3), 0, "its pull-up is gone");
        wr(&*pads.regs, 0x08, 0x048);
        assert_eq!(bank.pad(4), 0x048, "SD0");
        assert_eq!(bank.pad(0), 0x040, "USB DP has no register here");
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        for variant in [Variant::Bank0, Variant::Qspi] {
            let saved = Pads::build(variant);
            wr(&*saved.regs, VOLTAGE_SELECT, 1);
            wr(&*saved.regs, 0x04, 0x0cb);
            wr(&*saved.regs, 0x18, 0x1a5);
            wr(&*saved.regs, SWD, 0x033);
            let restored = Pads::build(variant);
            crate::dev::rp2::round_trip(&saved, &restored);
            for offset in (0..0xd0).step_by(4) {
                assert_eq!(rd(&*saved.regs, offset), rd(&*restored.regs, offset));
            }
            assert_eq!(rd(&*restored.regs, 0x18), 0x1a5);
            Device::reset(&restored, ResetKind::Cold);
            assert_eq!(rd(&*restored.regs, VOLTAGE_SELECT), 0);
            assert_ne!(rd(&*restored.regs, 0x18), 0x1a5);
        }
    }

    #[test]
    fn the_resets_line_restores_every_pad_but_its_iso_bit() {
        use crate::dev::rp2::resetin::testkit as line;

        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        let ops = pads.mem();
        let bus = |offset: u64| {
            let mut word = [0u8; 4];
            ops.read(offset, &mut word, A).unwrap();
            u32::from_le_bytes(word)
        };
        let pin = line::wire(&pads);
        // Held, as at power-on: the boot ROM's ISO writes are dropped, which
        // its own comment calls harmless.
        assert_eq!(bus(0x04), 0);
        ops.write(0x2004, &0x100u32.to_le_bytes(), A).unwrap();
        ops.write(SWD, &0x033u32.to_le_bytes(), A).unwrap();
        line::set(&pin, false);
        assert_eq!(bus(0x04), 0x116);
        assert_eq!(bus(SWD), 0x05a);

        // gpio_init on GPIO6: input on, isolation off; a pull-up on GPIO7,
        // left isolated; and the block's own registers.
        wr(&*pads.regs, 4 + 4 * 6, 0x05a);
        wr(&*pads.regs, 4 + 4 * 7, 0x1cb);
        wr(&*pads.regs, VOLTAGE_SELECT, 1);
        wr(&*pads.regs, SWCLK, 0x033);
        assert_eq!(io.bank().inputs(A) & (1 << 6), 1 << 6, "pulled up");
        line::pulse(&pin);
        assert_eq!(bus(4 + 4 * 6), 0x016, "reset value, ISO still clear");
        assert_eq!(bus(4 + 4 * 7), 0x116, "reset value, ISO still set");
        assert_eq!(bus(VOLTAGE_SELECT), 0);
        assert_eq!(bus(SWCLK), 0x05a);
        assert_eq!(io.bank().inputs(A) & (1 << 6), 0, "input off, pulled down");

        // PADS_QSPI: the same rule, on its own reset values.
        let qspi = Pads::build(Variant::Qspi);
        let pin = line::released(&qspi);
        alias(&*qspi.regs, 0x18, AliasOp::Clear, PAD_ISO);
        wr(&*qspi.regs, 0x04, 0x1ff);
        line::pulse(&pin);
        assert_eq!(rd(&*qspi.regs, 0x18), 0x05a, "SS");
        assert_eq!(rd(&*qspi.regs, 0x04), 0x156, "SCLK");
    }

    /// §9.7: the switched core's isolation signal sets every `ISO` bit, so a
    /// pad that was driving keeps driving while its register goes back to
    /// its reset value behind the latch.
    #[test]
    fn the_isolation_signal_isolates_every_pad_and_moves_no_pin() {
        use crate::dev::rp2::pins::SioWord;
        use crate::dev::rp2::resetin::testkit::strobe;

        let io = io_bank0::with_pins(30);
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        let bank = io.bank();
        // Pin 3: SIO function, driven high, pad transparent with input on.
        mux(bank, 3, 5);
        bank.sio_write(SioWord::Out, AliasOp::Set, 1 << 3, 1 << 3);
        bank.sio_write(SioWord::Oe, AliasOp::Set, 1 << 3, 1 << 3);
        wr(&*pads.regs, 0x04 + 4 * 3, 0x056);
        assert!(bank.pin_level(3));

        strobe(&pads, ISOLATE_PIN);
        for n in 0..30 {
            assert_eq!(rd(&*pads.regs, 0x04 + 4 * n), 0x116, "pad {n}");
        }
        assert!(bank.pin_level(3), "the latch holds what the pad was driving");

        // The SIO going blank behind it changes nothing either.
        bank.sio_write(SioWord::Out, AliasOp::Write, u64::MAX, 0);
        bank.sio_write(SioWord::Oe, AliasOp::Write, u64::MAX, 0);
        assert!(bank.pin_level(3));
        // Until software lifts the isolation.
        alias(&*pads.regs, 0x04 + 4 * 3, AliasOp::Clear, PAD_ISO);
        assert!(!bank.pin_level(3));
    }

    #[test]
    fn the_class_takes_bank_and_io_and_nothing_else() {
        let qspi = Pads::new(&Props::new().with("bank", "qspi")).unwrap();
        assert_eq!(qspi.regs.variant, Variant::Qspi);
        assert_eq!(Device::region(&qspi, "").unwrap().len(), BLOCK_BYTES);
        assert!(Pads::new(&Props::new().with("bank", "bank1")).is_err());
        assert!(Pads::new(&Props::new().with("pins", 30u64)).is_err());
    }
}
