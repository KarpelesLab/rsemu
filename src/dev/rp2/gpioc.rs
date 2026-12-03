//! The RP2350 GPIO coprocessor (`GPIOC`, datasheet §3.6.1): coprocessor 0 of
//! each Cortex-M33, a second door onto the SIO's GPIO registers.
//!
//! pico-sdk on Arm compiles `gpio_put`, `gpio_set_dir`, `gpio_get` and their
//! mask forms to these instructions by default
//! (`PICO_USE_GPIO_COPROCESSOR`), so a stock image executes one the first
//! time it touches a pin.
//!
//! # Whose state
//!
//! None of its own. `GPIO_OUT`, `GPIO_OE` and `GPIO_IN` belong to the pins
//! ([`pins`](super::pins)), and `rp.sio` and this block are two views of
//! them: `sio = <rp.sio>` names the SIO, whose [`GpioPort`] is resolved at
//! bind time. A coprocessor write and a store to `GPIO_OUT_SET` are the same
//! critical section in the same bank, so writes from both cores, by either
//! route, land in some order and none is lost. One object serves both cores
//! — nothing here is banked per processor — and there is nothing to save.
//!
//! # The instructions (§3.6.1.1–§3.6.1.6)
//!
//! `CRm[3:2]` is the register group — 0 `OUT`, 1 `OE`, 2 `IN` — and `CRm[0]`
//! the half, low or high. `opc1[1:0]` is the write: 0 put, 1 XOR, 2 set,
//! 3 clear. `Rt` is the first register and `Rt2` the second.
//!
//! | Form | `opc1` | `CRm` | |
//! | --- | --- | --- | --- |
//! | `MCR` | 0–3 | `c0`, `c1`, `c4`, `c5` | put/xor/set/clr one 32-bit word: `gpioc_lo_out_put` … `gpioc_hi_oe_clr` |
//! | `MCRR` | 0–3 | `c0`, `c4` | the same on both words at once, `Rt2` the high one: `gpioc_hilo_*` |
//! | `MCRR` | 4 | `c0`, `c4` | `gpioc_bit_*_put`: bit `Rt` becomes `Rt2 & 1` |
//! | `MCR` | 5–7 | `c0`, `c4` | `gpioc_bit_*_xor/set/clr`: bit `Rt`, unconditionally |
//! | `MCRR` | 5–7 | `c0`, `c4` | `gpioc_bit_*_xor2/set2/clr2`: bit `Rt` if `Rt2 & 1` |
//! | `MCRR` | 8–11 | `c0`, `c4` | `gpioc_index_*`: put/xor/set/clr `Rt` on the word `Rt2` selects |
//! | `MRC` | 0 | `c0`, `c1`, `c4`, `c5`, `c8`, `c9` | read one word: `gpioc_lo_out_get` … `gpioc_hi_in_get` |
//! | `MRRC` | 0 | `c0`, `c4`, `c8` | read both, `Rt2` the high one: `gpioc_hilo_*_get` |
//!
//! "Any combinations not listed in the preceding tables are reserved for
//! future use" (§3.6.1.6): here they are UNDEFINED, as is anything with a
//! non-zero `CRn` or `opc2` and the `2` forms, so that firmware which
//! executes one stops at it rather than carrying on with nothing done. The
//! datasheet does not say what silicon does with them.
//!
//! # Inferences
//!
//! * A single-bit instruction's index is `1ull << Rt` in the datasheet's
//!   words. An index of 64 or more selects no pin here; the datasheet does
//!   not say whether silicon looks at more than six bits.
//! * An indexed instruction's `Rt2` selects the low word for 0 and the high
//!   word for 1 (pico-sdk's `reg_index`); any other index writes nothing.
//! * "Simultaneously", of the two-word writes: the low and high halves of
//!   `GPIO_OUT` that are user GPIOs change in one step. The QSPI pins in the
//!   top byte of the high word are another bank and follow in a second.
//!
//! # Non-secure code
//!
//! An instruction issued in Non-secure state reaches only the pins
//! `ACCESSCTRL.GPIO_NSMASK0/1` grant (§10.6.1: "Otherwise the bit is
//! read-only zero"): a write leaves the others alone, in every form, and a
//! read returns zero in their places. The mask is the SIO's
//! ([`GpioPort::ns_mask`]). A core modelled without the Security Extension
//! presents every instruction as Non-secure, so this belongs on a part that
//! has it.
//!
//! `CPACR.CP0`, and for Non-secure code `NSACR.CP0`, are the core's to
//! check; pico-sdk sets `CPACR` in
//! `runtime_init_per_core_enable_coprocessors`.
//!
//! ```text
//! object gpioc "rp.gpioc" { sio = sio }
//! object cpu0 "cpu.arm.v7m" { part = "cortex-m33f", cp0 = gpioc, ... }
//! ```
//!
//! # Sources
//!
//! RP2350 datasheet §3.6.1 (tables 109–113) and §9.9; pico-sdk
//! (BSD-3-Clause) `hardware_gpio/include/hardware/gpio_coproc.h` for the
//! encodings as an assembler writes them. No emulator source of any licence
//! was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::space::RequesterId;
use crate::core::sync::{LockRank, Mutex};
use crate::dev::rp2::alias::AliasOp;
use crate::dev::rp2::rcp::{Encoding, Form};
use crate::dev::rp2::sio::{GpioPort, SIO_GPIO};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "rp.gpioc";
const STATE_VERSION: u32 = 1;

/// The low word of a 64-bit GPIO register.
const LO: u64 = 0xffff_ffff;
/// The high word.
const HI: u64 = !LO;

/// Which words an instruction addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Select {
    /// `GPIO_*`: `Rt`.
    Lo,
    /// `GPIO_HI_*`: `Rt`.
    Hi,
    /// Both: `Rt` the low word and `Rt2` the high.
    Both,
    /// The word `Rt2` indexes, written with `Rt`.
    Indexed,
}

/// A GPIO coprocessor instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    /// A mask write to `GPIO_OUT` (`oe` false) or `GPIO_OE`.
    Mask {
        /// Output enables rather than output levels.
        oe: bool,
        /// Put, XOR, set or clear.
        op: AliasOp,
        /// Which words.
        select: Select,
    },
    /// `gpioc_bit_*_put`: bit `Rt` becomes `Rt2 & 1`.
    BitPut {
        /// Output enables rather than output levels.
        oe: bool,
    },
    /// A single-bit XOR, set or clear of bit `Rt`.
    Bit {
        /// Output enables rather than output levels.
        oe: bool,
        /// XOR, set or clear.
        op: AliasOp,
        /// The `2` mnemonics: only if `Rt2 & 1`.
        conditional: bool,
    },
    /// A read of `GPIO_OUT` (group 0), `GPIO_OE` (1) or `GPIO_IN` (2).
    Read {
        /// The register group.
        group: u8,
        /// [`Select::Lo`], [`Select::Hi`] or [`Select::Both`].
        select: Select,
    },
}

/// `opc1[1:0]` as a write operation.
const fn write_op(opc1: u8) -> AliasOp {
    match opc1 & 3 {
        0 => AliasOp::Write,
        1 => AliasOp::Xor,
        2 => AliasOp::Set,
        _ => AliasOp::Clear,
    }
}

impl Op {
    /// Decode an instruction on coprocessor 0, or `None` for a combination
    /// the datasheet's tables do not list.
    #[must_use]
    pub const fn decode(e: Encoding) -> Option<Op> {
        if e.crn != 0 || e.opc2 != 0 {
            return None;
        }
        let group = e.crm >> 2;
        let half = e.crm & 3;
        Some(match (e.form, e.opc1) {
            (Form::Mcr, 0..=3) if group < 2 && half < 2 => Op::Mask {
                oe: group == 1,
                op: write_op(e.opc1),
                select: if half == 0 { Select::Lo } else { Select::Hi },
            },
            (Form::Mcrr, 0..=3) if group < 2 && half == 0 => Op::Mask {
                oe: group == 1,
                op: write_op(e.opc1),
                select: Select::Both,
            },
            (Form::Mcrr, 4) if group < 2 && half == 0 => Op::BitPut { oe: group == 1 },
            (Form::Mcr | Form::Mcrr, 5..=7) if group < 2 && half == 0 => Op::Bit {
                oe: group == 1,
                op: write_op(e.opc1),
                conditional: matches!(e.form, Form::Mcrr),
            },
            (Form::Mcrr, 8..=11) if group < 2 && half == 0 => Op::Mask {
                oe: group == 1,
                op: write_op(e.opc1),
                select: Select::Indexed,
            },
            (Form::Mrc, 0) if group < 3 && half < 2 => Op::Read {
                group,
                select: if half == 0 { Select::Lo } else { Select::Hi },
            },
            (Form::Mrrc, 0) if group < 3 && half == 0 => Op::Read {
                group,
                select: Select::Both,
            },
            _ => return None,
        })
    }
}

/// What both cores' coprocessor ports share: the way to the SIO.
#[derive(Debug)]
struct Shared {
    /// A leaf: cloned out and released before the SIO is called.
    port: Mutex<Option<GpioPort>>,
}

impl Shared {
    /// Execute one instruction. `data` is `Rt`, with `Rt2` in the high word
    /// for the two-register forms. `None` is UNDEFINED.
    fn execute(&self, e: Encoding, plain: bool, data: u64, secure: bool) -> Option<u64> {
        self.execute_as(e, plain, data, secure, RequesterId::ANONYMOUS)
    }

    /// [`Shared::execute`] for the processor whose accesses carry
    /// `requester`, which is where a read of the pins is made from.
    fn execute_as(
        &self,
        e: Encoding,
        plain: bool,
        data: u64,
        secure: bool,
        requester: RequesterId,
    ) -> Option<u64> {
        if !plain {
            return None;
        }
        let op = Op::decode(e)?;
        let Some(port) = self.port.lock().clone() else {
            return Some(0);
        };
        // What Non-secure code may touch (module docs).
        let visible = if secure { u64::MAX } else { port.ns_mask() };
        let rt = data & LO;
        let rt2 = data >> 32;
        // `1ull << Rt`, with an index past the register selecting nothing.
        let bit = if rt < 64 { 1u64 << rt } else { 0 };
        Some(match op {
            Op::Mask { oe, op, select } => {
                let (mask, value) = match select {
                    Select::Lo => (LO, rt),
                    Select::Hi => (HI, rt << 32),
                    Select::Both => (u64::MAX, data),
                    Select::Indexed => match rt2 {
                        0 => (LO, rt),
                        1 => (HI, rt << 32),
                        _ => (0, 0),
                    },
                };
                port.write(oe, op, mask & visible, value);
                0
            }
            Op::BitPut { oe } => {
                let op = if rt2 & 1 != 0 {
                    AliasOp::Set
                } else {
                    AliasOp::Clear
                };
                port.write(oe, op, bit & visible, bit);
                0
            }
            Op::Bit {
                oe,
                op,
                conditional,
            } => {
                if !conditional || rt2 & 1 != 0 {
                    port.write(oe, op, bit & visible, bit);
                }
                0
            }
            Op::Read { group, select } => {
                let word = visible
                    & match group {
                        0 => port.read(false),
                        1 => port.read(true),
                        _ => port.inputs_as(requester),
                    };
                match select {
                    Select::Lo => word & LO,
                    Select::Hi => word >> 32,
                    _ => word,
                }
            }
        })
    }
}

#[cfg(feature = "cpu-arm-v7m")]
mod port {
    //! The cores' side: `cpu::arm::v7m::coproc`.

    use super::{Encoding, Form, Shared};
    use crate::cpu::arm::v7m::coproc::{Coprocessor, CpAccess, CpKind, CpResult};

    impl Coprocessor for Shared {
        fn execute(&self, access: &CpAccess) -> CpResult {
            let insn = &access.insn;
            let encoding = Encoding {
                form: match insn.kind {
                    CpKind::Mcr => Form::Mcr,
                    CpKind::Mrc => Form::Mrc,
                    CpKind::Mcrr => Form::Mcrr,
                    CpKind::Mrrc => Form::Mrrc,
                    CpKind::Cdp => Form::Cdp,
                },
                opc1: insn.opc1,
                opc2: insn.opc2,
                crn: insn.crn,
                crm: insn.crm,
                crd: insn.crd,
            };
            match self.execute_as(
                encoding,
                !insn.two,
                access.data,
                access.secure,
                access.requester,
            ) {
                Some(value) => CpResult::Done(value),
                None => CpResult::Undefined,
            }
        }
    }
}

/// The `rp.gpioc` device: the GPIO coprocessor of both cores.
#[derive(Debug)]
pub struct Gpioc {
    shared: Arc<Shared>,
    /// The machine-file path of the SIO.
    sio: Option<String>,
}

impl Gpioc {
    /// Build one from machine-description properties.
    ///
    /// # Errors
    ///
    /// If a property is one this class does not know, or `sio` is not a
    /// link.
    pub fn new(props: &Props) -> Result<Gpioc> {
        let mut r = props.reader();
        let sio = r.optional_link("sio")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        Ok(Gpioc {
            shared: Arc::new(Shared {
                port: Mutex::with_rank(LockRank::LEAF, None),
            }),
            sio,
        })
    }

    /// Point the coprocessor at an SIO's GPIO registers. Until this is
    /// called every read returns zero and every write is dropped.
    pub fn attach(&self, port: GpioPort) {
        *self.shared.port.lock() = Some(port);
    }

    /// Execute one instruction as a core in Secure (`secure`) or Non-secure
    /// state would. `data` is `Rt`, with `Rt2` in the high word for `MCRR`;
    /// `plain` is false for the `2` forms. `None` is UNDEFINED.
    pub fn execute(&self, e: Encoding, plain: bool, data: u64, secure: bool) -> Option<u64> {
        self.shared.execute(e, plain, data, secure)
    }
}

impl Device for Gpioc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    #[cfg(feature = "cpu-arm-v7m")]
    fn export(&self, which: crate::core::device::ExportId) -> Option<crate::core::device::Export> {
        use crate::cpu::arm::v7m::coproc::{COPROCESSOR, Coprocessor, CoprocessorPort};
        (which == COPROCESSOR).then(|| {
            let port = Arc::clone(&self.shared) as Arc<dyn Coprocessor>;
            crate::core::device::Export::Opaque(Arc::new(CoprocessorPort(port)))
        })
    }
}

impl Instance for Gpioc {
    /// Resolve `sio` to that block's GPIO registers.
    ///
    /// # Errors
    ///
    /// If `sio` names something this machine does not have, or an object
    /// that is not an `rp.sio`.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.sio {
            let port = ctx.export_as::<GpioPort>(path, SIO_GPIO)?;
            self.attach(GpioPort::clone(&port));
        }
        Ok(())
    }
}

/// The `rp.gpioc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 GPIO coprocessor (CP0) for both Cortex-M33 cores: single-instruction access to the SIO's GPIO registers",
    properties: &[PropertySpec {
        name: "sio",
        kind: ValueKind::Link,
        required: false,
        summary: "the rp.sio object whose GPIO_OUT/OE/IN these instructions reach (without it: reads zero, writes dropped)",
    }],
    construct: |props| Ok(Box::new(Gpioc::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpioc::new(props)?)))
}

/// What the validator should know about `rp.gpioc`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![ClassSchema::new(CLASS_NAME).prop(PropSchema::new("sio", ValueKind::Link))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::rp2::sio::Sio;

    const OUT: u8 = 0;
    const OE: u8 = 4;
    const IN: u8 = 8;

    fn enc(form: Form, opc1: u8, crm: u8) -> Encoding {
        Encoding {
            form,
            opc1,
            opc2: 0,
            crn: 0,
            crm,
            crd: 0,
        }
    }

    /// A coprocessor on an SIO with banks of its own: an RP2350A's thirty
    /// user pins and the eight QSPI-bank pins.
    fn rig() -> (Gpioc, Sio) {
        let sio = Sio::default();
        let gpioc = Gpioc::new(&Props::new()).unwrap();
        gpioc.attach(sio.gpio_port());
        (gpioc, sio)
    }

    fn mcr(g: &Gpioc, opc1: u8, crm: u8, rt: u32) {
        assert_eq!(
            g.execute(enc(Form::Mcr, opc1, crm), true, u64::from(rt), true),
            Some(0)
        );
    }

    fn mcrr(g: &Gpioc, opc1: u8, crm: u8, rt: u32, rt2: u32) {
        let data = u64::from(rt) | u64::from(rt2) << 32;
        assert_eq!(g.execute(enc(Form::Mcrr, opc1, crm), true, data, true), Some(0));
    }

    fn mrc(g: &Gpioc, crm: u8) -> u32 {
        g.execute(enc(Form::Mrc, 0, crm), true, 0, true).unwrap() as u32
    }

    fn mrrc(g: &Gpioc, crm: u8) -> u64 {
        g.execute(enc(Form::Mrrc, 0, crm), true, 0, true).unwrap()
    }

    #[test]
    fn the_mask_writes_are_the_sios_put_xor_set_and_clr() {
        let (g, sio) = rig();
        for (base, oe) in [(OUT, false), (OE, true)] {
            mcr(&g, 0, base, 0x0000_00f0); // put
            assert_eq!(sio.gpio_read(oe), 0xf0);
            mcr(&g, 1, base, 0x0000_0ff0); // xor
            assert_eq!(sio.gpio_read(oe), 0xf00);
            mcr(&g, 2, base, 0x0000_000f); // set
            assert_eq!(sio.gpio_read(oe), 0xf0f);
            mcr(&g, 3, base, 0x0000_0f01); // clr
            assert_eq!(sio.gpio_read(oe), 0x00e);
            // The high word: QSPI SCK and SD0 are bits 26 and 28.
            mcr(&g, 0, base + 1, 0x1400_0000);
            assert_eq!(sio.gpio_read(oe), 0x1400_0000_0000_000e);
            mcr(&g, 1, base + 1, 0x0400_0000);
            mcr(&g, 2, base + 1, 0x8000_0000);
            mcr(&g, 3, base + 1, 0x1000_0000);
            assert_eq!(sio.gpio_read(oe), 0x8000_0000_0000_000e);
            // A put of one word leaves the other alone.
            mcr(&g, 0, base, 0x21);
            assert_eq!(sio.gpio_read(oe), 0x8000_0000_0000_0021);
            assert_eq!(mrc(&g, base), 0x21);
            assert_eq!(mrc(&g, base + 1), 0x8000_0000);
            assert_eq!(mrrc(&g, base), 0x8000_0000_0000_0021);
        }
        // The other register of each pair was never touched by its twin.
        assert_eq!(sio.gpio_read(false), sio.gpio_read(true));
    }

    #[test]
    fn the_two_word_writes_take_rt2_as_the_high_word() {
        let (g, sio) = rig();
        mcrr(&g, 0, OUT, 0x0000_0003, 0x0c00_0000);
        assert_eq!(sio.gpio_read(false), 0x0c00_0000_0000_0003);
        mcrr(&g, 1, OUT, 0x0000_0006, 0x0400_0000);
        assert_eq!(sio.gpio_read(false), 0x0800_0000_0000_0005);
        mcrr(&g, 2, OUT, 0x0000_0100, 0x1000_0000);
        assert_eq!(sio.gpio_read(false), 0x1800_0000_0000_0105);
        mcrr(&g, 3, OUT, 0x0000_0001, 0x0800_0000);
        assert_eq!(sio.gpio_read(false), 0x1000_0000_0000_0104);
        mcrr(&g, 0, OE, 0x2000_0000, 0);
        assert_eq!(sio.gpio_read(true), 0x2000_0000);
        // An RP2350A has no GPIO30 and up: those bits store nothing.
        mcrr(&g, 0, OUT, 0xffff_ffff, 0x0000_ffff);
        assert_eq!(sio.gpio_read(false), 0x3fff_ffff);
    }

    #[test]
    fn the_single_bit_writes_index_all_sixty_four_bits() {
        let (g, sio) = rig();
        for (base, oe) in [(OUT, false), (OE, true)] {
            mcrr(&g, 4, base, 5, 1); // bit put 1
            mcrr(&g, 4, base, 6, 0xffff_ffff); // only bit 0 of the value counts
            mcrr(&g, 4, base, 7, 2);
            assert_eq!(sio.gpio_read(oe), 0x60);
            mcrr(&g, 4, base, 5, 0); // bit put 0
            assert_eq!(sio.gpio_read(oe), 0x40);
            mcr(&g, 5, base, 6); // xor
            mcr(&g, 5, base, 9);
            assert_eq!(sio.gpio_read(oe), 0x200);
            mcr(&g, 6, base, 3); // set
            mcr(&g, 6, base, 32 + 27); // QSPI CSn
            assert_eq!(sio.gpio_read(oe), 0x0800_0000_0000_0208);
            mcr(&g, 7, base, 9); // clr
            assert_eq!(sio.gpio_read(oe), 0x0800_0000_0000_0008);
            // The conditional forms do nothing on an even Rt2.
            mcrr(&g, 5, base, 3, 0);
            mcrr(&g, 6, base, 4, 2);
            mcrr(&g, 7, base, 3, 0);
            assert_eq!(sio.gpio_read(oe), 0x0800_0000_0000_0008);
            mcrr(&g, 5, base, 3, 1);
            mcrr(&g, 6, base, 4, 3);
            mcrr(&g, 7, base, 32 + 27, 1);
            assert_eq!(sio.gpio_read(oe), 0x10);
            // Past the register: nothing.
            mcr(&g, 6, base, 64);
            mcr(&g, 5, base, 0x8000_0004);
            assert_eq!(sio.gpio_read(oe), 0x10);
        }
    }

    #[test]
    fn the_indexed_writes_pick_the_word_with_rt2() {
        let (g, sio) = rig();
        mcrr(&g, 8, OUT, 0x0000_00aa, 0); // put, low
        mcrr(&g, 8, OUT, 0x0c00_0000, 1); // put, high
        assert_eq!(sio.gpio_read(false), 0x0c00_0000_0000_00aa);
        mcrr(&g, 9, OUT, 0x0000_00ff, 0); // xor
        mcrr(&g, 10, OUT, 0x1000_0000, 1); // set
        mcrr(&g, 11, OUT, 0x0400_0000, 1); // clr
        assert_eq!(sio.gpio_read(false), 0x1800_0000_0000_0055);
        mcrr(&g, 10, OE, 0x0000_0001, 0);
        mcrr(&g, 10, OE, 0x0000_0001, 2); // no such word
        assert_eq!(sio.gpio_read(true), 1);
    }

    #[test]
    fn the_input_reads_are_gpio_in() {
        let (g, sio) = rig();
        // Nothing drives a pin, and QSPI CSn reads high through its pull-up.
        let pins = sio.gpio_in();
        assert_eq!(pins & 1 << (32 + 27), 1 << (32 + 27));
        assert_eq!(mrrc(&g, IN), pins);
        assert_eq!(mrc(&g, IN), 0);
        assert_eq!(mrc(&g, IN + 1), (pins >> 32) as u32);
    }

    #[test]
    fn what_the_tables_do_not_list_is_undefined() {
        let (g, sio) = rig();
        let undefined = |e: Encoding| assert_eq!(g.execute(e, true, 1, true), None, "{e:?}");
        undefined(enc(Form::Cdp, 0, 0));
        undefined(enc(Form::Mcr, 4, OUT)); // the one-register bit put
        undefined(enc(Form::Mcr, 0, IN)); // a write to GPIO_IN
        undefined(enc(Form::Mcr, 0, 2)); // CRm[1] is reserved
        undefined(enc(Form::Mcr, 5, OUT + 1)); // a bit write has no high form
        undefined(enc(Form::Mcrr, 0, OUT + 1));
        undefined(enc(Form::Mcrr, 12, OUT));
        undefined(enc(Form::Mrc, 1, OUT));
        undefined(enc(Form::Mrc, 0, 12));
        undefined(enc(Form::Mrrc, 0, IN + 1));
        undefined(Encoding {
            opc2: 1,
            ..enc(Form::Mrc, 0, OUT)
        });
        undefined(Encoding {
            crn: 1,
            ..enc(Form::Mcr, 2, OUT)
        });
        // The `2` forms.
        assert_eq!(g.execute(enc(Form::Mcr, 2, OUT), false, 1, true), None);
        assert_eq!(sio.gpio_read(false), 0);
    }

    #[test]
    fn non_secure_code_has_no_pins() {
        let (g, sio) = rig();
        mcr(&g, 2, OUT, 0x10);
        assert_eq!(g.execute(enc(Form::Mcr, 2, OUT), true, 0x20, false), Some(0));
        assert_eq!(sio.gpio_read(false), 0x10);
        assert_eq!(g.execute(enc(Form::Mrc, 0, OUT), true, 0, false), Some(0));
        assert_eq!(g.execute(enc(Form::Mrrc, 0, IN), true, 0, false), Some(0));
        // An unlisted instruction is UNDEFINED in either state.
        assert_eq!(g.execute(enc(Form::Cdp, 0, 0), true, 0, false), None);
    }

    /// §10.6.1: with `GPIO_NSMASK` granting a pin, Non-secure instructions
    /// reach that pin and nothing else, in every form.
    #[test]
    fn non_secure_code_reaches_the_pins_gpio_nsmask_grants() {
        use crate::dev::rp2::pins::PinBank;
        let (g, sio) = rig();
        let (bank0, qspi) = (PinBank::bank0(30), PinBank::qspi());
        assert!(sio.attach_banks(Arc::clone(&bank0), Arc::clone(&qspi)));
        // GPIO4 and QSPI SD3 (bit 31 of the high word).
        bank0.set_security(1 << 4, RequesterId::ANONYMOUS);
        qspi.set_security(1 << 7, RequesterId::ANONYMOUS);
        mcr(&g, 0, OUT, 0x31);
        let ns = |opc1, crm, data| g.execute(enc(Form::Mcrr, opc1, crm), true, data, false);
        // Put both words: only the granted bits move.
        assert_eq!(ns(0, OUT, u64::MAX), Some(0));
        assert_eq!(sio.gpio_read(false), 0x8000_0000_0000_0031);
        assert_eq!(ns(0, OUT, 0), Some(0));
        assert_eq!(sio.gpio_read(false), 0x21);
        // A single bit not granted does nothing; a granted one does.
        assert_eq!(ns(4, OUT, 5 | 1 << 32), Some(0));
        assert_eq!(ns(4, OUT, 4 | 1 << 32), Some(0));
        assert_eq!(sio.gpio_read(false), 0x31);
        assert_eq!(g.execute(enc(Form::Mrrc, 0, OUT), true, 0, false), Some(0x10));
        assert_eq!(mrrc(&g, OUT), 0x31, "Secure code sees every pin");
    }

    #[test]
    fn unattached_it_reads_zero_and_drops_writes() {
        let g = Gpioc::new(&Props::new()).unwrap();
        mcr(&g, 2, OUT, 0x10);
        assert_eq!(mrrc(&g, OUT), 0);
        assert_eq!(mrrc(&g, IN), 0);
    }

    #[test]
    fn a_coprocessor_write_and_a_register_write_are_one_state() {
        let (g, sio) = rig();
        sio.gpio_write(false, AliasOp::Set, 0x3);
        mcr(&g, 3, OUT, 0x1);
        mcr(&g, 6, OE, 1);
        assert_eq!(sio.gpio_read(false), 0x2);
        assert_eq!(mrc(&g, OUT), 0x2);
        // GPIO1 is an output driving high: once its pad is out of isolation
        // and on function 5 the pin follows. That path is the banks', and
        // `tests/rp2350_coproc.rs` runs it with real firmware.
        assert_eq!(sio.gpio_read(true), 0x2);
    }

    #[test]
    fn the_class_takes_a_sio_link_and_nothing_else() {
        assert!(Gpioc::new(&Props::new().with("pins", crate::core::props::Value::from(3u64))).is_err());
        assert_eq!(CLASS.name, "rp.gpioc");
        assert_eq!(schemas().len(), 1);
    }
}
