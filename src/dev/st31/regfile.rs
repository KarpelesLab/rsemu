//! The ST31's plain register blocks: `st31.clk`, `st31.sysinfo`,
//! `st31.stby` and `st31.cs`.
//!
//! These four are registers with access rules and no engine behind them, so
//! one table-driven implementation serves all of them: each register has a
//! reset value, the bits software may write, the bits that are cleared by
//! writing 0 (`rc`), the bits that can only be set (`rs`), and whether a warm
//! reset keeps it.
//!
//! # `st31.clk` — clock generator, sensors, power (`0x4000_5580`)
//!
//! `docs/platforms/st31h320.md`, "Clocks", "Power, reset and standby" and
//! "Security controller and watchdog". `0x4000_55A8` and above are bad addresses on the
//! ST31H320 (observed), so the window is `0x28` bytes.
//!
//! | Offset | Register | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `CLK_CTRL` | `0x1F` | `MUL`, `EXT_CLK_EN`, `JIT_LEVEL`, `PERF_LEVEL` |
//! | `0x04` | `NES_CLK_CTRL` | `0x111` | |
//! | `0x08` | `SENS_CTRL` | `0x1F00` | reserved 12:8 read 1 (observed) |
//! | `0x0C` | `SENS_STAT` | `0x07` | 7:5 rc; 2:0 read 1 (observed) |
//! | `0x10` | `CLK_PWR_SAVE` | 0 | |
//! | `0x14` | `CLK_PARK` | `0x8004_14D0` | one bit per block; drives `park{n}` |
//! | `0x18` | `PWR_SUPPLY_CTRL` | `0x2` | |
//! | `0x1C` | `PWR_SUPPLY_STAT` | `0x71` | read-only (observed) |
//! | `0x20` | `JSCR_CTRL` | 0 | kept across a warm reset |
//! | `0x24` | `PERI_VHBR_TRIM` | `0x1D` | driver-owned trim (observed value) |
//!
//! The clock settings are **stored, not applied**: the CPU runs at the
//! machine file's AutoRun rate whatever `PERF_LEVEL`, jitter or the external
//! clock say, and power-save does not stop it. Firmware that measures its
//! own clock against a timer will see the nominal rate. `CLK_PARK` is
//! applied: each bit `n` drives the `park{n}` output, which a board wires to
//! that block's `park` input (bit 4 CRC, 6 NESCRYPT, 7 AES, 10 IART, 12 EDES,
//! 31 code signature), and a parked block answers every access with a bad
//! address (observed for CRC). All bits are writable: start-up code has been
//! seen to clear reserved bits 26 and 14 and write the register whole.
//!
//! # `st31.sysinfo` — IP availability (`0x4000_2880`)
//!
//! | Offset | Register | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `SYS_DIS_IP` | `0x7FBD_6A20` | set-only (observed value) |
//! | `0x04` | `SYS_MEM_SIZE` | `0x3` | set-only: 320 KiB |
//! | `0x08` | reserved | 0 | reads 0 (observed) |
//! | `0x0C` | `SYS_IART_PAD_CTRL` | `0x21` | |
//! | `0x10` | `SYS_SPARE` | 0 | trim |
//!
//! The set-only bits are stored; disabling a block or shrinking flash
//! through them is not modelled.
//!
//! # `st31.stby` — standby control (`0x4000_2780`)
//!
//! `STBY_STAT` (`[2]` IART wake-up, rc) and `STBY_WKUP_SOURCE_EN` (reset
//! `0x100`). `iart-wake` (the IART's start-bit pulse) sets `IART_WAKEUP` while
//! `WKUP_IART_EN` is set. Standby itself is the core's sleep (WFE with
//! `SLEEPDEEP`), with the timers and watchdog frozen by the core's
//! `sleepdeep` output and the IART's start bit as the wake event; the
//! notes' "held at 1 while a RAM-buffer reception is armed" is not modelled
//! (the flag is set by the edge and cleared by software).
//!
//! # `st31.cs` — code/data signature unit (`0x3000_0000`)
//!
//! the notes' security chapter. The registers, with their enable/disable semantics: a
//! write to `CS_SIGN_EN` sets `CS_EN` (which it reads back), a write to
//! `CS_SIGN_DIS` clears it (it reads 0, observed); `CS_SIGN_CODE`,
//! `CS_GLOBAL_SIGN` and `CS_SIGN_DATA` are writable only while disabled.
//! **The signature itself is not computed**: it is a CRC over the instruction
//! stream the core executes, and the core offers no hook for one. Firmware
//! that checks a signature will see the initial value. The unit is parked out
//! of reset (`CLK_PARK[31]`).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

use super::common::{self, Common};

/// One register's rules.
#[derive(Debug, Clone, Copy)]
pub struct Spec {
    /// Offset in the block.
    pub offset: u64,
    /// Value at power-on and warm reset.
    pub reset: u32,
    /// Bits a write sets to the written value.
    pub rw: u32,
    /// Bits a written 0 clears (a 1 leaves them).
    pub rc: u32,
    /// Bits a written 1 sets (a 0 leaves them).
    pub rs: u32,
    /// Bits that always read 1.
    pub ones: u32,
    /// A warm reset leaves the register alone.
    pub warm_keeps: bool,
    /// Special behaviour.
    pub special: Special,
}

/// Registers that are more than their bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Special {
    /// Nothing special.
    None,
    /// `CS_SIGN_EN`: any write enables; reads the enable.
    CsEnable,
    /// `CS_SIGN_DIS`: any write disables; reads 0.
    CsDisable,
    /// Writable only while the signature unit is disabled.
    CsWhileDisabled,
}

const fn reg(offset: u64, reset: u32, rw: u32) -> Spec {
    Spec {
        offset,
        reset,
        rw,
        rc: 0,
        rs: 0,
        ones: 0,
        warm_keeps: false,
        special: Special::None,
    }
}

/// A block's layout.
#[derive(Debug)]
pub struct Layout {
    /// Class name.
    pub class: &'static str,
    /// Region name.
    pub name: &'static str,
    /// Decoded window.
    pub bytes: u64,
    /// The registers.
    pub regs: &'static [Spec],
    /// The register whose bits drive `park{n}` outputs, if any.
    pub park: Option<u64>,
    /// Whether the block has a `park` input.
    pub gated: bool,
}

/// `st31.clk`.
pub static CLK: Layout = Layout {
    class: "st31.clk",
    name: "clk",
    bytes: 0x28,
    regs: &[
        reg(0x00, 0x1f, 0x33f),
        reg(0x04, 0x111, 0x13f),
        Spec {
            ones: 0x1f00,
            ..reg(0x08, 0x1f00, 0xf0)
        },
        Spec {
            rc: 0xe0,
            ones: 0x7,
            ..reg(0x0c, 0x07, 0)
        },
        reg(0x10, 0, 0x13c0),
        reg(0x14, 0x8004_14d0, u32::MAX),
        reg(0x18, 0x2, 0x3),
        reg(0x1c, 0x71, 0),
        Spec {
            warm_keeps: true,
            ..reg(0x20, 0, 0x7)
        },
        reg(0x24, 0x1d, 0xff),
    ],
    park: Some(0x14),
    gated: false,
};

/// `st31.sysinfo`.
pub static SYSINFO: Layout = Layout {
    class: "st31.sysinfo",
    name: "sysinfo",
    bytes: 0x14,
    regs: &[
        Spec {
            rs: u32::MAX,
            warm_keeps: true,
            ..reg(0x00, 0x7fbd_6a20, 0)
        },
        Spec {
            rs: 0xf,
            warm_keeps: true,
            ..reg(0x04, 0x3, 0)
        },
        reg(0x08, 0, 0),
        reg(0x0c, 0x21, 0x23),
        reg(0x10, 0, u32::MAX),
    ],
    park: None,
    gated: false,
};

/// `st31.stby`.
pub static STBY: Layout = Layout {
    class: "st31.stby",
    name: "stby",
    bytes: 0x08,
    regs: &[
        Spec {
            rc: 0x4,
            ..reg(0x00, 0, 0)
        },
        reg(0x04, 0x100, 0x7110),
    ],
    park: None,
    gated: false,
};

/// `st31.cs`.
pub static CS: Layout = Layout {
    class: "st31.cs",
    name: "cs",
    bytes: 0x1c,
    regs: &[
        Spec {
            special: Special::CsEnable,
            ..reg(0x00, 0, 0)
        },
        Spec {
            special: Special::CsDisable,
            ..reg(0x04, 0, 0)
        },
        reg(0x08, 0, 0x17),
        Spec {
            rc: 1,
            ..reg(0x0c, 0, 0)
        },
        Spec {
            special: Special::CsWhileDisabled,
            ..reg(0x10, 0xffff, 0xffff)
        },
        Spec {
            special: Special::CsWhileDisabled,
            ..reg(0x14, 0, u32::MAX)
        },
        Spec {
            special: Special::CsWhileDisabled,
            ..reg(0x18, 0xffff, 0xffff)
        },
    ],
    park: None,
    gated: true,
};

struct Regs {
    layout: &'static Layout,
    common: Arc<Common>,
    values: Mutex<Vec<u32>>,
    parks: Mutex<Vec<(u32, WireSource)>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("class", &self.layout.class)
            .finish_non_exhaustive()
    }
}

impl Regs {
    fn index(&self, offset: u64) -> Option<usize> {
        self.layout.regs.iter().position(|s| s.offset == offset)
    }

    fn cs_enabled(&self, values: &[u32]) -> bool {
        values.first().is_some_and(|v| v & 1 != 0)
    }

    fn drive_parks(&self) {
        let Some(at) = self.layout.park.and_then(|o| self.index(o)) else {
            return;
        };
        let value = self.values.lock()[at];
        let parks = self.parks.lock().clone();
        for (bit, src) in parks {
            src.set(Level::from_bool(value >> bit & 1 != 0));
        }
    }

    fn reset(&self, warm: bool) {
        {
            let mut values = self.values.lock();
            for (v, spec) in values.iter_mut().zip(self.layout.regs) {
                if !(warm && spec.warm_keeps) {
                    *v = spec.reset;
                }
            }
        }
        self.drive_parks();
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        let Some(i) = self.index(offset) else {
            return self.common.refuse(Some(dst), attrs);
        };
        let spec = self.layout.regs[i];
        let v = match spec.special {
            Special::CsDisable => 0,
            _ => self.values.lock()[i] | spec.ones,
        };
        common::put(dst, v);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let Some(i) = self.index(offset) else {
            return self.common.refuse(None, attrs);
        };
        let spec = self.layout.regs[i];
        let value = common::word(src);
        {
            let mut values = self.values.lock();
            match spec.special {
                Special::CsEnable => {
                    values[i] = 1;
                    // "cleared at next enable"
                    if let Some(stat) = self.index(0x0c) {
                        values[stat] = 0;
                    }
                }
                Special::CsDisable => {
                    if let Some(en) = self.index(0x00) {
                        values[en] = 0;
                    }
                }
                Special::CsWhileDisabled if self.cs_enabled(&values) => {}
                _ => {
                    let old = values[i];
                    let mut new = (old & !spec.rw) | (value & spec.rw);
                    new &= !(spec.rc & !value);
                    new |= spec.rs & value;
                    values[i] = new;
                }
            }
        }
        if self.layout.park == Some(offset) {
            self.drive_parks();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// One of the plain register blocks.
#[derive(Debug)]
pub struct RegFile {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl RegFile {
    /// Build the block `layout` describes.
    #[must_use]
    pub fn build(layout: &'static Layout) -> RegFile {
        let regs = Arc::new(Regs {
            layout,
            common: Arc::new(Common::new()),
            values: Mutex::with_rank(
                LockRank::DEVICE,
                layout.regs.iter().map(|s| s.reset).collect(),
            ),
            parks: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        });
        let region = Arc::new(Region::io(
            layout.name,
            layout.bytes,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        RegFile { regs, region }
    }

    fn new(layout: &'static Layout, props: &Props) -> Result<RegFile> {
        props.reader().finish()?;
        Ok(RegFile::build(layout))
    }

    /// A register's value.
    #[must_use]
    pub fn value(&self, offset: u64) -> Option<u32> {
        self.regs.index(offset).map(|i| self.regs.values.lock()[i])
    }

    fn class_of(layout: &'static Layout) -> &'static DeviceClass {
        match layout.class {
            "st31.clk" => &CLK_CLASS,
            "st31.sysinfo" => &SYSINFO_CLASS,
            "st31.stby" => &STBY_CLASS,
            _ => &CS_CLASS,
        }
    }
}

impl Device for RegFile {
    fn class(&self) -> &'static DeviceClass {
        RegFile::class_of(self.regs.layout)
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.regs.reset(!kind.is_power_on());
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for v in self.regs.values.lock().iter() {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        {
            let mut values = self.regs.values.lock();
            for v in values.iter_mut() {
                *v = r.read_u32()?;
            }
        }
        self.regs.drive_parks();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if self.regs.layout.park.is_some()
            && let Some(bit) = port
                .strip_prefix("park")
                .and_then(|n| n.parse::<u32>().ok())
            && bit < 32
        {
            self.regs.parks.lock().push((bit, source));
            return Ok(());
        }
        common::ok_or_unknown(
            self.regs.common.connect(port, &source),
            port,
            self.regs.layout.class,
        )
    }

    fn announce(&self, port: &str) {
        if port.starts_with("park") {
            self.regs.drive_parks();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == common::PARK && !self.regs.layout.gated {
            return None;
        }
        if port == "iart-wake" && self.regs.layout.class == STBY.class {
            // A start bit on IO with WKUP_IART_EN set: STBY_STAT.IART_WAKEUP.
            let weak = Arc::downgrade(&self.regs);
            return Some(self.regs.common.input(
                sources,
                crate::core::wire::Resolve::Or,
                Arc::new(move |high| {
                    if high && let Some(regs) = weak.upgrade() {
                        let mut v = regs.values.lock();
                        if v[1] & 0x100 != 0 {
                            v[0] |= 0x4;
                        }
                    }
                }),
            ));
        }
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    regs.reset(true);
                }
            })),
        )
    }
}

impl Instance for RegFile {}

macro_rules! class {
    ($static:ident, $layout:ident, $summary:literal) => {
        /// The device class.
        pub static $static: DeviceClass = DeviceClass {
            name: $layout.class,
            version: 1,
            summary: $summary,
            properties: &[],
            construct: |props| Ok(Box::new(RegFile::new(&$layout, props)?)),
        };
    };
}

class!(
    CLK_CLASS,
    CLK,
    "ST31 clock generator, sensor and power registers, and CLK_PARK's park outputs"
);
class!(
    SYSINFO_CLASS,
    SYSINFO,
    "ST31 system information: SYS_DIS_IP, SYS_MEM_SIZE and the IART pads"
);
class!(
    STBY_CLASS,
    STBY,
    "ST31 standby control: wake-up status and sources"
);
class!(
    CS_CLASS,
    CS,
    "ST31 code/data signature unit registers (the signature is not computed)"
);

const ALL: [(&DeviceClass, &Layout); 4] = [
    (&CLK_CLASS, &CLK),
    (&SYSINFO_CLASS, &SYSINFO),
    (&STBY_CLASS, &STBY),
    (&CS_CLASS, &CS),
];

/// Add the four classes to a registry.
///
/// # Errors
///
/// If a name is already taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    for (class, _) in ALL {
        registry.add(class)?;
    }
    Ok(())
}

/// Bind the four classes.
///
/// # Errors
///
/// If a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLK.class, |props| Ok(Arc::new(RegFile::new(&CLK, props)?)))?;
    bindings.bind(SYSINFO.class, |props| {
        Ok(Arc::new(RegFile::new(&SYSINFO, props)?))
    })?;
    bindings.bind(STBY.class, |props| {
        Ok(Arc::new(RegFile::new(&STBY, props)?))
    })?;
    bindings.bind(CS.class, |props| Ok(Arc::new(RegFile::new(&CS, props)?)))
}

/// The four schemas.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    ALL.iter()
        .map(|(_, layout)| {
            let mut s = ClassSchema::new(layout.class).region("").region("regs");
            if layout.class == STBY.class {
                s = s.port("iart-wake", PortDir::In);
            }
            if layout.park.is_some() {
                for name in PARK_PORTS {
                    s = s.port(name, PortDir::Out);
                }
            }
            common::ports(s, layout.gated)
        })
        .collect()
}

/// The `park{n}` outputs of `st31.clk`.
pub const PARK_PORTS: [&str; 32] = [
    "park0", "park1", "park2", "park3", "park4", "park5", "park6", "park7", "park8", "park9",
    "park10", "park11", "park12", "park13", "park14", "park15", "park16", "park17", "park18",
    "park19", "park20", "park21", "park22", "park23", "park24", "park25", "park26", "park27",
    "park28", "park29", "park30", "park31",
];

/// The name of a `park{n}` output.
#[must_use]
pub fn park_port(bit: u32) -> String {
    alloc::format!("park{bit}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peek(r: &RegFile, off: u64) -> u32 {
        let mut b = [0u8; 4];
        r.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(r: &RegFile, off: u64, v: u32) {
        r.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn a_snapshot_round_trips() {
        let c = RegFile::build(&CLK);
        poke(&c, 0x10, 1);
        poke(&c, 0x20, 5);
        crate::dev::st31::common::assert_round_trip(&c, &RegFile::build(&CLK));
    }

    #[test]
    fn clk_reset_values_and_rules() {
        let c = RegFile::build(&CLK);
        assert_eq!(peek(&c, 0x14), 0x8004_14d0);
        assert_eq!(peek(&c, 0x1c), 0x71);
        poke(&c, 0x0c, 0);
        assert_eq!(peek(&c, 0x0c), 0x7);
        poke(&c, 0x08, 0);
        assert_eq!(peek(&c, 0x08), 0x1f00);
        poke(&c, 0x14, 0);
        assert_eq!(peek(&c, 0x14), 0);
    }

    #[test]
    fn sysinfo_is_set_only() {
        let s = RegFile::build(&SYSINFO);
        poke(&s, 0x00, 0);
        assert_eq!(peek(&s, 0x00), 0x7fbd_6a20);
        assert_eq!(peek(&s, 0x04), 3);
    }

    #[test]
    fn the_signature_unit_enables_and_locks() {
        let s = RegFile::build(&CS);
        poke(&s, 0x10, 0x1234);
        assert_eq!(peek(&s, 0x10), 0x1234);
        poke(&s, 0x00, 0);
        assert_eq!(peek(&s, 0x00), 1);
        poke(&s, 0x10, 0x5555);
        assert_eq!(peek(&s, 0x10), 0x1234);
        poke(&s, 0x04, 0);
        assert_eq!(peek(&s, 0x00), 0);
        assert_eq!(peek(&s, 0x04), 0);
    }
}
