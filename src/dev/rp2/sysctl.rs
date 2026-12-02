//! The RP2350's small system-control blocks: five register files firmware
//! writes on the way up and never waits on.
//!
//! | Class | Base | Datasheet | What it is here |
//! | --- | --- | --- | --- |
//! | `rp.psm` | `0x4001_8000` | §7.4, power-on state machine | `FRCE_ON`, `FRCE_OFF`, `WDSEL` as storage; `DONE` follows `FRCE_OFF` |
//! | `rp.accessctrl` | `0x4006_0000` | §10.6, access control | every register with its reset value, the `0xacce` write password, `CFGRESET`, and (`enforce`) who may write the block; **the bus filters are not there** |
//! | `rp.busctrl` | `0x4006_8000` | §12.15.4, bus control | `BUS_PRIORITY` as storage, `BUS_PRIORITY_ACK` = 1, performance counters that stay zero |
//! | `rp.tbman` | `0x4016_0000` | §12.15.3, testbench manager | `PLATFORM` = `ASIC` |
//! | `rp.glitch-detector` | `0x4015_8000` | §10.9, glitch detector | storage with the `LOCK` rule; no detector ever fires on its own |
//!
//! All five are **storage with the right masks and reset values** unless a
//! row below says otherwise. Each decodes the four atomic aliases
//! ([`alias`](super::alias)); a hole inside a block reads zero and ignores a
//! write.
//!
//! `rp.busctrl` and `rp.tbman` have a `reset` input for their `RESETS` bits
//! (1 and 22; [`resetin`]): the line's rising edge puts the
//! register file back to its reset values, and a held block reads zero —
//! `TBMAN.PLATFORM` included. The other three have no bit in `RESETS` and
//! no pin.
//!
//! # `rp.psm`
//!
//! One bit per power-on stage, `PROC_COLD` (0) to `PROC1` (24). Every stage
//! is up from the first instruction, so `DONE` reads all ones — less any
//! stage `FRCE_OFF` holds down, which is the one thing the boot ROM checks:
//! with secure boot enabled it sets `FRCE_OFF.PROC1` through the SET alias,
//! requires the bit to read back, and clears it through the CLR alias.
//! Forcing a stage off does **not** reset or stop anything; `FRCE_ON` and
//! `WDSEL` are storage.
//!
//! **`WDSEL` survives a warm reset** and is cleared by a power-on one. It is
//! the register that says where a watchdog reset restarts the sequence from
//! (§7.4.3), so that restart cannot be what clears it, and the boot ROM
//! reads it back *after* a watchdog reset to learn how deep the reset went:
//! `varm_boot_path.c` will not start its USB bootloader with
//! `WATCHDOG.REASON` set unless `WDSEL` still names `ROSC` or an earlier
//! stage, and reboots through its own `reboot` — which writes
//! `WDSEL = ~PROC_COLD` — to get there. With the register cleared by the
//! reset it selects, that is a loop: BOOTSEL asked for by firmware, or by
//! the button after any watchdog reboot, never arrived. `FRCE_ON` and
//! `FRCE_OFF` go back to zero either way; nothing documents theirs, and the
//! ROM leaves both clear.
//!
//! # `rp.accessctrl`
//!
//! `LOCK`, `FORCE_CORE_NS`, `CFGRESET`, `GPIO_NSMASK0/1` and the 54 bus
//! access registers `ROM` (`0x14`) to `XIP_AUX` (`0xe8`), each resetting to
//! the permission set the header gives it.
//!
//! * Every register except `GPIO_NSMASK0/1` needs `0xacce` in the top 16
//!   bits of the write data, through the atomic aliases too. A write without
//!   it changes nothing and **takes a bus fault** (§10.6: it does not fail
//!   silently). A byte or halfword write can never carry the password.
//! * `CFGRESET` bit 0 restores every register to its reset value *except*
//!   `LOCK` and `FORCE_CORE_NS` (§10.6.3), and reads back zero. The boot ROM
//!   writes `0xacce0001` here as its first act.
//! * `LOCK` bits are write-one-once: set, they stay set until the block is
//!   reset. `LOCK.DMA` is read-only 1.
//!
//! **Who may write the block** is enforced when the object is given
//! `enforce = true`, which a board whose processors present their security
//! state and privilege on the bus does (`MemAttrs::secure`,
//! `MemAttrs::privileged`; the `rp2350a` machine). Datasheet §10.6: the
//! registers are "always fully readable by the processors in any security
//! or privilege state"; "Unprivileged writes ... return a bus fault";
//! "Writes from a Non-secure, Privileged (NSP) context are generally
//! ignored, with the sole exception of the Non-secure, Unprivileged (NSU)
//! bits in bus access control registers. The NSU bits are
//! Non-secure-writable if and only if the NSP bit is set." Without the
//! property every write is taken, as before — a board whose processor says
//! nothing about its state would otherwise lock itself out.
//!
//! **The bus filters themselves are not modelled.** A bus access register
//! restricts nothing: an access the register forbids still reaches its
//! peripheral. Each block is a region of its own in the address space and
//! the space has no per-region filter a device can move at run time —
//! `AccessConstraints` is fixed when a region is built — so enforcing this
//! needs a seam in `core::space` (a deny mask a mapping's owner can
//! replace, checked on the device path only) that this block does not add.
//! `GPIO_NSMASK` hides nothing from the SIO, `FORCE_CORE_NS` forces
//! nothing, and a set `LOCK` bit — which on hardware silences further
//! writes *from that master* — silences nobody: an access does not say
//! which core made it in a way this block is told about.
//!
//! # `rp.busctrl`
//!
//! `BUS_PRIORITY` is storage and `BUS_PRIORITY_ACK` reads 1: the arbiters
//! have always "registered the new priority", because there are none.
//! `PERFCTR_EN` and `PERFSEL0-3` are storage; `PERFCTR0-3` read zero — no bus
//! event is counted.
//!
//! # `rp.tbman`
//!
//! `PLATFORM` reads 1 (`ASIC`), which is what the SDK's `running_on_fpga()`
//! and `running_in_sim()` look at. The RP2350 register list has no other
//! TBMAN register.
//!
//! # `rp.glitch-detector`
//!
//! `ARM` (resets to `0x5bad`, "do not force armed"), `DISARM`, `SENSITIVITY`
//! and `LOCK` are storage; a non-zero `LOCK` makes all four read-only until
//! reset. `TRIG_STATUS` is write-one-to-clear and `TRIG_FORCE` sets its bits,
//! as the hardware does. No detector fires by itself, and a forced trigger
//! while armed does **not** reset the core power domain.
//!
//! Sources: the RP2350 datasheet sections above; pico-sdk
//! `hardware/regs/{psm,accessctrl,busctrl,tbman,glitch_detector}.h`
//! (BSD-3-Clause) for offsets, masks and reset values; pico-bootrom-rp2350
//! `varm_boot_path.c` (BSD-3-Clause) for what the boot ROM asks of PSM and
//! ACCESSCTRL. None of its code is reproduced.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireId;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// The largest register file here, in words: ACCESSCTRL, through `XIP_AUX`.
const MAX_WORDS: usize = 0xec / 4;

type Words = [u32; MAX_WORDS];

// -- PSM ---------------------------------------------------------------------

const PSM_FRCE_ON: u64 = 0x0;
const PSM_FRCE_OFF: u64 = 0x4;
const PSM_WDSEL: u64 = 0x8;
const PSM_DONE: u64 = 0xc;
/// `PSM_*_BITS`: `PROC_COLD` (0) to `PROC1` (24).
const PSM_MASK: u32 = 0x01ff_ffff;

// -- ACCESSCTRL ----------------------------------------------------------------

const AC_LOCK: u64 = 0x00;
const AC_FORCE_CORE_NS: u64 = 0x04;
const AC_CFGRESET: u64 = 0x08;
const AC_GPIO_NSMASK0: u64 = 0x0c;
const AC_GPIO_NSMASK1: u64 = 0x10;
/// The first bus access register, `ROM`.
const AC_FIRST: u64 = 0x14;
/// The last one, `XIP_AUX`.
const AC_LAST: u64 = 0xe8;
/// What the top half of a write must be.
const AC_PASSWORD: u32 = 0xacce;
/// A bus access register's `NSU` bit: Non-secure, unprivileged.
const AC_NSU: u32 = 1 << 0;
/// Its `NSP` bit: Non-secure, privileged.
const AC_NSP: u32 = 1 << 1;
/// `LOCK.DMA`: read-only 1.
const AC_LOCK_DMA: u32 = 1 << 2;
/// `LOCK.DEBUG | CORE1 | CORE0`: the bits software can set.
const AC_LOCK_SETTABLE: u32 = 0b1011;

/// The reset value of each bus access register from `ROM` (`0x14`) to
/// `XIP_AUX` (`0xe8`), as `(how many consecutive registers, value)`.
///
/// `0xff` is fully open; `0xfc` is Secure-only; `0xb8` is Secure, Privileged
/// and no DMA; `0xf8` is Secure, Privileged with DMA (`accessctrl.h`).
const AC_RESETS: [(usize, u32); 9] = [
    (12, 0xff), // ROM, XIP_MAIN, SRAM0-9
    (5, 0xfc),  // DMA, USBCTRL, PIO0-2
    (2, 0xb8),  // CORESIGHT_TRACE, CORESIGHT_PERIPH
    (1, 0xff),  // SYSINFO
    (19, 0xfc), // RESETS ... TBMAN
    (2, 0xb8),  // POWMAN, TRNG
    (1, 0xf8),  // SHA256
    (11, 0xb8), // SYSCFG ... XIP_QMI
    (1, 0xf8),  // XIP_AUX
];

// -- BUSCTRL -------------------------------------------------------------------

const BUS_PRIORITY: u64 = 0x00;
const BUS_PRIORITY_ACK: u64 = 0x04;
const BUS_PERFCTR_EN: u64 = 0x08;
/// `PERFCTR0`; then `PERFSEL0`, `PERFCTR1`, … alternate to `PERFSEL3` at `0x28`.
const BUS_PERFCTR0: u64 = 0x0c;
const BUS_PERFSEL3: u64 = 0x28;
/// `PERFSELn` out of reset: event 0x1f.
const BUS_PERFSEL_RESET: u32 = 0x1f;

// -- TBMAN ---------------------------------------------------------------------

const TBMAN_PLATFORM: u64 = 0x0;
const TBMAN_PLATFORM_ASIC: u32 = 1;

// -- GLITCH_DETECTOR -----------------------------------------------------------

const GD_ARM: u64 = 0x00;
const GD_DISARM: u64 = 0x04;
const GD_SENSITIVITY: u64 = 0x08;
const GD_LOCK: u64 = 0x0c;
const GD_TRIG_STATUS: u64 = 0x10;
const GD_TRIG_FORCE: u64 = 0x14;
/// `ARM` out of reset: "do not force the detectors to be armed".
const GD_ARM_NO: u32 = 0x5bad;

#[inline]
fn idx(offset: u64) -> usize {
    (offset / 4) as usize
}

/// Which of the five blocks an instance is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// `rp.psm`.
    Psm,
    /// `rp.accessctrl`.
    Accessctrl,
    /// `rp.busctrl`.
    Busctrl,
    /// `rp.tbman`.
    Tbman,
    /// `rp.glitch-detector`.
    GlitchDetector,
}

impl Kind {
    /// How many words the block's register file (and its snapshot) holds.
    fn words(self) -> usize {
        match self {
            Kind::Psm => 3,
            Kind::Accessctrl => MAX_WORDS,
            Kind::Busctrl => idx(BUS_PERFSEL3) + 1,
            Kind::Tbman => 0,
            Kind::GlitchDetector => idx(GD_TRIG_STATUS) + 1,
        }
    }

    /// Whether `RESETS.RESET` has a bit for the block.
    fn resettable(self) -> bool {
        matches!(self, Kind::Busctrl | Kind::Tbman)
    }

    /// The register file out of reset.
    fn power_on(self) -> Words {
        let mut words = [0u32; MAX_WORDS];
        match self {
            Kind::Psm | Kind::Tbman => {}
            Kind::Accessctrl => {
                words[idx(AC_LOCK)] = AC_LOCK_DMA;
                Self::accessctrl_config_reset(&mut words);
            }
            Kind::Busctrl => {
                for sel in (BUS_PERFCTR0 + 4..=BUS_PERFSEL3).step_by(8) {
                    words[idx(sel)] = BUS_PERFSEL_RESET;
                }
            }
            Kind::GlitchDetector => words[idx(GD_ARM)] = GD_ARM_NO,
        }
        words
    }

    /// What `CFGRESET` does: everything but `LOCK` and `FORCE_CORE_NS`.
    fn accessctrl_config_reset(words: &mut Words) {
        words[idx(AC_GPIO_NSMASK0)] = 0;
        words[idx(AC_GPIO_NSMASK1)] = 0;
        let mut at = idx(AC_FIRST);
        for (count, value) in AC_RESETS {
            for word in &mut words[at..at + count] {
                *word = value;
            }
            at += count;
        }
    }

    /// The bits of the stored word at `offset` that exist, for a snapshot
    /// that must not smuggle in a value the register could never hold.
    fn mask(self, offset: u64) -> u32 {
        match (self, offset) {
            (Kind::Psm, _) => PSM_MASK,
            (Kind::Accessctrl, AC_LOCK) => 0xf,
            (Kind::Accessctrl, AC_FORCE_CORE_NS) => 0x2,
            (Kind::Accessctrl, AC_CFGRESET) => 0,
            (Kind::Accessctrl, AC_GPIO_NSMASK0) => 0xffff_ffff,
            (Kind::Accessctrl, AC_GPIO_NSMASK1) => 0xff00_ffff,
            (Kind::Accessctrl, _) => 0xff,
            (Kind::Busctrl, BUS_PRIORITY) => 0x1111,
            (Kind::Busctrl, BUS_PERFCTR_EN) => 0x1,
            (Kind::Busctrl, o) if o > BUS_PERFCTR0 && (o - BUS_PERFCTR0) % 8 == 4 => 0x7f,
            (Kind::Busctrl, _) => 0,
            (Kind::Tbman, _) => 0,
            (Kind::GlitchDetector, GD_ARM | GD_DISARM) => 0xffff,
            (Kind::GlitchDetector, GD_SENSITIVITY) => 0xff00_ffff,
            (Kind::GlitchDetector, GD_LOCK) => 0xff,
            (Kind::GlitchDetector, _) => 0xf,
        }
    }

    fn read(self, words: &Words, offset: u64) -> u32 {
        if idx(offset) >= MAX_WORDS {
            return 0;
        }
        let stored = words[idx(offset)];
        match (self, offset) {
            (Kind::Psm, PSM_FRCE_ON | PSM_FRCE_OFF | PSM_WDSEL) => stored,
            // Everything is powered up, except what is being held off.
            (Kind::Psm, PSM_DONE) => PSM_MASK & !words[idx(PSM_FRCE_OFF)],
            (Kind::Accessctrl, AC_LOCK) => stored | AC_LOCK_DMA,
            (Kind::Accessctrl, o) if o <= AC_LAST => stored,
            (Kind::Busctrl, BUS_PRIORITY_ACK) => 1,
            (Kind::Busctrl, o) if o <= BUS_PERFSEL3 => stored,
            (Kind::Tbman, TBMAN_PLATFORM) => TBMAN_PLATFORM_ASIC,
            (Kind::GlitchDetector, o) if o <= GD_TRIG_STATUS => stored,
            _ => 0,
        }
    }

    fn write(self, words: &mut Words, offset: u64, wdata: u32, op: AliasOp) -> MemResult {
        if idx(offset) >= MAX_WORDS {
            return Ok(());
        }
        let old = words[idx(offset)];
        // An ordinary read/write field.
        let plain = op.apply(old, wdata) & self.mask(offset);
        match (self, offset) {
            (Kind::Psm, PSM_FRCE_ON | PSM_FRCE_OFF | PSM_WDSEL) => words[idx(offset)] = plain,
            (Kind::Accessctrl, AC_GPIO_NSMASK0 | AC_GPIO_NSMASK1) => words[idx(offset)] = plain,
            (Kind::Accessctrl, o) if o <= AC_LAST => {
                if wdata >> 16 != AC_PASSWORD {
                    return Err(BusError::BadAccess);
                }
                match o {
                    // Write-one-once: a set bit cannot be cleared again.
                    AC_LOCK => words[idx(o)] = old | (plain & AC_LOCK_SETTABLE) | AC_LOCK_DMA,
                    AC_CFGRESET => {
                        // Self-clearing: the strobe is whatever the alias
                        // leaves in bit 0 of a register that always reads 0.
                        if op.apply(0, wdata) & 1 != 0 {
                            Self::accessctrl_config_reset(words);
                        }
                    }
                    _ => words[idx(o)] = plain,
                }
            }
            (Kind::Busctrl, BUS_PRIORITY | BUS_PERFCTR_EN) => words[idx(offset)] = plain,
            // PERFSELn; a write to PERFCTRn clears a counter that is already 0.
            (Kind::Busctrl, o) if o <= BUS_PERFSEL3 && self.mask(o) != 0 => words[idx(o)] = plain,
            (Kind::GlitchDetector, GD_ARM | GD_DISARM | GD_SENSITIVITY | GD_LOCK) => {
                if words[idx(GD_LOCK)] == 0 {
                    words[idx(offset)] = plain;
                }
            }
            // Write-one-to-clear: the ones written are the ones cleared,
            // whether they arrive plainly or through the CLR alias.
            (Kind::GlitchDetector, GD_TRIG_STATUS) => {
                if matches!(op, AliasOp::Write | AliasOp::Clear) {
                    words[idx(offset)] = old & !wdata;
                }
            }
            // A strobe: the CLR alias of a register that reads zero is zero.
            (Kind::GlitchDetector, GD_TRIG_FORCE) if !matches!(op, AliasOp::Clear) => {
                words[idx(GD_TRIG_STATUS)] |= wdata & 0xf;
            }
            _ => {}
        }
        Ok(())
    }
}

#[derive(Debug)]
struct Registers {
    kind: Kind,
    /// ACCESSCTRL only: hold writes to the datasheet's rules about who may
    /// make them (§10.6).
    enforce: bool,
    words: Mutex<Words>,
    /// The `RESETS` line, for the two kinds that have one.
    reset: ResetInput,
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        *self.words.lock() = self.kind.power_on();
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(self.kind.read(&self.words.lock(), offset))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        let mut words = self.words.lock();
        if !self.enforce || attrs.debug || (attrs.secure && attrs.privileged) {
            return self.kind.write(&mut words, offset, wdata, op);
        }
        // §10.6: an unprivileged write is a bus fault.
        if !attrs.privileged {
            return Err(BusError::BadAccess);
        }
        // Non-secure, privileged: ignored, but for the `NSU` bit of a bus
        // access register whose `NSP` bit is set. The password still has
        // to be there.
        if (AC_FIRST..=AC_LAST).contains(&offset) {
            if wdata >> 16 != AC_PASSWORD {
                return Err(BusError::BadAccess);
            }
            let old = words[idx(offset)];
            if old & AC_NSP != 0 {
                let new = op.apply(old, wdata);
                words[idx(offset)] = (old & !AC_NSU) | (new & AC_NSU);
            }
        }
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

/// One of the RP2350's small system-control blocks.
#[derive(Debug)]
pub struct Sysctl {
    regs: Arc<Registers>,
    region: RegionRef,
    class: &'static DeviceClass,
}

impl Sysctl {
    /// Validate `props` and build the `kind` block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// was given: none of these classes takes one.
    pub fn new(kind: Kind, props: &Props) -> Result<Sysctl> {
        let mut r = props.reader();
        let enforce = kind == Kind::Accessctrl && r.or("enforce", false)?;
        r.finish()?;
        Ok(Sysctl::build(kind, enforce))
    }

    /// Build the `kind` block directly — the route a test takes.
    #[must_use]
    pub fn with_kind(kind: Kind) -> Sysctl {
        Sysctl::build(kind, false)
    }

    fn build(kind: Kind, enforce: bool) -> Sysctl {
        let (class, name): (&'static DeviceClass, _) = match kind {
            Kind::Psm => (&PSM, "psm"),
            Kind::Accessctrl => (&ACCESSCTRL, "accessctrl"),
            Kind::Busctrl => (&BUSCTRL, "busctrl"),
            Kind::Tbman => (&TBMAN, "tbman"),
            Kind::GlitchDetector => (&GLITCH_DETECTOR, "glitch-detector"),
        };
        let regs = Arc::new(Registers {
            kind,
            enforce,
            words: Mutex::with_rank(LockRank::DEVICE, kind.power_on()),
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            name,
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Sysctl {
            regs,
            region,
            class,
        }
    }

    /// Which block this instance is.
    #[must_use]
    pub fn kind(&self) -> Kind {
        self.regs.kind
    }
}

impl Device for Sysctl {
    fn class(&self) -> &'static DeviceClass {
        self.class
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        let mut words = self.regs.words.lock();
        // The PSM is what a watchdog reset restarts, from the stage `WDSEL`
        // selects: the selection outlives the restart (module docs).
        let wdsel = words[idx(PSM_WDSEL)];
        *words = self.regs.kind.power_on();
        if self.regs.kind == Kind::Psm && !kind.is_power_on() {
            words[idx(PSM_WDSEL)] = wdsel;
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let words = *self.regs.words.lock();
        for word in &words[..self.regs.kind.words()] {
            w.write_u32(*word)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let kind = self.regs.kind;
        let mut words = kind.power_on();
        for (i, word) in words[..kind.words()].iter_mut().enumerate() {
            *word = r.read_u32()? & kind.mask(4 * i as u64);
        }
        *self.regs.words.lock() = words;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // RESETS has a bit for BUSCTRL (1) and TBMAN (22) and none for the
        // other three.
        if !self.regs.kind.resettable() {
            return None;
        }
        resetin::sink(&self.regs, port, sources)
    }
}

impl Instance for Sysctl {}

/// The `rp.psm` device class.
pub static PSM: DeviceClass = DeviceClass {
    name: "rp.psm",
    version: STATE_VERSION,
    summary: "RP2350 power-on state machine: FRCE_ON/FRCE_OFF/WDSEL storage and a DONE that \
              reads everything up except what FRCE_OFF holds",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Psm, props)?)),
};

/// The `rp.accessctrl` device class.
pub static ACCESSCTRL: DeviceClass = DeviceClass {
    name: "rp.accessctrl",
    version: STATE_VERSION,
    summary: "RP2350 access control registers: reset values, the 0xacce write password, \
              CFGRESET and who may write them; the bus filters are not modelled",
    properties: &[PropertySpec {
        name: "enforce",
        kind: ValueKind::Bool,
        required: false,
        summary: "hold writes to the block to the datasheet's rules: Secure privileged only, \
                  but for NSU bits from Non-secure privileged code (default false)",
    }],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Accessctrl, props)?)),
};

/// The `rp.busctrl` device class.
pub static BUSCTRL: DeviceClass = DeviceClass {
    name: "rp.busctrl",
    version: STATE_VERSION,
    summary: "RP2350 bus control: BUS_PRIORITY storage, an immediate acknowledge, and \
              performance counters that stay zero",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Busctrl, props)?)),
};

/// The `rp.tbman` device class.
pub static TBMAN: DeviceClass = DeviceClass {
    name: "rp.tbman",
    version: STATE_VERSION,
    summary: "RP2350 testbench manager: PLATFORM reads ASIC",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::Tbman, props)?)),
};

/// The `rp.glitch-detector` device class.
pub static GLITCH_DETECTOR: DeviceClass = DeviceClass {
    name: "rp.glitch-detector",
    version: STATE_VERSION,
    summary: "RP2350 glitch detector registers: storage with the LOCK rule; never triggers \
              unforced",
    properties: &[],
    construct: |props| Ok(Box::new(Sysctl::new(Kind::GlitchDetector, props)?)),
};

/// Add the five classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    for class in [&PSM, &ACCESSCTRL, &BUSCTRL, &TBMAN, &GLITCH_DETECTOR] {
        registry.add(class)?;
    }
    Ok(())
}

/// Bind the five classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(PSM.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Psm, props)?))
    })?;
    bindings.bind(ACCESSCTRL.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Accessctrl, props)?))
    })?;
    bindings.bind(BUSCTRL.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Busctrl, props)?))
    })?;
    bindings.bind(TBMAN.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::Tbman, props)?))
    })?;
    bindings.bind(GLITCH_DETECTOR.name, |props| {
        Ok(Arc::new(Sysctl::new(Kind::GlitchDetector, props)?))
    })
}

/// What the validator should know about the five classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(PSM.name).region("").region("regs"),
        ClassSchema::new(ACCESSCTRL.name)
            .region("")
            .region("regs")
            .prop(PropSchema::new("enforce", ValueKind::Bool)),
        resetin::port(ClassSchema::new(BUSCTRL.name).region("").region("regs")),
        resetin::port(ClassSchema::new(TBMAN.name).region("").region("regs")),
        ClassSchema::new(GLITCH_DETECTOR.name)
            .region("")
            .region("regs"),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::resetin::testkit as line;

    #[test]
    fn the_resets_line_reaches_busctrl_and_tbman_and_no_other_kind() {
        for kind in [Kind::Psm, Kind::Accessctrl, Kind::GlitchDetector] {
            assert!(Sysctl::with_kind(kind).sink("reset", &[]).is_none());
        }
        let rd = |dev: &Sysctl, offset: u64| {
            let mut word = [0u8; 4];
            Aliased(Arc::clone(&dev.regs))
                .read(offset, &mut word, MemAttrs::DEFAULT)
                .unwrap();
            u32::from_le_bytes(word)
        };
        let wr = |dev: &Sysctl, offset: u64, value: u32| {
            Aliased(Arc::clone(&dev.regs))
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };

        let bus = Sysctl::with_kind(Kind::Busctrl);
        wr(&bus, BUS_PRIORITY, 0x1111);
        let pin = line::wire(&bus);
        // Held: deaf, and the registers are already back.
        assert_eq!(rd(&bus, BUS_PRIORITY_ACK), 0);
        wr(&bus, BUS_PRIORITY, 0x0101);
        line::set(&pin, false);
        assert_eq!(rd(&bus, BUS_PRIORITY), 0);
        assert_eq!(rd(&bus, BUS_PRIORITY_ACK), 1);
        assert_eq!(rd(&bus, BUS_PERFCTR0 + 4), BUS_PERFSEL_RESET);
        wr(&bus, BUS_PRIORITY, 0x0101);
        line::pulse(&pin);
        assert_eq!(rd(&bus, BUS_PRIORITY), 0);

        let tbman = Sysctl::with_kind(Kind::Tbman);
        let pin = line::wire(&tbman);
        assert_eq!(rd(&tbman, TBMAN_PLATFORM), 0, "held in reset");
        line::set(&pin, false);
        assert_eq!(rd(&tbman, TBMAN_PLATFORM), TBMAN_PLATFORM_ASIC);
    }

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Sysctl, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn try_write(dev: &Sysctl, offset: u64, value: u32) -> MemResult {
        Aliased(Arc::clone(&dev.regs)).write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
    }

    fn write(dev: &Sysctl, offset: u64, value: u32) {
        try_write(dev, offset, value).unwrap();
    }

    #[test]
    fn psm_done_reflects_frce_off_as_the_boot_rom_checks_it() {
        let dev = Sysctl::with_kind(Kind::Psm);
        assert_eq!(read(&dev, PSM_FRCE_ON), 0);
        assert_eq!(read(&dev, PSM_FRCE_OFF), 0);
        assert_eq!(read(&dev, PSM_WDSEL), 0);
        assert_eq!(read(&dev, PSM_DONE), PSM_MASK);
        // Steps 6c and 7: SET alias (0x4001a004) with PROC1, read back, CLR.
        let proc1 = 1 << 24;
        write(&dev, SET + PSM_FRCE_OFF, proc1);
        assert_eq!(read(&dev, PSM_FRCE_OFF) & proc1, proc1);
        assert_eq!(read(&dev, PSM_DONE), PSM_MASK & !proc1);
        write(&dev, CLR + PSM_FRCE_OFF, proc1);
        assert_eq!(read(&dev, PSM_FRCE_OFF), 0);
        assert_eq!(read(&dev, PSM_DONE), PSM_MASK);
        // The masks; DONE is read-only.
        for offset in [PSM_FRCE_ON, PSM_FRCE_OFF, PSM_WDSEL, PSM_DONE] {
            write(&dev, offset, 0xffff_ffff);
        }
        assert_eq!(read(&dev, PSM_FRCE_ON), PSM_MASK);
        assert_eq!(read(&dev, PSM_WDSEL), PSM_MASK);
        assert_eq!(read(&dev, PSM_DONE), 0);
    }

    /// The boot ROM's `reboot` writes `WDSEL = ~PROC_COLD` and, on the far
    /// side of the watchdog reset, tests it for `ROSC` or earlier before it
    /// will start the USB bootloader (`varm_boot_path.c`).
    #[test]
    fn psm_wdsel_survives_the_reset_it_selects_and_not_a_power_on() {
        let dev = Sysctl::with_kind(Kind::Psm);
        write(&dev, PSM_WDSEL, !1);
        write(&dev, PSM_FRCE_OFF, 1 << 24);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, PSM_WDSEL), PSM_MASK & !1);
        assert_ne!(read(&dev, PSM_WDSEL) & 0x7, 0, "ROSC or earlier");
        assert_eq!(read(&dev, PSM_FRCE_OFF), 0);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(read(&dev, PSM_WDSEL), 0);
        write(&dev, PSM_WDSEL, PSM_MASK);
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, PSM_WDSEL), 0);
    }

    #[test]
    fn accessctrl_reset_values() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        assert_eq!(read(&dev, AC_LOCK), 0x4);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0);
        assert_eq!(read(&dev, AC_CFGRESET), 0);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(read(&dev, AC_GPIO_NSMASK1), 0);
        // Spot checks against accessctrl.h, one per run of the table.
        for (offset, value) in [
            (0x14, 0xff), // ROM
            (0x40, 0xff), // SRAM9
            (0x44, 0xfc), // DMA
            (0x54, 0xfc), // PIO2
            (0x58, 0xb8), // CORESIGHT_TRACE
            (0x5c, 0xb8), // CORESIGHT_PERIPH
            (0x60, 0xff), // SYSINFO
            (0x64, 0xfc), // RESETS
            (0xa0, 0xfc), // UART0
            (0xac, 0xfc), // TBMAN
            (0xb0, 0xb8), // POWMAN
            (0xb4, 0xb8), // TRNG
            (0xb8, 0xf8), // SHA256
            (0xbc, 0xb8), // SYSCFG
            (0xe4, 0xb8), // XIP_QMI
            (0xe8, 0xf8), // XIP_AUX
        ] {
            assert_eq!(read(&dev, offset), value, "reset of {offset:#x}");
        }
        assert_eq!(read(&dev, 0xec), 0);
        assert_eq!(AC_RESETS.iter().map(|r| r.0).sum::<usize>(), 54);
    }

    #[test]
    fn accessctrl_needs_the_password_and_faults_without_it() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        // No password: a bus fault and no change, plainly or through an alias.
        assert_eq!(try_write(&dev, 0xa0, 0x0000_00ff), Err(BusError::BadAccess));
        assert_eq!(
            try_write(&dev, SET + 0xa0, 0xacc0_0003),
            Err(BusError::BadAccess)
        );
        assert_eq!(read(&dev, 0xa0), 0xfc);
        // A byte write is replicated and can never carry it.
        assert_eq!(
            Aliased(Arc::clone(&dev.regs)).write(0xa0, &[0xff], MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        // With it: only the low 8 bits exist.
        write(&dev, 0xa0, 0xacce_ffff);
        assert_eq!(read(&dev, 0xa0), 0xff);
        write(&dev, CLR + 0xa0, 0xacce_0003);
        assert_eq!(read(&dev, 0xa0), 0xfc);
        write(&dev, SET + 0xa0, 0xacce_0002);
        assert_eq!(read(&dev, 0xa0), 0xfe);
        write(&dev, XOR + 0xa0, 0xacce_00ff);
        assert_eq!(read(&dev, 0xa0), 0x01);
        // GPIO_NSMASK0/1 are the exception: no password, all 32 bits.
        write(&dev, AC_GPIO_NSMASK0, 0x1234_5678);
        write(&dev, AC_GPIO_NSMASK1, 0xffff_ffff);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0x1234_5678);
        assert_eq!(read(&dev, AC_GPIO_NSMASK1), 0xff00_ffff);
        write(&dev, AC_FORCE_CORE_NS, 0xacce_ffff);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0x2);
    }

    /// Datasheet §10.6, with `enforce`: who may write the block.
    #[test]
    fn accessctrl_writes_are_for_secure_privileged_code() {
        let dev = Sysctl::build(Kind::Accessctrl, true);
        let block = Aliased(Arc::clone(&dev.regs));
        let put = |offset: u64, value: u32, secure: bool, privileged: bool| {
            let attrs = MemAttrs::DEFAULT
                .with_secure(secure)
                .with_privileged(privileged);
            block.write(offset, &value.to_le_bytes(), attrs)
        };
        // Secure, privileged: as ever.
        assert_eq!(put(0xa0, 0xacce_00fe, true, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Unprivileged, in either state: a bus fault and no change.
        assert_eq!(put(0xa0, 0xacce_0000, true, false), Err(BusError::BadAccess));
        assert_eq!(put(0xa0, 0xacce_0000, false, false), Err(BusError::BadAccess));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Non-secure, privileged: only NSU moves, because NSP is set.
        assert_eq!(put(0xa0, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xff);
        assert_eq!(put(0xa0, 0xacce_0000, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // With NSP clear it does not.
        assert_eq!(put(0xa4, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa4), 0xfc);
        // And nothing else is Non-secure-writable.
        assert_eq!(put(AC_GPIO_NSMASK0, 0xffff_ffff, false, true), Ok(()));
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(put(AC_CFGRESET, 0xacce_0001, false, true), Ok(()));
        assert_eq!(read(&dev, 0xa0), 0xfe);
        // Reads are open to everyone.
        let mut buf = [0u8; 4];
        assert_eq!(block.read(0xa0, &mut buf, MemAttrs::DEFAULT), Ok(()));
        assert_eq!(u32::from_le_bytes(buf), 0xfe);
    }

    #[test]
    fn accessctrl_cfgreset_spares_lock_and_force_core_ns() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        write(&dev, 0x14, 0xacce_0000);
        write(&dev, 0xe8, 0xacce_0000);
        write(&dev, AC_GPIO_NSMASK0, 0xffff_ffff);
        write(&dev, AC_FORCE_CORE_NS, 0xacce_0002);
        write(&dev, AC_LOCK, 0xacce_0002);
        // Without the password CFGRESET faults and resets nothing.
        assert_eq!(try_write(&dev, AC_CFGRESET, 1), Err(BusError::BadAccess));
        assert_eq!(read(&dev, 0x14), 0);
        // The boot ROM's first write.
        write(&dev, AC_CFGRESET, 0xacce_0001);
        assert_eq!(read(&dev, AC_CFGRESET), 0);
        assert_eq!(read(&dev, 0x14), 0xff);
        assert_eq!(read(&dev, 0xe8), 0xf8);
        assert_eq!(read(&dev, AC_GPIO_NSMASK0), 0);
        assert_eq!(read(&dev, AC_FORCE_CORE_NS), 0x2);
        assert_eq!(read(&dev, AC_LOCK), 0x6);
    }

    #[test]
    fn accessctrl_lock_bits_only_ever_set() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        write(&dev, AC_LOCK, 0xacce_0001);
        assert_eq!(read(&dev, AC_LOCK), 0x5);
        write(&dev, AC_LOCK, 0xacce_0008);
        assert_eq!(read(&dev, AC_LOCK), 0xd);
        write(&dev, CLR + AC_LOCK, 0xacce_000f);
        assert_eq!(read(&dev, AC_LOCK), 0xd);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(read(&dev, AC_LOCK), 0x4);
    }

    #[test]
    fn busctrl_acknowledges_at_once_and_counts_nothing() {
        let dev = Sysctl::with_kind(Kind::Busctrl);
        assert_eq!(read(&dev, BUS_PRIORITY), 0);
        assert_eq!(read(&dev, BUS_PRIORITY_ACK), 1);
        assert_eq!(read(&dev, BUS_PERFCTR_EN), 0);
        for n in 0..4 {
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n), 0);
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n + 4), 0x1f);
        }
        for offset in (0..=0x2c).step_by(4) {
            write(&dev, offset, 0xffff_ffff);
        }
        assert_eq!(read(&dev, BUS_PRIORITY), 0x1111);
        assert_eq!(read(&dev, BUS_PRIORITY_ACK), 1);
        assert_eq!(read(&dev, BUS_PERFCTR_EN), 1);
        for n in 0..4 {
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n), 0);
            assert_eq!(read(&dev, BUS_PERFCTR0 + 8 * n + 4), 0x7f);
        }
        assert_eq!(read(&dev, 0x2c), 0);
    }

    #[test]
    fn tbman_reports_an_asic() {
        let dev = Sysctl::with_kind(Kind::Tbman);
        assert_eq!(read(&dev, TBMAN_PLATFORM), 1);
        write(&dev, TBMAN_PLATFORM, 0xffff_ffff);
        assert_eq!(read(&dev, TBMAN_PLATFORM), 1);
        assert_eq!(read(&dev, 0x4), 0);
    }

    #[test]
    fn the_glitch_detector_stores_locks_and_only_triggers_when_forced() {
        let dev = Sysctl::with_kind(Kind::GlitchDetector);
        assert_eq!(read(&dev, GD_ARM), 0x5bad);
        for offset in [GD_DISARM, GD_SENSITIVITY, GD_LOCK, GD_TRIG_STATUS] {
            assert_eq!(read(&dev, offset), 0);
        }
        write(&dev, GD_ARM, 0xffff_0000);
        write(&dev, GD_DISARM, 0xffff_dcaf);
        write(&dev, GD_SENSITIVITY, 0xffff_ffff);
        assert_eq!(read(&dev, GD_ARM), 0);
        assert_eq!(read(&dev, GD_DISARM), 0xdcaf);
        assert_eq!(read(&dev, GD_SENSITIVITY), 0xff00_ffff);
        // TRIG_FORCE sets TRIG_STATUS and reads zero; WC clears exactly the
        // bits written, plainly or through the CLR alias.
        write(&dev, GD_TRIG_FORCE, 0xff);
        assert_eq!(read(&dev, GD_TRIG_FORCE), 0);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xf);
        write(&dev, GD_TRIG_STATUS, 0x1);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xe);
        write(&dev, CLR + GD_TRIG_STATUS, 0x2);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xc);
        write(&dev, SET + GD_TRIG_STATUS, 0x4);
        assert_eq!(read(&dev, GD_TRIG_STATUS), 0xc);
        // LOCK freezes the configuration, itself included.
        write(&dev, GD_LOCK, 0x1ff);
        assert_eq!(read(&dev, GD_LOCK), 0xff);
        write(&dev, GD_ARM, 0x5bad);
        write(&dev, GD_LOCK, 0);
        assert_eq!(read(&dev, GD_ARM), 0);
        assert_eq!(read(&dev, GD_LOCK), 0xff);
    }

    #[test]
    fn snapshots_round_trip_to_identical_state() {
        for kind in [
            Kind::Psm,
            Kind::Accessctrl,
            Kind::Busctrl,
            Kind::Tbman,
            Kind::GlitchDetector,
        ] {
            let saved = Sysctl::with_kind(kind);
            // Disturb every register the block has, password included.
            for offset in (0..0xec).step_by(4) {
                let _ = try_write(&saved, offset, 0xacce_0055 ^ (offset as u32) << 8);
            }
            if kind == Kind::Accessctrl {
                write(&saved, AC_GPIO_NSMASK0, 0xdead_beef);
            }
            let restored = Sysctl::with_kind(kind);
            crate::dev::rp2::round_trip(&saved, &restored);
            let before = *saved.regs.words.lock();
            assert_eq!(before, *restored.regs.words.lock(), "{kind:?}");
            if kind != Kind::Tbman {
                assert_ne!(before, kind.power_on(), "{kind:?}");
            }
            Device::reset(&saved, ResetKind::Cold);
            assert_eq!(*saved.regs.words.lock(), kind.power_on(), "{kind:?}");
        }
    }
}
