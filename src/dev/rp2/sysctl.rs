//! The RP2350's small system-control blocks: five register files firmware
//! writes on the way up and never waits on.
//!
//! | Class | Base | Datasheet | What it is here |
//! | --- | --- | --- | --- |
//! | `rp.psm` | `0x4001_8000` | §7.4, power-on state machine | `FRCE_ON`, `FRCE_OFF`, `WDSEL` as storage; `DONE` follows `FRCE_OFF` |
//! | `rp.accessctrl` | `0x4006_0000` | §10.6, access control | every register with its reset value, the `0xacce` write password, `CFGRESET`, `LOCK`, who may write the block (`enforce`) and, given the machine's address space, **the bus filters** |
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
//! `LOCK` is honoured with `enforce` and a `processors` list: once a
//! master's bit is set, its writes to the block are ignored, silently —
//! "setting the LOCK bit does not affect whether an access raises a bus
//! error". A write from the DMA (`dma = <rp.dma>`) is always a bus fault.
//!
//! ## The bus filters
//!
//! §10.6.2: "Hardware filters on the system bus check each access against
//! the permission list for its destination. The filter shoots down accesses
//! which do not meet the criteria ...; the access does not reach its
//! destination, and instead a bus error is returned directly from the bus
//! fabric."
//!
//! That is what happens here when the object is given the address space the
//! peripherals are mapped in (`space = mem`, with a `clock`): each bus
//! access register becomes the [`Masters`] of the mappings at its
//! destination's addresses ([`TopologyGuard::admit`](crate::core::space::TopologyGuard::admit)), so the space itself
//! refuses the access, on the path every device access takes already. A
//! peripheral model knows nothing of it.
//!
//! | Bit | Admits |
//! | --- | --- |
//! | `SP` | Secure, privileged accesses |
//! | `SU` | Secure, unprivileged — with `SP` |
//! | `NSP` | Non-secure, privileged |
//! | `NSU` | Non-secure, unprivileged — with `NSP` |
//! | `CORE0`, `CORE1` | that processor at all (`processors = [cpu0, cpu1]`) |
//! | `DMA` | the DMA controller at all (`dma = dma`); a channel's transfers carry its `SECCFG_CHn` level |
//! | `DBG` | debug accesses — the monitor, gdb, a snapshot's peeks |
//!
//! **What it costs.** Nothing per access that was not being paid: the
//! filter is part of the constraints a mapping's leaf carries, where two
//! booleans used to be. A register write that changes a filter is a
//! retopology — the space is re-flattened and every processor's cached
//! translations are dropped — which is the right trade for registers
//! written a handful of times in a boot. A write that changes nothing (the
//! boot ROM's `CFGRESET`) costs nothing.
//!
//! **When it takes effect.** Before the next instruction. A write handler
//! cannot retopologise the space it was called through, so the block is
//! lazily advanced for this one purpose, exactly as [`qmi`](super::qmi)'s
//! flash windows are: the write marks the filters stale, the processor that
//! wrote stops at its next instruction boundary, and the change is made
//! there. Under `--threading parallel` it lands at the end of the round
//! instead.
//!
//! **What is filtered.** Every destination with a register that is a device
//! here (`AC_PORTS`), and the boot RAM, which §10.6.2.3 says "is hardwired
//! for Secure access only". What is not:
//!
//! * **The memories** — `ROM`, `XIP_MAIN`, `SRAM0`–`SRAM9` are storage. They
//!   reset fully open because "they are expected to be divided up by the
//!   processors' internal memory protection hardware", which the cores do
//!   (SAU, IDAU, MPU). Filtering them is possible — a filtered RAM mapping
//!   simply stops being host memory — and would cost every access to them.
//! * **The USB controller's dual-port RAM**, for the same reason: it is RAM,
//!   the boot ROM keeps a stack in it, and `USBCTRL` governs the registers
//!   at `0x5011_0000` only.
//! * **`FORCE_CORE_NS.CORE1`** as a change of what core 1 presents. It is
//!   approximated where it matters: with the bit set, core 1 is refused
//!   every destination that does not grant `NSP`, in any state. A
//!   destination that grants `NSP` but not `NSU`, or the other way about,
//!   holds core 1's Secure accesses to the Secure bits. The SIO does not
//!   bank on it.
//! * **`GPIO_NSMASK0/1`** are storage: no pin is granted to Non-secure code
//!   through the SIO, the IO and pad registers or the GPIO coprocessor —
//!   those blocks have no Non-secure half to grant them through.
//! * **The side effects of §10.6.2.2**: `RESETS` bits following their
//!   peripheral's accessibility, the null function on a Non-secure pin, PIO
//!   cross-block visibility, DREQ disconnection.
//! * The CoreSight and HSTX destinations, which nothing is mapped at.
//!
//! Without `space` the registers restrict nothing, as before.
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
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{
    AddressSpace, Masters, MemAttrs, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::WireId;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::validate::{ClassSchema, PropSchema};
use crate::machine::{BindCtx, Instance};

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
/// Secure, unprivileged; Secure, privileged.
const AC_SU: u32 = 1 << 2;
const AC_SP: u32 = 1 << 3;
/// The four managers: either processor, the DMA, the debugger.
const AC_CORE0: u32 = 1 << 4;
const AC_CORE1: u32 = 1 << 5;
const AC_DMA: u32 = 1 << 6;
const AC_DBG: u32 = 1 << 7;
/// `FORCE_CORE_NS.CORE1`.
const AC_FORCE_CORE1: u32 = 1 << 1;
/// `LOCK.CORE0`, `CORE1`, `DEBUG`.
const AC_LOCK_CORE0: u32 = 1 << 0;
const AC_LOCK_CORE1: u32 = 1 << 1;
const AC_LOCK_DEBUG: u32 = 1 << 3;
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

/// An APB slot and an AHB slot of the address map.
const APB: u64 = 0x8000;
const AHB: u64 = 0x10_0000;

/// Where each bus access register's destination is: `(register, base,
/// length)`, from the datasheet's address map (§2.2; `addressmap.h`). The
/// memories are not here (module docs).
const AC_PORTS: [(u64, u64, u64); 44] = [
    (0x44, 0x5000_0000, AHB),      // DMA
    (0x48, 0x5011_0000, 0x1_0000), // USBCTRL: the registers
    (0x4c, 0x5020_0000, AHB),      // PIO0
    (0x50, 0x5030_0000, AHB),      // PIO1
    (0x54, 0x5040_0000, AHB),      // PIO2
    (0x58, 0x5070_0000, AHB),      // CORESIGHT_TRACE
    (0x5c, 0x4014_0000, 0x1_0000), // CORESIGHT_PERIPH
    (0x60, 0x4000_0000, APB),      // SYSINFO
    (0x64, 0x4002_0000, APB),      // RESETS
    (0x68, 0x4002_8000, APB),      // IO_BANK0
    (0x6c, 0x4003_0000, APB),      // IO_BANK1, which is IO_QSPI
    (0x70, 0x4003_8000, APB),      // PADS_BANK0
    (0x74, 0x4004_0000, APB),      // PADS_QSPI
    (0x78, 0x4006_8000, APB),      // BUSCTRL
    (0x7c, 0x400a_0000, APB),      // ADC0
    (0x80, 0x400c_0000, APB),      // HSTX: control
    (0x80, 0x5060_0000, AHB),      //       and FIFO
    (0x84, 0x4009_0000, APB),      // I2C0
    (0x88, 0x4009_8000, APB),      // I2C1
    (0x8c, 0x400a_8000, APB),      // PWM
    (0x90, 0x4008_0000, APB),      // SPI0
    (0x94, 0x4008_8000, APB),      // SPI1
    (0x98, 0x400b_0000, APB),      // TIMER0
    (0x9c, 0x400b_8000, APB),      // TIMER1
    (0xa0, 0x4007_0000, APB),      // UART0
    (0xa4, 0x4007_8000, APB),      // UART1
    (0xa8, 0x4012_0000, 0x2_0000), // OTP: control, and the four data aliases
    (0xac, 0x4016_0000, APB),      // TBMAN
    (0xb0, 0x4010_0000, APB),      // POWMAN
    (0xb4, 0x400f_0000, APB),      // TRNG
    (0xb8, 0x400f_8000, APB),      // SHA256
    (0xbc, 0x4000_8000, APB),      // SYSCFG
    (0xc0, 0x4001_0000, APB),      // CLOCKS
    (0xc4, 0x4004_8000, APB),      // XOSC
    (0xc8, 0x400e_8000, APB),      // ROSC
    (0xcc, 0x4005_0000, APB),      // PLL_SYS
    (0xd0, 0x4005_8000, APB),      // PLL_USB
    (0xd4, 0x4010_8000, APB),      // TICKS
    (0xd8, 0x400d_8000, APB),      // WATCHDOG
    (0xdc, 0x4001_8000, APB),      // RSM, which is PSM
    (0xe0, 0x400c_8000, APB),      // XIP_CTRL
    (0xe4, 0x400d_0000, APB),      // XIP_QMI
    (0xe8, 0x5050_0000, AHB),      // XIP_AUX
    // Not a register: "Boot RAM is hardwired for Secure access only"
    // (§10.6.2.3). `AC_FIXED_SECURE` stands for the register it lacks.
    (AC_FIXED_SECURE, 0x400e_0000, APB),
];
/// The pseudo-register of a destination that is Secure-only by construction.
const AC_FIXED_SECURE: u64 = u64::MAX;

/// What a bus access register's value admits (§10.6.2). `force_core1` is
/// `FORCE_CORE_NS.CORE1`; `who` says which masters the processors and the
/// DMA are, where the board told us.
fn masters_of(value: u32, force_core1: bool, who: &Who) -> Masters {
    let sp = value & AC_SP != 0;
    let nsp = value & AC_NSP != 0;
    let states = [
        (true, true, sp),
        (true, false, sp && value & AC_SU != 0),
        (false, true, nsp),
        (false, false, nsp && value & AC_NSU != 0),
    ];
    let mut masters = Masters::ALL;
    for (secure, privileged, admitted) in states {
        if !admitted {
            masters = masters.without_state(secure, privileged);
        }
    }
    if value & AC_DBG == 0 {
        masters = masters.without_debug();
    }
    let refused = [
        (who.cores[0], value & AC_CORE0 == 0),
        // Core 1 made Non-secure is refused whatever does not admit
        // Non-secure, privileged accesses (module docs).
        (who.cores[1], value & AC_CORE1 == 0 || (force_core1 && !nsp)),
        (who.dma, value & AC_DMA == 0),
    ];
    for (id, refuse) in refused {
        if refuse && id != RequesterId::ANONYMOUS {
            masters = masters.without_requester(id);
        }
    }
    masters
}

/// Which masters the board's processors and DMA controller are.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Who {
    cores: [RequesterId; 2],
    dma: RequesterId,
}

/// ACCESSCTRL's hold on the address space: derived state, a function of the
/// registers, never serialized.
#[derive(Debug, Default)]
struct Filters {
    /// The space the destinations are mapped in. Weak: the space holds this
    /// block's own region.
    space: Option<Weak<AddressSpace>>,
    /// How the scheduler is told a change is owed.
    handle: Option<LazyHandle>,
    who: Who,
    /// What was last applied, per entry of [`AC_PORTS`]; empty before the
    /// first time.
    applied: Vec<Masters>,
}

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
    /// ACCESSCTRL's bus filters. A leaf: taken under `words` to read `who`,
    /// and never held across the space.
    filters: Mutex<Filters>,
    /// The filters were given a space to act on.
    bound: AtomicBool,
    /// The registers moved and the space has not been told.
    stale: AtomicBool,
    /// The tick the change is owed at: the next one after the write that
    /// made it, where its writer stood.
    owed_at: AtomicU64,
    /// The tick of its clock domain the block was last advanced to.
    tick: AtomicU64,
}

impl Registers {
    /// What every entry of [`AC_PORTS`] should admit now.
    fn wanted(&self) -> Vec<Masters> {
        let who = self.filters.lock().who;
        let words = self.words.lock();
        let force = words[idx(AC_FORCE_CORE_NS)] & AC_FORCE_CORE1 != 0;
        AC_PORTS
            .iter()
            .map(|(register, _, _)| match *register {
                AC_FIXED_SECURE => Masters::ALL.secure_only(),
                register => masters_of(words[idx(register)], force, &who),
            })
            .collect()
    }

    /// Bring the space's filters into line with the registers: now if the
    /// space can be retopologised from here, and otherwise at the next
    /// instruction boundary. Called, with no lock held, after anything
    /// [`Registers::wanted`] reads has changed.
    ///
    /// From inside a register write the space is held by that very access,
    /// so the change is owed instead: `stale` is set, the scheduler is told
    /// this device has an event, the processor whose write it was stops at
    /// its next instruction boundary, and [`Device::advance_to`] runs this
    /// again with nothing in flight. [`qmi`](super::qmi) has the long form.
    ///
    /// `writer` is the master whose write this follows, when there is one:
    /// the change is owed one tick after where *it* stands
    /// ([`LazyHandle::writer_tick`]), which is where the scheduler ends its
    /// round. The block's own tick is where the round began, and an event
    /// there is one the writer has already passed.
    fn refresh(&self, writer: Option<RequesterId>) {
        if !self.bound.load(Ordering::Relaxed) {
            return;
        }
        let wanted = self.wanted();
        let (space, handle, current) = {
            let filters = self.filters.lock();
            (
                filters.space.as_ref().and_then(Weak::upgrade),
                filters.handle.clone(),
                filters.applied == wanted,
            )
        };
        if current {
            self.stale.store(false, Ordering::Relaxed);
            return;
        }
        let Some(space) = space else {
            return;
        };
        if Registers::apply(&space, &wanted) {
            self.filters.lock().applied = wanted;
            self.stale.store(false, Ordering::Relaxed);
        } else {
            let here = self.tick.load(Ordering::Relaxed);
            let at = handle
                .as_ref()
                .zip(writer)
                .and_then(|(handle, writer)| handle.writer_tick(writer.0))
                .map_or(here, |tick| tick.max(here));
            self.owed_at.store(at.saturating_add(1), Ordering::Relaxed);
            self.stale.store(true, Ordering::Relaxed);
            if let Some(handle) = handle {
                handle.event_moved();
            }
        }
    }

    /// Admit `wanted` to every mapping at a filtered destination.
    /// **Retopology**, by the try-lock: false when the space is in use,
    /// which from a register write it is.
    fn apply(space: &AddressSpace, wanted: &[Masters]) -> bool {
        let Some(mut topo) = space.try_topology() else {
            return false;
        };
        // Whatever the board mapped inside a destination's addresses is that
        // destination: a block, its aliases, a second region of the device.
        let placed: Vec<_> = topo
            .mappings()
            .filter_map(|(id, mapping)| {
                AC_PORTS
                    .iter()
                    .position(|(_, base, len)| {
                        mapping.base >= *base && mapping.end() <= base + len
                    })
                    .map(|port| (id, wanted[port]))
            })
            .collect();
        for (id, masters) in placed {
            // The only error is "not a mapping of this space", and the id
            // came from this space a moment ago.
            let _ = topo.admit(id, masters);
        }
        true
    }

    /// `LOCK`'s bit for whoever is writing, or 0 for a master it has none
    /// for.
    fn lock_bit(who: &Who, attrs: MemAttrs) -> u32 {
        if attrs.debug {
            AC_LOCK_DEBUG
        } else if attrs.requester == RequesterId::ANONYMOUS {
            0
        } else if attrs.requester == who.cores[0] {
            AC_LOCK_CORE0
        } else if attrs.requester == who.cores[1] {
            AC_LOCK_CORE1
        } else {
            0
        }
    }

    /// An ACCESSCTRL write, held to §10.6's rules about who may make it.
    fn guarded_write(
        &self,
        words: &mut Words,
        offset: u64,
        wdata: u32,
        op: AliasOp,
        attrs: MemAttrs,
    ) -> MemResult {
        let who = self.filters.lock().who;
        // "Unprivileged writes, and writes from the DMA, return a bus
        // fault" — locked or not.
        let from_dma = who.dma != RequesterId::ANONYMOUS && attrs.requester == who.dma;
        if !attrs.debug && (from_dma || !attrs.privileged) {
            return Err(BusError::BadAccess);
        }
        // "Once a LOCK bit is written to 1, ACCESSCTRL silently ignores
        // writes from that master."
        if words[idx(AC_LOCK)] & Registers::lock_bit(&who, attrs) != 0 {
            return Ok(());
        }
        // Core 1 forced Non-secure writes as Non-secure code does.
        let forced = words[idx(AC_FORCE_CORE_NS)] & AC_FORCE_CORE1 != 0
            && who.cores[1] != RequesterId::ANONYMOUS
            && attrs.requester == who.cores[1];
        if attrs.debug || (attrs.secure && !forced) {
            return self.kind.write(words, offset, wdata, op);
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
        let result = {
            let mut words = self.words.lock();
            if self.enforce {
                self.guarded_write(&mut words, offset, wdata, op, attrs)
            } else {
                self.kind.write(&mut words, offset, wdata, op)
            }
        };
        // With the lock released: the filters follow the registers.
        if result.is_ok() && !attrs.debug {
            self.refresh(Some(attrs.requester));
        }
        result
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
    /// ACCESSCTRL: the objects `processors` and `dma` named, resolved to
    /// requester ids at bind.
    processors: Vec<String>,
    dma: Option<String>,
}

impl Sysctl {
    /// Validate `props` and build the `kind` block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property
    /// the class does not take was given — only `rp.accessctrl` takes any —
    /// or `processors` does not name exactly two.
    pub fn new(kind: Kind, props: &Props) -> Result<Sysctl> {
        let mut r = props.reader();
        let (mut enforce, mut processors, mut dma) = (false, Vec::new(), None);
        if kind == Kind::Accessctrl {
            enforce = r.or("enforce", false)?;
            if let Some(list) = r.optional_list("processors")? {
                processors = list
                    .iter()
                    .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                    .collect::<Result<Vec<String>>>()?;
            }
            dma = r.optional_link("dma")?.map(|l| String::from(l.as_str()));
        }
        r.finish()?;
        if !processors.is_empty() && processors.len() != 2 {
            return Err(Error::Property(alloc::format!(
                "`processors` names {} processor(s); an RP2350 has two, and the CORE0 and \
                 CORE1 bits are theirs in that order",
                processors.len()
            )));
        }
        let mut dev = Sysctl::build(kind, enforce);
        dev.processors = processors;
        dev.dma = dma;
        Ok(dev)
    }

    /// ACCESSCTRL built by hand: every rule about who may write it enforced.
    #[must_use]
    pub fn enforcing() -> Sysctl {
        Sysctl::build(Kind::Accessctrl, true)
    }

    /// Say which masters the two processors and the DMA controller are, for
    /// the `CORE0`, `CORE1` and `DMA` bits and for `LOCK`. What
    /// [`Instance::bind`] does with `processors` and `dma`;
    /// [`RequesterId::ANONYMOUS`] is "not known", and that master is then
    /// never singled out.
    pub fn attach_masters(&self, cores: [RequesterId; 2], dma: RequesterId) {
        self.regs.filters.lock().who = Who { cores, dma };
        self.regs.refresh(None);
    }

    /// Give ACCESSCTRL the space its destinations are mapped in, so that its
    /// registers filter the bus (module docs). What [`Instance::bind`] does
    /// for an object that says `space =`. A no-op for the other four blocks.
    ///
    /// The filters are applied here if the space is free, and otherwise as
    /// soon as a scheduler has handed the device its [`LazyHandle`].
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        if self.regs.kind != Kind::Accessctrl {
            return;
        }
        self.regs.filters.lock().space = Some(Arc::downgrade(space));
        self.regs.bound.store(true, Ordering::Relaxed);
        self.regs.refresh(None);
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
            filters: Mutex::with_rank(LockRank::LEAF, Filters::default()),
            bound: AtomicBool::new(false),
            stale: AtomicBool::new(false),
            owed_at: AtomicU64::new(0),
            tick: AtomicU64::new(0),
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
            processors: Vec::new(),
            dma: None,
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
        drop(words);
        self.regs.refresh(None);
    }

    fn after_load(&self) {
        // The filters are derived: a restored machine works them out again.
        self.regs.refresh(None);
    }

    // The lazy contract, for one purpose: a retopology owed from inside a
    // register write is made at the next instruction boundary
    // (`Registers::refresh`). `next_event_tick` is `None` unless something
    // is owed, so the block costs the scheduler nothing.

    fn is_lazy(&self) -> bool {
        self.regs.bound.load(Ordering::Relaxed)
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.tick.fetch_max(tick, Ordering::Relaxed);
        if self.regs.stale.load(Ordering::Relaxed) {
            self.regs.refresh(None);
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        // Plain atomic loads: the scheduler asks under its own leaf lock.
        // Never at or behind the block's own tick, which is the one thing
        // an event tick may not be.
        self.regs.stale.load(Ordering::Relaxed).then(|| {
            let tick = self.regs.tick.load(Ordering::Relaxed);
            self.regs.owed_at.load(Ordering::Relaxed).max(tick + 1)
        })
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // A line in every processor's view of the round, which is what
        // lets an event this block takes on in the middle of one end the
        // round of the processor whose write it was: on a board whose two
        // cores share a crystal nothing else places the event at its writer
        // (`core::sched`, `LazySlot::places_writes_for`).
        handle.read_at_readers();
        self.regs.filters.lock().handle = Some(handle);
        self.regs.refresh(None);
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

impl Instance for Sysctl {
    /// # Errors
    ///
    /// If `processors` or `dma` names something this machine does not have.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if self.regs.kind != Kind::Accessctrl {
            return Ok(());
        }
        let mut who = Who::default();
        for (core, path) in self.processors.iter().enumerate() {
            who.cores[core] = ctx.peer(path)?.requester();
        }
        if let Some(path) = &self.dma {
            who.dma = ctx.peer(path)?.requester();
        }
        self.attach_masters(who.cores, who.dma);
        // Optional: without `space =` the registers restrict nothing.
        if let Some(space) = ctx.space() {
            self.attach_space(space);
        }
        Ok(())
    }
}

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
    summary: "RP2350 access control: the registers, who may write them, and the bus filters \
              they program in front of every peripheral of the space it is given",
    properties: &[
        PropertySpec {
            name: "enforce",
            kind: ValueKind::Bool,
            required: false,
            summary: "hold writes to the block to the datasheet's rules: Secure privileged \
                      only, but for NSU bits from Non-secure privileged code; LOCK; no DMA \
                      (default false)",
        },
        PropertySpec {
            name: "processors",
            kind: ValueKind::List,
            required: false,
            summary: "the two cores, in order: whose accesses the CORE0 and CORE1 bits and \
                      LOCK are about",
        },
        PropertySpec {
            name: "dma",
            kind: ValueKind::Link,
            required: false,
            summary: "the DMA controller: whose accesses the DMA bits are about",
        },
    ],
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
            .prop(PropSchema::new("enforce", ValueKind::Bool))
            .prop(PropSchema::new("processors", ValueKind::List))
            .prop(PropSchema::new("dma", ValueKind::Link)),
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

    // -- the bus filters -----------------------------------------------------

    use crate::core::space::AccessConstraints;
    use crate::core::value::Width;

    const UART0: u64 = 0x4007_0000;
    const TIMER0: u64 = 0x400b_0000;
    const POWMAN: u64 = 0x4010_0000;
    const BOOTRAM: u64 = 0x400e_0000;
    const OTP_DATA: u64 = 0x4013_0000;
    const AC_UART0: u64 = 0xa0;
    const AC_TIMER0: u64 = 0x98;
    const AC_POWMAN: u64 = 0xb0;
    const AC_OTP: u64 = 0xa8;
    const CORE0: RequesterId = RequesterId(11);
    const CORE1: RequesterId = RequesterId(12);
    const DMA: RequesterId = RequesterId(40);

    /// A peripheral that counts what reaches it.
    #[derive(Debug, Default)]
    struct Port(AtomicU64);

    impl MemOps for Port {
        fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
            self.0.fetch_add(1, Ordering::Relaxed);
            dst.fill(0);
            Ok(())
        }

        fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
            self.0.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }

        fn constraints(&self) -> AccessConstraints {
            AccessConstraints::IO
        }
    }

    /// ACCESSCTRL over a space with a few of its destinations in it.
    struct Board {
        space: Arc<AddressSpace>,
        dev: Sysctl,
        uart: Arc<Port>,
    }

    fn board() -> Board {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let dev = Sysctl::enforcing();
        let uart = Arc::new(Port::default());
        {
            let mut t = space.topology();
            t.map(Region::io("uart0", 0x4000, uart.clone()), UART0)
                .unwrap();
            for base in [TIMER0, POWMAN, BOOTRAM, OTP_DATA, 0x4015_8000] {
                t.map(Region::io("port", 0x4000, Arc::new(Port::default())), base)
                    .unwrap();
            }
            t.map(Arc::clone(&dev.region), 0x4006_0000).unwrap();
        }
        dev.attach_masters([CORE0, CORE1], DMA);
        dev.attach_space(&space);
        Board { space, dev, uart }
    }

    const fn attrs(secure: bool, privileged: bool) -> MemAttrs {
        MemAttrs::DEFAULT
            .with_secure(secure)
            .with_privileged(privileged)
            .with_requester(CORE0)
    }
    const SP: MemAttrs = attrs(true, true);
    const SU: MemAttrs = attrs(true, false);
    const NSP: MemAttrs = attrs(false, true);
    const NSU: MemAttrs = attrs(false, false);

    impl Board {
        fn reaches(&self, addr: u64, attrs: MemAttrs) -> bool {
            self.space.read(addr, Width::U32, attrs).is_ok()
        }

        /// The four states, most privileged first.
        fn states(&self, addr: u64) -> [bool; 4] {
            [SP, SU, NSP, NSU].map(|a| self.reaches(addr, a))
        }

        /// A Secure, privileged write of a bus access register from core 0,
        /// outside any access — so the filters follow at once.
        fn set(&self, register: u64, value: u32) {
            Aliased(Arc::clone(&self.dev.regs))
                .write(register, &(0xacce_0000 | value).to_le_bytes(), SP)
                .unwrap();
        }
    }

    #[test]
    fn the_bus_filters_come_up_at_the_reset_permissions() {
        let b = board();
        // 0xfc: Secure only, from anybody.
        assert_eq!(b.states(UART0), [true, true, false, false]);
        assert_eq!(b.states(OTP_DATA), [true, true, false, false]);
        // 0xb8: Secure and privileged, and not the DMA.
        assert_eq!(b.states(POWMAN), [true, false, false, false]);
        assert!(!b.reaches(POWMAN, SP.with_requester(DMA)));
        assert!(b.reaches(UART0, SP.with_requester(DMA)));
        assert!(b.reaches(UART0, SP.with_requester(CORE1)));
        // The boot RAM is Secure-only with no register to say so.
        assert_eq!(b.states(BOOTRAM), [true, true, false, false]);
        // A destination with no register is not filtered, and neither is
        // ACCESSCTRL itself, which everybody may read.
        assert_eq!(b.states(0x4015_8000), [true; 4]);
        assert_eq!(b.states(0x4006_0000 + AC_UART0), [true; 4]);
        // A refused access never reached the peripheral.
        let before = b.uart.0.load(Ordering::Relaxed);
        assert_eq!(
            b.space.write(UART0, Width::U32, 0x55, NSP),
            Err(BusError::BadAccess)
        );
        assert_eq!(b.uart.0.load(Ordering::Relaxed), before);
    }

    #[test]
    fn a_bus_access_register_admits_exactly_what_its_bits_say() {
        let b = board();
        // The whole byte, one bit at a time below `SP` and `NSP`.
        b.set(AC_UART0, 0xff);
        assert_eq!(b.states(UART0), [true; 4]);
        b.set(AC_UART0, 0xfe);
        assert_eq!(b.states(UART0), [true, true, true, false]);
        b.set(AC_UART0, 0xfa);
        assert_eq!(b.states(UART0), [true, false, true, false]);
        // `SU` and `NSU` are in addition to `SP` and `NSP`.
        b.set(AC_UART0, 0xf5);
        assert_eq!(b.states(UART0), [false; 4]);
        b.set(AC_UART0, 0xf2);
        assert_eq!(b.states(UART0), [false, false, true, false]);
        // One register, one destination.
        assert_eq!(b.states(TIMER0), [true, true, false, false]);

        // The managers.
        b.set(AC_UART0, 0xff & !AC_CORE1);
        assert!(b.reaches(UART0, SP));
        assert!(!b.reaches(UART0, SP.with_requester(CORE1)));
        assert!(b.reaches(UART0, SP.with_requester(DMA)));
        b.set(AC_UART0, 0xff & !(AC_CORE0 | AC_DMA));
        assert!(!b.reaches(UART0, SP));
        assert!(!b.reaches(UART0, NSU.with_requester(DMA)));
        assert!(b.reaches(UART0, SU.with_requester(CORE1)));
        // The debugger has a bit, and is otherwise Secure and privileged.
        assert!(b.reaches(UART0, MemAttrs::DEBUG));
        b.set(AC_UART0, 0xff & !AC_DBG);
        assert!(!b.reaches(UART0, MemAttrs::DEBUG));
        assert!(b.reaches(UART0, SP));

        // OTP's register covers the control block and the data aliases.
        b.set(AC_OTP, 0xff);
        assert_eq!(b.states(OTP_DATA), [true; 4]);

        // CFGRESET puts the filters back with the registers.
        b.set(AC_CFGRESET, 1);
        assert_eq!(b.states(UART0), [true, true, false, false]);
        assert_eq!(b.states(OTP_DATA), [true, true, false, false]);
    }

    /// The Non-secure side grants its own unprivileged code, and the filter
    /// follows that write too.
    #[test]
    fn non_secure_code_opens_its_peripheral_to_unprivileged_code() {
        let b = board();
        b.set(AC_TIMER0, 0xfe);
        assert_eq!(b.states(TIMER0), [true, true, true, false]);
        Aliased(Arc::clone(&b.dev.regs))
            .write(AC_TIMER0, &0xacce_0001u32.to_le_bytes(), NSP)
            .unwrap();
        assert_eq!(read(&b.dev, AC_TIMER0), 0xff);
        assert_eq!(b.states(TIMER0), [true; 4]);
    }

    /// FORCE_CORE_NS keeps core 1 out of whatever Non-secure code is kept
    /// out of, whatever state core 1 says it is in.
    #[test]
    fn force_core_ns_shuts_core_1_out_of_secure_peripherals() {
        let b = board();
        let core1 = SP.with_requester(CORE1);
        assert!(b.reaches(UART0, core1));
        b.set(AC_FORCE_CORE_NS, AC_FORCE_CORE1);
        assert!(!b.reaches(UART0, core1));
        assert!(b.reaches(UART0, SP), "core 0 is as it was");
        b.set(AC_UART0, 0xfe);
        assert!(b.reaches(UART0, core1), "granted to Non-secure, privileged");
        // And its writes to ACCESSCTRL are a Non-secure master's: ignored.
        Aliased(Arc::clone(&b.dev.regs))
            .write(AC_TIMER0, &0xacce_00ffu32.to_le_bytes(), core1)
            .unwrap();
        assert_eq!(read(&b.dev, AC_TIMER0), 0xfc);
        // CFGRESET does not undo it.
        b.set(AC_CFGRESET, 1);
        assert!(!b.reaches(UART0, core1));
    }

    #[test]
    fn a_locked_master_is_ignored_and_the_dma_always_faults() {
        let b = board();
        let regs = Aliased(Arc::clone(&b.dev.regs));
        let put = |attrs: MemAttrs| regs.write(AC_UART0, &0xacce_00ffu32.to_le_bytes(), attrs);
        // The DMA may never write the block, at any level.
        assert_eq!(put(SP.with_requester(DMA)), Err(BusError::BadAccess));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
        // Lock core 1 out: its write is taken without complaint and does
        // nothing, core 0's still lands.
        b.set(AC_LOCK, AC_LOCK_CORE1);
        assert_eq!(put(SP.with_requester(CORE1)), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
        assert_eq!(b.states(UART0), [true, true, false, false]);
        // An unprivileged write is still a fault, and so is the DMA's.
        assert_eq!(put(SU.with_requester(CORE1)), Err(BusError::BadAccess));
        assert_eq!(put(SP.with_requester(DMA)), Err(BusError::BadAccess));
        assert_eq!(put(SP), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xff);
        // The debugger's bit is its own.
        b.set(AC_LOCK, AC_LOCK_DEBUG);
        b.set(AC_UART0, 0xfc);
        assert_eq!(put(MemAttrs::DEBUG), Ok(()));
        assert_eq!(read(&b.dev, AC_UART0), 0xfc);
    }

    /// A write made through the space cannot retopologise it: the change is
    /// owed, the block asks for an event, and the next advance makes it.
    #[test]
    fn a_write_through_the_space_takes_effect_at_the_next_advance() {
        let b = board();
        assert!(Device::is_lazy(&b.dev));
        assert_eq!(Device::next_event_tick(&b.dev), None);
        {
            let view = b.space.view();
            view.write(0x4006_0000 + AC_UART0, Width::U32, 0xacce_00ff, SP)
                .unwrap();
            // Still as it was while the access is in flight.
            assert!(view.read(UART0, Width::U32, NSU).is_err());
        }
        assert_eq!(Device::next_event_tick(&b.dev), Some(1));
        Device::advance_to(&b.dev, 5);
        assert_eq!(Device::next_event_tick(&b.dev), None);
        assert_eq!(b.states(UART0), [true; 4]);
        // A write that changes no filter owes nothing.
        b.space
            .write(0x4006_0000 + AC_UART0, Width::U32, 0xacce_00ff, SP)
            .unwrap();
        assert_eq!(Device::next_event_tick(&b.dev), None);
    }

    /// The filters are derived state: a restored block applies what it was
    /// restored to, and a reset puts them back with the registers.
    #[test]
    fn the_filters_follow_a_restore_and_a_reset() {
        let saved = board();
        saved.set(AC_UART0, 0xff);
        saved.set(AC_POWMAN, 0xff);
        let restored = board();
        crate::dev::rp2::round_trip(&saved.dev, &restored.dev);
        assert_eq!(restored.states(UART0), [true; 4]);
        assert_eq!(restored.states(POWMAN), [true; 4]);

        Device::reset(&restored.dev, ResetKind::Warm);
        assert_eq!(restored.states(UART0), [true, true, false, false]);
        assert_eq!(restored.states(POWMAN), [true, false, false, false]);
    }

    /// Without a space the registers are what they always were.
    #[test]
    fn without_a_space_nothing_is_lazy_and_nothing_is_filtered() {
        let dev = Sysctl::with_kind(Kind::Accessctrl);
        assert!(!Device::is_lazy(&dev));
        write(&dev, AC_UART0, 0xacce_0000);
        assert_eq!(Device::next_event_tick(&dev), None);
        // And the other four blocks never are.
        let space = Arc::new(AddressSpace::new("mem", 32));
        let psm = Sysctl::with_kind(Kind::Psm);
        psm.attach_space(&space);
        assert!(!Device::is_lazy(&psm));
    }
}
