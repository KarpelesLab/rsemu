//! The Generic Interrupt Controller, version 2: the distributor and the CPU
//! interface.
//!
//! # Source
//!
//! *ARM Generic Interrupt Controller Architecture Specification, version 2.0*
//! (ARM IHI 0048) — the programmers' model of chapter 4 (`GICD_*`), chapter 4
//! again for the CPU interface (`GICC_*`), and the interrupt handling and
//! prioritization of chapter 3. Nothing else was consulted and no driver of
//! any licence was read.
//!
//! # Why version 2 and not version 3
//!
//! `docs/platforms/arm64-virt.md` argues this at length; the short form is
//! that GICv2 is **entirely memory-mapped**, and GICv3 is not.
//!
//! * A GICv2 CPU interface is a register block at an address. A GICv3 one is a
//!   *system register* file — `ICC_IAR1_EL1`, `ICC_EOIR1_EL1`, `ICC_PMR_EL1`,
//!   `ICC_SRE_EL1` and a dozen more — which would put an interrupt controller
//!   inside `cpu.arm.a64`'s `MRS`/`MSR` path, where the board cannot reach it
//!   and where a board *without* a GIC would still carry it.
//! * GICv3 replaces the distributor's per-CPU half with a **redistributor per
//!   core**, at its own stride, holding the banked SGI and PPI state and the
//!   LPI configuration and pending tables. That is a second register file and
//!   a per-core address calculation before a single interrupt is delivered.
//! * GICv3 adds LPIs and, in practice, an ITS to route them — which is a
//!   command queue the controller DMA-walks. Message-signalled interrupts on
//!   this board have nothing to signal them.
//! * A `virt` board may legitimately present either. GICv2 supports up to
//!   eight CPUs and 1020 interrupt ids, which is more than this board has any
//!   use for, and a kernel that finds `arm,cortex-a15-gic` in its tree binds
//!   the driver it has had since 2012.
//!
//! GICv3 is the right thing to build the day this board wants more than eight
//! cores or wants MSIs. Until then it is a redistributor-per-core design
//! bought with nothing.
//!
//! # The three kinds of interrupt id
//!
//! ```text
//!   0  - 15   SGI   software generated, written to GICD_SGIR — banked per CPU
//!   16 - 31   PPI   private peripheral, one instance per CPU — banked per CPU
//!   32 - …    SPI   shared peripheral, one instance, routed by GICD_ITARGETSR
//! ```
//!
//! *Banked* is the word that carries the work: interrupt 27 is a different
//! interrupt on each core, with its own enable, its own pending bit and its own
//! priority, and a distributor that stored one copy of it would have two cores
//! sharing a timer. So the state below is `[[…; 32]; cpus]` for the low ids and
//! a flat array above them, which is the register map's own shape.
//!
//! # Which core is asking
//!
//! Banking is only half of it: `GICD_ISENABLER0` is *one address* and one
//! register per core, so the block has to know who issued the access. It does,
//! and it always could — [`MemAttrs::requester`] identifies the initiator,
//! `cpu.arm.a64` stamps it on every access it makes, and `core::space` carries
//! it to the leaf unchanged. What was missing was the map from a requester id
//! to a CPU interface number, because an id is allocated at realize time by
//! declaration order and a machine file cannot write one down.
//!
//! So the file names the *processors* — `processors = [cpu0, cpu1]` — and
//! [`Gic::bind`] resolves them through
//! [`BindCtx::peer`](crate::machine::BindCtx::peer), which exists for exactly
//! this. `pc.lapic` does the identical thing for the architectural local-APIC
//! page and `core::space` needed no change for either. See
//! `Registers::cpu_of` (private) for what an access from something that is
//! *not* a processor gets.
//!
//! # Why the generic timer arrives here at all
//!
//! `machines/a64-mini.machine` says the generic timer is *inside* the core and
//! goes to `IRQ` without crossing the board — which is true of that board,
//! because it has no interrupt controller for the timer to arrive at. On this
//! board it does: the timer is a private peripheral interrupt, the core drives
//! `cntv`/`cntp` out to `gic.ppi11`/`gic.ppi14`, and the GIC drives `nIRQ`
//! back. A kernel that has enabled PPI 27 in the distributor and then takes an
//! interrupt the distributor never saw reads `GICC_IAR`, is told 1023
//! (spurious), returns, and takes it again forever — which is the failure this
//! wiring exists to avoid, and it is a live-lock rather than a crash.
//!
//! # Locking
//!
//! One [`LockRank::DEVICE`] lock over the whole state, and the per-CPU output
//! lines at [`LockRank::LEAF`]. A core reaches `GICC_IAR` while holding its own
//! `BUS`-ranked execution lock, so everything here ranks below `BUS`
//! (`CLAUDE.md`, the ranked lock order); the outward call that follows —
//! driving `nIRQ` — is made with the state lock **released**, which is the
//! re-entrancy contract and is what stops a claim from re-entering the
//! distributor through the core it just interrupted.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::realize::{BindCtx, Instance};

use super::dt::{DtSource, IntSpec, NodeKind, NodeSpec};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "arm.gic";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the distributor answers (IHI 0048 §4.1.2).
pub const DIST_WINDOW_LEN: u64 = 0x1000;

/// How much address space the CPU interface answers.
///
/// 8 KiB rather than 4: `GICC_DIR` lives at `0x1000`, past the first page, and
/// a kernel that finds a 4 KiB CPU interface in its device tree says so.
pub const CPU_WINDOW_LEN: u64 = 0x2000;

/// The first shared peripheral interrupt id.
pub const SPI_BASE: u32 = 32;

/// The first private peripheral interrupt id.
pub const PPI_BASE: u32 = 16;

/// How many interrupt ids are banked per CPU: the sixteen SGIs and the
/// sixteen PPIs.
const BANKED: usize = 32;

/// The software generated interrupts, 0-15.
const SGIS: usize = 16;

/// The id `GICC_IAR` returns when there is nothing to claim (IHI 0048 §3.2.4).
pub const SPURIOUS: u32 = 1023;

/// The largest interrupt id GICv2 has room for.
pub const MAX_INTID: u32 = 1020;

/// The most CPU interfaces a GICv2 has (`GICD_TYPER.CPUNumber` is three bits).
pub const MAX_CPUS: u64 = 8;

/// How many priority bits are implemented.
///
/// Five, so the low three bits of every priority read back as zero. A driver
/// discovers this by writing `0xff` to a priority register and reading it back,
/// and it matters: the number of implemented bits is how a kernel decides which
/// priority values it can use to preempt with.
const PRIORITY_MASK: u8 = 0xf8;

/// The priority a CPU interface reports when nothing is active — lower
/// priority than any real interrupt, because on a GIC bigger is weaker.
const IDLE_PRIORITY: u8 = 0xff;

/// `GICD_IIDR`: implementer Arm (JEP106 `0x43b`), revision 2.
const GICD_IIDR: u32 = 0x0200_043b;

/// `GICC_IIDR`: implementer Arm, architecture version 2 in bits 19:16.
const GICC_IIDR: u32 = 0x0002_043b;

/// How much address space a **version 1** CPU interface answers: one 256-byte
/// block. There is no `GICC_DIR` in GICv1 — splitting priority drop from
/// deactivation is a v2 addition — so nothing lives past `0xfc`, and in the
/// Cortex-A9 MPCore private region the distributor begins `0xf00` bytes later
/// (*Cortex-A9 MPCore TRM*, DDI 0407, §1.5, the private memory region map:
/// CPU interface at `0x0100`-`0x01ff`, distributor at `0x1000`-`0x1fff`).
pub const CPU_WINDOW_LEN_V1: u64 = 0x100;

/// `ICDIIDR` of the interrupt controller integrated in the Cortex-A9 MPCore:
/// implementer Arm (`0x43b`) with the part's variant and revision above it
/// (DDI 0407 chapter 3, the distributor's register summary).
///
/// No driver of the period branches on it — the GICv1 programming sequence
/// finds the controller by its compatible string or its base address and sizes
/// it from `ICDICTR` — so this is here for a guest that prints it.
const ICDIIDR_A9: u32 = 0x0102_043b;

/// `ICCIIDR` of the same controller: part number `0x390` in 31:20, the
/// architecture version (1) in 19:16, revision in 15:12, implementer Arm in
/// 11:0 (DDI 0407 chapter 3, the CPU interface's register summary).
const ICCIIDR_A9: u32 = 0x3901_243b;

/// What one interrupt's configuration says: level-sensitive or edge-triggered.
///
/// Two bits per interrupt in `GICD_ICFGR`, of which only the top one means
/// anything: `0b00` is level, `0b10` is edge (IHI 0048 §4.3.13).
const CFG_EDGE: u8 = 0b10;

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// `GICD_CTLR` bit 0: the distributor forwards nothing while it is clear.
    dist_enabled: bool,
    /// Per-CPU `GICC_CTLR` bit 0.
    cpu_enabled: Vec<bool>,
    /// Per-CPU `GICC_PMR`: an interrupt is only signalled if its priority is
    /// numerically *lower* than this.
    pmr: Vec<u8>,
    /// Per-CPU `GICC_BPR`, stored and reported. This model does not implement
    /// preemption groups, so nothing divides by it.
    bpr: Vec<u8>,
    /// Per-CPU stack of active priorities, innermost last. Empty means idle.
    running: Vec<Vec<u8>>,
    /// Per-CPU stack of active interrupt ids, parallel to `running`, so an
    /// `EOIR` for the wrong id can be refused.
    active_stack: Vec<Vec<u32>>,

    /// Banked enable bits: `banked_enabled[cpu][intid]` for `intid < 32`.
    banked_enabled: Vec<[bool; BANKED]>,
    /// Banked pending bits — the latch, not the input line.
    banked_pending: Vec<[bool; BANKED]>,
    /// Banked active bits.
    banked_active: Vec<[bool; BANKED]>,
    /// Banked priorities.
    banked_priority: Vec<[u8; BANKED]>,
    /// Banked configuration, two bits each, packed one interrupt per byte.
    banked_config: Vec<[u8; BANKED]>,
    /// What the PPI input lines are doing, per CPU. SGIs have no line.
    banked_line: Vec<[bool; BANKED]>,

    /// Shared enable bits, indexed by `intid - 32`.
    enabled: Vec<bool>,
    /// Shared pending latches.
    pending: Vec<bool>,
    /// Shared active bits.
    active: Vec<bool>,
    /// Shared priorities.
    priority: Vec<u8>,
    /// Shared target CPU masks, one bit per CPU interface.
    targets: Vec<u8>,
    /// Shared configuration, two bits each.
    config: Vec<u8>,
    /// What the SPI input lines are doing.
    line: Vec<bool>,
    /// SGIs are permanently enabled: their enable bits read as one and
    /// ignore writes. Configuration (`sgis-enabled`), not guest state.
    sgis_fixed: bool,
}

impl State {
    fn new(cpus: usize, spis: usize, sgis_fixed: bool) -> State {
        let mut banked_enabled = alloc::vec![[false; BANKED]; cpus];
        if sgis_fixed {
            for bank in &mut banked_enabled {
                bank[..SGIS].fill(true);
            }
        }
        State {
            sgis_fixed,
            dist_enabled: false,
            cpu_enabled: alloc::vec![false; cpus],
            pmr: alloc::vec![0; cpus],
            bpr: alloc::vec![2; cpus],
            running: alloc::vec![Vec::new(); cpus],
            active_stack: alloc::vec![Vec::new(); cpus],
            banked_enabled,
            banked_pending: alloc::vec![[false; BANKED]; cpus],
            banked_active: alloc::vec![[false; BANKED]; cpus],
            banked_priority: alloc::vec![[0u8; BANKED]; cpus],
            // PPIs come out of reset level-sensitive and SGIs edge-triggered,
            // and both fields are read-only on real hardware. This model keeps
            // them writable and simply starts them right.
            banked_config: alloc::vec![{
                let mut cfg = [0u8; BANKED];
                for slot in cfg.iter_mut().take(PPI_BASE as usize) {
                    *slot = CFG_EDGE;
                }
                cfg
            }; cpus],
            banked_line: alloc::vec![[false; BANKED]; cpus],
            enabled: alloc::vec![false; spis],
            pending: alloc::vec![false; spis],
            active: alloc::vec![false; spis],
            priority: alloc::vec![0; spis],
            targets: alloc::vec![0; spis],
            config: alloc::vec![0; spis],
            line: alloc::vec![false; spis],
        }
    }

    /// Whether `intid` is pending for `cpu`, counting the input line for a
    /// level-sensitive interrupt.
    ///
    /// A level-sensitive interrupt has no latch of its own: it is pending for
    /// exactly as long as its line is asserted, which is why a device that
    /// forgets to clear its own status register re-enters its handler.
    fn is_pending(&self, cpu: usize, intid: u32) -> bool {
        if intid < BANKED as u32 {
            let i = intid as usize;
            self.banked_pending[cpu][i]
                || (self.banked_config[cpu][i] & CFG_EDGE == 0 && self.banked_line[cpu][i])
        } else {
            let Some(i) = self.spi_index(intid) else {
                return false;
            };
            self.pending[i] || (self.config[i] & CFG_EDGE == 0 && self.line[i])
        }
    }

    fn is_enabled(&self, cpu: usize, intid: u32) -> bool {
        if intid < BANKED as u32 {
            self.banked_enabled[cpu][intid as usize]
        } else {
            self.spi_index(intid)
                .is_some_and(|i| self.enabled[i] && self.targets[i] & (1 << cpu) != 0)
        }
    }

    fn is_active(&self, cpu: usize, intid: u32) -> bool {
        if intid < BANKED as u32 {
            self.banked_active[cpu][intid as usize]
        } else {
            self.spi_index(intid).is_some_and(|i| self.active[i])
        }
    }

    fn priority_of(&self, cpu: usize, intid: u32) -> u8 {
        if intid < BANKED as u32 {
            self.banked_priority[cpu][intid as usize]
        } else {
            self.spi_index(intid)
                .map_or(IDLE_PRIORITY, |i| self.priority[i])
        }
    }

    /// The index into the shared arrays, or `None` for an id this block does
    /// not implement.
    fn spi_index(&self, intid: u32) -> Option<usize> {
        let i = intid.checked_sub(SPI_BASE)? as usize;
        (i < self.enabled.len()).then_some(i)
    }

    /// The running priority of `cpu`: the innermost active interrupt's, or
    /// idle.
    fn running_priority(&self, cpu: usize) -> u8 {
        self.running[cpu].last().copied().unwrap_or(IDLE_PRIORITY)
    }

    /// How many interrupt ids the distributor implements, including the
    /// banked ones.
    fn intids(&self) -> u32 {
        SPI_BASE + self.enabled.len() as u32
    }
}

/// The register blocks, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// Each CPU interface's `nIRQ` output, at [`LockRank::LEAF`].
    outs: Mutex<Vec<Option<WireSource>>>,
    /// Which interrupt id each driving net lands on, for the device tree.
    wires: Mutex<BTreeMap<WireId, u32>>,
    /// Which requester id each CPU interface answers for — the map
    /// [`Registers::cpu_of`] reads and the thing SMP was waiting on.
    ///
    /// Atomics rather than a lock because this is on the path of *every*
    /// access to either aperture and the table is written once, at bind time,
    /// before the machine runs. [`RequesterId::ANONYMOUS`] means unclaimed,
    /// which is also what a single-interface block leaves it at.
    owners: Vec<AtomicU32>,
    cpus: usize,
    spis: usize,
    /// Which architecture version the identification registers report: 2, or
    /// 1 for the GICv1 a Cortex-A9 MPCore integrates. See
    /// [`Gic::build_version`].
    version: u8,
    /// Whether SGIs are permanently enabled ([`State::sgis_fixed`]).
    sgis_enabled: bool,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("cpus", &self.cpus).field("spis", &self.spis);
        match self.state.try_lock() {
            Some(state) => s.field("enabled", &state.dist_enabled).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

/// The GICv2 distributor and CPU interface.
#[derive(Debug)]
pub struct Gic {
    regs: Arc<Registers>,
    dist: RegionRef,
    cpuif: RegionRef,
    /// The machine-file paths of the processors this block's CPU interfaces
    /// belong to, in interface order — the `processors` property. Resolved to
    /// requester ids in [`Gic::bind`], because an id is allocated at realize
    /// time and a file can only name the object.
    processors: Vec<String>,
    /// The sinks handed out by [`Device::sink`], kept alive here — a net holds
    /// only a weak reference to a sink.
    pins: Mutex<Vec<Arc<SourcePin>>>,
}

impl Gic {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a CPU or interrupt count the register map
    /// cannot hold, or for a property this class does not know.
    pub fn new(props: &Props) -> Result<Gic> {
        let mut r = props.reader();
        let cpus = r.or_range("cpus", 1u64, 1..=MAX_CPUS)?;
        let spis = r.or_range("spis", 96u64, 32..=u64::from(MAX_INTID - SPI_BASE))?;
        let version = r.or_range("version", 2u64, 1..=2)?;
        let sgis_enabled = r.or("sgis-enabled", false)?;
        let processors = match r.optional_list("processors")? {
            Some(items) => items
                .iter()
                .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                .collect::<Result<Vec<String>>>()?,
            None => Vec::new(),
        };
        r.finish()?;
        if !spis.is_multiple_of(32) {
            return Err(Error::Property(format!(
                "`spis` is a count of shared interrupts and the distributor's registers hold \
                 thirty-two of them per word, so it must be a multiple of 32; {spis} is not"
            )));
        }
        // A GIC with more than one CPU interface and no map answers every core
        // with interface 0's banked registers — one core would enable the
        // other's timer and claim its interrupts. That is the whole defect
        // `processors` exists to remove, so it is a build error rather than a
        // quiet wrong answer.
        if cpus > 1 && processors.is_empty() {
            return Err(Error::Property(format!(
                "`cpus` is {cpus}, so this distributor's banked registers have to answer \
                 differently per core — add `processors = [<core>, …]` naming the {cpus} \
                 processors in CPU-interface order, or every core reads interface 0's"
            )));
        }
        if !processors.is_empty() && processors.len() as u64 != cpus {
            return Err(Error::Property(format!(
                "`processors` names {} processor(s) and `cpus` says there are {cpus} CPU \
                 interface(s); they are the same list",
                processors.len()
            )));
        }
        let mut gic = Gic::build_full(cpus as usize, spis as usize, version as u8, sgis_enabled);
        gic.processors = processors;
        Ok(gic)
    }

    /// Build one directly, for a test or a hand-wired machine.
    #[must_use]
    pub fn build(cpus: usize, spis: usize) -> Gic {
        Gic::build_version(cpus, spis, 2)
    }

    /// Build one that reports architecture `version` — 2, or 1 for the
    /// interrupt controller inside a Cortex-A9 MPCore.
    ///
    /// # Why version 1 is a property and not a second device
    ///
    /// The GICv1 programmers' model a Cortex-A9 MPCore integrates (DDI 0407
    /// chapter 3, the PL390's architecture) and GICv2's are the same register
    /// file at the same offsets for everything a driver of either generation
    /// touches: `ICDDCR`/`GICD_CTLR` at `0x000`, `ICDICTR`/`GICD_TYPER` at
    /// `0x004` with `ITLinesNumber` in 4:0 and `CPUNumber` in 7:5, the
    /// set-enable, pending, active, priority, target and configuration arrays
    /// at `0x100`-`0xcff`, `ICDSGIR` at `0xf00`; and on the CPU interface
    /// `ICCICR`, `ICCPMR`, `ICCBPR`, `ICCIAR`, `ICCEOIR`, `ICCRPR` and
    /// `ICCHPIR` at `0x00`-`0x18`. What differs is what the part *says it is*
    /// — the implementer registers — and the CPU interface's size, because
    /// `GICC_DIR` at `0x1000` does not exist before v2. That is two constants
    /// and a window length; a second controller would be two thousand lines to
    /// hold them.
    ///
    /// Nothing else changes, deliberately. `ICDICTR` is not given a
    /// `SecurityExtn` bit: this block implements no security extensions (every
    /// interrupt is group 0), and a driver that found the bit set would go
    /// looking for banked `ICDISR` state that is not there. The A9's fixed
    /// PPI configuration (`ICDICFR1`, where IDs 27, 29 and 30 are
    /// rising-edge) is not imposed either: the banked configuration stays
    /// level-sensitive and writable, and the `arm.a9mpcore` timers drive a
    /// *level* — event flag and interrupt enable — which a level-sensitive
    /// input turns into exactly one interrupt per event as long as the handler
    /// clears the flag, which is what every driver's handler does first.
    #[must_use]
    pub fn build_version(cpus: usize, spis: usize, version: u8) -> Gic {
        Gic::build_full(cpus, spis, version, false)
    }

    /// The same, saying whether SGIs are permanently enabled — as the
    /// Cortex-A9 MPCore's distributor has them, whose kernels never enable
    /// them (see `sgis-enabled`).
    #[must_use]
    pub fn build_full(cpus: usize, spis: usize, version: u8, sgis_enabled: bool) -> Gic {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::new(cpus, spis, sgis_enabled)),
            sgis_enabled,
            outs: Mutex::with_rank(LockRank::LEAF, alloc::vec![None; cpus]),
            wires: Mutex::with_rank(LockRank::LEAF, BTreeMap::new()),
            owners: (0..cpus)
                .map(|_| AtomicU32::new(RequesterId::ANONYMOUS.0))
                .collect(),
            cpus,
            spis,
            version,
        });
        let dist: RegionRef = Arc::new(Region::io(
            "arm.gic.dist",
            DIST_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let cpuif: RegionRef = Arc::new(Region::io(
            "arm.gic.cpu",
            if version == 1 {
                CPU_WINDOW_LEN_V1
            } else {
                CPU_WINDOW_LEN
            },
            Arc::new(CpuIface {
                regs: Arc::clone(&regs),
            }) as Arc<dyn MemOps>,
        ));
        Gic {
            regs,
            dist,
            cpuif,
            processors: Vec::new(),
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Say that `requester`'s accesses are CPU interface `cpu`'s.
    ///
    /// What [`Gic::bind`] does with what the machine layer told it, and the
    /// route a hand-wired rig takes to the same place. Returns `false` for an
    /// interface this block does not have, or for a requester another
    /// interface already answers for — two cores sharing one CPU interface is
    /// a board that cannot mean anything.
    pub fn attach_processor(&self, cpu: usize, requester: RequesterId) -> bool {
        if cpu >= self.regs.cpus || requester == RequesterId::ANONYMOUS {
            return false;
        }
        if self
            .regs
            .owners
            .iter()
            .enumerate()
            .any(|(i, o)| i != cpu && o.load(Ordering::Relaxed) == requester.0)
        {
            return false;
        }
        self.regs.owners[cpu].store(requester.0, Ordering::Relaxed);
        true
    }

    /// Which CPU interface `requester`'s accesses reach.
    #[must_use]
    pub fn interface_of(&self, requester: RequesterId) -> usize {
        self.regs
            .cpu_of(MemAttrs::DEFAULT.with_requester(requester))
    }

    /// How many CPU interfaces it has.
    #[must_use]
    pub fn cpus(&self) -> usize {
        self.regs.cpus
    }

    /// How many shared peripheral interrupts it implements.
    #[must_use]
    pub fn spis(&self) -> usize {
        self.regs.spis
    }

    /// Which architecture version it reports.
    #[must_use]
    pub fn version(&self) -> u8 {
        self.regs.version
    }

    /// Drive an interrupt input directly, as a wire would.
    ///
    /// `intid` is the architectural id: 16-31 for a private peripheral
    /// interrupt on CPU 0, 32 and up for a shared one.
    pub fn set_source(&self, intid: u32, level: bool) {
        self.regs.set_level(0, intid, level);
    }

    /// Whether `intid` is pending for CPU 0.
    #[must_use]
    pub fn is_pending(&self, intid: u32) -> bool {
        self.regs.state.lock().is_pending(0, intid)
    }

    /// Claim the highest-priority interrupt for `cpu`, as a `GICC_IAR` read
    /// would.
    pub fn claim(&self, cpu: usize) -> u32 {
        self.regs.claim(cpu)
    }

    /// End the interrupt `intid` on `cpu`, as a `GICC_EOIR` write would.
    pub fn complete(&self, cpu: usize, intid: u32) {
        self.regs.complete(cpu, intid);
    }
}

impl Registers {
    /// The highest-priority interrupt `cpu` could be signalled now, with its
    /// priority — or [`SPURIOUS`] if there is none.
    ///
    /// Ties break toward the lowest id, which the specification leaves to the
    /// implementation and which is the only stable answer.
    fn best(state: &State, cpu: usize) -> (u32, u8) {
        if !state.dist_enabled {
            return (SPURIOUS, IDLE_PRIORITY);
        }
        let mut best = SPURIOUS;
        let mut best_priority = IDLE_PRIORITY;
        for intid in 0..state.intids() {
            if !state.is_enabled(cpu, intid)
                || !state.is_pending(cpu, intid)
                || state.is_active(cpu, intid)
            {
                continue;
            }
            let priority = state.priority_of(cpu, intid);
            if priority < best_priority {
                best_priority = priority;
                best = intid;
            }
        }
        (best, best_priority)
    }

    /// Whether `cpu`'s `nIRQ` should be asserted.
    ///
    /// Three gates, and all three are the specification's: the CPU interface
    /// is enabled, the interrupt's priority is above the mask, and it is above
    /// the running priority — which is what makes a higher-priority interrupt
    /// preempt a handler and a same-priority one wait (IHI 0048 §3.2.1).
    fn signalled(state: &State, cpu: usize) -> bool {
        if !state.cpu_enabled[cpu] {
            return false;
        }
        let (intid, priority) = Self::best(state, cpu);
        intid != SPURIOUS && priority < state.pmr[cpu] && priority < state.running_priority(cpu)
    }

    /// Which CPU interfaces should now have `nIRQ` asserted.
    fn evaluate(state: &State) -> Vec<bool> {
        (0..state.cpu_enabled.len())
            .map(|cpu| Self::signalled(state, cpu))
            .collect()
    }

    /// Drive the outputs. Never called with the state lock held.
    fn drive(&self, levels: &[bool]) {
        let outs: Vec<Option<WireSource>> = self.outs.lock().clone();
        for (out, on) in outs.iter().zip(levels) {
            if let Some(out) = out {
                out.set(Level::from_bool(*on));
            }
        }
    }

    /// An input line moved.
    fn set_level(&self, cpu: usize, intid: u32, level: bool) {
        let levels = {
            let mut state = self.state.lock();
            if intid < BANKED as u32 {
                let i = intid as usize;
                if state.banked_line[cpu][i] == level {
                    return;
                }
                state.banked_line[cpu][i] = level;
                // An edge-triggered interrupt latches on the rising edge and
                // then stops caring about the line; a level-sensitive one has
                // no latch at all.
                if level && state.banked_config[cpu][i] & CFG_EDGE != 0 {
                    state.banked_pending[cpu][i] = true;
                }
            } else {
                let Some(i) = state.spi_index(intid) else {
                    return;
                };
                if state.line[i] == level {
                    return;
                }
                state.line[i] = level;
                if level && state.config[i] & CFG_EDGE != 0 {
                    state.pending[i] = true;
                }
            }
            Self::evaluate(&state)
        };
        self.drive(&levels);
    }

    /// `GICC_IAR`: acknowledge the highest-priority interrupt for `cpu`.
    fn claim(&self, cpu: usize) -> u32 {
        let (intid, levels) = {
            let mut state = self.state.lock();
            if !state.cpu_enabled[cpu] {
                return SPURIOUS;
            }
            let (intid, priority) = Self::best(&state, cpu);
            if intid == SPURIOUS
                || priority >= state.pmr[cpu]
                || priority >= state.running_priority(cpu)
            {
                return SPURIOUS;
            }
            // Pending to active. The latch is cleared; a level-sensitive
            // interrupt whose line is still asserted becomes active *and*
            // pending again by [`State::is_pending`], and is not offered again
            // because it is active.
            if intid < BANKED as u32 {
                let i = intid as usize;
                state.banked_pending[cpu][i] = false;
                state.banked_active[cpu][i] = true;
            } else if let Some(i) = state.spi_index(intid) {
                state.pending[i] = false;
                state.active[i] = true;
            }
            state.running[cpu].push(priority);
            state.active_stack[cpu].push(intid);
            let levels = Self::evaluate(&state);
            (intid, levels)
        };
        self.drive(&levels);
        intid
    }

    /// `GICC_EOIR`: drop the priority and deactivate.
    ///
    /// This model implements `GICC_CTLR.EOImode == 0`, where a write to
    /// `GICC_EOIR` does both. Splitting them is what `GICC_DIR` is for, and a
    /// kernel that has not asked for the split never uses it.
    fn complete(&self, cpu: usize, intid: u32) {
        let levels = {
            let mut state = self.state.lock();
            // An `EOIR` naming something other than the innermost active
            // interrupt is UNPREDICTABLE; ignoring it is the answer that
            // cannot corrupt another handler's priority.
            if state.active_stack[cpu].last() != Some(&intid) {
                return;
            }
            state.active_stack[cpu].pop();
            state.running[cpu].pop();
            if intid < BANKED as u32 {
                state.banked_active[cpu][intid as usize] = false;
            } else if let Some(i) = state.spi_index(intid) {
                state.active[i] = false;
            }
            Self::evaluate(&state)
        };
        self.drive(&levels);
    }

    /// `GICD_SGIR`: make a software generated interrupt pending on the target
    /// list (IHI 0048 §4.3.15).
    fn send_sgi(&self, from: usize, value: u32) {
        let levels = {
            let mut state = self.state.lock();
            let intid = (value & 0xf) as usize;
            let list = ((value >> 16) & 0xff) as usize;
            let targets: Vec<usize> = match (value >> 24) & 3 {
                // The target list field names the CPUs.
                0 => (0..state.cpu_enabled.len())
                    .filter(|cpu| list & (1 << cpu) != 0)
                    .collect(),
                // Everyone but me.
                1 => (0..state.cpu_enabled.len())
                    .filter(|cpu| *cpu != from)
                    .collect(),
                // Only me.
                _ => alloc::vec![from],
            };
            for cpu in targets {
                state.banked_pending[cpu][intid] = true;
            }
            Self::evaluate(&state)
        };
        self.drive(&levels);
    }

    // -- the distributor's register file ------------------------------------

    /// Pack one 32-bit word of a per-interrupt bit array.
    ///
    /// A free function rather than a method: the four bit arrays differ only
    /// in which predicate they ask of each interrupt, and this way the read
    /// side of `GICD_ISENABLER`, `GICD_ISPENDR` and `GICD_ISACTIVER` is one
    /// line each.
    fn bits_word(
        state: &State,
        cpu: usize,
        word: usize,
        pick: fn(&State, usize, u32) -> bool,
    ) -> u32 {
        let mut out = 0u32;
        for bit in 0..32 {
            let intid = (word * 32 + bit) as u32;
            if intid < state.intids() && pick(state, cpu, intid) {
                out |= 1 << bit;
            }
        }
        out
    }

    /// Read one distributor register.
    fn dist_read(&self, offset: u64, cpu: usize) -> u32 {
        let state = self.state.lock();
        match offset {
            0x000 => u32::from(state.dist_enabled),
            // `GICD_TYPER`: ITLinesNumber in 4:0 as (ids/32 - 1), CPUNumber in
            // 7:5 as (cpus - 1), no security extensions.
            0x004 => {
                let lines = state.intids() / 32 - 1;
                lines | ((self.cpus as u32 - 1) << 5)
            }
            0x008 => {
                if self.version == 1 {
                    ICDIIDR_A9
                } else {
                    GICD_IIDR
                }
            }
            0x080..0x100 => {
                // `GICD_IGROUPR`: every interrupt is group 0 on a GIC without
                // security extensions, and this model has none.
                0
            }
            0x100..0x180 => {
                Self::bits_word(&state, cpu, ((offset - 0x100) / 4) as usize, |s, c, i| {
                    s.is_enabled(c, i)
                })
            }
            0x180..0x200 => {
                Self::bits_word(&state, cpu, ((offset - 0x180) / 4) as usize, |s, c, i| {
                    s.is_enabled(c, i)
                })
            }
            0x200..0x280 => {
                Self::bits_word(&state, cpu, ((offset - 0x200) / 4) as usize, |s, c, i| {
                    s.is_pending(c, i)
                })
            }
            0x280..0x300 => {
                Self::bits_word(&state, cpu, ((offset - 0x280) / 4) as usize, |s, c, i| {
                    s.is_pending(c, i)
                })
            }
            0x300..0x380 => {
                Self::bits_word(&state, cpu, ((offset - 0x300) / 4) as usize, |s, c, i| {
                    s.is_active(c, i)
                })
            }
            0x380..0x400 => {
                Self::bits_word(&state, cpu, ((offset - 0x380) / 4) as usize, |s, c, i| {
                    s.is_active(c, i)
                })
            }
            0x400..0x800 => {
                let base = (offset - 0x400) as u32;
                let mut out = 0u32;
                for byte in 0..4 {
                    let intid = base + byte;
                    if intid < state.intids() {
                        out |= u32::from(state.priority_of(cpu, intid)) << (byte * 8);
                    }
                }
                out
            }
            0x800..0xc00 => {
                let base = (offset - 0x800) as u32;
                let mut out = 0u32;
                for byte in 0..4 {
                    let intid = base + byte;
                    if intid >= state.intids() {
                        continue;
                    }
                    // A banked interrupt targets the CPU reading the register
                    // and nothing else, and the field is read-only.
                    let mask = if intid < SPI_BASE {
                        1u8 << cpu
                    } else {
                        state.spi_index(intid).map_or(0, |i| state.targets[i])
                    };
                    out |= u32::from(mask) << (byte * 8);
                }
                out
            }
            0xc00..0xd00 => {
                let base = ((offset - 0xc00) * 4) as u32;
                let mut out = 0u32;
                for slot in 0..16 {
                    let intid = base + slot;
                    if intid >= state.intids() {
                        continue;
                    }
                    let cfg = if intid < BANKED as u32 {
                        state.banked_config[cpu][intid as usize]
                    } else {
                        state.spi_index(intid).map_or(0, |i| state.config[i])
                    };
                    out |= u32::from(cfg) << (slot * 2);
                }
                out
            }
            // The identification registers, which say GICv2 to anything that
            // reads them the way it reads a PrimeCell part.
            0xfe8 => u32::from(self.version),
            _ => 0,
        }
    }

    /// Write one distributor register.
    fn dist_write(&self, offset: u64, cpu: usize, value: u32) {
        if offset == 0xf00 {
            self.send_sgi(cpu, value);
            return;
        }
        let levels = {
            let mut state = self.state.lock();
            let intids = state.intids();
            match offset {
                0x000 => state.dist_enabled = value & 1 != 0,
                0x100..0x200 => {
                    // One arm for the set half and the clear half, because
                    // they differ only in which they do: `GICD_ISENABLER` at
                    // 0x100 and `GICD_ICENABLER` at 0x180 are the same bit
                    // array written from two windows.
                    let set = offset < 0x180;
                    let word = ((offset - if set { 0x100 } else { 0x180 }) / 4) as usize;
                    for bit in 0..32 {
                        if value & (1 << bit) == 0 {
                            continue;
                        }
                        let intid = (word * 32 + bit) as u32;
                        if intid >= intids {
                            continue;
                        }
                        if intid < SGIS as u32 && state.sgis_fixed {
                            // Read-as-one, write-ignored.
                        } else if intid < BANKED as u32 {
                            state.banked_enabled[cpu][intid as usize] = set;
                        } else if let Some(i) = state.spi_index(intid) {
                            state.enabled[i] = set;
                        }
                    }
                }
                0x200..0x300 => {
                    // One arm for the set half and the clear half, because
                    // they differ only in which they do: `GICD_ISENABLER` at
                    // 0x200 and `GICD_ICENABLER` at 0x280 are the same bit
                    // array written from two windows.
                    let set = offset < 0x280;
                    let word = ((offset - if set { 0x200 } else { 0x280 }) / 4) as usize;
                    for bit in 0..32 {
                        if value & (1 << bit) == 0 {
                            continue;
                        }
                        let intid = (word * 32 + bit) as u32;
                        if intid >= intids {
                            continue;
                        }
                        if intid < BANKED as u32 {
                            state.banked_pending[cpu][intid as usize] = set;
                        } else if let Some(i) = state.spi_index(intid) {
                            state.pending[i] = set;
                        }
                    }
                }
                0x300..0x400 => {
                    // One arm for the set half and the clear half, because
                    // they differ only in which they do: `GICD_ISENABLER` at
                    // 0x300 and `GICD_ICENABLER` at 0x380 are the same bit
                    // array written from two windows.
                    let set = offset < 0x380;
                    let word = ((offset - if set { 0x300 } else { 0x380 }) / 4) as usize;
                    for bit in 0..32 {
                        if value & (1 << bit) == 0 {
                            continue;
                        }
                        let intid = (word * 32 + bit) as u32;
                        if intid >= intids {
                            continue;
                        }
                        if intid < BANKED as u32 {
                            state.banked_active[cpu][intid as usize] = set;
                        } else if let Some(i) = state.spi_index(intid) {
                            state.active[i] = set;
                        }
                    }
                }
                0x400..0x800 => {
                    let base = (offset - 0x400) as u32;
                    for byte in 0..4 {
                        let intid = base + byte;
                        if intid >= intids {
                            continue;
                        }
                        let priority = ((value >> (byte * 8)) as u8) & PRIORITY_MASK;
                        if intid < BANKED as u32 {
                            state.banked_priority[cpu][intid as usize] = priority;
                        } else if let Some(i) = state.spi_index(intid) {
                            state.priority[i] = priority;
                        }
                    }
                }
                0x800..0xc00 => {
                    let base = (offset - 0x800) as u32;
                    for byte in 0..4 {
                        let intid = base + byte;
                        // Banked ids target their own CPU and the field is
                        // read-only for them (IHI 0048 §4.3.12).
                        if intid < SPI_BASE || intid >= intids {
                            continue;
                        }
                        let mask = (value >> (byte * 8)) as u8;
                        if let Some(i) = state.spi_index(intid) {
                            state.targets[i] = mask;
                        }
                    }
                }
                0xc00..0xd00 => {
                    let base = ((offset - 0xc00) * 4) as u32;
                    for slot in 0..16 {
                        let intid = base + slot;
                        if intid >= intids {
                            continue;
                        }
                        let cfg = ((value >> (slot * 2)) as u8) & 0b11;
                        if intid < BANKED as u32 {
                            // SGIs are always edge-triggered and the field is
                            // read-only; PPIs are writable on some parts and
                            // fixed on others, and this one accepts the write.
                            if intid >= PPI_BASE {
                                state.banked_config[cpu][intid as usize] = cfg;
                            }
                        } else if let Some(i) = state.spi_index(intid) {
                            state.config[i] = cfg;
                        }
                    }
                }
                _ => {}
            }
            Self::evaluate(&state)
        };
        self.drive(&levels);
    }
}

/// The register range whose entries are **one byte each**, and which the
/// architecture therefore makes byte-accessible: `GICD_IPRIORITYR` at 0x400
/// and `GICD_ITARGETSR` at 0x800 (IHI 0048 §4.3.11 and §4.3.12).
///
/// This is not a nicety. A driver setting one interrupt's affinity writes
/// *one byte* of `GICD_ITARGETSR`, because a read-modify-write of the word
/// would race with the three interrupts either side of it — and a controller
/// that refused the byte gives a kernel an external abort in
/// `gic_set_affinity` the first time it opens its own console. That is where
/// this range came from.
const BYTE_ACCESSIBLE: core::ops::Range<u64> = 0x400..0xc00;

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let len = dst.len() as u64;
        if !matches!(len, 1 | 2 | 4) || !offset.is_multiple_of(len) {
            return Err(BusError::BadAccess);
        }
        // Every distributor register is idempotent to read — the side effects
        // are all on the CPU interface — so `debug` needs no special case
        // here, which is worth stating because it is the exception.
        let value = self.dist_read(offset & !3, self.cpu_of(attrs));
        let bytes = value.to_le_bytes();
        let at = (offset & 3) as usize;
        dst.copy_from_slice(&bytes[at..at + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let len = src.len() as u64;
        if !matches!(len, 1 | 2 | 4) || !offset.is_multiple_of(len) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Every writable register here changes which interrupt a core
            // takes next (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        let cpu = self.cpu_of(attrs);
        if len == 4 {
            let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
            self.dist_write(offset, cpu, value);
            return Ok(());
        }
        // A narrower write, which only the byte-per-interrupt arrays accept.
        // Everywhere else the registers are bit arrays with write-one-to-set
        // semantics, and a read-modify-write of one would set bits the guest
        // did not ask for — so a narrow write there is refused rather than
        // approximated.
        if !BYTE_ACCESSIBLE.contains(&offset) {
            return Err(BusError::BadAccess);
        }
        let word = offset & !3;
        let mut bytes = self.dist_read(word, cpu).to_le_bytes();
        let at = (offset & 3) as usize;
        bytes[at..at + src.len()].copy_from_slice(src);
        self.dist_write(word, cpu, u32::from_le_bytes(bytes));
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // Byte, halfword and word, naturally aligned: the priority and target
        // arrays are byte-per-interrupt and a driver writes them one byte at a
        // time. The narrow *writes* that are actually legal are checked above,
        // where the offset is known; this is only the fast reject.
        AccessConstraints::IO
            .with_widths(Width::U8, Width::U32)
            .with_natural_alignment(true)
            .with_endian(Endian::Little)
    }
}

impl Registers {
    /// Which CPU interface an access came from.
    ///
    /// A GIC's banked registers answer differently depending on *who is
    /// asking* — interrupt 27 is a different interrupt on each core, with its
    /// own enable, pending bit and priority (IHI 0048 §4.1.3) — and the bus
    /// already carries the asker: [`MemAttrs::requester`] identifies the
    /// master, stamped by `cpu.arm.a64` on every access it makes. What was
    /// missing was the *map*, because a requester id is allocated by
    /// declaration order and neither a machine file nor a device can write one
    /// down. [`Gic::bind`] fills it in, from the `processors` property naming
    /// the cores in CPU-interface order.
    ///
    /// **An access from something that is not one of those cores reads
    /// interface 0.** A debugger, a DMA engine that wandered into the window,
    /// a `MemAttrs::DEFAULT` from a test: none of them is a CPU interface, and
    /// the boot processor's view is what a person reading the machine expects.
    /// It is the same fallback `pc.lapic`'s `window` region makes, for the
    /// same reason.
    fn cpu_of(&self, attrs: MemAttrs) -> usize {
        let id = attrs.requester.0;
        if id == RequesterId::ANONYMOUS.0 {
            return 0;
        }
        self.owners
            .iter()
            .position(|owner| owner.load(Ordering::Relaxed) == id)
            .unwrap_or(0)
    }
}

/// The CPU interface's register block: a second [`MemOps`] over the same
/// state, because it is a second aperture rather than a second device.
#[derive(Debug)]
struct CpuIface {
    regs: Arc<Registers>,
}

impl MemOps for CpuIface {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        let cpu = self.regs.cpu_of(attrs);
        let value = match offset {
            0x00 => u32::from(self.regs.state.lock().cpu_enabled[cpu]),
            0x04 => u32::from(self.regs.state.lock().pmr[cpu]),
            0x08 => u32::from(self.regs.state.lock().bpr[cpu]),
            0x0c => {
                if attrs.debug {
                    // Reading `GICC_IAR` *is* the acknowledgement: a debugger
                    // that peeked here would steal the guest's interrupt
                    // (`ROADMAP.md` §15, invariant 5).
                    return Err(BusError::BadAccess);
                }
                self.regs.claim(cpu)
            }
            0x14 => u32::from(self.regs.state.lock().running_priority(cpu)),
            0x18 => {
                // `GICC_HPPIR` is the read that tells you what `GICC_IAR`
                // would return without taking it — the one non-destructive
                // window onto the same answer.
                Registers::best(&self.regs.state.lock(), cpu).0
            }
            0x1c => u32::from(self.regs.state.lock().bpr[cpu]),
            0xfc => {
                if self.regs.version == 1 {
                    ICCIIDR_A9
                } else {
                    GICC_IIDR
                }
            }
            _ => 0,
        };
        dst.copy_from_slice(&value.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let cpu = self.regs.cpu_of(attrs);
        match offset {
            0x00 | 0x04 | 0x08 | 0x1c => {
                let levels = {
                    let mut state = self.regs.state.lock();
                    match offset {
                        0x00 => state.cpu_enabled[cpu] = value & 1 != 0,
                        0x04 => state.pmr[cpu] = (value as u8) & PRIORITY_MASK,
                        _ => state.bpr[cpu] = (value as u8) & 7,
                    }
                    Registers::evaluate(&state)
                };
                self.regs.drive(&levels);
            }
            // `GICC_EOIR`, and `GICC_DIR` at the top of the second page. This
            // model does not split priority drop from deactivation, so both
            // do the whole thing.
            0x10 | 0x1000 => self.regs.complete(cpu, value & 0x3ff),
            _ => {}
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

impl DtSource for Registers {
    fn dt_spec(&self) -> NodeSpec {
        NodeSpec {
            kind: NodeKind::Gic,
            name: "intc",
            // `arm,cortex-a15-gic` is the compatible string every GICv2 driver
            // has matched since GICv2 shipped; `arm,gic-400` is the part name
            // for the same programmers' model.
            compatible: if self.version == 1 {
                // The binding's name for the GICv1 inside an A9 MPCore.
                &["arm,cortex-a9-gic"][..]
            } else {
                &["arm,cortex-a15-gic", "arm,gic-400"]
            },
            cells: Vec::new(),
            strings: Vec::new(),
            irq_wire: None,
        }
    }

    fn dt_interrupt(&self, wire: WireId) -> Option<IntSpec> {
        let intid = *self.wires.lock().get(&wire)?;
        if intid < SPI_BASE {
            // A private peripheral interrupt: the tree numbers it from 16, and
            // the flags cell carries the CPU mask in bits 15:8 for GICv2.
            Some(IntSpec::ppi(intid - PPI_BASE))
        } else {
            Some(IntSpec::spi(intid - SPI_BASE))
        }
    }
}

/// One of the GIC's interrupt inputs, as something a wire can drive.
///
/// Keeps a [`FanIn`] and wire-ORs its sources, because a wire hands each sink
/// the level of the driver that changed rather than the resolved level of the
/// net — and a shared peripheral interrupt is exactly the case that makes the
/// difference.
#[derive(Debug)]
pub struct SourcePin {
    regs: Arc<Registers>,
    /// Which CPU interface a banked input belongs to. Zero for an SPI, which
    /// is not banked at all.
    cpu: usize,
    intid: u32,
    inputs: FanIn,
}

impl SourcePin {
    fn new(regs: Arc<Registers>, cpu: usize, intid: u32, sources: &[WireId]) -> SourcePin {
        SourcePin {
            regs,
            cpu,
            intid,
            inputs: FanIn::new(sources),
        }
    }

    /// Which interrupt id this pin drives.
    #[must_use]
    pub fn intid(&self) -> u32 {
        self.intid
    }
}

impl WireSink for SourcePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        self.regs.set_level(
            self.cpu,
            self.intid,
            self.inputs.resolve(Resolve::Or).is_high(),
        );
    }
}

/// The `arm.gic` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ARM Generic Interrupt Controller v2: distributor and CPU interface",
    properties: &[
        PropertySpec {
            name: "cpus",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many CPU interfaces it has (default 1, at most 8)",
        },
        PropertySpec {
            name: "sgis-enabled",
            kind: ValueKind::Bool,
            required: false,
            summary: "SGIs are permanently enabled, their enable bits read-as-one (the Cortex-A9 MPCore's distributor; default false)",
        },
        PropertySpec {
            name: "spis",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many shared peripheral interrupts, a multiple of 32 (default 96)",
        },
        PropertySpec {
            name: "processors",
            kind: ValueKind::List,
            required: false,
            summary: "the processors the CPU interfaces belong to, in interface order; \
                      required once `cpus` is more than one",
        },
        PropertySpec {
            name: "version",
            kind: ValueKind::Uint,
            required: false,
            summary: "architecture version the identification registers report: 2 (default), \
                      or 1 for the Cortex-A9 MPCore's GICv1 with its 256-byte CPU interface",
        },
    ],
    construct: |props| Ok(Box::new(Gic::new(props)?)),
};

impl Device for Gic {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Both apertures, so the generated tree's `reg` carries both — one
        // node with two entries, which is what the binding wants and what
        // stops either address being written down twice.
        let source = Arc::downgrade(&self.regs) as Weak<dyn DtSource>;
        super::dt::publish(ctx.machine_objects(), &self.dist, Weak::clone(&source))?;
        super::dt::publish(ctx.machine_objects(), &self.cpuif, source)
    }

    fn reset(&self, _kind: ResetKind) {
        let levels = {
            let mut state = self.regs.state.lock();
            *state = State::new(self.regs.cpus, self.regs.spis, self.regs.sgis_enabled);
            Registers::evaluate(&state)
        };
        self.regs.drive(&levels);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "dist" => Some(Arc::clone(&self.dist)),
            "cpu" => Some(Arc::clone(&self.cpuif)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let (cpu, intid) = parse_input(port, self.regs.cpus, self.regs.spis)?;
        {
            // The one place both an interrupt id and the nets that drive it
            // are known, which is exactly what the device tree needs.
            let mut wires = self.regs.wires.lock();
            for id in sources {
                wires.insert(*id, intid);
            }
        }
        let pin = Arc::new(SourcePin::new(Arc::clone(&self.regs), cpu, intid, sources));
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: intid,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let cpu = parse_output(port, self.regs.cpus).ok_or_else(|| unknown_pin(port))?;
        self.regs.outs.lock()[cpu] = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        let Some(cpu) = parse_output(port, self.regs.cpus) else {
            return;
        };
        let level = Registers::signalled(&self.regs.state.lock(), cpu);
        let out = self.regs.outs.lock()[cpu].clone();
        if let Some(out) = out {
            out.set(Level::from_bool(level));
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock();
        w.write_bool(state.dist_enabled)?;
        w.write_seq_len(self.regs.cpus as u64)?;
        for cpu in 0..self.regs.cpus {
            w.write_bool(state.cpu_enabled[cpu])?;
            w.write_u8(state.pmr[cpu])?;
            w.write_u8(state.bpr[cpu])?;
            w.write_seq_len(state.running[cpu].len() as u64)?;
            for (priority, intid) in state.running[cpu].iter().zip(&state.active_stack[cpu]) {
                w.write_u8(*priority)?;
                w.write_u32(*intid)?;
            }
            for i in 0..BANKED {
                w.write_bool(state.banked_enabled[cpu][i])?;
                w.write_bool(state.banked_pending[cpu][i])?;
                w.write_bool(state.banked_active[cpu][i])?;
                w.write_bool(state.banked_line[cpu][i])?;
                w.write_u8(state.banked_priority[cpu][i])?;
                w.write_u8(state.banked_config[cpu][i])?;
            }
        }
        w.write_seq_len(self.regs.spis as u64)?;
        for i in 0..self.regs.spis {
            w.write_bool(state.enabled[i])?;
            w.write_bool(state.pending[i])?;
            w.write_bool(state.active[i])?;
            w.write_bool(state.line[i])?;
            w.write_u8(state.priority[i])?;
            w.write_u8(state.targets[i])?;
            w.write_u8(state.config[i])?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::new(self.regs.cpus, self.regs.spis, self.regs.sgis_enabled);
        state.dist_enabled = r.read_bool()?;
        let cpus = r.read_seq_len(1)? as usize;
        if cpus != self.regs.cpus {
            return Err(Error::State(format!(
                "snapshot has {cpus} GIC CPU interface(s), this block has {}",
                self.regs.cpus
            )));
        }
        for cpu in 0..cpus {
            state.cpu_enabled[cpu] = r.read_bool()?;
            state.pmr[cpu] = r.read_u8()?;
            state.bpr[cpu] = r.read_u8()?;
            let depth = r.read_seq_len(5)? as usize;
            for _ in 0..depth {
                state.running[cpu].push(r.read_u8()?);
                state.active_stack[cpu].push(r.read_u32()?);
            }
            for i in 0..BANKED {
                state.banked_enabled[cpu][i] = r.read_bool()?;
                state.banked_pending[cpu][i] = r.read_bool()?;
                state.banked_active[cpu][i] = r.read_bool()?;
                state.banked_line[cpu][i] = r.read_bool()?;
                state.banked_priority[cpu][i] = r.read_u8()?;
                state.banked_config[cpu][i] = r.read_u8()?;
            }
        }
        let spis = r.read_seq_len(1)? as usize;
        if spis != self.regs.spis {
            return Err(Error::State(format!(
                "snapshot has {spis} shared interrupt(s), this block implements {}",
                self.regs.spis
            )));
        }
        for i in 0..spis {
            state.enabled[i] = r.read_bool()?;
            state.pending[i] = r.read_bool()?;
            state.active[i] = r.read_bool()?;
            state.line[i] = r.read_bool()?;
            state.priority[i] = r.read_u8()?;
            state.targets[i] = r.read_u8()?;
            state.config[i] = r.read_u8()?;
        }
        let levels = {
            let mut live = self.regs.state.lock();
            *live = state;
            Registers::evaluate(&live)
        };
        self.regs.drive(&levels);
        Ok(())
    }
}

impl Instance for Gic {
    /// Resolve `processors` to the requester ids the cores stamp.
    ///
    /// The GIC's half of what SMP needed, and the reason
    /// [`BindCtx::peer`](crate::machine::BindCtx::peer) exists: an object's
    /// requester id is allocated at realize time by declaration order, so a
    /// machine file names the *processor* and the number is looked up here.
    /// `pc.lapic` does the identical thing for the architectural local-APIC
    /// page (`src/dev/pc/apic.rs`); a GICv2 CPU interface is per-processor in
    /// exactly the same way.
    ///
    /// # Errors
    ///
    /// If `processors` names something this machine does not have, or names
    /// one processor twice.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        for (cpu, path) in self.processors.iter().enumerate() {
            let peer = ctx.peer(path)?;
            if !self.attach_processor(cpu, peer.requester()) {
                return Err(Error::Config {
                    at: ctx.path().to_string(),
                    message: format!(
                        "`processors` names `{path}` for CPU interface {cpu}, but that processor \
                         already answers for another interface; a core has one CPU interface"
                    ),
                });
            }
        }
        Ok(())
    }
}

/// Which CPU interface and interrupt id an input pin name refers to.
///
/// `spi<N>` is shared interrupt `N`, which is architectural id `N + 32`.
/// `ppi<N>` is private interrupt `N` on CPU 0, architectural id `N + 16`; a
/// second core's private interrupts are `cpu<C>ppi<N>`, so a single-core board
/// never writes the prefix.
fn parse_input(port: &str, cpus: usize, spis: usize) -> Option<(usize, u32)> {
    if let Some(rest) = port.strip_prefix("spi") {
        let n = rest.parse::<u32>().ok()?;
        return ((n as usize) < spis).then_some((0, n + SPI_BASE));
    }
    let (cpu, rest) = match port.strip_prefix("cpu") {
        Some(rest) => {
            let (digits, rest) = rest.split_at(rest.find(|c: char| !c.is_ascii_digit())?);
            (digits.parse::<usize>().ok()?, rest)
        }
        None => (0, port),
    };
    let n = rest.strip_prefix("ppi")?.parse::<u32>().ok()?;
    (cpu < cpus && n < PPI_BASE).then_some((cpu, n + PPI_BASE))
}

/// Which CPU interface an output pin name refers to: `irq<C>`.
fn parse_output(port: &str, cpus: usize) -> Option<usize> {
    let cpu = port.strip_prefix("irq")?.parse::<usize>().ok()?;
    (cpu < cpus).then_some(cpu)
}

/// The error for a pin this block does not drive.
fn unknown_pin(port: &str) -> Error {
    Error::Config {
        at: port.to_string(),
        message: format!(
            "a GIC drives `irq<cpu>`, one per CPU interface; `{port}` is not one of them"
        ),
    }
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gic::new(props)?)))
}

/// How many shared interrupt pins the validator knows about.
///
/// A schema is per class and cannot know how a given file configured the
/// instance, so the pins are declared up to a number comfortably past what a
/// board of this shape uses. A `wire … -> gic.spi999` on a 96-source block is
/// still refused — by [`Device::sink`], at realize time, with the count in
/// hand. 288 covers interrupt IDs up to 319, which is where an R-Car Gen1's
/// peripherals end (its HPB-DMAC channels are at 260–303).
pub const SCHEMA_SPIS: u32 = 288;

/// What the validator should know about `arm.gic`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut s = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("cpus", ValueKind::Uint).range(1, MAX_CPUS))
        .prop(PropSchema::new("spis", ValueKind::Uint).range(32, u64::from(MAX_INTID - SPI_BASE)))
        .prop(PropSchema::new("processors", ValueKind::List))
        .prop(PropSchema::new("version", ValueKind::Uint).range(1, 2))
        .prop(PropSchema::new("sgis-enabled", ValueKind::Bool))
        .region("")
        .region("dist")
        .region("cpu");
    for spi in 0..SCHEMA_SPIS {
        s = s.port(format!("spi{spi}"), PortDir::In);
    }
    for cpu in 0..MAX_CPUS as u32 {
        for ppi in 0..PPI_BASE {
            s = s.port(format!("cpu{cpu}ppi{ppi}"), PortDir::In);
        }
        s = s.port(format!("irq{cpu}"), PortDir::Out);
    }
    for ppi in 0..PPI_BASE {
        s = s.port(format!("ppi{ppi}"), PortDir::In);
    }
    s
}

#[cfg(test)]
mod tests;
