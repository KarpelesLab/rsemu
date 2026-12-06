//! The ESP32's DPORT register block (`0x3ff00000`, 4 KiB).
//!
//! DPORT is the ESP32's system-control grab bag (TRM v5.9 chapter 12,
//! DPort Registers, §12.3, and chapter 8's interrupt matrix, which
//! lives inside it). What this models:
//!
//! * **The APP CPU's controls** (`DPORT_APPCPU_CTRL_A..D`, `0x02c`-`0x038`):
//!   `APPCPU_RESETTING` (resets to 1: the APP CPU is held in reset out of
//!   power-on), `APPCPU_CLKGATE_EN` (resets to 0: its clock is gated),
//!   `APPCPU_RUNSTALL` and `APPCPU_BOOT_ADDR`. They drive two outputs: `app-reset`
//!   is `RESETTING`, for the core's `reset` input, and `app-hold` is high
//!   while the core is held in reset, its clock is gated or it is stalled,
//!   for the core's `hold` input. `BOOT_ADDR` is stored; the board's boot
//!   stand-in ([`super::boot`]) is what reads it when the APP CPU starts.
//! * **The cross-core interrupts** (`DPORT_CPU_INTR_FROM_CPU_0..3`,
//!   `0x0dc`-`0x0e8`): bit 0 of each is interrupt source 24..27.
//! * **The interrupt matrix** ([`super::intmatrix`]): the status words at
//!   `0x0ec` (PRO) and `0x0f8` (APP), and a map register per source from
//!   `0x104` (PRO) and `0x218` (APP), for the 69 sources of TRM Table 8.3-1.
//!   Sources arrive on `src0`..`src68`; the routed levels leave on
//!   `pro-int0`..`pro-int31` and `app-int0`..`app-int31`.
//! * **Cache control**: `DPORT_PRO_CACHE_CTRL` and `DPORT_APP_CACHE_CTRL`'s
//!   `CACHE_FLUSH_DONE` (bit 5) reads set whenever `CACHE_FLUSH_ENA` (bit 4)
//!   is: a flush is finished as soon as it is asked for, because there is no
//!   cache content to write back — `esp32.cache` reads the arrays directly.
//!   The cache's enable and mode bits are stored; the cache model maps
//!   through its MMU whether or not they are set, and in normal mode only.
//!   `DPORT_PRO_DCACHE_DBUG0` and `DPORT_APP_DCACHE_DBUG0` (`0x3f0`, `0x418`)
//!   read `CACHE_STATE` (bits 18:7) as 1, idle, which ESP-IDF waits for
//!   before it disables a cache: this cache is never busy.
//! * Everything else — clock and reset enables, the MPU and PID tables,
//!   memory power-down — is **stored** with the reset values
//!   `soc/dport_reg.h` gives, and changes nothing.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::intmatrix::{ESP32_SOURCES, IntMatrix};
use super::{Block, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::Props;
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{WireId, WireSource};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.dport";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

/// `DPORT_APPCPU_CTRL_A_REG`: `APPCPU_RESETTING`, bit 0.
pub const APPCPU_CTRL_A: u32 = 0x02c;
/// `DPORT_APPCPU_CTRL_B_REG`: `APPCPU_CLKGATE_EN`, bit 0.
pub const APPCPU_CTRL_B: u32 = 0x030;
/// `DPORT_APPCPU_CTRL_C_REG`: `APPCPU_RUNSTALL`, bit 0.
pub const APPCPU_CTRL_C: u32 = 0x034;
/// `DPORT_APPCPU_CTRL_D_REG`: `APPCPU_BOOT_ADDR`.
pub const APPCPU_CTRL_D: u32 = 0x038;
const PRO_CACHE_CTRL: u32 = 0x040;
const APP_CACHE_CTRL: u32 = 0x058;
const CACHE_FLUSH_ENA: u32 = 1 << 4;
const CACHE_FLUSH_DONE: u32 = 1 << 5;
const PRO_DCACHE_DBUG0: u32 = 0x3f0;
const APP_DCACHE_DBUG0: u32 = 0x418;
/// `CACHE_STATE` = 1, idle.
const CACHE_IDLE: u32 = 1 << 7;
/// `DPORT_CPU_INTR_FROM_CPU_0_REG`.
pub const FROM_CPU_0: u32 = 0x0dc;
/// The interrupt source `FROM_CPU_0` raises (TRM Table 8.3-1).
pub const FROM_CPU_SOURCE: usize = 24;
const PRO_STATUS: u32 = 0x0ec;
const APP_STATUS: u32 = 0x0f8;
const PRO_MAP: u32 = 0x104;
const APP_MAP: u32 = 0x218;
const MAP_END: u32 = APP_MAP + 4 * ESP32_SOURCES as u32;
const DATE: u32 = 0xffc;

/// The registers that do not reset to zero (`soc/dport_reg.h` defaults;
/// the interrupt map registers are the matrix's).
const RESET: &[(u32, u32)] = &[
    (0x02c, 0x0000_0001), // APPCPU_CTRL_A: RESETTING
    (0x040, 0x0000_0010), // PRO_CACHE_CTRL: FLUSH_ENA
    (0x044, 0x0000_08ff), // PRO_CACHE_CTRL1
    (0x058, 0x0000_0010), // APP_CACHE_CTRL
    (0x05c, 0x0000_08ff), // APP_CACHE_CTRL1
    (0x08c, 0x0000_0001), // MEM_PD_MASK
    (0x094, 0x0000_0003), // ROM_FO_CTRL
    (0x0a0, 0xffff_ffff), // SRAM_FO_CTRL_0
    (0x0a4, 0x0000_0001), // SRAM_FO_CTRL_1
    (0x0ac, 0x0000_0101), // TAG_FO_CTRL
    (0x0b4, 0xffff_ffff), // AHB_MPU_TABLE_0
    (0x0b8, 0x0000_01ff), // AHB_MPU_TABLE_1
    (0x0c0, 0xf9c1_e06f), // PERIP_CLK_EN
    (0x0cc, 0xfffc_e030), // WIFI_CLK_EN
    (0x0d4, 0x0000_00ff), // BT_LPCK_DIV_INT
    (0x0d8, 0x0200_1001), // BT_LPCK_DIV_FRAC
    (0x440, 0x0000_0100), // PRO_CPU_RECORD_CTRL
    (0x468, 0x0000_0100), // APP_CPU_RECORD_CTRL
    (0x584, 0x0000_0001), // PRO_INTRUSION_CTRL
    (0x58c, 0x0000_0001), // APP_INTRUSION_CTRL
    (0x594, 0x0000_0005), // FRONT_END_MEM_PD
    (DATE, 0x0160_5190),
];

/// The ROM/shared-ROM MPU tables (`0x494`-`0x500`) and the IMMU/DMMU page
/// tables (`0x504`-`0x580`) reset to fixed patterns too.
fn reset_regs() -> Vec<u32> {
    let mut regs = alloc::vec![0u32; WORDS];
    for &(off, v) in RESET {
        regs[(off / 4) as usize] = v;
    }
    for off in (0x494..=0x500).step_by(4) {
        regs[off / 4] = 1;
    }
    for i in 0..16u32 {
        regs[((0x504 + 4 * i) / 4) as usize] = i;
        regs[((0x544 + 4 * i) / 4) as usize] = i;
    }
    regs
}

struct Regs {
    words: Mutex<Vec<u32>>,
    matrix: Arc<IntMatrix>,
    app_reset: OutPin,
    app_hold: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("matrix", &self.matrix)
            .finish_non_exhaustive()
    }
}

impl Regs {
    /// The APP CPU's two outputs as the registers stand: `(reset, hold)`.
    fn app_lines(w: &[u32]) -> (bool, bool) {
        let resetting = w[(APPCPU_CTRL_A / 4) as usize] & 1 != 0;
        let clock = w[(APPCPU_CTRL_B / 4) as usize] & 1 != 0;
        let stall = w[(APPCPU_CTRL_C / 4) as usize] & 1 != 0;
        (resetting, resetting || !clock || stall)
    }

    /// Drive everything that follows from the registers. No lock held.
    fn refresh(&self) {
        let (reset, hold, from) = {
            let w = self.words.lock();
            let (reset, hold) = Self::app_lines(&w);
            let from: [bool; 4] =
                core::array::from_fn(|i| w[(FROM_CPU_0 / 4) as usize + i] & 1 != 0);
            (reset, hold, from)
        };
        // Reset first, so that a core let go of in one write is reset
        // before it is released.
        self.app_reset.drive(reset);
        self.app_hold.drive(hold);
        for (i, high) in from.iter().enumerate() {
            self.matrix.set_source(FROM_CPU_SOURCE + i, *high);
        }
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        match offset {
            o @ PRO_STATUS..=0x0f4 => self.matrix.status(((o - PRO_STATUS) / 4) as usize),
            o @ APP_STATUS..=0x100 => self.matrix.status(((o - APP_STATUS) / 4) as usize),
            o @ PRO_MAP..APP_MAP => self.matrix.map(0, ((o - PRO_MAP) / 4) as usize),
            o @ APP_MAP..MAP_END => self.matrix.map(1, ((o - APP_MAP) / 4) as usize),
            PRO_CACHE_CTRL | APP_CACHE_CTRL => {
                let v = self.words.lock()[(offset / 4) as usize];
                if v & CACHE_FLUSH_ENA != 0 {
                    v | CACHE_FLUSH_DONE
                } else {
                    v & !CACHE_FLUSH_DONE
                }
            }
            PRO_DCACHE_DBUG0 | APP_DCACHE_DBUG0 => {
                (self.words.lock()[(offset / 4) as usize] & !(0xfff << 7)) | CACHE_IDLE
            }
            o => self.words.lock()[(o / 4) as usize],
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        match offset {
            PRO_STATUS..=0x100 | DATE => {}
            o @ PRO_MAP..APP_MAP => {
                self.matrix
                    .set_map(0, ((o - PRO_MAP) / 4) as usize, value, mask);
            }
            o @ APP_MAP..MAP_END => {
                self.matrix
                    .set_map(1, ((o - APP_MAP) / 4) as usize, value, mask);
            }
            o => {
                {
                    let mut w = self.words.lock();
                    let slot = &mut w[(o / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
                if matches!(o, APPCPU_CTRL_A..=APPCPU_CTRL_C | FROM_CPU_0..=0x0e8) {
                    self.refresh();
                }
            }
        }
    }
}

/// The ESP32's DPORT block.
pub struct Dport {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Dport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Dport")
            .field("regs", &self.regs)
            .finish_non_exhaustive()
    }
}

impl Default for Dport {
    fn default() -> Dport {
        Dport::with_defaults()
    }
}

impl Dport {
    /// DPORT out of reset.
    #[must_use]
    pub fn with_defaults() -> Dport {
        let regs = Arc::new(Regs {
            words: Mutex::with_rank(LockRank::DEVICE, reset_regs()),
            matrix: Arc::new(IntMatrix::new(ESP32_SOURCES)),
            app_reset: OutPin::default(),
            app_hold: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Dport { regs, region }
    }

    /// Build one from properties; it takes none.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<Dport> {
        props.reader().finish()?;
        Ok(Dport::with_defaults())
    }

    /// The interrupt matrix inside.
    #[must_use]
    pub fn matrix(&self) -> &Arc<IntMatrix> {
        &self.regs.matrix
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32.dport` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32 DPORT: the APP CPU's reset, clock, stall and boot address, cross-core interrupts, the interrupt matrix, cache control",
    properties: &[],
    construct: |props| Ok(Box::new(Dport::new(props)?)),
};

impl Device for Dport {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.words.lock() = reset_regs();
        self.regs.matrix.reset();
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        self.regs.matrix.sink(port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "app-reset" => self.regs.app_reset.connect(source),
            "app-hold" => self.regs.app_hold.connect(source),
            _ if self.regs.matrix.connect(port, source) => {}
            _ => {
                return Err(super::no_port(
                    CLASS_NAME,
                    port,
                    "`app-reset`, `app-hold`, `pro-int0`..`pro-int31` and `app-int0`..`app-int31`",
                ));
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.app_reset.forget();
        self.regs.app_hold.forget();
        self.regs.matrix.announce();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let words = self.regs.words.lock().clone();
        w.write_seq_len(words.len() as u64)?;
        for v in words {
            w.write_u32(v)?;
        }
        self.regs.matrix.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let n = r.read_seq_len(4)?;
        if n != WORDS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {WORDS}"
            )));
        }
        let mut words = Vec::with_capacity(WORDS);
        for _ in 0..WORDS {
            words.push(r.read_u32()?);
        }
        *self.regs.words.lock() = words;
        self.regs.matrix.load(r)?;
        self.regs.app_reset.forget();
        self.regs.app_hold.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Dport {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dport::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port("app-reset", PortDir::Out)
        .port("app-hold", PortDir::Out);
    IntMatrix::schema_ports(schema, ESP32_SOURCES)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    #[test]
    fn the_app_cpu_is_held_until_clocked_unstalled_and_let_out_of_reset() {
        let d = Dport::with_defaults();
        let reset = Probe::new();
        let hold = Probe::new();
        d.connect("app-reset", probe_wire(&reset)).unwrap();
        d.connect("app-hold", probe_wire(&hold)).unwrap();
        d.announce("");
        assert!(reset.high() && hold.high(), "held in reset out of power-on");
        // ESP-IDF's order: clock on, stall off, reset pulsed.
        d.regs.write(APPCPU_CTRL_D, 0x4008_1234, !0);
        d.regs.write(APPCPU_CTRL_B, 1, !0);
        d.regs.write(APPCPU_CTRL_C, 0, !0);
        assert!(hold.high());
        d.regs.write(APPCPU_CTRL_A, 1, !0);
        d.regs.write(APPCPU_CTRL_A, 0, !0);
        assert!(!reset.high() && !hold.high());
        assert_eq!(d.peek(APPCPU_CTRL_D), 0x4008_1234);
        // A stall holds it again without a reset.
        d.regs.write(APPCPU_CTRL_C, 1, !0);
        assert!(hold.high() && !reset.high());
    }

    #[test]
    fn a_cross_core_interrupt_is_source_24_through_the_matrix() {
        let d = Dport::with_defaults();
        let app = Probe::new();
        d.connect("app-int2", probe_wire(&app)).unwrap();
        d.regs.write(APP_MAP + 4 * 25, 2, !0);
        d.regs.write(FROM_CPU_0 + 4, 1, !0);
        assert!(app.high());
        assert_eq!(d.peek(APP_STATUS), 1 << 25);
        assert_eq!(d.peek(PRO_STATUS), 1 << 25, "both see the level");
        d.regs.write(FROM_CPU_0 + 4, 0, !0);
        assert!(!app.high());
        assert_eq!(d.peek(PRO_MAP), 16, "maps reset to 16");
        assert_eq!(d.peek(MAP_END - 4), 16);
    }

    #[test]
    fn a_flush_is_done_as_soon_as_it_is_asked_for() {
        let d = Dport::with_defaults();
        assert_eq!(d.peek(PRO_CACHE_CTRL) & 0x30, 0x30);
        d.regs.write(PRO_CACHE_CTRL, 0, !0);
        assert_eq!(d.peek(PRO_CACHE_CTRL) & 0x30, 0);
        d.regs.write(PRO_CACHE_CTRL, CACHE_FLUSH_ENA | 8, !0);
        assert_eq!(d.peek(PRO_CACHE_CTRL), 0x38);
        assert_eq!(d.peek(DATE), 0x0160_5190);
        assert_eq!(d.peek(0x504 + 4 * 7), 7, "IMMU table resets to identity");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = Dport::with_defaults();
        d.regs.write(APPCPU_CTRL_B, 1, !0);
        d.regs.write(PRO_MAP + 4 * 34, 5, !0);
        d.regs.write(0x0c0, 0x1234, 0xffff);
        let restored = Dport::with_defaults();
        snapshot_round_trip(&d, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.matrix().map(0, 34), 5);
        assert_eq!(restored.peek(APPCPU_CTRL_B), 1);
    }
}
