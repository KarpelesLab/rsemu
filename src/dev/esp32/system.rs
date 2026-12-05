//! The ESP32-S3's SYSTEM register block (`0x600c0000`, 4 KiB).
//!
//! The S3's successor to the ESP32's DPORT, without the interrupt matrix
//! (which is [`super::intmatrix`]'s block) and without the flash MMU (which
//! is the cache's). TRM v1.8 chapter 17 (System Registers) for the blocks'
//! purpose; `soc/system_reg.h` for every offset, bit and reset value. What
//! this models:
//!
//! * **Core 1's controls** (`SYSTEM_CORE_1_CONTROL_0`, `0x000`):
//!   `CONTROL_CORE_1_RESETING` (bit 2, resets to 1 — core 1 is held in reset
//!   out of power-on), `CONTROL_CORE_1_CLKGATE_EN` (bit 1, resets to 0) and
//!   `CONTROL_CORE_1_RUNSTALL` (bit 0). They drive `app-reset` (the reset
//!   bit) and `app-hold` (held in reset, clock gated, or stalled), for the
//!   core's `reset` and `hold` inputs, exactly as the ESP32's DPORT does.
//!   `SYSTEM_CORE_1_CONTROL_1` (`0x004`) is a 32-bit message register; the
//!   board's ROM stand-in ([`super::boot`]) keeps core 1's boot address there,
//!   because the S3 has no boot-address register of its own (on silicon the
//!   ROM keeps it in its own data).
//! * **The cross-core interrupts** (`SYSTEM_CPU_INTR_FROM_CPU_0..3`,
//!   `0x030`-`0x03c`): bit 0 of each drives `from-cpu0`..`from-cpu3`, the
//!   matrix's sources 79 to 82.
//! * `SYSTEM_SYSCLK_CONF`'s read-only `CLK_XTAL_FREQ` (bits 18:12) reads the
//!   crystal in MHz, 40 on every ESP32-S3 module.
//! * Everything else — peripheral clock and reset enables, the RSA and
//!   cache power-down bits, the PVT monitors — is **stored**, with the
//!   header's reset values, and changes nothing.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, OutPin, Window, merge, port_index};
use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::Props;
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32s3.system";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

/// `SYSTEM_CORE_1_CONTROL_0_REG`.
pub const CORE_1_CONTROL_0: u32 = 0x000;
/// `SYSTEM_CORE_1_CONTROL_1_REG`: the message register.
pub const CORE_1_CONTROL_1: u32 = 0x004;
const RUNSTALL: u32 = 1 << 0;
const CLKGATE_EN: u32 = 1 << 1;
const RESETING: u32 = 1 << 2;
/// `SYSTEM_CPU_INTR_FROM_CPU_0_REG`.
pub const FROM_CPU_0: u32 = 0x030;
const SYSCLK_CONF: u32 = 0x060;
/// `CLK_XTAL_FREQ`: 40 MHz, in bits 18:12.
const XTAL_FIELD: u32 = 40 << 12;
const DATE: u32 = 0xffc;

/// The registers that do not reset to zero (`soc/system_reg.h`).
const RESET: &[(u32, u32)] = &[
    (0x000, 0x0000_0004), // CORE_1_CONTROL_0: RESETING
    (0x00c, 0x0000_00c0), // CPU_PERI_RST_EN
    (0x010, 0x0000_000c), // CPU_PER_CONF
    (0x014, 0x0000_0001), // MEM_PD_MASK
    (0x018, 0xf9c1_e06f), // PERIP_CLK_EN0
    (0x01c, 0x0000_0600), // PERIP_CLK_EN1
    (0x024, 0x0000_01fe), // PERIP_RST_EN1
    (0x028, 0x0000_00ff), // BT_LPCK_DIV_INT
    (0x02c, 0x0200_1001), // BT_LPCK_DIV_FRAC
    (0x040, 0x0000_0001), // RSA_PD_CTRL
    (0x044, 0x0000_0001), // EDMA_CTRL
    (0x048, 0x0000_0005), // CACHE_CONTROL
    (0x050, 0x7ff0_0000), // RTC_FASTMEM_CONFIG
    (0x05c, 0x0000_0001), // CLOCK_GATE
    (0x060, 0x0000_0001), // SYSCLK_CONF
    (0x064, 0x0000_0003), // MEM_PVT
    (0x068, 0x0000_0003), // COMB_PVT_LVT_CONF
    (0x06c, 0x0000_0003), // COMB_PVT_NVT_CONF
    (0x070, 0x0000_0003), // COMB_PVT_HVT_CONF
    (DATE, 0x0210_1220),
];

fn reset_regs() -> Vec<u32> {
    let mut regs = alloc::vec![0u32; WORDS];
    for &(off, v) in RESET {
        regs[(off / 4) as usize] = v;
    }
    regs
}

struct Regs {
    words: Mutex<Vec<u32>>,
    app_reset: OutPin,
    app_hold: OutPin,
    from_cpu: [OutPin; 4],
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn refresh(&self) {
        let (c0, from) = {
            let w = self.words.lock();
            let from: [bool; 4] =
                core::array::from_fn(|i| w[(FROM_CPU_0 / 4) as usize + i] & 1 != 0);
            (w[0], from)
        };
        let resetting = c0 & RESETING != 0;
        let hold = resetting || c0 & CLKGATE_EN == 0 || c0 & RUNSTALL != 0;
        self.app_reset.drive(resetting);
        self.app_hold.drive(hold);
        for (pin, high) in self.from_cpu.iter().zip(from) {
            pin.drive(high);
        }
    }

    fn forget(&self) {
        self.app_reset.forget();
        self.app_hold.forget();
        for p in &self.from_cpu {
            p.forget();
        }
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let v = self.words.lock()[(offset / 4) as usize];
        if offset == SYSCLK_CONF {
            (v & !(0x7f << 12)) | XTAL_FIELD
        } else {
            v
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        if offset == DATE {
            return;
        }
        {
            let mut w = self.words.lock();
            let slot = &mut w[(offset / 4) as usize];
            *slot = merge(*slot, value, mask);
        }
        if matches!(offset, CORE_1_CONTROL_0 | FROM_CPU_0..=0x03c) {
            self.refresh();
        }
    }
}

/// The ESP32-S3's SYSTEM block.
pub struct System {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for System {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("System").finish_non_exhaustive()
    }
}

impl Default for System {
    fn default() -> System {
        System::with_defaults()
    }
}

impl System {
    /// SYSTEM out of reset.
    #[must_use]
    pub fn with_defaults() -> System {
        let regs = Arc::new(Regs {
            words: Mutex::with_rank(LockRank::DEVICE, reset_regs()),
            app_reset: OutPin::default(),
            app_hold: OutPin::default(),
            from_cpu: Default::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        System { regs, region }
    }

    /// Build one from properties; it takes none.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<System> {
        props.reader().finish()?;
        Ok(System::with_defaults())
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32s3.system` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 SYSTEM: core 1's reset, clock and stall, cross-core interrupts, clock and reset enables",
    properties: &[],
    construct: |props| Ok(Box::new(System::new(props)?)),
};

impl Device for System {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.words.lock() = reset_regs();
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "app-reset" => self.regs.app_reset.connect(source),
            "app-hold" => self.regs.app_hold.connect(source),
            _ => match port_index(port, "from-cpu", 4) {
                Some(n) => self.regs.from_cpu[n].connect(source),
                None => {
                    return Err(super::no_port(
                        CLASS_NAME,
                        port,
                        "`app-reset`, `app-hold` and `from-cpu0`..`from-cpu3`",
                    ));
                }
            },
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.forget();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let words = self.regs.words.lock().clone();
        w.write_seq_len(words.len() as u64)?;
        for v in words {
            w.write_u32(v)?;
        }
        Ok(())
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
        self.regs.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for System {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(System::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    let mut s = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port("app-reset", PortDir::Out)
        .port("app-hold", PortDir::Out);
    for n in 0..4 {
        s = s.port(alloc::format!("from-cpu{n}"), PortDir::Out);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    #[test]
    fn core_1_is_held_until_clocked_and_let_out_of_reset() {
        let s = System::with_defaults();
        let reset = Probe::new();
        let hold = Probe::new();
        let ipi = Probe::new();
        s.connect("app-reset", probe_wire(&reset)).unwrap();
        s.connect("app-hold", probe_wire(&hold)).unwrap();
        s.connect("from-cpu2", probe_wire(&ipi)).unwrap();
        s.announce("");
        assert!(reset.high() && hold.high());
        s.regs.write(CORE_1_CONTROL_0, CLKGATE_EN | RESETING, !0);
        assert!(reset.high() && hold.high());
        s.regs.write(CORE_1_CONTROL_0, CLKGATE_EN, !0);
        assert!(!reset.high() && !hold.high());
        s.regs.write(FROM_CPU_0 + 8, 1, !0);
        assert!(ipi.high());
        assert_eq!(s.peek(SYSCLK_CONF) >> 12 & 0x7f, 40);
        assert_eq!(s.peek(DATE), 0x0210_1220);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let s = System::with_defaults();
        s.regs.write(CORE_1_CONTROL_1, 0x4037_8000, !0);
        s.regs.write(0x018, 0x55, 0xff);
        let restored = System::with_defaults();
        snapshot_round_trip(&s, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(CORE_1_CONTROL_1), 0x4037_8000);
    }
}
