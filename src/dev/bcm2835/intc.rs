//! The BCM2835 ARM interrupt controller: sixty-four GPU interrupt sources,
//! eight ARM-side ones, two pending views, and one source routable to FIQ.
//!
//! # Register map (*BCM2835 ARM Peripherals* §7.5)
//!
//! The block sits at bus address `0x7e00b000`; the interrupt registers are
//! its offsets `0x200`–`0x227`. This device's region **is those ten
//! registers**, so it is `0x28` bytes long and its offset 0 is the block's
//! `0x200` — the machine maps it at ARM physical `0x2000b200`. (The ARM timer
//! at `0x400` and the mailboxes at `0x880` are separate devices in the same
//! page.)
//!
//! | Region offset | Block offset | Name | Here |
//! | --- | --- | --- | --- |
//! | `0x00` | `0x200` | IRQ basic pending | the eight ARM sources, bits 8/9, and the eleven shortcut bits |
//! | `0x04` | `0x204` | IRQ pending 1 | GPU sources 0–31 |
//! | `0x08` | `0x208` | IRQ pending 2 | GPU sources 32–63 |
//! | `0x0c` | `0x20c` | FIQ control | source select (bits 6:0), enable (bit 7) |
//! | `0x10` | `0x210` | Enable IRQs 1 | write 1 to enable; reads the enables |
//! | `0x14` | `0x214` | Enable IRQs 2 | the same for 32–63 |
//! | `0x18` | `0x218` | Enable Basic IRQs | the same for the ARM sources |
//! | `0x1c` | `0x21c` | Disable IRQs 1 | write 1 to disable; reads the enables |
//! | `0x20` | `0x220` | Disable IRQs 2 | |
//! | `0x24` | `0x224` | Disable Basic IRQs | |
//!
//! The document gives the enable and disable registers' read value only as
//! "R/Wbs"/"R/Wbc"; this model reads the current enable mask from both,
//! which is what a set/clear register pair conventionally reads.
//!
//! # Pending, and the shortcut bits
//!
//! Every source is a level (§7.1: "all interrupts ... are level sensitive").
//! Only *enabled* sources appear in any pending register — the document says
//! so three times, and there is no view of a pending-but-disabled source.
//!
//! The basic pending register carries the eight ARM sources (bits 0–7), plus
//! eleven GPU sources copied straight in — GPU IRQs 7, 9, 10, 18, 19 in bits
//! 10–14 and 53, 54, 55, 56, 57, 62 in bits 15–20. Bit 8 is "a bit is set in
//! pending 1 that is *not* one of the shortcuts", and bit 9 the same for
//! pending 2: §7.5 says it twice, "that is all bits except 7, 9, 10, 18, 19"
//! and "all bits except register bits 21..25, 30 (Interrupts 53..57,62)".
//! The shortcut sources still appear in pending 1/2; they just do not set
//! bit 8 or 9.
//!
//! # FIQ
//!
//! FIQ control selects one source: 0–63 a GPU source, 64–71 the ARM sources
//! in basic-register order (§7.5's FIQ source table); 72–127 are "do not
//! use" and here select nothing. With bit 7 set, the `fiq` output follows the
//! selected source's **raw** level — the IRQ enables do not gate it. §7.3:
//! "An interrupt which is selected as FIQ should have its normal interrupt
//! enable bit cleared. Otherwise an normal and a FIQ interrupt will be fired
//! at the same time." So a source routed to FIQ *and* enabled drives both
//! outputs, as the document warns.
//!
//! # Ports
//!
//! Sinks `gpu0`–`gpu63` (the GPU sources, numbered as §7.5's table:
//! system timer matches 0–3, USB 9, DMA 16–28, AUX 29, the GPIO banks 49–52,
//! I2C 53, SPI 54, PCM 55, the PL011 57, the EMMC 62 — see also the errata,
//! p113) and the eight ARM sources `arm-timer`, `mailbox`, `doorbell0`,
//! `doorbell1`, `gpu0-halted`, `gpu1-halted`, `illegal-type1` and
//! `illegal-type0` (bits 0–7 in that order — §7.5 puts type 1 at bit 6 and
//! type 0 at bit 7). Outputs `irq` and `fiq`, to the core.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 7 ("Interrupts"),
//! §7.1–§7.5; the public BCM2835 datasheet errata (elinux.org), entry p113.
//! No Linux driver, firmware or emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.intc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block answers: the ten registers at
/// block offsets `0x200`–`0x227`.
pub const REGISTER_WINDOW_LEN: u64 = 0x28;

/// The output to the core's IRQ input.
pub const IRQ_PIN: &str = "irq";
/// The output to the core's FIQ input.
pub const FIQ_PIN: &str = "fiq";

/// The eight ARM-side sources, in basic-pending bit order (§7.5).
pub const BASIC_PINS: [&str; 8] = [
    "arm-timer",
    "mailbox",
    "doorbell0",
    "doorbell1",
    "gpu0-halted",
    "gpu1-halted",
    "illegal-type1",
    "illegal-type0",
];

const BASIC_PENDING: u64 = 0x00;
const PENDING1: u64 = 0x04;
const PENDING2: u64 = 0x08;
const FIQ_CONTROL: u64 = 0x0c;
const ENABLE1: u64 = 0x10;
const ENABLE2: u64 = 0x14;
const ENABLE_BASIC: u64 = 0x18;
const DISABLE1: u64 = 0x1c;
const DISABLE2: u64 = 0x20;
const DISABLE_BASIC: u64 = 0x24;

/// The GPU sources copied into basic-pending bits 10–20, in bit order.
const SHORTCUTS: [u32; 11] = [7, 9, 10, 18, 19, 53, 54, 55, 56, 57, 62];

/// Pending-1 bits that do *not* set basic bit 8: the shortcuts 7, 9, 10, 18
/// and 19.
const SHORT1: u32 = (1 << 7) | (1 << 9) | (1 << 10) | (1 << 18) | (1 << 19);
/// Pending-2 bits that do *not* set basic bit 9: register bits 21–25 and 30,
/// sources 53–57 and 62.
const SHORT2: u32 = (0x1f << 21) | (1 << 30);

/// The guest-visible state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    /// The GPU sources' levels as driven.
    gpu: u64,
    /// The ARM sources' levels as driven, bits 0–7.
    basic: u8,
    gpu_enable: u64,
    basic_enable: u8,
    fiq_control: u8,
}

impl State {
    fn pending_gpu(&self) -> u64 {
        self.gpu & self.gpu_enable
    }

    fn basic_pending(&self) -> u32 {
        let gpu = self.pending_gpu();
        let mut v = u32::from(self.basic & self.basic_enable);
        let (p1, p2) = (gpu as u32, (gpu >> 32) as u32);
        if p1 & !SHORT1 != 0 {
            v |= 1 << 8;
        }
        if p2 & !SHORT2 != 0 {
            v |= 1 << 9;
        }
        for (i, src) in SHORTCUTS.iter().enumerate() {
            if gpu & (1 << src) != 0 {
                v |= 1 << (10 + i);
            }
        }
        v
    }

    fn irq(&self) -> bool {
        self.pending_gpu() != 0 || self.basic & self.basic_enable != 0
    }

    fn fiq(&self) -> bool {
        if self.fiq_control & 0x80 == 0 {
            return false;
        }
        match self.fiq_control & 0x7f {
            n @ 0..=63 => self.gpu & (1 << n) != 0,
            n @ 64..=71 => self.basic & (1 << (n - 64)) != 0,
            // 72–127: "Do Not Use". Nothing is selected.
            _ => false,
        }
    }

    fn read(&self, offset: u64) -> u32 {
        match offset {
            BASIC_PENDING => self.basic_pending(),
            PENDING1 => self.pending_gpu() as u32,
            PENDING2 => (self.pending_gpu() >> 32) as u32,
            FIQ_CONTROL => u32::from(self.fiq_control),
            ENABLE1 | DISABLE1 => self.gpu_enable as u32,
            ENABLE2 | DISABLE2 => (self.gpu_enable >> 32) as u32,
            ENABLE_BASIC | DISABLE_BASIC => u32::from(self.basic_enable),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, v: u32) {
        match offset {
            FIQ_CONTROL => self.fiq_control = v as u8,
            ENABLE1 => self.gpu_enable |= u64::from(v),
            ENABLE2 => self.gpu_enable |= u64::from(v) << 32,
            ENABLE_BASIC => self.basic_enable |= v as u8,
            DISABLE1 => self.gpu_enable &= !u64::from(v),
            DISABLE2 => self.gpu_enable &= !(u64::from(v) << 32),
            DISABLE_BASIC => self.basic_enable &= !(v as u8),
            // The pending registers are read-only.
            _ => {}
        }
    }
}

struct Shared {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    fiq: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<in use>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Shared {
    /// Drive both outputs from the state. Called with no lock held.
    fn refresh(&self) {
        let (irq, fiq) = {
            let s = self.state.lock();
            (s.irq(), s.fiq())
        };
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(irq));
        }
        let out = self.fiq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(fiq));
        }
    }

    /// Source `line` (0–63 GPU, 64–71 ARM) is now at `high`.
    fn drive(&self, line: u32, high: bool) {
        {
            let mut s = self.state.lock();
            match line {
                0..=63 => {
                    if high {
                        s.gpu |= 1 << line;
                    } else {
                        s.gpu &= !(1 << line);
                    }
                }
                64..=71 => {
                    let bit = 1u8 << (line - 64);
                    if high {
                        s.basic |= bit;
                    } else {
                        s.basic &= !bit;
                    }
                }
                _ => return,
            }
        }
        self.refresh();
    }
}

struct Port {
    shared: Arc<Shared>,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Port").finish_non_exhaustive()
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        // No register has a read side effect, so a debugger's read is the
        // guest's.
        let v = self.shared.state.lock().read(offset & !3);
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Enabling or rerouting an interrupt is not something a debugger
            // can do harmlessly.
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.shared.state.lock().write(offset & !3, v);
        self.shared.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, crate::core::value::Endian::Little)
    }
}

/// One input line's sink. `line` carries which source.
struct InputPin {
    shared: Arc<Shared>,
}

impl fmt::Debug for InputPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("InputPin")
    }
}

impl WireSink for InputPin {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        self.shared.drive(line, level.is_high());
    }
}

/// The BCM2835 ARM interrupt controller.
#[derive(Debug)]
pub struct Intc {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The input sinks handed out, kept alive here: a net holds its sinks
    /// weakly.
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl Default for Intc {
    fn default() -> Self {
        Intc::with_defaults()
    }
}

impl Intc {
    /// A controller in its reset state: nothing enabled, FIQ off.
    #[must_use]
    pub fn with_defaults() -> Intc {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            irq: Mutex::with_rank(LockRank::LEAF, None),
            fiq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Port {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Intc {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Build one from machine-description properties. It takes none.
    ///
    /// # Errors
    ///
    /// If any property was given at all.
    pub fn new(props: &Props) -> Result<Intc> {
        props.reader().finish()?;
        Ok(Intc::with_defaults())
    }

    /// Drive source `line` from outside, as a test would: 0–63 are the GPU
    /// sources, 64–71 the ARM sources in basic-pending order.
    pub fn set_source(&self, line: u32, high: bool) {
        self.shared.drive(line, high);
    }

    /// Whether the IRQ output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.state.lock().irq()
    }

    /// Whether the FIQ output is asserted.
    #[must_use]
    pub fn fiq_asserted(&self) -> bool {
        self.shared.state.lock().fiq()
    }
}

/// Which input line a sink port name is: `gpuN` is N, the ARM sources 64–71.
fn line_of(port: &str) -> Option<u32> {
    if let Some(n) = port.strip_prefix("gpu")
        && let Ok(n) = n.parse::<u32>()
    {
        return (n < 64).then_some(n);
    }
    BASIC_PINS
        .iter()
        .position(|p| *p == port)
        .map(|i| 64 + i as u32)
}

/// The `bcm2835.intc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 ARM interrupt controller: 64 GPU and 8 ARM sources, IRQ and one FIQ",
    properties: &[],
    construct: |props| Ok(Box::new(Intc::new(props)?)),
};

impl Device for Intc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.shared.state.lock();
            // The inputs are what the machine drives; the controller forgets
            // its enables and its FIQ routing.
            *s = State {
                gpu: s.gpu,
                basic: s.basic,
                ..State::default()
            };
        }
        self.shared.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = line_of(port)?;
        let pin = Arc::new(InputPin {
            shared: Arc::clone(&self.shared),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_PIN => *self.shared.irq.lock() = Some(source),
            FIQ_PIN => *self.shared.fiq.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: String::from("the interrupt controller drives `irq` and `fiq`"),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.shared.state.lock();
        w.write_u64(s.gpu)?;
        w.write_u8(s.basic)?;
        w.write_u64(s.gpu_enable)?;
        w.write_u8(s.basic_enable)?;
        w.write_u8(s.fiq_control)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            gpu: r.read_u64()?,
            basic: r.read_u8()?,
            gpu_enable: r.read_u64()?,
            basic_enable: r.read_u8()?,
            fiq_control: r.read_u8()?,
        };
        *self.shared.state.lock() = s;
        self.shared.refresh();
        Ok(())
    }
}

impl Instance for Intc {}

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
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Intc::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    let mut s = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(FIQ_PIN, PortDir::Out);
    for n in 0..64 {
        s = s.port(alloc::format!("gpu{n}"), PortDir::In);
    }
    for p in BASIC_PINS {
        s = s.port(p, PortDir::In);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireIdAllocator};

    fn port(i: &Intc) -> Port {
        Port {
            shared: Arc::clone(&i.shared),
        }
    }

    fn w(i: &Intc, off: u64, v: u32) {
        port(i)
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(i: &Intc, off: u64) -> u32 {
        let mut b = [0u8; 4];
        port(i).read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn probed() -> (Intc, Arc<Probe>, Arc<Probe>) {
        let intc = Intc::with_defaults();
        let ids = WireIdAllocator::new();
        let mut probes = Vec::new();
        for pin in [IRQ_PIN, FIQ_PIN] {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            intc.connect(pin, WireSource::new(wire, id)).unwrap();
            probes.push(probe);
        }
        let fiq = probes.pop().unwrap();
        let irq = probes.pop().unwrap();
        (intc, irq, fiq)
    }

    fn up(p: &Probe) -> bool {
        p.level.load(Ordering::Relaxed) != 0
    }

    #[test]
    fn only_enabled_sources_are_pending_and_raise_irq() {
        let (i, irq, _) = probed();
        i.set_source(1, true); // system timer match 1
        assert_eq!(r(&i, PENDING1), 0, "disabled: invisible");
        assert!(!up(&irq));
        w(&i, ENABLE1, 1 << 1);
        assert_eq!(r(&i, PENDING1), 1 << 1);
        assert_eq!(r(&i, BASIC_PENDING), 1 << 8, "more in pending 1");
        assert!(up(&irq));
        assert_eq!(r(&i, ENABLE1), 1 << 1);
        assert_eq!(
            r(&i, DISABLE1),
            1 << 1,
            "the disable register reads the enables"
        );
        w(&i, DISABLE1, 1 << 1);
        assert!(!up(&irq));
        assert_eq!(r(&i, ENABLE1), 0);
        i.set_source(1, false);
    }

    #[test]
    fn shortcut_sources_appear_in_basic_and_do_not_set_bits_8_or_9() {
        let i = Intc::with_defaults();
        w(&i, ENABLE1, u32::MAX);
        w(&i, ENABLE2, u32::MAX);
        for (bit, src) in SHORTCUTS.iter().enumerate() {
            i.set_source(*src, true);
            assert_eq!(r(&i, BASIC_PENDING), 1 << (10 + bit), "source {src}");
            i.set_source(*src, false);
        }
        i.set_source(57, true); // the PL011
        assert_eq!(r(&i, PENDING2), 1 << 25, "still in pending 2");
        i.set_source(49, true); // gpio_int[0]: not a shortcut
        assert_eq!(r(&i, BASIC_PENDING), (1 << 9) | (1 << 19));
        i.set_source(29, true); // AUX
        assert_eq!(r(&i, BASIC_PENDING), (1 << 8) | (1 << 9) | (1 << 19));
    }

    #[test]
    fn arm_sources_live_in_the_basic_register() {
        let (i, irq, _) = probed();
        i.set_source(64, true); // the ARM timer
        i.set_source(65, true); // the mailbox
        assert_eq!(r(&i, BASIC_PENDING), 0);
        w(&i, ENABLE_BASIC, 0b10);
        assert_eq!(r(&i, BASIC_PENDING), 0b10);
        assert!(up(&irq));
        w(&i, ENABLE_BASIC, 0b01);
        assert_eq!(r(&i, ENABLE_BASIC), 0b11, "enables accumulate");
        w(&i, DISABLE_BASIC, 0b10);
        assert_eq!(r(&i, BASIC_PENDING), 0b01);
    }

    #[test]
    fn fiq_follows_the_selected_raw_source_whatever_the_enables() {
        let (i, irq, fiq) = probed();
        w(&i, FIQ_CONTROL, 0x80 | 64); // the ARM timer
        i.set_source(64, true);
        assert!(up(&fiq));
        assert!(!up(&irq), "not enabled as an IRQ");
        w(&i, ENABLE_BASIC, 1);
        assert!(up(&irq), "and both fire if it is, as §7.3 warns");
        w(&i, FIQ_CONTROL, 64);
        assert!(!up(&fiq), "FIQ enable clear");
        w(&i, FIQ_CONTROL, 0x80 | 3);
        i.set_source(3, true);
        assert!(up(&fiq), "a GPU source");
        w(&i, FIQ_CONTROL, 0x80 | 100);
        assert!(!up(&fiq), "\"do not use\" selects nothing");
        assert_eq!(r(&i, FIQ_CONTROL), 0x80 | 100);
    }

    #[test]
    fn ports_resolve_to_their_lines() {
        assert_eq!(line_of("gpu0"), Some(0));
        assert_eq!(line_of("gpu63"), Some(63));
        assert_eq!(line_of("gpu64"), None);
        assert_eq!(line_of("arm-timer"), Some(64));
        assert_eq!(line_of("illegal-type0"), Some(71));
        assert_eq!(line_of("nope"), None);
    }

    #[test]
    fn a_debug_write_is_refused() {
        let i = Intc::with_defaults();
        assert!(
            port(&i)
                .write(ENABLE1, &[1, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(r(&i, ENABLE1), 0);
    }

    fn snapshot(i: &Intc) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("ic", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("ic", CLASS_NAME, STATE_VERSION).unwrap();
            i.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn state_round_trips() {
        let i = Intc::with_defaults();
        w(&i, ENABLE1, 0x0000_000f);
        w(&i, ENABLE2, 0x0200_0000);
        w(&i, ENABLE_BASIC, 3);
        w(&i, FIQ_CONTROL, 0x80 | 57);
        i.set_source(57, true);
        i.set_source(65, true);
        let bytes = snapshot(&i);
        let other = Intc::with_defaults();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("ic", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(snapshot(&other), bytes);
        assert_eq!(r(&other, BASIC_PENDING), r(&i, BASIC_PENDING));
        assert!(other.fiq_asserted());
        assert!(other.irq_asserted());
    }
}
