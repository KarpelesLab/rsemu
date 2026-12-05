//! The BCM2835 PWM block: two channels, a shared FIFO, and the DMA request
//! that feeds it — the register file a driver programs, with no waveform.
//!
//! # Register map
//!
//! Offsets from the block, at bus address `0x7E20C000` (ARM physical
//! `0x2020C000`; the document omits the base, the errata, p141, supply it):
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `CTL` | per channel `PWEN`, `MODE`, `RPTL`, `SBIT`, `POLA`, `USEF`, `MSEN`: stored; `CLRF1` (bit 6) empties the FIFO and reads zero |
//! | `0x04` | `STA` | `FULL1`, `EMPT1` from the FIFO; `WERR1` on a write to a full FIFO; `STA1`/`STA2` while a channel is enabled; the error and gap flags clear on a written 1 |
//! | `0x08` | `DMAC` | `ENAB` (31), `PANIC` (15:8), `DREQ` (7:0); both thresholds reset to 7 |
//! | `0x10` | `RNG1` | channel 1's range, reset 32 |
//! | `0x14` | `DAT1` | channel 1's data |
//! | `0x18` | `FIF1` | the FIFO input; write-only, reads zero |
//! | `0x20` | `RNG2` | channel 2's range, reset 32 |
//! | `0x24` | `DAT2` | channel 2's data |
//!
//! The errata (p142/143) note that `CTL` bits 8–15 belong to channel 2
//! although the table labels them channel 1; that is how they are read here.
//!
//! # The FIFO, and what this does not model
//!
//! Eight 32-bit words. The document gives no depth; eight is the depth this
//! model takes, and the one the `DREQ` threshold's reset value of 7 implies
//! ("request while fewer than seven are queued" only means something in a
//! deeper FIFO). There is no output: nothing reaches a pin or an audio sink,
//! and the PWM clock lives in the clock manager, which this block does not
//! see. So the FIFO drains **at once** while any channel that takes its data
//! from it (`PWENi` and `USEFi`) is enabled — a word written is a word
//! consumed — and otherwise fills, setting `FULL1` and then `WERR1`. A DMA
//! channel feeding the FIFO therefore completes in no virtual time. `GAPOi`,
//! `RERR1` and `BERR` never set.
//!
//! # The DMA request
//!
//! `dreq` is a level: `DMAC.ENAB` with fewer than `DMAC.DREQ` words queued.
//! The BCM2835 routes it to DMA request 5 (§4.2.1.3, and §9.5: "PWM DMA is
//! mapped to DMA channel 5").
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 9 ("Pulse Width
//! Modulator"), §9.5 and §9.6 for the registers; and the public *BCM2835
//! datasheet errata* (eLinux.org), entries p141, p142/143, p145, p147. No
//! driver, firmware or emulator source of any licence was consulted
//! (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.pwm";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x28;

/// The DMA request output.
pub const DREQ_PIN: &str = "dreq";

/// Words the FIFO holds (module docs).
pub const FIFO_DEPTH: usize = 8;

const CTL: u64 = 0x00;
const STA: u64 = 0x04;
const DMAC: u64 = 0x08;
const RNG1: u64 = 0x10;
const DAT1: u64 = 0x14;
const FIF1: u64 = 0x18;
const RNG2: u64 = 0x20;
const DAT2: u64 = 0x24;

/// Every `CTL` bit but the reserved 14 and the one-shot `CLRF1`.
const CTL_STORED: u32 = 0xbfbf;
const CTL_PWEN1: u32 = 1 << 0;
const CTL_USEF1: u32 = 1 << 5;
const CTL_CLRF1: u32 = 1 << 6;
const CTL_PWEN2: u32 = 1 << 8;
const CTL_USEF2: u32 = 1 << 13;

const STA_FULL1: u32 = 1 << 0;
const STA_EMPT1: u32 = 1 << 1;
const STA_WERR1: u32 = 1 << 2;
const STA_STA1: u32 = 1 << 9;
const STA_STA2: u32 = 1 << 10;

const DMAC_ENAB: u32 = 1 << 31;
const DMAC_STORED: u32 = DMAC_ENAB | 0xffff;

/// Everything guest-visible.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ctl: u32,
    werr: bool,
    dmac: u32,
    rng: [u32; 2],
    dat: [u32; 2],
    fifo: VecDeque<u32>,
}

impl State {
    fn reset() -> State {
        State {
            ctl: 0,
            werr: false,
            dmac: 0x0707,
            rng: [0x20; 2],
            dat: [0; 2],
            fifo: VecDeque::new(),
        }
    }

    /// Whether an enabled channel takes its data from the FIFO.
    fn consuming(&self) -> bool {
        (self.ctl & (CTL_PWEN1 | CTL_USEF1) == CTL_PWEN1 | CTL_USEF1)
            || (self.ctl & (CTL_PWEN2 | CTL_USEF2) == CTL_PWEN2 | CTL_USEF2)
    }

    fn drain(&mut self) {
        if self.consuming() {
            self.fifo.clear();
        }
    }

    fn sta(&self) -> u32 {
        let mut v = 0;
        if self.fifo.len() >= FIFO_DEPTH {
            v |= STA_FULL1;
        }
        if self.fifo.is_empty() {
            v |= STA_EMPT1;
        }
        if self.werr {
            v |= STA_WERR1;
        }
        if self.ctl & CTL_PWEN1 != 0 {
            v |= STA_STA1;
        }
        if self.ctl & CTL_PWEN2 != 0 {
            v |= STA_STA2;
        }
        v
    }

    fn dreq(&self) -> bool {
        self.dmac & DMAC_ENAB != 0 && self.fifo.len() < (self.dmac & 0xff) as usize
    }
}

struct Registers {
    state: Mutex<State>,
    dreq: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers").finish_non_exhaustive()
    }
}

impl Registers {
    fn refresh(&self) {
        let level = self.state.lock().dreq();
        let out = self.dreq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(level));
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.is_empty() || dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        // No read has a side effect, so a debugger's read is the guest's.
        let v = {
            let s = self.state.lock();
            match offset & !3 {
                CTL => s.ctl,
                STA => s.sta(),
                DMAC => s.dmac,
                RNG1 => s.rng[0],
                DAT1 => s.dat[0],
                RNG2 => s.rng[1],
                DAT2 => s.dat[1],
                _ => 0,
            }
        };
        let bytes = (v >> ((offset & 3) * 8)).to_le_bytes();
        dst.copy_from_slice(&bytes[..dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.is_empty() || src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if offset & 3 != 0 {
            return Ok(());
        }
        let mut v = 0u32;
        for (i, b) in src.iter().enumerate() {
            v |= u32::from(*b) << (i * 8);
        }
        {
            let mut s = self.state.lock();
            match offset {
                CTL => {
                    if v & CTL_CLRF1 != 0 {
                        s.fifo.clear();
                    }
                    s.ctl = v & CTL_STORED;
                }
                STA => {
                    if v & STA_WERR1 != 0 {
                        s.werr = false;
                    }
                }
                DMAC => s.dmac = v & DMAC_STORED,
                RNG1 => s.rng[0] = v,
                DAT1 => s.dat[0] = v,
                FIF1 => {
                    if s.fifo.len() < FIFO_DEPTH {
                        s.fifo.push_back(v);
                    } else {
                        s.werr = true;
                    }
                }
                RNG2 => s.rng[1] = v,
                DAT2 => s.dat[1] = v,
                _ => {}
            }
            s.drain();
        }
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
            .with_widths(Width::U8, Width::U32)
            .with_natural_alignment(true)
    }
}

/// The PWM block.
#[derive(Debug)]
pub struct Pwm {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Default for Pwm {
    fn default() -> Pwm {
        Pwm::with_defaults()
    }
}

impl Pwm {
    /// A block in its reset state.
    #[must_use]
    pub fn with_defaults() -> Pwm {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            dreq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Pwm { regs, region }
    }

    /// Build one from machine-description properties. It takes none.
    ///
    /// # Errors
    ///
    /// If any property was given at all.
    pub fn new(props: &Props) -> Result<Pwm> {
        props.reader().finish()?;
        Ok(Pwm::with_defaults())
    }

    /// Whether the DMA request is asserted.
    #[must_use]
    pub fn dreq_asserted(&self) -> bool {
        self.regs.state.lock().dreq()
    }
}

/// The `bcm2835.pwm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 PWM: two channels' registers, the shared FIFO and its DMA request",
    properties: &[],
    construct: |props| Ok(Box::new(Pwm::new(props)?)),
};

impl Device for Pwm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset();
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != DREQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the PWM block drives one pin, `dreq`"),
            });
        }
        *self.regs.dreq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        for v in [s.ctl, s.dmac, s.rng[0], s.rng[1], s.dat[0], s.dat[1]] {
            w.write_u32(v)?;
        }
        w.write_bool(s.werr)?;
        w.write_seq_len(s.fifo.len() as u64)?;
        for v in &s.fifo {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.ctl = r.read_u32()? & CTL_STORED;
        s.dmac = r.read_u32()? & DMAC_STORED;
        s.rng = [r.read_u32()?, r.read_u32()?];
        s.dat = [r.read_u32()?, r.read_u32()?];
        s.werr = r.read_bool()?;
        let n = r.read_seq_len(4)? as usize;
        if n > FIFO_DEPTH {
            return Err(Error::State(String::from("the PWM FIFO holds 8 words")));
        }
        for _ in 0..n {
            s.fifo.push_back(r.read_u32()?);
        }
        *self.regs.state.lock() = s;
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Pwm {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pwm::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(DREQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use alloc::vec::Vec;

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

    fn block() -> (Pwm, Arc<Probe>) {
        let p = Pwm::with_defaults();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        p.connect(DREQ_PIN, WireSource::new(wire, id)).unwrap();
        (p, probe)
    }

    fn w(p: &Pwm, off: u64, v: u32) {
        p.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(p: &Pwm, off: u64) -> u32 {
        let mut b = [0u8; 4];
        p.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn registers_come_out_of_reset_with_the_document_values() {
        let (p, _) = block();
        assert_eq!(r(&p, STA), STA_EMPT1);
        assert_eq!(r(&p, DMAC), 0x0707);
        assert_eq!(r(&p, RNG1), 32);
        assert_eq!(r(&p, RNG2), 32);
        w(&p, DAT2, 7);
        assert_eq!(r(&p, DAT2), 7);
        assert_eq!(r(&p, FIF1), 0, "write-only");
    }

    #[test]
    fn an_idle_fifo_fills_then_errors_and_clears() {
        let (p, _) = block();
        for i in 0..9 {
            w(&p, FIF1, i);
        }
        assert_eq!(r(&p, STA) & (STA_FULL1 | STA_WERR1), STA_FULL1 | STA_WERR1);
        w(&p, STA, STA_WERR1);
        assert_eq!(r(&p, STA) & STA_WERR1, 0);
        w(&p, CTL, CTL_CLRF1);
        assert_eq!(r(&p, STA), STA_EMPT1);
        assert_eq!(r(&p, CTL), 0, "CLRF reads zero");
    }

    #[test]
    fn an_enabled_fifo_channel_drains_and_dreq_follows_the_threshold() {
        let (p, probe) = block();
        w(&p, DMAC, DMAC_ENAB | 0x0707);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        for i in 0..7 {
            w(&p, FIF1, i);
        }
        assert_eq!(probe.level.load(Ordering::Relaxed), 0, "seven queued");
        w(&p, CTL, CTL_PWEN1 | CTL_USEF1);
        assert_eq!(r(&p, STA), STA_EMPT1 | STA_STA1);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert!(p.dreq_asserted());
    }

    fn snapshot(p: &Pwm) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("pwm", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("pwm", CLASS_NAME, STATE_VERSION).unwrap();
            p.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (p, _) = block();
        w(&p, CTL, 0x0101);
        w(&p, RNG1, 1024);
        w(&p, FIF1, 0xdead_beef);
        w(&p, DMAC, DMAC_ENAB | 0x0304);
        let bytes = snapshot(&p);
        let (back, probe) = block();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("pwm", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let want = p.regs.state.lock().clone();
        assert_eq!(*back.regs.state.lock(), want);
        assert_eq!(snapshot(&back), bytes);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    }
}
