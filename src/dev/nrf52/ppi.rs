//! The nRF52 Programmable Peripheral Interconnect (`nrf.ppi`; nRF52832 PS
//! v1.4 §22, nRF52840 PS v1.7 §6.16).
//!
//! Thirty-two channels, each an event address (`EEP`) and a task address
//! (`TEP`), plus a second task address per channel (`FORK.TEP`). When the
//! event a channel names occurs and the channel is enabled in `CHEN`, the
//! PPI writes the task register — "without any CPU involvement". Channels 0
//! to 19 are the firmware's to program; 20 to 31 are wired at the factory
//! (the PS's "Pre-programmed channels" table, reproduced in [`FIXED`]) and
//! only their enable and their fork are writable. Six channel groups
//! (`CHG[n]`) enable or disable a set of channels at once through
//! `TASKS_CHG[n].EN` / `.DIS`, which are themselves tasks a channel can
//! trigger.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x000 + 8n`, `0x004 + 8n` | `TASKS_CHG[n].EN`, `.DIS` |
//! | `0x500`, `0x504`, `0x508` | `CHEN`, `CHENSET`, `CHENCLR` |
//! | `0x510 + 8n`, `0x514 + 8n` | `CH[n].EEP`, `CH[n].TEP`, n < 20 |
//! | `0x800 + 4n` | `CHG[n]` |
//! | `0x910 + 4n` | `FORK[n].TEP` |
//!
//! # How an event gets here
//!
//! The PPI publishes a [`Fabric`] as [`ExportId::NRF_EVENTS`]; every
//! peripheral whose machine-file object says `ppi = ppi` holds it and hands it
//! the absolute address of each event it raises (`dev::nrf52::periph`). The
//! fabric matches the address against every enabled channel's `EEP` and, as a
//! bus master on the object's `space`, writes 1 to each matching `TEP` and
//! `FORK.TEP` — exactly the store a CPU would make, so a task reached through
//! the PPI and one reached by firmware are the same code path, and a `TEP`
//! that names a register of a block that is not modelled is a bus error the
//! PPI ignores, as the hardware would.
//!
//! The PS gives one PPI hop a latency of a few 16 MHz cycles; here the task
//! is written at the instant of the event. Tasks a task's own events trigger
//! in turn are queued, not nested ([`Fabric::event`]), so the order is the
//! order the events happened in and a channel loop cannot recurse.
//!
//! Sources: the PS sections above, cross-checked against `nrf52.svd` and
//! `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, © Nordic Semiconductor ASA). No
//! emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, Export, ExportId, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::space::{AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "nrf.ppi";
const STATE_VERSION: u32 = 1;

/// How many channels there are.
pub const CHANNELS: usize = 32;
/// How many of them firmware programs.
pub const PROGRAMMABLE: usize = 20;
/// How many channel groups there are.
pub const GROUPS: usize = 6;

const CHEN: u32 = 0x500;
const CHENSET: u32 = 0x504;
const CHENCLR: u32 = 0x508;
const CH: u32 = 0x510;
const CHG: u32 = 0x800;
const FORK: u32 = 0x910;

/// How many tasks one event may cascade into before the rest are dropped:
/// two channels that trigger each other's events would otherwise never end.
const CASCADE_LIMIT: usize = 4096;

/// Channels 20–31: event and task address, from the PS's "Pre-programmed
/// channels" table — the RADIO's timing glue to TIMER0, RTC0, CCM and AAR.
pub const FIXED: [(u32, u32); CHANNELS - PROGRAMMABLE] = [
    (0x4000_8140, 0x4000_1000), // TIMER0 COMPARE[0] -> RADIO TXEN
    (0x4000_8140, 0x4000_1004), // TIMER0 COMPARE[0] -> RADIO RXEN
    (0x4000_8144, 0x4000_1010), // TIMER0 COMPARE[1] -> RADIO DISABLE
    (0x4000_1128, 0x4000_f000), // RADIO BCMATCH     -> AAR START
    (0x4000_1100, 0x4000_f000), // RADIO READY       -> CCM KSGEN
    (0x4000_1104, 0x4000_f004), // RADIO ADDRESS     -> CCM CRYPT
    (0x4000_1104, 0x4000_8044), // RADIO ADDRESS     -> TIMER0 CAPTURE[1]
    (0x4000_110c, 0x4000_8048), // RADIO END         -> TIMER0 CAPTURE[2]
    (0x4000_b140, 0x4000_1000), // RTC0 COMPARE[0]   -> RADIO TXEN
    (0x4000_b140, 0x4000_1004), // RTC0 COMPARE[0]   -> RADIO RXEN
    (0x4000_b140, 0x4000_800c), // RTC0 COMPARE[0]   -> TIMER0 CLEAR
    (0x4000_b140, 0x4000_8000), // RTC0 COMPARE[0]   -> TIMER0 START
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    chen: u32,
    eep: [u32; PROGRAMMABLE],
    tep: [u32; PROGRAMMABLE],
    fork: [u32; CHANNELS],
    chg: [u32; GROUPS],
}

impl State {
    const RESET: State = State {
        chen: 0,
        eep: [0; PROGRAMMABLE],
        tep: [0; PROGRAMMABLE],
        fork: [0; CHANNELS],
        chg: [0; GROUPS],
    };

    fn eep(&self, ch: usize) -> u32 {
        if ch < PROGRAMMABLE {
            self.eep[ch]
        } else {
            FIXED[ch - PROGRAMMABLE].0
        }
    }

    fn tep(&self, ch: usize) -> u32 {
        if ch < PROGRAMMABLE {
            self.tep[ch]
        } else {
            FIXED[ch - PROGRAMMABLE].1
        }
    }

    /// The task addresses an event at `addr` writes, in channel order.
    fn targets(&self, addr: u32) -> Vec<u32> {
        let mut out = Vec::new();
        for ch in 0..CHANNELS {
            if self.chen & (1 << ch) == 0 || self.eep(ch) != addr {
                continue;
            }
            for tep in [self.tep(ch), self.fork[ch]] {
                if tep != 0 {
                    out.push(tep);
                }
            }
        }
        out
    }
}

#[derive(Debug, Default)]
struct Queue {
    pending: VecDeque<u32>,
    busy: bool,
}

/// The PPI as the peripherals see it: where an event is reported.
pub struct Fabric {
    state: Mutex<State>,
    queue: Mutex<Queue>,
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
}

impl fmt::Debug for Fabric {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Fabric")
            .field("state", &self.state.try_lock().map(|s| *s))
            .finish_non_exhaustive()
    }
}

impl Fabric {
    fn new() -> Fabric {
        Fabric {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            queue: Mutex::with_rank(LockRank::WIRE, Queue::default()),
            bus: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    /// The event at absolute address `addr` happened: write 1 to every task
    /// an enabled channel connects to it.
    ///
    /// Called with no lock held. An event raised while the tasks of an
    /// earlier one are being written is queued behind it and handled by the
    /// outermost call, so the cascade is a loop rather than a recursion.
    pub fn event(&self, addr: u32) {
        {
            let mut q = self.queue.lock();
            q.pending.push_back(addr);
            if q.busy {
                return;
            }
            q.busy = true;
        }
        let bus = self
            .bus
            .lock()
            .clone()
            .and_then(|(bus, requester)| Some((bus.upgrade()?, requester)));
        let mut written = 0;
        loop {
            let next = {
                let mut q = self.queue.lock();
                let next = if written < CASCADE_LIMIT { q.pending.pop_front() } else { None };
                if next.is_none() {
                    q.pending.clear();
                    q.busy = false;
                }
                next
            };
            let Some(addr) = next else {
                return;
            };
            let targets = self.state.lock().targets(addr);
            for tep in targets {
                written += 1;
                if let Some((bus, requester)) = &bus {
                    // A task nobody decodes is a bus error, and the PPI has
                    // nowhere to report one.
                    let attrs = MemAttrs::DEFAULT.with_requester(*requester);
                    let _ = bus.write(u64::from(tep), Width::U32, 1, attrs);
                }
            }
        }
    }

    fn read(&self, offset: u32) -> u32 {
        let s = self.state.lock();
        match offset {
            CHEN | CHENSET | CHENCLR => s.chen,
            CH..CHG if ((offset - CH) / 8) < PROGRAMMABLE as u32 => {
                let ch = ((offset - CH) / 8) as usize;
                if (offset - CH).is_multiple_of(8) { s.eep[ch] } else { s.tep[ch] }
            }
            CHG..0x818 => s.chg[((offset - CHG) / 4) as usize],
            FORK..0x990 => s.fork[((offset - FORK) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, offset: u32, value: u32, debug: bool) {
        let mut s = self.state.lock();
        match offset {
            0..0x30 => {
                // TASKS_CHG[n].EN / .DIS; a debugger's write starts nothing.
                if value & 1 != 0 && !debug {
                    let group = s.chg[(offset / 8) as usize];
                    if offset.is_multiple_of(8) {
                        s.chen |= group;
                    } else {
                        s.chen &= !group;
                    }
                }
            }
            CHEN => s.chen = value,
            CHENSET => s.chen |= value,
            CHENCLR => s.chen &= !value,
            CH..CHG if ((offset - CH) / 8) < PROGRAMMABLE as u32 => {
                let ch = ((offset - CH) / 8) as usize;
                if (offset - CH).is_multiple_of(8) {
                    s.eep[ch] = value;
                } else {
                    s.tep[ch] = value;
                }
            }
            CHG..0x818 => s.chg[((offset - CHG) / 4) as usize] = value,
            FORK..0x990 => s.fork[((offset - FORK) / 4) as usize] = value,
            _ => {}
        }
    }
}

struct Regs(Arc<Fabric>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("ppi.regs")
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let bytes = self.0.read((offset & !3) as u32).to_le_bytes();
        let at = (offset & 3) as usize;
        for (i, b) in dst.iter_mut().enumerate() {
            *b = bytes.get(at + i).copied().unwrap_or(0);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let mut word = [0u8; 4];
        let n = src.len().min(4);
        word[..n].copy_from_slice(&src[..n]);
        self.0.write((offset & !3) as u32, u32::from_le_bytes(word), attrs.debug);
        Ok(())
    }
}

/// The `nrf.ppi` device.
#[derive(Debug)]
pub struct Ppi {
    fabric: Arc<Fabric>,
    regs: RegionRef,
}

impl Ppi {
    /// Build the device. It takes no properties; give its object `space = mem`
    /// so it can write the tasks it starts.
    ///
    /// # Errors
    ///
    /// For a property given.
    pub fn new(props: &Props) -> Result<Ppi> {
        props.reader().finish()?;
        let fabric = Arc::new(Fabric::new());
        let regs = Arc::new(Region::io(
            "ppi",
            super::periph::BLOCK_BYTES,
            Arc::new(Regs(Arc::clone(&fabric))) as Arc<dyn MemOps>,
        ));
        Ok(Ppi { fabric, regs })
    }

    /// The fabric, for a test that builds its own blocks.
    #[must_use]
    pub fn fabric(&self) -> &Arc<Fabric> {
        &self.fabric
    }

    /// Point the PPI at the space it writes tasks into.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.fabric.bus.lock() = Some((Arc::downgrade(space), requester));
    }
}

impl Device for Ppi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.fabric.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.fabric.state.lock();
        w.write_u32(s.chen)?;
        for v in s.eep.iter().chain(&s.tep).chain(&s.fork).chain(&s.chg) {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.chen = r.read_u32()?;
        for v in s
            .eep
            .iter_mut()
            .chain(s.tep.iter_mut())
            .chain(s.fork.iter_mut())
            .chain(s.chg.iter_mut())
        {
            *v = r.read_u32()?;
        }
        *self.fabric.state.lock() = s;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.regs))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == ExportId::NRF_EVENTS).then(|| {
            Export::Opaque(Arc::clone(&self.fabric) as Arc<dyn core::any::Any + Send + Sync>)
        })
    }
}

impl Instance for Ppi {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(space) = ctx.space() {
            self.attach_bus(space, ctx.requester());
        }
        Ok(())
    }
}

/// The `nrf.ppi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 PPI: 32 event-to-task channels (12 pre-programmed), forks and six channel groups",
    properties: &[],
    construct: |props| Ok(Box::new(Ppi::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If the name is taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ppi::new(props)?)))
}

/// What the validator should know about `nrf.ppi`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    alloc::vec![ClassSchema::new(CLASS_NAME).region("").region("regs")]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ppi() -> Ppi {
        Ppi::new(&Props::new()).unwrap()
    }

    #[test]
    fn channels_match_enabled_events_and_fork() {
        let p = ppi();
        let f = p.fabric();
        f.write(CH, 0x4000_8140, false);
        f.write(CH + 4, 0x4000_6000, false);
        f.write(FORK, 0x4000_6030, false);
        assert!(f.state.lock().targets(0x4000_8140).is_empty(), "disabled");
        f.write(CHENSET, 1, false);
        assert_eq!(f.state.lock().targets(0x4000_8140), [0x4000_6000, 0x4000_6030]);
        // A group's EN and DIS tasks.
        f.write(CHG + 4, 0b11 << 20, false);
        f.write(8, 1, false);
        assert_eq!(f.read(CHEN), 1 | 0b11 << 20);
        assert_eq!(f.state.lock().targets(0x4000_8140).len(), 4, "channels 20 and 21 are fixed");
        f.write(12, 1, false);
        assert_eq!(f.read(CHEN), 1);
        // The pre-programmed channels' end points are not registers.
        f.write(CH + 8 * 20, 0x1234, false);
        assert_eq!(f.state.lock().eep(20), 0x4000_8140);
    }

    #[test]
    fn a_snapshot_round_trips() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let a = ppi();
        a.fabric.write(CHENSET, 0x8000_0003, false);
        a.fabric.write(CH + 8, 0x4000_b140, false);
        a.fabric.write(FORK + 4 * 31, 0x4000_9000, false);
        a.fabric.write(CHG + 20, 7, false);
        let mut shape = MachineShape::new();
        shape.add_device("dev", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        a.save(&mut w.chunk("dev", CLASS_NAME, STATE_VERSION).unwrap()).unwrap();
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader.load("dev", CLASS_NAME, STATE_VERSION, &Migrations::new()).unwrap();
        let b = ppi();
        b.load(&mut chunk.reader()).unwrap();
        let saved = *a.fabric.state.lock();
        assert_eq!(saved, *b.fabric.state.lock());
    }
}
