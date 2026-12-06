//! An Intel 82093AA I/O APIC.
//!
//! # Sources
//!
//! * *Intel 82093AA I/O Advanced Programmable Interrupt Controller (IOAPIC)*
//!   datasheet, order 290566-001. The two-register memory window (§3.1), the
//!   identification, version and arbitration registers (§3.2.1-§3.2.3) and the
//!   redirection table with its remote IRR, trigger mode, polarity and mask
//!   (§3.2.4) all come from it.
//! * *Intel 64 and IA-32 Architectures Software Developer's Manual*, Volume 3A,
//!   §10.6.2, for the destination modes the redirection entry's destination
//!   field is interpreted in — they are the message's, not this part's.
//!
//! **No emulator source was consulted** (`CLAUDE.md`, provenance).
//!
//! # What it does
//!
//! It is a fan-in with a lookup table. Twenty-four interrupt input pins, one
//! 64-bit redirection entry each, and every entry says which vector to send and
//! which processors to send it to. There is no priority resolver and no
//! in-service register: the part turns a *pin* into a *message* and the local
//! APIC that receives it does the deciding.
//!
//! The one piece of state it keeps per interrupt is **remote IRR**, and it
//! exists for level-triggered lines. An edge is an event and is forwarded once.
//! A level is a condition, and forwarding it repeatedly while the device is
//! still asserting would flood the processor — so the entry latches remote IRR
//! when it sends, and clears it when the processor writes its end-of-interrupt
//! register for that vector. If the line is *still* asserted then, the entry
//! sends again, which is exactly what a shared PCI interrupt needs.
//!
//! # The wire contract
//!
//! A device must not invent a level for an input pin (`ROADMAP.md` §4.3), and
//! a level-triggered redirection entry is where that bug would live: an entry
//! unmasked while its line is already high must deliver, and an entry whose
//! line was never driven must not. So each pin keeps a [`FanIn`] over its
//! sources, an undriven pin sits low because that is what a fresh `FanIn`
//! holds, and *every* recomputation runs from the pin levels rather than from a
//! remembered decision.
//!
//! **A net here carries an assertion, not a voltage**, which is what decides
//! the entry's input pin polarity bit: it is recorded and reported and it is
//! *not* applied to the pin level. The reasoning is written out on
//! `ENTRY_ACTIVE_LOW` below, and it is the difference between a board that
//! boots and one whose processor stops retiring instructions the moment a
//! driver unmasks a PCI interrupt.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink};
use crate::dev::pc::apic::bus::{self, ApicBus, Delivery, EoiSink, Message, Shorthand};
use crate::machine::realize::Instance;
use crate::machine::validate::ClassSchema;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "pc.ioapic";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register window answers.
///
/// Two registers sixteen bytes apart (82093AA §3.1), which the part decodes in
/// a 32-byte window.
pub const REGISTER_WINDOW_LEN: u64 = 0x20;

/// The page the register window sits at on a PC when firmware has not moved it.
pub const DEFAULT_BASE: u64 = 0xfec0_0000;

/// How many interrupt inputs an 82093AA has.
pub const INPUTS: usize = 24;

/// The version this part reports (82093AA §3.2.2).
const VERSION: u32 = 0x11;

/// The index register, at offset 0 of the window.
const IOREGSEL: u64 = 0x00;
/// The data window, at offset 0x10.
const IOWIN: u64 = 0x10;

/// Indirect register 0: the identification register.
const IDX_ID: u8 = 0x00;
/// Indirect register 1: version, and the highest redirection entry.
const IDX_VERSION: u8 = 0x01;
/// Indirect register 2: the arbitration identification register.
const IDX_ARB: u8 = 0x02;
/// Indirect register 0x10: the first of the redirection table's two-word
/// entries.
const IDX_REDIR: u8 = 0x10;

/// A redirection entry's mask bit (bit 16).
const ENTRY_MASK: u64 = 1 << 16;
/// Its trigger mode bit (bit 15): set is level.
const ENTRY_LEVEL: u64 = 1 << 15;
/// Its remote IRR (bit 14), read-only to software.
const ENTRY_REMOTE_IRR: u64 = 1 << 14;
/// Its input pin polarity (bit 13): set is active low.
///
/// **Recorded and reported, and deliberately not applied to the pin level.**
/// The datasheet's bit describes the *electrical* sense of a physical pin
/// (82093AA §3.2.4), and the pins this part is given are `core::wire` nets,
/// which carry an **assertion**: a fresh `FanIn` holds every source low,
/// `Resolve::Or` resolves an idle net low, and `ROADMAP.md` §4.3 states
/// outright that an undriven wire sits low. Every driver in this tree agrees —
/// `q35.lpc` reads `PIRQ[n]#`, an active-low pin on the silicon, as asserted
/// when its net is *high*, and `dev/ppu` says the same of a 6502's `/NMI`.
///
/// So exclusive-oring this bit into the resolved net level does not model an
/// active-low input; it makes one impossible. Nothing on any board here can
/// hold a net high at idle, so an entry a guest programs active low is
/// asserted from the instant it is unmasked — and for a level-triggered entry
/// that is not one spurious interrupt but an unbounded stream of them, because
/// remote IRR clears on every end-of-interrupt and the condition is still true
/// (§3.2.4). The processor stops retiring instructions.
///
/// That is not hypothetical. PCI Local Bus 3.0 §2.2.6 makes `INTA#`-`INTD#`
/// level-sensitive and active low, so a kernel programs *every* PCI interrupt's
/// redirection entry that way, and `irq_startup()` unmasking the entry
/// `_PRT` named was where `machines/q35-linux.machine` stopped booting.
///
/// A board that genuinely needs an inverted input says so once, with the
/// `wire.not` §4.3 ships, which is where an inversion belongs.
const ENTRY_ACTIVE_LOW: u64 = 1 << 13;
/// Its delivery status (bit 12), read-only and always idle here.
const ENTRY_DELIVERY_STATUS: u64 = 1 << 12;
/// Its destination mode (bit 11): set is logical.
const ENTRY_LOGICAL: u64 = 1 << 11;

/// Which bits of an entry software may change.
///
/// Written out a field at a time, because the two the driver may *not* change
/// sit in the middle of the ones it may: delivery status and remote IRR are the
/// part's. Bits 17-55 are reserved and read back as zero; 63-56 are the
/// destination.
const ENTRY_WRITABLE: u64 = 0xff00_0000_0000_0000
    | ENTRY_MASK
    | ENTRY_LEVEL
    | ENTRY_ACTIVE_LOW
    | ENTRY_LOGICAL
    // The delivery mode, bits 10-8, and the vector, bits 7-0.
    | 0x0000_07ff;

/// The invariant the field-at-a-time form above could silently lose: neither
/// bit the part owns may be writable.
const _: () = assert!(ENTRY_WRITABLE & (ENTRY_DELIVERY_STATUS | ENTRY_REMOTE_IRR) == 0);

/// A redirection entry as it comes out of reset: masked, and nothing else
/// (82093AA §3.2.4).
const ENTRY_RESET: u64 = ENTRY_MASK;

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The identification register's ID field, bits 24-27.
    id: u8,
    /// The index register: which indirect register the data window reaches.
    select: u8,
    /// The redirection table.
    redir: Vec<u64>,
    /// What each input pin is doing, as its net resolved it. One bit per
    /// input, and **not** the same thing as a pending request: an
    /// edge-triggered line that has already been forwarded is still high.
    pins: u32,
}

impl State {
    /// A part with `inputs` interrupt inputs, out of reset.
    fn new(id: u8, inputs: usize) -> State {
        State {
            id,
            select: 0,
            redir: alloc::vec![ENTRY_RESET; inputs],
            pins: 0,
        }
    }

    /// Whether input `index` is asserting.
    ///
    /// The net's own level, and not the net's level exclusive-ored with the
    /// entry's polarity bit — see `ENTRY_ACTIVE_LOW` for why the bit is
    /// recorded rather than applied.
    fn asserted(&self, index: usize) -> bool {
        self.pins & (1 << index) != 0
    }

    /// The message entry `index` would send.
    fn message(&self, index: usize) -> Message {
        let entry = self.redir[index];
        Message {
            vector: entry as u8,
            delivery: Delivery(((entry >> 8) & 7) as u8),
            logical: entry & ENTRY_LOGICAL != 0,
            dest: (entry >> 56) as u8,
            level_triggered: entry & ENTRY_LEVEL != 0,
            assert: true,
        }
    }

    /// Decide what entry `index` should do now, given the pin level it can see.
    ///
    /// `rising` says whether this call is being made because the input just
    /// went from idle to asserted, which is the only thing an edge-triggered
    /// entry reacts to. Everything else — a write to the entry, an
    /// end-of-interrupt, a snapshot load — is a *re-evaluation*, and a
    /// re-evaluation may only send for a level-triggered entry, whose
    /// condition is still true by inspection.
    fn evaluate(&mut self, index: usize, rising: bool) -> Option<Message> {
        let entry = self.redir[index];
        if entry & ENTRY_MASK != 0 {
            return None;
        }
        if entry & ENTRY_LEVEL != 0 {
            if !self.asserted(index) || entry & ENTRY_REMOTE_IRR != 0 {
                return None;
            }
            self.redir[index] |= ENTRY_REMOTE_IRR;
            Some(self.message(index))
        } else {
            rising.then(|| self.message(index))
        }
    }
}

/// The register window, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// The bus messages go out on and end-of-interrupt broadcasts come back
    /// from.
    bus: Arc<ApicBus>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish(),
            None => s.field("state", &"<in use>").finish(),
        }
    }
}

impl Registers {
    /// Put every message on the bus. **Never called with the state lock held**:
    /// a delivery lands in a local APIC that takes its own state lock and
    /// drives its processor's pin, and that processor may be the one whose
    /// register write got us here (`CLAUDE.md`, re-entrancy).
    fn send(&self, messages: &[Message]) {
        for message in messages {
            self.bus.deliver(*message, None, Shorthand::Dest);
        }
    }

    /// Drive one input pin.
    fn set_pin(&self, index: usize, high: bool) {
        let messages = {
            let mut state = self.state.lock();
            if index >= state.redir.len() {
                return;
            }
            let was = state.asserted(index);
            let bit = 1u32 << index;
            if high {
                state.pins |= bit;
            } else {
                state.pins &= !bit;
            }
            let rising = state.asserted(index) && !was;
            state
                .evaluate(index, rising)
                .into_iter()
                .collect::<Vec<_>>()
        };
        self.send(&messages);
    }

    /// Read one indirect register.
    fn read_indirect(&self, state: &State, index: u8) -> u32 {
        match index {
            IDX_ID => u32::from(state.id) << 24,
            // Bits 0-7 the version, bits 16-23 the number of redirection
            // entries less one (82093AA §3.2.2).
            IDX_VERSION => VERSION | ((state.redir.len() as u32 - 1) << 16),
            // The arbitration ID. On a part with no APIC bus to arbitrate for
            // it simply mirrors the ID, which is what a power-up value of the
            // ID does anyway.
            IDX_ARB => u32::from(state.id) << 24,
            _ => {
                let offset = index.wrapping_sub(IDX_REDIR) as usize;
                let entry = offset / 2;
                if index < IDX_REDIR || entry >= state.redir.len() {
                    // "Undefined" in the datasheet. Zero, because an emulator
                    // does not get to be undefined and a driver sizing the
                    // table by reading past it should see nothing.
                    return 0;
                }
                let word = state.redir[entry];
                if offset.is_multiple_of(2) {
                    word as u32
                } else {
                    (word >> 32) as u32
                }
            }
        }
    }

    /// Write one indirect register, reporting any message it set off.
    fn write_indirect(&self, state: &mut State, index: u8, value: u32) -> Option<Message> {
        match index {
            IDX_ID => {
                // Four bits: "the APIC ID serves as a physical name" and the
                // 82093AA carries it in bits 27:24 (§3.2.1).
                state.id = ((value >> 24) & 0x0f) as u8;
                None
            }
            // Version and arbitration are read-only.
            IDX_VERSION | IDX_ARB => None,
            _ => {
                let offset = index.wrapping_sub(IDX_REDIR) as usize;
                let entry = offset / 2;
                if index < IDX_REDIR || entry >= state.redir.len() {
                    return None;
                }
                let shift = if offset.is_multiple_of(2) { 0 } else { 32 };
                let half = 0xffff_ffffu64 << shift;
                let writable = ENTRY_WRITABLE & half;
                state.redir[entry] =
                    (state.redir[entry] & !writable) | ((u64::from(value) << shift) & writable);
                // Unmasking a level-triggered entry whose line is already
                // asserted has to deliver: the condition was true the whole
                // time and nothing else will ever announce it.
                state.evaluate(entry, false)
            }
        }
    }
}

impl EoiSink for Registers {
    /// A processor has finished with `vector`.
    ///
    /// Every level-triggered entry carrying that vector drops its remote IRR,
    /// and any whose line is still asserted sends again — which is the whole
    /// reason level-triggered entries have the bit.
    fn eoi(&self, vector: u8) {
        let messages = {
            let mut state = self.state.lock();
            let mut out = Vec::new();
            for index in 0..state.redir.len() {
                let entry = state.redir[index];
                if entry & ENTRY_LEVEL == 0
                    || entry & ENTRY_REMOTE_IRR == 0
                    || entry as u8 != vector
                {
                    continue;
                }
                state.redir[index] &= !ENTRY_REMOTE_IRR;
                out.extend(state.evaluate(index, false));
            }
            out
        };
        self.send(&messages);
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        let state = self.state.lock();
        let value = match offset {
            IOREGSEL => u32::from(state.select),
            IOWIN => self.read_indirect(&state, state.select),
            // The window decodes two registers and nothing between them. A
            // debug read is no different: there is nothing there either way.
            _ => return Err(BusError::BadAccess),
        };
        let _ = attrs;
        let bytes = value.to_le_bytes();
        *a = bytes[0];
        *b = bytes[1];
        *c = bytes[2];
        *d = bytes[3];
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // There is no harmless write. The index register is half of a
            // two-step protocol the guest is in the middle of, and the data
            // window unmasks interrupts (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        let value = u32::from_le_bytes([*a, *b, *c, *d]);
        let message = {
            let mut state = self.state.lock();
            match offset {
                IOREGSEL => {
                    state.select = value as u8;
                    None
                }
                IOWIN => {
                    let index = state.select;
                    self.write_indirect(&mut state, index, value)
                }
                _ => return Err(BusError::BadAccess),
            }
        };
        if let Some(message) = message {
            self.send(&[message]);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // 32 bits, naturally aligned: the part decodes two Dword registers
        // (82093AA §3.1), and a byte write to half an index would be a cycle
        // the chip does not claim.
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An Intel 82093AA I/O APIC.
#[derive(Debug)]
pub struct IoApic {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The device's own references to its input pins. A net holds only weak
    /// ones, so something has to keep them alive.
    pins: Mutex<Vec<Arc<InputPin>>>,
    /// The ID a reset restores, which is strapped on real silicon.
    reset_id: u8,
    /// How many interrupt inputs this part has.
    inputs: usize,
}

/// One interrupt input pin.
///
/// The [`FanIn`] is why this is one object per line: several devices may
/// wire-OR onto one input, which is what a shared PCI interrupt is, and a pin
/// told "low" must know whether some other driver is still asserting before it
/// withdraws.
#[derive(Debug)]
struct InputPin {
    regs: Arc<Registers>,
    index: usize,
    inputs: FanIn,
}

impl WireSink for InputPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        self.regs.set_pin(self.index, high);
    }
}

impl IoApic {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `id` or `inputs` is
    /// out of range, or if a property this class does not know was given.
    pub fn new(props: &Props) -> Result<IoApic> {
        let mut r = props.reader();
        let id = u8::try_from(r.or_range::<u64>("id", 0, 0..=15)?).unwrap_or(0);
        let inputs = r.or_range::<u64>("inputs", INPUTS as u64, 1..=INPUTS as u64)? as usize;
        let name = r.or_str("bus", bus::DEFAULT_NAME)?.to_string();
        r.finish()?;
        let bus = bus::attach(props, &name)?;
        Ok(IoApic::with_bus(id, inputs, bus))
    }

    /// One in the default configuration: ID 0, twenty-four inputs, on a bus of
    /// its own.
    #[must_use]
    pub fn default_device() -> IoApic {
        IoApic::with_bus(0, INPUTS, Arc::new(ApicBus::new()))
    }

    /// One with the ID and input count given, on `bus`.
    #[must_use]
    pub fn with_bus(id: u8, inputs: usize, bus: Arc<ApicBus>) -> IoApic {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::new(id, inputs)),
            bus,
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        IoApic {
            regs,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            reset_id: id,
            inputs,
        }
    }

    /// The message bus this part sends on.
    #[must_use]
    pub fn bus(&self) -> &Arc<ApicBus> {
        &self.regs.bus
    }

    /// How many interrupt inputs it has.
    #[must_use]
    pub fn inputs(&self) -> usize {
        self.inputs
    }

    /// One redirection entry, for tests and the monitor.
    #[must_use]
    pub fn entry(&self, index: usize) -> Option<u64> {
        self.regs.state.lock().redir.get(index).copied()
    }

    /// Which input pin `port` names, if it names one.
    fn pin_number(port: &str, inputs: usize) -> Option<usize> {
        let index: usize = port.strip_prefix("irq")?.parse().ok()?;
        (index < inputs).then_some(index)
    }
}

/// The `pc.ioapic` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Intel 82093AA I/O APIC",
    properties: &[
        PropertySpec {
            name: "id",
            kind: ValueKind::Uint,
            required: false,
            summary: "the APIC ID this part is strapped to, 0-15 (default 0)",
        },
        PropertySpec {
            name: "inputs",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many interrupt inputs it has, 1-24 (default 24)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the APIC message bus this part sends on (default `apic`)",
        },
    ],
    construct: |props| Ok(Box::new(IoApic::new(props)?)),
};

impl Device for IoApic {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.regs
            .bus
            .attach_eoi(Arc::downgrade(&self.regs) as Weak<dyn EoiSink>);
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds. Every entry comes back masked, which is what a driver
        // finding an unprogrammed part expects.
        //
        // The pin levels survive, for the same reason the 8259A's do: a line
        // the board is still holding has not moved, and nothing re-announces an
        // unchanged level. Nothing is delivered here either — an entry that has
        // just been masked cannot send, and a re-evaluation after the reset
        // would be inventing an edge.
        let mut state = self.regs.state.lock();
        let pins = state.pins;
        *state = State::new(self.reset_id, self.inputs);
        state.pins = pins;
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let index = IoApic::pin_number(port, self.inputs)?;
        // The fan-in can only be built now: it is told its sources at
        // construction and no `WireId` existed when this part was made.
        //
        // Nothing seeds the pin level from it, and nothing needs to: an
        // interrupt input idles low, a fresh `FanIn` holds every source low,
        // and `State::new` agrees with both. If either default ever moves, this
        // is where the level has to be adopted — a driver idling at its own
        // default announces no change, so the wire will never say it.
        let pin = Arc::new(InputPin {
            regs: Arc::clone(&self.regs),
            index,
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: index as u32,
        })
    }

    fn connect(&self, port: &str, _source: crate::core::wire::WireSource) -> Result<()> {
        Err(Error::Config {
            at: port.to_string(),
            message: String::from(
                "an I/O APIC drives no wire: it sends messages on the APIC bus instead",
            ),
        })
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.regs.state.lock();
        w.write_u8(state.id)?;
        w.write_u8(state.select)?;
        w.write_u32(state.pins)?;
        w.write_seq_len(state.redir.len() as u64)?;
        for entry in &state.redir {
            w.write_u64(*entry)?;
        }
        Ok(())
        // The bus and the pins are the machine's wiring, not this part's state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let id = r.read_u8()?;
        let select = r.read_u8()?;
        let pins = r.read_u32()?;
        let count = r.read_seq_len(8)? as usize;
        if count != self.inputs {
            return Err(Error::State(format!(
                "snapshot has {count} redirection entries, this part has {}",
                self.inputs
            )));
        }
        let mut redir = Vec::with_capacity(count);
        for _ in 0..count {
            redir.push(r.read_u64()?);
        }
        let mut state = self.regs.state.lock();
        *state = State {
            id,
            select,
            redir,
            pins,
        };
        Ok(())
        // Nothing is delivered on the way in. A restored level-triggered entry
        // carries its own remote IRR, so the request it had already sent is
        // still recorded as sent; re-sending it here would double the interrupt
        // the snapshot was taken in the middle of.
    }
}

impl Instance for IoApic {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if the name is claimed.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is bound twice.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(IoApic::new(props)?)))
}

/// What the validator should know about `pc.ioapic`.
#[must_use]
pub fn schema() -> ClassSchema {
    use crate::machine::validate::{PortDir, PropSchema};
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("id", ValueKind::Uint).range(0, 15))
        .prop(PropSchema::new("inputs", ValueKind::Uint).range(1, INPUTS as u64))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .region("")
        .region("regs");
    for index in 0..INPUTS {
        schema = schema.port(format!("irq{index}"), PortDir::In);
    }
    schema
}

#[cfg(test)]
mod tests;
