//! The STM32L4 touch sensing controller (TSC).
//!
//! One class, `st.tsc`: the surface-charge-transfer block of the STM32L4,
//! L4+ and WB (RM0351 Rev 11 §26, RM0432 Rev 9 §31, RM0434 Rev 16 §23 — the
//! same block in all three). Firmware hands it up to eight *analog I/O
//! groups* of four pins each; in every enabled group one pin carries the
//! sampling capacitor and the others are electrodes. `START` charges the
//! electrodes and dumps their charge into the sampling capacitors, over and
//! over, until each capacitor crosses V_IH; how many transfers that took is
//! the group's count, and a finger — more capacitance on the electrode, more
//! charge per transfer — makes it **lower** (§26.3.2).
//!
//! # The register map
//!
//! RM0351 §26.6 (Table 178), word access only ("The peripheral registers can
//! be accessed by words (32-bit)"):
//!
//! | Offset | Register | Reset | What is modelled |
//! | --- | --- | --- | --- |
//! | `0x00` | `CR` | `0` | every field stored; `TSCE` and `START` run the engine, `AM`/`SYNCPOL` pick the start condition, `PGPSC`, `CTPH`, `CTPL` and the spread spectrum fields time it, `MCV` caps it; `IODEF` is storage (below) |
//! | `0x04` | `IER` | `0` | `EOAIE`, `MCEIE` |
//! | `0x08` | `ICR` | `0` | write one to clear `ISR`'s flag; reads zero |
//! | `0x0C` | `ISR` | `0` | `EOAF`, `MCEF`, read-only |
//! | `0x10` | `IOHCR` | `0xFFFF_FFFF` | storage |
//! | `0x18` | `IOASCR` | `0` | storage |
//! | `0x20` | `IOSCR` | `0` | which `Gx_IOy` is a group's sampling capacitor |
//! | `0x28` | `IOCCR` | `0` | which `Gx_IOy` are channels |
//! | `0x30` | `IOGCSR` | `0` | `GxE` (7:0) stored, `GxS` (23:16) read-only |
//! | `0x34`… | `IOGxCR` | `0` | `CNT[13:0]` of group x, read-only |
//!
//! Bit `4·(x−1) + (y−1)` of each I/O register is `Gx_IOy`. The reserved
//! words read zero and drop a write. `groups` (default 8) says how many
//! groups the part has: an STM32WB55 has seven (RM0434 §23.6.9, `G1S`…`G7S`),
//! so its `G8` bits are not stored and `IOG8CR` reads zero; `IOHCR`'s reset
//! value is `0xFFFF_FFFF` there too, reserved bits included, and those stay as
//! they reset ("must be kept at reset value").
//!
//! # An acquisition
//!
//! `START` with `TSCE` set and `AM` clear starts one at once; with `AM` set it
//! waits for the `sync` input — a falling edge when `SYNCPOL` is clear, a
//! rising edge *or a high level* when it is set (§26.6.1) — and with `TSCE`
//! clear it is dropped and reads back zero (`TSCE`: "When the touch sensing
//! controller is disabled, TSC registers settings have no effect"). Starting
//! clears every `GxS` and every counter (§26.3.8). Clearing `START` while one
//! runs cancels it with no flag set; clearing `TSCE` does too.
//!
//! The groups run in parallel. For each **enabled** group (`GxE`) the count
//! is decided at the start, from the electrodes as they then stand:
//!
//! * a group with a sampling capacitor (`IOSCR`) and at least one channel
//!   (`IOCCR`) counts the way its channels are touched (below);
//! * a group lacking either has nothing to charge its capacitor with, or no
//!   capacitor to watch, and never crosses V_IH: it runs into the max count.
//!
//! `MCV` sets the max count, 255 to 16383 (`111`, reserved, is taken as
//! 16383). If every enabled group's count is below it, the acquisition lasts
//! as long as the slowest group: every `GxS` sets, each `IOGxCR` takes its
//! count, `EOAF` sets and `START` clears. If any reaches it, the acquisition
//! stops at that transfer: the groups that finished earlier have their `GxS`
//! and counts, the others read the max count with `GxS` clear, and **both**
//! `EOAF` and `MCEF` set — §26.3.6: "the ongoing acquisition is stopped and
//! the end of acquisition (EOAF bit) and max count error (MCEF bit) flags are
//! both set", and §26.6.4's `EOAF` "(… or when a max count error is
//! detected)". A firmware polling `EOAF` sees the error end its wait.
//!
//! No enabled group at all ends the acquisition one tick after it starts
//! with `EOAF` alone: there is no counter whose crossing it waits for, and the
//! manual does not say what the silicon does with that.
//!
//! `irq` is high while `ISR & IER` is non-zero (§26.5).
//!
//! # Time
//!
//! The block is clocked by HCLK (§26.3.3) and the machine file gives it that
//! domain; one tick is one HCLK cycle, and the device is lazily advanced like
//! every other timed block here: the acquisition's end is its next event, and
//! nothing reads a host clock. One charge transfer is, per Figure 186:
//!
//! ```text
//! (CTPH + 1) · 2^PGPSC      pulse high, charging CX            (§26.6.1)
//! + SSE ? (SSD + 1) · 2^SSPSC / 2 : 0
//!                           the spread spectrum's mean stretch of the pulse
//! + 1                       dead time                            (§26.3.4)
//! + (CTPL + 1) · 2^PGPSC    pulse low, charge transfer
//! + 1                       dead time, then the CS read
//! ```
//!
//! HCLK cycles, and an acquisition is the slowest group's transfers times
//! that — the max count's, on an error. The spread spectrum really adds a
//! sawtooth of 0…SSD+1 SSCLK periods to successive pulses (Figure 187); its
//! mean is what is charged here, which keeps the total within one transfer of
//! the real one and leaves out nothing a firmware's timeout can see. The
//! discharge before an acquisition is the firmware's own (`IODEF` low and a
//! delay), so it costs nothing here.
//!
//! # What touches the electrodes
//!
//! Nothing in the machine: the fingers are [`Electrodes`], a **host object**
//! named by the `port` property (default `"tsc"`) and touched through the
//! record/replay seam ([`touch`]), as `samd51.adc`'s PTC is (`ptc`). Each of
//! the 32 channel I/Os `Gx_IOy` has a *level* — 0 untouched, 1000 a full
//! finger, more for more — and a channel's count is
//!
//! ```text
//! baseline − touch-delta · level / 1000        (never below 1)
//! ```
//!
//! so an idle panel reads a flat `baseline` (default 1000) on every channel
//! and a pressed one `touch-delta` (default 200) less. Several channels of
//! one group acquired together are capacitors in parallel, so their counts
//! combine as reciprocals (`1/n = Σ 1/nᵢ`): the counts are a *model* of
//! the transfer law, not a measurement, and only their order — touched lower,
//! parallel lower — is the hardware's.
//!
//! # How a board maps keys to electrodes
//!
//! A keypad sensed by the TSC is a matrix of electrodes: a key sits where a
//! row electrode crosses a column electrode, and a press is both reading low
//! at once. The `keys` property names each key and the channels it touches:
//!
//! ```text
//! object tsc "st.tsc" {
//!   clock = hclk
//!   keys  = "1=G1_IO1+G2_IO1, 2=G1_IO1+G2_IO2, 3=G1_IO1+G2_IO3,
//!            4=G1_IO2+G2_IO1, …, #=G4_IO1+G2_IO3"
//! }
//! ```
//!
//! `name=Gx_IOy+Gx_IOy…`, comma-separated, any number of channels per key.
//! [`Electrodes::press`] holds a key by that name — every channel it names
//! reads a full finger while any held key names it — and the frontend's
//! keyboard reaches it the way it reaches a `keypad.matrix`, through
//! `host::input::tsc`, which tries the names `host::input::keypad` documents
//! for a host key (`1`–`9`, `0`, `*`, `#`, the arrows, Return as `enter`/`ok`,
//! and any printable character as itself). The L4 machine files take the
//! layout from their `tsc-keys` parameter, so a board — or `rsemu run
//! stm32l496 -p tsc-keys="…"` — supplies it without editing the chip.
//!
//! # Not modelled
//!
//! * **The pins.** `IODEF`, `IOHCR` and `IOASCR` are storage, and nothing
//!   reaches a GPIO: the AF9 pins neither drive nor sense anything here, and
//!   an acquisition does not need them muxed to run. The electrodes are the
//!   host object above, not the GPIO model.
//! * More than one sampling capacitor in a group, which §26.6.7 forbids: the
//!   group still counts its channels.
//! * The forbidden `PGPSC`/`CTPL` pairs (§26.3.4) time like any other.
//! * Changing a timing field, `IOSCR` or `IOCCR` mid-acquisition ("must not be
//!   modified when an acquisition is ongoing"): the acquisition keeps what it
//!   started with, and touches made while it runs count at the next one.
//!
//! # The clock
//!
//! `enable` and `reset` are `RCC_AHB1ENR.TSCEN` and `RCC_AHB1RSTR.TSCRST`, bit
//! 16 of each on all three families (RM0351 §6.4.16/§6.4.7, RM0432 §6.4.16,
//! RM0434 §6.4.17): [`gate`] has what a gated block does, and an acquisition
//! with its clock off stands still.
//!
//! # Sources
//!
//! ST **RM0351** Rev 11 §26 for everything above, its Table 2 for the address
//! (`0x4002_4000`, 1 KB) and Table 61 for the vector (position 77, "TSC
//! global interrupt"); **RM0432** Rev 9 §31 and **RM0434** Rev 16 §23 for the
//! same block on the L4+ (vector 77) and the WB55 (vector 39, seven groups).
//! ST's STMTouch library was not read; no emulator source of any licence was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.tsc";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output (`TSC_IRQn`: 77 on an L4/L4+, 39 on a WB55).
pub const IRQ_PIN: &str = "irq";
/// The synchronization input `AM = 1` waits on (the `SYNC` pin, §26.3.8).
pub const SYNC_PIN: &str = "sync";

/// What the register file decodes: through `IOG8CR` at `+0x50`.
pub const REGISTER_BYTES: u64 = 0x54;

/// How many analog I/O groups the block can have.
pub const MAX_GROUPS: usize = 8;
/// How many `Gx_IOy` there are: four per group.
pub const CHANNELS: usize = 4 * MAX_GROUPS;

/// A full finger on an electrode, as an [`Electrodes`] level.
pub const FULL_TOUCH: u16 = 1000;

/// The default untouched count.
pub const DEFAULT_BASELINE: u32 = 1000;
/// The default drop a full finger makes.
pub const DEFAULT_TOUCH_DELTA: u32 = 200;
/// The default host-object name.
pub const DEFAULT_PORT: &str = "tsc";

/// "No deadline": no acquisition is running.
const NO_DEADLINE: u64 = u64::MAX;

// -- offsets (RM0351 Table 178) ------------------------------------------------

const CR: u64 = 0x00;
const IER: u64 = 0x04;
const ICR: u64 = 0x08;
const ISR: u64 = 0x0c;
const IOHCR: u64 = 0x10;
const IOASCR: u64 = 0x18;
const IOSCR: u64 = 0x20;
const IOCCR: u64 = 0x28;
const IOGCSR: u64 = 0x30;
/// `IOG1CR`; group x's counter is at `0x30 + 4·x`.
const IOG1CR: u64 = 0x34;

// -- bits ----------------------------------------------------------------------

/// `CR.TSCE`, bit 0.
pub const CR_TSCE: u32 = 1 << 0;
/// `CR.START`, bit 1.
pub const CR_START: u32 = 1 << 1;
/// `CR.AM`, bit 2: synchronized acquisition mode.
pub const CR_AM: u32 = 1 << 2;
/// `CR.SYNCPOL`, bit 3: rising edge and high level.
pub const CR_SYNCPOL: u32 = 1 << 3;
/// `CR.IODEF`, bit 4.
pub const CR_IODEF: u32 = 1 << 4;
/// `CR.SSE`, bit 16.
pub const CR_SSE: u32 = 1 << 16;
/// `CR.SSPSC`, bit 15.
pub const CR_SSPSC: u32 = 1 << 15;
/// Every `CR` bit that exists: all but 11:8.
const CR_MASK: u32 = 0xffff_f0ff;

/// `ISR.EOAF` / `IER.EOAIE` / `ICR.EOAIC`, bit 0.
pub const EOA: u32 = 1 << 0;
/// `ISR.MCEF` / `IER.MCEIE` / `ICR.MCEIC`, bit 1.
pub const MCE: u32 = 1 << 1;
/// The two events.
const EVENTS: u32 = EOA | MCE;

/// `IOHCR`'s reset value.
pub const IOHCR_RESET: u32 = 0xffff_ffff;

/// `IOGxCR.CNT`, 14 bits.
const CNT_MASK: u32 = 0x3fff;

/// `MCV`'s maximum counts (§26.6.1); the reserved `111` is taken as the top.
const MAX_COUNTS: [u32; 8] = [255, 511, 1023, 2047, 4095, 8191, 16383, 16383];

// ---------------------------------------------------------------------------
// The electrodes: the host side
// ---------------------------------------------------------------------------

/// The channel index of `Gx_IOy` (`x` and `y` from 1), which is also its bit
/// in every I/O register.
#[must_use]
pub const fn channel(group: usize, io: usize) -> usize {
    4 * (group - 1) + (io - 1)
}

/// Parse a channel name, `G1_IO1` … `G8_IO4` (any case).
#[must_use]
pub fn parse_channel(name: &str) -> Option<usize> {
    let upper = name.trim().to_ascii_uppercase();
    let rest = upper.strip_prefix('G')?;
    let (group, io) = rest.split_once("_IO")?;
    let group: usize = group.parse().ok()?;
    let io: usize = io.parse().ok()?;
    ((1..=MAX_GROUPS).contains(&group) && (1..=4).contains(&io)).then(|| channel(group, io))
}

/// The name of channel `index`: `G1_IO1` for 0.
#[must_use]
pub fn channel_name(index: usize) -> String {
    format!("G{}_IO{}", index / 4 + 1, index % 4 + 1)
}

/// One key of the `keys` layout: its name and the channels it touches.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Key {
    name: String,
    channels: u32,
}

/// What [`Electrodes`] holds.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Touch {
    /// The level the host set on each channel directly.
    levels: [u16; CHANNELS],
    /// The layout, from the device's `keys` property.
    keys: Vec<Key>,
    /// Which keys are held, index for index with `keys`.
    held: Vec<bool>,
}

impl Touch {
    /// What each channel reads: its own level, or a full finger while a held
    /// key names it.
    fn effective(&self) -> [u16; CHANNELS] {
        let mut out = self.levels;
        for (key, _) in self.keys.iter().zip(&self.held).filter(|(_, h)| **h) {
            for (ch, level) in out.iter_mut().enumerate() {
                if key.channels & (1 << ch) != 0 {
                    *level = (*level).max(FULL_TOUCH);
                }
            }
        }
        out
    }
}

/// The TSC's electrodes: what a finger puts on each channel I/O `Gx_IOy`,
/// and the keys a board laid over them. A host object, shared by the device
/// that reads it and the host that touches it ([`touch::open`]), so a touch
/// crosses into the machine through the record/replay seam and nowhere else.
#[derive(Debug)]
pub struct Electrodes {
    touch: Mutex<Touch>,
}

impl Default for Electrodes {
    fn default() -> Electrodes {
        Electrodes::new()
    }
}

impl Electrodes {
    /// Nothing touching, no keys.
    #[must_use]
    pub fn new() -> Electrodes {
        Electrodes {
            touch: Mutex::with_rank(
                LockRank::DEVICE,
                Touch {
                    levels: [0; CHANNELS],
                    keys: Vec::new(),
                    held: Vec::new(),
                },
            ),
        }
    }

    /// Give these electrodes their keys, or agree that they already have
    /// them: two `st.tsc` naming one port must lay out the same keys.
    fn configure(&self, keys: Vec<Key>) -> Result<()> {
        let mut t = self.touch.lock();
        if !t.keys.is_empty() || !keys.is_empty() {
            if t.keys == keys {
                return Ok(());
            }
            if !t.keys.is_empty() {
                return Err(Error::Config {
                    at: CLASS_NAME.to_string(),
                    message: String::from(
                        "this TSC port already has a different `keys` layout; two `st.tsc` on one \
                         `port` must describe the same keys",
                    ),
                });
            }
        }
        t.held = alloc::vec![false; keys.len()];
        t.keys = keys;
        Ok(())
    }

    /// Put `level` on channel `index` ([`channel`]): 0 lifts the finger,
    /// [`FULL_TOUCH`] is a full one. An index past `G8_IO4` is ignored. Takes
    /// effect at the next acquisition to start.
    pub fn set_level(&self, index: usize, level: u16) {
        if let Some(slot) = self.touch.lock().levels.get_mut(index) {
            *slot = level;
        }
    }

    /// Touch or lift channel `index` with a full finger.
    pub fn set_touched(&self, index: usize, touched: bool) {
        self.set_level(index, if touched { FULL_TOUCH } else { 0 });
    }

    /// What channel `index` reads now, held keys included.
    #[must_use]
    pub fn level(&self, index: usize) -> u16 {
        self.levels().get(index).copied().unwrap_or(0)
    }

    /// What every channel reads now, held keys included, `G1_IO1` first.
    #[must_use]
    pub fn levels(&self) -> [u16; CHANNELS] {
        self.touch.lock().effective()
    }

    /// The names of the keys, in layout order.
    #[must_use]
    pub fn key_names(&self) -> Vec<String> {
        self.touch
            .lock()
            .keys
            .iter()
            .map(|k| k.name.clone())
            .collect()
    }

    /// The index of the key called `name`.
    #[must_use]
    pub fn key_index(&self, name: &str) -> Option<usize> {
        self.touch.lock().keys.iter().position(|k| k.name == name)
    }

    /// The channels key `index` touches, as a bit per channel.
    #[must_use]
    pub fn key_channels(&self, index: usize) -> Option<u32> {
        self.touch.lock().keys.get(index).map(|k| k.channels)
    }

    /// Hold or release key `index`. An index past the layout is ignored, so
    /// a recording made against a bigger layout replays.
    pub fn set_key(&self, index: usize, down: bool) {
        if let Some(slot) = self.touch.lock().held.get_mut(index) {
            *slot = down;
        }
    }

    /// Hold or release the key called `name`, reporting whether there is one.
    pub fn press(&self, name: &str, down: bool) -> bool {
        match self.key_index(name) {
            Some(index) => {
                self.set_key(index, down);
                true
            }
            None => false,
        }
    }

    /// Whether key `index` is held.
    #[must_use]
    pub fn key_held(&self, index: usize) -> bool {
        self.touch.lock().held.get(index).copied().unwrap_or(false)
    }

    /// The direct levels and the held keys, for the snapshot.
    fn raw(&self) -> ([u16; CHANNELS], Vec<bool>) {
        let t = self.touch.lock();
        (t.levels, t.held.clone())
    }

    /// Put back what [`Electrodes::raw`] took.
    fn restore(&self, levels: [u16; CHANNELS], held: &[bool]) {
        let mut t = self.touch.lock();
        t.levels = levels;
        for (slot, h) in t.held.iter_mut().zip(held) {
            *slot = *h;
        }
    }
}

/// Parse the `keys` property: `name=Gx_IOy+Gx_IOy, …`.
fn parse_keys(layout: &str) -> Result<Vec<Key>> {
    let mut keys: Vec<Key> = Vec::new();
    if layout.trim().is_empty() {
        return Ok(keys);
    }
    for entry in layout.split(',') {
        let entry = entry.trim();
        let Some((name, chans)) = entry.split_once('=') else {
            return Err(Error::Property(format!(
                "`keys` entry `{entry}` is not `name=Gx_IOy+…`"
            )));
        };
        let name = name.trim();
        if name.is_empty() {
            return Err(Error::Property(format!(
                "`keys` entry `{entry}` has no key name"
            )));
        }
        if keys.iter().any(|k| k.name == name) {
            return Err(Error::Property(format!(
                "`keys` names the key `{name}` twice"
            )));
        }
        let mut channels = 0u32;
        for ch in chans.split('+') {
            let Some(index) = parse_channel(ch) else {
                return Err(Error::Property(format!(
                    "`keys`: `{}` is not a channel I/O; they are G1_IO1 … G8_IO4",
                    ch.trim()
                )));
            };
            channels |= 1 << index;
        }
        keys.push(Key {
            name: name.to_string(),
            channels,
        });
    }
    if keys.len() > 255 {
        return Err(Error::Property(String::from(
            "`keys` has more than 255 keys, which a recorded key movement cannot name",
        )));
    }
    Ok(keys)
}

/// The build's named TSC electrode ports — the same rendezvous `keypad::keys`
/// and `samd51::adc::ptc` use: a name travels from the machine file into the
/// TSC's constructor, and the host and the device resolve it against the
/// build's own [`HostObjects`](crate::core::hosts::HostObjects).
pub mod touch {
    use super::{CHANNELS, Electrodes};
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a TSC port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("tsc", make_sink);

    /// How many bytes one recorded change is: an operation, an index and a
    /// little-endian `u16`. Operation 0 puts the value on channel `index` as
    /// its level; operation 1 holds key `index` (value non-zero) or releases
    /// it. Levels, not edges. A longer payload is several, in order; a
    /// trailing partial one is discarded, as is an unknown operation.
    pub const RECORD_BYTES: usize = 4;

    /// The port `name` in `hosts`, created on first mention: the host side.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object holds the name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Electrodes>> {
        hosts.open(KIND, name, Electrodes::new)
    }

    /// The port `name`, if something has opened it.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Electrodes>>> {
        hosts.get(KIND, name)
    }

    /// The port `name` in the build `props` belong to: the device side. A
    /// `Props` that belongs to no build gets private electrodes.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Electrodes>> {
        props.host(KIND, name, Electrodes::new)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// A channel level, encoded for [`channel`].
    #[must_use]
    pub fn level(index: u8, level: u16) -> [u8; RECORD_BYTES] {
        let [lo, hi] = level.to_le_bytes();
        [0, index, lo, hi]
    }

    /// A key movement, encoded for [`channel`].
    #[must_use]
    pub fn key(index: u8, down: bool) -> [u8; RECORD_BYTES] {
        [1, index, u8::from(down), 0]
    }

    /// The record/replay channel the port `name` is touched through:
    /// `tsc:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `electrodes`.
    /// No rewind hook: a finger is a level, and the level is in the TSC's
    /// snapshot.
    #[must_use]
    pub fn sink(electrodes: &Arc<Electrodes>) -> Arc<dyn InputSink> {
        let electrodes = Arc::clone(electrodes);
        Arc::new(FnSink::new("tsc", move |payload: &[u8]| {
            let (changes, _partial) = payload.as_chunks::<RECORD_BYTES>();
            for [op, index, lo, hi] in changes {
                let index = usize::from(*index);
                let value = u16::from_le_bytes([*lo, *hi]);
                match op {
                    0 if index < CHANNELS => electrodes.set_level(index, value),
                    1 => electrodes.set_key(index, value != 0),
                    _ => {}
                }
            }
        }))
    }

    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Electrodes>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// The acquisition in flight: what it will leave when it ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Pending {
    /// Each group's counter at the end.
    counts: [u32; MAX_GROUPS],
    /// The `GxS` bits it sets.
    done: u32,
    /// Whether it ends on a max count error.
    error: bool,
}

/// Everything the guest can see or change, plus the device's own position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cr: u32,
    ier: u32,
    isr: u32,
    iohcr: u32,
    ioascr: u32,
    ioscr: u32,
    ioccr: u32,
    /// `GxE` and `GxS` together, as the register reads.
    iogcsr: u32,
    counts: [u32; MAX_GROUPS],
    /// `START` is set with `AM`: waiting for the `sync` input.
    armed: bool,
    /// When the running acquisition ends, or [`NO_DEADLINE`].
    done_at: u64,
    /// What it leaves when it does.
    pending: Pending,
    /// The tick this device has been advanced to.
    tick: u64,
}

impl State {
    const fn reset(tick: u64) -> State {
        State {
            cr: 0,
            ier: 0,
            isr: 0,
            iohcr: IOHCR_RESET,
            ioascr: 0,
            ioscr: 0,
            ioccr: 0,
            iogcsr: 0,
            counts: [0; MAX_GROUPS],
            armed: false,
            done_at: NO_DEADLINE,
            pending: Pending {
                counts: [0; MAX_GROUPS],
                done: 0,
                error: false,
            },
            tick,
        }
    }

    fn running(&self) -> bool {
        self.done_at != NO_DEADLINE
    }

    /// Stop whatever is running or waiting, setting no flag.
    fn cancel(&mut self) {
        self.armed = false;
        self.done_at = NO_DEADLINE;
        self.pending = Pending::default();
    }

    /// HCLK cycles one charge transfer takes (module docs, "Time").
    fn transfer_ticks(&self) -> u64 {
        let cr = u64::from(self.cr);
        let pg = (cr >> 12) & 7;
        let ctph = (cr >> 28) & 0xf;
        let ctpl = (cr >> 24) & 0xf;
        let spread = if cr & u64::from(CR_SSE) != 0 {
            let ssd = (cr >> 17) & 0x7f;
            let sspsc = u64::from(cr & u64::from(CR_SSPSC) != 0);
            ((ssd + 1) << sspsc) / 2
        } else {
            0
        };
        ((ctph + 1) << pg) + spread + 1 + ((ctpl + 1) << pg) + 1
    }

    /// The max count `MCV` selects.
    fn max_count(&self) -> u32 {
        MAX_COUNTS[((self.cr >> 5) & 7) as usize]
    }
}

/// One channel's count at `level` (module docs, "What touches the
/// electrodes").
fn channel_count(baseline: u32, delta: u32, level: u16) -> u64 {
    let drop = u64::from(delta) * u64::from(level) / u64::from(FULL_TOUCH);
    u64::from(baseline).saturating_sub(drop).max(1)
}

/// Channels acquired together: capacitors in parallel, counts combined as
/// reciprocals.
fn parallel_count(counts: &[u64]) -> u64 {
    // 1/n = Σ 1/nᵢ  ⇒  n = Π nᵢ / Σ_j Π_{i≠j} nᵢ. At most four 14-bit-ish
    // counts per group, but a baseline is a u32, so saturate rather than
    // trust the width.
    match counts {
        [] => u64::MAX,
        [one] => *one,
        _ => {
            let product = counts.iter().fold(1u128, |p, n| p * u128::from(*n));
            let sum: u128 = counts.iter().map(|n| product / u128::from(*n)).sum();
            u64::try_from(product / sum).unwrap_or(u64::MAX).max(1)
        }
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// How many groups the part has.
    groups: usize,
    baseline: u32,
    touch_delta: u32,
    electrodes: Arc<Electrodes>,
    /// The interrupt output, taken at `connect`.
    irq: Mutex<Option<WireSource>>,
    /// The `sync` input's level, as the wire last delivered it. Wiring, not
    /// chip state: a sibling drives it and re-announces it.
    sync_high: AtomicBool,
    /// The `sync` pin, held here because a net holds its sink weakly.
    sync_pin: Mutex<Option<Arc<SyncPin>>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// `RCC_AHB1ENR.TSCEN` and `RCC_AHB1RSTR.TSCRST`.
    gate: ClockGate,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("groups", &self.groups)
            .field("baseline", &self.baseline)
            .field("touch_delta", &self.touch_delta);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: an acquisition counts, or slides, by
    /// the level it had before the edge, its end appears or vanishes as the
    /// event with the clock, and a reset drops it (`Gated::gate_edge`).
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn gate_reset(&self) {
        {
            let mut state = self.state.lock();
            *state = State::reset(state.tick);
            self.republish(&state);
        }
        self.refresh_irq();
    }
}

impl Registers {
    /// The bits of an I/O register this part has.
    fn io_mask(&self) -> u32 {
        if self.groups >= MAX_GROUPS {
            u32::MAX
        } else {
            (1u32 << (4 * self.groups)) - 1
        }
    }

    /// The `GxE` bits this part has.
    fn group_mask(&self) -> u32 {
        (1u32 << self.groups) - 1
    }

    /// Catch the device up before an access. No lock held.
    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug {
            // A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
            return;
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
    }

    /// The other half of [`Registers::sync`]: whoever made the access ends
    /// its round at this device's next event if that is a new one.
    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn next_event_tick(&self) -> Option<u64> {
        if !self.gate.live() {
            // No clock: the acquisition stands still, and its deadline slides
            // when the device is next advanced.
            return None;
        }
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = if state.done_at <= state.tick {
            u64::MAX
        } else {
            state.done_at
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Drive `irq` to what `ISR & IER` says. Called with **no lock held**.
    fn refresh_irq(&self) {
        let level = {
            let state = self.state.lock();
            Level::from_bool(state.isr & state.ier & EVENTS != 0)
        };
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    /// Start an acquisition now, from the electrode `levels` read before the
    /// state lock was taken.
    fn begin(&self, state: &mut State, levels: &[u16; CHANNELS]) {
        state.armed = false;
        // "They are cleared by hardware when a new acquisition is started",
        // and so are the counters (§26.3.8).
        state.iogcsr &= 0xff;
        state.counts = [0; MAX_GROUPS];

        let max = state.max_count();
        let enabled = state.iogcsr & self.group_mask();
        let mut wanted = [0u64; MAX_GROUPS];
        for (g, slot) in wanted.iter_mut().enumerate().take(self.groups) {
            if enabled & (1 << g) == 0 {
                continue;
            }
            let nibble = 0xf << (4 * g);
            let has_cap = state.ioscr & nibble != 0;
            let chans: Vec<u64> = (0..4)
                .map(|io| 4 * g + io)
                .filter(|ch| state.ioccr & (1 << ch) != 0)
                .map(|ch| channel_count(self.baseline, self.touch_delta, levels[ch]))
                .collect();
            *slot = if has_cap {
                parallel_count(&chans)
            } else {
                u64::MAX
            };
        }

        let measured = (0..self.groups).filter(|g| enabled & (1 << g) != 0);
        let slowest = measured.clone().map(|g| wanted[g]).max();
        let mut pending = Pending::default();
        let transfers = match slowest {
            None => 0,
            Some(n) if n < u64::from(max) => {
                for g in measured {
                    pending.counts[g] = wanted[g] as u32;
                    pending.done |= 1 << g;
                }
                n
            }
            Some(_) => {
                // Stopped at the transfer the first counter reached the max.
                pending.error = true;
                for g in measured {
                    if wanted[g] < u64::from(max) {
                        pending.counts[g] = wanted[g] as u32;
                        pending.done |= 1 << g;
                    } else {
                        pending.counts[g] = max;
                    }
                }
                u64::from(max)
            }
        };
        let ticks = transfers.saturating_mul(state.transfer_ticks()).max(1);
        state.pending = pending;
        state.done_at = state.tick.saturating_add(ticks);
    }

    /// The acquisition ends: counts, `GxS`, the flags, and `START` clears.
    fn finish(state: &mut State) {
        let p = state.pending;
        state.counts = p.counts.map(|c| c & CNT_MASK);
        state.iogcsr = (state.iogcsr & 0xff) | (p.done << 16);
        state.isr |= if p.error { EOA | MCE } else { EOA };
        state.cr &= !CR_START;
        state.cancel();
    }

    /// Whether the `sync` input, as it stands, starts an armed acquisition
    /// with `SYNCPOL` set: "rising edge and high level".
    fn sync_level_starts(&self, state: &State) -> bool {
        state.cr & CR_SYNCPOL != 0 && self.sync_high.load(Ordering::Relaxed)
    }

    /// Simulate forward: an acquisition ends.
    fn advance_to(&self, tick: u64) {
        let ended = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            state.tick = tick;
            if !self.gate.live() {
                // No HCLK, no transfers: slide the deadline so the acquisition
                // resumes with the ticks it had left.
                if state.running() {
                    state.done_at = state.done_at.saturating_add(elapsed);
                }
                self.republish(&state);
                return;
            }
            let ended = state.running() && state.done_at <= tick;
            if ended {
                Registers::finish(&mut state);
            }
            self.republish(&state);
            ended
        };
        if ended {
            self.refresh_irq();
        }
    }

    fn read_register(&self, offset: u64) -> u32 {
        let state = self.state.lock();
        match offset {
            CR => state.cr,
            IER => state.ier,
            ISR => state.isr,
            IOHCR => state.iohcr,
            IOASCR => state.ioascr,
            IOSCR => state.ioscr,
            IOCCR => state.ioccr,
            IOGCSR => state.iogcsr,
            IOG1CR..REGISTER_BYTES => {
                let g = ((offset - IOG1CR) / 4) as usize;
                if g < self.groups { state.counts[g] } else { 0 }
            }
            // ICR and the reserved words.
            _ => 0,
        }
    }

    /// Write one register, then whatever it implies.
    fn write_register(&self, offset: u64, value: u32) {
        // Read before the state lock: both are device-rank locks and are
        // never nested.
        let levels = (offset == CR).then(|| self.electrodes.levels());
        {
            let mut state = self.state.lock();
            let io = self.io_mask();
            match offset {
                CR => self.write_cr(&mut state, value, levels.as_ref()),
                IER => state.ier = value & EVENTS,
                ICR => state.isr &= !(value & EVENTS),
                IOHCR => state.iohcr = (state.iohcr & !io) | (value & io),
                IOASCR => state.ioascr = value & io,
                IOSCR => state.ioscr = value & io,
                IOCCR => state.ioccr = value & io,
                IOGCSR => {
                    state.iogcsr = (state.iogcsr & !0xff) | (value & self.group_mask());
                }
                // ISR, the counters and the reserved words are read-only.
                _ => {}
            }
            self.republish(&state);
        }
        self.refresh_irq();
    }

    fn write_cr(&self, state: &mut State, value: u32, levels: Option<&[u16; CHANNELS]>) {
        let was = state.cr;
        let mut value = value & CR_MASK;
        if value & CR_TSCE == 0 {
            // Disabled: nothing runs, and a START written now is dropped.
            value &= !CR_START;
        }
        state.cr = value;
        let busy = state.running() || state.armed;
        if value & CR_START == 0 {
            if busy {
                // Software clears START "to cancel the ongoing acquisition".
                state.cancel();
            }
            return;
        }
        if was & CR_START != 0 && busy {
            // Already running or waiting: START stays set.
            return;
        }
        let Some(levels) = levels else {
            return;
        };
        if value & CR_AM == 0 || self.sync_level_starts(state) {
            self.begin(state, levels);
        } else {
            state.armed = true;
        }
    }

    /// The `sync` input moved to `high`.
    fn set_sync(&self, high: bool) {
        let was = self.sync_high.swap(high, Ordering::Relaxed);
        if was == high {
            return;
        }
        // Catch up first, so an acquisition that ended before this edge has.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        let levels = self.electrodes.levels();
        {
            let mut state = self.state.lock();
            let rising = state.cr & CR_SYNCPOL != 0;
            if state.armed && self.gate.live() && high == rising {
                self.begin(&mut state, &levels);
            }
            self.republish(&state);
        }
    }

    /// [`MemOps::read`], less the note that ends it.
    fn read_access(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // A gated block answers zero ([`gate`]).
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        // No register here changes on a read, and a debug sync advances
        // nothing, so a debugger read changes nothing.
        self.sync(attrs);
        let bytes = self.read_register(offset & !3).to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    /// [`MemOps::write`], less the note that ends it.
    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        let offset = offset & !3;
        if attrs.debug && matches!(offset, CR | ICR) {
            // A debug write to `CR` would start or cancel an acquisition and
            // to `ICR` would clear a flag; refused rather than guessed at.
            // The configuration registers are plain storage and take one.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            return Ok(());
        }
        self.sync(attrs);
        self.write_register(offset, u32::from_le_bytes([*a, *b, *c, *d]));
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        self.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        self.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        // "The peripheral registers can be accessed by words (32-bit)."
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The `sync` input, as something a wire can drive. Holds its device weakly:
/// the device owns the pin.
#[derive(Debug)]
struct SyncPin {
    owner: Weak<Registers>,
    inputs: FanIn,
}

impl WireSink for SyncPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if let Some(owner) = self.owner.upgrade() {
            owner.set_sync(high);
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32L4/L4+/WB touch sensing controller.
#[derive(Debug)]
pub struct Tsc {
    regs: Arc<Registers>,
    region: RegionRef,
}

/// How a [`Tsc`] is built, for a test that builds one directly.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct Config {
    /// How many analog I/O groups the part has, 1–8.
    pub groups: usize,
    /// The untouched count.
    pub baseline: u32,
    /// What a full finger takes off it.
    pub touch_delta: u32,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            groups: MAX_GROUPS,
            baseline: DEFAULT_BASELINE,
            touch_delta: DEFAULT_TOUCH_DELTA,
        }
    }
}

impl Tsc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or out of range,
    /// a `keys` layout does not parse, or one this class does not know was
    /// given; [`Error::Config`] if the port already has a different layout.
    pub fn new(props: &Props) -> Result<Tsc> {
        let mut r = props.reader();
        let groups =
            r.or_range::<u64>("groups", MAX_GROUPS as u64, 1..=MAX_GROUPS as u64)? as usize;
        let baseline =
            r.or_range::<u64>("baseline", u64::from(DEFAULT_BASELINE), 1..=0xffff)? as u32;
        let touch_delta =
            r.or_range::<u64>("touch-delta", u64::from(DEFAULT_TOUCH_DELTA), 0..=0xffff)? as u32;
        let port = r.or_str("port", DEFAULT_PORT)?.to_string();
        let layout = r.or_str("keys", "")?.to_string();
        r.finish()?;
        let keys = parse_keys(&layout)?;
        let electrodes = touch::attach(props, &port)?;
        electrodes.configure(keys)?;
        Ok(Tsc::with_electrodes(
            &Config {
                groups,
                baseline,
                touch_delta,
            },
            electrodes,
        ))
    }

    /// Build one directly — the route a test takes — on private electrodes.
    #[must_use]
    pub fn build(config: &Config) -> Tsc {
        Tsc::with_electrodes(config, Arc::new(Electrodes::new()))
    }

    fn with_electrodes(config: &Config, electrodes: Arc<Electrodes>) -> Tsc {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            groups: config.groups.clamp(1, MAX_GROUPS),
            baseline: config.baseline.max(1),
            touch_delta: config.touch_delta,
            electrodes,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            sync_high: AtomicBool::new(false),
            sync_pin: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "tsc",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Tsc { regs, region }
    }

    /// The electrodes this TSC reads: the host end of the seam.
    #[must_use]
    pub fn electrodes(&self) -> &Arc<Electrodes> {
        &self.regs.electrodes
    }

    /// Group `group`'s counter (from 1), without the read's catch-up.
    #[must_use]
    pub fn count(&self, group: usize) -> Option<u32> {
        let s = self.regs.state.lock();
        (1..=self.regs.groups)
            .contains(&group)
            .then(|| s.counts[group - 1])
    }

    /// Whether an acquisition is running.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.regs.state.lock().running()
    }

    /// The level the interrupt is driven to.
    #[must_use]
    pub fn irq_level(&self) -> Level {
        let s = self.regs.state.lock();
        Level::from_bool(s.isr & s.ier & EVENTS != 0)
    }
}

impl Device for Tsc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            *state = State::reset(state.tick);
            self.regs.republish(&state);
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for word in [
            s.cr, s.ier, s.isr, s.iohcr, s.ioascr, s.ioscr, s.ioccr, s.iogcsr,
        ] {
            w.write_u32(word)?;
        }
        for c in s.counts {
            w.write_u32(c)?;
        }
        w.write_bool(s.armed)?;
        w.write_u64(s.done_at)?;
        for c in s.pending.counts {
            w.write_u32(c)?;
        }
        w.write_u32(s.pending.done)?;
        w.write_bool(s.pending.error)?;
        w.write_u64(s.tick)?;
        // The fingers: a host input, but a level the machine is in.
        let (levels, held) = self.regs.electrodes.raw();
        for l in levels {
            w.write_u16(l)?;
        }
        w.write_seq_len(held.len() as u64)?;
        for h in held {
            w.write_bool(h)?;
        }
        Ok(())
        // The `irq` wire, the `sync` level and the gate are wiring.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(0);
        s.cr = r.read_u32()?;
        s.ier = r.read_u32()?;
        s.isr = r.read_u32()?;
        s.iohcr = r.read_u32()?;
        s.ioascr = r.read_u32()?;
        s.ioscr = r.read_u32()?;
        s.ioccr = r.read_u32()?;
        s.iogcsr = r.read_u32()?;
        for c in &mut s.counts {
            *c = r.read_u32()?;
        }
        s.armed = r.read_bool()?;
        s.done_at = r.read_u64()?;
        for c in &mut s.pending.counts {
            *c = r.read_u32()?;
        }
        s.pending.done = r.read_u32()?;
        s.pending.error = r.read_bool()?;
        s.tick = r.read_u64()?;
        let mut levels = [0u16; CHANNELS];
        for l in &mut levels {
            *l = r.read_u16()?;
        }
        let n = r.read_seq_len(1)?;
        let mut held = Vec::new();
        for _ in 0..n {
            held.push(r.read_bool()?);
        }
        let io = self.regs.io_mask();
        if s.cr & !CR_MASK != 0
            || s.ier & !EVENTS != 0
            || s.isr & !EVENTS != 0
            || (s.ioascr | s.ioscr | s.ioccr) & !io != 0
            || s.iogcsr & !(self.regs.group_mask() * 0x1_0001) != 0
            || s.counts
                .iter()
                .chain(&s.pending.counts)
                .any(|c| *c > CNT_MASK)
        {
            return Err(Error::State(String::from(
                "snapshot has a TSC register with bits this block does not have",
            )));
        }
        {
            let mut held_state = self.regs.state.lock();
            *held_state = s;
            self.regs.republish(&held_state);
        }
        self.regs.electrodes.restore(levels, &held);
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a TSC drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.regs, port, sources) {
            return Some(pin);
        }
        if port != SYNC_PIN {
            return None;
        }
        let pin = Arc::new(SyncPin {
            owner: Arc::downgrade(&self.regs),
            inputs: FanIn::new(sources),
        });
        *self.regs.sync_pin.lock() = Some(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn is_lazy(&self) -> bool {
        // An acquisition takes time, and the guest's poll of `ISR` (or the
        // interrupt) is what has to see it end.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.regs.lazy.attach(handle);
    }

    /// Yes (#219). Short of an acquisition's end a catch-up moves the tick
    /// (and, gated, slides the end by what it crossed) and nothing else;
    /// the electrodes are read when an acquisition begins, at a register
    /// write or a `sync` edge, never in a catch-up. The event moves only
    /// through a register access (caught up and settled through the link),
    /// the `sync` input (caught up and noted first, `set_sync`) or a gate
    /// edge (likewise, `Gated::gate_edge`).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Tsc {}

/// The `st.tsc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32L4/L4+/WB touch sensing controller: the charge-transfer acquisition engine, \
              its counters, flags and interrupt, read off host electrodes",
    properties: &[
        PropertySpec {
            name: "groups",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many analog I/O groups the part has, 1-8 (default 8; a WB55 has 7)",
        },
        PropertySpec {
            name: "baseline",
            kind: ValueKind::Uint,
            required: false,
            summary: "the count an untouched channel reads (default 1000)",
        },
        PropertySpec {
            name: "touch-delta",
            kind: ValueKind::Uint,
            required: false,
            summary: "what a full finger takes off a channel's count (default 200)",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the host object the electrodes are touched through (`touch::open`; default \
                      \"tsc\")",
        },
        PropertySpec {
            name: "keys",
            kind: ValueKind::Str,
            required: false,
            summary: "named keys over the electrodes: `name=Gx_IOy+Gx_IOy, ...`",
        },
    ],
    construct: |props| Ok(Box::new(Tsc::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Tsc::new(props)?)))
}

/// What the validator should know about `st.tsc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("groups", ValueKind::Uint))
        .prop(PropSchema::new("baseline", ValueKind::Uint))
        .prop(PropSchema::new("touch-delta", ValueKind::Uint))
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("keys", ValueKind::Str))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(SYNC_PIN, PortDir::In);
    gate::ports(schema)
}

pub mod keys;

#[cfg(test)]
mod tests;
