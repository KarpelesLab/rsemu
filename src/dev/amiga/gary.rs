//! Gary's address decode: what answers at address zero, in bank 6, and at
//! `$E0_0000`.
//!
//! One class, `amiga.gary`, named for the A500/A2000 gate array that does the
//! board's address decoding. It models three of that part's jobs: the `OVL`
//! overlay, which a 68000 cannot start without; bank 6, where the trapdoor
//! card's slow RAM or the chip registers answer; and a window at `$E0_0000`
//! for an extended ROM, which a real A500 does not have (see below).
//!
//! # The problem the overlay solves
//!
//! A 68000 comes out of reset by reading two longwords from `$000000` and
//! `$000004` — the supervisor stack pointer and the program counter (M68000
//! User's Manual, *Reset Operation*). An Amiga has RAM there, and RAM out of
//! power-on holds nothing. The Kickstart ROM lives at the top of the map.
//!
//! So at reset the board *also* decodes the ROM at zero. Software that has
//! finished with it clears `OVL` and chip RAM takes over the addresses, which
//! is where the exception vector table then lives for the rest of the run.
//!
//! `OVL` is bit 0 of CIA-A's port A: the hardware manual's 8520 appendix lists
//! `PA0` as "OVL memory overlay bit".
//!
//! ```text
//!   wire cia_a.pa0 -> gary.ovl
//! ```
//!
//! **The polarity is active high**, and the name is worth getting right because
//! it is usually written `OVL`. The same table stars every active-low line
//! beside it — `LED*`, `CHNG*`, `WPRO*`, `TK0*`, `RDY*` — and does not star
//! `OVL`. So a high level on `ovl` means the ROM is at zero, and clearing the
//! bit is what hands the addresses to chip RAM.
//!
//! This decoder comes up overlaid at every reset whatever is on the pin, because
//! the processor's first two fetches depend on it. Why the real pin is high at
//! that moment is the CIA's business — an 8520's ports come out of reset as
//! inputs, and what the board then pulls the line to is on the schematic, not in
//! the manual — and when the CIA re-announces its pin after the reset, its level
//! wins.
//!
//! # A decoder, not a remap
//!
//! This is an address **decoder**: one region at zero, whose accesses are
//! forwarded to the ROM or to chip RAM depending on the level on `ovl`. It is
//! not a pair of mappings that get swapped.
//!
//! The reason is the same one `st.syscfg`'s boot alias gives, and it is worth
//! repeating because the alternative looks obviously simpler. The write that
//! clears `OVL` is a store into a CIA register; that store arrives *through*
//! an address space, so the topology lock is already held for reading on this
//! very thread and
//! [`AddressSpace::topology`](crate::core::space::AddressSpace::topology) would
//! deadlock against it. The documented escape —
//! [`Deferred`](crate::core::device::Deferred) — runs after a scheduler event,
//! which is a whole quantum after the instruction that was supposed to change
//! what address zero means. A decoder has neither problem, and it is also what
//! the silicon is: Gary is combinational address decoding, not a second copy of
//! the ROM.
//!
//! The cost is real and worth writing down: every chip-RAM access on this board
//! goes through a [`MemOps`] call and a second space lookup instead of the
//! RAM host-pointer fast path, and an Amiga runs essentially all of its code out
//! of chip RAM. If that shows up in a profile, the fix is a **safe-point
//! retopology** the first time `OVL` goes low (`CLAUDE.md`, *Concurrency*) —
//! the flip happens once in a boot, so paying for a flatten is nothing, and the
//! only thing to argue about is whether deferring it to the next safe point can
//! be observed. It has not been done here because "correct and slow" is the
//! right order.
//!
//! # How it finds the two memories
//!
//! Two link-valued properties naming the objects:
//!
//! ```text
//!   object chipram "ram" { size = 512K }
//!   object kick    "rom" { size = 512K, image = "kickstart" }
//!   object gary "amiga.gary" { rom = kick, ram = chipram, size = 512K }
//!
//!   map mem 0x000000 size 512K = gary.overlay { endian = "big" }
//! ```
//!
//! Each is resolved at bind with
//! [`BindCtx::region`](crate::machine::BindCtx::region) — the object's own
//! region, the one a `map` statement naming it would place. It is *not* resolved
//! by address, the way `st.syscfg` resolves its `boot-sources`, and that is the
//! whole difficulty: chip RAM's only address on an Amiga is zero, and zero is
//! also this decoder's own address. There is nothing to look up.
//!
//! Each region is mapped into a private space of this object's own, so a later
//! retopology of the board's map is not seen through the overlay and no foreign
//! space's read guard is held inside an MMIO handler.
//!
//! # A ROM smaller than the window: a 256 KiB Kickstart
//!
//! Kickstart 1.x is 256 KiB; the window at zero is as big as chip RAM, 512 KiB
//! on a stock A500. The ROM **repeats** through it, every 256 KiB, and the
//! documents say so from three directions:
//!
//! * **The select decodes a 512 KiB window.** The A2000's PAL listing — the
//!   logic Gary replaced (*A500/A2000 Technical Reference Manual*, Commodore,
//!   §7.3, `/ROME`) — enables the ROM for a read at `$F8_0000`–`$FF_FFFF`, and
//!   at `$00_0000`–`$07_FFFF` while `OVL` is high: `A19`–`A23` and nothing
//!   below them.
//! * **The ROM socket carries `A1`–`A18`, and a 256 KiB part decodes 17 of
//!   them.** A500 schematic #312511-03 rev. 6A/7, sheet 3: `U6`, a "62402", has
//!   `A0`–`A16` on the processor's `A1`–`A17`, the processor's `A18` on pin 1
//!   (`A17`), `/CS` grounded and `/OE` on Gary's `_ROMEN`. Rev. 5 (#312511-02,
//!   sheet 3) fits an HN62402 "128K × 16 ROM" in the same place. A part with
//!   one address pin fewer ignores `A18`, so it answers in both halves of the
//!   window its select decodes.
//! * **It could not be otherwise and boot.** Kickstart 1.x is built to run at
//!   `$FC_0000` — Appendix D's "256K System ROM" — where `A18` is high; the
//!   processor's first two fetches are at `$00_0000` and `$00_0004`, where it
//!   is low. A ROM that decoded `A18` would be absent from one or the other.
//!
//! So the ROM side of the overlay is the ROM **mirrored across the first
//! 512 KiB** ([`ROM_WINDOW`]), and a 512 KiB ROM mirrored once is itself.
//! Past `ROM_WINDOW` — a 1 MiB chip-RAM board with `OVL` still up — the same
//! PAL selects neither the ROM nor RAM (`/RE` wants `OVL` low), so that part of
//! the window answers like any other empty address: the private space floats
//! (the HRM's own words for the reset state, p. 223: "On other models, no RAM
//! responds").
//!
//! The board's own ROM mapping has the same shape, which is the machine file's
//! business and not this decoder's: `map mem 0xF80000 size 512K = mirror(kick)`
//! puts a 256 KiB part at both `$F8_0000` and `$FC_0000`, exactly as `_ROMEN`
//! does.
//!
//! # Bank 6: the trapdoor RAM, or the chip registers again
//!
//! Appendix D gives `$C0_0000`–`$D7_FFFF` as "Internal expansion (slow)
//! memory (on some systems)". What the board does there is Gary's decode, and
//! three Commodore documents pin it down between them:
//!
//! * **The Gary specification** ("A500/A2000 Gary Specification", Commodore)
//!   splits the space into banks on `A17`–`A23` and names `$C0_0000`–
//!   `$DF_FFFF` `BANK6` and `$C0_0000`–`$C7_FFFF` `ERAM`, "expansion RAM".
//!   Its `NEXP` pin is "externally pulled up. The expansion ram card grounds
//!   this line. This signal is used in the generation of NRAME" — the select
//!   that sends a processor cycle to RAM on the chip bus. So the card is a
//!   512 KiB decode, and only when a card says it is there.
//! * **The A2000 PAL Gary replaced** (*A500/A2000 Technical Reference Manual*,
//!   §7.3, `PALEN` U26) asserts `/RGAE` — "Amiga chip register address
//!   decode" — for `$C0_0000`–`$CF_FFFF` and `$D0_0000`–`$D7_FFFF` (and
//!   `$DC_0000`–`$DF_FFFF`), and Fat Agnus puts `A1`–`A8` and nothing else on
//!   the register-address bus (TRM Table 6-1: "the processor uses A1 to A8 to
//!   access one of the device registers"). Wherever no RAM is selected, bank 6
//!   is the 256 chip registers, repeated every 512 bytes.
//! * **The TRM says so in as many words**, for the clock in the same bank:
//!   "The addresses used by the real time clock chip access the custom chip
//!   registers without the memory expansion/real time clock module"
//!   ("Clock Warning", in the A2000 clock section).
//!
//! So an A500 with **no card** decodes all of bank 6's first 1.5 MiB as the
//! chip registers — a word written to `$C0_F09A` is a write to `INTENA` — and
//! one with an **A501** answers `$C0_0000`–`$C7_FFFF` from the card's RAM and
//! the other megabyte from the chip registers as before. The `bank6` region
//! is exactly that: slow RAM for the first `slow-ram` bytes, then the register
//! file named by `custom` repeated through the rest. Nothing here is ever
//! open bus. (Cards larger than 512 KiB exist; they carry their own decode —
//! Gary's `ERAM` term is 512 KiB — so `slow-ram` takes `0` or `512K` and
//! nothing else.)
//!
//! The RAM is "slow" because it is on the chip bus — "the processor is locked
//! out by the custom chips" (TRM, on `$C0_0000`) — but it is not chip RAM: no
//! DMA pointer reaches it, and Agnus is not told about it here. This board
//! does not model bus contention in the first place, so the difference is in
//! what the DMA engines can address and nothing else.
//!
//! The register-bank decode is *not* extended to `$DC_0000`–`$DF_EFFF` here:
//! the same PAL term covers it, but on an A500 the clock that shares that
//! range comes on the same card, and which of the two answers there with a
//! card fitted is not in any of these documents. The board keeps mapping the
//! 512 bytes at `$DF_F000` alone.
//!
//! # `$E0_0000`: a socket for AROS's extended ROM
//!
//! **A real A500 has no ROM at `$E0_0000`.** Gary's `NROM` term does decode
//! `$E0_0000`–`$E7_FFFF` (the Gary specification; the A2000 PAL's `/ROME`
//! likewise), but it selects the same Kickstart part, whose socket carries
//! `A1`–`A18` — so on the machine that range would repeat the Kickstart
//! itself. That is **not** modelled: with nothing in the `ext` slot the `ext`
//! region is an empty container, and the range floats exactly as it did before
//! the socket existed.
//!
//! The socket exists to run AROS, whose Amiga ROM comes in two 512 KiB halves
//! and whose second half — the graphics library among it — is built to answer
//! at `$E0_0000`. With bytes in the slot, the `ext` region is that image,
//! repeated through the 512 KiB window if it is smaller, read-only.
//!
//! # What is *not* modelled
//!
//! Gary does a great deal more than this — bus arbitration between the
//! processor and the chipset, among other things — and none of it is here.
//! This class is the overlay, bank 6 and the extended-ROM window, and it is
//! named `amiga.gary` because that is the part those decodes live in, not
//! because the part is modelled.
//!
//! # Sources
//!
//! *Amiga Hardware Reference Manual*, Commodore-Amiga Inc., 3rd edition,
//! Appendix D ("System Memory Maps") for the map and p. 223 for the reset
//! state; the M68000 User's Manual for the reset sequence; the *A500/A2000
//! Technical Reference Manual* §7.3 and A500 schematics #312511-02 and
//! #312511-03 for how a 256 KiB ROM sits in the window; the TRM's §7.3 PAL
//! equations, Table 6-1, the `$C0_0000` note and "Clock Warning", and the
//! *A500/A2000 Gary Specification*, for bank 6. No emulator source of any
//! licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Media, Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, Mapping, MemAttrs, MemOps, MemResult, RamStore, Region,
    RegionRef, RomStore, RomWrite, UnassignedPolicy,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, WireId, WireSink};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine file writes.
pub const CLASS_NAME: &str = "amiga.gary";

/// Snapshot version for this class's chunk encoding. 2 added the slow RAM's
/// contents after the `OVL` level.
const STATE_VERSION: u32 = 2;

/// The name of the region a `map` statement places at `$C0_0000`.
pub const BANK6_REGION: &str = "bank6";

/// How much of bank 6 is decoded as RAM-or-registers: `$C0_0000`–`$D7_FFFF`,
/// Appendix D's "Internal expansion (slow) memory" row and the first two
/// `/RGAE` terms of the A2000 PAL.
pub const BANK6_LEN: u64 = 0x18_0000;

/// What Gary's `ERAM` term decodes when a card grounds `NEXP`:
/// `$C0_0000`–`$C7_FFFF`. The only card size `slow-ram` accepts besides none.
pub const ERAM_LEN: u64 = 512 * 1024;

/// How often the chip registers repeat where `/RGAE` is decoded: `A1`–`A8`
/// reach the register-address bus and nothing above them does, so every
/// 512 bytes.
pub const RGA_SPAN: u64 = 0x200;

/// The name of the region a `map` statement places at `$E0_0000`.
pub const EXT_REGION: &str = "ext";

/// How much the extended-ROM window decodes: `$E0_0000`–`$E7_FFFF`, Gary's
/// `NROM` term.
pub const EXT_WINDOW: u64 = 512 * 1024;

/// The name of the input pin the CIA drives.
pub const OVL_PIN: &str = "ovl";

/// The name of the region a `map` statement places at address zero.
pub const OVERLAY_REGION: &str = "overlay";

/// How much of the window the ROM's select covers: `$00_0000`–`$07_FFFF`, the
/// `A19`–`A23` decode of the A2000 PAL's `/ROME` term. A smaller ROM repeats
/// through it; see the module documentation.
pub const ROM_WINDOW: u64 = 512 * 1024;

// ---------------------------------------------------------------------------
// the decoder
// ---------------------------------------------------------------------------

/// The window at address zero, and the two things it can be pointed at.
#[derive(Debug)]
struct Overlay {
    /// How many bytes it decodes.
    len: u64,
    /// `OVL` as the CIA drives it: true is asserted, which is the ROM.
    ///
    /// An atomic rather than a lock: this is read on every instruction fetch
    /// the processor makes before the overlay is cleared, and on every chip-RAM
    /// access afterwards.
    ovl: AtomicBool,
    /// The Kickstart ROM, in a space of this object's own. `None` until bind.
    rom: Mutexed,
    /// Chip RAM, likewise.
    ram: Mutexed,
}

/// A resolved source: one region, in a private space, at base zero.
///
/// Named rather than inlined so the two fields read the same way.
type Mutexed = crate::core::sync::Mutex<Option<Arc<AddressSpace>>>;

impl Overlay {
    fn new(len: u64) -> Overlay {
        use crate::core::sync::LockRank;
        Overlay {
            len,
            // Asserted out of reset: the CIA's port A is all inputs and the
            // line is pulled up, so a board that has not run any code yet has
            // the ROM at zero. This is what makes the processor able to start.
            ovl: AtomicBool::new(true),
            rom: Mutexed::with_rank(LockRank::LEAF, None),
            ram: Mutexed::with_rank(LockRank::LEAF, None),
        }
    }

    /// The space an access should be forwarded into, cloned out so the leaf
    /// lock is released before the forwarded access takes a `TOPOLOGY` guard.
    fn target(&self) -> Option<Arc<AddressSpace>> {
        if self.ovl.load(Ordering::Relaxed) {
            self.rom.lock().clone()
        } else {
            self.ram.lock().clone()
        }
    }
}

impl MemOps for Overlay {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        // `attrs` travels unchanged, `MemAttrs::debug` included: a decoder has
        // no state to disturb and the memory behind it makes its own decision.
        let Some(space) = self.target() else {
            return Err(BusError::Unassigned);
        };
        space.read_bytes(offset, dst, attrs)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some(space) = self.target() else {
            return Err(BusError::Unassigned);
        };
        space.write_bytes(offset, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        // Whatever is on the far side decides. A decoder that imposed a width
        // of its own would refuse accesses the memory behind it accepts, and
        // the byte order is the board's to declare on the `map` statement.
        AccessConstraints::ANY
    }
}

// ---------------------------------------------------------------------------
// bank 6's register decode
// ---------------------------------------------------------------------------

/// Bank 6 wherever `/RGAE` is decoded: the chip registers, every 512 bytes.
///
/// It forwards `offset mod RGA_SPAN` into the register file `custom` names,
/// which is what an address with only `A1`–`A8` on the register-address bus
/// comes to.
#[derive(Debug)]
struct Rga {
    /// The register file, in a private space of this object's own at zero.
    /// `None` until bind.
    custom: Mutexed,
}

impl Rga {
    fn target(&self) -> Option<Arc<AddressSpace>> {
        self.custom.lock().clone()
    }
}

impl MemOps for Rga {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        // `attrs` unchanged, `debug` included: the register file decides what
        // a debugger's read may disturb, exactly as it does at `$DF_F000`.
        let Some(space) = self.target() else {
            return Err(BusError::Unassigned);
        };
        space.read_bytes(offset % RGA_SPAN, dst, attrs)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some(space) = self.target() else {
            return Err(BusError::Unassigned);
        };
        space.write_bytes(offset % RGA_SPAN, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        // The register file's own terms (`amiga.custom`): a byte or a word,
        // big-endian, no bursts. A 68000 makes a longword two word cycles
        // itself, so each half arrives here on its own address and is decoded
        // on it, as at `$DF_F000`.
        AccessConstraints {
            min: Width::U8,
            natural_alignment: false,
            ..AccessConstraints::word(Width::U16, Endian::Big)
        }
    }
}

// ---------------------------------------------------------------------------
// the pin
// ---------------------------------------------------------------------------

/// The `OVL` input.
#[derive(Debug)]
struct OvlPin {
    overlay: Arc<Overlay>,
    inputs: FanIn,
}

impl WireSink for OvlPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        // Wired-or across whatever drives the net, which is what `FanIn` is
        // for; on a real board it is one CIA pin and nothing else.
        self.inputs.set(src, level);
        self.overlay
            .ovl
            .store(self.inputs.any_high(), Ordering::Relaxed);
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// The `OVL` overlay decoder, bank 6, and the extended-ROM window.
#[derive(Debug)]
pub struct Gary {
    overlay: Arc<Overlay>,
    region: RegionRef,
    /// The objects named by `rom` and `ram`, resolved at bind.
    rom_path: String,
    ram_path: String,
    /// The register file named by `custom`, resolved at bind; `None` leaves
    /// the register part of bank 6 unmapped, so it floats.
    custom_path: Option<String>,
    /// The trapdoor card's RAM, when `slow-ram` fitted one.
    slow: Option<Arc<RamStore>>,
    /// Bank 6's register decode, when `custom` named a register file.
    rga: Option<Arc<Rga>>,
    /// `$C0_0000`–`$D7_FFFF`: the slow RAM, then the registers repeating.
    bank6: RegionRef,
    /// `$E0_0000`–`$E7_FFFF`: the extended ROM, or an empty container.
    ext: RegionRef,
    /// The pin, kept alive here: a net holds only a `Weak` to its sinks
    /// (`ROADMAP.md` §4.3).
    pin: crate::core::sync::Mutex<Option<Arc<OvlPin>>>,
}

impl Gary {
    /// Build the decoder.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `rom`, `ram` or `size` is missing or of the wrong
    /// kind, if `size` is zero, if `slow-ram` is neither none nor the 512 KiB
    /// Gary's `ERAM` term decodes, if the `ext` image cannot repeat evenly
    /// through its 512 KiB window, or if a property nothing here accepts was
    /// given.
    pub fn new(props: &Props) -> Result<Gary> {
        use crate::core::sync::LockRank;
        let mut r = props.reader();
        let rom_path = r.require_link("rom")?.as_str().to_string();
        let ram_path = r.require_link("ram")?.as_str().to_string();
        let size = r.require_size("size")?;
        let custom_path = r.optional_link("custom")?.map(|l| l.as_str().to_string());
        let slow_len = r.or_size("slow-ram", 0)?;
        let ext_image = r.optional_media("ext")?.map(Media::to_bytes);
        r.finish()?;
        if size == 0 {
            return Err(Error::Property(String::from(
                "property `size`: an overlay that decodes no bytes cannot be mapped",
            )));
        }
        if slow_len != 0 && slow_len != ERAM_LEN {
            return Err(Error::Property(format!(
                "property `slow-ram`: {slow_len:#x} bytes; Gary decodes a trapdoor card as \
                 512 KiB at $C00000 (its ERAM term) or not at all, so `0` or `512K`"
            )));
        }
        let overlay = Arc::new(Overlay::new(size));
        let region = Arc::new(Region::io(
            "amiga.gary.overlay",
            size,
            Arc::clone(&overlay) as Arc<dyn MemOps>,
        ));

        // Bank 6. The RAM is big-endian like everything else a 68000 stores,
        // declared on the region because a container's leaves carry their own
        // byte order.
        let slow = (slow_len > 0).then(|| Arc::new(RamStore::new(slow_len)));
        let rga = custom_path.as_ref().map(|_| {
            Arc::new(Rga {
                custom: Mutexed::with_rank(LockRank::LEAF, None),
            })
        });
        let mut children = alloc::vec::Vec::new();
        if let Some(store) = &slow {
            let ram = Region::ram("amiga.gary.slow", Arc::clone(store)).with_endian(Endian::Big);
            children.push(Mapping::new(Arc::new(ram), 0));
        }
        if let Some(rga) = &rga {
            let io = Region::io(
                "amiga.gary.rga",
                BANK6_LEN - slow_len,
                Arc::clone(rga) as Arc<dyn MemOps>,
            );
            children.push(Mapping::new(Arc::new(io), slow_len));
        }
        let bank6 = Arc::new(Region::container("amiga.gary.bank6", BANK6_LEN, children));

        let ext = Arc::new(ext_region(ext_image)?);
        Ok(Gary {
            overlay,
            region,
            rom_path,
            ram_path,
            custom_path,
            slow,
            rga,
            bank6,
            ext,
            pin: crate::core::sync::Mutex::with_rank(LockRank::LEAF, None),
        })
    }

    /// Give bank 6 the register file it repeats, in a private space of its
    /// own — what `bind` does with the object `custom` names.
    ///
    /// Public for the reason [`Gary::attach`] is. A decoder built without
    /// `custom` has no register decode to give it to, and ignores the call.
    ///
    /// # Errors
    ///
    /// If the region cannot be mapped into the private space.
    pub fn attach_custom(&self, region: &RegionRef, bits: u32) -> Result<()> {
        let Some(rga) = &self.rga else {
            return Ok(());
        };
        let space = AddressSpace::new(format!("{CLASS_NAME}.rga"), bits)
            .with_unassigned(UnassignedPolicy::OPEN_BUS);
        space.topology().map(Arc::clone(region), 0)?;
        *rga.custom.lock() = Some(Arc::new(space));
        Ok(())
    }

    /// How many bytes of slow RAM the trapdoor card brings: 0 with no card.
    #[must_use]
    pub fn slow_ram(&self) -> u64 {
        self.slow.as_ref().map_or(0, |s| s.len())
    }

    /// Whether `OVL` is asserted — whether the ROM is what answers at zero.
    #[must_use]
    pub fn overlaid(&self) -> bool {
        self.overlay.ovl.load(Ordering::Relaxed)
    }

    /// How many bytes the window decodes.
    #[must_use]
    pub fn len(&self) -> u64 {
        self.overlay.len
    }

    /// Whether it decodes none — it never does; `new` refuses a zero size.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.overlay.len == 0
    }

    /// Give the decoder a source region, in a private space of its own.
    ///
    /// Public so a test or an embedder that builds a machine by hand can do
    /// what `bind` does from a machine file.
    ///
    /// Chip RAM is mapped as it is. The ROM is repeated through the first
    /// [`ROM_WINDOW`] bytes of the window, because a part with fewer address
    /// pins than the socket ignores the top ones; anything of the window past
    /// that floats while `OVL` is up.
    ///
    /// # Errors
    ///
    /// If chip RAM is shorter than the window, which would leave part of
    /// address zero decoding nothing once `OVL` drops; or if the ROM is empty,
    /// larger than [`ROM_WINDOW`], or a size that does not repeat evenly
    /// through it — a part ignoring its top address lines repeats at a power of
    /// two.
    pub fn attach(&self, which: Side, region: &RegionRef, bits: u32) -> Result<()> {
        let refuse = |why: String| Error::Config {
            at: String::from(CLASS_NAME),
            message: why,
        };
        let space = AddressSpace::new(format!("{CLASS_NAME}.{}", which.name()), bits)
            .with_unassigned(UnassignedPolicy::OPEN_BUS);
        match which {
            Side::Ram => {
                if region.len() < self.overlay.len {
                    return Err(refuse(format!(
                        "the overlay decodes {:#x} bytes and its ram source holds only {:#x}",
                        self.overlay.len,
                        region.len()
                    )));
                }
                space.topology().map(Arc::clone(region), 0)?;
            }
            Side::Rom => {
                let len = region.len();
                if len == 0 || len > ROM_WINDOW || !ROM_WINDOW.is_multiple_of(len) {
                    return Err(refuse(format!(
                        "a {len:#x}-byte rom cannot repeat evenly through the {ROM_WINDOW:#x} \
                         bytes its select decodes"
                    )));
                }
                let span = self.overlay.len.min(ROM_WINDOW);
                if len >= span {
                    space.topology().map(Arc::clone(region), 0)?;
                } else {
                    let mirror = Region::mirror(
                        format!("{CLASS_NAME}.rom-mirror"),
                        Arc::clone(region),
                        span,
                    )?;
                    space.topology().map(Arc::new(mirror), 0)?;
                }
            }
        }
        let slot = match which {
            Side::Rom => &self.overlay.rom,
            Side::Ram => &self.overlay.ram,
        };
        *slot.lock() = Some(Arc::new(space));
        Ok(())
    }
}

/// The `$E0_0000` window for an extended-ROM image, or for none.
///
/// No bytes is an empty socket, and an empty socket is an **empty container**:
/// nothing in the window answers, so every access falls through to the board
/// space's own `unassigned` policy — exactly what the range did before this
/// window existed. A ROM smaller than the window repeats through it, as a part
/// with fewer address pins does (see the overlay's 256 KiB case above).
fn ext_region(image: Option<Arc<[u8]>>) -> Result<Region> {
    let Some(bytes) = image.filter(|b| !b.is_empty()) else {
        return Ok(Region::container(
            "amiga.gary.ext",
            EXT_WINDOW,
            alloc::vec::Vec::new(),
        ));
    };
    let len = bytes.len() as u64;
    if len > EXT_WINDOW || !EXT_WINDOW.is_multiple_of(len) {
        return Err(Error::Config {
            at: String::from(CLASS_NAME),
            message: format!(
                "an extended rom of {len:#x} bytes cannot repeat evenly through the \
                 {EXT_WINDOW:#x} bytes at $E00000"
            ),
        });
    }
    let rom = Region::rom(
        "amiga.gary.ext",
        Arc::new(RomStore::new(bytes.to_vec())),
        // Dropped on the bus, as the Kickstart socket's writes are.
        RomWrite::Ignore,
    )
    .with_endian(Endian::Big);
    if len == EXT_WINDOW {
        return Ok(rom);
    }
    Region::mirror("amiga.gary.ext-mirror", Arc::new(rom), EXT_WINDOW)
}

/// Which of the overlay's two memories is being named.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// The Kickstart ROM — what answers while `OVL` is asserted.
    Rom,
    /// Chip RAM — what answers once the CIA has cleared `OVL`.
    Ram,
}

impl Side {
    /// The machine-file property this source is named by.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Side::Rom => "rom",
            Side::Ram => "ram",
        }
    }
}

impl Device for Gary {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region and the wire
        // graph brings the pin.
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // Both kinds. The processor is about to fetch its reset vector from
        // whatever is at zero, and a board whose overlay did not come back would
        // reset into empty RAM.
        //
        // The CIA will re-announce its pin during the post-reset sweep
        // (`ROADMAP.md` §4.3) and may put it straight back down; that is the
        // right order, because the level it publishes then is the level its own
        // reset left it at.
        self.overlay.ovl.store(true, Ordering::Relaxed);
        // Power clears the card's RAM and a reset line does not, as for any
        // other `ram` (`machine::builtin`).
        if kind.is_power_on()
            && let Some(slow) = &self.slow
        {
            let _ = slow.fill(0, slow.len(), 0);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // The pin level, for the reason `st.syscfg` saves its input latches: a
        // restore does not re-run the wire graph, so a decoder that forgot
        // which way it was pointing would come back with the ROM over a
        // running system's vector table.
        w.write_bool(self.overlaid())?;
        // The card's RAM, which is state like chip RAM's: Kickstart 1.3 puts
        // `ExecBase` in it. No bytes with no card. The extended ROM is not
        // saved, for the reason the `rom` class gives: it is the image the
        // caller bound.
        let mut bytes = alloc::vec![0u8; usize::try_from(self.slow_ram()).unwrap_or(0)];
        if let Some(slow) = &self.slow {
            slow.read_at(0, &mut bytes)?;
        }
        w.write_bytes(&bytes)?;
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ovl = r.read_bool()?;
        let bytes: &[u8] = r.read_bytes()?;
        if bytes.len() as u64 != self.slow_ram() {
            return Err(Error::State(format!(
                "snapshot has {} byte(s) of slow RAM, this board has {}",
                bytes.len(),
                self.slow_ram()
            )));
        }
        if let Some(slow) = &self.slow {
            slow.write_at(0, bytes)?;
        }
        self.overlay.ovl.store(ovl, Ordering::Relaxed);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | OVERLAY_REGION => Some(Arc::clone(&self.region)),
            BANK6_REGION => Some(Arc::clone(&self.bank6)),
            EXT_REGION => Some(Arc::clone(&self.ext)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port != OVL_PIN {
            return None;
        }
        let sink = Arc::new(OvlPin {
            overlay: Arc::clone(&self.overlay),
            inputs: FanIn::new(sources),
        });
        *self.pin.lock() = Some(Arc::clone(&sink));
        Some(SinkPin { sink, line: 0 })
    }
}

/// The machine layer's half: the decoder has to be told what it decodes.
impl Instance for Gary {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let bits = ctx.space().map_or(32, |s| s.bits());
        for (which, path) in [(Side::Rom, &self.rom_path), (Side::Ram, &self.ram_path)] {
            let region = ctx.region(path, "").map_err(|e| Error::Config {
                at: ctx.path().to_string(),
                message: format!(
                    "`{}` has to name a memory object this decoder can forward into: {e}",
                    which.name()
                ),
            })?;
            self.attach(which, &region, bits)?;
        }
        if let Some(path) = &self.custom_path {
            let region = ctx.region(path, "").map_err(|e| Error::Config {
                at: ctx.path().to_string(),
                message: format!(
                    "`custom` has to name the chip-register decode bank 6 repeats: {e}"
                ),
            })?;
            self.attach_custom(&region, bits)?;
        }
        Ok(())
    }
}

/// The `amiga.gary` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the Amiga's address decode: the `OVL` overlay at zero, bank 6 (trapdoor RAM or the \
              chip registers) and an extended-ROM window",
    properties: &[
        PropertySpec {
            name: "rom",
            kind: ValueKind::Link,
            required: true,
            summary: "the memory object that answers while `OVL` is asserted",
        },
        PropertySpec {
            name: "ram",
            kind: ValueKind::Link,
            required: true,
            summary: "the memory object that answers once `OVL` is cleared",
        },
        PropertySpec {
            name: "size",
            kind: ValueKind::Size,
            required: true,
            summary: "how many bytes the window at address zero decodes",
        },
        PropertySpec {
            name: "custom",
            kind: ValueKind::Link,
            required: false,
            summary: "the chip-register decode bank 6 repeats wherever no slow RAM answers",
        },
        PropertySpec {
            name: "slow-ram",
            kind: ValueKind::Size,
            required: false,
            summary: "the trapdoor card's RAM at $C00000: 0 (no card, the default) or 512K",
        },
        PropertySpec {
            name: "ext",
            kind: ValueKind::Media,
            required: false,
            summary: "the media slot for an extended ROM at $E00000; no bytes is no ROM",
        },
    ],
    construct: |props| Ok(Box::new(Gary::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gary::new(props)?)))
}

/// What the validator should know about `amiga.gary`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("rom", ValueKind::Link))
        .prop(PropSchema::new("ram", ValueKind::Link))
        .prop(PropSchema::new("size", ValueKind::Size))
        .prop(PropSchema::new("custom", ValueKind::Link))
        .prop(PropSchema::new("slow-ram", ValueKind::Size))
        .prop(PropSchema::new("ext", ValueKind::Media))
        .region("")
        .region(OVERLAY_REGION)
        .region(BANK6_REGION)
        .region(EXT_REGION)
        .port(OVL_PIN, PortDir::In)
}

#[cfg(test)]
mod tests;
