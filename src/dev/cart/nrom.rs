//! NROM — iNES mapper 0.
//!
//! Source: the NESdev wiki pages [NROM](https://www.nesdev.org/wiki/NROM),
//! [Mapper](https://www.nesdev.org/wiki/Mapper) and
//! [Cartridge connector](https://www.nesdev.org/wiki/Cartridge_connector).
//!
//! NROM is not a mapper at all — it is the absence of one. The board wires the
//! cartridge connector straight to two mask ROMs and ties CIRAM A10 to one PPU
//! address line, and that is the whole of it. There is no bank register, so
//! there is nothing to write and nothing to snapshot but the RAM.
//!
//! ```text
//!   CPU space                             PPU space
//!   ─────────                             ─────────
//!   $6000-$7FFF  work RAM (Family Basic)  $0000-$1FFF  CHR ROM or CHR RAM
//!   $8000-$BFFF  PRG ROM                  $2000-$2FFF  nametables (CIRAM)
//!   $C000-$FFFF  PRG ROM, or $8000 again  $3000-$3EFF  the same, mirrored
//! ```
//!
//! # Everything here is a region, not a handler
//!
//! The 16 KiB variant (NROM-128) presents its ROM twice because address line
//! A14 is simply not connected. That is a **repeating window**
//! ([`Region::mirror`]), so it flattens to one dispatch entry with a modulus
//! rather than to two copies of the data or to an I/O handler that masks an
//! address. Nametable mirroring is four 1 KiB aliases onto the console's CIRAM,
//! which is likewise what the hardware is: one address line, wired one way or
//! the other.
//!
//! The result is that a guest read of `$FFFC` costs a table lookup and a memcpy,
//! with no virtual call anywhere on the path.
//!
//! # CIRAM: the console's RAM, the cartridge's wiring
//!
//! The 2 KiB of nametable RAM is on the console's board, not on the cartridge;
//! the cartridge only drives one of its address lines (and, for a four-screen
//! board, supplies 2 KiB of its own alongside it). The *arrangement*, though,
//! is entirely the cartridge's — it is a solder pad on the board — and it is
//! recorded in byte 6 of the iNES header.
//!
//! Which is why the board holds the store. A machine description reaches an
//! aperture through [`Device::region`], which is answered while the memory map
//! is being built — before `Instance::bind`, and long before any device has
//! been told about any other. There is no moment at which the cartridge could
//! be handed the console object's RAM and still publish a region named by a
//! `map` statement. So the choice is between the board owning 2 KiB that
//! belongs to the console, and every `.machine` file hard-coding a mirroring
//! the cartridge already knows — and the second is a bug in every horizontally
//! mirrored game.
//!
//! [`Nrom::ciram`] hands the store back out, [`Nrom::save`](Device::save)
//! carries it, and the four-screen VRAM — which *is* cartridge state — sits
//! beside it.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{Error, Result};
use crate::core::nvram::BatteryRam;
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AddressSpace, Mapping, MappingId, RamStore, Region, RegionRef, RomWrite};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::machine::realize::Instance;

use super::ines::{Cartridge, Chr};

/// The CPU window a cartridge's work RAM is decoded into: `$6000-$7FFF`.
const WORK_RAM_BASE: u64 = 0x6000;
/// Size of that window.
const WORK_RAM_WINDOW: u64 = 0x2000;
/// The CPU window PRG ROM is decoded into: `$8000-$FFFF`.
const PRG_BASE: u64 = 0x8000;
/// Size of that window — and the most PRG ROM NROM can address.
const PRG_WINDOW: u64 = 0x8000;
/// The PPU window the pattern tables live in: `$0000-$1FFF`.
const CHR_BASE: u64 = 0x0000;
/// Size of that window.
const CHR_WINDOW: u64 = 0x2000;
/// Where the nametables are decoded: `$2000-$2FFF`.
const NAMETABLE_BASE: u64 = 0x2000;
/// Four 1 KiB nametables.
const NAMETABLE_WINDOW: u64 = 0x1000;
/// One nametable.
const NAMETABLE_SIZE: u64 = 0x0400;
/// Where the nametables appear again: `$3000-$3EFF`. The last 256 bytes of the
/// PPU's 14-bit space are palette RAM, which is inside the PPU and not the
/// cartridge's to map.
const NAMETABLE_MIRROR_BASE: u64 = 0x3000;
/// Size of that second window.
const NAMETABLE_MIRROR_WINDOW: u64 = 0x0f00;
/// The console's nametable RAM.
const CIRAM_LEN: u64 = 0x0800;
/// How much address space a 6502 has.
const CPU_SPACE_LEN: u64 = 0x1_0000;
/// How much the PPU decodes.
const PPU_SPACE_LEN: u64 = 0x4000;

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// Version 2 added CIRAM to the chunk: the board now holds the console's
/// nametable RAM so that it can publish a wired-up `nametables` region, and a
/// store the device owns is a store the device snapshots.
const STATE_VERSION: u32 = 2;

/// The class name a machine description would use.
const CLASS_NAME: &str = "nes.nrom";

/// What [`Nrom::install`] added, so it can be undone.
///
/// Returned rather than remembered inside the device: a mapping id belongs to
/// the space that issued it, and a device that cached one would be asserting it
/// knows which space that was. Hand this back to [`Nrom::uninstall`].
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct CartMappings {
    /// Mappings added to the CPU's address space.
    pub cpu: Vec<MappingId>,
    /// Mappings added to the PPU's address space.
    pub ppu: Vec<MappingId>,
}

/// An NROM cartridge, ready to be mapped into a machine.
///
/// Two-phase like every device (`ROADMAP.md` §4.4): [`Nrom::new`] validates the
/// cartridge against what the board can actually decode and builds the region
/// tree, and nothing is observable until [`Nrom::install`] places it in an
/// address space.
#[derive(Debug)]
pub struct Nrom {
    cart: Cartridge,
    /// `$8000-$FFFF`, repeating if the ROM is smaller than the window.
    prg_window: RegionRef,
    /// `$0000-$1FFF` in the PPU's space.
    chr_window: RegionRef,
    /// `$6000-$7FFF`, if the board has any work RAM.
    work_ram_window: Option<RegionRef>,
    /// That work RAM as a front end keeps it between runs, when the header's
    /// battery bit says it survives a power cycle ([`ExportId::BATTERY_RAM`]).
    battery: Option<Arc<BatteryRam>>,
    /// The extra 2 KiB a four-screen board carries. Genuinely cartridge state.
    vram: Option<Arc<RamStore>>,
    /// That same VRAM as a mappable region, so a machine file can place it.
    vram_region: Option<RegionRef>,
    /// The console's 2 KiB of nametable RAM. See the [module docs](self) for
    /// why the board holds it.
    ciram: Arc<RamStore>,
    /// `$2000-$2FFF`: four 1 KiB windows onto [`Nrom::ciram`] (and, on a
    /// four-screen board, onto [`Nrom::vram`]), wired the way this cartridge
    /// wires CIRAM A10.
    nametables: RegionRef,
}

impl Nrom {
    /// Build the board for `cart`.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] when the cartridge is not something an NROM board
    /// could be: a different mapper number, more PRG or CHR ROM than the fixed
    /// windows can address, or a size that is not a power of two and so cannot
    /// be produced by leaving address lines unconnected.
    pub fn new(cart: Cartridge) -> Result<Nrom> {
        if cart.mapper() != 0 {
            return Err(config(format!(
                "cartridge names mapper {}, which is not NROM (0)",
                cart.mapper()
            )));
        }

        let prg = cart.prg_rom();
        check_window("PRG ROM", prg.len(), PRG_WINDOW)?;
        let prg_rom = Arc::new(Region::rom(
            "nes.nrom.prg-rom",
            prg.clone(),
            RomWrite::Ignore,
        ));
        // A repeating window rather than two mappings: NROM-128 leaves A14
        // disconnected, so the same 16 KiB answers at $8000 and $C000. One flat
        // entry with a modulus is that, exactly, and it is also what makes the
        // 32 KiB case the identical code path with a period of one.
        let prg_window = Arc::new(Region::mirror("nes.nrom.prg", prg_rom, PRG_WINDOW)?);

        let chr_window = match cart.chr() {
            Chr::Rom(rom) => {
                check_window("CHR ROM", rom.len(), CHR_WINDOW)?;
                let region = Arc::new(Region::rom(
                    "nes.nrom.chr-rom",
                    rom.clone(),
                    RomWrite::Ignore,
                ));
                Arc::new(Region::mirror("nes.nrom.chr", region, CHR_WINDOW)?)
            }
            Chr::Ram(ram) => {
                check_window("CHR RAM", ram.len(), CHR_WINDOW)?;
                let region = Arc::new(Region::ram("nes.nrom.chr-ram", ram.clone()));
                Arc::new(Region::mirror("nes.nrom.chr", region, CHR_WINDOW)?)
            }
        };

        let work_ram_window = match cart.work_ram() {
            None => None,
            Some(ram) => {
                check_window("work RAM", ram.len(), WORK_RAM_WINDOW)?;
                let region = Arc::new(Region::ram("nes.nrom.work-ram", ram.clone()));
                Some(Arc::new(Region::mirror(
                    "nes.nrom.work",
                    region,
                    WORK_RAM_WINDOW,
                )?))
            }
        };

        let battery = cart
            .work_ram()
            .filter(|_| cart.battery())
            .and_then(|ram| BatteryRam::new(Arc::clone(ram)));

        let vram = if cart.mirroring().needs_cartridge_vram() {
            Some(Arc::new(RamStore::new(CIRAM_LEN)))
        } else {
            None
        };

        let vram_region = vram
            .as_ref()
            .map(|v| Arc::new(Region::ram("nes.nrom.vram", Arc::clone(v))) as RegionRef);

        // Built here rather than in `Device::region`, for the reason every
        // other window is: two `map` statements naming one aperture must get
        // one region, or the machine has two identities for one piece of RAM.
        let ciram = Arc::new(RamStore::new(CIRAM_LEN));
        let nametables = Arc::new(nametables(cart.mirroring(), &ciram, vram.as_ref())?);

        Ok(Nrom {
            cart,
            prg_window,
            chr_window,
            work_ram_window,
            battery,
            vram,
            vram_region,
            ciram,
            nametables,
        })
    }

    /// Build the board from an iNES or NES 2.0 image.
    ///
    /// # Errors
    ///
    /// Everything [`Cartridge::from_ines`] rejects, plus everything
    /// [`Nrom::new`] does.
    pub fn from_image(bytes: &[u8]) -> Result<Nrom> {
        Nrom::new(Cartridge::from_ines(bytes)?)
    }

    /// Build the board from machine-description properties.
    ///
    /// The image arrives as the `rom` property, which a machine file writes as
    /// the *name* of a media slot (`rom = "cart"`) and the realizer replaces
    /// with the bytes bound to that slot — see
    /// [`MediaTable`](crate::machine::MediaTable). A caller assembling `Props`
    /// itself puts a [`Value::Media`](crate::core::props::Value::Media) there
    /// directly.
    ///
    /// # Errors
    ///
    /// If `rom` is missing or unbound, if the image does not parse, or if the
    /// cartridge is not something an NROM board could be.
    pub fn from_props(props: &Props) -> Result<Nrom> {
        let mut r = props.reader();
        let image = r.require_media("rom")?.to_bytes();
        r.finish()?;
        Nrom::from_image(&image)
    }

    /// The cartridge this board holds.
    #[must_use]
    pub const fn cartridge(&self) -> &Cartridge {
        &self.cart
    }

    /// The extra nametable RAM a four-screen board carries.
    #[must_use]
    pub const fn cartridge_vram(&self) -> Option<&Arc<RamStore>> {
        self.vram.as_ref()
    }

    /// The console's 2 KiB of nametable RAM, which this board wires and holds.
    ///
    /// See the [module docs](self): the RAM is the console's, but the *wiring*
    /// is the cartridge's, and a region cannot be published without both.
    #[must_use]
    pub const fn ciram(&self) -> &Arc<RamStore> {
        &self.ciram
    }

    /// Map the board into a CPU space and a PPU space. **Retopology.**
    ///
    /// Everything the board decodes, including the four nametable windows onto
    /// [`Nrom::ciram`] — see the [module docs](self).
    ///
    /// This is what [`Device::realize`] will call once `RealizeCtx` can hand a
    /// device its address spaces; until then it is the seam a machine builder
    /// uses directly. A machine described in the DSL does not need it: it names
    /// `cart.prg`, `cart.chr` and `cart.nametables` in `map` statements.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if either space is too small to be a NES bus, or if a
    /// mapping does not fit.
    pub fn install(&self, cpu: &AddressSpace, ppu: &AddressSpace) -> Result<CartMappings> {
        if cpu.size() < CPU_SPACE_LEN {
            return Err(config(format!(
                "CPU space `{}` is {:#x} bytes; a 6502 bus is {CPU_SPACE_LEN:#x}",
                cpu.name(),
                cpu.size()
            )));
        }
        if ppu.size() < PPU_SPACE_LEN {
            return Err(config(format!(
                "PPU space `{}` is {:#x} bytes; the PPU decodes {PPU_SPACE_LEN:#x}",
                ppu.name(),
                ppu.size()
            )));
        }

        // Build every region before mapping any of them, so a failure leaves
        // the spaces untouched rather than half-populated.
        let nametables = Arc::clone(&self.nametables);
        let nametable_mirror = Arc::new(Region::alias(
            "nes.nrom.nametables-mirror",
            nametables.clone(),
            0,
            NAMETABLE_MIRROR_WINDOW,
        )?);

        // One topology guard per space, and never both at once: two locks at
        // the same rank is a lock-order violation (`core::sync`), so a
        // cross-space install is two sequential batches rather than one atomic
        // step. Regions were all built above, so the first batch cannot fail
        // for a reason the second would not have caught.
        let mut mappings = CartMappings::default();
        {
            let mut topo = cpu.topology();
            if let Some(work) = &self.work_ram_window {
                mappings.cpu.push(topo.map(work.clone(), WORK_RAM_BASE)?);
            }
            mappings
                .cpu
                .push(topo.map(self.prg_window.clone(), PRG_BASE)?);
        }
        {
            let mut topo = ppu.topology();
            mappings
                .ppu
                .push(topo.map(self.chr_window.clone(), CHR_BASE)?);
            mappings.ppu.push(topo.map(nametables, NAMETABLE_BASE)?);
            mappings
                .ppu
                .push(topo.map(nametable_mirror, NAMETABLE_MIRROR_BASE)?);
        }
        Ok(mappings)
    }

    /// Undo an [`install`](Nrom::install). **Retopology.**
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if a mapping is not one of that space's.
    pub fn uninstall(
        &self,
        cpu: &AddressSpace,
        ppu: &AddressSpace,
        mappings: &CartMappings,
    ) -> Result<()> {
        // Sequential guards, for the same reason `install` uses them.
        {
            let mut topo = cpu.topology();
            for id in &mappings.cpu {
                topo.unmap(*id)?;
            }
        }
        {
            let mut topo = ppu.topology();
            for id in &mappings.ppu {
                topo.unmap(*id)?;
            }
        }
        Ok(())
    }

    /// Every store this device owns that a snapshot has to carry, in a fixed
    /// order.
    ///
    /// Fixed order because it is the wire format: work RAM, then CHR RAM, then
    /// four-screen VRAM, then CIRAM, each length-prefixed and each possibly
    /// absent. CIRAM is never absent, but it is encoded the same way as the
    /// rest so that the reader stays one loop.
    fn mutable_stores(&self) -> [Option<&Arc<RamStore>>; 4] {
        [
            self.cart.work_ram(),
            self.cart.chr().as_ram(),
            self.vram.as_ref(),
            Some(&self.ciram),
        ]
    }
}

/// The `$2000-$2FFF` container: four 1 KiB windows onto CIRAM, wired the way
/// the board wires CIRAM A10.
///
/// A free function rather than a method because it runs inside [`Nrom::new`],
/// before there is an `Nrom` to call it on — the region has to exist by the
/// time a `map` statement asks for it (see the [module docs](self)).
fn nametables(
    mirroring: super::ines::Mirroring,
    ciram: &Arc<RamStore>,
    vram: Option<&Arc<RamStore>>,
) -> Result<Region> {
    let console = Arc::new(Region::ram("nes.ciram", ciram.clone()));
    let cart_vram = vram.map(|v| Arc::new(Region::ram("nes.nrom.vram", v.clone())));

    let mut children = Vec::with_capacity(4);
    for (slot, bank) in mirroring.banks().into_iter().enumerate() {
        let (target, index) = if bank < 2 {
            (&console, u64::from(bank))
        } else {
            let vram = cart_vram.as_ref().ok_or_else(|| {
                config(String::from(
                    "four-screen mirroring needs cartridge VRAM, which this board has none of",
                ))
            })?;
            (vram, u64::from(bank) - 2)
        };
        let name = match slot {
            0 => "nes.nrom.nt0",
            1 => "nes.nrom.nt1",
            2 => "nes.nrom.nt2",
            _ => "nes.nrom.nt3",
        };
        let window = Region::alias(name, target.clone(), index * NAMETABLE_SIZE, NAMETABLE_SIZE)?;
        children.push(Mapping::new(window, slot as u64 * NAMETABLE_SIZE));
    }
    Ok(Region::container(
        "nes.nrom.nametables",
        NAMETABLE_WINDOW,
        children,
    ))
}

/// Reject a ROM or RAM size an NROM board could not present in `window`.
///
/// Power of two because the only way a board makes a small ROM fill a large
/// window is by leaving high address lines unconnected, which halves the period
/// each time.
fn check_window(what: &str, len: u64, window: u64) -> Result<()> {
    if len == 0 {
        return Err(config(format!(
            "NROM needs some {what}; the cartridge has none"
        )));
    }
    if len > window {
        return Err(config(format!(
            "{what} is {len:#x} bytes, more than NROM's {window:#x} window can address"
        )));
    }
    if !len.is_power_of_two() {
        return Err(config(format!(
            "{what} is {len:#x} bytes, which no arrangement of address lines produces"
        )));
    }
    Ok(())
}

fn config(message: String) -> Error {
    Error::Config {
        at: String::from(CLASS_NAME),
        message,
    }
}

/// Copy a RAM store out into a `Vec` for snapshotting.
fn read_store(store: &RamStore) -> Result<Vec<u8>> {
    let len = usize::try_from(store.len())
        .map_err(|_| Error::State(String::from("RAM larger than the host address space")))?;
    let mut buf = alloc::vec![0u8; len];
    store
        .read_at(0, &mut buf)
        .map_err(|e| Error::State(format!("cannot read cartridge RAM: {e}")))?;
    Ok(buf)
}

/// The device class, for the registry and for `rsemu describe`.
pub static NROM_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "NES NROM cartridge (iNES mapper 0): fixed PRG and CHR windows, no banking",
    properties: &[PropertySpec {
        name: "rom",
        kind: ValueKind::Media,
        required: true,
        summary: "the iNES image, as the name of a media slot (`rom = \"cart\"`)",
    }],
    construct: |props| Ok(Box::new(Nrom::from_props(props)?)),
};

/// Add [`NROM_CLASS`] to a registry.
///
/// Registration is explicit per feature (`ROADMAP.md` §4.4) — there is no
/// link-time magic here and there will not be.
///
/// # Errors
///
/// [`Error::Config`] if the class name is already taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&NROM_CLASS)
}

impl Device for Nrom {
    fn class(&self) -> &'static DeviceClass {
        &NROM_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Deliberately empty. The board's windows are placed by `map`
        // statements, which the realizer runs after every device has realized
        // — the memory map is a statement in the machine file rather than a
        // decision inside the cartridge (`ROADMAP.md` §5). `Nrom::install` is
        // still there for a caller assembling a NES without the DSL.
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        // Named windows only: a cartridge has no single aperture — it decodes
        // in two different address spaces — so `map … = cart` with no region
        // would have to guess which one was meant.
        match name {
            "prg" => Some(Arc::clone(&self.prg_window)),
            "chr" => Some(Arc::clone(&self.chr_window)),
            "work" => self.work_ram_window.clone(),
            "vram" => self.vram_region.clone(),
            // The whole point of the exercise: `$2000-$2FFF` already wired for
            // *this* cartridge's mirroring, so a machine file asks the board
            // which way the pads are cut instead of guessing. Map it twice —
            // at `$2000` and again, clipped to `$0F00`, at `$3000`.
            "nametables" => Some(Arc::clone(&self.nametables)),
            _ => None,
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.battery.as_ref()?.answer(which)
    }

    fn reset(&self, kind: ResetKind) {
        // A reset line does not clear RAM — only power does. Cold reset zeroes
        // the volatile stores rather than leaving them at whatever the last run
        // left, because "undefined at power-on" and "deterministic" cannot both
        // be true and determinism is the non-negotiable one (`ROADMAP.md` §0).
        if !kind.is_power_on() {
            return;
        }
        if let Some(chr) = self.cart.chr().as_ram() {
            let _ = chr.fill(0, chr.len(), 0);
        }
        if let Some(vram) = &self.vram {
            let _ = vram.fill(0, vram.len(), 0);
        }
        let _ = self.ciram.fill(0, self.ciram.len(), 0);
        if let Some(work) = self.cart.work_ram() {
            // Battery-backed RAM survives a power cycle. That is the entire
            // point of the battery.
            if !self.cart.battery() {
                let _ = work.fill(0, work.len(), 0);
            }
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // ROM contents are not architectural state: they come from the image
        // and cannot change, so serializing them would put megabytes of
        // constant into every snapshot (`ROADMAP.md` §4.5).
        for store in self.mutable_stores() {
            match store {
                Some(s) => {
                    w.write_bool(true)?;
                    w.write_bytes(&read_store(s)?)?;
                }
                None => w.write_bool(false)?,
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        for (i, store) in self.mutable_stores().into_iter().enumerate() {
            let name = ["work RAM", "CHR RAM", "four-screen VRAM", "CIRAM"][i];
            let present = r.read_bool()?;
            match (present, store) {
                (false, None) => {}
                (true, Some(s)) => {
                    let bytes = r.read_bytes()?;
                    if bytes.len() as u64 != s.len() {
                        return Err(Error::State(format!(
                            "snapshot has {} byte(s) of {name}, but this cartridge has {}",
                            bytes.len(),
                            s.len()
                        )));
                    }
                    s.write_at(0, bytes)
                        .map_err(|e| Error::State(format!("cannot restore {name}: {e}")))?;
                }
                (true, None) => {
                    return Err(Error::State(format!(
                        "snapshot has {name}, but this cartridge has none"
                    )));
                }
                (false, Some(_)) => {
                    return Err(Error::State(format!(
                        "snapshot has no {name}, but this cartridge has some"
                    )));
                }
            }
        }
        Ok(())
    }
}

/// The machine layer's half: NROM has no clock, no pins and no space of its
/// own, so binding it is nothing at all.
///
/// The `impl` still has to exist — a class with no [`Instance`] publishes no
/// regions to the machine graph, and `map cpubus 0x8000 = cart.prg` would be
/// told the class publishes none.
impl Instance for Nrom {}

/// Bind [`NROM_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Nrom::from_props(props)?)))
}

/// What the validator should know about `nes.nrom`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("rom", ValueKind::Media).required())
        .region("prg")
        .region("chr")
        .region("work")
        .region("vram")
        .region("nametables")
}

#[cfg(test)]
mod tests;
