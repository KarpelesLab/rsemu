//! The CD32's CD-ROM drive: the disc in the tray and where the head is.
//!
//! One class, `amiga.cd`. It is the *mechanism* — a drive holding a disc — and
//! not a controller: [`super::akiko`] is the CD32's controller and is what a
//! guest talks to. The split is `ata.disk`'s and `pc.ide`'s and it holds for
//! the same reason: this file contains no register offset and no interrupt,
//! and Akiko contains no sector layout.
//!
//! The Developer Notes (*Amiga CD32 Developer Notes*, Revision 3,
//! Commodore-Amiga Inc.) describe the drive in one line each — "Top loading
//! double speed CD-ROM drive", 300 KB/s, and "Create an ISO-9660 image file
//! suitable for making the gold (master) disc" — and say nothing about its
//! interface. So the *disc* is modelled from the disc standards and the
//! interface is where [`super::akiko`] stops.
//!
//! # What a disc is, and which images this reads
//!
//! [`crate::dev::disc`], and not one line of it is here. Sector layout — 2048
//! bytes of user data or 2352-byte raw frames, told apart by ECMA-130 §14.1's
//! sync pattern — Mode 1 and Mode 2 Form 1 user-data extraction, the
//! minute/second/frame conversion with §20's 150-frame lead-in, and the
//! synthesised one-data-track table of contents are all bus-neutral facts
//! about a compact disc, and an ATAPI drive on a completely different cable
//! needs every one of them. That module's documentation argues each; this file
//! adds the *drive*: a tray, a head position, and the two-phase construction
//! and snapshot contract a machine object owes.
//!
//! **No audio track**, no `.cue` sheet, no subchannel and so no CD+G, no
//! multi-session and no Mode 2 Form 2 data. The Developer Notes list
//! "ISO-9660 CD-ROM, Audio CD, CD+G" as the drive's formats and the other two
//! are simply not done, rather than half done.
//!
//! # Speed
//!
//! "Double speed", 150 frames a second doubled, is recorded in
//! [`FRAMES_PER_SECOND`](crate::dev::disc::FRAMES_PER_SECOND) and used by
//! nothing: no command reaches this drive (see [`super::akiko`]), so there is
//! no transfer whose duration it could set. It is written down next to the
//! machine because the first command that ever arrives will want it.
//!
//! # `MemAttrs::debug`
//!
//! This class has no register window at all, so there is nothing for a debug
//! access to be careful of. Its only guest-visible surface is through
//! [`super::akiko`], which has its own rule.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::RamStore;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::disc::{Disc, Layout, Toc, USER_BYTES};
use crate::dev::medium::{self, Medium};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

/// The class name a machine file writes.
pub const CLASS_NAME: &str = "amiga.cd";

/// Snapshot version for this class's chunk encoding.
const STATE_VERSION: u32 = 1;

// ---------------------------------------------------------------------------
// the seam Akiko holds
// ---------------------------------------------------------------------------

/// What a controller can ask the mechanism.
///
/// [`ExportId::CD_DRIVE`] carries it. Cloning it is cloning the handle, not
/// the disc.
#[derive(Debug, Clone)]
pub struct DrivePort {
    inner: Arc<Inner>,
}

impl DrivePort {
    /// Whether there is a disc in the tray.
    #[must_use]
    pub fn has_disc(&self) -> bool {
        self.inner.disc.lock().is_some()
    }

    /// How many logical blocks that disc has, or zero with an empty tray.
    #[must_use]
    pub fn sectors(&self) -> u64 {
        self.inner.disc.lock().as_ref().map_or(0, Disc::sectors)
    }

    /// How its sectors are laid out in the image, or `None` with no disc.
    #[must_use]
    pub fn layout(&self) -> Option<Layout> {
        self.inner.disc.lock().as_ref().map(Disc::layout)
    }

    /// The disc's table of contents, or `None` with no disc.
    #[must_use]
    pub fn toc(&self) -> Option<Toc> {
        self.inner.disc.lock().as_ref().map(Disc::toc)
    }

    /// Read logical block `lba`'s 2048 bytes of user data, and leave the head
    /// there.
    ///
    /// # Errors
    ///
    /// [`Error::State`] with no disc in the tray, past the last block, or
    /// when the image cannot be read.
    pub fn read(&self, lba: u64, dst: &mut [u8; USER_BYTES as usize]) -> Result<()> {
        {
            let tray = self.inner.disc.lock();
            let Some(disc) = tray.as_ref() else {
                return Err(Error::State(String::from("amiga.cd: no disc in the tray")));
            };
            disc.read_block(CLASS_NAME, lba, dst)?;
        }
        *self.inner.at.lock() = lba;
        Ok(())
    }

    /// Where the head is: the block last read, zero out of reset.
    #[must_use]
    pub fn at(&self) -> u64 {
        *self.inner.at.lock()
    }
}

/// The drive's shared insides.
#[derive(Debug)]
struct Inner {
    /// Behind a lock because the tray opens while the machine runs — see
    /// this file's `Removable` impl.
    disc: Mutex<Option<Disc>>,
    /// The block last read. A real mechanism's head is somewhere, and this is
    /// the only thing about the drive that moves.
    at: Mutex<u64>,
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// The CD32's CD-ROM drive.
#[derive(Debug)]
pub struct CdRom {
    inner: Arc<Inner>,
}

impl CdRom {
    /// Validate `props` and load the tray.
    ///
    /// An `image` slot with no bytes — which is what a front end binds when
    /// nobody names a disc — is an **empty tray**, not an error. That is a
    /// CD32 at its boot screen.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a property nothing here accepts, and
    /// [`Error::Config`] for an image whose length is not a whole number of
    /// sectors in the layout it is in.
    pub fn new(props: &Props) -> Result<CdRom> {
        let mut r = props.reader();
        let media = r.optional_media("image")?;
        r.finish()?;

        // A medium the host installed under the slot's name wins over the
        // bytes in the media table, exactly as `ata.disk` has it: a run that
        // named a file meant that file.
        let supplied = match (props.hosts(), media.as_ref()) {
            (Some(hosts), Some(m)) => medium::get(hosts, m.name())?.and_then(|slot| slot.take()),
            _ => None,
        };
        let medium: Option<Arc<dyn Medium>> = match (supplied, media.as_ref()) {
            (Some(m), _) => Some(m),
            (None, Some(m)) if !m.is_empty() => Some(store(m.bytes())),
            _ => None,
        };
        CdRom::holding(medium)
    }

    /// The drive with `medium` in the tray, or empty with `None`.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if the image is not a whole number of sectors.
    pub fn holding(medium: Option<Arc<dyn Medium>>) -> Result<CdRom> {
        let disc = match medium {
            None => None,
            // Both layouts, because a CD32 master is delivered as an ISO and a
            // rip of one is raw frames, and `dev::disc` reads either. Which it
            // is, is decided by the sync pattern rather than by the length —
            // see that module for why a modulus cannot settle it.
            Some(bytes) => Some(Disc::open(CLASS_NAME, bytes)?),
        };
        Ok(CdRom {
            inner: Arc::new(Inner {
                disc: Mutex::with_rank(TRAY_RANK, disc),
                at: Mutex::with_rank(LockRank::DEVICE, 0),
            }),
        })
    }

    /// The handle a controller holds.
    #[must_use]
    pub fn port(&self) -> DrivePort {
        DrivePort {
            inner: Arc::clone(&self.inner),
        }
    }

    /// The door a host changes the disc through.
    #[must_use]
    pub fn media(&self) -> medium::MediaPort {
        medium::MediaPort::new(Arc::clone(&self.inner) as Arc<dyn medium::Removable>)
    }
}

/// Where the tray's lock sits in the ranked order.
///
/// Below the head position it is taken beside, and nothing is taken while it
/// is held: a sector read reaches the medium and no further.
pub const TRAY_RANK: LockRank = LockRank::new(0x5800);

/// The one bay this class has.
const BAY: &str = "tray";

impl medium::Removable for Inner {
    fn bays(&self) -> Vec<medium::MediaBay> {
        let held = self
            .disc
            .lock()
            .as_ref()
            .map(|d| (d.medium().describe(), d.sectors()));
        alloc::vec![medium::MediaBay {
            name: String::from(BAY),
            summary: String::from("the CD32's disc tray"),
            medium: held.map(|(describe, sectors)| medium::MediumInfo {
                describe: if describe.is_empty() {
                    format!("a disc of {sectors} logical blocks, in memory")
                } else {
                    describe
                },
                capacity: sectors * USER_BYTES,
                // A CD is read-only and this mechanism has no write path.
                write_protected: true,
            }),
        }]
    }

    fn insert(&self, name: &str, disc: Arc<dyn Medium>, _write_protect: bool) -> Result<()> {
        if name != BAY {
            return Err(no_such_bay(name));
        }
        // Opened before the tray is touched: a medium that is not a whole
        // number of sectors leaves the drive as it was.
        let disc = Disc::open(CLASS_NAME, disc)?;
        *self.disc.lock() = Some(disc);
        // The head goes back to the start of the disc, because the new disc
        // is not the one the last block was read from.
        //
        // **What the guest is told: nothing.** `super::akiko` carries no
        // disc-change message, because the message format `cd.device` uses
        // could not be recovered from a boot with an empty tray and inventing
        // one would be a fiction (that file says so at length). So a swap is
        // visible to a host and to `DrivePort`, and a CD32 that has already
        // decided the tray is empty stays decided. That is a gap in *Akiko*,
        // and it is named here rather than papered over: this door is the
        // half of the mechanism that does work.
        *self.at.lock() = 0;
        Ok(())
    }

    fn eject(&self, name: &str) -> Result<()> {
        if name != BAY {
            return Err(no_such_bay(name));
        }
        *self.disc.lock() = None;
        *self.at.lock() = 0;
        Ok(())
    }
}

/// What this class says about a bay it does not have.
fn no_such_bay(name: &str) -> Error {
    Error::Config {
        at: name.to_string(),
        message: format!("{CLASS_NAME} has one bay, `{BAY}`"),
    }
}

impl Device for CdRom {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the controller holds the port, and a disc is not a
        // region.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // A drive recalibrates to the start of the disc; the disc stays in it.
        *self.inner.at.lock() = 0;
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        match which {
            ExportId::CD_DRIVE => Some(Export::Opaque(
                Arc::new(self.port()) as Arc<dyn core::any::Any + Send + Sync>
            )),
            ExportId::REMOVABLE_MEDIA => Some(self.media().export()),
            _ => None,
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u64(*self.inner.at.lock())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let at = r.read_u64()?;
        let sectors = self.inner.disc.lock().as_ref().map_or(0, Disc::sectors);
        if at != 0 && at >= sectors {
            return Err(Error::State(format!(
                "amiga.cd: a head at block {at} on a disc of {sectors} blocks"
            )));
        }
        *self.inner.at.lock() = at;
        Ok(())
    }
}

impl Instance for CdRom {}

/// The `amiga.cd` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the CD32's double-speed CD-ROM drive: a disc of 2048-byte user data or 2352-byte \
              frames, and a one-track table of contents",
    properties: &[PropertySpec {
        name: "image",
        kind: ValueKind::Media,
        required: false,
        summary: "the disc: an ISO 9660 image, or raw frames. No bytes is an empty tray",
    }],
    construct: |props| Ok(Box::new(CdRom::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(CdRom::new(props)?)))
}

/// What the validator should know about `amiga.cd`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME).prop(PropSchema::new("image", ValueKind::Media))
}

/// A flat buffer holding `bytes`, as a medium.
fn store(bytes: &[u8]) -> Arc<dyn Medium> {
    let ram = RamStore::new(bytes.len() as u64);
    // A fresh store nobody else has a handle on; the write cannot fail.
    let _ = ram.write_at(0, bytes);
    Arc::new(ram) as Arc<dyn Medium>
}

#[cfg(test)]
mod tests;
