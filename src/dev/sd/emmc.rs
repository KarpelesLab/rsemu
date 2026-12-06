//! `mmc.emmc`: an eMMC device, soldered to a board's SD/MMC bus.
//!
//! An eMMC speaks the MultiMediaCard protocol that the SD card's grew out
//! of, and most of the two is the same: the state machine, the card status,
//! `CMD2`/`CMD7`/`CMD9`/`CMD13`, single and multiple block transfers,
//! `CMD12` and `CMD23`. So this is [`SdCard`] with an `MmcParts`, and what
//! the card model does differently for one is in its `mmc_command` path:
//!
//! | Command | eMMC (JESD84-B51) | here |
//! | --- | --- | --- |
//! | `CMD1` `SEND_OP_COND` | the OCR, R3, until power-up completes | ready on the first poll; the OCR has the 2.7-3.6 V window, 1.70-1.95 V, and access mode `10b` (sector) on a part above 2 GB |
//! | `CMD3` `SET_RELATIVE_ADDR` | the **host** gives the RCA | taken from the argument, R1 — 0 included, see below |
//! | `CMD7` `SELECT/DESELECT_CARD` | selected by its own RCA, deselected by any other | by address match alone, so a part whose RCA is 0 is selected by `CMD7` to 0 |
//! | `CMD6` `SWITCH` | write one byte of the `EXT_CSD` modes segment, R1b | the segment's writable bytes taken — `BUS_WIDTH`, `HS_TIMING` and `PARTITION_CONFIG` checked, the cache, power-off notification, background-operation, write-protect, erase-group, boot-bus and power-class bytes stored; a read-only byte, a property or a bad value sets `SWITCH_ERROR` |
//! | `CMD8` `SEND_EXT_CSD` | 512 bytes on the data lines | the factory `EXT_CSD` with the current modes segment |
//! | `CMD55`, `ACMD`s, `SEND_IF_COND` | no such commands | illegal: no response |
//!
//! `CMD0` with `0xF0F0F0F0` (pre-idle) or `0xFFFFFFFA` (boot initiation) is
//! a reset to idle like `GO_IDLE_STATE`: boot operation is not modelled.
//!
//! **RCA 0.** JESD84-B51 reserves address 0 and has `CMD7` to it deselect
//! every device. A host that drives an eMMC with an SD card's `CMD3` —
//! argument 0, the R1 parsed as an R6 for "the address the card published",
//! which is 0 — then addresses the device as 0 throughout; OneKey's Pro
//! bootloader is such a host, and it runs on its own hardware. The model
//! takes the address as written and matches addresses as a comparator
//! does: a device given 0 answers `CMD9`, `CMD7` and `CMD13` sent to 0.
//!
//! # Partitions
//!
//! `PARTITION_CONFIG[2:0]`, `PARTITION_ACCESS`, picks what a block transfer
//! moves: the user area (`0`), `BOOT1` and `BOOT2` (`1`, `2`) or the RPMB
//! (`3`). The user area is the card's backing — host memory filled from the
//! `image` media slot, or a run's `--drive` — and the boot partitions are
//! arrays of `boot-size` bytes each (`BOOT_SIZE_MULT` × 128 KiB). The RPMB is
//! an array of `rpmb-size` bytes that a transfer reads and writes **as plain
//! blocks**: the authenticated-frame protocol (the HMAC key, the write
//! counter, the nonce) is not modelled — see *Not modelled*. A `CMD0` or a
//! power cycle puts `PARTITION_ACCESS` back to the user area and `BUS_WIDTH`
//! and `HS_TIMING` to zero; `PARTITION_CONFIG`'s boot bits stay, as a
//! non-volatile field does.
//!
//! # Registers
//!
//! * **CID** (§7.2): `MID`, `CBX` = `01b` (BGA), `OID`, the six-character
//!   `PNM`, `PRV`, `PSN`, `MDT` with the year counted from 2013 (an
//!   `EXT_CSD_REV` above 4), and its CRC7.
//! * **CSD** (§7.3): `CSD_STRUCTURE` = 3 (the version is in the `EXT_CSD`),
//!   `SPEC_VERS` = 4, 512-byte read and write blocks, the command classes 0,
//!   2, 4, 5, 6, 7 and 8, and a capacity: `C_SIZE`/`C_SIZE_MULT` for a part
//!   up to 2 GB, and `C_SIZE` = `0xFFF` above it, where only `SEC_COUNT`
//!   counts.
//! * **`EXT_CSD`** (§7.4): `SEC_COUNT` (212-215), `DEVICE_TYPE` (196) high
//!   speed at 26 and 52 MHz and DDR at 52 MHz, `CSD_STRUCTURE` (194) = 2, `EXT_CSD_REV` (192) = 8
//!   (v5.1), `BOOT_SIZE_MULT` (226), `RPMB_SIZE_MULT` (168), `HC_ERASE_GRP_SIZE`
//!   and `HC_WP_GRP_SIZE` (224, 221) = 1, `REL_WR_SEC_C` (222) = 1,
//!   `S_CMD_SET` (504) = 1; every writable byte of the modes segment zero.
//!
//! # Not modelled
//!
//! RPMB's authenticated access, boot operation and the boot acknowledge,
//! sleep (`CMD5`), high-priority interrupt, the cache, background
//! operations, general-purpose partitions and enhanced areas, packed
//! commands, command queuing, HS200/HS400 timing, and write protection by
//! group. Programming takes no time, as on [`SdCard`].
//!
//! # Sources
//!
//! JEDEC **JESD84-B51** (*Embedded MultiMediaCard (e•MMC) Electrical
//! Standard 5.1*), in the parts JEDEC publishes and vendors restate in their
//! public eMMC datasheets: the device states and the command set (§6.4,
//! §6.10, Tables 49-58), `SWITCH` (§6.6.1), partitions (§6.2.4), the card
//! status (§6.13), the OCR (§7.1), CID (§7.2), CSD (§7.3) and `EXT_CSD`
//! (§7.4) register layouts. The protocol half shared with SD cards is
//! [`super::card`]'s, from the SD Physical Layer Simplified Specification.
//! No emulator source of any licence was consulted, and none of this came
//! from an operating system's MMC subsystem.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use super::card::{BLOCK, IdentityText, MAX_STANDARD_CAPACITY, MmcParts, SdCard, crc7};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::RamStore;
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::dev::medium;
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

use super::card::Identity;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "mmc.emmc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The unit `BOOT_SIZE_MULT` and `RPMB_SIZE_MULT` count in: 128 KiB.
pub const PARTITION_UNIT: u64 = 128 * 1024;

/// Put `value` into `reg`'s bits `hi..=lo`, bit 127 being the first byte's
/// most significant.
fn set_bits(reg: &mut [u8; 16], hi: u32, lo: u32, value: u32) {
    for bit in lo..=hi {
        let on = (value >> (bit - lo)) & 1 != 0;
        let byte = 15 - (bit / 8) as usize;
        let mask = 1u8 << (bit % 8);
        if on {
            reg[byte] |= mask;
        } else {
            reg[byte] &= !mask;
        }
    }
}

/// The register's CRC7 and end bit, in its last byte.
fn seal(reg: &mut [u8; 16]) {
    reg[15] = (crc7(&reg[..15]) << 1) | 1;
}

/// An eMMC CID (JESD84-B51 §7.2, Table 75).
fn mmc_cid(text: IdentityText<'_>, oid: u8) -> [u8; 16] {
    let mut cid = [0u8; 16];
    cid[0] = text.manufacturer;
    // CBX, bits 113:112: 01b, BGA.
    cid[1] = 0b01;
    cid[2] = oid;
    let name = text.product.as_bytes();
    for (i, slot) in cid[3..9].iter_mut().enumerate() {
        *slot = name.get(i).copied().unwrap_or(b' ');
    }
    cid[9] = text.revision;
    cid[10..14].copy_from_slice(&text.serial.to_be_bytes());
    // MDT: the month in bits 15:12, the year in 11:8 counted from 2013 for an
    // EXT_CSD_REV above 4.
    let year = text.year.saturating_sub(2013).min(15) as u8;
    cid[14] = (text.month << 4) | year;
    seal(&mut cid);
    cid
}

/// An eMMC CSD (§7.3, Table 76).
fn mmc_csd(capacity: u64) -> [u8; 16] {
    let mut csd = [0u8; 16];
    set_bits(&mut csd, 127, 126, 3); // CSD_STRUCTURE: in EXT_CSD
    set_bits(&mut csd, 125, 122, 4); // SPEC_VERS: 4.x and later
    set_bits(&mut csd, 119, 112, 0x27); // TAAC: 1 ms
    set_bits(&mut csd, 111, 104, 0x01); // NSAC
    set_bits(&mut csd, 103, 96, 0x32); // TRAN_SPEED: 26 MHz
    set_bits(&mut csd, 95, 84, 0x1f5); // CCC: classes 0, 2, 4, 5, 6, 7, 8
    set_bits(&mut csd, 83, 80, 9); // READ_BL_LEN: 512
    let (c_size, mult) = if capacity > MAX_STANDARD_CAPACITY {
        (0xfff, 7)
    } else {
        // capacity = (C_SIZE + 1) × 2^(C_SIZE_MULT + 2) × 512: the smallest
        // multiplier that brings C_SIZE inside twelve bits.
        let blocks = capacity / BLOCK;
        let mut mult = 0u32;
        while mult < 7 && blocks >> (mult + 2) > 4096 {
            mult += 1;
        }
        ((blocks >> (mult + 2)).saturating_sub(1) as u32, mult)
    };
    set_bits(&mut csd, 73, 62, c_size);
    set_bits(&mut csd, 49, 47, mult);
    set_bits(&mut csd, 28, 26, 2); // R2W_FACTOR
    set_bits(&mut csd, 25, 22, 9); // WRITE_BL_LEN: 512
    seal(&mut csd);
    csd
}

/// The factory `EXT_CSD` (§7.4, Table 79).
fn ext_csd(capacity: u64, boot_size: u64, rpmb_size: u64) -> [u8; 512] {
    let mut e = [0u8; 512];
    let sectors = u32::try_from(capacity / BLOCK).unwrap_or(u32::MAX);
    e[212..216].copy_from_slice(&sectors.to_le_bytes()); // SEC_COUNT
    e[504] = 1; // S_CMD_SET: the standard command set
    e[226] = (boot_size / PARTITION_UNIT) as u8; // BOOT_SIZE_MULT
    e[224] = 1; // HC_ERASE_GRP_SIZE: 512 KiB
    e[222] = 1; // REL_WR_SEC_C
    e[221] = 1; // HC_WP_GRP_SIZE
    // DEVICE_TYPE: high speed at 26 and 52 MHz, and dual data rate at 52 MHz
    // on a 1.8 V or 3 V interface.
    e[196] = 0x07;
    e[194] = 2; // CSD_STRUCTURE: 1.2
    e[192] = 8; // EXT_CSD_REV: 5.1
    e[168] = (rpmb_size / PARTITION_UNIT) as u8; // RPMB_SIZE_MULT
    e
}

fn config(message: String) -> Error {
    Error::Config {
        at: String::from(CLASS_NAME),
        message,
    }
}

/// A partition's size from a property: a whole number of 128 KiB units,
/// up to 255 of them.
fn partition_size(name: &str, bytes: u64) -> Result<u64> {
    if !bytes.is_multiple_of(PARTITION_UNIT) || bytes / PARTITION_UNIT > 255 {
        return Err(config(format!(
            "`{name}` is a whole number of 128 KiB units up to 255 of them, not {bytes} byte(s)"
        )));
    }
    Ok(bytes)
}

/// An eMMC as a machine-description object.
///
/// Soldered: it goes into its slot at construction and stays there, so it
/// has no card-detect pin and no removable-media door.
pub struct EmmcDevice {
    card: Arc<SdCard>,
}

impl fmt::Debug for EmmcDevice {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EmmcDevice")
            .field("card", &self.card)
            .finish()
    }
}

impl EmmcDevice {
    /// Validate `props`, build the device, and put it in its slot.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a missing or ill-typed property;
    /// [`Error::Config`] for a size that does not fit, or a slot that
    /// already holds a card.
    pub fn new(props: &Props) -> Result<EmmcDevice> {
        let mut r = props.reader();
        let drive = r.optional_str("drive")?;
        let supplied = match (drive, props.hosts()) {
            (Some(name), Some(hosts)) => medium::get(hosts, name)?.and_then(|slot| slot.take()),
            _ => None,
        };
        let capacity = match &supplied {
            Some(m) => {
                let _ = r.or_size("size", 0)?;
                m.capacity().div_ceil(BLOCK) * BLOCK
            }
            None => r.require_size("size")?,
        };
        if capacity == 0 || !capacity.is_multiple_of(BLOCK) {
            return Err(config(format!(
                "an eMMC holds a whole number of 512-byte sectors, and {capacity} is not one"
            )));
        }
        let sector_mode = r.or("sector-mode", capacity > MAX_STANDARD_CAPACITY)?;
        if !sector_mode && capacity > MAX_STANDARD_CAPACITY {
            return Err(config(String::from(
                "a part above 2 GB is addressed by sector (JESD84-B51 §7.1)",
            )));
        }
        let boot_size = partition_size("boot-size", r.or_size("boot-size", 4 * 1024 * 1024)?)?;
        let rpmb_size = partition_size("rpmb-size", r.or_size("rpmb-size", 4 * 1024 * 1024)?)?;
        let manufacturer = r.or_range("manufacturer", 0x15u64, 0..=0xff)? as u8;
        let oid = r.or_range("oem", 0x01u64, 0..=0xff)? as u8;
        let product = r.or_str("product", "RSEMMC")?.to_string();
        let revision = r.or_range("revision", 0x10u64, 0..=0xff)? as u8;
        let serial = r.or_range("serial", 1u64, 0..=0xffff_ffff)? as u32;
        let year = r.or_range("year", 2024u64, 2013..=2028)? as u16;
        let month = r.or_range("month", 1u64, 1..=12)? as u8;
        let slot = r.or_str("slot", super::DEFAULT_SLOT)?.to_string();
        let image = r
            .optional_media("image")?
            .map(crate::core::props::Media::to_bytes);
        r.finish()?;

        let text = IdentityText {
            manufacturer,
            oem: "",
            product: &product,
            revision,
            serial,
            year,
            month,
        };
        let id = Identity {
            capacity,
            high_capacity: sector_mode,
            read_only: false,
            cid: mmc_cid(text, oid),
            csd: mmc_csd(capacity),
            scr: [0; 8],
        };
        let parts = MmcParts {
            boot: [
                Arc::new(RamStore::try_new(boot_size)?),
                Arc::new(RamStore::try_new(boot_size)?),
            ],
            rpmb: Arc::new(RamStore::try_new(rpmb_size)?),
            ext_csd: ext_csd(capacity, boot_size, rpmb_size),
        };
        let card = Arc::new(SdCard::emmc(id, supplied, parts)?);
        if let Some(image) = image {
            if image.len() as u64 > capacity {
                return Err(config(format!(
                    "the bound image is {} byte(s) and the eMMC holds {capacity}",
                    image.len()
                )));
            }
            card.load_image(0, &image)?;
        }
        let holder = super::slots::attach(props, &slot)?;
        holder.insert(Arc::clone(&card)).map_err(|_| {
            config(format!(
                "two cards were put in the slot called `{slot}`; give one of them another `slot`"
            ))
        })?;
        Ok(EmmcDevice { card })
    }

    /// The device behind this object.
    #[must_use]
    pub fn card(&self) -> &Arc<SdCard> {
        &self.card
    }
}

/// The `mmc.emmc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an eMMC (JESD84-B51) on the SD/MMC bus: CMD1, EXT_CSD, SWITCH, boot and RPMB \
              partitions",
    properties: &[
        PropertySpec {
            name: "size",
            kind: ValueKind::Size,
            required: false,
            summary: "the user area, in bytes; required unless `drive` supplies it",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "the media slot holding the user area's initial contents (`--media emmc=`)",
        },
        PropertySpec {
            name: "drive",
            kind: ValueKind::Str,
            required: false,
            summary: "a media slot a run fills with a host file; wins over `size` and `image`",
        },
        PropertySpec {
            name: "slot",
            kind: ValueKind::Str,
            required: false,
            summary: "the named card slot a controller finds it in (default `sd0`)",
        },
        PropertySpec {
            name: "sector-mode",
            kind: ValueKind::Bool,
            required: false,
            summary: "sector addressing, OCR access mode 10b (default: above 2 GB)",
        },
        PropertySpec {
            name: "boot-size",
            kind: ValueKind::Size,
            required: false,
            summary: "each boot partition, a multiple of 128 KiB (default 4M)",
        },
        PropertySpec {
            name: "rpmb-size",
            kind: ValueKind::Size,
            required: false,
            summary: "the RPMB partition, a multiple of 128 KiB (default 4M)",
        },
        PropertySpec {
            name: "manufacturer",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CID's MID (default 0x15)",
        },
        PropertySpec {
            name: "oem",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CID's one-byte OID (default 1)",
        },
        PropertySpec {
            name: "product",
            kind: ValueKind::Str,
            required: false,
            summary: "the CID's six-character PNM",
        },
        PropertySpec {
            name: "revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CID's PRV",
        },
        PropertySpec {
            name: "serial",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CID's PSN",
        },
        PropertySpec {
            name: "year",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CID's manufacturing year, 2013 to 2028",
        },
        PropertySpec {
            name: "month",
            kind: ValueKind::Uint,
            required: false,
            summary: "the CID's manufacturing month, 1 to 12",
        },
    ],
    construct: |props| Ok(Box::new(EmmcDevice::new(props)?)),
};

impl Device for EmmcDevice {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The slot was claimed at construction, as `sd.card`'s is.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.card.power_cycle();
    }

    fn flush(&self) -> Result<()> {
        self.card.flush_media()
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.card.save(w)?;
        self.card.save_mmc(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.card.load(r)?;
        self.card.load_mmc(r)
    }
}

impl Instance for EmmcDevice {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(EmmcDevice::new(props)?)))
}

/// What the validator should know about `mmc.emmc`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("size", ValueKind::Size))
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("drive", ValueKind::Str))
        .prop(PropSchema::new("slot", ValueKind::Str))
        .prop(PropSchema::new("sector-mode", ValueKind::Bool))
        .prop(PropSchema::new("boot-size", ValueKind::Size))
        .prop(PropSchema::new("rpmb-size", ValueKind::Size))
        .prop(PropSchema::new("manufacturer", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("oem", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("product", ValueKind::Str))
        .prop(PropSchema::new("revision", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("serial", ValueKind::Uint).range(0, 0xffff_ffff))
        .prop(PropSchema::new("year", ValueKind::Uint).range(2013, 2028))
        .prop(PropSchema::new("month", ValueKind::Uint).range(1, 12))
}

#[cfg(test)]
mod tests;
