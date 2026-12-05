//! What the mask ROM and the second-stage bootloader do for an app, done in
//! the open: a stand-in for the ROM, and a direct boot of an ESP-IDF app
//! image off the flash.
//!
//! # Why not the ROM
//!
//! rsemu does not ship Espressif's ROM, and nothing here is derived from it.
//! On silicon the ROM reads the strapping pins and the eFuses, loads the
//! second-stage bootloader from flash offset `0x1000`, and that loader reads
//! the partition table, maps the app's flash-resident segments through the
//! cache MMU, copies the rest into internal RAM and jumps to the entry
//! point. Jade's published images carry no second-stage bootloader at all —
//! they are app images (`esp_image_header_t`), flashed into an app slot — so
//! the board does what those two stages are *documented* to leave behind,
//! from the image format and the TRM, and starts the PRO CPU at the app's
//! entry.
//!
//! # The direct boot
//!
//! At bind and at every reset, the app image at flash offset `app-offset`
//! (ESP-IDF's `esp_app_format.h`, read as data): a 24-byte header — magic
//! `0xE9`, segment count, SPI mode and size, the entry point, the chip id
//! (0 for the ESP32, 9 for the S3) and the revision range — then up to 16
//! segments, each a load address, a length and the bytes. For each segment:
//!
//! * one whose load address is in a flash window — the ESP32's DROM
//!   (`0x3f40_0000`) and IROM (`0x400c_2000`..`0x40c0_0000`), the S3's DBUS
//!   (`0x3c00_0000`) and IBUS (`0x4200_0000`) — is **mapped**: every 64 KiB
//!   page it covers gets an MMU entry pointing at the flash page its bytes
//!   are in, on both CPUs' tables, written through the address space as a
//!   bootloader writes them (ESP32 TRM v5.9 §4.3.2.2; the S3's table at
//!   `0x600c_5000`). The image keeps each such segment congruent with its
//!   address modulo 64 KiB, which is what makes that possible.
//! * every other segment — internal RAM, RTC memory — is **copied** to its
//!   load address through the address space.
//!
//! The checksum byte (the XOR of every segment byte with `0xEF`, at the end
//! of the 16-byte-padded segments) is checked and a mismatch reported, not
//! refused; so is a chip id that does not match the board.
//!
//! Then the PRO CPU's reset address (the core's
//! [`ExportId::RESET_ADDRESS`]) is pointed at a **trampoline** — rsemu's own
//! eight instructions in a 256-byte page the machine maps in reserved
//! address space (`0x4006_0000`, region `trampoline`) — that loads the
//! stack pointer and `PS` a ROM leaves behind and jumps to the entry. The
//! stack is the top of the internal RAM the ROM keeps for itself during boot
//! (`stack-pro`; ESP-IDF's memory layout reserves it until startup has
//! moved off it), and `PS` is user vector mode with the window overflow
//! exceptions enabled, at interrupt level 0.
//!
//! # The APP CPU
//!
//! ESP-IDF starts the APP CPU by calling the ROM's `ets_set_appcpu_boot_addr`
//! and then releasing the core's reset through DPORT (ESP32) or SYSTEM (S3).
//! The APP CPU's reset address points at the trampoline's second half,
//! which loads `stack-app` and jumps to the address held in a register:
//! `DPORT_APPCPU_CTRL_D` (`APPCPU_BOOT_ADDR`) on the ESP32,
//! `SYSTEM_CORE_1_CONTROL_1` (a message register) on the S3. The stand-in
//! ROM's `ets_set_appcpu_boot_addr`, at the address the ROM's published
//! linker script gives it (`esp32.rom.ld`: `0x4000689c`; `esp32s3.rom.ld`:
//! `0x40000720` — symbol addresses, read as data), writes its argument
//! there. That is the one ROM function modelled, by its documented ABI: a
//! windowed call taking the entry point in `a2`.
//!
//! # The stand-in ROM
//!
//! Region `rom` answers at `0x4000_0000` (the ESP32's 384 KiB internal ROM 0;
//! the S3's 256 KiB ROM 0 and 128 KiB ROM 1), region `rom-data` at the data
//! bus's view (the ESP32's separate 64 KiB ROM 1 at `0x3ff9_0000`; the S3's
//! ROM 1 again, at `0x3ff0_0000`). Unless a ROM image is supplied, they hold:
//!
//! * the window overflow and underflow handlers of *Xtensa ISA Reference
//!   Manual* §4.7.1.6 at `VECBASE`'s offsets — architecture-defined code
//!   every windowed program needs before its own vectors are installed;
//! * `j .` at every other vector and at the reset vector `0x4000_0400`, so
//!   a stray exception parks where a debugger can see it;
//! * `ets_set_appcpu_boot_addr`, above;
//! * zeros everywhere else, which decode as `ILL`: a call into any other ROM
//!   function raises `IllegalInstructionCause` at the function's address.
//!
//! `rom = "rom"` (a media slot) loads a ROM image instead, for firmware that
//! calls into the ROM: the user's own dump, a raw binary of the instruction
//! ROM (and `rom-data` for the ESP32's data ROM). It is never committed and
//! nothing fetches it. With a ROM image the APP CPU is left at the ROM's own
//! reset vector, since the ROM keeps its boot address itself; the PRO CPU
//! still starts at the app. ROM functions that depend on the ROM's own boot
//! having run — its data and BSS initialised by the PRO CPU's reset path,
//! which this boot skips — may not work.
//!
//! The device holds no state of its own (everything it writes is guest
//! memory or a core's reset address, rebuilt at every boot), so it has no
//! snapshot chunk.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::Chip;
use crate::bus::spi::{ChipSelect, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, ExportId, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Media, Props, ValueKind};
use crate::core::space::{
    AddressSpace, MemAttrs, RamStore, Region, RegionRef, RequesterId, RomStore, RomWrite,
};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::Width;
use crate::machine::{BindCtx, Instance};

/// The class name.
pub const CLASS_NAME: &str = "esp32.boot";

/// Where the trampoline page sits: reserved instruction-bus space on both
/// parts (ESP32 TRM Table 3.3-2; S3 TRM Table 4.3-1).
pub const TRAMPOLINE: u32 = 0x4006_0000;
/// The trampoline page's size.
pub const TRAMPOLINE_LEN: u64 = 0x100;
/// The app header's magic byte.
pub const MAGIC: u8 = 0xe9;
/// The most segments an image may have.
pub const MAX_SEGMENTS: usize = 16;
/// The `PS` the trampoline sets: `WOE` (bit 18) and `UM` (bit 5).
pub const PS_AT_ENTRY: u32 = (1 << 18) | (1 << 5);

/// Each part's facts.
#[derive(Debug, Clone, Copy)]
struct Part {
    chip_id: u16,
    rom_len: u64,
    rom_data_len: u64,
    /// `ets_set_appcpu_boot_addr`'s address.
    set_boot_addr: u32,
    /// Where the APP CPU's boot address is kept.
    boot_addr_reg: u32,
    stack_pro: u32,
    stack_app: u32,
    /// The MMU table's base, and whether entries are per-CPU (ESP32).
    mmu: u32,
}

const ESP32: Part = Part {
    chip_id: 0,
    rom_len: 384 << 10,
    rom_data_len: 64 << 10,
    set_boot_addr: 0x4000_689c,
    boot_addr_reg: 0x3ff0_0038,
    // ESP-IDF's ESP32 layout keeps 0x3ffe_0000..0x3ffe_4350 for the PRO
    // CPU's ROM data and stack, and 0x3ffe_4350..0x3ffe_8000 for the APP's.
    stack_pro: 0x3ffe_3f00,
    stack_app: 0x3ffe_7f00,
    mmu: 0x3ff1_0000,
};

const ESP32S3: Part = Part {
    chip_id: 9,
    rom_len: 384 << 10,
    rom_data_len: 128 << 10,
    set_boot_addr: 0x4000_0720,
    boot_addr_reg: 0x600c_0004,
    // The top of the S3's internal SRAM 1, below the region its ROM uses.
    stack_pro: 0x3fce_b700,
    stack_app: 0x3fce_9700,
    mmu: 0x600c_5000,
};

const fn part(chip: Chip) -> Part {
    match chip {
        Chip::Esp32 => ESP32,
        Chip::Esp32S3 => ESP32S3,
    }
}

// ---------------------------------------------------------------------------
// A few instruction words (Xtensa ISA Reference Manual §7.1 formats)
// ---------------------------------------------------------------------------

const fn rrr(op1: u32, op2: u32, r: u32, s: u32, t: u32) -> u32 {
    (op2 << 20) | (op1 << 16) | (r << 12) | (s << 8) | (t << 4)
}

const fn s32e(t: u32, s: u32, off: i32) -> u32 {
    rrr(9, 4, ((off + 64) >> 2) as u32, s, t)
}

const fn l32e(t: u32, s: u32, off: i32) -> u32 {
    rrr(9, 0, ((off + 64) >> 2) as u32, s, t)
}

const RFWO: u32 = 0x00_3400;
const RFWU: u32 = 0x00_3500;
const RSYNC: u32 = 0x00_2010;
const MEMW: u32 = 0x00_20c0;
/// `j .`: J with an offset of -4.
const J_SELF: u32 = 0xff_ff06;

/// `l32r at, literal` for an instruction at `pc`.
fn l32r(t: u32, pc: u32, literal: u32) -> u32 {
    let base = pc.wrapping_add(3) & !3;
    let off = (literal.wrapping_sub(base) as i32) >> 2;
    debug_assert!((-65536..0).contains(&off));
    (((off as u32) & 0xffff) << 8) | (t << 4) | 0x01
}

/// `l32i at, as, off`.
const fn l32i(t: u32, s: u32, off: u32) -> u32 {
    ((off >> 2) << 16) | (2 << 12) | (s << 8) | (t << 4) | 0x02
}

/// `s32i at, as, off`.
const fn s32i(t: u32, s: u32, off: u32) -> u32 {
    ((off >> 2) << 16) | (6 << 12) | (s << 8) | (t << 4) | 0x02
}

/// `wsr.ps at`.
const fn wsr_ps(t: u32) -> u32 {
    (1 << 20) | (3 << 16) | (230 << 8) | (t << 4)
}

/// `jx as`.
const fn jx(s: u32) -> u32 {
    (s << 8) | 0xa0
}

/// `entry as, frame`.
const fn entry(s: u32, frame: u32) -> u32 {
    ((frame >> 3) << 12) | (s << 8) | 0x36
}

/// `retw`.
const RETW: u32 = 0x00_0090;

/// Little-endian 24-bit words, appended.
fn put3(out: &mut [u8], at: usize, words: &[u32]) {
    for (i, w) in words.iter().enumerate() {
        out[at + 3 * i..at + 3 * i + 3].copy_from_slice(&w.to_le_bytes()[..3]);
    }
}

/// The ISA manual's window handlers (§4.7.1.6), at their offsets.
fn window_handlers(rom: &mut [u8]) {
    // VECBASE = 0x4000_0000: overflow/underflow for 4, 8 and 12.
    put3(
        rom,
        0x000,
        &[
            s32e(0, 5, -16),
            s32e(1, 5, -12),
            s32e(2, 5, -8),
            s32e(3, 5, -4),
            RFWO,
        ],
    );
    put3(
        rom,
        0x040,
        &[
            l32e(0, 5, -16),
            l32e(1, 5, -12),
            l32e(2, 5, -8),
            l32e(3, 5, -4),
            RFWU,
        ],
    );
    put3(
        rom,
        0x080,
        &[
            s32e(0, 9, -16),
            l32e(0, 1, -12),
            s32e(1, 9, -12),
            s32e(2, 9, -8),
            s32e(3, 9, -4),
            s32e(4, 0, -32),
            s32e(5, 0, -28),
            s32e(6, 0, -24),
            s32e(7, 0, -20),
            RFWO,
        ],
    );
    put3(
        rom,
        0x0c0,
        &[
            l32e(0, 9, -16),
            l32e(1, 9, -12),
            l32e(2, 9, -8),
            l32e(7, 1, -12),
            l32e(3, 9, -4),
            l32e(4, 7, -32),
            l32e(5, 7, -28),
            l32e(6, 7, -24),
            l32e(7, 7, -20),
            RFWU,
        ],
    );
    let mut over12 = alloc::vec![
        s32e(0, 13, -16),
        l32e(0, 1, -12),
        s32e(1, 13, -12),
        s32e(2, 13, -8),
        s32e(3, 13, -4),
    ];
    for (i, off) in (4..12).zip((-48..=-20).step_by(4)) {
        over12.push(s32e(i, 0, off));
    }
    over12.push(RFWO);
    put3(rom, 0x100, &over12);
    let mut under12 = alloc::vec![
        l32e(0, 13, -16),
        l32e(1, 13, -12),
        l32e(2, 13, -8),
        l32e(11, 1, -12),
        l32e(3, 13, -4),
    ];
    for (i, off) in (4..11).zip((-48..=-24).step_by(4)) {
        under12.push(l32e(i, 11, off));
    }
    under12.push(l32e(11, 11, -20));
    under12.push(RFWU);
    put3(rom, 0x140, &under12);
}

/// The stand-in ROM's bytes.
fn stand_in(p: Part) -> Vec<u8> {
    let mut rom = alloc::vec![0u8; p.rom_len as usize];
    window_handlers(&mut rom);
    // Every other vector, and the reset vector, parks.
    for off in [
        0x180, 0x1c0, 0x200, 0x240, 0x280, 0x2c0, 0x300, 0x340, 0x3c0, 0x400,
    ] {
        put3(&mut rom, off, &[J_SELF]);
    }
    // ets_set_appcpu_boot_addr(a2): its literal just below it.
    let f = p.set_boot_addr;
    let at = (f - 0x4000_0000) as usize;
    rom[at - 4..at].copy_from_slice(&p.boot_addr_reg.to_le_bytes());
    put3(
        &mut rom,
        at,
        &[
            entry(1, 32),
            l32r(3, f + 3, f - 4),
            s32i(2, 3, 0),
            MEMW,
            RETW,
        ],
    );
    rom
}

/// The trampoline page for `entry`.
fn trampoline(p: Part, entry_pc: u32) -> Vec<u8> {
    let mut page = alloc::vec![0u8; TRAMPOLINE_LEN as usize];
    let lit = |page: &mut Vec<u8>, off: usize, v: u32| {
        page[off..off + 4].copy_from_slice(&v.to_le_bytes())
    };
    lit(&mut page, 0x00, p.stack_pro);
    lit(&mut page, 0x04, entry_pc);
    lit(&mut page, 0x08, p.stack_app);
    lit(&mut page, 0x0c, p.boot_addr_reg);
    lit(&mut page, 0x10, PS_AT_ENTRY);
    let t = TRAMPOLINE;
    // The PRO CPU, at +0x20.
    let pro = 0x20u32;
    put3(
        &mut page,
        pro as usize,
        &[
            l32r(1, t + pro, t),
            l32r(2, t + pro + 3, t + 0x10),
            wsr_ps(2),
            RSYNC,
            l32r(3, t + pro + 12, t + 0x04),
            jx(3),
        ],
    );
    // The APP CPU, at +0x40.
    let app = 0x40u32;
    put3(
        &mut page,
        app as usize,
        &[
            l32r(1, t + app, t + 0x08),
            l32r(2, t + app + 3, t + 0x10),
            wsr_ps(2),
            RSYNC,
            l32r(3, t + app + 12, t + 0x0c),
            l32i(3, 3, 0),
            jx(3),
        ],
    );
    page
}

/// Where the PRO CPU enters the trampoline.
pub const PRO_ENTRY: u32 = TRAMPOLINE + 0x20;
/// Where the APP CPU enters it.
pub const APP_ENTRY: u32 = TRAMPOLINE + 0x40;

// ---------------------------------------------------------------------------
// The image
// ---------------------------------------------------------------------------

/// A parsed app image.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Image {
    /// The entry point.
    pub entry: u32,
    /// The chip id in the extended header.
    pub chip_id: u16,
    /// Each segment: load address, offset of its bytes in the image, length.
    pub segments: Vec<(u32, usize, usize)>,
    /// Whether the checksum byte matched.
    pub checksum_ok: bool,
}

impl Image {
    /// Parse `bytes`, an image starting at its header.
    ///
    /// # Errors
    ///
    /// A missing magic byte, too many segments, or a segment that runs off
    /// the end.
    pub fn parse(bytes: &[u8]) -> core::result::Result<Image, String> {
        if bytes.len() < 24 || bytes[0] != MAGIC {
            return Err(String::from("no app image: the first byte is not 0xE9"));
        }
        let count = usize::from(bytes[1]);
        if count > MAX_SEGMENTS {
            return Err(format!(
                "{count} segments; an image has at most {MAX_SEGMENTS}"
            ));
        }
        let entry = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        let chip_id = u16::from_le_bytes([bytes[12], bytes[13]]);
        let mut at = 24usize;
        let mut segments = Vec::with_capacity(count);
        let mut sum = 0xefu8;
        for n in 0..count {
            let head = bytes
                .get(at..at + 8)
                .ok_or_else(|| format!("segment {n}'s header runs off the image"))?;
            let load = u32::from_le_bytes([head[0], head[1], head[2], head[3]]);
            let len = u32::from_le_bytes([head[4], head[5], head[6], head[7]]) as usize;
            let data = bytes.get(at + 8..at + 8 + len).ok_or_else(|| {
                format!("segment {n} ({len} bytes at {load:#x}) runs off the image")
            })?;
            sum = data.iter().fold(sum, |s, b| s ^ b);
            segments.push((load, at + 8, len));
            at += 8 + len;
        }
        // The checksum is the last byte of the padding to 16.
        let padded = (at + 1).next_multiple_of(16);
        let checksum_ok = bytes.get(padded - 1) == Some(&sum);
        Ok(Image {
            entry,
            chip_id,
            segments,
            checksum_ok,
        })
    }
}

/// Whether `addr` is in one of `chip`'s flash windows.
fn flash_mapped(chip: Chip, addr: u32) -> bool {
    match chip {
        Chip::Esp32 => {
            (0x3f40_0000..0x3f80_0000).contains(&addr) || (0x400c_2000..0x40c0_0000).contains(&addr)
        }
        Chip::Esp32S3 => {
            (0x3c00_0000..0x3e00_0000).contains(&addr) || (0x4200_0000..0x4400_0000).contains(&addr)
        }
    }
}

/// The MMU entries (index, value) a flash page `phys` mapped at `vaddr`
/// needs.
fn mmu_entries(chip: Chip, vaddr: u32, phys_page: u32) -> Vec<(u32, u32)> {
    match chip {
        Chip::Esp32 => {
            let idx = if vaddr >= 0x4080_0000 {
                192 + ((vaddr - 0x4080_0000) >> 16)
            } else if vaddr >= 0x4040_0000 {
                128 + ((vaddr - 0x4040_0000) >> 16)
            } else if vaddr >= 0x4000_0000 {
                64 + ((vaddr - 0x4000_0000) >> 16)
            } else {
                (vaddr - 0x3f40_0000) >> 16
            };
            alloc::vec![(idx, phys_page & 0xff), (2048 + idx, phys_page & 0xff)]
        }
        Chip::Esp32S3 => alloc::vec![((vaddr & 0x1ff_ffff) >> 16, phys_page & 0x3fff)],
    }
}

/// What the last boot did.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Report {
    /// The entry point the PRO CPU was sent to.
    pub entry: u32,
    /// Segments copied to RAM, and segments mapped through the MMU.
    pub copied: usize,
    /// Segments mapped.
    pub mapped: usize,
    /// Anything worth saying.
    pub notes: Vec<String>,
}

#[derive(Debug, Default)]
struct Binding {
    space: Option<Arc<AddressSpace>>,
    requester: RequesterId,
    cells: [Option<Arc<AtomicU64>>; 2],
    report: Option<Report>,
    error: Option<String>,
}

/// The boot stand-in.
pub struct Boot {
    chip: Chip,
    part: Part,
    bus: Arc<SpiBus>,
    app_offset: u64,
    rom_image: bool,
    rom: RegionRef,
    rom_data: RegionRef,
    trampoline: Arc<RamStore>,
    trampoline_region: RegionRef,
    space_name: Option<String>,
    processors: Vec<String>,
    binding: Mutex<Binding>,
}

impl fmt::Debug for Boot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Boot")
            .field("chip", &self.chip)
            .field("app_offset", &self.app_offset)
            .finish_non_exhaustive()
    }
}

fn media_bytes(m: Option<&Media>) -> Option<Arc<[u8]>> {
    m.filter(|m| !m.is_empty()).map(Media::to_bytes)
}

impl Boot {
    /// Build one from properties: `chip`, `bus` (the flash's SPI bus,
    /// default `"flash"`), `app-offset` (default `0x10000`), `space`,
    /// `processors = [pro, app]`, and the optional `rom`/`rom-data` media.
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property, or a ROM image larger than the ROM.
    pub fn new(props: &Props) -> Result<Boot> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let bus_name = r.or_str("bus", "flash")?.to_string();
        let app_offset = r.or_addr("app-offset", 0x1_0000)?;
        let rom = media_bytes(r.optional_media("rom")?);
        let rom_data = media_bytes(r.optional_media("rom-data")?);
        let space_name = r.optional_str("space")?.map(ToString::to_string);
        let processors = match r.optional_list("processors")? {
            Some(list) => list
                .iter()
                .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                .collect::<Result<Vec<_>>>()?,
            None => Vec::new(),
        };
        r.finish()?;
        let p = part(chip);
        let image = |bytes: Option<Arc<[u8]>>, len: u64, name: &str| -> Result<Option<Vec<u8>>> {
            match bytes {
                Some(b) if b.len() as u64 > len => Err(Error::Property(format!(
                    "{CLASS_NAME}: the {name} image is {} bytes; the ROM is {len}",
                    b.len()
                ))),
                Some(b) => {
                    let mut v = b.to_vec();
                    v.resize(len as usize, 0);
                    Ok(Some(v))
                }
                None => Ok(None),
            }
        };
        let rom_bytes = image(rom, p.rom_len, "rom")?;
        let rom_image = rom_bytes.is_some();
        let rom_bytes = rom_bytes.unwrap_or_else(|| stand_in(p));
        let rom_store = Arc::new(RomStore::new(rom_bytes));
        let rom_region: RegionRef =
            Arc::new(Region::rom("rom", Arc::clone(&rom_store), RomWrite::Ignore));
        let rom_data_region: RegionRef = match chip {
            Chip::Esp32 => {
                let data = image(rom_data, p.rom_data_len, "rom-data")?
                    .unwrap_or_else(|| alloc::vec![0; p.rom_data_len as usize]);
                Arc::new(Region::rom(
                    "rom-data",
                    Arc::new(RomStore::new(data)),
                    RomWrite::Ignore,
                ))
            }
            // The S3's data-bus ROM is ROM 1 again, the instruction ROM's
            // last 128 KiB.
            Chip::Esp32S3 => Arc::new(
                Region::alias(
                    "rom-data",
                    Arc::clone(&rom_region),
                    256 << 10,
                    p.rom_data_len,
                )
                .map_err(|e| Error::Config {
                    at: String::from(CLASS_NAME),
                    message: format!("cannot alias ROM 1: {e}"),
                })?,
            ),
        };
        let trampoline = Arc::new(RamStore::new(TRAMPOLINE_LEN));
        let trampoline_region: RegionRef =
            Arc::new(Region::ram("trampoline", Arc::clone(&trampoline)));
        let bus = buses::attach(props, &bus_name)?;
        Ok(Boot {
            chip,
            part: p,
            bus,
            app_offset,
            rom_image,
            rom: rom_region,
            rom_data: rom_data_region,
            trampoline,
            trampoline_region,
            space_name,
            processors,
            binding: Mutex::with_rank(LockRank::DEVICE, Binding::default()),
        })
    }

    /// What the last boot did, if it found an image.
    #[must_use]
    pub fn last_report(&self) -> Option<Report> {
        self.binding.lock().report.clone()
    }

    /// Why the last boot found nothing to boot, if it did not.
    #[must_use]
    pub fn last_error(&self) -> Option<String> {
        self.binding.lock().error.clone()
    }

    /// Boot: map and copy the app, set the cores' reset addresses.
    fn run(&self) {
        let (space, requester, cells) = {
            let b = self.binding.lock();
            (b.space.clone(), b.requester, b.cells.clone())
        };
        let Some(space) = space else {
            return;
        };
        let result = self.boot_into(&space, requester);
        let mut b = self.binding.lock();
        match result {
            Ok(report) => {
                if let Some(cell) = &cells[0] {
                    cell.store(u64::from(PRO_ENTRY), Ordering::Relaxed);
                }
                if let Some(cell) = &cells[1]
                    && !self.rom_image
                {
                    cell.store(u64::from(APP_ENTRY), Ordering::Relaxed);
                }
                b.report = Some(report);
                b.error = None;
            }
            Err(e) => {
                b.report = None;
                b.error = Some(e);
            }
        }
    }

    fn boot_into(
        &self,
        space: &AddressSpace,
        requester: RequesterId,
    ) -> core::result::Result<Report, String> {
        let flash = self
            .bus
            .slave(ChipSelect(0))
            .and_then(|s| s.memory())
            .map(|m| m.store)
            .ok_or_else(|| String::from("no flash on the bus at chip select 0"))?;
        let len = flash.len().saturating_sub(self.app_offset).min(16 << 20) as usize;
        let mut bytes = alloc::vec![0u8; len];
        flash
            .read_at(self.app_offset, &mut bytes)
            .map_err(|e| format!("cannot read the flash: {e}"))?;
        let image = Image::parse(&bytes)?;
        let mut report = Report {
            entry: image.entry,
            ..Report::default()
        };
        if !image.checksum_ok {
            report
                .notes
                .push(String::from("the image's checksum byte does not match"));
        }
        if image.chip_id != self.part.chip_id {
            report.notes.push(format!(
                "the image is for chip id {}, this board is {} ({})",
                image.chip_id,
                self.part.chip_id,
                self.chip.name()
            ));
        }
        let attrs = MemAttrs::DEFAULT
            .with_requester(requester)
            .with_privileged(true);
        for &(load, off, len) in &image.segments {
            if flash_mapped(self.chip, load) {
                let flash_off = self.app_offset + off as u64;
                let lag = u64::from(load & 0xffff);
                if flash_off % 0x1_0000 != lag {
                    report.notes.push(format!(
                        "segment at {load:#x} is not congruent with its flash offset {flash_off:#x} \
                         modulo 64 KiB; mapped from its page anyway"
                    ));
                }
                let first_page = ((flash_off - lag.min(flash_off)) >> 16) as u32;
                let pages = (lag + len as u64).div_ceil(0x1_0000) as u32;
                for i in 0..pages {
                    let vaddr = (load & !0xffff) + (i << 16);
                    for (idx, val) in mmu_entries(self.chip, vaddr, first_page + i) {
                        space
                            .write(
                                u64::from(self.part.mmu + 4 * idx),
                                Width::U32,
                                u64::from(val),
                                attrs,
                            )
                            .map_err(|e| format!("cannot write MMU entry {idx}: {e}"))?;
                    }
                }
                report.mapped += 1;
            } else {
                for (i, piece) in bytes[off..off + len].chunks(4096).enumerate() {
                    let to = u64::from(load) + (i as u64) * 4096;
                    space.write_bytes(to, piece, attrs).map_err(|e| {
                        format!("cannot load {} byte(s) at {to:#x}: {e}", piece.len())
                    })?;
                }
                report.copied += 1;
            }
        }
        self.trampoline
            .write_at(0, &trampoline(self.part, image.entry))
            .map_err(|e| format!("cannot write the trampoline: {e}"))?;
        Ok(report)
    }
}

/// The `esp32.boot` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "ESP32/ESP32-S3 boot stand-in: a ROM stand-in and a direct boot of an app image off the flash",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "the part: `esp32` (default) or `esp32s3`",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus the flash is on at chip select 0 (default `flash`)",
        },
        PropertySpec {
            name: "app-offset",
            kind: ValueKind::Addr,
            required: false,
            summary: "the flash offset of the app image (default 0x10000)",
        },
        PropertySpec {
            name: "space",
            kind: ValueKind::Str,
            required: false,
            summary: "the address space the boot writes into",
        },
        PropertySpec {
            name: "processors",
            kind: ValueKind::List,
            required: false,
            summary: "the PRO and APP cores, `[pro, app]`, whose reset addresses the boot sets",
        },
        PropertySpec {
            name: "rom",
            kind: ValueKind::Media,
            required: false,
            summary: "a ROM image, raw, for the instruction ROM; never shipped",
        },
        PropertySpec {
            name: "rom-data",
            kind: ValueKind::Media,
            required: false,
            summary: "the ESP32's data ROM (0x3ff90000), raw",
        },
    ],
    construct: |props| Ok(Box::new(Boot::new(props)?)),
};

impl Device for Boot {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.run();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "rom" => Some(Arc::clone(&self.rom)),
            "rom-data" => Some(Arc::clone(&self.rom_data)),
            "trampoline" => Some(Arc::clone(&self.trampoline_region)),
            _ => None,
        }
    }

    // No `save`/`load`: everything this writes is guest memory, which the
    // snapshot holds, or a core's reset address, which a build rebuilds.
}

impl Instance for Boot {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = match &self.space_name {
            Some(name) => ctx.space_named(name).ok_or_else(|| Error::Config {
                at: ctx.path().to_string(),
                message: format!("no address space named `{name}`"),
            })?,
            None => ctx.space().ok_or_else(|| Error::Config {
                at: ctx.path().to_string(),
                message: String::from("the boot needs the cores' address space (`space = mem`)"),
            })?,
        };
        let mut cells = [None, None];
        for (i, path) in self.processors.iter().enumerate().take(2) {
            cells[i] = Some(ctx.export_cell(path, ExportId::RESET_ADDRESS)?);
        }
        {
            let mut b = self.binding.lock();
            b.space = Some(Arc::clone(space));
            b.requester = ctx.requester();
            b.cells = cells;
        }
        self.run();
        Ok(())
    }
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Boot::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("app-offset", ValueKind::Addr))
        .prop(PropSchema::new("space", ValueKind::Str))
        .prop(PropSchema::new("processors", ValueKind::List))
        .prop(PropSchema::new("rom", ValueKind::Media))
        .prop(PropSchema::new("rom-data", ValueKind::Media))
        .region("")
        .region("rom")
        .region("rom-data")
        .region("trampoline")
}

/// Build an app image: `segments` of (load address, bytes), padded and
/// checksummed as the format says, for tests and tools.
#[must_use]
pub fn build_image(chip_id: u16, entry_pc: u32, segments: &[(u32, Vec<u8>)]) -> Vec<u8> {
    let mut out = alloc::vec![MAGIC, segments.len() as u8, 2, 0x20];
    out.extend_from_slice(&entry_pc.to_le_bytes());
    // wp_pin, spi_pin_drv[3], chip_id, min_chip_rev, min/max_chip_rev_full,
    // reserved[4], hash_appended.
    out.extend_from_slice(&[0xee, 0, 0, 0]);
    out.extend_from_slice(&chip_id.to_le_bytes());
    out.push(0);
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0xffffu16.to_le_bytes());
    out.extend_from_slice(&[0; 4]);
    out.push(0);
    let mut sum = 0xefu8;
    for (load, data) in segments {
        out.extend_from_slice(&load.to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(data);
        sum = data.iter().fold(sum, |s, b| s ^ b);
    }
    let padded = (out.len() + 1).next_multiple_of(16);
    out.resize(padded, 0);
    *out.last_mut().unwrap_or(&mut 0) = sum;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_image_round_trips_through_the_parser() {
        let img = build_image(
            9,
            0x4037_8000,
            &[
                (0x3fc8_8000, alloc::vec![1, 2, 3]),
                (0x4037_8000, alloc::vec![4; 8]),
            ],
        );
        let parsed = Image::parse(&img).unwrap();
        assert_eq!(parsed.entry, 0x4037_8000);
        assert_eq!(parsed.chip_id, 9);
        assert_eq!(parsed.segments.len(), 2);
        assert!(parsed.checksum_ok);
        assert_eq!(&img[parsed.segments[1].1..][..8], &[4; 8]);
        let mut bad = img.clone();
        bad[parsed.segments[0].1] ^= 1;
        assert!(!Image::parse(&bad).unwrap().checksum_ok);
        assert!(Image::parse(&[0; 24]).is_err());
    }

    #[test]
    fn the_stand_in_has_its_vectors_and_the_one_rom_function() {
        let rom = stand_in(ESP32);
        let word = |at: usize| u32::from_le_bytes([rom[at], rom[at + 1], rom[at + 2], 0]);
        assert_eq!(word(0x400), J_SELF, "the reset vector parks");
        assert_eq!(word(0x000), s32e(0, 5, -16));
        let f = (ESP32.set_boot_addr - 0x4000_0000) as usize;
        assert_eq!(word(f), entry(1, 32));
        assert_eq!(
            u32::from_le_bytes(rom[f - 4..f].try_into().unwrap()),
            0x3ff0_0038,
            "DPORT_APPCPU_CTRL_D"
        );
        // l32r a3 at f+3 reaches f-4.
        assert_eq!(
            word(f + 3),
            l32r(3, ESP32.set_boot_addr + 3, ESP32.set_boot_addr - 4)
        );
    }

    #[test]
    fn the_encodings_match_the_manual() {
        // From the xtensa core's own assembler (`cpu::xtensa::asm`), spelt
        // out: `jx a3`, `entry a1, 32`, `wsr.ps a2`, `l32i a3, a3, 0`.
        assert_eq!(jx(3), 0x0003a0);
        assert_eq!(entry(1, 32), 0x004136);
        assert_eq!(wsr_ps(2), 0x13e620);
        assert_eq!(l32i(3, 3, 0), 0x002332);
        assert_eq!(s32i(2, 3, 0), 0x006322);
    }

    #[test]
    fn flash_segments_map_to_their_pages_on_both_cpu_tables() {
        assert_eq!(
            mmu_entries(Chip::Esp32, 0x400d_0000, 1),
            [(77, 1), (2048 + 77, 1)]
        );
        assert_eq!(
            mmu_entries(Chip::Esp32, 0x3f40_0000, 2),
            [(0, 2), (2048, 2)]
        );
        assert_eq!(mmu_entries(Chip::Esp32S3, 0x4201_0000, 3), [(1, 3)]);
        assert!(flash_mapped(Chip::Esp32S3, 0x3c00_0020));
        assert!(!flash_mapped(Chip::Esp32, 0x4008_0000));
    }
}
