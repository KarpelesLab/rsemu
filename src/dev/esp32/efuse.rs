//! The eFuse controller: the one-time-programmable blocks as data, and the
//! read and program commands.
//!
//! # The blocks (ESP32 TRM v5.9 chapter 5, ESP32-S3 TRM v1.8 chapter 5)
//!
//! An eFuse bit starts at 0 and can be programmed to 1, never back. The
//! ESP32 has four blocks: BLOCK0's seven words of system parameters (write
//! and read disables, `flash_crypt_cnt`, the MAC address and its CRC, chip
//! package and revision, `abstract_done` for secure boot, ...) and the three
//! 256-bit key blocks — BLOCK1 the flash-encryption key, BLOCK2 the secure
//! boot key, BLOCK3 the user's (Table 5.3-1). The S3 has eleven: BLOCK0's
//! six words, BLOCK1's MAC and SPI pad configuration, the system data and
//! user data blocks, six 256-bit key blocks with a four-bit purpose each in
//! BLOCK0, and BLOCK10.
//!
//! The fuses of a fresh board are **minted** at construction from the
//! machine's `seed`: an Espressif-OUI MAC address (`24:0a:c4` and three bytes
//! of the stream), the ESP32's package (`D0WDQ6`) and revision 3 bits
//! (`CHIP_VER_REV1` and `CHIP_VER_REV2`; the third ECO bit is `APB_CTRL_DATE`
//! bit 31, SYSCON's), and key material for the blocks a secure-boot or
//! flash-encryption board burns — as data only: `flash-encryption = true`
//! writes a key, makes `flash_crypt_cnt` odd and read-protects the key (on
//! the S3: `KEY0` with purpose `XTS_AES_128_KEY`, `SPI_BOOT_CRYPT_CNT` odd);
//! `secure-boot = true` writes a digest into BLOCK2 and sets `ABS_DONE_1`
//! (on the S3: `KEY1` with purpose `SECURE_BOOT_DIGEST0`, `SECURE_BOOT_EN`).
//! Nothing else in this model acts on them: flash reads are not decrypted
//! and images are not verified. The ESP32's MAC CRC byte is not specified in
//! the TRM; this model writes CRC-8/MAXIM over the six bytes, a recorded
//! choice.
//!
//! The fuses are kept for the life of the machine object, across every
//! reset, as on the part.
//!
//! # The controller
//!
//! The read registers hold what was latched at the last reset or `READ_CMD`,
//! with a software-read-protected block reading zero (ESP32
//! `efuse_rd_disable` bits 0–2 for BLOCK1–3, §5.3.1.2; S3 `RD_DIS` bits 0–6
//! for BLOCK4–10). A program is `EFUSE_CONF` = `0x5AA5` then `PGM_CMD`: the
//! ESP32 ORs every block's write registers into its fuses at once, honouring
//! `efuse_wr_disable` bits 7–9 for BLOCK1–3 (BLOCK0's per-field write
//! protection is not modelled); the S3 ORs `PGM_DATA0..7` into the block
//! `BLK_NUM` names. A read is `EFUSE_CONF` = `0x5A5A` then `READ_CMD`. Both
//! finish at once, clear their command bit and set `READ_DONE`/`PGM_DONE` in
//! the interrupt quartet. The timing and voltage registers are stored.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.efuse";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x200;

/// `EFUSE_CONF`'s read opcode.
pub const OP_READ: u32 = 0x5a5a;
/// `EFUSE_CONF`'s program opcode.
pub const OP_PROGRAM: u32 = 0x5aa5;

const READ_CMD: u32 = 1 << 0;
const PGM_CMD: u32 = 1 << 1;
const READ_DONE: u32 = 1 << 0;
const PGM_DONE: u32 = 1 << 1;

/// Where a chip's registers and blocks are.
#[derive(Debug, Clone, Copy)]
struct Layout {
    /// Each block's read registers: offset and length in words.
    read: &'static [(u32, usize)],
    /// The ESP32's write registers per block; empty on the S3.
    write: &'static [u32],
    /// The S3's `PGM_DATA0` and its length in words.
    pgm: Option<(u32, usize)>,
    conf: u32,
    status: u32,
    cmd: u32,
    int_raw: u32,
    date: (u32, u32),
    /// Non-zero reset values of the controller's own registers.
    resets: &'static [(u32, u32)],
}

const ESP32: Layout = Layout {
    read: &[(0x00, 7), (0x38, 8), (0x58, 8), (0x78, 8)],
    write: &[0x1c, 0x98, 0xb8, 0xd8],
    pgm: None,
    conf: 0xfc,
    status: 0x100,
    cmd: 0x104,
    int_raw: 0x108,
    date: (0x1fc, 0x1604_2600),
    resets: &[
        (0xf8, 0x0000_4052),
        (0xfc, 0x0001_0000),
        (0x118, 0x0000_0028),
    ],
};

const ESP32S3: Layout = Layout {
    read: &[
        (0x2c, 6),
        (0x44, 6),
        (0x5c, 8),
        (0x7c, 8),
        (0x9c, 8),
        (0xbc, 8),
        (0xdc, 8),
        (0xfc, 8),
        (0x11c, 8),
        (0x13c, 8),
        (0x15c, 8),
    ],
    write: &[],
    pgm: Some((0x00, 8)),
    conf: 0x1cc,
    status: 0x1d0,
    cmd: 0x1d4,
    int_raw: 0x1d8,
    date: (0x1fc, 0x0210_1290),
    resets: &[
        (0x1c8, 0x0000_0002),
        (0x1e8, 0x0001_fe1c),
        (0x1ec, 0x1200_0000),
        (0x1f4, 0x0028_8000),
        (0x1f8, 0x0000_0190),
    ],
};

const fn layout(chip: Chip) -> Layout {
    match chip {
        Chip::Esp32 => ESP32,
        Chip::Esp32S3 => ESP32S3,
    }
}

/// What a fresh board's fuses hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Mint {
    /// The board seed.
    pub seed: u64,
    /// The MAC address, in its usual byte order (`24:0a:c4:..` first).
    pub mac: [u8; 6],
    /// Whether flash encryption is burnt in.
    pub flash_encryption: bool,
    /// Whether secure boot is burnt in.
    pub secure_boot: bool,
}

/// CRC-8/MAXIM (reflected polynomial `0x8c`), over `bytes`.
fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in bytes {
        let mut x = crc ^ b;
        for _ in 0..8 {
            x = if x & 1 != 0 { (x >> 1) ^ 0x8c } else { x >> 1 };
        }
        crc = x;
    }
    crc
}

/// Mint the fuse blocks for `chip`.
fn mint(chip: Chip, m: &Mint) -> Vec<Vec<u32>> {
    let lay = layout(chip);
    let mut blocks: Vec<Vec<u32>> = lay.read.iter().map(|&(_, n)| alloc::vec![0; n]).collect();
    let mut keys = Stream::new(derive_seed(m.seed, "esp32.efuse/keys"));
    let mut key = || -> Vec<u32> { (0..8).map(|_| keys.next_u32()).collect() };
    // The MAC, last byte first in the low word, as ESP-IDF's eFuse table
    // reads it.
    let mut rev = m.mac;
    rev.reverse();
    let lo = u32::from_le_bytes([rev[0], rev[1], rev[2], rev[3]]);
    let hi = u32::from(rev[4]) | (u32::from(rev[5]) << 8);
    match chip {
        Chip::Esp32 => {
            let b0 = &mut blocks[0];
            b0[1] = lo;
            b0[2] = hi | (u32::from(crc8(&m.mac)) << 16);
            // CHIP_VER_REV1 (word 3 bit 15); package 0, D0WDQ6.
            b0[3] = 1 << 15;
            // CHIP_VER_REV2 (word 5 bit 20).
            b0[5] = 1 << 20;
            if m.flash_encryption {
                blocks[1] = key();
                // flash_crypt_cnt = 1 (odd: enabled); BLOCK1 read- and
                // write-protected (rd_disable bit 0, wr_disable bit 7).
                blocks[0][0] |= (1 << 20) | (1 << 16) | (1 << 7);
                // FLASH_CRYPT_CONFIG = 0xf.
                blocks[0][5] |= 0xf << 28;
            }
            if m.secure_boot {
                blocks[2] = key();
                // ABS_DONE_1 (word 6 bit 5): secure boot v2; BLOCK2
                // write-protected.
                blocks[0][6] |= 1 << 5;
                blocks[0][0] |= 1 << 8;
            }
        }
        Chip::Esp32S3 => {
            blocks[1][0] = lo;
            blocks[1][1] = hi;
            if m.flash_encryption {
                // KEY0 (BLOCK4) with purpose 4, XTS_AES_128_KEY; read
                // protected (RD_DIS bit 0); SPI_BOOT_CRYPT_CNT = 1.
                blocks[4] = key();
                blocks[0][1] |= 1;
                blocks[0][2] |= (4 << 24) | (1 << 18);
            }
            if m.secure_boot {
                // KEY1 (BLOCK5) with purpose 9, SECURE_BOOT_DIGEST0;
                // SECURE_BOOT_EN.
                blocks[5] = key();
                blocks[0][2] |= 9 << 28;
                blocks[0][3] |= 1 << 20;
            }
        }
    }
    blocks
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The fuses.
    fuses: Vec<Vec<u32>>,
    /// What the read registers show.
    latched: Vec<Vec<u32>>,
    /// Every other register, by word.
    regs: Vec<u32>,
    ints: IntBits,
}

impl State {
    fn new(chip: Chip, fuses: Vec<Vec<u32>>) -> State {
        let lay = layout(chip);
        let mut regs = alloc::vec![0u32; (WINDOW_LEN / 4) as usize];
        for &(off, v) in lay.resets {
            regs[(off / 4) as usize] = v;
        }
        regs[(lay.date.0 / 4) as usize] = lay.date.1;
        let mut s = State {
            latched: fuses.clone(),
            fuses,
            regs,
            ints: IntBits::default(),
        };
        s.latch(chip);
        s
    }

    /// Which blocks software may not read.
    fn read_protected(&self, chip: Chip, block: usize) -> bool {
        match chip {
            Chip::Esp32 => {
                (1..=3).contains(&block) && self.fuses[0][0] >> 16 & (1 << (block - 1)) != 0
            }
            Chip::Esp32S3 => {
                (4..=10).contains(&block) && self.fuses[0][1] & (1 << (block - 4)) != 0
            }
        }
    }

    /// Copy the fuses into the read registers.
    fn latch(&mut self, chip: Chip) {
        for b in 0..self.fuses.len() {
            self.latched[b] = if self.read_protected(chip, b) {
                alloc::vec![0; self.fuses[b].len()]
            } else {
                self.fuses[b].clone()
            };
        }
    }

    /// Program from the write registers.
    fn program(&mut self, chip: Chip) {
        let lay = layout(chip);
        match chip {
            Chip::Esp32 => {
                let wr_dis = self.fuses[0][0] & 0xffff;
                for (b, &base) in lay.write.iter().enumerate() {
                    if b > 0 && wr_dis & (1 << (6 + b)) != 0 {
                        continue;
                    }
                    for i in 0..self.fuses[b].len() {
                        self.fuses[b][i] |= self.regs[(base / 4) as usize + i];
                    }
                }
            }
            Chip::Esp32S3 => {
                let b = ((self.regs[(lay.cmd / 4) as usize] >> 2) & 0xf) as usize;
                let Some((base, _)) = lay.pgm else {
                    return;
                };
                if let Some(block) = self.fuses.get_mut(b) {
                    for (i, word) in block.iter_mut().enumerate() {
                        *word |= self.regs[(base / 4) as usize + i];
                    }
                }
            }
        }
    }

    /// The block and word a read-register offset is, if one.
    fn read_slot(chip: Chip, offset: u32) -> Option<(usize, usize)> {
        layout(chip)
            .read
            .iter()
            .enumerate()
            .find_map(|(b, &(base, n))| {
                (offset >= base && offset < base + 4 * n as u32)
                    .then(|| (b, ((offset - base) / 4) as usize))
            })
    }
}

struct Regs {
    chip: Chip,
    state: Mutex<State>,
    irq: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let lay = layout(self.chip);
        let s = self.state.lock();
        if let Some((b, i)) = State::read_slot(self.chip, offset) {
            return s.latched[b][i];
        }
        match offset {
            o if o == lay.int_raw => s.ints.raw,
            o if o == lay.int_raw + 4 => s.ints.st(),
            o if o == lay.int_raw + 8 => s.ints.ena,
            o if o == lay.int_raw + 12 => 0,
            // The state machine is idle (S3: EFUSE_STATE 1).
            o if o == lay.status && self.chip == Chip::Esp32S3 => 1,
            o => s.regs[(o / 4) as usize],
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let lay = layout(self.chip);
        let level = {
            let mut s = self.state.lock();
            if State::read_slot(self.chip, offset).is_some() || offset == lay.date.0 {
                return;
            }
            match offset {
                o if o == lay.int_raw || o == lay.int_raw + 4 => {}
                o if o == lay.int_raw + 8 => s.ints.ena = merge(s.ints.ena, value, mask),
                o if o == lay.int_raw + 12 => s.ints.raw &= !(value & mask),
                o if o == lay.cmd => {
                    let v = merge(s.regs[(o / 4) as usize], value, mask);
                    s.regs[(o / 4) as usize] = v & !(READ_CMD | PGM_CMD);
                    let op = s.regs[(lay.conf / 4) as usize] & 0xffff;
                    if v & PGM_CMD != 0 && op == OP_PROGRAM {
                        s.regs[(o / 4) as usize] = v & !(READ_CMD | PGM_CMD);
                        s.program(self.chip);
                        s.ints.raw |= PGM_DONE;
                    }
                    if v & READ_CMD != 0 && op == OP_READ {
                        s.latch(self.chip);
                        s.ints.raw |= READ_DONE;
                    }
                }
                o => {
                    let slot = &mut s.regs[(o / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
            }
            s.ints.level()
        };
        self.irq.drive(level);
    }
}

/// The eFuse controller.
pub struct Efuse {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Efuse {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Efuse")
            .field("regs", &self.regs)
            .finish_non_exhaustive()
    }
}

impl Efuse {
    /// A controller over freshly minted fuses.
    #[must_use]
    pub fn minted(chip: Chip, m: &Mint) -> Efuse {
        let regs = Arc::new(Regs {
            chip,
            state: Mutex::with_rank(LockRank::DEVICE, State::new(chip, mint(chip, m))),
            irq: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Efuse { regs, region }
    }

    /// Build one from properties: `chip`, `seed` (default 1), `mac` (the
    /// 48-bit address; default `24:0a:c4` and three bytes of the seed's
    /// stream), `flash-encryption` and `secure-boot` (default false).
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Efuse> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let seed: u64 = r.or("seed", 1)?;
        let mac: Option<u64> = r.optional("mac")?;
        let flash_encryption: bool = r.or("flash-encryption", false)?;
        let secure_boot: bool = r.or("secure-boot", false)?;
        r.finish()?;
        let mac = match mac {
            Some(v) if v >> 48 == 0 => {
                let b = v.to_be_bytes();
                [b[2], b[3], b[4], b[5], b[6], b[7]]
            }
            Some(v) => {
                return Err(Error::Property(format!(
                    "{CLASS_NAME}: mac {v:#x} is wider than 48 bits"
                )));
            }
            None => {
                let t = Stream::new(derive_seed(seed, "esp32.efuse/mac")).next_u32();
                let b = t.to_be_bytes();
                [0x24, 0x0a, 0xc4, b[1], b[2], b[3]]
            }
        };
        Ok(Efuse::minted(
            chip,
            &Mint {
                seed,
                mac,
                flash_encryption,
                secure_boot,
            },
        ))
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }

    /// Block `b`'s fuses, whatever the read protection says.
    #[must_use]
    pub fn fuses(&self, b: usize) -> Option<Vec<u32>> {
        self.regs.state.lock().fuses.get(b).cloned()
    }
}

/// The `esp32.efuse` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 eFuse controller: minted blocks (MAC, revision, keys) and the read/program commands",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "the register layout: `esp32` (default) or `esp32s3`",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed, for the minted MAC and keys (default 1)",
        },
        PropertySpec {
            name: "mac",
            kind: ValueKind::Uint,
            required: false,
            summary: "the 48-bit MAC address (default 24:0a:c4 and three bytes of the seed)",
        },
        PropertySpec {
            name: "flash-encryption",
            kind: ValueKind::Bool,
            required: false,
            summary: "burn a flash-encryption key and enable it, as data (default false)",
        },
        PropertySpec {
            name: "secure-boot",
            kind: ValueKind::Bool,
            required: false,
            summary: "burn a secure-boot digest and enable it, as data (default false)",
        },
    ],
    construct: |props| Ok(Box::new(Efuse::new(props)?)),
};

impl Device for Efuse {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The fuses outlive every reset; the controller reloads them.
        {
            let mut s = self.regs.state.lock();
            let fuses = s.fuses.clone();
            *s = State::new(self.regs.chip, fuses);
        }
        self.regs.irq.drive(false);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(super::no_port(CLASS_NAME, port, "`irq`"));
        }
        self.regs.irq.connect(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.irq.forget();
        let level = self.regs.state.lock().ints.level();
        self.regs.irq.drive(level);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        for set in [&s.fuses, &s.latched] {
            for block in set {
                for v in block {
                    w.write_u32(*v)?;
                }
            }
        }
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = self.regs.state.lock().clone();
        for set in [&mut s.fuses, &mut s.latched] {
            for block in set.iter_mut() {
                for v in block.iter_mut() {
                    *v = r.read_u32()?;
                }
            }
        }
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        s.ints.raw = r.read_u32()?;
        s.ints.ena = r.read_u32()?;
        if r.remaining() != 0 {
            return Err(Error::State(String::from("esp32.efuse: trailing bytes")));
        }
        let level = s.ints.level();
        *self.regs.state.lock() = s;
        self.regs.irq.forget();
        self.regs.irq.drive(level);
        Ok(())
    }
}

impl Instance for Efuse {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Efuse::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("mac", ValueKind::Uint))
        .prop(PropSchema::new("flash-encryption", ValueKind::Bool))
        .prop(PropSchema::new("secure-boot", ValueKind::Bool))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::snapshot_round_trip;

    fn mint_with(chip: Chip, fe: bool, sb: bool) -> Efuse {
        Efuse::minted(
            chip,
            &Mint {
                seed: 5,
                mac: [0x24, 0x0a, 0xc4, 0x12, 0x34, 0x56],
                flash_encryption: fe,
                secure_boot: sb,
            },
        )
    }

    #[test]
    fn the_esp32_reads_its_mac_revision_and_a_protected_key_as_zero() {
        let e = mint_with(Chip::Esp32, true, true);
        assert_eq!(e.peek(0x04), 0xc412_3456);
        assert_eq!(e.peek(0x08) & 0xffff, 0x240a);
        assert_eq!(e.peek(0x0c) & (1 << 15), 1 << 15, "CHIP_VER_REV1");
        assert_eq!(e.peek(0x14) & (1 << 20), 1 << 20, "CHIP_VER_REV2");
        assert_eq!((e.peek(0x00) >> 20) & 0x7f, 1, "flash_crypt_cnt odd");
        assert_eq!(e.peek(0x38), 0, "BLOCK1 is read-protected");
        assert_ne!(e.fuses(1).unwrap()[0], 0, "but it is there");
        assert_ne!(e.peek(0x58), 0, "BLOCK2 is readable");
        assert_eq!(e.peek(0x18) & (1 << 5), 1 << 5, "ABS_DONE_1");
    }

    #[test]
    fn programming_ors_bits_in_and_a_read_latches_them() {
        let e = mint_with(Chip::Esp32, false, false);
        let r = &e.regs;
        // BLOCK3 word 0.
        r.write(0xd8, 0x0000_00f0, !0);
        r.write(0xfc, OP_PROGRAM, !0);
        r.write(0x104, PGM_CMD, !0);
        assert_eq!(e.peek(0x104), 0, "the command clears itself");
        assert_eq!(e.peek(0x78), 0, "not read back until READ_CMD");
        r.write(0xd8, 0x0000_000f, !0);
        r.write(0x104, PGM_CMD, !0);
        r.write(0xfc, OP_READ, !0);
        r.write(0x104, READ_CMD, !0);
        assert_eq!(e.peek(0x78), 0xff, "a fuse never goes back to 0");
        assert_eq!(e.peek(0x108) & 3, 3);
        // Write-protecting BLOCK3 (wr_disable bit 9) stops further programs.
        r.write(0x1c, 1 << 9, !0);
        r.write(0xd8, 0, !0);
        r.write(0xfc, OP_PROGRAM, !0);
        r.write(0x104, PGM_CMD, !0);
        r.write(0x1c, 0, !0);
        r.write(0xd8, 0xff00, !0);
        r.write(0x104, PGM_CMD, !0);
        r.write(0xfc, OP_READ, !0);
        r.write(0x104, READ_CMD, !0);
        assert_eq!(e.peek(0x78), 0xff);
    }

    #[test]
    fn the_s3_programs_one_block_and_keeps_key_purposes() {
        let e = mint_with(Chip::Esp32S3, true, false);
        assert_eq!(e.peek(0x44), 0xc412_3456);
        assert_eq!(e.peek(0x48) & 0xffff, 0x240a);
        assert_eq!(
            (e.peek(0x34) >> 24) & 0xf,
            4,
            "KEY0 purpose XTS_AES_128_KEY"
        );
        assert_eq!(e.peek(0x9c), 0, "KEY0 read-protected");
        let r = &e.regs;
        r.write(0x00, 0xabcd, !0);
        r.write(0x1cc, OP_PROGRAM, !0);
        r.write(0x1d4, PGM_CMD | (3 << 2), !0);
        r.write(0x1cc, OP_READ, !0);
        r.write(0x1d4, READ_CMD, !0);
        assert_eq!(e.peek(0x7c), 0xabcd, "BLOCK3, the user data");
        assert_eq!(e.peek(0x1d0) & 0xf, 1);
    }

    #[test]
    fn the_fuses_survive_a_reset_and_a_snapshot_round_trips() {
        let e = mint_with(Chip::Esp32, false, false);
        e.regs.write(0xd8, 7, !0);
        e.regs.write(0xfc, OP_PROGRAM, !0);
        e.regs.write(0x104, PGM_CMD, !0);
        e.reset(ResetKind::Cold);
        assert_eq!(e.peek(0x78), 7);
        let restored = mint_with(Chip::Esp32, true, true);
        snapshot_round_trip(&e, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(0x78), 7);
    }

    #[test]
    fn the_mac_crc_is_crc8_maxim() {
        // CRC-8/MAXIM's check value over "123456789" is 0xa1.
        assert_eq!(crc8(b"123456789"), 0xa1);
    }
}
