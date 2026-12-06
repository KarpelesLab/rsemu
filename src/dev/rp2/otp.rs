//! The RP2350 one-time-programmable memory (`OTP`, datasheet chapter 13).
//!
//! 4096 rows of 24 bits behind two interfaces:
//!
//! | Region | RP2350 address | What |
//! | --- | --- | --- |
//! | `regs` (or unnamed) | `0x40120000` | the control registers, with the four atomic aliases |
//! | `ecc` | `0x40130000` | ECC read alias: row *n* at `2n`, 16 corrected bits |
//! | `raw` | `0x40134000` | raw read alias: row *n* at `4n`, 24 bits, top byte zero |
//! | `ecc-guarded` | `0x40138000` | as `ecc`, but a failure is a bus fault |
//! | `raw-guarded` | `0x4013c000` | as `raw`, but a failure is a bus fault |
//! | `data` | `0x40130000` | the four above as one 64 kB region, for a single `map` |
//!
//! # Reading (§13.1)
//!
//! A read is rounded down to its 32-bit word, so narrow reads return the
//! right byte lanes. Every read through the data aliases is a bus fault while
//! `USR.DCTRL` is clear (and raises `INTR.APB_DCTRL_FAIL`), and so is every
//! write. A read the page locks refuse returns all-ones through an unguarded
//! alias and faults through a guarded one; the boot ROM relies on bit 31 of
//! an unguarded raw read to detect exactly that. Only the first 8 kB of the
//! ECC aliases is populated; the rest faults here.
//!
//! # ECC (§13.6)
//!
//! An ECC row is `{BRP[23:22], Hamming[21:16], data[15:0]}`. The code is the
//! datasheet's: five Hamming bits from the published parity table and an
//! overall even-parity bit, giving single-error correction and double-error
//! detection, with *bit repair by polarity* inverting the row when both top
//! bits are set. [`ecc_encode`] and [`ecc_decode`] implement it in full; an
//! uncorrectable row faults through the guarded alias and returns its
//! uncorrected data bits through the unguarded one (the datasheet does not
//! say what the unguarded alias returns).
//!
//! # Page locks and keys (§13.5)
//!
//! 64 pages of 64 rows. Each page's lock word (two rows in pages 62/63, each
//! a byte stored three times and majority-voted) is latched at reset into
//! `SW_LOCKn` — which software can then only advance — and into the page's
//! key configuration. The effective level of a page is the higher of its lock
//! for the accessing security domain and its key level (§13.5.2: a registered
//! key that has not been entered in `CRT_KEY_W0..3` demotes the page to
//! read-only or inaccessible). The lock words themselves are always readable
//! and are write-protected by their own Secure lock; a key whose valid bit was
//! set at reset is inaccessible.
//!
//! **Security domain.** The Cortex-M core in this tree does not yet tag its
//! accesses Secure, so by default every access is treated as Secure, which is
//! what the boot ROM and a Secure-only image are. `trustzone = true` makes
//! the block honour [`MemAttrs::secure`] instead: the Non-secure locks apply
//! to Non-secure reads and the `SEC` half of `SW_LOCKn` becomes read-only to
//! them.
//!
//! # The power-up state machine (§13.3.4, §13.4)
//!
//! Run on every reset: the critical flags are voted three-of-eight out of
//! the `CRIT0`/`CRIT1` rows into `CRITICAL`, the access keys and their valid
//! bits are read, and the lock registers are reloaded. `ARCHSEL` takes its
//! default from the flags at power-on (`RISCV_DISABLE` or secure boot force
//! Arm; otherwise `BOOT_ARCH` selects; `ARM_DISABLE` has had no effect since
//! A3) and `ARCHSEL_STATUS` samples it on every reset. `BOOTDIS.NEXT` is ORed
//! into `NOW` and cleared when the core supply comes back
//! ([`ResetKind::Wake`]); both clear on a cold power-on.
//!
//! # Programming (the SBPI bridge)
//!
//! `SBPI_INSTR` executes at once and sets `SBPI_STATUS.INSTR_DONE`. The
//! bridge reaches two byte-register files, the DAP (target `0x02`) and the
//! PMC (`0x3a`), with `0xc0 | n` writing register *n* and `0x80 | n` reading
//! it, exactly as the boot ROM's `otp_access` drives them. One PMC function
//! is implemented — the one the ROM uses: with `0x0a` written to the PMC
//! control register, the `START` command (`0x01`) programs the row addressed
//! by the DAP's `CQ0/CQ1` with the DAP's `DR0/DR1/ECC` bytes. Bits only go
//! from 0 to 1. With the DAP's `ECCDIS` bit clear the hardware generates the
//! ECC and BRP bits from the 16 data bits itself. A program the lock shim
//! refuses changes nothing and raises `INTR.SBPI_WR_FAIL`. The PMC status
//! never reads busy. With `USR.DCTRL` set the bridge is not connected to the
//! array: instructions complete and do nothing.
//!
//! # Contents
//!
//! A blank chip is all zeroes except what the factory programs (§13.5.5,
//! §13.10), generated here from the `seed` property: `CHIPID0..3` and
//! `RANDID0..7` (random), `ROSC_CALIB` (11000 kHz) and `LPOSC_CALIB`
//! (32768 Hz) as nominal stand-ins, `NUM_GPIOS`, `INFO_CRC0/1` (the CRC-32 of
//! ECC-alias bytes `0x00..0x6b`), and the hard locks: page 0 read-only to
//! everyone, pages 1, 2 and 62 read-only to Non-secure, page 63 read-only to
//! Non-secure and the bootloader.
//!
//! The `image` media slot replaces all of that with a raw dump: **row *n* is
//! the little-endian 32-bit word at byte `4n`**, 24 bits used, up to 4096
//! rows (16384 bytes); a shorter image leaves the remaining rows zero.
//! [`factory_image`] is the dump of a blank chip, for a host that wants one
//! to add keys and flags to.
//!
//! ## Keeping what was programmed
//!
//! As `flash.spinor`, and through the same seam
//! ([`dev::medium`](crate::dev::medium)). With nothing given, fuses blown by
//! firmware live in the session and its snapshots only. `drive = "otp"`
//! names the slot a host medium is looked for under, which is what
//! `rsemu run … --drive otp=otp.bin` installs (and what a test installs with
//! [`medium::install`]): that file is the array. The rows are read from it,
//! and [`Device::flush`], which a run ends with, writes back every row that
//! changed — unless it was opened `,ro`, when a run that blew a fuse ends
//! with an error instead of losing it silently. The file is the whole array,
//! 16384 bytes (`,new=16K` makes one); one that is all zeroes is a part
//! nobody has programmed, factory rows included, so it is given this chip's
//! factory contents and they are written back with the rest. Fuses are
//! one-time on the host too: nothing here clears a bit in the file.
//!
//! It is a property of its own rather than the `image` slot's name because a
//! media slot a machine file names must be bound by every run, and a board's
//! OTP file is something most runs do not have.
//!
//! # Not modelled
//!
//! * The debug and architecture consequences of the flags: `DEBUGEN`,
//!   `DEBUGEN_LOCK` and `ARCHSEL` are storage with their write rules, and a
//!   non-zero `ARCHSEL_STATUS` does not turn a core into a Hazard3. A machine
//!   has one pair of processors and says which with `arch`: on one built
//!   around Hazard3 cores (`arch = "riscv"`) `ARCHSEL` comes up selecting
//!   RISC-V and `ARCHSEL_STATUS` always reads RISC-V for both sockets,
//!   whatever is written — the state of a part the boot ROM has switched
//!   over (§3.9.1), with nothing to switch it back to. The exception is the
//!   hardware's own: with `RISCV_DISABLE` or `SECURE_BOOT_ENABLE` blown,
//!   `ARCHSEL` is forced to Arm (§3.9, "Enabling secure boot disables the
//!   RISC-V cores"), `ARCHSEL_STATUS` reads Arm, and the `unselected`
//!   output is high — the board holds its Hazard3s with it, as the part
//!   holds an unselected processor "in reset indefinitely, with its clock
//!   inputs gated". The Arm pair that would then run is not on that board.
//! * The guarded aliases' power-transient consistency check (it never
//!   fails), `BIST` (storage; the counters read zero), `DBG` (reads "PSM
//!   done"), the PMC's read, BIST and boot functions, and the analogue RQ
//!   registers, which are stored and have no effect.
//! * `INTR.SBPI_FLAG_N` never rises. Which bit of `KEY_VALID` belongs to
//!   which key is not stated by the datasheet; key *n* is bit *n − 1* here.
//! * Non-secure access restrictions on the control registers other than
//!   `SW_LOCKn.SEC`.
//!
//! Sources: the RP2350 datasheet chapter 13; pico-sdk `hardware/regs/otp.h`
//! and `otp_data.h` (BSD-3-Clause); pico-bootrom-rp2350 `varm_otp.c` and
//! `bootrom_otp.h` (BSD-3-Clause) for the SBPI register numbers and the
//! programming sequence. The parity table is the one the datasheet prints.
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::dev::medium::{self, Medium};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireSource};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.otp";
const STATE_VERSION: u32 = 1;
const IRQ_PIN: &str = "irq";
/// The output that is high while the sockets' processors are held in reset
/// because `ARCHSEL` selected the pair this machine does not have: a
/// RISC-V board whose fuses force the Arm cores (datasheet §3.9). Wired to
/// the processors' `hold`.
pub const UNSELECTED_PIN: &str = "unselected";

/// How many rows the array has.
pub const ROWS: usize = 4096;
/// Rows per lock page.
const PAGE_ROWS: usize = 64;
const PAGES: usize = 64;
/// How many bytes a raw image of the whole array is.
pub const IMAGE_BYTES: usize = ROWS * 4;
const ROW_MASK: u32 = 0x00ff_ffff;
/// One data alias: 16 kB.
const ALIAS_BYTES: u64 = 0x4000;
/// The populated part of an ECC alias: 4096 rows of two bytes.
const ECC_BYTES: u64 = 0x2000;

// -- predefined rows (§13.10) -------------------------------------------------

const ROW_CHIPID0: usize = 0x000;
const ROW_RANDID0: usize = 0x004;
const ROW_ROSC_CALIB: usize = 0x010;
const ROW_LPOSC_CALIB: usize = 0x011;
const ROW_NUM_GPIOS: usize = 0x018;
const ROW_INFO_CRC0: usize = 0x036;
const ROW_CRIT0: usize = 0x038;
const ROW_CRIT1: usize = 0x040;
/// `KEYn_0`, for n = 1: eight ECC rows per key, six keys.
const ROW_KEY1: usize = 0xf48;
const ROW_KEY1_VALID: usize = 0xf79;
const KEYS: usize = 6;
/// `PAGE0_LOCK0`; page *p*'s pair is at `+2p`.
const ROW_LOCK0: usize = 0xf80;

// -- registers ---------------------------------------------------------------

const SW_LOCK_END: u64 = 0x100;
const SBPI_INSTR: u64 = 0x100;
const SBPI_WDATA0: u64 = 0x104;
const SBPI_WDATA3: u64 = 0x110;
const SBPI_RDATA0: u64 = 0x114;
const SBPI_RDATA3: u64 = 0x120;
const SBPI_STATUS: u64 = 0x124;
const USR: u64 = 0x128;
const DBG: u64 = 0x12c;
const BIST: u64 = 0x134;
const CRT_KEY_W0: u64 = 0x138;
const CRT_KEY_W3: u64 = 0x144;
const CRITICAL: u64 = 0x148;
const KEY_VALID: u64 = 0x14c;
const DEBUGEN: u64 = 0x150;
const DEBUGEN_LOCK: u64 = 0x154;
const ARCHSEL: u64 = 0x158;
const ARCHSEL_STATUS: u64 = 0x15c;
const BOOTDIS: u64 = 0x160;
const INTR: u64 = 0x164;
const INTE: u64 = 0x168;
const INTF: u64 = 0x16c;
const INTS: u64 = 0x170;

const INSTR_EXEC: u32 = 1 << 30;
const INSTR_IS_WR: u32 = 1 << 29;
const INSTR_HAS_PAYLOAD: u32 = 1 << 28;
/// Everything in `SBPI_INSTR` but the self-clearing `EXEC`.
const INSTR_STORED: u32 = 0x3fff_ffff;
const STATUS_RDATA_VLD: u32 = 1 << 0;
const STATUS_INSTR_DONE: u32 = 1 << 4;
const STATUS_WC: u32 = 0x111;
const USR_DCTRL: u32 = 1 << 0;
const USR_MASK: u32 = 0x11;
const DBG_PSM_DONE: u32 = 0b11;
const DBG_ROSC_UP_SEEN: u32 = 1 << 2;
const DBG_RMA: u32 = 1 << 12;
/// `BIST`'s writable fields: `CNT_ENA` and `CNT_MAX`.
const BIST_RW: u32 = 0x1fff_0000;
const BIST_RESET: u32 = 0x0fff_0000;
const CRITICAL_SECURE_BOOT: u32 = 1 << 0;
const CRITICAL_DEFAULT_ARCHSEL: u32 = 1 << 3;
const CRITICAL_RISCV_DISABLE: u32 = 1 << 17;
const DEBUGEN_MASK: u32 = 0x10f;
const BOOTDIS_NOW: u32 = 1 << 0;
const BOOTDIS_NEXT: u32 = 1 << 1;
const INT_SBPI_WR_FAIL: u32 = 1 << 1;
const INT_DCTRL_FAIL: u32 = 1 << 2;
const INT_RD_SEC_FAIL: u32 = 1 << 3;
const INT_RD_NSEC_FAIL: u32 = 1 << 4;
const INT_MASK: u32 = 0x1f;
/// The write-one-to-clear bits of `INTR`; `SBPI_FLAG_N` is read-only.
const INT_WC: u32 = 0x1e;

// -- the SBPI bridge (pico-bootrom-rp2350 `bootrom_otp.h`) ---------------------

const TARGET_DAP: u32 = 0x02;
const TARGET_PMC: u32 = 0x3a;
const DAP_DR0: usize = 0x00;
const DAP_DR1: usize = 0x01;
const DAP_ECC: usize = 0x20;
/// The datapath control register; bit 0 is `eccDIS`.
const DAP_DPCR: usize = 0x3a;
const DAP_CQ0: usize = 0x3c;
const DAP_CQ1: usize = 0x3d;
/// Control when written, status (bit 7 = busy) when read.
const PMC_CTRL_STATUS: usize = 0x3f;
const PMC_START: u32 = 0x01;
/// The control value the ROM selects programming with.
const PMC_FUNCTION_PROGRAM: u8 = 0x0a;

// ---------------------------------------------------------------------------
// ECC (§13.6)
// ---------------------------------------------------------------------------

/// The datasheet's parity table: entry *k* is the set of row bits whose even
/// parity is row bit `16 + k`.
const PARITY: [u32; 6] = [
    0b00_0000_1010_1101_0101_1011,
    0b00_0000_0011_0110_0110_1101,
    0b00_0000_1100_0111_1000_1110,
    0b00_0000_0000_0111_1111_0000,
    0b00_0000_1111_1000_0000_0000,
    0b01_1111_1111_1111_1111_1111,
];

/// The 22-bit ECC row for 16 bits of data: `{Hamming[21:16], data[15:0]}`,
/// with the two BRP bits clear.
#[must_use]
pub fn ecc_encode(data: u16) -> u32 {
    let mut row = u32::from(data);
    for (i, mask) in PARITY.iter().enumerate() {
        row |= ((row & mask).count_ones() & 1) << (16 + i);
    }
    row
}

/// Bit repair by polarity: the row to program so that `target` reads back
/// over cells that already hold `current`.
///
/// If a cell is already set where the target wants a zero, the whole row is
/// inverted and flagged in bits 23:22.
#[must_use]
pub fn brp_encode(target: u32, current: u32) -> u32 {
    if current & !target & ROW_MASK != 0 {
        0x00c0_0000 | (!target & 0x003f_ffff)
    } else {
        target
    }
}

/// Decode a stored 24-bit row: BRP, then the Hamming code.
///
/// # Errors
///
/// The uncorrected data bits, if the row has an error the code cannot
/// correct.
pub fn ecc_decode(row: u32) -> core::result::Result<u16, u16> {
    let mut row = row & ROW_MASK;
    if row >> 22 == 3 {
        row ^= 0x003f_ffff;
    }
    let row = row & 0x003f_ffff;
    let data = row as u16;
    let syndrome = ((row ^ ecc_encode(data)) >> 16) & 0x1f;
    let odd = row.count_ones() & 1 != 0;
    match (syndrome, odd) {
        (0, _) => Ok(data),
        // An even number of flips with a syndrome: two errors.
        (_, false) => Err(data),
        // One of the Hamming bits themselves.
        (s, true) if s.is_power_of_two() => Ok(data),
        (s, true) => (0..16)
            .find(|bit| column(*bit) == s)
            .map(|bit| data ^ (1 << bit))
            .ok_or(data),
    }
}

/// The syndrome a flip of data bit `bit` produces.
fn column(bit: u32) -> u32 {
    (0..5).fold(0, |acc, k| acc | (((PARITY[k] >> bit) & 1) << k))
}

/// Bitwise best-of-three across the three bytes of a row.
fn majority(row: u32) -> u8 {
    let (a, b, c) = (row as u8, (row >> 8) as u8, (row >> 16) as u8);
    (a & b) | (b & c) | (c & a)
}

/// CRC-32 (reflected `0x04c11db7`, seed and final XOR all-ones).
fn crc32(bytes: impl Iterator<Item = u8>) -> u32 {
    let mut crc = u32::MAX;
    for byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}

/// What the factory leaves in an otherwise blank chip.
/// The raw dump of a blank chip, in the `image` media slot's format: what
/// the factory programs into a part with this `seed` and `gpios`
/// (`NUM_GPIOS`), four little-endian bytes a row.
#[must_use]
pub fn factory_image(seed: u64, gpios: u16) -> Vec<u8> {
    rows_to_image(&factory_rows(seed, gpios))
}

fn rows_to_image(rows: &[u32]) -> Vec<u8> {
    let mut image = Vec::with_capacity(IMAGE_BYTES);
    for row in rows {
        image.extend_from_slice(&row.to_le_bytes());
    }
    image
}

fn factory_rows(seed: u64, gpios: u16) -> Vec<u32> {
    let mut rows = vec![0u32; ROWS];
    let mut ids = Stream::new(derive_seed(seed, "rp.otp.ids"));
    for row in &mut rows[ROW_CHIPID0..ROW_CHIPID0 + 4] {
        *row = ecc_encode(ids.next_u32() as u16);
    }
    for row in &mut rows[ROW_RANDID0..ROW_RANDID0 + 8] {
        *row = ecc_encode(ids.next_u32() as u16);
    }
    rows[ROW_ROSC_CALIB] = ecc_encode(11_000);
    rows[ROW_LPOSC_CALIB] = ecc_encode(32_768);
    rows[ROW_NUM_GPIOS] = ecc_encode(gpios);
    // "OTP addresses 0x00 through 0x6b" are byte addresses in the ECC alias:
    // the 0x36 rows below the CRC itself.
    let crc = crc32(
        rows[..ROW_INFO_CRC0]
            .iter()
            .flat_map(|row| (*row as u16).to_le_bytes()),
    );
    rows[ROW_INFO_CRC0] = ecc_encode(crc as u16);
    rows[ROW_INFO_CRC0 + 1] = ecc_encode((crc >> 16) as u16);
    // LOCK1 is {BL[5:4], NS[3:2], S[1:0]}, stored three times (§13.5.5).
    let lock1 = |page: usize| ROW_LOCK0 + 2 * page + 1;
    rows[lock1(0)] = 0x0015_1515;
    rows[lock1(1)] = 0x0004_0404;
    rows[lock1(2)] = 0x0004_0404;
    rows[lock1(62)] = 0x0004_0404;
    rows[lock1(63)] = 0x0014_1414;
    rows
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    rows: Vec<u32>,
    /// `SW_LOCKn`: `{NSEC[3:2], SEC[1:0]}`.
    sw_lock: [u8; PAGES],
    /// Each page's key configuration byte (`PAGEn_LOCK0`), as latched.
    key_cfg: [u8; PAGES],
    /// The access keys, as read at reset. Index 0 is key 1.
    keys: [u128; KEYS],
    key_valid: u8,
    critical: u32,
    rma: bool,
    sbpi_instr: u32,
    sbpi_wdata: [u32; 4],
    sbpi_rdata: [u32; 4],
    sbpi_status: u32,
    dap: [u8; 64],
    pmc: [u8; 64],
    usr: u32,
    dbg_seen: bool,
    bist: u32,
    crt_key: [u32; 4],
    debugen: u32,
    debugen_lock: u32,
    archsel: u32,
    archsel_status: u32,
    bootdis: u32,
    intr: u32,
    inte: u32,
    intf: u32,
    /// The machine's processors are Hazard3s (`arch = "riscv"`).
    /// Configuration, so no part of a snapshot.
    riscv: bool,
}

impl State {
    fn new(rows: Vec<u32>, riscv: bool) -> State {
        let mut state = State {
            riscv,
            rows,
            sw_lock: [0; PAGES],
            key_cfg: [0; PAGES],
            keys: [0; KEYS],
            key_valid: 0,
            critical: 0,
            rma: false,
            sbpi_instr: 0,
            sbpi_wdata: [0; 4],
            sbpi_rdata: [0; 4],
            sbpi_status: 0,
            dap: [0; 64],
            pmc: [0; 64],
            usr: USR_DCTRL,
            dbg_seen: true,
            bist: BIST_RESET,
            crt_key: [0; 4],
            debugen: 0,
            debugen_lock: 0,
            archsel: 0,
            archsel_status: 0,
            bootdis: 0,
            intr: 0,
            inte: 0,
            intf: 0,
        };
        state.reset(ResetKind::Cold);
        state
    }

    /// Three-of-eight vote of `bit` across the eight rows from `base`.
    fn vote8(&self, base: usize, bit: u32) -> bool {
        self.rows[base..base + 8]
            .iter()
            .filter(|row| (*row >> bit) & 1 != 0)
            .count()
            >= 3
    }

    /// Reset the registers and run the power-up state machine.
    fn reset(&mut self, kind: ResetKind) {
        self.sbpi_instr = 0;
        self.sbpi_wdata = [0; 4];
        self.sbpi_rdata = [0; 4];
        self.sbpi_status = 0;
        self.dap = [0; 64];
        self.pmc = [0; 64];
        self.usr = USR_DCTRL;
        self.dbg_seen = true;
        self.bist = BIST_RESET;
        self.crt_key = [0; 4];
        self.debugen = 0;
        self.debugen_lock = 0;
        self.intr = 0;
        self.inte = 0;
        self.intf = 0;

        // 2. The critical flags.
        let mut critical = 0;
        for bit in 0..7 {
            critical |= u32::from(self.vote8(ROW_CRIT1, bit)) << bit;
        }
        critical |= u32::from(self.vote8(ROW_CRIT0, 0)) << 16;
        critical |= u32::from(self.vote8(ROW_CRIT0, 1)) << 17;
        self.critical = critical;

        // 3, 4. The access keys and their valid bits.
        self.key_valid = 0;
        for n in 0..KEYS {
            let mut key = 0u128;
            for (i, row) in self.rows[ROW_KEY1 + 8 * n..][..8].iter().enumerate() {
                let half = ecc_decode(*row).unwrap_or_else(|raw| raw);
                key |= u128::from(half) << (16 * i);
            }
            self.keys[n] = key;
            if majority(self.rows[ROW_KEY1_VALID + n]) & 1 != 0 {
                self.key_valid |= 1 << n;
            }
        }

        // 5. The page locks.
        for page in 0..PAGES {
            self.key_cfg[page] = majority(self.rows[ROW_LOCK0 + 2 * page]);
            self.sw_lock[page] = majority(self.rows[ROW_LOCK0 + 2 * page + 1]) & 0xf;
        }
        // The RMA flag lives in the spare key-configuration byte of page 63.
        self.rma = self.key_cfg[63] & 0x80 != 0;

        match kind {
            ResetKind::Cold => self.bootdis = 0,
            ResetKind::Wake => {
                if self.bootdis & BOOTDIS_NEXT != 0 {
                    self.bootdis = BOOTDIS_NOW;
                }
            }
            ResetKind::Warm | ResetKind::Bus => {}
        }
        if kind.is_power_on() {
            self.archsel = if self.critical & CRITICAL_DEFAULT_ARCHSEL != 0 {
                3
            } else {
                0
            };
        }
        self.archsel &= self.archsel_mask();
        self.archsel_status = self.archsel;
        if self.riscv && !self.arm_forced() {
            // The sockets hold Hazard3s and nothing can change that.
            if kind.is_power_on() {
                self.archsel = 3;
            }
            self.archsel_status = 3;
        }
    }

    /// Whether the critical flags force `ARCHSEL` to Arm: `RISCV_DISABLE`,
    /// or `SECURE_BOOT_ENABLE`, which also "permanently disable[s] the
    /// RISC-V cores" (datasheet §3.9, `CRIT1`). On a machine whose sockets
    /// hold Hazard3s this is a chip whose processors stay in reset.
    fn arm_forced(&self) -> bool {
        self.critical & (CRITICAL_RISCV_DISABLE | CRITICAL_SECURE_BOOT) != 0
    }

    /// The `unselected` output: the machine's processors are not the ones
    /// `ARCHSEL_STATUS` says were connected to the sockets.
    fn unselected(&self) -> bool {
        self.riscv && self.archsel_status != 3
    }

    /// Which `ARCHSEL` bits the critical flags leave writable.
    fn archsel_mask(&self) -> u32 {
        if self.critical & (CRITICAL_RISCV_DISABLE | CRITICAL_SECURE_BOOT) != 0 {
            0
        } else {
            3
        }
    }

    fn ints(&self) -> u32 {
        (self.intr | self.intf) & self.inte
    }

    /// The lock level (0 read/write, 1 read-only, 2 inaccessible) of an
    /// ordinary page for one security domain, keys included.
    fn page_level(&self, page: usize, secure: bool) -> u8 {
        let field = if secure {
            self.sw_lock[page] & 3
        } else {
            // "Regress" as the hardware and the ROM do: Non-secure is never
            // more permissive than its own field says.
            (self.sw_lock[page] >> 2) & 3
        };
        // A thermometer code: bit 0 then bit 1.
        let lock = if field & 2 != 0 { 2 } else { field & 1 };
        lock.max(self.key_level(page))
    }

    /// §13.5.2.
    fn key_level(&self, page: usize) -> u8 {
        let cfg = self.key_cfg[page];
        let (write, read) = (usize::from(cfg & 7), usize::from((cfg >> 3) & 7));
        if write == 0 && read == 0 {
            return 0;
        }
        let entered = self.crt_key.iter().enumerate().fold(0u128, |acc, (i, w)| {
            acc | (u128::from(*w) << (32 * i))
        });
        // Key 7 does not exist and never matches; nor does an unenrolled key.
        let present = |n: usize| {
            (1..=KEYS).contains(&n)
                && self.key_valid & (1 << (n - 1)) != 0
                && self.keys[n - 1] == entered
        };
        if present(write) {
            0
        } else if present(read) {
            1
        } else if cfg & 0x40 != 0 {
            2
        } else {
            1
        }
    }

    /// Whether `row` belongs to an access key whose valid bit was set.
    fn hidden_key(&self, row: usize) -> bool {
        (ROW_KEY1..ROW_KEY1 + 8 * KEYS).contains(&row)
            && self.key_valid & (1 << ((row - ROW_KEY1) / 8)) != 0
    }

    fn may_read(&self, row: usize, secure: bool) -> bool {
        let page = row / PAGE_ROWS;
        // The lock words are world-readable.
        page >= 62 || (self.page_level(page, secure) < 2 && !self.hidden_key(row))
    }

    /// Whether the lock shim lets the (Secure) programming hardware at `row`.
    fn may_program(&self, row: usize) -> bool {
        let page = row / PAGE_ROWS;
        if page >= 62 {
            // A lock word is protected by its own Secure lock.
            return self.sw_lock[(row - ROW_LOCK0) / 2] & 3 == 0;
        }
        self.page_level(page, true) == 0 && !self.hidden_key(row)
    }

    /// One row through a data alias. `Err` is a refused read: all-ones or a
    /// fault, as the alias decides.
    fn read_row(
        &mut self,
        row: usize,
        raw: bool,
        guarded: bool,
        secure: bool,
        debug: bool,
    ) -> core::result::Result<u32, ()> {
        if !debug && !self.may_read(row, secure) {
            self.intr |= if secure {
                INT_RD_SEC_FAIL
            } else {
                INT_RD_NSEC_FAIL
            };
            return Err(());
        }
        let stored = self.rows[row] & ROW_MASK;
        if raw {
            return Ok(stored);
        }
        match ecc_decode(stored) {
            Ok(data) => Ok(u32::from(data)),
            Err(_) if guarded && !debug => Err(()),
            Err(data) => Ok(u32::from(data)),
        }
    }

    /// Execute `SBPI_INSTR`.
    fn sbpi(&mut self, instr: u32) {
        self.sbpi_status |= STATUS_INSTR_DONE;
        if self.usr & USR_DCTRL != 0 {
            // The array belongs to the data interface; the bridge is not
            // connected.
            return;
        }
        let target = (instr >> 16) & 0xff;
        let cmd = (instr >> 8) & 0xff;
        let size = (((instr >> 24) & 0xf) + 1) as usize;
        if !matches!(target, TARGET_DAP | TARGET_PMC) {
            return;
        }
        let addr = (cmd & 0x3f) as usize;
        if instr & INSTR_HAS_PAYLOAD == 0 {
            if target == TARGET_PMC && cmd == PMC_START && instr & INSTR_IS_WR != 0 {
                self.pmc_start();
            }
            return;
        }
        let regs = if target == TARGET_DAP {
            &mut self.dap
        } else {
            &mut self.pmc
        };
        match (cmd & 0xc0, instr & INSTR_IS_WR != 0) {
            (0xc0, true) => {
                for i in 0..size {
                    regs[(addr + i) & 0x3f] = if size == 1 {
                        instr as u8
                    } else {
                        (self.sbpi_wdata[i / 4] >> (8 * (i % 4))) as u8
                    };
                }
            }
            (0x80, false) => {
                let mut rdata = [0u32; 4];
                for i in 0..size {
                    let reg = (addr + i) & 0x3f;
                    // The PMC's status never reads busy.
                    let byte = if target == TARGET_PMC && reg == PMC_CTRL_STATUS {
                        0
                    } else {
                        regs[reg]
                    };
                    rdata[i / 4] |= u32::from(byte) << (8 * (i % 4));
                    self.sbpi_status =
                        (self.sbpi_status & !0x00ff_0000) | (u32::from(byte) << 16);
                }
                self.sbpi_rdata = rdata;
                self.sbpi_status |= STATUS_RDATA_VLD;
            }
            _ => {}
        }
    }

    /// The PMC's `START`: run the selected function.
    fn pmc_start(&mut self) {
        if self.pmc[PMC_CTRL_STATUS] != PMC_FUNCTION_PROGRAM {
            return;
        }
        let row = usize::from(self.dap[DAP_CQ0]) | (usize::from(self.dap[DAP_CQ1]) << 8);
        if row >= ROWS {
            return;
        }
        if !self.may_program(row) {
            self.intr |= INT_SBPI_WR_FAIL;
            return;
        }
        let data = u32::from(self.dap[DAP_DR0]) | (u32::from(self.dap[DAP_DR1]) << 8);
        let current = self.rows[row];
        let target = if self.dap[DAP_DPCR] & 1 != 0 {
            data | (u32::from(self.dap[DAP_ECC]) << 16)
        } else {
            brp_encode(ecc_encode(data as u16), current)
        };
        // A fuse is blown or it is not.
        self.rows[row] = (current | target) & ROW_MASK;
    }
}

#[derive(Debug)]
struct Shared {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    /// The `unselected` output ([`UNSELECTED_PIN`]).
    unselected: Mutex<Option<WireSource>>,
    /// Honour [`MemAttrs::secure`] rather than treating every access as Secure.
    trustzone: bool,
    /// The host file the rows came from and go back to, if the run installed
    /// one, and the rows it holds now. A leaf: never held with `state`.
    media: Option<Arc<dyn Medium>>,
    on_medium: Mutex<Vec<u32>>,
}

impl Shared {
    fn secure(&self, attrs: MemAttrs) -> bool {
        !self.trustzone || attrs.secure
    }

    /// Drive `irq` and `unselected` to what the state says. No lock held.
    fn refresh_irq(&self) {
        let (ints, unselected) = {
            let state = self.state.lock();
            (state.ints() != 0, state.unselected())
        };
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(ints));
        }
        let source = self.unselected.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(unselected));
        }
    }
}

impl RegBlock for Shared {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let mut state = self.state.lock();
        Ok(match offset {
            0..SW_LOCK_END => u32::from(state.sw_lock[(offset / 4) as usize]),
            SBPI_INSTR => state.sbpi_instr,
            SBPI_WDATA0..=SBPI_WDATA3 => state.sbpi_wdata[((offset - SBPI_WDATA0) / 4) as usize],
            SBPI_RDATA0..=SBPI_RDATA3 => {
                let slot = &mut state.sbpi_rdata[((offset - SBPI_RDATA0) / 4) as usize];
                let value = *slot;
                // "Once read, the data in the register will automatically
                // clear to 0."
                if !attrs.debug {
                    *slot = 0;
                }
                value
            }
            SBPI_STATUS => state.sbpi_status,
            USR => state.usr,
            DBG => {
                DBG_PSM_DONE
                    | if state.dbg_seen { DBG_ROSC_UP_SEEN } else { 0 }
                    | if state.rma { DBG_RMA } else { 0 }
            }
            BIST => state.bist,
            CRITICAL => state.critical,
            KEY_VALID => u32::from(state.key_valid),
            DEBUGEN => state.debugen,
            DEBUGEN_LOCK => state.debugen_lock,
            ARCHSEL => state.archsel,
            ARCHSEL_STATUS => state.archsel_status,
            BOOTDIS => state.bootdis,
            INTR => state.intr,
            INTE => state.inte,
            INTF => state.intf,
            INTS => state.ints(),
            // CRT_KEY_W0..3 are write-only and read zero, like every hole.
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        {
            let mut state = self.state.lock();
            let state = &mut *state;
            match offset {
                // "Writes are OR'd with the current value": nothing clears.
                0..SW_LOCK_END if op != AliasOp::Clear => {
                    let writable = if self.secure(attrs) { 0xf } else { 0xc };
                    state.sw_lock[(offset / 4) as usize] |= wdata as u8 & writable;
                }
                SBPI_INSTR => {
                    let value = op.apply(state.sbpi_instr, wdata);
                    state.sbpi_instr = value & INSTR_STORED & !INSTR_EXEC;
                    // EXEC is self-clearing, so only the written one fires.
                    if wdata & INSTR_EXEC != 0 && op != AliasOp::Clear {
                        state.sbpi(value);
                    }
                }
                SBPI_WDATA0..=SBPI_WDATA3 => {
                    let slot = &mut state.sbpi_wdata[((offset - SBPI_WDATA0) / 4) as usize];
                    *slot = op.apply(*slot, wdata);
                }
                SBPI_STATUS if op != AliasOp::Clear || wdata != 0 => {
                    state.sbpi_status &= !(wdata & STATUS_WC);
                }
                USR => state.usr = op.apply(state.usr, wdata) & USR_MASK,
                DBG if wdata & DBG_ROSC_UP_SEEN != 0 => state.dbg_seen = false,
                // CNT_CLR self-clears and the counters are not modelled.
                BIST => state.bist = op.apply(state.bist, wdata) & BIST_RW,
                CRT_KEY_W0..=CRT_KEY_W3 => {
                    let slot = &mut state.crt_key[((offset - CRT_KEY_W0) / 4) as usize];
                    *slot = op.apply(*slot, wdata);
                }
                DEBUGEN => {
                    let locked = state.debugen_lock;
                    let value = op.apply(state.debugen, wdata) & DEBUGEN_MASK;
                    state.debugen = (state.debugen & locked) | (value & !locked);
                }
                DEBUGEN_LOCK if op != AliasOp::Clear => {
                    state.debugen_lock |= wdata & DEBUGEN_MASK;
                }
                ARCHSEL => {
                    state.archsel = op.apply(state.archsel, wdata) & state.archsel_mask();
                }
                BOOTDIS => {
                    // NEXT only accumulates; NOW is write-one-to-clear.
                    if op != AliasOp::Clear {
                        state.bootdis |= wdata & BOOTDIS_NEXT;
                    }
                    state.bootdis &= !(wdata & BOOTDIS_NOW);
                }
                INTR => state.intr &= !(wdata & INT_WC),
                INTE => state.inte = op.apply(state.inte, wdata) & INT_MASK,
                INTF => state.intf = op.apply(state.intf, wdata) & INT_MASK,
                _ => {}
            }
        }
        self.refresh_irq();
        Ok(())
    }
}

/// The read data aliases: `offset` bit 14 selects raw, bit 15 guarded.
#[derive(Debug)]
struct Data {
    shared: Arc<Shared>,
    /// Added to a region-relative offset to place it in the 64 kB data space.
    base: u64,
}

impl Data {
    fn word(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let raw = offset & 0x4000 != 0;
        let guarded = offset & 0x8000 != 0;
        let within = offset & (ALIAS_BYTES - 1);
        let secure = self.shared.secure(attrs);
        let mut state = self.shared.state.lock();
        if state.usr & USR_DCTRL == 0 && !attrs.debug {
            state.intr |= INT_DCTRL_FAIL;
            return Err(BusError::Protected);
        }
        let mut read = |row: usize| state.read_row(row, raw, guarded, secure, attrs.debug);
        let fail = |all_ones: u32| {
            if guarded {
                Err(BusError::Protected)
            } else {
                Ok(all_ones)
            }
        };
        if raw {
            return match read((within / 4) as usize) {
                Ok(value) => Ok(value),
                Err(()) => fail(u32::MAX),
            };
        }
        if within >= ECC_BYTES {
            return Err(BusError::Unassigned);
        }
        let row = (within / 2) as usize;
        let mut word = 0;
        for half in 0..2 {
            let value = match read(row + half) {
                Ok(value) => value,
                Err(()) => fail(0xffff)?,
            };
            word |= value << (16 * half);
        }
        Ok(word)
    }
}

impl MemOps for Data {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let word = self.word((self.base + offset) & !3, attrs);
        if !attrs.debug {
            self.shared.refresh_irq();
        }
        dst.copy_from_slice(&word?.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        // "Writing to the read data aliases is not a valid operation, and
        // will always return a bus fault."
        Err(BusError::Protected)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The RP2350 OTP block.
#[derive(Debug)]
pub struct Otp {
    shared: Arc<Shared>,
    regs: RegionRef,
    /// `data`, then `ecc`, `raw`, `ecc-guarded`, `raw-guarded`.
    data: [RegionRef; 5],
}

const DATA_NAMES: [&str; 5] = ["data", "ecc", "raw", "ecc-guarded", "raw-guarded"];

/// What `arch` may be.
const ARCHES: &[&str] = &["arm", "riscv"];

impl Otp {
    /// Validate `props` and build the device.
    ///
    /// Properties:
    ///
    /// * `seed` — what the factory-programmed identifiers are derived from.
    /// * `gpios` — `NUM_GPIOS`: 30 (the QFN-60 RP2350A, the default) or 48.
    /// * `image` — a media slot holding a raw dump that replaces the factory
    ///   contents: row *n* is the little-endian word at byte `4n`.
    /// * `drive` — the name a host medium holding the array is looked for
    ///   under; it wins over `image`, and is written back.
    /// * `trustzone` — honour the access's Secure attribute (default: every
    ///   access is Secure).
    /// * `arch` — which processors the machine has: `"arm"` (the default) or
    ///   `"riscv"`, which is what `ARCHSEL_STATUS` then reports.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] for an
    /// image that is too large or not a whole number of rows.
    pub fn new(props: &Props) -> Result<Otp> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 0)?;
        let gpios = r.or_range("gpios", 30u64, 0..=0xffff)?;
        let image = r
            .optional_media("image")?
            .map(crate::core::props::Media::to_bytes);
        let slot = r.optional_str("drive")?;
        let trustzone = r.or("trustzone", false)?;
        let riscv = r.or_enum("arch", "arm", ARCHES)? == "riscv";
        r.finish()?;

        // A file the *host* installed under the drive's name wins over the
        // media table's bytes, as it does for a drive.
        let supplied = match (props.hosts(), slot) {
            (Some(hosts), Some(name)) => medium::get(hosts, name)?.and_then(|slot| slot.take()),
            _ => None,
        };
        if let Some(medium) = supplied {
            if medium.capacity() != IMAGE_BYTES as u64 {
                return Err(Error::Config {
                    at: CLASS_NAME.to_string(),
                    message: alloc::format!(
                        "the medium bound to the OTP holds {} byte(s); the array is \
                         {IMAGE_BYTES}, 4 bytes a row, and its backing file is all of it",
                        medium.capacity()
                    ),
                });
            }
            let mut image = vec![0u8; IMAGE_BYTES];
            medium
                .read_at(0, &mut image)
                .map_err(|e| medium::error_at(0, e))?;
            let on_medium: Vec<u32> = image
                .as_chunks::<4>()
                .0
                .iter()
                .map(|w| u32::from_le_bytes(*w) & ROW_MASK)
                .collect();
            // Never programmed at all: fresh from the factory.
            let rows = if on_medium.iter().all(|row| *row == 0) {
                factory_rows(seed, gpios as u16)
            } else {
                on_medium.clone()
            };
            return Ok(Otp::build(rows, trustzone, riscv, Some(medium), on_medium));
        }

        let rows = match image {
            None => factory_rows(seed, gpios as u16),
            Some(image) => {
                if image.len() > IMAGE_BYTES || image.len() % 4 != 0 {
                    return Err(Error::Config {
                        at: CLASS_NAME.to_string(),
                        message: alloc::format!(
                            "an OTP image of {} byte(s): it is 4 bytes a row, little-endian, \
                             and at most {IMAGE_BYTES} bytes",
                            image.len()
                        ),
                    });
                }
                let mut rows = vec![0u32; ROWS];
                for (row, word) in rows.iter_mut().zip(image.as_chunks::<4>().0) {
                    *row = u32::from_le_bytes(*word) & ROW_MASK;
                }
                rows
            }
        };
        Ok(Otp::with_rows(rows, trustzone, riscv))
    }

    fn with_rows(rows: Vec<u32>, trustzone: bool, riscv: bool) -> Otp {
        Otp::build(rows, trustzone, riscv, None, Vec::new())
    }

    fn build(
        rows: Vec<u32>,
        trustzone: bool,
        riscv: bool,
        media: Option<Arc<dyn Medium>>,
        on_medium: Vec<u32>,
    ) -> Otp {
        let shared = Arc::new(Shared {
            strobes: Strobes::new(),
            state: Mutex::with_rank(LockRank::DEVICE, State::new(rows, riscv)),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            unselected: Mutex::with_rank(LockRank::WIRE, None),
            trustzone,
            media,
            on_medium: Mutex::with_rank(LockRank::LEAF, on_medium),
        });
        let regs = Arc::new(Region::io(
            "otp",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&shared))),
        ));
        let data = core::array::from_fn(|i| {
            let (len, base) = match i {
                0 => (4 * ALIAS_BYTES, 0),
                // ecc 0x0000, raw 0x4000, ecc-guarded 0x8000, raw-guarded 0xc000.
                1 => (ALIAS_BYTES, 0x0000),
                2 => (ALIAS_BYTES, 0x4000),
                3 => (ALIAS_BYTES, 0x8000),
                _ => (ALIAS_BYTES, 0xc000),
            };
            Arc::new(Region::io(
                alloc::format!("otp.{}", DATA_NAMES[i]),
                len,
                Arc::new(Data {
                    shared: Arc::clone(&shared),
                    base,
                }),
            )) as RegionRef
        });
        Otp { shared, regs, data }
    }

    /// The stored 24 bits of `row`, for a test or a host that dumps the
    /// array. No permission applies and nothing is latched.
    #[must_use]
    pub fn row(&self, row: usize) -> u32 {
        self.shared.state.lock().rows[row]
    }

    /// Write every row that differs from the host file back to it, if the
    /// run installed one.
    ///
    /// # Errors
    ///
    /// [`Error::State`] if the medium is read only and a fuse was blown, or
    /// it refused a write or the flush.
    pub fn write_back(&self) -> Result<()> {
        let Some(media) = &self.shared.media else {
            return Ok(());
        };
        // Each lock alone, and neither across the medium: a host file has
        // locks of its own.
        let rows = self.shared.state.lock().rows.clone();
        let held = self.shared.on_medium.lock().clone();
        if held == rows {
            return Ok(());
        }
        if media.is_read_only() {
            return Err(Error::State(alloc::format!(
                "the OTP's medium ({}) is read only and the guest programmed it",
                media.describe()
            )));
        }
        for (n, (row, held)) in rows.iter().zip(&held).enumerate() {
            if row != held {
                let at = 4 * n as u64;
                media
                    .write_at(at, &row.to_le_bytes())
                    .map_err(|e| medium::error_at(at, e))?;
            }
        }
        media.flush().map_err(|e| medium::error_at(0, e))?;
        *self.shared.on_medium.lock() = rows;
        Ok(())
    }
}

impl Strobed for Shared {
    /// The block's stage of the power-on state machine restarted: what a
    /// warm reset does to it.
    fn strobe(&self, _which: u32) {
        self.state.lock().reset(ResetKind::Warm);
        self.refresh_irq();
    }
}

impl Device for Otp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.shared.state.lock().reset(kind);
        self.shared.refresh_irq();
    }

    fn flush(&self) -> Result<()> {
        // What a run ends with: nothing else will blow these fuses in the
        // file they came from.
        self.write_back()
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // The rows are always in the snapshot, file behind them or not: the
        // array is 16 kB, and a snapshot that did not carry it could not be
        // restored beside a file somebody has since programmed further.
        let state = self.shared.state.lock();
        w.write_bytes(&rows_to_image(&state.rows))?;
        w.write_bytes(&state.sw_lock)?;
        w.write_bytes(&state.key_cfg)?;
        for key in state.keys {
            w.write_u64(key as u64)?;
            w.write_u64((key >> 64) as u64)?;
        }
        w.write_u8(state.key_valid)?;
        w.write_u32(state.critical)?;
        w.write_bool(state.rma)?;
        w.write_u32(state.sbpi_instr)?;
        for word in state.sbpi_wdata.iter().chain(&state.sbpi_rdata) {
            w.write_u32(*word)?;
        }
        w.write_u32(state.sbpi_status)?;
        w.write_bytes(&state.dap)?;
        w.write_bytes(&state.pmc)?;
        w.write_u32(state.usr)?;
        w.write_bool(state.dbg_seen)?;
        w.write_u32(state.bist)?;
        for word in state.crt_key {
            w.write_u32(word)?;
        }
        w.write_u32(state.debugen)?;
        w.write_u32(state.debugen_lock)?;
        w.write_u32(state.archsel)?;
        w.write_u32(state.archsel_status)?;
        w.write_u32(state.bootdis)?;
        w.write_u32(state.intr)?;
        w.write_u32(state.inte)?;
        w.write_u32(state.intf)
        // The `irq` wire is wiring, not chip state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        fn fixed<const N: usize>(bytes: &[u8]) -> Result<[u8; N]> {
            bytes
                .try_into()
                .map_err(|_| Error::State("an OTP snapshot field is the wrong size".into()))
        }
        let image = r.read_bytes()?;
        if image.len() != IMAGE_BYTES {
            return Err(Error::State("an OTP snapshot is the wrong size".into()));
        }
        let rows = image
            .as_chunks::<4>()
            .0
            .iter()
            .map(|w| u32::from_le_bytes(*w) & ROW_MASK)
            .collect();
        let riscv = self.shared.state.lock().riscv;
        let mut state = State::new(rows, riscv);
        state.sw_lock = fixed(r.read_bytes()?)?;
        state.key_cfg = fixed(r.read_bytes()?)?;
        for key in &mut state.keys {
            let low = u128::from(r.read_u64()?);
            *key = low | (u128::from(r.read_u64()?) << 64);
        }
        state.key_valid = r.read_u8()?;
        state.critical = r.read_u32()?;
        state.rma = r.read_bool()?;
        state.sbpi_instr = r.read_u32()?;
        for word in state.sbpi_wdata.iter_mut().chain(&mut state.sbpi_rdata) {
            *word = r.read_u32()?;
        }
        state.sbpi_status = r.read_u32()?;
        state.dap = fixed(r.read_bytes()?)?;
        state.pmc = fixed(r.read_bytes()?)?;
        state.usr = r.read_u32()? & USR_MASK;
        state.dbg_seen = r.read_bool()?;
        state.bist = r.read_u32()?;
        for word in &mut state.crt_key {
            *word = r.read_u32()?;
        }
        state.debugen = r.read_u32()?;
        state.debugen_lock = r.read_u32()?;
        state.archsel = r.read_u32()? & 3;
        state.archsel_status = r.read_u32()? & 3;
        state.bootdis = r.read_u32()? & 3;
        state.intr = r.read_u32()? & INT_MASK;
        state.inte = r.read_u32()? & INT_MASK;
        state.intf = r.read_u32()? & INT_MASK;
        *self.shared.state.lock() = state;
        self.shared.refresh_irq();
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        (port == RESTART_PIN).then(|| self.shared.strobes.sink(&self.shared, 0, sources))
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        if matches!(name, "" | "regs") {
            return Some(Arc::clone(&self.regs));
        }
        let index = DATA_NAMES.iter().position(|n| *n == name)?;
        Some(Arc::clone(&self.data[index]))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_PIN => *self.shared.irq.lock() = Some(source),
            UNSELECTED_PIN => *self.shared.unselected.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: alloc::format!(
                        "the OTP block drives `{IRQ_PIN}` and `{UNSELECTED_PIN}`"
                    ),
                });
            }
        }
        self.shared.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | UNSELECTED_PIN) {
            self.shared.refresh_irq();
        }
    }
}

impl Instance for Otp {}

/// The `rp.otp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 OTP: 4096 fuse rows with ECC and raw read aliases, page locks, the \
              critical flags and SBPI programming",
    properties: &[
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "what the factory-programmed chip and random identifiers derive from \
                      (default 0)",
        },
        PropertySpec {
            name: "gpios",
            kind: ValueKind::Uint,
            required: false,
            summary: "the NUM_GPIOS row: 30 for an RP2350A (default), 48 for an RP2350B",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "a raw dump replacing the factory contents: 4 little-endian bytes a row",
        },
        PropertySpec {
            name: "drive",
            kind: ValueKind::Str,
            required: false,
            summary: "the name a host medium holding the whole array is looked for under \
                      (`--drive <name>=otp.bin`); read at construction, written back at the \
                      end of a run",
        },
        PropertySpec {
            name: "trustzone",
            kind: ValueKind::Bool,
            required: false,
            summary: "honour an access's Secure attribute (default false: all are Secure)",
        },
        PropertySpec {
            name: "arch",
            kind: ValueKind::Str,
            required: false,
            summary: "which processors the machine has, as ARCHSEL_STATUS reports them: \
                      `arm` (default) or `riscv`",
        },
    ],
    construct: |props| Ok(Box::new(Otp::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Otp::new(props)?)))
}

/// What the validator should know about `rp.otp`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("gpios", ValueKind::Uint))
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("drive", ValueKind::Str))
        .prop(PropSchema::new("trustzone", ValueKind::Bool))
        .prop(PropSchema::new("arch", ValueKind::Str).values(ARCHES))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(UNSELECTED_PIN, PortDir::Out);
    for name in DATA_NAMES {
        schema = schema.region(name);
    }
    vec![schema]
}

#[cfg(test)]
mod tests;
