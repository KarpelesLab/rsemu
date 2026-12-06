//! The K210 boot ROM, behaviourally: load the image from SPI flash and start
//! the harts.
//!
//! The mask ROM at `0x8800_0000` (128 KiB, SDK `platform.h`) is Canaan's and
//! is not reproduced; what it does for a board that boots from flash is. It
//! reads the image the flashing tool wrote at offset 0 of the NOR on SPI3,
//! checks it, copies it to SRAM at `0x8000_0000` and jumps there — both
//! cores. It also exports a `printf`, which second-stage loaders call by
//! address.
//!
//! # The image (kflash.py, MIT, Copyright 2019 Kendryte)
//!
//! ```text
//!   offset 0   1 byte    AES flag: 0 plain, 1 encrypted with the OTP key
//!   offset 1   4 bytes   length N of the application, little-endian
//!   offset 5   N bytes   the application, linked at 0x80000000
//!   offset 5+N 32 bytes  SHA-256 of bytes 0 .. 5+N
//! ```
//!
//! That is what `kflash.py`'s `flash_firmware` builds and writes at flash
//! address 0, and so what every K210 board's flash holds. A bad digest or an
//! encrypted image (whose key is in OTP and not modelled) leaves both harts
//! parked in the ROM, as a board that failed its boot check sits waiting for
//! the ISP tool — that path (the UART bootloader) is not modelled.
//!
//! # Two ways to supply the image
//!
//! * The flash's own contents (`--media flash=flash.bin`, or a `--drive`):
//!   the ROM reads them over the SPI bus at every reset, as the real one
//!   does, so firmware that rewrote its own flash boots the new image after
//!   a soft reset.
//! * `image` (the `firmware` slot): the *application* — the `.bin` a K210
//!   SDK build or a MaixPy/Krux release produces, which `kflash.py` would
//!   wrap. It is written to SRAM at reset as though the ROM had loaded it,
//!   and the flash is left alone. Empty, the flash is read.
//!
//! # The program the harts run
//!
//! The ROM region holds a few instructions of rsemu's own (below,
//! [`rom_words`]) and one status word the device answers with: whether
//! the last reset's load succeeded. Both harts reset to `0x8800_0000`. On a
//! good load hart 0 sets UARTHS up for the ROM's console — transmitter and
//! receiver on, `div` 3384, 115 200 baud from the 390 MHz the CPU runs at —
//! and then **both** harts set a stack pointer and jump to `0x8000_0000`,
//! together and with no IPI. On a failed load both sleep in `wfi` for good.
//!
//! *Both harts, no IPI* is what Krux's first-stage loader needs, and it is
//! hardware-confirmed: Kboot (`selfcustody/Kboot`, Apache-2.0,
//! `src/bootloader_lo/main.c`, "We come here twice: running on core #0 and
//! running on core #1") runs on every Krux device, and its core 0 waits for
//! core 1 to set a flag before it does anything. An SDK application is
//! indifferent to it: its core 1 spins in `thread_entry` until core 0's
//! `core_enable`, IPI or not (`lib/bsp/entry_user.c`).
//!
//! The stack pointers, `0x8060_0000` for hart 0 and `0x805f_8000` for hart 1
//! (the top of the 6 MiB SRAM, 32 KiB each) are `[?]`: no source gives the
//! ROM's own. Kboot's stages never set one and call functions from their
//! first instruction, so the ROM must leave one that is clear of both
//! stages — `0x8000_0000` and `0x805e_0000`, 32 KiB each — and of the 3 MiB
//! application Kboot copies to `0x8000_0000`. The UARTHS setup is the
//! same kind of inference: the ROM's own `printf` prints on it before any
//! loader has configured it.
//!
//! # The exported functions
//!
//! Kboot calls `printf` at `0x8800_1418` and `printk` at `0x8800_16b0`
//! (`rom_printf`, `rom_printk` in its sources: fixed ROM addresses, the
//! only ones it uses). Both are the same here: C's `printf` on UARTHS
//! (`src/dev/k210/printf.rs` has the format). The entry point ([`printf_words`])
//! is guest code that spills `a0`…`a7` under the caller's stack arguments,
//! so the variadic arguments are one array, and hands the device a frame on
//! its stack with one 64-bit store to [`SVC_OFFSET`]: the device formats the
//! call into the frame 256 bytes at a time and the entry point writes them
//! to UARTHS, polling `txdata.FULL` as any driver does, so the console sees
//! them at line rate. The device keeps nothing between two calls, and two
//! harts can print at once. Any other ROM address holds zeros: an illegal
//! instruction, so a call to a function this model has not got traps where
//! it is made.
//!
//! # State
//!
//! The status word is in the snapshot. The image is media, and a snapshot
//! does not carry it (`ROADMAP.md` §4.5); what the load put in SRAM is SRAM's.
//!
//! Sources: the Kendryte K210 datasheet (boot modes, memory map); the
//! Kendryte standalone SDK (Apache-2.0, Copyright 2018 Canaan Inc.),
//! `lib/bsp/include/platform.h`, `lib/bsp/crt.S`, `lib/bsp/entry_user.c`,
//! `lib/drivers/uarths.c`; `kflash.py` (MIT) for the image format; Kboot
//! (Apache-2.0, Copyright 2019-2020 LoBo) for the hand-off and the exported
//! addresses. No ROM image, ROM disassembly or emulator source was
//! consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::bus::spi::{ChipSelect, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::ClassSchema;

use super::{digest, printf};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "k210.boot";
const STATE_VERSION: u32 = 1;

/// The ROM's size (SDK `platform.h`, `ROM_SIZE`).
pub const ROM_SIZE: u64 = 128 * 1024;
/// Where the image is loaded and both harts jump (`RAM_BASE_ADDR`).
pub const LOAD_ADDR: u64 = 0x8000_0000;
/// How much SRAM there is to load into: the 6 MiB general SRAM
/// (`RAM_SIZE`). The 2 MiB AI SRAM above it is the KPU's.
pub const LOAD_LIMIT: u64 = 6 * 1024 * 1024;
/// Where in the ROM the status word is.
const STATUS_OFFSET: u64 = 0x100;
/// The service register `printf`'s entry point stores its frame to.
pub const SVC_OFFSET: u64 = 0x1400;
/// `printf`'s address in the ROM (Kboot's `rom_printf`).
pub const PRINTF_OFFSET: u64 = 0x1418;
/// `printk`'s (Kboot's `rom_printk`).
pub const PRINTK_OFFSET: u64 = 0x16b0;
/// How much of the ROM is not zeros.
const CODE_BYTES: usize = 0x1800;
/// The bytes one service call formats into the frame.
const CHUNK: usize = 256;
/// `printf`'s stack frame: the offset in and the chunk length out, the
/// chunk, and `a0`…`a7` at its top, under the caller's stack arguments.
const FRAME: i32 = 16 + CHUNK as i32 + 64;
/// Where in the frame the spilled `a0` is.
const SPILL: i32 = FRAME - 64;
/// UARTHS (`UARTHS_BASE_ADDR`), the ROM's console.
const UARTHS_BASE: u32 = 0x3800_0000;
/// `div` for 115 200 baud at 390 MHz (SDK `uarths_init`: `freq / baud - 1`).
const UARTHS_DIV: i32 = 3384;
/// The flash's read-data command (JEDEC `03h`), which every NOR answers.
const READ: u32 = 0x03;
/// The image header: AES flag and length.
const HEADER: usize = 5;

// -- the ROM program ---------------------------------------------------------

const RA: u32 = 1;
const SP: u32 = 2;
const T0: u32 = 5;
const T1: u32 = 6;
const T2: u32 = 7;
const T3: u32 = 28;
const A0: u32 = 10;
const A1: u32 = 11;

const fn i_type(opcode: u32, funct3: u32, rd: u32, rs1: u32, imm: i32) -> u32 {
    ((imm as u32 & 0xfff) << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode
}
const fn s_type(funct3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    (((imm >> 5) & 0x7f) << 25)
        | (rs2 << 20)
        | (rs1 << 15)
        | (funct3 << 12)
        | ((imm & 0x1f) << 7)
        | 0x23
}
const fn b_type(funct3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    (((imm >> 12) & 1) << 31)
        | (((imm >> 5) & 0x3f) << 25)
        | (rs2 << 20)
        | (rs1 << 15)
        | (funct3 << 12)
        | (((imm >> 1) & 0xf) << 8)
        | (((imm >> 11) & 1) << 7)
        | 0x63
}
const fn jal(rd: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    (((imm >> 20) & 1) << 31)
        | (((imm >> 1) & 0x3ff) << 21)
        | (((imm >> 11) & 1) << 20)
        | (((imm >> 12) & 0xff) << 12)
        | (rd << 7)
        | 0x6f
}
const fn lui(rd: u32, upper: u32) -> u32 {
    (upper & 0xffff_f000) | (rd << 7) | 0x37
}
const fn r_type(funct7: u32, rd: u32, rs1: u32, rs2: u32) -> u32 {
    (funct7 << 25) | (rs2 << 20) | (rs1 << 15) | (rd << 7) | 0x33
}
const fn csrrs(rd: u32, csr: u32, rs1: u32) -> u32 {
    i_type(0x73, 2, rd, rs1, csr as i32)
}
const fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x13, 0, rd, rs1, imm)
}
const fn slli(rd: u32, rs1: u32, shamt: i32) -> u32 {
    i_type(0x13, 1, rd, rs1, shamt)
}
const fn sd(rs2: u32, rs1: u32, imm: i32) -> u32 {
    s_type(3, rs1, rs2, imm)
}
const fn sw(rs2: u32, rs1: u32, imm: i32) -> u32 {
    s_type(2, rs1, rs2, imm)
}
const fn ld(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x03, 3, rd, rs1, imm)
}

const MHARTID: u32 = 0xf14;
const WFI: u32 = 0x1050_0073;

/// The reset program, from offset 0. Each line is one instruction, with its
/// offset.
#[must_use]
pub const fn rom_words() -> [u32; 21] {
    [
        csrrs(A0, MHARTID, 0),                              // 00 a0 = mhartid
        0x17 | (T0 << 7),                                   // 04 auipc t0, 0
        // 08 lwu t1, STATUS(t0): t0 is the auipc's own address, 4 into the ROM.
        i_type(0x03, 6, T1, T0, STATUS_OFFSET as i32 - 4),
        b_type(0, T1, 0, 0x4c - 0x0c),                      // 0c beqz t1, park
        b_type(1, A0, 0, 0x30 - 0x10),                      // 10 bnez a0, stack
        lui(T2, UARTHS_BASE),                               // 14 t2 = UARTHS
        addi(T1, 0, 1),                                     // 18 t1 = 1
        sw(T1, T2, 0x08),                                   // 1c txctrl = TXEN
        sw(T1, T2, 0x0c),                                   // 20 rxctrl = RXEN
        lui(T1, 0x1000),                                    // 24 t1 = 4096
        addi(T1, T1, UARTHS_DIV - 0x1000),                  // 28 t1 = 3384
        sw(T1, T2, 0x18),                                   // 2c div = t1
        lui(SP, 0x4030_0000),                               // 30 stack: sp = 0x4030_0000
        slli(SP, SP, 1),                                    // 34 sp = 0x8060_0000
        slli(T3, A0, 15),                                   // 38 t3 = hartid * 32 KiB
        r_type(0x20, SP, SP, T3),                           // 3c sp -= t3
        addi(T2, 0, 1),                                     // 40 t2 = 1
        slli(T2, T2, 31),                                   // 44 t2 = 0x8000_0000
        i_type(0x67, 0, 0, T2, 0),                          // 48 jr t2
        WFI,                                                // 4c park: wfi
        jal(0, -4),                                         // 50 j park
    ]
}

/// `printf`, from [`PRINTF_OFFSET`]: spill the arguments, then ask the
/// device for the output a chunk at a time and put each byte to UARTHS.
#[must_use]
pub const fn printf_words() -> [u32; 32] {
    // From the `auipc` at 24 to the service register.
    let svc = SVC_OFFSET as i32 - (PRINTF_OFFSET as i32 + 0x24);
    [
        addi(SP, SP, -FRAME),                               // 00 the frame
        sd(A0, SP, SPILL),                                  // 04 a0..a7 under the
        sd(A0 + 1, SP, SPILL + 8),                          // 08   caller's stack
        sd(A0 + 2, SP, SPILL + 16),                         // 0c   arguments: one
        sd(A0 + 3, SP, SPILL + 24),                         // 10   array of them
        sd(A0 + 4, SP, SPILL + 32),                         // 14
        sd(A0 + 5, SP, SPILL + 40),                         // 18
        sd(A0 + 6, SP, SPILL + 48),                         // 1c
        sd(A0 + 7, SP, SPILL + 56),                         // 20
        0x17 | (T0 << 7),                                   // 24 auipc t0, 0
        addi(T0, T0, svc),                                  // 28 t0 = the service
        lui(T2, UARTHS_BASE),                               // 2c t2 = UARTHS
        sd(0, SP, 0),                                       // 30 offset = 0
        sd(SP, T0, 0),                                      // 34 chunk: the service
        ld(T1, SP, 8),                                      // 38 t1 = its length
        b_type(0, T1, 0, 0x74 - 0x3c),                      // 3c beqz t1, done
        addi(T3, SP, 16),                                   // 40 t3 = the chunk
        r_type(0, T1, T1, T3),                              // 44 t1 = its end
        i_type(0x03, 2, A1, T2, 0),                         // 48 put: lw a1, txdata
        b_type(4, A1, 0, -4),                               // 4c bltz a1, put (FULL)
        i_type(0x03, 4, A1, T3, 0),                         // 50 lbu a1, 0(t3)
        sw(A1, T2, 0),                                      // 54 txdata = a1
        addi(T3, T3, 1),                                    // 58 t3 += 1
        b_type(1, T3, T1, 0x48 - 0x5c),                     // 5c bne t3, t1, put
        ld(A1, SP, 0),                                      // 60 offset
        ld(T1, SP, 8),                                      // 64   += length
        r_type(0, A1, A1, T1),                              // 68
        sd(A1, SP, 0),                                      // 6c
        jal(0, 0x34 - 0x70),                                // 70 j chunk
        ld(A0, SP, 0),                                      // 74 done: a0 = the count
        addi(SP, SP, FRAME),                                // 78 the frame back
        i_type(0x67, 0, 0, RA, 0),                          // 7c ret
    ]
}

/// What the last reset's load came to.
#[derive(Debug, Default)]
struct Status {
    /// Whether the image was loaded: the word the ROM program tests.
    loaded: bool,
    /// Why not, if it was not. Not state: derived from the media at reset.
    error: Option<String>,
    /// How many loads have run, for tests.
    loads: u64,
}

#[derive(Debug)]
struct Rom {
    code: Vec<u8>,
    status: Mutex<Status>,
    /// The space `printf` reads its arguments from and writes its output
    /// into, weakly: the space holds this region, and the machine owns both.
    space: Mutex<Option<Weak<AddressSpace>>>,
}

impl Rom {
    /// One call of the `printf` service: format the call whose frame is at
    /// `frame` and put the chunk of output from the frame's offset into it.
    fn printf(&self, frame: u64, attrs: MemAttrs) -> MemResult {
        let space = self.space.lock().as_ref().and_then(Weak::upgrade);
        let Some(space) = space else {
            return Err(BusError::BadAccess);
        };
        // Guest memory is read as a debugger reads it: the arguments and
        // the strings are RAM, and a pointer that is not must not have the
        // read act on a device.
        let peek = MemAttrs::DEBUG;
        let at = |n: i32| frame.wrapping_add(n as u64);
        let offset = space.read(at(0), Width::U64, peek)?;
        let fmt_ptr = space.read(at(SPILL), Width::U64, peek)?;
        let mut string = |p: u64| read_cstr(&space, p);
        let out = if fmt_ptr == 0 {
            Vec::new()
        } else {
            let fmt = read_cstr(&space, fmt_ptr);
            let mut slot = at(SPILL + 8);
            let mut next = || {
                let v = space.read(slot, Width::U64, peek).unwrap_or(0);
                slot = slot.wrapping_add(8);
                v
            };
            printf::format(&fmt, &mut next, &mut string)
        };
        let from = usize::try_from(offset).unwrap_or(usize::MAX).min(out.len());
        let chunk = &out[from..(from + CHUNK).min(out.len())];
        let write = MemAttrs::DEFAULT
            .with_requester(attrs.requester)
            .with_privileged(true);
        space.write_bytes(at(16), chunk, write)?;
        space.write(at(8), Width::U64, chunk.len() as u64, write)
    }
}

/// The NUL-terminated string at `p`, at most [`printf::MAX_STRING`] bytes.
fn read_cstr(space: &AddressSpace, p: u64) -> Vec<u8> {
    let mut out = Vec::new();
    while out.len() < printf::MAX_STRING {
        let Ok(b) = space.read(p.wrapping_add(out.len() as u64), Width::U8, MemAttrs::DEBUG)
        else {
            break;
        };
        if b == 0 {
            break;
        }
        out.push(b as u8);
    }
    out
}

impl MemOps for Rom {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // No read has a side effect, so a debug read needs no care.
        let end = offset
            .checked_add(dst.len() as u64)
            .ok_or(BusError::BadAccess)?;
        if end > ROM_SIZE {
            return Err(BusError::BadAccess);
        }
        let loaded = u32::from(self.status.lock().loaded);
        for (k, byte) in dst.iter_mut().enumerate() {
            let at = offset + k as u64;
            *byte = if (STATUS_OFFSET..STATUS_OFFSET + 4).contains(&at) {
                loaded.to_le_bytes()[(at - STATUS_OFFSET) as usize]
            } else {
                self.code.get(at as usize).copied().unwrap_or(0)
            };
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        // The service register takes the frame of a `printf` call. A
        // debugger's store there would print; refused, like every other
        // write to a mask ROM.
        if offset == SVC_OFFSET
            && !attrs.debug
            && let Ok(bytes) = <[u8; 8]>::try_from(src)
        {
            return self.printf(u64::from_le_bytes(bytes), attrs);
        }
        Err(BusError::BadAccess)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// Where the load writes, learned at bind.
#[derive(Debug, Default)]
struct Binding {
    space: Option<Arc<AddressSpace>>,
    requester: RequesterId,
}

/// The K210 boot ROM.
#[derive(Debug)]
pub struct Boot {
    rom: Arc<Rom>,
    region: RegionRef,
    bus: Arc<SpiBus>,
    cs: ChipSelect,
    app: Arc<[u8]>,
    binding: Mutex<Binding>,
}

impl Boot {
    /// Validate `props` and build the device.
    ///
    /// * `bus` — the SPI bus the boot flash is on (default `"spi3"`);
    /// * `cs` — its chip select there (default 0);
    /// * `image` — optional media: an application to load directly instead
    ///   of reading the flash.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property or a bad value.
    pub fn new(props: &Props) -> Result<Boot> {
        let mut r = props.reader();
        let bus_name = r.or("bus", String::from("spi3"))?;
        let cs = r.or_range("cs", 0u64, 0..=3)?;
        let app: Arc<[u8]> = match r.optional_media("image")? {
            Some(media) => media.to_bytes(),
            None => Arc::from(Vec::new()),
        };
        r.finish()?;
        if app.len() as u64 > LOAD_LIMIT {
            return Err(Error::Property(format!(
                "the image is {} bytes; the K210 has {LOAD_LIMIT} bytes of SRAM to load it into",
                app.len()
            )));
        }
        let bus = buses::attach(props, &bus_name)?;
        let mut code = vec![0u8; CODE_BYTES];
        let mut place = |at: u64, words: &[u32]| {
            for (n, word) in words.iter().enumerate() {
                let at = at as usize + 4 * n;
                code[at..at + 4].copy_from_slice(&word.to_le_bytes());
            }
        };
        place(0, &rom_words());
        place(PRINTF_OFFSET, &printf_words());
        place(
            PRINTK_OFFSET,
            &[jal(0, PRINTF_OFFSET as i32 - PRINTK_OFFSET as i32)],
        );
        let rom = Arc::new(Rom {
            code,
            status: Mutex::with_rank(LockRank::DEVICE, Status::default()),
            space: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region = Arc::new(Region::io(
            "rom",
            ROM_SIZE,
            Arc::clone(&rom) as Arc<dyn MemOps>,
        ));
        Ok(Boot {
            rom,
            region,
            bus,
            cs: ChipSelect(cs as u8),
            app,
            binding: Mutex::with_rank(LockRank::DEVICE, Binding::default()),
        })
    }

    /// Whether the last reset loaded an image.
    #[must_use]
    pub fn loaded(&self) -> bool {
        self.rom.status.lock().loaded
    }

    /// Why the last reset did not load an image, if it did not.
    #[must_use]
    pub fn last_error(&self) -> Option<String> {
        self.rom.status.lock().error.clone()
    }

    /// How many times the load has run.
    #[must_use]
    pub fn loads(&self) -> u64 {
        self.rom.status.lock().loads
    }

    /// Read `len` bytes of the flash from `addr`, with the `03h` command.
    fn read_flash(&self, addr: u32, len: usize) -> Vec<u8> {
        self.bus.select(Some(self.cs));
        for byte in [READ, addr >> 16, addr >> 8, addr] {
            self.bus.transfer(byte & 0xff);
        }
        let out = (0..len).map(|_| self.bus.transfer(0) as u8).collect();
        self.bus.select(None);
        out
    }

    /// The application the flash holds, checked as the ROM checks it.
    fn image_from_flash(&self) -> core::result::Result<Vec<u8>, String> {
        let header = self.read_flash(0, HEADER);
        let len = u32::from_le_bytes([header[1], header[2], header[3], header[4]]);
        match header[0] {
            0 => {}
            1 => {
                return Err(String::from(
                    "the flash image is AES-encrypted, and the key is in OTP, which this \
                     model does not hold",
                ));
            }
            flag => {
                return Err(format!(
                    "no image in flash: the first byte is {flag:#04x}, not an AES flag of 0 \
                     or 1"
                ));
            }
        }
        if u64::from(len) > LOAD_LIMIT {
            return Err(format!(
                "the flash header says the image is {len} bytes, more than the \
                 {LOAD_LIMIT} bytes of SRAM"
            ));
        }
        let whole = self.read_flash(0, HEADER + len as usize + 32);
        let (signed, digest) = whole.split_at(HEADER + len as usize);
        if digest::sha256(signed) != digest {
            return Err(String::from(
                "the flash image's SHA-256 does not match its contents",
            ));
        }
        Ok(signed[HEADER..].to_vec())
    }

    /// Run the ROM's load.
    fn load_image(&self) {
        let (space, requester) = {
            let b = self.binding.lock();
            (b.space.clone(), b.requester)
        };
        let Some(space) = space else {
            return;
        };
        let image = if self.app.is_empty() {
            self.image_from_flash()
        } else {
            Ok(self.app.to_vec())
        };
        let result = image.and_then(|image| {
            let attrs = MemAttrs::DEFAULT
                .with_requester(requester)
                .with_privileged(true);
            space
                .write_bytes(LOAD_ADDR, &image, attrs)
                .map_err(|e| format!("cannot write the image at {LOAD_ADDR:#x}: {e}"))
        });
        let mut status = self.rom.status.lock();
        status.loads += 1;
        status.loaded = result.is_ok();
        status.error = result.err();
    }
}

impl Device for Boot {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the load is at reset, after SRAM has been cleared
        // and the flash has come back up (both are declared before this).
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.load_image();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_bool(self.rom.status.lock().loaded)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.rom.status.lock().loaded = r.read_bool()?;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "rom").then(|| Arc::clone(&self.region))
    }
}

impl Instance for Boot {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: ctx.path().to_string(),
            message: String::from("the boot ROM needs the space it loads into (`space = mem`)"),
        })?;
        *self.rom.space.lock() = Some(Arc::downgrade(space));
        let mut binding = self.binding.lock();
        binding.space = Some(Arc::clone(space));
        binding.requester = ctx.requester();
        Ok(())
    }
}

/// The `k210.boot` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 boot ROM, behaviourally: loads the kflash-format image from SPI \
              flash into SRAM at reset, starts both harts there, and exports printf",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus the boot flash is on (default `spi3`)",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "the flash's chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "an application to load directly instead of reading the flash",
        },
    ],
    construct: |props| Ok(Box::new(Boot::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Boot::new(props)?)))
}

/// What the validator should know about `k210.boot`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    use crate::machine::validate::PropSchema;
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("rom")
            .prop(PropSchema::new("bus", ValueKind::Str))
            .prop(PropSchema::new("cs", ValueKind::Uint).range(0, 3))
            .prop(PropSchema::new("image", ValueKind::Media)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::RamStore;
    use crate::core::value::Width;

    /// A flash on cs 0 of `bus` answering `03h` reads out of `contents`.
    #[derive(Debug)]
    struct Nor {
        contents: Vec<u8>,
        state: Mutex<(u32, u32)>,
    }

    impl crate::bus::spi::SpiSlave for Nor {
        fn format(&self) -> crate::bus::spi::Format {
            crate::bus::spi::Format::DEFAULT
        }
        fn select(&self, selected: bool) {
            if selected {
                *self.state.lock() = (0, 0);
            }
        }
        fn transfer(&self, mosi: u32) -> u32 {
            let mut st = self.state.lock();
            let (count, addr) = *st;
            let out = if count >= 4 {
                self.contents.get(addr as usize).copied().unwrap_or(0xff)
            } else {
                0xff
            };
            *st = match count {
                0 => (1, 0),
                1..=3 => (count + 1, (addr << 8) | (mosi & 0xff)),
                _ => (count + 1, addr + 1),
            };
            u32::from(out)
        }
    }

    fn board(flash: Vec<u8>, app: &[u8]) -> (Boot, Arc<AddressSpace>, Arc<RamStore>) {
        let props = Props::new();
        let mut boot = Boot::new(&props).unwrap();
        boot.app = Arc::from(app.to_vec());
        boot.bus
            .attach(
                ChipSelect(0),
                Arc::new(Nor {
                    contents: flash,
                    state: Mutex::with_rank(LockRank::DEVICE, (0, 0)),
                }),
            )
            .unwrap();
        let space = Arc::new(AddressSpace::new("mem", 64));
        let ram = Arc::new(RamStore::new(LOAD_LIMIT));
        space
            .topology()
            .map(Region::ram("sram", Arc::clone(&ram)), LOAD_ADDR)
            .unwrap();
        boot.binding.lock().space = Some(Arc::clone(&space));
        (boot, space, ram)
    }

    /// What `kflash.py` writes at flash address 0.
    fn kflash(app: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8];
        out.extend_from_slice(&(app.len() as u32).to_le_bytes());
        out.extend_from_slice(app);
        let digest = digest::sha256(&out);
        out.extend_from_slice(&digest);
        out
    }

    fn peek(space: &AddressSpace, addr: u64) -> u32 {
        space.read(addr, Width::U32, MemAttrs::DEBUG).unwrap() as u32
    }

    #[test]
    fn a_kflash_image_is_checked_and_copied_to_sram() {
        let app = [0x6f, 0x00, 0x00, 0x00, 0xaa, 0xbb];
        let (boot, space, _) = board(kflash(&app), &[]);
        boot.reset(ResetKind::Cold);
        assert!(boot.loaded(), "{:?}", boot.last_error());
        assert_eq!(peek(&space, LOAD_ADDR), 0x6f);
        assert_eq!(
            space.read(LOAD_ADDR + 4, Width::U16, MemAttrs::DEBUG).unwrap(),
            0xbbaa
        );
        let mut status = [0u8; 4];
        boot.rom
            .read(STATUS_OFFSET, &mut status, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u32::from_le_bytes(status), 1);
    }

    #[test]
    fn a_corrupt_digest_an_encrypted_image_and_a_blank_flash_do_not_boot() {
        let mut bad = kflash(&[1, 2, 3, 4]);
        bad[6] ^= 1;
        let mut encrypted = kflash(&[1, 2, 3, 4]);
        encrypted[0] = 1;
        for (flash, why) in [
            (bad, "SHA-256"),
            (encrypted, "AES"),
            (vec![0xff; 64], "no image"),
        ] {
            let (boot, _, _) = board(flash, &[]);
            boot.reset(ResetKind::Cold);
            assert!(!boot.loaded());
            let e = boot.last_error().unwrap();
            assert!(e.contains(why), "{e}");
        }
    }

    #[test]
    fn an_application_image_skips_the_flash() {
        let (boot, space, _) = board(vec![0xff; 16], &[0x13, 0, 0, 0]);
        boot.reset(ResetKind::Cold);
        assert!(boot.loaded());
        assert_eq!(peek(&space, LOAD_ADDR), 0x13);
        assert_eq!(boot.loads(), 1);
    }

    #[cfg(feature = "cpu-riscv")]
    #[test]
    fn the_rom_program_disassembles_as_documented() {
        use crate::cpu::riscv::disasm;
        use crate::cpu::riscv::isa::Xlen;

        let listing = |base: u64, words: &[u32]| -> Vec<String> {
            (0..words.len())
                .map(|n| disasm::format_word(words[n], base + 4 * n as u64, Xlen::Rv64))
                .collect()
        };
        let want = [
            "csrrs a0, mhartid, zero",
            "auipc t0, 0x0",
            "lwu t1, 0xfc(t0)",
            "beq t1, zero, 0x8800004c",
            "bne a0, zero, 0x88000030",
            "lui t2, 0x38000000",
            "addi t1, zero, 1",
            "sw t1, 8(t2)",
            "sw t1, 0xc(t2)",
            "lui t1, 0x1000",
            "addi t1, t1, -0x2c8",
            "sw t1, 0x18(t2)",
            "lui sp, 0x40300000",
            "slli sp, sp, 1",
            "slli t3, a0, 15",
            "sub sp, sp, t3",
            "addi t2, zero, 1",
            "slli t2, t2, 31",
            "jalr zero, 0(t2)",
            "wfi",
            "jal zero, 0x8800004c",
        ];
        assert_eq!(listing(0x8800_0000, &rom_words()), want);
        let want = [
            "addi sp, sp, -0x150",
            "sd a0, 0x110(sp)",
            "sd a1, 0x118(sp)",
            "sd a2, 0x120(sp)",
            "sd a3, 0x128(sp)",
            "sd a4, 0x130(sp)",
            "sd a5, 0x138(sp)",
            "sd a6, 0x140(sp)",
            "sd a7, 0x148(sp)",
            "auipc t0, 0x0",
            "addi t0, t0, -0x3c",
            "lui t2, 0x38000000",
            "sd zero, 0(sp)",
            "sd sp, 0(t0)",
            "ld t1, 8(sp)",
            "beq t1, zero, 0x8800148c",
            "addi t3, sp, 0x10",
            "add t1, t1, t3",
            "lw a1, 0(t2)",
            "blt a1, zero, 0x88001460",
            "lbu a1, 0(t3)",
            "sw a1, 0(t2)",
            "addi t3, t3, 1",
            "bne t3, t1, 0x88001460",
            "ld a1, 0(sp)",
            "ld t1, 8(sp)",
            "add a1, a1, t1",
            "sd a1, 0(sp)",
            "jal zero, 0x8800144c",
            "ld a0, 0(sp)",
            "addi sp, sp, 0x150",
            "jalr zero, 0(ra)",
        ];
        assert_eq!(listing(0x8800_1418, &printf_words()), want);
        let printk = [jal(0, PRINTF_OFFSET as i32 - PRINTK_OFFSET as i32)];
        assert_eq!(listing(0x8800_16b0, &printk), ["jal zero, 0x88001418"]);
    }

    #[test]
    fn writes_are_refused_and_reads_have_no_side_effects() {
        let (boot, _, _) = board(kflash(&[0; 4]), &[]);
        assert_eq!(
            boot.rom.write(0, &[0; 4], MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        let mut w = [0u8; 4];
        boot.rom.read(0, &mut w, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(w), rom_words()[0]);
        assert_eq!(boot.loads(), 0);
    }

    #[test]
    fn the_status_round_trips_through_a_snapshot() {
        let (saved, _, _) = board(kflash(&[0; 4]), &[]);
        saved.reset(ResetKind::Cold);
        let (restored, _, _) = board(vec![], &[]);
        assert!(!restored.loaded());
        super::super::round_trip(&saved, &restored);
        assert!(restored.loaded());
    }
}
