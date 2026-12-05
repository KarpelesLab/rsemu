//! The K210 one-time-programmable fuse block (`k210.otp`, `OTP_BASE_ADDR`
//! 0x50420000).
//!
//! 128 Kbit of fuses (16 KiB), read through a small address/data protocol.
//! The current SDK has no OTP driver; the register layout and the protocol
//! come from the **first releases** of the Kendryte standalone SDK, which
//! carried `lib/drivers/include/otp.h` (`otp_t`, 48 word registers) and
//! `lib/drivers/otp.c` until they were dropped in September 2018 (both
//! Copyright 2018 Canaan Inc., Apache-2.0). The datasheet says only that the
//! OTP exists and holds the chip's fused data.
//!
//! # What is modelled
//!
//! * **The controller read** (`otp_read_data`): `otp_mode` = 0 and
//!   `otp_ceb` = 0 select it; `otp_adr_in_flag` then reads 1, a write of
//!   `otp_apb_adr` (a *bit* address, the byte address times eight) latches
//!   the fuse byte there into `otp_data` and raises `otp_data_rdy`. A read
//!   inside the AES key area (`0x3ff0..0x4000`) is refused with
//!   `otp_wrg_adr_flag` `[?]` — the key is only for the AES block, and the
//!   SDK's read helper never reaches it.
//! * **The CPU-driven read** (`otp_soft_read`): with `otp_ceb_cpu` = 0,
//!   `otp_dat_cpu` reads the fuse byte at bit address `otp_adr_cpu`.
//! * **The protection flags**: `block_flag_low/high` and
//!   `reg_flag_low/high` are decoded from the fuse bytes at
//!   `OTP_BLOCK_CTL_ADDR` (0x3fd0) and `OTP_WIRED_REG_ADDR` (0x3fe0), one
//!   flag per two-bit pair, set when both bits are (what
//!   `otp_data_block_protect_set` programs) `[?]`.
//! * **The key compare** (`otp_key_compare`): four writes of
//!   `otp_cmp_key`, big-endian words of the candidate, then
//!   `key_cmp_result` reads 2 on a match with the fused key at 0x3ff0, 1 on
//!   a mismatch, and 3 if `AES_VERIFY_DISABLE` is fused.
//!
//! # What firmware finds
//!
//! The fuse array is blank (all zero) except for a **serial number**: the
//! `serial` property, written big-endian into the first eight bytes of
//! `SYSTEM_DATA_BLOCK1` (`OTP_SYSTEM_DATA_ADDR`, 0x3ad0) `[?]`. Where Canaan
//! actually fuses a chip's identity is not public; this is a fixed,
//! documented place for a board file to put one. `serial` defaults to 0,
//! which leaves the array blank.
//!
//! # What is not
//!
//! **Programming.** A write through the controller (`otp_mode` = 1,
//! `dat_in_finish`) is answered with `data_acp_flag` = 1, which
//! `otp_write_byte` reports as `OTP_ERROR_WRITE`; the bit-banged
//! `otp_soft_write` changes nothing. A fuse array that survives a power
//! cycle would need a host file (`dev-medium`, outside `dev-k210`), and an
//! emulator that burns fuses into a RAM copy that resets would be worse
//! than one that says no. The test modes (`otp_mode` = 2: blank check,
//! BISR, TESTDEC, WRTEST) are not modelled: their completion flags stay 0
//! and the SDK's helpers time out. `gb_otp_en` (the fused key's path to the
//! AES block), `otp_thershold` and the power-mode registers are storage.
//!
//! Every register reads without side effects, so a debug read is free.
//!
//! Sources: Kendryte standalone SDK (Copyright 2018 Canaan Inc.,
//! Apache-2.0), `otp.h` and `otp.c` as of commit 2772ff0's parent, and
//! `platform.h` for the address; the K210 datasheet for the size. None of
//! the SDK's code is reproduced.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "k210.otp";
const STATE_VERSION: u32 = 1;

const BLOCK_BYTES: u64 = 0x100;

/// The fuse array: 128 Kbit.
const FUSE_BYTES: usize = 0x4000;
/// Where the serial number goes (`OTP_SYSTEM_DATA_ADDR`).
const SERIAL_ADDR: usize = 0x3ad0;
/// `OTP_BLOCK_CTL_ADDR`.
const BLOCK_CTL_ADDR: usize = 0x3fd0;
/// `OTP_WIRED_REG_ADDR`.
const WIRED_REG_ADDR: usize = 0x3fe0;
/// `OTP_AES_KEY_ADDR`.
const AES_KEY_ADDR: usize = 0x3ff0;
/// `AES_VERIFY_DISABLE` in the wired-function flags.
const AES_VERIFY_DISABLE: u32 = 3;

/// The registers, by word index in `otp_t`.
mod reg {
    pub(super) const CEB: usize = 0;
    pub(super) const MODE: usize = 2;
    pub(super) const DAT_IN_FINISH: usize = 4;
    pub(super) const DATA: usize = 9;
    pub(super) const APB_ADR: usize = 12;
    pub(super) const DATA_ACP_FLAG: usize = 14;
    pub(super) const ADR_IN_FLAG: usize = 15;
    pub(super) const KEY_CMP_RESULT: usize = 19;
    pub(super) const CMP_KEY: usize = 20;
    pub(super) const CMP_RESULT_RDY: usize = 21;
    pub(super) const WRG_ADR_FLAG: usize = 24;
    pub(super) const STATUS: usize = 26;
    pub(super) const ADR_CPU: usize = 41;
    pub(super) const DAT_CPU: usize = 42;
    pub(super) const CEB_CPU: usize = 40;
    pub(super) const DATA_RDY: usize = 43;
    pub(super) const BLOCK_FLAG_HIGH: usize = 44;
    pub(super) const BLOCK_FLAG_LOW: usize = 45;
    pub(super) const REG_FLAG_HIGH: usize = 46;
    pub(super) const REG_FLAG_LOW: usize = 47;
    pub(super) const COUNT: usize = 48;
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// What each register was last written, where it is storage.
    regs: [u32; reg::COUNT],
    /// `otp_data`, latched by the last read.
    data: u8,
    data_rdy: bool,
    wrong_address: bool,
    /// `data_acp_flag`: 0 idle, 1 refused.
    acp: u32,
    /// The candidate key and how many words of it have arrived.
    cmp_key: [u32; 4],
    cmp_words: u8,
    key_cmp_result: u32,
}

impl State {
    fn power_on() -> State {
        let mut regs = [0u32; reg::COUNT];
        regs[reg::CEB] = 1;
        regs[reg::CEB_CPU] = 1;
        State {
            regs,
            data: 0,
            data_rdy: false,
            wrong_address: false,
            acp: 0,
            cmp_key: [0; 4],
            cmp_words: 0,
            key_cmp_result: 0,
        }
    }
}

#[derive(Debug)]
struct Registers {
    fuses: Box<[u8]>,
    state: Mutex<State>,
}

impl Registers {
    fn fuse(&self, bit_addr: u32) -> u8 {
        self.fuses
            .get((bit_addr / 8) as usize)
            .copied()
            .unwrap_or(0)
    }

    /// One flag per two-bit pair of the sixteen bytes at `at`, both set.
    fn pair_flags(&self, at: usize) -> u64 {
        let mut flags = 0u64;
        for n in 0..64 {
            let byte = self.fuses[at + n / 4];
            if (byte >> ((n % 4) * 2)) & 3 == 3 {
                flags |= 1 << n;
            }
        }
        flags
    }

    fn read_reg(&self, index: usize) -> u32 {
        let s = self.state.lock();
        match index {
            reg::DATA => u32::from(s.data),
            reg::DATA_RDY => u32::from(s.data_rdy),
            reg::ADR_IN_FLAG => u32::from(s.regs[reg::CEB] & 1 == 0),
            reg::WRG_ADR_FLAG => u32::from(s.wrong_address),
            reg::DATA_ACP_FLAG => s.acp,
            reg::KEY_CMP_RESULT => s.key_cmp_result,
            reg::CMP_RESULT_RDY => u32::from(s.key_cmp_result != 0),
            // Never busy, never in bypass or test.
            reg::STATUS => 0,
            reg::DAT_CPU => {
                if s.regs[reg::CEB_CPU] & 1 == 0 {
                    u32::from(self.fuse(s.regs[reg::ADR_CPU]))
                } else {
                    0
                }
            }
            reg::BLOCK_FLAG_LOW => self.pair_flags(BLOCK_CTL_ADDR) as u32,
            reg::BLOCK_FLAG_HIGH => (self.pair_flags(BLOCK_CTL_ADDR) >> 32) as u32,
            reg::REG_FLAG_LOW => self.pair_flags(WIRED_REG_ADDR) as u32,
            reg::REG_FLAG_HIGH => (self.pair_flags(WIRED_REG_ADDR) >> 32) as u32,
            _ => s.regs[index],
        }
    }

    fn write_reg(&self, index: usize, value: u32) {
        let mut s = self.state.lock();
        s.regs[index] = value;
        match index {
            reg::CEB => s.data_rdy = false,
            reg::APB_ADR if s.regs[reg::MODE] == 0 && s.regs[reg::CEB] & 1 == 0 => {
                let byte = (value / 8) as usize;
                if byte >= AES_KEY_ADDR {
                    s.wrong_address = true;
                    s.data = 0;
                } else {
                    s.data = self.fuses[byte];
                }
                s.data_rdy = true;
            }
            // Programming is refused: `data_acp_flag` = 1 is a write error.
            reg::DAT_IN_FINISH if s.regs[reg::MODE] == 1 && value & 1 != 0 => s.acp = 1,
            reg::DATA_ACP_FLAG => s.acp = value,
            reg::WRG_ADR_FLAG => s.wrong_address = value & 1 != 0,
            reg::KEY_CMP_RESULT => {
                s.key_cmp_result = value & 3;
                s.cmp_words = 0;
            }
            reg::CMP_KEY => {
                let n = usize::from(s.cmp_words);
                if n < 4 {
                    s.cmp_key[n] = value;
                    s.cmp_words += 1;
                }
                if s.cmp_words == 4 {
                    s.cmp_words = 0;
                    let disabled = self.pair_flags(WIRED_REG_ADDR) & (1 << AES_VERIFY_DISABLE) != 0;
                    let mut given = [0u8; 16];
                    for (k, word) in s.cmp_key.iter().enumerate() {
                        given[4 * k..4 * k + 4].copy_from_slice(&word.to_be_bytes());
                    }
                    s.key_cmp_result = if disabled {
                        3
                    } else if given[..] == self.fuses[AES_KEY_ADDR..] {
                        2
                    } else {
                        1
                    };
                }
            }
            _ => {}
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // No read has a side effect: a debug read needs no care.
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let index = (offset / 4) as usize;
        let value = if index < reg::COUNT {
            self.read_reg(index)
        } else {
            0
        };
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || offset & 3 != 0 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let index = (offset / 4) as usize;
        if index < reg::COUNT {
            self.write_reg(index, u32::from_le_bytes([src[0], src[1], src[2], src[3]]));
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The K210 OTP block.
#[derive(Debug)]
pub struct Otp {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Otp {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on an unknown or malformed property.
    pub fn new(props: &Props) -> Result<Otp> {
        let mut r = props.reader();
        let serial: u64 = r.or("serial", 0u64)?;
        r.finish()?;
        Ok(Otp::with_serial(serial))
    }

    fn with_serial(serial: u64) -> Otp {
        let mut fuses = vec![0u8; FUSE_BYTES].into_boxed_slice();
        fuses[SERIAL_ADDR..SERIAL_ADDR + 8].copy_from_slice(&serial.to_be_bytes());
        let regs = Arc::new(Registers {
            fuses,
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
        });
        let region = Arc::new(Region::io(
            "otp",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Otp { regs, region }
    }
}

impl Device for Otp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::power_on();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // The fuses are configuration (the `serial` property), not state.
        let s = self.regs.state.lock().clone();
        for word in s.regs {
            w.write_u32(word)?;
        }
        w.write_u8(s.data)?;
        w.write_bool(s.data_rdy)?;
        w.write_bool(s.wrong_address)?;
        w.write_u32(s.acp)?;
        for word in s.cmp_key {
            w.write_u32(word)?;
        }
        w.write_u8(s.cmp_words)?;
        w.write_u32(s.key_cmp_result)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::power_on();
        for word in &mut s.regs {
            *word = r.read_u32()?;
        }
        s.data = r.read_u8()?;
        s.data_rdy = r.read_bool()?;
        s.wrong_address = r.read_bool()?;
        s.acp = r.read_u32()?;
        for word in &mut s.cmp_key {
            *word = r.read_u32()?;
        }
        s.cmp_words = r.read_u8()?;
        if s.cmp_words >= 4 {
            return Err(Error::State(alloc::format!(
                "K210 OTP snapshot has {} key-compare words pending of 4",
                s.cmp_words
            )));
        }
        s.key_cmp_result = r.read_u32()? & 3;
        *self.regs.state.lock() = s;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }
}

impl Instance for Otp {}

/// The `k210.otp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 OTP fuse block: a read-only fuse array with a serial number, \
              its read protocols, protection flags and key compare; programming refused",
    properties: &[PropertySpec {
        name: "serial",
        kind: ValueKind::Uint,
        required: false,
        summary: "the 64-bit serial number fused big-endian at 0x3ad0 (default 0: blank)",
    }],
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

/// What the validator should know about `k210.otp`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .prop(PropSchema::new("serial", ValueKind::Uint)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const SERIAL: u64 = 0x4b32_3130_0102_0304;

    fn read(dev: &Otp, index: usize) -> u32 {
        let mut w = [0u8; 4];
        dev.regs
            .read(4 * index as u64, &mut w, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Otp, index: usize, value: u32) {
        dev.regs
            .write(4 * index as u64, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// `otp_read_byte`, register for register.
    fn read_data(dev: &Otp, addr: u32, len: u32) -> core::result::Result<Vec<u8>, ()> {
        write(dev, 22, 0); // otp_cle
        write(dev, reg::MODE, 0);
        write(dev, reg::WRG_ADR_FLAG, 0);
        write(dev, reg::CEB, 0);
        let mut out = Vec::new();
        let mut bit = addr * 8;
        for n in (0..len).rev() {
            assert_eq!(read(dev, reg::ADR_IN_FLAG), 1);
            if n == 0 {
                write(dev, 8, 1); // otp_last_dat
            }
            write(dev, reg::APB_ADR, bit);
            assert_eq!(read(dev, reg::DATA_RDY), 1);
            if read(dev, reg::WRG_ADR_FLAG) == 1 {
                return Err(());
            }
            out.push(read(dev, reg::DATA) as u8);
            bit += 8;
        }
        Ok(out)
    }

    #[test]
    fn the_serial_reads_back_through_the_controller() {
        let props = Props::new().with("serial", SERIAL);
        let dev = Otp::new(&props).unwrap();
        assert_eq!(
            read_data(&dev, SERIAL_ADDR as u32, 8).unwrap(),
            SERIAL.to_be_bytes()
        );
        // The rest of the array is blank.
        assert_eq!(read_data(&dev, 0, 4).unwrap(), [0; 4]);
        // The fused key is not readable.
        assert!(read_data(&dev, AES_KEY_ADDR as u32, 1).is_err());
    }

    #[test]
    fn the_serial_reads_back_through_the_cpu_path() {
        let dev = Otp::with_serial(SERIAL);
        // `otp_soft_read`, which takes a bit address.
        write(&dev, reg::CEB_CPU, 0);
        let mut out = Vec::new();
        for n in 0..8u32 {
            write(&dev, reg::ADR_CPU, (SERIAL_ADDR as u32 + n) * 8);
            write(&dev, 34, 1); // otp_readen_cpu
            out.push(read(&dev, reg::DAT_CPU) as u8);
            write(&dev, 34, 0);
        }
        write(&dev, reg::CEB_CPU, 1);
        assert_eq!(out, SERIAL.to_be_bytes());
    }

    #[test]
    fn programming_is_refused() {
        let dev = Otp::with_serial(0);
        write(&dev, reg::MODE, 1);
        write(&dev, reg::DATA_ACP_FLAG, 0);
        write(&dev, reg::CEB, 0);
        assert_eq!(read(&dev, reg::ADR_IN_FLAG), 1);
        write(&dev, reg::APB_ADR, 0);
        write(&dev, 11, 1); // otp_in_dat
        write(&dev, reg::DAT_IN_FINISH, 1);
        assert_eq!(read(&dev, reg::DATA_ACP_FLAG), 1, "OTP_ERROR_WRITE");
        assert_eq!(read_data(&dev, 0, 1).unwrap(), [0]);
    }

    #[test]
    fn a_blank_array_has_no_protection_and_no_matching_key() {
        let dev = Otp::with_serial(SERIAL);
        for r in [
            reg::BLOCK_FLAG_LOW,
            reg::BLOCK_FLAG_HIGH,
            reg::REG_FLAG_LOW,
            reg::REG_FLAG_HIGH,
        ] {
            assert_eq!(read(&dev, r), 0);
        }
        // `otp_key_compare` of the all-zero key matches a blank key area.
        write(&dev, reg::KEY_CMP_RESULT, 0);
        for _ in 0..4 {
            write(&dev, reg::CMP_KEY, 0);
        }
        assert_eq!(read(&dev, reg::KEY_CMP_RESULT), 2);
        write(&dev, reg::KEY_CMP_RESULT, 0);
        for _ in 0..4 {
            write(&dev, reg::CMP_KEY, 0xdead_beef);
        }
        assert_eq!(read(&dev, reg::KEY_CMP_RESULT), 1);
    }

    #[test]
    fn a_debug_access_changes_nothing_and_state_round_trips() {
        let saved = Otp::with_serial(SERIAL);
        read_data(&saved, SERIAL_ADDR as u32, 3).unwrap();
        write(&saved, reg::CMP_KEY, 7);
        let before = saved.regs.state.lock().clone();
        let mut w = [0u8; 4];
        for offset in (0..BLOCK_BYTES).step_by(4) {
            saved.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            saved.regs.write(0, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(saved.regs.state.lock().clone(), before);

        let restored = Otp::with_serial(SERIAL);
        crate::dev::k210::round_trip(&saved, &restored);
        assert_eq!(restored.regs.state.lock().clone(), before);
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(saved.regs.state.lock().clone(), State::power_on());
    }
}
