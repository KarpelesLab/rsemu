//! The BCM2835 clock manager, as a password-guarded register file with the
//! BUSY handshake.
//!
//! Every clock generator on the chip is a control/divisor register pair in
//! this block (bus `0x7E101000`): Peripherals §6.3 documents the three
//! general-purpose clocks, `CM_GP0CTL`/`CM_GP0DIV` at `0x70`/`0x74` through
//! `CM_GP2CTL`/`CM_GP2DIV` at `0x80`/`0x84`, and the errata adds the PCM pair
//! at `0x98`/`0x9c` with the same layout. Every write carries the password
//! `0x5a` in bits 31–24 (Table 6-34, Table 6-35), and the password field reads
//! as zero.
//!
//! # What is modelled
//!
//! No clock here drives anything: a peripheral's rate is its own clock domain
//! in the machine file. What a driver *waits for* is modelled, because a driver
//! that waits forever is the failure mode of a plain storage stand-in:
//!
//! * a write **without** the password is ignored, as the hardware ignores it;
//! * in every control register — the even-word slots from `0x70` up, the
//!   layout the documented pairs share — `BUSY` (bit 7) follows `ENAB`
//!   (bit 4) **at once**, and `KILL` (bit 5) stops the generator, clearing
//!   `BUSY` and `ENAB`. The real generator finishes its cycle first; the
//!   model's zero latency is the limit of that and lets a polling loop end on
//!   its first read;
//! * everything else in the 8 KiB block — the PLL and analogue registers from
//!   `0x1000` included, which the kernel's device tree gives the block and its
//!   clock driver reads — reads back what was written, without the password:
//!   enough for the PLL and divider set-up the firmware owns.
//!
//! * the PLL lock status word at `0x114` reports every PLL locked (see
//!   the note on `LOCK` for where that offset comes from: a black-box trace,
//!   since Broadcom's document omits the PLLs).
//!
//! * the VPU clock generator at `0x08`/`0x0c` comes out of reset running, as
//!   the firmware leaves it for the ARM, so a kernel that derives a
//!   peripheral's rate from it computes one (see `as_firmware_leaves_it`).
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals*, §6.3 and Tables 6-34 and 6-35; the
//! eLinux BCM2835 datasheet errata for the PCM clock pair. No driver, firmware
//! or emulator source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.cm";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x2000;

/// The clock manager password, bits 31–24 of every write.
pub const PASSWORD: u32 = 0x5a00_0000;

/// The first control register: `CM_GP0CTL`.
const FIRST_CTL: u64 = 0x70;

/// `CM_xxCTL.ENAB`.
const ENAB: u32 = 1 << 4;
/// `CM_xxCTL.KILL`.
const KILL: u32 = 1 << 5;
/// `CM_xxCTL.BUSY`.
const BUSY: u32 = 1 << 7;

const WORDS: usize = (REGISTER_WINDOW_LEN / 4) as usize;

/// Where the clock generators end and the PLL and analogue (`A2W`)
/// registers start. Above it is plain storage.
const LAST_CTL: u64 = 0x1000;

/// Whether `offset` is a clock generator's control register.
fn is_ctl(offset: u64) -> bool {
    (FIRST_CTL..LAST_CTL).contains(&offset) && offset.is_multiple_of(8)
}

/// The PLL lock status word: the one register a clock driver polls after
/// programming a PLL, waiting for its lock bit. Broadcom does not document
/// it; the offset is what a running Linux kernel was seen polling (millions
/// of reads of this one word, black-box), and the five bits are reported set
/// so every PLL reads as locked the moment it is programmed — the zero-latency
/// limit of a real lock, as `BUSY` is above.
const LOCK: u64 = 0x114;

/// What the lock status word reports: every PLL locked.
const LOCKED: u32 = 0x0000_1f00;

/// The VPU (core) clock generator's control and divisor registers.
///
/// Not in Broadcom's document either. Identified black-box: the kernel's
/// clock driver reads this control word when it registers the clock it then
/// asks the firmware the core clock's maximum rate for, and the SD host's
/// driver divides by the rate it computes from it.
const VPU_CTL: u64 = 0x08;
const VPU_DIV: u64 = 0x0c;

/// `CM_xxCTL.SRC = 1`: the oscillator (Table 6-34's source list).
const SRC_OSCILLATOR: u32 = 1;

/// `CM_xxDIV.DIVI = 1` (Table 6-35: the integer part in bits 23:12).
const DIVI_ONE: u32 = 1 << 12;

/// The block as the VideoCore firmware hands it to the ARM.
///
/// The firmware has the VPU clock running before the ARM leaves reset, and a
/// kernel computes its peripherals' rates from it — the SD host divides by
/// it. On the board it runs off PLLC at the firmware's core rate; the PLL
/// registers are undocumented, so here the generator is left running off
/// the documented oscillator source, undivided: 19.2 MHz rather than 250 MHz.
/// No model times anything by it; what matters is that a driver computes a
/// rate rather than dividing by zero.
fn as_firmware_leaves_it() -> Vec<u32> {
    let mut words = vec![0; WORDS];
    words[(VPU_CTL / 4) as usize] = SRC_OSCILLATOR | ENAB | BUSY;
    words[(VPU_DIV / 4) as usize] = DIVI_ONE;
    words
}

struct Regs {
    words: Mutex<Vec<u32>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Regs")
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        // No side effects, so a debugger's read is the guest's.
        let mut v = self.words.lock()[(offset / 4) as usize % WORDS];
        if offset & !3 == LOCK {
            v |= LOCKED;
        }
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        if v & 0xff00_0000 != PASSWORD {
            return Ok(());
        }
        let offset = offset & !3;
        let mut v = v & 0x00ff_ffff;
        if is_ctl(offset) {
            v &= !BUSY;
            if v & KILL != 0 {
                v &= !ENAB;
            } else if v & ENAB != 0 {
                v |= BUSY;
            }
        }
        self.words.lock()[(offset / 4) as usize % WORDS] = v;
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The clock manager.
#[derive(Debug)]
pub struct Cm {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl Cm {
    /// Build the block. It takes no properties.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<Cm> {
        props.reader().finish()?;
        let regs = Arc::new(Regs {
            words: Mutex::with_rank(LockRank::DEVICE, as_firmware_leaves_it()),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Ok(Cm { regs, region })
    }
}

/// The `bcm2835.cm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 clock manager: password-guarded clock control/divisor registers with the BUSY handshake",
    properties: &[],
    construct: |props| Ok(Box::new(Cm::new(props)?)),
};

impl Device for Cm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.words.lock() = as_firmware_leaves_it();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // Sparse: most of the block is never written.
        let words = self.regs.words.lock().clone();
        let used: Vec<(usize, u32)> = words
            .iter()
            .enumerate()
            .filter(|(_, v)| **v != 0)
            .map(|(i, v)| (i, *v))
            .collect();
        w.write_u32(used.len() as u32)?;
        for (i, v) in used {
            w.write_u16(i as u16)?;
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut words = vec![0u32; WORDS];
        let n = r.read_u32()?;
        for _ in 0..n {
            let i = r.read_u16()? as usize;
            let v = r.read_u32()?;
            let slot = words.get_mut(i).ok_or_else(|| Error::Config {
                at: String::from(CLASS_NAME),
                message: alloc::format!("a snapshot names register word {i}, past the block"),
            })?;
            *slot = v;
        }
        *self.regs.words.lock() = words;
        Ok(())
    }
}

impl Instance for Cm {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Cm::new(props)?)))
}

/// What the validator should know about `bcm2835.cm`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    crate::machine::validate::ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(c: &Cm, off: u64, v: u32) {
        c.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(c: &Cm, off: u64) -> u32 {
        let mut b = [0u8; 4];
        c.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn a_write_without_the_password_is_ignored_and_the_password_reads_zero() {
        let c = Cm::new(&Props::new()).unwrap();
        w(&c, 0x74, 0x0001_2000);
        assert_eq!(r(&c, 0x74), 0);
        w(&c, 0x74, PASSWORD | 0x0001_2000);
        assert_eq!(r(&c, 0x74), 0x0001_2000);
    }

    #[test]
    fn busy_follows_enab_and_kill_stops_the_generator() {
        let c = Cm::new(&Props::new()).unwrap();
        w(&c, 0x70, PASSWORD | ENAB | 1);
        assert_eq!(r(&c, 0x70), ENAB | BUSY | 1);
        w(&c, 0x70, PASSWORD | 1);
        assert_eq!(r(&c, 0x70) & BUSY, 0, "disabled: BUSY falls");
        w(&c, 0x98, PASSWORD | ENAB | 6);
        assert_ne!(r(&c, 0x98) & BUSY, 0, "the PCM pair has the same layout");
        w(&c, 0x98, PASSWORD | ENAB | KILL | 6);
        assert_eq!(r(&c, 0x98) & (BUSY | ENAB), 0);
        // A divisor register never grows a BUSY bit.
        w(&c, 0x74, PASSWORD | BUSY | ENAB);
        assert_eq!(r(&c, 0x74), BUSY | ENAB);
    }

    #[test]
    fn every_pll_reads_locked_and_the_a2w_block_is_storage() {
        let c = Cm::new(&Props::new()).unwrap();
        assert_eq!(r(&c, LOCK) & LOCKED, LOCKED);
        w(&c, 0x1104, PASSWORD | 0x21034);
        assert_eq!(r(&c, 0x1104), 0x21034);
        // An A2W word at a control-register-shaped offset is not one.
        w(&c, 0x1100, PASSWORD | ENAB);
        assert_eq!(r(&c, 0x1100), ENAB);
    }

    #[test]
    fn the_vpu_clock_comes_out_of_reset_running_off_the_oscillator() {
        let c = Cm::new(&Props::new()).unwrap();
        assert_eq!(r(&c, VPU_CTL), SRC_OSCILLATOR | ENAB | BUSY);
        assert_eq!(r(&c, VPU_DIV) >> 12, 1, "DIVI = 1");
        w(&c, VPU_CTL, PASSWORD);
        c.reset(ResetKind::Cold);
        assert_eq!(r(&c, VPU_CTL), SRC_OSCILLATOR | ENAB | BUSY, "and again");
    }

    #[test]
    fn a_debug_write_is_refused() {
        let c = Cm::new(&Props::new()).unwrap();
        let attrs = MemAttrs {
            debug: true,
            ..MemAttrs::DEFAULT
        };
        assert!(
            c.regs
                .write(0x70, &(PASSWORD | ENAB).to_le_bytes(), attrs)
                .is_err()
        );
    }

    #[test]
    fn state_round_trips() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let save = |d: &Cm| {
            let mut shape = MachineShape::new();
            shape.add_device("cm", CLASS_NAME).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut ch = wr.chunk("cm", CLASS_NAME, STATE_VERSION).unwrap();
                d.save(&mut ch).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let c = Cm::new(&Props::new()).unwrap();
        w(&c, 0x70, PASSWORD | ENAB | 5);
        w(&c, 0x104, PASSWORD | 0x1234);
        let bytes = save(&c);
        let other = Cm::new(&Props::new()).unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("cm", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&other), bytes);
        assert_eq!(r(&other, 0x104), 0x1234);
    }
}
