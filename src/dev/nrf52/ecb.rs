//! The nRF52 AES ECB block (`nrf.ecb`; nRF52832 PS v1.4 §14, nRF52840 PS
//! v1.7 §6.4).
//!
//! One AES-128 encryption of one block, by EasyDMA: `ECBDATAPTR` points at
//! 48 bytes of RAM — `KEY` (16), `CLEARTEXT` (16), `CIPHERTEXT` (16) — and
//! `TASKS_STARTECB` reads the first two, encrypts, writes the third and
//! generates `ENDECB`. A pointer EasyDMA cannot reach, or `TASKS_STOPECB`,
//! ends it with `ERRORECB` instead. All three fields are in the byte order
//! FIPS-197 writes them, most significant byte first.
//!
//! The encryption takes the PS's "about 7 µs" on the part; here it is done
//! inside the task, and the event is set when the write that started it
//! returns. AES itself is `purecrypto`'s.
//!
//! Sources: the PS sections above; offsets from `nrf52840.svd` (nrfx v4.7.1,
//! BSD-3-Clause, © Nordic Semiconductor ASA); FIPS-197 for AES. No emulator
//! source of any licence was consulted.

use purecrypto::cipher::{Aes128, BlockCipher};

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};

const CLASS_NAME: &str = "nrf.ecb";
const STATE_VERSION: u32 = 1;

const STARTECB: u32 = 0x000;
const STOPECB: u32 = 0x004;
const ENDECB: u32 = 0x100;
const ERRORECB: u32 = 0x104;
const ECBDATAPTR: u32 = 0x504;

/// An nRF52 ECB.
#[derive(Debug)]
pub struct Ecb {
    ptr: Mutex<u32>,
}

impl Peripheral for Ecb {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        match offset {
            STARTECB => {
                let ptr = *self.ptr.lock();
                let input = ctx.dma_read(ptr, 32);
                if input.len() != 32 {
                    ctx.fire(ERRORECB);
                    return;
                }
                let mut key = [0u8; 16];
                key.copy_from_slice(&input[..16]);
                let mut block = [0u8; 16];
                block.copy_from_slice(&input[16..]);
                Aes128::new(&key).encrypt_block(&mut block);
                if ctx.dma_write(ptr + 32, &block) {
                    ctx.fire(ENDECB);
                } else {
                    ctx.fire(ERRORECB);
                }
            }
            // Nothing is ever under way between two writes, so there is
            // nothing to abort; the PS's ERRORECB is for an abort that lands.
            STOPECB => {}
            _ => {}
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        if offset == ECBDATAPTR { *self.ptr.lock() } else { 0 }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        if offset == ECBDATAPTR {
            *self.ptr.lock() = value;
        }
    }

    fn reset(&self, _kind: ResetKind) {
        *self.ptr.lock() = 0;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u32(*self.ptr.lock())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        *self.ptr.lock() = r.read_u32()?;
        Ok(())
    }
}

/// The `nrf.ecb` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 ECB: one AES-128 block encryption of a key and cleartext in RAM, by EasyDMA",
    properties: &[COMMON_PROPERTIES[0], COMMON_PROPERTIES[1]],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Ecb>> {
    periph::build(props, |_, _| {
        Ok(Ecb {
            ptr: Mutex::with_rank(LockRank::DEVICE, 0),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME));

#[cfg(test)]
pub(crate) mod tests {
    use alloc::sync::Arc;

    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};

    /// A space with 64 KiB of RAM at the Data RAM's address.
    pub(crate) fn ram_space() -> Arc<AddressSpace> {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let ram = Arc::new(RamStore::new(0x1_0000));
        space
            .topology()
            .map(Region::ram("ram", ram), 0x2000_0000)
            .unwrap();
        space
    }

    #[test]
    fn fips_197_appendix_c1() {
        let space = ram_space();
        let ecb = build(&Props::new()).unwrap();
        ecb.attach_bus(&space, RequesterId(1));
        let key: [u8; 16] = core::array::from_fn(|i| i as u8);
        let text: [u8; 16] = core::array::from_fn(|i| (i as u8) * 0x11);
        space.write_bytes(0x2000_0100, &key, MemAttrs::DEFAULT).unwrap();
        space.write_bytes(0x2000_0110, &text, MemAttrs::DEFAULT).unwrap();
        ecb.poke(ECBDATAPTR, 0x2000_0100);
        ecb.poke(STARTECB, 1);
        assert_eq!(ecb.peek(ENDECB), 1);
        let mut out = [0u8; 16];
        space.read_bytes(0x2000_0120, &mut out, MemAttrs::DEFAULT).unwrap();
        assert_eq!(
            out,
            [
                0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4,
                0xc5, 0x5a
            ]
        );
        // Flash is out of EasyDMA's reach.
        ecb.poke(ECBDATAPTR, 0x0000_1000);
        ecb.poke(STARTECB, 1);
        assert_eq!(ecb.peek(ERRORECB), 1);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&ecb, &b);
    }
}
