//! A stand-in for the vendor system area, `0x0080_0000`–`0x0080_6FFF`,
//! for a board that has no image of it.
//!
//! The area is ST's: the traceability data written at manufacturing and the
//! "system flash" code the boot ROM and the vendor loader run, including the
//! service table at `0x0080_6E90` that firmware calls to erase and program
//! its flash (`docs/platforms/st31h320.md`, "Vendor services"). An image of it is
//! not something to redistribute, so `st31.nvm` builds this instead when no
//! `sys-image` is given:
//!
//! * **Traceability** (`0x0080_0000`, `docs/platforms/st31h320.md`, "Traceability"): a
//!   serial number drawn from the board's seed, product ID `00 DE`, test and
//!   module dates, the shield counters at `0xFFFF_FFFF` ("no event"), the
//!   bytes that read the same on every chip measured, and `0xFF` elsewhere.
//! * **The service table** (`0x0080_6E90`, 25 four-byte slots): each slot is
//!   `b .; nop`. That is all the code there is: the services themselves are
//!   Rust, in [`st31.core`](super::core), which notices a core parked on a
//!   slot and does the work.
//! * Everything else is erased (`0xFF`).

use alloc::vec::Vec;

/// Where the service table goes, as an offset into the area.
const TABLE_AT: usize = 0x6e90;
/// How many slots it has.
const SLOTS: usize = 25;

/// The 28 KiB area for a board seeded with `seed`.
#[must_use]
pub fn build(seed: u64) -> Vec<u8> {
    let mut area = alloc::vec![0xffu8; super::nvm::SYS_BYTES as usize];
    // Traceability, docs/platforms/st31h320.md, "Traceability".
    let serial = crate::core::rand::derive_seed(seed, "st31-serial").to_be_bytes();
    area[0x00..0x07].copy_from_slice(&serial[1..8]);
    area[0x07..0x09].copy_from_slice(&[0x00, 0xde]);
    area[0x09] = 0x03;
    area[0x0a..0x0c].copy_from_slice(&[0x72, 0x98]);
    area[0x0c..0x0e].copy_from_slice(&[0x00, 0x00]);
    area[0x0e..0x10].copy_from_slice(&[0x73, 0x12]);
    area[0x2c..0x40].copy_from_slice(&[
        0x05, 0x01, 0x08, 0x05, 0x30, 0x51, 0x41, 0xff, 0x72, 0x98, 0x65, 0x66, 0, 0, 0, 0, 0, 0,
        0, 0,
    ]);
    area[0x6a..0x6c].copy_from_slice(&[0x2e, 0xfb]);
    for slot in 0..SLOTS {
        let at = TABLE_AT + 4 * slot;
        area[at..at + 2].copy_from_slice(&super::core::SPIN.to_le_bytes());
        area[at + 2..at + 4].copy_from_slice(&0x46c0u16.to_le_bytes());
    }
    area
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traceability_and_parked_slots() {
        let a = build(1);
        assert_eq!(&a[7..9], &[0x00, 0xde]);
        assert_eq!(&a[0x6e9c..0x6ea0], &[0xfe, 0xe7, 0xc0, 0x46]);
        assert_eq!(a[0x6c00], 0xff);
    }
}
