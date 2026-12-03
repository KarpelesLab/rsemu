//! The bus rules every RP2350 register block shares.
//!
//! # Atomic aliases (datasheet §2.1.3)
//!
//! Each block decodes 4 kB of registers four times over:
//!
//! | Offset | A write does |
//! | --- | --- |
//! | `+0x0000` | a normal write |
//! | `+0x1000` | an atomic XOR |
//! | `+0x2000` | an atomic bit set |
//! | `+0x3000` | an atomic bit clear |
//!
//! A read through any alias is a normal read. The block applies the operation
//! itself, **per field**, which is why [`RegBlock::write_reg`] is handed the
//! raw write data and the [`AliasOp`] rather than a pre-merged value: an
//! ordinary read/write field becomes `op(old, wdata)` ([`AliasOp::apply`]),
//! but a write-one-to-clear field must see the written ones themselves.
//! `hw_clear_bits(&timer_hw->intr, bit)` — the SDK's idiom for acknowledging
//! an interrupt — clears exactly `bit`; a read-modify-write in front of the
//! register would write back every *other* pending bit and clear those.
//!
//! # Narrow accesses (datasheet §2.1.5)
//!
//! An IO register ignores the access width. A byte or halfword write is
//! replicated across the 32-bit data bus and lands as a whole-register write;
//! a narrow read returns the addressed bytes of the whole register. The boot
//! ROM relies on both (`strh` through a SET alias, byte loads of `BOOTDIS`).
//!
//! [`Aliased`] is both rules as a [`MemOps`], so a block implements
//! [`RegBlock`] over word offsets below 4 kB and nothing else.
//!
//! # A block held in reset
//!
//! [`Aliased`] is also where a block whose `RESETS` line is high goes deaf:
//! a read returns zero and a write is dropped, without the block's register
//! code being reached ([`resetin`](super::resetin)).

use alloc::sync::Arc;
use core::fmt;

use crate::core::error::BusError;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult};

/// How many bytes one alias decodes.
pub const ALIAS_BYTES: u64 = 0x1000;

/// How many bytes a block with its four aliases decodes: the size to `map`.
pub const BLOCK_BYTES: u64 = 4 * ALIAS_BYTES;

/// Which of the four aliases a write came through.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AliasOp {
    /// `+0x0000`: the data replaces the field.
    Write,
    /// `+0x1000`: the data is XORed into the field.
    Xor,
    /// `+0x2000`: the ones in the data are set.
    Set,
    /// `+0x3000`: the ones in the data are cleared.
    Clear,
}

impl AliasOp {
    /// Split a block-relative offset into the register offset and the alias.
    #[inline]
    #[must_use]
    pub const fn split(offset: u64) -> (u64, AliasOp) {
        let op = match (offset / ALIAS_BYTES) & 3 {
            0 => AliasOp::Write,
            1 => AliasOp::Xor,
            2 => AliasOp::Set,
            _ => AliasOp::Clear,
        };
        (offset % ALIAS_BYTES, op)
    }

    /// The new value of an ordinary read/write field holding `old`.
    #[inline]
    #[must_use]
    pub const fn apply(self, old: u32, wdata: u32) -> u32 {
        match self {
            AliasOp::Write => wdata,
            AliasOp::Xor => old ^ wdata,
            AliasOp::Set => old | wdata,
            AliasOp::Clear => old & !wdata,
        }
    }
}

/// A register block: whole 32-bit registers at word offsets below
/// [`ALIAS_BYTES`].
pub trait RegBlock: fmt::Debug + Send + Sync {
    /// Read the register at `offset` (word-aligned, below [`ALIAS_BYTES`]).
    ///
    /// With `attrs.debug` set the read must have no side effect.
    ///
    /// # Errors
    ///
    /// A [`BusError`] if the block faults the access.
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError>;

    /// Write `wdata` to the register at `offset` through alias `op`.
    ///
    /// # Errors
    ///
    /// A [`BusError`] if the block faults the access.
    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult;

    /// Whether the block's `RESETS` line is high. While it is, [`Aliased`]
    /// answers every read with zero and drops every write, and neither
    /// method above is called ([`resetin`](super::resetin) has the why).
    ///
    /// The default is a block with no reset line.
    #[inline]
    fn held_in_reset(&self) -> bool {
        false
    }

    /// Whether a read of the register at `offset` (word-aligned, below
    /// [`ALIAS_BYTES`]) made now is *steady*, as
    /// [`MemOps::steady_read`] defines it: no side effect, and a value that
    /// moves only with a bus write or an event. The default is `false`,
    /// which is always correct.
    fn steady_reg(&self, offset: u64) -> bool {
        let _ = offset;
        false
    }
}

/// A [`RegBlock`] behind the four aliases and the narrow-access rules: what a
/// block hands [`Region::io`](crate::core::space::Region::io), sized
/// [`BLOCK_BYTES`].
pub struct Aliased<T: RegBlock>(pub Arc<T>);

impl<T: RegBlock> fmt::Debug for Aliased<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl<T: RegBlock> MemOps for Aliased<T> {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if self.0.held_in_reset() {
            dst.fill(0);
            return Ok(());
        }
        let (reg, _) = AliasOp::split(offset & !3);
        let bytes = self.0.read_reg(reg, attrs)?.to_le_bytes();
        dst.copy_from_slice(&bytes[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        // §2.1.5: the narrow value is replicated across the data bus.
        let wdata = match *src {
            [a] => u32::from_le_bytes([a, a, a, a]),
            [a, b] => u32::from_le_bytes([a, b, a, b]),
            [a, b, c, d] => u32::from_le_bytes([a, b, c, d]),
            _ => return Err(BusError::BadAccess),
        };
        if self.0.held_in_reset() {
            return Ok(());
        }
        let (reg, op) = AliasOp::split(offset & !3);
        self.0.write_reg(reg, wdata, op, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        // A read through an alias is a normal read (§2.1.3); one that spans
        // two registers is refused, which is no steady read.
        if (offset & 3).saturating_add(len) > 4 {
            return false;
        }
        let (reg, _) = AliasOp::split(offset & !3);
        !self.0.held_in_reset() && self.0.steady_reg(reg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::{LockRank, Mutex};

    #[derive(Debug)]
    struct One(Mutex<u32>);

    impl RegBlock for One {
        fn read_reg(&self, _: u64, _: MemAttrs) -> core::result::Result<u32, BusError> {
            Ok(*self.0.lock())
        }
        fn write_reg(&self, _: u64, wdata: u32, op: AliasOp, _: MemAttrs) -> MemResult {
            let mut v = self.0.lock();
            *v = op.apply(*v, wdata);
            Ok(())
        }
    }

    fn block() -> Aliased<One> {
        Aliased(Arc::new(One(Mutex::with_rank(LockRank::DEVICE, 0))))
    }

    fn read(b: &Aliased<One>) -> u32 {
        let mut w = [0u8; 4];
        b.read(0, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    #[test]
    fn the_four_aliases() {
        let b = block();
        b.write(0x0000, &0x0000_00f0u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        b.write(0x2000, &0x0000_000fu32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&b), 0xff);
        b.write(0x3000, &0x0000_0081u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&b), 0x7e);
        b.write(0x1000, &0x0000_00ffu32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&b), 0x81);
    }

    #[test]
    fn narrow_writes_replicate_and_narrow_reads_select() {
        let b = block();
        b.write(0, &[0xa5], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&b), 0xa5a5_a5a5);
        b.write(2, &[0x34, 0x12], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&b), 0x1234_1234);
        let mut byte = [0u8];
        b.read(0x1001, &mut byte, MemAttrs::DEFAULT).unwrap();
        assert_eq!(byte[0], 0x12);
    }
}
