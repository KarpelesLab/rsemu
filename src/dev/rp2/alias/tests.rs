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
