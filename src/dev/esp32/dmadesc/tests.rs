use super::*;
use crate::core::space::{RamStore, Region};
use alloc::sync::Arc;

use crate::core::sync::LockRank;

fn bus() -> AddressSpace {
    let space = AddressSpace::new("mem", 32);
    let ram = Arc::new(RamStore::new(0x1000));
    space
        .topology()
        .map(Region::ram("ram", ram), 0x1000)
        .unwrap();
    space
}

fn put(bus: &AddressSpace, addr: u32, v: u32) {
    bus.write(u64::from(addr), Width::U32, u64::from(v), MemAttrs::DEFAULT)
        .unwrap();
}

fn get(bus: &AddressSpace, addr: u32) -> u32 {
    bus.read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
        .unwrap() as u32
}

const RULES: Rules = Rules {
    check_owner: true,
    buffer_ok: any_buffer,
    write_back: true,
};

#[test]
fn a_receive_fills_descriptors_and_closes_the_last_with_eof() {
    let b = bus();
    // Two 4-byte buffers.
    put(&b, 0x1000, OWNER | 4);
    put(&b, 0x1004, 0x1100);
    put(&b, 0x1008, 0x1010);
    put(&b, 0x1010, OWNER | 4);
    put(&b, 0x1014, 0x1104);
    put(&b, 0x1018, 0);
    let w = Mutex::with_rank(LockRank::DEVICE, Walker::default());
    w.lock().start(0x1000);
    let (n, c) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[1, 2, 3, 4, 5, 6], true);
    assert_eq!(n, 6);
    assert_eq!(c, cause::DONE | cause::EOF);
    assert_eq!(get(&b, 0x1000), (4 << 12) | 4, "owner cleared, full");
    assert_eq!(get(&b, 0x1010), SUC_EOF | (2 << 12) | 4, "two bytes, EOF");
    assert_eq!(get(&b, 0x1100), 0x0403_0201);
    assert_eq!(get(&b, 0x1104) & 0xffff, 0x0605);
    assert_eq!(w.lock().eof_addr, 0x1010);
    let (n, c) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[7], false);
    assert_eq!((n, c), (0, cause::DSCR_EMPTY));
    // A restart re-reads the last descriptor's DW2.
    put(&b, 0x1020, OWNER | 8);
    put(&b, 0x1024, 0x1108);
    put(&b, 0x1018, 0x1020);
    w.lock().restart();
    let (n, _) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[7], false);
    assert_eq!(n, 1);
    assert_eq!(get(&b, 0x1108) & 0xff, 7);
}

#[test]
fn a_cpu_owned_descriptor_is_an_error_and_halts() {
    let b = bus();
    put(&b, 0x1000, 4);
    let w = Mutex::with_rank(LockRank::DEVICE, Walker::default());
    w.lock().start(0x1000);
    let (n, c) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[1], false);
    assert_eq!((n, c), (0, cause::DSCR_ERR));
    assert!(!w.lock().running);
}

#[test]
fn a_transmit_stops_at_eof_and_writes_back() {
    let b = bus();
    put(&b, 0x1000, OWNER | (3 << 12) | 4);
    put(&b, 0x1004, 0x1100);
    put(&b, 0x1008, 0x1010);
    put(&b, 0x1010, OWNER | SUC_EOF | (2 << 12) | 4);
    put(&b, 0x1014, 0x1104);
    put(&b, 0x1018, 0);
    put(&b, 0x1100, 0x0403_0201);
    put(&b, 0x1104, 0x0807_0605);
    let w = Mutex::with_rank(LockRank::DEVICE, Walker::default());
    w.lock().start(0x1000);
    let (d, eof, c) = transmit(&w, &b, MemAttrs::DEFAULT, &RULES, 2);
    assert_eq!((d, eof, c), (alloc::vec![1, 2], false, 0));
    let (d, eof, c) = transmit(&w, &b, MemAttrs::DEFAULT, &RULES, 100);
    assert_eq!(d, alloc::vec![3, 5, 6]);
    assert!(eof);
    assert_eq!(c, cause::DONE | cause::EOF | cause::TOTAL_EOF);
    assert_eq!(get(&b, 0x1000) & OWNER, 0);
    assert_eq!(get(&b, 0x1010) & OWNER, 0);
    let (d, eof, _) = transmit(&w, &b, MemAttrs::DEFAULT, &RULES, 100);
    assert!(d.is_empty() && !eof, "the list has ended");
}
