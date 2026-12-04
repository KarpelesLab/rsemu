//! Tests for the 8080 port: what a strobe carries, and where `D/CX` comes from.

use super::*;

use alloc::vec::Vec;

use crate::core::sync::{LockRank, Mutex};

/// One strobe as the slave saw it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Strobe {
    Write { dcx: bool, data: u16 },
    Read { dcx: bool },
}

/// A slave that records strobes and answers reads with a counter, so a
/// consumed read is distinguishable from a peek.
#[derive(Debug)]
struct Probe {
    seen: Mutex<Vec<Strobe>>,
    next: Mutex<u16>,
}

impl Probe {
    fn new() -> Arc<Probe> {
        Arc::new(Probe {
            seen: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            next: Mutex::with_rank(LockRank::LEAF, 0x1234),
        })
    }

    fn take(&self) -> Vec<Strobe> {
        core::mem::take(&mut *self.seen.lock())
    }
}

impl I8080Slave for Probe {
    fn write(&self, dcx: bool, data: u16) {
        self.seen.lock().push(Strobe::Write { dcx, data });
    }

    fn read(&self, dcx: bool) -> u16 {
        self.seen.lock().push(Strobe::Read { dcx });
        let mut next = self.next.lock();
        let value = *next;
        *next = next.wrapping_add(0x0101);
        value
    }

    fn peek(&self, _dcx: bool) -> u16 {
        *self.next.lock()
    }
}

fn make(width: BusWidth, dcx_bit: u32) -> (Arc<Probe>, Port) {
    let probe = Probe::new();
    let port = Port::new(Arc::clone(&probe) as Arc<dyn I8080Slave>, width, dcx_bit);
    (probe, port)
}

const RUN: MemAttrs = MemAttrs::DEFAULT;
const DEBUG: MemAttrs = MemAttrs::DEBUG;

#[test]
fn the_dcx_bit_of_the_offset_selects_command_or_data() {
    // FMC_A16 on a sixteen-bit bank: byte-offset bit 17.
    let (probe, port) = make(BusWidth::D16, 17);
    port.write(0, &0x002cu16.to_le_bytes(), RUN).unwrap();
    port.write(0x2_0000, &0xf800u16.to_le_bytes(), RUN).unwrap();
    assert_eq!(
        probe.take(),
        [
            Strobe::Write {
                dcx: false,
                data: 0x002c
            },
            Strobe::Write {
                dcx: true,
                data: 0xf800
            },
        ]
    );
    // The window is the two spans and nothing else; a board mirrors it.
    assert_eq!(port.len(), 0x4_0000);
}

#[test]
fn a_wider_access_is_split_into_bus_width_strobes_lowest_address_first() {
    let (probe, port) = make(BusWidth::D16, 17);
    port.write(0x2_0000, &0xbbbb_aaaau32.to_le_bytes(), RUN)
        .unwrap();
    assert_eq!(
        probe.take(),
        [
            Strobe::Write {
                dcx: true,
                data: 0xaaaa
            },
            Strobe::Write {
                dcx: true,
                data: 0xbbbb
            },
        ]
    );
    // On an eight-bit bus a halfword is two strobes.
    let (probe, port) = make(BusWidth::D8, 16);
    port.write(0x1_0000, &0x1122u16.to_le_bytes(), RUN).unwrap();
    assert_eq!(
        probe.take(),
        [
            Strobe::Write {
                dcx: true,
                data: 0x22
            },
            Strobe::Write {
                dcx: true,
                data: 0x11
            },
        ]
    );
}

#[test]
fn a_byte_strobe_to_a_sixteen_bit_port_drives_the_low_lines() {
    let (probe, port) = make(BusWidth::D16, 1);
    port.write(0, &[0x3a], RUN).unwrap();
    assert_eq!(
        probe.take(),
        [Strobe::Write {
            dcx: false,
            data: 0x003a
        }]
    );
}

#[test]
fn reads_are_strobes_and_debug_reads_are_not() {
    let (probe, port) = make(BusWidth::D16, 17);
    let mut buf = [0u8; 2];
    port.read(0x2_0000, &mut buf, DEBUG).unwrap();
    assert_eq!(u16::from_le_bytes(buf), 0x1234);
    assert!(probe.take().is_empty(), "a debugger is not an RDX strobe");
    port.read(0x2_0000, &mut buf, RUN).unwrap();
    assert_eq!(u16::from_le_bytes(buf), 0x1234);
    port.read(0x2_0000, &mut buf, RUN).unwrap();
    assert_eq!(u16::from_le_bytes(buf), 0x1335);
    assert_eq!(probe.take(), [Strobe::Read { dcx: true }; 2]);
    // An eight-bit port drives only D[7:0].
    let (_probe, port) = make(BusWidth::D8, 0);
    let mut byte = [0u8; 1];
    port.read(1, &mut byte, RUN).unwrap();
    assert_eq!(byte, [0x34]);
}

#[test]
fn a_debug_write_is_refused() {
    let (probe, port) = make(BusWidth::D16, 17);
    assert_eq!(port.write(0, &[0, 0], DEBUG), Err(BusError::BadAccess));
    assert!(probe.take().is_empty());
}
