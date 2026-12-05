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

// ---------------------------------------------------------------------------
// The GPIO front end
// ---------------------------------------------------------------------------

use crate::core::state::ChunkReader;
use crate::core::wire::{Level, Pull, Wire, WireBuilder, WireId, WireSource};

/// The host: whatever drives the pins in these tests.
const HOST: WireId = WireId(1);

fn pins(width: BusWidth) -> (Arc<Probe>, Arc<Pins>) {
    let probe = Probe::new();
    let pins = Arc::new(Pins::new(Arc::clone(&probe) as Arc<dyn I8080Slave>, width));
    (probe, pins)
}

/// Present `value` on the data lines, one line at a time, as a GPIO port does.
fn present(pins: &Pins, bits: u32, value: u16) {
    for n in 0..bits {
        pins.drive(HOST, pin::D0 + n, Level::from_bool(value & (1 << n) != 0));
    }
}

fn level(pins: &Pins, line: u32, high: bool) {
    pins.drive(HOST, line, Level::from_bool(high));
}

/// One write cycle: data and `D/CX` first, then a `WRX` pulse.
fn strobe_write(pins: &Pins, dcx: bool, value: u16) {
    present(pins, 8, value);
    level(pins, pin::DCX, dcx);
    level(pins, pin::WRX, false);
    level(pins, pin::WRX, true);
}

/// A resolved, pulled-up net the part's output `id` and the host share.
fn data_net(id: WireId) -> Arc<Wire> {
    Arc::new(
        WireBuilder::new()
            .source(id)
            .source(HOST)
            .resolved(Pull::Up)
            .build(),
    )
}

#[test]
fn a_wrx_rising_edge_with_csx_low_is_one_write_of_the_data_lines() {
    let (probe, pins) = pins(BusWidth::D8);
    // An unwired CSX is tied low.
    strobe_write(&pins, false, 0x04);
    strobe_write(&pins, true, 0xa5);
    assert_eq!(
        probe.take(),
        [
            Strobe::Write {
                dcx: false,
                data: 0x04
            },
            Strobe::Write {
                dcx: true,
                data: 0xa5
            },
        ]
    );
    // The falling edge and a level that does not move do nothing.
    level(&pins, pin::WRX, false);
    level(&pins, pin::WRX, false);
    assert!(probe.take().is_empty());
}

#[test]
fn nothing_strobes_while_csx_is_high() {
    let (probe, pins) = pins(BusWidth::D8);
    level(&pins, pin::CSX, true);
    strobe_write(&pins, true, 0x11);
    level(&pins, pin::RDX, false);
    level(&pins, pin::RDX, true);
    assert!(probe.take().is_empty(), "a deselected part sees no strobe");
    assert_eq!(pins.driving(), None);
    level(&pins, pin::CSX, false);
    strobe_write(&pins, true, 0x22);
    assert_eq!(
        probe.take(),
        [Strobe::Write {
            dcx: true,
            data: 0x22
        }]
    );
}

#[test]
fn a_read_drives_the_data_lines_from_rdx_falling_to_rdx_rising() {
    let (probe, pins) = pins(BusWidth::D8);
    let d0 = data_net(WireId(100));
    let d2 = data_net(WireId(102));
    assert!(pins.connect_port("d0", WireSource::new(Arc::clone(&d0), WireId(100))));
    assert!(pins.connect_port("d2", WireSource::new(Arc::clone(&d2), WireId(102))));
    assert!(!pins.connect_port("d8", WireSource::new(Arc::clone(&d0), WireId(100))));
    // Released and pulled up before anything is read.
    assert!(d0.resolve_net().is_high());

    level(&pins, pin::DCX, true);
    level(&pins, pin::RDX, false);
    assert_eq!(probe.take(), [Strobe::Read { dcx: true }]);
    // The probe answers 0x34: D0 low, D2 high.
    assert_eq!(pins.driving(), Some(0x34));
    assert!(d0.resolve_net().is_low());
    assert!(d2.resolve_net().is_high());

    level(&pins, pin::RDX, true);
    assert_eq!(pins.driving(), None);
    assert!(d0.resolve_net().is_high(), "released, the pull-up decides");

    // CSX rising ends a read as well.
    level(&pins, pin::RDX, false);
    assert!(pins.driving().is_some());
    level(&pins, pin::CSX, true);
    assert_eq!(pins.driving(), None);
}

#[test]
fn the_parts_own_drive_is_not_sampled_as_host_data() {
    let (probe, pins) = pins(BusWidth::D8);
    let own = WireId(100);
    let wire = Arc::new(WireBuilder::new().source(own).source(HOST).build());
    assert!(pins.connect_port("d0", WireSource::new(wire, own)));
    present(&pins, 8, 0x01);
    // An event that names our own output is ours, whatever it says.
    pins.drive(own, pin::D0, Level::Low);
    assert_eq!(pins.data_in(), 0x01);
    level(&pins, pin::WRX, false);
    level(&pins, pin::WRX, true);
    assert_eq!(
        probe.take(),
        [Strobe::Write {
            dcx: false,
            data: 0x01
        }]
    );
}

#[test]
fn a_sixteen_bit_front_end_has_sixteen_data_pins() {
    let (probe, pins) = pins(BusWidth::D16);
    assert!(pins.is_port("d15"));
    assert!(pins.is_port("csx"));
    assert!(!pins.is_port("d16"));
    assert!(!pins.is_port("d01"));
    for n in 0..16 {
        level(&pins, pin::D0 + n, (0xbeefu16 >> n) & 1 != 0);
    }
    level(&pins, pin::DCX, true);
    level(&pins, pin::WRX, false);
    level(&pins, pin::WRX, true);
    assert_eq!(
        probe.take(),
        [Strobe::Write {
            dcx: true,
            data: 0xbeef
        }]
    );
    let (_, eight) = self::pins(BusWidth::D8);
    assert!(!eight.is_port("d8"));
}

#[test]
fn pins_reached_through_the_sinks_a_device_hands_out_strobe_the_same_way() {
    let (probe, pins) = pins(BusWidth::D8);
    let wrx = pins.port_sink("wrx").expect("a pin");
    let d7 = pins.port_sink("d7").expect("a pin");
    d7.sink.set_level(HOST, d7.line, Level::High);
    wrx.sink.set_level(HOST, wrx.line, Level::Low);
    wrx.sink.set_level(HOST, wrx.line, Level::High);
    assert_eq!(
        probe.take(),
        [Strobe::Write {
            dcx: false,
            data: 0x80
        }]
    );
    assert!(pins.port_sink("e0").is_none());
}

#[test]
fn the_pin_state_round_trips_mid_read() {
    let (_probe, pins) = pins(BusWidth::D8);
    present(&pins, 8, 0x5a);
    level(&pins, pin::DCX, true);
    level(&pins, pin::RDX, false);
    let mut buf = Vec::new();
    pins.save(&mut buf).unwrap();
    assert_eq!(buf.len(), Pins::SAVED_LEN);

    let (probe, other) = self::pins(BusWidth::D8);
    other.load(&mut ChunkReader::new(&buf)).unwrap();
    assert_eq!(other.driving(), pins.driving());
    assert_eq!(other.data_in(), 0x5a);
    // RDX was low when saved, so raising it is an edge that releases the bus
    // and not a fresh read.
    level(&other, pin::RDX, true);
    assert_eq!(other.driving(), None);
    assert!(probe.take().is_empty());

    let mut fresh = Vec::new();
    Pins::save_fresh(&mut fresh).unwrap();
    let (_, blank) = self::pins(BusWidth::D8);
    let mut blank_buf = Vec::new();
    blank.save(&mut blank_buf).unwrap();
    assert_eq!(fresh, blank_buf);
}
