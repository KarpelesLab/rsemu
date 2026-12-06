use super::*;

fn port_write(w: &Wram, reg: u64, v: u8) {
    w.port.write(reg, &[v], MemAttrs::DEFAULT).unwrap();
}

fn port_read(w: &Wram, attrs: MemAttrs) -> u8 {
    let mut b = [0u8];
    w.port.read(0, &mut b, attrs).unwrap();
    b[0]
}

#[test]
fn wmdata_walks_a_17_bit_address() {
    let w = Wram::new();
    port_write(&w, 1, 0xFF);
    port_write(&w, 2, 0xFF);
    port_write(&w, 3, 0x01);
    assert_eq!(w.port_address(), 0x1_FFFF);
    port_write(&w, 0, 0xAB);
    assert_eq!(w.port_address(), 0, "it wraps at 128 KiB");
    assert_eq!(w.port.ram.read_u8(0x1_FFFF).unwrap(), 0xAB);
    // Only bit 0 of WMADDH counts.
    port_write(&w, 3, 0xFE);
    assert_eq!(w.port_address(), 0);
}

#[test]
fn a_debug_read_does_not_advance_the_address() {
    let w = Wram::new();
    w.port.ram.write_u8(0, 0x11).unwrap();
    w.port.ram.write_u8(1, 0x22).unwrap();
    assert_eq!(port_read(&w, MemAttrs::DEBUG), 0x11);
    assert_eq!(w.port_address(), 0);
    assert_eq!(port_read(&w, MemAttrs::DEFAULT), 0x11);
    assert_eq!(port_read(&w, MemAttrs::DEFAULT), 0x22);
    assert_eq!(w.port_address(), 2);
    // WMADD reads are open bus.
    let mut b = [0u8];
    assert_eq!(
        w.port.read(1, &mut b, MemAttrs::DEFAULT),
        Err(BusError::Unassigned)
    );
}

#[test]
fn a_warm_reset_keeps_the_cells() {
    let w = Wram::new();
    w.port.ram.write_u8(0x100, 0x5A).unwrap();
    port_write(&w, 1, 0x34);
    Device::reset(&w, ResetKind::Warm);
    assert_eq!(w.port.ram.read_u8(0x100).unwrap(), 0x5A);
    assert_eq!(w.port_address(), 0);
    Device::reset(&w, ResetKind::Cold);
    assert_eq!(w.port.ram.read_u8(0x100).unwrap(), 0);
}

#[test]
fn a_snapshot_round_trips() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let saved = Wram::new();
    saved.port.ram.write_u8(0x1_2345, 0x99).unwrap();
    port_write(&saved, 1, 0x77);
    let mut shape = MachineShape::new();
    shape.add_device("wram", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("wram", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Wram::new();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("wram", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(restored.port.ram.read_u8(0x1_2345).unwrap(), 0x99);
    assert_eq!(restored.port_address(), 0x77);
}
