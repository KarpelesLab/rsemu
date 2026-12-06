use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn on_bus() -> (Ak77xx, Arc<I2cBus>) {
    let bus = Arc::new(I2cBus::new());
    let dev = Ak77xx::with_bus(Some(Arc::clone(&bus)), 0x18);
    bus.attach(dev.slave()).unwrap();
    (dev, bus)
}

fn write(bus: &I2cBus, bytes: &[u8]) {
    assert_eq!(
        bus.start(Address::seven(0x18).unwrap(), Direction::Write),
        Ack::Ack
    );
    for &b in bytes {
        assert_eq!(bus.write(b), Ack::Ack);
    }
    bus.stop();
}

fn read(bus: &I2cBus, n: usize) -> Vec<u8> {
    assert_eq!(
        bus.start(Address::seven(0x18).unwrap(), Direction::Read),
        Ack::Ack
    );
    let out = (0..n)
        .map(|i| bus.read(if i + 1 == n { Ack::Nack } else { Ack::Ack }))
        .collect();
    bus.stop();
    out
}

#[test]
fn the_crc_is_xmodem() {
    assert_eq!(crc16(b"123456789"), 0x31c3);
}

#[test]
fn the_download_ready_check() {
    // The navi's bring-up: read 0x0f, write it with bit 0 set, read back.
    let (_dev, bus) = on_bus();
    write(&bus, &[0x4f]);
    let r = read(&bus, 1)[0];
    write(&bus, &[0xcf, r | 1]);
    write(&bus, &[0x4f]);
    assert_eq!(read(&bus, 1), [1]);
}

#[test]
fn a_ram_download_reads_back_its_crc() {
    let (dev, bus) = on_bus();
    let mut image = alloc::vec![0xb4, 0x00, 0x00];
    image.extend((0..60u32).map(|i| (i * 7) as u8));
    write(&bus, &image);
    write(&bus, &[0x72]);
    assert_eq!(read(&bus, 2), crc16(&image).to_be_bytes());
    assert_eq!(dev.target.state.lock().coefficients[3], 21);
    write(&bus, &[0x34, 0x00, 0x01]);
    assert_eq!(read(&bus, 3), [21, 28, 35]);
}

#[test]
fn a_staged_coefficient_applies() {
    let (dev, bus) = on_bus();
    write(&bus, &[0x80, 0x00, 0x02, 0xaa, 0xbb, 0xcc]);
    write(&bus, &[0x24]);
    assert_eq!(read(&bus, 5), [0x00, 0x02, 0xaa, 0xbb, 0xcc]);
    write(&bus, &[0xa4, 0x00, 0x00]);
    assert_eq!(
        dev.target.state.lock().coefficients[6..9],
        [0xaa, 0xbb, 0xcc]
    );
}

#[test]
fn a_snapshot_round_trips() {
    let (dev, bus) = on_bus();
    write(&bus, &[0xc3, 0x04]);
    write(&bus, &[0xb8, 0x00, 0x01, 1, 2, 3, 4, 5]);
    let save = |d: &Ak77xx| {
        let mut shape = MachineShape::new();
        shape.add_device("dsp", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("dsp", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&dev);
    let back = Ak77xx::with_bus(None, 0x18);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dsp", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let theirs = dev.target.state.lock().clone();
    assert_eq!(*back.target.state.lock(), theirs);
    assert_eq!(save(&back), bytes);
}
