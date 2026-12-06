use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn on_bus(addresses: &[u8]) -> (RegFile, Arc<I2cBus>) {
    let bus = Arc::new(I2cBus::new());
    let dev = RegFile::with_bus(Some(Arc::clone(&bus)), addresses.to_vec());
    bus.attach(dev.slave()).unwrap();
    (dev, bus)
}

#[test]
fn a_write_sets_the_pointer_and_a_read_comes_back_from_it() {
    let (dev, bus) = on_bus(&[0x60, 0x48]);
    let a = |n| Address::seven(n).unwrap();
    assert_eq!(bus.start(a(0x60), Direction::Write), Ack::Ack);
    for b in [0x10, 0xaa, 0xbb] {
        assert_eq!(bus.write(b), Ack::Ack);
    }
    bus.stop();
    assert_eq!(dev.register(0x60, 0x11), Some(0xbb));
    assert_eq!(
        dev.register(0x48, 0x11),
        Some(0),
        "each address is its own map"
    );
    bus.start(a(0x60), Direction::Write);
    bus.write(0x10);
    assert_eq!(
        bus.start(a(0x60), Direction::Read),
        Ack::Ack,
        "repeated start"
    );
    assert_eq!(bus.read(Ack::Ack), 0xaa);
    assert_eq!(bus.read(Ack::Nack), 0xbb);
    bus.stop();
}

#[test]
fn an_address_it_does_not_list_is_refused() {
    let (_dev, bus) = on_bus(&[0x60]);
    assert_eq!(
        bus.start(Address::seven(0x61).unwrap(), Direction::Write),
        Ack::Nack
    );
}

#[test]
fn the_address_list_is_checked() {
    assert_eq!(parse_addresses("0x60, 72").unwrap(), [0x60, 72]);
    assert!(parse_addresses("0x80").is_err());
    assert!(parse_addresses("0x60,0x60").is_err());
    assert!(parse_addresses("").is_err());
}

#[test]
fn a_snapshot_round_trips() {
    let (dev, bus) = on_bus(&[0x18, 0x20]);
    bus.start(Address::seven(0x20).unwrap(), Direction::Write);
    bus.write(0x05);
    bus.write(0x99);
    let save = |d: &RegFile| {
        let mut shape = MachineShape::new();
        shape.add_device("rf", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("rf", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&dev);
    let (back, _) = on_bus(&[0x18, 0x20]);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rf", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = dev.target.state.lock().clone();
    assert_eq!(*back.target.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
