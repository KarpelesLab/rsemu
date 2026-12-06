use super::*;
use crate::core::props::Value;
use crate::core::space::RamStore;
use crate::core::value::{Endian, Width};

/// A sixteen-byte RAM standing in for an 8520's register block. **A
/// placeholder**: it has no timers and no interrupt control register, and
/// all it proves is where each byte lands, which is all this file decides.
fn stand_in() -> (Arc<RamStore>, RegionRef) {
    let store = Arc::new(RamStore::new(REGISTERS));
    let region: RegionRef = Arc::new(Region::ram("cia", Arc::clone(&store)));
    (store, region)
}

fn props(lane: &str) -> Props {
    Props::new()
        .with(
            "chip",
            Value::Link(crate::core::props::Link::new("cia").unwrap()),
        )
        .with("lane", Value::from(lane))
}

/// A 24-bit big-endian space with one decoder mapped at `base`.
fn board(lane: &str, base: u64) -> (AddressSpace, Arc<RamStore>) {
    let decode = CiaDecode::new(&props(lane)).unwrap();
    let (store, region) = stand_in();
    decode.attach(&region).unwrap();
    let space = AddressSpace::new("mem", 24).with_endian(Endian::Big);
    {
        let window = decode.region("").unwrap();
        let window: RegionRef = Arc::new(
            Region::alias("win", window, 0, WINDOW)
                .unwrap()
                .with_endian(Endian::Big),
        );
        let mut topo = space.topology();
        topo.map(window, base).unwrap();
    }
    (space, store)
}

fn byte(store: &RamStore, n: u64) -> u8 {
    let mut b = [0u8; 1];
    store.read_at(n, &mut b).unwrap();
    b[0]
}

#[test]
fn cia_a_register_n_is_at_bfe001_plus_n_hundred() {
    let (space, store) = board("odd", 0xBFE000);
    for n in 0..REGISTERS {
        space
            .write(
                0xBFE001 + n * STRIDE,
                Width::U8,
                0x40 + n,
                MemAttrs::DEFAULT,
            )
            .unwrap();
    }
    for n in 0..REGISTERS {
        assert_eq!(byte(&store, n), 0x40 + n as u8, "register {n}");
        assert_eq!(
            space
                .read(0xBFE001 + n * STRIDE, Width::U8, MemAttrs::DEFAULT)
                .unwrap(),
            0x40 + n
        );
    }
}

#[test]
fn cia_b_register_n_is_at_bfd000_plus_n_hundred() {
    let (space, store) = board("even", 0xBFD000);
    space
        .write(0xBFD100, Width::U8, 0x5a, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(byte(&store, 1), 0x5a);
    // The odd byte beside it is the other lane: nothing lands.
    space
        .write(0xBFD101, Width::U8, 0xff, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(byte(&store, 1), 0x5a);
    assert_eq!(byte(&store, 0), 0);
}

#[test]
fn a_word_reaches_the_chip_on_its_own_half_and_floats_on_the_other() {
    let (space, store) = board("odd", 0xBFE000);
    store.write_at(0, &[0x81]).unwrap();
    let attrs = MemAttrs {
        bus: 0x3c,
        ..MemAttrs::DEFAULT
    };
    // Big-endian: $BFE000 is the high byte and on CIA-B's lane, which this
    // decoder does not carry; $BFE001 is the low byte and CIA-A's register 0.
    assert_eq!(space.read(0xBFE000, Width::U16, attrs).unwrap(), 0x3c81);
    // A word write stores only the low byte.
    space
        .write(0xBFE000, Width::U16, 0xAA55, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(byte(&store, 0), 0x55);
}

#[test]
fn only_a8_to_a11_and_the_lane_are_decoded() {
    let (space, store) = board("odd", 0xBFE000);
    store.write_at(2, &[0x77]).unwrap();
    for addr in [0xBFE201u64, 0xBFE203, 0xBFE2FF] {
        assert_eq!(
            space.read(addr, Width::U8, MemAttrs::DEFAULT).unwrap(),
            0x77,
            "{addr:#x}"
        );
    }
}

#[test]
fn a_block_shorter_than_sixteen_registers_is_refused() {
    let decode = CiaDecode::new(&props("odd")).unwrap();
    let short: RegionRef = Arc::new(Region::ram("short", Arc::new(RamStore::new(15))));
    assert!(decode.attach(&short).is_err());
}

#[test]
fn an_unbound_decoder_faults_rather_than_inventing_a_chip() {
    let decode = CiaDecode::new(&props("odd")).unwrap();
    let ops = Arc::clone(&decode.decoder);
    let mut b = [0u8; 1];
    assert!(ops.read(1, &mut b, MemAttrs::DEFAULT).is_err());
}

#[test]
fn the_properties_are_checked() {
    assert_eq!(CiaDecode::new(&props("odd")).unwrap().lane(), Lane::Odd);
    assert_eq!(CiaDecode::new(&props("even")).unwrap().lane(), Lane::Even);
    assert!(CiaDecode::new(&props("both")).is_err());
    assert!(CiaDecode::new(&Props::new().with("lane", Value::from("odd"))).is_err());
    assert!(CiaDecode::new(&props("odd").with("stride", Value::from(1u64))).is_err());
}

#[test]
fn the_register_select_and_the_lane_are_what_the_notation_says() {
    assert_eq!(select(0x001), 0);
    assert_eq!(select(0x0f01), 15);
    assert_eq!(select(0x0100), 1);
    assert!(Lane::Odd.carries(0xe01));
    assert!(!Lane::Odd.carries(0xe00));
    assert!(Lane::Even.carries(0xd00));
    assert_eq!(WINDOW, 0x1000);
}
