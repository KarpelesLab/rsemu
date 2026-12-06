use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn dev(state: u8) -> Thd89 {
    Thd89::new(&Props::new().with("state", crate::core::props::Value::from(u64::from(state))))
        .unwrap()
}

fn exchange(d: &Thd89, apdu: &[u8], n: usize) -> Vec<u8> {
    let e = &d.element;
    assert_eq!(e.address(Address::Seven(0x10), Direction::Write), Ack::Ack);
    for b in frame(apdu) {
        e.write(b);
    }
    e.stop();
    e.address(Address::Seven(0x10), Direction::Read);
    let mut out = Vec::new();
    for _ in 0..n {
        out.push(e.read());
        e.read_ack(Ack::Ack);
    }
    e.stop();
    out
}

#[test]
fn get_data_answers_the_state_framed() {
    let d = dev(0x55);
    assert_eq!(
        frame(&[0x80, 0xca, 0, 0, 0]),
        [0, 5, 0x80, 0xca, 0, 0, 0, 0x4f]
    );
    assert_eq!(
        exchange(&d, &[0x80, 0xca, 0, 0, 0], 7),
        [0, 3, 0x55, 0x90, 0x00, 0xc6, 0xff],
        "length, state, 90 00, check, then an idle bus"
    );
}

#[test]
fn anything_else_is_not_supported_and_a_bad_frame_is_refused() {
    let d = dev(0);
    assert_eq!(exchange(&d, &[0x00, 0xf5, 0, 5, 1, 1], 5), frame(&SW_INS));
    // A broken check byte.
    let e = &d.element;
    e.address(Address::Seven(0x10), Direction::Write);
    for b in [0, 1, 0x80, 0x00] {
        e.write(b);
    }
    e.stop();
    e.address(Address::Seven(0x10), Direction::Read);
    let got: Vec<u8> = (0..5)
        .map(|_| {
            let b = e.read();
            e.read_ack(Ack::Ack);
            b
        })
        .collect();
    assert_eq!(got, frame(&SW_LEN));
    assert_eq!(e.address(Address::Seven(0x11), Direction::Write), Ack::Nack);
}

#[test]
fn a_snapshot_round_trips_an_answer_half_read() {
    let saved = dev(0x33);
    let e = &saved.element;
    e.address(Address::Seven(0x10), Direction::Write);
    for b in frame(&[0x80, 0xca, 0, 0, 0]) {
        e.write(b);
    }
    e.stop();
    e.address(Address::Seven(0x10), Direction::Read);
    e.read_ack(Ack::Ack);
    let mut shape = MachineShape::new();
    shape.add_device("se", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("se", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = dev(0x33);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("se", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let held = saved.element.state.lock().clone();
    assert_eq!(held, *restored.element.state.lock());
    assert_eq!(
        restored.element.read(),
        3,
        "the length's second byte is next"
    );
}
