use super::*;
use alloc::sync::Arc;

#[test]
fn the_id_bits_cannot_be_held() {
    let pad = Pad::new();
    pad.set(0, 0xFFFF);
    assert_eq!(pad.get(0), 0xFFF0);
    pad.set(7, buttons::A);
    assert_eq!(pad.get(7), 0);
}

#[test]
fn a_recorded_payload_sets_both_controllers() {
    let pad = Arc::new(Pad::new());
    let sink = pads::sink(&pad);
    let b = buttons::B | buttons::START;
    let mut payload = alloc::vec::Vec::new();
    payload.extend_from_slice(&b.to_le_bytes());
    payload.extend_from_slice(&buttons::R.to_le_bytes());
    sink.deliver(&payload);
    assert_eq!(pad.get(0), b);
    assert_eq!(pad.get(1), buttons::R);
}
