use super::*;

#[test]
fn a_refreshed_bit_survives_and_an_old_one_does_not() {
    let mut latch = IoLatch::new(100);
    latch.refresh(0, 0xff, 0xff);
    assert_eq!(latch.read(100), 0xff);
    // Only bit 0 is driven again, so at dot 201 it is the sole survivor.
    latch.refresh(150, 0x01, 0x01);
    assert_eq!(latch.read(201), 0x01);
}

#[test]
fn masked_bits_keep_their_own_age() {
    let mut latch = IoLatch::new(10);
    latch.refresh(0, 0xf0, 0xf0);
    latch.refresh(9, 0x0f, 0x0f);
    // At dot 12 the high nibble is 12 dots old and the low nibble 3.
    assert_eq!(latch.read(12), 0x0f);
}
