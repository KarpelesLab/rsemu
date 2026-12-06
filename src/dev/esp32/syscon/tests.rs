use super::*;
use crate::dev::esp32::testutil::snapshot_round_trip;

#[test]
fn the_esp32_date_carries_the_eco_bit_and_the_rest_stores() {
    let s = Syscon::with_chip(Chip::Esp32, true);
    assert_eq!(s.peek(ESP32_DATE), 0x9604_2000);
    assert_eq!(
        Syscon::with_chip(Chip::Esp32, false).peek(ESP32_DATE),
        0x1604_2000
    );
    s.regs.write(0, 0x1234, !0);
    assert_eq!(s.peek(0), 0x1234);
    s.regs.write(ESP32_DATE, 0, !0);
    assert_eq!(s.peek(ESP32_DATE), 0x9604_2000, "read-only here");
    let r = Syscon::with_chip(Chip::Esp32, true);
    snapshot_round_trip(&s, &r, CLASS_NAME, STATE_VERSION);
    assert_eq!(
        Syscon::with_chip(Chip::Esp32S3, true).peek(0x004),
        0x0001_0727
    );
}
