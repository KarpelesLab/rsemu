use super::*;

#[test]
fn an_injection_round_trips_through_its_wire_form() {
    let pdu = [0x40, 0x06, 1, 2, 3, 4, 5, 6];
    let mut a = Injection::ble(2402, 0x8e89_bed6, &pdu);
    let mut b = a;
    b.two_mbit = true;
    b.crc = Some(0x00ab_cdef);
    b.corrupt = true;
    b.address_len = 5;
    b.address = 0x11_2233_4455;
    a.rssi = 42;
    let wire = Injection::encode_all(&[a, b]);
    let got = decode(&wire);
    assert_eq!(got.len(), 2);
    assert_eq!(got[0].frequency_mhz, 2402);
    assert_eq!(got[0].address, 0x8e89_bed6);
    assert_eq!(got[0].address_len, 4);
    assert_eq!(got[0].pdu, pdu);
    assert_eq!(got[0].rssi, 42);
    assert_eq!(got[0].crc, None);
    assert!(got[1].two_mbit && got[1].corrupt);
    assert_eq!(got[1].crc, Some(0x00ab_cdef));
    assert_eq!(got[1].address, 0x11_2233_4455);
    // A truncated tail is cut off, not guessed.
    assert_eq!(decode(&wire[..wire.len() - 1]).len(), 1);
    assert!(decode(&[0, 0x62, 0x09, 7]).is_empty(), "address length 7");
}
