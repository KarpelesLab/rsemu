use super::*;

#[test]
fn a_blocked_key_is_not_handed_out_and_erasures_count() {
    let s = DeviceSecrets::new();
    assert_eq!(s.bhk(), Some([0; 8]));
    s.publish([1, 2, 3, 4, 5, 6, 7, 8], false);
    assert_eq!(s.bhk(), Some([1, 2, 3, 4, 5, 6, 7, 8]));
    s.publish([1, 2, 3, 4, 5, 6, 7, 8], true);
    assert_eq!(s.bhk(), None);
    assert_eq!(s.erasures(), 0);
    s.erase();
    assert_eq!(s.erasures(), 1);
}
