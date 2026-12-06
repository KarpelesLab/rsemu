use super::*;

#[test]
fn comparisons_follow_libgccs_conventions() {
    let one = 0x3ff0_0000_0000_0000u64;
    let two = 0x4000_0000_0000_0000u64;
    let nan = 0x7ff8_0000_0000_0000u64;
    assert_eq!(cmp_result(float::compare::<B64>(one, two), 1) as i32, -1);
    assert_eq!(cmp_result(float::compare::<B64>(two, one), 1) as i32, 1);
    assert_eq!(cmp_result(float::compare::<B64>(one, one), 1), 0);
    assert_eq!(cmp_result(float::compare::<B64>(one, nan), -1) as i32, -1);
    assert_eq!(float::add::<B64>(one, one, ENV).0, two);
    assert_eq!(
        float::to_signed::<B64>(0x3ff8_0000_0000_0000, 32, TRUNC).0,
        1
    );
}
