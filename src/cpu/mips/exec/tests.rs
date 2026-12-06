use super::*;

#[test]
fn division_by_zero_does_not_trap_and_has_defined_results() {
    assert_eq!(divide_signed(7, 0), (7, 0xffff_ffff));
    assert_eq!(divide_signed(-7, 0), ((-7i32) as u32, 1));
    assert_eq!(divide_signed(0, 0), (0, 0xffff_ffff));
    assert_eq!(divide_unsigned(7, 0), (7, 0xffff_ffff));
    assert_eq!(divide_unsigned(0, 0), (0, 0xffff_ffff));
}

#[test]
fn the_one_overflowing_division_has_a_defined_result() {
    // -2^31 / -1 does not fit in 32 bits. The hardware leaves the dividend
    // in LO and zero in HI rather than faulting, so a model that used
    // Rust's `/` here would panic in debug and produce a different answer
    // in release — exactly the profile dependence CLAUDE.md forbids.
    assert_eq!(divide_signed(i32::MIN, -1), (0, 0x8000_0000));
    assert_eq!(divide_signed(i32::MIN, 1), (0, 0x8000_0000));
}

#[test]
fn ordinary_division_truncates_towards_zero() {
    assert_eq!(divide_signed(7, 2), (1, 3));
    assert_eq!(divide_signed(-7, 2), ((-1i32) as u32, (-3i32) as u32));
    assert_eq!(divide_signed(7, -2), (1, (-3i32) as u32));
    assert_eq!(divide_unsigned(7, 2), (1, 3));
}

#[test]
fn overflow_is_signed_and_the_unsigned_forms_do_not_check_it() {
    assert!(checked_add(0x7fff_ffff, 1).is_err());
    assert_eq!(checked_add(0xffff_ffff, 1), Ok(0));
    assert!(checked_sub(0x8000_0000, 1).is_err());
    assert_eq!(checked_sub(0, 1), Ok(0xffff_ffff));
}
