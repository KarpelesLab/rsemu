use super::*;

fn syscon() -> Syscon {
    Syscon::with_signal(Arc::new(Signal::new()), "test".to_string())
}

fn poke(s: &Syscon, value: u32) {
    s.regs
        .write(0, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

#[test]
fn the_magic_values_are_the_three_requests() {
    let s = syscon();
    poke(&s, u32::from(CMD_PASS));
    assert_eq!(s.signal().take(), Some(Request::Poweroff));

    poke(&s, u32::from(CMD_RESET));
    assert_eq!(s.signal().take(), Some(Request::Reboot));

    poke(&s, (0xbeefu32 << 16) | u32::from(CMD_FAIL));
    assert_eq!(s.signal().take(), Some(Request::Fail(0xbeef)));
}

#[test]
fn an_unrecognised_command_does_nothing() {
    let s = syscon();
    poke(&s, 0x1234);
    assert_eq!(s.signal().peek(), None);
}

#[test]
fn the_first_request_wins() {
    // A shutdown path that writes the register twice must not have its
    // reason overwritten by its own second write.
    let s = syscon();
    poke(&s, (7u32 << 16) | u32::from(CMD_FAIL));
    poke(&s, u32::from(CMD_PASS));
    assert_eq!(s.signal().peek(), Some(Request::Fail(7)));
}

#[test]
fn a_debug_write_is_refused_and_a_read_is_zero() {
    let s = syscon();
    assert!(
        s.regs
            .write(0, &u32::from(CMD_PASS).to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(s.signal().peek(), None);
    let mut bytes = [0xffu8; 4];
    s.regs.read(0, &mut bytes, MemAttrs::DEBUG).unwrap();
    assert_eq!(bytes, [0; 4]);
}

#[test]
fn only_an_aligned_word_at_offset_zero_is_a_command() {
    let s = syscon();
    assert!(s.regs.write(4, &[0u8; 4], MemAttrs::DEFAULT).is_err());
    assert!(s.regs.write(0, &[0u8; 2], MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_name_reaches_the_same_signal_from_both_ends() {
    let hosts = crate::core::HostObjects::new();
    let device_end = signals::open(&hosts, "power").unwrap();
    let host_end = signals::open(&hosts, "power").unwrap();
    device_end.raise(Request::Poweroff);
    assert_eq!(host_end.take(), Some(Request::Poweroff));
    assert_eq!(signals::names(&hosts), ["power"]);
    assert!(signals::close(&hosts, "power"));
    assert!(signals::get(&hosts, "power").unwrap().is_none());

    // And `power` in another build is another signal, so two boards can
    // both name it without one powering the other off.
    let elsewhere = crate::core::HostObjects::new();
    let other = signals::open(&elsewhere, "power").unwrap();
    assert!(!alloc::sync::Arc::ptr_eq(&device_end, &other));
}

#[test]
fn a_cold_reset_clears_a_pending_request_and_a_warm_one_does_not() {
    let s = syscon();
    poke(&s, u32::from(CMD_RESET));
    s.reset(ResetKind::Warm);
    assert_eq!(
        s.signal().peek(),
        Some(Request::Reboot),
        "the reboot stands"
    );
    s.reset(ResetKind::Cold);
    assert_eq!(s.signal().peek(), None);
}
