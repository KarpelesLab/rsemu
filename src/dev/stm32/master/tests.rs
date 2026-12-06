use super::*;

#[test]
fn reset_is_non_secure_and_unprivileged_and_set_carries_through() {
    let m = MasterAttrs::new();
    let a = m.apply(MemAttrs::DEFAULT.with_secure(true).with_privileged(true));
    assert!(!a.secure && !a.privileged);
    m.set(true, false);
    let a = m.apply(MemAttrs::DEFAULT);
    assert!(a.secure && !a.privileged);
}
