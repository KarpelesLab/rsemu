use super::*;
use alloc::string::ToString;

#[test]
fn unavailable_is_distinguishable_from_broken() {
    let missing = AccelError::Unavailable(sys::Errno::ENOENT);
    assert!(missing.is_unavailable());
    assert!(missing.to_string().contains("/dev/kvm"));

    let broken = AccelError::Sys {
        what: "KVM_RUN",
        errno: sys::Errno::EINVAL,
    };
    assert!(!broken.is_unavailable());
    assert_eq!(broken.to_string(), "KVM_RUN: EINVAL");
}

#[test]
fn a_deterministic_mode_is_refused_with_a_reason_a_person_can_read() {
    use crate::core::sched::ThreadingMode;
    let e = AccelError::Nondeterministic(ThreadingMode::Deterministic);
    let text = e.to_string();
    assert!(text.contains("deterministic"));
    assert!(text.contains("not"));
}

#[test]
fn an_accel_error_converts_into_the_crate_error() {
    let e: crate::core::Error = AccelError::Unsupported("no").into();
    assert!(matches!(e, crate::core::Error::Accel(_)));
}
