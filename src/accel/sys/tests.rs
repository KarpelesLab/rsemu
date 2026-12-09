use super::*;

#[test]
fn a_path_with_a_nul_is_refused_before_the_syscall() {
    assert_eq!(
        open_rw("/dev/null\0").unwrap_err().raw_os_error(),
        errno::EINVAL
    );
}

#[test]
fn an_anonymous_mapping_is_page_aligned() {
    let m = map_anonymous(2 * PAGE_SIZE).expect("anonymous mmap");
    assert_eq!(m.addr() % PAGE_SIZE, 0);
    assert_eq!(m.len(), 2 * PAGE_SIZE);
    assert!(!m.is_empty());
    // Zeroed, and writable through the atomic view.
    assert_eq!(m.load_le::<8>(0), Some([0; 8]));
    assert!(m.store_le(PAGE_SIZE, 0x1234_5678u32.to_le_bytes()));
    assert_eq!(
        m.load_le::<4>(PAGE_SIZE),
        Some(0x1234_5678u32.to_le_bytes())
    );
    assert_eq!(m.load_u8(2 * PAGE_SIZE), None);
}

#[test]
fn an_unaligned_length_is_refused_before_the_syscall() {
    assert_eq!(map_anonymous(1).unwrap_err(), os_err(errno::EINVAL));
    assert_eq!(map_anonymous(0).unwrap_err(), os_err(errno::EINVAL));
}

#[test]
fn the_unavailable_family_is_the_one_callers_skip_on() {
    assert!(is_unavailable(os_err(errno::ENOENT)));
    assert!(is_unavailable(os_err(errno::EACCES)));
    assert!(is_unavailable(os_err(errno::ENODEV)));
    assert!(!is_unavailable(os_err(errno::EINVAL)));
    assert!(!is_unavailable(os_err(errno::EINTR)));
}

#[test]
fn opening_a_file_that_is_not_there_says_so() {
    let err = open_rw("/nonexistent/rsemu/accel").unwrap_err();
    assert_eq!(err.raw_os_error(), errno::ENOENT);
    assert!(is_unavailable(err));
}

#[test]
fn a_descriptor_round_trips_through_a_real_open() {
    let fd = open_rw("/dev/null").expect("/dev/null opens");
    assert!(fd.as_raw() >= 0);
}

/// `/dev/null` has no `ioctl`s, so any request is `ENOTTY` — which proves the
/// call reached the kernel on the right descriptor and that the error came
/// back as the raw number.
#[test]
#[allow(unsafe_code)]
fn an_unknown_ioctl_is_enotty() {
    let fd = open_rw("/dev/null").expect("/dev/null opens");
    // SAFETY: `KVM_GET_API_VERSION` takes no argument, and on a descriptor
    // that is not KVM's it is refused before anything is read.
    let err = unsafe { ioctl(&fd, 0xAE00, core::ptr::null_mut()) }.unwrap_err();
    assert_eq!(err.raw_os_error(), errno::ENOTTY);
}

/// The transcription is right if the kernel accepts it, and the only way
/// to find out is to ask. `SIGEV_THREAD_ID` with a bad `_tid` is refused
/// with `EINVAL`, so a timer that is created at all is one whose structure
/// the kernel read the way this file laid it out.
#[test]
fn a_per_thread_timer_is_created_armed_and_deleted() {
    assert!(thread_id() > 0, "gettid never fails");
    // 36 is `Signal::PREEMPT`; this test does not install a disposition
    // for it and does not arm long enough to be delivered before the
    // disarm below, so nothing reaches the default action.
    let timer = IntervalTimer::for_this_thread(36).expect("timer_create");
    // An hour, so it cannot fire inside this test whatever the host is
    // doing, and then off again.
    assert_eq!(timer.arm(3_600_000_000_000), Ok(()));
    assert_eq!(timer.disarm(), Ok(()));
    // Idempotent, which is what the `Hold` guard relies on.
    assert_eq!(timer.disarm(), Ok(()));
    // And the drop deletes it; a second delete of the same id would be
    // `EINVAL`, which is why `IntervalTimer` is neither `Copy` nor `Clone`.
}

/// A zero interval means *never* to the kernel and *no bound* to a caller,
/// which are opposite things. Refused before the syscall rather than
/// turned into a timer that silently does nothing.
#[test]
fn a_zero_interval_is_refused_before_the_syscall() {
    let timer = IntervalTimer::for_this_thread(36).expect("timer_create");
    assert_eq!(timer.arm(0), Err(os_err(errno::EINVAL)));
}

/// A signal number the kernel will not take is an error rather than a
/// timer that never fires.
#[test]
fn an_impossible_signal_is_refused_by_the_kernel() {
    assert_eq!(
        IntervalTimer::for_this_thread(1234).map(|_| ()),
        Err(os_err(errno::EINVAL))
    );
}
