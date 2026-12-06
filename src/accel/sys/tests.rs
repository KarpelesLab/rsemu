use super::*;
use alloc::string::ToString;

#[test]
fn a_path_without_a_terminator_is_refused_before_the_syscall() {
    assert_eq!(open(b"/dev/null", O_RDWR).unwrap_err(), Errno::EINVAL);
}

#[test]
fn an_anonymous_mapping_is_page_aligned() {
    let m = map_anonymous(2 * PAGE_SIZE).expect("anonymous mmap");
    assert_eq!(m.addr() % PAGE_SIZE, 0);
    assert_eq!(m.len(), 2 * PAGE_SIZE);
    assert!(!m.is_empty());
}

#[test]
fn an_unaligned_length_is_refused_before_the_syscall() {
    assert_eq!(map_anonymous(1).unwrap_err(), Errno::EINVAL);
    assert_eq!(map_anonymous(0).unwrap_err(), Errno::EINVAL);
}

#[test]
fn errnos_name_themselves() {
    assert_eq!(Errno::EINTR.to_string(), "EINTR");
    assert_eq!(Errno(1234).to_string(), "errno 1234");
    assert!(Errno::ENOENT.is_unavailable());
    assert!(Errno::EACCES.is_unavailable());
    assert!(!Errno::EINVAL.is_unavailable());
}

#[test]
fn a_negative_return_in_the_errno_window_is_an_error() {
    assert_eq!(decode(-2), Err(Errno::ENOENT));
    assert_eq!(decode(0), Ok(0));
    assert_eq!(decode(7), Ok(7));
    // A large negative value is an address, not an errno: `mmap` may
    // legitimately return one in the top half of the address space, and a
    // stub that tested `ret < 0` would turn it into a spurious failure.
    assert_eq!(decode(-4096), Ok(-4096));
}

#[test]
fn opening_a_file_that_is_not_there_says_so() {
    assert_eq!(
        open(b"/nonexistent/rsemu/accel\0", O_RDWR).unwrap_err(),
        Errno::ENOENT
    );
}

#[test]
fn a_descriptor_round_trips_through_a_real_open() {
    let fd = open(b"/dev/null\0", O_RDWR | O_CLOEXEC).expect("/dev/null opens");
    assert!(fd.raw() >= 0);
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
    assert_eq!(timer.arm(0), Err(Errno::EINVAL));
}

/// A signal number the kernel will not take is an error rather than a
/// timer that never fires.
#[test]
fn an_impossible_signal_is_refused_by_the_kernel() {
    assert_eq!(
        IntervalTimer::for_this_thread(1234).map(|_| ()),
        Err(Errno::EINVAL)
    );
}
