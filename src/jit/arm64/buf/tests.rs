use super::*;

#[test]
fn a_buffer_maps_writes_and_executes() {
    let mut buf = CodeBuf::new(GRANULE).expect("mmap");
    let at = buf.push(&identity_stub()).expect("it fits");
    assert_eq!(at, 0);
    // SAFETY: `at` names the first byte of `identity_stub`, pushed in this
    // generation, which is `mov w0, w0; ret` — a function of exactly this
    // signature that dereferences nothing and returns its first argument.
    let f = unsafe { buf.entry(at) }.expect("mprotect");
    // SAFETY: as above; the stub does not dereference its argument.
    let got = unsafe { f(0x1234 as *mut core::ffi::c_void) };
    assert_eq!(got, 0x1234);
}

#[test]
fn a_buffer_is_never_writable_and_executable_at_once() {
    let mut buf = CodeBuf::new(GRANULE).expect("mmap");
    assert_eq!(buf.open, None, "a fresh mapping is wholly executable");
    let at = buf.push(&identity_stub()).expect("it fits");
    assert_eq!(
        buf.open,
        Some((0, GRANULE)),
        "and a push opens its own granule"
    );
    // SAFETY: as in the test above.
    let _ = unsafe { buf.entry(at) }.expect("mprotect");
    assert_eq!(buf.open, None, "handing out an address seals it again");
    buf.push(&identity_stub()).expect("it fits");
    assert_eq!(buf.open, Some((0, GRANULE)));
}

#[test]
fn a_compile_then_run_pair_flips_twice_and_synchronises_once() {
    // The x86 backend asserts the flip count for a cost it measured. This
    // asserts the flip count *and* the maintenance count, because the
    // second is the one this host adds: a sequence run per push, or per
    // entry, would still be correct and would put a loop over the whole
    // buffer on the hot path.
    let mut buf = CodeBuf::new(16 * GRANULE).expect("mmap");
    let at = buf.push(&identity_stub()).expect("it fits");
    // SAFETY: as in the first test.
    let _ = unsafe { buf.entry(at) }.expect("mprotect");
    assert_eq!(buf.flips(), 2, "one to open the window, one to seal it");
    assert_eq!(buf.syncs(), 1, "one maintenance sequence, at the seal");
    // Running the same code again asks for neither: nothing is open and
    // nothing is dirty.
    // SAFETY: as above.
    let _ = unsafe { buf.entry(at) }.expect("mprotect");
    assert_eq!(buf.flips(), 2, "a second run of compiled code is free");
    assert_eq!(buf.syncs(), 1);
}

#[test]
fn a_push_past_the_open_window_moves_it_rather_than_writing_outside_it() {
    // Getting this wrong writes into `PROT_READ|PROT_EXEC` memory, which
    // is a `SIGSEGV` and not an assertion — so the bytes are read back
    // afterwards, and the flip count pins that the old window was sealed
    // rather than merely forgotten.
    let mut buf = CodeBuf::new(4 * GRANULE).expect("mmap");
    buf.push(&[0xcc]).expect("it fits");
    assert_eq!(buf.open, Some((0, GRANULE)));
    let before = buf.flips();
    let big = alloc::vec![0x1fu8; 2 * GRANULE as usize];
    let at = buf.push(&big).expect("it fits");
    assert_eq!(at, 1);
    assert_eq!(buf.open, Some((0, 3 * GRANULE)), "the window moved");
    assert_eq!(
        buf.flips(),
        before + 2,
        "one flip to seal the old window and one to open the new"
    );
    // SAFETY: reading back bytes this buffer owns, inside `used`, through
    // a shared slice of the mapping — which is `PROT_READ` in either
    // state, so the read is valid whatever the window is doing.
    let seen = unsafe { core::slice::from_raw_parts(buf.addr as *const u8, buf.used as usize) };
    assert_eq!(seen[0], 0xcc, "the first push survived the window move");
    assert!(seen[1..].iter().all(|b| *b == 0x1f));
}

#[test]
fn a_full_buffer_refuses_rather_than_growing() {
    let mut buf = CodeBuf::new(GRANULE).expect("mmap");
    let big = alloc::vec![0u8; GRANULE as usize];
    assert_eq!(buf.push(&big), Some(0));
    assert_eq!(buf.push(&[0]), None);
    let before = buf.generation();
    buf.reset();
    assert_eq!(buf.generation(), before + 1);
    assert_eq!(buf.push(&[0]), Some(0));
}

#[test]
fn an_offset_past_the_end_has_no_entry_point() {
    let mut buf = CodeBuf::new(GRANULE).expect("mmap");
    buf.push(&identity_stub()).expect("it fits");
    // SAFETY: the call refuses before forming a pointer, so the obligation
    // is discharged vacuously — which is what the assertion checks.
    assert!(unsafe { buf.entry(99) }.is_none());
}

#[test]
fn the_cache_geometry_is_read_rather_than_assumed() {
    let ctr = Ctr::read();
    // Both line sizes are a power of two of at least four bytes: the
    // register holds a log2 of a count of words, so anything else means
    // the field was decoded wrong.
    assert!(ctr.dline >= 4 && ctr.dline.is_power_of_two());
    assert!(ctr.iline >= 4 && ctr.iline.is_power_of_two());
    assert!(ctr.dline <= 2048 && ctr.iline <= 2048);
}
