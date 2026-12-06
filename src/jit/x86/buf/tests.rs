use super::*;

#[test]
fn a_buffer_maps_writes_and_executes() {
    let mut buf = CodeBuf::new(4096).expect("mmap");
    let at = buf.push(&identity_stub()).expect("it fits");
    assert_eq!(at, 0);
    // SAFETY: `at` names the first byte of `identity_stub`, pushed in this
    // generation, which is `mov eax, edi; ret` — a function of exactly this
    // signature that dereferences nothing and returns its first argument.
    let f = unsafe { buf.entry(at) }.expect("mprotect");
    // SAFETY: as above; the stub does not dereference its argument.
    let got = unsafe { f(0x1234 as *mut core::ffi::c_void) };
    assert_eq!(got, 0x1234);
}

#[test]
fn a_buffer_is_never_writable_and_executable_at_once() {
    let mut buf = CodeBuf::new(4096).expect("mmap");
    assert_eq!(buf.open, None, "a fresh mapping is wholly executable");
    let at = buf.push(&identity_stub()).expect("it fits");
    assert_eq!(buf.open, Some((0, PAGE)), "and a push opens its own page");
    // SAFETY: as in the test above.
    let _ = unsafe { buf.entry(at) }.expect("mprotect");
    assert_eq!(buf.open, None, "handing out an address seals it again");
    // and writing again takes it back, rather than widening.
    buf.push(&identity_stub()).expect("it fits");
    assert_eq!(buf.open, Some((0, PAGE)));
}

#[test]
fn a_window_covers_the_pages_it_writes_and_no_others() {
    // Sixteen pages, a push that starts on page 0 and ends on page 1, and
    // the window must be both of them and nothing beyond.
    let mut buf = CodeBuf::new(16 * PAGE).expect("mmap");
    let big = alloc::vec![0x90u8; PAGE as usize + 8];
    assert_eq!(buf.push(&big), Some(0));
    assert_eq!(buf.open, Some((0, 2 * PAGE)));
    // A second push lands inside the page the first one left open, so it
    // costs no flip at all.
    let before = buf.flips();
    buf.push(&[0x90]).expect("it fits");
    assert_eq!(buf.flips(), before, "an append inside the window is free");
    assert_eq!(buf.open, Some((0, 2 * PAGE)));
}

#[test]
fn a_push_past_the_open_window_moves_it_rather_than_writing_outside_it() {
    // The other branch of `open`, and the one that is a fault rather than
    // a slow path if it is wrong: a push that reaches past the pages a
    // previous push made writable must seal those and open the ones it
    // actually needs. Getting it wrong writes into `PROT_READ|PROT_EXEC`
    // memory, which is a `SIGSEGV` and not an assertion — so the bytes are
    // read back afterwards, and the flip count pins that the old window
    // was sealed rather than merely forgotten.
    let mut buf = CodeBuf::new(16 * PAGE).expect("mmap");
    buf.push(&[0xcc]).expect("it fits");
    assert_eq!(buf.open, Some((0, PAGE)));
    let before = buf.flips();
    // Two pages' worth, starting on page 0: the window has to grow past
    // where it is, and the pages beyond it are executable right now.
    let big = alloc::vec![0x90u8; 2 * PAGE as usize];
    let at = buf.push(&big).expect("it fits");
    assert_eq!(at, 1);
    assert_eq!(buf.open, Some((0, 3 * PAGE)), "the window moved");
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
    assert!(
        seen[1..].iter().all(|b| *b == 0x90),
        "and the second one landed"
    );
}

#[test]
fn a_compile_then_run_pair_flips_two_page_sized_ranges() {
    // The regression this window exists for: the flip used to be over the
    // whole mapping, which on the 256 MiB buffer a Linux guest asks for
    // cost 144 µs a block — more than the code generation it protected.
    // What is asserted is the *count* and the *size*, because a change
    // that widened the range again would still pass a correctness test.
    let mut buf = CodeBuf::new(64 * PAGE).expect("mmap");
    let at = buf.push(&identity_stub()).expect("it fits");
    // SAFETY: as in the first test.
    let _ = unsafe { buf.entry(at) }.expect("mprotect");
    assert_eq!(buf.flips(), 2, "one to open the window, one to seal it");
    // Running the same code again asks for no flip: nothing is open.
    // SAFETY: as above.
    let _ = unsafe { buf.entry(at) }.expect("mprotect");
    assert_eq!(buf.flips(), 2, "a second run of compiled code is free");
}

#[test]
fn a_full_buffer_refuses_rather_than_growing() {
    let mut buf = CodeBuf::new(4096).expect("mmap");
    let big = alloc::vec![0x90u8; 4096];
    assert_eq!(buf.push(&big), Some(0));
    assert_eq!(buf.push(&[0x90]), None);
    // A reset is the whole invalidation story, and it is visible.
    let before = buf.generation();
    buf.reset();
    assert_eq!(buf.generation(), before + 1);
    assert_eq!(buf.push(&[0x90]), Some(0));
}

#[test]
fn an_offset_past_the_end_has_no_entry_point() {
    let mut buf = CodeBuf::new(4096).expect("mmap");
    buf.push(&identity_stub()).expect("it fits");
    // SAFETY: the call refuses before forming a pointer, so the obligation
    // is discharged vacuously — which is what the assertion checks.
    assert!(unsafe { buf.entry(99) }.is_none());
}
