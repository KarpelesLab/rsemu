use super::*;
use crate::core::space::{RamStore, Region};
use crate::host::chardev::CharPort;

fn rig(ready: Option<(u64, Option<u32>)>) -> (LinuxPrintk, Arc<AddressSpace>, Arc<CharPort>) {
    let space = Arc::new(AddressSpace::new("mem", 32));
    let ram = Arc::new(RamStore::new(0x10000));
    space.topology().map(Region::ram("ram", ram), 0).unwrap();
    let port = Arc::new(CharPort::new());
    let layout = Layout {
        stub: 0x1000,
        stub_va: 0x1000,
        vprintk: 0x2000,
        tramp: 0x3000,
        tramp_va: 0x3000,
        log_buf: 0x8000,
        log_end: 0x7000,
        log_len: 0x100,
        ready,
        write: Some((0x7200, 0x2400)),
    };
    let tap = LinuxPrintk::with_port(layout, Arc::clone(&port) as Arc<dyn CharDevice>);
    *tap.space.lock() = Some(Arc::downgrade(&space));
    (tap, space, port)
}

fn w(space: &AddressSpace, a: u64, v: u32) {
    space
        .write(a, Width::U32, u64::from(v), MemAttrs::DEBUG)
        .unwrap();
}

fn r(space: &AddressSpace, a: u64) -> u32 {
    space.read(a, Width::U32, MemAttrs::DEBUG).unwrap() as u32
}

fn log(space: &AddressSpace, end: &mut u32, text: &[u8]) {
    for b in text {
        space
            .write(
                0x8000 + u64::from(*end & 0xff),
                Width::U8,
                u64::from(*b),
                MemAttrs::DEBUG,
            )
            .unwrap();
        *end += 1;
    }
    w(space, 0x7000, *end);
}

#[test]
fn the_stub_is_patched_once_it_appears_and_the_ring_streams_out() {
    let (tap, space, port) = rig(None);
    tap.poll();
    assert_eq!(r(&space, 0x1000), 0, "nothing to patch yet");
    w(&space, 0x1000, STUB[0]);
    w(&space, 0x1004, STUB[1]);
    tap.poll();
    assert_eq!(r(&space, 0x1000), branch(0x1000, 0x3000, false));
    assert_eq!(
        r(&space, 0x3010),
        branch(0x3010, 0x2000, true),
        "bl vprintk"
    );
    let mut end = 0;
    log(&space, &mut end, b"<6>hello\n");
    tap.poll();
    assert_eq!(port.drain(), b"<6>hello\n");
    tap.poll();
    assert!(port.drain().is_empty(), "nothing new, nothing sent");
}

#[test]
fn a_ready_word_holds_the_patch_back() {
    let (tap, space, _) = rig(Some((0x7100, Some(0x4000))));
    w(&space, 0x1000, STUB[0]);
    w(&space, 0x1004, STUB[1]);
    tap.poll();
    assert_eq!(r(&space, 0x1000), STUB[0], "not ready");
    w(&space, 0x7100, 0x4000);
    tap.poll();
    assert_eq!(r(&space, 0x1000), branch(0x1000, 0x3000, false));
}

#[test]
fn a_reloaded_stub_is_patched_again() {
    let (tap, space, _) = rig(None);
    w(&space, 0x1000, STUB[0]);
    w(&space, 0x1004, STUB[1]);
    tap.poll();
    assert!(tap.state.lock().patched);
    w(&space, 0x1000, STUB[0]);
    tap.poll();
    assert_eq!(
        r(&space, 0x1000),
        branch(0x1000, 0x3000, false),
        "the kernel came back"
    );
}

#[test]
fn a_ready_word_alone_waits_for_it_to_move_and_a_reset_disarms() {
    let (tap, space, _) = rig(Some((0x7000, None)));
    // A loader left bytes there: nonzero, but not the kernel's doing.
    w(&space, 0x7000, 0xdead);
    w(&space, 0x1000, STUB[0]);
    w(&space, 0x1004, STUB[1]);
    tap.poll();
    tap.poll();
    assert_eq!(r(&space, 0x1000), STUB[0], "still the image as loaded");
    w(&space, 0x7000, 0xdeae);
    tap.poll();
    assert!(tap.state.lock().patched, "the running kernel moved it");
    tap.reset(ResetKind::Warm);
    tap.poll();
    assert!(
        !tap.state.lock().patched,
        "the patched branch is not the stub: stays down"
    );
}

#[test]
fn a_trampoline_that_runs_off_the_address_space_is_a_property_error() {
    use crate::core::props::Value;
    let props = |tramp_va: u64, write: bool| {
        let mut p = Props::new()
            .with("port", Value::Str("console".into()))
            .with("stub", Value::Uint(0x1000))
            .with("vprintk", Value::Uint(0x2000))
            .with("tramp", Value::Uint(0x3000))
            .with("tramp-va", Value::Uint(tramp_va))
            .with("log-buf", Value::Uint(0x8000))
            .with("log-end", Value::Uint(0x7000));
        if write {
            p.insert("write-syscall", Value::Uint(0x7200));
            p.insert("sys-write", Value::Uint(0x2400));
        }
        p
    };
    // `tramp-va + 0x20` and the hook's `at + 32` used to be computed
    // unchecked at the first poll: a debug-build panic on a property.
    for (va, write) in [
        (u64::from(u32::MAX), true),
        (0xffff_ffa4, true),
        (0xffff_ffe4, false),
    ] {
        let err = LinuxPrintk::new(&props(va, write)).unwrap_err();
        assert!(
            matches!(&err, Error::Property(m) if m.contains("tramp-va")),
            "{va:#x}: {err:?}"
        );
    }
    // The last address that fits is accepted.
    for (va, write) in [(0xffff_ffa0, true), (0xffff_ffe0, false)] {
        LinuxPrintk::new(&props(va, write)).unwrap();
    }
}

#[test]
fn the_write_entry_is_pointed_at_the_hook() {
    let (tap, space, _) = rig(None);
    w(&space, 0x7200, 0x2400);
    w(&space, 0x1000, STUB[0]);
    w(&space, 0x1004, STUB[1]);
    tap.poll();
    assert_eq!(
        r(&space, 0x7200),
        0x3020,
        "write() now goes through the hook"
    );
    assert_eq!(
        r(&space, 0x3048),
        branch(0x3048, 0x2400, false),
        "and on to sys_write"
    );
    assert_eq!(
        r(&space, 0x3040),
        branch(0x3040, 0x1000, true),
        "via printk"
    );
    assert_eq!(r(&space, 0x304c), 0x3050, "with its format");
    assert_eq!(r(&space, 0x3050).to_le_bytes(), *b"<6>{");
}
