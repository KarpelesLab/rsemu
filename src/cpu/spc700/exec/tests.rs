use super::*;

/// Flat 64 KiB, counting nothing — `Core::step`'s return is the count.
struct Flat([u8; 0x10000]);

impl Bus for Flat {
    fn read(&mut self, addr: u16) -> u8 {
        self.0[addr as usize]
    }
    fn write(&mut self, addr: u16, value: u8) {
        self.0[addr as usize] = value;
    }
    fn idle(&mut self) {}
}

fn run(code: &[u8], setup: impl FnOnce(&mut Regs)) -> (Core, alloc::boxed::Box<Flat>, u64) {
    let mut bus = alloc::boxed::Box::new(Flat([0; 0x10000]));
    bus.0[0x200..0x200 + code.len()].copy_from_slice(code);
    let mut core = Core::new();
    core.mode = Mode::Running;
    core.regs.pc = 0x200;
    setup(&mut core.regs);
    let n = core.step(&mut *bus);
    (core, bus, n)
}

#[test]
fn div_overflow_follows_the_documented_closed_form() {
    // $FFFF / 1: the quotient does not fit and the hardware says so.
    let (core, _, n) = run(&[0x9e], |r| {
        r.a = 0xff;
        r.y = 0xff;
        r.x = 0x01;
    });
    assert_eq!(n, 12);
    assert!(core.regs.psw & flags::V != 0);
    // Ordinary case: 1000 / 7 = 142 r 6.
    let (core, _, _) = run(&[0x9e], |r| {
        r.a = 0xe8;
        r.y = 0x03;
        r.x = 7;
    });
    assert_eq!((core.regs.a, core.regs.y), (142, 6));
}

#[test]
fn mul_takes_nine_cycles_and_flags_from_y() {
    let (core, _, n) = run(&[0xcf], |r| {
        r.a = 0x10;
        r.y = 0x10;
    });
    assert_eq!(n, 9);
    assert_eq!(core.regs.y, 0x01);
    assert_eq!(core.regs.a, 0x00);
    assert_eq!(core.regs.psw & flags::Z, 0, "Z comes from Y, which is 1");
}

#[test]
fn the_direct_page_follows_p() {
    let (_, bus, _) = run(&[0xc4, 0x10], |r| {
        r.a = 0x5a;
        r.psw = flags::P;
    });
    assert_eq!(bus.0[0x110], 0x5a);
    assert_eq!(bus.0[0x010], 0x00);
}

#[test]
fn sleep_halts_and_keeps_the_clock_running() {
    let mut bus = alloc::boxed::Box::new(Flat([0; 0x10000]));
    bus.0[0x200] = 0xef;
    let mut core = Core::new();
    core.mode = Mode::Running;
    core.regs.pc = 0x200;
    assert_eq!(core.step(&mut *bus), 3);
    assert_eq!(core.mode, Mode::Sleeping);
    assert_eq!(core.step(&mut *bus), 2);
    assert_eq!(core.regs.pc, 0x201);
}

#[test]
fn reset_loads_the_vector() {
    let mut bus = alloc::boxed::Box::new(Flat([0; 0x10000]));
    bus.0[0xfffe] = 0xc0;
    bus.0[0xffff] = 0xff;
    let mut core = Core::new();
    core.step(&mut *bus);
    assert_eq!(core.regs.pc, 0xffc0);
    assert_eq!(core.mode, Mode::Running);
}
