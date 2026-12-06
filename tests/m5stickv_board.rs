//! The `m5stickv` board's own wiring, without firmware: the A and B buttons
//! reach their pads, the panel is the StickV's 135x240 glass, and the AXP192
//! answers on I2C0. `tests/k210_krux.rs` boots Krux on it.

#![cfg(feature = "machine-m5stickv")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::Scanout;
use rsemu::host::display::panel::capture;
use rsemu::machine::catalog;

const FPIOA: u64 = 0x502b_0000;
/// `io[n].pad_di`: the level on the pad.
const PAD_DI: u64 = 1 << 31;
/// I2C0 (SDK `platform.h`) and the DW_apb_i2c registers it is.
const I2C0: u64 = 0x5028_0000;

#[test]
fn the_buttons_reach_io36_and_io37_and_the_panel_is_the_sticks() {
    let entry = catalog::machine("m5stickv").expect("this build ships the board");
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    capture::install(&mut options).unwrap();
    let registry = catalog::registry().unwrap();
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("m5stickv does not realize: {e}"));
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");
    let info = picture.info();
    assert_eq!((info.width, info.height), (135, 240));

    let keys = rsemu::dev::keypad::keys::get(&options.realize.hosts, "keypad")
        .unwrap()
        .expect("the buttons");
    let pad = |m: &rsemu::machine::Machine, n: u64| {
        m.space("mem")
            .unwrap()
            .read(FPIOA + 4 * n, Width::U32, MemAttrs::DEBUG)
            .unwrap()
            & PAD_DI
    };
    m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
    assert_ne!(pad(&m, 36), 0, "A idles high on its pull-up");
    assert_ne!(pad(&m, 37), 0, "B too");
    for (key, n, other) in [("A", 36, 37), ("B", 37, 36)] {
        assert!(keys.press(key, true));
        m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
        assert_eq!(pad(&m, n), 0, "{key} pulls IO{n} to ground");
        assert_ne!(pad(&m, other), 0);
        keys.press(key, false);
        m.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
        assert_ne!(pad(&m, n), 0);
    }
}

#[test]
fn the_axp192_answers_on_i2c0_at_0x34() {
    // DW_apb_i2c from the outside, as the SDK's `i2c_init` and
    // `i2c_recv_data` program it: master, 7-bit, target 0x34; write a
    // register number (`12h`, the output enables), then a read command, and
    // the byte arrives in the RX FIFO.
    let entry = catalog::machine("m5stickv").unwrap();
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    let registry = catalog::registry().unwrap();
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options).unwrap();
    let w = |m: &rsemu::machine::Machine, off: u64, v: u64| {
        m.space("mem")
            .unwrap()
            .write(I2C0 + off, Width::U32, v, MemAttrs::DEFAULT)
            .unwrap();
    };
    w(&m, 0x6c, 0); // IC_ENABLE
    w(&m, 0x00, 0x63); // IC_CON: master, fast, restart, slave disabled
    w(&m, 0x04, 0x34); // IC_TAR
    w(&m, 0x6c, 1);
    w(&m, 0x10, 0x12); // DATA_CMD: the register
    w(&m, 0x10, 0x100 | 0x200); // a read, then STOP
    m.run_for(GlobalTime::from_nanos(2_000_000)).unwrap();
    let r = |m: &rsemu::machine::Machine, off: u64| {
        m.space("mem")
            .unwrap()
            .read(I2C0 + off, Width::U32, MemAttrs::DEBUG)
            .unwrap()
    };
    assert_eq!(r(&m, 0x78), 1, "IC_RXFLR: the PMU answered");
    assert_eq!(r(&m, 0x80), 0, "IC_TX_ABRT_SOURCE: no NACK");
}
