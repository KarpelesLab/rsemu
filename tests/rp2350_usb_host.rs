//! The `rp2350a` board as a USB **host**: TinyUSB's host stack on the
//! RP2350's own controller, with a modelled full-speed mouse plugged into the
//! board's socket.
//!
//! The firmware (`tests/fixtures/rp2350-sdk/usb_host.c`) does what any
//! TinyUSB host does — sees the connection, reads the device descriptor at
//! address zero, assigns an address, reads the configuration, binds its HID
//! class driver, and polls the interrupt endpoint — and prints what it finds
//! on UART0. The test moves the mouse and reads the reports back there.
//!
//! Runs when `RSEMU_RP2350_DIR` names the fetched corpus:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_usb_host -- --nocapture
//! ```

#![cfg(all(feature = "machine-rp2350a", feature = "dev-usb-hid"))]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::bus::usb::{Speed, UsbBus, buses};
use rsemu::core::clock::GlobalTime;
use rsemu::dev::usb::hid::HidMouse;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    Some(PathBuf::from(dir))
}

struct Rig {
    machine: Machine,
    console: Arc<CharPort>,
    bus: Arc<UsbBus>,
    uart: String,
}

/// The catalog's `rp2350a` running the host firmware, its socket empty.
fn rig() -> Option<Rig> {
    let dir = corpus()?;
    let firmware = std::fs::read(dir.join("build-sdk/usb_host.bin"))
        .unwrap_or_else(|e| panic!("usb_host.bin: {e} (rerun scripts/fetch-testdata.sh rp2350)"));
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    // The board's socket is port 0 of the bus the machine file calls `usb`.
    let bus = buses::open(&options.realize.hosts, "usb", 1).expect("the board's USB bus");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    Some(Rig {
        machine,
        console,
        bus,
        uart: String::new(),
    })
}

impl Rig {
    /// Run until `needle` has been printed since `from`, or `ms` have passed.
    fn run_until(&mut self, from: usize, needle: &str, ms: u64) -> bool {
        for _ in 0..ms {
            if self.uart[from..].contains(needle) {
                return true;
            }
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            self.uart
                .push_str(&String::from_utf8_lossy(&self.console.drain()));
        }
        self.uart[from..].contains(needle)
    }
}

/// A full-speed mouse: the controller's PHY is USB 1.1.
fn mouse() -> HidMouse {
    HidMouse::new_detached_at_speed(0x1234, 0x5678, Speed::Full)
}

#[test]
fn tinyusb_enumerates_a_mouse_and_reads_its_reports() {
    let Some(mut rig) = rig() else {
        return;
    };
    assert!(rig.run_until(0, "ready\r\n", 2_000), "uart: {:?}", rig.uart);
    // An empty socket: the stack is up and has found nothing.
    rig.run_until(0, "mount", 50);
    assert!(!rig.uart.contains("mount"), "uart: {:?}", rig.uart);

    // Plug the mouse in.
    let mouse = mouse();
    rig.bus.attach(0, mouse.device()).expect("an empty socket");
    assert!(
        rig.run_until(0, "hid 1.0 protocol", 3_000),
        "TinyUSB never bound its HID driver\nuart: {:?}",
        rig.uart
    );
    // TinyUSB mounts the HID interface before the device; each line takes
    // its time on UART0, so wait for the second whole.
    assert!(
        rig.run_until(0, "mount 1 1234:5678\r\n", 200),
        "uart: {:?}",
        rig.uart
    );
    // Boot-protocol mouse is interface protocol 2 (HID 1.11 §4.3).
    assert!(
        rig.uart.contains("hid 1.0 protocol 2 descriptor"),
        "uart: {:?}",
        rig.uart
    );

    // Nothing has moved: the interrupt endpoint NAKs and nothing is printed.
    let mark = rig.uart.len();
    rig.run_until(mark, "report", 50);
    assert!(!rig.uart[mark..].contains("report"), "{:?}", rig.uart);

    // Move it, twice, and read both reports where the firmware printed them.
    mouse.motion(5, -3, 0b001);
    assert!(
        rig.run_until(mark, "report 01 05 fd\r\n", 200),
        "uart: {:?}",
        rig.uart
    );
    let mark = rig.uart.len();
    mouse.motion(-128, 127, 0b110);
    assert!(
        rig.run_until(mark, "report 06 80 7f\r\n", 200),
        "uart: {:?}",
        rig.uart
    );

    // Pull the cable.
    let mark = rig.uart.len();
    rig.bus.detach(0);
    assert!(
        rig.run_until(mark, "unmount 1\r\n", 1_000),
        "uart: {:?}",
        rig.uart
    );
}

/// A machine with a transfer schedule running — frames, an interrupt
/// endpoint being polled — resumes from its snapshot in a fresh machine with
/// the same mouse plugged into it.
#[test]
fn a_snapshot_of_a_running_host_resumes_on_a_fresh_board() {
    let Some(mut first) = rig() else {
        return;
    };
    let mouse_a = mouse();
    first.bus.attach(0, mouse_a.device()).expect("empty");
    assert!(
        first.run_until(0, "hid 1.0 protocol", 5_000),
        "uart: {:?}",
        first.uart
    );
    let snapshot = first.machine.save().expect("it saves");

    let mut second = rig().expect("the corpus was there a moment ago");
    let mouse_b = mouse();
    second.bus.attach(0, mouse_b.device()).expect("empty");
    second.machine.load(&snapshot).expect("it loads");
    assert_eq!(
        second.machine.save().expect("it saves"),
        snapshot,
        "a loaded machine saves what it was given"
    );
    // The mouse is not the board's state: the second one is a mouse that
    // was never enumerated, so put it where the first one is — addressed and
    // configured — the way a host would, before the firmware polls it.
    use rsemu::bus::usb::host::{ControlTransfer, set_address, set_configuration};
    use rsemu::bus::usb::{DeviceAddress, Progress};
    for (address, setup) in [
        (DeviceAddress::DEFAULT, set_address(DeviceAddress(1))),
        (DeviceAddress(1), set_configuration(1)),
    ] {
        let mut xfer = ControlTransfer::host_to_device(setup, &[]);
        while !xfer.step(&second.bus, address, 64).is_finished() {}
        assert_eq!(xfer.step(&second.bus, address, 64), Progress::Done);
    }

    for (rig, mouse) in [(&mut first, &mouse_a), (&mut second, &mouse_b)] {
        let mark = rig.uart.len();
        mouse.motion(1, 2, 0);
        assert!(
            rig.run_until(mark, "report 00 01 02\r\n", 200),
            "uart: {:?}",
            rig.uart
        );
    }
}
