//! The `rp2350a` board as a USB device: pico-sdk's stdio over USB, which is
//! TinyUSB's CDC-ACM stack on the RP2350's own controller, enumerated and
//! talked to by a host this test plays.
//!
//! Nothing here knows the firmware's descriptors in advance. The host does
//! what a real one does — waits for the pull-up, resets the port, reads the
//! device descriptor at address zero, assigns an address, reads the
//! configuration and the strings, selects the configuration, finds the CDC
//! data interface's bulk endpoints **in the configuration descriptor it was
//! handed**, sets the line coding and raises DTR — and then reads the text
//! the firmware prints from the bulk `IN` endpoint and sends it lines on the
//! bulk `OUT` endpoint, which it echoes. A start of frame goes out every
//! millisecond, because a device that hears none is suspended, and TinyUSB
//! stops writing to a suspended port.
//!
//! The firmware is `tests/fixtures/rp2350-sdk/usb_cdc.c`, built by
//! `scripts/fetch-testdata.sh rp2350`; the test runs when `RSEMU_RP2350_DIR`
//! names the directory that left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_usb -- --nocapture
//! ```

#![cfg(all(feature = "machine-rp2350a", feature = "dev-usb-cdc-host"))]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::bus::usb::{
    ControlTransfer, DeviceAddress, Direction, Progress, SetupPacket, Status, UsbBus, buses, host,
};
use rsemu::core::clock::GlobalTime;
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

/// A tenth of a millisecond: how long the host lets the guest run between
/// two transactions.
const STEP_NANOS: u64 = 100_000;
const STEPS_PER_FRAME: u64 = 10;

/// The board, and the host on the other end of its USB cable.
struct Rig {
    machine: Machine,
    console: Arc<CharPort>,
    bus: Arc<UsbBus>,
    /// Steps run so far.
    steps: u64,
    /// Whether the host is on the bus, sending a `SOF` every millisecond.
    hosting: bool,
    address: DeviceAddress,
    /// `bMaxPacketSize0`, once known.
    ep0: u16,
    /// Everything UART0 printed.
    uart: String,
}

/// Build the catalog's `rp2350a` around the A2 ROM and the fixture `name`.
fn rig(name: &str) -> Option<Rig> {
    let dir = corpus()?;
    let firmware = std::fs::read(dir.join(format!("build-sdk/{name}.bin")))
        .unwrap_or_else(|e| panic!("{name}.bin: {e} (rerun scripts/fetch-testdata.sh rp2350)"));
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    Some(build(rom, firmware))
}

fn build(rom: Vec<u8>, firmware: Vec<u8>) -> Rig {
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    // The board's socket is port 0 of the bus the machine file calls `usb`.
    let bus = buses::open(&options.realize.hosts, "usb", 1).expect("the board's USB bus");
    Rig {
        machine,
        console,
        bus,
        steps: 0,
        hosting: false,
        address: DeviceAddress::DEFAULT,
        ep0: 8,
        uart: String::new(),
    }
}

impl Rig {
    /// Let a tenth of a millisecond pass. A host on the bus starts a frame
    /// every millisecond.
    fn step(&mut self) {
        if self.hosting && self.steps.is_multiple_of(STEPS_PER_FRAME) {
            self.bus
                .start_of_frame(((self.steps / STEPS_PER_FRAME) & 0x7ff) as u16);
        }
        self.machine
            .run_for(GlobalTime::from_nanos(STEP_NANOS))
            .expect("it runs");
        self.steps += 1;
        self.uart
            .push_str(&String::from_utf8_lossy(&self.console.drain()));
    }

    fn run_ms(&mut self, ms: u64) {
        for _ in 0..ms * STEPS_PER_FRAME {
            self.step();
        }
    }

    /// Wait for the pull-up, then reset the port and enable it.
    fn plug_in(&mut self) {
        for _ in 0..20_000 {
            if self.bus.connected(0) {
                // A host debounces the connection for 100 ms and holds reset
                // for 10 (USB 2.0 §7.1.7.3, §7.1.7.5); less is enough to
                // show the order of events.
                self.run_ms(5);
                self.reset();
                return;
            }
            self.step();
        }
        panic!(
            "the firmware never put its device on the bus\nuart: {:?}",
            self.uart
        );
    }

    fn reset(&mut self) {
        self.bus.reset_port(0);
        self.bus.set_enabled(0, true);
        self.hosting = true;
        self.address = DeviceAddress::DEFAULT;
        self.run_ms(10);
    }

    /// Run `xfer` to its end, letting the guest run whenever it says `NAK`.
    fn drive(&mut self, mut xfer: ControlTransfer) -> ControlTransfer {
        for _ in 0..5_000 {
            match xfer.step(&self.bus, self.address, self.ep0) {
                Progress::Moved => {}
                Progress::Nak => self.step(),
                Progress::Done => return xfer,
                Progress::Failed(status) => panic!(
                    "{:?} failed with {status}\nuart: {:?}",
                    xfer.request(),
                    self.uart
                ),
            }
        }
        panic!("{:?} never finished\nuart: {:?}", xfer.request(), self.uart);
    }

    fn control_in(&mut self, setup: SetupPacket) -> Vec<u8> {
        self.drive(ControlTransfer::device_to_host(setup))
            .take_data()
    }

    fn control_out(&mut self, setup: SetupPacket, data: &[u8]) {
        self.drive(ControlTransfer::host_to_device(setup, data));
    }

    fn descriptor(&mut self, kind: u8, index: u8, length: u16) -> Vec<u8> {
        self.control_in(host::get_descriptor(kind, index, length))
    }

    /// A string descriptor, as text.
    fn string(&mut self, index: u8) -> String {
        let mut setup = host::get_descriptor(3, index, 255);
        setup.index = 0x0409;
        let raw = self.control_in(setup);
        assert!(raw.len() >= 2 && raw[1] == 3, "string {index}: {raw:02x?}");
        let units: Vec<u16> = raw[2..usize::from(raw[0])]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_le_bytes(*c))
            .collect();
        String::from_utf16(&units).expect("UTF-16")
    }

    /// One `IN` transaction on `endpoint`: a packet, or `None` for a `NAK`.
    fn bulk_in(&mut self, endpoint: u8) -> Option<Vec<u8>> {
        let mut packet = [0u8; 64];
        let done = self.bus.read(self.address, endpoint, &mut packet);
        match done.status {
            Status::Ack => Some(packet[..done.len as usize].to_vec()),
            Status::Nak => None,
            other => panic!("IN on endpoint {endpoint}: {other}\nuart: {:?}", self.uart),
        }
    }

    /// Send `data` on `endpoint`, a packet at a time.
    fn bulk_out(&mut self, endpoint: u8, data: &[u8]) {
        for packet in data.chunks(64) {
            let mut tries = 0;
            loop {
                let done = self.bus.write(self.address, endpoint, packet);
                match done.status {
                    Status::Ack => break,
                    Status::Nak => {
                        tries += 1;
                        assert!(
                            tries < 5_000,
                            "OUT on endpoint {endpoint} is never taken\nuart: {:?}",
                            self.uart
                        );
                        self.step();
                    }
                    other => panic!("OUT on endpoint {endpoint}: {other}"),
                }
            }
        }
    }

    /// Read `endpoint` until `needle` has arrived or `ms` have passed.
    fn read_until(&mut self, endpoint: u8, text: &mut String, needle: &str, ms: u64) {
        for _ in 0..ms * STEPS_PER_FRAME {
            if text.contains(needle) {
                return;
            }
            match self.bulk_in(endpoint) {
                Some(packet) => text.push_str(&String::from_utf8_lossy(&packet)),
                None => self.step(),
            }
        }
    }
}

/// What the host learned by enumerating.
struct Cdc {
    /// The communications interface, which the class requests go to.
    comm: u16,
    notify: u8,
    data_in: u8,
    data_out: u8,
}

/// Enumerate the board as a host does and open its serial port.
fn enumerate(rig: &mut Rig) -> Cdc {
    rig.plug_in();

    // The first eight bytes of the device descriptor, at address zero, are
    // how a host learns the size of endpoint zero.
    let head = rig.descriptor(1, 0, 8);
    assert_eq!(head.len(), 8, "{head:02x?}");
    assert_eq!(head[1], 1, "a device descriptor");
    rig.ep0 = u16::from(head[7]);
    assert_eq!(rig.ep0, 64, "TinyUSB's endpoint zero");

    // A second reset, as Windows and Linux both issue, then an address.
    rig.reset();
    rig.control_out(host::set_address(DeviceAddress(42)), &[]);
    // The device takes the address after the status stage (§9.4.6); the
    // host gives it two milliseconds to.
    rig.run_ms(2);
    rig.address = DeviceAddress(42);

    let device = rig.descriptor(1, 0, 18);
    assert_eq!(device.len(), 18, "{device:02x?}");
    let vendor = u16::from_le_bytes([device[8], device[9]]);
    assert_eq!(vendor, 0x2e8a, "Raspberry Pi's vendor ID");
    assert_eq!(device[17], 1, "one configuration");

    let manufacturer = rig.string(device[14]);
    let product = rig.string(device[15]);
    let serial = rig.string(device[16]);
    assert_eq!(manufacturer, "Raspberry Pi");
    assert_eq!(product, "Pico");
    // pico-sdk's serial number is the flash's 64-bit unique ID in hex.
    assert_eq!(serial.len(), 16, "{serial:?}");
    assert!(serial.chars().all(|c| c.is_ascii_hexdigit()), "{serial:?}");

    let head = rig.descriptor(2, 0, 9);
    let total = u16::from_le_bytes([head[2], head[3]]);
    let config = rig.descriptor(2, 0, total);
    assert_eq!(config.len(), usize::from(total));
    assert!(
        config.len() > 64,
        "the configuration is more than one packet of endpoint zero: {total}"
    );

    // Walk it: the CDC communications interface (class 2) with its interrupt
    // endpoint, and the data interface (class 10) with two bulk endpoints.
    let (mut comm, mut notify, mut data_in, mut data_out) = (None, None, None, None);
    let mut class = 0;
    let mut at = 0;
    while at + 2 <= config.len() {
        let (len, kind) = (usize::from(config[at]), config[at + 1]);
        assert!(len >= 2, "a zero-length descriptor at {at}");
        match kind {
            4 => {
                class = config[at + 5];
                if class == 2 {
                    comm = Some(u16::from(config[at + 2]));
                }
            }
            5 => {
                let (addr, attrs) = (config[at + 2], config[at + 3] & 3);
                let is_in = Direction::from_bit(addr) == Direction::In;
                match (class, attrs, is_in) {
                    (2, 3, true) => notify = Some(addr & 0xf),
                    (10, 2, true) => data_in = Some(addr & 0xf),
                    (10, 2, false) => data_out = Some(addr & 0xf),
                    _ => {}
                }
            }
            _ => {}
        }
        at += len;
    }
    let cdc = Cdc {
        comm: comm.expect("a CDC communications interface"),
        notify: notify.expect("its notification endpoint"),
        data_in: data_in.expect("a bulk IN endpoint"),
        data_out: data_out.expect("a bulk OUT endpoint"),
    };

    rig.control_out(host::set_configuration(config[5]), &[]);

    // The interrupt endpoint is open and has nothing to say.
    assert_eq!(rig.bulk_in(cdc.notify), None);

    // SET_LINE_CODING, read back, then SET_CONTROL_LINE_STATE with DTR and
    // RTS (CDC PSTN 1.2 §6.3.10–12): opening the port.
    let coding = [0x00, 0xc2, 0x01, 0x00, 0, 0, 8]; // 115200 8N1
    let class_out = |request: u8, value: u16, length: u16| SetupPacket {
        request_type: 0x21,
        request,
        value,
        index: cdc.comm,
        length,
    };
    rig.control_out(class_out(0x20, 0, 7), &coding);
    let back = rig.control_in(SetupPacket {
        request_type: 0xa1,
        request: 0x21,
        value: 0,
        index: cdc.comm,
        length: 7,
    });
    assert_eq!(back, coding, "GET_LINE_CODING");
    rig.control_out(class_out(0x22, 3, 0), &[]);
    cdc
}

/// The whole conversation: enumeration, the text the firmware prints, and
/// lines sent to it and echoed back.
#[test]
fn a_host_enumerates_the_board_and_talks_to_its_serial_port() {
    let Some(mut rig) = rig("usb_cdc") else {
        return;
    };
    let cdc = enumerate(&mut rig);

    let mut text = String::new();
    rig.read_until(cdc.data_in, &mut text, "ready\r\n", 2_000);
    assert!(
        text.contains("rp2350: hello over usb\r\n") && text.contains("ready\r\n"),
        "usb: {text:?}\nuart: {:?}",
        rig.uart
    );
    let long = "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ".repeat(3);
    assert!(text.contains(&long), "the 187-byte line, whole: {text:?}");
    // Three ticks, ten milliseconds of the timer apart.
    let ticks: Vec<u64> = text
        .lines()
        .filter_map(|l| l.strip_prefix("tick "))
        .filter_map(|l| l.split(' ').nth(2)?.parse().ok())
        .collect();
    assert_eq!(ticks.len(), 3, "{text:?}");
    for pair in ticks.windows(2) {
        let gap = pair[1] - pair[0];
        assert!(
            (10_000..12_000).contains(&gap),
            "sleep_ms(10) took {gap} us"
        );
    }

    // A short line, then one longer than two packets.
    let mut echo = String::new();
    rig.bulk_out(cdc.data_out, b"hello world\n");
    rig.read_until(cdc.data_in, &mut echo, "hello world\r\n", 1_000);
    assert!(echo.contains("echo 11: hello world\r\n"), "{echo:?}");

    let line = "abcdefghij".repeat(15);
    rig.bulk_out(cdc.data_out, format!("{line}\n").as_bytes());
    rig.read_until(cdc.data_in, &mut echo, &format!("{line}\r\n"), 1_000);
    assert!(echo.contains(&format!("echo 150: {line}\r\n")), "{echo:?}");

    rig.bulk_out(cdc.data_out, b"quit\n");
    rig.read_until(cdc.data_in, &mut echo, "done\r\n", 1_000);
    assert!(echo.ends_with("echo 4: quit\r\ndone\r\n"), "{echo:?}");

    // UART0 carried the same text.
    rig.run_ms(50);
    assert!(
        rig.uart.contains("rp2350: hello over usb\r\n") && rig.uart.contains("done\r\n"),
        "uart: {:?}",
        rig.uart
    );
}

/// With nothing on the bus the firmware sees an unplugged board: its pull-up
/// is on, nobody resets it, and it waits.
#[test]
fn an_unplugged_board_pulls_up_and_waits() {
    let Some(mut rig) = rig("usb_cdc") else {
        return;
    };
    rig.run_ms(1_000);
    assert!(rig.bus.connected(0), "TinyUSB turned the pull-up on");
    assert!(!rig.bus.enabled(0), "and nobody reset the port");
    assert!(
        !rig.uart.contains("hello"),
        "the firmware is waiting for a host: {:?}",
        rig.uart
    );
}

/// A snapshot taken in the middle of the conversation — the port open, the
/// firmware waiting for a line — resumes in a freshly built machine, whose
/// host carries on where the first one stopped.
#[test]
fn a_snapshot_taken_mid_conversation_resumes_on_a_fresh_board() {
    let Some(mut first) = rig("usb_cdc") else {
        return;
    };
    let cdc = enumerate(&mut first);
    let mut text = String::new();
    first.read_until(cdc.data_in, &mut text, "ready\r\n", 2_000);
    assert!(text.contains("ready\r\n"), "{text:?}");
    // Half a line in, so that a transfer is in flight on both sides.
    first.bulk_out(cdc.data_out, b"half a ");
    first.run_ms(2);
    let snapshot = first.machine.save().expect("it saves");

    let mut second = rig("usb_cdc").expect("the corpus was there a moment ago");
    second.machine.load(&snapshot).expect("it loads");
    assert_eq!(
        second.machine.save().expect("it saves"),
        snapshot,
        "a loaded machine saves what it was given"
    );
    // The host's own state is not the machine's: it is still on the bus, at
    // the address it assigned, with the port enabled.
    assert!(second.bus.connected(0), "the device is back in its socket");
    second.bus.set_enabled(0, true);
    second.hosting = true;
    second.address = first.address;
    second.ep0 = first.ep0;
    second.steps = first.steps;

    for rig in [&mut first, &mut second] {
        let mut echo = String::new();
        rig.bulk_out(cdc.data_out, b"line\n");
        rig.read_until(cdc.data_in, &mut echo, "line\r\n", 1_000);
        assert_eq!(echo, "echo 11: half a line\r\n");
    }
    assert_eq!(
        first.machine.save().expect("it saves"),
        second.machine.save().expect("it saves"),
        "and the two machines are still the same one"
    );
}

/// The board with a host of its own on the cable (`-p usb-console=true`):
/// what `rsemu run rp2350a --console usb-console` is.
struct Console {
    machine: Machine,
    usb: Arc<CharPort>,
    text: String,
}

fn console(name: &str) -> Option<Console> {
    let dir = corpus()?;
    let firmware = std::fs::read(dir.join(format!("build-sdk/{name}.bin"))).expect("the fixture");
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("usb-console", "true");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let usb = ports::open(&options.realize.hosts, "usb-console").expect("the USB console");
    Some(Console {
        machine,
        usb,
        text: String::new(),
    })
}

impl Console {
    /// Run until the USB console has printed `needle` or `ms` have passed.
    fn until(&mut self, needle: &str, ms: u64) -> bool {
        for _ in 0..ms {
            if self.text.contains(needle) {
                return true;
            }
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            self.text
                .push_str(&String::from_utf8_lossy(&self.usb.drain()));
        }
        self.text.contains(needle)
    }
}

/// `usb.cdc-host` on the board's socket: nobody plays host here. The
/// firmware's stdio comes out of the character port and what is typed into
/// it reaches the firmware.
#[test]
fn the_usb_console_carries_stdio_usb_both_ways() {
    let Some(mut c) = console("usb_cdc") else {
        return;
    };
    assert!(c.until("ready\r\n", 3_000), "usb: {:?}", c.text);
    assert!(
        c.text.starts_with("rp2350: hello over usb\r\n"),
        "{:?}",
        c.text
    );
    let long = "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ".repeat(3);
    assert!(
        c.text.contains(&long),
        "the 187-byte line, whole: {:?}",
        c.text
    );

    c.usb.feed(b"hello world\n");
    assert!(c.until("echo 11: hello world\r\n", 1_000), "{:?}", c.text);
    let line = "abcdefghij".repeat(15);
    c.usb.feed(format!("{line}\n").as_bytes());
    assert!(
        c.until(&format!("echo 150: {line}\r\n"), 1_000),
        "{:?}",
        c.text
    );
    c.usb.feed(b"quit\n");
    assert!(c.until("done\r\n", 1_000), "{:?}", c.text);
}

/// A snapshot taken with the console open resumes on a fresh board, host and
/// all: the two carry on identically.
#[test]
fn the_usb_console_resumes_from_a_snapshot() {
    let Some(mut first) = console("usb_cdc") else {
        return;
    };
    assert!(first.until("ready\r\n", 3_000), "usb: {:?}", first.text);
    first.usb.feed(b"half a ");
    first.until("never", 5);
    let snapshot = first.machine.save().expect("it saves");

    let mut second = console("usb_cdc").unwrap();
    second.machine.load(&snapshot).expect("it loads");
    assert_eq!(
        second.machine.save().expect("it saves"),
        snapshot,
        "a loaded machine saves what it was given"
    );
    first.text.clear();
    for c in [&mut first, &mut second] {
        c.usb.feed(b"line\n");
        assert!(c.until("line\r\n", 1_000), "{:?}", c.text);
        assert_eq!(c.text, "echo 11: half a line\r\n");
    }
    assert_eq!(
        first.machine.save().expect("it saves"),
        second.machine.save().expect("it saves"),
        "and the two machines are still the same one"
    );
}
