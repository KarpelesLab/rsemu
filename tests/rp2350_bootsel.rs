//! The `rp2350a` board in **BOOTSEL**: the mask ROM's own USB bootloader,
//! which is what a blank Pico 2 is, enumerated and used by a host this test
//! plays.
//!
//! Nothing here is a model of the bootloader. With no image in flash the
//! released ROM (A2 and A4) sets up `clk_usb`, drops to the Non-secure state
//! and runs its `nsboot` there: a USB device with a mass-storage interface —
//! the `RP2350` drive a UF2 file is dropped on — and the vendor `PICOBOOT`
//! interface `picotool` talks to. The test is the other end of the cable:
//!
//! * it waits for the pull-up, resets the port, enumerates, and finds both
//!   interfaces in the configuration descriptor it was handed;
//! * over bulk-only transport it issues the SCSI commands an operating system
//!   mounts a drive with, parses the FAT16 volume the ROM synthesizes and
//!   reads `INFO_UF2.TXT` and `INDEX.HTM` out of it;
//! * it copies a `.uf2` to the drive the way a file copy does — `WRITE(10)`s
//!   to free clusters — and the ROM programs the flash and reboots into the
//!   image, whose UART0 output the test then reads;
//! * it does the same through `PICOBOOT`: exclusive access, erase, write,
//!   read back, reboot;
//! * it gets there the other three ways: firmware asking the ROM to reboot
//!   into it (`rom_reboot`), the 1200-baud touch pico-sdk's `stdio_usb`
//!   answers with `reset_usb_boot`, and the BOOTSEL button held over a valid
//!   image (the machine's `bootsel` parameter).
//!
//! Sources for what the host expects: the boot ROM source (pico-bootrom-rp2350,
//! BSD-3-Clause) — `nsboot/usb_virtual_disk.c`, `nsboot/usb_msc.c`,
//! `nsboot/nsboot_usb_client.c` and the two text templates; the RP2350
//! datasheet §5.5 (UF2), §5.6 (PICOBOOT); pico-sdk's `boot/picoboot.h` and
//! `boot/uf2.h` (BSD-3-Clause); USB Mass Storage Class Bulk-Only Transport
//! 1.0; SBC-2 and SPC-2 for the command blocks; Microsoft's FAT specification
//! for the volume layout.
//!
//! The corpus is fetched by `scripts/fetch-testdata.sh rp2350`; the test runs
//! when `RSEMU_RP2350_DIR` names it:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_bootsel -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::bus::usb::{
    ControlTransfer, DeviceAddress, Direction, Progress, SetupPacket, Status, UsbBus, buses, host,
};
use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::cpu::arm::v7m::ArmV7m;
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

/// The two released ROMs and the `revision` parameter each needs.
const ROMS: [(&str, u64); 2] = [("bootrom-a2", 2), ("bootrom-a4", 3)];

/// A tenth of a millisecond: how long the host lets the guest run between
/// two transactions.
const STEP_NANOS: u64 = 100_000;
const STEPS_PER_FRAME: u64 = 10;

/// The Pico 2's flash.
const FLASH_BYTES: usize = 4 << 20;
const XIP_BASE: u32 = 0x1000_0000;

/// The board, and the host on the other end of its USB cable.
struct Rig {
    machine: Machine,
    cpus: Vec<Arc<ArmV7m>>,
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
    /// The next command tag (mass storage) or token (`PICOBOOT`).
    tag: u32,
}

/// A fixture's raw flash image or `.uf2`.
fn fixture(name: &str) -> Option<Vec<u8>> {
    let dir = corpus()?;
    Some(
        std::fs::read(dir.join("build-sdk").join(name))
            .unwrap_or_else(|e| panic!("{name}: {e} (rerun scripts/fetch-testdata.sh rp2350)")),
    )
}

/// Build the catalog's `rp2350a` around the ROM in `rom` and a flash holding
/// `firmware` (erased when `None`), with the machine parameters `params`.
fn rig(rom: (&str, u64), firmware: Option<Vec<u8>>, params: &[(&str, &str)]) -> Option<Rig> {
    let dir = corpus()?;
    let image = std::fs::read(dir.join(rom.0).join("bootrom-combined.bin")).expect("the ROM image");
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings)
        .with_param("revision", rom.1.to_string());
    for (name, value) in params {
        options = options.with_param(*name, (*value).to_string());
    }
    options.realize.media.insert("bootrom", image);
    options.realize.media.insert(
        "firmware",
        firmware.unwrap_or_else(|| vec![0xff; FLASH_BYTES]),
    );
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    // The board's socket is port 0 of the bus the machine file calls `usb`.
    let bus = buses::open(&options.realize.hosts, "usb", 1).expect("the board's USB bus");
    Some(Rig {
        machine,
        cpus: cores.all(),
        console,
        bus,
        steps: 0,
        hosting: false,
        address: DeviceAddress::DEFAULT,
        ep0: 8,
        uart: String::new(),
        tag: 0x1000,
    })
}

impl Rig {
    /// Where each core is, for a failure message.
    fn whereabouts(&self) -> String {
        self.cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                format!(
                    "core {n}: pc={:#010x} lr={:#010x} sp={:#010x} r0={:#x} r1={:#x} r2={:#x} r3={:#x}",
                    cpu.pc(),
                    cpu.reg(14),
                    cpu.reg(13),
                    cpu.reg(0),
                    cpu.reg(1),
                    cpu.reg(2),
                    cpu.reg(3),
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    }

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

    /// Run until UART0 has printed `needle` or `ms` have passed.
    fn uart_until(&mut self, needle: &str, ms: u64) -> bool {
        for _ in 0..ms * STEPS_PER_FRAME {
            if self.uart.contains(needle) {
                return true;
            }
            self.step();
        }
        self.uart.contains(needle)
    }

    /// Wait up to `ms` for the device's pull-up.
    fn wait_attached(&mut self, ms: u64) -> bool {
        for _ in 0..ms * STEPS_PER_FRAME {
            if self.bus.connected(0) {
                return true;
            }
            self.step();
        }
        self.bus.connected(0)
    }

    /// Wait up to `ms` for the device to leave the bus; the host stops
    /// sending frames to a port with nothing in it.
    fn wait_detached(&mut self, ms: u64) -> bool {
        for _ in 0..ms * STEPS_PER_FRAME {
            if !self.bus.connected(0) {
                self.hosting = false;
                return true;
            }
            self.step();
        }
        false
    }

    /// Wait for the pull-up, then reset the port and enable it.
    fn plug_in(&mut self) {
        assert!(
            self.wait_attached(2_000),
            "the board never put a device on the bus\nuart: {:?}\n{}",
            self.uart,
            self.whereabouts()
        );
        // A host debounces the connection for 100 ms and holds reset for 10
        // (USB 2.0 §7.1.7.3, §7.1.7.5); less is enough to show the order of
        // events.
        self.run_ms(5);
        self.reset();
    }

    fn reset(&mut self) {
        self.bus.reset_port(0);
        self.bus.set_enabled(0, true);
        self.hosting = true;
        self.address = DeviceAddress::DEFAULT;
        self.run_ms(10);
    }

    /// Run `xfer` to its end, letting the guest run whenever it says `NAK`.
    ///
    /// A frame passes after it either way. A host schedules control
    /// transfers by the frame, and the ROM depends on the gap: its interrupt
    /// handler takes a `SETUP` before it takes finished buffers, so the
    /// status stage of one transfer and the `SETUP` of the next arriving in
    /// the same instant — which is what two calls with no guest time between
    /// them are — reads as an `OUT` packet nobody asked for, and it halts
    /// endpoint zero (`usb_device.c`, `_usb_handle_transfer`).
    fn try_drive(&mut self, mut xfer: ControlTransfer) -> Result<ControlTransfer, Status> {
        for _ in 0..5_000 {
            match xfer.step(&self.bus, self.address, self.ep0) {
                Progress::Moved => {}
                Progress::Nak => self.step(),
                Progress::Done => {
                    self.run_ms(1);
                    return Ok(xfer);
                }
                Progress::Failed(status) => {
                    self.run_ms(1);
                    return Err(status);
                }
            }
        }
        panic!("{:?} never finished\nuart: {:?}", xfer.request(), self.uart);
    }

    fn drive(&mut self, xfer: ControlTransfer) -> ControlTransfer {
        let request = xfer.request();
        self.try_drive(xfer)
            .unwrap_or_else(|status| panic!("{request:?} failed with {status}"))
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

    /// `IN` transactions on `endpoint` until one is answered with data:
    /// a packet, or the handshake that refused it. `ms` bounds the `NAK`s.
    fn packet_in(&mut self, endpoint: u8, ms: u64) -> Result<Vec<u8>, Status> {
        for _ in 0..ms * STEPS_PER_FRAME {
            let mut packet = [0u8; 64];
            let done = self.bus.read(self.address, endpoint, &mut packet);
            match done.status {
                Status::Ack => return Ok(packet[..done.len as usize].to_vec()),
                Status::Nak => self.step(),
                other => return Err(other),
            }
        }
        Err(Status::Nak)
    }

    /// A whole bulk `IN` transfer of up to `length` bytes: packets until
    /// that many have arrived or one is short (USB 2.0 §5.8.3).
    fn bulk_in(&mut self, endpoint: u8, length: usize) -> Result<Vec<u8>, Status> {
        let mut data = Vec::with_capacity(length);
        while data.len() < length {
            let packet = self.packet_in(endpoint, 2_000)?;
            let short = packet.len() < 64;
            data.extend_from_slice(&packet);
            if short {
                break;
            }
        }
        Ok(data)
    }

    /// Send `data` on `endpoint`, a packet at a time; an empty `data` is one
    /// zero-length packet.
    fn bulk_out(&mut self, endpoint: u8, data: &[u8]) -> Result<(), Status> {
        let empty: [&[u8]; 1] = [&[]];
        let packets: Vec<&[u8]> = if data.is_empty() {
            empty.to_vec()
        } else {
            data.chunks(64).collect()
        };
        for packet in packets {
            let mut tries = 0;
            loop {
                let done = self.bus.write(self.address, endpoint, packet);
                match done.status {
                    Status::Ack => break,
                    Status::Nak => {
                        tries += 1;
                        assert!(
                            tries < 20_000,
                            "OUT on endpoint {endpoint} is never taken\nuart: {:?}",
                            self.uart
                        );
                        self.step();
                    }
                    other => return Err(other),
                }
            }
        }
        Ok(())
    }

    /// `CLEAR_FEATURE(ENDPOINT_HALT)` (USB 2.0 §9.4.1) on the endpoint with
    /// address `endpoint` (direction bit included).
    fn clear_halt(&mut self, endpoint: u8) {
        self.control_out(
            SetupPacket {
                request_type: 0x02,
                request: 1,
                value: 0,
                index: u16::from(endpoint),
                length: 0,
            },
            &[],
        );
    }
}

/// One interface with a bulk endpoint each way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Pipe {
    interface: u16,
    bulk_in: u8,
    bulk_out: u8,
}

/// What the host learned by enumerating.
#[derive(Debug)]
struct Enumerated {
    vendor: u16,
    product: u16,
    manufacturer: String,
    name: String,
    serial: String,
    /// The mass-storage interface (class 8, SCSI transparent, bulk-only).
    msc: Option<Pipe>,
    /// The vendor interface: `PICOBOOT`.
    picoboot: Option<Pipe>,
    /// A CDC communications interface (class 2), by number.
    cdc: Option<u16>,
}

/// Enumerate whatever is in the socket as a host does.
fn enumerate(rig: &mut Rig) -> Enumerated {
    rig.plug_in();

    // The first eight bytes of the device descriptor, at address zero, are
    // how a host learns the size of endpoint zero.
    let head = rig.descriptor(1, 0, 8);
    assert_eq!(head.len(), 8, "{head:02x?}");
    assert_eq!(head[1], 1, "a device descriptor");
    rig.ep0 = u16::from(head[7]);

    // A second reset, as Windows and Linux both issue, then an address.
    rig.reset();
    rig.control_out(host::set_address(DeviceAddress(7)), &[]);
    // The device takes the address after the status stage (§9.4.6); the
    // host gives it two milliseconds to.
    rig.run_ms(2);
    rig.address = DeviceAddress(7);

    let device = rig.descriptor(1, 0, 18);
    assert_eq!(device.len(), 18, "{device:02x?}");
    assert_eq!(device[17], 1, "one configuration");
    let manufacturer = rig.string(device[14]);
    let name = rig.string(device[15]);
    let serial = rig.string(device[16]);

    let head = rig.descriptor(2, 0, 9);
    let total = u16::from_le_bytes([head[2], head[3]]);
    let config = rig.descriptor(2, 0, total);
    assert_eq!(config.len(), usize::from(total));

    // Walk it: an interface, then its endpoints.
    let (mut msc, mut picoboot, mut cdc) = (None, None, None);
    let mut current: Option<(u8, u8, u8, Pipe)> = None;
    let mut close = |current: &mut Option<(u8, u8, u8, Pipe)>| {
        if let Some((class, subclass, protocol, pipe)) = current.take() {
            match (class, subclass, protocol) {
                (8, 6, 0x50) => msc = Some(pipe),
                (0xff, _, _) => picoboot = Some(pipe),
                (2, _, _) => cdc = Some(pipe.interface),
                _ => {}
            }
        }
    };
    let mut at = 0;
    while at + 2 <= config.len() {
        let (len, kind) = (usize::from(config[at]), config[at + 1]);
        assert!(len >= 2, "a zero-length descriptor at {at}");
        match kind {
            4 => {
                close(&mut current);
                current = Some((
                    config[at + 5],
                    config[at + 6],
                    config[at + 7],
                    Pipe {
                        interface: u16::from(config[at + 2]),
                        bulk_in: 0,
                        bulk_out: 0,
                    },
                ));
            }
            5 => {
                let (addr, attrs) = (config[at + 2], config[at + 3] & 3);
                let packet = u16::from_le_bytes([config[at + 4], config[at + 5]]);
                if let Some((_, _, _, pipe)) = current.as_mut()
                    && attrs == 2
                {
                    assert_eq!(packet, 64, "a full-speed bulk endpoint");
                    if Direction::from_bit(addr) == Direction::In {
                        pipe.bulk_in = addr & 0xf;
                    } else {
                        pipe.bulk_out = addr & 0xf;
                    }
                }
            }
            _ => {}
        }
        at += len;
    }
    close(&mut current);

    rig.control_out(host::set_configuration(config[5]), &[]);
    Enumerated {
        vendor: u16::from_le_bytes([device[8], device[9]]),
        product: u16::from_le_bytes([device[10], device[11]]),
        manufacturer,
        name,
        serial,
        msc,
        picoboot,
        cdc,
    }
}

/// Enumerate, and require the ROM's bootloader with both interfaces.
fn enumerate_bootsel(rig: &mut Rig) -> (Enumerated, Pipe, Pipe) {
    let found = enumerate(rig);
    // nsboot_usb_client.c: VENDOR_ID 0x2e8a, PRODUCT_ID 0x000f, and the
    // descriptor strings.
    assert_eq!(
        (found.vendor, found.product),
        (0x2e8a, 0x000f),
        "Raspberry Pi's RP2350 bootloader: {found:x?}"
    );
    assert_eq!(found.manufacturer, "Raspberry Pi");
    assert_eq!(found.name, "RP2350 Boot");
    assert_eq!(found.serial.len(), 16, "{:?}", found.serial);
    assert!(
        found.serial.chars().all(|c| c.is_ascii_hexdigit()),
        "{:?}",
        found.serial
    );
    let msc = found.msc.expect("a mass-storage interface");
    let picoboot = found.picoboot.expect("the PICOBOOT interface");
    (found, msc, picoboot)
}

// ---------------------------------------------------------------------
// Mass storage: bulk-only transport, SCSI, FAT16
// ---------------------------------------------------------------------

/// The data phase of a command.
enum Data<'a> {
    None,
    In(usize),
    Out(&'a [u8]),
}

/// A command status wrapper (BOT §5.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Csw {
    residue: u32,
    status: u8,
}

/// The status of a command that did all it was asked.
const GOOD: Csw = Csw {
    residue: 0,
    status: 0,
};

const SECTOR: usize = 512;
/// The drive's size in sectors: 128 MiB (`usb_virtual_disk.h`).
const DISK_SECTORS: u32 = (128 << 20) / 512;

impl Rig {
    /// One command over bulk-only transport (BOT §5, §6): the command block
    /// wrapper, the data phase, the status wrapper. An endpoint the device
    /// halts on the way is cleared, as §6.7 has the host do.
    fn scsi(&mut self, pipe: Pipe, cb: &[u8], data: Data<'_>) -> (Vec<u8>, Csw) {
        self.tag += 1;
        let (length, flags) = match data {
            Data::None => (0, 0),
            Data::In(n) => (n, 0x80),
            Data::Out(d) => (d.len(), 0),
        };
        let mut cbw = Vec::with_capacity(31);
        cbw.extend_from_slice(b"USBC");
        cbw.extend_from_slice(&self.tag.to_le_bytes());
        cbw.extend_from_slice(&(length as u32).to_le_bytes());
        cbw.push(flags);
        cbw.push(0); // LUN
        cbw.push(cb.len() as u8);
        cbw.extend_from_slice(cb);
        cbw.resize(31, 0);
        self.bulk_out(pipe.bulk_out, &cbw)
            .expect("the CBW is taken");

        let mut got = Vec::new();
        match data {
            Data::None => {}
            Data::In(n) => match self.bulk_in(pipe.bulk_in, n) {
                Ok(bytes) => got = bytes,
                Err(Status::Stall) => self.clear_halt(0x80 | pipe.bulk_in),
                Err(other) => panic!("data-in for {cb:02x?}: {other}"),
            },
            Data::Out(d) => match self.bulk_out(pipe.bulk_out, d) {
                Ok(()) => {}
                Err(Status::Stall) => self.clear_halt(pipe.bulk_out),
                Err(other) => panic!("data-out for {cb:02x?}: {other}"),
            },
        }

        let raw = match self.packet_in(pipe.bulk_in, 5_000) {
            Ok(raw) => raw,
            Err(Status::Stall) => {
                self.clear_halt(0x80 | pipe.bulk_in);
                self.packet_in(pipe.bulk_in, 5_000)
                    .unwrap_or_else(|e| panic!("no CSW for {cb:02x?}: {e}"))
            }
            Err(other) => panic!("no CSW for {cb:02x?}: {other}\nuart: {:?}", self.uart),
        };
        assert_eq!(raw.len(), 13, "a CSW for {cb:02x?}: {raw:02x?}");
        assert_eq!(&raw[..4], b"USBS");
        assert_eq!(raw[4..8], self.tag.to_le_bytes(), "the CSW's tag");
        let csw = Csw {
            residue: le32(&raw, 8),
            status: raw[12],
        };
        (got, csw)
    }

    /// `READ(10)` of `count` sectors from `lba`.
    fn read_sectors(&mut self, pipe: Pipe, lba: u32, count: u16) -> Vec<u8> {
        let mut cb = [0u8; 10];
        cb[0] = 0x28;
        cb[2..6].copy_from_slice(&lba.to_be_bytes());
        cb[7..9].copy_from_slice(&count.to_be_bytes());
        let bytes = usize::from(count) * SECTOR;
        let (data, csw) = self.scsi(pipe, &cb, Data::In(bytes));
        assert_eq!(csw, GOOD, "READ(10) of {lba}+{count}");
        assert_eq!(data.len(), bytes);
        data
    }

    /// `WRITE(10)` of whole sectors at `lba`.
    fn write_sectors(&mut self, pipe: Pipe, lba: u32, data: &[u8]) -> Csw {
        assert!(data.len().is_multiple_of(SECTOR));
        let mut cb = [0u8; 10];
        cb[0] = 0x2a;
        cb[2..6].copy_from_slice(&lba.to_be_bytes());
        cb[7..9].copy_from_slice(&((data.len() / SECTOR) as u16).to_be_bytes());
        self.scsi(pipe, &cb, Data::Out(data)).1
    }
}

fn le16(b: &[u8], at: usize) -> u32 {
    u32::from(u16::from_le_bytes([b[at], b[at + 1]]))
}

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}

/// The FAT16 volume on the drive, as its boot sector describes it.
#[derive(Debug)]
struct Volume {
    /// First sector of the first FAT, of the root directory and of cluster 2.
    fat: u32,
    root: u32,
    data: u32,
    sectors_per_fat: u32,
    sectors_per_cluster: u32,
    root_sectors: u32,
    label: String,
}

/// One 8.3 directory entry.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Entry {
    name: String,
    attr: u8,
    cluster: u32,
    size: u32,
}

impl Volume {
    /// Read the partition table and the boot sector, checking both against
    /// `usb_virtual_disk.c`.
    fn mount(rig: &mut Rig, pipe: Pipe) -> Volume {
        let mbr = rig.read_sectors(pipe, 0, 1);
        assert_eq!(mbr[510..], [0x55, 0xaa], "the MBR's signature");
        let entry = &mbr[0x1be..0x1ce];
        assert_eq!(entry[4], 0x0e, "one FAT16 LBA partition");
        let start = le32(entry, 8);
        assert_eq!(start, 1, "at sector 1");
        assert_eq!(le32(entry, 12), DISK_SECTORS - 1, "to the end of the disk");
        assert!(mbr[0x1ce..0x1fe].iter().all(|b| *b == 0), "and no other");

        let boot = rig.read_sectors(pipe, start, 1);
        assert_eq!(boot[510..], [0x55, 0xaa]);
        assert_eq!(&boot[3..11], b"MSWIN4.1");
        assert_eq!(le16(&boot, 0x0b), 512, "bytes per sector");
        let sectors_per_cluster = u32::from(boot[0x0d]);
        assert_eq!(sectors_per_cluster, 8, "4 kB clusters");
        assert_eq!(le16(&boot, 0x0e), 1, "one reserved sector");
        assert_eq!(boot[0x10], 2, "two FATs");
        let root_entries = le16(&boot, 0x11);
        assert_eq!(root_entries, 512);
        assert_eq!(boot[0x15], 0xf8, "a fixed disk");
        let sectors_per_fat = le16(&boot, 0x16);
        assert_eq!(le32(&boot, 0x1c), 1, "one hidden sector: the MBR");
        assert_eq!(le32(&boot, 0x20), DISK_SECTORS - 1, "the volume's sectors");
        assert_eq!(boot[0x26], 0x29, "the extended boot signature");
        assert_eq!(le32(&boot, 0x27), le32(&mbr, 0x1b8), "one serial number");
        assert_eq!(&boot[0x36..0x3e], b"FAT16   ");
        let clusters = (128 << 20) / 4096;
        // SECTORS_PER_FAT, as usb_virtual_disk.c computes it.
        assert_eq!(sectors_per_fat, 2 * (clusters + 511) / 512);
        let fat = start + 1;
        let root = fat + 2 * sectors_per_fat;
        let root_sectors = root_entries * 32 / 512;
        Volume {
            fat,
            root,
            data: root + root_sectors,
            sectors_per_fat,
            sectors_per_cluster,
            root_sectors,
            label: String::from_utf8_lossy(&boot[0x2b..0x36]).into_owned(),
        }
    }

    fn cluster_lba(&self, cluster: u32) -> u32 {
        self.data + (cluster - 2) * self.sectors_per_cluster
    }

    /// The root directory's entries, to the end marker.
    fn root(&self, rig: &mut Rig, pipe: Pipe) -> Vec<Entry> {
        let sector = rig.read_sectors(pipe, self.root, 1);
        sector
            .chunks(32)
            .take_while(|e| e[0] != 0)
            .map(|e| Entry {
                name: String::from_utf8_lossy(&e[..11]).into_owned(),
                attr: e[11],
                cluster: le16(e, 26),
                size: le32(e, 28),
            })
            .collect()
    }

    /// A file's contents, following its cluster chain through the FAT.
    fn read(&self, rig: &mut Rig, pipe: Pipe, entry: &Entry) -> Vec<u8> {
        let fat = rig.read_sectors(pipe, self.fat, 1);
        let mut out = Vec::new();
        let mut cluster = entry.cluster;
        while out.len() < entry.size as usize {
            assert!(
                (2..256).contains(&cluster),
                "a chain in the first FAT sector"
            );
            out.extend(rig.read_sectors(
                pipe,
                self.cluster_lba(cluster),
                self.sectors_per_cluster as u16,
            ));
            cluster = le16(&fat, 2 * cluster as usize);
        }
        assert!(
            cluster >= 0xfff8,
            "the chain ends with the file: {cluster:#x}"
        );
        out.truncate(entry.size as usize);
        out
    }

    /// Copy a file to the drive as an operating system's FAT driver does:
    /// a directory entry, a cluster chain in both FATs, and the contents
    /// written to the clusters it was given, a cluster a command.
    fn copy(&self, rig: &mut Rig, pipe: Pipe, name: &[u8; 11], contents: &[u8]) {
        let cluster_bytes = self.sectors_per_cluster as usize * SECTOR;
        let count = contents.len().div_ceil(cluster_bytes) as u32;

        // Free clusters: the first zero entry in the FAT onward.
        let mut fat = rig.read_sectors(pipe, self.fat, 1);
        let first = (2..256u32)
            .find(|c| le16(&fat, 2 * *c as usize) == 0)
            .expect("a free cluster");
        assert!(first + count < 256, "the chain fits the first FAT sector");
        for c in first..first + count {
            let next: u16 = if c + 1 == first + count {
                0xffff
            } else {
                (c + 1) as u16
            };
            fat[2 * c as usize..2 * c as usize + 2].copy_from_slice(&next.to_le_bytes());
        }

        let mut dir = rig.read_sectors(pipe, self.root, 1);
        let slot = dir
            .chunks(32)
            .position(|e| e[0] == 0)
            .expect("a free entry")
            * 32;
        dir[slot..slot + 11].copy_from_slice(name);
        dir[slot + 11] = 0x20; // archive
        dir[slot + 26..slot + 28].copy_from_slice(&(first as u16).to_le_bytes());
        dir[slot + 28..slot + 32].copy_from_slice(&(contents.len() as u32).to_le_bytes());

        assert_eq!(
            rig.write_sectors(pipe, self.root, &dir),
            GOOD,
            "the directory"
        );
        assert_eq!(
            rig.write_sectors(pipe, self.fat, &fat),
            GOOD,
            "the first FAT"
        );
        assert_eq!(
            rig.write_sectors(pipe, self.fat + self.sectors_per_fat, &fat),
            GOOD,
            "the second FAT"
        );
        for (n, chunk) in contents.chunks(cluster_bytes).enumerate() {
            let mut padded = chunk.to_vec();
            padded.resize(chunk.len().div_ceil(SECTOR) * SECTOR, 0);
            assert_eq!(
                rig.write_sectors(pipe, self.cluster_lba(first + n as u32), &padded),
                GOOD,
                "cluster {n} of the file"
            );
        }
    }
}

/// The git revision the ROM image carries (`software_git_revision`, the word
/// at `0x7df0`), which it prints into `INDEX.HTM`.
fn rom_revision(rom: &str) -> u32 {
    let image = std::fs::read(corpus().unwrap().join(rom).join("bootrom-combined.bin")).unwrap();
    le32(&image, 0x7df0)
}

/// Mount the drive as an operating system does and read both of its files.
#[test]
fn the_bootloaders_drive_mounts_and_holds_the_two_files() {
    for rom in ROMS {
        let Some(mut rig) = rig(rom, None, &[]) else {
            return;
        };
        let (_, msc, _) = enumerate_bootsel(&mut rig);

        // INQUIRY (SPC-2 §7.3): usb_msc.c fills the template in scsi_ir.h.
        let (inquiry, csw) = rig.scsi(msc, &[0x12, 0, 0, 0, 36, 0], Data::In(36));
        assert_eq!(csw, GOOD);
        assert_eq!(inquiry.len(), 36);
        assert_eq!(inquiry[0], 0, "a direct-access device");
        assert_eq!(inquiry[1], 0x80, "removable");
        assert_eq!(inquiry[4], 31, "additional length");
        assert_eq!(&inquiry[8..16], b"RPI     ");
        assert_eq!(&inquiry[16..32], b"RP2350          ");
        // The revision is the one byte that differs between the releases:
        // "1" in the A2 ROM, "2" in the A4 (`_str_rpi_2`, nsboot_asm.S).
        let revision = if rom.1 == 2 { b"1   " } else { b"2   " };
        assert_eq!(&inquiry[32..36], revision);

        // TEST UNIT READY, then READ CAPACITY(10).
        let (_, csw) = rig.scsi(msc, &[0; 6], Data::None);
        assert_eq!(csw, GOOD, "TEST UNIT READY");
        let (capacity, csw) = rig.scsi(msc, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], Data::In(8));
        assert_eq!(csw, GOOD);
        assert_eq!(
            capacity[..4],
            (DISK_SECTORS - 1).to_be_bytes(),
            "the last sector"
        );
        assert_eq!(capacity[4..], 512u32.to_be_bytes(), "the sector size");

        // A command the ROM does not know fails, and REQUEST SENSE says why:
        // ILLEGAL REQUEST, invalid command operation code.
        let (_, csw) = rig.scsi(msc, &[0xa0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], Data::None);
        assert_eq!(csw.status, 1, "REPORT LUNS is refused");
        let (sense, csw) = rig.scsi(msc, &[0x03, 0, 0, 0, 18, 0], Data::In(18));
        assert_eq!(csw, GOOD);
        assert_eq!((sense[2] & 0xf, sense[12]), (5, 0x20), "{sense:02x?}");

        let volume = Volume::mount(&mut rig, msc);
        assert_eq!(volume.label, "RP2350     ");
        let root = volume.root(&mut rig, msc);
        assert_eq!(root.len(), 3, "{root:?}");
        assert_eq!((root[0].name.as_str(), root[0].attr), ("RP2350     ", 0x28));
        assert_eq!(
            (root[1].name.as_str(), root[1].attr, root[1].cluster),
            ("INDEX   HTM", 0x21, 2)
        );
        assert_eq!(
            (root[2].name.as_str(), root[2].attr, root[2].cluster),
            ("INFO_UF2TXT", 0x21, 3)
        );

        // info_uf2_txt.h with its two defaults merged in.
        let info = String::from_utf8(volume.read(&mut rig, msc, &root[2])).unwrap();
        // The A2 ROM predates the template in the source by one version.
        let version = if rom.1 == 2 { "v1.0" } else { "v1.1" };
        assert_eq!(
            info,
            format!("UF2 Bootloader {version}\nModel: Raspberry Pi RP2350\nBoard-ID: RP2350\n")
        );

        // index_html.h, with the version the ROM writes over its marker:
        // six digits of SYSINFO.GITREF_RP2350 (zero here) and six of the
        // ROM's own git revision.
        let index = String::from_utf8(volume.read(&mut rig, msc, &root[1])).unwrap();
        let url = format!(
            "https://raspberrypi.com/device/RP2?version=000000{:06x}",
            rom_revision(rom.0) >> 8
        );
        assert_eq!(
            index.to_lowercase(),
            format!(
                "<html><head><meta http-equiv=\"refresh\" content=\"0;URL='{url}'\"/></head>\
                 <body>Redirecting to <a href='{url}'>raspberrypi.com</a></body></html>"
            )
            .to_lowercase(),
            "{}",
            rom.0
        );

        // The rest of the volume is free and reads as zeros.
        let fat = rig.read_sectors(msc, volume.fat, 1);
        assert_eq!(fat[..8], [0xf8, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]);
        assert!(fat[8..].iter().all(|b| *b == 0));
        assert_eq!(
            rig.read_sectors(msc, volume.fat + volume.sectors_per_fat, 1),
            fat,
            "the second FAT mirrors the first"
        );
        assert_eq!(volume.root_sectors, 32);
        let free = rig.read_sectors(msc, volume.cluster_lba(4), 1);
        assert!(free.iter().all(|b| *b == 0));
    }
}

/// The headline: a blank board, a `.uf2` dropped on its drive, and the
/// program running. The ROM takes each 512-byte UF2 block out of the sector
/// it was written to, erases and programs the flash through the QMI, and
/// half a second after the last block reboots into the image.
#[test]
fn a_uf2_dropped_on_the_drive_is_flashed_and_run() {
    for rom in ROMS {
        let Some(mut rig) = rig(rom, None, &[]) else {
            return;
        };
        let uf2 = fixture("hello.uf2").unwrap();
        let (_, msc, _) = enumerate_bootsel(&mut rig);
        let volume = Volume::mount(&mut rig, msc);
        volume.copy(&mut rig, msc, b"HELLO   UF2", &uf2);

        // The ROM leaves the bus, reboots, and this time finds an image.
        assert!(
            rig.wait_detached(2_000),
            "{}: the ROM reboots after the last block",
            rom.0
        );
        assert!(
            rig.uart_until("done\r\n", 2_000),
            "{}: uart: {:?}",
            rom.0,
            rig.uart
        );
        assert!(rig.uart.contains("rp2350: hello\r\n"), "{:?}", rig.uart);
        assert!(
            !rig.bus.connected(0),
            "hello has no USB: the socket is empty"
        );
    }
}

// ---------------------------------------------------------------------
// PICOBOOT
// ---------------------------------------------------------------------

const PC_EXCLUSIVE_ACCESS: u8 = 0x01;
const PC_FLASH_ERASE: u8 = 0x03;
const PC_READ: u8 = 0x84;
const PC_WRITE: u8 = 0x05;
const PC_EXIT_XIP: u8 = 0x06;
const PC_REBOOT2: u8 = 0x0a;
const PC_GET_INFO: u8 = 0x8b;

/// `struct picoboot_cmd_status` (boot/picoboot.h).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CmdStatus {
    token: u32,
    status: u32,
    cmd: u8,
    in_progress: bool,
}

impl Rig {
    /// `PICOBOOT_IF_CMD_STATUS`: the vendor request that says how the last
    /// command went.
    fn picoboot_status(&mut self, pipe: Pipe) -> CmdStatus {
        let raw = self.control_in(SetupPacket {
            request_type: 0xc1,
            request: 0x42,
            value: 0,
            index: pipe.interface,
            length: 16,
        });
        assert_eq!(raw.len(), 16, "{raw:02x?}");
        CmdStatus {
            token: le32(&raw, 0),
            status: le32(&raw, 4),
            cmd: raw[8],
            in_progress: raw[9] != 0,
        }
    }

    /// `PICOBOOT_IF_RESET`: clear both endpoints' halts and the interface's
    /// state.
    fn picoboot_reset(&mut self, pipe: Pipe) {
        self.control_out(
            SetupPacket {
                request_type: 0x41,
                request: 0x41,
                value: 0,
                index: pipe.interface,
                length: 0,
            },
            &[],
        );
    }

    /// The command's own phases; `Err` is the handshake that cut it short.
    fn picoboot_phases(
        &mut self,
        pipe: Pipe,
        cmd: u8,
        packet: &[u8],
        data: Data<'_>,
    ) -> Result<Vec<u8>, Status> {
        self.bulk_out(pipe.bulk_out, packet)?;
        let mut got = Vec::new();
        match data {
            Data::None => {}
            Data::In(n) => got = self.bulk_in(pipe.bulk_in, n)?,
            Data::Out(d) => self.bulk_out(pipe.bulk_out, d)?,
        }
        if cmd & 0x80 != 0 {
            self.bulk_out(pipe.bulk_out, &[])?;
        } else {
            let ack = self.packet_in(pipe.bulk_in, 20_000)?;
            assert!(ack.is_empty(), "the acknowledgement is empty: {ack:02x?}");
        }
        Ok(got)
    }

    /// One `PICOBOOT` command (datasheet §5.6): the 32-byte command on the
    /// bulk `OUT` endpoint, the data phase its `dTransferLength` names in
    /// the direction of bit 7 of the command, and a zero-length packet the
    /// other way as the acknowledgement. `Err` is the ROM halting the
    /// endpoints, with the status it reports.
    fn picoboot(
        &mut self,
        pipe: Pipe,
        cmd: u8,
        args: &[u8],
        data: Data<'_>,
    ) -> Result<Vec<u8>, CmdStatus> {
        self.tag += 1;
        let length = match data {
            Data::None => 0,
            Data::In(n) => n,
            Data::Out(d) => d.len(),
        };
        let mut packet = Vec::with_capacity(32);
        packet.extend_from_slice(&0x431f_d10bu32.to_le_bytes());
        packet.extend_from_slice(&self.tag.to_le_bytes());
        packet.push(cmd);
        packet.push(args.len() as u8);
        packet.extend_from_slice(&[0, 0]);
        packet.extend_from_slice(&(length as u32).to_le_bytes());
        packet.extend_from_slice(args);
        packet.resize(32, 0);
        let result = self.picoboot_phases(pipe, cmd, &packet, data);
        let status = self.picoboot_status(pipe);
        assert_eq!(status.token, self.tag, "the status is this command's");
        assert_eq!(status.cmd, cmd);
        match result {
            Ok(got) => {
                assert_eq!(status.status, 0, "{cmd:#x}: {status:?}");
                Ok(got)
            }
            Err(Status::Stall) => {
                self.picoboot_reset(pipe);
                Err(status)
            }
            Err(other) => panic!("PICOBOOT {cmd:#x}: {other}\nuart: {:?}", self.uart),
        }
    }
}

fn range(addr: u32, size: u32) -> [u8; 8] {
    let mut args = [0u8; 8];
    args[..4].copy_from_slice(&addr.to_le_bytes());
    args[4..].copy_from_slice(&size.to_le_bytes());
    args
}

/// What `picotool load` does, command for command: take exclusive access,
/// leave XIP, erase, write, read back and compare, then reboot — and the
/// board comes up in the image.
#[test]
fn picoboot_erases_writes_reads_back_and_reboots_into_the_image() {
    for rom in ROMS {
        let Some(mut rig) = rig(rom, None, &[]) else {
            return;
        };
        let mut image = fixture("hello.bin").unwrap();
        image.resize(image.len().div_ceil(4096) * 4096, 0xff);
        let (found, msc, pb) = enumerate_bootsel(&mut rig);

        // Nothing has been asked of it yet.
        let idle = rig.picoboot_status(pb);
        assert_eq!((idle.status, idle.in_progress), (0, false), "{idle:?}");

        // GET_INFO, PICOBOOT_GET_INFO_SYS with the chip-info flag (the
        // `get_sys_info` ROM function, datasheet §5.4.8.17): a word count,
        // the flags that were answered, then the words.
        let mut args = [0u8; 16];
        args[0] = 1; // PICOBOOT_GET_INFO_SYS
        args[4..8].copy_from_slice(&0x0001u32.to_le_bytes()); // SYS_INFO_CHIP_INFO
        let info = rig
            .picoboot(pb, PC_GET_INFO, &args, Data::In(256))
            .expect("GET_INFO");
        assert_eq!(info.len(), 256, "the whole transfer, zero filled");
        assert_eq!(le32(&info, 0), 4, "four words follow: {info:02x?}");
        assert_eq!(le32(&info, 4), 1, "the flags that were answered");
        // SYSINFO.PACKAGE_SEL — which the A2 ROM reads while SYSINFO is
        // still held in reset, and so reads zero (src/dev/rp2/sysinfo.rs).
        assert_eq!(le32(&info, 8), u32::from(rom.1 != 2), "QFN-60");
        // The device id, which is where the USB serial number comes from.
        assert_eq!(
            format!("{:08X}{:08X}", le32(&info, 16), le32(&info, 12)),
            found.serial
        );
        assert!(info[20..].iter().all(|b| *b == 0));

        // EXCLUSIVE_ACCESS (EXCLUSIVE_AND_EJECT): the drive's medium goes
        // away while picotool works.
        rig.picoboot(pb, PC_EXCLUSIVE_ACCESS, &[2], Data::None)
            .expect("EXCLUSIVE_ACCESS");
        let (_, csw) = rig.scsi(msc, &[0; 6], Data::None);
        assert_eq!(csw.status, 1, "TEST UNIT READY on an ejected drive");
        let (sense, _) = rig.scsi(msc, &[0x03, 0, 0, 0, 18, 0], Data::In(18));
        assert_eq!(
            (sense[2] & 0xf, sense[12]),
            (2, 0x3a),
            "not ready, no medium"
        );

        rig.picoboot(pb, PC_EXIT_XIP, &[], Data::None)
            .expect("EXIT_XIP");

        // A blank flash reads back erased.
        let size = image.len() as u32;
        let before = rig
            .picoboot(pb, PC_READ, &range(XIP_BASE, 256), Data::In(256))
            .expect("READ");
        assert!(before.iter().all(|b| *b == 0xff));

        // Erase is by whole sectors, or the ROM refuses the range.
        let bad = rig
            .picoboot(
                pb,
                PC_FLASH_ERASE,
                &range(XIP_BASE + 0x100, 4096),
                Data::None,
            )
            .expect_err("an unaligned erase");
        assert_eq!(bad.status, 5, "PICOBOOT_BAD_ALIGNMENT: {bad:?}");
        rig.picoboot(pb, PC_FLASH_ERASE, &range(XIP_BASE, size), Data::None)
            .expect("FLASH_ERASE");
        rig.picoboot(pb, PC_WRITE, &range(XIP_BASE, size), Data::Out(&image))
            .expect("WRITE");
        let back = rig
            .picoboot(pb, PC_READ, &range(XIP_BASE, size), Data::In(image.len()))
            .expect("READ");
        assert!(back == image, "{}: the flash holds the image", rom.0);

        // An address outside flash and RAM is refused.
        let bad = rig
            .picoboot(pb, PC_READ, &range(0x4000_0000, 256), Data::In(256))
            .expect_err("a read of the peripherals");
        assert_eq!(bad.status, 4, "PICOBOOT_INVALID_ADDRESS: {bad:?}");

        // REBOOT2, a normal boot in 100 ms.
        let mut args = [0u8; 16];
        args[4..8].copy_from_slice(&100u32.to_le_bytes());
        rig.picoboot(pb, PC_REBOOT2, &args, Data::None)
            .expect("REBOOT2");
        assert!(rig.wait_detached(1_000), "{}: the ROM reboots", rom.0);
        assert!(
            rig.uart_until("done\r\n", 2_000),
            "{}: uart: {:?}",
            rom.0,
            rig.uart
        );
        assert!(rig.uart.contains("rp2350: hello\r\n"), "{:?}", rig.uart);
    }
}

// ---------------------------------------------------------------------
// The other ways in
// ---------------------------------------------------------------------

/// REBOOT2 with type NORMAL after `ms`.
fn reboot_normally(rig: &mut Rig, pb: Pipe, ms: u32) {
    let mut args = [0u8; 16];
    args[4..8].copy_from_slice(&ms.to_le_bytes());
    rig.picoboot(pb, PC_REBOOT2, &args, Data::None)
        .expect("REBOOT2");
}

/// The BOOTSEL button: QSPI CSn held low while the ROM boots sends it to the
/// bootloader although the flash holds a good image (datasheet §5.2.8), and
/// does so again on the next boot for as long as it is held.
#[test]
fn the_bootsel_button_forces_the_bootloader_over_a_valid_image() {
    for rom in ROMS {
        let Some(image) = fixture("hello.bin") else {
            return;
        };
        let mut rig = rig(rom, Some(image.clone()), &[("bootsel", "true")]).unwrap();
        let (_, _, pb) = enumerate_bootsel(&mut rig);
        assert_eq!(rig.uart, "", "{}: the image did not run", rom.0);

        // The image is still there: PICOBOOT reads it back out of the flash.
        let size = image.len().next_multiple_of(256);
        let flash = rig
            .picoboot(pb, PC_READ, &range(XIP_BASE, size as u32), Data::In(size))
            .expect("READ");
        assert!(flash[..image.len()] == image[..], "{}", rom.0);

        // A reboot with the button still down comes back to the bootloader.
        reboot_normally(&mut rig, pb, 10);
        assert!(rig.wait_detached(1_000), "{}: the ROM reboots", rom.0);
        enumerate_bootsel(&mut rig);
        assert_eq!(rig.uart, "", "{}: and still not the image", rom.0);
    }
}

/// Firmware asks the ROM for the bootloader: `rom_reboot` with
/// `REBOOT_TYPE_BOOTSEL`, which arms the watchdog with the ROM's reboot
/// parameters in its scratch registers. This image also asks for the drive
/// to be left out, so what enumerates is `PICOBOOT` alone — and a normal
/// reboot from there runs the image again, which asks again.
#[test]
fn firmware_reboots_into_the_bootloader_with_its_own_parameters() {
    for rom in ROMS {
        let Some(image) = fixture("bootsel.bin") else {
            return;
        };
        let mut rig = rig(rom, Some(image), &[]).unwrap();
        assert!(
            rig.uart_until("rebooting\r\n", 2_000),
            "{}: uart: {:?}",
            rom.0,
            rig.uart
        );
        let found = enumerate(&mut rig);
        assert_eq!(
            (found.vendor, found.product),
            (0x2e8a, 0x000f),
            "{}: {found:x?}\nuart: {:?}",
            rom.0,
            rig.uart
        );
        assert_eq!(found.name, "RP2350 Boot");
        assert_eq!(
            found.msc, None,
            "BOOTSEL_FLAG_DISABLE_MSD_INTERFACE: {found:?}"
        );
        let pb = found.picoboot.expect("the PICOBOOT interface");
        assert_eq!(pb.interface, 0, "which is now the only interface");
        assert!(
            !rig.uart.contains("reboot returned"),
            "the ROM took the request: {:?}",
            rig.uart
        );

        let before = rig.uart.matches("rp2350: bootsel\r\n").count();
        reboot_normally(&mut rig, pb, 10);
        assert!(rig.wait_detached(1_000), "{}: the ROM reboots", rom.0);
        for _ in 0..20_000 {
            if rig.uart.matches("rebooting\r\n").count() > before {
                break;
            }
            rig.step();
        }
        assert_eq!(
            rig.uart.matches("rp2350: bootsel\r\n").count(),
            before + 1,
            "{}: the image ran again: {:?}",
            rom.0,
            rig.uart
        );
    }
}

/// The 1200-baud touch: pico-sdk's `stdio_usb` resets into the bootloader
/// when a host sets its serial port to 1200 baud (`reset_usb_boot(0, 0)` from
/// `tud_cdc_line_coding_cb`), which is how an IDE gets a running board ready
/// for an upload. The board leaves the bus as a serial port and comes back as
/// the `RP2350` drive; a reboot from there is the serial port again.
#[test]
fn a_1200_baud_touch_sends_stdio_usb_firmware_to_the_bootloader() {
    let Some(image) = fixture("usb_cdc.bin") else {
        return;
    };
    let mut rig = rig(ROMS[0], Some(image), &[]).unwrap();
    let found = enumerate(&mut rig);
    assert_eq!(found.name, "Pico", "{found:?}");
    let comm = found.cdc.expect("a CDC communications interface");

    // SET_LINE_CODING (CDC PSTN 1.2 §6.3.10): 1200 baud, 8N1.
    let coding = [0xb0, 0x04, 0x00, 0x00, 0, 0, 8];
    rig.control_out(
        SetupPacket {
            request_type: 0x21,
            request: 0x20,
            value: 0,
            index: comm,
            length: 7,
        },
        &coding,
    );
    assert!(
        rig.wait_detached(1_000),
        "the firmware reboots\nuart: {:?}",
        rig.uart
    );
    let (_, _, pb) = enumerate_bootsel(&mut rig);

    reboot_normally(&mut rig, pb, 10);
    assert!(rig.wait_detached(1_000), "the ROM reboots");
    let again = enumerate(&mut rig);
    assert_eq!(again.name, "Pico", "{again:?}");
}

/// A snapshot taken inside the bootloader — both security states live, the
/// Non-secure stack in the USB RAM, the device configured — resumes in a
/// freshly built machine, whose host carries on reading the drive.
#[test]
fn a_snapshot_taken_in_the_bootloader_resumes_on_a_fresh_board() {
    let Some(mut first) = rig(ROMS[0], None, &[]) else {
        return;
    };
    let (_, msc, _) = enumerate_bootsel(&mut first);
    let volume = Volume::mount(&mut first, msc);
    let snapshot = first.machine.save().expect("it saves");

    let mut second = rig(ROMS[0], None, &[]).unwrap();
    second.machine.load(&snapshot).expect("it loads");
    assert_eq!(
        second.machine.save().expect("it saves"),
        snapshot,
        "a loaded machine saves what it was given"
    );
    // The host's own state is not the machine's.
    assert!(second.bus.connected(0), "the device is back in its socket");
    second.bus.set_enabled(0, true);
    second.hosting = true;
    second.address = first.address;
    second.ep0 = first.ep0;
    second.steps = first.steps;
    second.tag = first.tag;

    let mut read = Vec::new();
    for rig in [&mut first, &mut second] {
        let root = volume.root(rig, msc);
        read.push(volume.read(rig, msc, &root[2]));
    }
    assert_eq!(read[0], read[1]);
    assert!(read[0].starts_with(b"UF2 Bootloader v1.0\n"));
    assert_eq!(
        first.machine.save().expect("it saves"),
        second.machine.save().expect("it saves"),
        "and the two machines are still the same one"
    );
}
