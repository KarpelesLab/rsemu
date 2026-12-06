use super::*;
use crate::bus::usb::{Completion, Speed, UsbDevice};
use crate::host::chardev::CharPort;
use alloc::collections::VecDeque;
use alloc::vec;

/// A configuration with a CDC-ACM function as TinyUSB lays one out: the
/// communications interface with its functional descriptors and
/// notification endpoint, then the data interface.
const CONFIG: [u8; 67] = [
    9, 2, 67, 0, 2, 1, 0, 0x80, 50, // configuration
    9, 4, 0, 0, 1, 2, 2, 0, 0, // interface 0: communications, ACM
    5, 0x24, 0, 0x20, 1, // header
    5, 0x24, 1, 0, 1, // call management
    4, 0x24, 2, 2, // ACM
    5, 0x24, 6, 0, 1, // union
    7, 5, 0x81, 3, 8, 0, 16, // notification, interrupt IN
    9, 4, 1, 0, 2, 0x0a, 0, 0, 0, // interface 1: data
    7, 5, 0x02, 2, 64, 0, 0, // bulk OUT 2
    7, 5, 0x82, 2, 64, 0, 0, // bulk IN 2
];

#[test]
fn the_data_interface_is_found_in_a_configuration() {
    assert_eq!(find_cdc(&CONFIG), Some((0, 2, 2)));
    // No data interface, a truncated descriptor, a data interface with
    // one endpoint: nothing to open.
    assert_eq!(find_cdc(&CONFIG[..44]), None);
    assert_eq!(find_cdc(&CONFIG[..60]), None);
    assert_eq!(find_cdc(&[9, 2, 9, 0, 0, 1, 0, 0x80, 50]), None);
    assert_eq!(find_cdc(&[0, 0, 0]), None);
    // A lone data interface takes its requests on interface 0.
    assert_eq!(find_cdc(&CONFIG[44..]), Some((0, 2, 2)));
}

/// A serial device as a guest's would look from the bus: it answers the
/// standard requests, takes the two class requests, and has a queue each
/// way on endpoint 2.
#[derive(Debug, Default)]
struct Serial {
    inner: Mutex<SerialState>,
}

#[derive(Debug, Default)]
struct SerialState {
    address: u8,
    configured: bool,
    lines: u16,
    coding: Vec<u8>,
    /// The data stage of the control transfer in flight.
    reply: VecDeque<u8>,
    expect: usize,
    setup: Option<SetupPacket>,
    to_host: VecDeque<u8>,
    from_host: Vec<u8>,
    frames: u32,
    resets: u32,
    pending_address: Option<u8>,
    /// `NAK` this many bulk OUT packets before taking one.
    busy: u32,
}

impl UsbDevice for Serial {
    fn speed(&self) -> Speed {
        Speed::Full
    }

    fn address(&self) -> DeviceAddress {
        DeviceAddress(self.inner.lock().address)
    }

    fn bus_reset(&self) {
        let mut s = self.inner.lock();
        s.address = 0;
        s.configured = false;
        s.resets += 1;
    }

    fn start_of_frame(&self, _frame: u16) {
        self.inner.lock().frames += 1;
    }

    fn setup(&self, endpoint: u8, packet: SetupPacket) -> Status {
        assert_eq!(endpoint, 0);
        let mut s = self.inner.lock();
        s.reply.clear();
        s.expect = 0;
        let device: [u8; 18] = [
            18, 1, 0, 2, 0xef, 2, 1, 64, 0x8a, 0x2e, 0x0a, 0, 0, 1, 0, 0, 0, 1,
        ];
        match (packet.request_type, packet.request) {
            (0x80, 6) => {
                let all: &[u8] = match packet.value >> 8 {
                    1 => &device,
                    2 => &CONFIG,
                    _ => return Status::Stall,
                };
                let n = all.len().min(usize::from(packet.length));
                s.reply.extend(&all[..n]);
            }
            (0x00, 5) => s.pending_address = Some(packet.value as u8),
            (0x00, 9) => s.configured = packet.value == 1,
            (0x21, 0x20) => s.expect = usize::from(packet.length),
            (0x21, 0x22) => s.lines = packet.value,
            _ => return Status::Stall,
        }
        s.setup = Some(packet);
        Status::Ack
    }

    fn transfer_in(&self, endpoint: u8, buf: &mut [u8]) -> Completion {
        let mut s = self.inner.lock();
        match endpoint {
            0 => {
                // The data stage, or the status stage of a request that
                // had none: where a new address takes.
                if s.reply.is_empty()
                    && let Some(address) = s.pending_address.take()
                {
                    s.address = address;
                }
                let n = s.reply.len().min(buf.len()).min(64);
                for byte in &mut buf[..n] {
                    *byte = s.reply.pop_front().unwrap();
                }
                Completion::ack(n as u64)
            }
            2 if s.configured => {
                if s.to_host.is_empty() {
                    return Completion::nak();
                }
                let n = s.to_host.len().min(buf.len()).min(64);
                for byte in &mut buf[..n] {
                    *byte = s.to_host.pop_front().unwrap();
                }
                Completion::ack(n as u64)
            }
            _ => Completion::stall(),
        }
    }

    fn transfer_out(&self, endpoint: u8, buf: &[u8]) -> Completion {
        let mut s = self.inner.lock();
        match endpoint {
            0 => {
                if s.expect > 0 {
                    s.coding = buf.to_vec();
                    s.expect = 0;
                }
                Completion::ack(buf.len() as u64)
            }
            2 if s.configured => {
                if s.busy > 0 {
                    s.busy -= 1;
                    return Completion::nak();
                }
                s.from_host.extend_from_slice(buf);
                Completion::ack(buf.len() as u64)
            }
            _ => Completion::stall(),
        }
    }
}

/// What [`Device::save`] writes, loaded into `restored`.
fn round_trip(saved: &CdcHost, restored: &CdcHost) {
    let mut bytes = Vec::new();
    saved.save_to(&mut bytes).unwrap();
    restored.load_from(&mut ChunkReader::new(&bytes)).unwrap();
    Device::after_load(restored);
    let mut again = Vec::new();
    restored.save_to(&mut again).unwrap();
    assert_eq!(again, bytes, "a loaded host saves what it was given");
}

struct Bench {
    host: CdcHost,
    bus: Arc<UsbBus>,
    port: Arc<CharPort>,
    device: Arc<Serial>,
}

fn bench() -> Bench {
    let bus = Arc::new(UsbBus::new(1));
    let port = Arc::new(CharPort::new());
    let host = CdcHost::with_parts(Arc::clone(&bus), 0, port.clone(), true);
    Bench {
        host,
        bus,
        port,
        device: Arc::new(Serial::default()),
    }
}

impl Bench {
    fn plug(&self) {
        self.bus.attach(0, self.device.clone()).unwrap();
    }

    /// Run the host's events up to frame `to`, as a scheduler would.
    fn run_to(&self, to: u64) {
        while let Some(at) = Device::next_event_tick(&self.host)
            && at <= to
        {
            Device::advance_to(&self.host, at);
        }
        Device::advance_to(&self.host, to);
    }

    fn events_to(&self, to: u64) -> u32 {
        let mut events = 0;
        while let Some(at) = Device::next_event_tick(&self.host)
            && at <= to
        {
            Device::advance_to(&self.host, at);
            events += 1;
        }
        events
    }
}

#[test]
fn an_empty_port_is_looked_at_ten_times_a_second_and_asked_nothing() {
    let b = bench();
    assert!(Device::is_lazy(&b.host));
    assert_eq!(b.events_to(1000), 10);
    assert!(!b.bus.enabled(0));
    assert!(!b.host.is_open());
}

#[test]
fn a_disabled_host_is_not_there() {
    let bus = Arc::new(UsbBus::new(1));
    let host = CdcHost::with_parts(Arc::clone(&bus), 0, Arc::new(CharPort::new()), false);
    let device = Arc::new(Serial::default());
    bus.attach(0, device.clone()).unwrap();
    assert!(!Device::is_lazy(&host));
    assert_eq!(Device::next_event_tick(&host), None);
    Device::advance_to(&host, 5000);
    assert_eq!(device.inner.lock().resets, 0);
    assert!(!bus.enabled(0));
}

#[test]
fn a_serial_device_is_enumerated_opened_and_bridged_both_ways() {
    let b = bench();
    b.plug();
    b.run_to(400);
    assert!(b.host.is_open(), "{:?}", b.host);
    {
        let s = b.device.inner.lock();
        assert_eq!(s.resets, 1, "one bus reset");
        assert_eq!(s.address, ADDRESS);
        assert!(s.configured);
        assert_eq!(s.coding, LINE_CODING, "SET_LINE_CODING");
        assert_eq!(s.lines, 3, "DTR and RTS");
        assert!(s.frames > 100, "a frame a millisecond: {}", s.frames);
    }
    assert!(b.bus.enabled(0));

    // Device to host: more than a frame's worth arrives whole, in order.
    let text: Vec<u8> = (0..1500u32).map(|i| b'a' + (i % 26) as u8).collect();
    b.device.inner.lock().to_host.extend(text.iter());
    b.run_to(410);
    assert_eq!(b.port.drain(), text);

    // Host to device, through a device that is busy for a few frames:
    // the packet is kept, not dropped and not repeated.
    b.device.inner.lock().busy = 3;
    assert_eq!(b.port.feed(b"hello\n"), 6);
    b.run_to(412);
    assert_eq!(b.device.inner.lock().from_host, b"");
    b.run_to(420);
    assert_eq!(b.device.inner.lock().from_host, b"hello\n");
    let long = vec![b'x'; 200];
    b.port.feed(&long);
    b.run_to(430);
    assert_eq!(b.device.inner.lock().from_host[6..], long[..]);
}

#[test]
fn unplugging_goes_back_to_waiting_and_a_second_device_is_enumerated() {
    let b = bench();
    b.plug();
    b.run_to(400);
    assert!(b.host.is_open());
    b.bus.detach(0);
    b.run_to(402);
    assert!(!b.host.is_open());
    let before = b.device.inner.lock().frames;
    b.run_to(1000);
    assert_eq!(b.device.inner.lock().frames, before, "no frames to nobody");
    b.plug();
    b.run_to(1500);
    assert!(b.host.is_open());
    assert_eq!(b.device.inner.lock().resets, 2);
}

/// A device that is not a serial port is configured and left alone, with
/// its frames; one that stalls a descriptor is left alone too.
#[test]
fn a_device_with_no_serial_port_is_left_idle() {
    #[derive(Debug, Default)]
    struct Mute(Mutex<(u8, u32)>);
    impl UsbDevice for Mute {
        fn speed(&self) -> Speed {
            Speed::Full
        }
        fn address(&self) -> DeviceAddress {
            DeviceAddress(self.0.lock().0)
        }
        fn bus_reset(&self) {
            self.0.lock().0 = 0;
        }
        fn start_of_frame(&self, _frame: u16) {
            self.0.lock().1 += 1;
        }
        fn setup(&self, _endpoint: u8, _packet: SetupPacket) -> Status {
            Status::Stall
        }
        fn transfer_in(&self, _endpoint: u8, _dst: &mut [u8]) -> Completion {
            Completion::stall()
        }
        fn transfer_out(&self, _endpoint: u8, _src: &[u8]) -> Completion {
            Completion::stall()
        }
    }
    let b = bench();
    let mute = Arc::new(Mute::default());
    b.bus.attach(0, mute.clone()).unwrap();
    b.run_to(1000);
    assert!(!b.host.is_open());
    assert_eq!(b.host.state.lock().phase, Phase::Idle);
    assert!(mute.0.lock().1 > 500, "it still hears frames");
}

/// A snapshot taken in the middle of enumeration and one taken with the
/// port open both restore to a host that carries on identically.
#[test]
fn snapshots_round_trip_to_identical_state() {
    for stop in [115u64, 400] {
        let saved = bench();
        saved.plug();
        saved.run_to(stop);
        saved.port.feed(b"abc");
        saved.device.inner.lock().busy = 100;
        saved.run_to(stop + 1);

        let restored = bench();
        round_trip(&saved.host, &restored.host);
        // One device lock at a time: the lock-rank check refuses two.
        let was = alloc::format!("{:?}", *saved.host.state.lock());
        assert_eq!(alloc::format!("{:?}", *restored.host.state.lock()), was);
        assert_eq!(
            Device::next_event_tick(&restored.host),
            Device::next_event_tick(&saved.host)
        );
        assert_eq!(
            Device::current_tick(&restored.host),
            Device::current_tick(&saved.host)
        );
        // And it is a working host: given the same device state, it
        // finishes what the first one started.
        if stop == 400 {
            assert!(restored.host.is_open());
            assert_eq!(restored.host.state.lock().pending_out, b"abc");
            assert!(restored.bus.enabled(0), "the port is live again");
        } else {
            assert!(!restored.host.is_open());
            assert!(restored.host.state.lock().phase.framing());
        }
    }
}

#[test]
fn a_corrupt_snapshot_is_refused() {
    let b = bench();
    let bytes = [99u8; 64];
    assert!(b.host.load_from(&mut ChunkReader::new(&bytes)).is_err());
    assert!(b.host.load_from(&mut ChunkReader::new(&[])).is_err());
}

#[test]
fn properties_are_validated() {
    assert!(CdcHost::new(&Props::new().with("bus", "usb")).is_err());
    assert!(CdcHost::new(&Props::new().with("chardev", "c")).is_err());
    let ok = Props::new().with("bus", "usb").with("chardev", "c");
    assert!(CdcHost::new(&ok).is_ok());
    assert!(CdcHost::new(&ok.clone().with("port", 255u64)).is_err());
    assert!(CdcHost::new(&ok.with("speed", "full")).is_err());
}
