//! Host mode, driven the way TinyUSB's `hcd_rp2040.c` drives it, against a
//! device that records what reached it.

use super::*;
use crate::bus::usb::host::get_descriptor;
use crate::dev::rp2::resetin::testkit;
use crate::dev::rp2::tickin::probe::watch;

const SET: u64 = 0x2000;

const SIE_KEEP_ALIVE_EN: u32 = 1 << 10;
const SIE_SOF_EN: u32 = 1 << 9;
const SIE_SOF_SYNC: u32 = 1 << 8;
const SIE_RECEIVE_DATA: u32 = 1 << 3;
const SIE_SEND_DATA: u32 = 1 << 2;
const SIE_SEND_SETUP: u32 = 1 << 1;
const ST_NAK_REC: u32 = 1 << 28;
const NAK_STOP_EPX: u32 = 1 << 26;
/// TinyUSB's `SIE_CTRL_BASE`.
const BASE: u32 = SIE_SOF_EN | SIE_KEEP_ALIVE_EN | SIE_PULLDOWN_EN | SIE_EP0_INT_1BUF;
/// The `EPX` buffer control word, and its control word in the RAM.
const EPX_BUF: u64 = 0x80;
const EPX_CTRL: u64 = 0x100;
/// Where TinyUSB puts `EPX`'s data.
const EPX_DATA: u32 = 0x180;
/// A setup packet on the wire at full speed: 13 + 8 bytes of 32 ticks.
const SETUP_TICKS: u64 = 21 * 32;

/// What an `IN` answers with.
#[derive(Debug, Clone)]
struct Reply {
    endpoint: u8,
    data: Vec<u8>,
    pid: Option<DataPid>,
}

#[derive(Debug, Default)]
struct Log {
    setups: Vec<[u8; 8]>,
    replies: Vec<Reply>,
    outs: Vec<(u8, Vec<u8>, DataPid)>,
    sofs: Vec<u16>,
    resets: u32,
    /// How many tokens to `NAK` before answering.
    naks: u32,
    stall: bool,
}

/// A device that does what it is told and writes down what it is sent.
#[derive(Debug)]
struct Toy {
    speed: Speed,
    address: u8,
    log: Mutex<Log>,
}

impl Toy {
    fn new(speed: Speed, address: u8) -> Arc<Toy> {
        Arc::new(Toy {
            speed,
            address,
            log: Mutex::with_rank(LockRank::DEVICE, Log::default()),
        })
    }

    fn reply(&self, endpoint: u8, data: &[u8], pid: Option<DataPid>) {
        self.log.lock().replies.push(Reply {
            endpoint,
            data: data.to_vec(),
            pid,
        });
    }

    /// `Some(handshake)` when the device is refusing tokens.
    fn refusal(log: &mut Log) -> Option<Status> {
        if log.stall {
            return Some(Status::Stall);
        }
        if log.naks > 0 {
            log.naks -= 1;
            return Some(Status::Nak);
        }
        None
    }
}

impl UsbDevice for Toy {
    fn speed(&self) -> Speed {
        self.speed
    }

    fn address(&self) -> DeviceAddress {
        DeviceAddress(self.address)
    }

    fn bus_reset(&self) {
        self.log.lock().resets += 1;
    }

    fn start_of_frame(&self, frame: u16) {
        self.log.lock().sofs.push(frame);
    }

    fn setup(&self, _endpoint: u8, packet: SetupPacket) -> Status {
        self.log.lock().setups.push(packet.encode());
        Status::Ack
    }

    fn transfer_in(&self, endpoint: u8, dst: &mut [u8]) -> Completion {
        self.transfer_in_pid(endpoint, dst).0
    }

    fn transfer_in_pid(&self, endpoint: u8, dst: &mut [u8]) -> (Completion, Option<DataPid>) {
        let mut log = self.log.lock();
        match Toy::refusal(&mut log) {
            Some(Status::Stall) => return (Completion::stall(), None),
            Some(_) => return (Completion::nak(), None),
            None => {}
        }
        let Some(at) = log.replies.iter().position(|r| r.endpoint == endpoint) else {
            return (Completion::nak(), None);
        };
        let reply = log.replies.remove(at);
        let len = reply.data.len().min(dst.len());
        dst[..len].copy_from_slice(&reply.data[..len]);
        (Completion::ack(len as u64), reply.pid)
    }

    fn transfer_out(&self, endpoint: u8, src: &[u8]) -> Completion {
        self.transfer_out_pid(endpoint, src, DataPid::Data0)
    }

    fn transfer_out_pid(&self, endpoint: u8, src: &[u8], pid: DataPid) -> Completion {
        let mut log = self.log.lock();
        match Toy::refusal(&mut log) {
            Some(Status::Stall) => return Completion::stall(),
            Some(_) => return Completion::nak(),
            None => {}
        }
        log.outs.push((endpoint, src.to_vec(), pid));
        Completion::ack(src.len() as u64)
    }
}

fn rd(dev: &Usb, offset: u64) -> u32 {
    testkit::rd(dev, offset)
}

fn wr(dev: &Usb, offset: u64, value: u32) {
    testkit::wr(dev, offset, value);
}

/// A write to the control words, as the CPU makes it.
fn set_ctl(dev: &Usb, offset: u64, value: u32) {
    ControlWords {
        regs: Arc::clone(&dev.regs),
    }
    .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
    .unwrap();
}

fn ctl(dev: &Usb, offset: u64) -> u32 {
    dev.regs.state.lock().ctl32(offset as usize)
}

fn fill(dev: &Usb, offset: u64, bytes: &[u8]) {
    dev.regs
        .data
        .write_at(offset - CTL_BYTES as u64, bytes)
        .unwrap();
}

fn buffer(dev: &Usb, offset: u64, len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    dev.regs
        .data
        .read_at(offset - CTL_BYTES as u64, &mut out)
        .unwrap();
    out
}

/// A controller with `toy` in its socket, initialised as `hcd_init` does.
fn host_with(toy: &Arc<Toy>) -> Usb {
    let bus = Arc::new(UsbBus::new(1));
    bus.attach(0, Arc::clone(toy) as Arc<dyn UsbDevice>).unwrap();
    let dev = Usb::with_bus(bus, 0).unwrap();
    wr(&dev, USB_MUXING, MUX_TO_PHY | (1 << 3));
    wr(&dev, USB_PWR, PWR_VBUS_DETECT | PWR_VBUS_DETECT_EN);
    wr(&dev, MAIN_CTRL, MAIN_EN | MAIN_HOST);
    wr(&dev, SIE_CTRL, BASE);
    dev
}

/// Run to the controller's next event.
fn step(dev: &Usb) {
    let at = Device::next_event_tick(dev).expect("something is scheduled");
    Device::advance_to(dev, at);
}

/// `_hw_endpoint_init` for `EPX`: enabled, an interrupt per buffer, control.
fn epx_init(dev: &Usb) {
    fill(
        dev,
        EPX_CTRL,
        &(EP_CTRL_ENABLE | EP_CTRL_PER_BUFFER | EPX_DATA).to_le_bytes(),
    );
}

/// The eight bytes at the bottom of the RAM, a byte at a time as
/// `hcd_setup_send` writes them.
fn put_setup(dev: &Usb, packet: SetupPacket) {
    for (i, byte) in packet.encode().iter().enumerate() {
        ControlWords {
            regs: Arc::clone(&dev.regs),
        }
        .write(i as u64, &[*byte], MemAttrs::DEFAULT)
        .unwrap();
    }
}

/// `hcd_setup_send`.
fn send_setup(dev: &Usb, address: u8, packet: SetupPacket) {
    put_setup(dev, packet);
    epx_init(dev);
    wr(dev, ADDR_ENDP, u32::from(address));
    wr(dev, SIE_CTRL, BASE | SIE_SEND_SETUP);
    wr(dev, SIE_CTRL, BASE | SIE_SEND_SETUP | SIE_START_TRANS);
}

/// `hcd_edpt_xfer` on `EPX`: arm the buffer control word, then start.
fn start_data(dev: &Usb, address: u8, endpoint: u8, buf_ctrl: u32, dir: u32) {
    set_ctl(dev, EPX_BUF, buf_ctrl & !BUF_AVAIL);
    set_ctl(dev, EPX_BUF, buf_ctrl);
    wr(dev, ADDR_ENDP, u32::from(address) | (u32::from(endpoint) << 16));
    wr(dev, SIE_CTRL, BASE | dir);
    wr(dev, SIE_CTRL, BASE | dir | SIE_START_TRANS);
}

#[test]
fn what_is_in_the_socket_is_a_speed_and_a_connection_event() {
    for (speed, code, line) in [
        (Speed::Full, 2, LINE_J),
        (Speed::Low, 1, 0b10),
        // A USB 1.1 PHY does not see a high-speed-only device.
        (Speed::High, 0, 0),
    ] {
        let toy = Toy::new(speed, 0);
        let dev = host_with(&toy);
        let status = rd(&dev, SIE_STATUS);
        assert_eq!((status & ST_SPEED) >> 8, code, "{speed}");
        assert_eq!((status >> ST_LINE_STATE_SHIFT) & 3, line, "{speed}");
        assert_eq!(rd(&dev, INTR) & INT_HOST_CONN_DIS != 0, code != 0);
        assert_eq!(dev.bus().enabled(0), code != 0, "addressable at once");
        assert!(!dev.is_attached(), "the device half is off the bus");
    }

    let toy = Toy::new(Speed::Full, 0);
    let dev = host_with(&toy);
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    wr(&dev, INTE, INT_HOST_CONN_DIS);
    assert!(irq.is_high());
    // `hcd_rp2040_irq`: clear by writing the read-only `SPEED` field.
    wr(&dev, SIE_STATUS + 0x3000, ST_SPEED);
    assert!(!irq.is_high());
    assert_eq!((rd(&dev, SIE_STATUS) & ST_SPEED) >> 8, 2, "still there");
    // Unplugged: seen at the next frame.
    dev.bus().detach(0);
    step(&dev);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_SPEED, 0);
    assert!(irq.is_high());
    wr(&dev, SIE_STATUS, ST_SPEED);
    // And plugged back in.
    dev.bus()
        .attach(0, Arc::clone(&toy) as Arc<dyn UsbDevice>)
        .unwrap();
    step(&dev);
    assert_eq!((rd(&dev, SIE_STATUS) & ST_SPEED) >> 8, 2);
    assert!(irq.is_high());
    assert_eq!(toy.log.lock().resets, 0, "nobody reset the bus");
    wr(&dev, SIE_CTRL + SET, SIE_RESET_BUS);
    assert_eq!(toy.log.lock().resets, 1);
    assert!(dev.bus().enabled(0));
    assert_eq!(rd(&dev, SIE_CTRL) & SIE_RESET_BUS, 0, "self-clearing");
}

#[test]
fn a_frame_starts_every_millisecond_while_sof_is_enabled() {
    let toy = Toy::new(Speed::Full, 0);
    let dev = host_with(&toy);
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));
    wr(&dev, SOF_WR, 0x7fe);
    for _ in 0..3 {
        step(&dev);
    }
    assert_eq!(Device::current_tick(&dev), 3 * FRAME_TICKS);
    assert_eq!(toy.log.lock().sofs, [0x7fe, 0x7ff, 0], "eleven bits");
    assert_ne!(rd(&dev, INTR) & INT_HOST_SOF, 0);
    assert_eq!(rd(&dev, SOF_RD), 0, "the last one sent");
    assert_eq!(rd(&dev, INTR) & INT_HOST_SOF, 0, "cleared by the read");
    // Frames stop with their enables, and with them every event.
    wr(&dev, SIE_CTRL, SIE_PULLDOWN_EN);
    assert_eq!(Device::next_event_tick(&dev), None);
    // A low-speed bus gets keep-alives, which are not a `SOF`.
    let slow = Toy::new(Speed::Low, 0);
    let dev = host_with(&slow);
    step(&dev);
    assert!(slow.log.lock().sofs.is_empty());
    assert_ne!(rd(&dev, INTR) & INT_HOST_SOF, 0, "the frame still counts");
    step(&dev);
    assert_eq!(rd(&dev, SOF_RD), 1);
}

/// `GET_DESCRIPTOR` as TinyUSB issues it: three `START_TRANS`, one a stage.
#[test]
fn a_control_read_is_a_setup_an_in_and_a_zero_length_out() {
    let toy = Toy::new(Speed::Full, 5);
    let dev = host_with(&toy);
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    wr(
        &dev,
        INTE,
        INT_BUFF_STATUS | INT_TRANS_COMPLETE | INT_STALL | INT_ERROR_RX_TIMEOUT,
    );
    let request = get_descriptor(1, 0, 18);
    send_setup(&dev, 5, request);
    // The packet takes its time on the wire: nothing has happened yet.
    assert!(toy.log.lock().setups.is_empty());
    assert_eq!(Device::next_event_tick(&dev), Some(SETUP_TICKS));
    step(&dev);
    assert_eq!(toy.log.lock().setups, [request.encode()]);
    // "A setup packet is sent when no data in or data out transaction
    // follows": TinyUSB waits for exactly this.
    assert_ne!(rd(&dev, SIE_STATUS) & ST_TRANS_COMPLETE, 0);
    assert!(irq.is_high());
    wr(&dev, SIE_STATUS + 0x3000, ST_TRANS_COMPLETE);
    assert!(!irq.is_high());
    assert_eq!(rd(&dev, BUFF_STATUS), 0);

    // The data stage: 18 bytes, DATA1, the last buffer.
    let descriptor: Vec<u8> = (100..118).collect();
    toy.reply(0, &descriptor, Some(DataPid::Data1));
    let started = Device::current_tick(&dev);
    start_data(
        &dev,
        5,
        0,
        18 | BUF_AVAIL | BUF_PID | BUF_LAST | BUF_SEL,
        SIE_RECEIVE_DATA,
    );
    assert_eq!(
        Device::next_event_tick(&dev),
        Some(started + (13 + 18) * 32),
        "an 18-byte packet and its overhead"
    );
    step(&dev);
    assert_eq!(buffer(&dev, u64::from(EPX_DATA), 18), descriptor);
    assert_eq!(ctl(&dev, EPX_BUF), 18 | BUF_FULL | BUF_PID | BUF_LAST);
    assert_eq!(rd(&dev, BUFF_STATUS), 1);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_TRANS_COMPLETE, 0);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_RX_SHORT_PACKET, 0);
    wr(&dev, BUFF_STATUS + 0x3000, 1);
    wr(&dev, SIE_STATUS + 0x3000, ST_TRANS_COMPLETE);

    // The status stage.
    start_data(
        &dev,
        5,
        0,
        BUF_AVAIL | BUF_FULL | BUF_PID | BUF_LAST | BUF_SEL,
        SIE_SEND_DATA,
    );
    step(&dev);
    assert_eq!(toy.log.lock().outs, [(0, Vec::new(), DataPid::Data1)]);
    assert_eq!(ctl(&dev, EPX_BUF), BUF_PID | BUF_LAST, "FULL is cleared");
    assert_eq!(rd(&dev, BUFF_STATUS), 1);
    assert_eq!(
        Device::next_event_tick(&dev),
        Some(FRAME_TICKS),
        "nothing is scheduled but the next frame"
    );
}

#[test]
fn a_transfer_of_several_buffers_waits_for_each_to_be_armed() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    epx_init(&dev);
    toy.reply(2, &[1; 64], None);
    toy.reply(2, &[2; 64], None);
    toy.reply(2, &[3; 10], None);
    start_data(&dev, 1, 2, 64 | BUF_AVAIL, SIE_RECEIVE_DATA);
    step(&dev);
    assert_eq!(buffer(&dev, u64::from(EPX_DATA), 64), [1; 64]);
    assert_eq!(rd(&dev, BUFF_STATUS), 1);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_TRANS_COMPLETE, 0, "not the last");
    // The buffer is the firmware's: the controller waits, with no event.
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));
    assert_eq!(toy.log.lock().replies.len(), 2);
    // The write that hands it back is what sends the next token.
    wr(&dev, BUFF_STATUS, 1);
    let armed = Device::current_tick(&dev);
    set_ctl(&dev, EPX_BUF, 64 | BUF_AVAIL | BUF_PID);
    assert_eq!(Device::next_event_tick(&dev), Some(armed + (13 + 64) * 32));
    step(&dev);
    assert_eq!(buffer(&dev, u64::from(EPX_DATA), 64), [2; 64]);
    // A short packet ends the transfer whatever `LAST` says.
    wr(&dev, BUFF_STATUS, 1);
    set_ctl(&dev, EPX_BUF, 64 | BUF_AVAIL);
    step(&dev);
    assert_eq!(ctl(&dev, EPX_BUF), 10 | BUF_FULL);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_RX_SHORT_PACKET, 0);
    wr(&dev, BUFF_STATUS, 1);
    set_ctl(&dev, EPX_BUF, 64 | BUF_AVAIL);
    assert_eq!(
        Device::next_event_tick(&dev),
        Some(FRAME_TICKS),
        "the transfer is over: arming a buffer starts nothing"
    );
}

/// TinyUSB arms both buffers of `EPX` for anything longer than a packet,
/// with one interrupt for the pair.
#[test]
fn a_double_buffered_transfer_alternates_and_reports_an_early_end() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    let ctrl = EP_CTRL_ENABLE | EP_CTRL_DOUBLE | EP_CTRL_PER_TWO | EPX_DATA;
    fill(&dev, EPX_CTRL, &ctrl.to_le_bytes());
    let b0 = 64 | BUF_AVAIL | BUF_PID | BUF_SEL;
    let b1 = 11 | BUF_AVAIL | BUF_LAST;
    toy.reply(0, &[7; 64], Some(DataPid::Data1));
    toy.reply(0, &[8; 11], Some(DataPid::Data0));
    start_data(&dev, 1, 0, b0 | (b1 << 16), SIE_RECEIVE_DATA);
    step(&dev);
    assert_eq!(rd(&dev, BUFF_STATUS), 0, "one of two");
    step(&dev);
    assert_eq!(buffer(&dev, u64::from(EPX_DATA), 64), [7; 64]);
    assert_eq!(buffer(&dev, u64::from(EPX_DATA) + 64, 11), [8; 11]);
    assert_eq!(rd(&dev, BUFF_STATUS), 1);
    assert_eq!(
        ctl(&dev, EPX_BUF),
        (64 | BUF_FULL | BUF_PID) | ((11 | BUF_FULL | BUF_LAST) << 16)
    );

    // The device answers the first of the two with less than was asked for:
    // the transfer is over, and the firmware is told.
    wr(&dev, BUFF_STATUS, 1);
    wr(&dev, SIE_STATUS, u32::MAX);
    toy.reply(0, &[9; 20], Some(DataPid::Data1));
    start_data(&dev, 1, 0, b0 | (b1 << 16), SIE_RECEIVE_DATA);
    step(&dev);
    assert_eq!(rd(&dev, BUFF_STATUS), 1);
    assert_eq!(rd(&dev, BUFF_CPU_SHOULD_HANDLE) & 1, 0, "buffer 0");
    assert_eq!(ctl(&dev, EPX_BUF) & 0xffff, 20 | BUF_FULL | BUF_PID);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_RX_SHORT_PACKET, 0);
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));
}

#[test]
fn a_nak_is_retried_after_nak_poll_or_stops_the_transfer() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    epx_init(&dev);
    toy.log.lock().naks = 3;
    toy.reply(1, b"late", None);
    start_data(&dev, 1, 1, 64 | BUF_AVAIL | BUF_LAST, SIE_RECEIVE_DATA);
    step(&dev);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_NAK_REC, 0);
    assert_eq!(rd(&dev, BUFF_STATUS), 0);
    // `DELAY_FS` resets to 16 microseconds.
    let after = Device::current_tick(&dev);
    assert_eq!(Device::next_event_tick(&dev), Some(after + 16 * 48));
    step(&dev);
    step(&dev);
    assert_eq!((rd(&dev, NAK_POLL) >> 10) & 0x3f, 3, "RETRY_COUNT");
    step(&dev);
    assert_eq!(buffer(&dev, u64::from(EPX_DATA), 4), b"late");
    assert_eq!(rd(&dev, BUFF_STATUS), 1);

    // With `STOP_EPX_ON_NAK` the first one ends it, and says so.
    wr(&dev, BUFF_STATUS, 1);
    wr(&dev, NAK_POLL + SET, NAK_STOP_EPX);
    toy.log.lock().naks = 1;
    start_data(&dev, 1, 1, 64 | BUF_AVAIL | BUF_LAST, SIE_RECEIVE_DATA);
    step(&dev);
    assert_ne!(rd(&dev, NAK_POLL) & NAK_EPX_STOPPED, 0);
    assert_ne!(rd(&dev, INTR) & INT_EPX_STOPPED, 0);
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));
    wr(&dev, NAK_POLL, NAK_POLL_RESET | NAK_STOP_EPX | NAK_EPX_STOPPED);
    assert_eq!(rd(&dev, INTR) & INT_EPX_STOPPED, 0, "write one to clear");
    assert_ne!(rd(&dev, NAK_POLL) & NAK_STOP_EPX, 0);
}

#[test]
fn a_stall_and_a_device_that_is_not_there() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    epx_init(&dev);
    toy.log.lock().stall = true;
    start_data(
        &dev,
        1,
        0,
        4 | BUF_AVAIL | BUF_FULL | BUF_LAST,
        SIE_SEND_DATA,
    );
    step(&dev);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_STALL_REC, 0);
    assert_ne!(rd(&dev, INTR) & INT_STALL, 0);
    assert_ne!(ctl(&dev, EPX_BUF) & BUF_STALL, 0, "STALL received");
    assert_eq!(rd(&dev, BUFF_STATUS), 0);
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));

    // Nothing answers at address 9.
    wr(&dev, SIE_STATUS, u32::MAX);
    send_setup(&dev, 9, get_descriptor(1, 0, 8));
    step(&dev);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_RX_TIMEOUT, 0);
    assert_ne!(rd(&dev, INTR) & INT_ERROR_RX_TIMEOUT, 0);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_TRANS_COMPLETE, 0);
    assert!(toy.log.lock().setups.is_empty());

    // `STOP_TRANS` abandons a transfer before its token goes out.
    send_setup(&dev, 1, get_descriptor(1, 0, 8));
    wr(&dev, SIE_CTRL + SET, SIE_STOP_TRANS);
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));
    step(&dev);
    assert!(toy.log.lock().setups.is_empty());
}

#[test]
fn sof_sync_holds_a_transfer_for_the_next_frame() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    Device::advance_to(&dev, 1000);
    put_setup(&dev, get_descriptor(1, 0, 8));
    epx_init(&dev);
    wr(&dev, ADDR_ENDP, 1);
    wr(&dev, SIE_CTRL, BASE | SIE_SOF_SYNC | SIE_SEND_SETUP);
    wr(
        &dev,
        SIE_CTRL,
        BASE | SIE_SOF_SYNC | SIE_SEND_SETUP | SIE_START_TRANS,
    );
    step(&dev);
    assert_eq!(Device::current_tick(&dev), FRAME_TICKS, "the frame first");
    assert!(toy.log.lock().setups.is_empty());
    step(&dev);
    assert_eq!(Device::current_tick(&dev), FRAME_TICKS + SETUP_TICKS);
    assert_eq!(toy.log.lock().setups.len(), 1);
}

/// TinyUSB's interrupt and bulk endpoints: a slot polled by the controller.
#[test]
fn an_interrupt_endpoint_is_polled_after_the_sof_at_its_interval() {
    let toy = Toy::new(Speed::Full, 3);
    let dev = host_with(&toy);
    // Slot 2: endpoint 1 IN of device 3, every 4 ms, buffer at 0x200.
    let ctrl = EP_CTRL_ENABLE | EP_CTRL_PER_BUFFER | (3 << EP_CTRL_TYPE_SHIFT) | (3 << 16) | 0x200;
    set_ctl(&dev, 0x08 + 8, ctrl);
    wr(&dev, ADDR_ENDP + 8, 3 | (1 << 16));
    wr(&dev, INT_EP_CTRL + SET, 1 << 2);
    set_ctl(&dev, 0x80 + 16, 8 | BUF_AVAIL);

    // Polled on the first frame: a NAK, which is nothing at all.
    step(&dev);
    assert_eq!(rd(&dev, BUFF_STATUS), 0);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_NAK_REC, 0);
    // A report is ready, and is not collected until the interval is up.
    toy.reply(1, &[1, 2, 3], None);
    for _ in 0..3 {
        step(&dev);
        assert_eq!(rd(&dev, BUFF_STATUS), 0);
    }
    step(&dev);
    assert_eq!(Device::current_tick(&dev), 5 * FRAME_TICKS);
    assert_eq!(rd(&dev, BUFF_STATUS), 1 << 4, "slot 2");
    assert_eq!(buffer(&dev, 0x200, 3), [1, 2, 3]);
    assert_eq!(ctl(&dev, 0x80 + 16), 3 | BUF_FULL);
    // Full and unacknowledged: not polled again.
    toy.reply(1, &[4], None);
    for _ in 0..8 {
        step(&dev);
    }
    assert_eq!(toy.log.lock().replies.len(), 1);

    // An OUT slot sends what is armed, in the direction `INTEP_DIR` says.
    set_ctl(&dev, 0x08, EP_CTRL_ENABLE | EP_CTRL_PER_BUFFER | (2 << EP_CTRL_TYPE_SHIFT) | 0x240);
    wr(&dev, ADDR_ENDP + 4, 3 | (2 << 16) | (1 << 25));
    wr(&dev, INT_EP_CTRL + SET, 1 << 1);
    fill(&dev, 0x240, b"bulk out");
    set_ctl(&dev, 0x80 + 8, 8 | BUF_AVAIL | BUF_FULL | BUF_PID | BUF_LAST);
    step(&dev);
    assert_eq!(
        toy.log.lock().outs,
        [(2, b"bulk out".to_vec(), DataPid::Data1)]
    );
    assert_eq!(rd(&dev, BUFF_STATUS), (1 << 4) | (1 << 2));
    assert_eq!(ctl(&dev, 0x80 + 8), 8 | BUF_PID | BUF_LAST);
    // Disabled in `INT_EP_CTRL`, a slot is left alone.
    wr(&dev, INT_EP_CTRL, 0);
    set_ctl(&dev, 0x80 + 8, 8 | BUF_AVAIL | BUF_FULL);
    step(&dev);
    assert_eq!(toy.log.lock().outs.len(), 1);
}

#[test]
fn a_packet_with_the_wrong_pid_is_a_sequence_error() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    epx_init(&dev);
    toy.reply(0, b"again", Some(DataPid::Data0));
    start_data(&dev, 1, 0, 64 | BUF_AVAIL | BUF_PID | BUF_LAST, SIE_RECEIVE_DATA);
    step(&dev);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_DATA_SEQ_ERROR, 0);
    assert_ne!(rd(&dev, INTR) & INT_ERROR_DATA_SEQ, 0);
    assert_eq!(rd(&dev, BUFF_STATUS), 0, "and the buffer is untouched");
    assert_eq!(ctl(&dev, EPX_BUF), 64 | BUF_AVAIL | BUF_PID | BUF_LAST);
}

#[test]
fn leaving_host_mode_stops_everything_and_frees_the_socket() {
    let toy = Toy::new(Speed::Full, 1);
    let dev = host_with(&toy);
    send_setup(&dev, 1, get_descriptor(1, 0, 8));
    wr(&dev, MAIN_CTRL, MAIN_EN);
    assert_eq!(Device::next_event_tick(&dev), None);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_SPEED, 0);
    assert!(toy.log.lock().setups.is_empty());
    // The same when `clk_usb` stops under a running host: time stands still.
    let dev = host_with(&toy);
    assert_eq!(Device::next_event_tick(&dev), Some(FRAME_TICKS));
    let clocks = crate::dev::rp2::clocks::Clocks::new(&Props::new()).unwrap();
    dev.connect_clocks(clocks.rates());
    Device::advance_to(&dev, 10 * FRAME_TICKS);
    assert!(toy.log.lock().sofs.is_empty());
    assert_eq!(Device::next_event_tick(&dev), Some(11 * FRAME_TICKS));
}

#[test]
fn a_snapshot_round_trips_with_a_host_transfer_in_flight() {
    let toy = Toy::new(Speed::Full, 5);
    let saved = host_with(&toy);
    let ctrl = EP_CTRL_ENABLE | EP_CTRL_PER_BUFFER | (3 << EP_CTRL_TYPE_SHIFT) | (9 << 16) | 0x200;
    set_ctl(&saved, 0x08, ctrl);
    wr(&saved, ADDR_ENDP + 4, 5 | (1 << 16));
    wr(&saved, INT_EP_CTRL, 1 << 1);
    set_ctl(&saved, 0x80 + 8, 8 | BUF_AVAIL);
    step(&saved);
    let request = get_descriptor(1, 0, 18);
    send_setup(&saved, 5, request);

    let restored = host_with(&Toy::new(Speed::Full, 5));
    crate::dev::rp2::round_trip(&saved, &restored);
    let before = saved.regs.state.lock().clone();
    assert_eq!(before, *restored.regs.state.lock());
    assert_ne!(before.host, host::HostState::idle());
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&saved)
    );
    assert!(restored.bus().enabled(0), "the port is the host's again");
    // And the transfer finishes on the restored controller. (Its own toy
    // answers: a bus is wiring, not state.)
    step(&saved);
    assert_eq!(toy.log.lock().setups, [request.encode()]);
    step(&restored);
    assert_ne!(rd(&restored, SIE_STATUS) & ST_TRANS_COMPLETE, 0);
    let after = saved.regs.state.lock().clone();
    assert_eq!(after, *restored.regs.state.lock());
}
