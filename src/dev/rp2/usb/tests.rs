//! The register file and the device side, driven the way TinyUSB's
//! `dcd_rp2040.c` and the boot ROM's `usb_device.c` drive them, with the bus's
//! transaction methods as the host.

use super::*;
use crate::bus::usb::host::{ControlTransfer, Progress, get_descriptor};
use crate::core::space::RegionKind;
use crate::dev::rp2::resetin::testkit;
use crate::dev::rp2::tickin::probe::watch;

const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

fn dev() -> Usb {
    Usb::with_bus(Arc::new(UsbBus::new(1)), 0).unwrap()
}

fn rd(dev: &Usb, offset: u64) -> u32 {
    testkit::rd(dev, offset)
}

fn wr(dev: &Usb, offset: u64, value: u32) {
    testkit::wr(dev, offset, value);
}

/// The dual-port RAM as the bus reaches it.
fn ram(dev: &Usb) -> RegionRef {
    dev.region("dpram").unwrap()
}

/// A word of the control area, the way the CPU reads it.
fn ctl(dev: &Usb, offset: usize) -> u32 {
    dev.regs.state.lock().ctl32(offset)
}

fn set_ctl(dev: &Usb, offset: u64, value: u32) {
    let aperture = ControlWords {
        regs: Arc::clone(&dev.regs),
    };
    aperture
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

/// Bytes of a packet buffer (RAM offset `0x100` and up).
fn buffer(dev: &Usb, offset: u64, len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    dev.regs
        .data
        .read_at(offset - CTL_BYTES as u64, &mut out)
        .unwrap();
    out
}

fn fill(dev: &Usb, offset: u64, bytes: &[u8]) {
    dev.regs
        .data
        .write_at(offset - CTL_BYTES as u64, bytes)
        .unwrap();
}

const fn buf_ctrl(n: u64, out: bool) -> u64 {
    0x80 + 8 * n + if out { 4 } else { 0 }
}

const fn ep_ctrl(n: u64, out: bool) -> u64 {
    0x08 + 8 * (n - 1) + if out { 4 } else { 0 }
}

/// What `dcd_init` and `dcd_connect` write, after `rp2040_usb_init`.
fn tinyusb_init(dev: &Usb) {
    wr(dev, USB_MUXING, MUX_TO_PHY | (1 << 3));
    wr(dev, USB_PWR, PWR_VBUS_DETECT | PWR_VBUS_DETECT_EN);
    wr(dev, MAIN_CTRL, MAIN_EN);
    wr(dev, SIE_CTRL, SIE_EP0_INT_1BUF);
    wr(
        dev,
        INTE,
        INT_BUFF_STATUS | INT_BUS_RESET | INT_SETUP_REQ | INT_DEV_SUSPEND | INT_DEV_RESUME,
    );
    wr(dev, SIE_CTRL + SET, SIE_PULLUP_EN);
}

/// The host's half of plugging in: reset the port and enable it.
fn host_reset(dev: &Usb) {
    dev.bus().reset_port(0);
    dev.bus().set_enabled(0, true);
}

const ADDR0: DeviceAddress = DeviceAddress::DEFAULT;

#[test]
fn the_registers_reset_to_the_datasheets_values() {
    let dev = dev();
    assert_eq!(rd(&dev, MAIN_CTRL), 0x4, "PHY_ISO");
    assert_eq!(rd(&dev, SIE_CTRL), 0x8000, "PULLDOWN_EN");
    assert_eq!(rd(&dev, USB_MUXING), 1, "TO_PHY");
    assert_eq!(rd(&dev, NAK_POLL), 0x0010_0010);
    assert_eq!(rd(&dev, USBPHY_TRIM), 0x1f1f);
    assert_eq!(rd(&dev, LINESTATE_TUNING), 0xf8);
    for offset in [
        ADDR_ENDP,
        SOF_RD,
        SIE_STATUS,
        INT_EP_CTRL,
        BUFF_STATUS,
        BUFF_CPU_SHOULD_HANDLE,
        EP_ABORT,
        EP_ABORT_DONE,
        EP_STALL_ARM,
        EP_STATUS_STALL_NAK,
        USB_PWR,
        INTR,
        INTE,
        INTF,
        INTS,
        SM_STATE,
        DEV_SM_WATCHDOG,
    ] {
        assert_eq!(rd(&dev, offset), 0, "{offset:#x}");
    }
    // What pico-sdk's `runtime_init_usb_power_down` compares against.
    assert_eq!(rd(&dev, SIE_CTRL), SIE_CTRL_RESET);
}

#[test]
fn masks_strobes_and_the_aliases() {
    let dev = dev();
    wr(&dev, ADDR_ENDP, u32::MAX);
    assert_eq!(rd(&dev, ADDR_ENDP), 0x000f_007f);
    wr(&dev, ADDR_ENDP + 4, u32::MAX);
    assert_eq!(rd(&dev, ADDR_ENDP + 4), 0x060f_007f);
    wr(&dev, ADDR_ENDP + CLR, u32::MAX);
    assert_eq!(rd(&dev, ADDR_ENDP), 0, "the ROM's bus-reset handler");

    // The self-clearing strobes are never stored.
    wr(&dev, SIE_CTRL, u32::MAX);
    assert_eq!(rd(&dev, SIE_CTRL), 0xff0f_bf5f & !SIE_STROBES);
    wr(&dev, SIE_CTRL + CLR, SIE_TRANSCEIVER_PD);
    assert_eq!(rd(&dev, SIE_CTRL) & SIE_TRANSCEIVER_PD, 0);

    wr(&dev, INTE, u32::MAX);
    assert_eq!(rd(&dev, INTE), 0x00ff_ffff);
    wr(&dev, INTE + CLR, INT_DEV_SOF);
    assert_eq!(rd(&dev, INTE), 0x00ff_ffff & !INT_DEV_SOF);

    // The read-only registers ignore writes.
    for offset in [BUFF_CPU_SHOULD_HANDLE, INTR, INTS, SOF_RD, SM_STATE] {
        wr(&dev, offset, u32::MAX);
        assert_eq!(rd(&dev, offset), 0, "{offset:#x}");
    }
    // `INTF` forces an interrupt whatever the block is doing.
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    wr(&dev, INTE, INT_BUS_RESET);
    assert!(!irq.is_high());
    wr(&dev, INTF, INT_BUS_RESET);
    assert_eq!(rd(&dev, INTS), INT_BUS_RESET);
    assert_eq!(rd(&dev, INTR), 0, "INTF is not a raw source");
    assert!(irq.is_high());
    wr(&dev, INTF + CLR, INT_BUS_RESET);
    assert!(!irq.is_high());
}

#[test]
fn the_ram_is_ram_and_takes_any_width() {
    let dev = dev();
    let region = ram(&dev);
    let RegionKind::Container(_) = region.kind() else {
        panic!("the RAM is a container: buffers over the control words");
    };
    // The control words, a byte, a halfword and a word at a time.
    let aperture = ControlWords {
        regs: Arc::clone(&dev.regs),
    };
    aperture.write(0x80, &[0x11], MemAttrs::DEFAULT).unwrap();
    aperture
        .write(0x82, &[0x22, 0x33], MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(ctl(&dev, 0x80), 0x3322_0011);
    let mut word = [0u8; 4];
    aperture.read(0x80, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x3322_0011);
    // It answers while the block is held in reset, and a reset of the block
    // leaves it alone: the boot ROM's workspace lives here.
    fill(&dev, 0xf00, b"workspace");
    let line = testkit::wire(&dev);
    assert_eq!(rd(&dev, MAIN_CTRL), 0, "held: the registers read zero");
    aperture.read(0x80, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x3322_0011);
    testkit::set(&line, false);
    assert_eq!(buffer(&dev, 0xf00, 9), b"workspace");
    assert_eq!(ctl(&dev, 0x80), 0x3322_0011);
}

#[test]
fn the_pull_up_puts_the_device_on_the_bus_and_every_gate_takes_it_off() {
    let dev = dev();
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    assert!(!dev.is_attached());
    tinyusb_init(&dev);
    assert!(dev.is_attached(), "pull-up on, VBUS forced, PHY not isolated");
    assert!(dev.bus().connected(0));
    let status = rd(&dev, SIE_STATUS);
    assert_eq!(
        status & (ST_CONNECTED | ST_VBUS_DETECTED),
        ST_CONNECTED | ST_VBUS_DETECTED
    );
    assert_eq!((status >> ST_LINE_STATE_SHIFT) & 3, LINE_J, "idle is J");
    // The connection change is an event, cleared by writing `CONNECTED`.
    assert_ne!(rd(&dev, INTR) & INT_DEV_CONN_DIS, 0);
    wr(&dev, SIE_STATUS + CLR, ST_CONNECTED);
    assert_eq!(rd(&dev, INTR) & INT_DEV_CONN_DIS, 0);
    assert!(!irq.is_high(), "TinyUSB does not enable that interrupt");

    // Each of these alone takes the device off the bus, and back.
    let gates: [(u64, u32, bool); 6] = [
        (SIE_CTRL, SIE_PULLUP_EN, false),
        (SIE_CTRL, SIE_TRANSCEIVER_PD, true),
        (MAIN_CTRL, MAIN_PHY_ISO, true),
        (MAIN_CTRL, MAIN_EN, false),
        (MAIN_CTRL, MAIN_HOST, true),
        (USB_PWR, PWR_VBUS_DETECT, false),
    ];
    for (reg, bit, set_breaks) in gates {
        let (off, on) = if set_breaks { (SET, CLR) } else { (CLR, SET) };
        wr(&dev, reg + off, bit);
        assert!(!dev.is_attached(), "{reg:#x} bit {bit:#x}");
        assert!(!dev.bus().connected(0));
        assert_eq!(rd(&dev, SIE_STATUS) & ST_CONNECTED, 0);
        wr(&dev, reg + on, bit);
        assert!(dev.is_attached(), "{reg:#x} bit {bit:#x} restored");
    }
    wr(&dev, USB_MUXING + SET, MUX_AS_GPIO);
    assert!(!dev.is_attached(), "DP/DM handed to the GPIO mux");
}

#[test]
fn vbus_is_the_pin_until_usb_pwr_overrides_it() {
    let dev = dev();
    let id = WireId::new(9);
    let pin = dev.sink(VBUS_PIN, &[id]).expect("the VBUS input");
    wr(&dev, MAIN_CTRL, MAIN_EN);
    wr(&dev, SIE_CTRL, SIE_PULLUP_EN);
    assert!(!dev.is_attached(), "no VBUS: an unpowered socket");
    assert_eq!(rd(&dev, SIE_STATUS) & ST_VBUS_DETECTED, 0);
    pin.sink.set_level(id, pin.line, Level::High);
    assert!(dev.is_attached());
    assert_ne!(rd(&dev, SIE_STATUS) & ST_VBUS_DETECTED, 0);
    assert_ne!(rd(&dev, INTR) & INT_VBUS_DETECT, 0);
    pin.sink.set_level(id, pin.line, Level::Low);
    assert!(!dev.is_attached(), "the cable was pulled");
    // The override wins over the pin, both ways.
    wr(&dev, USB_PWR, PWR_VBUS_DETECT | PWR_VBUS_DETECT_EN);
    assert!(dev.is_attached());
    pin.sink.set_level(id, pin.line, Level::High);
    wr(&dev, USB_PWR, PWR_VBUS_DETECT_EN);
    assert!(!dev.is_attached());
}

#[test]
fn a_stopped_clk_usb_answers_nothing() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    assert_eq!(
        dev.bus().setup(ADDR0, 0, get_descriptor(1, 0, 18)),
        Status::Ack
    );
    // A clock tree with nothing in it: every generator is stopped.
    let clocks = crate::dev::rp2::clocks::Clocks::new(&Props::new()).unwrap();
    dev.connect_clocks(clocks.rates());
    assert_eq!(
        dev.bus().setup(ADDR0, 0, get_descriptor(1, 0, 18)),
        Status::NoDevice
    );
    assert_eq!(rd(&dev, SIE_STATUS) & ST_CONNECTED, 0);
    // And a pull-up asked for with no clock does not reach the bus.
    wr(&dev, SIE_CTRL + CLR, SIE_PULLUP_EN);
    wr(&dev, SIE_CTRL + SET, SIE_PULLUP_EN);
    assert!(!dev.is_attached());
}

#[test]
fn a_setup_packet_lands_at_offset_zero_and_clears_the_stall_arm() {
    let dev = dev();
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    tinyusb_init(&dev);
    // Nothing answers before the host has reset and enabled the port.
    assert_eq!(
        dev.bus().setup(ADDR0, 0, get_descriptor(1, 0, 64)),
        Status::NoDevice
    );
    host_reset(&dev);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_BUS_RESET, 0);
    assert_eq!(rd(&dev, INTS), INT_BUS_RESET);
    assert!(irq.is_high());
    wr(&dev, SIE_STATUS + CLR, ST_BUS_RESET);
    assert!(!irq.is_high());

    wr(&dev, EP_STALL_ARM, 3);
    let request = get_descriptor(1, 0, 64);
    assert_eq!(dev.bus().setup(ADDR0, 0, request), Status::Ack);
    assert_eq!(
        dev.regs.state.lock().ctl[..8],
        request.encode(),
        "the eight bytes, where the firmware reads them"
    );
    assert_eq!(rd(&dev, EP_STALL_ARM), 0, "a SETUP ends a stall on EP0");
    assert_eq!(rd(&dev, INTS), INT_SETUP_REQ);
    // What both drivers do: clear `SETUP_REC` through the CLR alias.
    wr(&dev, SIE_STATUS + CLR, ST_SETUP_REC);
    assert_eq!(rd(&dev, INTS), 0);
    // A setup packet is for endpoint zero.
    assert_eq!(dev.bus().setup(ADDR0, 1, request), Status::NoDevice);
}

#[test]
fn an_in_endpoint_naks_until_armed_then_sends_and_writes_its_status_back() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    wr(&dev, SIE_STATUS + CLR, ST_BUS_RESET);
    let mut packet = [0u8; 64];
    assert_eq!(dev.bus().read(ADDR0, 0, &mut packet).status, Status::Nak);

    // `hw_endpoint_start_next_buffer`: 18 bytes, DATA1, the last buffer.
    fill(&dev, 0x100, b"eighteen bytes....");
    let armed = 18 | BUF_AVAIL | BUF_FULL | BUF_PID | BUF_LAST | BUF_SEL;
    set_ctl(&dev, buf_ctrl(0, false), armed);
    let mut peek = [0u8; 64];
    assert_eq!(dev.bus().peek(ADDR0, 0, &mut peek).len, 18);
    assert_eq!(ctl(&dev, 0x80), armed, "a peek sends nothing");

    let (done, pid) = dev.bus().read_pid(ADDR0, 0, &mut packet);
    assert_eq!((done.status, done.len), (Status::Ack, 18));
    assert_eq!(pid, Some(DataPid::Data1));
    assert_eq!(&packet[..18], b"eighteen bytes....");
    // "length, pid, and last_buff are set. Everything else is written to
    // zero": `AVAILABLE`, `FULL` and `SEL` are gone.
    assert_eq!(ctl(&dev, 0x80), 18 | BUF_PID | BUF_LAST);
    assert_eq!(rd(&dev, BUFF_STATUS), 1, "EP0 IN");
    assert_eq!(rd(&dev, BUFF_CPU_SHOULD_HANDLE), 0);
    let status = rd(&dev, SIE_STATUS);
    assert_ne!(status & ST_TRANS_COMPLETE, 0, "it was the last buffer");
    assert_ne!(status & ST_ACK_REC, 0);
    assert_eq!(rd(&dev, INTS), INT_BUFF_STATUS, "the others are not enabled");
    wr(&dev, BUFF_STATUS + CLR, 1);
    assert_eq!(rd(&dev, INTS), 0);
    // And it is the firmware's again: the next token is a NAK.
    assert_eq!(dev.bus().read(ADDR0, 0, &mut packet).status, Status::Nak);

    // A zero-length status packet.
    set_ctl(&dev, buf_ctrl(0, false), BUF_AVAIL | BUF_FULL | BUF_PID);
    let done = dev.bus().read(ADDR0, 0, &mut []);
    assert_eq!((done.status, done.len), (Status::Ack, 0));
}

#[test]
fn an_out_endpoint_takes_a_packet_and_reports_a_short_one() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    // Endpoint 2 OUT, bulk, single buffered, at 0x180.
    let ctrl = EP_CTRL_ENABLE | EP_CTRL_PER_BUFFER | (2 << EP_CTRL_TYPE_SHIFT) | 0x180;
    assert_eq!(
        dev.bus().write(ADDR0, 2, b"x").status,
        Status::NoDevice,
        "a disabled endpoint is silent"
    );
    set_ctl(&dev, ep_ctrl(2, true), ctrl);
    assert_eq!(dev.bus().write(ADDR0, 2, b"x").status, Status::Nak);
    set_ctl(&dev, buf_ctrl(2, true), 64 | BUF_AVAIL);
    let done = dev.bus().write(ADDR0, 2, b"hello");
    assert_eq!((done.status, done.len), (Status::Ack, 5));
    assert_eq!(buffer(&dev, 0x180, 5), b"hello");
    assert_eq!(
        ctl(&dev, buf_ctrl(2, true) as usize),
        5 | BUF_FULL,
        "the received length, and FULL"
    );
    assert_eq!(rd(&dev, BUFF_STATUS), 1 << 5, "EP2 OUT");
    assert_ne!(rd(&dev, SIE_STATUS) & ST_RX_SHORT_PACKET, 0, "5 of 64");
    assert_ne!(rd(&dev, INTR) & INT_RX_SHORT_PACKET, 0);
    // The buffer is full: the next packet waits.
    assert_eq!(dev.bus().write(ADDR0, 2, b"again").status, Status::Nak);
    assert_eq!(buffer(&dev, 0x180, 5), b"hello");

    // A data PID that is not the one expected is acknowledged and dropped.
    wr(&dev, BUFF_STATUS, u32::MAX);
    set_ctl(&dev, buf_ctrl(2, true), 64 | BUF_AVAIL | BUF_PID);
    let done = dev.bus().write_pid(ADDR0, 2, b"stale", DataPid::Data0);
    assert_eq!(done.status, Status::Ack);
    assert_eq!(buffer(&dev, 0x180, 5), b"hello", "nothing was stored");
    assert_eq!(rd(&dev, BUFF_STATUS), 0);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_DATA_SEQ_ERROR, 0);
    assert_ne!(rd(&dev, INTR) & INT_ERROR_DATA_SEQ, 0);
    assert_eq!(rd(&dev, EP_RX_ERROR), 2 << 4, "EP2_SEQ");
    wr(&dev, EP_RX_ERROR, 2 << 4);
    assert_eq!(rd(&dev, EP_RX_ERROR), 0);
    let done = dev.bus().write_pid(ADDR0, 2, b"fresh", DataPid::Data1);
    assert_eq!(done.status, Status::Ack);
    assert_eq!(buffer(&dev, 0x180, 5), b"fresh");
}

#[test]
fn a_stall_needs_its_arm_on_endpoint_zero_and_reports_itself_when_asked() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    let mut packet = [0u8; 64];
    // `dcd_edpt_stall` on EP0 IN: the arm bit, then `STALL`.
    set_ctl(&dev, buf_ctrl(0, false), BUF_STALL);
    assert_eq!(
        dev.bus().read(ADDR0, 0, &mut packet).status,
        Status::Nak,
        "not armed: a NAK"
    );
    wr(&dev, EP_STALL_ARM + SET, 1);
    assert_eq!(dev.bus().read(ADDR0, 0, &mut packet).status, Status::Stall);
    assert_eq!(rd(&dev, EP_STATUS_STALL_NAK), 0, "nobody asked to be told");
    wr(&dev, SIE_CTRL + SET, SIE_EP0_INT_STALL | SIE_EP0_INT_NAK);
    assert_eq!(dev.bus().read(ADDR0, 0, &mut packet).status, Status::Stall);
    assert_eq!(rd(&dev, EP_STATUS_STALL_NAK), 1);
    assert_ne!(rd(&dev, INTR) & INT_EP_STALL_NAK, 0);
    // The next SETUP clears the arm, and the endpoint NAKs again — which it
    // also reports.
    assert_eq!(
        dev.bus().setup(ADDR0, 0, get_descriptor(1, 0, 8)),
        Status::Ack
    );
    wr(&dev, EP_STATUS_STALL_NAK, 1);
    assert_eq!(dev.bus().read(ADDR0, 0, &mut packet).status, Status::Nak);
    assert_eq!(rd(&dev, EP_STATUS_STALL_NAK), 1);
    wr(&dev, EP_STATUS_STALL_NAK, 1);
    assert_eq!(rd(&dev, INTR) & INT_EP_STALL_NAK, 0);

    // Any other endpoint stalls on the bit alone, in either direction.
    let ctrl = EP_CTRL_ENABLE | (2 << EP_CTRL_TYPE_SHIFT) | EP_CTRL_INT_STALL | 0x180;
    set_ctl(&dev, ep_ctrl(1, true), ctrl);
    set_ctl(&dev, buf_ctrl(1, true), BUF_STALL);
    assert_eq!(dev.bus().write(ADDR0, 1, b"x").status, Status::Stall);
    assert_eq!(rd(&dev, EP_STATUS_STALL_NAK), 1 << 3, "EP1 OUT");
}

#[test]
fn an_abort_naks_the_endpoint_and_is_done_at_once() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    fill(&dev, 0x100, b"data");
    set_ctl(&dev, buf_ctrl(0, false), 4 | BUF_AVAIL | BUF_FULL);
    // `reset_ep0`: set the abort bit and spin on `EP_ABORT_DONE`.
    wr(&dev, EP_ABORT + SET, 1);
    assert_eq!(rd(&dev, EP_ABORT_DONE) & 1, 1);
    assert_ne!(rd(&dev, INTR) & INT_ABORT_DONE, 0);
    let mut packet = [0u8; 64];
    assert_eq!(
        dev.bus().read(ADDR0, 0, &mut packet).status,
        Status::Nak,
        "the armed buffer is not sent while the abort stands"
    );
    wr(&dev, EP_ABORT_DONE + CLR, 1);
    wr(&dev, EP_ABORT + CLR, 1);
    assert_eq!(rd(&dev, EP_ABORT_DONE), 0);
    assert_eq!(dev.bus().read(ADDR0, 0, &mut packet).status, Status::Ack);
}

/// The boot ROM's bulk endpoints: double buffered, an interrupt per buffer,
/// `BUFF_CPU_SHOULD_HANDLE` saying which.
#[test]
fn double_buffering_alternates_and_queues_the_second_completion() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    let ctrl = EP_CTRL_ENABLE
        | EP_CTRL_DOUBLE
        | EP_CTRL_PER_BUFFER
        | (2 << EP_CTRL_TYPE_SHIFT)
        | 0x200;
    set_ctl(&dev, ep_ctrl(3, true), ctrl);
    let half = 64 | BUF_AVAIL;
    set_ctl(&dev, buf_ctrl(3, true), half | BUF_SEL | (half << 16));
    let bit = 1 << 7; // EP3 OUT

    let first = [0xa5u8; 64];
    let second = [0x5au8; 64];
    assert_eq!(dev.bus().write(ADDR0, 3, &first).status, Status::Ack);
    assert_eq!(dev.bus().write(ADDR0, 3, &second).status, Status::Ack);
    assert_eq!(buffer(&dev, 0x200, 64), first, "buffer 0");
    assert_eq!(buffer(&dev, 0x240, 64), second, "buffer 1, 64 bytes on");
    // Each half was written back on its own: 16 bits each.
    let word = ctl(&dev, buf_ctrl(3, true) as usize);
    assert_eq!(word, (64 | BUF_FULL) | ((64 | BUF_FULL) << 16));
    assert_eq!(dev.bus().write(ADDR0, 3, &first).status, Status::Nak);

    // Buffer 0 first; clearing the bit sets it again for buffer 1.
    assert_eq!(rd(&dev, BUFF_STATUS), bit);
    assert_eq!(rd(&dev, BUFF_CPU_SHOULD_HANDLE) & bit, 0);
    wr(&dev, BUFF_STATUS + CLR, bit);
    assert_eq!(rd(&dev, BUFF_STATUS), bit, "set again at once");
    assert_eq!(rd(&dev, BUFF_CPU_SHOULD_HANDLE) & bit, bit);
    wr(&dev, BUFF_STATUS + CLR, bit);
    assert_eq!(rd(&dev, BUFF_STATUS), 0);

    // The select is on buffer 0 again: re-arming only buffer 1 is a NAK,
    // re-arming buffer 0 is taken.
    set_ctl(&dev, buf_ctrl(3, true), half << 16);
    assert_eq!(dev.bus().write(ADDR0, 3, b"x").status, Status::Nak);
    set_ctl(&dev, buf_ctrl(3, true), half | (half << 16));
    assert_eq!(dev.bus().write(ADDR0, 3, b"third").status, Status::Ack);
    assert_eq!(buffer(&dev, 0x200, 5), b"third");
    // `SEL` puts it back to buffer 0 from wherever it was.
    set_ctl(&dev, buf_ctrl(3, true), half | BUF_SEL);
    assert_eq!(dev.bus().write(ADDR0, 3, b"reset").status, Status::Ack);
    assert_eq!(buffer(&dev, 0x200, 5), b"reset");
}

/// TinyUSB's bulk `IN`: both buffers of a 128-byte transfer armed at once,
/// one interrupt for the pair.
#[test]
fn an_interrupt_per_two_buffers_waits_for_the_second() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    let ctrl = EP_CTRL_ENABLE | EP_CTRL_DOUBLE | EP_CTRL_PER_TWO | (2 << EP_CTRL_TYPE_SHIFT) | 0x180;
    set_ctl(&dev, ep_ctrl(2, false), ctrl);
    fill(&dev, 0x180, &[1; 64]);
    fill(&dev, 0x1c0, &[2; 64]);
    let b0 = 64 | BUF_AVAIL | BUF_FULL | BUF_SEL;
    let b1 = 64 | BUF_AVAIL | BUF_FULL | BUF_PID | BUF_LAST;
    set_ctl(&dev, buf_ctrl(2, false), b0 | (b1 << 16));

    let mut packet = [0u8; 64];
    let (done, pid) = dev.bus().read_pid(ADDR0, 2, &mut packet);
    assert_eq!((done.len, pid), (64, Some(DataPid::Data0)));
    assert_eq!(packet, [1; 64]);
    assert_eq!(rd(&dev, BUFF_STATUS), 0, "one of two");
    assert_eq!(rd(&dev, SIE_STATUS) & ST_TRANS_COMPLETE, 0);
    let (done, pid) = dev.bus().read_pid(ADDR0, 2, &mut packet);
    assert_eq!((done.len, pid), (64, Some(DataPid::Data1)));
    assert_eq!(packet, [2; 64]);
    assert_eq!(rd(&dev, BUFF_STATUS), 1 << 4, "EP2 IN");
    assert_ne!(rd(&dev, SIE_STATUS) & ST_TRANS_COMPLETE, 0);
    assert_eq!(
        ctl(&dev, buf_ctrl(2, false) as usize),
        64 | ((64 | BUF_PID | BUF_LAST) << 16)
    );
}

#[test]
fn an_isochronous_endpoint_has_no_handshake_and_a_far_second_buffer() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    let ctrl = EP_CTRL_ENABLE
        | EP_CTRL_DOUBLE
        | EP_CTRL_PER_BUFFER
        | (EP_TYPE_ISO << EP_CTRL_TYPE_SHIFT)
        | 0x180;
    set_ctl(&dev, ep_ctrl(4, true), ctrl);
    // Not armed: silence, not a NAK.
    assert_eq!(dev.bus().write(ADDR0, 4, &[7; 200]).status, Status::NoDevice);
    // Offset code 1: buffer 1 is 256 bytes after buffer 0.
    let half = 200 | BUF_AVAIL;
    set_ctl(
        &dev,
        buf_ctrl(4, true),
        half | (half << 16) | (1 << BUF_ISO_OFFSET_SHIFT),
    );
    // The PID is not checked: "isochronous data is always sent with a DATA0".
    let done = dev.bus().write_pid(ADDR0, 4, &[7; 200], DataPid::Data1);
    assert_eq!((done.status, done.len), (Status::Ack, 200));
    assert_eq!(dev.bus().write(ADDR0, 4, &[8; 100]).status, Status::Ack);
    assert_eq!(buffer(&dev, 0x180, 200), [7; 200]);
    assert_eq!(buffer(&dev, 0x280, 100), [8; 100]);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_DATA_SEQ_ERROR, 0);

    // And `IN`: DATA0, up to 1023 bytes, no `ACK_REC`.
    let ctrl = EP_CTRL_ENABLE | EP_CTRL_PER_BUFFER | (EP_TYPE_ISO << EP_CTRL_TYPE_SHIFT) | 0x400;
    set_ctl(&dev, ep_ctrl(5, false), ctrl);
    fill(&dev, 0x400, &[9; 1023]);
    set_ctl(
        &dev,
        buf_ctrl(5, false),
        1023 | BUF_AVAIL | BUF_FULL | BUF_PID,
    );
    wr(&dev, SIE_STATUS, ST_ACK_REC);
    let mut big = [0u8; 1023];
    let (done, pid) = dev.bus().read_pid(ADDR0, 5, &mut big);
    assert_eq!((done.len, pid), (1023, Some(DataPid::Data0)));
    assert_eq!(big, [9; 1023]);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_ACK_REC, 0);
    let mut none = [0u8; 8];
    assert_eq!(
        dev.bus().read(ADDR0, 5, &mut none).status,
        Status::NoDevice
    );
}

#[test]
fn endpoint_zero_holds_its_buffer_select_after_a_short_packet_only_when_asked() {
    for stop in [false, true] {
        let dev = dev();
        tinyusb_init(&dev);
        host_reset(&dev);
        wr(
            &dev,
            SIE_CTRL + SET,
            SIE_EP0_DOUBLE_BUF | if stop { SIE_EP0_STOP_ON_SHORT } else { 0 },
        );
        let half = 64 | BUF_AVAIL;
        set_ctl(&dev, buf_ctrl(0, true), half | BUF_SEL | (half << 16));
        assert_eq!(dev.bus().write(ADDR0, 0, b"short").status, Status::Ack);
        assert_eq!(buffer(&dev, 0x100, 5), b"short");
        // Stopped, the select stays on buffer 0, which is now full; left
        // alone it has moved on to buffer 1 at 0x140.
        let next = dev.bus().write(ADDR0, 0, b"next").status;
        if stop {
            assert_eq!(next, Status::Nak);
        } else {
            assert_eq!(next, Status::Ack);
            assert_eq!(buffer(&dev, 0x140, 4), b"next");
        }
    }
}

#[test]
fn an_idle_bus_suspends_after_three_milliseconds_and_activity_resumes() {
    let dev = dev();
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    tinyusb_init(&dev);
    let connected_at = Device::current_tick(&dev);
    assert_eq!(
        Device::next_event_tick(&dev),
        Some(connected_at + 3 * FRAME_TICKS)
    );
    Device::advance_to(&dev, connected_at + 3 * FRAME_TICKS - 1);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0);
    Device::advance_to(&dev, connected_at + 3 * FRAME_TICKS);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0);
    assert_eq!(rd(&dev, INTS), INT_DEV_SUSPEND);
    assert!(irq.is_high());
    assert_eq!(Device::next_event_tick(&dev), None, "and that is all");
    // What `dcd_rp2040_irq` does: write the read-only `SUSPENDED` bit.
    wr(&dev, SIE_STATUS + CLR, ST_SUSPENDED);
    assert!(!irq.is_high());
    assert_ne!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0, "still suspended");

    // A bus reset is activity: resumed, and both events say so.
    host_reset(&dev);
    assert_eq!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0);
    assert_eq!(
        rd(&dev, INTS),
        INT_DEV_SUSPEND | INT_DEV_RESUME | INT_BUS_RESET
    );
    wr(
        &dev,
        SIE_STATUS + CLR,
        ST_SUSPENDED | ST_RESUME | ST_BUS_RESET,
    );
    assert_eq!(rd(&dev, INTS), 0);

    // A start of frame every millisecond keeps the device awake without an
    // event of its own ever firing.
    let mut now = Device::current_tick(&dev);
    for frame in 0..10u16 {
        dev.bus().start_of_frame(frame);
        assert_eq!(Device::next_event_tick(&dev), Some(now + 3 * FRAME_TICKS));
        now += FRAME_TICKS;
        Device::advance_to(&dev, now);
    }
    assert_eq!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0);
    assert_eq!(rd(&dev, INTS), 0);
    // The frames stop: three milliseconds after the last one.
    Device::advance_to(&dev, now + 2 * FRAME_TICKS);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0);
}

#[test]
fn remote_wakeup_reaches_the_bus_and_the_hosts_resume_wakes_the_device() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    wr(&dev, SIE_CTRL + SET, SIE_RESUME);
    assert!(!dev.bus().any_remote_wakeup(), "not suspended: nothing");
    Device::advance_to(&dev, Device::current_tick(&dev) + 3 * FRAME_TICKS);
    assert_ne!(rd(&dev, SIE_STATUS) & ST_SUSPENDED, 0);
    wr(&dev, SIE_CTRL + SET, SIE_RESUME);
    assert_eq!(rd(&dev, SIE_CTRL) & SIE_RESUME, 0, "self-clearing");
    assert!(dev.bus().take_remote_wakeup(0));
    dev.bus().resume_port(0);
    let status = rd(&dev, SIE_STATUS);
    assert_eq!(status & ST_SUSPENDED, 0);
    assert_ne!(status & ST_RESUME, 0);
}

#[test]
fn sof_rd_holds_the_frame_and_reading_it_clears_the_event() {
    let dev = dev();
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    tinyusb_init(&dev);
    host_reset(&dev);
    wr(&dev, SIE_STATUS, u32::MAX);
    wr(&dev, INTE, INT_DEV_SOF);
    Device::advance_to(&dev, 1234);
    dev.bus().start_of_frame(0x2a5);
    assert!(irq.is_high());
    assert_eq!(rd(&dev, SOF_TIMESTAMP_LAST), 1234);
    // A debugger's read is not the firmware's.
    let mut word = [0u8; 4];
    let region = dev.region("").unwrap();
    let RegionKind::Io(ops) = region.kind() else {
        panic!("the registers are an I/O region");
    };
    ops.read(SOF_RD, &mut word, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x2a5);
    assert!(irq.is_high());
    assert_eq!(rd(&dev, SOF_RD), 0x2a5);
    assert!(!irq.is_high(), "cleared by reading SOF_RD");
    // The raw counter is the 48 MHz clock, 21 bits of it.
    Device::advance_to(&dev, (1 << 21) + 77);
    assert_eq!(rd(&dev, SOF_TIMESTAMP_RAW), 77);
}

#[test]
fn the_address_register_is_where_the_bus_finds_the_device() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    // `dcd_edpt0_status_complete` after SET_ADDRESS.
    wr(&dev, ADDR_ENDP, 42);
    let request = get_descriptor(1, 0, 18);
    assert_eq!(dev.bus().setup(ADDR0, 0, request), Status::NoDevice);
    assert_eq!(dev.bus().setup(DeviceAddress(42), 0, request), Status::Ack);
    // A bus reset does not clear it: the firmware does.
    dev.bus().reset_port(0);
    dev.bus().set_enabled(0, true);
    assert_eq!(rd(&dev, ADDR_ENDP), 42);
}

/// A whole control transfer, the firmware's half played from the test: the
/// host composer on one side, the register sequence of `dcd_rp2040.c` on the
/// other.
#[test]
fn a_control_transfer_runs_end_to_end() {
    let dev = dev();
    tinyusb_init(&dev);
    host_reset(&dev);
    let descriptor: Vec<u8> = (0..18).collect();
    let mut xfer = ControlTransfer::device_to_host(get_descriptor(1, 0, 18));
    assert_eq!(xfer.step(dev.bus(), ADDR0, 64), Progress::Moved);
    assert_eq!(xfer.step(dev.bus(), ADDR0, 64), Progress::Nak);
    // The firmware answers the setup packet: data on EP0 IN, DATA1.
    wr(&dev, SIE_STATUS + CLR, ST_SETUP_REC);
    fill(&dev, 0x100, &descriptor);
    set_ctl(
        &dev,
        buf_ctrl(0, false),
        18 | BUF_AVAIL | BUF_FULL | BUF_PID | BUF_LAST | BUF_SEL,
    );
    assert_eq!(xfer.step(dev.bus(), ADDR0, 64), Progress::Moved);
    assert_eq!(xfer.data(), descriptor);
    // The status stage: a zero-length OUT, which waits for the firmware.
    assert_eq!(xfer.step(dev.bus(), ADDR0, 64), Progress::Nak);
    wr(&dev, BUFF_STATUS + CLR, 1);
    set_ctl(&dev, buf_ctrl(0, true), BUF_AVAIL | BUF_PID | BUF_SEL);
    assert_eq!(xfer.step(dev.bus(), ADDR0, 64), Progress::Done);
    assert_eq!(rd(&dev, BUFF_STATUS), 2, "EP0 OUT");
    assert_eq!(ctl(&dev, 0x84), BUF_FULL | BUF_PID);
    assert_eq!(
        rd(&dev, SIE_STATUS) & ST_RX_SHORT_PACKET,
        0,
        "zero of zero is not short"
    );
}

#[test]
fn the_reset_line_takes_the_device_off_the_bus_and_clears_the_registers() {
    let dev = dev();
    let (_wire, irq) = watch(&dev, IRQ_PIN);
    let line = testkit::released(&dev);
    tinyusb_init(&dev);
    host_reset(&dev);
    assert!(irq.is_high());
    set_ctl(&dev, buf_ctrl(0, false), 4 | BUF_AVAIL | BUF_FULL);
    // `rp2040_usb_init`: `reset_block` then `unreset_block_wait`.
    testkit::pulse(&line);
    assert!(!dev.is_attached());
    assert!(!dev.bus().connected(0), "the host sees the cable go");
    assert!(!irq.is_high());
    testkit::assert_reset_registers(&dev, &super::tests::dev());
    assert_eq!(Device::next_event_tick(&dev), None);
    assert_eq!(
        ctl(&dev, 0x80),
        4 | BUF_AVAIL | BUF_FULL,
        "the RAM is the firmware's to clear"
    );
    // And it comes back as it first did.
    tinyusb_init(&dev);
    assert!(dev.is_attached());
}

#[test]
fn a_power_on_reset_clears_the_ram_and_a_warm_one_does_not() {
    let dev = dev();
    fill(&dev, 0x800, b"kept");
    set_ctl(&dev, 0x40, 0x1234_5678);
    Device::reset(&dev, ResetKind::Warm);
    assert_eq!(buffer(&dev, 0x800, 4), b"kept");
    assert_eq!(ctl(&dev, 0x40), 0x1234_5678);
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(buffer(&dev, 0x800, 4), [0; 4]);
    assert_eq!(ctl(&dev, 0x40), 0);
}

/// A snapshot with transfers in flight: an `IN` buffer armed and unsent, an
/// `OUT` packet received and unacknowledged, a second completion queued, the
/// suspend timer running.
#[test]
fn a_snapshot_round_trips_to_identical_state_with_transfers_in_flight() {
    let saved = dev();
    tinyusb_init(&saved);
    host_reset(&saved);
    wr(&saved, ADDR_ENDP, 7);
    wr(&saved, EP_STALL_ARM, 2);
    let addr = DeviceAddress(7);
    assert_eq!(
        saved.bus().setup(addr, 0, get_descriptor(2, 0, 75)),
        Status::Ack
    );
    fill(&saved, 0x100, b"a reply that has not gone out");
    set_ctl(
        &saved,
        buf_ctrl(0, false),
        29 | BUF_AVAIL | BUF_FULL | BUF_PID,
    );
    let ctrl = EP_CTRL_ENABLE
        | EP_CTRL_DOUBLE
        | EP_CTRL_PER_BUFFER
        | (2 << EP_CTRL_TYPE_SHIFT)
        | 0x200;
    set_ctl(&saved, ep_ctrl(3, true), ctrl);
    let half = 64 | BUF_AVAIL;
    set_ctl(&saved, buf_ctrl(3, true), half | BUF_SEL | (half << 16));
    assert_eq!(saved.bus().write(addr, 3, b"one").status, Status::Ack);
    assert_eq!(saved.bus().write(addr, 3, b"two").status, Status::Ack);
    saved.bus().start_of_frame(99);
    Device::advance_to(&saved, 5000);

    let restored = dev();
    crate::dev::rp2::round_trip(&saved, &restored);
    // One lock at a time: both are DEVICE rank.
    let before = saved.regs.state.lock().clone();
    assert_eq!(before, *restored.regs.state.lock());
    assert_ne!(before, State::power_on());
    assert_eq!(buffer(&restored, 0x100, 29), buffer(&saved, 0x100, 29));
    assert_eq!(buffer(&restored, 0x200, 3), b"one");
    assert_eq!(buffer(&restored, 0x240, 3), b"two");
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&saved)
    );
    assert_eq!(
        Device::current_tick(&restored),
        Device::current_tick(&saved)
    );
    // The restored block is in its socket, and finishes what was in flight.
    assert!(restored.is_attached());
    restored.bus().set_enabled(0, true);
    let mut packet = [0u8; 64];
    let done = restored.bus().read(addr, 0, &mut packet);
    assert_eq!(&packet[..done.len as usize], b"a reply that has not gone out");
    let bit = 1 << 7;
    assert_eq!(rd(&restored, BUFF_STATUS), bit | 1);
    wr(&restored, BUFF_STATUS + CLR, bit);
    assert_eq!(rd(&restored, BUFF_STATUS), bit | 1, "the queued second buffer");
    assert_eq!(rd(&restored, BUFF_CPU_SHOULD_HANDLE) & bit, bit);

    // A snapshot of a block off the bus unplugs one that was on it.
    let idle = dev();
    crate::dev::rp2::round_trip(&idle, &restored);
    assert!(!restored.is_attached());
    assert!(!restored.bus().connected(0));
}

#[test]
fn a_dropped_controller_is_freed_though_its_gadget_is_on_the_bus() {
    let bus = Arc::new(UsbBus::new(1));
    let dev = Usb::with_bus(Arc::clone(&bus), 0).unwrap();
    tinyusb_init(&dev);
    assert!(bus.connected(0));
    let weak = Arc::downgrade(&dev.regs);
    drop(dev);
    assert!(weak.upgrade().is_none(), "the bus holds the gadget weakly");
    // What is left in the port answers nothing.
    bus.set_enabled(0, true);
    assert_eq!(
        bus.setup(ADDR0, 0, get_descriptor(1, 0, 8)),
        Status::NoDevice
    );
}

#[test]
fn the_class_builds_from_properties_and_refuses_what_it_does_not_know() {
    let mut registry = crate::core::Registry::new();
    register(&mut registry).unwrap();
    let dev = registry
        .create(CLASS_NAME, &Props::new().with("bus", "usb"))
        .unwrap();
    assert!(dev.is_lazy());
    assert!(dev.region("dpram").is_some());
    assert!(dev.region("regs").is_some());
    assert!(registry.create(CLASS_NAME, &Props::new()).is_err(), "no bus");
    assert!(
        registry
            .create(
                CLASS_NAME,
                &Props::new().with("bus", "usb").with("speed", "high")
            )
            .is_err()
    );
}

/// The whole RAM through an address space, as the CPU reaches it: the boot
/// ROM's 16-bit accesses to one half of a buffer control word, and the
/// buffers as memory.
#[test]
fn the_ram_through_an_address_space_is_control_words_and_plain_memory() {
    use crate::core::space::{AddressSpace, Perms};
    use crate::core::value::Width;
    const BASE: u64 = 0x5010_0000;
    let dev = dev();
    let space = AddressSpace::new("mem", 32);
    space.topology().map(ram(&dev), BASE).unwrap();
    let rd = |addr: u64, width| space.read(addr, width, MemAttrs::DEFAULT).unwrap();
    let wr = |addr: u64, width, value: u64| {
        space.write(addr, width, value, MemAttrs::DEFAULT).unwrap();
    };
    // `_usb_buf_ctrl_narrow`: the upper half of endpoint 1's OUT word.
    wr(BASE + 0x8c, Width::U32, 0x1111_2222);
    wr(BASE + 0x8e, Width::U16, 0xabcd);
    assert_eq!(rd(BASE + 0x8c, Width::U32), 0xabcd_2222);
    assert_eq!(ctl(&dev, 0x8c), 0xabcd_2222);
    assert_eq!(rd(BASE + 0x8d, Width::U8), 0x22);
    // The buffers are memory: the ROM's stack and workspace are not calls.
    wr(BASE + 0xffc, Width::U32, 0xdead_beef);
    assert_eq!(rd(BASE + 0xffe, Width::U16), 0xdead);
    assert_eq!(buffer(&dev, 0xffc, 4), 0xdead_beefu32.to_le_bytes());
    assert!(
        space
            .direct_span(BASE + 0x100, 0xf00, Perms::READ)
            .is_some()
    );
    assert!(space.direct_span(BASE, 0x100, Perms::READ).is_none());
}
