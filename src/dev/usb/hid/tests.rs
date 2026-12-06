use super::*;
use crate::bus::usb::{DeviceAddress, Status, UsbBus, request};

/// A mouse on a one-port bus, with the port already enabled — which is
/// what a controller does after a successful reset, and what these tests
/// need so that routing by address finds anything.
fn plugged() -> (Arc<UsbBus>, HidMouse) {
    let bus = Arc::new(UsbBus::new(1));
    let mouse = HidMouse::new_detached(0x1234, 0x5678);
    bus.attach(0, mouse.device()).expect("an empty port");
    bus.set_enabled(0, true);
    (bus, mouse)
}

/// Run one control transfer in the device-to-host direction, the way a
/// host controller would: a `SETUP` transaction, then `IN` packets until
/// the device runs out, then the zero-length `OUT` status stage.
fn control_in(bus: &UsbBus, address: DeviceAddress, setup: SetupPacket) -> Vec<u8> {
    assert_eq!(bus.setup(address, 0, setup), Status::Ack);
    let mut out = Vec::new();
    loop {
        let mut packet = [0u8; 64];
        let completion = bus.read(address, 0, &mut packet);
        assert_eq!(completion.status, Status::Ack, "a data-stage IN");
        let n = completion.len as usize;
        out.extend_from_slice(&packet[..n]);
        if n < packet.len() {
            break;
        }
    }
    assert_eq!(
        bus.write(address, 0, &[]).status,
        Status::Ack,
        "status stage"
    );
    out
}

/// The same, host to device with no data stage: a `SETUP` and a
/// zero-length `IN`.
fn control_out(bus: &UsbBus, address: DeviceAddress, setup: SetupPacket) -> Status {
    assert_eq!(bus.setup(address, 0, setup), Status::Ack);
    bus.read(address, 0, &mut []).status
}

fn get_descriptor(kind: u8, index: u8, length: u16) -> SetupPacket {
    SetupPacket {
        request_type: 0x80,
        request: request::GET_DESCRIPTOR,
        value: (u16::from(kind) << 8) | u16::from(index),
        index: 0,
        length,
    }
}

#[test]
fn the_device_descriptor_is_what_the_spec_says_it_is() {
    let (bus, _mouse) = plugged();
    let bytes = control_in(&bus, DeviceAddress::DEFAULT, get_descriptor(1, 0, 18));
    assert_eq!(bytes.len(), 18);
    assert_eq!(bytes[0], 18, "bLength");
    assert_eq!(bytes[1], 1, "bDescriptorType");
    assert_eq!(u16::from_le_bytes([bytes[2], bytes[3]]), 0x0200, "bcdUSB");
    assert_eq!(bytes[7], 64, "high speed requires bMaxPacketSize0 = 64");
    assert_eq!(u16::from_le_bytes([bytes[8], bytes[9]]), 0x1234);
    assert_eq!(u16::from_le_bytes([bytes[10], bytes[11]]), 0x5678);
    assert_eq!(bytes[17], 1, "bNumConfigurations");
}

#[test]
fn the_configuration_arrives_as_one_tree() {
    let (bus, _mouse) = plugged();
    let bytes = control_in(&bus, DeviceAddress::DEFAULT, get_descriptor(2, 0, 255));
    // Configuration (9) + interface (9) + HID (9) + endpoint (7).
    assert_eq!(bytes.len(), 34);
    assert_eq!(u16::from_le_bytes([bytes[2], bytes[3]]), 34, "wTotalLength");
    assert_eq!(bytes[4], 1, "bNumInterfaces");
    assert_eq!(bytes[9 + 5], CLASS_HID, "bInterfaceClass");
    assert_eq!(bytes[9 + 6], SUBCLASS_BOOT, "bInterfaceSubClass");
    assert_eq!(bytes[9 + 7], PROTOCOL_MOUSE, "bInterfaceProtocol");
    assert_eq!(bytes[18 + 1], DESC_HID, "the HID descriptor follows");
    assert_eq!(bytes[27 + 2], ENDPOINT | 0x80, "bEndpointAddress");
    assert_eq!(bytes[27 + 3] & 0x3, 3, "an interrupt endpoint");
    assert_eq!(bytes[27 + 6], INTERVAL_HIGH, "bInterval");
}

#[test]
fn a_short_wlength_truncates_rather_than_overruns() {
    let (bus, _mouse) = plugged();
    // The first thing a host does is read eight bytes of an eighteen-byte
    // descriptor, because it needs `bMaxPacketSize0` before it can read
    // the rest (USB 2.0 §9.4.3).
    let bytes = control_in(&bus, DeviceAddress::DEFAULT, get_descriptor(1, 0, 8));
    assert_eq!(bytes.len(), 8);
    assert_eq!(bytes[7], 64);
}

#[test]
fn the_report_descriptor_comes_from_the_interface() {
    let (bus, _mouse) = plugged();
    let setup = SetupPacket {
        // Device to host, standard, recipient interface.
        request_type: 0x81,
        request: request::GET_DESCRIPTOR,
        value: (u16::from(DESC_REPORT) << 8),
        index: 0,
        length: 256,
    };
    let bytes = control_in(&bus, DeviceAddress::DEFAULT, setup);
    assert_eq!(bytes, REPORT_DESCRIPTOR);
}

#[test]
fn the_address_changes_only_when_the_status_stage_completes() {
    let (bus, mouse) = plugged();
    let setup = SetupPacket {
        request_type: 0x00,
        request: request::SET_ADDRESS,
        value: 7,
        index: 0,
        length: 0,
    };
    assert_eq!(bus.setup(DeviceAddress::DEFAULT, 0, setup), Status::Ack);
    assert_eq!(
        mouse.address(),
        DeviceAddress::DEFAULT,
        "USB 2.0 §9.4.6: the new address takes effect after the status stage, \
             and the status stage is addressed to the old one"
    );
    assert_eq!(
        bus.read(DeviceAddress::DEFAULT, 0, &mut []).status,
        Status::Ack
    );
    assert_eq!(mouse.address(), DeviceAddress(7));
    // And the old address answers nothing now.
    assert_eq!(
        bus.setup(DeviceAddress::DEFAULT, 0, setup),
        Status::NoDevice
    );
}

#[test]
fn a_configured_mouse_delivers_reports_and_naks_when_idle() {
    let (bus, mouse) = plugged();
    let address = DeviceAddress::DEFAULT;
    let configure = SetupPacket {
        request_type: 0x00,
        request: request::SET_CONFIGURATION,
        value: 1,
        index: 0,
        length: 0,
    };
    assert_eq!(control_out(&bus, address, configure), Status::Ack);
    assert_eq!(mouse.configuration(), 1);

    // Nothing has moved: an interrupt endpoint with no data NAKs.
    let mut report = [0u8; 8];
    assert_eq!(bus.read(address, ENDPOINT, &mut report).status, Status::Nak);

    mouse.motion(5, -3, 0b001);
    let completion = bus.read(address, ENDPOINT, &mut report);
    assert_eq!(completion.status, Status::Ack);
    assert_eq!(completion.len, 3);
    assert_eq!(report[0], 0b001, "button 1");
    assert_eq!(report[1] as i8, 5);
    assert_eq!(report[2] as i8, -3);

    // And the report is gone.
    assert_eq!(bus.read(address, ENDPOINT, &mut report).status, Status::Nak);
}

#[test]
fn a_debug_peek_does_not_consume_the_report() {
    let (bus, mouse) = plugged();
    mouse.motion(1, 1, 0);
    let mut first = [0u8; 8];
    assert_eq!(
        bus.peek(DeviceAddress::DEFAULT, ENDPOINT, &mut first).len,
        3
    );
    assert!(mouse.has_report(), "a debug read must not pop the endpoint");
    let mut second = [0u8; 8];
    assert_eq!(
        bus.read(DeviceAddress::DEFAULT, ENDPOINT, &mut second).len,
        3
    );
    assert_eq!(first[..3], second[..3]);
    assert!(!mouse.has_report());
}

#[test]
fn the_class_requests_are_answered() {
    let (bus, mouse) = plugged();
    let address = DeviceAddress::DEFAULT;

    let set_idle = SetupPacket {
        // Host to device, class, recipient interface.
        request_type: 0x21,
        request: class_request::SET_IDLE,
        value: 0x2a00,
        index: 0,
        length: 0,
    };
    assert_eq!(control_out(&bus, address, set_idle), Status::Ack);
    let idle = control_in(
        &bus,
        address,
        SetupPacket {
            request_type: 0xa1,
            request: class_request::GET_IDLE,
            value: 0,
            index: 0,
            length: 1,
        },
    );
    assert_eq!(idle, alloc::vec![0x2a]);

    // `GET_REPORT` reports the buttons and no movement: movement is
    // relative, and reporting it twice would move the pointer twice.
    mouse.motion(9, 9, 0b010);
    let report = control_in(
        &bus,
        address,
        SetupPacket {
            request_type: 0xa1,
            request: class_request::GET_REPORT,
            value: 0x0100,
            index: 0,
            length: 3,
        },
    );
    assert_eq!(report, alloc::vec![0b010, 0, 0]);
    assert!(
        mouse.has_report(),
        "GET_REPORT is not a poll of the endpoint"
    );
}

#[test]
fn an_unsupported_request_stalls_the_data_stage_and_not_the_setup() {
    let (bus, _mouse) = plugged();
    let setup = SetupPacket {
        request_type: 0x80,
        request: request::GET_DESCRIPTOR,
        // There is no string descriptor table on this device.
        value: 0x0300,
        index: 0,
        length: 8,
    };
    assert_eq!(
        bus.setup(DeviceAddress::DEFAULT, 0, setup),
        Status::Ack,
        "USB 2.0 §9.2.7: a SETUP is always acknowledged"
    );
    let mut buf = [0u8; 8];
    assert_eq!(
        bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::Stall,
        "the request error lands on the data stage"
    );
}

#[test]
fn a_bus_reset_returns_the_device_to_the_default_state() {
    let (bus, mouse) = plugged();
    let address = DeviceAddress::DEFAULT;
    assert_eq!(
        control_out(
            &bus,
            address,
            SetupPacket {
                request_type: 0,
                request: request::SET_ADDRESS,
                value: 9,
                index: 0,
                length: 0,
            }
        ),
        Status::Ack
    );
    assert_eq!(mouse.address(), DeviceAddress(9));
    bus.reset_port(0);
    assert_eq!(mouse.address(), DeviceAddress::DEFAULT);
    assert_eq!(mouse.configuration(), 0);
}

#[test]
fn the_mouse_round_trips_through_a_snapshot() {
    let (bus, mouse) = plugged();
    let address = DeviceAddress::DEFAULT;
    assert_eq!(
        control_out(
            &bus,
            address,
            SetupPacket {
                request_type: 0,
                request: request::SET_ADDRESS,
                value: 3,
                index: 0,
                length: 0,
            }
        ),
        Status::Ack
    );
    assert_eq!(
        control_out(
            &bus,
            DeviceAddress(3),
            SetupPacket {
                request_type: 0,
                request: request::SET_CONFIGURATION,
                value: 1,
                index: 0,
                length: 0,
            }
        ),
        Status::Ack
    );
    mouse.motion(-4, 4, 0b100);

    // A control transfer left deliberately half-finished: the SETUP has
    // been issued and one packet of the descriptor collected. That is
    // state, and it has to survive.
    assert_eq!(
        bus.setup(DeviceAddress(3), 0, get_descriptor(1, 0, 18)),
        Status::Ack
    );
    let mut first = [0u8; 8];
    assert_eq!(bus.read(DeviceAddress(3), 0, &mut first).len, 8);

    let mut saved = Vec::new();
    mouse.save_to(&mut saved).expect("it saves");

    let fresh = HidMouse::new_detached(0x1234, 0x5678);
    fresh.load_from(&saved).expect("it loads");
    let mut again = Vec::new();
    fresh.save_to(&mut again).expect("it saves");
    assert_eq!(saved, again, "the snapshot did not round trip");

    // And the restored device really is mid-transfer: the *rest* of the
    // descriptor comes out, not the beginning of it again.
    let bus2 = Arc::new(UsbBus::new(1));
    bus2.attach(0, fresh.device()).expect("an empty port");
    bus2.set_enabled(0, true);
    let mut rest = [0u8; 64];
    let completion = bus2.read(DeviceAddress(3), 0, &mut rest);
    assert_eq!(
        completion.len, 10,
        "eighteen bytes less the eight already read"
    );
    assert_eq!(rest[0], 0x34, "idVendor's low byte, at offset 8");
}

/// A report queued but not collected is state too.
#[test]
fn a_queued_report_survives_a_snapshot() {
    let (_bus, mouse) = plugged();
    mouse.motion(7, -7, 0b011);
    let mut saved = Vec::new();
    mouse.save_to(&mut saved).expect("it saves");

    let fresh = HidMouse::new_detached(0, 0);
    fresh.load_from(&saved).expect("it loads");
    assert!(fresh.has_report());

    let bus = Arc::new(UsbBus::new(1));
    bus.attach(0, fresh.device()).expect("an empty port");
    bus.set_enabled(0, true);
    let mut report = [0u8; 8];
    assert_eq!(
        bus.read(DeviceAddress::DEFAULT, ENDPOINT, &mut report).len,
        3
    );
    assert_eq!(report[1] as i8, 7);
    assert_eq!(report[2] as i8, -7);
}
