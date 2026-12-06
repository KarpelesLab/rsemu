    use super::*;
    use crate::bus::usb::{ControlTransfer, host};
    use crate::core::hosts::HostObjects;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};

    const DESC: u32 = 0x2000_0000;
    const EP0_OUT: u32 = 0x2000_0100;
    const EP0_IN: u32 = 0x2000_0200;

    fn usb() -> (Block<Usb>, Arc<UsbBus>, Arc<AddressSpace>) {
        let hosts = Arc::new(HostObjects::new());
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0x2000_0000)
            .unwrap();
        let props = Props::new().with("bus", "usb").with_hosts(Arc::clone(&hosts));
        let b = build(&props).unwrap();
        b.attach_bus(&space, RequesterId(3));
        let bus = buses::open(&hosts, "usb", 1).unwrap();
        (b, bus, space)
    }

    fn put32(space: &AddressSpace, at: u32, v: u32) {
        space.write_bytes(u64::from(at), &v.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, len: usize) -> alloc::vec::Vec<u8> {
        let mut b = alloc::vec![0u8; len];
        space.read_bytes(u64::from(at), &mut b, MemAttrs::DEFAULT).unwrap();
        b
    }

    /// What firmware does to get on the bus with a 64-byte control
    /// endpoint 0.
    fn attach(b: &Block<Usb>, space: &AddressSpace) {
        put32(space, DESC, EP0_OUT);
        put32(space, DESC + 4, 3 << 28);
        put32(space, DESC + 16, EP0_IN);
        put32(space, DESC + 20, 3 << 28);
        b.poke(0x24, DESC);
        b.poke_n(0x00, 1, ENABLE);
        b.poke_n(0x100, 1, 0x11); // EPCFG0: control, both banks
        b.poke_n(0x08, 2, 0); // CTRLB: attach
    }

    #[test]
    fn it_is_on_the_bus_only_when_enabled_and_attached() {
        let (b, bus, space) = usb();
        assert!(!bus.connected(0));
        attach(&b, &space);
        assert!(bus.connected(0));
        b.poke_n(0x08, 2, DETACH);
        assert!(!bus.connected(0));
    }

    #[test]
    fn a_reset_and_get_descriptor_reach_the_firmware_and_its_answer_reaches_the_host() {
        let (b, bus, space) = usb();
        attach(&b, &space);
        b.poke_n(0x18, 2, EORST);
        bus.reset_port(0);
        bus.set_enabled(0, true);
        assert_eq!(b.peek_n(0x1c, 2) & EORST, EORST);
        assert_eq!(b.irq() & 1, 1, "EORST on the `other` line");
        b.poke_n(0x1c, 2, EORST);

        // GET_DESCRIPTOR(device, 18): the SETUP lands in bank 0.
        b.poke_n(0x109, 1, RXSTP | TRCPT1);
        let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
        assert!(!xfer.step(&bus, DeviceAddress::DEFAULT, 64).is_finished());
        assert_eq!(b.peek_n(0x107, 1) & RXSTP, RXSTP);
        assert_eq!(get(&space, EP0_OUT, 8), [0x80, 6, 0, 1, 0, 0, 18, 0]);
        assert_eq!(b.peek_n(0x106, 1) & BK0RDY, BK0RDY);

        // The firmware answers with 18 bytes on bank 1.
        let descriptor: alloc::vec::Vec<u8> = (0..18).collect();
        space
            .write_bytes(u64::from(EP0_IN), &descriptor, MemAttrs::DEFAULT)
            .unwrap();
        put32(&space, DESC + 20, 3 << 28 | 18);
        b.poke_n(0x107, 1, RXSTP);
        b.poke_n(0x104, 1, BK0RDY); // EPSTATUSCLR: take the next OUT (status)
        b.poke_n(0x105, 1, BK1RDY); // EPSTATUSSET: bank 1 ready
        for _ in 0..8 {
            if xfer.step(&bus, DeviceAddress::DEFAULT, 64).is_finished() {
                break;
            }
        }
        assert_eq!(xfer.failure(), None);
        assert_eq!(xfer.data(), descriptor.as_slice());
        assert_eq!(b.peek_n(0x107, 1) & TRCPT1, TRCPT1);
        assert_eq!(b.irq() & 1 << 3, 1 << 3, "the trcpt1 line");
    }

    #[test]
    fn set_address_moves_the_device_once_adden_is_set() {
        let (b, bus, space) = usb();
        attach(&b, &space);
        bus.reset_port(0);
        bus.set_enabled(0, true);
        assert!(bus.find(DeviceAddress::DEFAULT).is_some());
        b.poke_n(0x0a, 1, ADDEN | 9);
        assert!(bus.find(DeviceAddress(9)).is_some());
        bus.reset_port(0);
        assert_eq!(b.peek_n(0x0a, 1), 0, "a reset clears DADD");
    }

    #[test]
    fn a_stall_request_stalls_and_an_unready_bank_naks() {
        let (b, bus, space) = usb();
        attach(&b, &space);
        bus.reset_port(0);
        bus.set_enabled(0, true);
        let mut buf = [0u8; 8];
        assert_eq!(bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status, Status::Nak);
        assert_eq!(b.peek_n(0x107, 1) & TRFAIL1, TRFAIL1);
        b.poke_n(0x105, 1, STALLRQ1);
        assert_eq!(bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status, Status::Stall);
        assert_eq!(b.peek_n(0x107, 1) & STALL1, STALL1);
    }

    #[test]
    fn a_snapshot_round_trips_and_keeps_the_device_on_the_bus() {
        let (a, _bus, space) = usb();
        attach(&a, &space);
        a.poke_n(0x0a, 1, ADDEN | 3);
        let (b, bus_b, _) = usb();
        periph::round_trip(&a, &b);
        assert!(bus_b.connected(0));
        assert_eq!(b.peek_n(0x0a, 1), ADDEN | 3);
    }
