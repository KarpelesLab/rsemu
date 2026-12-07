    use super::*;
    use crate::bus::usb::{ControlTransfer, host};
    use crate::core::device::Device;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};

    const DESC: u32 = 0x2000_0000;
    const EP0_OUT: u32 = 0x2000_0100;
    const EP0_IN: u32 = 0x2000_0200;
    const EP1_OUT: u32 = 0x2000_0300;
    const EP1_IN: u32 = 0x2000_0400;

    /// A full-speed frame, 1 ms, in ticks of the 48 MHz `clock`.
    const FRAME: u64 = 48_000;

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
        // The host's next frame: a token now finds both banks ready.
        periph::run_for(&b, FRAME);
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

    #[test]
    fn a_snapshot_keeps_when_the_banks_were_handed_over() {
        let (a, bus, space) = usb();
        interrupt_endpoint(&a, &bus, &space);
        periph::run_for(&a, 1000);
        a.poke_n(0x124, 1, BK0RDY);
        a.poke_n(0x125, 1, BK1RDY);
        periph::run_for(&a, 10);
        let (b, _, _) = usb();
        periph::round_trip(&a, &b);
        let want = *a.peripheral().state.lock();
        assert_eq!(*b.peripheral().state.lock(), want);
        assert_eq!(b.peripheral().state.lock().ep[1].out_ready, 1000);
    }

    #[test]
    fn a_v1_snapshot_upgrades_to_v2() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

        let (saved, bus, space) = usb();
        interrupt_endpoint(&saved, &bus, &space);
        let mut shape = MachineShape::new();
        shape.add_device("usb", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape.clone());
        {
            let mut chunk = w.chunk("usb", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let v2 = w.to_vec().unwrap();
        let reader = StateReader::new(&v2).unwrap();
        let (_, _, body) = reader.load_raw("usb").unwrap();
        // v2's tail: the tick and two ticks per endpoint.
        let cut = 8 * (1 + 2 * ENDPOINTS);
        let mut w = StateWriter::new(shape);
        w.raw_chunk("usb", CLASS_NAME, 1, &body[..body.len() - cut])
            .unwrap();
        let old = w.to_vec().unwrap();
        let mut steps = Migrations::new();
        migrations(&mut steps).unwrap();
        let reader = StateReader::new(&old).unwrap();
        let chunk = reader.load("usb", CLASS_NAME, STATE_VERSION, &steps).unwrap();
        assert!(chunk.migrated());
        let (restored, _, _) = usb();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        // The saved block stood at tick 0 with every bank ready since then,
        // which is what the step appends.
        let want = *saved.peripheral().state.lock();
        assert_eq!(*restored.peripheral().state.lock(), want);
    }

    /// Endpoint 1 as an interrupt endpoint both ways with 64-byte packets,
    /// as a HID function enables it: bank 0 the CPU's (`BK0RDY`) and bank 1
    /// empty, both NAKing until armed. The device answers at the default
    /// address.
    fn interrupt_endpoint(b: &Block<Usb>, bus: &UsbBus, space: &AddressSpace) {
        attach(b, space);
        bus.reset_port(0);
        bus.set_enabled(0, true);
        put32(space, DESC + 32, EP1_OUT);
        put32(space, DESC + 36, 3 << 28 | 64 << 14);
        put32(space, DESC + 48, EP1_IN);
        put32(space, DESC + 52, 3 << 28 | 64);
        b.poke_n(0x120, 1, 0x44); // EPCFG1: interrupt, both banks
        b.poke_n(0x125, 1, BK0RDY);
        b.poke_n(0x124, 1, BK1RDY);
    }

    #[test]
    fn a_transaction_whose_token_came_before_the_bank_was_armed_naks() {
        let (b, bus, space) = usb();
        interrupt_endpoint(&b, &bus, &space);
        periph::run_for(&b, FRAME);
        let need = transaction_ticks(64);
        assert_eq!(need, 605 * 4, "93 + 8 * 64 bit times, four ticks each");

        // OUT: armed by clearing BK0RDY.
        b.poke_n(0x124, 1, BK0RDY);
        let packet = [0x5au8; 64];
        let dev = DeviceAddress::DEFAULT;
        assert_eq!(bus.write(dev, 1, &packet).status, Status::Nak);
        assert_eq!(b.peek_n(0x127, 1) & (TRFAIL0 | TRCPT0), TRFAIL0);
        b.poke_n(0x127, 1, TRFAIL0);
        periph::run_for(&b, need - 1);
        assert_eq!(bus.write(dev, 1, &packet).status, Status::Nak);
        periph::run_for(&b, 1);
        assert_eq!(bus.write(dev, 1, &packet).status, Status::Ack);
        assert_eq!(b.peek_n(0x127, 1) & TRCPT0, TRCPT0);
        assert_eq!(get(&space, EP1_OUT, 64), packet);
        // A shorter packet was on the wire for less time.
        b.poke_n(0x124, 1, BK0RDY);
        periph::run_for(&b, transaction_ticks(8));
        assert_eq!(bus.write(dev, 1, &packet[..8]).status, Status::Ack);

        // IN: armed by setting BK1RDY. Clearing an already clear BK0RDY, or
        // setting an already set BK1RDY, hands nothing over again.
        let mut buf = [0u8; 64];
        b.poke_n(0x125, 1, BK1RDY);
        assert_eq!(bus.read(dev, 1, &mut buf).status, Status::Nak);
        assert_eq!(b.peek_n(0x127, 1) & TRFAIL1, TRFAIL1);
        periph::run_for(&b, need - 1);
        b.poke_n(0x125, 1, BK1RDY);
        assert_eq!(bus.read(dev, 1, &mut buf).status, Status::Nak);
        periph::run_for(&b, 1);
        let got = bus.read(dev, 1, &mut buf);
        assert_eq!((got.status, got.len), (Status::Ack, 64));
        assert_eq!(b.peek_n(0x127, 1) & TRCPT1, TRCPT1);
        // A transaction already under way is not interrupted: the bank stays
        // ready from one packet to the next.
        b.poke_n(0x124, 1, BK0RDY);
        periph::run_for(&b, FRAME);
        b.poke_n(0x124, 1, BK0RDY);
        assert_eq!(bus.write(dev, 1, &packet).status, Status::Ack);
    }

    /// The firmware side of the reproducer: what ASF4's device driver
    /// (`hpl_usb.c`) and the BitBox02's HID endpoint code
    /// (`src/usb/class/hid/hww/hid_hww.c`, Apache-2.0) do with one endpoint,
    /// register by register. Only the sequence is taken from them: the
    /// driver arms a bank inside a critical section (buffer, `PCKSIZE`,
    /// `EPINTENSET`, then `BK0RDY` cleared or `BK1RDY` set) and leaves it,
    /// its caller *then* records the transfer as outstanding (`_has_data =
    /// false` after a read is armed, `_send_busy = true` after a write is),
    /// and the completion interrupt's callback records it done (`_has_data
    /// = true`, `_send_busy = false`). The interrupt handler takes
    /// `EPINTFLAG & EPINTEN` and handles `TRFAIL` before `TRCPT`, one per
    /// entry, and is entered again for as long as a line is up.
    #[derive(Debug, Default)]
    struct Firmware {
        /// The OUT callback has run since the read was armed.
        has_data: bool,
        /// The write is outstanding.
        send_busy: bool,
        /// What the OUT callback saw.
        received: alloc::vec::Vec<u8>,
    }

    /// One step of the firmware's main line, a few instructions long.
    #[derive(Debug, Clone, Copy)]
    enum Step {
        /// A register write, inside the driver's critical section or not.
        Poke { at: u32, value: u32, masked: bool },
        /// A descriptor word in SRAM, inside the critical section.
        Desc { at: u32, value: u32 },
        /// The return path: instructions that touch nothing here.
        Nothing,
        /// The caller's record: a read outstanding, nothing received yet.
        ReadArmed,
        /// The caller's record: a write outstanding.
        WriteArmed,
    }

    /// Ticks of the 48 MHz clock per step: ten cycles of a 120 MHz core.
    const STEP: u64 = 4;

    fn arm_out() -> [Step; 5] {
        [
            Step::Desc {
                at: DESC + 36,
                value: 3 << 28 | 64 << 14,
            },
            Step::Poke {
                at: 0x129,
                value: TRCPT0 | TRFAIL0 | STALL0,
                masked: true,
            },
            Step::Poke {
                at: 0x124,
                value: BK0RDY,
                masked: false,
            },
            Step::Nothing,
            Step::ReadArmed,
        ]
    }

    fn arm_in() -> [Step; 5] {
        [
            Step::Desc {
                at: DESC + 52,
                value: 3 << 28 | 64,
            },
            Step::Poke {
                at: 0x129,
                value: TRCPT1 | TRFAIL1 | STALL1,
                masked: true,
            },
            Step::Poke {
                at: 0x125,
                value: BK1RDY,
                masked: false,
            },
            Step::Nothing,
            Step::WriteArmed,
        ]
    }

    impl Firmware {
        /// Run `step`; whether interrupts stay masked after it.
        fn step(&mut self, b: &Block<Usb>, space: &AddressSpace, step: Step) -> bool {
            match step {
                Step::Poke { at, value, masked } => {
                    b.poke_n(at, 1, value);
                    masked
                }
                Step::Desc { at, value } => {
                    put32(space, at, value);
                    true
                }
                Step::Nothing => false,
                Step::ReadArmed => {
                    self.has_data = false;
                    false
                }
                Step::WriteArmed => {
                    self.send_busy = true;
                    false
                }
            }
        }

        /// The USB interrupt handler, entered while a line is up.
        fn isr(&mut self, b: &Block<Usb>, space: &AddressSpace) {
            for _ in 0..16 {
                if b.irq() == 0 {
                    return;
                }
                assert_eq!(b.peek_n(0x20, 2), 1 << 1, "only endpoint 1 interrupts");
                let flags = b.peek_n(0x127, 1) & b.peek_n(0x129, 1);
                if flags & TRFAIL1 != 0 {
                    b.poke_n(0x127, 1, TRFAIL1);
                    b.poke_n(0x128, 1, TRFAIL1);
                } else if flags & TRCPT1 != 0 {
                    b.poke_n(0x127, 1, TRCPT1);
                    b.poke_n(0x128, 1, TRCPT1 | TRFAIL1 | STALL1);
                    self.send_busy = false;
                }
                if flags & TRFAIL0 != 0 {
                    b.poke_n(0x127, 1, TRFAIL0);
                    b.poke_n(0x128, 1, TRFAIL0);
                } else if flags & TRCPT0 != 0 {
                    let count = get(space, DESC + 36, 4)[0];
                    b.poke_n(0x127, 1, TRCPT0);
                    b.poke_n(0x128, 1, TRCPT0 | TRFAIL0 | STALL0);
                    self.received = get(space, EP1_OUT, usize::from(count));
                    self.has_data = true;
                }
            }
            panic!("the interrupt handler never lowered the line");
        }
    }

    /// The firmware arms endpoint 1's `dir` bank in the steps of `steps`,
    /// one every [`STEP`] ticks, while a host that has a transaction for it
    /// offers it `phase` ticks after the first step and once a frame after
    /// that until it is ACKed. Returns the firmware once all is quiet, and
    /// how many offers it took.
    fn race(phase: u64, steps: &[Step], out: bool) -> (Firmware, u32) {
        let (b, bus, space) = usb();
        interrupt_endpoint(&b, &bus, &space);
        let packet: alloc::vec::Vec<u8> = (0..64).collect();
        space
            .write_bytes(u64::from(EP1_IN), &packet, MemAttrs::DEFAULT)
            .unwrap();
        periph::run_for(&b, FRAME);
        let start = b.current_tick();
        let mut fw = Firmware::default();
        let mut masked = false;
        let mut next_step = 0;
        let mut offer = start + phase;
        let mut offers = 0;
        loop {
            let step_at = start + STEP * next_step as u64;
            let more_steps = next_step < steps.len();
            if offers > 0 && offer == u64::MAX && !more_steps {
                break;
            }
            if more_steps && step_at < offer {
                periph::run_for(&b, step_at - b.current_tick());
                masked = fw.step(&b, &space, steps[next_step]);
                next_step += 1;
            } else {
                assert!(offers < 4, "the host's transaction was never taken");
                periph::run_for(&b, offer - b.current_tick());
                offers += 1;
                let status = if out {
                    bus.write(DeviceAddress::DEFAULT, 1, &packet).status
                } else {
                    let mut buf = [0u8; 64];
                    let got = bus.read(DeviceAddress::DEFAULT, 1, &mut buf);
                    if got.status == Status::Ack {
                        assert_eq!(buf.as_slice(), packet.as_slice());
                    }
                    got.status
                };
                offer = if status == Status::Ack {
                    u64::MAX
                } else {
                    offer + FRAME
                };
            }
            if !masked {
                fw.isr(&b, &space);
            }
        }
        // And some time for anything left over.
        periph::run_for(&b, FRAME);
        fw.isr(&b, &space);
        (fw, offers)
    }

    /// Issue #207: a packet ACKed to the host must reach the firmware,
    /// wherever the host's transaction falls against the firmware's arming
    /// of the bank — before it (NAKed, offered again a frame later), in the
    /// few instructions between the arming and the caller's record of it,
    /// or after.
    #[test]
    fn no_acked_packet_is_lost_wherever_it_falls_against_the_arming() {
        let window = transaction_ticks(64) + STEP * 8;
        let mut retried = 0;
        for phase in 0..window {
            let (fw, offers) = race(phase, &arm_out(), true);
            assert!(
                fw.has_data,
                "an OUT ending {phase} ticks after the arming was ACKed and lost"
            );
            assert_eq!(fw.received, (0..64).collect::<alloc::vec::Vec<u8>>());
            let (fw, more) = race(phase, &arm_in(), false);
            assert!(
                !fw.send_busy,
                "an IN ending {phase} ticks after the arming was ACKed and its completion lost"
            );
            retried += u32::from(offers > 1) + u32::from(more > 1);
        }
        // The early ones waited a frame; past the token time, none did.
        assert!(retried > 0);
        let (_, offers) = race(window, &arm_out(), true);
        assert_eq!(offers, 1);
    }
