    use super::*;
    use crate::core::device::Device;

    fn pcc() -> (Block<Pcc>, Arc<PccLink>) {
        let hosts = Arc::new(HostObjects::new());
        let b = build(&Props::new().with("link", "cam").with_hosts(Arc::clone(&hosts))).unwrap();
        let link = open_link(&hosts, "cam").unwrap();
        (b, link)
    }

    fn feed(b: &Block<Pcc>, link: &PccLink, data: &[(u16, bool)]) {
        for &(d, den) in data {
            link.push(PccSample::with_enables(d, den, den));
        }
        periph::run_for(b, data.len() as u64);
    }

    #[test]
    fn four_bytes_pack_into_rhr_while_the_enables_are_high() {
        // Figure 52-3: DSIZE 4, ALWYS 0.
        let (b, link) = pcc();
        b.poke(0x00, 2 << 4);
        b.poke(0x00, 2 << 4 | PCEN);
        feed(&b, &link, &[(0x01, false), (0x12, false), (0x23, true), (0x34, true), (0x45, true), (0x56, true), (0x67, false)]);
        assert_eq!(b.peripheral().status() & DRDY, DRDY);
        assert_eq!(b.peek(0x14), 0x5645_3423);
        assert_eq!(b.peripheral().status() & DRDY, 0, "the read clears DRDY");
    }

    #[test]
    fn ten_bit_data_scaled_and_half_sampled() {
        // Figure 52-8: ISIZE 10 bits, DSIZE 2, ALWYS, SCALE.
        let (b, link) = pcc();
        b.poke(0x00, 1 << 16 | ALWYS | SCALE | 1 << 4);
        b.poke(0x00, 1 << 16 | ALWYS | SCALE | 1 << 4 | PCEN);
        feed(&b, &link, &[(0x101, false), (0x112, false)]);
        assert_eq!(b.peek(0x14), 0x4480_4040);
        // Figure 52-9: HALFS, FRSTS 0, 8-bit, DSIZE 4.
        b.poke(0x00, 0);
        b.poke(0x00, HALFS | 2 << 4 | PCEN);
        feed(&b, &link, &[(0x01, true), (0x12, true), (0x23, true), (0x34, true), (0x45, true), (0x56, true), (0x67, true)]);
        assert_eq!(b.peek(0x14), 0x6745_2301);
    }

    #[test]
    fn an_unread_word_overruns() {
        let (b, link) = pcc();
        b.poke(0x00, PCEN);
        feed(&b, &link, &[(1, true), (2, true)]);
        assert_eq!(b.peripheral().status(), DRDY | OVRE);
        assert_eq!(b.debug_peek_n(0x10, 4), DRDY | OVRE, "a debugger's read clears nothing");
        assert_eq!(b.peek(0x10), DRDY | OVRE);
        assert_eq!(b.peripheral().status(), DRDY, "a read clears OVRE");
        assert_eq!(b.peek(0x14), 2);
    }

    #[test]
    fn the_pins_clock_data_in() {
        let (b, _link) = pcc();
        b.poke(0x00, ALWYS | PCEN);
        b.shared().run(|p, ctx| {
            p.set_input(ctx, L_DATA, Level::High);
            p.set_input(ctx, L_DATA + 7, Level::High);
            p.set_input(ctx, L_CLK, Level::High);
        });
        assert_eq!(b.peek(0x14), 0x81);
    }

    #[test]
    fn mr_is_write_protected_by_wpmr() {
        let (b, _link) = pcc();
        b.poke(0xe0, WPKEY << 8 | WPEN);
        b.poke(0x00, PCEN);
        assert_eq!(b.peek(0x00), 0);
        assert_eq!(b.peek(0xe4), 1);
        assert_eq!(b.peek(0xe4), 0, "WPVS clears on read");
        b.poke(0xe0, 0x1234 << 8);
        assert_eq!(b.peek(0xe0), WPEN, "the wrong key changes nothing");
    }

    #[test]
    fn a_snapshot_with_data_queued_restores_the_queue() {
        let (a, link_a) = pcc();
        a.poke(0x00, 1 << 4 | PCEN);
        for d in [0x11, 0x22, 0x33] {
            link_a.push(PccSample::new(d));
        }
        let (b, link_b) = pcc();
        periph::round_trip(&a, &b);
        assert_eq!(link_b.pending(), 3, "the queue came with the snapshot");
        periph::run_for(&a, 3);
        periph::run_for(&b, 3);
        assert_eq!(a.peek(0x14), b.peek(0x14));
        assert_eq!(b.peek(0x14), 0x2211);
    }

    #[test]
    fn a_recorded_payload_queues_data() {
        let (b, link) = pcc();
        let mut payload = alloc::vec::Vec::new();
        payload.extend_from_slice(&record(PccSample::new(0x5a)));
        payload.extend_from_slice(&record(PccSample::with_enables(0x3c, false, true)));
        payload.push(0xff); // a partial record, dropped
        sink(&link).deliver(&payload);
        assert_eq!(link.pending(), 2);
        b.poke(0x00, ALWYS | 1 << 4 | PCEN);
        periph::run_for(&b, 2);
        assert_eq!(b.peek(0x14), 0x3c5a);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, link) = pcc();
        a.poke(0x00, 1 << 4 | PCEN);
        feed(&a, &link, &[(7, true)]);
        let (b, link_b) = pcc();
        periph::round_trip(&a, &b);
        feed(&b, &link_b, &[(9, true)]);
        assert_eq!(b.peek(0x14), 0x0907);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x00), 0);
    }
