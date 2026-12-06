    use super::*;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    fn wired() -> (Uarths, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart = Uarths::with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "test".into());
        (uart, port)
    }

    fn rd(u: &Uarths, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        u.shared.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn wr(u: &Uarths, offset: u64, value: u32) {
        u.shared
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(u: &Uarths, ticks: u64) {
        let now = Device::current_tick(u);
        Device::advance_to(u, now + ticks);
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn probe(u: &Uarths) -> Arc<Probe> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        u.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        probe
    }

    /// The SDK's `uarths_init` at a divisor of 9: ten ticks a bit, a hundred a
    /// frame.
    fn init(u: &Uarths) {
        wr(u, DIV, 9);
        wr(u, TXCTRL, EN);
        wr(u, RXCTRL, EN);
        wr(u, IP, 0);
        wr(u, IE, 0);
    }

    #[test]
    fn bytes_leave_at_the_end_of_their_frames() {
        let (u, port) = wired();
        init(&u);
        for b in b"hi" {
            assert_eq!(rd(&u, TXDATA) & FLAG, 0);
            wr(&u, TXDATA, u32::from(*b));
        }
        tick(&u, 99);
        assert!(port.drain().is_empty(), "the first stop bit is not over");
        tick(&u, 1);
        assert_eq!(port.drain(), b"h");
        tick(&u, 99);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"i");
        // Two stop bits make the frame eleven bits long.
        wr(&u, TXCTRL, EN | NSTOP);
        wr(&u, TXDATA, u32::from(b'!'));
        tick(&u, 109);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"!");
    }

    #[test]
    fn the_fifo_fills_and_txen_gates_the_transmitter() {
        let (u, port) = wired();
        wr(&u, DIV, 9);
        for b in 0..9u32 {
            wr(&u, TXDATA, b);
        }
        assert_eq!(
            rd(&u, TXDATA) & FLAG,
            FLAG,
            "eight is full; the ninth was dropped"
        );
        tick(&u, 10_000);
        assert!(port.drain().is_empty(), "TXEN is clear");
        wr(&u, TXCTRL, EN);
        assert_eq!(rd(&u, TXDATA) & FLAG, 0, "one went to the shift register");
        tick(&u, 800);
        assert_eq!(port.drain(), (0..8).collect::<Vec<u8>>());
    }

    #[test]
    fn the_transmit_watermark_follows_the_fifo() {
        let (u, _port) = wired();
        let irq = probe(&u);
        init(&u);
        wr(&u, TXCTRL, EN | (2 << 16));
        assert_eq!(rd(&u, IP) & IP_TXWM, IP_TXWM, "empty is below two");
        wr(&u, IE, IP_TXWM);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1);
        for b in 0..4u32 {
            wr(&u, TXDATA, b);
        }
        // One in the shift register, three in the FIFO.
        assert_eq!(rd(&u, IP) & IP_TXWM, 0);
        assert_eq!(irq.level.load(Ordering::Relaxed), 0);
        tick(&u, 100);
        assert_eq!(rd(&u, IP) & IP_TXWM, 0, "two left is not fewer than two");
        tick(&u, 100);
        assert_eq!(rd(&u, IP) & IP_TXWM, IP_TXWM);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn the_host_types_into_rxdata_at_line_rate() {
        let (u, port) = wired();
        let irq = probe(&u);
        init(&u);
        wr(&u, IE, IP_RXWM);
        port.feed(b"ab");
        tick(&u, 1);
        assert_eq!(
            irq.level.load(Ordering::Relaxed),
            1,
            "RXCNT 0: one byte is above it"
        );
        assert_eq!(rd(&u, RXDATA), u32::from(b'a'));
        assert_eq!(rd(&u, RXDATA), FLAG, "the second is still on the wire");
        assert_eq!(irq.level.load(Ordering::Relaxed), 0);
        tick(&u, 100);
        assert_eq!(rd(&u, RXDATA), u32::from(b'b'));
        assert_eq!(rd(&u, RXDATA) & FLAG, FLAG);
    }

    #[test]
    fn rxen_clear_leaves_the_bytes_with_the_host() {
        let (u, port) = wired();
        wr(&u, DIV, 9);
        port.feed(b"z");
        tick(&u, 1000);
        assert_eq!(rd(&u, RXDATA), FLAG);
        wr(&u, RXCTRL, EN | (1 << 16));
        assert_eq!(rd(&u, IP) & IP_RXWM, 0, "one is not above one");
        assert_eq!(rd(&u, RXDATA), u32::from(b'z'));
    }

    #[test]
    fn a_debug_read_pops_nothing_and_a_debug_write_is_refused() {
        let (u, port) = wired();
        init(&u);
        port.feed(b"k");
        tick(&u, 1);
        let mut b = [0u8; 4];
        u.shared.read(RXDATA, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(b), u32::from(b'k'));
        assert_eq!(rd(&u, RXDATA), u32::from(b'k'), "still there");
        assert!(
            u.shared
                .write(TXDATA, &[1, 0, 0, 0], MemAttrs::DEBUG)
                .is_err()
        );
        assert!(
            u.shared
                .read(TXDATA, &mut [0u8; 1], MemAttrs::DEFAULT)
                .is_err()
        );
    }

    #[test]
    fn a_snapshot_round_trips_with_a_frame_on_the_wire() {
        let (saved, port) = wired();
        init(&saved);
        wr(&saved, TXCTRL, EN | (3 << 16));
        wr(&saved, IE, IP_TXWM | IP_RXWM);
        for b in b"abc" {
            wr(&saved, TXDATA, u32::from(*b));
        }
        port.feed(b"q");
        tick(&saved, 30);
        let (restored, other) = wired();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());
        tick(&restored, 70);
        assert_eq!(other.drain(), b"a", "the frame finishes where it was");
    }

    #[test]
    fn properties_are_checked() {
        assert_eq!(
            Uarths::new(&Props::new()).unwrap().port_name(),
            DEFAULT_PORT
        );
        assert!(Uarths::new(&Props::new().with("prot", "x")).is_err());
    }
