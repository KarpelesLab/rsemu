    use super::*;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;

    const RBR: u64 = 0x00;
    const IER: u64 = 0x04;
    const IIR: u64 = 0x08;
    const LCR: u64 = 0x0c;
    const MCR: u64 = 0x10;
    const LSR: u64 = 0x14;
    const SCR: u64 = 0x1c;

    fn wired() -> (Uart, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart = Uart::with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "test".into());
        (uart, port)
    }

    fn rd(u: &Uart, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        u.shared.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn wr(u: &Uart, offset: u64, value: u32) {
        u.shared
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(u: &Uart, ticks: u64) {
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

    fn probe(u: &Uart, pin: &str) -> Arc<Probe> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        u.connect(pin, WireSource::new(wire, id)).unwrap();
        probe
    }

    /// The SDK's `uart_configure(channel, baud, 8, STOP_1, PARITY_NONE)`
    /// with `freq / baud` = 37: DLH 0, DLL 2, DLF 5 — a 37-tick bit, a
    /// 370-tick frame.
    fn configure(u: &Uart) {
        let divisor = 37u32;
        let dlh = divisor >> 12;
        let dll = (divisor - (dlh << 12)) / 16;
        let dlf = divisor - (dlh << 12) - dll * 16;
        wr(u, LCR, rd(u, LCR) | 0x80);
        wr(u, IER, dlh);
        wr(u, RBR, dll);
        wr(u, DLF, dlf);
        wr(u, LCR, 0);
        wr(u, LCR, 3);
        wr(u, LCR, rd(u, LCR) & !0x80);
        wr(u, IER, rd(u, IER) | 0x80);
        // RT = 1 character, TET = half, DMA mode 1, FIFOs on.
        wr(u, IIR, 0x3 << 4 | 1 << 3 | 1);
    }

    #[test]
    fn the_sdk_configuration_times_frames_from_dll_and_dlf() {
        let (u, port) = wired();
        configure(&u);
        assert_eq!(rd(&u, DLF), 5);
        // uart_channel_putc: wait while LSR bit 5 (FIFO full, PTIME), write.
        for b in b"ok" {
            assert_eq!(rd(&u, LSR) & 0x20, 0);
            wr(&u, RBR, u32::from(*b));
        }
        assert_eq!(rd(&u, USR) & USR_BUSY, USR_BUSY);
        assert_eq!(rd(&u, TFL), 1, "one in the shift register, one in the FIFO");
        tick(&u, 369);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"o");
        tick(&u, 370);
        assert_eq!(port.drain(), b"k");
        assert_eq!(rd(&u, LSR) & 0x40, 0x40, "TEMT");
        assert_eq!(rd(&u, USR), USR_TFNF | USR_TFE);
        // Parity and two stop bits make the frame twelve bits.
        wr(&u, LCR, 3 | 4 | 8);
        wr(&u, RBR, u32::from(b'!'));
        tick(&u, 12 * 37 - 1);
        assert!(port.drain().is_empty());
        tick(&u, 1);
        assert_eq!(port.drain(), b"!");
    }

    #[test]
    fn ptime_makes_thre_mean_full_and_usr_follows_the_fifo() {
        let (u, _port) = wired();
        configure(&u);
        wr(&u, HTX, 1);
        for b in 0..16u32 {
            assert_eq!(rd(&u, USR) & USR_TFNF, USR_TFNF);
            wr(&u, RBR, b);
        }
        assert_eq!(rd(&u, LSR) & 0x20, 0x20, "THRE reads full under PTIME");
        assert_eq!(rd(&u, USR) & (USR_TFNF | USR_TFE), 0);
        assert_eq!(rd(&u, TFL), 16);
        // Without PTIME it is the classic "holding register empty".
        wr(&u, IER, 0);
        assert_eq!(rd(&u, LSR) & 0x20, 0);
        wr(&u, SRR, 4);
        assert_eq!(rd(&u, LSR) & 0x60, 0x60);
    }

    #[test]
    fn the_thre_interrupt_follows_the_tet_threshold() {
        let (u, _port) = wired();
        let irq = probe(&u, IRQ_PIN);
        configure(&u);
        for b in 0..12u32 {
            wr(&u, RBR, b);
        }
        // One shifting, eleven queued: above the threshold of eight.
        wr(&u, IER, 0x80 | 0x02);
        assert_eq!(irq.level.load(Ordering::Relaxed), 0);
        tick(&u, 3 * 370);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1, "down to eight");
        assert_eq!(rd(&u, IIR) & 0xf, 2);
        assert_eq!(
            irq.level.load(Ordering::Relaxed),
            0,
            "reading IIR acknowledges"
        );
    }

    #[test]
    fn the_host_is_received_with_trigger_levels_and_the_timeout() {
        let (u, port) = wired();
        let irq = probe(&u, IRQ_PIN);
        configure(&u);
        // RT = a quarter (four characters).
        wr(&u, SRT, 1);
        assert_eq!(rd(&u, SRT), 1);
        wr(&u, IER, 0x01);
        port.feed(b"abc");
        // The first is taken where the block is next caught up, the rest a
        // frame apart.
        tick(&u, 1);
        assert_eq!(rd(&u, RFL), 1);
        tick(&u, 2 * 370);
        assert_eq!(rd(&u, RFL), 3);
        assert_eq!(irq.level.load(Ordering::Relaxed), 0, "below the trigger");
        tick(&u, 4 * 370);
        assert_eq!(irq.level.load(Ordering::Relaxed), 1);
        assert_eq!(rd(&u, IIR) & 0xf, 0xc, "character timeout");
        assert_eq!(rd(&u, LSR) & 1, 1);
        assert_eq!(rd(&u, RBR), u32::from(b'a'));
        assert_eq!(rd(&u, IIR) & 0xf, 1, "a read clears it");
        assert_eq!(rd(&u, SRBR_FIRST + 8), u32::from(b'b'), "SRBR ignores DLAB");
        assert_eq!(rd(&u, RBR), u32::from(b'c'));
        assert_eq!(rd(&u, USR) & USR_RFNE, 0);
        // Four at once reach the trigger.
        port.feed(b"wxyz");
        tick(&u, 1);
        tick(&u, 3 * 370);
        assert_eq!(rd(&u, IIR) & 0xf, 4);
    }

    #[test]
    fn loopback_receives_what_is_sent_and_the_scratch_register_holds() {
        let (u, port) = wired();
        configure(&u);
        wr(&u, SCR, 0x5a);
        assert_eq!(rd(&u, SCR), 0x5a);
        wr(&u, MCR, u32::from(MCR_LOOP));
        port.feed(b"h");
        wr(&u, RBR, u32::from(b'L'));
        tick(&u, 370);
        assert!(port.drain().is_empty());
        assert_eq!(
            rd(&u, RBR),
            u32::from(b'L'),
            "and the host was not listened to"
        );
        assert_eq!(rd(&u, LSR) & 1, 0);
    }

    #[test]
    fn dma_requests_follow_the_fifos() {
        let (u, port) = wired();
        let tx = probe(&u, TX_REQ_PIN);
        let rx = probe(&u, RX_REQ_PIN);
        configure(&u);
        assert_eq!(tx.level.load(Ordering::Relaxed), 1);
        assert_eq!(rx.level.load(Ordering::Relaxed), 0);
        for b in 0..10u32 {
            wr(&u, RBR, b);
        }
        assert_eq!(
            tx.level.load(Ordering::Relaxed),
            0,
            "nine queued, above half"
        );
        port.feed(b"r");
        tick(&u, 370);
        assert_eq!(rx.level.load(Ordering::Relaxed), 1);
        assert_eq!(tx.level.load(Ordering::Relaxed), 1, "eight queued");
        rd(&u, RBR);
        assert_eq!(rx.level.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn a_debug_read_pops_nothing_and_a_debug_write_is_refused() {
        let (u, port) = wired();
        configure(&u);
        port.feed(b"k");
        tick(&u, 370);
        let mut b = [0u8; 4];
        u.shared.read(RBR, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(b[0], b'k');
        u.shared.read(IIR, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(rd(&u, RFL), 1, "still there");
        assert!(u.shared.write(RBR, &[1, 0, 0, 0], MemAttrs::DEBUG).is_err());
        assert!(
            u.shared
                .read(RBR, &mut [0u8; 1], MemAttrs::DEFAULT)
                .is_err()
        );
    }

    #[test]
    fn a_snapshot_round_trips_with_a_frame_on_the_wire() {
        let (saved, port) = wired();
        configure(&saved);
        wr(&saved, TCR, 0x1f);
        wr(&saved, HTX, 0);
        for b in b"abc" {
            wr(&saved, RBR, u32::from(*b));
        }
        port.feed(b"q");
        tick(&saved, 100);
        let (restored, other) = wired();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.shared.line.lock().clone();
        assert_eq!(before, *restored.shared.line.lock());
        assert_eq!(saved.shared.chip.levels(), restored.shared.chip.levels());
        for offset in (0..0x100).step_by(4).filter(|o| *o != RBR && *o != IIR) {
            let mut a = [0u8; 4];
            let mut b = [0u8; 4];
            saved.shared.read(offset, &mut a, MemAttrs::DEBUG).unwrap();
            restored
                .shared
                .read(offset, &mut b, MemAttrs::DEBUG)
                .unwrap();
            assert_eq!(a, b, "register {offset:#x}");
        }
        tick(&restored, 270);
        assert_eq!(other.drain(), b"a", "the frame finishes where it was");
    }

    #[test]
    fn the_component_registers_identify_a_designware_uart() {
        let (u, _port) = wired();
        assert_eq!(rd(&u, CTR), CTR_VALUE);
        assert_eq!(rd(&u, IIR) & 0xf, 1);
        assert!(Uart::new(&Props::new().with("prot", "x")).is_err());
    }
