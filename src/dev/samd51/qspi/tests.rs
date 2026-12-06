    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::core::device::Device;
    use crate::core::hosts::HostObjects;

    /// A slave that records every byte and select, and answers a counter.
    #[derive(Debug, Default)]
    struct Log {
        log: Mutex<Vec<(char, u32, u8)>>,
        next: Mutex<u8>,
    }

    impl SpiSlave for Log {
        fn format(&self) -> Format {
            Format::DEFAULT
        }
        fn select(&self, on: bool) {
            self.log.lock().push((if on { 'S' } else { 'D' }, 0, 0));
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.transfer_wide(mosi, Lines::SINGLE)
        }
        fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
            self.log.lock().push(('T', mosi, lines.count()));
            let mut n = self.next.lock();
            *n = n.wrapping_add(1);
            u32::from(*n)
        }
    }

    fn rig() -> (Block<Qspi>, Arc<Log>) {
        let hosts = Arc::new(HostObjects::new());
        let bus = spi::buses::open(&hosts, "q").unwrap();
        let log = Arc::new(Log::default());
        bus.attach(ChipSelect(0), Arc::clone(&log) as Arc<dyn SpiSlave>)
            .unwrap();
        let q = build(&Props::new().with_hosts(hosts).with("spi", "q")).unwrap();
        (q, log)
    }

    fn mem_read(q: &Block<Qspi>, addr: u32, len: usize) -> u32 {
        let r = q.region("mem").unwrap();
        let mut b = [0u8; 4];
        periph::io_of(&r)
            .read(u64::from(addr), &mut b[..len], crate::core::space::MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn an_instruction_without_data_is_sent_on_the_instrframe_write() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY);
        q.poke(0x00, ENABLE);
        q.poke(0x34, 0x06); // WREN
        q.poke(0x38, INSTREN);
        assert_eq!(
            *log.log.lock(),
            [('S', 0, 0), ('T', 6, 1), ('D', 0, 0)]
        );
        assert_eq!(q.peek(0x1c) & (INSTREND | CSRISE), INSTREND | CSRISE);
        assert_eq!(q.peek(0x20), ST_ENABLE | ST_CSSTATUS);
    }

    #[test]
    fn a_quad_read_memory_frame_follows_the_window() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY);
        q.poke(0x00, ENABLE);
        // EBh: WIDTH 4, address and an 8-bit option code on four lines, four
        // dummy cycles, READMEMORY.
        q.poke(0x34, 0xa0 << 16 | 0xeb);
        q.poke(0x38, 4 | INSTREN | ADDREN | OPTCODEEN | DATAEN | 3 << 8 | 1 << 12 | 4 << 16);
        assert!(log.log.lock().is_empty(), "nothing until the first access");
        let v = mem_read(&q, 0x12_3456, 2);
        let l = log.log.lock().clone();
        assert_eq!(l[0], ('S', 0, 0));
        assert_eq!(l[1], ('T', 0xeb, 1));
        assert_eq!(&l[2..5], [('T', 0x12, 4), ('T', 0x34, 4), ('T', 0x56, 4)]);
        assert_eq!(&l[5..8], [('T', 0xa0, 4), ('T', 0xff, 4), ('T', 0xff, 4)]);
        assert_eq!(l.len(), 10);
        assert_eq!(v, 0x0908, "the data bytes (the eighth and ninth), little-endian");
        // The next address continues the frame; another starts a new one.
        mem_read(&q, 0x12_3458, 1);
        assert_eq!(log.log.lock().len(), 11);
        mem_read(&q, 0x100, 1);
        let l = log.log.lock().clone();
        assert_eq!(l[11], ('D', 0, 0));
        assert_eq!(l[12], ('S', 0, 0));
        assert_eq!(q.peek(0x1c) & CSRISE, CSRISE);
        q.poke(0x00, ENABLE | LASTXFER);
        assert_eq!(log.log.lock().last(), Some(&('D', 0, 0)));
        assert_eq!(q.peek(0x1c) & INSTREND, INSTREND);
    }

    #[test]
    fn spi_mode_keeps_the_chip_select_for_a_reload_in_time() {
        let (q, log) = rig();
        q.poke(0x08, 1 << 8); // two ticks a bit: sixteen a byte, plus one
        q.poke(0x00, ENABLE);
        assert_eq!(q.peek(0x1c) & DRE, DRE);
        q.poke(0x10, 0x9f);
        assert_eq!(q.peek(0x1c) & (DRE | TXC | RXC), DRE);
        q.poke(0x10, 0x00); // reloaded while the first shifts
        periph::run_for(&q, 17);
        assert_eq!(q.peek(0x0c), 1);
        periph::run_for(&q, 16);
        assert_eq!(q.peek(0x1c) & TXC, TXC);
        let l = log.log.lock().clone();
        assert_eq!(
            l,
            [('S', 0, 0), ('T', 0x9f, 1), ('T', 0, 1), ('D', 0, 0)],
            "one selection for both words, raised when nothing was reloaded"
        );
    }

    #[test]
    fn lastxfer_mode_holds_the_chip_select_until_told() {
        let (q, log) = rig();
        q.poke(0x04, 1 << 4);
        q.poke(0x00, ENABLE);
        q.poke(0x10, 1);
        periph::run_for(&q, 100);
        assert_eq!(q.peek(0x20) & ST_CSSTATUS, 0, "still asserted");
        q.poke(0x00, ENABLE | LASTXFER);
        assert_eq!(q.peek(0x20) & ST_CSSTATUS, ST_CSSTATUS);
        assert_eq!(log.log.lock().last(), Some(&('D', 0, 0)));
    }

    #[test]
    fn an_unread_word_is_an_overrun() {
        let (q, _log) = rig();
        q.poke(0x00, ENABLE);
        q.poke(0x10, 1);
        periph::run_for(&q, 100);
        q.poke(0x10, 2);
        periph::run_for(&q, 100);
        assert_eq!(q.peek(0x1c) & ERROR, ERROR);
    }

    #[test]
    fn a_debug_read_of_rxdata_clocks_nothing() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY | SMEMREG);
        q.poke(0x00, ENABLE);
        q.poke(0x34, 0x9f);
        q.poke(0x38, INSTREN | DATAEN);
        let n = log.log.lock().len();
        assert_eq!(q.debug_peek_n(0x0c, 4), 2, "the byte after the instruction");
        assert_eq!(log.log.lock().len(), n);
        assert_eq!(q.peek(0x1c) & RXC, RXC, "a debugger leaves RXC");
        assert_eq!(q.peek(0x0c), 2);
        assert_eq!(log.log.lock().len(), n + 1, "a read clocks the next byte");
        assert_eq!(q.peek(0x0c), 3);
    }

    #[test]
    fn scrambled_writes_read_back_and_differ_on_the_wire() {
        let (q, log) = rig();
        q.poke(0x04, MODE_MEMORY);
        q.poke(0x00, ENABLE);
        q.poke(0x44, 0x1234_5678);
        q.poke(0x40, 1);
        q.poke(0x34, 0x02);
        q.poke(0x38, INSTREN | ADDREN | DATAEN | 3 << 12);
        let r = q.region("mem").unwrap();
        periph::region_poke(&r, 0x40, 0);
        let l = log.log.lock().clone();
        let wire: Vec<u8> = l[5..9].iter().map(|e| e.1 as u8).collect();
        let s = q.peripheral().state.lock().clone();
        let ks: Vec<u8> = (0..4).map(|i| q.peripheral().keystream(&s, 0x40 + i)).collect();
        assert_eq!(wire, ks, "zero data goes out as the keystream");
        assert_ne!(wire, [0; 4]);
    }

    #[test]
    fn the_dma_requests_follow_dre_and_rxc() {
        let (q, _log) = rig();
        let dma = || q.peripheral().state.lock().dma();
        assert_eq!(dma(), (false, false), "disabled");
        q.poke(0x00, ENABLE);
        assert_eq!(dma(), (false, true), "TXDATA empty");
        q.poke(0x10, 0x9f);
        q.poke(0x10, 0x00);
        assert_eq!(dma(), (false, false), "TXDATA full behind the shifter");
        periph::run_for(&q, 100);
        assert_eq!(dma(), (true, true), "a word in RXDATA, TXDATA empty again");
        let _ = q.peek(0x0c);
        assert_eq!(dma(), (false, true), "read");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, _l) = rig();
        a.poke(0x04, 1 << 4 | 0x0300);
        a.poke(0x08, 0x0002_0300);
        a.poke(0x00, ENABLE);
        a.poke(0x10, 0x55);
        a.poke(0x10, 0x66);
        a.poke(0x44, 7);
        a.poke(0x34, 0x00aa_00bb);
        let (b, _l2) = rig();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x34), 0x00aa_00bb);
        assert_eq!(b.peek(0x20) & ST_CSSTATUS, 0, "mid-transfer, selected");
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x20), ST_CSSTATUS);
    }
