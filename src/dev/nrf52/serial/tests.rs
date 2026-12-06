    use alloc::vec;

    use super::*;
    use crate::bus::spi::buses as spi_buses;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{AddressSpace, MemAttrs, RequesterId};
    use crate::dev::nrf52::ecb::tests::ram_space;
    use crate::dev::nrf52::periph::run_for;
    use crate::host::chardev::CharPort;

    const BUF: u32 = 0x2000_0100;

    fn block(
        hosts: &Arc<HostObjects>,
        kind: &str,
        extra: &[(&str, &str)],
    ) -> (Block<Serial>, Arc<AddressSpace>) {
        let mut p = Props::new().with("kind", kind).with_hosts(Arc::clone(hosts));
        for (k, v) in extra {
            p.insert(*k, *v);
        }
        let b = build(&p).unwrap();
        let space = ram_space();
        b.attach_bus(&space, RequesterId(7));
        (b, space)
    }

    fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
        space.write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, n: usize) -> Vec<u8> {
        let mut v = vec![0u8; n];
        space.read_bytes(u64::from(at), &mut v, MemAttrs::DEFAULT).unwrap();
        v
    }

    fn char_ticks(u: &Block<Serial>) -> u64 {
        u.peripheral().state.lock().char_ticks()
    }

    #[test]
    fn uarte_times_its_bytes_and_restarts_through_the_shortcut() {
        let hosts = Arc::new(HostObjects::new());
        let (u, space) = block(&hosts, "uart", &[("port", "u")]);
        let port: Arc<CharPort> = ports::open(&hosts, "u").unwrap();
        u.poke(ENABLE, UARTE);
        let ticks = char_ticks(&u);
        assert_eq!(ticks, (10u64 << 32).div_ceil(0x0400_0000), "250 kbaud");
        put(&space, BUF, b"hey");
        u.poke(TXD_PTR, BUF);
        u.poke(TXD_MAXCNT, 3);
        u.poke(STARTTX, 1);
        assert_eq!(u.peek(TXSTARTED), 1);
        run_for(&u, 2 * ticks);
        assert_eq!(port.drain(), b"he");
        assert_eq!(u.peek(ENDTX), 0);
        run_for(&u, ticks);
        assert_eq!(port.drain(), b"y");
        assert_eq!(u.peek(ENDTX), 1);
        assert_eq!(u.peek(TXD_AMOUNT), 3);

        // Two-byte buffers with ENDRX_STARTRX: the second buffer is armed
        // before the first fills, as a double-buffering driver does it.
        u.poke(0x200, 1 << 5);
        u.poke(RXD_PTR, BUF);
        u.poke(RXD_MAXCNT, 2);
        u.poke(STARTRX, 1);
        u.poke(RXD_PTR, BUF + 0x10);
        port.feed(b"abcd");
        run_for(&u, 5 * ticks);
        assert_eq!(get(&space, BUF, 2), b"ab");
        assert_eq!(get(&space, BUF + 0x10, 2), b"cd");
        assert_eq!(u.peek(ENDRX), 1);
        u.poke(STOPRX, 1);
        assert_eq!(u.peek(RXTO), 1);
        let (b, _) = block(&hosts, "uart", &[("port", "u")]);
        periph::round_trip(&u, &b);
    }

    #[test]
    fn the_legacy_uart_has_a_fifo_a_debugger_does_not_drain() {
        let hosts = Arc::new(HostObjects::new());
        let (u, _space) = block(&hosts, "uart", &[("port", "u")]);
        let port: Arc<CharPort> = ports::open(&hosts, "u").unwrap();
        u.poke(ENABLE, UART);
        u.poke(STARTRX, 1);
        u.poke(STARTTX, 1);
        port.feed(b"xy");
        let ticks = char_ticks(&u);
        run_for(&u, 2 * ticks);
        assert_eq!(u.peek(RXDRDY), 1);
        assert_eq!(u.debug_peek(RXD), u32::from(b'x'));
        assert_eq!(u.peek(RXD), u32::from(b'x'));
        assert_eq!(u.peek(RXD), u32::from(b'y'));
        u.poke(TXD, u32::from(b'!'));
        run_for(&u, ticks);
        assert_eq!(port.drain(), b"!");
        assert_eq!(u.peek(TXDRDY), 1);
    }

    /// An SPI slave that answers each byte with its complement.
    #[derive(Debug)]
    struct Not(Mutex<Vec<u8>>);

    impl SpiSlave for Not {
        fn format(&self) -> Format {
            Format::DEFAULT
        }
        fn select(&self, _selected: bool) {}
        fn transfer(&self, mosi: u32) -> u32 {
            self.0.lock().push(mosi as u8);
            !mosi & 0xff
        }
    }

    #[test]
    fn spim_exchanges_both_buffers_and_pads_with_orc() {
        let hosts = Arc::new(HostObjects::new());
        let (s, space) = block(&hosts, "spi-twi", &[("spi", "bus")]);
        let slave = Arc::new(Not(Mutex::new(Vec::new())));
        spi_buses::open(&hosts, "bus")
            .unwrap()
            .attach(ChipSelect(0), Arc::clone(&slave) as Arc<dyn SpiSlave>)
            .unwrap();
        s.poke(ENABLE, SPIM);
        put(&space, BUF, &[1, 2]);
        s.poke(TXD_PTR, BUF);
        s.poke(TXD_MAXCNT, 2);
        s.poke(RXD_PTR, BUF + 0x10);
        s.poke(RXD_MAXCNT, 3);
        s.poke(ORC, 0x55);
        s.poke(START, 1);
        assert_eq!(s.peek(END), 1);
        let sent = slave.0.lock().clone();
        assert_eq!(sent, [1, 2, 0x55]);
        assert_eq!(get(&space, BUF + 0x10, 3), [0xfe, 0xfd, 0xaa]);
        assert_eq!((s.peek(TXD_AMOUNT), s.peek(RXD_AMOUNT)), (2, 3));
    }

    #[test]
    fn spis_answers_only_with_the_semaphore() {
        let hosts = Arc::new(HostObjects::new());
        let (s, space) = block(&hosts, "spi", &[("spis", "bus")]);
        let bus = spi_buses::open(&hosts, "bus").unwrap();
        s.poke(ENABLE, SPIS);
        s.poke(DEF, 0x0d);
        s.poke(ORC, 0x0e);
        put(&space, BUF, &[0xa0, 0xa1]);
        s.poke(TXD_PTR, BUF);
        s.poke(TXD_MAXCNT, 2);
        s.poke(RXD_PTR, BUF + 0x10);
        s.poke(RXD_MAXCNT, 4);
        let exchange = |out: &[u8]| -> Vec<u8> {
            bus.select(Some(ChipSelect(0)));
            let v = out.iter().map(|b| bus.transfer(u32::from(*b)) as u8).collect();
            bus.select(None);
            v
        };
        assert_eq!(exchange(&[1, 2]), [0x0d, 0x0d], "the CPU holds the semaphore");
        s.poke(RELEASE, 1);
        assert_eq!(s.peek(SEMSTAT), 2);
        s.poke(0x200, 1 << 2); // END_ACQUIRE
        assert_eq!(exchange(&[1, 2, 3]), [0xa0, 0xa1, 0x0e]);
        assert_eq!(s.peek(SPIS_END), 1);
        assert_eq!(s.peek(ACQUIRED), 1);
        assert_eq!(s.peek(SEMSTAT), 1);
        assert_eq!(s.peek(SPIS_STATUS), 1, "OVERREAD");
        assert_eq!(s.peek(RXD_AMOUNT), 3);
        assert_eq!(get(&space, BUF + 0x10, 3), [1, 2, 3]);
    }

    /// A four-byte register file at I2C address 0x50: the first byte written
    /// is the register pointer.
    #[derive(Debug)]
    struct Regfile(Mutex<(u8, bool, [u8; 4])>);

    impl crate::bus::i2c::I2cSlave for Regfile {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            if address == Address::Seven(0x50) { Ack::Ack } else { Ack::Nack }
        }
        fn write(&self, byte: u8) -> Ack {
            let mut s = self.0.lock();
            if s.1 {
                let i = (s.0 & 3) as usize;
                s.2[i] = byte;
                s.0 += 1;
            } else {
                s.0 = byte;
                s.1 = true;
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let mut s = self.0.lock();
            let v = s.2[(s.0 & 3) as usize];
            s.0 += 1;
            v
        }
        fn stop(&self) {
            self.0.lock().1 = false;
        }
    }

    #[test]
    fn twim_writes_then_reads_through_the_shortcuts_and_reports_a_nack() {
        let hosts = Arc::new(HostObjects::new());
        let (t, space) = block(&hosts, "spi-twi", &[("i2c", "bus")]);
        let slave = Arc::new(Regfile(Mutex::new((0, false, [9, 8, 7, 6]))));
        i2c::buses::open(&hosts, "bus")
            .unwrap()
            .attach(Arc::clone(&slave) as Arc<dyn crate::bus::i2c::I2cSlave>)
            .unwrap();
        t.poke(ENABLE, TWIM);
        t.poke(ADDRESS, 0x50);
        put(&space, BUF, &[1]);
        t.poke(TXD_PTR, BUF);
        t.poke(TXD_MAXCNT, 1);
        t.poke(RXD_PTR, BUF + 0x10);
        t.poke(RXD_MAXCNT, 2);
        t.poke(0x200, 1 << 7 | 1 << 12); // LASTTX_STARTRX, LASTRX_STOP
        t.poke(STARTTX, 1);
        assert_eq!(t.peek(STOPPED), 1);
        assert_eq!(get(&space, BUF + 0x10, 2), [8, 7]);
        assert_eq!(t.peek(ERROR), 0);
        t.poke(STOPPED, 0);
        t.poke(0x200, 0);
        t.poke(ADDRESS, 0x51);
        t.poke(STARTTX, 1);
        assert_eq!(t.peek(ERROR), 1);
        assert_eq!(t.peek(TWIM_ERRORSRC), 2, "ANACK");
        t.poke(STOP, 1);
        assert_eq!(t.peek(STOPPED), 1);
        // The shortcut bits belong to the enabled peripheral.
        t.poke(ENABLE, SPIM);
        t.poke(0x200, 1 << 7);
        assert_eq!(t.peek(0x200), 0);
    }
