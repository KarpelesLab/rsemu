    use super::*;
    use crate::core::hosts::HostObjects;
    use crate::host::chardev::CharPort;

    fn usart() -> (Block<Sercom>, Arc<CharPort>) {
        let hosts = Arc::new(HostObjects::new());
        let props = Props::new().with("port", "u").with_hosts(Arc::clone(&hosts));
        let block = build(&props).unwrap();
        let port: Arc<CharPort> = ports::open(&hosts, "u").unwrap();
        (block, port)
    }

    /// USART on its internal clock, 8N1, TX and RX, BAUD for 16 ticks a bit
    /// (`65536 - 65536/16·16`): arithmetic, BAUD = 0 is f/16.
    fn usart_up(b: &Block<Sercom>) {
        b.poke(0x00, MODE_USART_INT << 2 | 1 << 30);
        b.poke(0x04, TXEN | RXEN);
        b.poke_n(0x0c, 2, 0);
        b.poke(0x00, MODE_USART_INT << 2 | 1 << 30 | ENABLE);
    }

    #[test]
    fn a_usart_character_leaves_after_its_character_time() {
        let (b, port) = usart();
        usart_up(&b);
        let char_ticks = 10 * 16;
        assert_eq!(b.peek_n(0x18, 1) & DRE, DRE);
        b.poke_n(0x28, 1, u32::from(b'h'));
        b.poke_n(0x28, 1, u32::from(b'i'));
        assert_eq!(b.peek_n(0x18, 1) & DRE, 0, "shift register and DATA full");
        periph::run_for(&b, char_ticks - 1);
        assert_eq!(port.drain(), b"");
        periph::run_for(&b, 1);
        assert_eq!(port.drain(), b"h");
        assert_eq!(b.peek_n(0x18, 1) & (DRE | TXC), DRE);
        periph::run_for(&b, char_ticks);
        assert_eq!(port.drain(), b"i");
        assert_eq!(b.peek_n(0x18, 1) & TXC, TXC);
        b.poke_n(0x18, 1, TXC);
        assert_eq!(b.peek_n(0x18, 1) & TXC, 0);
    }

    #[test]
    fn a_usart_receives_a_character_a_character_time_and_a_debug_read_leaves_it() {
        let (b, port) = usart();
        usart_up(&b);
        b.poke_n(0x16, 1, RXC);
        port.feed(b"abc");
        periph::run_for(&b, 160);
        assert_eq!(b.irq(), 1 << 2);
        periph::run_for(&b, 160);
        periph::run_for(&b, 160);
        assert_eq!(b.debug_peek_n(0x28, 1), u32::from(b'a'));
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'a'));
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'b'));
        assert_eq!(b.irq(), 0, "c waited in the port while the buffer was full");
        periph::run_for(&b, 160);
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'c'));
    }

    #[test]
    fn baud_sets_the_character_time() {
        let mut s = State::fresh(0);
        s.ctrla = MODE_USART_INT << 2;
        // 48 MHz, 115200 baud: BAUD = 65536 × (1 − 16 × 115200 / 48e6) = 63019.
        s.baud = 63019;
        // 10 bits at 115200 baud is 4166.7 ticks of 48 MHz; the register's
        // rounding makes it 4166.
        assert_eq!(s.char_ticks(), 4166);
        // Fractional, 16 samples: BAUD 26 + 1/8 → 48e6 / (16 × 26.125).
        s.ctrla |= 1 << 13;
        s.baud = 26 | 1 << 13;
        assert_eq!(s.char_ticks(), 10 * 16 * 209 / 8);
    }

    #[derive(Debug, Default)]
    struct Echo {
        last: Mutex<u8>,
        selects: Mutex<u32>,
    }

    impl crate::bus::spi::SpiSlave for Echo {
        fn format(&self) -> crate::bus::spi::Format {
            crate::bus::spi::Format::DEFAULT
        }

        fn select(&self, selected: bool) {
            if selected {
                *self.selects.lock() += 1;
            }
        }

        fn transfer(&self, word: u32) -> u32 {
            let mut last = self.last.lock();
            let out = u32::from(*last);
            *last = word as u8;
            out
        }
    }

    #[test]
    fn the_spi_master_exchanges_a_byte_per_write() {
        let hosts = Arc::new(HostObjects::new());
        let bus = spi::buses::open(&hosts, "s").unwrap();
        let echo = Arc::new(Echo::default());
        bus.attach(ChipSelect(1), Arc::clone(&echo) as Arc<dyn crate::bus::spi::SpiSlave>)
            .unwrap();
        let props = Props::new()
            .with("spi", "s")
            .with("cs", 1u64)
            .with_hosts(Arc::clone(&hosts));
        let b = build(&props).unwrap();
        b.poke(0x00, MODE_SPI_MASTER << 2);
        b.poke(0x04, RXEN);
        b.poke(0x00, MODE_SPI_MASTER << 2 | ENABLE);
        b.poke_n(0x28, 1, 0x5a);
        assert_eq!(b.peek_n(0x18, 1) & (DRE | TXC | RXC), DRE | TXC | RXC);
        assert_eq!(b.peek_n(0x28, 1), 0);
        b.poke_n(0x28, 1, 0xa5);
        assert_eq!(b.peek_n(0x28, 1), 0x5a, "the echo of the first byte");
        assert_eq!(*echo.selects.lock(), 2, "one selection a character with ss unwired");
        // Wired ss: the bus follows it.
        b.shared().run(|p, ctx| p.set_input(ctx, 0, Level::Low));
        b.poke_n(0x28, 1, 1);
        b.poke_n(0x28, 1, 2);
        assert_eq!(*echo.selects.lock(), 3);
    }

    /// A four-byte register file: the first byte written is the pointer.
    #[derive(Debug, Default)]
    struct Regs {
        /// The pointer, the bytes, and whether the next write is a pointer.
        inner: Mutex<(u8, [u8; 4], bool)>,
    }

    impl crate::bus::i2c::I2cSlave for Regs {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            self.inner.lock().2 = true;
            if address == Address::Seven(0x60) { Ack::Ack } else { Ack::Nack }
        }

        fn write(&self, byte: u8) -> Ack {
            let mut r = self.inner.lock();
            if r.2 {
                r.0 = byte;
                r.2 = false;
            } else {
                let at = usize::from(r.0 & 3);
                r.1[at] = byte;
                r.0 = r.0.wrapping_add(1);
            }
            Ack::Ack
        }

        fn stop(&self) {}

        fn read(&self) -> u8 {
            let mut r = self.inner.lock();
            let b = r.1[usize::from(r.0 & 3)];
            r.0 = r.0.wrapping_add(1);
            b
        }
    }

    #[test]
    fn the_i2c_master_writes_and_reads_a_register_file() {
        let hosts = Arc::new(HostObjects::new());
        let bus = i2c::buses::open(&hosts, "i").unwrap();
        bus.attach(Arc::new(Regs::default()) as Arc<dyn crate::bus::i2c::I2cSlave>)
            .unwrap();
        let props = Props::new().with("i2c", "i").with_hosts(Arc::clone(&hosts));
        let b = build(&props).unwrap();
        b.poke(0x00, MODE_I2C_MASTER << 2);
        b.poke(0x04, SMEN);
        b.poke(0x00, MODE_I2C_MASTER << 2 | ENABLE);
        b.poke_n(0x1a, 2, BUSSTATE_IDLE << 4);
        // Write 0x11, 0x22 at register 1.
        b.poke(0x24, 0x60 << 1);
        assert_eq!(b.peek_n(0x18, 1), MB);
        assert_eq!(b.peek_n(0x1a, 2) & RXNACK, 0);
        assert_eq!(b.peek_n(0x1a, 2) >> 4 & 3, BUSSTATE_OWNER);
        for byte in [1u32, 0x11, 0x22] {
            b.poke_n(0x28, 1, byte);
            assert_eq!(b.peek_n(0x18, 1), MB);
        }
        b.poke(0x04, SMEN | 3 << 16);
        assert_eq!(b.peek_n(0x1a, 2) >> 4 & 3, BUSSTATE_IDLE);
        // Set the pointer back to 1 and read two bytes in smart mode.
        b.poke(0x24, 0x60 << 1);
        b.poke_n(0x28, 1, 1);
        b.poke(0x24, 0x60 << 1 | 1);
        assert_eq!(b.peek_n(0x18, 1), SB);
        assert_eq!(b.peek_n(0x28, 1), 0x11);
        // Smart mode clocks the next byte in: SB comes nine SCL periods
        // later (BAUD 0: 10 cycles each), so a driver that writes SB to clear
        // the flag it served does not clear the next byte's.
        b.poke_n(0x18, 1, SB);
        assert_eq!(b.peek_n(0x18, 1), 0, "not yet");
        periph::run_for(&b, 89);
        assert_eq!(b.peek_n(0x18, 1), 0, "one cycle short");
        periph::run_for(&b, 1);
        assert_eq!(b.peek_n(0x18, 1), SB, "smart mode read the next byte");
        b.poke(0x04, SMEN | ACKACT | 3 << 16);
        assert_eq!(b.peek_n(0x28, 1), 0x22);
        // Nobody at 0x10.
        b.poke(0x24, 0x10 << 1);
        assert_eq!(b.peek_n(0x18, 1), MB);
        assert_eq!(b.peek_n(0x1a, 2) & RXNACK, RXNACK);
    }

    #[test]
    fn interrupt_lines_follow_the_flag_bits() {
        let (b, _port) = usart();
        usart_up(&b);
        b.poke_n(0x16, 1, DRE | 1 << 7);
        assert_eq!(b.irq(), 1, "DRE on irq0");
        b.poke_n(0x14, 1, DRE);
        assert_eq!(b.irq(), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, port) = usart();
        usart_up(&a);
        port.feed(b"z");
        a.poke_n(0x28, 1, u32::from(b'q'));
        periph::run_for(&a, 100);
        let (b, _) = usart();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x18, 1), a.peek_n(0x18, 1));
    }
