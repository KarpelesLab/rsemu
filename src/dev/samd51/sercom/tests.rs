    use super::*;
    use crate::core::device::Device;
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

    /// A SERCOM on end `a` of the link `l`, and end `b`: the far end.
    fn on_link() -> (Block<Sercom>, Arc<LinkEnd>) {
        let hosts = Arc::new(HostObjects::new());
        let props = Props::new().with("link", "l").with_hosts(Arc::clone(&hosts));
        let block = build(&props).unwrap();
        let far = links::open(&hosts, "l").unwrap().end(Side::B);
        (block, far)
    }

    /// One 8N1 character at `usart_up`'s rate: ten bits of sixteen ticks.
    const CHAR: u64 = 160;

    /// Take what the far end has been sent.
    fn drain(far: &LinkEnd) -> Vec<u8> {
        let mut out = [0u8; 16];
        let n = far.read(&mut out);
        out[..n].to_vec()
    }

    #[test]
    fn on_a_link_each_character_lands_a_character_time_after_the_last() {
        let (b, far) = on_link();
        usart_up(&b);
        assert_eq!(far.write(b"abc"), 3);
        // The arrival hook published an event at the next tick.
        let start = b.current_tick();
        assert_eq!(b.next_event_tick(), Some(start + 1));
        let mut landed = Vec::new();
        while landed.len() < 3 {
            periph::run_for(&b, 1);
            if b.peek_n(0x18, 1) & RXC != 0 {
                landed.push((b.current_tick() - start, b.peek_n(0x28, 1) as u8));
            }
            assert!(b.current_tick() - start < 10 * CHAR, "{landed:?}");
        }
        assert_eq!(
            landed,
            [(CHAR, b'a'), (2 * CHAR, b'b'), (3 * CHAR, b'c')],
            "one character a character time, each at the end of its own frame"
        );
        assert_eq!(b.next_event_tick(), None, "the line is quiet");
    }

    #[test]
    fn on_a_link_a_written_character_reaches_the_far_end_after_its_character_time() {
        let (b, far) = on_link();
        usart_up(&b);
        b.poke_n(0x28, 1, u32::from(b'h'));
        b.poke_n(0x28, 1, u32::from(b'i'));
        periph::run_for(&b, CHAR - 1);
        assert_eq!(drain(&far), b"");
        periph::run_for(&b, 1);
        assert_eq!(drain(&far), b"h");
        assert_eq!(b.peek_n(0x18, 1) & (DRE | TXC), DRE);
        periph::run_for(&b, CHAR - 1);
        assert_eq!(drain(&far), b"");
        periph::run_for(&b, 1);
        assert_eq!(drain(&far), b"i");
        assert_eq!(b.peek_n(0x18, 1) & TXC, TXC);
    }

    #[test]
    fn on_a_link_a_character_nobody_reads_in_time_overflows_the_buffer() {
        let (b, far) = on_link();
        usart_up(&b);
        far.write(b"abcde");
        // a and b fill the buffer and c waits in the shift register; d's
        // start bit, as c's frame ends, is the overflow (§34.6.2, "Data
        // Reception").
        periph::run_for(&b, 3 * CHAR - 1);
        assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, 0, "nothing lost yet");
        periph::run_for(&b, 2);
        assert_eq!(b.peek_n(0x18, 1) & ERROR, ERROR);
        assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, BUFOVF);
        periph::run_for(&b, 3 * CHAR);
        for want in *b"abc" {
            assert_eq!(b.peek_n(0x18, 1) & RXC, RXC);
            assert_eq!(b.peek_n(0x28, 1), u32::from(want));
        }
        assert_eq!(b.peek_n(0x18, 1) & RXC, 0, "d and e were lost");
        // With the flags cleared, the line carries on.
        b.poke_n(0x1a, 2, BUFOVF);
        b.poke_n(0x18, 1, ERROR);
        far.write(b"f");
        periph::run_for(&b, CHAR + 1);
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'f'));
        assert_eq!(b.peek_n(0x18, 1) & ERROR, 0);
        assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, 0);
    }

    #[test]
    fn a_receiver_that_is_off_leaves_the_bytes_on_the_link() {
        let (b, far) = on_link();
        far.write(b"x");
        periph::run_for(&b, 4 * CHAR);
        assert_eq!(b.next_event_tick(), None, "nothing to receive it");
        usart_up(&b);
        assert_eq!(b.peek_n(0x18, 1) & RXC, 0);
        periph::run_for(&b, CHAR + 1);
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'x'));
    }

    #[test]
    fn a_snapshot_mid_frame_carries_the_frame_and_the_bytes_on_the_link() {
        let (a, far_a) = on_link();
        usart_up(&a);
        far_a.write(b"wxyz");
        a.poke_n(0x28, 1, u32::from(b'q'));
        periph::run_for(&a, CHAR / 2);
        let (b, far_b) = on_link();
        periph::round_trip(&a, &b);
        for (block, far) in [(&a, &far_a), (&b, &far_b)] {
            periph::run_for(block, 2 * CHAR);
            assert_eq!(drain(far), b"q");
            let got: Vec<u32> = (0..2).map(|_| block.peek_n(0x28, 1)).collect();
            assert_eq!(got, [u32::from(b'w'), u32::from(b'x')]);
            periph::run_for(block, 2 * CHAR);
            let got: Vec<u32> = (0..2).map(|_| block.peek_n(0x28, 1)).collect();
            assert_eq!(got, [u32::from(b'y'), u32::from(b'z')]);
            assert_eq!(block.peek_n(0x1a, 2) & BUFOVF, 0);
        }
    }

    /// `usart_up` with `CTRLA.TXPO` = 2: RTS on PAD2, CTS on PAD3.
    fn usart_up_with_handshaking(b: &Block<Sercom>) {
        let ctrla = MODE_USART_INT << 2 | 1 << 30 | TXPO_FLOW << 16;
        b.poke(0x00, ctrla);
        b.poke(0x04, TXEN | RXEN);
        b.poke_n(0x0c, 2, 0);
        b.poke(0x00, ctrla | ENABLE);
    }

    /// The level last driven on the `rts` output.
    fn rts(b: &Block<Sercom>) -> bool {
        b.peripheral().driven.lock().2
    }

    #[test]
    fn with_handshaking_a_burst_waits_on_the_link_for_a_slow_reader() {
        let (b, far) = on_link();
        usart_up_with_handshaking(&b);
        let burst: Vec<u8> = (0..51u8).map(|i| i.wrapping_mul(37) ^ 0x5a).collect();
        assert_eq!(far.write(&burst), burst.len());
        let mut got = Vec::new();
        // The firmware serves the receiver only every ten character times.
        for _ in 0..burst.len() {
            periph::run_for(&b, 10 * CHAR);
            assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, 0, "after {} bytes", got.len());
            assert_eq!(b.peek_n(0x18, 1) & ERROR, 0);
            while b.peek_n(0x18, 1) & RXC != 0 && got.len() < burst.len() {
                got.push(b.peek_n(0x28, 1) as u8);
                if got.len() % 3 == 0 {
                    break;
                }
            }
            if got.len() == burst.len() {
                break;
            }
        }
        assert_eq!(got, burst, "every byte, in order");
        periph::run_for(&b, 10 * CHAR);
        assert_eq!(b.peek_n(0x18, 1) & RXC, 0);
        assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, 0);
        assert_eq!(b.next_event_tick(), None, "the line is quiet");
    }

    #[test]
    fn with_handshaking_the_buffer_and_the_shift_register_hold_three_and_the_rest_wait() {
        let (b, far) = on_link();
        usart_up_with_handshaking(&b);
        far.write(b"abcde");
        periph::run_for(&b, 10 * CHAR);
        assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, 0);
        assert_eq!(b.next_event_tick(), None, "d waits on the link");
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'a'));
        // c moved into the buffer, so d starts its frame at the next tick.
        let at = b.current_tick();
        assert_eq!(b.next_event_tick(), Some(at + 1));
        periph::run_for(&b, CHAR + 1);
        assert_eq!(b.next_event_tick(), None, "e waits behind d");
        // Each read makes room: d moves up out of the shift register.
        let rest: Vec<u32> = (0..3).map(|_| b.peek_n(0x28, 1)).collect();
        assert_eq!(rest, [u32::from(b'b'), u32::from(b'c'), u32::from(b'd')]);
        periph::run_for(&b, CHAR + 2);
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'e'));
        assert_eq!(b.peek_n(0x1a, 2) & BUFOVF, 0);
    }

    #[test]
    fn rts_is_high_while_the_receiver_is_off_or_the_buffer_full() {
        let (b, far) = on_link();
        assert!(!rts(&b), "low with handshaking off");
        let ctrla = MODE_USART_INT << 2 | 1 << 30 | TXPO_FLOW << 16;
        b.poke(0x00, ctrla);
        b.poke(0x04, TXEN);
        b.poke(0x00, ctrla | ENABLE);
        assert!(rts(&b), "high with the receiver disabled");
        b.poke(0x04, TXEN | RXEN);
        assert!(!rts(&b), "low with room to receive");
        far.write(b"ab");
        periph::run_for(&b, CHAR + 1);
        assert!(!rts(&b), "one character leaves room for another");
        periph::run_for(&b, CHAR);
        assert!(rts(&b), "high with the buffer full");
        // A debugger's read takes nothing.
        assert_eq!(b.debug_peek_n(0x28, 1), u32::from(b'a'));
        assert!(rts(&b), "a debug read leaves the buffer full");
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'a'));
        assert!(!rts(&b), "a read makes room");
        b.poke(0x04, TXEN);
        assert!(rts(&b), "high again with the receiver off");
    }

    #[test]
    fn without_handshaking_rts_stays_low() {
        let (b, far) = on_link();
        usart_up(&b);
        far.write(b"ab");
        periph::run_for(&b, 3 * CHAR);
        assert_eq!(b.peek_n(0x18, 1) & RXC, RXC);
        assert!(!rts(&b));
    }

    #[test]
    fn a_snapshot_with_a_burst_held_on_the_link_round_trips() {
        let (a, far_a) = on_link();
        usart_up_with_handshaking(&a);
        far_a.write(b"abcdef");
        periph::run_for(&a, 5 * CHAR);
        let (b, far_b) = on_link();
        periph::round_trip(&a, &b);
        for (block, _far) in [(&a, &far_a), (&b, &far_b)] {
            // RTS is derived from the state, which a load restores.
            assert!(block.peripheral().state.lock().rts());
            assert_eq!(block.next_event_tick(), None, "d waits on the link");
            let mut got = Vec::new();
            for _ in 0..6 {
                got.push(block.peek_n(0x28, 1) as u8);
                periph::run_for(block, 2 * CHAR);
            }
            assert_eq!(got, b"abcdef");
            assert_eq!(block.peek_n(0x1a, 2) & BUFOVF, 0);
        }
    }

    #[test]
    fn a_v2_snapshot_upgrades_to_v3() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

        let (saved, port) = usart();
        usart_up(&saved);
        port.feed(b"z");
        saved.poke_n(0x28, 1, u32::from(b'q'));
        periph::run_for(&saved, 100);
        let mut shape = MachineShape::new();
        shape.add_device("sercom", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape.clone());
        {
            let mut chunk = w.chunk("sercom", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let v3 = w.to_vec().unwrap();
        let reader = StateReader::new(&v3).unwrap();
        let (_, _, body) = reader.load_raw("sercom").unwrap();
        // v3's tail: two u32s, a u64, and an empty byte string on a port.
        let mut empty = Vec::new();
        empty.write_bytes(&[]).unwrap();
        let cut = 4 + 8 + 4 + empty.len();
        let mut w = StateWriter::new(shape);
        w.raw_chunk("sercom", CLASS_NAME, 2, &body[..body.len() - cut])
            .unwrap();
        let old = w.to_vec().unwrap();
        let mut steps = Migrations::new();
        migrations(&mut steps).unwrap();
        let reader = StateReader::new(&old).unwrap();
        let chunk = reader
            .load("sercom", CLASS_NAME, STATE_VERSION, &steps)
            .unwrap();
        assert!(chunk.migrated());
        let (restored, _) = usart();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        let want = saved.peripheral().state.lock().clone();
        let got = restored.peripheral().state.lock().clone();
        assert_eq!(got, want);
    }

    #[test]
    fn port_and_link_together_are_refused() {
        let hosts = Arc::new(HostObjects::new());
        let props = Props::new()
            .with("port", "u")
            .with("link", "l")
            .with_hosts(Arc::clone(&hosts));
        let err = build(&props).unwrap_err();
        assert!(err.to_string().contains("`port` and `link`"), "{err}");
        let props = Props::new()
            .with("link", "l")
            .with("side", "c")
            .with_hosts(hosts);
        assert!(build(&props).is_err());
    }
