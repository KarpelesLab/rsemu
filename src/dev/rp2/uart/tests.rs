    use super::*;
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink};
    use crate::host::chardev::CharPort;
    use alloc::string::ToString;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    const UARTDR: u64 = 0x000;
    const UARTFR: u64 = 0x018;
    const UARTIBRD: u64 = 0x024;
    const UARTFBRD: u64 = 0x028;
    const UARTLCR_H: u64 = 0x02c;
    const UARTCR: u64 = 0x030;
    const UARTIFLS: u64 = 0x034;
    const UARTIMSC: u64 = 0x038;
    const UARTRIS: u64 = 0x03c;
    const UARTMIS: u64 = 0x040;
    const UARTICR: u64 = 0x044;
    const UARTDMACR: u64 = 0x048;

    const FR_RXFE: u32 = 1 << 4;
    const FR_TXFF: u32 = 1 << 5;
    const FR_BUSY: u32 = 1 << 3;
    const FR_TXFE: u32 = 1 << 7;

    fn wired() -> (Uart, Arc<CharPort>) {
        let port = Arc::new(CharPort::new());
        let uart =
            Uart::with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "test".to_string()).unwrap();
        (uart, port)
    }

    fn ops(u: &Uart) -> Arc<dyn MemOps> {
        match u.region.kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            _ => unreachable!("built by Region::io"),
        }
    }

    fn peek(u: &Uart, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        ops(u).read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn poke(u: &Uart, offset: u64, value: u32) {
        ops(u)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// `hw_write_masked`: one write through the XOR alias.
    fn write_masked(u: &Uart, offset: u64, values: u32, mask: u32) {
        poke(u, XOR + offset, (peek(u, offset) ^ values) & mask);
    }

    /// `uart_init(uart, 115200)` with clk_peri at 150 MHz, register for
    /// register, less the RESETS cycle.
    fn uart_init(u: &Uart) {
        // uart_set_baudrate: 8 * 150e6 / 115200 + 1 = 10417.
        poke(u, UARTIBRD, 10417 >> 7);
        poke(u, UARTFBRD, (10417 & 0x7f) >> 1);
        // uart_write_lcr_bits_masked(uart, 0, 0): UARTEN is clear, so only
        // the dummy LCR_H write that latches the divisors.
        let cr_save = peek(u, UARTCR);
        assert_eq!(cr_save & 1, 0);
        write_masked(u, UARTLCR_H, 0, 0);
        poke(u, UARTCR, cr_save);
        // 8N1 with FIFOs.
        write_masked(u, UARTLCR_H, (3 << 5) | (1 << 4), 0x7e);
        poke(u, UARTCR, 0x301);
        poke(u, UARTDMACR, 0x3);
    }

    /// Let `ticks` of clk_sys pass for a UART on no bank, as the scheduler
    /// would: stopping at each of its events.
    fn run(u: &Uart, ticks: u64) {
        let target = Device::current_tick(u) + ticks;
        while let Some(at) = Device::next_event_tick(u) {
            if at > target {
                break;
            }
            Device::advance_to(u, at);
        }
        Device::advance_to(u, target);
    }

    /// A character's frame at the divisor [`uart_init`] programs with
    /// clk_peri taken as clk_sys: ten bits of [`BIT`].
    const FRAME: u64 = 10 * BIT;

    #[test]
    fn reset_values_and_the_identification_registers() {
        let (uart, _port) = wired();
        assert_eq!(peek(&uart, UARTFR), 0x90, "TXFE | RXFE");
        assert_eq!(peek(&uart, UARTCR), 0x300, "TXE | RXE, not enabled");
        assert_eq!(peek(&uart, UARTIFLS), 0x12);
        assert_eq!(peek(&uart, UARTLCR_H), 0);
        assert_eq!(peek(&uart, UARTIMSC), 0);
        // UARTPERIPHID0-3 as the RP2350 listing gives them, then PCELLID.
        let ids: Vec<u32> = (0..8).map(|i| peek(&uart, 0xfe0 + 4 * i)).collect();
        assert_eq!(ids, [0x11, 0x10, 0x34, 0x00, 0x0d, 0xf0, 0x05, 0xb1]);
        // The same through an alias: a read is a normal read.
        assert_eq!(peek(&uart, SET + UARTPERIPHID2), 0x34);
        assert_eq!(peek(&uart, CLR + UARTCR), 0x300);
    }

    #[test]
    fn the_sdk_init_sequence_and_a_putc() {
        let (uart, port) = wired();
        uart_init(&uart);
        assert_eq!(peek(&uart, UARTIBRD), 81);
        assert_eq!(peek(&uart, UARTFBRD), 24);
        assert_eq!(peek(&uart, UARTLCR_H), 0x70);
        assert_eq!(peek(&uart, UARTCR), 0x301);
        assert_eq!(peek(&uart, UARTDMACR), 0x3);
        // uart_putc_raw: wait for !TXFF, write; uart_tx_wait_blocking: !BUSY.
        for byte in *b"Hello\r\n" {
            assert_eq!(peek(&uart, UARTFR) & FR_TXFF, 0);
            poke(&uart, UARTDR, u32::from(byte));
        }
        // Seven characters, back to back, ten bits each at 115200 baud.
        run(&uart, 7 * FRAME - 1);
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0, "the last stop bit is still going");
        assert_eq!(port.drain(), b"Hello\r".to_vec());
        run(&uart, 1);
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert_eq!(port.drain(), b"\n".to_vec());
    }

    #[test]
    fn the_fifo_drains_a_frame_at_a_time_and_the_flags_follow_it() {
        let (uart, port) = wired();
        uart_init(&uart);
        // Idle: no event, nothing that moves.
        assert_eq!(Device::next_event_tick(&uart), None);
        assert!(!uart.interposer.active());
        // Thirty-three at once: one into the shift register at the write,
        // 32 in the FIFO (§12.1.2), and the FIFO is full.
        for byte in 0..33u32 {
            poke(&uart, UARTDR, 0x40 + byte);
        }
        let fr = peek(&uart, UARTFR);
        assert_eq!(fr & (FR_TXFF | FR_BUSY | FR_TXFE), FR_TXFF | FR_BUSY);
        // A write to a full FIFO is lost, as on the part.
        poke(&uart, UARTDR, u32::from(b'!'));
        // Each frame's end is the block's event: one a character.
        assert_eq!(Device::next_event_tick(&uart), Some(FRAME));
        run(&uart, FRAME - 1);
        assert_eq!(port.drain(), b"");
        assert_ne!(peek(&uart, UARTFR) & FR_TXFF, 0);
        run(&uart, 1);
        assert_eq!(port.drain(), b"@");
        assert_eq!(peek(&uart, UARTFR) & FR_TXFF, 0, "room for one");
        assert_eq!(Device::next_event_tick(&uart), Some(2 * FRAME));
        // TXFE as the last character leaves the FIFO for the shift register;
        // BUSY until its last stop bit.
        run(&uart, 31 * FRAME);
        let fr = peek(&uart, UARTFR);
        assert_eq!(fr & (FR_TXFE | FR_BUSY), FR_TXFE | FR_BUSY);
        run(&uart, FRAME);
        assert_eq!(peek(&uart, UARTFR) & (FR_TXFE | FR_BUSY), FR_TXFE);
        assert_eq!(port.drain(), b"ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_`");
        assert_eq!(Device::next_event_tick(&uart), None, "idle again");
        // Seven data bits, odd parity, two stop bits: eleven bits a frame.
        write_masked(&uart, UARTLCR_H, (2 << 5) | (1 << 4) | 0b1010, 0xfe);
        let now = Device::current_tick(&uart);
        poke(&uart, UARTDR, 0x41);
        assert_eq!(Device::next_event_tick(&uart), Some(now + 11 * BIT));
    }

    #[test]
    fn uarten_and_txe_stop_the_transmitter_after_the_character_on_the_wire() {
        let (uart, port) = wired();
        uart_init(&uart);
        poke(&uart, UARTDR, u32::from(b'a'));
        poke(&uart, UARTDR, u32::from(b'b'));
        run(&uart, FRAME / 2);
        // UARTEN cleared in the middle of the first character: it completes
        // (TRM §3.3.8), the second stays in the FIFO.
        poke(&uart, CLR + UARTCR, 0x1);
        run(&uart, 3 * FRAME);
        assert_eq!(port.drain(), b"a");
        let fr = peek(&uart, UARTFR);
        assert_eq!(fr & (FR_BUSY | FR_TXFE), FR_BUSY, "BUSY: the FIFO is not empty");
        assert_eq!(Device::next_event_tick(&uart), None, "and nothing will move");
        // Enabled again, it goes from that instant.
        let now = Device::current_tick(&uart);
        poke(&uart, SET + UARTCR, 0x1);
        assert_eq!(Device::next_event_tick(&uart), Some(now + FRAME));
        run(&uart, FRAME);
        assert_eq!(port.drain(), b"b");
        // TXE likewise.
        poke(&uart, CLR + UARTCR, CR_TXE);
        poke(&uart, UARTDR, u32::from(b'c'));
        run(&uart, 3 * FRAME);
        assert_eq!(port.drain(), b"");
        poke(&uart, SET + UARTCR, CR_TXE);
        run(&uart, FRAME);
        assert_eq!(port.drain(), b"c");
        // And the receiver takes nothing from the host while either is off.
        poke(&uart, CLR + UARTCR, CR_RXE);
        port.feed(b"x");
        run(&uart, 1);
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        poke(&uart, SET + UARTCR, CR_RXE);
        poke(&uart, CLR + UARTCR, CR_UARTEN);
        run(&uart, 1);
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        poke(&uart, SET + UARTCR, CR_UARTEN);
        // The host's character starts where the UART is next caught up,
        // and is in at the middle of its stop bit.
        run(&uart, 1);
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        run(&uart, ARRIVES);
        assert_eq!(peek(&uart, UARTDR), u32::from(b'x'));
    }

    #[test]
    fn the_transmit_interrupt_is_a_transition_through_its_level() {
        let (uart, _port) = wired();
        uart_init(&uart);
        const TXIM: u32 = 1 << 5;
        // "When the interrupt and the UART is enabled before any data is
        // written to the transmit FIFO, the interrupt is not set" (§12.1.6.3).
        poke(&uart, SET + UARTIMSC, TXIM);
        assert_eq!(peek(&uart, UARTRIS) & TXIM, 0);
        assert!(!uart.pl011().irq_asserted());
        // Trigger at half: sixteen. Eighteen written — one into the shift
        // register, seventeen in the FIFO — is above it.
        for byte in 0..18u32 {
            poke(&uart, UARTDR, byte);
        }
        assert_eq!(peek(&uart, UARTRIS) & TXIM, 0);
        // The FIFO goes from seventeen to sixteen as the second frame starts.
        run(&uart, FRAME - 1);
        assert_eq!(peek(&uart, UARTRIS) & TXIM, 0);
        run(&uart, 1);
        assert_ne!(peek(&uart, UARTRIS) & TXIM, 0);
        assert!(uart.pl011().irq_asserted());
        // Writing it back above the level clears it; so does UARTICR.
        poke(&uart, UARTDR, 0x55);
        assert_eq!(peek(&uart, UARTRIS) & TXIM, 0);
        run(&uart, FRAME);
        assert_ne!(peek(&uart, UARTRIS) & TXIM, 0);
        poke(&uart, UARTICR, TXIM);
        assert_eq!(peek(&uart, UARTRIS) & TXIM, 0);
        // Draining on below the level is no new transition.
        run(&uart, 4 * FRAME);
        assert_eq!(peek(&uart, UARTRIS) & TXIM, 0);
    }

    #[test]
    fn loopback_receives_each_character_at_the_end_of_its_frame() {
        let (uart, port) = wired();
        uart_init(&uart);
        poke(&uart, SET + UARTCR, CR_LBE);
        poke(&uart, UARTDR, u32::from(b'L'));
        poke(&uart, UARTDR, u32::from(b'B'));
        run(&uart, FRAME - 1);
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        run(&uart, 1);
        assert_eq!(peek(&uart, UARTDR), u32::from(b'L'));
        run(&uart, FRAME);
        assert_eq!(peek(&uart, UARTDR), u32::from(b'B'));
        assert!(port.drain().is_empty(), "loopback must not reach the host");
    }

    #[test]
    fn a_poll_of_uartfr_is_steady_while_only_time_moves_it() {
        let (uart, port) = wired();
        uart_init(&uart);
        let ops = ops(&uart);
        // At its own offset and through an alias; not the data register.
        assert!(ops.steady_read(UARTFR, 4));
        assert!(ops.steady_read(SET + UARTFR, 4));
        assert!(!ops.steady_read(UARTDR, 4));
        assert!(!ops.steady_read(UARTRIS, 4));
        // A frame's end is the block's own event: still steady.
        poke(&uart, UARTDR, 1);
        assert!(ops.steady_read(UARTFR, 4));
        // A host that will not take the characters does not hold the line
        // up: they go on time, BUSY with them, and wait for it in order.
        let blocked = Arc::new(Blocked::default());
        let uart =
            Uart::with_port(Arc::clone(&blocked) as Arc<dyn CharDevice>, "b".to_string()).unwrap();
        uart_init(&uart);
        for byte in 1..=3 {
            poke(&uart, UARTDR, byte);
        }
        run(&uart, 3 * FRAME);
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0, "the line kept its time");
        assert!(self::ops(&uart).steady_read(UARTFR, 4));
        assert!(blocked.taken.lock().is_empty());
        blocked.open.store(1, Ordering::Relaxed);
        // Offered again where the scheduler next catches the UART up.
        run(&uart, 1);
        assert_eq!(&*blocked.taken.lock(), &[1, 2, 3]);
        poke(&uart, UARTDR, 4);
        run(&uart, FRAME);
        assert_eq!(&*blocked.taken.lock(), &[1, 2, 3, 4]);
        drop(port);
    }

    /// A host that takes nothing until it is opened.
    #[derive(Debug, Default)]
    struct Blocked {
        open: AtomicU32,
        taken: Mutex<Vec<u8>>,
    }

    impl CharDevice for Blocked {
        fn read(&self, _dst: &mut [u8]) -> usize {
            0
        }

        fn write(&self, src: &[u8]) -> usize {
            if self.open.load(Ordering::Relaxed) == 0 || src.is_empty() {
                return 0;
            }
            self.taken.lock().push(src[0]);
            1
        }

        fn input_pending(&self) -> Option<bool> {
            Some(false)
        }
    }

    #[test]
    fn a_snapshot_mid_frame_resumes_the_drain_exactly() {
        let (saved, saved_port) = wired();
        uart_init(&saved);
        for byte in *b"snap" {
            poke(&saved, UARTDR, u32::from(byte));
        }
        run(&saved, FRAME + FRAME / 3);
        assert_eq!(saved_port.drain(), b"s");
        let (restored, port) = wired();
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(Device::current_tick(&restored), Device::current_tick(&saved));
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(peek(&restored, UARTFR), peek(&saved, UARTFR));
        run(&restored, 3 * FRAME - FRAME / 3 - 1);
        assert_eq!(port.drain(), b"na");
        run(&restored, 1);
        assert_eq!(port.drain(), b"p");
        assert_eq!(peek(&restored, UARTFR) & FR_BUSY, 0);
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{mux, probe};
    use crate::dev::rp2::pins::{PAD_IE, PAD_ISO, PAD_OD};
    use crate::dev::rp2::alias::AliasOp;

    /// UART `unit` on a bank, initialised as the SDK does it.
    fn on_pins(unit: u32) -> (Uart, Arc<CharPort>, IoBank) {
        let io = io_bank0::with_pins(30);
        let (uart, port) = wired();
        assert!(uart.attach(io.bank(), unit, None));
        assert!(!uart.attach(io.bank(), unit, None), "once");
        uart_init(&uart);
        (uart, port, io)
    }

    /// One bit at the divisor [`uart_init`] programs, with clk_peri taken
    /// as clk_sys: `(64 × 81 + 24) / 4` cycles.
    const BIT: u64 = 1302;

    /// Bring the bank and the UART to `target` together, as the scheduler
    /// does, each stopping at its own events.
    fn run_both(io: &IoBank, u: &Uart, target: u64) {
        loop {
            let next = [Device::next_event_tick(io), Device::next_event_tick(u)]
                .into_iter()
                .flatten()
                .min();
            match next {
                Some(at) if at <= target => {
                    Device::advance_to(io, at);
                    Device::advance_to(u, at);
                }
                _ => break,
            }
        }
        Device::advance_to(io, target);
        Device::advance_to(u, target);
    }

    #[test]
    fn a_character_reaches_the_port_only_through_a_muxed_tx_pin() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        let at = core::cell::Cell::new(0u64);
        let sent = |byte: u8| {
            poke(&uart, UARTDR, u32::from(byte));
            // Shifted out either way, in its frame time.
            assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0);
            at.set(at.get() + FRAME);
            run_both(&io, &uart, at.get());
            assert_eq!(peek(&uart, UARTFR) & (FR_BUSY | FR_TXFF), 0);
            port.drain()
        };
        // No pin selects UART0 TX.
        assert_eq!(sent(b'a'), b"");
        // gpio_set_function(0, GPIO_FUNC_UART).
        mux(bank, 0, FUNCSEL_UART);
        assert_eq!(sent(b'b'), b"b");
        assert!(bank.pin_level(0), "TX idles high");
        // GP1 is UART0's RX and GP4 is UART1's TX: neither carries it.
        mux(bank, 0, 5);
        mux(bank, 1, FUNCSEL_UART);
        mux(bank, 4, FUNCSEL_UART);
        assert_eq!(sent(b'c'), b"");
        // UART_AUX puts TX on GP2, where function 2 has CTS.
        mux(bank, 2, FUNCSEL_UART);
        assert_eq!(sent(b'd'), b"");
        mux(bank, 2, FUNCSEL_UART_AUX);
        assert_eq!(sent(b'e'), b"e");
        mux(bank, 2, 5);
        // Any of UART0's TX pins will do, and the pad has to let it out.
        mux(bank, 12, FUNCSEL_UART);
        assert_eq!(sent(b'f'), b"f");
        bank.pad_write(12, AliasOp::Set, PAD_OD);
        assert_eq!(sent(b'g'), b"");
        bank.pad_write(12, AliasOp::Xor, PAD_OD | PAD_ISO);
        assert_eq!(sent(b'h'), b"");
        bank.pad_write(12, AliasOp::Clear, PAD_ISO);
        assert_eq!(sent(b'i'), b"i");
        // UARTLCR_H.BRK holds the pin low.
        poke(&uart, SET + UARTLCR_H, 1);
        assert!(!bank.pin_level(12));
        poke(&uart, CLR + UARTLCR_H, 1);
        assert!(bank.pin_level(12));
    }

    #[test]
    fn the_qspi_banks_sd2_and_sd3_carry_uart0_with_function_11() {
        let (uart, port, _io) = on_pins(0);
        let qspi = crate::dev::rp2::io_qspi::build();
        let q = qspi.bank();
        assert!(uart.attach_qspi(q, 0));
        assert!(!uart.attach_qspi(q, 0), "once");
        let sent = |byte: u8| {
            poke(&uart, UARTDR, u32::from(byte));
            run(&uart, FRAME);
            port.drain()
        };
        // At reset the QSPI pins are the QMI's.
        assert_eq!(sent(b'a'), b"");
        // What the ROM's UART bootloader selects: F11 on SD2 (TX), SD3 (RX).
        mux(q, 6, FUNCSEL_UART_AUX);
        assert_eq!(sent(b'b'), b"b");
        port.feed(b"k");
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0, "nothing listens yet");
        mux(q, 7, FUNCSEL_UART_AUX);
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'k'));
        // F2 has UART0 TX on SD0; SCLK's F11 is UART1's.
        mux(q, 6, 5);
        mux(q, 2, FUNCSEL_UART_AUX);
        assert_eq!(sent(b'c'), b"");
        mux(q, 4, FUNCSEL_UART);
        assert_eq!(sent(b'd'), b"d");
    }

    #[test]
    fn characters_arrive_only_through_a_muxed_rx_pin() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        port.feed(b"xy");
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0, "RX is on no pin");
        // gpio_set_function(1, GPIO_FUNC_UART): what was sent was waiting.
        mux(bank, 1, FUNCSEL_UART);
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'x'));
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'y'));
        // With the input buffer off the pin is not listened to.
        bank.pad_write(1, AliasOp::Clear, PAD_IE);
        port.feed(b"z");
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        // UART_AUX's RX on GP3.
        mux(bank, 3, FUNCSEL_UART_AUX);
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'z'));
    }

    #[test]
    fn an_rx_pin_held_low_for_a_character_is_a_break() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        mux(bank, 1, FUNCSEL_UART);
        // On its pull-down with nothing outside driving it, the line is the
        // port's and idle.
        Device::advance_to(&io, 20 * BIT);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 9), 0);
        bank.set_external(1, Some(false));
        Device::advance_to(&io, 30 * BIT - 1);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 9), 0, "not a whole character yet");
        Device::advance_to(&io, 30 * BIT);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 9 | 1 << 7), 1 << 9 | 1 << 7);
        assert_eq!(peek(&uart, UARTDR), 0x500, "a zero with BE and FE");
        // One break a low, and nothing is received while it lasts.
        port.feed(b"q");
        Device::advance_to(&io, 60 * BIT);
        uart.pl011().pump();
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        bank.set_external(1, Some(true));
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'q'));
    }

    /// A jumper: `from`'s level into `to`.
    fn jumper(io: &IoBank, from: &str, to: &str) -> Arc<Wire> {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let back = io.sink(to, &[id]).expect("a pin is an input");
        let wire = Wire::builder()
            .source(id)
            .sink(back.sink, back.line)
            .build_shared();
        io.connect(from, WireSource::new(Arc::clone(&wire), id))
            .expect("a pin is an output");
        wire
    }

    /// Advance the bank to `target` the way the scheduler does: stopping at
    /// each of its events on the way.
    fn run_to(io: &IoBank, target: u64) {
        while let Some(at) = Device::next_event_tick(io) {
            if at > target {
                break;
            }
            Device::advance_to(io, at);
        }
        Device::advance_to(io, target);
    }

    /// UART0 and UART1 on one bank, UART0's TX on GP0 jumpered to UART1's
    /// RX on GP5.
    fn jumpered() -> (Uart, Uart, IoBank, Arc<Wire>) {
        let io = io_bank0::with_pins(30);
        let (tx, _) = wired();
        let (rx, _) = wired();
        assert!(tx.attach(io.bank(), 0, None));
        assert!(rx.attach(io.bank(), 1, None));
        uart_init(&tx);
        uart_init(&rx);
        mux(io.bank(), 0, FUNCSEL_UART);
        mux(io.bank(), 5, FUNCSEL_UART);
        let wire = jumper(&io, "gpio0", "gpio5");
        (tx, rx, io, wire)
    }

    const UARTECR: u64 = 0x004;
    const RIS_FE: u32 = 1 << 7;
    const RIS_PE: u32 = 1 << 8;
    const RIS_BE: u32 = 1 << 9;

    #[test]
    fn a_jumpered_receiver_decodes_the_other_uarts_frames() {
        let (tx, rx, io, _wire) = jumpered();
        run_to(&io, 1000);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        poke(&tx, UARTDR, u32::from(b'H'));
        poke(&tx, UARTDR, u32::from(b'i'));
        // The character exists from the middle of its stop bit, on that
        // cycle: nine and a half bit times after the start bit fell.
        run_to(&io, 1000 + 9 * BIT + BIT / 2 - 1);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        run_to(&io, 1000 + 9 * BIT + BIT / 2);
        assert_eq!(peek(&rx, UARTFR) & FR_RXFE, 0);
        assert_eq!(peek(&rx, UARTDR), u32::from(b'H'));
        // The second follows back to back.
        run_to(&io, 1000 + 19 * BIT + BIT / 2 - 1);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        run_to(&io, 1000 + 19 * BIT + BIT / 2);
        assert_eq!(peek(&rx, UARTDR), u32::from(b'i'));
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_PE | RIS_BE), 0);
        run_to(&io, 1000 + 40 * BIT);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0, "and nothing else");
        assert_eq!(Device::next_event_tick(&io), None, "an idle line asks for nothing");
    }

    #[test]
    fn the_wrong_baud_rate_is_wrong_characters_and_framing_errors() {
        let (tx, rx, io, _wire) = jumpered();
        // The receiver at twice the transmitter's rate: every bit sent is
        // two bits received.
        poke(&rx, UARTIBRD, 40);
        poke(&rx, UARTFBRD, 44);
        write_masked(&rx, UARTLCR_H, 0, 0);
        run_to(&io, 1000);
        // 0x55 on the wire is 0 1010 1010 1: doubled, the receiver's first
        // frame is 0 0110 0110 and a stop bit that is low; its second
        // starts at the next falling edge and reads 0 0110 0111 and a stop.
        poke(&tx, UARTDR, 0x55);
        run_to(&io, 1000 + 20 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE);
        assert_eq!(peek(&rx, UARTDR), 0x100 | 0x66, "with FE");
        assert_eq!(peek(&rx, UARTDR) & 0xff, 0xe6);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);

        // A zero is nine bit times of low: eighteen of the receiver's, which
        // is longer than its whole frame — a break, once.
        poke(&rx, UARTICR, 0x7ff);
        poke(&tx, UARTDR, 0x00);
        run_to(&io, 1000 + 40 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE | RIS_BE);
        assert_eq!(peek(&rx, UARTDR), 0x500);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);

        // The receiver at a third of the rate: a start bit is over before
        // its middle comes, and is no start bit at all.
        poke(&rx, UARTIBRD, 244);
        poke(&rx, UARTFBRD, 8);
        write_masked(&rx, UARTLCR_H, 0, 0);
        poke(&rx, UARTICR, 0x7ff);
        poke(&tx, UARTDR, 0xff);
        run_to(&io, 1000 + 80 * BIT);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), 0);
    }

    #[test]
    fn a_parity_bit_of_the_wrong_sense_is_a_parity_error() {
        let (tx, rx, io, _wire) = jumpered();
        // Even out, odd in.
        write_masked(&tx, UARTLCR_H, (3 << 5) | (1 << 4) | 0b0110, 0xfe);
        write_masked(&rx, UARTLCR_H, (3 << 5) | (1 << 4) | 0b0010, 0xfe);
        run_to(&io, 1000);
        poke(&tx, UARTDR, 0x41);
        run_to(&io, 1000 + 12 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_PE | RIS_BE), RIS_PE);
        assert_eq!(peek(&rx, UARTDR), 0x200 | 0x41);
        // Agreeing, it is clean. (This PL011's error bits in `UARTDR` are
        // `UARTRSR`'s, which stand until `UARTECR` is written.)
        write_masked(&rx, UARTLCR_H, (3 << 5) | (1 << 4) | 0b0110, 0xfe);
        poke(&rx, UARTICR, 0x7ff);
        poke(&rx, UARTECR, 0);
        poke(&tx, UARTDR, 0x42);
        run_to(&io, 1000 + 30 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_PE | RIS_BE), 0);
        assert_eq!(peek(&rx, UARTDR), 0x42);
    }

    #[test]
    fn a_break_sent_is_a_break_received_and_a_short_one_a_framing_error() {
        let (tx, rx, io, _wire) = jumpered();
        run_to(&io, 1000);
        // `uart_set_break(uart, true)`.
        poke(&tx, SET + UARTLCR_H, LCRH_BRK);
        run_to(&io, 1000 + 10 * BIT - 1);
        assert_eq!(peek(&rx, UARTRIS) & RIS_BE, 0, "not a whole frame yet");
        run_to(&io, 1000 + 10 * BIT);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE | RIS_BE);
        run_to(&io, 1000 + 50 * BIT);
        assert_eq!(peek(&rx, UARTDR), 0x500);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0, "one break a low");
        poke(&tx, CLR + UARTLCR_H, LCRH_BRK);
        // And the line works again.
        poke(&rx, UARTICR, 0x7ff);
        poke(&rx, UARTECR, 0);
        poke(&tx, UARTDR, u32::from(b'k'));
        run_to(&io, 1000 + 70 * BIT);
        assert_eq!(peek(&rx, UARTDR), u32::from(b'k'));

        // Low past the stop bit's middle and high before the frame's end:
        // a zero that had no stop bit.
        let start = 1000 + 100 * BIT;
        run_to(&io, start);
        poke(&tx, SET + UARTLCR_H, LCRH_BRK);
        run_to(&io, start + 9 * BIT + 3 * BIT / 4);
        assert_ne!(peek(&rx, UARTFR) & FR_RXFE, 0);
        poke(&tx, CLR + UARTLCR_H, LCRH_BRK);
        assert_eq!(peek(&rx, UARTRIS) & (RIS_FE | RIS_BE), RIS_FE);
        assert_eq!(peek(&rx, UARTDR), 0x100);
    }

    #[test]
    fn a_snapshot_resumes_a_character_half_received() {
        let (tx, rx, io, _wire) = jumpered();
        run_to(&io, 1000);
        poke(&tx, UARTDR, 0xa5);
        run_to(&io, 1000 + 4 * BIT);
        let line = *rx.interposer.tap.line.lock();
        let frame = line.rx.expect("a character is arriving");
        // The edge at four bit times took the four samples before it.
        assert_eq!((frame.start, frame.taken), (1000, 4));

        let (restored, _) = wired();
        crate::dev::rp2::round_trip(&rx, &restored);
        let got = *restored.interposer.tap.line.lock();
        assert_eq!(got.rx, line.rx);
        assert_eq!((got.rx_space, got.rx_zeros), (line.rx_space, line.rx_zeros));
        assert!(restored.interposer.tap.rx_busy.load(Ordering::Acquire));
        // The original finishes it.
        run_to(&io, 1000 + 10 * BIT);
        assert_eq!(peek(&rx, UARTDR), 0xa5);
    }

    #[test]
    fn cts_holds_the_transmitter_and_rts_is_on_its_pin() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        mux(bank, 0, FUNCSEL_UART);
        // No pin selects nUARTCTS: the OR of nothing is low, which is clear
        // to send.
        assert_eq!(peek(&uart, UARTFR) & 1, 1);
        mux(bank, 2, FUNCSEL_UART);
        assert_eq!(peek(&uart, UARTFR) & 1, 1, "on its pull-down");
        bank.set_external(2, Some(true));
        assert_eq!(peek(&uart, UARTFR) & 1, 0);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 1), 1 << 1, "CTSMRIS");
        poke(&uart, UARTICR, 1 << 1);
        // Without CTSEN the pin is only reported.
        poke(&uart, UARTDR, u32::from(b'a'));
        run_both(&io, &uart, FRAME);
        assert_eq!(port.drain(), b"a");
        poke(&uart, SET + UARTCR, 1 << 15);
        poke(&uart, UARTDR, u32::from(b'b'));
        run_both(&io, &uart, 3 * FRAME);
        assert_eq!(port.drain(), b"");
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0, "held in the FIFO");
        assert_eq!(peek(&uart, UARTFR) & FR_TXFE, 0);
        // Clear to send: it goes from the pin's edge, a frame long.
        bank.set_external(2, Some(false));
        run_both(&io, &uart, 4 * FRAME - 1);
        assert_eq!(port.drain(), b"");
        run_both(&io, &uart, 4 * FRAME);
        assert_eq!(port.drain(), b"b");
        assert_eq!(peek(&uart, UARTRIS) & (1 << 1), 1 << 1);
        // nUARTRTS: high until UARTCR.RTS asserts it.
        mux(bank, 3, FUNCSEL_UART);
        assert!(bank.pin_level(3));
        poke(&uart, SET + UARTCR, 1 << 11);
        assert!(!bank.pin_level(3));
    }

    #[test]
    fn a_frame_is_its_bits_in_wire_order() {
        let n81 = Config {
            lcr_h: 3 << 5,
            ..Config::default()
        };
        assert_eq!(n81.frame_bits(), 10);
        // Start, 0x55 LSB first, stop.
        assert_eq!(n81.pattern(0x55) & 0x3ff, 1 << 9 | 0x55 << 1);
        // 7 bits, even parity, two stops: 0x41 has two ones.
        let e72 = Config {
            lcr_h: (2 << 5) | LCRH_PEN | LCRH_EPS | LCRH_STP2,
            ..Config::default()
        };
        assert_eq!(e72.frame_bits(), 11);
        assert_eq!(e72.pattern(0xc1) & 0x7ff, 0b11 << 9 | 0x41 << 1);
        let odd = Config {
            lcr_h: (3 << 5) | LCRH_PEN,
            ..Config::default()
        };
        assert_eq!(odd.pattern(0x03) & 0x7ff, 1 << 10 | 1 << 9 | 0x03 << 1);
        let stick = Config {
            lcr_h: (3 << 5) | LCRH_PEN | LCRH_EPS | LCRH_SPS,
            ..Config::default()
        };
        assert_eq!(stick.pattern(0xff) & 0x7ff, 1 << 10 | 0xff << 1);
    }

    /// The levels `pin` shows over the ten bit times from `start`, sampled
    /// one cycle before and on each bit boundary.
    fn bits(io: &IoBank, pin: &crate::dev::rp2::pins::testkit::Probe, start: u64) -> u32 {
        let mut seen = 0;
        for k in 0..10 {
            Device::advance_to(io, start + k * BIT);
            let level = pin.high();
            Device::advance_to(io, start + (k + 1) * BIT - 1);
            assert_eq!(pin.high(), level, "bit {k} holds for its whole time");
            seen |= u32::from(level) << k;
        }
        seen
    }

    #[test]
    fn an_observed_tx_pin_carries_the_waveform_and_the_fifo_keeps_time() {
        let (uart, port, io) = on_pins(0);
        let bank = io.bank();
        mux(bank, 0, FUNCSEL_UART);
        // Unobserved, a character takes its frame time and the pin shows
        // nothing of it: no edge, no event of the bank's.
        poke(&uart, UARTDR, 0x41);
        assert_eq!(Device::next_event_tick(&io), None);
        assert_eq!(Device::next_event_tick(&uart), Some(FRAME));
        run_both(&io, &uart, FRAME);
        assert_eq!(port.drain(), [0x41]);
        assert!(bank.pin_level(0));

        // A wire on the pin: from here on the bank sees every edge.
        let pin = probe(&io, "gpio0");
        assert!(pin.high());
        let t0 = FRAME + 1000;
        Device::advance_to(&io, t0);
        poke(&uart, UARTDR, 0x55);
        poke(&uart, UARTDR, 0xa3);
        assert!(!pin.high(), "the start bit, at the write");
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert_eq!(port.drain(), b"", "not until its stop bit");
        assert_eq!(bits(&io, &pin, t0), 1 << 9 | 0x55 << 1);
        assert_eq!(port.drain(), b"");
        // The second follows the first's stop bit exactly, and the port is
        // given the first there.
        assert_eq!(bits(&io, &pin, t0 + 10 * BIT), 1 << 9 | 0xa3 << 1);
        assert_eq!(port.drain(), [0x55]);
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0);
        Device::advance_to(&io, t0 + 20 * BIT);
        assert_eq!(port.drain(), [0xa3]);
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert!(pin.high());
        assert_eq!(Device::next_event_tick(&io), None, "idle again");

        // Half the rate, even parity and two stop bits: twelve bits of two.
        poke(&uart, UARTIBRD, 162);
        poke(&uart, UARTFBRD, 48);
        write_masked(&uart, UARTLCR_H, (3 << 5) | (1 << 4) | 0b1110, 0xfe);
        let start = t0 + 30 * BIT;
        Device::advance_to(&io, start);
        poke(&uart, UARTDR, 0x0f);
        let mut seen = 0u32;
        for k in 0..12 {
            Device::advance_to(&io, start + k * 2 * BIT + BIT);
            seen |= u32::from(pin.high()) << k;
        }
        // Start, 0x0f, a parity bit of zero, two stops.
        assert_eq!(seen, 0b11 << 10 | 0x0f << 1);
        Device::advance_to(&io, start + 24 * BIT - 1);
        assert_eq!(port.drain(), b"");
        Device::advance_to(&io, start + 24 * BIT);
        assert_eq!(port.drain(), [0x0f]);

        // Muxed away mid-frame, the character still takes its time but goes
        // nowhere, and the line is idle again by the time a pin selects it.
        poke(&uart, UARTDR, 0x00);
        assert!(!pin.high());
        mux(bank, 0, 5);
        poke(&uart, UARTDR, 0x41);
        assert_ne!(peek(&uart, UARTFR) & FR_BUSY, 0);
        run_both(&io, &uart, start + 72 * BIT);
        assert_eq!(peek(&uart, UARTFR) & FR_BUSY, 0);
        assert_eq!(port.drain(), b"");
        mux(bank, 0, FUNCSEL_UART);
        assert!(pin.high());
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn a_snapshot_resumes_a_frame_on_the_wire() {
        let build = || {
            let (uart, port, io) = on_pins(0);
            mux(io.bank(), 0, FUNCSEL_UART);
            let pin = probe(&io, "gpio0");
            (uart, port, io, pin)
        };
        let (saved, _port, saved_io, _pin) = build();
        Device::advance_to(&saved_io, 500);
        poke(&saved, UARTDR, 0x5a);
        poke(&saved, UARTDR, 0x33);
        Device::advance_to(&saved_io, 500 + 3 * BIT);

        let (restored, port, io, pin) = build();
        crate::dev::rp2::round_trip(&saved_io, &io);
        crate::dev::rp2::round_trip(&saved, &restored);
        Device::after_load(&io);
        Device::after_load(&restored);
        // All but what is derived, which the next pump works out again.
        let before = *saved.interposer.tap.line.lock();
        let after = *restored.interposer.tap.line.lock();
        assert_eq!(before, after.with_derived(&before));
        assert!(after.frame.is_some());
        assert_eq!(Device::next_event_tick(&io), Device::next_event_tick(&saved_io));
        // The rest of the first frame, then the second, bit for bit.
        let rest = (3..10).fold(0u32, |seen, k| {
            Device::advance_to(&io, 500 + k * BIT);
            seen | u32::from(pin.high()) << k
        });
        assert_eq!(rest, (1 << 9 | 0x5a << 1) & !0b111);
        assert_eq!(bits(&io, &pin, 500 + 10 * BIT), 1 << 9 | 0x33 << 1);
        Device::advance_to(&io, 500 + 20 * BIT);
        assert_eq!(port.drain(), [0x5a, 0x33]);
    }

    #[test]
    fn alias_writes_set_clear_and_toggle_control_bits() {
        let (uart, _port) = wired();
        // hw_set_bits(&uart->cr, UARTEN)
        poke(&uart, SET + UARTCR, 0x1);
        assert_eq!(peek(&uart, UARTCR), 0x301);
        // uart_disable_before_lcr_write: hw_clear_bits(cr, UARTEN|TXE|RXE)
        poke(&uart, CLR + UARTCR, 0x301);
        assert_eq!(peek(&uart, UARTCR), 0);
        poke(&uart, XOR + UARTCR, 0x101);
        assert_eq!(peek(&uart, UARTCR), 0x101);
        // uart_set_irqs_enabled: RXIM | RTIM, then the RX trigger level.
        poke(&uart, SET + UARTIMSC, (1 << 4) | (1 << 6));
        assert_eq!(peek(&uart, UARTIMSC), 0x50);
        write_masked(&uart, UARTIFLS, 0, 0x38);
        assert_eq!(peek(&uart, UARTIFLS), 0x02);
        poke(&uart, CLR + UARTIMSC, 1 << 6);
        assert_eq!(peek(&uart, UARTIMSC), 0x10);
        // A halfword through the SET alias is replicated, then masked by
        // the register's own width.
        ops(&uart)
            .write(SET + UARTDMACR, &[0x04, 0x00], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(peek(&uart, UARTDMACR), 0x4);
    }

    #[test]
    fn an_alias_access_to_the_data_register_does_not_pop_the_receive_fifo() {
        let (uart, port) = wired();
        uart_init(&uart);
        port.feed(b"xy");
        uart.pl011().pump();
        assert_eq!(peek(&uart, UARTFR) & FR_RXFE, 0);
        // The interposer reads UARTDR before it writes it. That read peeks.
        poke(&uart, SET + UARTDR, 0);
        poke(&uart, CLR + UARTDR, 0xff);
        // Both bytes are still there, in order.
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'x'));
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'y'));
        assert_ne!(peek(&uart, UARTFR) & FR_RXFE, 0);
        // And what the two alias writes transmitted is the modified peek.
        run(&uart, 2 * FRAME);
        assert_eq!(port.drain(), [b'x', 0]);
    }

    #[test]
    fn a_debug_access_has_no_side_effect() {
        let (uart, port) = wired();
        uart_init(&uart);
        port.feed(b"z");
        uart.pl011().pump();
        let mut w = [0u8; 4];
        ops(&uart).read(UARTDR, &mut w, MemAttrs::DEBUG).unwrap();
        assert_eq!(w[0], b'z');
        assert_eq!(peek(&uart, UARTFR) & FR_RXFE, 0, "still there");
        for alias in [0, SET] {
            assert_eq!(
                ops(&uart).write(alias + UARTCR, &[0; 4], MemAttrs::DEBUG),
                Err(BusError::BadAccess)
            );
        }
        assert_eq!(peek(&uart, UARTCR), 0x301);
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

    #[test]
    fn interrupt_driven_receive_as_the_sdk_does_it() {
        let (uart, port) = wired();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        uart.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        let high = || probe.level.load(Ordering::Relaxed) != 0;

        uart_init(&uart);
        // uart_set_irqs_enabled(uart, true, false)
        poke(&uart, UARTIMSC, (1 << 4) | (1 << 6));
        write_masked(&uart, UARTIFLS, 0, 0x38);
        assert!(!high());
        port.feed(b"o");
        // The host's character starts where the scheduler catches the UART
        // up, and is in at the middle of its stop bit: the block's event.
        run(&uart, 100);
        assert_eq!(Device::next_event_tick(&uart), Some(100 + ARRIVES));
        run(&uart, ARRIVES);
        // One character is below the trigger level of four (an eighth of
        // 32): nothing yet. The timeout is an event of the block's, 32 bit
        // times on.
        assert!(!high());
        let arrived = 100 + ARRIVES;
        assert_eq!(Device::next_event_tick(&uart), Some(arrived + 32 * BIT));
        run(&uart, 32 * BIT - 1);
        assert!(!high(), "not quite 32 bit periods");
        assert_eq!(peek(&uart, UARTRIS) & (1 << 6), 0);
        run(&uart, 1);
        assert!(high(), "the receive timeout says there is data");
        assert_ne!(peek(&uart, UARTMIS) & (1 << 6), 0);
        // Three more, back to back: the third reaches the trigger level, a
        // frame apart each.
        port.feed(b"kay");
        run(&uart, 1);
        run(&uart, 2 * FRAME + ARRIVES - 1);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 4), 0, "three in the FIFO");
        run(&uart, 1);
        assert_ne!(peek(&uart, UARTMIS) & (1 << 4), 0);
        // The handler: while (uart_is_readable) uart_getc.
        let mut got = Vec::new();
        while peek(&uart, UARTFR) & FR_RXFE == 0 {
            got.push(peek(&uart, UARTDR) as u8);
        }
        assert_eq!(got, b"okay");
        assert!(!high(), "draining the FIFO is the acknowledgement");
        // UARTICR through the SET alias clears what it is given.
        poke(&uart, SET + UARTICR, 0x7ff);
        assert_eq!(peek(&uart, UARTRIS) & (1 << 10), 0);
    }

    #[test]
    fn the_dma_requests_follow_the_enables_and_the_fifos() {
        use crate::dev::rp2::tickin::probe::watch;

        let (uart, port) = wired();
        let (_wt, tx) = watch(&uart, TX_DREQ_PIN);
        let (_wr, rx) = watch(&uart, RX_DREQ_PIN);
        assert!(!tx.is_high() && !rx.is_high(), "UARTDMACR resets to zero");
        // `uart_init` sets both enables: there is room to transmit and
        // nothing to receive.
        uart_init(&uart);
        assert!(tx.is_high() && !rx.is_high());
        // A byte from the host arrives when the scheduler catches the UART
        // up.
        port.feed(b"hi");
        run(&uart, 1);
        assert!(!rx.is_high(), "on the line");
        run(&uart, FRAME + ARRIVES);
        assert!(rx.is_high());
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'h'));
        assert!(rx.is_high(), "one left");
        // A debugger's read takes nothing and moves nothing.
        let mut w = [0u8; 4];
        ops(&uart).read(UARTDR, &mut w, MemAttrs::DEBUG).unwrap();
        assert!(rx.is_high());
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'i'));
        assert!(!rx.is_high(), "the read that emptied the FIFO dropped it");
        // `hw_clear_bits(&uart_hw->dmacr, TXDMAE)`.
        poke(&uart, CLR + UARTDMACR, 0x2);
        assert!(!tx.is_high());
        poke(&uart, SET + UARTDMACR, 0x2);
        assert!(tx.is_high());
        // A disabled UART requests nothing (§12.1.5).
        poke(&uart, CLR + UARTCR, 0x1);
        assert!(!tx.is_high());
        poke(&uart, SET + UARTCR, 0x1);
        // The FIFO full: no request until a character leaves it for the
        // shift register, a frame on.
        for byte in 0..33u32 {
            poke(&uart, UARTDR, byte);
        }
        assert!(!tx.is_high());
        run(&uart, FRAME - 1);
        assert!(!tx.is_high());
        run(&uart, 1);
        assert!(tx.is_high());
        Device::reset(&uart, ResetKind::Cold);
        assert!(!tx.is_high() && !rx.is_high());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(TX_DREQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        assert_eq!(
            schema.port_named(RX_DREQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let (saved, port) = wired();
        uart_init(&saved);
        poke(&saved, SET + UARTIMSC, 1 << 4);
        port.feed(b"abc");
        saved.pl011().pump();
        let (restored, _other) = wired();
        crate::dev::rp2::round_trip(&saved, &restored);
        for offset in [
            UARTFR, UARTIBRD, UARTFBRD, UARTLCR_H, UARTCR, UARTIFLS, UARTIMSC, UARTRIS, UARTDMACR,
        ] {
            assert_eq!(
                peek(&saved, offset),
                peek(&restored, offset),
                "{offset:#x}"
            );
        }
        assert_eq!(peek(&restored, UARTIBRD), 81);
        for byte in *b"abc" {
            assert_eq!(peek(&restored, UARTDR) & 0xff, u32::from(byte));
        }
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(peek(&restored, UARTCR), 0x300);
        assert_eq!(peek(&restored, UARTIBRD), 0);
    }

    #[test]
    fn the_resets_line_is_the_pl011s_reset_and_holds_the_receiver_off() {
        use crate::dev::rp2::resetin::testkit as line;
        use crate::dev::rp2::tickin::probe::watch;

        let (uart, port) = wired();
        let (_wi, irq) = watch(&uart, IRQ_PIN);
        let (_wt, tx) = watch(&uart, TX_DREQ_PIN);
        let pin = line::released(&uart);
        uart_init(&uart);
        // RXIM | RTIM, as `uart_set_irqs_enabled` sets them.
        poke(&uart, SET + UARTIMSC, (1 << 4) | (1 << 6));
        port.feed(b"abc");
        run(&uart, 1);
        run(&uart, 80 * BIT);
        assert!(irq.is_high() && tx.is_high());

        // `reset_block(RESET_UART1)`.
        line::set(&pin, true);
        assert!(!irq.is_high() && !tx.is_high(), "its outputs drop");
        assert_eq!(peek(&uart, UARTCR), 0, "a held block reads zero");
        assert_eq!(peek(&uart, UARTPERIPHID2), 0, "all of it");
        poke(&uart, UARTIBRD, 99);
        poke(&uart, UARTDR, u32::from(b'!'));
        // The host's bytes wait in the port: there is no receiver.
        port.feed(b"de");
        run(&uart, 1);
        assert_eq!(port.pending_input(), 2);
        assert_eq!(port.drain(), b"".to_vec(), "and nothing was sent");

        // `unreset_block_wait`.
        line::set(&pin, false);
        for (offset, reset) in [
            (UARTFR, 0x90),
            (UARTIBRD, 0),
            (UARTFBRD, 0),
            (UARTLCR_H, 0),
            (UARTCR, 0x300),
            (UARTIFLS, 0x12),
            (UARTIMSC, 0),
            // TXRIS is a transition, and nothing has gone through one.
            (UARTRIS, 0),
            (UARTMIS, 0),
            (UARTDMACR, 0),
        ] {
            assert_eq!(peek(&uart, offset), reset, "reset of {offset:#x}");
        }
        // The port survived, and the UART works again.
        uart_init(&uart);
        poke(&uart, UARTDR, u32::from(b'k'));
        run(&uart, 2 * FRAME);
        assert_eq!(port.drain(), b"k".to_vec());
        assert_eq!(peek(&uart, UARTDR) & 0xff, u32::from(b'd'));
    }

    /// A host character is in this long after its start bit falls: the
    /// middle of the first stop bit of an 8N1 frame, nine and a half bits.
    const ARRIVES: u64 = 19 * BIT / 2;

    const RXIM: u32 = 1 << 4;
    const OEIM: u32 = 1 << 10;

    #[test]
    fn the_hosts_characters_come_a_frame_apart_and_overrun_a_full_fifo() {
        let (uart, port) = wired();
        uart_init(&uart);
        let start = Device::current_tick(&uart) + 1;
        port.feed(&[b'.'; 40]);
        run(&uart, 1);
        // One event a character: the next is due at the middle of its stop
        // bit, a frame after the last.
        for k in 0..32 {
            let at = Device::next_event_tick(&uart).expect("a character on the line");
            assert_eq!(at, start + k * FRAME + ARRIVES, "character {k}");
            run(&uart, at - Device::current_tick(&uart));
        }
        assert_ne!(peek(&uart, UARTFR) & (1 << 6), 0, "RXFF: 32 in the FIFO");
        assert_eq!(peek(&uart, UARTRIS) & OEIM, 0);
        // Nobody reads: the 33rd overruns, and is lost.
        run(&uart, FRAME);
        assert_ne!(peek(&uart, UARTRIS) & OEIM, 0, "OERIS");
        assert_ne!(peek(&uart, 0x004) & (1 << 3), 0, "UARTRSR.OE");
        run(&uart, 7 * FRAME);
        assert_eq!(port.pending_input(), 0, "all forty sent");
        let mut got = 0;
        while peek(&uart, UARTFR) & FR_RXFE == 0 {
            let _ = peek(&uart, UARTDR);
            got += 1;
        }
        assert_eq!(got, 32, "the FIFO's 32 and no more");
        // With the line idle, nothing is scheduled for it.
        poke(&uart, UARTICR, 0x7ff);
        run(&uart, 100 * BIT);
        assert_eq!(Device::next_event_tick(&uart), None);
    }

    #[test]
    fn the_receive_interrupt_latches_at_its_level_and_clears_by_hand_or_by_draining() {
        let (uart, port) = wired();
        uart_init(&uart);
        // A quarter of 32: eight.
        write_masked(&uart, UARTIFLS, 1 << 3, 0x38);
        poke(&uart, UARTIMSC, RXIM);
        port.feed(&[b'x'; 9]);
        run(&uart, 1);
        run(&uart, 7 * FRAME + ARRIVES - 1);
        assert_eq!(peek(&uart, UARTRIS) & RXIM, 0, "seven");
        run(&uart, 1);
        assert_ne!(peek(&uart, UARTMIS) & RXIM, 0, "eight: the level reached");
        assert!(uart.pl011().irq_asserted());
        // Cleared by hand with the FIFO still at the level: it stays
        // clear until another character comes.
        poke(&uart, UARTICR, RXIM);
        assert_eq!(peek(&uart, UARTRIS) & RXIM, 0);
        assert!(!uart.pl011().irq_asserted());
        run(&uart, FRAME);
        assert_ne!(peek(&uart, UARTRIS) & RXIM, 0, "the ninth, at or above the level");
        // Read down to seven: below the level, cleared.
        let _ = peek(&uart, UARTDR);
        assert_ne!(peek(&uart, UARTRIS) & RXIM, 0, "eight is not below eight");
        let _ = peek(&uart, UARTDR);
        assert_eq!(peek(&uart, UARTRIS) & RXIM, 0);
        // A new level is no transition by itself.
        write_masked(&uart, UARTIFLS, 0, 0x38);
        assert_eq!(peek(&uart, UARTRIS) & RXIM, 0);
    }

    #[test]
    fn dmaonerr_holds_the_receive_request_while_an_error_interrupt_stands() {
        use crate::dev::rp2::tickin::probe::watch;

        let (uart, port) = wired();
        let (_wr, rx) = watch(&uart, RX_DREQ_PIN);
        uart_init(&uart);
        poke(&uart, UARTDMACR, DMACR_RXDMAE | DMACR_DMAONERR);
        port.feed(&[b'e'; 33]);
        run(&uart, 1);
        run(&uart, 33 * FRAME);
        assert_ne!(peek(&uart, UARTRIS) & OEIM, 0, "an overrun");
        // Masked off in UARTIMSC, UARTEINTR is not asserted: no effect.
        assert!(rx.is_high());
        poke(&uart, SET + UARTIMSC, OEIM);
        assert!(!rx.is_high(), "the error interrupt holds the request");
        let _ = peek(&uart, UARTDR);
        assert!(!rx.is_high(), "until the interrupt is cleared");
        poke(&uart, UARTICR, OEIM);
        assert!(rx.is_high());
        // Without DMAONERR the request ignores errors.
        poke(&uart, UARTDMACR, DMACR_RXDMAE);
        uart.pl011().raise(OEIM);
        assert!(rx.is_high());
    }

    #[test]
    fn rts_flow_control_stops_the_host_at_the_watermark() {
        let (uart, port) = wired();
        uart_init(&uart);
        // An eighth: four. RTSEN.
        write_masked(&uart, UARTIFLS, 0, 0x38);
        poke(&uart, SET + UARTCR, CR_RTSEN);
        port.feed(&[b'r'; 10]);
        run(&uart, 1);
        run(&uart, 20 * FRAME);
        let fr = peek(&uart, UARTFR);
        assert_eq!(fr & FR_RXFE, 0, "something arrived");
        assert_eq!(port.pending_input(), 6, "four taken, the host stopped");
        assert_eq!(Device::next_event_tick(&uart), None);
        // A read takes the FIFO below the level: the host goes on, from
        // that instant.
        let now = Device::current_tick(&uart);
        let _ = peek(&uart, UARTDR);
        assert_eq!(port.pending_input(), 5);
        assert_eq!(Device::next_event_tick(&uart), Some(now + ARRIVES));
        run(&uart, FRAME);
        assert_eq!(peek(&uart, UARTRIS) & OEIM, 0, "never an overrun");
    }

    #[test]
    fn a_snapshot_mid_character_from_the_host_resumes_it() {
        let (saved, port) = wired();
        uart_init(&saved);
        port.feed(b"xy");
        run(&saved, 1);
        run(&saved, FRAME / 2);
        let (restored, other) = wired();
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(other.pending_input(), 0);
        run(&restored, ARRIVES);
        assert_eq!(peek(&restored, UARTDR) & 0xff, u32::from(b'x'));
        // The rest of the host's characters are the host's: in the port
        // the snapshot was taken beside, not in the machine.
        assert_eq!(port.pending_input(), 1);
    }
