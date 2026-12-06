    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::dev::rp2::tickin::probe::watch;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    /// A target that answers each byte with its complement of the previous
    /// one and logs what happened to it.
    #[derive(Debug)]
    struct Echo {
        log: Mutex<Vec<Event>>,
        last: Mutex<u32>,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Event {
        Select(bool),
        Word(u32),
    }

    impl Echo {
        fn new() -> Arc<Echo> {
            Arc::new(Echo {
                log: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
                last: Mutex::with_rank(LockRank::DEVICE, 0xa5),
            })
        }

        fn take(&self) -> Vec<Event> {
            core::mem::take(&mut *self.log.lock())
        }
    }

    impl SpiSlave for Echo {
        fn format(&self) -> Format {
            Format::DEFAULT
        }
        fn select(&self, selected: bool) {
            self.log.lock().push(Event::Select(selected));
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.log.lock().push(Event::Word(mosi));
            core::mem::replace(&mut *self.last.lock(), !mosi & 0xff)
        }
    }

    fn board(cs: Option<u8>) -> (Spi, Arc<Echo>) {
        let bus = Arc::new(SpiBus::new());
        let echo = Echo::new();
        bus.attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
            .unwrap();
        (Spi::with_bus(bus, cs.map(ChipSelect)), echo)
    }

    fn rd(dev: &Spi, offset: u64) -> u32 {
        dev.shared.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn wr(dev: &Spi, offset: u64, value: u32) {
        let (reg, op) = AliasOp::split(offset);
        dev.shared
            .write_reg(reg, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &Spi, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `spi_init(spi, baud)`, register for register, less the RESETS cycle:
    /// `CPSDVSR` = `prescale`, `SCR` = `postdiv - 1`, 8-bit mode 0, both
    /// DREQs, `SSE`.
    fn spi_init(dev: &Spi, prescale: u32, postdiv: u32) {
        let sse = rd(dev, SSPCR1) & CR1_SSE;
        wr(dev, CLR + SSPCR1, CR1_SSE);
        wr(dev, SSPCPSR, prescale);
        // hw_write_masked(cr0, (postdiv - 1) << 8, SCR)
        wr(
            dev,
            XOR + SSPCR0,
            (rd(dev, SSPCR0) ^ ((postdiv - 1) << 8)) & 0xff00,
        );
        wr(dev, SET + SSPCR1, sse);
        // spi_set_format(8, 0, 0)
        wr(dev, XOR + SSPCR0, (rd(dev, SSPCR0) ^ 7) & 0xcf);
        wr(dev, SET + SSPDMACR, 3);
        wr(dev, SET + SSPCR1, CR1_SSE);
    }

    /// One frame at the rate `spi_init(dev, 2, 3)` sets: 8 × 2 × 3.
    const FRAME: u64 = 48;

    fn select(dev: &Spi, index: u32, low: bool) -> SinkPin {
        let id = crate::core::wire::WireIdAllocator::new().alloc();
        let pin = Device::sink(dev, &format!("csn{index}"), &[id]).unwrap();
        pin.sink.set_level(id, pin.line, Level::from_bool(!low));
        pin
    }

    #[test]
    fn reset_values_and_the_identification_registers() {
        let (dev, _echo) = board(None);
        for (offset, value) in [
            (SSPCR0, 0),
            (SSPCR1, 0),
            (SSPDR, 0),
            (SSPSR, 0x3),
            (SSPCPSR, 0),
            (SSPIMSC, 0),
            (SSPRIS, 0x8),
            (SSPMIS, 0),
            (SSPICR, 0),
            (SSPDMACR, 0),
            (0x028, 0),
            (0x080, 0),
        ] {
            assert_eq!(rd(&dev, offset), value, "reset of {offset:#x}");
        }
        let ids: Vec<u32> = (0..8).map(|i| rd(&dev, 0xfe0 + 4 * i)).collect();
        assert_eq!(ids, IDS);
    }

    #[test]
    fn the_sdk_init_sequence_reads_back() {
        let (dev, _echo) = board(None);
        // 150 MHz / (2 * 75) = 1 MHz.
        spi_init(&dev, 2, 75);
        assert_eq!(rd(&dev, SSPCPSR), 2);
        assert_eq!(rd(&dev, SSPCR0), (74 << 8) | 7);
        assert_eq!(rd(&dev, SSPCR1), CR1_SSE);
        assert_eq!(rd(&dev, SSPDMACR), 3);
        // spi_set_baudrate again, enabled: SSE is put back.
        spi_init(&dev, 4, 10);
        assert_eq!(rd(&dev, SSPCR0), (9 << 8) | 7);
        assert_eq!(rd(&dev, SSPCR1), CR1_SSE);
        // Masks, and the prescaler's dead low bit.
        wr(&dev, SSPCPSR, 0xffff_ffff);
        assert_eq!(rd(&dev, SSPCPSR), 0xfe);
        wr(&dev, SSPCR1, 0xffff_ffff);
        assert_eq!(rd(&dev, SSPCR1), 0xf);
        wr(&dev, SSPIMSC, 0xffff_ffff);
        assert_eq!(rd(&dev, SSPIMSC), 0xf);
    }

    #[test]
    fn a_frame_takes_its_bit_times_and_the_next_follows_it() {
        let (dev, echo) = board(None);
        spi_init(&dev, 2, 3);
        let _pin = select(&dev, 0, true);
        assert_eq!(echo.take(), [Event::Select(true)]);
        wr(&dev, SSPDR, 0x11);
        wr(&dev, SSPDR, 0x22);
        // The first is shifting, the second waits.
        assert_eq!(echo.take(), [Event::Word(0x11)]);
        assert_eq!(rd(&dev, SSPSR), SR_BSY | SR_TNF);
        assert_eq!(Device::next_event_tick(&dev), Some(FRAME));
        tick(&dev, FRAME - 1);
        assert_eq!(rd(&dev, SSPSR) & SR_RNE, 0);
        tick(&dev, 1);
        assert_eq!(echo.take(), [Event::Word(0x22)]);
        assert_eq!(rd(&dev, SSPSR), SR_BSY | SR_RNE | SR_TNF | SR_TFE);
        assert_eq!(Device::next_event_tick(&dev), Some(2 * FRAME));
        // Catching up late does not stretch the second frame.
        tick(&dev, FRAME + 5);
        assert_eq!(rd(&dev, SSPSR), SR_RNE | SR_TNF | SR_TFE);
        assert_eq!(rd(&dev, SSPDR), 0xa5, "what the target held before");
        assert_eq!(rd(&dev, SSPDR), 0xee, "!0x11");
        assert_eq!(rd(&dev, SSPSR), SR_TNF | SR_TFE);
        assert_eq!(echo.take(), []);
    }

    #[test]
    fn the_tx_fifo_fills_and_a_write_to_a_full_one_is_dropped() {
        let (dev, _echo) = board(None);
        spi_init(&dev, 2, 3);
        // One shifting and eight queued.
        for n in 0..9 {
            assert_ne!(rd(&dev, SSPSR) & SR_TNF, 0);
            wr(&dev, SSPDR, n);
        }
        assert_eq!(rd(&dev, SSPSR) & SR_TNF, 0);
        wr(&dev, SSPDR, 0x99);
        // Nine frames in, nothing read: eight kept, one overrun.
        tick(&dev, 9 * FRAME);
        assert_eq!(rd(&dev, SSPSR), SR_RFF | SR_RNE | SR_TNF | SR_TFE);
        assert_eq!(rd(&dev, SSPRIS) & INT_ROR, INT_ROR);
        tick(&dev, FRAME);
        assert_eq!(rd(&dev, SSPSR) & SR_BSY, 0, "the tenth was never queued");
        // spi_write_blocking's epilogue.
        while rd(&dev, SSPSR) & SR_RNE != 0 {
            rd(&dev, SSPDR);
        }
        wr(&dev, SSPICR, INT_ROR);
        assert_eq!(rd(&dev, SSPRIS), INT_TX);
    }

    #[test]
    fn loopback_returns_what_was_sent_and_touches_no_target() {
        let (dev, echo) = board(Some(0));
        spi_init(&dev, 2, 3);
        wr(&dev, SET + SSPCR1, CR1_LBM);
        // 12-bit frames: the word is masked to the frame.
        wr(&dev, XOR + SSPCR0, (rd(&dev, SSPCR0) ^ 11) & 0xf);
        for word in [0x0abc, 0xf123] {
            wr(&dev, SSPDR, word);
        }
        tick(&dev, 2 * 12 * 6);
        assert_eq!(rd(&dev, SSPDR), 0xabc);
        assert_eq!(rd(&dev, SSPDR), 0x123);
        assert_eq!(echo.take(), []);
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{A, mux, probe};

    /// SPI0 on a bank: RX on GP16, CSn GP17, SCK GP18, TX GP19.
    fn on_pins(cs: Option<u8>) -> (Spi, Arc<Echo>, IoBank) {
        let io = io_bank0::with_pins(30);
        let (dev, echo) = board(cs);
        assert!(dev.attach(io.bank(), 0, None));
        assert!(!dev.attach(io.bank(), 0, None), "once");
        spi_init(&dev, 2, 3);
        (dev, echo, io)
    }

    fn exchange(dev: &Spi, word: u32) -> u32 {
        wr(dev, SSPDR, word);
        tick(dev, FRAME);
        rd(dev, SSPDR)
    }

    #[test]
    fn a_frame_reaches_the_bus_only_through_muxed_pins() {
        let (dev, echo, io) = on_pins(None);
        let bank = io.bank();
        let _cs = select(&dev, 0, true);
        echo.take();
        // Nothing muxed: the target is never clocked and RX is the OR of no
        // pins. The frame still takes its time.
        assert_eq!(exchange(&dev, 0x9f), 0);
        assert_eq!(echo.take(), []);
        for pin in [16, 18, 19] {
            mux(bank, pin, FUNCSEL_SPI);
        }
        assert_eq!(exchange(&dev, 0x9f), 0xa5);
        assert_eq!(echo.take(), [Event::Word(0x9f)]);
        // TX on no pin: the target is clocked and shifts in zeros.
        mux(bank, 19, 5);
        assert_eq!(exchange(&dev, 0x12), 0x60);
        assert_eq!(echo.take(), [Event::Word(0)]);
        mux(bank, 19, FUNCSEL_SPI);
        // RX on no pin: the target answers and nobody hears it.
        mux(bank, 16, 5);
        assert_eq!(exchange(&dev, 0x34), 0);
        assert_eq!(echo.take(), [Event::Word(0x34)]);
        // RX with its input buffer off is no pin either.
        mux(bank, 16, FUNCSEL_SPI);
        bank.pad_write(16, AliasOp::Clear, crate::dev::rp2::pins::PAD_IE);
        assert_eq!(exchange(&dev, 0x56), 0);
        bank.pad_write(16, AliasOp::Set, crate::dev::rp2::pins::PAD_IE);
        echo.take();
        // SCK on no pin — here with its pad's output disabled: nothing is
        // exchanged and RX reads its own pin, pulled down or held up.
        bank.pad_write(18, AliasOp::Set, crate::dev::rp2::pins::PAD_OD);
        assert_eq!(exchange(&dev, 0x78), 0);
        bank.set_external(16, Some(true));
        assert_eq!(exchange(&dev, 0x78), 0xff);
        assert_eq!(echo.take(), []);
    }

    #[test]
    fn the_pins_show_the_idle_levels_and_sspfss() {
        let (dev, echo, io) = on_pins(Some(0));
        let bank = io.bank();
        for pin in [16, 18, 19] {
            mux(bank, pin, FUNCSEL_SPI);
        }
        let level = |pin: u32| bank.inputs(A) & (1 << pin) != 0;
        // SSPFSS on no pin selects nothing.
        assert_eq!(exchange(&dev, 0x9f), 0xff);
        assert_eq!(echo.take(), []);
        mux(bank, 17, FUNCSEL_SPI);
        assert!(level(17) && !level(18) && !level(19), "CSn high, SCK and TX low");
        wr(&dev, SSPDR, 0x9f);
        assert!(!level(17), "low for the frame");
        tick(&dev, FRAME);
        assert!(level(17));
        assert_eq!(
            echo.take(),
            [Event::Select(true), Event::Word(0x9f), Event::Select(false)]
        );
        // Clock polarity is on the pin.
        wr(&dev, SET + SSPCR0, CR0_SPO);
        assert!(level(18));
        // A slave drives none of them.
        wr(&dev, SET + SSPCR1, CR1_MS);
        assert!(!level(17) && !level(18), "released to the pull-downs");
    }

    #[test]
    fn a_gpio_chip_select_frames_a_transfer() {
        let (dev, echo) = board(None);
        spi_init(&dev, 2, 3);
        let id = crate::core::wire::WireIdAllocator::new().alloc();
        let pin = Device::sink(&dev, "csn0", &[id]).unwrap();
        assert!(Device::sink(&dev, "csn8", &[id]).is_none());
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(echo.take(), []);
        pin.sink.set_level(id, pin.line, Level::Low);
        wr(&dev, SSPDR, 0x9f);
        wr(&dev, SSPDR, 0x00);
        tick(&dev, 2 * FRAME);
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(
            echo.take(),
            [
                Event::Select(true),
                Event::Word(0x9f),
                Event::Word(0x00),
                Event::Select(false)
            ]
        );
        // Deselected, the bus answers with the pull-up.
        wr(&dev, SSPDR, 0x55);
        tick(&dev, FRAME);
        rd(&dev, SSPDR);
        rd(&dev, SSPDR);
        assert_eq!(rd(&dev, SSPDR), 0xff);
        assert_eq!(echo.take(), []);
    }

    #[test]
    fn sspfss_pulses_between_frames_unless_sph_is_set() {
        let (dev, echo) = board(Some(0));
        spi_init(&dev, 2, 3);
        wr(&dev, SSPDR, 1);
        wr(&dev, SSPDR, 2);
        tick(&dev, 2 * FRAME);
        assert_eq!(
            echo.take(),
            [
                Event::Select(true),
                Event::Word(1),
                Event::Select(false),
                Event::Select(true),
                Event::Word(2),
                Event::Select(false),
            ]
        );
        wr(&dev, SET + SSPCR0, CR0_SPH);
        wr(&dev, SSPDR, 3);
        wr(&dev, SSPDR, 4);
        tick(&dev, FRAME);
        assert_eq!(
            echo.take(),
            [Event::Select(true), Event::Word(3), Event::Word(4)]
        );
        tick(&dev, FRAME);
        assert_eq!(echo.take(), [Event::Select(false)]);
    }

    /// A jumper: `from`'s level into `to`.
    fn jumper(io: &IoBank, from: &str, to: &str) -> Arc<crate::core::wire::Wire> {
        use crate::core::wire::{Wire, WireIdAllocator};
        let id = WireIdAllocator::new().alloc();
        let back = Device::sink(io, to, &[id]).expect("a pin is an input");
        let wire = Wire::builder()
            .source(id)
            .sink(back.sink, back.line)
            .build_shared();
        Device::connect(io, from, WireSource::new(Arc::clone(&wire), id))
            .expect("a pin is an output");
        wire
    }

    /// Advance the controllers and the bank to `target` the way the
    /// scheduler does — stopping at each one's next event — and call `look`
    /// after each stop.
    fn run_wired(devs: &[&Spi], io: &IoBank, target: u64, mut look: impl FnMut()) {
        loop {
            let next = devs
                .iter()
                .filter_map(|dev| Device::next_event_tick(*dev))
                .chain(Device::next_event_tick(io))
                .filter(|&at| at <= target)
                .min();
            let at = next.unwrap_or(target);
            for dev in devs {
                Device::advance_to(*dev, at);
            }
            Device::advance_to(io, at);
            look();
            if next.is_none() {
                break;
            }
        }
    }

    /// `spi_set_format(spi, 8, cpol, cpha, SPI_MSB_FIRST)`.
    fn set_mode(dev: &Spi, spo: bool, sph: bool) {
        let mode = if spo { CR0_SPO } else { 0 } | if sph { CR0_SPH } else { 0 };
        wr(dev, CLR + SSPCR1, CR1_SSE);
        wr(dev, XOR + SSPCR0, (rd(dev, SSPCR0) ^ (7 | mode)) & 0xcf);
        wr(dev, SET + SSPCR1, CR1_SSE);
    }

    #[test]
    fn a_pin_nobody_observes_shows_the_frame_to_a_read() {
        // GP16–23's raw interrupt word; GP18 is its third nibble.
        const INTR2: u64 = 0x238;
        const SCK_EDGES: u32 = 0b1100 << 8;
        let (dev, _echo, io) = on_pins(None);
        let bank = io.bank();
        for pin in 16..20 {
            mux(bank, pin, FUNCSEL_SPI);
        }
        set_mode(&dev, false, false);
        bank.write_reg(INTR2, u32::MAX, AliasOp::Write, A).unwrap();
        // Software polls SCK and TX through GPIO_IN, tick by tick, while
        // nothing at all is scheduled for them.
        wr(&dev, SSPDR, 0xa5);
        assert_eq!(Device::next_event_tick(&io), None);
        let (mut was, mut edges, mut bits) = (false, 0, 0u32);
        for t in 0..=FRAME {
            Device::advance_to(&io, t);
            let pins = bank.inputs(A);
            let sck = pins >> 18 & 1 != 0;
            if sck != was {
                edges += 1;
                if sck {
                    bits = (bits << 1) | (pins >> 19 & 1) as u32;
                }
                was = sck;
            }
        }
        assert_eq!(edges, 16, "two edges a bit");
        assert_eq!(bits, 0xa5);
        tick(&dev, FRAME);
        Device::advance_to(&io, FRAME + 1);
        assert_eq!(bank.inputs(A) >> 18 & 3, 0, "idle again");
        assert_eq!(bank.read_reg(INTR2, A).unwrap() & SCK_EDGES, SCK_EDGES);
        // A frame no read looked at still left its edges in INTR.
        bank.write_reg(INTR2, u32::MAX, AliasOp::Write, A).unwrap();
        assert_eq!(bank.read_reg(INTR2, A).unwrap() & SCK_EDGES, 0);
        wr(&dev, SSPDR, 0x3c);
        tick(&dev, 2 * FRAME);
        Device::advance_to(&io, 4 * FRAME);
        assert_eq!(bank.read_reg(INTR2, A).unwrap() & SCK_EDGES, SCK_EDGES);
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn an_observed_frame_is_its_clock_and_its_bits_in_all_four_modes() {
        for (spo, sph) in [(false, false), (false, true), (true, false), (true, true)] {
            let (dev, _echo, io) = on_pins(None);
            let bank = io.bank();
            for pin in 16..20 {
                mux(bank, pin, FUNCSEL_SPI);
            }
            set_mode(&dev, spo, sph);
            // Unobserved, the pins show the idle levels and no event is
            // asked of the bank.
            wr(&dev, SSPDR, 0x12);
            assert_eq!(Device::next_event_tick(&io), None);
            tick(&dev, FRAME);
            Device::advance_to(&io, FRAME);

            // Wires on SCK, TX and CSn: a logic analyser.
            let sck = probe(&io, "gpio18");
            let tx = probe(&io, "gpio19");
            let csn = probe(&io, "gpio17");
            assert_eq!(sck.high(), spo, "the clock idles at SPO");
            assert!(csn.high());
            wr(&dev, SSPDR, 0xa5);
            wr(&dev, SSPDR, 0x3c);
            assert!(!csn.high(), "SSPFSS falls with the frame");
            // Capture as a target would: on the edge away from idle with
            // SPH clear, on the edge back to it with SPH set. (With SPH set
            // the first edge is the write itself.)
            let (mut was, mut bits, mut edges) = (spo, Vec::new(), 0);
            let mut look = || {
                let now = sck.high();
                if now != was {
                    edges += 1;
                    if (now != spo) != sph {
                        bits.push(tx.high());
                    }
                    was = now;
                }
            };
            look();
            run_wired(&[&dev], &io, FRAME + 2 * FRAME + 10, &mut look);
            assert_eq!(edges, 32, "mode {spo}/{sph}: two edges a bit");
            let word = |bits: &[bool]| bits.iter().fold(0u32, |w, &b| (w << 1) | u32::from(b));
            assert_eq!(word(&bits[..8]), 0xa5, "mode {spo}/{sph}");
            assert_eq!(word(&bits[8..]), 0x3c, "mode {spo}/{sph}");
            assert_eq!(sck.high(), spo);
            assert!(csn.high(), "and SSPFSS rises after the last");
            assert_eq!(Device::next_event_tick(&io), None, "idle again");
        }
    }

    /// SPI0 the master and SPI1 a slave on one bank, jumpered: SCK GP18 to
    /// GP14, CSn GP17 to GP13, TX GP19 to RX GP12, and the slave's TX GP15
    /// to the master's RX GP16.
    fn master_and_slave(spo: bool, sph: bool) -> (Spi, Spi, IoBank, Vec<Arc<crate::core::wire::Wire>>) {
        let io = io_bank0::with_pins(30);
        let (master, _) = board(None);
        let (slave, _) = board(None);
        assert!(master.attach(io.bank(), 0, None));
        assert!(slave.attach(io.bank(), 1, None));
        for pin in 12..20 {
            mux(io.bank(), pin, FUNCSEL_SPI);
        }
        let wires = [("gpio18", "gpio14"), ("gpio17", "gpio13"), ("gpio19", "gpio12"), ("gpio15", "gpio16")]
            .map(|(from, to)| jumper(&io, from, to))
            .to_vec();
        spi_init(&master, 2, 3);
        set_mode(&master, spo, sph);
        // spi_init, spi_set_format, spi_set_slave(spi, true).
        spi_init(&slave, 2, 3);
        set_mode(&slave, spo, sph);
        wr(&slave, CLR + SSPCR1, CR1_SSE);
        wr(&slave, SET + SSPCR1, CR1_MS);
        wr(&slave, SET + SSPCR1, CR1_SSE);
        (master, slave, io, wires)
    }

    #[test]
    fn a_slave_answers_a_master_bit_for_bit_over_jumpers() {
        for (spo, sph) in [(false, false), (true, true), (false, true), (true, false)] {
            let (master, slave, io, _wires) = master_and_slave(spo, sph);
            assert!(io.bank().pin_level(13), "deselected");
            assert_eq!(rd(&slave, SSPSR), SR_TNF | SR_TFE);
            // What the slave will say, queued before it is asked.
            for word in [0x81, 0x42, 0x24] {
                wr(&slave, SSPDR, word);
            }
            assert_eq!(rd(&slave, SSPSR) & SR_TFE, 0, "waiting in its FIFO");
            for word in [0x0f, 0xf0, 0x5a] {
                wr(&master, SSPDR, word);
            }
            run_wired(&[&master, &slave], &io, 3 * FRAME + 10, || {});
            for (mine, theirs) in [(0x81, 0x0f), (0x42, 0xf0), (0x24, 0x5a)] {
                assert_eq!(rd(&master, SSPDR), mine, "mode {spo}/{sph}: the master read");
                assert_eq!(rd(&slave, SSPDR), theirs, "mode {spo}/{sph}: the slave read");
            }
            assert_eq!(rd(&master, SSPSR), SR_TNF | SR_TFE);
            assert_eq!(rd(&slave, SSPSR), SR_TNF | SR_TFE);
            assert!(io.bank().pin_level(13), "deselected again");

            // With nothing queued the slave sends zeros, and still receives.
            wr(&master, SSPDR, 0x77);
            run_wired(&[&master, &slave], &io, 5 * FRAME, || {});
            assert_eq!(rd(&master, SSPDR), 0);
            assert_eq!(rd(&slave, SSPDR), 0x77);
        }
    }

    #[test]
    fn a_slave_overruns_and_keeps_what_it_had() {
        let (master, slave, io, _wires) = master_and_slave(false, true);
        let mut at = 0;
        for word in 0..9 {
            wr(&master, SSPDR, 0x10 + word);
            at += FRAME + 4;
            run_wired(&[&master, &slave], &io, at, || {});
            let _ = rd(&master, SSPDR);
        }
        assert_ne!(rd(&slave, SSPRIS) & INT_ROR, 0, "a ninth word into eight");
        assert_eq!(rd(&slave, SSPSR) & SR_RFF, SR_RFF);
        for word in 0..8 {
            assert_eq!(rd(&slave, SSPDR), 0x10 + word);
        }
    }

    #[test]
    fn a_snapshot_resumes_a_wired_frame_and_a_slave_mid_word() {
        let (master, slave, io, _wires) = master_and_slave(false, false);
        wr(&slave, SSPDR, 0xc3);
        wr(&master, SSPDR, 0x96);
        run_wired(&[&master, &slave], &io, FRAME / 2 + 1, || {});
        for (dev, name) in [(&master, "master"), (&slave, "slave")] {
            let (restored, _) = board(None);
            crate::dev::rp2::round_trip(dev, &restored);
            let before = dev.shared.state.lock().clone();
            let after = restored.shared.state.lock().clone();
            assert_eq!(before, after, "{name}");
        }
        let frame = master.shared.state.lock().frame.expect("in flight");
        assert!(frame.wire.is_some() && frame.rx_pin);
        assert_eq!((frame.taken, frame.sampled), (4, 0xc));
        assert_eq!(slave.shared.state.lock().slave.count, 4);
        run_wired(&[&master, &slave], &io, 2 * FRAME, || {});
        assert_eq!(rd(&master, SSPDR), 0xc3);
        assert_eq!(rd(&slave, SSPDR), 0x96);
    }

    #[test]
    fn interrupts_follow_the_fifos_and_the_receive_timeout() {
        let (dev, _echo) = board(None);
        let (_wire, irq) = watch(&dev, IRQ_PIN);
        spi_init(&dev, 2, 3);
        assert!(!irq.is_high());
        wr(&dev, SSPIMSC, INT_RX | INT_RT | INT_ROR);
        for n in 0..3 {
            wr(&dev, SSPDR, n);
        }
        tick(&dev, 3 * FRAME);
        assert_eq!(rd(&dev, SSPRIS), INT_TX);
        assert!(!irq.is_high());
        // 32 bit periods of nothing with data waiting.
        assert_eq!(Device::next_event_tick(&dev), Some(3 * FRAME + 32 * 6));
        tick(&dev, 32 * 6);
        assert_eq!(rd(&dev, SSPMIS), INT_RT);
        assert!(irq.is_high());
        wr(&dev, SSPICR, INT_RT);
        assert!(!irq.is_high());
        // A fourth frame reaches half full.
        wr(&dev, SSPDR, 3);
        tick(&dev, FRAME);
        assert_eq!(rd(&dev, SSPMIS), INT_RX);
        assert!(irq.is_high());
        rd(&dev, SSPDR);
        assert!(!irq.is_high());
        // The timeout again, cleared this time by emptying the FIFO.
        tick(&dev, 32 * 6);
        assert_eq!(rd(&dev, SSPMIS), INT_RT);
        for _ in 0..3 {
            rd(&dev, SSPDR);
        }
        assert_eq!(rd(&dev, SSPRIS), INT_TX);
        // TXIM on an idle controller interrupts at once; five queued frames
        // put the FIFO above half.
        wr(&dev, SSPIMSC, INT_TX);
        assert!(irq.is_high());
        for n in 0..6 {
            wr(&dev, SSPDR, n);
        }
        assert!(!irq.is_high());
        tick(&dev, FRAME);
        assert!(irq.is_high());
    }

    #[test]
    fn the_dma_requests_are_levels_gated_by_sspdmacr() {
        let (dev, _echo) = board(None);
        let (_tx_wire, tx) = watch(&dev, TX_DREQ_PIN);
        let (_rx_wire, rx) = watch(&dev, RX_DREQ_PIN);
        assert!(!tx.is_high() && !rx.is_high());
        spi_init(&dev, 2, 3);
        assert!(tx.is_high() && !rx.is_high());
        for n in 0..9 {
            wr(&dev, SSPDR, n);
        }
        assert!(!tx.is_high(), "the TX FIFO is full");
        tick(&dev, FRAME);
        assert!(tx.is_high() && rx.is_high());
        wr(&dev, CLR + SSPDMACR, DMACR_RXDMAE);
        assert!(!rx.is_high());
        wr(&dev, SET + SSPDMACR, DMACR_RXDMAE);
        rd(&dev, SSPDR);
        assert!(!rx.is_high());
    }

    #[test]
    fn debug_and_alias_accesses_do_not_pop_the_receive_fifo() {
        let (dev, _echo) = board(None);
        spi_init(&dev, 2, 3);
        wr(&dev, SET + SSPCR1, CR1_LBM);
        wr(&dev, SSPDR, 0x42);
        tick(&dev, FRAME);
        assert_eq!(dev.shared.read_reg(SSPDR, MemAttrs::DEBUG).unwrap(), 0x42);
        assert_ne!(rd(&dev, SSPSR) & SR_RNE, 0);
        // The interposer reads SSPDR before it writes it; that read peeks.
        wr(&dev, SET + SSPDR, 0x01);
        tick(&dev, FRAME);
        assert_eq!(rd(&dev, SSPDR), 0x42);
        assert_eq!(rd(&dev, SSPDR), 0x43, "0x42 | 0x01 went out");
        assert_eq!(
            dev.shared
                .write_reg(SSPCR1, 0, AliasOp::Write, MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(rd(&dev, SSPCR1), CR1_SSE | CR1_LBM);
        // SSPICR through SET clears; through CLR it clears nothing.
        for n in 0..10 {
            wr(&dev, SSPDR, n);
        }
        tick(&dev, 10 * FRAME);
        assert_ne!(rd(&dev, SSPRIS) & INT_ROR, 0);
        wr(&dev, CLR + SSPICR, INT_ROR);
        assert_ne!(rd(&dev, SSPRIS) & INT_ROR, 0);
        wr(&dev, SET + SSPICR, INT_ROR);
        assert_eq!(rd(&dev, SSPRIS) & INT_ROR, 0);
    }

    #[test]
    fn slave_mode_and_a_disabled_port_start_nothing() {
        let (dev, echo) = board(Some(0));
        spi_init(&dev, 2, 3);
        wr(&dev, CLR + SSPCR1, CR1_SSE);
        wr(&dev, SSPDR, 1);
        tick(&dev, 10 * FRAME);
        assert_eq!(rd(&dev, SSPSR), SR_BSY | SR_TNF, "queued, not sent");
        wr(&dev, SSPCR1, CR1_SSE | CR1_MS);
        tick(&dev, 10 * FRAME);
        assert_eq!(echo.take(), []);
        wr(&dev, SSPCR1, CR1_SSE);
        assert_eq!(echo.take(), [Event::Select(true), Event::Word(1)]);
    }

    #[test]
    fn a_snapshot_round_trips_mid_frame() {
        let (saved, _echo) = board(None);
        spi_init(&saved, 2, 3);
        let _pin = select(&saved, 0, true);
        wr(&saved, SSPIMSC, INT_RX);
        for n in 0..4 {
            wr(&saved, SSPDR, 0x10 + n);
        }
        tick(&saved, FRAME + 7);
        let (restored, echo) = board(None);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        let after = restored.shared.state.lock().clone();
        assert_eq!(before, after, "identical state");
        assert_eq!(restored.bus().selected(), Some(ChipSelect(0)));
        assert_eq!(echo.take(), [], "a restored select is not an edge");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        for dev in [&saved, &restored] {
            tick(dev, 3 * FRAME);
            assert_eq!(rd(dev, SSPSR), SR_RNE | SR_TNF | SR_TFE);
            assert_eq!(rd(dev, SSPDR), 0xa5);
        }
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(rd(&restored, SSPSR), 0x3);
        assert_eq!(rd(&restored, SSPCR1), 0);
    }


    #[test]
    fn the_resets_line_abandons_the_frame_and_restores_the_registers() {
        use crate::dev::rp2::resetin::testkit as line;

        let (dev, echo) = board(Some(0));
        let (_wi, irq) = watch(&dev, IRQ_PIN);
        let (_wt, tx) = watch(&dev, TX_DREQ_PIN);
        let pin = line::released(&dev);
        spi_init(&dev, 2, 3);
        wr(&dev, SSPIMSC, 0x8);
        wr(&dev, SSPDR, 0x11);
        wr(&dev, SSPDR, 0x22);
        tick(&dev, FRAME / 2);
        assert_eq!(echo.take(), [Event::Select(true), Event::Word(0x11)]);
        assert!(irq.is_high() && tx.is_high());

        // `reset_block(RESET_SPI0)`, half-way through a frame.
        line::set(&pin, true);
        assert_eq!(echo.take(), [Event::Select(false)], "SSPFSS is released");
        assert!(!irq.is_high() && !tx.is_high());
        assert_eq!(Device::next_event_tick(&dev), None, "no frame in flight");
        assert_eq!(line::rd(&dev, SSPSR), 0, "a held block reads zero");
        assert_eq!(line::rd(&dev, 0xfe0), 0, "the identification too");
        line::wr(&dev, SSPDR, 0x33);
        tick(&dev, 4 * FRAME);
        assert_eq!(echo.take(), [], "and sends nothing");

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &board(None).0);
        assert_eq!(rd(&dev, SSPSR), 0x3);
        assert_eq!(rd(&dev, SSPCPSR), 0);
        // The bus and its target are still there: `spi_init` and a transfer.
        spi_init(&dev, 2, 3);
        wr(&dev, SSPDR, 0x44);
        tick(&dev, FRAME);
        assert_eq!(
            echo.take(),
            [Event::Select(true), Event::Word(0x44), Event::Select(false)]
        );
        assert_eq!(rd(&dev, SSPDR), 0xee, "what the target held: !0x11");
    }
