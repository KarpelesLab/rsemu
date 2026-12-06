    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    fn read(dev: &Pwm, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Pwm, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Pwm, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    fn slice(n: u64, reg: u64) -> u64 {
        n * SLICE_BYTES + reg
    }

    /// Counts the rising edges a wire delivers.
    #[derive(Debug, Default)]
    struct Edges(crate::core::sync::AtomicU32);

    impl crate::core::wire::WireSink for Edges {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            if level.is_high() {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    #[test]
    fn a_wrap_a_dma_channel_waits_on_is_an_event_and_a_pulse() {
        use crate::core::device::Export;
        use crate::core::wire::{Wire, WireIdAllocator, WireSink};
        use crate::dev::rp2::dma::Dma;
        let dev = Pwm::default();
        let dma = Dma::default();
        let Some(Export::Opaque(demand)) = Device::export(&dma, PULSE_DEMAND) else {
            panic!("a DMA controller publishes its demand");
        };
        dev.attach_demand(demand.downcast::<PulseDemand>().unwrap());
        let edges = Arc::new(Edges::default());
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&edges) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect("dreq1", WireSource::new(wire, id)).unwrap();
        // Slice 1 wraps every 100 cycles, and nobody is waiting on it: no
        // event, and its request is quiet.
        write(&dev, slice(1, TOP), 99);
        write(&dev, SET + slice(1, CSR), CSR_EN);
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 1000);
        assert_eq!(edges.0.load(Ordering::Relaxed), 0);
        // A channel paced by DREQ_PWM_WRAP1 (33) is triggered: the next wrap
        // is an event, and each wrap a pulse.
        let region = dma.region("").unwrap();
        let crate::core::space::RegionKind::Io(regs) = region.kind() else {
            panic!("an I/O region");
        };
        let w = |offset: u64, value: u32| {
            regs.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };
        w(0x08, 4);
        w(0x0c, 1 | (33 << 17));
        let now = Device::current_tick(&dev);
        assert_eq!(Device::next_event_tick(&dev), Some(now + 100));
        run(&dev, 100);
        assert_eq!(edges.0.load(Ordering::Relaxed), 1);
        run(&dev, 250);
        assert_eq!(edges.0.load(Ordering::Relaxed), 3, "one a wrap");
    }

    #[test]
    fn the_sdk_sequence_counts_wraps_exactly() {
        let dev = Pwm::default();
        let (_w0, irq0) = watch(&dev, "irq0");
        let (_w1, irq1) = watch(&dev, "irq1");
        // `pwm_set_clkdiv_int_frac4(1, 100, 0)`, `pwm_set_wrap(1, 14999)`,
        // `pwm_set_chan_level(1, A, 7500)`, `pwm_set_irq_enabled(1, true)`.
        write(&dev, slice(1, DIV), 100 << 4);
        write(&dev, slice(1, TOP), 14999);
        write(&dev, slice(1, CC), 7500);
        write(&dev, SET + IRQ0_INTE, 1 << 1);
        assert_eq!(Device::next_event_tick(&dev), None, "not enabled yet");
        write(&dev, SET + slice(1, CSR), CSR_EN);
        assert_eq!(read(&dev, EN), 1 << 1);
        assert_eq!(dev.period_sixteenths(1), Some(15000 * 100 * 16));
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 1_500_000)
        );
        run(&dev, 750_000 - 1);
        assert_eq!(read(&dev, slice(1, CTR)), 7499);
        assert_eq!(dev.output(1, Channel::A), Some(true));
        run(&dev, 1);
        assert_eq!(read(&dev, slice(1, CTR)), 7500);
        assert_eq!(dev.output(1, Channel::A), Some(false));
        run(&dev, 750_000 - 1);
        assert!(!irq0.is_high(), "one cycle short");
        run(&dev, 1);
        assert!(irq0.is_high() && !irq1.is_high());
        assert_eq!(read(&dev, slice(1, CTR)), 0);
        assert_eq!(read(&dev, INTR), 1 << 1);
        assert_eq!(read(&dev, IRQ0_INTS), 1 << 1);
        assert_eq!(read(&dev, IRQ1_INTS), 0);
        // Unacknowledged, later wraps are not events but are still counted.
        assert_eq!(Device::next_event_tick(&dev), None);
        run(&dev, 3 * 1_500_000);
        assert_eq!(dev.wraps(1), Some(4));
        // `pwm_clear_irq`: a plain write of the bit.
        write(&dev, INTR, 1 << 1);
        assert!(!irq0.is_high());
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 1_500_000)
        );
        // And through the CLR alias, exactly that bit.
        write(&dev, SET + IRQ0_INTF, 0b101);
        run(&dev, 1_500_000);
        assert_eq!(read(&dev, INTR), 1 << 1);
        write(&dev, CLR + INTR, 1 << 1);
        assert_eq!(read(&dev, INTR), 0);
        assert!(!irq0.is_high(), "the forced bits are not enabled");
    }

    #[test]
    fn a_fractional_divider_is_a_delta_sigma() {
        let dev = Pwm::default();
        // 2.5: enables 3, 2, 3, 2 … cycles apart.
        write(&dev, slice(0, DIV), (2 << 4) | 8);
        write(&dev, slice(0, CSR), CSR_EN);
        let mut seen = Vec::new();
        for _ in 0..10 {
            run(&dev, 1);
            seen.push(read(&dev, slice(0, CTR)));
        }
        assert_eq!(seen, [0, 0, 1, 1, 2, 2, 2, 3, 3, 4]);
        // An INT of zero is 256.
        write(&dev, slice(2, DIV), 0);
        write(&dev, slice(2, CSR), CSR_EN);
        run(&dev, 255);
        assert_eq!(read(&dev, slice(2, CTR)), 0);
        run(&dev, 1);
        assert_eq!(read(&dev, slice(2, CTR)), 1);
    }

    #[test]
    fn phase_correct_counts_up_dwells_and_comes_back() {
        let dev = Pwm::default();
        let (_w, irq1) = watch(&dev, "irq1");
        write(&dev, slice(3, TOP), 3);
        write(&dev, slice(3, CC), 2 << 16);
        write(&dev, IRQ1_INTE, 1 << 3);
        write(&dev, slice(3, CSR), CSR_EN | CSR_PH_CORRECT | CSR_B_INV);
        assert_eq!(dev.period_sixteenths(3), Some(8 * 16));
        let mut seen = Vec::new();
        for _ in 0..9 {
            run(&dev, 1);
            seen.push(read(&dev, slice(3, CTR)));
        }
        assert_eq!(seen, [1, 2, 3, 3, 2, 1, 0, 0, 1]);
        assert!(irq1.is_high(), "the 0 to 0 transition");
        assert_eq!(dev.wraps(3), Some(1));
        // B is inverted: low below the compare value.
        assert_eq!(dev.output(3, Channel::B), Some(false));
        assert_eq!(dev.compare(3, Channel::B), Some(2));
        assert_eq!(dev.output(12, Channel::A), None);
    }

    #[test]
    fn top_and_cc_are_latched_at_the_wrap() {
        let dev = Pwm::default();
        write(&dev, slice(0, TOP), 9);
        write(&dev, slice(0, CSR), CSR_EN);
        run(&dev, 5);
        // Written mid-period: the counter still runs to the old TOP.
        write(&dev, slice(0, TOP), 3);
        write(&dev, slice(0, CC), 2);
        assert_eq!(read(&dev, slice(0, TOP)), 3);
        assert_eq!(dev.compare(0, Channel::A), Some(0));
        run(&dev, 4);
        assert_eq!(read(&dev, slice(0, CTR)), 9);
        run(&dev, 1);
        assert_eq!(read(&dev, slice(0, CTR)), 0);
        assert_eq!(dev.compare(0, Channel::A), Some(2));
        run(&dev, 4);
        assert_eq!(read(&dev, slice(0, CTR)), 0, "and now to the new one");
        assert_eq!(dev.wraps(0), Some(2));
        // A counter written above TOP goes the long way round.
        write(&dev, slice(0, CTR), 0xfffe);
        run(&dev, 2);
        assert_eq!(read(&dev, slice(0, CTR)), 0);
        assert_eq!(dev.wraps(0), Some(2));
        run(&dev, 4);
        assert_eq!(dev.wraps(0), Some(3));
    }

    #[test]
    fn the_global_enable_starts_slices_in_step_and_phase_can_be_nudged() {
        let dev = Pwm::default();
        write(&dev, slice(4, DIV), 4 << 4);
        write(&dev, slice(5, DIV), 4 << 4);
        write(&dev, SET + EN, 0b11 << 4);
        assert_eq!(read(&dev, slice(4, CSR)) & CSR_EN, 1);
        run(&dev, 40);
        assert_eq!(read(&dev, slice(4, CTR)), 10);
        assert_eq!(read(&dev, slice(5, CTR)), 10);
        write(&dev, SET + slice(4, CSR), CSR_PH_ADV);
        write(&dev, SET + slice(5, CSR), CSR_PH_RET);
        assert_eq!(read(&dev, slice(4, CSR)) & (CSR_PH_ADV | CSR_PH_RET), 0);
        assert_eq!(read(&dev, slice(4, CTR)), 11);
        run(&dev, 4);
        assert_eq!(read(&dev, slice(4, CTR)), 12);
        assert_eq!(read(&dev, slice(5, CTR)), 10, "one enable was deleted");
        run(&dev, 4);
        assert_eq!(read(&dev, slice(5, CTR)), 11);
        // The gated modes have no pin to open them.
        write(&dev, slice(4, CSR), CSR_EN | (1 << 4));
        assert_eq!(read(&dev, slice(4, CTR)), 13);
        run(&dev, 100);
        assert_eq!(read(&dev, slice(4, CTR)), 13);
        write(&dev, CLR + EN, 0b11 << 4);
        assert_eq!(read(&dev, EN), 0);
    }

    #[test]
    fn a_debug_access_advances_nothing_and_a_debug_write_is_refused() {
        let dev = Pwm::default();
        write(&dev, slice(0, CSR), CSR_EN);
        run(&dev, 7);
        assert_eq!(dev.regs.read_reg(slice(0, CTR), MemAttrs::DEBUG).unwrap(), 7);
        assert!(
            dev.regs
                .write_reg(INTR, 1, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(read(&dev, 0x110), 0, "a hole");
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{A, mux, probe};

    fn on_pins() -> (Pwm, IoBank) {
        let io = io_bank0::with_pins(30);
        let dev = Pwm::default();
        assert!(dev.attach(io.bank()));
        assert!(!dev.attach(io.bank()), "once");
        (dev, io)
    }

    /// Slice 5 — GP10 is its A, GP11 its B — with a period of 100 counts,
    /// A high for 25 of them and B for 75.
    fn quarter(dev: &Pwm, csr: u32) {
        write(dev, slice(5, TOP), 99);
        write(dev, slice(5, CC), (75 << 16) | 25);
        write(dev, slice(5, CSR), csr);
    }

    #[test]
    fn an_unobserved_output_is_the_level_of_the_instant_it_is_read() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        quarter(&dev, 0);
        mux(bank, 10, FUNCSEL_PWM);
        mux(bank, 11, FUNCSEL_PWM);
        let pins = |io: &IoBank| (io.bank().inputs(A) >> 10) & 3;
        // Stopped at zero, below both compare values.
        assert_eq!(pins(&io), 0b11);
        write(&dev, SET + slice(5, CSR), CSR_EN);
        for (ticks, level) in [(24, 0b11), (1, 0b10), (49, 0b10), (1, 0b00), (25, 0b11)] {
            run(&dev, ticks);
            assert_eq!(pins(&io), level, "at {}", Device::current_tick(&dev));
        }
        // Nothing was scheduled for it: nobody is watching the pins.
        assert_eq!(Device::next_event_tick(&io), None);
        // Inverted, and a stopped slice holds where it stopped.
        write(&dev, SET + slice(5, CSR), CSR_A_INV);
        assert_eq!(pins(&io), 0b10);
        run(&dev, 30);
        write(&dev, CLR + slice(5, CSR), CSR_EN);
        run(&dev, 500);
        assert_eq!(read(&dev, slice(5, CTR)), 30);
        assert_eq!(pins(&io), 0b11, "A inverted and past its compare; B below its");
        // Only a pin that selects the function shows it.
        mux(bank, 10, 5);
        assert_eq!(pins(&io), 0b10);
    }

    #[test]
    fn an_observed_output_gets_each_edge_on_its_own_cycle() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        mux(bank, 10, FUNCSEL_PWM);
        let pin = probe(&io, "gpio10");
        quarter(&dev, CSR_EN);
        assert!(pin.high());
        // Free-running at a divisor of 1: down at 25, up at the wrap.
        for edge in [25u64, 100, 125, 200] {
            assert_eq!(Device::next_event_tick(&io), Some(edge));
            Device::advance_to(&io, edge - 1);
            let before = pin.high();
            Device::advance_to(&io, edge);
            assert_ne!(pin.high(), before, "an edge at {edge}");
        }
        assert!(pin.high());
        // A divisor of 2.5: 25 counts are 62.5 cycles, so the edge is on
        // the 63rd.
        write(&dev, slice(5, CSR), 0);
        write(&dev, slice(5, CTR), 0);
        write(&dev, slice(5, DIV), (2 << 4) | 8);
        Device::advance_to(&dev, 200);
        write(&dev, slice(5, CSR), CSR_EN);
        assert_eq!(Device::next_event_tick(&io), Some(263));
        // Phase-correct: down at 25 on the way up, up again at 24 on the way
        // down, which is 150 counts later.
        write(&dev, slice(5, CSR), 0);
        write(&dev, slice(5, CTR), 0);
        write(&dev, slice(5, DIV), 1 << 4);
        write(&dev, slice(5, CSR), CSR_EN | CSR_PH_CORRECT);
        let start = Device::current_tick(&io).max(Device::current_tick(&dev));
        assert!(pin.high());
        for (edge, level) in [(25, false), (175, true), (225, false), (375, true)] {
            assert_eq!(Device::next_event_tick(&io), Some(start + edge));
            Device::advance_to(&io, start + edge);
            assert_eq!(pin.high(), level, "at {edge}");
        }
        // A compare value of zero never rises: no event is owed.
        write(&dev, slice(5, CSR), 0);
        write(&dev, slice(5, CC), 0);
        write(&dev, slice(5, CSR), CSR_EN);
        assert!(!pin.high());
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn intr_latches_every_edge_of_an_output_nobody_observes() {
        // GP8–15's raw interrupt word; GP10 is its third nibble.
        const INTR1: u64 = 0x234;
        const FELL: u32 = 0b0100 << 8;
        const ROSE: u32 = 0b1000 << 8;
        let (dev, io) = on_pins();
        let bank = io.bank();
        quarter(&dev, 0);
        mux(bank, 10, FUNCSEL_PWM);
        let intr = || bank.read_reg(INTR1, A).unwrap() & (FELL | ROSE);
        let ack = || {
            bank.write_reg(INTR1, FELL | ROSE, AliasOp::Write, A)
                .unwrap();
        };
        ack();
        write(&dev, slice(5, CSR), CSR_EN);
        let both = |t: u64| {
            Device::advance_to(&io, t);
            Device::advance_to(&dev, t);
        };
        // High until 25, low until the wrap at 100.
        both(10);
        assert_eq!(intr(), 0);
        both(30);
        assert_eq!(intr(), FELL, "the fall at 25");
        ack();
        both(99);
        assert_eq!(intr(), 0);
        both(101);
        assert_eq!(intr(), ROSE, "the rise at 100");
        // A pulse entirely between two reads: down at 125, up at 200.
        ack();
        both(201);
        assert_eq!(intr(), FELL | ROSE);
        // The slices moving on first say nothing of the edges they made:
        // the bank was told of them before they went.
        ack();
        Device::advance_to(&dev, 230);
        Device::advance_to(&io, 230);
        assert_eq!(intr(), FELL);
        // Nothing was scheduled for any of it.
        assert_eq!(Device::next_event_tick(&io), None);
        // Many periods later, both, and the pin's level as it is.
        ack();
        both(100_000 + 50);
        assert_eq!(intr(), FELL | ROSE);
        assert_eq!(bank.inputs(A) >> 10 & 1, 0, "low from 25 to 100");
    }

    #[test]
    fn the_b_input_is_seen_through_its_synchroniser() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        mux(bank, 13, FUNCSEL_PWM);
        // Level-sensitive, both standing on tick 100 when the pin rises.
        write(&dev, slice(6, CSR), CSR_EN | (1 << 4));
        Device::advance_to(&io, 100);
        Device::advance_to(&dev, 100);
        bank.set_external(13, Some(true));
        Device::advance_to(&dev, 110);
        assert_eq!(
            read(&dev, slice(6, CTR)),
            10 - B_SYNC_CYCLES as u32,
            "counting from two cycles after the edge"
        );
        // And it stops two cycles after the pin falls.
        Device::advance_to(&io, 110);
        bank.set_external(13, Some(false));
        Device::advance_to(&dev, 200);
        assert_eq!(read(&dev, slice(6, CTR)), 10);
        // An edge-counting slice counts the edge, two cycles on.
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, CSR), CSR_EN | (2 << 4));
        Device::advance_to(&io, 300);
        Device::advance_to(&dev, 300);
        bank.set_external(13, Some(true));
        assert_eq!(Device::current_tick(&dev), 300 + B_SYNC_CYCLES);
        assert_eq!(read(&dev, slice(6, CTR)), 1);
    }

    #[test]
    fn the_b_pin_gates_and_clocks_the_counter() {
        let (dev, io) = on_pins();
        let bank = io.bank();
        // Slice 6's B is on GP13 and on GP29.
        mux(bank, 13, FUNCSEL_PWM);
        mux(bank, 29, FUNCSEL_PWM);
        // Level-sensitive: the divider runs while B is high.
        write(&dev, slice(6, CSR), CSR_EN | (1 << 4));
        run(&dev, 1000);
        assert_eq!(read(&dev, slice(6, CTR)), 0, "B is low");
        assert_eq!(bank.function(FUNCSEL_PWM).levels().1 & (1 << 13), 0, "B is an input");
        bank.set_external(13, Some(true));
        run(&dev, 1000);
        assert_eq!(read(&dev, slice(6, CTR)), 1000);
        // The OR of the pins that select it.
        bank.set_external(29, Some(true));
        bank.set_external(13, Some(false));
        run(&dev, 500);
        assert_eq!(read(&dev, slice(6, CTR)), 1500);
        bank.set_external(29, Some(false));
        run(&dev, 500);
        assert_eq!(read(&dev, slice(6, CTR)), 1500);
        // pico-examples' measure_duty_cycle: a divisor of 100.
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, DIV), 100 << 4);
        write(&dev, slice(6, CSR), CSR_EN | (1 << 4));
        for _ in 0..10 {
            bank.set_external(13, Some(true));
            run(&dev, 2500);
            bank.set_external(13, Some(false));
            run(&dev, 7500);
        }
        assert_eq!(read(&dev, slice(6, CTR)), 250);

        // Edge-sensitive: one count an edge, through the divider.
        let pulse = |n: u32| {
            for _ in 0..n {
                bank.set_external(13, Some(true));
                bank.set_external(13, Some(false));
            }
        };
        for (mode, div, edges, counted) in [(2u32, 1u32, 7u32, 7u32), (3, 1, 5, 5), (2, 2, 7, 3)] {
            write(&dev, slice(6, CSR), 0);
            write(&dev, slice(6, CTR), 0);
            write(&dev, slice(6, DIV), div << 4);
            write(&dev, slice(6, CSR), CSR_EN | (mode << 4));
            pulse(edges);
            run(&dev, 10_000);
            assert_eq!(read(&dev, slice(6, CTR)), counted, "mode {mode} / {div}");
        }
        // An edge that wraps the counter raises the interrupt.
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, DIV), 1 << 4);
        write(&dev, slice(6, TOP), 2);
        write(&dev, IRQ0_INTE, 1 << 6);
        write(&dev, slice(6, CSR), CSR_EN | (2 << 4));
        pulse(2);
        assert!(!irq0.is_high());
        pulse(1);
        assert!(irq0.is_high());
        // A pin whose input buffer is off is not listened to.
        write(&dev, slice(6, CSR), 0);
        write(&dev, slice(6, CTR), 0);
        write(&dev, slice(6, TOP), 0xffff);
        write(&dev, slice(6, CSR), CSR_EN | (2 << 4));
        bank.pad_write(13, AliasOp::Clear, crate::dev::rp2::pins::PAD_IE);
        pulse(3);
        assert_eq!(read(&dev, slice(6, CTR)), 0);
    }

    #[test]
    fn a_snapshot_keeps_the_b_input() {
        let (saved, io) = on_pins();
        mux(io.bank(), 13, FUNCSEL_PWM);
        io.bank().set_external(13, Some(true));
        write(&saved, slice(6, CSR), CSR_EN | (1 << 4));
        run(&saved, 100);
        let restored = Pwm::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        run(&restored, 50);
        assert_eq!(read(&restored, slice(6, CTR)), 150, "still gated open");
    }

    #[test]
    fn a_snapshot_mid_period_wraps_on_the_same_cycle() {
        let saved = Pwm::default();
        write(&saved, slice(7, DIV), (3 << 4) | 5);
        write(&saved, slice(7, TOP), 999);
        write(&saved, slice(7, CC), 0x0123_0456);
        write(&saved, IRQ0_INTE, 1 << 7);
        write(&saved, IRQ1_INTF, 1 << 2);
        write(&saved, slice(7, CSR), CSR_EN | CSR_PH_CORRECT);
        run(&saved, 1234);
        write(&saved, slice(7, TOP), 499);

        let restored = Pwm::default();
        let (_w, irq0) = watch(&restored, "irq0");
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::RESET);
        let at = Device::next_event_tick(&saved).unwrap();
        assert_eq!(Device::next_event_tick(&restored), Some(at));
        // 2000 counts of 53/16 cycles.
        assert_eq!(at, (2000u64 * 53).div_ceil(16));
        Device::advance_to(&restored, at - 1);
        assert!(!irq0.is_high());
        Device::advance_to(&restored, at);
        assert!(irq0.is_high());
        assert_eq!(restored.period_sixteenths(7), Some(1000 * 53));
    }

    #[test]
    fn a_reset_and_the_class() {
        let dev = Pwm::default();
        let (_w, irq0) = watch(&dev, "irq0");
        write(&dev, IRQ0_INTE, 1);
        write(&dev, IRQ0_INTF, 1);
        assert!(irq0.is_high());
        Device::reset(&dev, ResetKind::Warm);
        assert!(!irq0.is_high());
        assert_eq!(read(&dev, slice(11, TOP)), 0xffff);
        assert_eq!(read(&dev, slice(11, DIV)), DIV_RESET);

        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let made = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(made.is_lazy());
        assert!(made.region("regs").is_some());
        let schema = &schemas()[0];
        assert_eq!(schema.port_named("irq1").map(|p| p.dir), Some(PortDir::Out));
        assert!(schema.port_named("irq2").is_none());
    }


    #[test]
    fn the_resets_line_stops_every_slice_and_restores_the_registers() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Pwm::default();
        let (_w0, irq0) = watch(&dev, "irq0");
        let pin = line::released(&dev);
        let setup = |dev: &Pwm| {
            write(dev, slice(1, DIV), 100 << 4);
            write(dev, slice(1, TOP), 14999);
            write(dev, slice(1, CC), 7500);
            write(dev, SET + IRQ0_INTE, 1 << 1);
            write(dev, SET + slice(1, CSR), CSR_EN);
        };
        setup(&dev);
        write(&dev, slice(7, CTR), 0x1234);
        run(&dev, 1_500_000);
        assert!(irq0.is_high());
        assert_eq!(dev.wraps(1), Some(1));

        // `reset_block(RESET_PWM)`.
        line::set(&pin, true);
        assert!(!irq0.is_high());
        assert_eq!(Device::next_event_tick(&dev), None, "nothing counting");
        assert_eq!(line::rd(&dev, slice(1, TOP)), 0, "a held block reads zero");
        line::wr(&dev, SET + slice(1, CSR), CSR_EN);
        run(&dev, 3_000_000);

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &Pwm::default());
        assert_eq!(read(&dev, slice(1, TOP)), 0xffff);
        assert_eq!(read(&dev, slice(1, DIV)), 1 << 4);
        assert_eq!(read(&dev, EN), 0);
        assert_eq!(dev.wraps(1), Some(0));
        // And it counts again, from the top.
        setup(&dev);
        run(&dev, 1_500_000 - 1);
        assert!(!irq0.is_high());
        run(&dev, 1);
        assert!(irq0.is_high());
    }
