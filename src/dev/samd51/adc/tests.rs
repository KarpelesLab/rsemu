    use super::*;
    use crate::core::device::Device;

    fn adc(props: Props) -> Block<Adc> {
        build(&props).unwrap()
    }

    /// Enable, start one conversion and run it to the end.
    fn convert(a: &Block<Adc>) -> u32 {
        a.poke_n(0x14, 1, START);
        let at = a.next_event_tick().expect("a conversion is under way");
        periph::run_for(a, at - a.current_tick());
        a.peek_n(0x40, 2)
    }

    #[test]
    fn a_single_conversion_takes_its_cycles_and_reads_the_input() {
        let a = adc(Props::new().with("ain-mv", alloc::vec![crate::core::props::Value::from(1650u64)]));
        a.poke_n(0x08, 1, 3); // REFCTRL: INTVCC1, VDDANA = 3.3 V
        a.poke_n(0x2d, 1, RESRDY); // INTENSET
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        assert_eq!(a.peek_n(0x2f, 1) & 1, 1, "ADCBUSY");
        // DIV2, one sampling cycle, twelve bits: 2 × 13.
        assert_eq!(a.next_event_tick(), Some(26));
        periph::run_for(&a, 25);
        assert_eq!(a.irq(), 0);
        periph::run_for(&a, 1);
        assert_eq!(a.irq(), 0b10, "the RESRDY line");
        assert_eq!(a.debug_peek_n(0x40, 2), 2048);
        assert_eq!(a.irq(), 0b10, "a debugger's read clears nothing");
        assert_eq!(a.peek_n(0x40, 2), 2048);
        assert_eq!(a.irq(), 0);
        assert_eq!(a.peek_n(0x2e, 1), 0);
    }

    #[test]
    fn resolution_left_adjust_and_differential() {
        let a = adc(Props::new().with(
            "ain-mv",
            alloc::vec![
                crate::core::props::Value::from(825u64),
                crate::core::props::Value::from(1650u64),
            ],
        ));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        assert_eq!(convert(&a), 1024);
        a.poke_n(0x06, 2, 3 << 3); // 8-bit
        assert_eq!(convert(&a), 64);
        a.poke_n(0x06, 2, 2 << 3 | LEFTADJ); // 10-bit, left-adjusted
        assert_eq!(convert(&a), 256 << 6);
        // AIN0 − AIN1 = −825 mV against 3.3 V: −512, sign-extended.
        a.poke_n(0x06, 2, 0);
        a.poke_n(0x04, 2, DIFFMODE | 1 << 8);
        assert_eq!(convert(&a), (-512i32 as u32) & 0xffff);
    }

    #[test]
    fn internal_inputs_and_references() {
        let a = adc(Props::new());
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x04, 2, 0x1a); // SCALEDIOVCC: 825 mV
        assert_eq!(convert(&a), 1024);
        a.poke_n(0x04, 2, 0x1b); // BANDGAP: 1100 mV
        assert_eq!(convert(&a), 1100 * 4096 / 3300);
        a.poke_n(0x08, 1, 0); // INTREF, 1.0 V: the bandgap is above it
        assert_eq!(convert(&a), 4095);
        a.peripheral().set_level(Rail::Intref, 2000);
        assert_eq!(convert(&a), 1100 * 4096 / 2000);
    }

    #[test]
    fn averaging_and_correction() {
        let a = adc(Props::new().with("ain-mv", alloc::vec![crate::core::props::Value::from(1000u64)]));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        let one = convert(&a);
        assert_eq!(one, 1000 * 4096 / 3300);
        // 16 samples summed, divided by 16 with ADJRES: one sample's code.
        a.poke_n(0x0a, 1, 4 << 4 | 4);
        a.poke_n(0x06, 2, 1 << 3);
        a.poke_n(0x14, 1, START);
        assert_eq!(a.next_event_tick().unwrap() - a.current_tick(), 2 * 16 * 13);
        periph::run_for(&a, 2 * 16 * 13);
        assert_eq!(a.peek_n(0x40, 2), one);
        // Accumulated only: the sum.
        a.poke_n(0x0a, 1, 4);
        assert_eq!(convert(&a), 16 * one);
        // Offset 10, gain 1.5: (one − 10) × 1.5.
        a.poke_n(0x0a, 1, 0);
        a.poke_n(0x06, 2, CORREN);
        a.poke_n(0x12, 2, 10);
        a.poke_n(0x10, 2, 0xc00);
        assert_eq!(convert(&a), (one - 10) * 3 / 2);
    }

    #[test]
    fn the_window_monitor_and_overrun() {
        let a = adc(Props::new().with("ain-mv", alloc::vec![crate::core::props::Value::from(1650u64)]));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x0c, 2, 1000); // WINLT
        a.poke_n(0x0e, 2, 3000); // WINUT
        a.poke_n(0x06, 2, 3 << 8); // inside
        a.poke_n(0x2d, 1, WINMON | OVERRUN);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x2e, 1), RESRDY | WINMON);
        assert_eq!(a.irq(), 0b01);
        // A second result over the unread first is an overrun.
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        assert_ne!(a.peek_n(0x2e, 1) & OVERRUN, 0);
        let _ = a.peek_n(0x40, 2);
        assert_eq!(a.peek_n(0x2e, 1), OVERRUN, "RESULT's read leaves OVERRUN");
        a.poke_n(0x2e, 1, OVERRUN);
        a.poke_n(0x06, 2, 4 << 8); // outside: no match
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x2e, 1), RESRDY);
    }

    #[test]
    fn free_running_converts_back_to_back_and_a_flush_restarts() {
        let a = adc(Props::new());
        a.poke_n(0x06, 2, FREERUN);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 26);
        let _ = a.peek_n(0x40, 2);
        assert_eq!(a.next_event_tick(), Some(52));
        periph::run_for(&a, 10);
        a.poke_n(0x14, 1, FLUSH);
        assert_eq!(a.next_event_tick(), Some(36 + 26), "restarted from the flush");
    }

    #[test]
    fn the_double_buffer_latches_at_the_start() {
        let a = adc(Props::new().with(
            "ain-mv",
            alloc::vec![
                crate::core::props::Value::from(825u64),
                crate::core::props::Value::from(1650u64),
            ],
        ));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        a.poke_n(0x14, 1, START);
        a.poke_n(0x04, 2, 1); // AIN1, for the next one
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x40, 2), 1024);
        assert_eq!(convert(&a), 2048);
    }

    #[test]
    fn dma_sequencing_walks_the_groups() {
        let a = adc(Props::new().with(
            "ain-mv",
            alloc::vec![
                crate::core::props::Value::from(825u64),
                crate::core::props::Value::from(1650u64),
            ],
        ));
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        // INPUTCTRL and REFCTRL in the sequence, autostart.
        a.poke(0x38, AUTOSTART | 0x5);
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x5);
        assert!(a.peripheral().state.lock().seq_request());
        a.poke(0x34, 1); // INPUTCTRL = AIN1
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x4);
        a.poke(0x34, 3); // REFCTRL = INTVCC1: the sequence ends and autostarts
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x5, "reloaded");
        assert_eq!(a.peek_n(0x2f, 1) & 1, 1);
        assert!(!a.peripheral().state.lock().seq_request(), "no request mid-conversion");
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x40, 2), 2048);
        assert!(a.peripheral().state.lock().seq_request());
        // A 16-bit write does not reach the sequencer.
        a.poke_n(0x34, 2, 0);
        assert_eq!(a.peek(0x3c), DSEQ_BUSY | 0x5);
        a.poke(0x38, 0);
        assert_eq!(a.peek(0x3c), 0);
    }

    #[test]
    fn enable_protection_swrst_and_the_client_bit() {
        let a = adc(Props::new());
        a.poke_n(0x00, 2, ENABLE | SLAVEEN | 3 << 8);
        assert_eq!(a.peek_n(0x00, 2), ENABLE | 3 << 8, "ADC0 has no SLAVEEN");
        a.poke_n(0x00, 2, ENABLE | 5 << 8);
        assert_eq!(a.peek_n(0x00, 2), ENABLE | 3 << 8, "PRESCALER is enable-protected");
        a.poke_n(0x02, 1, STARTEI);
        assert_eq!(a.peek_n(0x02, 1), 0);
        a.poke_n(0x03, 1, 1);
        a.poke_n(0x00, 2, SWRST);
        assert_eq!(a.peek_n(0x00, 2), 0);
        assert_eq!(a.peek_n(0x03, 1), 1, "DBGCTRL survives SWRST");
        let b = adc(Props::new().with("client", true));
        b.poke_n(0x00, 2, SLAVEEN);
        assert_eq!(b.peek_n(0x00, 2), SLAVEEN);
    }

    #[test]
    fn a_start_event_converts() {
        let a = adc(Props::new());
        a.poke_n(0x02, 1, STARTEI);
        a.poke_n(0x00, 2, ENABLE);
        a.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(a.peek_n(0x2f, 1) & 1, 1);
        a.shared().run(|p, ctx| p.set_input(ctx, 0, Level::Low));
        periph::run_for(&a, 26);
        assert_eq!(a.peek_n(0x2e, 1), RESRDY);
    }

    #[test]
    fn adc0_keeps_the_ptc_window_and_adc1_has_none() {
        let a = adc(Props::new());
        a.poke(0x20, 0xfc30_0000);
        assert_eq!(a.peek(0x20), 0xfc30_0000);
        a.poke_n(0x14, 1, 0); // SWTRIG's byte is not part of it
        a.poke_n(0x15, 1, 0x5a);
        assert_eq!(a.peek(0x14), 0x5a << 8);
        let b = adc(Props::new().with("client", true));
        b.poke(0x20, 0xfc30_0000);
        assert_eq!(b.peek(0x20), 0);
        let c = adc(Props::new());
        periph::round_trip(&a, &c);
        assert_eq!(c.peek(0x20), 0xfc30_0000);
    }

    /// One PTC measurement as the QTouch library makes it (module docs):
    /// Y lines, no X lines, a compensation setting, `MUXPOS` = PTC, 10-bit,
    /// 512 samples.
    fn ptc_measure(a: &Block<Adc>, y: u32, cc: u32) -> u32 {
        a.poke(0x28, y);
        a.poke(0x24, 0);
        a.poke(0x1c, 0x000b_0000 | cc);
        a.poke_n(0x04, 2, 0x181f);
        a.poke_n(0x06, 2, 0x0010);
        a.poke_n(0x0a, 1, 0x09);
        a.poke_n(0x00, 2, ENABLE);
        convert(a)
    }

    #[test]
    fn the_ptc_balances_the_sensor_against_compensation_and_a_finger_raises_it() {
        let hosts = Arc::new(crate::core::hosts::HostObjects::new());
        let a = adc(Props::new().with("ptc", "ptc").with_hosts(Arc::clone(&hosts)));
        let e = ptc::open(&hosts, "ptc").unwrap();
        // 0x1234 is 8.33 pF of compensation against 8 pF: just under
        // mid-scale; less compensation reads higher.
        let at_1234 = ptc_measure(&a, 1 << 26, 0x1234);
        let at_1134 = ptc_measure(&a, 1 << 26, 0x1134);
        assert!(at_1234 < 8192 && at_1234 > 7000, "{at_1234}");
        assert!(at_1134 > at_1234);
        // A 2 pF finger on Y26: 410 12-bit codes, a 16th of them per 10-bit
        // code accumulated sixteenfold.
        e.set(26, 2000);
        let touched = ptc_measure(&a, 1 << 26, 0x1234);
        assert_eq!(touched - at_1234, 410 / 4 * 16, "{touched}");
        // On another line it is not seen.
        assert_eq!(ptc_measure(&a, 1 << 27, 0x1234), at_1234);
        // A recorded contact lifts it.
        let sink = ptc::sink(&e);
        sink.deliver(&ptc::contact(26, 0));
        assert_eq!(ptc_measure(&a, 1 << 26, 0x1234), at_1234);
        // No lines selected: nothing measured.
        assert_eq!(ptc_measure(&a, 0, 0x1234), 0);
    }

    #[test]
    fn the_fingers_are_in_the_snapshot_and_adc1_has_no_ptc() {
        let hosts = Arc::new(crate::core::hosts::HostObjects::new());
        let a = adc(Props::new().with("ptc", "ptc").with_hosts(Arc::clone(&hosts)));
        ptc::open(&hosts, "ptc").unwrap().set(30, 1500);
        let other = Arc::new(crate::core::hosts::HostObjects::new());
        let b = adc(Props::new().with("ptc", "ptc").with_hosts(Arc::clone(&other)));
        periph::round_trip(&a, &b);
        assert_eq!(ptc::open(&other, "ptc").unwrap().levels()[30], 1500);
        assert!(build(&Props::new().with("client", true).with("ptc", "ptc")).is_err());
    }

    #[test]
    fn properties_are_checked() {
        assert!(build(&Props::new().with("vddana-mv", 20_000u64)).is_err());
        let many: alloc::vec::Vec<_> =
            (0..17).map(|_| crate::core::props::Value::from(0u64)).collect();
        assert!(build(&Props::new().with("ain-mv", many)).is_err());
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = adc(Props::new());
        a.poke_n(0x08, 1, 3);
        a.poke_n(0x00, 2, ENABLE);
        a.peripheral().set_millivolts(3, 1234);
        a.poke_n(0x14, 1, START);
        periph::run_for(&a, 10);
        let b = adc(Props::new());
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().millivolts(3), Some(1234));
        assert_eq!(b.next_event_tick(), a.next_event_tick());
        a.reset(ResetKind::Warm);
        assert_eq!(a.peek_n(0x00, 2), 0);
    }
