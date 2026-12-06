    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn rng(seed: u64) -> Block<Rng> {
        build(&Props::new().with("seed", seed)).unwrap()
    }

    fn draw(r: &Block<Rng>, n: usize) -> alloc::vec::Vec<u32> {
        r.poke(0x200, 1); // VALRDY_STOP
        (0..n)
            .map(|_| {
                r.poke(VALRDY, 0);
                r.poke(START, 1);
                run_for(r, BYTE_TICKS);
                assert_eq!(r.peek(VALRDY), 1);
                assert_eq!(r.next_event_tick(), None, "the shortcut stopped it");
                r.peek(VALUE)
            })
            .collect()
    }

    #[test]
    fn values_are_reproducible_from_the_seed() {
        let a = draw(&rng(7), 16);
        assert_eq!(a, draw(&rng(7), 16));
        assert_ne!(a, draw(&rng(8), 16));
        assert!(a.iter().all(|v| *v < 256));
        // A reset rewinds the stream.
        let r = rng(7);
        let first = draw(&r, 4);
        r.reset(ResetKind::Warm);
        assert_eq!(draw(&r, 4), first);
    }

    #[test]
    fn bias_correction_is_slower() {
        let r = rng(1);
        r.poke(CONFIG, 1);
        r.poke(START, 1);
        run_for(&r, BYTE_TICKS);
        assert_eq!(r.peek(VALRDY), 0);
        run_for(&r, 3 * BYTE_TICKS);
        assert_eq!(r.peek(VALRDY), 1);
    }

    #[test]
    fn a_fresh_value_read_counts_one_delivered_byte_and_a_debug_peek_counts_nothing() {
        let r = rng(5);
        let meter = Arc::clone(r.peripheral().entropy_meter());
        r.poke(0x200, 1); // VALRDY_STOP
        r.poke(START, 1);
        run_for(&r, BYTE_TICKS);
        assert_eq!(r.debug_peek(VALRDY), 1);
        // A debugger looks at the new byte as often as it likes.
        let v = r.debug_peek(VALUE);
        assert_eq!(r.debug_peek(VALUE), v);
        assert_eq!(meter.read(), crate::core::EntropyReading::default());
        // `CONFIG` and the event are not the generator.
        let _ = r.peek(CONFIG);
        let _ = r.peek(VALRDY);
        assert_eq!(meter.draws(), 0);

        assert_eq!(r.peek(VALUE), v);
        assert_eq!((meter.draws(), meter.delivered(), meter.internal()), (1, 1, 0));
        // `VALUE` is a register, not a FIFO: re-reading it draws nothing.
        assert_eq!(r.peek(VALUE), v);
        assert_eq!(meter.draws(), 1);

        // Two bytes made while nobody reads: only the one read counts.
        r.poke(0x200, 0);
        r.poke(START, 1);
        run_for(&r, 2 * BYTE_TICKS);
        r.poke(STOP, 1);
        let _ = r.peek(VALUE);
        assert_eq!((meter.draws(), meter.delivered()), (2, 2));

        // Reset does not clear it: it describes the run, not the machine.
        r.reset(ResetKind::Cold);
        assert_eq!(meter.delivered(), 2);
        let export = Device::export(&r, ExportId::ENTROPY_METER).expect("published");
        let published = EntropyMeter::from_export(&export).expect("an entropy meter");
        assert!(Arc::ptr_eq(&published, &meter));
        assert!(Device::export(&r, ExportId::TIMEBASE).is_none());
    }

    #[test]
    fn a_snapshot_round_trips_mid_stream() {
        let a = rng(3);
        draw(&a, 3);
        let b = rng(99);
        periph::round_trip(&a, &b);
        assert_eq!(draw(&a, 5), draw(&b, 5));
    }
