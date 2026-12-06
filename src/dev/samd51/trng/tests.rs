    use super::*;
    use crate::core::device::Device;

    fn trng() -> Block<Trng> {
        build(&Props::new().with("seed", 7u64)).unwrap()
    }

    #[test]
    fn a_word_arrives_84_cycles_after_enable_and_a_read_clears_datardy() {
        let t = trng();
        t.poke_n(INTS + 1, 1, DATARDY); // INTENSET
        t.poke_n(CTRLA, 1, ENABLE);
        assert_eq!(t.next_event_tick(), Some(WORD_TICKS));
        periph::run_for(&t, WORD_TICKS - 1);
        assert_eq!(t.irq(), 0);
        periph::run_for(&t, 1);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek_n(INTS + 2, 1), DATARDY);
        // A debugger's look at DATA leaves the flag.
        let word = t.debug_peek_n(DATA, 4);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek(DATA), word);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.peripheral().entropy_meter().read().delivered, 4);
    }

    #[test]
    fn the_same_seed_gives_the_same_words() {
        let words = |t: &Block<Trng>| {
            t.poke_n(CTRLA, 1, ENABLE);
            (0..4)
                .map(|_| {
                    periph::run_for(t, WORD_TICKS);
                    t.peek(DATA)
                })
                .collect::<alloc::vec::Vec<_>>()
        };
        let a = words(&trng());
        assert_eq!(a, words(&trng()));
        assert_ne!(a[0], a[1]);
        let other = build(&Props::new().with("seed", 8u64)).unwrap();
        assert_ne!(a, words(&other));
    }

    #[test]
    fn evctrl_is_enable_protected() {
        let t = trng();
        t.poke_n(CTRLA, 1, ENABLE);
        t.poke_n(EVCTRL, 1, 1);
        assert_eq!(t.peek_n(EVCTRL, 1), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = trng();
        a.poke_n(CTRLA, 1, ENABLE);
        periph::run_for(&a, 200);
        let b = trng();
        periph::round_trip(&a, &b);
        assert_eq!(b.debug_peek_n(DATA, 4), a.debug_peek_n(DATA, 4));
    }
