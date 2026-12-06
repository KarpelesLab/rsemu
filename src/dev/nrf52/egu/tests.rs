    use super::*;

    #[test]
    fn a_trigger_raises_its_event_and_interrupt() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x300, 1 << 5);
        e.poke(0x14, 1);
        assert_eq!(e.peek(0x114), 1);
        assert!(e.shared().common().irq());
        e.poke(0x114, 0);
        assert!(!e.shared().common().irq());
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&e, &b);
    }
