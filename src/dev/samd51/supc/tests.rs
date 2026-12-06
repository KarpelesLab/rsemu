    use super::*;

    #[test]
    fn the_supplies_are_ready_and_bod33_becomes_ready_when_enabled() {
        let s = build(&Props::new()).unwrap();
        assert_eq!(s.peek(0x0c), B33SRDY | VREGRDY | VCORERDY);
        s.poke(0x08, INT_MASK);
        s.poke(0x04, BOD33RDY);
        s.poke(0x10, 2);
        assert_eq!(s.peek(0x0c) & BOD33RDY, BOD33RDY);
        assert_eq!(s.irq(), 1);
        s.poke(0x08, BOD33RDY);
        assert_eq!(s.irq(), 0);
        assert_eq!(s.peek(0x18), 2);
    }

    #[test]
    fn bkout_sets_and_clears_the_outputs() {
        let s = build(&Props::new()).unwrap();
        s.poke(0x24, 3 << 16);
        assert_eq!(s.peek(0x24), 3 << 16);
        s.poke(0x24, 1 << 8);
        assert_eq!(s.peek(0x24), 2 << 16);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x10, 2);
        a.poke(0x1c, 0x4);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x1c), 4);
    }
