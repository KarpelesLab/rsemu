    use super::*;
    use crate::core::device::Device;

    #[test]
    fn a_reset_reads_the_cause_that_asked_for_it() {
        let r = build(&Props::new()).unwrap();
        assert_eq!(r.peek_n(0, 1), POR);
        r.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek_n(0, 1), SYST);
        r.shared().run(|p, ctx| p.set_input(ctx, 0, Level::Low));
        r.shared().run(|p, ctx| p.set_input(ctx, 1, Level::High));
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek_n(0, 1), WDT);
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek_n(0, 1), EXT, "a reset nobody here asked for is the pad");
        r.reset(ResetKind::Cold);
        assert_eq!(r.peek_n(0, 1), POR);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.shared().run(|p, ctx| p.set_input(ctx, 2, Level::High));
        a.reset(ResetKind::Warm);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().rcause(), EXT);
    }
