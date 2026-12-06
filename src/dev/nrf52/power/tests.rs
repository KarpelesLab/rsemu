    use super::*;
    use crate::core::device::Device;

    fn power() -> Block<Power> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn the_clocks_start_inside_the_task() {
        let p = power();
        p.poke(0x304, 1 | 2);
        p.poke(LFCLKSRC, 1);
        p.poke(LFCLKSTART, 1);
        assert_eq!(p.peek(LFCLKSTARTED), 1);
        assert_eq!(p.peek(LFCLKSTAT), 1 << 16 | 1);
        assert_eq!(p.peek(LFCLKSRCCOPY), 1);
        assert!(p.shared().common().irq());
        p.poke(HFCLKSTART, 1);
        assert_eq!(p.peek(HFCLKSTARTED), 1);
        assert_eq!(p.peek(HFCLKSTAT), 0x1_0001);
    }

    #[test]
    fn a_warm_reset_keeps_the_reason_and_the_retained_registers() {
        let p = power();
        p.poke(GPREGRET, 0x1b1);
        assert_eq!(p.peek(GPREGRET), 0xb1);
        p.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(p.peek(RESETREAS), RESET_DOG);
        p.reset(ResetKind::Warm);
        assert_eq!(p.peek(RESETREAS), RESET_DOG);
        assert_eq!(p.peek(GPREGRET), 0xb1);
        p.poke(RESETREAS, RESET_DOG);
        assert_eq!(p.peek(RESETREAS), 0);
        p.poke(RAM + 0x24, 0xffff);
        assert_eq!(p.peek(RAM + 0x20), 0xffff);
        p.reset(ResetKind::Cold);
        assert_eq!(p.peek(GPREGRET), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = power();
        a.poke(LFCLKSRC, 2);
        a.poke(LFCLKSTART, 1);
        a.poke(GPREGRET2, 7);
        let b = power();
        periph::round_trip(&a, &b);
    }
