    use super::*;
    use crate::core::device::Device;

    fn dac() -> Block<Dac> {
        build(&Props::new()).unwrap()
    }

    fn event(d: &Block<Dac>, n: u32) {
        d.shared().run(|p, ctx| p.set_input(ctx, n, Level::High));
        d.shared().run(|p, ctx| p.set_input(ctx, n, Level::Low));
    }

    #[test]
    fn a_data_write_converts_after_tconv() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE);
        d.poke_n(0x00, 1, ENABLE);
        assert_eq!(d.peek_n(0x07, 1), 1, "READY0 with the enable");
        assert_eq!(d.peripheral().millivolts(0), None, "nothing converted yet");
        d.poke_n(0x10, 2, 2048);
        assert_eq!(d.peek_n(0x06, 1) & EMPTY[0], EMPTY[0], "in the internal buffer");
        periph::run_for(&d, TCONV - 1);
        assert_eq!(d.peek_n(0x07, 1) & 4, 0);
        periph::run_for(&d, 1);
        assert_eq!(d.peek_n(0x07, 1) & 4, 4, "EOC0");
        // 2048 × 3300 / 4095.
        assert_eq!(d.peripheral().millivolts(0), Some(1650));
        assert_eq!(d.peripheral().millivolts(1), None, "DAC1 not enabled");
    }

    #[test]
    fn the_pipeline_takes_a_start_every_12_cycles_and_the_newest_waits() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE);
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x10, 2, 100);
        d.poke_n(0x10, 2, 200);
        d.poke_n(0x10, 2, 4095);
        periph::run_for(&d, TCONV);
        assert_eq!(d.peripheral().millivolts(0), Some(100 * 3300 / 4095));
        periph::run_for(&d, PIPELINE);
        assert_eq!(d.peripheral().millivolts(0), Some(3300), "the newest replaced 200");
    }

    #[test]
    fn a_start_event_moves_databuf_and_an_empty_one_underruns() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE | LEFTADJ);
        d.poke_n(0x02, 1, STARTEI[0]);
        d.poke_n(0x00, 1, ENABLE);
        event(&d, 0);
        assert_eq!(d.peek_n(0x06, 1), UNDERRUN[0]);
        d.poke_n(0x14, 2, 0xfff0);
        event(&d, 0);
        assert_eq!(d.peek_n(0x10, 2), 0xfff0, "DATABUF moved");
        periph::run_for(&d, TCONV);
        assert_eq!(d.peripheral().millivolts(0), Some(3300));
    }

    #[test]
    fn differential_mode_balances_around_half_vref() {
        let d = dac();
        d.poke_n(0x01, 1, 0x02 | DIFF);
        d.poke_n(0x0c, 2, DAC_ENABLE);
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x10, 2, 2047);
        periph::run_for(&d, TCONV);
        let (v0, v1) = (
            d.peripheral().millivolts(0).unwrap(),
            d.peripheral().millivolts(1).unwrap(),
        );
        assert_eq!(v0, 3300);
        assert_eq!(v1, 0);
        d.poke_n(0x10, 2, 0xfff & (-1000i32) as u32);
        periph::run_for(&d, TCONV);
        let (v0, v1) = (
            d.peripheral().millivolts(0).unwrap(),
            d.peripheral().millivolts(1).unwrap(),
        );
        // VREF/2 ∓ 1000 × VREF / 4094, truncated.
        assert_eq!((v0, v1), (843, 2456));
    }

    #[test]
    fn dithering_averages_sixteen_sub_codes() {
        let d = dac();
        d.poke_n(0x01, 1, 0x02);
        d.poke_n(0x0c, 2, DAC_ENABLE | DITHER);
        d.poke_n(0x02, 1, STARTEI[0]);
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x14, 2, 0x1204);
        let mut codes = Vec::new();
        for _ in 0..16 {
            event(&d, 0);
            periph::run_for(&d, TCONV);
            codes.push(d.peripheral().state.lock().ch[0].code.unwrap());
        }
        assert_eq!(codes.iter().filter(|c| **c == 0x121).count(), 4);
        assert_eq!(codes.iter().filter(|c| **c == 0x120).count(), 12);
        assert_eq!(d.peek_n(0x06, 1) & UNDERRUN[0], 0, "one DATABUF per 16 events");
        event(&d, 0);
        assert_eq!(d.peek_n(0x06, 1) & UNDERRUN[0], UNDERRUN[0]);
    }

    #[test]
    fn a_standalone_filter_settles_on_its_input() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE | FEXT | 2 << 13);
        d.poke_n(0x02, 1, STARTEI[0]);
        d.poke_n(0x05, 1, RESRDY[0]);
        d.poke_n(0x00, 1, ENABLE);
        let mut last = 0;
        for i in 0..64 {
            if i % 4 == 0 {
                d.poke_n(0x14, 2, 1000);
            }
            event(&d, 0);
            last = d.peek_n(0x1c, 2);
            d.poke_n(0x06, 1, RESRDY[0]);
        }
        assert_eq!(last, 1000, "a step settles to the input");
        assert_eq!(d.peripheral().millivolts(0), None, "nothing reaches the DAC");
        d.poke_n(0x14, 2, 1000);
        event(&d, 0);
        event(&d, 0);
        assert_eq!(d.peek_n(0x06, 1) & OVERRUN[0], OVERRUN[0]);
    }

    #[test]
    fn enable_protection_and_reads_without_side_effects() {
        let d = dac();
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x01, 1, 0x07);
        assert_eq!(d.peek_n(0x01, 1), CTRLB_RESET);
        for off in (0..0x20).step_by(4) {
            let _ = d.peek(off);
        }
        assert_eq!(d.peek_n(0x06, 1), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = dac();
        a.poke_n(0x0c, 2, DAC_ENABLE);
        a.poke_n(0x00, 1, ENABLE);
        a.poke_n(0x10, 2, 3000);
        periph::run_for(&a, 5);
        let b = dac();
        periph::round_trip(&a, &b);
        periph::run_for(&b, TCONV);
        assert_eq!(b.peripheral().millivolts(0), Some(3000 * 3300 / 4095));
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek_n(0x01, 1), CTRLB_RESET);
    }
