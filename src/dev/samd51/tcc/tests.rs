    use super::*;
    use crate::core::device::Device;

    fn tcc0() -> Block<Tcc> {
        build(
            &Props::new()
                .with("width", 24u64)
                .with("cc", 6u64)
                .with("wo", 8u64)
                .with("otmx", true)
                .with("dti", true),
        )
        .unwrap()
    }

    fn listen_all(t: &Block<Tcc>) {
        t.peripheral().listen.store(u32::MAX, Ordering::Relaxed);
        t.shared().reschedule();
    }

    /// Run `t` from event to event for `ticks`, adding up how long each of
    /// `WO[0..8]` was high.
    fn duty(t: &Block<Tcc>, ticks: u64) -> [u64; 8] {
        let mut high = [0u64; 8];
        let end = t.current_tick() + ticks;
        while t.current_tick() < end {
            let o = t.peripheral().wo();
            let from = t.current_tick();
            let next = t.next_event_tick().unwrap_or(end).min(end);
            t.advance_to(next);
            for (i, h) in high.iter_mut().enumerate() {
                if o >> i & 1 != 0 {
                    *h += t.current_tick() - from;
                }
            }
        }
        high
    }

    #[test]
    fn per_sets_the_period_and_a_match_its_own_line() {
        let t = build(&Props::new().with("width", 24u64).with("cc", 6u64)).unwrap();
        assert_eq!(t.peek(0x40), 0x00ff_ffff, "PER resets to the counter's top");
        t.poke(0x40, 99);
        t.poke(0x44 + 4 * 2, 50); // CC2
        t.poke(0x28, OVF | MC0 << 2);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 50);
        assert_eq!(t.irq(), 1 << 3, "mc2");
        t.poke(0x2c, MC0 << 2);
        periph::run_for(&t, 50);
        assert_eq!(t.irq(), 1, "the overflow on `other`");
        assert_eq!(t.peek(0x34), 0);
    }

    #[test]
    fn npwm_gives_the_duty_cycle_cc_over_per() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 25); // CC0
        t.poke(0x48, 75); // CC1
        t.poke(0x00, ENABLE);
        let high = duty(&t, 10_000);
        assert_eq!(high[0], 2500);
        assert_eq!(high[1], 7500);
        // OTMX 0 puts CC0 and CC1 on WO[6] and WO[7] as well.
        assert_eq!(high[6], 2500);
        assert_eq!(high[7], 7500);
    }

    #[test]
    fn polarity_and_inversion_invert() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM | 1 << 16); // POL0
        t.poke(0x40, 99);
        t.poke(0x44, 25);
        t.poke(0x18, 1 << 17); // INVEN1
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 750);
        assert_eq!(high[1], 1000, "CC1 = 0 is always low, inverted");
    }

    #[test]
    fn dual_slope_is_centred_and_sets_dir_on_the_way_down() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, DSBOTTOM);
        t.poke(0x40, 100);
        t.poke(0x44, 30);
        t.poke(0x28, OVF);
        t.poke(0x00, ENABLE);
        let high = duty(&t, 2000);
        // High from 30 up to TOP and back down to 30: 2 × 70 of every 200.
        assert_eq!(high[0], 1400);
        periph::run_for(&t, 150);
        assert_eq!(t.peek(0x34), 50);
        assert_eq!(t.peek_n(0x04, 1) & DIR, DIR, "on the down ramp");
        assert_eq!(t.irq(), 1, "the overflow at ZERO");
    }

    #[test]
    fn dead_time_separates_the_two_sides() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // DTIEN0, DTLS = 5, DTHS = 3.
        t.poke(0x14, 1 << 8 | 5 << 16 | 3 << 24);
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 450, "the low side loses DTLS of each 50");
        assert_eq!(high[4], 470, "the high side loses DTHS");
    }

    #[test]
    fn swap_pattern_and_the_stop_state() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM | 1 << 24); // SWAP0
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x14, 1 << 8); // DTIEN0, no dead time
        t.poke(0x00, ENABLE);
        assert_eq!(t.peripheral().wo() & 0x11, 0x10, "LS and HS exchanged");
        t.poke(0x38, 0x0202); // PGE1, PGV1
        assert_eq!(t.peripheral().wo() >> 1 & 1, 1);
        // NRE2/NRV2 take over once stopped.
        t.poke(0x18, 1 << 2 | 1 << 10);
        assert_eq!(t.peripheral().wo() >> 2 & 1, 0);
        t.poke_n(0x05, 1, 2 << 5); // STOP
        assert_eq!(t.peripheral().wo() >> 2 & 1, 1);
        assert_eq!(t.peek(0x34), 0, "STOP keeps COUNT");
    }

    #[test]
    fn nfrq_starts_at_pol_and_toggles() {
        let t = tcc0();
        t.poke(0x3c, NFRQ | 1 << 16);
        t.poke(0x40, 9);
        t.poke(0x44, 4);
        t.poke(0x00, ENABLE);
        assert_eq!(t.peripheral().wo() & 1, 1);
        periph::run_for(&t, 4);
        assert_eq!(t.peripheral().wo() & 1, 0);
        assert_eq!(t.peek(0x30) & CMP0, 0, "STATUS.CMP0 follows");
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 1);
    }

    #[test]
    fn event_actions_retrigger_count_and_fault() {
        let t = tcc0();
        let pulse = |line| {
            t.shared().input(|p, ctx| {
                p.set_input(ctx, line, Level::High);
                p.set_input(ctx, line, Level::Low);
            });
        };
        // EV0 counts events, EV1 is a fault.
        t.poke(0x20, TCEI0 | TCEI0 << 1 | EV0_COUNTEV | EV_FAULT << 3);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x34), 0);
        pulse(0);
        pulse(0);
        assert_eq!(t.peek(0x34), 2);
        pulse(1);
        assert_eq!(t.peek(0x30) & S_FAULT0 << 1, S_FAULT0 << 1);
        assert_eq!(t.peek(0x2c) & FAULT0 << 1, FAULT0 << 1);
        pulse(0);
        assert_eq!(t.peek(0x34), 2, "a fault stops the counter");
        t.poke(0x30, S_FAULT0 << 1);
        pulse(0);
        assert_eq!(t.peek(0x34), 3);
    }

    #[test]
    fn a_match_event_pulses_while_listened() {
        let t = tcc0();
        t.poke(0x20, MCEO0);
        t.poke(0x40, 9);
        t.poke(0x44, 3);
        t.poke(0x00, ENABLE);
        assert_eq!(t.next_event_tick(), None, "nothing wired");
        listen_all(&t);
        assert_eq!(t.next_event_tick(), Some(3));
    }

    #[test]
    fn a_capture_event_stores_count() {
        let t = tcc0();
        t.poke(0x20, MCEI0 << 1);
        t.poke(0x00, 1 << 25 | ENABLE); // CPTEN1
        periph::run_for(&t, 42);
        t.shared().input(|p, ctx| p.set_input(ctx, 3, Level::High));
        assert_eq!(t.peek(0x48), 42);
        assert_eq!(t.peek(0x2c) & MC0 << 1, MC0 << 1);
    }

    /// Drive `mcevx` (input `2 + x`) to `level`.
    fn mcev(t: &Block<Tcc>, x: u32, level: bool) {
        t.shared().input(|p, ctx| p.set_input(ctx, 2 + x, Level::from_bool(level)));
    }

    #[test]
    fn dithering_adds_dithercy_counts_a_frame() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        // DITH4: PER is 9 with DITHERCY 8, so half of the 16 cycles of a
        // frame are 11 counts and half 10.
        t.poke(0x40, 9 << 4 | 8);
        t.poke(0x00, 1 << 5 | ENABLE);
        periph::run_for(&t, 3);
        assert_eq!(t.peek(0x34), 3 << 4, "COUNT reads shifted past DITHERCY");
        periph::run_for(&t, 164);
        assert_ne!(t.peek(0x34), 0);
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x34), 0, "the frame is 16 x 10 + 8 counts");
        assert_eq!(t.peripheral().state.lock().dcycle, 0, "and back at its start");
    }

    #[test]
    fn dithering_on_cc_lengthens_some_pulses() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99 << 4);
        // CC0 25 with DITHERCY 4: a quarter of the cycles one count longer.
        t.poke(0x44, 25 << 4 | 4);
        t.poke(0x00, 1 << 5 | ENABLE);
        let high = duty(&t, 1600);
        assert_eq!(high[0], 16 * 25 + 4);
    }

    #[test]
    fn ramp2_interleaves_the_even_and_odd_channels() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, 1 << 4 | NPWM); // RAMP2
        t.poke(0x40, 99);
        t.poke(0x44, 25);
        t.poke(0x48, 50);
        t.poke(0x00, ENABLE);
        assert_eq!(t.peek(0x30) & IDX, 0, "cycle A first");
        let high = duty(&t, 2000);
        assert_eq!(high[0], 250, "WO[0] in cycle A only");
        assert_eq!(high[1], 500, "WO[1] in cycle B only");
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x30) & IDX, IDX, "B after A");
        // HOLD keeps the index for a cycle.
        t.poke_n(0x05, 1, 3 << 3);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x30) & IDX, IDX);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x30) & IDX, 0);
    }

    #[test]
    fn ramp2c_takes_ramp_a_from_cc0_and_b_from_per() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, 3 << 4 | 1 << 18 | NPWM); // RAMP2C, POL2
        t.poke(0x40, 59); // ramp B: 60 counts
        t.poke(0x44, 39); // ramp A: 40 counts
        t.poke(0x48, 20); // CC1
        t.poke(0x4c, 10); // CC2
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 300, "WO[0] from CC2 to the end of ramp A");
        assert_eq!(high[1], 200, "WO[1] up to CC1 in ramp B");
    }

    #[test]
    fn a_ramp_change_under_lupd_is_the_update_fault() {
        let t = tcc0();
        t.poke(0x3c, 1 << 4 | NPWM);
        t.poke(0x40, 9);
        t.poke(0x18, 1 | 1 << 8); // NRE0, NRV0: WO[0] high in the fault
        t.poke_n(0x05, 1, LUPD);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x30) & S_UFS, S_UFS);
        assert_eq!(t.peek(0x2c) & UFS, UFS);
        assert_eq!(t.peripheral().wo() & 1, 1, "the non-recoverable value");
    }

    #[test]
    fn the_msb_picks_a_dual_slopes_ramp() {
        let t = tcc0();
        t.poke(0x3c, DSBOTTOM);
        t.poke(0x40, 99);
        t.poke(0x44, 40);
        t.poke(0x48, 40 | 1 << 23);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 41);
        assert_eq!(t.peek(0x2c) & (MC0 | MC0 << 1), MC0, "CC1 waits for the way down");
        periph::run_for(&t, 120);
        assert_eq!(t.peek(0x2c) & MC0 << 1, MC0 << 1);
    }

    #[test]
    fn a_recoverable_fault_clamps_its_channel_while_present() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x0c, 1); // FCTRLA: SRC ENABLE
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 1);
        mcev(&t, 0, true);
        assert_eq!(t.peripheral().wo() & 1, 0, "clamped");
        assert_eq!(t.peek(0x30) & (S_FAULTA | FAULTAIN), S_FAULTA | FAULTAIN);
        assert_eq!(t.peek(0x2c) & FAULTA, FAULTA);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x34), 20, "no halt: counting goes on");
        mcev(&t, 0, false);
        assert_eq!(t.peripheral().wo() & 1, 1, "released with the fault");
        assert_eq!(t.peek(0x30) & S_FAULTA, 0);
    }

    #[test]
    fn keep_holds_the_clamp_to_the_next_cycle() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x0c, 1 | F_KEEP);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        mcev(&t, 0, false);
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 0, "kept");
        periph::run_for(&t, 81);
        assert_eq!(t.peek(0x34), 1);
        assert_eq!(t.peripheral().wo() & 1, 1, "released at the new cycle");
    }

    #[test]
    fn halts_and_restart() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // Fault A: hardware halt and restart. Fault B: software halt.
        t.poke(0x0c, 1 | F_RESTART | HALT_HW << 8);
        t.poke(0x10, 1 | HALT_SW << 8);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 30);
        mcev(&t, 0, true);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x34), 30, "halted while the fault lasts");
        mcev(&t, 0, false);
        assert_eq!(t.peek(0x34), 0, "and restarted when it ends");
        periph::run_for(&t, 20);
        mcev(&t, 1, true);
        mcev(&t, 1, false);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x34), 20, "a software halt outlives its fault");
        t.poke(0x30, S_FAULTA << 1);
        periph::run_for(&t, 5);
        assert_eq!(t.peek(0x34), 25);
    }

    #[test]
    fn qualification_and_blanking_discard_a_fault() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // QUAL, and 20 cycles of blanking from the start of the cycle.
        t.poke(0x0c, 1 | F_QUAL | 20 << 16);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "blanked");
        assert_eq!(t.peek(0x30) & FAULTAIN, FAULTAIN, "though the input is seen");
        mcev(&t, 0, false);
        periph::run_for(&t, 50);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "the output is inactive past CC0");
        mcev(&t, 0, false);
        periph::run_for(&t, 70);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA, "at count 30, a fault");
    }

    #[test]
    fn fault_capture_modes() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 99);
        // Fault A captures into CC2; first plainly.
        t.poke(0x0c, 1 | 2 << 10 | CAPT << 12);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 17);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x4c), 17);
        assert_eq!(t.peek(0x2c) & (MC0 << 2 | FAULTA), MC0 << 2 | FAULTA);
        mcev(&t, 0, false);
        // CAPTMAX keeps the largest.
        t.poke(0x00, 0);
        t.poke(0x0c, 1 | 2 << 10 | CAPTMAX << 12);
        t.poke(0x2c, u32::MAX);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 3);
        mcev(&t, 0, true);
        mcev(&t, 0, false);
        assert_eq!(t.peek(0x4c), 20, "a new maximum");
        assert_eq!(t.peek(0x2c) & FAULTA, FAULTA);
        t.poke(0x2c, u32::MAX);
        t.poke(0x34, 5);
        mcev(&t, 0, true);
        mcev(&t, 0, false);
        assert_eq!(t.peek(0x4c), 20, "5 is no maximum");
        assert_eq!(t.peek(0x2c) & FAULTA, 0, "and raises nothing");
    }

    #[test]
    fn a_fault_filter_drops_a_short_pulse_and_delays_a_long_one() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 80);
        t.poke(0x0c, 1 | 5 << 24); // FCTRLA: SRC ENABLE, FILTERVAL 5
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        periph::run_for(&t, 3);
        mcev(&t, 0, false);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x30) & (S_FAULTA | FAULTAIN), 0, "three cycles: dropped");
        mcev(&t, 0, true);
        periph::run_for(&t, 4);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "not yet");
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA, "five cycles on, a fault");
    }

    #[test]
    fn a_non_recoverable_filter_delays_the_fault() {
        let t = tcc0();
        t.poke(0x18, 4 << 24); // DRVCTRL.FILTERVAL0
        t.poke(0x20, TCEI0 | EV_FAULT);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::High));
        periph::run_for(&t, 3);
        assert_eq!(t.peek(0x30) & S_FAULT0, 0);
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x30) & S_FAULT0, S_FAULT0);
    }

    #[test]
    fn a_present_fault_takes_effect_when_its_window_opens() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x0c, 1 | F_QUAL);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 60);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "the output is inactive: disqualified");
        periph::run_for(&t, 39);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0);
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x34), 0);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA, "the new cycle opens the window");
        periph::run_for(&t, 50);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "and the match closes it");
    }

    #[test]
    fn a_present_fault_takes_effect_when_its_blanking_ends() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 80);
        t.poke(0x0c, 1 | 20 << 16); // blanking 20 cycles from the start
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "blanked");
        assert_eq!(t.next_event_tick(), Some(20), "the blanking's end is a stop");
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA);
    }

    #[test]
    fn circular_buffers_move_the_dma_requests() {
        let t = tcc0();
        listen_all(&t);
        // RAMP2 with CC0's circular buffer.
        t.poke(0x3c, 1 << 4 | 1 << 8 | NPWM);
        t.poke(0x40, 9);
        t.poke(0x44, 3);
        t.poke(0x48, 5);
        t.poke(0x00, ENABLE);
        t.peripheral().pulses.lock().clear();
        periph::run_for(&t, 40);
        let pulses = core::mem::take(&mut *t.peripheral().pulses.lock());
        let mc0 = pulses.iter().filter(|&&l| l == L_DMA_MC0).count();
        let mc1 = pulses.iter().filter(|&&l| l == L_DMA_MC0 + 1).count();
        let ovf = pulses.iter().filter(|&&l| l == L_DMA_OVF).count();
        // Four wraps, starting B, A, B, A: CC0's request at the two starts
        // of B, CC1's at each of its four matches, the overflow's at the
        // two starts of A.
        assert_eq!(mc0, 2, "{pulses:?}");
        assert_eq!(mc1, 4, "{pulses:?}");
        assert_eq!(ovf, 2, "{pulses:?}");
        // Without the circular buffer: each match and each wrap.
        t.poke(0x00, 0);
        t.poke(0x3c, NPWM);
        t.poke(0x34, 0);
        t.poke(0x00, ENABLE);
        t.peripheral().pulses.lock().clear();
        periph::run_for(&t, 40);
        let pulses = core::mem::take(&mut *t.peripheral().pulses.lock());
        assert_eq!(pulses.iter().filter(|&&l| l == L_DMA_MC0).count(), 4);
        assert_eq!(pulses.iter().filter(|&&l| l == L_DMA_OVF).count(), 4);
    }

    #[test]
    fn a_retrigger_is_an_overflow_request() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x40, 99);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        t.peripheral().pulses.lock().clear();
        t.poke_n(0x05, 1, 1 << 5); // CMD = RETRIGGER
        assert_eq!(*t.peripheral().pulses.lock(), [L_DMA_OVF]);
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let t = tcc0();
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 9);
        assert_eq!(t.debug_peek_n(0x34, 4), 9);
        assert_eq!(t.current_tick(), 9);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = tcc0();
        a.poke(0x40, 1000);
        a.poke(0x3c, DSBOTH | 1 << 7);
        a.poke(0x14, 0x0302_0f01);
        a.poke(0x00, 2 << 8 | ENABLE);
        periph::run_for(&a, 777);
        let b = tcc0();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x34), a.peek(0x34));
        assert_eq!(b.current_tick(), a.current_tick());
    }
