    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::tickin::probe::watch;

    const KEY: u32 = PASSWORD << 16;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;
    const PWRUP0: u64 = 0x8c;
    const BOOT0: u64 = 0xd0;

    fn read(dev: &Powman, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Powman, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Powman, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// The SDK's `powman_timer_get_ms`: upper, lower, upper again.
    fn get_ms(dev: &Powman) -> u64 {
        let mut hi = read(dev, READ_TIME_UPPER);
        loop {
            let lo = read(dev, READ_TIME_LOWER);
            let next_hi = read(dev, READ_TIME_UPPER);
            if hi == next_hi {
                return (u64::from(hi) << 32) | u64::from(lo);
            }
            hi = next_hi;
        }
    }

    /// The SDK's `powman_timer_set_ms` on a stopped timer.
    fn set_ms(dev: &Powman, ms: u64) {
        for i in 0..4u64 {
            let part = (ms >> (16 * i)) as u32 & 0xffff;
            write(dev, 0x6c - 4 * i, KEY | part);
        }
    }

    /// The SDK's `powman_timer_enable_alarm_at_ms`.
    fn enable_alarm_at(dev: &Powman, ms: u64) {
        write(dev, SET + INTE, INT_TIMER);
        write(dev, CLR + TIMER, KEY | TIMER_ALARM_ENAB);
        for i in 0..4u64 {
            let part = (ms >> (16 * i)) as u32 & 0xffff;
            write(dev, 0x84 - 4 * i, KEY | part);
        }
        write(dev, CLR + TIMER, KEY | TIMER_ALARM);
        write(dev, SET + TIMER, KEY | TIMER_ALARM_ENAB);
    }

    #[test]
    fn the_time_is_read_where_its_reader_stands() {
        let dev = Powman::default();
        let (_w, irq) = watch(&dev, IRQ_TIMER_PIN);
        set_ms(&dev, 0xffff_fffe);
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        enable_alarm_at(&dev, 0x1_0000_0002);
        let regs = &dev.regs;
        let at = Device::current_tick(&dev) + 3;

        // Three ticks into the round: three more, carry included.
        assert_eq!(regs.read_register(READ_TIME_LOWER, at), 1);
        assert_eq!(regs.read_register(READ_TIME_UPPER, at), 1);
        assert_eq!(get_ms(&dev), 0xffff_fffe, "the device did not move");
        // Looking past the alarm does not ring it.
        assert_eq!(regs.read_register(READ_TIME_LOWER, at + 2), 3);
        assert!(!irq.is_high());
        run(&dev, 4);
        assert!(irq.is_high(), "on the device's own tick");

        // A stopped timer reads the same from anywhere.
        write(&dev, CLR + TIMER, KEY | TIMER_RUN);
        let at = Device::current_tick(&dev) + 3;
        assert_eq!(regs.read_register(READ_TIME_LOWER, at), 2);
    }

    /// §7.3.1's table, for the four chip-level resets a watchdog event can
    /// be: what `CHIP_RESET` records, what POWMAN keeps, and which of the two
    /// outputs is pulsed.
    #[test]
    fn a_watchdog_event_is_the_chip_level_reset_wdsel_selects() {
        use crate::dev::rp2::resetin::testkit::strobe;

        let dev = Powman::default();
        let (_w1, chip) = watch(&dev, CHIP_RESET_PIN);
        let (_w2, isolate) = watch(&dev, ISOLATE_PIN);
        write(&dev, SCRATCH0, 0x1234_5678);
        write(&dev, BOOT0, 0xb007_c0d3);
        // Not a reset value: a POWMAN reset puts it back.
        write(&dev, 0x3c, KEY | 0x123);
        write(&dev, TIMER, KEY | TIMER_RUN);
        run(&dev, 7);

        // Nothing selected: the event is not POWMAN's business.
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_POR);
        assert_eq!((chip.rises(), isolate.rises()), (0, 0));

        // The power-on state machine alone.
        write(&dev, WDSEL, KEY | WDSEL_RESET_RSM);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_WATCHDOG_RESET_RSM);
        assert_eq!((chip.rises(), isolate.rises()), (1, 0));
        assert_eq!(read(&dev, 0x3c), 0x123, "POWMAN itself is untouched");
        assert_eq!(get_ms(&dev), 7);

        // The switched core: the pads are isolated first.
        write(&dev, WDSEL, KEY | WDSEL_RESET_SWCORE);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE);
        assert_eq!((chip.rises(), isolate.rises()), (2, 1));
        assert_eq!(read(&dev, 0x3c), 0x123);

        // POWMAN too: its defaults and its timer, but not the scratch.
        write(&dev, WDSEL, KEY | WDSEL_RESET_POWMAN | WDSEL_RESET_RSM);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN);
        assert_eq!((chip.rises(), isolate.rises()), (3, 2));
        assert_eq!(read(&dev, 0x3c), 0x40, "POW_FASTDIV is back at reset");
        assert_eq!(read(&dev, WDSEL), 0);
        assert_eq!(read(&dev, TIMER) & TIMER_RUN, 0);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);
        assert_eq!(read(&dev, BOOT0), 0xb007_c0d3);

        write(&dev, WDSEL, KEY | WDSEL_RESET_POWMAN_ASYNC);
        strobe(&dev, WATCHDOG_PIN);
        assert_eq!(
            read(&dev, CHIP_RESET),
            CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC
        );
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);
    }

    /// pico-sdk's `powman_enable_alarm_wakeup_at_ms` and
    /// `powman_set_power_state(POWMAN_POWER_STATE_NONE)`, then nothing until
    /// the alarm.
    #[test]
    fn a_powered_down_core_comes_back_on_the_alarm_through_a_chip_reset() {
        let dev = Powman::default();
        let (_w1, off) = watch(&dev, SWCORE_OFF_PIN);
        let (_w2, isolate) = watch(&dev, ISOLATE_PIN);
        let (_w3, chip) = watch(&dev, CHIP_RESET_PIN);
        let (_w4, alarm) = watch(&dev, ALARM_PIN);
        write(&dev, SCRATCH0, 0x5ca1_ab1e);
        write(&dev, TIMER, KEY | TIMER_RUN);
        run(&dev, 10);
        write(&dev, 0x84, KEY | 50); // ALARM_TIME_15TO0
        write(&dev, SET + TIMER, KEY | TIMER_ALARM_ENAB | TIMER_PWRUP_ON_ALARM);

        // Everything off: 1 means powered down.
        write(&dev, STATE, KEY | 0xf0);
        assert_ne!(read(&dev, STATE) & STATE_WAITING, 0, "the SDK polls for this");
        assert!(!off.is_high(), "not inside the write");
        run(&dev, 1);
        assert!(off.is_high());
        assert_eq!(isolate.rises(), 1);
        assert_eq!(read(&dev, STATE) & 0xf, 0xf);
        assert_eq!(read(&dev, STATE) & STATE_WAITING, 0);

        run(&dev, 38);
        assert!(off.is_high(), "one tick short of the alarm");
        assert_eq!(chip.rises(), 0);
        run(&dev, 1);
        assert!(!off.is_high());
        assert_eq!((chip.rises(), alarm.rises()), (1, 1));
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_SWCORE_PD);
        assert_eq!(read(&dev, LAST_SWCORE_PWRUP), PWRUP_ALARM);
        assert_eq!(read(&dev, STATE) & 0xff, 0, "P0.0");
        assert_eq!(read(&dev, SCRATCH0), 0x5ca1_ab1e);
        assert_eq!(get_ms(&dev), 50, "the clock ran through it");
    }

    /// pico-sdk's `powman_enable_gpio_wakeup` and a power-down that only a
    /// pin brings back (§6.2.3.2, `PWRUPn`): the edge is latched in `STATUS`
    /// and names itself in `LAST_SWCORE_PWRUP`; a source already standing
    /// when the request is written makes POWMAN ignore it.
    #[test]
    fn a_gpio_power_up_source_wakes_a_powered_down_core() {
        use crate::dev::rp2::pins::testkit::mux;
        let dev = Powman::default();
        let bank = PinBank::bank0(30);
        dev.attach_banks(Some(Arc::clone(&bank)), None);
        let (_w1, off) = watch(&dev, SWCORE_OFF_PIN);
        let (_w2, chip) = watch(&dev, CHIP_RESET_PIN);
        mux(&bank, 8, 5);
        mux(&bank, 9, 5);

        // A level source already at its level: the request is ignored.
        bank.set_external(9, Some(true));
        write(&dev, PWRUP0 + 4, KEY | 9 | PWRUP_DIRECTION);
        write(&dev, SET + PWRUP0 + 4, KEY | PWRUP_ENABLE);
        assert_ne!(read(&dev, PWRUP0 + 4) & PWRUP_RAW_STATUS, 0, "GPIO 9 reads high");
        assert_eq!(read(&dev, CURRENT_PWRUP_REQ), 1 << 2);
        write(&dev, STATE, KEY | 0xf0);
        assert_eq!(read(&dev, STATE) & (STATE_REQ_IGNORED | STATE_WAITING), STATE_REQ_IGNORED);
        write(&dev, CLR + STATE, KEY | STATE_REQ_IGNORED);
        assert_eq!(read(&dev, STATE) & STATE_REQ_IGNORED, 0, "write-one-to-clear");
        write(&dev, CLR + PWRUP0 + 4, KEY | PWRUP_ENABLE);
        assert_eq!(read(&dev, CURRENT_PWRUP_REQ), 0);

        // A rising edge on GPIO 8, armed the SDK's way.
        write(&dev, PWRUP0, KEY | PWRUP_MODE_EDGE | PWRUP_DIRECTION | 8);
        write(&dev, CLR + PWRUP0, KEY | PWRUP_STATUS);
        write(&dev, SET + PWRUP0, KEY | PWRUP_ENABLE);
        write(&dev, STATE, KEY | 0xf0);
        run(&dev, 1);
        assert!(off.is_high());
        run(&dev, 50);
        assert!(off.is_high(), "nothing but the pin");
        bank.set_external(8, Some(true));
        assert_ne!(read(&dev, PWRUP0) & PWRUP_STATUS, 0, "the edge is latched");
        run(&dev, 1);
        assert!(!off.is_high());
        assert_eq!(chip.rises(), 1);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_SWCORE_PD);
        assert_eq!(read(&dev, LAST_SWCORE_PWRUP), 1 << 1, "PWRUP0");
        write(&dev, PWRUP0, KEY | PWRUP_STATUS);
        assert_eq!(read(&dev, PWRUP0) & PWRUP_STATUS, 0);

        // The latch is state.
        let restored = Powman::default();
        crate::dev::rp2::round_trip(&dev, &restored);
    }

    /// A board that cannot stop its processors: the request waits for ever,
    /// as it did before there was anything to wire.
    #[test]
    fn without_a_hold_to_drive_a_power_down_stays_waiting() {
        let dev = Powman::default();
        write(&dev, STATE, KEY | 0xf0);
        run(&dev, 100);
        assert_ne!(read(&dev, STATE) & STATE_WAITING, 0);
        assert_eq!(read(&dev, STATE) & 0xf, 0);
    }

    /// The DORMANT state's wake: the alarm *event*, with no interrupt
    /// enabled (§6.5.3.1).
    #[test]
    fn the_alarm_pulses_its_output_once_when_it_fires() {
        let dev = Powman::default();
        let (_w, alarm) = watch(&dev, ALARM_PIN);
        write(&dev, TIMER, KEY | TIMER_RUN);
        write(&dev, 0x84, KEY | 5);
        write(&dev, SET + TIMER, KEY | TIMER_ALARM_ENAB);
        run(&dev, 4);
        assert_eq!(alarm.rises(), 0);
        run(&dev, 1);
        assert_eq!(alarm.rises(), 1);
        assert!(!alarm.is_high(), "a pulse");
        run(&dev, 100);
        assert_eq!(alarm.rises(), 1);
    }

    #[test]
    fn the_power_on_values() {
        let dev = Powman::default();
        for (offset, _, reset) in STORAGE {
            if *offset != SEQ_CFG {
                assert_eq!(read(&dev, *offset), *reset, "{offset:#x}");
            }
        }
        assert_eq!(read(&dev, SEQ_CFG), 0x0010_11f0);
        assert_eq!(read(&dev, CHIP_RESET), CHIP_RESET_HAD_POR);
        assert_eq!(read(&dev, CHIP_RESET) & (1 << 4), 0, "no rescue");
        assert_eq!(read(&dev, STATE), 0, "all on, nothing changing");
        assert_eq!(read(&dev, VREG_STS), VREG_STS_VOUT_OK);
        assert_eq!(read(&dev, TIMER), 0);
        assert_eq!(read(&dev, BADPASSWD), 0);
        assert_eq!(read(&dev, 0x9c), 0);
        assert_eq!(read(&dev, 0xf0), 0);
    }

    #[test]
    fn a_write_without_the_password_is_ignored_and_flagged() {
        let dev = Powman::default();
        write(&dev, 0x0c, 0x00f0);
        assert_eq!(read(&dev, 0x0c), 0x00b0);
        assert_eq!(read(&dev, BADPASSWD), 1);
        // Clearing the flag needs the password too.
        write(&dev, BADPASSWD, 1);
        assert_eq!(read(&dev, BADPASSWD), 1);
        write(&dev, BADPASSWD, KEY | 1);
        assert_eq!(read(&dev, BADPASSWD), 0);

        // With it, the low 16 bits land, masked; the password never reads.
        write(&dev, 0x0c, KEY | 0xffff);
        assert_eq!(read(&dev, 0x0c), 0x01f2);
        assert_eq!(read(&dev, BADPASSWD), 0);
        // The password is needed through an alias as well.
        write(&dev, CLR + 0x0c, 0x0002);
        assert_eq!(read(&dev, 0x0c), 0x01f2);
        assert_eq!(read(&dev, BADPASSWD), 1);
        write(&dev, CLR + 0x0c, KEY | 0x0002);
        assert_eq!(read(&dev, 0x0c), 0x01f0);
        // A read-only register in the protected range flags too.
        write(&dev, CLR + BADPASSWD, KEY | 1);
        write(&dev, READ_TIME_LOWER, 5);
        assert_eq!(read(&dev, BADPASSWD), 1);
        // UNLOCK does not relock.
        write(&dev, SET + VREG_CTRL, KEY | VREG_CTRL_UNLOCK);
        write(&dev, VREG_CTRL, KEY | 0x8050);
        assert_eq!(read(&dev, VREG_CTRL), 0x8050 | VREG_CTRL_UNLOCK);
    }

    #[test]
    fn the_unprotected_registers_take_32_bits() {
        let dev = Powman::default();
        write(&dev, SCRATCH0, 0x1234_5678);
        write(&dev, SCRATCH0 + 0x1c, 0xffff_ffff);
        write(&dev, BOOT0, 0xb007_c0d3);
        write(&dev, CLR + BOOT3, 0);
        assert_eq!(read(&dev, SCRATCH0), 0x1234_5678);
        assert_eq!(read(&dev, SCRATCH0 + 0x1c), 0xffff_ffff);
        assert_eq!(read(&dev, BOOT0), 0xb007_c0d3);
        write(&dev, SET + INTE, 0xffff_ffff);
        assert_eq!(read(&dev, INTE), INT_MASK);
        assert_eq!(read(&dev, BADPASSWD), 0);
    }

    #[test]
    fn the_boot_rom_sequence() {
        // NOTES-bootrom §1.3 steps 1, 9 and 10.
        let dev = Powman::default();
        assert_eq!(read(&dev, CHIP_RESET) & (1 << 4), 0);
        write(&dev, BOOTDIS, KEY | 1);
        assert_eq!(read(&dev, BOOTDIS), 0);
        // Firmware had enabled a wake-up source and power-up on alarm.
        write(&dev, SET + PWRUP0, KEY | 0x40);
        write(&dev, SET + TIMER, KEY | 0x20);
        assert_eq!(read(&dev, PWRUP0), 0x7f);
        for i in 0..4 {
            write(&dev, CLR + PWRUP0 + 4 * i, KEY | 0x40);
        }
        write(&dev, CLR + TIMER, KEY | 0x20);
        assert_eq!(read(&dev, PWRUP0), 0x3f, "only ENABLE went");
        assert_eq!(read(&dev, TIMER), 0);
        assert_eq!(read(&dev, STATE) & (1 << 13), 0);
        write(&dev, STATE, KEY);
        assert_eq!(read(&dev, STATE), 0);
        assert_eq!(read(&dev, BADPASSWD), 0);
        // The ROM's byte load of BOOTDIS.
        let mut byte = [0xffu8];
        Aliased(Arc::clone(&dev.regs))
            .read(BOOTDIS, &mut byte, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(byte[0], 0);
        // NEXT sets and does not clear.
        write(&dev, BOOTDIS, KEY | 2);
        write(&dev, BOOTDIS, KEY);
        write(&dev, CLR + BOOTDIS, KEY | 2);
        assert_eq!(read(&dev, BOOTDIS), BOOTDIS_NEXT);
    }

    #[test]
    fn power_state_requests_settle_at_once() {
        let dev = Powman::default();
        // `powman_set_power_state`: SRAM1 off, the rest on.
        write(&dev, CLR + STATE, KEY | (1 << 8));
        write(&dev, STATE, KEY | (0b0001 << 4));
        assert_eq!(read(&dev, STATE), (0b0001 << 4) | 0b0001);
        // SRAM1 back on while SRAM0 goes off: a mixed request.
        write(&dev, STATE, KEY | (0b0010 << 4));
        assert_eq!(
            read(&dev, STATE),
            STATE_BAD_SW_REQ | (0b0010 << 4),
            "the power-up happened, the power-down did not"
        );
        // SWCORE on with XIP off is invalid.
        write(&dev, STATE, KEY | (0b0100 << 4));
        assert_ne!(read(&dev, STATE) & STATE_BAD_SW_REQ, 0);
        assert_eq!(read(&dev, STATE) & 0xf, 0);
        // SWCORE off: WAITING, which is where the SDK returns.
        write(&dev, STATE, KEY | (0b1111 << 4));
        assert_eq!(read(&dev, STATE), STATE_WAITING | (0b1111 << 4));
        // And the request can be cancelled.
        write(&dev, STATE, KEY);
        assert_eq!(read(&dev, STATE), 0);
    }

    #[test]
    fn the_aon_timer_counts_milliseconds_and_rings() {
        let dev = Powman::default();
        let (_wt, irq_timer) = watch(&dev, IRQ_TIMER_PIN);
        let (_wp, irq_pow) = watch(&dev, IRQ_POW_PIN);
        run(&dev, 100);
        assert_eq!(get_ms(&dev), 0, "not running");

        // `aon_timer_start`: pick XOSC, set the time, run.
        write(&dev, SET + TIMER, KEY | TIMER_USE_XOSC);
        assert_eq!(read(&dev, TIMER), 0, "self-clearing, and USING waits for RUN");
        set_ms(&dev, 0x0001_0000_fff0);
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        assert_eq!(read(&dev, TIMER), TIMER_RUN | TIMER_USING_XOSC);
        assert_eq!(get_ms(&dev), 0x0001_0000_fff0);
        run(&dev, 0x20);
        assert_eq!(get_ms(&dev), 0x0001_0001_0010);

        enable_alarm_at(&dev, 0x0001_0001_0010 + 250);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + 250)
        );
        run(&dev, 249);
        assert!(!irq_timer.is_high());
        run(&dev, 1);
        assert!(irq_timer.is_high());
        assert!(!irq_pow.is_high());
        assert_ne!(read(&dev, TIMER) & TIMER_ALARM, 0);
        assert_eq!(read(&dev, INTR), INT_TIMER);
        assert_eq!(read(&dev, INTS), INT_TIMER);
        assert_eq!(Device::next_event_tick(&dev), None);

        // `powman_timer_disable_alarm`, then `powman_clear_alarm`.
        write(&dev, CLR + INTE, INT_TIMER);
        assert!(!irq_timer.is_high());
        write(&dev, CLR + TIMER, KEY | TIMER_ALARM_ENAB);
        assert_ne!(read(&dev, TIMER) & TIMER_ALARM, 0, "still latched");
        write(&dev, CLR + TIMER, KEY | TIMER_ALARM);
        assert_eq!(read(&dev, TIMER), TIMER_RUN | TIMER_USING_XOSC);

        // Stop: the count holds. Start: it reloads from SET_TIME.
        write(&dev, CLR + TIMER, KEY | TIMER_RUN);
        let stopped = get_ms(&dev);
        run(&dev, 1000);
        assert_eq!(get_ms(&dev), stopped);
        write(&dev, SET + TIMER, KEY | TIMER_RUN | TIMER_USE_LPOSC);
        assert_eq!(read(&dev, TIMER), TIMER_RUN | TIMER_USING_LPOSC);
        assert_eq!(get_ms(&dev), 0x0001_0000_fff0);
        // CLEAR zeroes it without stopping it.
        write(&dev, SET + TIMER, KEY | TIMER_CLEAR);
        run(&dev, 3);
        assert_eq!(get_ms(&dev), 3);
        // INTF forces the power interrupt.
        write(&dev, INTE, 0b1001);
        write(&dev, INTF, 0b0001);
        assert!(irq_pow.is_high());
        assert!(!irq_timer.is_high());
    }

    #[test]
    fn only_a_power_on_resets_the_always_on_domain() {
        let dev = Powman::default();
        write(&dev, SCRATCH0, 0xcafe_f00d);
        write(&dev, BOOT0, 0xb007_c0d3);
        write(&dev, SET + CHIP_RESET, KEY | CHIP_RESET_DOUBLE_TAP);
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        run(&dev, 40);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(read(&dev, SCRATCH0), 0xcafe_f00d);
        assert_eq!(read(&dev, BOOT0), 0xb007_c0d3);
        assert_eq!(
            read(&dev, CHIP_RESET),
            CHIP_RESET_HAD_POR | CHIP_RESET_DOUBLE_TAP
        );
        run(&dev, 2);
        assert_eq!(get_ms(&dev), 42, "the timer ran through the reset");
        Device::reset(&dev, ResetKind::Wake);
        assert_eq!(read(&dev, SCRATCH0), 0xcafe_f00d);

        let tick = Device::current_tick(&dev);
        Device::reset(&dev, ResetKind::Cold);
        let mut fresh = State::power_on();
        fresh.tick = tick;
        assert_eq!(*dev.regs.state.lock(), fresh);
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Powman::default();
        write(&dev, SET + TIMER, KEY | TIMER_RUN);
        Device::advance_to(&dev, 5);
        assert_eq!(
            dev.regs.read_reg(READ_TIME_LOWER, MemAttrs::DEBUG).unwrap(),
            5
        );
        assert!(
            dev.regs
                .write_reg(0x0c, 1, AliasOp::Write, MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(read(&dev, BADPASSWD), 0);
    }

    #[test]
    fn a_snapshot_mid_count_rings_at_the_same_tick() {
        let saved = Powman::default();
        write(&saved, SCRATCH0 + 4, 0x5555_aaaa);
        write(&saved, 0x0c, KEY | 0x00f0);
        write(&saved, 0x0c, 0);
        write(&saved, STATE, KEY | (0b0011 << 4));
        write(&saved, SET + TIMER, KEY | TIMER_USE_XOSC);
        set_ms(&saved, 1_000_000);
        write(&saved, SET + TIMER, KEY | TIMER_RUN);
        enable_alarm_at(&saved, 1_000_500);
        run(&saved, 123);

        let restored = Powman::default();
        let (_w, irq_timer) = watch(&restored, IRQ_TIMER_PIN);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on());
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(
            Device::next_event_tick(&restored),
            Some(Device::current_tick(&restored) + 377)
        );
        assert_eq!(read(&restored, BADPASSWD), 1);
        assert_eq!(read(&restored, STATE), (0b0011 << 4) | 0b0011);
        run(&restored, 376);
        assert!(!irq_timer.is_high());
        run(&restored, 1);
        assert!(irq_timer.is_high());
        assert_eq!(get_ms(&restored), 1_000_500);
        assert_eq!(
            read(&restored, TIMER),
            TIMER_RUN | TIMER_ALARM_ENAB | TIMER_ALARM | TIMER_USING_XOSC
        );
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        assert!(register(&mut reg).is_err());
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        assert!(dev.region("").is_some());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(IRQ_TIMER_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        let ids = crate::core::wire::WireIdAllocator::new();
        let wire = crate::core::wire::Wire::builder()
            .source(ids.alloc())
            .build_shared();
        assert!(dev.connect("irq", WireSource::new(wire, ids.alloc())).is_err());
    }
