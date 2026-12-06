    use super::super::timer::probe::watch;
    use super::*;

    const HZ: u32 = 26_000_000;

    fn read(dev: &Rtc, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn write(dev: &Rtc, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Rtc, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `rtc_timer_set_mode`: read-modify-write of the two enables.
    fn set_mode(dev: &Rtc, read_enable: bool, write_enable: bool) {
        let rc = read(dev, REGISTER_CTRL) & !3;
        write(
            dev,
            REGISTER_CTRL,
            rc | u32::from(read_enable) | (u32::from(write_enable) << 1),
        );
    }

    fn setting(dev: &Rtc, offset: u64, value: u32) {
        set_mode(dev, false, true);
        write(dev, offset, value);
        set_mode(dev, true, false);
    }

    /// `rtc_init`: unprotect, the crystal's frequency, count 1, running.
    fn sdk_init(dev: &Rtc) {
        let rc = read(dev, REGISTER_CTRL);
        write(
            dev,
            REGISTER_CTRL,
            rc | (0xfe << 13) | (0xfe << 21) | (3 << 29),
        );
        setting(dev, INITIAL_COUNT, HZ);
        setting(dev, CURRENT_COUNT, 1);
        set_mode(dev, true, false);
    }

    /// `rtc_timer_set`, field packing as `rtc_timer_set_tm` does it.
    fn sdk_set(dev: &Rtc, ymd: (u32, u32, u32), hms: (u32, u32, u32), week: u32) {
        let (y, mo, d) = ymd;
        let (h, mi, s) = hms;
        set_mode(dev, false, true);
        write(dev, DATE, ((y % 100) << 20) | (mo << 16) | (d << 8) | week);
        write(dev, TIME, (h << 24) | (mi << 16) | (s << 10));
        // Garbage in `leap_year`, as the SDK's uninitialised struct has.
        write(dev, EXTENDED, (y / 100) | 0xffff_ffe0);
        set_mode(dev, true, false);
    }

    fn now(dev: &Rtc) -> Calendar {
        let s = dev.regs.state.lock();
        s.calendar()
    }

    #[test]
    fn the_start_property_sets_the_calendar() {
        let dev = Rtc::new(&Props::new()).unwrap();
        let cal = now(&dev);
        assert_eq!(cal.full_year(), 2019);
        assert_eq!((cal.month, cal.day, cal.week), (1, 1, 2), "a Tuesday");
        assert_eq!((cal.hour, cal.minute, cal.second), (0, 0, 0));
        // 2000-02-29 12:34:56, a Tuesday.
        let dev = Rtc::new(&Props::new().with("start", 951_827_696u64)).unwrap();
        let cal = now(&dev);
        assert_eq!(
            (cal.full_year(), cal.month, cal.day, cal.week),
            (2000, 2, 29, 2)
        );
        assert_eq!((cal.hour, cal.minute, cal.second), (12, 34, 56));
        assert_eq!(read(&dev, EXTENDED), 20 | (1 << 5));
        assert!(Rtc::new(&Props::new().with("start", MAX_START + 1)).is_err());
        let last = Calendar::from_unix(MAX_START);
        assert_eq!((last.full_year(), last.month, last.day), (3199, 12, 31));
        assert_eq!((last.hour, last.minute, last.second), (23, 59, 59));
    }

    #[test]
    fn a_paused_clock_stands_still_and_writes_need_the_enable() {
        let dev = Rtc::with_start(0);
        write(&dev, INITIAL_COUNT, 5);
        assert_eq!(read(&dev, INITIAL_COUNT), 0, "no write enable");
        run(&dev, 100_000);
        assert_eq!(now(&dev), Calendar::from_unix(0));
        // Enabled but masked: the timer mask lets only the seconds through.
        write(&dev, REGISTER_CTRL, RC_WRITE_ENABLE | (M_SECOND << 13));
        write(&dev, TIME, (5 << 24) | (6 << 16) | (7 << 10));
        assert_eq!(read(&dev, TIME), 7 << 10);
        write(&dev, INITIAL_COUNT, 5);
        assert_eq!(read(&dev, INITIAL_COUNT), 0, "the initial count mask");
    }

    #[test]
    fn a_second_rolls_over_a_leap_day_into_march() {
        let dev = Rtc::with_start(0);
        sdk_init(&dev);
        sdk_set(&dev, (2024, 2, 28), (23, 59, 59), 3);
        assert_eq!(
            read(&dev, EXTENDED),
            20 | (1 << 5),
            "leap computed, not written"
        );
        // `initial_count` counts from 1: the second ends on the 26 millionth.
        run(&dev, u64::from(HZ) - 1);
        assert_eq!(now(&dev).second, 59);
        assert_eq!(read(&dev, CURRENT_COUNT), HZ);
        run(&dev, 1);
        let cal = now(&dev);
        assert_eq!((cal.month, cal.day, cal.week), (2, 29, 4));
        assert_eq!((cal.hour, cal.minute, cal.second), (0, 0, 0));
        assert_eq!(read(&dev, CURRENT_COUNT), 1);
        run(&dev, u64::from(HZ) * 86_400);
        let cal = now(&dev);
        assert_eq!((cal.month, cal.day, cal.week), (3, 1, 5));

        // Not a leap year: 2100-02-28 → 03-01; and the century rolls.
        sdk_set(&dev, (2100, 2, 28), (23, 59, 59), 0);
        run(&dev, u64::from(HZ));
        let cal = now(&dev);
        assert_eq!((cal.full_year(), cal.month, cal.day), (2100, 3, 1));
        sdk_set(&dev, (2099, 12, 31), (23, 59, 59), 4);
        run(&dev, u64::from(HZ));
        let cal = now(&dev);
        assert_eq!(
            (cal.full_year(), cal.month, cal.day, cal.week),
            (2100, 1, 1, 5)
        );
        assert_eq!(read(&dev, EXTENDED), 21);
        // A thirty-day month.
        sdk_set(&dev, (2023, 4, 30), (23, 59, 59), 0);
        run(&dev, u64::from(HZ));
        assert_eq!((now(&dev).month, now(&dev).day), (5, 1));
    }

    #[test]
    fn many_days_at_once_agree_with_one_second_at_a_time() {
        // 2020-02-20, twenty days across a leap day.
        const FROM: u64 = 1_582_156_800;
        const SPAN: u64 = 20 * 86_400 + 12_345;
        let mut bulk = Calendar::from_unix(FROM);
        let mut step = bulk;
        bulk.add_seconds(SPAN);
        for _ in 0..SPAN {
            step.add_seconds(1);
        }
        assert_eq!(bulk, step);
        assert_eq!(bulk, Calendar::from_unix(FROM + SPAN));
        assert_eq!((bulk.month, bulk.day, bulk.week), (3, 11, 3));
    }

    #[test]
    fn the_alarm_and_the_tick_interrupt() {
        let dev = Rtc::with_start(0);
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_init(&dev);
        sdk_set(&dev, (2024, 6, 1), (8, 0, 55), 6);
        // `rtc_alarm_set(2024, 6, 1, 8, 0, 58)` with every field compared.
        set_mode(&dev, false, true);
        write(&dev, ALARM_DATE, (24 << 20) | (6 << 16) | (1 << 8) | 6);
        write(&dev, ALARM_TIME, (8 << 24) | (58 << 10));
        let mask = M_SECOND | M_MINUTE | M_HOUR | M_DAY | M_MONTH | M_YEAR;
        write(&dev, INTERRUPT_CTRL, (mask << 24) | IC_ALARM_ENABLE);
        set_mode(&dev, true, false);
        assert_eq!(read(&dev, ALARM_TIME), (8 << 24) | (58 << 10));
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + u64::from(HZ))
        );
        run(&dev, 2 * u64::from(HZ));
        assert_eq!(irq.rises(), 0);
        run(&dev, u64::from(HZ) - 1);
        assert_eq!(irq.rises(), 0, "one count short");
        run(&dev, 1);
        assert_eq!(irq.rises(), 1, "at 08:00:58");
        assert!(!irq.is_high(), "a pulse");
        run(&dev, u64::from(HZ));
        assert_eq!(irq.rises(), 1);

        // The tick interrupt, minute mode: at 08:01:00 only.
        setting(&dev, INTERRUPT_CTRL, IC_TICK_ENABLE | (1 << 2));
        run(&dev, u64::from(HZ));
        assert_eq!(irq.rises(), 2, "08:01:00");
        run(&dev, 59 * u64::from(HZ));
        assert_eq!(irq.rises(), 2);
        run(&dev, u64::from(HZ));
        assert_eq!(irq.rises(), 3, "08:02:00");

        // No interrupt enabled: no events.
        setting(&dev, INTERRUPT_CTRL, 0);
        assert_eq!(Device::next_event_tick(&dev), None);
    }

    #[test]
    fn debug_access() {
        let dev = Rtc::with_start(0);
        sdk_init(&dev);
        let mut b = [0u8; 4];
        dev.regs
            .read(CURRENT_COUNT, &mut b, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u32::from_le_bytes(b), 1);
        assert!(dev.regs.write(DATE, &[0; 4], MemAttrs::DEBUG).is_err());
        // A byte write to the enables, as a bit-field store may compile.
        dev.regs
            .write(REGISTER_CTRL, &[2], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, REGISTER_CTRL) & 3, 2);
        assert_eq!(read(&dev, REGISTER_CTRL) >> 29, 3, "the rest kept");
    }

    #[test]
    fn a_snapshot_mid_second_reaches_the_alarm_at_the_same_tick() {
        let saved = Rtc::with_start(0);
        sdk_init(&saved);
        sdk_set(&saved, (2030, 1, 1), (0, 0, 0), 2);
        setting(&saved, ALARM_TIME, 3 << 10);
        setting(&saved, INTERRUPT_CTRL, (M_SECOND << 24) | IC_ALARM_ENABLE);
        run(&saved, 2 * u64::from(HZ) + 12_345);

        let restored = Rtc::with_start(0);
        let (_w, irq) = watch(&restored, IRQ_PIN);
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        run(&restored, u64::from(HZ) - 12_346);
        assert_eq!(irq.rises(), 0);
        run(&restored, 1);
        assert_eq!(irq.rises(), 1);
        assert_eq!(now(&restored).second, 3);
    }

    #[test]
    fn a_warm_reset_keeps_the_calendar() {
        let dev = Rtc::with_start(DEFAULT_START);
        sdk_init(&dev);
        run(&dev, 5 * u64::from(HZ));
        let cal = now(&dev);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(now(&dev), cal);
        assert_eq!(read(&dev, REGISTER_CTRL), 0);
        assert_eq!(read(&dev, INITIAL_COUNT), 0);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(IRQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
    }
