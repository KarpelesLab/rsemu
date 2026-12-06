use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

fn timg(chip: Chip) -> (Timg, Arc<Probe>) {
    let t = Timg::build(
        chip,
        0,
        40_000_000,
        150_000,
        Arc::new(ResetCause::default()),
    );
    let p = Probe::new();
    t.connect("t0", probe_wire(&p)).unwrap();
    t.announce("");
    (t, p)
}

fn w(t: &Timg, off: u32, v: u32) {
    Regs(Arc::clone(&t.shared)).write(off, v, !0);
}

#[test]
fn the_counter_counts_divided_ticks_and_latches_on_update() {
    let (t, _) = timg(Chip::Esp32);
    // Divider 80: one count per microsecond at 80 MHz.
    w(&t, CONFIG, EN | INCREASE | (80 << 13));
    t.advance_to(8000);
    w(&t, UPDATE, 0);
    assert_eq!(t.peek(LO), 100);
    assert_eq!(t.peek(HI), 0);
    // Divider 1 divides by 2, 0 by 65536.
    assert_eq!(State::reset(Chip::Esp32, 0).divider(0), 2);
    let mut s = State::reset(Chip::Esp32, 0);
    s.set(CONFIG, 0);
    assert_eq!(s.divider(0), 65536);
}

#[test]
fn an_alarm_raises_the_interrupt_clears_alarm_en_and_reloads() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let (t, irq) = timg(chip);
        let (ena, raw, _, clr) = int_regs(chip);
        w(&t, ena, 1);
        w(&t, ALARMLO, 50);
        w(&t, LOADLO, 7);
        w(
            &t,
            CONFIG,
            EN | INCREASE | AUTORELOAD | ALARM_EN | LEVEL_INT_EN | (2 << 13),
        );
        assert_eq!(t.next_event_tick(), Some(100));
        t.advance_to(99);
        assert!(!irq.high());
        t.advance_to(100);
        assert!(irq.high());
        assert_eq!(t.peek(raw) & 1, 1);
        assert_eq!(t.peek(CONFIG) & ALARM_EN, 0, "ALARM_EN clears itself");
        w(&t, UPDATE, 0);
        assert_eq!(t.peek(LO), 7, "reloaded");
        w(&t, clr, 1);
        assert!(!irq.high());
        assert_eq!(t.next_event_tick(), None, "disarmed");
    }
}

#[test]
fn the_esp32s_lac_timer_counts_latches_and_alarms() {
    let (t, _) = timg(Chip::Esp32);
    let lact = Probe::new();
    t.connect("lact", probe_wire(&lact)).unwrap();
    let (ena, raw, _, clr) = int_regs(Chip::Esp32);
    // As esp_timer sets it up: divider 40 (2 MHz at 80 MHz), counting up.
    w(&t, LACT_CONFIG, EN | INCREASE | (40 << 13));
    t.advance_to(4000);
    w(&t, LACT_BASE + UPDATE, 0);
    assert_eq!(t.peek(LACT_BASE + LO), 100);
    // An alarm at count 150, which is tick 6000.
    w(&t, ena, INT_LACT);
    w(&t, LACT_BASE + ALARMLO, 150);
    w(&t, LACT_BASE + ALARMLO + 4, 0);
    w(
        &t,
        LACT_CONFIG,
        EN | INCREASE | ALARM_EN | LEVEL_INT_EN | (40 << 13),
    );
    t.advance_to(5999);
    assert!(!lact.high());
    t.advance_to(6000);
    assert!(lact.high());
    assert_eq!(t.peek(raw) & INT_LACT, INT_LACT);
    assert_eq!(t.peek(raw) & INT_WDT, 0, "not the watchdog's bit");
    w(&t, clr, INT_LACT);
    assert!(!lact.high());
    // The S3's groups have none: 0x70 is its interrupt enable.
    let (s3, _) = timg(Chip::Esp32S3);
    w(&s3, 0x70, 1);
    assert_eq!(s3.next_event_tick(), None);
}

#[test]
fn an_alarm_already_passed_fires_at_once() {
    let (t, irq) = timg(Chip::Esp32S3);
    w(&t, 0x70, 1);
    w(&t, CONFIG, EN | INCREASE | (2 << 13));
    t.advance_to(1000);
    w(&t, ALARMLO, 10);
    w(&t, CONFIG, EN | INCREASE | ALARM_EN | (2 << 13));
    t.advance_to(1000);
    assert!(irq.high());
}

#[test]
fn the_watchdog_is_write_protected_and_fires_its_stages() {
    let (t, _) = timg(Chip::Esp32);
    let wdt = Probe::new();
    t.connect("wdt", probe_wire(&wdt)).unwrap();
    w(&t, 0x98, INT_WDT);
    w(&t, WDTWPROTECT, 0);
    w(&t, WDTCONFIG0, EN | (1 << 29));
    assert_eq!(t.peek(WDTCONFIG0) & EN, 0, "locked");
    w(&t, WDTWPROTECT, WDT_KEY);
    w(&t, WDTCONFIG1, 1 << 16);
    w(&t, WDTCONFIG2, 1000);
    w(&t, WDTCONFIG0, EN | (1 << 29));
    t.advance_to(999);
    assert!(!wdt.high());
    w(&t, WDTFEED, 1);
    t.advance_to(1500);
    assert!(!wdt.high(), "fed at 999");
    t.advance_to(1999);
    assert!(wdt.high(), "stage 0 interrupts");
}

#[test]
fn calibration_counts_the_slow_clock_in_crystal_cycles() {
    let (t, _) = timg(Chip::Esp32);
    w(&t, RTCCALICFG, CALI_START | (1024 << 16));
    assert_ne!(t.peek(RTCCALICFG) & CALI_RDY, 0);
    assert_eq!(
        u64::from(t.peek(RTCCALICFG1) >> 7),
        1024 * 40_000_000 / 150_000
    );
    // The fast RC oscillator over 256, which ESP-IDF's crystal estimate
    // counts: 40 MHz / (8.5 MHz / 256).
    w(&t, RTCCALICFG, CALI_START | (100 << 16) | (1 << 13));
    assert_eq!(
        u64::from(t.peek(RTCCALICFG1) >> 7),
        100 * 40_000_000 * 256 / 8_500_000
    );
}

#[test]
fn a_snapshot_round_trips() {
    let (t, _) = timg(Chip::Esp32);
    w(&t, ALARMLO, 5000);
    w(&t, CONFIG, EN | INCREASE | ALARM_EN | (3 << 13));
    t.advance_to(300);
    let (restored, _) = timg(Chip::Esp32);
    snapshot_round_trip(&t, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.next_event_tick(), t.next_event_tick());
}
