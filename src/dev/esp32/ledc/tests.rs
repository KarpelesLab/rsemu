use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

fn w(d: &Ledc, off: u32, v: u32) {
    d.regs.write(off, v, !0);
}

fn r(d: &Ledc, off: u32) -> u32 {
    d.regs.read(off, false)
}

#[test]
fn reset_values_follow_the_documents() {
    let e = Ledc::with_chip(Chip::Esp32);
    assert_eq!(e.peek(0x0c), DUTY_INC, "HSCH0_CONF1");
    assert_eq!(e.peek(0xac), DUTY_INC, "LSCH0_CONF1");
    assert_eq!(e.peek(0x140), 1 << 24, "HSTIMER0_CONF: RST");
    assert_eq!(e.peek(0x178), 1 << 24, "LSTIMER3_CONF: RST");
    let s = Ledc::with_chip(Chip::Esp32S3);
    assert_eq!(s.peek(0x0c), DUTY_INC);
    assert_eq!(s.peek(0xa0), 1 << 23, "TIMER0_CONF: RST");
    assert_eq!(s.peek(0xfc), 0x1904_0200, "DATE");
    assert_eq!(s.duty(8), None);
}

#[test]
fn an_s3_channel_takes_its_duty_on_para_up() {
    let d = Ledc::with_chip(Chip::Esp32S3);
    let out = Probe::new();
    let irq = Probe::new();
    d.connect("out2", probe_wire(&out)).unwrap();
    d.connect(IRQ_PIN, probe_wire(&irq)).unwrap();
    d.announce("");
    let base = 0x14 * 2;
    w(&d, base + DUTY, 100 << 4);
    w(&d, base + CONF0, SIG_OUT_EN);
    assert_eq!(r(&d, base + DUTY_R), 0, "not until PARA_UP");
    assert!(!out.high());
    w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
    assert_eq!(r(&d, base + DUTY_R), 100 << 4);
    assert_eq!(r(&d, base + CONF0), SIG_OUT_EN, "PARA_UP reads 0");
    assert!(out.high());
    assert_eq!(r(&d, 0xc0), 0, "no fade, no end interrupt");

    // A fade: ten steps of two, upward.
    w(&d, 0xc8, 1 << (4 + 2));
    w(
        &d,
        base + CONF1,
        DUTY_START | DUTY_INC | 10 << 20 | 1 << 10 | 2,
    );
    w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
    assert_eq!(d.duty(2), Some(120 << 4));
    assert_eq!(r(&d, 0xc0), 1 << 6);
    assert_eq!(r(&d, 0xc4), 1 << 6);
    assert!(irq.high());
    assert_ne!(r(&d, base + CONF1) & DUTY_START, 0, "R/W on the S3");
    w(&d, 0xcc, 1 << 6);
    assert!(!irq.high());
    assert_eq!(irq.rises(), 1);

    // Duty zero: low. Output disabled with IDLE_LV: high.
    w(&d, base + DUTY, 0);
    w(&d, base + CONF1, DUTY_INC);
    w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
    assert!(!out.high());
    w(&d, base + CONF0, IDLE_LV | PARA_UP);
    assert!(out.high());
    assert_eq!(d.output(2), Some(true));
}

#[test]
fn esp32_duty_start_and_low_speed_para_up() {
    let d = Ledc::with_chip(Chip::Esp32);
    let hs1 = Layout::channel(Chip::Esp32, 1);
    w(&d, 0x188, !0);
    assert_eq!(r(&d, 0x188), 0x00ff_ffff, "ENA keeps the 24 sources");
    w(&d, hs1 + DUTY, 0x55 << 4 | 3);
    w(&d, hs1 + CONF0, SIG_OUT_EN);
    assert_eq!(d.output(1), Some(false));
    // A downward fade of 3 x 5 from 0x55.
    w(&d, hs1 + CONF1, DUTY_START | 3 << 20 | 1 << 10 | 5);
    assert_eq!(d.duty(1), Some((0x55 - 15) << 4 | 3));
    assert_eq!(r(&d, hs1 + CONF1) & DUTY_START, 0, "cleared by hardware");
    assert_eq!(r(&d, 0x180), 1 << 9);
    assert_eq!(d.output(1), Some(true));

    // Low-speed channel 0 (out8) waits for PARA_UP too.
    let ls0 = Layout::channel(Chip::Esp32, 8);
    assert_eq!(ls0, 0xa0);
    w(&d, ls0 + DUTY, 7 << 4);
    w(&d, ls0 + CONF1, DUTY_START | DUTY_INC | 1 << 20 | 1 << 10);
    assert_eq!(d.duty(8), Some(0));
    w(&d, ls0 + CONF0, SIG_OUT_EN | PARA_UP);
    assert_eq!(d.duty(8), Some(7 << 4));
    assert_eq!(r(&d, 0x180) & 1 << 16, 1 << 16);
    assert_eq!(r(&d, ls0 + CONF0) & PARA_UP, PARA_UP, "R/W on the ESP32");
    // DUTY_R, VALUE and INT_RAW ignore writes.
    w(&d, ls0 + DUTY_R, 0);
    w(&d, 0x164, 5);
    w(&d, 0x180, 0);
    assert_eq!(d.duty(8), Some(7 << 4));
    assert_eq!(r(&d, 0x164), 0);
    assert_ne!(r(&d, 0x180), 0);
    w(&d, 0x18c, !0);
    assert_eq!(r(&d, 0x180), 0);
}

#[test]
fn ports_follow_the_part() {
    let s = Ledc::with_chip(Chip::Esp32S3);
    assert!(s.connect("out7", probe_wire(&Probe::new())).is_ok());
    assert!(s.connect("out8", probe_wire(&Probe::new())).is_err());
    let e = Ledc::with_chip(Chip::Esp32);
    assert!(e.connect("out15", probe_wire(&Probe::new())).is_ok());
    assert!(Ledc::new(&Props::new().with("chip", "esp32s3")).is_ok());
}

#[test]
fn a_snapshot_round_trips() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let d = Ledc::with_chip(chip);
        let base = Layout::channel(chip, 3);
        w(&d, base + DUTY, 0x40 << 4);
        w(&d, base + CONF1, DUTY_START | DUTY_INC);
        w(&d, base + CONF0, SIG_OUT_EN | PARA_UP);
        w(&d, base + HPOINT, 9);
        let restored = Ledc::with_chip(chip);
        snapshot_round_trip(&d, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.duty(3), Some(0x40 << 4));
        assert_eq!(restored.output(3), Some(true));
        assert_eq!(restored.peek(base + HPOINT), 9);
    }
}
