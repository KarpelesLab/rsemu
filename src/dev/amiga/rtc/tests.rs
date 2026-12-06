use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::vec::Vec;

fn rtc(time: &str) -> Rtc {
    Rtc::new(&Props::new().with("time", crate::core::props::Value::from(time))).unwrap()
}

/// Register `r` through the window, as the processor reads it: a byte at
/// `$DC0003 + 4r`.
fn read(c: &Rtc, r: u64) -> u8 {
    let mut b = [0u8];
    MemOps::read(&*c.regs, 4 * r + 3, &mut b, MemAttrs::DEFAULT).unwrap();
    b[0]
}

fn write(c: &Rtc, r: u64, v: u8) {
    MemOps::write(&*c.regs, 4 * r + 3, &[v], MemAttrs::DEFAULT).unwrap();
}

/// The time as `(hh, mm, ss)` out of the registers.
fn hms(c: &Rtc) -> (u8, u8, u8) {
    let two = |t, o| read(c, t) * 10 + read(c, o);
    (
        (read(c, H10 as u64) & 3) * 10 + read(c, H1 as u64),
        two(MI10 as u64, MI1 as u64),
        two(S10 as u64, S1 as u64),
    )
}

fn date(c: &Rtc) -> (u8, u8, u8, u8) {
    let two = |t: usize, o: usize| read(c, t as u64) * 10 + read(c, o as u64);
    (
        two(Y10, Y1),
        two(MO10, MO1),
        two(D10, D1),
        read(c, W as u64),
    )
}

#[test]
fn the_date_given_is_the_date_read_in_bcd_digits_and_the_weekday_follows() {
    // 2026-09-19 is a Saturday: Table 1's 6.
    let c = rtc("2026-09-19T12:34:56");
    assert_eq!(hms(&c), (12, 34, 56));
    assert_eq!(date(&c), (26, 9, 19, 6));
    assert_eq!(read(&c, CF as u64) & H24, H24, "24-hour mode");
    assert!(
        Rtc::new(&Props::new().with(
            "time",
            crate::core::props::Value::from("2026-02-30T00:00:00")
        ))
        .is_err()
    );
}

#[test]
fn the_register_block_repeats_every_64_bytes_on_the_low_lane() {
    let c = rtc("2026-01-01T00:00:07");
    let mut word = [0u8; 2];
    MemOps::read(&*c.regs, 0, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(word, [0, 7], "S1 in the low byte");
    let mut byte = [0u8];
    MemOps::read(&*c.regs, 2, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [0], "D8-D15 are not driven");
    MemOps::read(&*c.regs, 1, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [7], "A1 is not decoded");
}

#[test]
fn it_counts_its_own_crystal_through_every_carry() {
    // The last second of a leap year's February 28th's day... and of the
    // century's year 99.
    let c = rtc("2099-12-31T23:59:59");
    c.advance_to(TICKS_PER_SECOND - 1);
    assert_eq!(hms(&c), (23, 59, 59));
    c.advance_to(TICKS_PER_SECOND);
    assert_eq!(hms(&c), (0, 0, 0));
    assert_eq!(date(&c), (0, 1, 1, 5), "Thursday to Friday: 5");

    let c = rtc("2028-02-28T23:59:59");
    c.advance_to(TICKS_PER_SECOND);
    assert_eq!(
        date(&c).2,
        29,
        "2028 is a leap year: its year digits divide by four"
    );
    let c = rtc("2026-02-28T23:59:59");
    c.advance_to(TICKS_PER_SECOND);
    assert_eq!((date(&c).1, date(&c).2), (3, 1));
}

#[test]
fn hold_keeps_the_digits_still_and_the_carry_lands_on_release() {
    let c = rtc("2026-01-01T00:00:10");
    c.advance_to(TICKS_PER_SECOND / 2);
    write(&c, CD as u64, HOLD | IRQ_FLAG);
    assert_eq!(read(&c, CD as u64) & BUSY, 0, "not mid-update");
    c.advance_to(TICKS_PER_SECOND + 100);
    assert_eq!(hms(&c).2, 10, "held");
    write(&c, CD as u64, IRQ_FLAG);
    assert_eq!(hms(&c).2, 11, "incremented by 1 second after HOLD = 0");
}

#[test]
fn busy_reads_one_just_after_a_carry() {
    let c = rtc("2026-01-01T00:00:00");
    c.advance_to(TICKS_PER_SECOND + 1);
    assert_eq!(read(&c, CD as u64) & BUSY, BUSY);
    c.advance_to(TICKS_PER_SECOND + BUSY_TICKS);
    assert_eq!(read(&c, CD as u64) & BUSY, 0);
}

#[test]
fn rest_and_stop_hold_the_count_and_24_12_needs_rest() {
    let c = rtc("2026-01-01T13:00:00");
    write(&c, CF as u64, 0);
    assert_eq!(read(&c, CF as u64) & H24, H24, "not written without REST");
    write(&c, CF as u64, REST | H24);
    write(&c, CF as u64, REST);
    assert_eq!(read(&c, CF as u64) & H24, 0, "12-hour mode");
    write(&c, CF as u64, STOP);
    c.advance_to(10 * TICKS_PER_SECOND);
    assert_eq!(hms(&c).2, 0, "stopped");
    write(&c, CF as u64, 0);
    c.advance_to(11 * TICKS_PER_SECOND);
    assert_eq!(hms(&c).2, 1, "running from a cleared divider");
}

#[test]
fn twelve_hour_mode_turns_eleven_pm_into_twelve_am_and_a_new_day() {
    let c = rtc("2026-01-01T00:00:00");
    write(&c, CF as u64, REST);
    write(&c, CF as u64, 0);
    // 11:59:59 PM.
    write(&c, H10 as u64, PM | 1);
    write(&c, H1 as u64, 1);
    for (r, v) in [(MI10, 5), (MI1, 9), (S10, 5), (S1, 9)] {
        write(&c, r as u64, v);
    }
    c.advance_to(TICKS_PER_SECOND);
    assert_eq!((read(&c, H10 as u64), read(&c, H1 as u64)), (1, 2), "12 AM");
    assert_eq!(date(&c).2, 2);
}

#[test]
fn the_irq_flag_follows_the_period_and_is_cleared_by_writing_zero() {
    let c = rtc("2026-01-01T00:00:00");
    write(&c, CE as u64, ITRPT | (1 << 2)); // interrupt mode, one second
    c.advance_to(TICKS_PER_SECOND);
    assert_eq!(read(&c, CD as u64) & IRQ_FLAG, IRQ_FLAG);
    c.advance_to(3 * TICKS_PER_SECOND);
    assert_eq!(read(&c, CD as u64) & IRQ_FLAG, IRQ_FLAG, "held");
    write(&c, CD as u64, 0);
    assert_eq!(read(&c, CD as u64) & IRQ_FLAG, 0);
    // The fixed-cycle waveform: low for 7.8125 ms.
    write(&c, CE as u64, 1 << 2);
    c.advance_to(4 * TICKS_PER_SECOND + 10);
    assert_eq!(read(&c, CD as u64) & IRQ_FLAG, IRQ_FLAG);
    c.advance_to(4 * TICKS_PER_SECOND + PULSE_TICKS);
    assert_eq!(read(&c, CD as u64) & IRQ_FLAG, 0);
}

#[test]
fn thirty_second_adjust_rounds_to_the_nearest_minute() {
    let c = rtc("2026-01-01T00:10:31");
    write(&c, CD as u64, ADJ_30 | IRQ_FLAG);
    assert_eq!(hms(&c), (0, 11, 0));
    let c = rtc("2026-01-01T00:10:29");
    write(&c, CD as u64, ADJ_30 | IRQ_FLAG);
    assert_eq!(hms(&c), (0, 10, 0));
    assert_eq!(read(&c, CD as u64) & ADJ_30, 0);
}

#[test]
fn a_debugger_reads_without_moving_and_may_not_write() {
    let c = rtc("2026-01-01T00:00:00");
    let mut b = [0u8];
    MemOps::read(&*c.regs, 3, &mut b, MemAttrs::DEBUG).unwrap();
    assert!(MemOps::write(&*c.regs, 3, &[5], MemAttrs::DEBUG).is_err());
    assert_eq!(read(&c, S1 as u64), 0);
}

fn snapshot(c: &Rtc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("rtc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rtc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(c, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_and_resumes_identically() {
    let saved = rtc("2026-03-04T05:06:07");
    write(&saved, CE as u64, ITRPT);
    write(&saved, CD as u64, HOLD | IRQ_FLAG);
    saved.advance_to(TICKS_PER_SECOND + 77);
    let bytes = snapshot(&saved);
    let restored = rtc(DEFAULT_TIME);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rtc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&restored), bytes);
    for c in [&saved, &restored] {
        write(c, CD as u64, IRQ_FLAG);
        c.advance_to(5 * TICKS_PER_SECOND);
    }
    assert_eq!(snapshot(&restored), snapshot(&saved));
    assert_eq!(hms(&restored), (5, 6, 12));
}
