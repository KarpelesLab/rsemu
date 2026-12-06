use super::*;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

fn rtc() -> Rtc146818 {
    Rtc146818::default_device()
}

fn peek(d: &Rtc146818, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    d.regs
        .read(offset, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(d: &Rtc146818, offset: u64, value: u8) {
    d.regs
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// Read CMOS register `index` the way a guest does: index latch, then data.
fn get(d: &Rtc146818, index: u8) -> u8 {
    poke(d, 0, index);
    peek(d, 1)
}

/// Write CMOS register `index` the way a guest does.
fn set(d: &Rtc146818, index: u8, value: u8) {
    poke(d, 0, index);
    poke(d, 1, value);
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

/// A device with both output pins wired to probes.
fn wired_at(time: &str) -> (Rtc146818, Arc<Probe>, Arc<Probe>) {
    let d = Rtc146818::at(time).expect("a date this calendar has");
    let ids = WireIdAllocator::new();
    let attach = |port: &str| {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        d.connect(port, WireSource::new(wire, id))
            .expect("the chip drives this pin");
        probe
    };
    let irq = attach("irq");
    let nmi = attach("nmi_mask");
    (d, irq, nmi)
}

fn wired() -> (Rtc146818, Arc<Probe>, Arc<Probe>) {
    wired_at(DEFAULT_TIME)
}

/// The date as six BCD register reads, for a compact assertion.
fn date(d: &Rtc146818) -> [u8; 7] {
    [
        get(d, REG_YEAR),
        get(d, REG_MONTH),
        get(d, REG_DAY),
        get(d, REG_HOURS),
        get(d, REG_MINUTES),
        get(d, REG_SECONDS),
        get(d, REG_WEEKDAY),
    ]
}

fn image(d: &Rtc146818) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("rtc", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rtc", CLASS.name, CLASS.version).unwrap();
        d.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn one_second_is_thirty_two_thousand_seven_hundred_and_sixty_eight_ticks() {
    let d = rtc();
    assert_eq!(get(&d, REG_SECONDS), 0x00);
    d.advance_to(TICKS_PER_SECOND - 1);
    assert_eq!(get(&d, REG_SECONDS), 0x00, "not yet");
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_SECONDS), 0x01);
    d.advance_to(TICKS_PER_SECOND * 59);
    assert_eq!(get(&d, REG_SECONDS), 0x59, "BCD, so 59 reads as 0x59");
    d.advance_to(TICKS_PER_SECOND * 60);
    assert_eq!(get(&d, REG_SECONDS), 0x00);
    assert_eq!(get(&d, REG_MINUTES), 0x01);
    // And running backwards is a no-op, not a rewind.
    d.advance_to(0);
    assert_eq!(get(&d, REG_MINUTES), 0x01);
}

#[test]
fn the_calendar_carries_through_minutes_hours_days_months_and_years() {
    let d = Rtc146818::at("2026-12-31T23:59:59").unwrap();
    // 2026-12-31 was a Thursday: weekday 5.
    assert_eq!(date(&d), [0x26, 0x12, 0x31, 0x23, 0x59, 0x59, 5]);
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(
        date(&d),
        [0x27, 0x01, 0x01, 0x00, 0x00, 0x00, 6],
        "every field carried at once, and the weekday advanced with them"
    );
}

#[test]
fn february_has_a_twenty_ninth_only_in_a_leap_year() {
    // Divisible by four: a leap year.
    let d = Rtc146818::at("2024-02-28T23:59:59").unwrap();
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_MONTH), 0x02);
    assert_eq!(get(&d, REG_DAY), 0x29);

    // A century not divisible by 400: not a leap year, and the two-digit
    // year register alone could not have told us — the century byte did.
    let d = Rtc146818::at("1900-02-28T23:59:59").unwrap();
    assert_eq!(get(&d, REG_CENTURY), 0x19);
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_MONTH), 0x03);
    assert_eq!(get(&d, REG_DAY), 0x01);

    // A century divisible by 400: a leap year after all, with the same
    // `00` in the year register.
    let d = Rtc146818::at("2000-02-28T23:59:59").unwrap();
    assert_eq!(get(&d, REG_YEAR), 0x00);
    assert_eq!(get(&d, REG_CENTURY), 0x20);
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_DAY), 0x29);

    // And the century byte follows the clock over the boundary.
    let d = Rtc146818::at("1999-12-31T23:59:59").unwrap();
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_YEAR), 0x00);
    assert_eq!(get(&d, REG_CENTURY), 0x20);
}

#[test]
fn bcd_and_binary_read_back_what_was_written() {
    let d = rtc();
    // Default: BCD, 24-hour.
    set(&d, REG_HOURS, 0x17);
    set(&d, REG_MINUTES, 0x45);
    assert_eq!(get(&d, REG_HOURS), 0x17);
    assert_eq!(get(&d, REG_MINUTES), 0x45);

    // Binary, 24-hour. The stored time does not move; only the encoding of
    // it changes, which is what a driver switching modes relies on.
    set(&d, REG_STATUS_B, B_24H | B_DM);
    assert_eq!(get(&d, REG_HOURS), 17);
    assert_eq!(get(&d, REG_MINUTES), 45);
    set(&d, REG_HOURS, 23);
    assert_eq!(get(&d, REG_HOURS), 23);
}

#[test]
fn twelve_hour_mode_carries_the_afternoon_in_bit_seven() {
    let d = rtc();
    set(&d, REG_STATUS_B, 0); // BCD, 12-hour.

    // 0x12 with bit 7 set is noon, not midnight.
    set(&d, REG_HOURS, 0x80 | 0x12);
    assert_eq!(get(&d, REG_HOURS), 0x92, "still 12 PM");
    set(&d, REG_STATUS_B, B_24H);
    assert_eq!(get(&d, REG_HOURS), 0x12, "which is hour 12");

    // And 0x12 without it is midnight.
    set(&d, REG_STATUS_B, 0);
    set(&d, REG_HOURS, 0x12);
    assert_eq!(get(&d, REG_HOURS), 0x12);
    set(&d, REG_STATUS_B, B_24H);
    assert_eq!(get(&d, REG_HOURS), 0x00, "which is hour 0");

    // One in the afternoon, in both notations.
    set(&d, REG_HOURS, 0x13);
    set(&d, REG_STATUS_B, 0);
    assert_eq!(get(&d, REG_HOURS), 0x81);

    // Binary 12-hour is a legal if unloved combination.
    set(&d, REG_STATUS_B, B_DM);
    assert_eq!(get(&d, REG_HOURS), 0x80 | 1);
}

#[test]
fn the_periodic_flag_follows_the_rate_and_the_interrupt_follows_pie() {
    let (d, irq, _nmi) = wired();
    // Rate 15: 2^14 = 16384 ticks, half a second.
    set(&d, REG_STATUS_A, A_DIVIDER_32KHZ | 15);
    d.advance_to(16_383);
    assert_eq!(get(&d, REG_STATUS_C) & C_PF, 0, "not yet");
    d.advance_to(16_384);
    assert_eq!(get(&d, REG_STATUS_C) & C_PF, C_PF);
    assert!(!irq.high(), "the flag sets, but PIE is clear");

    // Rate 6: 32 ticks, 1024 Hz — the rate every BIOS programs.
    set(&d, REG_STATUS_A, A_DIVIDER_32KHZ | 6);
    set(&d, REG_STATUS_B, B_24H | B_PIE);
    assert_eq!(Device::next_event_tick(&d), Some(16_384 + 32));
    d.advance_to(16_384 + 31);
    assert!(!irq.high());
    d.advance_to(16_384 + 32);
    assert!(irq.high());
    assert_eq!(get(&d, REG_STATUS_C) & (C_IRQF | C_PF), C_IRQF | C_PF);
    assert!(!irq.high(), "and reading status C is the acknowledgement");

    // Rate 0 turns the tap off entirely.
    set(&d, REG_STATUS_A, A_DIVIDER_32KHZ);
    d.advance_to(16_384 + 32 + 4096);
    assert_eq!(get(&d, REG_STATUS_C) & C_PF, 0);
}

#[test]
fn a_stopped_divider_stops_the_clock_and_the_taps() {
    let d = rtc();
    set(&d, REG_STATUS_A, 0x76); // divider held in reset, rate 6.
    assert_eq!(Device::next_event_tick(&d), None);
    d.advance_to(TICKS_PER_SECOND * 10);
    assert_eq!(get(&d, REG_SECONDS), 0x00, "the counter chain is stopped");
    assert_eq!(get(&d, REG_STATUS_C) & C_PF, 0);
    assert_eq!(get(&d, REG_STATUS_A) & A_UIP, 0, "and no update is coming");
}

#[test]
fn the_set_bit_freezes_the_time_registers() {
    let d = rtc();
    set(&d, REG_STATUS_B, B_24H | B_SET);
    d.advance_to(TICKS_PER_SECOND * 5);
    assert_eq!(get(&d, REG_SECONDS), 0x00);
    assert_eq!(get(&d, REG_STATUS_C) & C_UF, 0, "no update ended");
    assert_eq!(get(&d, REG_STATUS_A) & A_UIP, 0, "and UIP stays clear");
    set(&d, REG_STATUS_B, B_24H);
    d.advance_to(TICKS_PER_SECOND * 6);
    assert_eq!(get(&d, REG_SECONDS), 0x01, "and it resumes where it stood");
}

#[test]
fn uip_rises_two_hundred_and_forty_four_microseconds_before_an_update() {
    let d = rtc();
    d.advance_to(TICKS_PER_SECOND - UIP_TICKS - 1);
    assert_eq!(get(&d, REG_STATUS_A) & A_UIP, 0);
    d.advance_to(TICKS_PER_SECOND - UIP_TICKS);
    assert_eq!(get(&d, REG_STATUS_A) & A_UIP, A_UIP);
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_STATUS_A) & A_UIP, 0, "the update is done");
}

#[test]
fn the_alarm_fires_on_a_match_and_dont_care_matches_anything() {
    let (d, irq, _nmi) = wired();
    set(&d, REG_SECONDS_ALARM, 0x05);
    set(&d, REG_MINUTES_ALARM, 0x00);
    set(&d, REG_HOURS_ALARM, 0x00);
    set(&d, REG_STATUS_B, B_24H | B_AIE);
    d.advance_to(TICKS_PER_SECOND * 4);
    assert!(!irq.high());
    d.advance_to(TICKS_PER_SECOND * 5);
    assert!(irq.high(), "00:00:05");
    assert_eq!(get(&d, REG_STATUS_C) & C_AF, C_AF);
    assert!(!irq.high());

    // 0xc0 and above in every field: every second matches.
    set(&d, REG_SECONDS_ALARM, 0xff);
    set(&d, REG_MINUTES_ALARM, 0xc0);
    set(&d, REG_HOURS_ALARM, 0xc0);
    d.advance_to(TICKS_PER_SECOND * 6);
    assert!(irq.high());
    assert_eq!(get(&d, REG_STATUS_C) & C_AF, C_AF);

    // Don't care in the seconds alone is the "once a minute" alarm.
    set(&d, REG_SECONDS_ALARM, 0xc0);
    set(&d, REG_MINUTES_ALARM, 0x01);
    set(&d, REG_HOURS_ALARM, 0x00);
    d.advance_to(TICKS_PER_SECOND * 59);
    assert_eq!(get(&d, REG_STATUS_C) & C_AF, 0, "still minute 0");
    d.advance_to(TICKS_PER_SECOND * 60);
    assert_eq!(get(&d, REG_STATUS_C) & C_AF, C_AF, "minute 1");
}

#[test]
fn the_update_ended_flag_needs_uie_to_reach_the_pin() {
    let (d, irq, _nmi) = wired();
    d.advance_to(TICKS_PER_SECOND);
    assert!(!irq.high());
    assert_eq!(get(&d, REG_STATUS_C) & C_UF, C_UF);
    set(&d, REG_STATUS_B, B_24H | B_UIE);
    d.advance_to(TICKS_PER_SECOND * 2);
    assert!(irq.high());
    assert_eq!(get(&d, REG_STATUS_C) & (C_IRQF | C_UF), C_IRQF | C_UF);
    assert!(!irq.high());
}

#[test]
fn a_debug_read_of_status_c_eats_nothing() {
    let (d, irq, _nmi) = wired();
    set(&d, REG_STATUS_B, B_24H | B_UIE);
    d.advance_to(TICKS_PER_SECOND);
    assert!(irq.high());

    // Select status C with an ordinary write, then look at it the way a
    // debugger would.
    poke(&d, 0, REG_STATUS_C);
    let mut byte = [0u8; 1];
    d.regs
        .read(1, &mut byte, MemAttrs::DEBUG)
        .expect("a debugger may look");
    assert_eq!(byte[0] & (C_IRQF | C_UF), C_IRQF | C_UF);
    assert!(irq.high(), "the guest's interrupt is still there");
    assert_eq!(
        get(&d, REG_STATUS_C) & C_UF,
        C_UF,
        "and the flag was not eaten"
    );
    assert!(!irq.high(), "only the real read acknowledges");
}

#[test]
fn the_index_latch_carries_the_nmi_mask() {
    let (d, _irq, nmi) = wired();
    poke(&d, 0, REG_STATUS_D);
    assert!(!nmi.high(), "NMI enabled");
    assert!(!d.nmi_disabled());
    assert_eq!(peek(&d, 1), D_VRT, "and the low bits still select");

    poke(&d, 0, NMI_DISABLE | REG_STATUS_D);
    assert!(nmi.high(), "NMI masked");
    assert!(d.nmi_disabled());
    assert_eq!(peek(&d, 1), D_VRT, "the same register, still");

    poke(&d, 0, REG_STATUS_D);
    assert!(!nmi.high());
}

#[test]
fn the_index_port_reads_as_ones() {
    let d = rtc();
    poke(&d, 0, 0x0a);
    assert_eq!(peek(&d, 0), INDEX_READS_AS, "the latch is write-only");
}

#[test]
fn the_seeded_checksum_is_the_sum_of_the_at_range() {
    let d = rtc();
    let sum = (CHECKSUM_FIRST..=CHECKSUM_LAST)
        .fold(0u16, |acc, i| acc.wrapping_add(u16::from(d.cmos(i as u8))));
    let stored = u16::from(d.cmos(REG_CHECKSUM as u8)) << 8 | u16::from(d.cmos(0x2f));
    assert_eq!(sum, stored);
    // And the seed is actually in there, or the checksum would be over
    // 30 zero bytes and prove nothing.
    assert_eq!(d.cmos(REG_FLOPPY as u8), DEFAULT_FLOPPY);
    assert_eq!(d.cmos(REG_EQUIPMENT as u8), DEFAULT_EQUIPMENT);
    assert_eq!(d.cmos(REG_BASE_MEM as u8), 640u16 as u8);
    assert_eq!(d.cmos(REG_BASE_MEM as u8 + 1), (640u16 >> 8) as u8);
    assert_ne!(sum, 0);
}

/// What a firmware adds up when it wants the size of extended memory:
/// the kilobytes at `0x30`/`0x31` plus the 64 KiB blocks at `0x34`/`0x35`.
///
/// This is `src/fw/pcbios`'s own arithmetic — `post.rs` builds the E820
/// entry for memory above 1 MiB exactly this way, and `system.rs` answers
/// `INT 15h AX=E801h` out of the same two pairs. It is not this model's
/// convention to choose, which is why the sum is written out here rather
/// than being asserted against a number the model computed.
fn extended_as_firmware_sees_it(d: &Rtc146818) -> u64 {
    let kib = u64::from(d.cmos(REG_EXT_MEM_MIRROR as u8))
        | u64::from(d.cmos(REG_EXT_MEM_MIRROR as u8 + 1)) << 8;
    let blocks =
        u64::from(d.cmos(REG_HIGH_MEM as u8)) | u64::from(d.cmos(REG_HIGH_MEM as u8 + 1)) << 8;
    kib * 1024 + blocks * HIGH_MEM_UNIT
}

#[test]
fn the_memory_properties_land_where_the_bios_looks_for_them() {
    let d = Rtc146818::new(
        &Props::new()
            .with("extmem", Value::Size(64 * 1024 * 1024))
            .with("time", "1999-12-31T23:59:59"),
    )
    .expect("a legal configuration");
    // The kilobyte pair describes the 1-16 MiB region and stops there.
    let ext = u16::from(d.cmos(REG_EXT_MEM as u8)) | u16::from(d.cmos(0x18)) << 8;
    assert_eq!(u64::from(ext), EXT_MEM_WINDOW_KIB);
    let mirror = u16::from(d.cmos(REG_EXT_MEM_MIRROR as u8)) | u16::from(d.cmos(0x31)) << 8;
    assert_eq!(ext, mirror, "0x30/0x31 is extended memory, not base memory");
    // And the 49 MiB above 16 MiB is in the block pair, so the sum comes
    // back out whole.
    let high = u16::from(d.cmos(REG_HIGH_MEM as u8)) | u16::from(d.cmos(0x35)) << 8;
    assert_eq!(u64::from(high) * HIGH_MEM_UNIT, 49 * 1024 * 1024);
    assert_eq!(extended_as_firmware_sees_it(&d), 64 * 1024 * 1024);
    assert_eq!(d.cmos(REG_CENTURY), 0x19);

    // The set `machines/pc-at.machine` actually passes, so that a change
    // here is caught beside the code rather than in board validation.
    let board = Rtc146818::new(
        &Props::new()
            .with("time", DEFAULT_TIME)
            .with("basemem", Value::Size(640 * 1024))
            .with("extmem", Value::Size(15 * 1024 * 1024)),
    )
    .expect("the board's configuration");
    let ext = u16::from(board.cmos(REG_EXT_MEM as u8)) | u16::from(board.cmos(0x18)) << 8;
    assert_eq!(ext, 15 * 1024);
    assert_eq!(board.cmos(REG_HIGH_MEM as u8), 0, "nothing is above 16 MiB");
    assert_eq!(board.cmos(REG_BASE_MEM as u8), 640u16 as u8);
}

/// The q35 board's 128 MiB, which is where this was found: firmware read
/// the CMOS and reported `RamSize: 0x040c0000` — 64 MiB + 768 KiB — because
/// the kilobyte pair had saturated at 0xff00 and `0x34`/`0x35` was zero.
#[test]
fn a_board_with_more_than_64_mib_reports_all_of_it() {
    for extmem in [
        15 * 1024 * 1024,       // exactly the window, nothing above
        16 * 1024 * 1024,       // one megabyte over the 16 MiB line
        64 * 1024 * 1024,       // where the old saturating cap bit
        128 * 1024 * 1024,      // `machines/q35.machine`
        2 * 1024 * 1024 * 1024, // and a board a kilobyte pair cannot say
    ] {
        let d = Rtc146818::new(
            &Props::new()
                .with("time", DEFAULT_TIME)
                .with("extmem", Value::Size(extmem)),
        )
        .expect("a legal configuration");
        assert_eq!(
            extended_as_firmware_sees_it(&d),
            extmem,
            "a board with {extmem} bytes above 1 MiB must not lose any of it in the CMOS"
        );
    }
}

#[test]
fn extended_memory_the_two_pairs_cannot_say_is_refused_rather_than_clamped() {
    let max = EXT_MEM_WINDOW_KIB * 1024 + u64::from(u16::MAX) * HIGH_MEM_UNIT;
    assert!(split_extended(max).is_ok());
    assert!(
        Rtc146818::new(&Props::new().with("extmem", Value::Size(max + HIGH_MEM_UNIT))).is_err(),
        "silently dropping 4 GiB of a guest's memory is worse than refusing to boot"
    );
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    assert!(Rtc146818::new(&Props::new().with("time", "2026-02-30T00:00:00")).is_err());
    assert!(Rtc146818::new(&Props::new().with("time", "yesterday")).is_err());
    assert!(Rtc146818::new(&Props::new().with("time", "2026-01-01T24:00:00")).is_err());
    assert!(Rtc146818::new(&Props::new().with("century", 100u64)).is_err());
    assert!(
        Rtc146818::new(&Props::new().with("basemme", Value::Size(1024))).is_err(),
        "a typo is not silently ignored"
    );
    let d = Rtc146818::new(&Props::new().with("time", "2026-01-01 12:34:56"))
        .expect("a space for the T");
    assert_eq!(get(&d, REG_HOURS), 0x12);
}

#[test]
fn an_access_the_chip_cannot_answer_is_refused() {
    let d = rtc();
    assert!(d.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
    assert!(d.regs.write(1, &[0u8; 2], MemAttrs::DEFAULT).is_err());
    // A debug write cannot be made harmless: even the index latch changes
    // what a later real read returns.
    assert!(d.regs.write(0, &[0x0a], MemAttrs::DEBUG).is_err());
    assert!(d.regs.write(1, &[0x00], MemAttrs::DEBUG).is_err());
}

#[test]
fn a_reset_clears_the_enables_and_keeps_the_battery_backed_state() {
    let (d, irq, nmi) = wired();
    set(&d, 0x40, 0xa5); // some RAM the BIOS owns
    set(&d, REG_STATUS_B, B_24H | B_PIE | B_UIE);
    poke(&d, 0, NMI_DISABLE | 0x0a);
    d.advance_to(TICKS_PER_SECOND);
    assert!(irq.high());
    assert!(nmi.high());

    d.reset(ResetKind::Cold);
    assert!(!irq.high());
    assert!(!nmi.high(), "the latch has no battery");
    assert_eq!(get(&d, REG_STATUS_B), B_24H, "the enables are cleared");
    assert_eq!(get(&d, REG_SECONDS), 0x01, "but the time survives");
    assert_eq!(get(&d, 0x40), 0xa5, "and so does the RAM");
}

#[test]
fn a_snapshot_round_trips_byte_for_byte() {
    let saved = rtc();
    saved.advance_to(TICKS_PER_SECOND * 3661 + 777);
    set(&saved, REG_STATUS_B, B_24H | B_PIE | B_AIE);
    set(&saved, REG_STATUS_A, A_DIVIDER_32KHZ | 4);
    set(&saved, REG_SECONDS_ALARM, 0xc0);
    set(&saved, 0x37, 0x5a);
    poke(&saved, 0, NMI_DISABLE | REG_STATUS_B);
    // Leave a flag pending, so the round trip has to carry one.
    saved.advance_to(TICKS_PER_SECOND * 3662);
    assert!(saved.irq_asserted());

    let first = image(&saved);

    let restored = rtc();
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("rtc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(image(&restored), first, "the two images are identical");
    // Before anything that moves the index latch, which every guest-style
    // register read below does.
    assert!(restored.nmi_disabled(), "the mask bit came back too");
    assert!(restored.irq_asserted(), "and so did the pending interrupt");
    assert_eq!(date(&restored), date(&saved));
    assert_eq!(
        Device::current_tick(&restored),
        Device::current_tick(&saved)
    );
    assert_eq!(restored.cmos(0x37), 0x5a);
}

#[test]
fn a_snapshot_holding_an_impossible_date_is_refused() {
    // Hand-written rather than corrupted, so the test says exactly which
    // field is wrong: the calendar arithmetic assumes these ranges and a
    // bad snapshot must be an error rather than a march through month 200.
    let mut shape = MachineShape::new();
    shape.add_device("rtc", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rtc", CLASS.name, CLASS.version).unwrap();
        chunk.write_bytes(&[0u8; CMOS_BYTES]).unwrap();
        for byte in [0u8, 0, 0, 0, 1, 1, 200] {
            chunk.write_u8(byte).unwrap();
        }
        chunk.write_u16(2026).unwrap();
        chunk.write_u8(0).unwrap();
        chunk.write_u64(0).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = rtc();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rtc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    let e = restored
        .load(&mut chunk.reader())
        .expect_err("month 200 is not a month")
        .to_string();
    assert!(e.contains("impossible date"), "{e}");
}

#[test]
fn the_next_event_is_the_sooner_of_the_tap_and_the_update() {
    let d = rtc();
    // Rate 15 is 16384 ticks, which is sooner than the update at 32768.
    set(&d, REG_STATUS_A, A_DIVIDER_32KHZ | 15);
    assert_eq!(Device::next_event_tick(&d), Some(16_384));
    d.advance_to(16_384);
    assert_eq!(
        Device::next_event_tick(&d),
        Some(TICKS_PER_SECOND),
        "the update is next, and the one that fired is not reported again"
    );
    // With no tap at all, the update is the only event there is.
    set(&d, REG_STATUS_A, A_DIVIDER_32KHZ);
    assert_eq!(Device::next_event_tick(&d), Some(TICKS_PER_SECOND));
    assert!(
        Device::next_event_tick(&d).unwrap() > Device::current_tick(&d),
        "and it is always in the future, or catch-up would stall"
    );
}

#[test]
fn daylight_saving_is_stored_and_deliberately_does_nothing() {
    // The data sheet's DSE moves the clock forward an hour on the last
    // Sunday in April and back on the last Sunday in October — two dates
    // hard-wired into 1970s American silicon and wrong everywhere since.
    // No PC BIOS sets the bit, so the bit is stored and the transitions are
    // not modelled; a guest that sets it gets it back.
    let d = rtc();
    set(&d, REG_STATUS_B, B_24H | B_DSE);
    assert_eq!(get(&d, REG_STATUS_B), B_24H | B_DSE);
    d.advance_to(TICKS_PER_SECOND);
    assert_eq!(get(&d, REG_SECONDS), 0x01, "and the clock is unaffected");
}

#[test]
fn the_cmos_ram_is_ordinary_memory() {
    let d = rtc();
    for index in [0x0eu8, 0x33, 0x7f] {
        set(&d, index, 0x5a);
        assert_eq!(get(&d, index), 0x5a);
    }
    // And the index latch wraps at 7 bits, so 0x8e is 0x0e.
    set(&d, 0x0e, 0x11);
    poke(&d, 0, NMI_DISABLE | 0x0e);
    assert_eq!(peek(&d, 1), 0x11);
}
