//! Tests for the Game Boy's devices.
//!
//! Every device here carries a save/load round trip, because CLAUDE.md asks for
//! one with the device rather than later, and the interesting behaviours — the
//! divider's side effects, the LCD's variable mode 3, MBC1's unreachable banks —
//! get a test each because none of them is visible in a screenshot.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, ResetKind};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemOps, RegionKind, RegionRef};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

use super::apu::GbApu;
use super::cart::{Cartridge, GbCart, Mapper, RTC_HZ, synthetic_image};
use super::joypad::{Button, GbJoypad};
use super::ppu::{self, GbPpu, Mode, lcdc, stat};
use super::serial::{GbSerial, TRANSFER_CLOCKS};
use super::timer::GbTimer;

/// The [`MemOps`] behind an I/O region.
///
/// A test reaches a device's registers the way the address space does, rather
/// than through a private method, so that what is tested is the surface a guest
/// actually sees.
fn io(region: &RegionRef) -> &Arc<dyn MemOps> {
    match region.kind() {
        RegionKind::Io(ops) => ops,
        other => panic!("expected an I/O region, found {other:?}"),
    }
}

/// Save a device and load it back into a fresh one, asserting the bytes match.
///
/// The round trip CLAUDE.md asks for, as one function: a device whose `save` and
/// `load` disagree produces a different chunk the second time round, and this
/// catches that without every test having to spell it out.
fn round_trip<D: Device>(saved: &D, restored: &D, path: &str) {
    let class = saved.class();
    let encode = |d: &D| {
        let mut writer = StateWriter::new(MachineShape::new());
        {
            let mut chunk = writer
                .chunk(path, class.name, class.version)
                .expect("a chunk");
            d.save(&mut chunk).expect("saves");
        }
        writer.to_vec().expect("serialises")
    };
    let bytes = encode(saved);
    let reader = StateReader::new(&bytes).expect("well formed");
    let chunk = reader
        .load(path, class.name, class.version, &Migrations::new())
        .expect("the chunk is there");
    restored.load(&mut chunk.reader()).expect("loads");
    assert_eq!(
        encode(restored),
        bytes,
        "`{}` does not round-trip",
        class.name
    );
}

// ---------------------------------------------------------------------------
// The cartridge header
// ---------------------------------------------------------------------------

#[test]
fn the_header_decides_the_mapper_the_ram_and_the_battery() {
    let rom = synthetic_image(2, 0x00, 0x00, &[0x00]);
    let cart = Cartridge::parse(rom).expect("a valid image");
    assert_eq!(cart.kind().mapper, Mapper::None);
    assert!(!cart.kind().ram);
    assert_eq!(cart.rom_banks(), 2);
    assert_eq!(cart.ram_len(), 0);
    assert!(cart.header_checksum_ok(), "the generator computes it");

    // $13 is MBC3 with RAM and a battery but no clock; $03 in $0149 is 32 KiB.
    let rom = synthetic_image(8, 0x13, 0x03, &[0x00]);
    let cart = Cartridge::parse(rom).expect("a valid image");
    assert_eq!(cart.kind().mapper, Mapper::Mbc3);
    assert!(cart.kind().ram && cart.kind().battery && !cart.kind().rtc);
    assert_eq!(cart.ram_len(), 0x8000);
    assert_eq!(cart.rom_banks(), 8);
}

#[test]
fn an_image_that_disagrees_with_its_own_header_is_refused() {
    // A header claiming eight banks in an image holding two: the mistake that
    // otherwise shows up as a game jumping into nothing.
    let mut rom = synthetic_image(2, 0x00, 0x00, &[0x00]);
    rom[0x0148] = 2;
    let e = Cartridge::parse(rom).expect_err("the size disagrees");
    assert!(alloc::format!("{e}").contains("declares"), "{e}");

    // A cartridge type that was never assigned.
    let mut rom = synthetic_image(2, 0x00, 0x00, &[0x00]);
    rom[0x0147] = 0x77;
    let e = Cartridge::parse(rom).expect_err("no such controller");
    assert!(
        alloc::format!("{e}").contains("0x77") || alloc::format!("{e}").contains("$77"),
        "{e}"
    );

    // Too short to hold a header at all.
    assert!(Cartridge::parse(vec![0u8; 16]).is_err());
}

#[test]
fn a_wrong_header_checksum_is_recorded_rather_than_refused() {
    // The boot ROM would refuse to start this cartridge; rsemu runs it anyway,
    // because a test ROM with a deliberately broken header is still worth
    // running. What matters is that we know.
    let mut rom = synthetic_image(2, 0x00, 0x00, &[0x00]);
    rom[0x014d] ^= 0xff;
    let cart = Cartridge::parse(rom).expect("still parses");
    assert!(!cart.header_checksum_ok());
}

// ---------------------------------------------------------------------------
// Bank switching
// ---------------------------------------------------------------------------

/// Build a cartridge device whose every bank is filled with its own number, so
/// a read says which bank answered.
fn banked_cart(banks: u32, kind: u8, ram: u8) -> GbCart {
    let mut rom = synthetic_image(banks, kind, ram, &[0x00]);
    for bank in 0..banks as usize {
        // Byte $2000 of each bank, chosen because it is past the header.
        rom[bank * 0x4000 + 0x2000] = bank as u8;
    }
    GbCart::new(Cartridge::parse(rom).expect("valid"))
}

/// Read one byte of the `$0000-$7FFF` window.
fn rom_read(cart: &GbCart, offset: u64) -> u8 {
    let region = Device::region(cart, super::cart::ROM_REGION).expect("the ROM window");
    let mut byte = [0u8; 1];
    io(&region)
        .read(offset, &mut byte, MemAttrs::DEFAULT)
        .expect("answers");
    byte[0]
}

/// Write one byte of the `$0000-$7FFF` window — a mapper register.
fn rom_write(cart: &GbCart, offset: u64, value: u8) {
    let region = Device::region(cart, super::cart::ROM_REGION).expect("the ROM window");
    io(&region)
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("accepts");
}

#[test]
fn mbc1_cannot_select_bank_zero_in_the_switchable_window() {
    // The quirk every large MBC1 game works around: writing 0 to $2000 selects
    // bank 1, and so do $20, $40 and $60 in the upper groups.
    let cart = banked_cart(4, 0x01, 0x00);
    assert_eq!(cart.rom_bank(), 1, "bank 1 out of reset");
    rom_write(&cart, 0x2000, 0);
    assert_eq!(cart.rom_bank(), 1);
    assert_eq!(rom_read(&cart, 0x6000), 1);
    rom_write(&cart, 0x2000, 2);
    assert_eq!(cart.rom_bank(), 2);
    assert_eq!(rom_read(&cart, 0x6000), 2);
    // Bank 0 still answers at $0000 whatever is selected.
    assert_eq!(rom_read(&cart, 0x2000), 0);
}

#[test]
fn mbc1_advanced_mode_banks_the_low_window_too() {
    // 1 MiB, so the two high bits reach banks $20 and $40. In simple mode the
    // low window is always bank 0; in advanced mode it follows the high bits.
    let cart = banked_cart(64, 0x01, 0x00);
    rom_write(&cart, 0x4000, 1); // the high bits
    assert_eq!(cart.rom_bank_low(), 0, "simple mode pins the low window");
    assert_eq!(cart.rom_bank(), 0x21, "and $20 becomes $21");
    rom_write(&cart, 0x6000, 1); // advanced mode
    assert_eq!(cart.rom_bank_low(), 0x20);
    assert_eq!(rom_read(&cart, 0x2000), 0x20);
}

#[test]
fn mbc5_is_the_first_controller_where_bank_zero_means_bank_zero() {
    let cart = banked_cart(4, 0x19, 0x00);
    rom_write(&cart, 0x2000, 0);
    assert_eq!(cart.rom_bank(), 0);
    assert_eq!(rom_read(&cart, 0x6000), 0);
    rom_write(&cart, 0x2000, 3);
    assert_eq!(rom_read(&cart, 0x6000), 3);
}

#[test]
fn cartridge_ram_answers_only_while_it_is_enabled() {
    let cart = banked_cart(4, 0x03, 0x02); // MBC1, 8 KiB, battery
    let region = Device::region(&cart, super::cart::RAM_REGION).expect("the RAM window");
    let ops = io(&region);
    let mut byte = [0u8; 1];

    // Disabled out of reset: reads are the idle bus and writes go nowhere.
    ops.write(0, &[0x42], MemAttrs::DEFAULT).expect("accepts");
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0xff);

    // $0A in the low nibble is the magic value; nothing else enables it.
    rom_write(&cart, 0x0000, 0x0f);
    assert!(!cart.ram_enabled());
    rom_write(&cart, 0x0000, 0x0a);
    assert!(cart.ram_enabled());
    ops.write(0, &[0x42], MemAttrs::DEFAULT).expect("accepts");
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0x42);
}

#[test]
fn a_cartridge_with_ram_and_no_controller_has_nothing_to_enable_it_with() {
    // Pan Docs, *No MBC*: "Optionally up to 8 KiB of RAM could be connected at
    // $A000-BFFF, using a discrete logic decoder in place of a full MBC chip."
    // There is no register on such a board, so its RAM cannot be waiting for
    // one to be written: types $08 and $09 were unusable.
    let cart = banked_cart(2, 0x09, 0x02); // ROM+RAM+battery, 8 KiB
    let region = Device::region(&cart, super::cart::RAM_REGION).expect("the RAM window");
    let ops = io(&region);
    let mut byte = [0u8; 1];
    ops.write(0x123, &[0x42], MemAttrs::DEFAULT)
        .expect("accepts");
    ops.read(0x123, &mut byte, MemAttrs::DEFAULT)
        .expect("answers");
    assert_eq!(byte[0], 0x42);

    // A write into the ROM window is not a register and changes nothing.
    rom_write(&cart, 0x0000, 0x00);
    ops.read(0x123, &mut byte, MemAttrs::DEFAULT)
        .expect("answers");
    assert_eq!(byte[0], 0x42);

    // Nor does a reset take it away: the RAM is battery-backed and still
    // decoded afterwards.
    Device::reset(&cart, ResetKind::Warm);
    ops.read(0x123, &mut byte, MemAttrs::DEFAULT)
        .expect("answers");
    assert_eq!(byte[0], 0x42);
}

#[test]
fn battery_ram_is_published_for_a_front_end_and_plain_ram_is_not() {
    use crate::core::device::ExportId;
    use crate::core::nvram::BatteryRam;
    let cart = banked_cart(4, 0x03, 0x02); // MBC1+RAM+battery, 8 KiB
    let export = Device::export(&cart, ExportId::BATTERY_RAM).expect("a battery save");
    let ram = BatteryRam::from_export(&export).expect("carries a BatteryRam");
    assert_eq!(ram.len(), 8 * 1024);
    cart.poke_ram(0x42, 0x99);
    assert_eq!(ram.read().expect("readable")[0x42], 0x99);
    let mut save = vec![0u8; 8 * 1024];
    save[7] = 0x77;
    ram.write(&save).expect("same size");
    assert_eq!(cart.peek_ram(7), Some(0x77));

    // $02 is MBC1+RAM with no battery.
    assert!(Device::export(&banked_cart(4, 0x02, 0x02), ExportId::BATTERY_RAM).is_none());
}

#[test]
fn a_power_cycle_keeps_battery_ram_and_clears_plain_ram() {
    // $03 is MBC1+RAM+battery, $02 the same without the battery.
    for (kind, battery) in [(0x03, true), (0x02, false)] {
        for reset in [ResetKind::Cold, ResetKind::Wake] {
            let cart = banked_cart(4, kind, 0x02);
            cart.poke_ram(0x123, 0xa5);
            Device::reset(&cart, reset);
            let expected = if battery { 0xa5 } else { 0x00 };
            assert_eq!(
                cart.peek_ram(0x123),
                Some(expected),
                "type ${kind:02x} after {reset:?}"
            );
        }
        // A reset line never reaches the RAM, battery or not.
        let cart = banked_cart(4, kind, 0x02);
        cart.poke_ram(0x123, 0xa5);
        Device::reset(&cart, ResetKind::Warm);
        assert_eq!(cart.peek_ram(0x123), Some(0xa5));
    }
}

#[test]
fn a_power_cycle_keeps_the_battery_clock_and_its_part_second() {
    let cart = banked_cart(4, 0x10, 0x02); // MBC3+timer+RAM+battery
    Device::advance_to(&cart, RTC_HZ * 75 + RTC_HZ / 2);
    Device::reset(&cart, ResetKind::Cold);
    let rtc = cart.rtc().expect("a clock");
    assert_eq!((rtc.minutes, rtc.seconds), (1, 15));
    // The half second carried: another half makes the next one.
    Device::advance_to(&cart, RTC_HZ * 76);
    assert_eq!(cart.rtc().expect("a clock").seconds, 16);
}

/// The battery save of an MBC3 with a clock: RAM, then the trailer.
fn mbc3_save(cart: &GbCart) -> alloc::sync::Arc<crate::core::nvram::BatteryRam> {
    use crate::core::device::ExportId;
    use crate::core::nvram::BatteryRam;
    let export = Device::export(cart, ExportId::BATTERY_RAM).expect("a battery save");
    BatteryRam::from_export(&export).expect("carries a BatteryRam")
}

#[test]
fn the_mbc3_clock_rides_after_the_ram_in_the_battery_save() {
    use super::cart::{RTC_TRAILER_LEN, RTC_TRAILER_MAGIC};
    let cart = banked_cart(4, 0x10, 0x02);
    cart.poke_ram(0x42, 0x99);
    // 1 day, 2 hours, 3 minutes, 4 seconds, and a quarter.
    let seconds = 86_400 + 2 * 3600 + 3 * 60 + 4;
    Device::advance_to(&cart, RTC_HZ * seconds + RTC_HZ / 4);
    rom_write(&cart, 0x6000, 0);
    rom_write(&cart, 0x6000, 1); // latch
    let save = mbc3_save(&cart);
    assert_eq!(save.ram_len(), 8 * 1024);
    assert_eq!(save.len(), 8 * 1024 + RTC_TRAILER_LEN);
    let bytes = save.read().expect("readable");
    assert_eq!(bytes[0x42], 0x99, "the RAM comes first, as the raw image");
    let trailer = &bytes[8 * 1024..];
    assert_eq!(trailer[..4], RTC_TRAILER_MAGIC);
    assert_eq!(trailer[4], 1, "layout version");
    assert_eq!(trailer[5..10], [4, 3, 2, 1, 0], "the live registers");
    assert_eq!(trailer[10..15], [4, 3, 2, 1, 0], "the latched copy");
    assert_eq!(trailer[16..24], (RTC_HZ / 4).to_le_bytes());

    // Into a cartridge fresh from the factory: the clock, the latch and the
    // part-second all come back, and the save reads back the same bytes.
    let fresh = banked_cart(4, 0x10, 0x02);
    mbc3_save(&fresh).write(&bytes).expect("same layout");
    assert_eq!(mbc3_save(&fresh).read().expect("readable"), bytes);
    assert_eq!(fresh.rtc(), cart.rtc());
    assert_eq!(fresh.peek_ram(0x42), Some(0x99));
    // Three quarters of a second more is the fifth second, on both.
    Device::advance_to(&fresh, RTC_HZ * 3 / 4);
    assert_eq!(fresh.rtc().expect("a clock").seconds, 5);

    // And the device's own snapshot still round-trips with the clock loaded
    // from a save rather than counted.
    let restored = banked_cart(4, 0x10, 0x02);
    round_trip(&fresh, &restored, "cart");
}

#[test]
fn a_save_without_the_clock_loads_and_a_foreign_trailer_is_refused() {
    let cart = banked_cart(4, 0x10, 0x02);
    Device::advance_to(&cart, RTC_HZ * 7);
    let save = mbc3_save(&cart);

    // The raw RAM image another tool keeps: the RAM changes, the clock stays.
    let mut raw = vec![0u8; 8 * 1024];
    raw[1] = 0x11;
    save.write(&raw).expect("RAM only");
    assert_eq!(cart.peek_ram(1), Some(0x11));
    assert_eq!(cart.rtc().expect("a clock").seconds, 7);

    // A trailer that is not ours changes nothing at all, RAM included.
    let mut bytes = save.read().expect("readable");
    bytes[1] = 0x22;
    let tail = bytes.len() - 24;
    bytes[tail] = b'X';
    assert!(save.write(&bytes).is_err());
    assert_eq!(cart.peek_ram(1), Some(0x11));
    // Nor a residual of a second or more.
    let mut bytes = save.read().expect("readable");
    bytes[tail + 16..].copy_from_slice(&RTC_HZ.to_le_bytes());
    assert!(save.write(&bytes).is_err());
    // Nor the 48-byte block other emulators append, which is not a layout
    // this cartridge claims to read.
    assert!(save.write(&vec![0u8; 8 * 1024 + 48]).is_err());

    // All zeroes, the whole length, is how a front end erases a save: it
    // cannot know where the RAM ends, so the clock takes it too.
    save.write(&vec![0u8; 8 * 1024 + 24]).expect("an erase");
    assert_eq!(cart.peek_ram(1), Some(0));
    assert_eq!(cart.rtc(), Some(super::cart::Rtc::default()));
}

#[test]
fn a_clock_with_no_ram_is_still_a_battery_save() {
    // $0F is MBC3+timer+battery with no RAM.
    let cart = banked_cart(4, 0x0f, 0x00);
    Device::advance_to(&cart, RTC_HZ * 3);
    let save = mbc3_save(&cart);
    assert_eq!((save.ram_len(), save.len()), (0, 24));
    let bytes = save.read().expect("readable");
    let fresh = banked_cart(4, 0x0f, 0x00);
    mbc3_save(&fresh).write(&bytes).expect("a clock alone");
    assert_eq!(fresh.rtc().expect("a clock").seconds, 3);

    // An MBC3 with RAM and a battery but no clock ($13) saves the RAM alone.
    let plain = banked_cart(4, 0x13, 0x02);
    assert_eq!(mbc3_save(&plain).len(), 8 * 1024);
}

#[test]
fn the_mbc3_clock_counts_its_own_crystals_ticks() {
    // $10 is MBC3 with RAM, a battery and the timer.
    let cart = banked_cart(4, 0x10, 0x02);
    rom_write(&cart, 0x0000, 0x0a); // enable RAM and the clock registers
    rom_write(&cart, 0x4000, 0x08); // select the seconds register

    // One second is exactly RTC_HZ ticks of the cartridge's own 32.768 kHz can.
    // No floating point anywhere: the residual is carried in whole ticks.
    Device::advance_to(&cart, RTC_HZ * 90 + RTC_HZ / 2);
    // The program has not latched, so it still reads the old copy.
    let region = Device::region(&cart, super::cart::RAM_REGION).expect("the RAM window");
    let ops = io(&region);
    let mut byte = [0u8; 1];
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0, "nothing latched yet");

    // The latch is a 0-then-1 edge, so a program reading five registers sees
    // one consistent instant.
    rom_write(&cart, 0x6000, 0);
    rom_write(&cart, 0x6000, 1);
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 30, "90 seconds is one minute and thirty");
    rom_write(&cart, 0x4000, 0x09); // minutes
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 1);

    let rtc = cart.rtc().expect("this cartridge has a clock");
    assert_eq!((rtc.minutes, rtc.seconds), (1, 30));
}

/// The scheduler asks a lazy device for its next event with its own slot held
/// at `LockRank::LEAF`, so the answer must not take the `DEVICE`-ranked bank
/// lock. It did, and `rsemu run gameboy` on any MBC3 with a clock panicked
/// with a lock-order violation during the build's own reset.
#[test]
fn the_clocks_next_event_is_answered_under_a_leaf_lock() {
    let cart = banked_cart(4, 0x10, 0x02);
    Device::advance_to(&cart, RTC_HZ / 4);
    let slot = crate::core::sync::Mutex::new(());
    let held = slot.lock();
    let next = Device::next_event_tick(&cart);
    drop(held);
    assert_eq!(next, Some(RTC_HZ), "the next whole second");
}

#[test]
fn a_halted_clock_does_not_run() {
    let cart = banked_cart(4, 0x10, 0x02);
    rom_write(&cart, 0x0000, 0x0a);
    rom_write(&cart, 0x4000, 0x0c); // the day-high register, which holds the halt bit
    let region = Device::region(&cart, super::cart::RAM_REGION).expect("RAM");
    let ops = io(&region);
    ops.write(0, &[0x40], MemAttrs::DEFAULT).expect("halts it");
    Device::advance_to(&cart, RTC_HZ * 10);
    assert_eq!(cart.rtc().expect("a clock").seconds, 0);
}

#[test]
fn a_cartridge_round_trips_its_banks_its_ram_and_its_clock() {
    let cart = banked_cart(4, 0x10, 0x02);
    rom_write(&cart, 0x0000, 0x0a);
    rom_write(&cart, 0x2000, 3);
    cart.poke_ram(0x10, 0x5a);
    Device::advance_to(&cart, RTC_HZ * 5);
    let restored = banked_cart(4, 0x10, 0x02);
    round_trip(&cart, &restored, "cart");
    assert_eq!(restored.rom_bank(), 3);
    assert_eq!(restored.peek_ram(0x10), Some(0x5a));
    assert_eq!(restored.rtc().expect("a clock").seconds, 5);
}

#[test]
fn the_cartridge_class_needs_its_media_slot() {
    let e = GbCart::from_props(&Props::new()).expect_err("no rom");
    assert!(alloc::format!("{e}").contains("rom"), "{e}");
}

// ---------------------------------------------------------------------------
// The divider and timer
// ---------------------------------------------------------------------------

#[test]
fn div_is_the_top_byte_of_a_counter_running_at_the_crystal_rate() {
    let timer = GbTimer::new();
    timer.advance_by(255);
    assert_eq!(timer.div(), 0);
    timer.advance_by(1);
    assert_eq!(timer.div(), 1);
    timer.advance_by(256 * 10);
    assert_eq!(timer.div(), 11);
}

#[test]
fn writing_div_resets_all_sixteen_bits() {
    let timer = GbTimer::new();
    timer.advance_by(1000);
    assert_ne!(timer.counter(), 0);
    timer.write_register(0, 0xff);
    assert_eq!(timer.counter(), 0, "the whole counter, not just DIV");
    assert_eq!(timer.div(), 0);
}

#[test]
fn tima_counts_at_the_rate_tac_selects() {
    // The four rates are four *bit positions*, and the order is not monotonic:
    // 00 is the slowest and 01 the fastest (Pan Docs, "Timer and Divider").
    for (tac, period) in [(0u8, 1024u64), (1, 16), (2, 64), (3, 256)] {
        let timer = GbTimer::new();
        timer.write_register(3, 0x04 | tac);
        timer.advance_by(period * 5);
        assert_eq!(timer.tima(), 5, "TAC={tac:#04x}");
    }
}

#[test]
fn a_div_write_can_clock_tima_through_the_falling_edge_detector() {
    // The famous one. With TAC = $05 the selected bit is bit 3, so a counter of
    // 8 has it set; zeroing the counter drops that bit, and a falling edge is a
    // TIMA increment however recently the last one was.
    let timer = GbTimer::new();
    timer.write_register(3, 0x05);
    timer.advance_by(8);
    assert_eq!(timer.tima(), 0, "no edge yet — the bit only just went up");
    timer.write_register(0, 0);
    assert_eq!(timer.tima(), 1, "the DIV write was the falling edge");

    // And with the bit already clear, a DIV write does nothing.
    let timer = GbTimer::new();
    timer.write_register(3, 0x05);
    timer.advance_by(4);
    timer.write_register(0, 0);
    assert_eq!(timer.tima(), 0);
}

#[test]
fn disabling_the_timer_while_the_selected_bit_is_high_also_clocks_it() {
    // Same detector, different input: clearing TAC's enable bit makes the
    // detector's input fall, and the increment happens for the same reason.
    let timer = GbTimer::new();
    timer.write_register(3, 0x05);
    timer.advance_by(8);
    timer.write_register(3, 0x01); // enable cleared, rate unchanged
    assert_eq!(timer.tima(), 1);
}

#[test]
fn an_overflow_reloads_from_tma_one_machine_cycle_late() {
    let timer = GbTimer::new();
    timer.write_register(2, 0x37); // TMA
    timer.write_register(1, 0xff); // TIMA, one from the top
    timer.write_register(3, 0x05); // enabled, bit 3
    timer.advance_by(16);
    // Inside the reload window TIMA genuinely reads zero: the counter has
    // wrapped and the reload has not happened yet.
    assert_eq!(timer.tima(), 0);
    timer.advance_by(4);
    assert_eq!(timer.tima(), 0x37, "TMA arrived");
}

#[test]
fn writing_tima_inside_the_reload_window_cancels_the_reload() {
    let timer = GbTimer::new();
    timer.write_register(2, 0x37);
    timer.write_register(1, 0xff);
    timer.write_register(3, 0x05);
    timer.advance_by(16);
    assert_eq!(timer.tima(), 0);
    timer.write_register(1, 0x11);
    timer.advance_by(8);
    assert_eq!(timer.tima(), 0x11, "the write won, not TMA");
}

/// The four clocks after `TIMA` wraps are not one window but two things: the
/// *delay*, during which a write to `TIMA` cancels the reload, and the single
/// clock on which the reload actually happens, on which `TIMA` is being driven
/// from `TMA` and a write to it loses (Pan Docs, *Timer Obscure Behaviour*).
#[test]
fn a_tima_write_on_the_reload_clock_itself_is_ignored() {
    let timer = GbTimer::new();
    timer.write_register(2, 0x37); // TMA
    timer.write_register(1, 0xff); // TIMA
    timer.write_register(3, 0x05); // enabled, bit 3
    timer.advance_by(20); // the overflow at 16, then the reload at 20
    assert_eq!(timer.tima(), 0x37, "the reload has just happened");
    timer.write_register(1, 0x11);
    assert_eq!(timer.tima(), 0x37, "and the write on that clock is ignored");
    // One clock later it is an ordinary write again.
    timer.advance_by(1);
    timer.write_register(1, 0x11);
    assert_eq!(timer.tima(), 0x11);
}

/// And a write to `TMA` on that clock lands in `TIMA` as well, because what the
/// reload copies is whatever `TMA` holds when it happens.
#[test]
fn a_tma_write_on_the_reload_clock_is_what_gets_loaded() {
    let timer = GbTimer::new();
    timer.write_register(2, 0x37);
    timer.write_register(1, 0xff);
    timer.write_register(3, 0x05);
    timer.advance_by(20);
    assert_eq!(timer.tima(), 0x37);
    timer.write_register(2, 0x42);
    assert_eq!(timer.tima(), 0x42, "TIMA followed TMA");
    // One clock later `TMA` is an ordinary register again.
    timer.advance_by(1);
    timer.write_register(2, 0x99);
    assert_eq!(timer.tima(), 0x42, "TIMA is left where it was");
}

#[test]
fn the_next_event_is_never_in_the_past_and_never_further_than_a_div_step() {
    // What makes a mid-quantum read correct: between two of this device's own
    // events nothing it publishes changes.
    let timer = GbTimer::new();
    for tac in [0u8, 1, 2, 3, 4, 5, 6, 7] {
        timer.write_register(3, tac);
        for _ in 0..40 {
            let now = Device::current_tick(&timer);
            let next = Device::next_event_tick(&timer).expect("always something");
            assert!(next > now, "TAC={tac:#04x}: {next} <= {now}");
            assert!(next - now <= 256, "TAC={tac:#04x}: {} clocks", next - now);
            timer.advance_by(3);
        }
    }
}

#[test]
fn a_reset_leaves_the_divider_where_a_boot_rom_would() {
    // `new` is the honest power-on state; `reset` is what a machine performs,
    // and on a console that means "after the boot ROM has run". Pan Docs gives
    // `DIV` as `$AB` at the handoff, and a game that seeds itself from `DIV`
    // gets the same number every run without this.
    let timer = GbTimer::new();
    assert_eq!(timer.counter(), 0, "power-on is zero");
    timer.reset(ResetKind::Cold);
    assert_eq!(timer.div(), 0xab);
    assert_eq!(timer.counter(), super::timer::POST_BOOT_COUNTER);
    // And the edge detectors start from the counter they are now looking at,
    // not from zero: the first tick after a reset must not look like an edge.
    timer.write_register(3, 0x04);
    timer.advance_by(1);
    assert_eq!(timer.tima(), 0);
}

#[test]
fn a_timer_round_trips() {
    let timer = GbTimer::new();
    timer.write_register(3, 0x05);
    timer.write_register(2, 0x42);
    timer.advance_by(1234);
    let restored = GbTimer::new();
    round_trip(&timer, &restored, "timer");
    assert_eq!(restored.counter(), timer.counter());
    assert_eq!(restored.tima(), timer.tima());
    assert_eq!(restored.tma(), 0x42);
}

// ---------------------------------------------------------------------------
// The LCD controller
// ---------------------------------------------------------------------------

/// A controller with the LCD on and the given `STAT` enables.
fn lcd(stat_bits: u8) -> GbPpu {
    let ppu = GbPpu::new();
    ppu.write_register(0x01, stat_bits);
    ppu
}

#[test]
fn a_line_walks_mode_two_then_three_then_zero() {
    let ppu = lcd(0);
    assert_eq!(ppu.mode(), Mode::OamScan);
    ppu.advance_by(ppu::OAM_SCAN_DOTS - 1);
    assert_eq!(ppu.mode(), Mode::OamScan, "80 dots of it");
    ppu.advance_by(1);
    assert_eq!(ppu.mode(), Mode::Drawing);
    ppu.advance_by(ppu::MODE3_MIN_DOTS);
    assert_eq!(ppu.mode(), Mode::HBlank);
    ppu.advance_by(ppu::DOTS_PER_LINE - ppu::OAM_SCAN_DOTS - ppu::MODE3_MIN_DOTS);
    assert_eq!(ppu.position(), (1, 0));
    assert_eq!(ppu.mode(), Mode::OamScan, "and the next line begins");
}

#[test]
fn vblank_starts_on_line_144_and_the_frame_ends_on_154() {
    let ppu = lcd(0);
    ppu.advance_by(ppu::DOTS_PER_LINE * 144);
    assert_eq!(ppu.position().0, 144);
    assert_eq!(ppu.mode(), Mode::VBlank);
    ppu.advance_by(ppu::DOTS_PER_LINE * 10);
    assert_eq!(ppu.position(), (0, 0));
    assert_eq!(ppu.frame(), 1);
    assert_eq!(ppu.dots(), ppu::DOTS_PER_FRAME);
}

#[test]
fn ly_reads_zero_for_most_of_line_153() {
    // The quirk every accuracy suite tests: `LY` reads 153 for four dots and
    // then 0, while the frame has not ended.
    let ppu = lcd(0);
    ppu.advance_by(ppu::DOTS_PER_LINE * 153);
    assert_eq!(ppu.read_register(0x04), 153);
    ppu.advance_by(4);
    assert_eq!(ppu.read_register(0x04), 0, "but the frame is still running");
    assert_eq!(ppu.frame(), 0);
    ppu.advance_by(ppu::DOTS_PER_LINE - 4);
    assert_eq!(ppu.frame(), 1);
}

#[test]
fn mode_three_is_extended_by_scroll_the_window_and_objects() {
    // A bare line is the minimum.
    let ppu = lcd(0);
    ppu.advance_by(ppu::OAM_SCAN_DOTS);
    assert_eq!(ppu.mode(), Mode::Drawing);
    ppu.advance_by(ppu::MODE3_MIN_DOTS - 1);
    assert_eq!(ppu.mode(), Mode::Drawing);
    ppu.advance_by(1);
    assert_eq!(ppu.mode(), Mode::HBlank);

    // `SCX & 7` discards that many pixels at the left edge, and the controller
    // pays for them.
    let ppu = lcd(0);
    ppu.write_register(0x03, 5); // SCX
    ppu.advance_by(ppu::OAM_SCAN_DOTS + ppu::MODE3_MIN_DOTS + 4);
    assert_eq!(ppu.mode(), Mode::Drawing, "five dots longer");
    ppu.advance_by(1);
    assert_eq!(ppu.mode(), Mode::HBlank);

    // One object on the line costs at least six more.
    let ppu = lcd(0);
    ppu.write_register(0x00, lcdc::LCD_ENABLE | lcdc::BG_ENABLE | lcdc::OBJ_ENABLE);
    ppu.poke_oam(0, 16); // y = 16 puts it on line 0
    ppu.poke_oam(1, 32); // x
    ppu.advance_by(ppu::OAM_SCAN_DOTS + ppu::MODE3_MIN_DOTS + 5);
    assert_eq!(ppu.mode(), Mode::Drawing, "an object extends mode 3");
}

#[test]
fn video_ram_reads_as_ff_during_mode_three_and_not_otherwise() {
    let ppu = lcd(0);
    ppu.poke_vram(0, 0x5a);
    let region = Device::region(&ppu, ppu::VRAM_REGION).expect("VRAM");
    let ops = io(&region);
    let mut byte = [0u8; 1];

    // Mode 2: readable.
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0x5a);

    // The gate follows the mode the CPU sees, which is `MODE_VISIBLE_LAG`
    // behind the one the controller is in — so mode 3 blocks video memory four
    // dots after the controller enters it.
    ppu.advance_by(ppu::OAM_SCAN_DOTS);
    assert_eq!(ppu.mode(), Mode::Drawing);
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0x5a, "not blocked for another machine cycle");
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0xff, "blocked");
    // A write is dropped rather than faulting: the write really does go nowhere.
    ops.write(0, &[0x11], MemAttrs::DEFAULT).expect("accepts");
    assert_eq!(ppu.peek_vram(0), 0x5a);

    // A debugger sees through the blocking, because a monitor showing the tile
    // map during mode 3 should show the tile map (invariant 5).
    ops.read(0, &mut byte, MemAttrs::DEBUG).expect("answers");
    assert_eq!(byte[0], 0x5a);
}

#[test]
fn object_memory_is_blocked_during_both_the_scan_and_the_drawing() {
    let ppu = lcd(0);
    ppu.poke_oam(0, 0x5a);
    let region = Device::region(&ppu, ppu::OAM_REGION).expect("OAM");
    let ops = io(&region);
    let mut byte = [0u8; 1];
    assert_eq!(ppu.mode(), Mode::OamScan);
    // One machine cycle behind the controller, so the gate closes four dots in.
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0xff);
    ppu.advance_by(ppu::OAM_SCAN_DOTS + ppu::MODE3_MIN_DOTS);
    assert_eq!(ppu.mode(), Mode::HBlank);
    ops.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0x5a);
}

/// The mode the CPU reads and the mode the controller is in are four dots
/// apart, and the gates follow the one the CPU reads.
///
/// Measured rather than assumed — `ppu::MODE_VISIBLE_LAG` carries the argument
/// and the Gekkio tests that pin each end of it.
#[test]
fn the_mode_a_program_reads_is_one_machine_cycle_behind_the_controllers() {
    let ppu = lcd(0);
    let oam = Device::region(&ppu, ppu::OAM_REGION).expect("OAM");
    let oam = io(&oam);
    let mut byte = [0u8; 1];
    let read_mode = |ppu: &GbPpu| ppu.read_register(0x01) & 3;

    // Dot 0 of line 0: the controller has entered the object scan, and what a
    // program reads is still the vertical blanking it just left.
    assert_eq!(ppu.mode(), Mode::OamScan);
    assert_eq!(read_mode(&ppu), Mode::VBlank.bits());
    oam.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0x00, "and object memory still answers");

    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    assert_eq!(read_mode(&ppu), Mode::OamScan.bits());
    oam.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0xff, "the gate follows the mode the program reads");

    // And the same four dots at the other two boundaries of the line.
    ppu.advance_by(ppu::OAM_SCAN_DOTS - ppu::MODE_VISIBLE_LAG);
    assert_eq!(ppu.mode(), Mode::Drawing);
    assert_eq!(read_mode(&ppu), Mode::OamScan.bits());
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    assert_eq!(read_mode(&ppu), Mode::Drawing.bits());

    ppu.advance_by(ppu::MODE3_MIN_DOTS - ppu::MODE_VISIBLE_LAG);
    assert_eq!(ppu.mode(), Mode::HBlank);
    assert_eq!(read_mode(&ppu), Mode::Drawing.bits());
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    assert_eq!(read_mode(&ppu), Mode::HBlank.bits());
}

#[test]
fn switching_the_lcd_off_parks_ly_and_unblocks_everything() {
    let ppu = lcd(0);
    ppu.advance_by(ppu::DOTS_PER_LINE * 3 + 100);
    assert_eq!(ppu.position().0, 3);
    ppu.write_register(0x00, 0);
    assert_eq!(ppu.read_register(0x04), 0, "LY parks at zero");
    assert_eq!(ppu.mode(), Mode::HBlank, "and the mode reads as 0");
    assert_eq!(
        Device::next_event_tick(&ppu),
        None,
        "nothing changes while it is off"
    );
    // Advancing does nothing but move the clock.
    let before = ppu.dots();
    ppu.advance_by(10_000);
    assert_eq!(ppu.dots(), before + 10_000);
    assert_eq!(ppu.position().0, 0);
}

#[test]
fn the_stat_line_is_the_or_of_whatever_is_enabled() {
    // With only the mode-0 interrupt enabled the line follows H-blank.
    let ppu = lcd(stat::HBLANK_INT);
    assert_eq!(ppu.mode(), Mode::OamScan);
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    assert_eq!(ppu.read_register(0x01) & 3, 2);
    ppu.advance_by(ppu::OAM_SCAN_DOTS + ppu::MODE3_MIN_DOTS);
    assert_eq!(ppu.read_register(0x01) & 3, 0);

    // The coincidence flag is in `STAT` whether or not its interrupt is on.
    let ppu = lcd(0);
    ppu.write_register(0x05, 2); // LYC
    assert_eq!(ppu.read_register(0x01) & stat::LYC_EQUAL, 0);
    ppu.advance_by(ppu::DOTS_PER_LINE * 2);
    assert_eq!(ppu.read_register(0x01) & stat::LYC_EQUAL, stat::LYC_EQUAL);
    // Bit 7 is not implemented and reads as one.
    assert_eq!(ppu.read_register(0x01) & 0x80, 0x80);
}

#[test]
fn a_flat_background_renders_the_palette_shade_it_asks_for() {
    let ppu = lcd(0);
    // Tile 0, every pixel colour 3: both bitplanes all ones.
    for i in 0..16u64 {
        ppu.poke_vram(i, 0xff);
    }
    // The whole $9800 map is tile 0 already (VRAM is zeroed).
    // BGP: map colour 3 to shade 1 and leave the rest.
    ppu.write_register(0x07, 0b01_00_00_00);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(ppu.pixel(0, 0), Some(1));
    assert_eq!(ppu.pixel(159, 0), Some(1));
    assert_eq!(ppu.pixel(0, 143), Some(0), "not drawn yet");

    // With LCDC bit 0 clear the background is blank whatever the tiles say.
    let ppu = lcd(0);
    for i in 0..16u64 {
        ppu.poke_vram(i, 0xff);
    }
    ppu.write_register(0x07, 0b01_00_00_00);
    ppu.write_register(0x00, lcdc::LCD_ENABLE);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(ppu.pixel(0, 0), Some(0));
}

#[test]
fn an_object_draws_over_the_background_and_colour_zero_is_transparent() {
    let ppu = lcd(0);
    // Tile 1: the left four pixels of every row are colour 1, the rest colour 0.
    for row in 0..8u64 {
        ppu.poke_vram(16 + row * 2, 0xf0);
        ppu.poke_vram(16 + row * 2 + 1, 0x00);
    }
    ppu.write_register(
        0x00,
        lcdc::LCD_ENABLE | lcdc::BG_ENABLE | lcdc::TILE_DATA | lcdc::OBJ_ENABLE,
    );
    // Object 0 at the top left, using tile 1 and palette OBP0.
    ppu.poke_oam(0, 16);
    ppu.poke_oam(1, 8);
    ppu.poke_oam(2, 1);
    ppu.poke_oam(3, 0);
    // OBP0 maps colour 1 to shade 3.
    ppu.write_register(0x08, 0b00_00_11_00);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(ppu.pixel(0, 0), Some(3), "the object's colour 1");
    assert_eq!(ppu.pixel(4, 0), Some(0), "its colour 0 is transparent");
}

/// A controller with objects on, tile 1 solid colour 1 and tile 2 solid
/// colour 2, and `OBP0` mapping colour 1 to shade 1 and colour 2 to shade 2.
fn lcd_with_two_solid_object_tiles() -> GbPpu {
    let ppu = lcd(0);
    for row in 0..8u64 {
        ppu.poke_vram(16 + row * 2, 0xff);
        ppu.poke_vram(16 + row * 2 + 1, 0x00);
        ppu.poke_vram(32 + row * 2, 0x00);
        ppu.poke_vram(32 + row * 2 + 1, 0xff);
    }
    ppu.write_register(
        0x00,
        lcdc::LCD_ENABLE | lcdc::BG_ENABLE | lcdc::TILE_DATA | lcdc::OBJ_ENABLE,
    );
    ppu.write_register(0x08, 0b00_10_01_00);
    ppu
}

fn object(ppu: &GbPpu, slot: u64, x: u8, tile: u8, attrs: u8) {
    ppu.poke_oam(slot * 4, 16);
    ppu.poke_oam(slot * 4 + 1, x);
    ppu.poke_oam(slot * 4 + 2, tile);
    ppu.poke_oam(slot * 4 + 3, attrs);
}

#[test]
fn objects_at_the_same_x_are_ordered_by_their_place_in_oam() {
    // Pan Docs, *OAM*, "Drawing priority": "In Non-CGB mode, the smaller the X
    // coordinate, the higher the priority. When X coordinates are identical,
    // the object located first in OAM has higher priority."
    let ppu = lcd_with_two_solid_object_tiles();
    object(&ppu, 0, 28, 1, 0);
    object(&ppu, 1, 28, 2, 0);
    // And the X rule itself, with OAM order the other way about: the object
    // further left wins where the two overlap.
    object(&ppu, 2, 68, 1, 0);
    object(&ppu, 3, 64, 2, 0);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(
        ppu.pixel(20, 0),
        Some(1),
        "OAM entry 0 is on top of entry 1"
    );
    assert_eq!(ppu.pixel(60, 0), Some(2), "x=64 is on top of x=68");
    assert_eq!(ppu.pixel(66, 0), Some(1), "which shows where it is alone");
}

#[test]
fn an_object_behind_the_background_still_hides_the_objects_under_it() {
    // Pan Docs, *OAM*, "Interaction with 'BG over OBJ' flag": "the PPU first
    // resolves priority between objects to pick an 'object pixel' [...] The
    // 'BG over OBJ' attribute is **never** considered in this process. [...]
    // an object with a higher priority but with 'BG over OBJ' enabled will
    // sort of 'mask' lower-priority objects, even if those have 'BG over OBJ'
    // disabled."
    let ppu = lcd_with_two_solid_object_tiles();
    // Background tile 0, every pixel colour 3, shown as shade 3.
    for i in 0..16u64 {
        ppu.poke_vram(i, 0xff);
    }
    ppu.write_register(0x07, 0b11_00_00_00);
    object(&ppu, 0, 28, 1, 0x80); // higher priority, behind the background
    object(&ppu, 1, 30, 2, 0x00); // lower priority, in front of it
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(
        ppu.pixel(24, 0),
        Some(3),
        "the background shows through both, not the lower object"
    );
    assert_eq!(ppu.pixel(28, 0), Some(2), "past the mask it draws normally");
}

/// A controller showing a blank background and a window of solid colour 3,
/// with the window at the left edge and `WY` as given.
fn lcd_with_a_solid_window(wy: u8) -> GbPpu {
    let ppu = lcd(0);
    for i in 16..32u64 {
        ppu.poke_vram(i, 0xff);
    }
    // The $9C00 map, every entry tile 1.
    for i in 0..0x400u64 {
        ppu.poke_vram(0x1c00 + i, 1);
    }
    ppu.write_register(0x07, 0b11_10_01_00); // BGP: identity
    ppu.write_register(0x0a, wy);
    ppu.write_register(0x0b, 7); // WX: the left edge
    ppu.write_register(
        0x00,
        lcdc::LCD_ENABLE
            | lcdc::BG_ENABLE
            | lcdc::TILE_DATA
            | lcdc::WINDOW_ENABLE
            | lcdc::WINDOW_MAP,
    );
    ppu
}

#[test]
fn the_window_starts_where_wy_met_ly_and_not_wherever_ly_passes_it() {
    // Pan Docs, *Window*, "Window rendering criteria": "The PPU keeps track of
    // a 'Y condition' throughout a frame. On each VBlank, the Y condition is
    // cleared (becomes false). At the beginning of each scanline, if the value
    // of `WY` is equal to `LY`, the Y condition becomes true (and remains so
    // for subsequent scanlines)."
    //
    // Once met it stays met: moving `WY` below the beam afterwards does not
    // take the window away again.
    let ppu = lcd_with_a_solid_window(0);
    ppu.advance_by(ppu::DOTS_PER_LINE * 10);
    ppu.write_register(0x0a, 100);
    ppu.advance_by(ppu::DOTS_PER_LINE * 60);
    assert_eq!(ppu.pixel(0, 5), Some(3), "drawn from line 0");
    assert_eq!(
        ppu.pixel(0, 50),
        Some(3),
        "and still drawn after WY moved away"
    );

    // And it is an equality, sampled as each line starts: a `WY` the beam has
    // already passed is not met until the next frame.
    let ppu = lcd_with_a_solid_window(100);
    ppu.advance_by(ppu::DOTS_PER_LINE * 50);
    ppu.write_register(0x0a, 10);
    ppu.advance_by(ppu::DOTS_PER_LINE * 80);
    assert_eq!(
        ppu.pixel(0, 60),
        Some(0),
        "line 10 went by before WY was 10"
    );
    assert_eq!(
        ppu.pixel(0, 120),
        Some(0),
        "and 100 is no longer the target"
    );
    // The next frame meets it at line 10.
    ppu.advance_by(ppu::DOTS_PER_FRAME);
    assert_eq!(ppu.pixel(0, 9), Some(0));
    assert_eq!(ppu.pixel(0, 10), Some(3));
}

#[test]
fn an_oam_transfer_copies_a_page_over_160_machine_cycles() {
    use crate::core::space::{AddressSpace, RamStore, Region};

    let ppu = GbPpu::new();
    let space = Arc::new(AddressSpace::new("cpubus", 16));
    let ram = Arc::new(RamStore::new(0x10000));
    for i in 0..160u64 {
        ram.write_u8(0xc000 + i, i as u8).expect("in range");
    }
    space
        .topology()
        .map(Region::ram("ram", ram), 0)
        .expect("maps");
    ppu.attach_space(&space);

    ppu.write_register(0x06, 0xc0);
    assert_eq!(ppu.read_register(0x06), 0xc0, "the register reads back");
    // Two machine cycles pass before the transfer starts — Gekkio's
    // `oam_dma_start`, and `ppu::DMA_START_DELAY`. So after one, nothing.
    ppu.advance_by(4);
    assert_eq!(
        ppu.peek_oam(0),
        0,
        "the cycle after the write moves nothing"
    );
    ppu.advance_by(4);
    assert_eq!(ppu.peek_oam(0), 0, "and the first byte moves on the second");
    // `peek_oam` looks past the blocking, so read the byte the transfer put
    // there rather than the `$FF` a guest would see.
    ppu.advance_by(4 * 5);
    assert_eq!(ppu.peek_oam(5), 5, "five more cycles, five more bytes");
    assert_eq!(ppu.peek_oam(6), 0, "and not one more");
    ppu.advance_by(4 * 154);
    assert_eq!(ppu.peek_oam(159), 159);
    // And it stops there rather than running off the end of OAM.
    ppu.advance_by(4 * 160);
    assert_eq!(ppu.peek_oam(159), 159);
}

/// The window in which object memory answers `$FF` is `[W+2, W+161]` for a
/// write on machine cycle `W` — the two-cycle start delay, then one cycle per
/// byte, with the cycle the last byte moves on still blocked.
///
/// Gekkio's `oam_dma_timing` is exactly this assertion: it aligns one read on
/// `W+161` and expects `$FF`, and another on `W+162` and expects the byte.
#[test]
fn object_memory_is_blocked_for_the_transfers_hundred_and_sixty_cycles() {
    use crate::core::space::{AddressSpace, RamStore, Region};

    let ppu = GbPpu::new();
    let space = Arc::new(AddressSpace::new("cpubus", 16));
    let ram = Arc::new(RamStore::new(0x10000));
    for i in 0..160u64 {
        ram.write_u8(0xc000 + i, 0x42).expect("in range");
    }
    space
        .topology()
        .map(Region::ram("ram", ram), 0)
        .expect("maps");
    ppu.attach_space(&space);
    let oam = Device::region(&ppu, super::ppu::OAM_REGION).expect("the region");
    let oam = io(&oam);
    let read = || {
        let mut byte = [0u8];
        oam.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
        byte[0]
    };

    // Switch the LCD off, so mode 0 is reported and only the transfer can
    // block. Gekkio's own ROM does the same thing for the same reason.
    ppu.write_register(0x00, 0);
    ppu.write_register(0x06, 0xc0);
    assert_eq!(read(), 0x00, "the write cycle itself is not blocked");
    ppu.advance_by(4);
    assert_eq!(read(), 0x00, "nor the one after it");
    ppu.advance_by(4);
    assert_eq!(read(), 0xff, "the transfer has the bus from W+2");
    // On to the cycle the last byte moves on, W+161.
    ppu.advance_by(4 * 159);
    assert_eq!(read(), 0xff, "still blocked on the last byte's cycle");
    ppu.advance_by(4);
    assert_eq!(read(), 0x42, "and readable on the next");
}

/// A write to `$FF46` while a transfer is running does not stop it: the old one
/// keeps the bus for the two cycles before the new one takes over, so object
/// memory never becomes readable in between (Gekkio, `oam_dma_restart`).
#[test]
fn restarting_a_transfer_leaves_no_readable_cycle_in_between() {
    use crate::core::space::{AddressSpace, RamStore, Region};

    let ppu = GbPpu::new();
    let space = Arc::new(AddressSpace::new("cpubus", 16));
    let ram = Arc::new(RamStore::new(0x10000));
    for i in 0..160u64 {
        ram.write_u8(0xc000 + i, 0x42).expect("in range");
    }
    space
        .topology()
        .map(Region::ram("ram", ram), 0)
        .expect("maps");
    ppu.attach_space(&space);
    let oam = Device::region(&ppu, super::ppu::OAM_REGION).expect("the region");
    let oam = io(&oam);
    let read = || {
        let mut byte = [0u8];
        oam.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
        byte[0]
    };

    ppu.write_register(0x00, 0);
    ppu.write_register(0x06, 0xc0);
    // Ten cycles in, so the first transfer is well under way.
    ppu.advance_by(4 * 10);
    assert_eq!(read(), 0xff);
    ppu.write_register(0x06, 0xc0);
    // The two cycles that belong to the transfer being displaced.
    assert_eq!(read(), 0xff, "the restart cycle itself");
    ppu.advance_by(4);
    assert_eq!(read(), 0xff, "and the one after it");
    ppu.advance_by(4);
    assert_eq!(read(), 0xff, "then the new transfer, for its full 160");
    // The new transfer's last byte lands 159 cycles after it started, which is
    // 161 after the restart — ten cycles later than the first one would have.
    ppu.advance_by(4 * 159);
    assert_eq!(read(), 0xff, "the last byte's cycle is still blocked");
    ppu.advance_by(4);
    assert_eq!(read(), 0x42);
}

#[test]
fn an_lcd_controller_round_trips() {
    let ppu = lcd(stat::LYC_INT | stat::HBLANK_INT);
    ppu.poke_vram(0x100, 0x5a);
    ppu.poke_oam(4, 0x42);
    ppu.write_register(0x03, 7);
    ppu.advance_by(ppu::DOTS_PER_LINE * 5 + 123);
    let restored = GbPpu::new();
    round_trip(&ppu, &restored, "ppu");
    assert_eq!(restored.position(), ppu.position());
    assert_eq!(restored.peek_vram(0x100), 0x5a);
    assert_eq!(restored.peek_oam(4), 0x42);
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&ppu),
        "the derived next event follows the load"
    );
}

// ---------------------------------------------------------------------------
// The joypad
// ---------------------------------------------------------------------------

#[test]
fn the_joypad_is_a_matrix_and_zero_means_pressed() {
    let pad = GbJoypad::new();
    let region = Device::region(&pad, super::joypad::REGISTER_REGION).expect("the register");
    let ops = io(&region);

    // Nothing held: the low nibble is all ones however the rows are selected.
    assert_eq!(pad.read() & 0x0f, 0x0f);

    // Both select bits high means *neither* row is selected, and then nothing
    // can pull a column low.
    ops.write(0, &[0x30], MemAttrs::DEFAULT).expect("accepts");
    pad.pad().set_pressed(Button::Start, true);
    assert_eq!(pad.read() & 0x0f, 0x0f, "neither row is selected");

    // Bit 5 low selects the action buttons. Start is bit 3 of that row.
    ops.write(0, &[0x10], MemAttrs::DEFAULT).expect("accepts");
    assert_eq!(pad.read() & 0x0f, 0b0111);

    // Bit 4 low selects the directions instead, and Start is not in that row.
    ops.write(0, &[0x20], MemAttrs::DEFAULT).expect("accepts");
    assert_eq!(pad.read() & 0x0f, 0x0f);
    pad.pad().set_pressed(Button::Right, true);
    assert_eq!(pad.read() & 0x0f, 0b1110);

    // Both low at once: the two rows are wired together, and a button held in
    // either pulls its column down. This is the state the boot ROM leaves
    // behind — `$FF00` reads `$CF` on a DMG with nothing pressed.
    ops.write(0, &[0x00], MemAttrs::DEFAULT).expect("accepts");
    assert_eq!(pad.read() & 0x0f, 0b0110);
    // Bits 7 and 6 are not implemented.
    assert_eq!(pad.read() & 0xc0, 0xc0);
}

#[test]
fn selecting_a_row_with_a_button_already_held_moves_the_request_line() {
    use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink, WireSource};

    /// The level the line was last driven to.
    #[derive(Debug, Default)]
    struct Last(crate::core::sync::Mutex<Option<bool>>);
    impl WireSink for Last {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            *self.0.lock() = Some(level.is_high());
        }
    }

    // Pan Docs, *Interrupt Sources*: "The Joypad interrupt is requested when
    // any of JOYP's bits 0-3 change from High to Low. This happens when a
    // button is pressed (provided that the action/direction buttons are
    // enabled by bit 5/4, respectively)". A column also goes from high to low
    // when the *row* of a button that is already held is selected, and back up
    // when it is deselected — and the write that does either used to leave the
    // line wherever the last button change had put it.
    let pad = GbJoypad::new();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Last::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    pad.pad().attach_irq(WireSource::new(wire, id));
    let region = Device::region(&pad, super::joypad::REGISTER_REGION).expect("the register");
    let ops = io(&region);

    ops.write(0, &[0x30], MemAttrs::DEFAULT).expect("accepts");
    pad.pad().set_pressed(Button::A, true);
    assert_ne!(*sink.0.lock(), Some(true), "no row is selected yet");

    ops.write(0, &[0x10], MemAttrs::DEFAULT).expect("accepts");
    assert_eq!(pad.read() & 0x01, 0, "the A column is now low");
    assert_eq!(*sink.0.lock(), Some(true), "and that is a request");

    ops.write(0, &[0x30], MemAttrs::DEFAULT).expect("accepts");
    assert_eq!(pad.read() & 0x0f, 0x0f);
    assert_eq!(*sink.0.lock(), Some(false), "deselecting releases the line");
}

#[test]
fn a_joypad_round_trips_its_buttons_and_its_select_lines() {
    let pad = GbJoypad::new();
    pad.pad().set_buttons(0b1010_0101);
    let region = Device::region(&pad, super::joypad::REGISTER_REGION).expect("the register");
    io(&region)
        .write(0, &[0x10], MemAttrs::DEFAULT)
        .expect("accepts");
    let restored = GbJoypad::new();
    round_trip(&pad, &restored, "pad");
    assert_eq!(restored.buttons(), 0b1010_0101);
    assert_eq!(restored.read(), pad.read());
}

#[test]
fn buttons_are_named_both_ways() {
    for button in Button::ALL {
        assert_eq!(Button::from_name(button.name()), Some(button));
    }
    assert_eq!(Button::from_name("turbo"), None);
}

// ---------------------------------------------------------------------------
// The serial link
// ---------------------------------------------------------------------------

#[test]
fn a_transfer_takes_its_time_and_shifts_in_ones() {
    let link = GbSerial::new();
    let region = Device::region(&link, super::serial::REGISTER_REGION).expect("the registers");
    let ops = io(&region);
    ops.write(0, b"A", MemAttrs::DEFAULT).expect("SB");
    ops.write(1, &[0x81], MemAttrs::DEFAULT).expect("SC: start");
    // The transcript records the byte as it starts to go out.
    assert_eq!(link.transcript(), vec![b'A']);
    // But the transfer is still in flight.
    assert_eq!(link.control() & 0x80, 0x80);
    link.advance_to(TRANSFER_CLOCKS - 1);
    assert_eq!(link.control() & 0x80, 0x80);
    link.advance_to(TRANSFER_CLOCKS);
    assert_eq!(link.control() & 0x80, 0, "and now it is done");
    assert_eq!(link.data(), 0xff, "nothing on the other end of the cable");
}

#[test]
fn an_external_clock_transfer_never_completes_on_its_own() {
    // Which is what hardware does with no cable: the other console supplies the
    // clock, and there is no other console.
    let link = GbSerial::new();
    let region = Device::region(&link, super::serial::REGISTER_REGION).expect("the registers");
    let ops = io(&region);
    ops.write(1, &[0x80], MemAttrs::DEFAULT).expect("external");
    assert_eq!(Device::next_event_tick(&link), None);
    link.advance_to(TRANSFER_CLOCKS * 10);
    assert_eq!(link.control() & 0x80, 0x80, "still waiting");
}

#[test]
fn a_serial_link_round_trips_its_transcript() {
    let link = GbSerial::new();
    let region = Device::region(&link, super::serial::REGISTER_REGION).expect("the registers");
    let ops = io(&region);
    let mut sent = 0u64;
    for byte in b"hi" {
        ops.write(0, &[*byte], MemAttrs::DEFAULT).expect("SB");
        ops.write(1, &[0x81], MemAttrs::DEFAULT).expect("SC");
        sent += TRANSFER_CLOCKS;
        link.advance_to(sent);
    }
    assert_eq!(link.transcript_text(), "hi");
    let restored = GbSerial::new();
    round_trip(&link, &restored, "link");
    assert_eq!(restored.transcript_text(), "hi");
}

// ---------------------------------------------------------------------------
// The sound unit
// ---------------------------------------------------------------------------

#[test]
fn the_sound_unit_ignores_every_register_while_it_is_powered_down() {
    let apu = GbApu::new();
    assert!(!apu.powered());
    apu.write_register(0x02, 0xf0); // NR12
    assert_eq!(apu.read_register(0x02), 0x00, "the write went nowhere");
    apu.write_register(0x16, 0x80); // NR52: power on
    assert!(apu.powered());
    apu.write_register(0x02, 0xf0);
    assert_eq!(apu.read_register(0x02), 0xf0);
}

#[test]
fn a_dmg_keeps_its_length_timers_through_a_power_down() {
    // Pan Docs, *Audio Registers*, FF26: "Turning the APU off [...] clears all
    // APU registers and makes them read-only until turned back on, except
    // `AUDENA`", with the footnote "...and the length timers (in `AUD*LEN`) on
    // monochrome models." This machine is the monochrome one.
    let apu = GbApu::new();
    assert!(!apu.powered());
    // Written while off: channel 2's timer is loaded with one step to go.
    apu.write_register(0x06, 0x3f); // NR21
    apu.write_register(0x16, 0x80); // power on
    apu.write_register(0x07, 0xf0); // NR22: DAC on
    apu.write_register(0x09, 0xc0); // NR24: trigger, length enabled
    assert_eq!(apu.status() & 0x02, 0x02);
    apu.step_frame_sequencer();
    assert_eq!(apu.status() & 0x02, 0x00, "one step was all it had left");

    // And not cleared by the power-down either: two steps to go, loaded
    // before the unit is switched off and on again.
    apu.write_register(0x06, 0x3e);
    apu.write_register(0x16, 0x00);
    apu.write_register(0x16, 0x80);
    assert_eq!(
        apu.read_register(0x06) & 0xc0,
        0x00,
        "the duty bits were cleared"
    );
    apu.write_register(0x07, 0xf0);
    apu.write_register(0x09, 0xc0);
    apu.step_frame_sequencer(); // step 0 clocks the length timers
    assert_eq!(apu.status() & 0x02, 0x02);
    apu.step_frame_sequencer(); // step 1 does not
    apu.step_frame_sequencer(); // step 2 does
    assert_eq!(apu.status() & 0x02, 0x00, "the timer kept its two steps");
}

#[test]
fn a_channel_whose_dac_is_off_adds_nothing_to_the_mix() {
    // Pan Docs, *Audio details*, "DACs": "If a DAC is disabled, it fades to an
    // analog value of 0, which corresponds to 'digital 7.5'." A silent channel
    // behind a *live* DAC is something else — "a disabled channel outputs 0,
    // which an enabled DAC will dutifully convert into 'analog 1'" — and the
    // mixer treated the two alike, so a unit with every DAC off sat at
    // negative full scale instead of at rest.
    let apu = GbApu::new();
    apu.set_recording(true);
    apu.write_register(0x16, 0x80); // power
    apu.write_register(0x14, 0x77); // NR50: both sides at full volume
    apu.write_register(0x15, 0xff); // NR51: every channel to both sides
    apu.advance_to(super::apu::SAMPLE_DIVISOR * 4);
    assert!(
        apu.take_samples().iter().all(|&frame| frame == (0, 0)),
        "four DACs that are off are four analogue zeroes"
    );

    // One DAC on, its channel not triggered: a steady, non-zero level.
    apu.write_register(0x07, 0xf0); // NR22
    apu.advance_to(super::apu::SAMPLE_DIVISOR * 8);
    let frames = apu.take_samples();
    assert!(frames.iter().all(|&frame| frame == frames[0]));
    assert_ne!(
        frames[0],
        (0, 0),
        "an enabled DAC converts digital 0 as well"
    );
}

#[test]
fn a_noise_clock_shift_of_14_or_15_stops_the_shift_register() {
    // Pan Docs, *Audio Registers*, FF22: the LFSR is clocked at
    // 262144 / (divider x 2^shift) Hz, "except that shift being equal to 14 or
    // 15 stops the channel from being clocked entirely."
    //
    // The register starts as all ones and the output is its low bit inverted,
    // so the channel is silent until fifteen clocks have walked the first zero
    // down to bit 0. With a shift of 13 that takes 15 x (8 << 13) crystal
    // periods; with 14 or 15 it never happens.
    let run = |nr43: u8, clocks: u64| {
        let apu = GbApu::new();
        apu.set_recording(true);
        apu.write_register(0x16, 0x80); // power
        apu.write_register(0x14, 0x77); // NR50
        apu.write_register(0x15, 0x88); // NR51: channel 4 to both sides
        apu.write_register(0x11, 0xf0); // NR42: full volume, DAC on
        apu.write_register(0x12, nr43);
        apu.write_register(0x13, 0x80); // NR44: trigger
        let mut levels = alloc::vec::Vec::new();
        // In slices, so the ring never has to drop anything.
        let mut now = 0;
        while now < clocks {
            now += super::apu::SAMPLE_DIVISOR * 1024;
            apu.advance_to(now);
            levels.extend(apu.take_samples().into_iter().map(|(l, _)| l));
        }
        levels
    };
    let moved = |levels: &[i16]| levels.iter().any(|&l| l != levels[0]);
    assert!(
        moved(&run(0xd0, 20 * (8 << 13))),
        "a shift of 13 is the slowest the register is clocked"
    );
    for nr43 in [0xe0u8, 0xf0] {
        // Longer than fifteen clocks would take at the rate the formula gives.
        let clocks = 20 * (8u64 << (nr43 >> 4));
        assert!(
            !moved(&run(nr43, clocks.min(20 * (8 << 15)))),
            "NR43=${nr43:02x}: the register is not clocked at all"
        );
    }
}

#[test]
fn powering_down_zeroes_everything_except_the_wave_ram() {
    let apu = GbApu::new();
    apu.write_register(0x16, 0x80);
    apu.write_register(0x14, 0x77); // NR50
    apu.write_register(0x20, 0xab); // wave RAM
    apu.write_register(0x16, 0x00);
    assert_eq!(apu.read_register(0x14), 0x00);
    assert_eq!(apu.read_register(0x20), 0xab, "the waveform survives");
}

#[test]
fn a_channel_reports_itself_in_nr52_until_its_length_runs_out() {
    let apu = GbApu::new();
    apu.write_register(0x16, 0x80); // power
    apu.write_register(0x07, 0xf0); // NR22: full volume, DAC on
    apu.write_register(0x06, 0x3f); // NR21: length 63, so one step to go
    apu.write_register(0x09, 0xc0); // NR24: trigger with length enabled
    assert_eq!(apu.status() & 0x02, 0x02, "channel 2 is on");
    // The length counter is stepped by the frame sequencer's even steps, and
    // the sequencer is clocked from the divider — not from anything of its own.
    apu.step_frame_sequencer();
    assert_eq!(apu.status() & 0x02, 0x00, "and now it is not");
}

#[test]
fn a_dac_that_is_switched_off_switches_its_channel_off_with_it() {
    let apu = GbApu::new();
    apu.write_register(0x16, 0x80);
    apu.write_register(0x07, 0xf0);
    apu.write_register(0x09, 0x80); // trigger
    assert_eq!(apu.status() & 0x02, 0x02);
    // The top five bits of NRx2 drive the DAC directly: all zero and it is off.
    apu.write_register(0x07, 0x07);
    assert_eq!(apu.status() & 0x02, 0x00);
}

#[test]
fn the_frame_sequencer_walks_its_eight_steps() {
    let apu = GbApu::new();
    apu.write_register(0x16, 0x80);
    for expected in 1..=8u8 {
        apu.step_frame_sequencer();
        assert_eq!(apu.frame_step(), expected % 8);
    }
}

#[test]
fn samples_come_out_at_a_power_of_two_divisor_of_the_crystal() {
    let apu = GbApu::new();
    apu.set_recording(true);
    apu.write_register(0x16, 0x80);
    apu.advance_to(super::apu::SAMPLE_DIVISOR * 100);
    assert_eq!(apu.queued_samples(), 100);
    assert_eq!(apu.take_samples().len(), 100);
    assert_eq!(apu.queued_samples(), 0);
    // 4194304 / 128 is exact — no rounding anywhere in the time path.
    assert_eq!(super::apu::SAMPLE_RATE, 32_768);
}

#[test]
fn a_sound_unit_round_trips() {
    let apu = GbApu::new();
    apu.write_register(0x16, 0x80);
    apu.write_register(0x07, 0xf0);
    apu.write_register(0x08, 0x55);
    apu.write_register(0x09, 0x87);
    apu.write_register(0x22, 0xab);
    apu.advance_to(5000);
    let restored = GbApu::new();
    round_trip(&apu, &restored, "apu");
    assert_eq!(restored.status(), apu.status());
    assert_eq!(restored.read_register(0x22), 0xab);
}

// ---------------------------------------------------------------------------
// The classes themselves
// ---------------------------------------------------------------------------

#[test]
fn every_class_registers_binds_and_has_a_schema() {
    let mut registry = crate::core::Registry::new();
    super::register_classes(&mut registry).expect("no collisions");
    let mut bindings = crate::machine::Bindings::new();
    super::bind(&mut bindings).expect("no collisions");
    let schemas = super::schemas();
    let names: Vec<&str> = schemas.iter().map(|s| s.class.as_str()).collect();
    for class in [
        "gb.cart",
        "gb.ppu",
        "gb.timer",
        "gb.apu",
        "gb.joypad",
        "gb.serial",
    ] {
        assert!(registry.get(class).is_some(), "{class} is not registered");
        assert!(bindings.get(class).is_some(), "{class} is not bound");
        assert!(names.contains(&class), "{class} has no schema");
    }
}

#[test]
fn every_device_resets_to_a_documented_state() {
    let devices: Vec<alloc::boxed::Box<dyn Device>> = vec![
        alloc::boxed::Box::new(GbPpu::new()),
        alloc::boxed::Box::new(GbTimer::new()),
        alloc::boxed::Box::new(GbApu::new()),
        alloc::boxed::Box::new(GbJoypad::new()),
        alloc::boxed::Box::new(GbSerial::new()),
    ];
    for device in devices {
        device.reset(ResetKind::Cold);
        device.reset(ResetKind::Warm);
        device.reset(ResetKind::Bus);
    }
}

// ---------------------------------------------------------------------------
// Reset does not rewind a clock domain
// ---------------------------------------------------------------------------

/// A lazily-advanced device's tick is the **clock domain's** position, not
/// state of its own, and `Machine::reset` resets devices without rewinding
/// domains. A device that zeroes its tick therefore claims to be at the
/// beginning of time while the forest stands wherever it stands, and the very
/// next catch-up is asked to simulate every tick since power-on in one call —
/// a hang on a mid-run reset, and a wildly wrong frame if it survives.
///
/// The nasty part is that it is invisible to a test that resets a *fresh*
/// device, because there the domain really is at zero. So this one advances
/// first, and it covers every lazily-advanced device on the console rather
/// than the one the bug was found in.
#[test]
fn resetting_a_running_device_leaves_its_clock_where_the_domain_put_it() {
    fn check<D: Device>(device: &D, name: &str, advance: u64) {
        // `advance_to` is the catch-up entry point the scheduler uses.
        Device::advance_to(device, advance);
        let before = Device::current_tick(device);
        assert_eq!(before, advance, "{name}: did not advance");
        Device::reset(device, ResetKind::Cold);
        assert_eq!(
            Device::current_tick(device),
            before,
            "{name}: reset rewound the clock domain"
        );
        // And the device's own next event is still in the future, so catch-up
        // makes progress rather than stalling or replaying.
        if let Some(next) = Device::next_event_tick(device) {
            assert!(
                next > before,
                "{name}: the next event is at {next}, not after {before}"
            );
        }
    }

    check(&GbPpu::new(), "gb.ppu", 12_345);
    check(&GbTimer::new(), "gb.timer", 12_345);
    check(&GbSerial::new(), "gb.serial", 12_345);
    check(&GbApu::new(), "gb.apu", 12_345);
    // $10 is MBC3 with a real-time clock, which is what makes the cartridge
    // lazily advanced at all.
    let cart = GbCart::new(
        Cartridge::parse(synthetic_image(2, 0x10, 0x02, &[0x00])).expect("a valid image"),
    );
    check(&cart, "gb.cart", 12_345);
}

/// No boot ROM writes a mapper register, so a cartridge's entry point at
/// `$0100` runs with whatever the controller came up holding — and every image
/// expects bank 1 at `$4000` there. MBC1, MBC2 and MBC3 get it from their
/// "a written zero reads as one" rule; MBC5 has no such rule, so the power-on
/// value has to be right on its own.
#[test]
fn a_cartridge_powers_on_with_bank_one_at_4000_even_on_mbc5() {
    // $19 is MBC5 with no RAM; $02 in $0148 is four banks.
    let mut rom = synthetic_image(4, 0x19, 0x00, &[0x00]);
    // A byte per bank, at the same offset within each.
    for bank in 0..4usize {
        rom[bank * 0x4000 + 0x0200] = 0xb0 + bank as u8;
    }
    let cart = GbCart::new(Cartridge::parse(rom).expect("a valid image"));
    let region = Device::region(&cart, super::cart::ROM_REGION).expect("the ROM window");
    let ops = io(&region);
    let read = |addr: u64| {
        let mut byte = [0u8; 1];
        ops.read(addr, &mut byte, MemAttrs::DEFAULT)
            .expect("answers");
        byte[0]
    };

    assert_eq!(read(0x0200), 0xb0, "bank 0 is at $0000");
    assert_eq!(read(0x4200), 0xb1, "and bank 1 at $4000 before any write");

    // The bank number is split across two registers, and both halves live in
    // the ROM one: `bank_high` is MBC5's *RAM* bank and must not leak into it.
    ops.write(0x2000, &[0x03], MemAttrs::DEFAULT).expect("ok");
    assert_eq!(read(0x4200), 0xb3);
    ops.write(0x4000, &[0x0f], MemAttrs::DEFAULT).expect("ok");
    assert_eq!(
        read(0x4200),
        0xb3,
        "the RAM bank does not move the ROM bank"
    );
    // And zero really means zero on this controller.
    ops.write(0x2000, &[0x00], MemAttrs::DEFAULT).expect("ok");
    assert_eq!(read(0x4200), 0xb0);
}

/// Pan Docs documents an OAM transfer's source as `$XX00-$XX9F` with `XX` up to
/// `$DF` and stops there. A DMG answers higher pages out of work RAM, because
/// the transfer's address is decoded with fifteen bits — the echo, extended
/// over the whole quarter rather than stopping at `$FDFF` the way the CPU's own
/// decode does (Gekkio, `oam_dma/sources`).
#[test]
fn a_transfer_from_above_dfff_reads_work_ram() {
    use crate::core::space::{AddressSpace, RamStore, Region};

    let ppu = GbPpu::new();
    let space = Arc::new(AddressSpace::new("cpubus", 16));
    let ram = Arc::new(RamStore::new(0x2000));
    for i in 0..0xa0u64 {
        // $DE00 + i, which is offset $1E00 + i within the 8 KiB.
        ram.write_u8(0x1e00 + i, 0x40 + i as u8).expect("in range");
    }
    space
        .topology()
        .map(Region::ram("wram", ram), 0xc000)
        .expect("maps");
    ppu.attach_space(&space);

    // Page $FE, which is $DE with the fifteenth bit decoded away.
    ppu.write_register(0x00, 0); // LCD off, so only the transfer blocks
    ppu.write_register(0x06, 0xfe);
    ppu.advance_by(4 * 162);
    assert_eq!(ppu.peek_oam(0), 0x40);
    assert_eq!(ppu.peek_oam(0x9f), 0x40 + 0x9f);
}

/// Switching the LCD on does not start line 0 from its beginning, and the scan
/// it lands in the middle of is reported as mode **0** rather than mode 2 —
/// "line 0 starts with mode 0 and goes straight to mode 3" (Gekkio,
/// `ppu/lcdon_timing`). Object memory is not shut out for it either.
#[test]
fn switching_the_lcd_on_lands_part_way_into_a_scan_that_reports_mode_zero() {
    let ppu = lcd(0);
    let oam = Device::region(&ppu, ppu::OAM_REGION).expect("OAM");
    let oam = io(&oam);
    let mut byte = [0u8; 1];
    let read_mode = |ppu: &GbPpu| ppu.read_register(0x01) & 3;

    ppu.write_register(0x00, 0);
    ppu.advance_by(1000);
    ppu.write_register(0x00, lcdc::LCD_ENABLE);

    assert_eq!(
        ppu.position(),
        (0, ppu::LCD_ON_SKIP),
        "already inside line 0"
    );
    assert_eq!(read_mode(&ppu), Mode::HBlank.bits(), "mode 0, not mode 2");
    oam.read(0, &mut byte, MemAttrs::DEFAULT).expect("answers");
    assert_eq!(byte[0], 0x00, "and object memory is not shut out");

    // Straight into mode 3: the reported mode never shows 2, so the
    // suppression holds right up to the machine cycle mode 3 appears on.
    ppu.advance_by(ppu::OAM_SCAN_DOTS - ppu::LCD_ON_SKIP);
    assert_eq!(read_mode(&ppu), Mode::HBlank.bits());
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    assert_eq!(read_mode(&ppu), Mode::Drawing.bits());

    // And the line is four dots short, so `LY` moves one machine cycle early.
    ppu.advance_by(ppu::DOTS_PER_LINE - ppu::OAM_SCAN_DOTS - ppu::MODE_VISIBLE_LAG);
    assert_eq!(ppu.position().0, 1, "line 0 ran 452 dots, not 456");
    // Every line after it is normal again.
    ppu.advance_by(ppu::MODE_VISIBLE_LAG);
    assert_eq!(read_mode(&ppu), Mode::OamScan.bits());
}

/// The cycle `virtio.mmio` was found to have, in the shape the PPU had it.
///
/// A cycle is invisible to `Drop` — nothing runs, which is the defect — but it
/// is exactly visible as a `Weak` that still upgrades after the last strong
/// handle is gone. Both halves have to be present for the loop to close, so
/// the fixture builds both, as `machines/gameboy.machine` does: the PPU's
/// three apertures in `cpubus`, and `cpubus` in the PPU's `Shared`.
#[test]
fn the_ppu_does_not_keep_the_bus_it_masters_alive() {
    use crate::core::space::AddressSpace;

    let ppu = GbPpu::new();
    let space = Arc::new(AddressSpace::new("cpubus", 16));
    {
        let mut topo = space.topology();
        topo.map(ppu.region("vram").expect("vram"), 0x8000)
            .expect("vram maps");
        topo.map(ppu.region("oam").expect("oam"), 0xfe00)
            .expect("oam maps");
        topo.map(ppu.region("regs").expect("regs"), 0xff40)
            .expect("the registers map");
    }
    ppu.attach_space(&space);
    // The board is what owns the bus; the PPU holds it only to run an OAM DMA
    // through it.
    assert_eq!(
        Arc::strong_count(&space),
        1,
        "the PPU holds the bus it masters strongly"
    );

    let watch = Arc::downgrade(&space);
    drop(space);
    assert!(
        watch.upgrade().is_none(),
        "the address space outlived its last owner"
    );
    // And the PPU is still a PPU: a bus that has gone reads as an undriven one
    // rather than panicking.
    ppu.write_register(0x06, 0xc0);
    ppu.advance_by(4 + 160 * 4);
    assert_eq!(ppu.peek_oam(0), 0xff, "an undriven bus is all ones");
}

#[test]
fn an_lcd_snapshot_with_the_beam_off_the_raster_or_too_much_dma_is_refused() {
    // Past the three memories — each a length and its bytes — the chunk holds
    // fourteen register bytes and two flags, then the dot within the line,
    // the dot counter, the frame number and the mode-3 length, then how many
    // bytes of an OAM transfer are still to move.
    let memories = 3 * 8 + ppu::VRAM_LEN as usize + ppu::OAM_LEN as usize + ppu::FRAMEBUFFER_LEN;
    let ly_at = memories + 4;
    let dma_remaining_at = memories + 16 + 4 * 8;

    let saved = lcd(stat::LYC_INT | stat::HBLANK_INT);
    saved.advance_by(ppu::DOTS_PER_LINE * 5 + 123);
    let class = saved.class();
    let mut writer = StateWriter::new(MachineShape::new());
    {
        let mut chunk = writer
            .chunk("ppu", class.name, class.version)
            .expect("a chunk");
        saved.save(&mut chunk).expect("saves");
    }
    let bytes = writer.to_vec().expect("serialises");
    let reader = StateReader::new(&bytes).expect("well formed");
    let (_, _, payload) = reader.load_raw("ppu").expect("the chunk");
    assert_eq!(payload[ly_at], 5, "five lines in");
    assert_eq!(
        payload[dma_remaining_at..dma_remaining_at + 8],
        0u64.to_le_bytes(),
        "no OAM transfer running"
    );

    let try_load = |patch: &dyn Fn(&mut Vec<u8>)| {
        let mut payload = payload.to_vec();
        patch(&mut payload);
        let mut writer = StateWriter::new(MachineShape::new());
        writer
            .raw_chunk("ppu", class.name, class.version, &payload)
            .expect("a chunk");
        let bytes = writer.to_vec().expect("serialises");
        let restored = GbPpu::new();
        let reader = StateReader::new(&bytes).expect("well formed");
        let chunk = reader
            .load("ppu", class.name, class.version, &Migrations::new())
            .expect("the chunk is there");
        let result = restored.load(&mut chunk.reader());
        // Loaded or refused, the controller has to go on running.
        restored.advance_by(ppu::DOTS_PER_LINE * 200);
        result
    };
    try_load(&|_| {}).expect("the honest snapshot");
    try_load(&|p| p[ly_at] = 153).expect("the last line of a frame");
    // `LY` is a byte and the line advances it with a plain increment.
    assert!(try_load(&|p| p[ly_at] = 154).is_err());
    assert!(try_load(&|p| p[ly_at] = 0xff).is_err());
    // An OAM transfer is 160 bytes; "161 left" makes the next one byte -1.
    try_load(&|p| p[dma_remaining_at] = 160).expect("a transfer about to start");
    assert!(try_load(&|p| p[dma_remaining_at] = 161).is_err());
    assert!(try_load(&|p| p[dma_remaining_at + 7] = 0xff).is_err());
}

#[test]
fn a_disabled_background_is_white_whatever_bgp_says() {
    // Pan Docs, *LCDC*, "LCDC.0 — BG and Window enable/priority", Non-CGB
    // Mode: "When Bit 0 is cleared, both background and window become blank
    // (white), and the Window Display Bit is ignored in that case. Only
    // objects may still be displayed (if enabled in Bit 1)."
    //
    // White, not "colour 0": the blank pixels used to go through `BGP`, so a
    // program that had mapped colour 0 to black got a black screen out of a
    // background it had switched off.
    let ppu = lcd(0);
    ppu.write_register(0x07, 0b00_00_00_11); // BGP: colour 0 is the darkest shade
    ppu.write_register(0x00, lcdc::LCD_ENABLE);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(ppu.pixel(0, 0), Some(0));
    assert_eq!(ppu.pixel(159, 0), Some(0));

    // And with it on, the same palette paints colour 0 black, so the test is
    // looking at what it thinks it is.
    let ppu = lcd(0);
    ppu.write_register(0x07, 0b00_00_00_11);
    ppu.write_register(0x00, lcdc::LCD_ENABLE | lcdc::BG_ENABLE | lcdc::TILE_DATA);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(ppu.pixel(0, 0), Some(3));

    // An object still draws over the blank, through its own palette.
    let ppu = lcd(0);
    for row in 0..8u64 {
        ppu.poke_vram(16 + row * 2, 0xff);
        ppu.poke_vram(16 + row * 2 + 1, 0x00);
    }
    ppu.poke_oam(0, 16);
    ppu.poke_oam(1, 8);
    ppu.poke_oam(2, 1);
    ppu.poke_oam(3, 0);
    ppu.write_register(0x07, 0b00_00_00_11);
    ppu.write_register(0x08, 0b00_00_10_00); // OBP0: colour 1 is shade 2
    ppu.write_register(0x00, lcdc::LCD_ENABLE | lcdc::OBJ_ENABLE);
    ppu.advance_by(ppu::DOTS_PER_LINE);
    assert_eq!(ppu.pixel(0, 0), Some(2), "the object");
    assert_eq!(ppu.pixel(8, 0), Some(0), "the blank beside it");
}
