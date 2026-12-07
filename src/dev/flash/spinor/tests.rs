//! What a serial NOR part must refuse, and what a snapshot must carry.
//!
//! Every test here talks to the device the way a controller does — whole
//! frames delimited by a chip select — because that is the only interface it
//! has. `contents()` is used to *check* the array, never to change it.

use super::*;
use crate::bus::spi::{Lines, SpiBus, exchange, exchange_wide, pin as spi_pin};
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Level;
use crate::dev::medium::{self, Medium};

/// A 1 MiB part, which is small enough to erase in a test and still a power of
/// two with a plausible capacity byte.
const SIZE: u64 = 1024 * 1024;

fn new_part() -> SpiNor {
    part_with(Props::new().with("size", Value::Size(SIZE)))
}

fn part_with(props: Props) -> SpiNor {
    SpiNor::new(&props).expect("a plausible part")
}

/// The `-IM`/`-JM` ordering option: memory type `70h`, whose `QE` bit powers
/// up clear and is programmable. The default part is a `-IQ`/`-JQ` (`40h`)
/// with `QE` fixed set, so a test about `QE` needs this one.
fn programmable_quad_part() -> SpiNor {
    part_with(
        Props::new()
            .with("size", Value::Size(SIZE))
            .with("type", Value::Uint(0x70)),
    )
}

/// Clock one whole frame: assert CS, exchange every byte, release CS.
///
/// The return value is what came back on MISO during each byte, so index `n`
/// of the answer belongs to byte `n` of the question — which is the full-duplex
/// truth a request/response shape would hide.
fn frame(part: &SpiNor, bytes: &[u8]) -> Vec<u8> {
    let slave = part.slave();
    slave.select(true);
    let out = bytes
        .iter()
        .map(|b| exchange(&*slave, u32::from(*b)) as u8)
        .collect();
    slave.select(false);
    out
}

/// A frame with every byte on `lines` wires, as a quad or dual controller
/// clocks one. Only the mode and dummy phases read the width.
fn frame_on(part: &SpiNor, lines: u8, bytes: &[u8]) -> Vec<u8> {
    let slave = part.slave();
    slave.select(true);
    let out = bytes
        .iter()
        .map(|b| exchange_wide(&*slave, u32::from(*b), Lines(lines)) as u8)
        .collect();
    slave.select(false);
    out
}

/// A frame that is cut short: CS rises without the instruction finishing.
fn truncated(part: &SpiNor, bytes: &[u8]) {
    let slave = part.slave();
    slave.select(true);
    for b in bytes {
        exchange(&*slave, u32::from(*b));
    }
    slave.select(false);
}

fn write_enable(part: &SpiNor) {
    frame(part, &[CMD_WRITE_ENABLE]);
}

/// `03h` at `addr` for `len` bytes.
fn read(part: &SpiNor, addr: u32, len: usize) -> Vec<u8> {
    let mut req = alloc::vec![CMD_READ, (addr >> 16) as u8, (addr >> 8) as u8, addr as u8,];
    req.extend(core::iter::repeat_n(0u8, len));
    frame(part, &req)[4..].to_vec()
}

fn program(part: &SpiNor, addr: u32, data: &[u8]) {
    write_enable(part);
    let mut req = alloc::vec![
        CMD_PAGE_PROGRAM,
        (addr >> 16) as u8,
        (addr >> 8) as u8,
        addr as u8,
    ];
    req.extend_from_slice(data);
    frame(part, &req);
}

fn erase(part: &SpiNor, cmd: u8, addr: u32) {
    write_enable(part);
    frame(
        part,
        &[cmd, (addr >> 16) as u8, (addr >> 8) as u8, addr as u8],
    );
}

fn status(part: &SpiNor, cmd: u8) -> u8 {
    frame(part, &[cmd, 0])[1]
}

// ---------------------------------------------------------------------------
// identification
// ---------------------------------------------------------------------------

#[test]
fn the_jedec_id_is_the_manufacturer_the_type_and_the_density() {
    let part = new_part();
    // Three answers, and the first byte is the part still driving nothing
    // while it receives the opcode — the full-duplex fact that a
    // request/response model gets wrong.
    let out = frame(&part, &[CMD_JEDEC_ID, 0, 0, 0]);
    assert_eq!(out[0], IDLE_BYTE);
    assert_eq!(&out[1..], &[WINBOND, TYPE_W25Q, 20], "1 MiB is 2^20");
    assert_eq!(part.jedec_id(), [WINBOND, TYPE_W25Q, 20]);
}

#[test]
fn the_jedec_id_repeats_for_as_long_as_the_master_clocks() {
    let part = new_part();
    let out = frame(&part, &[CMD_JEDEC_ID, 0, 0, 0, 0, 0, 0]);
    assert_eq!(&out[1..], &[WINBOND, TYPE_W25Q, 20, WINBOND, TYPE_W25Q, 20]);
}

#[test]
fn the_device_id_takes_a_three_byte_address_and_alternates() {
    let part = new_part();
    let out = frame(&part, &[CMD_DEVICE_ID, 0, 0, 0, 0, 0, 0]);
    assert_eq!(&out[4..], &[WINBOND, 19, WINBOND], "capacity less one");
}

#[test]
fn releasing_power_down_answers_the_device_id_after_three_dummies() {
    let part = new_part();
    frame(&part, &[CMD_POWER_DOWN]);
    // A part in deep power-down answers nothing else.
    assert_eq!(frame(&part, &[CMD_JEDEC_ID, 0, 0, 0])[1..], [IDLE_BYTE; 3]);
    let out = frame(&part, &[CMD_RELEASE_POWER_DOWN, 0, 0, 0, 0]);
    assert_eq!(out[4], 19);
    assert_eq!(frame(&part, &[CMD_JEDEC_ID, 0])[1], WINBOND, "awake again");
}

// ---------------------------------------------------------------------------
// the semantics that make flash flash
// ---------------------------------------------------------------------------

#[test]
fn a_fresh_part_is_erased_rather_than_zeroed() {
    let part = new_part();
    assert_eq!(read(&part, 0, 4), [0xff; 4]);
    assert!(part.contents().iter().all(|b| *b == 0xff));
}

#[test]
fn a_page_program_writes_and_a_read_reads_it_back() {
    let part = new_part();
    program(&part, 0x1234, b"hello");
    assert_eq!(read(&part, 0x1234, 5), b"hello");
    assert_eq!(read(&part, 0x1239, 1), [0xff], "and no further");
}

#[test]
fn a_program_can_only_clear_bits() {
    let part = new_part();
    program(&part, 0, &[0x0f]);
    assert_eq!(read(&part, 0, 1), [0x0f]);
    // The rule the device exists to enforce. `0xf0` over `0x0f` is `0x00`,
    // not `0xf0`: a write that could set a bit back to one would let every
    // fault-tolerant-write scheme ever built succeed at something the silicon
    // refuses.
    program(&part, 0, &[0xf0]);
    assert_eq!(read(&part, 0, 1), [0x00]);
}

#[test]
fn a_program_without_write_enable_does_nothing() {
    let part = new_part();
    // No `06h` first.
    frame(&part, &[CMD_PAGE_PROGRAM, 0, 0, 0, 0x55]);
    assert_eq!(read(&part, 0, 1), [0xff]);
}

#[test]
fn a_completed_program_clears_the_write_enable_latch() {
    let part = new_part();
    write_enable(&part);
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_WEL, SR1_WEL);
    frame(&part, &[CMD_PAGE_PROGRAM, 0, 0, 0, 0x55]);
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_WEL, 0);
    // Which is why the second program without a fresh `06h` does nothing.
    frame(&part, &[CMD_PAGE_PROGRAM, 0, 0, 1, 0x55]);
    assert_eq!(read(&part, 1, 1), [0xff]);
}

#[test]
fn write_disable_clears_the_latch() {
    let part = new_part();
    write_enable(&part);
    frame(&part, &[CMD_WRITE_DISABLE]);
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_WEL, 0);
}

#[test]
fn a_page_program_wraps_within_its_page() {
    let part = new_part();
    write_enable(&part);
    let mut req = alloc::vec![CMD_PAGE_PROGRAM, 0, 0, 0xfe];
    // Four bytes from offset 0xfe: two land at the end of the page and two
    // wrap to its start, rather than spilling into the next page.
    req.extend_from_slice(&[1, 2, 3, 4]);
    frame(&part, &req);
    assert_eq!(read(&part, 0xfe, 2), [1, 2]);
    assert_eq!(read(&part, 0x00, 2), [3, 4]);
    assert_eq!(read(&part, 0x100, 1), [0xff], "the next page is untouched");
}

#[test]
fn an_erase_sets_a_whole_sector_and_only_that_sector() {
    let part = new_part();
    program(&part, 0x0ffe, &[0, 0]);
    program(&part, 0x1000, &[0]);
    program(&part, 0x2000, &[0]);
    erase(&part, CMD_SECTOR_ERASE, 0x1abc);
    assert_eq!(read(&part, 0x0ffe, 2), [0, 0], "below the sector");
    assert_eq!(read(&part, 0x1000, 1), [0xff], "inside it");
    assert_eq!(read(&part, 0x2000, 1), [0], "above it");
}

#[test]
fn the_three_erase_granules_are_the_sizes_the_opcodes_name() {
    for (cmd, span) in [
        (CMD_SECTOR_ERASE, SECTOR),
        (CMD_HALF_BLOCK_ERASE, HALF_BLOCK),
        (CMD_BLOCK_ERASE, BLOCK),
    ] {
        let part = new_part();
        for at in [0u32, span as u32 - 1, span as u32] {
            program(&part, at, &[0]);
        }
        // An address in the middle: the granule is aligned down, not taken
        // literally.
        erase(&part, cmd, span as u32 / 2 + 1);
        assert_eq!(read(&part, 0, 1), [0xff], "{cmd:#04x}");
        assert_eq!(read(&part, span as u32 - 1, 1), [0xff], "{cmd:#04x}");
        assert_eq!(read(&part, span as u32, 1), [0], "{cmd:#04x} stops here");
    }
}

#[test]
fn a_chip_erase_takes_the_whole_part() {
    let part = new_part();
    program(&part, 0, &[0]);
    program(&part, (SIZE - 1) as u32, &[0]);
    write_enable(&part);
    frame(&part, &[CMD_CHIP_ERASE]);
    assert!(part.contents().iter().all(|b| *b == 0xff));
}

// ---------------------------------------------------------------------------
// framing: an instruction cut short is not executed
// ---------------------------------------------------------------------------

#[test]
fn an_erase_whose_address_never_finished_is_not_executed() {
    let part = new_part();
    program(&part, 0, &[0x00]);
    write_enable(&part);
    // Two of the three address bytes, then CS rises. The datasheet is
    // explicit that the instruction is not executed — and the write-enable
    // latch survives, because nothing completed to clear it.
    truncated(&part, &[CMD_SECTOR_ERASE, 0, 0]);
    assert_eq!(read(&part, 0, 1), [0x00], "the sector was not erased");
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_WEL, SR1_WEL);
}

#[test]
fn a_page_program_with_no_data_bytes_is_not_executed() {
    let part = new_part();
    write_enable(&part);
    truncated(&part, &[CMD_PAGE_PROGRAM, 0, 0, 0]);
    assert_eq!(read(&part, 0, 1), [0xff]);
    assert_eq!(
        status(&part, CMD_READ_STATUS1) & SR1_WEL,
        SR1_WEL,
        "nothing completed, so nothing cleared the latch"
    );
}

#[test]
fn an_unknown_opcode_is_ignored_for_the_rest_of_the_frame() {
    let part = new_part();
    write_enable(&part);
    // `0xaa` is not an instruction; the bytes after it must not be mistaken
    // for one.
    frame(&part, &[0xaa, CMD_CHIP_ERASE, 0, 0]);
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_WEL, SR1_WEL);
}

// ---------------------------------------------------------------------------
// reads
// ---------------------------------------------------------------------------

#[test]
fn fast_read_costs_one_dummy_byte_and_plain_read_none() {
    let part = new_part();
    program(&part, 0x10, &[0xa5, 0x5a]);
    assert_eq!(read(&part, 0x10, 2), [0xa5, 0x5a]);
    let out = frame(&part, &[CMD_FAST_READ, 0, 0, 0x10, 0, 0, 0]);
    assert_eq!(&out[5..], &[0xa5, 0x5a], "one dummy byte, then the array");
}

#[test]
fn a_read_running_off_the_end_wraps_to_the_start() {
    let part = new_part();
    program(&part, 0, &[0x11]);
    let out = frame(
        &part,
        &[CMD_READ, ((SIZE - 1) >> 16) as u8, 0xff, 0xff, 0, 0],
    );
    assert_eq!(out[5], 0x11, "the byte after the last is the first");
}

#[test]
fn a_quad_read_needs_the_quad_enable_bit() {
    let part = programmable_quad_part();
    program(&part, 0, &[0x42]);
    // Refused: `QE` is clear out of reset on a `-IM` part, so the frame is
    // ignored entirely.
    let out = frame(&part, &[CMD_FAST_READ_QUAD_OUT, 0, 0, 0, 0, 0]);
    assert_eq!(out[5], IDLE_BYTE);
    // Set `QE` through `31h` and the same frame answers.
    write_enable(&part);
    frame(&part, &[CMD_WRITE_STATUS2, SR2_QE]);
    assert_eq!(status(&part, CMD_READ_STATUS2) & SR2_QE, SR2_QE);
    let out = frame(&part, &[CMD_FAST_READ_QUAD_OUT, 0, 0, 0, 0, 0]);
    assert_eq!(out[5], 0x42);
}

#[test]
fn the_memory_type_byte_decides_whether_quad_enable_is_fixed() {
    // `40h` is the ordering option whose `QE` is fixed set: it powers up set
    // and a status-register write cannot clear it (§11, §7.1.4).
    let fixed = new_part();
    assert_eq!(status(&fixed, CMD_READ_STATUS2) & SR2_QE, SR2_QE);
    write_enable(&fixed);
    frame(&fixed, &[CMD_WRITE_STATUS2, 0]);
    assert_eq!(status(&fixed, CMD_READ_STATUS2) & SR2_QE, SR2_QE);
    // `70h` powers up clear and takes the write.
    let programmable = programmable_quad_part();
    assert_eq!(status(&programmable, CMD_READ_STATUS2) & SR2_QE, 0);
}

#[test]
fn the_io_reads_consume_their_mode_byte_and_forget_it() {
    let part = new_part();
    program(&part, 0x20, &[0xc3, 0x3c]);
    // `BBh`: four mode clocks on two lines, which is one dual byte, and no
    // further dummy — so the data starts at byte 5.
    let out = frame_on(&part, 2, &[CMD_FAST_READ_DUAL_IO, 0, 0, 0x20, 0xff, 0, 0]);
    assert_eq!(&out[5..], &[0xc3, 0x3c]);
    // `EBh`: two mode clocks plus four dummy clocks on four lines, which is
    // three quad bytes, so the data starts at byte 7.
    let out = frame_on(
        &part,
        4,
        &[CMD_FAST_READ_QUAD_IO, 0, 0, 0x20, 0xff, 0, 0, 0, 0],
    );
    assert_eq!(&out[7..], &[0xc3, 0x3c]);
    // And the mode byte leaves nothing behind: the frame after it still needs
    // its opcode. This generation has no continuous-read latch, whatever the
    // `FV` family did.
    let out = frame_on(&part, 4, &[0, 0, 0x20, 0xff, 0, 0]);
    assert_ne!(out[5], 0xc3, "no opcode, no read");
}

#[test]
fn dummy_phases_count_clocks_whatever_width_they_are_clocked_at() {
    // Eight dummy clocks are one byte on one line, two on two and four on
    // four: the stm32 QSPI controllers clock `6Bh`'s at quad width and
    // `3Bh`'s at dual, a one-line controller at one.
    let part = new_part();
    program(&part, 0x30, b"clk");
    for (cmd, lines, bytes) in [
        (CMD_FAST_READ, 1u8, 1usize),
        (CMD_FAST_READ_QUAD_OUT, 4, 4),
        (CMD_FAST_READ_QUAD_OUT, 1, 1),
        (CMD_FAST_READ_DUAL_OUT, 2, 2),
        (CMD_FAST_READ_DUAL_OUT, 1, 1),
    ] {
        let mut req = alloc::vec![cmd, 0, 0, 0x30];
        req.extend(core::iter::repeat_n(0xffu8, bytes));
        req.extend([0, 0, 0]);
        let out = frame_on(&part, lines, &req);
        assert_eq!(&out[4 + bytes..], b"clk", "{cmd:02x}h on {lines} line(s)");
    }
}

// ---------------------------------------------------------------------------
// the status registers
// ---------------------------------------------------------------------------

#[test]
fn busy_never_reads_set_because_this_model_takes_no_time() {
    let part = new_part();
    // The polling loop firmware writes. It terminates on the first read here,
    // deliberately: see the module docs for why a serial part gets no clock
    // domain.
    erase(&part, CMD_SECTOR_ERASE, 0);
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_BUSY, 0);
}

#[test]
fn a_status_register_write_keeps_the_bits_that_are_the_parts_own() {
    let part = new_part();
    write_enable(&part);
    // Every bit set: `BUSY` and `WEL` must not take, because they are status
    // rather than settings.
    frame(&part, &[CMD_WRITE_STATUS1, 0xff]);
    let sr1 = status(&part, CMD_READ_STATUS1);
    assert_eq!(sr1 & (SR1_BUSY | SR1_WEL), 0);
    assert_eq!(sr1, SR1_WRITABLE);
}

#[test]
fn writing_status_register_one_can_carry_register_two_as_well() {
    let part = new_part();
    write_enable(&part);
    frame(&part, &[CMD_WRITE_STATUS1, SR1_SRP, SR2_QE]);
    assert_eq!(status(&part, CMD_READ_STATUS1), SR1_SRP);
    assert_eq!(status(&part, CMD_READ_STATUS2), SR2_QE);
}

#[test]
fn write_protect_with_srp_set_freezes_the_status_register() {
    let part = part_with(
        Props::new()
            .with("size", Value::Size(SIZE))
            .with("readonly", true),
    );
    write_enable(&part);
    frame(&part, &[CMD_WRITE_STATUS1, SR1_SRP]);
    assert_eq!(status(&part, CMD_READ_STATUS1), SR1_SRP, "the first takes");
    // `WP#` low plus `SRP` is hardware protection: from here the register
    // cannot be changed at all, not even to clear `SRP`.
    write_enable(&part);
    frame(&part, &[CMD_WRITE_STATUS1, 0]);
    assert_eq!(status(&part, CMD_READ_STATUS1), SR1_SRP);
}

// ---------------------------------------------------------------------------
// block protection
// ---------------------------------------------------------------------------

#[test]
fn block_protection_refuses_a_program_inside_the_protected_range() {
    let part = new_part();
    write_enable(&part);
    // BP = 1 with TB clear protects the top sixty-fourth of the array.
    frame(&part, &[CMD_WRITE_STATUS1, 1 << SR1_BP_SHIFT]);
    let protected = (SIZE - SIZE / 64) as u32;
    program(&part, protected, &[0x00]);
    assert_eq!(read(&part, protected, 1), [0xff], "refused");
    program(&part, protected - 1, &[0x00]);
    assert_eq!(read(&part, protected - 1, 1), [0x00], "just below, allowed");
}

#[test]
fn the_complement_bit_turns_the_protected_range_inside_out() {
    let part = new_part();
    write_enable(&part);
    frame(&part, &[CMD_WRITE_STATUS1, 1 << SR1_BP_SHIFT, SR2_CMP]);
    let boundary = (SIZE - SIZE / 64) as u32;
    program(&part, boundary, &[0x00]);
    assert_eq!(read(&part, boundary, 1), [0x00], "the top is now free");
    program(&part, 0, &[0x00]);
    assert_eq!(read(&part, 0, 1), [0xff], "and everything below is not");
}

#[test]
fn block_protection_refuses_an_erase_too() {
    let part = new_part();
    program(&part, 0, &[0x00]);
    write_enable(&part);
    // TB set puts the protected range at the bottom.
    frame(&part, &[CMD_WRITE_STATUS1, (1 << SR1_BP_SHIFT) | SR1_TB]);
    erase(&part, CMD_SECTOR_ERASE, 0);
    assert_eq!(read(&part, 0, 1), [0x00], "the sector survived");
}

// ---------------------------------------------------------------------------
// addressing and reset
// ---------------------------------------------------------------------------

#[test]
fn four_byte_address_mode_changes_how_many_bytes_a_frame_carries() {
    let part = new_part();
    program(&part, 0x30, &[0x77]);
    frame(&part, &[CMD_ENTER_4B]);
    assert_eq!(status(&part, CMD_READ_STATUS3) & SR3_ADS, SR3_ADS);
    let out = frame(&part, &[CMD_READ, 0, 0, 0, 0x30, 0]);
    assert_eq!(out[5], 0x77, "four address bytes now");
    frame(&part, &[CMD_EXIT_4B]);
    assert_eq!(read(&part, 0x30, 1), [0x77], "three again");
}

#[test]
fn the_status_register_lock_bit_holds_until_a_power_cycle() {
    let part = new_part();
    write_enable(&part);
    // `SRL` set is §7.1.1's power-supply lock-down.
    frame(&part, &[CMD_WRITE_STATUS1, SR1_SEC, SR2_SRL]);
    write_enable(&part);
    frame(&part, &[CMD_WRITE_STATUS1, 0]);
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_SEC, SR1_SEC, "frozen");
    // Nothing but a power cycle lifts it, and a power cycle is a cold reset.
    part.reset(ResetKind::Cold);
    assert_eq!(status(&part, CMD_READ_STATUS2) & SR2_SRL, 0);
}

#[test]
fn the_software_reset_needs_both_halves_and_keeps_the_contents() {
    let part = new_part();
    program(&part, 0, &[0x5a]);
    frame(&part, &[CMD_ENTER_4B]);
    // `99h` on its own does nothing: only `66h` immediately before it arms it.
    frame(&part, &[CMD_RESET]);
    assert_eq!(status(&part, CMD_READ_STATUS3) & SR3_ADS, SR3_ADS);
    frame(&part, &[CMD_ENABLE_RESET]);
    frame(&part, &[CMD_RESET]);
    assert_eq!(status(&part, CMD_READ_STATUS3) & SR3_ADS, 0);
    assert_eq!(read(&part, 0, 1), [0x5a], "a reset is not an erase");
}

#[test]
fn a_device_reset_keeps_the_contents() {
    let part = new_part();
    program(&part, 0x40, &[0x13]);
    part.reset(ResetKind::Cold);
    assert_eq!(read(&part, 0x40, 1), [0x13], "flash is non-volatile");
    assert_eq!(status(&part, CMD_READ_STATUS1) & SR1_WEL, 0);
}

// ---------------------------------------------------------------------------
// the two link models
// ---------------------------------------------------------------------------

/// Clock a frame in bit by bit through [`SlavePins`], the way an SPI
/// controller in `link = "wired"` or a guest bit-banging GPIO would.
fn wired_frame(part: &SpiNor, bytes: &[u8]) -> Vec<u8> {
    let pins = part.pins();
    pins.drive(spi_pin::CS, Level::Low);
    let mut out = Vec::new();
    for byte in bytes {
        let mut got = 0u8;
        for bit in (0..8).rev() {
            // Mode 0: MOSI settles, SCK rises and samples, SCK falls.
            pins.drive(spi_pin::MOSI, Level::from_bool(byte >> bit & 1 != 0));
            got = (got << 1) | u8::from(pins.miso_level().is_high());
            pins.drive(spi_pin::SCK, Level::High);
            pins.drive(spi_pin::SCK, Level::Low);
        }
        out.push(got);
    }
    pins.drive(spi_pin::CS, Level::High);
    out
}

#[test]
fn a_bit_banged_frame_says_exactly_what_a_transactional_one_says() {
    // The claim `docs/buses/low-speed.md` asks for, at the device rather than
    // the fabric: one model, two links, the same answer. Programming through
    // the wires and reading back transactionally is the strong form of it.
    let wired = new_part();
    let transactional = new_part();

    let seq: &[&[u8]] = &[
        &[CMD_JEDEC_ID, 0, 0, 0],
        &[CMD_WRITE_ENABLE],
        &[CMD_PAGE_PROGRAM, 0, 0x02, 0x00, 0xde, 0xad, 0xbe, 0xef],
        &[CMD_READ_STATUS1, 0],
        &[CMD_READ, 0, 0x02, 0x00, 0, 0, 0, 0],
    ];
    for words in seq {
        assert_eq!(
            wired_frame(&wired, words),
            frame(&transactional, words),
            "frame {words:02x?}"
        );
    }
    assert_eq!(wired.contents(), transactional.contents());
}

#[test]
fn the_bus_routes_a_word_to_the_chip_select_the_part_answers_on() {
    let bus = SpiBus::new();
    let part = new_part();
    bus.attach(ChipSelect(3), part.slave())
        .expect("cs3 is free");
    // Nothing selected reads as the pull-up, which is what firmware probing an
    // empty bus sees.
    assert_eq!(bus.transfer(u32::from(CMD_JEDEC_ID)), 0xffff_ffff);
    bus.select(Some(ChipSelect(3)));
    assert_eq!(bus.transfer(u32::from(CMD_JEDEC_ID)) as u8, IDLE_BYTE);
    assert_eq!(bus.transfer(0) as u8, WINBOND);
    bus.select(None);
}

// ---------------------------------------------------------------------------
// snapshots
// ---------------------------------------------------------------------------

fn snapshot(part: &SpiNor) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("nor", CLASS.name).expect("a fresh shape");
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("nor", CLASS.name, CLASS.version)
            .expect("one chunk");
        part.save(&mut chunk).expect("the flash saves");
    }
    w.to_vec().expect("a snapshot")
}

fn restore(part: &SpiNor, bytes: &[u8]) {
    let reader = StateReader::new(bytes).expect("a snapshot");
    let chunk = reader
        .load("nor", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    part.load(&mut chunk.reader()).expect("the flash loads");
}

#[test]
fn a_snapshot_round_trips_to_an_identical_chunk() {
    let part = new_part();
    program(&part, 0x800, b"state");
    write_enable(&part);
    let first = snapshot(&part);

    let other = new_part();
    restore(&other, &first);
    assert_eq!(snapshot(&other), first, "identical bytes, identical hash");
    assert_eq!(other.contents(), part.contents());
    assert_eq!(other.status(1) & SR1_WEL, SR1_WEL, "and the latch");
}

#[test]
fn a_snapshot_taken_mid_frame_carries_the_staged_page_program() {
    let part = new_part();
    let slave = part.slave();
    // A page program whose data has been latched and whose chip select has not
    // risen. The write has *not* happened yet, and a snapshot that restored
    // this as idle would swallow it.
    write_enable(&part);
    slave.select(true);
    for b in [CMD_PAGE_PROGRAM, 0, 0, 0x10, 0x0f, 0xf0] {
        exchange(&*slave, u32::from(b));
    }
    let bytes = snapshot(&part);
    assert_eq!(read(&part, 0x10, 2), [0xff, 0xff], "not yet committed");

    let other = new_part();
    restore(&other, &bytes);
    // Finish the frame on the *restored* part: the rising edge commits what
    // the snapshot carried.
    other.slave().select(false);
    assert_eq!(read(&other, 0x10, 2), [0x0f, 0xf0]);
}

#[test]
fn a_snapshot_taken_between_an_erase_and_its_chip_select_carries_it() {
    let part = new_part();
    program(&part, 0x2000, &[0x00]);
    write_enable(&part);
    let slave = part.slave();
    slave.select(true);
    for b in [CMD_SECTOR_ERASE, 0, 0x20, 0x00] {
        exchange(&*slave, u32::from(b));
    }
    let bytes = snapshot(&part);
    assert_eq!(read(&part, 0x2000, 1), [0x00], "the erase has not run");

    let other = new_part();
    restore(&other, &bytes);
    other.slave().select(false);
    assert_eq!(read(&other, 0x2000, 1), [0xff], "and now it has");
}

/// Clock bits `first .. first + count` of `byte` in through the pins.
///
/// Mode 0, MSB first, exactly as [`wired_frame`] does it — this is that
/// function taken a few bits at a time, so a snapshot can be caught between
/// two of them.
fn clock_bits(part: &SpiNor, byte: u8, first: u32, count: u32) {
    let pins = part.pins();
    for i in first..first + count {
        let bit = 7 - i;
        pins.drive(spi_pin::MOSI, Level::from_bool(byte >> bit & 1 != 0));
        pins.drive(spi_pin::SCK, Level::High);
        pins.drive(spi_pin::SCK, Level::Low);
    }
}

/// Clock `count` more whole bytes out of a frame already in progress.
fn wired_tail(part: &SpiNor, count: usize) -> Vec<u8> {
    let pins = part.pins();
    let mut out = Vec::new();
    for _ in 0..count {
        let mut got = 0u8;
        for _ in 0..8 {
            pins.drive(spi_pin::MOSI, Level::Low);
            got = (got << 1) | u8::from(pins.miso_level().is_high());
            pins.drive(spi_pin::SCK, Level::High);
            pins.drive(spi_pin::SCK, Level::Low);
        }
        out.push(got);
    }
    out
}

/// The third `9Fh` byte for a [`SIZE`]-byte part: log2 of the capacity.
fn capacity_byte() -> u8 {
    SIZE.trailing_zeros() as u8
}

#[test]
fn a_snapshot_taken_mid_word_carries_the_bits_already_clocked_in() {
    // The defect this chunk's v2 exists for. `flash.spinor` saved its *byte*
    // decoder and left the bit-level shifter inside its `SlavePins` at
    // power-on, so a snapshot taken between two SCK edges came back having
    // forgotten the bits already on the wire — and the next byte the part
    // decoded was a different byte.
    //
    // The check is the only one that can see a field `save` omits: restore
    // into a part that has only ever been reset, then **run both forward** and
    // compare. Re-saving and diffing the bytes cannot fail here however wrong
    // the restore is, because both sides of that comparison are functions of
    // what `save` writes.
    let part = new_part();
    let pins = part.pins();
    pins.drive(spi_pin::CS, Level::Low);
    // Five bits of `9Fh`. The decoder has seen nothing at all yet; every bit
    // of this frame so far lives in the shifter.
    clock_bits(&part, CMD_JEDEC_ID, 0, 5);

    let bytes = snapshot(&part);
    let other = new_part();
    restore(&other, &bytes);

    // Both parts finish the same opcode and read the same identifier back.
    let mut answers = Vec::new();
    for one in [&part, &other] {
        clock_bits(one, CMD_JEDEC_ID, 5, 3);
        answers.push(wired_tail(one, 3));
    }
    assert_eq!(
        answers[1], answers[0],
        "the restored part answered a different frame"
    );
    assert_eq!(
        answers[0],
        alloc::vec![WINBOND, TYPE_W25Q, capacity_byte()],
        "and neither of them answered the identifier"
    );
    assert_eq!(
        snapshot(&other),
        snapshot(&part),
        "and they end up agreeing"
    );
}

// ---------------------------------------------------------------------------
// migration
// ---------------------------------------------------------------------------

/// The v3 suffix: vcr, evcr, nvcr (u16), fsr, xip, read_cmd and first_dummy.
const V3_BYTES: usize = 1 + 1 + 2 + 1 + 1 + 1 + 1;
/// The v2 suffix: u32 + u32 + u8 + four bools.
const SHIFTER_BYTES: usize = 4 + 4 + 1 + 4;

/// Rewrite a v3 snapshot as the `version` one an older build would have
/// written.
///
/// v1 ended at the page-program latch's coverage map, v2 appended the seven
/// shifter fields and v3 the N25Q registers, so each older encoding is a
/// byte-for-byte *prefix* of the newer one and truncating is not an
/// approximation of an old build's output — it is that output, as long as the
/// snapshot was taken with the shifter at rest and the N25Q registers at their
/// factory values, which is the only state the older versions could describe.
/// The caller arranges that.
fn as_version(bytes: &[u8], version: u32) -> Vec<u8> {
    let reader = StateReader::new(bytes).expect("a snapshot");
    let (class, stored, data) = reader.load_raw("nor").expect("the chunk is there");
    assert_eq!(
        stored, 3,
        "this helper knows how to undo v3 and nothing else"
    );
    let cut = match version {
        1 => V3_BYTES + SHIFTER_BYTES,
        2 => V3_BYTES,
        _ => panic!("v{version} is not an older encoding"),
    };
    let mut w = StateWriter::new(reader.shape().clone());
    w.raw_chunk("nor", class, version, &data[..data.len() - cut])
        .expect("one chunk");
    w.to_vec().expect("an older snapshot")
}

fn as_v1(bytes: &[u8]) -> Vec<u8> {
    as_version(bytes, 1)
}

#[test]
fn a_v2_chunk_loads_with_the_factory_configuration() {
    let part = new_part();
    program(&part, 0x400, b"before");
    write_enable(&part);
    let v3 = snapshot(&part);
    let v2 = as_version(&v3, 2);
    let other = new_part();
    let reader = StateReader::new(&v2).expect("a v2 snapshot");
    let chunk = reader
        .load("nor", CLASS.name, CLASS.version, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::flash::spinor::migrations(&mut m).expect("the component's migrations");
            m
        })
        .expect("a v2 chunk upgrades");
    assert_eq!(chunk.stored_version(), 2);
    other.load(&mut chunk.reader()).expect("and it loads");
    assert_eq!(snapshot(&other), v3, "the same state, byte for byte");
}

#[test]
fn a_v2_chunk_caught_in_a_dummy_phase_counts_its_bytes_as_clocks() {
    // v2 counted the dummy phase in bytes and v3 counts clocks. A part can
    // only be caught mid-frame by a one-line controller, where a byte is
    // eight clocks, which is what the migration assumes.
    let part = new_part();
    program(&part, 0x50, b"mid");
    let slave = part.slave();
    slave.select(true);
    for b in [CMD_FAST_READ, 0, 0, 0x50] {
        exchange(&*slave, u32::from(b));
    }
    let v3 = snapshot(&part);
    let mut v2 = as_version(&v3, 2);
    // Put back the byte count a v2 build wrote: one dummy byte to come.
    let reader = StateReader::new(&v2).expect("a v2 snapshot");
    let (_, _, data) = reader.load_raw("nor").expect("the chunk");
    let len = u64::from_le_bytes(data[..8].try_into().unwrap()) as usize;
    let at_in_chunk = 8 + len + 4 + 8 + 1;
    assert_eq!(data[at_in_chunk], 8, "v3 says eight clocks");
    let chunk_start = v2
        .windows(data.len())
        .position(|w| w == data)
        .expect("the chunk's bytes are in the snapshot");
    v2[chunk_start + at_in_chunk] = 1;
    let other = new_part();
    let reader = StateReader::new(&v2).expect("still well framed");
    let chunk = reader
        .load("nor", CLASS.name, CLASS.version, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::flash::spinor::migrations(&mut m).expect("the component's migrations");
            m
        })
        .expect("a v2 chunk upgrades");
    other.load(&mut chunk.reader()).expect("and it loads");
    let slave = other.slave();
    let out: Vec<u8> = [0xffu32, 0, 0, 0]
        .iter()
        .map(|b| exchange(&*slave, *b) as u8)
        .collect();
    slave.select(false);
    assert_eq!(&out[1..], b"mid", "one dummy byte, then the data");
}

#[test]
fn a_v1_chunk_loads_into_this_build_and_the_part_runs_on() {
    // §4.5 asks for a *cross-version* load, and says in as many words that a
    // round-trip never exercises one. This is that test at the device: a v1
    // chunk, the migration table `Machine::load` actually uses, and then both
    // parts driven forward — because a migration that produced plausible bytes
    // and a broken part would pass anything weaker.
    let part = new_part();
    program(&part, 0x400, b"before");
    write_enable(&part);
    let v2 = snapshot(&part);
    let v1 = as_v1(&v2);
    assert!(v1.len() < v2.len(), "v1 really is the shorter encoding");

    let other = new_part();
    let reader = StateReader::new(&v1).expect("a v1 snapshot");
    let chunk = reader
        .load("nor", CLASS.name, CLASS.version, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::flash::spinor::migrations(&mut m).expect("the component's migrations");
            m
        })
        .expect("a v1 chunk upgrades");
    assert!(chunk.migrated(), "the chain ran");
    assert_eq!(chunk.stored_version(), 1);
    other.load(&mut chunk.reader()).expect("and it loads");

    // The array, the latch and the decoder all came across.
    assert_eq!(other.contents(), part.contents());
    assert_eq!(other.status(1) & SR1_WEL, SR1_WEL);
    // And the two parts are the same machine from here on: the same frames get
    // the same answers, and the states stay equal.
    for words in [
        &[CMD_JEDEC_ID, 0, 0, 0][..],
        &[CMD_PAGE_PROGRAM, 0, 0x04, 0x00, 0x11, 0x22][..],
        &[CMD_READ, 0, 0x04, 0x00, 0, 0, 0, 0][..],
    ] {
        assert_eq!(
            frame(&other, words),
            frame(&part, words),
            "frame {words:02x?}"
        );
    }
    assert_eq!(snapshot(&other), snapshot(&part));
}

#[test]
fn a_v1_chunk_with_no_migration_table_is_refused_by_name() {
    // The other half of the contract: without the table the load fails loudly,
    // naming the gap, rather than reading the shifter fields off the end of a
    // shorter chunk.
    let part = new_part();
    let v1 = as_v1(&snapshot(&part));
    let reader = StateReader::new(&v1).expect("a v1 snapshot");
    let e = reader
        .load("nor", CLASS.name, CLASS.version, &Migrations::new())
        .expect_err("no steps registered")
        .to_string();
    assert!(e.contains(CLASS_NAME), "{e}");
    assert!(e.contains("v1"), "{e}");
}

#[test]
fn the_migration_survives_a_chunk_that_is_not_a_v1_chunk() {
    // A migration is a parser on untrusted input like everything else that
    // reads a snapshot: the step must not panic on bytes that are nothing like
    // a v1 chunk, and the v2 `load` behind it must reject them.
    let table = {
        let mut m = crate::core::state::Migrations::new();
        crate::dev::flash::spinor::migrations(&mut m).expect("the component's migrations");
        m
    };
    for hostile in [
        alloc::vec![],
        alloc::vec![0u8; 1],
        alloc::vec![0xff; 64],
        alloc::vec![0x00; 4096],
    ] {
        let mut shape = MachineShape::new();
        shape.add_device("nor", CLASS.name).expect("a fresh shape");
        let mut w = StateWriter::new(shape);
        w.raw_chunk("nor", CLASS.name, 1, &hostile)
            .expect("a chunk");
        let bytes = w.to_vec().expect("a snapshot");
        let reader = StateReader::new(&bytes).expect("well framed");
        let chunk = reader
            .load("nor", CLASS.name, CLASS.version, &table)
            .expect("the step copies whatever it is handed");
        let part = new_part();
        // The step appends a power-on shifter to arbitrary bytes; it is the
        // *device's* `load` that must refuse them, and it must do so with an
        // error rather than a panic.
        assert!(part.load(&mut chunk.reader()).is_err(), "{hostile:02x?}");
    }
}

#[test]
fn a_snapshot_from_a_differently_sized_part_is_refused() {
    let big = part_with(Props::new().with("size", Value::Size(SIZE)));
    let bytes = snapshot(&big);
    let small = part_with(Props::new().with("size", Value::Size(SIZE / 2)));
    let reader = StateReader::new(&bytes).expect("a snapshot");
    let chunk = reader
        .load("nor", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    let e = small
        .load(&mut chunk.reader())
        .expect_err("1 MiB is not 512 KiB")
        .to_string();
    assert!(e.contains("1048576") && e.contains("524288"), "{e}");
}

// ---------------------------------------------------------------------------
// construction
// ---------------------------------------------------------------------------

#[test]
fn a_size_that_is_not_a_power_of_two_is_refused() {
    let e = SpiNor::new(&Props::new().with("size", Value::Size(3 * BLOCK)))
        .expect_err("the capacity byte is a logarithm")
        .to_string();
    assert!(e.contains("logarithm"), "{e}");
}

#[test]
fn an_image_larger_than_the_part_is_refused() {
    use crate::core::props::Media;
    let image = Media::new("flash", alloc::vec![0u8; (SIZE + 1) as usize]);
    let e = SpiNor::new(
        &Props::new()
            .with("size", Value::Size(SIZE))
            .with("image", Value::Media(image)),
    )
    .expect_err("it does not fit")
    .to_string();
    assert!(e.contains("does not fit") || e.contains("flash is"), "{e}");
}

#[test]
fn a_bound_image_is_the_initial_contents_and_the_rest_stays_erased() {
    use crate::core::props::Media;
    let image = Media::new("flash", alloc::vec![0xa5u8; 8]);
    let part = part_with(
        Props::new()
            .with("size", Value::Size(SIZE))
            .with("image", Value::Media(image)),
    );
    assert_eq!(read(&part, 0, 8), [0xa5; 8]);
    assert_eq!(read(&part, 8, 1), [0xff]);
}

// ---------------------------------------------------------------------------
// the medium
// ---------------------------------------------------------------------------
//
// As `flash.cfi`'s: the contents come out of a medium the host installed,
// `Device::flush` puts back what the guest programmed, and a file that cannot
// take it says so.

/// A part whose media slot has `medium` installed under it.
fn backed(medium: Arc<dyn Medium>, size: u64) -> Result<SpiNor> {
    use crate::core::hosts::HostObjects;
    use crate::core::props::Media;

    let hosts = Arc::new(HostObjects::new());
    medium::install(&hosts, "firmware", medium).expect("nothing else claimed the slot");
    SpiNor::new(
        &Props::new()
            .with("size", Value::Size(size))
            .with("image", Value::Media(Media::new("firmware", Vec::new())))
            .with_hosts(hosts),
    )
}

#[test]
fn the_contents_come_out_of_a_bound_medium_and_flush_puts_them_back() {
    let store = Arc::new(RamStore::new(SIZE));
    store.fill(0, SIZE, 0xff).expect("erased");
    store.write_at(0, b"image").expect("inside");
    let medium: Arc<dyn Medium> = store.clone();
    let part = backed(Arc::clone(&medium), SIZE).expect("a part the size of its medium");
    assert_eq!(read(&part, 0, 5), b"image");

    // Nothing programmed: a flush writes nothing, so a read-only file that
    // is only ever read is never an error.
    Device::flush(&part).expect("a clean part flushes to nothing");
    let mut back = [0u8; 5];

    // A program and an erase, as a guest makes them, reach the medium at
    // the flush and not before.
    program(&part, 0x1000, &[0x12, 0x34]);
    erase(&part, CMD_SECTOR_ERASE, 0);
    medium.read_at(0, &mut back).expect("inside");
    assert_eq!(&back, b"image", "not yet");
    Device::flush(&part).expect("the medium takes it");
    medium.read_at(0, &mut back).expect("inside");
    assert_eq!(back, [0xff; 5], "the erase");
    medium.read_at(0x1000, &mut back[..2]).expect("inside");
    assert_eq!(back[..2], [0x12, 0x34], "the program");
}

#[test]
fn a_medium_that_is_not_the_parts_size_is_refused_at_construction() {
    let store: Arc<dyn Medium> = Arc::new(RamStore::new(SIZE / 2));
    let e = backed(store, SIZE)
        .expect_err("half a part cannot receive a whole one")
        .to_string();
    assert!(e.contains("same size"), "{e}");
}

#[test]
fn a_captured_snapshot_round_trips_beside_a_medium() {
    // A `RamStore` medium's policy is capture: the contents are in the chunk.
    let store = Arc::new(RamStore::new(SIZE));
    store.fill(0, SIZE, 0xff).expect("erased");
    let saved = backed(store, SIZE).expect("a part");
    program(&saved, 0, &[0xa5]);
    let restored = new_part();
    let mut shape = MachineShape::new();
    shape.add_device("flash", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("flash", CLASS_NAME, STATE_VERSION).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(restored.contents(), saved.contents());
}

// ---------------------------------------------------------------------------
// the Micron N25Q
// ---------------------------------------------------------------------------

/// The STM32F469I-DISCO's part: Micron, `BAh`, 128 Mbit — at test size.
fn n25q() -> SpiNor {
    part_with(
        Props::new()
            .with("size", Value::Size(SIZE))
            .with("manufacturer", Value::Uint(0x20))
            .with("type", Value::Uint(0xba)),
    )
}

/// A fast read of `len` bytes at `addr` with `dummy` dummy bytes, the first
/// being `first` (the one carrying the XIP confirmation bit).
fn fast_read(
    part: &SpiNor,
    cmd: u8,
    lines: u8,
    addr: u32,
    first: u8,
    dummy: usize,
    len: usize,
) -> Vec<u8> {
    let mut req = alloc::vec![cmd, (addr >> 16) as u8, (addr >> 8) as u8, addr as u8];
    req.push(first);
    req.extend(core::iter::repeat_n(0xffu8, dummy - 1));
    req.extend(core::iter::repeat_n(0u8, len));
    frame_on(part, lines, &req)[4 + dummy..].to_vec()
}

/// A write-register frame after `06h`.
fn write_register(part: &SpiNor, cmd: u8, bytes: &[u8]) {
    write_enable(part);
    let mut req = alloc::vec![cmd];
    req.extend_from_slice(bytes);
    frame(part, &req);
}

#[test]
fn micron_s_manufacturer_id_picks_the_n25q_and_family_overrides_it() {
    assert_eq!(n25q().shared.family, Family::N25q);
    let forced = part_with(
        Props::new()
            .with("size", Value::Size(SIZE))
            .with("manufacturer", Value::Uint(0x20))
            .with("family", Value::Str("w25q".into())),
    );
    assert_eq!(forced.shared.family, Family::W25q);
    let e = SpiNor::new(
        &Props::new()
            .with("size", Value::Size(SIZE))
            .with("family", Value::Str("mx25".into())),
    )
    .expect_err("an unknown family");
    assert!(e.to_string().contains("n25q"), "{e}");
}

#[test]
fn an_n25q_takes_quad_io_reads_with_no_quad_enable_bit_and_ten_dummy_clocks() {
    let part = n25q();
    program(&part, 0x1230, b"quad io!");
    assert_eq!(
        status(&part, CMD_READ_STATUS2),
        IDLE_BYTE,
        "no second register"
    );
    // `EBh`: ten dummy clocks on four lines are five bytes.
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_QUAD_IO, 4, 0x1230, 0xff, 5, 8),
        b"quad io!"
    );
    // `6Bh`: eight on four lines, four bytes; `3Bh` and `BBh` eight on two,
    // two; `0Bh` eight on one, one.
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_QUAD_OUT, 4, 0x1230, 0xff, 4, 4),
        b"quad"
    );
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_DUAL_OUT, 2, 0x1230, 0xff, 2, 4),
        b"quad"
    );
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_DUAL_IO, 2, 0x1230, 0xff, 2, 4),
        b"quad"
    );
    assert_eq!(
        fast_read(&part, CMD_FAST_READ, 1, 0x1230, 0xff, 1, 4),
        b"quad"
    );
}

#[test]
fn the_quad_and_dual_programs_need_only_write_enable() {
    let part = n25q();
    for (cmd, addr) in [
        (CMD_QUAD_PAGE_PROGRAM, 0x100u32),
        (CMD_EXT_QUAD_INPUT_PROGRAM, 0x200),
        (CMD_DUAL_INPUT_PROGRAM, 0x300),
        (CMD_EXT_DUAL_INPUT_PROGRAM, 0x400),
    ] {
        write_enable(&part);
        frame(&part, &[cmd, 0, (addr >> 8) as u8, 0, 0x5a]);
        assert_eq!(read(&part, addr, 1), [0x5a], "{cmd:02x}h");
    }
}

#[test]
fn the_volatile_configuration_register_sets_the_dummy_count() {
    let part = n25q();
    program(&part, 0x40, b"vcr");
    assert_eq!(
        frame(&part, &[CMD_READ_VCR, 0, 0])[1..],
        [0xfb, 0xfb],
        "repeats"
    );
    // A write needs WRITE ENABLE.
    frame(&part, &[CMD_WRITE_VCR, 0x6b]);
    assert_eq!(part.configuration().0, 0xfb);
    // Six clocks: `EBh`'s are three bytes, which is the one quad alternate
    // byte and four dummy cycles a memory-mapped driver programs.
    write_register(&part, CMD_WRITE_VCR, &[0x6f]);
    assert_eq!(part.configuration().0, 0x6b, "bit 2 is a fixed zero");
    assert_eq!(part.status(1) & SR1_WEL, 0, "the latch clears");
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_QUAD_IO, 4, 0x40, 0xff, 3, 3),
        b"vcr"
    );
    assert_eq!(
        fast_read(&part, CMD_FAST_READ, 1, 0x40, 0xff, 1, 3),
        b"vcr",
        "6 clocks, 1 byte"
    );
}

#[test]
fn xip_starts_on_a_zero_confirmation_bit_and_ends_on_a_one() {
    let part = n25q();
    program(&part, 0x80, b"xip");
    // A zero confirmation bit with XIP disabled changes nothing.
    fast_read(&part, CMD_FAST_READ_QUAD_IO, 4, 0x80, 0x00, 5, 1);
    assert_eq!(read(&part, 0x80, 3), b"xip", "03h is still an instruction");
    // VCR bit 3 clear enables it; DQ0 of the first quad dummy clock is bit 4.
    write_register(&part, CMD_WRITE_VCR, &[0xf3]);
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_QUAD_IO, 4, 0x80, 0xef, 5, 3),
        b"xip"
    );
    assert_eq!(part.shared.state.lock().xip, CMD_FAST_READ_QUAD_IO);
    // Now a frame is an address, dummies, data: no opcode.
    let mut req = alloc::vec![0x00, 0x00, 0x81, 0x00, 0xff, 0xff, 0xff, 0xff, 0, 0];
    assert_eq!(&frame_on(&part, 4, &req)[8..], b"ip");
    // A one there ends it, and VCR bit 3 sets again.
    req[3] = 0x10;
    assert_eq!(&frame_on(&part, 4, &req)[8..], b"ip", "the last XIP read");
    assert_eq!(part.shared.state.lock().xip, 0);
    assert_eq!(part.configuration().0 & VCR_XIP, VCR_XIP);
    assert_eq!(read(&part, 0x80, 3), b"xip");
}

#[test]
fn the_enhanced_register_s_quad_protocol_changes_widths_and_defaults() {
    let part = n25q();
    program(&part, 0x10, b"proto");
    assert_eq!(frame(&part, &[CMD_READ_EVCR, 0])[1], 0xdf);
    write_register(&part, CMD_WRITE_EVCR, &[0x5f]);
    // `0Bh` is now four lines and ten clocks: five bytes.
    assert_eq!(
        fast_read(&part, CMD_FAST_READ, 4, 0x10, 0xff, 5, 5),
        b"proto"
    );
    // The dual commands are not quad-protocol commands, nor is `03h`.
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_DUAL_OUT, 2, 0x10, 0xff, 2, 2),
        [0xff; 2]
    );
    assert_eq!(read(&part, 0x10, 2), [0xff; 2]);
    // RESET MEMORY returns it to extended SPI.
    frame(&part, &[CMD_ENABLE_RESET]);
    frame(&part, &[CMD_RESET]);
    assert_eq!(read(&part, 0x10, 5), b"proto");
}

#[test]
fn the_nonvolatile_register_is_what_a_reset_loads_and_its_lock_holds() {
    let part = n25q();
    assert_eq!(
        frame(&part, &[CMD_READ_NVCR, 0, 0, 0])[1..],
        [0xff, 0xff, 0]
    );
    // Six dummy clocks and XIP on Quad I/O Fast Read from power-on, least
    // significant byte first.
    write_register(&part, CMD_WRITE_NVCR, &[0xff, 0x69]);
    assert_eq!(
        part.configuration(),
        (0xfb, 0xdf, 0x69ff),
        "not until a reset"
    );
    Device::reset(&part, ResetKind::Cold);
    assert_eq!(part.configuration().2, 0x69ff, "nonvolatile");
    assert_eq!(
        part.configuration().0,
        0x63,
        "six clocks, XIP enabled, sequential"
    );
    assert_eq!(part.shared.state.lock().xip, CMD_FAST_READ_QUAD_IO);
    // Out of XIP (a one in the first of three dummy bytes) to send commands.
    frame_on(&part, 4, &[0, 0, 0, 0x10, 0xff, 0xff, 0]);
    assert_eq!(part.shared.state.lock().xip, 0);
    // Clearing bit 0 locks it.
    write_register(&part, CMD_WRITE_NVCR, &[0xfe, 0xff]);
    write_register(&part, CMD_WRITE_NVCR, &[0xff, 0xff]);
    assert_eq!(part.configuration().2, 0xfffe);
}

#[test]
fn an_n25q_status_write_is_one_byte_and_protects_in_64k_sectors() {
    let part = n25q();
    // `BP0` and a second byte the part does not take.
    write_register(&part, CMD_WRITE_STATUS1, &[0x04, 0x02]);
    assert_eq!(part.status(1), 0x04);
    assert_eq!(part.status(2), 0, "no QE to set");
    // The upper 64 KiB of a 1 MiB part is protected.
    program(&part, SIZE as u32 - 0x100, b"no");
    assert_eq!(read(&part, SIZE as u32 - 0x100, 2), [0xff; 2]);
    assert_eq!(
        status(&part, CMD_READ_FLAG_STATUS),
        0x80 | 0x10 | 0x02,
        "refused"
    );
    program(&part, SIZE as u32 - 0x10100, b"ok");
    assert_eq!(read(&part, SIZE as u32 - 0x10100, 2), *b"ok");
    // `50h` clears the flags and is not a write enable here.
    frame(&part, &[CMD_CLEAR_FLAG_STATUS]);
    assert_eq!(status(&part, CMD_READ_FLAG_STATUS), 0x80);
    assert_eq!(part.status(1) & SR1_WEL, 0);
    // `BP3` with `TB`: 128 sectors from the bottom, all of a 1 MiB part.
    write_register(&part, CMD_WRITE_STATUS1, &[0x60]);
    erase(&part, CMD_SECTOR_ERASE, 0);
    assert_eq!(read(&part, SIZE as u32 - 0x10100, 2), *b"ok");
}

#[test]
fn read_wrap_keeps_a_read_inside_its_aligned_bytes() {
    let part = n25q();
    let data: Vec<u8> = (0..32u8).collect();
    program(&part, 0, &data);
    write_register(&part, CMD_WRITE_VCR, &[0xf8]); // 16-byte wrap
    let got = fast_read(&part, CMD_FAST_READ, 1, 14, 0xff, 1, 4);
    assert_eq!(got, [14, 15, 0, 1]);
}

#[test]
fn an_n25q_mid_xip_round_trips_through_a_snapshot() {
    let part = n25q();
    program(&part, 0, b"snap");
    write_register(&part, CMD_WRITE_VCR, &[0x63]);
    write_register(&part, CMD_WRITE_EVCR, &[0xd7]);
    fast_read(&part, CMD_FAST_READ_QUAD_IO, 4, 0, 0x00, 3, 1);
    let bytes = snapshot(&part);
    let other = n25q();
    restore(&other, &bytes);
    assert_eq!(snapshot(&other), bytes);
    let req = [0u8, 0, 1, 0xef, 0xff, 0xff, 0, 0];
    assert_eq!(frame_on(&other, 4, &req), frame_on(&part, 4, &req));
}

#[test]
fn a_winbond_part_still_gates_quad_on_qe() {
    let part = programmable_quad_part();
    program(&part, 0, b"w");
    assert_eq!(
        fast_read(&part, CMD_FAST_READ_QUAD_IO, 4, 0, 0xff, 3, 1),
        [0xff]
    );
    assert_eq!(
        frame(&part, &[CMD_READ_VCR, 0])[1],
        IDLE_BYTE,
        "no such register"
    );
}
