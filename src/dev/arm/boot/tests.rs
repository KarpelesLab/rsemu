use super::*;

/// The stub, as words, so a test can read it the way the core will.
fn words(rom: &BootRom) -> Vec<u32> {
    rom.stub()
        .chunks(4)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect()
}

fn rom(entry: u64) -> BootRom {
    let props = Props::new().with("entry", crate::core::props::Value::Addr(entry));
    BootRom::new(&props).expect("a boot ROM with a default everything else")
}

#[test]
fn the_stub_encodes_the_instructions_the_manual_says() {
    // Independently known encodings, so the assembler is checked against
    // DDI 0487 rather than against itself.
    assert_eq!(asm::movz(1, 0), 0xd280_0001, "mov x1, #0");
    assert_eq!(asm::movz(3, 0), 0xd280_0003, "mov x3, #0");
    assert_eq!(asm::br(4), 0xd61f_0080, "br x4");
    // `adr x0, .+4` sets imm21 = 4: the low two bits are zero and the
    // nineteen above them are 1, so bit 5 is the only one set.
    assert_eq!(asm::adr(0, 4), 0x1000_0020);
    // `ldr x4, .+8` counts words: imm19 = 2, at bit 5.
    assert_eq!(asm::ldr_literal(4, 8), 0x5800_0044);
}

#[test]
fn the_stub_points_x0_at_the_tree_and_x4_at_the_entry() {
    let rom = rom(0x4020_0000);
    let w = words(&rom);
    assert_eq!(w[0], asm::adr(0, DTB_OFFSET as i32), "adr x0, .+0x40");
    assert_eq!(w[1], asm::movz(1, 0));
    assert_eq!(w[2], asm::movz(2, 0));
    assert_eq!(w[3], asm::movz(3, 0));
    // The literal load is relative to *its own* address, not to the base.
    assert_eq!(w[4], asm::ldr_literal(4, (ENTRY_OFFSET - 0x10) as i32));
    assert_eq!(w[5], asm::br(4));
    // And the literal is where the load points.
    let at = ENTRY_OFFSET as usize;
    let bytes = rom.stub();
    assert_eq!(
        u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap()),
        0x4020_0000
    );
}

/// A two-processor ROM with its release table a page into DRAM.
fn smp_rom() -> BootRom {
    use crate::core::props::Value;
    let props = Props::new()
        .with("entry", Value::Addr(0x4020_0000))
        .with("cpus", 2u64)
        .with("secondary", "spin-table")
        .with("release-addr", Value::Addr(0x4000_1000));
    BootRom::new(&props).expect("a two-processor boot ROM")
}

#[test]
fn a_one_processor_rom_is_the_stub_it_always_was() {
    // The regression that matters: `machines/arm64-virt.machine` boots a
    // distribution kernel, and a second core must not change one byte of
    // the ROM it resets into.
    let rom = rom(0x4020_0000);
    assert_eq!(rom.stub().len(), ENTRY_OFFSET as usize + 8);
    assert_eq!(words(&rom).len(), (ENTRY_OFFSET / 4) as usize + 2);
    assert_eq!(words(&rom)[0], asm::adr(0, DTB_OFFSET as i32));
}

#[test]
fn the_smp_encodings_are_the_ones_the_manual_gives() {
    // Independently known encodings again, so the four instructions the
    // parking loop needs are checked against DDI 0487 rather than against
    // the functions that produced them.
    assert_eq!(asm::mrs_mpidr(0), 0xd538_00a0, "mrs x0, mpidr_el1");
    let (n, immr, imms) = asm::mask_low_bits(8);
    assert_eq!(
        asm::and_imm(0, 0, n, immr, imms),
        0x9240_1c00,
        "and x0, x0, #0xff"
    );
    assert_eq!(
        asm::add_lsl(0, 0, 1, 3),
        0x8b01_0c00,
        "add x0, x0, x1, lsl #3"
    );
    assert_eq!(asm::ldr_base(0, 1), 0xf940_0020, "ldr x0, [x1]");
    assert_eq!(asm::cbnz(0, 2), 0xb500_0040, "cbnz x0, .+8");
    assert_eq!(asm::cbz(0, 2), 0xb400_0040, "cbz x0, .+8");
    assert_eq!(asm::movk(0, 0, 48), 0xf2e0_0000, "movk x0, #0, lsl #48");
    assert_eq!(asm::wfe(), 0xd503_205f);
}

#[test]
fn a_two_processor_reset_vector_sends_everything_but_affinity_zero_to_the_loop() {
    let rom = smp_rom();
    let w = words(&rom);
    assert_eq!(w[0], asm::mrs_mpidr(9));
    let (n, immr, imms) = asm::mask_low_bits(8);
    assert_eq!(w[1], asm::and_imm(9, 9, n, immr, imms), "Aff0");
    // The branch is taken to `SECONDARY_OFFSET`, counted from the branch.
    assert_eq!(w[2], asm::cbnz(9, (SECONDARY_OFFSET / 4) as i32 - 2));
    // And the primary path is the same six instructions, three words
    // further on, with both PC-relative operands moved with them.
    assert_eq!(w[3], asm::adr(0, (DTB_OFFSET - 0x0c) as i32));
    assert_eq!(w[7], asm::ldr_literal(4, (ENTRY_OFFSET - 0x1c) as i32));
    assert_eq!(w[8], asm::br(4));
    let bytes = rom.stub();
    let at = ENTRY_OFFSET as usize;
    assert_eq!(
        u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap()),
        0x4020_0000,
        "the entry literal is still where the load points"
    );
}

#[test]
fn the_parking_loop_waits_on_this_processors_word_of_the_release_table() {
    let rom = smp_rom();
    let loop_words = rom.parking_loop();
    // The address is built a halfword at a time, low first.
    assert_eq!(loop_words[0], asm::movz(10, 0x1000));
    assert_eq!(loop_words[1], asm::movk(10, 0x4000, 16));
    assert_eq!(loop_words[2], asm::movk(10, 0, 32));
    assert_eq!(loop_words[3], asm::movk(10, 0, 48));
    // Eight bytes an entry: the index in `x9` shifts left by three.
    assert_eq!(loop_words[4], asm::add_lsl(10, 10, 9, 3));
    assert_eq!(loop_words[5], asm::wfe());
    assert_eq!(loop_words[6], asm::ldr_base(11, 10));
    // Back two instructions, to the `wfe`.
    assert_eq!(loop_words[7], asm::cbz(11, -2));
    assert_eq!(*loop_words.last().unwrap(), asm::br(11));
    // It fits in the reset vector's own slot, which is the only place it
    // can be: every other slot is an exception vector.
    assert!(SECONDARY_OFFSET + loop_words.len() as u64 * 4 <= VECTOR_STRIDE);
    // And it is where the reset vector branches to.
    let bytes = rom.stub();
    let at = SECONDARY_OFFSET as usize;
    assert_eq!(
        u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap()),
        loop_words[0]
    );
}

#[test]
fn a_psci_board_parks_its_secondaries_on_the_table_the_tree_does_not_mention() {
    // The two questions are separate and getting them confused is a live
    // defect: `secondary = "psci"` publishes no `cpu-release-addr`, but the
    // processors still have to wait *somewhere*, and a parking loop given
    // address zero would load the ROM's own first instruction word and
    // branch to it.
    use crate::core::props::Value;
    let props = Props::new()
        .with("cpus", 2u64)
        .with("release-addr", Value::Addr(0x4000_1000));
    let rom = BootRom::new(&props).expect("a two-processor PSCI board");
    assert_eq!(rom.config.cpus.enable_method, "psci");
    assert_eq!(rom.config.cpus.release_addr, None, "not in the tree");
    assert_eq!(rom.config.cpus.parked_at, Some(0x4000_1000), "but real");
    assert_eq!(rom.parking_loop()[0], asm::movz(10, 0x1000));
    // And a board with one processor reserves nothing, because there is
    // nothing waiting on it.
    let props = Props::new().with("release-addr", Value::Addr(0x4000_1000));
    let one = BootRom::new(&props).expect("one processor");
    assert_eq!(one.config.cpus.parked_at, None);
}

#[test]
fn a_multiprocessor_rom_without_a_release_table_is_refused() {
    // Two processors resetting to the same address and nowhere to park one
    // of them is a board that enters the kernel twice.
    let props = Props::new().with("cpus", 2u64);
    let e = BootRom::new(&props)
        .expect_err("no release table")
        .to_string();
    assert!(e.contains("release-addr"), "{e}");
    // And a table a 64-bit store cannot land on squarely.
    let props = Props::new()
        .with("cpus", 2u64)
        .with("release-addr", crate::core::props::Value::Addr(0x4000_1004));
    assert!(BootRom::new(&props).is_err(), "misaligned");
}

#[test]
fn the_tree_lands_eight_byte_aligned() {
    // The specification asks for it, and a reader that copies the blob
    // with 64-bit loads needs it. Read through a binding so that this is
    // a check of the constants rather than of a literal the compiler has
    // already folded.
    let (dtb, entry) = (DTB_OFFSET, ENTRY_OFFSET);
    assert!(dtb.is_multiple_of(8));
    assert!(entry.is_multiple_of(8));
    assert!(entry + 8 <= dtb, "the literal fits before the tree");
}

#[test]
fn the_unused_vector_slots_hold_a_handler_that_stops_the_machine() {
    // `VBAR_EL1` resets to zero and zero is this ROM, so the sixteen slots
    // are the guest's exception vectors until it installs its own. A ROM
    // that left them as zeros turns the first unhandled exception into a
    // spin with the syndrome overwritten -- see `BootRom::catch`.
    let rom = rom(0x4020_0000);
    let catch = rom.catch();
    assert_eq!(catch.len(), 4, "movz, movk, smc, b .");
    assert_eq!(catch[2], asm::smc(0));
    assert_eq!(catch[3], asm::b(0), "and then it stops rather than falls");
    // With no firmware to call there is nothing to do but stop moving.
    let props = Props::new()
        .with("psci", "none")
        .with("entry", crate::core::props::Value::Addr(0x4020_0000));
    let quiet = BootRom::new(&props).expect("a board with no PSCI");
    assert_eq!(quiet.catch(), alloc::vec![asm::b(0)]);
}

#[test]
fn the_vector_table_is_sixteen_slots_and_the_tree_starts_after_it() {
    // DDI 0487 D1.10.2: sixteen vectors, 128 bytes apart, 2 KiB in all.
    assert_eq!(VECTORS * VECTOR_STRIDE, DTB_OFFSET);
    assert_eq!(VECTOR_STRIDE, 0x80);
}

#[test]
fn a_rom_with_no_room_for_a_tree_is_refused_at_construction() {
    let props = Props::new().with("size", crate::core::props::Value::Size(0x40));
    let e = BootRom::new(&props).expect_err("too small").to_string();
    assert!(e.contains("device tree"), "{e}");
}

#[test]
fn a_ramdisk_with_no_address_is_refused_rather_than_described_wrongly() {
    let bytes: alloc::sync::Arc<[u8]> = alloc::vec![0u8; 16].into();
    let props = Props::new().with("initrd", crate::core::props::Media::new("initrd", bytes));
    let e = BootRom::new(&props).expect_err("no address").to_string();
    assert!(e.contains("initrd-addr"), "{e}");
}

#[test]
fn a_board_with_no_machine_describes_one_with_no_memory() {
    // A `BootRom` built outside a build has an empty publication table and
    // no space, and must say so rather than panicking.
    let rom = rom(0x4020_0000);
    let e = rom.regenerate().expect_err("no space").to_string();
    assert!(e.contains("address space"), "{e}");
    assert!(rom.device_tree().is_empty());
}

/// The cycle `virtio.mmio` was found to have, in the shape this file had
/// it.
///
/// A cycle is invisible to `Drop` — nothing runs, which is the defect —
/// but it is exactly visible as a `Weak` that still upgrades after the
/// last strong handle is gone. Both halves have to be present for the
/// loop to close, so the fixture builds both: the ROM's window in the
/// space's map, as `machines/arm64-virt.machine` maps `boot` at zero, and
/// the space in the ROM's contents, as `bind` puts it there.
#[test]
fn the_rom_does_not_keep_the_space_it_describes_alive() {
    let rom = rom(0x4020_0000);
    let space = Arc::new(AddressSpace::new("mem", 64));
    space
        .topology()
        .map(rom.region("").expect("the ROM window"), 0)
        .expect("a fresh space");
    rom.rom.contents.lock().space = Some(Arc::downgrade(&space));

    let watch = Arc::downgrade(&space);
    drop(space);
    assert!(
        watch.upgrade().is_none(),
        "the address space outlived its last owner: the boot ROM holds it strongly"
    );
    // And the ROM is still a ROM: a space that has gone means no tree
    // rather than a panic.
    let e = rom.regenerate().expect_err("the space is gone").to_string();
    assert!(e.contains("address space"), "{e}");
}
