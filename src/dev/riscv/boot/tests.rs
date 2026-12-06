use super::*;

/// The cycle `virtio.mmio` was found to have, in the shape this file had
/// it.
///
/// A cycle is invisible to `Drop` — nothing runs, which is the defect —
/// but it is exactly visible as a `Weak` that still upgrades after the
/// last strong handle is gone. Both halves have to be present for the
/// loop to close, so the fixture builds both: the ROM's window in the
/// space's map, as `machines/riscv-virt.machine` maps `boot` at `0x1000`,
/// and the space in the ROM's contents, as `bind` puts it there.
#[test]
fn the_rom_does_not_keep_the_space_it_describes_alive() {
    let rom = BootRom::new(&Props::new()).expect("a boot ROM with every default");
    let space = Arc::new(AddressSpace::new("mem", 64));
    space
        .topology()
        .map(rom.region("").expect("the ROM window"), 0x1000)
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
