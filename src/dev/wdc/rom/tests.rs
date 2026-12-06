use super::*;
use crate::core::props::Media;
use crate::dev::wdc::monitor::RSMON_IMAGE;
use alloc::string::ToString;

#[test]
fn the_shipped_monitor_fills_the_socket_and_boots_to_itself() {
    let rom = ProgramRom::from_image(RSMON_IMAGE).expect("32 KiB exactly");
    assert_eq!(rom.bytes().len(), ROM_SIZE as usize);
    assert_eq!(u64::from(rom.reset_vector()), ROM_BASE);
    assert_eq!(rom.region("").expect("mapped").len(), ROM_SIZE);
    assert!(rom.region("program").is_some());
    assert!(rom.region("basic").is_none());
}

#[test]
fn a_short_image_is_padded_with_unprogrammed_cells() {
    let rom = ProgramRom::from_image(&[0xea, 0x4c]).expect("short but legal");
    assert_eq!(rom.bytes()[..2], [0xea, 0x4c]);
    assert_eq!(rom.bytes()[2], ERASED);
    assert_eq!(rom.reset_vector(), 0xffff, "and it would not boot");
}

#[test]
fn an_image_that_does_not_fit_the_socket_says_so() {
    let e = ProgramRom::from_image(&[])
        .expect_err("nothing to program")
        .to_string();
    assert!(e.contains("32768") && e.contains(" 0"), "{e}");
    let e = ProgramRom::from_image(&[0u8; 32769])
        .expect_err("one byte too many")
        .to_string();
    assert!(e.contains("32769"), "{e}");
}

#[test]
fn the_media_slot_carries_the_image() {
    let props = Props::new().with("rom", Media::new("rom", RSMON_IMAGE.to_vec()));
    let device = (ROM_CLASS.construct)(&props).expect("a bound slot");
    assert_eq!(device.class().name, CLASS_NAME);

    let e = (ROM_CLASS.construct)(&Props::new())
        .expect_err("no image")
        .to_string();
    assert!(e.contains("rom") && e.contains("media"), "{e}");
}
