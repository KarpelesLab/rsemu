use super::*;
use crate::core::props::Media;
use crate::dev::apple1::monitor::RSMON;
use alloc::string::ToString;

#[test]
fn the_shipped_monitor_fills_the_socket_and_boots_to_itself() {
    let rom = MonitorRom::from_image(RSMON).expect("256 bytes exactly");
    assert_eq!(rom.bytes().len(), ROM_SIZE as usize);
    assert_eq!(rom.reset_vector(), 0xff00);
    assert_eq!(rom.region("").expect("mapped").len(), ROM_SIZE);
    assert!(rom.region("monitor").is_some());
    assert!(rom.region("basic").is_none());
}

#[test]
fn a_short_image_is_padded_with_unprogrammed_cells() {
    let rom = MonitorRom::from_image(&[0xea, 0x4c]).expect("short but legal");
    assert_eq!(rom.bytes()[..2], [0xea, 0x4c]);
    assert_eq!(rom.bytes()[2], ERASED);
    assert_eq!(rom.reset_vector(), 0xffff, "and it would not boot");
}

#[test]
fn an_image_that_does_not_fit_the_socket_says_so() {
    let e = MonitorRom::from_image(&[])
        .expect_err("nothing to program")
        .to_string();
    assert!(e.contains("256") && e.contains("0"), "{e}");
    let e = MonitorRom::from_image(&[0u8; 257])
        .expect_err("one byte too many")
        .to_string();
    assert!(e.contains("257"), "{e}");
}

#[test]
fn the_media_slot_carries_the_image() {
    let props = Props::new().with("rom", Media::new("rom", RSMON.to_vec()));
    let device = (ROM_CLASS.construct)(&props).expect("a bound slot");
    assert_eq!(device.class().name, CLASS_NAME);

    // "missing required property" on its own does not tell the reader that
    // a *slot* is what is wanted.
    let e = (ROM_CLASS.construct)(&Props::new())
        .expect_err("no image")
        .to_string();
    assert!(e.contains("rom") && e.contains("media"), "{e}");
}
