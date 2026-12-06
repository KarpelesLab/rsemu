use super::*;

use alloc::vec;
use alloc::vec::Vec;

use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::disc::{iso_image, mode1_image};

fn disc(bytes: Vec<u8>) -> Arc<dyn Medium> {
    super::store(&bytes)
}

fn snapshot(d: &CdRom) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("cd0", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("cd0", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn an_empty_tray_is_not_an_error_and_has_no_disc() {
    let drive = CdRom::holding(None).expect("an empty tray realizes");
    let port = drive.port();
    assert!(!port.has_disc());
    assert_eq!(port.sectors(), 0);
    assert_eq!(port.layout(), None);
    assert_eq!(port.toc(), None);
    let mut buf = [0u8; USER_BYTES as usize];
    assert!(port.read(0, &mut buf).is_err());
}

#[test]
fn an_iso_image_is_user_data_and_a_frame_image_is_frames() {
    let iso = CdRom::holding(Some(disc(iso_image(4)))).expect("an ISO realizes");
    assert_eq!(iso.port().layout(), Some(Layout::UserData));
    assert_eq!(iso.port().sectors(), 4);

    let raw = CdRom::holding(Some(disc(mode1_image(4)))).expect("frames realize");
    assert_eq!(raw.port().layout(), Some(Layout::Frames));
    assert_eq!(raw.port().sectors(), 4);
}

/// The two layouts of the same disc hand the guest the same bytes, which
/// is the whole point of lifting the user data out of a frame.
#[test]
fn the_same_disc_reads_the_same_either_way() {
    let iso = CdRom::holding(Some(disc(iso_image(6)))).expect("an ISO realizes");
    let raw = CdRom::holding(Some(disc(mode1_image(6)))).expect("frames realize");
    for lba in 0..6 {
        let mut a = [0u8; USER_BYTES as usize];
        let mut b = [0u8; USER_BYTES as usize];
        iso.port().read(lba, &mut a).expect("the ISO reads");
        raw.port().read(lba, &mut b).expect("the frames read");
        assert_eq!(a, b, "block {lba}");
        // And it is the content the fixture put there, checked against
        // the rule rather than against the other image.
        for (i, byte) in a.iter().enumerate() {
            assert_eq!(*byte, (lba as u8).wrapping_add(i as u8));
        }
    }
}

#[test]
fn a_disc_that_is_not_whole_sectors_is_refused() {
    assert!(CdRom::holding(Some(disc(vec![0u8; 2047]))).is_err());
    assert!(CdRom::holding(Some(disc(vec![0u8; 0]))).is_err());
    let mut short = mode1_image(2);
    short.truncate(short.len() - 1);
    assert!(CdRom::holding(Some(disc(short))).is_err());
}

#[test]
fn the_table_of_contents_is_one_data_track() {
    let drive = CdRom::holding(Some(disc(iso_image(10)))).expect("an ISO realizes");
    let toc = drive.port().toc().expect("a disc has one");
    assert_eq!(toc, Toc::one_data_track(10));
}

#[test]
fn reading_past_the_last_block_is_refused() {
    let drive = CdRom::holding(Some(disc(iso_image(3)))).expect("an ISO realizes");
    let mut buf = [0u8; USER_BYTES as usize];
    assert!(drive.port().read(2, &mut buf).is_ok());
    assert!(drive.port().read(3, &mut buf).is_err());
}

#[test]
fn the_head_position_survives_a_save_and_a_load() {
    let drive = CdRom::holding(Some(disc(iso_image(8)))).expect("an ISO realizes");
    let mut buf = [0u8; USER_BYTES as usize];
    drive.port().read(5, &mut buf).expect("it reads");
    assert_eq!(drive.port().at(), 5);

    let bytes = snapshot(&drive);
    let fresh = CdRom::holding(Some(disc(iso_image(8)))).expect("an ISO realizes");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cd0", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&fresh, &mut chunk.reader()).unwrap();
    assert_eq!(fresh.port().at(), 5);
    assert_eq!(snapshot(&fresh), bytes);
}

#[test]
fn a_head_past_the_disc_is_refused_on_load() {
    let far = CdRom::holding(Some(disc(iso_image(128)))).expect("an ISO realizes");
    let mut buf = [0u8; USER_BYTES as usize];
    far.port().read(99, &mut buf).expect("it reads");
    let bytes = snapshot(&far);

    let small = CdRom::holding(Some(disc(iso_image(4)))).expect("an ISO realizes");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cd0", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&small, &mut chunk.reader()).is_err());
}

#[test]
fn a_reset_puts_the_head_back_and_leaves_the_disc_in() {
    let drive = CdRom::holding(Some(disc(iso_image(8)))).expect("an ISO realizes");
    let mut buf = [0u8; USER_BYTES as usize];
    drive.port().read(6, &mut buf).expect("it reads");
    drive.reset(ResetKind::Cold);
    assert_eq!(drive.port().at(), 0);
    assert!(drive.port().has_disc());
}

#[test]
fn a_disc_goes_in_and_comes_out_through_the_seam() {
    let drive = CdRom::holding(None).expect("an empty tray realizes");
    let door = drive.media();

    let bays = door.bays();
    assert_eq!(bays.len(), 1);
    assert_eq!(bays[0].name, "tray");
    assert!(bays[0].medium.is_none(), "an empty tray reads empty");

    door.insert("tray", disc(iso_image(8)), false)
        .expect("an ISO goes in");
    let held = door.bays()[0].medium.clone().expect("a disc is in it");
    assert_eq!(held.capacity, 8 * USER_BYTES);
    assert!(held.write_protected, "a CD has no write path");
    assert!(drive.port().has_disc());
    let mut buf = [0u8; USER_BYTES as usize];
    drive.port().read(5, &mut buf).expect("it reads");

    door.eject("tray").expect("it comes out");
    assert!(door.bays()[0].medium.is_none());
    assert!(!drive.port().has_disc());
    assert_eq!(drive.port().sectors(), 0);
    // The interface's own "no disc" answer, unchanged.
    let e = drive.port().read(0, &mut buf).expect_err("nothing to read");
    assert!(alloc::format!("{e}").contains("no disc in the tray"), "{e}");

    let e = door
        .insert("df0", disc(iso_image(4)), false)
        .expect_err("one tray");
    assert!(alloc::format!("{e}").contains("tray"), "{e}");
}

#[test]
fn a_swap_puts_the_head_back_at_the_start_of_the_new_disc() {
    // The head is the only thing about this mechanism that moves, and the
    // block it was last on is not a block of the disc that is in it now.
    let drive = CdRom::holding(Some(disc(iso_image(64)))).expect("an ISO realizes");
    let mut buf = [0u8; USER_BYTES as usize];
    drive.port().read(40, &mut buf).expect("it reads");
    assert_eq!(drive.port().at(), 40);

    drive
        .media()
        .insert("tray", disc(iso_image(8)), false)
        .expect("a smaller disc");
    assert_eq!(drive.port().at(), 0);
    assert_eq!(drive.port().sectors(), 8);
    assert!(
        drive.port().read(40, &mut buf).is_err(),
        "and block 40 is off the end of what is in it now"
    );
}

#[test]
fn a_medium_that_is_not_a_whole_disc_leaves_the_tray_as_it_was() {
    let drive = CdRom::holding(Some(disc(iso_image(8)))).expect("an ISO realizes");
    let e = drive
        .media()
        .insert("tray", super::store(&[0u8; 100]), false)
        .expect_err("100 bytes is no disc");
    assert!(!alloc::format!("{e}").is_empty());
    assert_eq!(
        drive.port().sectors(),
        8,
        "a refused insert changes nothing"
    );
}

#[test]
fn a_snapshot_round_trips_with_a_disc_and_without_one() {
    for present in [true, false] {
        let saved = CdRom::holding(Some(disc(iso_image(8)))).expect("an ISO realizes");
        if !present {
            saved.media().eject("tray").expect("it comes out");
        }
        let bytes = snapshot(&saved);

        let fresh = CdRom::holding(Some(disc(iso_image(8)))).expect("an ISO realizes");
        if !present {
            fresh.media().eject("tray").expect("it comes out");
        }
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("cd0", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&fresh, &mut chunk.reader()).unwrap();
        assert_eq!(snapshot(&fresh), bytes, "present = {present}");
        assert_eq!(fresh.port().has_disc(), present);
    }
}

#[test]
fn the_drive_publishes_both_of_its_handles_and_nothing_else() {
    let drive = CdRom::holding(None).expect("an empty tray realizes");
    assert!(drive.export(ExportId::CD_DRIVE).is_some());
    assert!(drive.export(ExportId::REMOVABLE_MEDIA).is_some());
    assert!(drive.export(ExportId::CUSTOM_BUS).is_none());
}
