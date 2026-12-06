use super::*;

use alloc::string::ToString;

const AT: &str = "test.disc";

#[test]
fn a_sync_pattern_says_frames_and_anything_else_says_user_data() {
    assert_eq!(Layout::of(&SYNC), Layout::Frames);
    assert_eq!(Layout::of(&[0u8; 12]), Layout::UserData);
    // Short of twelve bytes there is no pattern to match, whatever the
    // bytes are.
    assert_eq!(Layout::of(&SYNC[..11]), Layout::UserData);
    assert_eq!(Layout::UserData.stride(), 2048);
    assert_eq!(Layout::Frames.stride(), 2352);
}

/// 2048 and 2352 share a factor of 16, so 128 frames is also 147 logical
/// sectors: the case a modulus cannot decide and the sync pattern can.
#[test]
fn a_size_alone_cannot_tell_the_two_layouts_apart() {
    assert_eq!(FRAME_BYTES * 128, USER_BYTES * 147);
    let raw = store(&mode1_image(128));
    let disc = Disc::open(AT, raw).expect("frames open");
    assert_eq!(disc.layout(), Layout::Frames);
    assert_eq!(disc.sectors(), 128);
}

/// And a drive that only reads 2048-byte blocks must still refuse it, which
/// the modulus would have let through.
#[test]
fn a_raw_image_whose_length_divides_by_2048_is_still_refused() {
    let raw = store(&mode1_image(128));
    let text = Disc::open_user_data(AT, raw)
        .expect_err("a raw image is not a cooked one")
        .to_string();
    assert!(text.contains("2352"), "{text}");
}

#[test]
fn a_raw_image_is_refused_by_name_on_its_length_alone() {
    // No sync pattern — a rip whose first frame was lost — so only the
    // length is left to say what it is.
    let raw = store(&vec![0u8; (FRAME_BYTES * 10) as usize]);
    let text = Disc::open_user_data(AT, raw)
        .expect_err("a raw image is not a cooked one")
        .to_string();
    assert!(text.contains("2352"), "{text}");
    assert!(text.contains("2048"), "{text}");
}

#[test]
fn a_length_that_is_neither_is_refused_as_arithmetic() {
    let odd = store(&vec![0u8; 2047]);
    let text = Disc::open_user_data(AT, odd)
        .expect_err("not a whole number of blocks")
        .to_string();
    assert!(text.contains("whole number"), "{text}");
    assert!(!text.contains("2352"), "{text}");
}

#[test]
fn an_empty_image_is_refused_by_both_doors() {
    assert!(Disc::open(AT, store(&[])).is_err());
    assert!(Disc::open_user_data(AT, store(&[])).is_err());
}

/// The two layouts of the same disc hand a caller the same bytes, which is
/// the whole point of lifting the user data out of a frame.
#[test]
fn the_same_disc_reads_the_same_either_way() {
    let iso = Disc::open(AT, store(&iso_image(6))).expect("an ISO opens");
    let raw = Disc::open(AT, store(&mode1_image(6))).expect("frames open");
    assert_eq!(iso.layout(), Layout::UserData);
    assert_eq!(raw.layout(), Layout::Frames);
    for lba in 0..6 {
        let mut a = [0u8; USER_BYTES as usize];
        let mut b = [0u8; USER_BYTES as usize];
        iso.read_block(AT, lba, &mut a).expect("the ISO reads");
        raw.read_block(AT, lba, &mut b).expect("the frames read");
        assert_eq!(a, b, "block {lba}");
        // And it is what the fixture put there, checked against the rule
        // rather than against the other image.
        for (i, byte) in a.iter().enumerate() {
            assert_eq!(*byte, (lba as u8).wrapping_add(i as u8));
        }
    }
}

/// Mode 2 Form 1's sub-header pushes the user data eight bytes along.
#[test]
fn mode_2_form_1_user_data_starts_eight_bytes_later() {
    let mut image = mode1_image(1);
    image[MODE_BYTE] = MODE_2;
    image[MODE2_AT] = 0x5a;
    let disc = Disc::open(AT, store(&image)).expect("frames open");
    let mut buf = [0u8; USER_BYTES as usize];
    disc.read_block(AT, 0, &mut buf).expect("it reads");
    assert_eq!(buf[0], 0x5a);
}

/// A streamed read is addressed in user-data bytes and may start and end
/// inside a sector, which is what a packet command's byte-count limit does
/// to a multi-block transfer.
#[test]
fn a_streamed_read_crosses_sectors_in_either_layout() {
    for image in [iso_image(4), mode1_image(4)] {
        let disc = Disc::open(AT, store(&image)).expect("it opens");
        let mut got = vec![0u8; 3000];
        disc.read_user_at(USER_BYTES - 100, &mut got)
            .expect("it reads");
        for (i, byte) in got.iter().enumerate() {
            let at = USER_BYTES - 100 + i as u64;
            let lba = at / USER_BYTES;
            let within = at % USER_BYTES;
            assert_eq!(
                *byte,
                (lba as u8).wrapping_add(within as u8),
                "{:?} byte {i}",
                disc.layout()
            );
        }
    }
}

#[test]
fn a_read_past_the_disc_is_refused_rather_than_short() {
    let disc = Disc::open(AT, store(&iso_image(3))).expect("an ISO opens");
    let mut buf = [0u8; USER_BYTES as usize];
    assert!(disc.read_block(AT, 2, &mut buf).is_ok());
    assert!(disc.read_block(AT, 3, &mut buf).is_err());
    let mut one = [0u8; 1];
    assert!(disc.read_user_at(disc.user_bytes() - 1, &mut one).is_ok());
    assert!(disc.read_user_at(disc.user_bytes(), &mut one).is_err());
    // An empty read is not an access and cannot run off anything.
    assert!(disc.read_user_at(u64::MAX, &mut []).is_ok());
}

/// The lead-in is two seconds, so block zero is 00:02:00 and block 75 is
/// 00:03:00 (ECMA-130 §20).
#[test]
fn a_block_is_reported_two_seconds_in() {
    assert_eq!(msf(0), (0, 2, 0));
    assert_eq!(msf(74), (0, 2, 74));
    assert_eq!(msf(75), (0, 3, 0));
    assert_eq!(msf(75 * 60 - 151), (0, 59, 74));
    assert_eq!(msf(75 * 60 - 150), (1, 0, 0));
}

#[test]
fn the_table_of_contents_is_one_data_track() {
    let disc = Disc::open(AT, store(&iso_image(10))).expect("an ISO opens");
    assert_eq!(
        disc.toc(),
        Toc {
            first: 1,
            last: 1,
            control: CONTROL_DATA_TRACK,
            start: 0,
            lead_out: 10,
        }
    );
    // ADR 1, control 4: the byte both command sets put in a descriptor.
    assert_eq!(disc.toc().adr_control(), 0x14);
}
