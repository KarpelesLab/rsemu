use super::*;

#[test]
fn a_frame_has_the_markers_a_decoder_needs_and_is_deterministic() {
    let img = |x: u32, y: u32| ((x * 16) as u8, (y * 16) as u8, 128);
    let a = encode(16, 16, 75, img);
    let b = encode(16, 16, 75, img);
    assert_eq!(a, b);
    assert_eq!(&a[..2], &[0xff, 0xd8]);
    assert_eq!(&a[a.len() - 2..], &[0xff, 0xd9]);
    assert!(
        a.windows(2).any(|w| w == [0xff, 0xc0]),
        "a baseline frame header"
    );
    assert!(a.windows(2).any(|w| w == [0xff, 0xda]), "a scan");
}

#[test]
fn categories_follow_table_f1() {
    assert_eq!(category(0), (0, 0));
    assert_eq!(category(1), (1, 1));
    assert_eq!(category(-1), (1, 0));
    assert_eq!(category(-3), (2, 0));
    assert_eq!(category(255), (8, 255));
}
