use super::*;

#[test]
fn the_container_parser_rejects_a_truncated_file() {
    assert!(parse(&[]).is_err());
    assert!(parse(&[1, 0, 0, 0]).is_err());
    assert_eq!(parse(&[0, 0, 0, 0]).map(|v| v.len()), Ok(0));
}

#[test]
fn the_segment_map_the_runner_mirrors_is_the_cores() {
    assert_eq!(phys(0x8123_4567), 0x0123_4567);
    assert_eq!(phys(0xa123_4567), 0x0123_4567);
    assert_eq!(phys(0x0123_4567), 0x0123_4567);
    assert_eq!(phys(0xc123_4567), 0xc123_4567);
}
