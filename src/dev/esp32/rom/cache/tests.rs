use super::*;

#[test]
fn esp32_windows_index_as_the_trm_says() {
    assert_eq!(esp32_flash_index(0x3f40_0000), Some(0));
    assert_eq!(esp32_flash_index(0x400d_0000), Some(77));
    assert_eq!(esp32_flash_index(0x3ff0_0000), None);
}
