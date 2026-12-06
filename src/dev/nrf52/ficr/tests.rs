    use super::*;
    use crate::dev::nrf52::periph::region_peek;

    #[test]
    fn the_page_says_what_part_this_is_and_the_seed_makes_the_chip() {
        let props = Props::new()
            .with("part", 0x52840u64)
            .with("flash-kb", 1024u64)
            .with("variant", "AAD0");
        let f = Ficr::new(&props).unwrap();
        let r = f.region("").unwrap();
        assert_eq!(region_peek(&r, 0x10), 4096);
        assert_eq!(region_peek(&r, 0x14), 256);
        assert_eq!(region_peek(&r, 0x100), 0x52840);
        assert_eq!(region_peek(&r, 0x104), 0x4141_4430);
        assert_eq!(region_peek(&r, 0x200), 0xffff_ffff);
        let id = region_peek(&r, 0x60);
        let again = Ficr::new(&props).unwrap();
        assert_eq!(region_peek(&again.region("").unwrap(), 0x60), id);
        let other = Ficr::new(&props.clone().with("seed", 2u64)).unwrap();
        assert_ne!(region_peek(&other.region("").unwrap(), 0x60), id);
    }
