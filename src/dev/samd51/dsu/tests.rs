    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
    use alloc::sync::Arc;

    #[test]
    fn the_did_says_samd51j20a_and_the_rom_table_is_coresight() {
        let d = build(&Props::new()).unwrap();
        let did = d.peek(0x18);
        assert_eq!(did >> 28, 6, "Cortex-M4F");
        assert_eq!(did >> 16 & 0x3f, 6, "SAM D51");
        assert_eq!(did & 0xff, 4, "1 MiB, 256 KiB, 64 pins");
        assert_eq!(d.peek(0x118), did, "mirrored in the external range");
        assert_eq!(d.peek(0x1ffc), 0xb1);
        assert_eq!(d.peek(0x1fe0) | (d.peek(0x1fe4) & 0xf) << 8, 0xcd0, "PARTNUM");
    }

    #[test]
    fn crc32_matches_the_standard_check_value() {
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", Arc::new(RamStore::new(0x1000))), 0x2000_0000)
            .unwrap();
        // "123456789" padded to a word with "abc": the CRC of the 12 bytes.
        space
            .write_bytes(0x2000_0000, b"123456789abc", MemAttrs::DEFAULT)
            .unwrap();
        let d = build(&Props::new()).unwrap();
        d.attach_bus(&space, RequesterId(2));
        d.poke(0x04, 0x2000_0000);
        d.poke(0x08, 12);
        d.poke(0x0c, 0xffff_ffff);
        d.poke_n(0x00, 1, CRC);
        assert_eq!(d.peek_n(0x01, 1) & (DONE | BERR), DONE);
        let expect = !b"123456789abc".iter().fold(0xffff_ffffu32, |c, b| crc32_byte(c, *b));
        assert_eq!(!d.peek(0x0c), expect);
        // And the standard check value for "123456789", 0xCBF43926.
        assert_eq!(!b"123456789".iter().fold(0xffff_ffffu32, |c, b| crc32_byte(c, *b)), 0xcbf4_3926);
    }

    #[test]
    fn prot_follows_the_security_bit() {
        let d = build(&Props::new()).unwrap();
        d.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(d.peek_n(0x02, 1) & PROT, PROT);
        d.poke_n(0x00, 1, CE);
        assert_eq!(d.peek_n(0x01, 1) & PERR, PERR);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x10, 0x1234);
        a.poke(0x0c, 0xdead_beef);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x0c), 0xdead_beef);
    }
