    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    fn icm() -> (Block<Icm>, Arc<AddressSpace>) {
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0x2000_0000)
            .unwrap();
        let b = build(&Props::new()).unwrap();
        b.attach_bus(&space, RequesterId(4));
        (b, space)
    }

    fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
        space.write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, len: usize) -> Vec<u8> {
        let mut b = vec![0u8; len];
        space.read_bytes(u64::from(at), &mut b, MemAttrs::DEFAULT).unwrap();
        b
    }

    /// "abc", padded to one block (FIPS 180-4's example, §26.6.2.1's).
    fn abc() -> [u8; 64] {
        let mut b = [0u8; 64];
        b[..4].copy_from_slice(&[0x61, 0x62, 0x63, 0x80]);
        b[63] = 0x18;
        b
    }

    fn descriptor(space: &AddressSpace, at: u32, raddr: u32, rcfg: u32, blocks: u32) {
        put(space, at, &raddr.to_le_bytes());
        put(space, at + 4, &rcfg.to_le_bytes());
        put(space, at + 8, &(blocks - 1).to_le_bytes());
        put(space, at + 12, &0u32.to_le_bytes());
    }

    #[test]
    fn the_digests_of_abc_match_the_data_sheets_example() {
        for (algo, expect) in [
            (SHA1, "a9993e364706816aba3e25717850c26c9cd0d89d"),
            (SHA224, "23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7"),
            (SHA256, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"),
        ] {
            let (b, space) = icm();
            put(&space, 0x2000_1000, &abc());
            // Region 0, the end of the list, every flag enabled.
            descriptor(&space, 0x2000_0000, 0x2000_1000, algo << 12 | EOM, 1);
            b.poke(0x30, 0x2000_0000);
            b.poke(0x34, 0x2000_0400);
            b.poke(0x10, 1 | 1 << 16);
            b.poke(0x04, CTRL_ENABLE);
            assert_eq!(b.irq(), 1);
            assert_eq!(b.peek(0x1c), 1 | 1 << 16, "RHC0 and REC0");
            assert_eq!(b.peek(0x1c), 0, "read, and cleared");
            let len = expect.len() / 2;
            let hex: Vec<u8> = (0..len)
                .map(|i| u8::from_str_radix(&expect[2 * i..2 * i + 2], 16).unwrap())
                .collect();
            assert_eq!(get(&space, 0x2000_0400, len), hex, "algo {algo}");
        }
    }

    #[test]
    fn compare_mode_flags_a_mismatch() {
        let (b, space) = icm();
        put(&space, 0x2000_1000, &abc());
        descriptor(&space, 0x2000_0000, 0x2000_1000, SHA256 << 12 | EOM | CDWBN, 1);
        put(&space, 0x2000_0400, &[0xaa; 32]);
        b.poke(0x30, 0x2000_0000);
        b.poke(0x34, 0x2000_0400);
        b.poke(0x04, CTRL_ENABLE);
        assert_eq!(b.peek(0x1c) & 1 << 4, 1 << 4, "RDM0");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = icm().0;
        a.poke(0x30, 0x2000_0040);
        a.poke(0x38, 0x1234);
        let b = icm().0;
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x38), 0x1234);
    }
