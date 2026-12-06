    use super::*;
    use crate::core::device::Device;

    fn nvmc() -> Block<Nvmc> {
        build(&Props::new().with("size", 0x4000u64)).unwrap()
    }

    fn program(n: &Block<Nvmc>) -> Arc<dyn MemOps> {
        let flash = n.region("flash").unwrap();
        let c = flash.as_container().unwrap();
        let write = &c.children()[1];
        periph::io_of(&write.region)
    }

    fn word(n: &Block<Nvmc>, at: u64) -> u32 {
        let mut b = [0u8; 4];
        n.peripheral().flash().read_at(at, &mut b).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn program_clears_bits_only_while_enabled_and_erase_sets_them() {
        let n = nvmc();
        let p = program(&n);
        assert_eq!(word(&n, 0x1000), 0xffff_ffff);
        p.write(0x1000, &0x1234_5678u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&n, 0x1000), 0xffff_ffff, "CONFIG.WEN is off");
        n.poke(CONFIG, WEN);
        p.write(0x1000, &0x1234_5678u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        p.write(0x1000, &0xffff_00ffu32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&n, 0x1000), 0x1234_0078);
        p.write(0x1006, &[0, 0], MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&n, 0x1004), 0xffff_ffff, "only whole words program");
        n.poke(ERASEPAGE, 0x1abc);
        assert_eq!(word(&n, 0x1000), 0x1234_0078, "erase is not enabled");
        n.poke(CONFIG, EEN);
        n.poke(ERASEPAGE, 0x1abc);
        assert_eq!(word(&n, 0x1000), 0xffff_ffff);
        assert_eq!(n.peek(READY), 1);
        // A debugger writes straight in.
        p.write(0x2000, &[1, 2, 3], MemAttrs::DEBUG).unwrap();
        assert_eq!(word(&n, 0x2000), 0xff03_0201);
    }

    #[test]
    fn a_snapshot_round_trips_the_arrays() {
        let a = nvmc();
        a.poke(CONFIG, WEN);
        program(&a).write(0x10, &[0, 0, 0, 0], MemAttrs::DEFAULT).unwrap();
        let b = nvmc();
        periph::round_trip(&a, &b);
        assert_eq!(word(&b, 0x10), 0);
    }
