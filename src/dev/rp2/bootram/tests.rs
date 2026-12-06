    use super::*;
    use crate::core::space::{AddressSpace, Perms};
    use crate::core::value::Width;

    const BASE: u64 = 0x400e_0000;

    fn machine() -> (BootRam, AddressSpace) {
        let dev = BootRam::new(&Props::new()).unwrap();
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(dev.region("").unwrap(), BASE)
            .unwrap();
        (dev, space)
    }

    fn rd(space: &AddressSpace, addr: u64, width: Width) -> u64 {
        space.read(addr, width, MemAttrs::DEFAULT).unwrap()
    }

    fn wr(space: &AddressSpace, addr: u64, width: Width, value: u64) {
        space.write(addr, width, value, MemAttrs::DEFAULT).unwrap();
    }

    #[test]
    fn plain_ram_reads_back_and_is_a_memory_leaf() {
        let (_dev, space) = machine();
        wr(&space, BASE + 0x208, Width::U32, 0xdead_beef);
        assert_eq!(rd(&space, BASE + 0x208, Width::U32), 0xdead_beef);
        assert_eq!(rd(&space, BASE + 0x20a, Width::U16), 0xdead);
        // The stack and the ROM's `ldm`s must not be device calls.
        assert!(
            space
                .direct_span(BASE, RAM_BYTES, Perms::READ)
                .is_some()
        );
    }

    #[test]
    fn a_halfword_set_touches_only_its_half() {
        let (_dev, space) = machine();
        // The ROM: `*diagnostic = 0x4000` with diagnostic the SET alias of
        // `always.boot_diagnostic`, slot 0 then slot 1.
        wr(&space, BASE + 0x235c, Width::U16, 0x0001);
        wr(&space, BASE + 0x235c, Width::U16, 0x4000);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0x0000_4001);
        wr(&space, BASE + 0x235e, Width::U16, 0x0008);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0x0008_4001);
        // CLR and XOR, a byte and a word.
        wr(&space, BASE + 0x335d, Width::U8, 0x40);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0x0008_0001);
        wr(&space, BASE + 0x135c, Width::U32, 0xffff_ffff);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0xfff7_fffe);
        // A read through an alias is a plain read.
        assert_eq!(rd(&space, BASE + 0x235c, Width::U32), 0xfff7_fffe);
    }

    #[test]
    fn write_once_bits_only_accumulate() {
        let (dev, space) = machine();
        wr(&space, BASE + 0x800, Width::U32, 1);
        wr(&space, BASE + 0x800, Width::U32, 0x10);
        wr(&space, BASE + 0x3800, Width::U32, 0xffff_ffff);
        wr(&space, BASE + 0x800, Width::U32, 0);
        assert_eq!(rd(&space, BASE + 0x800, Width::U32), 0x11);
        wr(&space, BASE + 0x2804, Width::U32, 0x8000_0000);
        assert_eq!(rd(&space, BASE + 0x804, Width::U32), 0x8000_0000);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(rd(&space, BASE + 0x800, Width::U32), 0);
        assert_eq!(rd(&space, BASE + 0x804, Width::U32), 0);
    }

    #[test]
    fn boot_locks_claim_on_read_and_release_on_write() {
        let (_dev, space) = machine();
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0xff);
        // A debugger looking does not take the lock.
        assert_eq!(
            space
                .read(BASE + 0x814, Width::U32, MemAttrs::DEBUG)
                .unwrap(),
            4
        );
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0xff);
        assert_eq!(rd(&space, BASE + 0x814, Width::U32), 4);
        assert_eq!(rd(&space, BASE + 0x814, Width::U32), 0);
        assert_eq!(rd(&space, BASE + 0x828, Width::U32), 0x80);
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0x7b);
        wr(&space, BASE + 0x814, Width::U32, 0);
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0x7f);
        assert_eq!(rd(&space, BASE + 0x814, Width::U32), 4);
    }

    #[test]
    fn the_ram_survives_a_warm_reset_and_not_power_on() {
        let (dev, space) = machine();
        wr(&space, BASE + 0x328, Width::U32, 0x1234_5678);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(rd(&space, BASE + 0x328, Width::U32), 0x1234_5678);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(rd(&space, BASE + 0x328, Width::U32), 0);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let (saved, space) = machine();
        wr(&space, BASE + 0x3fc, Width::U32, 0xcafe_f00d);
        wr(&space, BASE + 0x800, Width::U32, 5);
        assert_eq!(rd(&space, BASE + 0x80c, Width::U32), 1);
        let (restored, other) = machine();
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(rd(&other, BASE + 0x3fc, Width::U32), 0xcafe_f00d);
        // One lock at a time: both are DEVICE rank.
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::default());
    }
