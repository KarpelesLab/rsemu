    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
    use alloc::sync::Arc;

    /// A DMAC on a space with 64 KiB of RAM at 0x20000000.
    fn dmac() -> (Block<Dmac>, Arc<AddressSpace>) {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let ram = Arc::new(RamStore::new(0x1_0000));
        space
            .topology()
            .map(Region::ram("ram", ram), 0x2000_0000)
            .unwrap();
        let d = build(&Props::new()).unwrap();
        d.attach_bus(&space, RequesterId(7));
        (d, space)
    }

    fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
        space.write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, len: usize) -> Vec<u8> {
        let mut b = alloc::vec![0u8; len];
        space.read_bytes(u64::from(at), &mut b, MemAttrs::DEFAULT).unwrap();
        b
    }

    fn desc(btctrl: u16, btcnt: u16, src: u32, dst: u32, next: u32) -> [u8; 16] {
        Desc {
            btctrl,
            btcnt,
            src,
            dst,
            next,
        }
        .to_bytes()
    }

    const BASE: u32 = 0x2000_0000;
    const WRB: u32 = 0x2000_0200;

    #[test]
    fn a_software_triggered_block_copies_memory_and_completes() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, b"hello, samd51!!!");
        // Word beats, both sides incrementing, BLOCKACT = INT: SRCADDR and
        // DSTADDR are the ends.
        let btctrl = VALID | 1 << 3 | 2 << 8 | 1 << 10 | 1 << 11;
        put(&space, BASE, &desc(btctrl, 4, 0x2000_1010, 0x2000_2010, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke_n(0x4d, 1, TCMPL); // CHINTENSET
        d.poke(0x40, CH_ENABLE); // TRIGSRC 0, TRIGACT block
        assert_eq!(get(&space, 0x2000_2000, 16), [0; 16], "nothing until triggered");
        d.poke(0x10, 1); // SWTRIG0
        assert_eq!(get(&space, 0x2000_2000, 16), b"hello, samd51!!!");
        assert_eq!(d.peek_n(0x4e, 1), TCMPL);
        assert_eq!(d.irq(), 1, "channel 0's line");
        assert_eq!(d.peek(0x40) & CH_ENABLE, 0, "the last block disables the channel");
        let wb = Desc::from_bytes(&get(&space, WRB, 16).try_into().unwrap());
        assert_eq!(wb.btctrl & VALID, 0, "written back invalid");
        assert_eq!(wb.btcnt, 0);
        assert_eq!(d.peek(0x10), 0, "the software trigger cleared");
    }

    #[test]
    fn a_burst_action_moves_burstlen_beats_and_linked_blocks_follow() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, &[1, 2, 3, 4, 5, 6]);
        // Byte beats from an incrementing source to a fixed destination:
        // the last byte written wins.
        let btctrl = VALID | 1 << 10;
        put(&space, BASE, &desc(btctrl, 4, 0x2000_1004, 0x2000_3000, 0x2000_0400));
        put(&space, 0x2000_0400, &desc(btctrl | 1 << 3, 2, 0x2000_1006, 0x2000_3001, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        // Burst of two beats per trigger.
        d.poke(0x40, CH_ENABLE | TRIGACT_BURST << 20 | 1 << 24);
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_3000, 1), [2]);
        let wb = Desc::from_bytes(&get(&space, WRB, 16).try_into().unwrap());
        assert_eq!(wb.btcnt, 2, "the count written back mid-block");
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_3000, 1), [4]);
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_3001, 1), [6], "the linked block");
        assert_eq!(d.peek_n(0x4e, 1), TCMPL);
    }

    #[test]
    fn a_peripheral_request_is_served_while_it_stays_high() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, &[9, 8, 7]);
        let btctrl = VALID | 1 << 10;
        put(&space, BASE, &desc(btctrl, 3, 0x2000_1003, 0x2000_3000, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        // Trigger 5 (SERCOM0 TX), one beat a burst.
        d.poke(0x40, CH_ENABLE | 5 << 8 | TRIGACT_BURST << 20);
        d.shared().run(|p, ctx| p.set_input(ctx, 5, Level::High));
        assert_eq!(get(&space, 0x2000_3000, 1), [0], "nothing inside the delivery");
        periph::run_for(&d, 1);
        assert_eq!(get(&space, 0x2000_3000, 1), [7], "a tick later, all three while it stayed high");
        assert_eq!(d.peek(0x40) & CH_ENABLE, 0);
    }

    #[test]
    fn an_invalid_descriptor_suspends_with_a_fetch_error() {
        let (d, space) = dmac();
        put(&space, BASE, &desc(0, 4, 0, 0, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        d.poke(0x10, 1);
        assert_eq!(d.peek_n(0x4e, 1), SUSP);
        assert_eq!(d.peek_n(0x4f, 1) & FERR, FERR);
    }

    fn event(d: &Block<Dmac>, k: u32) {
        d.shared().input(|p, ctx| {
            p.set_input(ctx, EV_INPUT + k, Level::High);
            p.set_input(ctx, EV_INPUT + k, Level::Low);
        });
    }

    #[test]
    fn an_event_triggers_a_channel_and_a_block_end_is_an_event() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, &[1, 2, 3, 4]);
        // A block of four beats, EVOSEL = BLOCK.
        put(&space, BASE, &desc(VALID | EVOSEL_BLOCK << 1 | 1 << 10 | 1 << 11, 4, 0x2000_1004, 0x2000_2004, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke_n(0x46, 1, EVOE | EVIE | EVACT_TRIG);
        d.poke(0x40, CH_ENABLE);
        event(&d, 0);
        assert_eq!(crate::core::device::Device::next_event_tick(&d), Some(1), "served a tick later");
        let drives = d.shared().run(|p, ctx| {
            p.advance(ctx, 1);
            alloc::format!("{ctx:?}")
        });
        assert_eq!(get(&space, 0x2000_2000, 4), [1, 2, 3, 4]);
        assert!(drives.contains("(0, High), (0, Low)"), "ev-ch0 pulsed: {drives}");
    }

    #[test]
    fn suspend_and_resume_events() {
        let (d, _) = dmac();
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke_n(0x46, 1, EVIE | EVACT_SUSPEND);
        d.poke(0x40, CH_ENABLE);
        event(&d, 0);
        assert_eq!(d.peek_n(0x4e, 1) & SUSP, SUSP);
        d.poke(0x40, 0);
        d.poke_n(0x46, 1, EVIE | EVACT_RESUME);
        d.poke(0x40, CH_ENABLE);
        event(&d, 0);
        assert_eq!(d.peek_n(0x4e, 1) & SUSP, 0);
    }

    /// Feed `data` through `CRCDATAIN` a byte at a time, clearing
    /// `CRCBUSY` after each, and read the checksum.
    fn crc_io(d: &Block<Dmac>, poly: u32, init: u32, data: &[u8]) -> u32 {
        d.poke_n(0x02, 2, 0);
        d.poke(0x08, init);
        d.poke_n(0x02, 2, CRCSRC_IO << 8 | poly << 2);
        for &b in data {
            d.poke_n(0x04, 1, u32::from(b));
            assert_eq!(d.peek_n(0x0c, 1) & CRCBUSY, CRCBUSY);
            d.poke_n(0x0c, 1, CRCBUSY);
        }
        d.peek(0x08)
    }

    #[test]
    fn the_io_interface_gives_the_standard_check_values() {
        let (d, _) = dmac();
        // The "123456789" check values: CRC-32 (IEEE), and CRC-CCITT from
        // 0xFFFF and from zero.
        assert_eq!(crc_io(&d, 1, 0xffff_ffff, b"123456789"), 0xcbf4_3926);
        assert_eq!(crc_io(&d, 0, 0xffff, b"123456789"), 0x29b1);
        assert_eq!(crc_io(&d, 0, 0, b"123456789"), 0x31c3);
    }

    #[test]
    fn a_crc32_reads_raw_while_busy_and_crczero_follows_completion() {
        let (d, _) = dmac();
        d.poke(0x08, 0xffff_ffff);
        // CRC-32, words, from the I/O interface: "1234" in one write.
        d.poke_n(0x02, 2, CRCSRC_IO << 8 | 1 << 2 | 2);
        d.poke(0x04, u32::from_le_bytes(*b"1234"));
        let raw = d.peek(0x08);
        d.poke_n(0x0c, 1, CRCBUSY);
        assert_eq!(d.peek(0x08), !raw.reverse_bits(), "reversed and complemented once done");
        assert_eq!(d.peek(0x08), 0x9be3_e0a3, "CRC-32 of \"1234\"");
        assert_eq!(d.peek_n(0x0c, 1) & CRCZERO, 0);
        // Enable-protected: the checksum cannot be written with a source on.
        d.poke(0x08, 0);
        assert_eq!(d.peek(0x08), 0x9be3_e0a3);
        // A CRC-16 over data followed by its own CRC, high byte first, is
        // zero.
        let mut msg = b"123456789".to_vec();
        msg.extend_from_slice(&[0x29, 0xb1]);
        assert_eq!(crc_io(&d, 0, 0xffff, &msg), 0);
        assert_eq!(d.peek_n(0x0c, 1) & CRCZERO, CRCZERO);
    }

    #[test]
    fn a_channel_feeds_the_crc_as_it_copies() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, b"123456789");
        // Byte beats, both incrementing.
        let btctrl = VALID | 1 << 10 | 1 << 11;
        put(&space, BASE, &desc(btctrl, 9, 0x2000_1009, 0x2000_2009, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke(0x08, 0xffff_ffff);
        d.poke_n(0x02, 2, 0x20 << 8 | 1 << 2); // channel 0, CRC-32
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        assert_eq!(d.peek_n(0x0c, 1) & CRCBUSY, CRCBUSY, "busy while the channel is on");
        d.poke(0x10, 1);
        assert_eq!(get(&space, 0x2000_2000, 9), b"123456789", "the data still moves");
        assert_eq!(d.peek_n(0x0c, 1) & CRCBUSY, 0);
        assert_eq!(d.peek(0x08), 0xcbf4_3926);
    }

    #[test]
    fn crcgen_reads_without_writing_from_chkinit() {
        let (d, space) = dmac();
        put(&space, 0x2000_1000, b"123456789");
        put(&space, 0x2000_2000, &[0xaa; 9]);
        let btctrl = VALID | 1 << 3 | 1 << 10;
        // DSTADDR is CHKINIT.
        put(&space, BASE, &desc(btctrl, 9, 0x2000_1009, 0xffff, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x02, 2, CRCMODE_GEN << 14 | 0x20 << 8); // CRC-16
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        d.poke(0x10, 1);
        assert_eq!(d.peek(0x08), 0x29b1);
        assert_eq!(d.peek_n(0x4e, 1), TCMPL);
        // CHKINIT (0xffff) is unmapped: a write there would have ended the
        // block with TERR rather than TCMPL.
    }

    #[test]
    fn crcmon_passes_a_good_block_and_flags_a_corrupt_one() {
        let (d, space) = dmac();
        // "123456789" and its CRC-32, low byte first: the magic number.
        let mut data = b"123456789".to_vec();
        data.extend_from_slice(&0xcbf4_3926u32.to_le_bytes());
        put(&space, 0x2000_1000, &data);
        let btctrl = VALID | 1 << 3 | 1 << 10;
        put(&space, BASE, &desc(btctrl, 13, 0x2000_100d, 0xffff_ffff, 0));
        d.poke(0x34, BASE);
        d.poke(0x38, WRB);
        d.poke_n(0x02, 2, CRCMODE_MON << 14 | 0x20 << 8 | 1 << 2);
        d.poke_n(0x00, 2, DMAENABLE);
        d.poke(0x40, CH_ENABLE);
        d.poke(0x10, 1);
        assert_eq!(d.peek_n(0x4e, 1), TCMPL, "a match");
        assert_eq!(d.peek(0x40) & CH_ENABLE, CH_ENABLE, "and the channel stays on");
        d.poke_n(0x4e, 1, TCMPL);
        // Corrupt one byte: the next pass, from CHKINIT again, fails.
        put(&space, 0x2000_1004, b"X");
        d.poke(0x10, 1);
        assert_eq!(d.peek_n(0x4e, 1), TERR);
        assert_eq!(d.peek_n(0x4f, 1) & CH_CRCERR, CH_CRCERR);
        assert_eq!(d.peek_n(0x0c, 1) & CRCERR, CRCERR);
        assert_eq!(d.peek(0x40) & CH_ENABLE, 0);
        assert_eq!(d.peek(0x20) >> 12 & 1, 1, "INTPEND.CRCERR");
        d.poke_n(0x4f, 1, CH_CRCERR);
        assert_eq!(d.peek_n(0x4f, 1) & CH_CRCERR, 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, space) = dmac();
        put(&space, BASE, &desc(VALID | 1 << 10, 4, 0x2000_1004, 0x2000_3000, 0));
        a.poke(0x34, BASE);
        a.poke(0x38, WRB);
        a.poke_n(0x00, 2, DMAENABLE);
        a.poke(0x40, CH_ENABLE | TRIGACT_BURST << 20);
        a.poke(0x10, 1);
        let (b, _) = dmac();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x40), a.peek(0x40));
    }
