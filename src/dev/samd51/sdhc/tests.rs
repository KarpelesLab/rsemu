    use super::*;
    use crate::core::device::Device;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{AddressSpace, RequesterId};
    use crate::dev::sd::card::{BusMode, Identity, IdentityText};

    fn card() -> Arc<SdCard> {
        let id = Identity::new(
            1 << 20,
            true,
            false,
            IdentityText {
                manufacturer: 3,
                oem: "RE",
                product: "RSEMU",
                revision: 0x10,
                serial: 7,
                year: 2024,
                month: 1,
            },
        )
        .unwrap();
        let c = Arc::new(SdCard::with_identity(id, BusMode::Sd, 1).unwrap());
        let image: Vec<u8> = (0..2048u32).map(|i| (i * 7 + 1) as u8).collect();
        c.load_image(0, &image).unwrap();
        c
    }

    fn rig(with_card: bool) -> (Block<Sdhc>, Option<Arc<SdCard>>) {
        let hosts = Arc::new(HostObjects::new());
        let c = with_card.then(card);
        if let Some(c) = &c {
            slots::open(&hosts, "sd0")
                .unwrap()
                .insert(Arc::clone(c))
                .unwrap();
        }
        let b = build(&Props::new().with_hosts(hosts)).unwrap();
        b.poke_n(NISTER, 2, NIST_VALID);
        b.poke_n(EISTER, 2, EIST_VALID);
        (b, c)
    }

    /// Send `cmd` with `arg`, `cr` the rest of `CR`'s low byte.
    fn cmd(b: &Block<Sdhc>, idx: u32, arg: u32, cr: u32) {
        b.poke(ARG1R, arg);
        b.poke_n(CR, 2, idx << 8 | cr);
    }

    /// Bring the card to the transfer state at address 1.
    fn init(b: &Block<Sdhc>) {
        cmd(b, 0, 0, 0);
        cmd(b, 8, 0x1aa, 2);
        for _ in 0..4 {
            cmd(b, 55, 0, 2);
            cmd(b, 41, 0x4030_0000, 2);
        }
        cmd(b, 2, 0, 1);
        cmd(b, 3, 0, 2);
        let rca = b.peek(RR0) >> 16;
        cmd(b, 7, rca << 16, 3);
        b.poke_n(NISTR, 2, 0xffff);
        b.poke_n(EISTR, 2, 0xffff);
    }

    #[test]
    fn capabilities_and_version_are_the_dfps() {
        let (b, _) = rig(false);
        assert_eq!(b.peek(CA0R), CA0R_RESET);
        assert_eq!(b.peek(CA1R), CA1R_RESET);
        assert_eq!(b.peek_n(HCVR, 2), 0x1802);
        assert_eq!(b.peek(PSR) & CARDINS, 0, "an empty socket");
        cmd(&b, 0, 0, 0);
        assert_eq!(b.peek_n(NISTR, 2) & CMDC, CMDC);
        cmd(&b, 8, 0x1aa, 2);
        assert_eq!(b.peek_n(EISTR, 2) & CMDTEO, CMDTEO, "nobody answers");
        assert_eq!(b.peek_n(NISTR, 2) & ERRINT, ERRINT);
    }

    #[test]
    fn a_block_reads_by_pio() {
        let (b, c) = rig(true);
        assert_eq!(b.peek(PSR) & (CARDINS | CARDSS), CARDINS | CARDSS);
        init(&b);
        b.poke_n(BSR, 2, 512);
        b.poke_n(TMR, 2, DTDSEL);
        cmd(&b, 17, 0, 2 | 1 << 5);
        assert_eq!(b.peek_n(NISTR, 2) & (CMDC | BRDRDY), CMDC | BRDRDY);
        assert_eq!(b.peek(PSR) & BUFRDEN, BUFRDEN);
        // A debugger's look consumes nothing.
        assert_eq!(b.debug_peek_n(BDPR, 4), b.debug_peek_n(BDPR, 4));
        let mut got = Vec::new();
        for _ in 0..128 {
            got.extend_from_slice(&b.peek(BDPR).to_le_bytes());
        }
        let mut want = alloc::vec![0u8; 512];
        c.unwrap().read_media(0, &mut want).unwrap();
        assert_eq!(got, want);
        assert_eq!(b.peek_n(NISTR, 2) & TRFC, TRFC);
        assert_eq!(b.peek(PSR) & (CMDINHD | BUFRDEN), 0);
    }

    fn bus() -> Arc<AddressSpace> {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let ram = Arc::new(crate::core::space::RamStore::new(0x1_0000));
        space
            .topology()
            .map(crate::core::space::Region::ram("ram", ram), 0)
            .unwrap();
        space
    }

    #[test]
    fn adma2_reads_two_blocks_through_a_linked_table() {
        let (b, c) = rig(true);
        let space = bus();
        b.attach_bus(&space, RequesterId(1));
        init(&b);
        // Line 0 at 0x100: Tran 512 bytes to 0x1000, Int. Then a Link to
        // 0x200, whose line moves 512 bytes to 0x3000 and Ends.
        let line = |attr: u32, len: u32, addr: u32| {
            let mut v = (len << 16 | attr).to_le_bytes().to_vec();
            v.extend_from_slice(&addr.to_le_bytes());
            v
        };
        let a = crate::core::space::MemAttrs::DEFAULT;
        space.write_bytes(0x100, &line(0x25, 512, 0x1000), a).unwrap();
        space.write_bytes(0x108, &line(0x31, 0, 0x200), a).unwrap();
        space.write_bytes(0x200, &line(0x23, 512, 0x3000), a).unwrap();
        b.poke(ASAR, 0x100);
        b.poke_n(HC1R, 1, 2 << 3);
        b.poke_n(BSR, 2, 512);
        b.poke_n(BCR, 2, 2);
        b.poke_n(TMR, 2, DMAEN | BCEN | 1 << 2 | DTDSEL | MSBSEL);
        cmd(&b, 18, 0, 2 | 1 << 5);
        let n = b.peek_n(NISTR, 2);
        assert_eq!(n & (CMDC | TRFC | DMAINT), CMDC | TRFC | DMAINT, "{n:#x}");
        assert_eq!(b.peek_n(EISTR, 2), 0);
        let mut want = alloc::vec![0u8; 1024];
        c.unwrap().read_media(0, &mut want).unwrap();
        let mut got = alloc::vec![0u8; 512];
        space.read_bytes(0x1000, &mut got, a).unwrap();
        assert_eq!(got, want[..512]);
        space.read_bytes(0x3000, &mut got, a).unwrap();
        assert_eq!(got, want[512..]);
        assert_eq!(b.peek_n(BCR, 2), 0);
    }

    #[test]
    fn sdma_pauses_at_its_boundary_and_resumes_on_ssar() {
        let (b, c) = rig(true);
        let space = bus();
        b.attach_bus(&space, RequesterId(1));
        init(&b);
        // Two blocks into 0x0f00: the 4 KiB boundary at 0x1000 falls in the
        // first block.
        b.poke(SSAR, 0x0f00);
        b.poke_n(BSR, 2, 512);
        b.poke_n(BCR, 2, 2);
        b.poke_n(TMR, 2, DMAEN | BCEN | 1 << 2 | DTDSEL | MSBSEL);
        cmd(&b, 18, 0, 2 | 1 << 5);
        assert_eq!(b.peek_n(NISTR, 2) & (DMAINT | TRFC), DMAINT);
        assert_eq!(b.peek(SSAR), 0x1000);
        b.poke_n(NISTR, 2, DMAINT);
        b.poke(SSAR, 0x1000);
        assert_eq!(b.peek_n(NISTR, 2) & TRFC, TRFC);
        let mut want = alloc::vec![0u8; 1024];
        c.unwrap().read_media(0, &mut want).unwrap();
        let mut got = alloc::vec![0u8; 1024];
        space.read_bytes(0x0f00, &mut got, crate::core::space::MemAttrs::DEFAULT).unwrap();
        assert_eq!(got, want);
    }

    #[test]
    fn a_block_writes_by_pio() {
        let (b, c) = rig(true);
        init(&b);
        b.poke_n(BSR, 2, 512);
        b.poke_n(TMR, 2, 0);
        cmd(&b, 24, 1, 2 | 1 << 5); // block 1: a high-capacity card counts blocks
        assert_eq!(b.peek_n(NISTR, 2) & BWRRDY, BWRRDY);
        for i in 0..128u32 {
            b.poke(BDPR, i);
        }
        assert_eq!(b.peek_n(NISTR, 2) & TRFC, TRFC);
        let mut got = [0u8; 8];
        c.unwrap().read_media(512, &mut got).unwrap();
        assert_eq!(got, [0, 0, 0, 0, 1, 0, 0, 0]);
    }

    #[test]
    fn capabilities_are_writable_only_under_the_key() {
        let (b, _) = rig(false);
        b.poke(CA0R, 0);
        assert_eq!(b.peek(CA0R), CA0R_RESET);
        b.poke(CACR, 0x46 << 8 | 1);
        b.poke(CA0R, 0x1234);
        assert_eq!(b.peek(CA0R), 0x1234);
        assert_eq!(b.peek(CACR), 1, "KEY reads zero");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, _c) = rig(true);
        init(&a);
        a.poke_n(BSR, 2, 512);
        a.poke_n(TMR, 2, DTDSEL);
        cmd(&a, 17, 0, 2 | 1 << 5);
        let _ = a.peek(BDPR);
        let (b, _c2) = rig(true);
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(PSR) & BUFRDEN, BUFRDEN);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(PSR) & BUFRDEN, 0);
    }
