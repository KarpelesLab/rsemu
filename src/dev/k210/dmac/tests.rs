    use super::*;
    use crate::bus::spi::{ChipSelect, SpiBus};
    use crate::core::space::RamStore;
    use crate::core::wire::{Wire, WireIdAllocator};
    use crate::dev::k210::spi::Spi;
    use crate::dev::k210::spi::tests::{self as spi_tests, Event, Rec, TMOD_TX, watch};

    const RAM: u64 = 0x8000_0000;
    const RAM_LEN: u64 = 0x1_0000;
    const DMAC_BASE: u64 = 0x5000_0000;
    const SPI_BASE: u64 = 0x5200_0000;

    // `dmac.h` enumerations.
    const MSIZE_1: u64 = 0;
    const MSIZE_4: u64 = 1;
    const WIDTH_8: u64 = 0;
    const WIDTH_32: u64 = 2;
    const INCREMENT: u64 = 0;
    const NOCHANGE: u64 = 1;

    // The SPI registers the SDK's DMA paths touch.
    const SPI_CTRLR1: u64 = 0x04;
    const SPI_SSIENR: u64 = 0x08;
    const SPI_SER: u64 = 0x10;
    const SPI_SR: u64 = 0x28;
    const SPI_DMACR: u64 = 0x4c;
    const SPI_DR0: u64 = 0x60;

    const fn ch(n: u64, reg: u64) -> u64 {
        CH_BASE + n * CH_STRIDE + reg
    }

    struct Rig {
        dmac: Dmac,
        space: Arc<AddressSpace>,
    }

    impl Rig {
        fn new() -> Rig {
            let dmac = Dmac::default();
            let space = Arc::new(AddressSpace::new("mem", 32));
            {
                let mut topo = space.topology();
                topo.map(
                    Arc::new(Region::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                    RAM,
                )
                .unwrap();
                topo.map(dmac.region("").unwrap(), DMAC_BASE).unwrap();
            }
            dmac.attach_bus(&space, RequesterId::ANONYMOUS);
            Rig { dmac, space }
        }

        fn w(&self, offset: u64, value: u64) {
            Regs(Arc::clone(&self.dmac.shared))
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        }

        fn r(&self, offset: u64) -> u64 {
            let mut b = [0u8; 8];
            Regs(Arc::clone(&self.dmac.shared))
                .read(offset, &mut b, MemAttrs::DEFAULT)
                .unwrap();
            u64::from_le_bytes(b)
        }

        fn fill(&self, addr: u64, bytes: &[u8]) {
            self.space
                .write_bytes(addr, bytes, MemAttrs::DEFAULT)
                .unwrap();
        }

        fn bytes(&self, addr: u64, len: usize) -> Vec<u8> {
            let mut out = vec![0; len];
            self.space
                .read_bytes(addr, &mut out, MemAttrs::DEFAULT)
                .unwrap();
            out
        }

        fn words(&self, addr: u64, n: usize) -> Vec<u32> {
            self.bytes(addr, n * 4)
                .chunks(4)
                .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
                .collect()
        }

        fn tick(&self, ticks: u64) {
            let now = Device::current_tick(&self.dmac);
            Device::advance_to(&self.dmac, now + ticks);
        }

        /// `dmac_init`.
        fn init(&self) {
            self.w(RESET, 1);
            assert_eq!(self.r(RESET), 0);
            self.w(COM_INTCLEAR, 0x10f);
            self.w(CFG, 0);
            let chen = self.r(CHEN);
            self.w(CHEN, chen & !0xf);
            for n in 0..CHANNELS as u64 {
                self.w(ch(n, INTSTATUS_EN), 0);
            }
            self.w(CFG, CFG_DMAC_EN | CFG_INT_EN);
        }

        /// `dmac_set_single_mode`, with `is_memory` decided by the RAM's
        /// range as the SDK decides it.
        #[allow(clippy::too_many_arguments)]
        fn single(
            &self,
            n: u64,
            src: u64,
            dst: u64,
            sinc: u64,
            dinc: u64,
            msize: u64,
            width: u64,
            len: u64,
        ) {
            self.w(ch(n, INTCLEAR), 0xffff_ffff);
            let chen = self.r(CHEN);
            self.w(CHEN, (chen & !(1 << n)) | (1 << (8 + n)));
            let mem = |a: u64| (RAM..RAM + RAM_LEN).contains(&a);
            let tt_fc = match (mem(src), mem(dst)) {
                (false, false) => 3,
                (true, false) => 1,
                (false, true) => 2,
                (true, true) => 0,
            };
            let mut cfg = self.r(ch(n, CH_CFG));
            cfg &= !((7 << 32) | (3 << 35) | (0xf << 39) | (0xf << 44) | 0xf);
            cfg |= tt_fc << 32;
            cfg |= u64::from(mem(src)) << 35 | u64::from(mem(dst)) << 36;
            cfg |= n << 39 | n << 44;
            self.w(ch(n, CH_CFG), cfg);
            self.w(ch(n, SAR), src);
            self.w(ch(n, DAR), dst);
            let mut ctl = self.r(ch(n, CTL));
            ctl &= !0x3f_ff55;
            ctl |= 1 << 2; // DMS = master 2
            ctl |= sinc << 4 | dinc << 6;
            ctl |= width << 8 | width << 11;
            ctl |= msize << 14 | msize << 18;
            self.w(ch(n, CTL), ctl);
            self.w(ch(n, BLOCK_TS), len - 1);
            let cfg = self.r(CFG);
            self.w(CFG, cfg | CFG_DMAC_EN | CFG_INT_EN);
            let chen = self.r(CHEN);
            self.w(CHEN, chen | (1 << n) | (1 << (8 + n)));
        }

        fn busy(&self, n: u64) -> bool {
            self.r(CHEN) & (1 << n) != 0
        }
    }

    #[test]
    fn reset_values() {
        let rig = Rig::new();
        assert_eq!(rig.r(ID), 0);
        assert_eq!(rig.r(COMPVER), COMPVER_VALUE);
        for reg in [
            CFG,
            CHEN,
            INTSTATUS,
            COM_INTSTATUS_EN,
            COM_INTSIGNAL_EN,
            COM_INTSTATUS,
        ] {
            assert_eq!(rig.r(reg), 0, "{reg:#x}");
        }
        for n in 0..CHANNELS as u64 {
            for reg in [
                SAR,
                DAR,
                BLOCK_TS,
                CTL,
                CH_CFG,
                LLP,
                STATUS,
                INTSTATUS_EN,
                CH_INTSTATUS,
            ] {
                assert_eq!(rig.r(ch(n, reg)), 0);
            }
            assert_eq!(rig.r(ch(n, INTSIGNAL_EN)), u64::MAX);
        }
        // A 32-bit read of half a register.
        let mut half = [0u8; 4];
        Regs(Arc::clone(&rig.dmac.shared))
            .read(COMPVER, &mut half, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(u32::from_le_bytes(half), COMPVER_VALUE as u32);
    }

    #[test]
    fn memory_to_memory_takes_an_item_a_tick_and_interrupts() {
        let rig = Rig::new();
        let (_w, irq) = watch(&rig.dmac, "irq2");
        rig.init();
        let data: Vec<u8> = (0..64u8).collect();
        rig.fill(RAM, &data);
        rig.w(ch(2, INTSTATUS_EN), DMA_TFR_DONE);
        rig.single(
            2,
            RAM,
            RAM + 0x100,
            INCREMENT,
            INCREMENT,
            MSIZE_4,
            WIDTH_32,
            16,
        );
        assert!(rig.busy(2));
        assert_eq!(Device::next_event_tick(&rig.dmac), Some(16));
        rig.tick(15);
        assert!(rig.busy(2));
        assert_eq!(rig.r(ch(2, STATUS)), 15);
        assert!(!irq.high());
        rig.tick(1);
        assert!(!rig.busy(2), "`dmac_wait_done` returns");
        assert_eq!(rig.bytes(RAM + 0x100, 64), data);
        assert_eq!(rig.r(ch(2, CH_INTSTATUS)), DMA_TFR_DONE);
        assert_eq!(rig.r(INTSTATUS), 1 << 2);
        assert!(irq.high());
        rig.w(ch(2, INTCLEAR), 0xffff_ffff);
        assert!(!irq.high());
        assert_eq!(Device::next_event_tick(&rig.dmac), None);
    }

    #[test]
    fn widths_pack_and_a_fixed_source_fills() {
        let rig = Rig::new();
        rig.init();
        rig.fill(RAM, &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
        // Bytes in, words out.
        rig.single(
            0,
            RAM,
            RAM + 0x40,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_8,
            8,
        );
        let mut ctl = rig.r(ch(0, CTL));
        rig.w(CHEN, 1 << 8);
        ctl = (ctl & !(7 << 11)) | (WIDTH_32 << 11);
        rig.w(ch(0, CTL), ctl);
        rig.w(CHEN, (1 << 8) | 1);
        rig.tick(8);
        assert!(!rig.busy(0));
        assert_eq!(rig.words(RAM + 0x40, 2), [0x4433_2211, 0x8877_6655]);
        // A fixed source is `memset`.
        rig.single(
            1,
            RAM + 4,
            RAM + 0x80,
            NOCHANGE,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            4,
        );
        rig.tick(4);
        assert_eq!(rig.words(RAM + 0x80, 4), [0x8877_6655; 4]);
    }

    #[test]
    fn a_bus_error_stops_the_channel() {
        let rig = Rig::new();
        rig.init();
        rig.w(ch(3, INTSTATUS_EN), u64::MAX);
        rig.single(
            3,
            0x1000_0000,
            RAM,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            4,
        );
        // The SDK would call the source a peripheral and wait for its
        // request; make it memory-to-memory.
        rig.w(CHEN, 1 << 11);
        let cfg = rig.r(ch(3, CH_CFG));
        rig.w(ch(3, CH_CFG), cfg & !(7 << 32));
        rig.w(ch(3, INTCLEAR), u64::MAX);
        rig.w(CHEN, (1 << 11) | (1 << 3));
        rig.tick(4);
        assert_eq!(rig.r(ch(3, CH_INTSTATUS)), SRC_DEC_ERR);
        assert!(!rig.busy(3));
    }

    #[test]
    fn chen_moves_only_with_its_write_enables() {
        let rig = Rig::new();
        rig.init();
        rig.w(ch(1, INTSTATUS_EN), u64::MAX);
        rig.single(
            1,
            RAM,
            RAM + 0x100,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            100,
        );
        // `dmac_check_channel_busy` writes back what it read: no change.
        let chen = rig.r(CHEN);
        rig.w(CHEN, chen & !(1 << 1));
        assert!(rig.busy(1));
        // Suspend: nothing moves.
        rig.w(CHEN, (1 << 17) | (1 << 25));
        assert_eq!(rig.r(CHEN), (1 << 1) | (1 << 17));
        rig.tick(50);
        assert_eq!(rig.r(ch(1, STATUS)), 0);
        assert_eq!(rig.r(ch(1, CH_INTSTATUS)), CH_SUSPENDED);
        rig.w(CHEN, 1 << 25);
        rig.tick(10);
        assert_eq!(rig.r(ch(1, STATUS)), 10);
        // Abort.
        rig.w(CHEN, (1 << 33) | (1 << 41));
        assert!(!rig.busy(1));
        assert_eq!(rig.r(ch(1, CH_INTSTATUS)) & CH_ABORTED, CH_ABORTED);
        assert_eq!(rig.r(CHEN) >> 32, 0, "the abort bit reads zero");
    }

    #[test]
    fn debug_reads_are_plain_and_debug_writes_are_refused() {
        let rig = Rig::new();
        let regs = Regs(Arc::clone(&rig.dmac.shared));
        assert_eq!(
            regs.write(CFG, &[1; 8], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        let mut b = [0u8; 8];
        regs.read(ch(0, INTSIGNAL_EN), &mut b, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u64::from_le_bytes(b), u64::MAX);
        assert_eq!(rig.r(CFG), 0);
    }

    /// A DMAC and an SPI on one bus, the SPI's request wired to `req{n}`.
    struct Board {
        rig: Rig,
        spi: Spi,
        rec: Arc<Rec>,
        _wires: Vec<Arc<Wire>>,
    }

    impl Board {
        fn new(index: u32, wires: &[(&str, usize)]) -> Board {
            let rig = Rig::new();
            let bus = Arc::new(SpiBus::new());
            let rec = Rec::new(8);
            bus.attach(
                ChipSelect(0),
                Arc::clone(&rec) as Arc<dyn crate::bus::spi::SpiSlave>,
            )
            .unwrap();
            let spi = Spi::with_bus(bus, index);
            rig.space
                .topology()
                .map(spi.region("").unwrap(), SPI_BASE)
                .unwrap();
            let ids = WireIdAllocator::new();
            let mut kept = Vec::new();
            for (port, n) in wires {
                let id = ids.alloc();
                let pin = rig.dmac.sink(&format!("req{n}"), &[id]).unwrap();
                let wire = Wire::builder()
                    .source(id)
                    .sink(pin.sink, pin.line)
                    .build_shared();
                spi.connect(port, WireSource::new(Arc::clone(&wire), id))
                    .unwrap();
                kept.push(wire);
            }
            Board {
                rig,
                spi,
                rec,
                _wires: kept,
            }
        }

        /// Both devices on one clock, a tick at a time.
        fn run(&self, ticks: u64) {
            for _ in 0..ticks {
                let t = Device::current_tick(&self.spi) + 1;
                Device::advance_to(&self.spi, t);
                Device::advance_to(&self.rig.dmac, t);
            }
        }

        fn spi_w(&self, reg: u64, value: u32) {
            spi_tests::wr(&self.spi, reg, value);
        }

        fn spi_r(&self, reg: u64) -> u32 {
            spi_tests::rd(&self.spi, reg)
        }
    }

    #[test]
    fn spi_send_data_normal_dma_feeds_the_tx_fifo() {
        let b = Board::new(0, &[("tx-req", 4)]);
        b.rig.init();
        spi_tests::init(&b.spi, 0, 8, TMOD_TX, 2);
        // Forty bytes, one to a word, as `spi_send_data_normal_dma` copies
        // a byte buffer for SPI_TRANS_CHAR.
        let data: Vec<u8> = (0..40u8).map(|i| i.wrapping_mul(37)).collect();
        let words: Vec<u8> = data
            .iter()
            .flat_map(|b| u32::from(*b).to_le_bytes())
            .collect();
        b.rig.fill(RAM, &words);
        b.spi_w(SPI_DMACR, 0x2);
        b.spi_w(SPI_SSIENR, 1);
        b.rig.single(
            4,
            RAM,
            SPI_BASE + SPI_DR0,
            INCREMENT,
            NOCHANGE,
            MSIZE_4,
            WIDTH_32,
            40,
        );
        b.spi_w(SPI_SER, 1);
        let mut spins = 0;
        while b.rig.busy(4) {
            b.run(1);
            spins += 1;
            assert!(spins < 10_000, "the channel finishes");
        }
        while b.spi_r(SPI_SR) & 0x05 != 0x04 {
            b.run(1);
            spins += 1;
        }
        b.spi_w(SPI_SER, 0);
        b.spi_w(SPI_SSIENR, 0);
        let log = b.rec.take();
        assert_eq!(log.first(), Some(&Event::Select(true)));
        assert_eq!(log.last(), Some(&Event::Select(false)));
        let sent: Vec<u8> = log
            .iter()
            .filter_map(|e| match e {
                Event::Word(w, ..) => Some(*w as u8),
                Event::Select(_) => None,
            })
            .collect();
        assert_eq!(sent, data);
        assert_eq!(
            log.iter().filter(|e| matches!(e, Event::Select(_))).count(),
            2,
            "the DMA kept the FIFO fed: one frame"
        );
        // Forty frames of sixteen ticks back to back, give or take the
        // first burst.
        assert!(spins >= 39 * 16, "{spins}");
    }

    #[test]
    fn an_eeprom_read_with_dma_on_both_sides() {
        // `spi_receive_data_standard_dma` on SPI3: four command words out on
        // channel 0, sixteen frames in on channel 1.
        let b = Board::new(3, &[("tx-req", 0), ("rx-req", 1)]);
        b.rig.init();
        spi_tests::init(&b.spi, 0, 8, 3, 2);
        let cmd: Vec<u8> = [0x03u32, 0x00, 0x10, 0x00]
            .iter()
            .flat_map(|w| w.to_le_bytes())
            .collect();
        b.rig.fill(RAM, &cmd);
        b.spi_w(SPI_CTRLR1, 16 - 1);
        b.spi_w(SPI_DMACR, 0x3);
        b.spi_w(SPI_SSIENR, 1);
        b.rig.single(
            1,
            SPI_BASE + SPI_DR0,
            RAM + 0x100,
            NOCHANGE,
            INCREMENT,
            MSIZE_1,
            WIDTH_32,
            16,
        );
        b.rig.single(
            0,
            RAM,
            SPI_BASE + SPI_DR0,
            INCREMENT,
            NOCHANGE,
            MSIZE_4,
            WIDTH_32,
            4,
        );
        // The command is in the FIFO before `ser` starts the transfer.
        b.run(8);
        b.spi_w(SPI_SER, 1);
        let mut spins = 0;
        while b.rig.busy(0) || b.rig.busy(1) {
            b.run(1);
            spins += 1;
            assert!(spins < 10_000, "both channels finish");
        }
        b.spi_w(SPI_SER, 0);
        b.spi_w(SPI_SSIENR, 0);
        assert_eq!(
            b.rec.words()[..4],
            [0x03, 0x00, 0x10, 0x00],
            "the command went first"
        );
        let want: Vec<u32> = (0x44..0x54).collect();
        assert_eq!(b.rig.words(RAM + 0x100, 16), want);
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        let saved = Rig::new();
        saved.init();
        let data: Vec<u8> = (0..=255u8).collect();
        saved.fill(RAM, &data);
        saved.w(ch(5, INTSTATUS_EN), u64::MAX);
        // Bytes packed into words, so the round trip carries a part-filled
        // pack.
        saved.single(
            5,
            RAM,
            RAM + 0x400,
            INCREMENT,
            INCREMENT,
            MSIZE_1,
            WIDTH_8,
            256,
        );
        saved.w(CHEN, 1 << 13);
        let ctl = saved.r(ch(5, CTL));
        saved.w(ch(5, CTL), (ctl & !(7 << 11)) | (WIDTH_32 << 11));
        saved.w(CHEN, (1 << 13) | (1 << 5));
        saved.tick(101);
        let restored = Rig::new();
        restored.fill(RAM, &data);
        restored.fill(RAM + 0x400, &saved.bytes(RAM + 0x400, 256));
        crate::dev::k210::round_trip(&saved.dmac, &restored.dmac);
        let before = *saved.dmac.shared.state.lock();
        let after = *restored.dmac.shared.state.lock();
        assert_eq!(before, after, "identical state");
        assert_eq!(before.ch[5].pack_len, 1);
        assert_eq!(
            Device::next_event_tick(&restored.dmac),
            Device::next_event_tick(&saved.dmac)
        );
        for rig in [&saved, &restored] {
            rig.tick(200);
            assert!(!rig.busy(5));
            assert_eq!(rig.bytes(RAM + 0x400, 256), data);
        }
        Device::reset(&restored.dmac, ResetKind::Cold);
        assert_eq!(restored.r(CFG), 0);
        assert_eq!(restored.r(ch(5, CH_INTSTATUS)), 0);
    }
