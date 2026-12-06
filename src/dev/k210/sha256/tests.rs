    use super::*;
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

    const ABC: &str = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
    const TWO_BLOCK_MESSAGE: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    const TWO_BLOCK: &str = "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1";

    fn hex(bytes: &[u8]) -> alloc::string::String {
        bytes.iter().map(|b| alloc::format!("{b:02x}")).collect()
    }

    fn read(dev: &Sha256, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        dev.regs.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Sha256, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// `sha256_init`: the block count, DMA off, `sha_endian = 1` and
    /// `sha_en = 1` as the read-modify-writes the bitfields compile to.
    fn init(dev: &Sha256, input_len: usize) {
        let cnt = ((input_len + 64 + 8) / 64) as u32;
        write(dev, NUM_REG, (read(dev, NUM_REG) & !0xffff) | cnt);
        write(dev, FUNC1, read(dev, FUNC1) & !FUNC1_DMA_EN);
        write(dev, FUNC0, read(dev, FUNC0) | FUNC0_ENDIAN);
        write(dev, FUNC0, read(dev, FUNC0) | FUNC0_EN);
    }

    /// What `sha256_update` + `sha256_final` put through `sha_data_in1`.
    fn padded(message: &[u8]) -> Vec<u8> {
        let mut out = message.to_vec();
        out.push(0x80);
        while out.len() % 64 != 56 {
            out.push(0);
        }
        out.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
        out
    }

    /// `sha256_hard_calculate`, register for register.
    fn hard_calculate(dev: &Sha256, message: &[u8]) -> [u8; 32] {
        init(dev, message.len());
        for chunk in padded(message).chunks(4) {
            assert_eq!(read(dev, FUNC1) & (1 << 8), 0, "fifo_in_full");
            write(dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_ne!(read(dev, FUNC0) & FUNC0_EN, 0, "done");
        let mut out = [0u8; 32];
        for i in 0..8 {
            let word = read(dev, RESULT0 + 4 * (7 - i as u64));
            out[4 * i..4 * i + 4].copy_from_slice(&word.to_le_bytes());
        }
        out
    }

    #[test]
    fn fips_180_4_vectors_through_the_sdk_sequence() {
        let dev = Sha256::default();
        assert_eq!(hex(&hard_calculate(&dev, b"abc")), ABC);
        assert_eq!(hex(&hard_calculate(&dev, TWO_BLOCK_MESSAGE)), TWO_BLOCK);
        // Again: the second init really does start over.
        assert_eq!(hex(&hard_calculate(&dev, b"abc")), ABC);
        // And a longer, multi-block message against the reference function.
        let long: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
        assert_eq!(hard_calculate(&dev, &long), digest::sha256(&long));
        assert_eq!(hard_calculate(&dev, b""), digest::sha256(b""));
    }

    #[test]
    fn the_done_flag_waits_for_the_counted_blocks() {
        let dev = Sha256::default();
        assert_eq!(read(&dev, FUNC0), 0);
        init(&dev, TWO_BLOCK_MESSAGE.len());
        assert_eq!(read(&dev, NUM_REG) & 0xffff, 2);
        let data = padded(TWO_BLOCK_MESSAGE);
        for chunk in data[..64].chunks(4) {
            write(&dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_eq!(read(&dev, FUNC0) & FUNC0_EN, 0, "one block of two");
        assert_eq!(read(&dev, NUM_REG) >> 16, 1);
        for chunk in data[64..].chunks(4) {
            write(&dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_eq!(read(&dev, FUNC0), FUNC0_EN | FUNC0_ENDIAN);
        // A word too many: dropped, and the overflow flag says so.
        write(&dev, DATA_IN, 0);
        assert_ne!(read(&dev, FUNC0) & FUNC0_OVERFLOW, 0);
    }

    #[derive(Debug, Default)]
    struct Probe(AtomicU32);

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    #[test]
    fn rx_req_asks_for_words_while_a_dma_fed_hash_runs() {
        let dev = Sha256::default();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(RX_REQ_PIN, WireSource::new(wire, id)).unwrap();
        assert_eq!(probe.0.load(Ordering::Relaxed), 0);
        init(&dev, 3);
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "DMA disabled");
        write(&dev, FUNC1, FUNC1_DMA_EN);
        assert_eq!(probe.0.load(Ordering::Relaxed), 1);
        for chunk in padded(b"abc").chunks(4) {
            write(&dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "done: no more wanted");
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Sha256::default();
        init(&dev, 3);
        let before = *dev.regs.state.lock();
        let mut w = [0u8; 4];
        for offset in (0..0x40).step_by(4) {
            dev.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            dev.regs.write(DATA_IN, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn a_snapshot_taken_mid_block_round_trips_and_finishes_the_same_hash() {
        let saved = Sha256::default();
        init(&saved, TWO_BLOCK_MESSAGE.len());
        let data = padded(TWO_BLOCK_MESSAGE);
        // One block digested and three words of the next.
        for chunk in data[..76].chunks(4) {
            write(
                &saved,
                DATA_IN,
                u32::from_le_bytes(chunk.try_into().unwrap()),
            );
        }
        let restored = Sha256::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        for chunk in data[76..].chunks(4) {
            write(
                &restored,
                DATA_IN,
                u32::from_le_bytes(chunk.try_into().unwrap()),
            );
        }
        let mut out = [0u8; 32];
        for i in 0..8 {
            let word = read(&restored, RESULT0 + 4 * (7 - i as u64));
            out[4 * i..4 * i + 4].copy_from_slice(&word.to_le_bytes());
        }
        assert_eq!(hex(&out), TWO_BLOCK);
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(*saved.regs.state.lock(), State::POWER_ON);
    }
