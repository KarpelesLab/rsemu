    use super::*;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    /// FIPS 180-4 / NIST example digests.
    const ABC: [u32; 8] = [
        0xba78_16bf,
        0x8f01_cfea,
        0x4141_40de,
        0x5dae_2223,
        0xb003_61a3,
        0x9617_7a9c,
        0xb410_ff61,
        0xf200_15ad,
    ];
    const TWO_BLOCK_MESSAGE: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    const TWO_BLOCK: [u32; 8] = [
        0x248d_6a61,
        0xd206_38b8,
        0xe5c0_2693,
        0x0c3e_6039,
        0xa33c_e459,
        0x64ff_2167,
        0xf6ec_edd4,
        0x19db_06c1,
    ];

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

    fn sums(dev: &Sha256) -> [u32; 8] {
        core::array::from_fn(|i| read(dev, SUM0 + 4 * i as u64))
    }

    /// What `pico_sha256_finish` appends: 0x80, zeros, the bit length
    /// big-endian, to a whole number of 64-byte blocks.
    fn padded(message: &[u8]) -> Vec<u8> {
        let mut out = message.to_vec();
        out.push(0x80);
        while out.len() % 64 != 56 {
            out.push(0);
        }
        out.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
        out
    }

    /// Feed `message` the way `pico_sha256` does without DMA: start, then
    /// word writes of the buffer as the little-endian CPU loads it.
    fn digest_le_words(dev: &Sha256, message: &[u8]) -> [u32; 8] {
        // sha256_set_bswap(true); sha256_start();
        write(dev, SET + CSR, CSR_BSWAP);
        write(dev, SET + CSR, CSR_START);
        for chunk in padded(message).chunks(4) {
            assert_ne!(read(dev, CSR) & CSR_WDATA_RDY, 0);
            write(dev, WDATA, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_ne!(read(dev, CSR) & CSR_SUM_VLD, 0);
        sums(dev)
    }

    #[test]
    fn reset_values() {
        let dev = Sha256::default();
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_eq!(read(&dev, WDATA), 0);
        assert_eq!(sums(&dev), [0; 8]);
    }

    #[test]
    fn start_loads_the_initial_hash_value() {
        let dev = Sha256::default();
        // The boot ROM's write: BSWAP | DMA_SIZE=2 | SUM_VLD | WDATA_RDY | START.
        write(&dev, CSR, 0x1207);
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_eq!(sums(&dev), H0);
        // A CLR-alias write of START is not a start.
        write(&dev, WDATA, 0);
        write(&dev, CLR + CSR, CSR_START);
        assert_eq!(read(&dev, CSR) & CSR_SUM_VLD, 0);
    }

    #[test]
    fn fips_vectors_with_bswap() {
        let dev = Sha256::default();
        assert_eq!(digest_le_words(&dev, b"abc"), ABC);
        assert_eq!(digest_le_words(&dev, TWO_BLOCK_MESSAGE), TWO_BLOCK);
        // And again: START really does start over.
        assert_eq!(digest_le_words(&dev, b"abc"), ABC);
    }

    #[test]
    fn fips_vectors_without_bswap() {
        let dev = Sha256::default();
        for (message, expect) in [(&b"abc"[..], ABC), (TWO_BLOCK_MESSAGE, TWO_BLOCK)] {
            // sha256_set_bswap(false): preformatted big-endian message words.
            write(&dev, CLR + CSR, CSR_BSWAP);
            write(&dev, SET + CSR, CSR_START);
            assert_eq!(read(&dev, CSR), 0x0206);
            for chunk in padded(message).chunks(4) {
                write(&dev, WDATA, u32::from_be_bytes(chunk.try_into().unwrap()));
            }
            assert_eq!(sums(&dev), expect);
        }
    }

    #[test]
    fn byte_and_halfword_writes_assemble_little_endian() {
        let dev = Sha256::default();
        let data = padded(TWO_BLOCK_MESSAGE);
        for size in [1usize, 2] {
            // sha256_set_dma_size(size): hw_write_masked through the XOR alias.
            let want = (size as u32 - 1) << 8;
            write(&dev, XOR + CSR, (read(&dev, CSR) ^ want) & CSR_DMA_SIZE);
            assert_eq!(read(&dev, CSR) & CSR_DMA_SIZE, want);
            write(&dev, SET + CSR, CSR_START);
            for chunk in data.chunks(size) {
                dev.regs.write(WDATA, chunk, MemAttrs::DEFAULT).unwrap();
            }
            assert_eq!(sums(&dev), TWO_BLOCK, "{size}-byte writes");
            assert_ne!(read(&dev, CSR) & CSR_SUM_VLD, 0);
        }
    }

    #[test]
    fn sum_vld_is_low_while_a_block_is_partly_written() {
        let dev = Sha256::default();
        write(&dev, CSR, 0x1207);
        assert_ne!(read(&dev, CSR) & CSR_SUM_VLD, 0);
        dev.regs.write(WDATA, &[0x61], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&dev, CSR) & CSR_SUM_VLD, 0);
        for _ in 0..3 {
            dev.regs.write(WDATA, &[0], MemAttrs::DEFAULT).unwrap();
        }
        for _ in 0..14 {
            write(&dev, WDATA, 0);
            assert_eq!(read(&dev, CSR) & CSR_SUM_VLD, 0);
            // Mid-block, SUM still shows the last completed state.
            assert_eq!(sums(&dev), H0);
        }
        write(&dev, WDATA, 0);
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_ne!(sums(&dev), H0);
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Sha256::default();
        write(&dev, CSR, 0x1207);
        let mut w = [0u8; 4];
        dev.regs.read(SUM0, &mut w, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(w), H0[0]);
        assert_eq!(
            dev.regs.write(WDATA, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_ne!(read(&dev, CSR) & CSR_SUM_VLD, 0);
    }

    #[test]
    fn a_snapshot_taken_mid_block_round_trips_and_finishes_the_same_hash() {
        let saved = Sha256::default();
        let data = padded(TWO_BLOCK_MESSAGE);
        write(&saved, CLR + CSR, CSR_DMA_SIZE);
        write(&saved, SET + CSR, CSR_START);
        // 64 + 9 bytes: one block digested, two words and a byte pending.
        for byte in &data[..73] {
            saved.regs.write(WDATA, &[*byte], MemAttrs::DEFAULT).unwrap();
        }
        let restored = Sha256::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        for byte in &data[73..] {
            restored
                .regs
                .write(WDATA, &[*byte], MemAttrs::DEFAULT)
                .unwrap();
        }
        assert_eq!(sums(&restored), TWO_BLOCK);
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(*saved.regs.state.lock(), State::POWER_ON);
    }


    #[test]
    fn the_resets_line_clears_the_hash_and_holds_the_block_deaf() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Sha256::default();
        let pin = line::released(&dev);
        assert_eq!(digest_le_words(&dev, b"abc"), ABC);
        write(&dev, CLR + CSR, CSR_BSWAP);
        // Half a word of the next message in the shift register.
        dev.regs.write(WDATA, &[1, 2], MemAttrs::DEFAULT).unwrap();

        // What the boot ROM does first: SET then CLR of RESETS.RESET.SHA256.
        line::set(&pin, true);
        assert_eq!(read(&dev, CSR), 0, "a held block reads zero");
        assert_eq!(sums(&dev), [0; 8]);
        write(&dev, SET + CSR, CSR_START);
        write(&dev, WDATA, 0x6162_6380);
        // A debug write is refused by a live block; a held one drops it too.
        assert!(dev.regs.write(WDATA, &[0; 4], MemAttrs::DEBUG).is_ok());

        line::set(&pin, false);
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_eq!(sums(&dev), [0; 8], "SUM resets to zero, not to H0");
        // And it hashes again, from a clean shift register.
        assert_eq!(digest_le_words(&dev, TWO_BLOCK_MESSAGE), TWO_BLOCK);
    }
