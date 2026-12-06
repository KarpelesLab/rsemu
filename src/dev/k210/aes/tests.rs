    use super::*;

    fn unhex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn read(dev: &Aes, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        dev.regs.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Aes, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn le(bytes: &[u8]) -> u32 {
        u32::from_le_bytes(bytes.try_into().unwrap())
    }

    /// `aes_init`, register for register.
    fn init(dev: &Aes, key: &[u8], iv: &[u8], aad: &[u8], mode: u32, decrypt: bool, len: usize) {
        let padded = if mode == 2 {
            len
        } else {
            len.div_ceil(16) * 16
        };
        write(dev, ENDIAN, read(dev, ENDIAN) | 1);
        for i in 0..key.len() / 4 {
            let word = le(&key[key.len() - 4 * i - 4..key.len() - 4 * i]);
            if i < 4 {
                write(dev, KEY0 + 4 * i as u64, word);
            } else {
                write(dev, KEY_EXT0 + 4 * (i - 4) as u64, word);
            }
        }
        for i in 0..iv.len() / 4 {
            write(
                dev,
                IV0 + 4 * i as u64,
                le(&iv[iv.len() - 4 * i - 4..iv.len() - 4 * i]),
            );
        }
        let kmode = (key.len() / 8 - 2) as u32;
        let ctl = read(dev, MODE_CTL);
        write(dev, MODE_CTL, (ctl & !(3 << 3)) | (kmode << 3));
        let ctl = read(dev, MODE_CTL);
        write(dev, MODE_CTL, (ctl & !7) | mode);
        write(dev, ENCRYPT_SEL, u32::from(decrypt));
        write(dev, AAD_NUM, (aad.len() as u32).wrapping_sub(1));
        write(dev, PC_NUM, (padded as u32).wrapping_sub(1));
        write(dev, AES_EN, read(dev, AES_EN) | 1);
        if mode == 2 {
            for chunk in aad.chunks(4) {
                let mut word = [0u8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                assert_eq!(read(dev, DATA_IN_FLAG), 1);
                write(dev, AAD_DATA, u32::from_le_bytes(word));
            }
        }
    }

    /// `aes_process`: at most 80 bytes in, then everything out.
    fn process(dev: &Aes, input: &[u8], mode: u32) -> Vec<u8> {
        let mut out = Vec::new();
        for piece in input.chunks(80) {
            let mut words = 0;
            for chunk in piece.chunks(4) {
                let mut word = [0u8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                assert_eq!(read(dev, DATA_IN_FLAG), 1);
                write(dev, TEXT_DATA, u32::from_le_bytes(word));
                words += 1;
            }
            if mode != 2 {
                while words % 4 != 0 {
                    write(dev, TEXT_DATA, 0);
                    words += 1;
                }
            }
            for _ in 0..words {
                assert_eq!(read(dev, DATA_OUT_FLAG), 1);
                out.extend_from_slice(&read(dev, OUT_DATA).to_le_bytes());
            }
        }
        out.truncate(input.len().div_ceil(16) * 16);
        if mode == 2 {
            out.truncate(input.len());
        }
        out
    }

    /// `gcm_get_tag`, including its check.
    fn get_tag(dev: &Aes) -> (Vec<u8>, u32) {
        let mut tag = Vec::new();
        for i in (0..4).rev() {
            tag.extend_from_slice(&read(dev, OUT_TAG0 + 4 * i).to_be_bytes());
        }
        assert_eq!(read(dev, TAG_IN_FLAG), 1);
        for k in 0..4 {
            write(
                dev,
                IN_TAG0 + 4 * k as u64,
                le(&tag[4 * (3 - k)..4 * (3 - k) + 4]),
            );
        }
        let chk = read(dev, TAG_CHK);
        write(dev, TAG_CLEAR, 0);
        (tag, chk)
    }

    fn run(key: &str, iv: &str, mode: u32, decrypt: bool, input: &str) -> Vec<u8> {
        let dev = Aes::default();
        let input = unhex(input);
        init(
            &dev,
            &unhex(key),
            &unhex(iv),
            &[],
            mode,
            decrypt,
            input.len(),
        );
        let out = process(&dev, &input, mode);
        assert_eq!(read(&dev, FINISH), 1);
        out
    }

    #[test]
    fn fips_197_appendix_c() {
        let pt = "00112233445566778899aabbccddeeff";
        for (key, ct) in [
            (
                "000102030405060708090a0b0c0d0e0f",
                "69c4e0d86a7b0430d8cdb78070b4c55a",
            ),
            (
                "000102030405060708090a0b0c0d0e0f1011121314151617",
                "dda97ca4864cdfe06eaf70a0ec0d7191",
            ),
            (
                "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f",
                "8ea2b7ca516745bfeafc49904b496089",
            ),
        ] {
            assert_eq!(run(key, "", 0, false, pt), unhex(ct), "encrypt, {key}");
            assert_eq!(run(key, "", 0, true, ct), unhex(pt), "decrypt, {key}");
        }
    }

    const SP_PT: &str = "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51\
                         30c81c46a35ce411e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710";
    const KEY128: &str = "2b7e151628aed2a6abf7158809cf4f3c";
    const KEY256: &str = "603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4";
    const IV: &str = "000102030405060708090a0b0c0d0e0f";

    #[test]
    fn sp_800_38a_ecb_and_cbc() {
        for (key, mode, iv, ct) in [
            (
                KEY128,
                0,
                "",
                "3ad77bb40d7a3660a89ecaf32466ef97f5d3d58503b9699de785895a96fdbaaf\
                 43b1cd7f598ece23881b00e3ed0306887b0c785e27e8ad3f8223207104725dd4",
            ),
            (
                KEY256,
                0,
                "",
                "f3eed1bdb5d2a03c064b5a7e3db181f8591ccb10d410ed26dc5ba74a31362870\
                 b6ed21b99ca6f4f9f153e7b1beafed1d23304b7a39f9f3ff067d8d8f9e24ecc7",
            ),
            (
                KEY128,
                1,
                IV,
                "7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2\
                 73bed6b8e3c1743b7116e69e222295163ff1caa1681fac09120eca307586e1a7",
            ),
            (
                KEY256,
                1,
                IV,
                "f58c4c04d6e5f1ba779eabfb5f7bfbd69cfc4e967edb808d679f777bc6702c7d\
                 39f23369a9d9bacfa530e26304231461b2eb05e2c39be9fcda6c19078c6a9d1b",
            ),
        ] {
            assert_eq!(run(key, iv, mode, false, SP_PT), unhex(ct), "{key} {mode}");
            assert_eq!(run(key, iv, mode, true, ct), unhex(SP_PT), "{key} {mode}");
        }
    }

    /// The GCM specification's test cases (McGrew and Viega, *The
    /// Galois/Counter Mode of Operation*, which SP 800-38D cites).
    #[test]
    fn gcm_test_cases() {
        let p4 = "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
                  1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39";
        let a4 = "feedfacedeadbeeffeedfacedeadbeefabaddad2";
        for (key, iv, aad, pt, ct, tag) in [
            // Test case 1: nothing at all.
            (
                "00000000000000000000000000000000",
                "000000000000000000000000",
                "",
                "",
                "",
                "58e2fccefa7e3061367f1d57a4e7455a",
            ),
            // Test case 2: one zero block.
            (
                "00000000000000000000000000000000",
                "000000000000000000000000",
                "",
                "00000000000000000000000000000000",
                "0388dace60b6a392f328c2b971b2fe78",
                "ab6e47d42cec13bdf53a67b21257bddf",
            ),
            // Test case 4: AAD, and a text that ends mid-word.
            (
                "feffe9928665731c6d6a8f9467308308",
                "cafebabefacedbaddecaf888",
                a4,
                p4,
                "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e\
                 21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091",
                "5bc94fbc3221a5db94fae95ae7121a47",
            ),
            // Test case 16: the same with AES-256.
            (
                "feffe9928665731c6d6a8f9467308308feffe9928665731c6d6a8f9467308308",
                "cafebabefacedbaddecaf888",
                a4,
                p4,
                "522dc1f099567d07f47f37a32a84427d643a8cdcbfe5c0c97598a2bd2555d1aa\
                 8cb08e48590dbb3da7b08b1056828838c5f61e6393ba7a0abcc9f662",
                "76fc6ece0f4e1768cddf8853bb2d551b",
            ),
        ] {
            for decrypt in [false, true] {
                let dev = Aes::default();
                let (input, want) = if decrypt { (ct, pt) } else { (pt, ct) };
                let input = unhex(input);
                init(
                    &dev,
                    &unhex(key),
                    &unhex(iv),
                    &unhex(aad),
                    2,
                    decrypt,
                    input.len(),
                );
                assert_eq!(process(&dev, &input, 2), unhex(want), "{key} {decrypt}");
                assert_eq!(read(&dev, FINISH), 1);
                let (got, chk) = get_tag(&dev);
                assert_eq!(got, unhex(tag), "tag, {key} {decrypt}");
                assert_eq!(chk, 2, "the SDK's self-check passes");
                assert_eq!(read(&dev, TAG_CHK), 0, "tag_clear");
            }
        }
    }

    #[test]
    fn a_wrong_tag_fails_the_check() {
        let dev = Aes::default();
        init(&dev, &[0; 16], &[0; 12], &[], 2, true, 16);
        process(&dev, &[0; 16], 2);
        for k in 0..4 {
            write(&dev, IN_TAG0 + 4 * k, 0x1234_5678);
        }
        assert_eq!(read(&dev, TAG_CHK), 1);
    }

    #[test]
    fn req_asks_for_a_burst_of_output() {
        use crate::core::sync::{AtomicU32, Ordering};
        use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

        #[derive(Debug, Default)]
        struct Probe(AtomicU32);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
            }
        }
        let dev = Aes::default();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(REQ_PIN, WireSource::new(wire, id)).unwrap();
        let key = unhex(KEY128);
        init(&dev, &key, &[], &[], 0, false, 32);
        write(&dev, DMA_SEL, 1);
        let pt = unhex(SP_PT);
        for chunk in pt[..12].chunks(4) {
            write(&dev, TEXT_DATA, le(chunk));
        }
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "no block yet");
        write(&dev, TEXT_DATA, le(&pt[12..16]));
        assert_eq!(probe.0.load(Ordering::Relaxed), 1, "a block waiting");
        for _ in 0..4 {
            read(&dev, OUT_DATA);
        }
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "drained");
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Aes::default();
        init(&dev, &unhex(KEY128), &[], &[], 0, false, 16);
        for chunk in unhex(SP_PT)[..16].chunks(4) {
            write(&dev, TEXT_DATA, le(chunk));
        }
        let before = dev.regs.state.lock().clone();
        let mut w = [0u8; 4];
        for offset in (0..0x100).step_by(4) {
            dev.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            dev.regs.write(TEXT_DATA, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(dev.regs.state.lock().clone(), before);
        assert_eq!(read(&dev, OUT_DATA), le(&unhex("3ad77bb4")));
    }

    #[test]
    fn a_block_never_programmed_round_trips() {
        // The state a board snapshot finds it in when firmware never touched
        // it: no key loaded, so a key length of zero.
        let saved = Aes::default();
        let restored = Aes::default();
        crate::dev::k210::round_trip(&saved, &restored);
    }

    #[test]
    fn a_snapshot_mid_gcm_round_trips_and_finishes_the_same() {
        let saved = Aes::default();
        let key = unhex("feffe9928665731c6d6a8f9467308308");
        let pt = unhex(
            "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
             1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39",
        );
        let aad = unhex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
        init(
            &saved,
            &key,
            &unhex("cafebabefacedbaddecaf888"),
            &aad,
            2,
            false,
            pt.len(),
        );
        // A block and a word in, one block's output read.
        for chunk in pt[..20].chunks(4) {
            write(&saved, TEXT_DATA, le(chunk));
        }
        read(&saved, OUT_DATA);
        let restored = Aes::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.regs.state.lock().clone();
        assert_eq!(before, restored.regs.state.lock().clone());
        for chunk in pt[20..].chunks(4) {
            let mut word = [0u8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            write(&restored, TEXT_DATA, u32::from_le_bytes(word));
        }
        let (tag, _) = get_tag(&restored);
        assert_eq!(tag, unhex("5bc94fbc3221a5db94fae95ae7121a47"));
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(saved.regs.state.lock().clone(), State::default());
    }
