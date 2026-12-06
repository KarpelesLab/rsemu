    use super::*;
    use alloc::vec::Vec;

    fn words(bytes: &[u8]) -> Vec<u32> {
        bytes
            .chunks(4)
            .map(|c| u32::from_le_bytes(c.try_into().unwrap()))
            .collect()
    }

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn run(a: &Block<Aes>, block: &[u8]) -> Vec<u8> {
        for w in words(block) {
            a.poke(0x38, w);
        }
        a.poke_n(0x04, 1, START);
        assert_eq!(a.peek_n(0x07, 1) & ENCCMP, ENCCMP);
        let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(a.peek_n(0x07, 1) & ENCCMP, 0, "read out, ENCCMP clears");
        out
    }

    #[test]
    fn fips_197_appendix_c_in_ecb_for_every_key_size() {
        let plain = hex("00112233445566778899aabbccddeeff");
        let key: Vec<u8> = (0u8..32).collect();
        for (size, expect) in [
            (0, "69c4e0d86a7b0430d8cdb78070b4c55a"),
            (1, "dda97ca4864cdfe06eaf70a0ec0d7191"),
            (2, "8ea2b7ca516745bfeafc49904b496089"),
        ] {
            let a = build(&Props::new()).unwrap();
            for (i, w) in words(&key).iter().enumerate() {
                a.poke(0x0c + 4 * i as u32, *w);
            }
            a.poke(0x00, size << 8 | CIPHER | ENABLE);
            assert_eq!(run(&a, &plain), hex(expect), "key size {size}");
            // And back.
            a.poke(0x00, 0);
            a.poke(0x00, size << 8 | ENABLE);
            assert_eq!(run(&a, &hex(expect)), plain);
        }
    }

    #[test]
    fn cbc_chains_from_the_iv_and_auto_start_needs_no_start() {
        // NIST SP 800-38A F.2.1, the first two blocks.
        let key = hex("2b7e151628aed2a6abf7158809cf4f3c");
        let iv = hex("000102030405060708090a0b0c0d0e0f");
        let a = build(&Props::new()).unwrap();
        for (i, w) in words(&key).iter().enumerate() {
            a.poke(0x0c + 4 * i as u32, *w);
        }
        for (i, w) in words(&iv).iter().enumerate() {
            a.poke(0x3c + 4 * i as u32, *w);
        }
        a.poke(0x00, STARTMODE | CIPHER | CBC << 2 | ENABLE);
        for w in words(&hex("6bc1bee22e409f96e93d7e117393172a")) {
            a.poke(0x38, w);
        }
        let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(out, hex("7649abac8119b246cee98e9b12e9197d"));
        for w in words(&hex("ae2d8a571e03ac9c9eb76fac45af8e51")) {
            a.poke(0x38, w);
        }
        let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(out, hex("5086cb9b507219ee95db113a917678b2"));
    }

    #[test]
    fn ctr_counts_the_chaining_register() {
        // NIST SP 800-38A F.5.1, the first two blocks.
        let key = hex("2b7e151628aed2a6abf7158809cf4f3c");
        let ctr = hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
        let a = build(&Props::new()).unwrap();
        for (i, w) in words(&key).iter().enumerate() {
            a.poke(0x0c + 4 * i as u32, *w);
        }
        for (i, w) in words(&ctr).iter().enumerate() {
            a.poke(0x3c + 4 * i as u32, *w);
        }
        a.poke(0x00, CIPHER | CTR << 2 | ENABLE);
        assert_eq!(
            run(&a, &hex("6bc1bee22e409f96e93d7e117393172a")),
            hex("874d6191b620e3261bef6864990db6ce")
        );
        assert_eq!(
            run(&a, &hex("ae2d8a571e03ac9c9eb76fac45af8e51")),
            hex("9806f66b7970fdff8617187bb9fffdff")
        );
    }

    fn key(a: &Block<Aes>, key: &[u8]) {
        for (i, w) in words(key).iter().enumerate() {
            a.poke(0x0c + 4 * i as u32, *w);
        }
    }

    fn iv(a: &Block<Aes>, iv: &[u8]) {
        for (i, w) in words(iv).iter().enumerate() {
            a.poke(0x3c + 4 * i as u32, *w);
        }
    }

    fn reg_bytes(a: &Block<Aes>, base: u32) -> Vec<u8> {
        (0..4).flat_map(|i| a.peek(base + 4 * i).to_le_bytes()).collect()
    }

    /// One GF(2^128) multiplication by HASHKEY, the way §42.6.3.1.2 starts
    /// it: GFMUL set, then START.
    fn gfmul(a: &Block<Aes>, block: &[u8]) {
        for w in words(block) {
            a.poke(0x38, w);
        }
        a.poke_n(0x04, 1, GFMUL);
        a.poke_n(0x04, 1, GFMUL | START);
        assert_eq!(a.peek_n(0x07, 1) & GFMCMP, GFMCMP);
        a.poke_n(0x07, 1, GFMCMP);
    }

    /// The GCM specification's Test Case 4 (McGrew and Viega, the vectors
    /// SP 800-38D points to): AES-128, a 96-bit IV, 20 bytes of AAD and 60
    /// of plaintext, so both the AAD and the last block are partial. Run
    /// through the five steps of §42.6.3.1.
    #[test]
    fn gcm_runs_the_data_sheet_procedure_to_the_specification_tag() {
        let k = hex("feffe9928665731c6d6a8f9467308308");
        let plain = hex(
            "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
             1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39",
        );
        let aad = hex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
        let expect = hex(
            "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e\
             21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091",
        );
        let a = build(&Props::new()).unwrap();
        // 1. The hash key: ECB-encrypt zero with CIPLEN zero.
        a.poke(0x00, CIPHER | ECB << 2 | ENABLE);
        a.poke(0x80, 0);
        key(&a, &k);
        run(&a, &[0; 16]);
        let h = reg_bytes(&a, 0x5c);
        assert_eq!(h, hex("b83b533708bf535d0aa6e52980d53b78"));
        // 2. The AAD, zero-padded, through GHASH.
        a.poke(0x00, 0);
        a.poke(0x00, CIPHER | GCM << 2 | ENABLE);
        key(&a, &k);
        for chunk in aad.chunks(16) {
            let mut b = [0u8; 16];
            b[..chunk.len()].copy_from_slice(chunk);
            gfmul(&a, &b);
        }
        // 3. The plaintext, from J0 + 1, the last block marked EOM.
        a.poke_n(0x04, 1, NEWMSG);
        a.poke(0x80, plain.len() as u32);
        let mut j0 = hex("cafebabefacedbaddecaf888");
        j0.extend_from_slice(&[0, 0, 0, 1]);
        let mut j1 = j0.clone();
        j1[15] = 2;
        iv(&a, &j1);
        let mut cipher = Vec::new();
        let blocks: Vec<&[u8]> = plain.chunks(16).collect();
        for (i, chunk) in blocks.iter().enumerate() {
            let mut b = [0u8; 16];
            b[..chunk.len()].copy_from_slice(chunk);
            for w in words(&b) {
                a.poke(0x38, w);
            }
            let last = if i + 1 == blocks.len() { EOM } else { 0 };
            a.poke_n(0x04, 1, last);
            a.poke_n(0x04, 1, last | START);
            let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
            cipher.extend_from_slice(&out[..chunk.len()]);
        }
        assert_eq!(cipher, expect);
        // The lengths block: [len(A)]64 || [len(C)]64, in bits.
        let mut lens = [0u8; 16];
        lens[..8].copy_from_slice(&(aad.len() as u64 * 8).to_be_bytes());
        lens[8..].copy_from_slice(&(plain.len() as u64 * 8).to_be_bytes());
        gfmul(&a, &lens);
        let s = reg_bytes(&a, 0x6c);
        // 4. The tag: CTR from J0 over GHASH.
        a.poke(0x00, 0);
        a.poke(0x00, CIPHER | CTR << 2 | ENABLE);
        iv(&a, &j0);
        for w in words(&s) {
            a.poke(0x38, w);
        }
        a.poke_n(0x04, 1, NEWMSG | START);
        let tag: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(tag, hex("5bc94fbc3221a5db94fae95ae7121a47"));
    }

    #[test]
    fn a_new_key_clears_ghash_and_xorkey_xors() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x6c, 0x1234_5678);
        a.poke(0x0c, 0xf0f0);
        assert_eq!(a.peek(0x6c), 0);
        a.poke(0x00, XORKEY);
        a.poke(0x0c, 0x0ff0);
        assert_eq!(a.peripheral().state.lock().key[0], 0xff00);
    }

    #[test]
    fn cfb8_takes_a_byte_at_a_time() {
        // NIST SP 800-38A F.3.7, CFB8-AES128.Encrypt, the first 18 bytes.
        let a = build(&Props::new()).unwrap();
        key(&a, &hex("2b7e151628aed2a6abf7158809cf4f3c"));
        iv(&a, &hex("000102030405060708090a0b0c0d0e0f"));
        a.poke(0x00, STARTMODE | CIPHER | 4 << 5 | CFB << 2 | ENABLE);
        let mut out = Vec::new();
        for b in hex("6bc1bee22e409f96e93d7e117393172aae2d") {
            a.poke(0x38, u32::from(b));
            assert_eq!(a.peek_n(0x07, 1) & ENCCMP, ENCCMP);
            out.push(a.peek(0x38) as u8);
            assert_eq!(a.peek_n(0x07, 1) & ENCCMP, 0, "one word read clears it");
        }
        assert_eq!(out, hex("3b79424c9c0dd436bace9e0ed4586a4f32b9"));
    }

    #[test]
    fn ccm_with_lod_is_a_cbc_mac_from_zero() {
        let a = build(&Props::new()).unwrap();
        key(&a, &hex("2b7e151628aed2a6abf7158809cf4f3c"));
        iv(&a, &hex("ffffffffffffffffffffffffffffffff"));
        a.poke(0x00, STARTMODE | LOD | CIPHER | CCM << 2 | ENABLE);
        for w in words(&hex("6bc1bee22e409f96e93d7e117393172a")) {
            a.poke(0x38, w);
        }
        assert_eq!(a.peek_n(0x07, 1) & ENCCMP, ENCCMP);
        // No read: the next write clears the flag.
        for w in words(&hex("ae2d8a571e03ac9c9eb76fac45af8e51")) {
            a.poke(0x38, w);
        }
        let mac: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(mac, hex("b148c17f309ee692287ae57cf12add49"));
    }

    #[test]
    fn the_counter_is_sixteen_bits() {
        let a = build(&Props::new()).unwrap();
        key(&a, &[0; 16]);
        iv(&a, &hex("000000000000000000000000ffffffff"));
        a.poke(0x00, CIPHER | CTR << 2 | ENABLE);
        run(&a, &[0; 16]);
        assert_eq!(&a.peripheral().state.lock().chain[12..], &[0xff, 0xff, 0, 0]);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x0c, 0x1234);
        a.poke(0x00, CBC << 2 | ENABLE);
        a.poke(0x38, 7);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x08, 1), 1);
    }
