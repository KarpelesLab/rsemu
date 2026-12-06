    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RequesterId};
    use crate::dev::nrf52::ecb::tests::ram_space;
    use alloc::sync::Arc;

    // Bluetooth Core Specification v5.4, Vol 6 Part C, §1 "Encryption sample
    // data", values "(MSO to LSO)" unless marked:
    //
    //   SK = 99AD1B5226A37E3E058E3B8E27C2C666
    //   IV = 0x24:0xAB:0xDC:0xBA:0xBE:0xBA:0xAF:0xDE   (LSO to MSO)
    //
    // and §1.2 "Derivation of the MIC and encrypted data" ("All B/X/A/S values
    // below follow the notation: LSbyte to MSbyte"), Central to Peripheral:
    //
    //   LL_START_ENC_RSP1, packet 0:
    //     B0 = 49000000008024ABDCBABEBAAFDE0001
    //     clear 0F 01 06, transmitted 0F 05 9F CD A7 F4 48
    //   LL_DATA1, packet 1:
    //     B0 = 49010000008024ABDCBABEBAAFDE001B
    //     clear 0E 1B 17 00 63 64 65 66 67 68 69 6A 6B 6C 6D 6E 6F 70 71
    //           31 32 33 34 35 36 37 38 39 30
    //     transmitted 0E 1F 7A 70 D6 64 15 22 6D F2 6B 17 83 9A 06 04 05 59
    //           6B D6 56 4F 79 6B 5B 9C E6 FF 32 F7 5A 6D 33
    //
    // B0's octets 1–13 are the nonce, which is how the direction bit (0x80 in
    // octet 5, Central to Peripheral) and the counter are read off it.
    const SK: [u8; 16] = [
        0x99, 0xad, 0x1b, 0x52, 0x26, 0xa3, 0x7e, 0x3e, 0x05, 0x8e, 0x3b, 0x8e, 0x27, 0xc2, 0xc6,
        0x66,
    ];
    const IV: [u8; 8] = [0x24, 0xab, 0xdc, 0xba, 0xbe, 0xba, 0xaf, 0xde];
    const DATA1_CLEAR: [u8; 27] = [
        0x17, 0x00, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x6b, 0x6c, 0x6d, 0x6e, 0x6f,
        0x70, 0x71, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x30,
    ];
    const DATA1_SENT: [u8; 31] = [
        0x7a, 0x70, 0xd6, 0x64, 0x15, 0x22, 0x6d, 0xf2, 0x6b, 0x17, 0x83, 0x9a, 0x06, 0x04, 0x05,
        0x59, 0x6b, 0xd6, 0x56, 0x4f, 0x79, 0x6b, 0x5b, 0x9c, 0xe6, 0xff, 0x32, 0xf7, 0x5a, 0x6d,
        0x33,
    ];

    const CNF: u64 = 0x2000_0000;
    const IN: u64 = 0x2000_0100;
    const OUT: u64 = 0x2000_0200;
    const SCRATCH: u64 = 0x2000_0300;

    fn put(space: &AddressSpace, at: u64, bytes: &[u8]) {
        space.write_bytes(at, bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u64, len: usize) -> Vec<u8> {
        let mut b = alloc::vec![0u8; len];
        space.read_bytes(at, &mut b, MemAttrs::DEFAULT).unwrap();
        b
    }

    /// The PS's data structure for `counter`, Central to Peripheral.
    fn cnf(counter: u64) -> Vec<u8> {
        let mut c = SK.to_vec();
        c.extend_from_slice(&counter.to_le_bytes()[..5]);
        c.extend_from_slice(&[0, 0, 0]);
        c.push(1); // direction
        c.extend_from_slice(&IV);
        c
    }

    fn ccm() -> (Block<Ccm>, Arc<AddressSpace>) {
        let space = ram_space();
        let c = build(&Props::new()).unwrap();
        c.attach_bus(&space, RequesterId(1));
        c.poke(ENABLE, ENABLE_CCM);
        c.poke(SCRATCHPTR, SCRATCH as u32);
        c.poke(INPTR, IN as u32);
        c.poke(OUTPTR, OUT as u32);
        c.poke(CNFPTR, CNF as u32);
        (c, space)
    }

    #[test]
    fn the_nonce_is_b0s_middle() {
        // B0 = 49 | 010000008024ABDCBABEBAAFDE | 001B for packet 1.
        let n = nonce(&cnf(1));
        assert_eq!(
            n,
            [0x01, 0, 0, 0, 0x80, 0x24, 0xab, 0xdc, 0xba, 0xbe, 0xba, 0xaf, 0xde]
        );
    }

    #[test]
    fn core_spec_sample_data_encrypts_through_the_shortcut() {
        let (c, space) = ccm();
        // Packet 1: LL_DATA1, header 0x0E, 27 bytes.
        put(&space, CNF, &cnf(1));
        let mut packet = alloc::vec![0x0e, 0x1b, 0x00];
        packet.extend_from_slice(&DATA1_CLEAR);
        put(&space, IN, &packet);
        c.poke(MODE, 0); // encryption, 1 Mbit, default length
        c.poke(0x200, 1); // ENDKSGEN_CRYPT
        c.poke(KSGEN, 1);
        assert_eq!(c.peek(ENDKSGEN), 1);
        assert_eq!(c.peek(ENDCRYPT), 1, "the shortcut ran CRYPT");
        let out = get(&space, OUT, 3 + 31);
        assert_eq!(out[..3], [0x0e, 0x1f, 0x00], "LENGTH grew by the MIC");
        assert_eq!(out[3..], DATA1_SENT);

        // Packet 0: LL_START_ENC_RSP1, one byte, with KSGEN and CRYPT apart.
        put(&space, CNF, &cnf(0));
        put(&space, IN, &[0x0f, 0x01, 0x00, 0x06]);
        c.poke(0x200, 0);
        c.poke(KSGEN, 1);
        c.poke(CRYPT, 1);
        assert_eq!(get(&space, OUT, 8), [0x0f, 0x05, 0x00, 0x9f, 0xcd, 0xa7, 0xf4, 0x48]);
    }

    #[test]
    fn core_spec_sample_data_decrypts_and_a_bad_mic_is_reported() {
        let (c, space) = ccm();
        put(&space, CNF, &cnf(1));
        let mut packet = alloc::vec![0x0e, 0x1f, 0x00];
        packet.extend_from_slice(&DATA1_SENT);
        put(&space, IN, &packet);
        c.poke(MODE, MODE_DECRYPT);
        c.poke(KSGEN, 1);
        c.poke(CRYPT, 1);
        assert_eq!(c.peek(STATUS), 1, "MICSTATUS: CheckPassed");
        let out = get(&space, OUT, 30);
        assert_eq!(out[..3], [0x0e, 0x1b, 0x00]);
        assert_eq!(out[3..], DATA1_CLEAR);

        // One bit of the MIC flipped.
        packet[3 + 30] ^= 1;
        put(&space, IN, &packet);
        c.poke(CRYPT, 1);
        assert_eq!(c.peek(STATUS), 0, "MICSTATUS: CheckFailed");

        // LENGTH 1..4 cannot hold a MIC; LENGTH 0 always passes.
        put(&space, IN, &[0x0e, 0x03, 0x00, 1, 2, 3]);
        c.poke(CRYPT, 1);
        assert_eq!(c.peek(STATUS), 0);
        put(&space, IN, &[0x01, 0x00, 0x00]);
        c.poke(CRYPT, 1);
        assert_eq!(c.peek(STATUS), 1);
        assert_eq!(get(&space, OUT, 3), [0x01, 0x00, 0x00]);
    }

    #[test]
    fn a_disabled_block_ignores_its_tasks_and_crypt_needs_a_key_stream() {
        let (c, space) = ccm();
        put(&space, CNF, &cnf(1));
        put(&space, IN, &[0x0e, 0x01, 0x00, 0x42]);
        c.poke(ENABLE, 0);
        c.poke(KSGEN, 1);
        assert_eq!(c.peek(ENDKSGEN), 0);
        c.poke(ENABLE, ENABLE_CCM);
        c.poke(CRYPT, 1);
        assert_eq!(c.peek(ENDCRYPT), 0);
        assert_eq!(c.peek(ERROR), 1, "no key-stream yet");
    }

    #[test]
    fn the_aar_resolves_against_the_irk_list() {
        // ah(IRK, 0x708194) = 0x0DFBAA for IRK ec0234a3 57c8ad05 341010a6
        // 0a397d9b (MSO first): checked against an AES implementation
        // independent of purecrypto (Python's `cryptography`), with `ah` as
        // Vol 3 Part H §2.2.2 defines it.
        let irk = [
            0xec, 0x02, 0x34, 0xa3, 0x57, 0xc8, 0xad, 0x05, 0x34, 0x10, 0x10, 0xa6, 0x0a, 0x39,
            0x7d, 0x9b,
        ];
        assert_eq!(ah(&irk, 0x70_8194), 0x0d_fbaa);
        let space = ram_space();
        let a = build(&Props::new()).unwrap();
        a.attach_bus(&space, RequesterId(1));
        a.poke(ENABLE, ENABLE_AAR);
        // Three IRKs, the matching one last.
        let mut irks = alloc::vec![0x11u8; 32];
        irks.extend_from_slice(&irk);
        put(&space, CNF, &irks);
        // S0, L, S1, then the address LSB first: hash, prand.
        put(&space, IN, &[0x40, 0x06, 0x00, 0xaa, 0xfb, 0x0d, 0x94, 0x81, 0x70]);
        a.poke(MODE, 3); // NIRK
        a.poke(CNFPTR, CNF as u32); // IRKPTR
        a.poke(OUTPTR, IN as u32); // ADDRPTR
        a.poke(SCRATCHPTR, SCRATCH as u32);
        a.poke(KSGEN, 1); // START
        assert_eq!(a.peek(RESOLVED), 1);
        assert_eq!(a.peek(NOTRESOLVED), 0);
        assert_eq!(a.peek(AAR_END), 1);
        assert_eq!(a.peek(STATUS), 2);
        // Two IRKs only: the third is never tried.
        a.poke(RESOLVED, 0);
        a.poke(AAR_END, 0);
        a.poke(MODE, 2);
        a.poke(KSGEN, 1);
        assert_eq!(a.peek(RESOLVED), 0);
        assert_eq!(a.peek(NOTRESOLVED), 1);
        assert_eq!(a.peek(AAR_END), 1);
        // The AAR has no ENDKSGEN_CRYPT: END must not start a CRYPT.
        a.poke(0x200, 1);
        a.poke(KSGEN, 1);
        assert_eq!(a.peek(ENDCRYPT), 0, "RESOLVED stays clear: no CRYPT ran");
    }

    #[test]
    fn a_snapshot_round_trips_with_a_key_stream() {
        let (c, space) = ccm();
        put(&space, CNF, &cnf(7));
        c.poke(MODE, MODE_DECRYPT | MODE_EXTENDED);
        c.poke(MAXPACKETSIZE, 0x40);
        c.poke(KSGEN, 1);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&c, &b);
        assert_eq!(b.peripheral().regs.lock().session.unwrap().max, 0x40);
    }
