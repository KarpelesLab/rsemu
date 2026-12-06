    use super::*;

    #[test]
    fn polynomial_arithmetic() {
        // (x + 1)² = x² + 1; (x³ + 1) / (x + 1) = x² + x + 1, remainder 0.
        assert_eq!(mul(&N::from_u64(3), &N::from_u64(3)), N::from_u64(5));
        assert_eq!(divrem(&N::from_u64(9), &N::from_u64(3)), (N::from_u64(7), N::zero()));
        // In GF(2⁸) mod the AES polynomial, {53}·{CA} = {01} (FIPS 197 §4.2).
        let m = N::from_u64(0x11b);
        assert_eq!(mulmod(&N::from_u64(0x53), &N::from_u64(0xca), &m), N::from_u64(1));
        assert_eq!(invmod(&N::from_u64(0x53), &m), Some(N::from_u64(0xca)));
        assert_eq!(invmod(&N::zero(), &m), None);
    }
