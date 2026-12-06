    use super::*;

    #[test]
    fn a_measurement_reads_quarter_degrees() {
        let t = build(&Props::new().with("celsius", -3i64)).unwrap();
        assert_eq!(t.peek(CAL), 0x326);
        t.poke(START, 1);
        assert_eq!(t.peek(DATARDY), 1);
        assert_eq!(t.peek(TEMP) as i32, -12);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&t, &b);
    }
