    use super::*;
    use crate::core::space::MemOps;

    #[test]
    fn it_reads_zero_through_every_alias_whatever_was_written() {
        let ops = Aliased(Arc::new(Registers));
        for alias in [0u64, 0x1000, 0x2000, 0x3000] {
            ops.write(alias + 0x4c, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
            let mut word = [0xaau8; 4];
            ops.read(alias + 0x4c, &mut word, MemAttrs::DEFAULT).unwrap();
            assert_eq!(word, [0; 4]);
        }
    }

    #[test]
    fn a_snapshot_round_trips() {
        crate::dev::rp2::round_trip(&Absent::default(), &Absent::default());
    }
