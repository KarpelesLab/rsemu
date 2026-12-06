    use super::*;

    fn ppi() -> Ppi {
        Ppi::new(&Props::new()).unwrap()
    }

    #[test]
    fn channels_match_enabled_events_and_fork() {
        let p = ppi();
        let f = p.fabric();
        f.write(CH, 0x4000_8140, false);
        f.write(CH + 4, 0x4000_6000, false);
        f.write(FORK, 0x4000_6030, false);
        assert!(f.state.lock().targets(0x4000_8140).is_empty(), "disabled");
        f.write(CHENSET, 1, false);
        assert_eq!(f.state.lock().targets(0x4000_8140), [0x4000_6000, 0x4000_6030]);
        // A group's EN and DIS tasks.
        f.write(CHG + 4, 0b11 << 20, false);
        f.write(8, 1, false);
        assert_eq!(f.read(CHEN), 1 | 0b11 << 20);
        assert_eq!(f.state.lock().targets(0x4000_8140).len(), 4, "channels 20 and 21 are fixed");
        f.write(12, 1, false);
        assert_eq!(f.read(CHEN), 1);
        // The pre-programmed channels' end points are not registers.
        f.write(CH + 8 * 20, 0x1234, false);
        assert_eq!(f.state.lock().eep(20), 0x4000_8140);
    }

    #[test]
    fn a_snapshot_round_trips() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let a = ppi();
        a.fabric.write(CHENSET, 0x8000_0003, false);
        a.fabric.write(CH + 8, 0x4000_b140, false);
        a.fabric.write(FORK + 4 * 31, 0x4000_9000, false);
        a.fabric.write(CHG + 20, 7, false);
        let mut shape = MachineShape::new();
        shape.add_device("dev", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        a.save(&mut w.chunk("dev", CLASS_NAME, STATE_VERSION).unwrap()).unwrap();
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader.load("dev", CLASS_NAME, STATE_VERSION, &Migrations::new()).unwrap();
        let b = ppi();
        b.load(&mut chunk.reader()).unwrap();
        let saved = *a.fabric.state.lock();
        assert_eq!(saved, *b.fabric.state.lock());
    }
