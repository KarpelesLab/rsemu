    use super::*;

    fn word(ops: &dyn MemOps, offset: u64) -> u32 {
        let mut w = [0xaau8; 4];
        ops.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    #[test]
    fn the_fifo_is_held_flushed_at_reset_and_never_overflows() {
        let dev = Coresight::default();
        let ops = Aliased(Arc::clone(&dev.trace));
        assert_eq!(word(&ops, CTRL_STATUS), 1);
        // Start capturing: the CLR alias on FLUSH.
        ops.write(0x3000, &1u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&ops, CTRL_STATUS), 0);
        assert_eq!(word(&ops, 4), 0, "nothing is ever captured");
        // Acknowledging an overflow that never happened leaves it clear.
        ops.write(0, &3u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&ops, CTRL_STATUS), 1);
        dev.reset(ResetKind::Cold);
        assert_eq!(word(&ops, CTRL_STATUS), 1);
    }

    #[test]
    fn the_debug_window_reads_zero_and_ignores_writes() {
        let window = Window;
        for offset in [0u64, 0x2000, 0x8004, DEBUG_BYTES - 4] {
            window.write(offset, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
            assert_eq!(word(&window, offset), 0);
        }
    }

    #[test]
    fn a_snapshot_round_trips() {
        let saved = Coresight::default();
        saved.trace.flush.store(0, Ordering::Relaxed);
        let restored = Coresight::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(restored.trace.flush.load(Ordering::Relaxed), 0);
    }
