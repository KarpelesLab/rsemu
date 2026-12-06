use super::*;
use crate::dev::esp32::testutil::snapshot_round_trip;

#[test]
fn reads_draw_a_reproducible_stream_and_a_debug_read_does_not() {
    let a = Rng::with_seed(7);
    let b = Rng::with_seed(7);
    let peek = a.regs.read(0, true);
    let first = a.regs.read(0, false);
    assert_eq!(peek, first);
    assert_ne!(a.regs.read(0, false), first);
    assert_eq!(b.regs.read(0, false), first);
    let restored = Rng::with_seed(99);
    snapshot_round_trip(&a, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.regs.read(0, false), a.regs.read(0, false));
}
