use super::*;
use crate::dev::esp32::testutil::snapshot_round_trip;

#[test]
fn every_operation_is_done_and_the_caches_idle() {
    let a = Extmem::fresh();
    assert_eq!(a.peek(CACHE_STATE), IDLE);
    assert_eq!(a.peek(DCACHE_CTRL) & 1, 1, "the ROM leaves the dcache on");
    assert_eq!(a.peek(ICACHE_CTRL) & 1, 1, "and the icache");
    a.regs.write(FREEZE_D, 1, !0);
    assert_eq!(a.peek(FREEZE_D) & 4, 4, "frozen");
    a.regs.write(FREEZE_D, 0, !0);
    assert_eq!(a.peek(FREEZE_D) & 4, 0, "thawed");
    a.regs.write(0x028, 1, !0);
    assert_eq!(a.peek(0x028), 1 | (1 << 3), "sync done");
    a.regs.write(0x200, 0x1234, !0);
    assert_eq!(a.peek(0x200), 0x1234);
    let b = Extmem::fresh();
    snapshot_round_trip(&a, &b, CLASS_NAME, STATE_VERSION);
    assert_eq!(b.peek(0x200), 0x1234);
}
