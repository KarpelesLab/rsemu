use super::*;
use crate::dev::esp32::testutil::snapshot_round_trip;

#[test]
fn the_pll_reads_calibrated_and_the_rest_stores() {
    let a = AnaCtl::fresh();
    assert_eq!(a.peek(ANA_CONF0), BBPLL_CAL_DONE);
    a.regs.write(ANA_CONF0, 0x0c, !0);
    assert_eq!(a.peek(ANA_CONF0), BBPLL_CAL_DONE | 0x0c);
    a.regs.write(0x44, 0xffff_0000, 0xffff_0000);
    assert_eq!(a.peek(0x44), 0xffff_0000);
    let b = AnaCtl::fresh();
    snapshot_round_trip(&a, &b, CLASS_NAME, STATE_VERSION);
    assert_eq!(b.peek(0x44), 0xffff_0000);
}
