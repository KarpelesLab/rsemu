use super::*;

#[test]
fn reset_clears_the_enables_and_leaves_the_page_size() {
    let mut regs = Regs040 {
        tcr: tcr::E | tcr::P,
        itt: [ttr::E; 2],
        dtt: [ttr::E; 2],
        ..Regs040::RESET
    };
    regs.reset_pin();
    assert!(!regs.enabled());
    // §3.6.1: "RSTI does not affect the P-bit of the TCR."
    assert_eq!(regs.tcr, tcr::P);
    assert_eq!(regs.itt, [0; 2]);
    assert_eq!(regs.dtt, [0; 2]);
}
