use super::*;

#[test]
fn a_single_slope_wraps_after_top() {
    let s = Slope {
        top: 9,
        max: 0xffff,
        dual: false,
    };
    assert_eq!(s.edge(0, false), 10);
    assert_eq!(s.dist(0, false, 4), Some(4));
    assert_eq!(s.dist(5, false, 4), None, "past it: after the wrap");
    assert_eq!(s.dist(5, false, 0), Some(5), "ZERO at the wrap");
    assert_eq!(s.go(5, false, 5), (0, false, Edge::Wrap));
    assert_eq!(s.dist(3, true, 9), Some(4), "TOP at the underflow");
    assert_eq!(s.go(3, true, 4), (9, true, Edge::Wrap));
    // A TOP lowered under the counter: up to MAX first.
    assert_eq!(s.edge(20, false), 0xffff - 20 + 1);
}

#[test]
fn a_dual_slope_turns_at_both_ends() {
    let s = Slope {
        top: 10,
        max: 0xffff,
        dual: true,
    };
    assert_eq!(s.edge(4, false), 6);
    assert_eq!(s.go(4, false, 6), (10, true, Edge::Top));
    assert_eq!(s.dist(10, true, 3), Some(7));
    assert_eq!(s.go(10, true, 10), (0, false, Edge::Zero));
    assert!(s.settle(10, false), "up at TOP counts down");
    assert!(!s.settle(0, true));
    assert_eq!(s.cycle(), 20);
}
