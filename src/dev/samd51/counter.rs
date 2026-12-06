//! The counting engine the TC and the TCC share: where a counter goes next,
//! and how far away a value is.
//!
//! Both blocks count the same way (DS60001507N §48.6.2.5 and §49.6.2.4): up
//! from ZERO to TOP and round, or down from TOP to ZERO and round —
//! *single slope* — and the TCC adds the *dual slope* of its `DSxxx`
//! waveforms (§49.6.2.5.6), up from ZERO to TOP and back down again, the
//! direction turning at each end. A block moves its counter by whole
//! *segments*: from where it stands to the next **edge** — the wrap of a
//! single slope (the overflow or underflow), or the turn at TOP or ZERO of a
//! dual slope — and never past one in a single move, so that what happens at
//! an edge (the overflow flag, the buffer update, a one-shot stop) is done by
//! the block between two moves. Within a segment the counter is monotonic,
//! which is what makes [`Slope::dist`] a subtraction.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).

/// What a move ended on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Edge {
    /// Not an edge: the counter stopped inside a segment.
    None,
    /// A single slope's wrap: up past TOP (or MAX) to ZERO, or down past
    /// ZERO to TOP.
    Wrap,
    /// A dual slope reached TOP and now counts down.
    Top,
    /// A dual slope reached ZERO (or wrapped there from MAX, counting up
    /// past a TOP that was lowered under it) and now counts up.
    Zero,
}

/// The shape of a counter's range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Slope {
    /// TOP.
    pub(crate) top: u64,
    /// The counter's largest value.
    pub(crate) max: u64,
    /// Dual slope.
    pub(crate) dual: bool,
}

impl Slope {
    /// Counts from `(c, down)` to the next edge; at least one.
    #[must_use]
    pub(crate) fn edge(&self, c: u64, down: bool) -> u64 {
        let (top, max) = (self.top, self.max);
        if self.dual {
            if top == 0 {
                1
            } else if down {
                c.max(1)
            } else if c < top {
                top - c
            } else {
                max - c + 1
            }
        } else if down {
            c + 1
        } else if c <= top {
            top - c + 1
        } else {
            max - c + 1
        }
    }

    /// Counts from `(c, down)` until the counter next equals `v`, if it does
    /// before or at the next edge. A single slope's wrap lands on ZERO
    /// counting up and on TOP counting down, so those values are reached at
    /// the wrap.
    #[must_use]
    pub(crate) fn dist(&self, c: u64, down: bool, v: u64) -> Option<u64> {
        let (top, max) = (self.top, self.max);
        let edge = self.edge(c, down);
        let d = if self.dual {
            if top == 0 {
                return (v == 0).then_some(1);
            }
            if down {
                if v < c {
                    c - v
                } else {
                    return None;
                }
            } else if c < top {
                if v > c && v <= top {
                    v - c
                } else {
                    return None;
                }
            } else if v > c && v <= max {
                v - c
            } else if v == 0 {
                edge
            } else {
                return None;
            }
        } else if down {
            if v < c {
                c - v
            } else if v == top {
                edge
            } else {
                return None;
            }
        } else if v > c && (v <= top || c > top) {
            v - c
        } else if v == 0 {
            edge
        } else {
            return None;
        };
        (d <= edge).then_some(d)
    }

    /// Move `d` counts from `(c, down)`, `d` at most [`Slope::edge`]: where
    /// the counter lands, which way it then counts, and the edge it landed
    /// on.
    #[must_use]
    pub(crate) fn go(&self, c: u64, down: bool, d: u64) -> (u64, bool, Edge) {
        let edge = self.edge(c, down);
        debug_assert!(d <= edge, "a move never passes an edge");
        if d < edge {
            return (if down { c - d } else { c + d }, down, Edge::None);
        }
        if self.dual {
            if self.top == 0 || down || c >= self.top {
                (0, false, Edge::Zero)
            } else {
                (self.top, true, Edge::Top)
            }
        } else if down {
            (self.top, true, Edge::Wrap)
        } else {
            (0, false, Edge::Wrap)
        }
    }

    /// A dual slope standing at an end turns there: up at TOP is down, down
    /// at ZERO is up. What a write of `COUNT`, `PER` or the mode leaves.
    #[must_use]
    pub(crate) fn settle(&self, c: u64, down: bool) -> bool {
        if !self.dual {
            return down;
        }
        if down && c == 0 {
            false
        } else if !down && c == self.top && self.top > 0 {
            true
        } else {
            down
        }
    }

    /// Counts in one whole cycle: edge to the same edge again.
    #[must_use]
    pub(crate) fn cycle(&self) -> u64 {
        if self.dual {
            (2 * self.top).max(1)
        } else {
            self.top + 1
        }
    }
}

#[cfg(test)]
mod tests {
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
}
