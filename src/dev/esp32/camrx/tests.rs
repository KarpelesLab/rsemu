use super::*;

fn frame(lines: usize, samples: usize, h: u32, v: u32) -> Arc<DvpFrame> {
    let lines = (0..lines)
        .map(|l| (0..samples).map(|s| (l * 16 + s) as u16).collect())
        .collect();
    Arc::new(DvpFrame::new(DvpTiming::new(h, v), 8, lines, false))
}

#[test]
fn lines_fall_due_at_their_data_ends_and_the_next_frame_after_the_blanking() {
    let f = frame(2, 4, 6, 3);
    let mut t = Timeline::new();
    t.start(Some(&f));
    assert_eq!(t.next_due(), 30, "one vertical blanking: 3 lines of 10");
    assert_eq!(t.take(29), None);
    assert_eq!(t.take(100), Some(Due::Begin));
    assert!(!t.begin(Some(Arc::clone(&f))));
    assert_eq!(t.ticks, 30);
    assert_eq!(t.next_due(), 34);
    assert_eq!(
        t.take(100),
        Some(Due::Line {
            index: 0,
            last: false
        })
    );
    assert_eq!(
        t.take(100),
        Some(Due::Line {
            index: 1,
            last: true
        })
    );
    assert_eq!(t.ticks, 44);
    assert_eq!(t.next_due(), 80, "(2 + 3) lines of 10 after 30");
    assert_eq!(t.line(1).unwrap().0, &[16, 17, 18, 19]);
    let mut bytes = Vec::new();
    t.save(&mut bytes).unwrap();
    let back = Timeline::load(&mut crate::core::state::SliceSource::new(&bytes)).unwrap();
    assert_eq!(back.next_due(), t.next_due());
    assert_eq!(back.run.unwrap().frame, t.run.unwrap().frame);
}
