use super::*;
use crate::core::sync::{AtomicU32, Ordering};

#[derive(Default)]
struct Count(AtomicU32);

impl SourceListener for Count {
    fn source_changed(&self) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }
}

#[test]
fn a_listener_hears_a_change_and_not_a_repeat() {
    let source = ClockSource::new(STOPPED);
    let count = Arc::new(Count::default());
    let weak: Weak<dyn SourceListener> = Arc::downgrade(&count) as Weak<dyn SourceListener>;
    source.listen(weak);
    source.publish(Rational::integer(12_000_000));
    source.publish(Rational::integer(12_000_000));
    assert_eq!(count.0.load(Ordering::Relaxed), 1);
    assert_eq!(source.rate(), Rational::integer(12_000_000));
    source.publish(STOPPED);
    assert_eq!(count.0.load(Ordering::Relaxed), 2);
}
