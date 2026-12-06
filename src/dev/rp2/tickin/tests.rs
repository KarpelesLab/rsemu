use super::*;
use crate::core::sync::AtomicU32;

#[derive(Debug, Default)]
struct Toy {
    input: TickInput,
    before: AtomicU32,
    after: AtomicU32,
}

impl Ticked for Toy {
    fn tick_input(&self) -> &TickInput {
        &self.input
    }
    fn before_tick_change(&self) {
        self.before.fetch_add(1, Ordering::Relaxed);
    }
    fn after_tick_change(&self) {
        self.after.fetch_add(1, Ordering::Relaxed);
    }
}

#[test]
fn an_unwired_input_runs_and_a_wired_one_follows_the_wire() {
    let toy = Arc::new(Toy::default());
    assert!(toy.input.running());
    assert!(sink(&toy, "clock", &[]).is_none());

    let ids = crate::core::wire::WireIdAllocator::new();
    let id = ids.alloc();
    let pin = sink(&toy, ENABLE_PIN, &[id]).expect("enable");
    assert!(!toy.input.running(), "a drawn wire starts low");
    assert_eq!(toy.before.load(Ordering::Relaxed), 1);

    pin.sink.set_level(id, pin.line, Level::High);
    assert!(toy.input.running());
    pin.sink.set_level(id, pin.line, Level::High);
    assert_eq!(toy.after.load(Ordering::Relaxed), 2, "no edge, no call");
    pin.sink.set_level(id, pin.line, Level::Low);
    assert!(!toy.input.running());
    assert_eq!(toy.before.load(Ordering::Relaxed), 3);
}
