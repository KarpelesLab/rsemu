use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicBool;
use crate::core::wire::{Wire, WireIdAllocator, WireSink};

fn peek(d: &Lptim, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    d.regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn debug_peek(d: &Lptim, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    d.regs.read(offset, &mut word, MemAttrs::DEBUG).unwrap();
    u32::from_le_bytes(word)
}

fn poke(d: &Lptim, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// The level the interrupt line was last driven to.
#[derive(Debug, Default)]
struct Probe {
    high: AtomicBool,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

fn watch(d: &Lptim) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, IRQ_PIN, WireSource::new(wire, id)).expect("the irq pin");
    probe
}

/// What the issue's bootloader leaves LPTIM1 doing, plus an `ARR`.
fn start(d: &Lptim, arr: u32) {
    poke(d, ICR, ISR_UE);
    poke(d, CR, CR_ENABLE | CR_CNTSTRT);
    poke(d, CCR1, 16_000);
    poke(d, ARR, arr);
}

#[test]
fn reset_values() {
    let d = Lptim::default();
    assert_eq!(peek(&d, ARR), 1, "LPTIM_ARR resets to 1");
    for off in [ISR, DIER, CFGR, CR, CCR1, CNT, CFGR2, RCR, CCMR1, CCR2] {
        assert_eq!(peek(&d, off), 0, "{off:#x}");
    }
}

#[test]
fn the_counter_runs_on_the_kernel_clock_and_raises_the_ok_and_compare_flags() {
    let d = Lptim::default();
    start(&d, 0xffff);
    assert_eq!(
        peek(&d, ISR) & (ISR_CMP1OK | ISR_ARROK),
        0,
        "not landed yet"
    );
    d.advance_to(SYNC_TICKS);
    assert_eq!(
        peek(&d, ISR) & (ISR_CMP1OK | ISR_ARROK),
        ISR_CMP1OK | ISR_ARROK
    );
    assert_eq!(peek(&d, CNT), 3);
    d.advance_to(15_999);
    assert_eq!(peek(&d, ISR) & ISR_CC1IF, 0);
    d.advance_to(16_000);
    assert_eq!(peek(&d, CNT), 16_000);
    assert_ne!(peek(&d, ISR) & ISR_CC1IF, 0, "CNT reached CCR1");
    poke(&d, ICR, ISR_CC1IF | ISR_CMP1OK | ISR_ARROK);
    assert_eq!(peek(&d, ISR), 0);
    // Past ARR: ARRM and, with RCR = 0, an update event every period; and
    // the next period reaches CCR1 again.
    d.advance_to(0x1_0000 + 16_000);
    assert_eq!(peek(&d, CNT), 16_000);
    assert_eq!(
        peek(&d, ISR) & (ISR_ARRM | ISR_UE | ISR_CC1IF),
        ISR_ARRM | ISR_UE | ISR_CC1IF
    );
}

#[test]
fn the_prescaler_divides_and_a_stopped_or_disabled_timer_does_not_count() {
    let d = Lptim::default();
    poke(&d, CFGR, 2 << 9); // PRESC = /4
    poke(&d, CR, CR_ENABLE);
    d.advance_to(100);
    assert_eq!(peek(&d, CNT), 0, "enabled but not started");
    poke(&d, ARR, 0xffff);
    poke(&d, CR, CR_ENABLE | CR_CNTSTRT);
    d.advance_to(100 + 4 * 25 + 3);
    assert_eq!(peek(&d, CNT), 25);
    poke(&d, CR, 0);
    assert_eq!(peek(&d, CNT), 0, "disabling resets the counter");
    d.advance_to(1000);
    assert_eq!(peek(&d, CNT), 0);
}

#[test]
fn the_repetition_counter_spaces_update_events() {
    let d = Lptim::default();
    poke(&d, CR, CR_ENABLE);
    poke(&d, ARR, 9);
    poke(&d, RCR, 2);
    poke(&d, CR, CR_ENABLE | CR_CNTSTRT);
    // Arrivals at ARR after 9, 19 and 29 increments; the third is the
    // update event.
    d.advance_to(8);
    assert_eq!(peek(&d, ISR) & ISR_ARRM, 0);
    d.advance_to(9);
    assert_eq!(peek(&d, ISR) & (ISR_ARRM | ISR_UE), ISR_ARRM);
    d.advance_to(28);
    assert_eq!(peek(&d, ISR) & ISR_UE, 0);
    d.advance_to(29);
    assert_ne!(peek(&d, ISR) & ISR_UE, 0, "the third arrival");
    assert_ne!(peek(&d, ISR) & ISR_REPOK, 0);
}

#[test]
fn one_shot_stops_at_the_update_event() {
    let d = Lptim::default();
    poke(&d, CR, CR_ENABLE);
    poke(&d, ARR, 99);
    poke(&d, CR, CR_ENABLE | CR_SNGSTRT);
    d.advance_to(1_000);
    assert_eq!(peek(&d, CNT), 99, "stopped at ARR");
    assert_ne!(peek(&d, ISR) & ISR_UE, 0);
    poke(&d, ICR, ISR_MASK);
    poke(&d, CR, CR_ENABLE | CR_SNGSTRT);
    d.advance_to(1_050);
    assert_eq!(peek(&d, CNT), 49, "a second shot, through zero");
}

#[test]
fn rstare_and_countrst_zero_the_counter_but_a_debug_read_does_not() {
    let d = Lptim::default();
    start(&d, 0xffff);
    poke(&d, CR, CR_ENABLE | CR_RSTARE);
    d.advance_to(500);
    assert_eq!(debug_peek(&d, CNT), 500);
    assert_eq!(debug_peek(&d, CNT), 500);
    assert_eq!(peek(&d, CNT), 500);
    assert_eq!(peek(&d, CNT), 0, "reset after read");
    d.advance_to(600);
    poke(&d, CR, CR_ENABLE | CR_COUNTRST);
    assert_eq!(debug_peek(&d, CNT), 0);
}

#[test]
fn preload_waits_for_the_update_event() {
    let d = Lptim::default();
    poke(&d, CFGR, CFGR_PRELOAD);
    poke(&d, CR, CR_ENABLE);
    poke(&d, ARR, 99); // stopped: takes effect at once
    poke(&d, CR, CR_ENABLE | CR_CNTSTRT);
    d.advance_to(10);
    poke(&d, ARR, 9);
    assert_eq!(peek(&d, ARR), 99, "held until the update event");
    d.advance_to(99);
    assert_eq!(peek(&d, ARR), 9, "transferred at the update event");
    assert_eq!(peek(&d, CNT), 99, "CNT still reads the old ARR");
    d.advance_to(100);
    assert_eq!(peek(&d, CNT), 0, "and wraps from it to zero");
    d.advance_to(109);
    assert_eq!(peek(&d, CNT), 9);
    d.advance_to(110);
    assert_eq!(peek(&d, CNT), 0, "the new period");
}

#[test]
fn the_interrupt_line_follows_isr_and_dier_on_the_tick() {
    let d = Lptim::default();
    let irq = watch(&d);
    poke(&d, CR, CR_ENABLE);
    poke(&d, DIER, ISR_CC1IF);
    poke(&d, CCR1, 40);
    poke(&d, ARR, 0xffff);
    poke(&d, CR, CR_ENABLE | CR_CNTSTRT);
    assert_eq!(d.next_event_tick(), Some(SYNC_TICKS), "a write landing");
    d.advance_to(SYNC_TICKS);
    assert_ne!(peek(&d, ISR) & ISR_DIEROK, 0);
    assert_eq!(d.next_event_tick(), Some(40), "CNT reaching CCR1");
    d.advance_to(39);
    assert!(!irq.high.load(Ordering::Relaxed));
    d.advance_to(40);
    assert!(irq.high.load(Ordering::Relaxed));
    poke(&d, ICR, ISR_CC1IF);
    assert!(!irq.high.load(Ordering::Relaxed));
    // CC1IE clear: no event is published for the compare.
    poke(&d, DIER, 0);
    d.advance_to(50);
    assert_eq!(d.next_event_tick(), None);
}

#[test]
fn an_ungated_timer_reads_zero_ignores_writes_and_stands_still() {
    let d = Lptim::default();
    start(&d, 0xffff);
    d.advance_to(100);
    d.set_clock_enable(false);
    assert_eq!(peek(&d, CNT), 0, "not readable");
    poke(&d, ICR, ISR_MASK);
    d.advance_to(1_000);
    d.set_clock_enable(true);
    assert_eq!(peek(&d, CNT), 100, "it did not count while ungated");
    assert_ne!(peek(&d, ISR) & ISR_ARROK, 0, "the ICR write was lost");
}

/// One increment at a time: the oracle `State::count` is checked against.
fn naive(s: &mut State, k: u64) {
    for _ in 0..k {
        if s.mode == MODE_OFF {
            return;
        }
        let next = if s.wrap_next || s.cnt == s.arr {
            0
        } else {
            (s.cnt + 1) & 0xffff
        };
        s.wrap_next = false;
        s.cnt = next;
        for (i, flag) in [ISR_CC1IF, ISR_CC2IF].into_iter().enumerate() {
            if next == s.ccr[i] {
                s.isr |= flag;
            }
        }
        if next == s.arr {
            s.arrive();
        }
    }
}

#[test]
fn whole_period_counting_agrees_with_one_increment_at_a_time() {
    let mut seed = 0x1234_5678u32;
    let mut rand = |n: u32| {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed % n
    };
    for _ in 0..3_000 {
        let arr = [1, 2, 7, 50, 0xffff][rand(5) as usize];
        let mut s = State {
            enable: true,
            mode: if rand(4) == 0 {
                MODE_SINGLE
            } else {
                MODE_CONTINUOUS
            },
            arr,
            ccr: [rand(arr + 3), rand(arr + 3)],
            rcr: rand(4),
            cnt: if rand(5) == 0 {
                rand(0x1_0000)
            } else {
                rand(arr + 1)
            },
            ..State::default()
        };
        s.rep = rand(s.rcr + 1);
        if rand(3) == 0 {
            s.arr_pre = Some(rand(60) + 1);
        }
        let k = u64::from(rand(400));
        let mut fast = s;
        let mut slow = s;
        fast.count(k);
        naive(&mut slow, k);
        assert_eq!(fast, slow, "from {s:?}, {k} increments");
    }
}

#[test]
fn a_long_catch_up_costs_whole_periods_not_ticks() {
    let d = Lptim::default();
    poke(&d, CR, CR_ENABLE);
    poke(&d, ARR, 1);
    poke(&d, RCR, 3);
    poke(&d, CR, CR_ENABLE | CR_CNTSTRT);
    // A thousand seconds at 16 MHz, in one step.
    d.advance_to(16_000_000_000 + 1);
    assert_eq!(d.counter(), 1);
    assert_ne!(d.isr() & (ISR_ARRM | ISR_UE), 0);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Lptim::default();
    poke(&saved, CFGR, CFGR_PRELOAD | (1 << 9));
    start(&saved, 0x7fff);
    poke(&saved, RCR, 5);
    saved.advance_to(1_234);
    poke(&saved, ARR, 0x1234);
    poke(&saved, DIER, ISR_UE);

    let mut shape = MachineShape::new();
    shape.add_device("lptim", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("lptim", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Lptim::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("lptim", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let state = |d: &Lptim| *d.regs.state.lock();
    assert_eq!(state(&restored), state(&saved));
    assert_eq!(restored.next_event_tick(), saved.next_event_tick());
    saved.advance_to(200_000);
    restored.advance_to(200_000);
    assert_eq!(state(&restored), state(&saved));
}

#[test]
fn new_refuses_an_unknown_property() {
    use crate::core::props::Value;
    assert!(Lptim::new(&Props::new()).is_ok());
    assert!(Lptim::new(&Props::new().with("variant", Value::from("l4"))).is_err());
}
