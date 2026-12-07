use super::*;

use crate::core::hosts::HostObjects;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator};

fn tsc() -> Tsc {
    Tsc::build(&Config::default())
}

fn peek(dev: &Tsc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    dev.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read");
    u32::from_le_bytes(buf)
}

fn peek_debug(dev: &Tsc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    dev.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read");
    u32::from_le_bytes(buf)
}

fn poke(dev: &Tsc, offset: u64, value: u32) {
    dev.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write");
}

fn tick(dev: &Tsc, ticks: u64) {
    let now = Device::current_tick(dev);
    Device::advance_to(dev, now + ticks);
}

/// Run until the acquisition ends; how many ticks that took.
fn run_out(dev: &Tsc) -> u64 {
    let start = Device::current_tick(dev);
    let end = Device::next_event_tick(dev).expect("an acquisition is running");
    Device::advance_to(dev, end);
    end - start
}

#[derive(Debug, Default)]
struct Probe {
    high: AtomicU32,
}

impl Probe {
    fn is_high(&self) -> bool {
        self.high.load(Ordering::Relaxed) != 0
    }
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

fn watch_irq(dev: &Tsc) -> (Arc<Wire>, Arc<Probe>) {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(dev, IRQ_PIN, WireSource::new(Arc::clone(&wire), id)).unwrap();
    (wire, sink)
}

/// `CR` as a firmware sets it up: `CTPH = CTPL = 1` (two PGCLK each),
/// `PGPSC = /4`, `MCV = 16383`, enabled.
const CR_SETUP: u32 = (1 << 28) | (1 << 24) | (2 << 12) | (6 << 5) | CR_TSCE;

/// One group: G1_IO4 the sampling capacitor, G1_IO1 the channel.
fn one_group(dev: &Tsc) {
    poke(dev, IOSCR, 1 << channel(1, 4));
    poke(dev, IOCCR, 1 << channel(1, 1));
    poke(dev, IOGCSR, 1);
    poke(dev, CR, CR_SETUP);
}

#[test]
fn the_registers_reset_to_table_178() {
    let t = tsc();
    for (offset, want) in [
        (CR, 0),
        (IER, 0),
        (ICR, 0),
        (ISR, 0),
        (IOHCR, IOHCR_RESET),
        (0x14, 0),
        (IOASCR, 0),
        (IOSCR, 0),
        (IOCCR, 0),
        (IOGCSR, 0),
    ] {
        assert_eq!(peek(&t, offset), want, "offset {offset:#x}");
    }
    for g in 0..8 {
        assert_eq!(peek(&t, IOG1CR + 4 * g), 0, "IOG{}CR", g + 1);
    }
    // Reserved CR bits 11:8 are not stored, GxS is read-only, the counters
    // are read-only.
    poke(&t, CR, !CR_START & !CR_TSCE);
    assert_eq!(peek(&t, CR), CR_MASK & !CR_START & !CR_TSCE);
    poke(&t, IOGCSR, 0xffff_ffff);
    assert_eq!(peek(&t, IOGCSR), 0xff);
    poke(&t, IOG1CR, 0x1234);
    assert_eq!(peek(&t, IOG1CR), 0);
    poke(&t, IER, 0xffff_ffff);
    assert_eq!(peek(&t, IER), EVENTS);
}

#[test]
fn a_seven_group_part_stores_seven_groups() {
    let t = Tsc::build(&Config {
        groups: 7,
        ..Config::default()
    });
    poke(&t, IOGCSR, 0xff);
    assert_eq!(peek(&t, IOGCSR), 0x7f);
    poke(&t, IOCCR, 0xffff_ffff);
    assert_eq!(peek(&t, IOCCR), 0x0fff_ffff);
    poke(&t, IOHCR, 0);
    assert_eq!(
        peek(&t, IOHCR),
        0xf000_0000,
        "reserved bits keep their reset value"
    );
}

#[test]
fn one_group_counts_the_baseline_and_ends_with_eoaf() {
    let t = tsc();
    one_group(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    assert!(t.busy());
    assert_eq!(peek(&t, ISR), 0);
    assert_eq!(peek(&t, CR) & CR_START, CR_START);
    // Timing: per transfer (1+1)·4 + 1 + (1+1)·4 + 1 = 18 HCLK.
    assert_eq!(run_out(&t), u64::from(DEFAULT_BASELINE) * 18);
    assert_eq!(peek(&t, ISR), EOA);
    assert_eq!(peek(&t, IOG1CR), DEFAULT_BASELINE);
    assert_eq!(peek(&t, IOGCSR), 0x0001_0001, "G1S");
    assert_eq!(peek(&t, CR) & CR_START, 0, "START clears");
    // A new acquisition clears GxS and the counters.
    poke(&t, CR, CR_SETUP | CR_START);
    assert_eq!(peek(&t, IOGCSR), 1);
    assert_eq!(peek(&t, IOG1CR), 0);
}

#[test]
fn the_duration_follows_the_pulse_generator() {
    let t = tsc();
    one_group(&t);
    // PGPSC = /32, CTPH = 4 (5 PGCLK), CTPL = 2 (3 PGCLK); spread spectrum
    // SSD = 9 on SSCLK = HCLK / 2: a mean stretch of (9+1)·2/2 = 10.
    let cr = (4 << 28) | (2 << 24) | (9 << 17) | CR_SSE | CR_SSPSC | (5 << 12) | (6 << 5);
    poke(&t, CR, cr | CR_TSCE | CR_START);
    let per = 5 * 32 + 10 + 1 + 3 * 32 + 1;
    assert_eq!(run_out(&t), u64::from(DEFAULT_BASELINE) * per);
}

#[test]
fn a_touched_channel_counts_lower() {
    let t = tsc();
    one_group(&t);
    t.electrodes().set_touched(channel(1, 1), true);
    poke(&t, CR, CR_SETUP | CR_START);
    let ticks = run_out(&t);
    assert_eq!(peek(&t, IOG1CR), DEFAULT_BASELINE - DEFAULT_TOUCH_DELTA);
    assert_eq!(
        ticks,
        u64::from(DEFAULT_BASELINE - DEFAULT_TOUCH_DELTA) * 18
    );
    // Half a finger, half the drop.
    t.electrodes().set_level(channel(1, 1), FULL_TOUCH / 2);
    poke(&t, CR, CR_SETUP | CR_START);
    run_out(&t);
    assert_eq!(peek(&t, IOG1CR), DEFAULT_BASELINE - DEFAULT_TOUCH_DELTA / 2);
    // A touch on a channel the acquisition does not select changes nothing.
    t.electrodes().set_level(channel(1, 1), 0);
    t.electrodes().set_touched(channel(1, 2), true);
    poke(&t, CR, CR_SETUP | CR_START);
    run_out(&t);
    assert_eq!(peek(&t, IOG1CR), DEFAULT_BASELINE);
}

#[test]
fn groups_run_in_parallel_and_the_slowest_sets_the_length() {
    let t = tsc();
    // G1 (cap IO4, channel IO1), G2 (cap IO4, channel IO2), G4 (cap IO4,
    // channels IO1 and IO2 together).
    poke(
        &t,
        IOSCR,
        (1 << channel(1, 4)) | (1 << channel(2, 4)) | (1 << channel(4, 4)),
    );
    poke(
        &t,
        IOCCR,
        (1 << channel(1, 1)) | (1 << channel(2, 2)) | (1 << channel(4, 1)) | (1 << channel(4, 2)),
    );
    poke(&t, IOGCSR, 0b1011);
    t.electrodes().set_touched(channel(2, 2), true);
    poke(&t, CR, CR_SETUP | CR_START);
    assert_eq!(run_out(&t), u64::from(DEFAULT_BASELINE) * 18);
    assert_eq!(peek(&t, IOG1CR), DEFAULT_BASELINE);
    assert_eq!(peek(&t, IOG1CR + 4), DEFAULT_BASELINE - DEFAULT_TOUCH_DELTA);
    assert_eq!(peek(&t, IOG1CR + 8), 0, "G3 is not enabled");
    assert_eq!(
        peek(&t, IOG1CR + 12),
        DEFAULT_BASELINE / 2,
        "two in parallel"
    );
    assert_eq!(peek(&t, IOGCSR), 0x000b_000b);
    assert_eq!(peek(&t, ISR), EOA);
}

#[test]
fn reaching_mcv_sets_mcef_and_eoaf_and_stops_there() {
    let t = tsc();
    poke(&t, IOSCR, (1 << channel(1, 4)) | (1 << channel(2, 4)));
    poke(&t, IOCCR, 1 << channel(1, 1));
    // G1 counts 1000; G2 has no channel and never crosses V_IH.
    poke(&t, IOGCSR, 0b11);
    poke(&t, IER, EOA | MCE);
    let (_wire, irq) = watch_irq(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    assert_eq!(run_out(&t), 16383 * 18, "stopped at the max count");
    assert_eq!(peek(&t, ISR), EOA | MCE);
    assert!(irq.is_high());
    assert_eq!(peek(&t, IOG1CR), DEFAULT_BASELINE);
    assert_eq!(peek(&t, IOG1CR + 4), 16383);
    assert_eq!(peek(&t, IOGCSR) >> 16, 0b01, "G2S stays clear");

    // MCV = 255 below the baseline: the channel's own group errors.
    poke(&t, ICR, EOA | MCE);
    assert!(!irq.is_high());
    poke(&t, IOGCSR, 0b01);
    poke(&t, CR, (CR_SETUP & !(7 << 5)) | CR_START);
    assert_eq!(run_out(&t), 255 * 18);
    assert_eq!(peek(&t, ISR), EOA | MCE);
    assert_eq!(peek(&t, IOG1CR), 255);
    assert_eq!(peek(&t, IOGCSR) >> 16, 0);
}

#[test]
fn the_interrupt_follows_ier_and_icr() {
    let t = tsc();
    let (_wire, irq) = watch_irq(&t);
    one_group(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    run_out(&t);
    assert_eq!(peek(&t, ISR), EOA);
    assert!(!irq.is_high(), "EOAIE clear");
    poke(&t, IER, MCE);
    assert!(!irq.is_high(), "MCEIE alone does not see EOAF");
    poke(&t, IER, EOA);
    assert!(irq.is_high(), "enabling over a standing flag raises it");
    assert_eq!(t.irq_level(), Level::High);
    poke(&t, ICR, MCE);
    assert!(irq.is_high());
    poke(&t, ICR, EOA);
    assert!(!irq.is_high());
    assert_eq!(peek(&t, ISR), 0);
    assert_eq!(peek(&t, ICR), 0, "ICR reads zero");
}

#[test]
fn clearing_start_cancels_and_disabled_drops_start() {
    let t = tsc();
    one_group(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    tick(&t, 10);
    poke(&t, CR, CR_SETUP);
    assert!(!t.busy());
    assert_eq!(Device::next_event_tick(&t), None);
    tick(&t, 100_000);
    assert_eq!(peek(&t, ISR), 0, "no flag on a cancel");

    poke(&t, CR, (CR_SETUP & !CR_TSCE) | CR_START);
    assert_eq!(peek(&t, CR) & CR_START, 0, "START needs TSCE");
    assert!(!t.busy());

    // Rewriting START while one runs does not restart it.
    poke(&t, CR, CR_SETUP | CR_START);
    tick(&t, 100);
    let end = Device::next_event_tick(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    assert_eq!(Device::next_event_tick(&t), end);
}

#[test]
fn synchronized_mode_waits_for_the_sync_pin() {
    let t = tsc();
    one_group(&t);
    let ids = WireIdAllocator::new();
    let src = ids.alloc();
    let pin = Device::sink(&t, SYNC_PIN, &[src]).expect("a sync input");
    // Falling edge (SYNCPOL clear).
    pin.sink.set_level(src, 0, Level::High);
    poke(&t, CR, CR_SETUP | CR_AM | CR_START);
    assert!(!t.busy(), "armed, waiting");
    pin.sink.set_level(src, 0, Level::Low);
    assert!(t.busy(), "the falling edge started it");
    run_out(&t);
    assert_eq!(peek(&t, ISR), EOA);
    // Rising edge and high level: already high starts at once.
    poke(&t, ICR, EOA);
    pin.sink.set_level(src, 0, Level::High);
    poke(&t, CR, CR_SETUP | CR_AM | CR_SYNCPOL | CR_START);
    assert!(t.busy());
}

#[test]
fn a_gated_block_reads_zero_and_stands_still() {
    let t = tsc();
    one_group(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    let end = Device::next_event_tick(&t).unwrap();
    t.regs.gate.set_enable(false);
    assert_eq!(peek(&t, CR), 0);
    assert_eq!(Device::next_event_tick(&t), None);
    tick(&t, 1_000_000);
    t.regs.gate.set_enable(true);
    assert_eq!(peek(&t, ISR), 0, "nothing ended with the clock off");
    assert_eq!(Device::next_event_tick(&t), Some(end + 1_000_000));
    t.regs.gate_reset();
    assert_eq!(peek(&t, CR), 0);
    assert_eq!(peek(&t, IOHCR), IOHCR_RESET);
}

#[test]
fn a_debug_access_changes_nothing() {
    let t = tsc();
    one_group(&t);
    poke(&t, CR, CR_SETUP | CR_START);
    run_out(&t);
    assert_eq!(peek_debug(&t, ISR), EOA);
    let mut buf = [0u8; 4];
    assert!(
        t.regs
            .write(ICR, &EOA.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert!(
        t.regs
            .write(CR, &(CR_SETUP | CR_START).to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    t.regs.read(ISR, &mut buf, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(buf), EOA);
    assert!(!t.busy());
    // Storage takes a debug write.
    t.regs
        .write(IER, &MCE.to_le_bytes(), MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(peek(&t, IER), MCE);
}

#[test]
fn keys_touch_their_electrodes_and_share_them() {
    let keys = parse_keys("1=G1_IO1+G2_IO1, 2=g1_io1+G2_IO2, #=G4_IO1+G2_IO3").unwrap();
    assert_eq!(keys.len(), 3);
    assert_eq!(
        keys[2].channels,
        (1 << channel(4, 1)) | (1 << channel(2, 3))
    );
    let e = Electrodes::new();
    e.configure(keys).unwrap();
    assert!(e.press("1", true));
    assert!(e.press("2", true));
    assert_eq!(e.level(channel(1, 1)), FULL_TOUCH);
    assert!(e.press("1", false));
    assert_eq!(
        e.level(channel(1, 1)),
        FULL_TOUCH,
        "key 2 still holds the row"
    );
    assert_eq!(e.level(channel(2, 1)), 0);
    assert_eq!(e.level(channel(2, 2)), FULL_TOUCH);
    assert!(!e.press("9", true));
    assert_eq!(e.key_names(), ["1", "2", "#"]);

    for bad in ["1", "=G1_IO1", "1=G9_IO1", "1=G1_IO5", "1=G1_IO1,1=G1_IO2"] {
        assert!(parse_keys(bad).is_err(), "{bad}");
    }
    assert_eq!(parse_channel("G8_IO4"), Some(31));
    assert_eq!(channel_name(31), "G8_IO4");
}

#[test]
fn the_port_is_shared_and_recorded_payloads_land() {
    let hosts = Arc::new(HostObjects::new());
    let props = Props::new()
        .with("keys", Value::from("a=G1_IO1+G2_IO1"))
        .with_hosts(Arc::clone(&hosts));
    let dev = Tsc::new(&props).unwrap();
    let e = touch::open(&hosts, DEFAULT_PORT).unwrap();
    assert!(Arc::ptr_eq(&e, dev.electrodes()));
    let sink = touch::sink(&e);
    sink.deliver(&touch::level(channel(3, 2) as u8, 700));
    sink.deliver(&touch::key(0, true));
    assert_eq!(e.level(channel(3, 2)), 700);
    assert!(e.key_held(0));
    assert_eq!(e.level(channel(2, 1)), FULL_TOUCH);
    // Unknown operations and channels past the end are dropped.
    sink.deliver(&[7, 0, 1, 0, 0, 40, 1, 0, 1]);
    assert_eq!(e.level(0), FULL_TOUCH);
    // A second TSC on the same port must agree on the keys.
    let other = Props::new()
        .with("keys", Value::from("b=G1_IO1"))
        .with_hosts(Arc::clone(&hosts));
    assert!(Tsc::new(&other).is_err());
    let same = Props::new()
        .with("keys", Value::from("a=G1_IO1+G2_IO1"))
        .with_hosts(hosts);
    assert!(Tsc::new(&same).is_ok());
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = tsc();
    saved
        .electrodes()
        .configure(parse_keys("k=G1_IO1").unwrap())
        .unwrap();
    one_group(&saved);
    poke(&saved, IER, EOA);
    saved.electrodes().set_level(channel(3, 3), 333);
    saved.electrodes().set_key(0, true);
    poke(&saved, CR, CR_SETUP | CR_START);
    tick(&saved, 7);

    let mut shape = MachineShape::new();
    shape.add_device("tsc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tsc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = tsc();
    restored
        .electrodes()
        .configure(parse_keys("k=G1_IO1").unwrap())
        .unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tsc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let a = *saved.regs.state.lock();
    let b = *restored.regs.state.lock();
    assert_eq!(a, b);
    assert_eq!(saved.electrodes().levels(), restored.electrodes().levels());
    assert!(restored.electrodes().key_held(0));
    let words = REGISTER_BYTES / 4;
    let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert_eq!(
        Device::next_event_tick(&saved),
        Device::next_event_tick(&restored)
    );
    run_out(&saved);
    run_out(&restored);
    let a = *saved.regs.state.lock();
    let b = *restored.regs.state.lock();
    assert_eq!(a, b);
    assert_eq!(
        peek(&restored, IOG1CR),
        DEFAULT_BASELINE - DEFAULT_TOUCH_DELTA
    );
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
    assert!(Tsc::new(&Props::new().with("groups", Value::from(9u64))).is_err());
    assert!(Tsc::new(&Props::new().with("keys", Value::from("x"))).is_err());
    assert!(Tsc::new(&Props::new().with("touch_delta", Value::from(1u64))).is_err());

    let schema = schema();
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert_eq!(
        schema.port_named(SYNC_PIN).map(|p| p.dir),
        Some(PortDir::In)
    );
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    assert!(schema.port_named(gate::RESET_PIN).is_some());
    let t = tsc();
    assert!(Device::region(&t, "").is_some());
    assert!(Device::is_lazy(&t));
}
