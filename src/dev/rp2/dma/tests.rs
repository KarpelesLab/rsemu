//! Tests for the RP2350 DMA controller.

use super::*;

use crate::core::space::{MemOps, RamStore};
use crate::core::wire::{Wire, WireIdAllocator};
use crate::dev::rp2::tickin::probe::watch;

const RAM: u64 = 0x2000_0000;
const RAM_LEN: u64 = 0x1000;
/// Where the controller's own registers sit, as on the chip.
const DMA_BASE: u64 = 0x5000_0000;

const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

const READ_ADDR: u64 = 0x00;
const WRITE_ADDR: u64 = 0x04;
const TRANS_COUNT: u64 = 0x08;
const CTRL_TRIG: u64 = 0x0c;
const AL1_CTRL: u64 = 0x10;
const AL1_TRANS_COUNT_TRIG: u64 = 0x1c;
const AL2_WRITE_ADDR_TRIG: u64 = 0x2c;
const AL3_READ_ADDR_TRIG: u64 = 0x3c;

const INTE0: u64 = 0x404;
const INTF0: u64 = 0x408;
const INTS0: u64 = 0x40c;
const INTE1: u64 = 0x414;
const INTS1: u64 = 0x41c;

const INCR: u32 = CTRL_INCR_READ | CTRL_INCR_WRITE;

const fn ch(n: u64, reg: u64) -> u64 {
    n * CHANNEL_BYTES + reg
}

/// A `CTRL` word: enabled, `size` as `DATA_SIZE`, paced by `treq`, chaining
/// to `chain`.
const fn ctrl(size: u32, treq: u32, chain: u32) -> u32 {
    CTRL_EN | (size << 2) | (treq << 17) | (chain << 13)
}

/// A controller with a page of RAM under it and its own registers on the bus.
struct Rig {
    dma: Dma,
    space: Arc<AddressSpace>,
}

impl Rig {
    fn new() -> Rig {
        Rig::with(Dma::default())
    }

    fn with(dma: Dma) -> Rig {
        let space = Arc::new(AddressSpace::new("mem", 32));
        {
            let mut topo = space.topology();
            topo.map(
                Arc::new(Region::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                RAM,
            )
            .expect("maps");
            topo.map(dma.region("").expect("a region"), DMA_BASE)
                .expect("maps");
        }
        dma.attach_bus(&space, RequesterId::ANONYMOUS);
        Rig { dma, space }
    }

    fn w(&self, offset: u64, value: u32) {
        Aliased(Arc::clone(&self.dma.shared))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    fn r(&self, offset: u64) -> u32 {
        self.dma.shared.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn poke(&self, addr: u64, value: u32) {
        self.space
            .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
            .expect("RAM");
    }

    fn peek(&self, addr: u64) -> u32 {
        self.space
            .read(addr, Width::U32, MemAttrs::DEFAULT)
            .expect("RAM") as u32
    }

    fn fill(&self, addr: u64, bytes: &[u8]) {
        self.space
            .write_bytes(addr, bytes, MemAttrs::DEFAULT)
            .expect("RAM");
    }

    fn bytes(&self, addr: u64, len: usize) -> Vec<u8> {
        let mut out = vec![0; len];
        self.space
            .read_bytes(addr, &mut out, MemAttrs::DEFAULT)
            .expect("RAM");
        out
    }

    /// `dma_channel_configure(n, …, trigger = true)`.
    fn start(&self, n: u64, ctrl: u32, dst: u64, src: u64, count: u32) {
        self.w(ch(n, READ_ADDR), src as u32);
        self.w(ch(n, WRITE_ADDR), dst as u32);
        self.w(ch(n, TRANS_COUNT), count);
        self.w(ch(n, CTRL_TRIG), ctrl);
    }

    fn busy(&self, n: u64) -> bool {
        self.r(ch(n, CTRL_TRIG)) & CTRL_BUSY != 0
    }
}

#[test]
fn a_copy_takes_a_cycle_per_item_at_each_size() {
    let rig = Rig::new();
    let data: Vec<u8> = (0..64u8).map(|i| i.wrapping_mul(7).wrapping_add(1)).collect();
    rig.fill(RAM, &data);
    for (size, count) in [(0u32, 64u32), (1, 32), (2, 16)] {
        let dst = RAM + 0x100 * (u64::from(size) + 1);
        rig.start(0, ctrl(size, TREQ_PERMANENT, 0) | INCR, dst, RAM, count);
        // Not inside the store that triggered it: a transfer a cycle from
        // the cycle after, and the last of them is an event.
        assert!(rig.busy(0));
        assert_eq!(rig.r(ch(0, TRANS_COUNT)), count);
        assert_eq!(rig.bytes(dst, 4), [0; 4]);
        let now = Device::current_tick(&rig.dma);
        let done = now + u64::from(count);
        assert_eq!(Device::next_event_tick(&rig.dma), Some(done));
        Device::advance_to(&rig.dma, done - 1);
        assert!(rig.busy(0));
        assert_eq!(rig.r(ch(0, TRANS_COUNT)), 1);
        assert_eq!(Device::next_event_tick(&rig.dma), Some(done));
        Device::advance_to(&rig.dma, done);
        assert!(!rig.busy(0));
        assert_eq!(Device::next_event_tick(&rig.dma), None);
        assert_eq!(rig.bytes(dst, 64), data);
        assert_eq!(rig.r(ch(0, TRANS_COUNT)), 0);
        assert_eq!(rig.r(ch(0, READ_ADDR)), RAM as u32 + 64);
        assert_eq!(rig.r(ch(0, WRITE_ADDR)), dst as u32 + 64);
        assert_eq!(rig.r(DBG_BASE + 4), count, "DBG_TCR is the reload value");
    }
    // Channel 0 chains to itself, which is no chain; the flag is raised.
    assert_eq!(rig.r(INTR), 1);
    // A second trigger with nothing rewritten repeats the count from where
    // the addresses stand.
    rig.w(MULTI_CHAN_TRIGGER, 1);
    assert!(rig.busy(0));
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 16);
    assert_eq!(rig.r(MULTI_CHAN_TRIGGER), 0);
}

#[test]
fn every_alias_is_the_same_four_registers_and_its_last_word_triggers() {
    let rig = Rig::new();
    rig.poke(RAM, 0x1122_3344);
    // Alias 1: CTRL, READ_ADDR, WRITE_ADDR, TRANS_COUNT_TRIG.
    rig.w(ch(2, AL1_CTRL), ctrl(2, TREQ_PERMANENT, 2));
    rig.w(ch(2, AL1_CTRL + 4), RAM as u32);
    rig.w(ch(2, AL1_CTRL + 8), RAM as u32 + 0x40);
    assert!(!rig.busy(2));
    rig.w(ch(2, AL1_TRANS_COUNT_TRIG), 1);
    assert!(rig.busy(2));
    assert_eq!(rig.r(ch(2, READ_ADDR)), RAM as u32);
    assert_eq!(rig.r(ch(2, 0x28)), RAM as u32, "AL2_READ_ADDR");
    assert_eq!(rig.r(ch(2, 0x34)), RAM as u32 + 0x40, "AL3_WRITE_ADDR");
    assert_eq!(rig.r(ch(2, 0x24)), 1, "AL2_TRANS_COUNT");
    rig.dma.pump(8);
    assert_eq!(rig.peek(RAM + 0x40), 0x1122_3344);
    // Alias 2 triggers on WRITE_ADDR, alias 3 on READ_ADDR.
    rig.w(ch(2, AL2_WRITE_ADDR_TRIG), RAM as u32 + 0x44);
    rig.dma.pump(8);
    assert_eq!(rig.peek(RAM + 0x44), 0x1122_3344);
    rig.w(ch(2, WRITE_ADDR), RAM as u32 + 0x48);
    rig.w(ch(2, AL3_READ_ADDR_TRIG), RAM as u32);
    rig.dma.pump(8);
    assert_eq!(rig.peek(RAM + 0x48), 0x1122_3344);
    assert_eq!(rig.r(SECCFG_CH0 + 8), 0x7, "the channel's SECCFG locked itself");
    assert_eq!(rig.r(SECCFG_CH0), 0x3);

    // A disabled channel ignores a trigger; so does one written zero, which
    // with IRQ_QUIET raises the interrupt instead.
    rig.w(INTR, 0xffff);
    rig.w(
        ch(2, AL1_CTRL),
        (ctrl(2, TREQ_PERMANENT, 2) | CTRL_IRQ_QUIET) & !CTRL_EN,
    );
    rig.w(ch(2, AL1_TRANS_COUNT_TRIG), 1);
    assert!(!rig.busy(2));
    rig.w(SET + ch(2, AL1_CTRL), CTRL_EN);
    rig.w(ch(2, AL3_READ_ADDR_TRIG), RAM as u32);
    rig.dma.pump(8);
    assert_eq!(rig.r(INTR), 0, "quiet: no interrupt on completion");
    rig.w(ch(2, AL3_READ_ADDR_TRIG), 0);
    assert!(!rig.busy(2));
    assert_eq!(rig.r(INTR), 1 << 2, "the null trigger");
}

#[test]
fn completion_chains_and_interrupts_on_the_routed_lines() {
    let rig = Rig::new();
    let (_w0, irq0) = watch(&rig.dma, "irq0");
    let (_w1, irq1) = watch(&rig.dma, "irq1");
    rig.poke(RAM, 0xaaaa_0001);
    rig.poke(RAM + 4, 0xbbbb_0002);
    rig.w(INTE0, 1 << 3);
    rig.w(INTE1, 1 << 5);
    // Channel 5 is configured and waits; channel 3 chains to it.
    rig.w(ch(5, READ_ADDR), RAM as u32 + 4);
    rig.w(ch(5, WRITE_ADDR), RAM as u32 + 0x84);
    rig.w(ch(5, TRANS_COUNT), 1);
    rig.w(ch(5, AL1_CTRL), ctrl(2, TREQ_PERMANENT, 5));
    assert!(!rig.busy(5));
    rig.start(3, ctrl(2, TREQ_PERMANENT, 5), RAM + 0x80, RAM, 1);
    rig.dma.pump(1);
    assert!(irq0.is_high() && !irq1.is_high());
    assert!(!rig.busy(3) && rig.busy(5), "the chain trigger");
    rig.dma.pump(1);
    assert!(irq1.is_high());
    assert_eq!(rig.peek(RAM + 0x80), 0xaaaa_0001);
    assert_eq!(rig.peek(RAM + 0x84), 0xbbbb_0002);
    assert_eq!(rig.r(INTR), (1 << 3) | (1 << 5));
    assert_eq!(rig.r(INTS0), 1 << 3);
    assert_eq!(rig.r(INTS1), 1 << 5);
    // `dma_hw->ints0 = 1u << 3`, and the CLR alias of INTR for the other.
    rig.w(INTS0, 1 << 3);
    assert!(!irq0.is_high() && irq1.is_high());
    rig.w(CLR + INTR, 1 << 5);
    assert!(!irq1.is_high());
    assert_eq!(rig.r(INTR), 0);
    // INTF forces a line with no channel behind it.
    rig.w(INTF0, 1 << 3);
    assert!(irq0.is_high());
    assert_eq!(rig.r(INTR), 0);
    rig.w(INTF0, 0);
    assert!(!irq0.is_high());

    // MODE 1 re-triggers itself: an interrupt per lap.
    rig.w(INTE0, 0);
    rig.start(
        3,
        ctrl(2, TREQ_PERMANENT, 3),
        RAM + 0x80,
        RAM,
        (MODE_TRIGGER_SELF << 28) | 4,
    );
    rig.dma.pump(4);
    assert_eq!(rig.r(INTR), 1 << 3);
    assert!(rig.busy(3));
    assert_eq!(rig.r(ch(3, TRANS_COUNT)), (MODE_TRIGGER_SELF << 28) | 4);
    // And an endless one never counts down; only the cap and an abort end it.
    rig.w(CHAN_ABORT, 1 << 3);
    assert!(!rig.busy(3));
    assert_eq!(rig.r(CHAN_ABORT), 0);
    rig.start(
        3,
        ctrl(2, TREQ_PERMANENT, 3),
        RAM + 0x80,
        RAM,
        (MODE_ENDLESS << 28) | 1,
    );
    assert_eq!(rig.dma.pump(1_000_000), MAX_BEATS_PER_CALL);
    assert!(rig.busy(3));
    assert_eq!(rig.r(ch(3, TRANS_COUNT)), (MODE_ENDLESS << 28) | 1);
    rig.w(CHAN_ABORT, 1 << 3);
    assert!((0..16).all(|n| !rig.dma.is_busy(n)));
    // A zero count: a normal channel completes at once, an endless one halts.
    rig.w(INTR, 0xffff);
    rig.start(
        3,
        ctrl(2, TREQ_PERMANENT, 3),
        RAM + 0x80,
        RAM,
        MODE_ENDLESS << 28,
    );
    assert!(!rig.busy(3));
    assert_eq!(rig.r(INTR), 0);
    rig.w(ch(3, AL1_TRANS_COUNT_TRIG), 0);
    rig.w(ch(3, CTRL_TRIG), ctrl(2, TREQ_PERMANENT, 3));
    assert!(!rig.busy(3));
    assert_eq!(rig.r(INTR), 1 << 3);
}

#[test]
fn the_sniffer_computes_the_well_known_check_values() {
    let rig = Rig::new();
    rig.fill(RAM, b"123456789");
    let run = |calc: u32, extra: u32, seed: u32| {
        rig.w(SNIFF_CTRL, SNIFF_EN | (4 << 1) | (calc << 5) | extra);
        rig.w(SNIFF_DATA, seed);
        // Bytes, to a fixed address: `write_increment` off.
        rig.start(
            4,
            ctrl(0, TREQ_PERMANENT, 4) | CTRL_INCR_READ | CTRL_SNIFF_EN,
            RAM + 0x100,
            RAM,
            9,
        );
        rig.dma.pump(9);
        assert!(!rig.busy(4));
        rig.r(SNIFF_DATA)
    };
    // zlib's CRC-32: reflected, seeded with ones, inverted.
    assert_eq!(run(0x1, SNIFF_OUT_REV | SNIFF_OUT_INV, !0), 0xcbf4_3926);
    // CRC-32/MPEG-2: MSB first, seeded with ones, not inverted.
    assert_eq!(run(0x0, 0, !0), 0x0376_e6e7);
    // CRC-16/XMODEM, and CRC-16/KERMIT bit-reversed into the top half.
    assert_eq!(run(0x2, 0, 0), 0x31c3);
    assert_eq!(run(0x3, SNIFF_OUT_REV, 0), 0x2189_0000);
    assert_eq!(run(0xf, 0, 0), 477);
    // Thirty-three ones in "123456789": odd.
    assert_eq!(run(0xe, 0, 0), 1);
    // The channel's own SNIFF_EN gates it.
    rig.w(SNIFF_DATA, 5);
    rig.start(
        4,
        ctrl(0, TREQ_PERMANENT, 4) | CTRL_INCR_READ,
        RAM + 0x100,
        RAM,
        9,
    );
    rig.dma.pump(9);
    assert_eq!(rig.r(SNIFF_DATA), 5);
    // Words: the sum sees whole items, and BSWAP on the channel swaps what
    // is written (and what is sniffed).
    rig.poke(RAM + 0x10, 0x0102_0304);
    rig.w(SNIFF_CTRL, SNIFF_EN | (4 << 1) | (0xf << 5));
    rig.w(SNIFF_DATA, 0);
    rig.start(
        4,
        ctrl(2, TREQ_PERMANENT, 4) | CTRL_SNIFF_EN | CTRL_BSWAP,
        RAM + 0x20,
        RAM + 0x10,
        1,
    );
    rig.dma.pump(1);
    assert_eq!(rig.peek(RAM + 0x20), 0x0403_0201);
    assert_eq!(rig.r(SNIFF_DATA), 0x0403_0201);
}

#[test]
fn a_peripheral_request_paces_a_channel() {
    let tied = Props::new().with("tied-high", vec![crate::core::props::Value::from(54u64)]);
    let rig = Rig::with(Dma::new(&tied).unwrap());
    rig.fill(RAM, &[1, 2, 3, 4, 5, 6, 7, 8]);
    // DREQ 28, as a wire would deliver it.
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = rig.dma.sink("dreq28", &[id]).expect("a request pin");
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&pin.sink), pin.line)
        .build_shared();
    let dreq = WireSource::new(wire, id);
    assert!(rig.dma.sink("dreq59", &[id]).is_none());

    rig.start(0, ctrl(0, 28, 0) | INCR, RAM + 0x40, RAM, 8);
    assert_eq!(rig.r(DBG_BASE), 0);
    // Armed and waiting on a line that is low: no event, and catching up
    // moves nothing however long it has been.
    assert!(rig.busy(0));
    assert_eq!(Device::next_event_tick(&rig.dma), None);
    Device::advance_to(&rig.dma, 1000);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 8);
    assert_eq!(Device::next_event_tick(&rig.dma), None);
    // The line rises: caught up with it high, the request is new and is
    // answered a cycle on; still standing after that, it has the rest of the
    // count to go.
    dreq.set(Level::High);
    Device::advance_to(&rig.dma, 1001);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 7);
    assert_eq!(Device::next_event_tick(&rig.dma), Some(1002));
    Device::advance_to(&rig.dma, 1002);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 6);
    assert_eq!(Device::next_event_tick(&rig.dma), Some(1008));
    dreq.set(Level::Low);
    Device::advance_to(&rig.dma, 1100);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 6);
    rig.w(CHAN_ABORT, 1);
    rig.start(0, ctrl(0, 28, 0) | INCR, RAM + 0x40, RAM, 8);
    assert_eq!(rig.dma.pump(100), 100, "waiting costs the whole budget");
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 8);
    dreq.set(Level::High);
    assert_eq!(rig.r(DBG_BASE), 1);
    rig.dma.pump(3);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 5);
    dreq.set(Level::Low);
    rig.dma.pump(100);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 5);
    rig.dma.set_request(28, Level::High);
    // Clearing EN pauses with BUSY still up.
    rig.w(CLR + ch(0, AL1_CTRL), CTRL_EN);
    rig.dma.pump(100);
    assert!(rig.busy(0));
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 5);
    rig.w(SET + ch(0, AL1_CTRL), CTRL_EN);
    rig.dma.pump(100);
    assert!(!rig.busy(0));
    assert_eq!(rig.bytes(RAM + 0x40, 8), [1, 2, 3, 4, 5, 6, 7, 8]);

    // A tied-high request needs no wire.
    rig.start(1, ctrl(0, 54, 1) | INCR, RAM + 0x50, RAM, 8);
    rig.dma.pump(8);
    assert!(!rig.busy(1));
    let bad = Props::new().with("tied-high", vec![crate::core::props::Value::from(59u64)]);
    assert!(Dma::new(&bad).is_err());
}

/// A wire into request pin `n` of `rig`'s controller.
fn request_wire(rig: &Rig, n: u32) -> WireSource {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = rig
        .dma
        .sink(&alloc::format!("dreq{n}"), &[id])
        .expect("a request pin");
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&pin.sink), pin.line)
        .build_shared();
    WireSource::new(wire, id)
}

/// One pulse, as `rp.pwm` makes it at a wrap.
fn pulse(line: &WireSource) {
    line.set(Level::High);
    line.set(Level::Low);
}

#[derive(Debug, Default)]
struct Woken(crate::core::sync::AtomicU32);

impl PulseWaker for Woken {
    fn demand_rose(&self) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }
}

#[test]
fn a_pulsed_request_is_counted_rather_than_sampled() {
    // DREQ_PWM_WRAP0 (32): §12.6.4.2, "Each 1-clock pulse on the dreq signal
    // increments this counter". A level would never fall between wraps.
    let rig = Rig::new();
    rig.fill(RAM, &[1, 2, 3, 4, 5, 6, 7, 8]);
    let wrap = request_wire(&rig, 32);
    let woken = Arc::new(Woken::default());
    rig.dma
        .shared
        .demand
        .watch(Arc::downgrade(&woken) as Weak<dyn PulseWaker>);
    assert_eq!(rig.dma.shared.demand.mask(), 0);

    // `dma_channel_configure` paced by the wrap, one byte a period.
    rig.start(0, ctrl(0, 32, 0) | CTRL_INCR_READ, RAM + 0x40, RAM, 4);
    assert_eq!(rig.dma.shared.demand.mask(), 1 << 32, "waited on");
    assert_eq!(woken.0.load(Ordering::Relaxed), 1, "and the peripheral told");
    assert_eq!(Device::next_event_tick(&rig.dma), None, "its event, not ours");
    Device::advance_to(&rig.dma, 500);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 4);

    // One wrap, one transfer — a cycle after it.
    pulse(&wrap);
    assert_eq!(rig.r(DBG_BASE), 1, "DBG_CTDREQ reads the counter");
    assert_eq!(Device::next_event_tick(&rig.dma), Some(501));
    Device::advance_to(&rig.dma, 501);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 3);
    assert_eq!(rig.peek(RAM + 0x40) & 0xff, 1);
    Device::advance_to(&rig.dma, 900);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 3, "and no more until the next");

    // Two wraps the controller had not caught up with are two credits.
    pulse(&wrap);
    pulse(&wrap);
    Device::advance_to(&rig.dma, 1000);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 1);
    pulse(&wrap);
    Device::advance_to(&rig.dma, 1001);
    assert!(!rig.busy(0));
    assert_eq!(rig.dma.shared.demand.mask(), 0, "nobody waits any more");
    // A pulse with no channel waiting is lost: the counter is cleared when
    // a channel is triggered.
    pulse(&wrap);
    rig.start(0, ctrl(0, 32, 0) | CTRL_INCR_READ, RAM + 0x40, RAM, 4);
    assert_eq!(rig.r(DBG_BASE), 0);
    assert_eq!(woken.0.load(Ordering::Relaxed), 2);
}

#[test]
fn a_channel_below_a_peripherals_least_permission_never_sees_its_request() {
    // §10.6.2.2: "DMA channels below the least-set effective permission bit
    // ... are disconnected from that peripheral's DREQ signals."
    let rig = Rig::new();
    let uart_tx = request_wire(&rig, 28);
    uart_tx.set(Level::High);
    let wrap = request_wire(&rig, 32);
    // UART0 Secure only (SP, SU): a level below SU — NSP and NSU — is cut
    // off from DREQ 28. PWM open to everyone.
    rig.dma.shared.security.set([1 << 28, 1 << 28, 0, 0]);
    // Channel 0 Non-secure privileged (SECCFG_CH0 = P), channel 1 Secure.
    rig.w(SECCFG_CH0, 0x1);
    rig.start(0, ctrl(0, 28, 0) | CTRL_INCR_READ, RAM + 0x40, RAM, 2);
    rig.start(1, ctrl(0, 28, 1) | CTRL_INCR_READ, RAM + 0x50, RAM, 2);
    assert_eq!(rig.r(DBG_BASE), 0, "channel 0 sees no request");
    assert_eq!(rig.r(DBG_BASE + CHANNEL_BYTES), 1, "channel 1 does");
    Device::advance_to(&rig.dma, 100);
    assert!(rig.busy(0), "never paced");
    assert!(!rig.busy(1));
    // Opened, the waiting channel goes.
    rig.dma.shared.security.set([0; 4]);
    Device::advance_to(&rig.dma, 200);
    assert!(!rig.busy(0));

    // A pulse reaches only the channels connected to it.
    rig.dma.shared.security.set([1 << 32, 0, 0, 0]);
    rig.w(SECCFG_CH0 + 4 * 2, 0x0);
    rig.start(2, ctrl(0, 32, 2) | CTRL_INCR_READ, RAM + 0x60, RAM, 1);
    rig.start(3, ctrl(0, 32, 3) | CTRL_INCR_READ, RAM + 0x70, RAM, 1);
    assert_eq!(rig.dma.shared.demand.mask(), 1 << 32, "channel 3 waits");
    pulse(&wrap);
    Device::advance_to(&rig.dma, 300);
    assert!(rig.busy(2), "NSU: disconnected");
    assert!(!rig.busy(3));
}

#[test]
fn a_pacing_timer_requests_x_over_y_times_a_cycle() {
    let rig = Rig::new();
    rig.fill(RAM, &[9; 16]);
    // 3/10: requests on cycles 4, 7, 10, 14, 17, 20 …
    rig.w(TIMER0 + 4, (3 << 16) | 10);
    rig.start(0, ctrl(0, TREQ_TIMER0 + 1, 0) | INCR, RAM + 0x40, RAM, 6);
    let mut done_at = Vec::new();
    let mut left = 6;
    for cycle in 1..=20 {
        assert_eq!(rig.dma.pump(1), 1);
        let now = rig.r(ch(0, TRANS_COUNT));
        if now != left {
            left = now;
            done_at.push(cycle);
        }
    }
    assert_eq!(done_at, [4, 7, 10, 14, 17, 20]);
    assert!(!rig.busy(0));

    // The same in one call: bulk arithmetic, the same cycles.
    rig.w(TIMER0, (1 << 16) | 15000);
    rig.start(0, ctrl(0, TREQ_TIMER0, 0) | INCR, RAM + 0x40, RAM, 5);
    assert_eq!(rig.dma.pump(74_999), 74_999);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 1);
    assert_eq!(rig.r(DBG_BASE), 0, "no credit standing");
    rig.dma.pump(1);
    assert!(!rig.busy(0));
    // A timer that is off never requests.
    rig.w(TIMER0, 0);
    rig.start(0, ctrl(0, TREQ_TIMER0, 0) | INCR, RAM + 0x40, RAM, 5);
    assert_eq!(rig.dma.pump(1000), 1000);
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 5);
}

#[test]
fn a_bus_error_stops_the_channel_and_says_which_side() {
    let rig = Rig::new();
    let (_w, irq0) = watch(&rig.dma, "irq0");
    rig.w(INTE0, 0xffff);
    // Reads run off the end of RAM after two items; channel 1 would chain.
    rig.w(ch(1, AL1_CTRL), ctrl(2, TREQ_PERMANENT, 1));
    rig.w(ch(1, TRANS_COUNT), 1);
    rig.start(
        0,
        ctrl(2, TREQ_PERMANENT, 1) | INCR,
        RAM,
        RAM + RAM_LEN - 8,
        4,
    );
    rig.dma.pump(10);
    let c = rig.r(ch(0, CTRL_TRIG));
    assert_eq!(
        c & (CTRL_AHB_ERROR | CTRL_READ_ERROR | CTRL_WRITE_ERROR | CTRL_BUSY),
        CTRL_AHB_ERROR | CTRL_READ_ERROR
    );
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 2, "the faulting item is not counted");
    assert_eq!(
        rig.r(ch(0, READ_ADDR)),
        (RAM + RAM_LEN + 4) as u32,
        "one past the fault"
    );
    assert!(irq0.is_high());
    assert!(!rig.busy(1), "no CHAIN_TO after an error");
    // It will not restart until the flag is written back.
    rig.w(MULTI_CHAN_TRIGGER, 1);
    assert!(!rig.busy(0));
    rig.w(ch(0, AL1_CTRL), c);
    assert_eq!(rig.r(ch(0, AL1_CTRL)) & CTRL_AHB_ERROR, 0);
    // And the write side.
    rig.w(INTR, 0xffff);
    rig.start(0, ctrl(2, TREQ_PERMANENT, 0), 0x3000_0000, RAM, 4);
    rig.dma.pump(10);
    assert_eq!(
        rig.r(ch(0, CTRL_TRIG)) & (CTRL_READ_ERROR | CTRL_WRITE_ERROR),
        CTRL_WRITE_ERROR
    );
    assert_eq!(rig.r(INTR), 1);
}

#[test]
fn rings_and_the_reverse_and_double_increments() {
    let rig = Rig::new();
    for i in 0..8u64 {
        rig.poke(RAM + 4 * i, 0x100 + i as u32);
    }
    // Read through a 16-byte ring, write straight on: 0,1,2,3,0,1.
    rig.start(
        0,
        ctrl(2, TREQ_PERMANENT, 0) | INCR | (4 << 8),
        RAM + 0x100,
        RAM,
        6,
    );
    rig.dma.pump(6);
    let got: Vec<u32> = (0..6).map(|i| rig.peek(RAM + 0x100 + 4 * i)).collect();
    assert_eq!(got, [0x100, 0x101, 0x102, 0x103, 0x100, 0x101]);
    assert_eq!(rig.r(ch(0, READ_ADDR)), RAM as u32 + 8);
    // Read backwards, write every other word.
    rig.start(
        0,
        ctrl(2, TREQ_PERMANENT, 0) | CTRL_INCR_READ | CTRL_INCR_READ_REV | CTRL_INCR_WRITE_REV,
        RAM + 0x200,
        RAM + 12,
        3,
    );
    rig.dma.pump(3);
    let got: Vec<u32> = (0..5).map(|i| rig.peek(RAM + 0x200 + 4 * i)).collect();
    assert_eq!(got, [0x103, 0, 0x102, 0, 0x101]);
    // A write ring of eight bytes, halfwords, with the byte swap.
    rig.start(
        0,
        ctrl(1, TREQ_PERMANENT, 0) | INCR | CTRL_RING_SEL | (3 << 8) | CTRL_BSWAP,
        RAM + 0x300,
        RAM,
        6,
    );
    rig.dma.pump(6);
    // 0x0001, 0, 0x0101, 0 and then 0x0201, 0 over the first two.
    assert_eq!(rig.bytes(RAM + 0x300, 8), [1, 2, 0, 0, 1, 1, 0, 0]);
    assert_eq!(rig.r(ch(0, WRITE_ADDR)), RAM as u32 + 0x304);
}

#[test]
fn one_channel_programs_another_from_control_blocks() {
    let rig = Rig::new();
    rig.poke(RAM + 0x80, 0xfeed_f00d);
    rig.poke(RAM + 0x84, 0xcafe_d00d);
    // Two control blocks for channel 1's alias 1 (CTRL, READ_ADDR,
    // WRITE_ADDR, TRANS_COUNT_TRIG), then a null block.
    let block_ctrl = ctrl(2, TREQ_PERMANENT, 0) | CTRL_IRQ_QUIET;
    let blocks = [
        [block_ctrl, RAM as u32 + 0x80, RAM as u32 + 0x90, 1],
        [block_ctrl, RAM as u32 + 0x84, RAM as u32 + 0x94, 1],
        [block_ctrl, 0, 0, 0],
    ];
    for (i, word) in blocks.iter().flatten().enumerate() {
        rig.poke(RAM + 4 * i as u64, *word);
    }
    // Channel 0 writes four words into channel 1's registers through a
    // 16-byte write ring, and is chained back to by channel 1.
    rig.start(
        0,
        ctrl(2, TREQ_PERMANENT, 0) | INCR | CTRL_RING_SEL | (4 << 8),
        DMA_BASE + ch(1, AL1_CTRL),
        RAM,
        4,
    );
    assert_eq!(rig.dma.pump(100), 100);
    assert!((0..16).all(|n| !rig.dma.is_busy(n)));
    assert_eq!(rig.peek(RAM + 0x90), 0xfeed_f00d);
    assert_eq!(rig.peek(RAM + 0x94), 0xcafe_d00d);
    // Channel 0 raised its flag each lap; channel 1 only on the null trigger.
    assert_eq!(rig.r(INTR), 0b11);
    assert_eq!(rig.r(ch(0, READ_ADDR)), RAM as u32 + 48);
}

#[test]
fn high_priority_channels_go_first_and_one_low_one_follows() {
    let rig = Rig::new();
    let endless = (MODE_ENDLESS << 28) | 1;
    for n in 0..3u64 {
        let high = if n == 2 { 0 } else { CTRL_HIGH_PRIORITY };
        rig.start(
            n,
            ctrl(2, TREQ_PERMANENT, n as u32) | CTRL_INCR_WRITE | high,
            RAM + 0x100 * n,
            RAM,
            endless,
        );
    }
    rig.dma.pump(9);
    let moved: Vec<u32> = (0..3u64)
        .map(|n| (rig.r(ch(n, WRITE_ADDR)) - (RAM + 0x100 * n) as u32) / 4)
        .collect();
    assert_eq!(moved, [3, 3, 3], "two high, then one low, three times over");
    rig.w(CHAN_ABORT, 0b111);
}

#[test]
fn a_snapshot_mid_transfer_finishes_the_same_way() {
    let saved = Rig::new();
    saved.fill(RAM, &[5; 32]);
    saved.w(TIMER0 + 8, (1 << 16) | 4);
    saved.w(INTE0 + 0x20, 1 << 9);
    saved.w(SNIFF_CTRL, SNIFF_EN | (9 << 1) | (0xf << 5));
    saved.w(SECCFG_MISC, 0x155);
    saved.w(MPU_BAR0 + 8, 0xffff_ffff);
    saved.w(MPU_BAR0 + 12, 0xffff_ffff);
    saved.start(
        9,
        ctrl(0, TREQ_TIMER0 + 2, 9) | INCR | CTRL_SNIFF_EN,
        RAM + 0x100,
        RAM,
        32,
    );
    saved.dma.pump(50);

    let restored = Rig::new();
    restored.fill(RAM, &[5; 32]);
    let (_w, irq2) = watch(&restored.dma, "irq2");
    crate::dev::rp2::round_trip(&saved.dma, &restored.dma);
    let before = *saved.dma.shared.state.lock();
    assert_eq!(before, *restored.dma.shared.state.lock());
    assert_ne!(before, State::RESET);
    assert_eq!(restored.r(ch(9, TRANS_COUNT)), 20);
    assert_eq!(restored.r(MPU_BAR0 + 8), MPU_BAR_MASK);
    assert_eq!(restored.r(MPU_BAR0 + 12), MPU_LAR_MASK);
    assert_eq!(restored.r(SECCFG_MISC), 0x155);
    // Twelve done by cycle 48; the last of the other twenty on cycle 128.
    restored.dma.pump(77);
    assert!(!irq2.is_high());
    restored.dma.pump(1);
    assert!(irq2.is_high());
    assert_eq!(restored.r(SNIFF_DATA), 5 * 32);
    assert_eq!(restored.bytes(RAM + 0x100 + 12, 20), [5; 20]);
}

#[test]
fn the_fixed_and_storage_registers() {
    let rig = Rig::new();
    assert_eq!(rig.r(N_CHANNELS), 16);
    assert_eq!(rig.r(FIFO_LEVELS), 0);
    assert_eq!(rig.r(SECCFG_CH15), 0x3);
    assert_eq!(rig.r(SECCFG_IRQ3), 0x3);
    assert_eq!(rig.r(SECCFG_MISC), 0x3ff);
    rig.w(SECCFG_CH15, 0);
    assert_eq!(rig.r(SECCFG_CH15), 0);
    rig.w(ch(15, READ_ADDR), 1);
    rig.w(SECCFG_CH15, 0x3);
    assert_eq!(rig.r(SECCFG_CH15), SECCFG_CH_LOCK, "locked by the channel write");
    rig.w(MPU_CTRL, 0xffff_ffff);
    assert_eq!(rig.r(MPU_CTRL), MPU_CTRL_MASK);
    assert_eq!(rig.r(0x410), 0, "a hole");
    assert_eq!(rig.r(0xc00), 0);
    assert!(
        rig.dma
            .shared
            .write_reg(MULTI_CHAN_TRIGGER, 1, AliasOp::Write, MemAttrs::DEBUG)
            .is_err()
    );
    Device::reset(&rig.dma, ResetKind::Warm);
    assert_eq!(*rig.dma.shared.state.lock(), State::RESET);
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = crate::core::Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert!(dev.is_lazy() && !dev.is_runnable());
    assert!(dev.region("").is_some());
    // With no bus, cycles pass and nothing moves.
    assert_eq!(Dma::default().pump(10), 10);
    // A timer-paced channel's completion is known too: five requests of a
    // 1/100 timer are 500 cycles from the trigger.
    let rig = Rig::new();
    Device::advance_to(&rig.dma, 100);
    rig.w(TIMER0, (1 << 16) | 100);
    rig.start(0, ctrl(2, TREQ_TIMER0, 0), RAM, RAM, 5);
    assert_eq!(Device::next_event_tick(&rig.dma), Some(600));
    Device::advance_to(&rig.dma, 599);
    assert!(rig.busy(0));
    assert_eq!(rig.r(ch(0, TRANS_COUNT)), 1);
    assert_eq!(Device::next_event_tick(&rig.dma), Some(600));
    Device::advance_to(&rig.dma, 600);
    assert!(!rig.busy(0));
    // An endless channel has no completion, and is caught up a call's
    // worth of transfers at a time.
    rig.start(0, ctrl(2, TREQ_PERMANENT, 0), RAM, RAM, (MODE_ENDLESS << 28) | 1);
    assert_eq!(
        Device::next_event_tick(&rig.dma),
        Some(600 + MAX_BEATS_PER_CALL)
    );
    rig.w(CHAN_ABORT, 1);
    assert_eq!(Device::next_event_tick(&rig.dma), None);
    let ids = WireIdAllocator::new();
    assert!(dev.sink("dreq0", &[ids.alloc()]).is_some());
    assert!(dev.sink("dreq58", &[ids.alloc()]).is_some());
    assert!(dev.sink("req0", &[ids.alloc()]).is_none());
    let schema = &schemas()[0];
    assert_eq!(schema.port_named("irq3").map(|p| p.dir), Some(PortDir::Out));
    assert!(schema.port_named("irq4").is_none());
}


#[test]
fn the_resets_line_stops_every_channel_and_restores_the_registers() {
    use crate::dev::rp2::resetin::testkit as line;

    let rig = Rig::new();
    let (_w, irq0) = watch(&rig.dma, "irq0");
    let pin = line::released(&rig.dma);
    rig.fill(RAM, &[7; 64]);
    rig.dma.set_request(3, Level::High);
    rig.w(TIMER0, (1 << 16) | 4);
    rig.w(INTE0, 1 << 1);
    rig.w(INTF0, 1 << 1);
    rig.w(SNIFF_CTRL, SNIFF_EN);
    rig.w(SECCFG_MISC, 0x155);
    rig.start(0, ctrl(0, TREQ_PERMANENT, 0) | INCR, RAM + 0x100, RAM, 32);
    rig.dma.pump(10);
    assert!(rig.busy(0) && irq0.is_high());
    assert_eq!(rig.bytes(RAM + 0x100, 12), [7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 0, 0]);

    // `reset_block(RESET_DMA)`, ten transfers into thirty-two.
    line::set(&pin, true);
    assert!(!irq0.is_high());
    assert_eq!(Device::next_event_tick(&rig.dma), None, "no channel is busy");
    assert_eq!(line::rd(&rig.dma, N_CHANNELS), 0, "a held block reads zero");
    line::wr(&rig.dma, ch(0, CTRL_TRIG), ctrl(0, TREQ_PERMANENT, 0) | INCR);
    rig.dma.pump(100);
    assert_eq!(rig.bytes(RAM + 0x10a, 4), [0; 4], "and masters nothing");

    line::set(&pin, false);
    assert_eq!(*rig.dma.shared.state.lock(), State::RESET);
    line::assert_reset_registers(&rig.dma, &Dma::default());
    assert_eq!(rig.r(N_CHANNELS), 16);
    assert_eq!(rig.r(SECCFG_MISC), 0x3ff);
    // The request levels are the peripherals', and the bus is still there.
    assert!(rig.dma.shared.dreq[3].load(Ordering::Relaxed));
    rig.start(5, ctrl(0, TREQ_PERMANENT, 5) | INCR, RAM + 0x200, RAM, 8);
    rig.dma.pump(8);
    assert!(!rig.busy(5));
    assert_eq!(rig.bytes(RAM + 0x200, 8), [7; 8]);
}
