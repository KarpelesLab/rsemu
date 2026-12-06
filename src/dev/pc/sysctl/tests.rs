use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

/// A probe that remembers the last level and counts rising edges, which is
/// the only way to see a pulse after the fact.
#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    rises: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.rises.fetch_add(1, Ordering::Relaxed);
        }
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) == 1
    }

    fn rises(&self) -> u32 {
        self.rises.load(Ordering::Relaxed)
    }
}

/// Attach a probe to output pin `port`.
fn watch(dev: &SysCtl, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    dev.connect(port, WireSource::new(wire, id))
        .expect("the system control ports drive this pin");
    probe
}

/// A driver for input pin `port`.
fn feed(dev: &SysCtl, port: &str) -> WireSource {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = dev
        .sink(port, &[id])
        .expect("the system control ports listen on this pin");
    let wire = Wire::builder()
        .source(id)
        .sink(pin.sink, pin.line)
        .build_shared();
    WireSource::new(wire, id)
}

fn peek(dev: &SysCtl, region: &str) -> u8 {
    let mut byte = [0u8; 1];
    ops(dev, region)
        .read(0, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(dev: &SysCtl, region: &str, value: u8) {
    ops(dev, region)
        .write(0, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// The `MemOps` behind a named region, which is what a machine file maps.
fn ops(dev: &SysCtl, region: &str) -> Arc<dyn MemOps> {
    match region {
        "porta" => Arc::new(PortA(Arc::clone(&dev.regs))) as Arc<dyn MemOps>,
        "resetctl" => Arc::new(ResetCtl(Arc::clone(&dev.regs))) as Arc<dyn MemOps>,
        _ => Arc::new(PortB(Arc::clone(&dev.regs))) as Arc<dyn MemOps>,
    }
}

#[test]
fn port_b_bit_0_gates_the_timer_and_reads_back() {
    let dev = SysCtl::default_device();
    let gate2 = watch(&dev, "gate2");
    assert!(!gate2.high(), "the speaker is silent at power-on");

    poke(&dev, "portb", B_GATE2);
    assert!(gate2.high());
    assert_eq!(peek(&dev, "portb") & B_LATCH_MASK, B_GATE2);

    poke(&dev, "portb", B_GATE2 | B_SPEAKER);
    assert!(gate2.high(), "and stays gated");
    assert_eq!(peek(&dev, "portb") & B_LATCH_MASK, B_GATE2 | B_SPEAKER);

    poke(&dev, "portb", 0);
    assert!(!gate2.high());
}

#[test]
fn port_b_bit_5_follows_the_timer2_pin() {
    // Firmware calibrates by spinning on this bit, so it has to be the pin
    // and not a value this device made up.
    let dev = SysCtl::default_device();
    let timer2 = feed(&dev, "timer2");
    assert_eq!(peek(&dev, "portb") & B_TIMER2_OUT, 0);
    timer2.set(Level::High);
    assert_eq!(peek(&dev, "portb") & B_TIMER2_OUT, B_TIMER2_OUT);
    timer2.set(Level::Low);
    assert_eq!(peek(&dev, "portb") & B_TIMER2_OUT, 0);
}

#[test]
fn each_refresh_edge_flips_port_b_bit_4() {
    let dev = SysCtl::default_device();
    let refresh = feed(&dev, "refresh");
    let mut expected = 0u8;
    for _ in 0..4 {
        for level in [Level::High, Level::Low] {
            refresh.set(level);
            expected ^= B_REFRESH;
            assert_eq!(peek(&dev, "portb") & B_REFRESH, expected);
        }
    }
    // A repeat of the level already seen is not an edge.
    refresh.set(Level::Low);
    assert_eq!(peek(&dev, "portb") & B_REFRESH, expected);
}

#[test]
fn port_a_bit_1_drives_a20_and_bit_0_pulses_reset() {
    let dev = SysCtl::default_device();
    let a20 = watch(&dev, "a20");
    let reset = watch(&dev, "reset");

    poke(&dev, "porta", A_GATE_A20);
    assert!(a20.high());
    assert_eq!(reset.rises(), 0, "A20 alone resets nothing");
    assert_eq!(peek(&dev, "porta"), A_GATE_A20);

    poke(&dev, "porta", A_GATE_A20 | A_FAST_RESET);
    assert_eq!(reset.rises(), 1);
    assert!(!reset.high(), "a pulse, not a level");
    assert!(a20.high(), "and A20 stayed where it was put");
    // Bit 0 reads back clear, or the read-modify-write every A20 routine
    // performs would reset the machine on its way past.
    assert_eq!(peek(&dev, "porta"), A_GATE_A20);

    poke(&dev, "porta", 0);
    assert!(!a20.high());
}

#[test]
fn reset_control_pulses_on_bit_2s_transition_and_not_on_a_repeat() {
    // Firmware writes 0x02 and then 0x06 for exactly this reason.
    let dev = SysCtl::default_device();
    let reset = watch(&dev, "reset");

    poke(&dev, "resetctl", C_SYS_RST);
    assert_eq!(reset.rises(), 0, "arming the kind of reset is not a reset");

    poke(&dev, "resetctl", C_SYS_RST | C_RST_CPU);
    assert_eq!(reset.rises(), 1);
    assert!(!reset.high(), "a pulse, not a level");

    poke(&dev, "resetctl", C_SYS_RST | C_RST_CPU);
    assert_eq!(
        reset.rises(),
        1,
        "a write that leaves bit 2 set is not an edge"
    );

    // Dropping bit 2 and raising it again is a second transition.
    poke(&dev, "resetctl", C_SYS_RST);
    assert_eq!(reset.rises(), 1);
    poke(&dev, "resetctl", C_SYS_RST | C_RST_CPU);
    assert_eq!(reset.rises(), 2);
}

#[test]
fn reset_control_reaches_the_same_reset_pin_as_port_a() {
    // The board has one reset pin and three ways to pull it; that is a fact
    // about PC chipsets, and the net resolves the rest.
    let dev = SysCtl::default_device();
    let reset = watch(&dev, "reset");
    poke(&dev, "porta", A_FAST_RESET);
    assert_eq!(reset.rises(), 1);
    poke(&dev, "resetctl", C_RST_CPU);
    assert_eq!(reset.rises(), 2);
}

#[test]
fn reset_control_bit_2_reads_back_clear_and_the_others_read_back() {
    let dev = SysCtl::default_device();
    assert_eq!(peek(&dev, "resetctl"), 0, "clear at power-on");

    poke(&dev, "resetctl", C_SYS_RST | C_RST_CPU | C_FULL_RST);
    // Bit 2 reads back clear, or the read-modify-write a firmware routine
    // performs would reboot the machine on its way past.
    assert_eq!(peek(&dev, "resetctl"), C_SYS_RST | C_FULL_RST);

    poke(&dev, "resetctl", C_FULL_RST);
    assert_eq!(peek(&dev, "resetctl"), C_FULL_RST);

    // The bits outside the register land nowhere.
    poke(&dev, "resetctl", 0xf0 | C_SYS_RST);
    assert_eq!(peek(&dev, "resetctl"), C_SYS_RST);
}

#[test]
fn a_debug_access_of_the_reset_control_register_neither_reboots_nor_arms() {
    let dev = SysCtl::default_device();
    let reset = watch(&dev, "reset");
    poke(&dev, "resetctl", C_SYS_RST);
    let before = peek(&dev, "resetctl");

    let mut byte = [0u8; 1];
    for _ in 0..3 {
        ops(&dev, "resetctl")
            .read(0, &mut byte, MemAttrs::DEBUG)
            .expect("a debug read is legal");
        assert_eq!(byte[0], before, "and it moved nothing");
    }

    assert!(
        ops(&dev, "resetctl")
            .write(0, &[C_SYS_RST | C_RST_CPU], MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(reset.rises(), 0, "nothing was rebooted");
    assert_eq!(peek(&dev, "resetctl"), before, "and nothing was latched");
    // The refused write did not remember bit 2 either, so the guest's own
    // transition is still a transition.
    poke(&dev, "resetctl", C_SYS_RST | C_RST_CPU);
    assert_eq!(reset.rises(), 1);
}

#[test]
fn writing_the_enable_bits_clears_the_check_status_bits() {
    // The AT has no acknowledge register: this write *is* how a parity NMI
    // handler stops being re-entered.
    let dev = SysCtl::default_device();
    dev.raise_parity_check();
    dev.raise_io_channel_check();
    assert_eq!(
        peek(&dev, "portb") & (B_PARITY_STATUS | B_IOCHK_STATUS),
        B_PARITY_STATUS | B_IOCHK_STATUS
    );

    poke(&dev, "portb", B_PARITY_ENABLE);
    assert_eq!(peek(&dev, "portb") & B_PARITY_STATUS, 0);
    assert_eq!(
        peek(&dev, "portb") & B_IOCHK_STATUS,
        B_IOCHK_STATUS,
        "the other one stands"
    );

    poke(&dev, "portb", B_IOCHK_ENABLE);
    assert_eq!(peek(&dev, "portb") & B_IOCHK_STATUS, 0);
}

#[test]
fn a_debug_read_of_port_b_changes_nothing_and_a_debug_write_is_refused() {
    let dev = SysCtl::default_device();
    let refresh = feed(&dev, "refresh");
    let gate2 = watch(&dev, "gate2");
    refresh.set(Level::High);
    let before = peek(&dev, "portb");
    assert_eq!(before & B_REFRESH, B_REFRESH);

    let mut byte = [0u8; 1];
    for _ in 0..3 {
        ops(&dev, "portb")
            .read(0, &mut byte, MemAttrs::DEBUG)
            .expect("a debug read is legal");
        assert_eq!(byte[0], before, "the refresh toggle did not move");
    }

    assert!(
        ops(&dev, "portb")
            .write(0, &[B_GATE2], MemAttrs::DEBUG)
            .is_err()
    );
    assert!(!gate2.high(), "and nothing was gated");
    assert!(
        ops(&dev, "porta")
            .write(0, &[A_FAST_RESET], MemAttrs::DEBUG)
            .is_err()
    );
}

#[test]
fn an_access_that_is_not_a_single_byte_at_offset_zero_is_refused() {
    let dev = SysCtl::default_device();
    for region in ["portb", "porta", "resetctl"] {
        let ops = ops(&dev, region);
        assert!(ops.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
        assert!(ops.read(1, &mut [0u8; 1], MemAttrs::DEFAULT).is_err());
        assert!(ops.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
        assert!(ops.write(1, &[0u8], MemAttrs::DEFAULT).is_err());
    }
}

#[test]
fn the_two_ports_are_separate_regions() {
    let dev = SysCtl::default_device();
    assert!(dev.region("").is_some());
    assert!(dev.region("portb").is_some());
    assert!(dev.region("porta").is_some());
    assert!(
        dev.region("regs").is_none(),
        "one name per port, not a lump"
    );
    // A write to one is not a write to the other: they are 0x61 and 0x92.
    poke(&dev, "portb", B_GATE2 | B_SPEAKER);
    assert_eq!(peek(&dev, "porta"), 0);
    poke(&dev, "porta", A_GATE_A20);
    assert_eq!(peek(&dev, "portb") & B_LATCH_MASK, B_GATE2 | B_SPEAKER);
}

#[test]
fn an_unknown_pin_is_an_error_rather_than_a_silent_no_op() {
    let dev = SysCtl::default_device();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Wire::builder().source(id).build_shared();
    assert!(dev.connect("speaker", WireSource::new(wire, id)).is_err());
    assert!(dev.sink("gate2", &[id]).is_none(), "gate2 is an output");
}

#[test]
fn a_reset_silences_the_speaker_and_masks_a20() {
    let dev = SysCtl::default_device();
    let gate2 = watch(&dev, "gate2");
    let a20 = watch(&dev, "a20");
    poke(&dev, "portb", B_GATE2 | B_SPEAKER);
    poke(&dev, "porta", A_GATE_A20);
    dev.raise_parity_check();

    dev.reset(ResetKind::Cold);
    assert!(!gate2.high());
    assert!(!a20.high());
    assert_eq!(peek(&dev, "portb"), 0);
    assert_eq!(peek(&dev, "porta"), 0);
}

#[test]
fn a_reset_does_not_forget_what_the_timer_is_driving() {
    // The two input pins are the 8254's, not this device's. A reset clears
    // the latches on this side of them; it does not reach across a pin and
    // change what the timer is doing, and nothing will ever tell this
    // device otherwise — a driver that has not moved announces nothing.
    let dev = SysCtl::default_device();
    let refresh = feed(&dev, "refresh");
    let timer2 = feed(&dev, "timer2");
    timer2.raise();
    refresh.raise();
    assert_eq!(peek(&dev, "portb") & B_TIMER2_OUT, B_TIMER2_OUT);
    let toggle = peek(&dev, "portb") & B_REFRESH;

    dev.reset(ResetKind::Cold);

    // Bit 5 is the pin, with nothing in between (module docs), so it still
    // reports the level the timer is still driving.
    assert_eq!(
        peek(&dev, "portb") & B_TIMER2_OUT,
        B_TIMER2_OUT,
        "the speaker's own waveform vanished from port 0x61 across a reset"
    );
    // The toggle itself is this device's flip-flop and does reset.
    assert_eq!(peek(&dev, "portb") & B_REFRESH, 0);
    let _ = toggle;

    // A re-announcement of an unchanged level — `Wire::refresh` on every
    // snapshot load — is not an edge and must not flip bit 4.
    refresh.set(Level::High);
    timer2.set(Level::High);
    assert_eq!(
        peek(&dev, "portb") & B_REFRESH,
        0,
        "a level that never moved was counted as a refresh edge"
    );

    // And the next real transition still is one.
    refresh.lower();
    assert_eq!(peek(&dev, "portb") & B_REFRESH, B_REFRESH);
    assert_eq!(peek(&dev, "portb") & B_TIMER2_OUT, B_TIMER2_OUT);
}

/// Save `dev` into a one-device snapshot.
fn save_image(dev: &SysCtl) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("sysctl", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("sysctl", CLASS.name, CLASS.version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_every_latch_and_both_input_levels() {
    let saved = SysCtl::default_device();
    let refresh = feed(&saved, "refresh");
    let timer2 = feed(&saved, "timer2");
    poke(&saved, "portb", B_GATE2 | B_SPEAKER | B_IOCHK_ENABLE);
    poke(&saved, "porta", A_GATE_A20 | 0x40);
    // Bit 2 set as well, so the remembered trigger level is true on the far
    // side and a snapshot that dropped it would reboot on the next 0x06.
    poke(&saved, "resetctl", C_SYS_RST | C_RST_CPU | C_FULL_RST);
    saved.raise_parity_check();
    // An odd number of edges, so the toggle is set and the pin is high:
    // the two are independent and a snapshot that conflated them would
    // still pass a one-edge test.
    refresh.set(Level::High);
    timer2.set(Level::High);
    let image = save_image(&saved);

    let restored = SysCtl::default_device();
    let gate2 = watch(&restored, "gate2");
    let a20 = watch(&restored, "a20");
    let reset = watch(&restored, "reset");
    let reader = StateReader::new(&image).unwrap();
    let chunk = reader
        .load("sysctl", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(peek(&restored, "portb"), peek(&saved, "portb"));
    assert_eq!(peek(&restored, "porta"), peek(&saved, "porta"));
    assert_eq!(peek(&restored, "resetctl"), peek(&saved, "resetctl"));
    assert!(gate2.high(), "the levels were re-driven on load");
    assert!(a20.high());
    // The remembered refresh level came back, so the next notification of
    // the same level is still not an edge.
    let refresh = feed(&restored, "refresh");
    refresh.set(Level::High);
    assert_eq!(
        peek(&restored, "portb") & B_REFRESH,
        peek(&saved, "portb") & B_REFRESH
    );

    // Bit 2's remembered level came back, so the same write is still not a
    // transition. The latched bits are unchanged by it, so the image is
    // still the one that was saved.
    poke(&restored, "resetctl", C_SYS_RST | C_RST_CPU | C_FULL_RST);
    assert_eq!(
        reset.rises(),
        0,
        "a repeat is not an edge, even after a load"
    );

    assert_eq!(save_image(&restored), image, "byte-identical");
}
