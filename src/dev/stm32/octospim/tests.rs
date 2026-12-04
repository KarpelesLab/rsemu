//! `st.octospim`: the reset routing, a re-routed port, what a phase needs to
//! cross the matrix, the gate, and the snapshot.

use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A memory that writes down what reached it.
#[derive(Debug, Default)]
struct Recorder {
    state: Mutex<Recorded>,
}

#[derive(Debug, Default)]
struct Recorded {
    selected: bool,
    selects: u32,
    words: Vec<(u32, u8)>,
}

impl Recorder {
    fn new() -> Arc<Recorder> {
        Arc::new(Recorder {
            state: Mutex::with_rank(LockRank::DEVICE, Recorded::default()),
        })
    }

    fn words(&self) -> Vec<(u32, u8)> {
        self.state.lock().words.clone()
    }

    fn selects(&self) -> u32 {
        self.state.lock().selects
    }

    fn selected(&self) -> bool {
        self.state.lock().selected
    }
}

impl SpiSlave for Recorder {
    fn format(&self) -> Format {
        Format::DEFAULT
    }

    fn select(&self, selected: bool) {
        let mut state = self.state.lock();
        state.selected = selected;
        if selected {
            state.selects += 1;
        }
    }

    fn transfer(&self, mosi: u32) -> u32 {
        self.transfer_wide(mosi, Lines::SINGLE)
    }

    fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
        self.state.lock().words.push((mosi, lines.0));
        // Answer with the complement, so a forwarded reply is recognisable.
        !mosi & 0xff
    }
}

/// The manager between two controller buses and two port buses, with a
/// recorder on each port.
struct Rig {
    ospim: Octospim,
    controllers: [Arc<SpiBus>; 2],
    memories: [Arc<Recorder>; 2],
}

impl Rig {
    fn new() -> Rig {
        let controllers = [Arc::new(SpiBus::new()), Arc::new(SpiBus::new())];
        let ports = [Arc::new(SpiBus::new()), Arc::new(SpiBus::new())];
        let memories = [Recorder::new(), Recorder::new()];
        for (port, memory) in ports.iter().zip(&memories) {
            port.attach(CS, Arc::clone(memory) as Arc<dyn SpiSlave>)
                .unwrap();
        }
        let ospim = Octospim::build(&controllers, ports).unwrap();
        Rig {
            ospim,
            controllers,
            memories,
        }
    }

    fn regs(&self) -> Registers {
        Registers {
            shared: Arc::clone(&self.ospim.shared),
        }
    }

    fn poke(&self, offset: u64, value: u32) {
        self.regs()
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        self.regs()
            .read(offset, &mut word, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(word)
    }

    /// One frame of `words` from controller `k` (0 or 1), at `lines`; what
    /// came back.
    fn frame(&self, k: usize, words: &[u32], lines: Lines) -> Vec<u32> {
        let bus = &self.controllers[k];
        bus.select(Some(CS));
        let out = words.iter().map(|w| bus.transfer_wide(*w, lines)).collect();
        bus.select(None);
        out
    }
}

#[test]
fn out_of_reset_each_controller_has_its_own_port() {
    // RM0432 §20.5.2: "Reset value: 0x0301 0111, 0x0705 0333"; §20.4.2: "In the
    // default out-of-reset configuration, all the OCTOSPI1 … and OCTOSPI2 …
    // signals are mapped, respectively, on Port 1 and on Port 2".
    let rig = Rig::new();
    assert_eq!(rig.peek(0x00), 0);
    assert_eq!(rig.peek(0x04), 0x0301_0111);
    assert_eq!(rig.peek(0x08), 0x0705_0333);

    assert_eq!(rig.frame(0, &[0x0b, 0x12], Lines::SINGLE), [0xf4, 0xed]);
    assert_eq!(rig.memories[0].words(), [(0x0b, 1), (0x12, 1)]);
    assert!(rig.memories[1].words().is_empty(), "port 2 is OCTOSPI2's");
    assert!(!rig.memories[0].selected(), "and the frame ended there too");

    rig.frame(1, &[0xeb], Lines::QUAD);
    assert_eq!(rig.memories[1].words(), [(0xeb, 4)]);
    assert_eq!(rig.memories[0].words().len(), 2);
}

#[test]
fn a_port_given_to_the_other_controller_hears_that_one() {
    // Port 1 wholly OCTOSPI2's: CLKSRC, NCSSRC = 1, IOLSRC = 10, IOHSRC = 11.
    let rig = Rig::new();
    rig.poke(0x04, 0x0705_0333);
    rig.poke(0x08, 0);
    rig.frame(0, &[0x01], Lines::SINGLE);
    assert!(
        rig.memories[0].words().is_empty(),
        "OCTOSPI1 drives no port now"
    );
    assert_eq!(rig.memories[0].selects(), 0);
    rig.frame(1, &[0x02], Lines::SINGLE);
    assert_eq!(rig.memories[0].words(), [(0x02, 1)]);
    assert!(rig.memories[1].words().is_empty(), "port 2 is switched off");
}

#[test]
fn a_phase_needs_its_data_lines_and_octal_needs_both_halves() {
    let rig = Rig::new();
    // Port 1 with its IO[7:4] disabled: four lines still reach it, eight do
    // not, and what does not reach it reads as a pulled-up bus: all ones in
    // the frame's eight bits.
    rig.poke(0x04, 0x0301_0111 & !PCR_IOHEN);
    assert_eq!(rig.frame(0, &[0x38], Lines::QUAD), [0xc7]);
    assert_eq!(rig.frame(0, &[0x38], Lines::OCTAL), [0xff]);
    assert_eq!(rig.memories[0].words(), [(0x38, 4)]);
    // And with IO[3:0] taken from the other controller nothing gets through,
    // though the chip select still opens and closes a frame.
    rig.poke(
        0x04,
        (0x0301_0111 & !(3 << PCR_IOLSRC_SHIFT)) | (2 << PCR_IOLSRC_SHIFT),
    );
    let selects = rig.memories[0].selects();
    assert_eq!(rig.frame(0, &[0x0b], Lines::SINGLE), [0xff]);
    assert_eq!(rig.memories[0].selects(), selects + 1);
    assert_eq!(rig.memories[0].words().len(), 1);
}

#[test]
fn the_registers_keep_only_their_fields_and_refuse_a_debug_write() {
    let rig = Rig::new();
    rig.poke(0x00, u32::MAX);
    assert_eq!(rig.peek(0x00), CR_MASK);
    rig.poke(0x04, u32::MAX);
    assert_eq!(rig.peek(0x04), PCR_MASK);
    assert!(rig.regs().write(0x08, &[0; 4], MemAttrs::DEBUG).is_err());
    assert_eq!(rig.peek(0x08), 0x0705_0333);
    assert!(rig.regs().write(0x0c, &[0; 4], MemAttrs::DEFAULT).is_err());
    assert!(rig.regs().write(0x04, &[0; 2], MemAttrs::DEFAULT).is_err());
}

#[test]
fn the_registers_are_deaf_until_ospimen_and_a_reset_restores_the_routing() {
    let rig = Rig::new();
    let enable = gate::sink(&rig.ospim.shared, gate::ENABLE_PIN, &[WireId::new(1)]).unwrap();
    let reset = gate::sink(&rig.ospim.shared, gate::RESET_PIN, &[WireId::new(2)]).unwrap();
    rig.poke(0x04, 0);
    assert_eq!(rig.peek(0x04), 0, "unclocked: reads zero");
    enable
        .sink
        .set_level(WireId::new(1), 0, crate::core::wire::Level::High);
    assert_eq!(rig.peek(0x04), 0x0301_0111, "and the write was lost");
    rig.poke(0x04, 0);
    assert_eq!(rig.peek(0x04), 0);
    reset
        .sink
        .set_level(WireId::new(2), 0, crate::core::wire::Level::High);
    reset
        .sink
        .set_level(WireId::new(2), 0, crate::core::wire::Level::Low);
    assert_eq!(rig.peek(0x04), 0x0301_0111, "OSPIMRST");
    rig.poke(0x04, 0);
    Device::reset(&rig.ospim, ResetKind::Warm);
    assert_eq!(rig.peek(0x04), 0x0301_0111);
}

fn snapshot(ospim: &Octospim) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("ospim", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ospim", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(ospim, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(ospim: &Octospim, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("ospim", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(ospim, &mut chunk.reader())
}

#[test]
fn a_snapshot_round_trips_and_puts_an_open_frame_back_on_its_port() {
    let saved = Rig::new();
    saved.poke(0x00, 0x0012_0000);
    saved.poke(0x08, 0x0105_0111 & PCR_MASK);
    // A frame open on OCTOSPI1 at the moment of the snapshot.
    saved.controllers[0].select(Some(CS));
    let bytes = snapshot(&saved.ospim);
    assert_eq!(snapshot(&saved.ospim), bytes, "saving moves nothing");

    let restored = Rig::new();
    restore(&restored.ospim, &bytes).unwrap();
    for offset in [0x00, 0x04, 0x08] {
        assert_eq!(restored.peek(offset), saved.peek(offset), "{offset:#x}");
    }
    assert_eq!(snapshot(&restored.ospim), bytes, "an identical state");
    // The port the open frame went to is selected again, without an edge: the
    // memory saw no new frame begin.
    assert_eq!(restored.memories[0].selects(), 0);
    assert!(restored.ospim.shared.ports[0].selected().is_some());

    // A snapshot with reserved bits set is not one this device wrote.
    let mut bad = Rig::new();
    bad.ospim.shared.state.lock().cr = 0x8000_0000;
    let bytes = snapshot(&bad.ospim);
    bad = Rig::new();
    assert!(restore(&bad.ospim, &bytes).is_err());
}

#[test]
fn four_names_for_four_buses_and_the_class_registers() {
    assert!(
        Octospim::new(&Props::new().with("port1", Value::from("ospi1"))).is_err(),
        "a port and a controller bus cannot be one bus"
    );
    assert!(Octospim::new(&Props::new().with("ports", Value::from(2u64))).is_err());
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);

    let schema = schema();
    let rig = Rig::new();
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema.port_named(pin).is_some());
        assert!(Device::sink(&rig.ospim, pin, &[WireId::new(1)]).is_some());
    }
    assert!(Device::region(&rig.ospim, "regs").is_some());
    assert!(Device::region(&rig.ospim, "mem").is_none());
}
