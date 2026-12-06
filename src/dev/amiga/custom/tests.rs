use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::vec;

/// A stand-in chip that records what reached it and answers reads with a
/// fixed pattern. Obviously not a model of anything: it exists to prove the
/// routing, and the routing is all this file promises.
#[derive(Debug)]
struct Probe {
    which: ChipId,
    answer: u16,
    seen: Mutex<Vec<(u16, Option<u16>, Origin)>>,
}

impl Probe {
    fn new(which: ChipId, answer: u16) -> Arc<Probe> {
        Arc::new(Probe {
            which,
            answer,
            seen: Mutex::new(Vec::new()),
        })
    }

    fn seen(&self) -> Vec<(u16, Option<u16>, Origin)> {
        self.seen.lock().clone()
    }
}

impl CustomChip for Probe {
    fn which(&self) -> ChipId {
        self.which
    }

    fn read(&self, reg: &Reg, from: Origin) -> u16 {
        self.seen.lock().push((reg.offset, None, from));
        self.answer
    }

    fn write(&self, reg: &Reg, value: u16, from: Origin) {
        self.seen.lock().push((reg.offset, Some(value), from));
    }
}

/// A stand-in that records only the order it was written in.
#[derive(Debug)]
struct Ordered {
    which: ChipId,
    order: Arc<Mutex<Vec<ChipId>>>,
}

impl CustomChip for Ordered {
    fn which(&self) -> ChipId {
        self.which
    }

    fn read(&self, _: &Reg, _: Origin) -> u16 {
        0
    }

    fn write(&self, _: &Reg, _: u16, _: Origin) {
        self.order.lock().push(self.which);
    }
}

fn custom() -> Custom {
    Custom::new(&Props::new()).expect("no properties to get wrong")
}

/// The same, with a chip data bus attached: what Agnus's bind does, minus
/// Agnus. The handle is the caller's to drive a DMA cycle through.
fn custom_with_dma() -> (Custom, Arc<ChipDataBus>) {
    let c = custom();
    let data = Arc::new(ChipDataBus::new());
    c.bus().attach_data_bus(Arc::clone(&data));
    (c, data)
}

/// `DMACONR`: readable, Agnus and Paula.
const DMACONR: u16 = 0x002;
/// `DMACON`: writable, all three.
const DMACON: u16 = 0x096;
/// `COLOR00`: writable, Denise only.
const COLOR00: u16 = 0x180;
/// `COPCON`: writable, below $040, so never by the copper.
const COPCON: u16 = 0x02e;
/// `BLTCON0`: writable, in the band the copper needs CDANG for.
const BLTCON0: u16 = 0x040;

#[test]
fn a_read_owned_by_two_chips_is_the_or_of_both() {
    let c = custom();
    let agnus = Probe::new(ChipId::AGNUS, 0x4000);
    let paula = Probe::new(ChipId::PAULA, 0x0201);
    c.bus().attach(paula.clone()).unwrap();
    c.bus().attach(agnus.clone()).unwrap();
    assert_eq!(c.bus().read(DMACONR, Origin::cpu()), 0x4201);
    assert_eq!(agnus.seen().len(), 1);
    assert_eq!(paula.seen().len(), 1);
    assert_eq!(c.bus().unclaimed(), 0);
}

#[test]
fn a_write_owned_by_three_chips_reaches_each_in_table_order() {
    let c = custom();
    let order = Arc::new(Mutex::new(Vec::new()));
    // Attached out of order on purpose: delivery follows the appendix, not
    // the machine file.
    for which in [ChipId::PAULA, ChipId::AGNUS, ChipId::DENISE] {
        c.bus()
            .attach(Arc::new(Ordered {
                which,
                order: Arc::clone(&order),
            }))
            .unwrap();
    }
    assert!(c.bus().write(DMACON, 0x8200, Origin::cpu()));
    assert_eq!(
        *order.lock(),
        vec![ChipId::AGNUS, ChipId::DENISE, ChipId::PAULA]
    );
}

#[test]
fn a_chip_hears_only_its_own_registers_in_directions_the_table_allows() {
    let c = custom();
    let agnus = Probe::new(ChipId::AGNUS, 0xffff);
    c.bus().attach(agnus.clone()).unwrap();

    // Denise's register: not Agnus's business.
    assert!(!c.bus().write(COLOR00, 0x0f00, Origin::cpu()));
    // A write to a read-only register, and a read of a write-only one.
    assert!(!c.bus().write(DMACONR, 0x1234, Origin::cpu()));
    let _ = c.bus().read(DMACON, Origin::cpu());
    assert!(agnus.seen().is_empty(), "{:?}", agnus.seen());
    assert_eq!(c.bus().unclaimed(), 3);
}

#[test]
fn an_unreadable_address_answers_with_the_last_cycles_word_once() {
    let (c, data) = custom_with_dma();
    // A bitplane fetch, say: Agnus drove this word onto D15-D0.
    data.drive(0xa55a);
    // A write-only register answers with it...
    assert_eq!(c.bus().read(COLOR00, Origin::cpu()), 0xa55a);
    // ...and that read was itself a cycle nothing drove, so the lines are
    // floating now and the next one gets nothing. A guest polling a
    // write-only register therefore does *not* get a stable answer it
    // could mistake for a real register's, which is exactly the test
    // Appendix C documents.
    assert_eq!(c.bus().read(COLOR00, Origin::cpu()), 0x0000);
    assert_eq!(c.bus().unclaimed(), 2);

    // An offset the appendix leaves blank, and `$1FE`, which it lists as
    // `NO-OP` with no access letter, behave the same way.
    data.drive(0x0ff0);
    assert_eq!(c.bus().read(0x068, Origin::cpu()), 0x0ff0);
    data.drive(0x0ff0);
    assert_eq!(c.bus().read(0x1fe, Origin::cpu()), 0x0ff0);
    assert_eq!(c.bus().unclaimed(), 4);
}

/// A register a chip answers *does* drive the lines, so the word a guest
/// finds at a write-only address afterwards is that chip's.
#[test]
fn a_read_and_a_write_both_drive_the_data_lines() {
    let (c, data) = custom_with_dma();
    c.bus().attach(Probe::new(ChipId::PAULA, 0x4321)).unwrap();
    assert_eq!(c.bus().read(DMACONR, Origin::cpu()), 0x4321);
    assert_eq!(data.word(), 0x4321, "the chip drove its answer");
    assert_eq!(c.bus().read(COLOR00, Origin::cpu()), 0x4321);

    // And a write puts its word there whether or not anything latches it:
    // the board's buffers do that before any chip decides.
    c.bus().write(COLOR00, 0x0765, Origin::cpu());
    assert_eq!(data.word(), 0x0765, "no Denise, and still on the lines");
    assert_eq!(c.bus().read(COLOR00, Origin::cpu()), 0x0765);
}

/// A board with no DMA engine has no chip-bus cycles at all. Nothing
/// drives `D15`–`D0`, the fall-through answers zero, and the counter says
/// how often that was relied on.
#[test]
fn a_board_with_no_dma_engine_reads_zero_and_counts_it() {
    let c = custom();
    assert!(!c.bus().write(COLOR00, 0x0abc, Origin::cpu()));
    assert_eq!(c.bus().read(COLOR00, Origin::cpu()), 0x0000);
    assert_eq!(c.bus().read(0x068, Origin::cpu()), 0x0000);
    assert_eq!(c.bus().floating(), 0x0000);
    // The write to Denise's register with no Denise is a fall-through too.
    assert_eq!(c.bus().unclaimed(), 3);
}

#[test]
fn a_write_to_no_op_is_dropped_and_not_counted() {
    // The copper's padding address. A board with every chip present and a
    // copper list that pads with it must still read zero unclaimed.
    let (c, data) = custom_with_dma();
    c.bus().attach(Probe::new(ChipId::AGNUS, 0)).unwrap();
    data.drive(0x5555);
    assert!(!c.bus().write(0x1fe, 0x0000, Origin::copper(false)));
    assert!(!c.bus().write(0x1fe, 0x1234, Origin::cpu()));
    assert_eq!(c.bus().unclaimed(), 0);
    assert_eq!(c.bus().refused_copper_writes(), 0);
    assert_eq!(
        c.bus().floating(),
        0x1234,
        "nothing latched it, and the buffers put it on the lines anyway"
    );
}

#[test]
fn the_copper_is_held_to_the_star_and_tilde_columns() {
    let c = custom();
    let agnus = Probe::new(ChipId::AGNUS, 0);
    c.bus().attach(agnus.clone()).unwrap();

    // Below $040: never, danger bit or not.
    assert!(!c.bus().write(COPCON, 2, Origin::copper(false)));
    assert!(!c.bus().write(COPCON, 2, Origin::copper(true)));
    // $040-$07E: only with the danger bit.
    assert!(!c.bus().write(BLTCON0, 1, Origin::copper(false)));
    assert!(c.bus().write(BLTCON0, 1, Origin::copper(true)));
    // $080 and up: always. COP1LCH.
    assert!(c.bus().write(0x080, 0, Origin::copper(false)));
    // And the processor is not the copper.
    assert!(c.bus().write(COPCON, 2, Origin::cpu()));

    assert_eq!(c.bus().refused_copper_writes(), 3);
    let offsets: Vec<u16> = agnus.seen().iter().map(|s| s.0).collect();
    assert_eq!(offsets, vec![BLTCON0, 0x080, COPCON]);
}

#[test]
fn an_ecs_copper_is_held_to_appendix_c_instead() {
    let c = custom();
    let agnus = Probe::new(ChipId::AGNUS, 0);
    c.bus().attach(agnus.clone()).unwrap();

    // Danger clear: "$DFF03E through $DFF07E", the blitter block among
    // them, and everything above; nothing below.
    assert!(!c.bus().write(COPCON, 2, Origin::ecs_copper(false)));
    assert!(c.bus().write(BLTCON0, 1, Origin::ecs_copper(false)));
    assert!(c.bus().write(0x080, 0, Origin::ecs_copper(false)));
    // Danger set: "all of the Amiga chip registers".
    assert!(c.bus().write(COPCON, 2, Origin::ecs_copper(true)));

    assert_eq!(c.bus().refused_copper_writes(), 1);
    let offsets: Vec<u16> = agnus.seen().iter().map(|s| s.0).collect();
    assert_eq!(offsets, vec![BLTCON0, 0x080, COPCON]);
}

#[test]
fn a_debugger_moves_no_counter_and_disturbs_no_bus() {
    let (c, data) = custom_with_dma();
    let paula = Probe::new(ChipId::PAULA, 0x0010);
    c.bus().attach(paula.clone()).unwrap();
    data.drive(0x0555);
    let unclaimed = c.bus().unclaimed();

    // A debugger sees exactly what the guest would — the undriven lines
    // are what the guest would latch, so hiding them would be the lie —
    // and is not a cycle: it drives nothing, takes nothing, counts
    // nothing. Reading the same write-only address three times over says
    // so, where a guest's second read would already have got zero.
    let debug = Origin::cpu().for_debug(true);
    for _ in 0..3 {
        assert_eq!(c.bus().read(COLOR00, debug), 0x0555);
    }
    assert_eq!(c.bus().read(DMACONR, debug), 0x0010);
    c.bus().write(COLOR00, 0x0999, debug);

    assert_eq!(c.bus().unclaimed(), unclaimed);
    assert_eq!(c.bus().floating(), 0x0555);
    // The chip was told it was a debugger, which is the half of the
    // contract only the chip can keep.
    assert!(paula.seen().iter().all(|s| s.2.debug));
}

#[test]
fn attach_refuses_a_second_chip_of_a_kind_and_a_chip_that_is_two() {
    let c = custom();
    c.bus().attach(Probe::new(ChipId::AGNUS, 0)).unwrap();
    assert!(c.bus().attach(Probe::new(ChipId::AGNUS, 0)).is_err());
    assert!(
        c.bus()
            .attach(Probe::new(ChipId::DENISE | ChipId::PAULA, 0))
            .is_err()
    );
    assert!(c.bus().attach(Probe::new(ChipId::NONE, 0)).is_err());
    assert_eq!(c.bus().attached(), ChipId::AGNUS);
}

#[test]
fn the_window_takes_words_and_bytes_and_nothing_wider_or_odd() {
    let (c, data) = custom_with_dma();
    assert_eq!(c.region("").unwrap().len(), 0x200);
    let ops = Window {
        bus: Arc::clone(c.bus()),
    };

    // `JOY0DAT` at $00A, Denise's and readable, so the byte order on the
    // wire is a register's answer rather than the undriven lines'.
    c.bus().attach(Probe::new(ChipId::DENISE, 0x0f00)).unwrap();
    let mut word = [0u8; 2];
    ops.read(0x00a, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(word, [0x0f, 0x00], "big-endian on the wire");
    // And a write-only register answers with the lines, big-endian too.
    data.drive(0x0f00);
    ops.read(0x180, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(word, [0x0f, 0x00]);

    let mut byte = [0u8; 1];
    assert!(ops.read(0x180, &mut byte, MemAttrs::DEFAULT).is_ok());
    assert!(ops.read(0x181, &mut word, MemAttrs::DEFAULT).is_err());
    assert!(ops.read(0x200, &mut word, MemAttrs::DEFAULT).is_err());
    assert!(ops.read(0x200, &mut byte, MemAttrs::DEFAULT).is_err());
    let mut long = [0u8; 4];
    assert!(ops.read(0x180, &mut long, MemAttrs::DEFAULT).is_err());
    assert!(ops.write(0x181, &[1, 2], MemAttrs::DEFAULT).is_err());
    let k = ops.constraints();
    assert_eq!(
        (k.min, k.max, k.endian, k.allow_bulk),
        (Width::U8, Width::U16, Endian::Big, false)
    );
}

#[test]
fn a_byte_read_is_a_word_read_that_keeps_the_strobed_half() {
    let c = custom();
    let paula = Probe::new(ChipId::PAULA, 0x1234);
    c.bus().attach(paula.clone()).unwrap();
    let ops = Window {
        bus: Arc::clone(c.bus()),
    };
    let mut byte = [0u8; 1];
    // `DMACONR` at $002: UDS alone (the even address) is the upper half...
    ops.read(0x002, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [0x12]);
    // ...and LDS alone (the odd address) the lower.
    ops.read(0x003, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [0x34]);
    // Each was a whole read of the register as far as the chip knows: it
    // has no strobe to say which half was wanted, so a register that
    // clears on read clears on either byte.
    let seen = paula.seen();
    assert_eq!(seen.len(), 2);
    assert!(seen.iter().all(|s| s.0 == 0x002 && s.1.is_none()));
}

#[test]
fn a_byte_write_stores_the_byte_in_both_halves_at_either_address() {
    let c = custom();
    let denise = Probe::new(ChipId::DENISE, 0);
    c.bus().attach(denise.clone()).unwrap();
    let ops = Window {
        bus: Arc::clone(c.bus()),
    };
    // `COLOR00` at $180. A byte at the even address is not "the high half,
    // low half kept", and a byte at the odd one is not "the low half, high
    // half kept": both drive one word with the byte twice.
    ops.write(0x180, &[0x0a], MemAttrs::DEFAULT).unwrap();
    ops.write(0x181, &[0x05], MemAttrs::DEFAULT).unwrap();
    let writes: Vec<(u16, Option<u16>)> = denise.seen().iter().map(|s| (s.0, s.1)).collect();
    assert_eq!(
        writes,
        vec![(0x180, Some(0x0a0a)), (0x180, Some(0x0505))],
        "MC68000UM Table 3-1: the byte on D15-D8 and D7-D0 alike"
    );
}

#[test]
fn a_byte_read_of_an_undriven_register_is_half_of_the_floating_bus() {
    // The access Kickstart 2.04 makes: `$DFF07D`, the low half of
    // `DENISEID`, on a board where nothing answers it. Appendix C (p. 299):
    // "whatever value is left over on the bus from the last cycle" -- and
    // the last cycle is Agnus's, not the processor's own previous write.
    let (c, data) = custom_with_dma();
    let ops = Window {
        bus: Arc::clone(c.bus()),
    };
    data.drive(0x0fc3);
    let mut byte = [0u8; 1];
    ops.read(0x07d, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [0xc3]);
    // The whole word was taken, not half of it: the strobe selects which
    // half the processor keeps, and the lines are floating either way.
    data.drive(0x0fc3);
    ops.read(0x07c, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [0x0f]);
    ops.read(0x07c, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte, [0x00], "and a second read gets nothing");
}

#[test]
fn a_debugger_byte_access_disturbs_nothing() {
    let (c, data) = custom_with_dma();
    let paula = Probe::new(ChipId::PAULA, 0x00ff);
    c.bus().attach(paula.clone()).unwrap();
    data.drive(0x0555);
    let ops = Window {
        bus: Arc::clone(c.bus()),
    };
    let debug = MemAttrs {
        debug: true,
        ..MemAttrs::DEFAULT
    };
    let mut byte = [0u8; 1];
    ops.read(0x003, &mut byte, debug).unwrap();
    assert_eq!(byte, [0xff]);
    ops.write(0x181, &[0x99], debug).unwrap();
    assert_eq!(c.bus().floating(), 0x0555);
    assert!(paula.seen().iter().all(|s| s.2.debug));
}

#[test]
fn the_bus_is_published_and_the_region_is_named() {
    let c = custom();
    let export = c.export(ExportId::CUSTOM_BUS).expect("published");
    let bus = Arc::clone(export.opaque().unwrap())
        .downcast::<CustomBus>()
        .expect("a CustomBus");
    assert!(Arc::ptr_eq(&bus, c.bus()));
    assert!(c.export(ExportId::TIMEBASE).is_none());
    assert!(c.region("regs").is_some());
    assert!(c.region("agnus").is_none());
}

#[test]
fn a_reset_clears_the_counters_and_keeps_the_wiring() {
    let (c, data) = custom_with_dma();
    c.bus().attach(Probe::new(ChipId::DENISE, 0)).unwrap();
    c.bus().write(0x068, 0x1234, Origin::cpu());
    assert_eq!(c.bus().unclaimed(), 1);
    data.drive(0x1234);
    Device::reset(&c, ResetKind::Cold);
    assert_eq!(c.bus().unclaimed(), 0);
    assert_eq!(c.bus().attached(), ChipId::DENISE, "wiring, not state");
    // The chip data bus survives too: it is the attachment that is wiring,
    // and the word on it belongs to the chip that drives it -- Agnus
    // clears it in its own reset, and this device drives nothing.
    assert_eq!(c.bus().floating(), 0x1234);
    data.clear();
    assert_eq!(c.bus().floating(), 0);
}

fn snapshot(c: &Custom) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("custom", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("custom", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(c, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = custom();
    saved.bus().attach(Probe::new(ChipId::AGNUS, 0)).unwrap();
    saved.bus().write(0x068, 0x0bad, Origin::cpu());
    saved.bus().write(COPCON, 0, Origin::copper(false));
    let bytes = snapshot(&saved);

    let restored = custom();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("custom", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    assert_eq!(
        snapshot(&restored),
        bytes,
        "identical state after a round trip"
    );
    // The word on the chip data bus is not in this chunk: it belongs to
    // the chip that drives it, and a board with no Agnus never had one.
    assert_eq!(restored.bus().floating(), 0x0000);
    assert_eq!(restored.bus().unclaimed(), 1);
    assert_eq!(restored.bus().refused_copper_writes(), 1);
}

#[test]
fn the_class_constructs_through_the_registry_and_rejects_a_typo() {
    let mut reg = crate::core::Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    assert_eq!(
        reg.create(CLASS_NAME, &Props::new()).unwrap().class().name,
        CLASS_NAME
    );
    let typo = Props::new().with("agnus", crate::core::props::Value::from(1u64));
    assert!(Custom::new(&typo).is_err());
}
