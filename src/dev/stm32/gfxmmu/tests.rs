//! Tests for the GFXMMU, against RM0456 Rev 7 §21 — its worked example
//! first.

use super::*;

use crate::core::space::{RamStore, RegionKind};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// Where the test maps things: the virtual buffers where a U5G9 has them,
/// and 1 MiB of RAM at `0x2000_0000`.
const VB: u64 = 0x2400_0000;
const RAM: u64 = 0x2000_0000;

struct Rig {
    dev: Gfxmmu,
    space: Arc<AddressSpace>,
    ram: Arc<RamStore>,
}

impl Rig {
    fn new() -> Rig {
        let space = Arc::new(AddressSpace::new("mem", 32));
        let ram = Arc::new(RamStore::new(0x10_0000));
        space
            .topology()
            .map(Arc::new(Region::ram("ram", Arc::clone(&ram))), RAM)
            .expect("maps");
        let dev = Gfxmmu::build();
        space
            .topology()
            .map(Device::region(&dev, "vb").unwrap(), VB)
            .expect("maps");
        dev.attach_bus(&space, RequesterId::ANONYMOUS);
        Rig { dev, space, ram }
    }

    fn regs(&self) -> Arc<dyn MemOps> {
        match Device::region(&self.dev, "regs").unwrap().kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            _ => panic!("an I/O region"),
        }
    }

    fn poke(&self, offset: u64, value: u32) {
        self.regs()
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        self.regs()
            .read(offset, &mut b, MemAttrs::DEBUG)
            .expect("a word read");
        u32::from_le_bytes(b)
    }

    /// Line `line`: enabled, blocks `first..=last`, block 0 at `offset`.
    fn line(&self, line: u64, first: u32, last: u32, offset: u32) {
        self.poke(LUT + 8 * line, LUTL_EN | (first << 8) | (last << 16));
        self.poke(LUT + 8 * line + 4, offset);
    }
}

#[test]
fn rm0456_s_worked_example_maps_where_the_manual_says() {
    // §21.4.2, "Example of calculation": buffer 0 physically at 0xC020_0000;
    // line 0 shows blocks 7-16, line 1 blocks 6-17.
    let rig = Rig::new();
    rig.poke(B0CR, 0xc000_0000 | 0x20_0000);
    rig.line(0, 7, 16, 0x3f_ff90);
    rig.line(1, 6, 17, 0x40);
    let at = |line: u64, block: u64| rig.dev.translate(line * 4096 + block * 16);
    assert_eq!(at(0, 7), Translation::Mapped(0xc020_0000));
    assert_eq!(at(0, 16), Translation::Mapped(0xc020_0090));
    assert_eq!(at(1, 6), Translation::Mapped(0xc020_00a0));
    assert_eq!(at(1, 17), Translation::Mapped(0xc020_0150));
    // Outside the visible blocks, and on a disabled line, nothing.
    assert_eq!(at(0, 6), Translation::Unmapped);
    assert_eq!(at(0, 17), Translation::Unmapped);
    assert_eq!(at(2, 7), Translation::Unmapped);
    // The byte within the block is kept.
    assert_eq!(
        rig.dev.translate(7 * 16 + 5),
        Translation::Mapped(0xc020_0005)
    );
}

#[test]
fn the_buffers_have_their_own_base_and_the_lut_is_shared() {
    let rig = Rig::new();
    rig.poke(B0CR, 0x2000_0000);
    rig.poke(B0CR + 12, 0x2000_0000 | 0x8_0000);
    rig.line(3, 0, 255, 0x100);
    assert_eq!(
        rig.dev.translate(3 * 4096),
        Translation::Mapped(0x2000_0100)
    );
    assert_eq!(
        rig.dev.translate(3 * BUFFER_BYTES + 3 * 4096 + 0x20),
        Translation::Mapped(0x2008_0120),
        "buffer 3, same line, its own base"
    );
}

#[test]
fn accesses_through_the_virtual_buffers_reach_memory_and_dvr_answers_the_rest() {
    let rig = Rig::new();
    rig.poke(B0CR, RAM as u32);
    rig.poke(DVR, 0x4433_2211);
    // Line 0: blocks 2-3 at physical 0; line 1: blocks 0-1 right after.
    rig.line(0, 2, 3, (-0x20i32 as u32) & 0x3f_fff0);
    rig.line(1, 0, 1, 0x20);
    let attrs = MemAttrs::DEFAULT;
    rig.space
        .write(VB + 0x20, Width::U32, 0xcafe_f00d, attrs)
        .unwrap();
    rig.space
        .write(VB + 4096 + 0x1c, Width::U32, 0x0bad_beef, attrs)
        .unwrap();
    let mut word = [0u8; 4];
    rig.ram.read_at(0, &mut word).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0xcafe_f00d);
    rig.ram.read_at(0x20 + 0x1c, &mut word).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x0bad_beef);
    // A line read across mapped and unmapped blocks: DV in the gaps, each
    // byte its own lane.
    let mut line = [0u8; 0x40];
    rig.space.read_bytes(VB, &mut line, attrs).unwrap();
    assert_eq!(&line[0..4], &[0x11, 0x22, 0x33, 0x44]);
    assert_eq!(&line[0x20..0x24], &0xcafe_f00du32.to_le_bytes());
    let mut byte = [0u8; 1];
    rig.space.read_bytes(VB + 0x13, &mut byte, attrs).unwrap();
    assert_eq!(byte[0], 0x44, "lane 3 of DV");
    // A write to an unmapped block goes nowhere.
    rig.space
        .write(VB + 0x100, Width::U32, 0xffff_ffff, attrs)
        .unwrap();
    rig.ram.read_at(0x40, &mut word).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0);
}

#[test]
fn the_192_block_mode_has_3072_byte_lines() {
    let rig = Rig::new();
    rig.poke(B0CR, RAM as u32);
    rig.poke(CR, CR_192BM);
    rig.line(1, 0, 191, 0x400);
    assert_eq!(rig.dev.translate(3072), Translation::Mapped(RAM + 0x400));
    assert_eq!(
        rig.dev.translate(3072 + 191 * 16 + 15),
        Translation::Mapped(RAM + 0x400 + 191 * 16 + 15)
    );
    // Past line 1023 the buffer maps nothing.
    assert_eq!(rig.dev.translate(1024 * 3072), Translation::Unmapped);
}

#[test]
fn an_overflow_sets_its_buffer_s_flag_and_the_interrupt() {
    let rig = Rig::new();
    rig.poke(B0CR + 4, 0x7f_fff0);
    rig.line(0, 0, 255, 0x100);
    assert_eq!(rig.dev.translate(BUFFER_BYTES), Translation::Overflow(1));
    rig.poke(CR, 1 << 1);
    let mut word = [0u8; 4];
    rig.space
        .read_bytes(VB + BUFFER_BYTES, &mut word, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(rig.peek(SR), 0, "a debug access raises nothing");
    rig.space
        .read_bytes(VB + BUFFER_BYTES, &mut word, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(rig.peek(SR), 1 << 1, "B1OF");
    assert_eq!(rig.dev.irq_level(), Level::High);
    rig.poke(FCR, 1 << 1);
    assert_eq!(rig.peek(SR), 0);
    assert_eq!(rig.dev.irq_level(), Level::Low);
}

#[test]
fn a_bus_error_behind_is_amef() {
    let rig = Rig::new();
    // Buffer 0 into nothing.
    rig.poke(B0CR, 0x6000_0000);
    rig.line(0, 0, 0, 0);
    let mut word = [0u8; 4];
    assert!(
        rig.space
            .read_bytes(VB, &mut word, MemAttrs::DEFAULT)
            .is_err()
    );
    assert_eq!(rig.peek(SR), SR_AMEF);
}

#[test]
fn the_lut_takes_its_low_word_on_the_high_word_s_write() {
    let rig = Rig::new();
    rig.poke(LUT + 8 * 5, LUTL_EN | (1 << 8) | (2 << 16));
    assert_eq!(rig.peek(LUT + 8 * 5), 0, "buffered until LUT5H");
    rig.poke(LUT + 8 * 5 + 4, 0xffff_ffff);
    assert_eq!(rig.peek(LUT + 8 * 5), 0x0002_0101);
    assert_eq!(rig.peek(LUT + 8 * 5 + 4), 0x003f_fff0, "LO[21:4]");
    // CR: FC goes with CL; reserved bits stay clear; CCR completes at once.
    rig.poke(CR, u32::MAX);
    assert_eq!(rig.peek(CR), 0x0073_1fdf);
    rig.poke(CR, 1 << 11);
    assert_eq!(rig.peek(CR), 0, "FC needs CL");
    rig.poke(CCR, 3);
    assert_eq!(rig.peek(CCR), 0);
}

#[test]
fn a_snapshot_round_trips_to_identical_bytes() {
    let rig = Rig::new();
    rig.poke(B0CR + 8, 0x3000_1230);
    rig.poke(DVR, 0x1234_5678);
    rig.poke(CR, CR_192BM | 1);
    rig.line(1023, 4, 200, 0x3f_fff0);
    rig.poke(LUT, 0x0001_0001);
    let save = |d: &Gfxmmu| {
        let mut shape = MachineShape::new();
        shape.add_device("gfxmmu", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gfxmmu", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(d, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&rig.dev);
    let restored = Gfxmmu::build();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gfxmmu", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(save(&restored), bytes, "an identical state hash");
    assert_eq!(
        restored.translate(BUFFER_BYTES * 2 + 1023 * 3072 + 4 * 16),
        rig.dev.translate(BUFFER_BYTES * 2 + 1023 * 3072 + 4 * 16)
    );
}
