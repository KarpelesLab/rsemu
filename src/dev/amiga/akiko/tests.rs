use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::vec::Vec;

fn akiko() -> Akiko {
    Akiko::bare()
}

/// Read `len` bytes at `at` the way the processor would.
fn read(a: &Akiko, at: u64, len: usize) -> u32 {
    let mut buf = [0u8; 4];
    MemOps::read(&*a.regs, at, &mut buf[..len], MemAttrs::DEFAULT).unwrap();
    let mut v = 0u32;
    for b in &buf[..len] {
        v = v << 8 | u32::from(*b);
    }
    v
}

fn write(a: &Akiko, at: u64, bytes: &[u8]) {
    MemOps::write(&*a.regs, at, bytes, MemAttrs::DEFAULT).unwrap();
}

/// A longword written the way this tree's 68000 core writes one: two word
/// cycles, high half first.
fn write_long(a: &Akiko, at: u64, value: u32) {
    let b = value.to_be_bytes();
    write(a, at, &b[0..2]);
    write(a, at + 2, &b[2..4]);
}

/// The same longword with the *low* half first, which is what a
/// read-modify-write puts on the bus.
fn write_long_low_first(a: &Akiko, at: u64, value: u32) {
    let b = value.to_be_bytes();
    write(a, at + 2, &b[2..4]);
    write(a, at, &b[0..2]);
}

fn read_long(a: &Akiko, at: u64) -> u32 {
    read(a, at, 2) << 16 | read(a, at + 2, 2)
}

// -- the identification --------------------------------------------------

#[test]
fn the_identification_reads_the_same_at_every_width_and_cannot_be_written() {
    let a = akiko();
    assert_eq!(read(&a, 0, 4), ID);
    assert_eq!(read(&a, 2, 2), ID & 0xFFFF);
    assert_eq!(read(&a, 0, 1), ID >> 24);
    write_long(&a, 0, 0);
    assert_eq!(read(&a, 0, 4), ID);
}

/// The register file repeats through the window; nothing observed reads
/// above `$3F`, but the select is 32 KiB wide.
#[test]
fn the_file_repeats_every_sixty_four_bytes() {
    let a = akiko();
    assert_eq!(read(&a, REGISTERS, 4), ID);
    assert_eq!(read(&a, WINDOW - REGISTERS, 4), ID);
}

// -- the corner turn -----------------------------------------------------

/// The transform, computed a second way: thirty-two columns of a bit
/// matrix, assembled here rather than by calling `corner_turn`.
fn planes_by_hand(chunky: &[u8; C2P_PIXELS]) -> [u32; C2P_WORDS] {
    let mut out = [0u32; C2P_WORDS];
    for (p, plane) in out.iter_mut().enumerate() {
        let mut bits = 0u32;
        for pixel in chunky {
            bits = bits << 1 | u32::from(pixel >> p & 1);
        }
        *plane = bits;
    }
    out
}

#[test]
fn the_corner_turn_is_a_transposed_bit_matrix() {
    for seed in [0u8, 1, 0x55, 0x99, 0xFF] {
        let mut chunky = [0u8; C2P_PIXELS];
        for (i, c) in chunky.iter_mut().enumerate() {
            *c = seed.wrapping_mul(i as u8).wrapping_add(i as u8);
        }
        assert_eq!(corner_turn(&chunky), planes_by_hand(&chunky));
    }
}

/// The one the CD32's own ROM performs, and the numbers it insists on:
/// thirty-two pixels of `55 55 00 00` give alternating `$CCCCCCCC` and
/// zero, plane 0 first.
#[test]
fn the_converter_answers_what_the_rom_checks_for() {
    let a = akiko();
    for _ in 0..C2P_WORDS {
        write_long(&a, off::C2P, 0x5555_0000);
    }
    for plane in 0..C2P_WORDS {
        let want = if plane % 2 == 0 { 0xCCCC_CCCC } else { 0 };
        assert_eq!(read_long(&a, off::C2P), want, "plane {plane}");
    }
}

/// The port fills a byte at a time in **bus order**, so the two word
/// cycles a `MOVE.L` puts out land exactly as four byte writes would.
///
/// The other order is a read-modify-write, which nothing does to a
/// write-only converter port; it is asserted here to be *different*, so
/// that the model's rule is written down rather than assumed harmless.
#[test]
fn the_port_fills_in_bus_order() {
    let by_word = akiko();
    let by_byte = akiko();
    let reversed = akiko();
    for _ in 0..C2P_WORDS {
        write_long(&by_word, off::C2P, 0x0123_4567);
        for b in [0x01u8, 0x23, 0x45, 0x67] {
            write(&by_byte, off::C2P, &[b]);
        }
        write_long_low_first(&reversed, off::C2P, 0x0123_4567);
    }
    let mut differs = false;
    for _ in 0..C2P_WORDS {
        let word = read_long(&by_word, off::C2P);
        assert_eq!(word, read_long(&by_byte, off::C2P));
        differs |= word != read_long(&reversed, off::C2P);
    }
    assert!(differs, "a low-half-first long is not the same matrix");
}

/// One pointer serves both sides: thirty-two bytes in brings it back to
/// the start, which is why the first read is plane 0.
#[test]
fn the_pointer_wraps_at_thirty_two_bytes() {
    let a = akiko();
    for i in 0..C2P_WORDS as u32 {
        write_long(&a, off::C2P, i * 0x0101_0101);
    }
    let first = read_long(&a, off::C2P);
    for _ in 1..C2P_WORDS {
        let _ = read_long(&a, off::C2P);
    }
    assert_eq!(read_long(&a, off::C2P), first);
}

// -- the EEPROM ----------------------------------------------------------

/// A bit-banging master, driving the same two bits the CD32's ROM does.
struct Master<'a> {
    akiko: &'a Akiko,
    /// Whether this end is driving SDA at all.
    sda_out: bool,
}

impl Master<'_> {
    fn new(akiko: &Akiko) -> Master<'_> {
        Master {
            akiko,
            sda_out: true,
        }
    }

    fn put(&self, scl: bool, sda: bool) {
        let mut v = SCL_DRIVE;
        if self.sda_out {
            v |= SDA_DRIVE;
        }
        if scl {
            v |= SCL_LEVEL;
        }
        if sda {
            v |= SDA_LEVEL;
        }
        write_long(self.akiko, off::NVRAM, v);
    }

    fn start(&mut self) {
        self.sda_out = true;
        self.put(true, true);
        self.put(true, false);
        self.put(false, false);
    }

    fn stop(&mut self) {
        self.sda_out = true;
        self.put(false, false);
        self.put(true, false);
        self.put(true, true);
    }

    /// Clock out eight bits and return whether the slave acknowledged.
    fn send(&mut self, byte: u8) -> bool {
        self.sda_out = true;
        for i in (0..8).rev() {
            let bit = byte >> i & 1 != 0;
            self.put(false, bit);
            self.put(true, bit);
            self.put(false, bit);
        }
        self.sda_out = false;
        self.put(false, true);
        self.put(true, true);
        let ack = read_long(self.akiko, off::NVRAM) & SDA_LEVEL == 0;
        self.put(false, true);
        self.sda_out = true;
        ack
    }

    /// Clock in eight bits, then acknowledge or not.
    fn receive(&mut self, more: bool) -> u8 {
        self.sda_out = false;
        let mut byte = 0u8;
        for _ in 0..8 {
            self.put(false, true);
            self.put(true, true);
            let bit = read_long(self.akiko, off::NVRAM) & SDA_LEVEL != 0;
            byte = byte << 1 | u8::from(bit);
            self.put(false, true);
        }
        self.sda_out = true;
        let ack = !more;
        self.put(false, ack);
        self.put(true, ack);
        self.put(false, ack);
        byte
    }
}

#[test]
fn the_eeprom_acknowledges_its_own_address_and_nothing_else() {
    let a = akiko();
    let mut m = Master::new(&a);
    m.start();
    assert!(m.send(0xA0), "$A0 is a 24C08 being addressed for writing");
    m.stop();
    m.start();
    assert!(!m.send(0xC0), "$C0 is nobody");
    m.stop();
}

#[test]
fn a_byte_written_comes_back_out() {
    let a = akiko();
    let mut m = Master::new(&a);
    m.start();
    assert!(m.send(0xA0));
    assert!(m.send(0x40), "the word address");
    assert!(m.send(0x5A), "the byte");
    m.stop();
    assert_eq!(a.nvram()[0x40], 0x5A);

    m.start();
    assert!(m.send(0xA0));
    assert!(m.send(0x40));
    m.start();
    assert!(m.send(0xA1), "addressed for reading");
    assert_eq!(m.receive(false), 0x5A);
    m.stop();
}

/// The two page bits in the device address are the top of the word
/// address on a 24C08, not a chip select.
#[test]
fn the_page_bits_reach_the_upper_three_quarters() {
    let a = akiko();
    let mut m = Master::new(&a);
    m.start();
    assert!(m.send(0xA6), "page 3");
    assert!(m.send(0x10));
    assert!(m.send(0x99));
    m.stop();
    assert_eq!(a.nvram()[0x310], 0x99);
}

#[test]
fn a_sequential_read_walks_on() {
    let a = akiko();
    let mut cells = [0xFFu8; NVRAM_BYTES];
    cells[0..4].copy_from_slice(&[1, 2, 3, 4]);
    a.set_nvram(cells);

    let mut m = Master::new(&a);
    m.start();
    assert!(m.send(0xA0));
    assert!(m.send(0x00));
    m.start();
    assert!(m.send(0xA1));
    assert_eq!(m.receive(true), 1);
    assert_eq!(m.receive(true), 2);
    assert_eq!(m.receive(true), 3);
    assert_eq!(m.receive(false), 4);
    m.stop();
}

/// An erased part reads `$FF`, which is what a floating-gate cell that has
/// never been written holds.
#[test]
fn a_fresh_part_is_erased() {
    let a = akiko();
    assert!(a.nvram().iter().all(|b| *b == 0xFF));
}

/// A pin nobody drives is pulled up; either end may pull it down.
#[test]
fn a_released_pin_reads_high() {
    let a = akiko();
    write_long(&a, off::NVRAM, 0);
    assert_eq!(
        read_long(&a, off::NVRAM) & (SCL_LEVEL | SDA_LEVEL),
        SCL_LEVEL | SDA_LEVEL
    );
    write_long(&a, off::NVRAM, SCL_DRIVE | SDA_DRIVE);
    assert_eq!(read_long(&a, off::NVRAM) & (SCL_LEVEL | SDA_LEVEL), 0);
}

// -- the controller's registers -----------------------------------------

/// The write test the ROM does at `$25` before it will go on.
#[test]
fn the_configuration_register_holds_what_is_put_in_it() {
    let a = akiko();
    assert_eq!(read(&a, 0x25, 1), 0);
    write(&a, 0x25, &[0x80]);
    assert_eq!(read(&a, 0x25, 1), 0x80);
    write(&a, 0x25, &[0x00]);
    assert_eq!(read(&a, 0x25, 1), 0);
}

/// The interrupt pair: only bits 31–24 of the enable answer, and the
/// request is the controller's to set, which nothing here does.
#[test]
fn the_enable_takes_the_top_byte_and_the_request_does_not_move() {
    let a = akiko();
    write_long(&a, off::INTENA, 0x1800_1234);
    assert_eq!(read_long(&a, off::INTENA), 0x1800_0000);
    write_long(&a, off::INTREQ, 0xFFFF_FFFF);
    assert_eq!(read_long(&a, off::INTREQ), 0);
}

/// The pointers the ROM programs are stored and read back, and nothing
/// walks them.
#[test]
fn the_ring_pointers_are_storage() {
    let a = akiko();
    write_long(&a, 0x10, 0x0001_0000);
    write_long(&a, 0x14, 0x001F_E400);
    assert_eq!(read_long(&a, 0x10), 0x0001_0000);
    assert_eq!(read_long(&a, 0x14), 0x001F_E400);
    write_long(&a, off::CHIP_INDICES, 0xFFFF_FFFF);
    assert_eq!(read_long(&a, off::CHIP_INDICES), 0);
}

// -- the debugger --------------------------------------------------------

#[test]
fn a_debugger_reads_without_moving_and_may_not_write() {
    let a = akiko();
    for _ in 0..C2P_WORDS {
        write_long(&a, off::C2P, 0x5555_0000);
    }
    let mut buf = [0u8; 4];
    MemOps::read(&*a.regs, off::C2P, &mut buf, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_be_bytes(buf), 0xCCCC_CCCC);
    MemOps::read(&*a.regs, off::C2P, &mut buf, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_be_bytes(buf), 0xCCCC_CCCC);
    assert_eq!(read_long(&a, off::C2P), 0xCCCC_CCCC);

    assert!(MemOps::write(&*a.regs, off::C2P, &[0, 0], MemAttrs::DEBUG).is_err());
    assert!(MemOps::write(&*a.regs, off::NVRAM, &[0, 0], MemAttrs::DEBUG).is_err());
}

/// A debug read of `$30` does not step the EEPROM's bus either: the wires
/// are where the register left them.
#[test]
fn a_debug_read_does_not_clock_the_eeprom() {
    let a = akiko();
    let mut m = Master::new(&a);
    m.start();
    assert!(m.send(0xA0));
    let mut buf = [0u8; 4];
    for _ in 0..8 {
        MemOps::read(&*a.regs, off::NVRAM, &mut buf, MemAttrs::DEBUG).unwrap();
    }
    assert!(m.send(0x20));
    assert!(m.send(0x77));
    m.stop();
    assert_eq!(a.nvram()[0x20], 0x77);
}

// -- snapshots -----------------------------------------------------------

fn snapshot(a: &Akiko) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("akiko", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("akiko", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(a, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_and_resumes_identically() {
    let saved = akiko();
    let mut m = Master::new(&saved);
    m.start();
    assert!(m.send(0xA0));
    assert!(m.send(0x11));
    assert!(m.send(0x22));
    m.stop();
    write_long(&saved, off::INTENA, 0x1800_0000);
    write_long(&saved, 0x10, 0x0001_0000);
    for _ in 0..C2P_WORDS {
        write_long(&saved, off::C2P, 0x5555_0000);
    }
    let _ = read_long(&saved, off::C2P);

    let bytes = snapshot(&saved);
    let restored = akiko();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("akiko", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&restored), bytes);

    assert_eq!(read_long(&restored, off::C2P), read_long(&saved, off::C2P));
    assert_eq!(restored.nvram()[0x11], 0x22);
    assert_eq!(snapshot(&restored), snapshot(&saved));
}

/// A snapshot taken in the middle of a two-wire transfer resumes it. The
/// processor that is bit-banging the bus is restored mid-routine and
/// carries on clocking, so the part has to be where it was: addressed,
/// with its word address latched and, on a read, the bit it was
/// presenting still on SDA.
#[test]
fn a_snapshot_in_the_middle_of_a_transfer_resumes_the_transfer() {
    let restore = |from: &Akiko| {
        let bytes = snapshot(from);
        let to = akiko();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("akiko", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&to, &mut chunk.reader()).unwrap();
        assert_eq!(snapshot(&to), bytes, "a round trip is a fixed point");
        to
    };
    let mut cells = [0xFFu8; NVRAM_BYTES];
    cells[0x120] = 0xA5;
    cells[0x121] = 0x3C;

    // A write, cut between the word address and the data byte.
    let saved = akiko();
    saved.set_nvram(cells);
    let mut m = Master::new(&saved);
    m.start();
    assert!(m.send(0xA2), "device address, page 1, write");
    assert!(m.send(0x30), "word address");
    let restored = restore(&saved);
    let mut m = Master::new(&restored);
    m.sda_out = true;
    assert!(
        m.send(0x77),
        "the data byte is acknowledged: still addressed"
    );
    m.stop();
    assert_eq!(
        restored.nvram()[0x130],
        0x77,
        "and lands on the latched address"
    );

    // A random read, cut after the read address byte: the part is
    // presenting the first bit of the cell at $120.
    let saved = akiko();
    saved.set_nvram(cells);
    let mut m = Master::new(&saved);
    m.start();
    assert!(m.send(0xA2));
    assert!(m.send(0x20));
    m.start();
    assert!(m.send(0xA3), "device address, page 1, read");
    let restored = restore(&saved);
    let mut m = Master::new(&restored);
    assert_eq!(m.receive(true), 0xA5);
    // And cut again between two bytes of the same sequential read.
    let again = restore(&restored);
    let mut m = Master::new(&again);
    assert_eq!(m.receive(false), 0x3C);
    m.stop();
}

/// A version-1 chunk — the cells and nothing after them — loads into this
/// build with the part idle, which is what the build that wrote it did.
#[test]
fn a_v1_chunk_loads_into_this_build_with_the_bus_idle() {
    let saved = akiko();
    let mut m = Master::new(&saved);
    m.start();
    assert!(m.send(0xA0));
    assert!(m.send(0x11));
    assert!(m.send(0x22));
    m.stop();
    write_long(&saved, off::INTENA, 0x1800_0000);
    let v2 = snapshot(&saved);
    // v1 is v2 without the eleven bytes of bus position at the end: three
    // bytes, a sixteen-bit address and six flags.
    let reader = StateReader::new(&v2).unwrap();
    let (class, version, data) = reader.load_raw("akiko").unwrap();
    assert_eq!(
        version, 2,
        "this test knows how to undo v2 and nothing else"
    );
    let mut w = StateWriter::new(reader.shape().clone());
    w.raw_chunk("akiko", class, 1, &data[..data.len() - 11])
        .unwrap();
    let v1 = w.to_vec().unwrap();

    let restored = akiko();
    let reader = StateReader::new(&v1).unwrap();
    let chunk = reader
        .load("akiko", CLASS_NAME, STATE_VERSION, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::amiga::akiko::migrations(&mut m).expect("the component's migrations");
            m
        })
        .unwrap();
    assert!(chunk.migrated(), "the chain ran");
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(restored.nvram(), saved.nvram(), "the cells came across");
    assert_eq!(read_long(&restored, off::INTENA), 0x1800_0000);
    // And the part runs on: a fresh transfer reads back what was written.
    let mut m = Master::new(&restored);
    m.start();
    assert!(m.send(0xA0));
    assert!(m.send(0x11));
    m.start();
    assert!(m.send(0xA1));
    assert_eq!(m.receive(false), 0x22);
    m.stop();
}

/// A corner-turn pointer past its matrix is derived state that cannot be
/// true, so a snapshot carrying one is refused rather than clamped.
#[test]
fn a_pointer_past_the_matrix_is_refused_on_load() {
    let mut shape = MachineShape::new();
    shape.add_device("akiko", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("akiko", CLASS_NAME, STATE_VERSION).unwrap();
        for _ in 0..16 {
            chunk.write_u32(0).unwrap();
        }
        for _ in 0..C2P_PIXELS {
            chunk.write_u8(0).unwrap();
        }
        chunk.write_u8(C2P_PIXELS as u8).unwrap();
        for _ in 0..NVRAM_BYTES {
            chunk.write_u8(0xFF).unwrap();
        }
        Eeprom::erased().save_bus(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("akiko", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&akiko(), &mut chunk.reader()).is_err());
}

/// A reset clears the registers and the converter and leaves the cells
/// alone, which is the whole point of the part.
#[test]
fn a_reset_does_not_erase_the_eeprom() {
    let a = akiko();
    let mut cells = [0xFFu8; NVRAM_BYTES];
    cells[7] = 0x42;
    a.set_nvram(cells);
    write_long(&a, off::INTENA, 0x1800_0000);
    a.reset(ResetKind::Cold);
    assert_eq!(read_long(&a, off::INTENA), 0);
    assert_eq!(a.nvram()[7], 0x42);
}
