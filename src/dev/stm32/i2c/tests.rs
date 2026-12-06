//! Tests for the STM32 I²C v1 peripheral.
//!
//! Two of these carry the weight.
//!
//! [`a_debug_dump_of_the_whole_block_clears_nothing`](tests::a_debug_dump_of_the_whole_block_clears_nothing)
//! is the [`MemAttrs::debug`] rule on the sharpest register file in the tree:
//! §25.6.6 clears `ADDR` when software reads `SR1` and then `SR2`, so a
//! debugger that dumped the block would clear it out from under the guest and
//! hang its driver — a bug that only appears when somebody attaches gdb.
//!
//! [`both_link_models_write_the_same_page_to_the_same_eeprom`](tests::both_link_models_write_the_same_page_to_the_same_eeprom)
//! is the `docs/buses/low-speed.md` claim carried all the way through a real
//! register block and a real device: the same firmware-shaped sequence of
//! register accesses leaves the same bytes in an EEPROM, and takes the same
//! number of ticks doing it.

use super::*;

use alloc::vec::Vec;

use crate::bus::i2c::wires::{ControllerWires, pin as line};
use crate::core::device::{Device, ResetKind};
use crate::core::props::{Props, Value};
use crate::core::space::{RegionKind, RegionRef};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId, WireSource};
use crate::dev::atmel::at24c::At24c;

// ---------------------------------------------------------------------------
// Register access
// ---------------------------------------------------------------------------

fn regs(ctrl: &Stm32I2c) -> RegionRef {
    ctrl.region("").expect("the peripheral maps its registers")
}

fn ops(region: &RegionRef) -> Arc<dyn MemOps> {
    match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    }
}

fn poke(region: &RegionRef, offset: u64, value: u32) {
    ops(region)
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a 32-bit register write");
}

fn peek_with(region: &RegionRef, offset: u64, attrs: MemAttrs) -> u32 {
    let mut buf = [0u8; 4];
    ops(region)
        .read(offset, &mut buf, attrs)
        .expect("a 32-bit register read");
    u32::from_le_bytes(buf)
}

fn peek(region: &RegionRef, offset: u64) -> u32 {
    peek_with(region, offset, MemAttrs::DEFAULT)
}

const CR1: u64 = 0x00;
const CR2: u64 = 0x04;
const OAR1: u64 = 0x08;
const OAR2: u64 = 0x0c;
const DR: u64 = 0x10;
const SR1: u64 = 0x14;
const SR2: u64 = 0x18;
const CCR: u64 = 0x1c;
const TRISE: u64 = 0x20;

// ---------------------------------------------------------------------------
// A board: a controller, an EEPROM, and one shared clock
// ---------------------------------------------------------------------------

/// One `CCR`, and therefore `Tlow = Thigh = 4` peripheral clocks.
const CCR_VALUE_USED: u32 = 4;

/// A controller and an AT24C02 on the same virtual clock.
///
/// Both are lazily advanced devices with their own tick, so the test drives
/// them together; a machine file gives them a clock domain each and the
/// scheduler does it.
struct Board {
    ctrl: Stm32I2c,
    region: RegionRef,
    eeprom: At24c,
    now: u64,
}

impl Board {
    fn new(link: Link) -> Board {
        let bus = Arc::new(I2cBus::new());
        let mut p = Props::new();
        let eeprom = At24c::new(&p).expect("an EEPROM");
        let ctrl = match link {
            Link::Transactional => {
                bus.attach(eeprom.slave()).expect("room on the bus");
                Stm32I2c::with_bus(Link::Transactional, Some(Arc::clone(&bus)))
                    .expect("a controller")
            }
            Link::Wired => {
                let ctrl = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
                wire_up(&ctrl, &eeprom);
                ctrl
            }
        };
        p = Props::new();
        let _ = &mut p;
        let region = regs(&ctrl);
        Board {
            ctrl,
            region,
            eeprom,
            now: 0,
        }
    }

    /// Let `ticks` of the peripheral clock pass, for both devices.
    fn step(&mut self, ticks: u64) {
        self.now += ticks;
        self.ctrl.advance_to(self.now);
        self.eeprom.advance_to(self.now);
    }

    /// Run until `SR1` has every bit of `flags`, or give up.
    fn wait(&mut self, flags: u32) -> u32 {
        for _ in 0..4_000 {
            let sr1 = peek_with(&self.region, SR1, MemAttrs::DEBUG);
            if sr1 & flags == flags {
                return sr1;
            }
            if sr1 & SR1_AF != 0 {
                panic!("the transfer was not acknowledged while waiting for {flags:#x}");
            }
            self.step(1);
        }
        panic!(
            "gave up waiting for {flags:#x}; SR1 is {:#x}",
            peek_with(&self.region, SR1, MemAttrs::DEBUG)
        );
    }

    /// The initialisation §25.3.3 lists, in its order.
    fn init(&mut self) {
        poke(&self.region, CR2, 42);
        poke(&self.region, CCR, CCR_VALUE_USED);
        poke(&self.region, TRISE, 43);
        poke(&self.region, CR1, CR1_PE);
    }

    /// A page write, driven exactly as a driver would drive it.
    fn write_page(&mut self, address: u8, word: u8, data: &[u8]) {
        poke(&self.region, CR1, CR1_PE | CR1_ACK | CR1_START);
        self.wait(SR1_SB);
        // EV5: read SR1, then write DR with the address.
        peek(&self.region, SR1);
        poke(&self.region, DR, u32::from(address << 1));
        self.wait(SR1_ADDR);
        // EV6: read SR1, then read SR2.
        peek(&self.region, SR1);
        peek(&self.region, SR2);

        self.wait(SR1_TXE);
        poke(&self.region, DR, u32::from(word));
        for byte in data {
            self.wait(SR1_TXE);
            poke(&self.region, DR, u32::from(*byte));
        }
        // EV8_2: TxE and BTF are both set; program the STOP.
        self.wait(SR1_TXE | SR1_BTF);
        poke(&self.region, CR1, CR1_PE | CR1_ACK | CR1_STOP);
        for _ in 0..200 {
            if peek_with(&self.region, SR2, MemAttrs::DEBUG) & SR2_MSL == 0 {
                return;
            }
            self.step(1);
        }
        panic!("the STOP never completed");
    }

    /// A random read: a dummy write for the word address, a repeated START,
    /// then `count` bytes with `ACK` cleared before the last one.
    fn read_from(&mut self, address: u8, word: u8, count: usize) -> Vec<u8> {
        poke(&self.region, CR1, CR1_PE | CR1_ACK | CR1_START);
        self.wait(SR1_SB);
        peek(&self.region, SR1);
        poke(&self.region, DR, u32::from(address << 1));
        self.wait(SR1_ADDR);
        peek(&self.region, SR1);
        peek(&self.region, SR2);
        self.wait(SR1_TXE);
        poke(&self.region, DR, u32::from(word));
        self.wait(SR1_BTF);

        // The repeated START turns the transfer round.
        poke(&self.region, CR1, CR1_PE | CR1_ACK | CR1_START);
        self.wait(SR1_SB);
        peek(&self.region, SR1);
        poke(&self.region, DR, u32::from((address << 1) | 1));
        self.wait(SR1_ADDR);
        peek(&self.region, SR1);
        peek(&self.region, SR2);

        let mut out = Vec::new();
        for i in 0..count {
            if i + 1 == count {
                // §25.3.3: "the ACK bit must be cleared just after reading the
                // second last data byte", and the STOP set at the same time.
                poke(&self.region, CR1, CR1_PE | CR1_STOP);
            }
            self.wait(SR1_RXNE);
            out.push(peek(&self.region, DR) as u8);
        }
        for _ in 0..200 {
            if peek_with(&self.region, SR2, MemAttrs::DEBUG) & SR2_MSL == 0 {
                break;
            }
            self.step(1);
        }
        out
    }
}

/// Put the controller and the EEPROM on two open-drain nets, as a machine
/// file's four `wire` statements do.
fn wire_up(ctrl: &Stm32I2c, eeprom: &At24c) {
    let master: &Arc<ControllerWires> = ctrl.wires();
    let slave = Arc::clone(eeprom.wires());
    let scl_ids = [WireId::new(1), WireId::new(2)];
    let sda_ids = [WireId::new(3), WireId::new(4)];
    let scl = Wire::builder()
        .sources(&scl_ids)
        .sink(master.sink(line::SCL, &scl_ids), line::SCL)
        .sink(slave.sink(line::SCL, &scl_ids), line::SCL)
        .build_shared();
    let sda = Wire::builder()
        .sources(&sda_ids)
        .sink(master.sink(line::SDA, &sda_ids), line::SDA)
        .sink(slave.sink(line::SDA, &sda_ids), line::SDA)
        .build_shared();
    master.connect(line::SCL, WireSource::new(Arc::clone(&scl), scl_ids[0]));
    master.connect(line::SDA, WireSource::new(Arc::clone(&sda), sda_ids[0]));
    slave.connect(line::SCL, WireSource::new(Arc::clone(&scl), scl_ids[1]));
    slave.connect(line::SDA, WireSource::new(Arc::clone(&sda), sda_ids[1]));
    master.announce();
    slave.announce();
}

// ---------------------------------------------------------------------------
// Construction and the register file
// ---------------------------------------------------------------------------

#[test]
fn the_link_is_a_required_property_and_a_transactional_one_needs_a_bus() {
    let p = Props::new();
    assert!(
        Stm32I2c::new(&p).is_err(),
        "`link` has no default, by design"
    );

    let mut p = Props::new();
    p.insert("link", Value::Str("sideways".into()));
    let err = Stm32I2c::new(&p).expect_err("an unknown link");
    assert!(alloc::format!("{err}").contains("low-speed.md"));

    let mut p = Props::new();
    p.insert("link", Value::Str("transactional".into()));
    let err = Stm32I2c::new(&p).expect_err("no bus to reach");
    assert!(alloc::format!("{err}").contains("named bus"));

    let mut p = Props::new();
    p.insert("link", Value::Str("wired".into()));
    assert!(Stm32I2c::new(&p).is_ok(), "a wired link needs no bus");
}

#[test]
fn the_reset_values_are_the_ones_the_reference_manual_gives() {
    let ctrl = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let r = regs(&ctrl);
    // §25.6.1 to §25.6.10: everything resets to zero except TRISE, which is 2.
    assert_eq!(peek(&r, CR1), 0);
    assert_eq!(peek(&r, CR2), 0);
    assert_eq!(peek(&r, OAR1), 0);
    assert_eq!(peek(&r, DR), 0);
    assert_eq!(peek(&r, SR1), 0);
    assert_eq!(peek(&r, SR2), 0);
    assert_eq!(peek(&r, CCR), 0);
    assert_eq!(peek(&r, TRISE), 2, "§25.6.9's reset value");
}

#[test]
fn the_register_block_takes_half_words_and_words_and_nothing_else() {
    // §25.6: "The peripheral registers can be accessed by half-words (16 bits)
    // or words (32 bits)."
    let ctrl = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let r = regs(&ctrl);
    let block = ops(&r);
    let mut half = [0u8; 2];
    assert!(block.read(CR1, &mut half, MemAttrs::DEFAULT).is_ok());
    let mut byte = [0u8; 1];
    assert!(block.read(CR1, &mut byte, MemAttrs::DEFAULT).is_err());
    let mut word = [0u8; 4];
    assert!(block.read(0x02, &mut word, MemAttrs::DEFAULT).is_err());
    // A debug *write* is refused outright: it would start a transfer.
    assert!(block.write(CR1, &[1, 0], MemAttrs::DEBUG).is_err());
}

#[test]
fn a_software_reset_puts_everything_back() {
    // §25.6.1: "When set, the I2C is under reset state."
    let ctrl = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let r = regs(&ctrl);
    poke(&r, CCR, 0x1234);
    poke(&r, CR1, CR1_PE);
    poke(&r, CR1, CR1_SWRST);
    assert_eq!(peek(&r, CCR), 0);
    assert_eq!(peek(&r, CR1), CR1_SWRST);
    assert_eq!(peek(&r, TRISE), 2);
}

// ---------------------------------------------------------------------------
// The clearing sequences, and the debug rule
// ---------------------------------------------------------------------------

#[test]
fn addr_is_cleared_by_reading_sr1_and_then_sr2_and_by_nothing_else() {
    let mut board = Board::new(Link::Transactional);
    board.init();
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    peek(&board.region, SR1);
    poke(&board.region, DR, 0xa0);
    board.wait(SR1_ADDR);

    // SR2 on its own does nothing: the sequence is read SR1 *then* SR2.
    peek(&board.region, SR2);
    assert!(
        peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_ADDR != 0,
        "ADDR must survive an SR2 read that was not preceded by an SR1 read"
    );
    peek(&board.region, SR1);
    peek(&board.region, SR2);
    assert_eq!(
        peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_ADDR,
        0,
        "and the documented sequence clears it"
    );
}

#[test]
fn a_debug_dump_of_the_whole_block_clears_nothing() {
    // The invariant this peripheral is the sharpest test of in the tree
    // (`ROADMAP.md` §15, invariant 5). A debugger reads every register; the
    // guest must not be able to tell.
    let mut board = Board::new(Link::Transactional);
    board.init();
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    peek(&board.region, SR1);
    poke(&board.region, DR, 0xa0);
    board.wait(SR1_ADDR);

    // gdb dumps the register file. Twice, for good measure.
    for _ in 0..2 {
        for offset in [CR1, CR2, OAR1, 0x0c, DR, SR1, SR2, CCR, TRISE, 0x24] {
            let _ = peek_with(&board.region, offset, MemAttrs::DEBUG);
        }
    }
    assert!(
        peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_ADDR != 0,
        "a debug SR1+SR2 read must not clear ADDR"
    );
    assert!(
        board.ctrl.stretching(),
        "and the peripheral is still stalled"
    );

    // And the guest's own sequence still works afterwards, which is the part
    // that would break if the debug read had merely failed to *clear* while
    // still arming the latch.
    peek(&board.region, SR1);
    peek(&board.region, SR2);
    assert_eq!(peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_ADDR, 0);
}

#[test]
fn a_debug_read_of_the_data_register_pops_nothing() {
    let mut board = Board::new(Link::Transactional);
    board.init();
    board.write_page(0x50, 0x00, &[0x11, 0x22]);
    board.step(DEFAULT_EEPROM_WRITE);
    let got = board.read_from(0x50, 0x00, 1);
    assert_eq!(got, alloc::vec![0x11]);

    // Now with RxNE set, a debug read must leave it set.
    board.write_page(0x50, 0x00, &[0x33]);
    board.step(DEFAULT_EEPROM_WRITE);
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    peek(&board.region, SR1);
    poke(&board.region, DR, 0xa0);
    board.wait(SR1_ADDR);
    peek(&board.region, SR1);
    peek(&board.region, SR2);
    board.wait(SR1_TXE);
    poke(&board.region, DR, 0x00);
    board.wait(SR1_BTF);
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    peek(&board.region, SR1);
    poke(&board.region, DR, 0xa1);
    board.wait(SR1_ADDR);
    peek(&board.region, SR1);
    peek(&board.region, SR2);
    poke(&board.region, CR1, CR1_PE | CR1_STOP);
    board.wait(SR1_RXNE);

    let seen = peek_with(&board.region, DR, MemAttrs::DEBUG);
    assert_eq!(seen, 0x33);
    assert!(
        peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_RXNE != 0,
        "a debug read of DR must not clear RxNE"
    );
    assert_eq!(peek(&board.region, DR), 0x33, "and the guest still gets it");
    assert_eq!(peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_RXNE, 0);
}

/// tWR for the default EEPROM, in the ticks this test's shared clock counts.
const DEFAULT_EEPROM_WRITE: u64 = crate::dev::atmel::at24c::DEFAULT_WRITE_TICKS;

// ---------------------------------------------------------------------------
// Transfers
// ---------------------------------------------------------------------------

#[test]
fn a_guest_writes_a_page_to_an_eeprom_and_reads_it_back() {
    for link in [Link::Transactional, Link::Wired] {
        let mut board = Board::new(link);
        board.init();
        let page = [0xde_u8, 0xad, 0xbe, 0xef, 0x12, 0x34, 0x56, 0x78];
        board.write_page(0x50, 0x08, &page);
        board.step(DEFAULT_EEPROM_WRITE);
        assert_eq!(
            board.eeprom.byte(0x08),
            Some(0xde),
            "the page did not land under {link}"
        );
        assert_eq!(
            board.read_from(0x50, 0x08, page.len()),
            page.to_vec(),
            "and reading it back disagreed under {link}"
        );
    }
}

#[test]
fn both_link_models_write_the_same_page_to_the_same_eeprom() {
    // The `docs/buses/low-speed.md` claim, carried through a whole register
    // block: the same sequence of register accesses leaves the same array
    // behind and takes the same number of ticks doing it.
    let mut results = Vec::new();
    for link in [Link::Transactional, Link::Wired] {
        let mut board = Board::new(link);
        board.init();
        board.write_page(0x50, 0x10, &[1, 2, 3, 4, 5, 6, 7, 8]);
        board.step(DEFAULT_EEPROM_WRITE);
        results.push((board.eeprom.contents(), board.ctrl.ticks()));
    }
    assert_eq!(results[0].0, results[1].0, "the arrays differ");
    assert_eq!(
        results[0].1, results[1].1,
        "a transfer must cost the same virtual time either way"
    );
    assert_eq!(&results[0].0[0x10..0x18], &[1, 2, 3, 4, 5, 6, 7, 8]);
}

#[test]
fn an_address_nobody_answers_raises_acknowledge_failure() {
    // §25.6.6: `AF` is "set by hardware when no acknowledge is returned".
    for link in [Link::Transactional, Link::Wired] {
        let mut board = Board::new(link);
        board.init();
        poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
        board.wait(SR1_SB);
        peek(&board.region, SR1);
        // 0x22 is not the EEPROM.
        poke(&board.region, DR, 0x44);
        let mut af = false;
        for _ in 0..200 {
            if peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_AF != 0 {
                af = true;
                break;
            }
            board.step(1);
        }
        assert!(af, "no AF under {link}");
        assert_eq!(
            peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_ADDR,
            0,
            "§25.6.6: ADDR is not set after a NACK reception"
        );
        // §25.6.6's `rc_w0`: writing a zero to the bit clears it.
        poke(&board.region, SR1, !SR1_AF);
        assert_eq!(peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_AF, 0);
    }
}

#[test]
fn the_clock_control_register_is_what_a_transfer_costs() {
    // §25.6.8: standard mode has Thigh = Tlow = CCR * TPCLK1, and
    // `bus::i2c` fixes the half-period count of every bus event — so a START,
    // an address byte and a STOP cost exactly (4 + 18 + 2) / 2 bit periods.
    let mut board = Board::new(Link::Wired);
    board.init();
    let start = board.ctrl.ticks();
    board.write_page(0x50, 0x00, &[0xaa]);
    let spent = board.ctrl.ticks() - start;
    // START + address + word address + one data byte + STOP.
    let halves = u64::from(START_HALF_PERIODS + 3 * BYTE_HALF_PERIODS + STOP_HALF_PERIODS);
    let expected = halves / 2 * (2 * u64::from(CCR_VALUE_USED));
    assert_eq!(
        spent, expected,
        "a transfer costs the bit periods CCR asks for"
    );
}

#[test]
fn the_event_and_error_interrupts_follow_their_enable_bits() {
    // §25.6.2 lists exactly which flags raise which line.
    let mut board = Board::new(Link::Transactional);
    board.init();
    assert_eq!(board.ctrl.ev_level(), Level::Low);
    poke(&board.region, CR2, 42 | CR2_ITEVTEN | CR2_ITERREN);
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    assert_eq!(board.ctrl.ev_level(), Level::High, "SB raises EV");
    peek(&board.region, SR1);
    poke(&board.region, DR, 0x44);
    for _ in 0..200 {
        if peek_with(&board.region, SR1, MemAttrs::DEBUG) & SR1_AF != 0 {
            break;
        }
        board.step(1);
    }
    assert_eq!(board.ctrl.er_level(), Level::High, "AF raises ER");
    poke(&board.region, SR1, !SR1_AF);
    assert_eq!(board.ctrl.er_level(), Level::Low);
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

#[test]
fn a_transfer_part_way_through_its_address_phase_round_trips() {
    let mut board = Board::new(Link::Wired);
    board.init();
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    // Stop *inside* the clearing sequence: SR1 has been read and DR has not
    // been written, which is the state the arming latch exists to remember.
    peek(&board.region, SR1);

    let mut shape = MachineShape::new();
    shape.add_device("i2c", ST_I2C_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape.clone());
    {
        let mut chunk = w
            .chunk("i2c", ST_I2C_CLASS.name, ST_I2C_CLASS.version)
            .unwrap();
        board.ctrl.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let other = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "i2c",
            ST_I2C_CLASS.name,
            ST_I2C_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();

    let mut w2 = StateWriter::new(shape);
    {
        let mut chunk = w2
            .chunk("i2c", ST_I2C_CLASS.name, ST_I2C_CLASS.version)
            .unwrap();
        other.save(&mut chunk).unwrap();
    }
    assert_eq!(w2.to_vec().unwrap(), bytes, "an identical state hash");

    // And the restored copy answers the same through its own registers.
    let other_region = regs(&other);
    for offset in [CR1, CR2, OAR1, DR, SR1, CCR, TRISE] {
        assert_eq!(
            peek_with(&other_region, offset, MemAttrs::DEBUG),
            peek_with(&board.region, offset, MemAttrs::DEBUG),
            "register {offset:#04x} differs after a round trip"
        );
    }
}

/// Carry one device's chunk from `from` to `to`.
fn carry(from: &dyn Device, to: &dyn Device) {
    let class = from.class();
    let mut shape = MachineShape::new();
    shape.add_device("d", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", class.name, class.version).unwrap();
        from.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("d", class.name, class.version, &Migrations::new())
        .unwrap();
    to.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_page_write_snapshotted_between_two_data_bytes_finishes_on_the_restored_board() {
    // A transactional link, stopped where a driver spends most of a transfer:
    // addressed, the word address and one data byte gone, the next one not yet
    // written. Both ends save that — the EEPROM is mid-page, the controller is
    // a transmitting master — and the only thing in between is the fabric's
    // routing, which is no device's chunk and which a restored machine builds
    // fresh. Losing it sent the rest of the page to nobody.
    let mut board = Board::new(Link::Transactional);
    board.init();
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.wait(SR1_SB);
    peek(&board.region, SR1);
    poke(&board.region, DR, 0x50 << 1);
    board.wait(SR1_ADDR);
    peek(&board.region, SR1);
    peek(&board.region, SR2);
    board.wait(SR1_TXE);
    poke(&board.region, DR, 0x10);
    board.wait(SR1_TXE);
    poke(&board.region, DR, 0xa1);
    board.wait(SR1_TXE | SR1_BTF);
    assert_ne!(peek_with(&board.region, SR2, MemAttrs::DEBUG) & SR2_BUSY, 0);

    let mut restored = Board::new(Link::Transactional);
    carry(&board.ctrl, &restored.ctrl);
    carry(&board.eeprom, &restored.eeprom);
    restored.now = board.now;
    assert_ne!(
        peek_with(&restored.region, SR2, MemAttrs::DEBUG) & SR2_BUSY,
        0,
        "the bus is still busy: the transaction is open"
    );

    // The driver carries on as if nothing had happened, which is the contract.
    poke(&restored.region, DR, 0xb2);
    restored.wait(SR1_TXE | SR1_BTF);
    poke(&restored.region, CR1, CR1_PE | CR1_ACK | CR1_STOP);
    for _ in 0..200 {
        if peek_with(&restored.region, SR2, MemAttrs::DEBUG) & SR2_MSL == 0 {
            break;
        }
        restored.step(1);
    }
    restored.step(crate::dev::atmel::at24c::DEFAULT_WRITE_TICKS);
    assert_eq!(restored.eeprom.byte(0x10), Some(0xa1));
    assert_eq!(restored.eeprom.byte(0x11), Some(0xb2));
    assert_eq!(
        peek_with(&restored.region, SR2, MemAttrs::DEBUG) & SR2_BUSY,
        0,
        "and the STOP freed the bus"
    );
}

/// How a controller in the middle of a transfer is knocked over.
#[derive(Debug, Clone, Copy)]
enum Knock {
    /// `CR1.SWRST`, set and released.
    Swrst,
    /// `Device::reset`, as a watchdog's reset line delivers it.
    Device,
}

#[test]
fn a_reset_in_the_middle_of_a_transfer_lets_go_of_the_bus_on_either_link() {
    // A wired controller that is reset stops driving its two pins, the lines
    // rise, and every device on them sees a STOP. A transactional one has no
    // pins to release — the fabric is what holds the transaction — and used to
    // leave it open: `SR2.BUSY` stuck at one on a freshly reset peripheral,
    // which is the state a driver refuses to start a transfer from.
    for link in [Link::Wired, Link::Transactional] {
        for knock in [Knock::Swrst, Knock::Device] {
            let what = alloc::format!("{link:?}, {knock:?}");
            let mut board = Board::new(link);
            board.init();
            poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
            board.wait(SR1_SB);
            peek(&board.region, SR1);
            poke(&board.region, DR, 0x50 << 1);
            board.wait(SR1_ADDR);
            peek(&board.region, SR1);
            peek(&board.region, SR2);
            board.wait(SR1_TXE);
            poke(&board.region, DR, 0x10);
            board.wait(SR1_TXE | SR1_BTF);
            assert_ne!(
                peek_with(&board.region, SR2, MemAttrs::DEBUG) & SR2_BUSY,
                0,
                "{what}: a transfer is open"
            );

            match knock {
                Knock::Swrst => {
                    poke(&board.region, CR1, CR1_SWRST);
                    poke(&board.region, CR1, 0);
                }
                Knock::Device => board.ctrl.reset(ResetKind::Warm),
            }
            board.step(16);
            assert_eq!(
                peek_with(&board.region, SR2, MemAttrs::DEBUG) & SR2_BUSY,
                0,
                "{what}: the reset released the bus"
            );

            // And the device that was addressed is reachable again.
            board.init();
            board.write_page(0x50, 0x20, &[0x11]);
            board.step(crate::dev::atmel::at24c::DEFAULT_WRITE_TICKS);
            assert_eq!(board.eeprom.byte(0x20), Some(0x11), "{what}");
        }
    }
}

#[test]
fn a_reset_keeps_the_tick_and_drops_everything_else() {
    let mut board = Board::new(Link::Wired);
    board.init();
    board.write_page(0x50, 0x00, &[0x01]);
    let ticks = board.ctrl.ticks();
    assert!(ticks > 0);
    board.ctrl.reset(ResetKind::Cold);
    assert_eq!(
        board.ctrl.ticks(),
        ticks,
        "`Machine::reset` does not rewind clock domains"
    );
    assert_eq!(peek(&board.region, CR1), 0);
    assert_eq!(peek(&board.region, SR1), 0);
    assert_eq!(peek(&board.region, TRISE), 2);
}

// ---------------------------------------------------------------------------
// Slave mode (§25.3.2)
// ---------------------------------------------------------------------------

/// A controller with nothing else on its bus, for driving its slave face
/// directly.
fn slave_on_a_bus() -> (Stm32I2c, RegionRef, Arc<I2cBus>) {
    let bus = Arc::new(I2cBus::new());
    let ctrl =
        Stm32I2c::with_bus(Link::Transactional, Some(Arc::clone(&bus))).expect("a controller");
    let region = regs(&ctrl);
    poke(&region, CCR, CCR_VALUE_USED);
    poke(&region, CR1, CR1_PE | CR1_ACK);
    (ctrl, region, bus)
}

/// §25.3.2's `EV1`: `ADDR` is cleared by reading `SR1` then `SR2`.
fn clear_addr(region: &RegionRef) -> u32 {
    peek(region, SR1);
    peek(region, SR2)
}

#[test]
fn a_slave_answers_its_own_address_and_says_which_one_matched() {
    let (ctrl, r, bus) = slave_on_a_bus();
    poke(&r, OAR1, sadd7(0x42));

    assert_eq!(bus.start(Address::Seven(0x41), Direction::Write), Ack::Nack);
    assert_eq!(peek(&r, SR1) & SR1_ADDR, 0, "a near miss is a miss");

    assert_eq!(bus.start(Address::Seven(0x42), Direction::Write), Ack::Ack);
    assert_ne!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_ADDR, 0, "EV1");
    assert!(
        ctrl.stretching(),
        "and ADDR holds SCL down until EV1 is done"
    );

    let sr2 = clear_addr(&r);
    assert_eq!(sr2 & SR2_MSL, 0, "a slave is not the master");
    assert_eq!(sr2 & SR2_TRA, 0, "and it is receiving");
    assert_eq!(sr2 & SR2_DUALF, 0);
    assert_eq!(sr2 & SR2_GENCALL, 0);
    assert_eq!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_ADDR, 0);

    assert_eq!(bus.write(0xa5), Ack::Ack);
    assert_ne!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_RXNE, 0, "EV2");
    assert_eq!(peek(&r, DR), 0xa5);

    bus.stop();
    assert_ne!(
        peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_STOPF,
        0,
        "EV4: a STOP is a slave event"
    );
    // §25.6.6: `STOPF` is cleared by reading `SR1` then writing `CR1`.
    peek(&r, SR1);
    poke(&r, CR1, CR1_PE | CR1_ACK);
    assert_eq!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_STOPF, 0);
}

#[test]
fn the_second_own_address_and_the_general_call_each_raise_their_own_sr2_bit() {
    // §25.6.4's `ENDUAL` and §25.6.1's `ENGC`, which are the two reasons `SR2`
    // has `DUALF` and `GENCALL` at all: `ADDR` alone does not say which of
    // three addresses matched.
    let (_ctrl, r, bus) = slave_on_a_bus();
    poke(&r, OAR1, sadd7(0x42));
    poke(&r, OAR2, sadd7(0x18) | OAR2_ENDUAL);
    poke(&r, CR1, CR1_PE | CR1_ACK | CR1_ENGC);

    assert_eq!(bus.start(Address::Seven(0x18), Direction::Write), Ack::Ack);
    let sr2 = clear_addr(&r);
    assert_ne!(sr2 & SR2_DUALF, 0, "OAR2 matched");
    assert_eq!(sr2 & SR2_GENCALL, 0);
    bus.stop();
    peek(&r, SR1);
    poke(&r, CR1, CR1_PE | CR1_ACK | CR1_ENGC);

    assert_eq!(bus.start(GENERAL_CALL, Direction::Write), Ack::Ack);
    let sr2 = clear_addr(&r);
    assert_ne!(sr2 & SR2_GENCALL, 0, "the general call matched");
    assert_eq!(sr2 & SR2_DUALF, 0);

    // With `ENDUAL` clear again `OAR2` answers nothing.
    bus.stop();
    poke(&r, OAR2, sadd7(0x18));
    assert_eq!(bus.start(Address::Seven(0x18), Direction::Write), Ack::Nack);
}

#[test]
fn a_slave_transmitter_serves_dr_and_stops_on_the_masters_nack() {
    let (_ctrl, r, bus) = slave_on_a_bus();
    poke(&r, OAR1, sadd7(0x42));

    assert_eq!(bus.start(Address::Seven(0x42), Direction::Read), Ack::Ack);
    let sr2 = clear_addr(&r);
    assert_ne!(sr2 & SR2_TRA, 0, "§25.6.7's TRA: the slave transmits");
    assert_ne!(
        peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_TXE,
        0,
        "EV3_1: the data register is empty"
    );

    poke(&r, DR, 0x7e);
    assert_eq!(bus.read(Ack::Ack), 0x7e);
    assert_ne!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_TXE, 0, "EV3");

    poke(&r, DR, 0x7f);
    assert_eq!(bus.read(Ack::Nack), 0x7f);
    assert_ne!(
        peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_AF,
        0,
        "§25.3.2: a NACK from the master sets AF"
    );
}

#[test]
fn a_slave_with_ack_clear_answers_nothing_at_all() {
    // §25.6.1: "0: No acknowledge returned", and the address byte is a byte.
    let (_ctrl, r, bus) = slave_on_a_bus();
    poke(&r, OAR1, sadd7(0x42));
    poke(&r, CR1, CR1_PE);
    assert_eq!(bus.start(Address::Seven(0x42), Direction::Write), Ack::Nack);
    assert_eq!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_ADDR, 0);
}

#[test]
fn a_controller_in_the_middle_of_its_own_transfer_is_deaf_to_its_own_address() {
    // A part cannot address itself. On a wired bus this is not a nicety: the
    // slave face is on the same two nets the master half is driving, so without
    // this every controller would answer its own address byte.
    let (_ctrl, r, bus) = slave_on_a_bus();
    poke(&r, OAR1, sadd7(0x42));
    poke(&r, CR1, CR1_PE | CR1_ACK | CR1_START);
    for _ in 0..4 {
        assert_eq!(bus.start(Address::Seven(0x42), Direction::Write), Ack::Nack);
    }
    assert_eq!(peek_with(&r, SR1, MemAttrs::DEBUG) & SR1_ADDR, 0);
}

#[test]
fn a_wired_controller_is_addressed_over_the_pins_it_would_drive() {
    // Issue #10 for the v1 block. Two `st.i2c` peripherals, one pair of
    // open-drain nets, no `I2cBus` anywhere.
    const PAYLOAD: [u8; 3] = [0xa0, 0xb1, 0xc2];
    /// The address the second block answers to.
    const TARGET: u8 = 0x42;

    let a = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let b = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let (ra, rb) = (regs(&a), regs(&b));
    wire_two(a.wires(), b.wires());
    for r in [&ra, &rb] {
        poke(r, CR2, 42);
        poke(r, CCR, CCR_VALUE_USED);
        poke(r, CR1, CR1_PE | CR1_ACK);
    }
    poke(&rb, OAR1, sadd7(TARGET));

    // A drives the transfer with §25.3.3's master sequence; B is served with
    // §25.3.2's slave one. Neither knows the other is an STM32.
    poke(&ra, CR1, CR1_PE | CR1_ACK | CR1_START);
    let mut now = 0u64;
    let mut sent = 0usize;
    let mut got = Vec::new();
    let mut b_addressed = false;
    let mut stalled = false;
    for _ in 0..40_000 {
        let sr1_b = peek_with(&rb, SR1, MemAttrs::DEBUG);
        if sr1_b & SR1_ADDR != 0 {
            if !b_addressed {
                stalled = b.stretching();
            }
            b_addressed = true;
            clear_addr(&rb);
            continue;
        }
        if sr1_b & SR1_RXNE != 0 {
            got.push(peek(&rb, DR) as u8);
            continue;
        }
        let sr1_a = peek_with(&ra, SR1, MemAttrs::DEBUG);
        assert_eq!(sr1_a & SR1_AF, 0, "the other block never answered");
        if sr1_a & SR1_SB != 0 {
            peek(&ra, SR1);
            poke(&ra, DR, u32::from(TARGET) << 1);
            continue;
        }
        if sr1_a & SR1_ADDR != 0 {
            peek(&ra, SR1);
            peek(&ra, SR2);
            continue;
        }
        if sr1_a & SR1_TXE != 0 && sent < PAYLOAD.len() {
            poke(&ra, DR, u32::from(PAYLOAD[sent]));
            sent += 1;
            continue;
        }
        if sent == PAYLOAD.len() && sr1_a & (SR1_TXE | SR1_BTF) == (SR1_TXE | SR1_BTF) {
            poke(&ra, CR1, CR1_PE | CR1_ACK | CR1_STOP);
            sent += 1;
            continue;
        }
        if sent > PAYLOAD.len() && peek_with(&rb, SR1, MemAttrs::DEBUG) & SR1_STOPF != 0 {
            break;
        }
        now += 1;
        a.advance_to(now);
        b.advance_to(now);
    }
    assert!(b_addressed, "the second block never saw its own address");
    assert!(stalled, "and it held SCL down until EV1 was done");
    assert_eq!(got, PAYLOAD.to_vec(), "the bytes that reached it");
    assert_ne!(
        peek_with(&rb, SR1, MemAttrs::DEBUG) & SR1_STOPF,
        0,
        "EV4, seen on the wire rather than through a fabric call"
    );
}

/// The `OAR1`/`OAR2` spelling of a seven-bit own address: `ADD[7:1]`.
const fn sadd7(address: u8) -> u32 {
    (address as u32) << 1
}

/// Put two combined engines on one SCL/SDA pair.
fn wire_two(a: &Arc<ControllerWires>, b: &Arc<ControllerWires>) -> (Arc<Wire>, Arc<Wire>) {
    let scl_ids = [WireId::new(1), WireId::new(2)];
    let sda_ids = [WireId::new(3), WireId::new(4)];
    let scl = Wire::builder()
        .sources(&scl_ids)
        .sink(a.sink(line::SCL, &scl_ids), line::SCL)
        .sink(b.sink(line::SCL, &scl_ids), line::SCL)
        .build_shared();
    let sda = Wire::builder()
        .sources(&sda_ids)
        .sink(a.sink(line::SDA, &sda_ids), line::SDA)
        .sink(b.sink(line::SDA, &sda_ids), line::SDA)
        .build_shared();
    a.connect(line::SCL, WireSource::new(Arc::clone(&scl), scl_ids[0]));
    a.connect(line::SDA, WireSource::new(Arc::clone(&sda), sda_ids[0]));
    b.connect(line::SCL, WireSource::new(Arc::clone(&scl), scl_ids[1]));
    b.connect(line::SDA, WireSource::new(Arc::clone(&sda), sda_ids[1]));
    a.announce();
    b.announce();
    (scl, sda)
}

// ---------------------------------------------------------------------------
// The clock gate
// ---------------------------------------------------------------------------

/// Draw this instance's `RCC_APB1ENR.I2CxEN` wire, which starts low.
fn enable_pin(ctrl: &Stm32I2c, id: WireId) -> SinkPin {
    Device::sink(ctrl, gate::ENABLE_PIN, &[id]).expect("an STM32 I2C has `enable`")
}

#[test]
fn a_gated_controller_reads_as_zero_and_drops_writes() {
    // GitHub issue #14: with `RCC_APB1ENR.I2CxEN` clear the block is not
    // readable — every register answers zero — and a write to it is not
    // effective.
    let mut board = Board::new(Link::Transactional);
    board.init();
    assert_eq!(peek(&board.region, CCR), CCR_VALUE_USED);

    let id = WireId::new(9);
    let pin = enable_pin(&board.ctrl, id);
    // Drawing the wire is the assertion that the clock is RCC's to give.
    assert_eq!(peek(&board.region, CR1), 0, "the whole block reads as zero");
    assert_eq!(peek(&board.region, CCR), 0);
    assert_eq!(
        peek_with(&board.region, SR1, MemAttrs::DEBUG),
        0,
        "and so does a debug read, because that is what the bus returns"
    );

    poke(&board.region, CCR, 0x123);
    poke(&board.region, CR1, CR1_PE | CR1_START);

    pin.sink.set_level(id, 0, Level::High);
    // Removing a clock is not a reset: `I2CxRST` is the pin that resets, so
    // everything written before the gate shut is still there, and nothing
    // written while it was shut arrived.
    assert_eq!(peek(&board.region, CCR), CCR_VALUE_USED);
    assert_eq!(peek(&board.region, CR1), CR1_PE);
}

#[test]
fn an_unwired_enable_leaves_the_controller_clocked() {
    // Every machine file written before the gate existed draws no `enable`
    // wire, and none of those boards may go deaf because this landed.
    let mut board = Board::new(Link::Transactional);
    board.init();
    board.write_page(0x50, 0x00, &[0x5a]);
    board.step(DEFAULT_EEPROM_WRITE);
    assert_eq!(board.read_from(0x50, 0x00, 1), alloc::vec![0x5a]);
}

#[test]
fn the_reset_pin_puts_the_register_file_back() {
    // `RCC_APB1RSTR.I2CxRST`, as a level: the block is deaf while it stands
    // and comes back at its reset values when it is let go.
    let mut board = Board::new(Link::Transactional);
    board.init();
    assert_eq!(peek(&board.region, CCR), CCR_VALUE_USED);

    let id = WireId::new(11);
    let pin = Device::sink(&board.ctrl, gate::RESET_PIN, &[id]).expect("an STM32 I2C has `reset`");
    // Nothing has driven it yet, so the block is still live.
    assert_eq!(peek(&board.region, CCR), CCR_VALUE_USED);

    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(
        peek(&board.region, CCR),
        0,
        "held in reset, the block is deaf"
    );
    poke(&board.region, CCR, 0x111);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(
        peek(&board.region, CCR),
        0,
        "and what it kept is the reset value"
    );
    assert_eq!(peek(&board.region, CR1), 0, "`PE` included");
    assert_eq!(peek(&board.region, TRISE), 2, "§25.6.9's reset value");
}

#[test]
fn a_gated_controller_clocks_nothing_onto_its_bus() {
    // The half a register model alone would get wrong: this is a bus
    // controller, and with no clock there is no SCL edge for it to drive.
    let mut board = Board::new(Link::Transactional);
    board.init();

    let id = WireId::new(12);
    let pin = enable_pin(&board.ctrl, id);
    poke(&board.region, CR1, CR1_PE | CR1_ACK | CR1_START);
    board.step(4_000);
    assert_eq!(
        peek_with(&board.region, SR1, MemAttrs::DEBUG),
        0,
        "no `SB`, and the block would not report one if there were"
    );
    let bus = board
        .ctrl
        .bus()
        .expect("a transactional controller has a bus");
    assert!(!bus.state().is_busy(), "no START ever reached the bus");

    // And when the clock comes back the same firmware sequence works.
    pin.sink.set_level(id, 0, Level::High);
    board.write_page(0x50, 0x20, &[0xc3, 0x3c]);
    board.step(DEFAULT_EEPROM_WRITE);
    assert_eq!(board.read_from(0x50, 0x20, 2), alloc::vec![0xc3, 0x3c]);
}

#[test]
fn a_gated_slave_face_answers_nothing() {
    // The other direction: another master on the bus addresses a peripheral
    // whose clock is off and finds nobody there.
    let bus = Arc::new(I2cBus::new());
    let ctrl =
        Stm32I2c::with_bus(Link::Transactional, Some(Arc::clone(&bus))).expect("a controller");
    let r = regs(&ctrl);
    poke(&r, OAR1, sadd7(0x42));
    poke(&r, CR1, CR1_PE | CR1_ACK);
    assert!(
        bus.start(Address::Seven(0x42), Direction::Write).is_ack(),
        "clocked, it answers its own address"
    );
    bus.stop();

    let id = WireId::new(13);
    let _pin = enable_pin(&ctrl, id);
    assert!(
        !bus.start(Address::Seven(0x42), Direction::Write).is_ack(),
        "gated, it cannot compare an address or pull SDA down"
    );
    assert!(!ctrl.stretching(), "nor hold SCL down waiting for software");
}

#[test]
fn a_dropped_controller_is_freed_with_its_slave_face() {
    // The slave face is attached to the bit engine the controller owns, and
    // to the bus. When it owned the controller's state in return, that was a
    // cycle nothing reached from outside: the device's own `Arc` died with
    // the machine and everything behind it — the engine, the bus, and every
    // part on that bus — stayed for the life of the process.
    for link in [Link::Wired, Link::Transactional] {
        let bus = Arc::new(I2cBus::new());
        let ctrl = Stm32I2c::with_bus(link, Some(Arc::clone(&bus))).expect("a controller");
        let shared = Arc::downgrade(&ctrl.shared);
        let wires = Arc::downgrade(ctrl.wires());
        drop(ctrl);
        assert_eq!(
            shared.strong_count(),
            0,
            "{link:?}: the controller's state outlived the controller"
        );
        assert_eq!(wires.strong_count(), 0, "{link:?}: and so did its engine");
        // The bus is the caller's and lives on with the face still on it. A
        // face whose peripheral is gone is a part that is not there.
        assert!(
            !bus.start(Address::Seven(0x42), Direction::Write).is_ack(),
            "{link:?}: a face with no peripheral behind it answered"
        );
        bus.stop();
        assert_eq!(bus.peek(), 0xff);
    }
}

// ---------------------------------------------------------------------------
// A STOP requested during an address event (issue #104)
// ---------------------------------------------------------------------------

use crate::core::sync::{AtomicU32, Ordering};

/// A part that answers one 7-bit address and counts what it sees.
#[derive(Debug)]
struct Pinged {
    address: u8,
    addressed: AtomicU32,
    stops: AtomicU32,
}

impl I2cSlave for Pinged {
    fn address(&self, address: Address, _dir: Direction) -> Ack {
        if address == Address::Seven(self.address) {
            self.addressed.fetch_add(1, Ordering::SeqCst);
            Ack::Ack
        } else {
            Ack::Nack
        }
    }

    fn write(&self, _byte: u8) -> Ack {
        Ack::Ack
    }

    fn read(&self) -> u8 {
        0xff
    }

    fn stop(&self) {
        self.stops.fetch_add(1, Ordering::SeqCst);
    }
}

/// A controller with a [`Pinged`] at 0x10 on `link`, initialised as
/// [`Board::init`] does. The wired slave engine is returned so it lives as
/// long as the test.
fn pinged_board(
    link: Link,
) -> (
    Stm32I2c,
    RegionRef,
    Arc<Pinged>,
    Option<Arc<crate::bus::i2c::wires::SlaveWires>>,
) {
    let part = Arc::new(Pinged {
        address: 0x10,
        addressed: AtomicU32::new(0),
        stops: AtomicU32::new(0),
    });
    let (ctrl, engine) = match link {
        Link::Transactional => {
            let bus = Arc::new(I2cBus::new());
            bus.attach(Arc::clone(&part) as Arc<dyn I2cSlave>)
                .expect("room on the bus");
            let ctrl = Stm32I2c::with_bus(Link::Transactional, Some(bus)).expect("a controller");
            (ctrl, None)
        }
        Link::Wired => {
            let ctrl = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
            let master: &Arc<ControllerWires> = ctrl.wires();
            let slave = Arc::new(crate::bus::i2c::wires::SlaveWires::new(
                Arc::clone(&part) as Arc<dyn I2cSlave>
            ));
            let scl_ids = [WireId::new(1), WireId::new(2)];
            let sda_ids = [WireId::new(3), WireId::new(4)];
            let scl = Wire::builder()
                .sources(&scl_ids)
                .sink(master.sink(line::SCL, &scl_ids), line::SCL)
                .sink(slave.sink(line::SCL, &scl_ids), line::SCL)
                .build_shared();
            let sda = Wire::builder()
                .sources(&sda_ids)
                .sink(master.sink(line::SDA, &sda_ids), line::SDA)
                .sink(slave.sink(line::SDA, &sda_ids), line::SDA)
                .build_shared();
            master.connect(line::SCL, WireSource::new(Arc::clone(&scl), scl_ids[0]));
            master.connect(line::SDA, WireSource::new(Arc::clone(&sda), sda_ids[0]));
            slave.connect(line::SCL, WireSource::new(Arc::clone(&scl), scl_ids[1]));
            slave.connect(line::SDA, WireSource::new(Arc::clone(&sda), sda_ids[1]));
            master.announce();
            slave.announce();
            (ctrl, Some(slave))
        }
    };
    let region = regs(&ctrl);
    poke(&region, CR2, 42);
    poke(&region, CCR, CCR_VALUE_USED);
    poke(&region, TRISE, 43);
    poke(&region, CR1, CR1_PE);
    (ctrl, region, part, engine)
}

/// Step `ctrl` one tick at a time from `now` until `done(SR1, SR2)` holds.
fn run_until(
    ctrl: &Stm32I2c,
    region: &RegionRef,
    now: &mut u64,
    what: &str,
    done: impl Fn(u32, u32) -> bool,
) {
    for _ in 0..4_000 {
        let sr1 = peek_with(region, SR1, MemAttrs::DEBUG);
        let sr2 = peek_with(region, SR2, MemAttrs::DEBUG);
        if done(sr1, sr2) {
            return;
        }
        *now += 1;
        ctrl.advance_to(*now);
    }
    panic!(
        "gave up waiting for {what}; SR1 {:#x} SR2 {:#x} CR1 {:#x}",
        peek_with(region, SR1, MemAttrs::DEBUG),
        peek_with(region, SR2, MemAttrs::DEBUG),
        peek_with(region, CR1, MemAttrs::DEBUG)
    );
}

#[test]
fn a_stop_set_while_addr_is_pending_is_generated_without_reading_sr2() {
    // §25.6.1 (RM0090 Rev 19 §27.6.1): `STOP` in master mode is "Stop
    // generation after the current byte transfer or after the current Start
    // condition is sent". The address byte is the current byte and `ADDR`
    // says it is done, so the STOP does not wait for `EV6`'s `SR2` read. This
    // is the OneKey Classic 1S bootloader's secure-element ping.
    for link in [Link::Transactional, Link::Wired] {
        let (ctrl, region, part, _engine) = pinged_board(link);
        let mut now = 0;
        poke(&region, CR1, CR1_PE | CR1_START);
        run_until(&ctrl, &region, &mut now, "SB", |sr1, _| sr1 & SR1_SB != 0);
        peek(&region, SR1);
        poke(&region, DR, 0x10 << 1);
        run_until(&ctrl, &region, &mut now, "ADDR", |sr1, _| {
            sr1 & SR1_ADDR != 0
        });
        assert_eq!(part.addressed.load(Ordering::SeqCst), 1, "{link:?}");
        assert!(ctrl.stretching(), "{link:?}: EV6 stretches SCL");
        // Only `SR1` is read before the STOP, as the firmware does.
        peek(&region, SR1);
        poke(&region, CR1, CR1_PE | CR1_STOP);
        run_until(&ctrl, &region, &mut now, "the STOP", |_, sr2| {
            sr2 & (SR2_MSL | SR2_BUSY) == 0
        });
        assert_eq!(
            part.stops.load(Ordering::SeqCst),
            1,
            "{link:?}: the part saw no STOP"
        );
        assert_eq!(
            peek(&region, CR1) & CR1_STOP,
            0,
            "{link:?}: STOP stayed set"
        );
        assert_eq!(
            peek_with(&region, SR1, MemAttrs::DEBUG) & SR1_ADDR,
            0,
            "{link:?}: a STOP leaves no ADDR behind"
        );
        assert!(!ctrl.stretching(), "{link:?}: SCL is still held");
        // The next START is not queued behind anything.
        poke(&region, CR1, CR1_PE | CR1_START);
        run_until(&ctrl, &region, &mut now, "the next SB", |sr1, _| {
            sr1 & SR1_SB != 0
        });
        assert_ne!(peek_with(&region, SR2, MemAttrs::DEBUG) & SR2_MSL, 0);
    }
}

#[test]
fn a_stop_after_a_nacked_address_still_ends_the_transfer() {
    // The NACK path goes through `Stage::Held`, which always honoured `STOP`;
    // this pins it beside the `ADDR` case above.
    for link in [Link::Transactional, Link::Wired] {
        let (ctrl, region, part, _engine) = pinged_board(link);
        let mut now = 0;
        poke(&region, CR1, CR1_PE | CR1_START);
        run_until(&ctrl, &region, &mut now, "SB", |sr1, _| sr1 & SR1_SB != 0);
        peek(&region, SR1);
        // 0x22 is nobody.
        poke(&region, DR, 0x22 << 1);
        run_until(&ctrl, &region, &mut now, "AF", |sr1, _| sr1 & SR1_AF != 0);
        poke(&region, CR1, CR1_PE | CR1_STOP);
        run_until(&ctrl, &region, &mut now, "the STOP", |_, sr2| {
            sr2 & (SR2_MSL | SR2_BUSY) == 0
        });
        assert_eq!(
            peek(&region, CR1) & CR1_STOP,
            0,
            "{link:?}: STOP stayed set"
        );
        assert_eq!(part.addressed.load(Ordering::SeqCst), 0, "{link:?}");
        poke(&region, SR1, !SR1_AF);
        poke(&region, CR1, CR1_PE | CR1_START);
        run_until(&ctrl, &region, &mut now, "the next SB", |sr1, _| {
            sr1 & SR1_SB != 0
        });
    }
}

#[test]
fn a_stop_set_during_the_start_event_is_generated_too() {
    // The other half of `STOP`'s description: "after the current Start
    // condition is sent". `SB` is set and nothing has been addressed.
    for link in [Link::Transactional, Link::Wired] {
        let (ctrl, region, part, _engine) = pinged_board(link);
        let mut now = 0;
        poke(&region, CR1, CR1_PE | CR1_START);
        run_until(&ctrl, &region, &mut now, "SB", |sr1, _| sr1 & SR1_SB != 0);
        poke(&region, CR1, CR1_PE | CR1_STOP);
        run_until(&ctrl, &region, &mut now, "the STOP", |_, sr2| {
            sr2 & (SR2_MSL | SR2_BUSY) == 0
        });
        assert_eq!(
            peek(&region, CR1) & CR1_STOP,
            0,
            "{link:?}: STOP stayed set"
        );
        assert_eq!(peek_with(&region, SR1, MemAttrs::DEBUG) & SR1_SB, 0);
        assert_eq!(part.addressed.load(Ordering::SeqCst), 0, "{link:?}");
    }
}

// ---------------------------------------------------------------------------
// A wired controller with nothing on its pins, snapshotted mid-transfer
// ---------------------------------------------------------------------------

/// The device's chunk, as bytes.
fn chunk_bytes(dev: &dyn Device) -> Vec<u8> {
    let class = dev.class();
    let mut shape = MachineShape::new();
    shape.add_device("d", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", class.name, class.version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// A wired controller whose SCL and SDA reach nothing, as an I²C a board
/// declares and never wires is: initialised as [`Board::init`] does.
fn unwired() -> (Stm32I2c, RegionRef) {
    let ctrl = Stm32I2c::with_bus(Link::Wired, None).expect("a wired controller");
    let region = regs(&ctrl);
    poke(&region, CR2, 42);
    poke(&region, CCR, CCR_VALUE_USED);
    poke(&region, TRISE, 43);
    poke(&region, CR1, CR1_PE);
    (ctrl, region)
}

#[test]
fn an_unwired_controller_snapshotted_mid_transfer_loads_back_byte_identical() {
    // Every point between the START and the STOP: the START in flight, `SB`
    // waiting for `EV5`, the address byte going out (into nothing, so it is
    // NACKed), `AF` held, and the STOP in flight.
    for cut in 0..5 {
        let (a, ra) = unwired();
        let mut now = 0;
        poke(&ra, CR1, CR1_PE | CR1_START);
        if cut >= 1 {
            run_until(&a, &ra, &mut now, "SB", |sr1, _| sr1 & SR1_SB != 0);
            peek(&ra, SR1);
        }
        if cut >= 2 {
            poke(&ra, DR, 0x10 << 1);
            now += 3;
            a.advance_to(now);
        }
        if cut >= 3 {
            run_until(&a, &ra, &mut now, "AF", |sr1, _| sr1 & SR1_AF != 0);
        }
        if cut >= 4 {
            poke(&ra, CR1, CR1_PE | CR1_STOP);
            now += 1;
            a.advance_to(now);
        }

        if cut >= 1 {
            // RM0090 §25.6.7: `BUSY` is "set by hardware on detection of SDA
            // or SCL low". Our own START pulled both down, wired or not.
            assert_ne!(
                peek_with(&ra, SR2, MemAttrs::DEBUG) & SR2_BUSY,
                0,
                "cut {cut}: an unwired controller missed its own START"
            );
        }

        let saved = chunk_bytes(&a);
        let (b, rb) = unwired();
        carry(&a, &b);
        // What a machine does after loading every chunk: the realize sweep's
        // announcement, which re-derives the engine's levels from its pins.
        b.announce("");
        assert_eq!(
            chunk_bytes(&b),
            saved,
            "cut {cut}: the restored controller saves different bytes"
        );

        // Both copies run on to the STOP in lockstep, the same driver acting
        // on each: a STOP as soon as the START is in or the address is
        // refused.
        let mut stopped = false;
        let mut sent = cut >= 4;
        for _ in 0..4_000 {
            if !sent && peek_with(&ra, SR1, MemAttrs::DEBUG) & (SR1_AF | SR1_SB) != 0 {
                for region in [&ra, &rb] {
                    poke(region, SR1, !SR1_AF);
                    poke(region, CR1, CR1_PE | CR1_STOP);
                }
                sent = true;
            }
            now += 1;
            a.advance_to(now);
            b.advance_to(now);
            assert_eq!(
                chunk_bytes(&b),
                chunk_bytes(&a),
                "cut {cut}: the two copies parted at tick {now}"
            );
            if peek_with(&ra, SR2, MemAttrs::DEBUG) & SR2_MSL == 0
                && peek_with(&ra, CR1, MemAttrs::DEBUG) & CR1_STOP == 0
            {
                stopped = true;
                break;
            }
        }
        assert!(stopped, "cut {cut}: never reached the STOP");
    }
}

// ---------------------------------------------------------------------------
// `POS`: the two-byte master reception (RM0090 Rev 19 §27.3.3)
// ---------------------------------------------------------------------------

/// Which of the two published orderings of the two-byte reception to drive.
#[derive(Debug, Clone, Copy)]
enum TwoByte {
    /// RM0090 Rev 19 §27.3.3: set `POS` and `ACK`, wait for `ADDR`, clear
    /// `ADDR`, then clear `ACK` — while the first byte is being clocked in.
    AckClearedAfterAddr,
    /// RM0008's ordering: `ADDR` set, clear `ACK` and set `POS` while SCL is
    /// still stretched, then clear `ADDR`.
    AckClearedDuringAddr,
}

impl Board {
    /// A random read of two bytes, finished the `POS` way: wait for `BTF`
    /// (byte 1 in `DR`, byte 2 in the shift register), `STOP`, read `DR`
    /// twice. Returns `SR1` as the wait for `BTF` found it, and the bytes.
    fn read_two_with_pos(&mut self, address: u8, word: u8, how: TwoByte) -> (u32, [u8; 2]) {
        poke(&self.region, CR1, CR1_PE | CR1_ACK | CR1_START);
        self.wait(SR1_SB);
        peek(&self.region, SR1);
        poke(&self.region, DR, u32::from(address << 1));
        self.wait(SR1_ADDR);
        peek(&self.region, SR1);
        peek(&self.region, SR2);
        self.wait(SR1_TXE);
        poke(&self.region, DR, u32::from(word));
        self.wait(SR1_BTF);

        let setup = match how {
            TwoByte::AckClearedAfterAddr => CR1_PE | CR1_ACK | CR1_POS,
            TwoByte::AckClearedDuringAddr => CR1_PE | CR1_ACK,
        };
        poke(&self.region, CR1, setup | CR1_START);
        self.wait(SR1_SB);
        peek(&self.region, SR1);
        poke(&self.region, DR, u32::from((address << 1) | 1));
        self.wait(SR1_ADDR);
        match how {
            TwoByte::AckClearedAfterAddr => {
                peek(&self.region, SR1);
                peek(&self.region, SR2);
                poke(&self.region, CR1, CR1_PE | CR1_POS);
            }
            TwoByte::AckClearedDuringAddr => {
                poke(&self.region, CR1, CR1_PE | CR1_POS);
                peek(&self.region, SR1);
                peek(&self.region, SR2);
            }
        }
        let sr1 = self.wait(SR1_RXNE | SR1_BTF);
        poke(&self.region, CR1, CR1_PE | CR1_POS | CR1_STOP);
        let first = peek(&self.region, DR) as u8;
        let second = peek(&self.region, DR) as u8;
        for _ in 0..200 {
            if peek_with(&self.region, SR2, MemAttrs::DEBUG) & SR2_MSL == 0 {
                break;
            }
            self.step(1);
        }
        (sr1, [first, second])
    }
}

#[test]
fn a_two_byte_read_with_pos_acknowledges_the_first_byte_and_sets_btf_on_the_second() {
    // rsemu#182: on the transactional link the cleared `ACK` landed on the
    // byte in flight, so the read ended after one byte, `BTF` never set, and
    // `DR` read back byte 1 twice.
    for link in [Link::Transactional, Link::Wired] {
        for how in [TwoByte::AckClearedAfterAddr, TwoByte::AckClearedDuringAddr] {
            let mut board = Board::new(link);
            board.init();
            board.write_page(0x50, 0x20, &[0x01, 0x15, 0x99, 0x98]);
            board.step(DEFAULT_EEPROM_WRITE);
            let (sr1, bytes) = board.read_two_with_pos(0x50, 0x20, how);
            assert_eq!(
                sr1 & (SR1_RXNE | SR1_BTF),
                SR1_RXNE | SR1_BTF,
                "{link}, {how:?}"
            );
            assert_eq!(bytes, [0x01, 0x15], "{link}, {how:?}");
            assert_eq!(
                peek_with(&board.region, SR1, MemAttrs::DEBUG) & (SR1_RXNE | SR1_BTF),
                0,
                "{link}, {how:?}: both bytes served"
            );
            assert_eq!(
                peek_with(&board.region, SR2, MemAttrs::DEBUG) & SR2_MSL,
                0,
                "{link}, {how:?}: the STOP went out"
            );
            // And the controller carries on: the next transfer works.
            board.write_page(0x50, 0x30, &[7]);
            board.step(DEFAULT_EEPROM_WRITE);
            assert_eq!(board.eeprom.byte(0x30), Some(7), "{link}, {how:?}");
        }
    }
}

#[test]
fn the_other_receive_lengths_still_end_where_they_should_with_pos_clear() {
    // N = 1 (ACK cleared in the ADDR event) and N > 2 (ACK cleared before
    // the last byte) through the same board, so the `POS` path did not
    // move the `POS` = 0 one.
    for link in [Link::Transactional, Link::Wired] {
        let mut board = Board::new(link);
        board.init();
        let page = [9_u8, 8, 7, 6, 5];
        board.write_page(0x50, 0x40, &page);
        board.step(DEFAULT_EEPROM_WRITE);
        for count in 1..=page.len() {
            assert_eq!(
                board.read_from(0x50, 0x40, count),
                page[..count].to_vec(),
                "{link}, {count} bytes"
            );
        }
    }
}

#[test]
fn pos_is_cleared_with_pe() {
    // RM0090 Rev 19 §27.6.1: `POS` is "cleared by hardware when PE=0".
    let mut board = Board::new(Link::Transactional);
    board.init();
    poke(&board.region, CR1, CR1_PE | CR1_POS);
    assert_eq!(peek(&board.region, CR1) & CR1_POS, CR1_POS);
    poke(&board.region, CR1, CR1_POS);
    assert_eq!(peek(&board.region, CR1) & CR1_POS, 0);
}

#[test]
fn a_version_4_chunk_upgrades_with_the_next_acknowledge_taken_from_ack() {
    let mut board = Board::new(Link::Transactional);
    board.init();
    poke(&board.region, CR1, CR1_PE | CR1_ACK);
    let class = board.ctrl.class();
    // A v4 chunk is a v5 one without its trailing `pos_ack`.
    let v5 = chunk_bytes(&board.ctrl);
    let reader = StateReader::new(&v5).unwrap();
    let chunk = reader
        .load("d", class.name, STATE_VERSION, &Migrations::new())
        .unwrap();
    let mut body = chunk.reader();
    let all = body.take(body.remaining()).unwrap();
    let v4_body = &all[..all.len() - 1];
    let mut shape = MachineShape::new();
    shape.add_device("d", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    w.raw_chunk("d", class.name, 4, v4_body).unwrap();
    let v4 = w.to_vec().unwrap();

    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let reader = StateReader::new(&v4).unwrap();
    let chunk = reader.load("d", class.name, STATE_VERSION, &steps).unwrap();
    assert!(chunk.migrated());
    let other = Board::new(Link::Transactional);
    other.ctrl.load(&mut chunk.reader()).unwrap();
    // The v5 board had not been addressed, so its own latch was still clear;
    // the step takes `CR1.ACK`, which is what a v4 build would have used.
    assert!(!board.ctrl.shared.state.lock().pos_ack);
    assert!(other.ctrl.shared.state.lock().pos_ack);
}
