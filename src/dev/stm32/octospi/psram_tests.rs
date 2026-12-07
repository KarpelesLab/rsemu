//! A QSPI pseudo-static RAM behind this controller.
//!
//! The claim: a store and a load inside an `stm32.octospi`'s memory-mapped
//! window reach the part as real frames, at whatever width `CCR` was
//! programmed for. Not a recorder and not a stub on either end — a real
//! controller building the frame out of its registers, and a real part
//! decoding it.
//!
//! This lived with the part's tests until the split (`docs/split/design.md`
//! §2.5): `dev-stm32` depends on `dev-storage`, so the part's tests naming an
//! STM32 block would close a cycle.

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::spi::{ChipSelect, SpiBus};
use crate::core::device::Device;
use crate::core::props::{Props, Value};
use crate::core::space::{MemAttrs, MemOps, RegionKind, RegionRef};
use crate::dev::psram::{AP_MEMORY, KGD, Psram};

use super::Octospi;

/// A 64 KiB part: big enough for two 1 KiB pages' worth of interesting
/// addresses, small enough to snapshot in a test.
const SIZE: u64 = 64 * 1024;

// The part's opcodes (AP Memory APS6404L datasheet, command table).
/// Fast Read: eight dummy clocks.
const CMD_FAST_READ: u8 = 0x0b;
/// Fast Read Quad: six dummy clocks, address and data on four wires.
const CMD_FAST_READ_QUAD: u8 = 0xeb;
/// Write: single line in SPI mode, every phase quad in QPI.
const CMD_WRITE: u8 = 0x02;
/// Quad Write: address and data on four wires.
const CMD_QUAD_WRITE: u8 = 0x38;
/// Enter Quad Mode. Afterwards every phase of every frame is four wires.
const CMD_ENTER_QUAD: u8 = 0x35;
/// Reset Enable. Only `99h` immediately after it resets the part.
const CMD_RESET_ENABLE: u8 = 0x66;
/// Reset.
const CMD_RESET: u8 = 0x99;
/// Read ID, after a 24-bit address phase.
const CMD_READ_ID: u8 = 0x9f;

/// `len` bytes of the part's array from `at`, read without a frame.
fn contents(part: &Psram, at: u64, len: usize) -> Vec<u8> {
    let mut out = alloc::vec![0u8; len];
    part.read_contents(at, &mut out).expect("inside the part");
    out
}

/// `DEVSIZE` for a part of `SIZE` bytes: the field holds the exponent less
/// one, so `2^(DEVSIZE + 1)` is the density.
const DEVSIZE: u32 = 15;

/// `CR`: enable, memory-mapped (`FMODE = 11`).
const CR_MAPPED: u32 = 1 | (3 << 28);
/// `CR` with the chip-select timeout counter running as well.
const CR_MAPPED_TIMEOUT: u32 = CR_MAPPED | (1 << 3);

/// A `CCR` with an opcode on `imode` wires, a 24-bit address on `admode`
/// and data on `dmode`. The mode encodings are `1` single and `3` quad.
const fn ccr(imode: u32, admode: u32, dmode: u32) -> u32 {
    imode | (admode << 8) | (2 << 12) | (dmode << 24)
}

struct Board {
    part: Psram,
    regs: Arc<dyn MemOps>,
    window: Arc<dyn MemOps>,
    // Held so the controller's chip select keeps answering.
    _octospi: Octospi,
}

fn io(region: RegionRef) -> Arc<dyn MemOps> {
    match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!("both regions are MMIO"),
    }
}

/// A controller and a part on one bus, with `props` deciding the part.
fn board(props: Props) -> Board {
    let bus = Arc::new(SpiBus::new());
    let part = Psram::new(&props).expect("a plausible part");
    bus.attach(ChipSelect(0), part.slave())
        .expect("cs0 is free");
    let octospi = Octospi::with_bus(Some(Arc::clone(&bus)), ChipSelect(0), SIZE);
    let regs = io(octospi.region("regs").expect("registers"));
    let window = io(octospi.region("mem").expect("the aperture"));
    Board {
        part,
        regs,
        window,
        _octospi: octospi,
    }
}

fn plain_board() -> Board {
    board(Props::new().with("size", Value::Size(SIZE)))
}

impl Board {
    fn poke(&self, offset: u64, value: u32) {
        self.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is a legal cycle");
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a word read is a legal cycle");
        u32::from_le_bytes(bytes)
    }

    /// Program the read and write command sets for single-line `0Bh` and
    /// `02h`, and put the peripheral in memory-mapped mode.
    fn single_line(&self) {
        self.poke(0x008, DEVSIZE << 16);
        self.poke(0x100, ccr(1, 1, 1));
        self.poke(0x108, 8); // `0Bh` takes eight dummy clocks, one byte.
        self.poke(0x110, u32::from(CMD_FAST_READ));
        self.poke(0x180, ccr(1, 1, 1));
        self.poke(0x188, 0);
        self.poke(0x190, u32::from(CMD_WRITE));
        self.poke(0x000, CR_MAPPED);
    }

    /// The same for `EBh` and `38h`: a one-line opcode, everything else on
    /// four wires. `DCYC = 6` at that width is 24 bits — three bytes —
    /// which is the conversion that was wrong before `Lines` existed.
    fn quad(&self) {
        self.poke(0x008, DEVSIZE << 16);
        self.poke(0x100, ccr(1, 3, 3));
        self.poke(0x108, 6);
        self.poke(0x110, u32::from(CMD_FAST_READ_QUAD));
        self.poke(0x180, ccr(1, 3, 3));
        self.poke(0x188, 0);
        self.poke(0x190, u32::from(CMD_QUAD_WRITE));
        self.poke(0x000, CR_MAPPED);
    }

    fn store(&self, at: u64, bytes: &[u8]) {
        self.window
            .write(at, bytes, MemAttrs::DEFAULT)
            .expect("inside the window");
    }

    fn load(&self, at: u64, len: usize) -> Vec<u8> {
        let mut out = alloc::vec![0u8; len];
        self.window
            .read(at, &mut out, MemAttrs::DEFAULT)
            .expect("inside the window");
        out
    }
}

#[test]
fn memory_mapped_mode_lets_a_guest_store_and_load_on_one_wire() {
    let board = plain_board();
    board.single_line();
    board.store(0x1234, &0xdead_beefu32.to_le_bytes());
    assert_eq!(board.load(0x1234, 4), 0xdead_beefu32.to_le_bytes());
    // And nothing kept a copy on the side: the bytes are in the part's own
    // array, reachable only through the frames the controller clocked.
    assert_eq!(
        contents(&board.part, 0x1234, 4),
        0xdead_beefu32.to_le_bytes()
    );
}

#[test]
fn memory_mapped_mode_lets_a_guest_store_and_load_on_four() {
    let board = plain_board();
    board.quad();
    board.store(0x2000, b"quad-mapped");
    assert_eq!(board.load(0x2000, 11), b"quad-mapped");
    assert_eq!(contents(&board.part, 0x2000, 11), b"quad-mapped");
}

#[test]
fn a_kilobyte_memset_and_memcmp_through_the_window_agrees() {
    let board = plain_board();
    board.quad();
    let pattern: Vec<u8> = (0..1024u32).map(|i| (i * 7) as u8).collect();
    // A boundary-crossing base on purpose: the part wraps a burst inside
    // its 1 KiB page, so this only works if the controller releases the
    // chip select at the boundary. `CSBOUND = 10` is that field.
    board.poke(0x010, 10 << 16);
    board.store(0x300, &pattern);
    assert_eq!(board.load(0x300, 1024), pattern);
    assert_eq!(contents(&board.part, 0x300, 1024), pattern);
}

#[test]
fn without_csbound_a_burst_across_a_page_wraps_and_the_data_is_wrong() {
    // The negative of the test above, and the reason `CSBOUND` had to be
    // implemented rather than assumed away: the part's wrap is real, and a
    // controller that never lets go of the chip select gets bitten by it.
    let board = plain_board();
    board.quad();
    let pattern: Vec<u8> = (0..1024u32).map(|i| (i * 7) as u8).collect();
    board.store(0x300, &pattern);
    assert_ne!(
        contents(&board.part, 0x300, 1024),
        pattern,
        "a burst that ran past 0x400 should have wrapped to 0x000"
    );
    // Specifically: the tail landed at the start of page 0.
    assert_eq!(contents(&board.part, 0x000, 16), pattern[0x100..0x110]);
}

#[test]
fn holding_cs_past_tcem_raises_tof_and_maxtran_is_how_a_driver_avoids_it() {
    // Eight clocks of budget on the part, so any real burst blows it, and
    // `LPTR` set to the same number so the controller agrees about where
    // the line is.
    let board = board(
        Props::new()
            .with("size", Value::Size(SIZE))
            .with("tcem-cycles", Value::Uint(8))
            .with("tcem-check", Value::Str("log".into())),
    );
    board.single_line();
    board.poke(0x130, 8); // LPTR
    board.poke(0x000, CR_MAPPED_TIMEOUT);

    board.store(0x40, b"long enough to matter");
    assert_ne!(board.peek(0x020) & (1 << 4), 0, "SR.TOF is set");
    assert!(board.part.tcem_violations() > 0, "and the part noticed too");

    // `FCR` clears it, and `MAXTRAN` is how a driver stops it happening:
    // `MAXTRAN + 1` bytes per chip-select assertion. This is the field ST
    // put there for exactly this part's tCEM.
    board.poke(0x024, 1 << 4);
    assert_eq!(board.peek(0x020) & (1 << 4), 0, "SR.TOF cleared");
    board.poke(0x010, 1); // MAXTRAN = 1, so two bytes per assertion.
    let before = board.part.tcem_violations();
    board.store(0x80, b"aaaa");
    assert!(
        board.part.tcem_violations() - before <= 2,
        "MAXTRAN split the burst into short frames"
    );
}

#[test]
fn a_debug_read_of_the_window_is_refused_rather_than_moving_the_part() {
    // `MemAttrs::debug` on a bus has no side-effect-free route: reaching
    // the part means asserting a chip select and clocking a frame.
    let board = plain_board();
    board.single_line();
    board.store(0x10, b"seen");
    let mut out = [0u8; 4];
    assert!(board.window.read(0x10, &mut out, MemAttrs::DEBUG).is_err());
    // And the part's own side door answers instead, which is where a
    // debugger is supposed to look.
    assert_eq!(contents(&board.part, 0x10, 4), b"seen");
}

/// `CR`: enable, indirect read (`FMODE = 01`).
const CR_INDIRECT_READ: u32 = 1 | (1 << 28);
/// `CR`: enable, indirect write (`FMODE = 00`), which is also how a
/// command with no data phase is issued.
const CR_INDIRECT_WRITE: u32 = 1;

impl Board {
    /// Clock a header-only command — `66h`, `99h` — through the indirect
    /// path. Writing `IR` is what starts one, because there is no address
    /// phase to write `AR` for.
    fn command(&self, opcode: u8) {
        self.poke(0x000, CR_INDIRECT_WRITE);
        self.poke(0x100, 1); // IMODE = 1, nothing else.
        self.poke(0x110, u32::from(opcode));
    }

    /// One byte into `DR`, which is how a driver feeds an indirect write.
    fn push(&self, byte: u8) {
        self.regs
            .write(0x050, &[byte], MemAttrs::DEFAULT)
            .expect("a byte write of DR is a legal cycle");
    }

    /// `9Fh` with its 24-bit address phase, reading `len` bytes out of
    /// `DR` one at a time — which is what a driver does.
    fn read_id(&self, len: u64) -> Vec<u8> {
        self.poke(0x000, CR_INDIRECT_READ);
        self.poke(0x100, ccr(1, 1, 1));
        self.poke(0x108, 0);
        self.poke(0x110, u32::from(CMD_READ_ID));
        self.poke(0x040, (len - 1) as u32); // DLR holds the length less one.
        self.poke(0x048, 0); // AR: writing it starts the transaction.
        let mut out = alloc::vec![0u8; len as usize];
        for byte in &mut out {
            let mut one = [0u8; 1];
            self.regs
                .read(0x050, &mut one, MemAttrs::DEFAULT)
                .expect("a byte read of DR is a legal cycle");
            *byte = one[0];
        }
        out
    }
}

#[test]
fn indirect_mode_resets_the_part_and_reads_its_identifier() {
    // The issue's first test, and the half of the peripheral the
    // memory-mapped window does not exercise: a driver clocking whole
    // frames through `IR`/`AR`/`DR` rather than a load reaching the part.
    let board = plain_board();
    board.poke(0x008, DEVSIZE << 16);
    board.command(CMD_RESET_ENABLE);
    board.command(CMD_RESET);
    let got = board.read_id(4);
    assert_eq!(&got[..2], &[AP_MEMORY, KGD], "MFID and KGD: {got:02x?}");
}

#[test]
fn in_qpi_mode_a_mapped_store_with_02h_on_four_wires_reads_back() {
    // The Coldcard Mk4/Q's PSRAM set-up (rsemu #95): `35h` through the
    // indirect path, then memory-mapped with `EBh` (six dummy clocks) for
    // reads and `02h` for writes, every phase on four wires.
    let board = plain_board();
    board.poke(0x008, DEVSIZE << 16);
    board.command(CMD_ENTER_QUAD);
    assert!(board.part.quad_mode());
    board.poke(0x100, ccr(3, 3, 3));
    board.poke(0x108, 6);
    board.poke(0x110, u32::from(CMD_FAST_READ_QUAD));
    board.poke(0x180, ccr(3, 3, 3));
    board.poke(0x188, 0);
    board.poke(0x190, u32::from(CMD_WRITE));
    board.poke(0x000, CR_MAPPED);
    board.store(0x4321, &0x1234_5678u32.to_le_bytes());
    assert_eq!(board.load(0x4321, 4), 0x1234_5678u32.to_le_bytes());
    assert_eq!(
        contents(&board.part, 0x4321, 4),
        0x1234_5678u32.to_le_bytes()
    );
}

#[test]
fn an_indirect_write_and_a_mapped_read_see_one_array() {
    // Both halves of the peripheral, against the same part: `02h` pushed
    // through `DR` a byte at a time, read back through the window.
    let board = plain_board();
    board.poke(0x008, DEVSIZE << 16);
    board.poke(0x000, CR_INDIRECT_WRITE);
    board.poke(0x100, ccr(1, 1, 1));
    board.poke(0x108, 0);
    board.poke(0x110, u32::from(CMD_WRITE));
    board.poke(0x040, 3); // four bytes
    board.poke(0x048, 0x500); // AR is what starts it
    for byte in b"both" {
        board.push(*byte);
    }
    board.single_line();
    assert_eq!(board.load(0x500, 4), b"both");
}
