//! A QUADSPI driving a real `flash.spinor`: the frames it builds out of `CCR`,
//! its FIFO, status polling and the memory-mapped window, checked against
//! what the part answers.

use super::*;
use crate::core::props::Value;
use crate::core::space::RegionKind;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// `FSIZE` for a 1 MiB part, whose size is `2^(FSIZE + 1)`.
const FSIZE: u32 = 19 << DCR_FSIZE_SHIFT;

fn io(region: RegionRef) -> Arc<dyn MemOps> {
    match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!("both regions are MMIO"),
    }
}

/// A `CCR`: `INSTRUCTION`, then the mode/size fields in the register's
/// order. Modes are 0 none, 1 single, 2 dual, 3 quad; sizes are bytes.
#[allow(clippy::too_many_arguments)]
const fn ccr(
    instruction: u8,
    imode: u32,
    admode: u32,
    address_bytes: u32,
    abmode: u32,
    alternate_bytes: u32,
    dcyc: u32,
    dmode: u32,
    fmode: u32,
) -> u32 {
    instruction as u32
        | (imode << CCR_IMODE_SHIFT)
        | (admode << CCR_ADMODE_SHIFT)
        | (address_bytes.saturating_sub(1) << CCR_ADSIZE_SHIFT)
        | (abmode << CCR_ABMODE_SHIFT)
        | (alternate_bytes.saturating_sub(1) << CCR_ABSIZE_SHIFT)
        | (dcyc << CCR_DCYC_SHIFT)
        | (dmode << CCR_DMODE_SHIFT)
        | (fmode << CCR_FMODE_SHIFT)
}

/// A slave that writes down the MOSI bytes of every frame.
#[derive(Debug)]
struct Recorder {
    frames: Mutex<Vec<Vec<u8>>>,
}

impl crate::bus::spi::SpiSlave for Recorder {
    fn format(&self) -> crate::bus::spi::Format {
        crate::bus::spi::Format::DEFAULT
    }

    fn select(&self, selected: bool) {
        if selected {
            self.frames.lock().push(Vec::new());
        }
    }

    fn transfer(&self, mosi: u32) -> u32 {
        if let Some(frame) = self.frames.lock().last_mut() {
            frame.push(mosi as u8);
        }
        0x5a
    }

    fn peek(&self) -> u32 {
        0x5a
    }
}

#[test]
fn send_instruction_once_skips_the_opcode_after_the_first_frame() {
    // RM0433 §23.3.13. A W25Q*JV has no continuous-read latch
    // (`flash.spinor`'s docs), so this is checked on the wire rather than
    // against a part.
    let bus = Arc::new(SpiBus::new());
    let rec = Arc::new(Recorder {
        frames: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
    });
    bus.attach(
        ChipSelect(0),
        Arc::clone(&rec) as Arc<dyn crate::bus::spi::SpiSlave>,
    )
    .expect("cs0");
    let qspi = Quadspi::with_bus(Some(bus), ChipSelect(0), WINDOW_BYTES);
    let regs = io(qspi.region("regs").expect("registers"));
    let window = io(qspi.region("mem").expect("the window"));
    let poke = |offset: u64, value: u32| {
        regs.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    };
    poke(DCR, FSIZE);
    poke(CR, CR_EN);
    poke(ABR, 0x20);
    poke(CCR, ccr(0xeb, 1, 3, 3, 3, 1, 4, 3, FMODE_MAPPED) | CCR_SIOO);
    let mut byte = [0u8; 1];
    window
        .read(0x0102, &mut byte, MemAttrs::DEFAULT)
        .expect("first");
    window
        .read(0x0304, &mut byte, MemAttrs::DEFAULT)
        .expect("second");
    let frames = rec.frames.lock().clone();
    // Opcode, three address bytes, the mode byte, two dummy bytes, one data.
    assert_eq!(frames[0], [0xeb, 0x00, 0x01, 0x02, 0x20, 0xff, 0xff, 0xff]);
    assert_eq!(frames[1], [0x00, 0x03, 0x04, 0x20, 0xff, 0xff, 0xff]);
    // A `CCR` write puts the instruction back.
    poke(CR, CR_EN | CR_ABORT);
    poke(CCR, ccr(0xeb, 1, 3, 3, 3, 1, 4, 3, FMODE_MAPPED) | CCR_SIOO);
    window.read(0, &mut byte, MemAttrs::DEFAULT).expect("third");
    assert_eq!(rec.frames.lock()[2][0], 0xeb);
}

// ---------------------------------------------------------------------------
// snapshots
// ---------------------------------------------------------------------------

fn snapshot(qspi: &Quadspi) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("qspi", CLASS.name).expect("a fresh shape");
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("qspi", CLASS.name, CLASS.version)
            .expect("one chunk");
        qspi.save(&mut chunk).expect("it saves");
    }
    w.to_vec().expect("a snapshot")
}

fn restore(qspi: &Quadspi, bytes: &[u8]) {
    let reader = StateReader::new(bytes).expect("a snapshot");
    let chunk = reader
        .load("qspi", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    qspi.load(&mut chunk.reader()).expect("it loads");
}

#[test]
fn a_snapshot_mid_write_round_trips_without_a_part() {
    // The same claim as the flash-backed test below, on the wire alone so it
    // runs with nothing but this feature: an indirect write left open by a
    // `DR` write that did not finish it.
    let bus = Arc::new(SpiBus::new());
    let rec = Arc::new(Recorder {
        frames: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
    });
    bus.attach(
        ChipSelect(0),
        Arc::clone(&rec) as Arc<dyn crate::bus::spi::SpiSlave>,
    )
    .expect("cs0");
    let qspi = Quadspi::with_bus(Some(Arc::clone(&bus)), ChipSelect(0), WINDOW_BYTES);
    let regs = io(qspi.region("regs").expect("registers"));
    let poke = |offset: u64, value: u32| {
        regs.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    };
    poke(DCR, FSIZE);
    poke(CR, CR_EN | CR_TCIE);
    poke(CCR, ccr(0x02, 1, 1, 3, 0, 0, 0, 1, FMODE_WRITE));
    poke(DLR, 8 - 1);
    poke(AR, 0x40);
    poke(DR, 0x0403_0201);
    assert!(qspi.selecting(), "four of eight bytes sent");
    let first = snapshot(&qspi);

    let other = Quadspi::with_bus(Some(bus), ChipSelect(0), WINDOW_BYTES);
    restore(&other, &first);
    assert_eq!(snapshot(&other), first, "identical bytes");
    assert_eq!(other.status(), qspi.status());
    assert!(other.selecting());
}

#[test]
fn a_corrupt_snapshot_is_refused() {
    let qspi = Quadspi::with_bus(None, ChipSelect(0), WINDOW_BYTES);
    let mut shape = MachineShape::new();
    shape.add_device("qspi", CLASS.name).expect("a fresh shape");
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("qspi", CLASS.name, CLASS.version)
            .expect("one chunk");
        for _ in 0..12 {
            chunk.write_u32(0).expect("u32");
        }
        chunk.write_bytes(&[0u8; 40]).expect("too many FIFO bytes");
        chunk.write_u8(0).expect("op");
        chunk.write_u64(0).expect("remaining");
        for _ in 0..3 {
            chunk.write_bool(false).expect("bool");
        }
    }
    let bytes = w.to_vec().expect("a snapshot");
    let reader = StateReader::new(&bytes).expect("a snapshot");
    let chunk = reader
        .load("qspi", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk is there");
    assert!(qspi.load(&mut chunk.reader()).is_err());
}

#[test]
fn only_a_transactional_link_is_accepted() {
    let e = Quadspi::new(
        &Props::new()
            .with("link", Value::Str("wired".into()))
            .with("bus", Value::Str("q".into())),
    )
    .expect_err("wired is refused")
    .to_string();
    assert!(e.contains("transactional"), "{e}");
}

/// The tests with a real `flash.spinor` on the other end.
#[cfg(feature = "dev-flash-spinor")]
mod flash {
    use super::*;
    use crate::dev::flash::spinor::SpiNor;

    /// A 1 MiB part.
    const FLASH: u64 = 1 << 20;

    struct Harness {
        qspi: Quadspi,
        nor: SpiNor,
        regs: Arc<dyn MemOps>,
        window: Arc<dyn MemOps>,
    }

    fn harness() -> Harness {
        let bus = Arc::new(SpiBus::new());
        let nor = SpiNor::new(&Props::new().with("size", Value::Size(FLASH))).expect("a part");
        bus.attach(ChipSelect(0), nor.slave()).expect("cs0 is free");
        let qspi = Quadspi::with_bus(Some(bus), ChipSelect(0), WINDOW_BYTES);
        let regs = io(qspi.region("regs").expect("registers"));
        let window = io(qspi.region("mem").expect("the window"));
        Harness {
            qspi,
            nor,
            regs,
            window,
        }
    }

    impl Harness {
        fn write(&self, offset: u64, value: u32) {
            self.regs
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .expect("a word write");
        }

        fn read(&self, offset: u64) -> u32 {
            let mut b = [0u8; 4];
            self.regs
                .read(offset, &mut b, MemAttrs::DEFAULT)
                .expect("a word read");
            u32::from_le_bytes(b)
        }

        fn dr_bytes(&self, n: usize) -> Vec<u8> {
            let mut out = alloc::vec![0u8; n];
            for byte in &mut out {
                let mut b = [0u8; 1];
                self.regs
                    .read(DR, &mut b, MemAttrs::DEFAULT)
                    .expect("a byte read of DR");
                *byte = b[0];
            }
            out
        }

        fn flevel(&self) -> u32 {
            (self.qspi.status() >> SR_FLEVEL_SHIFT) & 0x3f
        }

        /// `EN`, the part's size, and `FTHRES` = `fthres`.
        fn enable(&self, fthres: u32) {
            self.write(DCR, FSIZE);
            self.write(CR, CR_EN | (fthres << CR_FTHRES_SHIFT));
        }

        fn write_enable(&self) {
            self.write(CCR, ccr(0x06, 1, 0, 0, 0, 0, 0, 0, FMODE_WRITE));
            assert_eq!(self.read(SR) & SR_TCF, SR_TCF, "06h completes at once");
            self.write(FCR, SR_TCF);
        }
    }

    #[test]
    fn every_register_resets_to_zero() {
        let h = harness();
        for offset in [CR, DCR, SR, DLR, CCR, AR, ABR, DR, PSMKR, PSMAR, PIR, LPTR] {
            assert_eq!(h.read(offset), 0, "offset {offset:#x}");
        }
        assert!(!h.qspi.irq_asserted());
    }

    #[test]
    fn the_jedec_id_arrives_in_the_fifo_on_the_ccr_write() {
        let h = harness();
        h.enable(0);
        h.write(DLR, 3 - 1);
        // Indirect read with no address: the `CCR` write is the trigger.
        h.write(CCR, ccr(0x9f, 1, 0, 0, 0, 0, 0, 1, FMODE_READ));
        let sr = h.read(SR);
        assert_eq!(sr & SR_TCF, SR_TCF, "all three bytes came off the part");
        assert_eq!(sr & SR_BUSY, SR_BUSY, "but the FIFO still holds them");
        assert_eq!(sr & SR_FTF, SR_FTF);
        assert_eq!(h.flevel(), 3);
        assert!(
            !h.qspi.selecting(),
            "the chip select rose after the last byte"
        );
        // A word read pops what there is.
        let word = h.read(DR).to_le_bytes();
        assert_eq!(&word[..3], &h.nor.jedec_id());
        assert_eq!(h.read(SR) & (SR_BUSY | SR_FTF), 0, "empty and idle");
    }

    #[test]
    fn a_fast_read_honours_the_dummy_cycles_and_the_refill_rule() {
        let h = harness();
        let data: Vec<u8> = (0..64u8).map(|i| i.wrapping_mul(7) ^ 0x5a).collect();
        h.nor.load_image(0x1000, &data).expect("preloaded");
        h.enable(31); // FTF only on a full FIFO
        h.write(CCR, ccr(0x0b, 1, 1, 3, 0, 0, 8, 1, FMODE_READ));
        h.write(DLR, 64 - 1);
        assert_eq!(
            h.read(SR) & SR_BUSY,
            0,
            "no address yet, so nothing started"
        );
        h.write(AR, 0x1000);
        assert_eq!(h.flevel(), 32, "the FIFO stops when it is full");
        assert_eq!(h.read(SR) & SR_FTF, SR_FTF);
        assert!(h.qspi.selecting(), "with the frame still open");

        let mut got = h.dr_bytes(1);
        assert_eq!(h.flevel(), 31, "one vacant byte does not restart the read");
        assert_eq!(h.read(SR) & SR_FTF, 0, "31 < FTHRES + 1");
        got.extend(h.dr_bytes(3));
        assert_eq!(h.flevel(), 32, "four vacant bytes do");
        got.extend(h.dr_bytes(60));
        assert_eq!(got, data);
        assert_eq!(h.read(SR) & (SR_BUSY | SR_TCF), SR_TCF);
    }

    #[test]
    fn a_quad_io_read_sends_its_mode_byte_and_reads_on_four_lines() {
        let h = harness();
        let data: Vec<u8> = (0..16u8).map(|i| 0xc0 | i).collect();
        h.nor.load_image(0x3_0010, &data).expect("preloaded");
        h.enable(0);
        // `EBh`: address and mode byte on four lines, four dummy clocks on four
        // lines, data on four.
        h.write(ABR, 0xf0);
        h.write(CCR, ccr(0xeb, 1, 3, 3, 3, 1, 4, 3, FMODE_READ));
        h.write(DLR, 16 - 1);
        h.write(AR, 0x3_0010);
        assert_eq!(h.dr_bytes(16), data);
    }

    #[test]
    fn a_page_program_starts_on_the_first_data_register_write() {
        let h = harness();
        h.enable(0);
        assert_eq!(
            h.read(SR) & SR_FTF,
            SR_FTF,
            "an enabled, empty FIFO in write mode has room"
        );
        h.write_enable();
        h.write(CCR, ccr(0x02, 1, 1, 3, 0, 0, 0, 1, FMODE_WRITE));
        h.write(DLR, 8 - 1);
        h.write(AR, 0x2000);
        assert_eq!(
            h.read(SR) & SR_BUSY,
            0,
            "AR does not start a write with data"
        );
        h.write(DR, 0x4433_2211);
        assert_eq!(h.read(SR) & SR_BUSY, SR_BUSY, "the first word did");
        assert!(h.qspi.selecting());
        h.regs
            .write(DR, &0x6655u16.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a half-word adds two bytes");
        // Two bytes needed, a word offered: the extra two are flushed.
        h.write(DR, 0xaaaa_8877);
        assert_eq!(h.read(SR) & (SR_BUSY | SR_TCF), SR_TCF);
        assert!(!h.qspi.selecting());
        let mut out = [0u8; 10];
        h.nor.read_contents(0x2000, &mut out).expect("contents");
        assert_eq!(
            out,
            [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0xff, 0xff]
        );

        // And it reads back through the controller.
        h.write(FCR, SR_TCF);
        h.write(CCR, ccr(0x03, 1, 1, 3, 0, 0, 0, 1, FMODE_READ));
        h.write(AR, 0x2000);
        assert_eq!(h.read(DR), 0x4433_2211);
        assert_eq!(h.read(DR), 0x8877_6655);
    }

    #[test]
    fn status_polling_matches_stops_and_reports_the_status() {
        let h = harness();
        h.enable(0);
        h.write_enable();
        // WEL (bit 1) set: an AND match with APMS stops at once.
        h.write(PSMKR, 0x02);
        h.write(PSMAR, 0x02);
        h.write(CR, CR_EN | CR_APMS | CR_SMIE);
        h.write(DLR, 0);
        h.write(CCR, ccr(0x05, 1, 0, 0, 0, 0, 0, 1, FMODE_POLL));
        let sr = h.read(SR);
        assert_eq!(sr & (SR_SMF | SR_BUSY | SR_FTF), SR_SMF | SR_FTF);
        assert_eq!(sr >> SR_FLEVEL_SHIFT, 0, "FLEVEL is zero while polling");
        assert!(h.qspi.irq_asserted(), "SMIE");
        assert_eq!(h.read(DR) & 0xff, 0x02, "DR holds the unmasked status");
        assert_eq!(h.read(SR) & SR_FTF, 0, "and reading it clears FTF");
        h.write(FCR, SR_SMF);
        assert!(!h.qspi.irq_asserted());

        // WIP (bit 0) never sets on this part, so a wait for it never matches:
        // BUSY stays, each SR read polls again, and ABORT ends it.
        h.write(PSMKR, 0x01);
        h.write(PSMAR, 0x01);
        h.write(CR, CR_EN | CR_APMS);
        h.write(CCR, ccr(0x05, 1, 0, 0, 0, 0, 0, 1, FMODE_POLL));
        for _ in 0..3 {
            assert_eq!(h.read(SR) & (SR_SMF | SR_BUSY), SR_BUSY);
        }
        h.write(CR, CR_EN | CR_ABORT);
        assert_eq!(h.read(SR) & (SR_BUSY | SR_TCF), SR_TCF);
        assert_eq!(h.read(CR) & CR_ABORT, 0, "ABORT clears itself");

        // OR mode: any one unmasked bit that matches.
        h.write(PSMKR, 0x03);
        h.write(PSMAR, 0x03);
        h.write(CR, CR_EN | CR_APMS | CR_PMM);
        h.write(CCR, ccr(0x05, 1, 0, 0, 0, 0, 0, 1, FMODE_POLL));
        assert_eq!(h.read(SR) & (SR_SMF | SR_BUSY), SR_SMF);
    }

    #[test]
    fn the_memory_mapped_window_reads_the_flash() {
        let h = harness();
        let data: Vec<u8> = (0..32u8).map(|i| i ^ 0xa5).collect();
        h.nor.load_image(0x8_0000, &data).expect("preloaded");
        h.enable(0);
        let mut word = [0u8; 4];
        assert_eq!(
            h.window.read(0x8_0000, &mut word, MemAttrs::DEFAULT),
            Err(BusError::BadAccess),
            "not memory-mapped yet: a bus error"
        );
        h.write(CCR, ccr(0x0b, 1, 1, 3, 0, 0, 8, 1, FMODE_MAPPED));
        assert_eq!(h.read(SR) & SR_BUSY, 0, "BUSY waits for the first access");
        h.window
            .read(0x8_0004, &mut word, MemAttrs::DEFAULT)
            .expect("a mapped word");
        assert_eq!(word, data[4..8]);
        assert_eq!(h.read(SR) & SR_BUSY, SR_BUSY);
        // A fetch-sized (half-word) and a wide access are one frame each.
        let mut half = [0u8; 2];
        h.window
            .read(0x8_0001, &mut half, MemAttrs::DEFAULT)
            .expect("a fetch");
        assert_eq!(half, data[1..3]);
        let mut wide = [0u8; 8];
        h.window
            .read(0x8_0010, &mut wide, MemAttrs::DEFAULT)
            .expect("a doubleword");
        assert_eq!(wide, data[16..24]);
        // Past FSIZE is a bus error; so is a store, and a debug read.
        assert_eq!(
            h.window.read(FLASH, &mut word, MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        assert_eq!(
            h.window.write(0, &word, MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
        assert_eq!(
            h.window.read(0x8_0000, &mut word, MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        // AR is ignored in memory-mapped mode, and ABORT leaves it.
        h.write(AR, 0x1234);
        assert_eq!(h.read(AR), 0);
        h.write(CR, CR_EN | CR_ABORT);
        assert_eq!(h.read(SR) & SR_BUSY, 0);
    }

    #[test]
    fn an_out_of_range_address_is_a_transfer_error() {
        let h = harness();
        h.enable(0);
        h.write(CR, CR_EN | CR_TEIE);
        h.write(CCR, ccr(0x03, 1, 1, 3, 0, 0, 0, 1, FMODE_READ));
        h.write(DLR, 0);
        h.write(AR, FLASH as u32);
        assert_eq!(h.read(SR) & (SR_TEF | SR_BUSY), SR_TEF);
        assert!(h.qspi.irq_asserted());
        h.write(FCR, SR_TEF);
        // In range, but running past the end.
        h.write(DLR, 16 - 1);
        h.write(AR, FLASH as u32 - 8);
        assert_eq!(h.read(SR) & SR_TEF, SR_TEF);
        assert!(!h.qspi.selecting());
    }

    #[test]
    fn abort_flushes_the_fifo_and_releases_the_part() {
        let h = harness();
        h.enable(0);
        h.write(CCR, ccr(0x03, 1, 1, 3, 0, 0, 0, 1, FMODE_READ));
        h.write(DLR, 256 - 1);
        h.write(AR, 0);
        assert!(h.qspi.selecting());
        // Registers that need BUSY = 0 ignore a write now.
        h.write(DLR, 3);
        assert_eq!(h.read(DLR), 255);
        h.write(CR, CR_EN | CR_ABORT);
        let sr = h.read(SR);
        assert_eq!(sr & (SR_BUSY | SR_TCF), SR_TCF);
        assert_eq!(h.flevel(), 0);
        assert!(!h.qspi.selecting());
    }

    #[test]
    fn a_debug_read_of_the_data_register_pops_nothing() {
        let h = harness();
        h.nor.load_image(0, &[1, 2, 3, 4]).expect("preloaded");
        h.enable(0);
        h.write(CCR, ccr(0x03, 1, 1, 3, 0, 0, 0, 1, FMODE_READ));
        h.write(DLR, 4 - 1);
        h.write(AR, 0);
        let mut b = [0u8; 4];
        h.regs.read(DR, &mut b, MemAttrs::DEBUG).expect("debug");
        assert_eq!(b, [1, 2, 3, 4]);
        assert_eq!(h.flevel(), 4, "still all there");
        assert_eq!(h.read(DR), 0x0403_0201);
    }

    #[test]
    fn the_dma_request_follows_ftf_under_dmaen() {
        let h = harness();
        h.enable(0);
        assert!(!h.qspi.dma_requesting());
        h.write(CR, CR_EN | CR_DMAEN);
        assert!(h.qspi.dma_requesting(), "write mode, room in the FIFO");
        h.write(CCR, ccr(0x9f, 1, 0, 0, 0, 0, 0, 1, FMODE_READ));
        assert!(h.qspi.dma_requesting(), "three bytes waiting");
        let _ = h.dr_bytes(3);
        assert!(!h.qspi.dma_requesting());
    }

    #[test]
    fn a_gated_block_reads_zero_and_drops_writes() {
        let h = harness();
        h.enable(0);
        let id = WireId::new(1);
        let _pin = Device::sink(&h.qspi, gate::ENABLE_PIN, &[id]).expect("enable");
        assert_eq!(h.read(CR), 0);
        h.write(DLR, 5);
        let mut word = [0u8; 4];
        assert_eq!(
            h.window.read(0, &mut word, MemAttrs::DEFAULT),
            Err(BusError::Unassigned)
        );
    }

    #[test]
    fn a_snapshot_mid_read_round_trips_to_an_identical_state() {
        let h = harness();
        let data: Vec<u8> = (0..100u8).collect();
        h.nor.load_image(0x400, &data).expect("preloaded");
        h.enable(3);
        h.write(CR, CR_EN | (3 << CR_FTHRES_SHIFT) | CR_TCIE | CR_DMAEN);
        h.write(CCR, ccr(0x03, 1, 1, 3, 0, 0, 0, 1, FMODE_READ));
        h.write(DLR, 100 - 1);
        h.write(AR, 0x400);
        let _ = h.dr_bytes(5);
        let first = snapshot(&h.qspi);

        let other = harness();
        restore(&other.qspi, &first);
        assert_eq!(snapshot(&other.qspi), first, "identical bytes");
        assert_eq!(other.qspi.status(), h.qspi.status());
        assert!(other.qspi.selecting(), "the frame is still open");
        assert_eq!(other.dr_bytes(27), data[5..32]);
    }
}
