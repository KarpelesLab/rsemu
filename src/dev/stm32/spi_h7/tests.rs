//! The H7 SPI driven through its registers, as a guest drives it.

use super::*;
use crate::bus::spi::SpiSlave;
use crate::core::props::Value;
use crate::core::space::RegionKind;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Wire;
use crate::core::wire::WireIdAllocator;

/// A slave that answers each word with the complement of the one before.
#[derive(Debug)]
struct Echo {
    format: Format,
    state: Mutex<(u32, Vec<u32>)>,
}

impl Echo {
    fn new(bits: u8) -> Arc<Echo> {
        Arc::new(Echo {
            format: Format::new(Mode::Mode0, bits, BitOrder::MsbFirst),
            state: Mutex::with_rank(LockRank::DEVICE, (0xffff_ffff, Vec::new())),
        })
    }

    fn seen(&self) -> Vec<u32> {
        self.state.lock().1.clone()
    }
}

impl SpiSlave for Echo {
    fn format(&self) -> Format {
        self.format
    }

    fn select(&self, _selected: bool) {}

    fn transfer(&self, mosi: u32) -> u32 {
        let mut state = self.state.lock();
        let out = state.0;
        state.0 = self.format.truncate(!mosi);
        state.1.push(mosi);
        out
    }

    fn peek(&self) -> u32 {
        self.state.lock().0
    }
}

struct Harness {
    spi: Stm32SpiH7,
    regs: Arc<dyn MemOps>,
    bus: Arc<SpiBus>,
    now: core::cell::Cell<u64>,
}

fn harness(fifo: u8) -> Harness {
    let bus = Arc::new(SpiBus::new());
    let spi = Stm32SpiH7::with_bus(
        Link::Transactional,
        Some(Arc::clone(&bus)),
        ChipSelect(0),
        fifo,
    );
    let regs = match spi.region("regs").expect("the block").kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!("MMIO"),
    };
    Harness {
        spi,
        regs,
        bus,
        now: core::cell::Cell::new(0),
    }
}

/// A harness with an [`Echo`] of `bits` on chip select zero.
fn with_echo(bits: u8) -> (Harness, Arc<Echo>) {
    let h = harness(16);
    let echo = Echo::new(bits);
    h.bus
        .attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
        .expect("cs0 is free");
    (h, echo)
}

impl Harness {
    fn write(&self, offset: u64, value: u32) {
        self.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    }

    fn write_bytes(&self, offset: u64, bytes: &[u8]) {
        self.regs
            .write(offset, bytes, MemAttrs::DEFAULT)
            .expect("a legal access");
    }

    fn read(&self, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        self.regs
            .read(offset, &mut b, MemAttrs::DEFAULT)
            .expect("a word read");
        u32::from_le_bytes(b)
    }

    fn read_n(&self, offset: u64, n: usize) -> Vec<u8> {
        let mut b = alloc::vec![0u8; n];
        self.regs
            .read(offset, &mut b, MemAttrs::DEFAULT)
            .expect("a legal access");
        b
    }

    fn read_debug(&self, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        self.regs
            .read(offset, &mut b, MemAttrs::DEBUG)
            .expect("a debug read");
        u32::from_le_bytes(b)
    }

    fn run(&self, ticks: u64) {
        self.now.set(self.now.get() + ticks);
        self.spi.advance_to(self.now.get());
    }

    fn sr(&self) -> u32 {
        self.read(SR)
    }

    /// A master with a hardware select, eight-bit frames, `MBR` = 0.
    fn master(&self, tsize: u32) {
        self.write(CFG2, CFG2_MASTER | CFG2_SSOE);
        self.write(CR2, tsize);
        self.write(CR1, CR1_SPE);
    }
}

#[test]
fn reset_values_match_rm0433() {
    let h = harness(16);
    assert_eq!(h.read(CR1), 0);
    assert_eq!(h.read(CR2), 0);
    assert_eq!(h.read(CFG1), 0x0007_0007, "§50.11.3");
    assert_eq!(h.read(CFG2), 0);
    assert_eq!(h.read(IER), 0);
    assert_eq!(h.read(SR), 0x0000_1002, "§50.11.6: TXP and TXC");
    assert_eq!(h.read(CRCPOLY), 0x107, "§50.11.10");
    assert_eq!(h.read(TXCRC), 0);
    assert_eq!(h.read(UDRDR), 0);
    assert_eq!(h.read(I2SCFGR), 0);
}

#[test]
fn a_sized_full_duplex_transfer_ends_in_eot() {
    let (h, echo) = with_echo(8);
    h.master(3);
    assert_eq!(h.bus.selected(), None, "NSS waits for CSTART");
    h.write_bytes(TXDR, &[0x11]);
    h.write_bytes(TXDR, &[0x22]);
    h.write_bytes(TXDR, &[0x33]);
    assert_ne!(h.sr() & SR_TXTF, 0, "all TSIZE frames are in");
    h.write(CR1, CR1_SPE | CR1_CSTART);
    assert_eq!(h.bus.selected(), Some(ChipSelect(0)), "NSS active");
    assert_eq!(h.sr() & SR_EOT, 0);
    // Three frames of eight bits at /2: 16 ticks each.
    h.run(47);
    assert_eq!(h.sr() & SR_EOT, 0, "not quite");
    h.run(1);
    let sr = h.sr();
    assert_ne!(sr & SR_EOT, 0);
    assert_ne!(sr & SR_TXC, 0);
    assert_eq!(sr >> SR_CTSIZE_SHIFT, 0);
    assert_eq!(h.read(CR1) & CR1_CSTART, 0, "CSTART clears at EOT");
    assert_eq!(h.bus.selected(), None, "NSS released at EOT");
    assert_eq!(echo.seen(), [0x11, 0x22, 0x33]);
    assert_eq!(sr & SR_RXP, SR_RXP, "FTHLV = 0: one frame is a packet");
    assert_eq!((sr >> SR_RXPLVL_SHIFT) & 3, 3);
    assert_eq!(h.read_n(RXDR, 1), [0xff]);
    assert_eq!(h.read_n(RXDR, 1), [!0x11u8]);
    assert_eq!(h.read_n(RXDR, 1), [!0x22u8]);
    assert_eq!(h.sr() & SR_RXP, 0);
    assert_eq!(h.read_n(RXDR, 1), [0], "an empty FIFO reads zero");
}

#[test]
fn access_width_packs_frames() {
    let (h, echo) = with_echo(8);
    h.master(0);
    // One 32-bit write is four eight-bit frames, LSB first (§50.4.13).
    h.write(TXDR, 0x4433_2211);
    // A 16-bit write is two.
    h.write_bytes(TXDR, &[0x55, 0x66]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16 * 6);
    assert_eq!(echo.seen(), [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    let sr = h.sr();
    assert_ne!(sr & SR_RXWNE, 0, "six bytes waiting");
    assert_eq!(h.read(RXDR).to_le_bytes(), [0xff, !0x11, !0x22, !0x33]);
    assert_eq!(h.read_n(RXDR, 2), [!0x44, !0x55]);
    assert_eq!(h.sr() & SR_RXWNE, 0);

    // Sixteen-bit frames: a 32-bit access is two of them, low half first,
    // and an 8-bit access is narrower than a frame and moves nothing.
    let (h, echo) = with_echo(16);
    h.write(CFG1, CFG1_RESET & !CFG1_DSIZE_MASK | 15);
    h.master(0);
    h.write_bytes(TXDR, &[0x99]);
    h.write(TXDR, 0xbbbb_aaaa);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(64);
    assert_eq!(echo.seen(), [0xaaaa, 0xbbbb]);
    assert_eq!(h.read(RXDR), 0x5555_ffff);
}

#[test]
fn thirty_two_bit_frames() {
    let (h, echo) = with_echo(32);
    h.write(CFG1, CFG1_RESET & !CFG1_DSIZE_MASK | 31);
    h.master(1);
    h.write(TXDR, 0xdead_beef);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(64);
    assert_eq!(echo.seen(), [0xdead_beef]);
    assert_ne!(h.sr() & SR_EOT, 0);
    assert_eq!(h.read(RXDR), 0xffff_ffff);
}

#[test]
fn an_eight_byte_fifo_stops_at_sixteen_bits() {
    let h = harness(8);
    h.write(CFG1, 0x1f);
    assert_eq!(h.read(CFG1) & CFG1_DSIZE_MASK, 0x0f, "DSIZE[4] is reserved");
    h.write(CRCPOLY, 0x1234_5678);
    assert_eq!(h.read(CRCPOLY), 0x5678);
}

#[test]
fn an_endless_transfer_runs_until_suspended() {
    let (h, echo) = with_echo(8);
    // Simplex receiver, TSIZE = 0: it clocks for as long as CSTART stands.
    h.write(CFG2, CFG2_MASTER | CFG2_SSOE | (COMM_RX << CFG2_COMM_SHIFT));
    h.write(CR1, CR1_SPE);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16 * 4);
    assert_eq!(echo.seen().len(), 4);
    h.read_n(RXDR, 4);
    h.run(8);
    h.write(CR1, CR1_SPE | CR1_CSUSP);
    assert_eq!(
        h.read(CR1) & CR1_CSTART,
        CR1_CSTART,
        "the frame in flight ends first"
    );
    h.run(8);
    let sr = h.sr();
    assert_ne!(sr & SR_SUSP, 0);
    assert_eq!(sr & SR_EOT, 0, "endless: no EOT");
    assert_eq!(h.read(CR1) & CR1_CSTART, 0);
    let n = echo.seen().len();
    h.run(1000);
    assert_eq!(echo.seen().len(), n, "suspended");
}

#[test]
fn masrx_suspends_instead_of_overrunning() {
    let (h, echo) = with_echo(8);
    h.write(CFG2, CFG2_MASTER | CFG2_SSOE | (COMM_RX << CFG2_COMM_SHIFT));
    h.write(CR1, CR1_SPE | CR1_MASRX);
    h.write(CR1, CR1_SPE | CR1_MASRX | CR1_CSTART);
    h.run(16 * 40);
    let sr = h.sr();
    assert_ne!(sr & SR_SUSP, 0);
    assert_eq!(sr & SR_OVR, 0);
    assert_eq!(echo.seen().len(), 16, "stopped with the FIFO full");
    // Drain, clear SUSP, and it goes on.
    h.read(RXDR);
    h.write(IFCR, SR_SUSP);
    h.run(16 * 8);
    assert_eq!(echo.seen().len(), 20, "four more, then full again");
    assert_ne!(h.sr() & SR_SUSP, 0);
}

#[test]
fn a_full_rx_fifo_overruns() {
    let (h, echo) = with_echo(8);
    h.write(CFG2, CFG2_MASTER | CFG2_SSOE | (COMM_RX << CFG2_COMM_SHIFT));
    h.write(CR1, CR1_SPE);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16 * 20);
    assert_eq!(echo.seen().len(), 20);
    assert_ne!(h.sr() & SR_OVR, 0, "16 frames fit, the 17th overruns");
    h.write(IFCR, SR_OVR);
    assert_eq!(h.sr() & SR_OVR, 0);
    // SPE falling flushes the FIFOs.
    h.write(CR1, 0);
    h.write(CR1, CR1_SPE);
    assert_eq!(h.sr() & (SR_RXWNE | SR_RXP), 0);
}

#[test]
fn tser_extends_the_transfer() {
    let (h, echo) = with_echo(8);
    h.master(2);
    h.write(CR2, 7);
    assert_eq!(h.read(CR2), 2, "TSIZE is protected while enabled");
    h.write(CR2, 2 | (1 << 16));
    assert_eq!(h.read(CR2), 2 | (1 << 16), "TSER is not");
    h.write(TXDR, 0x0033_2211);
    assert_ne!(h.sr() & SR_TXTF, 0, "TSIZE + TSER frames");
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(32);
    let sr = h.sr();
    assert_ne!(sr & SR_TSERF, 0);
    assert_eq!(sr & SR_EOT, 0);
    assert_eq!(h.read(CR2), 1, "TSER moved into TSIZE");
    h.run(16);
    assert_ne!(h.sr() & SR_EOT, 0);
    assert_eq!(echo.seen(), [0x11, 0x22, 0x33]);
}

#[test]
fn config_writes_are_ignored_while_enabled() {
    let h = harness(16);
    h.write(CR1, CR1_SPE);
    h.write(CFG1, 0x0000_000f);
    assert_eq!(h.read(CFG1), CFG1_RESET, "write protected");
    h.write(CFG1, CFG1_RESET | CFG1_TXDMAEN);
    assert_eq!(
        h.read(CFG1),
        CFG1_RESET | CFG1_TXDMAEN,
        "but the DMA enables are not"
    );
    h.write(CFG2, CFG2_MASTER);
    assert_eq!(h.read(CFG2), 0);
    h.write(CRCPOLY, 0x7);
    assert_eq!(h.read(CRCPOLY), 0x107);
    h.write(CR1, 0);
    h.write(CR1, CR1_IOLOCK);
    h.write(CFG2, CFG2_MASTER);
    assert_eq!(h.read(CFG2), 0, "IOLOCK protects CFG2");
}

#[test]
fn a_master_with_its_select_active_takes_a_mode_fault() {
    let h = harness(16);
    // SSM with SSI = 0: the internal select is active.
    h.write(CFG2, CFG2_MASTER | CFG2_SSM);
    h.write(CR1, CR1_SPE);
    let sr = h.sr();
    assert_ne!(sr & SR_MODF, 0);
    assert_eq!(h.read(CR1) & CR1_SPE, 0);
    assert_eq!(h.read(CFG2) & CFG2_MASTER, 0, "demoted to slave");
    h.write(CR1, CR1_SPE | CR1_SSI);
    assert_eq!(h.read(CR1) & CR1_SPE, 0, "SPE is blocked while MODF stands");
    h.write(IFCR, SR_MODF);
    h.write(CFG2, CFG2_MASTER | CFG2_SSM);
    h.write(CR1, CR1_SPE | CR1_SSI);
    assert_eq!(h.read(CR1) & CR1_SPE, CR1_SPE);
}

#[test]
fn dma_requests_follow_the_packet_flags() {
    let (h, _echo) = with_echo(8);
    h.write(CFG1, CFG1_RESET | CFG1_RXDMAEN | CFG1_TXDMAEN);
    assert_eq!(
        h.spi.dma_requesting(),
        (false, false),
        "nothing while disabled"
    );
    h.master(2);
    assert_eq!(h.spi.dma_requesting(), (false, true), "room for a packet");
    h.write_bytes(TXDR, &[1]);
    h.write_bytes(TXDR, &[2]);
    assert_eq!(
        h.spi.dma_requesting(),
        (false, false),
        "TXTF ends the Tx requests"
    );
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16);
    assert_eq!(h.spi.dma_requesting(), (true, false), "a received packet");
    h.read_n(RXDR, 1);
    assert_eq!(h.spi.dma_requesting(), (false, false));
    h.run(16);
    assert_eq!(h.spi.dma_requesting(), (true, false));
}

#[test]
fn clearing_txtf_does_not_ask_for_a_frame_the_transfer_has_no_room_for() {
    // The HAL's close clears EOT and TXTF while SPE and TXDMAEN still stand.
    // Every frame of TSIZE has been taken, so the Tx request stays down: one
    // raised here was latched by the controller and spent before the next
    // transfer's SPE, on a TXDR that flushes it (#169).
    let (h, _echo) = with_echo(8);
    h.write(CFG1, CFG1_RESET | CFG1_RXDMAEN | CFG1_TXDMAEN);
    h.master(2);
    h.write_bytes(TXDR, &[1]);
    h.write_bytes(TXDR, &[2]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(64);
    assert_ne!(h.sr() & SR_EOT, 0);
    h.read_n(RXDR, 2);
    h.write(IFCR, SR_EOT | SR_TXTF);
    assert_eq!(h.spi.dma_requesting(), (false, false));
    // A new session after re-enabling asks again.
    h.write(CR1, 0);
    h.write(CR1, CR1_SPE);
    assert_eq!(h.spi.dma_requesting(), (false, true));
}

#[test]
fn the_interrupt_follows_ier() {
    let (h, _echo) = with_echo(8);
    h.master(1);
    h.write(IER, 1 << 3);
    assert!(!h.spi.irq_asserted());
    h.write_bytes(TXDR, &[5]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16);
    assert!(h.spi.irq_asserted(), "EOTIE and EOT");
    h.write(IFCR, SR_EOT);
    assert!(!h.spi.irq_asserted());
}

#[test]
fn txtf_clears_the_txp_and_dxp_enables() {
    let h = harness(16);
    h.master(1);
    h.write(IER, IER_TXPIE | IER_DXPIE | 1);
    h.write_bytes(TXDR, &[5]);
    assert_eq!(h.read(IER), 1);
}

#[test]
fn a_debug_read_of_rxdr_pops_nothing() {
    let (h, _echo) = with_echo(8);
    h.master(1);
    h.write_bytes(TXDR, &[0x42]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16);
    assert_eq!(h.read_debug(RXDR) & 0xff, 0xff);
    assert_eq!(h.read_debug(RXDR) & 0xff, 0xff);
    assert_ne!(h.sr() & SR_RXP, 0, "still there");
    assert_eq!(h.read_n(RXDR, 1), [0xff]);
    assert_eq!(h.sr() & SR_RXP, 0);
}

#[test]
fn midi_spaces_frames() {
    let (h, echo) = with_echo(8);
    h.write(CFG2, CFG2_MASTER | CFG2_SSOE | (2 << CFG2_MIDI_SHIFT));
    h.write(CR2, 2);
    h.write(CR1, CR1_SPE);
    h.write_bytes(TXDR, &[1, 2]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(16 + 16);
    assert_eq!(echo.seen().len(), 1, "two idle periods before the second");
    h.run(4);
    assert_eq!(echo.seen().len(), 2);
}

#[test]
fn a_gated_block_reads_zero() {
    let h = harness(16);
    let pin = Device::sink(&h.spi, gate::ENABLE_PIN, &[WireId::new(1)]).expect("enable");
    assert_eq!(h.read(SR), 0);
    pin.sink.set_level(WireId::new(1), 0, Level::High);
    assert_eq!(h.read(SR), 0x1002);
}

#[test]
fn a_wired_frame_reaches_the_pins() {
    let ids = WireIdAllocator::new();
    let spi = Stm32SpiH7::with_bus(Link::Wired, None, ChipSelect(0), 16);
    let regs = match spi.region("regs").expect("the block").kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!("MMIO"),
    };
    let id = ids.alloc();
    let mosi = Arc::new(Wire::builder().source(id).build());
    spi.connect(pin::MOSI, WireSource::new(Arc::clone(&mosi), id))
        .expect("mosi");
    let w = |o: u64, v: u32| regs.write(o, &v.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
    w(CFG2, CFG2_MASTER | CFG2_SSOE);
    w(CR2, 1);
    w(CR1, CR1_SPE);
    regs.write(TXDR, &[0x80], MemAttrs::DEFAULT).unwrap();
    w(CR1, CR1_SPE | CR1_CSTART);
    assert_eq!(
        mosi.level_of(id),
        Some(Level::High),
        "MSB first, presented before the first edge"
    );
    spi.advance_to(16);
    let mut b = [0u8; 4];
    regs.read(SR, &mut b, MemAttrs::DEFAULT).unwrap();
    assert_ne!(u32::from_le_bytes(b) & SR_EOT, 0);
    regs.read(RXDR, &mut b[..1], MemAttrs::DEFAULT).unwrap();
    assert_eq!(b[0], 0xff, "MISO idles high");
}

/// With nothing on its nets nothing can watch an edge, so a wired frame is
/// delivered whole (module docs, *Frame-level delivery on a wired link*);
/// with no `IER` or DMA enable either, its end is no event at all, only
/// where `SR` next reads differently (*A frame nobody hears is no event*).
/// An interrupt enable makes the end the one event, and a block kept to one
/// event per edge has its first edge a tick in.
#[test]
fn a_wired_frame_nothing_watches_is_one_event() {
    for ier in [0, IER_EOTIE] {
        let spi = Stm32SpiH7::with_bus(Link::Wired, None, ChipSelect(0), 16);
        assert!(spi.frame_level(), "nothing on the nets");
        let regs = match spi.region("regs").expect("the block").kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            _ => unreachable!("MMIO"),
        };
        let w = |o: u64, v: u32| regs.write(o, &v.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        let sr = || {
            let mut b = [0u8; 4];
            regs.read(SR, &mut b, MemAttrs::DEFAULT).unwrap();
            u32::from_le_bytes(b)
        };
        w(CFG2, CFG2_MASTER | CFG2_SSOE);
        w(IER, ier);
        w(CR2, 1);
        w(CR1, CR1_SPE);
        regs.write(TXDR, &[0x5a], MemAttrs::DEFAULT).unwrap();
        w(CR1, CR1_SPE | CR1_CSTART);
        // Eight bits at /2: sixteen edges a tick apart, the last at 16.
        assert_eq!(Device::next_read_change_tick(&spi), Some(16));
        let event = Device::next_event_tick(&spi);
        assert_eq!(event, (ier != 0).then_some(16), "IER {ier:#x}");
        spi.deliver_per_edge(true);
        assert!(!spi.frame_level());
        assert_eq!(Device::next_event_tick(&spi), Some(1), "the first edge");
        spi.deliver_per_edge(false);
        spi.advance_to(15);
        assert_eq!(sr() & SR_EOT, 0, "IER {ier:#x}: a tick to go");
        spi.advance_to(16);
        assert_ne!(sr() & SR_EOT, 0, "IER {ier:#x}: done at the end");
    }
}

fn snapshot(spi: &Stm32SpiH7) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("spi", CLASS.name).expect("a fresh shape");
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("spi", CLASS.name, CLASS.version)
            .expect("one chunk");
        spi.save(&mut chunk).expect("it saves");
    }
    w.to_vec().expect("a snapshot")
}

fn restore(spi: &Stm32SpiH7, bytes: &[u8]) {
    let reader = StateReader::new(bytes).expect("a snapshot");
    let chunk = reader
        .load("spi", CLASS.name, CLASS.version, &Migrations::new())
        .expect("the chunk");
    spi.load(&mut chunk.reader()).expect("it loads");
}

#[test]
fn a_snapshot_mid_transfer_round_trips() {
    let (h, _echo) = with_echo(8);
    h.master(4);
    h.write(TXDR, 0x4433_2211);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(24);
    let first = snapshot(&h.spi);

    let (other, echo2) = with_echo(8);
    restore(&other.spi, &first);
    assert_eq!(snapshot(&other.spi), first, "identical state");
    assert_eq!(
        other.bus.selected(),
        Some(ChipSelect(0)),
        "the select is restored"
    );
    assert_eq!(other.read_debug(SR), h.read_debug(SR));
    // And it finishes the transfer from where it stood.
    other.now.set(24);
    other.run(40);
    assert_ne!(other.sr() & SR_EOT, 0);
    assert_eq!(echo2.seen(), [0x22, 0x33, 0x44]);
}

#[test]
fn properties_are_checked() {
    let ok = Props::new().with("link", Value::from("wired"));
    assert_eq!(Stm32SpiH7::new(&ok).expect("wired").fifo(), 16);
    let eight = Props::new()
        .with("link", Value::from("wired"))
        .with("fifo", Value::from(8u64));
    assert_eq!(Stm32SpiH7::new(&eight).expect("SPI4").fifo(), 8);
    let bad = Props::new()
        .with("link", Value::from("wired"))
        .with("fifo", Value::from(4u64));
    assert!(Stm32SpiH7::new(&bad).is_err());
    let no_bus = Props::new().with("link", Value::from("transactional"));
    assert!(Stm32SpiH7::new(&no_bus).is_err());
}

#[cfg(feature = "dev-flash-spinor")]
#[test]
fn the_jedec_id_of_a_spinor_comes_back() {
    use crate::dev::flash::SpiNor;

    let h = harness(16);
    let part = SpiNor::new(&Props::new().with("size", Value::Size(1024 * 1024))).expect("a part");
    h.bus
        .attach(ChipSelect(0), part.slave())
        .expect("cs0 is free");
    h.master(4);
    // `9Fh` and three clocking bytes, as one packed word.
    h.write(TXDR, 0x0000_009f);
    assert_ne!(h.sr() & SR_TXTF, 0);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(64);
    let sr = h.sr();
    assert_ne!(sr & SR_EOT, 0);
    assert_ne!(sr & SR_RXWNE, 0);
    assert_eq!(
        h.bus.selected(),
        None,
        "EOT raised the select, ending the command"
    );
    // `EFh 40h 14h`: a Winbond W25Q of 1 MiB.
    assert_eq!(h.read(RXDR).to_le_bytes(), [0xff, 0xef, 0x40, 0x14]);
}

// ---------------------------------------------------------------------------
// The STM32U5's SPI (`variant = "u5"`, RM0456 Rev 7 §68)
// ---------------------------------------------------------------------------

/// A U5 SPI1/SPI2 (`fifo` 16) or SPI3 (`fifo` 8) with an [`Echo`] of `bits`.
fn u5_with_echo(fifo: u8, bits: u8) -> (Harness, Arc<Echo>) {
    let bus = Arc::new(SpiBus::new());
    let spi = Stm32SpiH7::with_variant(
        Link::Transactional,
        Some(Arc::clone(&bus)),
        ChipSelect(0),
        fifo,
        Variant::U5,
    );
    let regs = match spi.region("regs").expect("the block").kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!("MMIO"),
    };
    let echo = Echo::new(bits);
    bus.attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
        .expect("cs0 is free");
    let h = Harness {
        spi,
        regs,
        bus,
        now: core::cell::Cell::new(0),
    };
    (h, echo)
}

#[test]
fn a_u5_spi_has_no_tser_and_ends_at_tsize() {
    let (h, echo) = u5_with_echo(16, 8);
    assert_eq!(h.read(CFG1), 0x0007_0007, "RM0456 §68.8.3");
    assert_eq!(h.read(SR), 0x0000_1002, "§68.8.6");
    h.write(CR2, 2 | (1 << 16));
    assert_eq!(h.read(CR2), 2, "§68.8.2: TSIZE[15:0] alone");
    h.write(CFG2, CFG2_MASTER | CFG2_SSOE);
    h.write(CR1, CR1_SPE);
    h.write(CR2, 7);
    assert_eq!(h.read(CR2), 2, "and only while SPE is clear");
    h.write(IER, 0xffff_ffff);
    assert_eq!(h.read(IER), 0x3ff, "no TSERFIE");
    h.write(TXDR, 0x0033_2211);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(32);
    let sr = h.sr();
    assert_ne!(sr & SR_EOT, 0, "two frames, then EOT");
    assert_eq!(sr & SR_TSERF, 0);
    assert_eq!(echo.seen(), [0x11, 0x22], "the third byte was never taken");
}

#[test]
fn bpass_makes_a_bit_one_kernel_clock() {
    let (h, echo) = u5_with_echo(16, 8);
    // The Safe 3's OLED setting is MBR = 3 (/16): 128 ticks a byte.
    h.write(CFG1, 0x3000_0007);
    h.master(1);
    h.write_bytes(TXDR, &[0x5a]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(127);
    assert_eq!(h.sr() & SR_EOT, 0);
    h.run(1);
    assert_ne!(h.sr() & SR_EOT, 0, "8 bits at /16");
    // BPASS: the prescaler is bypassed, a bit is one tick.
    h.write(CR1, 0);
    h.write(CFG1, 0xb000_0007);
    assert_eq!(h.read(CFG1), 0xb000_0007);
    h.write(IFCR, SR_EOT | SR_TXTF);
    h.write(CR1, CR1_SPE);
    h.write_bytes(TXDR, &[0xa5]);
    h.write(CR1, CR1_SPE | CR1_CSTART);
    h.run(7);
    assert_eq!(h.sr() & SR_EOT, 0);
    h.run(1);
    assert_ne!(h.sr() & SR_EOT, 0, "8 bits, 8 ticks");
    assert_eq!(echo.seen(), [0x5a, 0xa5]);
}

#[test]
fn a_u5_spi_has_autocr_rdio_and_no_i2scfgr() {
    let (h, _echo) = u5_with_echo(16, 8);
    h.write(AUTOCR, 0xffff_ffff);
    assert_eq!(h.read(AUTOCR), 0x003f_0000, "§68.8.8");
    h.write(I2SCFGR, 0xffff_ffff);
    assert_eq!(h.read(I2SCFGR), 0, "no I2S on a U5");
    h.write(CFG2, 0xffff_ffff);
    assert_eq!(h.read(CFG2), 0xf7fe_e0ff, "RDIOM and RDIOP store");
    h.write(CR1, CR1_SPE);
    h.write(AUTOCR, 0);
    assert_eq!(
        h.read(AUTOCR),
        0x001f_0000,
        "TRIGSEL/TRIGPOL are SPE-protected, TRIGEN is not"
    );
    // The H7 has neither AUTOCR nor RDIOM/RDIOP.
    let h7 = harness(16);
    h7.write(AUTOCR, 0xffff_ffff);
    assert_eq!(h7.read(AUTOCR), 0);
    h7.write(CFG2, 0xffff_ffff);
    assert_eq!(h7.read(CFG2), CFG2_MASK);
}

#[test]
fn the_limited_spi3_keeps_its_fixed_bits_and_has_no_ctsize() {
    let (h, _echo) = u5_with_echo(8, 8);
    h.write(CFG1, 0x0000_01e0);
    assert_eq!(
        h.read(CFG1),
        0x0007_0067,
        "DSIZE[2:0] and CRCSIZE[2:0] fixed to 1, FTHLV[3:2] reserved"
    );
    h.write(CFG1, 0x0000_000f);
    assert_eq!(
        h.read(CFG1) & CFG1_DSIZE_MASK,
        0x0f,
        "sixteen bits is the other size"
    );
    h.write(CR2, 0xffff);
    assert_eq!(h.read(CR2), 0x3ff, "TSIZE to 1023");
    h.write(CFG2, CFG2_MASTER | CFG2_SSOE);
    h.write(CR1, CR1_SPE);
    assert_eq!(h.sr() >> SR_CTSIZE_SHIFT, 0, "no CTSIZE on SPI3");
}

#[test]
fn a_u5_snapshot_carries_autocr() {
    let (h, _echo) = u5_with_echo(16, 8);
    h.write(AUTOCR, 0x0025_0000);
    h.write(CFG1, 0xb000_0007);
    let bytes = snapshot(&h.spi);
    let (other, _) = u5_with_echo(16, 8);
    restore(&other.spi, &bytes);
    assert_eq!(snapshot(&other.spi), bytes, "identical state");
    assert_eq!(other.read(AUTOCR), 0x0025_0000);
    assert_eq!(other.read(CFG1), 0xb000_0007);
}
