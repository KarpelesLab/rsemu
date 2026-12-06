use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU64;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use crate::dev::net::link::NetPort;

/// A wire sink that remembers the last level it was driven to.
#[derive(Debug, Default)]
struct Probe {
    level: AtomicU64,
    edges: AtomicU64,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let now = u64::from(level.is_high());
        if self.level.swap(now, Ordering::Relaxed) != now {
            self.edges.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// A card, its wire, and the far side of it.
struct Board {
    card: Ne2000,
    port: Arc<NetPort>,
    irq: Arc<Probe>,
}

/// The station address every test programs into `PAR0`-`PAR5`.
const STATION: [u8; 6] = [0x52, 0x54, 0x00, 0x12, 0x34, 0x56];

/// The ring, as a driver lays it out: the transmit buffer occupies pages
/// 0x40-0x45 (six pages, enough for one maximum frame) and the receive ring
/// is everything above it.
const TPSR: u8 = 0x40;
const PSTART: u8 = 0x46;
const PSTOP: u8 = 0x80;

fn board() -> Board {
    board_on(Arc::new(NetPort::new()))
}

fn board_on(port: Arc<NetPort>) -> Board {
    let card = Ne2000::with_link(
        Arc::clone(&port) as Arc<dyn NetLink>,
        "test".to_string(),
        MacAddr::new(STATION),
    );
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let irq = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&irq) as Arc<dyn WireSink>, 0)
        .build_shared();
    card.connect("irq", WireSource::new(wire, id))
        .expect("an NE2000 drives irq");
    Board { card, port, irq }
}

impl Board {
    fn inb(&self, offset: u64) -> u8 {
        let mut byte = [0u8; 1];
        self.card
            .regs
            .read(offset, &mut byte, MemAttrs::DEFAULT)
            .expect("a byte read is legal");
        byte[0]
    }

    fn peek(&self, offset: u64) -> u8 {
        let mut byte = [0u8; 1];
        self.card
            .regs
            .read(offset, &mut byte, MemAttrs::DEBUG)
            .expect("a debug byte read is legal");
        byte[0]
    }

    fn outb(&self, offset: u64, value: u8) {
        self.card
            .regs
            .write(offset, &[value], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
    }

    fn irq_high(&self) -> bool {
        self.irq.level.load(Ordering::Relaxed) == 1
    }

    // -- what a real NE2000 driver does, in the data sheet's order ------

    /// Read the 32-byte address PROM, which is how a driver learns the
    /// card's address and identifies it as an NE2000.
    fn read_prom(&self) -> [u8; PROM_LEN] {
        self.outb(0x00, 0x21); // stop, page 0, abort DMA
        self.outb(0x0e, 0x48); // DCR: byte transfers, normal operation
        self.outb(0x0a, PROM_LEN as u8); // RBCR0
        self.outb(0x0b, 0x00); // RBCR1
        self.outb(0x08, 0x00); // RSAR0
        self.outb(0x09, 0x00); // RSAR1
        self.outb(0x00, 0x0a); // remote read, start
        let mut prom = [0u8; PROM_LEN];
        for byte in &mut prom {
            *byte = self.inb(0x10);
        }
        prom
    }

    /// *DP8390D*, "Initialization Procedures", in order.
    fn init(&self, imr: u8, rcr: u8) {
        self.outb(0x00, 0x21); // 1. STP, page 0, abort remote DMA
        self.outb(0x0e, 0x48); // 2. DCR: byte-wide, normal (LS=1)
        self.outb(0x0a, 0x00); // 3. clear the remote byte count
        self.outb(0x0b, 0x00);
        self.outb(0x0c, 0x20); // 4. RCR: monitor mode while we set up
        self.outb(0x0d, 0x02); // 5. TCR: internal loopback while we set up
        self.outb(0x04, TPSR); // 6. the transmit page
        self.outb(0x01, PSTART); // 7. the ring
        self.outb(0x02, PSTOP);
        self.outb(0x03, PSTART); // BNRY: the ring is empty
        self.outb(0x07, 0xff); // 8. clear every interrupt
        self.outb(0x0f, imr); // 9. and enable the ones we want
        self.outb(0x00, 0x61); // 10. page 1, still stopped
        for (i, byte) in STATION.iter().enumerate() {
            self.outb(1 + i as u64, *byte);
        }
        for i in 0..8 {
            self.outb(8 + i, 0x00); // no multicast
        }
        self.outb(0x07, PSTART); // CURR: an empty ring is CURR == BNRY
        self.outb(0x00, 0x22); // 11. page 0, START
        self.outb(0x0d, 0x00); // 12. out of loopback
        self.outb(0x0c, rcr); // 13. and take packets
    }

    /// Move `bytes` into card memory at `addr` with a remote DMA write, as
    /// a driver does before every transmission.
    fn dma_write(&self, addr: u16, bytes: &[u8]) {
        self.outb(0x0a, bytes.len() as u8);
        self.outb(0x0b, (bytes.len() >> 8) as u8);
        self.outb(0x08, addr as u8);
        self.outb(0x09, (addr >> 8) as u8);
        self.outb(0x00, 0x12); // remote write, start
        for byte in bytes {
            self.outb(0x10, *byte);
        }
        assert_eq!(
            self.inb(0x07) & ISR_RDC,
            ISR_RDC,
            "the DMA said it had finished"
        );
        self.outb(0x07, ISR_RDC);
    }

    /// Pull `len` bytes out of card memory at `addr` with a remote DMA
    /// read, as a driver does for every received packet.
    fn dma_read(&self, addr: u16, len: u16) -> Vec<u8> {
        self.outb(0x0a, len as u8);
        self.outb(0x0b, (len >> 8) as u8);
        self.outb(0x08, addr as u8);
        self.outb(0x09, (addr >> 8) as u8);
        self.outb(0x00, 0x0a); // remote read, start
        let out = (0..len).map(|_| self.inb(0x10)).collect::<Vec<_>>();
        self.outb(0x07, ISR_RDC);
        out
    }

    /// Transmit `frame`, exactly as a driver does: DMA it into the transmit
    /// page, set the byte count, and pull `TXP`.
    fn transmit(&self, frame: &[u8]) {
        self.dma_write(u16::from(TPSR) << 8, frame);
        self.outb(0x04, TPSR);
        self.outb(0x05, frame.len() as u8);
        self.outb(0x06, (frame.len() >> 8) as u8);
        self.outb(0x00, 0x26); // TXP, START, abort remote DMA
    }

    /// The boundary pointer, and the page the NIC is writing to.
    fn ring(&self) -> (u8, u8) {
        let bnry = self.inb(0x03);
        self.outb(0x00, 0x62); // page 1, started
        let curr = self.inb(0x07);
        self.outb(0x00, 0x22); // back to page 0
        (bnry, curr)
    }

    /// Take one packet out of the ring the way a driver's interrupt handler
    /// does, and move `BNRY` on to the next one.
    ///
    /// `BNRY` here names the first page the *host* has not read, so an
    /// empty ring is `CURR == BNRY` — the data sheet's own statement of it,
    /// and what makes the Send Packet command's "start at the boundary
    /// pointer" mean what it says.
    fn receive(&self) -> Option<Vec<u8>> {
        let (bnry, curr) = self.ring();
        if bnry == curr {
            return None;
        }
        let base = u16::from(bnry) << 8;
        let header = self.dma_read(base, 4);
        let next = header[1];
        let count = u16::from(header[2]) | (u16::from(header[3]) << 8);
        assert_eq!(header[0] & RSR_PRX, RSR_PRX, "the packet is marked intact");
        let frame = self.dma_read(base.wrapping_add(4), count - 4);
        self.outb(0x03, next);
        Some(frame)
    }
}

/// A frame of `len` bytes from `src` to `dst`, filled with a recognisable
/// pattern. 60 is the shortest 802.3 allows without an FCS.
fn frame(dst: [u8; 6], src: [u8; 6], len: usize) -> Vec<u8> {
    let mut f = Vec::with_capacity(len);
    f.extend_from_slice(&dst);
    f.extend_from_slice(&src);
    f.extend_from_slice(&[0x08, 0x00]);
    for i in f.len()..len {
        f.push((i * 7 + 1) as u8);
    }
    f
}

#[test]
fn the_prom_carries_the_station_address_doubled_and_the_card_signature() {
    let b = board();
    let prom = b.read_prom();
    for (i, byte) in STATION.iter().enumerate() {
        assert_eq!(prom[i * 2], *byte);
        assert_eq!(prom[i * 2 + 1], *byte, "each value appears twice");
    }
    assert_eq!(
        (prom[28], prom[29]),
        (PROM_SIGNATURE, PROM_SIGNATURE),
        "an NE2000 says `WW`, which is how a driver tells it from an NE1000"
    );
}

#[test]
fn a_frame_the_driver_transmits_reaches_the_link_byte_for_byte() {
    // Half of the end-to-end proof: the guest builds a frame in card
    // memory through the remote DMA port, pulls TXP, and the exact bytes
    // come out of the backend.
    let b = board();
    b.init(ISR_PTX | ISR_PRX, RCR_AB);
    let sent = frame([0x02, 0, 0, 0, 0, 0x99], STATION, 60);
    b.transmit(&sent);

    assert_eq!(b.port.take().as_deref(), Some(&sent[..]), "byte for byte");
    assert_eq!(b.inb(0x04) & TSR_PTX, TSR_PTX, "TSR says it went");
    assert_eq!(b.inb(0x07) & ISR_PTX, ISR_PTX, "and ISR raised PTX");
    assert_eq!(b.inb(0x00) & CR_TXP, 0, "TXP cleared when it finished");
    assert!(b.irq_high(), "the interrupt is asserted through the wire");
    b.outb(0x07, ISR_PTX);
    assert!(!b.irq_high(), "and acknowledging it lets the pin go");
}

#[test]
fn a_frame_the_link_delivers_is_read_out_through_the_ring_with_an_interrupt() {
    // The other half: a frame injected at the backend crosses the ring and
    // comes back out of the guest's receive path, with the pin asserted.
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    let arriving = frame(STATION, [0x02, 0, 0, 0, 0, 0x01], 74);
    assert!(b.port.deliver_at(1_000, &arriving));

    assert!(!b.irq_high(), "nothing has arrived yet");
    b.card.advance_to(1_000);
    assert!(b.irq_high(), "the arrival raised the pin");
    assert_eq!(b.inb(0x07) & ISR_PRX, ISR_PRX);

    assert_eq!(b.receive().as_deref(), Some(&arriving[..]), "byte for byte");
    b.outb(0x07, ISR_PRX);
    assert!(!b.irq_high(), "acknowledged");
    assert_eq!(b.receive(), None, "and the ring is empty again");
}

#[test]
fn a_frame_becomes_visible_at_its_tick_and_not_one_tick_earlier() {
    // The determinism claim, stated as a test: *when* the guest sees a
    // frame is a virtual time, and it is the one the input named.
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    b.port
        .deliver_at(5_000, &frame(STATION, [2, 0, 0, 0, 0, 1], 60));
    assert_eq!(
        b.card.next_event_tick(),
        Some(5_000),
        "and the scheduler is told to stop there"
    );

    b.card.advance_to(4_999);
    assert!(!b.irq_high(), "not yet");
    assert_eq!(b.ring().0, b.ring().1, "the ring is still empty");
    b.card.advance_to(5_000);
    assert!(b.irq_high(), "now");
    assert!(b.receive().is_some());
    assert_eq!(b.card.next_event_tick(), None, "and nothing else is queued");
}

#[test]
fn a_loopback_link_carries_the_drivers_own_frame_back_to_it() {
    // The deterministic backend that needs no second machine: what the
    // driver transmits arrives at its own receiver, one wire delay later.
    let b = board_on(Arc::new(NetPort::loopback(400)));
    b.init(ISR_PRX | ISR_PTX, RCR_AB);
    let sent = frame(STATION, STATION, 64);
    b.transmit(&sent);
    assert_eq!(b.card.next_event_tick(), Some(400));
    b.card.advance_to(399);
    assert_eq!(b.receive(), None);
    b.card.advance_to(400);
    assert_eq!(b.receive().as_deref(), Some(&sent[..]));
}

#[test]
fn the_address_filter_is_the_data_sheets() {
    let b = board();
    // Unicast for us, unicast for somebody else, and broadcast.
    b.init(ISR_PRX, RCR_AB);
    let mine = frame(STATION, [2, 0, 0, 0, 0, 1], 60);
    let theirs = frame([0x02, 0, 0, 0, 0, 0x77], [2, 0, 0, 0, 0, 1], 60);
    let bcast = frame([0xff; 6], [2, 0, 0, 0, 0, 1], 60);
    for f in [&mine, &theirs, &bcast] {
        b.port.deliver(f);
    }
    b.card.advance_to(10);
    assert_eq!(b.receive().as_deref(), Some(&mine[..]));
    assert_eq!(
        b.receive().as_deref(),
        Some(&bcast[..]),
        "the one for somebody else was dropped, the broadcast was not"
    );
    assert_eq!(b.receive(), None);

    // With AB clear the broadcast goes too; with PRO set everything stays.
    let b = board();
    b.init(ISR_PRX, 0);
    b.port.deliver(&bcast);
    b.card.advance_to(10);
    assert_eq!(b.receive(), None, "RCR.AB is clear");

    let b = board();
    b.init(ISR_PRX, RCR_PRO);
    b.port.deliver(&theirs);
    b.card.advance_to(10);
    assert_eq!(
        b.receive().as_deref(),
        Some(&theirs[..]),
        "promiscuous takes a frame addressed to anyone"
    );
}

#[test]
fn a_multicast_frame_needs_its_bit_in_the_hash_table() {
    let b = board();
    b.init(ISR_PRX, RCR_AM);
    let group = MacAddr::parse("01:00:5e:00:00:01").unwrap();
    let f = frame(group.octets(), [2, 0, 0, 0, 0, 1], 60);
    b.port.deliver(&f);
    b.card.advance_to(10);
    assert_eq!(b.receive(), None, "the table is empty, so nothing passes");

    // Set exactly the one bit this address hashes to.
    let bucket = group.multicast_hash();
    b.outb(0x00, 0x62); // page 1
    b.outb(8 + u64::from(bucket >> 3), 1 << (bucket & 7));
    b.outb(0x00, 0x22); // page 0
    b.port.deliver(&f);
    b.card.advance_to(20);
    assert_eq!(b.receive().as_deref(), Some(&f[..]));
}

#[test]
fn a_runt_is_refused_unless_the_driver_asked_for_runts() {
    let b = board();
    b.init(ISR_PRX | ISR_RXE, RCR_AB);
    let runt = frame(STATION, [2, 0, 0, 0, 0, 1], 20);
    b.port.deliver(&runt);
    b.card.advance_to(10);
    assert_eq!(b.receive(), None);
    assert_eq!(b.inb(0x07) & ISR_RXE, ISR_RXE, "and it is reported");

    let b = board();
    b.init(ISR_PRX, RCR_AB | RCR_AR);
    b.port.deliver(&runt);
    b.card.advance_to(10);
    assert_eq!(b.receive().as_deref(), Some(&runt[..]));
}

#[test]
fn a_packet_that_straddles_the_end_of_the_ring_comes_out_whole() {
    // The wrap is the one thing about a DP8390's ring that a driver cannot
    // paper over, and a remote DMA read has to wrap with it.
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    // Park CURR two pages below PSTOP so the next packet runs off the end.
    b.outb(0x00, 0x62);
    b.outb(0x07, PSTOP - 2);
    b.outb(0x00, 0x22);
    b.outb(0x03, PSTOP - 2); // BNRY with it: the ring is empty

    let big = frame(STATION, [2, 0, 0, 0, 0, 1], 700);
    b.port.deliver(&big);
    b.card.advance_to(10);
    let (_, curr) = b.ring();
    assert!(
        curr < PSTOP - 2,
        "the packet wrapped: CURR came back round to {curr:#x}"
    );
    assert_eq!(b.receive().as_deref(), Some(&big[..]));
}

#[test]
fn a_ring_with_no_room_overflows_and_stops_the_receiver() {
    let b = board();
    b.init(ISR_PRX | ISR_OVW, RCR_AB);
    // The ring is 58 pages; a 1024-byte packet takes five including its
    // header, so a dozen of them cannot fit.
    let big = frame(STATION, [2, 0, 0, 0, 0, 1], 1024);
    for i in 0..20 {
        b.port.deliver_at(i, &big);
    }
    b.card.advance_to(100);
    assert_eq!(b.inb(0x07) & ISR_OVW, ISR_OVW, "the overflow is reported");
    assert!(b.irq_high());
    assert_eq!(
        b.card.next_event_tick(),
        None,
        "and the receiver stops asking to be woken for frames it cannot take"
    );

    // *DP8390D*, "Buffer Ring Overflow": the recovery starts with STP, and
    // it is what puts the receiver back.
    b.outb(0x00, 0x21);
    b.outb(0x0a, 0x00);
    b.outb(0x0b, 0x00);
    b.outb(0x0d, 0x02); // loopback while we drain
    b.outb(0x00, 0x22);
    while b.receive().is_some() {}
    b.outb(0x07, ISR_OVW);
    b.outb(0x0d, 0x00); // out of loopback
    assert!(
        b.card.next_event_tick().is_some(),
        "and the receiver is asking again"
    );
}

#[test]
fn transmitting_with_no_carrier_reports_a_lost_carrier() {
    let b = board();
    b.init(ISR_PTX | ISR_TXE, RCR_AB);
    b.port.set_link(false);
    let f = frame([0xff; 6], STATION, 60);
    b.transmit(&f);
    assert_eq!(b.port.pending_output(), 0, "nothing went out");
    assert_eq!(b.inb(0x04) & (TSR_CRS | TSR_ABT), TSR_CRS | TSR_ABT);
    assert_eq!(b.inb(0x07) & ISR_TXE, ISR_TXE);
}

#[test]
fn the_send_packet_command_reads_a_packet_and_moves_the_boundary() {
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    let f = frame(STATION, [2, 0, 0, 0, 0, 1], 60);
    b.port.deliver(&f);
    b.card.advance_to(10);

    // *DP8390D*, "Remote DMA": Send Packet starts at BNRY and takes its
    // length from the packet's own header, so the driver programs neither.
    let bnry = b.inb(0x03);
    b.outb(0x00, 0x1a); // RD = 011, start
    let header_and_frame = (0..f.len() + 4).map(|_| b.inb(0x10)).collect::<Vec<_>>();
    assert_eq!(&header_and_frame[4..], &f[..]);
    assert_eq!(b.inb(0x07) & ISR_RDC, ISR_RDC);
    assert_ne!(b.inb(0x03), bnry, "and the boundary moved on by itself");
}

#[test]
fn a_debug_access_pops_nothing_and_moves_nothing() {
    // The rule this test exists for: a debugger read must not advance a
    // ring pointer, drain a DMA, clear a tally counter or reset the card.
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    let f = frame(STATION, [2, 0, 0, 0, 0, 1], 60);
    b.port.deliver(&f);
    b.card.advance_to(10);

    // Arm a remote DMA read of the packet header.
    b.outb(0x0a, 4);
    b.outb(0x0b, 0);
    let base = u16::from(b.inb(0x03)) << 8;
    b.outb(0x08, base as u8);
    b.outb(0x09, (base >> 8) as u8);
    b.outb(0x00, 0x0a);

    let crda = (b.peek(0x08), b.peek(0x09));
    let first = b.peek(0x10);
    assert_eq!(b.peek(0x10), first, "a debug read of the data port repeats");
    assert_eq!((b.peek(0x08), b.peek(0x09)), crda, "CRDA did not move");
    assert_eq!(b.inb(0x10), first, "and a real read still gets that byte");

    // The tally counters are cleared by a *guest* read, not a debug one.
    let b2 = board();
    b2.init(ISR_PRX, RCR_AB | RCR_MON);
    b2.port.deliver(&f);
    b2.card.advance_to(10);
    assert_eq!(b2.peek(0x0d), 1, "monitor mode counted it");
    assert_eq!(b2.peek(0x0d), 1, "and a debug read left it there");
    assert_eq!(b2.inb(0x0d), 1);
    assert_eq!(b2.inb(0x0d), 0, "a guest read cleared it");

    // The reset strap is a side effect too.
    let b3 = board();
    b3.init(ISR_PRX, RCR_AB);
    assert_eq!(b3.peek(0x1f), 0xff);
    assert_eq!(
        b3.inb(0x00) & CR_STP,
        0,
        "a debug read of the strap left the card running"
    );
    b3.outb(0x00, 0x62);
    assert_eq!(b3.inb(0x01), STATION[0], "the address is still programmed");
}

#[test]
fn a_debug_write_is_refused_outright() {
    let b = board();
    for offset in [0x00, 0x07, 0x10, 0x1f] {
        assert!(
            b.card.regs.write(offset, &[0x00], MemAttrs::DEBUG).is_err(),
            "a debug write to {offset:#x} must not be accepted"
        );
    }
}

#[test]
fn the_reset_strap_puts_the_chip_back_where_it_started() {
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    assert_eq!(b.inb(0x00) & CR_STP, 0, "started");
    b.outb(0x1f, 0x00);
    assert_eq!(b.inb(0x00), CR_STP | (4 << 3), "CR is 0x21 again");
    assert_eq!(b.inb(0x07) & ISR_RST, ISR_RST, "and ISR.RST is set");
    assert!(!b.irq_high());
}

#[test]
fn word_transfers_move_two_bytes_when_dcr_says_so() {
    let b = board();
    b.init(ISR_PRX, RCR_AB);
    b.outb(0x0e, 0x49); // DCR: WTS
    // A 16-bit write through the data window, then a 16-bit read back.
    b.outb(0x0a, 4);
    b.outb(0x0b, 0);
    b.outb(0x08, 0x00);
    b.outb(0x09, 0x40);
    b.outb(0x00, 0x12);
    b.card
        .regs
        .write(0x10, &[0x34, 0x12], MemAttrs::DEFAULT)
        .unwrap();
    b.card
        .regs
        .write(0x10, &[0x78, 0x56], MemAttrs::DEFAULT)
        .unwrap();

    b.outb(0x0a, 4);
    b.outb(0x0b, 0);
    b.outb(0x08, 0x00);
    b.outb(0x09, 0x40);
    b.outb(0x00, 0x0a);

    // A debug word read shows the *next two* bytes and moves nothing, so
    // asking twice answers twice the same.
    let mut peeked = [0u8; 2];
    b.card
        .regs
        .read(0x10, &mut peeked, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(peeked, [0x34, 0x12]);
    b.card
        .regs
        .read(0x10, &mut peeked, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(peeked, [0x34, 0x12], "a debug word read advanced the DMA");

    let mut out = [0u8; 2];
    b.card.regs.read(0x10, &mut out, MemAttrs::DEFAULT).unwrap();
    assert_eq!(out, [0x34, 0x12]);
    b.card.regs.read(0x10, &mut out, MemAttrs::DEFAULT).unwrap();
    assert_eq!(out, [0x78, 0x56]);
}

#[test]
fn a_word_access_to_a_chip_register_is_refused() {
    let b = board();
    assert!(
        b.card
            .regs
            .read(0x00, &mut [0u8; 2], MemAttrs::DEFAULT)
            .is_err(),
        "the sixteen chip registers are eight bits wide"
    );
    assert!(
        b.card
            .regs
            .read(0x10, &mut [0u8; 2], MemAttrs::DEFAULT)
            .is_err(),
        "and the data window is too until DCR.WTS says otherwise"
    );
}

#[test]
fn a_snapshot_round_trips_to_an_identical_state_hash() {
    let saved = board();
    saved.init(ISR_PRX | ISR_PTX, RCR_AB);
    let f = frame(STATION, [2, 0, 0, 0, 0, 1], 100);
    saved.port.deliver_at(700, &f);
    saved.card.advance_to(700);
    saved.transmit(&frame([0xff; 6], STATION, 60));

    let mut shape = MachineShape::new();
    shape.add_device("nic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("nic", CLASS.name, CLASS.version).unwrap();
        saved.card.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = board();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("nic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.card.load(&mut chunk.reader()).unwrap();

    // The hash: save the restored device and compare the bytes. Anything
    // the encoding forgot shows up here rather than three months later.
    let mut shape = MachineShape::new();
    shape.add_device("nic", CLASS.name).unwrap();
    let mut w2 = StateWriter::new(shape);
    {
        let mut chunk = w2.chunk("nic", CLASS.name, CLASS.version).unwrap();
        restored.card.save(&mut chunk).unwrap();
    }
    assert_eq!(w2.to_vec().unwrap(), bytes, "identical state");

    // And the guest sees the same machine: the packet is still in the ring.
    assert_eq!(restored.card.current_tick(), 700);
    assert!(restored.card.irq_asserted());
    assert_eq!(restored.receive().as_deref(), Some(&f[..]));
}

#[test]
fn the_link_is_told_the_address_the_driver_programs() {
    let b = board();
    // Realize alone publishes the PROM's address.
    let hosts = crate::core::hosts::HostObjects::new();
    let mut deferred = crate::core::device::Deferred::new();
    b.card
        .realize(&mut RealizeCtx::new(
            "nic",
            crate::core::space::RequesterId::ANONYMOUS,
            &mut deferred,
            &hosts,
        ))
        .unwrap();
    assert_eq!(b.port.mac(), MacAddr::new(STATION));

    let other = MacAddr::parse("02:11:22:33:44:55").unwrap();
    b.outb(0x00, 0x61);
    for (i, byte) in other.octets().iter().enumerate() {
        b.outb(1 + i as u64, *byte);
    }
    assert_eq!(b.port.mac(), other, "and PAR0-5 moves it");
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    let card = Ne2000::new(&Props::new().with("mac", "aa:bb:cc:dd:ee:ff")).expect("a MAC is legal");
    assert_eq!(card.mac().to_string(), "aa:bb:cc:dd:ee:ff");
    assert_eq!(card.link_name(), DEFAULT_LINK);
    assert!(Ne2000::new(&Props::new().with("mac", "nonsense")).is_err());
    assert!(Ne2000::new(&Props::new().with("lnik", "net0")).is_err());
}

#[test]
fn the_card_drives_one_pin_and_says_so_about_the_rest() {
    let b = board();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Wire::builder().source(id).build_shared();
    assert!(b.card.connect("tx", WireSource::new(wire, id)).is_err());
}
