use super::*;
use crate::core::space::RamStore;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::collections::VecDeque;

/// Where the test board's RAM ends. A megabyte reaches page 7.
const RAM_LEN: u64 = 0x10_0000;

/// A peripheral that hands out a queue of bytes and records what it is
/// given.
#[derive(Debug)]
struct Peer {
    supply: Mutex<VecDeque<u8>>,
    taken: Mutex<Vec<u8>>,
    terminals: Mutex<u32>,
    served: Mutex<u32>,
    ready: bool,
}

impl Peer {
    fn new(ready: bool) -> Peer {
        Peer {
            supply: Mutex::with_rank(LockRank::LEAF, VecDeque::new()),
            taken: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            terminals: Mutex::with_rank(LockRank::LEAF, 0),
            served: Mutex::with_rank(LockRank::LEAF, 0),
            ready,
        }
    }

    /// A peripheral that drops its request after every unit — a floppy
    /// controller between sectors, say. It is what makes a *single* unit
    /// observable, now that a level-held request is serviced until the
    /// peripheral says stop.
    fn supplying_one_at_a_time(bytes: &[u8]) -> Peer {
        let peer = Peer::new(false);
        peer.supply.lock().extend(bytes.iter().copied());
        peer
    }

    fn supplying(bytes: &[u8]) -> Peer {
        let peer = Peer::new(true);
        peer.supply.lock().extend(bytes.iter().copied());
        peer
    }
}

impl DmaPeripheral for Peer {
    fn dma_read(&self, terminal: bool) -> u8 {
        *self.served.lock() += 1;
        if terminal {
            *self.terminals.lock() += 1;
        }
        self.supply.lock().pop_front().unwrap_or(0xee)
    }

    fn dma_write(&self, byte: u8, terminal: bool) {
        *self.served.lock() += 1;
        if terminal {
            *self.terminals.lock() += 1;
        }
        self.taken.lock().push(byte);
    }

    fn dma_ready(&self) -> bool {
        self.ready
    }
}

/// A controller with a megabyte of RAM under it and a peripheral on one
/// channel.
struct Rig {
    space: Arc<AddressSpace>,
    dma: Dma8237,
    regs: ControlBlock,
    pages: PageLatches,
    peer: Arc<Peer>,
    channel: u8,
}

impl Rig {
    fn new(word: bool, base: u8, channel: u8, peer: Peer) -> Rig {
        let space = Arc::new(AddressSpace::new("mem", 24));
        {
            let mut topo = space.topology();
            topo.map(
                Arc::new(Region::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                0,
            )
            .expect("maps");
        }
        let dma = Dma8237::with_config(word, base).expect("a legal controller");
        dma.attach_bus(&space, RequesterId::ANONYMOUS);
        let peer = Arc::new(peer);
        dma.attach_dma_peripheral(
            &format!("dreq{channel}"),
            Arc::downgrade(&peer) as Weak<dyn DmaPeripheral>,
        );
        let regs = ControlBlock {
            shared: Arc::clone(&dma.shared),
        };
        let pages = PageLatches {
            shared: Arc::clone(&dma.shared),
        };
        Rig {
            space,
            dma,
            regs,
            pages,
            peer,
            channel,
        }
    }

    fn byte(channel: u8, peer: Peer) -> Rig {
        Rig::new(false, 0, channel, peer)
    }

    /// Write control-block register `index`, at whatever spacing this
    /// controller uses.
    fn poke(&self, index: u64, value: u8) {
        let offset = if self.dma.is_word() { index * 2 } else { index };
        self.regs
            .write(offset, &[value], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
    }

    fn peek(&self, index: u64) -> u8 {
        self.peek_attrs(index, MemAttrs::DEFAULT)
    }

    fn peek_attrs(&self, index: u64, attrs: MemAttrs) -> u8 {
        let offset = if self.dma.is_word() { index * 2 } else { index };
        let mut byte = [0u8; 1];
        self.regs
            .read(offset, &mut byte, attrs)
            .expect("a byte read is legal");
        byte[0]
    }

    fn set_page(&self, page: u8) {
        let offset = u64::from(PAGE_OFFSET[usize::from(self.channel)]);
        self.pages
            .write(offset, &[page], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
    }

    /// Program the channel: page, 16-bit address, 16-bit count, mode — in
    /// the order a driver programs them, and then unmask.
    ///
    /// Masking first is not decoration: a channel whose `DREQ` is still
    /// asserted would otherwise start a burst the moment the mode register
    /// is written, halfway through being reprogrammed.
    fn program(&self, page: u8, addr: u16, count: u16, mode: u8) {
        let local = u64::from(self.channel - self.dma.channel_base());
        self.poke(0xa, 0x04 | (local as u8));
        self.set_page(page);
        self.poke(0xc, 0); // clear the byte pointer first, as software does
        self.poke(local * 2, addr as u8);
        self.poke(local * 2, (addr >> 8) as u8);
        self.poke(local * 2 + 1, count as u8);
        self.poke(local * 2 + 1, (count >> 8) as u8);
        self.poke(0xb, mode | (local as u8));
        self.poke(0xa, local as u8); // unmask: bit 2 clear
    }

    fn ram(&self, addr: u64) -> u8 {
        self.space
            .read(addr, Width::U8, MemAttrs::DEFAULT)
            .expect("mapped") as u8
    }

    fn set_ram(&self, addr: u64, value: u8) {
        self.space
            .write(addr, Width::U8, u64::from(value), MemAttrs::DEFAULT)
            .expect("mapped");
    }
}

/// A mode byte: transfer type, service mode, and the flags.
fn mode(xfer: u8, select: u8, flags: u8) -> u8 {
    (xfer << 2) | (select << 6) | flags
}

#[test]
fn two_writes_through_the_flip_flop_make_one_sixteen_bit_address() {
    let rig = Rig::byte(1, Peer::new(true));
    rig.poke(0xc, 0);
    rig.poke(2, 0x34);
    rig.poke(2, 0x12);
    assert_eq!(rig.dma.address(1), Some(0x1234));
    // And it reads back in the same order.
    rig.poke(0xc, 0);
    assert_eq!(rig.peek(2), 0x34);
    assert_eq!(rig.peek(2), 0x12);

    // Clearing the flip-flop mid-register puts the next access back on the
    // low half, which is the whole reason software writes 0xc first.
    rig.poke(2, 0xff);
    rig.poke(0xc, 0);
    rig.poke(2, 0x78);
    rig.poke(2, 0x56);
    assert_eq!(rig.dma.address(1), Some(0x5678));
}

#[test]
fn a_write_to_memory_transfer_lands_at_the_page_shifted_up_by_sixteen() {
    let rig = Rig::byte(2, Peer::supplying(&[0xde, 0xad, 0xbe, 0xef]));
    rig.program(0x02, 0x1234, 3, mode(XFER_WRITE, SELECT_BLOCK, 0));
    rig.dma.request(2, true);

    for (i, expected) in [0xde, 0xad, 0xbe, 0xefu8].into_iter().enumerate() {
        assert_eq!(rig.ram(0x0002_1234 + i as u64), expected, "byte {i}");
    }
    assert_eq!(*rig.peer.terminals.lock(), 1, "TC on the last byte only");
}

#[test]
fn a_read_from_memory_transfer_hands_the_bytes_to_the_peripheral() {
    let rig = Rig::byte(3, Peer::new(true));
    for (i, value) in [1u8, 2, 3, 4].into_iter().enumerate() {
        rig.set_ram(0x0003_0100 + i as u64, value);
    }
    rig.program(0x03, 0x0100, 3, mode(XFER_READ, SELECT_BLOCK, 0));
    rig.dma.request(3, true);

    assert_eq!(*rig.peer.taken.lock(), alloc::vec![1, 2, 3, 4]);
    assert_eq!(*rig.peer.terminals.lock(), 1);
}

#[test]
fn the_address_counts_down_when_the_mode_says_so() {
    let rig = Rig::byte(1, Peer::supplying(&[0xaa, 0xbb, 0xcc]));
    rig.program(
        0x01,
        0x0200,
        2,
        mode(XFER_WRITE, SELECT_BLOCK, MODE_DECREMENT),
    );
    rig.dma.request(1, true);

    assert_eq!(rig.ram(0x0001_0200), 0xaa);
    assert_eq!(rig.ram(0x0001_01ff), 0xbb);
    assert_eq!(rig.ram(0x0001_01fe), 0xcc);
}

#[test]
fn terminal_count_sets_a_status_bit_masks_the_channel_and_the_read_clears_it() {
    let rig = Rig::byte(2, Peer::supplying(&[0x11]));
    rig.program(0x00, 0x0040, 0, mode(XFER_WRITE, SELECT_SINGLE, 0));
    rig.dma.request(2, true);

    assert_eq!(rig.ram(0x40), 0x11);
    assert_eq!(rig.dma.masked(2), Some(true), "TC masks without autoinit");

    // A debug read shows the bit and leaves it exactly where it was.
    assert_eq!(rig.peek_attrs(8, MemAttrs::DEBUG) & 0x0f, 0x04);
    assert_eq!(rig.peek_attrs(8, MemAttrs::DEBUG) & 0x0f, 0x04);
    // A real read shows it once.
    assert_eq!(rig.peek(8) & 0x0f, 0x04);
    assert_eq!(rig.peek(8) & 0x0f, 0x00, "reading the status clears it");
}

#[test]
fn autoinitialise_reloads_the_base_registers_and_leaves_the_channel_open() {
    // A peripheral that drops its request between units, so the reload is
    // observable between them rather than being run straight through.
    let rig = Rig::byte(1, Peer::supplying_one_at_a_time(&[0x01, 0x02]));
    rig.program(
        0x00,
        0x0300,
        0,
        mode(XFER_WRITE, SELECT_SINGLE, MODE_AUTOINIT),
    );
    rig.dma.request(1, true);
    assert_eq!(rig.ram(0x300), 0x01);
    assert_eq!(rig.dma.masked(1), Some(false), "autoinit does not mask");
    assert_eq!(rig.dma.address(1), Some(0x0300), "address reloaded");
    assert_eq!(rig.dma.count(1), Some(0), "count reloaded");

    rig.dma.request(1, true);
    assert_eq!(rig.ram(0x300), 0x02, "and it starts over");
}

#[test]
fn a_masked_channel_does_not_transfer() {
    let rig = Rig::byte(2, Peer::supplying(&[0x77]));
    rig.program(0x00, 0x0500, 0, mode(XFER_WRITE, SELECT_SINGLE, 0));
    rig.poke(0xa, 0x04 | 2); // mask channel 2 again
    rig.dma.request(2, true);
    assert_eq!(rig.ram(0x500), 0x00);
    assert_eq!(*rig.peer.served.lock(), 0);

    // Clearing the mask register while the request is still asserted is
    // what actually starts it.
    rig.poke(0xe, 0);
    assert_eq!(rig.ram(0x500), 0x77);
}

#[test]
fn the_page_table_is_the_ats_wiring_and_not_a_numeric_one() {
    assert_eq!(PAGE_OFFSET[2], 0x1, "channel 2's page latch is port 0x81");
    assert_eq!(PAGE_OFFSET[0], 0x7);
    assert_eq!(PAGE_OFFSET[1], 0x3);
    assert_eq!(PAGE_OFFSET[3], 0x2);

    // And a transfer really reads that latch: write the page at offset 1
    // and channel 2's bytes appear in page 5.
    let rig = Rig::byte(2, Peer::supplying(&[0x5a]));
    rig.pages
        .write(0x1, &[0x05], MemAttrs::DEFAULT)
        .expect("a latch takes a byte");
    rig.poke(0xc, 0);
    rig.poke(4, 0x00);
    rig.poke(4, 0x00);
    rig.poke(5, 0x00);
    rig.poke(5, 0x00);
    rig.poke(0xb, mode(XFER_WRITE, SELECT_SINGLE, 0) | 2);
    rig.poke(0xa, 2);
    rig.dma.request(2, true);
    assert_eq!(rig.ram(0x0005_0000), 0x5a);

    let mut byte = [0u8; 1];
    rig.pages
        .read(0x1, &mut byte, MemAttrs::DEFAULT)
        .expect("a latch reads back");
    assert_eq!(byte[0], 0x05);
}

#[test]
fn the_word_controller_moves_two_bytes_and_shifts_its_address_left() {
    let rig = Rig::new(true, 4, 6, Peer::supplying(&[0x21, 0x43, 0x65, 0x87]));
    // Address 0x1000 in *words* is 0x2000 in bytes, under page 2.
    rig.program(0x02, 0x1000, 1, mode(XFER_WRITE, SELECT_BLOCK, 0));
    rig.dma.request(6, true);

    assert_eq!(rig.ram(0x0002_2000), 0x21);
    assert_eq!(rig.ram(0x0002_2001), 0x43);
    assert_eq!(rig.ram(0x0002_2002), 0x65);
    assert_eq!(rig.ram(0x0002_2003), 0x87);
    assert_eq!(*rig.peer.served.lock(), 4, "four bytes, two requests");
    assert_eq!(*rig.peer.terminals.lock(), 1, "TC on the last byte only");
    // The address register counts words, so two units advanced it by two.
    assert_eq!(rig.dma.address(6), Some(0x1002));
}

#[test]
fn a_word_controllers_registers_answer_only_at_even_offsets() {
    let rig = Rig::new(true, 4, 5, Peer::new(true));
    let mut byte = [0u8; 1];
    rig.regs
        .read(0x1, &mut byte, MemAttrs::DEFAULT)
        .expect("the access completes");
    assert_eq!(byte[0], 0xff, "nothing is decoded at an odd offset");
    assert_eq!(rig.dma.regs.len(), WORD_REGISTER_WINDOW_LEN);
}

#[test]
fn channel_four_is_the_cascade_and_never_transfers() {
    let rig = Rig::new(true, 4, 4, Peer::supplying(&[0x99]));
    rig.program(0x00, 0x0000, 0, mode(XFER_WRITE, SELECT_BLOCK, 0));
    rig.dma.request(4, true);
    assert_eq!(*rig.peer.served.lock(), 0);
}

#[test]
fn a_burst_against_a_peripheral_that_never_stops_asking_hits_the_bound() {
    // Autoinitialise means no terminal count ever masks the channel, and
    // the peripheral is always ready: on real hardware this runs until the
    // guest intervenes. Here it stops at MAX_BURST_UNITS rather than
    // hanging the machine inside one wire event.
    let rig = Rig::byte(0, Peer::new(true));
    rig.program(
        0x00,
        0x0000,
        0x00ff,
        mode(XFER_WRITE, SELECT_BLOCK, MODE_AUTOINIT),
    );
    rig.dma.request(0, true);
    assert_eq!(*rig.peer.served.lock(), MAX_BURST_UNITS);
}

#[test]
fn a_burst_lasts_as_long_as_the_peripheral_keeps_asking() {
    // A peripheral that drops `DREQ` after each unit gets one unit per
    // request, which is what "single transfer mode" is usually taken to
    // mean...
    let rig = Rig::byte(1, Peer::supplying_one_at_a_time(&[0x01, 0x02, 0x03]));
    rig.program(0x00, 0x0700, 0x00ff, mode(XFER_WRITE, SELECT_SINGLE, 0));
    rig.dma.request(1, true);
    assert_eq!(*rig.peer.served.lock(), 1);
    rig.dma.request(1, true);
    assert_eq!(*rig.peer.served.lock(), 2);
    assert_eq!(rig.ram(0x700), 0x01);
    assert_eq!(rig.ram(0x701), 0x02);

    // ...and one that holds the line, like a floppy controller with a
    // sector to deliver, is served until its count runs out. On silicon
    // that is many arbitrations rather than one; there are no bus cycles
    // here to tell them apart, and a controller that stopped after one unit
    // would simply never finish, because a held level delivers no second
    // notification. See `service`.
    let held = Rig::byte(1, Peer::supplying(&[0xaa, 0xbb, 0xcc, 0xdd]));
    held.program(0x00, 0x0700, 3, mode(XFER_WRITE, SELECT_SINGLE, 0));
    held.dma.request(1, true);
    assert_eq!(*held.peer.served.lock(), 4, "the whole programmed count");
    assert_eq!(held.ram(0x703), 0xdd);
    assert_eq!(held.dma.masked(1), Some(true), "and it reached TC");
}

#[test]
fn a_verify_transfer_counts_without_moving_anything() {
    let rig = Rig::byte(2, Peer::supplying(&[0x42, 0x43]));
    rig.program(0x00, 0x0800, 1, mode(XFER_VERIFY, SELECT_BLOCK, 0));
    rig.dma.request(2, true);
    assert_eq!(rig.ram(0x800), 0x00, "verify moves no data");
    assert_eq!(*rig.peer.served.lock(), 0, "and touches no data pin");
    assert_eq!(rig.dma.masked(2), Some(true), "but it still reached TC");
}

#[test]
fn an_illegal_transfer_type_and_a_disabled_controller_both_refuse() {
    let rig = Rig::byte(1, Peer::supplying(&[0x01]));
    rig.program(0x00, 0x0900, 0, mode(XFER_ILLEGAL, SELECT_SINGLE, 0));
    rig.dma.request(1, true);
    assert_eq!(*rig.peer.served.lock(), 0, "the fourth encoding is illegal");
    rig.dma.request(1, false);

    // A legal mode this time, but the controller is switched off.
    rig.poke(8, CMD_DISABLE);
    rig.program(0x00, 0x0900, 0, mode(XFER_WRITE, SELECT_SINGLE, 0));
    rig.dma.request(1, true);
    assert_eq!(*rig.peer.served.lock(), 0);
    rig.dma.request(1, false);

    rig.poke(8, 0);
    rig.dma.request(1, true);
    assert_eq!(*rig.peer.served.lock(), 1);
    assert_eq!(rig.ram(0x900), 0x01);
}

#[test]
fn a_cascade_channel_moves_nothing_of_its_own() {
    let rig = Rig::byte(3, Peer::supplying(&[0x01]));
    rig.program(0x00, 0x0a00, 0, mode(XFER_WRITE, SELECT_CASCADE, 0));
    rig.dma.request(3, true);
    assert_eq!(*rig.peer.served.lock(), 0);
}

#[test]
fn a_debug_write_is_refused_rather_than_made_harmless() {
    let rig = Rig::byte(1, Peer::new(true));
    assert!(rig.regs.write(0xb, &[0x45], MemAttrs::DEBUG).is_err());
    assert!(rig.pages.write(0x3, &[0x01], MemAttrs::DEBUG).is_err());
    // And a debug read of an address register leaves the flip-flop alone.
    rig.poke(0xc, 0);
    rig.poke(2, 0xcd);
    rig.poke(2, 0xab);
    rig.poke(0xc, 0);
    assert_eq!(rig.peek_attrs(2, MemAttrs::DEBUG), 0xcd);
    assert_eq!(
        rig.peek_attrs(2, MemAttrs::DEBUG),
        0xcd,
        "still the low half"
    );
    assert_eq!(rig.peek(2), 0xcd);
    assert_eq!(rig.peek(2), 0xab, "a real read did advance it");
}

#[test]
fn an_access_that_is_not_a_single_byte_is_refused() {
    let rig = Rig::byte(0, Peer::new(true));
    assert!(rig.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
    assert!(rig.regs.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
    assert!(rig.pages.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_master_clear_masks_every_channel_and_clears_the_byte_pointer() {
    let rig = Rig::byte(1, Peer::new(true));
    rig.program(0x00, 0x0a00, 5, mode(XFER_WRITE, SELECT_BLOCK, 0));
    rig.poke(2, 0x11); // leave the flip-flop on the high half
    rig.poke(0xd, 0); // master clear
    assert_eq!(rig.dma.masked(1), Some(true));
    // The address and count survive, as the data sheet says they do.
    assert_eq!(rig.dma.count(1), Some(5));
    rig.poke(2, 0x22);
    assert_eq!(
        rig.dma.address(1).map(|a| a & 0xff),
        Some(0x22),
        "the byte pointer came back to the low half"
    );
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    let word = Dma8237::new(&Props::new().with("mode", "word").with("base", 4u64))
        .expect("the AT's second controller");
    assert!(word.is_word());
    assert_eq!(word.channel_base(), 4);
    assert!(Dma8237::new(&Props::new().with("mode", "nibble")).is_err());
    assert!(Dma8237::new(&Props::new().with("base", 2u64)).is_err());
    assert!(Dma8237::new(&Props::new().with("bass", 4u64)).is_err());
    let default = Dma8237::new(&Props::new()).expect("no properties is legal");
    assert!(!default.is_word());
    assert_eq!(default.channel_base(), 0);
}

#[test]
fn the_pins_are_the_ones_this_controller_owns() {
    let second = Dma8237::with_config(true, 4).expect("legal");
    assert!(second.sink("dreq5", &[]).is_some());
    assert!(second.sink("dreq1", &[]).is_none(), "not its channel");
    assert!(second.sink("dack5", &[]).is_none(), "an output, not a sink");
    assert!(second.region("pages").is_some());
    assert!(second.region("nothing").is_none());
}

#[test]
fn state_round_trips_byte_for_byte() {
    fn image(dev: &Dma8237) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("dma", CLASS_NAME).expect("unique path");
        let mut writer = StateWriter::new(shape);
        {
            let mut chunk = writer
                .chunk("dma", CLASS_NAME, STATE_VERSION)
                .expect("one chunk");
            dev.save(&mut chunk).expect("saves");
        }
        writer.to_vec().expect("encodes")
    }

    let rig = Rig::byte(2, Peer::supplying(&[0x10, 0x20]));
    rig.program(
        0x02,
        0x4321,
        1,
        mode(XFER_READ, SELECT_SINGLE, MODE_AUTOINIT),
    );
    rig.dma.request(2, true);
    rig.dma.request(2, false);
    // Leave a few odd corners set: a command byte, a software request, and
    // a half-written address register.
    rig.poke(8, CMD_ROTATING | CMD_DREQ_ACTIVE_LOW);
    rig.poke(9, 0x04 | 1);
    rig.poke(0xc, 0);
    rig.poke(6, 0x99);

    let saved = image(&rig.dma);

    let restored = Dma8237::with_config(false, 0).expect("legal");
    let reader = StateReader::new(&saved).expect("decodes");
    let chunk = reader
        .load("dma", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("finds the chunk");
    restored.load(&mut chunk.reader()).expect("loads");

    assert_eq!(image(&restored), saved, "the two images must be identical");
    assert_eq!(restored.address(2), rig.dma.address(2));
    assert_eq!(restored.count(2), rig.dma.count(2));
    assert_eq!(restored.masked(2), rig.dma.masked(2));
}

#[test]
fn a_cold_reset_returns_every_register_to_a_documented_value() {
    let rig = Rig::byte(1, Peer::new(true));
    rig.program(0x07, 0x1111, 4, mode(XFER_WRITE, SELECT_BLOCK, 0));
    rig.dma.reset(ResetKind::Cold);
    assert_eq!(rig.dma.address(1), Some(0));
    assert_eq!(rig.dma.count(1), Some(0));
    assert_eq!(rig.dma.masked(1), Some(true));
    let mut byte = [0u8; 1];
    rig.pages
        .read(u64::from(PAGE_OFFSET[1]), &mut byte, MemAttrs::DEFAULT)
        .expect("reads");
    assert_eq!(byte[0], 0, "the board's latches go too");
    // The bus handle is wiring, not state, and survives.
    rig.program(0x00, 0x0b00, 0, mode(XFER_WRITE, SELECT_SINGLE, 0));
    rig.dma.request(1, true);
    assert_eq!(*rig.peer.served.lock(), 1);
}
