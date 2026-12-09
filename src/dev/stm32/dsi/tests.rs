//! Tests for the DSI Host, against RM0386's description of each behaviour
//! and `stm32f469xx.h`'s bit positions.

use super::*;

use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A peripheral that records what it is sent and answers every read with
/// `40h 41h 42h …`, cut to the size asked.
#[derive(Debug, Default)]
struct Recorder {
    packets: Mutex<Vec<Packet>>,
    feed: Mutex<Option<VideoFeed>>,
    te: Mutex<bool>,
}

impl DsiPeripheral for Recorder {
    fn packet(&self, packet: &Packet) -> Response {
        self.packets.lock().push(packet.clone());
        if packet.dt.is_read() {
            Response::Read(vec![0x40, 0x41, 0x42, 0x43, 0x44])
        } else {
            Response::None
        }
    }

    fn video(&self, feed: Option<VideoFeed>) {
        *self.feed.lock() = feed;
    }

    fn tearing_effect(&self) -> bool {
        *self.te.lock()
    }
}

/// A 4 × 2 source whose pixel (x, y) is `[x, y, 0x80]`.
#[derive(Debug, Default)]
struct Pattern;

impl PixelSource for Pattern {
    fn active_size(&self) -> (u32, u32) {
        (4, 2)
    }

    fn generation(&self) -> u64 {
        7
    }

    fn read_line(&self, y: u32, dst: &mut [[u8; 3]]) {
        for (x, px) in dst.iter_mut().enumerate() {
            *px = [x as u8, y as u8, 0x80];
        }
    }
}

struct Rig {
    dev: Dsi,
    regs: Registers,
    link: Arc<Recorder>,
}

impl Rig {
    fn new() -> Rig {
        let dev = Dsi::build(DEFAULT_READY_DELAY);
        let link = Arc::new(Recorder::default());
        dev.attach_panel(Arc::clone(&link) as Arc<dyn DsiPeripheral>);
        dev.attach_source(Arc::new(Pattern));
        let regs = Registers {
            shared: Arc::clone(&dev.shared),
        };
        Rig { dev, regs, link }
    }

    fn poke(&self, offset: u64, value: u32) {
        self.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a word read");
        u32::from_le_bytes(bytes)
    }

    fn peek_debug(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEBUG)
            .expect("a debug read");
        u32::from_le_bytes(bytes)
    }

    fn tick(&self, ticks: u64) {
        let now = Device::current_tick(&self.dev);
        Device::advance_to(&self.dev, now + ticks);
    }

    fn start(&self) {
        self.poke(CR, CR_EN);
        self.poke(WCR, WCR_DSIEN);
    }

    fn sent(&self) -> Vec<Packet> {
        core::mem::take(&mut *self.link.packets.lock())
    }
}

fn snapshot(dev: &Dsi) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("dsi", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dsi", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(dev, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Dsi, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("dsi", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

/// FNV-1a.
fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

#[test]
fn the_version_and_the_empty_fifos_read_as_the_header_gives_them() {
    let rig = Rig::new();
    assert_eq!(rig.peek(VR), 0x3133_302a);
    rig.poke(VR, 0);
    assert_eq!(rig.peek(VR), VERSION, "read-only");
    assert_eq!(rig.peek(GPSR), GPSR_CMDFE | GPSR_PWRFE | GPSR_PRDFE);
    assert_eq!(rig.peek(WISR), 0);
    // A stored register reads back, and its "current" twin with it.
    rig.poke(LCOLCR, 5);
    assert_eq!(rig.peek(LCOLCR), 5);
    assert_eq!(rig.peek(LCOLCR + 0x100), 5, "LCCCR");
}

#[test]
fn the_regulator_then_the_pll_become_ready_after_their_delays() {
    let rig = Rig::new();
    rig.poke(WIER, 0x3fff);
    // PLL first, regulator after: the lock waits for the regulator.
    rig.poke(WRPCR, WRPCR_PLLEN | (125 << 2) | (2 << 11));
    assert_eq!(Device::next_event_tick(&rig.dev), None, "no regulator yet");
    rig.poke(WRPCR, WRPCR_REGEN | WRPCR_PLLEN | (125 << 2) | (2 << 11));
    rig.tick(DEFAULT_READY_DELAY - 1);
    assert_eq!(rig.peek(WISR) & WISR_RRS, 0);
    rig.tick(1);
    assert_eq!(
        rig.peek(WISR) & (WISR_RRS | WISR_RRIF),
        WISR_RRS | WISR_RRIF
    );
    assert_eq!(rig.peek(WISR) & WISR_PLLLS, 0, "the PLL locks after it");
    assert_eq!(rig.dev.irq_level(), Level::High, "RRIE");
    rig.tick(DEFAULT_READY_DELAY);
    assert_eq!(
        rig.peek(WISR) & (WISR_PLLLS | WISR_PLLLIF),
        WISR_PLLLS | WISR_PLLLIF
    );
    rig.poke(WIFCR, WISR_RRIF | WISR_PLLLIF);
    assert_eq!(rig.dev.irq_level(), Level::Low);
    // PLLEN off: unlocked, and PLLUIF.
    rig.poke(WRPCR, WRPCR_REGEN);
    assert_eq!(rig.peek(WISR) & (WISR_PLLLS | WISR_PLLUIF), WISR_PLLUIF);
    // The lanes' stop state once the PHY is on.
    assert_eq!(rig.peek(PSR), 0);
    rig.poke(PCTLR, PCTLR_DEN | PCTLR_CKE);
    assert_eq!(rig.peek(PSR), PSR_PSSC | PSR_PSS0 | PSR_PSS1);
}

#[test]
fn generic_and_dcs_writes_reach_the_panel_as_packets() {
    let rig = Rig::new();
    // Nothing goes out while the host is off.
    rig.poke(GHCR, 0x05 | (0x11 << 8));
    assert!(rig.sent().is_empty());
    rig.start();
    // A DCS short write with a parameter, on virtual channel 1.
    rig.poke(GHCR, 0x15 | (1 << 6) | (0x3a << 8) | (0x77 << 16));
    // A DCS long write of five bytes: the payload first, then the header.
    rig.poke(GPDR, 0x0000_002a | (0x01 << 16) | (0xdf << 24));
    assert_eq!(rig.peek(GPSR) & GPSR_PWRFE, 0, "the payload is queued");
    rig.poke(GPDR, 0x0000_0002);
    rig.poke(GHCR, 0x39 | (5 << 8));
    assert_eq!(rig.peek(GPSR) & GPSR_PWRFE, GPSR_PWRFE);
    let sent = rig.sent();
    assert_eq!(
        sent,
        [
            Packet::new(1, DataType::DCS_SHORT_WRITE_1, vec![0x3a, 0x77]),
            Packet::new(0, DataType::DCS_LONG_WRITE, vec![0x2a, 0, 1, 0xdf, 2]),
        ]
    );
}

#[test]
fn a_dcs_read_answer_lands_in_the_read_fifo() {
    let rig = Rig::new();
    rig.start();
    rig.poke(GHCR, 0x06 | (0xda << 8));
    assert_eq!(rig.peek(GPSR) & GPSR_PRDFE, 0, "an answer is waiting");
    // A debug read sees it and takes nothing.
    assert_eq!(rig.peek_debug(GPDR), 0x4342_4140);
    assert_eq!(rig.peek(GPDR), 0x4342_4140);
    assert_eq!(rig.peek(GPDR), 0x0000_0044);
    assert_eq!(rig.peek(GPSR) & GPSR_PRDFE, GPSR_PRDFE);
}

#[test]
fn video_mode_hands_the_panel_the_ltdc_stream_in_the_link_s_coding() {
    let rig = Rig::new();
    rig.poke(LCOLCR, 0); // 16-bit
    rig.start();
    let feed = rig.link.feed.lock().clone().expect("video mode feeds");
    assert_eq!(feed.coding, ColorCoding::Rgb565);
    assert_eq!(feed.source.active_size(), (4, 2));
    // Command mode stops the stream.
    rig.poke(MCR, MCR_CMDM);
    assert!(rig.link.feed.lock().is_none());
    rig.poke(MCR, 0);
    assert!(rig.link.feed.lock().is_some());
    rig.poke(WCFGR, WCFGR_DSIM);
    assert!(rig.link.feed.lock().is_none(), "adapted command mode");
}

#[test]
fn an_adapted_command_refresh_sends_one_frame_and_raises_er() {
    let rig = Rig::new();
    rig.poke(WCFGR, WCFGR_DSIM);
    rig.poke(LCOLCR, 5); // 24-bit
    rig.poke(PCONFR, 1); // two lanes
    rig.poke(CMCR, CMCR_TEARE);
    rig.poke(WIER, WISR_ERIF);
    *rig.link.te.lock() = true;
    rig.start();
    rig.poke(WCR, WCR_DSIEN | WCR_LTDCEN);
    assert_eq!(rig.peek(WCR) & WCR_LTDCEN, WCR_LTDCEN, "held while busy");
    assert_eq!(
        rig.peek(WISR) & (WISR_BUSY | WISR_TEIF),
        WISR_BUSY | WISR_TEIF
    );
    // 4 × 2 pixels × 3 bytes over two lanes: twelve ticks.
    assert_eq!(Device::next_event_tick(&rig.dev), Some(12));
    rig.tick(11);
    assert!(rig.sent().is_empty(), "the frame goes at the end");
    rig.tick(1);
    assert_eq!(rig.peek(WISR) & (WISR_BUSY | WISR_ERIF), WISR_ERIF);
    assert_eq!(rig.peek(WCR) & WCR_LTDCEN, 0, "cleared by hardware");
    assert_eq!(rig.dev.irq_level(), Level::High);
    let sent = rig.sent();
    assert_eq!(sent.len(), 2, "a packet a line");
    assert_eq!(
        sent[0].data,
        [0x2c, 0, 0, 0x80, 1, 0, 0x80, 2, 0, 0x80, 3, 0, 0x80]
    );
    assert_eq!(sent[1].data[0], 0x3c);
    assert_eq!(sent[1].data[1..4], [0, 1, 0x80]);
}

#[test]
fn debug_accesses_change_nothing() {
    let rig = Rig::new();
    rig.poke(FIR0, 0x10);
    assert_eq!(rig.peek_debug(ISR0), 0x10);
    assert_eq!(rig.peek(ISR0), 0x10, "a debug read did not clear it");
    assert_eq!(rig.peek(ISR0), 0, "clear on read");
    assert_eq!(
        rig.regs.write(GHCR, &[5, 0, 0, 0], MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
}

#[test]
fn a_snapshot_round_trips_to_the_same_state_hash() {
    let rig = Rig::new();
    rig.poke(WRPCR, WRPCR_REGEN | WRPCR_PLLEN);
    rig.tick(3);
    rig.poke(WCFGR, WCFGR_DSIM);
    rig.start();
    rig.poke(GPDR, 0x1234_5678);
    rig.poke(GHCR, 0x06 | (0x0a << 8));
    rig.poke(WCR, WCR_DSIEN | WCR_LTDCEN);
    let bytes = snapshot(&rig.dev);

    let restored = Rig::new();
    restore(&restored.dev, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.dev)),
        hash(&bytes),
        "the state hash"
    );
    assert_eq!(restored.peek(WISR), rig.peek(WISR));
    assert_eq!(
        Device::next_event_tick(&restored.dev),
        Device::next_event_tick(&rig.dev)
    );
    rig.tick(100);
    restored.tick(100);
    assert_eq!(restored.peek(WISR), rig.peek(WISR));
    assert_eq!(hash(&snapshot(&restored.dev)), hash(&snapshot(&rig.dev)));
}

/// A U5 host on the same recorder and pattern as [`Rig::new`].
fn u5_rig() -> Rig {
    let dev = Dsi::build_variant(Variant::U5, DEFAULT_READY_DELAY);
    let link = Arc::new(Recorder::default());
    dev.attach_panel(Arc::clone(&link) as Arc<dyn DsiPeripheral>);
    dev.attach_source(Arc::new(Pattern));
    let regs = Registers {
        shared: Arc::clone(&dev.shared),
    };
    Rig { dev, regs, link }
}

#[test]
fn a_u5_host_reads_its_own_version_and_keeps_its_d_phy_registers() {
    let rig = u5_rig();
    // RM0456 §44.15.1.
    assert_eq!(rig.peek(VR), 0x3134_312a);
    assert_eq!(Variant::U5.window(), 0x1000);
    // BCFGR (0x808), DPCBCR (0xC04) and DPDL1SRCR (0xD38) are storage.
    for (offset, value) in [
        (0x434, 0x1100),
        (0x808, 1 << 6),
        (0xc04, 0x10 << 3),
        (0xd38, 1),
    ] {
        rig.poke(offset, value);
        assert_eq!(rig.peek(offset), value, "{offset:#x}");
    }
}

#[test]
fn a_u5_pll_locks_on_its_own_and_bit_24_is_odf() {
    let rig = u5_rig();
    rig.poke(WIER, 0x3fff);
    // ODF = 0x10 sets bit 24, which is REGEN on an F469 and not here.
    let wrpcr = WRPCR_PLLEN | (125 << 2) | (4 << 11) | (0x10 << 20);
    rig.poke(WRPCR, wrpcr);
    rig.tick(DEFAULT_READY_DELAY - 1);
    assert_eq!(rig.peek(WISR) & WISR_PLLLS, 0);
    rig.tick(1);
    assert_eq!(
        rig.peek(WISR),
        WISR_PLLLS | WISR_PLLLIF,
        "locked, with no regulator flag"
    );
    assert_eq!(rig.peek(WRPCR), wrpcr);
    rig.poke(WIFCR, WISR_PLLLIF);
    rig.poke(WRPCR, wrpcr & !WRPCR_PLLEN);
    assert_eq!(rig.peek(WISR), WISR_PLLUIF);
}

#[test]
fn a_u5_snapshot_round_trips_with_its_wider_register_file() {
    let rig = u5_rig();
    rig.poke(WRPCR, WRPCR_PLLEN);
    rig.poke(0xc04, 0x55);
    rig.tick(3);
    let bytes = snapshot(&rig.dev);
    let restored = u5_rig();
    restore(&restored.dev, &bytes);
    assert_eq!(hash(&snapshot(&restored.dev)), hash(&bytes));
    assert_eq!(restored.peek(0xc04), 0x55);
    rig.tick(100);
    restored.tick(100);
    assert_eq!(restored.peek(WISR), rig.peek(WISR));
}
