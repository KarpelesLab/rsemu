use alloc::sync::Arc;
use alloc::vec::Vec;

use super::*;
use crate::core::space::RamStore;
use crate::core::value::Width;
use crate::dev::camera::dvp::{CameraSensor, DvpFrame, DvpTiming};
use crate::dev::esp32::dmadesc::{OWNER, SUC_EOF};
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

const RAM: u32 = 0x3ffb_0000;

#[derive(Debug)]
struct Fixed(Arc<DvpFrame>);

impl CameraSensor for Fixed {
    fn frame(&self) -> Option<Arc<DvpFrame>> {
        Some(Arc::clone(&self.0))
    }
}

fn frame(lines: usize, samples: usize, h: u32, v: u32) -> Arc<DvpFrame> {
    let lines = (0..lines)
        .map(|l| (0..samples).map(|s| (0x10 * l + s) as u16).collect())
        .collect();
    Arc::new(DvpFrame::new(DvpTiming::new(h, v), 8, lines, false))
}

struct Rig {
    i2s: I2s,
    space: Arc<AddressSpace>,
}

fn rig(f: Arc<DvpFrame>, shift: u32) -> Rig {
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    space
        .topology()
        .map(Region::ram("ram", ram), u64::from(RAM))
        .unwrap();
    let port = Arc::new(DvpPort::new());
    port.plug(Arc::new(Fixed(f)));
    let i2s = I2s::with_port(port, shift);
    i2s.attach_space(&space);
    Rig { i2s, space }
}

impl Rig {
    fn put(&self, addr: u32, v: u32) {
        self.space
            .write(u64::from(addr), Width::U32, u64::from(v), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn get(&self, addr: u32) -> u32 {
        self.space
            .read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
            .unwrap() as u32
    }

    /// `count` descriptors of `size` bytes from `RAM`, buffers from
    /// `RAM + 0x1000`, loaded into the in-link.
    fn arm(&self, count: u32, size: u32) {
        for i in 0..count {
            let at = RAM + 16 * i;
            self.put(at, OWNER | size);
            self.put(at + 4, RAM + 0x1000 + i * size);
            self.put(at + 8, if i + 1 == count { 0 } else { at + 16 });
        }
        self.i2s.poke(IN_LINK, LINK_START | (RAM & LINK_ADDR));
    }

    /// Camera mode as §22.5.2 sets it up, FIFO mode `fifo_mod`.
    fn camera(&self, fifo_mod: u32, eof_words: u32) {
        self.i2s.poke(
            FIFO_CONF,
            DSCR_EN | (1 << 20) | (fifo_mod << RX_FIFO_MOD_SHIFT),
        );
        self.i2s.poke(CONF_CHAN, 1 << 3);
        self.i2s.poke(RXEOF_NUM, eof_words);
        self.i2s.poke(CONF, RX_START | (1 << 7)); // RX_SLAVE_MOD
        self.i2s.poke(CONF2, LCD_EN | CAMERA_EN);
    }
}

#[test]
fn camera_mode_packs_sample_pairs_into_the_in_link_with_eof_and_vsync() {
    // Two lines of six samples; period 10, v_blank 3.
    let r = rig(frame(2, 6, 4, 3), 0);
    let irq = Probe::new();
    let vsync = Probe::new();
    r.i2s.connect("irq", probe_wire(&irq)).unwrap();
    r.i2s.connect("vsync", probe_wire(&vsync)).unwrap();
    r.i2s.announce("");
    assert!(!vsync.high(), "low while camera mode is off");
    r.arm(2, 16);
    r.i2s.poke(INT_ENA, IN_SUC_EOF);
    r.camera(1, 6);
    assert!(vsync.high(), "the sensor starts in its vertical blanking");
    r.i2s.advance_to(30);
    assert!(!vsync.high(), "the frame");
    r.i2s.advance_to(46);
    assert!(vsync.high(), "blanking after the last line");
    assert_eq!(vsync.rises(), 2);
    let words: Vec<u32> = (0..6).map(|i| r.get(RAM + 0x1000 + 4 * i)).collect();
    assert_eq!(
        words,
        [
            0x0000_0001,
            0x0002_0003,
            0x0004_0005,
            0x0010_0011,
            0x0012_0013,
            0x0014_0015
        ],
        "Figure 22.4-6, mode 1: the earlier sample in bits 31:16"
    );
    assert_eq!(r.get(RAM), (16 << 12) | 16);
    assert_eq!(r.get(RAM + 16), SUC_EOF | (8 << 12) | 16);
    assert_eq!(r.i2s.peek(INT_RAW), IN_DONE | IN_SUC_EOF);
    assert_eq!(r.i2s.peek(INT_ST), IN_SUC_EOF);
    assert_eq!(r.i2s.peek(IN_EOF_DES_ADDR), RAM + 16);
    assert!(irq.high());
    r.i2s.poke(INT_CLR, IN_SUC_EOF | IN_DONE);
    assert!(!irq.high());
    assert_eq!(r.i2s.peek(INT_RAW), 0);

    // The next frame finds the list used up.
    r.i2s.advance_to(96);
    assert_ne!(r.i2s.peek(INT_RAW) & IN_DSCR_EMPTY, 0);
    assert_ne!(r.i2s.peek(IN_LINK) & LINK_PARK, 0);
    // Without RX_START nothing is taken.
    r.i2s.poke(LC_CONF, IN_RST);
    r.i2s.poke(LC_CONF, 0);
    r.i2s.poke(INT_CLR, INT_MASK);
    r.i2s.poke(CONF, 0);
    r.i2s.advance_to(200);
    assert_eq!(r.i2s.peek(INT_RAW), 0);
}

#[test]
fn a_sample_left_over_waits_and_thirty_two_bit_mode_takes_one_a_word() {
    let r = rig(frame(2, 3, 1, 1), 8);
    r.arm(1, 64);
    r.camera(1, 0);
    // Period 4, v_blank 1: the frame begins at 4, its lines end at 7 and 11.
    r.i2s.advance_to(11);
    let w: Vec<u32> = (0..3).map(|i| r.get(RAM + 0x1000 + 4 * i)).collect();
    assert_eq!(
        w,
        [0x0000_0100, 0x0200_1000, 0x1100_1200],
        "D0 on input 8; the third sample pairs with the next line's first"
    );
    assert_eq!(r.get(RAM) & OWNER, OWNER, "RXEOF_NUM 0: no EOF");

    let r = rig(frame(1, 2, 1, 1), 0);
    r.arm(1, 64);
    r.camera(3, 2);
    r.i2s.advance_to(6);
    assert_eq!(r.get(RAM + 0x1000), 0);
    assert_eq!(r.get(RAM + 0x1004), 1);
    assert_eq!(r.get(RAM), SUC_EOF | (8 << 12) | 64);
}

#[test]
fn a_snapshot_round_trips_mid_frame() {
    let r = rig(frame(3, 3, 2, 2), 0);
    r.arm(1, 64);
    r.i2s.poke(INT_ENA, 0x1ff00);
    r.camera(1, 100);
    r.i2s.advance_to(10 + 3 + 5);
    let restored = rig(frame(1, 1, 1, 1), 0);
    snapshot_round_trip(&r.i2s, &restored.i2s, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.i2s.current_tick(), r.i2s.current_tick());
    assert_eq!(restored.i2s.next_event_tick(), r.i2s.next_event_tick());
    assert_eq!(restored.i2s.peek(INLINK_DSCR_BF0), RAM);
    assert_eq!(restored.i2s.peek(DATE), 0x0160_4201);
}

#[test]
fn a_board_captures_a_sensor_frame_into_ram() {
    use crate::bus::i2c::{Ack, Address, Direction, buses};
    use crate::core::clock::GlobalTime;

    let mut options = crate::machine::BuildOptions::new();
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    for s in crate::dev::esp32::schemas() {
        options.classes.insert(s);
    }
    options.classes.insert(crate::dev::camera::sensor::schema());
    crate::machine::builtin::bind(&mut options.bindings).unwrap();
    crate::dev::esp32::bind(&mut options.bindings).unwrap();
    crate::dev::camera::sensor::bind(&mut options.bindings).unwrap();
    let mut registry = crate::core::Registry::new();
    crate::machine::builtin::register(&mut registry).unwrap();
    crate::dev::esp32::register_classes(&mut registry).unwrap();
    crate::dev::camera::sensor::register(&mut registry).unwrap();
    let hosts = Arc::clone(&options.realize.hosts);

    let text = concat!(
        "machine \"m\" {\n",
        "  osc pclk = 2000000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object dram \"ram\" { size = 64K }\n",
        "  object i2s0 \"esp32.i2s\" { clock = pclk, space = mem }\n",
        "  object gc0308 \"camera.sensor\" { model = \"gc0308\", bus = \"sccb\" }\n",
        "  map mem 0x3ffb0000 size 64K = dram\n",
        "  map mem 0x3ff4f000 size 0x1000 = i2s0\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("t.machine", text, &registry, &options).expect("the board builds");
    let space = Arc::clone(machine.space("mem").expect("mem"));
    let w = |addr: u32, v: u32| {
        space
            .write(u64::from(addr), Width::U32, u64::from(v), MemAttrs::DEFAULT)
            .unwrap();
    };
    let rd = |addr: u32| -> u32 {
        space
            .read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
            .unwrap() as u32
    };

    // An 8×4 window, the test pattern, outputs enabled, over SCCB.
    let sccb = buses::open(&hosts, "sccb").unwrap();
    for regs in [
        &[0x46u8, 0x80, 0, 0, 0, 4, 0, 8][..],
        &[0x2e, 0x01],
        &[0x25, 0x0f],
    ] {
        assert_eq!(sccb.start(Address::Seven(0x21), Direction::Write), Ack::Ack);
        for b in regs {
            sccb.write(*b);
        }
        sccb.stop();
    }
    let samples: Vec<u32> = dvp::open(&hosts, "dvp0")
        .unwrap()
        .frame()
        .expect("the sensor streams")
        .lines
        .iter()
        .flatten()
        .map(|&s| u32::from(s))
        .collect();
    assert_eq!(samples.len(), 4 * 16);
    assert!(samples.iter().any(|&b| b != 0), "a picture, not a blank");
    let expected: Vec<u8> = samples
        .chunks(2)
        .flat_map(|p| ((p[0] << 16) | p[1]).to_le_bytes())
        .collect();

    let i2s = 0x3ff4_f000u32;
    for i in 0..2u32 {
        let at = RAM + 16 * i;
        w(at, OWNER | 100);
        w(at + 4, RAM + 0x1000 + 100 * i);
        w(at + 8, if i == 0 { at + 16 } else { 0 });
    }
    w(i2s + IN_LINK, LINK_START | (RAM & LINK_ADDR));
    w(i2s + INT_ENA, IN_SUC_EOF | IN_DSCR_EMPTY);
    w(
        i2s + FIFO_CONF,
        DSCR_EN | (1 << 20) | (1 << RX_FIFO_MOD_SHIFT),
    );
    w(i2s + RXEOF_NUM, 32);
    w(i2s + CONF, RX_START | (1 << 7));
    w(i2s + CONF2, LCD_EN | CAMERA_EN);

    // One blanking (112 lines of 16 + 106 PCLKs) and a frame, at 2 MHz.
    machine.run_for(GlobalTime::from_nanos(8_000_000)).unwrap();
    let mut got = alloc::vec![0u8; expected.len()];
    space
        .read_bytes(u64::from(RAM + 0x1000), &mut got, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(got, expected, "the frame, two samples a word");
    assert_eq!(rd(RAM), (100 << 12) | 100);
    assert_eq!(rd(RAM + 16), SUC_EOF | (28 << 12) | 100);
    assert_eq!(rd(i2s + INT_ST), IN_SUC_EOF);
    assert_eq!(rd(i2s + IN_EOF_DES_ADDR), RAM + 16);

    machine.run_for(GlobalTime::from_nanos(8_000_000)).unwrap();
    assert_ne!(rd(i2s + INT_ST) & IN_DSCR_EMPTY, 0);
}
