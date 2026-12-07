use alloc::sync::Arc;
use alloc::vec::Vec;

use super::*;
use crate::core::space::{AddressSpace, RamStore};
use crate::core::value::Width;
use crate::dev::camera::dvp::{CameraSensor, DvpFrame, DvpTiming};
use crate::dev::esp32::dmadesc::{OWNER, SUC_EOF};
use crate::dev::esp32::gdma::{self, Gdma, reg};
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

const RAM: u32 = 0x3fc8_8000;

/// A sensor that always drives the same frame.
#[derive(Debug)]
struct Fixed(Arc<DvpFrame>);

impl CameraSensor for Fixed {
    fn frame(&self) -> Option<Arc<DvpFrame>> {
        Some(Arc::clone(&self.0))
    }
}

/// `lines` lines of `samples` samples, `h`/`v` blanking.
fn frame(lines: usize, samples: usize, h: u32, v: u32) -> Arc<DvpFrame> {
    let lines = (0..lines)
        .map(|l| (0..samples).map(|s| (0x101 * l + s) as u16).collect())
        .collect();
    Arc::new(DvpFrame::new(DvpTiming::new(h, v), 8, lines, false))
}

struct Rig {
    cam: LcdCam,
    gdma: Gdma,
    space: Arc<AddressSpace>,
}

/// RAM at `RAM`, a GDMA mastering it, an LCD_CAM on a sensor driving `f`.
fn rig(f: Arc<DvpFrame>) -> Rig {
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    space
        .topology()
        .map(Region::ram("ram", ram), u64::from(RAM))
        .unwrap();
    let link = Arc::new(GdmaLink::new());
    let gdma = Gdma::with_link(Arc::clone(&link));
    gdma.attach_space(&space);
    gdma.plug();
    let port = Arc::new(DvpPort::new());
    port.plug(Arc::new(Fixed(f)));
    Rig {
        cam: LcdCam::with_parts(port, link),
        gdma,
        space,
    }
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

    fn bytes(&self, addr: u32, n: usize) -> Vec<u8> {
        let mut v = alloc::vec![0u8; n];
        self.space
            .read_bytes(u64::from(addr), &mut v, MemAttrs::DEFAULT)
            .unwrap();
        v
    }

    /// `count` receive descriptors of `size` bytes from `RAM`, buffers from
    /// `RAM + 0x1000`, on GDMA receive channel 0 connected to LCD_CAM.
    fn arm(&self, count: u32, size: u32) {
        for i in 0..count {
            let at = RAM + 16 * i;
            let next = if i + 1 == count { 0 } else { at + 16 };
            self.put(at, OWNER | size);
            self.put(at + 4, RAM + 0x1000 + i * size);
            self.put(at + 8, next);
        }
        self.gdma
            .poke(reg(0, 0x48), u32::from(Peripheral::LCD_CAM.0));
        self.gdma.poke(reg(0, 0x20), (1 << 22) | (RAM & 0xf_ffff));
    }
}

#[test]
fn a_frame_lands_in_memory_through_the_gdma_with_vsync_and_eof() {
    // Two lines of six samples, h_blank 4 (period 10), v_blank 3.
    let r = rig(frame(2, 6, 4, 3));
    let irq = Probe::new();
    r.cam.connect("irq", probe_wire(&irq)).unwrap();
    r.cam.announce("");
    r.arm(2, 8);
    r.gdma.poke(reg(0, 0x10), gdma::IN_SUC_EOF);
    r.cam.poke(LC_DMA_INT_ENA, CAM_VSYNC_INT);
    r.cam.poke(CAM_CTRL, CAM_VS_EOF_EN | CAM_UPDATE);
    assert_eq!(r.cam.peek(CAM_CTRL) & CAM_UPDATE, 0, "self-clearing");
    r.cam.poke(CAM_CTRL1, CAM_START);
    // The first frame begins after one blanking: 3 lines of 10.
    r.cam.advance_to(30 + 6 - 1);
    assert_eq!(r.get(RAM), OWNER | 8, "nothing yet");
    r.cam.advance_to(30 + 6);
    assert_eq!(r.bytes(RAM + 0x1000, 6), [0, 1, 2, 3, 4, 5]);
    assert_eq!(r.cam.peek(LC_DMA_INT_RAW), 0);
    r.cam.advance_to(30 + 16);
    assert_eq!(
        r.cam.peek(LC_DMA_INT_RAW),
        CAM_VSYNC_INT,
        "VSYNC with the last line"
    );
    assert!(irq.high());
    assert_eq!(
        r.bytes(RAM + 0x1000, 12),
        [0, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 6],
        "line 1's samples are 0x101 + s, of which D[7:0]"
    );
    assert_eq!(r.get(RAM), (8 << 12) | 8);
    assert_eq!(r.get(RAM + 16), SUC_EOF | (4 << 12) | 8);
    assert_eq!(r.gdma.peek(reg(0, 0x08)), gdma::IN_DONE | gdma::IN_SUC_EOF);
    assert_eq!(r.gdma.peek(reg(0, 0x28)), RAM + 16);

    r.cam.poke(LC_DMA_INT_CLR, CAM_VSYNC_INT);
    assert!(!irq.high());
    // The next frame, 50 PCLKs after the first, finds no descriptor left.
    r.cam.advance_to(30 + 50 + 16);
    assert_eq!(r.cam.peek(LC_DMA_INT_RAW), CAM_VSYNC_INT);
    assert_ne!(r.gdma.peek(reg(0, 0x08)) & gdma::IN_DSCR_EMPTY, 0);
    // Stopping drops the frame in progress and the events.
    r.cam.poke(CAM_CTRL1, 0);
    r.cam.poke(LC_DMA_INT_CLR, 0xf);
    r.cam.advance_to(1000);
    assert_eq!(r.cam.peek(LC_DMA_INT_RAW), 0);
}

#[test]
fn sixteen_bit_mode_byte_and_bit_order_and_the_byte_count_eof() {
    let samples = alloc::vec![alloc::vec![0x1234u16, 0x80c1]];
    let f = Arc::new(DvpFrame::new(DvpTiming::new(2, 1), 8, samples, false));
    let r = rig(f);
    r.arm(4, 3);
    // REC_DATA_BYTELEN = 2: an EOF every three bytes.
    r.cam
        .poke(CAM_CTRL1, CAM_START | CAM_2BYTE_EN | CAM_RESET | 2);
    assert_eq!(r.cam.peek(CAM_CTRL1) & CAM_RESET, 0, "write-only");
    r.cam.advance_to(4 + 2);
    assert_eq!(r.bytes(RAM + 0x1000, 4), [0x34, 0x12, 0xc1, 0x80]);
    assert_eq!(r.get(RAM), SUC_EOF | (3 << 12) | 3, "three bytes, then EOF");
    assert_eq!(
        r.get(RAM + 16) & OWNER,
        OWNER,
        "one byte in, still the GDMA's"
    );

    r.cam.poke(
        CAM_CTRL,
        CAM_BYTE_ORDER | CAM_BIT_ORDER | CAM_LINE_INT_EN | CAM_VS_EOF_EN,
    );
    r.cam.poke(LC_DMA_INT_ENA, CAM_HS_INT);
    r.cam.advance_to(12 + 2);
    // {B1,B0} = 0x1234 → B1', B0' = 0x48, 0x2c; 0x80c1 → 0x01, 0x83.
    assert_eq!(r.bytes(RAM + 0x1000 + 3, 5), [0x80, 0x48, 0x2c, 0x01, 0x83]);
    assert_eq!(r.get(RAM + 16), (3 << 12) | 3, "filled, no EOF in it");
    assert_eq!(r.get(RAM + 32), SUC_EOF | (2 << 12) | 3, "VSYNC closes it");
    assert_eq!(
        r.cam.peek(LC_DMA_INT_ST),
        CAM_HS_INT,
        "one line, LINE_INT_NUM 0"
    );
}

#[test]
fn a_snapshot_round_trips_mid_frame() {
    let r = rig(frame(3, 4, 2, 2));
    r.arm(1, 64);
    r.cam.poke(LC_DMA_INT_ENA, 0xf);
    r.cam.poke(CAM_CTRL, CAM_VS_EOF_EN);
    r.cam.poke(CAM_CTRL1, CAM_START);
    r.cam.advance_to(12 + 6 + 4);
    let restored = rig(frame(1, 1, 1, 1));
    snapshot_round_trip(&r.cam, &restored.cam, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.cam.current_tick(), r.cam.current_tick());
    assert_eq!(restored.cam.next_event_tick(), r.cam.next_event_tick());
    assert_eq!(restored.cam.peek(LC_REG_DATE), 0x0200_3020);
    assert_eq!(restored.cam.peek(LCD_MISC), 0x22);
}

#[test]
fn a_board_captures_a_sensor_frame_into_ram() {
    use crate::bus::i2c::{Address, Direction, buses};
    use crate::core::clock::GlobalTime;
    use crate::dev::camera::{Image, scene};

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
        "  osc pclk = 1000000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sram \"ram\" { size = 64K }\n",
        "  object dma \"esp32s3.gdma\" { space = mem }\n",
        "  object cam \"esp32s3.lcd-cam\" { clock = pclk }\n",
        "  object gc0308 \"camera.sensor\" { model = \"gc0308\", bus = \"sccb\" }\n",
        "  map mem 0x3fc88000 size 64K = sram\n",
        "  map mem 0x6003f000 size 0x1000 = dma\n",
        "  map mem 0x60041000 size 0x1000 = cam\n",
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

    // A 16×8 window of the GC0308's default YUYV, outputs enabled, over SCCB.
    let sccb = buses::open(&hosts, "sccb").unwrap();
    for regs in [&[0x46u8, 0x80, 0, 0, 0, 8, 0, 16][..], &[0x25, 0x0f]] {
        assert_eq!(
            sccb.start(Address::Seven(0x21), Direction::Write),
            crate::bus::i2c::Ack::Ack
        );
        for b in regs {
            sccb.write(*b);
        }
        sccb.stop();
    }
    let grey: Vec<u8> = (0..64).map(|i| (i * 4) as u8).collect();
    scene::open(&hosts, "camera")
        .unwrap()
        .show(Some(Image::gray8(8, 8, grey).unwrap()));
    let expected: Vec<u8> = dvp::open(&hosts, "dvp0")
        .unwrap()
        .frame()
        .expect("the sensor streams")
        .lines
        .iter()
        .flatten()
        .map(|&s| s as u8)
        .collect();
    assert_eq!(expected.len(), 8 * 32);
    assert!(expected.iter().any(|&b| b != 0), "a picture, not a blank");

    // Two receive descriptors of 200 bytes on GDMA RX channel 1.
    let (gdma, cam) = (0x6003_f000u32, 0x6004_1000u32);
    for i in 0..2u32 {
        let at = RAM + 16 * i;
        w(at, OWNER | 200);
        w(at + 4, RAM + 0x1000 + 200 * i);
        w(at + 8, if i == 0 { at + 16 } else { 0 });
    }
    w(gdma + reg(1, 0x48), 5);
    w(gdma + reg(1, 0x10), gdma::IN_SUC_EOF | gdma::IN_DSCR_EMPTY);
    w(gdma + reg(1, 0x20), (1 << 22) | (RAM & 0xf_ffff));
    w(cam + LC_DMA_INT_ENA, CAM_VSYNC_INT);
    w(cam + CAM_CTRL, CAM_VS_EOF_EN | CAM_UPDATE);
    w(cam + CAM_CTRL1, CAM_START);

    // One blanking (112 lines of 32 + 106 PCLKs) and a frame: ~17 ms.
    machine.run_for(GlobalTime::from_nanos(20_000_000)).unwrap();
    let mut got = alloc::vec![0u8; expected.len()];
    space
        .read_bytes(u64::from(RAM + 0x1000), &mut got, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(got, expected, "the frame, byte for byte");
    assert_eq!(rd(RAM), (200 << 12) | 200);
    assert_eq!(rd(RAM + 16), SUC_EOF | (56 << 12) | 200);
    assert_eq!(rd(gdma + reg(1, 0x08)), gdma::IN_DONE | gdma::IN_SUC_EOF);
    assert_eq!(rd(gdma + reg(1, 0x28)), RAM + 16);
    assert_eq!(rd(cam + LC_DMA_INT_ST), CAM_VSYNC_INT);

    // The second frame has nowhere to go.
    machine.run_for(GlobalTime::from_nanos(20_000_000)).unwrap();
    assert_ne!(rd(gdma + reg(1, 0x0c)) & gdma::IN_DSCR_EMPTY, 0);
}
