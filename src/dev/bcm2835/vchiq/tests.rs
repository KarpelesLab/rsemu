//! The VideoCore end, driven from a test playing the ARM: slot memory laid
//! out as the SeedSigner OS kernel lays it out, messages posted the way it
//! posts them, and the answers read back.

use super::*;
use crate::core::space::RamStore;

const RAM: u64 = 4 << 20;
/// Slot zero, and the slot area after it.
const BASE: u64 = 0x10_0000;
const FRAGS: u64 = BASE + 0x41 * 0x1000;
/// The ARM's slots: 0x22 to 0x40.
const ARM_FIRST: u32 = 0x22;
/// A buffer the ARM receives a bulk transfer into, and its page list.
const BUF: u64 = 0x20_0000;
const LIST: u64 = 0x30_0000;

struct Arm {
    dev: Vchiq,
    space: Arc<AddressSpace>,
    /// The ARM's stream position, and how far it has read the VideoCore's.
    tx: u32,
    rx: u32,
}

fn w32(space: &AddressSpace, at: u64, v: u32) {
    space
        .write_bytes(at, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r32(space: &AddressSpace, at: u64) -> u32 {
    let mut b = [0u8; 4];
    space.read_bytes(at, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

fn regs(a: &Arm) -> Regs {
    Regs(Arc::clone(&a.dev.shared))
}

fn bell0(a: &Arm, debug: bool) -> u32 {
    let attrs = MemAttrs {
        debug,
        ..MemAttrs::DEFAULT
    };
    let mut b = [0u8; 4];
    regs(a).read(BELL0, &mut b, attrs).unwrap();
    u32::from_le_bytes(b)
}

/// A device on a fresh RAM, with slot zero as the kernel leaves it.
fn arm() -> Arm {
    let dev = Vchiq::new(&Props::new()).expect("valid");
    let space = Arc::new(AddressSpace::new("vcbus", 32));
    space
        .topology()
        .map(Region::ram("sdram", Arc::new(RamStore::new(RAM))), 0)
        .unwrap();
    dev.attach_space(&space);
    let s = &space;
    for (off, v) in [
        (0x00, MAGIC),
        (0x04, 0x0003_0008),
        (0x08, 0x508),
        (0x0c, 0x1000),
        (0x10, 128),
        (0x14, 64),
        (0x18, FRAGS as u32),
        (0x1c, 64),
    ] {
        w32(s, BASE + off, v);
    }
    let (m, sl) = (BASE + MASTER, BASE + SLAVE);
    w32(s, m + ST_SLOT_FIRST, 2);
    w32(s, m + ST_SLOT_LAST, 0x20);
    w32(s, m + 0x0c, 1);
    w32(s, sl + ST_SLOT_FIRST, ARM_FIRST);
    w32(s, sl + ST_SLOT_LAST, 0x40);
    w32(s, sl + 0x0c, 0x21);
    for ev in [ST_TRIGGER, ST_RECYCLE, ST_SYNC_TRIGGER] {
        w32(s, sl + ev + EV_ARMED, 1);
    }
    w32(s, sl + ST_SLOT_QUEUE_RECYCLE, 31);
    for i in 0..31 {
        w32(s, sl + ST_SLOT_QUEUE + 4 * i, ARM_FIRST + i as u32);
    }
    w32(s, sl + ST_INITIALISED, 1);
    Arm {
        dev,
        space,
        tx: 0,
        rx: 0,
    }
}

impl Arm {
    fn handoff(&self) -> u32 {
        self.dev.videocore().handoff(BASE as u32)
    }

    /// Post one message and ring.
    fn send(&mut self, id: u32, body: &[u8]) {
        let s = &self.space;
        let slot = r32(
            s,
            BASE + SLAVE + ST_SLOT_QUEUE + 4 * u64::from(self.tx / SLOT),
        );
        let at = BASE + u64::from(slot) * 0x1000 + u64::from(self.tx % SLOT);
        w32(s, at, id);
        w32(s, at + 4, body.len() as u32);
        s.write_bytes(at + 8, body, MemAttrs::DEFAULT).unwrap();
        self.tx += (8 + body.len() as u32 + 7) & !7;
        w32(s, BASE + SLAVE + ST_TX_POS, self.tx);
        w32(s, BASE + MASTER + ST_TRIGGER + EV_FIRED, 1);
        regs(self).write(BELL2, &[0; 4], MemAttrs::DEFAULT).unwrap();
    }

    /// Everything the VideoCore has written since last time, padding
    /// skipped.
    fn recv(&mut self) -> Vec<(u32, Vec<u8>)> {
        let s = &self.space;
        let tx = r32(s, BASE + MASTER + ST_TX_POS);
        let mut out = Vec::new();
        while self.rx != tx {
            let slot = r32(
                s,
                BASE + MASTER + ST_SLOT_QUEUE + 4 * u64::from(self.rx / SLOT),
            );
            let at = BASE + u64::from(slot) * 0x1000 + u64::from(self.rx % SLOT);
            let id = r32(s, at);
            let size = r32(s, at + 4);
            let mut body = vec![0u8; size as usize];
            s.read_bytes(at + 8, &mut body, MemAttrs::DEFAULT).unwrap();
            self.rx += (8 + size + 7) & !7;
            if id >> 24 != MSG_PADDING {
                out.push((id, body));
            }
        }
        out
    }

    /// Connect and open `fourcc` from ARM port `port`; the VideoCore's port.
    fn open(&mut self, fourcc: &[u8; 4], port: u32) -> Option<u32> {
        let mut body = u32::from_be_bytes(*fourcc).to_le_bytes().to_vec();
        body.extend_from_slice(&1u32.to_le_bytes());
        body.extend_from_slice(&0x000a_000fu32.to_le_bytes());
        self.send(msgid(MSG_OPEN, port, 0), &body);
        let replies = self.recv();
        let (id, _) = replies.last()?;
        (id >> 24 == MSG_OPENACK).then_some((id >> 12) & 0xfff)
    }

    /// One MMAL request and its reply's body.
    fn mmal(&mut self, vc: u32, worker: u32, args: &[u32]) -> Vec<u8> {
        let mut body = Vec::new();
        for v in [0x6c61_6d6d, worker, 0, 0x55, 0, 0].iter().chain(args) {
            body.extend_from_slice(&v.to_le_bytes());
        }
        self.send(msgid(MSG_DATA, 1, vc), &body);
        let mut replies = self.recv();
        assert_eq!(replies.len(), 1, "one reply to worker message {worker}");
        let (id, reply) = replies.remove(0);
        assert_eq!(id, msgid(MSG_DATA, vc, 1));
        assert_eq!(le(&reply, 4), worker, "the header comes back");
        assert_eq!(le(&reply, 12), 0x55, "the waiter comes back");
        reply
    }
}

fn le(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

#[test]
fn the_hand_off_brings_the_videocore_half_up_and_refuses_a_stranger() {
    let a = arm();
    assert_eq!(a.dev.videocore().handoff(0x1000), 1, "no slot zero there");
    assert_eq!(a.handoff(), 0);
    let m = BASE + MASTER;
    assert_eq!(r32(&a.space, m + ST_INITIALISED), 1);
    assert_eq!(r32(&a.space, m + ST_SLOT_QUEUE), 2);
    assert_eq!(r32(&a.space, m + ST_SLOT_QUEUE_RECYCLE), 31);
    assert_eq!(
        r32(&a.space, m + ST_TRIGGER + EV_ARMED),
        1,
        "armed, or the ARM never rings"
    );
}

#[test]
fn connect_open_and_refuse_with_the_doorbell_rung_each_time() {
    let mut a = arm();
    a.handoff();
    a.send(msgid(MSG_CONNECT, 0, 0), &[]);
    assert_eq!(a.recv(), vec![(msgid(MSG_CONNECT, 0, 0), Vec::new())]);
    assert_eq!(bell0(&a, true), BELL0_RUNG, "a debug read leaves it rung");
    assert!(a.dev.irq_asserted());
    assert_eq!(bell0(&a, false), BELL0_RUNG);
    assert_eq!(bell0(&a, false), 0, "a read answers it");
    assert_eq!(r32(&a.space, BASE + SLAVE + ST_TRIGGER + EV_FIRED), 1);

    assert_eq!(a.open(b"mmal", 1), Some(1));
    assert_eq!(a.open(b"DISP", 2), None, "refused with a close");
    let gcmd = a.open(b"GCMD", 2).expect("general commands");
    a.send(msgid(MSG_DATA, 2, gcmd), b"set_vll_dir /sd/vlls\0");
    assert_eq!(a.recv(), vec![(msgid(MSG_DATA, gcmd, 2), vec![0; 4])]);
    a.send(msgid(MSG_CLOSE, 2, gcmd), &[]);
    assert_eq!(a.recv(), vec![(msgid(MSG_CLOSE, gcmd, 2), Vec::new())]);
}

#[test]
fn camera_info_names_one_ov5647() {
    let mut a = arm();
    a.handoff();
    let vc = a.open(b"mmal", 1).unwrap();
    let v = a.mmal(vc, mmal::W_GET_VERSION, &[]);
    assert_eq!(v.len(), 40);
    let mut name = [0u32; 32];
    name[0] = u32::from_le_bytes(*b"came");
    name[1] = u32::from_le_bytes(*b"ra_i");
    name[2] = u32::from_le_bytes(*b"nfo\0");
    let mut args = vec![0];
    args.extend_from_slice(&name);
    args.push(1);
    let c = a.mmal(vc, mmal::W_COMPONENT_CREATE, &args);
    assert_eq!(le(&c, 24), 0, "created");
    let h = le(&c, 28);
    let mut get = vec![h, 0, mmal::P_CAMERA_INFO, 88];
    get.extend_from_slice(&[0; 20]);
    let old = a.mmal(vc, mmal::W_PORT_PARAMETER_GET, &get);
    assert_ne!(le(&old, 24), 0, "the old, shorter structure is refused");
    get[3] = 152;
    get.extend_from_slice(&[0; 16]);
    let info = a.mmal(vc, mmal::W_PORT_PARAMETER_GET, &get);
    assert_eq!(le(&info, 24), 0);
    assert_eq!(le(&info, 32), 152, "the parameter's size");
    assert_eq!(le(&info, 36), 1, "one camera");
    assert_eq!((le(&info, 48), le(&info, 52)), (2592, 1944));
    assert_eq!(&info[60..66], b"ov5647");
}

/// Create the camera, give its preview port an RGB24 format and one host
/// buffer, and enable both. Returns the VideoCore port and the buffer
/// message the ARM sent.
fn streaming_camera(a: &mut Arm, w: u32, h: u32) -> u32 {
    a.handoff();
    let vc = a.open(b"mmal", 1).unwrap();
    let mut args = vec![0];
    let mut name = [0u8; 128];
    name[..10].copy_from_slice(b"ril.camera");
    args.extend(
        name.chunks(4)
            .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])),
    );
    args.push(1);
    let c = a.mmal(vc, mmal::W_COMPONENT_CREATE, &args);
    let cam = le(&c, 28);
    assert_eq!((le(&c, 32), le(&c, 36)), (0, 3), "three outputs");
    // PORT_INFO_SET on output 0: the port (64 bytes), format, video format.
    let mut set = vec![cam, 3, 0];
    set.extend_from_slice(&[0; 16]);
    set[3 + 11] = 1; // buffer_num
    set[3 + 12] = w * h * 3; // buffer_size
    set.extend_from_slice(&[3, mmal::ENC_RGB24, 0, 0, 0, 0, 0, 0]);
    set.extend_from_slice(&[w, h, 0, 0, w, h, 10, 1, 1, 1, 0]);
    set.extend_from_slice(&[0; 32]);
    let info = a.mmal(vc, mmal::W_PORT_INFO_SET, &set);
    assert_eq!(le(&info, 24), 0, "RGB24 accepted");
    assert_eq!(a.mmal(vc, mmal::W_COMPONENT_ENABLE, &[cam])[24], 0);
    let mut enable = vec![cam, 1, 1];
    enable.extend_from_slice(&[0; 16]);
    assert_eq!(le(&a.mmal(vc, mmal::W_PORT_ACTION, &enable), 24), 0);
    // BUFFER_FROM_HOST: driver area, buffer header (alloc_size at 72).
    let mut buf = vec![0u8; 296];
    buf[..4].copy_from_slice(&0x6c61_6d6du32.to_le_bytes());
    buf[4..8].copy_from_slice(&mmal::W_BUFFER_FROM_HOST.to_le_bytes());
    buf[24..28].copy_from_slice(&0xc0ff_ee00u32.to_le_bytes()); // the client's magic
    buf[28..32].copy_from_slice(&cam.to_le_bytes());
    buf[32..36].copy_from_slice(&1u32.to_le_bytes());
    buf[72..76].copy_from_slice(&(w * h * 3).to_le_bytes());
    a.send(msgid(MSG_DATA, 1, vc), &buf);
    assert!(a.recv().is_empty(), "a buffer is kept, not answered");
    vc
}

#[test]
fn a_frame_reaches_the_host_through_a_bulk_transfer_with_its_fragments() {
    let mut a = arm();
    let (w, h) = (16u32, 8u32);
    let rgb: Vec<u8> = (0..w * h)
        .flat_map(|i| [i as u8, 0x80, 255 - i as u8])
        .collect();
    a.dev
        .shared
        .scene
        .show(Some(Image::rgb888(w, h, rgb.clone()).unwrap()));
    let vc = streaming_camera(&mut a, w, h);
    assert_eq!(
        a.dev.next_event_tick(),
        Some(100_000),
        "10 frames a second at 1 MHz"
    );
    a.dev.advance_to(100_000);
    assert_eq!(a.dev.frames(), 1);
    let replies = a.recv();
    assert_eq!(replies.len(), 1);
    let (id, msg) = &replies[0];
    assert_eq!(*id, msgid(MSG_DATA, vc, 1));
    assert_eq!(le(msg, 4), mmal::W_BUFFER_TO_HOST);
    assert_eq!(le(msg, 24), 0xc0ff_ee00, "the driver area comes back");
    let len = le(msg, 76);
    assert_eq!(len, w * h * 3);
    assert_eq!(le(msg, 88), 100_000, "pts in microseconds");
    // The ARM asks for it into a buffer 8 bytes into a page, so both edges
    // are partial cache lines: fragment 3.
    w32(&a.space, LIST, len);
    w32(&a.space, LIST + 4, (8 << 16) | (2 + 3));
    w32(&a.space, LIST + 8, BUF as u32);
    let mut req = (LIST as u32).to_le_bytes().to_vec();
    req.extend_from_slice(&len.to_le_bytes());
    a.send(msgid(MSG_BULK_RX, 1, vc), &req);
    assert_eq!(
        a.recv(),
        vec![(msgid(MSG_BULK_RX_DONE, vc, 1), len.to_le_bytes().to_vec())]
    );
    let mut got = vec![0u8; len as usize];
    a.space
        .read_bytes(BUF + 8, &mut got, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(got, rgb, "the scene, as RGB24");
    let frag = FRAGS + 3 * 64;
    let mut head = [0u8; 24];
    a.space
        .read_bytes(frag, &mut head, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(&head[..], &rgb[..24], "the head line's 24 bytes");
    let tail_len = (8 + len as usize) % 32;
    let mut tail = vec![0u8; tail_len];
    a.space
        .read_bytes(frag + 32, &mut tail, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(&tail[..], &rgb[rgb.len() - tail_len..]);
    // No buffer left, so the next frame is dropped and the clock goes on.
    a.dev.advance_to(200_000);
    assert!(a.recv().is_empty());
    assert_eq!(a.dev.next_event_tick(), Some(300_000));
}

#[test]
fn a_bulk_request_before_the_frame_is_answered_when_it_comes() {
    let mut a = arm();
    let vc = streaming_camera(&mut a, 16, 8);
    w32(&a.space, LIST, 384);
    w32(&a.space, LIST + 4, 0);
    w32(&a.space, LIST + 8, BUF as u32);
    let mut req = (LIST as u32).to_le_bytes().to_vec();
    req.extend_from_slice(&384u32.to_le_bytes());
    a.send(msgid(MSG_BULK_RX, 1, vc), &req);
    assert!(a.recv().is_empty());
    a.dev.advance_to(100_000);
    let replies = a.recv();
    assert_eq!(replies.len(), 2, "the buffer, then its bulk done");
    assert_eq!(replies[1].0, msgid(MSG_BULK_RX_DONE, vc, 1));
}

#[test]
fn a_debugger_cannot_ring_the_videocore() {
    let a = arm();
    let attrs = MemAttrs {
        debug: true,
        ..MemAttrs::DEFAULT
    };
    assert!(regs(&a).write(BELL2, &[0; 4], attrs).is_err());
}

fn snapshot(d: &Vchiq) -> Vec<u8> {
    use crate::core::state::{MachineShape, StateWriter};
    let mut shape = MachineShape::new();
    shape.add_device("vchiq", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut ch = wr.chunk("vchiq", CLASS_NAME, STATE_VERSION).unwrap();
        d.save(&mut ch).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn state_round_trips_mid_stream() {
    use crate::core::state::{Migrations, StateReader};
    let mut a = arm();
    a.dev
        .shared
        .scene
        .show(Some(Image::gray8(2, 2, vec![0, 85, 170, 255]).unwrap()));
    streaming_camera(&mut a, 16, 8);
    let bytes = snapshot(&a.dev);
    // Guest memory is the RAM's to snapshot, not this device's: copy it.
    let b = arm();
    let mut ram = vec![0u8; RAM as usize];
    a.space.read_bytes(0, &mut ram, MemAttrs::DEFAULT).unwrap();
    b.space.write_bytes(0, &ram, MemAttrs::DEFAULT).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("vchiq", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    b.dev.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&b.dev), bytes);
    assert_eq!(b.dev.next_event_tick(), a.dev.next_event_tick());
    assert!(b.dev.shared.scene.image().is_some(), "the scene came back");
    // Both go on to the same frame.
    a.dev.advance_to(100_000);
    b.dev.advance_to(100_000);
    assert_eq!(a.recv().len(), 1);
    assert_eq!(snapshot(&a.dev), snapshot(&b.dev));
}
