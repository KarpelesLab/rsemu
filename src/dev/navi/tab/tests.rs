use super::*;
use crate::bus::uart::{Side, UartLink};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::host::chardev::CharDevice;

fn tab() -> (Tab, Arc<crate::bus::uart::LinkEnd>) {
    let link = Arc::new(UartLink::new());
    let t = Tab::on(Arc::clone(&link), 1);
    link.respond_on_b(Arc::clone(&t.shared) as Arc<dyn Responder>);
    (t, link.end(Side::A))
}

/// Clock `bytes` out of the SoC's end and collect what came back.
fn clock(soc: &crate::bus::uart::LinkEnd, bytes: &[u8]) -> Vec<u8> {
    assert_eq!(soc.write(bytes), bytes.len());
    let mut back = alloc::vec![0u8; bytes.len()];
    assert_eq!(soc.read(&mut back), bytes.len());
    back
}

#[test]
fn a_write_is_acknowledged() {
    let (_t, soc) = tab();
    let frame = [0x0c, 0x04, 0x04, 0xec];
    let back = clock(&soc, &[&frame[..], &[0xff]].concat());
    assert_eq!(back[4], ACK, "the trailing clock reads the acknowledge");
}

#[test]
fn with_nothing_to_send_a_read_says_so() {
    let (_t, soc) = tab();
    assert_eq!(clock(&soc, &[READ, 0xff])[1], NOTHING);
}

#[test]
fn a_key_is_read_as_a_checksummed_bitmap_and_taken() {
    let (t, soc) = tab();
    t.key(key("audio").unwrap(), true);
    t.advance(REQ_PERIOD_TICKS);
    assert!(t.shared.state.lock().req, "data ready");
    let head = clock(&soc, &[READ, 0xff, 0xff]);
    assert_eq!(&head[1..], [FRAME, (PANEL_LEN + 3) as u8]);
    let rest = clock(&soc, &alloc::vec![0xff; PANEL_LEN + 1]);
    let mut frame = alloc::vec![FRAME, (PANEL_LEN + 3) as u8];
    frame.extend_from_slice(&rest);
    assert_eq!(frame[2], OP_PANEL);
    assert_eq!(
        frame[2 + 8],
        1 << 6,
        "AUDIO: the key manager's byte 9, bit 6"
    );
    assert_eq!(
        frame.iter().fold(0u8, |a, b| a.wrapping_add(*b)),
        0,
        "sums to zero"
    );
    clock(&soc, &[TAKEN]);
    assert!(t.shared.state.lock().queue.is_empty());
    assert_eq!(clock(&soc, &[READ, 0xff])[1], NOTHING);
}

#[test]
fn a_nak_sends_the_frame_again() {
    let (t, soc) = tab();
    t.key(key("seek-up").unwrap(), true);
    let first = clock(&soc, &[READ, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]);
    clock(&soc, &[AGAIN]);
    let again = clock(&soc, &[READ, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]);
    assert_eq!(first, again);
    assert_eq!(first[3], OP_STEER);
    assert_eq!(
        first[4],
        1 << 3,
        "SEEK up: the key manager's byte 2, bit 3, of 0x1D"
    );
}

#[test]
fn each_byte_gets_an_answer_pulse() {
    let (t, soc) = tab();
    clock(&soc, &[0x0c]);
    t.advance(1);
    assert!(t.shared.state.lock().ans, "raised the slice after the byte");
    t.advance(1);
    assert!(!t.shared.state.lock().ans, "and lowered the next");
}

#[test]
fn a_snapshot_round_trips() {
    let (t, soc) = tab();
    t.key(key("setup").unwrap(), true);
    t.key(key("setup").unwrap(), false);
    clock(&soc, &[READ, 0xff, 0xff]);
    t.advance(3);
    let save = |t: &Tab| {
        let mut shape = MachineShape::new();
        shape.add_device("tab", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("tab", CLASS.name, CLASS.version).unwrap();
            t.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&t);
    let (back, _) = tab();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tab", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.shared.state.lock().clone();
    assert_eq!(restored, *t.shared.state.lock());
    assert_eq!(save(&back), bytes);
}
