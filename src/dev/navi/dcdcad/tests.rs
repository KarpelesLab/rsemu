use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn part() -> Part {
    Part::new(2, [0x123, 0x456, 0x789, 0xabc, 0xdef, 0x001, 0x800, 0xfff])
}

fn frame(p: &Part, out: &[u8]) -> alloc::vec::Vec<u8> {
    p.select(true);
    let back = out
        .iter()
        .map(|b| p.transfer(u32::from(*b)) as u8)
        .collect();
    p.select(false);
    back
}

#[test]
fn the_version_comes_back_on_the_byte_after_its_command() {
    let p = part();
    assert_eq!(frame(&p, &[0x17, 0x00]), [0x00, 2]);
}

#[test]
fn the_polling_frame_reads_all_eight_channels_and_ends_with_the_version() {
    let p = part();
    let mut out = alloc::vec::Vec::new();
    for ch in 0x71..=0x78u8 {
        out.push(ch);
        out.push(0);
    }
    out.extend([0x17, 0x00]);
    let back = frame(&p, &out);
    // The driver's reading: (back[2i+1] << 8 | back[2i+2]) >> 4.
    let readings: alloc::vec::Vec<u16> = (0..8)
        .map(|i| ((u16::from(back[2 * i + 1]) << 8) | u16::from(back[2 * i + 2])) >> 4)
        .collect();
    assert_eq!(
        readings,
        [0x123, 0x456, 0x789, 0xabc, 0xdef, 0x001, 0x800, 0xfff]
    );
    assert_eq!(back[17], 2, "the version closes the frame");
}

#[test]
fn a_setting_byte_is_not_taken_for_a_command() {
    let p = part();
    // 0x17 as the setting's value must not queue a version.
    assert_eq!(frame(&p, &[0xfb, 0x17, 0x00]), [0, 0, 0]);
}

#[test]
fn a_snapshot_round_trips() {
    let d = Dcdcad {
        part: Arc::new(part()),
        bus: None,
    };
    d.part.select(true);
    d.part.transfer(0x71);
    let save = |d: &Dcdcad| {
        let mut shape = MachineShape::new();
        shape.add_device("dcdc", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("dcdc", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&d);
    let back = Dcdcad {
        part: Arc::new(part()),
        bus: None,
    };
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dcdc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = d.part.state.lock().clone();
    assert_eq!(*back.part.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
