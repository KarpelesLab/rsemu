use super::*;

fn w(c: &Cm, off: u64, v: u32) {
    c.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(c: &Cm, off: u64) -> u32 {
    let mut b = [0u8; 4];
    c.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn a_write_without_the_password_is_ignored_and_the_password_reads_zero() {
    let c = Cm::new(&Props::new()).unwrap();
    w(&c, 0x74, 0x0001_2000);
    assert_eq!(r(&c, 0x74), 0);
    w(&c, 0x74, PASSWORD | 0x0001_2000);
    assert_eq!(r(&c, 0x74), 0x0001_2000);
}

#[test]
fn busy_follows_enab_and_kill_stops_the_generator() {
    let c = Cm::new(&Props::new()).unwrap();
    w(&c, 0x70, PASSWORD | ENAB | 1);
    assert_eq!(r(&c, 0x70), ENAB | BUSY | 1);
    w(&c, 0x70, PASSWORD | 1);
    assert_eq!(r(&c, 0x70) & BUSY, 0, "disabled: BUSY falls");
    w(&c, 0x98, PASSWORD | ENAB | 6);
    assert_ne!(r(&c, 0x98) & BUSY, 0, "the PCM pair has the same layout");
    w(&c, 0x98, PASSWORD | ENAB | KILL | 6);
    assert_eq!(r(&c, 0x98) & (BUSY | ENAB), 0);
    // A divisor register never grows a BUSY bit.
    w(&c, 0x74, PASSWORD | BUSY | ENAB);
    assert_eq!(r(&c, 0x74), BUSY | ENAB);
}

#[test]
fn every_pll_reads_locked_and_the_a2w_block_is_storage() {
    let c = Cm::new(&Props::new()).unwrap();
    assert_eq!(r(&c, LOCK) & LOCKED, LOCKED);
    w(&c, 0x1104, PASSWORD | 0x21034);
    assert_eq!(r(&c, 0x1104), 0x21034);
    // An A2W word at a control-register-shaped offset is not one.
    w(&c, 0x1100, PASSWORD | ENAB);
    assert_eq!(r(&c, 0x1100), ENAB);
}

#[test]
fn the_vpu_clock_comes_out_of_reset_running_off_the_oscillator() {
    let c = Cm::new(&Props::new()).unwrap();
    assert_eq!(r(&c, VPU_CTL), SRC_OSCILLATOR | ENAB | BUSY);
    assert_eq!(r(&c, VPU_DIV) >> 12, 1, "DIVI = 1");
    w(&c, VPU_CTL, PASSWORD);
    c.reset(ResetKind::Cold);
    assert_eq!(r(&c, VPU_CTL), SRC_OSCILLATOR | ENAB | BUSY, "and again");
}

#[test]
fn a_debug_write_is_refused() {
    let c = Cm::new(&Props::new()).unwrap();
    let attrs = MemAttrs {
        debug: true,
        ..MemAttrs::DEFAULT
    };
    assert!(
        c.regs
            .write(0x70, &(PASSWORD | ENAB).to_le_bytes(), attrs)
            .is_err()
    );
}

#[test]
fn state_round_trips() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let save = |d: &Cm| {
        let mut shape = MachineShape::new();
        shape.add_device("cm", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut ch = wr.chunk("cm", CLASS_NAME, STATE_VERSION).unwrap();
            d.save(&mut ch).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let c = Cm::new(&Props::new()).unwrap();
    w(&c, 0x70, PASSWORD | ENAB | 5);
    w(&c, 0x104, PASSWORD | 0x1234);
    let bytes = save(&c);
    let other = Cm::new(&Props::new()).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cm", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(r(&other, 0x104), 0x1234);
}
