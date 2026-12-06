use super::*;

fn w(g: &Gpio, off: u64, v: u32) {
    g.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(g: &Gpio, off: u64) -> u32 {
    let mut b = [0u8; 4];
    g.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn undriven_inputs_read_the_pulls_and_outputs_read_their_latch() {
    let g = Gpio::with_pull(0x0000_00f0);
    assert_eq!(r(&g, INDT), 0xf0);
    w(&g, INOUTSEL, 0x1);
    w(&g, OUTDT, 0x1);
    assert_eq!(r(&g, INDT), 0xf1);
}

#[test]
fn a_falling_edge_latches_until_cleared_and_masking_gates_the_irq() {
    let g = Gpio::with_pull(1 << 28);
    w(&g, IOINTSEL, 1 << 28);
    w(&g, EDGLEVEL, 1 << 28);
    w(&g, POSNEG, 1 << 28); // falling
    w(&g, MSKCLR, 1 << 28);
    assert!(!g.irq_asserted());
    g.set_input(28, false);
    assert_eq!(r(&g, INTDT), 1 << 28);
    assert!(g.irq_asserted());
    g.set_input(28, true);
    assert!(g.irq_asserted(), "an edge stays latched");
    w(&g, INTCLR, 1 << 28);
    assert!(!g.irq_asserted());
    g.set_input(28, false);
    w(&g, INTMSK, !(1 << 28));
    assert!(!g.irq_asserted(), "masked");
    assert_eq!(r(&g, INTMSK), 0, "reads back as the enabled set");
    assert_eq!(r(&g, INTDT), 1 << 28, "but still detected");
}

#[test]
fn a_level_interrupt_follows_the_pin() {
    let g = Gpio::with_pull(0);
    w(&g, IOINTSEL, 1);
    w(&g, MSKCLR, 1);
    assert!(!g.irq_asserted());
    g.set_input(0, true);
    assert!(g.irq_asserted());
    g.set_input(0, false);
    assert!(!g.irq_asserted());
}

#[test]
fn state_round_trips() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let g = Gpio::with_pull(0x5);
    w(&g, INOUTSEL, 0xf0);
    w(&g, OUTDT, 0x30);
    g.set_input(1, true);
    let save = |d: &Gpio| {
        let mut shape = MachineShape::new();
        shape.add_device("g", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("g", CLASS_NAME, STATE_VERSION).unwrap();
            d.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&g);
    let other = Gpio::with_pull(0x5);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("g", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(r(&other, INDT), r(&g, INDT));
}
