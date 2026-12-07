use super::*;

fn rcc() -> RccF0 {
    RccF0::new(&Props::new()).unwrap()
}

fn poke(r: &RccF0, off: u64, v: u32) {
    r.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn peek(r: &RccF0, off: u64) -> u32 {
    let mut b = [0u8; 4];
    r.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn out_of_reset_it_runs_on_hsi() {
    let r = rcc();
    assert_eq!(peek(&r, 0x00) & 3, 3);
    assert_eq!(r.rates(), [8_000_000; 4]);
    assert_eq!(peek(&r, 0x14), 0x14);
}

#[test]
fn hsi48_and_the_pll_switch_in() {
    let r = rcc();
    poke(&r, 0x34, 1 << 16);
    assert_ne!(peek(&r, 0x34) & (1 << 17), 0);
    poke(&r, 0x04, 3);
    assert_eq!(peek(&r, 0x04) & 0xc, 0xc);
    assert_eq!(r.rates()[0], 48_000_000);
    // HSI/2 × 12 = 48 MHz through the PLL, PCLK /2 and timers ×2.
    poke(&r, 0x04, (10 << 18) | (4 << 8));
    poke(&r, 0x00, 0x83 | (1 << 24));
    poke(&r, 0x04, (10 << 18) | (4 << 8) | 2);
    assert_eq!(r.rates(), [48_000_000, 48_000_000, 24_000_000, 48_000_000]);
}

#[test]
fn hse_never_comes_ready_without_a_crystal() {
    let r = rcc();
    poke(&r, 0x00, 0x83 | (1 << 16));
    assert_eq!(peek(&r, 0x00) & (1 << 17), 0);
    poke(&r, 0x04, 1);
    assert_eq!(peek(&r, 0x04) & 0xc, 0);
}

#[test]
fn rmvf_clears_the_reset_flags_and_a_warm_reset_keeps_them() {
    let r = rcc();
    assert_eq!(
        peek(&r, 0x24) >> 24,
        0x0c,
        "PORRSTF and PINRSTF at power-on"
    );
    r.regs.flag(28);
    r.reset(ResetKind::Warm);
    // SFTRSTF and PINRSTF latched, PORRSTF kept: only RMVF clears them.
    assert_eq!(peek(&r, 0x24) >> 24, 0x1c);
    r.reset(ResetKind::Cold);
    assert_eq!(peek(&r, 0x24) >> 24, 0x0c);
    r.regs.flag(29);
    poke(&r, 0x24, 1 << 24);
    assert_eq!(peek(&r, 0x24) >> 24, 0);
}

#[test]
fn a_debug_read_changes_nothing() {
    let r = rcc();
    let mut b = [0u8; 4];
    r.regs.read(0x00, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(b), 0x83);
    assert!(r.regs.write(0x00, &b, MemAttrs::DEBUG).is_err());
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let saved = rcc();
    poke(&saved, 0x34, 1 << 16);
    poke(&saved, 0x04, 3 | (4 << 8));
    poke(&saved, 0x18, 1 << 14);
    let class = saved.class();
    let mut shape = MachineShape::new();
    shape.add_device("dev", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = rcc();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dev", class.name, class.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    for off in (0..REGISTER_BYTES).step_by(4) {
        assert_eq!(peek(&saved, off), peek(&restored, off), "{off:#x}");
    }
    assert_eq!(saved.rates(), restored.rates());
}
