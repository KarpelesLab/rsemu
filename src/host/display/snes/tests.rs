use super::*;

#[test]
fn rgb555_replicates_its_top_bits() {
    assert_eq!(snes_rgb(0x7FFF), [0xFF, 0xFF, 0xFF]);
    assert_eq!(snes_rgb(0), [0, 0, 0]);
    assert_eq!(snes_rgb(0x001F), [0xFF, 0, 0]);
    assert_eq!(snes_rgb(0x7C00), [0, 0, 0xFF]);
    assert_eq!(snes_rgb(16 << 5), [0, 0x84, 0]);
}

#[test]
fn a_scanout_reports_the_completed_frame_and_its_period() {
    let ppu = Arc::new(SnesPpu::default());
    ppu.with_engine(|e| {
        e.cgram[0] = 0x001F;
        e.r.inidisp = 0x0F;
    });
    // Through the first frame's vblank.
    ppu.advance_by(230 * 1364);
    let s = SnesScanout::new(Arc::clone(&ppu));
    let info = s.info();
    assert_eq!((info.width, info.height), (256, 224));
    assert_eq!(s.frame_counter(), 1);
    let mut surface = Surface::new(PixelFormat::RGBA8888, 1, 1);
    assert_eq!(s.capture(&mut surface), 1);
    assert_eq!(surface.get(0, 0), Some([0xFF, 0, 0]));
    assert_eq!(surface.get(255, 223), Some([0xFF, 0, 0]));
    // 262 × 1364 / (236 250 000 / 11) s ≈ 16.64 ms.
    assert_eq!(s.frame_period_ns(), 16_639_356);
    assert_ne!(frame_hash(&ppu), 0);
}
