use super::*;

#[test]
fn binned_scenes_round_trip() {
    let scenes = Scenes::sample();
    let mut bytes = Vec::new();
    scenes.save(&mut bytes).unwrap();
    let mut r = crate::core::state::ChunkReader::new(&bytes);
    assert_eq!(Scenes::load(&mut r).unwrap(), scenes);
    r.end().unwrap();
}

#[test]
fn a_triangle_naming_a_missing_bank_is_refused() {
    let mut scenes = Scenes::sample();
    scenes.0.get_mut(&0x1000).unwrap().banks.pop();
    let mut bytes = Vec::new();
    scenes.save(&mut bytes).unwrap();
    let mut r = crate::core::state::ChunkReader::new(&bytes);
    assert!(Scenes::load(&mut r).is_err());
}

#[test]
fn a_stream_link_wraps_to_the_buffer_start() {
    assert_eq!(stream_link(0x0445_5800), 0x1115_6000);
}

#[test]
fn pds_pointers_resolve_into_the_pds_heap() {
    // A vertex-side stream word, and a pixel state word whose bits 27:24
    // are not part of the address.
    assert_eq!(pds_address(0x4f24_0e00), 0xf240_e000);
    assert_eq!(pds_address(0x1703_c80c), 0xf03c_80c0);
    assert_eq!(pds_address(0x0f01_c618), 0xf01c_6180);
}

fn block(words: &[u32]) -> [u32; 32] {
    let mut w = [0; 32];
    w[..words.len()].copy_from_slice(words);
    w
}

#[test]
fn state_blocks_place_the_pixel_program_by_their_header() {
    // The four header forms the UI sends, as captured.
    let full = block(&[
        0xdfc3,
        0x01d0_0200,
        0xf000,
        0x0f03_c800,
        0x0801_e000,
        0x1703_c802,
        0x8000_0018,
        0xe,
        0x43c8_0000,
        0x43c8_0000,
        0x4370_0000,
        0xc370_0000,
        0x3f00_0000,
        0x3f00_0000,
    ]);
    let b = StateBlock::parse(&full).expect("a state block");
    assert_eq!(b.pixel_pds, 0x1703_c802);
    assert_eq!(b.viewport, Some([400.0, 400.0, 240.0, -240.0, 0.5, 0.5]));
    let no_vp = block(&[
        0xd4c3,
        0x01d0_0200,
        0xf000,
        0x0f03_c800,
        0x0801_e000,
        0x0f01_c618,
    ]);
    assert_eq!(
        StateBlock::parse(&no_vp).map(|b| (b.pixel_pds, b.viewport)),
        Some((0x0f01_c618, None))
    );
    let short = block(&[0xc440, 0x0f03_c800, 0x0801_e000, 0x1703_c81e, 0x0c00_1000]);
    assert_eq!(
        StateBlock::parse(&short).map(|b| b.pixel_pds),
        Some(0x1703_c81e)
    );
    let shortest = block(&[0x40, 0x0f03_c800, 0x0801_e000, 0x1703_c82a]);
    assert_eq!(
        StateBlock::parse(&shortest).map(|b| b.pixel_pds),
        Some(0x1703_c82a)
    );
    // The control words the same helpers emit are not state blocks.
    assert_eq!(StateBlock::parse(&block(&[0x800])), None);
    assert_eq!(StateBlock::parse(&block(&[0x2000, 0x0018_000e])), None);
}

#[test]
fn texture_words_give_layout_size_and_stride() {
    // A strided 8-bit staging source: v = 88 is a 356-byte row.
    let t = Texture::decode([0x0016_0000, 0xc016_0020, 0x0010_2de4, 0]);
    assert_eq!(t.surface.layout, Layout::Strided);
    assert_eq!((t.surface.bytes, t.surface.stride), (1, 356));
    assert_eq!((t.width, t.height), (0x161, 0x21));
    // 4096 bytes, the high stride bits.
    assert_eq!(
        Texture::decode([0x00fe_0e00, 0xc0ff_f006, 0, 0])
            .surface
            .stride,
        4096
    );
    // A tiled 32-bit texture: rows of tiles the width rounded up to 32.
    let t = Texture::decode([0x03fe_0090, 0x8c01_f011, 0x1191_a000, 0]);
    assert_eq!((t.surface.layout, t.surface.bytes), (Layout::Tiled, 4));
    assert_eq!((t.width, t.height, t.surface.stride), (32, 18, 32));
    // A twiddled 8-bit atlas, log2 sizes.
    let t = Texture::decode([0x03fe_0090, 0x0008_0006, 0x1191_6000, 0xe000_0000]);
    assert_eq!(
        (t.surface.layout, t.width, t.height, t.surface.bytes),
        (Layout::Twiddled, 256, 64, 1)
    );
}

#[test]
fn pixel_back_end_words_give_the_destination() {
    // The UI's display buffer: 32 bits, strided, 800 pixels a row.
    let t = Target::from_pbe([[0x0011_0000, 0x1079_7800], [0x18f, 0], [0, 0x001d_f31f]]);
    assert_eq!(
        (t.surface.bytes, t.surface.stride, t.surface.layout),
        (4, 800, Layout::Strided)
    );
    assert_eq!((t.x0, t.y0, t.x1, t.y1), (0, 0, 800, 480));
    assert_eq!(t.surface.offset(1, 1), 0x1079_7800 + 3200 + 4);
    // A tiled 8-bit texture upload, 480-pixel rows of tiles.
    let t = Target::from_pbe([[0x8401_0000, 0x11a4_0000], [0xef, 0], [0, 0x0002_0160]]);
    assert_eq!(
        (t.surface.bytes, t.surface.stride, t.surface.layout),
        (1, 480, Layout::Tiled)
    );
    assert_eq!(t.surface.offset(33, 1), 0x11a4_0000 + 1024 + 32 + 1);
}

#[test]
fn twiddling_interleaves_the_smaller_dimension() {
    assert_eq!(twiddle(0, 1, (2, 2)), 1);
    assert_eq!(twiddle(1, 0, (2, 2)), 2);
    assert_eq!(twiddle(3, 3, (2, 2)), 15);
    // 8 x 2: one interleaved bit pair, then x's remaining bits.
    assert_eq!(twiddle(2, 0, (3, 1)), 4);
    assert_eq!(twiddle(7, 1, (3, 1)), 15);
}

#[test]
fn unorm_values_become_f16() {
    assert_eq!(f16_unorm(0.0), 0);
    assert_eq!(f16_unorm(1.0), 0x3c00);
    assert_eq!(f16_unorm(0.5), 0x3800);
    // Every unorm8 level survives the trip through f16.
    for v in 0..=255u32 {
        let h = f16_unorm(v as f32 / 255.0);
        let (e, m) = ((h >> 10) as i32, h & 0x3ff);
        let back = if h == 0 {
            0.0
        } else {
            (1.0 + m as f32 / 1024.0) * libm_pow2(e - 15)
        };
        assert_eq!((back * 255.0 + 0.5) as u32, v);
    }
}

fn libm_pow2(e: i32) -> f32 {
    f32::from_bits(((e + 127) as u32) << 23)
}
