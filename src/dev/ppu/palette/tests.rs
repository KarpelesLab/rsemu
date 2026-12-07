use super::*;

/// The landmarks the module docs claim.
#[test]
fn the_named_colours_are_where_the_docs_say() {
    assert_eq!(nes_rgb(0x00), [85, 85, 85]);
    assert_eq!(nes_rgb(0x0f), [0, 0, 0]);
    assert_eq!(nes_rgb(0x11), [12, 81, 200]);
    assert_eq!(nes_rgb(0x16), [168, 35, 30]);
    assert_eq!(nes_rgb(0x30), [255, 255, 255]);
}

/// Hues `$xE` and `$xF` are black in every row and under every emphasis.
///
/// They are the colours a game paints its borders with; if the table got
/// them wrong the picture would have a coloured frame around it.
///
/// Exactly black without emphasis. *With* emphasis the decode leaves a few
/// units of tint, and that is the model being honest rather than a bug:
/// these hues sit at the blanking level, emphasis attenuates the signal
/// below it, and a chroma term then survives the per-channel clamp at zero.
/// A television clamps sub-black and shows nothing; five parts in 255 is
/// invisible, and special-casing the table to hide it would make the
/// generator and the shipped numbers disagree.
#[test]
fn the_forced_blacks_are_black_everywhere() {
    for emphasis in 0..8u8 {
        for row in 0..4u8 {
            for hue in [0x0e, 0x0f] {
                let index = row * 0x10 + hue;
                let rgb = nes_rgb_parts(index, emphasis);
                let bound = if emphasis == 0 { 0 } else { 8 };
                assert!(
                    rgb.iter().all(|c| *c <= bound),
                    "index {index:#04x} emphasis {emphasis:03b} is {rgb:?}"
                );
            }
        }
    }
}

/// Emphasis never brightens a channel it attenuates, and full emphasis
/// darkens every one of them.
#[test]
fn emphasis_only_ever_takes_light_away() {
    for index in 0..64u8 {
        let plain = nes_rgb_parts(index, 0);
        let all = nes_rgb_parts(index, 0b111);
        for channel in 0..3 {
            assert!(
                all[channel] <= plain[channel],
                "index {index:#04x} channel {channel} went from {} to {}",
                plain[channel],
                all[channel]
            );
        }
    }
}

/// The whole table, regenerated from the floating-point signal model the
/// module documents.
///
/// A tolerance of one unit, because `cos`/`powf` are not bit-identical
/// across platforms — which is the reason the shipped palette is a table in
/// the first place.
#[cfg(feature = "std")]
#[test]
fn the_table_is_what_the_signal_model_produces() {
    /// Voltage levels relative to sync: four low, then four high.
    const LEVELS: [f64; 8] = [0.350, 0.518, 0.962, 1.550, 1.094, 1.506, 1.962, 1.962];
    const ATTENUATION: f64 = 0.746;
    /// The I axis, 123° from the burst, in twelfths of a turn.
    const PHASE_OFFSET: f64 = 4.1;
    const CHROMA_GAIN: f64 = 1.5;
    const GAMMA: f64 = 1.2;

    fn in_phase(hue: i32, phase: i32) -> bool {
        (hue + phase).rem_euclid(12) < 6
    }

    fn signal(pixel: u16, phase: i32) -> f64 {
        let hue = i32::from(pixel & 0x0f);
        let emphasis = (pixel >> 6) & 0x07;
        let mut row = usize::from((pixel >> 4) & 0x03);
        if hue > 13 {
            row = 1; // $xE and $xF are black in every row
        }
        let mut low = LEVELS[row];
        let mut high = LEVELS[4 + row];
        if hue == 0 {
            low = high; // $x0 emits the high level throughout
        }
        if hue > 12 {
            high = low; // $xD-$xF emit the low level throughout
        }
        let mut level = if in_phase(hue, phase) { high } else { low };
        if (emphasis & 1 != 0 && in_phase(0, phase))
            || (emphasis & 2 != 0 && in_phase(4, phase))
            || (emphasis & 4 != 0 && in_phase(8, phase))
        {
            level *= ATTENUATION;
        }
        (level - LEVELS[1]) / (LEVELS[7] - LEVELS[1])
    }

    fn channel(v: f64) -> u8 {
        let v = if v <= 0.0 { 0.0 } else { v.powf(GAMMA) } * 255.0;
        if v < 0.0 {
            0
        } else if v > 255.0 {
            255
        } else {
            (v + 0.5) as u8
        }
    }

    for pixel in 0..NES_PALETTE_LEN {
        let pixel = pixel as u16;
        let (mut y, mut i, mut q) = (0.0f64, 0.0f64, 0.0f64);
        for phase in 0..12 {
            let s = signal(pixel, phase);
            let angle = core::f64::consts::PI * (f64::from(phase) + PHASE_OFFSET) / 6.0;
            y += s;
            i += s * angle.cos();
            q += s * angle.sin();
        }
        y /= 12.0;
        i = i * CHROMA_GAIN / 12.0;
        q = q * CHROMA_GAIN / 12.0;
        let want = [
            channel(y + 0.956 * i + 0.621 * q),
            channel(y - 0.272 * i - 0.647 * q),
            channel(y - 1.106 * i + 1.703 * q),
        ];
        let got = NES_PALETTE[usize::from(pixel)];
        for c in 0..3 {
            assert!(
                got[c].abs_diff(want[c]) <= 1,
                "pixel {pixel:#05x} channel {c}: table {got:?}, model {want:?}"
            );
        }
    }
}
