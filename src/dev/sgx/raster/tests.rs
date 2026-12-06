use super::*;
use alloc::vec;
use alloc::vec::Vec;

fn vert(x: f32, y: f32) -> Vertex {
    Vertex {
        x,
        y,
        ..Vertex::default()
    }
}

const SCREEN: Rect = Rect {
    x0: 0,
    y0: 0,
    x1: 16,
    y1: 16,
};

fn coverage(tris: &[[Vertex; 3]]) -> Vec<u32> {
    let mut hits = vec![0u32; 16 * 16];
    for t in tris {
        triangle(t, 0, SCREEN, |f| hits[(f.y * 16 + f.x) as usize] += 1);
    }
    hits
}

#[test]
fn a_quad_split_on_its_diagonal_covers_every_pixel_once() {
    let (a, b, c, d) = (
        vert(0.0, 0.0),
        vert(16.0, 0.0),
        vert(16.0, 16.0),
        vert(0.0, 16.0),
    );
    // Opposite windings, sharing the diagonal: still exactly once each.
    let hits = coverage(&[[a, b, c], [a, d, c]]);
    assert!(hits.iter().all(|&h| h == 1), "{hits:?}");
}

#[test]
fn a_fan_of_odd_triangles_leaves_no_gap_and_no_overlap() {
    let centre = vert(7.3, 8.9);
    let ring = [
        vert(0.0, 0.0),
        vert(16.0, 0.0),
        vert(16.0, 16.0),
        vert(0.0, 16.0),
    ];
    let tris: Vec<[Vertex; 3]> = (0..4)
        .map(|i| [centre, ring[i], ring[(i + 1) % 4]])
        .collect();
    let hits = coverage(&tris);
    assert!(hits.iter().all(|&h| h == 1), "{hits:?}");
}

#[test]
fn pixels_are_sampled_at_their_centres() {
    // The hypotenuse x + y = 4 passes exactly through pixel centres; it
    // is a bottom-right edge, so those centres are not covered.
    let hits = coverage(&[[vert(0.0, 0.0), vert(4.0, 0.0), vert(0.0, 4.0)]]);
    let row = |y: usize| hits[y * 16..y * 16 + 5].to_vec();
    assert_eq!(row(0), vec![1, 1, 1, 0, 0]);
    assert_eq!(row(1), vec![1, 1, 0, 0, 0]);
    assert_eq!(row(3), vec![0, 0, 0, 0, 0]);
    // A left edge through column 0's centres does cover them.
    let hits = coverage(&[[vert(0.5, 0.0), vert(4.0, 0.0), vert(0.5, 4.0)]]);
    assert_eq!((0..4).map(|y| hits[y * 16]).sum::<u32>(), 4);
    assert_eq!(hits[4 * 16], 0, "below the bottom vertex");
}

#[test]
fn the_clip_rectangle_bounds_coverage() {
    let clip = Rect {
        x0: 2,
        y0: 3,
        x1: 5,
        y1: 4,
    };
    let mut n = 0;
    triangle(
        &[vert(0.0, 0.0), vert(16.0, 0.0), vert(0.0, 16.0)],
        0,
        clip,
        |f| {
            assert!((2..5).contains(&f.x) && f.y == 3);
            n += 1;
        },
    );
    assert_eq!(n, 3);
}

#[test]
fn attributes_interpolate_linearly_without_perspective() {
    let mut v = [vert(0.0, 0.0), vert(16.0, 0.0), vert(0.0, 16.0)];
    v[1].attrs[0] = 16.0;
    v[2].attrs[1] = 16.0;
    triangle(&v, 2, SCREEN, |f| {
        assert_eq!(f.attrs[0], f.x as f32 + 0.5);
        assert_eq!(f.attrs[1], f.y as f32 + 0.5);
    });
}

#[test]
fn perspective_divides_by_the_interpolated_w() {
    // Same attribute at every vertex: perspective must not distort it.
    let mut v = [vert(0.0, 0.0), vert(16.0, 0.0), vert(0.0, 16.0)];
    for (k, w) in [1.0f32, 4.0, 0.5].into_iter().enumerate() {
        v[k].inv_w = 1.0 / w;
        v[k].attrs[0] = 0.25;
    }
    triangle(&v, 1, SCREEN, |f| {
        assert!((f.attrs[0] - 0.25).abs() < 1e-6, "{}", f.attrs[0]);
    });
}

#[test]
fn degenerate_triangles_draw_nothing() {
    let hits = coverage(&[[vert(0.0, 0.0), vert(8.0, 8.0), vert(16.0, 16.0)]]);
    assert!(hits.iter().all(|&h| h == 0));
    assert_eq!(
        winding(&[vert(0.0, 0.0), vert(8.0, 8.0), vert(16.0, 16.0)]),
        None
    );
}

#[test]
fn winding_is_reported_on_screen() {
    let cw = [vert(0.0, 0.0), vert(4.0, 0.0), vert(0.0, 4.0)];
    assert_eq!(winding(&cw), Some(Winding::Clockwise));
    let ccw = [cw[0], cw[2], cw[1]];
    assert_eq!(winding(&ccw), Some(Winding::CounterClockwise));
}

#[test]
fn source_over_blending() {
    let over = Blend {
        src_rgb: Factor::SrcAlpha,
        dst_rgb: Factor::OneMinusSrcAlpha,
        src_a: Factor::One,
        dst_a: Factor::OneMinusSrcAlpha,
    };
    let out = over.apply([1.0, 0.0, 0.0, 0.25], [0.0, 0.0, 1.0, 1.0]);
    assert_eq!(out, [0.25, 0.0, 0.75, 1.0]);
    assert_eq!(Blend::REPLACE.apply([0.5; 4], [1.0; 4]), [0.5; 4]);
}

#[test]
fn formats_round_trip_their_own_values() {
    for f in [
        Format::Argb8888,
        Format::Abgr8888,
        Format::Rgb565,
        Format::Argb4444,
        Format::Argb1555,
    ] {
        let bits = f.bytes() * 8;
        for v in [0u32, 0x1234_5678, 0xffff_ffff, 0x8421_7bde] {
            let v = if bits == 32 { v } else { v & 0xffff };
            // A format without alpha drops nothing else on the way.
            let back = f.pack(f.unpack(v));
            assert_eq!(back, v, "{f:?} {v:#x}");
        }
    }
    assert_eq!(Format::Rgb565.pack([1.0, 0.0, 0.0, 1.0]), 0xf800);
    assert_eq!(Format::Argb8888.pack([0.0, 0.0, 1.0, 1.0]), 0xff00_00ff);
}
