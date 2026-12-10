//! Area-averaging resampler: each output pixel is the mean of the scene over
//! its exact footprint, as a sensor's optics and scaler deliver it.
//!
//! # The geometry
//!
//! The scene is stretched over the whole pixel array; the scaler takes a
//! window of the array and scales it to the output size. Along one axis, with
//! a scene of `S` pixels, an array of `A`, a window of `W` array pixels from
//! `X`, and `O` output pixels, output pixel `i` covers the scene interval
//!
//! ```text
//!   [ (X·O + i·W)·S , (X·O + (i+1)·W)·S )   in units of 1 / (A·O) scene pixels
//! ```
//!
//! and scene pixel `j` covers `[j·A·O, (j+1)·A·O)` in the same units. Every
//! edge is an integer there, so each overlap — the fractional edge weights
//! included — is exact. The footprint is `W·S` units long.
//!
//! # The arithmetic
//!
//! An overlap becomes a weight in 16-bit fixed point by rounding the
//! *cumulative* overlap at each tap edge and differencing, so a pixel's
//! weights always sum to exactly [`ONE`] and an output pixel covering a
//! single scene pixel copies it byte for byte. The filter is separable: a
//! horizontal pass keeps its unrounded sums (below 2^24), the vertical pass
//! multiplies by the row weights in 64 bits, and only the final value is
//! rounded. Integers throughout, so a frame is the same on every host.
//!
//! The span and weight tables cost `O(output + taps)` per axis and are built
//! once per frame; the sensor caches its frame until a register or the scene
//! changes, so they are built exactly when the geometry or the picture does.

use alloc::vec;
use alloc::vec::Vec;

/// A weight of one, in the tables' fixed point.
const ONE: u64 = 1 << 16;

/// One axis of the resampling: which scene pixels each output pixel reads,
/// and how much of each.
#[derive(Debug)]
struct Axis {
    /// The first scene pixel each output pixel reads.
    first: Vec<u32>,
    /// Output pixel `i`'s weights are `weights[at[i]..at[i + 1]]`.
    at: Vec<u32>,
    /// Weights in units of `1 / ONE`, summing to `ONE` per output pixel.
    weights: Vec<u32>,
}

impl Axis {
    /// The table for `out` output pixels over the window of `window` array
    /// pixels from `x`, on an array of `array` pixels that the `scene`'s
    /// pixels span. All four are at least one and the window lies within
    /// the array; [`resample`] sees to that.
    fn new(scene: u32, array: u32, x: u32, window: u32, out: u32) -> Axis {
        let (s, a, x, wn, o) = (
            u64::from(scene),
            u64::from(array),
            u64::from(x),
            u64::from(window),
            u64::from(out),
        );
        let unit = a * o;
        let footprint = wn * s;
        // round(ONE * n / footprint), half up.
        let q = |n: u64| (2 * ONE * n + footprint) / (2 * footprint);
        let mut axis = Axis {
            first: Vec::with_capacity(out as usize),
            at: Vec::with_capacity(out as usize + 1),
            weights: Vec::new(),
        };
        axis.at.push(0);
        for i in 0..o {
            let lo = (x * o + i * wn) * s;
            let hi = lo + footprint;
            let j0 = lo / unit;
            let j1 = hi.div_ceil(unit).min(s);
            axis.first.push(j0 as u32);
            let mut prev = 0;
            for j in j0..j1 {
                let end = hi.min((j + 1) * unit) - lo;
                let w = q(end) - q(prev);
                axis.weights.push(w as u32);
                prev = end;
            }
            axis.at.push(axis.weights.len() as u32);
        }
        axis
    }

    /// The scene pixels this axis reads, as a half-open range.
    fn span(&self) -> (u32, u32) {
        let lo = self.first.first().copied().unwrap_or(0);
        let hi = self
            .first
            .iter()
            .zip(self.at.windows(2))
            .map(|(&f, at)| f + (at[1] - at[0]))
            .max()
            .unwrap_or(lo);
        (lo, hi)
    }

    /// Output pixel `i`'s first scene pixel and weights.
    #[inline]
    fn taps(&self, i: usize) -> (usize, &[u32]) {
        let (a, b) = (self.at[i] as usize, self.at[i + 1] as usize);
        (self.first[i] as usize, &self.weights[a..b])
    }
}

/// Where the scaler's input lies: an array of `array` pixels per axis and a
/// window of it, `(x, y, width, height)`.
#[derive(Debug, Clone, Copy)]
pub(super) struct Geometry {
    pub(super) array: (u32, u32),
    pub(super) window: (u32, u32, u32, u32),
}

/// Area-average the `C`-channel picture `data` (`width × height`, rows top to
/// bottom) through `geometry` to `out_w × out_h` pixels of `C` bytes.
pub(super) fn resample<const C: usize>(
    data: &[u8],
    (width, height): (u32, u32),
    geometry: Geometry,
    (out_w, out_h): (u32, u32),
) -> Vec<u8> {
    let side = |v: u32| v.clamp(1, super::MAX_SIDE);
    let (aw, ah) = (side(geometry.array.0), side(geometry.array.1));
    let (x, y, ww, wh) = geometry.window;
    let (ww, wh) = (ww.clamp(1, aw), wh.clamp(1, ah));
    let (x, y) = (x.min(aw - ww), y.min(ah - wh));
    let (out_w, out_h) = (out_w.max(1), out_h.max(1));
    let h_axis = Axis::new(width, aw, x, ww, out_w);
    let v_axis = Axis::new(height, ah, y, wh, out_h);
    let (ow, oh) = (out_w as usize, out_h as usize);
    let stride = width as usize * C;
    let row_len = ow * C;

    // Horizontal pass over just the scene rows the vertical axis reads.
    let (r0, r1) = v_axis.span();
    let rows = (r1 - r0) as usize;
    let mut h = vec![0u32; rows * row_len];
    for (r, line) in h.chunks_exact_mut(row_len).enumerate() {
        let src = data[(r0 as usize + r) * stride..][..stride]
            .as_chunks::<C>()
            .0;
        for (i, px) in line.as_chunks_mut::<C>().0.iter_mut().enumerate() {
            let (first, weights) = h_axis.taps(i);
            let mut acc = [0u32; C];
            for (&w, s) in weights.iter().zip(&src[first..]) {
                for c in 0..C {
                    acc[c] += w * u32::from(s[c]);
                }
            }
            *px = acc;
        }
    }

    // Vertical pass, rounding once at the end.
    let mut out = vec![0u8; oh * row_len];
    let mut acc = vec![0u64; row_len];
    for (j, line) in out.chunks_exact_mut(row_len).enumerate() {
        let (first, weights) = v_axis.taps(j);
        acc.fill(0);
        for (k, &w) in weights.iter().enumerate() {
            let row = &h[(first + k - r0 as usize) * row_len..][..row_len];
            let w = u64::from(w);
            for (a, &v) in acc.iter_mut().zip(row) {
                *a += w * u64::from(v);
            }
        }
        for (o, &a) in line.iter_mut().zip(&acc) {
            *o = ((a + (ONE * ONE) / 2) >> 32) as u8;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_sum_to_one_and_cover_the_footprint() {
        // 640 -> 396 over a centred 576 window, as the Passport programs.
        let a = Axis::new(640, 640, 32, 576, 396);
        for i in 0..396 {
            let (first, w) = a.taps(i);
            assert_eq!(w.iter().map(|&w| u64::from(w)).sum::<u64>(), ONE);
            assert!(first >= 32 && first + w.len() <= 608);
        }
        assert_eq!(a.span(), (32, 608));
    }

    #[test]
    fn identity_is_one_tap_of_one() {
        let a = Axis::new(7, 7, 0, 7, 7);
        for i in 0..7 {
            assert_eq!(a.taps(i), (i, &[ONE as u32][..]));
        }
    }
}
