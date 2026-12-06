//! The C `printf` the K210 boot ROM exports, as a formatter over guest
//! memory: what [`super::boot`]'s `printf` and `printk` entry points print.
//!
//! The format is ISO/IEC 9899:2011 §7.21.6.1 without floating point: flags
//! (`-`, `0`, `+`, space, `#`), a width and a precision (either may be `*`),
//! the `hh`/`h`/`l`/`ll`/`z`/`j`/`t` lengths, and the conversions
//! `d i u o x X c s p %`. What the mask ROM's own formatter accepts beyond
//! that is not documented `[?]`; a floating conversion here consumes its
//! argument and prints nothing, and an unknown one is printed as written.
//!
//! The arguments are the RV64 LP64 calling convention's for a variadic
//! callee (*RISC-V ELF psABI*, "Variadic arguments"): every one an XLEN
//! slot — a `double` too, passed in an integer register — in `a1`…`a7` and
//! then on the stack, which the ROM's entry point lays out as one array.
//! A `%s` string and the format itself are read from guest memory up to
//! their NUL, at most [`MAX_STRING`] bytes.

use alloc::vec::Vec;

/// The longest string a `%s` or the format is read for.
pub(crate) const MAX_STRING: usize = 4096;

/// Format `fmt`, taking each argument slot from `next`, a `%s` string from
/// `string`.
pub(crate) fn format(
    fmt: &[u8],
    next: &mut dyn FnMut() -> u64,
    string: &mut dyn FnMut(u64) -> Vec<u8>,
) -> Vec<u8> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < fmt.len() {
        let ch = fmt[i];
        i += 1;
        if ch != b'%' {
            out.push(ch);
            continue;
        }
        let start = i - 1;
        let (mut left, mut zero, mut plus, mut space, mut alt) =
            (false, false, false, false, false);
        while let Some(&f) = fmt.get(i) {
            match f {
                b'-' => left = true,
                b'0' => zero = true,
                b'+' => plus = true,
                b' ' => space = true,
                b'#' => alt = true,
                _ => break,
            }
            i += 1;
        }
        let mut width = 0usize;
        if fmt.get(i) == Some(&b'*') {
            let w = next() as i32;
            left |= w < 0;
            width = w.unsigned_abs() as usize;
            i += 1;
        } else {
            while let Some(d) = fmt.get(i).filter(|c| c.is_ascii_digit()) {
                width = width
                    .saturating_mul(10)
                    .saturating_add(usize::from(d - b'0'));
                i += 1;
            }
        }
        let mut precision = None;
        if fmt.get(i) == Some(&b'.') {
            i += 1;
            let mut p = 0usize;
            if fmt.get(i) == Some(&b'*') {
                p = usize::try_from(next() as i32).unwrap_or(0);
                i += 1;
            } else {
                while let Some(d) = fmt.get(i).filter(|c| c.is_ascii_digit()) {
                    p = p.saturating_mul(10).saturating_add(usize::from(d - b'0'));
                    i += 1;
                }
            }
            precision = Some(p);
        }
        // Width and precision past this are a malformed request, not output.
        width = width.min(MAX_STRING);
        precision = precision.map(|p| p.min(MAX_STRING));
        // The length: how many bits of the slot the argument is.
        let mut bits = 32u32;
        while let Some(&l) = fmt.get(i) {
            match l {
                b'l' | b'z' | b'j' | b't' | b'q' | b'L' => bits = 64,
                b'h' => bits = if bits == 16 { 8 } else { 16 },
                _ => break,
            }
            i += 1;
        }
        let Some(&conv) = fmt.get(i) else {
            break;
        };
        i += 1;
        let mut prefix: Vec<u8> = Vec::new();
        let body: Vec<u8>;
        let mut numeric = true;
        match conv {
            b'%' => {
                out.push(b'%');
                continue;
            }
            b'c' => {
                body = alloc::vec![next() as u8];
                numeric = false;
            }
            b's' => {
                let p = next();
                let mut s = if p == 0 {
                    b"(null)".to_vec()
                } else {
                    string(p)
                };
                if let Some(p) = precision {
                    s.truncate(p);
                }
                body = s;
                numeric = false;
            }
            b'd' | b'i' => {
                let raw = next();
                let v: i64 = match bits {
                    8 => i64::from(raw as i8),
                    16 => i64::from(raw as i16),
                    32 => i64::from(raw as i32),
                    _ => raw as i64,
                };
                if v < 0 {
                    prefix.push(b'-');
                } else if plus {
                    prefix.push(b'+');
                } else if space {
                    prefix.push(b' ');
                }
                body = digits(v.unsigned_abs(), 10, false, precision);
            }
            b'u' | b'o' | b'x' | b'X' | b'p' => {
                let raw = next();
                let v = if conv == b'p' {
                    raw
                } else {
                    match bits {
                        8 => raw & 0xff,
                        16 => raw & 0xffff,
                        32 => raw & 0xffff_ffff,
                        _ => raw,
                    }
                };
                let (radix, upper) = match conv {
                    b'u' => (10, false),
                    b'o' => (8, false),
                    b'X' => (16, true),
                    _ => (16, false),
                };
                let mut d = digits(v, radix, upper, precision);
                if conv == b'p' || (alt && v != 0 && radix == 16) {
                    prefix.extend_from_slice(if upper { b"0X" } else { b"0x" });
                } else if alt && radix == 8 && d.first() != Some(&b'0') {
                    d.insert(0, b'0');
                }
                body = d;
            }
            b'f' | b'F' | b'e' | b'E' | b'g' | b'G' | b'a' | b'A' => {
                let _ = next();
                continue;
            }
            _ => {
                out.extend_from_slice(&fmt[start..i]);
                continue;
            }
        }
        let len = prefix.len() + body.len();
        let pad = width.saturating_sub(len);
        if left {
            out.extend_from_slice(&prefix);
            out.extend_from_slice(&body);
            out.resize(out.len() + pad, b' ');
        } else if zero && numeric && precision.is_none() {
            out.extend_from_slice(&prefix);
            out.resize(out.len() + pad, b'0');
            out.extend_from_slice(&body);
        } else {
            out.resize(out.len() + pad, b' ');
            out.extend_from_slice(&prefix);
            out.extend_from_slice(&body);
        }
    }
    out
}

/// `v` in `radix`, at least `precision` digits (none at all for a zero
/// with a precision of zero, as C has it).
fn digits(mut v: u64, radix: u64, upper: bool, precision: Option<usize>) -> Vec<u8> {
    let set: &[u8; 16] = if upper {
        b"0123456789ABCDEF"
    } else {
        b"0123456789abcdef"
    };
    let mut d = Vec::new();
    while v != 0 {
        d.push(set[(v % radix) as usize]);
        v /= radix;
    }
    let want = precision.unwrap_or(1);
    while d.len() < want {
        d.push(b'0');
    }
    d.reverse();
    d
}

#[cfg(test)]
mod tests;
