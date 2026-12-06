//! `ets_printf` and the console output it goes through.
//!
//! The format is C's `printf` (ISO/IEC 9899:2011 §7.21.6.1) without floating
//! point — the ROM's formatter has none either (`ets_sys.h`: "do not support
//! floating point") — for flags, width, precision and the `hh`/`h`/`l`/`ll`/
//! `z`/`j`/`t` lengths over `d i u o x X c s p %`. Output goes to each
//! installed `putc` (`ets_install_putc1`/`2`): the ROM's own UART output is
//! done here, a guest function is called through the call-out helper.

use alloc::vec::Vec;

use super::callout::{FRAME, Frame, Kind, Step};
use super::{PUTC_UART, Rom, read_cstr, sys};
use crate::cpu::xtensa::native::{NativeCall, Outcome};

/// Where the variadic arguments come from: an argument index, aligned to an
/// even pair for a 64-bit value as the windowed ABI aligns it.
pub(super) trait Args {
    /// Argument word `n` of the call.
    fn word(&mut self, c: &mut NativeCall<'_, '_>, n: u32) -> u32;
}

/// Format `fmt` with arguments from argument word `first` on.
pub(super) fn format(
    c: &mut NativeCall<'_, '_>,
    fmt: &[u8],
    args: &mut dyn Args,
    first: u32,
) -> Vec<u8> {
    let mut next = first;
    let mut out = Vec::new();
    let mut i = 0;
    while i < fmt.len() {
        let ch = fmt[i];
        i += 1;
        if ch != b'%' {
            out.push(ch);
            continue;
        }
        let mut left = false;
        let mut zero = false;
        let mut plus = false;
        let mut space = false;
        let mut alt = false;
        while i < fmt.len() {
            match fmt[i] {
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
        if i < fmt.len() && fmt[i] == b'*' {
            let w = word(c, args, &mut next) as i32;
            if w < 0 {
                left = true;
            }
            width = w.unsigned_abs() as usize;
            i += 1;
        } else {
            while i < fmt.len() && fmt[i].is_ascii_digit() {
                width = width * 10 + usize::from(fmt[i] - b'0');
                i += 1;
            }
        }
        let mut precision: Option<usize> = None;
        if i < fmt.len() && fmt[i] == b'.' {
            i += 1;
            let mut p = 0usize;
            if i < fmt.len() && fmt[i] == b'*' {
                let v = word(c, args, &mut next) as i32;
                p = if v < 0 { 0 } else { v as usize };
                i += 1;
            } else {
                while i < fmt.len() && fmt[i].is_ascii_digit() {
                    p = p * 10 + usize::from(fmt[i] - b'0');
                    i += 1;
                }
            }
            precision = Some(p);
        }
        // Length: count of `l`s, and narrowing for `h`/`hh`.
        let mut longs = 0;
        let mut narrow = 0;
        while i < fmt.len() {
            match fmt[i] {
                b'l' => longs += 1,
                b'h' => narrow += 1,
                b'z' | b'j' | b't' => {}
                b'q' | b'L' => longs = 2,
                _ => break,
            }
            i += 1;
        }
        let Some(&conv) = fmt.get(i) else {
            break;
        };
        i += 1;
        let wide = longs >= 2;
        let mut body: Vec<u8> = Vec::new();
        let mut prefix: Vec<u8> = Vec::new();
        let numeric;
        match conv {
            b'%' => {
                out.push(b'%');
                continue;
            }
            b'c' => {
                body.push(fetch(c, args, &mut next, wide) as u8);
                numeric = false;
            }
            b's' => {
                let p = fetch(c, args, &mut next, wide) as u32;
                let s = if p == 0 {
                    b"(null)".to_vec()
                } else {
                    read_cstr(c, p, precision.unwrap_or(4096))
                };
                body = s;
                numeric = false;
            }
            b'd' | b'i' => {
                let raw = fetch(c, args, &mut next, wide);
                let v: i64 = if wide {
                    raw as i64
                } else {
                    match narrow {
                        1 => i64::from(raw as i16),
                        n if n >= 2 => i64::from(raw as i8),
                        _ => i64::from(raw as i32),
                    }
                };
                if v < 0 {
                    prefix.push(b'-');
                } else if plus {
                    prefix.push(b'+');
                } else if space {
                    prefix.push(b' ');
                }
                body = radix(v.unsigned_abs(), 10, false);
                numeric = true;
            }
            b'u' | b'x' | b'X' | b'o' | b'p' => {
                let raw = fetch(c, args, &mut next, wide);
                let v = if wide {
                    raw
                } else {
                    match narrow {
                        1 => raw & 0xffff,
                        n if n >= 2 => raw & 0xff,
                        _ => raw & 0xffff_ffff,
                    }
                };
                let (base, upper) = match conv {
                    b'x' | b'p' => (16, false),
                    b'X' => (16, true),
                    b'o' => (8, false),
                    _ => (10, false),
                };
                body = radix(v, base, upper);
                if conv == b'p' || (alt && base == 16 && v != 0) {
                    prefix.extend_from_slice(if upper { b"0X" } else { b"0x" });
                } else if alt && base == 8 && body.first() != Some(&b'0') {
                    body.insert(0, b'0');
                }
                numeric = true;
            }
            _ => {
                // An unknown conversion, a floating-point one among them:
                // the ROM's formatter has none, so show it as written.
                out.push(b'%');
                out.push(conv);
                continue;
            }
        }
        if numeric && let Some(p) = precision {
            if p == 0 && body == b"0" {
                body.clear();
            }
            while body.len() < p {
                body.insert(0, b'0');
            }
        }
        let len = prefix.len() + body.len();
        let pad = width.saturating_sub(len);
        if left {
            out.extend_from_slice(&prefix);
            out.extend_from_slice(&body);
            out.extend(core::iter::repeat_n(b' ', pad));
        } else if zero && numeric && precision.is_none() {
            out.extend_from_slice(&prefix);
            out.extend(core::iter::repeat_n(b'0', pad));
            out.extend_from_slice(&body);
        } else {
            out.extend(core::iter::repeat_n(b' ', pad));
            out.extend_from_slice(&prefix);
            out.extend_from_slice(&body);
        }
    }
    out
}

/// The next argument word.
fn word(c: &mut NativeCall<'_, '_>, args: &mut dyn Args, next: &mut u32) -> u32 {
    let v = args.word(c, *next);
    *next += 1;
    v
}

/// The next argument, a pair aligned to an even index when `wide`.
fn fetch(c: &mut NativeCall<'_, '_>, args: &mut dyn Args, next: &mut u32, wide: bool) -> u64 {
    if wide {
        if *next % 2 == 1 {
            *next += 1;
        }
        let lo = word(c, args, next);
        let hi = word(c, args, next);
        u64::from(lo) | (u64::from(hi) << 32)
    } else {
        u64::from(word(c, args, next))
    }
}

fn radix(mut v: u64, base: u64, upper: bool) -> Vec<u8> {
    let digits: &[u8; 16] = if upper {
        b"0123456789ABCDEF"
    } else {
        b"0123456789abcdef"
    };
    let mut out = Vec::new();
    loop {
        out.push(digits[(v % base) as usize]);
        v /= base;
        if v == 0 {
            break;
        }
    }
    out.reverse();
    out
}

/// Arguments of the call itself.
struct CallArgs;

impl Args for CallArgs {
    fn word(&mut self, c: &mut NativeCall<'_, '_>, n: u32) -> u32 {
        c.arg(n)
    }
}

/// Write `bytes` to UART `n`'s FIFO as the ROM's UART output does: a `\n`
/// goes out as `\r\n`.
pub(super) fn uart_out(rom: &Rom, c: &mut NativeCall<'_, '_>, uart: u32, bytes: &[u8]) {
    let base = sys::uart_base(rom.chip(), uart);
    for &b in bytes {
        if b == b'\n' {
            c.write(base, 4, u32::from(b'\r'));
        }
        c.write(base, 4, u32::from(b));
    }
}

/// `ets_printf(fmt, ...)`.
pub(super) fn ets_printf(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (putc, console) = rom.with_state(|s| (s.putc, s.console));
    if putc.iter().any(|&p| p > PUTC_UART) {
        // A guest putc: the call-out helper does the calling.
        c.jump(rom.helpers.entry(Kind::Printf));
        return Outcome::Done;
    }
    let fmt_ptr = c.arg(0);
    let fmt = read_cstr(c, fmt_ptr, 4096);
    let text = format(c, &fmt, &mut CallArgs, 1);
    for &p in &putc {
        if p == PUTC_UART {
            uart_out(rom, c, console, &text);
        }
    }
    c.ret(text.len() as u32);
    Outcome::Done
}

/// The arguments as the call-out saved them: words 1..5 of the call were
/// `a3..a7`, the rest are on the caller's stack, above the helper's frame.
struct FrameArgs<'a> {
    frame: &'a Frame,
    sp: u32,
}

impl Args for FrameArgs<'_> {
    fn word(&mut self, c: &mut NativeCall<'_, '_>, n: u32) -> u32 {
        if n < 6 {
            self.frame.arg(n as usize)
        } else {
            c.read(self.sp + FRAME + 4 * (n - 6), 4).unwrap_or(0)
        }
    }
}

/// One step of `ets_printf` with a guest `putc`: format again, and emit the
/// next character. Emission `i` is byte `i / 2` to `putc` `i % 2`; the ROM's
/// own output is written here and skipped over. The state word is `i`.
pub(super) fn step(rom: &Rom, c: &mut NativeCall<'_, '_>, f: &mut Frame) -> Step {
    let fmt_ptr = f.arg(0);
    let fmt = read_cstr(c, fmt_ptr, 4096);
    let sp = c.a(1);
    let frame = *f;
    let text = format(c, &fmt, &mut FrameArgs { frame: &frame, sp }, 1);
    let (putc, console) = rom.with_state(|s| (s.putc, s.console));
    let mut index = f.st(0) as usize;
    while index < 2 * text.len() {
        let (b, which) = (text[index / 2], index % 2);
        index += 1;
        match putc[which] {
            0 => {}
            PUTC_UART => uart_out(rom, c, console, &[b]),
            target => {
                f.set(0, index as u32);
                return Step::Call(target, [u32::from(b), 0, 0, 0]);
            }
        }
    }
    f.set(0, index as u32);
    Step::Return(text.len() as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn radix_digits() {
        assert_eq!(radix(0, 10, false), b"0");
        assert_eq!(radix(0xbeef, 16, true), b"BEEF");
        assert_eq!(radix(8, 8, false), b"10");
    }
}
