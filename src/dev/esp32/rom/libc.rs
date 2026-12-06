//! The C library functions the ROMs export (newlib's, on both parts):
//! memory and string functions, character classes, conversions, `div`,
//! `rand`. Behaviour is the C standard's (ISO/IEC 9899:2011 §7.4, §7.22,
//! §7.24); `itoa`/`utoa` are newlib's documented extensions.

use alloc::vec::Vec;

use super::callout::{Frame, Kind, Step};
use super::{Func, Rom, read_cstr};
use crate::cpu::xtensa::native::{NativeCall, Outcome};

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        ("memcpy", memmove as Func),
        ("memmove", memmove),
        ("memset", memset),
        ("bzero", bzero),
        ("memcmp", memcmp),
        ("memchr", memchr),
        ("memrchr", memrchr),
        ("strlen", strlen),
        ("strnlen", strnlen),
        ("strcpy", strcpy),
        ("strncpy", strncpy),
        ("strlcpy", strlcpy),
        ("strcat", strcat),
        ("strncat", strncat),
        ("strlcat", strlcat),
        ("strcmp", strcmp),
        ("strncmp", strncmp),
        ("strcasecmp", strcasecmp),
        ("strncasecmp", strncasecmp),
        ("strcoll", strcmp),
        ("strchr", strchr),
        ("strrchr", strrchr),
        ("strstr", strstr),
        ("strspn", strspn),
        ("strcspn", strcspn),
        ("strlwr", strlwr),
        ("strupr", strupr),
        ("isalnum", isalnum),
        ("isalpha", isalpha),
        ("isblank", isblank),
        ("iscntrl", iscntrl),
        ("isdigit", isdigit),
        ("isgraph", isgraph),
        ("islower", islower),
        ("isprint", isprint),
        ("ispunct", ispunct),
        ("isspace", isspace),
        ("isupper", isupper),
        ("isascii", isascii),
        ("toascii", toascii),
        ("tolower", tolower),
        ("toupper", toupper),
        ("atoi", atoi),
        ("atol", atoi),
        ("_atoi_r", atoi_r),
        ("_atol_r", atoi_r),
        ("strtol", strtol),
        ("strtoul", strtoul),
        ("_strtol_r", strtol_r),
        ("_strtoul_r", strtoul_r),
        ("itoa", itoa),
        ("utoa", utoa),
        ("abs", abs),
        ("labs", abs),
        ("div", div),
        ("qsort", qsort),
        ("ldiv", div),
        ("rand", rand),
        ("srand", srand),
        ("rand_r", rand_r),
    ]);
}

/// Move `n` bytes from `src` to `dst` through a bounce buffer, the right
/// way round for an overlap.
pub(super) fn copy(c: &mut NativeCall<'_, '_>, dst: u32, src: u32, n: u32) {
    const CHUNK: u32 = 4096;
    let mut buf = alloc::vec![0u8; CHUNK.min(n) as usize];
    if dst <= src || dst >= src.wrapping_add(n) {
        let mut done = 0;
        while done < n {
            let k = CHUNK.min(n - done);
            let b = &mut buf[..k as usize];
            c.read_bytes(src.wrapping_add(done), b);
            c.write_bytes(dst.wrapping_add(done), b);
            done += k;
        }
    } else {
        let mut left = n;
        while left > 0 {
            let k = CHUNK.min(left);
            let at = left - k;
            let b = &mut buf[..k as usize];
            c.read_bytes(src.wrapping_add(at), b);
            c.write_bytes(dst.wrapping_add(at), b);
            left = at;
        }
    }
}

/// Fill `n` bytes at `dst` with `v`.
pub(super) fn fill(c: &mut NativeCall<'_, '_>, dst: u32, v: u8, n: u32) {
    const CHUNK: u32 = 4096;
    let buf = alloc::vec![v; CHUNK.min(n) as usize];
    let mut done = 0;
    while done < n {
        let k = CHUNK.min(n - done);
        c.write_bytes(dst.wrapping_add(done), &buf[..k as usize]);
        done += k;
    }
}

/// Read `n` bytes at `addr`.
pub(super) fn bytes(c: &mut NativeCall<'_, '_>, addr: u32, n: u32) -> Vec<u8> {
    let mut v = alloc::vec![0u8; n as usize];
    c.read_bytes(addr, &mut v);
    v
}

fn memmove(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src, n) = (c.arg(0), c.arg(1), c.arg(2));
    copy(c, dst, src, n);
    c.ret(dst);
    Outcome::Done
}

fn memset(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, v, n) = (c.arg(0), c.arg(1), c.arg(2));
    fill(c, dst, v as u8, n);
    c.ret(dst);
    Outcome::Done
}

fn bzero(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, n) = (c.arg(0), c.arg(1));
    fill(c, dst, 0, n);
    c.ret(0);
    Outcome::Done
}

fn memcmp(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b, n) = (c.arg(0), c.arg(1), c.arg(2));
    let mut r = 0i32;
    let mut done = 0;
    while done < n && r == 0 {
        let k = 256.min(n - done);
        let x = bytes(c, a.wrapping_add(done), k);
        let y = bytes(c, b.wrapping_add(done), k);
        if let Some(i) = (0..k as usize).find(|&i| x[i] != y[i]) {
            r = i32::from(x[i]) - i32::from(y[i]);
        }
        done += k;
    }
    c.ret(r as u32);
    Outcome::Done
}

fn memchr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (s, v, n) = (c.arg(0), c.arg(1) as u8, c.arg(2));
    let mut found = 0;
    let mut done = 0;
    while done < n {
        let k = 256.min(n - done);
        let x = bytes(c, s.wrapping_add(done), k);
        if let Some(i) = x.iter().position(|&b| b == v) {
            found = s.wrapping_add(done + i as u32);
            break;
        }
        done += k;
    }
    c.ret(found);
    Outcome::Done
}

fn memrchr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (s, v, n) = (c.arg(0), c.arg(1) as u8, c.arg(2));
    let x = bytes(c, s, n.min(1 << 20));
    let found = x
        .iter()
        .rposition(|&b| b == v)
        .map_or(0, |i| s.wrapping_add(i as u32));
    c.ret(found);
    Outcome::Done
}

const MAX_STR: usize = 1 << 20;

fn strlen(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let s = c.arg(0);
    let n = read_cstr(c, s, MAX_STR).len();
    c.ret(n as u32);
    Outcome::Done
}

fn strnlen(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (s, max) = (c.arg(0), c.arg(1));
    let n = read_cstr(c, s, max as usize).len();
    c.ret(n as u32);
    Outcome::Done
}

fn strcpy(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src) = (c.arg(0), c.arg(1));
    let mut s = read_cstr(c, src, MAX_STR);
    s.push(0);
    c.write_bytes(dst, &s);
    c.ret(dst);
    Outcome::Done
}

fn strncpy(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src, n) = (c.arg(0), c.arg(1), c.arg(2));
    let mut s = read_cstr(c, src, n as usize);
    s.resize(n as usize, 0);
    c.write_bytes(dst, &s);
    c.ret(dst);
    Outcome::Done
}

fn strlcpy(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src, n) = (c.arg(0), c.arg(1), c.arg(2));
    let s = read_cstr(c, src, MAX_STR);
    if n > 0 {
        let k = s.len().min(n as usize - 1);
        let mut out = s[..k].to_vec();
        out.push(0);
        c.write_bytes(dst, &out);
    }
    c.ret(s.len() as u32);
    Outcome::Done
}

fn strcat(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src) = (c.arg(0), c.arg(1));
    let at = read_cstr(c, dst, MAX_STR).len() as u32;
    let mut s = read_cstr(c, src, MAX_STR);
    s.push(0);
    c.write_bytes(dst.wrapping_add(at), &s);
    c.ret(dst);
    Outcome::Done
}

fn strncat(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src, n) = (c.arg(0), c.arg(1), c.arg(2));
    let at = read_cstr(c, dst, MAX_STR).len() as u32;
    let mut s = read_cstr(c, src, n as usize);
    s.push(0);
    c.write_bytes(dst.wrapping_add(at), &s);
    c.ret(dst);
    Outcome::Done
}

fn strlcat(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (dst, src, n) = (c.arg(0), c.arg(1), c.arg(2));
    let d = read_cstr(c, dst, n as usize).len();
    let s = read_cstr(c, src, MAX_STR);
    if d < n as usize {
        let room = n as usize - d - 1;
        let mut out = s[..s.len().min(room)].to_vec();
        out.push(0);
        c.write_bytes(dst.wrapping_add(d as u32), &out);
    }
    c.ret((d + s.len()) as u32);
    Outcome::Done
}

fn compare(a: &[u8], b: &[u8], fold: bool) -> i32 {
    let f = |x: u8| if fold { x.to_ascii_lowercase() } else { x };
    for i in 0.. {
        let x = f(a.get(i).copied().unwrap_or(0));
        let y = f(b.get(i).copied().unwrap_or(0));
        if x != y || x == 0 {
            return i32::from(x) - i32::from(y);
        }
    }
    0
}

fn strcmp(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    let x = read_cstr(c, a, MAX_STR);
    let y = read_cstr(c, b, MAX_STR);
    c.ret(compare(&x, &y, false) as u32);
    Outcome::Done
}

fn strncmp(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b, n) = (c.arg(0), c.arg(1), c.arg(2));
    let x = read_cstr(c, a, n as usize);
    let y = read_cstr(c, b, n as usize);
    c.ret(compare(&x, &y, false) as u32);
    Outcome::Done
}

fn strcasecmp(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    let x = read_cstr(c, a, MAX_STR);
    let y = read_cstr(c, b, MAX_STR);
    c.ret(compare(&x, &y, true) as u32);
    Outcome::Done
}

fn strncasecmp(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b, n) = (c.arg(0), c.arg(1), c.arg(2));
    let x = read_cstr(c, a, n as usize);
    let y = read_cstr(c, b, n as usize);
    c.ret(compare(&x, &y, true) as u32);
    Outcome::Done
}

fn strchr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (s, v) = (c.arg(0), c.arg(1) as u8);
    let x = read_cstr(c, s, MAX_STR);
    let r = if v == 0 {
        s.wrapping_add(x.len() as u32)
    } else {
        x.iter()
            .position(|&b| b == v)
            .map_or(0, |i| s.wrapping_add(i as u32))
    };
    c.ret(r);
    Outcome::Done
}

fn strrchr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (s, v) = (c.arg(0), c.arg(1) as u8);
    let x = read_cstr(c, s, MAX_STR);
    let r = if v == 0 {
        s.wrapping_add(x.len() as u32)
    } else {
        x.iter()
            .rposition(|&b| b == v)
            .map_or(0, |i| s.wrapping_add(i as u32))
    };
    c.ret(r);
    Outcome::Done
}

fn strstr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (h, n) = (c.arg(0), c.arg(1));
    let hay = read_cstr(c, h, MAX_STR);
    let needle = read_cstr(c, n, MAX_STR);
    let r = if needle.is_empty() {
        h
    } else {
        hay.windows(needle.len())
            .position(|w| w == needle.as_slice())
            .map_or(0, |i| h.wrapping_add(i as u32))
    };
    c.ret(r);
    Outcome::Done
}

fn span(c: &mut NativeCall<'_, '_>, accept: bool) -> u32 {
    let (s, set) = (c.arg(0), c.arg(1));
    let x = read_cstr(c, s, MAX_STR);
    let set = read_cstr(c, set, 256);
    x.iter().take_while(|b| set.contains(b) == accept).count() as u32
}

fn strspn(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let n = span(c, true);
    c.ret(n);
    Outcome::Done
}

fn strcspn(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let n = span(c, false);
    c.ret(n);
    Outcome::Done
}

fn case_map(c: &mut NativeCall<'_, '_>, upper: bool) {
    let s = c.arg(0);
    let mut x = read_cstr(c, s, MAX_STR);
    for b in &mut x {
        *b = if upper {
            b.to_ascii_uppercase()
        } else {
            b.to_ascii_lowercase()
        };
    }
    c.write_bytes(s, &x);
    c.ret(s);
}

fn strlwr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    case_map(c, false);
    Outcome::Done
}

fn strupr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    case_map(c, true);
    Outcome::Done
}

fn class(c: &mut NativeCall<'_, '_>, f: fn(u8) -> bool) -> Outcome {
    let v = c.arg(0);
    let r = v < 128 && f(v as u8);
    c.ret(u32::from(r));
    Outcome::Done
}

fn isalnum(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_alphanumeric())
}
fn isalpha(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_alphabetic())
}
fn isblank(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b == b' ' || b == b'\t')
}
fn iscntrl(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_control())
}
fn isdigit(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_digit())
}
fn isgraph(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_graphic())
}
fn islower(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_lowercase())
}
fn isprint(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_graphic() || b == b' ')
}
fn ispunct(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_punctuation())
}
fn isspace(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b == b' ' || (9..=13).contains(&b))
}
fn isupper(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    class(c, |b| b.is_ascii_uppercase())
}
fn isascii(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.arg(0);
    c.ret(u32::from(v < 128));
    Outcome::Done
}
fn toascii(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.arg(0);
    c.ret(v & 0x7f);
    Outcome::Done
}
fn tolower(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.arg(0);
    c.ret(if v < 128 {
        u32::from((v as u8).to_ascii_lowercase())
    } else {
        v
    });
    Outcome::Done
}
fn toupper(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.arg(0);
    c.ret(if v < 128 {
        u32::from((v as u8).to_ascii_uppercase())
    } else {
        v
    });
    Outcome::Done
}

/// `strtol`'s parse (C11 §7.22.1.4): leading space, a sign, an optional
/// `0x` for base 16 or 0, then digits. Returns the value (wrapped to 64
/// bits, clamped by the caller), whether it was negative, and how many bytes
/// were consumed (0 if no digits).
fn parse_int(s: &[u8], base: u32) -> (u64, bool, usize, bool) {
    let mut i = 0;
    while i < s.len() && (s[i] == b' ' || (9..=13).contains(&s[i])) {
        i += 1;
    }
    let mut neg = false;
    if i < s.len() && (s[i] == b'+' || s[i] == b'-') {
        neg = s[i] == b'-';
        i += 1;
    }
    let mut base = base;
    let hex_prefix = i + 1 < s.len() && s[i] == b'0' && (s[i + 1] | 0x20) == b'x';
    if (base == 0 || base == 16)
        && hex_prefix
        && s.get(i + 2)
            .is_some_and(|b| (*b as char).is_ascii_hexdigit())
    {
        base = 16;
        i += 2;
    } else if base == 0 {
        base = if i < s.len() && s[i] == b'0' { 8 } else { 10 };
    }
    let start = i;
    let mut v: u64 = 0;
    let mut overflow = false;
    while i < s.len() {
        let d = match (s[i] as char).to_digit(36) {
            Some(d) if d < base => d,
            _ => break,
        };
        match v
            .checked_mul(u64::from(base))
            .and_then(|x| x.checked_add(u64::from(d)))
        {
            Some(x) if x <= u64::from(u32::MAX) + 1 => v = x,
            _ => overflow = true,
        }
        i += 1;
    }
    if i == start {
        return (0, false, 0, false);
    }
    (v, neg, i, overflow)
}

fn to_long(v: u64, neg: bool, overflow: bool) -> u32 {
    if neg {
        if overflow || v > 1 << 31 {
            0x8000_0000
        } else {
            (v as u32).wrapping_neg()
        }
    } else if overflow || v > 0x7fff_ffff {
        0x7fff_ffff
    } else {
        v as u32
    }
}

fn to_ulong(v: u64, neg: bool, overflow: bool) -> u32 {
    if overflow || v > u64::from(u32::MAX) {
        u32::MAX
    } else if neg {
        (v as u32).wrapping_neg()
    } else {
        v as u32
    }
}

fn strto(c: &mut NativeCall<'_, '_>, first: u32, signed: bool) {
    let (s, end, base) = (c.arg(first), c.arg(first + 1), c.arg(first + 2));
    let text = read_cstr(c, s, 256);
    let (v, neg, used, overflow) = parse_int(&text, base);
    if end != 0 {
        let at = if used == 0 {
            s
        } else {
            s.wrapping_add(used as u32)
        };
        c.write(end, 4, at);
    }
    let r = if signed {
        to_long(v, neg, overflow)
    } else {
        to_ulong(v, neg, overflow)
    };
    c.ret(r);
}

fn strtol(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    strto(c, 0, true);
    Outcome::Done
}
fn strtoul(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    strto(c, 0, false);
    Outcome::Done
}
fn strtol_r(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    strto(c, 1, true);
    Outcome::Done
}
fn strtoul_r(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    strto(c, 1, false);
    Outcome::Done
}

fn atoi_at(c: &mut NativeCall<'_, '_>, arg: u32) {
    let s = c.arg(arg);
    let text = read_cstr(c, s, 256);
    let (v, neg, _, _) = parse_int(&text, 10);
    let v = v as u32;
    c.ret(if neg { v.wrapping_neg() } else { v });
}

fn atoi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    atoi_at(c, 0);
    Outcome::Done
}
fn atoi_r(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    atoi_at(c, 1);
    Outcome::Done
}

fn digits(mut v: u32, radix: u32) -> Vec<u8> {
    let mut out = Vec::new();
    loop {
        let d = v % radix;
        out.push(if d < 10 {
            b'0' + d as u8
        } else {
            b'a' + (d - 10) as u8
        });
        v /= radix;
        if v == 0 {
            break;
        }
    }
    out.reverse();
    out
}

fn itoa(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (v, s, radix) = (c.arg(0), c.arg(1), c.arg(2));
    let radix = radix.clamp(2, 36);
    let mut out = Vec::new();
    if radix == 10 && (v as i32) < 0 {
        out.push(b'-');
        out.extend(digits((v as i32).unsigned_abs(), 10));
    } else {
        out.extend(digits(v, radix));
    }
    out.push(0);
    c.write_bytes(s, &out);
    c.ret(s);
    Outcome::Done
}

fn utoa(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (v, s, radix) = (c.arg(0), c.arg(1), c.arg(2));
    let mut out = digits(v, radix.clamp(2, 36));
    out.push(0);
    c.write_bytes(s, &out);
    c.ret(s);
    Outcome::Done
}

fn abs(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.arg(0) as i32;
    c.ret(v.wrapping_abs() as u32);
    Outcome::Done
}

/// `div_t` is two words, returned in `a2` and `a3` by the windowed ABI's
/// rule for small aggregates.
fn div(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (n, d) = (c.arg(0) as i32, c.arg(1) as i32);
    if d == 0 {
        c.ret2(0, n as u32);
    } else {
        c.ret2(n.wrapping_div(d) as u32, n.wrapping_rem(d) as u32);
    }
    Outcome::Done
}

/// `qsort(base, n, size, compar)`: an insertion sort in the call-out helper,
/// which calls `compar` for each comparison. C11 §7.22.5.2 asks only for
/// the order, not stability or a method.
fn qsort(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    if c.arg(1) < 2 {
        c.ret(0);
        return Outcome::Done;
    }
    c.jump(rom.helpers.entry(Kind::Qsort));
    Outcome::Done
}

/// One step of the insertion sort: the arguments are base, count, size and
/// `compar`; the state `i` and `j`, comparing elements `j - 1` and `j`.
pub(super) fn qsort_step(c: &mut NativeCall<'_, '_>, f: &mut Frame, result: Option<u32>) -> Step {
    let (base, n, size, cmp) = (f.arg(0), f.arg(1), f.arg(2), f.arg(3));
    if f.st(0) == 0 {
        f.set(0, 1);
        f.set(1, 1);
    }
    let elem = |k: u32| base.wrapping_add(k.wrapping_mul(size));
    if let Some(r) = result {
        let (i, j) = (f.st(0), f.st(1));
        let mut stepped = false;
        if r as i32 > 0 {
            let x = bytes(c, elem(j - 1), size);
            let y = bytes(c, elem(j), size);
            c.write_bytes(elem(j - 1), &y);
            c.write_bytes(elem(j), &x);
            if j > 1 {
                f.set(1, j - 1);
                stepped = true;
            }
        }
        if !stepped {
            f.set(0, i + 1);
            f.set(1, i + 1);
        }
    }
    let (i, j) = (f.st(0), f.st(1));
    if i >= n {
        return Step::Return(0);
    }
    Step::Call(cmp, [elem(j - 1), elem(j), 0, 0])
}

/// newlib's `rand`: the 64-bit LCG with Knuth's MMIX multiplier, the top
/// 31 bits returned.
fn lcg(s: u64) -> u64 {
    s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1)
}

fn rand(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = rom.with_state(|s| {
        s.rand = lcg(s.rand);
        ((s.rand >> 32) & 0x7fff_ffff) as u32
    });
    c.ret(v);
    Outcome::Done
}

fn srand(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let seed = c.arg(0);
    rom.with_state(|s| s.rand = u64::from(seed));
    c.ret(0);
    Outcome::Done
}

/// POSIX's `rand_r`: the state is one `unsigned int` the caller holds.
fn rand_r(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let p = c.arg(0);
    let s = c.read(p, 4).unwrap_or(0);
    let next = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
    c.write(p, 4, next);
    c.ret((next >> 16) & 0x7fff);
    Outcome::Done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strtol_follows_the_standard() {
        assert_eq!(parse_int(b"  -42x", 10), (42, true, 5, false));
        assert_eq!(parse_int(b"0x1F", 0), (31, false, 4, false));
        assert_eq!(parse_int(b"017", 0), (15, false, 3, false));
        assert_eq!(parse_int(b"zz", 10), (0, false, 0, false));
        assert_eq!(to_long(1 << 40, false, true), 0x7fff_ffff);
        assert_eq!(digits(255, 16), b"ff");
        assert_eq!(compare(b"abc", b"abd", false), -1);
        assert_eq!(compare(b"ABC", b"abc", true), 0);
    }
}
