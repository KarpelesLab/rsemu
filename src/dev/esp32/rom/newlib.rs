//! The ROMs' newlib: the syscall stubs that reach ESP-IDF's syscall table,
//! and the stdio core the ESP32's ROM carries (`__sfp`, `__swrite` and
//! friends, `_fflush_r`, `_fclose_r`, `__swbuf_r`), which ESP-IDF links by
//! strong assignment (`esp32.rom.newlib-funcs.ld`) and calls from the
//! toolchain's `fopen`, `vfprintf` and `putc`.
//!
//! # Sources
//!
//! What each function does is newlib's (BSD-licensed; Red Hat, the Regents
//! of the University of California and contributors): `stdio/findfp.c`,
//! `stdio.c`, `fflush.c`, `fclose.c`, `wbuf.c`, `wsetup.c`, `string/strdup_r.c`
//! and `stdlib/getenv_r.c`, as the ROM's newlib 2.2 has them. The struct
//! layouts are the toolchain's `sys/reent.h` (newlib, `_REENT_SMALL` with
//! `_REENT_BACKWARD_BINARY_COMPAT`, the ESP-IDF configuration), measured
//! with `offsetof` against Espressif's GCC: `FILE` is 104 bytes, and the ROM's
//! own `__sdidinit` and `__sglue` live in `struct _reent`'s `_reserved_0`
//! (24) and `_reserved_8` (216). The syscall table is ESP-IDF's
//! `struct syscall_stub_table` (`esp32/rom/libc_stubs.h`, Apache-2.0), which
//! ESP-IDF points `syscall_table_ptr_pro`/`_app` (ESP32, `0x3ffae024` and
//! `0x3ffae020`) or `syscall_table_ptr` (S3, `0x3fceffd4`) at.
//!
//! Anything that calls guest code — a lock, `_malloc_r`, `_write_r`, a
//! stream's own `_write` — runs in the call-out helper ([`super::callout`]).
//! A function that only forwards to the syscall table jumps there: the
//! guest function then returns straight to the ROM function's caller.

use alloc::vec::Vec;

use super::callout::{Frame, Kind, Step};
use super::libc::bytes;
use super::{Func, Rom, address_of, read_cstr};
use crate::cpu::xtensa::native::{NativeCall, Outcome};
use crate::dev::esp32::Chip;

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        ("__sfp_lock_acquire", sfp_lock_acquire as Func),
        ("__sfp_lock_release", sfp_lock_release),
        ("__sinit_lock_acquire", sinit_lock_acquire),
        ("__sinit_lock_release", sinit_lock_release),
        ("__env_lock", env_lock),
        ("__env_unlock", env_unlock),
        ("__sfp", sfp),
        ("__swrite", swrite),
        ("__sread", sread),
        ("__sseek", sseek),
        ("__sclose", sclose),
        ("__seofread", seofread),
        ("__sflush_r", sflush_r),
        ("_fflush_r", fflush_r),
        ("fflush", fflush),
        ("_fclose_r", fclose_r),
        ("fclose", fclose),
        ("__swbuf_r", swbuf_r),
        ("__swbuf", swbuf),
        ("_strdup_r", strdup_r),
        ("strdup", strdup),
        ("_strndup_r", strndup_r),
        ("strndup", strndup),
        ("_findenv_r", findenv_r),
        ("_getenv_r", getenv_r),
        ("__ascii_wctomb", ascii_wctomb),
        ("_wctomb_r", ascii_wctomb),
        ("__sccl", sccl),
        ("open", open),
        ("close", close),
        ("read", read),
        ("write", write),
        ("sbrk", sbrk),
        ("times", times),
        ("creat", creat),
        ("__sinit", sinit),
    ]);
}

// ---------------------------------------------------------------------------
// Layouts
// ---------------------------------------------------------------------------

/// `struct syscall_stub_table`'s slots.
mod sys {
    pub(super) const GETREENT: u32 = 0;
    pub(super) const MALLOC_R: u32 = 1;
    pub(super) const FREE_R: u32 = 2;
    pub(super) const READ_R: u32 = 23;
    pub(super) const WRITE_R: u32 = 21;
    pub(super) const LSEEK_R: u32 = 22;
    pub(super) const CLOSE_R: u32 = 19;
    pub(super) const LOCK_INIT_REC: u32 = 25;
    pub(super) const LOCK_CLOSE_REC: u32 = 27;
    pub(super) const LOCK_ACQ_REC: u32 = 29;
    pub(super) const LOCK_REL_REC: u32 = 33;
}

/// `FILE`'s fields.
mod file {
    pub(super) const P: u32 = 0;
    pub(super) const R: u32 = 4;
    pub(super) const W: u32 = 8;
    pub(super) const FLAGS: u32 = 12;
    pub(super) const FILE: u32 = 14;
    pub(super) const BF_BASE: u32 = 16;
    pub(super) const BF_SIZE: u32 = 20;
    pub(super) const LBFSIZE: u32 = 24;
    pub(super) const DATA: u32 = 28;
    pub(super) const COOKIE: u32 = 32;
    pub(super) const READ: u32 = 36;
    pub(super) const WRITE: u32 = 40;
    pub(super) const SEEK: u32 = 44;
    pub(super) const CLOSE: u32 = 48;
    pub(super) const UB_BASE: u32 = 52;
    pub(super) const UB_SIZE: u32 = 56;
    pub(super) const UBUF: u32 = 68;
    pub(super) const NBUF: u32 = 71;
    pub(super) const LB_BASE: u32 = 72;
    pub(super) const LB_SIZE: u32 = 76;
    pub(super) const OFFSET: u32 = 84;
    pub(super) const LOCK: u32 = 88;
    pub(super) const MBSTATE: u32 = 92;
    pub(super) const FLAGS2: u32 = 100;
    pub(super) const SIZE: u32 = 104;
}

/// `FILE` flag bits (`sys/stdio.h`... newlib's `stdio.h`).
mod flag {
    pub(super) const LBF: u32 = 0x0001;
    pub(super) const NBF: u32 = 0x0002;
    pub(super) const WR: u32 = 0x0008;
    pub(super) const RW: u32 = 0x0010;
    pub(super) const ERR: u32 = 0x0040;
    pub(super) const MBF: u32 = 0x0080;
    pub(super) const OFF: u32 = 0x1000;
    /// In `_flags2`: the stream is not locked.
    pub(super) const NLK: u32 = 0x0001;
}

/// `struct _reent`'s fields the ROM reads.
const R_ERRNO: u32 = 0;
const R_STDIN: u32 = 4;
const R_SDIDINIT: u32 = 24;
const R_CLEANUP: u32 = 40;
const R_GLUE: u32 = 216;
/// `struct _glue`: `_next`, `_niobs`, `_iobs`.
const GLUE_SIZE: u32 = 12;
/// How many `FILE`s `__sfmoreglue` adds at a time (`findfp.c`'s `NDYNAMIC`).
const NDYNAMIC: u32 = 4;

const ENOMEM: u32 = 12;
const EBADF: u32 = 9;
const EILSEQ: u32 = 138;
const EOF: u32 = u32::MAX;

/// The ESP32's ROM newlib data (`esp32.rom.newlib-data.ld`).
const ESP32_SFP_LOCK: u32 = 0x3ffa_e0ac;
const ESP32_SINIT_LOCK: u32 = 0x3ffa_e0a8;
const ESP32_ENV_LOCK: u32 = 0x3ffa_e0b8;
const ESP32_ENVIRON: u32 = 0x3ffa_e0b4;
const ESP32_GLOBAL_IMPURE: u32 = 0x3ffa_e0b0;

fn rd(c: &mut NativeCall<'_, '_>, a: u32) -> u32 {
    c.read(a, 4).unwrap_or(0)
}

fn rd16(c: &mut NativeCall<'_, '_>, a: u32) -> u32 {
    c.read(a, 2).unwrap_or(0)
}

fn wr(c: &mut NativeCall<'_, '_>, a: u32, v: u32) {
    c.write(a, 4, v);
}

fn wr16(c: &mut NativeCall<'_, '_>, a: u32, v: u32) {
    c.write(a, 2, v & 0xffff);
}

/// The syscall table's function in `slot`, for the calling core.
fn table(rom: &Rom, c: &mut NativeCall<'_, '_>, slot: u32) -> u32 {
    let ptr = match rom.chip() {
        Chip::Esp32 => {
            if super::sys::core(c) == 0 {
                0x3ffa_e024
            } else {
                0x3ffa_e020
            }
        }
        Chip::Esp32S3 => 0x3fce_ffd4,
    };
    let t = rd(c, ptr);
    if t == 0 {
        return 0;
    }
    rd(c, t + 4 * slot)
}

/// Continue in `target` with the call's registers as they are: it returns
/// to the ROM function's caller. `args` replace argument words first.
fn tail(rom: &Rom, c: &mut NativeCall<'_, '_>, target: u32, args: &[(u32, u32)]) -> Outcome {
    if target == 0 {
        return rom.unmodelled(c, c.pc());
    }
    let n = c.callinc() * 4;
    for &(i, v) in args {
        c.set_a(n + 2 + i, v);
    }
    c.jump(target);
    Outcome::Done
}

fn lock_on(rom: &Rom, c: &mut NativeCall<'_, '_>, slot: u32, lock: u32) -> Outcome {
    let t = table(rom, c, slot);
    tail(rom, c, t, &[(0, lock)])
}

fn sfp_lock_acquire(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    lock_on(rom, c, sys::LOCK_ACQ_REC, ESP32_SFP_LOCK)
}
fn sfp_lock_release(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    lock_on(rom, c, sys::LOCK_REL_REC, ESP32_SFP_LOCK)
}
fn sinit_lock_acquire(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    lock_on(rom, c, sys::LOCK_ACQ_REC, ESP32_SINIT_LOCK)
}
fn sinit_lock_release(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    lock_on(rom, c, sys::LOCK_REL_REC, ESP32_SINIT_LOCK)
}
fn env_lock(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    lock_on(rom, c, sys::LOCK_ACQ_REC, ESP32_ENV_LOCK)
}
fn env_unlock(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    lock_on(rom, c, sys::LOCK_REL_REC, ESP32_ENV_LOCK)
}

// ---------------------------------------------------------------------------
// The stdio core
// ---------------------------------------------------------------------------

/// Hand the call to the call-out helper.
fn callout(rom: &Rom, c: &mut NativeCall<'_, '_>, kind: Kind) -> Outcome {
    c.jump(rom.helpers.entry(kind));
    Outcome::Done
}

fn sfp(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Sfp)
}

/// `__swrite(ptr, cookie, buf, n)`: the stream is the cookie; append mode's
/// seek to the end is not modelled (no ESP-IDF stream asks for it); then
/// `_write_r(ptr, fp->_file, buf, n)`.
fn swrite(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let fp = c.arg(1);
    let flags = rd16(c, fp + file::FLAGS);
    wr16(c, fp + file::FLAGS, flags & !flag::OFF);
    let fd = rd16(c, fp + file::FILE) as u16 as i16 as i32 as u32;
    let t = table(rom, c, sys::WRITE_R);
    tail(rom, c, t, &[(1, fd)])
}

fn sread(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Sread)
}

fn sseek(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Sseek)
}

/// `__sclose(ptr, cookie)`: `_close_r(ptr, fp->_file)`.
fn sclose(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let fp = c.arg(1);
    let fd = rd16(c, fp + file::FILE) as u16 as i16 as i32 as u32;
    let t = table(rom, c, sys::CLOSE_R);
    tail(rom, c, t, &[(1, fd)])
}

/// `__seofread`: a read that always finds the end.
fn seofread(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(0);
    Outcome::Done
}

fn sflush_r(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Sflush)
}
fn fflush_r(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Flush)
}
fn fflush(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Fflush)
}
fn fclose_r(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Fclose)
}
fn fclose(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::FcloseNr)
}
fn swbuf_r(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Swbuf)
}
fn swbuf(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SwbufNr)
}
fn strdup_r(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Strdup)
}
fn strdup(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::StrdupNr)
}
fn strndup_r(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Strndup)
}
fn strndup(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::StrndupNr)
}

fn open(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SysOpen)
}
fn close(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SysClose)
}
fn read(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SysRead)
}
fn write(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SysWrite)
}
fn sbrk(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SysSbrk)
}
fn times(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::SysTimes)
}
fn creat(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Creat)
}
fn sinit(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    callout(rom, c, Kind::Sinit)
}

/// `__sinit(s)`: the reent's standard streams, under `__sinit_lock` —
/// three `FILE`s from `__sfp` (the `_REENT_SMALL` layout keeps pointers),
/// set up by `findfp.c`'s `std()`: stdin read-only on fd 0, stdout
/// line-buffered on fd 1, stderr read-write and unbuffered on fd 2, each
/// with the ROM's own `__sread`/`__swrite`/`__sseek`/`__sclose`.
///
/// State: 0 start, 1 locked, 2..4 a stream back from `__sfp`, 5 released.
fn sinit_step(rom: &Rom, c: &mut NativeCall<'_, '_>, f: &mut Frame, result: Option<u32>) -> Step {
    let s = f.arg(0);
    match f.st(0) {
        0 => {
            f.set(0, 1);
            let t = table(rom, c, sys::LOCK_ACQ_REC);
            Step::Call(t, [ESP32_SINIT_LOCK, 0, 0, 0])
        }
        1 => {
            if rd(c, s + R_SDIDINIT) != 0 {
                f.set(0, 5);
                let t = table(rom, c, sys::LOCK_REL_REC);
                return Step::Call(t, [ESP32_SINIT_LOCK, 0, 0, 0]);
            }
            wr(c, s + R_CLEANUP, rom_fn(rom, "_cleanup_r"));
            for off in [0, 4, 8] {
                wr(c, s + R_GLUE + off, 0);
            }
            if s == rd(c, ESP32_GLOBAL_IMPURE) {
                wr(c, s + R_SDIDINIT, 1);
            }
            f.set(0, 2);
            Step::Call(rom_fn(rom, "__sfp"), [s, 0, 0, 0])
        }
        n @ 2..=4 => {
            wr(c, s + R_STDIN + 4 * (n - 2), result.unwrap_or(0));
            if n < 4 {
                f.set(0, n + 1);
                return Step::Call(rom_fn(rom, "__sfp"), [s, 0, 0, 0]);
            }
            let streams = [
                (0, 0x0004),
                (1, flag::WR | flag::LBF),
                (2, flag::RW | flag::NBF),
            ];
            for (fd, flags) in streams {
                let fp = rd(c, s + R_STDIN + 4 * fd);
                if fp == 0 {
                    continue;
                }
                for off in [
                    file::P,
                    file::R,
                    file::W,
                    file::BF_BASE,
                    file::BF_SIZE,
                    file::LBFSIZE,
                ] {
                    wr(c, fp + off, 0);
                }
                wr16(c, fp + file::FLAGS, flags);
                wr16(c, fp + file::FILE, fd);
                wr(c, fp + file::FLAGS2, 0);
                wr(c, fp + file::MBSTATE, 0);
                wr(c, fp + file::MBSTATE + 4, 0);
                wr(c, fp + file::DATA, s);
                wr(c, fp + file::COOKIE, fp);
                wr(c, fp + file::READ, rom_fn(rom, "__sread"));
                wr(c, fp + file::WRITE, rom_fn(rom, "__swrite"));
                wr(c, fp + file::SEEK, rom_fn(rom, "__sseek"));
                wr(c, fp + file::CLOSE, rom_fn(rom, "__sclose"));
            }
            wr(c, s + R_SDIDINIT, 1);
            f.set(0, 5);
            let t = table(rom, c, sys::LOCK_REL_REC);
            Step::Call(t, [ESP32_SINIT_LOCK, 0, 0, 0])
        }
        _ => Step::Return(0),
    }
}

/// The non-reentrant system calls (`open(path, flags, mode)` and the rest):
/// `__getreent()`, then the reentrant one from the syscall table with the
/// reent first. `creat(path, mode)` is `open(path, O_WRONLY | O_CREAT |
/// O_TRUNC, mode)` (newlib's `creat.c`; `fcntl.h`'s 1, 0x200, 0x400).
fn sys_nr_step(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    kind: Kind,
    f: &mut Frame,
    result: Option<u32>,
) -> Step {
    match f.st(0) {
        0 => {
            f.set(0, 1);
            let t = table(rom, c, sys::GETREENT);
            Step::Call(t, [0; 4])
        }
        1 => {
            f.set(0, 2);
            let r = result.unwrap_or(0);
            let (slot, args) = match kind {
                Kind::SysOpen => (20, [r, f.arg(0), f.arg(1), f.arg(2)]),
                Kind::SysClose => (sys::CLOSE_R, [r, f.arg(0), 0, 0]),
                Kind::SysRead => (sys::READ_R, [r, f.arg(0), f.arg(1), f.arg(2)]),
                Kind::SysWrite => (sys::WRITE_R, [r, f.arg(0), f.arg(1), f.arg(2)]),
                Kind::SysSbrk => (15, [r, f.arg(0), 0, 0]),
                Kind::SysTimes => (8, [r, f.arg(0), 0, 0]),
                _ => (20, [r, f.arg(0), 0x601, f.arg(1)]),
            };
            let t = table(rom, c, slot);
            Step::Call(t, args)
        }
        _ => Step::Return(result.unwrap_or(0)),
    }
}

/// A ROM function's address, for a call to it from a step.
fn rom_fn(rom: &Rom, name: &str) -> u32 {
    address_of(rom.chip(), name).unwrap_or(0)
}

/// One step of a newlib call-out. The state word 0 is where the kind's
/// sequence stands.
pub(super) fn step(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    kind: Kind,
    f: &mut Frame,
    result: Option<u32>,
) -> Step {
    match kind {
        Kind::Sfp => sfp_step(rom, c, f, result),
        Kind::Sread => {
            // `__sread(ptr, cookie, buf, n)`: `_read_r`, then the offset.
            let fp = f.arg(1);
            match result {
                None => {
                    let fd = rd16(c, fp + file::FILE) as u16 as i16 as i32 as u32;
                    let t = table(rom, c, sys::READ_R);
                    Step::Call(t, [f.arg(0), fd, f.arg(2), f.arg(3)])
                }
                Some(r) => {
                    if (r as i32) >= 0 {
                        let off = rd(c, fp + file::OFFSET);
                        wr(c, fp + file::OFFSET, off.wrapping_add(r));
                    } else {
                        let flags = rd16(c, fp + file::FLAGS);
                        wr16(c, fp + file::FLAGS, flags & !flag::OFF);
                    }
                    Step::Return(r)
                }
            }
        }
        Kind::Sseek => {
            // `__sseek(ptr, cookie, offset, whence)`: `_lseek_r`, then the
            // stream's idea of where it is.
            let fp = f.arg(1);
            match result {
                None => {
                    let fd = rd16(c, fp + file::FILE) as u16 as i16 as i32 as u32;
                    let t = table(rom, c, sys::LSEEK_R);
                    Step::Call(t, [f.arg(0), fd, f.arg(2), f.arg(3)])
                }
                Some(r) => {
                    let flags = rd16(c, fp + file::FLAGS);
                    if r == u32::MAX {
                        wr16(c, fp + file::FLAGS, flags & !flag::OFF);
                    } else {
                        wr16(c, fp + file::FLAGS, flags | flag::OFF);
                        wr(c, fp + file::OFFSET, r);
                    }
                    Step::Return(r)
                }
            }
        }
        Kind::Sflush => sflush_step(c, f, result),
        Kind::Flush => flush_step(rom, c, f, result, f.arg(0), f.arg(1)),
        Kind::Fflush => fflush_step(rom, c, f, result),
        Kind::Fclose | Kind::FcloseNr => fclose_step(rom, c, kind, f, result),
        Kind::Swbuf | Kind::SwbufNr => swbuf_step(rom, c, kind, f, result),
        Kind::Strdup | Kind::StrdupNr | Kind::Strndup | Kind::StrndupNr => {
            strdup_step(rom, c, kind, f, result)
        }
        Kind::SysOpen
        | Kind::SysClose
        | Kind::SysRead
        | Kind::SysWrite
        | Kind::SysSbrk
        | Kind::SysTimes
        | Kind::Creat => sys_nr_step(rom, c, kind, f, result),
        Kind::Sinit => sinit_step(rom, c, f, result),
        Kind::Printf | Kind::Qsort => Step::Return(0),
    }
}

/// `__sfp(d)`: a free `FILE` from the global reent's glue, more glue from
/// `_malloc_r` when every one is taken, under `__sfp_lock`.
///
/// State: 0 start, 1 locked, 2 the slot's lock made, 3 more glue allocated,
/// 4 released with a slot, 5 released without one; word 1 the slot or the
/// last glue, word 2 the global reent.
fn sfp_step(rom: &Rom, c: &mut NativeCall<'_, '_>, f: &mut Frame, result: Option<u32>) -> Step {
    let d = f.arg(0);
    match f.st(0) {
        0 => {
            f.set(2, rd(c, ESP32_GLOBAL_IMPURE));
            f.set(0, 1);
            let t = table(rom, c, sys::LOCK_ACQ_REC);
            Step::Call(t, [ESP32_SFP_LOCK, 0, 0, 0])
        }
        1 | 3 => {
            if f.st(0) == 3 {
                // `__sfmoreglue`: link the new glue, its FILEs zeroed.
                let g = result.unwrap_or(0);
                if g == 0 {
                    wr(c, d + R_ERRNO, ENOMEM);
                    f.set(0, 5);
                    let t = table(rom, c, sys::LOCK_REL_REC);
                    return Step::Call(t, [ESP32_SFP_LOCK, 0, 0, 0]);
                }
                wr(c, g, 0);
                wr(c, g + 4, NDYNAMIC);
                wr(c, g + 8, g + GLUE_SIZE);
                super::libc::fill(c, g + GLUE_SIZE, 0, NDYNAMIC * file::SIZE);
                let last = f.st(1);
                wr(c, last, g);
            }
            // Scan the glue chain from the global reent's.
            let mut g = f.st(2) + R_GLUE;
            let mut found = 0;
            for _ in 0..4096 {
                let n = rd(c, g + 4);
                let iobs = rd(c, g + 8);
                for k in 0..n.min(4096) {
                    let fp = iobs + k * file::SIZE;
                    if rd16(c, fp + file::FLAGS) == 0 {
                        found = fp;
                        break;
                    }
                }
                if found != 0 {
                    break;
                }
                let next = rd(c, g);
                if next == 0 {
                    break;
                }
                g = next;
            }
            if found == 0 {
                // `__sfmoreglue(d, NDYNAMIC)`.
                f.set(1, g);
                f.set(0, 3);
                let t = table(rom, c, sys::MALLOC_R);
                return Step::Call(t, [d, GLUE_SIZE + NDYNAMIC * file::SIZE, 0, 0]);
            }
            wr16(c, found + file::FILE, 0xffff);
            wr16(c, found + file::FLAGS, 1);
            wr(c, found + file::FLAGS2, 0);
            f.set(1, found);
            f.set(0, 2);
            let t = table(rom, c, sys::LOCK_INIT_REC);
            Step::Call(t, [found + file::LOCK, 0, 0, 0])
        }
        2 => {
            f.set(0, 4);
            let t = table(rom, c, sys::LOCK_REL_REC);
            Step::Call(t, [ESP32_SFP_LOCK, 0, 0, 0])
        }
        4 => {
            let fp = f.st(1);
            for off in [
                file::P,
                file::W,
                file::R,
                file::BF_BASE,
                file::BF_SIZE,
                file::LBFSIZE,
                file::UB_BASE,
                file::UB_SIZE,
                file::LB_BASE,
                file::LB_SIZE,
                file::MBSTATE,
                file::MBSTATE + 4,
            ] {
                wr(c, fp + off, 0);
            }
            Step::Return(fp)
        }
        _ => Step::Return(0),
    }
}

/// `__sflush_r(ptr, fp)`: write out what the buffer holds through the
/// stream's `_write`. A read stream's unread input is dropped (the seek
/// back that newlib does for a seekable one is not modelled).
///
/// State: 0 start, 1 writing; word 1 where, word 2 how much is left.
fn sflush_step(c: &mut NativeCall<'_, '_>, f: &mut Frame, result: Option<u32>) -> Step {
    let (ptr, fp) = (f.arg(0), f.arg(1));
    let flags = rd16(c, fp + file::FLAGS);
    if f.st(0) == 0 {
        if flags & flag::WR == 0 {
            if (rd(c, fp + file::R) as i32) > 0 {
                wr(c, fp + file::R, 0);
                let base = rd(c, fp + file::BF_BASE);
                wr(c, fp + file::P, base);
            }
            return Step::Return(0);
        }
        let p = rd(c, fp + file::BF_BASE);
        if p == 0 {
            return Step::Return(0);
        }
        let n = rd(c, fp + file::P).wrapping_sub(p);
        wr(c, fp + file::P, p);
        let w = if flags & (flag::LBF | flag::NBF) != 0 {
            0
        } else {
            rd(c, fp + file::BF_SIZE)
        };
        wr(c, fp + file::W, w);
        f.set(0, 1);
        f.set(1, p);
        f.set(2, n);
    } else if let Some(t) = result {
        if (t as i32) <= 0 {
            wr16(c, fp + file::FLAGS, flags | flag::ERR);
            return Step::Return(EOF);
        }
        f.set(1, f.st(1).wrapping_add(t));
        f.set(2, f.st(2).wrapping_sub(t));
    }
    if (f.st(2) as i32) > 0 {
        let write = rd(c, fp + file::WRITE);
        let cookie = rd(c, fp + file::COOKIE);
        return Step::Call(write, [ptr, cookie, f.st(1), f.st(2)]);
    }
    Step::Return(0)
}

/// `_fflush_r(ptr, fp)`: `__sflush_r` under the stream's lock.
///
/// State: 0 start, 1 locked, 2 flushed (word 1 its result), 3 unlocked.
fn flush_step(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    f: &mut Frame,
    result: Option<u32>,
    ptr: u32,
    fp: u32,
) -> Step {
    let locks = rd(c, fp + file::FLAGS2) & flag::NLK == 0;
    loop {
        match f.st(0) {
            0 => {
                if rd16(c, fp + file::FLAGS) == 0 {
                    return Step::Return(0);
                }
                f.set(0, 1);
                if locks {
                    let t = table(rom, c, sys::LOCK_ACQ_REC);
                    return Step::Call(t, [fp + file::LOCK, 0, 0, 0]);
                }
            }
            1 => {
                f.set(0, 2);
                return Step::Call(rom_fn(rom, "__sflush_r"), [ptr, fp, 0, 0]);
            }
            2 => {
                f.set(1, result.unwrap_or(0));
                f.set(0, 3);
                if locks {
                    let t = table(rom, c, sys::LOCK_REL_REC);
                    return Step::Call(t, [fp + file::LOCK, 0, 0, 0]);
                }
            }
            _ => return Step::Return(f.st(1)),
        }
    }
}

/// `fflush(fp)`: `_fflush_r(_REENT, fp)`, or every stream in the global
/// reent's glue for a null `fp`.
///
/// State: 0 start, 1 have the reent (word 1), 2 walking (word 2 the glue,
/// word 3 the index, word 4 the result so far).
fn fflush_step(rom: &Rom, c: &mut NativeCall<'_, '_>, f: &mut Frame, result: Option<u32>) -> Step {
    let fp = f.arg(0);
    match f.st(0) {
        0 => {
            f.set(0, 1);
            let t = table(rom, c, sys::GETREENT);
            Step::Call(t, [0; 4])
        }
        1 => {
            let ptr = result.unwrap_or(0);
            f.set(1, ptr);
            if fp != 0 {
                f.set(0, 9);
                return Step::Call(rom_fn(rom, "_fflush_r"), [ptr, fp, 0, 0]);
            }
            let g = rd(c, ESP32_GLOBAL_IMPURE) + R_GLUE;
            f.set(2, g);
            f.set(3, 0);
            f.set(4, 0);
            f.set(0, 2);
            walk_next(rom, c, f, None)
        }
        2 => walk_next(rom, c, f, result),
        _ => Step::Return(result.unwrap_or(0)),
    }
}

/// The next stream of `fflush(NULL)`'s walk.
fn walk_next(rom: &Rom, c: &mut NativeCall<'_, '_>, f: &mut Frame, result: Option<u32>) -> Step {
    if result.is_some_and(|r| r != 0) {
        f.set(4, EOF);
    }
    let mut g = f.st(2);
    let mut k = f.st(3);
    for _ in 0..4096 {
        if g == 0 {
            break;
        }
        let n = rd(c, g + 4);
        if k < n {
            let fp = rd(c, g + 8) + k * file::SIZE;
            f.set(2, g);
            f.set(3, k + 1);
            let flags = rd16(c, fp + file::FLAGS);
            if flags != 0 && flags != 0xffff {
                return Step::Call(rom_fn(rom, "_fflush_r"), [f.st(1), fp, 0, 0]);
            }
            k += 1;
            continue;
        }
        g = rd(c, g);
        k = 0;
    }
    Step::Return(f.st(4))
}

/// `_fclose_r(ptr, fp)` and `fclose(fp)`: flush, close, free the buffers,
/// give the slot back.
///
/// State: 0 start (`fclose` first asks for the reent), 1 locked, 2 flushed,
/// 3 closed, 4..6 freeing, 7 holding `__sfp_lock`, 8 unlocked, 9 lock
/// closed, 10 done; word 1 the result, word 2 the reent, word 3 whether
/// the stream locks.
fn fclose_step(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    kind: Kind,
    f: &mut Frame,
    mut result: Option<u32>,
) -> Step {
    let (fp, nr) = if kind == Kind::FcloseNr {
        (f.arg(0), true)
    } else {
        (f.arg(1), false)
    };
    loop {
        let st = f.st(0);
        match st {
            0 => {
                if nr && f.st(5) == 0 {
                    f.set(5, 1);
                    let t = table(rom, c, sys::GETREENT);
                    return Step::Call(t, [0; 4]);
                }
                let ptr = if nr { result.unwrap_or(0) } else { f.arg(0) };
                result = None;
                f.set(2, ptr);
                if fp == 0 {
                    return Step::Return(0);
                }
                let locks = rd(c, fp + file::FLAGS2) & flag::NLK == 0;
                f.set(3, u32::from(locks));
                f.set(0, 1);
                if locks {
                    let t = table(rom, c, sys::LOCK_ACQ_REC);
                    return Step::Call(t, [fp + file::LOCK, 0, 0, 0]);
                }
            }
            1 => {
                let flags = rd16(c, fp + file::FLAGS);
                if flags == 0 {
                    f.set(1, 0);
                    f.set(0, 10);
                    if f.st(3) != 0 {
                        let t = table(rom, c, sys::LOCK_REL_REC);
                        return Step::Call(t, [fp + file::LOCK, 0, 0, 0]);
                    }
                    continue;
                }
                f.set(0, 2);
                if flags & flag::WR != 0 {
                    return Step::Call(rom_fn(rom, "__sflush_r"), [f.st(2), fp, 0, 0]);
                }
                result = Some(0);
            }
            2 => {
                f.set(1, result.take().unwrap_or(0));
                f.set(0, 3);
                let close = rd(c, fp + file::CLOSE);
                if close != 0 {
                    let cookie = rd(c, fp + file::COOKIE);
                    return Step::Call(close, [f.st(2), cookie, 0, 0]);
                }
            }
            3 => {
                if result.take().is_some_and(|r| (r as i32) < 0) {
                    f.set(1, EOF);
                }
                f.set(0, 4);
                let flags = rd16(c, fp + file::FLAGS);
                if flags & flag::MBF != 0 {
                    let base = rd(c, fp + file::BF_BASE);
                    let t = table(rom, c, sys::FREE_R);
                    return Step::Call(t, [f.st(2), base, 0, 0]);
                }
            }
            4 => {
                f.set(0, 5);
                let ub = rd(c, fp + file::UB_BASE);
                if ub != 0 && ub != fp + file::UBUF {
                    wr(c, fp + file::UB_BASE, 0);
                    let t = table(rom, c, sys::FREE_R);
                    return Step::Call(t, [f.st(2), ub, 0, 0]);
                }
            }
            5 => {
                f.set(0, 6);
                let lb = rd(c, fp + file::LB_BASE);
                if lb != 0 {
                    wr(c, fp + file::LB_BASE, 0);
                    let t = table(rom, c, sys::FREE_R);
                    return Step::Call(t, [f.st(2), lb, 0, 0]);
                }
            }
            6 => {
                f.set(0, 7);
                let t = table(rom, c, sys::LOCK_ACQ_REC);
                return Step::Call(t, [ESP32_SFP_LOCK, 0, 0, 0]);
            }
            7 => {
                wr16(c, fp + file::FLAGS, 0);
                f.set(0, 8);
                if f.st(3) != 0 {
                    let t = table(rom, c, sys::LOCK_REL_REC);
                    return Step::Call(t, [fp + file::LOCK, 0, 0, 0]);
                }
            }
            8 => {
                f.set(0, 9);
                let t = table(rom, c, sys::LOCK_CLOSE_REC);
                return Step::Call(t, [fp + file::LOCK, 0, 0, 0]);
            }
            9 => {
                f.set(0, 10);
                let t = table(rom, c, sys::LOCK_REL_REC);
                return Step::Call(t, [ESP32_SFP_LOCK, 0, 0, 0]);
            }
            _ => return Step::Return(f.st(1)),
        }
    }
}

/// `__swbuf_r(ptr, c, fp)` and `__swbuf(c, fp)`: a character into a full
/// buffer — flush, store, and flush again at a full buffer or a line-buffered
/// newline. A stream not yet set up for writing is set up unbuffered on its
/// one-byte `_nbuf` (what `__smakebuf_r` falls back to); ESP-IDF sets its
/// standard streams up itself before any of this runs.
///
/// State: 0 start, 1 flushed before storing, 2 flushed after; word 1 the
/// reent, word 2 the character.
fn swbuf_step(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    kind: Kind,
    f: &mut Frame,
    mut result: Option<u32>,
) -> Step {
    let (ch, fp) = if kind == Kind::SwbufNr {
        (f.arg(0) & 0xff, f.arg(1))
    } else {
        (f.arg(1) & 0xff, f.arg(2))
    };
    loop {
        match f.st(0) {
            0 => {
                if kind == Kind::SwbufNr && f.st(5) == 0 {
                    f.set(5, 1);
                    let t = table(rom, c, sys::GETREENT);
                    return Step::Call(t, [0; 4]);
                }
                let ptr = if kind == Kind::SwbufNr {
                    result.take().unwrap_or(0)
                } else {
                    f.arg(0)
                };
                f.set(1, ptr);
                let lbf = rd(c, fp + file::LBFSIZE);
                wr(c, fp + file::W, lbf);
                let mut flags = rd16(c, fp + file::FLAGS);
                if flags & flag::WR == 0 || rd(c, fp + file::BF_BASE) == 0 {
                    // `__swsetup_r`.
                    if flags & flag::WR == 0 && flags & flag::RW == 0 {
                        wr16(c, fp + file::FLAGS, flags | flag::ERR);
                        wr(c, ptr + R_ERRNO, EBADF);
                        return Step::Return(EOF);
                    }
                    flags |= flag::WR;
                    if rd(c, fp + file::BF_BASE) == 0 {
                        flags |= flag::NBF;
                        wr(c, fp + file::BF_BASE, fp + file::NBUF);
                        wr(c, fp + file::P, fp + file::NBUF);
                        wr(c, fp + file::BF_SIZE, 1);
                    }
                    wr16(c, fp + file::FLAGS, flags);
                    wr(c, fp + file::LBFSIZE, 0);
                    wr(c, fp + file::W, 0);
                }
                let n = rd(c, fp + file::P).wrapping_sub(rd(c, fp + file::BF_BASE));
                f.set(0, 1);
                if n as i32 >= rd(c, fp + file::BF_SIZE) as i32 {
                    return Step::Call(rom_fn(rom, "_fflush_r"), [ptr, fp, 0, 0]);
                }
                result = Some(0);
            }
            1 => {
                if result.take().is_some_and(|r| r != 0) {
                    return Step::Return(EOF);
                }
                let w = rd(c, fp + file::W);
                wr(c, fp + file::W, w.wrapping_sub(1));
                let p = rd(c, fp + file::P);
                c.write(p, 1, ch);
                wr(c, fp + file::P, p.wrapping_add(1));
                let n = p.wrapping_add(1).wrapping_sub(rd(c, fp + file::BF_BASE));
                let flags = rd16(c, fp + file::FLAGS);
                f.set(0, 2);
                if n == rd(c, fp + file::BF_SIZE)
                    || (flags & flag::LBF != 0 && ch == u32::from(b'\n'))
                {
                    return Step::Call(rom_fn(rom, "_fflush_r"), [f.st(1), fp, 0, 0]);
                }
                result = Some(0);
            }
            _ => {
                if result.is_some_and(|r| r != 0) {
                    return Step::Return(EOF);
                }
                return Step::Return(ch);
            }
        }
    }
}

/// `_strdup_r(r, s)`, `strdup(s)`, `_strndup_r(r, s, n)`, `strndup(s, n)`:
/// `_malloc_r` then the copy.
fn strdup_step(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    kind: Kind,
    f: &mut Frame,
    result: Option<u32>,
) -> Step {
    let nr = matches!(kind, Kind::StrdupNr | Kind::StrndupNr);
    let first = u32::from(!nr) as usize;
    let s = f.arg(first);
    let max = if matches!(kind, Kind::Strndup | Kind::StrndupNr) {
        f.arg(first + 1) as usize
    } else {
        1 << 20
    };
    match f.st(0) {
        0 if nr => {
            f.set(0, 1);
            let t = table(rom, c, sys::GETREENT);
            Step::Call(t, [0; 4])
        }
        0 | 1 => {
            let ptr = if nr { result.unwrap_or(0) } else { f.arg(0) };
            let len = read_cstr(c, s, max).len() as u32;
            f.set(0, 2);
            let t = table(rom, c, sys::MALLOC_R);
            Step::Call(t, [ptr, len + 1, 0, 0])
        }
        _ => {
            let p = result.unwrap_or(0);
            if p != 0 {
                let mut text = read_cstr(c, s, max);
                text.push(0);
                c.write_bytes(p, &text);
            }
            Step::Return(p)
        }
    }
}

// ---------------------------------------------------------------------------
// The rest: no guest calls
// ---------------------------------------------------------------------------

/// `_findenv_r(r, name, &offset)`: the value of `name` in `environ`, and its
/// index. The environment lock is not taken: nothing here can run between
/// its acquire and release.
fn findenv_at(c: &mut NativeCall<'_, '_>, name: u32, offset: u32) -> u32 {
    let key = read_cstr(c, name, 256);
    let env = rd(c, ESP32_ENVIRON);
    if env == 0 || key.contains(&b'=') {
        return 0;
    }
    for i in 0..4096u32 {
        let entry = rd(c, env + 4 * i);
        if entry == 0 {
            break;
        }
        let text = read_cstr(c, entry, 1024);
        if text.len() > key.len() && text.starts_with(&key) && text[key.len()] == b'=' {
            if offset != 0 {
                wr(c, offset, i);
            }
            return entry + key.len() as u32 + 1;
        }
    }
    0
}

fn findenv_r(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (name, offset) = (c.arg(1), c.arg(2));
    let v = findenv_at(c, name, offset);
    c.ret(v);
    Outcome::Done
}

fn getenv_r(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let name = c.arg(1);
    let v = findenv_at(c, name, 0);
    c.ret(v);
    Outcome::Done
}

/// `__ascii_wctomb(r, s, wchar, state)` (and `_wctomb_r` in the "C"
/// locale): one byte, or `EILSEQ` past 255.
fn ascii_wctomb(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (r, s, wc) = (c.arg(0), c.arg(1), c.arg(2));
    if s == 0 {
        c.ret(0);
    } else if wc > 255 {
        wr(c, r + R_ERRNO, EILSEQ);
        c.ret(EOF);
    } else {
        c.write(s, 1, wc);
        c.ret(1);
    }
    Outcome::Done
}

/// `__sccl(tab, fmt)`: the `%[...]` set of `scanf` — `tab[c]` 1 for a
/// member, 0 not, both inverted after `^`; a `]` first is a member, `a-z`
/// a range (a `-` before `]` or a smaller character is itself) — returning
/// the format past the closing `]`, or at the NUL that cut it short.
fn sccl(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (tab, fmt) = (c.arg(0), c.arg(1));
    let spec = bytes(c, fmt, 300);
    let at = |i: usize| u32::from(spec.get(i).copied().unwrap_or(0));
    let mut i = 0usize;
    let mut ch = at(i);
    i += 1;
    let mut v = 0u8;
    if ch == u32::from(b'^') {
        v = 1;
        ch = at(i);
        i += 1;
    }
    let mut set = [v; 256];
    if ch == 0 {
        c.write_bytes(tab, &set);
        c.ret(fmt.wrapping_add(i as u32 - 1));
        return Outcome::Done;
    }
    let v = 1 - v;
    let end = loop {
        set[(ch & 0xff) as usize] = v;
        let mut n = at(i);
        i += 1;
        loop {
            match n {
                0 => break,
                0x2d => {
                    let hi = at(i);
                    if hi == u32::from(b']') || hi < ch {
                        ch = u32::from(b'-');
                        break;
                    }
                    i += 1;
                    while ch < hi {
                        ch += 1;
                        set[(ch & 0xff) as usize] = v;
                    }
                    n = at(i);
                    i += 1;
                }
                0x5d => break,
                _ => {
                    ch = n;
                    break;
                }
            }
        }
        if n == 0 {
            break i - 1;
        }
        if n == u32::from(b']') {
            break i;
        }
        if i > 290 {
            break i;
        }
    };
    c.write_bytes(tab, &set);
    c.ret(fmt.wrapping_add(end as u32));
    Outcome::Done
}
