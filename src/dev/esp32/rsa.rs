//! The RSA (big-number) accelerator of the ESP32 (`0x3ff02000`) and the
//! ESP32-S3 (`0x6003c000`), one class for both: the `chip` property picks
//! the layout.
//!
//! Both parts have four 128-word memory blocks — `RSA_M_MEM` (`0x000`),
//! `RSA_Z_MEM` (`0x200`), `RSA_Y_MEM` (`0x400`) and `RSA_X_MEM` (`0x600`) —
//! holding numbers as base-2³² digits, least significant first, and an
//! `RSA_M_PRIME` register (`0x800`) with M′ = −M⁻¹ mod 2³². Software also
//! supplies r = R² mod M in `RSA_Z_MEM`, R = 2^(32n). The model computes
//! the way the TRMs describe the hardware — word-serial Montgomery products
//! using the guest's M′ and r — so a correct M′ and r give the exact result
//! and wrong ones give a wrong one, as on silicon.
//!
//! **ESP32** — TRM v5.9 chapter 15 (RSA Accelerator), offsets from
//! `soc/hwcrypto_reg.h`:
//!
//! * `RSA_MODEXP_MODE` (`0x804`) is N/512 − 1, operands of 512 to 4096
//!   bits; `RSA_MODEXP_START` (`0x808`) computes Z = X^Y mod M (§15.3.2),
//!   leaving X in Montgomery form in `RSA_X_MEM`.
//! * `RSA_MULT_MODE` (`0x80c`) below 8 is N/512 − 1 and
//!   `RSA_MULT_START` (`0x810`) is one Montgomery product,
//!   Z = X·Z·R⁻¹ mod M: run once with r in Z and again with Y in X, it is
//!   the two-round modular multiplication of §15.3.3. From 8 up it is
//!   2N/512 − 1 + 8 and the start is a plain product Z = X·Y of N-bit X (in
//!   the low half of `RSA_X_MEM`) and Y (in the high half of `RSA_Z_MEM`),
//!   2N bits long (§15.3.4).
//! * `RSA_INTERRUPT` (`0x814`) reads 1 once an operation has finished and
//!   drives `irq`; writing 1 clears it. `RSA_CLEAN` (`0x818`) reads 1: the
//!   memories are cleared at reset in no time.
//!
//! **ESP32-S3** — TRM v1.8 chapter 20 (RSA Accelerator), offsets from
//! `soc/hwcrypto_reg.h`:
//!
//! * `RSA_MODE` (`0x804`) is N/32 − 1, operands of 32 to 4096 bits.
//! * `RSA_MODEXP_START` (`0x80c`): Z = X^Y mod M (§20.3.1). With
//!   `RSA_SEARCH_ENABLE` (`0x824`) set, exponent bits above
//!   `RSA_SEARCH_POS` (`0x828`) are ignored, which is the option's documented
//!   effect (a position below the top set bit gives the wrong answer, there
//!   as here). `RSA_CONSTANT_TIME` (`0x820`) only changes the timing, which
//!   is not modelled, so it is stored.
//! * `RSA_MODMULT_START` (`0x810`): Z = X·Y mod M in one go (§20.3.2).
//! * `RSA_MULT_START` (`0x814`): Z = X·Y, with `RSA_MODE` = 2N/32 − 1, X in
//!   the low words of `RSA_X_MEM` and Y in the high half of `RSA_Z_MEM`
//!   (§20.3.3).
//! * `RSA_CLEAN` (`0x808`) and `RSA_IDLE` (`0x818`) read 1;
//!   `RSA_CLEAR_INTERRUPT` (`0x81c`) clears the finished flag, and `irq` is
//!   that flag gated by `RSA_INTERRUPT_ENA` (`0x82c`, reset 1). `RSA_DATE`
//!   (`0x830`) resets to `0x20190425`.
//! * `RSA_M_MEM`, `RSA_Y_MEM` and `RSA_X_MEM` are write-only on the S3
//!   (Table 20.4-1) and read 0, except to a debugger.
//!
//! **Timing**: a start finishes the operation before the write returns, so
//! the engine is never seen busy and the finished flag is set at once.
//!
//! **Not modelled**: the Digital Signature block that drives this engine on
//! the S3, and the S3's power-down and clock gates (`SYSTEM_RSA_PD_CTRL`) —
//! the memories are always usable.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.rsa";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// Words in each memory block.
pub const MEM_WORDS: usize = 128;

/// `RSA_M_MEM`.
pub const M_MEM: u32 = 0x000;
/// `RSA_Z_MEM`.
pub const Z_MEM: u32 = 0x200;
/// `RSA_Y_MEM`.
pub const Y_MEM: u32 = 0x400;
/// `RSA_X_MEM`.
pub const X_MEM: u32 = 0x600;
/// `RSA_M_PRIME_REG`, both parts.
pub const M_PRIME: u32 = 0x800;

/// ESP32: `RSA_MODEXP_MODE_REG`.
pub const ESP32_MODEXP_MODE: u32 = 0x804;
/// ESP32: `RSA_MODEXP_START_REG`.
pub const ESP32_MODEXP_START: u32 = 0x808;
/// ESP32: `RSA_MULT_MODE_REG`.
pub const ESP32_MULT_MODE: u32 = 0x80c;
/// ESP32: `RSA_MULT_START_REG`.
pub const ESP32_MULT_START: u32 = 0x810;
/// ESP32: `RSA_INTERRUPT_REG`.
pub const ESP32_INTERRUPT: u32 = 0x814;
/// ESP32: `RSA_CLEAN_REG`.
pub const ESP32_CLEAN: u32 = 0x818;

/// ESP32-S3: `RSA_MODE_REG`.
pub const S3_MODE: u32 = 0x804;
/// ESP32-S3: `RSA_CLEAN_REG`.
pub const S3_CLEAN: u32 = 0x808;
/// ESP32-S3: `RSA_MODEXP_START_REG`.
pub const S3_MODEXP_START: u32 = 0x80c;
/// ESP32-S3: `RSA_MODMULT_START_REG`.
pub const S3_MODMULT_START: u32 = 0x810;
/// ESP32-S3: `RSA_MULT_START_REG`.
pub const S3_MULT_START: u32 = 0x814;
/// ESP32-S3: `RSA_IDLE_REG`.
pub const S3_IDLE: u32 = 0x818;
/// ESP32-S3: `RSA_CLEAR_INTERRUPT_REG`.
pub const S3_CLEAR_INTERRUPT: u32 = 0x81c;
/// ESP32-S3: `RSA_CONSTANT_TIME_REG`.
pub const S3_CONSTANT_TIME: u32 = 0x820;
/// ESP32-S3: `RSA_SEARCH_ENABLE_REG`.
pub const S3_SEARCH_ENABLE: u32 = 0x824;
/// ESP32-S3: `RSA_SEARCH_POS_REG`.
pub const S3_SEARCH_POS: u32 = 0x828;
/// ESP32-S3: `RSA_INTERRUPT_ENA_REG`.
pub const S3_INTERRUPT_ENA: u32 = 0x82c;
/// ESP32-S3: `RSA_DATE_REG`.
pub const S3_DATE: u32 = 0x830;
const S3_DATE_RESET: u32 = 0x2019_0425;

/// The Montgomery product a·b·R⁻¹ mod m over `m.len()` words, R =
/// 2^(32·len), with `mp` = −m⁻¹ mod 2³² (coarsely-integrated operand
/// scanning, one final conditional subtraction).
fn mont(a: &[u32], b: &[u32], m: &[u32], mp: u32) -> Vec<u32> {
    let n = m.len();
    let mut t = vec![0u32; n + 2];
    for &bi in &b[..n] {
        let mut c = 0u64;
        for j in 0..n {
            let s = u64::from(t[j]) + u64::from(a[j]) * u64::from(bi) + c;
            t[j] = s as u32;
            c = s >> 32;
        }
        let s = u64::from(t[n]) + c;
        t[n] = s as u32;
        t[n + 1] = (s >> 32) as u32;

        let u = t[0].wrapping_mul(mp);
        let s = u64::from(t[0]) + u64::from(u) * u64::from(m[0]);
        let mut c = s >> 32;
        for j in 1..n {
            let s = u64::from(t[j]) + u64::from(u) * u64::from(m[j]) + c;
            t[j - 1] = s as u32;
            c = s >> 32;
        }
        let s = u64::from(t[n]) + c;
        t[n - 1] = s as u32;
        t[n] = t[n + 1].wrapping_add((s >> 32) as u32);
        t[n + 1] = 0;
    }
    // t[..=n] < 2m when a, b < m; bring it below m.
    if t[n] != 0 || !less(&t[..n], m) {
        let mut borrow = 0u64;
        for j in 0..n {
            let d = u64::from(t[j])
                .wrapping_sub(u64::from(m[j]))
                .wrapping_sub(borrow);
            t[j] = d as u32;
            borrow = (d >> 63) & 1;
        }
    }
    t.truncate(n);
    t
}

/// Whether `a` < `b`, both `len` words.
fn less(a: &[u32], b: &[u32]) -> bool {
    for (x, y) in a.iter().zip(b).rev() {
        if x != y {
            return x < y;
        }
    }
    false
}

/// The plain product of two `n`-word numbers, `2n` words.
fn mul(a: &[u32], b: &[u32]) -> Vec<u32> {
    let n = a.len();
    let mut z = vec![0u32; 2 * n];
    for (i, &bi) in b.iter().enumerate() {
        let mut c = 0u64;
        for (j, &aj) in a.iter().enumerate() {
            let s = u64::from(z[i + j]) + u64::from(aj) * u64::from(bi) + c;
            z[i + j] = s as u32;
            c = s >> 32;
        }
        z[i + n] = c as u32;
    }
    z
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    m: Vec<u32>,
    z: Vec<u32>,
    y: Vec<u32>,
    x: Vec<u32>,
    m_prime: u32,
    /// ESP32: `RSA_MODEXP_MODE`; S3: `RSA_MODE`.
    mode: u32,
    /// ESP32: `RSA_MULT_MODE`; unused on the S3.
    mult_mode: u32,
    /// S3: `RSA_CONSTANT_TIME`, `RSA_SEARCH_ENABLE`, `RSA_SEARCH_POS`,
    /// `RSA_DATE`; unused on the ESP32.
    constant_time: u32,
    search_enable: u32,
    search_pos: u32,
    date: u32,
    /// The finished flag and (S3) its enable; the ESP32's is always on.
    int: IntBits,
}

impl State {
    fn reset(chip: Chip) -> State {
        let s3 = chip == Chip::Esp32S3;
        State {
            m: vec![0; MEM_WORDS],
            z: vec![0; MEM_WORDS],
            y: vec![0; MEM_WORDS],
            x: vec![0; MEM_WORDS],
            m_prime: 0,
            mode: 0,
            mult_mode: 0,
            constant_time: u32::from(s3),
            search_enable: 0,
            search_pos: 0,
            date: if s3 { S3_DATE_RESET } else { 0 },
            int: IntBits { raw: 0, ena: 1 },
        }
    }

    fn mem(&self, block: u32) -> &Vec<u32> {
        match block {
            0 => &self.m,
            1 => &self.z,
            2 => &self.y,
            _ => &self.x,
        }
    }

    fn mem_mut(&mut self, block: u32) -> &mut Vec<u32> {
        match block {
            0 => &mut self.m,
            1 => &mut self.z,
            2 => &mut self.y,
            _ => &mut self.x,
        }
    }

    /// Z = X^Y mod M over `n` words, exponent bits up to `top` (inclusive)
    /// considered; X is left in Montgomery form.
    fn modexp(&mut self, n: usize, top: usize) {
        let m = &self.m[..n];
        let mp = self.m_prime;
        let r = &self.z[..n];
        let mut one = vec![0u32; n];
        one[0] = 1;
        let xm = mont(&self.x[..n], r, m, mp);
        // R mod M, Montgomery's 1.
        let mut acc = mont(r, &one, m, mp);
        for bit in (0..=top.min(32 * n - 1)).rev() {
            acc = mont(&acc, &acc, m, mp);
            if self.y[bit / 32] >> (bit % 32) & 1 != 0 {
                acc = mont(&acc, &xm, m, mp);
            }
        }
        let z = mont(&acc, &one, m, mp);
        self.z[..n].copy_from_slice(&z);
        self.x[..n].copy_from_slice(&xm);
    }

    /// Z = X·Z·R⁻¹ mod M over `n` words.
    fn montmul(&mut self, n: usize) {
        let z = mont(&self.x[..n], &self.z[..n], &self.m[..n], self.m_prime);
        self.z[..n].copy_from_slice(&z);
    }

    /// Z = X·Y with X in X's low `n` words and Y in Z's words `n..2n`.
    fn product(&mut self, n: usize) {
        let z = mul(&self.x[..n], &self.z[n..2 * n]);
        self.z[..2 * n].copy_from_slice(&z);
    }

    fn finish(&mut self) {
        self.int.raw = 1;
    }
}

struct Regs {
    chip: Chip,
    state: Mutex<State>,
    irq: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Regs {
    fn refresh(&self) {
        let level = self.state.lock().int.level();
        self.irq.drive(level);
    }

    fn read_reg(&self, s: &State, offset: u32) -> u32 {
        match (self.chip, offset) {
            (_, M_PRIME) => s.m_prime,
            (Chip::Esp32, ESP32_MODEXP_MODE) => s.mode,
            (Chip::Esp32, ESP32_MULT_MODE) => s.mult_mode,
            (Chip::Esp32, ESP32_INTERRUPT) => s.int.raw,
            (Chip::Esp32, ESP32_CLEAN) => 1,
            (Chip::Esp32S3, S3_MODE) => s.mode,
            (Chip::Esp32S3, S3_CLEAN | S3_IDLE) => 1,
            (Chip::Esp32S3, S3_CONSTANT_TIME) => s.constant_time,
            (Chip::Esp32S3, S3_SEARCH_ENABLE) => s.search_enable,
            (Chip::Esp32S3, S3_SEARCH_POS) => s.search_pos,
            (Chip::Esp32S3, S3_INTERRUPT_ENA) => s.int.ena,
            (Chip::Esp32S3, S3_DATE) => s.date,
            _ => 0,
        }
    }

    /// A register write; returns whether the interrupt may have changed.
    fn write_reg(&self, s: &mut State, offset: u32, value: u32, mask: u32) -> bool {
        let go = value & mask & 1 != 0;
        match (self.chip, offset) {
            (_, M_PRIME) => s.m_prime = merge(s.m_prime, value, mask),
            (Chip::Esp32, ESP32_MODEXP_MODE) => s.mode = merge(s.mode, value, mask) & 0x7,
            (Chip::Esp32, ESP32_MULT_MODE) => s.mult_mode = merge(s.mult_mode, value, mask) & 0xf,
            (Chip::Esp32, ESP32_MODEXP_START) if go => {
                let n = (s.mode as usize + 1) * 16;
                s.modexp(n, 32 * n - 1);
                s.finish();
                return true;
            }
            (Chip::Esp32, ESP32_MULT_START) if go => {
                if s.mult_mode < 8 {
                    s.montmul((s.mult_mode as usize + 1) * 16);
                } else {
                    s.product((s.mult_mode as usize - 7) * 8);
                }
                s.finish();
                return true;
            }
            (Chip::Esp32, ESP32_INTERRUPT) if go => {
                s.int.raw = 0;
                return true;
            }
            (Chip::Esp32S3, S3_MODE) => s.mode = merge(s.mode, value, mask) & 0x7f,
            (Chip::Esp32S3, S3_MODEXP_START) if go => {
                let n = s.mode as usize + 1;
                let top = if s.search_enable & 1 != 0 {
                    s.search_pos as usize
                } else {
                    32 * n - 1
                };
                s.modexp(n, top);
                s.finish();
                return true;
            }
            (Chip::Esp32S3, S3_MODMULT_START) if go => {
                let n = s.mode as usize + 1;
                // Z = (X·r·R⁻¹)·Y·R⁻¹ = X·Y mod M.
                s.montmul(n);
                let z = mont(&s.z[..n], &s.y[..n], &s.m[..n], s.m_prime);
                s.z[..n].copy_from_slice(&z);
                s.finish();
                return true;
            }
            (Chip::Esp32S3, S3_MULT_START) if go => {
                // RSA_MODE counts the result's words, twice an operand's.
                let result_words = s.mode as usize + 1;
                s.product(result_words / 2);
                s.finish();
                return true;
            }
            (Chip::Esp32S3, S3_CLEAR_INTERRUPT) if go => {
                s.int.raw = 0;
                return true;
            }
            (Chip::Esp32S3, S3_CONSTANT_TIME) => {
                s.constant_time = merge(s.constant_time, value, mask) & 1;
            }
            (Chip::Esp32S3, S3_SEARCH_ENABLE) => {
                s.search_enable = merge(s.search_enable, value, mask) & 1;
            }
            (Chip::Esp32S3, S3_SEARCH_POS) => {
                s.search_pos = merge(s.search_pos, value, mask) & 0xfff;
            }
            (Chip::Esp32S3, S3_INTERRUPT_ENA) => {
                s.int.ena = merge(s.int.ena, value, mask) & 1;
                return true;
            }
            (Chip::Esp32S3, S3_DATE) => s.date = merge(s.date, value, mask) & 0x3fff_ffff,
            _ => {}
        }
        false
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        // No read has a side effect; `debug` only lifts the S3's write-only
        // memories so a debugger can see the operands.
        let s = self.state.lock();
        if offset < M_PRIME {
            let block = offset / 0x200;
            if self.chip == Chip::Esp32S3 && block != 1 && !debug {
                return 0;
            }
            return s.mem(block)[((offset % 0x200) / 4) as usize];
        }
        self.read_reg(&s, offset)
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let changed = {
            let mut s = self.state.lock();
            if offset < M_PRIME {
                let slot = &mut s.mem_mut(offset / 0x200)[((offset % 0x200) / 4) as usize];
                *slot = merge(*slot, value, mask);
                false
            } else {
                self.write_reg(&mut s, offset, value, mask)
            }
        };
        if changed {
            self.refresh();
        }
    }
}

/// The RSA accelerator.
pub struct Rsa {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Rsa {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Rsa")
            .field("chip", &self.regs.chip)
            .finish_non_exhaustive()
    }
}

impl Rsa {
    /// The accelerator of `chip`, out of reset.
    #[must_use]
    pub fn for_chip(chip: Chip) -> Rsa {
        let regs = Arc::new(Regs {
            chip,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip)),
            irq: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Rsa { regs, region }
    }

    /// Build one from properties: `chip` (`"esp32"`, the default, or
    /// `"esp32s3"`).
    ///
    /// # Errors
    ///
    /// If `chip` names neither part, or another property was given.
    pub fn new(props: &Props) -> Result<Rsa> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        r.finish()?;
        Ok(Rsa::for_chip(chip))
    }

    /// Which part this is laid out for.
    #[must_use]
    pub fn chip(&self) -> Chip {
        self.regs.chip
    }

    /// A register or memory word, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32.rsa` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 RSA accelerator: Montgomery modular exponentiation and multiplication, big multiplication",
    properties: &[PropertySpec {
        name: "chip",
        kind: ValueKind::Str,
        required: false,
        summary: "the part's register layout: \"esp32\" (default) or \"esp32s3\"",
    }],
    construct: |props| Ok(Box::new(Rsa::new(props)?)),
};

impl Device for Rsa {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset(self.regs.chip);
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "irq" => {
                self.regs.irq.connect(source);
                Ok(())
            }
            _ => Err(super::no_port(CLASS_NAME, port, "`irq`")),
        }
    }

    fn announce(&self, _port: &str) {
        self.regs.irq.forget();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        for mem in [&s.m, &s.z, &s.y, &s.x] {
            w.write_seq_len(mem.len() as u64)?;
            for v in mem {
                w.write_u32(*v)?;
            }
        }
        for v in [
            s.m_prime,
            s.mode,
            s.mult_mode,
            s.constant_time,
            s.search_enable,
            s.search_pos,
            s.date,
            s.int.raw,
            s.int.ena,
        ] {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(self.regs.chip);
        for mem in [&mut s.m, &mut s.z, &mut s.y, &mut s.x] {
            let n = r.read_seq_len(4)?;
            if n != MEM_WORDS as u64 {
                return Err(Error::State(alloc::format!(
                    "{CLASS_NAME}: a memory block of {n} words, expected {MEM_WORDS}"
                )));
            }
            for v in mem.iter_mut() {
                *v = r.read_u32()?;
            }
        }
        s.m_prime = r.read_u32()?;
        s.mode = r.read_u32()?;
        s.mult_mode = r.read_u32()?;
        s.constant_time = r.read_u32()?;
        s.search_enable = r.read_u32()?;
        s.search_pos = r.read_u32()?;
        s.date = r.read_u32()?;
        s.int.raw = r.read_u32()?;
        s.int.ena = r.read_u32()?;
        *self.regs.state.lock() = s;
        self.regs.irq.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Rsa {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rsa::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    // An independent reference: schoolbook arithmetic with binary long
    // division, no Montgomery anywhere.

    fn ge(a: &[u32], b: &[u32]) -> bool {
        !less(a, b)
    }

    fn sub_in(a: &mut [u32], b: &[u32]) {
        let mut borrow = 0i64;
        for (x, y) in a.iter_mut().zip(b) {
            let d = i64::from(*x) - i64::from(*y) - borrow;
            *x = d as u32;
            borrow = i64::from(d < 0);
        }
    }

    /// `a` mod `m`, `m.len()` words, by shift-and-subtract.
    fn reduce(a: &[u32], m: &[u32]) -> Vec<u32> {
        let n = m.len();
        let mut r = vec![0u32; n + 1];
        let mut mm = m.to_vec();
        mm.push(0);
        for bit in (0..32 * a.len()).rev() {
            let mut carry = a[bit / 32] >> (bit % 32) & 1;
            for w in &mut r {
                let next = *w >> 31;
                *w = *w << 1 | carry;
                carry = next;
            }
            if ge(&r, &mm) {
                sub_in(&mut r, &mm);
            }
        }
        r.truncate(n);
        r
    }

    fn mulmod(a: &[u32], b: &[u32], m: &[u32]) -> Vec<u32> {
        reduce(&mul(a, b), m)
    }

    fn powmod(x: &[u32], y: &[u32], m: &[u32]) -> Vec<u32> {
        let n = m.len();
        let mut one = vec![0u32; n];
        one[0] = 1;
        let mut acc = reduce(&one, m);
        let x = reduce(x, m);
        for bit in (0..32 * y.len()).rev() {
            acc = mulmod(&acc, &acc, m);
            if y[bit / 32] >> (bit % 32) & 1 != 0 {
                acc = mulmod(&acc, &x, m);
            }
        }
        acc
    }

    /// −m⁻¹ mod 2³² by Newton's iteration.
    fn m_prime(m0: u32) -> u32 {
        let mut inv = m0;
        for _ in 0..5 {
            inv = inv.wrapping_mul(2u32.wrapping_sub(m0.wrapping_mul(inv)));
        }
        inv.wrapping_neg()
    }

    /// R² mod m.
    fn r2(m: &[u32]) -> Vec<u32> {
        let mut big = vec![0u32; 2 * m.len() + 1];
        big[2 * m.len()] = 1;
        reduce(&big, m)
    }

    /// Deterministic filler (xorshift32).
    fn numbers(seed: u32, n: usize) -> Vec<u32> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                s ^= s << 13;
                s ^= s >> 17;
                s ^= s << 5;
                s
            })
            .collect()
    }

    fn load(rsa: &Rsa, base: u32, words: &[u32]) {
        for (i, w) in words.iter().enumerate() {
            rsa.regs.write(base + 4 * i as u32, *w, !0);
        }
    }

    fn z(rsa: &Rsa, n: usize) -> Vec<u32> {
        (0..n).map(|i| rsa.peek(Z_MEM + 4 * i as u32)).collect()
    }

    /// A modulus: odd, top bit set, below every operand's natural range.
    fn modulus(seed: u32, n: usize) -> Vec<u32> {
        let mut m = numbers(seed, n);
        m[0] |= 1;
        m[n - 1] |= 0x8000_0000;
        m
    }

    #[test]
    fn s3_textbook_modexp() {
        // 4^13 mod 497 = 445, one 32-bit word.
        let rsa = Rsa::for_chip(Chip::Esp32S3);
        rsa.regs.write(S3_MODE, 0, !0);
        rsa.regs.write(M_PRIME, m_prime(497), !0);
        load(&rsa, M_MEM, &[497]);
        load(&rsa, X_MEM, &[4]);
        load(&rsa, Y_MEM, &[13]);
        load(&rsa, Z_MEM, &[((1u128 << 64) % 497) as u32]);
        rsa.regs.write(S3_MODEXP_START, 1, !0);
        assert_eq!(z(&rsa, 1), [445]);
        assert_eq!(rsa.peek(S3_IDLE), 1);
    }

    #[test]
    fn esp32_modexp_512_matches_the_reference() {
        let rsa = Rsa::for_chip(Chip::Esp32);
        let irq = Probe::new();
        rsa.connect("irq", probe_wire(&irq)).unwrap();
        rsa.announce("");
        let n = 16;
        let m = modulus(1, n);
        let x = reduce(&numbers(2, n), &m);
        // A full-width exponent would make the reference slow in debug
        // builds; 65537 and a 64-bit one exercise the same paths.
        for y in [vec![65537u32], numbers(3, 2)] {
            let mut yy = y.clone();
            yy.resize(n, 0);
            rsa.regs.write(ESP32_MODEXP_MODE, 0, !0);
            load(&rsa, M_MEM, &m);
            load(&rsa, X_MEM, &x);
            load(&rsa, Y_MEM, &yy);
            load(&rsa, Z_MEM, &r2(&m));
            rsa.regs.write(M_PRIME, m_prime(m[0]), !0);
            rsa.regs.write(ESP32_MODEXP_START, 1, !0);
            assert_eq!(z(&rsa, n), powmod(&x, &y, &m));
            assert_eq!(rsa.peek(ESP32_INTERRUPT), 1);
            assert!(irq.high());
            rsa.regs.write(ESP32_INTERRUPT, 1, !0);
            assert_eq!(rsa.peek(ESP32_INTERRUPT), 0);
            assert!(!irq.high());
        }
        assert_eq!(irq.rises(), 2, "one edge per operation");
        assert_eq!(rsa.peek(ESP32_CLEAN), 1);
    }

    #[test]
    fn esp32_two_round_modmult_and_multiplication() {
        let rsa = Rsa::for_chip(Chip::Esp32);
        let n = 32; // 1024 bits
        let m = modulus(4, n);
        let x = reduce(&numbers(5, n), &m);
        let y = reduce(&numbers(6, n), &m);
        // §15.3.3: X and r first, then Y in X's place.
        rsa.regs.write(ESP32_MULT_MODE, 1, !0);
        load(&rsa, M_MEM, &m);
        load(&rsa, X_MEM, &x);
        load(&rsa, Z_MEM, &r2(&m));
        rsa.regs.write(M_PRIME, m_prime(m[0]), !0);
        rsa.regs.write(ESP32_MULT_START, 1, !0);
        rsa.regs.write(ESP32_INTERRUPT, 1, !0);
        load(&rsa, X_MEM, &y);
        rsa.regs.write(ESP32_MULT_START, 1, !0);
        assert_eq!(z(&rsa, n), mulmod(&x, &y, &m));

        // §15.3.4: 1024 × 1024 → 2048 bits, mode 2048/512 − 1 + 8 = 11.
        let a = numbers(7, n);
        let b = numbers(8, n);
        let mut xh = a.clone();
        xh.resize(2 * n, 0);
        let mut yh = vec![0u32; n];
        yh.extend_from_slice(&b);
        rsa.regs.write(ESP32_MULT_MODE, 11, !0);
        load(&rsa, X_MEM, &xh);
        load(&rsa, Z_MEM, &yh);
        rsa.regs.write(ESP32_MULT_START, 1, !0);
        assert_eq!(z(&rsa, 2 * n), mul(&a, &b));
    }

    #[test]
    fn s3_modmult_mult_and_search() {
        let rsa = Rsa::for_chip(Chip::Esp32S3);
        let irq = Probe::new();
        rsa.connect("irq", probe_wire(&irq)).unwrap();
        rsa.announce("");
        let n = 6; // 192 bits: any multiple of 32 is allowed
        let m = modulus(9, n);
        let x = reduce(&numbers(10, n), &m);
        let y = reduce(&numbers(11, n), &m);
        rsa.regs.write(S3_MODE, n as u32 - 1, !0);
        rsa.regs.write(M_PRIME, m_prime(m[0]), !0);
        load(&rsa, M_MEM, &m);
        load(&rsa, X_MEM, &x);
        load(&rsa, Y_MEM, &y);
        load(&rsa, Z_MEM, &r2(&m));
        rsa.regs.write(S3_MODMULT_START, 1, !0);
        assert_eq!(z(&rsa, n), mulmod(&x, &y, &m));
        assert!(irq.high(), "interrupt enabled out of reset");
        rsa.regs.write(S3_CLEAR_INTERRUPT, 1, !0);
        assert!(!irq.high());

        // Search: Y = 0b1011 with the position at bit 3 is exact; at bit 1
        // the top bits are dropped, giving X^3.
        let mut e = vec![0u32; n];
        e[0] = 0b1011;
        load(&rsa, Y_MEM, &e);
        rsa.regs.write(S3_SEARCH_ENABLE, 1, !0);
        rsa.regs.write(S3_CONSTANT_TIME, 0, !0);
        for (pos, exp) in [(3, 0b1011u32), (1, 0b11)] {
            load(&rsa, X_MEM, &x);
            load(&rsa, Z_MEM, &r2(&m));
            rsa.regs.write(S3_SEARCH_POS, pos, !0);
            rsa.regs.write(S3_MODEXP_START, 1, !0);
            assert_eq!(z(&rsa, n), powmod(&x, &[exp], &m));
        }

        // Multiplication, mode 2N/32 − 1.
        rsa.regs.write(S3_INTERRUPT_ENA, 0, !0);
        let a = numbers(12, n);
        let b = numbers(13, n);
        let mut yh = vec![0u32; n];
        yh.extend_from_slice(&b);
        rsa.regs.write(S3_MODE, 2 * n as u32 - 1, !0);
        load(&rsa, X_MEM, &a);
        load(&rsa, Z_MEM, &yh);
        rsa.regs.write(S3_MULT_START, 1, !0);
        assert_eq!(z(&rsa, 2 * n), mul(&a, &b));
        assert!(!irq.high(), "masked");
    }

    #[test]
    fn s3_registers_and_write_only_memories() {
        let rsa = Rsa::for_chip(Chip::Esp32S3);
        assert_eq!(rsa.peek(S3_DATE), S3_DATE_RESET);
        assert_eq!(rsa.peek(S3_CONSTANT_TIME), 1);
        assert_eq!(rsa.peek(S3_INTERRUPT_ENA), 1);
        assert_eq!(rsa.peek(S3_CLEAN), 1);
        rsa.regs.write(X_MEM + 8, 0x55, !0);
        assert_eq!(
            rsa.regs.read(X_MEM + 8, false),
            0,
            "write-only to the guest"
        );
        assert_eq!(rsa.peek(X_MEM + 8), 0x55, "visible to a debugger");
        rsa.regs.write(Z_MEM, 0x66, 0xff);
        assert_eq!(rsa.regs.read(Z_MEM, false), 0x66);
    }

    #[test]
    fn a_snapshot_round_trips() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let rsa = Rsa::for_chip(chip);
            load(&rsa, M_MEM, &modulus(20, 16));
            load(&rsa, X_MEM, &numbers(21, 16));
            load(&rsa, Y_MEM, &numbers(22, 3));
            rsa.regs.write(M_PRIME, 0x1234_5678, !0);
            rsa.regs.write(0x80c, 1, !0);
            rsa.regs.write(0x828, 77, !0);
            let restored = Rsa::for_chip(chip);
            snapshot_round_trip(&rsa, &restored, CLASS_NAME, STATE_VERSION);
            let want = rsa.regs.state.lock().clone();
            assert_eq!(*restored.regs.state.lock(), want);
        }
    }
}
