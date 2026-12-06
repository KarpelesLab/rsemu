//! The ST31 DES / Triple-DES accelerator ("EDES+"), `st31.edes`, at
//! `0x4000_2600`.
//!
//! `docs/platforms/st31h320.md`, "EDES":
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `EDES_DATA` | 64-bit block window, two sequential words |
//! | `0x04`/`0x08`/`0x0C` | `EDES_KEY1..3` | 64-bit key windows, two words each; read back the true key (observed) |
//! | `0x10` | `EDES_X1` (w) | 48-bit mask, two writes |
//! | `0x14`…`0x20` | `EDES_X2`, `X3`, `RINPUT`, `LINPUT` (w) | masks |
//! | `0x24` | `EDES_RK` (w) | key-masking random; writing destroys the loaded keys |
//! | `0x28` | `EDES_CTRL` | `[4] DisFaultVerif`, `[3] SoftClr`, `[2] KeyMask`, `[1] CBC`, `[0] WFE` |
//! | `0x2C` | `EDES_OPCODE` | `[3:0]`, writing starts |
//! | `0x30` | `EDES_STAT` | `[1] Done` (rc), `[0] Busy` |
//!
//! Byte order: the first byte of a block or key is register bits `[7:0]` of
//! the first word (FIPS 46 bit 1 is its MSB), so a 32-bit little-endian load
//! of the bytes in order is the right word.
//!
//! Opcodes: 0/15 no-op; 1/2 S-box init/verify (they only complete here); 3–5
//! DES encrypt with key 1–3; 6–8 decrypt; 9/10 three-key EDE
//! encrypt/decrypt; 11/12 two-key EDE with K1, K2; 13/14 two-key EDE with the
//! two **hidden keys** K4/K5. Those are wired into each die and unknown; this
//! model derives them from the `seed` property, so they are stable for a
//! board and differ between boards, which is all firmware can tell.
//!
//! As [`st31.aes`](super::aes): masking and fault verification change nothing
//! observable on a healthy chip and are not modelled, operations complete at
//! once (`Busy` reads 0, `Done` sets), and `WFE` completion pulses `event`.

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::derive_seed;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use purecrypto::cipher::{BlockCipher64, Des};

use super::common::{self, Common};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.edes";
const STATE_VERSION: u32 = 1;
/// The decoded window.
pub const REGISTER_BYTES: u64 = 0x34;

const CTRL_WFE: u32 = 1 << 0;
const CTRL_CBC: u32 = 1 << 1;
const CTRL_KEYMASK: u32 = 1 << 2;
const CTRL_SOFTCLR: u32 = 1 << 3;
const CTRL_MASK: u32 = 0x17;

const STAT_DONE: u32 = 1 << 1;

#[derive(Debug, Clone, Copy)]
struct State {
    data: [u32; 2],
    keys: [[u32; 2]; 3],
    ctrl: u32,
    opcode: u32,
    done: bool,
    data_ptr: usize,
    key_ptr: [usize; 3],
    x1_ptr: usize,
}

impl Default for State {
    fn default() -> State {
        State {
            data: [u32::MAX; 2],
            keys: [[u32::MAX; 2]; 3],
            ctrl: 0,
            opcode: 0,
            done: false,
            data_ptr: 0,
            key_ptr: [0; 3],
            x1_ptr: 0,
        }
    }
}

fn bytes(w: [u32; 2]) -> [u8; 8] {
    let mut b = [0u8; 8];
    b[..4].copy_from_slice(&w[0].to_le_bytes());
    b[4..].copy_from_slice(&w[1].to_le_bytes());
    b
}

fn words(b: [u8; 8]) -> [u32; 2] {
    [
        u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
        u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
    ]
}

fn des(key: [u8; 8], block: &mut [u8; 8], encrypt: bool) {
    let c = Des::new(&key);
    if encrypt {
        c.encrypt_block(block);
    } else {
        c.decrypt_block(block);
    }
}

impl State {
    /// Run `op`. Returns whether it completed (sets `Done`).
    fn execute(&mut self, op: u32, hidden: [[u8; 8]; 2]) -> bool {
        self.data_ptr = 0;
        let k = |i: usize| bytes(self.keys[i]);
        let (k1, k2, k3) = (k(0), k(1), k(2));
        let mut b = bytes(self.data);
        match op {
            0 | 1 | 2 | 15 => {}
            3..=5 => des(k((op - 3) as usize), &mut b, true),
            6..=8 => des(k((op - 6) as usize), &mut b, false),
            9 => {
                des(k1, &mut b, true);
                des(k2, &mut b, false);
                des(k3, &mut b, true);
            }
            10 => {
                des(k3, &mut b, false);
                des(k2, &mut b, true);
                des(k1, &mut b, false);
            }
            11 | 13 => {
                let (a, c) = if op == 11 {
                    (k1, k2)
                } else {
                    (hidden[0], hidden[1])
                };
                des(a, &mut b, true);
                des(c, &mut b, false);
                des(a, &mut b, true);
            }
            12 | 14 => {
                let (a, c) = if op == 12 {
                    (k1, k2)
                } else {
                    (hidden[0], hidden[1])
                };
                des(a, &mut b, false);
                des(c, &mut b, true);
                des(a, &mut b, false);
            }
            _ => return false,
        }
        self.data = words(b);
        true
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
    hidden: Mutex<[[u8; 8]; 2]>,
    event: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn read_reg(&self, offset: u64, debug: bool) -> Option<u32> {
        let mut st = self.state.lock();
        Some(match offset {
            0x00 => {
                let v = st.data[st.data_ptr];
                if !debug {
                    st.data_ptr ^= 1;
                }
                v
            }
            0x04 | 0x08 | 0x0c => {
                let i = ((offset - 4) / 4) as usize;
                let v = st.keys[i][st.key_ptr[i]];
                if !debug {
                    st.key_ptr[i] ^= 1;
                }
                v
            }
            0x10..=0x24 => 0,
            0x28 => st.ctrl,
            0x2c => st.opcode,
            0x30 => {
                if st.done {
                    STAT_DONE
                } else {
                    0
                }
            }
            _ => return None,
        })
    }

    fn write_reg(&self, offset: u64, value: u32) -> Option<bool> {
        let mut st = self.state.lock();
        let mut event = false;
        match offset {
            0x00 => {
                let i = st.data_ptr;
                if st.ctrl & CTRL_CBC != 0 {
                    st.data[i] ^= value;
                } else {
                    st.data[i] = value;
                }
                st.data_ptr ^= 1;
            }
            0x04 | 0x08 | 0x0c => {
                let k = ((offset - 4) / 4) as usize;
                let i = st.key_ptr[k];
                if st.ctrl & CTRL_KEYMASK != 0 {
                    st.keys[k][i] ^= value;
                } else {
                    st.keys[k][i] = value;
                }
                st.key_ptr[k] ^= 1;
            }
            0x10 => st.x1_ptr ^= 1,
            0x14..=0x20 => {}
            0x24 => {
                st.keys = [[0; 2]; 3];
                st.key_ptr = [0; 3];
            }
            0x28 => {
                if value & CTRL_SOFTCLR != 0 {
                    let x1 = st.x1_ptr;
                    *st = State::default();
                    st.x1_ptr = x1;
                } else {
                    st.ctrl = value & CTRL_MASK;
                }
            }
            0x2c => {
                st.opcode = value & 0xf;
                let hidden = *self.hidden.lock();
                if st.execute(value & 0xf, hidden) {
                    st.done = true;
                    event = st.ctrl & CTRL_WFE != 0;
                }
            }
            0x30 => {
                if value & STAT_DONE == 0 {
                    st.done = false;
                }
            }
            _ => return None,
        }
        Some(event)
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        match self.read_reg(offset, attrs.debug) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.common.refuse(Some(dst), attrs),
        }
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        match self.write_reg(offset, common::word(src)) {
            Some(event) => {
                if event {
                    let src = self.event.lock().clone();
                    if let Some(src) = src {
                        src.pulse(Level::High);
                    }
                }
                Ok(())
            }
            None => self.common.refuse(None, attrs),
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The ST31 DES/3DES accelerator.
#[derive(Debug)]
pub struct Edes {
    regs: Arc<Regs>,
    region: RegionRef,
    seed: u64,
}

impl Edes {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// A property of the wrong kind, or an unknown one.
    pub fn new(props: &Props) -> Result<Edes> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 1u64)?;
        r.finish()?;
        Ok(Edes::build(seed))
    }

    /// Build one directly.
    #[must_use]
    pub fn build(seed: u64) -> Edes {
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            hidden: Mutex::with_rank(LockRank::LEAF, Edes::hidden_keys(seed, "")),
            event: Mutex::with_rank(LockRank::WIRE, None),
        });
        let region = Arc::new(Region::io(
            "edes",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Edes { regs, region, seed }
    }

    fn hidden_keys(seed: u64, path: &str) -> [[u8; 8]; 2] {
        let a = derive_seed(seed, path);
        let b = derive_seed(a, "edes-k5");
        [derive_seed(a, "edes-k4").to_le_bytes(), b.to_le_bytes()]
    }
}

impl Device for Edes {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.regs.hidden.lock() = Edes::hidden_keys(self.seed, ctx.path());
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::default();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.regs.state.lock();
        for v in st.data.iter().chain(st.keys.iter().flatten()) {
            w.write_u32(*v)?;
        }
        w.write_u32(st.ctrl)?;
        w.write_u32(st.opcode)?;
        w.write_bool(st.done)?;
        w.write_u8(st.data_ptr as u8)?;
        for p in st.key_ptr {
            w.write_u8(p as u8)?;
        }
        w.write_u8(st.x1_ptr as u8)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::default();
        for v in st.data.iter_mut() {
            *v = r.read_u32()?;
        }
        for v in st.keys.iter_mut().flatten() {
            *v = r.read_u32()?;
        }
        st.ctrl = r.read_u32()? & CTRL_MASK;
        st.opcode = r.read_u32()? & 0xf;
        st.done = r.read_bool()?;
        st.data_ptr = usize::from(r.read_u8()? & 1);
        for p in st.key_ptr.iter_mut() {
            *p = usize::from(r.read_u8()? & 1);
        }
        st.x1_ptr = usize::from(r.read_u8()? & 1);
        *self.regs.state.lock() = st;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "event" {
            *self.regs.event.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.regs.common.connect(port, &source), port, CLASS_NAME)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    *regs.state.lock() = State::default();
                }
            })),
        )
    }
}

impl Instance for Edes {}

/// The `st31.edes` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 EDES+ DES/3DES accelerator with key masking, CBC and two hidden keys",
    properties: &[PropertySpec {
        name: "seed",
        kind: ValueKind::Uint,
        required: false,
        summary: "what the die's two hidden keys are derived from, with the instance path (default 1)",
    }],
    construct: |props| Ok(Box::new(Edes::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Edes::new(props)?)))
}

/// What the validator should know about `st31.edes`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("seed", ValueKind::Uint))
            .region("")
            .region("regs")
            .port("event", PortDir::Out),
        true,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peek(a: &Edes, off: u64) -> u32 {
        let mut b = [0u8; 4];
        a.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(a: &Edes, off: u64, v: u32) {
        a.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn load(e: &Edes, off: u64, hex: u64) {
        let w = words(hex.to_be_bytes());
        poke(e, off, w[0]);
        poke(e, off, w[1]);
    }

    fn data(e: &Edes) -> u64 {
        let w = [peek(e, 0x00), peek(e, 0x00)];
        u64::from_be_bytes(bytes(w))
    }

    /// The test vectors of the notes (the hardware notes' EDES chapter).
    #[test]
    fn a_snapshot_round_trips() {
        let e = Edes::build(7);
        load(&e, 0x04, 0x0123_4567_89ab_cdef);
        poke(&e, 0x00, 0x1122_3344);
        crate::dev::st31::common::assert_round_trip(&e, &Edes::build(7));
    }

    #[test]
    fn des_and_three_key_vectors() {
        let e = Edes::build(1);
        load(&e, 0x04, 0x1334_5779_9bbc_dff1);
        load(&e, 0x00, 0x0123_4567_89ab_cdef);
        poke(&e, 0x2c, 3);
        assert_eq!(data(&e), 0x85e8_1354_0f0a_b405);
        assert_eq!(peek(&e, 0x30), STAT_DONE);

        let e = Edes::build(1);
        load(&e, 0x04, 0x0123_4567_89ab_cdef);
        load(&e, 0x08, 0x2345_6789_abcd_ef01);
        load(&e, 0x0c, 0x4567_89ab_cdef_0123);
        load(&e, 0x00, 0x5468_6520_7175_6663);
        poke(&e, 0x2c, 9);
        assert_eq!(data(&e), 0xa826_fd8c_e53b_855f);
        poke(&e, 0x2c, 10);
        assert_eq!(data(&e), 0x5468_6520_7175_6663);
    }

    #[test]
    fn hidden_keys_round_trip() {
        let e = Edes::build(7);
        load(&e, 0x00, 0x1122_3344_5566_7788);
        poke(&e, 0x2c, 13);
        assert_ne!(data(&e), 0x1122_3344_5566_7788);
        poke(&e, 0x2c, 14);
        assert_eq!(data(&e), 0x1122_3344_5566_7788);
    }
}
