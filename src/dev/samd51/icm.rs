//! The SAM D5x integrity check monitor (`samd51.icm`; DS60001507N §26): a
//! SHA-1/SHA-224/SHA-256 engine fed from memory by region descriptors.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CFG`: `WBDIS`, `EOMDIS`, `SLBDIS`, `BBC`, `ASCD`, `DUALBUFF`, `UIHASH` (12), `UALGO` (15:13) |
//! | `0x04` | `CTRL`: `ENABLE`, `DISABLE`, `SWRST`, `REHASH[3:0]`, `RMDIS[3:0]`, `RMEN[3:0]` |
//! | `0x08` | `SR`: `ENABLE`, `RAWRMDIS`, `RMDIS` |
//! | `0x10`, `0x14`, `0x18`, `0x1c` | `IER`, `IDR`, `IMR`, `ISR`: `RHC`, `RDM`, `RBE`, `RWC`, `REC`, `RSU` per region, `URAD` |
//! | `0x20` | `UASR` |
//! | `0x30`, `0x34` | `DSCR`, `HASH`: the descriptor and hash areas |
//! | `0x38`…`0x54` | `UIHVAL0-7`: a user initial hash |
//!
//! # A pass over the regions (§26.6)
//!
//! Enabling the ICM walks the main list of region descriptors at `DSCR` —
//! 16 bytes each: `RADDR`, `RCFG`, `RCTRL` (`TRSIZE`: blocks less one),
//! `RNEXT` — up to four regions. Each region's `TRSIZE + 1` 64-byte blocks
//! from `RADDR`, then those of its secondary list through `RNEXT`, are run
//! through the compression function of `RCFG.ALGO` (0 SHA-1, 1 SHA-256, 4
//! SHA-224), starting from the standard initial hash or, with
//! `CFG.UIHASH`, from `UIHVAL`. The message must be padded already, as the
//! part requires when it is used as a SHA engine (§26.6.1). The digest is
//! written to `HASH + 32 × region` in FIPS 180-4 byte order (§26.6.2.1's
//! example), or, with `RCFG.CDWBN`, compared with what is there, a mismatch
//! setting `RDM`. Then `RHC` is set, and `REC` if the region ends the list
//! (`RCFG.EOM`); `RWC` and the end of the pass if it wraps (`RCFG.WRAP`).
//! A flag whose `RCFG` disable bit (`RHIEN`, `DMIEN`, `ECIEN`, `WCIEN`,
//! `BEIEN`) is set is not raised, as §26.6.4.1 describes for `RHIEN`; a bus
//! error sets `RBE`.
//!
//! `UIHVAL` is taken in the same byte order the digest is written in: the
//! words as they sit in memory, a big-endian hash word each.
//!
//! A pass that ends on a descriptor with `EOM` ends the monitoring, and the
//! ICM reads disabled again (`SR.ENABLE` clear), so a driver can load the
//! next `UIHVAL` and enable it for the next block of a long message.
//!
//! The pass runs at once, inside the write that enables the ICM, and once:
//! the part's automatic monitoring — going round a wrapped list for ever,
//! comparing against the digests it wrote — is not modelled, and neither are
//! the processing times. `REHASH` recomputes a region at once. The flags
//! are cleared by reading `ISR`, a reading the DS leaves open: it lists no
//! other way to clear them.
//!
//! Sources: the DS section above; FIPS 180-4 for the SHA compression
//! functions and initial hash values; offsets from the SAMD51 DFP's
//! `component/icm.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence was consulted.

use alloc::vec;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge};

const CLASS_NAME: &str = "samd51.icm";
const STATE_VERSION: u32 = 1;

const CTRL_ENABLE: u32 = 1 << 0;
const CTRL_DISABLE: u32 = 1 << 1;
const CTRL_SWRST: u32 = 1 << 2;
const UIHASH: u32 = 1 << 12;

const CDWBN: u32 = 1 << 0;
const WRAP: u32 = 1 << 1;
const EOM: u32 = 1 << 2;
const RHIEN: u32 = 1 << 4;
const DMIEN: u32 = 1 << 5;
const BEIEN: u32 = 1 << 6;
const WCIEN: u32 = 1 << 7;
const ECIEN: u32 = 1 << 8;

const SHA1: u32 = 0;
const SHA256: u32 = 1;
const SHA224: u32 = 4;

/// The longest a secondary list is followed before it is called a loop.
const MAX_LIST: usize = 1024;

/// FIPS 180-4 §5.3.
const H_SHA1: [u32; 5] = [0x6745_2301, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476, 0xc3d2_e1f0];
const H_SHA224: [u32; 8] = [
    0xc105_9ed8, 0x367c_d507, 0x3070_dd17, 0xf70e_5939, 0xffc0_0b31, 0x6858_1511, 0x64f9_8fa7,
    0xbefa_4fa4,
];
const H_SHA256: [u32; 8] = [
    0x6a09_e667, 0xbb67_ae85, 0x3c6e_f372, 0xa54f_f53a, 0x510e_527f, 0x9b05_688c, 0x1f83_d9ab,
    0x5be0_cd19,
];

/// FIPS 180-4 §4.2.2.
const K256: [u32; 64] = [
    0x428a_2f98, 0x7137_4491, 0xb5c0_fbcf, 0xe9b5_dba5, 0x3956_c25b, 0x59f1_11f1, 0x923f_82a4,
    0xab1c_5ed5, 0xd807_aa98, 0x1283_5b01, 0x2431_85be, 0x550c_7dc3, 0x72be_5d74, 0x80de_b1fe,
    0x9bdc_06a7, 0xc19b_f174, 0xe49b_69c1, 0xefbe_4786, 0x0fc1_9dc6, 0x240c_a1cc, 0x2de9_2c6f,
    0x4a74_84aa, 0x5cb0_a9dc, 0x76f9_88da, 0x983e_5152, 0xa831_c66d, 0xb003_27c8, 0xbf59_7fc7,
    0xc6e0_0bf3, 0xd5a7_9147, 0x06ca_6351, 0x1429_2967, 0x27b7_0a85, 0x2e1b_2138, 0x4d2c_6dfc,
    0x5338_0d13, 0x650a_7354, 0x766a_0abb, 0x81c2_c92e, 0x9272_2c85, 0xa2bf_e8a1, 0xa81a_664b,
    0xc24b_8b70, 0xc76c_51a3, 0xd192_e819, 0xd699_0624, 0xf40e_3585, 0x106a_a070, 0x19a4_c116,
    0x1e37_6c08, 0x2748_774c, 0x34b0_bcb5, 0x391c_0cb3, 0x4ed8_aa4a, 0x5b9c_ca4f, 0x682e_6ff3,
    0x748f_82ee, 0x78a5_636f, 0x84c8_7814, 0x8cc7_0208, 0x90be_fffa, 0xa450_6ceb, 0xbef9_a3f7,
    0xc671_78f2,
];

/// One SHA-256 (or SHA-224) block, FIPS 180-4 §6.2.2.
fn compress256(h: &mut [u32; 8], block: &[u8; 64]) {
    let mut w = [0u32; 64];
    for t in 0..16 {
        w[t] = u32::from_be_bytes(block[4 * t..4 * t + 4].try_into().expect("a word"));
    }
    for t in 16..64 {
        let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ w[t - 15] >> 3;
        let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ w[t - 2] >> 10;
        w[t] = w[t - 16]
            .wrapping_add(s0)
            .wrapping_add(w[t - 7])
            .wrapping_add(s1);
    }
    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = *h;
    for t in 0..64 {
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ (!e & g);
        let t1 = hh
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(K256[t])
            .wrapping_add(w[t]);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);
        hh = g;
        g = f;
        f = e;
        e = d.wrapping_add(t1);
        d = c;
        c = b;
        b = a;
        a = t1.wrapping_add(t2);
    }
    for (x, v) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
        *x = x.wrapping_add(v);
    }
}

/// One SHA-1 block, FIPS 180-4 §6.1.2.
pub(super) fn compress1(h: &mut [u32; 5], block: &[u8; 64]) {
    let mut w = [0u32; 80];
    for t in 0..16 {
        w[t] = u32::from_be_bytes(block[4 * t..4 * t + 4].try_into().expect("a word"));
    }
    for t in 16..80 {
        w[t] = (w[t - 3] ^ w[t - 8] ^ w[t - 14] ^ w[t - 16]).rotate_left(1);
    }
    let [mut a, mut b, mut c, mut d, mut e] = *h;
    for (t, wt) in w.iter().enumerate() {
        let (f, k) = match t {
            0..=19 => ((b & c) | (!b & d), 0x5a82_7999),
            20..=39 => (b ^ c ^ d, 0x6ed9_eba1),
            40..=59 => ((b & c) | (b & d) | (c & d), 0x8f1b_bcdc),
            _ => (b ^ c ^ d, 0xca62_c1d6),
        };
        let tmp = a
            .rotate_left(5)
            .wrapping_add(f)
            .wrapping_add(e)
            .wrapping_add(k)
            .wrapping_add(*wt);
        e = d;
        d = c;
        c = b.rotate_left(30);
        b = a;
        a = tmp;
    }
    for (x, v) in h.iter_mut().zip([a, b, c, d, e]) {
        *x = x.wrapping_add(v);
    }
}

/// A hash under way.
#[derive(Debug, Clone, Copy)]
enum Engine {
    Sha1([u32; 5]),
    Sha2([u32; 8], usize),
}

impl Engine {
    fn new(algo: u32, user: Option<&[u32; 8]>) -> Option<Engine> {
        let word = |w: u32| u32::from_be_bytes(w.to_le_bytes());
        match algo {
            SHA1 => Some(Engine::Sha1(match user {
                Some(u) => core::array::from_fn(|i| word(u[i])),
                None => H_SHA1,
            })),
            SHA256 | SHA224 => {
                let len = if algo == SHA256 { 32 } else { 28 };
                let init = if algo == SHA256 { H_SHA256 } else { H_SHA224 };
                Some(Engine::Sha2(
                    match user {
                        Some(u) => core::array::from_fn(|i| word(u[i])),
                        None => init,
                    },
                    len,
                ))
            }
            _ => None,
        }
    }

    fn block(&mut self, b: &[u8; 64]) {
        match self {
            Engine::Sha1(h) => compress1(h, b),
            Engine::Sha2(h, _) => compress256(h, b),
        }
    }

    fn digest(&self) -> ([u8; 32], usize) {
        let mut out = [0u8; 32];
        match self {
            Engine::Sha1(h) => {
                for (i, w) in h.iter().enumerate() {
                    out[4 * i..4 * i + 4].copy_from_slice(&w.to_be_bytes());
                }
                (out, 20)
            }
            Engine::Sha2(h, len) => {
                for (i, w) in h.iter().enumerate() {
                    out[4 * i..4 * i + 4].copy_from_slice(&w.to_be_bytes());
                }
                (out, *len)
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cfg: u32,
    enabled: bool,
    rmdis: u32,
    imr: u32,
    isr: u32,
    dscr: u32,
    hash: u32,
    uihval: [u32; 8],
}

impl State {
    const RESET: State = State {
        cfg: 0,
        enabled: false,
        rmdis: 0,
        imr: 0,
        isr: 0,
        dscr: 0,
        hash: 0,
        uihval: [0; 8],
    };
}

/// A SAM D5x ICM.
#[derive(Debug)]
pub struct Icm {
    state: Mutex<State>,
}

impl Icm {
    /// Hash region `rid` of the main list. Returns its `RCFG`, if the
    /// descriptor could be read, for the caller to decide whether the pass
    /// goes on.
    fn region(&self, ctx: &mut Ctx<'_>, rid: u32) -> Option<u32> {
        let (dscr, hash, cfg, uihval) = {
            let s = self.state.lock();
            (s.dscr, s.hash, s.cfg, s.uihval)
        };
        let at = dscr.wrapping_add(rid << 4);
        let read = |ctx: &Ctx<'_>, a: u32| ctx.bus_read_u32(a);
        let raddr = read(ctx, at)?;
        let rcfg = read(ctx, at + 4)?;
        let rctrl = read(ctx, at + 8)?;
        let mut rnext = read(ctx, at + 12)?;
        let bit = 1u32 << rid;
        let algo = if cfg & UIHASH != 0 { cfg >> 13 & 7 } else { rcfg >> 12 & 7 };
        let user = (cfg & UIHASH != 0).then_some(&uihval);
        let Some(mut engine) = Engine::new(algo, user) else {
            return Some(rcfg);
        };
        let mut flags = 0u32;
        let mut ok = true;
        let mut area = (raddr, (rctrl & 0xffff) + 1);
        for _ in 0..MAX_LIST {
            let mut buf = vec![0u8; 64 * area.1 as usize];
            if !ctx.bus_read(area.0, &mut buf) {
                ok = false;
                break;
            }
            for block in buf.as_chunks::<64>().0 {
                engine.block(block);
            }
            if rnext == 0 {
                break;
            }
            // The secondary list: ADDR, (unused), CTRL, NEXT.
            let Some(addr) = read(ctx, rnext) else {
                ok = false;
                break;
            };
            let ctrl = read(ctx, rnext + 8).unwrap_or(0);
            let next = read(ctx, rnext + 12).unwrap_or(0);
            area = (addr, (ctrl & 0xffff) + 1);
            rnext = next;
        }
        if !ok {
            if rcfg & BEIEN == 0 {
                flags |= bit << 8;
            }
        } else {
            let (digest, len) = engine.digest();
            let at = hash.wrapping_add(rid << 5);
            if rcfg & CDWBN == 0 {
                ctx.bus_write(at, &digest[..len]);
            } else {
                let mut reference = [0u8; 32];
                let matched = ctx.bus_read(at, &mut reference[..len]) && reference[..len] == digest[..len];
                if !matched && rcfg & DMIEN == 0 {
                    flags |= bit << 4;
                }
            }
            if rcfg & RHIEN == 0 {
                flags |= bit;
            }
        }
        if rcfg & EOM != 0 && rcfg & ECIEN == 0 {
            flags |= bit << 16;
        }
        if rcfg & WRAP != 0 && rcfg & WCIEN == 0 {
            flags |= bit << 12;
        }
        self.state.lock().isr |= flags;
        Some(rcfg)
    }

    /// One pass over the main list.
    fn pass(&self, ctx: &mut Ctx<'_>) {
        for rid in 0..4 {
            let disabled = self.state.lock().rmdis >> rid & 1 != 0;
            if disabled {
                continue;
            }
            match self.region(ctx, rid) {
                Some(rcfg) if rcfg & (EOM | WRAP) == 0 => {}
                // "The current descriptor terminates the Main List" and the
                // monitoring with it (§26.8.11.2, `EOM`): the ICM is idle
                // again, so firmware may load a new `UIHVAL` and enable it
                // for the next pass — the way a driver feeds a long message
                // through block by block.
                Some(rcfg) if rcfg & EOM != 0 => {
                    self.state.lock().enabled = false;
                    break;
                }
                _ => break,
            }
        }
    }
}

impl Peripheral for Icm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match offset {
            0x00 => s.cfg,
            0x08 => u32::from(s.enabled) | s.rmdis << 8 | s.rmdis << 12,
            0x18 => s.imr,
            0x1c => {
                let isr = s.isr;
                if !debug {
                    s.isr = 0;
                }
                isr
            }
            0x30 => s.dscr,
            0x34 => s.hash,
            o @ 0x38..=0x54 => s.uihval[((o - 0x38) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut run_pass = false;
        let mut rehash = 0;
        {
            let mut s = self.state.lock();
            match offset {
                0x00 if !s.enabled => s.cfg = merge(s.cfg, value, mask) & 0xf3f7,
                0x04 => {
                    let v = value & mask;
                    if v & CTRL_SWRST != 0 {
                        *s = State::RESET;
                    } else {
                        if v & CTRL_DISABLE != 0 {
                            s.enabled = false;
                        } else if v & CTRL_ENABLE != 0 && !s.enabled {
                            s.enabled = true;
                            run_pass = true;
                        }
                        s.rmdis |= v >> 8 & 0xf;
                        s.rmdis &= !(v >> 12 & 0xf);
                        rehash = v >> 4 & 0xf;
                    }
                }
                0x10 => s.imr |= value & mask & 0x01ff_ffff,
                0x14 => s.imr &= !(value & mask),
                0x30 if !s.enabled => s.dscr = merge(s.dscr, value, mask) & !0x3f,
                0x34 if !s.enabled => s.hash = merge(s.hash, value, mask) & !0x7f,
                o @ 0x38..=0x54 if !s.enabled => {
                    let n = ((o - 0x38) / 4) as usize;
                    s.uihval[n] = merge(s.uihval[n], value, mask);
                }
                _ => {}
            }
        }
        if run_pass {
            self.pass(ctx);
        }
        for rid in 0..4 {
            if rehash >> rid & 1 != 0 && self.state.lock().enabled {
                let _ = self.region(ctx, rid);
            }
        }
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        u32::from(s.isr & s.imr != 0)
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.cfg, s.rmdis, s.imr, s.isr, s.dscr, s.hash] {
            w.write_u32(v)?;
        }
        w.write_bool(s.enabled)?;
        for v in s.uihval {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.cfg = r.read_u32()? & 0xf3f7;
        s.rmdis = r.read_u32()? & 0xf;
        s.imr = r.read_u32()? & 0x01ff_ffff;
        s.isr = r.read_u32()? & 0x01ff_ffff;
        s.dscr = r.read_u32()? & !0x3f;
        s.hash = r.read_u32()? & !0x7f;
        s.enabled = r.read_bool()?;
        for v in &mut s.uihval {
            *v = r.read_u32()?;
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.icm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x ICM: SHA-1/224/256 over memory regions by descriptor, digest written or compared",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Icm>> {
    periph::build(props, |_, _| {
        Ok(Icm {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[periph::IRQ_PIN]));

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    fn icm() -> (Block<Icm>, Arc<AddressSpace>) {
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0x2000_0000)
            .unwrap();
        let b = build(&Props::new()).unwrap();
        b.attach_bus(&space, RequesterId(4));
        (b, space)
    }

    fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
        space.write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, len: usize) -> Vec<u8> {
        let mut b = vec![0u8; len];
        space.read_bytes(u64::from(at), &mut b, MemAttrs::DEFAULT).unwrap();
        b
    }

    /// "abc", padded to one block (FIPS 180-4's example, §26.6.2.1's).
    fn abc() -> [u8; 64] {
        let mut b = [0u8; 64];
        b[..4].copy_from_slice(&[0x61, 0x62, 0x63, 0x80]);
        b[63] = 0x18;
        b
    }

    fn descriptor(space: &AddressSpace, at: u32, raddr: u32, rcfg: u32, blocks: u32) {
        put(space, at, &raddr.to_le_bytes());
        put(space, at + 4, &rcfg.to_le_bytes());
        put(space, at + 8, &(blocks - 1).to_le_bytes());
        put(space, at + 12, &0u32.to_le_bytes());
    }

    #[test]
    fn the_digests_of_abc_match_the_data_sheets_example() {
        for (algo, expect) in [
            (SHA1, "a9993e364706816aba3e25717850c26c9cd0d89d"),
            (SHA224, "23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7"),
            (SHA256, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"),
        ] {
            let (b, space) = icm();
            put(&space, 0x2000_1000, &abc());
            // Region 0, the end of the list, every flag enabled.
            descriptor(&space, 0x2000_0000, 0x2000_1000, algo << 12 | EOM, 1);
            b.poke(0x30, 0x2000_0000);
            b.poke(0x34, 0x2000_0400);
            b.poke(0x10, 1 | 1 << 16);
            b.poke(0x04, CTRL_ENABLE);
            assert_eq!(b.irq(), 1);
            assert_eq!(b.peek(0x1c), 1 | 1 << 16, "RHC0 and REC0");
            assert_eq!(b.peek(0x1c), 0, "read, and cleared");
            let len = expect.len() / 2;
            let hex: Vec<u8> = (0..len)
                .map(|i| u8::from_str_radix(&expect[2 * i..2 * i + 2], 16).unwrap())
                .collect();
            assert_eq!(get(&space, 0x2000_0400, len), hex, "algo {algo}");
        }
    }

    #[test]
    fn compare_mode_flags_a_mismatch() {
        let (b, space) = icm();
        put(&space, 0x2000_1000, &abc());
        descriptor(&space, 0x2000_0000, 0x2000_1000, SHA256 << 12 | EOM | CDWBN, 1);
        put(&space, 0x2000_0400, &[0xaa; 32]);
        b.poke(0x30, 0x2000_0000);
        b.poke(0x34, 0x2000_0400);
        b.poke(0x04, CTRL_ENABLE);
        assert_eq!(b.peek(0x1c) & 1 << 4, 1 << 4, "RDM0");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = icm().0;
        a.poke(0x30, 0x2000_0040);
        a.poke(0x38, 0x1234);
        let b = icm().0;
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x38), 0x1234);
    }
}
