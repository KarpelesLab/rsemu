//! The SAM D5x device service unit (`samd51.dsu`; DS60001507N §12): the
//! chip's identity, the CRC32 engine, the debug communication channels and
//! the CoreSight ROM table.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRL`: `SWRST` (0), `CRC` (2), `MBIST` (3), `CE` (4) |
//! | `0x01` | `STATUSA`: `DONE`, `CRSTEXT`, `BERR`, `FAIL`, `PERR` (write one to clear) |
//! | `0x02` | `STATUSB`: `PROT` (0), `DBGPRES`, `DCCD0/1`, `HPE`, `CELCK` |
//! | `0x04`, `0x08`, `0x0c` | `ADDR`, `LENGTH`, `DATA` |
//! | `0x10`, `0x14` | `DCC0`, `DCC1` |
//! | `0x18` | `DID`: `0x60060304` on an ATSAMD51J20A (`CHIP_DSU_DID`) |
//! | `0x1c`, `0xf0`, `0xf4` | `CFG`, `DCFG0`, `DCFG1` |
//! | `0x100`…`0x1ff` | the same registers again: the external address range |
//! | `0x1000`…`0x1ffc` | the CoreSight ROM table: `ENTRY0`, `ENTRY1`, `END`, `MEMTYPE`, `PID0-7`, `CID0-3` |
//!
//! `DID` says what the part is (§12.13.8): a Cortex-M4F (`PROCESSOR` 6), the
//! D5x family (0), the SAM D51 series (6), and `DEVSEL` 4 — 1 MiB of flash,
//! 256 KiB of SRAM, 64 pins (Table 12-7) — with die revision 3. The `did`
//! property overrides it for another part or revision.
//!
//! **CRC32** (§12.11.3): with `CTRL.CRC` written, the words from `ADDR` for
//! `LENGTH` bytes (both word-aligned) are read over the object's `space` and
//! folded into `DATA` with the reflected IEEE polynomial `0xEDB88320`,
//! uncomplemented — so a `DATA` of `0xffffffff` in and its complement out is
//! the standard CRC32. It completes at once with `STATUSA.DONE`, or `BERR`
//! when the bus faults. `STATUSB.PROT` is the `secured` input, which a board
//! wires from `samd51.nvmctrl`'s output of the same name.
//!
//! **Not modelled**: chip erase (`CTRL.CE` sets `STATUSA.PERR` while
//! protected and is otherwise ignored), MBIST (`FAIL` never), the debugger
//! cold- and hot-plugging detection, and the security filter on the external
//! range, which matters only to a debug probe.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/dsu.h` and `CHIP_DSU_DID` in `samd51j20a.h` (Apache-2.0,
//! © Microchip Technology Inc.). No emulator source of any licence was
//! consulted.

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.dsu";
const STATE_VERSION: u32 = 1;

/// The ATSAMD51J20A's `DID`.
pub const DID_SAMD51J20A: u32 = 0x6006_0304;

const SWRST: u32 = 1 << 0;
const CRC: u32 = 1 << 2;
const CE: u32 = 1 << 4;
const DONE: u32 = 1 << 0;
const BERR: u32 = 1 << 2;
const PERR: u32 = 1 << 4;
const PROT: u32 = 1 << 0;

/// The CoreSight ROM table (DFP reset values).
const ROM: [(u32, u32); 15] = [
    (0x1000, 0x9f0f_c002),
    (0x1fcc, 0),
    (0x1fd0, 0x00),
    (0x1fe0, 0xd0),
    (0x1fe4, 0xfc),
    (0x1fe8, 0x09),
    (0x1fec, 0x00),
    (0x1ff0, 0x0d),
    (0x1ff4, 0x10),
    (0x1ff8, 0x05),
    (0x1ffc, 0xb1),
    (0x1004, 0),
    (0x1008, 0),
    (0x1fd4, 0),
    (0x1fd8, 0),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    statusa: u32,
    addr: u32,
    length: u32,
    data: u32,
    dcc: [u32; 2],
    cfg: u32,
    dcfg: [u32; 2],
    secured: bool,
}

impl State {
    const RESET: State = State {
        statusa: 0,
        addr: 0,
        length: 0,
        data: 0,
        dcc: [0; 2],
        cfg: 0x02,
        dcfg: [0; 2],
        secured: false,
    };
}

/// A SAM D5x DSU.
#[derive(Debug)]
pub struct Dsu {
    did: u32,
    state: Mutex<State>,
}

/// One step of the reflected CRC32 over `byte`.
fn crc32_byte(mut crc: u32, byte: u8) -> u32 {
    crc ^= u32::from(byte);
    for _ in 0..8 {
        crc = if crc & 1 != 0 { crc >> 1 ^ 0xedb8_8320 } else { crc >> 1 };
    }
    crc
}

fn layout(at: u32) -> Option<periph::Place> {
    // The external range mirrors the internal one.
    if (0x100..0x200).contains(&at) {
        return layout(at - 0x100).map(|(id, base, w)| (id, base + 0x100, w));
    }
    Some(match at {
        0x00 => (0, 0x00, 1),
        0x01 => (1, 0x01, 1),
        0x02 => (2, 0x02, 1),
        0x04..=0x07 => (3, 0x04, 4),
        0x08..=0x0b => (4, 0x08, 4),
        0x0c..=0x0f => (5, 0x0c, 4),
        0x10..=0x13 => (6, 0x10, 4),
        0x14..=0x17 => (7, 0x14, 4),
        0x18..=0x1b => (8, 0x18, 4),
        0x1c..=0x1f => (9, 0x1c, 4),
        0xf0..=0xf3 => (10, 0xf0, 4),
        0xf4..=0xf7 => (11, 0xf4, 4),
        _ => return None,
    })
}

impl Dsu {
    /// Run the CRC32 command: `DATA` folded over `LENGTH` bytes at `ADDR`.
    fn crc(&self, ctx: &mut Ctx<'_>) {
        let (addr, length, mut crc) = {
            let s = self.state.lock();
            (s.addr & !3, s.length & !3, s.data)
        };
        let mut ok = true;
        let mut at = 0u32;
        let mut chunk = [0u8; 256];
        while at < length {
            let n = (length - at).min(chunk.len() as u32) as usize;
            if !ctx.bus_read(addr.wrapping_add(at), &mut chunk[..n]) {
                ok = false;
                break;
            }
            for b in &chunk[..n] {
                crc = crc32_byte(crc, *b);
            }
            at += n as u32;
        }
        let mut s = self.state.lock();
        s.data = crc;
        s.statusa |= DONE;
        if !ok {
            s.statusa |= BERR;
        }
    }
}

impl Peripheral for Dsu {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // DCC0 and DCC1 (§12.5.7).
        periph::exempt_ranges(offset, &[(0x10, 0x18)])
    }

    fn size(&self) -> u64 {
        0x2000
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        if offset >= 0x1000 {
            return ROM.iter().find(|(at, _)| *at == offset).map_or(0, |(_, v)| *v);
        }
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            1 => s.statusa,
            2 => if s.secured { PROT } else { 0 },
            3 => s.addr,
            4 => s.length,
            5 => s.data,
            6 => s.dcc[0],
            7 => s.dcc[1],
            8 => self.did,
            9 => s.cfg,
            10 => s.dcfg[0],
            11 => s.dcfg[1],
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        if offset >= 0x1000 {
            return;
        }
        let mut crc = false;
        {
            let mut s = self.state.lock();
            write_regs(offset, value, mask, layout, |id, v, m| match id {
                0 => {
                    if v & SWRST != 0 {
                        let secured = s.secured;
                        *s = State::RESET;
                        s.secured = secured;
                    } else if v & CRC != 0 {
                        crc = true;
                    } else if v & CE != 0 && s.secured {
                        s.statusa |= PERR;
                    }
                }
                1 => s.statusa &= !v,
                3 => s.addr = merge(s.addr, v, m),
                4 => s.length = merge(s.length, v, m),
                5 => s.data = merge(s.data, v, m),
                6 => s.dcc[0] = merge(s.dcc[0], v, m),
                7 => s.dcc[1] = merge(s.dcc[1], v, m),
                9 => s.cfg = merge(s.cfg, v, m) & 0x1f,
                10 => s.dcfg[0] = merge(s.dcfg[0], v, m),
                11 => s.dcfg[1] = merge(s.dcfg[1], v, m),
                _ => {}
            });
        }
        if crc {
            self.crc(ctx);
        }
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &[]
    }

    fn irq(&self) -> u32 {
        0
    }

    fn input(&self, port: &str) -> Option<u32> {
        (port == "secured").then_some(0)
    }

    fn set_input(&self, _ctx: &mut Ctx<'_>, _line: u32, level: Level) {
        self.state.lock().secured = level.is_high();
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let secured = s.secured;
        *s = State::RESET;
        s.secured = secured;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.statusa, s.addr, s.length, s.data, s.dcc[0], s.dcc[1], s.cfg, s.dcfg[0], s.dcfg[1],
        ] {
            w.write_u32(v)?;
        }
        w.write_bool(s.secured)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            statusa: r.read_u32()? & 0x1f,
            addr: r.read_u32()?,
            length: r.read_u32()?,
            data: r.read_u32()?,
            dcc: [r.read_u32()?, r.read_u32()?],
            cfg: r.read_u32()? & 0x1f,
            dcfg: [r.read_u32()?, r.read_u32()?],
            secured: r.read_bool()?,
        };
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.dsu` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x DSU: the device identification, the CRC32 engine, the debug channels, the CoreSight ROM table",
    properties: &[PropertySpec {
        name: "did",
        kind: ValueKind::Uint,
        required: false,
        summary: "the DID register (default 0x60060304, an ATSAMD51J20A rev. D)",
    }],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Dsu>> {
    periph::build(props, |r, _| {
        Ok(Dsu {
            did: r.or_range("did", u64::from(DID_SAMD51J20A), 0..=0xffff_ffff)? as u32,
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[])
        .prop(PropSchema::new("did", ValueKind::Uint))
        .port("secured", PortDir::In)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
    use alloc::sync::Arc;

    #[test]
    fn the_did_says_samd51j20a_and_the_rom_table_is_coresight() {
        let d = build(&Props::new()).unwrap();
        let did = d.peek(0x18);
        assert_eq!(did >> 28, 6, "Cortex-M4F");
        assert_eq!(did >> 16 & 0x3f, 6, "SAM D51");
        assert_eq!(did & 0xff, 4, "1 MiB, 256 KiB, 64 pins");
        assert_eq!(d.peek(0x118), did, "mirrored in the external range");
        assert_eq!(d.peek(0x1ffc), 0xb1);
        assert_eq!(d.peek(0x1fe0) | (d.peek(0x1fe4) & 0xf) << 8, 0xcd0, "PARTNUM");
    }

    #[test]
    fn crc32_matches_the_standard_check_value() {
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", Arc::new(RamStore::new(0x1000))), 0x2000_0000)
            .unwrap();
        // "123456789" padded to a word with "abc": the CRC of the 12 bytes.
        space
            .write_bytes(0x2000_0000, b"123456789abc", MemAttrs::DEFAULT)
            .unwrap();
        let d = build(&Props::new()).unwrap();
        d.attach_bus(&space, RequesterId(2));
        d.poke(0x04, 0x2000_0000);
        d.poke(0x08, 12);
        d.poke(0x0c, 0xffff_ffff);
        d.poke_n(0x00, 1, CRC);
        assert_eq!(d.peek_n(0x01, 1) & (DONE | BERR), DONE);
        let expect = !b"123456789abc".iter().fold(0xffff_ffffu32, |c, b| crc32_byte(c, *b));
        assert_eq!(!d.peek(0x0c), expect);
        // And the standard check value for "123456789", 0xCBF43926.
        assert_eq!(!b"123456789".iter().fold(0xffff_ffffu32, |c, b| crc32_byte(c, *b)), 0xcbf4_3926);
    }

    #[test]
    fn prot_follows_the_security_bit() {
        let d = build(&Props::new()).unwrap();
        d.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(d.peek_n(0x02, 1) & PROT, PROT);
        d.poke_n(0x00, 1, CE);
        assert_eq!(d.peek_n(0x01, 1) & PERR, PERR);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x10, 0x1234);
        a.poke(0x0c, 0xdead_beef);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x0c), 0xdead_beef);
    }
}
