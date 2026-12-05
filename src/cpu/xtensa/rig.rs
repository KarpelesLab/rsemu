//! A test board: a processor on two RAMs with the ESP32's vector layout.

// ---------------------------------------------------------------------------
// A test board: two RAMs and the ESP32's vector layout
// ---------------------------------------------------------------------------

use alloc::sync::Arc;

use crate::core::space::{AddressSpace, RamStore, Region};

use super::asm::Asm;
use super::{Config, Cpu};

/// Instruction RAM, where `VECBASE` and the reset vector point.
pub(super) const IRAM: u32 = 0x4000_0000;
/// Data RAM.
pub(super) const DRAM: u32 = 0x3ffe_0000;
/// Where the test programs put their stack.
pub(super) const STACK: u32 = 0x3fff_f000;
/// Where self-checking programs report: a word they write 1 (pass) or a
/// failure number to.
pub(super) const RESULT: u32 = 0x3fff_fff0;

// The scratch addresses really are inside the data RAM.
const _: () = assert!(RESULT > DRAM && RESULT < DRAM + 0x2_0000);
const _: () = assert!(STACK > DRAM && STACK < DRAM + 0x2_0000);

/// A processor on two RAMs.
pub(super) struct Rig {
    pub cpu: Cpu,
    pub iram: Arc<RamStore>,
    pub dram: Arc<RamStore>,
}

impl Rig {
    pub(super) fn new(cfg: Config) -> Rig {
        let iram = Arc::new(RamStore::new(0x2_0000));
        let dram = Arc::new(RamStore::new(0x2_0000));
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(Region::ram("iram", Arc::clone(&iram)), u64::from(IRAM))
            .unwrap();
        space
            .topology()
            .map(Region::ram("dram", Arc::clone(&dram)), u64::from(DRAM))
            .unwrap();
        let cpu = Cpu::new(cfg);
        cpu.attach_space(Arc::new(space));
        Rig { cpu, iram, dram }
    }

    pub(super) fn esp32() -> Rig {
        Rig::new(Config::ESP32)
    }

    fn store(&self, addr: u32) -> (&RamStore, u64) {
        if addr >= IRAM {
            (&self.iram, u64::from(addr - IRAM))
        } else {
            (&self.dram, u64::from(addr - DRAM))
        }
    }

    pub(super) fn load(&self, addr: u32, bytes: &[u8]) {
        let (ram, off) = self.store(addr);
        ram.write_at(off, bytes).unwrap();
    }

    pub(super) fn r32(&self, addr: u32) -> u32 {
        let (ram, off) = self.store(addr);
        let mut b = [0u8; 4];
        ram.read_at(off, &mut b).unwrap();
        u32::from_le_bytes(b)
    }

    pub(super) fn w32(&self, addr: u32, v: u32) {
        self.load(addr, &v.to_le_bytes());
    }

    /// Assemble at `addr` and load it.
    pub(super) fn asm_at(&self, addr: u32, f: impl FnOnce(&mut Asm)) {
        let mut a = Asm::new(addr);
        f(&mut a);
        let code = a.finish();
        self.load(addr, &code);
    }

    /// Assemble the program at the reset vector.
    pub(super) fn program(&self, f: impl FnOnce(&mut Asm)) {
        self.asm_at(self.cpu.config().reset_vector, f);
    }

    pub(super) fn steps(&self, n: usize) {
        for _ in 0..n {
            self.cpu.step();
        }
    }

    /// `PS` as an operating system runs: user vector mode, windows on,
    /// interrupts at level 0, `EXCM` clear.
    pub(super) fn normal_ps(&self) {
        assert!(self.cpu.set_sr(230, super::ps::WOE | super::ps::UM));
    }

    /// Install the window-exception handlers of *ISA Reference Manual*
    /// §4.7.1.6 at their `VECBASE` offsets.
    pub(super) fn window_vectors(&self) {
        let v = self.cpu.config().vectors;
        let base = v.vecbase_reset;
        self.asm_at(base + v.overflow[0], |a| {
            a.s32e(0, 5, -16);
            a.s32e(1, 5, -12);
            a.s32e(2, 5, -8);
            a.s32e(3, 5, -4);
            a.rfwo();
        });
        self.asm_at(base + v.underflow[0], |a| {
            a.l32e(0, 5, -16);
            a.l32e(1, 5, -12);
            a.l32e(2, 5, -8);
            a.l32e(3, 5, -4);
            a.rfwu();
        });
        self.asm_at(base + v.overflow[1], |a| {
            a.s32e(0, 9, -16);
            a.l32e(0, 1, -12);
            a.s32e(1, 9, -12);
            a.s32e(2, 9, -8);
            a.s32e(3, 9, -4);
            a.s32e(4, 0, -32);
            a.s32e(5, 0, -28);
            a.s32e(6, 0, -24);
            a.s32e(7, 0, -20);
            a.rfwo();
        });
        self.asm_at(base + v.underflow[1], |a| {
            a.l32e(0, 9, -16);
            a.l32e(1, 9, -12);
            a.l32e(2, 9, -8);
            a.l32e(7, 1, -12);
            a.l32e(3, 9, -4);
            a.l32e(4, 7, -32);
            a.l32e(5, 7, -28);
            a.l32e(6, 7, -24);
            a.l32e(7, 7, -20);
            a.rfwu();
        });
        self.asm_at(base + v.overflow[2], |a| {
            a.s32e(0, 13, -16);
            a.l32e(0, 1, -12);
            a.s32e(1, 13, -12);
            a.s32e(2, 13, -8);
            a.s32e(3, 13, -4);
            for (i, off) in (4..12).zip((-48..=-20).step_by(4)) {
                a.s32e(i, 0, off);
            }
            a.rfwo();
        });
        self.asm_at(base + v.underflow[2], |a| {
            a.l32e(0, 13, -16);
            a.l32e(1, 13, -12);
            a.l32e(2, 13, -8);
            a.l32e(11, 1, -12);
            a.l32e(3, 13, -4);
            for (i, off) in (4..11).zip((-48..=-24).step_by(4)) {
                a.l32e(i, 11, off);
            }
            a.l32e(11, 11, -20);
            a.rfwu();
        });
    }

    /// Put `L: j L` at every general and interrupt vector, so a test can
    /// see which one was taken by where the processor parks.
    pub(super) fn parking_vectors(&self) {
        let v = self.cpu.config().vectors;
        let base = v.vecbase_reset;
        let mut spots = alloc::vec![v.kernel, v.user, v.double];
        spots.extend_from_slice(&v.level[2..]);
        for off in spots {
            self.asm_at(base + off, |a| {
                let l = a.mark();
                a.j(l);
            });
        }
    }
}
