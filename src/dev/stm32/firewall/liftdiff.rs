//! The Armv7-M lifter against its interpreter, behind an `st.firewall`.
//!
//! The core's lockstep harness (`cpu/arm/v7m/liftdiff.rs`) runs one program on
//! the interpreter and on every JIT engine and compares them after every
//! budget. These cases put a firewall in the core's bus path, as an STM32L496
//! or L4S5 has it: the core's space is nothing but the firewall's `bus` filter
//! over the memory, and the firewall's snapshot and the reset pulses it sent
//! are compared with the core's. What the filter publishes clear is served from
//! the memory behind it by the core's caches and by `jit-host`'s software TLB,
//! and everything else — the call gate, the segments while closed, every fetch
//! that may close it — still reaches the filter, so the cases hold the three
//! engines to the filter's verdicts as well as to each other.
//!
//! They lived with the harness until the split (`docs/split/design.md` §2.5):
//! `dev-stm32` depends on `cpu-arm`, so the core naming the firewall would
//! close a cycle. The harness takes any [`Fence`]; this file brings the
//! firewall.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::Device;
use crate::core::space::{AddressSpace, Mapping, MemAttrs, Perms};
use crate::core::state::{ChunkWriter, MachineShape, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::value::Width;
use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink, WireSource};
use crate::cpu::arm::v7m::liftdiff::{
    CODE_BASE, Case, DATA_BASE, DATA_SIZE, Fence, Fenced, PTR_A, PTR_B, Verdict, agreed, bl,
    every_budget, random_program, rig, scaffold,
};
use crate::cpu::arm::v7m::{Config, Engine};

use super::{CLASS, Firewall};

// ---------------------------------------------------------------------------
// The firewall in the core's bus path
// ---------------------------------------------------------------------------

/// Where the firewall's registers are, in the memory behind it as on the
/// part (RM0351 §4.4).
const REGS: u32 = 0x4001_1c00;

/// An `st.firewall` between the core and its memory, armed as this says
/// before the core leaves reset.
///
/// The segment registers are what `FW_CSSA` through `FW_VDSL` are written
/// with: the two flash segments' starts are offsets from [`CODE_BASE`] (the
/// code region stands for the flash) and the volatile one's from
/// [`DATA_BASE`]. The firewall's own registers are at [`REGS`], where a
/// program writes `FW_CR`.
#[derive(Clone, Copy, Debug)]
struct StFence {
    /// `FW_CSSA`, `FW_CSL`, `FW_NVDSSA`, `FW_NVDSL`, `FW_VDSSA`, `FW_VDSL`.
    segments: [u32; 6],
    /// Whether `FWDIS` is cleared, which switches the firewall on.
    enabled: bool,
}

/// Counts rising edges on the firewall's reset line: what a violation sends,
/// and with no board here, all it does.
#[derive(Debug, Default)]
struct Pulses(AtomicU32);

impl WireSink for Pulses {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// What a fenced rig keeps of its firewall.
struct StFenced {
    fw: Arc<Firewall>,
    pulses: Arc<Pulses>,
    /// The memory behind the filter, which the filter holds weakly.
    _mem: Arc<AddressSpace>,
}

impl Fenced for StFenced {
    fn resets(&self) -> u32 {
        self.pulses.0.load(Ordering::Relaxed)
    }

    /// The firewall's snapshot and its pulse count.
    fn observe(&self) -> Vec<u8> {
        let mut writer = StateWriter::new(MachineShape::new());
        {
            let mut chunk: ChunkWriter<'_> = writer
                .chunk("fw", CLASS.name, CLASS.version)
                .expect("a chunk");
            Device::save(self.fw.as_ref(), &mut chunk).expect("saves");
        }
        let mut bytes = writer.to_vec().expect("serialises");
        bytes.extend_from_slice(&self.resets().to_le_bytes());
        bytes
    }
}

impl Fence for StFence {
    fn build(&self, mem: Arc<AddressSpace>) -> (Arc<AddressSpace>, Box<dyn Fenced>) {
        let fw = Arc::new(Firewall::build(
            u64::from(CODE_BASE),
            u64::from(DATA_BASE),
            1 << 32,
        ));
        mem.topology()
            .map(
                Device::region(fw.as_ref(), "regs").expect("regs"),
                u64::from(REGS),
            )
            .expect("the registers fit");
        fw.attach_bus(&mem);
        for (k, value) in self.segments.iter().enumerate() {
            mem.write(
                u64::from(REGS) + 4 * k as u64,
                Width::U32,
                u64::from(*value),
                MemAttrs::DEFAULT,
            )
            .expect("a segment register");
        }
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let pulses = Arc::new(Pulses::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&pulses) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(fw.as_ref(), "reset", WireSource::new(wire, id)).expect("reset");
        fw.set_fwdis(!self.enabled);
        let bus = AddressSpace::new("cpubus", 32).into_shared();
        bus.topology()
            .map_with(
                Mapping::new(Device::region(fw.as_ref(), "bus").expect("bus"), 0)
                    .with_perms(Perms::RWX),
            )
            .expect("the filter covers the bus");
        (
            bus,
            Box::new(StFenced {
                fw,
                pulses,
                _mem: mem,
            }),
        )
    }
}

/// The flash segments' starts, as offsets from [`CODE_BASE`], and the
/// volatile one's from [`DATA_BASE`]. The code segment is one whole
/// translation page, so blocks are admitted in it while it is open.
const FW_CSSA: u32 = 0x2000;
const FW_NVDSSA: u32 = 0x3000;
const FW_VDSSA: u32 = 0x2000;

/// `FW_CR`'s bits (RM0351 §4.4.7).
const FPA: u32 = 1;
const VDS: u32 = 2;
const VDE: u32 = 4;

/// The segments every firewall case arms: a 4 KiB code segment, a
/// 256-byte non-volatile one in the next page and a 256-byte volatile
/// one in SRAM.
fn fence(enabled: bool) -> Arc<dyn Fence> {
    Arc::new(StFence {
        segments: [FW_CSSA, 0x1000, FW_NVDSSA, 0x100, FW_VDSSA, 0x100],
        enabled,
    })
}

/// What a firewall case's program does.
#[derive(Clone, Copy, Default)]
struct Walk {
    /// Call the protected routine through its gate every pass.
    gate: bool,
    /// What the routine writes to `FW_CR` on its way out: `FPA`, or not.
    cr: u32,
    /// `FW_CR` written before the loop, for `VDS` and `VDE`.
    setup_cr: u32,
    /// Load the non-volatile segment from outside every pass.
    nvds_outside: bool,
    /// Load and store the volatile segment from outside every pass.
    vds_outside: bool,
    /// SysTick's reload, zero for none.
    reload: u32,
}

/// A program behind the firewall: a loop over plain RAM outside every
/// segment, with whatever `walk` adds, and a protected routine at the
/// code segment's call gate that reads both data segments, writes the
/// volatile one, writes `FW_CR` and returns.
fn fenced(name: &str, enabled: bool, walk: Walk) -> Case {
    let gate = CODE_BASE + FW_CSSA;
    let mut a = scaffold();
    if walk.reload != 0 {
        a.mov32(0, 0xe000_e010)
            .mov32(1, walk.reload)
            .str_imm(1, 0, 4)
            .mov32(1, 0)
            .str_imm(1, 0, 8)
            .mov32(1, 7)
            .str_imm(1, 0, 0);
    }
    a.mov32(2, REGS + 0x20)
        .mov32(3, walk.setup_cr)
        .str_imm(3, 2, 0)
        .mov32(3, walk.cr | walk.setup_cr)
        .mov32(4, DATA_BASE + FW_VDSSA)
        .mov32(5, CODE_BASE + FW_NVDSSA)
        .mov32(PTR_A, DATA_BASE + 0x4000)
        .mov32(PTR_B, DATA_BASE + 0x8000);
    let head = a.here(CODE_BASE);
    a.h(0x6830) // ldr r0, [r6]
        .h(0x3001) // adds r0, #1
        .h(0x6030) // str r0, [r6]
        .h(0x7931) // ldrb r1, [r6, #4]
        .h(0x8179) // strh r1, [r7, #10]
        .h(0xc703) // stmia r7!, {r0, r1}
        .h(0x3f08); // subs r7, #8
    if walk.nvds_outside {
        a.h(0x6829); // ldr r1, [r5]
    }
    if walk.vds_outside {
        a.h(0x6861) // ldr r1, [r4, #4]
            .h(0x6021); // str r1, [r4]
    }
    if walk.gate {
        let from = a.here(CODE_BASE);
        let [x, y] = bl(from, gate + 4);
        a.h(x).h(y);
    }
    let from = a.here(CODE_BASE) + 4;
    a.h(0xe000 | ((head.wrapping_sub(from) >> 1) & 0x7ff) as u16);
    while a.here(CODE_BASE) < gate {
        a.spin();
    }
    // The dummy word, then the gate's two words, then the routine.
    a.spin()
        .spin()
        .h(0xbf00) // nop
        .h(0xbf00)
        .h(0xbf00)
        .h(0xbf00)
        .h(0x6830) // ldr r0, [r6]
        .h(0x3001) // adds r0, #1
        .h(0x6030) // str r0, [r6]
        .h(0x6829) // ldr r1, [r5]
        .h(0x1809) // adds r1, r1, r0
        .h(0x6021) // str r1, [r4]
        .h(0x6861) // ldr r1, [r4, #4]
        .h(0x6013) // str r3, [r2]
        .h(0x4770); // bx lr
    Case {
        name: name.into(),
        code: a.bytes(),
        data: (0..DATA_SIZE).map(|i| (i * 5 + 1) as u8).collect(),
        part: Config::CORTEX_M4,
        idle_skip: false,
        slices: vec![1000, 37, 3, 250],
        total: 6_000,
        fence: Some(fence(enabled)),
    }
}

/// `case` agreed at its own budgets and at every budget to `n`.
fn fenced_agree(case: &Case, n: u64) -> Verdict {
    let v = agreed(case);
    every_budget(case, n);
    v
}

/// Whether this build has a host backend whose generated code serves
/// plain memory itself.
const INLINES: bool = cfg!(all(
    feature = "jit-x86",
    target_os = "linux",
    target_arch = "x86_64"
));

#[test]
fn plain_memory_behind_a_disabled_or_closed_firewall_is_served_inline() {
    // Disabled, the filter publishes everything clear; closed, every
    // page outside the segments. Either way generated code serves the
    // loop's RAM from the memory behind the filter, and nothing is
    // judged that the filter would have judged differently.
    for enabled in [false, true] {
        for reload in [0, 97] {
            let walk = Walk {
                reload,
                ..Walk::default()
            };
            let v = fenced_agree(&fenced("fenced plain memory", enabled, walk), 30);
            assert_eq!(v.resets, 0);
            assert!(!INLINES || v.inlined > 0, "nothing inlined: {v:?}");
        }
    }
}

#[test]
fn the_call_gate_opens_the_firewall_and_fpa_closes_it_again() {
    // Every pass enters the protected routine through its gate — two
    // fetches the filter sees, whatever the engine — reads both data
    // segments and writes the volatile one while open, sets `FPA` and
    // returns, which closes it. In all four `VDS`/`VDE` settings.
    for setup_cr in [0, VDS, VDE, VDS | VDE] {
        let walk = Walk {
            gate: true,
            cr: FPA,
            setup_cr,
            ..Walk::default()
        };
        let case = fenced("fenced gate", true, walk);
        let v = fenced_agree(&case, 40);
        assert_eq!(v.resets, 0, "a legal walk reset the part");
        assert!(!INLINES || v.inlined > 0, "nothing inlined: {v:?}");
        // And the routine ran: it bumps the counter the loop bumps too,
        // so the word went up by two a pass rather than one.
        let r = rig(&case, Engine::JitHost);
        r.cpu.run(case.total);
        let mut word = [0u8; 4];
        r.data.read_at(0x4000, &mut word).expect("reads");
        let first = (0..4u64)
            .map(|i| (0x4000 + i) * 5 + 1)
            .fold(0u32, |w, b| (w >> 8) | (u32::from(b as u8) << 24));
        assert!(
            u32::from_le_bytes(word).wrapping_sub(first) > 40,
            "the routine did not go round"
        );
    }
}

#[test]
fn a_protected_segment_read_from_outside_resets_after_the_gate_was_open() {
    // While open, every load and store is clear, so the non-volatile
    // segment's page is served from the memory behind the filter; once
    // `FPA` closes the firewall the same load from outside is a
    // violation, which only the filter can see. A translated core whose
    // table outlived the close would read it.
    for (nvds_outside, vds_outside, setup_cr) in [
        (true, false, 0),
        (false, true, 0),
        (false, true, VDS),
        (false, true, VDE),
    ] {
        let walk = Walk {
            gate: true,
            cr: FPA,
            setup_cr,
            nvds_outside,
            vds_outside,
            ..Walk::default()
        };
        let v = fenced_agree(&fenced("fenced violation", true, walk), 40);
        if setup_cr & VDS == 0 {
            assert!(v.resets > 0, "no violation: {v:?}");
        } else {
            assert_eq!(v.resets, 0, "a shared segment reset the part");
        }
    }
    // And from outside with the gate never walked.
    let walk = Walk {
        nvds_outside: true,
        ..Walk::default()
    };
    let v = fenced_agree(&fenced("fenced closed violation", true, walk), 30);
    assert!(v.resets > 0, "no violation: {v:?}");
}

#[test]
fn leaving_without_fpa_or_on_an_interrupt_resets_where_the_filter_says() {
    // No `FPA` on the way out: the return's fetch is the violation.
    let walk = Walk {
        gate: true,
        cr: 0,
        ..Walk::default()
    };
    let v = fenced_agree(&fenced("fenced exit without fpa", true, walk), 40);
    assert!(v.resets > 0, "no violation: {v:?}");
    // SysTick taking the core out of the open routine, with and without
    // `FPA` set ahead of it, at reloads that land in the routine and in
    // the gate itself.
    for cr in [0, FPA] {
        for reload in [23, 41, 60] {
            let walk = Walk {
                gate: true,
                cr,
                reload,
                ..Walk::default()
            };
            agreed(&fenced("fenced interrupt", true, walk));
        }
    }
}

#[test]
fn random_programs_agree_behind_a_closed_firewall() {
    // The random corpus, behind an enabled firewall whose volatile
    // segment sits in the middle of what the programs' first data
    // pointer reaches, so their accesses are clear, refused and
    // straddling at random.
    let mut resets = 0;
    for seed in 0..40 {
        let case = Case {
            fence: Some(Arc::new(StFence {
                segments: [0xc000, 0x100, 0xd000, 0x100, 0x4040, 0x40],
                enabled: true,
            })),
            ..random_program(seed, Config::CORTEX_M4)
        };
        resets += agreed(&case).resets;
    }
    assert!(resets > 0, "no program touched the segment");
}
