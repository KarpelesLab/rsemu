//! How fast the M-profile interpreter runs, in guest instructions and guest
//! cycles per wall second.
//!
//! The fourth dispatch benchmark. What it measures is the core through the
//! two doors a caller has — [`ArmV7m::step`], one instruction a call, and
//! [`ArmV7m::run_budget`], which is what a machine's scheduler calls — and
//! then the same core inside a whole `stm32wb55` board, where the scheduler
//! and every device model are in the loop too.
//!
//! `--engine` picks the execution engine: `interp` (the default), and in a
//! build with `cpu-arm-v7m-lift` and `jit`, `jit` (Thumb-2 lifted into the IR
//! and run on its portable backend) and `jit-host` (the host code generator,
//! with `jit-x86` on an x86-64 Linux host). The digest column is the same
//! number under all three, which is the point of it: the engines are a speed
//! knob and never a semantic one. A translated core's `step` door runs one
//! block's first instruction a call, so it is the `run_budget` rows that say
//! what translating buys.
//!
//! # The line this is measured against
//!
//! An embedded Cortex-M is clocked at 60–70 MHz, and the core charges one
//! cycle per bus access, so "real time" is **70 million guest cycles a wall
//! second** through `run_budget`, single-threaded. Every row reports its
//! cycles per second and that number over the line; a board row below 1.00×
//! is a firmware that runs slower than the hardware it was written for.
//!
//! # The guests
//!
//! Written here rather than fetched (CLAUDE.md, "Testing"); every encoding
//! was assembled with `llvm-mc -triple=thumbv7em` and is named beside it.
//!
//! * **`alu`** — five data-processing instructions and a backward `B`, no
//!   data access: fetch, decode and flag arithmetic and nothing else.
//! * **`mem`** — three loads and two stores of three widths over RAM, so the
//!   data path through the address space is half of every iteration.
//! * **`call`** — `BL`, `PUSH`, `POP {pc}`, `BX LR` and two conditional
//!   branches: every way the PC is written, and the block transfers.
//! * **`mmio`** — a load and a store to a device register, then a test and a
//!   branch: the polling loop every HAL's `while (!(SR & FLAG))` is.
//! * **`systick`** — the `alu` loop under a SysTick interrupt every 1000
//!   cycles, whose handler counts in RAM: exception entry and return, and the
//!   pending scan with something in it.
//! * **`div`** — `UDIV` and `SDIV` by a nonzero register, and the
//!   arithmetic that feeds the next pair.
//! * **`fp`** — three single-precision operations, a `VLDR` and a `VSTR`
//!   (with `cpu-arm-v7m-fp`).
//! * **`dsp`** — the DSP extension a fixed-point filter is made of: the
//!   halfword and dual multiply-accumulates, a saturating add, a parallel add
//!   and the `SEL` it feeds, both saturations and a pack.
//!
//! The board table runs three firmwares on a `stm32wb55` clocked at 64 MHz
//! with a 1 kHz SysTick: `busy` (RAM and arithmetic, no peripheral), `poll`
//! (the same with a `GPIOA_IDR` read every iteration), and `busy-ram`, which
//! is `busy` executing from SRAM1 rather than flash. That last row is there
//! to price one thing: on this board the flash array's read side is a device
//! (`dev::stm32::flash` judges every read when the part has a secure area),
//! so every instruction fetched from flash is a call into a device model,
//! and the gap between `busy` and `busy-ram` is what that costs.
//!
//! `--bus fw` puts the bare core where an STM32L496's or L4S5's is — the
//! Coldcard parts — behind an `st.firewall`'s `bus` filter, with the
//! firewall enabled and its three segments where none of the guests reach
//! (the `l4_status_polls` firmware's, a code and a data segment in flash and
//! a volatile one in SRAM). Every access then crosses the filter, or the
//! pass-through it publishes (`core::space`'s `passage`). The digests are
//! the `mem` bus's, since the firewall has nothing to say about any of it.
//!
//! `--mpu` runs every bare-core guest with the MPU on, as firmware that
//! protects itself keeps it (#127): the code and stack RAM read/write and
//! executable, a no-access guard below the stack, the data RAM and the
//! peripheral region execute-never, and the background region for
//! privileged code. Nothing any guest does is refused, so the digests are
//! the ones without it, and the difference between the two runs is what
//! the MPU's checks cost.
//!
//! Idle skipping (`core::idle`) is off throughout: it is a different
//! mechanism, and a benchmark that let it fire would be timing how long it
//! takes to not run the guest.
//!
//! # The digest column
//!
//! Each row prints a digest of the core's registers and cycle count after
//! the run. It is deterministic, so it is the same on every run and — the
//! point — the same before and after any change that claims to be an
//! optimisation rather than a change of behaviour.
//!
//! ```text
//! cargo bench --bench v7m_dispatch
//! cargo bench --bench v7m_dispatch -- --insns 5000000 --reps 7 --quantum 3200
//! cargo bench --bench v7m_dispatch -- --guest mem
//! cargo bench --bench v7m_dispatch -- --smoke
//! cargo bench --bench v7m_dispatch -- --no-step --guest alu
//! cargo bench --bench v7m_dispatch -- --mpu
//! cargo bench --bench v7m_dispatch --features jit,jit-x86 -- --engine jit-host
//! cargo bench --bench v7m_dispatch --features jit,jit-x86 -- --engine jit-host --bus fw
//! ```

use std::sync::Arc;
use std::time::Instant;

use rsemu::core::space::UnassignedPolicy;
use rsemu::core::space::{AddressSpace, MemAttrs, MemOps, MemResult, RamStore, Region};
use rsemu::cpu::arm::v7m::{ArmV7m, Config, Engine};

/// The real-time line: guest cycles per wall second.
const LINE: f64 = 70e6;

/// Where the code goes; the vector table is at zero.
const ENTRY: u32 = 0x200;
/// Where the interrupt handler goes.
const HANDLER: u32 = 0x300;
/// The initial stack pointer, the top of the low RAM.
const STACK: u32 = 0x4000;
/// The data RAM.
const SRAM: u32 = 0x2000_0000;
/// The device register pair the `mmio` guest polls.
const DEVICE: u32 = 0x4002_0000;
/// Where `--bus fw` maps the firewall's registers (RM0351 §4.4).
#[cfg(feature = "dev-stm32-firewall")]
const FW: u64 = 0x4001_1c00;

/// Where the core sits: `--bus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Bus {
    /// On the memory map.
    Mem,
    /// Behind an enabled firewall's filter.
    #[cfg(feature = "dev-stm32-firewall")]
    Fw,
}

/// A two-register device: reads answer zero, writes are counted and dropped.
#[derive(Debug, Default)]
struct Status {
    writes: std::sync::atomic::AtomicU64,
}

impl MemOps for Status {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        self.writes
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Ok(())
    }
}

/// One guest program and how to set the core up for it.
struct Guest {
    name: &'static str,
    cfg: Config,
    code: &'static [u16],
    /// Called once the reset sequence has run and the PC is at [`ENTRY`].
    setup: fn(&ArmV7m),
}

/// `alu`.
const ALU: &[u16] = &[
    0x1840, // adds r0, r0, r1
    0x4042, // eors r2, r0
    0x00d3, // lsls r3, r2, #3
    0x1ae4, // subs r4, r4, r3
    0xeb05, 0x0580, // add.w r5, r5, r0, lsl #2
    0xe7f8, // b .-12
];

/// `div`: `r1` is the divisor, never zero.
const DIV: &[u16] = &[
    0xfbb0, 0xf2f1, // udiv r2, r0, r1
    0xfb92, 0xf3f1, // sdiv r3, r2, r1
    0x18c0, // adds r0, r0, r3
    0x3007, // adds r0, #7
    0xe7f8, // b .-12
];

/// `mem`: `r0` and `r1` point into [`SRAM`], `r5` indexes it.
const MEM: &[u16] = &[
    0x6802, // ldr r2, [r0]
    0x3201, // adds r2, #1
    0x600a, // str r2, [r1]
    0x7903, // ldrb r3, [r0, #4]
    0x810b, // strh r3, [r1, #8]
    0xf850, 0x4025, // ldr.w r4, [r0, r5, lsl #2]
    0xe7f7, // b .-14
];

/// `call`.
const CALL: &[u16] = &[
    0xf000, 0xf806, // 00: bl func
    0x3101, // 04: adds r1, #1
    0x4291, // 06: cmp r1, r2
    0xd100, // 08: bne skip
    0x2100, // 0a: movs r1, #0
    0xe7f8, // 0c: skip: b .-12
    0xbf00, // 0e: nop
    0xb510, // 10: func: push {r4, lr}
    0x3003, // 12: adds r0, #3
    0xf000, 0xf801, // 14: bl leaf
    0xbd10, // 18: pop {r4, pc}
    0x4770, // 1a: leaf: bx lr
];

/// `mmio`: `r1` points at [`DEVICE`].
const MMIO: &[u16] = &[
    0x6808, // ldr r0, [r1]
    0x6048, // str r0, [r1, #4]
    0x4210, // tst r0, r2
    0xd0fb, // beq .-6
    0xe7fa, // b .-8
];

/// `dsp`.
const DSP: &[u16] = &[
    0xfb11, 0x4402, // smlabb r4, r1, r2, r4
    0xfb21, 0x4402, // smlad r4, r1, r2, r4
    0xfa80, 0xf084, // qadd r0, r4, r0
    0xfa91, 0xf102, // sadd16 r1, r1, r2
    0xfaa1, 0xf582, // sel r5, r1, r2
    0xf304, 0x030f, // ssat r3, #16, r4
    0xf3a5, 0x0604, // usat16 r6, #4, r5
    0xeac2, 0x1243, // pkhbt r2, r2, r3, lsl #5
    0xe7ee, // b .-32
];

/// The SysTick handler: count in the first word of [`SRAM`].
const TICK_HANDLER: &[u16] = &[
    0xf240, 0x0000, // movw r0, #0
    0xf2c2, 0x0000, // movt r0, #0x2000
    0x6801, // ldr r1, [r0]
    0x3101, // adds r1, #1
    0x6001, // str r1, [r0]
    0x4770, // bx lr
];

/// `fp`: `r0` points into [`SRAM`].
#[cfg(feature = "cpu-arm-v7m-fp")]
const FP: &[u16] = &[
    0xee30, 0x0a20, // vadd.f32 s0, s0, s1
    0xee20, 0x1a20, // vmul.f32 s2, s0, s1
    0xee71, 0x1a40, // vsub.f32 s3, s2, s0
    0xed90, 0x2a00, // vldr s4, [r0]
    0xedc0, 0x1a01, // vstr s3, [r0, #4]
    0xe7f4, // b .-20
];

fn guests() -> Vec<Guest> {
    // Pushed to only when the FPU guest is built in.
    #[cfg_attr(not(feature = "cpu-arm-v7m-fp"), allow(unused_mut))]
    let mut all = vec![
        Guest {
            name: "alu",
            cfg: Config::CORTEX_M4,
            code: ALU,
            setup: |cpu| {
                cpu.set_reg(1, 0x9e37_79b9);
            },
        },
        Guest {
            name: "mem",
            cfg: Config::CORTEX_M4,
            code: MEM,
            setup: |cpu| {
                cpu.set_reg(0, SRAM);
                cpu.set_reg(1, SRAM + 0x100);
                cpu.set_reg(5, 9);
            },
        },
        Guest {
            name: "call",
            cfg: Config::CORTEX_M4,
            code: CALL,
            setup: |cpu| {
                cpu.set_reg(2, 3);
            },
        },
        Guest {
            name: "mmio",
            cfg: Config::CORTEX_M4,
            code: MMIO,
            setup: |cpu| {
                cpu.set_reg(1, DEVICE);
                cpu.set_reg(2, 1);
            },
        },
        Guest {
            name: "div",
            cfg: Config::CORTEX_M4,
            code: DIV,
            setup: |cpu| {
                cpu.set_reg(0, 0x1234_5678);
                cpu.set_reg(1, 7);
            },
        },
        Guest {
            name: "dsp",
            cfg: Config::CORTEX_M4,
            code: DSP,
            setup: |cpu| {
                cpu.set_reg(1, 0x0003_7ff9);
                cpu.set_reg(2, 0x7ffe_8001);
            },
        },
        Guest {
            name: "systick",
            cfg: Config::CORTEX_M4,
            code: ALU,
            setup: |cpu| {
                cpu.set_reg(1, 0x9e37_79b9);
                cpu.with_sys(|sys| {
                    // ENABLE | TICKINT | CLKSOURCE, a wrap every 1000 cycles.
                    sys.syst_rvr = 999;
                    sys.syst_cvr = 999;
                    sys.syst_csr = 0b111;
                });
            },
        },
    ];
    #[cfg(feature = "cpu-arm-v7m-fp")]
    all.push(Guest {
        name: "fp",
        cfg: Config::CORTEX_M4F,
        code: FP,
        setup: |cpu| {
            cpu.set_reg(0, SRAM + 0x40);
            // CP10 and CP11 at full access.
            cpu.with_sys(|sys| sys.cpacr = 0xf << 20);
            cpu.set_s(0, 1.0f32.to_bits());
            cpu.set_s(1, 1.5f32.to_bits());
        },
    });
    all
}

/// A core with the guest loaded, the reset sequence consumed and the PC at
/// [`ENTRY`].
fn core(guest: &Guest, args: &Args) -> (Arc<ArmV7m>, Arc<Status>) {
    let (engine, bus) = (args.engine, args.bus);
    let ram = Arc::new(RamStore::new(u64::from(STACK)));
    let put = |at: u32, bytes: &[u8]| ram.write_at(u64::from(at), bytes).expect("in RAM");
    put(0, &STACK.to_le_bytes());
    put(4, &(ENTRY | 1).to_le_bytes());
    // Every vector but SysTick's parks at a `B .`.
    put(0x100, &0xe7feu16.to_le_bytes());
    for n in 2..48u32 {
        put(n * 4, &0x101u32.to_le_bytes());
    }
    put(15 * 4, &(HANDLER | 1).to_le_bytes());
    for (i, half) in guest.code.iter().enumerate() {
        put(ENTRY + 2 * i as u32, &half.to_le_bytes());
    }
    for (i, half) in TICK_HANDLER.iter().enumerate() {
        put(HANDLER + 2 * i as u32, &half.to_le_bytes());
    }
    let sram = Arc::new(RamStore::new(0x1000));
    let device = Arc::new(Status::default());
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let mut topology = space.topology();
    topology.map(Region::ram("ram", ram), 0).expect("maps");
    topology
        .map(Region::ram("sram", sram), u64::from(SRAM))
        .expect("maps");
    topology
        .map(
            Region::io("device", 8, Arc::clone(&device) as Arc<dyn MemOps>),
            u64::from(DEVICE),
        )
        .expect("maps");
    drop(topology);
    let space = space.into_shared();
    let space = match bus {
        Bus::Mem => space,
        #[cfg(feature = "dev-stm32-firewall")]
        Bus::Fw => firewalled(space),
    };
    let cpu = Arc::new(ArmV7m::new(guest.cfg).with_engine(engine));
    cpu.attach_space(space);
    cpu.step();
    cpu.set_pc(ENTRY);
    (guest.setup)(&cpu);
    if args.mpu {
        protect(&cpu);
    }
    (cpu, device)
}

/// `--mpu`: the MPU on, in the shape firmware gives it (DDI 0403E.d B3.5:
/// `RBAR` and `RASR`, a region's size as `SIZE + 1` bits, `AP` at bits
/// 26:24, `XN` at 28, `TEX`/`S`/`C`/`B` at 21:16).
fn protect(cpu: &ArmV7m) {
    let rasr = |size_bits: u32, ap: u32, xn: bool, srd: u32, attrs: u32| {
        (u32::from(xn) << 28) | (ap << 24) | (attrs << 16) | (srd << 8) | ((size_bits - 1) << 1) | 1
    };
    cpu.with_sys(|sys| {
        // The code, the vectors and the stack: 16 KiB of normal memory,
        // read/write for everybody, executable.
        sys.mpu_rbar[0] = 0;
        sys.mpu_rasr[0] = rasr(14, 0b011, false, 0, 0b00_0010);
        // A 256-byte no-access guard at 8 KiB, under the stack.
        sys.mpu_rbar[1] = 0x2000;
        sys.mpu_rasr[1] = rasr(8, 0b000, true, 0, 0b00_0010);
        // The data RAM: read/write, execute-never, with its last eighth
        // switched out to the background.
        sys.mpu_rbar[2] = SRAM;
        sys.mpu_rasr[2] = rasr(12, 0b011, true, 0x80, 0b00_0110);
        // The peripheral region: device memory, execute-never.
        sys.mpu_rbar[3] = 0x4000_0000;
        sys.mpu_rasr[3] = rasr(29, 0b011, true, 0, 0b00_0101);
        // ENABLE | PRIVDEFENA.
        sys.mpu_ctrl = 0b101;
    });
}

/// The core's space for `--bus fw`: nothing but the `bus` filter of a
/// firewall fencing `mem`, enabled, with its segments where no guest goes.
/// The firewall and `mem` are kept alive by the regions that hold them.
#[cfg(feature = "dev-stm32-firewall")]
fn firewalled(mem: Arc<AddressSpace>) -> Arc<AddressSpace> {
    use rsemu::core::device::Device;
    use rsemu::core::space::{Mapping, Perms};
    use rsemu::core::value::Width;
    use rsemu::dev::stm32::firewall::Firewall;

    let fw = Arc::new(Firewall::build(0x0800_0000, u64::from(SRAM), 1 << 32));
    mem.topology()
        .map(Device::region(fw.as_ref(), "regs").expect("regs"), FW)
        .expect("maps");
    fw.attach_bus(&mem);
    // `FW_CSSA`, `FW_CSL`, `FW_NVDSSA`, `FW_NVDSL`, `FW_VDSSA`, `FW_VDSL`:
    // `l4_status_polls`'s segments, then `FWDIS` cleared.
    for (offset, value) in [
        (0x00, 0x7_0000),
        (0x04, 0x100),
        (0x08, 0x7_1000),
        (0x0c, 0x100),
        (0x10, 0x8000),
        (0x14, 0x400),
    ] {
        mem.write(FW + offset, Width::U32, value, MemAttrs::DEFAULT)
            .expect("a segment register");
    }
    fw.set_fwdis(false);
    let cpu = AddressSpace::new("cpubus", 32).into_shared();
    cpu.topology()
        .map_with(
            Mapping::new(Device::region(fw.as_ref(), "bus").expect("bus"), 0)
                .with_perms(Perms::RWX),
        )
        .expect("the filter covers the bus");
    // The filter holds `mem` weakly, as a board's does; the board holds it.
    std::mem::forget(mem);
    cpu
}

/// A digest of everything the run left in the core: FNV-1a over the
/// registers, `xPSR` and the cycle count.
fn digest(cpu: &ArmV7m) -> u64 {
    let regs = cpu.regs();
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut eat = |v: u64| {
        for b in v.to_le_bytes() {
            h = (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for r in regs.r {
        eat(u64::from(r));
    }
    eat(u64::from(regs.xpsr));
    eat(cpu.cycles());
    h
}

/// The guest ended the run still running: no refused access, not locked up.
fn check(name: &str, cpu: &ArmV7m) {
    assert_eq!(cpu.bus_faults().0, 0, "{name}: an access was refused");
    assert!(!cpu.is_locked_up(), "{name}: the core locked up");
}

/// Median, minimum and maximum of a set of rates.
struct Spread {
    med: f64,
    min: f64,
    max: f64,
}

fn spread(mut v: Vec<f64>) -> Spread {
    v.sort_by(f64::total_cmp);
    Spread {
        med: v[v.len() / 2],
        min: v[0],
        max: v[v.len() - 1],
    }
}

fn main() {
    let args = Args::parse(std::env::args().skip(1));
    println!(
        "rsemu v7m dispatch benchmark — {} guest instructions per run, {} runs per cell, \
         quantum {} cycles, engine {:?}, bus {:?}, MPU {}; M = 10^6 per wall second, [min..max] \
         beside each median\n",
        args.insns,
        args.reps,
        args.quantum,
        args.engine,
        args.bus,
        if args.mpu { "on" } else { "off" }
    );
    println!(
        "{:<8} {:<10} {:>28} {:>28} {:>6}  digest",
        "guest", "door", "Minsn/s", "Mcycle/s", "x70M"
    );
    for guest in guests().iter().filter(|g| g.name.contains(&args.guest)) {
        bare(guest, &args);
    }
    #[cfg(feature = "machine-stm32wb55")]
    if "board".contains(&args.guest) || args.guest.is_empty() {
        println!();
        board::run(&args);
    }
}

/// Both doors of a bare core running `guest`.
fn bare(guest: &Guest, args: &Args) {
    // `step`: one instruction a call, so the instruction count is the loop's
    // own and the cycle count is what the core says it charged.
    let mut insn_rate = Vec::new();
    let mut cycle_rate = Vec::new();
    let mut cycles = 0;
    let mut seen = 0;
    if !args.step {
        // Only the cycle count is wanted from the stepped run: at most a
        // hundred thousand steps of it, untimed, scaled up — so that a
        // profile or an instruction count is `run_budget`'s. Every guest is
        // a loop, so the ratio of cycles to instructions is the whole run's.
        let (cpu, _device) = core(guest, args);
        let start = cpu.cycles();
        let part = args.insns.clamp(1, 100_000);
        for _ in 0..part {
            cpu.step();
        }
        cycles = (cpu.cycles() - start) * args.insns / part;
    }
    for _ in 0..args.reps * usize::from(args.step) {
        let (cpu, _device) = core(guest, args);
        let start = cpu.cycles();
        let t = Instant::now();
        for _ in 0..args.insns {
            cpu.step();
        }
        let secs = t.elapsed().as_secs_f64();
        cycles = cpu.cycles() - start;
        check(guest.name, &cpu);
        seen = digest(&cpu);
        insn_rate.push(args.insns as f64 / secs / 1e6);
        cycle_rate.push(cycles as f64 / secs / 1e6);
    }
    if args.step {
        row(
            guest.name,
            "step",
            spread(insn_rate),
            spread(cycle_rate),
            seen,
        );
    }

    // `run_budget`: the scheduler's door. The same number of cycles the
    // stepped run charged, in whole quanta, so the instruction count is the
    // stepped run's to within one quantum.
    let rounds = (cycles / args.quantum).max(1);
    let ran = rounds * args.quantum;
    let insns = args.insns as f64 * ran as f64 / cycles as f64;
    let mut insn_rate = Vec::new();
    let mut cycle_rate = Vec::new();
    for _ in 0..args.reps {
        let (cpu, _device) = core(guest, args);
        let t = Instant::now();
        for _ in 0..rounds {
            assert_eq!(cpu.run_budget(args.quantum), args.quantum);
        }
        let secs = t.elapsed().as_secs_f64();
        check(guest.name, &cpu);
        seen = digest(&cpu);
        insn_rate.push(insns / secs / 1e6);
        cycle_rate.push(ran as f64 / secs / 1e6);
    }
    row(
        guest.name,
        "run_budget",
        spread(insn_rate),
        spread(cycle_rate),
        seen,
    );
}

fn row(guest: &str, door: &str, insns: Spread, cycles: Spread, digest: u64) {
    println!(
        "{guest:<8} {door:<10} {:>9.2} [{:>7.2}..{:>7.2}] {:>9.2} [{:>7.2}..{:>7.2}] {:>6.2}  {digest:016x}",
        insns.med,
        insns.min,
        insns.max,
        cycles.med,
        cycles.min,
        cycles.max,
        cycles.med * 1e6 / LINE,
    );
}

/// The same core inside a whole board.
#[cfg(feature = "machine-stm32wb55")]
mod board {
    use std::collections::BTreeMap;
    use std::time::Instant;

    use rsemu::core::clock::GlobalTime;
    use rsemu::core::space::MemAttrs;
    use rsemu::core::value::Width;
    use rsemu::machine::{Machine, catalog};

    use super::{Args, LINE, spread};

    const FLASH: u32 = 0x0800_0000;
    const RCC: u64 = 0x5800_0000;
    const RCC_CR: u64 = RCC;
    const RCC_CFGR: u64 = RCC + 0x08;
    const RCC_PLLCFGR: u64 = RCC + 0x0c;
    const RCC_AHB2ENR: u64 = RCC + 0x4c;
    /// The handler's count of SysTick interrupts.
    const TICKS: u64 = 0x2000_0000;
    /// The main loop's count of its own iterations.
    const LOOPS: u64 = 0x2000_0008;

    /// Start SysTick at one interrupt per 64 000 cycles — a millisecond at
    /// 64 MHz, which is what every HAL programs — and point `r0` at SRAM1 and
    /// `r1` at GPIOA.
    const INIT: &[u16] = &[
        0xf24e, 0x0010, // movw r0, #0xe010
        0xf2ce, 0x0000, // movt r0, #0xe000
        0xf64f, 0x11ff, // movw r1, #63999
        0x6041, // str r1, [r0, #4]
        0x2107, // movs r1, #7
        0x6001, // str r1, [r0]
        0xf240, 0x0000, // movw r0, #0
        0xf2c2, 0x0000, // movt r0, #0x2000
        0xf240, 0x0100, // movw r1, #0
        0xf6c4, 0x0100, // movt r1, #0x4800
    ];

    /// `busy`: count in RAM and do arithmetic; no peripheral access at all.
    const BUSY: &[u16] = &[
        0x6882, // ldr r2, [r0, #8]
        0x3201, // adds r2, #1
        0x6082, // str r2, [r0, #8]
        0x4053, // eors r3, r2
        0x00dc, // lsls r4, r3, #3
        0x18a5, // adds r5, r4, r2
        0x4215, // tst r5, r2
        0xe7f7, // b .-14
    ];

    /// `poll`: the same loop with one of its eight instructions a read of
    /// `GPIOA_IDR`, so a device model answers once an iteration.
    const POLL: &[u16] = &[
        0x6882, // ldr r2, [r0, #8]
        0x3201, // adds r2, #1
        0x6082, // str r2, [r0, #8]
        0x4053, // eors r3, r2
        0x00dc, // lsls r4, r3, #3
        0x690d, // ldr r5, [r1, #0x10]
        0x4215, // tst r5, r2
        0xe7f7, // b .-14
    ];

    /// Where the `ram` row's code runs from: SRAM1, clear of the two counters
    /// and of the stack.
    const RAM_CODE: u32 = 0x2000_1000;

    /// An image linked at `base`: sixteen vectors, the start-up and `main`
    /// at `0x40`, the SysTick handler at `0x100` and a `B .` for everything
    /// else at `0x120`.
    fn image(main: &[u16], base: u32) -> Vec<u8> {
        let mut image = vec![0u8; 0x140];
        let mut word = |at: usize, v: u32| image[at..at + 4].copy_from_slice(&v.to_le_bytes());
        word(0, 0x2000_8000);
        word(4, base + 0x41);
        for n in 2..16 {
            word(n * 4, base + 0x121);
        }
        word(15 * 4, base + 0x101);
        let mut code = |at: usize, halves: &[u16]| {
            for (i, half) in halves.iter().enumerate() {
                image[at + 2 * i..at + 2 * i + 2].copy_from_slice(&half.to_le_bytes());
            }
        };
        let start: Vec<u16> = INIT.iter().chain(main).copied().collect();
        code(0x40, &start);
        code(0x100, super::TICK_HANDLER);
        code(0x120, &[0xe7fe]);
        image
    }

    fn rd(m: &Machine, addr: u64) -> u64 {
        m.space("mem")
            .expect("the memory space")
            .read(addr, Width::U32, MemAttrs::DEFAULT)
            .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
    }

    fn wr(m: &Machine, addr: u64, value: u64) {
        m.space("mem")
            .expect("the memory space")
            .write(addr, Width::U32, value, MemAttrs::DEFAULT)
            .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
    }

    fn ms(n: u64) -> GlobalTime {
        GlobalTime::from_nanos(n * 1_000_000)
    }

    /// The board running `main`, with SYSCLK moved from the reset 4 MHz MSI
    /// to the PLL at 64 MHz the way `SystemClock_Config` does: MSI ÷ 1 × 32
    /// ÷ 2 (`stm32wb55xx.h`'s `RCC_PLLCFGR_*` fields, as `dev::stm32::rcc`
    /// reads them), played from the host over the board's own bus.
    ///
    /// With `in_ram` the same code is linked at [`RAM_CODE`] and copied
    /// there, and the vector table in flash points at it: the core then
    /// fetches from a RAM store rather than through the flash interface.
    fn boot(main: &[u16], in_ram: bool) -> Machine {
        let entry = catalog::machine("stm32wb55").expect("this build ships the board");
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        let base = if in_ram { RAM_CODE } else { FLASH };
        let image = image(main, base);
        options.realize.media.insert("firmware", image.clone());
        let registry = catalog::registry().expect("a registry");
        let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("stm32wb55 does not realize: {e}"));
        if in_ram {
            for (i, word) in image.as_chunks::<4>().0.iter().enumerate() {
                let word = u32::from_le_bytes(*word);
                wr(&m, u64::from(RAM_CODE) + 4 * i as u64, u64::from(word));
            }
        }
        wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1);
        wr(&m, RCC_PLLCFGR, 1 | (32 << 8) | (1 << 28) | (1 << 29));
        wr(&m, RCC_CR, rd(&m, RCC_CR) | (1 << 24));
        m.run_for(ms(2)).expect("runs");
        wr(&m, RCC_CFGR, (rd(&m, RCC_CFGR) & !3) | 3);
        m.run_for(ms(2)).expect("runs");
        m
    }

    /// The core's clock: its tick count and its frequency in hertz.
    fn clock(m: &Machine) -> (u64, f64) {
        let domain = m
            .device("cpu")
            .and_then(|d| d.domain())
            .expect("the core has a clock");
        let ticks = m.clocks().ticks(domain).expect("a domain");
        let hz = m.clocks().domain_frequency(domain).expect("a domain");
        (ticks, hz.num() as f64 / hz.den() as f64)
    }

    pub(super) fn run(args: &Args) {
        println!(
            "stm32wb55, {} ms of virtual time per run through Machine::run_for",
            args.board_ms
        );
        println!(
            "{:<8} {:>9} {:>28} {:>6} {:>22}  ticks/loops",
            "firmware", "core MHz", "Mcycle/s", "x70M", "x real time"
        );
        // `busy-ram` is `busy` fetched from SRAM1 instead of flash. The
        // difference between the two rows is what the flash interface costs
        // an instruction fetch on this board.
        for (name, main, in_ram) in [
            ("busy", BUSY, false),
            ("poll", POLL, false),
            ("busy-ram", BUSY, true),
        ] {
            let mut rate = Vec::new();
            let mut real = Vec::new();
            let mut hz = 0.0;
            let mut counts = (0, 0);
            for _ in 0..args.reps {
                let mut m = boot(main, in_ram);
                let (before, _) = clock(&m);
                let t = Instant::now();
                m.run_for(ms(args.board_ms)).expect("runs");
                let secs = t.elapsed().as_secs_f64();
                let (after, f) = clock(&m);
                hz = f;
                counts = (rd(&m, TICKS), rd(&m, LOOPS));
                assert!(counts.1 > 0, "{name}: the main loop never ran");
                rate.push((after - before) as f64 / secs / 1e6);
                real.push(args.board_ms as f64 / 1e3 / secs);
            }
            let (rate, real) = (spread(rate), spread(real));
            println!(
                "{name:<8} {:>9.3} {:>9.2} [{:>7.2}..{:>7.2}] {:>6.2} {:>6.2} [{:>5.2}..{:>5.2}]  {}/{}",
                hz / 1e6,
                rate.med,
                rate.min,
                rate.max,
                rate.med * 1e6 / LINE,
                real.med,
                real.min,
                real.max,
                counts.0,
                counts.1,
            );
        }
        println!();
        rounds(args);
    }

    /// Where the board's rounds end, and how long they are: the budget the
    /// scheduler hands the core is the whole of what `run_budget` can
    /// amortise over.
    fn rounds(args: &Args) {
        let mut m = boot(POLL, false);
        let (before, _) = clock(&m);
        let from = m.now();
        let until = GlobalTime::from_raw(from.raw() + ms(args.board_ms).raw());
        let mut by_cause: BTreeMap<String, (u64, u64)> = BTreeMap::new();
        let mut count = 0u64;
        while m.now() < until {
            let report = m.run_quantum().expect("runs");
            let ticks: u64 = report.consumed.iter().map(|c| c.1).max().unwrap_or(0);
            let slot = by_cause.entry(report.ended.to_string()).or_default();
            slot.0 += 1;
            slot.1 += ticks;
            count += 1;
        }
        let (after, _) = clock(&m);
        let span = (m.now().raw() - from.raw()) as f64 / ms(1000).raw() as f64;
        println!(
            "rounds (poll): {count} in {:.3} virtual s = {:.0} per virtual second, \
             {:.0} core cycles a round on average",
            span,
            count as f64 / span,
            (after - before) as f64 / count as f64
        );
        for (cause, (n, ticks)) in by_cause {
            println!(
                "  ended by {cause:<10} {n:>8} rounds, {:>8.0} ticks of the busiest runnable each",
                ticks as f64 / n as f64
            );
        }
    }
}

struct Args {
    insns: u64,
    reps: usize,
    quantum: u64,
    guest: String,
    #[cfg_attr(not(feature = "machine-stm32wb55"), allow(dead_code))]
    board_ms: u64,
    engine: Engine,
    bus: Bus,
    /// Whether to time the `step` door; `--no-step` leaves `run_budget`.
    step: bool,
    /// `--mpu`: the bare-core guests run with the MPU on.
    mpu: bool,
}

impl Args {
    fn parse(mut argv: impl Iterator<Item = String>) -> Args {
        let mut args = Args {
            insns: 20_000_000,
            reps: 5,
            quantum: 64_000,
            guest: String::new(),
            board_ms: 1_000,
            engine: Engine::Interp,
            bus: Bus::Mem,
            step: true,
            mpu: false,
        };
        while let Some(arg) = argv.next() {
            let mut number = |what: &str| -> u64 {
                argv.next()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or_else(|| panic!("{what} takes a number"))
            };
            match arg.as_str() {
                "--insns" => args.insns = number("--insns"),
                "--reps" => args.reps = number("--reps").max(1) as usize,
                "--quantum" => args.quantum = number("--quantum").max(1),
                "--board-ms" => args.board_ms = number("--board-ms").max(1),
                "--guest" => args.guest = argv.next().expect("--guest takes a name"),
                "--engine" => {
                    args.engine = match argv.next().as_deref() {
                        Some("interp") => Engine::Interp,
                        #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
                        Some("jit") => Engine::Jit,
                        #[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
                        Some("jit-host") => Engine::JitHost,
                        other => panic!(
                            "--engine {other:?}: `interp`, or `jit`/`jit-host` in a build \
                             with `cpu-arm-v7m-lift` and `jit`"
                        ),
                    };
                }
                "--bus" => {
                    args.bus = match argv.next().as_deref() {
                        Some("mem") => Bus::Mem,
                        #[cfg(feature = "dev-stm32-firewall")]
                        Some("fw") => Bus::Fw,
                        other => panic!(
                            "--bus {other:?}: `mem`, or `fw` in a build with `dev-stm32-firewall`"
                        ),
                    };
                }
                // Time `run_budget` alone: what a translated engine is for,
                // and a profile of it the `step` door does not drown.
                "--no-step" => args.step = false,
                "--mpu" => args.mpu = true,
                // CI: prove every guest still runs, not how fast.
                "--smoke" => {
                    args.insns = 20_000;
                    args.reps = 1;
                    args.board_ms = 5;
                }
                // `cargo bench` passes this to every harness.
                "--bench" => {}
                other => panic!("unknown argument {other}"),
            }
        }
        args
    }
}
