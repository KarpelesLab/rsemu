//! How fast the 680x0 interpreter runs, in guest instructions and guest
//! cycles per wall second.
//!
//! `benches/m68k_mac_boot.rs` times a whole board on a ROM this repository
//! does not ship; this one times the **core alone** on guests written here, so
//! it runs anywhere and its numbers are the interpreter's own rather than a
//! board's. It follows `benches/v7m_dispatch.rs`: the interpreter through the
//! two doors a caller has — [`M68k::step`], one instruction a call, and
//! [`M68k::run_budget`], which is what a machine's scheduler calls.
//!
//! # The line this is measured against
//!
//! A 68000 in an A500 is clocked at 7.09 MHz and a compact Macintosh's at
//! 7.83 MHz, and the core charges four clocks per bus access, so "real time"
//! is about **7.8 million guest cycles a wall second**. The 68020 boards run
//! at 14 MHz and the 68030 and 68040 ones at 25 MHz; the last column is cycles
//! per second over the 7.8 M line, so a 25 MHz board needs 3.2 there.
//!
//! # The guests
//!
//! Written here rather than fetched (CLAUDE.md, "Testing"), from the encodings
//! in the *M68000 Family Programmer's Reference Manual* §4 and §8 and, for the
//! floating-point one, the *MC68881/MC68882 User's Manual* §4. `--list` prints
//! each through the core's own disassembler, which is how they were checked.
//!
//! * **`alu`** — six register-to-register instructions and a backward `BRA`:
//!   the prefetch queue, decode and flag arithmetic and nothing else.
//! * **`mem`** — loads, stores and a read-modify-write of all three widths
//!   through four addressing modes, so the data path through the address space
//!   is most of every iteration.
//! * **`call`** — `JSR`, `BSR`, `RTS`, `LINK`, `UNLK`, both directions of
//!   `MOVEM` and two conditional branches: every way the queue is refilled.
//! * **`mmio`** — a load from and a store to a device register, a test and a
//!   branch: the polling loop.
//! * **`irq`** — the `alu` loop under a level-4 autovectored interrupt raised
//!   at the start of every quantum, whose handler counts in RAM, tells the
//!   device to drop the level and returns: exception entry, `RTE`, and the
//!   interrupt sample with something in it.
//! * **`ea020`** — an MC68020 walking the addressing modes a 68000 does not
//!   have: a scaled index, the full-format extension word with a base
//!   displacement, and memory indirection.
//! * **`fpu`** — an MC68020 with an MC68881: three arithmetic operations, two
//!   register moves, a double-precision load and a single-precision store.
//!
//! # The fingerprint, and what is asserted
//!
//! Every `run_budget` run is checked against a **stepped** run of the same
//! guest brought to the same instruction boundary: the stepped core raises the
//! interrupt at the same quantum edges and steps until its cycle count reaches
//! each one, which is the instruction `run_budget` stops at. The two must then
//! agree on a fingerprint of every register, the prefetch queue, the cycle
//! count, the scheduler debt, every byte of RAM and what the device saw — and
//! the bench panics if they do not. The fingerprint is printed, so it is also
//! the same before and after any change that claims to be an optimisation
//! rather than a change of behaviour.
//!
//! ```text
//! cargo bench --bench m68k_dispatch
//! cargo bench --bench m68k_dispatch -- --insns 5000000 --reps 7 --quantum 2000
//! cargo bench --bench m68k_dispatch -- --guest mem --door budget
//! cargo bench --bench m68k_dispatch -- --list
//! cargo bench --bench m68k_dispatch -- --smoke
//! ```

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, OnceLock, Weak};
use std::time::Instant;

use rsemu::core::space::{AddressSpace, MemAttrs, MemOps, MemResult, RamStore, Region};
use rsemu::core::value::Endian;
use rsemu::cpu::m68k::{Config, Coprocessor, M68k};

/// The real-time line: guest cycles per wall second on a 7.83 MHz 68000.
const LINE: f64 = 7.8e6;

/// How much RAM sits at zero: vectors, code, data and both stacks.
const RAM_LEN: u32 = 0x1_0000;
/// Where every vector but the interrupt's points: a `BRA` to itself.
const PARK: u32 = 0x3f0;
/// Where the guest goes.
const ENTRY: u32 = 0x400;
/// Where the interrupt handler goes.
const HANDLER: u32 = 0x500;
/// The data the guests work on.
const DATA: u32 = 0x8000;
/// The initial supervisor stack pointer.
const STACK: u32 = 0x7000;
/// The device: a status byte at 0, an acknowledge byte at 1, a sink at 2.
const DEVICE: u32 = 0x10_0000;
/// The level the `irq` guest's interrupt arrives at, and its autovector.
const LEVEL: u8 = 4;

/// A three-register device: reads answer zero, writes are counted, and a
/// write to the acknowledge register takes the interrupt level away.
///
/// The level is dropped from inside the access the core itself issued, which
/// is what a real interrupt controller's acknowledge does and is the reason
/// the core's pins are atomics rather than state under its lock.
#[derive(Debug, Default)]
struct Status {
    writes: AtomicU64,
    cpu: OnceLock<Weak<M68k>>,
}

impl MemOps for Status {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        self.writes.fetch_add(1, Ordering::Relaxed);
        if offset == 1
            && let Some(cpu) = self.cpu.get().and_then(Weak::upgrade)
        {
            cpu.set_ipl(0);
        }
        Ok(())
    }
}

/// One guest program and how to set the core up for it.
struct Guest {
    name: &'static str,
    cfg: Config,
    code: &'static [u16],
    /// Whether the harness raises [`LEVEL`] at the start of every quantum.
    interrupts: bool,
    /// Called once the reset sequence has run and the PC is at [`ENTRY`].
    setup: fn(&M68k),
}

/// `alu`.
const ALU: &[u16] = &[
    0xd081, // 00: ADD.L   D1,D0
    0xb142, // 02: EOR.W   D0,D2
    0xe79b, // 04: ROL.L   #3,D3
    0x9883, // 06: SUB.L   D3,D4
    0x5285, // 08: ADDQ.L  #1,D5
    0x4a45, // 0a: TST.W   D5
    0x60f2, // 0c: BRA.S   00
];

/// `mem`: `A0` and `A1` point into [`DATA`], `D3` indexes it.
const MEM: &[u16] = &[
    0x2010, // 00: MOVE.L  (A0),D0
    0x5280, // 02: ADDQ.L  #1,D0
    0x2280, // 04: MOVE.L  D0,(A1)
    0x1228, 0x0004, // 06: MOVE.B  4(A0),D1
    0x3341, 0x0008, // 0a: MOVE.W  D1,8(A1)
    0xd470, 0x3000, // 0e: ADD.W   (A0,D3.W),D2
    0x5268, 0x0010, // 12: ADDQ.W  #1,16(A0)
    0x60e8, // 16: BRA.S   00
];

/// `call`: `D2` is the count the caller wraps at.
const CALL: &[u16] = &[
    0x4eb9, 0x0000, 0x0420, // 00: JSR     $420.L
    0x5281, // 06: ADDQ.L  #1,D1
    0xb282, // 08: CMP.L   D2,D1
    0x6602, // 0a: BNE.S   0e
    0x7200, // 0c: MOVEQ   #0,D1
    0x60f0, // 0e: BRA.S   00
    0x4e71, 0x4e71, 0x4e71, 0x4e71, // 10: NOP ×8, padding up to $420
    0x4e71, 0x4e71, 0x4e71, 0x4e71, //
    0x48e7, 0x3000, // 20: MOVEM.L D2-D3,-(A7)
    0x5680, // 24: ADDQ.L  #3,D0
    0x6100, 0x000a, // 26: BSR.W   32
    0x4cdf, 0x000c, // 2a: MOVEM.L (A7)+,D2-D3
    0x4e75, // 2e: RTS
    0x4e71, // 30: NOP
    0x4e56, 0xfff8, // 32: LINK    A6,#-8
    0x4e5e, // 36: UNLK    A6
    0x4e75, // 38: RTS
];

/// `mmio`.
const MMIO: &[u16] = &[
    0x1039, 0x0010, 0x0000, // 00: MOVE.B  $100000.L,D0
    0x13c0, 0x0010, 0x0002, // 06: MOVE.B  D0,$100002.L
    0x0800, 0x0000, // 0c: BTST    #0,D0
    0x67ee, // 10: BEQ.S   00
    0x60ec, // 12: BRA.S   00
];

/// The interrupt handler: count in the first long of [`DATA`], acknowledge.
const IRQ_HANDLER: &[u16] = &[
    0x52b9, 0x0000, 0x8000, // ADDQ.L  #1,$8000.L
    0x13fc, 0x0001, 0x0010, 0x0001, // MOVE.B  #1,$100001.L
    0x4e73, // RTE
];

/// `ea020`: `A0` points into [`DATA`], `D1` indexes it, and the long at
/// `$20(A0)` is a pointer back into it.
const EA020: &[u16] = &[
    0x2030, 0x1c00, // 00: MOVE.L  (A0,D1.L*4),D0
    0xd0b0, 0x0160, 0x0010, // 04: ADD.L   ($10,A0),D0        full format
    0x2430, 0x0161, 0x0020, // 0a: MOVE.L  ([$20,A0]),D2      memory indirect
    0x2180, 0x1208, // 10: MOVE.L  D0,8(A0,D1.W*2)
    0x49c0, // 14: EXTB.L  D0
    0x60e8, // 16: BRA.S   00
];

/// `fpu`: `A0` points into [`DATA`], which holds a double.
const FPU: &[u16] = &[
    0xf200, 0x0422, // 00: FADD.X  FP1,FP0
    0xf200, 0x0100, // 04: FMOVE.X FP0,FP2
    0xf200, 0x0523, // 08: FMUL.X  FP1,FP2
    0xf200, 0x0980, // 0c: FMOVE.X FP2,FP3
    0xf200, 0x01a8, // 10: FSUB.X  FP0,FP3
    0xf210, 0x5600, // 14: FMOVE.D (A0),FP4
    0xf228, 0x6580, 0x0010, // 18: FMOVE.S FP3,16(A0)
    0x60e0, // 1e: BRA.S   00
];

fn guests() -> Vec<Guest> {
    fn alu_regs(cpu: &M68k) {
        let mut regs = cpu.regs();
        regs.d[1] = 0x9e37_79b9;
        regs.d[3] = 0x1234_5679;
        cpu.set_regs(regs);
    }
    vec![
        Guest {
            name: "alu",
            cfg: Config::MC68000,
            code: ALU,
            interrupts: false,
            setup: alu_regs,
        },
        Guest {
            name: "mem",
            cfg: Config::MC68000,
            code: MEM,
            interrupts: false,
            setup: |cpu| {
                let mut regs = cpu.regs();
                regs.a[0] = DATA;
                regs.a[1] = DATA + 0x100;
                regs.d[3] = 12;
                cpu.set_regs(regs);
            },
        },
        Guest {
            name: "call",
            cfg: Config::MC68000,
            code: CALL,
            interrupts: false,
            setup: |cpu| {
                let mut regs = cpu.regs();
                regs.d[2] = 3;
                cpu.set_regs(regs);
            },
        },
        Guest {
            name: "mmio",
            cfg: Config::MC68000,
            code: MMIO,
            interrupts: false,
            setup: |_| {},
        },
        Guest {
            name: "irq",
            cfg: Config::MC68000,
            code: ALU,
            interrupts: true,
            setup: |cpu| {
                alu_regs(cpu);
                // Supervisor state with the mask at zero, so level 4 is taken.
                let mut regs = cpu.regs();
                regs.sr = 0x2000;
                cpu.set_regs(regs);
            },
        },
        Guest {
            name: "ea020",
            cfg: Config::MC68020,
            code: EA020,
            interrupts: false,
            setup: |cpu| {
                let mut regs = cpu.regs();
                regs.a[0] = DATA;
                regs.d[1] = 3;
                cpu.set_regs(regs);
            },
        },
        Guest {
            name: "fpu",
            cfg: Config::MC68020.with_fpu(Coprocessor::M68881),
            code: FPU,
            interrupts: false,
            setup: |cpu| {
                let mut regs = cpu.regs();
                regs.a[0] = DATA;
                cpu.set_regs(regs);
            },
        },
    ]
}

/// A core with a guest loaded and everything a fingerprint covers.
struct Rig {
    cpu: Arc<M68k>,
    ram: Arc<RamStore>,
    device: Arc<Status>,
}

/// A core with the guest loaded, the reset sequence consumed and the PC at
/// [`ENTRY`].
fn rig(guest: &Guest) -> Rig {
    let ram = Arc::new(RamStore::new(u64::from(RAM_LEN)));
    let long = |at: u32, value: u32| {
        ram.write_at(u64::from(at), &value.to_be_bytes())
            .expect("in RAM");
    };
    let words = |at: u32, code: &[u16]| {
        for (i, word) in code.iter().enumerate() {
            ram.write_at(u64::from(at) + 2 * i as u64, &word.to_be_bytes())
                .expect("in RAM");
        }
    };
    long(0, STACK);
    long(4, ENTRY);
    // Every exception but the interrupt parks, where the check after the run
    // finds it: a mis-assembled guest must fail rather than be timed.
    for vector in 2..256u32 {
        long(vector * 4, PARK);
    }
    long((24 + u32::from(LEVEL)) * 4, HANDLER);
    words(PARK, &[0x60fe]);
    words(ENTRY, guest.code);
    words(HANDLER, IRQ_HANDLER);
    // Something to load: a pattern, the pointer `ea020` follows, and the
    // double `fpu` reads.
    for i in 0..0x80u32 {
        long(DATA + 4 * i, 0x0101_0101u32.wrapping_mul(i + 1));
    }
    long(DATA + 0x20, DATA + 0x40);
    ram.write_at(u64::from(DATA), &1.25f64.to_be_bytes())
        .expect("in RAM");

    let device = Arc::new(Status::default());
    let bits = if guest.cfg.model.address_mask() == 0x00ff_ffff {
        24
    } else {
        32
    };
    let space = AddressSpace::new("cpu", bits).with_endian(Endian::Big);
    let mut topology = space.topology();
    topology
        .map(
            Region::ram("ram", Arc::clone(&ram)).with_endian(Endian::Big),
            0,
        )
        .expect("maps");
    topology
        .map(
            Region::io("device", 0x100, Arc::clone(&device) as Arc<dyn MemOps>),
            u64::from(DEVICE),
        )
        .expect("maps");
    drop(topology);

    let cpu = Arc::new(M68k::new(guest.cfg));
    cpu.attach_space(Arc::new(space));
    device
        .cpu
        .set(Arc::downgrade(&cpu))
        .expect("set exactly once");
    // The reset sequence: vectors 0 and 1, and both prefetch words.
    cpu.step();
    (guest.setup)(&cpu);
    if guest.cfg.fpu != Coprocessor::None {
        // After `setup`, which writes the whole register file back.
        let mut regs = cpu.regs();
        regs.fp[0] = rsemu::float::x87::F80::new(0x3fff, 0x8000_0000_0000_0000);
        regs.fp[1] = rsemu::float::x87::F80::new(0x3fff, 0xc000_0000_0000_0000);
        cpu.set_regs(regs);
    }
    Rig { cpu, ram, device }
}

/// FNV-1a over everything a run can leave behind: the register file (the
/// prefetch queue and the floating-point registers are in it), the cycle
/// count, the scheduler debt, every byte of RAM, and the device's writes.
///
/// `debt` is passed in because the two doors keep it in different places:
/// `run_budget` in the core, and a stepped run in how far past the last
/// quantum's edge its final instruction ended.
fn fingerprint(rig: &Rig, debt: u64) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut eat = |bytes: &[u8]| {
        for b in bytes {
            h = (h ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    // `Regs` is plain data with a derived `Debug`, which names every field.
    eat(format!("{:?}", rig.cpu.regs()).as_bytes());
    eat(&rig.cpu.cycles().to_le_bytes());
    eat(&debt.to_le_bytes());
    eat(&[rig.cpu.ipl()]);
    let mut ram = vec![0u8; RAM_LEN as usize];
    rig.ram.read_at(0, &mut ram).expect("in RAM");
    eat(&ram);
    eat(&rig.device.writes.load(Ordering::Relaxed).to_le_bytes());
    h
}

/// The guest ended the run still running its own code: no refused access, no
/// double fault, and not parked on an exception it was not meant to take.
fn check(guest: &Guest, rig: &Rig) {
    let name = guest.name;
    assert_eq!(rig.cpu.bus_faults().0, 0, "{name}: an access was refused");
    assert!(!rig.cpu.is_halted(), "{name}: the core halted");
    let pc = rig.cpu.regs().pc;
    let code = ENTRY..ENTRY + 2 * guest.code.len() as u32;
    let handler = HANDLER..HANDLER + 2 * IRQ_HANDLER.len() as u32;
    assert!(
        code.contains(&pc) || (guest.interrupts && handler.contains(&pc)),
        "{name}: the guest left its code for {pc:#x} — an exception it did not expect"
    );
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
    if args.list {
        for guest in guests().iter().filter(|g| g.name.contains(&args.guest)) {
            list(guest);
        }
        return;
    }
    println!(
        "rsemu m68k dispatch benchmark — {} guest instructions per run, {} runs per cell, \
         quantum {} cycles; M = 10^6 per wall second, [min..max] beside each median\n",
        args.insns, args.reps, args.quantum
    );
    println!(
        "{:<8} {:<10} {:>28} {:>28} {:>6}  fingerprint",
        "guest", "door", "Minsn/s", "Mcycle/s", "x7.8M"
    );
    for guest in guests().iter().filter(|g| g.name.contains(&args.guest)) {
        bare(guest, &args);
    }
}

/// The guest as the core's own disassembler reads it.
fn list(guest: &Guest) {
    let rig = rig(guest);
    println!("{}:", guest.name);
    let mut pc = ENTRY;
    let end = ENTRY + 2 * guest.code.len() as u32;
    while pc < end {
        let Some(insn) = rig.cpu.disassemble(pc, 1).into_iter().next() else {
            break;
        };
        println!("  {pc:06x}: {insn}");
        pc += u32::from(insn.len.max(2));
    }
    if guest.interrupts {
        println!("  handler:");
        let mut pc = HANDLER;
        while pc < HANDLER + 2 * IRQ_HANDLER.len() as u32 {
            let Some(insn) = rig.cpu.disassemble(pc, 1).into_iter().next() else {
                break;
            };
            println!("  {pc:06x}: {insn}");
            pc += u32::from(insn.len.max(2));
        }
    }
}

/// Step `rig` to the first instruction boundary at or past `end` cycles.
///
/// That boundary is where `run_budget` stops too: it executes whole
/// instructions until its allowance is used and carries the overrun as debt.
fn step_to(rig: &Rig, end: u64) -> u64 {
    let mut steps = 0;
    while rig.cpu.cycles() < end {
        assert_ne!(rig.cpu.step(), 0, "the core stopped");
        steps += 1;
    }
    steps
}

/// Both doors of a bare core running `guest`.
fn bare(guest: &Guest, args: &Args) {
    // How many quanta the run is, from a stepped run of the instruction
    // count asked for: the two doors then cover the same guest time.
    let rounds = {
        let rig = rig(guest);
        let start = rig.cpu.cycles();
        if guest.interrupts {
            rig.cpu.set_ipl(LEVEL);
        }
        for _ in 0..args.insns {
            rig.cpu.step();
        }
        ((rig.cpu.cycles() - start) / args.quantum).max(1)
    };
    let ran = rounds * args.quantum;

    // `step`: one instruction a call, to each quantum's edge in turn — the
    // reference the other door is checked against.
    let mut insn_rate = Vec::new();
    let mut cycle_rate = Vec::new();
    let mut insns = 0u64;
    let mut reference = 0u64;
    // The reference is needed whichever door is being timed.
    let reps = if args.door == "budget" { 1 } else { args.reps };
    for _ in 0..reps {
        let rig = rig(guest);
        let start = rig.cpu.cycles();
        insns = 0;
        let t = Instant::now();
        for round in 1..=rounds {
            if guest.interrupts {
                rig.cpu.set_ipl(LEVEL);
            }
            insns += step_to(&rig, start + round * args.quantum);
        }
        let secs = t.elapsed().as_secs_f64();
        check(guest, &rig);
        reference = fingerprint(&rig, rig.cpu.cycles() - (start + ran));
        insn_rate.push(insns as f64 / secs / 1e6);
        cycle_rate.push(ran as f64 / secs / 1e6);
    }
    if args.door != "budget" {
        row(
            guest.name,
            "step",
            spread(insn_rate),
            spread(cycle_rate),
            reference,
        );
    }
    if args.door == "step" {
        return;
    }

    // `run_budget`: the scheduler's door, over the same quanta.
    let mut insn_rate = Vec::new();
    let mut cycle_rate = Vec::new();
    let mut seen = 0;
    for _ in 0..args.reps {
        let rig = rig(guest);
        let t = Instant::now();
        for _ in 0..rounds {
            if guest.interrupts {
                rig.cpu.set_ipl(LEVEL);
            }
            assert_eq!(rig.cpu.run_budget(args.quantum), args.quantum);
        }
        let secs = t.elapsed().as_secs_f64();
        check(guest, &rig);
        seen = fingerprint(&rig, rig.cpu.cycle_debt());
        assert_eq!(
            seen, reference,
            "{}: run_budget left a different machine from the stepped run",
            guest.name
        );
        insn_rate.push(insns as f64 / secs / 1e6);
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

fn row(guest: &str, door: &str, insns: Spread, cycles: Spread, fingerprint: u64) {
    println!(
        "{guest:<8} {door:<10} {:>9.2} [{:>7.2}..{:>7.2}] {:>9.2} [{:>7.2}..{:>7.2}] {:>6.2}  {fingerprint:016x}",
        insns.med,
        insns.min,
        insns.max,
        cycles.med,
        cycles.min,
        cycles.max,
        cycles.med * 1e6 / LINE,
    );
}

/// What the command line can change.
struct Args {
    /// Guest instructions per run.
    insns: u64,
    /// Runs per cell; the median is reported.
    reps: usize,
    /// The budget each `run_budget` call is handed, in guest cycles.
    quantum: u64,
    /// Only the guests whose name contains this.
    guest: String,
    /// `step`, `budget`, or empty for both. A `budget` run still makes one
    /// stepped run, untimed in the table, for the fingerprint to be checked
    /// against.
    door: String,
    /// Print the guests through the disassembler and time nothing.
    list: bool,
}

impl Args {
    fn parse(args: impl Iterator<Item = String>) -> Args {
        let mut out = Args {
            insns: 2_000_000,
            reps: 5,
            quantum: 1_000,
            guest: String::new(),
            door: String::new(),
            list: false,
        };
        let mut it = args.peekable();
        while let Some(arg) = it.next() {
            let mut value = |what: &str| {
                it.next()
                    .unwrap_or_else(|| panic!("m68k_dispatch: {what} needs a value"))
            };
            match arg.as_str() {
                "--insns" => out.insns = value("--insns").parse().expect("a number"),
                "--reps" => out.reps = value("--reps").parse().expect("a number"),
                "--quantum" => out.quantum = value("--quantum").parse().expect("a number"),
                "--guest" => out.guest = value("--guest"),
                "--door" => out.door = value("--door"),
                "--list" => out.list = true,
                // Enough to prove every guest runs and both doors agree.
                "--smoke" => {
                    out.insns = 20_000;
                    out.reps = 1;
                }
                // libtest passes these through `cargo bench`; `harness =
                // false` means they are not ours to interpret.
                "--bench" | "--test" => {}
                other => panic!("m68k_dispatch: unknown argument `{other}`"),
            }
        }
        assert!(out.quantum > 0, "m68k_dispatch: --quantum must not be zero");
        assert!(out.reps > 0, "m68k_dispatch: --reps must not be zero");
        assert!(
            matches!(out.door.as_str(), "" | "step" | "budget"),
            "m68k_dispatch: --door is `step` or `budget`"
        );
        out
    }
}
