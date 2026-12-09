# rsemu Roadmap — a pure-Rust emulator, built from the bottom up

`rsemu` is an **emulator** — the thing you point at a ROM or a disk image and
run. It is *built* on a generic framework, and that framework is what gets
written first, because bottom-up is the order that produces an emulator worth
having: address spaces, clock domains, wires, devices, buses and a translation
IR; then CPU cores, PCI, USB, storage and NICs on top of them; then machines
described by a config file rather than compiled in.

The framework is the means. The end is a binary that emulates a NES, a Game Boy,
a RISC-V board and a PC — and that a stranger can point at a machine file
describing four heterogeneous CPUs sharing one RAM region across three bus
fabrics without patching rsemu to allow it.

Starting low costs time before the first ROM boots. It buys the thing every
emulator that started at the top eventually wishes it had: **one** memory model,
**one** clock, **one** snapshot format, **one** debugger, shared by every
machine that will ever be added.

This roadmap defines the architecture, the phase order, and the acceptance gate
for each phase. It is written to be executed top-to-bottom; every phase ships
something a person can actually run (§2).

> **Status (2026-09-11).** Phases 0-4 are done, phase 5 has landed its IR *and*
> a host JIT backend, phase 5b has its gate, phase 6a is met and 6b is close,
> and phase 7 has a working KVM backend. ~444k lines of Rust across 418 files,
> **5,335 tests** green under `--all-features`, one crate in `cargo tree`, and
> `unsafe` in **six of the seven** sanctioned sites: `core::sync`'s `single`
> backend, the C and wasm ABIs, the raw-syscall KVM backend, the JIT's code
> buffer, the host signal disposition, and the RAM host-pointer fast path
> (`core::space::store`'s `wide`: an aligned group of byte cells seen as one
> wider atomic). Per-CPU execution state has still not needed its own.
>
> **Ten CPU cores.** Where a public corpus exists the number is measured, not
> asserted: MOS 6502 **2,560,000/2,560,000** with full bus traces, W65C02S
> **2,530,025/2,540,000**, Z80 **1,604,000/1,604,000** plus `zexall` 67/67,
> RISC-V RV64GC **409/409**, 8086/8088 **2,974,160/3,007,000** (the gap is one
> microcode residue in the undefined flags after `IMUL`/`DIV`), MIPS R3000A
> **55,000/55,000**, and the 68000 across all 124 instruction files.
> Where one does not, the substitute is named rather than glossed: ARMv5TE has
> no public v5 corpus and leans on the ARM7TDMI v4T subset (§12); **ARMv7E-M**
> is differentially tested against our own ARMv5TE across all 65,536 halfwords,
> 83,597 identical and 13,683 divergences *asserted* rather than skipped; SM83
> passes blargg's `cpu_instrs` and `instr_timing` **12/12** on the assembled
> machine and Gekkio's acceptance suite **59/66**, with the other seven
> ledgered and argued (three of them need a boot ROM we cannot ship). **A64**
> has no corpus to download at all, so the suite is nine guests rsemu *builds*
> for `aarch64-unknown-none`, four of them taking their expectations from
> `rustc`'s own const-evaluator rather than from us: **9/9**, empty ledger,
> 393,763 charged bus accesses.
>
> The x86 core now also covers the **80386 and 80486** — protected mode, the
> descriptor tables and their hidden caches, privilege levels, gates, task
> switching, two-level paging and the full exception model — selected by a
> construction property rather than a build flag. There is no hardware corpus
> for a 386, so the 8088's is replayed on one at **2,650,981/3,007,000**, with
> every disagreement traced to a documented difference between the parts and an
> opcode failing outside that list failing the test. A real PC firmware image
> resets from `0xfffffff0`, enters protected mode and runs a hundred million
> 32-bit instructions with no unexpected exception, stopping only where it waits
> on a timer no machine has supplied yet.
>
> **Forty-six machine files**: thirty consoles, computers and
> microcontrollers, and sixteen synthetic boards. `nes-ntsc` and
> `nes-pal` pass **AccuracyCoin 141/141** — the whole-machine gate, run
> headlessly, with an empty known-failures ledger. Also `gameboy`; `apple1` and `beneater-6502`,
> interactive over a terminal. **Seventeen boards now run software this project
> did not write, on four architectures**, counting a board and its `-smp` twin
> as the one board they are: ten 680x0 — eight Amigas on Kickstart and
> Workbench, and the two compact Macintoshes on Apple's own ROM — five x86
> (`pc-at`, `q35`, `pc64`, `q35-linux`, `q35-uefi`), plus `riscv-virt` and
> `arm64-virt`. `docs/boards.md` has the breakdown and
> `docs/README.md` the comparison table. Each has a page under
> `docs/platforms/` that is a ledger of what is still in the way rather than a
> success report. None of those boots is in CI: each needs a kernel or a
> firmware image §1 forbids shipping, so each is behind an environment variable,
> with a hermetic test beside it that drives the same hardware with a guest this
> repository builds.
>
> `riscv-virt` was the first and is still the furthest: **OpenSBI 1.6
> completely**, on a device tree generated
> from the realized machine rather than shipped, then **Linux 6.12 all the way
> to a shell prompt that echoes what is typed at it** — every initcall, the
> driver model, the console handover off the SBI earlycon onto our own 16550A,
> and then busybox on an initramfs the fetch script builds, in two and a half
> minutes of host time under the interpreter. With the kernel's own
> `virtio_mmio` and `virtio_blk` loaded it also claims the board's virtio disk
> and reads and writes it. And **EDK2 all the way to a UEFI shell prompt**, out
> of two CFI NOR flash banks the board maps and the generated tree describes. The variable store is real flash, so a variable written in one run
> is there in the next. Where each stops is written down, not rounded up.
>
> **`arm64-virt`** is the AArch64 board — GICv2, PL011, PSCI, a generated DTB —
> and Debian's own arm64 kernel **boots to a busybox shell** on it, with
> `poweroff -f` typed at that shell reaching `PSCI_SYSTEM_OFF` through an `SMC`
> and stopping the machine, and an ext4 root off the board's virtio disk.
> `arm64-virt-smp` is the same board with **two** cores and the same kernel says
> `smp: Brought up 1 node, 2 CPUs` on it: the GIC's banked registers now answer
> per `MemAttrs::requester` — resolved from the machine file's `processors =
> [cpu0, cpu1]` through `BindCtx::peer`, the seam the local APIC's architectural
> page uses — and the second core is started by PSCI **`CPU_ON`**, through a
> `HostKind::rendezvous` roster of siblings and four atomics on the target's own
> `Lines` — so it can also be switched off again, which a spin table has no
> mechanism for. The boot ROM's release table is still generated and
> `secondary = "spin-table"` still selects it; `docs/platforms/arm64-virt.md`
> has both.
>
> **`riscv-virt-smp`** is the third multiprocessor board that runs a real
> kernel, and it needed the least: RISC-V gives every hart its own *address* for
> `msip`, `mtimecmp` and its PLIC context, so the CLINT and the PLIC were
> already per-hart and an IPI is a store to a sibling's `msip` word rather than
> a mechanism. The second hart starts through **SBI HSM**, the same kernel
> prints `smp: Brought up 1 node, 2 CPUs`, and userspace then runs on both —
> `nproc` says 2, `/proc/interrupts` has a column per hart with IPIs going both
> ways, `/proc/stat` gives hart 1 more system time than hart 0. Read it with the
> atomics paragraph further down.
>
> **The x86 side reached 6b's shape.** `pc64` and `q35-linux` enter a stock
> `bzImage` directly and reach a shell; `q35-linux` does it **on the board's own
> default command line**, and busybox reads bytes off an **NVMe** namespace
> through the kernel's own driver, a `_CRS`-assigned BAR and a level-triggered
> interrupt through the I/O APIC. `q35` runs a third-party PC firmware to a boot
> prompt over ECAM with generated ACPI tables. `q35-uefi` puts a real OVMF in two
> NOR banks below 4 GiB and reaches an interactive **`UEFI Interactive Shell
> v2.2`** that executes what is typed at it, on the 16550 at `0x3f8` — the
> board's only console, since it has no video and no `0x402` debug port — with
> **variables that survive a reboot**: 5,799 programmed bytes in the store where
> the shipped image had 127. `MOV RAX, CR8`, an unaligned long-mode `FXSAVE`
> frame and `RDMSR(IA32_PLATFORM_ID)` were the three x86-core defects in the
> way, and all three are fixed. It now has an **NVMe controller** as well, so
> `FS0:` maps a FAT volume on it, `startup.nsh` is read off that volume and
> executed, and a stock Gentoo 6.6.67 `bzImage` entered through its **EFI stub**
> comes up on COM1 and answers `uname -srm` — **an operating system booted
> through UEFI**, with the firmware rather than a loader placing the kernel. And
> a **`q35.fwcfg`** hands OVMF the ACPI set `src/dev/q35/acpi.rs` generates from
> the realized machine, packaged as the offset-relative blob and 128-byte loader
> script `QemuFwCfgAcpi.c` expects: eight tables installed, so the kernel prints
> `ACPI: Using ACPI (MADT) for SMP configuration information` and `APIC: Switch
> to symmetric I/O mode setup` where it used to fall back to virtual wire mode.
>
> `pc-at` is in the catalog and **installs FreeDOS 1.3 onto a hard disk and
> boots off it, on firmware this repository assembles from source** — past
> phase 6a's gate, which was the boot. It sizes 16 MiB of RAM, shadows itself
> out of ROM into RAM through an 82441FX host bridge's PAM registers,
> enumerates PCI, maps a video card's option ROM off an expansion-ROM BAR and
> runs it, sets an 80×25 text mode, reads a diskette through the µPD765 and the
> 8237, and jumps to `0000:7c00` — where FreeDOS's own boot sector loads a
> compressed kernel a sector at a time, decompresses it, runs `FDCONFIG.SYS`
> and `COMMAND.COM`, and reaches a live prompt with `INT 21h` and `INT 2Fh` now
> DOS's. From there the Floppy Edition's installer is driven through the VNC
> input seam, with its five diskettes swapped under the running guest, and what
> it writes boots on its own to `C:\>`.
>
> Two firmwares reach that board and the distinction matters. A **user-supplied
> image** — SeaBIOS, say — still works and is what `RSEMU_BIOS` binds; running a
> copyleft firmware as a guest is ordinary use (§1). But the shipping path is
> **`src/fw/pcbios`, ours, MIT, written in Rust and emitted by a 16-bit x86
> assembler in `src/fw/asm16.rs`** — no external assembler, no C toolchain, no
> vendored blob, and a byte-identical image across builds. That is what §6a
> demanded so that 6c could not "quietly become ship a GPL blob", and it is why
> `cargo test` boots the board with no environment variable set and nothing
> downloaded.
>
> Where it stops is written down rather than rounded up: the installer cannot be
> driven past its first keystroke, because `pc.kbc` delivers one and then goes
> silent. `docs/platforms/pc-at.md` carries that and the rest of the ledger.
>
> That 141 is itself a finding. The conformance table described an *older* ROM
> release: it listed three tests the pinned ROM never writes and omitted
> nineteen it does run, so the long-quoted "81/125" was measuring the wrong
> denominator. Regenerated from the ROM's own menu, the honest progression is
> **85/141 → 130/141 → 141/141**.
>
> The synthetic boards are minimum machines that exist so a subsystem has
> somewhere real to run: each is the smallest thing that exercises what it is
> named for — `spi-panel` and `spi-flash` for the two SPI paths, `arm926` and
> `a64-mini` for the two ARM MMUs, `z80-mini` for the Z80's separate I/O space,
> `m68k-mini` for a big-endian map, `mips-mini` for a board that maps *physical*
> addresses, `pc-apic` for the SMP interrupt path, and `ne2k-mini`, `nvme-mini`,
> `ahci-mini`, `usb-mini`, `xhci-mini`, `xhci-pci-mini` and `hub-mini` for one
> controller each.
>
> Beyond the DSL front-to-back, the framework grew a **gdb stub**, a **scanout
> seam** with a browser build at <https://karpeleslab.github.io/rsemu/> that now
> carries seven machines — four of them booting on an image the module itself
> holds, including a PC/AT posting on rsemu's own BIOS that a visitor can type at
> and boot a diskette on — and a
> **typed export seam** (§4.4) so one device can hand another a handle — the
> thing that had blocked the CLINT, and the reason Linux now gets a working
> `time` CSR. Three mechanisms for that job appeared independently within a day
> of each other and have been merged into one: `Device::export` carries a
> shared counter, a cycle arbiter, or an opaque pair-private handle, over a
> single id space. A fourth is a design review, not a commit.
>
> Ordering deviated from the plan deliberately, and it was the right call.
> ARM was pulled forward for a downstream crate; Z80, x86, RISC-V, m68k and SM83
> were built in parallel once the 6502 proved the shape. What did *not* deviate:
> every core ships its suite, and the framework was finished before the
> emulation started. The Game Boy was the genericity proof — `src/core/` needed
> **zero** lines of change against a budget of fifty (§13).
>
> Phase 3's named gaps are closed. **Intra-quantum staleness is dot-exact**
> (§4.2): a runnable publishes its position *as* it runs, and a device that is
> sampled rather than read can ask to be caught up on every cycle of it. The
> RP2A03's DMA unit drives a real `/RDY`, so OAM DMA and the DMC's sample fetch
> halt the core a cycle at a time and what they do to the bus on each of those
> cycles is guest-visible. `unassigned = open-bus` answers with the master's own
> data bus.
>
> The NES is finished, and the last eleven tests are written up in
> `tests/conformance/ledgers/accuracycoin.txt`. The 2C02 has an **address bus of
> its own**: an access is two dots and an octal latch on the cartridge board,
> and the low eight address bits live apart from the high six. The DMC's halt
> and dummy cycles are no-ops that **overlap** whatever else is using the bus,
> which is why a sample fetch inside a sprite copy costs it two cycles and not
> four. And `$4017` is two registers on one address — the frame counter on a
> write, controller two on a read — which `core::space` grew `Region::split`
> and the DSL grew `split(reads, writes)` to say.
>
> **Phase 5 is no longer a plan.** The IR, its verifier and its passes are in,
> the portable backend runs everywhere including bare metal, and there is one
> **host backend — x86-64 Linux**. **Three architectures have frontends** —
> RISC-V, x86 and AArch64 — each of those cores takes
> `engine = "interp" | "jit" | "jit-host"`, and all three engines reach
> identical state hashes at ten checkpoints with a snapshot restoring *across*
> an engine switch. `engine` is a `param` on the seven boards that run
> third-party system software, so `-p engine=jit-host` picks it from the command
> line; it is still a literal on `pc-at`, `pc-at-smp`, `pc-apic`, `q35` and
> `a64-mini`. Measured on
> 240 s of RISC-V guest time, 900 s of x86 and 20 s of AArch64: `jit-host` at
> **2.15×**, **3.20×** and **5.61×** over the interpreter — the RISC-V figure
> having *fallen* from 2.28× because the interpreter it is measured against got
> 1.27× faster — with **99.3%** of the x86 guest's instructions retiring inside
> a translated block (97.3% one round ago and 84.5% two before that), **99.4%**
> of the AArch64 guest's, and 99.8% of compiled RISC-V stores writing guest RAM
> inline. **The browser embedder for the wasm backend is built and measured**:
> a generated block is instantiated by the page's own engine and runs at
> **1.50×** the IR interpreter in V8 — per basic block, with no chaining and
> no superblocks, which is better than §11.4 expected. What is *not*
> done: the tier-2 pipeline. Nor is the ≥100 MIPS
> half of the gate claimed: `docs/bench-host.md` now names the reference host
> and its versus-QEMU row is measured, but its CPU-throughput row — `coremark`
> on RV64GC — has not been run, and this project's own rule is that a gate
> citing an unpopulated row has not been met.
>
> **And there is an external number, for the first time.** `rsemu` against
> `qemu-system-…` black-box on the same guest doing the same work (§1):
> **about twenty times** QEMU's wall clock on `arm64-virt` and **about a
> hundred and ten** on `pc64`, against phase 8's gate of 2×. The suite, the
> method, the noise floor and both QEMU baselines are in
> [`docs/testing/benchmarks.md`](docs/testing/benchmarks.md); what the
> distance is made of is §13's phase 8, which was re-ordered around it — the
> code the JIT *generates* is 7–8% of a boot on all three cores, so the gap is
> in the runtime around it rather than in the code generator.
>
> **Phase 5b has its gate, on two architectures.** A hand-built static musl
> Rust binary runs through musl's `_start` on rv64 *and* aarch64 and exits 0
> with no syscall refused — the same twenty-five calls in the same order on
> both — and the run replays identically with the entropy source replaced by a
> panicking guard. Threaded `std` guests run too (`clone`, `futex`,
> `set_tid_address`), and that is what found the SMP defect below.
>
> **Phase 7 has a KVM backend**, Linux x86-64, raw `ioctl`s, no `libc`.
> `q35-linux` boots the same stock kernel to a shell in **2.4 seconds against
> 978 interpreted**, on the board's own default command line, 282 of 346
> console lines byte-identical to the interpreted run once the printk timestamp
> is removed, and **99.7-101.2% of native** on a pure-execution workload
> against a gate of 80%. `ThreadingMode::Accel` is implemented — a round's
> elapsed virtual time comes off the host clock, so the guest stops calibrating
> a **176,273 MHz** processor and reports 3,992.968 MHz — and that is what
> unblocked `q35-linux-smp`. Not yet: `engine = "kvm"` as a machine-file value,
> and HVF/WHPX.
>
> **Five machine files declare two processors** — `riscv-virt-smp`,
> `arm64-virt-smp`, `q35-linux-smp`, `pc-at-smp` and the synthetic `pc-apic` —
> and their guest atomics are now
> kept. `core::space::monitor` is a global exclusive monitor on the address
> space, so a sibling's store breaks a covering reservation and `stxr`/`sc.d`
> fail when the architecture requires it. x86 needed a different primitive,
> because a `LOCK`ed read-modify-write is unconditional with no status flag to
> report a failure through: it takes a bus lock (`LockRank::BUS_LOCK`) across
> the read and the write. The two compose — a locked write still breaks
> reservations on its way through the store funnel.
>
> **What remains**: *single-copy atomicity* — `RamStore` is a `Vec<AtomicU8>`
> and every access is a byte loop, so an aligned load racing an aligned store
> can return a mixture of two words (locked-against-plain is one case of this,
> not the whole of it) — and *ordering*, since every data barrier still retires
> as a no-op, which is not harmless even when guest and host share an
> architecture. **Both are reachable only under `ThreadingMode::Parallel`**,
> which is opt-in and which no board in `machines/` selects, so they are
> documented boundaries rather than live defects. A machine file *can* select
> it — `threading parallel`, a claim about the board's hardware, which
> `--threading` still overrides — and
> `docs/techniques/parallel-execution.md` records why no shipped board does. `src/core/space/monitor.rs`,
> `src/core/space/buslock.rs` and `docs/techniques/memory-models.md` carry the
> long form, the last with `tests/smp_single_copy_atomicity.rs` and
> `tests/memory_model_costs.rs` putting numbers on both.
---

## 0. Non-negotiables

These are decided. Do not relitigate them mid-implementation.

- **Pure Rust, no foreign code.** No C, no `bindgen`, no vendored assembly, no
  build scripts that invoke a compiler. The dependency budget is *first-party
  Karpelès Lab crates only* (§14) — and even those stay feature-gated so the
  core builds with an empty `cargo tree`. **That holds for default features**;
  several siblings pull external crates under optional ones (tokio, mio, rustls,
  RustCrypto, libc), so CI checks the *feature-enabled* dependency tree, not
  just the default.
- **`unsafe` is quarantined.** Crate-wide `unsafe_code = "deny"` (not `forbid`).
  Exactly **seven** subsystems may opt back in with a scoped
  `#[allow(unsafe_code)]` + a `// SAFETY:` comment: the RAM host-pointer fast
  path, the JIT code buffer (W^X `mmap`/`mprotect`), the raw-syscall accel
  backends (KVM ioctls — the syscall instruction is `oscall`'s, §14; the
  `unsafe` that stays is the `ioctl` argument contract and the shared
  `kvm_run` page), the C ABI module, the **`core::sync` `single` backend**
  (its lock is an `UnsafeCell` with a hand-written `Sync` impl — `RefCell` is
  *not* `Sync`, so there is no safe way to satisfy the `Send + Sync` bound; the
  impl is justified by the lock's own atomic claim/release pair, **not** by the
  backend being single-threaded, because `cargo test` runs a `no_std` build's
  tests on parallel harness threads and a `static` is reachable from all of
  them), and **per-CPU execution state**
  (the register file lives behind an `UnsafeCell` guarded by an
  exclusive-execution token from the scheduler; a lock per instruction cannot
  reach the phase-5 throughput gate), and the **host signal disposition**
  (`sigaction` by raw syscall: `std` has no signal API, a disposition is this
  process's own state so there is no external program to shell out to, and
  `libc` is outside §14 — x86-64 Linux only, every other target keeps the
  disposition it had). Everything else is safe Rust. **Seven is the ceiling**
  — an eighth is a design review, not a commit.

  The seventh was added in that spirit rather than by drift: refusing it did
  not buy a safer implementation, it kept a data-loss defect, because Ctrl-C on
  a headless run bypassed `finish()` and a qcow2 lost the L1/L2 metadata that
  finds its own data clusters. Weigh an eighth by the same question — what is
  actually lost by saying no?
- **Determinism is a first-class mode, not an afterthought.** A machine run in
  deterministic mode must produce a bit-identical state hash across runs, hosts,
  and — for the same guest architecture — across the interpreter and the JIT.
  Record/replay, save states, rewind, and the entire regression suite are built
  on this. Speed is never traded for determinism without a flag.
- **Accuracy is measured, never asserted.** Every CPU core ships with a
  published conformance suite (§12) and a known-failures ledger that only ever
  shrinks. A core with no suite is not "done", it is "untested".
- **Generic first, specific second.** If a device model needs a mechanism the
  core does not have, the mechanism gets added to the core generically — never
  special-cased in the device. The NES PPU must not appear in a `core::` type
  signature.
- **`no_std` + `alloc` core stays buildable.** The emulation core (memory,
  clock, devices, IR, interpreters) never touches `std` — including for
  threading, which goes through the `core::sync` seam (§4.7). **Two documented
  exceptions:** `dev/blk/*` and `dev/net/*` are `std`, because `fstool` and
  `pktkit` are `std` crates (`fstool::BlockDevice` is `std::io::Read + Write +
  Seek`). They are feature-gated so a `no_std` build simply excludes them. Host I/O, JIT,
  accel and frontends live above the `std` line. CI builds both.
- **Multithreaded by design.** Every core type is `Send + Sync` from phase 1,
  and threading is a configuration, never an assumption baked into a device.
  **Guest-visible determinism is a property of the `deterministic` threading
  mode, not of the thread count** — parallel guest execution is inherently
  non-reproducible (§16), and claiming otherwise would set an unreachable gate.
  What *must* hold regardless of thread count: background work (compilation,
  device I/O, encoding) never changes guest-visible results.
- **The browser is a first-class target.** rsemu builds and runs on wasm with
  *and without* threads, from phase 0, in CI (§11). No `mmap`, no OS threads, no
  signals, no monotonic clock — a constraint that keeps the core portable rather
  than one that limits it. One documented exception to "stable toolchain": the
  threaded **browser** job needs a nightly, for a reason outside our control
  (§11.1).
- **MIT licensed, and clean-room.** GPL/LGPL/AGPL sources are off limits —
  **QEMU above all**, permanently and in its entirety. Work from hardware
  documentation, not from somebody else's emulator. Read §1 before writing
  anything; a tainted contribution cannot be undone by deleting the file.
- `edition = "2024"`, `rustfmt` + `clippy` clean under `-D warnings`. **Stable
  toolchain for every shipping artifact**; the one nightly-pinned CI job is
  named and justified in §11.1.

---

## 1. Licensing and provenance — read this before writing a line

rsemu is **MIT licensed**. MIT is a permissive licence and is **one-way
incompatible with the GPL family**: GPL'd code can absorb MIT code, but MIT code
can never absorb GPL'd code. There is no exception, no "just for reference", and
no amount of paraphrasing that launders it. A single tainted contribution makes
the project undistributable under its own licence and is not fixable by deleting
the file later — the history and everything derived from it are contaminated.

### QEMU is specifically and permanently off limits

**Do not read, open, clone, grep, quote, adapt, translate, or consult the QEMU
source tree.** QEMU is GPLv2. This prohibition covers the whole artifact, not
just `.c` files:

- source files, headers, and build system
- comments and documentation inside the tree
- commit messages, mailing-list patches, and code review threads
- any project derived from it (Unicorn Engine, libvirt's QEMU-specific code,
  forks, and vendored copies inside other emulators)

"I only looked at it to understand the concept" is exactly the act this rule
forbids, because the resulting code is a derivative work of what you read
whether or not it looks similar. If you have previously read QEMU source for a
given subsystem, **say so and let someone else write that subsystem.** That is
not a judgment; it is ordinary clean-room hygiene and it protects you too.

### Other copyleft sources, same rule

The rule is the licence, not the name. Any GPL, LGPL, AGPL, SSPL or CDDL source
is off limits. Emulator projects people reach for by reflex — Bochs, DOSBox,
MAME, VICE, Dolphin, PCSX2, Nestopia, higan — are copyleft and are all
forbidden. **Verify a project's licence before you open it**, not after.

LGPL deserves its own sentence because it is routinely misread: LGPL permits
*linking*, not *copying source into an MIT crate*. It is as forbidden here as
GPL.

### What you may absolutely use

The rule above is narrow on purpose. This is the other half, and it is where
essentially all legitimate work happens. **[`docs/`](docs/) is the curated,
link-checked register of these sources**, organized by subsystem — start there
rather than searching:

- **Hardware documentation.** Datasheets, ISA manuals (Intel SDM, ARM ARM,
  RISC-V ISA specs), chip service manuals, schematics, errata sheets. This is
  the *primary* source and should be the first thing you reach for anyway — it
  describes the machine we are emulating, not somebody's emulation of it.
- **Community reverse-engineering documentation**: the NESdev wiki, Pan Docs,
  OSDev wiki, hardware-test write-ups. These document *facts about hardware*.
  Respect each site's licence for verbatim text; the facts themselves are free.
- **Academic papers and textbooks** on dynamic binary translation, JIT
  compilation, register allocation, and memory models.
- **Permissively licensed code** — MIT, BSD, Apache-2.0, ISC, public domain —
  used *with* its copyright notice and licence text retained. Attribution is not
  optional just because the licence is easy.
- **Real hardware.** Measuring a real console or PC is unimpeachable and often
  more accurate than any secondary source.
- **Black-box observation of any program, including GPL ones.** Running QEMU,
  benchmarking it, comparing its output to ours, or diffing an execution trace
  creates no derivative work. Using a GPL emulator as a *measuring instrument*
  is fine; reading its source is not. Where this roadmap compares performance
  against QEMU (§13), that is black-box benchmarking and nothing more.
- **Our own code.** `../gones` is MIT (© Mark Karpelès), and the PPU/APU lineage
  inside it derives from Michael Fogleman's MIT-licensed NES emulator. The
  phase-4 port is therefore clean — but the Fogleman copyright notice travels
  with that code and must be preserved in the ported files.

### Facts versus expression

The line that matters in practice: **hardware behaviour is fact, somebody's
implementation of it is expression.** An opcode's cycle count taken from a
datasheet is a fact and may be used freely. The same number copied out of a GPL
emulator's timing table is expression you obtained from a forbidden source —
even though the number is identical. Get facts from primary sources so the
provenance question never arises.

### Test corpora: run them, never vendor them

Conformance suites and test ROMs carry their own licences, several of them
copyleft (`kvm-unit-tests` is GPLv2), and some are of unclear provenance
entirely. rsemu therefore **downloads test corpora at test time into an ignored
directory and never commits them** (§12). *Executing* a GPL binary as an
emulated guest is ordinary use and creates no derivative work; *shipping* it in
our repository would be redistribution under its terms. Confirm a fixture's
licence before vendoring it.

**`AccuracyCoin` is settled — and it is MIT.** An earlier revision here said it
had no licence and was run-only. That was true of the *copy* in `../gones`,
which predates the licence file, and wrong about the project:
[100thCoin/AccuracyCoin](https://github.com/100thCoin/AccuracyCoin) is MIT,
© 2025 Chris Siebert (verified against the upstream `LICENSE`). It may therefore
be used *and* redistributed with its notice — a rare and valuable thing for a
conformance ROM. Take it from upstream rather than from `../gones`, and do not
copy `nesasm.exe`, a third-party Windows binary of unstated provenance that the
local tree also carries.

The lesson generalises: **check the upstream, not the copy in front of you.** A
vendored tree missing a licence file says nothing about the project's licence.

### Practical discipline

1. **Cite the source** for any non-obvious algorithm, in the commit message or a
   comment: which manual, which section. Provenance must be auditable years
   later by someone who was not there.
2. **Tool-generated code is subject to the same rule.** An AI assistant that
   reproduces recognizable GPL code has not cleaned it. Origin is a property of
   the code, not of the keyboard it arrived through.
3. **Do not adopt another project's internal jargon** in our public API or
   module names. It is bad naming in its own right, and it makes an
   independently-written subsystem look derived when it is not.
4. **No file is named after a forbidden project's file**, no comment is
   translated from one, and no constant table is copied from one unless the
   values are independently obtainable hardware facts (§1, above).
5. When in doubt, ask before reading — not after.

The [`docs/`](docs/) index also records what is **deliberately excluded** and
why, so a forbidden source does not get added later as an apparent oversight.

---

## 2. What rsemu is when it's finished

The framework is judged by the emulator it produces, so the product surface is
specified here rather than discovered in the last phase.

### The binary

```console
$ rsemu run nes.machine --cart smb.nes              # a machine file + its media
$ rsemu run q35.machine -p ram=8G --disk win.qcow2 --accel kvm
$ rsemu run --machine gb --rom tetris.gb            # catalog shorthand
$ rsemu machines                                    # what this build can emulate
$ rsemu devices                                     # every registered device class
$ rsemu describe pci.nvme                           # class, properties, defaults
$ rsemu convert nes.machine --json                  # tooling projection
$ rsemu record session.trace -- run nes.machine --cart smb.nes
$ rsemu replay session.trace                        # bit-identical, on any host
$ rsemu debug q35.machine --gdb :1234               # gdbstub attached to the guest
$ rsemu monitor nes.machine --cart smb.nes          # the console, at a prompt
```

Save states, rewind, screenshots, VNC display, and the monitor console are
properties of the framework (§4.5, §8), so every machine gets them the day it
exists — not once someone writes per-machine plumbing.

### Three levels of execution

A guest can be fed to rsemu at three depths, and all three share the same CPU
cores, memory model, snapshot machinery, gdbstub and determinism rules. That
sharing is the point: one core, three ways to drive it.

| | what is emulated | what runs | analogue |
| --- | --- | --- | --- |
| **1. System** | firmware, buses, devices, a guest kernel | anything the silicon runs | `qemu-system-*` |
| **2. Kernel** | buses and devices; firmware skipped | a kernel image at its entry point | `qemu-system-* -kernel` |
| **3. Program** | nothing — no devices, no guest kernel | one process's user-mode code | `qemu-user`, gVisor |

**Level 1** is what the phase plan builds: `nes-ntsc`, `pc-at`, `riscv-virt`
with OpenSBI, Linux and EDK2.

**Level 2** skips the firmware and hands a kernel image control at its entry
with whatever boot protocol it expects — a device tree for RISC-V and ARM, the
boot params structure for x86. The devices are still real. `riscv-virt` already
does most of this through payload staging; what is missing is making it a
first-class mode rather than a test harness.

**Level 3 has no guest kernel at all.** The guest's `ecall`/`syscall`/`svc`
does not vector to a handler *inside* the guest — it exits to an **emulated
kernel written in Rust**, which services the call: files, memory, processes,
threads, signals, sockets. There is no interrupt controller, no timer chip, no
block device, because nothing in the guest can see one. A static or dynamically
linked Linux binary runs directly.

This is a different *product*, not just a faster path. Level 1 answers "what
does this machine do"; level 3 answers "run this program somewhere it cannot
hurt me" — a sandbox for `npm install`, an untrusted build script, a CI job.
It starts in milliseconds rather than seconds because there is nothing to boot.

**What level 3 needs from the framework** is one capability the other two do
not: a core must be able to **exit on a syscall instruction** rather than
vectoring internally. That is the same shape an accel backend needs for a VM
exit (§10), so the two should share a seam rather than grow two.

### 2.1 nixvm, and where the line falls

Level 3 is not speculative: `KarpelesLab/nixvm` implements it, is **MIT and
first-party**, and boots stock Alpine under a real `ld-musl` with Node.js
running on it, on an interpreter and on KVM, natively and in a browser.

The question is not whether to share that work but **which crate owns which
half**, and there is a clean test: *is it hardware?*

| | belongs in | because |
| --- | --- | --- |
| CPU cores, decode, soft-float | **rsemu** | it is silicon |
| memory, address spaces, snapshots | **rsemu** | it is silicon |
| KVM / HVF backends | **rsemu** | it is how silicon runs faster (§10) |
| the syscall-exit seam | **rsemu** | it is a property of a core |
| the Linux syscall kernel | **nixvm** | Linux is not hardware |
| filesystems, `procfs`, passthrough | **nixvm** | ditto |
| process and thread model, signals | **nixvm** | ditto |
| the network stack, the sandbox policy | **nixvm** | ditto |
| the ELF loader | **nixvm** | a loader is an OS's job |

So **nixvm depends on rsemu** rather than being absorbed into it. rsemu supplies
the machine; nixvm supplies the kernel. An emulator framework that grew a
`procfs` would have lost track of what it is, and `no_std` under `core/` and
§0's dependency policy both get harder to hold for nothing gained.

This is also the strongest available test of §2's claim that *"embedding rsemu
into someone else's application is a supported use, not a fork"*. A downstream
consumer that needs cores, memory, a syscall exit and accel — and needs them
through the public API, from another crate — will find every place that surface
is not actually usable. That is worth more to rsemu than the code would be.

**What moves into rsemu**, because it is hardware and we do not have it:

- **aarch64.** nixvm has a working interpreter; rsemu has ARMv5TE and ARMv7E-M
  and no A64 at all. It arrives as an rsemu core in rsemu's shape — under
  `cpu/arm/`, gated by an rsemu feature — not as a parallel `vcpu/` tree.
- **x86-64 long mode**, which goes beyond our i486 and is phase 6b's deliverable
  arriving early.
- **The soft-float**, which models true 80-bit x87 extended precision and SSE
  `MXCSR` directed rounding with IEEE exception flags, validated bit-for-bit
  against native arithmetic and against real hardware through KVM. That is what
  §9.1 specifies, and it should *be* §9.1's implementation rather than a second
  one.
- **KVM and HVF**, which are §10's backends. nixvm's four `unsafe` sites map
  onto rsemu's seven sanctioned ones — KVM and HVF onto the raw-syscall accel
  backends, page-aligned guest-RAM allocation onto the RAM host-pointer fast
  path, `*at(2)` passthrough onto `ffi`, and that last one stays in nixvm
  anyway. **No seventh site is created**, and any change to that is a design
  review rather than a merge artefact.

**What rsemu must expose for this to work** is the real deliverable of phase 5b:
a core that can exit at a syscall instruction, a level-3 execution mode with a
memory map and no devices, and enough of a scheduling contract that a guest
thread is something the framework can drive. All public, all documented, all
stable enough for another crate to build on.

**Sequencing.** nixvm cannot drop its own interpreters until rsemu's cores
cover what it needs, so the dependency starts partial and deepens: first the
seam and one architecture, then aarch64 and x86-64 as they land, then accel.
Nothing is deleted from nixvm until its replacement passes nixvm's own tests.

**Provenance still applies.** nixvm being ours removes the licence question
about *its* code, not about anything it absorbed. §1's attribution audit runs
over anything that moves, exactly as it did for `../gones`.

### The machine catalog

`machines/` ships description files as **data**: consoles, boards, and PC
chipsets, each a readable file a user can copy and modify. Adding a machine
that rsemu already has the components for requires no Rust and no rebuild.
This is the test of whether §5 succeeded.

### The library and the C ABI

The same tri-modal model proven in `purecrypto` and `kataan`: a Rust library, a
C library (`ffi`), and a standalone binary. Embedding rsemu into someone else's
application — a test harness, a CI runner, a game front-end, a hardware
bring-up tool — is a supported use, not a fork.

### Every phase ships a usable emulator

The phase plan (§13) is ordered so that value lands long before the framework is
"finished":

| After | Someone can actually… |
| --- | --- |
| Phase 3 | play NES games, with save states and a debugger |
| Phase 4 | play Game Boy and Master System games on the same binary |
| Phase 5 | boot a RISC-V Linux to a shell and debug the kernel over gdb |
| Phase 5b | sandbox an untrusted build with no guest kernel and a millisecond start — through `nixvm`, which builds on this crate |
| Phase 6 | run a PC — DOS, Win95, Linux, XP — with disks, USB and networking |
| Phase 7 | run that PC at near-native speed under KVM |
| Phase 9 | drive all of it over VNC, record and replay sessions, embed it in something else |

Phases 1–2 are the only ones with no user-facing artifact. That is the price of
starting low, and it is paid once — which is only true because phase 3 carries a
**minimum host slice** (window, input, audio, gdbstub) rather than deferring all
of `host/` to the end. A framework with no way to see or hear its output has not
shipped anything, whatever the gate says.

---

## 3. Crate shape

One crate, `rsemu`, with **one Cargo feature per component** — the `compcol`
model, scaled up. A machine is then a feature set: `--features "cpu-mos6502,
machine-nes"` produces a binary that can emulate a NES and nothing else, with
no dead device models linked in.

```
src/
  lib.rs              # feature-gated re-exports, nothing else
  core/               # THE FRAMEWORK — no feature gates, always compiled
    value.rs          #   widths, endianness, typed access
    space.rs          #   AddressSpace, MemRegion, FlatView, dispatch tables
    ram.rs rom.rs     #   backing stores
    clock.rs          #   oscillator forest; exact within a tree, bounded across
    sched.rs          #   event queue, execution budgets, quantum, threading modes
    sync.rs           #   portability seam: locks, atomics, task pool (4 backends)
    wire.rs           #   IRQ / GPIO lines, splitters, combiners
    device.rs         #   Device trait, lifecycle, composition
    props.rs          #   dynamic property values + typed extraction
    registry.rs       #   by-name construction (the config's entry point)
    state.rs          #   versioned snapshot reader/writer
    reset.rs bus.rs   #   reset trees, generic Bus trait
    error.rs trace.rs #   diagnostics, structured tracing
  machine/            # the description language: lexer, parser, resolver, realizer
  ir/                 # translation IR: ops, builder, passes, verifier
  jit/                # backends: x86_64, aarch64, riscv64, wasm, portable interpreter
  accel/              # kvm, (hvf), (whpx) — execution engines that aren't ours
  cpu/                # one module + one feature per core: mos6502, z80, sm83, …
  dev/                # one module + one feature per device: pci/, usb/, blk/, net/, …
  boards/             # one module + one feature per built-in machine
  host/               # std-only: display, audio, input, gdbstub, VNC, CLI
                      #   + the wasm shim (worker pool, imports, ring buffers)
machines/             # shipped .machine description files (data, not code)
```

**Why one crate.** Cross-component invariants (snapshot versioning, the
determinism contract, the IR) change together; splitting them across crates
means a version-skew matrix nobody will maintain. **Escape hatch:** if
full-feature compile time exceeds ~90 s, split *only* `jit/` and `host/` into
sibling crates — those have the fewest inbound edges. Do not split `cpu/` or
`dev/`; they are the whole point of the feature system.

---

## 4. The generic core

This is the part that must be right. Everything else is replaceable.

### 4.1 Address spaces and memory

The single most important abstraction. Modelled as a **region tree flattened
into a dispatch table**: a tree because that is how real hardware composes
(a chipset contains a bridge contains a device, each with its own window), and a
flattened dispatch table because a tree walk per access would be ruinous. The
tree is what the machine file describes and what a human reasons about; the flat
view is a derived cache, rebuilt whenever the topology changes.

```rust
pub trait MemOps: Send + Sync {
    fn read (&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult;
    fn write(&self, offset: u64, src: &[u8],     attrs: MemAttrs) -> MemResult;
    fn constraints(&self) -> AccessConstraints;  // min/max width, alignment, endianness
}

pub enum Region {
    Ram   { store: Arc<RamStore>, len: u64 },       // host-backed, direct pointer
    Rom   { store: Arc<RomStore>, len: u64 },       // reads direct, writes → policy
    Io    { ops: Arc<dyn MemOps>, len: u64 },       // MMIO, always a call
    Alias { target: RegionRef, offset: u64, len: u64 },   // mirrors, windows
    Container { children: Vec<Mapping> },           // { region, base, priority }
}
```

Requirements the design must satisfy from day one, because retrofitting any of
them is a rewrite:

| Requirement | Why it exists |
| --- | --- |
| **Overlapping regions with priority** | PCI BAR over RAM; NES cartridge mappers; boot ROM shadowing |
| **Aliases / mirrors** | NES `$0000-$07FF` mirrored 4×; SNES banks; ARM alias windows |
| **Per-master address spaces** | CPU view ≠ DMA view ≠ GPU view. The user's "unholy" configs live here |
| **`MemAttrs`** — requester ID, secure/non-secure, user/priv, exclusive, **debug** | IOMMU translation, TrustZone, and a debugger read that must not pop a FIFO |
| **Access-width constraints** | A 32-bit-only register must reject a byte write, not silently accept it. Region-level constraints are the coarse filter; a register block with per-register rules enforces its own, so `AccessConstraints` is a *fast reject*, not the whole guarantee |
| **Per-region endianness** | Big-endian device on a little-endian bus is normal, not exotic |
| **Fallible access** | Unmapped read returns a bus fault the CPU can turn into an exception, not `0xFF` guesswork. Per-space "unassigned" policy: fault / read-as-ones / read-as-zeros / log. `MemResult` is `Ok` / `Fault` / `Retry`, where **`Retry` is only legal before any side effect or partial transfer** — a retry that re-runs a half-completed multi-byte access is a correctness bug, so the dispatcher rejects it after first commit |
| **Per-mapping permissions** | `Perms` on the *mapping*, not the region: the same store is read-write in one space and read-only in another. A refused access raises `BusError::Protected`, distinct from a bad width, so a consumer can resolve it and reissue — which is what makes copy-on-write, `mprotect` and "reads go to the ROM, writes go to the cartridge RAM" one mechanism rather than three. See the note below |
| **Topology generation counter** | Every cache (TLBs, JIT translation blocks, direct pointers) invalidates on remap |
| **Dirty-page tracking** | Framebuffer refresh, self-modifying-code detection, live snapshot |

**Two kinds of change, and only one is expensive.** This distinction is
load-bearing. An MMC3 cartridge rebanks on nearly every scanline — ~15 000 times
a second — and PC firmware reprograms every BAR twice during enumeration. If each
of those rebuilt a flat view and invalidated every translation block, the NES
would be a slideshow and the PC would take minutes to boot.

| | **Rebase** | **Retopology** |
| --- | --- | --- |
| What changed | an alias's `offset` slides; the region *set* is identical | regions added, removed, resized, re-prioritized |
| Examples | cartridge bank switching; any fixed aperture whose *contents* slide | BAR programming (the mapping **moves**), enable/disable, hotplug, ROM shadowing toggle, realize |
| Cost | one atomic store per affected dispatch entry | full flatten + rebuild |
| Generation counter | untouched | bumped |
| JIT invalidation | only if bytes under a page holding translations changed | all caches for the affected range |

Bank switching must be rebase-shaped, which means `Alias` holds its `offset` in
an atomic cell rather than as a frozen enum payload. Design this in phase 1;
phase 3 depends on it.

**Topology is reached through a guard, not `&mut self`.** The first
implementation took `&mut self` for `map`/`unmap`/`remap`, which made the
rebase/retopology split borrow-checker enforced — and also made §4.7's BAR
write from inside an MMIO handler *impossible*, because a space shared with
devices can never be borrowed mutably again. So the mutable half sits behind one
`core::sync` lock at `TOPOLOGY`, with `SpaceView` (read guard, carries `rebase`)
and `TopologyGuard` (write guard, the only route to `map`/`unmap`/`remap`).
The distinction survives; the impossibility does not.

Two consequences that must be designed around rather than discovered:

- **The access path takes the lock non-blocking.** `TOPOLOGY` sits above `BUS`,
  and a CPU holds `BUS` across every access, so a blocking read guard there
  would close a deadlock cycle — a retopology may take `BUS` locks *underneath*
  `TOPOLOGY`. An access that meets a retopology in flight therefore returns
  `BusError::Retry`. **Known hazard:** a 6502 has no bus-retry input; it returns
  the open-bus latch and counts a fault. So until the §4.7 safe-point protocol
  exists, a retopology racing a guest access silently yields open bus rather
  than stalling. Safe-points are what make this unreachable, and they are not
  built yet.
- **A cross-space retopology is two steps, not one.** Two guards at the same
  rank cannot be held together, so mapping a cartridge into the CPU and PPU
  spaces is sequential and non-atomic. The alternative — a rank per space —
  would mean no ladder at all.

**A BAR *address* change is not a rebase** — an earlier revision of this table
said it was, and that was wrong. Moving a mapping changes the addresses in the
sorted flat view and invalidates every cache keyed on the old address, so it is
a retopology. The genuinely cheap case is the other one: a *fixed* aperture
whose contents slide underneath it, which is exactly what a cartridge mapper
does and exactly why the NES needs this. Enforce the distinction in the type
system rather than by convention — a rebase should not be able to reach
topology.

**Dispatch.** On retopology, the container tree is flattened into a sorted,
non-overlapping `FlatView`. Lookup is two-level: a page-granular dispatch table
(dense `Vec` for the low 4 GiB, radix trie above) yields either a **host pointer
+ length** (the RAM fast path — no virtual call, no bounds walk) or a `FlatView`
index (the slow path).

Two costs to budget rather than discover. A dense page table over the low 4 GiB
is ~10⁶ entries × 16 B = **16 MiB per address space**, and §4.1 mandates a
separate space per bus master — a dozen masters is ~200 MiB, and on `wasm32` it
is 16 MiB out of a 32-bit linear memory. So the dense table is **opt-in per
space**, chosen by the machine file or by a heuristic on the space's realized
extent; small spaces use the sorted flat view directly. And **page granularity
cannot express every mapping** — the NES maps APU registers at `$4000` for 32
bytes, PC I/O ports are byte-granular — so an entry must be able to say
"sub-page: consult the flat view". Which is also the honest reason the NES gets
no benefit from a dense table at all.

**The software TLB is unconditional**, not an MMU-only feature; a CPU without an
MMU (6502, SM83) gets an identity-mapping one. This is not ceremony. The write
path needs a writable bit for dirty tracking to work at all — framebuffer
refresh, self-modifying-code detection, watchpoints — and a bare host-pointer
write sets no dirty bit and can carry no hook. Host signals are forbidden (wasm
has none, §4.7), so a software check on the write path is the only mechanism
available. Reads may still go straight through a host pointer. See §9.

**Permissions, and where copy-on-write stops.** A mapping carries `Perms`, they
intersect down the tree, and the flattener resolves **reads and writes
separately** — so an address whose highest-priority reader and highest-priority
writer are different mappings dispatches to both, which is what an incompletely
decoded board with one chip on `/RD` and another on `/WR` actually does. The
enforcement is one predictable branch on the leaf, measured at ≤1% of a frame,
and it is the mechanism `usermode` builds guest-side `Prot` and a lazy `fork`
out of.

**A permission fault cannot resolve itself**, and that is structural rather than
unfinished: the access holds the space's read guard, and resolving means a
retopology, which is the inversion the ladder above forbids. So the fault leaves
the space the way a page fault leaves a CPU, and the handler reissues.

What that layer **cannot** do is per-page sharing. The unit it can replace is a
mapping, so copy-on-write breaks a whole mapped range; breaking a page would
mean a mapping per page, re-flattened and re-sorted on every fault — a page
table wearing a region list's clothes. Per-page sharing therefore belongs with
the **software TLB and the page table above this module**, alongside the
guest-virtual / guest-physical newtypes, and not here. Until that layer exists,
level 3's `fork` is lazy per range: right for a loader's map, where text and
read-only data are the bulk and are never written, and no better than an eager
copy for a guest that scribbles one byte into a huge anonymous range.

**Batch the flatten, not the acquisition.** A retopology guard defers its
flatten until it closes. Rebuilding per `map` made an incompletely decoded board
quadratic to realize — the Master System's port map is 1280 mappings and took
354 ms in release, 2.9 s in debug — and deferring makes it linear in the batch:
2 ms and 7.6 ms. The sweep that resolves overlaps is likewise incremental rather
than re-scanning every candidate per boundary. The consequence is that the only
way flattening can fail — nesting depth — has to be rejected when the mapping is
*added*, because by flatten time there is no caller left to tell.

*Note on gones.* The `memory.Bus` in `../gones` OR-combines the results of every
handler mapped at an address and logs a "bus conflict". That is the correct
model for an open-bus system like the NES and the wrong default for PCI. In
rsemu this becomes a per-container `CombinePolicy { Priority, WiredOr, WiredAnd,
Conflict }` — the NES keeps its behaviour, everyone else gets deterministic
priority.

### 4.2 Time, clocks, and scheduling

Generalizes the `../gones` master-clock-plus-dividers model — which is the right
shape — to a **clock domain forest**: one tree per physical oscillator. That
shape is the whole design, because it is what decides where exactness is
meaningful.

- **Clock domains.** `ClockDomain { parent, mul: u64, div: u64 }`. A domain's
  root is an **oscillator** — a declared crystal, not just "a frequency".
  Domains can be reparented, re-rated and gated at runtime: a PLL, a guest
  reprogramming a divider, a power-managed peripheral, a CPU that halts.
- A machine has as many roots as the real board has crystals. One for a Game
  Boy. Two for a SNES (the 21.47 MHz master and the SPC700's own ~24.576 MHz
  can). A dozen for a PC.

#### Exactness is a property of sharing a crystal

The two things people want from emulated time are not two *modes* to choose
between — they are two *physical situations*, and which one applies is decided
by the machine's topology, not by a preference.

**Within one oscillator's tree, the ratios are exact and guest-visible.** On the
NES, the CPU is master ÷ 12 and the PPU is master ÷ 4. Both counters descend
from the same crystal, so the PPU advances exactly 3 dots per CPU cycle —
forever, with no drift, on every console ever made. Games depend on this
absolutely: they alter memory based on the current scanline, and sometimes on
the pixel position within a scanline. A one-dot error is a visibly wrong frame.

Note what this means: **the CPU:PPU relationship is exact regardless of what we
believe the master frequency to be.** It is 3:1 because of the divisors, not
because of the hertz. Getting the absolute frequency slightly wrong makes the
console run imperceptibly fast or slow; getting the *ratio* wrong breaks the
game. Only the second one matters, and it costs nothing to be exact about.

**Across independent oscillators, exactness is not merely expensive — it is
meaningless.** Two crystals have independent tolerances (±20–100 ppm typical),
independent temperature coefficients, and an arbitrary power-on phase. Real
hardware does not have a fixed phase relationship between them, it varies
between individual units, and therefore no correct software can depend on one.
Emulating such a relationship "exactly" would be emulating a precision the
hardware never had. The SNES is the standard example: its CPU and its SPC700
audio unit run from separate cans, real consoles vary audibly, and both
locking them and not locking them break different games — because the truth is
that the relationship is genuinely loose.

#### What this makes the implementation

| | Within one oscillator tree | Across oscillator trees |
| --- | --- | --- |
| Representation | per-domain `u64` tick counters, **authoritative architectural state** | a global fixed-point timeline (2⁻⁶⁴ s), used only for ordering |
| Ratio arithmetic | exact integer multiply/divide over the divisors — small numbers | reciprocal multiply + a per-root **residual accumulator** |
| Error | **none, by construction** | bounded < 1 unit, non-accumulating, and physically justified |
| Cost | `u64` mul/div on values like 12 and 4 | ticks→time is a `u64` mul + shift; **time→ticks is a 128×64 product and a 192-bit division** — `core` has no `u256`, so this needs a multi-limb helper, and the inverse must be the true inverse of the forward map or a tree can never reach its own reported time |
| Runtime re-rating | recompute the tree's small internal lcm | free |

The critical simplification: **the unit is derived per tree, from the rates
inside that tree — never across trees.** This is what makes the exact path
cheap, and it dissolves the failure mode of a global lcm, where adding one
ordinary 32.768 kHz RTC crystal multiplies the unit by 10⁵ and overflows.

The derivation, stated correctly: with each domain's rate reduced to
`root × aᵢ/bᵢ`, the unit rate is `root × A` where **`A = lcm(aᵢ)` — an lcm over
the rate *numerators*** — and domain *i* advances one tick per
`kᵢ = (A/aᵢ) × bᵢ` units. For the NES both numerators are 1, so `A = 1`, the
unit *is* the master tick, and `k_cpu = 12`, `k_ppu = 4` — giving exactly 3 PPU
dots per CPU cycle by construction.

> An earlier revision of this paragraph said "lcm(12, 4) = 12, i.e. the master
> tick", taking the lcm over the *divisors*. That is wrong and points the wrong
> way: a unit of 12 master ticks cannot represent a 4-master-tick PPU period at
> all. The conclusion was right for the NES only because its numerators happen
> to be 1, which is exactly what made the error invisible.

Two consequences worth stating:

- **Absolute frequencies may be irrational and it does not matter.** The NES
  master is 236250000/11 Hz = 21477272.72… and the PC's PIT is 105000000/88 Hz.
  Neither is an integer. The DSL therefore takes **rational frequency literals**
  (`osc master = 236250000/11 Hz`), and that value is used only for cross-tree
  conversion and wall-clock rate control — never for the intra-tree ratios that
  games actually depend on.
- **Per-domain tick counters are the state that gets snapshotted**, not a
  derived absolute time. Restoring is exact because the counters are exact; the
  global timeline is recomputed from them.

#### Overriding the default

Topology decides the default, but a machine may override it with a stated
reason:

- **Lock two oscillators** into an exact declared ratio (`lock spc700 = master *
  a / b`). Useful for regression determinism, and for the SNES case where a
  chosen fixed ratio is the pragmatic answer even though hardware is loose.
- **Relax a tree to best-effort** where a subtree's precision is irrelevant and
  its rate is awkward — a USB frame timer inside an otherwise exact machine.

Both are declarations in the machine file. Neither ever happens silently: if a
tree's internal lcm cannot be computed (a guest programs a PLL to an arbitrary
ratio at runtime), realize — or the write handler — **fails with an error naming
the domains**, and the file must say what to do instead. A timing model that
quietly degrades is worse than one that refuses.

#### Precision is orthogonal to determinism

Both paths are integer-only and both are bit-reproducible. Cross-tree
best-effort is *deterministic* — the residual accumulator makes it a pure
function of the tick counts — it simply does not claim a precision the hardware
lacks. Non-determinism enters only from the *source* of time: the `accel`
threading mode below slaves virtual time to the host clock. That is a separate,
explicitly-labelled choice.

The oscillator topology is part of the machine's identity and is recorded in the
snapshot header, since queued deadlines are meaningless without it.

#### Scheduling

- **Event queue.** A hierarchical timing wheel for the dense near term plus a
  binary heap for far-future events. Events carry a monotonically increasing
  sequence number so ties break deterministically.
- **Execution budgets.** A CPU is never "stepped one instruction" by the
  scheduler; it is handed a budget ("run until virtual time T, or until this
  processor's own clock reaches it, whichever first") and reports
  back how much it consumed. This is what makes JIT block execution and cycle
  accounting coexist.

  The tick half of that parenthesis said *"or 10 000 ticks"* and was a literal
  constant in the code, which was a defect rather than an illustration: a 1 GHz
  core is owed a million ticks by a 1 ms quantum, so `arm64-virt` and
  `riscv-virt` ran their processors at **one percent** of the rate their own
  machine files declare while every other clocked device on the board kept
  exact time. The tick bound is now the span from where the processor stands
  to the round's target — its *own* position, so two processors on one crystal
  each execute the crystal's whole rate, as they do on the hardware, rather
  than dividing one span between them (which was the intermediate answer, and
  ran every `-smp` board's processors at half speed).
  `docs/techniques/execution-budgets.md` has the mechanism, the measurement
  that found it from outside, and what removing it was worth in host
  instructions.
- **Sync-on-access (catch-up).** The event queue handles *scheduled* behaviour —
  the PPU raises NMI at a known dot. It cannot handle *sampled* behaviour: the
  6502 reads `$2002` at an arbitrary cycle and the PPU must be at exactly that
  dot, sprite-0 flag and vblank race included. So a device may declare itself
  **lazily advanced**: it holds a current tick, and the address space calls
  `advance_to(now)` before dispatching any access to it.

  This is what makes execution budgets safe. Without it, a 10 000-tick budget
  means every status-register read is thousands of cycles stale and the
  split-screen status bar in almost every NES game is wrong. `../gones` has this
  (`clock/listener.go`); the generalization here originally dropped it, and it
  would have resurfaced as an unexplainable phase-3 rendering bug.

  Catch-up is bounded by the device's own next scheduled event, so it never
  simulates past a point where its behaviour would change. A `MemAttrs::debug`
  access advances nothing.

  **What catch-up does *not* fix, now measured.** `LazyHandle::sync` brings a
  device up to the tick the scheduler *last published*, and the forest is
  advanced from a runnable's report only *after* it returns. So a handle used
  from inside a runnable's execution sees that runnable's position at the
  **start of the quantum**: an instruction that reads a timer mid-quantum reads
  a stale one. The Game Boy put a number on it — roughly **35 of its 44 mooneye
  acceptance failures** trace to this one cause, and it is also the single
  ledgered blargg failure.

  The obvious alternative was measured rather than assumed, and it is **worse**:
  having `run_budget` decline to start an instruction that would overrun the
  quantum — never overshooting, instead of carrying the overshoot as debt —
  scores **16/66 against 22/66**, because the core then drifts behind and
  catches up in bursts. Recorded so nobody re-derives it.

  **That fix has since landed.** `core::sched::TickCursor` is the "let a
  runnable report progress *as* it runs" change: a runnable publishes its own
  tick as it goes, and a device that is *sampled* rather than read declares
  `Device::sampled_every_cycle` and is caught up on every cycle rather than
  every quantum. It is what made AccuracyCoin's cycle-exact `/RDY` and DMA
  tests measurable at all. The Game Boy numbers above predate it and are the
  record of what the limitation cost, not of a limitation that still stands:
  teaching the SM83 to publish its machine cycle took it from **22/66 to
  34/66** on its own and emptied the blargg ledger, and the defects that fix
  then made visible — an OAM transfer's two-cycle start delay, the machine
  cycle by which `STAT`'s mode bits lag the controller's own — took it to
  **59/66**, with the remaining seven argued in `dev::gb::conformance`.
- **A budget rarely lands on a tick boundary, and that has to be decided.** An
  event at PPU dot 82181 falls two-thirds of the way through a CPU cycle. The
  rule: **stop at the cycle boundary before, never drag a domain mid-cycle** —
  dragging permanently shifts a domain's phase against its own crystal, which is
  precisely the exactness §4.2 exists to protect. An event dispatcher that needs
  a device *on* a particular tick asks for it explicitly. This was unaddressed
  until the implementation forced the question.
- **Threading modes**, selectable per machine:
  - `deterministic` — one host thread, round-robin over CPUs with a fixed
    quantum. Required for record/replay and the regression suite.
  - `parallel` — thread per CPU with a rendezvous barrier per quantum. Fast,
    non-deterministic, the default for interactive use.
  - `accel` — **implemented.** CPUs run in hardware (§10); virtual time is
    slaved to the host clock and the scheduler becomes a deadline service. It
    is the `parallel` round with its *clock* replaced: a round's elapsed
    virtual time is read off the injected `HostClock` rather than derived from
    what the runnables reported, because an accelerated core has no guest tick
    count to report. Two things follow and both are stated where they are done.
    A caller's deadline no longer declines a round (§11.6's additivity is not
    available once rounds are cut by the wall, and declining would mean never
    entering the guest); and a guest that takes no exits is pulled out by a
    host preemption timer in `accel/preempt.rs`, which is a *different*
    mechanism from the safe-point protocol §4.7 forbids a signal in — a
    preemption says "come back, time has moved" and the guest resumes, where a
    safe point says "stay out until told". `machines/q35-linux.machine` boots a
    stock Linux kernel on its own command line under this mode, and the guest's
    own TSC calibration comes out at the host's real frequency instead of the
    176,273 MHz it reported before.
- **Rate control.** `realtime` (throttle to wall clock, with catch-up limits and
  frame pacing), `unbounded` (as fast as possible), `fixed-ratio` (2× slow for
  debugging).

### 4.3 Wires: interrupts and GPIO

```rust
pub trait WireSink: Send + Sync {
    fn set_level(&self, src: WireId, line: u32, level: Level);
}
pub struct Wire { /* per-source level state + fan-out */ }
```

**The `src` is not optional.** Without it a sink cannot implement wired-OR: when
the APU deasserts IRQ while the cartridge still asserts it, a sink that only
knows "someone said low" drops a line that should stay high. That is the classic
shared-interrupt bug, and it is unfixable after the fact because the information
was never passed. Either the sink tracks which sources are asserting, or every
fan-in must go through an explicit `wire.or` device — and then a machine file
that wires two sources to one sink is a **resolver error**, not a silent
mis-wiring. rsemu does the former, and the DSL's implicit fan-in (§5) is sugar
that the resolver expands into an explicit combiner.

**Realize must sweep the graph.** An undriven wire sits low, which contradicts
an inverter's idle-high output, so a freshly realized *or freshly restored*
machine is inconsistent until every gate drives what its inputs imply. Reset
therefore walks wire sources in topological order and announces their levels.
Skip it and interrupt lines come up wrong on some machines and only on some
paths — the worst class of bug to find later.

**One edge of every wire cycle must be weak.** A real IRQ/ack loop is cyclic,
and a graph wired with strong references is necessarily acyclic, so the realize
protocol states which edge is weak: the machine owns devices, and a wire merely
refers to them.

**Which cycles the resolver rejects**, since "reject wire cycles" and "a real
IRQ/ack loop is cyclic" plainly conflict: a cycle is an error only when *every*
device in it is **combinational** — forwarding levels with no state
(`wire.not`, `wire.or`, `wire.and`, `wire.split`). A cycle through a
**sequential** device (`wire.level-to-edge`, and any device model, which is
sequential by default) is a legitimate handshake and is accepted. That is
exactly the condition under which the realize sweep above has a topological
order, so the cycle check and the sweep ordering are **one computation** rather
than two rules that could disagree.

**A net can resolve itself, and that is a third thing a driver can do.** A
`Level` is two-valued because an input pin always reads *some* level, but an
output *stage* has a third state — not driving — and without it there is no
open-drain bus, no `PUPDR` and no keypad matrix. So a driver presents a
`Drive` (Hi-Z, a pull resistor, or a stage at one of the rails), a net carries a
`Pull` of its own, and a machine file opts a net in with `wire a.p -> b.in {
pull = "up" }`. Such a net resolves centrally — strength beats polarity, two
drivers of equal strength in opposition is a fault that is *counted* rather than
guessed at, and the order drivers were registered in never enters into it — and
hands every sink the resolved level, once per source, so a sink that keeps a
`FanIn` stays correct without knowing any of this happened. The default stays
per-sink resolution, which is what a shared `/IRQ` wants and what every
interrupt line in the tree is.

**Ground and the supply are nets, not devices.** The commonest input circuit
there is — a push-button between a pin and ground, read through the pad's own
pull-up — has ground on the far side of the switch, and nothing on a board
drives ground. So `gnd` and `vcc` are built in (`machine::builtin::Rail`):
always present, written bare as the *source* of a wire, driving a strong low or
high for ever, with no class, no state, nothing to snapshot and no reset. A
button is then a one-row `keypad.matrix` whose row is ground, and the keypad's
host seam, record/replay and bounce model apply unchanged:

```
object buttons "keypad.matrix" { rows = 1, cols = 2, layout = "left,right" }
wire gnd          -> buttons.row0                 # the switches' common side
wire gpioc.p5     -> buttons.col0 { pull = "none" }   # PUPDR's pull-up holds it
wire buttons.col0 -> gpioc.in5
```

A rail is a source only: `wire x.out -> gnd` is refused, and so is a net tied to
a rail that anything else drives — a push-pull stage on ground is a short, and
a driver that only ever pulls the way the rail does can never move the line —
or that is tied to both rails. The validator points at both statements; the
realizer refuses the same nets, since it must not depend on having been
validated. Both names are reserved: an object called `gnd` is an error, not a
shadow.

Level and edge semantics both, with the *edge detector as a device* rather than
a flag, so it snapshots correctly. Ships with the standard combinators as
ordinary devices: `wire.split`, `wire.or`, `wire.and`, `wire.not`,
`wire.level-to-edge`. Interrupt controllers (i8259, APIC, GIC, PLIC, NES NMI
line) are then just devices with wire sinks and sources — the core knows nothing
about "interrupts".

### 4.4 Devices, properties, registry

```rust
pub trait Device: Send + Sync {
    fn class(&self) -> &'static DeviceClass;
    fn realize(&self, ctx: &mut RealizeCtx) -> Result<()>;   // wire up, map regions
    fn unrealize(&self, ctx: &mut RealizeCtx) -> Result<()>; // unmap, unwire, cancel
    fn reset(&self, kind: ResetKind);                        // Cold | Warm | Bus
    fn save(&self, w: &mut StateWriter) -> Result<()>;
    fn load(&self, r: &mut StateReader) -> Result<()>;
}

/// A device that performs its own accesses: DMA engines, bus masters,
/// host controllers, and every CPU. Handed out at realize time.
pub trait Initiator {
    fn space(&self) -> &AddressSpace;   // *its* view, not the CPU's
    fn id(&self) -> RequesterId;        // travels in MemAttrs for IOMMU/ACS
}
```

**Devices must be able to initiate.** A device that can only *respond* cannot
model NES OAM DMA (`$4014`), the DMC sample fetch, an 8237, any PCI bus master,
virtio descriptor fetch, a USB controller walking transfer rings, or AHCI/NVMe
queue processing — which is to say, two devices in phase 3 and most of them from
phase 6 on. `RealizeCtx` hands a device an `Initiator` bound to the address
space its DMA actually traverses, which is where §4.1's per-master spaces stop
being theoretical.

- **Two-phase construction.** `new(props)` validates properties and allocates;
  `realize(ctx)` performs every outward action (mapping regions, connecting
  wires, attaching to buses). Nothing observable happens before realize, so the
  config resolver can build the whole graph and fail cleanly.
- **Composition.** Devices own child devices. A `pc.q35` device instantiates its
  own chipset children; the config only names the top level unless it wants to
  reach in.
- **The connection surface is on `Device` itself** — `region`, `sink`,
  `connect`, `announce`, `combinational`, `is_runnable`, `run`, `event`, all
  defaulted. It cannot be a second trait beside it: there is no route from a
  `dyn Device` to another trait object without `Any` in the supertrait chain,
  and the machine layer's first attempt cost a second registration table that
  nothing kept in step with the registry. Defaults are chosen so silence is
  safe — in particular a device is **sequential** until it says otherwise,
  because claiming to be combinational when you are not turns a legitimate
  IRQ/ack handshake into a machine the resolver rejects.
- **Property system** (`core::props`): a small dynamic `Value` — int, uint,
  bool, string, size (`512M`), address, duration, list, map, and **link**
  (a reference to another object) — with typed extraction and precise error
  messages. Deliberately not `serde`: the dependency policy forbids it, the
  value set is small, and the error messages matter more than the generality.
- **Registry** (`core::registry`): by-name construction. `compcol::factory` is
  the precedent for the **naming convention only** — it is a compile-time
  `match` over feature-gated arms with no registration API, where rsemu needs a
  mutable registry. `registry::create("pci.nvme", props)`. Registration is explicit per
  feature (`#[cfg(feature = "dev-nvme")] reg.add(NVME_CLASS);`) — no
  link-time-magic crate. The registry is also the introspection surface:
  `rsemu devices` / `rsemu describe pci.nvme` prints classes, properties,
  defaults and bus requirements, and the doc generator reads the same data.

### 4.5 State: snapshots, replay, rewind

Built in phase 1, not bolted on later.

- **Format.** Chunked and versioned: a machine header (structural fingerprint,
  feature set, guest arch list), then one chunk per device instance **keyed by
  instance path, carrying the class name and class version as attributes**.
  The version must *not* be part of the key: if it were, bumping a class
  version would make the old chunk unfindable and the migration chain below
  unreachable — the class is verified on load and the version feeds migration.
  Loading a snapshot into a differently-shaped machine fails with a diff, not a
  crash.
- **Content.** Devices serialize *architectural* state only. Derived caches
  (TLBs, translation blocks, flattened views, host pointers) are rebuilt on
  load. A device whose `save`/`load` round-trip does not reproduce an identical
  state hash fails its own unit test.
- **The scheduler is architectural state**, and is easy to forget. The event
  queue, every domain's tick counter, the cross-tree residual accumulators, and
  the tie-break sequence counter all go in the snapshot. Re-deriving events by
  asking devices to re-register loses sub-tick phase, and every timer then fails
  its own round-trip test.
- **Guest RAM** is the bulk of any snapshot and needs its own format decision,
  not an afterthought: page-indexed with a dirty-log-driven incremental mode, so
  that rewind (§4.5) and live snapshot cost proportional to what changed rather
  than to RAM size. An 8 GiB phase-7 guest makes this the entire cost model —
  and `compcol`'s zstd encoder is currently ~0.15× reference speed on
  incompressible data, which guest RAM largely is, so compression is opt-in and
  measured rather than assumed.
- **Storage is snapshotted with the machine or not at all.** A machine snapshot
  taken while a write-back cache holds dirty blocks, without a matching disk
  snapshot, restores to a corrupt guest filesystem. The atomicity rule and the
  cache-flush contract are decided *before* the first storage controller is
  written (§7.1), not after.
- **Migration across class versions.** A version field with no migration
  mechanism is decoration. Each class may register upgrade functions
  `vN -> vN+1`, and the test is a *cross-version* load from a committed
  fixture — a round-trip test never exercises it. Save states are a headline
  feature of a decade-scale project; the format will change.
- **Machine identity** is a structural fingerprint (device classes, instance
  paths, region layout), not a hash of the config text. A hash gives a boolean
  where §4.5 promises a diff, and invalidates every snapshot when someone edits
  a comment or passes `-p ram=8G`.
- **Layering.** Compression via `compcol` (zstd), integrity via `purecrypto`
  (BLAKE3), optional encryption via `purecrypto` — all feature-gated; the raw
  format works with zero dependencies.
- **Record/replay.** In deterministic mode, log every non-deterministic input
  (host clock reads, RNG draws, network/serial/input events) against a virtual
  timestamp. Replay reinjects them. This yields, for free: reproducible bug
  reports, CI regression fixtures, and **rewind** (periodic snapshot + replay
  forward to an earlier point).

### 4.6 Execution engines

The core does not know what a CPU *is* beyond:

```rust
pub trait Cpu: Device {
    fn run(&self, budget: Budget) -> Consumed;
    fn interrupt(&self, req: InterruptReq);
    fn regs(&self) -> RegView<'_>;               // gdb, monitor, tests
    fn mmu(&self) -> Option<&dyn Mmu>;           // guest-virt → guest-phys
}
```

A core may implement `run` by interpreting, by translating through the IR
(§9), or by entering hardware (§10). The choice is a per-CPU config property
(`engine = "interp" | "jit" | "kvm"`), and **all engines for one guest
architecture must agree instruction-for-instruction** — enforced by differential
testing (§12), which is the only thing that keeps a JIT honest.

### 4.7 Concurrency: the `sync` seam and shared guest memory

Threading is designed in at phase 1, not added at phase 8. Retrofitting
`Send + Sync`, a shareable RAM store, and a safe-point protocol onto a core that
assumed one thread is a rewrite — and the wasm target makes the usual shortcut
(`std::thread::spawn` wherever convenient) unavailable anyway.

**Four independent axes of parallelism.** Only the first changes guest-visible
semantics; the other three must be invisible.

| Axis | What runs in parallel | Guest-visible? |
| --- | --- | --- |
| **Multi-CPU execution** (parallel translated execution) | one thread per guest CPU | **Yes** — needs a memory model and safe points |
| **Background compilation** | JIT tier-up while the interpreter runs the same block | No |
| **Device / host offload** | disk I/O, VNC encode, audio resample, snapshot compression | No, *provided* results land at a virtual time derived from the guest clock |
| **Data-parallel helpers** | framebuffer conversion, hashing, `compcol` compression | No |

#### The `sync` seam

`core::sync` is a portability seam. **No code under `core/`, `cpu/`, `dev/`,
`machine/` or `ir/` ever names `std::thread` or `std::sync` directly.** The seam
exports `Mutex`, `RwLock`, `Condvar`, `Atomic*`, `Once`, and a task pool, with
four named backends selected at compile time by target and feature — three
modules, because `wasm-atomics` is `native-std` compiled for a threaded wasm
target rather than a fourth implementation:

| Backend | Primitives | Where |
| --- | --- | --- |
| `native-std` | `std::sync` + `std::thread` | ordinary hosted builds |
| `native-raw` | futex / `WaitOnAddress` by raw syscall | libc-free (`fullrust`) and `no_std` hosted builds |
| `wasm-atomics` | shared linear memory + `Atomics.wait`/`notify` in Web Workers | `wasm32-*` with the threads proposal — **and this is `native-std` compiled for it**, not a fourth module: `std::sync` lowers to `memory.atomic.wait32` there. Selected by the `wasm-threads` feature, because stable rustc cannot see the difference (§11.1) |
| `single` | locks exclude atomically but report waiting as the deadlock it is; the pool runs jobs inline | no-threads wasm, bare metal, and the deterministic test runner |

Because the API is identical across all four names, a device is written once and
works on every target. `single` is not a degraded mode to be tolerated — it is the
**reference semantics**, and CI asserts that a machine produces the same state
hash under `single` and under `native-std`.

**Jobs, not threads.** The seam exposes a *task pool* (`pool.submit(job) ->
Handle`), never `spawn`. This is forced by wasm — a worker cannot be created
synchronously from arbitrary code; the embedder builds the pool up front and
hands it in — and it is better design regardless: thread count becomes a machine
property, work is schedulable, and nothing deep in a device model can quietly
create an OS thread.

#### Shared guest memory

- `RamStore` is addressed by **byte offset, not by `&mut [u8]`**, precisely so
  it can be shared across worker threads without handing out aliasing slices.
  This is the reason for the API shape; do not "simplify" it.
- Native: one allocation behind an `Arc`, with the host-pointer fast path as one
  of the four sanctioned `unsafe` sites (§0).
- Wasm with threads: the allocation must live inside the module's **shared**
  `WebAssembly.Memory` (a `SharedArrayBuffer`), so the same offset arithmetic
  and the same generated-code load/store sequences work unchanged.
- **Guest memory model.** Guest atomic instructions lower to host atomics
  through the IR's atomic ops. Where the guest model is weaker than the host's,
  nothing is emitted; where it is stronger (x86-TSO guest on an AArch64 or
  wasm host), **the frontend lifter inserts the barriers** — the core provides
  the primitives, the lifter owns the ordering. Getting this wrong produces bugs
  that appear only under load on one host architecture, so it is a documented
  per-frontend responsibility with its own test suite (§12).

#### Safe points and stop-the-world

TLB shootdown, memory-topology change, snapshot, reset, and single-step all
require every CPU thread to be quiescent. The protocol is a **generation counter
plus a per-CPU exit flag checked at translation-block boundaries** — never a
host signal, because wasm has none and signals are miserable on Windows.
A CPU that must stop unwinds to the scheduler at the next block edge; the
requester waits on the pool's barrier.

#### Locking discipline

- **The re-entrancy contract, which replaces the naive "never hold a lock"
  rule.** That rule was unimplementable: an MMIO write to a DMA controller's GO
  register *must* issue reads while the handler is running, and a PCI config
  write that moves a BAR remaps memory from inside the device's own write path.
  Forbidding outward calls under a lock forbids the phase-3 machine.

  The contract instead: a device mutates its own state inside a **short critical
  section that must be released before any outward call**. Anything outward — a
  DMA burst, a wire change, a remap, a call into a sibling — happens after the
  release, or is pushed onto the handler's **deferred-action queue** and run by
  the caller once the handler returns. The queue preserves ordering, is drained
  before the access completes, and makes re-entrancy explicit instead of
  accidental. A device that re-enters itself through it gets a diagnosable
  error, not a deadlock under `native-std` and a panic under `single`.
- A ranked lock order is documented in `core::sync` and asserted in debug
  builds; hot paths use atomics rather than locks.
- **A `static` is not machine state.** `single` treats an acquisition that would
  block as a deadlock, which is right for a device register and wrong for a
  process-wide table: a `static` is reachable from every thread in the process,
  the test harness's included, so contention on it is legitimate and must be
  waited out. `core::sync::Global` is the lock for that, and a test in
  `core::sync` reads the crate's source to keep `Mutex` and `RwLock` out of
  `static`s. The tables that need it — the character-port, pad-port, SPI-bus,
  power-signal and device-tree registries, and the scanout capture slots — are
  named seams awaiting a host-object table on `RealizeOptions`; `Global` makes
  them sound, not permanent.
- In `deterministic` threading mode, guest CPUs are serialized, but background
  work is still permitted — it just must deliver results through the event queue
  at a virtual time computed from the guest clock, never from the host's.
  Determinism constrains *when results become visible*, not *where work happens*.

---

## 5. The machine description language

The framework's user interface. It must express arbitrary graphs — including
heterogeneous CPUs sharing memory, multiple disjoint address spaces, and
recursive bus fabrics — and it must produce good errors, because most people
will meet rsemu through a syntax error.

**Format:** a purpose-built declarative DSL (`.machine`), hand-parsed with span
tracking, plus a **lossless JSON projection** for tooling. One AST, two
syntaxes: `rsemu convert` round-trips either direction. JSON alone is
rejected — it cannot carry comments, and comments in a machine file are how the
next person learns why a mirror exists.

```
machine "nes" {
  param region = "ntsc"

  # One crystal, so every domain below is exactly related to every other.
  # The literal is rational because the real frequency is not an integer;
  # it affects wall-clock rate only, never the CPU:PPU ratio.
  osc master = 236250000/11 Hz           # 21477272.72… — NTSC colorburst × 6

  space cpubus  { width = 16, unassigned = open-bus }
  space ppubus  { width = 14, unassigned = open-bus }

  object wram "ram" { size = 2K }        # instance `wram`, class `ram`

  object cpu "mos6502" {
    clock  = master / 12                 # PPU advances exactly 3 dots per cycle
    space  = cpubus
    engine = "interp"
  }
  object ppu "nes.ppu" { clock = master / 4, space = ppubus }
  object apu  "nes.apu"  { clock = master / 12 }
  object cart "nes.cart" { space = cpubus }   # the mapper drives an IRQ below

  map cpubus 0x0000 size 0x2000 = mirror(wram)      # 2K mirrored 4×
  map cpubus 0x2000 size 0x2000 = mirror(ppu.regs)
  map cpubus 0x4000 size 0x0020 = apu.regs

  wire ppu.nmi   -> cpu.nmi
  wire apu.irq   -> cpu.irq
  wire cart.irq  -> cpu.irq                          # wired-OR: see §4.3
}
```

> This example did not resolve until the resolver was written against it. It had
> `object ram "wram"` — instance `ram`, class `wram` — and then `mirror(wram)`,
> which names the *class*; and it wired `cart.irq` without ever declaring a
> cartridge. Both are fixed above and both are pinned by golden tests in
> `src/machine/tests.rs`, so the document cannot drift from the grammar again.
> A worked example nobody has executed is a plausible-looking guess.

Required language features, all driven by "any remotely possible configuration":

- **`param`** with defaults and CLI/env override (`rsemu run nes.machine -p ram=4M`).
- **`include`** with a search path, so `pc-q35.machine` can pull in
  `pci-common.machine`. A build's own `machines/` are on that path for every
  host, wasm included.
- **`extends`** — `machine "seedsigner" extends "raspi0" { … }` is the base
  board's body plus the add-on's, so a board with a HAT or a shield is not a
  second copy of the board. A board that lacks one of the base's parts, or
  has another in its place, says so with **`drop object atecc`** (the object,
  every wire to it and every map onto it) or **`replace object oled "class" {
  … }`** (redefined where it stands, the base's wiring kept). Both act on
  what precedes them and refuse a name nothing there declares.
- **`threading`** and **`quantum`** — the two scheduler facts a board may
  state, each a default that the run overrides: `threading parallel` says
  its processors are genuinely concurrent, and `quantum = 20us` how finely
  their turns must interleave for its chips to keep up with each other
  (`RealizeOptions::quantum` outranks the file, which outranks
  `SchedulerConfig::quantum`).
- **`template`** — parameterized reusable subsystems, instantiated N times.
  This is how you get four identical CPU complexes, or two PCI segments.
- **Loops / indexed instantiation** for `for i in 0..4 { object cpu$i … }`.
- **Explicit edges.** Memory maps and wires are *statements*, not properties
  buried inside objects. The graph must be readable by scanning the file.
- **Multiple address spaces and multiple CPUs of different classes** sharing
  regions — the motivating case, and therefore a test fixture from day one
  (`machines/tests/heterogeneous.machine`: a 6502 and a RISC-V core sharing one
  RAM region through two spaces with different endianness).

**Pipeline:** lex → parse (spans preserved) → resolve (names, links, params,
includes; detect cycles) → validate (does this device class exist? does it take
this property? is this bus type compatible?) → realize (construct, wire, map) →
run. Errors carry file:line:col and a caret, always.

---

## 6. CPU cores

Each core is a feature. The order below is chosen so that each one proves a
*new mechanism* in the framework rather than adding another opcode table.

| Core | Proves | Phase |
| --- | --- | --- |
| **MOS 6502** (+ illegal opcodes, 2A03 variant) | Cycle-accurate interpretation, bus timing, the whole core is exercised end to end | 3 |
| **SM83** (Game Boy) and **Z80** | That the framework is not 6502-shaped; different interrupt model, I/O space | 4 |
| **RISC-V rv64gc** (+ rv32) | MMU + software TLB, privilege levels, atomics, FPU, and the IR/JIT path. Smallest ISA that boots real Linux | 5 |
| **x86**: i386 → x86-64 (real/protected/long mode, SSE) | The hard one: segmentation, variable-length decode, self-modifying code, paging quirks | 6 |
| **ARM**: ARMv7-A, ARMv8-A AArch64 | Second major JIT frontend; validates IR generality | 6–8 |
| **ARMv6Z** (ARM1176JZF-S) | Additive over v5TE: media SIMD, LDREX/STREX, VMSAv6, TrustZone. Raspberry Pi 1 / Zero; see §6.1 | planned |
| **ARMv7E-M** (Cortex-M4/M7) | Thumb-2 only, a wholly different exception model; see §6.1 | planned |
| Later: 68000, MIPS, PowerPC, SuperH, 8080, 65816, V850 | Breadth; each is a weekend once the IR is stable | post-8 |

### 6.1 ARM: one module or several?

**ARMv7E-M gets its own core rather than being a variant of the existing
one** — a different answer from the one the 6502 got, for a reason worth
stating. (It lives at `arm/v7m/`, inside the family module; an earlier revision
of this section put it at `src/cpu/armv7m/`, outside it. Inside is right: they
are two cores of one family and will share `common/`.)

The 6502's three parts share one architectural model: NMOS, RP2A03 and W65C02S
differ in about a tenth of the instruction table and in nothing else, so
`Variant` as a construction property was right and one table macro serves all
three. ARMv5TE and ARMv7E-M do not share a model:

| | ARMv5TE | ARMv7E-M |
| --- | --- | --- |
| A32 (ARM state) | the bulk of the core | **does not exist** |
| T32 (32-bit Thumb-2) | does not exist | the bulk of the core |
| Conditional execution | a field in every A32 instruction | `IT` blocks |
| Privilege / modes | seven modes, banked registers, SPSR | Handler/Thread, MSP/PSP, no banking |
| Exception entry | mode switch, banked LR, vector *instructions* | automatic register stacking, `EXC_RETURN`, vector *addresses* |
| Interrupt controller | external, whatever the SoC provides | NVIC, architecturally specified |
| System registers | CP15 coprocessor | memory-mapped SCB / SysTick / MPU |

A `Variant` flag across that is `#[cfg]` wearing a different hat: nearly every
function would branch on it, and a Cortex-M build would link ~1,900 lines of A32
decode it can never execute. That breaks the crate-shape rule (§3) directly — a
NES build links a 6502 and nothing else, and a Cortex-M build should link no
ARM state.

**The target layout.** `arm/` becomes the family, and the cut is **by profile,
not by version**:

```
src/cpu/arm/
  mod.rs       — family types and re-exports; always compiles, links nothing
  common/      — shifter, flag rules, DSP semantics, Thumb-1        (LATER)
  aprofile/    — A32 + Thumb, banked modes, CP15, an MMU        DONE (v5TE)
                 Arch::{V5TE, V6, V6Z, V7A}                  (cpu-arm-aprofile)
  v7m/         — Thumb-2 only, Handler/Thread, NVIC              (cpu-arm-v7m)
```

The move happened: `arm/` is now the family module, always compiled and linking
nothing, with the ARMv5TE core under `aprofile/` behind `cpu-arm-aprofile`. No
compatibility re-exports were left at the old `cpu::arm::*` paths — the crate is
0.0.x, and `release-plz.toml` already sets `semver_check = false`.

An earlier revision of this section put ARMv5TE in a `v5te/` directory. That was
wrong the moment ARMv6 entered the plan, and the correction is worth recording
rather than quietly applying: **ARMv6 is additive over ARMv5TE, while ARMv7E-M
is a different machine.** Counting major areas, v6 shares all ten of v5TE's —
A32 plus Thumb, seven banked modes, CPSR/SPSR, CP15, the exception model, the
shifter, the DSP extensions, the multiply family, `LDM`/`STM` with the S-bit,
condition codes on every instruction — and adds ten of its own. v7E-M shares
none of those first ten.

So v5TE, v6, v6Z and later v7-A belong in **one core with an `Arch`
construction property**, exactly as the 6502's three parts do, because the
alternative is three near-copies drifting apart. A directory named `v5te/` that
also implements v6 and v7-A would be lying, so the directory is named for the
profile.

**ARM1176JZF-S (ARMv6Z)** is the concrete target, and the ten additions are:
the SIMD media instructions (`UADD8`, `SADD16`, `USAT`/`SSAT`, `SEL`, `PKHBT`/
`PKHTB`, `USAD8`), `REV`/`REV16`/`REVSH` and the extend-with-rotate family,
`LDREX`/`STREX` (with the v6K byte/halfword/doubleword forms and `CLREX`),
`CPS` and `SETEND`, architectural unaligned access under `SCTLR.U`/`A`, the
**VMSAv6 MMU** — supersections, ASIDs, TEX remap, and a genuinely different
descriptor format from v5's — `WFI`/`WFE`/`SEV`/`YIELD` as real instructions
rather than hints, **TrustZone** (the `Z`: Monitor mode, and secure/non-secure
banking of much of CP15), **VFPv2** (the `F`), and Jazelle (the `J`, trivial on
real silicon and fine to stub as such — say so).

The MMU and TrustZone are the substantial parts; the instruction additions sit
in existing encoding gaps and are mostly mechanical. The natural machine to aim
at is the **Raspberry Pi 1 / Zero (BCM2835)** — a PL011 UART, the system timer,
the mailbox and GPIO — which is to ARMv6 what `virt` is to RISC-V: a real board
with real firmware to boot rather than a synthetic one.

**Conformance.** No `SingleStepTests` corpus for ARMv6 either, so the same three
substitutes as §6.1's v7-M discussion apply, with one addition that is stronger
here: **our own ARMv5TE core is a near-complete oracle**, because v6 is a
superset. Every v5TE instruction must behave identically unless the architecture
says otherwise, and the divergences are enumerable (unaligned access, `SWP`
deprecated in favour of `LDREX`/`STREX`, the CP15 register map). Differential
testing against a core that passes 2,200,000 corpus vectors covers far more of
ARMv6 than it does of ARMv7E-M. The ARM7TDMI corpus also still validates the
shared v4T subset directly.

### 6.1.1 Planning for many variants: an extension lattice, not a version ladder

We will implement a lot of ARM. That changes the design, and the change is worth
stating before the second core lands rather than after the fifth.

**ARM versions are not a linear chain, and `if version >= V6` is a bug.** The
architecture is a lattice of *optional extensions* that appear, become
mandatory, and occasionally disappear along paths that do not nest:

- **Thumb (T)** is optional in v4, mandatory from v6.
- **DSP (E)** arrives in v5TE, but plain ARMv5 (ARM9TDMI) does not have it —
  so a v5 part can lack what an earlier-numbered part with an extension has.
- **Jazelle (J)**, **Security/TrustZone (Z)**, **VFP (F)**, **NEON**,
  **hardware divide**, **LPAE**, **Virtualization (H)** and **multiprocessing
  (MP)** are each independently present or absent within a single version.
  ARM1176JZF-S has Z and VFPv2; ARM1136J-S has neither, and both are ARMv6.
- **Thumb-2** appears in v6T2 — *after* v6 and v6K, which lack it.
- The **M profile** has Thumb-2 but no A32 at all, so it is not "v7 minus
  things"; it is a different branch of the lattice entirely.

Encoding a lattice as an ordered enum forces every decode site to hard-code the
part number it was thinking of, and the bug surfaces as an instruction that
silently exists on a core that never had it. So:

```rust
pub struct Arch {
    profile: Profile,        // A | R | M
    version: Version,        // V4, V4T, V5TE, V6, V6K, V6T2, V7, V8 …
    ext:     Extensions,     // independently selectable, below
    mem:     MemModel,       // None | VMSAv5 | VMSAv6 | VMSAv7{lpae} | PMSA{v6,v7,v8}
}

pub struct Extensions {
    pub thumb: bool, pub thumb2: bool, pub dsp: bool, pub media: bool,
    pub jazelle: bool, pub security: bool, pub virt: bool,
    pub vfp: Option<VfpVersion>, pub neon: bool,
    pub idiv_thumb: bool, pub idiv_arm: bool, pub mp: bool, pub excl: ExclKind,
}
```

This is not a new idea in this crate: **`cpu/riscv` already does exactly this**,
with a `Config` carrying independently selectable `m`/`a`/`f`/`d`/`c`/`s`/`u`
rather than an "RV64GC or not" flag. ARM's need is stronger, not weaker.

**Named presets are the public surface.** Nobody should assemble an
`Extensions` by hand to get a real chip; the constants carry the part numbers,
and a machine file names one:

```rust
Arch::ARM7TDMI      // v4T:   thumb
Arch::ARM926EJ_S    // v5TE:  thumb dsp jazelle,           VMSAv5
Arch::ARM1136J_S    // v6:    …media,                      VMSAv6
Arch::ARM1176JZF_S  // v6Z:   …security vfp(V2),           VMSAv6   ← Pi 1 / Zero
Arch::CORTEX_A8     // v7-A:  …thumb2 neon vfp(V3) idiv_t, VMSAv7
Arch::CORTEX_R5     // v7-R:  …                            PMSAv7
Arch::CORTEX_M0     // v6-M:  thumb2(subset),              PMSAv6
Arch::CORTEX_M4F    // v7E-M: thumb2 dsp vfp(V4-SP),       PMSAv7
```

Adding a part is then a `const` and its conformance evidence, not a module.
(`CORTEX_M0` exists in that shape: `Arch::V6m` in `cpu/arm/v7m`, behind
`cpu-arm-v6m`, with `CORTEX_M0PLUS` and `SC000` beside it and decode gated
per encoding to the v6-M subset; `SC300` is `CORTEX_M3` with its own `CPUID`
and `VTOR` width, and needed nothing else.)

**Decode is gated per entry, not per core.** §6's rule is that instruction
tables are generated from a declarative description in the same file; each entry
gains a *requirement* — the extension set it needs — and the generator emits a
table filtered against the configured `Arch` at construction time. An
instruction that is absent must trap as UNDEFINED, exactly as the silicon does;
"we decoded it anyway because the core supports v7" is a conformance failure and
also the way real guests probe for features. Because the requirement lives
beside the semantics, adding an extension cannot silently light it up on parts
that never had it, and the disassembler the same generator emits stays honest
about which core it is disassembling for.

**Cargo features and `Arch` are both wanted, and they are not alternatives.**
The obvious simplification is to make each extension a Cargo feature and let
`cpu-arm-v6z` be a meta-feature depending on the pieces. That is right for one
of the two jobs and cannot do the other, so we do both, layered:

| | decides | selected by | when |
|---|---|---|---|
| Cargo feature | what is **compiled** | the downstream crate | build |
| `Arch` / `Extensions` | what an **instance** does | the `.machine` file | construction |

Features cannot do the instance job, for two reasons that bite immediately.
**Cargo features are additive and unified**: if anything in the dependency graph
turns on `arm-thumb2`, it is on for the whole compilation, so a `#[cfg]` around
Thumb-2 decode would light it up on an ARM926EJ-S that never had it — precisely
the mis-decode 6.1.1 exists to prevent. And §2 promises heterogeneous machines
(*"multiple different CPUs sharing the same memory"*): an ARM1176JZF-S beside a
Cortex-A8 is one binary that must decode two different instruction sets, which a
compile-time switch cannot express at all.

What features *do* buy is the thing §3 actually promises — a NES build links a
6502 and nothing else. A build that only ever runs an ARM7TDMI should not carry
the VMSAv7 LPAE walker, NEON, or the TrustZone banking, and that is a code-size
question with a compile-time answer. So the extensions become features, and the
parts become meta-features in exactly the shape suggested:

```toml
arm-thumb   = []                     # T: the 16-bit encodings
arm-dsp     = []                     # E: saturating and packed-multiply
arm-media   = ["arm-dsp"]            # v6 SIMD, REV/extend, SEL, saturation
arm-security = []                    # Z: Monitor mode, CP15 banking
arm-vfp2    = ["soft-float"]         # F: the VFPv2 register file
arm-vmsav6  = []                     # supersections, ASIDs, TEX remap

# parts, as meta-features
cpu-arm-v5te = ["cpu-arm-aprofile", "arm-thumb", "arm-dsp", "arm-vmsav5"]
cpu-arm-v6z  = ["cpu-arm-v6", "arm-security", "arm-vfp2"]
```

The two layers are joined by one rule: **a preset whose features were not
compiled in fails at `new`, with an error naming the missing feature.** Not a
silent downgrade, and not a core that quietly lacks instructions — `new`
validates and `realize` acts (§4.4), and "this binary has no VFP" is exactly a
`new` failure. `Extensions` itself stays **total and un-`cfg`'d**: the fields
exist in every build so `Arch` is one type with one shape, and a downstream
crate can name `Arch::ARM1176JZF_S` portably and get a build error or a
construction error rather than a struct that changes fields underneath it. This
is what `cpu/riscv` already does — its `Extensions` has no `cfg` on any field.

CI's feature sweep gains the job of proving the meta-features are honest: every
`cpu-arm-*` preset must build alone, and each must construct its own `Arch`.

**Where the profiles split.** Extensions handle variation *within* a profile.
The A/R and M profiles differ in the parts an extension flag cannot express —
register banking versus a stack-pointer pair, CP15 versus a memory-mapped SCB,
CPSR versus xPSR, an eight-entry vector table versus a relocatable NVIC vector
array — so those stay separate cores (`aprofile/`, `v7m/`) sharing `common/`.
A/R and M is one boundary, and one is the number we should be prepared to
defend; a third appears only if AArch64 lands, which shares even less.

**The order to build in**, each step reusing the last rather than copying it:
v5TE (done) → v6/v6K → v6Z (ARM1176JZF-S, the Raspberry Pi target) → v6T2 and
v7-A. VFP and NEON ride on §9.1's soft-float, which already exists for RISC-V's
`f`/`d` and is the reason none of this needs a host FPU.

**What is genuinely shared, and when to factor it.** The barrel shifter and its
flag rules, the DSP (E) semantics (`QADD`, `SMLAxy`, `SMUAD`, the SIMD
add/sub family), and the 16-bit Thumb-1 encodings, which ARMv7-M inherits
almost wholesale. Perhaps a third of the work.

**Do not extract that up front.** Factoring shared code out of one
implementation, before the second exists to disagree with it, is guessing at
the seam — and the guess is usually wrong in the direction that hurts. Build
`v7m/` standalone, let the duplication become real and visible, then extract
against two working consumers. The cost of waiting is some duplicated
arithmetic for one release; the cost of guessing is an abstraction both cores
have to fight.

**Conformance is the open problem.** There is no `SingleStepTests` corpus for
ARMv7-M, and Arm's own architecture validation suite is not public — so the
approach that produced trustworthy numbers for the other five cores is
unavailable. Three substitutes, in descending order of what they prove:

1. **Differential against our own ARMv5TE core on the shared Thumb-1 subset.**
   That core passes 2,200,000 corpus vectors, which makes it a real oracle for
   the overlap rather than a peer opinion. This is the one worth building.
2. **Built test binaries.** `clang` targets `thumbv7em-none-eabi` directly, so a
   corpus can be assembled the way `riscv-tests` is — a small ELF per feature
   signalling pass or fail. Covers T32 and the exception model, which (1) cannot.
3. **Real firmware.** Booting a CMSIS or Zephyr image proves integration, not
   correctness, but it finds the things unit tests never do.

Absent (1) and (2), an ARMv7E-M core would be self-validated, and §0 is explicit
that a core with no suite is untested rather than done. Plan for the corpus
before the core.


Every core provides both an **interpreter** and (from phase 5 onward) an **IR
frontend**, and the two are differentially tested against each other forever.

---

## 7. Buses and devices

Generic `Bus` trait (attach/detach, enumeration, address routing, hotplug),
with concrete fabrics as features:

- **PCI / PCIe** — config space, BAR sizing and mapping into address spaces,
  capabilities, MSI/MSI-X, bridges, multiple segments, SR-IOV later. PCI is the
  hardest test of the region-priority model; if BARs map cleanly, the memory
  design is right.
- **USB** — host controller ↔ device model, endpoints, transfer queues; UHCI,
  EHCI, xHCI; HID, mass storage, hub, serial, audio. Optionally bridged to real
  hardware via the existing `usbmagic` work.
- **Low-speed fabrics** — I2C/SMBus, SPI, 1-Wire, GPIO controllers, MDIO.
- **Storage transports** — IDE/ATA, AHCI, NVMe, SCSI, SD/MMC, virtio-blk.
- **virtio** — transport-agnostic core (virtqueues, feature negotiation) with
  PCI and MMIO transports: blk, net, rng, console, balloon, gpu, 9p/fs.
- **Interrupt controllers, timers, RTC, DMA controllers, UARTs** — the
  unglamorous majority.

### 7.1 Storage

**Largely solved by [`fstool`](https://github.com/KarpelesLab/fstool).** It
already provides the `BlockDevice` trait (`Read + Write + Seek + Send`), file /
memory / sliced backends, **qcow2**, DMG, MBR/GPT/APM partition tables, and
read-write implementations of ext2/3/4, FAT12/16/32, exFAT, NTFS, XFS, HFS+,
F2FS, littlefs, SquashFS and ISO9660. Emulated storage controllers sit directly
on `fstool::BlockDevice` rather than on a parallel rsemu invention.

**Landed:** `dev/blk` (feature `dev-blk`), the adapter between
`fstool::BlockDevice` and a drive's storage. `dev::medium::Medium` is the
seam — `RamStore` on the `no_std` side, `dev::blk::Image` on the `std` side —
so an ATA drive is a host file with no change to any machine description or host
adapter, and sparse raw, qcow2, DMG, DiskCopy 4.2 and LUKS all work through
`fstool`'s own backends. A file-backed drive **references** its image in a
machine snapshot (flushing it first) rather than copying it; `capture` and
`refuse` are the other two policies and the choice is explicit.

**All three storage devices are on that seam.** `nvme.controller`'s namespace
and `virtio.blk`'s disk are `Medium`s too, so `--drive nvme0=disk.qcow2` and
`--drive disk=root.qcow2` mean what `--drive hd0=disk.qcow2` means, and
`riscv-virt` boots Linux off a qcow2 that stays on disk. The seam has a home of
its own: `src/dev/medium.rs`, feature `dev-medium`, which `dev-ata-disk`,
`dev-nvme`, `dev-virtio` and `dev-blk` each depend on. It used to live under
`dev/ata` because ATA wanted it first, and a `riscv-virt` build linked a whole
ATA command set to name a trait — which is not what §3's crate-shape rule asks
for.

What rsemu adds on top: the remaining image formats (`vmdk`, `vhdx`, `vdi`) —
which are new `BlockDevice` backends and so belong beside the ones they sit next
to, in `fstool`, not layered over them in rsemu — copy-on-write overlays and
image snapshots tied to machine snapshots (§4.5), discard/TRIM, and a write-back
cache whose flush contract survives snapshotting.

What this buys the user directly: `rsemu run --disk-from-dir ./rootfs` builds a
bootable image on the fly; the monitor can inspect and edit a guest disk without
booting it; and CI fixtures generate their own FAT/ext4 boot media with no
external tools and no `mkfs`. `fstool`'s `crash_inject` block device also gives
guest-filesystem robustness testing for free.

### 7.2 Networking

**Largely solved by `pktkit`** — but not in the shape this section originally
claimed, and the correction is a determinism one rather than a taste one.

It said every emulated NIC *is* a `pktkit::L2Device`. It cannot be. `L2Device`
delivers a received frame by **calling a handler** the moment the frame exists,
on whatever host thread produced it, and at that instant the machine has no
defined position in virtual time. A NIC that accepted a frame there would put it
in the guest's receive ring at a different guest cycle on every run — the
non-deterministic input §0 forbids, and one that would make the state hash of
any machine with a NIC worthless.

So the seam is `dev::net::link::NetLink`, and receive is a **pull**: an arriving
frame is queued against a *virtual tick* and the NIC takes it out at a tick the
scheduler chose (the NIC is a lazy device, so that tick is exact rather than a
quantum boundary). A `pktkit::L2Device` is then one implementation of that seam
— `dev::net::pktkit::PktkitLink` is itself an `L2Device`, so it plugs straight
into an `L2Hub`, a `connect_l2` cable, slirp behind an `L2Adapter`, TUN/TAP or a
tunnel, with no rsemu-side code. Everything the section promised is still free;
what is not free is the *direction of control*. Nothing under `dev/net/` parses
a packet: that is `pktkit`'s job and duplicating it is forbidden.

Two smaller corrections fall out. Only the bridge file needs `std`, so §0's
`dev/net/*` exception is one file wide rather than a subtree. And `pktkit`'s
`L2Hub` ages its MAC table on `Instant::now`, as `L2Adapter`'s ARP and NDP
caches do — not reachable from inside the scheduler, but a topology that depends
on an aged-out entry is one whose recording is its only reproducible artefact.

Landed: the seam, `NetPort` (the deterministic in-memory backend, with
loopback), an **NE2000** card written from the DP8390D data sheet, the `pktkit`
bridge, and `ne2k-mini` — a Z80 board whose firmware is a real driver. A port's
arrivals are a §4.5 record/replay **channel** (`netdev:net0`) rather than a
private `(tick, frame)` log: the port kept its own until the general seam
landed, and now registers with it instead.

---

## 8. Host-facing layer (`host/`, std only)

- **Display** — a framebuffer/scanout abstraction; guest surface → host window.
  Backends: raw framebuffer, X11/Wayland (reusing `x11anywhere` protocol work),
  Win32, macOS, plus headless PNG capture for CI.
- **Remote display** — a built-in **VNC** server (and later SPICE, given the
  existing `spice` / `shells-spice` work). This is the highest-value frontend:
  it costs no GUI dependencies, works over the network, and doubles as the CI
  screenshot mechanism.
- **Audio** — mixer with resampling and a virtual-time-anchored clock; backends
  ALSA/PulseAudio/CoreAudio/WASAPI via raw syscalls where possible.
- **Input** — keyboard/mouse/gamepad with guest-scancode translation tables.
- **Console/monitor** — **built**, as a line-oriented console rather than a
  TUI: `rsemu monitor <machine>`, or `run --mon`. The device tree and one
  device's whole current state, the memory map, every clock domain's rate and
  position, the wire graph, the scheduler's queue, guest memory read and written
  through `MemAttrs::debug`, snapshots, `rewind` over a `Timeline`, the
  `--trace` counters live, and `media`/`insert`/`eject` over every removable
  drive on the board. `docs/system/monitor.md`.
  A `noroi` TUI over the same command engine is what is still outstanding, and
  the blocker is not design: **`noroi` is not published on crates.io** and a
  repository dependency makes a published crate unpublishable (§14). So
  `host::monitor::Monitor::execute` takes a line and returns text plus a flow,
  and a full-screen frontend is additive behind a second feature the day the
  crate ships to the registry. Not yet: breakpoints (the gdbstub has them, and a
  monitor breakpoint would make `run` stop being additive) and disassembly (the
  generator that §4.6 promises emits it is not wired into either frontend).
  Media *is* now here: `dev::medium::Removable`, published as
  `ExportId::REMOVABLE_MEDIA`, is the `Device`-level seam the first version
  lacked — `MediumSlot` stays the construct-time hand-off it always was, and
  the door beside it stays open for as long as the machine runs.
- **gdbstub** — the GDB remote serial protocol over TCP: registers, memory,
  breakpoints/watchpoints, multi-CPU as threads, `qXfer` target descriptions.
  Debugging a guest kernel is a headline feature, not a nicety.

---

## 9. The translation IR and JIT

The performance story. Design it once, correctly; every guest and every host
pays for mistakes here.

**IR shape** — deliberately small and low-level: ~60 architecture-neutral ops
over typed temporaries (`i32 i64 i128 f32 f64 v128`), SSA within a translation
block, helper calls for anything messy (rare instructions, MMIO, exceptions).
The op set is chosen so that the *common* case of every target ISA lowers to one
or two host instructions, and everything else becomes a helper call rather than
a new op. Design it from the ISA manuals of the guests and hosts we target
(§1) — the op list below is derived from what those instruction sets actually
need, and it is short because breadth belongs in helpers.

- Data: `mov ext trunc bswap deposit extract`
- Arith: `add sub mul div rem neg`, `add2 sub2 mulu2 muls2` (carry chains)
- Logic/shift: `and or xor not andc orc eqv nand nor shl shr sar rotl rotr`
- Bit: `clz ctz popcount`
- Compare/branch: `setcond movcond brcond`
- Memory: `ld st` carrying a `MemOp { size, sign, endianness, alignment, index }`
- Atomics: `cmpxchg fetch_{add,and,or,xor} xchg`, plus fence
- Control: `goto_tb exit_tb lookup_and_goto call_helper`
- SSA glue: `phi` (required — superblocks span branches)
- Vector ops added with the ARM/x86 SIMD work, not before

**Precise exceptions, designed in before a line of the IR is written.** This is
the part that eats binary-translation projects, and it constrains the op set,
the register allocator, and block layout — so it cannot be retrofitted. When a
load faults halfway through a translated block, the guest must observe *exactly*
the architectural state its ISA specifies at that instruction: the right PC, the
right registers, and nothing from instructions that had not yet retired.

The design: the IR carries an explicit **`insn_start` marker** at every guest
instruction boundary, recording the guest PC and the live guest-register→
temporary mapping at that point. The register allocator emits a compact
side-table per translation block keyed by host code offset. On a fault, the
runtime looks up the offset, materializes the architectural state from the
recorded mapping, and delivers the exception at the correct guest PC.

Two policies follow and must be stated per architecture, because they differ:
whether a faulting instruction **restarts** or **resumes** (`rep movsb`, ARM
`LDM`, and a misaligned store spanning a page boundary where only the second
half faults are the cases that decide it), and whether stores are permitted to
retire before an instruction is known to complete. Getting the second wrong
gives a guest torn memory that no real CPU would produce.

**Floating point is helper calls in tier 1, and that is a decision, not an
omission.** The `f32`/`f64` temporaries exist so the IR can *carry* FP values;
the arithmetic goes through helpers into the soft-float implementation (§9.1).
Native FP instruction selection is a tier-2 optimization, available only where
the host can be proven bit-identical to the guest — which is rarer than it
sounds.

**Pipeline.** Guest ISA → frontend lifter → IR → passes (constant folding, copy
propagation, dead-code elimination, liveness, memory-op fusion) → register
allocation (linear scan) → host backend.

**Backends.** `x86_64` first (the dev machine), then `aarch64` and `riscv64`,
then **`wasm`** (§11.4) for the browser, plus a **portable IR interpreter
backend** so an unsupported host degrades in speed rather than failing to run.
Native code buffers are W^X: `mmap` RW → emit → `mprotect` RX, via raw syscalls,
no libc — the `purestd`/`kataan::jit` pattern. The wasm backend has no such
buffer; it emits a module and instantiates it, which is why it is the one
backend with no `unsafe` in it (§11.4).

**Compilation runs off the emulation thread.** Translation is submitted to the
`core::sync` task pool (§4.7) while the interpreter keeps executing the same
block; the compiled entry is published with a single atomic store. This is the
cheapest large win in the whole JIT and it is only available if the core was
`Send + Sync` from the start — which is the argument for §4.7 landing in
phase 1.

### 9.1 Soft-float — a named deliverable, not an assumption

`ROADMAP.md` §0 claims bit-identical state hashes across hosts and in a browser.
**Guest floating point executed on host floating point does not deliver that**,
and the plan previously assumed it away. x86 and AArch64 differ in NaN payload
propagation and in default flush-to-zero behaviour; wasm canonicalizes NaNs;
and x87's 80-bit extended precision — which DOS and Win9x guests need — exists
on no other host at all.

So cross-host determinism requires a **software IEEE-754 implementation**:
binary32/binary64 with all four rounding modes, correct subnormal handling,
sticky exception flags (`MXCSR`/`FPSR`/`fcsr` semantics per guest), NaN payload
propagation rules, and — for phase 7 — an x87 80-bit extended path with its
own precision-control quirks.

This is a multi-week subproject that phases 6 and 7 both depend on, and no
sibling crate provides it: `puremp` is MPFR-class arbitrary precision with
caller-chosen precision and *no* fixed binary32/64 format, no bounded exponent,
and no IEEE-754 status flags — it cannot emulate a guest FPU. It is scheduled
in phase 6 alongside the RISC-V `F`/`D` extensions, which are its first
consumer.

A host-FP fast path may exist for interactive use where reproducibility is not
required. It is a flag, it is off in deterministic mode, and it is off in CI.

**The mechanisms that actually produce speed** (all in phase 6–9):

1. **Software TLB** — per-CPU, direct-mapped (4096 entries), split by access
   type, entry = `{ guest page tag, host addend | IO slot }`. The fast path is
   inlined into generated code: mask, compare, add, load. Everything else about
   the JIT is secondary to this.
2. **Translation block cache** keyed by `(guest PC, relevant CPU flags)`, with
   **block chaining** (patch the exit jump directly to the successor).
3. **Self-modifying code** — page dirty bitmap; a guest write into a page with
   translations invalidates them. x86 makes this mandatory.
4. **Superblocks / traces** — merge across direct branches, keep guest registers
   in host registers across block boundaries within a trace.
5. **Tier 2, feedback-driven** — hot loops get a second compile with better
   allocation and specialization on observed values. Mirrors the tiering already
   proven in `kataan`.
6. **parallel translation** — parallel translated execution with a correct memory model
   (atomics lowered to host atomics, cross-CPU TLB shootdown).

---

## 10. Hardware acceleration

Two distinct meanings, both in scope, tracked separately.

**Virtualization accel** — run guest code natively when guest ISA == host ISA:

- **KVM** (Linux) — reachable with raw `ioctl` syscalls only, so it fits the
  no-foreign-code rule exactly. The syscalls are made by `oscall` (§14), whose
  Linux backend is exactly that. The primary target: `/dev/kvm`, vCPU fd, the
  `kvm_run` shared page, MMIO/PIO exits routed back into the address-space
  layer, irqfd/ioeventfd, dirty-log-based live snapshot.
- **Hypervisor.framework** (macOS) and **WHPX** (Windows) — both require
  linking a system library, which *breaks the pure-Rust rule*. Ship them as
  explicitly-marked opt-in features and say so in the README rather than
  quietly compromising the charter.
- The accel backend is a `Cpu` implementation like any other, so a config can
  mix an accelerated x86 CPU with an interpreted co-processor in one machine.

**Host GPU acceleration** — scanout upload, scaling and shader filters for
display; later a virtio-gpu/virgl path so guest 3D reaches host 3D. Kept behind
a hard interface boundary; it must never become a build requirement.

---

## 11. Execution targets: native and WebAssembly

rsemu runs natively **and in a browser**. The browser is not a stunt target: it
is the distribution mechanism that needs no install, the demo that makes the
project legible, and — because it removes `mmap`, OS threads, signals and the
monotonic clock all at once — the constraint that keeps the core honest. The
sibling [`fstool`](https://github.com/KarpelesLab/fstool) already ships this way
(a full disk/filesystem toolchain running client-side at
`karpeleslab.github.io/fstool/`), so the pattern is proven in-house.

**Every target below is built in CI from phase 0.** A target that is not built
every commit is a target that does not work; wasm rots faster than anything else.

| Target | Threads | Execution engine | Time source | Storage |
| --- | --- | --- | --- | --- |
| `x86_64` / `aarch64` / `riscv64` Linux, macOS, Windows | `native-std` or `native-raw` | native JIT + KVM/HVF/WHPX | monotonic clock | host files |
| `*-linux-fullrust` (libc-free) | `native-raw` | native JIT, KVM | raw `clock_gettime` | raw syscalls |
| `wasm32-wasip1-threads` | `wasm-atomics`, with `--features wasm-threads` | wasm JIT or IR interpreter | WASI clock | WASI fs |
| `wasm32-unknown-unknown` **+ threads** ⚠️ **nightly** | `wasm-atomics` (Web Workers), with `--features wasm-threads` | **wasm JIT** or IR interpreter | `performance.now()` import | in-memory / IndexedDB / File System Access |
| `wasm32-unknown-unknown`, no threads | `single` | wasm JIT or IR interpreter | `performance.now()` import | same |
| `wasm32-wasip1` | `single` — the target has no `wasi:thread-spawn`, and `std::thread::spawn` returns `Unsupported` rather than panicking, which is what the `wasm-threads` tripwire asks | wasm JIT or IR interpreter | WASI `clock_time_get` | WASI preview-1 fs |
| bare metal `no_std` | `single` | IR interpreter | board timer | none |

### 11.1 The one nightly job, and why

**Threaded `wasm32-unknown-unknown` cannot be built on stable**, and this was
verified rather than assumed. Shared linear memory requires `core`/`alloc`/`std`
compiled with `+atomics,+bulk-memory`; the precompiled std that ships with the
target is not, so the link fails:

```
rust-lld: error: --shared-memory is disallowed by std-….rcgu.o
          because it was not compiled with 'atomics' or 'bulk-memory' features.
```

Rebuilding std needs `-Z build-std`, which is nightly-only. So §0's "stable
toolchain" and "threaded browser from phase 0" cannot both hold unqualified, and
the resolution is explicit rather than discovered on day one:

- **`wasm32-wasip1-threads` is the primary threaded wasm target.** It ships a
  precompiled atomics-enabled std and builds on stable, so this is what CI gates
  on — `scripts/check.sh wasm-threads`, under wasmer, about 2400 tests.
- **The threaded wasm build has to declare itself, because stable cannot tell.**
  This line used to say the target "exercises every line of the `wasm-atomics`
  sync backend", and both halves were wrong until the stage above actually ran.
  There is no `wasm-atomics` module: on a threaded wasm target `std::sync`
  lowers to `memory.atomic.wait32`/`notify` and `std::thread` to
  `wasi:thread-spawn`, so `core::sync`'s `native-std` backend *is* what the
  table calls `wasm-atomics`, and a second module would have reimplemented
  std's futex to reach the same instructions. And nothing was exercised,
  because `core::sync` selected `single` for every `target_family = "wasm"`
  build: the pool had no workers and a contended `Mutex` panicked rather than
  waiting, which is two emulated cores killing a browser page. `wasm32-wasip1`
  and `wasm32-wasip1-threads` are `cfg`-identical on stable (`target_feature =
  "atomics"` is unstable and never emitted; `target_has_atomic = "ptr"` holds on
  every wasm32 target), so the threaded configuration is declared by the
  `wasm-threads` Cargo feature — the same feature the nightly browser job
  below needs, since the threaded and non-threaded browser builds share a
  target triple and no build script could separate them either.
- **The threaded browser job is pinned to a dated nightly**, uses `-Z
  build-std`, and is the *only* nightly in the project. It is allowed to be the
  one job that can break on a toolchain bump.
- **No shipping artifact is built on nightly.** The non-threaded browser build,
  which is the one that must work everywhere anyway (§11.4), is stable.
- If a future stable ships an atomics-enabled `wasm32-unknown-unknown` std, the
  pin is deleted and nothing else changes.

### 11.2 The browser, with threads

Requires cross-origin isolation (COOP/COEP) for `SharedArrayBuffer`. The JS shim
creates the worker pool and the shared `WebAssembly.Memory` up front and hands
both to rsemu — which is exactly why the `sync` seam exposes a pool rather than
`spawn` (§4.7).

- **Emulation never runs on the main thread.** `Atomics.wait` is forbidden
  there, and a blocked main thread freezes the page. The main thread does
  display and input only; it talks to the emulation worker through lock-free
  ring buffers in shared memory.
- Guest RAM lives in the shared linear memory, so worker threads and generated
  code address it with the same offsets they would natively (§4.7).

### 11.3 The browser, without threads

COOP/COEP is often unavailable (a GitHub Pages default, an embedded iframe, a
corporate proxy), so **this configuration must work, not merely compile**: the
`single` backend, the `best-effort` time base, and execution sliced per
`requestAnimationFrame` so the page stays responsive. Guest CPUs are
round-robined cooperatively, which is the same code path the deterministic test
runner uses — it gets exercised constantly rather than only in demos.

### 11.4 The JIT without `mmap`

wasm has no writable-then-executable memory, so the native code path is simply
unavailable. **The JIT emits WebAssembly instead**: IR → wasm bytecode module →
`WebAssembly.Module` (synchronous instantiation is permitted inside a worker) →
dispatched through a function table. This is a real backend alongside `x86_64`
/`aarch64`/`riscv64` (§9), and it is cheap to build precisely because the IR
already exists — a translation block is a wasm function, guest RAM is the shared
linear memory, and helper calls are imports.

**Block chaining is impossible here.** You cannot patch a jump in an
instantiated wasm module, so every block exit returns through a `call_indirect`
dispatcher — which removes the second-largest win in §9's list. Combined with
the instantiation cost below, the realistic expectation is that the wasm backend
wins only on long-running superblocks, and may not win at all. The plan already
says decide with numbers; this is the specific reason to expect the answer might
be "ship the IR interpreter".

Costs to plan for: per-module instantiation overhead makes tiny blocks a loss,
so the wasm backend only tiers up superblocks; module count is bounded with an
LRU eviction of cold code; and the portable IR interpreter is always the
fallback, so a browser with no `WebAssembly.Module` budget still runs.

**Built** — `src/jit/wasm`, `engine = "jit-wasm"`, feature `jit-wasm`, and
`docs/techniques/wasm-jit.md` is the design note. Every clause above was kept
except two, and both changes are argued there rather than here: guest RAM is
reached through an *import* rather than by loading from the imported memory
(the software TLB's answer is what makes a guest-physical address an offset, and
inlining that probe is worth doing only once an embedder can say what the call
it avoids costs); and the `call_indirect` table is the *embedder's* re-entry,
which this build does not use because `jit::dispatch` re-enters in Rust. The
tiering heuristic is deliberately absent: the cost model is written down, and
the input it needs is a number nobody has taken.

Three things about it are worth recording because they were not obvious from
the plan:

* **It needs no `unsafe`, and no host gate.** A module is a byte vector and
  entering one is a safe call, so this backend adds no sanctioned site and
  touches none of the seven; and nothing in it executes host instructions, so
  every file compiles and is tested on every target. It is the only JIT backend
  that does not imply `std`.
* **It skips the register allocator.** wasm functions declare arbitrarily many
  locals and the engine allocates registers for them, so `ir::linear_scan` —
  shared by both native backends — is not used at all. One `i64` local per IR
  temporary, and a write-through to a frame in linear memory for the
  temporaries a boundary names, which is what publishes architectural state.
* **Invalidation is simpler without patchable code, not harder.** A module is
  only reachable through the block cache, so a guest store into its page, a
  topology bump or an eviction from the module table each make it unreachable
  and there is no jump to unpatch.

A **reference executor** — a wasm interpreter over the emitted subset, in safe
Rust — ships with it, so the backend executes everywhere rather than only where
an embedder exists. That is the opposite trade from `jit::arm64`, whose
functional tests run on one runner: `jit-wasm` joins
`tests/riscv_virt_engines.rs`'s state-hash gate on the x86-64 runner that gates
every commit. It is slower than the IR interpreter, by construction, and it is
correctness evidence rather than a speed path. `tests/wasm_jit_v8.rs` hands the
same modules to V8 through `node` where one is available, so the *encoding* is
checked against a real engine and the *semantics* against `ir::Interp`.

**The embedder is built, and the number is in.** `jit::wasm::embed::Embedder`
is the seam a host instantiates modules through; `src/wasm.rs` implements it
for `wasm32-unknown-unknown` over three imports (`rsemu.jit_compile`,
`jit_enter`, `jit_release`) and four exports, and `web/src/jit.js` is the page's
forty lines of wiring. On the same RV64I guest for the same span, one engine,
best of three:

| | native (`jit::wasm::exec`) | in V8 (node 26) |
| --- | --- | --- |
| `interp` | 1064 ms, 1.00× | 922 ms, 1.00× |
| `jit` | 517 ms, 2.06× | 840 ms, 1.10× |
| `jit-host` | 85 ms, 12.50× | — (no `mmap`) |
| `jit-wasm` | 1392 ms, **0.76×** | 613 ms, **1.50×** |

So the paragraph above — *"the realistic expectation is that the wasm backend
wins only on long-running superblocks, and may not win at all"* — is answered:
it wins, per *basic block*, without superblocks and without chaining, by about
half again over the interpreter and by a little over the portable IR backend.
The native column is the same code with a wasm interpreter behind it and is the
floor rather than the backend. `benches/wasm_jit_embedder.rs` and
`web/check.mjs` §1c take the two columns by calling one function, so they
cannot drift into being two workloads with one name.

That is a smaller multiplier than `jit-host`'s 12.5× and it is what the target
costs: no chaining, a return to the dispatcher per block, and every guest
access an import call. The three mechanisms that would move it are written down
in `docs/techniques/wasm-jit.md` and none of them was worth building before
this number existed.

**The determinism gate reaches the browser.** `web/check.mjs` §1c runs that
guest under `engine = "interp"` and `engine = "jit-wasm"` inside node's V8 and
asserts one hash, with the count of blocks entered inside host-compiled modules
beside it — because a hash that matched by falling back to the interpreter
would prove nothing. CI's `wasm` job runs it every commit.

### 11.5 Host imports

Follows `purecrypto`'s browser convention — an embedder-supplied import object,
not a bundled JS runtime: `rsemu.now`, `rsemu.random_get`, `rsemu.compile`
(bytes → module handle), `rsemu.log`. Under WASI the same functions bind to
preview-1 imports instead. Nothing else crosses the boundary.

**One correction, and it matters for §11.4.** The last sentence but one is true
of `rsemu.now` and `rsemu.random_get` — `clock_time_get` and `random_get` — and
**false of `rsemu.compile`**: WASI preview 1 has no interface for compiling or
instantiating a module, and neither does preview 2, where instantiation is a
component-model concern rather than something a command module asks its host
for. There is no preview-1 import to bind to. So the supported embedder for the
wasm JIT is the **browser**, on `wasm32-unknown-unknown`; a `wasm32-wasip1`
build falls back to the portable backend, which is §9's rule and costs nothing
but speed. A particular WASI runtime could supply a non-standard import —
rsemu's side of it is unchanged — but that is a runtime extension, and calling
it WASI support would be a lie. `docs/techniques/wasm-jit.md` has the exact
export and import list an embedder wires.

**Built, for the JIT's half.** `rsemu.jit_compile`, `rsemu.jit_enter` and
`rsemu.jit_release` are what `rsemu.compile` above turned out to be — three
rather than one, because a handle has to be entered and released as well as
minted — and `web/src/jit.js` supplies them. `web/check.mjs` asserts the module
imports **exactly** those three and nothing else, which is the check that keeps
"an embedder-supplied import object, not a bundled JS runtime" true as the
boundary grows. `rsemu.now`, `rsemu.random_get` and `rsemu.log` are still
unbuilt; nothing in the tree reads a host clock from wasm yet.

The four exports going the other way (`rsemu_jit_slot`, `_load`, `_store`,
`_note`) carry **no semantics in JavaScript at all** — every one routes
straight back into `jit::wasm::rt`'s `Thunks`, which is a transcription of
`ir::interp`. That is not tidiness: it is the reason a browser run can be
asserted to hash identically to an interpreted one, because there is one
implementation of the IR's meaning and the browser does not get its own.

### 11.6 What determinism buys here

Virtual time is computed entirely inside the emulator, so a deterministic run
produces the *same state hash in a browser as on a Linux host*. A user can
record a session in the browser demo, attach the trace to a bug report, and it
replays bit-identically under a native debugger. That is a genuinely unusual
property and it falls straight out of §0 — but only if nothing in `core/` ever
reads the host clock (§15).

**`Machine::run_for` is additive**, and that took a real scheduler change.
`tests/run_for_additive.rs` measures it rather than asserting it from theory,
across every workload this build has: one span, two pieces and ten reach the
same state hash.

What it used to do, and why it was wrong, is worth keeping. A round ended at
`min(now + quantum, limit, next_event)`, so an intermediate deadline
**truncated a round** — a scheduling boundary the single span never had — and
`now + quantum` then anchored the next boundary to it, shifting every later one
for the rest of the run. Two effects came out of that, both permanent:

- The round-robin cursor is advanced once per round, so an extra round left a
  *different runnable first* forever. `apple1` (a 6502 and a paced PIA) diverged
  through this alone.
- A truncated round hands every runnable a budget the unsliced run never handed
  out, and then hands out the remainder in a second pass. A runnable that does
  per-call rather than per-tick work is then run twice where it would have run
  once — `riscv-virt`'s 16550 pumps its port once per call, so an extra pass is
  an extra character. `nes-ntsc` and `gameboy` have one runnable each and were
  never affected by either.

The fix is that **a round's end is a function of virtual time and machine state
alone**: an absolute quantum grid counted in nanoseconds from the origin, the
next queued event, or the next event a lazily-advanced device has of its own. A
caller's deadline inside a round does not shorten it — the round does not start,
virtual time moves to the deadline, and the round runs whole when the caller
asks for more. The set of executed rounds is then the same however the run is
sliced, which is the property, not a coincidence of these four workloads.

**The one mode this does not apply to is `accel`**, and it is worth saying why
rather than leaving the exception to be discovered. There a round's end comes
from the host clock rather than from the machine, so the set of executed rounds
depends on how fast the host was and additivity is not on offer at all. Given
that, declining a round would buy nothing and cost everything: virtual time
would move to the caller's deadline with the guest never entered, and a guest
that is not entered is a machine that has stopped. So under `accel` the
deadline bounds the *budgets* and the run loop's own `now < deadline` test —
against a `now` that is the wall — is what honours it.

**What it costs, stated plainly.** A run can return with up to one round of
virtual time elapsed and not yet executed. Nothing is lost — budgets come from
each tree's absolute position, so the next round hands out the ticks — but a
caller whose deadlines are finer than the machine's own boundaries gets its work
in bursts. Two consequences follow. A `run_for` shorter than a scheduling round,
on a board with no periodic device, runs none of it; shorten
`SchedulerConfig::quantum` if that is the shape of the run. And a debugger
cannot use this path at all: stepping one CPU cycle at a time would step over
every breakpoint between here and the round's boundary, so `Machine::step_until`
asks for the fragment explicitly, and is documented as not additive.

This is a genuine three-way trade and only two of the three are available at
once: virtual time landing exactly on the caller's deadline; every tree advanced
exactly to it; and no extra scheduling boundary at an arbitrary instant. The
first two are what a caller means by "run for a second"; the third is
additivity. Cutting the round buys the first two, which is what the code did
before, and it is why the property was missing rather than merely unimplemented.

One thing the test cannot ask for, and this is arithmetic rather than
scheduling: the pieces must sum to the span *exactly*. `GlobalTime` counts 2⁻⁶⁴
seconds and rounds down, so `2 × from_nanos(50 ms)` is one unit short of
`from_nanos(100 ms)` — a different deadline, and `now` is architectural state.
The test therefore splits a span in raw units, so every piece count divides it
exactly.

### 11.7 Deliverable

A static browser demo page — the `fstool` `web/` + GitHub Pages pattern —
shipping from phase 3: load a ROM, play it, take a save state, all client-side
with nothing uploaded.

**Done, and past its own brief.** Seven machines, four of which need no file at
all because the module carries their image — including a PC/AT posting on
rsemu's own BIOS, which a visitor can type at (`rsemu_key`, keysyms into
`host::input`'s set-2 table) and boot a diskette on (`rsemu_stage_media`, a
second media slot bound alongside the firmware). `web/README.md` measures what
each machine costs in bytes and records why the boards that are *not* there are
not; `web/check.mjs` verifies the module, the built site, the ABI and the frame
loop headlessly, and gates the Pages deploy.

---

## 12. Validation

The credibility of the whole project. Each core lands *with* its suite.

| Target | Suite |
| --- | --- |
| 6502 | Tom Harte `SingleStepTests/65x02` (10k vectors/opcode, MIT), `nestest.log` trace diff, blargg `cpu_instrs`/`instr_timing` |
| NES, whole machine | `AccuracyCoin` (MIT, §1) — a *machine* gate, not a CPU one; see the bring-up order below |
| Z80 / SM83 | `zexall`/`zexdoc`, SingleStepTests z80 (MIT), `Gekkio/mooneye-test-suite` acceptance (MIT — **not** `mooneye-gb`, which is the emulator, not the suite), blargg GB suites |
| x86 | `test386.asm`, SingleStepTests 8088/80286/80386, then real-OS boots: FreeDOS → Win 3.11 → Win 95 → Linux → Win XP |
| RISC-V | `riscv-tests`, `riscv-arch-test` against the Sail model, Linux boot on `virt` |
| ARM | SingleStepTests ARM7TDMI, Linux boot on `virt` |
| Framework | Snapshot round-trip identity per device; replay determinism; region-priority/alias unit matrix; DSL parser corpus incl. error-message goldens |
| Threading | Identical state hash under `single` / `native-std` / `wasm-atomics`; safe-point protocol under stress; ranked-lock-order assertions; guest-atomics conformance per frontend (a TSO guest on a weakly-ordered host is the case that finds the bugs) |
| Targets | Every row of §11 built in CI; the browser build runs the machine-level regression suite headlessly under both threaded and non-threaded configurations |
| Cross-cutting | **Differential**: interpreter vs JIT vs accel on randomized instruction streams; **fuzzing** (`fuzz/`) on the DSL parser, disk-image parsers, and every MMIO surface |

**Bring-up order, because AccuracyCoin is last.** It is not a CPU suite: its 67
sections break down roughly as 22 CPU-only, 24 PPU, 10 APU, 7 DMA and 3
controller, and the ones that bite — NMI suppression, sprite-0-hit timing, DMC
DMA bus conflicts, `DMA + $2007`, OAM corruption, open bus — are precisely about
*interaction* between components at exact cycle offsets. None can pass until a
CPU, a PPU, an APU, DMA and a cartridge run together in a realized machine on
correctly-related clock domains.

1. **SingleStepTests 65x02** — pure CPU, no machine. The bring-up gate, and what
   a CPU author iterates against.
2. **`nestest`** — CPU plus a minimal bus, trace-compared. Needs a cartridge, no
   rendering.
3. **AccuracyCoin** — the whole-machine gate, and the real definition of "the NES
   works". Its runner reports per-test results while the machine is still
   incomplete, rather than being all-or-nothing.

Machine-level regression: run a machine deterministically for N virtual seconds
and assert the final state hash plus periodic framebuffer hashes. Cheap, brutal,
catches nearly everything.

---

## 13. Phase plan

Each phase ends in something that **runs and is measured**, and from phase 3
onward in something a person can *use* (§2). No phase is "framework only" —
generic code with no consumer is generic code that is wrong, and a framework
that never becomes an emulator was never validated.

### Phase 0 — Scaffolding
Repo skeleton, `Cargo.toml` feature scaffold, `CLAUDE.md` design rules, CI
(fmt, clippy `-D warnings`, `no_std` build, `--all-features` build, test, and
**a feature-combination sweep** — Rust features are additive-only, so a
`dev-nvme` that silently needs `bus-pci` passes `--all-features` forever and
breaks for the first user who picks a narrow set; CI builds each feature alone
plus a sampled subset),
`LICENSE`, dependency-policy check (`cargo tree` on default features must show
only `rsemu`), and the **full target matrix in CI from the first commit** —
native, `no_std`, `wasm32-unknown-unknown` with and without threads,
`wasm32-wasip1` (§11).
**Gate:** CI green on an empty crate across every target; policy check in place
and enforced. Adding wasm on day one costs an afternoon; adding it at phase 6
costs a refactor of everything.

### Phase 1 — The core kernel
`core/`: value/endianness, address spaces + regions + flat view + dispatch,
RAM/ROM stores, **clock domain forest** (exact integer ratios within an
oscillator tree, bounded fixed-point + residual across trees), scheduler +
event queue, **the
`core::sync` seam with its `single` and `native-std` backends plus the task
pool**, shareable `RamStore`, safe-point protocol, wires, device trait +
lifecycle + composition, props, registry, snapshot reader/writer, reset trees,
error/trace.
**Gate:** a synthetic machine (RAM + a counter device + a stub CPU) built in
Rust runs deterministically for 10¹² ticks; **two domains in one oscillator
tree hold their exact integer ratio over the whole run** (asserted, not
sampled), and cross-tree drift is shown non-accumulating — argued analytically
from the residual accumulator and spot-checked at 10¹² ticks; a tree whose
internal lcm cannot be computed is **refused with an error naming the
domains**;
snapshot → restore → continue produces a bit-identical state hash; the
region-priority/alias/attrs unit matrix is complete and green; the same machine
yields an identical state hash under the `single` and `native-std` sync
backends; `no_std` and both wasm builds pass.

### Phase 2 — The machine description language
Lexer, parser with spans, resolver (params, includes, templates, links),
validator, realizer; JSON projection and round-trip; `rsemu machines` /
`devices` / `describe` / `convert`; error-message golden tests.
**Gate:** the phase-1 synthetic machine is described *entirely* by a `.machine`
file with zero Rust glue; `machines/tests/heterogeneous.machine` (two different
CPU classes, two spaces, one shared RAM region, differing endianness) realizes
and runs; **a fixture that instantiates a `template` four times inside a loop,
from an `include`d file, with `param` overrides** — `template`, `include` and
indexed instantiation are the three hardest features in §5 and the three most
likely to be quietly deferred, and nothing else here touches them; the parser
fuzz target survives **1 CPU-hour from a seeded corpus** with zero crashes and
zero timeouts (unbounded fuzzing is never "clean"; a stated budget is).

### Phase 3 — First real machine: NES
MOS 6502 interpreter (documented + illegal opcodes, cycle-accurate bus timing),
NES PPU/APU/mappers/input, ported from `../gones` onto the generic core (see §1
on the attribution audit that must happen first).

Plus the **minimum host slice**, without which none of this is usable and §2's
"every phase ships something" is false: a framebuffer sink with a native window
and a headless PNG path, keyboard input, audio out, and **the gdbstub**. The
gdbstub is here rather than at the end because it is the highest-leverage tool
for every later phase — building x86 protected mode without it is a
self-inflicted wound — and it costs roughly two weeks.

**Gate:** SingleStepTests 65x02 100 % on documented opcodes, with the analog
unstable ones (`ANE`, `LAX #imm`, `SHA`/`SHX`/`SHY`/`TAS`) ledgered separately
against the suite's chosen constants; `nestest.log` trace-identical; blargg
`cpu_instrs` + `instr_timing` pass; AccuracyCoin passes; three named commercial titles hold 60 emulated fps with 99th-percentile
frame times under 16.6 ms on the reference host, with a headless frame-hash
regression; a human can play one with sound and a controller and attach gdb to
the 6502; the whole machine is one `.machine` file; and it runs **in a browser**
from the demo page (§11.7),
threaded and non-threaded, with the same frame hashes as the native build.
**This is the phase that proves the framework — expect to change core APIs here,
and do it now rather than later.**

### Phase 4 — Genericity proof: Game Boy + Master System
SM83 and Z80 cores, GB PPU/APU, SMS VDP/PSG.
**Gate:** `mooneye-test-suite` acceptance, blargg GB suites, `zexall` clean.
Plus a *falsifiable* genericity test, because "no core API may need to change"
is a claim anyone can satisfy by relabelling a change as a bugfix: **`git diff
--stat src/core/` between the phase-3 and phase-4 tags is under 50 lines, and
every hunk carries a written justification in its commit message.** If it comes
out larger, that is real information about phase 1 and belongs in the record
rather than in an argument.

### Phase 5 — IR, JIT, and the first real OS
IR + verifier + passes, x86-64 backend, **wasm backend** (§11.4), portable
interpreter backend, **background compilation on the task pool**, software TLB,
TB cache + chaining, SMC detection. RISC-V rv64gc frontend + interpreter.
`virt` machine: CLINT, PLIC, 16550 UART, virtio-mmio (blk, net via `pktkit`).
**Gate:** boots an upstream Linux kernel to a shell prompt; `riscv-arch-test`
green; interpreter-vs-JIT differential clean over a randomized corpus;
≥ 100 MIPS single-core on the dev machine; save/restore works *across* an
engine switch.

### Phase 5b — User-mode execution: the seam nixvm builds on

Level 3 of §2's three (`qemu-user`/gVisor-shaped). rsemu builds the **machine**
half; `KarpelesLab/nixvm` builds the kernel half and depends on this crate for
the rest (§2.1). Sequenced after phase 5 because it wants the same soft-float
and accel seam, and before phase 6 because a sandbox that runs `npm install` is
shippable value that does not depend on booting Windows.

rsemu's deliverable is small, and every piece of it is **public API another
crate builds on** — that is the difference between this and an internal
refactor:

- **A syscall exit on the CPU seam.** A core stops *at* an `ecall`/`syscall`/
  `svc` and hands control out rather than vectoring to a guest handler. Shared
  with §10's VM-exit path rather than built twice.
- **A level-3 execution mode**: a memory map with no devices in it. Not a
  `Device`, not on a bus — nothing in the guest can address it.
- **A scheduling contract for guest threads**, so §4.2's rules about who owns
  time still hold when the scheduled thing is a thread rather than a CPU.
- Then the hardware nixvm currently carries and rsemu lacks: **aarch64**,
  **x86-64 long mode**, the **soft-float** (§9.1), and **KVM/HVF** (§10).

**Gate:** rsemu's half is proven by a tiny in-tree guest — a hand-assembled
static program that writes to fd 1 and exits, on at least one architecture,
with no toolchain and no corpus. The *product* gate is nixvm's and is quoted
here so the two do not drift: a stock Alpine `busybox sh` interactive on two
guest architectures, `node -e` completing and exiting cleanly, identical output
under interpreter and KVM, a snapshot restoring mid-process, and the whole
thing running in a browser.

The determinism rules hold throughout. A syscall's result crossing into the
guest is exactly §0's *"non-deterministic input crossing into the machine"*, so
it goes through the record/replay seam or it is a determinism bug — and that
has to be designed in from the seam rather than retrofitted across a syscall
kernel later.

**Note what this phase does *not* need**: no interrupt controller, no timer
chip, no block device, no firmware. That is what makes it cheap, and it is also
why it must not be allowed to grow a second device model by accident.

### Phase 6 — Buses and the PC
> **This phase is split**, because as written it held PCI+PCIe, all of USB, the
> legacy device set, three storage controllers, VGA, disk formats *and* the
> entire x86 frontend from i386 through long mode — gated on four operating
> systems booting. That is most of the project in one box with no intermediate
> progress signal for a year. It runs as **6a** (buses, legacy devices, i386
> real/protected mode → FreeDOS boots), **6b** (long mode, SSE, x87 soft-float,
> AHCI/NVMe, q35 → a modern Linux distro boots), **6c** (Win95, then XP).
>
> **Firmware is a named deliverable here — it was previously missing entirely.**
> FreeDOS, Win95 and XP all need a *legacy* BIOS (XP has no UEFI support), while
> the only permissively-licensed firmware available to us is EDK II / OVMF
> (BSD-2-Clause-Patent), which is UEFI; its legacy CSM path historically used
> SeaBIOS, which is GPL and unreadable to us (§1). So **6a owns a minimal
> in-house legacy BIOS in Rust**: INT 10h/13h/15h/16h, the PCI BIOS interface,
> option-ROM dispatch, and ACPI/SMBIOS table publication. 6b uses EDK II as a
> fetched prebuilt, never vendored (building it needs a C toolchain, which §0
> forbids in-tree). If the in-house BIOS slips, **6c drops out of the gate**
> rather than quietly becoming "ship a GPL blob".

PCI/PCIe, USB (UHCI/EHCI/xHCI + HID/storage/hub), i8259/APIC/IOAPIC/HPET/PIT/RTC,
IDE/AHCI/NVMe, VGA + a modern display device, disk image formats, x86 frontend
(i386 → x86-64, long mode, SSE), `i440fx` and `q35` machines.
**Gate:** FreeDOS, Windows 95, a current Linux distro, and Windows XP all boot
to a desktop from a `.machine` file and a disk image; USB storage and HID work;
`test386.asm` and the x86 SingleStepTests pass.

### Phase 7 — Hardware acceleration
KVM backend (raw ioctls), MMIO/PIO exit routing, irqfd/ioeventfd, dirty logging;
opt-in HVF/WHPX behind clearly-labelled non-pure features.

**SMP accel needs phase 8's foundations, so they move here.** A KVM guest with
more than one vCPU *is* parallel guest execution on host threads: it needs the
safe-point protocol, cross-vCPU TLB shootdown, and a coherent shared-RAM story
on day one. Either those land in phase 7 or phase 7 ships uniprocessor-only —
and uniprocessor KVM makes the "phase-6 machines boot" gate much weaker, since
XP and modern Linux both want SMP. They land here.

Snapshot compatibility across an engine switch also requires an
**engine-independent architectural CPU-state model**: for x86-64 that is the
full MSR set, the XSAVE area, LAPIC/x2APIC state, and the TSC offset. That is
substantial and is a named deliverable of this phase, not a property that
emerges.

**Gate:** the phase-6 machines boot under KVM **with ≥ 2 vCPUs**; snapshots
taken under KVM restore under the JIT and vice versa; an accelerated guest
reaches **≥ 80 % of native** on the same CPU-bound workload, on the reference
host.

### Phase 8 — Performance
> **Re-ordered against measurements, which the first version of this phase had
> none of.** It read, in full: *"Superblocks, cross-block guest-register
> allocation, tier-2 feedback-driven recompilation, `aarch64` + `riscv64`
> backends, SMP emulation on both native threads and wasm workers with a
> correct memory model, memory-op fusion."* Every optimisation named there
> improves **the code the JIT generates**, and that code is **7.32%** of a
> RISC-V boot's host instructions, **8.02%** of an AArch64 one's and **8.22%**
> of an x86-64 one's. (A64 has two splits of the same boot that disagree —
> `src/core/space.rs` sums the anonymous mapping at 8.02% and
> `docs/platforms/arm64-virt.md`'s chaining table at 10.06% — and nobody has
> reconciled them. The argument needs only that both are under a ninth.)
> Making all of it free, on all three cores, would not move
> the gate's ratio by a tenth. Nothing below is deleted and nothing is
> re-scoped — the 8% is real work and it is what is left once the 92% has been
> dealt with. It is re-ordered behind the three *runtime* items the profiles put
> in front of it, none of which is a code generator at all.

**The evidence is in the tree; read it rather than this paragraph.**
[`docs/testing/benchmarks.md`](docs/testing/benchmarks.md) is the external
half — five workloads on two guest architectures, run black-box under both
emulators, interleaved, nine repetitions on `arm64-virt` and three on `pc64`.
The per-core profiles are the internal half:
[`benches/riscv_linux_boot.rs`](benches/riscv_linux_boot.rs),
[`benches/a64_linux_boot.rs`](benches/a64_linux_boot.rs) and
[`benches/x86_linux_boot.rs`](benches/x86_linux_boot.rs) with the
`docs/platforms/` page for each board, which carry callgrind attributions
beside the census every per-block row has to be divided by; `src/ir`'s
decision 2 prices the accuracy guarantee against a counterfactual build.
Three limits on all of it, stated once rather than in each item below. **Each
profile is one workload over one span**: A64's is twenty guest seconds of boot,
RISC-V's is twenty that reach `ftrace: allocating`, so it is firmware and early
init rather than userspace, and x86's is a hundred and twenty of the kernel's
own self-decompressor, because a nine-hundred-second boot does not finish under
callgrind in useful time. **No profile exists of `hash`, `awk` or `gzip`** —
the compute phases, which are where the ratio against QEMU is worst. And the
wall-clock side was taken on a shared host at a load average near fifty, where
a single repetition of the arm64 leg can flatter rsemu by nearly 2×.

1. **x86's inlined memory path. The largest single item on any core.**
   `cpu::x86::engine` publishes no `FastMem` plan at all, so *every* guest
   access on this core takes the call out through `Exec::read_mem` to
   `AddressSpace`: **22.34% of the profile, 146 host instructions per guest
   instruction**, against an A64 that serves most of its accesses from an
   inlined TLB probe. It is a frontend change rather than a wiring one — an x86
   load's address is an *effective* address, so inlining means lowering the
   segment fold into generated code. The row is 28.69% in the kernel phase as
   far as that could be seen, so it is not an artefact of profiling the
   decompressor.
2. **Fewer replay events.** Replaying the deferred charges and boundaries
   (`flush_thunk`) is the largest row in two profiles and the second largest in
   the third — **21.66%** on A64 after the block-length work, **31.74%** on
   RISC-V, 12.32% on x86's kernel phase — and it *rose* as a share each time
   blocks got longer, because what a replay costs is the events in it rather
   than the number of blocks. Its size is a decision, and the decision is
   priced: a scratch build accounting per *region* rather than per guest
   instruction ran the same boot for **11.9% fewer host instructions**, which
   is what §0's bit-identical state hash across engines costs on this workload,
   and it is a lower bound. About a sixth of that is implementation rather than
   guarantee and the two changes that recover it are measured (−0.93% for an
   addition in place of a loop whose trip count is one; −1.40% for replaying a
   boundary and its charge as one event). The rest buys the fault site, the
   preemption point and the tick stream, and there is no version that is cheap
   and keeps all three. **Read the negative result before proposing anything
   here**: publishing the host's tick headroom so `IrHost::spent` need not be
   asked at every boundary is obviously correct, was built twice, and was
   *slower* both times (+1.85% and +4.02%), because `flush_thunk` uses no
   callee-saved registers and one more live value buys a stack frame on every
   one of 61.9 M calls. The seam change that would work is written down in
   `src/ir`, and it is a seam change rather than a backend one.
3. **The scheduler's round boundary.** `EventQueue::advance_to` is **4.19%** of
   the x86 profile and 1.30% of the RISC-V one, and on x86 it is the row that
   did *not* move — 4 901 063 174 host instructions on both sides, to the
   instruction — across a change that removed 57% of the block dispatches. It
   is per *round*, so neither longer blocks nor better generated code touches
   it, and nothing has yet measured what it is a function of: the quantum is
   `SchedulerConfig::max_ticks_per_quantum` = 10 000 and no sweep of it against
   a real guest exists. That is a measurement rather than a design, which makes
   it the cheapest item on this list. It is unattributed on A64, where it fell
   below the profile's cut.
4. **Block length, the only lever anyone has actually pulled.** Three rounds of
   *a store no longer ending a block* took A64 from 6.44 guest instructions per
   block to 10.80 (−14.6% host instructions), RISC-V from 5.51 to 15.91
   (−29.3%) and x86 from 5.21 to 12.17 (−22.2%), each with an identical
   `Machine::state_hash` either side. **Superblocks are the item from the
   original list that attacks this directly**, which is why they are now the
   first code-generation item rather than the last — and what is left to take
   is smaller than what was taken, since every per-block row is already divided
   by two to three times more instructions than when the first profile was
   read.
5. **Then the generated code: cross-block guest-register allocation, memory-op
   fusion, tier-2 feedback-driven recompilation.** Aimed at the 8%, kept, and
   to be estimated against the one boundary technique that has been measured
   rather than against intuition. Full **direct block linking** — a
   predecessor's compiled code jumping into its successor's, past the prologue,
   85.2% of entries — was worth **1.20%** of an A64 boot, because the re-entry
   a link removes is 40 host instructions of the ~740 a boundary owes and the
   rest is work the guest itself is due: `admit`, the entry translation, the
   two TLB plans. Any proposal in this group argued from "the boundary is
   expensive" has to say *which part* of the boundary. Cross-block register
   allocation is the item that gains most from where chaining stopped, because
   a boundary is now one call into Rust rather than two frames and a dispatcher
   round trip. Tier-2 stays last: a feedback tier re-optimises the 8%.
6. **`riscv64` host backend.** Unchanged and unmoved — this is reach rather
   than speed. There are three backends now — x86-64 Linux, aarch64 Linux
   (`jit::arm64`) and WebAssembly (`jit::wasm`) — so what a fourth buys is that
   a host which is none of those gets a JIT at all. No number this project has
   published says anything about how fast rsemu is on an ARM laptop: the
   aarch64 backend has never been executed on one.
7. **SMP emulation on native threads and wasm workers, with a correct memory
   model.** Unchanged, and it is a *correctness* deliverable that happens to
   live in the performance phase — its gate below is litmus tests and a stress
   suite, not a ratio. What is in its way is recorded rather than assumed:
   `RamStore` is a `Vec<AtomicU8>` and every access is a byte loop, so an
   aligned load racing an aligned store can tear, and every data barrier still
   retires as a no-op. Both are reachable only under `ThreadingMode::Parallel`,
   which no board in `machines/` selects
   ([`docs/techniques/parallel-execution.md`](docs/techniques/parallel-execution.md)).

**Gate:** published benchmark suite; **within 2× of QEMU wall-clock** on the
committed workload set, on the reference host (**black-box comparison only** —
running it as a measuring instrument, never reading it, §1). The suite half is
met — `scripts/bench-vs-qemu.sh` and
[`docs/testing/benchmarks.md`](docs/testing/benchmarks.md) — and the ratio half
is now a number rather than a question: **19–24× on `arm64-virt` and about
110× on `pc64`**, against plain QEMU driving the same guest through the same
work. 2× is still the number. It has not proved wrong; it has proved *distant*,
which is a different thing and not grounds for moving it — a gate that moves to
meet its measurement stops being a gate. If it is ever changed, that happens in
a commit that says why rather than being left unstated.

Two things about the comparison are now known and belong beside it. **The one
genuine fairness question is answered in both directions rather than argued.**
rsemu's per-access cycle accounting is not switchable — it is how the bus
charges time (§4.2) and it is what the state hash is over (§0) — and it costs
11.9% of a boot, where QEMU accounts only under `-icount`. So the table
publishes plain QEMU *and* `qemu -icount`, and the answer is
architecture-dependent: `-icount` costs QEMU 3.6× on `pc64`, most of the
difference between 110× and 31×, and essentially nothing on `arm64-virt`, where
rsemu is still 17.8× away from the accounting side. The AArch64 distance may
not be attributed to cycle accounting. **And the two cores are not one problem
at two depths**: rsemu's AArch64 *interpreter* is 89.7× its QEMU while rsemu's
x86-64 *host JIT* is 109.9× its own, so `pc64` needs an answer of its own, and
item 1 is most of it.

SMP emulation passes a stress suite (`kvm-unit-tests` atomics/barriers)
plus the Cambridge **litmus tests** for each guest/host memory-model pair, with
no violations, on native threads *and* in a threaded browser build.

**What is still unmeasured**, so the list above is not mistaken for a complete
one: there is no RISC-V leg against QEMU, because the reference host has no
`qemu-system-riscv64`; no profile of a userspace compute workload on any core;
no performance measurement of the SMP half at all; and every figure here was
taken on a loaded shared machine, so a re-measurement on a quiet host is the
first thing to do when one is available.

### Phase 9 — Frontends, remote, and debugging depth
VNC (then SPICE) server, local windowing backends, audio, gamepad, the monitor
console (built — line-oriented; the `noroi` TUI over the same command engine
waits on that crate reaching crates.io), gdbstub, record/replay + rewind UI,
tracing/profiling output, C ABI (`ffi`) so rsemu is embeddable the way
`purecrypto` and `kataan` are.
**Gate:** a guest debugged end-to-end over gdb; a recorded session replayed
bit-identically on a different host; a rewind demo.

**Continuous tracks** (not phases — they run alongside from their first need):
documentation and per-device docs generated from the registry; the fuzz corpus;
the known-failures ledger; and the machine library under `machines/`.

---

## 14. Reused Karpelès Lab crates

| Crate | Used for | Feature-gated |
| --- | --- | --- |
| [`pktkit`](https://github.com/KarpelesLab/pktkit-rs) | Networking: NIC models are `L2Device`s and `L2Hub` wires them together. **slirp and WireGuard are `L3Device`, not L2** — an in-crate `L2Adapter` (ARP/NDP/DHCP) sits between, so no rsemu code is needed but the config surface is two layers, not one. OpenVPN is server-only; TAP is Linux-only. v0.1.1 with an explicitly unstable API: substantial and useful, **not finished** | yes |
| [`fstool`](https://github.com/KarpelesLab/fstool) | The storage substrate: `BlockDevice`, qcow2, DMG, MBR/GPT (RW; **APM is read-only**), and **read-write** ext2/3/4, FAT, exFAT, NTFS, XFS, HFS+, littlefs. **SquashFS and ISO9660 are `Immutable`** (format-and-flush only), as is a reopened F2FS image. As of 0.4.2x **qcow2 backing files and encryption open fine** (compression is still read-only, and a write to a compressed cluster copies it out) — but *image* snapshots are still absent, so the CoW-overlay mechanism §7.1 wants remains *fstool work*, not rsemu-on-top work; `dev/blk`'s file-backed drive therefore snapshots a machine by **referencing** its image rather than copying it. Also the proof that a KLB crate of this shape ships to the browser | yes |
| [`compcol`](https://github.com/KarpelesLab/compcol) | Snapshot compression (and, under `fstool`, every filesystem codec). Its zstd encoder is self-described as partial and benchmarks at ~0.15× reference speed on incompressible data — which guest RAM largely is — so snapshot compression is opt-in and measured, never assumed | yes |
| [`purecrypto`](https://github.com/KarpelesLab/purecrypto) | TLS for remote display; AES-XTS and PBKDF2/Argon2 as the **primitives** a disk-encryption layer is built from. It does **not** ship LUKS or qcow2 crypto — verified, zero hits — so those are rsemu-side work. On TPM: purecrypto has an external-*signer* seam; the actual TPM 2.0 stack is the separate `purecrypto-tpm` crate | yes |
| [`puremp`](https://github.com/KarpelesLab/puremp) | Exact `Rational` over arbitrary-precision `Int`, for clock arithmetic if `u128` proves insufficient. **Not usable for guest FP**: MPFR-class with caller-chosen precision, no fixed binary32/64 format, no bounded exponent, no IEEE-754 status flags — see §9.1 | yes, and only if needed |
| [`oxideav-png`](https://github.com/OxideAV/oxideav-png) | PNG and APNG encode/decode for framebuffer capture — headless CI screenshots, the frame-hash regression, and docs. With `default-features = false` it drops `oxideav-core` and its only remaining edge is `compcol`, already permitted. Beats hand-rolling a writer: real PNG, and APNG makes recorded sequences free | yes |
| [`noroi`](https://github.com/KarpelesLab/noroi) | A generic curses-style TUI library; the monitor/debugger UI on top is entirely rsemu work. MIT, zero external crate dependencies, with a `no_std + alloc` core and the TTY backend behind its own `std` feature — so the policy fit is better than this row used to claim, *except* that its raw-mode and window-size calls are `extern "C"` against the C library `std` already links, which conflicts with §0's raw-syscall rule and will not link on `*-linux-fullrust`. **The blocker is neither of those: it is not published on crates.io** (v0.1.0, repository only), and a non-registry dependency makes `rsemu` unpublishable. So the monitor console shipped without it — `host::monitor` is a command engine that takes a line and returns text, and a `noroi` frontend over it is additive behind a second feature once the crate is on the registry | not yet — see `docs/system/monitor.md` |
| [`oscall`](https://github.com/KarpelesLab/oscall) | OS access for the accel backends: opening `/dev/kvm`, `ioctl`, `mmap`/`munmap`, and its `raw::linux` syscall layer for the POSIX per-thread timer it has no wrapper for. MIT, zero dependencies, `no_std` with its defaults off; raw syscalls on Linux, `libSystem` on macOS, `kernel32`/`ntdll` on Windows — so it is the raw-syscall idiom below, packaged, and replaced the accel subsystem's own `asm!` block and errno table. Only `accel-kvm` enables it, on Linux x86-64; its MSRV (1.95) is above rsemu's, which the MSRV CI job accounts for | yes |
| [`purestd`](https://github.com/KarpelesLab/purestd) / [`fullrust`](https://github.com/KarpelesLab/fullrust) | The raw-syscall **idiom**, and a libc-free build target. It has anonymous `mmap` but **no `mprotect`, no `ioctl`, no `PROT_EXEC`** (verified) — the JIT and KVM syscalls are ours to write. `kataan` is the crate that actually does raw-syscall W^X today | pattern + optional target |
| `../gones` (Go) | Behavioural reference for the 6502/NES port and the clock-divider model | reference only |
| `kataan` (Rust) | Reference for **raw-syscall W^X emission** — real, and the right thing to copy — and for snapshot/mmap design. Its "tiers" are type-specialization, not baseline→optimizing; a baseline tier, OSR and deopt are unstarted there, so it is *not* a precedent for §9's tiering. x86-64 Linux only | reference only |

---

## 15. Design invariants to hold under pressure

Recorded here because each will be tempting to violate around phase 5–6.

1. **No device type appears in a `core::` signature.** If the core needs to know
   about PCI, the abstraction is wrong.
2. **No floats in the time path.** Ever. Intra-tree ratios are exact integer
   arithmetic; the cross-tree timeline is fixed-point with a residual
   accumulator. An `f64` seconds value anywhere near the scheduler is a bug.
   Corollary: **never make a cross-tree conversion where an intra-tree one
   exists.** Going through absolute time to relate the NES CPU and PPU would
   discard the exactness the whole design is built to preserve.
3. **Caches are derived state.** A TLB, a translation block, a flat view, and a
   host pointer must all be reconstructible from architectural state alone, and
   must all be invalidated by the topology generation counter.
4. **Nothing under `core/`, `cpu/`, `dev/`, `machine/` or `ir/` names
   `std::thread`, `std::sync`, or the host clock directly.** The scheduler's
   rate controller and the `accel` mode genuinely need wall time, and both live
   in `core/` — so they take a `HostClock` trait implemented above the `std`
   line and injected at construction. Injected, never called by name: that keeps
   the wasm and `no_std` builds compiling and keeps the clock mockable, which is
   what makes deterministic replay testable in the first place. The `sync` seam and the
   scheduler exist so that the browser build is a recompile rather than a port.
   A single `std::sync::Mutex` in a device model breaks `no_std`, wasm, and the
   `fullrust` target at once.
5. **`MemAttrs::debug` must be honoured by every MMIO device.** A monitor read
   that pops a FIFO is a bug that eats hours.
6. **Every device that has state has a snapshot round-trip test.** No exceptions
   for "simple" devices; simple devices are where the missing field hides.
7. **The interpreter is the oracle.** When the JIT disagrees with the
   interpreter, the JIT is wrong until proven otherwise, and the disagreement
   becomes a regression fixture.
8. **A machine is data.** If emulating a new board requires Rust, ask why the
   DSL could not express it, and fix the DSL.

---

## 16. Known risks

- **Scope.** This is a decade-scale project whose yardstick — measured
  black-box, per §1 — is QEMU. The phase
  gates exist so that value lands early: phase 3 is a shippable NES emulator,
  phase 5 a shippable RISC-V VM, phase 6 a shippable PC emulator.
- **Compile time** at `--all-features` in one crate. Mitigated by the feature
  discipline; escape hatch in §3.
- **The purity rule vs. the host.** GPU, HVF, and WHPX cannot be reached without
  foreign code. The answer is explicit, labelled opt-in features — never a
  silent compromise.
- **Determinism vs. SMP emulation.** Parallel guest execution is fundamentally at
  odds with bit-reproducibility. Resolution: they are different modes; the
  regression suite only ever runs deterministic mode.
- **Cross-origin isolation.** The threaded browser build needs COOP/COEP, which
  is not always obtainable. Mitigated by making the non-threaded configuration a
  supported, CI-tested target rather than a fallback nobody runs — but it is
  slower, and that gap should be measured and published, not hidden.
- **wasm JIT economics.** Per-module instantiation cost means the wasm backend
  only pays off on superblocks; if measurement says otherwise, the honest
  outcome is that the browser ships the IR interpreter and the wasm backend is
  cut. Decide with numbers at phase 5, not with hope at phase 0. *Still open,
  and now specific:* the backend exists and the cost model is written down
  (`docs/techniques/wasm-jit.md`), and the one input it needs — what
  instantiating a small module costs in the engine the page runs on — cannot be
  taken without the browser embedder. The arithmetic as it stands says a block
  must run in the thousands of times before a per-block module pays, which is an
  argument for the superblock and against shipping this as a default.
- **Guest memory models.** A TSO guest on a weakly-ordered host is where
  parallel emulation goes wrong, and the failures are load-dependent and
  host-specific. This is why the barrier responsibility is pinned to the
  frontend lifter with its own suite (§12) rather than left implicit.
- **x86 is a tar pit.** Segmentation, SMC, and the paging corner cases have
  consumed larger teams. Phase 6 is the long one; treat its estimate with
  suspicion.
