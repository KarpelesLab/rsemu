# Design rules for rsemu

Read this before writing any code. [`ROADMAP.md`](ROADMAP.md) is the *what* and
the phase order; this file is the *how*. Where the two disagree, the roadmap's
non-negotiables (§0) win.

## Provenance — the rule that outranks every other rule

rsemu is MIT. **MIT code can never absorb GPL'd code**, and no amount of
paraphrasing changes that. Taint is not fixable by deleting a file afterwards:
the history and everything derived from it are contaminated.

- **Never open the QEMU source tree.** Not the code, not the headers, not the
  comments, not the commit messages, not the mailing list, not anything derived
  from it (Unicorn Engine, forks, vendored copies). "Just to see how they did
  it" is precisely the forbidden act.
- Same for every other copyleft source — GPL, LGPL, AGPL, SSPL, CDDL. Bochs,
  DOSBox, MAME, VICE, Dolphin, PCSX2, Nestopia, higan are all off limits.
  **Check a project's licence before opening it.** LGPL permits linking, not
  copying source into an MIT crate.
- **Work from hardware documentation**: datasheets, ISA manuals, the NESdev
  wiki, Pan Docs, service manuals, papers. These describe the machine we are
  emulating rather than someone's emulation of it, and they are better sources
  anyway.
- **Permissive code is fine with attribution** (MIT/BSD/Apache/ISC). `../gones`
  is ours and MIT; its PPU/APU lineage is Michael Fogleman's MIT emulator —
  carry his copyright notice into any ported file.
- **TianoCore EDK II is readable** — it is BSD-2-Clause-Patent, which is
  permissive and MIT-compatible, so it is a *reference*, not a hazard: the one
  substantial open firmware implementation that is not copyleft. Attribute what
  you take, per the licence, and check the per-package headers before leaning on
  a directory — the tree vendors third-party code under other terms (CryptoPkg
  carries OpenSSL), and edk2-platforms is a separate repository with separate
  licensing. SeaBIOS and coreboot (GPL) and QEMU's firmware stay forbidden.
  `docs/README.md`'s exclusion table has said "use EDK II instead" all along;
  it is written here because this is the file read first, and a brief that
  grouped EDK II with SeaBIOS once cost an agent a source it was entitled to.
- **Black-box use of a GPL program is fine.** Run it, benchmark it, diff its
  trace. Reading its source is not.
- **Hardware behaviour is fact; an implementation of it is expression.** A cycle
  count from a datasheet is free. The identical number lifted from a GPL
  emulator's table is not.
- **Cite your source** for any non-obvious algorithm — which manual, which
  section — in the commit message or a comment.
- This applies to tool-generated code. Origin is a property of the code, not of
  how it reached the editor.
- If you have previously read forbidden source for a subsystem, say so and let
  someone else write it. That is hygiene, not blame.

Roadmap §1 has the long form. When in doubt, ask **before** reading.

## Crate shape

**rsemu is split, and this repository is becoming the CLI.** The library lives
in 44 crates, one per family, each in its own repository under
[github.com/rsemu](https://github.com/rsemu) (`rsemu-core`, `rsemu-cpu-arm`,
`rsemu-dev-stm32`, …; `docs/split/design.md`, and `rsemu-dev` for the
tooling). 0.0.33 was the last monolith release. **Every family's files have
been deleted from here** (§16.5 step 1 of the design): this crate depends on
the 44 crates and re-exports them at the old paths (`rsemu::core`,
`rsemu::cpu::arm`, `rsemu::dev::stm32`, `rsemu::host::gdb`, …), so the CLI,
the wasm exports, the C library and the tests still name the same items.

- **Family code is not committed here, because it is not here.** Make the
  change in the family's crate repository (checkouts side by side under one
  directory, patched together by `rsemu-dev/clone-all.sh`'s
  `.cargo/config.toml`), release it there, and bump the version here.
- A feature here keeps its name and forwards to the crate that owns it
  (`dev-stm32-i2c = ["rsemu-dev-stm32/dev-stm32-i2c"]`); a family whose module
  was not feature-gated here (`cpu::arm`, `bus`, `dev::platform`, …) is a
  plain dependency, the rest are optional ones their gate features turn on.
- What stays here for good: `src/bin`, `src/wasm.rs` and `web/`, the catalog's
  composition (`machine/catalog.rs`, `machine/migrate.rs`), the C library's
  provider (`ffi/compose.rs`), the adapters (`host/*/compat.rs`,
  `host/gdb/arch.rs`), `core/build.rs`, and the cross-family tests, benches
  and fuzz targets (§8.2). `tests/`, `benches/` and `fuzz/` still hold the
  per-family ones too, until §16.5 step 3 moves them.

The rest of this file describes the shape every crate keeps: features, not
sub-crates, inside each family.

- One crate, `rsemu`. Every component is a Cargo **feature**, not a separate
  crate: one per CPU core (`cpu-mos6502`), one per device (`dev-nvme`), one per
  bus (`bus-pci`), one per board (`machine-nes`). A NES build links a 6502 and
  nothing else.
- The framework (`rsemu-core`; `src/core` here is only a re-export, beside
  `build.rs`) is never feature-gated — it always compiles. A feature may still choose an *implementation* inside it:
  `ram-wide` picks the word-at-a-time RAM store over the byte loop, and the
  module, its API and its tests are there either way. Everything else lives under `cpu/`, `dev/`, `boards/`, `ir/`,
  `jit/`, `accel/`, `machine/`, `host/`.
- `src/lib.rs` contains feature-gated re-exports and nothing else.
- Features are declared in `Cargo.toml` **with a comment explaining what the
  feature gets you** — see `compcol`'s manifest for the standard.

## Dependency policy

- The library's baseline build — `--no-default-features --features std` —
  shows only `rsemu` and the `rsemu-*` crates it is made of in `cargo tree`. This is checked in CI (design §3.3). The *default*
  features are the binary's (`full`: every component and frontend), so they
  reach the permitted crates below; an embedder turns the defaults off and
  names what it wants.
- Permitted dependencies are feature-gated only: the first-party `pktkit`,
  `compcol`, `purecrypto`, `fstool`, `puremp`, `noroi`, **`oscall`**,
  **`oxideav-png`** (`default-features = false`, which drops `oxideav-core` and
  leaves only `compcol`), and **`minifb`** for the `window` feature (see
  below). Nothing else — no `serde`, no `libc`, no async runtime, no other GUI
  toolkit.
- **`oscall`** is how the accel backends reach the OS: opening `/dev/kvm`, the
  `ioctl`s, `mmap`, and raw syscalls through its `raw::linux` layer for what it
  has no wrapper for. First-party, MIT, zero dependencies, `no_std` with
  `default-features = false`; on Linux it *is* raw syscalls, so using it is the
  rule below kept in one crate rather than hand-rolled per subsystem. Enabled
  only by `accel-kvm`, and only on the Linux x86-64 target `accel/` compiles
  on. Its MSRV (1.95) is ours too.
- Several siblings pull external crates under optional features, so CI checks
  the feature-enabled tree's direct dependencies against this list too.
- OS interaction is by raw syscall (the `purestd` pattern), not via `libc` —
  directly, or through `oscall`, which is that pattern packaged.
- The exceptions that break purity are labelled features, never silent:
  macOS Hypervisor.framework and Windows WHPX are opt-in; the `window`
  feature's `minifb` (the one GUI crate, allowed by the owner for a native
  display window) is in the binary's defaults and out of the library's
  baseline. `ram-wide` is the same shape for `unsafe` rather than for a
  dependency: the RAM store's two wide-atomic reborrows are in the binary's
  defaults and out of the library's baseline, where guest RAM is safe code
  and about half as fast on aligned accesses. A second GUI or graphics crate is a new decision for the owner,
  not a precedent this one sets.

## `no_std`

- `core/`, `ir/`, `cpu/`, `machine/` and most of `dev/` are `no_std + alloc`.
  `std` appears under `host/`, `jit/`, `accel/` — and, as documented exceptions,
  `dev/blk/*` and `dev/net/*`, because `fstool` and `pktkit` are `std` crates.
  Those two are feature-gated so a `no_std` build excludes them.
- CI builds `--no-default-features`, and that is the whole `no_std` gate:
  `std` is a *default* feature, so dropping the defaults is what sets
  `#![no_std]`. There is no `alloc` feature to enable — `extern crate alloc` is
  unconditional. A `std` leak into the emulation core is a build break, not a
  style nit.

## `unsafe`

- Crate-wide `unsafe_code = "deny"` (not `forbid`), so **seven** subsystems can
  opt back in with a scoped `#[allow(unsafe_code)]`: the RAM host-pointer fast
  path, the JIT code buffer, the raw-syscall accel backends (the syscall
  instruction itself is now `oscall`'s; what stays is `ioctl` argument
  pointers, adopting the descriptors KVM returns, the `timer_*` syscalls
  `oscall` does not wrap, and the atomic view of the shared `kvm_run` page),
  `ffi`, the
  `core::sync` `single` backend (`RefCell` is not `Sync`), per-CPU execution
  state (a lock per instruction cannot hit the throughput gate), and the **host
  signal disposition** (`sigaction`; x86-64 Linux only, every other target gets
  `Arming::Unavailable` and keeps the disposition it had). Seven is the ceiling;
  an eighth is a design review, not a commit.
- The seventh was added deliberately and is the worked example of how that
  review goes. `std` has no signal API; a disposition is *this process's own*
  state, so there is no external program to shell out to the way `terminal.rs`
  reaches raw mode by running `stty`; and `libc` is outside the dependency
  policy. The alternative was not a safer implementation, it was keeping a
  data-loss defect — Ctrl-C on a headless run skipped `finish()`, so a qcow2
  lost the L1/L2 metadata that finds its own data clusters. Weigh an eighth the
  same way: what exactly is lost by refusing it?
- **One libSystem exception, inside the JIT code buffer.** On macOS the
  aarch64 code buffer (`src/jit/arm64/buf_macos.rs`) calls `mmap` (with
  `MAP_JIT` where the system offers it), `mprotect` (where it does not),
  `munmap`, `pthread_jit_write_protect_np` and `sys_icache_invalidate`
  through `extern "C"` declarations resolved against libSystem. The owner
  approved it, and it is not an eighth subsystem: the `MAP_JIT` W^X toggle
  is a libSystem function rather than a syscall, and raw syscalls are not a
  stable ABI on Darwin, so there is no raw-syscall spelling of it. No crate, no `libc`; nothing outside that
  file declares a libSystem symbol.
- Every `unsafe` block carries a `// SAFETY:` comment stating the invariant and
  who upholds it. No exceptions, including in the hot path.

## Type conventions

- Guest addresses are `u64` (`GuestAddr`), guest-physical and guest-virtual are
  **distinct newtypes** — mixing them is the classic emulator bug.
- Sizes and offsets are `u64`, never `usize`. A 64-bit guest on a 32-bit host
  must still work.
- Extensible enumerations (device classes, memory-op codes, IR opcodes) are
  `#[repr(transparent)] pub struct Foo(pub u16)` with `pub const` variants —
  the `pktkit` `EtherType` pattern. Real enums only where exhaustiveness is
  genuinely wanted.
- Errors: one crate-level `Error` enum + `Result<T>`. Memory accesses return
  `MemResult`, which distinguishes *ok*, *bus fault*, and *retry* — never
  `Option`, never a silent `0xFF`.
- `#[derive(Debug)]` on every public type, or a manual impl when a field is not
  `Debug`.

## Concurrency

- No async. Devices are `Send + Sync` with synchronous methods — from the first
  commit, not once threading "is needed".
- **Everything goes through `core::sync`.** Nothing under `core/`, `cpu/`,
  `dev/`, `machine/` or `ir/` may name `std::sync`, `std::thread`, or the host
  clock. One `std::sync::Mutex` in a device model breaks `no_std`, both wasm
  targets, and the `fullrust` build simultaneously. `host/`, `jit/` and `accel/`
  may use `std` directly.
- **Submit jobs, never spawn threads.** Background work goes to the seam's task
  pool. wasm cannot create a worker synchronously from arbitrary code, and
  thread count belongs to the machine configuration anyway.
- Shared mutable device state: `Mutex`/`RwLock` for cold paths, atomics for
  hot ones. Prefer designing the hot path to need neither.
- **Follow the re-entrancy contract, not a blanket no-locks rule.** Mutate your
  own state in a short critical section, release it, *then* make any outward
  call — DMA, wire change, remap, a call into a sibling — or push the action
  onto the handler's deferred queue. "Never hold a lock across a call into
  another device" was unimplementable: NES OAM DMA and a BAR-moving config write
  both require exactly that. Respect the ranked lock order in `core::sync`.
- The scheduler owns time. A device never sleeps, never reads the wall clock,
  and never spawns a thread to "tick" itself — it registers an event.
- Stopping the world (TLB shootdown, remap, snapshot, reset) uses the
  safe-point protocol: a generation counter plus a per-CPU exit flag checked at
  block boundaries. Never a signal — wasm has none.

## Targets

- Build the matrix, not just your host: native, `no_std`,
  `wasm32-wasip1-threads`, `wasm32-wasip1`, and `wasm32-unknown-unknown` with
  and without threads. CI does this every commit; if you break wasm you find out
  immediately, which is the point.
- **Threaded `wasm32-unknown-unknown` needs a nightly** (`-Z build-std`) —
  stable's precompiled std lacks `+atomics`, so `--shared-memory` fails at link.
  That job is the project's only nightly and no shipping artifact uses it;
  `wasm32-wasip1-threads` is the stable threaded target CI gates on. Roadmap
  §11.1.
- The non-threaded browser configuration is a supported target, not a fallback.
  It shares a code path with the deterministic test runner, so it stays honest.
- Guest RAM is addressed by byte offset, never by handing out `&mut [u8]`, so it
  can live in a `SharedArrayBuffer`. Do not "simplify" that API.

## Determinism

- No `HashMap` iteration order in anything that affects guest-visible state.
  Use `BTreeMap` or an insertion-ordered map.
- No floats in the time path. Ratios *within* an oscillator tree are exact
  integer arithmetic; the *cross-tree* timeline is fixed-point plus a residual
  accumulator. Never `f64` seconds — and never route an intra-tree relationship
  through absolute time, which throws away the exactness the design exists to
  preserve.
- No wall-clock reads outside `host/` and the rate controller.
- Any non-deterministic input crossing into the machine goes through the
  record/replay seam, or it is a determinism bug.

## Devices

- Two-phase construction: `new(props)` validates and allocates; `realize(ctx)`
  performs every outward action. Nothing observable happens before realize.
- Every stateful device has a `save`/`load` pair **and a round-trip test** that
  asserts an identical state hash. Write the test with the device, not later.
- Every MMIO device honours `MemAttrs::debug` — a debugger read must not pop a
  FIFO, clear a status bit, or advance a pointer.
- Derived state (caches, TLBs, decoded tables, host pointers) is never
  serialized and is always invalidated by the topology generation counter.

## CPU cores

- Each core ships an interpreter first; the IR frontend comes later and is
  differentially tested against the interpreter forever. **The interpreter is
  the oracle.**
- Instruction tables are generated from a declarative description in the same
  file, not hand-written twice for decode and disassembly. That generator also
  emits the **disassembler**, which gdb and the monitor both need — it is not a
  separate project.
- Cycle accounting is per-access, driven through the bus, not a post-hoc table
  of instruction lengths — otherwise timing-sensitive software breaks in ways
  no unit test will catch.
- A core lands with its conformance suite (roadmap §12) and a known-failures
  ledger that only ever shrinks.

## Testing

- `#[cfg(test)] mod tests` at the bottom of each file, or `tests.rs` beside a
  module directory.
- Machine-level regression: run deterministically for N virtual units, assert
  the final state hash and periodic framebuffer hashes.
- Conformance corpora are downloaded by a script into an ignored directory and
  gated behind an env var — never committed, never required for `cargo test`.
  This is a licensing rule as much as a size one: several suites are copyleft
  (`kvm-unit-tests` is GPLv2). Running a GPL binary as an emulated guest is
  ordinary use; shipping it in our repo is redistribution under its terms.
  Confirm the licence of any fixture before vendoring it.
- `fuzz/` targets for the `.machine` parser, disk-image parsers, and every MMIO
  surface.

## Arithmetic

- Guest arithmetic wraps by definition. Use `wrapping_*` / `checked_*` /
  `overflow_checks` deliberately and say which you meant; never rely on the
  profile, or debug builds will panic exactly where release silently wraps.
- Guest addresses are computed in the guest's width, then widened. Widening
  first and masking later hides wrap bugs.

## Commit messages

Release-plz builds the changelog and picks the version bump from these, so the
prefix is machine-read, not decoration. **Conventional Commits**, matching the
sibling crates:

```
feat(cpu-arm): Thumb interworking and the v5 DSP extensions
fix(space): reject a rebase that slides off its target
docs: record why PAL needs its own machine file
test(z80): assert MEMPTR through BIT n,(HL)
chore: bump the fuzz corpus
```

- **Types**: `feat` (new capability), `fix` (defect), `docs`, `test`, `refactor`,
  `perf`, `build`, `ci`, `chore`. Anything else is invisible to the changelog.
- **Scope** is the subsystem, in parentheses: a core module (`space`, `clock`,
  `sched`, `wire`, `device`, `props`, `state`, `sync`, `registry`), `machine`, a
  CPU (`cpu-6502`, `cpu-arm`, …), a device (`dev-ppu`, `dev-apu`, `dev-cart`),
  or `wasm`. Optional, but a changelog line without one rarely says enough.
- **Do not flag a breaking change yourself.** No `!` after the type or scope,
  no `BREAKING CHANGE:` footer, no "Breaking:" line in the body, and do not
  describe a change as breaking in a report either. Whether a release breaks
  anyone is the release tooling's and the owner's call, not the author's: the
  crate is 0.0.x, where every release may break and that is deliberate
  (`release-plz.toml`). A `!` written on inference lands in the published
  changelog as `[**breaking**]` and stays there — it happened in 0.0.16, twice.
  Say what changed in the API as a plain fact in the body ("`take()` now
  returns `Option<ResetKind>`") and leave the label off. This holds for agent
  briefs too: say it in the brief, because an agent will otherwise mark one.
- The subject is a sentence fragment in the imperative, lower case after the
  colon, no trailing period. The body explains *why*, as always.
- `chore: release vX.Y.Z` belongs to release-plz. Don't write it by hand.

The version bump is release-plz's to pick from the types: `feat` and `fix` are
what it reads, and it is not ours to steer with a `!`. A defect fixed under a
`chore:` prefix ships silently.

## Style

- Comments explain *why*. Match the surrounding density.
- Public items are documented; `missing_docs = "warn"`.
- Hot-path accessors get `#[inline]`; nothing else does.
- Keep the module tree flat enough to navigate: a device is one file until it
  genuinely isn't.
