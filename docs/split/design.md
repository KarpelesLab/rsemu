# Splitting `rsemu` into per-family crates: design

Status: Phase A done; Phase B's repositories exist (§16). §10 to §16 record
what executing them changed in this design.
Inputs: `deps.txt` (the original scan), plus three scans made for this design,
all in the same scratchpad: `deps2.py` / `deps2.txt` classify every
`crate::X::Y` reference as **code / test / doc**; `where.txt` lists the files
behind every code edge; `cratemap.py` + `crossedges.txt` fold units into the
proposed crates and list the crate-to-crate edges; `vis.py` / `vis.txt` look for
`pub(crate)` items that cross a boundary; `feat.py` finds which crates name which
features in `cfg`s. Line counts include tests.

Owner goals, all treated as hard requirements:

* G1. Per-family crates, each in its own repo under github.com/rsemu, released
  independently by release-plz. No workspace. Dependencies between them are
  crates.io version requirements.
* G2 (revised by a later owner decision; see §8). `rsemu` (this repo) is the
  **CLI/frontend**: the binary, the composition of every family, wasm, and the
  frontend glue. Library users depend on the family crates directly. Keeping
  today's paths through re-exports is optional. §8 gives the cost and the
  recommendation. Feature names stay (the CLI build is selected by them).
* G3. The crates form a DAG, and each crate is under 10 MiB. (Today's crate is
  9.27 MB: `rsemu-0.0.28.crate` in `~/.cargo/registry`. That margin is the urgent
  reason to split.)
* G4. **Pick only what you need.** A downstream can depend on `rsemu-core` plus
  one family and run that family's boards, without the umbrella and without any
  family it doesn't use. Consequences, each handled below:
  1. the builder/resolver/realizer has no device dependencies;
  2. no crate holds every board: each family carries its own `.machine` files
     and registration, and the catalog is *composed*;
  3. host frontends don't depend on device or CPU families;
  4. snapshot migrations are registered per family.

---

## 0. The key finding: the cycle is three files plus the adapters

Almost all of the strongly connected component comes from doc links and
test-only code. Excluding comments (`deps2.txt`):

| edge | code refs | what it actually is |
|---|---|---|
| `core → machine/host/jit/usermode/dev/bus/wasm/build_info` | **0** | every reference is an intra-doc link (`src/core/sched.rs`, `src/core/record.rs`, `src/core/state.rs`, `src/core/space.rs` …) |
| `machine → every device and CPU` | ~600 | `src/machine/catalog.rs` (`registry()`/`bindings()`/`classes()`/`machines()`/`templates()`/`builtins()`/`generated_bios()`), `src/machine/migrate.rs` (`default_migrations`), and 2 lines in `src/machine/mod.rs` (`catalog::ShippedIncludes`) |
| `machine → host` | 1 | `src/machine/realize.rs:1102` installs `host::clock::MonotonicClock` in accel mode |
| `bus/* → dev/*` | **0** | all docs. The only real code edges out of `bus/` are `bus/spi/controller.rs → machine` (which is fine) and `bus/uart/mod.rs:64 → host::chardev::CharDevice` (seam, moves to core) |
| `jit/*, ir, float → anything above` | **0** | docs only. `jit/tlb → cpu/riscv` and `jit/wasm → wasm` are doc links |
| `cpu/* → dev/*` | 0 in shipped code | test-only: `cpu/arm/v7m/liftdiff.rs` (stm32 firewall, `cfg(all(test, …))`), `cpu/arm/v7m/v8mtests.rs` (rp2 dcp/rcp), `cpu/x86/tests/local_apic.rs` (pc apic) |
| `usermode → cpu` | 0 in shipped code | `src/usermode/proof.rs` is `#[cfg(all(test, …))]` (`src/usermode/mod.rs:183`) |
| `host/{display,audio,input} → dev/*` | ~130 | per-device adapters: `host/display/{nes,gb,sms,snes,amiga,mac,pc,rcar,bcm2835,lcd,panel}.rs`, `host/audio/{nes,gb,sms,snes,amiga,mac}.rs`, `host/input.rs` (`Pads` enum with `Nes(Arc<dev::nes::input::Pad>)` …, `MouseSink` over `dev::usb::hid::HidMouse`), `host/input/{touch,tsc,amiga,mac,navi,keypad}.rs` |
| `host/{gdb,trace} → cpu/*` | ~45 | `host/gdb/arch.rs` (per-CPU `Arch` statics naming `cpu::X::CLASS`), `host/trace.rs` (`install`, per-CPU `Captured` collectors) |
| `dev → dev` sideways | a few | `dev/{uart,flash,virtio} → dev/riscv::dt` and `dev/virtio → dev/arm::dt` (the `DtSource` trait), `dev/q35 → dev/pc`, `dev/rp2 → dev/arm::pl011` |
| `ffi → dev/apple1, dev/wdc` | 2 | `src/ffi/abi.rs:984-986`, built-in ROM bytes |
| `accel → host::signal` | 1 | `src/accel/preempt.rs:85` |

There are no `#[macro_export]` macros and no `#[macro_use]`. Every
`macro_rules!` is used only in the file that defines it, so no macro crosses a
boundary. There are no cross-module inherent `impl`s on core types (checked by
script), and the only foreign-trait impls outside core are
`impl From<Local> for core::Error` (`dev/cart/ines.rs:207`,
`accel/mod.rs:367`), which the orphan rule allows. Nothing hashes
`type_name`/`module_path!`, so **state hashes don't depend on crate names**.

---

## 1. Target crates

### 1.1 Path-preserving crate roots (checked with rustc)

Each extracted crate's `lib.rs` is the old `mod.rs` of its directory. A few
hidden imports at the crate root keep every `crate::core::…`,
`crate::machine::…` and `crate::dev::<sibling>::…` path resolving unchanged.
That makes extraction mechanical:

```rust
// rsemu-dev-stm32/src/lib.rs  (old src/dev/stm32/mod.rs + this preamble)
#![cfg_attr(not(feature = "std"), no_std)]
extern crate alloc;
#[doc(hidden)] use rsemu_core as core;          // crate::core::space::… still resolves
#[doc(hidden)] use rsemu_core::{machine, host};  // crate::machine::Bindings, crate::host::chardev
#[doc(hidden)] use rsemu_bus as bus;             // crate::bus::i2c::…
#[doc(hidden)] pub(crate) mod dev {              // crate::dev::stm32::rcc / crate::dev::sd::…
    pub(crate) use crate as stm32;
    #[cfg(feature = "dev-sd-card")] pub(crate) use rsemu_dev_storage::sd;
    #[cfg(feature = "dev-camera")]  pub(crate) use rsemu_dev_periph::camera;
}
```

I built a scratch two-crate prototype of this
(`scratchpad/shim/{a,b}`). It compiles, including `use crate as stm32` inside a
module, `$crate::` paths in a macro from the dependency, and `core::num` in a
submodule still meaning libcore. The shims are transitional. A later sed per
crate can rewrite paths to the direct form, at leisure.

`rsemu-core`'s root is **flat**: `rsemu_core::{space, clock, sched, wire,
device, …, machine, host, dt}`, with `#[doc(hidden)] use crate as core;` at its
root so its own `crate::core::…` paths keep working. The umbrella re-exports
`rsemu::core::{space, clock, …}` explicitly, not by glob, so that
`rsemu::core::machine` doesn't appear.

### 1.2 Crate list, topological order

Sizes are in lines including tests. Compressed sizes measured with
`tar | gzip -9`: `dev/stm32` 1.02 MB without tests (1.48 MB with), `cpu/arm`
0.85 MB, `cpu/x86` 0.50 MB, `dev/rp2` 0.46 MB. Every crate is far under 10 MiB.

| # | crate | contents (current paths) | ~lines | normal deps (optional ones in *italics*) |
|---|---|---|---|---|
| 1 | `rsemu-float` | `src/float` | 8.8k | — |
| 2 | `rsemu-core` | `src/core`; `src/machine` **minus** the board/class lists in `catalog.rs` and `migrate.rs`'s table (both become the composable `Catalog`, §2.1); seams: `host/chardev.rs`, `host/clock.rs` (std), `host/signal.rs` (std, x86-64 Linux), the seam half of `host/display/mod.rs`, `host/audio/{mod,filter,resample,wav}.rs`, `host/input.rs` (minus `Pads`/`PadSink`/`MouseSink`); `dev/medium.rs`; `dev/fdt.rs` plus the `DtSource`/`NodeSpec`/`publish` halves of `dev/riscv/dt.rs` and `dev/arm/dt.rs` (as `dt`); the gdb `Arch`/`RegDesc`/… descriptor *types* from `host/gdb/arch.rs` | ~92k | — |
| 3 | `rsemu-ir` | `src/ir` | 7.5k | core |
| 4 | `rsemu-jit` | `src/jit` (all backends, `buf_macos.rs` included) | 32k | core, ir |
| 5 | `rsemu-bus` | `src/bus/*`, plus `dev/apb_bridge.rs` (a bus bridge; keeps STM32 boards off `dev-platform`) | 21k | core |
| 6 | `rsemu-host` | std frontends: `host/{gdb (stub/packet/target), monitor, vnc, window, trace (generic part), listen, terminal, media}`, `host/display/png.rs` | ~20k | core; *minifb* (`window`), *oxideav-png* (`display-png`), *fstool* (`media-*`). **No family deps.** |
| 7–18 | `rsemu-cpu-{mos6502,w65c816,z80,sm83,spc700,mips,sh4a,xtensa,m68k,riscv,x86,arm}` | `src/cpu/<x>`, plus that CPU's gdb `Arch` static and trace collector moved out of `host/` | 2.9k–123k | core; *float*, *ir*, *jit* where used today (arm, x86, m68k, riscv, xtensa, sh4a) |
| 19 | `rsemu-usermode` | `src/usermode` | 9.9k | core (dev-deps: cpu-riscv, cpu-arm for `proof.rs`) |
| 20 | `rsemu-accel` | `src/accel` | 9.2k | core, cpu-x86, float |
| 21 | `rsemu-fw-pcbios` | `src/fw` | 10.6k | core (dev-dep: dev-pc) |
| 22 | `rsemu-dev-platform` | `dev/{riscv, arm, virtio, uart, dw_apb_i2c, watchdog, linuxboot, linux_printk, net}`; boards `riscv-virt*`, `arm64-virt*`, `arm926`, `a64-mini`, `ne2k-mini` | 31k | core, bus; *pktkit*; *cpu-riscv*, *cpu-arm* (boards only) |
| 23 | `rsemu-dev-storage` | `dev/{ata, ahci, nvme, scsi, wd33c93, ncr5380, ncr53c710, disc, sd, flash, psram, blk, dfuse}`; boards `ahci-mini`, `nvme-mini`, `spi-flash` | 46k | core, bus; *fstool* (`dev-blk`) |
| 24 | `rsemu-dev-display` | `dev/{lcd, sitronix, solomon, ilitek, ultrachip, sharp_memlcd, dsipanel}` + the panel `capture` adapter now in `host/display/{lcd,panel}.rs`; boards `spi-panel`, `oled-spi`, `tft-spi` | 26k | core, bus; *cpu-riscv* (boards) |
| 25 | `rsemu-dev-periph` | small board peripherals: `dev/{adp5587, ak77xx, axp192, bq2560x, bu21023, cst3xx, ft6x06, gt911, npm1300, pca9420, rx8581, sgm7220, stc3115, thd89, camera, keypad, gm65, i2c_regfile, i2c_bridge}` + touch adapters (`host/input/touch.rs`) | 21k | core, bus; *oxideav-png* (`camera-png`) |
| 26 | `rsemu-dev-usb` | `dev/usb` + `MouseSink` | 30k | core, bus |
| 27 | `rsemu-dev-secure` | secure elements and NFC: `dev/{atmel, infineon, tropic, ds28c36, st31, st25dv, st25r3916, st21nfc}`; boards `st31h320*` | 43k | core, bus; *purecrypto*; *cpu-arm* (`dev-st31`) |
| 28 | `rsemu-dev-stm32` | `dev/stm32` + `host/input/tsc.rs` + all `stm32*.machine` + `scripts/gen-stm32*-machines.py` | 148k | core, bus; *storage* (sd), *periph* (camera, keypad), *display* (lcd/ltdc), *purecrypto*; boards add *cpu-arm*, *usb*, *secure* |
| 29 | `rsemu-dev-rp2` | `dev/rp2` + DVI scanout; boards `rp2350a*` | 66k | core, bus, cpu-arm, dev-platform (pl011, dw_apb_i2c), display; boards add *cpu-riscv*, *storage*, *secure*, *usb* |
| 30 | `rsemu-dev-esp32` | `dev/esp32`; boards `esp32`, `esp32s3` | 31k | core, bus, cpu-xtensa, float, periph (camera); *purecrypto* |
| 31 | `rsemu-dev-k210` | `dev/k210`; boards `k210-soc`, `k210`, `m5stickv`, `maix-amigo` | 19k | core, bus, dev-platform (uart, dw_apb_i2c), periph (camera); boards add *cpu-riscv*, *dev-platform/dev-riscv*, *storage*, *display* |
| 32 | `rsemu-dev-samd51` | `dev/samd51`; boards `samd51j20a`, `bitbox02` | 33k | core, bus, storage (sd); boards add *cpu-arm*, *secure*, *display*; *purecrypto* |
| 33 | `rsemu-dev-nrf52` | `dev/nrf52`; boards `nrf52832/40` | 9.6k | core, bus; *purecrypto*; boards *cpu-arm* |
| 34 | `rsemu-dev-bcm2835` | `dev/bcm2835` + its display adapter; boards `raspi0`, `seedsigner` | 19k | core, bus, storage, periph, platform |
| 35 | `rsemu-dev-rcar` | `dev/{rcar, sgx, navi}` + display adapter + `host/input/navi.rs`; board `alphard-navi` | 27k | core, bus, storage; *cpu-sh4a* |
| 36 | `rsemu-dev-pc` | `dev/{pc, q35}` + `host/display/pc.rs`; boards `pc-*`, `q35*`, `pc64`, `xhci*-mini`, `usb-mini`, `hub-mini` | 41k | core, bus, storage; *fw-pcbios*, *cpu-x86*, *usb* |
| 37 | `rsemu-dev-amiga` | `dev/{amiga, mos}` + display/audio/input adapters; `amiga-*` boards | 38k | core, storage; *cpu-m68k* |
| 38 | `rsemu-dev-mac` | `dev/mac` + adapters; `mac-*`, `m68k-mini` | 20k | core; *cpu-m68k*, *storage* (scsi) |
| 39 | `rsemu-dev-nes` | `dev/{nes, ppu, apu, cart}` + display (with `palette.rs`) and audio adapters + NES pad translation; `nes-*` | 16k | core; *cpu-mos6502* |
| 40 | `rsemu-dev-snes` | `dev/snes` + adapters; `snes-*` | 11k | core, cpu-w65c816, cpu-spc700 |
| 41 | `rsemu-dev-gb` | `dev/gb` + adapters; `gameboy` | 8.9k | core; *cpu-sm83* |
| 42 | `rsemu-dev-sms` | `dev/sms` + adapters; `sms-*`, `z80-mini` | 5.9k | core; *cpu-z80* |
| 43 | `rsemu-dev-apple` | `dev/{apple1, wdc}` + built-in ROM images; `apple1`, `beneater-6502` | 5.4k | core; *cpu-mos6502* |
| 44 | `rsemu-ffi` | `src/ffi`, `include/rsemu.h` (see §2.6) | 3.2k | core |
| 45 | `rsemu` (CLI/frontend, see §8) | `src/lib.rs` (re-exports), `src/core/build.rs` (`FEATURES`, `build_info`), the composed `machine::catalog`, `machine::default_migrations`, the compatibility `host::input::Pads`, `src/wasm.rs`, `src/bin`, cross-family `tests/`, `web/`, CLI tests | 10k + glue | everything above, optional per feature |

`mips-mini`, `a64-mini`, `m68k-mini` and `z80-mini` go with the family named
above. A board needing only a CPU plus builtins could equally live in its CPU
crate, so this is the owner's call (§6).

DAG check, with the edges from `crossedges.txt` after the inversions in §2:

* `core ← {float}`; nothing in core points up.
* `ir → core`, `jit → ir, core`, `bus → core`, `host → core`.
* `cpu-* → core, float?, ir?, jit?`
* `accel → cpu-x86`, `usermode → core`
* Shared device crates (`platform`, `storage`, `display`, `periph`, `usb`,
  `secure`) → `core, bus`. Optional CPU edges for boards; `secure → cpu-arm`.
  None of them depend on each other. The one they used to have,
  `storage → platform` through `flash/cfi.rs`'s `dev::riscv::dt`, is removed by
  moving `dt` into core.
* Family crates → shared device crates and CPUs. No family crate depends on
  another family crate.
* `rsemu` → all.

Topological extraction order: float, core, ir, jit, bus, host, the twelve
cpu-* (small first, arm last), usermode, accel, fw-pcbios, platform, storage,
display, periph, usb, secure, then the 16 families in any order, then ffi, then
the umbrella.

### 1.3 Where everything else goes

| thing | home |
|---|---|
| Device class registration | Each family root gets `pub fn register(c: &mut Catalog) -> Result<()>`. It calls the existing per-component `register`/`bind`/`schema`/`migrations` under that crate's own features (the arms now in `catalog.rs:1852-2700` and `migrate.rs:99-165` move there verbatim), plus its boards, templates, builtins and frontend hooks. No inventory or ctor: this is the same explicit `#[cfg]` arm list `catalog.rs`'s module docs already insist on, distributed. |
| `.machine` files | The family's repo, in `machines/` and `include_str!`ed by its `machines.rs`. `machines/tests/*` go with the tests that use them. |
| The composed catalog (`rsemu::machine::catalog::{registry, bindings, classes, machines, build_options, build_catalog, …}`) | The umbrella: `fn compose() -> Result<Catalog>` calls every enabled family's `register`, and the old free functions become one-liners over it. The statics (`catalog::NES_NTSC`, `STM32F407`, …) are re-exported from the families. |
| `default_migrations()` | Umbrella: `compose()?.migrations()`. Families register their own. |
| `core::build::FEATURES`, `build_info`, `VERSION` | Umbrella (`rsemu::core::build`, via a `pub mod core { …; pub mod build; }` wrapper). Its manifest-order test keeps reading the umbrella's `Cargo.toml`, whose feature names don't change. |
| `ram-wide`, `trace`, `wasm-threads`, `atomics` | Features of `rsemu-core` (they select implementations inside it). The umbrella forwards them. |
| `window` / minifb | `rsemu-host` feature; umbrella `window = ["std", "dep:rsemu-host", "rsemu-host/window"]`. |
| `display-png` / oxideav-png | `rsemu-host` (png writer). `camera-png` → `rsemu-dev-periph`. |
| `src/wasm.rs` (the browser shim) | Umbrella: it is a frontend over the composed catalog. Its hard-coded `host::display::{nes,pc,lcd,gb,sms}::capture` calls (`wasm.rs:863-951`) become a loop over `Catalog` hooks. |
| `src/bin/rsemu.rs` | Umbrella (same hook loops replace `rsemu.rs:1532-1550`). |
| `src/ffi` | `rsemu-ffi` (§2.6); the umbrella's `ffi` feature instantiates it over the full catalog. |
| `tests/` (319 files; 284 use `catalog::`) | Per family, by the board they boot: `stm32*` → stm32, `rp2350*` (45) → rp2, `amiga_*` → amiga, `pc_*`/`q35_*` → pc, etc. They become that repo's `tests/` and use `Catalog::new()` + `rsemu_dev_x::register`. `cli_*`, `frame_hash`, `host_kinds`, `crosshost_snapshot`, `integration_smoke` and anything that needs two families stay in the umbrella. |
| `benches/` (19) | `space_access`, `ram_cells` → core; `*_dispatch` → their cpu crate (`jit_dispatch`, `wasm_jit_embedder` → jit); `l4_*` → stm32; `rp2350_realtime` → rp2; `x86_linux_boot` → pc; `riscv_linux_boot`, `a64_linux_boot` → platform; `m68k_mac_boot` → mac; `frame_time`, `board_realtime` → umbrella. |
| `fuzz/` (34 targets) | Per crate. `machine_parser`, `state_*`, `record_log`, `journal_log` → core (journal → usermode); `float_ops` → float; `ir_verify` → ir; `jit_cache` → jit; `a64_lift`/`x86_lift`/`riscv_lift` → cpu; `usb_*`/`xhci_pci` → usb; `ahci`/`nvme`/`ncr5380`/`flash_cfi`/`blk_image`/`dfuse_image` → storage; `virtio_mmio`/`ne2000` → platform; `q35`/`pc_apic` → pc; `mac_swim` → mac; `amiga_adf_track` → host (media) or amiga; `vnc_proto` → host; `machine_mmio`/`machine_snapshot` → umbrella. Each repo has its own `fuzz/` (its own package, out of the published crate). |
| `docs/` | `design.md`, `execution.md`, `docs/system` → core; `docs/cpu/<x>.md` → cpu; `docs/devices/*`, `docs/platforms/*`, `docs/buses/*` → their family; `README.md`, `boards.md`, `status.md`, `building.md`, `bench-host.md`, `upstream/` → umbrella (an index linking the per-repo docs). |
| `scripts/` | `gen-stm32*-machines.py` → stm32; `gen-esp32-romsyms.py`, `build-esp-idf-images.sh` → esp32; `bitbox02-image.py` → samd51; `riscv-arch-test` → cpu-riscv; `gen-raspi0-tests.sh` → bcm2835; `st31-nescheck.py` → secure; `rp2350-state-hash.sh` → rp2; `gen-tztests.sh` → whichever owns its target. `deps-policy.sh`, `check.sh`, `feature-matrix.py`, `fetch-testdata.sh` become **org-shared** (a `rsemu/.github` repo of reusable workflows and scripts), parametrized per crate. `bench-vs-qemu.sh`, `wasi-*` → umbrella. |
| `CHANGELOG.md` | Stays in the umbrella with its history. Each new repo starts a fresh release-plz `CHANGELOG.md` whose header links to the umbrella's for anything before the split. |
| `CLAUDE.md`, `ROADMAP.md`, `CONTRIBUTING.md` | Canonical copy in the umbrella. Each repo gets a short `CLAUDE.md` that points to it and adds crate-specific rules. Note on the dependency-policy wording in §3.4. |
| `include/rsemu.h` | `rsemu-ffi`. |
| `web/` | Umbrella. |

---

## 2. Back-edges and their inversions

### 2.1 `machine → every device`: the composable `Catalog` (G4.2, G4.4)

New type in `rsemu-core` (`rsemu_core::machine::Catalog`, re-exported as
`rsemu::machine::Catalog`):

```rust
#[derive(Debug, Default)]
pub struct Catalog {
    registry: Registry, bindings: Bindings, classes: ClassTable,
    migrations: Migrations,
    machines: Vec<&'static CatalogEntry>,          // boards
    templates: Vec<(&'static str, &'static str)>,  // chip templates, for `include`
    builtins: BTreeMap<&'static str, &'static [BuiltinImage]>,
    firmware: BTreeMap<&'static str, FirmwareGen>, // pc-at's generated BIOS
    families: BTreeSet<&'static str>,              // idempotence
    hooks: Hooks,                                  // §2.3: display/audio/input/gdb/trace
}
impl Catalog {
    pub fn new() -> Catalog;  // builtins: ram, rom, clock, gnd/vcc, wire.or
    /// Run `f` once per family key; a second call is a no-op. This is what lets
    /// stm32's boards call `rsemu_dev_usb::register` while the umbrella also does.
    pub fn family(&mut self, key: &'static str,
                  f: impl FnOnce(&mut Catalog) -> Result<()>) -> Result<()>;
    pub fn registry(&self) -> &Registry; /* …bindings, classes, migrations,
        machines, machine(name), templates, builtins(name), … */
    pub fn build_options(&self) -> BuildOptions;  // classes+bindings+includes+migrations
    pub fn build(&self, name: &str, media: &[(&str, &[u8])])
        -> Result<(Machine, Arc<HostObjects>)>;
    pub fn includes(&self) -> impl IncludeLoader + '_;  // replaces ShippedIncludes
}
```

The pattern in each family:

```rust
pub fn register(c: &mut Catalog) -> Result<()> {
    c.family("dev-stm32", |c| {
        #[cfg(feature = "dev-stm32")]     rcc::register_all(c)?; // register+bind+schema
        #[cfg(feature = "dev-stm32-rcc")] c.migrations_mut().extend(rcc::migrations)?;
        …
        #[cfg(feature = "machine-stm32f407")] {
            rsemu_cpu_arm::register(c)?;   // the families its board file names
            rsemu_dev_usb::register(c)?;
            rsemu_dev_secure::register(c)?;
            rsemu_dev_periph::register(c)?;
            c.machine(&machines::STM32F407);
        }
        Ok(())
    })
}
```

Changes to existing code:

* `src/machine/mod.rs:150,262`: `resolve_file` and `build` stop naming
  `catalog::ShippedIncludes`. `BuildOptions` gains `includes:
  MemoryLoader`-like data (templates and board texts) and `migrations:
  Migrations`. `build` reads `options.includes`. The umbrella's
  `rsemu::machine::build` (an explicit item shadowing the glob re-export) passes
  the full catalog's includes, so existing callers behave as today. Stated as
  plain fact: `rsemu_core::machine::build` with a default `BuildOptions` can't
  `include` shipped chip templates. The umbrella path keeps doing so.
* `src/machine/machine.rs:1135`: `Machine::load` uses the migrations captured at
  build time (`BuildOptions::migrations`) instead of calling
  `default_migrations()`. A machine built from a `Catalog` gets every registered
  family's steps. The umbrella's `default_migrations()` stays.
* `src/machine/realize.rs:1102` (`MonotonicClock` in accel mode): `host/clock.rs`
  moves into `rsemu-core`'s `host` module (std-only, 81 lines, no deps), so this
  line stays as is. It lives in the `host/` directory of the core repo, not
  under `core/`, which keeps CLAUDE.md's "nothing under core/ names the host
  clock" literally true.

### 2.2 Device-tree sources (`dev/{uart,flash,virtio} → dev/riscv::dt`, `dev/virtio → dev/arm::dt`)

Real code: `dev/uart/ns16550.rs:987-1040`, `dev/flash/cfi.rs:1692-1866`,
`dev/virtio/mmio.rs:724-767`. Move `DtSource`, `NodeSpec` and `publish` from
`dev/riscv/dt.rs` and `dev/arm/dt.rs` into `rsemu-core::dt`, together with the
FDT writer from `dev/fdt.rs` (914 lines, depends on core only). The riscv/arm
tree builders keep their board-specific parts and import the seam. Two traits of
the same shape could merge into one. That's optional, and if done it is a
separate `refactor(dev-fdt)` commit. The `#[cfg(feature = "dev-riscv")]` gates
around those impls go away (they only existed because the trait lived in the
riscv module). Storage and platform no longer need each other.

### 2.3 Host frontends → devices and CPUs (G4.3)

Rule: **the device crate carries its adapter, behind the feature it already has,
and registers a hook in the `Catalog`. Frontends iterate hooks.**

* **Display.** Each `host/display/<x>.rs` already has the shape
  `capture::install(&mut BuildOptions)` + `capture::take(&HostObjects[, &Machine])
  -> Option<impl Scanout>`. They move to `dev/<family>/scanout.rs` (for example
  `host/display/nes.rs` → `dev/ppu/scanout.rs`, `palette.rs` → `dev/ppu/`).
  Core gets:
  ```rust
  pub struct DisplayHook { pub name: &'static str,
      pub install: fn(&mut BuildOptions) -> Result<()>,
      pub take: fn(&HostObjects, &Machine) -> Option<Box<dyn Scanout>> }
  ```
  `src/bin/rsemu.rs:1532-1550`, `src/wasm.rs:863-951`, vnc and window loop over
  `catalog.display_hooks()`. `host/display/panel.rs` (`PanelScanout` over
  `dev::lcd::panel::Panel`) moves to `rsemu-dev-display`. Its list of panel
  classes (`panel.rs:180-200`) becomes one hook per panel family. The umbrella
  re-exports every adapter at its old path (`rsemu::host::display::nes`).
* **Audio.** Same, with `AudioHook` (`host/audio/{nes,gb,sms,snes,amiga,mac}.rs`
  → their families). The seam (`AudioSource`, `StreamInfo`, `Pole`, filters,
  resampler, wav) stays in core.
* **Input.** The `Pads` enum (`host/input.rs:851-1028`) has device types in
  `#[cfg]`'d variants. It becomes a core trait
  `PadPort: Send + Sync { fn set(&self, port: usize, mask: u16); }` plus
  `PadHook { take: fn(&HostObjects) -> Option<Arc<dyn PadPort>> }`. Each console
  crate holds its translation (the `match` arms move verbatim). `MouseSink` →
  `rsemu-dev-usb`; `touch.rs` → periph (`bu21023`/`ft6x06`/`gt911`/`cst3xx`);
  `tsc.rs` → stm32; `amiga.rs`/`mac.rs`/`navi.rs` → their families. For
  compatibility the umbrella keeps an `rsemu::host::input::Pads` and
  `PadSink::open(hosts, port)` with today's signatures, implemented over all
  enabled hooks.
* **gdb.** `host/gdb/arch.rs`'s types (`Arch`, `RegDesc`, `RegType`, `Feature`,
  `Computed`, `Access`, `RetireCounter`) go to `rsemu-core::debug` (no deps:
  they are register-layout descriptors). Each `pub static MOS6502/ARM/RISCV/…:
  Arch` (`arch.rs:588-2210`) moves into its CPU crate as `cpu::<x>::gdb`, behind
  the CPU feature, and is registered with `c.gdb_arch(&ARCH)`. `arch::for_class`
  / `for_cpu` / `all()` take the catalog's slice. The umbrella re-exports
  `rsemu::host::gdb::arch::{MOS6502, …}`.
* **trace.** `host/trace.rs:112-480` (`install`, the per-CPU `Captured` swaps and
  collectors for x86, a64, m68k, riscv) becomes one `TraceHook { install,
  collect }` per CPU crate, under its `trace` feature. The generic aggregation
  stays in `rsemu-host`.
* **monitor**: uses `dev::medium`, which is now core. **media** (adf/kickstart):
  no device code edges. It stays in host, or optionally moves to amiga.
* **ffi → dev/apple1, dev/wdc** (`ffi/abi.rs:984-986`): replaced by
  `catalog.builtins(machine)`, the same table `catalog::builtins` already
  exposes.

After this, `rsemu-host` depends on `rsemu-core` (+ minifb, oxideav-png,
fstool) and nothing else.

### 2.4 `accel → host::signal`

`host/signal.rs` (558 lines; the seventh unsafe subsystem) moves into
`rsemu-core`'s `host` module, std + x86-64 Linux only, beside chardev and clock.
Both `accel/preempt.rs:85` and the binary (`rsemu.rs:579,1357,2037`) reach it
there. The unsafe *scope* is unchanged, so this isn't an eighth subsystem. The
alternative, putting it in `rsemu-accel`, would make the binary depend on accel
just for Ctrl-C.

### 2.5 Test-only edges

Classified from `crossedges.txt` (`code 0 test >0`). A test-only edge is fine
as a dev-dependency **unless it closes a cycle**. If it does, the dev-dependent
crate compiles against a *second* copy of itself (the published one, via the
dependency), and the test's types no longer match. Those tests must move.

| edge | action |
|---|---|
| `cpu-arm → dev-stm32` (`v7m/liftdiff.rs` fence) | move the firewall half to `rsemu-dev-stm32/tests` (dev-dep cpu-arm, which is fine: stm32 → cpu-arm has no reverse edge) |
| `cpu-arm → dev-rp2` (`v7m/v8mtests.rs:1916-1923`) | move to rp2 (rp2 depends on cpu-arm, so this is a cycle) |
| `cpu-x86 → dev-pc` (`cpu/x86/tests/local_apic.rs:265`) | move to pc (cycle) |
| `dev-storage → dev-stm32`, `dev-periph → dev-stm32` (`psram/tests.rs:621`, `gm65/tests.rs:213`, `i2c_bridge/tests.rs:253`) | move to stm32 (cycle) |
| `dev-platform → dev-storage`, `dev-rp2 → storage`, `dev-k210 → storage`, `dev-stm32 → secure`, `fw-pcbios → dev-pc`, `dev-apple → cpu-mos6502`, `dev-display/k210 → cpu-riscv`, `dev-rcar → cpu-sh4a`, `usermode → cpu-*`, `accel → platform` | keep as dev-dependencies (no cycle) |
| tests calling `crate::machine::catalog::{registry,bindings,build_options}` (`dev/riscv/tests.rs` ×18, `dev/arm/tests.rs`, `dev/stm32/dma/tests.rs`, `dev/rp2/qmi.rs`, `dev/apple1/tests.rs`, `dev/wdc/tests.rs`, `cpu/w65c816/tests.rs`, `machine/tests.rs:715-784`, the `host/*` adapter tests) | rewrite to `let mut c = Catalog::new(); <family>::register(&mut c)?;` (with dev-deps on the other families they name), or move to the umbrella when they mean "the whole build" |
| tests calling `crate::machine::default_migrations()` (13 sites: `cpu/arm/aprofile/tests_v7.rs:1132`, `cp15v7/tests.rs:1016`, `cpu/x86/tests.rs:1247`, `dev/flash/spinor/tests.rs` ×4, `dev/stm32/{pwr,rcc,flash_h7}/tests.rs`, `dev/amiga/akiko`, `dev/navi/psc`, `dev/rcar/scif`) | use the family's own `migrations` table (what they actually test) |
| `machine/migrate/tests.rs` (iterates every class with a migration) | umbrella |

---

## 3. Features

### 3.1 Mechanism

* **Same names everywhere.** A family crate declares its features under
  today's names (`dev-stm32-i2c`, `machine-stm32f407`, `cpu-arm-v7m-fp`). Every
  `#[cfg(feature = "…")]` in moved code stays byte-identical.
* **Mirror features** for foreign names a crate's code or board lists mention:
  `dev-sd-card = ["dep:rsemu-dev-storage", "rsemu-dev-storage/dev-sd-card"]`
  inside `rsemu-dev-stm32`. `feat.py` counts after the inversions: ≤ ~11 per
  family (stm32: `dev-at24c, dev-atecc, dev-flash-spinor, dev-sd-card,
  dev-camera, dev-lcdc, dev-usb-dwc2, cpu-arm-v7m(-fp), …`). Without the
  declaration, the `cfg` is an `unexpected_cfgs` error under CI's `-D warnings`,
  so the compiler finds every missing mirror.
* **Umbrella**: one line per feature, same name, forwarding to the owning crate:
  ```toml
  dev-stm32        = ["dep:rsemu-dev-stm32", "rsemu-dev-stm32/dev-stm32"]
  dev-stm32-i2c    = ["dev-stm32", "rsemu-dev-stm32/dev-stm32-i2c"]
  machine-stm32f407 = ["dep:rsemu-dev-stm32", "rsemu-dev-stm32/machine-stm32f407"]
  cpu-arm-v7m      = ["dep:rsemu-cpu-arm", "rsemu-cpu-arm/cpu-arm-v7m"]
  ```
  All 326 features stay. The owning crate's feature does the transitive
  enabling that the umbrella's lists do today, for example stm32's
  `machine-stm32f407 = ["cpu-arm-v7m", "cpu-arm-v7m-fp", "dev-stm32-rcc", …,
  "dev-usb-dwc2", "dev-at24c", "dev-st25dv", "dev-keypad-matrix", …]`, with each
  foreign name being a mirror. A downstream gets the identical closure without
  the umbrella.

### 3.2 Cross-crate features

| feature | expression | works? |
|---|---|---|
| `std` | umbrella: `std = ["rsemu-core/std", "rsemu-host?/std", "rsemu-dev-stm32?/std", … ]`. Each crate: `std = ["rsemu-core/std", "rsemu-cpu-arm?/std", …]` | Yes (`?/` enables std only on deps that are already on). Every crate keeps `extern crate alloc` unconditional and `#![cfg_attr(not(feature="std"), no_std)]`. |
| `ram-wide` | umbrella `ram-wide = ["rsemu-core/ram-wide"]` | Yes. Unification makes it global, which is the intent (it selects the RAM store). |
| `trace` | `trace = ["rsemu-core/trace", "rsemu-cpu-x86?/trace", "rsemu-cpu-arm?/trace", …]` | Yes. |
| `wasm-threads`, `atomics` | forward to core | Yes. |
| `window` | `window = ["std", "dep:rsemu-host", "rsemu-host/window"]` | Yes. |
| `machine-X` pulling `dev-Y` of another family | inside the owning family via a mirror (above) | Yes. |
| `jit`, `jit-x86/arm64/wasm` | `jit = ["dep:rsemu-jit", "rsemu-cpu-arm?/jit", "rsemu-cpu-x86?/jit", …]` (each CPU crate's `jit` enables its optional `rsemu-jit`) | Yes. |
| `full` | unchanged list of names | Yes. |
| `default = ["std","cli","full"]` | umbrella only. Every sub-crate's default is `["std"]` or empty; recommend `default = []` + explicit `std`, so `default-features = false` isn't needed downstream. Owner's call. |

One trap: feature unification across a downstream's graph means
`rsemu_cpu_arm::register` registers every CPU class *any* crate in the build
enabled. That is today's behaviour, just extended to "any crate".

### 3.3 Dependency policy

Library baseline `--no-default-features --features std` now shows `rsemu`,
`rsemu-core` and (with `std` only) nothing else. The CI check (`deps-policy.sh`)
becomes: "every package in `cargo tree` is either an `rsemu*` crate published
from github.com/rsemu or on the permitted list". CLAUDE.md's "shows only
`rsemu`" sentence needs a one-line amendment by the owner.

### 3.4 Profiles

`[profile.*]` in a library crate is ignored by dependents, so the umbrella keeps
`lto = "thin"` and `codegen-units = 1` for the binary. A downstream library user
sets its own. `[profile.dev.package."*"] debug = false` now also strips the
rsemu-* crates when debugging the umbrella. Add
`[profile.dev.package."rsemu-*"]` overrides, or document `--profile dev-debug`.

---

## 4. Visibility

* `pub(crate)` definitions in `src/`: 592. Used through a `crate::` path from
  another proposed crate (`vis.txt`): **4**.
  * `core::trace::counting_exceptions` + `CountingExceptions`: a test fixture
    used by 11 CPU crates' tests and `dev/snes`. Make it `pub` +
    `#[doc(hidden)]` behind a `rsemu-core` feature `test-support`, enabled
    through each crate's `[dev-dependencies] rsemu-core = { …, features =
    ["test-support"] }`.
  * `dev::dw_apb_i2c::{Config, Engine}` (k210 `i2c.rs`, rp2 `i2c.rs`):
    `pub` + `#[doc(hidden)]`.
  * `dev::dw_apb_i2c` the module itself (declared `pub(crate)` in
    `dev/mod.rs`): `pub`.
* `pub(crate)` *methods* called by method syntax can't be resolved by grep (the
  name heuristic in `vis.txt` is noise). The other `pub(crate)` names in
  core/machine/bus/ir/jit/float number only **20**: `CountingExceptions
  LazyAdapter MachineParts Mode RunAdapter TEST_SERIAL assemble cell_ref counter
  counting_exceptions identity_stub mode new realize_located reorder retain
  single uninstall watch with_mode`. Of those, only `counting_exceptions` is
  named outside them. So expect fewer than ~20 fixes total. **The compiler is
  the authoritative list:** step A11's boundary check plus the Phase B
  extraction surfaces them as E0603/E0624. Policy: make them `pub` +
  `#[doc(hidden)]`, per the memory rule on internals.
* `unreachable_pub` (warn today) may start firing on the shims. They are
  `pub(crate)`/private imports, so it shouldn't.
* Macros: none cross (no `#[macro_export]`, no `#[macro_use]`). The
  `features!` macro in `core/build.rs` stays with the umbrella.
* `#[cfg(test)]` helpers shared across future boundaries: `counting_exceptions`
  (above); the `catalog::*` / `default_migrations` test usages (§2.5);
  `TEST_SERIAL` (core-internal). No other shared test modules were found.
* **Doc links.** 1,160 cross-crate intra-doc references. Those pointing *down*
  keep resolving through the shims, because rustdoc follows `use` re-exports.
  Roughly 200–400 point *up* or sideways: for example core → `Machine::run_for`
  (fine, same crate now), core → `host::trace`, `core/space.rs:483-488` →
  `jit::Tlb`, `bus/usb` → `dev::usb`, `dev/*` → `host::display::*`. Each
  extraction runs `cargo doc -D rustdoc::broken_intra_doc_links`, and the
  failures are rewritten as plain code spans or absolute docs.rs URLs. Script
  it: one pass per crate.

---

## 5. Execution plan

### Phase A — make the monolith's module graph the target DAG (normal commits on master)

Order matters. Every step keeps all tests, all feature combinations and all
state hashes unchanged.

| step | commit (conventional prefix) | size |
|---|---|---|
| A1 | `ci: add a crate-boundary check in report mode`: `scripts/crate-boundaries.py` (the `deps2.py` logic + `cratemap.py`) prints every non-doc `crate::` edge that isn't in the target DAG, including test edges that would close a cycle | 200 lines |
| A2 | `refactor(machine): BuildOptions carries includes and migrations`. `build`/`resolve_file` stop naming `ShippedIncludes`; `Machine::load` uses the build's migrations | ~300 |
| A3 | `feat(machine): a composable Catalog`: the type + `family()` idempotence + hook tables (empty) | ~600 |
| A4 | `refactor(machine): each family registers itself`, one commit per family or per handful: move the `#[cfg]` arms of `catalog.rs::{registry,bindings,classes}` and `migrate.rs::default_migrations` into `dev/<x>/mod.rs::register(&mut Catalog)`; `catalog.rs` becomes the composition | ~3k moved, 15–20 commits |
| A5 | `refactor(machine): boards live with their families`: `CatalogEntry` statics, `templates()`, `builtins()`, `generated_bios()` → families (`include_str!("../../../machines/…")` until Phase B moves the files) | ~1.5k moved |
| A6 | `refactor(dev-fdt): the device-tree source seam moves under core` (§2.2) | ~1.5k moved |
| A7 | `refactor(host): chardev, clock, signal and the display/audio/input seams have no frontend deps` (split `host/input.rs`; `Pads` → `PadPort`) | ~1.5k |
| A8 | `refactor(host): display adapters live with their devices` (+ `DisplayHook`, bin/wasm/vnc/window loop over hooks); then audio; then input (touch, tsc, mouse, amiga/mac/navi) | ~5k moved, 3 commits |
| A9 | `refactor(host-gdb): register maps live with their CPUs` | ~2.2k moved |
| A10 | `refactor(trace): per-CPU capture lives with the CPU` | ~500 |
| A11 | `refactor(ffi): built-in images come from the catalog` | small |
| A12 | `test: move cycle-closing tests to the crate that owns the device` (§2.5), and rewrite tests that use the full catalog to compose only the families they need | ~40 files |
| A13 | `refactor: expose cross-crate internals as doc(hidden)` (`counting_exceptions` behind `test-support`, `dw_apb_i2c`) | small |
| A14 | `ci: enforce the crate-boundary check` (flip A1 to failing) | 1 line |

The umbrella-visible API stays as is throughout. New paths are additive, and old
paths stay as `pub use`. Where a signature changes (for example `BuildOptions`
gaining fields, `host::gdb::arch::for_class` taking the catalog's slice), the
commit body states it as a plain fact, without a breaking-change marker.

### Phase B — extraction, topological order

**B0. Infrastructure** (once):
* `rsemu/.github`: reusable workflows `crate-ci.yml`, covering fmt, clippy with
  `-D warnings` on all-features and no-default-features, tests, the
  `--no-default-features` no_std gate, wasm32-wasip1(-threads) and
  wasm32-unknown-unknown builds, `cargo check` for mac/win/aarch64 targets, the
  deps policy, and docs with `-D broken_intra_doc_links`. Plus `release-plz.yml`
  and the shared scripts. Each repo's `ci.yml` is ~10 lines calling it.
* Org secret `CARGO_REGISTRY_TOKEN` for bootstrap. Afterwards switch each crate
  to crates.io trusted publishing, which requires the crate to exist first.
* `rsemu/rsemu-dev` (not published): `crates.toml` (the topological list),
  `clone-all.sh`, and `gen-patch.sh`, which writes a **gitignored
  `.cargo/config.toml` in the parent directory** with `[patch.crates-io]
  rsemu-core = { path = "rsemu-core" } …`. Cargo searches parent directories for
  config, and `[patch]` in config is stable, so one file patches every sibling
  checkout and nothing is committed into the crate repos.

**B1..B44, per crate:**
1. `git clone --no-local rsemu tmp && cd tmp && git filter-repo --path
   src/dev/stm32/ --path machines/stm32 --path tests/stm32 --path
   docs/devices/stm32- --path scripts/gen-stm32 --path-rename
   src/dev/stm32/:src/ --path-rename src/dev/stm32/mod.rs:src/lib.rs …`.
   Include the *old* paths of files that Phase A moved (for example
   `src/host/display/nes.rs` for nes) with a `--path-rename` onto the new
   location, so `git log --follow` covers the whole history.
2. Add `Cargo.toml` (name, `version = "0.1.0"` per §6 Q1, same features,
   mirrors, deps as `version` requirements), the root shim (§1.1), `README`,
   `LICENSE` (MIT; carry Fogleman's notice into `rsemu-dev-nes`), `CLAUDE.md`
   pointer, `release-plz.toml`, `ci.yml`, `fuzz/`, the test-only `exclude` list.
3. Build and test locally against siblings via the parent `[patch]`.
4. Publish (bootstrap, below). Create the GitHub repo and push.
5. In `rsemu`: delete the moved paths and add `rsemu-dev-stm32 = { version =
   "0.1", optional = true }`, the feature lines, and
   `pub mod dev { #[cfg(feature="dev-stm32")] pub use rsemu_dev_stm32 as stm32;
   … }`. In-tree code that still says `crate::dev::stm32::X` resolves through
   that re-export, so master stays green with a partially split tree. One commit
   per crate: `refactor: rsemu-dev-stm32 is its own crate` (scope by owner
   preference).

**Bootstrapping publication** (a dependent can't be built in CI or published
until its dependencies are on crates.io):
* The owner (or a local script holding a token) publishes the **initial**
  versions by hand, leaf-first, in the `crates.toml` order. `cargo publish`
  waits for the index, so a straight loop works. release-plz isn't used for the
  first release.
* crates.io rate-limits *new* crate names. Historically that was a small burst,
  then roughly one new crate every ten minutes; confirm the current numbers.
  44 new crates means hours, so either spread it out or ask the crates.io team
  for a temporary limit increase.
* Only then enable release-plz in each repo. From then on, a core change is: PR
  in `rsemu-core` → release-plz PR → owner merges → published → dependents' bump
  PRs (Dependabot/renovate, or a `rsemu-dev` "train" script) → their release-plz
  PRs → … merged **leaf-first**. Under 0.0.x, every core release is a cascade
  (§6 Q1).

**Keeping ~12k tests running:**
* Unit tests (`mod tests` / `tests.rs`) move with their files.
* Integration tests move to the repo that owns the board (§1.3). Before
  deleting anything from `rsemu`, CI in the new repo must run the moved tests
  green. Compare test counts per crate (`cargo test -- --list | wc -l`) against
  the pre-split count for those paths, as a checklist in each extraction
  commit.
* Conformance corpora: `fetch-testdata.sh` becomes per repo, keeping the
  env-var gate. Point all repos at one shared `RSEMU_TESTDATA` root so they
  aren't downloaded 40 times. `CARGO_MANIFEST_DIR/testdata` fallbacks
  (`cpu/sm83/conformance.rs:90`, `dev/gb/conformance.rs:87`, …) keep working
  per repo.
* A nightly job in `rsemu-dev` builds and tests every repo at HEAD with the
  patch file. This is the only place the "whole tree at once" signal survives,
  and it catches a core change that breaks a family before the core release
  ships.
* Hash-asserting tests (frame hashes, `state_hash`) move unchanged. The split
  doesn't touch class names, chunk encodings or registration-sensitive state,
  so the same hashes must come out. Any drift is a split bug.

---

## 6. The two downstream examples (G4)

### "Just the stm32f407"

```toml
[dependencies]
rsemu-core      = { version = "0.1", features = ["std"] }
rsemu-dev-stm32 = { version = "0.1", features = ["std", "machine-stm32f407"] }
```

`machine-stm32f407` in `rsemu-dev-stm32` pulls in, through mirrors:
`rsemu-cpu-arm` (`cpu-arm-v7m`, `-fp`), `rsemu-bus` (i2c/spi/uart, apb-bridge),
`rsemu-dev-storage` (`dev-sd-card`), `rsemu-dev-periph` (`dev-camera`,
`dev-keypad-matrix`), `rsemu-dev-usb` (`dev-usb-dwc2`) and `rsemu-dev-secure`
(`dev-at24c`, `dev-atecc`, `dev-st25dv`), plus `rsemu-float` via the FP core.
Not pulled in: the umbrella, host, jit, ir, any other family, and minifb.

```rust
use rsemu_core::machine::Catalog;
use rsemu_core::clock::GlobalTime;
use rsemu_core::host::chardev::ports;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut catalog = Catalog::new();
    rsemu_dev_stm32::register(&mut catalog)?;   // classes, migrations, the board
    let firmware = std::fs::read("blinky.bin")?;
    let (mut m, hosts) = catalog.build("stm32f407", &[("firmware", &firmware)])?;
    let console = ports::open(&hosts, "console")?;  // USART2's far end
    m.run_for(GlobalTime::from_nanos(20_000_000))?;
    // read console, poke memory, m.save()/m.state_hash() …
    Ok(())
}
```

(Today's spelling of the same build is `tests/stm32f407_board.rs:257-270`:
`catalog::machine` + `build_options` + `registry` + `machine::build`.
`Catalog::build` is that, packaged.)

### "Just the K210"

```toml
[dependencies]
rsemu-core     = { version = "0.1", features = ["std"] }
rsemu-dev-k210 = { version = "0.1", features = ["std", "machine-k210"] }
# or "machine-maix-amigo" / "machine-m5stickv"
```

Pulled in: `rsemu-cpu-riscv` (`cpu-riscv`), `rsemu-dev-platform` (`dev-riscv`
CLINT/PLIC, ns16550, dw_apb_i2c), `rsemu-dev-storage` (`dev-flash-spinor`),
`rsemu-dev-display` (`dev-st77xx`; `dev-ili9488` for the Amigo),
`rsemu-dev-periph` (`dev-camera`; axp192/ft6x06/keypad for the Amigo),
`rsemu-bus`. `k210-soc.machine` (the chip template) ships in the same crate, so
`include "k210-soc.machine"` resolves through `Catalog::includes()`.

```rust
let mut catalog = Catalog::new();
rsemu_dev_k210::register(&mut catalog)?;
let (mut m, hosts) = catalog.build("k210", &[("firmware", &fw), ("flash", &flash)])?;
m.run_for(GlobalTime::from_nanos(50_000_000))?;
// For the panel, with no rsemu-host needed:
//   catalog.display_hooks() → take(&hosts, &m) → Box<dyn Scanout> → capture(&mut Surface)
```

A downstream wanting a window or gdb adds `rsemu-host` (features `window` /
`gdb`) and hands it `&catalog`. Its hooks come from the families, so host
doesn't need to know about K210.

---

## 7. Risks and open questions for the owner

1. **0.0.x versioning × independent repos (the biggest risk).** Under Cargo,
   `^0.0.29` means exactly 0.0.29. If every crate stays 0.0.x, *every* release
   of `rsemu-core` forces a requirement bump and re-release in all ~43
   dependents. Until they all bump, a build mixing families resolves two
   `rsemu-core`s and fails with type mismatches (`Registry` ≠ `Registry`).
   Options:
   (a) start all split crates at **0.1.0**, so compatible core releases
   (0.1.x) don't cascade and only breaking ones (0.2) do;
   (b) stay 0.0.x and run lockstep "trains" driven by a script in `rsemu-dev`.
   I recommend (a). It contradicts `release-plz.toml`'s stated 0.0.x policy, so
   it's the owner's decision. Either way, breaking core changes cascade through
   the whole org. Budget a bot for the bump PRs.
2. **Cross-cutting commits become multi-repo.** Today a typical commit touches
   core and a device together (for example `d227a521 fix(sched)` touching wire
   + devices). After the split, that's core PR → release → family PR. The
   `rsemu-dev` patch file makes local work seamless, but landing it needs a
   release in between. Expect slower iteration on core APIs. This is the cost
   of the no-workspace decision, noted, not re-argued.
3. **Crate names.** Checked on crates.io (UA "rsemu-split-check"):
   `rsemu-core`, `rsemu-cpu-arm`, `rsemu-dev-stm32`, `rsemu-host`, `rsemu-jit`
   and `rsemu-float` don't exist, so they're free. `rsemu` is ours. The rest
   weren't checked, to keep requests sparse; check them in the bootstrap script
   before publishing anything. crates.io has no reservation, so publish the
   bootstrap set quickly once started. Decide the grouping names: `dev-periph`
   vs `dev-i2c`, `dev-secure`, `dev-platform`, `dev-apple`; and whether CPU-only
   "mini" boards live in the CPU crate.
4. **New-crate publish rate limit** (above): plan the bootstrap as a scheduled,
   multi-hour job, or ask crates.io for an increase.
5. **Orphan rule**: no current violations found (only `impl From<Local> for
   core::Error`, which is allowed). New risk: a family can't add inherent
   methods to core types or impl foreign traits for core types. Hooks must be
   free functions or traits defined in core. The compiler enforces this.
6. **Cross-crate inlining / performance.** Hot paths across the boundary (space
   access, wire, scheduler events called from devices and CPUs) now inline only
   if `#[inline]` or under LTO. CLAUDE.md already mandates `#[inline]` on
   hot-path accessors. Audit that before Phase B and gate on the existing
   benches (`space_access`, `ram_cells`, `*_dispatch`, `frame_time`,
   `rp2350_realtime`) before and after, umbrella binary with thin LTO. A
   downstream without LTO may see slower debug and default builds.
7. **Compile time.** Better overall: 44 crates compile in parallel and cache
   independently. `cargo test --all-features` no longer writes one 193 MB rlib
   (`Cargo.toml:5702-5716`). Feature unification still recompiles a family when
   a sibling turns on a mirror feature.
8. **Determinism/state hashes.** Expected unchanged (class names, chunk
   formats, BTreeMap-ordered migrations). Registration *order* changes. Verify
   nothing order-dependent leaks into `MachineShape` or the state hash. Phase A
   finds out while everything is still one crate, because the hash tests run on
   every commit.
9. **Snapshot migrations** (`src/machine/migrate.rs`). With per-family tables,
   a snapshot taken by the umbrella and loaded by a downstream that composed
   fewer families loads only if its classes are registered. That's correct,
   because the class couldn't be constructed anyway. The "no class registers a
   step twice" invariant becomes per-Catalog: `Catalog::family` makes
   double-registration of a family a no-op, and a genuine clash between two
   families is still an error.
10. **`rsemu-ffi` shape.** The C ABI needs *some* catalog. Proposal: `rsemu-ffi`
    implements the ABI as Rust functions over a `fn() -> Result<Catalog>`
    provider, plus an `export!(provider)` macro that emits the `#[no_mangle]
    extern "C"` symbols in the final `cdylib` crate. The umbrella invokes it
    with the full composition, and a downstream can export a C ABI over just its
    families. The unsafe scope stays `ffi`. Caveat: `src/ffi/header.rs` parses
    `abi.rs`'s text to generate `rsemu.h`, so the macro body must stay
    parseable. If that's awkward, keep `ffi` in the umbrella. That's simpler but
    contradicts "ffi as its own crate".
11. **`wasm.rs`** stays in the umbrella. The same provider/macro pattern could
    make an `rsemu-wasm` later.
12. **Dev-dependency duplicates.** Any remaining dev-dep that closes a cycle
    compiles but fails confusingly (two copies of a crate). A14's boundary check
    must treat test edges as edges for the cycle check.
13. **History.** `filter-repo` per crate keeps only the listed paths. Commits
    that touched many families appear in each repo with the same message, which
    is fine. The `rsemu` repo keeps the full history (76 MB `.git`). Files moved
    in Phase A need their old path listed too, or history stops at the move.
14. **Docs.rs / doc links**: ~200–400 upward links become plain text. The
    umbrella's docs (with `all-features`) remain the one place the whole system
    is cross-linked.
15. **Ledger of known failures, conformance gates, CI cross-target checks**: each
    must be reproduced per repo through the shared workflow, or coverage
    silently drops. The nightly all-repos job in `rsemu-dev` is the backstop.

---

## 8. Owner decision: `rsemu` is the CLI/frontend, not a library umbrella

### 8.1 Frontends: a separate `rsemu-host` crate (recommended)

After §2.3, the frontends (gdb stub, vnc, window, monitor, trace aggregation,
png capture, listen/terminal, media loaders) depend only on `rsemu-core` and
take a `&Catalog`. So keeping them as a separate crate costs one repo and
nothing structural.

Library users plausibly want them without the CLI:

* **gdb**: an embedder running its own STM32/K210 harness wants to attach gdb
  to it. This is the strongest case, and the gdbstub is generic over the
  catalog's `Arch` hooks.
* **trace**: a CI harness counting instructions/exceptions per run.
* **png capture**: a regression harness hashing or saving frames (the frame-hash
  tests do exactly this).
* **vnc / window**: a bring-up tool showing the panel of the one board it
  builds. Less common, but it's how a downstream gets a display without writing
  one.
* **monitor**: mostly CLI-only, but harmless to ship in the same crate behind
  its feature.

**Recommendation:** `rsemu-host`, with features `gdb`, `vnc`, `window`
(minifb), `monitor`, `trace`, `display-png`, `media-adf`, `media-kickstart`.
Every feature is off by default, so a downstream pays only for what it names.
`rsemu` depends on it with all of them on. The seams (chardev, clock, signal,
the display/audio/input traits and hook types, gdb `Arch` descriptor types)
are in `rsemu-core` regardless, because devices implement them.

If the owner prefers fewer repos, folding the frontends into `rsemu` costs only
the ability to reuse them. Nothing in the DAG depends on them. That's a
one-way door in practice, since once downstreams can't get gdb without the CLI
they copy it.

### 8.2 What `rsemu` contains

`src/bin/rsemu.rs`; `src/wasm.rs` + `web/`; `compose() -> Catalog` (every
enabled family's `register`); `core/build.rs` (`FEATURES`, `build_info`,
`VERSION`); the `ffi` feature instantiating `rsemu-ffi` over `compose`;
cross-family and CLI integration tests (`cli_*`, `frame_hash`, `host_kinds`,
`crosshost_snapshot`, `integration_smoke`); the umbrella benches (`frame_time`,
`board_realtime`); the user-facing docs index. All 326 feature names stay,
forwarding as in §3.1, because they are how a CLI build is trimmed
(`cargo install rsemu --no-default-features --features machine-nes,…`) and
`FEATURES`/`build_info` report them.

### 8.3 Keeping today's library paths: what it costs

What it is: `rsemu::{core, machine, cpu::*, dev::*, bus::*, host::*, jit, ir,
float, accel, usermode, fw}` re-exported from the family crates, plus the
compatibility items (`machine::catalog::{registry, bindings, classes,
build_options, build_catalog, NES_NTSC, …}`, `machine::default_migrations`,
`machine::build` shadowing the core one, `host::input::{Pads, PadSink}`,
`host::display::<x>` adapter re-exports).

Costs:

1. **Code**: about 300–500 lines of `cfg`-gated `pub use` plus the shims above.
   Cheap to write. It is also *needed anyway during Phase B*: it is what keeps
   the not-yet-extracted in-tree code compiling (`crate::dev::stm32::X`
   resolving to `rsemu_dev_stm32`) while the tree is half split. So the real
   question is whether to keep it *after* Phase B, not whether to build it.
2. **Semver surface (the real cost):** `rsemu`'s public API becomes the union of
   every crate's. Any breaking change in any family is a breaking change of
   `rsemu`. cargo-semver-checks in its release-plz run will flag it, and its
   changelog will carry every family's API churn. With 44 crates releasing
   independently, `rsemu`'s version stops meaning anything about the CLI.
3. **Docs duplication**: docs.rs for `rsemu` shows every family again under
   different paths, and links from family docs point to the family crates, not
   the re-exports. Two names per item.
4. **Feature-gated public paths**: today's `rsemu::dev::stm32` exists only
   under `dev-stm32`. That doesn't change, but it keeps the 326 features part of
   the *library* contract rather than just CLI build switches.
5. **It invites the wrong dependency.** Library users who `cargo add rsemu`
   get the CLI's default feature set (`std, cli, full` → everything + minifb)
   unless they know to turn defaults off. That's the opposite of G4.

**Recommendation:** keep the re-export tree as Phase B scaffolding. After the
last extraction, mark it `#[doc(hidden)]` and stop treating it as API: no
semver promise, and remove it in a later release once `bin`/`wasm`/tests no
longer use the old paths (a sed per file). Publish one release whose README and
crate docs say "library users: depend on `rsemu-core` + the family crates; see
the table". The `rsemu` crate's documented public API shrinks to
`build_info`/`VERSION`, `compose()` and the `ffi` exports. State this as a plain
fact in the commit body, without a breaking marker. Under 0.0.x the release
tooling decides what it means.

If the owner wants a transition period instead, keep the re-exports public for
one or two releases with a crate-level doc note pointing at the family crates.
Rust can't `#[deprecated]` a `pub use` usefully, so the note is the only signal.

### 8.4 Effect on the rest of this design

* §1.2 row 45 and §1.3: "umbrella" means the CLI/frontend crate described in
  §8.2. `rsemu-host` (row 6) is a real library crate, not an internal split.
* §2.3: unchanged. The hook design is what makes `rsemu-host` usable by a
  downstream with its own `Catalog`. The compatibility `Pads`/`PadSink` in
  `rsemu` becomes optional (it's only needed while bin/wasm use it; both can
  call the hooks directly).
* §2.6 / §7 Q10: the C ABI stays a separate `rsemu-ffi` for the same reason as
  host: a downstream can export a C ABI over just its families. `rsemu`'s `ffi`
  feature instantiates it for the full composition.
* §5 Phase B step 5: unchanged (the re-export is the scaffolding). Add a final
  step **B45**: `refactor: the CLI names family crates directly`, which drops
  or hides the compatibility re-exports per §8.3.
* §6: the downstream examples already don't touch `rsemu`. For gdb on the
  stm32 example, add
  `rsemu-host = { version = "0.1", features = ["gdb"] }` and call
  `rsemu_host::gdb::serve(&catalog, &mut machine, "127.0.0.1:1234")` (the shape
  of today's `host::gdb` entry point, taking the catalog for its `Arch` table).

---

## 9. Owner decisions (2026-12-07)

* Per-family crates as in §1.2, each in its **own repository** under
  github.com/rsemu, **independently versioned**, **no cargo workspace**.
* `rsemu` (this repository) is the CLI/frontend; library users depend on the
  family crates directly. Frontends go in a separate **`rsemu-host`** (§8.1).
* Downstream must be able to depend on only the families it needs (§6).
* The split crates start at **0.1.0** (§7 Q1): 0.1.x patch releases stay
  compatible, so a core fix does not cascade.
* Bootstrap publication goes through **release-plz, leaf-first**: each new
  repo's first release PR is merged by the owner in the topological order of
  §1.2, and release-plz publishes with the organization's token (this replaces
  the by-hand bootstrap in §5 B).

---

## 10. Corrections from executing A1–A3 (2026-12-08)

### 10.1 The crate map (A1)

* `scripts/split-cratemap.py`'s unit map (`M`, from the original scan)
  disagreed with §1.2 and §2 in five places: it put `dev/fdt` and
  `dev/apb_bridge` in `dev-platform` (§2.2 puts the FDT writer in core, §1.2
  row 5 puts the bridge in bus), `host/signal` in host (§2.4: core), `ffi` in
  the umbrella (§1.2 row 44: its own crate), and the seam halves of
  `host/display`, `host/audio`, `host/input` and `host/gdb/arch.rs` in host
  (§1.2 row 2: core). It now has a per-file override table `F` for these.
* `machine/catalog.rs` and `machine/migrate.rs` are mapped to the **umbrella**,
  not core: §1.3 makes the composed catalog and the full migration table the
  umbrella's, and only that mapping makes core's upward references visible.
  When A4/A5 empty `catalog.rs`, what remains of it is the umbrella's
  composition, so the mapping stays.
* The checker follows `pub use` re-exports to the defining file, and does not
  count a core file's `pub use` of an umbrella item (`machine::default_migrations`)
  as an edge: a path-preserving alias moves with the umbrella at extraction
  (§8.3). A14 keeps that exemption.
* The allowed graph is §1.2's column plus two edges the table omits:
  `dev-bcm2835 → cpu-arm` (its boards register the CPU) and `bus` for
  `dev-amiga`/`dev-mac` (no reference today). Every `cpu-*` may name
  `float`, `ir`, `jit`.

### 10.2 §2.5 is wrong about `fw-pcbios → dev-pc`

`dev-pc` depends on `fw-pcbios` (optionally, for `pc-at`'s generated BIOS), so
the pcbios tests that name `dev::pc::PC_AT` (`src/fw/pcbios/tests.rs`,
`src/fw/pcbios/platform/tests.rs`; 7 references) **close a cycle**. They
belong in the "move" rows: to `dev-pc`, or read the board text with
`include_str!` instead of through the device crate.

### 10.3 The A1 baseline

After A3, `python3 -I scripts/crate-boundaries.py --summary` reports **181 code
and 83 test references over 54 crate pairs**. Grouped by the step that
removes them:

| references | where | step |
|---|---|---|
| core → dev-{gb,nes,sms,snes,usb}: 13 | `host/input.rs` (`Pads`, `MouseSink`) | A7 |
| host → dev-*: 115 | the display/audio/input adapters under `host/` | A8 |
| core → cpu-*: 13 | the `Arch` statics in `host/gdb/arch.rs` | A9 |
| host → cpu-*: 25 | `host/trace.rs` | A10 |
| ffi → umbrella / dev-apple: 10 | `ffi/abi.rs` (catalog, `build_info`, ROM bytes) | A11 |
| dev-storage → dev-platform: 5 | `dev/flash/cfi.rs` → `dev::riscv::dt` | A6 |
| test edges: 83 | tests reaching the full catalog or `default_migrations` from core, host, cpu and device crates (65); cycle-closing device tests (18) | A12 |

The three code references A2 existed to remove (`machine/mod.rs` naming
`catalog::ShippedIncludes` twice, `Machine::load` calling
`default_migrations`) are gone.

### 10.4 The API §2.1 sketched, as built

* `BuildOptions::includes` is a **table**, `machine::Includes` (file stem →
  text, `Cow<'static, str>`), not a loader: options are passed by shared
  reference and reused, and an `IncludeLoader` takes `&mut self`. `&Includes`
  implements `IncludeLoader`. `Catalog::includes()` returns `Includes` rather
  than `impl IncludeLoader + '_`.
* `resolve_file` needed the same treatment as `build` (the sketch only named
  `build`): it now refuses every `include`, and `resolve_file_with(name, text,
  loader, options)` takes the loader. The CLI passes its options' table.
* `BuildOptions::migrations` is an `Arc<Migrations>`; the machine keeps it
  (`Machine::migrations()`, `set_migrations()`). A machine realized directly,
  or built from `BuildOptions::new()`, has an empty table.
* `CatalogEntry` and `BuiltinImage` moved into core (`machine::compose`);
  `machine::catalog` re-exports them.
* Registration methods are `add_machine`, `add_template`, `add_builtins`,
  `add_generated_firmware`: the sketch's `c.machine(&ENTRY)` collides with the
  `machine(name)` lookup. A board or template registered twice with the same
  text is accepted; the same name with different text is an error.
* The sketch's `firmware: BTreeMap<_, FirmwareGen>` is
  `GeneratedFirmware { slot, generate }` (`#[non_exhaustive]`, built with
  `GeneratedFirmware::new`): which slot the image goes in (`bios`) is the
  family's knowledge, not core's.
* `Migrations` has no `extend`, so the sketch's
  `c.migrations_mut().extend(rcc::migrations)?` is a `register` per step until
  A4 adds one, if it wants one.
* `Catalog::new()` is infallible (the builtins can't collide), and `Default`
  is `new()`. `compose::Hooks` exists, empty and `#[non_exhaustive]`.
* `catalog::compose()` (§1.3's `compose()`) exists already. It fills one
  `Catalog` from today's free functions under the family key `rsemu`, and a
  test asserts that every shipped board built through it has the free
  functions' state hash, at power-on and after running. A4 replaces its body
  with the families' `register` calls, and that test keeps checking it.

---

## 11. Corrections from executing A6–A7 (2026-12-08)

### 11.1 The device-tree seam (A6)

* In-tree home: `src/core/dt.rs` with `core::dt::{fdt, riscv, arm}`. `core`'s
  root becomes `rsemu-core`'s flat root (§1.1), so this is `rsemu_core::dt`.
  Because `core` is never feature-gated, the FDT writer and both seams now
  compile in every build; `dev-fdt` gates only the `dev::fdt` alias.
* The two seams **stay two**. `NodeKind` differs per architecture
  (`Clint`/`Plic`/`Syscon` against `Gic`/`Pl011`), `DtSource`'s second method
  differs (`dt_plic_source` against `dt_interrupt` returning an `IntSpec`), and
  each generator reads its own table (`riscv.dt`, `arm.dt`). Merging is still
  possible later but is not a move.
* §2.2's "the `#[cfg(feature = "dev-riscv")]` gates around those impls go
  away" is **wrong**: the gates decide whether a device publishes into a
  generator's table at all. Without them every PC build with a 16550 would
  open a `riscv.dt` host object. They stay, so `rsemu-dev-storage` (cfi) and
  `rsemu-dev-platform` (ns16550, virtio) need `dev-riscv`/`dev-arm` as
  feature names (a no-dependency feature is enough: the seam is in core).
* The moved enums (`NodeKind`) were not made `#[non_exhaustive]`: the
  generators `match` them exhaustively, and after Phase B they are in another
  crate. Decide that when the generators move.
* Boundary delta: 181 → 176 code references; `dev-storage → dev-platform`
  is gone.

### 11.2 The input/display/audio seams (A7)

* `host::input` gained `PadPort` (`set(port, mask)`), `PadHook { name, take }`
  (`#[non_exhaustive]`, built with `PadHook::new`; the `name` is the
  idempotence key, since `fn` pointers do not compare reliably),
  `take_pad(hooks, hosts)` and `PadPortSink`, the device-free version of
  `PadSink`. `Catalog::add_pad_hook` / `Hooks::pads()` hold the table;
  each console family's `register` (A4) adds its own hook; `PAD_HOOKS` is
  the umbrella's list of the same hooks, for `Pads::take`.
* Each console implements `PadPort` on its pad port and carries the
  translation (`dev/{nes/input, gb/joypad, sms/io, snes/input}.rs`), and its
  `pads` module gained `find(hosts)`, `port(hosts)` and `HOOK`.
* `Pads`, `PadSink`, `PAD_HOOKS` and the `MouseSink`/`mouse::capture` aliases
  are in `src/host/input/compat.rs`, mapped to the **umbrella**, and
  `host::input` re-exports them with `pub use crate::host::input::compat::*`
  (a core file's `pub use` of an umbrella item is exempt, §10.1). That is how
  the old paths survive without core naming a device.
* `MouseSink` and the mouse capture moved to `dev::usb::hid::pointer`.
* Two `pub(crate)` items in the seams were used by code that leaves core:
  `host::audio::gcd` (by every audio adapter; it was also gated on six device
  features) and `PixelFormat::channel_offsets` (by `host::vnc`). Both are now
  plain `pub`, and `gcd` is ungated. §4's list missed them because they are
  reached through `super::` and method syntax.
* `host/{chardev,clock,signal}.rs` and the audio seam files needed nothing:
  they had no device references. `accel → host::signal` is already an
  `accel → core` edge under the map. `host/display/mod.rs` and
  `host/audio/mod.rs` still *declare* the adapter modules; A8 moves those.
* Boundary delta: 176 → 163 code references, 53 → 48 crate pairs; every
  `core → dev-*` edge is gone (what is left from core is the `Arch` statics,
  A9).

---

## 12. Corrections from executing A4–A5 (2026-12-08)

### 12.1 A4: the family entry point

* Every family is `register(c: &mut Catalog) -> Result<()>`, under a family
  key named like its crate (`cpu-arm`, `dev-stm32`, `bus`). Where the family
  root already had a registry-level `register(&mut Registry)` (the twelve
  CPU roots, `dev::{usb, nes, snes, gb, sms, amiga, mac, pc, stm32, rp2,
  k210, nrf52, samd51, esp32, bcm2835, rcar}`), that one is renamed
  `register_classes`; the per-component `register`/`bind`/`schema(s)` below
  them are untouched. So §6's `rsemu_dev_stm32::register(&mut catalog)` is
  the shape Phase B extracts.
* `Catalog::add_classes(register, bind, schemas)` takes one component's trio,
  so a family's `register` is one line per component. `Registry` is `Clone`.
* The arms did not move "verbatim" into one function per family: a family
  whose members are gated independently and that has no module compiled for
  every member has no root to put them in. Those get a small, always-compiled
  registration module — `dev::{platform, storage, display, periph, secure,
  apple}` and `bus::family` — which Phase B makes the crate's root (or its
  `register`). `scripts/split-cratemap.py` maps them.
* A member gated on its own feature *under* a rooted family — `dev::mos`
  (`dev-mos8520`) under the Amiga, `dev::sgx` and `dev::navi` under the
  R-Car — is a family of its own (`dev-mos`, `dev-sgx`, `dev-navi`). The
  parent registers it when both are on; the composition registers it on its
  own otherwise. Folding it into the parent would drop its classes from a
  build that has the member's feature without the parent's.
* `dev::stm32::register` registers the STM32 classes under the feature list
  the catalog used, which is narrower than the one the module is compiled
  under (a `dev-stm32-dsi`-only build compiles the module and registered no
  class, and still does not).
* Every migration step is registered by its family; `default_migrations()`
  is the composed catalog's table, and `migrate.rs` keeps the docs and the
  test that lists the classes with steps.
* `catalog::compose()` is `families()` (one `#[cfg]` arm per family, under
  the feature its module compiles for) and nothing else. `registry()`,
  `bindings()`, `classes()`, `build_options()`, `machines()`, `machine()`,
  `templates()`, `builtins()`, `includes()`, `has_generated_bios()`,
  `generated_bios()` and `default_migrations()` are views of it, composed
  afresh per call. `classes()`, `machines()` and `templates()` were
  infallible and stay so: they panic if the families do not compose, which
  `compose()` and `registry()` report as an error first.
* Before/after check of A4: the four tables (registry, bindings, class
  schemas, migration steps per class) dumped sorted under `--all-features`
  and thirteen subsets (`std` alone, `dev-stm32-dsi`, `dev-mos8520`,
  `dev-sgx`, `dev-navi`, `dev-q35`, `dev-usb-hid`, `dev-wdc`,
  `machine-spi-flash`, `machine-stm32f407`, `machine-k210`,
  `machine-alphard-navi`, `machine-amiga-a500`) are identical to the
  pre-A4 tree's.

### 12.2 A5: boards

* Each family's boards are in `<family>/machines.rs` — the `CatalogEntry`
  statics (still `include_str!("../../../machines/…")`), chip templates,
  built-in images — and a `register` the family's calls, which adds each
  board under its `machine-*` feature together with **the families its
  description names**. That list was measured, not guessed: every shipped
  board was built through the full catalog and each device's class mapped to
  the family that registers it. `catalog::<STATIC>` are re-exports.
* The PC family registers the generated BIOS for `pc-at` and `pc-at-smp`
  (under `fw-pcbios` + `machine-pc-at`, as before, whether or not the SMP
  board is in the build).
* `catalog/tests.rs`'s `each_family_alone_builds_its_boards` replaces A3's
  comparison test: every family composed alone into an empty `Catalog`
  builds each of its boards, with the full composition's state hash at
  power-on and after running, and every shipped board belongs to some
  family.

Placements that differ from §1.2, each forced by a feature or the DAG:

| board | §1.2 | now | why |
|---|---|---|---|
| `m68k-mini`, `z80-mini` | mac, sms | `cpu-m68k`, `cpu-z80` | `machine-m68k-mini = ["cpu-m68k"]`: the Mac/SMS module is not compiled in a build that has the board |
| `mips-mini` | (none named) | `cpu-mips` | the core is all it needs |
| `ahci-mini`, `nvme-mini` | storage | `dev-pc` | their host bridge and PIC are `pc.pmc`/`pc.pic`; storage may not depend on pc |
| `spi-flash` | storage | `dev-stm32` | the flash sits behind `stm32.spi`/`stm32.octospi`; storage may not depend on stm32 |
| `usb-mini`, `xhci-mini`, `hub-mini` | pc | `dev-usb` | RISC-V boards around a USB controller; their features name no PC device |

`a64-mini` stays in `dev-platform` as §1.2 says (it is always compiled).

### 12.3 Board edges the target graph lacked

A family's boards need families §1.2's column omits. They are optional,
board-only edges (a family crate would carry them behind its `machine-*`
features), none closes a cycle, and `scripts/crate-boundaries.py`'s `DEPS`
now has them:

* `dev-platform → cpu-z80` (`ne2k-mini`), `→ dev-storage` (`riscv-virt`'s
  CFI flash). This breaks §1.2's "the shared device crates don't depend on
  each other" for boards only.
* `dev-usb → cpu-riscv, dev-platform` (the USB test boards).
* `dev-stm32 → cpu-riscv` (`spi-flash`).
* `dev-esp32 → dev-display, dev-storage, dev-usb`.
* `dev-bcm2835 → dev-usb, dev-display` (`raspi0`'s dwc2, `seedsigner`'s
  panel).
* `dev-rcar → cpu-arm, dev-periph, dev-platform` (`alphard-navi`).
* `dev-pc → dev-platform` (the q35 boards' and `pc64`'s 16550 and Linux
  boot stub).

### 12.4 What A4–A5 changed that can be observed

* `catalog::machines()` is in composition order (`families()` order, a
  family's boards in their former relative order), so the listing of
  `rsemu machines`, the browser's picker and the C ABI's machine index are
  in a different order. The validator's "this build has …" list of an
  unknown-class diagnostic is in composition order too. Nothing else
  changed: registry, bindings and migrations are `BTreeMap`s.
* Every free function in `catalog` composes the whole catalog per call.
  That is a cost for a caller in a loop — the wasm shim's
  `rsemu_machine_name(i)` composes once per index. A8's hook loops are the
  point at which bin and wasm should hold one `Catalog` instead.

### 12.5 The boundary report after A5

`python3 -I scripts/crate-boundaries.py --summary`: **163 code and 83 test
references over 47 crate pairs**, on top of A6–A7 (§11: 163 code references
over 48 pairs). A4–A5 changed no reference count; the one pair fewer is the
pcbios test that named `catalog::PC_AT`, which now reaches the board through
the re-export, in `dev-pc` — §10.2's cycle-closing test edge, now 8
references, instead of a separate `fw-pcbios → umbrella` pair. Family modules
gained no forbidden edge: the cross-family registrations are all in the target
graph (with §12.3's additions), and `catalog.rs`/`migrate.rs` (the umbrella)
only name families.

---

## 13. Corrections from executing A9–A11 (2026-12-08)

### 13.1 The gdb register maps (A9)

* In-tree homes: the descriptor types are `src/core/debug.rs`
  (`core::debug`, so `rsemu_core::debug` after §1.1's flat root), and each
  map is `cpu::<x>::gdb` beside the `save` it indexes: `cpu::arm::gdb` holds
  `ARM`, `A64` and `V7M` (each behind its own feature), `cpu::x86::gdb`
  holds `I386`, `AMD64` and `I8086`. The tests specific to one map moved with
  it. The shared little-endian helper is `core::debug::field`, and
  `RegDesc::int` / `Feature::at` became `pub`, because the maps that call
  them are in other modules.
* Registration is as §2.3 sketched, spelled `Catalog::add_gdb_arch(&ARCH)`
  (the same map twice is kept once); the slice is
  `Hooks::gdb_arches()`. The CPU modules had their own `register` by then
  (A4), so no separate `GdbArchHook` type was needed: a map is a `static`,
  and the hook *is* `&'static Arch`.
* "`for_class` / `for_cpu` / `all()` take the catalog's slice" became two
  layers. `core::debug::{for_class, for_cpu}` take `arches: &[&'static
  Arch]`. `host::gdb::arch` keeps `for_class(class)`, `for_cpu(class,
  bits)` and `all()` with their old signatures over the whole build's list,
  plus every type and map at its old path — and is therefore mapped to the
  **umbrella**, like `host/input/compat.rs` (§11.2). A test checks the
  composed catalog registers exactly that list and that lookups over either
  agree.
* `cpu.x86`'s two views were chosen by naming `cpu::x86::CLASS` in
  `for_cpu`. Core cannot name a CPU, so the rule is now generic: among a
  class's maps, the first (in registration order) whose program counter is
  as wide as the CPU's address space, else the first. For the maps in the
  tree that is exactly the old "AMD64 past 32 bits, I386 otherwise", and a
  test pins it; `cpu::x86::register` adds `I386` before `AMD64` so that
  `for_class` keeps answering with the narrow view.
* The stub could not keep a zero-argument constructor: `MachineTarget::new`
  is called from 44 places, many of them tests that realize a machine
  without a catalog, and nothing a `Machine` carries names its gdb maps.
  `MachineTarget::new(machine, arches)` and `gdb::serve(machine, arches,
  server, keep_going)` take the slice; callers pass
  `catalog.hooks().gdb_arches()` or `host::gdb::arch::all()`. (A `Machine`
  carrying its catalog's maps, as it carries its migrations since A2, would
  give the old signature back; not done, because every test machine built
  without a catalog would then lose its debugger.)
* The moved enums `RegType` and `Access` were not made `#[non_exhaustive]`,
  for §11.1's reason.

### 13.2 The trace's per-CPU capture (A10)

* The seam is `core::trace::cpu`: `TraceHook { name, install, collect }`
  (`#[non_exhaustive]`, `TraceHook::new`; `name` is the idempotence key, as
  for `PadHook`), plus what every collector shared: `capture` (the
  constructor interception, which used to be written out four times),
  `captured` (moved; `host::trace::captured` re-exports it), the capture
  `KIND`, and the row helpers `emit`, `kebab`, `row_name`, `paths_of`,
  `label`. It sits in core rather than in the hook table's file because a
  CPU module needs the helpers and cannot depend on host.
* Each collector is `cpu::<x>::trace::HOOK` behind exactly the features
  its arm had (`cpu::arm::trace` is A64's). The 68000's asymmetry is kept:
  the hook exists with `cpu-m68k-lift`, and writes rows only with `jit` too.
* `collect(machine, hosts, channels)` keeps its signature: the new
  `host::trace::install_hooks(options, hooks)` files the hooks it installed
  in the build's host objects (`(CAPTURE, "trace.hooks")`), and `collect`
  reads them back. `install(options)` is `install_hooks` over `TRACE_HOOKS`,
  the umbrella's list (`host/trace/compat.rs`), in the order the collector
  always wrote the families, because a header note's position is visible in
  the output. The catalog's `Hooks::traces()` is in registration order, so a
  frontend switching to it (A8's hook loops) may reorder the notes of a
  board with two traced families; none exists.

### 13.3 The C ABI's catalog (A11)

* §2.3's "replaced by `catalog.builtins(machine)`" needed §7 Q10's provider
  to have a catalog to ask. It is a **link-time hook** rather than an
  `export!` macro: `ffi/provider.rs` declares
  `__rsemu_ffi_catalog() -> Result<&'static Catalog>` and
  `__rsemu_ffi_build_info() -> String` in an `unsafe extern "Rust"` block,
  and the library the ABI is linked into defines them `#[unsafe(no_mangle)]`
  (the `getrandom` custom-backend pattern). That keeps every C entry point in
  `abi.rs` as plain functions — the header generator parses that file, and
  `include/rsemu.h` is byte-identical — and needs no macro to cross a crate.
  The unsafe scope is still `ffi`. rsemu's own definitions are
  `ffi/compose.rs` (mapped to the umbrella), which composes the catalog once
  per process. The two hooks are exported symbols of the C library; the
  header test that keeps every C export in `abi.rs` names them as its one
  exception.
* The ABI now binds an unbound slot's first built-in image from the catalog,
  for every board that registers one, instead of its own list of two. That
  adds `spi-panel`'s panel demo, which the CLI and the browser already
  offered.
* Phase B: `rsemu-ffi` needs `rsemu-core` only; a downstream's `cdylib`
  crate depends on it and on its families, and defines the two hooks.

### 13.4 The boundary report after A11

`python3 -I scripts/crate-boundaries.py --summary`: **115 code and 88 test
references over 33 crate pairs** (from 163 code and 83 test over 47 pairs
after A4–A5). A9 removed every `core → cpu-*` reference (13), A10 every
`host → cpu-*` one (25), A11 every `ffi → dev-apple` and `ffi → umbrella`
one (10 code, 2 test). Seven test references were added: the monitor's
tests now pass `host::gdb::arch::all()` (umbrella) to `MachineTarget::new`;
they already built their board through the full catalog, so A12 rewrites
them either way. What remains is A8's `host → dev-*` adapters and A12's test
edges.

---

## 14. Corrections from executing A8 (2026-12-08)

### 14.1 Where the adapters landed

§2.3 named `dev/<family>/scanout.rs`; `scanout` was taken (`dev::lcd::scanout`
is the RGB engine), so every adapter is named for its seam:

| old | now |
|---|---|
| `host/display/nes.rs`, `palette.rs` | `dev/ppu/display.rs`, `dev/ppu/palette.rs` |
| `host/display/{gb,sms,snes,amiga,mac,pc,rcar,bcm2835}.rs` | `dev/<family>/display.rs` |
| `host/display/lcd.rs` | `dev/lcd/display.rs` |
| `host/display/panel.rs` | `dev/lcd/panel_display.rs` |
| `host/audio/nes.rs` | `dev/apu/audio.rs` |
| `host/audio/{gb,sms,snes,amiga,mac}.rs` | `dev/<family>/audio.rs` |
| `host/input/{amiga,mac,navi}.rs` | `dev/<family>/input.rs` |
| `host/input/touch.rs` | `dev/periph/touch.rs` |
| `host/input/keypad.rs` | `dev/periph/keys.rs` |
| `host/input/tsc.rs` | `dev/stm32/tsc/keys.rs` |

`names_for` (host key → button names), which the STM32 TSC sink shares with
the keypad, went with the keypad into dev-periph: stm32 may depend on periph,
and host may not be depended on by a device family. The shared test files
were split: the NES and Game Boy halves of `host/display/tests.rs` and the
NES half of `host/audio/tests.rs` moved with their adapters; the seam tests
stayed.

The old paths are re-exports in `host/{display,audio,input}/compat.rs`, which
the crate map assigns to the umbrella (the §11.2 pattern), so
`host::display::nes::capture::install` and the rest still work. One path
narrowed: `host::display::palette` was compiled in every build and now
exists only with `dev-nes`, the feature of the module it lives in.

### 14.2 The hook types, as built

All three are `#[non_exhaustive]` with a `name` that is the idempotence key,
like `PadHook`; `Catalog::add_{display,audio,input}_hook` and
`Hooks::{display,audio,input}()` hold them.

* `DisplayHook { name, rank, install, take }`. §2.3's sketch had no `rank`,
  but a board can carry two display devices and the binary had an explicit
  precedence (a video chip, then an `lcd.scanout` engine, then a smart
  panel, then a BCM2835's framebuffer — a Pi with a display HAT shows the
  HAT). That precedence is the rank (`VIDEO`, `ENGINE`, `PANEL`,
  `FRAMEBUFFER`), and the table is kept sorted by it, ties in registration
  order. `host::display::{install_hooks, take_scanout}` are the loops.
* Panels: one hook per panel *family*, as §2.3 said, sharing the one capture
  table: the display family's (its own controllers), `stm32::ltdc`'s and
  `rp2::dvi`'s, through `panel_display::capture::install_classes`. The
  compatibility `host::display::panel::capture::{install, classes}` still
  cover every panel class in the build.
* `AudioHook { name, install, take }`, where `install` takes an
  `AudioRequest { listening, span }`. The sketch had no request, but what an
  interception does depended on the frontend: the binary sized the NES ring
  for the whole run and switched the other chips' recording on only under
  `--record-audio`; the browser sized it to `DEFAULT_SAMPLE_BUFFER` and
  always recorded. That knowledge is now the chip's own hook, and the
  frontends only say what they are doing (`idle()`, `for_run(span)`,
  `listening()`). No rank: no machine has two sound chips a host would mix.
* `InputHook { name, rank, install, open }` for the sinks that are not the
  seam's own (the `keyboard` port's `KeyboardSink` and the pads, which have
  `PadHook`). `install` is a no-op unless built `.with_install(f)` — only the
  USB mouse, the BU21023 and the navi's buttons intercept a constructor. The
  rank (`HID`, `PERIPHERAL`, `TOUCH`, `BUTTONS`) keeps the order the binary
  opened its sinks in. `host::input::{install_hooks, open_sinks}` are the
  loops.

### 14.3 The frontends

* The binary's `install_capture`, `take_scanout`, `take_audio` and
  `input_sinks` iterate the hooks of one `Catalog`, composed once per
  process (`shipped()`, a `OnceLock`) — which also answers §12.4's
  per-call rebuild for the binary's registry, build options, board lookup
  and generated firmware. The pads go through `take_pad` and a
  `PadPortSink`. gdb (`host::gdb::arch::all()`) and trace
  (`host::trace::install`) still use the umbrella's lists from A9/A10, not
  the catalog's tables; switching trace would reorder its header notes
  (§13.2).
* vnc and window take a `Box<dyn Scanout>` and sinks from the binary and
  needed no change: they never named an adapter.
* The wasm shim keeps its catalog in a `Global` slot of its own (composed on
  first use, not under the state lock) and loops over the display and audio
  hooks. Observable: a browser build now shows every display family the
  build has (it knew the NES, PC, `lcd.scanout`, Game Boy and Master System)
  and plays every sound chip (it knew the NES, Game Boy, Master System and
  Amiga). Input is unchanged there (it drives pads and the keyboard only).
* The `catalog::` free functions still compose per call; their remaining
  callers are tests and the compatibility surface. Caching them would need a
  `no_std` once-cell in core, for a cost only a caller in a loop pays.

### 14.4 The catalog's order (§12.4)

`catalog::ORDER` is the pre-split declaration order of the boards, and
`compose()` arranges its boards by it with `Catalog::order_machines`
(listed names first, the rest in composition order). `rsemu machines`, the
browser's picker and the C ABI's indices are back in the old order. A new
board appends its name; one that does not is listed after the rest,
deterministically. A test checks the listing follows `ORDER`, and that every
name in it is a board of the full build.

### 14.5 The boundary report after A8

`python3 -I scripts/crate-boundaries.py --summary`: **0 code and 88 test
references over 22 crate pairs** (from 163 code over 47 pairs before A8 and
A9–A11; A8 alone removed the 115 `host → dev-*` references). No code edge
leaves the target DAG; every remaining reference is a test edge for A12 —
the moved adapters' tests that build through the full catalog now count as
`dev-{gb,nes,pc,…} → umbrella` instead of `host → umbrella`.

---

## 15. Corrections from executing A12–A13 (2026-12-08)

### 15.1 The test edges (A12)

`scripts/crate-boundaries.py` reports **0 test references** (from 88). The
`#[test]` count over `src/`, `tests/` and `benches/` is 14108 before and
after; `cargo test --all-features --lib` runs 12445, all passing.

Moved to the family that owns the device:

| tests | from | to | how |
|---|---|---|---|
| the RP2350's RCP and DCP on two M33 cores (8) | `cpu/arm/v7m/v8mtests.rs` | `dev/rp2/coproc_tests.rs` | with a copy of the part of the v8-M harness they use (a RAM, a vector table, `with_sys` pokes: all `pub` API) |
| the firewall-fenced lift/interpreter lockstep cases (5) | `cpu/arm/v7m/liftdiff/tests.rs` | `dev/stm32/firewall/liftdiff.rs` | the harness no longer names the firewall: a `Case` takes any `liftdiff::Fence` (a bus filter put in the core's path, observed through `Fenced`), and the STM32 side implements it for `st.firewall` |
| the real-`pc.lapic` half of the local-controller tests (12) | `cpu/x86/tests/local_apic.rs` | `dev/pc/apic/cpu_tests.rs` | on the core's protected-mode harness, now `cpu::x86::testkit` (§15.2) |
| GM65 behind an STM32 USART (1), `st.i2c-v2` behind `i2c.bridge` (1), the QSPI PSRAM behind an OCTOSPI (9) | `dev/{gm65,i2c_bridge,psram}/tests.rs` | `dev/stm32/{usart/gm65_tests,i2c_v2/bridge_tests,octospi/psram_tests}.rs` | with local copies of the small rig and of the part's opcodes (datasheet facts), rather than exporting periph's or storage's test helpers |
| two NES-PPU refusals, two watchdog-requested resets | `machine/tests.rs` | `dev/ppu/tests.rs`, `dev/watchdog/tests.rs` | §2.5 missed them: they named no device by path, only by class name through the full catalog |

§2.5 said the firewall half goes to `rsemu-dev-stm32/tests`, the
integration-test directory. It cannot: it is the lockstep harness's cases,
and the harness is the core's unit-test code. The same holds for the x86
harness. Both are now `#[doc(hidden)] pub` under `test-support` (§15.2), so
Phase B gives the family a dev-dependency on the CPU crate with that
feature. The RP2 cases needed only a dozen lines of harness, so those were
copied instead.

Rewritten in place to compose only what they need: the platform's
`dev/{riscv,arm}` board tests (a local `mod catalog` in the shape of the old
free functions, over `dev::platform::register`), the Apple 1 and Ben Eater
boards, the Game Boy and SMS conformance runners, the RP2 QMI boards (RP2
plus storage) and register sweep, the STM32 DMA board, the 65C816 board, and
the host frontends' tests: monitor (Apple and PC composed once, and the gdb
maps taken from that catalog instead of `host::gdb::arch::all()`), trace,
vnc (an empty `Catalog` has the RAM it needs), and the PC, NES and Game Boy
display and audio adapters' tests, which A8 had meanwhile moved to their
families (`dev/pc/display`, `dev/{ppu,gb}/display`, `dev/{apu,gb}/audio`;
§14.5 counted them as `dev-* → umbrella`). The Game Boy audio board names the
SM83 and no `machine-*` feature brings it, so that test composes the core's
family as well. The thirteen `default_migrations()` callers use their
component's own `migrations` table, which is what each tested.

* The pcbios tests read `machines/pc-at{,-smp}.machine` with `include_str!`
  rather than through `dev::pc` (§10.2's second option), so they no longer
  need `dev-pc`. After the split the two files are test fixtures of
  `rsemu-fw-pcbios`; the tests there are what notice them drifting from the
  board.
* `X86::intc_notice()` is a new `#[doc(hidden)]` accessor: one moved test
  counted the notice's references through a private field.
* A few moved tests are gated more loosely than before, never more tightly:
  the PPU refusals drop `dev-nes` (their module has it), the pcbios tests
  drop `dev-pc` and `machine-pc-at-smp`.
* `tests/` was not touched. Its files that belong to one family (§1.3) still
  compose the full catalog; that is allowed (they are the umbrella's until
  Phase B moves them) and rewriting them is part of each extraction.

### 15.2 Cross-crate internals (A13)

`crate-boundaries.py --visibility` lists every reference from one crate to
an item of another that is declared narrower than `pub`, code or test (a
dev-dependency sees only `pub` too). It reads declarations: the modules on
the path and the item it ends in; a field or a method is still the
compiler's to find at extraction. It reports **0**. What it found, and what
was done:

* A new feature, **`test-support`**, documented in `Cargo.toml` and listed
  in `core::build::FEATURES` (not in `full`). Under it, and under `cfg(test)`
  as before: `core::trace::{counting_exceptions, CountingExceptions}`
  (`#[doc(hidden)] pub`, as §4 planned); `cpu::x86::testkit`, the
  protected-mode harness (`Pc`, `pc386`, `at`, `rights`, `descriptor`,
  `gate`), moved out of the core's `tests.rs`; and
  `cpu::arm::v7m::liftdiff`, the lockstep harness, its items `pub` (its
  `Rng` stays `pub(crate)`). A family's `[dev-dependencies]` entry turns it
  on after the split.
* `dev::dw_apb_i2c` is `#[doc(hidden)] pub mod`, and **every** item in it
  is `pub`, not just §4's `Config` and `Engine`: both chips call `Engine`'s
  methods and fill `Config`'s fields, `rp.i2c` implements the `Lines`
  trait, and its tests name the register offsets.
* `host::trace::HOOKS` (the host-object key `install_hooks` files under) is
  `#[doc(hidden)] pub`: `host/trace/compat.rs` is the umbrella's, and its
  test reads the key.
* A trap for the rest of Phase B: a module that becomes `pub` gets its docs
  checked by `cargo doc -D warnings`, and an outer `///` comment on its `mod`
  declaration made the intra-doc links in its inner `//!` docs fail to
  resolve. The declaration's comment is a plain `//` now.

### 15.3 The boundary report after A13

`python3 -I scripts/crate-boundaries.py --summary`: **0 code and 0 test
references over 0 crate pairs** (from 0 code and 88 test after A8, §14.5),
and `--visibility` finds no reference to an item narrower than `pub`. The
`#[test]` count is 14108 before and after (A8 added four). A14 can flip the
check to `--strict`, and run `--visibility --strict` beside it.

---

## 16. Phase B as executed (2026-12-08)

### 16.1 What exists

* **44 crate repositories** under github.com/rsemu, one per row of §1.2 (as
  corrected by §10–§15), each a standalone crate at **0.1.0** with no
  workspace: `rsemu-float`, `-core`, `-ir`, `-jit`, `-bus`, `-host`, the
  twelve `-cpu-*`, `-usermode`, `-accel`, `-fw-pcbios`, `-dev-platform`,
  `-dev-storage`, `-dev-display`, `-dev-periph`, `-dev-usb`, `-dev-secure`,
  `-dev-{stm32,rp2,esp32,k210,samd51,nrf52,bcm2835,rcar,pc,amiga,mac,gb,sms,snes,nes,apple}`
  and `-ffi`. Every one builds and passes fmt, clippy `-D warnings` (all
  features and no default features), the `no_std` build, and `cargo test`
  with all features and with the defaults, locally against its siblings.
* **`rsemu/.github`**: the reusable `crate-ci.yml` (fmt, clippy, tests, MSRV,
  `no_std`, the three wasm targets, clippy on macOS/Windows/aarch64 runners,
  the dependency policy, rustdoc), `release-plz.yml`, the `patch` action and
  `scripts/deps-policy.py`. Each crate's `ci.yml`/`release-plz.yml` is a few
  lines calling them.
* **`rsemu/rsemu-dev`**: `crates.toml` (release order), `clone-all.sh`,
  `gen-patch.py`, and `split/` — the extraction (`extract.py`), the
  hand-made follow-up commits per crate (`split/fixes/`, reapplied by
  `redo.sh` after re-extracting from a newer monolith), the local gate
  (`check.sh`) and the two `non_exhaustive` autofixers.
* Extracted from rsemu master **6b8a77ac**; `dev-stm32` was re-extracted
  after #216 landed, the others at a9aecf20, which differs from 6b8a77ac
  only under `dev/stm32` and `machines/stm32h7*`.

### 16.2 Before publication: the patch mechanism

Until a crate's rsemu dependencies are on crates.io, CI's `patch` action
runs `gen-patch.py --git --unpublished --manifest Cargo.toml`, which writes a
`.cargo/config.toml` `[patch.crates-io]` pointing exactly the unpublished
crates the manifest reaches at their git repositories (master). Once all are
published the table is empty and the step is a no-op; it can then be dropped
from the workflows. Locally, `gen-patch.py --path DIR` writes the same table
over side-by-side checkouts, one level above them.

### 16.3 Release

`release_always = false` in every `release-plz.toml`: pushes open release
PRs, only merging one publishes. Release-plz would otherwise put every rsemu
commit that touched a crate's files into its first changelog entry
(breaking labels from 0.0.x included), so the changelog body writes a fixed
"split out of rsemu" entry for 0.1.0 and release-plz's usual one after.

**Merge order** (`rsemu-dev/crates.toml`): §1.2's, except that crates.io
wants dev-dependencies published too, so `rsemu-host` (its monitor and trace
tests boot Apple 1 and PC/AT boards), `rsemu-dev-nes` (its display tests
write PNGs with `rsemu-host`) and `rsemu-ffi` (its tests compose the Apple,
NES and PC families) go last, in that order.

### 16.4 Deviations from the design

* **Crate roots.** As §1.1, plus: a dependency that is a family of several
  modules (`dev-storage`, `-platform`, `-display`, `-periph`, `-secure`,
  `-apple`, `-rcar`, `-amiga`) is glob-imported into the `dev` shim; a root
  name the crate's own root file defines (`jit::host`, `accel::cpu`) is not
  shadowed, and `crate::cpu::x86` in `rsemu-accel` names `rsemu_cpu_x86`
  directly. Mechanical rewrites in every file: `crate::{Error,Result}` →
  `crate::core::…`; a bare `core::` → `::core::` (the root's `core` alias
  reaches every `use super::*`); `super::` chains that climb out of the
  crate → `crate::<old path>::`; `pub(in …)`/an escaping `pub(super)` →
  `pub(crate)`; `rsemu::…` paths in doctests → the crate that has the item.
* **Whole-crate gates.** A crate whose module was gated in the monolith
  carries the gate as `#![cfg(…)]`; with a single-feature gate the feature is
  in `default` (`default = ["std", "cpu-riscv"]`). `rsemu-float` has none
  (its source must not say the word, a test reads it back).
* **Features** (§3). Same names. A name owned by another crate is a mirror
  when the crate depends on its owner, and a plain flag otherwise (for
  example `dev-riscv` in `rsemu-dev-storage`, which its owner
  `rsemu-dev-platform` turns on there with a weak `rsemu-dev-storage?/…`).
  Every feature also forwards to each dependency declaring the same name,
  and turns on the owners of every feature its monolith closure reaches.
  Optional sibling dependencies are enabled through a feature named after
  them (`rsemu-dev-storage = ["dep:rsemu-dev-storage"]`).
* **`#[non_exhaustive]` across crates** (§4 did not anticipate it): it binds
  nothing inside one crate, and does once split. ~400 struct literals and
  struct-update expressions over `AccessConstraints`/`MemAttrs` became
  `with_*` builder chains (`rsemu-core` gained `with_min`, `with_max`,
  `with_allow_bulk`, `with_drives_data_bus` and `EntropyReading`'s
  builders; `rsemu-ir` gained `Stretch::new`), and matches over another
  crate's enum gained a wildcard arm that panics (every variant that exists
  is still matched above it). The C ABI's status mapping documents that a
  new `rsemu-core` error now reaches `RSEMU_PANIC` instead of breaking its
  build.
* **Moved or adapted tests**: the scan-code agreement test (core's set-2
  table against the PC KBC's translation) moved to `rsemu-dev-pc`;
  `rsemu-ffi`'s tests define the two provider hooks themselves over the
  Apple, NES and PC families; `rsemu-host`'s gdb test names
  `core::debug::Arch`; `camera::Scene::set` is `#[doc(hidden)] pub` (the
  BCM2835's VCHIQ calls it).
* **Graph.** `dev-usb → dev-storage` (`dev-usb-msd` implies `dev-ata-disk`)
  was missing from §1.2/§12.3.
* **Not moved yet**: `tests/` (integration tests), `benches/` and `fuzz/`
  stay in this repository, where they keep running against the monolith
  until it depends on the crates (§16.5). The per-crate unit tests and
  doctests moved with their files. Docs and scripts went per §1.3.
* **History** follows each file across the renames `git log -M` sees; a
  file Phase A rebuilt rather than renamed starts at that commit.
  `filter-repo` dropped `src/dev/sms/sdsc.rs` and
  `docs/platforms/master-system.md` from the filtered history for reasons not
  established; the extraction copies any such file from the monolith, so the
  trees are exact and only those two files' history is missing.
* **rustdoc** is built in CI without `-D warnings` (`docs-strict` input,
  off): §4's upward intra-doc links are not rewritten yet.
* `rsemu-dev-nes`'s LICENSE carries Michael Fogleman's notice (no source
  file did).
* CLAUDE.md's "baseline shows only `rsemu`" needs the §3.3 amendment; the
  split crates' CI checks the amended rule.

### 16.5 Follow-up for this repository (not done)

Once the leaf crates are published (in `crates.toml` order):

1. Per crate, leaf first (§5 step 5): delete its files here, add
   `rsemu-<x> = { version = "0.1", optional = true, default-features = false }`,
   forward each of its features (`dev-stm32-i2c = ["rsemu-dev-stm32/dev-stm32-i2c"]`,
   the gate features also turning on `dep:`), and re-export it at the old
   path (`pub mod dev { pub use rsemu_dev_stm32 as stm32; … }`) so the
   remaining in-tree code, `src/bin`, `src/wasm.rs` and `tests/` still
   resolve. `rsemu-core` goes first: every family's types are rsemu-core's,
   so the CLI cannot use a family crate while it still has its own core.
   Then the rest in `crates.toml` order.
   **Done** against the 0.2 series, one commit per crate. As executed: a
   crate whose module was not feature-gated here (`bus`, `cpu-arm`, the
   `dev-{platform,storage,display,periph,secure,apple}` families, `host`) is
   a plain dependency rather than an optional one, because the catalog
   registers it unconditionally; the composition files that sat inside a
   moved module stay as modules beside a glob re-export (`host::gdb::arch`,
   `host::trace`'s hook table, `ffi/compose.rs`); and the external crates
   only the moved code named (`oxideav-png`, `minifb`, `fstool`, `pktkit`,
   `purecrypto`, `oscall`) are no longer dependencies here.
2. `catalog::compose()` calls each family crate's `register`; `ffi/compose.rs`
   stays the C library's provider over it.
3. Move `tests/`, `benches/` and `fuzz/` to the crates that own the boards
   (§1.3), checking test counts per crate; keep the cross-family ones here.
4. Drop the `patch` step from `rsemu/.github` once nothing is unpublished,
   and switch each crate to crates.io trusted publishing.
5. B45 (§8.4): hide or drop the compatibility re-exports.

### 16.6 Released (2026-12-10)

All 44 crates are on crates.io. Before publication every repository was
resynced from rsemu master (b356dcea, then ec67ebe7/85641903 for
`rsemu-core`) with rsemu-dev's `split/` tooling, as ordinary commits on top
of each repository's history: the MDMA/JPEG, C011 bridge, DMA `EN`, H7
USART DMAMUX/clock, ULPI, OPTIGA pin, v7-M JIT, scheduler clock-change and
timer fixes, the KVM backend through `oscall`, and the 1.95 MSRV.

* **Versions.** `rsemu-float`, `-core`, `-ir` and `-bus`, already published
  at 0.1.0, are at **0.1.1**, and so is `rsemu-cpu-arm`; the other 39 are at
  **0.1.0**. `rsemu-cpu-arm` 0.1.0 excluded `src/v7m/liftdiff.rs` from its
  package although `test-support` declares it (rsemu-dev-stm32's firewall
  tests run through it); 0.1.1 ships it, and its semver check was off for
  that one release because the broken 0.1.0 could not serve as a baseline.
  `rsemu-cpu-arm` and `rsemu-dev-stm32` ask for `rsemu-core = "0.1.1"`, whose
  API (the space's aliasing and forwarding passages) they use.
* **Order as executed**: `crates.toml`'s, as a topological order over normal
  *and* dev-dependencies (crates.io refuses an upload whose dev-dependency it
  does not know), which moved `rsemu-dev-storage` ahead of
  `rsemu-dev-platform` and `rsemu-accel` after both. A crate was merged as
  soon as everything it names was published, so the tiers overlapped: the
  CPU cores that need only `rsemu-core`/`rsemu-float`, `rsemu-fw-pcbios`
  and the small families went out alongside `rsemu-ir`/`-jit`/`-bus`;
  `rsemu-host`, `rsemu-dev-nes` and `rsemu-ffi` were last, in that order.
* **What it took.** crates.io's new-crate limit (one about every ten
  minutes after a short burst) paced the run; a release whose upload got a
  429 or a 5xx was retried by rerunning its release job, one at a time, so
  the release PR stayed the only path to a publish. cargo-semver-checks
  found `ClockControl` had lost `UnwindSafe`/`RefUnwindSafe` to the
  turn-ending callback, which would have made `rsemu-core` 0.2.0 under
  dependents asking for 0.1; ec67ebe7 restored them. The shared CI's MSRV
  job builds on 1.95, and its dependency policy permits `oscall`
  (Linux x86-64 only and optional in `rsemu-accel`).
