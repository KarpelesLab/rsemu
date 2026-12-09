# Building, testing and embedding

The short version is in the top-level [`README.md`](../README.md#build). This
page has the rest: the gate script, fuzzing, the WebAssembly module, the C ABI,
and what the crate depends on.

## The gate script, fuzzing, WebAssembly and the C ABI

`scripts/check.sh` is the whole CI workflow as one command, so "I ran the
tests" and "CI is green" stop being different claims. It prints one marked
summary at the end and exits non-zero if any stage failed; `--list` names the
stages and any of them runs alone.

`fuzz/` is a separate crate — detached from the workspace, so `libfuzzer-sys`
never appears in `rsemu`'s dependency tree — and it carries **twenty-nine
targets**: the `.machine` parser, the snapshot container and the migrations that
read an old one, the qcow2/DfuSe/ADF image parsers, three lifter differentials
against the interpreters that are their oracles, and every MMIO surface that has
acquired one. None of it is a merge gate, deliberately: thirty seconds a target
finds nothing a real campaign would, so a daily job runs them for *drift* and
[`fuzz/README.md`](../fuzz/README.md) has the command for the hour-long phase-2
gate. That job now reports **every** failing target rather than the first, which
is not a tidiness fix — it was `set -e` and died on `blk_image`, fourth of
twenty-nine alphabetically, with three further targets red behind it for weeks:
one of them a remotely reachable panic in the RFB server and one a reference
cycle leaking a whole address space.

WebAssembly — no `wasm-bindgen`; the module is instantiated directly and
strings cross as a pointer/length pair read from exported memory:

```sh
# the minimal module: the ABI boundary and nothing else
cargo rustc --crate-type cdylib --target wasm32-unknown-unknown \
    --no-default-features --features wasm --release

# the demo the browser page runs — adds the machines it offers
cargo rustc --crate-type cdylib --target wasm32-unknown-unknown \
    --no-default-features --features demo --release
cp target/wasm32-unknown-unknown/release/rsemu.wasm web/public/
cd web && npm ci && npm run build && python3 -m http.server -d dist 8080
```

The C ABI — `rsemu run` as twenty-three `extern "C"` functions, so a program
that is not written in Rust can build a machine, run it for an amount of
virtual time, read and write its memory, snapshot it and hash it:

```sh
cargo rustc --lib --release --features ffi --crate-type staticlib
cargo rustc --lib --release --features ffi --crate-type cdylib
```

The header is [`include/rsemu.h`](../include/rsemu.h). It is **generated** from
`src/ffi/abi.rs` and compared against it by `cargo test --features ffi`, so it
cannot drift; regenerate it with `RSEMU_UPDATE_HEADER=1`. There is no cbindgen
— the dependency policy has no room for one.

See [`web/README.md`](../web/README.md). MSRV is 1.91, pinned by a CI job so it
stays a checked claim.

## Built on

The default `cargo tree` is exactly `rsemu`. An **`--all-features` build carries
twelve crates besides it, and eight of those are Karpelès Lab and MIT**:
[`pktkit`](https://github.com/KarpelesLab/pktkit-rs) (all networking),
[`fstool`](https://github.com/KarpelesLab/fstool) (block devices, qcow2,
partition tables, and read-write ext/FAT/exFAT/NTFS/XFS/HFS+),
[`compcol`](https://github.com/KarpelesLab/compcol) (image + snapshot
compression), [`purecrypto`](https://github.com/KarpelesLab/purecrypto),
`oxideav-png` (`--screenshot`), [`oscall`](https://github.com/KarpelesLab/oscall)
(the raw syscalls under `accel-kvm`), and `intl` and `charcode`, which
`fstool` reaches for. The other four are one chain — `fstool → uuid (v4) →
getrandom → libc, cfg-if` — so `libc` arrives through *randomness* rather than
through an `ioctl`, and making `uuid`'s `v4` optional upstream would take all
four out at once. That list was **33 crates two releases of `fstool` ago, then
23, then 11**, and `oscall` is the twelfth; `Cargo.toml` records what each step
dropped.

`purecrypto` is the newest of them, and it arrived for a reason the dependency
policy did not predict. It is named there for **disk and snapshot encryption**,
and for that it is still a seam and not a dependency: `src/core/state.rs`
carries the integrity and encryption fields in the container header and says, at
the point where the encrypted path would be, that this build does not implement
it. What actually links the crate is `dev-atecc` — a **Microchip ATECC508A/608**
crypto authentication chip on I²C or on a single wire — which needs SHA-256,
HMAC, AES-128 and P-256 to answer its own command set honestly — and
`dev-optiga`, the **Infineon OPTIGA Trust M**, which adds SHA-384/512, AES-CCM
and CMAC from the same allocation-free modules, and `dev-tropic01`, Tropic
Square's **TROPIC01** on SPI, which adds X25519, Ed25519, AES-256-GCM and KMAC.
Every "random" byte and every generated key on those parts comes from the
board's `seed`, so two runs deal the same keys and hash the same.

[`noroi`](https://github.com/KarpelesLab/noroi) is *not* among them. It was
listed here for a monitor TUI that has not been built and is not planned: the
commands such a UI would carry already answer over GDB's `monitor`, and noroi's
`std` layer is Linux-only by construction, so it could not be in the
`--all-features` build our macOS and Windows jobs test. The reasoning is in
[`docs/system/debug-protocols.md`](system/debug-protocols.md).
