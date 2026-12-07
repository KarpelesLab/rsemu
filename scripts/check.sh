#!/usr/bin/env bash
# Run what CI runs, locally, and say plainly which parts failed.
#
# Two problems this exists for.
#
# The first is that "I ran the tests" and "CI is green" were different claims
# and nobody could tell which one they had. The gates live in
# `.github/workflows/ci.yml` and were reachable only by pushing. Every stage
# below is the same command that workflow runs, so a green run here means the
# same thing.
#
# The second is legibility. A sweep over a hundred features prints tens of
# thousands of lines, and a failure two thirds of the way up scrolls off; a
# `std`-only construct reached master twice because a summary line was not
# read. So: nothing here parses test output — a step's verdict is its exit
# status and nothing else — and the summary is printed last, marked, and
# repeated as an exit code. `test result: ok. N passed; M failed` has the
# failure count in field *six*, and a gate that counted field seven let a red
# build through once already. Do not count fields. Use `$?`.
#
# One failure shape that is never a code failure.
#
# If a stage fails with `could not execute process ... (No such file or
# directory)` naming a test binary, or a test reports `never executed`, two
# builders shared one target directory and one deleted the other's binaries
# mid-run. A real regression never has that shape. It has happened three times:
# two `check.sh` runs started in one worktree, an unscoped `pkill` that killed a
# sibling agent's build, and an orphaned run that survived a `pkill -f` because
# it had been invoked as `bash ./scripts/check.sh` and the pattern did not
# match. Do not chase it as a defect -- give each concurrent run its own
# `CARGO_TARGET_DIR`, and kill by working directory
# (`readlink /proc/$pid/cwd`) rather than by command-line pattern, which misses
# a relative invocation and can match somebody else's.
#
# Usage:
#   scripts/check.sh              the per-commit set: fast, test, wasm, combos
#   scripts/check.sh --all        everything, including the full feature sweep
#   scripts/check.sh fast test    named stages only
#   scripts/check.sh --list       what the stages are
#
# Stages:
#   fast     fmt, generated machines, both clippy configurations, rustdoc,
#            the dependency policy, the crate-boundary report
#   test     --all-features, the default build, --no-default-features
#   wasm     all three wasm targets, plus the browser cdylib
#   combos   the derived no_std feature-*combination* builds (see below)
#   crosshost  the replay gate on a second architecture (32-bit)
#   wasm-threads  the suite *executed* on wasm32-wasip1-threads (needs wasmer)
#   sweep    every feature on its own — long; CI runs it on its own job
#   fuzz     `cargo fuzz build` (needs a nightly and cargo-fuzz)
#   long     the engine-divergence long run (needs a fetched arm64 kernel for
#            its real leg; nightly in CI, not in --all)
#   qemu     ROADMAP.md phase 8's other half: rsemu against QEMU on the same
#            guest, wall clock, black-box (needs a fetched kernel and a
#            qemu-system on PATH; minutes per repetition, so not in --all)
#
# `combos` is the one that is not a copy of an existing CI step. Cargo features
# are additive, so `--all-features` compiles every conjunction of them — but it
# also turns on `std`, and a one-at-a-time sweep never turns two features on at
# once, so code gated on a *pair* of `no_std` features had never been compiled
# without `std`. `scripts/feature-matrix.py` derives those pairs from the tree
# rather than from a list somebody maintains; `feature-matrix.py plan` explains
# what it found.

set -uo pipefail

cd "$(dirname "$0")/.."

# One-shot builds never reuse an incremental cache, and on a machine running
# several worktrees the caches were the single largest thing on the disk —
# larger than every compiled artifact put together. Off here; CI sets the same.
export CARGO_INCREMENTAL="${CARGO_INCREMENTAL:-0}"
export CARGO_TERM_COLOR="${CARGO_TERM_COLOR:-always}"
export RUSTFLAGS="${RUSTFLAGS:--D warnings}"

STAGES=(fast test wasm combos crosshost wasm-threads sweep fuzz long qemu)
DEFAULT_STAGES=(fast test wasm combos)

bold() { printf '\033[1m%s\033[0m\n' "$*"; }

# A failed build on a full disk is not a failed build. This project has already
# once read a hardware fault as memory pressure; a linker that ran out of space
# reads as a compile error just as convincingly, so the number is printed
# before anything runs and again beside any failure.
disk_free() { df -h . | awk 'NR==2 {print $4 " free of " $2 " (" $5 " used)"}'; }
disk_free_gb() { df -Pk . | awk 'NR==2 {print int($4 / 1048576)}'; }

# Every feature set has its own metadata hash, so no sweep iteration can ever
# reuse the previous one's artifacts — they only accumulate. A hundred of them
# is about 85 GB in one target directory, which is most of how a checkout here
# reached half a terabyte. Dropping just this crate's artifacts between
# iterations therefore costs nothing that would have been reused, and turns the
# sweep's footprint from O(features) into O(1). Set RSEMU_SWEEP_KEEP=1 to keep
# them (for bisecting a sweep failure, where the second run should be fast).
#
# Only the sweep does this locally. The five combination builds are few enough
# that the ~4 GB is not worth throwing away the working tree's own artifacts
# with it; CI cleans after those too, because a fresh runner has nothing to
# preserve and fourteen gigabytes to spend.
sweep_clean() {
  [ -n "${RSEMU_SWEEP_KEEP:-}" ] || cargo clean -p rsemu >/dev/null 2>&1 || true
}

# A build that ran out of disk fails like a build that is broken. This project
# has already once read a hardware fault as memory pressure; stopping with a
# clear message beats producing a hundred lines of misleading compiler output.
DISK_FLOOR_GB="${RSEMU_DISK_FLOOR_GB:-20}"
disk_guard() {
  local free
  free=$(disk_free_gb)
  if [ "$free" -lt "$DISK_FLOOR_GB" ]; then
    bold "STOPPING: only ${free} GB free, floor is ${DISK_FLOOR_GB} GB."
    echo "A failure from here would be about the disk, not about the code."
    echo "Set RSEMU_DISK_FLOOR_GB to override."
    exit 2
  fi
}

RESULTS=()
FAILED=0

# Each verdict is printed twice: once here, right after the step, so a long
# run says what happened as it happens, and once in the summary at the end, so
# it is all in one place. The summary alone was not enough — that is precisely
# the line that got scrolled past.
record() {
  RESULTS+=("$1")
  bold "    <-- $1"
}

run() {
  local name="$1"; shift
  bold "==> $name"
  printf '    %s\n' "$*"
  if "$@"; then
    record "ok    $name"
  else
    local rc=$?
    record "FAIL  $name (exit $rc, disk: $(disk_free))"
    FAILED=$((FAILED + 1))
  fi
}

# Run `cargo test` with a libtest name filter, and fail if the filter matches
# nothing.
#
# libtest treats "no test matched" as success: `running 0 tests`, exit 0. So a
# leg that names one test is green for ever after that test is renamed, moved
# behind a `cfg`, or has its file gated on a feature the leg does not pass —
# which has already happened here once (`stage_long_m68k` says how). The
# listing is asked for first and must contain the name; only then is the test
# run. That is one extra process, not an extra build: both invocations compile
# the same binary.
#
# Not a breach of "nothing here parses test output". The verdict of the run is
# still its exit status; what is read is `--list`, whose `path::name: test`
# lines are libtest's own listing, and it is read into a variable rather than
# piped into `grep -q`, which under `pipefail` fails the pipeline whenever grep
# closes the pipe before the producer has finished.
#
#   filtered_test <name> [VAR=value ...] <cargo test ...> [-- <libtest args>]
#
# An empty name asks only that the binary contain a test at all. `--ignored`
# among the libtest arguments is honoured when listing, so an `#[ignore]`d
# test is looked for among the ignored ones.
filtered_test() {
  local name="$1"; shift
  local -a envs=() cargo_args=() test_args=() list_args=(--list)
  while [ $# -gt 0 ] && [[ "$1" == [A-Za-z_]*=* ]]; do envs+=("$1"); shift; done
  while [ $# -gt 0 ] && [ "$1" != "--" ]; do cargo_args+=("$1"); shift; done
  [ $# -gt 0 ] && shift
  test_args=("$@")
  local a
  for a in "${test_args[@]}"; do
    [ "$a" = "--ignored" ] && list_args+=(--ignored)
  done

  local listing
  listing=$(env "${envs[@]}" "${cargo_args[@]}" -- "${list_args[@]}") || return 1
  case "$listing" in
    *"$name: test"*) ;;
    *)
      echo "check.sh: no test matching '${name:-<any>}' in: ${cargo_args[*]}" >&2
      echo "check.sh: libtest would print 'running 0 tests' and exit 0 -- this leg ran nothing." >&2
      return 1
      ;;
  esac
  env "${envs[@]}" "${cargo_args[@]}" -- "${test_args[@]}" ${name:+"$name"}
}

# ---------------------------------------------------------------------------

stage_fast() {
  run "fmt" cargo fmt --all --check
  # The same step CI's rustfmt job runs after `cargo fmt`.
  run "generated machines" python3 scripts/gen-stm32l4-machines.py --check machines
  run "generated F427 machine" python3 scripts/gen-stm32f4-machines.py --check machines
  run "generated U5 machines" python3 scripts/gen-stm32u5-machines.py --check machines
  # Enforced since docs/split/design.md step A14: no reference may cross the
  # planned per-family crates against their dependency graph, nor reach an
  # item narrower than `pub` in another planned crate.
  run "crate boundaries" python3 -I scripts/crate-boundaries.py --strict
  run "crate visibility" python3 -I scripts/crate-boundaries.py --visibility --strict
  run "clippy --all-features" \
    cargo clippy --all-targets --all-features -- -D warnings
  # The second configuration, and the one that matters for ROADMAP §0: clippy
  # with std absent. A lint that only fires in the emulation core is invisible
  # to the run above, which has every feature on.
  run "clippy --no-default-features" \
    cargo clippy --all-targets --no-default-features -- -D warnings
  run "rustdoc" env RUSTDOCFLAGS="-D warnings" \
    cargo doc --no-deps --all-features
  # The same script CI's `deps` job runs, so the two answers cannot differ.
  run "dependency policy" ./scripts/deps-policy.sh
}

stage_test() {
  run "test --all-features" cargo test --all-features
  run "test (default features)" cargo test
  # `std` is a default feature, so dropping the defaults is the whole no_std
  # gate. Both the build and the tests: `cargo build` never compiles a
  # `#[cfg(test)]` block, and two of the three `std` leaks this project has
  # shipped were inside one.
  run "build --no-default-features" cargo build --no-default-features
  run "test --no-default-features" cargo test --no-default-features
}

stage_wasm() {
  local t
  for t in wasm32-unknown-unknown wasm32-wasip1 wasm32-wasip1-threads; do
    if ! rustc --print target-libdir --target "$t" >/dev/null 2>&1; then
      record "skip  wasm $t (target not installed: rustup target add $t)"
      continue
    fi
    run "wasm $t" cargo build --target "$t" --no-default-features --features wasm
    # The wasm *backend* (ROADMAP.md §11.4). `wasm` alone does not turn it on —
    # there is no embedder yet — so without this line the one subsystem whose
    # reason to exist is this target would never be built for it.
    run "wasm $t +jit-wasm" cargo build --target "$t" --no-default-features \
      --features wasm,jit-wasm,cpu-riscv-lift
  done
  # The threaded wasm configuration is a *feature*, not a target: `wasm32-wasip1`
  # and `wasm32-wasip1-threads` are `cfg`-identical on stable, so `core::sync`
  # cannot detect threads and the build declares them (see `wasm-threads` in
  # Cargo.toml). That means the loop above compiles the non-threaded backend for
  # all three targets and would never compile the threaded one for any of them.
  # Cheap to add, and it is the build the `wasm-threads` stage and the browser
  # `SharedArrayBuffer` page actually ship.
  if rustc --print target-libdir --target wasm32-wasip1-threads >/dev/null 2>&1; then
    run "wasm wasm32-wasip1-threads +wasm-threads" cargo build \
      --target wasm32-wasip1-threads --no-default-features --features wasm,wasm-threads
  fi
  if rustc --print target-libdir --target wasm32-unknown-unknown >/dev/null 2>&1; then
    local dir="${CARGO_TARGET_DIR:-target}/wasm32-unknown-unknown/release"
    # The non-threaded browser build is a supported target, not a fallback
    # (ROADMAP.md §11), and `demo` is the only feature set the page loads.
    run "wasm demo cdylib" cargo rustc --crate-type cdylib \
      --target wasm32-unknown-unknown --no-default-features --features demo --release
    cp -f "$dir/rsemu.wasm" "$dir/rsemu-demo.wasm" 2>/dev/null || true
    # The JIT build is a *second* module and not a feature of the first: the
    # demo has no RISC-V board and no reason to carry a code generator, and the
    # embedder harness has no reason to carry six consoles. Both are cdylibs
    # from one crate, so they land on the same path and the demo is copied
    # aside first.
    run "wasm jit cdylib" cargo rustc --crate-type cdylib \
      --target wasm32-unknown-unknown --no-default-features \
      --features wasm,jit-wasm,cpu-riscv-lift --release
    cp -f "$dir/rsemu.wasm" "$dir/rsemu-jit.wasm" 2>/dev/null || true
    # And the thing the two builds exist for: the modules `jit::wasm` emits,
    # handed to a real engine, running a guest, hashed against the interpreter
    # (ROADMAP.md §11.4). `web/check.mjs` §1c; node rather than a headless
    # browser, and the file says what that costs and what it does not.
    # `check.mjs` is gated on the *built* site as well as on the module — it
    # asserts the bundle still calls every export the glue declares — so the
    # bundle has to be rebuilt first, exactly as CI's wasm job does it. Without
    # this the stage reads whatever `web/dist` happens to hold: a bundle from
    # some earlier month fails every "no longer calls" check, which reads as a
    # regression and is not one, and a bundle that is stale in the *other*
    # direction would pass while the real one would not.
    if command -v node >/dev/null 2>&1 && [ -f "$dir/rsemu-jit.wasm" ]; then
      if [ -d web/node_modules ]; then
        cp -f "$dir/rsemu-demo.wasm" web/public/rsemu.wasm 2>/dev/null || true
        run "wasm site bundle" npm run build --prefix web
      else
        record "skip  wasm site bundle (no web/node_modules; run npm ci in web/)"
      fi
      run "browser embedder + JIT determinism (node)" \
        node web/check.mjs "$dir/rsemu-demo.wasm" --jit "$dir/rsemu-jit.wasm"
    else
      record "skip  browser embedder (no node; CI's wasm job has one)"
    fi
  fi
}

# The derived combination builds. Failures are collected rather than fatal, so
# one broken pair does not hide the other four.
stage_combos() {
  local sets rc=0 set_
  sets=$(python3 scripts/feature-matrix.py merged) || {
    record "FAIL  combos (feature-matrix.py failed)"; FAILED=$((FAILED+1)); return; }
  # Succeeding with nothing to build is not the same as having nothing to
  # check: the tree has dozens of pair-gated items, so an empty derivation
  # means the script stopped finding them, and the loop below would then
  # report "ok" for zero builds.
  [ -n "$sets" ] || {
    record "FAIL  combos (feature-matrix.py derived no combinations)"
    FAILED=$((FAILED+1)); return; }
  bold "==> feature combinations"
  python3 scripts/feature-matrix.py plan | sed 's/^/    /'
  for set_ in $sets; do
    disk_guard
    printf '    -- %s\n' "$set_"
    cargo test --no-default-features --features "$set_" || {
      record "FAIL  combo $set_ (disk: $(disk_free))"
      FAILED=$((FAILED + 1)); rc=1; }
  done
  [ "$rc" -eq 0 ] && record "ok    feature combinations"
  return 0
}

# Every feature on its own. Long, and every failure is collected: the point of
# a sweep is the list of what is broken, not the first thing that is.
stage_sweep() {
  local f rc=0 feats
  bold "==> feature sweep (one feature at a time)"
  # Captured and checked rather than expanded in the `for`: a command
  # substitution in a loop header discards its status, so a
  # `feature-matrix.py` that died (no python3, a `cargo metadata` failure)
  # swept zero features and recorded "ok    feature sweep".
  feats=$(python3 scripts/feature-matrix.py features) && [ -n "$feats" ] || {
    record "FAIL  feature sweep (feature-matrix.py listed no features)"
    FAILED=$((FAILED + 1)); return 0; }
  for f in $feats; do
    disk_guard
    printf '    -- %s\n' "$f"
    cargo test --no-default-features --features "$f" || {
      record "FAIL  feature $f (disk: $(disk_free))"
      FAILED=$((FAILED + 1)); rc=1; }
    sweep_clean
  done
  [ "$rc" -eq 0 ] && record "ok    feature sweep"
  return 0
}

# Phase 9's gate is "a recorded session replayed bit-identically on a *different
# host*", and every other stage here runs on this one. Two artefacts have to
# cross that boundary and they cross it differently.
#
# A **recording** crosses as a constant: `tests/record_replay.rs` pins the bytes
# and the resulting state hash in the source, so replaying them under a second
# target is the whole test -- same source, same constants, different `usize`,
# different ABI, different code generator.
#
# A **save state** cannot: it is the machine's whole RAM, and a constant that
# large would be unreadable and rewritten by every unrelated change to a board.
# So `tests/crosshost_snapshot.rs` sends it through a file. The foreign target
# writes each board's snapshot and the snapshot of the same machine after it has
# run on; this host loads the first into a board that has only ever been reset,
# runs it the same span, and must produce the second byte for byte. Running both
# machines forward is the part that can see a field `save` never wrote.
#
# Two second hosts, for two different reasons:
#
#   i686        a 32-bit `usize` on the same ISA family. The one installed
#               target this machine can also *run* -- a cross-compiled aarch64
#               binary needs an emulator that is not assumed here.
#   wasm32      a 32-bit address space, a different code generator, and no
#               native ABI at all, under Node's WASI (`scripts/wasi-run.mjs`).
#               CI built this target every commit and ran it never until the
#               `crosshost` job, which runs this stage as written; the
#               `machine::` and `core::state::` unit tests run here too, which
#               is how `every_shipped_machine_resumes_from_its_own_snapshot`
#               reaches wasm.
#
# Each leg is skipped rather than failed when its target or runtime is absent: a
# developer without them has lost nothing the CI matrix (ubuntu/macos/windows)
# does not already check. `RSEMU_CROSSHOST_REQUIRED` turns those skips into
# failures, and CI sets it — see `crosshost_absent` below.
#
# The feature set is every board `tests/crosshost_snapshot.rs` knows how to
# build without a corpus -- eight guest architectures, no drive on any of them,
# which is deliberate: a drive whose medium snapshots by *reference* writes a
# canonical host path into its chunk and cannot cross a host boundary at all.
CROSSHOST_FEATURES="std,machine-apple1,machine-nes,machine-beneater,machine-z80-mini,machine-m68k-mini,machine-mips-mini,machine-a64-mini,machine-arm926,machine-stm32f407,machine-spi-flash,machine-spi-panel"

# On a developer's machine a missing target or runtime is a skip, and that is
# right: the rest of the CI matrix still checks everything they can check here.
# On a runner it is a failure. The workflow installs every prerequisite itself
# (`.github/workflows/ci.yml`, job `crosshost`), so a leg that skips there means
# the provisioning broke — and a job that is green because it ran nothing is
# worse than no job at all, because it reports a gate as held that nobody is
# holding. CI sets RSEMU_CROSSHOST_REQUIRED=1; nothing else does, so the local
# gate is exactly as strong, and as skippable, as it was.
CROSSHOST_REQUIRED="${RSEMU_CROSSHOST_REQUIRED:-}"
crosshost_absent() {
  if [ -n "$CROSSHOST_REQUIRED" ]; then
    record "FAIL  $1 -- RSEMU_CROSSHOST_REQUIRED is set, so this had to run"
    FAILED=$((FAILED + 1))
  else
    record "skip  $1"
  fi
}

# Load the save states in `$1` into this host and run them on.
crosshost_read() {
  RSEMU_SNAPSHOT_READ_DIR="$1" \
    cargo test --no-default-features --features "$CROSSHOST_FEATURES" \
    --test crosshost_snapshot
}

stage_crosshost() {
  local t=i686-unknown-linux-gnu
  local out probe
  out="$(pwd)/target/crosshost"
  # The link probe's output is discarded locally, where "i686 does not link
  # here" is the whole answer a developer needs; it is kept when the leg is
  # required, where the linker's own error is the only thing that says which
  # package the runner is missing.
  probe=/dev/null
  [ -n "$CROSSHOST_REQUIRED" ] && probe=/dev/stderr

  if ! rustc --print target-libdir --target "$t" >/dev/null 2>&1; then
    crosshost_absent "crosshost i686 (target not installed: rustup target add $t)"
  # Two questions, asked separately because their answers mean opposite
  # things. "Does the crate *compile* for a 32-bit `usize`" is the stage's own
  # subject — a literal that does not fit, a `u64 as usize` the lints reject —
  # and a no there is a FAIL. "Can this host *link* a 32-bit test binary" is
  # provisioning, and a no there is a skip.
  #
  # One `cargo build` used to stand for both, with its output discarded, so a
  # genuine 32-bit compile error was recorded as "skip ... does not link here"
  # and the run ended CHECK OK. It could not even answer the second question:
  # the binary needs `cli`, so that build produced an rlib and never ran a
  # linker. `cargo check` needs no linker at all and so cannot be confused by
  # one; `cargo test --no-run` is the first thing that does link.
  elif ! cargo check --target "$t" --no-default-features \
         --features "$CROSSHOST_FEATURES" --tests; then
    record "FAIL  crosshost i686 (does not compile for $t, disk: $(disk_free))"
    FAILED=$((FAILED + 1))
  elif ! cargo test --no-run --target "$t" --no-default-features \
         --features "$CROSSHOST_FEATURES" --test record_replay >"$probe" 2>&1; then
    crosshost_absent "crosshost i686 ($t does not link here: 32-bit runtime missing?)"
  else
    run "crosshost replay ($t)" \
      cargo test --target "$t" --no-default-features \
      --features "$CROSSHOST_FEATURES" --test record_replay
    rm -rf "$out/i686"
    run "crosshost snapshot written by $t" \
      env RSEMU_SNAPSHOT_WRITE_DIR="$out/i686" \
      cargo test --target "$t" --no-default-features \
      --features "$CROSSHOST_FEATURES" --test crosshost_snapshot
    run "crosshost snapshot from $t loaded here" crosshost_read "$out/i686"
  fi

  local w=wasm32-wasip1
  if ! rustc --print target-libdir --target "$w" >/dev/null 2>&1; then
    crosshost_absent "crosshost wasm (target not installed: rustup target add $w)"
    return 0
  fi
  if ! command -v node >/dev/null 2>&1; then
    crosshost_absent "crosshost wasm (no node; scripts/wasi-run.mjs needs one)"
    return 0
  fi
  # `wasm32-wasip1` has no `std::thread`, so libtest's default of a thread per
  # test aborts before the first one runs.
  export CARGO_TARGET_WASM32_WASIP1_RUNNER="node --no-warnings=ExperimentalWarning $(pwd)/scripts/wasi-run.mjs"
  # The shadow stack is four MiB rather than wasm-ld's default one.
  #
  # This did **not** fix the SIGSEGV it was first written for — see the node
  # version pinned in `.github/workflows/ci.yml`, which is what did — and it is
  # kept for the reason it was plausible: `every_shipped_machine_realizes`
  # builds every board in the catalog in one call tree, that tree has grown all
  # year, and at 128 KiB this leg does fail on a developer's host. Four MiB is
  # linear-memory address space, not committed pages. It buys headroom against
  # a real overflow; it was never the cause of the crash on the runner.
  local wasm_rustflags="$RUSTFLAGS -C link-arg=-zstack-size=4194304"
  run "crosshost replay ($w)" \
    env RUSTFLAGS="$wasm_rustflags" \
    cargo test --target "$w" --no-default-features \
    --features "$CROSSHOST_FEATURES" --test record_replay -- --test-threads=1
  run "crosshost unit tests ($w)" \
    env RUSTFLAGS="$wasm_rustflags" \
    cargo test --target "$w" --no-default-features \
    --features "$CROSSHOST_FEATURES" --lib -- --test-threads=1 \
    core::state:: machine::
  rm -rf "$out/wasm"
  run "crosshost snapshot written by $w" \
    env RSEMU_SNAPSHOT_WRITE_DIR="$out/wasm" RUSTFLAGS="$wasm_rustflags" \
    cargo test --target "$w" --no-default-features \
    --features "$CROSSHOST_FEATURES" --test crosshost_snapshot -- --test-threads=1
  unset CARGO_TARGET_WASM32_WASIP1_RUNNER
  run "crosshost snapshot from $w loaded here" crosshost_read "$out/wasm"
}

# The suite *executed* on `wasm32-wasip1-threads`.
#
# ROADMAP.md §11 calls this "the primary threaded wasm target" and says it is
# "what CI gates on"; CLAUDE.md's Targets section says the same. What CI gated
# on was `cargo build`. Every wasm target has been compiled on every commit
# since the first one, `crosshost` added *execution* for `wasm32-wasip1` — and
# the threaded one, the only target where the project's whole concurrency story
# (`core::sync`, the task pool, "submit jobs, never spawn threads", guest RAM in
# a `SharedArrayBuffer`) can be observed at all, ran nothing. Every threading
# defect this project has found was found by running something.
#
# `scripts/wasi-threads-run.sh` is the runner and its header explains the
# runtime choice — wasmer, because wasmtime deleted wasi-threads in 47.0.0 and
# `node:wasi` never had it. `--test-threads=1` is explained there too: the
# target is `panic = "abort"`, so a higher count only moves the panic message
# onto a libtest thread whose stderr the runtime drops, and buys no wall time.
# The threading this stage exercises is the threads the *tests* spawn.
#
# ## The known-failure list, and why each one is on it
#
# Four tests are skipped, in two groups. Nothing here is a test made weaker —
# each is named and each has a reason, and neither group is fixable in this
# repository.
#
# It was ten in three groups when this stage landed, and the first group of
# five was a defect report: `src/core/sync.rs` selected the `single` backend
# for `cfg(target_family = "wasm")` whatever the host's thread support, so
# `Pool` had no workers and `single::Mutex::lock` — which treats a contended
# acquisition as the deadlock it would be under one thread — panicked inside
# `core::space::buslock::BusLock` the moment two guest cores met on two real
# host threads. Running this stage is what turned that from a to-do into five
# aborts. The fix is the `wasm-threads` feature in `WASM_THREADS_FEATURES`
# below: on a threaded wasm target `std::sync` lowers to `memory.atomic.wait32`
# and `std::thread` to `wasi:thread-spawn`, so `core::sync`'s `native_std`
# backend already *was* the `wasm-atomics` backend and what was missing was the
# `cfg` that reaches it. It has to be a feature because `wasm32-wasip1` and
# `wasm32-wasip1-threads` are `cfg`-identical on stable; the manifest comment
# on the feature carries the measurement.
#
# **`catch_unwind` cannot work under `panic = "abort"` (3 tests).** Every wasm
# target is abort-only, so `tests/conformance/harness.rs`'s `quietly(...)`
# wrapper never catches anything and the process dies instead. Not a defect and
# not fixable here: it is what the target is.
#
# **WASI preview 1 has no sockets (1 test).** `TcpListener::bind` is
# `Unsupported`, so `host::listen`'s ephemeral-port test aborts. The other two
# tests in that module pass, because they only parse an address.
#
# **One test needs a link flag, not a skip.** `--max-memory` below is why
# `every_shipped_machine_resumes_from_its_own_snapshot` is *not* on the list:
# see the comment on WASM_THREADS_RUSTFLAGS.
WASM_THREADS_SKIPS=(
  # catch_unwind under panic=abort.
  a_core_that_dies_mid_trace_still_produces_a_report
  a_panicking_core_is_reported_not_fatal
  a_runaway_core_is_reported_not_hung
  # WASI preview 1 has no socket syscalls.
  an_ephemeral_port_lands_somewhere_and_says_where
)

# `CROSSHOST_FEATURES`, plus `cpu-x86`, plus `wasm-threads`. The eight guest
# architectures are the same set for the same reason (no corpus, no drive), and
# the x86 core is added because it carries two more suites that spawn host
# threads — `tests/x86_bus_lock.rs` and `tests/smp_single_copy_atomicity.rs` —
# which together with `parallel_threading`, `a64_lse_atomicity` and
# `riscv_amo_atomicity` are what this stage is for.
#
# **`wasm-threads` is the one feature no other stage passes, and dropping it
# reverts the defect above rather than skipping a test.** Without it this
# target builds the `single` backend and the five suites named there abort in
# `BusLock::acquire`; `core::sync`'s
# `a_threaded_wasm_host_must_not_be_running_single` is the assertion that says
# so, and it runs in this stage and nowhere else, because it needs a wasm
# target that really hands back a thread.
#
# Its own constant rather than a reference to CROSSHOST_FEATURES, because the
# two stages ask different questions and should be free to drift.
WASM_THREADS_FEATURES="std,wasm-threads,cpu-x86,machine-apple1,machine-nes,machine-beneater,machine-z80-mini,machine-m68k-mini,machine-mips-mini,machine-a64-mini,machine-arm926,machine-stm32f407,machine-spi-flash,machine-spi-panel"

# `wasm32-wasip1-threads` links a **shared** memory, and a shared memory must
# declare a maximum: rustc's default is `--max-memory=1073741824`, 16384 pages.
# The non-threaded `wasm32-wasip1` memory has no maximum at all and can grow to
# the full 32-bit space, which is why this only bites here.
#
# One gigabyte is not enough for `machine::catalog`'s
# `every_shipped_machine_resumes_from_its_own_snapshot`: `machine-a64-mini` has
# 128 MiB of RAM, `Machine::save` materialises the whole state into a `Vec<u8>`,
# and the `Vec`'s doubling asks for 268 438 836 bytes on top of the machine and
# the previous snapshot. It aborts on `handle_alloc_error`. Raising the cap to
# the wasm32 ceiling — 65536 pages, 4 GiB — makes it pass in 18.6 s.
#
# Worth knowing rather than hiding, because the default is what a browser build
# gets: as linked today, a threaded rsemu in a `SharedArrayBuffer` cannot save a
# machine with 128 MiB of guest RAM. That is a real ceiling and it belongs in
# `docs/techniques/webassembly.md`, not in a skip list.
WASM_THREADS_RUSTFLAGS="$RUSTFLAGS -C link-arg=--max-memory=4294967296"

# Same contract as `crosshost_absent`: a developer without the target or the
# runtime skips, a runner that is missing either fails. The workflow installs
# both itself, so a skip there means the provisioning broke, and a job that is
# green because it ran nothing is worse than no job.
WASM_THREADS_REQUIRED="${RSEMU_WASM_THREADS_REQUIRED:-}"
wasm_threads_absent() {
  if [ -n "$WASM_THREADS_REQUIRED" ]; then
    record "FAIL  $1 -- RSEMU_WASM_THREADS_REQUIRED is set, so this had to run"
    FAILED=$((FAILED + 1))
  else
    record "skip  $1"
  fi
}

# `cargo test` for this target, with the skip list appended to whatever libtest
# arguments the caller wants. `--skip` is a substring filter and applies to
# every binary in the run; the four names above are distinctive enough that none
# of them matches a second test.
wasm_threads_test() {
  local args=("$@")
  local s
  for s in "${WASM_THREADS_SKIPS[@]}"; do args+=(--skip "$s"); done
  env RUSTFLAGS="$WASM_THREADS_RUSTFLAGS" \
    cargo test --target wasm32-wasip1-threads --no-default-features \
    --features "$WASM_THREADS_FEATURES" "${args[@]}"
}

stage_wasm_threads() {
  local t=wasm32-wasip1-threads
  if ! rustc --print target-libdir --target "$t" >/dev/null 2>&1; then
    wasm_threads_absent "wasm-threads (target not installed: rustup target add $t)"
    return 0
  fi
  if [ -z "${RSEMU_WASI_THREADS_RUNTIME:-}" ] && ! command -v wasmer >/dev/null 2>&1; then
    wasm_threads_absent "wasm-threads (no wasmer; see scripts/wasi-threads-run.sh)"
    return 0
  fi
  export CARGO_TARGET_WASM32_WASIP1_THREADS_RUNNER="$(pwd)/scripts/wasi-threads-run.sh"

  # First, and on its own, for the reason the aarch64 job runs its litmus
  # first: these six files are why the stage exists, and a failure anywhere
  # else must not be what stops them from being asked. Two of them —
  # `memory_model_litmus` and `smp_single_copy_atomicity` — pass in full and are
  # the only places the wasm memory model is exercised by anything but a build.
  run "wasm-threads concurrency suites" \
    wasm_threads_test \
    --test parallel_threading --test a64_lse_atomicity --test riscv_amo_atomicity \
    --test x86_bus_lock --test smp_single_copy_atomicity --test memory_model_litmus \
    -- --test-threads=1

  # Then everything, the six above included: 2344 unit tests and every
  # integration file this feature set builds. `--no-fail-fast` because the
  # useful output of a portability run is the list of what is broken, not the
  # first thing that is — and because `panic = "abort"` already truncates each
  # binary at its first failure, so cargo stopping as well would hide whole
  # files.
  run "wasm-threads whole suite" \
    wasm_threads_test --tests --no-fail-fast -- --test-threads=1

  unset CARGO_TARGET_WASM32_WASIP1_THREADS_RUNNER
}

# The long engine-divergence run: the interpreter against each translated
# engine, quantum by quantum, over a real guest.
#
# Not in the default set and not in --all, because the honest version of it
# needs a fetched Linux kernel and minutes of wall time. Two defects lived past
# `tests/a64_engines.rs`'s forty quanta *and* past twenty seconds of that boot
# (docs/testing/long-run.md); the shortest thing that would have caught either
# is this, and nothing was running it. `.github/workflows/long-run.yml` runs
# this stage nightly, which is the answer to "an opt-in nobody opts into".
#
# With no kernel the run still does something — the synthetic workloads are in
# the ordinary test suite and this stage just makes them longer — but the real
# gate skips, and `RSEMU_LONGRUN_REQUIRED` turns that skip into a failure the
# way `RSEMU_CROSSHOST_REQUIRED` does. CI sets it.
#
# `cpu-x86-lift` and `dev-pc` are the synthetic x86 leg: the frontend, and the
# 8254 and 8259A its workload needs to be interrupted by. It builds its own
# board rather than naming a `machine-*` feature, because every shipped x86
# board starts in real mode and real mode is outside the lifted subset — see
# the file. `machine-pc64` is the *kernel* leg on the same core, which does
# want a shipped board, because the whole point of it is a guest nobody
# designed for this.
LONGRUN_FEATURES="machine-arm64-virt,cpu-arm-a64-lift,machine-riscv-virt,cpu-riscv-lift,cpu-x86-lift,dev-pc,machine-pc64,jit,jit-x86"
#
# Every budget below is in guest **milliseconds** and every one of them is the
# number it used to be in guest seconds, divided by how much more guest work a
# guest second now buys. `SchedulerConfig::max_ticks_per_quantum` used to cap a
# round at a rate-blind ten thousand processor ticks whatever the board
# declared, so `arm64-virt` and `riscv-virt` ran their 1 GHz cores at a
# hundredth of their declared rate and `pc64` its 100 MHz core at a fifth. The
# cap is gone; the legs cover the same guest work in the same wall clock, at a
# hundredth and a fifth of the guest time. `RSEMU_LONGRUN_MS` and
# `RSEMU_X86_LONGRUN_MS` are the knobs; the `_SECONDS` spellings still work and
# still mean whole seconds.
stage_long() {
  local ms kernel initrd
  ms="${RSEMU_LONGRUN_MS:-1200}"
  kernel="${RSEMU_ARM64_KERNEL:-testdata/arm64/linux}"
  initrd="${RSEMU_ARM64_INITRD:-testdata/arm64/initramfs.cpio}"

  # The synthetic workloads, lengthened. No fixture, so this leg always runs.
  #
  # Its own budget rather than `$ms`: the synthetic guests are *designed*
  # around the mechanisms that broke and reach every one of them in a fraction
  # of the kernel leg's budget, so handing them the whole of it would be four
  # times as much of the same thing. What wants the long budget is the kernel,
  # which is the only leg that can find something nobody designed for.
  #
  # It is 300 ms rather than 1 200 for the A64 and RISC-V legs and for the x86
  # one alike, which is 30 guest seconds' worth of work at the rate those
  # boards actually ran before the tick cap went: at that budget the x86
  # workload alone is about three minutes, which is where the whole stage's
  # synthetic half sits.
  local syn="${RSEMU_LONGRUN_SYNTHETIC_MS:-300}"
  run "long synthetic (${syn}ms of guest time)" \
    filtered_test "" RSEMU_LONGRUN_MS="$syn" \
    cargo test --release --features "$LONGRUN_FEATURES" --test engine_longrun

  if [ ! -s "$kernel" ]; then
    if [ -n "${RSEMU_LONGRUN_REQUIRED:-}" ]; then
      record "FAIL  long kernel boot -- RSEMU_LONGRUN_REQUIRED is set, so this had to run"
      FAILED=$((FAILED + 1))
    else
      record "skip  long kernel boot (no $kernel: scripts/fetch-testdata.sh arm64-linux arm64-initramfs)"
    fi
  else
    run "long kernel boot (${ms}ms of guest time)" \
      filtered_test a_real_arm64_linux_boot_agrees_across_the_engines \
      RSEMU_ARM64_KERNEL="$kernel" RSEMU_ARM64_INITRD="$initrd" \
      RSEMU_LONGRUN_MS="$ms" \
      cargo test --release --features "$LONGRUN_FEATURES" \
        --test engine_longrun -- --ignored --nocapture --test-threads=1
  fi

  # A missing AArch64 kernel used to end the stage, which would now silently
  # take the x86 gate with it.
  stage_long_riscv
  stage_long_x86
  stage_long_m68k
}

# The same gate on the RISC-V core: `riscv-virt`, OpenSBI, a stock Debian
# `Image`, both engines, quantum by quantum.
#
# Its own leg because it wants two fixtures rather than one — a firmware *and* a
# supervisor-mode payload — and because this is the leg that was missing when
# two defects were found latent on this core by construction rather than by a
# guest. Both are `cpu::riscv::engine`'s and both are fixed; what this leg is
# for is the third one nobody has thought of. `docs/platforms/riscv-virt.md` has
# them and what each of them showed as.
#
# `RSEMU_LONGRUN_MS` drives it, deliberately and unlike the x86 leg: this board
# and `arm64-virt` both declare a 1 GHz core and a 1 ms quantum, so the same
# budget is the same guest work on both and one knob for the pair is honest.
stage_long_riscv() {
  local fw kernel initrd ms
  fw="${RSEMU_RISCV_FIRMWARE:-testdata/riscv/fw_jump.bin}"
  kernel="${RSEMU_RISCV_KERNEL:-testdata/riscv/linux}"
  initrd="${RSEMU_RISCV_INITRD:-testdata/riscv/initramfs.cpio}"
  ms="${RSEMU_LONGRUN_MS:-1200}"

  if [ ! -s "$fw" ] || [ ! -s "$kernel" ]; then
    if [ -n "${RSEMU_LONGRUN_REQUIRED:-}" ]; then
      record "FAIL  long riscv kernel boot -- RSEMU_LONGRUN_REQUIRED is set, so this had to run"
      FAILED=$((FAILED + 1))
    else
      record "skip  long riscv kernel boot (no $fw or $kernel: scripts/fetch-testdata.sh opensbi linux initramfs)"
    fi
    return 0
  fi
  # An absent ramdisk is not fatal: the kernel then panics for want of a root,
  # which is still a complete boot and still hundreds of millions of RV64GC
  # instructions to compare.
  [ -s "$initrd" ] || initrd=""
  run "long riscv kernel boot (${ms}ms of guest time)" \
    filtered_test a_real_riscv_linux_boot_agrees_across_the_engines \
    RSEMU_RISCV_FIRMWARE="$fw" RSEMU_RISCV_KERNEL="$kernel" \
    RSEMU_RISCV_INITRD="$initrd" RSEMU_LONGRUN_MS="$ms" \
    cargo test --release --features "$LONGRUN_FEATURES" \
      --test engine_longrun -- --ignored --nocapture --test-threads=1
}

# The m68k IR frontend against the m68k interpreter over a random instruction
# stream, at a size `cargo test` cannot afford.
#
# Its own leg because it answers the same question as the rest of this stage --
# does a translated engine still agree with the oracle -- but needs no fixture
# and no board, so it always runs. `tests/m68k_lift_differential.rs` runs the
# same sweep at a cheap default on every commit.
#
# The size is the point. The defect that shipped with the frontend was a block
# whose entry instruction was lifted from memory rather than from the prefetch
# queue, so a store two bytes ahead of the program counter -- a 68000 fetches
# two words ahead -- desynchronised the engines. Six thousand cases were green.
# Sixty thousand were not. A sweep is only evidence at a size that keeps
# finding things, so this leg runs about four hundred times the committed one
# and `.github/workflows/long-run.yml` runs it nightly.
stage_long_m68k() {
  local seeds programs
  seeds="${RSEMU_M68K_DIFF_SEEDS:-2000}"
  programs="${RSEMU_M68K_DIFF_PROGRAMS:-2000}"
  # `jit` as well as the frontend. The sweep file is gated on **both**, so
  # naming only `cpu-m68k-lift` compiles it to nothing and `cargo test` prints
  # "running 0 tests" and exits 0 — a green leg that swept nothing. This leg
  # and the nightly job both shipped that way for exactly one commit, which is
  # why it goes through `filtered_test` with an empty name: the binary must
  # contain a test at all.
  run "long m68k differential ($((seeds * programs)) cases × 2 engines)" \
    filtered_test "" \
    RSEMU_M68K_DIFF_SEEDS="$seeds" RSEMU_M68K_DIFF_PROGRAMS="$programs" \
    cargo test --release --features cpu-m68k-lift,jit \
      --test m68k_lift_differential -- --nocapture
}

# The same gate on the x86 core: `pc64`, a stock bzImage, both engines, quantum
# by quantum.
#
# Its own function and its own budget, because `pc64` measures time differently
# from `arm64-virt`. That board runs a 100 MHz processor and has no firmware, so
# the bzImage decompresses itself from the reset vector, and it wants far more
# guest work than the arm64 leg to reach the same depth. So
# RSEMU_X86_LONGRUN_MS is the knob.
#
# **200 000 ms, where it was 900 guest seconds.** That is measured rather than
# chosen, twice over. The calibration run re-introduced `admit`'s
# interrupt-shadow refusal and this leg caught it at **quantum 1 280 242,
# 635.04 s of guest time** — the first `STI` the kernel executes is that far
# in, because everything up to `local_irq_enable` runs with interrupts off —
# and the same run at 600 guest seconds passed with that defect planted, so 900
# was 1.42x the depth the gate needs. Then the tick cap went: this board's
# processor was running at 20.16 MHz against the 100 MHz it declares, measured
# as 201 600 000 ticks in ten guest seconds, so a guest second now buys 4.96x
# the guest work. 900 / 4.96 = 181 s reaches the old depth; 200 s is that with
# the margin rounded up, and the first `STI` now falls at about 128 s.
#
# It costs about sixteen minutes for the two engines together, which is what the
# nightly's ninety-minute budget is sized for, and re-sizing the budget by the
# ratio is what keeps it there.
#
# RSEMU_LONGRUN_MS deliberately does not drive it. The two boards' guest time is
# not a comparable budget, and one variable driving both would make whichever is
# the shorter of them meaningless.
stage_long_x86() {
  local kernel initrd ms
  kernel="${RSEMU_X86_KERNEL:-testdata/x86/bzImage}"
  initrd="${RSEMU_X86_INITRD:-testdata/x86/initramfs-x86.cpio}"
  ms="${RSEMU_X86_LONGRUN_MS:-200000}"

  if [ ! -s "$kernel" ]; then
    if [ -n "${RSEMU_LONGRUN_REQUIRED:-}" ]; then
      record "FAIL  long x86 kernel boot -- RSEMU_LONGRUN_REQUIRED is set, so this had to run"
      FAILED=$((FAILED + 1))
    else
      record "skip  long x86 kernel boot (no $kernel: scripts/fetch-testdata.sh x86-linux initramfs-x86)"
    fi
    return 0
  fi
  # An absent initramfs is not fatal: with no root the kernel panics, which is
  # still a complete boot and still hundreds of guest seconds of varied x86-64
  # to compare. `machines/pc64.machine` says why an initramfs is the only root
  # this board can be given at all.
  [ -s "$initrd" ] || initrd=""
  run "long x86 kernel boot (${ms}ms of guest time)" \
    filtered_test a_real_x86_linux_boot_agrees_across_the_engines \
    RSEMU_X86_KERNEL="$kernel" RSEMU_X86_INITRD="$initrd" \
    RSEMU_LONGRUN_MS="$ms" \
    cargo test --release --features "$LONGRUN_FEATURES" \
      --test engine_longrun -- --ignored --nocapture --test-threads=1
}

# ROADMAP.md phase 8's gate is two claims and the tree only ever held one of
# them: a published benchmark suite, and **within 2x of QEMU wall-clock**. Every
# performance number before this stage was self-referential -- callgrind against
# our own previous baseline, which can say whether a run got faster and never
# whether it is fast. `scripts/bench-vs-qemu.sh` is the external reference and
# `docs/testing/benchmarks.md` is what it published.
#
# Not in `--all` and not in the per-commit set. One repetition of the arm64 leg
# is a minute and a half of wall clock and the x86 leg is a great deal more, so
# this is a stage somebody runs on purpose. It is also the only stage whose
# result is a *number* rather than a pass: it prints the ratio and exits 0
# either way, because the gate is a judgement about that number and a script
# that failed the build at 2.01x would be asserting a precision nobody has.
#
# It skips itself, loudly, without a qemu-system or a fetched kernel.
# RSEMU_BENCH_REQUIRED=1 turns those skips into failures for a runner that
# installed both on purpose, exactly as RSEMU_CROSSHOST_REQUIRED does.
stage_qemu() {
  local reps="${RSEMU_BENCH_REPS:-5}"
  # `RSEMU_BENCH_GUEST=arm64` is how somebody re-measures one leg without
  # spending the x86 one's hour on it -- the arm64 leg is minutes and the x86
  # leg is not, and a knob that makes the cheap half runnable is the difference
  # between a stage that gets used and a stage that gets skipped.
  local guest="${RSEMU_BENCH_GUEST:-all}"
  if ! command -v qemu-system-aarch64 >/dev/null 2>&1 &&
     ! command -v qemu-system-x86_64 >/dev/null 2>&1; then
    if [ -n "${RSEMU_BENCH_REQUIRED:-}" ]; then
      record "FAIL  qemu comparison -- RSEMU_BENCH_REQUIRED is set, so this had to run"
      FAILED=$((FAILED + 1))
    else
      record "skip  qemu comparison (no qemu-system on PATH)"
    fi
    return 0
  fi
  run "qemu comparison (${guest}, ${reps} reps, interleaved)" \
    scripts/bench-vs-qemu.sh --guest "$guest" --reps "$reps"
}

stage_fuzz() {
  if ! cargo +nightly fuzz --version >/dev/null 2>&1; then
    record "skip  fuzz (needs a nightly toolchain and cargo-fuzz)"
    return 0
  fi
  # Build only. A campaign is `fuzz/README.md`'s command, not a gate.
  run "fuzz build" env RUSTUP_TOOLCHAIN=nightly cargo fuzz build
}

# ---------------------------------------------------------------------------

want=()
case "${1:-}" in
  --list) printf '%s\n' "${STAGES[@]}"; exit 0 ;;
  # Deliberately not `long`: it wants a fetched kernel and minutes of wall
  # time, and `--all` is what somebody runs before a commit.
  --all)  want=(fast test wasm combos crosshost wasm-threads sweep fuzz) ;;
  "")     want=("${DEFAULT_STAGES[@]}") ;;
  -*)     echo "unknown option $1" >&2; exit 2 ;;
  *)      want=("$@") ;;
esac

bold "rsemu check: ${want[*]}"
echo "disk: $(disk_free)"
echo

for s in "${want[@]}"; do
  case " ${STAGES[*]} " in
    # A stage name may contain a hyphen (`wasm-threads`, which is also the CI
    # job's name and half its target's); a function name may not.
    *" $s "*) "stage_${s//-/_}" ;;
    *) echo "unknown stage $s (try --list)" >&2; exit 2 ;;
  esac
done

echo
bold "================ check summary ================"
printf '%s\n' "${RESULTS[@]}"
echo "disk: $(disk_free)"
if [ "$FAILED" -ne 0 ]; then
  bold "CHECK FAILED: $FAILED step(s) above are marked FAIL"
  exit 1
fi
bold "CHECK OK"
