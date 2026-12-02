#!/bin/sh
# The state hash each RP2350 fixture ends on, for both boards: the check that a
# change to an interpreter or to the scheduler's hot path changed nothing a
# guest can see.
#
# `rsemu run … --headless --for <span>` prints the machine's state hash when it
# stops. Two binaries that print the same hash for the same firmware and span
# left every device, both processors and all of memory in the same state, so
# run this with the binary from before a change and the binary from after it
# and compare:
#
#   scripts/rp2350-state-hash.sh old/rsemu > before.txt
#   scripts/rp2350-state-hash.sh target/release/rsemu > after.txt
#   diff before.txt after.txt
#
# The fixtures are the ones `scripts/fetch-testdata.sh rp2350` builds, under
# $RSEMU_RP2350_DIR (default: testdata/rp2350): the Arm corpus on `rp2350a`,
# the RISC-V corpus on `rp2350a-riscv`. A fixture a corpus does not have is
# skipped. SPAN is the guest time to run, as `--for` takes it (default 2s);
# FIXTURES overrides the list. `perf_pingpong` is the expensive one: it ends a
# scheduler round at every word the two cores exchange.
set -eu

bin=${1:?usage: rp2350-state-hash.sh <rsemu binary> [span]}
span=${2:-${SPAN:-2s}}
dir=${RSEMU_RP2350_DIR:-testdata/rp2350}
fixtures=${FIXTURES:-hello system timing pio dma_pwm_adc multicore perf_sleep perf_pwm perf_busy perf_compute perf_dual perf_pingpong}

for board in rp2350a:build-sdk rp2350a-riscv:build-sdk-riscv; do
    machine=${board%%:*}
    corpus=${board##*:}
    for fixture in $fixtures; do
        image=$dir/$corpus/$fixture.bin
        [ -f "$image" ] || continue
        hash=$("$bin" run "$machine" \
            --media "bootrom=$dir/bootrom-a2/bootrom-combined.bin" \
            --media "firmware=$image" \
            --headless --for "$span" 2>&1 | sed -n 's/^state hash //p')
        printf '%-14s %-14s %s %s\n' "$machine" "$fixture" "$span" "${hash:-<no hash>}"
    done
done
