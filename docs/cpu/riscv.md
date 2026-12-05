# RISC-V

Consumed by: `cpu/riscv`, the `virt` board IR/JIT work.

RISC-V is the best-documented architecture rsemu targets and the whole
specification set is **freely and legitimately downloadable** — which is part of
why it is the first architecture to get the IR/JIT treatment.

## Primary

| Source | Covers | Licence |
| --- | --- | --- |
| [RISC-V specifications](https://riscv.org/technical/specifications/) | Official landing page for the ratified documents | — |
| [riscv-isa-manual](https://github.com/riscv/riscv-isa-manual) | Volume 1 (unprivileged: RV32I/RV64I, M, A, F, D, C, and the rest) and Volume 2 (privileged: machine/supervisor/user modes, CSRs, Sv39/Sv48 paging, PMP) | **CC-BY-4.0** — quotable with attribution |
| [riscv-sbi-doc](https://github.com/riscv-non-isa/riscv-sbi-doc) | Supervisor Binary Interface: the ecall ABI between S-mode and M-mode firmware | |

Volume 2 is the one that matters for booting Linux: privilege transitions, trap
delegation (`medeleg`/`mideleg`), the CSR map, and Sv39 page-table walks.

Read the `satp` field widths off Volume 2's figure rather than from memory.
`MODE` is bits 63:60, `ASID` 59:44 and `PPN` **43:0** — 44 bits, not 52. This
core implements all sixteen `ASID` bits, so a guest that probes the width the
specification's way (write all ones, read back what stuck) is told sixteen, and
a `PPN` mask one hex digit too wide would then move the root page table out
from under it. `docs/platforms/riscv-virt.md` records what that looked like
from the guest's side.

## Privileged specification 1.9.1 (the K210)

The Kendryte K210's two cores implement the ratified unprivileged ISA and the
**1.9.1** privileged architecture, which predates `satp`. `part = "k210"` is
that, as a configuration of the one CSR file rather than a fork of it:
`sptbr` holds only the root page number and `mstatus.VM` (bits 28:24, Mbare 0
or Sv39 9) picks the scheme; `mstatus.PUM` is `SUM`'s bit with the opposite
sense; `TVM`, `TW`, `TSR`, `UBE`, `UXL` and `SXL` read zero; `mucounteren`
(0x320) and `mscounteren` (0x321) gate U-mode and S-mode counter reads each on
their own, where `mcounteren`/`scounteren`/`mcountinhibit` do not exist; no
PMP, `menvcfg`, `senvcfg` or `mconfigptr`; `mtvec` is direct-only; and
`sfence.vm rs1` (0x10400073) is the fence, `sfence.vma` illegal. Misaligned
accesses trap, because the Kendryte SDK's trap handler emulates them.
`src/cpu/riscv/csr.rs` has the table, `k210tests.rs` a test per row.

| Source | Covers | Licence |
| --- | --- | --- |
| *The RISC-V Instruction Set Manual, Volume II: Privileged Architecture, Version 1.9.1* | the 1.9.1 CSR map, `mstatus` layout, `sptbr`, the counter enables, `SFENCE.VM` | CC-BY-4.0 |
| [kendryte-standalone-sdk](https://github.com/kendryte/kendryte-standalone-sdk) `lib/bsp/include/encoding.h` | the CSR numbers and `mstatus` masks the K210's firmware is built against | Apache-2.0 |

## Firmware

| Source | Notes |
| --- | --- |
| [OpenSBI](https://github.com/riscv-software-src/opensbi) | **BSD-2-Clause** (verified) — permissively licensed, so it may be read *and* used. The reference M-mode firmware; the `virt` board boots through it |

## Memory model

RVWMO (RISC-V Weak Memory Ordering) is specified in Volume 1, Chapter 14. It
matters for parallel translated execution: see
[`../techniques/memory-models.md`](../techniques/memory-models.md) for how
barrier lowering is assigned to the frontend lifter.

## Validation

`riscv-tests` (BSD-3, UC Regents — verified), `riscv-arch-test`, and RISCOF.
See [`../testing/conformance-suites.md`](../testing/conformance-suites.md).
