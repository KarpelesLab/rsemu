//! CPU cores.
//!
//! One Cargo feature per core (`ROADMAP.md` §3), so a NES build links a 6502
//! and nothing else. Cores are `no_std + alloc` and reach guest memory only
//! through [`AddressSpace`](crate::core::space::AddressSpace) — cycle
//! accounting is therefore per bus access rather than a post-hoc table of
//! instruction lengths (`ROADMAP.md` §6, CLAUDE.md "CPU cores").
//!
//! | Core | Feature | State |
//! | --- | --- | --- |
//! | `mos6502` | `cpu-mos6502` | cycle-accurate interpreter, illegal opcodes, disassembler |
//! | `w65c816` | `cpu-w65c816` | WDC 65C816: cycle-accurate interpreter, emulation and native modes, board-supplied per-access timing, disassembler |
//! | `z80` | `cpu-z80` | cycle-accurate interpreter, every prefix page, MEMPTR, separate I/O space |

//! | `x86` | `cpu-x86` | Intel 8086/8088 real mode and 80386/80486 protected mode with paging, hardware-checked against `SingleStepTests/8088` |

//! | `riscv` | `cpu-riscv` | RV64GC/RV32 interpreter, privileged modes, Sv39, software IEEE-754 |

//! | `m68k` | `cpu-m68k` | MC68000 interpreter with a modelled prefetch queue, exceptions, disassembler; 68010, 68020 and 68EC020 as models of it |
//! | `spc700` | `cpu-spc700` | Sony SPC700 (SNES audio CPU) interpreter, every opcode, bus-trace exact against `SingleStepTests/spc700`, disassembler |
//! | `mips` | `cpu-mips` | MIPS I / R3000A interpreter: branch and load delay slots, CP0, the 64-entry TLB, disassembler |
//! | `xtensa` | `cpu-xtensa` | Xtensa LX6/LX7 interpreter in the ESP32 and ESP32-S3 configurations: register windows, seven interrupt levels, loops, MAC16, software-IEEE single-precision FPU, disassembler |
//! | `sh4a` | `cpu-sh4a` | Renesas SH-4A interpreter: banked registers, delay slots, exceptions and interrupts, software-IEEE FPU, UTLB/ITLB/PMB MMU, disassembler |

//! | `arm::a64` | `cpu-arm-a64` | AArch64 A64 interpreter: EL0/EL1, the VBAR_EL1 vector table, the VMSAv8-64 MMU, scalar floating point in software IEEE-754, `FEAT_LSE`/`FEAT_CRC32`/`FEAT_FP` as instance properties |

//!
//! Every core ships an interpreter first; the IR frontend comes later and is
//! differentially tested against it forever. **The interpreter is the oracle.**

#[cfg(feature = "cpu-m68k")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-m68k")))]
pub use rsemu_cpu_m68k as m68k;

#[cfg(feature = "cpu-mips")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-mips")))]
pub use rsemu_cpu_mips as mips;

#[cfg(feature = "cpu-mos6502")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-mos6502")))]
pub use rsemu_cpu_mos6502 as mos6502;

#[cfg(feature = "cpu-sh4a")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-sh4a")))]
pub use rsemu_cpu_sh4a as sh4a;

#[cfg(feature = "cpu-xtensa")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-xtensa")))]
pub use rsemu_cpu_xtensa as xtensa;

#[cfg(feature = "cpu-w65c816")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-w65c816")))]
pub use rsemu_cpu_w65c816 as w65c816;

// The family module always compiles and links nothing; the cores underneath
// it are individually gated.
pub use rsemu_cpu_arm as arm;

#[cfg(feature = "cpu-z80")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-z80")))]
pub use rsemu_cpu_z80 as z80;

#[cfg(feature = "cpu-x86")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-x86")))]
pub use rsemu_cpu_x86 as x86;

#[cfg(feature = "cpu-sm83")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-sm83")))]
pub use rsemu_cpu_sm83 as sm83;

#[cfg(feature = "cpu-spc700")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-spc700")))]
pub use rsemu_cpu_spc700 as spc700;

#[cfg(feature = "cpu-riscv")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-riscv")))]
pub use rsemu_cpu_riscv as riscv;
