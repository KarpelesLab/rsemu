//! Xtensa — the Cadence/Tensilica Xtensa LX6/LX7 in the ESP32 and ESP32-S3
//! configurations.
//!
//! This first step is the instruction set, described once in [`isa`], and
//! the disassembler [`disasm`] generates from it (CLAUDE.md, "CPU cores":
//! one declarative table for decode and disassembly). The interpreter is the
//! next step.
//!
//! # Sources
//!
//! Tensilica, *Xtensa Instruction Set Architecture (ISA) Reference Manual*
//! (PD-09-0801-10-01, 2010), chapters 6 and 7; Cadence, *Xtensa ISA Summary
//! for all Xtensa LX Processors* (2022), for the floating-point rows the 2010
//! manual predates. No emulator source of any licence, and no GPL toolchain
//! source, was opened for any part of this core.

pub mod disasm;
pub mod isa;
