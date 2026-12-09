//! The STM32U5 global TrustZone controller (GTZC).
//!
//! One class, `st.gtzc`, for each of the U5's two instances (RM0456 Rev 7
//! §5.3, Tables 28–30): `variant = "u5-gtzc1"` at `0x4003_2400` (TZSC, TZIC
//! and MPCBB1–3, for SRAM1–3) and `variant = "u5-gtzc2"` at `0x4602_3000`
//! (TZSC, TZIC and MPCBB4, for SRAM4). An STM32U5F9/U5G9's GTZC1 is
//! `variant = "u5g9-gtzc1"`: the same instance with the larger parts'
//! securable peripherals and MPCBB1, 2, 3, 5 and 6 for SRAM1–3, SRAM5 and
//! SRAM6 (its GTZC2 is `"u5-gtzc2"`). Each is three things:
//!
//! * the **TZSC**, the registers that say which securable peripheral is
//!   Secure and which is privileged-only (`SECCFGRx`, `PRIVCFGRx`) and the
//!   watermark registers of the external memories (`MPCWMxzCFGR`/`R`);
//! * the **MPCBB**s, one per SRAM, a Secure and a privileged bit for every
//!   512-byte block;
//! * the **TZIC**, which records every illegal access in a flag and raises
//!   the one GTZC interrupt for the flags it has been told to.
//!
//! The registers are the half a firmware programs. The other half — what the
//! bits *do* — is the firewall gate in front of each peripheral and SRAM,
//! and that is modelled too.
//!
//! # The gates
//!
//! A securable peripheral sits behind "an AHB/APB firewall gate that is
//! controlled from TZSC" (§2.2.2), and an SRAM behind its MPCBB. Here each
//! gate is a region of this object that the board maps **instead of** the
//! peripheral, at both of its aliases, naming the peripheral with a link
//! property of the same name:
//!
//! ```text
//! object gtzc1 "st.gtzc" { variant = "u5-gtzc1", tzen = true, usart1 = usart1, sram1 = sram1 }
//! map mem 0x40013800 size 0x34 = gtzc1.usart1     # the Non-secure alias
//! map mem 0x50013800 size 0x34 = gtzc1.usart1     # the Secure alias
//! map mem 0x20000000 size 192K = gtzc1.sram1
//! map mem 0x30000000 size 192K = gtzc1.sram1
//! ```
//!
//! An access that passes is forwarded to the peripheral (or the RAM) with
//! its attributes unchanged. What the gate judges is the access's own
//! security and privilege (`MemAttrs::secure`, `MemAttrs::privileged`) —
//! the transaction's `HNONSEC` and `HPROT`, which on the part come from the
//! core's SAU/IDAU attribution or from a DMA channel's settings — never the
//! alias it came through: §3.5.3's Table 8 is the core's business, and "the
//! GTZC can protect legacy memories and peripherals against nonsecure
//! transactions coming from other masters than the Cortex-M33" (§3.5.4).
//!
//! §5.4.2, "Illegal access definition", is the rule book, and every row of it
//! is followed:
//!
//! | Access | to | does |
//! | --- | --- | --- |
//! | Non-secure, data | a Secure peripheral or SRAM block | reads zero, writes are ignored, and the TZIC flag rises |
//! | Non-secure, fetch | a Secure SRAM block | a bus error, and the flag |
//! | Secure, data | a Non-secure SRAM block | the same as the first row, unless `MPCBBz_CR.SRWILADIS` is set; then it passes |
//! | Secure, fetch | a Non-secure SRAM block | a bus error and the flag, `SRWILADIS` or not |
//! | Secure, data | a Non-secure peripheral | passes |
//! | unprivileged, data | a privileged peripheral or block | reads zero, writes are ignored, **no** flag ("There is no illegal access event generated for illegal read and write access") |
//! | unprivileged, fetch | a privileged block | a bus error, no flag |
//! | any fetch | a peripheral | a bus error: nothing executes from a register block (and the core's default memory map makes the peripheral region execute-never anyway); the flag rises if the access was also a security violation |
//!
//! **A securable master** behind a gate — the DMA2D on a U575/U585 — is not
//! TrustZone-aware, so this TZSC also decides what its own accesses carry:
//! Secure when its `SECCFGRx` bit is set, privileged when its `PRIVCFGRx`
//! bit is. A linked object that publishes a
//! [`MasterAttrs`] is told at bind,
//! and after every register write, reset and load
//! ([`crate::dev::stm32::master`]). The cell is derived from the registers
//! and is not in either snapshot.
//!
//! A debug access (`MemAttrs::debug`) is never judged and never raises a
//! flag: a debugger reading through the gate sees what is behind it, and
//! looking moves nothing.
//!
//! **What it costs.** The SRAM behind an MPCBB is reached through this
//! object on every access rather than as host memory — the price of a
//! decision that depends on who asks, the same one the space's own
//! [`Masters`](crate::core::space::Masters) filter charges, and paid only by a
//! board that maps the gate (the `TZEN = 1` machine). A peripheral was never
//! host memory, so its gate costs one more call.
//!
//! # The registers
//!
//! "All registers are accessed only by words (32-bit)" (§5.6, §5.7, §5.8):
//! anything narrower is a bus error. Offsets are Table 29/30's within the
//! instance, then the CMSIS `GTZC_TZSC_TypeDef`, `GTZC_TZIC_TypeDef` and
//! `GTZC_MPCBB_TypeDef` of `stm32u585xx.h`; bit positions are the header's
//! `GTZC_CFGRx_*_Pos`, which number `SECCFGRx`, `PRIVCFGRx`, `TZIC_IERx`,
//! `SRx` and `FCRx` alike.
//!
//! | Offset | Register | Who may |
//! | --- | --- | --- |
//! | `0x000` | `TZSC_CR`: `LCK` | Secure privileged; `LCK` is set-only and freezes every `SECCFGR`/`PRIVCFGR` until reset |
//! | `0x010`–`0x018` | `TZSC_SECCFGR1–3` | read by anyone; written by Secure transactions only, and a bit whose `PRIV` is set by Secure privileged ones only (§5.6.2) |
//! | `0x020`–`0x028` | `TZSC_PRIVCFGR1–3` | read by anyone; written by privileged transactions only, and a bit whose `SEC` is set by Secure privileged ones only (§5.6.5) |
//! | `0x040`–`0x08C` | `TZSC_MPCWMxzCFGR`/`MPCWMxzR` (GTZC1) | Secure privileged; storage (see below) |
//! | `0x400`–`0x40C` | `TZIC_IER1–4` | Secure privileged |
//! | `0x410`–`0x41C` | `TZIC_SR1–4` | Secure privileged, read-only |
//! | `0x420`–`0x42C` | `TZIC_FCR1–4` | Secure privileged, write one to clear, read zero |
//! | `0x800 + 0x400·k` | `MPCBBz_CR`: `SRWILADIS`, `INVSECSTATE`, `GLOCK` | Secure privileged; `GLOCK` is set-only and freezes `CR` |
//! | `+0x010` | `MPCBBz_CFGLOCKR1`: `SPLCKx` | Secure privileged; set-only, one bit per super-block |
//! | `+0x100 + 4·x` | `MPCBBz_SECCFGRx` | read by anyone; Secure writes only, a bit whose `PRIV` is set by Secure privileged ones only, nothing while `SPLCKx` (§5.8.4) |
//! | `+0x200 + 4·x` | `MPCBBz_PRIVCFGRx` | read by anyone; privileged writes only, a bit whose `SEC` is set by Secure ones only, nothing while `SPLCKx` (§5.8.5) |
//!
//! A refused register access follows the same table as a gate: a
//! Non-secure access to a Secure-only register reads zero, is ignored and
//! raises the block's own flag — `TZSC1`/`TZSC2`, `TZIC1`/`TZIC2` or
//! `MPCBBz_REG` in the last TZIC register — because the TZSC and MPCBB are
//! "TrustZone-aware peripherals" and the TZIC "a secure peripheral, thus it
//! systematically generates an illegal access event when accessed by a
//! nonsecure access" (§5.5); an unprivileged one is silent. A Non-secure
//! write to `SECCFGRx` is the "nonsecure transaction trying to write a
//! secure resource" §5.4.2 makes illegal, and flags; a Non-secure
//! privileged write to `PRIVCFGRx` lands on the bits whose peripheral is
//! Non-secure and flags only if it tried to move one whose peripheral is
//! Secure.
//!
//! Only the bits the part has are writable. On `u5-gtzc1` (a U575/U585) the
//! I2C5/I2C6/USART6, LTDC, GFXTIM, DSI, HSPI1, JPEG, GPU2D and GFXMMU
//! positions of the larger parts read zero, as does everything about
//! MPCBB5/6, and `CFGLOCKR2` (SRAM3's thirty-two super-blocks fit
//! `CFGLOCKR1`). On `u5g9-gtzc1` they are all there, and SRAM1, SRAM3 and
//! SRAM5 — forty-eight, fifty-two and fifty-two super-blocks — have
//! `CFGLOCKR2` for the super-blocks past thirty-one. The TZSC's sixth
//! watermark pair (`MPCWM6`, HSPI1's) is not: it reads zero, as HSPI1 is not
//! modelled.
//!
//! # Reset
//!
//! §5.4.6: every `SECCFGR`/`PRIVCFGR` clears, so every securable peripheral
//! is Non-secure and unprivileged; every MPCBB bit **sets** when `TZEN = 1`
//! ("making these internal memories block secure and privileged by
//! default") and clears when `TZEN = 0`; the watermark registers clear; the
//! TZIC masks every event. `tzen` is the option bit: a board with the
//! Security Extension off has `tzen = false`, and then the Secure-only
//! registers and the TZIC read zero and ignore writes (§3.5.5: "When the
//! TrustZone is deactivated ... all secure registers are RAZ/WI") while the
//! privilege half still works, which is what §3.6.3's privileged-only use of
//! the GTZC is.
//!
//! # What is not modelled
//!
//! * **The watermark controllers' effect.** `MPCWMxzCFGR`/`MPCWMxzR` are
//!   storage with their `SRLOCK`; the external memories and the backup SRAM
//!   are not gated by them, so a Non-secure access to the FMC bank or the
//!   OCTOSPI windows passes where the part would refuse it until secure boot
//!   opens a sub-region.
//! * **Illegal accesses the GTZC does not see.** The TZIC gathers events
//!   from the TrustZone-aware peripherals too (the flash, GPDMA1, RCC, PWR,
//!   EXTI, SYSCFG, RTC, TAMP, LPDMA1, OTFDEC); none of those models raises
//!   one, so their flags never rise. The gate's own sources do.
//! * **`INVSECSTATE`** and the TZSC's report of each peripheral's security
//!   to RCC and the GPIOs (§5.1): storage only, RCC and the ports do not
//!   listen.
//! * The **GTZC clocks** (`RCC_AHB1ENR.GTZC1EN`, `RCC_AHB3ENR.GTZC2EN`):
//!   the block answers whether or not they are set, and the gates filter
//!   regardless, which the firewalls do on the part too.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7: §2.2 (TrustZone, Table 3, Tables 4 and 5), §3.5
//! (the IDAU/SAU split, Tables 8–11), §3.6.3, and §5 (GTZC) whole — §5.4.2
//! for the access rules, §5.4.6 for reset, §5.6–§5.11 for the registers.
//! ST's CMSIS `stm32u585xx.h` (Apache-2.0) for the base addresses, the
//! register structures and every bit position. No emulator, HAL, LL or TF-M
//! source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, RamStore, Region, RegionKind,
    RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::dev::stm32::master::{MasterAttrs, TZSC_MASTER};
use crate::machine::Instance;
use crate::machine::realize::BindCtx;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.gtzc";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output: the TZIC's "global ILA interrupt to NVIC".
pub const IRQ_PIN: &str = "irq";

/// How many bytes a peripheral gate decodes. Larger than any U5
/// peripheral's register block (the OTG's is the largest); a board's `map`
/// clips it to the peripheral's own size.
pub const PORT_BYTES: u64 = 0x4_0000;

/// One SRAM block, the MPCBB's granule (§5.4.4).
pub const BLOCK_BYTES: u64 = 512;

/// One super-block: thirty-two blocks, one `SECCFGR`/`PRIVCFGR` word.
pub const SUPER_BLOCK_BYTES: u64 = 32 * BLOCK_BYTES;

// -- TZSC ----------------------------------------------------------------------

const TZSC_CR: u64 = 0x000;
const TZSC_SECCFGR1: u64 = 0x010;
const TZSC_PRIVCFGR1: u64 = 0x020;
/// The first and last watermark registers (`MPCWM1ACFGR` … `MPCWM5BR`).
const TZSC_MPCWM_FIRST: u64 = 0x040;
const TZSC_MPCWM_LAST: u64 = 0x08c;
const MPCWM_WORDS: usize = ((TZSC_MPCWM_LAST - TZSC_MPCWM_FIRST) / 4 + 1) as usize;
/// `TZSC_CR.LCK`.
const CR_LCK: u32 = 1 << 0;
/// `MPCWMxzCFGR`: `PRIV` 9, `SEC` 8, `SRLOCK` 1, `SREN` 0.
const MPCWM_CFGR_MASK: u32 = 0x0000_0303;
const MPCWM_CFGR_SRLOCK: u32 = 1 << 1;
/// `MPCWMxzR`: `SUBz_LENGTH[11:0]` at 27:16, `SUBz_START[10:0]` at 10:0.
const MPCWM_R_MASK: u32 = 0x0fff_07ff;

// -- TZIC ----------------------------------------------------------------------

const TZIC_BASE: u64 = 0x400;
const TZIC_IER1: u64 = 0x00;
const TZIC_SR1: u64 = 0x10;
const TZIC_FCR1: u64 = 0x20;
const TZIC_END: u64 = 0x30;

// -- MPCBB ---------------------------------------------------------------------

/// Where the first MPCBB is in each instance (Tables 29 and 30).
const MPCBB_BASE: u64 = 0x800;
/// How far apart they are.
const MPCBB_STRIDE: u64 = 0x400;
const MPCBB_CR: u64 = 0x000;
const MPCBB_CFGLOCKR1: u64 = 0x010;
const MPCBB_CFGLOCKR2: u64 = 0x014;
const MPCBB_SECCFGR0: u64 = 0x100;
const MPCBB_PRIVCFGR0: u64 = 0x200;
/// `MPCBBz_CR.SRWILADIS`: Secure data accesses to Non-secure blocks allowed.
pub const MPCBB_CR_SRWILADIS: u32 = 1 << 31;
/// `MPCBBz_CR.INVSECSTATE`: the SRAM clocks' security inverted. Storage.
pub const MPCBB_CR_INVSECSTATE: u32 = 1 << 30;
/// `MPCBBz_CR.GLOCK`: `CR` frozen until reset.
pub const MPCBB_CR_GLOCK: u32 = 1 << 0;
const MPCBB_CR_MASK: u32 = MPCBB_CR_SRWILADIS | MPCBB_CR_INVSECSTATE | MPCBB_CR_GLOCK;

// ---------------------------------------------------------------------------
// The two instances
// ---------------------------------------------------------------------------

/// Which GTZC instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Variant {
    /// GTZC1 of an STM32U575/U585: TZSC with three `SECCFGR`s and the
    /// watermark registers, a TZIC of four registers, MPCBB1–3.
    U5Gtzc1,
    /// GTZC2 of an STM32U575/U585: TZSC with one `SECCFGR` (the APB3
    /// peripherals), a TZIC of two registers, MPCBB4. The STM32U5Fx/5Gx's
    /// GTZC2 is the same instance.
    U5Gtzc2,
    /// GTZC1 of an STM32U5F9/U5G9: GTZC1 with the larger parts' securable
    /// peripherals (USART6, I2C5/I2C6, LTDC, DSI, GFXTIM, GPU2D, GFXMMU,
    /// HSPI1, DCACHE2, JPEG) and MPCBB1, 2, 3, 5 and 6 over SRAM1 768 KiB,
    /// SRAM2 64 KiB, SRAM3 832 KiB, SRAM5 832 KiB and SRAM6 512 KiB.
    U5g9Gtzc1,
}

impl Variant {
    /// Every spelling a machine file may write.
    pub const NAMES: &'static [&'static str] = &["u5-gtzc1", "u5-gtzc2", "u5g9-gtzc1"];

    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::U5Gtzc1 => "u5-gtzc1",
            Variant::U5Gtzc2 => "u5-gtzc2",
            Variant::U5g9Gtzc1 => "u5g9-gtzc1",
        }
    }

    fn from_name(name: &str) -> Option<Variant> {
        match name {
            "u5-gtzc1" => Some(Variant::U5Gtzc1),
            "u5-gtzc2" => Some(Variant::U5Gtzc2),
            "u5g9-gtzc1" => Some(Variant::U5g9Gtzc1),
            _ => None,
        }
    }

    /// How many bytes of registers the instance decodes: the TZSC, the TZIC
    /// and its MPCBBs, each 1 KiB.
    #[must_use]
    pub const fn register_bytes(self) -> u64 {
        MPCBB_BASE + MPCBB_STRIDE * self.srams().len() as u64
    }

    /// The writable bits of `SECCFGR1–3` (and of `PRIVCFGR1–3`, which match).
    const fn tzsc_masks(self) -> [u32; 3] {
        match self {
            // RM0456 Table 4, the U575/585 column; positions from
            // `GTZC_CFGR1..3_*_Pos`. CFGR1 bits 0-19 (no I2C5/I2C6/USART6);
            // CFGR2 bits 0-8 (bit 9 is the U535's USB or the U59x's LTDC);
            // CFGR3 bits 0-22.
            Variant::U5Gtzc1 => [0x000f_ffff, 0x0000_01ff, 0x007f_ffff],
            // SPI3 0, LPUART1 1, I2C3 2, LPTIM1 3, LPTIM3 4, LPTIM4 5, OPAMP 6,
            // COMP 7, ADC4 8, VREFBUF 9, DAC1 11, ADF1 12.
            Variant::U5Gtzc2 => [0x0000_1bff, 0, 0],
            // The U5Fx/5Gx column: CFGR1 adds USART6 21, I2C5 22, I2C6 23;
            // CFGR2 LTDC 9, DSI 10, GFXTIM 11; CFGR3 GPU2D 23, GFXMMU 24,
            // GFXMMU_REG 25, HSPI1_REG 26, DCACHE2_REG 27, JPEG 28
            // (`stm32u5g9xx.h`; RM0456 §5.6.2-§5.6.4).
            Variant::U5g9Gtzc1 => [0x00ff_ffff, 0x0000_0fff, 0x1fff_ffff],
        }
    }

    /// The writable bits of `TZIC_IER1–4` (and the bits of `SR`/`FCR`).
    const fn tzic_masks(self) -> [u32; 4] {
        let tzsc = self.tzsc_masks();
        match self {
            // IER4: GPDMA1 0, FLASH_REG 1, FLASH 2, OTFDEC1 3, OTFDEC2 4,
            // TZSC1 14, TZIC1 15, OCTOSPI1_MEM 16, FSMC_MEM 17, BKPSRAM 18,
            // OCTOSPI2_MEM 19, SRAM1 24, MPCBB1_REG 25, SRAM2 26,
            // MPCBB2_REG 27, SRAM3 28, MPCBB3_REG 29 (§5.7.4).
            Variant::U5Gtzc1 => [tzsc[0], tzsc[1], tzsc[2], 0x3f0f_c01f],
            // IER2: SYSCFG 0, RTC 1, TAMP 2, PWR 3, RCC 4, LPDMA1 5, EXTI 6,
            // TZSC2 14, TZIC2 15, SRAM4 24, MPCBB4_REG 25 (§5.10.2).
            Variant::U5Gtzc2 => [tzsc[0], 0x0300_c07f, 0, 0],
            // IER4 as GTZC1's, plus HSPI1_MEM 20, SRAM6 22, MPCBB6_REG 23,
            // SRAM5 30, MPCBB5_REG 31 (`GTZC_CFGR4_*_Pos`).
            Variant::U5g9Gtzc1 => [tzsc[0], tzsc[1], tzsc[2], 0xffdf_c01f],
        }
    }

    /// The TZIC flag for an illegal access to this instance's own TZSC.
    const fn tzsc_flag(self) -> Flag {
        match self {
            Variant::U5Gtzc1 | Variant::U5g9Gtzc1 => Flag { reg: 3, bit: 14 },
            Variant::U5Gtzc2 => Flag { reg: 1, bit: 14 },
        }
    }

    /// The TZIC flag for an illegal access to the TZIC itself.
    const fn tzic_flag(self) -> Flag {
        match self {
            Variant::U5Gtzc1 | Variant::U5g9Gtzc1 => Flag { reg: 3, bit: 15 },
            Variant::U5Gtzc2 => Flag { reg: 1, bit: 15 },
        }
    }

    /// How many `SECCFGR`s the TZSC has.
    const fn tzsc_regs(self) -> usize {
        match self {
            Variant::U5Gtzc1 | Variant::U5g9Gtzc1 => 3,
            Variant::U5Gtzc2 => 1,
        }
    }

    /// Whether the TZSC has the watermark registers.
    const fn has_mpcwm(self) -> bool {
        matches!(self, Variant::U5Gtzc1 | Variant::U5g9Gtzc1)
    }

    /// How many TZIC registers of each kind.
    const fn tzic_regs(self) -> usize {
        match self {
            Variant::U5Gtzc1 | Variant::U5g9Gtzc1 => 4,
            Variant::U5Gtzc2 => 2,
        }
    }

    /// The securable peripherals this instance's TZSC gates.
    #[must_use]
    pub const fn ports(self) -> &'static [Port] {
        match self {
            Variant::U5Gtzc1 => GTZC1_PORTS,
            Variant::U5Gtzc2 => GTZC2_PORTS,
            Variant::U5g9Gtzc1 => GTZC1_U5G9_PORTS,
        }
    }

    /// The SRAMs this instance's MPCBBs guard.
    #[must_use]
    pub const fn srams(self) -> &'static [Sram] {
        match self {
            Variant::U5Gtzc1 => GTZC1_SRAMS,
            Variant::U5Gtzc2 => GTZC2_SRAMS,
            Variant::U5g9Gtzc1 => GTZC1_U5G9_SRAMS,
        }
    }
}

/// One TZIC flag: register `reg` (0 for `SR1`), bit `bit`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Flag {
    reg: u8,
    bit: u8,
}

impl Flag {
    const fn mask(self) -> u32 {
        1 << self.bit
    }
}

/// A securable peripheral behind a TZSC gate: its name (the gate region's
/// and the link property's), and its bit in `SECCFGRx`/`PRIVCFGRx`, which is
/// also its bit in the TZIC's `IERx`/`SRx`/`FCRx`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Port {
    /// The region and link-property name, lower case.
    pub name: &'static str,
    /// Which `SECCFGR`: 0 for `SECCFGR1`.
    pub reg: u8,
    /// The bit.
    pub bit: u8,
    /// The region of the linked object the gate forwards to: `""`, its own,
    /// for every port but the GFXMMU's virtual buffers (`"vb"`).
    pub region: &'static str,
    /// How many bytes the gate decodes: [`PORT_BYTES`] for a register
    /// block, 16 MiB for the GFXMMU's virtual buffers.
    pub bytes: u64,
}

/// An SRAM behind an MPCBB.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Sram {
    /// The region and link-property name, lower case.
    pub name: &'static str,
    /// How many 16 KiB super-blocks (Table 33): the SRAM is this many
    /// [`SUPER_BLOCK_BYTES`].
    pub super_blocks: u32,
    /// The TZIC register holding its two flags (0 for `SR1`).
    tzic_reg: u8,
    /// Its illegal-access flag; the `MPCBBz_REG` flag is the next bit.
    tzic_bit: u8,
}

impl Sram {
    /// The SRAM's size in bytes.
    #[must_use]
    pub const fn bytes(&self) -> u64 {
        self.super_blocks as u64 * SUPER_BLOCK_BYTES
    }

    const fn access_flag(&self) -> Flag {
        Flag {
            reg: self.tzic_reg,
            bit: self.tzic_bit,
        }
    }

    const fn register_flag(&self) -> Flag {
        Flag {
            reg: self.tzic_reg,
            bit: self.tzic_bit + 1,
        }
    }
}

const fn port(name: &'static str, reg: u8, bit: u8) -> Port {
    Port {
        name,
        reg,
        bit,
        region: "",
        bytes: PORT_BYTES,
    }
}

/// GTZC1's securable peripherals on a U575/U585: `GTZC_CFGR1..3_*_Pos`.
const GTZC1_PORTS: &[Port] = &[
    port("tim2", 0, 0),
    port("tim3", 0, 1),
    port("tim4", 0, 2),
    port("tim5", 0, 3),
    port("tim6", 0, 4),
    port("tim7", 0, 5),
    port("wwdg", 0, 6),
    port("iwdg", 0, 7),
    port("spi2", 0, 8),
    port("usart2", 0, 9),
    port("usart3", 0, 10),
    port("uart4", 0, 11),
    port("uart5", 0, 12),
    port("i2c1", 0, 13),
    port("i2c2", 0, 14),
    port("crs", 0, 15),
    port("i2c4", 0, 16),
    port("lptim2", 0, 17),
    port("fdcan1", 0, 18),
    port("ucpd1", 0, 19),
    port("tim1", 1, 0),
    port("spi1", 1, 1),
    port("tim8", 1, 2),
    port("usart1", 1, 3),
    port("tim15", 1, 4),
    port("tim16", 1, 5),
    port("tim17", 1, 6),
    port("sai1", 1, 7),
    port("sai2", 1, 8),
    port("mdf1", 2, 0),
    port("cordic", 2, 1),
    port("fmac", 2, 2),
    port("crc", 2, 3),
    port("tsc", 2, 4),
    port("dma2d", 2, 5),
    port("icache", 2, 6),
    port("dcache1", 2, 7),
    port("adc12", 2, 8),
    port("dcmi", 2, 9),
    port("otg", 2, 10),
    port("aes", 2, 11),
    port("hash", 2, 12),
    port("rng", 2, 13),
    port("pka", 2, 14),
    port("saes", 2, 15),
    port("octospim", 2, 16),
    port("sdmmc1", 2, 17),
    port("sdmmc2", 2, 18),
    port("fmc", 2, 19),
    port("octospi1", 2, 20),
    port("octospi2", 2, 21),
    port("ramcfg", 2, 22),
];

/// GTZC2's: the APB3 peripherals, `GTZC_CFGR1_*_Pos` for SPI3 … ADF1.
const GTZC2_PORTS: &[Port] = &[
    port("spi3", 0, 0),
    port("lpuart1", 0, 1),
    port("i2c3", 0, 2),
    port("lptim1", 0, 3),
    port("lptim3", 0, 4),
    port("lptim4", 0, 5),
    port("opamp", 0, 6),
    port("comp", 0, 7),
    port("adc4", 0, 8),
    port("vrefbuf", 0, 9),
    port("dac1", 0, 11),
    port("adf1", 0, 12),
];

/// MPCBB1–3 (Table 33): SRAM1 192 KiB, SRAM2 64 KiB, SRAM3 512 KiB; their
/// flags are `TZIC_SR4` bits 24–29.
const GTZC1_SRAMS: &[Sram] = &[
    Sram {
        name: "sram1",
        super_blocks: 12,
        tzic_reg: 3,
        tzic_bit: 24,
    },
    Sram {
        name: "sram2",
        super_blocks: 4,
        tzic_reg: 3,
        tzic_bit: 26,
    },
    Sram {
        name: "sram3",
        super_blocks: 32,
        tzic_reg: 3,
        tzic_bit: 28,
    },
];

/// MPCBB4: SRAM4, 16 KiB, flags in `GTZC2_TZIC_SR2` bits 24 and 25.
const GTZC2_SRAMS: &[Sram] = &[Sram {
    name: "sram4",
    super_blocks: 1,
    tzic_reg: 1,
    tzic_bit: 24,
}];

/// GTZC1's securable peripherals on a U5F9/U5G9: the U575/U585's, then the
/// larger parts' (`GTZC_CFGR1..3_*_Pos` of `stm32u5g9xx.h`). `ltdc` is the
/// `LTDCUSB` bit, which "is secure for the LTDC on STM32U59x/5Ax/5Fx/5Gx"
/// (RM0456 §5.6.3). The GFXMMU has two: its registers (`GFXMMU_REG`, the
/// `gfxmmu` port) and its virtual buffers (`GFXMMU`, `gfxmmu-vb`, which
/// forwards to the linked object's `vb` region).
const GTZC1_U5G9_PORTS: &[Port] = &[
    port("tim2", 0, 0),
    port("tim3", 0, 1),
    port("tim4", 0, 2),
    port("tim5", 0, 3),
    port("tim6", 0, 4),
    port("tim7", 0, 5),
    port("wwdg", 0, 6),
    port("iwdg", 0, 7),
    port("spi2", 0, 8),
    port("usart2", 0, 9),
    port("usart3", 0, 10),
    port("uart4", 0, 11),
    port("uart5", 0, 12),
    port("i2c1", 0, 13),
    port("i2c2", 0, 14),
    port("crs", 0, 15),
    port("i2c4", 0, 16),
    port("lptim2", 0, 17),
    port("fdcan1", 0, 18),
    port("ucpd1", 0, 19),
    port("usart6", 0, 21),
    port("i2c5", 0, 22),
    port("i2c6", 0, 23),
    port("tim1", 1, 0),
    port("spi1", 1, 1),
    port("tim8", 1, 2),
    port("usart1", 1, 3),
    port("tim15", 1, 4),
    port("tim16", 1, 5),
    port("tim17", 1, 6),
    port("sai1", 1, 7),
    port("sai2", 1, 8),
    port("ltdc", 1, 9),
    port("dsi", 1, 10),
    port("gfxtim", 1, 11),
    port("mdf1", 2, 0),
    port("cordic", 2, 1),
    port("fmac", 2, 2),
    port("crc", 2, 3),
    port("tsc", 2, 4),
    port("dma2d", 2, 5),
    port("icache", 2, 6),
    port("dcache1", 2, 7),
    port("adc12", 2, 8),
    port("dcmi", 2, 9),
    port("otg", 2, 10),
    port("aes", 2, 11),
    port("hash", 2, 12),
    port("rng", 2, 13),
    port("pka", 2, 14),
    port("saes", 2, 15),
    port("octospim", 2, 16),
    port("sdmmc1", 2, 17),
    port("sdmmc2", 2, 18),
    port("fmc", 2, 19),
    port("octospi1", 2, 20),
    port("octospi2", 2, 21),
    port("ramcfg", 2, 22),
    port("gpu2d", 2, 23),
    Port {
        name: "gfxmmu-vb",
        reg: 2,
        bit: 24,
        region: "vb",
        bytes: 0x100_0000,
    },
    port("gfxmmu", 2, 25),
    port("hspi1", 2, 26),
    port("dcache2", 2, 27),
    port("jpeg", 2, 28),
];

/// MPCBB1, 2, 3, 5 and 6 of a U5F9/U5G9, in register order (MPCBB5 at
/// `0x1400`, MPCBB6 at `0x1800` within the instance: `GTZC_MPCBB5_BASE`,
/// `GTZC_MPCBB6_BASE`). SRAM1 768 KiB, SRAM2 64 KiB, SRAM3 and SRAM5
/// 832 KiB, SRAM6 512 KiB (`SRAMx_SIZE`); the flags are `TZIC_SR4` bits
/// 24–31 and 22–23 (`GTZC_CFGR4_SRAMx_Pos`).
const GTZC1_U5G9_SRAMS: &[Sram] = &[
    Sram {
        name: "sram1",
        super_blocks: 48,
        tzic_reg: 3,
        tzic_bit: 24,
    },
    Sram {
        name: "sram2",
        super_blocks: 4,
        tzic_reg: 3,
        tzic_bit: 26,
    },
    Sram {
        name: "sram3",
        super_blocks: 52,
        tzic_reg: 3,
        tzic_bit: 28,
    },
    Sram {
        name: "sram5",
        super_blocks: 52,
        tzic_reg: 3,
        tzic_bit: 30,
    },
    Sram {
        name: "sram6",
        super_blocks: 32,
        tzic_reg: 3,
        tzic_bit: 22,
    },
];

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// One MPCBB's registers.
#[derive(Debug)]
struct Mpcbb {
    cr: AtomicU32,
    /// `CFGLOCKR1` and `CFGLOCKR2`: one bit per super-block. Only an SRAM of
    /// more than thirty-two super-blocks has the second.
    cfglock: [AtomicU32; 2],
    sec: Box<[AtomicU32]>,
    privc: Box<[AtomicU32]>,
}

impl Mpcbb {
    fn new(sram: &Sram) -> Mpcbb {
        let words = sram.super_blocks as usize;
        Mpcbb {
            cr: AtomicU32::new(0),
            cfglock: [AtomicU32::new(0), AtomicU32::new(0)],
            sec: (0..words).map(|_| AtomicU32::new(0)).collect(),
            privc: (0..words).map(|_| AtomicU32::new(0)).collect(),
        }
    }

    fn reset(&self, tzen: bool) {
        self.cr.store(0, Ordering::Relaxed);
        for w in &self.cfglock {
            w.store(0, Ordering::Relaxed);
        }
        let fill = if tzen { u32::MAX } else { 0 };
        for w in self.sec.iter().chain(self.privc.iter()) {
            w.store(fill, Ordering::Relaxed);
        }
    }

    /// `CFGLOCKRn`'s writable bits (`n` 0 for `CFGLOCKR1`): one per
    /// super-block.
    fn lock_mask(&self, n: usize) -> u32 {
        match self.sec.len().saturating_sub(32 * n) {
            0 => 0,
            k if k >= 32 => u32::MAX,
            k => (1u32 << k) - 1,
        }
    }

    /// Whether super-block `x` is locked (`SPLCKx`).
    fn locked(&self, x: usize) -> bool {
        self.cfglock[x / 32].load(Ordering::Relaxed) & (1 << (x % 32)) != 0
    }

    /// Whether the SRAM has a `CFGLOCKR2`: more than thirty-two
    /// super-blocks. Its snapshot carries the second word only then, so a
    /// U575/U585 snapshot keeps its encoding.
    fn has_cfglock2(&self) -> bool {
        self.sec.len() > 32
    }
}

/// Everything the registers hold. Atomics, so that a gate judges an access
/// without a lock; every write is made under [`Shared::write`], so a
/// read-modify-write cannot interleave with another.
struct Shared {
    variant: Variant,
    tzen: bool,
    /// Serializes register writes. A leaf: nothing is called with it held.
    write: Mutex<()>,
    tzsc_cr: AtomicU32,
    sec: [AtomicU32; 3],
    privc: [AtomicU32; 3],
    mpcwm: [AtomicU32; MPCWM_WORDS],
    ier: [AtomicU32; 4],
    sr: [AtomicU32; 4],
    mpcbb: Vec<Mpcbb>,
    /// The interrupt output, once a board connects it.
    irq: Mutex<Option<WireSource>>,
    /// The level last driven, so an unchanged level is not driven again.
    irq_level: AtomicBool,
    /// The securable masters behind this TZSC's gates that publish a
    /// [`MasterAttrs`], each with its port: what their accesses carry is
    /// what `SECCFGRx`/`PRIVCFGRx` say. Set at bind; a leaf, taken with
    /// nothing else held.
    masters: Mutex<Vec<(Port, Arc<MasterAttrs>)>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("variant", &self.variant)
            .field("tzen", &self.tzen)
            .field("sec", &self.sec)
            .field("privc", &self.privc)
            .field("sr", &self.sr)
            .finish_non_exhaustive()
    }
}

/// What a gate decides about one access.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Verdict {
    /// Forward it.
    Pass,
    /// Read zero, ignore the write: an unprivileged access to a privileged
    /// resource.
    Silent,
    /// Read zero, ignore the write, raise the flag.
    Illegal,
    /// A bus error, raising the flag when `flag` is set.
    Fault { flag: bool },
}

impl Shared {
    fn new(variant: Variant, tzen: bool) -> Shared {
        let shared = Shared {
            variant,
            tzen,
            write: Mutex::with_rank(LockRank::LEAF, ()),
            tzsc_cr: AtomicU32::new(0),
            sec: [const { AtomicU32::new(0) }; 3],
            privc: [const { AtomicU32::new(0) }; 3],
            mpcwm: [const { AtomicU32::new(0) }; MPCWM_WORDS],
            ier: [const { AtomicU32::new(0) }; 4],
            sr: [const { AtomicU32::new(0) }; 4],
            mpcbb: variant.srams().iter().map(Mpcbb::new).collect(),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            irq_level: AtomicBool::new(false),
            masters: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        };
        shared.reset_registers();
        shared
    }

    /// Every register to its reset value (§5.4.6). The caller drives `irq`.
    fn reset_registers(&self) {
        let _w = self.write.lock();
        self.tzsc_cr.store(0, Ordering::Relaxed);
        for w in self
            .sec
            .iter()
            .chain(&self.privc)
            .chain(&self.mpcwm)
            .chain(&self.ier)
            .chain(&self.sr)
        {
            w.store(0, Ordering::Relaxed);
        }
        for m in &self.mpcbb {
            m.reset(self.tzen);
        }
    }

    /// Tell every linked master what the TZSC now makes of it. Called with
    /// no lock held, after anything that can move `SECCFGRx`/`PRIVCFGRx`.
    fn publish_masters(&self) {
        let masters = self.masters.lock();
        for (port, attrs) in masters.iter() {
            let reg = port.reg as usize;
            let bit = 1u32 << port.bit;
            attrs.set(
                self.tzen && self.sec[reg].load(Ordering::Relaxed) & bit != 0,
                self.privc[reg].load(Ordering::Relaxed) & bit != 0,
            );
        }
    }

    /// Raise a TZIC flag. A debug access never gets here.
    fn flag(&self, flag: Flag) {
        if !self.tzen {
            // "TZIC is available only when the system is TrustZone enabled".
            return;
        }
        let mask = flag.mask() & self.variant.tzic_masks()[flag.reg as usize];
        self.sr[flag.reg as usize].fetch_or(mask, Ordering::Relaxed);
        self.refresh_irq();
    }

    /// Whether any flag is raised with its enable set.
    fn pending(&self) -> bool {
        (0..4)
            .any(|i| self.sr[i].load(Ordering::Relaxed) & self.ier[i].load(Ordering::Relaxed) != 0)
    }

    /// Drive `irq` to what `SRx & IERx` says. Called with no lock held.
    fn refresh_irq(&self) {
        let level = self.pending();
        let source = self.irq.lock().clone();
        if let Some(source) = source
            && self.irq_level.swap(level, Ordering::Relaxed) != level
        {
            source.set(Level::from_bool(level));
        }
    }

    /// Drive `irq` unconditionally: after a connect, a reset or a load.
    fn drive_irq(&self) {
        let level = self.pending();
        self.irq_level.store(level, Ordering::Relaxed);
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(level));
        }
    }

    /// Whether `attrs` counts as Secure for a register's rules. With
    /// `TZEN = 0` there is no Secure state and no Secure-only register to
    /// keep anyone out of: the privilege rules are all that is left.
    fn secure(&self, attrs: MemAttrs) -> bool {
        attrs.secure || attrs.debug || !self.tzen
    }

    fn privileged(attrs: MemAttrs) -> bool {
        attrs.privileged || attrs.debug
    }

    // -- the gates --------------------------------------------------------

    /// §5.4.2 for a securable peripheral.
    fn judge_port(&self, port: &Port, attrs: MemAttrs) -> Verdict {
        if attrs.debug {
            return Verdict::Pass;
        }
        let reg = port.reg as usize;
        let bit = 1u32 << port.bit;
        let secure_only = self.tzen && self.sec[reg].load(Ordering::Relaxed) & bit != 0;
        let mismatch = secure_only && !attrs.secure;
        if attrs.is_fetch() {
            return Verdict::Fault { flag: mismatch };
        }
        if mismatch {
            return Verdict::Illegal;
        }
        if self.privc[reg].load(Ordering::Relaxed) & bit != 0 && !attrs.privileged {
            return Verdict::Silent;
        }
        Verdict::Pass
    }

    /// §5.4.2 for `len` bytes at `offset` in the SRAM behind MPCBB `index`.
    fn judge_sram(&self, index: usize, offset: u64, len: usize, attrs: MemAttrs) -> Verdict {
        if attrs.debug {
            return Verdict::Pass;
        }
        let m = &self.mpcbb[index];
        let fetch = attrs.is_fetch();
        let srwiladis = m.cr.load(Ordering::Relaxed) & MPCBB_CR_SRWILADIS != 0;
        let first = offset / BLOCK_BYTES;
        let last = (offset + len.max(1) as u64 - 1) / BLOCK_BYTES;
        let mut silent = false;
        for block in first..=last {
            let word = (block / 32) as usize;
            let Some(sec) = m.sec.get(word) else {
                return Verdict::Fault { flag: false };
            };
            let bit = 1u32 << (block % 32);
            if self.tzen {
                let secure_block = sec.load(Ordering::Relaxed) & bit != 0;
                let illegal = if secure_block {
                    !attrs.secure
                } else {
                    attrs.secure && (fetch || !srwiladis)
                };
                if illegal {
                    return if fetch {
                        Verdict::Fault { flag: true }
                    } else {
                        Verdict::Illegal
                    };
                }
            }
            if m.privc[word].load(Ordering::Relaxed) & bit != 0 && !attrs.privileged {
                if fetch {
                    return Verdict::Fault { flag: false };
                }
                silent = true;
            }
        }
        if silent {
            Verdict::Silent
        } else {
            Verdict::Pass
        }
    }

    // -- the register block -----------------------------------------------

    /// A register read: zero where the access is refused, after raising the
    /// flag a refusal calls for.
    fn read_register(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let variant = self.variant;
        match offset {
            TZSC_CR => self.secure_privileged(attrs, variant.tzsc_flag(), || {
                self.tzsc_cr.load(Ordering::Relaxed)
            }),
            o if (TZSC_SECCFGR1..TZSC_SECCFGR1 + 4 * variant.tzsc_regs() as u64).contains(&o) => {
                if self.tzen {
                    self.sec[((o - TZSC_SECCFGR1) / 4) as usize].load(Ordering::Relaxed)
                } else {
                    0
                }
            }
            o if (TZSC_PRIVCFGR1..TZSC_PRIVCFGR1 + 4 * variant.tzsc_regs() as u64).contains(&o) => {
                self.privc[((o - TZSC_PRIVCFGR1) / 4) as usize].load(Ordering::Relaxed)
            }
            o if variant.has_mpcwm() && (TZSC_MPCWM_FIRST..=TZSC_MPCWM_LAST).contains(&o) => {
                if !mpcwm_present(o) || !self.tzen {
                    return 0;
                }
                self.secure_privileged(attrs, variant.tzsc_flag(), || {
                    self.mpcwm[((o - TZSC_MPCWM_FIRST) / 4) as usize].load(Ordering::Relaxed)
                })
            }
            o if (TZIC_BASE..TZIC_BASE + TZIC_END).contains(&o) => {
                if !self.tzen {
                    return 0;
                }
                self.secure_privileged(attrs, variant.tzic_flag(), || {
                    let r = o - TZIC_BASE;
                    let n = ((r & 0xf) / 4) as usize;
                    if n >= variant.tzic_regs() {
                        return 0;
                    }
                    match r & !0xf {
                        TZIC_IER1 => self.ier[n].load(Ordering::Relaxed),
                        TZIC_SR1 => self.sr[n].load(Ordering::Relaxed),
                        // `FCRx` reads zero.
                        _ => 0,
                    }
                })
            }
            o if o >= MPCBB_BASE => {
                let index = ((o - MPCBB_BASE) / MPCBB_STRIDE) as usize;
                let Some(sram) = variant.srams().get(index) else {
                    return 0;
                };
                let m = &self.mpcbb[index];
                let r = (o - MPCBB_BASE) % MPCBB_STRIDE;
                let words = m.sec.len() as u64;
                match r {
                    MPCBB_CR => self.secure_privileged(attrs, sram.register_flag(), || {
                        m.cr.load(Ordering::Relaxed)
                    }),
                    MPCBB_CFGLOCKR1 => self.secure_privileged(attrs, sram.register_flag(), || {
                        m.cfglock[0].load(Ordering::Relaxed)
                    }),
                    MPCBB_CFGLOCKR2 if m.has_cfglock2() => {
                        self.secure_privileged(attrs, sram.register_flag(), || {
                            m.cfglock[1].load(Ordering::Relaxed)
                        })
                    }
                    r if (MPCBB_SECCFGR0..MPCBB_SECCFGR0 + 4 * words).contains(&r) => {
                        m.sec[((r - MPCBB_SECCFGR0) / 4) as usize].load(Ordering::Relaxed)
                    }
                    r if (MPCBB_PRIVCFGR0..MPCBB_PRIVCFGR0 + 4 * words).contains(&r) => {
                        m.privc[((r - MPCBB_PRIVCFGR0) / 4) as usize].load(Ordering::Relaxed)
                    }
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    /// A Secure-privileged-only register: Non-secure is refused and flagged,
    /// unprivileged is refused silently (§5.4.2), else `value`.
    fn secure_privileged(&self, attrs: MemAttrs, flag: Flag, value: impl FnOnce() -> u32) -> u32 {
        if !self.secure(attrs) {
            self.flag(flag);
            return 0;
        }
        if !Self::privileged(attrs) {
            return 0;
        }
        value()
    }

    /// A register write. Flags raised along the way are raised after the
    /// write lock is released; the caller refreshes nothing.
    fn write_register(&self, offset: u64, value: u32, attrs: MemAttrs) {
        let raise = {
            let _w = self.write.lock();
            self.write_locked(offset, value, attrs)
        };
        if let Some(flag) = raise {
            self.flag(flag);
        } else if (TZIC_BASE..TZIC_BASE + TZIC_END).contains(&offset) {
            self.refresh_irq();
        }
        if offset < TZIC_BASE {
            self.publish_masters();
        }
    }

    /// The body of [`Shared::write_register`], under the write lock. Returns
    /// the flag to raise, if the write was an illegal one.
    fn write_locked(&self, offset: u64, value: u32, attrs: MemAttrs) -> Option<Flag> {
        let variant = self.variant;
        let secure = self.secure(attrs);
        let privileged = Self::privileged(attrs);
        // The Secure-only check every Secure-privileged register shares.
        let sp = |flag: Flag| -> core::result::Result<(), Option<Flag>> {
            if !secure {
                Err(Some(flag))
            } else if !privileged {
                Err(None)
            } else {
                Ok(())
            }
        };
        let locked = self.tzsc_cr.load(Ordering::Relaxed) & CR_LCK != 0;
        match offset {
            TZSC_CR => match sp(variant.tzsc_flag()) {
                Err(flag) => flag,
                Ok(()) => {
                    // `LCK` is set-only ("rs").
                    self.tzsc_cr.fetch_or(value & CR_LCK, Ordering::Relaxed);
                    None
                }
            },
            o if (TZSC_SECCFGR1..TZSC_SECCFGR1 + 4 * variant.tzsc_regs() as u64).contains(&o) => {
                if !self.tzen {
                    return None;
                }
                let n = ((o - TZSC_SECCFGR1) / 4) as usize;
                if !secure {
                    return Some(variant.tzsc_flag());
                }
                if locked {
                    return None;
                }
                let mut writable = variant.tzsc_masks()[n];
                if !privileged {
                    // §5.6.2: a bit whose PRIV is set wants a privileged
                    // writer.
                    writable &= !self.privc[n].load(Ordering::Relaxed);
                }
                let old = self.sec[n].load(Ordering::Relaxed);
                self.sec[n].store((old & !writable) | (value & writable), Ordering::Relaxed);
                None
            }
            o if (TZSC_PRIVCFGR1..TZSC_PRIVCFGR1 + 4 * variant.tzsc_regs() as u64).contains(&o) => {
                let n = ((o - TZSC_PRIVCFGR1) / 4) as usize;
                if !privileged || locked {
                    return None;
                }
                let mask = variant.tzsc_masks()[n];
                let old = self.privc[n].load(Ordering::Relaxed);
                let mut writable = mask;
                let mut raise = None;
                if !secure {
                    // §5.6.5: a bit whose peripheral is Secure is the Secure
                    // world's to move.
                    let held = self.sec[n].load(Ordering::Relaxed);
                    writable &= !held;
                    if (old ^ value) & held & mask != 0 {
                        raise = Some(variant.tzsc_flag());
                    }
                }
                self.privc[n].store((old & !writable) | (value & writable), Ordering::Relaxed);
                raise
            }
            o if variant.has_mpcwm() && (TZSC_MPCWM_FIRST..=TZSC_MPCWM_LAST).contains(&o) => {
                if !mpcwm_present(o) || !self.tzen {
                    return None;
                }
                if let Err(flag) = sp(variant.tzsc_flag()) {
                    return flag;
                }
                let i = ((o - TZSC_MPCWM_FIRST) / 4) as usize;
                // Each sub-region is a CFGR then its R; SRLOCK freezes both.
                let cfgr = i & !1;
                if self.mpcwm[cfgr].load(Ordering::Relaxed) & MPCWM_CFGR_SRLOCK != 0 {
                    return None;
                }
                let mask = if i == cfgr {
                    MPCWM_CFGR_MASK
                } else {
                    MPCWM_R_MASK
                };
                self.mpcwm[i].store(value & mask, Ordering::Relaxed);
                None
            }
            o if (TZIC_BASE..TZIC_BASE + TZIC_END).contains(&o) => {
                if !self.tzen {
                    return None;
                }
                if let Err(flag) = sp(variant.tzic_flag()) {
                    return flag;
                }
                let r = o - TZIC_BASE;
                let n = ((r & 0xf) / 4) as usize;
                if n >= variant.tzic_regs() {
                    return None;
                }
                let mask = variant.tzic_masks()[n];
                match r & !0xf {
                    TZIC_IER1 => self.ier[n].store(value & mask, Ordering::Relaxed),
                    TZIC_FCR1 => {
                        self.sr[n].fetch_and(!(value & mask), Ordering::Relaxed);
                    }
                    // `SRx` is read-only.
                    _ => {}
                }
                None
            }
            o if o >= MPCBB_BASE => {
                let index = ((o - MPCBB_BASE) / MPCBB_STRIDE) as usize;
                let sram = variant.srams().get(index)?;
                let m = &self.mpcbb[index];
                let r = (o - MPCBB_BASE) % MPCBB_STRIDE;
                let words = m.sec.len() as u64;
                match r {
                    MPCBB_CR => {
                        if let Err(flag) = sp(sram.register_flag()) {
                            return flag;
                        }
                        let old = m.cr.load(Ordering::Relaxed);
                        if old & MPCBB_CR_GLOCK == 0 {
                            // `GLOCK` is set-only; the rest is plain.
                            let next = (value & MPCBB_CR_MASK) | (old & MPCBB_CR_GLOCK);
                            m.cr.store(next, Ordering::Relaxed);
                        }
                        None
                    }
                    MPCBB_CFGLOCKR1 | MPCBB_CFGLOCKR2 => {
                        let n = ((r - MPCBB_CFGLOCKR1) / 4) as usize;
                        if n == 1 && !m.has_cfglock2() {
                            return None;
                        }
                        if let Err(flag) = sp(sram.register_flag()) {
                            return flag;
                        }
                        m.cfglock[n].fetch_or(value & m.lock_mask(n), Ordering::Relaxed);
                        None
                    }
                    r if (MPCBB_SECCFGR0..MPCBB_SECCFGR0 + 4 * words).contains(&r) => {
                        if !self.tzen {
                            return None;
                        }
                        let x = ((r - MPCBB_SECCFGR0) / 4) as usize;
                        if !secure {
                            return Some(sram.register_flag());
                        }
                        if m.locked(x) {
                            return None;
                        }
                        let mut writable = u32::MAX;
                        if !privileged {
                            writable &= !m.privc[x].load(Ordering::Relaxed);
                        }
                        let old = m.sec[x].load(Ordering::Relaxed);
                        m.sec[x].store((old & !writable) | (value & writable), Ordering::Relaxed);
                        None
                    }
                    r if (MPCBB_PRIVCFGR0..MPCBB_PRIVCFGR0 + 4 * words).contains(&r) => {
                        let x = ((r - MPCBB_PRIVCFGR0) / 4) as usize;
                        if !privileged || m.locked(x) {
                            return None;
                        }
                        let old = m.privc[x].load(Ordering::Relaxed);
                        let mut writable = u32::MAX;
                        let mut raise = None;
                        if !secure {
                            let held = m.sec[x].load(Ordering::Relaxed);
                            writable &= !held;
                            if (old ^ value) & held != 0 {
                                raise = Some(sram.register_flag());
                            }
                        }
                        m.privc[x].store((old & !writable) | (value & writable), Ordering::Relaxed);
                        raise
                    }
                    _ => None,
                }
            }
            _ => None,
        }
    }
}

/// Whether a word in the watermark range is a register a U575/U585 has:
/// MPCWM1 A/B, MPCWM2 A/B, MPCWM3 A, MPCWM4 A, MPCWM5 A/B (Table 31; the
/// `GTZC_TZSC_TypeDef` reserves `0x68`, `0x6C`, `0x78` and `0x7C`).
const fn mpcwm_present(offset: u64) -> bool {
    !matches!(offset, 0x68 | 0x6c | 0x78 | 0x7c)
}

// ---------------------------------------------------------------------------
// The register block as a region
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if attrs.is_fetch() && !attrs.debug {
            return Err(BusError::Protected);
        }
        // A debug read is Secure and privileged and raises no flag: every
        // register read is otherwise free of side effects.
        let [w, x, y, z] = self.shared.read_register(offset & !3, attrs).to_le_bytes();
        (*a, *b, *c, *d) = (w, x, y, z);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `FCR` would clear a flag and to a lock would
            // set it until reset; refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        self.shared
            .write_register(offset & !3, u32::from_le_bytes([*a, *b, *c, *d]), attrs);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The gates
// ---------------------------------------------------------------------------

/// What a gate forwards to, once bound.
#[derive(Debug, Clone)]
enum Target {
    /// The SRAM's store, read and written directly.
    Ram(Arc<RamStore>),
    /// Anything else, alone at zero in a space of the gate's own, so the
    /// peripheral's own constraints and byte order apply.
    Space(Arc<AddressSpace>),
}

/// Which gate.
#[derive(Debug, Clone, Copy)]
enum GateKind {
    /// A TZSC port: the index into the variant's [`Variant::ports`].
    Port(usize),
    /// An MPCBB: the index into [`Variant::srams`].
    Sram(usize),
}

/// One firewall gate: a region that judges, then forwards.
struct Gate {
    shared: Arc<Shared>,
    kind: GateKind,
    /// `None` until bind. A leaf lock, released before forwarding.
    target: Mutex<Option<Target>>,
}

impl fmt::Debug for Gate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Gate")
            .field("kind", &self.kind)
            .finish_non_exhaustive()
    }
}

impl Gate {
    fn judge(&self, offset: u64, len: usize, attrs: MemAttrs) -> Verdict {
        match self.kind {
            GateKind::Port(i) => self
                .shared
                .judge_port(&self.shared.variant.ports()[i], attrs),
            GateKind::Sram(i) => self.shared.judge_sram(i, offset, len, attrs),
        }
    }

    /// The flag this gate raises.
    fn flag(&self) -> Flag {
        match self.kind {
            GateKind::Port(i) => {
                let p = &self.shared.variant.ports()[i];
                Flag {
                    reg: p.reg,
                    bit: p.bit,
                }
            }
            GateKind::Sram(i) => self.shared.variant.srams()[i].access_flag(),
        }
    }

    fn target(&self) -> Option<Target> {
        self.target.lock().clone()
    }

    /// Settle the verdict: `Ok(true)` to forward, `Ok(false)` to answer
    /// nothing, or the bus error.
    fn admit(
        &self,
        offset: u64,
        len: usize,
        attrs: MemAttrs,
    ) -> core::result::Result<bool, BusError> {
        match self.judge(offset, len, attrs) {
            Verdict::Pass => Ok(true),
            Verdict::Silent => Ok(false),
            Verdict::Illegal => {
                self.shared.flag(self.flag());
                Ok(false)
            }
            Verdict::Fault { flag } => {
                if flag {
                    self.shared.flag(self.flag());
                }
                Err(BusError::Protected)
            }
        }
    }
}

impl MemOps for Gate {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let target = self.target().ok_or(BusError::Unassigned)?;
        if !self.admit(offset, dst.len(), attrs)? {
            dst.fill(0);
            return Ok(());
        }
        match target {
            Target::Ram(store) => store.read_at(offset, dst),
            Target::Space(space) => space.read_bytes(offset, dst, attrs),
        }
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let target = self.target().ok_or(BusError::Unassigned)?;
        if !self.admit(offset, src.len(), attrs)? {
            return Ok(());
        }
        match target {
            Target::Ram(store) => store.write_at(offset, src),
            Target::Space(space) => space.write_bytes(offset, src, attrs),
        }
    }

    fn constraints(&self) -> AccessConstraints {
        match self.kind {
            // Memory behind a peripheral gate — the GFXMMU's virtual
            // buffers — is memory to its masters: an LTDC line in one read.
            GateKind::Port(i) if !self.shared.variant.ports()[i].region.is_empty() => {
                AccessConstraints::ANY
            }
            // A peripheral's own rules apply behind the gate.
            GateKind::Port(_) => AccessConstraints::IO,
            // Memory: any width, and the loader's bulk writes.
            GateKind::Sram(_) => AccessConstraints::ANY,
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// One STM32U5 GTZC instance.
#[derive(Debug)]
pub struct Gtzc {
    shared: Arc<Shared>,
    region: RegionRef,
    /// One per port, then one per SRAM, in the variant's order.
    gates: Vec<(Arc<Gate>, RegionRef)>,
    /// The object each gate forwards to, by gate, as the board named it.
    links: Vec<Option<String>>,
}

impl Gtzc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `variant` is missing or unknown, if a port or
    /// SRAM is named that this instance does not have, or if a property this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<Gtzc> {
        let mut r = props.reader();
        let name = r.require_enum("variant", Variant::NAMES)?;
        let variant = Variant::from_name(name)
            .ok_or_else(|| Error::Property(format!("st.gtzc: no variant `{name}`")))?;
        let tzen = r.or("tzen", false)?;
        let mut links = Vec::new();
        for p in variant.ports() {
            links.push(r.optional_link(p.name)?.map(|l| l.as_str().to_string()));
        }
        for s in variant.srams() {
            links.push(r.optional_link(s.name)?.map(|l| l.as_str().to_string()));
        }
        // A port the other instance has is a mistake worth naming.
        for other in ALL_LINKS {
            if props.contains(other) && !has_link(variant, other) {
                return Err(Error::Property(format!(
                    "st.gtzc: `{other}` is not behind {} (variant \"{}\")",
                    if variant != Variant::U5Gtzc2 {
                        "GTZC1"
                    } else {
                        "GTZC2"
                    },
                    variant.name()
                )));
            }
        }
        r.finish()?;
        let mut gtzc = Gtzc::with_config(variant, tzen);
        gtzc.links = links;
        Ok(gtzc)
    }

    /// Build one directly — the route a test takes. No gate is bound.
    #[must_use]
    pub fn with_config(variant: Variant, tzen: bool) -> Gtzc {
        let shared = Arc::new(Shared::new(variant, tzen));
        let region = Arc::new(Region::io(
            variant.name(),
            variant.register_bytes(),
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let mut gates = Vec::new();
        let kinds = (0..variant.ports().len())
            .map(GateKind::Port)
            .chain((0..variant.srams().len()).map(GateKind::Sram));
        for kind in kinds {
            let (name, len) = match kind {
                GateKind::Port(i) => (variant.ports()[i].name, variant.ports()[i].bytes),
                GateKind::Sram(i) => (variant.srams()[i].name, variant.srams()[i].bytes()),
            };
            let gate = Arc::new(Gate {
                shared: Arc::clone(&shared),
                kind,
                target: Mutex::with_rank(LockRank::LEAF, None),
            });
            let region: RegionRef = Arc::new(Region::io(
                format!("{}.{name}", variant.name()),
                len,
                Arc::clone(&gate) as Arc<dyn MemOps>,
            ));
            gates.push((gate, region));
        }
        let links = alloc::vec![None; gates.len()];
        Gtzc {
            shared,
            region,
            gates,
            links,
        }
    }

    /// Which instance this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// Whether the part has `TZEN = 1`.
    #[must_use]
    pub fn tzen(&self) -> bool {
        self.shared.tzen
    }

    /// The gate called `name` (a port or an SRAM), if this instance has one.
    fn gate_index(&self, name: &str) -> Option<usize> {
        let variant = self.shared.variant;
        variant
            .ports()
            .iter()
            .map(|p| p.name)
            .chain(variant.srams().iter().map(|s| s.name))
            .position(|n| n == name)
    }

    /// Put `region` behind the gate called `name`: what `bind` does with
    /// the board's link, public so a test or an embedder that builds a
    /// machine by hand can do the same.
    ///
    /// # Errors
    ///
    /// If this instance has no gate `name`, or if an SRAM gate is given
    /// something that is not RAM of at least the MPCBB's size.
    pub fn attach(&self, name: &str, region: &RegionRef) -> Result<()> {
        let index = self
            .gate_index(name)
            .ok_or_else(|| Error::Property(format!("st.gtzc: no gate `{name}`")))?;
        let gate = &self.gates[index].0;
        let target = match gate.kind {
            GateKind::Sram(i) => {
                let sram = &self.shared.variant.srams()[i];
                let RegionKind::Ram(store) = region.kind() else {
                    return Err(Error::Property(format!(
                        "st.gtzc: `{name}` must name a `ram` object, and `{}` is not RAM",
                        region.name()
                    )));
                };
                if region.len() < sram.bytes() {
                    return Err(Error::Property(format!(
                        "st.gtzc: `{name}` is {:#x} bytes; its MPCBB guards {:#x}",
                        region.len(),
                        sram.bytes()
                    )));
                }
                Target::Ram(Arc::clone(store))
            }
            GateKind::Port(_) => {
                let space = AddressSpace::new(format!("{CLASS_NAME}.{name}"), 32);
                space.topology().map(Arc::clone(region), 0)?;
                Target::Space(Arc::new(space))
            }
        };
        *gate.target.lock() = Some(target);
        Ok(())
    }
}

impl Gtzc {
    /// Make the securable master behind port `name` take its security and
    /// privilege from this TZSC: what `bind` does when the linked object
    /// publishes a [`MasterAttrs`], public for a test or an embedder that
    /// builds a machine by hand. The cell is written at once.
    ///
    /// # Errors
    ///
    /// If this instance has no securable peripheral `name`.
    pub fn attach_master(&self, name: &str, attrs: Arc<MasterAttrs>) -> Result<()> {
        let port = *self
            .shared
            .variant
            .ports()
            .iter()
            .find(|p| p.name == name)
            .ok_or_else(|| Error::Property(format!("st.gtzc: no securable peripheral `{name}`")))?;
        self.shared.masters.lock().push((port, attrs));
        self.shared.publish_masters();
        Ok(())
    }
}

/// Every link property `st.gtzc` knows, across both instances.
const ALL_LINKS: &[&str] = &[
    "tim2",
    "tim3",
    "tim4",
    "tim5",
    "tim6",
    "tim7",
    "wwdg",
    "iwdg",
    "spi2",
    "usart2",
    "usart3",
    "uart4",
    "uart5",
    "i2c1",
    "i2c2",
    "crs",
    "i2c4",
    "lptim2",
    "fdcan1",
    "ucpd1",
    "tim1",
    "spi1",
    "tim8",
    "usart1",
    "tim15",
    "tim16",
    "tim17",
    "sai1",
    "sai2",
    "mdf1",
    "cordic",
    "fmac",
    "crc",
    "tsc",
    "dma2d",
    "icache",
    "dcache1",
    "adc12",
    "dcmi",
    "otg",
    "aes",
    "hash",
    "rng",
    "pka",
    "saes",
    "octospim",
    "sdmmc1",
    "sdmmc2",
    "fmc",
    "octospi1",
    "octospi2",
    "ramcfg",
    "spi3",
    "lpuart1",
    "i2c3",
    "lptim1",
    "lptim3",
    "lptim4",
    "opamp",
    "comp",
    "adc4",
    "vrefbuf",
    "dac1",
    "adf1",
    "sram1",
    "sram2",
    "sram3",
    "sram4",
    "usart6",
    "i2c5",
    "i2c6",
    "ltdc",
    "dsi",
    "gfxtim",
    "gpu2d",
    "gfxmmu-vb",
    "gfxmmu",
    "hspi1",
    "dcache2",
    "jpeg",
    "sram5",
    "sram6",
];

fn has_link(variant: Variant, name: &str) -> bool {
    variant.ports().iter().any(|p| p.name == name) || variant.srams().iter().any(|s| s.name == name)
}

impl Device for Gtzc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_registers();
        self.shared.publish_masters();
        self.shared.drive_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = &self.shared;
        w.write_u32(s.tzsc_cr.load(Ordering::Relaxed))?;
        for word in s
            .sec
            .iter()
            .chain(&s.privc)
            .chain(&s.mpcwm)
            .chain(&s.ier)
            .chain(&s.sr)
        {
            w.write_u32(word.load(Ordering::Relaxed))?;
        }
        for m in &s.mpcbb {
            w.write_u32(m.cr.load(Ordering::Relaxed))?;
            w.write_u32(m.cfglock[0].load(Ordering::Relaxed))?;
            if m.has_cfglock2() {
                w.write_u32(m.cfglock[1].load(Ordering::Relaxed))?;
            }
            for word in m.sec.iter().chain(m.privc.iter()) {
                w.write_u32(word.load(Ordering::Relaxed))?;
            }
        }
        // The gates' targets and the `irq` wire are wiring, not chip state.
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = &self.shared;
        // Read everything before touching anything, so a short chunk leaves
        // the device as it was.
        let mut words = Vec::new();
        let count = 1
            + s.sec.len()
            + s.privc.len()
            + s.mpcwm.len()
            + s.ier.len()
            + s.sr.len()
            + s.mpcbb
                .iter()
                .map(|m| 2 + usize::from(m.has_cfglock2()) + m.sec.len() + m.privc.len())
                .sum::<usize>();
        for _ in 0..count {
            words.push(r.read_u32()?);
        }
        {
            let _w = s.write.lock();
            let mut it = words.into_iter();
            let mut next = || it.next().unwrap_or(0);
            s.tzsc_cr.store(next(), Ordering::Relaxed);
            for word in s
                .sec
                .iter()
                .chain(&s.privc)
                .chain(&s.mpcwm)
                .chain(&s.ier)
                .chain(&s.sr)
            {
                word.store(next(), Ordering::Relaxed);
            }
            for m in &s.mpcbb {
                m.cr.store(next(), Ordering::Relaxed);
                m.cfglock[0].store(next(), Ordering::Relaxed);
                if m.has_cfglock2() {
                    m.cfglock[1].store(next(), Ordering::Relaxed);
                }
                for word in m.sec.iter().chain(m.privc.iter()) {
                    word.store(next(), Ordering::Relaxed);
                }
            }
        }
        s.publish_masters();
        s.drive_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        if matches!(name, "" | "regs") {
            return Some(Arc::clone(&self.region));
        }
        self.gate_index(name).map(|i| Arc::clone(&self.gates[i].1))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("st.gtzc drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.drive_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.shared.drive_irq();
        }
    }
}

impl Instance for Gtzc {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let variant = self.shared.variant;
        let names = variant
            .ports()
            .iter()
            .map(|p| p.name)
            .chain(variant.srams().iter().map(|s| s.name));
        for (name, link) in names.zip(&self.links) {
            let Some(link) = link else {
                continue;
            };
            let within = variant
                .ports()
                .iter()
                .find(|p| p.name == name)
                .map_or("", |p| p.region);
            let region = ctx.region(link, within)?;
            self.attach(name, &region).map_err(|e| Error::Config {
                at: ctx.path().to_string(),
                message: e.to_string(),
            })?;
            // A securable master takes its bus attributes from the TZSC too.
            // A peripheral that masters nothing publishes no such cell.
            if variant.ports().iter().any(|p| p.name == name)
                && let Ok(attrs) = ctx.export_as::<MasterAttrs>(link, TZSC_MASTER)
            {
                self.attach_master(name, attrs).map_err(|e| Error::Config {
                    at: ctx.path().to_string(),
                    message: e.to_string(),
                })?;
            }
        }
        Ok(())
    }
}

/// A link property's [`PropertySpec`].
macro_rules! links {
    ($($name:literal),* $(,)?) => {
        [
            PropertySpec {
                name: "variant",
                kind: ValueKind::Str,
                required: true,
                summary: "which instance: \"u5-gtzc1\" (TZSC, TZIC, MPCBB1-3), \"u5-gtzc2\" \
                          (TZSC, TZIC, MPCBB4) or \"u5g9-gtzc1\" (a U5F9/U5G9's GTZC1: \
                          MPCBB1-3, 5 and 6)",
            },
            PropertySpec {
                name: "tzen",
                kind: ValueKind::Bool,
                required: false,
                summary: "the TZEN option bit: Secure-only registers, the TZIC and Secure \
                          MPCBB blocks exist (default false)",
            },
            $(
                PropertySpec {
                    name: $name,
                    kind: ValueKind::Link,
                    required: false,
                    summary: "the object behind the gate region of this name",
                },
            )*
        ]
    };
}

static PROPERTIES: [PropertySpec; 84] = links!(
    "tim2",
    "tim3",
    "tim4",
    "tim5",
    "tim6",
    "tim7",
    "wwdg",
    "iwdg",
    "spi2",
    "usart2",
    "usart3",
    "uart4",
    "uart5",
    "i2c1",
    "i2c2",
    "crs",
    "i2c4",
    "lptim2",
    "fdcan1",
    "ucpd1",
    "tim1",
    "spi1",
    "tim8",
    "usart1",
    "tim15",
    "tim16",
    "tim17",
    "sai1",
    "sai2",
    "mdf1",
    "cordic",
    "fmac",
    "crc",
    "tsc",
    "dma2d",
    "icache",
    "dcache1",
    "adc12",
    "dcmi",
    "otg",
    "aes",
    "hash",
    "rng",
    "pka",
    "saes",
    "octospim",
    "sdmmc1",
    "sdmmc2",
    "fmc",
    "octospi1",
    "octospi2",
    "ramcfg",
    "spi3",
    "lpuart1",
    "i2c3",
    "lptim1",
    "lptim3",
    "lptim4",
    "opamp",
    "comp",
    "adc4",
    "vrefbuf",
    "dac1",
    "adf1",
    "sram1",
    "sram2",
    "sram3",
    "sram4",
    "usart6",
    "i2c5",
    "i2c6",
    "ltdc",
    "dsi",
    "gfxtim",
    "gpu2d",
    "gfxmmu-vb",
    "gfxmmu",
    "hspi1",
    "dcache2",
    "jpeg",
    "sram5",
    "sram6",
);

/// The `st.gtzc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 global TrustZone controller: TZSC, TZIC and MPCBB registers, and the \
              firewall gates that make securable peripherals and SRAM blocks refuse the \
              wrong security state or privilege level",
    properties: &PROPERTIES,
    construct: |props| Ok(Box::new(Gtzc::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gtzc::new(props)?)))
}

/// What the validator should know about `st.gtzc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .prop(PropSchema::new("tzen", ValueKind::Bool))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out);
    for &name in ALL_LINKS {
        schema = schema
            .prop(PropSchema::new(name, ValueKind::Link))
            .region(name);
    }
    schema
}
