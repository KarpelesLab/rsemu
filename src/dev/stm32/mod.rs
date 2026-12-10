//! STMicroelectronics STM32 peripherals.
//!
//! The chips an STM32F4-class microcontroller is built from, as separate
//! device classes a `.machine` file places at the addresses its reference
//! manual gives them. Nothing here knows what board it is on: every address is
//! a `map` statement and every per-instance difference — a GPIO port's reset
//! values, a USART's register layout — is a construction property.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`gate`] | — | the peripheral clock gate: the `enable` and `reset` pins RCC's `xxENR`/`xxRSTR` bits drive, and what a gated block does |
//! | [`master`] | — | the security and privilege a TrustZone-unaware bus master's accesses carry, which the U5's TZSC decides |
//! | [`secrets`] | — | the U5's device secrets between TAMP and SAES: the boot hardware key's bus, the block and the erasure a tamper causes |
//! | [`devinfo`] | `st.devinfo` | the factory signature: flash size, the 96-bit unique ID and the package code, at the family's own offsets |
//! | [`gpio`] | `st.gpio` | one general-purpose I/O port: `MODER`…`AFR`, the atomic `BSRR`, and the pin mux |
//! | [`usart`] | `st.usart` | a USART/UART on the character-device seam, in both the F4 and the F7/H7 register layouts |
//! | [`sdmmc`] | `stm32.sdmmc` | the H7 family's SDMMC host controller, its FIFO and its internal DMA |
//! | [`sdio`] | `stm32.sdio` | the F2/F4/F7 SDIO and the L1/L4 SDMMC1: the older block, its thirty-two-word FIFO and an **external** DMA request |
//! | [`dcmi`] | `st.dcmi` | the camera interface of the F2/F4/F7/H7: hardware or embedded sync, 8–14-bit packing, crop, JPEG, its FIFO and a DMA request, fed by a `camera.sensor` |
//! | [`spi`] | `stm32.spi` | an SPI master and slave in either generation by `variant`: RM0090 §28's F4 block, or RM0351 §42's with its FIFO and programmable `DS` |
//! | [`spi_h7`] | `stm32.spi-h7` | the STM32H7's SPI (RM0433 §50), a different IP: `CFG1`/`CFG2`, byte FIFOs with packed `TXDR`/`RXDR`, `TSIZE`/`EOT`, 4-to-32-bit frames; and by `variant = "u5"` the U5's (RM0456 §68) |
//! | [`gpdma`] | `st.gpdma` | the U5's GPDMA1: sixteen channels, linked lists, packing, 2D addressing on 12–15, and a TrustZone state per channel (RM0456 §17) |
//! | [`dma`] | `st.dma` | a DMA controller in either family layout: eight streams (RM0090 §10) or seven channels (RM0351 §11) |
//! | [`dsi`] | `st.dsi` | the F469's DSI Host and wrapper: generic/DCS packets to a panel, video and adapted command mode from the LTDC, TE, the regulator and PLL (RM0386); the U5's by `variant = "u5"` (RM0456 §44) |
//! | [`ltdc`] | `st.ltdc` | the LCD-TFT display controller of the F429/F7/H7: two blended layers of guest memory scanned out on the pixel clock, shadow registers, line and reload interrupts (RM0433 §32) |
//! | [`dma2d`] | `st.dma2d` | the Chrom-ART accelerator of the F42x/F7/U5/H7: fills, copies, pixel-format conversion (the H7's YCbCr foreground too) and blending as a bus master, both CLUTs (RM0090 §11) |
//! | [`mdma`] | `st.mdma` | the H7's master DMA: sixteen channels of buffer, block, repeated-block and linked-list transfers on peripheral or software requests (RM0399 §14) |
//! | [`jpeg`] | `st.jpeg` | the H7's hardware JPEG codec: T.81 baseline decoding into MCUs, header parsing, its FIFOs and MDMA requests (RM0399 §36); the U5F9/U5G9's is the same block (RM0456 §46) |
//! | [`gfxmmu`] | `st.gfxmmu` | the U5's Chrom-GRC graphic MMU: four virtual frame buffers mapped onto physical memory line by line through its look-up table (RM0456 §21) |
//! | [`gpu2d`] | `st.gpu2d` | the U5's Neo-Chrom GPU2D register block: storage, interrupt pins and clock gate, no command execution (RM0456 §45 documents no register) |
//! | [`dmamux`] | `st.dmamux` | the DMA request multiplexer of the L4+/G4/WB (RM0432 §14): `CxCR` routing, synchronization and the four request generators |
//! | [`octospi`] | `st.octospi` | the L4+/H7A3/L5/U5 OCTOSPI, indirect and memory-mapped |
//! | [`quadspi`] | `stm32.quadspi` | the H7's QUADSPI (RM0433 §23): its 32-byte FIFO, indirect and status-polling modes, and the memory-mapped window |
//! | [`octospim`] | `st.octospim` | the L4+ OCTOSPI I/O manager: which controller drives which port's pins |
//! | [`tim`] | `st.tim` | a TIM timer in its basic, general-purpose or advanced form |
//! | [`lptim`] | `st.lptim` | the U5 low-power timer: the sixteen-bit counter on its kernel clock, compare, auto-reload, repetition and the write-completion flags (RM0456 §56) |
//! | [`exti`] | `st.exti` | the external interrupt/event controller: what turns a pin edge into an NVIC request |
//! | [`syscfg`] | `st.syscfg` | `MEMRMP`'s boot alias and `EXTICR`, the pin multiplexer that decides which port drives each EXTI line |
//! | [`gtzc`] | `st.gtzc` | the U5 global TrustZone controller: TZSC, TZIC and MPCBB registers, and the firewall gates in front of the securable peripherals and SRAMs (RM0456 §5) |
//! | [`firewall`] | `st.firewall` | the L0/L4 Firewall: three fenced segments, one call gate, and a reset for anything else |
//! | [`flash`] | `st.flash` | the embedded flash interface: wait states, the unlock keys, and a programmable array |
//! | [`sysboot`] | `st.sysboot` | the system-memory bootloader on I2C (AN4221) as a behavioural model: the boot decision, system memory, Get/Read/Go/Write/Erase |
//! | [`flash_f0`] | `st.flash-f0` | the STM32F0's flash interface (RM0091 §3): the F1-style half-word programming, `AR` page erase and mass erase on 1 KiB pages |
//! | [`flash_h7`] | `st.flash-h7` | the STM32H7's flash interface: two banks of 128 KiB sectors, a 256-bit write buffer per bank, and the ECC a flash word programmed twice loses |
//! | [`fmc`] | `st.fmc` | the flexible memory controller: the NOR/PSRAM bank registers and the bank-1 window, forwarded to an external parallel bus that is an address space of its own |
//! | [`crc`] | `st.crc` | the CRC calculation unit, fixed on an F4 and programmable from the F0/F3/F7/L4 on |
//! | [`usbfs`] | `st.usbfs` | the USB full-speed **device** peripheral (the STM32F0x2 and STM32WB `USB` block), on the USB bus |
//! | [`hash`] | `st.hash` | the hash processor: SHA-1/MD5 (plus SHA-224/256 on `v2`), HMAC, and the `CSR` context swap |
//! | [`saes`] | `st.saes` | the U5's secure AES coprocessor: ECB/CBC, the DHUK, BHK and test keys, key protection, wrapped keys (RM0456 §50) |
//! | [`aes`] | `st.aes` | the L4/L4+ AES accelerator: ECB/CBC/CTR/GCM/GMAC/CCM with 128/256-bit keys, key derivation, NPBLB and DMA (RM0432 §36) |
//! | [`cryp`] | `st.cryp` | the CRYP processor: AES ECB/CBC/CTR/GCM/GMAC/CCM with key preparation, DES/TDES ECB/CBC, FIFOs, DMA and the GCM/CCM context swap (RM0433 §35) |
//! | [`iwdg`] | `st.iwdg` | the independent watchdog: a down-counter on the LSI that resets the board |
//! | [`wwdg`] | `st.wwdg` | the window watchdog, which also resets the board when a kick comes *early* |
//! | [`dbgmcu`] | `st.dbgmcu` | the debug unit: `IDCODE` and the freeze bits that stop a peripheral while a debugger has the core halted |
//! | [`rcc`] | `st.rcc` | the reset and clock controller: ready bits, the PLL and prescaler tree, the peripheral gates, the backup domain |
//! | [`rcc_f0`] | `st.rcc-f0` | the STM32F0's reset and clock controller (RM0091 §6): its own register file, HSI48, the PLL and prescalers re-rating the board's clock nodes, the gate banks |
//! | [`icache`] | `st.icache` | the U5 ICACHE and DCACHE control blocks: invalidation and clean commands with their busy and end flags, no actual caching |
//! | [`ramcfg`] | `st.ramcfg` | the U5 SRAM configuration controller: per-SRAM register sets, the ECC and erase keys, and the erase (RM0456 §6) |
//! | [`pwr`] | `st.pwr` | the power controller: `DBP`, voltage scaling and the F42x over-drive |
//! | [`rng`] | `st.rng` | the random number generator: `CR`/`SR`/`DR`, both error paths, and a stream the machine seeds |
//! | [`adc`] | `st.adc` | the STM32L4 ADC block or, by `variant = "h7"`, the H7's sixteen-bit one: ADC1–3 and their common registers, converting the levels a board puts on each channel |
//! | [`hsem`] | `st.hsem` | the STM32WB hardware semaphore: thirty-two locks CPU1 and CPU2 share, clear-by-key, and a free interrupt per core |
//! | [`tsc`] | `st.tsc` | the L4/L4+/WB touch sensing controller: the charge-transfer acquisition, its group counters, `EOAF`/`MCEF` and the interrupt, counting host electrodes a board can lay keys over |
//! | [`crs`] | `st.crs` | the clock recovery system: the HSI48 trim and sync configuration registers, a software sync that is always in step, and its interrupt |
//! | [`wb_cpu2`] | `st.wb-cpu2` | the STM32WB's CPU2 as its firmware behaves: the SRAM2 mailbox, the system channel, and a BLE stack that answers every HCI/ACI command with no radio behind it |
//! | [`ipcc`] | `st.ipcc` | the STM32WB inter-processor mailbox doorbells: six channels each way between CPU1 and CPU2, and their four interrupts |
//! | [`rtc`] | `st.rtc` | the real-time clock: a BCD calendar, both alarms, the wakeup timer and the thirty-two backup registers |
//! | [`tamp`] | `st.tamp` | the U5's tamper and backup registers: backup words with TrustZone zones, tamper inputs, the monotonic counter, the boot hardware key (RM0456 §64) |
//!
//! # Which part
//!
//! [`machines/stm32f407.machine`] models an **STM32F407VG**, and the register
//! models here are written from that part's reference manual, ST
//! **RM0090**. Where a later family genuinely differs rather than merely
//! adding, the difference is a property rather than a second class — see
//! [`usart`], where it is the whole register map.
//!
//! Where a peripheral is a *different* peripheral between families rather than
//! a variant of one, it says so at the top of its own file and names the manual
//! it was written from: [`sdmmc`] is the H7's, RM0433, and is not the F4's
//! SDIO. A model that quietly averaged two families would be a model of no
//! real part. [`sdio`] *is* that F4 block, from RM0090 §31 — two classes rather
//! than one with a `variant`, because `WAITRESP = 10b` means "no response" in
//! one and "short response, CRC not checked" in the other, and no property
//! reconciles that. The pair is the worked example of where the line falls.
//!
//! That applies with force to [`octospi`]: **RM0433's STM32H7 has a QUADSPI,
//! not an OCTOSPI.** The OCTOSPI manuals are RM0432 (L4+), RM0455 and RM0468
//! (H7A3/H7B3, H723), RM0438 (L5) and RM0456 (U5). Reaching for RM0433 because
//! it says "H7" is the first mistake this peripheral invites. The H7's block
//! is [`quadspi`], a class of its own.
//!
//! `no_std + alloc`, no `unsafe`, no dependencies.
//!
//! [`machines/stm32f407.machine`]: https://github.com/rsemu/rsemu/blob/master/machines/stm32f407.machine

pub mod gate;
pub mod master;
pub mod secrets;

#[cfg(feature = "dev-stm32")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32")))]
pub mod devinfo;

#[cfg(feature = "dev-stm32")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32")))]
pub mod gpio;

#[cfg(feature = "dev-stm32")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32")))]
pub mod usart;

#[cfg(feature = "dev-stm32-sdmmc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-sdmmc")))]
pub mod sdmmc;

#[cfg(feature = "dev-stm32-sdio")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-sdio")))]
pub mod sdio;

#[cfg(feature = "dev-stm32-dcmi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dcmi")))]
pub mod dcmi;

#[cfg(feature = "dev-stm32-dma")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dma")))]
pub mod dma;

#[cfg(feature = "dev-stm32-dma2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dma2d")))]
pub mod dma2d;

#[cfg(feature = "dev-stm32-dma2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dma2d")))]
pub mod jpeg;

#[cfg(feature = "dev-stm32-dma2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dma2d")))]
pub mod gfxmmu;

#[cfg(feature = "dev-stm32-dma2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dma2d")))]
pub mod gpu2d;

#[cfg(feature = "dev-stm32-dma")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dma")))]
pub mod mdma;

#[cfg(feature = "dev-stm32-ltdc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-ltdc")))]
pub mod ltdc;

#[cfg(feature = "dev-stm32-dsi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dsi")))]
pub mod dsi;

#[cfg(feature = "dev-stm32-dmamux")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dmamux")))]
pub mod dmamux;

#[cfg(feature = "dev-stm32-i2c")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-i2c")))]
pub mod i2c;

#[cfg(feature = "dev-stm32-i2c-v2")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-i2c-v2")))]
pub mod i2c_v2;

#[cfg(feature = "dev-stm32-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-spi")))]
pub mod spi;

#[cfg(feature = "dev-stm32-spi-h7")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-spi-h7")))]
pub mod spi_h7;

#[cfg(feature = "dev-stm32-octospi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-octospi")))]
pub mod octospi;

#[cfg(feature = "dev-stm32-octospi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-octospi")))]
pub mod octospim;

#[cfg(feature = "dev-stm32-quadspi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-quadspi")))]
pub mod quadspi;

#[cfg(feature = "dev-stm32-exti")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-exti")))]
pub mod exti;
#[cfg(feature = "dev-stm32-tim")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-tim")))]
pub mod lptim;
#[cfg(feature = "dev-stm32-tim")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-tim")))]
pub mod tim;

#[cfg(feature = "dev-stm32-exti")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-exti")))]
pub mod syscfg;

#[cfg(feature = "dev-stm32-firewall")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-firewall")))]
pub mod firewall;

#[cfg(feature = "dev-stm32-crc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-crc")))]
pub mod crc;

#[cfg(feature = "dev-stm32-fmc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-fmc")))]
pub mod fmc;

#[cfg(feature = "dev-stm32-gtzc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-gtzc")))]
pub mod gtzc;

#[cfg(feature = "dev-stm32-gpdma")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-gpdma")))]
pub mod gpdma;

#[cfg(feature = "dev-stm32-usbfs")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-usbfs")))]
pub mod usbfs;

#[cfg(feature = "dev-stm32-hash")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-hash")))]
pub mod hash;

#[cfg(feature = "dev-stm32-cryp")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-cryp")))]
pub mod cryp;

#[cfg(feature = "dev-stm32-saes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-saes")))]
pub mod saes;

#[cfg(feature = "dev-stm32-aes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-aes")))]
pub mod aes;

#[cfg(feature = "dev-stm32-pka")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-pka")))]
pub mod pka;

#[cfg(feature = "dev-stm32-flash")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-flash")))]
pub mod flash;

#[cfg(feature = "dev-stm32-flash-h7")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-flash-h7")))]
pub mod flash_h7;

#[cfg(feature = "dev-stm32-flash-f0")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-flash-f0")))]
pub mod flash_f0;

#[cfg(feature = "dev-stm32-sysboot")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-sysboot")))]
pub mod sysboot;

#[cfg(feature = "dev-stm32-wdg")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-wdg")))]
pub mod iwdg;

#[cfg(feature = "dev-stm32-dbgmcu")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-dbgmcu")))]
pub mod dbgmcu;

#[cfg(feature = "dev-stm32-rcc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-rcc")))]
pub mod rcc;

#[cfg(feature = "dev-stm32-rcc-f0")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-rcc-f0")))]
pub mod rcc_f0;
#[cfg(feature = "dev-stm32-wdg")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-wdg")))]
pub mod wwdg;

#[cfg(feature = "dev-stm32-pwr")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-pwr")))]
pub mod pwr;

#[cfg(feature = "dev-stm32-icache")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-icache")))]
pub mod icache;
#[cfg(feature = "dev-stm32-icache")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-icache")))]
pub mod ramcfg;

#[cfg(feature = "dev-stm32-rng")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-rng")))]
pub mod rng;

#[cfg(feature = "dev-stm32-rtc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-rtc")))]
pub mod rtc;

#[cfg(feature = "dev-stm32-tamp")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-tamp")))]
pub mod tamp;

#[cfg(feature = "dev-stm32-ipcc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-ipcc")))]
pub mod ipcc;

#[cfg(feature = "dev-stm32-hsem")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-hsem")))]
pub mod hsem;

#[cfg(feature = "dev-stm32-crs")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-crs")))]
pub mod crs;

#[cfg(feature = "dev-stm32-adc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-adc")))]
pub mod adc;

#[cfg(feature = "dev-stm32-tsc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-tsc")))]
pub mod tsc;

#[cfg(feature = "dev-stm32-wb-cpu2")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-wb-cpu2")))]
pub mod wb_cpu2;

#[cfg(feature = "machine-spi-flash")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-flash")))]
pub mod demo;

#[cfg(feature = "dev-stm32-flash")]
pub use flash::Flash;
#[cfg(feature = "dev-stm32-octospi")]
pub use octospi::Octospi;
#[cfg(feature = "dev-stm32-octospi")]
pub use octospim::Octospim;
#[cfg(feature = "dev-stm32-pwr")]
pub use pwr::Pwr;
#[cfg(feature = "dev-stm32-quadspi")]
pub use quadspi::Quadspi;
#[cfg(feature = "dev-stm32-rcc")]
pub use rcc::{ClockOutput, Clocks, Rcc};
#[cfg(feature = "dev-stm32-rtc")]
pub use rtc::Rtc;
#[cfg(feature = "dev-stm32-spi")]
pub use spi::Stm32Spi;
#[cfg(feature = "dev-stm32-spi-h7")]
pub use spi_h7::Stm32SpiH7;
#[cfg(feature = "dev-stm32-tim")]
pub use tim::Tim;

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

pub mod machines;

/// Register the STM32 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-stm32`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none of them still
// compiles this module.
#[allow(unused_variables)]
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-stm32", |c| {
        #[cfg(any(
            feature = "dev-stm32",
            feature = "dev-stm32-dma",
            feature = "dev-stm32-dma2d",
            feature = "dev-stm32-ltdc",
            feature = "dev-stm32-dmamux",
            feature = "dev-stm32-sdmmc",
            feature = "dev-stm32-sdio",
            feature = "dev-stm32-spi",
            feature = "dev-stm32-octospi",
            feature = "dev-stm32-i2c",
            feature = "dev-stm32-tim",
            feature = "dev-stm32-i2c-v2",
            feature = "dev-stm32-exti",
            feature = "dev-stm32-firewall",
            feature = "dev-stm32-gtzc",
            feature = "dev-stm32-gpdma",
            feature = "dev-stm32-wdg",
            feature = "dev-stm32-dbgmcu",
            feature = "dev-stm32-crc",
            feature = "dev-stm32-fmc",
            feature = "dev-stm32-hash",
            feature = "dev-stm32-flash",
            feature = "dev-stm32-rcc",
            feature = "dev-stm32-pwr",
            feature = "dev-stm32-icache",
            feature = "dev-stm32-rtc",
            feature = "dev-stm32-rng",
            feature = "dev-stm32-ipcc",
            feature = "dev-stm32-hsem",
            feature = "dev-stm32-crs",
            feature = "dev-stm32-adc",
            feature = "dev-stm32-tsc",
            feature = "dev-stm32-wb-cpu2",
            feature = "machine-spi-flash"
        ))]
        c.add_classes(register_classes, bind, schemas())?;
        #[cfg(feature = "dev-stm32-octospi")]
        octospi::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32")]
        usart::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-flash")]
        flash::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-sdio")]
        sdio::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-sdmmc")]
        sdmmc::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-i2c")]
        i2c::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-sysboot")]
        sysboot::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-rcc")]
        rcc::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-pwr")]
        pwr::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-flash-h7")]
        flash_h7::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-stm32-ltdc")]
        c.add_display_hook(ltdc::DISPLAY_HOOK);
        #[cfg(feature = "dev-stm32-tsc")]
        c.add_input_hook(tsc::keys::HOOK);
        machines::register(c)?;
        Ok(())
    })
}

/// Add every class in this module to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
    #[cfg(feature = "dev-stm32")]
    devinfo::register(registry)?;
    #[cfg(feature = "dev-stm32")]
    gpio::register(registry)?;
    #[cfg(feature = "dev-stm32")]
    usart::register(registry)?;
    #[cfg(feature = "dev-stm32-dma")]
    dma::register(registry)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    dma2d::register(registry)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    jpeg::register(registry)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    gfxmmu::register(registry)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    gpu2d::register(registry)?;
    #[cfg(feature = "dev-stm32-dma")]
    mdma::register(registry)?;
    #[cfg(feature = "dev-stm32-ltdc")]
    ltdc::register(registry)?;
    #[cfg(feature = "dev-stm32-dsi")]
    dsi::register(registry)?;
    #[cfg(feature = "dev-stm32-dmamux")]
    dmamux::register(registry)?;
    #[cfg(feature = "dev-stm32-sdmmc")]
    sdmmc::register(registry)?;
    #[cfg(feature = "dev-stm32-sdio")]
    sdio::register(registry)?;
    #[cfg(feature = "dev-stm32-dcmi")]
    dcmi::register(registry)?;
    #[cfg(feature = "dev-stm32-i2c")]
    i2c::register(registry)?;
    #[cfg(feature = "dev-stm32-i2c-v2")]
    i2c_v2::register(registry)?;
    #[cfg(feature = "dev-stm32-spi")]
    spi::register(registry)?;
    #[cfg(feature = "dev-stm32-spi-h7")]
    spi_h7::register(registry)?;
    #[cfg(feature = "dev-stm32-octospi")]
    octospi::register(registry)?;
    #[cfg(feature = "dev-stm32-octospi")]
    octospim::register(registry)?;
    #[cfg(feature = "dev-stm32-quadspi")]
    quadspi::register(registry)?;
    #[cfg(feature = "dev-stm32-tim")]
    tim::register(registry)?;
    #[cfg(feature = "dev-stm32-tim")]
    lptim::register(registry)?;
    #[cfg(feature = "dev-stm32-exti")]
    exti::register(registry)?;
    #[cfg(feature = "dev-stm32-exti")]
    syscfg::register(registry)?;
    #[cfg(feature = "dev-stm32-firewall")]
    firewall::register(registry)?;
    #[cfg(feature = "dev-stm32-gtzc")]
    gtzc::register(registry)?;
    #[cfg(feature = "dev-stm32-gpdma")]
    gpdma::register(registry)?;
    #[cfg(feature = "dev-stm32-crc")]
    crc::register(registry)?;
    #[cfg(feature = "dev-stm32-fmc")]
    fmc::register(registry)?;
    #[cfg(feature = "dev-stm32-usbfs")]
    usbfs::register(registry)?;
    #[cfg(feature = "dev-stm32-hash")]
    hash::register(registry)?;
    #[cfg(feature = "dev-stm32-cryp")]
    cryp::register(registry)?;
    #[cfg(feature = "dev-stm32-saes")]
    saes::register(registry)?;
    #[cfg(feature = "dev-stm32-aes")]
    aes::register(registry)?;
    #[cfg(feature = "dev-stm32-pka")]
    pka::register(registry)?;
    #[cfg(feature = "dev-stm32-flash")]
    flash::register(registry)?;
    #[cfg(feature = "dev-stm32-flash-h7")]
    flash_h7::register(registry)?;
    #[cfg(feature = "dev-stm32-flash-f0")]
    flash_f0::register(registry)?;
    #[cfg(feature = "dev-stm32-sysboot")]
    sysboot::register(registry)?;
    #[cfg(feature = "dev-stm32-wdg")]
    iwdg::register(registry)?;
    #[cfg(feature = "dev-stm32-wdg")]
    wwdg::register(registry)?;
    #[cfg(feature = "dev-stm32-dbgmcu")]
    dbgmcu::register(registry)?;
    #[cfg(feature = "dev-stm32-rcc")]
    rcc::register(registry)?;
    #[cfg(feature = "dev-stm32-rcc-f0")]
    rcc_f0::register(registry)?;
    #[cfg(feature = "dev-stm32-pwr")]
    pwr::register(registry)?;
    #[cfg(feature = "dev-stm32-icache")]
    icache::register(registry)?;
    #[cfg(feature = "dev-stm32-icache")]
    ramcfg::register(registry)?;
    #[cfg(feature = "dev-stm32-rng")]
    rng::register(registry)?;
    #[cfg(feature = "dev-stm32-rtc")]
    rtc::register(registry)?;
    #[cfg(feature = "dev-stm32-tamp")]
    tamp::register(registry)?;
    #[cfg(feature = "dev-stm32-ipcc")]
    ipcc::register(registry)?;
    #[cfg(feature = "dev-stm32-hsem")]
    hsem::register(registry)?;
    #[cfg(feature = "dev-stm32-crs")]
    crs::register(registry)?;
    #[cfg(feature = "dev-stm32-adc")]
    adc::register(registry)?;
    #[cfg(feature = "dev-stm32-tsc")]
    tsc::register(registry)?;
    #[cfg(feature = "dev-stm32-wb-cpu2")]
    wb_cpu2::register(registry)?;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    #[cfg(feature = "dev-stm32")]
    devinfo::bind(bindings)?;
    #[cfg(feature = "dev-stm32")]
    gpio::bind(bindings)?;
    #[cfg(feature = "dev-stm32")]
    usart::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dma")]
    dma::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    dma2d::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    jpeg::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    gfxmmu::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dma2d")]
    gpu2d::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dma")]
    mdma::bind(bindings)?;
    #[cfg(feature = "dev-stm32-ltdc")]
    ltdc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dsi")]
    dsi::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dmamux")]
    dmamux::bind(bindings)?;
    #[cfg(feature = "dev-stm32-sdmmc")]
    sdmmc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-sdio")]
    sdio::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dcmi")]
    dcmi::bind(bindings)?;
    #[cfg(feature = "dev-stm32-i2c")]
    i2c::bind(bindings)?;
    #[cfg(feature = "dev-stm32-i2c-v2")]
    i2c_v2::bind(bindings)?;
    #[cfg(feature = "dev-stm32-spi")]
    spi::bind(bindings)?;
    #[cfg(feature = "dev-stm32-spi-h7")]
    spi_h7::bind(bindings)?;
    #[cfg(feature = "dev-stm32-octospi")]
    octospi::bind(bindings)?;
    #[cfg(feature = "dev-stm32-octospi")]
    octospim::bind(bindings)?;
    #[cfg(feature = "dev-stm32-quadspi")]
    quadspi::bind(bindings)?;
    #[cfg(feature = "dev-stm32-tim")]
    tim::bind(bindings)?;
    #[cfg(feature = "dev-stm32-tim")]
    lptim::bind(bindings)?;
    #[cfg(feature = "dev-stm32-exti")]
    exti::bind(bindings)?;
    #[cfg(feature = "dev-stm32-exti")]
    syscfg::bind(bindings)?;
    #[cfg(feature = "dev-stm32-firewall")]
    firewall::bind(bindings)?;
    #[cfg(feature = "dev-stm32-gtzc")]
    gtzc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-gpdma")]
    gpdma::bind(bindings)?;
    #[cfg(feature = "dev-stm32-crc")]
    crc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-fmc")]
    fmc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-usbfs")]
    usbfs::bind(bindings)?;
    #[cfg(feature = "dev-stm32-hash")]
    hash::bind(bindings)?;
    #[cfg(feature = "dev-stm32-cryp")]
    cryp::bind(bindings)?;
    #[cfg(feature = "dev-stm32-saes")]
    saes::bind(bindings)?;
    #[cfg(feature = "dev-stm32-aes")]
    aes::bind(bindings)?;
    #[cfg(feature = "dev-stm32-pka")]
    pka::bind(bindings)?;
    #[cfg(feature = "dev-stm32-flash")]
    flash::bind(bindings)?;
    #[cfg(feature = "dev-stm32-flash-h7")]
    flash_h7::bind(bindings)?;
    #[cfg(feature = "dev-stm32-flash-f0")]
    flash_f0::bind(bindings)?;
    #[cfg(feature = "dev-stm32-sysboot")]
    sysboot::bind(bindings)?;
    #[cfg(feature = "dev-stm32-wdg")]
    iwdg::bind(bindings)?;
    #[cfg(feature = "dev-stm32-wdg")]
    wwdg::bind(bindings)?;
    #[cfg(feature = "dev-stm32-dbgmcu")]
    dbgmcu::bind(bindings)?;
    #[cfg(feature = "dev-stm32-rcc")]
    rcc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-rcc-f0")]
    rcc_f0::bind(bindings)?;
    #[cfg(feature = "dev-stm32-pwr")]
    pwr::bind(bindings)?;
    #[cfg(feature = "dev-stm32-icache")]
    icache::bind(bindings)?;
    #[cfg(feature = "dev-stm32-icache")]
    ramcfg::bind(bindings)?;
    #[cfg(feature = "dev-stm32-rng")]
    rng::bind(bindings)?;
    #[cfg(feature = "dev-stm32-rtc")]
    rtc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-tamp")]
    tamp::bind(bindings)?;
    #[cfg(feature = "dev-stm32-ipcc")]
    ipcc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-hsem")]
    hsem::bind(bindings)?;
    #[cfg(feature = "dev-stm32-crs")]
    crs::bind(bindings)?;
    #[cfg(feature = "dev-stm32-adc")]
    adc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-tsc")]
    tsc::bind(bindings)?;
    #[cfg(feature = "dev-stm32-wb-cpu2")]
    wb_cpu2::bind(bindings)?;
    Ok(())
}

/// Every class's validator schema.
///
/// Every arm below is `cfg`-gated, so a build that enables exactly one of them
/// creates the vector and immediately pushes to it — which is what
/// `vec_init_then_push` objects to, and which no rewriting fixes while the set
/// of arms is a build configuration rather than a list. A build that enables
/// *none* never mutates the vector at all, which is `unused_mut`.
#[must_use]
#[allow(unused_mut, clippy::vec_init_then_push)]
pub fn schemas() -> Vec<ClassSchema> {
    let mut out: Vec<ClassSchema> = alloc::vec![];
    #[cfg(feature = "dev-stm32")]
    out.extend([devinfo::schema(), gpio::schema(), usart::schema()]);
    #[cfg(feature = "dev-stm32-dma")]
    out.push(dma::schema());
    #[cfg(feature = "dev-stm32-dma2d")]
    out.push(dma2d::schema());
    #[cfg(feature = "dev-stm32-dma2d")]
    out.push(jpeg::schema());
    #[cfg(feature = "dev-stm32-dma2d")]
    out.push(gfxmmu::schema());
    #[cfg(feature = "dev-stm32-dma2d")]
    out.push(gpu2d::schema());
    #[cfg(feature = "dev-stm32-dma")]
    out.push(mdma::schema());
    #[cfg(feature = "dev-stm32-ltdc")]
    out.push(ltdc::schema());
    #[cfg(feature = "dev-stm32-dsi")]
    out.push(dsi::schema());
    #[cfg(feature = "dev-stm32-dmamux")]
    out.push(dmamux::schema());
    #[cfg(feature = "dev-stm32-sdmmc")]
    out.extend([sdmmc::schema()]);
    #[cfg(feature = "dev-stm32-sdio")]
    out.extend([sdio::schema()]);
    #[cfg(feature = "dev-stm32-dcmi")]
    out.push(dcmi::schema());
    #[cfg(feature = "dev-stm32-i2c")]
    out.extend([i2c::schema()]);
    #[cfg(feature = "dev-stm32-i2c-v2")]
    out.extend([i2c_v2::schema()]);
    #[cfg(feature = "dev-stm32-spi")]
    out.extend([spi::schema()]);
    #[cfg(feature = "dev-stm32-spi-h7")]
    out.push(spi_h7::schema());
    #[cfg(feature = "dev-stm32-octospi")]
    out.push(octospi::schema());
    #[cfg(feature = "dev-stm32-octospi")]
    out.push(octospim::schema());
    #[cfg(feature = "dev-stm32-quadspi")]
    out.push(quadspi::schema());
    #[cfg(feature = "dev-stm32-tim")]
    out.push(tim::schema());
    #[cfg(feature = "dev-stm32-tim")]
    out.push(lptim::schema());
    #[cfg(feature = "dev-stm32-exti")]
    out.extend([exti::schema(), syscfg::schema()]);
    #[cfg(feature = "dev-stm32-firewall")]
    out.push(firewall::schema());
    #[cfg(feature = "dev-stm32-gtzc")]
    out.push(gtzc::schema());
    #[cfg(feature = "dev-stm32-gpdma")]
    out.push(gpdma::schema());
    #[cfg(feature = "dev-stm32-crc")]
    out.extend([crc::schema()]);
    #[cfg(feature = "dev-stm32-fmc")]
    out.push(fmc::schema());
    #[cfg(feature = "dev-stm32-usbfs")]
    out.push(usbfs::schema());
    #[cfg(feature = "dev-stm32-hash")]
    out.push(hash::schema());
    #[cfg(feature = "dev-stm32-cryp")]
    out.push(cryp::schema());
    #[cfg(feature = "dev-stm32-saes")]
    out.push(saes::schema());
    #[cfg(feature = "dev-stm32-aes")]
    out.push(aes::schema());
    #[cfg(feature = "dev-stm32-pka")]
    out.push(pka::schema());
    #[cfg(feature = "dev-stm32-flash")]
    out.push(flash::schema());
    #[cfg(feature = "dev-stm32-flash-h7")]
    out.push(flash_h7::schema());
    #[cfg(feature = "dev-stm32-flash-f0")]
    out.push(flash_f0::schema());
    #[cfg(feature = "dev-stm32-sysboot")]
    out.push(sysboot::schema());
    #[cfg(feature = "dev-stm32-wdg")]
    out.extend([iwdg::schema(), wwdg::schema()]);
    #[cfg(feature = "dev-stm32-dbgmcu")]
    out.push(dbgmcu::schema());
    #[cfg(feature = "dev-stm32-rcc")]
    out.push(rcc::schema());
    #[cfg(feature = "dev-stm32-rcc-f0")]
    out.push(rcc_f0::schema());
    #[cfg(feature = "dev-stm32-pwr")]
    out.push(pwr::schema());
    #[cfg(feature = "dev-stm32-icache")]
    out.push(icache::schema());
    #[cfg(feature = "dev-stm32-icache")]
    out.push(ramcfg::schema());
    #[cfg(feature = "dev-stm32-rng")]
    out.push(rng::schema());
    #[cfg(feature = "dev-stm32-rtc")]
    out.push(rtc::schema());
    #[cfg(feature = "dev-stm32-tamp")]
    out.push(tamp::schema());
    #[cfg(feature = "dev-stm32-ipcc")]
    out.push(ipcc::schema());
    #[cfg(feature = "dev-stm32-hsem")]
    out.push(hsem::schema());
    #[cfg(feature = "dev-stm32-crs")]
    out.push(crs::schema());
    #[cfg(feature = "dev-stm32-adc")]
    out.push(adc::schema());
    #[cfg(feature = "dev-stm32-tsc")]
    out.push(tsc::schema());
    #[cfg(feature = "dev-stm32-wb-cpu2")]
    out.push(wb_cpu2::schema());
    out
}
