//! The boards the `dev-stm32` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// The `spi-flash` board, when this build has a hart, the SPI bus and the
/// serial-flash devices.
///
/// A synthetic board rather than a product: the smallest machine that drives a
/// serial flash *both* ways — indirectly, a byte at a time through an STM32 SPI
/// master, and by executing straight out of an OCTOSPI memory-mapped window.
/// The `firmware` slot takes whatever should be at the hart's reset vector.
#[cfg(feature = "machine-spi-flash")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-flash")))]
pub static SPI_FLASH: CatalogEntry = CatalogEntry {
    name: "spi-flash",
    summary: "a serial-flash board: RV32, an STM32 SPI master, an OCTOSPI window and a W25Q part",
    media: &["firmware"],
    source: include_str!("../../../machines/spi-flash.machine"),
};

/// An STM32F407VGT6 microcontroller, when this build has a Cortex-M core.
///
/// A real part rather than a synthetic board: the microcontroller on ST's own
/// STM32F4 Discovery. It is where an M-profile core is exercised through a
/// machine file, and where the answer to "how does a peripheral raise an
/// interrupt on a core whose NVIC is *inside* it" is written down — one line,
/// `wire usart2.irq -> cpu.irq38`, with the number out of RM0090's vector
/// table. The `firmware` slot takes the flash image the core boots from.
#[cfg(feature = "machine-stm32f407")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f407")))]
pub static STM32F407: CatalogEntry = CatalogEntry {
    name: "stm32f407",
    summary: "STM32F407VGT6: Cortex-M4 at 168 MHz, 1 MiB flash, three SRAM banks, six GPIO ports, USART2",
    // Only `firmware` — the flash image, which the core fetches its initial
    // `SP` and `PC` out of through the boot alias at zero.
    media: &["firmware"],
    source: include_str!("../../../machines/stm32f407.machine"),
};

/// An STM32F427VIT6: the F407 board's part grown into an F42x — IDCODE 0x419,
/// SRAM3, 2 MiB of dual-bank flash, the FMC — with an ST7789V on the FMC's
/// first chip select, driven over the 8080 parallel bus with `D/CX` on
/// `FMC_A16`. Derived from `stm32f407` by `scripts/gen-stm32f4-machines.py`.
/// The `firmware` slot takes the flash image.
#[cfg(feature = "machine-stm32f427")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f427")))]
pub static STM32F427: CatalogEntry = CatalogEntry {
    name: "stm32f427",
    summary: "STM32F427VIT6: Cortex-M4F at 168 MHz, 2 MiB dual-bank flash, 192 + 64 KiB SRAM, an ST7789V 240x240 TFT on the FMC",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32f427.machine"),
};

/// An STM32F469NIH6 on an STM32F469I-DISCO: the F427 board grown into an
/// F469 — IDCODE 0x434, 320 KiB of SRAM, 16 MiB of SDRAM on the FMC — with
/// the LTDC and the DSI Host driving an Orise OTM8009A 480x800 panel, and an
/// FT6x06 touch controller. Derived from `stm32f427` by
/// `scripts/gen-stm32f4-machines.py`. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32f469")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f469")))]
pub static STM32F469: CatalogEntry = CatalogEntry {
    name: "stm32f469",
    summary: "STM32F469NIH6 (STM32F469I-DISCO): Cortex-M4F at 168 MHz, 2 MiB flash, 320 + 64 KiB SRAM, 16 MiB SDRAM, LTDC + DSI Host to an OTM8009A 480x800 panel",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32f469.machine"),
};

/// An STM32U575ZIT6Q microcontroller, when this build has a Cortex-M33.
///
/// The NUCLEO-U575ZI-Q's part, with TrustZone off: a Cortex-M33 that boots
/// through `VTOR` at 0x08000000 rather than a boot alias at zero, on a clock
/// tree `st.rcc` drives live from MSIS at 4 MHz. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-stm32u575")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u575")))]
pub static STM32U575: CatalogEntry = CatalogEntry {
    name: "stm32u575",
    summary: "STM32U575ZIT6Q: Cortex-M33 up to 160 MHz, 2 MiB flash, 768 KiB SRAM, GPIO A-I, six U(S)ARTs",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32u575.machine"),
};

/// An STM32U585AII6Q microcontroller: the U575 plus the HASH processor, as on
/// the B-U585I-IOT02A Discovery kit.
#[cfg(feature = "machine-stm32u585")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u585")))]
pub static STM32U585: CatalogEntry = CatalogEntry {
    name: "stm32u585",
    summary: "STM32U585AII6Q: the STM32U575 plus the HASH processor (SHA-1/224/256, MD5, HMAC)",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32u585.machine"),
};

/// The STM32U585AII6Q with TrustZone enabled (`TZEN = 1`): the core has both
/// security states and boots Secure at `SECBOOTADD0` (`0x0C000000`), every
/// memory and peripheral answers at its Secure alias too, and GTZC1/GTZC2
/// gate the securable peripherals and SRAM blocks by security and privilege.
#[cfg(feature = "machine-stm32u585-tz")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u585-tz")))]
pub static STM32U585_TZ: CatalogEntry = CatalogEntry {
    name: "stm32u585-tz",
    summary: "STM32U585AII6Q with TrustZone on: Secure boot at 0x0C000000, Secure aliases, GTZC gating peripherals and SRAM",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32u585-tz.machine"),
};

/// An STM32U5G9 with TrustZone enabled (`TZEN = 1`): the larger U5 die, with
/// 4 MiB of dual-bank flash, SRAM5 and SRAM6 behind MPCBB5/6, and the LTDC,
/// DSI Host, GFXMMU, GPU2D register block, DMA2D and JPEG codec, on top of
/// everything `stm32u585-tz` has. The display panel is a board's: a board
/// that extends this one names it on `dsi`.
#[cfg(feature = "machine-stm32u5g9-tz")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u5g9-tz")))]
pub static STM32U5G9_TZ: CatalogEntry = CatalogEntry {
    name: "stm32u5g9-tz",
    summary: "STM32U5G9 with TrustZone on: 4 MiB flash, 3 MiB SRAM (SRAM5/6), LTDC, DSI Host, GFXMMU, GPU2D registers, DMA2D, JPEG",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32u5g9-tz.machine"),
};

/// An STM32WB55RG, as on ST's NUCLEO-WB55RG: a Cortex-M4F with its radio
/// coprocessor modelled as ST's wireless stack behind the IPCC mailbox, so
/// BLE firmware boots CPU2, builds its GATT database and advertises — with no
/// radio, so nothing is ever on the air. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32wb55")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32wb55")))]
pub static STM32WB55: CatalogEntry = CatalogEntry {
    name: "stm32wb55",
    summary: "STM32WB55RG: Cortex-M4F at 64 MHz, 1 MiB flash, 256 KiB SRAM, and a BLE coprocessor with no radio",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32wb55.machine"),
};

/// An STM32WB35CE: the WB55 with 512 KiB of flash, 32 KiB of SRAM1 and no
/// GPIOD, LCD, SPI2 or TSC.
#[cfg(feature = "machine-stm32wb35")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32wb35")))]
pub static STM32WB35: CatalogEntry = CatalogEntry {
    name: "stm32wb35",
    summary: "STM32WB35CE: the STM32WB55 with 512 KiB flash and 96 KiB SRAM, no LCD, SPI2 or GPIOD",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32wb35.machine"),
};

/// An STM32L476RG, as on ST's NUCLEO-L476RG: a Cortex-M4F that boots on the
/// 4 MHz MSI through the alias at zero, with USART2 — that board's ST-LINK
/// virtual COM port — as the console. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32l476")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l476")))]
pub static STM32L476: CatalogEntry = CatalogEntry {
    name: "stm32l476",
    summary: "STM32L476RG: Cortex-M4F up to 80 MHz, 1 MiB flash, 96 + 32 KiB SRAM, GPIO A-H, USART2",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32l476.machine"),
};

/// An STM32C011F6: a Cortex-M0+ that boots on its 48 MHz RC divided by four,
/// with USART2 as the console. The `firmware` slot takes the flash image.
#[cfg(feature = "machine-stm32c011")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32c011")))]
pub static STM32C011: CatalogEntry = CatalogEntry {
    name: "stm32c011",
    summary: "STM32C011F6: Cortex-M0+ up to 48 MHz, 32 KiB flash, 6 KiB SRAM, GPIO A/B/C/F, \
              I2C1, SPI1, USART2",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32c011.machine"),
};

/// An STM32F042K6: a Cortex-M0 with 32 KiB of flash and 6 KiB of SRAM, a
/// crystal-less USB FS device, USART2 as the console and USART1 on the uart
/// link `iso7816`. The chip ships as the `stm32f042-chip` template too, for a
/// board that pairs it with a secure element.
#[cfg(feature = "machine-stm32f042")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f042")))]
pub static STM32F042: CatalogEntry = CatalogEntry {
    name: "stm32f042",
    summary: "STM32F042K6: Cortex-M0 at 48 MHz, 32 KiB flash, 6 KiB SRAM, USB FS, USART2 console",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32f042.machine"),
};

/// An STM32F205RE: the F4's predecessor, a Cortex-M3 with no FPU that boots on
/// the 16 MHz HSI through the alias at zero, with USART2 as the console, USB
/// OTG FS as a device and SPI1 free for an OLED. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-stm32f205")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f205")))]
pub static STM32F205: CatalogEntry = CatalogEntry {
    name: "stm32f205",
    summary: "STM32F205RE: Cortex-M3 up to 120 MHz, 512 KiB flash, 112 + 16 KiB SRAM, USART2, OTG FS",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32f205.machine"),
};

/// An STM32L496RG: the L49x/L4Ax half of RM0351, with 256 KiB of SRAM1, 64 KiB
/// of SRAM2 aliased straight after it, a fourth I2C, and the Firewall in the
/// core's bus path, so a bootloader's call gate is enforced. Boots on the
/// 4 MHz MSI through the alias at zero; the `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32l496")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l496")))]
pub static STM32L496: CatalogEntry = CatalogEntry {
    name: "stm32l496",
    summary: "STM32L496RG: Cortex-M4F up to 80 MHz, 1 MiB flash, 256 + 64 KiB SRAM, GPIO A-I, the firewall enforced",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32l496.machine"),
};

/// An STM32H743ZI, as on ST's NUCLEO-H743ZI2: a Cortex-M7 with its caches
/// and TCMs, booting from flash on the 64 MHz HSI, with USART3 — that board's
/// ST-LINK virtual COM port — as the console. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-stm32h743")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h743")))]
pub static STM32H743: CatalogEntry = CatalogEntry {
    name: "stm32h743",
    summary: "STM32H743ZI: Cortex-M7 up to 480 MHz with L1 caches and TCMs, 2 MiB flash, 1 MiB SRAM, USART3",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32h743.machine"),
};

/// An STM32H753VI, the part in Foundation Passport: the H743 with its CRYP
/// and HASH accelerators, in the LQFP100. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32h753")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h753")))]
pub static STM32H753: CatalogEntry = CatalogEntry {
    name: "stm32h753",
    summary: "STM32H753VI: the H743 with CRYP (AES/DES/TDES) and HASH (SHA-1/2, MD5, HMAC)",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32h753.machine"),
};

/// An STM32H747XI, as on ST's STM32H747I-DISCO, from its Cortex-M7's side:
/// the H743's blocks plus the MIPI DSI Host at 0x50000000 driving a 480x800
/// DSI panel, the hardware semaphore, and the dual-core RCC, PWR and flash
/// option bytes. The Cortex-M4 is held. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32h747")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h747")))]
pub static STM32H747: CatalogEntry = CatalogEntry {
    name: "stm32h747",
    summary: "STM32H747XI (M7 side): the H743's blocks plus the MIPI DSI Host and a 480x800 DSI panel, HSEM",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32h747.machine"),
};

/// An STM32H757XI: the H747 board with its CRYP and HASH accelerators, as the
/// H753 is the H743. The `firmware` slot takes the flash image.
#[cfg(feature = "machine-stm32h757")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h757")))]
pub static STM32H757: CatalogEntry = CatalogEntry {
    name: "stm32h757",
    summary: "STM32H757XI (M7 side): the H747 board with CRYP (AES/DES/TDES) and HASH (SHA-1/2, MD5, HMAC)",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32h757.machine"),
};

/// An STM32L4S5VI: the STM32L4+ of RM0432, with 2 MiB of dual-bank flash,
/// 640 KiB of SRAM in one run, the Firewall in the core's bus path, and both
/// OCTOSPIs behind their I/O manager, whose port 1 is the SPI bus `ospi-p1`.
/// Boots on the 4 MHz MSI through the alias at zero; the `firmware` slot takes
/// the flash image.
#[cfg(feature = "machine-stm32l4s5")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l4s5")))]
pub static STM32L4S5: CatalogEntry = CatalogEntry {
    name: "stm32l4s5",
    summary: "STM32L4S5VI: Cortex-M4F up to 120 MHz, 2 MiB flash, 640 KiB SRAM, OCTOSPI, \
              the firewall enforced",
    media: &["firmware"],
    source: include_str!("../../../machines/stm32l4s5.machine"),
};

/// The `stm32f042-chip` chip template, for a board to `include`.
#[cfg(feature = "machine-stm32f042")]
static STM32F042_CHIP: &str = include_str!("../../../machines/stm32f042-chip.machine");

/// The `stm32c011-chip` chip template, for a board to `include`.
#[cfg(feature = "machine-stm32c011")]
static STM32C011_CHIP: &str = include_str!("../../../machines/stm32c011-chip.machine");

/// Add this family's boards, chip templates and built-in images to `c`, and
/// register the families the boards' descriptions name.
///
/// # Errors
///
/// If a board or template of the same name and different text is already in
/// the catalog, or registering a family fails.
#[allow(unused_variables)]
pub(crate) fn register(c: &mut Catalog) -> crate::core::Result<()> {
    #[cfg(feature = "machine-spi-flash")]
    {
        crate::cpu::riscv::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&SPI_FLASH)?;
    }
    #[cfg(feature = "machine-stm32f407")]
    {
        crate::bus::family::register(c)?;
        crate::cpu::arm::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::secure::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32F407)?;
    }
    #[cfg(feature = "machine-stm32f427")]
    {
        crate::bus::family::register(c)?;
        crate::cpu::arm::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32F427)?;
    }
    #[cfg(feature = "machine-stm32f469")]
    {
        crate::bus::family::register(c)?;
        crate::cpu::arm::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32F469)?;
    }
    #[cfg(feature = "machine-stm32u575")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32U575)?;
    }
    #[cfg(feature = "machine-stm32u585")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32U585)?;
    }
    #[cfg(feature = "machine-stm32u585-tz")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32U585_TZ)?;
    }
    #[cfg(feature = "machine-stm32u5g9-tz")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32U5G9_TZ)?;
    }
    #[cfg(feature = "machine-stm32wb55")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&STM32WB55)?;
    }
    #[cfg(feature = "machine-stm32wb35")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&STM32WB35)?;
    }
    #[cfg(feature = "machine-stm32l476")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32L476)?;
    }
    #[cfg(feature = "machine-stm32c011")]
    {
        crate::bus::family::register(c)?;
        crate::cpu::arm::register(c)?;
        c.add_machine(&STM32C011)?;
        c.add_template("stm32c011-chip", STM32C011_CHIP)?;
    }
    #[cfg(feature = "machine-stm32f042")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&STM32F042)?;
        c.add_template("stm32f042-chip", STM32F042_CHIP)?;
    }
    #[cfg(feature = "machine-stm32f205")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32F205)?;
    }
    #[cfg(feature = "machine-stm32l496")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32L496)?;
    }
    #[cfg(feature = "machine-stm32h743")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32H743)?;
    }
    #[cfg(feature = "machine-stm32h753")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32H753)?;
    }
    #[cfg(feature = "machine-stm32h747")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32H747)?;
    }
    #[cfg(feature = "machine-stm32h757")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32H757)?;
    }
    #[cfg(feature = "machine-stm32l4s5")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&STM32L4S5)?;
    }
    Ok(())
}
