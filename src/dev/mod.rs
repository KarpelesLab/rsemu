//! Device models.
//!
//! Everything here is feature-gated, one feature per device (`CLAUDE.md`,
//! "Crate shape"): a NES build links a cartridge, a 6502 and the NES chips, and
//! nothing else. The core ([`crate::core`]) is what they are all written
//! against, and no type in this tree may appear in a `core::` signature
//! (`ROADMAP.md` §0, "generic first, specific second").
//!
//! This module always compiles, and is empty in a build with no device
//! features enabled.
//!
//! | Module | Feature | Covers |
//! | --- | --- | --- |
//! | [`ahci`] | `dev-ahci` | a Serial ATA host bus adapter: a PCI function that DMA-walks its own command lists |
//! | [`amiga`] | `dev-amiga` | the Amiga board: the `$DFF000` custom-chip decode and the seam the chips attach to, the `OVL` overlay at address zero, the 8520 address decode, and Denise |
//! | [`mac`] | `dev-mac` | the Macintosh board: the ROM overlay at address zero, a 6522 VIA, the video circuit that reads main memory, and a Z8530 |
//! | [`apple1`] | `dev-apple1` | the Apple 1's MC6821, its monitor ROM socket, and RSMON |
//! | [`arm`] | `dev-arm` | the AArch64 `virt` board: a GICv2, a PL011, PSCI's landing place, and the device tree generator |
//! | [`ata`] | `dev-ata-disk` | an ATA hard disk: the command block, the command set, CHS and LBA |
//! | `ata::atapi` | `dev-ata-atapi` | an ATAPI CD-ROM: the packet interface and the MMC subset a boot needs |
//! | [`atmel`] | `dev-at24c`, `dev-atecc` | Atmel/Microchip I²C parts: the AT24C EEPROM and the ATECC508A/608 secure element |
//! | [`infineon`] | `dev-optiga` | Infineon parts: the OPTIGA Trust M secure element on I²C |
//! | [`tropic`] | `dev-tropic01` | Tropic Square parts: the TROPIC01 secure element on SPI |
//! | [`st31`] | `dev-st31` | the ST31H320 secure microcontroller: its SC000 core with the vendor entry points serviced in Rust, flash, security controller, timers, watchdog, CRC, AES, EDES, NESCRYPT and the ISO 7816 IART |
//! | [`ds28c36`] | `dev-ds28c36` | the DS28C36B secure authenticator, as the Coldcard bootloader drives it (issue #28's interface spec) |
//! | [`mos`] | `dev-mos8520` | MOS Technology peripherals: the 8520 CIA an Amiga has two of |
//! | [`medium`] | `dev-medium` | what a drive's platter *is*: the storage seam every block device stores its bytes behind |
//! | [`disc`] | `dev-disc` | what a **CD** is: frame layout, user-data extraction, MSF and a synthesised table of contents, for both drives that hold one |
//! | [`apu`] | `dev-nes` | the RP2A03 audio half: channels, frame counter, DMC |
//! | [`cart`] | `dev-nes` | cartridge images and the mappers that decode them |
//! | [`dfuse`] | `dev-dfuse` | DfuSe (`.dfu`, UM0391) firmware images: the container that carries an address per element, and the loader that honours it |
//! | [`fdt`] | `dev-fdt` | the flattened device tree *format*: the encoder every board's generator writes through |
//! | [`flash`] | `dev-flash-cfi`, `dev-flash-spinor` | NOR flash: parallel (CFI) and serial (W25Q on SPI) |
//! | [`nes`] | `dev-nes` | the console's own I/O: controller ports, OAM DMA |
//! | [`net`] | `dev-net`, `dev-ne2000`, `net-pktkit` | the network seam, an NE2000 card, and the `pktkit` bridge |
//! | [`nvme`] | `dev-nvme` | an NVM Express controller: a PCI function that DMA-walks its own queues |
//! | [`pc`] | `dev-pc` | an IBM PC/AT board's chips: 8259A, 8254, 8042, MC146818, 8237A, the firmware socket |
//! | [`ppu`] | `dev-nes` | the RP2C02 picture unit: the per-dot pipeline |
//! | [`psram`] | `dev-psram-qspi` | QSPI pseudo-static RAM: an APS6404L-class part, quad frames and tCEM |
//! | [`lcd`] | `dev-lcdc`, `dev-ssd1306`, `dev-ssd1322`, `dev-ssd16xx`, `dev-st77xx`, `dev-uc81xx`, `dev-ili9488`, `dev-sharp-memlcd` | display controllers: a generic RGB scanout engine, and the device-owned-framebuffer seam every smart panel presents |
//! | [`dsipanel`] | `dev-dsi-panel` | MIPI DSI panel controllers, the OTM8009A and NT35510: 480×800 of their own frame memory, DCS over a DSI link |
//! | [`ilitek`] | `dev-ili9488` | the ILI9488 320×480 TFT controller: its own frame memory over a 3-line serial interface |
//! | [`solomon`] | `dev-ssd1306`, `dev-ssd1322`, `dev-ssd16xx` | the SSD1306/SSD1309 and SH1106 monochrome OLED: its own GDDRAM over SPI or I²C; the SSD1322 greyscale OLED on the 8080 bus or SPI; and an SSD16xx-class e-paper controller |
//! | [`ultrachip`] | `dev-uc81xx` | a UC81xx-class SPI e-paper controller: windowed grey image memory, and a glass that takes it on a timed refresh |
//! | [`linuxboot`] | `dev-linuxboot` | the Linux/x86 boot protocol: a bzImage into memory and a stub that enters it |
//! | [`sitronix`] | `dev-st7272a`, `dev-st77xx` | the ST7272A TFT panel driver, which holds no picture, and the ST7789/ST7735, which hold theirs |
//! | [`stm32`] | `dev-stm32` | STM32 peripherals: a GPIO port, a USART, and — under their own features — the reset/clock and power controllers |
//! | [`bcm2835`] | `dev-bcm2835` | Broadcom BCM2835 peripherals (Raspberry Pi Zero): interrupt controller, timers, GPIO, UARTs, SPI, I2C, DMA, EMMC, the mailbox and a VideoCore property model, and the firmware hand-off |
//! | [`esp32`] | `dev-esp32` | Espressif ESP32 and ESP32-S3 peripherals (Blockstream Jade, Jade Plus): interrupt matrix, DPORT/SYSTEM, RTC_CNTL, eFuse, the flash and PSRAM cache MMUs, SPI, UARTs, timer groups, GPIO, RNG, the S3's system timer and USB Serial/JTAG, and a direct boot of an app image |
//! | [`rcar`] | `dev-rcar` | Renesas SH-4A/R-Car peripherals: the SCIF/HSCIF serial port, the TMU timer unit and the R-Car Display Unit |
//! | [`q35`] | `dev-q35` | the q35 chipset: an 82Q35 (G)MCH, an ICH9 LPC bridge, ECAM, and the ACPI table generator |
//! | [`k210`] | `dev-k210` | the Kendryte K210's peripherals: SYSCTL, FPIOA, GPIO, UARTs, SPI, I2C, DMAC, timers, crypto, DVP and the boot ROM |
//! | [`riscv`] | `dev-riscv` | the RISC-V `virt` board: CLINT, PLIC, and the device tree generator |
//! | [`virtio`] | `dev-virtio` | virtio: split virtqueues, the MMIO transport, and block and entropy devices |
//! | [`uart`] | `dev-uart-ns16550` | serial ports that belong to no board: a National Semiconductor 16550 |
//! | [`scsi`] | `dev-scsi` | a SCSI bus, the target seam, and a direct-access disk on it |
//! | [`wd33c93`] | `dev-wd33c93` | a WD33C93A SCSI Bus Interface Controller: the register file and the initiator's phase sequence |
//! | [`ncr5380`] | `dev-ncr5380` | an NCR 5380 SCSI Interface Device: eight registers, a latch per bus signal, and the protocol left in software |
//! | [`ncr53c710`] | `dev-ncr53c710` | an NCR 53C710 SCSI I/O Processor: the register file, the interrupt model and a SCRIPTS processor |
//! | [`sd`] | `dev-sd-card` | an SD memory card: the command set, the state machine, the registers |
//! | [`usb`] | `dev-usb-*` | USB host controllers — a generic EHCI, the ChipIdea/ARC variant over it, and a Synopsys dwc2 that shares nothing with either — a HID mouse, and a mass storage device on a real medium |
//! | [`wdc`] | `dev-wdc` | the W65C51N ACIA and W65C22 VIA, and a 6502 board's ROM |
//! | [`blk`] | `dev-blk` | disk images: a drive backed by a host file through `fstool` |
//!
//! Most of `dev/` is `no_std + alloc`, and both of the documented exceptions
//! `ROADMAP.md` §0 grants — `dev/blk/*` and `dev/net/*`, `std` because `fstool`
//! and `pktkit` are — now exist. They are not equally `std`: all of [`blk`]
//! needs it, whereas [`net`] needs it in exactly one file, `dev/net/pktkit.rs`.
//! The seam and the NE2000 itself are `no_std + alloc` and dependency-free, so
//! the `--no-default-features` sweep runs their tests.

// The registration of the families that span several modules here, none of
// them compiled for every member (`docs/split/design.md` §1.2). Always
// compiled; each component is an arm under its own feature.
pub use rsemu_dev_apple as apple;
pub use rsemu_dev_display as display;
pub use rsemu_dev_periph as periph;
pub use rsemu_dev_platform as platform;
pub use rsemu_dev_secure as secure;
pub use rsemu_dev_storage as storage;

#[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "dev-at24c", feature = "dev-atecc"))))]
pub use rsemu_dev_secure::atmel;

#[cfg(feature = "dev-optiga")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-optiga")))]
pub use rsemu_dev_secure::infineon;

#[cfg(feature = "dev-tropic01")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-tropic01")))]
pub use rsemu_dev_secure::tropic;

#[cfg(feature = "dev-amiga")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga")))]
pub use rsemu_dev_amiga::amiga;

#[cfg(feature = "dev-mac")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-mac")))]
pub use rsemu_dev_mac as mac;

#[cfg(feature = "dev-apple1")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-apple1")))]
pub use rsemu_dev_apple::apple1;

#[cfg(feature = "dev-arm")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-arm")))]
pub use rsemu_dev_platform::arm;

#[cfg(feature = "dev-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nes")))]
pub use rsemu_dev_nes::apu;

#[cfg(feature = "dev-ahci")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ahci")))]
pub use rsemu_dev_storage::ahci;

#[cfg(feature = "dev-ata-disk")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ata-disk")))]
pub use rsemu_dev_storage::ata;

#[cfg(feature = "dev-fdt")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-fdt")))]
pub use crate::core::dt::fdt;

#[cfg(feature = "dev-medium")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-medium")))]
pub use rsemu_core::dev::medium;

#[cfg(feature = "dev-disc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-disc")))]
pub use rsemu_dev_storage::disc;

#[cfg(feature = "dev-blk")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-blk")))]
pub use rsemu_dev_storage::blk;

#[cfg(feature = "dev-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nes")))]
pub use rsemu_dev_nes::cart;

#[cfg(feature = "dev-gb")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gb")))]
pub use rsemu_dev_gb as gb;

#[cfg(feature = "dev-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-snes")))]
pub use rsemu_dev_snes as snes;

#[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor")))
)]
pub use rsemu_dev_storage::flash;

#[cfg(feature = "dev-keypad-matrix")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-keypad-matrix")))]
pub use rsemu_dev_periph::keypad;

#[cfg(feature = "dev-mos8520")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-mos8520")))]
pub use rsemu_dev_amiga::mos;

#[cfg(feature = "dev-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nes")))]
pub use rsemu_dev_nes as nes;

#[cfg(feature = "dev-net")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-net")))]
pub use rsemu_dev_platform::net;

#[cfg(feature = "dev-nvme")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nvme")))]
pub use rsemu_dev_storage::nvme;

#[cfg(feature = "dev-pc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pc")))]
pub use rsemu_dev_pc as pc;

#[cfg(feature = "dev-psram-qspi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-psram-qspi")))]
pub use rsemu_dev_storage::psram;

#[cfg(feature = "dev-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nes")))]
pub use rsemu_dev_nes::ppu;

#[cfg(any(
    feature = "dev-lcdc",
    feature = "dev-ssd1306",
    feature = "dev-ssd16xx",
    feature = "dev-ssd1322",
    feature = "dev-st77xx",
    feature = "dev-uc81xx",
    feature = "dev-ili9488",
    feature = "dev-sharp-memlcd",
    feature = "dev-stm32-ltdc",
    feature = "dev-dsi-panel"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-lcdc",
        feature = "dev-ssd1306",
        feature = "dev-ssd16xx",
        feature = "dev-ssd1322",
        feature = "dev-st77xx",
        feature = "dev-uc81xx",
        feature = "dev-ili9488",
        feature = "dev-sharp-memlcd",
        feature = "dev-stm32-ltdc",
        feature = "dev-dsi-panel"
    )))
)]
pub use rsemu_dev_display::lcd;

#[cfg(feature = "dev-ili9488")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ili9488")))]
pub use rsemu_dev_display::ilitek;

#[cfg(feature = "dev-linuxboot")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-linuxboot")))]
pub use rsemu_dev_platform::linuxboot;

#[cfg(feature = "dev-dfuse")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-dfuse")))]
pub use rsemu_dev_storage::dfuse;

#[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))))]
pub use rsemu_dev_display::sitronix;

#[cfg(any(
    feature = "dev-ssd1306",
    feature = "dev-ssd1322",
    feature = "dev-ssd16xx"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-ssd1306",
        feature = "dev-ssd1322",
        feature = "dev-ssd16xx"
    )))
)]
pub use rsemu_dev_display::solomon;

#[cfg(feature = "dev-uc81xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-uc81xx")))]
pub use rsemu_dev_display::ultrachip;

#[cfg(feature = "dev-st25dv")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st25dv")))]
pub use rsemu_dev_secure::st25dv;

#[cfg(feature = "dev-st25r3916")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st25r3916")))]
pub use rsemu_dev_secure::st25r3916;

#[cfg(feature = "dev-ds28c36")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ds28c36")))]
pub use rsemu_dev_secure::ds28c36;

#[cfg(feature = "dev-st31")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st31")))]
pub use rsemu_dev_secure::st31;

#[cfg(feature = "dev-sms")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sms")))]
pub use rsemu_dev_sms as sms;

#[cfg(any(
    feature = "dev-stm32",
    feature = "dev-stm32-dma",
    feature = "dev-stm32-dma2d",
    feature = "dev-stm32-ltdc",
    feature = "dev-stm32-dsi",
    feature = "dev-stm32-dmamux",
    feature = "dev-stm32-sdmmc",
    feature = "dev-stm32-sdio",
    feature = "dev-stm32-spi",
    feature = "dev-stm32-spi-h7",
    feature = "dev-stm32-octospi",
    feature = "dev-stm32-quadspi",
    feature = "dev-stm32-i2c",
    feature = "dev-stm32-i2c-v2",
    feature = "dev-stm32-tim",
    feature = "dev-stm32-exti",
    feature = "dev-stm32-firewall",
    feature = "dev-stm32-gtzc",
    feature = "dev-stm32-gpdma",
    feature = "dev-stm32-wdg",
    feature = "dev-stm32-dbgmcu",
    feature = "dev-stm32-crc",
    feature = "dev-stm32-fmc",
    feature = "dev-stm32-usbfs",
    feature = "dev-stm32-hash",
    feature = "dev-stm32-cryp",
    feature = "dev-stm32-saes",
    feature = "dev-stm32-aes",
    feature = "dev-stm32-pka",
    feature = "dev-stm32-flash",
    feature = "dev-stm32-flash-h7",
    feature = "dev-stm32-flash-f0",
    feature = "dev-stm32-rcc",
    feature = "dev-stm32-rcc-f0",
    feature = "dev-stm32-pwr",
    feature = "dev-stm32-icache",
    feature = "dev-stm32-rtc",
    feature = "dev-stm32-tamp",
    feature = "dev-stm32-rng",
    feature = "dev-stm32-ipcc",
    feature = "dev-stm32-hsem",
    feature = "dev-stm32-crs",
    feature = "dev-stm32-adc",
    feature = "dev-stm32-tsc",
    feature = "dev-stm32-wb-cpu2",
    feature = "machine-spi-flash"
))]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32")))]
pub use rsemu_dev_stm32 as stm32;

#[cfg(feature = "dev-rp2350")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-rp2350")))]
pub use rsemu_dev_rp2 as rp2;

#[cfg(feature = "dev-k210")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-k210")))]
pub use rsemu_dev_k210 as k210;

// The Synopsys `DW_apb_i2c` controller both of those chips carry.
//
// Not API: `pub` because the RP2 and K210 families build their I²C classes
// on it, and those are separate crates once the families are split
// (`docs/split/design.md` §4). Its home is the platform family.
#[cfg(any(feature = "dev-rp2350", feature = "dev-k210"))]
#[doc(hidden)]
pub use rsemu_dev_platform::dw_apb_i2c;

#[cfg(feature = "dev-nrf52")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nrf52")))]
pub use rsemu_dev_nrf52 as nrf52;

#[cfg(feature = "dev-samd51")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-samd51")))]
pub use rsemu_dev_samd51 as samd51;

#[cfg(feature = "dev-q35")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-q35")))]
pub use rsemu_dev_pc::q35;

#[cfg(feature = "dev-navi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-navi")))]
pub use rsemu_dev_rcar::navi;

#[cfg(feature = "dev-bcm2835")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bcm2835")))]
pub use rsemu_dev_bcm2835 as bcm2835;
#[cfg(feature = "dev-esp32")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-esp32")))]
pub use rsemu_dev_esp32 as esp32;

#[cfg(feature = "dev-rcar")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-rcar")))]
pub use rsemu_dev_rcar::rcar;

#[cfg(feature = "dev-riscv")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-riscv")))]
pub use rsemu_dev_platform::riscv;

#[cfg(feature = "dev-watchdog-pin")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-watchdog-pin")))]
pub use rsemu_dev_platform::watchdog;

#[cfg(feature = "dev-apb-bridge")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-apb-bridge")))]
pub use rsemu_bus::apb_bridge;

#[cfg(feature = "dev-i2c-regfile")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-i2c-regfile")))]
pub use rsemu_dev_periph::i2c_regfile;

#[cfg(feature = "dev-i2c-bridge")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-i2c-bridge")))]
pub use rsemu_dev_periph::i2c_bridge;

#[cfg(feature = "dev-ak77xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ak77xx")))]
pub use rsemu_dev_periph::ak77xx;

#[cfg(feature = "dev-bu21023")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bu21023")))]
pub use rsemu_dev_periph::bu21023;

#[cfg(feature = "dev-ft6x06")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ft6x06")))]
pub use rsemu_dev_periph::ft6x06;

#[cfg(feature = "dev-gt911")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gt911")))]
pub use rsemu_dev_periph::gt911;

#[cfg(feature = "dev-cst3xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-cst3xx")))]
pub use rsemu_dev_periph::cst3xx;

#[cfg(feature = "dev-thd89")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-thd89")))]
pub use rsemu_dev_periph::thd89;

#[cfg(feature = "dev-dsi-panel")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-dsi-panel")))]
pub use rsemu_dev_display::dsipanel;

#[cfg(feature = "dev-camera")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-camera")))]
pub use rsemu_dev_periph::camera;

#[cfg(feature = "dev-rx8581")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-rx8581")))]
pub use rsemu_dev_periph::rx8581;

#[cfg(feature = "dev-stc3115")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stc3115")))]
pub use rsemu_dev_periph::stc3115;

#[cfg(feature = "dev-st21nfc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st21nfc")))]
pub use rsemu_dev_secure::st21nfc;

#[cfg(feature = "dev-pca9420")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pca9420")))]
pub use rsemu_dev_periph::pca9420;

#[cfg(feature = "dev-sgm7220")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sgm7220")))]
pub use rsemu_dev_periph::sgm7220;

#[cfg(feature = "dev-bq2560x")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bq2560x")))]
pub use rsemu_dev_periph::bq2560x;

#[cfg(feature = "dev-gm65")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gm65")))]
pub use rsemu_dev_periph::gm65;

#[cfg(feature = "dev-sharp-memlcd")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sharp-memlcd")))]
pub use rsemu_dev_display::sharp_memlcd;

#[cfg(feature = "dev-axp192")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-axp192")))]
pub use rsemu_dev_periph::axp192;

#[cfg(feature = "dev-adp5587")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-adp5587")))]
pub use rsemu_dev_periph::adp5587;

#[cfg(feature = "dev-npm1300")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-npm1300")))]
pub use rsemu_dev_periph::npm1300;

#[cfg(feature = "dev-linux-printk")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-linux-printk")))]
pub use rsemu_dev_platform::linux_printk;

#[cfg(feature = "dev-sgx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sgx")))]
pub use rsemu_dev_rcar::sgx;

#[cfg(feature = "dev-scsi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-scsi")))]
pub use rsemu_dev_storage::scsi;

#[cfg(feature = "dev-ncr5380")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ncr5380")))]
pub use rsemu_dev_storage::ncr5380;

#[cfg(feature = "dev-wd33c93")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-wd33c93")))]
pub use rsemu_dev_storage::wd33c93;

#[cfg(feature = "dev-ncr53c710")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ncr53c710")))]
pub use rsemu_dev_storage::ncr53c710;

#[cfg(feature = "dev-sd-card")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sd-card")))]
pub use rsemu_dev_storage::sd;

#[cfg(feature = "dev-uart-ns16550")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-uart-ns16550")))]
pub use rsemu_dev_platform::uart;

#[cfg(feature = "dev-virtio")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-virtio")))]
pub use rsemu_dev_platform::virtio;

#[cfg(any(
    feature = "dev-usb-ehci",
    feature = "dev-usb-chipidea",
    feature = "dev-usb-dwc2",
    feature = "dev-usb-hid",
    feature = "dev-usb-cdc-host",
    feature = "dev-usb-msd",
    feature = "dev-usb-hub",
    feature = "dev-usb-xhci"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-usb-ehci",
        feature = "dev-usb-chipidea",
        feature = "dev-usb-dwc2",
        feature = "dev-usb-hid",
        feature = "dev-usb-cdc-host",
        feature = "dev-usb-msd",
        feature = "dev-usb-hub",
        feature = "dev-usb-xhci"
    )))
)]
pub use rsemu_dev_usb as usb;

#[cfg(feature = "dev-wdc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-wdc")))]
pub use rsemu_dev_apple::wdc;
