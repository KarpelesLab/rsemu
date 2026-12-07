//! Microchip SAM D5x peripherals (ATSAMD51J20A and its family).
//!
//! The blocks a SAM D51 is built from, as separate device classes a
//! `.machine` file places at the addresses the data sheet gives them. Their
//! registers are packed 8-, 16- and 32-bit fields with the
//! `INTENCLR`/`INTENSET`/`INTFLAG` interrupt convention, decoded once in
//! [`periph`]; each class supplies only its own registers.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`periph`] | — | byte-lane register decode, interrupt lines, bus mastering, lazy advance, snapshot framing |
//! | [`absent`] | `samd51.absent` | a block not modelled: reads zero, ignores writes |
//! | [`ac`] | `samd51.ac` | the analog comparators: two comparators of millivolt levels, the VDDANA scalers, filters, hysteresis, window mode, events and output pins |
//! | [`adc`] | `samd51.adc` | ADC0/ADC1: 12-bit conversions of millivolt levels, averaging, offset/gain correction, the window monitor, DMA sequencing, start/flush events; on ADC0 a black-box model of the PTC touch controller |
//! | [`aes`] | `samd51.aes` | the AES engine: AES-128/192/256 in ECB, CBC, OFB, CFB, CTR, CCM and GCM, with DMA requests |
//! | [`ccl`] | `samd51.ccl` | the configurable custom logic: four lookup tables, edge detectors and sequencers on pins, events and timer outputs |
//! | [`clocks`] | `samd51.clocks` | OSCCTRL, OSC32KCTRL, GCLK and MCLK: oscillators, DFLL48M, DPLLs, generators, channels, `CLK_CPU`, and the clock domains they re-rate |
//! | [`cmcc`] | `samd51.cmcc` | the cache controller's registers |
//! | [`dac`] | `samd51.dac` | the DAC controller: two 12-bit DACs or one differential, the conversion pipeline, dithering, SINC interpolation, events and DMA; DAC0 as the AC's and the ADCs' internal input |
//! | [`dmac`] | `samd51.dmac` | the DMAC: 32 channels of linked descriptors, software and peripheral triggers, block/burst/transaction actions, the CRC engine |
//! | [`dsu`] | `samd51.dsu` | the device service unit: DID, CRC32, the debug channels, the CoreSight ROM table |
//! | [`eic`] | `samd51.eic` | the external interrupt controller: sixteen lines and the NMI, edge or level, fed by the PORT |
//! | [`evsys`] | `samd51.evsys` | the event system: 32 channels routing generator events to users, asynchronous or edge-detected, and software events |
//! | [`freqm`] | `samd51.freqm` | the frequency meter: generic clock channel 5 counted against channel 6, exactly |
//! | [`icm`] | `samd51.icm` | the integrity check monitor: SHA-1/224/256 over memory regions by descriptor |
//! | [`nvmctrl`] | `samd51.nvmctrl` | the NVMCTRL with the flash and auxiliary space: page buffer, write/erase/lock commands, BOOTPROT, the security bit, the user row and serial number, the SmartEEPROM |
//! | [`i2s`] | `samd51.i2s` | the I2S: a transmit and a receive serializer, a slot at a time, to and from a host link |
//! | [`pac`] | `samd51.pac` | the peripheral access controller: write protection, which each block enforces on its stores, and the access-error flags |
//! | [`pcc`] | `samd51.pcc` | the parallel capture controller: data from pins or a host link packed into `RHR`, with a DMA request |
//! | [`pdec`] | `samd51.pdec` | the position decoder: quadrature, Hall and counter modes on pins or events |
//! | [`pm`] | `samd51.pm` | the power manager: sleep configuration, `SLEEPRDY` |
//! | [`port`] | `samd51.port` | the I/O pin controller: direction, output, input, pulls, multiplexing, a wire per pin, the EIC lines |
//! | [`pukcc`] | `samd51.pukcc` | the PUKCC as its ROM library: GF(p) arithmetic, ECC and ECDSA services behind a stub ROM of ours |
//! | [`qspi`] | `samd51.qspi` | the quad SPI interface: an SPI host, or a serial-memory controller with the memory window at `0x04000000`, on an SPI bus |
//! | [`ramecc`] | `samd51.ramecc` | the RAM ECC monitor, which never sees an error |
//! | [`rstc`] | `samd51.rstc` | the reset controller: `RCAUSE`, and the inputs that reset the machine |
//! | [`rtc`] | `samd51.rtc` | the RTC: 32- and 16-bit counters with compares, a clock/calendar with alarms, backup registers |
//! | [`sdhc`] | `samd51.sdhc` | the SD/MMC host controller: SD Host Controller 3.00 registers, PIO, SDMA and ADMA2, driving a `sd.card` |
//! | [`sercom`] | `samd51.sercom` | SERCOM0–5: a USART on a character port or a `link`, an SPI master or an I²C master, with DMA requests |
//! | [`supc`] | `samd51.supc` | the supply controller: BOD33, regulator and references, always ready |
//! | [`tc`] | `samd51.tc` | TC0–TC7: 8/16/32-bit counters on a generic clock, prescaler, compare match, overflow, one-shot, double buffering, waveforms, capture, events, DMA requests |
//! | [`tcc`] | `samd51.tcc` | TCC0–TCC4: single- and dual-slope waveforms, ramps and dithering, with the output matrix, dead time, swap and pattern stages, capture, events, recoverable and non-recoverable faults, DMA requests |
//! | [`trng`] | `samd51.trng` | the TRNG: a seeded word every 84 APB cycles |
//! | [`usb`] | `samd51.usb` | the USB controller in device mode: eight endpoints, descriptors in SRAM, full speed, on a USB bus |
//! | [`wdt`] | `samd51.wdt` | the watchdog: normal and window modes, early warning, the reset output |
//!
//! `docs/platforms/samd51.md` has the account of the board and what is not
//! here.
//!
//! # Sources
//!
//! * Microchip **SAM D5x/E5x Family Data Sheet**, DS60001507N, for
//!   behaviour; each module cites its chapter.
//! * Microchip's **SAMD51 device family pack** (`Microchip.SAMD51_DFP`
//!   3.10.283: `samd51a/include/component/*.h`, `instance/*.h`,
//!   `samd51j20a.h`), **Apache-2.0**, © 2026 Microchip Technology Inc. — the
//!   licence was checked in the pack's `LICENSE.txt` and in each header
//!   before it was read — for register offsets, reset values, base
//!   addresses, interrupt numbers and DMA trigger numbers. None of its code
//!   is reproduced.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1), and no
//! vendor driver source (ASF4, Harmony) was read.
//!
//! `no_std + alloc`, no `unsafe`.

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

/// The `register`/`bind`/`schemas` trio for a class whose block is built by
/// `$build(props)` and described by `$schema`.
macro_rules! glue {
    ($build:path, $schema:expr) => {
        /// Add [`CLASS`] to a registry.
        ///
        /// # Errors
        ///
        /// If the name is taken.
        pub fn register(registry: &mut crate::core::Registry) -> crate::core::error::Result<()> {
            registry.add(&CLASS)
        }

        /// Bind [`CLASS`] into the machine graph.
        ///
        /// # Errors
        ///
        /// If the class is already bound.
        pub fn bind(bindings: &mut crate::machine::Bindings) -> crate::core::error::Result<()> {
            bindings.bind(CLASS.name, |props| {
                Ok(alloc::sync::Arc::new($build(props)?))
            })
        }

        /// What the validator should know about the class.
        #[must_use]
        pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
            alloc::vec![$schema]
        }
    };
}

mod counter;
pub mod periph;

/// Declare the class modules and the three aggregators over them. One name
/// per line, so that two changes adding a block each touch different lines.
macro_rules! classes {
    ($($module:ident,)*) => {
        $(pub mod $module;)*

        /// Add every class in this module to a registry.
        ///
        /// # Errors
        ///
        /// If something already claimed one of the names.
        pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
            $($module::register(registry)?;)*
            Ok(())
        }

        /// Bind every class in this module into the machine graph.
        ///
        /// # Errors
        ///
        /// If one of the classes is already bound.
        pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
            $($module::bind(bindings)?;)*
            Ok(())
        }

        /// What the validator should know about every class here.
        #[must_use]
        pub fn schemas() -> Vec<ClassSchema> {
            let mut out = Vec::new();
            $(out.extend($module::schemas());)*
            out
        }
    };
}

classes! {
    absent,
    ac,
    adc,
    aes,
    ccl,
    clocks,
    cmcc,
    dac,
    dmac,
    dsu,
    eic,
    evsys,
    freqm,
    i2s,
    icm,
    nvmctrl,
    pac,
    pcc,
    pdec,
    pm,
    port,
    pukcc,
    qspi,
    ramecc,
    rstc,
    rtc,
    sdhc,
    sercom,
    supc,
    tc,
    tcc,
    trng,
    usb,
    wdt,
}

pub mod machines;

/// Register the SAMD51 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-samd51`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-samd51", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        sercom::migrations(c.migrations_mut())?;
        usb::migrations(c.migrations_mut())?;
        machines::register(c)?;
        Ok(())
    })
}
