//! Raspberry Pi RP2350 peripherals.
//!
//! The blocks an RP2350 is built from, as separate device classes a
//! `.machine` file places at the addresses the datasheet gives them. Nothing
//! here knows what board it is on: every address is a `map` statement.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`absent`] | `rp.absent` | a block on the die and not in this model: reads zero, ignores writes |
//! | [`coresight`] | `rp.coresight` | the trace FIFO's registers and the self-hosted debug window: they answer, and nothing is behind them |
//! | [`adc`] | `rp.adc` | the ADC: 96-cycle conversions of host-set levels, free-running pacing, the sample FIFO, its interrupt and DREQ, the temperature sensor |
//! | [`dma`] | `rp.dma` | the DMA controller: 16 channels mastering the bus, DREQ and timer pacing, chaining, the four interrupts, the CRC sniffer |
//! | [`hstx`] | `rp.hstx` | the high-speed serial transmitter: the FIFO, the command expander and its TMDS encoder, the output shifter, bit crossbar and clock generator on GPIO 12–19, DREQ, and the word stream a display consumes |
//! | [`dvi`] | `rp.dvi-sink` | not a block of the chip: a DVI monitor on the HSTX's word stream, decoding TMDS into frames |
//! | [`pwm`] | `rp.pwm` | the PWM block: 12 slices counting clk_sys through their fractional dividers, phase-correct mode, the wrap interrupts, the A/B outputs and the B input on the pins |
//! | [`alias`] | — | the atomic XOR/SET/CLR register aliases and narrow-access rules every block shares |
//! | [`clksrc`] | — | how the four clock blocks share their output rates |
//! | [`clocks`] | `rp.clocks` | the clock generators: muxes, dividers, `SELECTED`, the frequency counter; re-rates the machine's `clock` objects |
//! | [`pll`] | `rp.pll` | `PLL_SYS` / `PLL_USB`: dividers, power, `LOCK` |
//! | [`bootram`] | `rp.bootram` | the boot RAM: 1 kB of RAM with the atomic aliases, `WRITE_ONCE0/1`, the boot locks |
//! | [`otp`] | `rp.otp` | the OTP fuses: ECC and raw read aliases, page locks, critical flags, SBPI programming |
//! | [`qmi`] | `rp.qmi` | the QSPI memory interface: direct mode on an SPI bus, the XIP windows and `ATRANS`, `XIP_CTRL`, `XIP_AUX` |
//! | [`pins`] | — | one bank of pins: the pads, the function mux, the isolation latches and the GPIO interrupts, shared by the three classes below |
//! | [`pins`] | — | one bank of pins: the pads, the function mux, the isolation latches and the GPIO interrupts, shared by the three classes below and `rp.sio` |
//! | [`io_bank0`] | `rp.io-bank0` | the user GPIO bank and its pins `gpio0`…: `GPIOn_STATUS`/`CTRL`, `INTR`, `PROCn_INTE/INTF/INTS` |
//! | [`io_qspi`] | `rp.io-qspi` | the same for USB DP/DM and the six QSPI pins |
//! | [`pads`] | `rp.pads` | `PADS_BANK0` and `PADS_QSPI`: pulls, input enable, output disable, isolation |
//! | [`rcp`] | `rp.rcp` | the redundancy coprocessor (CP7) of both cores |
//! | [`dcp`] | `rp.dcp` | one core's double-precision coprocessor (CP4/CP5): the integer datapath pico-sdk's `double` arithmetic runs on |
//! | [`gpioc`] | `rp.gpioc` | the GPIO coprocessor (CP0): single-instruction access to the SIO's GPIO registers |
//! | [`resets`] | `rp.resets` | the subsystem reset controller: `RESET`, `WDSEL`, `RESET_DONE`, and one reset line per bit |
//! | [`resetin`] | — | the `reset` input a block is held in reset through, and what a held block answers |
//! | [`tickin`] | — | the `enable` input a tick consumer counts under |
//! | [`ticks`] | `rp.ticks` | the six tick generators: re-rate and gate each consumer's tick |
//! | [`timer`] | `rp.timer` | a system timer: the 64-bit microsecond counter and four alarms |
//! | [`mtime`] | `rp.mtime` | the SIO's RISC-V platform timer: `MTIME` counting its tick, a comparator and an interrupt per core |
//! | [`watchdog`] | `rp.watchdog` | the watchdog: countdown, `REASON`, and scratch that survives its reset |
//! | [`powman`] | `rp.powman` | the power manager: password-protected registers and the always-on millisecond timer |
//! | [`sha256`] | `rp.sha256` | the SHA-256 accelerator: a real compression function over software-padded blocks |
//! | [`syscfg`] | `rp.syscfg` | system configuration: sync bypass, `DBGFORCE`, `MEMPOWERDOWN`, `AUXCTRL` as storage |
//! | [`sysctl`] | `rp.accessctrl`, `rp.busctrl`, `rp.tbman`, `rp.glitch-detector` | the small system-control blocks: storage with masks, and ACCESSCTRL with its bus filters |
//! | [`psm`] | `rp.psm` | the power-on state machine: `FRCE_OFF` and `WDSEL` restart the stages they name, one output a stage |
//! | [`sysinfo`] | `rp.sysinfo` | `CHIP_ID`, `PACKAGE_SEL`, `PLATFORM`, `GITREF_RP2350` |
//! | [`trng`] | `rp.trng` | the TRNG: timed 192-bit collections from a seeded generator, `BUSY`/`VALID`/`ISR`, the interrupt |
//! | [`usb`] | `rp.usb` | the USB controller: a full-speed device on a USB bus or the host of one, its dual-port RAM, double buffering, the host's `EPX` and interrupt endpoints, suspend and every interrupt source |
//! | [`uart`] | `rp.uart` | UART0/UART1: the PL011 model (`dev::arm::pl011`) behind the bus interposer that turns alias writes into read-modify-writes, reaching its port through the pins muxed to it, and transmitting and receiving bit by bit on pins something is wired to |
//! | [`spi`] | `rp.spi` | SPI0/SPI1: a PL022 master on an SPI bus, with timed frames, GPIO or `SSPFSS` chip select and DMA requests; a bit-level waveform on observed pins, and a slave clocked by its pins |
//! | [`pio`] | `rp.pio` | PIO0–PIO2: twelve cycle-exact state machines in one lazily advanced group, their FIFOs and IRQ flags, driving and reading the pins through the function mux |
//! | [`i2c`] | `rp.i2c` | I2C0/I2C1: a DW_apb_i2c master on an I2C bus, with the command FIFO, transmit aborts and DMA requests; on observed pins the bit-level waveform, clock stretching and the slave |
//! | [`rosc`] | `rp.rosc` | the ring oscillator: divider, range, `RANDOMBIT`, `COUNT` |
//! | [`xosc`] | `rp.xosc` | the crystal oscillator: enable, startup delay, `STABLE`, `COUNT` |
//! | [`sio`] | `rp.sio` | the single-cycle IO block: `CPUID`, the GPIO registers, the inter-core mailboxes, spinlocks, doorbells and interpolators |
//!
//! # Sources
//!
//! * The **RP2350 datasheet** (Raspberry Pi Ltd, build 2025) for behaviour;
//!   each module cites its section.
//! * **pico-sdk** (BSD-3-Clause), `src/rp2350/hardware_regs`, for register
//!   offsets, field masks and reset values.
//! * **pico-bootrom-rp2350** (BSD-3-Clause) for what the boot ROM requires of
//!   each block. None of its code is reproduced.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).
//!
//! `no_std + alloc`, no `unsafe`, no dependencies. The feature pulls
//! `dev-arm` for the one block that is not Raspberry Pi's own design: the
//! UARTs are PL011s, and [`uart`] wraps that model rather than copying it.
//! `no_std + alloc`, no `unsafe`, no dependencies. [`qmi`] and [`spi`] are
//! masters on [`crate::bus::spi`] and [`i2c`] on [`crate::bus::i2c`], which is
//! why the feature brings `bus-spi` and `bus-i2c`; [`usb`] is a device on
//! [`crate::bus::usb`], or its host, which is why it brings `bus-usb`.

pub mod alias;
pub mod clksrc;
pub mod pins;
pub mod resetin;
pub mod tickin;
pub mod xipcache;

#[cfg(all(test, feature = "std", feature = "machine-rp2350a"))]
mod regsweep;

// The RCP and DCP driven by two Armv8-M cores (`docs/split/design.md` §2.5).
#[cfg(all(test, feature = "cpu-arm-v8m"))]
mod coproc_tests;

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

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
    adc,
    coresight,
    dma,
    dvi,
    hstx,
    pwm,
    powman,
    bootram,
    otp,
    qmi,
    io_bank0,
    io_qspi,
    pads,
    rcp,
    dcp,
    gpioc,
    resets,
    ticks,
    timer,
    mtime,
    watchdog,
    sha256,
    syscfg,
    sysctl,
    psm,
    sysinfo,
    trng,
    uart,
    usb,
    spi,
    i2c,
    pio,
    clocks,
    pll,
    rosc,
    xosc,
    sio,
}

/// What every block's snapshot test does: save `saved`, load it into
/// `restored`. The caller then compares the two.
#[cfg(test)]
pub(crate) fn round_trip(
    saved: &dyn crate::core::device::Device,
    restored: &dyn crate::core::device::Device,
) {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let class = saved.class();
    let mut shape = MachineShape::new();
    shape.add_device("dev", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dev", class.name, class.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    restored.after_load();
}

pub mod machines;

/// Register the RP2350 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-rp2`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-rp2", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        #[cfg(any(
            feature = "dev-ssd1306",
            feature = "dev-ssd16xx",
            feature = "dev-st77xx",
            feature = "dev-uc81xx"
        ))]
        c.add_display_hook(dvi::DISPLAY_HOOK);
        machines::register(c)?;
        Ok(())
    })
}
