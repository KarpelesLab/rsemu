//! `nordic.npm1300`: a Nordic nPM1300 power-management IC on I²C, as its host
//! sees it.
//!
//! A single-cell PMIC: a linear charger with power-path management, two buck
//! regulators, two load switches that double as LDOs, three LED drivers, five
//! GPIOs, a 10-bit system-monitor ADC, a timer that serves as boot monitor,
//! watchdog and wake-up timer, a power-fail comparator, and Ship and Hibernate
//! modes that cut the battery off from the system. A charger-aware driver
//! talks to it first thing at start-up — reads the charger and VBUS status,
//! asks the ADC for the battery voltage, current and temperature, enables its
//! interrupts and routes them to a GPIO — and a board that finds nothing at
//! `0x6B` takes it as having no power.
//!
//! The battery here is **given**, not simulated: its voltage, its temperature
//! and the load current are properties, the board or a test may change the
//! voltage and VBUS while running ([`Npm1300::set_battery_mv`],
//! [`Npm1300::set_vbus`]), and nothing charges or drains on its own.
//!
//! # The bus
//!
//! Seven-bit address `110 1011`, `0x6B` (PS §7.6). Registers have a 16-bit
//! address — the high byte the instance's base, the low byte the offset in it
//! — and 8-bit data. A write is the two address bytes, high first, then the
//! data; a read is the two address bytes, a repeated start and the data
//! (Figures 51 and 52). The figures show one data byte; this model moves the
//! address on by one after every data byte, read or written, carrying from the
//! offset into the base, so a burst reads or writes consecutive registers
//! (the PS does not say: this is the model's reading). An address no instance
//! has reads zero and drops writes. While the part is in Ship or Hibernate
//! mode, or power-cycling, `VDDIO` is off (§7.6, "Interface supply") and it
//! does not acknowledge its address.
//!
//! The part has **no identity register**: a driver knows it by its answer.
//!
//! # Registers
//!
//! | Base | Instance | Here |
//! | --- | --- | --- |
//! | `00` | `MAIN` | `TASKSWRESET` (`01`); the eight event groups, each four registers — events set, clear, interrupt-enable set, clear — at `02` (ADC), `06`, `0A`, `0E` (charger), `12` (`SHPHLD` and watchdog), `16`, `1A` (VBUS) and `22` (GPIO). The set and clear registers of a pair both read the current value; writing one sets or clears (§7.7) |
//! | `02` | `VBUSIN` | current limits and suspend as storage; `USBCDETECTSTATUS` (`05`) and `VBUSINSTATUS` (`07`) from the supply |
//! | `03` | `CHARGER` | enable and disable set/clear pairs, current, voltage and NTC/die thresholds as storage, `BCHGCHARGESTATUS` (`34`) from the charge phase — see *Charging* — and the error registers, which stay zero |
//! | `04` | `BUCK` | enable and forced-PWM tasks, voltages and GPIO controls as storage, `BUCKnVOUTSTATUS` (`10`, `11`) and `BUCKSTATUS` (`34`) from them |
//! | `05` | `ADC` | the tasks, configuration and results — see *ADC* |
//! | `06` | `GPIOS` | modes and pin options as storage; `GPIOSTATUS` (`1E`) from the modes — see *Pins* |
//! | `07` | `TIMER` | storage; `TIMERTARGETSTROBE` latches the 24-bit target and sets `TIMERSTATUS` bit 1. Only the Hibernate wake-up runs |
//! | `08` | `LDSW` | enable tasks, configuration as storage, `LDSWSTATUS` (`04`) from them |
//! | `09` | `POF` | `POFCONFIG`, storage |
//! | `0A` | `LEDDRV` | modes as storage, `SET`/`CLR` tasks |
//! | `0B` | `SHIP` | the Ship and Hibernate tasks — see *Ship and Hibernate* — `SHPHLDCONFIG` with its strobe, `SHPHLDSTATUS` from the `shphld` pin, `LPRESETCONFIG` |
//! | `0E` | `ERRLOG` | `TASKCLRERRLOG`; `SCRATCH0`/`SCRATCH1`, kept across every reset but a power-on; `RSTCAUSE` and the charger error log, set by the model's own resets and cleared only by `TASKCLRERRLOG` |
//!
//! Tasks read zero. Read-only registers drop writes. Reserved bits read zero.
//! Reset values are the PS's.
//!
//! # ADC
//!
//! Each measurement takes `tCONV`, 250 µs (Table 28); a burst VBAT takes four.
//! Requests run one at a time, the next in the PS's priority order (VBAT,
//! battery temperature, IBAT, die temperature, VSYS, VBUS, §7.1); a request
//! for a measurement that is already running or waiting is lost, as §7.1.1's
//! note says. When one finishes its result is written and its event in
//! `EVENTSADCSET` is raised. Results are 10 bits, the high eight in the
//! `RESULTMSB` register and the low two in `ADCGP0RESULTLSBS` (VBAT 1:0, NTC
//! 3:2, die temperature 5:4, VSYS 7:6) or `ADCGP1RESULTLSBS` (burst VBAT0–3 at
//! 1:0 to 7:6; IBAT shares VBAT2's place and VBUS VBAT3's, Table 27).
//!
//! | Measurement | Code |
//! | --- | --- |
//! | VBAT, VSYS, VBUS | `V × 1023 / VFS`, with `VFS` 5.0, 6.375 and 7.5 V (Table 28) |
//! | battery temperature | `1024 × R / (R + R0)`, `R / R0 = e^(β (1/T − 1/T0))`, `T0` 298.15 K: the inverse of §7.1.4's equation. `1023` with no thermistor selected (`ADCNTCRSEL` 0) |
//! | die temperature | `(394.67 − T) / 0.7926`, `T` in °C (§7.1.4) |
//! | IBAT | the current over the full scale, `× 1023`: the discharge limit × 1.12 on the battery, the charge current setting × 1.25 while charging (§7.1.8) |
//!
//! `ADCIBATMEASEN` queues an IBAT after every VBAT, and `EVENTADCIBATRDY`
//! follows when both are in (§7.1.8); `ADCIBATMEASSTATUS` is written with
//! each IBAT result. `TASKDELAYEDVBATMEASURE` requests a VBAT `4 + 2 ×
//! ADCDELTIMCONF` ms later (§7.1.10), and `ADCCONFIG` bit 0 one every 1024 ms
//! (§7.1.2). The automatic battery- and die-temperature measurements while
//! charging are not run: `ADCAUTOTIMCONF` is storage.
//!
//! The PS's equations are images in the published text; the VBAT/VSYS/VBUS
//! and IBAT scale is the conventional `/1023`. The die-temperature constants
//! and the `1024` of the thermistor equation are Nordic's own driver's (the
//! Apache-2.0 Zephyr `npm13xx_charger.c`, citing PS §7.1.4); they agree with
//! the PS's reset thresholds — for a β 3380 thermistor `NTCCOOL`, `NTCWARM`
//! and `NTCHOT` come out at 10, 45 and 60 °C and `NTCCOLD` at 1 °C, and
//! `DIETEMPSTOP` `0x168` is 110 °C.
//!
//! # Charging
//!
//! With VBUS present, a battery present and `BCHGENABLESET` bit 0 set, the
//! charger is in **trickle** below `VTRICKLE_FAST` (2.9 V, or 2.5 V by
//! `BCHGVTRICKLESEL`), **constant current** below the termination voltage
//! (`BCHGVTERM`), and **completed** at or above it (§6.2.1); otherwise it is
//! idle. `BCHGCHARGESTATUS` shows the phase (bits 2, 3 and 1) with bit 0 for
//! the battery, and entering a phase raises its `EVENTSBCHARGER1SET` event.
//! The constant-voltage phase, recharge, the NTC regions and every error are
//! not modelled; the battery does not change by being charged.
//!
//! # Pins
//!
//! `gpio0`–`gpio4` are output ports, driven while the pin's `GPIOMODE` is an
//! output: **interrupt** (5) high while any event is set whose interrupt is
//! enabled, reset (6) high (never asserted), power-fail warning (7) at its
//! inactive level by `POFCONFIG` bit 1, and the driven-high and driven-low
//! modes (8, 9). The PS does not give the interrupt output's polarity; it is
//! read here as active high, the level Nordic's driver configures its host
//! input for. Input modes drive nothing; `GPIOSTATUS` reads an input as its
//! pull, up only when the pull-up is on and the pull-down off (§6.6). While
//! the part is off every pin is low.
//!
//! `buck1`, `buck2`, `ldsw1` and `ldsw2` are output ports high while that
//! output is on — the board's rails. `ship` is high while the part is in Ship
//! or Hibernate mode: the power-off a board wires to whatever it supplies.
//! `shphld` is an input, the `SHPHLD` button, active low.
//!
//! # Buck start-up
//!
//! A buck's start-up voltage is set by a resistor on `VSET1`/`VSET2`, sampled
//! at power-on; one to ground keeps it off (§6.3.2). The `buck1-mv` and
//! `buck2-mv` properties stand for those resistors and must be one of the
//! table's voltages, `0` for off. Until `BUCKSWCTRLSEL` hands a buck to its
//! register, `BUCKnVOUTSTATUS` reads the `VSET` voltage.
//!
//! # Ship and Hibernate
//!
//! `TASKENTERSHIPMODE` and `TASKENTERHIBERNATE` take effect at once without
//! VBUS; with VBUS present the PS has the host wait for it to go (§7.4), and
//! here the request waits for [`Npm1300::set_vbus`]`(false)`. In either mode
//! every output is off and `ship` is high. Either ends when VBUS arrives, when
//! `shphld` is held low for `tshipToActive` (`SHPHLDCONFIG` as last strobed,
//! default 96 ms), or — Hibernate only — when the timer's latched target has
//! run out at its prescaler (16 or 2 ms a count, §7.3). The part then resets
//! internally with `RSTCAUSE` bit 0 set.
//!
//! `TASKSWRESET` power-cycles the part: every output off for `tPWRDN`, 100 ms,
//! then an internal reset with `RSTCAUSE` bit 6 (§7.3.2, §7.5). An internal
//! reset puts every register at its reset value except `SCRATCH0`,
//! `SCRATCH1` and the error log; the bucks come back by `VSET`. A machine's
//! warm reset does not touch the part — it is the board's power, not on its
//! host's rail; a cold one is its power-on reset.
//!
//! **The scheduler owns the time** (`CLAUDE.md`): the part is lazily advanced
//! (`ROADMAP.md` §4.2) in a clock domain of `clock-hz` (default 1 MHz) and has
//! an event only while a conversion, a delayed or automatic measurement, a
//! power cycle, a Hibernate wake-up or a held `SHPHLD` is pending.
//!
//! # Not modelled
//!
//! The watchdog, boot monitor and general-purpose timer (`TIMER` is storage
//! but for the Hibernate wake-up), the long-press reset, GPIO inputs and their
//! events, BUCK and LOADSW control from GPIOs, the LED outputs, the VBUS
//! current limiter, thermal regulation, the power-fail comparator itself and
//! every fault. A board raises an event the model has no source for with
//! [`Npm1300::raise_event`].
//!
//! # Sources
//!
//! Nordic Semiconductor, *nPM1300 Product Specification* v1.3 (4490_483,
//! 2026-03-02): §6.1.8 (VBUSIN), §6.2 (CHARGER: §6.2.1 the charging cycle,
//! §6.2.3 `ICHG` = 4 × MSB + 2 × LSB mA, Table 15 the discharge limits,
//! §6.2.13 registers), §6.3 (BUCK: §6.3.2 the `VSET` tables), §6.4 (LOADSW),
//! §6.5 (LEDDRV), §6.6 (GPIO), §7.1 (System Monitor, Tables 26–28), §7.2
//! (POF), §7.3 (TIMER), §7.4 (Ship and Hibernate), §7.5 (RESET), §7.6 (TWI),
//! §7.7 (MAIN event registers), §7.8 (ERRLOG). The constants named under
//! *ADC* and the interrupt polarity are cross-checked against Nordic's
//! Apache-2.0 Zephyr drivers (`mfd_npm13xx.c`, `npm13xx_charger.c`,
//! Copyright (c) 2023 Nordic Semiconductor ASA); no code was taken from them,
//! and no GPL source and no emulator was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "nordic.npm1300";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The seven-bit address, `110 1011` (PS §7.6).
pub const DEFAULT_ADDRESS: u8 = 0x6b;

/// The `SHPHLD` button input, active low.
pub const SHPHLD_PIN: &str = "shphld";

/// The output that is high while the part is in Ship or Hibernate mode.
pub const SHIP_PIN: &str = "ship";

/// The GPIO output ports, in pin order.
pub const GPIO_PINS: [&str; 5] = ["gpio0", "gpio1", "gpio2", "gpio3", "gpio4"];

/// The rail output ports: `buck1`, `buck2`, `ldsw1`, `ldsw2`.
pub const RAIL_PINS: [&str; 4] = ["buck1", "buck2", "ldsw1", "ldsw2"];

/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

/// The register map: instance bases and the full 16-bit addresses this model
/// gives behaviour, by the PS's names.
pub mod reg {
    /// `MAIN`: events and interrupts.
    pub const MAIN: u8 = 0x00;
    /// `VBUSIN`: the VBUS input.
    pub const VBUSIN: u8 = 0x02;
    /// `BCHARGER`: the charger.
    pub const CHARGER: u8 = 0x03;
    /// `BUCK`: the buck regulators.
    pub const BUCK: u8 = 0x04;
    /// `ADC`: the system monitor.
    pub const ADC: u8 = 0x05;
    /// `GPIOS`.
    pub const GPIOS: u8 = 0x06;
    /// `TIMER`.
    pub const TIMER: u8 = 0x07;
    /// `LDSW`: the load switches.
    pub const LDSW: u8 = 0x08;
    /// `POF`: the power-fail comparator.
    pub const POF: u8 = 0x09;
    /// `LEDDRV`: the LED drivers.
    pub const LEDDRV: u8 = 0x0a;
    /// `SHIP`: Ship and Hibernate.
    pub const SHIP: u8 = 0x0b;
    /// `ERRLOG`: reset cause and scratch.
    pub const ERRLOG: u8 = 0x0e;

    /// `TASKSWRESET`.
    pub const TASKSWRESET: u16 = 0x0001;
    /// `EVENTSADCSET`; `CLR`, `INTENSET` and `INTENCLR` follow it.
    pub const EVENTSADCSET: u16 = 0x0002;
    /// `EVENTSBCHARGER0SET`.
    pub const EVENTSBCHARGER0SET: u16 = 0x0006;
    /// `EVENTSBCHARGER1SET`.
    pub const EVENTSBCHARGER1SET: u16 = 0x000a;
    /// `EVENTSBCHARGER2SET`.
    pub const EVENTSBCHARGER2SET: u16 = 0x000e;
    /// `EVENTSSHPHLDSET`.
    pub const EVENTSSHPHLDSET: u16 = 0x0012;
    /// `EVENTSVBUSIN0SET`.
    pub const EVENTSVBUSIN0SET: u16 = 0x0016;
    /// `EVENTSVBUSIN1SET`.
    pub const EVENTSVBUSIN1SET: u16 = 0x001a;
    /// `EVENTSGPIOSET`.
    pub const EVENTSGPIOSET: u16 = 0x0022;

    /// `USBCDETECTSTATUS`.
    pub const USBCDETECTSTATUS: u16 = 0x0205;
    /// `VBUSINSTATUS`.
    pub const VBUSINSTATUS: u16 = 0x0207;

    /// `BCHGENABLESET`.
    pub const BCHGENABLESET: u16 = 0x0304;
    /// `BCHGENABLECLR`.
    pub const BCHGENABLECLR: u16 = 0x0305;
    /// `BCHGISETMSB`.
    pub const BCHGISETMSB: u16 = 0x0308;
    /// `BCHGVTERM`.
    pub const BCHGVTERM: u16 = 0x030c;
    /// `BCHGCHARGESTATUS`.
    pub const BCHGCHARGESTATUS: u16 = 0x0334;

    /// `BUCK1ENASET`.
    pub const BUCK1ENASET: u16 = 0x0400;
    /// `BUCK1ENACLR`.
    pub const BUCK1ENACLR: u16 = 0x0401;
    /// `BUCK2ENASET`.
    pub const BUCK2ENASET: u16 = 0x0402;
    /// `BUCK2ENACLR`.
    pub const BUCK2ENACLR: u16 = 0x0403;
    /// `BUCK1NORMVOUT`.
    pub const BUCK1NORMVOUT: u16 = 0x0408;
    /// `BUCKSWCTRLSEL`.
    pub const BUCKSWCTRLSEL: u16 = 0x040f;
    /// `BUCK1VOUTSTATUS`.
    pub const BUCK1VOUTSTATUS: u16 = 0x0410;
    /// `BUCKSTATUS`.
    pub const BUCKSTATUS: u16 = 0x0434;

    /// `TASKVBATMEASURE`.
    pub const TASKVBATMEASURE: u16 = 0x0500;
    /// `TASKNTCMEASURE`.
    pub const TASKNTCMEASURE: u16 = 0x0501;
    /// `TASKTEMPMEASURE`.
    pub const TASKTEMPMEASURE: u16 = 0x0502;
    /// `TASKVSYSMEASURE`.
    pub const TASKVSYSMEASURE: u16 = 0x0503;
    /// `TASKIBATMEASURE`.
    pub const TASKIBATMEASURE: u16 = 0x0506;
    /// `TASKVBUS7MEASURE`.
    pub const TASKVBUS7MEASURE: u16 = 0x0507;
    /// `TASKDELAYEDVBATMEASURE`.
    pub const TASKDELAYEDVBATMEASURE: u16 = 0x0508;
    /// `ADCCONFIG`.
    pub const ADCCONFIG: u16 = 0x0509;
    /// `ADCNTCRSEL`.
    pub const ADCNTCRSEL: u16 = 0x050a;
    /// `ADCDELTIMCONF`.
    pub const ADCDELTIMCONF: u16 = 0x050d;
    /// `ADCIBATMEASSTATUS`.
    pub const ADCIBATMEASSTATUS: u16 = 0x0510;
    /// `ADCVBATRESULTMSB`.
    pub const ADCVBATRESULTMSB: u16 = 0x0511;
    /// `ADCNTCRESULTMSB`.
    pub const ADCNTCRESULTMSB: u16 = 0x0512;
    /// `ADCTEMPRESULTMSB`.
    pub const ADCTEMPRESULTMSB: u16 = 0x0513;
    /// `ADCVSYSRESULTMSB`.
    pub const ADCVSYSRESULTMSB: u16 = 0x0514;
    /// `ADCGP0RESULTLSBS`.
    pub const ADCGP0RESULTLSBS: u16 = 0x0515;
    /// `ADCVBAT0RESULTMSB`.
    pub const ADCVBAT0RESULTMSB: u16 = 0x0516;
    /// `ADCVBAT2RESULTMSB`, also IBAT's.
    pub const ADCVBAT2RESULTMSB: u16 = 0x0518;
    /// `ADCVBAT3RESULTMSB`, also VBUS's.
    pub const ADCVBAT3RESULTMSB: u16 = 0x0519;
    /// `ADCGP1RESULTLSBS`.
    pub const ADCGP1RESULTLSBS: u16 = 0x051a;
    /// `ADCIBATMEASEN`.
    pub const ADCIBATMEASEN: u16 = 0x0524;

    /// `GPIOMODE[0]`; the other four follow it.
    pub const GPIOMODE0: u16 = 0x0600;
    /// `GPIOSTATUS`.
    pub const GPIOSTATUS: u16 = 0x061e;

    /// `TIMERTARGETSTROBE`.
    pub const TIMERTARGETSTROBE: u16 = 0x0703;
    /// `TIMERCONFIG`.
    pub const TIMERCONFIG: u16 = 0x0705;
    /// `TIMERSTATUS`.
    pub const TIMERSTATUS: u16 = 0x0706;
    /// `TIMERHIBYTE`; `MID` and `LO` follow it.
    pub const TIMERHIBYTE: u16 = 0x0708;

    /// `TASKLDSW1SET`.
    pub const TASKLDSW1SET: u16 = 0x0800;
    /// `LDSWSTATUS`.
    pub const LDSWSTATUS: u16 = 0x0804;

    /// `POFCONFIG`.
    pub const POFCONFIG: u16 = 0x0900;

    /// `TASKENTERHIBERNATE`.
    pub const TASKENTERHIBERNATE: u16 = 0x0b00;
    /// `TASKSHPHLDCFGSTROBE`.
    pub const TASKSHPHLDCFGSTROBE: u16 = 0x0b01;
    /// `TASKENTERSHIPMODE`.
    pub const TASKENTERSHIPMODE: u16 = 0x0b02;
    /// `SHPHLDCONFIG`.
    pub const SHPHLDCONFIG: u16 = 0x0b04;
    /// `SHPHLDSTATUS`.
    pub const SHPHLDSTATUS: u16 = 0x0b05;

    /// `TASKCLRERRLOG`.
    pub const TASKCLRERRLOG: u16 = 0x0e00;
    /// `SCRATCH0`.
    pub const SCRATCH0: u16 = 0x0e01;
    /// `RSTCAUSE`.
    pub const RSTCAUSE: u16 = 0x0e03;
}

/// The eight `MAIN` event groups, by index into [`Npm1300::raise_event`].
pub mod group {
    /// ADC measurements done.
    pub const ADC: usize = 0;
    /// Battery temperature regions and die temperature.
    pub const BCHARGER0: usize = 1;
    /// Charger phases.
    pub const BCHARGER1: usize = 2;
    /// Battery events.
    pub const BCHARGER2: usize = 3;
    /// `SHPHLD` and the watchdog.
    pub const SHPHLD: usize = 4;
    /// VBUS.
    pub const VBUSIN0: usize = 5;
    /// Thermal and charger detection.
    pub const VBUSIN1: usize = 6;
    /// GPIO edges.
    pub const GPIO: usize = 7;
}

/// The groups' set-register offsets in `MAIN` (§7.7.1).
const GROUP_BASE: [u8; 8] = [0x02, 0x06, 0x0a, 0x0e, 0x12, 0x16, 0x1a, 0x22];

/// The bits each group defines.
const GROUP_MASK: [u8; 8] = [0xff, 0x3f, 0x3f, 0x07, 0x0f, 0x3f, 0x3f, 0x1f];

/// `EVENTSADCSET`'s bits.
pub mod adc_event {
    /// VBAT done.
    pub const VBAT: u8 = 1 << 0;
    /// Battery temperature done.
    pub const NTC: u8 = 1 << 1;
    /// Die temperature done.
    pub const TEMP: u8 = 1 << 2;
    /// VSYS done.
    pub const VSYS: u8 = 1 << 3;
    /// IBAT done (after its VBAT).
    pub const IBAT: u8 = 1 << 6;
    /// VBUS done.
    pub const VBUS: u8 = 1 << 7;
}

/// `EVENTSBCHARGER1SET`'s bits.
pub mod charger_event {
    /// Trickle charge started.
    pub const TRICKLE: u8 = 1 << 1;
    /// Constant-current charge started.
    pub const CC: u8 = 1 << 2;
    /// Charging completed.
    pub const COMPLETED: u8 = 1 << 4;
}

/// `EVENTSSHPHLDSET`'s bits.
pub mod shphld_event {
    /// The button went down.
    pub const PRESS: u8 = 1 << 0;
    /// The button came up.
    pub const RELEASE: u8 = 1 << 1;
}

/// `EVENTSVBUSIN0SET`'s bits.
pub mod vbus_event {
    /// VBUS arrived.
    pub const DETECTED: u8 = 1 << 0;
    /// VBUS went.
    pub const REMOVED: u8 = 1 << 1;
}

/// `RSTCAUSE`'s bits.
pub mod rst_cause {
    /// Ship or Hibernate mode exited.
    pub const SHIPMODEEXIT: u8 = 1 << 0;
    /// `TASKSWRESET`.
    pub const SWRESET: u8 = 1 << 6;
}

/// `BCHGCHARGESTATUS`'s phase bits.
mod phase {
    pub(super) const BATTERY: u8 = 1 << 0;
    pub(super) const COMPLETED: u8 = 1 << 1;
    pub(super) const TRICKLE: u8 = 1 << 2;
    pub(super) const CC: u8 = 1 << 3;
}

/// The power-on values that are not zero (the PS's register sections).
const RESET: &[(u16, u8)] = &[
    (0x0201, 0x01), // VBUSINILIM0: 100 mA
    (0x0202, 0x01), // VBUSINILIMSTARTUP
    (0x0308, 0x08), // BCHGISETMSB: 32 mA
    (0x030a, 0xcf), // BCHGISETDISCHARGEMSB
    (0x030b, 0x01), // BCHGISETDISCHARGELSB: 1 A
    (0x030c, 0x02), // BCHGVTERM: 3.60 V
    (0x030d, 0x02), // BCHGVTERMR
    (0x0310, 0xbb), // NTCCOLD
    (0x0311, 0x01),
    (0x0312, 0xa4), // NTCCOOL
    (0x0313, 0x02),
    (0x0314, 0x54), // NTCWARM
    (0x0315, 0x01),
    (0x0316, 0x3b), // NTCHOT
    (0x0317, 0x01),
    (0x0318, 0x5a), // DIETEMPSTOP
    (0x031a, 0x5d), // DIETEMPRESUME
    (0x0408, 0x02), // BUCK1NORMVOUT: 1.2 V
    (0x0409, 0x02), // BUCK1RETVOUT
    (0x040a, 0x08), // BUCK2NORMVOUT: 1.8 V
    (0x040b, 0x08), // BUCK2RETVOUT
    (0x050a, 0x01), // ADCNTCRSEL: 10 kΩ
    (0x050b, 0x03), // ADCAUTOTIMCONF
    (0x060f, 0x01), // GPIOPDEN[0]-[4]: pulled down
    (0x0610, 0x01),
    (0x0611, 0x01),
    (0x0612, 0x01),
    (0x0613, 0x01),
    (0x0a01, 0x01), // LEDDRV1MODESEL: charging
    (0x0a02, 0x02), // LEDDRV2MODESEL: host
    (0x0b04, 0x03), // SHPHLDCONFIG: 96 ms
];

/// The register file's size: sixteen instances of 256.
const REGS: usize = 0x1000;

/// The `VSET1` start-up voltages, mV (§6.3.2), `0` for off.
const VSET1_MV: [u32; 9] = [0, 1000, 1200, 1500, 1800, 2000, 2200, 2500, 2700];

/// The `VSET2` start-up voltages, mV.
const VSET2_MV: [u32; 9] = [0, 1800, 2000, 2200, 2400, 2500, 2700, 3000, 3300];

/// `SHPHLDTIM`'s hold times, ms (§7.4.2).
const SHPHLD_MS: [u64; 8] = [16, 32, 64, 96, 304, 608, 1008, 3008];

/// `BCHGVTERM`'s voltages, mV (§6.2.13.12); 14 and 15 read as 4.45 V.
const VTERM_MV: [u32; 16] = [
    3500, 3550, 3600, 3650, 4000, 4050, 4100, 4150, 4200, 4250, 4300, 4350, 4400, 4450, 4450, 4450,
];

/// The ADC's measurements, in the PS's priority order (§7.1): the index is
/// the bit in `pending`.
mod chan {
    pub(super) const VBAT: u8 = 0;
    pub(super) const NTC: u8 = 1;
    pub(super) const IBAT: u8 = 2;
    pub(super) const TEMP: u8 = 3;
    pub(super) const VSYS: u8 = 4;
    pub(super) const VBUS: u8 = 5;
    /// No conversion running.
    pub(super) const IDLE: u8 = 0xff;
}

/// What the part is doing.
mod mode {
    /// Running.
    pub(super) const ON: u8 = 0;
    /// Ship mode: off until `SHPHLD` or VBUS.
    pub(super) const SHIP: u8 = 1;
    /// Hibernate: Ship mode with the wake-up timer.
    pub(super) const HIBERNATE: u8 = 2;
    /// A power cycle's `tPWRDN`.
    pub(super) const CYCLE: u8 = 3;
}

/// What the board says the battery and supplies are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Supply {
    battery_mv: u32,
    battery_present: bool,
    /// Milli-degrees Celsius.
    battery_temp: i32,
    beta: u32,
    /// Milli-degrees Celsius.
    die_temp: i32,
    load_ma: u32,
    vbus: bool,
    vbus_mv: u32,
    /// `None`: VBUS's when present, else the battery's.
    vsys_mv: Option<u32>,
    /// `USBCDETECTSTATUS`'s CC1 code while VBUS is present.
    cc: u8,
}

impl Default for Supply {
    fn default() -> Supply {
        Supply {
            battery_mv: 3800,
            battery_present: true,
            battery_temp: 25_000,
            beta: 3380,
            die_temp: 25_000,
            load_ma: 50,
            vbus: false,
            vbus_mv: 5000,
            vsys_mv: None,
            cc: 1,
        }
    }
}

/// The construction-time facts.
#[derive(Debug, Clone, Copy)]
struct Config {
    address: u8,
    /// The `VSET` start-up voltages, mV, 0 for off.
    vset_mv: [u32; 2],
    supply: Supply,
    /// Ticks per second.
    hz: u64,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            address: DEFAULT_ADDRESS,
            vset_mv: [1800, 3300],
            supply: Supply::default(),
            hz: 1_000_000,
        }
    }
}

impl Config {
    /// `us` microseconds in ticks, at least one.
    fn ticks_us(&self, us: u64) -> u64 {
        ((u128::from(self.hz) * u128::from(us) / 1_000_000) as u64).max(1)
    }

    fn ticks_ms(&self, ms: u64) -> u64 {
        self.ticks_us(ms.saturating_mul(1000))
    }
}

/// `x` as a 10-bit ADC code: `x × 1023 / full`, rounded, clamped.
fn code(x: u64, full: u64) -> u16 {
    if full == 0 {
        return 0;
    }
    ((x * 1023 + full / 2) / full).min(1023) as u16
}

/// One in Q32.
const Q32: i128 = 1 << 32;

/// `ln 2` in Q32.
const LN2_Q32: i128 = 2_977_044_472;

/// `e^x`, both in Q32, for the modest exponents a thermistor needs: range
/// reduction by `ln 2` and a Taylor series for the remainder. Integer only,
/// so it is the same on every host.
fn exp_q32(x: i128) -> i128 {
    let n = (x + LN2_Q32 / 2).div_euclid(LN2_Q32).clamp(-60, 60);
    let r = x - n * LN2_Q32;
    let mut term = Q32;
    let mut sum = Q32;
    for k in 1..16 {
        term = term * r / (k * Q32);
        sum += term;
    }
    if n >= 0 { sum << n } else { sum >> (-n) }
}

/// The battery-temperature code for a thermistor at `temp` m°C with `beta`:
/// `1024 × R / (R + R0)`, `R / R0 = e^(β (1/T − 1/T0))`.
fn ntc_code(temp: i32, beta: u32) -> u16 {
    let t_mk = i128::from(temp) + 273_150;
    if t_mk <= 0 {
        return 1023;
    }
    let inv = |mk: i128| 1000 * Q32 / mk;
    let x = i128::from(beta) * (inv(t_mk) - inv(298_150));
    let e = exp_q32(x);
    (1024 * e / (Q32 + e)).clamp(0, 1023) as u16
}

/// The die-temperature code for `temp` m°C: `(394.67 − T) / 0.7926`.
fn die_code(temp: i32) -> u16 {
    let k = ((394_670 - i64::from(temp)) * 5000 + 1_981_500).div_euclid(3_963_000);
    k.clamp(0, 1023) as u16
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u8>,
    /// The register address a data byte goes to.
    ptr: u16,
    /// How many address bytes of the current write have arrived (2: data).
    addr_bytes: u8,
    buck_on: [bool; 2],
    pwm: [bool; 2],
    ldsw_on: [bool; 2],
    leds: u8,
    /// The charge phase: `phase::*` bits but the battery's.
    phase: u8,
    /// The conversion running, `chan::IDLE` for none.
    busy: u8,
    /// Burst VBAT conversions still to run, this one included.
    burst: u8,
    busy_until: u64,
    /// Requested measurements, one bit a `chan`.
    pending: u8,
    delayed_at: u64,
    auto_at: u64,
    mode: u8,
    /// When the power cycle ends or Hibernate wakes.
    mode_until: u64,
    /// A Ship (`SHIP`) or Hibernate request waiting for VBUS to go, else 0.
    ship_pending: u8,
    /// `SHPHLD` held low.
    shphld_low: bool,
    /// When a held `SHPHLD` wakes the part.
    shphld_at: u64,
    /// `SHPHLDCONFIG` as last strobed.
    shphld_tim: u8,
    /// The timer target as last strobed.
    timer_target: u32,
    /// The `VSET` voltages' `VOUT` codes: configuration, not saved.
    vset_code: [u8; 2],
    supply: Supply,
    ticks: u64,
}

impl State {
    fn new(cfg: &Config) -> State {
        let mut s = State {
            regs: vec![0; REGS],
            ptr: 0,
            addr_bytes: 0,
            buck_on: [false; 2],
            pwm: [false; 2],
            ldsw_on: [false; 2],
            leds: 0,
            phase: 0,
            busy: chan::IDLE,
            burst: 0,
            busy_until: NO_EVENT,
            pending: 0,
            delayed_at: NO_EVENT,
            auto_at: NO_EVENT,
            mode: mode::ON,
            mode_until: NO_EVENT,
            ship_pending: 0,
            shphld_low: false,
            shphld_at: NO_EVENT,
            shphld_tim: 3,
            timer_target: 0,
            vset_code: [0; 2],
            supply: cfg.supply,
            ticks: 0,
        };
        s.power_up(cfg);
        s
    }

    fn r(&self, a: u16) -> u8 {
        self.regs[usize::from(a)]
    }

    fn set(&mut self, a: u16, v: u8) {
        self.regs[usize::from(a)] = v;
    }

    /// Every register to its reset value and the bucks to their `VSET`
    /// voltages; the supply, the clock and the pin stay.
    fn power_up(&mut self, cfg: &Config) {
        self.regs.iter_mut().for_each(|b| *b = 0);
        for &(a, v) in RESET {
            self.set(a, v);
        }
        self.ptr = 0;
        self.addr_bytes = 0;
        self.vset_code = cfg.vset_mv.map(|mv| {
            if mv >= 1000 {
                ((mv - 1000) / 100) as u8
            } else {
                0
            }
        });
        self.buck_on = [cfg.vset_mv[0] != 0, cfg.vset_mv[1] != 0];
        self.pwm = [false; 2];
        self.ldsw_on = [false; 2];
        self.leds = 0;
        self.busy = chan::IDLE;
        self.burst = 0;
        self.busy_until = NO_EVENT;
        self.pending = 0;
        self.delayed_at = NO_EVENT;
        self.auto_at = NO_EVENT;
        self.mode = mode::ON;
        self.mode_until = NO_EVENT;
        self.ship_pending = 0;
        self.shphld_at = NO_EVENT;
        self.shphld_tim = 3;
        self.timer_target = 0;
        self.phase = self.charge_phase();
    }

    /// An internal reset: as power-up, keeping the scratch registers and the
    /// error log, then `cause` in `RSTCAUSE`.
    fn internal_reset(&mut self, cfg: &Config, cause: u8) {
        let kept: Vec<u8> = (0x0e01..=0x0e05).map(|a| self.r(a)).collect();
        self.power_up(cfg);
        for (a, v) in (0x0e01u16..).zip(kept) {
            self.set(a, v);
        }
        self.set(reg::RSTCAUSE, self.r(reg::RSTCAUSE) | cause);
    }

    fn on(&self) -> bool {
        self.mode == mode::ON
    }

    fn raise(&mut self, group: usize, bits: u8) {
        let a = u16::from(GROUP_BASE[group]);
        self.set(a, self.r(a) | (bits & GROUP_MASK[group]));
    }

    /// Whether any event is set whose interrupt is enabled.
    fn asserted(&self) -> bool {
        GROUP_BASE.iter().any(|&b| {
            let a = u16::from(b);
            self.r(a) & self.r(a + 2) != 0
        })
    }

    // -- the charger ---------------------------------------------------------

    fn charge_phase(&self) -> u8 {
        let s = &self.supply;
        if !s.vbus || !s.battery_present || self.r(reg::BCHGENABLESET) & 1 == 0 {
            return 0;
        }
        let vterm = VTERM_MV[usize::from(self.r(reg::BCHGVTERM) & 0x0f)];
        let vtrickle = if self.r(0x030e) & 1 != 0 { 2500 } else { 2900 };
        if s.battery_mv >= vterm {
            phase::COMPLETED
        } else if s.battery_mv < vtrickle {
            phase::TRICKLE
        } else {
            phase::CC
        }
    }

    /// Recompute the phase, raising the event of the one entered.
    fn update_phase(&mut self) {
        let new = self.charge_phase();
        if new == self.phase {
            return;
        }
        self.phase = new;
        let bit = match new {
            phase::TRICKLE => charger_event::TRICKLE,
            phase::CC => charger_event::CC,
            phase::COMPLETED => charger_event::COMPLETED,
            _ => 0,
        };
        self.raise(group::BCHARGER1, bit);
    }

    /// `ICHG`, mA: `4 × MSB + 2 × LSB` (§6.2.3).
    fn ichg_ma(&self) -> u64 {
        4 * u64::from(self.r(reg::BCHGISETMSB)) + 2 * u64::from(self.r(0x0309) & 1)
    }

    /// The discharge limit, mA: Table 15's two settings, proportional between.
    fn idischarge_ma(&self) -> u64 {
        let v = (u64::from(self.r(0x030a)) << 1) | u64::from(self.r(0x030b) & 1);
        if v == 84 { 200 } else { v * 1000 / 415 }
    }

    /// `ADCIBATMEASSTATUS` and the IBAT code, as things are.
    fn ibat(&self) -> (u8, u16) {
        let s = &self.supply;
        let ichg = self.ichg_ma();
        match self.phase {
            phase::CC => (0x0f, code(ichg * 4, ichg * 5)),
            phase::TRICKLE => (0x0c, code(ichg * 4 / 10, ichg * 5)),
            _ if s.vbus => (0x08, 0),
            _ => {
                let fs = self.idischarge_ma() * 112;
                (0x04, code(u64::from(s.load_ma) * 100, fs))
            }
        }
    }

    // -- the ADC -------------------------------------------------------------

    fn vsys_mv(&self) -> u32 {
        let s = &self.supply;
        s.vsys_mv
            .unwrap_or(if s.vbus { s.vbus_mv } else { s.battery_mv })
    }

    /// Ask for `c`: lost if it is already running or waiting.
    fn request(&mut self, cfg: &Config, c: u8) {
        if self.busy == c || self.pending & (1 << c) != 0 {
            return;
        }
        self.pending |= 1 << c;
        if self.busy == chan::IDLE {
            self.start_next(cfg);
        }
    }

    fn start_next(&mut self, cfg: &Config) {
        if self.pending == 0 {
            self.busy = chan::IDLE;
            self.busy_until = NO_EVENT;
            return;
        }
        let c = self.pending.trailing_zeros() as u8;
        self.pending &= !(1 << c);
        self.busy = c;
        self.burst = if c == chan::VBAT && self.r(reg::ADCCONFIG) & 2 != 0 {
            4
        } else {
            1
        };
        self.busy_until = self.ticks.saturating_add(cfg.ticks_us(250));
    }

    /// Put a 10-bit result in its MSB register and its two LSBs at `shift`.
    fn put(&mut self, msb: u16, lsbs: u16, shift: u8, k: u16) {
        self.set(msb, (k >> 2) as u8);
        let l = self.r(lsbs) & !(3 << shift);
        self.set(lsbs, l | (((k & 3) as u8) << shift));
    }

    /// The running conversion is done.
    fn convert(&mut self, cfg: &Config) {
        let s = self.supply;
        let c = self.busy;
        match c {
            chan::VBAT => {
                let k = code(u64::from(s.battery_mv), 5000);
                if self.r(reg::ADCCONFIG) & 2 != 0 {
                    let i = 4 - self.burst;
                    self.put(
                        reg::ADCVBAT0RESULTMSB + u16::from(i),
                        reg::ADCGP1RESULTLSBS,
                        2 * i,
                        k,
                    );
                } else {
                    self.put(reg::ADCVBATRESULTMSB, reg::ADCGP0RESULTLSBS, 0, k);
                }
                if self.burst > 1 {
                    self.burst -= 1;
                    self.busy_until = self.ticks.saturating_add(cfg.ticks_us(250));
                    return;
                }
                self.raise(group::ADC, adc_event::VBAT);
                if self.r(reg::ADCIBATMEASEN) & 1 != 0 {
                    self.pending |= 1 << chan::IBAT;
                }
            }
            chan::NTC => {
                let k = if self.r(reg::ADCNTCRSEL) & 3 == 0 {
                    1023
                } else {
                    ntc_code(s.battery_temp, s.beta)
                };
                self.put(reg::ADCNTCRESULTMSB, reg::ADCGP0RESULTLSBS, 2, k);
                self.raise(group::ADC, adc_event::NTC);
            }
            chan::TEMP => {
                self.put(
                    reg::ADCTEMPRESULTMSB,
                    reg::ADCGP0RESULTLSBS,
                    4,
                    die_code(s.die_temp),
                );
                self.raise(group::ADC, adc_event::TEMP);
            }
            chan::VSYS => {
                let k = code(u64::from(self.vsys_mv()), 6375);
                self.put(reg::ADCVSYSRESULTMSB, reg::ADCGP0RESULTLSBS, 6, k);
                self.raise(group::ADC, adc_event::VSYS);
            }
            chan::IBAT => {
                let (status, k) = self.ibat();
                self.set(reg::ADCIBATMEASSTATUS, status);
                self.put(reg::ADCVBAT2RESULTMSB, reg::ADCGP1RESULTLSBS, 4, k);
                self.raise(group::ADC, adc_event::IBAT);
            }
            chan::VBUS => {
                let mv = if s.vbus { s.vbus_mv } else { 0 };
                self.put(
                    reg::ADCVBAT3RESULTMSB,
                    reg::ADCGP1RESULTLSBS,
                    6,
                    code(u64::from(mv), 7500),
                );
                self.raise(group::ADC, adc_event::VBUS);
            }
            _ => {}
        }
        self.start_next(cfg);
    }

    // -- power ---------------------------------------------------------------

    /// Into Ship (`mode::SHIP`) or Hibernate, or waiting for VBUS to go.
    fn ship(&mut self, cfg: &Config, m: u8) {
        if self.supply.vbus {
            self.ship_pending = m;
            return;
        }
        self.ship_pending = 0;
        self.mode = m;
        self.busy = chan::IDLE;
        self.busy_until = NO_EVENT;
        self.pending = 0;
        self.delayed_at = NO_EVENT;
        self.auto_at = NO_EVENT;
        self.mode_until = NO_EVENT;
        if m == mode::HIBERNATE && self.timer_target != 0 {
            let tick_ms = if self.r(reg::TIMERCONFIG) & 0x08 != 0 {
                2
            } else {
                16
            };
            self.mode_until = self
                .ticks
                .saturating_add(cfg.ticks_ms(u64::from(self.timer_target) * tick_ms));
        }
        self.arm_shphld(cfg);
    }

    /// While off, a held button wakes the part `tshipToActive` after it went
    /// down.
    fn arm_shphld(&mut self, cfg: &Config) {
        self.shphld_at = if self.shphld_low && matches!(self.mode, mode::SHIP | mode::HIBERNATE) {
            self.ticks
                .saturating_add(cfg.ticks_ms(SHPHLD_MS[usize::from(self.shphld_tim & 7)]))
        } else {
            NO_EVENT
        };
    }

    fn wake(&mut self, cfg: &Config) {
        let low = self.shphld_low;
        self.internal_reset(cfg, rst_cause::SHIPMODEEXIT);
        self.shphld_low = low;
    }

    fn power_cycle(&mut self, cfg: &Config) {
        self.mode = mode::CYCLE;
        self.busy = chan::IDLE;
        self.busy_until = NO_EVENT;
        self.pending = 0;
        self.delayed_at = NO_EVENT;
        self.auto_at = NO_EVENT;
        self.shphld_at = NO_EVENT;
        self.mode_until = self.ticks.saturating_add(cfg.ticks_ms(100));
    }

    fn set_vbus(&mut self, cfg: &Config, present: bool) {
        if present == self.supply.vbus {
            return;
        }
        self.supply.vbus = present;
        match self.mode {
            mode::SHIP | mode::HIBERNATE if present => self.wake(cfg),
            mode::ON => {
                self.raise(
                    group::VBUSIN0,
                    if present {
                        vbus_event::DETECTED
                    } else {
                        vbus_event::REMOVED
                    },
                );
                if !present && self.ship_pending != 0 {
                    let m = self.ship_pending;
                    self.ship(cfg, m);
                }
            }
            _ => {}
        }
        if self.on() {
            self.update_phase();
        }
    }

    fn set_shphld(&mut self, cfg: &Config, low: bool) {
        if low == self.shphld_low {
            return;
        }
        self.shphld_low = low;
        if self.on() {
            self.raise(
                group::SHPHLD,
                if low {
                    shphld_event::PRESS
                } else {
                    shphld_event::RELEASE
                },
            );
        }
        self.arm_shphld(cfg);
    }

    // -- the clock -----------------------------------------------------------

    fn next_event(&self) -> u64 {
        self.busy_until
            .min(self.delayed_at)
            .min(self.auto_at)
            .min(self.mode_until)
            .min(self.shphld_at)
    }

    /// Whatever falls due at `self.ticks`.
    fn fire(&mut self, cfg: &Config) {
        let now = self.ticks;
        if self.mode_until <= now {
            self.mode_until = NO_EVENT;
            match self.mode {
                mode::CYCLE => self.internal_reset(cfg, rst_cause::SWRESET),
                mode::HIBERNATE => self.wake(cfg),
                _ => {}
            }
            return;
        }
        if self.shphld_at <= now {
            self.shphld_at = NO_EVENT;
            self.wake(cfg);
            return;
        }
        if self.busy_until <= now {
            self.convert(cfg);
        }
        if self.delayed_at <= now {
            self.delayed_at = NO_EVENT;
            self.request(cfg, chan::VBAT);
        }
        if self.auto_at <= now {
            self.auto_at = now.saturating_add(cfg.ticks_ms(1024));
            self.request(cfg, chan::VBAT);
        }
    }

    // -- the registers -------------------------------------------------------

    /// The register at `a` as the host reads it.
    fn value(&self, a: u16) -> u8 {
        let [base, off] = a.to_be_bytes();
        let v = self.r(a);
        match base {
            reg::MAIN => match GROUP_BASE.iter().find(|&&b| (b..b + 4).contains(&off)) {
                // The set and clear registers of a pair read the same value.
                Some(&b) => self.r(u16::from(b) + u16::from((off - b) & 2)),
                None => 0,
            },
            reg::VBUSIN => match off {
                0x01..=0x03 => v,
                0x05 if self.supply.vbus => self.supply.cc & 3,
                0x07 => {
                    let mut st = 0;
                    if self.supply.vbus {
                        st |= 1;
                        if self.r(0x0203) & 1 != 0 {
                            st |= 1 << 4;
                        }
                    }
                    st
                }
                _ => 0,
            },
            reg::CHARGER => match off {
                0x05 | 0x07 => self.r(a - 1),
                0x04 | 0x06 | 0x08..=0x1b | 0x36 | 0x37 | 0x3c | 0x50 => v,
                0x34 => {
                    self.phase
                        | if self.supply.battery_present {
                            phase::BATTERY
                        } else {
                            0
                        }
                }
                _ => 0,
            },
            reg::BUCK => match off {
                0x08..=0x0f | 0x15 => v,
                0x10 | 0x11 => self.vout_code(usize::from(off - 0x10)),
                0x34 => {
                    let one = |i: usize| -> u8 {
                        let mut b = 0;
                        if self.pwm[i] {
                            b |= 2 | (1 << 3);
                        }
                        if self.buck_on[i] {
                            b |= 1 << 2;
                        }
                        b
                    };
                    one(0) | (one(1) << 4)
                }
                _ => 0,
            },
            reg::ADC => match off {
                0x09..=0x0b | 0x0d | 0x10..=0x1a | 0x24 => v,
                _ => 0,
            },
            reg::GPIOS => match off {
                0x00..=0x1d => v,
                0x1e => (0..5).fold(0, |acc, i| {
                    acc | (u8::from(self.gpio_level(i).unwrap_or_else(|| self.gpio_pull(i))) << i)
                }),
                _ => 0,
            },
            reg::TIMER => match off {
                0x05 | 0x06 | 0x08..=0x0a => v,
                _ => 0,
            },
            reg::LDSW => match off {
                0x04 => {
                    let mut st = 0;
                    for i in 0..2 {
                        if self.ldsw_on[i] {
                            let ldo = self.r(0x0808 + i as u16) & 1 != 0;
                            st |= 1 << (2 * i + usize::from(ldo));
                        }
                    }
                    if self.ldsw_on.iter().any(|&o| o) {
                        st |= 1 << 4;
                    }
                    st
                }
                0x05..=0x09 | 0x0c | 0x0d => v,
                _ => 0,
            },
            reg::POF => match off {
                0x00 => v,
                _ => 0,
            },
            reg::LEDDRV => match off {
                0x00..=0x02 => v,
                _ => 0,
            },
            reg::SHIP => match off {
                0x04 | 0x06 => v,
                0x05 => u8::from(!self.shphld_low),
                _ => 0,
            },
            reg::ERRLOG => match off {
                0x01..=0x05 => v,
                _ => 0,
            },
            _ => 0,
        }
    }

    /// `BUCKnVOUTSTATUS`: the register's code once software has the buck,
    /// the `VSET` voltage's before.
    fn vout_code(&self, i: usize) -> u8 {
        if self.r(reg::BUCKSWCTRLSEL) & (1 << i) != 0 {
            self.r(reg::BUCK1NORMVOUT + 2 * i as u16) & 0x1f
        } else {
            self.vset_code[i]
        }
    }

    /// The level a GPIO drives, or `None` for an input.
    fn gpio_level(&self, i: u16) -> Option<bool> {
        if !self.on() {
            return Some(false);
        }
        match self.r(reg::GPIOMODE0 + i) & 0x0f {
            5 => Some(self.asserted()),
            6 => Some(true),
            7 => Some(self.r(reg::POFCONFIG) & 2 == 0),
            8 => Some(true),
            9 => Some(false),
            _ => None,
        }
    }

    /// What an input reads: its internal drive, else its pull.
    fn gpio_pull(&self, i: u16) -> bool {
        match self.r(reg::GPIOMODE0 + i) & 0x0f {
            1 => true,
            2 => false,
            _ => self.r(0x060a + i) & 1 != 0 && self.r(0x060f + i) & 1 == 0,
        }
    }

    /// A data byte to `a`.
    fn write(&mut self, cfg: &Config, a: u16, v: u8) {
        let [base, off] = a.to_be_bytes();
        let one = v & 1 != 0;
        match base {
            reg::MAIN => {
                if off == 0x01 {
                    if one {
                        self.power_cycle(cfg);
                    }
                    return;
                }
                if let Some(g) = GROUP_BASE.iter().position(|&b| (b..b + 4).contains(&off)) {
                    let b = GROUP_BASE[g];
                    let at = u16::from(b + ((off - b) & 2));
                    let m = v & GROUP_MASK[g];
                    if (off - b) & 1 == 0 {
                        self.set(at, self.r(at) | m);
                    } else {
                        self.set(at, self.r(at) & !m);
                    }
                }
            }
            reg::VBUSIN => match off {
                0x01 | 0x02 => self.set(a, v & 0x0f),
                0x03 => self.set(a, v & 1),
                _ => {}
            },
            reg::CHARGER => {
                match off {
                    0x01 if one => {
                        self.set(0x0336, 0);
                        self.set(0x0337, 0);
                    }
                    0x04 | 0x06 => self.set(a, self.r(a) | (v & 3)),
                    0x05 | 0x07 => self.set(a - 1, self.r(a - 1) & !(v & 3)),
                    0x09 | 0x0b | 0x0e | 0x0f | 0x3c | 0x50 => self.set(a, v & 1),
                    0x0c | 0x0d => self.set(a, v & 0x0f),
                    0x11 | 0x13 | 0x15 | 0x17 | 0x19 | 0x1b => self.set(a, v & 3),
                    0x08 | 0x0a | 0x10..=0x1a => self.set(a, v),
                    _ => {}
                }
                self.update_phase();
            }
            reg::BUCK => match off {
                0x00..=0x07 if one => {
                    let i = usize::from((off >> 1) & 1);
                    let on = off & 1 == 0;
                    if off < 4 {
                        self.buck_on[i] = on;
                    } else {
                        self.pwm[i] = on;
                    }
                }
                0x08..=0x0b => self.set(a, v & 0x1f),
                0x0c..=0x0e => self.set(a, v),
                0x0f => self.set(a, v & 3),
                0x15 => self.set(a, v & 0x0f),
                _ => {}
            },
            reg::ADC => match off {
                0x00 if one => self.request(cfg, chan::VBAT),
                0x01 if one => self.request(cfg, chan::NTC),
                0x02 if one => self.request(cfg, chan::TEMP),
                0x03 if one => self.request(cfg, chan::VSYS),
                0x06 if one => self.request(cfg, chan::IBAT),
                0x07 if one => self.request(cfg, chan::VBUS),
                0x08 if one => {
                    let ms = 4 + 2 * u64::from(self.r(reg::ADCDELTIMCONF));
                    self.delayed_at = self.ticks.saturating_add(cfg.ticks_ms(ms));
                }
                0x09 => {
                    let was = self.r(a) & 1 != 0;
                    self.set(a, v & 3);
                    if one && !was {
                        self.auto_at = self.ticks.saturating_add(cfg.ticks_ms(1024));
                    } else if !one {
                        self.auto_at = NO_EVENT;
                    }
                }
                0x0a => self.set(a, v & 3),
                0x0b => self.set(a, v & 0x0f),
                0x0d => self.set(a, v),
                0x24 => self.set(a, v & 1),
                _ => {}
            },
            reg::GPIOS => match off {
                0x00..=0x04 => self.set(a, v & 0x0f),
                0x05..=0x1d => self.set(a, v & 1),
                _ => {}
            },
            reg::TIMER => match off {
                0x03 if one => {
                    self.timer_target = (u32::from(self.r(0x0708)) << 16)
                        | (u32::from(self.r(0x0709)) << 8)
                        | u32::from(self.r(0x070a));
                    self.set(reg::TIMERSTATUS, self.r(reg::TIMERSTATUS) | 2);
                }
                0x05 => self.set(a, v & 0x0f),
                0x08..=0x0a => self.set(a, v),
                _ => {}
            },
            reg::LDSW => match off {
                0x00..=0x03 if one => self.ldsw_on[usize::from(off >> 1)] = off & 1 == 0,
                0x05 | 0x06 => self.set(a, v & 0x0f),
                0x07 => self.set(a, v),
                0x08 | 0x09 => self.set(a, v & 1),
                0x0c | 0x0d => self.set(a, v & 0x1f),
                _ => {}
            },
            reg::POF => {
                if off == 0 {
                    self.set(a, v & 0x3f);
                }
            }
            reg::LEDDRV => match off {
                0x00..=0x02 => self.set(a, v & 3),
                0x03..=0x08 if one => {
                    let i = (off - 3) >> 1;
                    if off & 1 == 1 {
                        self.leds |= 1 << i;
                    } else {
                        self.leds &= !(1 << i);
                    }
                }
                _ => {}
            },
            reg::SHIP => match off {
                0x00 if one => self.ship(cfg, mode::HIBERNATE),
                0x01 if one => self.shphld_tim = self.r(reg::SHPHLDCONFIG) & 7,
                0x02 if one => self.ship(cfg, mode::SHIP),
                0x03 if one => {
                    self.set(reg::SHPHLDCONFIG, 3);
                    self.set(0x0b06, 0);
                    self.shphld_tim = 3;
                }
                0x04 => self.set(a, v & 7),
                0x06 => self.set(a, v & 3),
                _ => {}
            },
            reg::ERRLOG => match off {
                0x00 if one => {
                    for r in 0x0e03..=0x0e05 {
                        self.set(r, 0);
                    }
                }
                0x01 | 0x02 => self.set(a, v),
                _ => {}
            },
            _ => {}
        }
    }

    /// The rails, in `RAIL_PINS` order.
    fn rails(&self) -> [bool; 4] {
        if !self.on() {
            return [false; 4];
        }
        [
            self.buck_on[0],
            self.buck_on[1],
            self.ldsw_on[0],
            self.ldsw_on[1],
        ]
    }
}

// ---------------------------------------------------------------------------
// the part: register file and bus target
// ---------------------------------------------------------------------------

/// The PMIC's state and its bus face.
struct Core {
    cfg: Config,
    state: Mutex<State>,
    ticks: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    gpios: Mutex<[Option<WireSource>; 5]>,
    rails: Mutex<[Option<WireSource>; 4]>,
    ship: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Core {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Core")
            .field("address", &self.cfg.address)
            .field("ticks", &self.ticks.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Core {
    fn new(cfg: Config) -> Core {
        let s = State::new(&cfg);
        let next = s.next_event();
        Core {
            cfg,
            state: Mutex::with_rank(LockRank::DEVICE, s),
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(next),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            gpios: Mutex::with_rank(LockRank::WIRE, [const { None }; 5]),
            rails: Mutex::with_rank(LockRank::WIRE, [const { None }; 4]),
            ship: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    fn sync(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // A refusal is this part's own catch-up further up the stack; the
            // state is already at that instant.
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    fn moved(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next_event.store(s.next_event(), Ordering::Relaxed);
    }

    /// Change the state, then put the pins where it says. Never call with
    /// the state lock held.
    fn mutate<R>(&self, f: impl FnOnce(&mut State, &Config) -> R) -> R {
        let (r, moved) = {
            let mut s = self.state.lock();
            let before = s.next_event();
            let r = f(&mut s, &self.cfg);
            self.publish(&s);
            (r, s.next_event() != before)
        };
        if moved {
            self.moved();
        }
        self.drive();
        r
    }

    /// Put the pins where the state says. Never with the state lock held.
    fn drive(&self) {
        let (gpio, rails, off) = {
            let s = self.state.lock();
            let gpio: [Option<bool>; 5] = core::array::from_fn(|i| s.gpio_level(i as u16));
            (
                gpio,
                s.rails(),
                matches!(s.mode, mode::SHIP | mode::HIBERNATE),
            )
        };
        // Bind first: the guards must be gone before a wire reaches its sink.
        let pins = self.gpios.lock().clone();
        for (pin, level) in pins.iter().zip(gpio) {
            if let (Some(pin), Some(level)) = (pin, level) {
                pin.set(Level::from_bool(level));
            }
        }
        let outs = self.rails.lock().clone();
        for (pin, on) in outs.iter().zip(rails) {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(on));
            }
        }
        let ship = self.ship.lock().clone();
        if let Some(ship) = ship {
            ship.set(Level::from_bool(off));
        }
    }

    fn advance_to(&self, target: u64) {
        loop {
            {
                let mut s = self.state.lock();
                if target < s.ticks {
                    return;
                }
                let next = s.next_event();
                if next > target {
                    s.ticks = target;
                    self.publish(&s);
                    return;
                }
                s.ticks = next;
                s.fire(&self.cfg);
                self.publish(&s);
            }
            self.drive();
        }
    }
}

impl I2cSlave for Core {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.cfg.address) {
            return Ack::Nack;
        }
        // Bring the part to the present before the transfer can start
        // anything timed.
        self.sync();
        let mut s = self.state.lock();
        if !s.on() {
            return Ack::Nack;
        }
        // A repeated start into a read keeps the address the write set.
        s.addr_bytes = if dir == Direction::Write { 0 } else { 2 };
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        self.mutate(|s, cfg| match s.addr_bytes {
            0 => {
                s.ptr = u16::from(byte) << 8;
                s.addr_bytes = 1;
            }
            1 => {
                s.ptr |= u16::from(byte);
                s.addr_bytes = 2;
            }
            _ => {
                let a = s.ptr;
                s.ptr = a.wrapping_add(1);
                if usize::from(a) < REGS {
                    s.write(cfg, a, byte);
                }
            }
        });
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.peek()
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        s.ptr = s.ptr.wrapping_add(1);
    }

    fn stop(&self) {
        self.state.lock().addr_bytes = 0;
    }

    fn peek(&self) -> u8 {
        let s = self.state.lock();
        if usize::from(s.ptr) < REGS {
            s.value(s.ptr)
        } else {
            0
        }
    }
}

/// The `shphld` pin as a net sees it.
struct ShphldPin {
    core: Arc<Core>,
}

impl fmt::Debug for ShphldPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("ShphldPin")
    }
}

impl WireSink for ShphldPin {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.core.sync();
        self.core.mutate(|s, cfg| s.set_shphld(cfg, level.is_low()));
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An nPM1300.
pub struct Npm1300 {
    core: Arc<Core>,
    bus: Option<Arc<I2cBus>>,
    /// The sinks handed to nets, which hold them only weakly.
    pins: Mutex<Vec<Arc<ShphldPin>>>,
}

impl fmt::Debug for Npm1300 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Npm1300")
            .field("core", &self.core)
            .finish_non_exhaustive()
    }
}

impl Npm1300 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property, or a
    /// `buck1-mv`/`buck2-mv` that is not a `VSET` voltage.
    pub fn new(props: &Props) -> Result<Npm1300> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let d = Supply::default();
        let battery_mv = r.or_range("battery-mv", u64::from(d.battery_mv), 0..=5000)? as u32;
        let battery_present = r.or("battery-present", d.battery_present)?;
        let battery_temp = r.or_range("battery-temp", 25i64, -40..=125)? as i32;
        let beta = r.or_range("ntc-beta", u64::from(d.beta), 1..=20_000)? as u32;
        let die_temp = r.or_range("die-temp", 25i64, -40..=150)? as i32;
        let load_ma = r.or_range("load-ma", u64::from(d.load_ma), 0..=1500)? as u32;
        let vbus = r.or("vbus", d.vbus)?;
        let vbus_mv = r.or_range("vbus-mv", u64::from(d.vbus_mv), 0..=7500)? as u32;
        let vsys_mv: Option<u64> = r.optional("vsys-mv")?;
        let cc = match r.or_enum("usb-cc", "default", &["none", "default", "1.5a", "3a"])? {
            "none" => 0,
            "1.5a" => 2,
            "3a" => 3,
            _ => 1,
        };
        let buck1 = r.or("buck1-mv", 1800u64)?;
        let buck2 = r.or("buck2-mv", 3300u64)?;
        let hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;
        r.finish()?;
        let vset = |name: &str, mv: u64, table: &[u32; 9]| -> Result<u32> {
            table
                .iter()
                .copied()
                .find(|&t| u64::from(t) == mv)
                .ok_or_else(|| {
                    Error::Property(alloc::format!(
                        "{name}: {mv} is not one of the VSET voltages {table:?}"
                    ))
                })
        };
        let vset_mv = [
            vset("buck1-mv", buck1, &VSET1_MV)?,
            vset("buck2-mv", buck2, &VSET2_MV)?,
        ];
        let cfg = Config {
            address,
            vset_mv,
            supply: Supply {
                battery_mv,
                battery_present,
                battery_temp: battery_temp * 1000,
                beta,
                die_temp: die_temp * 1000,
                load_ma,
                vbus,
                vbus_mv,
                vsys_mv: vsys_mv.map(|v| v.min(7500) as u32),
                cc,
            },
            hz,
        };
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        Ok(Npm1300::from_config(cfg, bus))
    }

    fn from_config(cfg: Config, bus: Option<Arc<I2cBus>>) -> Npm1300 {
        Npm1300 {
            core: Arc::new(Core::new(cfg)),
            bus,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// One on `bus` with the defaults: a 3.8 V battery, no VBUS, BUCK1 at
    /// 1.8 V and BUCK2 at 3.3 V, a 1 MHz clock domain. What a test builds.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>) -> Npm1300 {
        Npm1300::from_config(Config::default(), bus)
    }

    /// This part as a bus device.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.core) as Arc<dyn I2cSlave>
    }

    /// The register at the 16-bit address `a` as a read would return it,
    /// without moving the address: a debugger's view.
    #[must_use]
    pub fn register(&self, a: u16) -> u8 {
        if usize::from(a) >= REGS {
            return 0;
        }
        self.core.state.lock().value(a)
    }

    /// Whether the interrupt condition holds: an event set whose interrupt is
    /// enabled. A GPIO in interrupt mode drives it.
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.core.state.lock().asserted()
    }

    /// Whether the part is in Ship or Hibernate mode.
    #[must_use]
    pub fn is_shipped(&self) -> bool {
        matches!(self.core.state.lock().mode, mode::SHIP | mode::HIBERNATE)
    }

    /// The rails, `buck1`, `buck2`, `ldsw1`, `ldsw2`: whether each is on.
    #[must_use]
    pub fn rails(&self) -> [bool; 4] {
        self.core.state.lock().rails()
    }

    /// The battery voltage the ADC reads from now on, mV (at most 5000) —
    /// what lets a board start from a given charge. Moves the charger's phase
    /// as §6.2.1 has it.
    pub fn set_battery_mv(&self, mv: u32) {
        self.core.sync();
        self.core.mutate(|s, _| {
            s.supply.battery_mv = mv.min(5000);
            s.update_phase();
        });
    }

    /// Plug (`true`) or unplug VBUS: raises the VBUS event, moves the charger,
    /// completes a Ship or Hibernate request that was waiting for it to go,
    /// and wakes a part that is in either.
    pub fn set_vbus(&self, present: bool) {
        self.core.sync();
        self.core.mutate(|s, cfg| s.set_vbus(cfg, present));
    }

    /// Set `bits` in event group `group` (see [`group`]) — an event this
    /// model has no source for — and drive the interrupt as the result says.
    pub fn raise_event(&self, group: usize, bits: u8) {
        if group >= GROUP_BASE.len() {
            return;
        }
        self.core.mutate(|s, _| s.raise(group, bits));
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a Nordic nPM1300 I2C PMIC: charger status, system ADC with timed conversions, \
              bucks and load switches as rails, events on a GPIO interrupt, Ship and Hibernate",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus it sits on, by name",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit address (default 0x6B)",
        },
        PropertySpec {
            name: "battery-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the battery voltage at power-on, mV, 0-5000 (default 3800)",
        },
        PropertySpec {
            name: "battery-present",
            kind: ValueKind::Bool,
            required: false,
            summary: "a battery is connected (default true)",
        },
        PropertySpec {
            name: "battery-temp",
            kind: ValueKind::Int,
            required: false,
            summary: "the battery's temperature, degrees C, -40-125 (default 25)",
        },
        PropertySpec {
            name: "ntc-beta",
            kind: ValueKind::Uint,
            required: false,
            summary: "the battery thermistor's beta, K (default 3380)",
        },
        PropertySpec {
            name: "die-temp",
            kind: ValueKind::Int,
            required: false,
            summary: "the die temperature, degrees C, -40-150 (default 25)",
        },
        PropertySpec {
            name: "load-ma",
            kind: ValueKind::Uint,
            required: false,
            summary: "the battery discharge current IBAT reads off VBUS, mA (default 50)",
        },
        PropertySpec {
            name: "vbus",
            kind: ValueKind::Bool,
            required: false,
            summary: "VBUS present at power-on (default false)",
        },
        PropertySpec {
            name: "vbus-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the VBUS voltage while present, mV, 0-7500 (default 5000)",
        },
        PropertySpec {
            name: "vsys-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the VSYS voltage, mV (default: VBUS's when present, else the battery's)",
        },
        PropertySpec {
            name: "usb-cc",
            kind: ValueKind::Str,
            required: false,
            summary: "what CC1 detects with VBUS: none, default, 1.5a or 3a (default \"default\")",
        },
        PropertySpec {
            name: "buck1-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "BUCK1's VSET1 start-up voltage, mV, 0 for off (default 1800)",
        },
        PropertySpec {
            name: "buck2-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "BUCK2's VSET2 start-up voltage, mV, 0 for off (default 3300)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the frequency of its clock domain (default 1 MHz)",
        },
    ],
    construct: |props| Ok(Box::new(Npm1300::new(props)?)),
};

impl Device for Npm1300 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // The PMIC is the board's power, not on its host's rail: only a cold
        // reset is its power-on reset. The button stays where the board holds
        // it.
        if kind != ResetKind::Cold {
            self.core.state.lock().addr_bytes = 0;
            return;
        }
        self.core.mutate(|s, cfg| {
            // The battery and VBUS are the world's, not the chip's.
            let (ticks, low, supply) = (s.ticks, s.shphld_low, s.supply);
            *s = State::new(cfg);
            s.ticks = ticks;
            s.shphld_low = low;
            s.supply = supply;
            s.phase = s.charge_phase();
        });
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        if port != SHPHLD_PIN {
            return None;
        }
        let pin = Arc::new(ShphldPin {
            core: Arc::clone(&self.core),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == SHIP_PIN {
            *self.core.ship.lock() = Some(source);
            return Ok(());
        }
        if let Some(i) = GPIO_PINS.iter().position(|&p| p == port) {
            self.core.gpios.lock()[i] = Some(source);
            return Ok(());
        }
        if let Some(i) = RAIL_PINS.iter().position(|&p| p == port) {
            self.core.rails.lock()[i] = Some(source);
            return Ok(());
        }
        Err(Error::Config {
            at: port.to_string(),
            message: alloc::format!(
                "an nPM1300 drives {GPIO_PINS:?}, {RAIL_PINS:?} and `{SHIP_PIN}`"
            ),
        })
    }

    fn announce(&self, _port: &str) {
        self.core.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.core.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_u16(s.ptr)?;
        w.write_u8(s.addr_bytes)?;
        for b in s.buck_on.iter().chain(&s.pwm).chain(&s.ldsw_on) {
            w.write_bool(*b)?;
        }
        w.write_u8(s.leds)?;
        w.write_u8(s.phase)?;
        w.write_u8(s.busy)?;
        w.write_u8(s.burst)?;
        w.write_u64(s.busy_until)?;
        w.write_u8(s.pending)?;
        w.write_u64(s.delayed_at)?;
        w.write_u64(s.auto_at)?;
        w.write_u8(s.mode)?;
        w.write_u64(s.mode_until)?;
        w.write_u8(s.ship_pending)?;
        w.write_bool(s.shphld_low)?;
        w.write_u64(s.shphld_at)?;
        w.write_u8(s.shphld_tim)?;
        w.write_u32(s.timer_target)?;
        let p = &s.supply;
        w.write_u32(p.battery_mv)?;
        w.write_bool(p.battery_present)?;
        w.write_i32(p.battery_temp)?;
        w.write_u32(p.beta)?;
        w.write_i32(p.die_temp)?;
        w.write_u32(p.load_ma)?;
        w.write_bool(p.vbus)?;
        w.write_u32(p.vbus_mv)?;
        w.write_u32(p.vsys_mv.unwrap_or(u32::MAX))?;
        w.write_u8(p.cc)?;
        w.write_u64(s.ticks)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = &self.core.cfg;
        let mut s = State::new(cfg);
        let regs = r.read_bytes()?;
        if regs.len() != REGS {
            return Err(Error::State(String::from(
                "an nPM1300 snapshot with a different register file",
            )));
        }
        s.regs.copy_from_slice(regs);
        s.ptr = r.read_u16()?;
        s.addr_bytes = r.read_u8()?.min(2);
        for b in s
            .buck_on
            .iter_mut()
            .chain(s.pwm.iter_mut())
            .chain(s.ldsw_on.iter_mut())
        {
            *b = r.read_bool()?;
        }
        s.leds = r.read_u8()?;
        s.phase = r.read_u8()?;
        s.busy = r.read_u8()?;
        s.burst = r.read_u8()?;
        s.busy_until = r.read_u64()?;
        s.pending = r.read_u8()?;
        s.delayed_at = r.read_u64()?;
        s.auto_at = r.read_u64()?;
        s.mode = r.read_u8()?;
        s.mode_until = r.read_u64()?;
        s.ship_pending = r.read_u8()?;
        s.shphld_low = r.read_bool()?;
        s.shphld_at = r.read_u64()?;
        s.shphld_tim = r.read_u8()? & 7;
        s.timer_target = r.read_u32()?;
        let p = &mut s.supply;
        p.battery_mv = r.read_u32()?;
        p.battery_present = r.read_bool()?;
        p.battery_temp = r.read_i32()?;
        p.beta = r.read_u32()?;
        p.die_temp = r.read_i32()?;
        p.load_ma = r.read_u32()?;
        p.vbus = r.read_bool()?;
        p.vbus_mv = r.read_u32()?;
        p.vsys_mv = Some(r.read_u32()?).filter(|&v| v != u32::MAX);
        p.cc = r.read_u8()? & 3;
        s.ticks = r.read_u64()?;
        if s.mode > mode::CYCLE || (s.busy != chan::IDLE && s.busy > chan::VBUS) {
            return Err(Error::State(String::from(
                "an nPM1300 snapshot with an unknown mode or conversion",
            )));
        }
        {
            let mut st = self.core.state.lock();
            *st = s;
            self.core.publish(&st);
        }
        self.core.drive();
        Ok(())
    }

    // -- lazily advanced (`ROADMAP.md` §4.2) ---------------------------------

    /// Yes: conversions, delayed and automatic measurements, power cycles and
    /// wake-ups fall due in time.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.core.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.core.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.core.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.core.lazy.lock() = Some(handle);
    }
}

impl Instance for Npm1300 {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Npm1300::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("battery-mv", ValueKind::Uint).range(0, 5000))
        .prop(PropSchema::new("battery-present", ValueKind::Bool))
        .prop(PropSchema::new("battery-temp", ValueKind::Int))
        .prop(PropSchema::new("ntc-beta", ValueKind::Uint).range(1, 20_000))
        .prop(PropSchema::new("die-temp", ValueKind::Int))
        .prop(PropSchema::new("load-ma", ValueKind::Uint).range(0, 1500))
        .prop(PropSchema::new("vbus", ValueKind::Bool))
        .prop(PropSchema::new("vbus-mv", ValueKind::Uint).range(0, 7500))
        .prop(PropSchema::new("vsys-mv", ValueKind::Uint))
        .prop(PropSchema::new("usb-cc", ValueKind::Str).values(&["none", "default", "1.5a", "3a"]))
        .prop(PropSchema::new("buck1-mv", ValueKind::Uint))
        .prop(PropSchema::new("buck2-mv", ValueKind::Uint))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .port(SHPHLD_PIN, PortDir::In)
        .port(SHIP_PIN, PortDir::Out);
    for port in GPIO_PINS.iter().chain(&RAIL_PINS) {
        schema = schema.port(*port, PortDir::Out);
    }
    schema
}

#[cfg(test)]
mod tests;
