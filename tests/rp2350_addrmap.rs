//! The address map of both RP2350 boards against the datasheet's (§2.2,
//! Tables 8–16): every bus endpoint answers at its base address, the
//! segments that cannot be executed from refuse a fetch, a write to the ROM
//! is ignored without a fault, and the ranges the tables do not list fault —
//! "Unmapped address ranges raise a bus error when accessed."
//!
//! Needs no corpus: nothing runs.

#![cfg(all(feature = "machine-rp2350a", feature = "machine-rp2350a-riscv"))]

use rsemu::core::space::{AccessPurpose, MemAttrs};
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// A Secure, privileged debug read: reaches what firmware reaches and
/// disturbs nothing.
const PEEK: MemAttrs = MemAttrs::DEBUG.with_secure(true).with_privileged(true);
const FIRMWARE: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);

/// Tables 9–15, the endpoints that are distinct addresses.
const ENDPOINTS: &[(&str, u64)] = &[
    ("ROM", 0x0000_0000),
    ("XIP", 0x1000_0000),
    ("XIP_NOCACHE_NOALLOC", 0x1400_0000),
    ("XIP_NOCACHE_NOALLOC_NOTRANSLATE", 0x1c00_0000),
    ("SRAM", 0x2000_0000),
    ("SRAM4", 0x2004_0000),
    ("SRAM8", 0x2008_0000),
    ("SRAM9", 0x2008_1000),
    ("SYSINFO", 0x4000_0000),
    ("SYSCFG", 0x4000_8000),
    ("CLOCKS", 0x4001_0000),
    ("PSM", 0x4001_8000),
    ("RESETS", 0x4002_0000),
    ("IO_BANK0", 0x4002_8000),
    ("IO_QSPI", 0x4003_0000),
    ("PADS_BANK0", 0x4003_8000),
    ("PADS_QSPI", 0x4004_0000),
    ("XOSC", 0x4004_8000),
    ("PLL_SYS", 0x4005_0000),
    ("PLL_USB", 0x4005_8000),
    ("ACCESSCTRL", 0x4006_0000),
    ("BUSCTRL", 0x4006_8000),
    ("UART0", 0x4007_0000),
    ("UART1", 0x4007_8000),
    ("SPI0", 0x4008_0000),
    ("SPI1", 0x4008_8000),
    ("I2C0", 0x4009_0000),
    ("I2C1", 0x4009_8000),
    ("ADC", 0x400a_0000),
    ("PWM", 0x400a_8000),
    ("TIMER0", 0x400b_0000),
    ("TIMER1", 0x400b_8000),
    ("HSTX_CTRL", 0x400c_0000),
    ("XIP_CTRL", 0x400c_8000),
    ("XIP_QMI", 0x400d_0000),
    ("WATCHDOG", 0x400d_8000),
    ("BOOTRAM", 0x400e_0000),
    ("ROSC", 0x400e_8000),
    ("TRNG", 0x400f_0000),
    ("SHA256", 0x400f_8000),
    ("POWMAN", 0x4010_0000),
    ("TICKS", 0x4010_8000),
    ("OTP", 0x4012_0000),
    ("OTP_DATA", 0x4013_0000),
    ("OTP_DATA_RAW", 0x4013_4000),
    ("OTP_DATA_GUARDED", 0x4013_8000),
    ("OTP_DATA_RAW_GUARDED", 0x4013_c000),
    ("CORESIGHT_ROMTABLE", 0x4014_0000),
    ("CORESIGHT_AHB_AP_CORE0", 0x4014_2000),
    ("CORESIGHT_AHB_AP_CORE1", 0x4014_4000),
    ("CORESIGHT_TIMESTAMP_GEN", 0x4014_6000),
    ("CORESIGHT_ATB_FUNNEL", 0x4014_7000),
    ("CORESIGHT_TPIU", 0x4014_8000),
    ("CORESIGHT_CTI", 0x4014_9000),
    ("CORESIGHT_APB_AP_RISCV", 0x4014_a000),
    ("GLITCH_DETECTOR", 0x4015_8000),
    ("TBMAN", 0x4016_0000),
    ("DMA", 0x5000_0000),
    ("USBCTRL_DPRAM", 0x5010_0000),
    ("USBCTRL_REGS", 0x5011_0000),
    ("PIO0", 0x5020_0000),
    ("PIO1", 0x5030_0000),
    ("PIO2", 0x5040_0000),
    ("XIP_AUX", 0x5050_0000),
    ("HSTX_FIFO", 0x5060_0000),
    ("CORESIGHT_TRACE", 0x5070_0000),
    ("SIO", 0xd000_0000),
];

/// Addresses in no table.
const HOLES: &[u64] = &[
    0x0000_8000, // past the 32 kB ROM
    0x0800_0000,
    0x2008_2000, // SRAM_END
    0x3000_0000,
    0x4800_0000,
    0x5080_0000,
    0x6000_0000,
    0xc000_0000,
    0xd004_0000,
];

fn board(name: &str) -> Machine {
    let machine = catalog::build_catalog(name, &[("bootrom", &[0u8; 0x8000]), ("firmware", &[])])
        .expect("the catalog board");
    // Out of reset, so that a block answers as itself (RESETS.RESET, CLR).
    machine
        .space("mem")
        .expect("the bus")
        .write(0x4002_3000, Width::U32, 0xffff_ffff, FIRMWARE)
        .expect("RESETS answers");
    machine
}

#[test]
fn every_endpoint_of_the_datasheet_answers_and_the_holes_fault() {
    for name in ["rp2350a", "rp2350a-riscv"] {
        let machine = board(name);
        let space = machine.space("mem").expect("the bus");
        let mut wrong = Vec::new();
        for &(endpoint, base) in ENDPOINTS {
            if let Err(e) = space.read(base, Width::U32, PEEK) {
                wrong.push(format!("{endpoint} at {base:#010x}: {e:?}"));
            }
        }
        for &hole in HOLES {
            if let Ok(v) = space.read(hole, Width::U32, PEEK) {
                wrong.push(format!("{hole:#010x} is in no table and reads {v:#x}"));
            }
            if space.write(hole, Width::U32, 0, FIRMWARE).is_ok() {
                wrong.push(format!("{hole:#010x} is in no table and takes a write"));
            }
        }
        assert!(wrong.is_empty(), "{name}:\n{}", wrong.join("\n"));
    }
}

/// §2.2.4, §2.2.5: "Instruction fetch will always fail" on the APB and AHB
/// peripheral segments; §2.2.6: the SIO is "accessible to processor
/// load/store only".
#[test]
fn a_fetch_from_a_peripheral_segment_fails() {
    let fetch = FIRMWARE.with_purpose(AccessPurpose::FETCH);
    for name in ["rp2350a", "rp2350a-riscv"] {
        let machine = board(name);
        let space = machine.space("mem").expect("the bus");
        let mut wrong = Vec::new();
        for &(endpoint, base) in ENDPOINTS {
            if base < 0x4000_0000 {
                continue;
            }
            if space.read(base, Width::U16, fetch).is_ok() {
                wrong.push(format!("{endpoint} at {base:#010x} can be executed"));
            }
        }
        assert!(wrong.is_empty(), "{name}:\n{}", wrong.join("\n"));
        // The memories can.
        for base in [0x2000_0000u64, 0x2008_1000] {
            space.read(base, Width::U16, fetch).expect("SRAM executes");
        }
    }
}

/// §4.1: "Writing to the ROM has no effect, and no bus fault is generated
/// on write."
#[test]
fn a_write_to_the_rom_is_ignored_without_a_fault() {
    for name in ["rp2350a", "rp2350a-riscv"] {
        let machine =
            catalog::build_catalog(name, &[("bootrom", &[0x5a; 0x8000]), ("firmware", &[])])
                .expect("the catalog board");
        let space = machine.space("mem").expect("the bus");
        space
            .write(0x100, Width::U32, 0x1234_5678, FIRMWARE)
            .unwrap_or_else(|e| panic!("{name}: a ROM write faulted: {e:?}"));
        assert_eq!(space.read(0x100, Width::U32, PEEK).unwrap(), 0x5a5a_5a5a);
    }
}
