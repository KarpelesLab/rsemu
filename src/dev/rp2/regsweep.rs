//! A register-level sweep of the `rp2350a` board against pico-sdk's
//! `hardware_regs` headers.
//!
//! The headers (BSD-3-Clause) are generated from the same description the
//! datasheet's register listings are, and say for every register its offset,
//! which bits exist, what each field resets to and how it is accessed. This
//! test parses them **at test time** from the fetched corpus — none of their
//! text is in this repository — builds the catalog machine, takes every block
//! out of reset and compares, register by register:
//!
//! * the value a debug read returns against `_RESET`, over the fields whose
//!   reset value the header states;
//! * that bits outside `_BITS` read zero, before and after an all-ones write;
//! * that every `RW` field holds ones after a write of all-ones and zeros
//!   after a write of zero, and follows the SET, CLR and XOR aliases
//!   (datasheet §2.1.3);
//! * that no `RO` field simply stores what was written.
//!
//! Every register gets a machine of its own, so one write cannot disturb the
//! next comparison. Writes carry Secure, privileged attributes, as firmware's
//! do; reads are debug reads, which have no side effects.
//!
//! A mismatch is a model defect, a side effect the datasheet documents (a
//! password, a lock, a write the hardware refuses) or a quirk of the headers.
//! The last two are in [`ALLOW`] with the reason; anything else fails the
//! test. An entry of [`ALLOW`] that no longer matches anything fails it too,
//! so the list only shrinks.
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --lib dev::rp2::regsweep -- --nocapture
//! ```

use std::collections::BTreeMap;
use std::format;
use std::path::PathBuf;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::core::space::MemAttrs;
use crate::core::value::Width;
use crate::machine::{Catalog, Machine};

/// What firmware's own accesses look like to the bus filter.
const FIRMWARE: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);

/// `(header, macro prefix, instance name, base address, has the aliases)`.
const BLOCKS: &[(&str, &str, &str, u64, bool)] = &[
    ("sysinfo.h", "SYSINFO", "SYSINFO", 0x4000_0000, true),
    ("syscfg.h", "SYSCFG", "SYSCFG", 0x4000_8000, true),
    ("clocks.h", "CLOCKS", "CLOCKS", 0x4001_0000, true),
    ("psm.h", "PSM", "PSM", 0x4001_8000, true),
    ("resets.h", "RESETS", "RESETS", 0x4002_0000, true),
    ("io_bank0.h", "IO_BANK0", "IO_BANK0", 0x4002_8000, true),
    ("io_qspi.h", "IO_QSPI", "IO_QSPI", 0x4003_0000, true),
    (
        "pads_bank0.h",
        "PADS_BANK0",
        "PADS_BANK0",
        0x4003_8000,
        true,
    ),
    ("pads_qspi.h", "PADS_QSPI", "PADS_QSPI", 0x4004_0000, true),
    ("xosc.h", "XOSC", "XOSC", 0x4004_8000, true),
    ("pll.h", "PLL", "PLL_SYS", 0x4005_0000, true),
    ("pll.h", "PLL", "PLL_USB", 0x4005_8000, true),
    (
        "accessctrl.h",
        "ACCESSCTRL",
        "ACCESSCTRL",
        0x4006_0000,
        true,
    ),
    ("busctrl.h", "BUSCTRL", "BUSCTRL", 0x4006_8000, true),
    ("uart.h", "UART", "UART0", 0x4007_0000, true),
    ("uart.h", "UART", "UART1", 0x4007_8000, true),
    ("spi.h", "SPI", "SPI0", 0x4008_0000, true),
    ("spi.h", "SPI", "SPI1", 0x4008_8000, true),
    ("i2c.h", "I2C", "I2C0", 0x4009_0000, true),
    ("i2c.h", "I2C", "I2C1", 0x4009_8000, true),
    ("adc.h", "ADC", "ADC", 0x400a_0000, true),
    ("pwm.h", "PWM", "PWM", 0x400a_8000, true),
    ("timer.h", "TIMER", "TIMER0", 0x400b_0000, true),
    ("timer.h", "TIMER", "TIMER1", 0x400b_8000, true),
    ("hstx_ctrl.h", "HSTX_CTRL", "HSTX_CTRL", 0x400c_0000, true),
    ("xip.h", "XIP", "XIP_CTRL", 0x400c_8000, true),
    ("qmi.h", "QMI", "QMI", 0x400d_0000, true),
    ("watchdog.h", "WATCHDOG", "WATCHDOG", 0x400d_8000, true),
    ("bootram.h", "BOOTRAM", "BOOTRAM", 0x400e_0000, true),
    ("rosc.h", "ROSC", "ROSC", 0x400e_8000, true),
    ("trng.h", "TRNG", "TRNG", 0x400f_0000, true),
    ("sha256.h", "SHA256", "SHA256", 0x400f_8000, true),
    ("powman.h", "POWMAN", "POWMAN", 0x4010_0000, true),
    ("ticks.h", "TICKS", "TICKS", 0x4010_8000, true),
    ("otp.h", "OTP", "OTP", 0x4012_0000, true),
    (
        "glitch_detector.h",
        "GLITCH_DETECTOR",
        "GLITCH_DETECTOR",
        0x4015_8000,
        true,
    ),
    ("tbman.h", "TBMAN", "TBMAN", 0x4016_0000, true),
    ("dma.h", "DMA", "DMA", 0x5000_0000, true),
    ("usb.h", "USB", "USB", 0x5011_0000, true),
    ("pio.h", "PIO", "PIO0", 0x5020_0000, true),
    ("pio.h", "PIO", "PIO1", 0x5030_0000, true),
    ("pio.h", "PIO", "PIO2", 0x5040_0000, true),
    ("xip_aux.h", "XIP_AUX", "XIP_AUX", 0x5050_0000, true),
    ("hstx_fifo.h", "HSTX_FIFO", "HSTX_FIFO", 0x5060_0000, true),
    (
        "coresight_trace.h",
        "CORESIGHT_TRACE",
        "CORESIGHT_TRACE",
        0x5070_0000,
        true,
    ),
    // The SIO has no atomic aliases: it has SET/CLR/XOR registers instead.
    ("sio.h", "SIO", "SIO", 0xd000_0000, false),
];

/// One field of a register, as the header gives it.
#[derive(Debug, Clone)]
struct Field {
    name: String,
    bits: u32,
    access: String,
    /// `None` where the header says `"-"`.
    reset: Option<u32>,
}

/// One register, as the header gives it.
#[derive(Debug, Clone)]
struct Reg {
    name: String,
    offset: u64,
    bits: u32,
    fields: Vec<Field>,
}

impl Reg {
    fn mask(&self, access: &[&str]) -> u32 {
        self.fields
            .iter()
            .filter(|f| access.contains(&f.access.as_str()))
            .fold(0, |m, f| m | f.bits)
    }

    /// The bits whose reset value the header states, and that value.
    fn reset(&self) -> (u32, u32) {
        let mut known = 0;
        let mut value = 0;
        for f in &self.fields {
            if let Some(r) = f.reset {
                known |= f.bits;
                value |= (r << f.bits.trailing_zeros()) & f.bits;
            }
        }
        (known, value)
    }
}

/// `_u(0x…)` or `_u(…)`, as a number.
fn number(value: &str) -> Option<u32> {
    let inner = value.strip_prefix("_u(")?.strip_suffix(')')?;
    match inner.strip_prefix("0x") {
        Some(hex) => u32::from_str_radix(hex, 16).ok(),
        None => inner.parse().ok(),
    }
}

/// Every register `text` (a `hardware/regs` header) describes under `prefix`.
fn parse(text: &str, prefix: &str) -> Vec<Reg> {
    let mut regs: Vec<Reg> = Vec::new();
    // The register the lines being read belong to, and what the header said
    // of it as a whole (for a register with no fields of its own).
    let mut stem = String::new();
    let mut whole: (Option<String>, Option<u32>) = (None, None);
    let finish = |regs: &mut Vec<Reg>, whole: &mut (Option<String>, Option<u32>)| {
        if let Some(reg) = regs.last_mut()
            && reg.fields.is_empty()
            && let Some(access) = whole.0.take()
        {
            reg.fields.push(Field {
                name: String::new(),
                bits: reg.bits,
                access,
                reset: whole.1,
            });
        }
        *whole = (None, None);
    };
    for line in text.lines() {
        let mut words = line.split_whitespace();
        if words.next() != Some("#define") {
            continue;
        }
        let (Some(name), Some(value)) = (words.next(), words.next()) else {
            continue;
        };
        let Some(local) = name.strip_prefix(prefix).and_then(|n| n.strip_prefix('_')) else {
            continue;
        };
        if let Some(reg) = local.strip_suffix("_OFFSET")
            && let Some(offset) = number(value)
        {
            finish(&mut regs, &mut whole);
            stem = reg.to_string();
            regs.push(Reg {
                name: reg.to_string(),
                offset: u64::from(offset),
                bits: 0,
                fields: Vec::new(),
            });
            continue;
        }
        let Some(rest) = local
            .strip_prefix(stem.as_str())
            .and_then(|n| n.strip_prefix('_'))
        else {
            continue;
        };
        let Some(reg) = regs.last_mut() else { continue };
        match rest {
            "BITS" => reg.bits = number(value).unwrap_or(0),
            "RESET" => whole.1 = number(value),
            "ACCESS" => whole.0 = Some(value.trim_matches('"').to_string()),
            "MSB" | "LSB" => {}
            _ if rest.contains("_VALUE_") => {}
            _ => {
                let (field, what) = match rest.rsplit_once('_') {
                    Some(pair) => pair,
                    None => continue,
                };
                if !matches!(what, "BITS" | "RESET" | "ACCESS") {
                    continue;
                }
                if reg.fields.last().is_none_or(|f| f.name != field) {
                    reg.fields.push(Field {
                        name: field.to_string(),
                        bits: 0,
                        access: String::new(),
                        reset: None,
                    });
                }
                let f = reg.fields.last_mut().expect("just pushed");
                match what {
                    "BITS" => f.bits = number(value).unwrap_or(0),
                    "RESET" => f.reset = number(value),
                    _ => f.access = value.trim_matches('"').to_string(),
                }
            }
        }
    }
    finish(&mut regs, &mut whole);
    regs
}

/// The RP2 family composed alone, which registers what its boards name.
fn family() -> Catalog {
    let mut c = Catalog::new();
    super::register(&mut c).expect("the RP2 family composes");
    c
}

/// A board with every block out of reset.
fn fresh() -> Machine {
    let machine = family()
        .build("rp2350a", &[("bootrom", &[0u8; 0x8000]), ("firmware", &[])])
        .map(|(machine, _)| machine)
        .expect("the catalog board");
    let space = machine.space("mem").expect("its bus");
    // RESETS.RESET, through the CLR alias.
    space
        .write(0x4002_3000, Width::U32, 0xffff_ffff, FIRMWARE)
        .expect("RESETS answers");
    machine
}

fn peek(machine: &Machine, addr: u64) -> Result<u32, String> {
    machine
        .space("mem")
        .expect("its bus")
        .read(
            addr,
            Width::U32,
            MemAttrs::DEBUG.with_secure(true).with_privileged(true),
        )
        .map(|v| v as u32)
        .map_err(|e| format!("{e:?}"))
}

fn poke(machine: &Machine, addr: u64, value: u32) -> Result<(), String> {
    machine
        .space("mem")
        .expect("its bus")
        .write(addr, Width::U32, u64::from(value), FIRMWARE)
        .map_err(|e| format!("{e:?}"))
}

/// One disagreement between the model and the header.
#[derive(Debug, Clone)]
struct Mismatch {
    block: &'static str,
    reg: String,
    /// `reset`, `reserved`, `rw-ones`, `rw-zeros`, `set`, `clr`, `xor`,
    /// `ro-stores`, `fault`, `panic`.
    kind: &'static str,
    /// The bits concerned.
    mask: u32,
    detail: String,
}

/// What a block needs in bits 31:16 of every write for it to land, and the
/// registers exempt from it: ACCESSCTRL's `0xacce` (§10.6) and POWMAN's
/// `0x5afe` (§6.4), each carried through the aliases too.
fn password(block: &str, reg: &Reg) -> u32 {
    match block {
        "ACCESSCTRL" if !reg.name.starts_with("GPIO_NSMASK") => 0xacce_0000,
        // "All registers with address offsets up to and including 0xac".
        "POWMAN" if reg.offset <= 0xac => 0x5afe_0000,
        _ => 0,
    }
}

/// Compare one register on a machine of its own.
fn sweep_reg(block: &'static str, base: u64, aliases: bool, reg: &Reg, out: &mut Vec<Mismatch>) {
    let mut note = |kind: &'static str, mask: u32, detail: String| {
        out.push(Mismatch {
            block,
            reg: reg.name.clone(),
            kind,
            mask,
            detail,
        });
    };
    let machine = fresh();
    let addr = base + reg.offset;
    let at_reset = match peek(&machine, addr) {
        Ok(v) => v,
        Err(e) => {
            note("fault", !0, format!("read: {e}"));
            return;
        }
    };
    let (known, value) = reg.reset();
    if (at_reset ^ value) & known != 0 {
        note(
            "reset",
            (at_reset ^ value) & known,
            format!("header {value:#010x}, model {at_reset:#010x}"),
        );
    }
    if at_reset & !reg.bits != 0 {
        note(
            "reserved",
            at_reset & !reg.bits,
            format!("reads {at_reset:#010x} at reset, BITS {:#010x}", reg.bits),
        );
    }
    let rw = reg.mask(&["RW"]);
    let ro = reg.mask(&["RO"]);
    let key = password(block, reg);
    let step = |alias: u64, data: u32| -> Result<u32, String> {
        let data = if key != 0 { data & 0xffff | key } else { data };
        poke(&machine, addr + alias, data)?;
        peek(&machine, addr)
    };
    let ones = match step(0, 0xffff_ffff) {
        Ok(v) => v,
        Err(e) => {
            note("fault", !0, format!("write of ones: {e}"));
            return;
        }
    };
    if ones & !reg.bits != 0 {
        note(
            "reserved",
            ones & !reg.bits,
            format!("reads {ones:#010x} after ones, BITS {:#010x}", reg.bits),
        );
    }
    if !ones & rw != 0 {
        note("rw-ones", !ones & rw, format!("reads {ones:#010x}"));
    }
    let zeros = match step(0, 0) {
        Ok(v) => v,
        Err(e) => {
            note("fault", !0, format!("write of zeros: {e}"));
            return;
        }
    };
    if zeros & rw != 0 {
        note("rw-zeros", zeros & rw, format!("reads {zeros:#010x}"));
    }
    // A read-only bit that is 0 at reset, 1 after ones and 0 after zeros is
    // being stored.
    let stored = ones & !zeros & !at_reset & ro;
    if stored != 0 {
        note(
            "ro-stores",
            stored,
            format!("{ones:#010x} then {zeros:#010x}"),
        );
    }
    if !aliases || rw == 0 {
        return;
    }
    for (kind, alias, data, want) in [
        ("set", 0x2000u64, rw, rw),
        ("clr", 0x3000, rw, 0),
        ("xor", 0x1000, rw, rw),
    ] {
        match step(alias, data) {
            Ok(v) if v & rw != want => note(kind, (v ^ want) & rw, format!("reads {v:#010x}")),
            Ok(_) => {}
            Err(e) => {
                note("fault", !0, format!("{kind} alias: {e}"));
                return;
            }
        }
    }
}

/// `(instance or prefix ending in `*`, register name or prefix ending in
/// `*`, kind or `*`, why)`: mismatches that are not model defects.
///
/// "Live" means the header gives the value a flop holds at reset while the
/// register reads a status the running chip has already changed — a FIFO
/// that is empty, a pin that is low, a domain that is powered.
const ALLOW: &[(&str, &str, &str, &str)] = &[
    // -- How the sweep itself works --------------------------------------
    (
        "RESETS",
        "RESET",
        "reset",
        "the sweep has just taken every block out of reset",
    ),
    (
        "RESETS",
        "RESET_DONE",
        "reset",
        "the sweep has just taken every block out of reset",
    ),
    // -- Live status -------------------------------------------------------
    (
        "CLOCKS",
        "ENABLED*",
        "reset",
        "live: every clock runs out of reset (WAKE_EN all ones)",
    ),
    (
        "PSM",
        "DONE",
        "reset",
        "live: the power-on state machine has finished",
    ),
    (
        "IO_BANK0",
        "INTR*",
        "reset",
        "live: LEVEL_LOW of every pin, pulled low (§9.11.1)",
    ),
    (
        "IO_QSPI",
        "INTR",
        "reset",
        "live: the QSPI pins' levels, SS and SD pulled up",
    ),
    (
        "IO_QSPI",
        "GPIO_QSPI_*_STATUS",
        "reset",
        "live: the pin's input, pulled up",
    ),
    ("ADC", "FCS", "reset", "live: FCS.EMPTY, the FIFO is empty"),
    (
        "PIO*",
        "INTR",
        "reset",
        "live: SMn_TXNFULL, the TX FIFOs are not full",
    ),
    (
        "QMI",
        "DIRECT_CSR",
        "reset",
        "live: TXEMPTY and RXEMPTY, the FIFOs are empty",
    ),
    (
        "ROSC",
        "STATUS",
        "reset",
        "live: ENABLED, STABLE and DIV_RUNNING once running",
    ),
    (
        "ROSC",
        "COUNT",
        "*",
        "a down-counter at the oscillator's rate (§8.3.9)",
    ),
    (
        "XOSC",
        "COUNT",
        "*",
        "a down-counter at the crystal's rate (§8.2.4)",
    ),
    (
        "OTP",
        "DBG",
        "reset",
        "live: ROSC_UP_SEEN, the ring oscillator came up at power-on",
    ),
    (
        "SIO",
        "GPIO_HI_IN",
        "reset",
        "live: the QSPI pins SS, SD2 and SD3, pulled up",
    ),
    (
        "POWMAN",
        "VREG_STS",
        "reset",
        "live: VOUT_OK, the regulator is in regulation",
    ),
    (
        "POWMAN",
        "CHIP_RESET",
        "reset",
        "live: HAD_POR, the last reset was power-on",
    ),
    (
        "POWMAN",
        "STATE",
        "reset",
        "the header's 0xf is every domain down before power-up; CURRENT reads 0 running",
    ),
    (
        "POWMAN",
        "STATE",
        "ro-stores",
        "writing REQ moves CURRENT: the request is carried out at once",
    ),
    (
        "POWMAN",
        "TIMER",
        "ro-stores",
        "RUN with a source selects it: USING_XOSC/USING_LPOSC follow",
    ),
    ("TICKS", "*_CTRL", "ro-stores", "RUNNING follows ENABLE"),
    (
        "DMA",
        "CH*_DBG_CTDREQ",
        "reset",
        "live: TREQ_SEL 0 is PIO0 TX0, whose DREQ is high on an empty FIFO",
    ),
    // -- Values the model decides, documented in the module ----------------
    (
        "SYSINFO",
        "PACKAGE_SEL",
        "reset",
        "1 is the QFN-60 RP2350A this board is (the `package-sel` property)",
    ),
    (
        "CLOCKS",
        "CLK_SYS_SELECTED",
        "reset",
        "CLK_SYS_CTRL resets to aux/ROSC on A3 and later (§8.1.1; clocks.rs)",
    ),
    (
        "BUSCTRL",
        "BUS_PRIORITY_ACK",
        "reset",
        "no priority change is ever pending, so it reads acknowledged",
    ),
    (
        "TIMER*",
        "DBGPAUSE",
        "reserved",
        "the header's register reset is 0x7 over BITS 0x6; the model reads the reset value",
    ),
    // -- Side effects the datasheet documents ------------------------------
    (
        "ACCESSCTRL",
        "LOCK",
        "*",
        "LOCK bits are set-only until reset (§10.6.3)",
    ),
    (
        "GLITCH_DETECTOR",
        "LOCK",
        "*",
        "set-only until reset (§10.9)",
    ),
    (
        "OTP",
        "SW_LOCK*",
        "*",
        "a software lock only ever increases (§13.5.2)",
    ),
    ("OTP", "DEBUGEN_LOCK", "*", "set-only until reset"),
    (
        "OTP",
        "BOOTDIS",
        "*",
        "NEXT ORs writes into its contents; NOW is write-one-to-clear",
    ),
    (
        "POWMAN",
        "BOOTDIS",
        "*",
        "NEXT ORs writes into its contents; NOW is write-one-to-clear",
    ),
    (
        "POWMAN",
        "VREG_CTRL",
        "*",
        "UNLOCK cannot be relocked; ISOLATE/RST_N are what it unlocks",
    ),
    ("BOOTRAM", "WRITE_ONCE*", "*", "bits are set-only (§4.3)"),
    (
        "BOOTRAM",
        "BOOTLOCK*",
        "*",
        "a read claims the lock, a write releases it, like SIO spinlocks",
    ),
    (
        "SIO",
        "SPINLOCK*",
        "*",
        "a read claims the lock and returns 1 << n; any write releases it (§3.1.4)",
    ),
    (
        "SIO",
        "INTERP*_ACCUM*_ADD",
        "*",
        "a write adds to ACCUMn; a read is the shifted, masked result",
    ),
    (
        "SIO",
        "DOORBELL_*_SET",
        "*",
        "a write sets doorbells; there is no way to clear them here",
    ),
    (
        "SIO",
        "RISCV_SOFTIRQ",
        "*",
        "write-one-to-set and write-one-to-clear halves (§3.1.11)",
    ),
    (
        "XOSC",
        "DORMANT",
        "*",
        "only the \"dormant\" and \"wake\" magic values are stored",
    ),
    (
        "ROSC",
        "DORMANT",
        "*",
        "only the \"coma\" and \"wake\" magic values are stored",
    ),
    (
        "XIP_CTRL",
        "CTRL",
        "*",
        "POWER_DOWN forces EN_SECURE and EN_NONSECURE to 0 (§4.4.5)",
    ),
    (
        "WATCHDOG",
        "CTRL",
        "*",
        "TRIGGER resets the chip, ENABLE with it",
    ),
    (
        "TIMER*",
        "LOCKED",
        "*",
        "write one to lock, until reset (§12.8.5)",
    ),
    (
        "DMA",
        "SECCFG_CH*",
        "*",
        "LOCK makes the register read-only until reset (§12.6.6.3)",
    ),
    (
        "DMA",
        "CH*_TRANS_COUNT",
        "*",
        "a write sets the reload value, a read is the live count (§12.6.10)",
    ),
    (
        "DMA",
        "CH*_AL*_TRANS_COUNT*",
        "*",
        "a write sets the reload value, a read is the live count (§12.6.10)",
    ),
    (
        "DMA",
        "CH*_AL*_CTRL",
        "*",
        "the header gives the alias as a whole RW word; AHB_ERROR and BUSY are RO, the error flags WC",
    ),
    (
        "TRNG",
        "RNG_ICR",
        "*",
        "write one to clear an interrupt; reads zero",
    ),
    (
        "TRNG",
        "AUTOCORR_STATISTIC",
        "*",
        "the statistic counters: reset by RST_BITS_COUNTER, not written",
    ),
    ("TRNG", "TRNG_SW_RESET", "*", "a self-clearing strobe"),
    ("TRNG", "RST_BITS_COUNTER", "*", "a self-clearing strobe"),
    (
        "CORESIGHT_TRACE",
        "CTRL_STATUS",
        "*",
        "OVERFLOW is write-one-to-clear and nothing overflows",
    ),
    (
        "SPI*",
        "SSPCPSR",
        "*",
        "PL022 TRM: CPSDVSR is even, its bit 0 reads zero",
    ),
    (
        "I2C*",
        "IC_DATA_CMD",
        "*",
        "a write pushes the TX FIFO, a read pops RX",
    ),
    (
        "I2C*",
        "IC_*_TL",
        "*",
        "DW_apb_i2c clamps a threshold to the FIFO depth less one",
    ),
    ("I2C*", "IC_ENABLE", "*", "ABORT is self-clearing"),
    (
        "I2C*",
        "IC_CON",
        "*",
        "§12.2 IC_CON: hardware turns SPEED 0 or 3 into IC_MAX_SPEED_MODE, fast",
    ),
    (
        "I2C*",
        "IC_*S_SCL_HCNT",
        "*",
        "§12.2: hardware turns a write below 6 into 6",
    ),
    (
        "I2C*",
        "IC_*S_SCL_LCNT",
        "*",
        "§12.2: hardware turns a write below 8 into 8",
    ),
    (
        "I2C*",
        "IC_FS_SPKLEN",
        "*",
        "§12.2: hardware turns a write below 1 into 1",
    ),
    (
        "PIO*",
        "SM*_INSTR",
        "*",
        "a write executes the instruction; a read is the current one",
    ),
    (
        "PIO*",
        "RXF*_PUTGET*",
        "*",
        "only reachable with SHIFTCTRL.FJOIN_RX_PUT/GET set",
    ),
    (
        "PIO*",
        "SM*_SHIFTCTRL",
        "*",
        "FJOIN_RX_PUT/GET clear FJOIN_TX and FJOIN_RX (§11.7)",
    ),
    // -- The package --------------------------------------------------------
    (
        "SIO",
        "GPIO_OUT",
        "*",
        "an RP2350A has GPIO 0-29: bits 31:30 name pins it does not have",
    ),
    (
        "SIO",
        "GPIO_OE",
        "*",
        "an RP2350A has GPIO 0-29: bits 31:30 name pins it does not have",
    ),
    ("SIO", "GPIO_HI_OUT", "*", "an RP2350A has no GPIO 32-47"),
    ("SIO", "GPIO_HI_OE", "*", "an RP2350A has no GPIO 32-47"),
];

/// Whether `text` matches `pattern`, where `*` stands for any run.
fn glob(pattern: &str, text: &str) -> bool {
    match pattern.split_once('*') {
        None => pattern == text,
        Some((head, tail)) => {
            let Some(rest) = text.strip_prefix(head) else {
                return false;
            };
            (0..=rest.len()).any(|i| rest.is_char_boundary(i) && glob(tail, &rest[i..]))
        }
    }
}

fn allowed(m: &Mismatch) -> Option<usize> {
    ALLOW.iter().position(|(block, reg, kind, _)| {
        glob(block, m.block) && glob(reg, &m.reg) && (*kind == "*" || *kind == m.kind)
    })
}

#[test]
fn every_register_agrees_with_the_sdk_headers() {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        std::eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return;
    };
    let headers =
        PathBuf::from(dir).join("pico-sdk/src/rp2350/hardware_regs/include/hardware/regs");
    let only = std::env::var("RSEMU_REGSWEEP_BLOCK").ok();
    let mut found = Vec::new();
    let mut registers = 0usize;
    let mut per_block: BTreeMap<&str, usize> = BTreeMap::new();
    for &(header, prefix, name, base, aliases) in BLOCKS {
        if only.as_deref().is_some_and(|o| o != name) {
            continue;
        }
        let text = std::fs::read_to_string(headers.join(header))
            .unwrap_or_else(|e| panic!("{header}: {e}"));
        let regs = parse(&text, prefix);
        assert!(!regs.is_empty(), "{header}: no registers under {prefix}");
        per_block.insert(name, regs.len());
        for reg in &regs {
            registers += 1;
            let mut out = Vec::new();
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                sweep_reg(name, base, aliases, reg, &mut out);
            }));
            if result.is_err() {
                out.push(Mismatch {
                    block: name,
                    reg: reg.name.clone(),
                    kind: "panic",
                    mask: !0,
                    detail: "the model panicked".to_string(),
                });
            }
            found.append(&mut out);
        }
    }
    let mut used = std::vec![false; ALLOW.len()];
    let mut defects = Vec::new();
    let mut summary: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
    for m in &found {
        let entry = summary.entry(m.block).or_default();
        match allowed(m) {
            Some(i) => {
                used[i] = true;
                entry.1 += 1;
            }
            None => {
                entry.0 += 1;
                defects.push(m);
            }
        }
    }
    std::eprintln!("{registers} registers in {} blocks", per_block.len());
    for (block, count) in &per_block {
        let (bad, ok) = summary.get(block).copied().unwrap_or_default();
        std::eprintln!("  {block:16} {count:4} registers, {bad:3} mismatches, {ok:3} allowed");
    }
    for m in &defects {
        std::eprintln!(
            "{:16} {:28} {:9} {:#010x}  {}",
            m.block,
            m.reg,
            m.kind,
            m.mask,
            m.detail
        );
    }
    let stale: Vec<_> = ALLOW
        .iter()
        .zip(&used)
        .filter(|(_, used)| !**used)
        .map(|(a, _)| a)
        .collect();
    assert!(
        only.is_some() || stale.is_empty(),
        "allow-list entries that match nothing: {stale:?}"
    );
    assert!(defects.is_empty(), "{} mismatches", defects.len());
}

#[test]
fn the_parser_reads_fields_whole_registers_and_unknown_resets() {
    let text = "\
#define B_A_OFFSET _u(0x00000004)
#define B_A_BITS   _u(0x00000113)
#define B_A_RESET  _u(0x00000001)
#define B_A_X_RESET  \"-\"
#define B_A_X_BITS   _u(0x00000100)
#define B_A_X_MSB    _u(8)
#define B_A_X_LSB    _u(8)
#define B_A_X_ACCESS \"RO\"
#define B_A_MODE_SEL_RESET  _u(0x1)
#define B_A_MODE_SEL_BITS   _u(0x00000003)
#define B_A_MODE_SEL_ACCESS \"RW\"
#define B_A_MODE_SEL_VALUE_FAST _u(0x2)
#define B_W_OFFSET _u(0x00000008)
#define B_W_BITS   _u(0xffffffff)
#define B_W_RESET  _u(0x00000000)
#define B_W_MSB    _u(31)
#define B_W_LSB    _u(0)
#define B_W_ACCESS \"WC\"
";
    let regs = parse(text, "B");
    assert_eq!(regs.len(), 2);
    assert_eq!((regs[0].offset, regs[0].bits), (4, 0x113));
    assert_eq!(regs[0].fields.len(), 2);
    assert_eq!(regs[0].mask(&["RW"]), 3);
    assert_eq!(regs[0].mask(&["RO"]), 0x100);
    assert_eq!(regs[0].reset(), (3, 1));
    assert_eq!(regs[1].mask(&["WC"]), 0xffff_ffff);
    assert_eq!(regs[1].reset(), (0xffff_ffff, 0));
}

#[test]
fn a_pattern_matches_with_a_star_anywhere() {
    assert!(glob("CH*_AL*_CTRL", "CH12_AL3_CTRL"));
    assert!(glob("*_CTRL", "PROC0_CTRL"));
    assert!(glob("SPI*", "SPI1"));
    assert!(!glob("CH*_AL*_CTRL", "CH12_AL3_CTRL_TRIG"));
    assert!(!glob("LOCK", "LOCKED"));
}
