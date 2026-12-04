//! **The RISC-V twin of `tests/rp2350_i2c_fidelity.rs`**: the same fixture
//! source, built for the Hazard3 cores (`build-sdk-riscv/`), on the
//! `rp2350a-riscv` board, held to the same assertions — the firmware is
//! architecture-neutral C. Only the board's name and the corpus directory
//! differ from that file; keep the two in step. What follows is that file's
//! own account.
//!
//! What the RP2350 datasheet's I2C chapter says the DW_apb_i2c does beyond
//! moving bytes, on the `rp2350a` board: pico-sdk firmware
//! (`tests/fixtures/rp2350-sdk/i2c_fidelity.c`) started by the real boot
//! ROM, with I2C0 and I2C1 on one pair of nets, an AT24C EEPROM on I2C0's
//! bus, and a PIO pin on the SDA net.
//!
//! * **Two masters starting together** (§12.2.8): let go two cycles apart —
//!   inside the `IC_FS_SPKLEN + 2` cycles a master's input path takes to
//!   see the other's START — both START, and the one sending a one where the
//!   other sends a zero (0x51 against 0x50, at the address's last bit) gets
//!   `ARB_LOST`, then the winner's STOP as its own `STOP_DET`. Let go 20 µs
//!   apart, the second waits for the bus and then finds nobody at its
//!   address. The winner's bytes reach the EEPROM both times.
//! * **The START byte** (§12.2.6.4): `IC_TAR.SPECIAL` with `GC_OR_START`
//!   puts `0000 0001`, a dummy acknowledge and a repeated START before the
//!   address — a START and a byte more on the wire, about 115 µs at
//!   100 kHz — and the EEPROM gets the write; with `IC_RESTART_EN` clear it
//!   is `ABRT_SBYTE_NORSTRT`, which a read of `IC_CLR_TX_ABRT` cannot clear
//!   until the cause is gone.
//! * **Disabling** (§12.2.10.3; the `IC_ENABLE` and `IC_ENABLE_STATUS`
//!   fields; the DW_apb_i2c databook): after `i2c_write_blocking(nostop)` a
//!   disabled master stays active — `IC_EN`, `MST_ACTIVITY` and `TX_EMPTY`
//!   up, SCL held low, `ACTIVITY` surviving `IC_CLR_ACTIVITY` — and the read
//!   that follows gets its bytes; a command with STOP disabled while its
//!   address is on the wire finishes, STOP and all (about 21 SCL periods),
//!   before `IC_EN` falls. I2C1, a slave disabled after two bytes of a
//!   write, reads `IC_EN` until it NACKs the third (`ABRT_TXDATA_NOACK` on
//!   I2C0), then `SLV_DISABLED_WHILE_BUSY | SLV_RX_DATA_LOST`.
//! * **Spike suppression** (§12.2.11): a PIO program pulls SDA low under a
//!   high clock for exactly `IC_FS_SPKLEN` cycles (56, as pico-sdk sets it at
//!   100 kHz) and then for one more. The slave sees nothing of the first and
//!   a START and a STOP in the second — and so does I2C0, a master with its
//!   slave disabled: the filters are on its input path too.
//! * **I2C0 on the QSPI bank** (Table 679, function 3 on USB DP and DM):
//!   with its Bank 0 pins unmuxed the write times out (−2); muxed to DP/DM,
//!   the EEPROM's pull-ups come with it and the write and read-back work.
//! * **Writes the hardware corrects**: `IC_FS_SCL_HCNT` 1 reads 6,
//!   `IC_FS_SCL_LCNT` 1 reads 8, `IC_CON.SPEED` 0 reads 2.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_i2c_fidelity -- --nocapture
//! ```

#![cfg(all(feature = "machine-rp2350a-riscv", feature = "dev-at24c"))]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The board this file is about, and where its firmware was built.
const BOARD: &str = "rp2350a-riscv";
const BUILD: &str = "build-sdk-riscv";

/// What the breadboard adds: the EEPROM, and two I2C nets — SDA on GP4,
/// GP6 and GP8, SCL on GP5 and GP7 — each written both ways, with its
/// pull-up.
const BREADBOARD: &str = r#"
  object eeprom "atmel.at24c" { clock = xtal / 12000, bus = "i2c0", chip = 0, write-ticks = 5 }
  wire io_bank0.gpio6  -> io_bank0.gpio4 { pull = "up" }
  wire io_bank0.gpio8  -> io_bank0.gpio4 { pull = "up" }
  wire io_bank0.gpio4  -> io_bank0.gpio6
  wire io_bank0.gpio4  -> io_bank0.gpio8
  wire io_bank0.gpio7  -> io_bank0.gpio5 { pull = "up" }
  wire io_bank0.gpio5  -> io_bank0.gpio7
}
"#;

fn source() -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let body = entry
        .source
        .trim_end()
        .strip_suffix('}')
        .expect("a machine block ends with a brace");
    format!("{body}{BREADBOARD}")
}

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join(BUILD).join("i2c_fidelity.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/i2c_fidelity.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

#[test]
fn contention_the_start_byte_spikes_and_the_qspi_bank() {
    let Some(dir) = corpus() else { return };
    let firmware =
        std::fs::read(dir.join(BUILD).join("i2c_fidelity.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(BOARD, &source(), &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");

    let mut out = String::new();
    for _ in 0..3000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("done\r\n") {
            break;
        }
    }
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    let has = |line: &str| {
        assert!(out.lines().any(|l| l == line), "missing {line:?} in {out}");
    };

    // I2C1 loses at the address's last bit (ARB_LOST is bit 12) and sees
    // I2C0's STOP; apart, it waits and is NACKed (ABRT_7B_ADDR_NOACK).
    has("contend same abort1=1 stop0=1 i2c0=0 i2c1=1000 stop1=1");
    has("contend late abort1=1 stop0=1 i2c0=0 i2c1=1 stop1=1");
    has("eeprom 20 'AB'");

    // A START and a byte more: eleven SCL periods of 1564 cycles at
    // 150 MHz (HCNT + SPKLEN + 7 high, LCNT + 1 low; §12.2.14.1).
    let line = out
        .lines()
        .find(|l| l.starts_with("sbyte extra_us="))
        .unwrap_or_else(|| panic!("no START byte line in {out}"));
    assert!(line.ends_with(" 'SB'"), "{line}");
    let extra: i64 = line["sbyte extra_us=".len()..]
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!(
        (105..=125).contains(&extra),
        "the START byte took {extra} us"
    );
    has("sbyte norestart abrt=200 again=1 fixed=1");

    has("disable held en=1 mst=1 tx_empty=1 scl=0 activity=1");
    has("disable read=2 'DH'");
    // START, address, data and STOP: 21 SCL periods of about 10.4 us,
    // from the command's write to IC_EN falling.
    let line = out
        .lines()
        .find(|l| l.starts_with("disable stop "))
        .unwrap_or_else(|| panic!("no disable-stop line in {out}"));
    assert!(
        line.starts_with("disable stop en=1 off=1 us=") && line.ends_with(" stop=1 abrt=0"),
        "{line}"
    );
    let us: u32 = line["disable stop en=1 off=1 us=".len()..]
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((190..=235).contains(&us), "IC_EN fell after {us} us");
    has("slave disable enstat0=7 abrt0=8 off=1 enstat=6 rxflr=0");

    has("pulse 56 spklen=56: start=0 stop=0 master start=0 stop=0");
    has("pulse 57 spklen=56: start=1 stop=1 master start=1 stop=1");

    has("qspi before=-2 write=3 'QS'");
    has("clamp hcnt=6 lcnt=8 speed=2");
}
