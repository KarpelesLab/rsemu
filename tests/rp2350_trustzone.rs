//! TrustZone on the `rp2350a` board, with real firmware: a Secure pico-sdk
//! image built `-mcmse` (`tests/fixtures/rp2350-sdk/trustzone.c`) that
//! programs the SAU, opens TIMER0 in ACCESSCTRL, routes its interrupt to
//! Non-secure state in `NVIC_ITNS`, and `BLXNS`-calls a Non-secure program
//! (`trustzone_ns.S`) it copied into Non-secure RAM. That program calls back
//! through an `SG` veneer (`cmse_nonsecure_entry`), takes its own timer
//! interrupt, calls back again and returns through `FNC_RETURN`; a second
//! Non-secure function then reads Secure memory and the Secure side reports
//! the SecureFault. Everything it prints goes out on UART0.
//!
//! And the boot ROM alone: with a blank flash it now reaches its Non-secure
//! USB bootloader, which needed the Non-secure state to exist.
//!
//! Neither the ROM nor the built fixture is in this repository; the tests
//! run when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_trustzone -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    Some(PathBuf::from(dir))
}

/// The catalog's `rp2350a` around `rom` and `firmware` as silicon
/// `revision`: the machine, its two cores and its console.
fn board(
    rom: Vec<u8>,
    firmware: Vec<u8>,
    revision: u64,
) -> (Machine, Vec<Arc<ArmV7m>>, Arc<CharPort>) {
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings)
        .with_param("revision", revision.to_string());
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    (machine, cores.all(), console)
}

#[test]
fn a_secure_image_calls_a_non_secure_world_and_back() {
    let Some(dir) = corpus() else { return };
    let Ok(firmware) = std::fs::read(dir.join("build-sdk/trustzone.bin")) else {
        eprintln!("build-sdk/trustzone.bin is not built: skipping");
        return;
    };
    for (rom, revision) in [("bootrom-a2", 2), ("bootrom-a4", 3)] {
        let image =
            std::fs::read(dir.join(rom).join("bootrom-combined.bin")).expect("the boot ROM image");
        let (mut machine, _cpus, console) = board(image, firmware.clone(), revision);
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
        println!("{rom}:\n{out}");
        let lines: Vec<&str> = out.lines().map(str::trim_end).collect();
        let at = |text: &str| {
            lines
                .iter()
                .position(|l| *l == text)
                .unwrap_or_else(|| panic!("{rom}: no `{text}` in {out:?}"))
        };
        // In order: the Non-secure program ran and reached the gateway, took
        // its own interrupt, returned its result through FNC_RETURN, and its
        // read of Secure memory was an AUVIOL SecureFault at that address.
        let start = at("trustzone: start");
        let hello = at("ns: hello ns_caller=1");
        let irq = at("ns: timer irq 1234");
        let back = at("s: back 1234 calls=2");
        // ACCESSCTRL: TIMER0 was opened and the Non-secure program used it;
        // TIMER1 was not, and its read never reached the timer — a precise
        // BusFault at that address, taken in Secure state, which resumed the
        // Non-secure code past the load.
        let granted = at("s: accessctrl timer0=ff timer1=fc");
        let denied = at("s: denied dead cfsr=00008200 bfar=400b8028");
        let secure = at("s: timer1 readable");
        let fault = at("s: securefault sfsr=00000048 sfar=20000100");
        assert!(
            start < granted
                && granted < hello
                && hello < irq
                && irq < back
                && back < denied
                && denied < secure
                && secure < fault,
            "{out:?}"
        );
        assert!(!out.contains("no fault"), "{out:?}");
        // TT on the Non-secure RAM, from Secure state: SAU region 0,
        // readable and writable, Non-secure.
        assert!(out.contains("tt=003e0000"), "{out:?}");
    }
}

/// With nothing in flash the ROM goes for its USB bootloader, which runs in
/// Non-secure state: it has to get there, and stay there.
#[test]
fn a_blank_flash_reaches_the_non_secure_bootloader() {
    let Some(dir) = corpus() else { return };
    for (name, revision) in [("bootrom-a2", 2), ("bootrom-a4", 3)] {
        let rom =
            std::fs::read(dir.join(name).join("bootrom-combined.bin")).expect("the boot ROM image");
        let (mut machine, cpus, _console) = board(rom, vec![0xff; 0x1000], revision);
        let cpu = &cpus[0];
        let mut reached = false;
        for _ in 0..3000 {
            machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            if cpu.non_secure() {
                reached = true;
                break;
            }
        }
        let regs = cpu.regs();
        let faults = cpu.with_sys(|s| (s.cfsr, s.hfsr, s.sfsr, s.sfar, s.bfar));
        assert!(
            reached,
            "{name}: core 0 never left Secure state: {regs} msp={:#x} \
             (cfsr, hfsr, sfsr, sfar, bfar)={faults:x?}",
            regs.msp
        );
        // Non-secure, in the ROM's Non-secure half, and still there 200 ms
        // on: not faulted, not locked up, not back in a Secure handler.
        for _ in 0..200 {
            machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
        }
        let regs = cpu.regs();
        let faults = cpu.with_sys(|s| (s.cfsr, s.hfsr, s.sfsr));
        println!(
            "{name}: nsboot after 200 ms: ns={} pc={:#x} ipsr={} (cfsr, hfsr, sfsr)={faults:x?}",
            cpu.non_secure(),
            regs.r[15],
            regs.xpsr & 0x1ff
        );
        assert!(cpu.non_secure(), "{name}: {regs}");
        assert_eq!(faults, (0, 0, 0), "{name}: a fault on the way: {regs}");
        assert_eq!(regs.xpsr & 0x1ff, 0, "{name}: in a handler: {regs}");
        assert!((0x4000..0x7e00).contains(&regs.r[15]), "{name}: {regs}");
    }
}
