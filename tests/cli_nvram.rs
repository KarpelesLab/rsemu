//! `rsemu run` keeps a cartridge's battery save between runs.
//!
//! The cartridge is a synthetic Game Boy MBC3 with RAM, a battery and the
//! clock (type `$10`), whose program adds one to the first byte of its RAM and
//! stops. Run twice, the second run has to see what the first one saved: the
//! byte goes 0, 1, 2. The file is beside the image, as `<name>.sav`, and holds
//! the raw RAM followed by the clock's 24-byte trailer.

#![cfg(all(feature = "cli", feature = "std", feature = "machine-gameboy"))]

use std::path::{Path, PathBuf};
use std::process::Command;

/// A fresh scratch directory nobody else in this run will pick.
fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("rsemu-nvram-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("the scratch directory is writable");
    dir
}

/// Run the binary and hand back its exit code and stderr.
fn run(args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_rsemu"))
        .args(args)
        .output()
        .expect("the binary this test was built alongside");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `ld a,$0a; ld ($0000),a` enables the RAM; `ld a,($a000); inc a;
/// ld ($a000),a` bumps its first byte; `jr -2` stops there.
const BUMP: [u8; 14] = [
    0x3e, 0x0a, 0xea, 0x00, 0x00, // enable cartridge RAM
    0xfa, 0x00, 0xa0, 0x3c, 0xea, 0x00, 0xa0, // RAM[0] += 1
    0x18, 0xfe, // and spin
];

/// RAM size byte `$02`: 8 KiB, one bank.
const RAM: usize = 8 * 1024;

fn cartridge(dir: &Path) -> PathBuf {
    let cart = dir.join("bump.gb");
    std::fs::write(
        &cart,
        rsemu::dev::gb::cart::synthetic_image(2, 0x10, 0x02, &BUMP),
    )
    .expect("writable");
    cart
}

fn run_cart(cart: &Path, extra: &[&str]) -> (Option<i32>, String) {
    let media = format!("cart={}", cart.display());
    let mut args = vec![
        "run",
        "gameboy",
        "--headless",
        "--media",
        &media,
        "--for",
        "50ms",
    ];
    args.extend_from_slice(extra);
    run(&args)
}

#[test]
fn a_battery_save_written_by_one_run_is_seen_by_the_next() {
    let dir = scratch("again");
    let cart = cartridge(&dir);
    let save = dir.join("bump.sav");

    let (code, stderr) = run_cart(&cart, &[]);
    assert_eq!(code, Some(0), "{stderr}");
    let first = std::fs::read(&save).expect("the run wrote its battery save");
    assert_eq!(first.len(), RAM + 24, "the RAM, then the clock's trailer");
    assert_eq!(first[0], 1, "the game bumped a zeroed byte");
    assert_eq!(&first[RAM..RAM + 4], b"rRTC");

    let (code, stderr) = run_cart(&cart, &[]);
    assert_eq!(code, Some(0), "{stderr}");
    let second = std::fs::read(&save).expect("still there");
    assert_eq!(
        second[0], 2,
        "the second run started from the first one's save"
    );
    assert!(
        !dir.join("bump.sav.tmp").exists(),
        "no temporary file is left"
    );

    // `--no-nvram` reads nothing and writes nothing: a blank battery.
    let (code, stderr) = run_cart(&cart, &["--no-nvram"]);
    assert_eq!(code, Some(0), "{stderr}");
    assert_eq!(std::fs::read(&save).expect("still there")[0], 2);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_named_file_and_a_save_directory_are_honoured() {
    let dir = scratch("named");
    let cart = cartridge(&dir);
    let named = dir.join("elsewhere.bin");
    let (code, stderr) = run_cart(&cart, &["--nvram", named.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stderr}");
    assert_eq!(std::fs::read(&named).expect("written")[0], 1);
    assert!(!dir.join("bump.sav").exists());

    let saves = dir.join("saves");
    std::fs::create_dir_all(&saves).unwrap();
    let (code, stderr) = run_cart(&cart, &["--save-dir", saves.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stderr}");
    assert_eq!(
        std::fs::read(saves.join("bump.sav")).expect("written")[0],
        1
    );

    // A raw RAM image, as other tools keep it, loads; the clock is added back
    // on the way out.
    let srm_dir = scratch("srm");
    let cart = cartridge(&srm_dir);
    let mut raw = vec![0u8; RAM];
    raw[0] = 0x40;
    std::fs::write(srm_dir.join("bump.srm"), &raw).unwrap();
    let (code, stderr) = run_cart(&cart, &[]);
    assert_eq!(code, Some(0), "{stderr}");
    let back = std::fs::read(srm_dir.join("bump.srm")).expect("the .srm it found");
    assert_eq!((back.len(), back[0]), (RAM + 24, 0x41));

    let _ = std::fs::remove_dir_all(&dir);
    let _ = std::fs::remove_dir_all(&srm_dir);
}

#[test]
fn a_save_that_does_not_fit_is_refused_and_left_alone() {
    let dir = scratch("misfit");
    let cart = cartridge(&dir);
    let save = dir.join("bump.sav");
    std::fs::write(&save, [7u8; 100]).unwrap();
    let (code, stderr) = run_cart(&cart, &[]);
    assert_eq!(code, Some(2), "refused before the run: {stderr}");
    assert!(stderr.contains("bump.sav"), "names the file: {stderr}");
    assert_eq!(
        std::fs::read(&save).unwrap(),
        vec![7u8; 100],
        "never overwritten"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// A Ctrl-C ends the run through `finish`, so the save is written then — well
/// before the five-second periodic write could have done it. Linux on x86-64
/// only, the one host `host::signal` arms on.
#[cfg(all(target_os = "linux", target_arch = "x86_64"))]
#[test]
fn an_interrupted_run_still_writes_its_save() {
    use std::process::Stdio;
    use std::time::{Duration, Instant};
    let dir = scratch("sigint");
    let cart = cartridge(&dir);
    let media = format!("cart={}", cart.display());
    let mut child = Command::new(env!("CARGO_BIN_EXE_rsemu"))
        .args(["run", "gameboy", "--headless", "--quiet", "--media", &media])
        .args(["--for", "10m"])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("the binary this test was built beside");
    std::thread::sleep(Duration::from_millis(500));
    let killed = Command::new("kill")
        .args(["-INT", &child.id().to_string()])
        .status()
        .expect("kill(1) runs");
    assert!(killed.success());
    let deadline = Instant::now() + Duration::from_secs(30);
    let status = loop {
        if let Some(status) = child.try_wait().expect("waitable") {
            break status;
        }
        assert!(Instant::now() < deadline, "SIGINT did not end the run");
        std::thread::sleep(Duration::from_millis(20));
    };
    assert!(status.success(), "{status}");
    let save = std::fs::read(dir.join("bump.sav")).expect("written on the way out");
    assert_eq!(save[0], 1);
    let _ = std::fs::remove_dir_all(&dir);
}
