//! The `raspi0` board, end to end.
//!
//! A bare-metal `kernel.img` (`tests/raspi0/baremetal.s`, assembled into
//! `baremetal_image.rs`) is handed to the firmware hand-off through the
//! `kernel` media slot, as a Pi tutorial's program would sit on the card, and
//! runs on the ARM1176: it prints on the PL011, takes three system-timer
//! interrupts through the interrupt controller while waiting in CP15's
//! wait-for-interrupt, toggles GPIO 47, asks the mailbox for a framebuffer
//! and draws into it, and reads sector 0 of an SD card through the EMMC. The
//! test reads back what each step should have left behind.
//!
//! A real Linux boot is the last test: the SeedSigner OS `pi0` image off its
//! own FAT partition, to its init process and to the card read back through
//! the SDHOST as `mmcblk0` with its partition, behind `RSEMU_RASPI0_IMAGE`
//! (fetched by `scripts/fetch-testdata.sh seedsigner`; never committed).

#![cfg(all(feature = "machine-raspi0", feature = "std"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::camera::Image;
use rsemu::dev::camera::scene::{self, Scene};
use rsemu::dev::medium;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::host::display::Scanout;
use rsemu::host::display::bcm2835::{Bcm2835Scanout, capture};
use rsemu::machine::{Machine, catalog};

#[path = "raspi0/baremetal_image.rs"]
mod baremetal_image;

use baremetal_image::BAREMETAL;

#[path = "raspi0/usb_image.rs"]
mod usb_image;

use usb_image::USB;

/// A board, its console and its framebuffer.
struct Board {
    machine: Machine,
    console: Arc<CharPort>,
    screen: Option<Bcm2835Scanout>,
    /// What is in front of the camera.
    scene: Arc<Scene>,
}

/// Build the catalog's `raspi0` with `kernel` in its slot, `card` in the SD
/// socket if there is one, and `params` over the file's defaults.
fn board(kernel: &[u8], card: Option<Vec<u8>>, params: &[(&str, &str)]) -> Board {
    let entry = catalog::machine("raspi0").expect("this build ships raspi0");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_media("kernel", kernel);
    for (name, value) in params {
        options = options.with_param(*name, *value);
    }
    if let Some(image) = card {
        medium::install(&options.realize.hosts, "sd", medium::from_bytes(&image))
            .expect("the drive slot");
    }
    capture::install(&mut options).expect("the mailbox capture");
    let scene = scene::open(&options.realize.hosts, "camera").expect("the camera's scene");
    let registry = catalog::registry().expect("a registry");
    let machine = match rsemu::machine::build(entry.name, entry.source, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("raspi0 does not build: {e}"),
    };
    Board {
        console: ports::open(&options.realize.hosts, "console").expect("the PL011 opened it"),
        screen: capture::take(&options.realize.hosts, &machine),
        machine,
        scene,
    }
}

fn peek(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("a mapped word") as u32
}

/// A 1 MiB card: an MBR whose first word is a marker, and the signature.
fn card() -> Vec<u8> {
    let mut image = vec![0u8; 1 << 20];
    image[..8].copy_from_slice(b"RSEMU-SD");
    image[0x1fe] = 0x55;
    image[0x1ff] = 0xaa;
    image
}

/// FNV-1a.
fn fnv(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(*b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// Run the bare-metal program for `ms` milliseconds of virtual time and
/// return what it printed so far.
fn run(b: &mut Board, ms: u64, out: &mut Vec<u8>) {
    b.machine
        .run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
    b.console.drain_into(out);
}

#[test]
fn the_board_realizes_and_the_hand_off_leaves_its_stub_and_the_kernel() {
    let b = board(&[0xfe, 0xff, 0xff, 0xea], None, &[]);
    assert_eq!(b.machine.name(), "raspi0");
    let m = &b.machine;
    // The stub at the reset vector: r0 = 0, r1 = 0xc42, r2 = the ATAGs (no
    // card, so no device tree), then the kernel at 0x8000.
    assert_eq!(peek(m, 0x00), 0xea00_0006, "b 0x20");
    assert_eq!(peek(m, 0x04), 0xeaff_fffe, "the other vectors park");
    assert_eq!(peek(m, 0x20), 0xe3a0_0000);
    assert_eq!(peek(m, 0x30), 0xc42);
    assert_eq!(peek(m, 0x34), 0x100);
    assert_eq!(peek(m, 0x38), 0x8000);
    assert_eq!(peek(m, 0x8000), 0xeaff_fffe);
    // ATAG_MEM says 448 MiB: 512 less the VideoCore's 64.
    assert_eq!(peek(m, 0x118), 0x5441_0002);
    assert_eq!(peek(m, 0x11c), 448 << 20);
}

/// What the program prints, with the framebuffer's base and pitch filled in.
fn expected(base: u32, pitch: u32) -> String {
    format!(
        "raspi0 bare metal\r\nTTT\r\nG10\r\nF {base:08x} {pitch:08x}\r\n\
         S 4d455352 aa550000\r\ndone\r\n"
    )
}

/// The base and pitch the program printed.
fn fb_line(text: &str) -> (u32, u32) {
    let line = text
        .lines()
        .find(|l| l.starts_with('F'))
        .unwrap_or_else(|| panic!("no framebuffer line in {text:?}"));
    let mut parts = line.split_whitespace().skip(1);
    let mut hex = || u32::from_str_radix(parts.next().unwrap(), 16).unwrap();
    (hex(), hex())
}

#[test]
fn a_bare_metal_kernel_drives_the_uart_timer_gpio_mailbox_and_sd() {
    let mut b = board(BAREMETAL, Some(card()), &[]);
    let mut out = Vec::new();
    run(&mut b, 20, &mut out);
    let text = String::from_utf8_lossy(&out).into_owned();
    let (base, pitch) = fb_line(&text);
    assert_eq!(text, expected(base, pitch));

    // The framebuffer is in the VideoCore's share of SDRAM, 64 pixels of
    // four bytes a row at least.
    assert!((448 << 20..512 << 20).contains(&base), "{base:#x}");
    assert!(pitch >= 64 * 4);

    // What the mailbox scans out is what the program drew: the pattern, as
    // RGB888 (the program's 32-bit pixels are XRGB).
    let screen = b.screen.as_ref().expect("the mailbox was captured");
    let info = screen.info();
    assert_eq!((info.width, info.height), (64, 48));
    let mut surface = rsemu::host::display::Surface::new(
        rsemu::host::display::PixelFormat::RGB888,
        info.width,
        info.height,
    );
    screen.capture(&mut surface);
    let mut want = Vec::new();
    for y in 0..48u32 {
        for x in 0..64u32 {
            let px = ((x * 4) << 16) | ((y * 5) << 8) | (x ^ y);
            want.extend_from_slice(&[(px >> 16) as u8, (px >> 8) as u8, px as u8]);
        }
    }
    let got = surface.pixels().to_vec();
    assert_eq!(fnv(&got), fnv(&want), "the scanned-out picture");
    assert_eq!(fnv(&got), FRAMEBUFFER_HASH);

    // GPIO 47 ended low and configured as an output.
    let level1 = peek(&b.machine, 0x2020_0038);
    assert_eq!(level1 & (1 << 15), 0);
    assert_eq!((peek(&b.machine, 0x2020_0010) >> 21) & 7, 1);
}

/// The scanned-out picture's FNV-1a, as RGB888 rows.
const FRAMEBUFFER_HASH: u64 = 0xcf2e_5bc9_a291_e025;

#[test]
fn the_board_snapshots_mid_run_and_resumes_to_the_same_end() {
    // Straight through.
    let mut a = board(BAREMETAL, Some(card()), &[]);
    let mut out_a = Vec::new();
    run(&mut a, 20, &mut out_a);
    let end_a = a.machine.state_hash().expect("a hash");

    // Stopped after the first millisecond and a half — inside the timer
    // phase, with an interrupt pending its next match — saved, restored into
    // a fresh board, and run on.
    let mut b = board(BAREMETAL, Some(card()), &[]);
    let mut out_b = Vec::new();
    b.machine
        .run_for(GlobalTime::from_nanos(1_500_000))
        .expect("it runs");
    b.console.drain_into(&mut out_b);
    let bytes = b.machine.save().expect("the board snapshots");
    let mid = b.machine.state_hash().expect("a hash");

    let mut c = board(BAREMETAL, Some(card()), &[]);
    c.machine.load(&bytes).expect("the snapshot loads");
    assert_eq!(c.machine.state_hash().expect("a hash"), mid);
    // The rest of the same 20 ms, in `GlobalTime`'s own units: two spans
    // made from nanoseconds separately round down separately, and would not
    // sum to the first board's.
    let rest = GlobalTime::from_raw(
        GlobalTime::from_nanos(20_000_000).raw() - GlobalTime::from_nanos(1_500_000).raw(),
    );
    c.machine.run_for(rest).expect("it runs");
    c.console.drain_into(&mut out_b);
    assert_eq!(
        String::from_utf8_lossy(&out_b),
        String::from_utf8_lossy(&out_a)
    );
    assert_eq!(c.machine.state_hash().expect("a hash"), end_a);
    assert_eq!(end_a, END_STATE_HASH);
}

#[test]
fn a_bare_metal_usb_host_enumerates_a_mouse_by_buffer_dma() {
    // `tests/raspi0/usb.s`: the OTG core in buffer-DMA mode, polled. The
    // mouse is a high-speed `usb.mouse` in the Zero's OTG port.
    let mut b = board(USB, None, &[("usb-mouse", "1")]);
    let mut out = Vec::new();
    run(&mut b, 100, &mut out);
    let text = String::from_utf8_lossy(&out);
    assert_eq!(
        text,
        "raspi0 usb\r\n\
         I 4f54280a\r\n\
         P 0000100f\r\n\
         D 02000112 00000000\r\n\
         A 00000023\r\n\
         E 02000112 00000000\r\n\
         done\r\n",
        "the core's ID; the port connected and enabled (both changes still \
         latched) at high speed; the device \
         descriptor (bLength 18, DEVICE, USB 2.00) through HCDMA at address 0, \
         SET_ADDRESS's status stage (XFRC, CHH, ACK), and the descriptor again \
         at 5"
    );

    // Without the mouse the port never sees a connection.
    let mut b = board(USB, None, &[]);
    let mut out = Vec::new();
    run(&mut b, 30, &mut out);
    let text = String::from_utf8_lossy(&out);
    assert!(text.contains("P 00001000\r\n"), "{text}");
}

/// The whole machine's state hash after 20 ms of the bare-metal program.
///
/// The card here is a buffer (`medium::from_bytes`), whose snapshot policy is
/// to capture, so `sd.card` (chunk version 4) carries its megabyte and its
/// geometry rather than an empty reference. `usb.dwc2` is chunk version 9,
/// which appends an empty ULPI PHY sequence on a core with no PHY, as the
/// Zero's has none, and then an empty sequence of recorded gate edges.
const END_STATE_HASH: u64 = 0x799a_607d_3caf_c241;

/// The core's sixteen registers and the CPSR, read out of its snapshot chunk
/// (`cpu.arm` writes them first), for a progress line on a long boot.
fn core_registers(m: &Machine) -> [u32; 17] {
    use rsemu::core::state::{MachineShape, Migrations, Source, StateReader, StateWriter};
    let device = m.device("cpu").expect("the board has a cpu").device();
    let (class, version) = (device.class().name, device.class().version);
    let mut shape = MachineShape::new();
    shape.add_device("cpu", class).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("cpu", class, version).unwrap();
        device.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cpu", class, version, &Migrations::new())
        .unwrap();
    let mut r = chunk.reader();
    let mut out = [0u32; 17];
    for slot in &mut out {
        *slot = r.read_u32().unwrap();
    }
    out
}

/// The SeedSigner OS `pi0` image, if the run names one.
fn seedsigner_image() -> Option<Vec<u8>> {
    let path = std::env::var("RSEMU_RASPI0_IMAGE").ok()?;
    Some(std::fs::read(&path).unwrap_or_else(|e| panic!("RSEMU_RASPI0_IMAGE names `{path}`: {e}")))
}

#[test]
fn seedsigner_os_boots_linux_to_userspace() {
    let Some(image) = seedsigner_image() else {
        eprintln!("skipped: set RSEMU_RASPI0_IMAGE to a SeedSigner OS pi0 image");
        return;
    };
    let seconds: u64 = std::env::var("RSEMU_RASPI0_SECONDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(15);
    // SeedSigner's kernel is built with neither the PL011 nor the mini UART
    // driver, so its console is its log ring alone: the test reads that out
    // of guest memory, the way `dmesg` would. A `console=` is still passed,
    // as editing cmdline.txt on the card would, for kernels that have one.
    let mut b = board(
        &[],
        Some(image),
        &[("cmdline-extra", "console=ttyAMA0,115200")],
    );
    let mut out = Vec::new();
    // By default both userspace and the card: the kernel's SD host driver
    // probes asynchronously, so either may come first.
    let (wanted, card) = match std::env::var("RSEMU_RASPI0_EXPECT") {
        Ok(w) => (w, None),
        Err(_) => (
            String::from("Run /init as init process"),
            Some("mmcblk0: p1"),
        ),
    };
    let seen = |log: &str, out: &[u8]| {
        let out = String::from_utf8_lossy(out);
        (log.contains(&wanted) || out.contains(&wanted))
            && card.is_none_or(|c| log.contains(c) || out.contains(c))
    };
    let trace = std::env::var_os("RSEMU_RASPI0_TRACE").is_some();
    let mut log = String::new();
    for step in 0..seconds * 10 {
        let before = out.len();
        run(&mut b, 100, &mut out);
        if trace {
            let r = core_registers(&b.machine);
            eprintln!(
                "[{:>5} ms] pc {:#010x} cpsr {:#010x} lr {:#010x} sp {:#010x}",
                (step + 1) * 100,
                r[15],
                r[16],
                r[14],
                r[13]
            );
            eprint!("{}", String::from_utf8_lossy(&out[before..]));
        }
        if step % 5 == 4 {
            log = kernel_log(&b.machine);
            if seen(&log, &out) {
                break;
            }
        }
    }
    if let Ok(path) = std::env::var("RSEMU_RASPI0_DUMP") {
        std::fs::write(&path, low_ram(&b.machine)).expect("the dump");
    }
    eprintln!("{log}");
    assert!(
        seen(&log, &out),
        "no {wanted:?} (and {card:?}) in the kernel's log"
    );
}

/// The low 128 MiB of SDRAM, where a 32-bit kernel and its log live.
fn low_ram(m: &Machine) -> Vec<u8> {
    let mut ram = vec![0u8; 128 << 20];
    m.space("mem")
        .expect("the memory space")
        .read_bytes(0, &mut ram, MemAttrs::DEBUG)
        .expect("SDRAM");
    ram
}

/// The kernel's log, as text: every record from the first boot message on.
///
/// Read as data out of guest memory. A record's text is stored whole and
/// NUL-free, so the printable runs from the first `Booting Linux` that is
/// not a format string are the messages, in order.
fn kernel_log(m: &Machine) -> String {
    let ram = low_ram(m);
    let needle = b"Booting Linux on physical CPU 0x0";
    let Some(start) = ram.windows(needle.len()).position(|w| w == needle) else {
        return String::new();
    };
    let mut out = String::new();
    for run in ram[start..(start + (1 << 20)).min(ram.len())]
        .split(|b| !(b.is_ascii_graphic() || *b == b' '))
        .filter(|r| r.len() >= 8)
    {
        out.push_str(&String::from_utf8_lossy(run));
        out.push('\n');
    }
    out
}

/// The card's own overlays merge into the card's own tree: the camera's
/// (`ov5647`, which targets the base's I2C, clock and GPIO labels and adds
/// nodes with labels of its own) and one that rewrites SPI0's chip selects.
/// Behind `RSEMU_RASPI0_IMAGE`, like the boot above; nothing is committed.
#[test]
fn seedsigner_os_overlays_apply_to_its_tree() {
    use rsemu::dev::bcm2835::fat::Volume;
    use rsemu::dev::fdt::FdtTree;
    let Some(image) = seedsigner_image() else {
        eprintln!("skipped: set RSEMU_RASPI0_IMAGE to a SeedSigner OS pi0 image");
        return;
    };
    let read = |at: u64, buf: &mut [u8]| -> bool {
        let Some(end) = (at as usize).checked_add(buf.len()) else {
            return false;
        };
        match image.get(at as usize..end) {
            Some(src) => {
                buf.copy_from_slice(src);
                true
            }
            None => false,
        }
    };
    let volume = Volume::open(&read).expect("the boot partition");
    let mut tree = FdtTree::parse(&volume.read_file("bcm2708-rpi-zero.dtb").expect("the tree"))
        .expect("it parses");
    let before = tree.max_phandle();
    for name in ["ov5647", "spi0-1cs"] {
        let blob = volume
            .read_file(&format!("overlays/{name}.dtbo"))
            .unwrap_or_else(|| panic!("overlays/{name}.dtbo"));
        let overlay = FdtTree::parse(&blob).expect("the overlay parses");
        if let Err(e) = tree.apply_overlay(&overlay) {
            panic!("{name}: {e}");
        }
    }
    assert!(
        tree.max_phandle() > before,
        "the overlays' phandles were added"
    );
    let symbols = tree.node("/__symbols__").expect("symbols");
    let cam = symbols.prop_str("cam_node").expect("ov5647's label");
    assert!(tree.node(cam).is_some(), "{cam} is in the merged tree");
    FdtTree::parse(&tree.to_dtb().expect("it encodes")).expect("and decodes");
}

/// `tests/raspi0/camtest.py`, zlib-compressed and base64-encoded so that it
/// fits on the kernel command line without a space in it. Regenerate after
/// editing the script with
/// `python3 -c "import zlib,base64;print(base64.b64encode(zlib.compress(open('tests/raspi0/camtest.py','rb').read(),9)).decode())"`.
const CAMTEST: &str = "eNpVUltv2yAYfedX8BIBKqJ22k1bKj80WTVNyi7a8tZVEcGfE+ILCHDSTPvxw3birJIlznfjHI4/XVvjAjYeGS/qsjE5Jbdl7beEJ2aavE8S3hVkCTkcaMrTlDFUZsZCMzaSI2EohwJb6tmsFEenA1CyePy6evq1wuTG35DfDWEPpSiq1u8oQ8GdZgjrgVyFkwWP8DIbkFh8Wi7pN9MAQ7gwDnue84B1Q+mGRBmhtoUnfENuY9CdY47x2GGdUX31AvqzL/mTP09G1J1DgrHZUtSmbQLtqXjCz+xnhVYrWYOT/AKEdE6eEFbZmPmhFz2gDryp2qBNk9F36ZTffbhnvHB9MUCWTuO9lpLOwuiNEg4O2sfumJbZW4J46c/P88cOUsW9/gPXK2O7Ekra0Dqgkkefahkystk6wlsP64POwaw7+dnKtb2V2ag78veK8MQPH5nQQvidtMAr7QMtnhOevLBLMI17cJfEBLuaog3C+0wbMT8F8F++0zeK9qOivYUtGd7cQTzJB74qrtBebCEcZNUCZYz/Hz3P7l/EDl5pRwmvCmzAc+nhqYfRLiw9husSBScVbKQqHywdsRg0rOM8ZdFoW8UC7ZaRk7/xt6PLsK4BHXe6ApzOukD4CsDSjwz9A/RdAEs=";

/// The picture in front of the lens for the camera test: red across, green
/// down, blue constant, so any pixel says where it came from.
fn camera_scene() -> Image {
    let (w, h) = (64u32, 48u32);
    let rgb = (0..h)
        .flat_map(|y| (0..w).flat_map(move |x| [(x * 4) as u8, (y * 5) as u8, 200]))
        .collect();
    Image::rgb888(w, h, rgb).expect("a picture")
}

/// SeedSigner's camera path, end to end: picamera 1.13 on the image's own
/// Python, through libmmal and the kernel's VCHIQ, to `bcm2835.vchiq`'s MMAL
/// camera and back. The kernel is started with Python as its init
/// (`tests/raspi0/camtest.py`), which captures one BGR frame through the
/// video port — what SeedSigner's QR scanner does — and one JPEG through the
/// still port, and writes what it got to the kernel log.
///
/// Behind `RSEMU_RASPI0_IMAGE` and `RSEMU_RASPI0_CAMERA`: the frame arrives
/// about 14 virtual seconds in, some two host minutes on a release build.
#[test]
fn seedsigner_os_takes_a_picture_through_picamera() {
    let Some(image) = seedsigner_image() else {
        eprintln!("skipped: set RSEMU_RASPI0_IMAGE to a SeedSigner OS pi0 image");
        return;
    };
    if std::env::var_os("RSEMU_RASPI0_CAMERA").is_none() {
        eprintln!("skipped: set RSEMU_RASPI0_CAMERA as well, for the long camera run");
        return;
    }
    // The firmware puts its own words before ours, and the kernel takes
    // `KEY=value` before `--` as init's environment: Python's hash seed is
    // set so it does not wait for an entropy pool that is not ready yet.
    let cmdline = format!(
        "PYTHONHASHSEED=0 rdinit=/usr/bin/python3 -- -c \
         exec(__import__('zlib').decompress(__import__('base64').b64decode('{CAMTEST}')))"
    );
    let mut b = board(&[], Some(image), &[("cmdline-extra", cmdline.as_str())]);
    b.scene.show(Some(camera_scene()));
    let mut out = Vec::new();
    let mut log = String::new();
    for step in 0..1500 {
        run(&mut b, 100, &mut out);
        if step % 10 == 9 {
            log = kernel_log(&b.machine);
            if log.contains("CAMTEST jpeg") || log.contains("Traceback") {
                break;
            }
        }
    }
    let lines: Vec<&str> = log.lines().filter(|l| l.contains("CAMTEST")).collect();
    eprintln!("{}", lines.join("\n"));
    assert!(
        log.contains("CAMTEST open ov5647"),
        "picamera opened the camera"
    );
    // The frame is the scene scaled to 512x384, in BGR: (0, 0) is the
    // scene's (0, 0); row 200, column 300 is the scene's (37, 25).
    assert!(
        log.contains("CAMTEST frame (384, 512, 3) [200, 0, 0] [200, 125, 148]"),
        "the BGR frame"
    );
    assert!(
        log.contains("CAMTEST jpeg "),
        "a JPEG through the still port"
    );
    assert!(log.contains(" ffd8ffe0"), "that starts like a JFIF file");
}
