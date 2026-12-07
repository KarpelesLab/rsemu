use super::*;
use crate::core::dt::fdt::FdtWriter;
use crate::core::space::{RamStore, Region};
use crate::core::value::Width;
use crate::dev::sd::card::{BusMode, Identity, IdentityText, SdCard};

fn space() -> Arc<AddressSpace> {
    let space = AddressSpace::new("mem", 32);
    space
        .topology()
        .map(
            Region::ram("sdram", Arc::new(RamStore::new(0x1000_0000))),
            0,
        )
        .unwrap();
    Arc::new(space)
}

fn word(space: &AddressSpace, at: u64) -> u32 {
    space.read(at, Width::U32, MemAttrs::DEBUG).unwrap() as u32
}

fn bytes(space: &AddressSpace, at: u64, len: usize) -> Vec<u8> {
    let mut out = alloc::vec![0u8; len];
    space.read_bytes(at, &mut out, MemAttrs::DEBUG).unwrap();
    out
}

/// A tree shaped like the Pi's: `spi@7e204000` disabled with phandle
/// 0x1e, an `__overrides__` whose `spi` targets its `status`, and
/// `/chosen/bootargs`.
fn pi_tree() -> Vec<u8> {
    let mut w = FdtWriter::new();
    w.begin_node("");
    w.prop_u32("#address-cells", 1);
    w.prop_u32("#size-cells", 1);
    w.begin_node("chosen");
    w.prop_str("bootargs", "coherent_pool=1M");
    w.end_node().unwrap();
    w.begin_node("soc");
    w.begin_node("spi@7e204000");
    w.prop_str("status", "disabled");
    w.prop_u32("phandle", 0x1e);
    w.end_node().unwrap();
    w.begin_node("i2c@7e804000");
    w.prop_u32("clock-frequency", 100_000);
    w.prop_u32("phandle", 0x0e);
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.begin_node("__overrides__");
    w.prop_bytes("spi", b"\0\0\0\x1estatus\0");
    w.prop_bytes("i2c_baudrate", b"\0\0\0\x0eclock-frequency:0\0");
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.finish().unwrap()
}

fn card_with(files: &[(&str, &[u8])]) -> Arc<SdCard> {
    let img = super::super::fat::tests::image(files);
    let id = Identity::new(
        (img.len() as u64).next_multiple_of(512),
        false,
        false,
        IdentityText {
            manufacturer: 0x03,
            oem: "RE",
            product: "RSEMU",
            revision: 0x10,
            serial: 1,
            year: 2024,
            month: 1,
        },
    )
    .unwrap();
    let card = SdCard::with_identity(id, BusMode::Sd, 1).unwrap();
    card.load_image(0, &img).unwrap();
    Arc::new(card)
}

fn device(props: Props) -> Boot {
    Boot::new(&props).unwrap()
}

#[test]
fn config_txt_sections_and_options() {
    let text = "# comment\nkernel=zImage\ngpu_mem=64\n[pi4]\nkernel=other\n[pi0]\n\
                    dtparam=spi=on,i2c_baudrate=400000\ndtoverlay=foo,a=1\ndtparam=b\n\
                    dtoverlay=\ndtparam=c=2\n[all]\nstart_x=1\n\
                    initramfs rootfs.cpio followkernel\ndevice_tree_address=0x2000000\n";
    let cfg = BootConfig::parse(text, 0x0090_0093);
    assert_eq!(cfg.kernel.as_deref(), Some("zImage"), "[pi4] did not apply");
    assert_eq!(cfg.gpu_mem, Some(64));
    assert_eq!(
        cfg.dtparams,
        [
            ("spi".to_string(), "on".to_string()),
            ("i2c_baudrate".to_string(), "400000".to_string()),
            ("c".to_string(), "2".to_string())
        ],
        "an empty dtoverlay= returns dtparam to the base tree"
    );
    assert_eq!(
        cfg.overlays,
        [Overlay {
            name: "foo".to_string(),
            params: alloc::vec![
                ("a".to_string(), "1".to_string()),
                ("b".to_string(), "on".to_string())
            ],
        }]
    );
    assert_eq!(cfg.initramfs, Some(("rootfs.cpio".to_string(), None)));
    assert_eq!(cfg.device_tree_address, Some(0x0200_0000));
    assert!(cfg.notes.iter().any(|n| n.contains("start_x=1")));
    // On a board that is not a Zero, the [pi0] section is skipped.
    let b = BootConfig::parse(text, 0x00a0_2082);
    assert!(b.dtparams.is_empty());
}

/// An overlay in the shape `dtc -@` compiles: it enables `&spi0`, and a
/// parameter `fast` that sets its `clock` cell, and a fragment it
/// switches with `extra`.
fn spi_overlay() -> Vec<u8> {
    let mut w = FdtWriter::new();
    w.begin_node("");
    w.begin_node("fragment@0");
    w.prop_u32("target", 0xffff_ffff);
    w.begin_node("__overlay__");
    w.prop_str("status", "okay");
    w.begin_node("panel@0");
    w.prop_u32("clock", 1);
    w.prop_u32("phandle", 1);
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.begin_node("fragment@1");
    w.prop_str("target-path", "/");
    w.begin_node("__overlay__");
    w.begin_node("extra");
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.begin_node("__fixups__");
    w.prop_str("spi0", "/fragment@0:target:0");
    w.end_node().unwrap();
    w.begin_node("__overrides__");
    w.prop_bytes("fast", b"\0\0\0\x01clock:0\0");
    w.prop_bytes("extra", b"\0\0\0\0=1\0");
    w.end_node().unwrap();
    // `fast`'s phandle is the overlay's own, so it moves with it.
    w.begin_node("__local_fixups__");
    w.begin_node("__overrides__");
    w.prop_cells("fast", &[0]);
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.end_node().unwrap();
    w.finish().unwrap()
}

#[test]
fn a_dtoverlay_is_read_off_the_card_configured_and_merged() {
    let mut tree = FdtTree::parse(&pi_tree()).unwrap();
    tree.node_or_insert("/__symbols__")
        .set_str("spi0", "/soc/spi@7e204000");
    let tree = tree.to_dtb().unwrap();
    let overlay = spi_overlay();
    let card = card_with(&[
        (
            "config.txt",
            b"kernel=zImage\ndtoverlay=panel,fast=48000000\ndtparam=extra=off\ndtoverlay=missing\n",
        ),
        ("zImage", &[0xfe, 0xff, 0xff, 0xea]),
        ("bcm2708-rpi-zero.dtb", &tree),
        ("overlays/panel.dtbo", &overlay),
    ]);
    let boot = device(
        Props::new()
            .with("slot", "boot-overlay-card")
            .with("ram-size", 128u64 << 20)
            .with("gpu-mem", 16u64 << 20),
    );
    boot.slot.insert(card).unwrap();
    let space = space();
    let report = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap();
    assert_eq!(report.overlays, ["panel"]);
    assert!(
        report.notes.iter().any(|n| n.contains("dtoverlay=missing")),
        "{:?}",
        report.notes
    );
    let (at, len) = report.dtb.unwrap();
    let patched = FdtTree::parse(&bytes(&space, at, len as usize)).unwrap();
    let spi = patched.node("/soc/spi@7e204000").unwrap();
    assert_eq!(spi.prop_str("status"), Some("okay"));
    let panel = patched.node("/soc/spi@7e204000/panel@0").unwrap();
    assert_eq!(panel.prop_u32("clock"), Some(48_000_000), "the parameter");
    assert_eq!(
        panel.prop_u32("phandle"),
        Some(0x1f),
        "above the base's 0x1e"
    );
    assert!(
        patched.node("/extra").is_none(),
        "`=1` with `extra=off` (a dtparam after the dtoverlay)"
    );
}

#[test]
fn a_card_boot_loads_the_kernel_patches_the_tree_and_leaves_the_stub() {
    let kernel: Vec<u8> = (0..5000u32).map(|i| i as u8).collect();
    let tree = pi_tree();
    let card = card_with(&[
        (
            "config.txt",
            b"kernel=zImage\ndtparam=spi=on\ndtparam=i2c_baudrate=400000\n",
        ),
        ("cmdline.txt", b"console=ttyAMA0  quiet\n"),
        ("zImage", &kernel),
        ("bcm2708-rpi-zero.dtb", &tree),
    ]);
    let props = Props::new()
        .with("slot", "boot-test-card")
        .with("ram-size", 128u64 << 20)
        .with("gpu-mem", 16u64 << 20)
        .with("cmdline-extra", "earlycon")
        .with("serial", 0x1234_5678u64);
    let boot = device(props);
    boot.slot.insert(card).unwrap();
    let space = space();
    let report = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap();
    assert!(report.from_card);
    assert_eq!(report.kernel, (0x8000, 5000));
    assert_eq!(bytes(&space, 0x8000, 5000), kernel);
    assert_eq!(
        report.cmdline,
        "coherent_pool=1M console=ttyAMA0 quiet earlycon"
    );
    // The stub.
    assert_eq!(word(&space, 0), 0xea00_0006);
    assert_eq!(word(&space, 0x20), 0xe3a0_0000);
    assert_eq!(word(&space, 0x30), MACHINE_TYPE);
    let (dtb_at, dtb_len) = report.dtb.unwrap();
    assert_eq!(dtb_at, (112 << 20) - 0x10_0000);
    assert_eq!(word(&space, 0x34), dtb_at as u32);
    assert_eq!(word(&space, 0x38), 0x8000);
    // The tree, as the kernel will find it.
    let patched = FdtTree::parse(&bytes(&space, dtb_at, dtb_len as usize)).unwrap();
    let spi = patched.node("/soc/spi@7e204000").unwrap();
    assert_eq!(spi.prop_str("status"), Some("okay"), "dtparam=spi=on");
    assert_eq!(
        patched
            .node("/soc/i2c@7e804000")
            .unwrap()
            .prop_u32("clock-frequency"),
        Some(400_000)
    );
    let memory = patched.node("/memory@0").unwrap();
    assert_eq!(memory.prop("reg"), Some(&[0, 0, 0, 0, 0x07, 0, 0, 0][..]));
    assert_eq!(
        patched.node("/chosen").unwrap().prop_str("bootargs"),
        Some(report.cmdline.as_str())
    );
    assert_eq!(
        patched.node("/system").unwrap().prop("linux,serial"),
        Some(&[0, 0, 0, 0, 0x12, 0x34, 0x56, 0x78][..])
    );
}

#[test]
fn a_media_kernel_with_no_card_boots_with_atags() {
    let boot = Boot {
        kernel: Some(Arc::from(&[0xfe, 0xff, 0xff, 0xea][..])),
        ..device(Props::new().with("cmdline-extra", "console=ttyAMA0"))
    };
    let space = space();
    let report = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap();
    assert!(!report.from_card);
    assert!(report.atags);
    assert_eq!(word(&space, 0x8000), 0xeaff_fffe);
    assert_eq!(word(&space, 0x34), ATAG_ADDRESS as u32);
    // CORE, then MEM with the ARM's 448 MiB at 0.
    assert_eq!(word(&space, 0x104), 0x5441_0001);
    assert_eq!(word(&space, 0x118), 0x5441_0002);
    assert_eq!(word(&space, 0x11c), 448 << 20);
    assert_eq!(word(&space, 0x128), 0x5441_0009);
    assert_eq!(bytes(&space, 0x12c, 15), b"console=ttyAMA0");
}

#[test]
fn nothing_to_boot_is_reported_not_fatal() {
    let boot = device(Props::new().with("slot", "an-empty-socket"));
    let space = space();
    let e = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap_err();
    assert!(e.to_string().contains("no kernel"), "{e}");
    assert!(Boot::new(&Props::new().with("gpu-mem", 1u64 << 30)).is_err());
}
