use super::*;
use crate::core::props::{Media, Value};
use crate::core::space::RamStore;
use crate::core::value::Width;

/// The smallest thing that parses as a bzImage: a setup header claiming
/// one sector of setup, and one sector of "kernel" after it.
fn fake_bzimage(payload: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8; 1024];
    image[HDR_SETUP_SECTS] = 1; // one sector of setup, so the payload is at 1024
    image[HDR_BOOT_FLAG] = 0x55;
    image[HDR_BOOT_FLAG + 1] = 0xaa;
    image[0x200] = 0xeb;
    image[HDR_JUMP_LEN] = 0x6a; // header ends at 0x26c, as a real image's does
    image[HDR_MAGIC..HDR_MAGIC + 4].copy_from_slice(b"HdrS");
    image[HDR_VERSION..HDR_VERSION + 2].copy_from_slice(&0x020fu16.to_le_bytes());
    image[HDR_LOADFLAGS] = LOADFLAGS_LOADED_HIGH | LOADFLAGS_KASLR;
    image[HDR_CODE32_START..HDR_CODE32_START + 4].copy_from_slice(&0x10_0000u32.to_le_bytes());
    image[HDR_INIT_SIZE..HDR_INIT_SIZE + 4].copy_from_slice(&0x10_0000u32.to_le_bytes());
    image[HDR_INITRD_ADDR_MAX..HDR_INITRD_ADDR_MAX + 4]
        .copy_from_slice(&0x7fff_ffffu32.to_le_bytes());
    image[HDR_CMDLINE_SIZE..HDR_CMDLINE_SIZE + 4].copy_from_slice(&2047u32.to_le_bytes());
    image.extend_from_slice(payload);
    image
}

fn boot(initrd: &[u8], cmdline: &str) -> LinuxBoot {
    let mut props = Props::new();
    props.insert(
        "kernel",
        Media::new("kernel", fake_bzimage(b"kernel bytes")),
    );
    if !initrd.is_empty() {
        props.insert("initrd", Media::new("initrd", initrd.to_vec()));
    }
    props.insert("cmdline", cmdline);
    props.insert("extmem", Value::Size(64 * 1024 * 1024));
    LinuxBoot::new(&props).expect("a well-formed image")
}

fn space_with_ram() -> Arc<AddressSpace> {
    let space = AddressSpace::new("mem", 32);
    let ram = Arc::new(RamStore::new(64 * 1024 * 1024 + 0x10_0000));
    space
        .topology()
        .map(Region::ram("ram", ram), 0)
        .expect("a fresh space");
    Arc::new(space)
}

fn peek(space: &AddressSpace, at: u64) -> u8 {
    space.read(at, Width::U8, MemAttrs::DEBUG).expect("mapped") as u8
}

#[test]
fn a_header_that_is_not_a_bzimage_is_refused_at_construction() {
    let mut props = Props::new();
    props.insert("kernel", Media::new("kernel", vec![0u8; 4096]));
    let err = LinuxBoot::new(&props).expect_err("no boot signature");
    assert!(format!("{err}").contains("0xaa55"), "{err}");
}

#[test]
fn a_zimage_is_refused_by_name_because_it_needs_a_bios() {
    let mut image = fake_bzimage(b"");
    image[HDR_LOADFLAGS] = 0;
    let mut props = Props::new();
    props.insert("kernel", Media::new("kernel", image));
    let err = LinuxBoot::new(&props).expect_err("LOADED_HIGH is clear");
    assert!(format!("{err}").contains("zImage"), "{err}");
}

#[test]
fn an_unbound_kernel_loads_nothing_and_is_not_an_error() {
    let props = Props::new();
    let boot = LinuxBoot::new(&props).expect("an empty slot is a machine with no kernel");
    assert!(boot.header().is_none());
    let space = space_with_ram();
    boot.load_into(&space, RequesterId::ANONYMOUS)
        .expect("nothing to do");
    assert_eq!(peek(&space, STUB_ADDR), 0, "nothing was written");
}

#[test]
fn the_zero_page_carries_the_images_own_header_and_our_memory_map() {
    let boot = boot(b"", "console=ttyS0");
    let page = boot.zero_page();
    assert_eq!(&page[HDR_MAGIC..HDR_MAGIC + 4], b"HdrS", "the header moved");
    assert_eq!(page[HDR_TYPE_OF_LOADER], LOADER_UNDEFINED);
    assert_eq!(
        page[HDR_LOADFLAGS] & LOADFLAGS_KASLR,
        0,
        "randomisation is cleared even when the image shipped with it set"
    );
    assert_eq!(
        u32::from_le_bytes(
            page[HDR_CMD_LINE_PTR..HDR_CMD_LINE_PTR + 4]
                .try_into()
                .unwrap()
        ),
        CMDLINE_ADDR as u32
    );
    // Three e820 entries: low memory, the hole, and extended memory.
    assert_eq!(page[BP_E820_ENTRIES], 3);
    let entry = |i: usize| {
        let at = BP_E820_TABLE + i * 20;
        (
            u64::from_le_bytes(page[at..at + 8].try_into().unwrap()),
            u64::from_le_bytes(page[at + 8..at + 16].try_into().unwrap()),
            u32::from_le_bytes(page[at + 16..at + 20].try_into().unwrap()),
        )
    };
    assert_eq!(entry(0), (0, DEFAULT_BASEMEM, E820_RAM));
    assert_eq!(entry(1).2, E820_RESERVED);
    assert_eq!(entry(2), (0x10_0000, 64 * 1024 * 1024, E820_RAM));
}

#[test]
fn a_ramdisk_lands_as_high_as_the_kernel_allows_and_the_zero_page_says_where() {
    let boot = boot(&[0x5au8; 4096], "");
    let top = 0x10_0000 + 64 * 1024 * 1024;
    assert_eq!(
        boot.initrd_addr(),
        top - 4096,
        "as high as it goes, page aligned"
    );
    let page = boot.zero_page();
    assert_eq!(
        u32::from_le_bytes(
            page[HDR_RAMDISK_IMAGE..HDR_RAMDISK_IMAGE + 4]
                .try_into()
                .unwrap()
        ),
        boot.initrd_addr() as u32
    );
    assert_eq!(
        u32::from_le_bytes(
            page[HDR_RAMDISK_SIZE..HDR_RAMDISK_SIZE + 4]
                .try_into()
                .unwrap()
        ),
        4096
    );
}

#[test]
fn the_reset_vector_is_a_far_jump_to_the_stub() {
    let boot = boot(b"", "");
    let region = boot.region("reset").expect("the class publishes one");
    let space = AddressSpace::new("mem", 32);
    space
        .topology()
        .map(region, 0xffff_fff0)
        .expect("a fresh space");
    assert_eq!(peek(&space, 0xffff_fff0), 0xea, "JMP ptr16:16");
    assert_eq!(peek(&space, 0xffff_fff1), STUB_ADDR as u8);
    assert_eq!(peek(&space, 0xffff_fff3), 0, "segment zero");
}

#[test]
fn everything_lands_where_the_stub_and_the_zero_page_say_it_does() {
    let boot = boot(&[0x5au8; 4096], "quiet");
    let space = space_with_ram();
    boot.load_into(&space, RequesterId::ANONYMOUS)
        .expect("fits");
    assert_eq!(peek(&space, STUB_ADDR), 0xfa, "cli");
    assert_eq!(peek(&space, CMDLINE_ADDR), b'q');
    assert_eq!(peek(&space, CMDLINE_ADDR + 5), 0, "NUL terminated");
    assert_eq!(peek(&space, 0x10_0000), b'k', "the payload, not the setup");
    assert_eq!(peek(&space, boot.initrd_addr()), 0x5a);
    // And the zero page really is at the address the stub loads into ESI.
    assert_eq!(peek(&space, ZEROPAGE_ADDR + HDR_MAGIC as u64), b'H');
}
