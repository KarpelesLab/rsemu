use super::*;
use crate::core::props::Value;
use crate::core::space::RamStore;
use crate::core::value::Width;
use crate::dev::navi::kwi::fake;

fn boot(model: &[u8; 4]) -> KwiBoot {
    let mut props = Props::new();
    props.insert("image", Value::Media(Media::new("kwi", fake::build(model))));
    KwiBoot::new(&props).expect("the fake KWI boots")
}

fn space() -> Arc<AddressSpace> {
    let space = AddressSpace::new("mem", 32);
    space
        .topology()
        .map(
            Region::ram("dram", Arc::new(RamStore::new(0x40_0000))),
            0x6000_0000,
        )
        .expect("a fresh space");
    Arc::new(space)
}

fn bytes(space: &AddressSpace, addr: u64, len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    space
        .read_bytes(addr, &mut out, MemAttrs::DEBUG)
        .expect("mapped");
    out
}

fn word(space: &AddressSpace, addr: u64) -> u32 {
    space
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("mapped") as u32
}

#[test]
fn with_no_kwi_it_does_nothing() {
    let device = KwiBoot::new(&Props::new()).expect("an empty slot is fine");
    assert!(device.pieces.is_empty());
    assert_eq!(device.model(), None);
}

#[test]
fn the_members_land_where_the_descriptor_says() {
    let device = boot(b"HC60");
    let space = space();
    device
        .stage(&space, RequesterId::ANONYMOUS)
        .expect("fits in 4 MiB");
    let (kernel, rootfs, usrconf) = fake::members();
    assert_eq!(
        bytes(&space, fake::KERNEL_LOAD.into(), kernel.len()),
        kernel
    );
    assert_eq!(
        bytes(&space, fake::ROOTFS_LOAD.into(), rootfs.len()),
        rootfs
    );
    assert_eq!(
        bytes(&space, fake::USRCONF_ADDR.into(), usrconf.len()),
        usrconf
    );
}

#[test]
fn the_osmem_records_carry_the_images_own_values() {
    let device = boot(b"HC60");
    let space = space();
    device.stage(&space, RequesterId::ANONYMOUS).unwrap();
    let (_, _, usrconf) = fake::members();
    assert_eq!(bytes(&space, 0x6000_0000, 8), b"OS M0017");
    // Record 4: USRCONF is in RAM, not in a flash this machine lacks.
    assert_eq!(word(&space, 0x6000_0028), 0);
    assert_eq!(word(&space, 0x6000_002c), !0);
    assert_eq!(bytes(&space, 0x6000_0158, 8), b"VC0000KA");
    // The CONF record: magic, the sum of the next three words, then them.
    assert_eq!(bytes(&space, 0x6000_04b0, 4), b"CONF");
    let sum = word_sum(&usrconf);
    let len = usrconf.len() as u32;
    assert_eq!(word(&space, 0x6000_04b8), sum);
    assert_eq!(word(&space, 0x6000_04bc), len);
    assert_eq!(word(&space, 0x6000_04c0), fake::USRCONF_ADDR);
    assert_eq!(
        word(&space, 0x6000_04b4),
        sum.wrapping_add(len).wrapping_add(fake::USRCONF_ADDR)
    );
    // The KWI record names the model's directory.
    assert_eq!(bytes(&space, 0x6000_0468, 14), b"/HD14/EXE/HC60");
    // The kernel descriptor U-Boot reads, with its CRC over bytes 8 on.
    assert_eq!(word(&space, 0x6000_1000), DESCRIPTOR_MAGIC);
    let len = word(&space, 0x6000_1008) as usize;
    let desc = bytes(&space, 0x6000_1000, len);
    assert_eq!(word(&space, 0x6000_1004), crc32(&desc[8..]));
    assert_eq!(word(&space, 0x6000_1010), fake::KERNEL_LOAD);
}

#[test]
fn the_atags_describe_memory_and_carry_the_command_line() {
    let device = boot(b"HC59");
    let space = space();
    device.stage(&space, RequesterId::ANONYMOUS).unwrap();
    let at = u64::from(fake::LOAD_BASE + ATAG_OFFSET);
    assert_eq!(word(&space, at + 4), 0x5441_0001, "ATAG_CORE first");
    assert_eq!(word(&space, at + 0x18), 0x5441_0002, "then ATAG_MEM");
    assert_eq!(
        u64::from(word(&space, at + 0x1c)),
        DEFAULT_DRAM_END - u64::from(fake::LOAD_BASE)
    );
    assert_eq!(word(&space, at + 0x20), fake::LOAD_BASE);
    assert_eq!(word(&space, at + 0x28), 0x5441_0009, "then ATAG_CMDLINE");
    assert_eq!(
        bytes(&space, at + 0x2c, fake::CMDLINE.len()),
        fake::CMDLINE.as_bytes()
    );
}

#[test]
fn the_stub_enters_the_kernel_with_the_linux_registers() {
    let device = boot(b"HC59");
    let w = |i: usize| u32::from_le_bytes(device.stub.code[i * 4..i * 4 + 4].try_into().unwrap());
    assert_eq!(w(0), 0xe3a0_0000, "mov r0, #0");
    assert_eq!(w(5), DEFAULT_MACHINE_TYPE);
    assert_eq!(w(6), fake::LOAD_BASE + ATAG_OFFSET);
    assert_eq!(w(7), fake::KERNEL_LOAD);
}

#[test]
fn a_reset_stages_it_again() {
    let device = boot(b"HC59");
    let space = space();
    device.binding.lock().space = Some(Arc::clone(&space));
    device.reset(ResetKind::Warm);
    assert_eq!(device.loads(), 1);
    assert_eq!(device.last_error(), None);
    assert_eq!(bytes(&space, 0x6000_0000, 8), b"OS M0017");
}

#[test]
fn the_stub_steps_aside_once_the_entry_is_fetched() {
    let device = boot(b"HC59");
    let stub = &device.stub;
    let mut word = [0u8; 4];
    // A debugger looking at the entry word leaves it armed.
    stub.read(STUB_ENTRY, &mut word, MemAttrs::DEBUG).unwrap();
    assert!(stub.armed.load(Ordering::Relaxed));
    stub.read(0, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0xe3a0_0000);
    stub.read(STUB_ENTRY, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(word), fake::KERNEL_LOAD);
    assert!(!stub.armed.load(Ordering::Relaxed));
    // With no flash behind it, the page is now unassigned.
    assert!(stub.read(0, &mut word, MemAttrs::DEFAULT).is_err());
    // Something behind it answers once one is attached.
    let flash = AddressSpace::new("flash", 32);
    flash
        .topology()
        .map(Region::ram("nor", Arc::new(RamStore::new(0x1000))), 0)
        .unwrap();
    flash
        .write(0, Width::U32, 0x1234_5678, MemAttrs::DEFAULT)
        .unwrap();
    *stub.below.lock() = Some(Arc::new(flash));
    stub.read(0, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x1234_5678);
}
