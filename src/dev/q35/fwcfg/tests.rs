use super::*;

use crate::core::space::{Mapping, UnassignedPolicy};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::value::Width;

/// The facts a fully populated q35 presents — the same machine
/// `super::super::tests` describes, restated here because these tests are
/// about the packaging and want to name their own input.
fn facts() -> MachineFacts {
    MachineFacts {
        lapic: Some((0xfee0_0000, 0)),
        ioapic: Some(0xfec0_0000),
        hpet: Some((0xfed0_0000, 0x8086_a201)),
        acpi_io: Some(0x600),
        ecam: Some((0xe000_0000, 256 * 1024 * 1024)),
        tables: None,
        ram_top: Some(0x1010_0000),
        config_ports: Some((0xcf8, 8)),
        prt: Vec::new(),
    }
}

/// The name a command's file field holds, at `at`.
fn name_at(cmd: &[u8], at: usize) -> String {
    let field = &cmd[at..at + FNAME_SIZE];
    assert_eq!(field[FNAME_SIZE - 1], 0, "the field is NUL-terminated");
    let end = field.iter().position(|b| *b == 0).expect("NUL-terminated");
    String::from_utf8_lossy(&field[..end]).into_owned()
}

#[test]
fn a_machine_with_no_local_apic_is_refused_rather_than_described() {
    let err = acpi_files(&MachineFacts::default(), &TableConfig::default())
        .expect_err("a MADT with no processor is not a machine");
    assert!(
        alloc::format!("{err}").contains("local APIC"),
        "the error should name what is missing: {err}"
    );
}

#[test]
fn every_checksum_the_script_fills_in_starts_at_zero() {
    // The rule the whole hand-off turns on: EDK II stores
    // `0x100 - sum(range)` at `ResultOffset`, over a range that *includes*
    // that byte. A table shipped with its checksum already correct comes
    // out summing to minus that byte rather than to zero, and a firmware
    // that cannot checksum a table declines to install it — silently.
    let files = acpi_files(&facts(), &TableConfig::default()).expect("there is a processor");
    let of = |name: &str| -> &[u8] {
        match name {
            FILE_TABLES => &files.tables,
            FILE_RSDP => &files.rsdp,
            _ => panic!("no such file {name}"),
        }
    };
    let mut checksums = 0;
    for cmd in files.loader.chunks(LOADER_ENTRY_LEN) {
        if u32::from_le_bytes(cmd[..4].try_into().expect("four")) != CMD_ADD_CHECKSUM {
            continue;
        }
        let name = name_at(cmd, 4);
        let result = u32::from_le_bytes(cmd[60..64].try_into().expect("four")) as usize;
        assert_eq!(of(&name)[result], 0, "{name} + {result:#x}");
        checksums += 1;
    }
    // Five tables with a description header — DSDT, MADT, MCFG, HPET, FADT
    // — plus the XSDT, plus the RSDP's pair. The FACS has no header and
    // therefore no checksum (§5.2.10).
    assert_eq!(checksums, 8, "one per table plus the RSDP's pair");
}

#[test]
fn every_command_names_a_file_that_is_served_and_a_field_inside_it() {
    let files = acpi_files(&facts(), &TableConfig::default()).expect("there is a processor");
    assert_eq!(files.loader.len() % LOADER_ENTRY_LEN, 0);
    let len = |name: &str| -> usize {
        match name {
            FILE_TABLES => files.tables.len(),
            FILE_RSDP => files.rsdp.len(),
            _ => panic!("no such file {name}"),
        }
    };
    let (mut allocates, mut pointers) = (0, 0);
    for cmd in files.loader.chunks(LOADER_ENTRY_LEN) {
        match u32::from_le_bytes(cmd[..4].try_into().expect("four")) {
            CMD_ALLOCATE => {
                let align = u32::from_le_bytes(cmd[60..64].try_into().expect("four"));
                // EDK II refuses an alignment above a page, and something
                // that is not a power of two is not an alignment.
                assert!(align.is_power_of_two() && align <= 4096, "{align}");
                let _ = len(&name_at(cmd, 4));
                allocates += 1;
            }
            CMD_ADD_POINTER => {
                let size = cmd[120] as usize;
                assert!(matches!(size, 1 | 2 | 4 | 8), "pointer size {size}");
                let at = u32::from_le_bytes(cmd[116..120].try_into().expect("four")) as usize;
                let file = name_at(cmd, 4);
                assert!(at + size <= len(&file), "{file} + {at:#x} is past its end");
                let _ = len(&name_at(cmd, 60));
                pointers += 1;
            }
            CMD_ADD_CHECKSUM => {
                let file = name_at(cmd, 4);
                let start = u32::from_le_bytes(cmd[64..68].try_into().expect("four")) as usize;
                let length = u32::from_le_bytes(cmd[68..72].try_into().expect("four")) as usize;
                assert!(start + length <= len(&file), "{file} + {start:#x}");
            }
            other => panic!("command {other} is not one of the three"),
        }
    }
    assert_eq!(allocates, 2, "the tables and the RSDP");
    // Four XSDT entries, the FADT's four, and the RSDP's one.
    assert_eq!(pointers, 9);
}

#[test]
fn a_pointer_field_holds_an_offset_into_the_file_it_points_at() {
    // Which is what makes the blob relocatable: nothing in it is an
    // address, so the firmware's own allocator decides where it lands.
    let files = acpi_files(&facts(), &TableConfig::default()).expect("there is a processor");
    for cmd in files.loader.chunks(LOADER_ENTRY_LEN) {
        if u32::from_le_bytes(cmd[..4].try_into().expect("four")) != CMD_ADD_POINTER {
            continue;
        }
        let at = u32::from_le_bytes(cmd[116..120].try_into().expect("four")) as usize;
        let size = cmd[120] as usize;
        let bytes = if name_at(cmd, 4) == FILE_RSDP {
            &files.rsdp
        } else {
            &files.tables
        };
        let mut value = [0u8; 8];
        value[..size].copy_from_slice(&bytes[at..at + size]);
        let value = u64::from_le_bytes(value) as usize;
        assert_eq!(
            name_at(cmd, 60),
            FILE_TABLES,
            "everything points at one file"
        );
        assert!(
            value < files.tables.len(),
            "{value:#x} is not an offset into a {} byte file",
            files.tables.len()
        );
        // And what it points at is a table, not the middle of one.
        let signature = &files.tables[value..value + 4];
        assert!(
            [
                b"FACS", b"DSDT", b"APIC", b"MCFG", b"HPET", b"FACP", b"XSDT"
            ]
            .iter()
            .any(|s| signature == *s),
            "the field at {at:#x} points at {signature:?}, which is not a table"
        );
    }
}

/// A device with its registers mapped, and nothing else. Unbound, so it
/// describes no machine: what these two tests are about is the cursor.
fn rig() -> (Arc<AddressSpace>, Arc<FwCfg>) {
    let io = Arc::new(AddressSpace::new("port", 16).with_unassigned(UnassignedPolicy::ONES));
    let dev = Arc::new(FwCfg::with_config(
        TableConfig::default(),
        String::from("port"),
    ));
    let region = dev.region("regs").expect("the device publishes one");
    io.topology()
        .map_with(Mapping::new(region, 0x510))
        .expect("it fits");
    (io, dev)
}

#[test]
fn a_snapshot_taken_mid_transfer_comes_back_mid_transfer() {
    // The cursor is the only guest-visible state here — what is *served* is
    // a description of the machine, rebuilt by the reset sweep a load runs
    // — but a firmware caught halfway through a table has to come back
    // halfway through it, and a snapshot that dropped the offset would hand
    // it the same bytes twice.
    let (io, a) = rig();
    io.write(0x510, Width::U16, 0x0019, MemAttrs::DEFAULT)
        .expect("the selector");
    for _ in 0..5 {
        io.read(0x511, Width::U8, MemAttrs::DEFAULT)
            .expect("the data port");
    }

    let saved = {
        let mut shape = MachineShape::new();
        shape.add_device("fwcfg", CLASS_NAME).expect("unique");
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("fwcfg", CLASS_NAME, STATE_VERSION).expect("one");
            a.save(&mut chunk).expect("saves");
        }
        w.to_vec().expect("encodes")
    };

    let (_, b) = rig();
    let reader = StateReader::new(&saved).expect("it parses");
    let chunk = reader
        .load("fwcfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("the chunk is there");
    b.load(&mut chunk.reader()).expect("it loads");
    assert_eq!(a.cursor(), b.cursor());
    assert_eq!(a.cursor(), (0x0019, 5));
}

#[test]
fn a_reset_rewinds_the_interface() {
    // A cursor into an item that has just been rebuilt is not a cursor into
    // anything, and a firmware always selects before it reads.
    let (io, dev) = rig();
    io.write(0x510, Width::U16, 0x0005, MemAttrs::DEFAULT)
        .expect("the selector");
    io.read(0x511, Width::U8, MemAttrs::DEFAULT)
        .expect("the data port");
    assert_eq!(dev.cursor(), (0x0005, 1));
    dev.reset(ResetKind::Warm);
    assert_eq!(dev.cursor(), (0, 0));
}

#[test]
fn the_selector_is_write_only_and_the_data_port_is_a_byte_wide() {
    // `IoReadFifo8` is the only read the interface defines, and the
    // selector answers none: a guest reading it is asking for something
    // this pair cannot do, and a bus fault says so where a zero would not.
    //
    // Note what is *not* asserted: a two-byte read at 0x511. The block is
    // two bytes wide, so such an access is split by the address space and
    // only its first byte ever reaches this device — the width check inside
    // it is unreachable from a board and would be a test of the space.
    let (io, _dev) = rig();
    assert!(io.read(0x510, Width::U8, MemAttrs::DEFAULT).is_err());
    assert!(io.read(0x510, Width::U16, MemAttrs::DEFAULT).is_err());
    assert!(io.read(0x511, Width::U8, MemAttrs::DEFAULT).is_ok());
}
