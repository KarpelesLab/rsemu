use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::host::chardev::CharPort;
use alloc::vec::Vec;

fn wired() -> (DebugConsole, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let dev = DebugConsole::with_device(Arc::clone(&port) as Arc<dyn CharDevice>, "test");
    (dev, port)
}

fn read(dev: &DebugConsole, attrs: MemAttrs) -> u8 {
    let mut byte = [0u8; 1];
    Portmap(Arc::clone(&dev.regs))
        .read(0, &mut byte, attrs)
        .expect("a byte read is legal");
    byte[0]
}

fn write(dev: &DebugConsole, byte: u8, attrs: MemAttrs) -> MemResult {
    Portmap(Arc::clone(&dev.regs)).write(0, &[byte], attrs)
}

/// The detect, exactly as `DebugIoPortQemu.c` runs it.
#[test]
fn a_read_answers_the_magic_byte() {
    let (dev, _port) = wired();
    assert_eq!(read(&dev, MemAttrs::DEFAULT), 0xe9);
    // And keeps answering it: the SEC instance of the library re-reads the
    // port before every single `DEBUG()`, because it has no writable
    // globals to cache the answer in.
    assert_eq!(read(&dev, MemAttrs::DEFAULT), 0xe9);
    assert_eq!(dev.probes(), 2);
}

/// A board whose I/O space is `read-as-ones` answers `0xff`, which is the
/// state `docs/platforms/q35-uefi.md` recorded: the compare fails and the
/// firmware writes nothing for the rest of the boot. Written down as an
/// assertion rather than as prose, because it is the entire difference
/// between having this device and not having it.
#[test]
fn ones_is_not_the_magic_byte() {
    assert_ne!(MAGIC, 0xff);
}

/// `IoWriteFifo8` is `rep outsb`: bytes, in order, to one address.
#[test]
fn every_byte_written_reaches_the_host_in_order() {
    let (dev, port) = wired();
    for byte in b"QemuFlashDetected => Yes\n" {
        write(&dev, *byte, MemAttrs::DEFAULT).expect("a byte write is legal");
    }
    assert_eq!(port.drain(), b"QemuFlashDetected => Yes\n");
    assert_eq!(dev.written(), 25);
    assert_eq!(dev.dropped(), 0);
}

/// The whole point of the device, driven as the firmware drives it: the
/// detect first, and the log only because the detect succeeded.
#[test]
fn the_firmwares_own_sequence_gets_a_log_out() {
    let (dev, port) = wired();
    // PlatformDebugLibIoPortDetect()
    let found = read(&dev, MemAttrs::DEFAULT) == MAGIC;
    assert!(found, "the detect has to succeed or nothing else happens");
    // DebugPrintMarker(), guarded by PlatformDebugLibIoPortFound().
    if found {
        for byte in b"Loading DXE CORE\n" {
            write(&dev, *byte, MemAttrs::DEFAULT).unwrap();
        }
    }
    assert_eq!(port.drain(), b"Loading DXE CORE\n");
}

#[test]
fn a_debug_read_answers_but_does_not_count_as_a_detect() {
    let (dev, _port) = wired();
    assert_eq!(read(&dev, MemAttrs::DEBUG), 0xe9, "a monitor still sees it");
    assert_eq!(dev.probes(), 0, "but the guest has not asked yet");
    assert_eq!(read(&dev, MemAttrs::DEFAULT), 0xe9);
    assert_eq!(dev.probes(), 1);
}

#[test]
fn a_debug_write_is_refused_rather_than_logged() {
    let (dev, port) = wired();
    assert!(write(&dev, b'x', MemAttrs::DEBUG).is_err());
    assert_eq!(dev.written(), 0);
    assert!(port.drain().is_empty());
}

/// Back pressure is not in the protocol, so a byte the host will not take
/// is dropped rather than stalling a `rep outsb` that cannot be stalled.
#[test]
fn a_full_host_port_drops_bytes_instead_of_blocking() {
    let (dev, _port) = wired();
    for _ in 0..crate::host::chardev::PORT_CAPACITY {
        write(&dev, b'.', MemAttrs::DEFAULT).unwrap();
    }
    assert_eq!(dev.dropped(), 0, "the port holds exactly this much");
    write(&dev, b'!', MemAttrs::DEFAULT).expect("and the write still succeeds");
    assert_eq!(dev.dropped(), 1);
    assert_eq!(
        dev.written(),
        crate::host::chardev::PORT_CAPACITY as u64 + 1,
        "what the guest wrote is what the guest wrote"
    );
}

#[test]
fn only_byte_accesses_are_answered() {
    let (dev, _port) = wired();
    let ops = Portmap(Arc::clone(&dev.regs));
    let mut two = [0u8; 2];
    assert!(ops.read(0, &mut two, MemAttrs::DEFAULT).is_err());
    assert!(ops.write(0, &two, MemAttrs::DEFAULT).is_err());
    assert_eq!(
        ops.constraints(),
        AccessConstraints::word(Width::U8, Endian::Little)
    );
}

#[test]
fn a_reset_starts_the_boot_over() {
    let (dev, _port) = wired();
    read(&dev, MemAttrs::DEFAULT);
    write(&dev, b'a', MemAttrs::DEFAULT).unwrap();
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(dev.probes(), 0);
    assert_eq!(dev.written(), 0);
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    assert!(DebugConsole::new(&Props::new()).is_ok());
    assert!(DebugConsole::new(&Props::new().with("port", "elsewhere")).is_ok());
    assert!(DebugConsole::new(&Props::new().with("magic", 0xe9u64)).is_err());
}

#[test]
fn the_regions_it_publishes_are_the_ones_the_schema_names() {
    let (dev, _port) = wired();
    assert!(Device::region(&dev, "").is_some());
    assert!(Device::region(&dev, "regs").is_some());
    assert!(Device::region(&dev, "data").is_none());
    assert_eq!(dev.port_name(), "test");
}

/// The round trip `CLAUDE.md` asks of every stateful device, asserted as
/// two identical images rather than field by field.
#[test]
fn a_snapshot_round_trips_every_bit_of_architectural_state() {
    let image = |dev: &DebugConsole| -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("debugcon", CLASS.name).unwrap();
        let mut out = StateWriter::new(shape);
        {
            let mut chunk = out.chunk("debugcon", CLASS.name, CLASS.version).unwrap();
            Device::save(dev, &mut chunk).unwrap();
        }
        out.to_vec().unwrap()
    };

    let (dev, port) = wired();
    read(&dev, MemAttrs::DEFAULT);
    read(&dev, MemAttrs::DEFAULT);
    for byte in b"ASSERT NvmExpressHci.c(778)\n" {
        write(&dev, *byte, MemAttrs::DEFAULT).unwrap();
    }
    let _ = port.drain();

    let first = image(&dev);
    let (restored, _other) = wired();
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("debugcon", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    assert_eq!(image(&restored), first, "the two images are identical");
    assert_eq!(restored.probes(), 2, "the detect count came back");
    assert_eq!(restored.written(), 28, "and so did the byte count");
    assert_eq!(restored.dropped(), 0, "while the derived counter did not");
}
