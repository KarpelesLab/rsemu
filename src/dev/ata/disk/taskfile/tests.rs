use super::*;
use crate::core::space::RamStore;
use crate::dev::ata::disk::{
    CTL_SRST, ERR_ABRT, ERR_IDNF, Geometry, Identity, Medium, Position, Reg, ST_BSY, ST_DRDY,
    ST_ERR, cmd, default_geometry,
};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

const SECTORS: u64 = 128;
const BYTES: u64 = SECTORS * SECTOR;

fn stamp(lba: u64) -> Vec<u8> {
    let mut out = vec![0u8; SECTOR as usize];
    out[0] = lba as u8;
    out[1] = 0xc3;
    out[511] = !(lba as u8);
    out
}

fn drive(dma: bool) -> (AtaDisk, Arc<RamStore>) {
    let store = Arc::new(RamStore::new(BYTES));
    for lba in 0..SECTORS {
        RamStore::write_at(&store, lba * SECTOR, &stamp(lba)).expect("it fits");
    }
    let mut id = Identity::new(SECTORS, default_geometry(SECTORS), true, 16).expect("an identity");
    id.dma = dma;
    let disk = AtaDisk::with_medium(id, Position::Device0, Arc::clone(&store) as Arc<dyn Medium>)
        .expect("the medium fits");
    (disk, store)
}

/// Drain a whole data-in phase into one vector, the way a host adapter with
/// a scatter list does — in pieces that do not divide the block.
fn drain(disk: &AtaDisk) -> Vec<u8> {
    let mut out = Vec::new();
    let mut chunk = [0u8; 100];
    while disk.taskfile_phase().is_data() {
        let n = disk.taskfile_read(&mut chunk);
        assert!(n > 0, "a data phase that moved nothing");
        out.extend_from_slice(&chunk[..n as usize]);
    }
    out
}

/// The same sectors, fetched the way `dev/pc/ide` fetches them: register
/// writes and a drain of the 16-bit data port.
fn by_registers(disk: &AtaDisk, command: u8, lba: u32, count: u8) -> Vec<u8> {
    disk.write_reg(
        Reg::Device,
        u16::from(DEV_OBSOLETE | 0x40 | ((lba >> 24) as u8 & 0x0f)),
    );
    disk.write_reg(Reg::SectorCount, u16::from(count));
    disk.write_reg(Reg::LbaLow, u16::from(lba as u8));
    disk.write_reg(Reg::LbaMid, u16::from((lba >> 8) as u8));
    disk.write_reg(Reg::LbaHigh, u16::from((lba >> 16) as u8));
    disk.write_reg(Reg::Command, u16::from(command));
    let want = u64::from(if count == 0 { 256u16 } else { u16::from(count) }) * SECTOR;
    let mut out = Vec::new();
    while (out.len() as u64) < want {
        let word = disk.read_reg(Reg::Data, false);
        out.push(word as u8);
        out.push((word >> 8) as u8);
    }
    out
}

#[test]
fn a_taskfile_read_and_a_register_read_return_the_same_bytes() {
    // **The claim this module exists to make good.** Two front doors, one
    // command set: if these ever disagree, the decode has been written
    // twice.
    let (disk, _store) = drive(false);
    let by_ports = by_registers(&disk, cmd::READ_SECTORS, 7, 3);

    let phase = disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS,
        count: 3,
        lba: 7,
        device: 0x40,
        ..Taskfile::default()
    });
    assert!(matches!(
        phase,
        Phase::Data {
            out: false,
            dma: false,
            block: 512
        }
    ));
    let by_taskfile = drain(&disk);

    assert_eq!(by_taskfile, by_ports);
    assert_eq!(&by_taskfile[..512], &stamp(7)[..]);
    assert_eq!(&by_taskfile[1024..], &stamp(9)[..]);
    assert_eq!(disk.taskfile_registers().status, ST_DRDY | 0x10);
}

#[test]
fn identify_device_is_the_same_512_bytes_either_way() {
    let (disk, _store) = drive(false);
    disk.write_reg(Reg::Command, u16::from(cmd::IDENTIFY));
    let mut by_ports = Vec::new();
    while by_ports.len() < 512 {
        let word = disk.read_reg(Reg::Data, false);
        by_ports.push(word as u8);
        by_ports.push((word >> 8) as u8);
    }

    let phase = disk.taskfile_start(&Taskfile {
        command: cmd::IDENTIFY,
        ..Taskfile::default()
    });
    // No transfer behind it, so it is PIO device-to-host by construction.
    assert!(matches!(
        phase,
        Phase::Data {
            out: false,
            dma: false,
            block: 512
        }
    ));
    assert_eq!(drain(&disk), by_ports);
    assert_eq!(disk.taskfile_phase(), Phase::Done);
}

#[test]
fn a_forty_eight_bit_taskfile_reaches_the_high_halves_of_the_registers() {
    // The trap the two-deep FIFOs exist to make possible and easy to get
    // wrong: an EXT command's address is six bytes and its count is two, and
    // the high halves live in the `previous` slot of the same registers.
    let (disk, _store) = drive(false);
    let phase = disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS_EXT,
        count: 2,
        lba: 100,
        device: 0x40,
        ..Taskfile::default()
    });
    assert!(phase.is_data());
    let got = drain(&disk);
    assert_eq!(&got[..512], &stamp(100)[..]);
    assert_eq!(&got[512..], &stamp(101)[..]);
    // ATA leaves the last sector transferred in the registers, and an EXT
    // command leaves all six bytes of it.
    let regs = disk.taskfile_registers();
    assert_eq!(regs.lba, 101);
    assert_eq!(regs.count, 0);
    assert_eq!(regs.status & ST_ERR, 0);

    // And an address that needs all six bytes comes back as an error about
    // the address rather than as a truncated read of a different sector.
    let phase = disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS_EXT,
        count: 1,
        lba: 0x0000_5566_7788_99aa,
        device: 0x40,
        ..Taskfile::default()
    });
    assert_eq!(phase, Phase::Done, "an address past the end has no data");
    let regs = disk.taskfile_registers();
    assert_eq!(regs.status & ST_ERR, ST_ERR);
    assert_eq!(regs.error, ERR_IDNF);
}

#[test]
fn a_taskfile_write_reaches_the_medium() {
    let (disk, store) = drive(false);
    let payload: Vec<u8> = (0..SECTOR as usize).map(|i| (i as u8) ^ 0x77).collect();
    let phase = disk.taskfile_start(&Taskfile {
        command: cmd::WRITE_SECTORS,
        count: 1,
        lba: 20,
        device: 0x40,
        ..Taskfile::default()
    });
    assert!(matches!(phase, Phase::Data { out: true, .. }));
    // In pieces that do not divide the sector, as a scatter list gives them.
    let mut at = 0usize;
    while disk.taskfile_phase().is_data() {
        let end = (at + 300).min(payload.len());
        let n = disk.taskfile_write(&payload[at..end]);
        assert!(n > 0);
        at += n as usize;
    }
    assert_eq!(at, payload.len());

    let mut got = vec![0u8; SECTOR as usize];
    Medium::read_at(&*store, 20 * SECTOR, &mut got).expect("the medium reads");
    assert_eq!(got, payload);
    // The sector next door is untouched, which is what catches an off-by-one.
    Medium::read_at(&*store, 21 * SECTOR, &mut got).expect("the medium reads");
    assert_eq!(got, stamp(21));
}

#[test]
fn a_read_and_a_write_will_not_move_each_others_blocks() {
    // A host adapter that got the direction backwards must move nothing
    // rather than hand the caller the buffer it was supposed to fill.
    let (disk, _store) = drive(false);
    disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS,
        count: 1,
        lba: 1,
        device: 0x40,
        ..Taskfile::default()
    });
    assert_eq!(disk.taskfile_write(&[0u8; 512]), 0, "a data-in block");

    disk.taskfile_start(&Taskfile {
        command: cmd::WRITE_SECTORS,
        count: 1,
        lba: 1,
        device: 0x40,
        ..Taskfile::default()
    });
    let mut buf = [0u8; 512];
    assert_eq!(disk.taskfile_read(&mut buf), 0, "a data-out block");

    // And with no command in flight at all, neither moves anything.
    disk.taskfile_start(&Taskfile {
        command: cmd::FLUSH_CACHE,
        ..Taskfile::default()
    });
    assert_eq!(disk.taskfile_phase(), Phase::Done);
    assert_eq!(disk.taskfile_read(&mut buf), 0);
    assert_eq!(disk.taskfile_write(&buf), 0);
}

#[test]
fn the_dma_family_answers_only_on_a_drive_that_has_dma() {
    // The default is off, which is what keeps an AT-class IDE cable honest:
    // nothing on that board moves bytes for the drive.
    let (plain, _store) = drive(false);
    let phase = plain.taskfile_start(&Taskfile {
        command: cmd::READ_DMA_EXT,
        count: 1,
        lba: 3,
        device: 0x40,
        ..Taskfile::default()
    });
    assert_eq!(phase, Phase::Done);
    let regs = plain.taskfile_registers();
    assert_eq!(regs.status & ST_ERR, ST_ERR);
    assert_eq!(
        regs.error, ERR_ABRT,
        "aborted, as a device without a command must"
    );

    let (fast, _store) = drive(true);
    let phase = fast.taskfile_start(&Taskfile {
        command: cmd::READ_DMA_EXT,
        count: 1,
        lba: 3,
        device: 0x40,
        ..Taskfile::default()
    });
    assert!(matches!(
        phase,
        Phase::Data {
            out: false,
            dma: true,
            block: 512
        }
    ));
    assert_eq!(drain(&fast), stamp(3));
}

#[test]
fn the_two_protocols_read_the_same_sector() {
    // The bytes are the same; only the protocol flag differs, which is the
    // whole reason it is a flag and not a second path.
    let (disk, _store) = drive(true);
    disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS_EXT,
        count: 1,
        lba: 11,
        device: 0x40,
        ..Taskfile::default()
    });
    let by_pio = drain(&disk);
    disk.taskfile_start(&Taskfile {
        command: cmd::READ_DMA_EXT,
        count: 1,
        lba: 11,
        device: 0x40,
        ..Taskfile::default()
    });
    let by_dma = drain(&disk);
    assert_eq!(by_pio, by_dma);
    assert_eq!(by_pio, stamp(11));
}

#[test]
fn a_drive_held_in_software_reset_starts_nothing() {
    let (disk, _store) = drive(false);
    disk.write_device_control(CTL_SRST);
    let phase = disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS,
        count: 1,
        lba: 0,
        device: 0x40,
        ..Taskfile::default()
    });
    assert_eq!(phase, Phase::Done);
    assert_eq!(disk.taskfile_registers().status, ST_BSY);

    // Released, and the drive is back with its signature and no interrupt.
    disk.write_device_control(0);
    let regs = disk.taskfile_registers();
    assert_eq!(regs.status, ST_DRDY | 0x10);
    assert_eq!(regs.count, 1);
    assert_eq!(regs.lba, 1);
    assert!(
        !disk.taskfile_acknowledge(),
        "a software reset raises no INTRQ"
    );
}

#[test]
fn the_interrupt_is_taken_once() {
    let (disk, _store) = drive(false);
    disk.taskfile_start(&Taskfile {
        command: cmd::FLUSH_CACHE,
        ..Taskfile::default()
    });
    assert!(disk.taskfile_acknowledge(), "the command completed");
    assert!(!disk.taskfile_acknowledge(), "and the line dropped");
}

/// Run `tf` as a Serial ATA device's transport would, and report the `I`
/// bit of every FIS it sends: one per DRQ block, taken **before** the block
/// moves because the PIO Setup FIS goes out "just before each and every
/// data transfer FIS" (Serial ATA 2.6 §10.3.10.1), and then whatever is
/// pending once the command is over — the `I` bit of a Register - Device
/// to Host FIS, if the device sends one.
fn i_bits(disk: &AtaDisk, tf: &Taskfile, payload: u8) -> (Vec<bool>, bool) {
    let mut blocks = Vec::new();
    let mut phase = disk.taskfile_start(tf);
    while let Phase::Data { out, block, .. } = phase {
        blocks.push(disk.taskfile_acknowledge());
        let mut buf = vec![payload; block as usize];
        let moved = if out {
            disk.taskfile_write(&buf)
        } else {
            disk.taskfile_read(&mut buf)
        };
        assert_eq!(moved, block, "a whole block at once");
        phase = disk.taskfile_phase();
    }
    (blocks, disk.taskfile_acknowledge())
}

fn tf(command: u8, count: u16, lba: u64) -> Taskfile {
    Taskfile {
        command,
        count,
        lba,
        device: 0x40,
        ..Taskfile::default()
    }
}

#[test]
fn the_taskfile_door_raises_the_interrupts_the_register_door_does() {
    // One interrupt model behind both doors, and it is ATA/ATAPI-6 §6.3's.
    // Serial ATA 2.6 §11 then says which FIS carries each of them, and the
    // expectations here are §11's own words.
    let (disk, _store) = drive(true);

    // §11.7 DPIOI1: every data-in PIO Setup FIS has "The Interrupt bit
    // shall be set", and DPIOI2:1 goes idle after the last Data FIS with no
    // Register FIS — so nothing is pending at the end.
    assert_eq!(
        i_bits(&disk, &tf(cmd::READ_SECTORS, 1, 4), 0),
        (vec![true], false)
    );
    assert_eq!(
        i_bits(&disk, &tf(cmd::READ_SECTORS, 3, 4), 0),
        (vec![true, true, true], false)
    );
    assert_eq!(
        i_bits(&disk, &tf(cmd::IDENTIFY, 0, 0), 0),
        (vec![true], false),
        "IDENTIFY DEVICE is on §11.7's list"
    );

    // READ MULTIPLE: one DRQ block, and so one PIO Setup FIS, per four.
    disk.taskfile_start(&tf(cmd::SET_MULTIPLE, 4, 0));
    assert!(disk.taskfile_acknowledge(), "SET MULTIPLE MODE completes");
    assert_eq!(
        i_bits(&disk, &tf(cmd::READ_MULTIPLE, 6, 8), 0),
        (vec![true, true], false)
    );

    // §11.8 DPIOO1: "If this is the first DRQ data block for this command,
    // the Interrupt bit shall be cleared to zero. If this is not the first
    // DRQ data block ... set to one", and DPIOO3 ends on a Register FIS
    // "with ... the Interrupt bit set to one".
    assert_eq!(
        i_bits(&disk, &tf(cmd::WRITE_SECTORS, 1, 30), 0x11),
        (vec![false], true)
    );
    assert_eq!(
        i_bits(&disk, &tf(cmd::WRITE_SECTORS, 3, 30), 0x22),
        (vec![false, true, true], true)
    );
    assert_eq!(
        i_bits(&disk, &tf(cmd::WRITE_MULTIPLE, 6, 40), 0x33),
        (vec![false, true], true)
    );

    // §11.9 DMA data-in: Data FISes with nothing around them, and one
    // Register FIS with the interrupt at the end (DDMAI2). ATA/ATAPI-6 §9.7
    // likewise interrupts a DMA command once, at completion. A few sectors
    // are one block of the drive's buffer, and how many blocks there are
    // is the model's business rather than the protocol's — what the
    // protocol fixes is that none of them is announced.
    assert_eq!(
        i_bits(&disk, &tf(cmd::READ_DMA_EXT, 3, 4), 0),
        (vec![false], true)
    );
    assert_eq!(
        i_bits(&disk, &tf(cmd::WRITE_DMA_EXT, 2, 50), 0x44),
        (vec![false], true)
    );

    // §11.6 non-data (DND1), and an error before any data (DPIOI3).
    assert_eq!(
        i_bits(&disk, &tf(cmd::FLUSH_CACHE, 0, 0), 0),
        (vec![], true)
    );
    assert_eq!(
        i_bits(&disk, &tf(cmd::READ_SECTORS, 1, SECTORS + 5), 0),
        (vec![], true)
    );
}

#[test]
fn a_chs_taskfile_names_the_same_sector_an_lba_one_does() {
    // A taskfile carries CHS the way the registers do — sector in the low
    // byte, cylinder in the next two — and the drive decodes it against the
    // *current* translation. Both paths must land on the same platter.
    let (disk, _store) = drive(false);
    let geometry: Geometry = disk.current_geometry();
    let lba = 40u64;
    let head = (lba / u64::from(geometry.sectors)) % u64::from(geometry.heads);
    let sector = lba % u64::from(geometry.sectors) + 1;
    let cylinder = lba / (u64::from(geometry.sectors) * u64::from(geometry.heads));

    disk.taskfile_start(&Taskfile {
        command: cmd::READ_SECTORS,
        count: 1,
        lba: sector | (cylinder << 8),
        device: head as u8,
        ..Taskfile::default()
    });
    assert_eq!(drain(&disk), stamp(lba));
    assert_eq!(disk.sector_bytes(), SECTOR);
    assert_eq!(disk.taskfile_head(), head as u8);
}
