use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

/// A 1.44M image whose every byte says which sector it is in, so a transfer
/// that reads the wrong sector cannot pass by accident.
fn image_1440k() -> Vec<u8> {
    let mut image = alloc::vec![0u8; 1_474_560];
    for (lba, sector) in image.as_chunks_mut::<512>().0.iter_mut().enumerate() {
        for (i, byte) in sector.iter_mut().enumerate() {
            *byte = (lba as u8) ^ (i as u8);
        }
    }
    image
}

/// What the sector at `lba` holds.
fn sector_of(image: &[u8], lba: usize) -> Vec<u8> {
    image[lba * 512..(lba + 1) * 512].to_vec()
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    /// Low-to-high transitions seen. The level alone cannot tell a second
    /// request from the first one still standing, and on an edge-triggered
    /// 8259A input that is exactly the difference that matters.
    rises: AtomicU32,
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }

    fn rises(&self) -> u32 {
        self.rises.load(Ordering::Relaxed)
    }
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let was = self
            .level
            .swap(u32::from(level.is_high()), Ordering::Relaxed);
        if level.is_high() && was == 0 {
            self.rises.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// A controller with both output pins wired to probes.
struct Rig {
    fdc: Fdc765,
    irq: Arc<Probe>,
    drq: Arc<Probe>,
}

fn rig_with(image: Vec<u8>, readonly: bool) -> Rig {
    let fdc = Fdc765::with_image("test".to_string(), image, "auto", readonly)
        .expect("a standard geometry");
    let ids = WireIdAllocator::new();
    let irq = Arc::new(Probe::default());
    let drq = Arc::new(Probe::default());
    for (port, probe) in [("irq", Arc::clone(&irq)), ("drq", Arc::clone(&drq))] {
        let id = ids.alloc();
        let wire = Wire::builder()
            .source(id)
            .sink(probe as Arc<dyn WireSink>, 0)
            .build_shared();
        fdc.connect(port, WireSource::new(wire, id))
            .expect("both pins exist");
    }
    Rig { fdc, irq, drq }
}

fn rig() -> Rig {
    rig_with(image_1440k(), false)
}

impl Rig {
    fn peek(&self, offset: u64) -> u8 {
        let mut byte = [0u8; 1];
        self.fdc
            .regs
            .read(offset, &mut byte, MemAttrs::DEFAULT)
            .expect("a byte read is legal");
        byte[0]
    }

    fn poke(&self, offset: u64, value: u8) {
        self.fdc
            .regs
            .write(offset, &[value], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
    }

    fn msr(&self) -> u8 {
        self.peek(REG_MSR)
    }

    /// Bring the controller up the way a BIOS does: pulse the reset, open
    /// the DMA gate, spin the motor, and swallow the four reset senses.
    fn power_on(&self) {
        self.poke(REG_DOR, 0x00);
        self.poke(REG_DOR, 0x1c);
        for _ in 0..DRIVES {
            self.command(&[CMD_SENSE_INTERRUPT]);
            let _ = self.results();
        }
    }

    /// Write a command byte and its parameters, checking the handshake as a
    /// driver would.
    fn command(&self, bytes: &[u8]) {
        for byte in bytes {
            assert_eq!(
                self.msr() & (MSR_RQM | MSR_DIO),
                MSR_RQM,
                "the controller must be asking for a command byte"
            );
            self.poke(REG_DATA, *byte);
        }
    }

    /// Drain the result phase the way a driver does: while `RQM` and `DIO`
    /// both say there is a byte.
    fn results(&self) -> Vec<u8> {
        let mut out = Vec::new();
        while self.msr() & (MSR_RQM | MSR_DIO | MSR_CB) == (MSR_RQM | MSR_DIO | MSR_CB) {
            out.push(self.peek(REG_DATA));
        }
        out
    }

    /// Move `count` bytes out of the controller through the DMA seam,
    /// pulsing the terminal count on the last one.
    fn dma_in(&self, count: usize) -> Vec<u8> {
        let peer = self
            .fdc
            .dma_peripheral("drq")
            .expect("the controller offers one on drq");
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            assert!(peer.dma_ready(), "DRQ must still be asserted at byte {i}");
            out.push(peer.dma_read(i + 1 == count));
        }
        out
    }

    /// Move `bytes` into the controller through the DMA seam.
    fn dma_out(&self, bytes: &[u8]) {
        let peer = self
            .fdc
            .dma_peripheral("drq")
            .expect("the controller offers one on drq");
        for (i, byte) in bytes.iter().enumerate() {
            assert!(peer.dma_ready(), "DRQ must still be asserted at byte {i}");
            peer.dma_write(*byte, i + 1 == bytes.len());
        }
    }
}

#[test]
fn a_reset_reports_each_drive_and_then_says_invalid() {
    // The sequence every BIOS runs: pulse /RESET, then poll the chip with
    // SENSE INTERRUPT STATUS until it stops answering.
    let rig = rig();
    rig.poke(REG_DOR, 0x00);
    rig.poke(REG_DOR, 0x0c);
    assert!(rig.irq.high(), "the reset interrupts");
    assert_eq!(rig.msr(), MSR_RQM, "and the chip is ready for a command");

    for unit in 0..4u8 {
        rig.command(&[CMD_SENSE_INTERRUPT]);
        let out = rig.results();
        assert_eq!(out.len(), 2, "ST0 and the present cylinder");
        assert_eq!(out[0], ST0_READY_CHANGED | unit);
    }
    assert!(!rig.irq.high(), "sensing the interrupt drops it");

    rig.command(&[CMD_SENSE_INTERRUPT]);
    assert_eq!(
        rig.results(),
        alloc::vec![ST0_INVALID],
        "and then there is nothing left to say"
    );
}

#[test]
fn holding_the_chip_in_reset_forgets_a_command_in_progress() {
    let rig = rig();
    rig.power_on();
    rig.poke(REG_DATA, 0x46); // a read, whose parameters never arrive
    assert_eq!(rig.msr() & MSR_CB, MSR_CB);
    rig.poke(REG_DOR, 0x10); // /RESET low, motor still on
    assert_eq!(rig.msr(), MSR_RQM, "back to idle with nothing pending");
}

#[test]
fn recalibrate_seeks_to_zero_and_interrupts() {
    let rig = rig();
    rig.power_on();
    rig.command(&[CMD_SEEK, 0x00, 40]);
    rig.command(&[CMD_SENSE_INTERRUPT]);
    assert_eq!(rig.results()[1], 40, "the head moved out to cylinder 40");

    rig.command(&[CMD_RECALIBRATE, 0x00]);
    assert!(rig.irq.high(), "a recalibrate ends with an interrupt");
    assert_eq!(rig.msr() & 0x0f, 0x01, "drive 0 is in the seek mode");
    // No result phase: SENSE INTERRUPT STATUS is how the CPU finds out.
    assert_eq!(rig.msr() & MSR_DIO, 0);

    rig.command(&[CMD_SENSE_INTERRUPT]);
    assert_eq!(
        rig.results(),
        alloc::vec![ST0_SE, 0],
        "seek end on drive 0, present cylinder 0"
    );
    assert!(!rig.irq.high(), "and the interrupt is dropped");
    assert_eq!(rig.msr() & 0x0f, 0, "and the seek bit with it");
}

#[test]
fn seek_reports_the_cylinder_it_was_given() {
    let rig = rig();
    rig.power_on();
    rig.command(&[CMD_SEEK, 0x04, 17]); // head 1, drive 0
    assert!(rig.irq.high());
    rig.command(&[CMD_SENSE_INTERRUPT]);
    let out = rig.results();
    assert_eq!(out[0], ST0_SE | ST0_HD, "seek end, head 1");
    assert_eq!(out[1], 17);
}

#[test]
fn read_data_delivers_the_first_sector_through_dma() {
    let image = image_1440k();
    let rig = rig_with(image.clone(), false);
    rig.power_on();
    rig.command(&[CMD_SPECIFY, 0xdf, 0x02]);
    // MFM read, drive 0 head 0, C=0 H=0 R=1 N=2 EOT=18 GPL=0x1b DTL=0xff.
    rig.command(&[0x46, 0x00, 0, 0, 1, 2, 18, 0x1b, 0xff]);
    assert!(rig.drq.high(), "the execution phase asks for service");
    assert_eq!(rig.msr() & (MSR_CB | MSR_RQM | MSR_NDMA), MSR_CB);

    let got = rig.dma_in(512);
    assert_eq!(got, sector_of(&image, 0));
    assert!(!rig.drq.high(), "and DRQ drops when the count expires");
    assert!(rig.irq.high(), "the result phase interrupts");

    // ST0, ST1, ST2, then the address of the sector *after* the last one
    // transferred — the data sheet's sector counter.
    assert_eq!(rig.results(), alloc::vec![0x00, 0x00, 0x00, 0, 0, 2, 2]);
    assert!(!rig.irq.high(), "reading the first result byte drops it");
}

#[test]
fn a_multitrack_read_crosses_to_the_second_head() {
    let image = image_1440k();
    let rig = rig_with(image.clone(), false);
    rig.power_on();
    // MT|MFM, starting at the last sector of head 0's cylinder 0.
    rig.command(&[CMD_MT | 0x46, 0x00, 0, 0, 18, 2, 18, 0x1b, 0xff]);
    let got = rig.dma_in(1024);
    // (0*2+0)*18 + 17 = 17, then (0*2+1)*18 + 0 = 18.
    assert_eq!(got[..512], sector_of(&image, 17)[..]);
    assert_eq!(got[512..], sector_of(&image, 18)[..]);

    let out = rig.results();
    assert_eq!(out[0], ST0_HD, "the command ended on head 1");
    assert_eq!(&out[3..], &[0, 1, 2, 2], "cylinder 0, head 1, sector 2");
}

#[test]
fn a_read_that_runs_off_the_track_without_a_terminal_count_ends_abnormally() {
    // The data sheet: with no TC the command stops at EOT and sets EN.
    let rig = rig();
    rig.power_on();
    rig.command(&[0x46, 0x00, 0, 0, 1, 2, 1, 0x1b, 0xff]);
    let peer = rig.fdc.dma_peripheral("drq").expect("a peripheral on drq");
    for _ in 0..512 {
        peer.dma_read(false);
    }
    let out = rig.results();
    assert_eq!(out[0], ST0_ABNORMAL);
    assert_eq!(out[1], ST1_EN);
}

#[test]
fn write_data_changes_the_image_and_reads_back() {
    let image = image_1440k();
    let rig = rig_with(image.clone(), false);
    rig.power_on();
    // Sector 3 of cylinder 0, head 0 is linear sector 2.
    let payload: Vec<u8> = (0..512u32).map(|i| (i as u8).wrapping_mul(3)).collect();
    rig.command(&[0x45, 0x00, 0, 0, 3, 2, 18, 0x1b, 0xff]);
    rig.dma_out(&payload);
    assert_eq!(rig.results()[0], 0x00, "a normal termination");
    assert!(rig.fdc.is_dirty());
    assert_eq!(sector_of(&rig.fdc.contents(), 2), payload);
    assert_eq!(
        sector_of(&rig.fdc.contents(), 1),
        sector_of(&image, 1),
        "and no neighbour was touched"
    );

    rig.command(&[0x46, 0x00, 0, 0, 3, 2, 18, 0x1b, 0xff]);
    assert_eq!(rig.dma_in(512), payload);
    assert_eq!(rig.results()[0], 0x00);
}

#[test]
fn a_write_to_a_readonly_medium_sets_write_protect() {
    let image = image_1440k();
    let rig = rig_with(image.clone(), true);
    rig.power_on();
    rig.command(&[0x45, 0x00, 0, 0, 1, 2, 18, 0x1b, 0xff]);
    let out = rig.results();
    assert_eq!(out[0], ST0_ABNORMAL);
    assert_eq!(out[1] & ST1_NW, ST1_NW, "ST1's not-writable bit");
    assert!(!rig.fdc.is_dirty());
    assert_eq!(rig.fdc.contents(), image, "and the medium is untouched");

    // And the drive says so when asked directly.
    rig.command(&[CMD_SENSE_DRIVE, 0x00]);
    let st3 = rig.results();
    assert_eq!(st3.len(), 1, "SENSE DRIVE STATUS returns one byte");
    assert_eq!(
        st3[0] & (ST3_WP | ST3_RY | ST3_T0),
        ST3_WP | ST3_RY | ST3_T0
    );
}

#[test]
fn an_unrecognised_command_answers_with_one_invalid_byte() {
    // Firmware probes with an illegal opcode to find out whether there is a
    // controller here at all.
    let rig = rig();
    rig.power_on();
    for opcode in [0x00u8, 0x01, 0x1a, 0x9c] {
        rig.command(&[opcode]);
        assert_eq!(
            rig.results(),
            alloc::vec![ST0_INVALID],
            "opcode {opcode:#04x} is not a uPD765 command"
        );
        assert!(!rig.irq.high(), "and an invalid command does not interrupt");
    }
}

#[test]
fn read_id_answers_the_header_under_the_head() {
    // 0x4a is READ ID with the MFM bit — the form every PC BIOS issues, and
    // opcode 0x0a underneath (data sheet, command summary).
    let rig = rig();
    rig.power_on();
    rig.command(&[CMD_SEEK, 0x00, 5]);
    rig.command(&[CMD_SENSE_INTERRUPT]);
    let _ = rig.results();
    rig.command(&[0x4a, 0x00]);
    let out = rig.results();
    assert_eq!(out.len(), 7);
    assert_eq!(out[0], 0x00, "a normal termination");
    assert_eq!(&out[3..], &[5, 0, 1, N_512], "cylinder 5, head 0, sector 1");
}

#[test]
fn a_drive_with_no_disk_reports_not_ready() {
    let rig = rig_with(Vec::new(), false);
    rig.power_on();
    rig.command(&[0x46, 0x00, 0, 0, 1, 2, 18, 0x1b, 0xff]);
    let out = rig.results();
    assert_eq!(out[0] & ST0_NR, ST0_NR, "not ready, rather than a fault");
    assert_eq!(out[0] & 0xc0, ST0_ABNORMAL);

    rig.command(&[CMD_SENSE_DRIVE, 0x00]);
    assert_eq!(rig.results()[0] & ST3_RY, 0, "and the drive says so");
    assert_eq!(
        rig.peek(REG_DIR_CCR) & 0x80,
        0x80,
        "an empty drive reads as changed"
    );
}

#[test]
fn a_debug_read_does_not_advance_the_result_phase() {
    let rig = rig();
    rig.power_on();
    rig.command(&[0x4a, 0x00]);
    assert!(rig.irq.high());
    let mut byte = [0u8; 1];
    rig.fdc
        .regs
        .read(REG_DATA, &mut byte, MemAttrs::DEBUG)
        .expect("a debug read is legal");
    assert_eq!(byte[0], 0x00, "ST0, peeked");
    assert!(rig.irq.high(), "and the interrupt is still asserted");
    assert_eq!(
        rig.msr() & (MSR_RQM | MSR_DIO | MSR_CB),
        MSR_RQM | MSR_DIO | MSR_CB,
        "still in the result phase"
    );
    assert_eq!(rig.results().len(), 7, "with every byte still there");

    // A debug write is refused rather than made harmless.
    assert!(
        rig.fdc
            .regs
            .write(REG_DOR, &[0x00], MemAttrs::DEBUG)
            .is_err()
    );
}

#[test]
fn non_dma_mode_moves_a_sector_through_the_data_register() {
    let image = image_1440k();
    let rig = rig_with(image.clone(), false);
    rig.power_on();
    // The AT's DMA gate closed: no DRQ can reach the 8237, so the CPU moves
    // the bytes itself.
    rig.poke(REG_DOR, 0x14);
    rig.command(&[0x46, 0x00, 0, 0, 1, 2, 1, 0x1b, 0xff]);
    assert!(!rig.drq.high(), "no DRQ with the gate closed");

    let mut got = Vec::new();
    while rig.msr() & (MSR_NDMA | MSR_RQM | MSR_DIO) == (MSR_NDMA | MSR_RQM | MSR_DIO) {
        got.push(rig.peek(REG_DATA));
    }
    assert_eq!(got, sector_of(&image, 0));
    // EOT with no terminal count: the data sheet ends the command with EN.
    let out = rig.results();
    assert_eq!(out[0], ST0_ABNORMAL);
    assert_eq!(out[1], ST1_EN);

    // The chip's own ND bit selects the same mode, and with the AT's gate
    // open the per-byte interrupt is delivered as well.
    rig.poke(REG_DOR, 0x1c);
    rig.command(&[CMD_SPECIFY, 0xdf, 0x03]);
    let before = rig.irq.rises();
    rig.command(&[0x46, 0x00, 0, 0, 1, 2, 1, 0x1b, 0xff]);
    assert!(rig.irq.high(), "a byte is waiting");
    assert_eq!(rig.irq.rises(), before + 1, "and it announced itself once");
    assert_eq!(rig.peek(REG_DATA), image[0]);
    assert!(rig.irq.high(), "and so is the next one");
    // The claim the level cannot make. `INT` is reset by the data-register
    // access and raised again by the next byte (uPD765A data sheet, the
    // non-DMA execution phase), so each byte is its own request. The 8259A
    // input this lands on is edge-triggered and latches `IRR` only on a
    // low-to-high transition, so a model that left the line high delivered
    // one interrupt for the whole command and the guest waited for ever.
    assert_eq!(
        rig.irq.rises(),
        before + 2,
        "the second byte is a second request, not the first one still standing"
    );
    let mut bytes = 1u32;
    while rig.msr() & MSR_NDMA != 0 {
        let _ = rig.peek(REG_DATA);
        bytes += 1;
    }
    assert_eq!(bytes, 512, "a whole sector, one byte at a time");
    // One rise per byte, plus the one that opened the result phase — which
    // the byte that ended the transfer used to overwrite with `false`.
    assert_eq!(rig.irq.rises(), before + bytes + 1);
    assert!(rig.irq.high(), "and the result phase is announced");
    let _ = rig.results();

    // And a write travels the same path.
    rig.command(&[CMD_SPECIFY, 0xdf, 0x03]);
    rig.command(&[0x45, 0x00, 0, 0, 2, 2, 2, 0x1b, 0xff]);
    assert_eq!(
        rig.msr() & (MSR_NDMA | MSR_DIO),
        MSR_NDMA,
        "the controller wants bytes rather than offering them"
    );
    for i in 0..512u32 {
        rig.poke(REG_DATA, (i as u8) ^ 0x5a);
    }
    let _ = rig.results();
    let written = sector_of(&rig.fdc.contents(), 1);
    assert_eq!(written[0], 0x5a);
    assert_eq!(written[511], 0xffu8 ^ 0x5a);
}

#[test]
fn format_track_fills_the_track_and_does_not_hang() {
    let rig = rig();
    rig.power_on();
    // N=2, 18 sectors, gap 0x54, filler 0xf6 — what a DOS FORMAT writes.
    rig.command(&[CMD_FORMAT_TRACK, 0x00, 2, 18, 0x54, 0xf6]);
    let mut ids = Vec::new();
    for sector in 1..=18u8 {
        ids.extend_from_slice(&[0, 0, sector, 2]);
    }
    rig.dma_out(&ids);
    let out = rig.results();
    assert_eq!(out.len(), 7);
    assert_eq!(out[0], 0x00);
    let contents = rig.fdc.contents();
    assert!(contents[..18 * 512].iter().all(|b| *b == 0xf6));
    assert_eq!(
        sector_of(&contents, 18),
        sector_of(&image_1440k(), 18),
        "and the second head's track is untouched"
    );
}

#[test]
fn an_image_of_no_known_geometry_is_refused_by_name() {
    let e = Fdc765::with_image("odd".to_string(), alloc::vec![0u8; 1000], "auto", false)
        .expect_err("1000 bytes is no floppy");
    let text = e.to_string();
    assert!(text.contains("1000"), "{text}");
    assert!(
        text.contains("1474560"),
        "and it lists what would have worked: {text}"
    );

    // An explicit geometry that does not match the image is refused too.
    assert!(Fdc765::with_image("odd".to_string(), image_1440k(), "80/2/9", false).is_err());
    // And one that does is taken.
    let fdc = Fdc765::with_image("ok".to_string(), image_1440k(), "80/2/18", false)
        .expect("an explicit geometry");
    assert_eq!(fdc.geometry(), (80, 2, 18));
}

#[test]
fn the_undecoded_offsets_read_as_ones() {
    // The AT's adapter answers four of its eight ports.
    let rig = rig();
    for offset in [0, 1, 2, 3, 6] {
        assert_eq!(rig.peek(offset), 0xff, "offset {offset} is not decoded");
    }
}

#[test]
fn an_access_that_is_not_a_single_byte_is_refused() {
    let rig = rig();
    assert!(
        rig.fdc
            .regs
            .read(REG_MSR, &mut [0u8; 2], MemAttrs::DEFAULT)
            .is_err()
    );
    assert!(
        rig.fdc
            .regs
            .write(REG_DOR, &[0u8; 4], MemAttrs::DEFAULT)
            .is_err()
    );
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    let fdc = Fdc765::new(&Props::new()).expect("an empty drive is a legal machine");
    assert_eq!(fdc.geometry(), (0, 0, 0));
    assert!(!fdc.irq_asserted());
    assert!(Fdc765::new(&Props::new().with("geometery", "auto")).is_err());

    // The path a machine file takes: a media slot the realizer has already
    // bound to bytes, plus the write-protect tab.
    let props = Props::new()
        .with(
            "image",
            crate::core::props::Media::new("floppy", image_1440k()),
        )
        .with("readonly", true);
    let fdc = Fdc765::new(&props).expect("a 1.44M image in a bound slot");
    assert_eq!(fdc.geometry(), (80, 2, 18));
}

#[test]
fn the_medium_is_reachable_through_the_drive_a_build_filed_it_under() {
    use crate::core::hosts::HostObjects;

    // The shape a realized board has: the build owns a `HostObjects`, the
    // controller files itself in it, and whoever built the machine looks it
    // up afterwards — which is the only route to the medium once
    // `Bindings` has claimed `pc.fdc` and a test can no longer construct it.
    let hosts = Arc::new(HostObjects::new());
    let mut props = Props::new().with(
        "image",
        crate::core::props::Media::new("floppy", image_1440k()),
    );
    props.set_hosts(Arc::clone(&hosts));
    let fdc = Fdc765::new(&props).expect("a 1.44M image in a bound slot");
    assert_eq!(fdc.drive_name(), drives::DEFAULT_NAME);

    let drive = drives::get(&hosts, drives::DEFAULT_NAME)
        .expect("a drive, not a name collision")
        .expect("the controller filed itself");
    assert!(drive.is_occupied());
    assert_eq!(drive.geometry(), Some((80, 2, 18)));
    assert_eq!(drive.is_dirty(), Some(false));
    assert_eq!(
        drive.contents().expect("a medium").len(),
        image_1440k().len()
    );
    assert_eq!(drives::names(&hosts), alloc::vec![String::from("fd0")]);

    // What the whole thing is for: a write the *guest* made is visible on
    // the medium from outside the controller, so a test need not read it
    // back through the same sector buffer that wrote it.
    {
        let mut state = fdc.regs.state.lock();
        state.image[512] = 0xa5;
        state.dirty = true;
    }
    assert_eq!(drive.contents().expect("a medium")[512], 0xa5);
    assert_eq!(drive.is_dirty(), Some(true));

    // A second controller on the same name is a machine-file error rather
    // than a silent overwrite of whose medium is reachable.
    let mut second = Props::new();
    second.set_hosts(Arc::clone(&hosts));
    let e = Fdc765::new(&second).expect_err("fd0 is taken").to_string();
    assert!(e.contains("fd0"), "{e}");

    // And a name of its own is fine.
    let mut third = Props::new().with("drive", "fd1");
    third.set_hosts(Arc::clone(&hosts));
    let other = Fdc765::new(&third).expect("fd1 is free");
    assert_eq!(other.drive_name(), "fd1");
    assert_eq!(
        drives::get(&hosts, "fd1")
            .expect("no collision")
            .expect("filed")
            .contents(),
        Some(alloc::vec![]),
        "an empty drive is a controller with no disk, not an absent one"
    );

    // A controller a unit test built directly meets nobody, which is what
    // makes every other test in this file work without a build.
    assert_eq!(
        Fdc765::with_image(String::from("x"), Vec::new(), "auto", false)
            .expect("legal")
            .drive_name(),
        "<unattached>"
    );
}

#[test]
fn a_snapshot_round_trips_the_controller_state() {
    let saved = rig();
    saved.power_on();
    saved.command(&[CMD_SPECIFY, 0xdf, 0x02]);
    saved.command(&[CMD_SEEK, 0x01, 12]); // drive 1, which has no disk
    saved.command(&[0x46, 0x00, 0, 0, 4, 2, 18, 0x1b, 0xff]);
    // Stop in the middle of the execution phase, which is the interesting
    // moment: half a sector is buffered and a transfer is live.
    let peer = saved
        .fdc
        .dma_peripheral("drq")
        .expect("a peripheral on drq");
    for _ in 0..100 {
        peer.dma_read(false);
    }

    let mut shape = MachineShape::new();
    shape.add_device("fdc", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fdc", CLASS.name, CLASS.version).unwrap();
        saved.fdc.save(&mut chunk).unwrap();
    }
    let first = w.to_vec().unwrap();

    let restored = rig();
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("fdc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.fdc.load(&mut chunk.reader()).unwrap();

    let mut shape = MachineShape::new();
    shape.add_device("fdc", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fdc", CLASS.name, CLASS.version).unwrap();
        restored.fdc.save(&mut chunk).unwrap();
    }
    assert_eq!(
        first,
        w.to_vec().unwrap(),
        "the same state saves the same bytes"
    );

    // And the restored controller carries on where the other stopped.
    assert_eq!(restored.msr() & MSR_CB, MSR_CB);
    assert!(restored.drq.high(), "the transfer is still live");
    assert_eq!(
        restored.dma_in(412),
        sector_of(&image_1440k(), 3)[100..].to_vec()
    );
    assert_eq!(restored.results()[3..].to_vec(), alloc::vec![0, 0, 5, 2]);

    // The other drive's head position came back too.
    restored.command(&[CMD_SENSE_INTERRUPT]);
    assert_eq!(restored.results()[1], 12);
}

// -----------------------------------------------------------------------
// the door
// -----------------------------------------------------------------------

/// The controller's door, as a host reaches it.
fn door(rig: &Rig) -> medium::MediaPort {
    medium::MediaPort::new(Arc::clone(&rig.fdc.regs) as Arc<dyn medium::Removable>)
}

/// Read sector `lba` the way a driver does, through a DMA read, and hand
/// back what came off the medium.
fn read_sector(rig: &Rig, lba: usize) -> Vec<u8> {
    // Cylinder 0, head 0, and the sector number is one-based.
    rig.command(&[0x46, 0x00, 0, 0, (lba + 1) as u8, 2, 18, 0x1b, 0xff]);
    let peer = rig.fdc.dma_peripheral("drq").expect("a peripheral on drq");
    let mut out = Vec::new();
    for _ in 0..512 {
        out.push(peer.dma_read(false));
    }
    peer.dma_read(true);
    let _ = rig.results();
    out
}

/// Step the head with a disk in the drive, which is what clears `DSKCHG`.
fn step(rig: &Rig, cylinder: u8) {
    rig.command(&[CMD_SEEK, 0x00, cylinder]);
    rig.command(&[CMD_SENSE_INTERRUPT]);
    let _ = rig.results();
}

#[test]
fn a_diskette_goes_in_and_comes_out_through_the_seam() {
    let rig = rig_with(Vec::new(), false);
    rig.power_on();
    let door = door(&rig);

    let bays = door.bays();
    assert_eq!(bays.len(), 1);
    assert_eq!(bays[0].name, "0");
    assert!(bays[0].medium.is_none(), "an empty drive reads empty");

    let image = image_1440k();
    door.insert("0", medium::from_bytes(&image), false)
        .expect("a 1.44M image fits a standard geometry");
    let held = door.bays()[0].medium.clone().expect("a diskette is in it");
    assert_eq!(held.capacity, 1_474_560);
    assert!(!held.write_protected);
    assert_eq!(read_sector(&rig, 3), sector_of(&image, 3), "and it reads");

    door.eject("0").expect("it comes out");
    assert!(door.bays()[0].medium.is_none());
    // The interface's own "no medium" answer, unchanged: not ready in ST0
    // rather than a fault, which is what the drive has always said.
    rig.command(&[0x46, 0x00, 0, 0, 1, 2, 18, 0x1b, 0xff]);
    let out = rig.results();
    assert_eq!(out[0] & ST0_NR, ST0_NR);
    assert_eq!(out[0] & 0xc0, ST0_ABNORMAL);

    // And a bay this controller does not have is named rather than ignored.
    let e = door
        .insert("1", medium::from_bytes(&image), false)
        .expect_err("unit 1 has no medium in this model");
    assert!(format!("{e}").contains('0'), "{e}");
}

#[test]
fn a_swap_sets_dskchg_until_the_head_is_stepped() {
    // *IBM PC/AT Technical Reference*, diskette adapter: the digital input
    // register's bit 7 is set when the door is opened and cleared by a
    // step pulse with a diskette in the drive. That is what INT 13h
    // AH=16h reports, and what makes a DOS throw away its cached FAT.
    let rig = rig();
    rig.power_on();
    step(&rig, 4);
    assert_eq!(rig.peek(REG_DIR_CCR) & 0x80, 0, "settled before the swap");

    let door = door(&rig);
    door.insert("0", medium::from_bytes(&image_1440k()), false)
        .expect("the same shape of diskette");
    assert_eq!(
        rig.peek(REG_DIR_CCR) & 0x80,
        0x80,
        "opening the door is what raises it"
    );
    // The head did not move and no interrupt was raised: the change line
    // is a level the program polls, not a request.
    assert!(!rig.irq.high(), "a swap is not an interrupt");

    step(&rig, 5);
    assert_eq!(rig.peek(REG_DIR_CCR) & 0x80, 0, "a step with a disk in it");

    // An eject raises it too, and an empty drive never clears it: there is
    // nothing to step against.
    door.eject("0").expect("it comes out");
    assert_eq!(rig.peek(REG_DIR_CCR) & 0x80, 0x80);
    step(&rig, 6);
    assert_eq!(rig.peek(REG_DIR_CCR) & 0x80, 0x80);
}

#[test]
fn an_inserted_diskette_can_be_write_protected() {
    let rig = rig_with(Vec::new(), false);
    rig.power_on();
    let door = door(&rig);
    door.insert("0", medium::from_bytes(&image_1440k()), true)
        .expect("it goes in");
    assert!(door.bays()[0].medium.clone().expect("held").write_protected);
    // ST3 bit 6 is what a driver reads for the tab.
    rig.command(&[CMD_SENSE_DRIVE, 0x00]);
    assert_eq!(rig.results()[0] & ST3_WP, ST3_WP, "the tab is open");
}

#[test]
fn a_debug_read_of_the_change_line_leaves_it_where_it_was() {
    // `MemAttrs::debug` is the rule every MMIO surface keeps, and the
    // change line is exactly the kind of thing an inspection could
    // plausibly clear. It does not, because nothing but a step does.
    let rig = rig();
    rig.power_on();
    door(&rig)
        .insert("0", medium::from_bytes(&image_1440k()), false)
        .expect("it goes in");
    let mut byte = [0u8; 1];
    for _ in 0..4 {
        rig.fdc
            .regs
            .read(REG_DIR_CCR, &mut byte, MemAttrs::DEBUG)
            .expect("a debug byte read is legal");
        assert_eq!(byte[0] & 0x80, 0x80);
    }
    assert_eq!(rig.peek(REG_DIR_CCR) & 0x80, 0x80, "and still set");
}

#[test]
fn a_snapshot_round_trips_with_a_diskette_and_without_one() {
    // The image itself is not in the chunk — see `Device::save` — so what
    // this asserts is that the *controller* state either side of a swap
    // saves and restores to the same bytes, with a medium and with none.
    for present in [true, false] {
        let saved = rig_with(Vec::new(), false);
        saved.power_on();
        let door = door(&saved);
        door.insert("0", medium::from_bytes(&image_1440k()), false)
            .expect("it goes in");
        if !present {
            door.eject("0").expect("it comes out");
        }
        let mut shape = MachineShape::new();
        shape.add_device("fdc", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("fdc", CLASS.name, CLASS.version).unwrap();
            saved.fdc.save(&mut chunk).unwrap();
        }
        let first = w.to_vec().unwrap();

        let restored = rig_with(Vec::new(), false);
        let reader = StateReader::new(&first).expect("a snapshot we just wrote");
        let chunk = reader
            .load("fdc", CLASS.name, CLASS.version, &Migrations::new())
            .expect("the chunk we just wrote");
        restored.fdc.load(&mut chunk.reader()).unwrap();

        let mut shape = MachineShape::new();
        shape.add_device("fdc", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("fdc", CLASS.name, CLASS.version).unwrap();
            restored.fdc.save(&mut chunk).unwrap();
        }
        assert_eq!(first, w.to_vec().unwrap(), "present = {present}");
    }
}
