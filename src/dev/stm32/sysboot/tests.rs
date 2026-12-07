//! `st.sysboot`, frame by frame, against a C0 flash and a host that drives
//! the I2C bus by hand.
//!
//! The device is lazily advanced; these tests move its tick themselves with
//! [`Sysboot::advance_to`] rather than standing a scheduler up. The frames are
//! AN4221's, byte for byte.

use super::*;

use crate::core::props::Value;
use crate::core::space::{AccessPurpose, RamStore, UnassignedPolicy};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::value::Width;
use crate::core::wire::{Wire, WireIdAllocator};
use crate::dev::stm32::flash::Flash;

const SIZE: u64 = 32 * 1024;

#[derive(Debug, Default)]
struct Probe {
    edges: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.edges.fetch_add(1, Ordering::Relaxed);
        }
    }
}

struct Rig {
    flash: Flash,
    boot: Sysboot,
    bus: Arc<I2cBus>,
    space: Arc<AddressSpace>,
    resets: Arc<Probe>,
}

fn flash(optr: Option<u64>) -> Flash {
    let mut props = Props::new()
        .with("variant", Value::Str(String::from("c0")))
        .with("size", Value::Uint(SIZE));
    if let Some(optr) = optr {
        props = props.with("optr", Value::Uint(optr));
    }
    Flash::new(&props).expect("a flash")
}

impl Rig {
    /// A blank C011 out of power-on: the empty check sends it to system memory.
    fn blank() -> Rig {
        Rig::with(flash(None), &[])
    }

    fn with(flash: Flash, image: &[u8]) -> Rig {
        flash.load_image(0, image).unwrap();
        let bus = Arc::new(I2cBus::new());
        let boot = Sysboot::build(
            Some(Arc::clone(&bus)),
            String::from("eflash"),
            Config {
                address: DEFAULT_ADDRESS,
                pid: DEFAULT_PID,
                rom_base: ROM_BASE,
                ram_size: 6 * 1024,
                program_us: DEFAULT_PROGRAM_US,
                erase_us: DEFAULT_ERASE_US,
                mass_erase_us: DEFAULT_MASS_ERASE_US,
                boot0: false,
            },
        );
        bus.attach(boot.slave()).unwrap();
        let space = Arc::new(AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT));
        {
            let mut topo = space.topology();
            topo.map(Device::region(&flash, "array").unwrap(), FLASH_BASE)
                .unwrap();
            topo.map(
                Arc::new(Region::ram("sram", Arc::new(RamStore::new(6 * 1024)))) as RegionRef,
                SRAM_BASE,
            )
            .unwrap();
            topo.map(Device::region(&boot, "rom").unwrap(), ROM_BASE)
                .unwrap();
        }
        boot.attach(flash.port().expect("a C0 has a port"), Arc::clone(&space));

        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let resets = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&resets) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&boot, CORE_RESET_PIN, WireSource::new(wire, id)).unwrap();

        Device::reset(&flash, ResetKind::Cold);
        Device::reset(&boot, ResetKind::Cold);
        Rig {
            flash,
            boot,
            bus,
            space,
            resets,
        }
    }

    fn addr() -> Address {
        Address::seven(DEFAULT_ADDRESS).unwrap()
    }

    /// One Send frame: START, address+W, the bytes, STOP. Whether the
    /// address was taken.
    fn send(&self, bytes: &[u8]) -> Ack {
        let ack = self.bus.start(Rig::addr(), Direction::Write);
        if ack.is_ack() {
            for &b in bytes {
                assert!(self.bus.write(b).is_ack(), "every data byte is taken");
            }
        }
        self.bus.stop();
        ack
    }

    fn command(&self, cmd: u8) {
        assert!(self.send(&[cmd, !cmd]).is_ack());
    }

    /// One Receive frame of `n` bytes.
    fn receive(&self, n: usize) -> Vec<u8> {
        assert!(self.bus.start(Rig::addr(), Direction::Read).is_ack());
        let out = (0..n)
            .map(|i| self.bus.read(if i + 1 == n { Ack::Nack } else { Ack::Ack }))
            .collect();
        self.bus.stop();
        out
    }

    /// Receive frames of these lengths, each in a transaction of its own
    /// (AN4221 §2, Note), and their bytes one after another.
    fn frames(&self, lens: &[usize]) -> Vec<u8> {
        lens.iter().flat_map(|&n| self.receive(n)).collect()
    }

    /// One Wait-for-ACK frame.
    fn reply(&self) -> u8 {
        self.receive(1)[0]
    }

    /// An address frame: four bytes MSB first and their XOR.
    fn address_frame(&self, addr: u32) {
        let b = addr.to_be_bytes();
        assert!(
            self.send(&[b[0], b[1], b[2], b[3], b[0] ^ b[1] ^ b[2] ^ b[3]])
                .is_ack()
        );
    }

    fn tick(&self) -> u64 {
        Device::current_tick(&self.boot)
    }

    fn run(&self, ticks: u64) {
        self.boot.advance_to(self.tick() + ticks);
    }

    /// Poll a No-Stretch command's answer until it is not BUSY, running the
    /// clock a millisecond between polls. Returns the answer and the polls.
    fn poll(&self) -> (u8, u32) {
        let mut polls = 0;
        loop {
            let b = self.reply();
            if b != BUSY {
                return (b, polls);
            }
            polls += 1;
            assert!(polls < 1000, "BUSY forever");
            self.run(1000);
        }
    }

    fn write_memory(&self, cmd: u8, addr: u32, data: &[u8]) {
        self.command(cmd);
        assert_eq!(self.reply(), ACK);
        self.address_frame(addr);
        assert_eq!(self.reply(), ACK);
        let mut frame = alloc::vec![(data.len() - 1) as u8];
        frame.extend_from_slice(data);
        frame.push(frame.iter().fold(0, |a, b| a ^ b));
        assert!(self.send(&frame).is_ack());
    }

    fn read_memory(&self, addr: u32, len: usize) -> Vec<u8> {
        self.command(0x11);
        assert_eq!(self.reply(), ACK);
        self.address_frame(addr);
        assert_eq!(self.reply(), ACK);
        let n = (len - 1) as u8;
        assert!(self.send(&[n, !n]).is_ack());
        assert_eq!(self.reply(), ACK);
        self.receive(len)
    }

    fn mass_erase(&self, cmd: u8) {
        self.command(cmd);
        assert_eq!(self.reply(), ACK);
        assert!(self.send(&[0xff, 0xff, 0x00]).is_ack());
    }
}

/// A little vector table: SP, then the reset handler.
fn vectors(sp: u32, pc: u32) -> Vec<u8> {
    let mut v = sp.to_le_bytes().to_vec();
    v.extend_from_slice(&pc.to_le_bytes());
    v
}

// ---------------------------------------------------------------------------
// The boot decision
// ---------------------------------------------------------------------------

#[test]
fn rm0490_table_9_decides_the_boot_area() {
    const SHIPPED: u32 = 0x3fef_feaa; // nBOOT_SEL, nBOOT1, nBOOT0 all set
    let empty = ACR_EMPTY;
    use BootArea::*;
    // nBOOT_SEL = 1: nBOOT0 decides, the pin does not.
    assert_eq!(BootArea::select(SHIPPED, 0, 0, true), MainFlash);
    assert_eq!(
        BootArea::select(SHIPPED, 0, empty, false),
        SystemMemory,
        "empty check"
    );
    assert_eq!(
        BootArea::select(SHIPPED & !OPTR_NBOOT0, 0, 0, false),
        SystemMemory
    );
    assert_eq!(
        BootArea::select(SHIPPED & !(OPTR_NBOOT0 | OPTR_NBOOT1), 0, 0, false),
        Sram
    );
    // nBOOT_SEL = 0: the BOOT0 pin.
    let legacy = SHIPPED & !OPTR_NBOOT_SEL;
    assert_eq!(BootArea::select(legacy, 0, 0, false), MainFlash);
    assert_eq!(BootArea::select(legacy, 0, 0, true), SystemMemory);
    assert_eq!(BootArea::select(legacy & !OPTR_NBOOT1, 0, 0, true), Sram);
    assert_eq!(BootArea::select(legacy, 0, empty, false), SystemMemory);
    // BOOT_LOCK beats everything, the empty check included.
    assert_eq!(
        BootArea::select(legacy, SECR_BOOT_LOCK, empty, true),
        MainFlash
    );
    assert_eq!(SystemMemory.mem_mode(), 1);
    assert_eq!(Sram.mem_mode(), 3);
}

#[test]
fn a_blank_part_boots_the_bootloader_and_a_programmed_one_does_not() {
    let rig = Rig::blank();
    assert_eq!(rig.boot.boot_area(), BootArea::SystemMemory);
    assert!(rig.boot.active());

    let programmed = Rig::with(flash(None), &vectors(0x2000_1800, 0x0800_0101));
    assert_eq!(programmed.boot.boot_area(), BootArea::MainFlash);
    assert!(!programmed.boot.active());
    // And a bootloader that is not running does not answer.
    assert_eq!(programmed.send(&[0x00, 0xff]), Ack::Nack);

    // nBOOT0 cleared under nBOOT_SEL: the bootloader, however full the flash.
    let strapped = Rig::with(
        flash(Some(0x3fef_feaa & !u64::from(OPTR_NBOOT0))),
        &vectors(0x2000_1800, 0x0800_0101),
    );
    assert_eq!(strapped.boot.boot_area(), BootArea::SystemMemory);
}

#[test]
fn a_fetch_from_system_memory_starts_the_bootloader_and_a_debug_read_does_not() {
    let rig = Rig::with(flash(None), &vectors(0x2000_1800, 0x0800_0101));
    assert!(!rig.boot.active());
    let park = ROM_BASE + PARK_OFFSET;
    rig.space
        .read(
            park,
            Width::U16,
            MemAttrs::DEBUG.with_purpose(AccessPurpose::FETCH),
        )
        .unwrap();
    assert!(!rig.boot.active(), "a debugger's look moves nothing");
    let insn = rig
        .space
        .read(
            park,
            Width::U16,
            MemAttrs::DEFAULT.with_purpose(AccessPurpose::FETCH),
        )
        .unwrap();
    assert_eq!(insn, 0xbf30, "WFI");
    assert!(rig.boot.active(), "an application jumped into the ROM");
}

#[test]
fn system_memory_holds_a_vector_table_the_idle_loop_and_the_bootloader_id() {
    let rig = Rig::blank();
    let rd = |addr: u64, w| rig.space.read(addr, w, MemAttrs::DEBUG).unwrap();
    assert_eq!(rd(ROM_BASE, Width::U32), u64::from(STACK));
    let park = (ROM_BASE + PARK_OFFSET) | 1;
    assert_eq!(rd(ROM_BASE + 4, Width::U32), park, "reset");
    assert_eq!(rd(ROM_BASE + 0x0c, Width::U32), park, "HardFault");
    assert_eq!(rd(ROM_BASE + 0xbc, Width::U32), park, "IRQ31");
    assert_eq!(rd(ROM_BASE + PARK_OFFSET + 2, Width::U16), 0xe7fd, "B .-4");
    assert_eq!(rd(0x1fff_17fe, Width::U8), 0x51, "AN2606 Table 3");
    assert!(
        rig.space
            .write(ROM_BASE, Width::U32, 0, MemAttrs::DEFAULT)
            .is_err(),
        "a ROM"
    );
}

// ---------------------------------------------------------------------------
// Get, Get Version, Get ID
// ---------------------------------------------------------------------------

#[test]
fn get_returns_the_v1_1_command_list() {
    let rig = Rig::blank();
    rig.command(0x00);
    assert_eq!(rig.reply(), ACK);
    let data = rig.receive(19);
    assert_eq!(data[0], 17, "N = number of bytes to follow - 1");
    assert_eq!(data[1], 0x11, "protocol V1.1");
    assert_eq!(
        &data[2..],
        &[
            0x00, 0x01, 0x02, 0x11, 0x21, 0x31, 0x44, 0x63, 0x73, 0x82, 0x92, 0x32, 0x45, 0x64,
            0x74, 0x83, 0x93
        ]
    );
    assert_eq!(rig.reply(), ACK);
}

/// AN2606 Rev 71 Table 3 gives the C011 I2C protocol V1.1, and AN4221 Rev 16
/// §2.1 gives V1.1's Get answer byte by byte: ACK; N = 17; version 0x11;
/// seventeen codes; ACK. The host here reads it the way the issue's host does
/// (rsemu#192): `00 FF`, the ACK, then the data frame into a 20-byte buffer
/// — N + 2 for a V1.2 list — and then one byte that must be the final ACK.
#[test]
fn get_answers_the_c011_list_in_frames_and_an_overlong_read_leaves_the_ack() {
    const C011: [u8; 17] = [
        0x00, 0x01, 0x02, 0x11, 0x21, 0x31, 0x44, 0x63, 0x73, 0x82, 0x92, 0x32, 0x45, 0x64, 0x74,
        0x83, 0x93,
    ];
    let rig = Rig::blank();
    assert!(rig.send(&[0x00, 0xff]).is_ack());
    assert_eq!(rig.reply(), ACK);
    let data = rig.receive(20);
    assert_eq!(data[0], 0x11, "N: the version and 17 codes, less one");
    assert_eq!(usize::from(data[0]) + 2, 19, "the data frame's length");
    assert_eq!(data[1], 0x11, "I2C protocol V1.1");
    assert_eq!(&data[2..19], &C011);
    assert_eq!(data[19], 0xff, "past the data frame: nothing of the next");
    assert_eq!(rig.reply(), ACK, "the closing ACK is a frame of its own");
    // And the exact read AN4221 Figure 2 describes gets the same bytes.
    rig.command(0x00);
    let all = rig.frames(&[1, 19, 1]);
    assert_eq!(all[0], ACK);
    assert_eq!(&all[1..20], &data[..19]);
    assert_eq!(all[20], ACK);
    // Nothing is left queued.
    assert_eq!(rig.reply(), 0xff);
}

#[test]
fn a_frame_read_in_pieces_carries_on_in_the_next_transaction() {
    // Splitting one frame across transactions is the host's business: the
    // rest of it is still there, and the frame after it waits its turn.
    let rig = Rig::blank();
    rig.command(0x02);
    assert_eq!(rig.reply(), ACK);
    assert_eq!(rig.receive(2), [0x01, 0x04]);
    assert_eq!(rig.receive(2), [0x43, 0xff]);
    assert_eq!(rig.reply(), ACK);
}

#[test]
fn the_v1_2_and_special_commands_are_not_the_c011s() {
    // AN4221 §2.1 lists 0xA1 only from V1.2 and 0x50/0x51 in no V1.x list;
    // a command the bootloader does not have is NACKed (Table 2, note 1).
    let rig = Rig::blank();
    for cmd in [0xa1, 0x50, 0x51] {
        rig.command(cmd);
        assert_eq!(rig.reply(), NACK, "{cmd:#x}");
    }
}

#[test]
fn get_version_and_get_id() {
    let rig = Rig::blank();
    rig.command(0x01);
    assert_eq!(rig.frames(&[1, 1, 1]), [ACK, 0x11, ACK]);
    rig.command(0x02);
    assert_eq!(rig.frames(&[1, 3, 1]), [ACK, 0x01, 0x04, 0x43, ACK]);
}

#[test]
fn a_bad_complement_an_unknown_command_and_the_protection_commands_are_nacked() {
    let rig = Rig::blank();
    assert!(rig.send(&[0x00, 0x00]).is_ack());
    assert_eq!(rig.reply(), NACK);
    for cmd in [0x03, 0x63, 0x64, 0x73, 0x74, 0x82, 0x83, 0x92, 0x93, 0xa1] {
        rig.command(cmd);
        assert_eq!(rig.reply(), NACK, "{cmd:#x}");
    }
    // And the bootloader is back at the top: Get still works.
    rig.command(0x01);
    assert_eq!(rig.frames(&[1, 1, 1]), [ACK, 0x11, ACK]);
}

// ---------------------------------------------------------------------------
// Write Memory, Read Memory
// ---------------------------------------------------------------------------

#[test]
fn write_memory_then_read_memory_round_trips_256_bytes() {
    let rig = Rig::blank();
    let data: Vec<u8> = (0..=255u8).map(|i| i.wrapping_mul(7) ^ 0x5a).collect();
    rig.write_memory(0x32, 0x0800_0100, &data);
    // 32 double words at 85 us: BUSY until 2720 us have passed.
    let start = rig.tick();
    assert_eq!(rig.reply(), BUSY);
    let (answer, polls) = rig.poll();
    assert_eq!(answer, ACK);
    assert_eq!(polls, 3, "BUSY at 0, 1 ms and 2 ms; ACK at 3 ms");
    assert!(rig.tick() - start >= 32 * 85);
    // The flash has it, through the flash's own store.
    assert_eq!(&rig.flash.contents()[0x100..0x200], &data[..]);
    assert_eq!(rig.read_memory(0x0800_0100, 256), data);
}

#[test]
fn write_memory_to_sram_is_immediate() {
    let rig = Rig::blank();
    rig.write_memory(0x31, 0x2000_1000, &[1, 2, 3, 4]);
    assert_eq!(rig.reply(), ACK);
    assert_eq!(rig.read_memory(0x2000_1000, 4), [1, 2, 3, 4]);
}

#[test]
fn the_stretching_write_holds_scl_until_the_flash_is_done() {
    let rig = Rig::blank();
    rig.write_memory(0x31, 0x0800_0000, &[0xaa; 8]);
    // The host addresses the device for the answer and it stretches.
    assert!(rig.bus.start(Rig::addr(), Direction::Read).is_ack());
    assert!(rig.bus.stretching());
    rig.run(84);
    assert!(rig.bus.stretching());
    rig.run(1);
    assert!(!rig.bus.stretching(), "one double word, 85 us");
    assert_eq!(rig.bus.read(Ack::Nack), ACK);
    rig.bus.stop();
}

#[test]
fn a_write_over_programmed_flash_is_nacked() {
    let rig = Rig::blank();
    rig.write_memory(0x32, 0x0800_0000, &[0x12; 8]);
    assert_eq!(rig.poll().0, ACK);
    rig.write_memory(0x32, 0x0800_0000, &[0x34; 8]);
    assert_eq!(rig.poll().0, NACK, "PROGERR");
    assert_eq!(&rig.flash.contents()[..8], &[0x12; 8]);
}

#[test]
fn a_bad_checksum_or_address_is_nacked() {
    let rig = Rig::blank();
    // Address checksum wrong.
    rig.command(0x11);
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x08, 0, 0, 0, 0x00]).is_ack());
    assert_eq!(rig.reply(), NACK);
    // An address nothing is at.
    rig.command(0x31);
    assert_eq!(rig.reply(), ACK);
    rig.address_frame(0x4000_0000);
    assert_eq!(rig.reply(), NACK);
    // A data checksum wrong.
    rig.command(0x32);
    assert_eq!(rig.reply(), ACK);
    rig.address_frame(0x0800_0000);
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x00, 0x55, 0x00]).is_ack());
    assert_eq!(rig.reply(), NACK);
    assert_eq!(rig.flash.contents()[0], 0xff, "nothing written");
    // A read count whose complement is wrong.
    rig.command(0x11);
    assert_eq!(rig.reply(), ACK);
    rig.address_frame(0x0800_0000);
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x03, 0x03]).is_ack());
    assert_eq!(rig.reply(), NACK);
}

#[test]
fn read_memory_reaches_system_memory() {
    let rig = Rig::blank();
    assert_eq!(rig.read_memory(0x1fff_17fe, 1), [BOOTLOADER_ID]);
}

// ---------------------------------------------------------------------------
// Erase
// ---------------------------------------------------------------------------

#[test]
fn mass_erase_leaves_the_array_erased() {
    let rig = Rig::with(
        flash(Some(0x3fef_feaa & !u64::from(OPTR_NBOOT0))),
        &[0u8; 4096],
    );
    assert!(rig.boot.active());
    rig.mass_erase(0x45);
    let start = rig.tick();
    let (answer, _) = rig.poll();
    assert_eq!(answer, ACK);
    assert!(rig.tick() - start >= DEFAULT_MASS_ERASE_US, "BUSY for tME");
    assert!(rig.flash.contents().iter().all(|&b| b == 0xff));
}

#[test]
fn an_answer_due_between_a_busy_and_its_acknowledge_is_not_lost() {
    // A wired host's read: the byte goes out on one clock edge and the
    // acknowledge comes back nine clocks later. When the erase ends in
    // between, the acknowledge belongs to the BUSY that went out, and the
    // ACK is still there for the next poll.
    let rig = Rig::blank();
    rig.mass_erase(0x45);
    assert!(rig.bus.start(Rig::addr(), Direction::Read).is_ack());
    assert_eq!(rig.bus.read_byte(), BUSY);
    rig.run(DEFAULT_MASS_ERASE_US);
    rig.bus.read_ack(Ack::Nack);
    rig.bus.stop();
    assert_eq!(rig.reply(), ACK, "the answer waited for its own read");
}

#[test]
fn a_page_erase_takes_the_pages_it_names() {
    let rig = Rig::with(
        flash(Some(0x3fef_feaa & !u64::from(OPTR_NBOOT0))),
        &[0u8; 8192],
    );
    // Erase pages 1 and 3: N - 1 = 1, then 00 01 00 03 and their XOR.
    rig.command(0x44);
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x00, 0x01, 0x01]).is_ack());
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x00, 0x01, 0x00, 0x03, 0x02]).is_ack());
    assert!(rig.bus.start(Rig::addr(), Direction::Read).is_ack());
    assert!(rig.bus.stretching(), "Erase, not No-Stretch Erase");
    rig.run(2 * DEFAULT_ERASE_US);
    assert_eq!(rig.bus.read(Ack::Nack), ACK);
    rig.bus.stop();
    let c = rig.flash.contents();
    let page = |n: usize| &c[n * 2048..(n + 1) * 2048];
    assert!(page(0).iter().all(|&b| b == 0));
    assert!(page(1).iter().all(|&b| b == 0xff));
    assert!(page(2).iter().all(|&b| b == 0));
    assert!(page(3).iter().all(|&b| b == 0xff));
}

#[test]
fn a_bank_erase_and_a_page_past_the_end_are_nacked() {
    let rig = Rig::blank();
    rig.command(0x45);
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0xff, 0xfe, 0x01]).is_ack());
    assert_eq!(rig.reply(), NACK, "no bank 1 erase on a one-bank part");
    rig.command(0x45);
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x00, 0x00, 0x00]).is_ack());
    assert_eq!(rig.reply(), ACK);
    assert!(rig.send(&[0x00, 0x10, 0x10]).is_ack());
    assert_eq!(rig.reply(), NACK, "a C011x6 has pages 0 to 15");
}

#[test]
fn a_busy_bootloader_does_not_take_a_new_command() {
    let rig = Rig::blank();
    rig.mass_erase(0x45);
    assert_eq!(rig.send(&[0x01, 0xfe]), Ack::Nack);
    rig.run(DEFAULT_MASS_ERASE_US);
    assert_eq!(rig.reply(), ACK);
    rig.command(0x01);
    assert_eq!(rig.frames(&[1, 1, 1]), [ACK, 0x11, ACK]);
}

// ---------------------------------------------------------------------------
// Read protection
// ---------------------------------------------------------------------------

#[test]
fn under_rdp_only_the_get_commands_are_accepted() {
    // RDP level 1 (anything but 0xAA and 0xCC), and nBOOT0 cleared.
    let rig = Rig::with(flash(Some(0x3fef_fe00 & !u64::from(OPTR_NBOOT0))), &[]);
    assert!(rig.boot.active());
    rig.command(0x02);
    assert_eq!(rig.frames(&[1, 3, 1]), [ACK, 0x01, 0x04, 0x43, ACK]);
    for cmd in [0x11, 0x21, 0x31, 0x32, 0x44, 0x45] {
        rig.command(cmd);
        assert_eq!(rig.reply(), NACK, "{cmd:#x}");
    }
}

// ---------------------------------------------------------------------------
// Go
// ---------------------------------------------------------------------------

#[test]
fn go_resets_the_core_into_the_application() {
    let rig = Rig::blank();
    rig.write_memory(0x32, 0x0800_0000, &vectors(0x2000_1800, 0x0800_00c1));
    assert_eq!(rig.poll().0, ACK);
    rig.command(0x21);
    assert_eq!(rig.reply(), ACK);
    rig.address_frame(0x0800_0000);
    assert_eq!(rig.resets.edges.load(Ordering::Relaxed), 0);
    assert_eq!(rig.reply(), ACK);
    assert_eq!(
        Device::next_event_tick(&rig.boot),
        Some(rig.tick() + GO_DELAY)
    );
    rig.run(GO_DELAY);
    assert_eq!(
        rig.resets.edges.load(Ordering::Relaxed),
        1,
        "the core's reset"
    );
    assert!(!rig.boot.active(), "the bus is the application's now");
    assert_eq!(rig.send(&[0x00, 0xff]), Ack::Nack);

    // A debugger sees the ROM's own table; the core's reset sequence sees
    // the application's, once.
    let rd = |a: u64, attrs| rig.space.read(a, Width::U32, attrs).unwrap();
    assert_eq!(rd(ROM_BASE, MemAttrs::DEBUG), u64::from(STACK));
    assert_eq!(rd(ROM_BASE, MemAttrs::DEFAULT), 0x2000_1800);
    assert_eq!(rd(ROM_BASE + 4, MemAttrs::DEFAULT), 0x0800_00c1);
    assert_eq!(
        rd(ROM_BASE + 4, MemAttrs::DEFAULT),
        (ROM_BASE + PARK_OFFSET) | 1
    );
}

#[test]
fn go_to_an_address_outside_flash_and_sram_is_nacked() {
    let rig = Rig::blank();
    rig.command(0x21);
    assert_eq!(rig.reply(), ACK);
    rig.address_frame(0x1fff_0000);
    assert_eq!(rig.reply(), NACK);
    rig.run(10);
    assert_eq!(rig.resets.edges.load(Ordering::Relaxed), 0);
    assert!(rig.boot.active());
}

#[test]
fn a_debug_peek_consumes_nothing() {
    let rig = Rig::blank();
    rig.command(0x01);
    assert!(rig.bus.start(Rig::addr(), Direction::Read).is_ack());
    assert_eq!(rig.bus.peek(), ACK);
    assert_eq!(rig.bus.peek(), ACK);
    assert_eq!(rig.bus.read(Ack::Ack), ACK);
    // The ACK frame is over; the version is the next transaction's.
    assert_eq!(rig.bus.peek(), 0xff);
    rig.bus.stop();
    assert!(rig.bus.start(Rig::addr(), Direction::Read).is_ack());
    assert_eq!(rig.bus.peek(), 0x11);
    assert_eq!(rig.bus.peek(), 0x11);
    assert_eq!(rig.bus.read(Ack::Nack), 0x11);
    rig.bus.stop();
    assert_eq!(rig.reply(), ACK);
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn snapshot(dev: &Sysboot) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("sysboot", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("sysboot", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(dev, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Sysboot, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("sysboot", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

/// The chunk body of a snapshot.
fn body(bytes: &[u8]) -> Vec<u8> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("sysboot", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let mut r = chunk.reader();
    r.take(r.remaining()).unwrap().to_vec()
}

/// A snapshot whose one chunk is `body` at `version`.
fn wrap(version: u32, body: &[u8]) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("sysboot", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("sysboot", CLASS_NAME, version).unwrap();
        chunk.write_all(body).unwrap();
    }
    w.to_vec().unwrap()
}

/// Load an old snapshot through the registered migrations.
fn migrate_into(dev: &Sysboot, old: &[u8]) {
    let mut migrations = Migrations::new();
    super::migrations(&mut migrations).unwrap();
    let reader = StateReader::new(old).unwrap();
    let chunk = reader
        .load("sysboot", CLASS_NAME, STATE_VERSION, &migrations)
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

/// What a v2 device would have saved: the v3 body without the frame ends
/// and the read window.
fn v2_body(dev: &Sysboot) -> Vec<u8> {
    let frames = dev.shared.state.lock().tx_ends.len();
    let v3 = body(&snapshot(dev));
    v3[..v3.len() - (4 + 4 * frames + 1 + 4)].to_vec()
}

#[test]
fn a_version_1_snapshot_migrates_with_nothing_presented() {
    let rig = Rig::blank();
    rig.command(0x02);
    // v1 is v2 without its last byte, `presented`.
    let v2 = v2_body(&rig.boot);
    let back = Rig::blank();
    migrate_into(&back.boot, &wrap(1, &v2[..v2.len() - 1]));
    assert!(!back.boot.shared.state.lock().presented);
    // What was queued is one frame, as a v2 device read it.
    assert_eq!(back.receive(5), [ACK, 0x01, 0x04, 0x43, ACK]);
}

#[test]
fn a_version_2_snapshot_mid_read_carries_on_as_it_was_reading() {
    let rig = Rig::blank();
    rig.command(0x01);
    assert!(rig.bus.start(Rig::addr(), Direction::Read).is_ack());
    let v2 = v2_body(&rig.boot);
    let back = Rig::blank();
    migrate_into(&back.boot, &wrap(2, &v2));
    back.bus
        .restore_transaction(rig.bus.transaction().expect("a transaction is open"));
    let got: Vec<u8> = (0..3)
        .map(|i| back.bus.read(if i == 2 { Ack::Nack } else { Ack::Ack }))
        .collect();
    back.bus.stop();
    assert_eq!(got, [ACK, 0x11, ACK]);
    assert_eq!(back.reply(), 0xff);
}

#[test]
fn a_snapshot_mid_frame_round_trips_its_read_window() {
    let saved = Rig::blank();
    saved.command(0x00);
    assert_eq!(saved.reply(), ACK);
    assert!(saved.bus.start(Rig::addr(), Direction::Read).is_ack());
    for _ in 0..5 {
        saved.bus.read(Ack::Ack);
    }
    let bytes = snapshot(&saved.boot);
    let restored = Rig::blank();
    restore(&restored.boot, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.boot)),
        hash(&bytes),
        "the state hash"
    );
    restored
        .bus
        .restore_transaction(saved.bus.transaction().expect("a transaction is open"));
    // Fourteen bytes of the data frame are left, then nothing of the ACK.
    let rest: Vec<u8> = (0..15).map(|_| restored.bus.read(Ack::Ack)).collect();
    restored.bus.stop();
    assert_eq!(&rest[..14], &COMMANDS[3..]);
    assert_eq!(rest[14], 0xff);
    assert_eq!(restored.reply(), ACK);
}

#[test]
fn a_snapshot_mid_command_round_trips_to_the_same_state_hash() {
    // Half a Write Memory frame in, then the rest after a restore.
    let saved = Rig::blank();
    saved.command(0x32);
    assert_eq!(saved.reply(), ACK);
    saved.address_frame(0x0800_0000);
    assert_eq!(saved.reply(), ACK);
    assert!(saved.bus.start(Rig::addr(), Direction::Write).is_ack());
    for b in [0x07, 1, 2, 3] {
        saved.bus.write(b);
    }
    let bytes = snapshot(&saved.boot);

    let restored = Rig::blank();
    restore(&restored.boot, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.boot)),
        hash(&bytes),
        "the state hash"
    );
    // The host carries on in the same transaction on the restored side;
    // the bus's own half of it is the master's to save.
    restored
        .bus
        .restore_transaction(saved.bus.transaction().expect("a transaction is open"));
    let check = [0x07u8, 1, 2, 3, 4, 5, 6, 7, 8]
        .iter()
        .fold(0, |a, b| a ^ b);
    for b in [4, 5, 6, 7, 8, check] {
        assert!(restored.bus.write(b).is_ack());
    }
    restored.bus.stop();
    assert_eq!(restored.reply(), BUSY);
    assert_eq!(restored.poll().0, ACK);
    assert_eq!(&restored.flash.contents()[..8], &[1, 2, 3, 4, 5, 6, 7, 8]);
}

#[test]
fn a_snapshot_while_busy_and_with_a_go_due_round_trips() {
    let saved = Rig::blank();
    saved.mass_erase(0x45);
    saved.run(1000);
    let busy = snapshot(&saved.boot);
    let restored = Rig::blank();
    restore(&restored.boot, &busy);
    assert_eq!(hash(&snapshot(&restored.boot)), hash(&busy));
    assert_eq!(restored.reply(), BUSY);
    restored.run(DEFAULT_MASS_ERASE_US);
    assert_eq!(restored.reply(), ACK);

    let going = Rig::blank();
    going.write_memory(0x31, 0x2000_0000, &vectors(0x2000_1800, 0x2000_0009));
    assert_eq!(going.reply(), ACK);
    going.command(0x21);
    assert_eq!(going.reply(), ACK);
    going.address_frame(0x2000_0000);
    assert_eq!(going.reply(), ACK);
    let due = snapshot(&going.boot);
    let back = Rig::blank();
    restore(&back.boot, &due);
    assert_eq!(hash(&snapshot(&back.boot)), hash(&due));
    assert_eq!(
        Device::next_event_tick(&back.boot),
        Device::next_event_tick(&going.boot)
    );
    back.run(GO_DELAY);
    assert_eq!(back.resets.edges.load(Ordering::Relaxed), 1);
    assert_eq!(
        back.space
            .read(ROM_BASE + 4, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0x2000_0009
    );
}
