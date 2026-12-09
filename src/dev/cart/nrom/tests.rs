use super::*;
use crate::core::props::Media;
use crate::core::space::MemAttrs;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::value::Width;
use crate::dev::cart::ines::Mirroring;
use alloc::string::ToString;
use alloc::vec;

/// An iNES 1.0 image with `prg_units` × 16 KiB of PRG and `chr_units` × 8
/// KiB of CHR, each byte set to its own low address so a mirror is visible.
fn image(prg_units: u8, chr_units: u8, flags6: u8) -> Vec<u8> {
    let mut v = vec![0u8; 16];
    v[..4].copy_from_slice(b"NES\x1a");
    v[4] = prg_units;
    v[5] = chr_units;
    v[6] = flags6;
    let prg_len = usize::from(prg_units) * 16384;
    for i in 0..prg_len {
        // A byte that identifies its own offset, wrapping every 256.
        v.push((i >> 8) as u8 ^ (i as u8));
    }
    let chr_len = usize::from(chr_units) * 8192;
    for i in 0..chr_len {
        v.push(!((i >> 8) as u8 ^ (i as u8)));
    }
    v
}

fn board(prg_units: u8, chr_units: u8, flags6: u8) -> Nrom {
    let cart = Cartridge::from_ines(&image(prg_units, chr_units, flags6)).expect("valid image");
    Nrom::new(cart).expect("an NROM board")
}

struct Bus {
    cpu: AddressSpace,
    ppu: AddressSpace,
}

fn bus() -> Bus {
    Bus {
        cpu: AddressSpace::new("cpu", 16),
        ppu: AddressSpace::new("ppu", 14),
    }
}

fn rd(space: &AddressSpace, addr: u64) -> u8 {
    space
        .read(addr, Width::U8, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#06x}: {e}")) as u8
}

fn wr(space: &AddressSpace, addr: u64, value: u8) {
    space
        .write(addr, Width::U8, u64::from(value), MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#06x}: {e}"));
}

#[test]
fn sixteen_kib_of_prg_answers_in_both_banks() {
    let nrom = board(1, 1, 0);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");

    for offset in [0u64, 1, 0x1234, 0x3ffc, 0x3fff] {
        let low = rd(&b.cpu, PRG_BASE + offset);
        let high = rd(&b.cpu, PRG_BASE + 0x4000 + offset);
        assert_eq!(low, high, "offset {offset:#06x} must mirror");
        let want = ((offset >> 8) as u8) ^ (offset as u8);
        assert_eq!(low, want, "offset {offset:#06x}");
    }

    // The reset vector is the one that actually matters: a 6502 fetches it
    // from $FFFC, which on NROM-128 is the last two bytes of a 16 KiB ROM.
    assert_eq!(rd(&b.cpu, 0xfffc), rd(&b.cpu, 0xbffc));

    // One flat entry, not two copies of the data.
    let view = b.cpu.view();
    let idx = view.locate(PRG_BASE).expect("mapped");
    let entry = view.flat_view().entry(idx).expect("entry");
    assert_eq!(entry.start(), PRG_BASE);
    assert_eq!(entry.len(), PRG_WINDOW);
}

#[test]
fn thirty_two_kib_of_prg_is_contiguous() {
    let nrom = board(2, 1, 0);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");

    for offset in [0u64, 0x3fff, 0x4000, 0x7fff] {
        let want = ((offset >> 8) as u8) ^ (offset as u8);
        assert_eq!(rd(&b.cpu, PRG_BASE + offset), want, "offset {offset:#06x}");
    }
    // $8000 and $C000 are now different bytes, unlike the 16 KiB case.
    assert_ne!(rd(&b.cpu, 0x8001), rd(&b.cpu, 0xc001));
}

#[test]
fn prg_rom_ignores_writes() {
    let nrom = board(2, 1, 0);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    let before = rd(&b.cpu, 0x8000);
    wr(&b.cpu, 0x8000, before.wrapping_add(1));
    assert_eq!(rd(&b.cpu, 0x8000), before, "a mask ROM swallows writes");
}

#[test]
fn chr_rom_is_readable_and_chr_ram_is_writable() {
    let nrom = board(1, 1, 0);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    for offset in [0u64, 0x1000, 0x1fff] {
        let want = !(((offset >> 8) as u8) ^ (offset as u8));
        assert_eq!(rd(&b.ppu, CHR_BASE + offset), want, "chr {offset:#06x}");
    }
    wr(&b.ppu, 0x0100, 0x99);
    assert_ne!(rd(&b.ppu, 0x0100), 0x99, "CHR ROM is not writable");

    // A CHR-RAM cartridge (CHR size 0) is.
    let nrom = board(1, 0, 0);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    assert!(nrom.cartridge().chr().is_ram());
    wr(&b.ppu, 0x0100, 0x99);
    assert_eq!(rd(&b.ppu, 0x0100), 0x99);
}

#[test]
fn work_ram_is_mapped_and_mirrored() {
    let nrom = board(1, 1, 0);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    wr(&b.cpu, 0x6000, 0x42);
    assert_eq!(rd(&b.cpu, 0x6000), 0x42);
    // 8 KiB of RAM in an 8 KiB window: no mirroring, but the far end works.
    wr(&b.cpu, 0x7fff, 0x24);
    assert_eq!(rd(&b.cpu, 0x7fff), 0x24);
    assert_eq!(rd(&b.cpu, 0x6000), 0x42);
}

#[test]
fn a_board_with_no_work_ram_maps_none() {
    // NES 2.0 can say "no PRG RAM", which iNES 1.0 cannot.
    let mut h = [0u8; 16];
    h[..4].copy_from_slice(b"NES\x1a");
    h[4] = 1;
    h[7] = 0x08;
    h[11] = 0x07; // 8 KiB CHR RAM, no PRG RAM
    let mut img = h.to_vec();
    img.extend(core::iter::repeat_n(0u8, 16384));
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert!(cart.work_ram().is_none());
    let nrom = Nrom::new(cart).expect("board");
    let b = bus();
    let m = nrom.install(&b.cpu, &b.ppu).expect("installs");
    assert_eq!(m.cpu.len(), 1, "only the PRG window");
    assert!(b.cpu.locate(0x6000).is_none(), "$6000 is open bus");
}

// -- nametable mirroring ----------------------------------------------

/// Write a marker into each of the four nametable slots in turn and record
/// what all four slots read back as, which is the mirroring made visible.
fn nametable_pattern(nrom: &Nrom) -> [[u8; 4]; 4] {
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    let mut out = [[0u8; 4]; 4];
    for (written, row) in out.iter_mut().enumerate() {
        // Clear, then mark one slot, so each row is independent.
        for slot in 0..4u64 {
            wr(&b.ppu, NAMETABLE_BASE + slot * NAMETABLE_SIZE, 0);
        }
        wr(
            &b.ppu,
            NAMETABLE_BASE + written as u64 * NAMETABLE_SIZE,
            0x80 | written as u8,
        );
        for (slot, cell) in row.iter_mut().enumerate() {
            *cell = rd(&b.ppu, NAMETABLE_BASE + slot as u64 * NAMETABLE_SIZE);
        }
    }
    out
}

#[test]
fn horizontal_mirroring_pairs_the_first_two_nametables() {
    // flags6 bit 0 clear: CIRAM A10 = PPU A11, so $2000/$2400 are one screen.
    let pattern = nametable_pattern(&board(1, 1, 0x00));
    assert_eq!(pattern[0], [0x80, 0x80, 0, 0]);
    assert_eq!(pattern[2], [0, 0, 0x82, 0x82]);
}

#[test]
fn vertical_mirroring_pairs_alternate_nametables() {
    // flags6 bit 0 set: CIRAM A10 = PPU A10, so $2000/$2800 are one screen.
    let pattern = nametable_pattern(&board(1, 1, 0x01));
    assert_eq!(pattern[0], [0x80, 0, 0x80, 0]);
    assert_eq!(pattern[1], [0, 0x81, 0, 0x81]);
}

#[test]
fn four_screen_mirroring_keeps_all_four_distinct() {
    let nrom = board(1, 1, 0x08);
    assert_eq!(nrom.cartridge().mirroring(), Mirroring::FourScreen);
    assert!(nrom.cartridge_vram().is_some());
    let pattern = nametable_pattern(&nrom);
    for (i, row) in pattern.iter().enumerate() {
        let mut want = [0u8; 4];
        want[i] = 0x80 | i as u8;
        assert_eq!(*row, want, "slot {i}");
    }
}

/// The published `nametables` region is the wiring, not a bare 4 KiB.
///
/// This is the region a `.machine` file names, and the whole reason it
/// exists: mapping it puts *this cartridge's* arrangement on the PPU bus,
/// where `mirror(ciram)` in the machine file put whichever one its author
/// happened to write down.
#[test]
fn the_published_nametable_region_carries_the_cartridge_wiring() {
    for (flags6, want_slot1_of_slot0) in [(0x00u8, true), (0x01, false)] {
        let nrom = board(1, 1, flags6);
        let region = nrom
            .region("nametables")
            .expect("the board publishes its nametables");
        assert_eq!(region.len(), NAMETABLE_WINDOW);

        // Map it exactly as a machine file does — once at $2000 and again,
        // clipped, at $3000 — and check the arrangement through the space.
        let b = bus();
        {
            let mut topo = b.ppu.topology();
            topo.map(Arc::clone(&region), NAMETABLE_BASE).expect("maps");
            topo.map(
                Arc::new(
                    Region::alias("mirror", region, 0, NAMETABLE_MIRROR_WINDOW).expect("clips"),
                ),
                NAMETABLE_MIRROR_BASE,
            )
            .expect("maps");
        }
        wr(&b.ppu, 0x2000, 0x5a);
        assert_eq!(
            rd(&b.ppu, 0x2400) == 0x5a,
            want_slot1_of_slot0,
            "{flags6:#04x}"
        );
        assert_eq!(
            rd(&b.ppu, 0x2800) == 0x5a,
            !want_slot1_of_slot0,
            "{flags6:#04x}"
        );
        // And the $3000 alias is the same storage.
        assert_eq!(rd(&b.ppu, 0x3000), 0x5a);
    }
}

#[test]
fn the_two_ciram_banks_are_distinct_storage() {
    // No iNES header can name the single-screen arrangements — no mapper-0
    // board wires them — so the wiring is asserted at the `banks()` level
    // for the mappers that will select them at run time, and the two CIRAM
    // banks themselves are checked to be real, separate kilobytes.
    assert_eq!(Mirroring::SingleScreenLower.banks(), [0; 4]);
    assert_eq!(Mirroring::SingleScreenUpper.banks(), [1; 4]);

    let nrom = board(1, 1, 0x00);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    // Horizontal, so slot 0 is CIRAM bank 0 and slot 2 is bank 1: the two
    // banks are genuinely distinct storage.
    wr(&b.ppu, 0x2000, 0x11);
    wr(&b.ppu, 0x2800, 0x22);
    assert_eq!(nrom.ciram().read_u8(0).expect("in range"), 0x11);
    assert_eq!(nrom.ciram().read_u8(0x400).expect("in range"), 0x22);
}

#[test]
fn the_nametables_appear_again_at_3000() {
    let nrom = board(1, 1, 0x01);
    let b = bus();
    nrom.install(&b.cpu, &b.ppu).expect("installs");
    wr(&b.ppu, 0x2000, 0x5a);
    assert_eq!(rd(&b.ppu, 0x3000), 0x5a);
    wr(&b.ppu, 0x3eff, 0xa5);
    assert_eq!(rd(&b.ppu, 0x2eff), 0xa5);
    // Palette RAM is the PPU's, not the cartridge's, so $3F00 stays unmapped.
    assert!(b.ppu.locate(0x3f00).is_none());
}

#[test]
fn uninstall_puts_the_spaces_back() {
    let nrom = board(1, 1, 0);
    let b = bus();
    let m = nrom.install(&b.cpu, &b.ppu).expect("installs");
    assert!(b.cpu.locate(0x8000).is_some());
    nrom.uninstall(&b.cpu, &b.ppu, &m).expect("unmaps");
    assert!(b.cpu.locate(0x8000).is_none());
    assert!(b.ppu.locate(0x0000).is_none());
    assert!(b.ppu.locate(0x2000).is_none());
}

// -- rejection ---------------------------------------------------------

#[test]
fn a_non_nrom_cartridge_is_rejected() {
    let mut img = image(1, 1, 0);
    img[6] |= 0x10; // mapper 1
    let cart = Cartridge::from_ines(&img).expect("valid image");
    let err = Nrom::new(cart).expect_err("not NROM");
    assert!(alloc::format!("{err}").contains("mapper 1"), "{err}");
}

#[test]
fn more_prg_than_the_window_can_address_is_rejected() {
    let cart = Cartridge::from_ines(&image(4, 1, 0)).expect("valid image");
    let err = Nrom::new(cart).expect_err("64 KiB does not fit");
    assert!(alloc::format!("{err}").contains("PRG ROM"), "{err}");
}

#[test]
fn a_non_power_of_two_rom_is_rejected() {
    // NES 2.0 exponent sizes can name 3 KiB, which no address decoding
    // produces.
    let mut h = [0u8; 16];
    h[..4].copy_from_slice(b"NES\x1a");
    h[7] = 0x08;
    h[4] = (10 << 2) | 1; // 2^10 * 3 = 3 KiB
    h[9] = 0x0f;
    h[11] = 0x07;
    let mut img = h.to_vec();
    img.extend(core::iter::repeat_n(0u8, 3072));
    let cart = Cartridge::from_ines(&img).expect("valid image");
    let err = Nrom::new(cart).expect_err("3 KiB is not a power of two");
    assert!(alloc::format!("{err}").contains("address lines"), "{err}");
}

#[test]
fn a_space_that_is_not_a_nes_bus_is_rejected() {
    let nrom = board(1, 1, 0);
    let cpu = AddressSpace::new("cpu", 15);
    let ppu = AddressSpace::new("ppu", 14);
    assert!(nrom.install(&cpu, &ppu).is_err());

    let cpu = AddressSpace::new("cpu", 16);
    let ppu = AddressSpace::new("ppu", 13);
    assert!(nrom.install(&cpu, &ppu).is_err());
}

#[test]
fn construction_needs_a_bound_rom() {
    // No `rom` at all: the message has to say how to supply one, because
    // "missing required property" alone does not tell you that a media
    // slot is a thing.
    let err = (NROM_CLASS.construct)(&Props::new())
        .expect_err("needs an image")
        .to_string();
    assert!(err.contains("rom") && err.contains("media"), "{err}");

    // A bare string is a slot name nothing was bound to. Realize
    // substitutes bound slots before construction, so one that survives is
    // an unbound one and the message must say so rather than complain
    // about a type.
    let err = (NROM_CLASS.construct)(&Props::new().with("rom", "cart"))
        .expect_err("nothing bound")
        .to_string();
    assert!(err.contains("cart"), "{err}");
}

#[test]
fn a_bound_image_constructs_the_board() {
    let bytes: Arc<[u8]> = image(2, 1, 0).into();
    let props = Props::new().with("rom", Media::new("cart", bytes));
    let device = (NROM_CLASS.construct)(&props).expect("a real image");
    assert_eq!(device.class().name, CLASS_NAME);
    // And the regions a `map` statement names are there.
    assert_eq!(device.region("prg").expect("prg").len(), PRG_WINDOW);
    assert_eq!(device.region("chr").expect("chr").len(), CHR_WINDOW);
    assert!(device.region("").is_none(), "no single aperture");
    assert!(device.region("nonesuch").is_none());
}

#[test]
fn a_truncated_image_is_refused_by_name() {
    let bytes: Arc<[u8]> = alloc::vec![0u8; 8].into();
    let props = Props::new().with("rom", Media::new("cart", bytes));
    assert!((NROM_CLASS.construct)(&props).is_err(), "eight bytes");
}

#[test]
fn the_class_registers_once() {
    let mut reg = crate::core::Registry::new();
    register(&mut reg).expect("first registration");
    assert!(reg.get(CLASS_NAME).is_some());
    assert!(register(&mut reg).is_err(), "twice is a feature collision");
}

// -- reset and snapshot ------------------------------------------------

#[test]
fn a_cold_reset_clears_volatile_ram_but_not_a_battery() {
    let nrom = board(1, 0, 0x02); // CHR RAM, battery
    let chr = nrom.cartridge().chr().as_ram().expect("chr ram").clone();
    let work = nrom.cartridge().work_ram().expect("work ram").clone();
    chr.write_u8(0, 0xaa).expect("in range");
    work.write_u8(0, 0xbb).expect("in range");

    nrom.reset(ResetKind::Warm);
    assert_eq!(
        chr.read_u8(0).expect("in range"),
        0xaa,
        "a reset line is not power"
    );

    nrom.reset(ResetKind::Cold);
    assert_eq!(chr.read_u8(0).expect("in range"), 0x00);
    assert_eq!(
        work.read_u8(0).expect("in range"),
        0xbb,
        "battery-backed RAM survives a power cycle"
    );

    // Without a battery it does not.
    let nrom = board(1, 0, 0x00);
    let work = nrom.cartridge().work_ram().expect("work ram").clone();
    work.write_u8(0, 0xbb).expect("in range");
    nrom.reset(ResetKind::Cold);
    assert_eq!(work.read_u8(0).expect("in range"), 0x00);
}

#[test]
fn battery_work_ram_is_published_for_a_front_end() {
    let nrom = board(1, 0, 0x02);
    let export = Device::export(&nrom, ExportId::BATTERY_RAM).expect("a battery save");
    let ram = BatteryRam::from_export(&export).expect("carries a BatteryRam");
    let work = nrom.cartridge().work_ram().expect("work ram").clone();
    assert_eq!(ram.len(), work.len());
    work.write_u8(0x10, 0x5a).expect("in range");
    assert_eq!(ram.read().expect("readable")[0x10], 0x5a);
    let mut save = vec![0u8; work.len() as usize];
    save[0x1fff] = 0xa5;
    ram.write(&save).expect("same size");
    assert_eq!(work.read_u8(0x1fff).expect("in range"), 0xa5);

    // Work RAM a power cycle clears is not a save.
    assert!(Device::export(&board(1, 0, 0x00), ExportId::BATTERY_RAM).is_none());
}

fn snapshot(nrom: &Nrom) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("cart", CLASS_NAME).expect("unique path");
    let mut writer = StateWriter::new(shape);
    {
        let mut chunk = writer
            .chunk("cart", CLASS_NAME, STATE_VERSION)
            .expect("one chunk");
        nrom.save(&mut chunk).expect("saves");
    }
    writer.to_vec().expect("encodes")
}

fn restore(nrom: &Nrom, bytes: &[u8]) {
    let reader = StateReader::new(bytes).expect("decodes");
    let chunk = reader
        .load("cart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("finds the chunk");
    let mut r = chunk.reader();
    nrom.load(&mut r).expect("loads");
}

#[test]
fn state_round_trips_to_an_identical_hash() {
    // Four-screen so that all three mutable stores are present.
    let nrom = board(1, 0, 0x08 | 0x01);
    let chr = nrom.cartridge().chr().as_ram().expect("chr ram").clone();
    let work = nrom.cartridge().work_ram().expect("work ram").clone();
    let vram = nrom.cartridge_vram().expect("four-screen vram").clone();
    for (i, store) in [&chr, &work, &vram].into_iter().enumerate() {
        for off in 0..64u64 {
            store
                .write_u8(off, (off as u8).wrapping_mul(7).wrapping_add(i as u8))
                .expect("in range");
        }
    }
    let saved = snapshot(&nrom);

    // A second, identical board with different contents.
    let other = board(1, 0, 0x08 | 0x01);
    other
        .cartridge()
        .chr()
        .as_ram()
        .expect("chr ram")
        .write_u8(0, 0xff)
        .expect("in range");
    assert_ne!(snapshot(&other), saved, "the boards start out different");

    restore(&other, &saved);
    assert_eq!(snapshot(&other), saved, "state hash must match after load");

    // ...and the bytes really are the same, not just the encoding.
    let mut a = [0u8; 64];
    let mut b = [0u8; 64];
    chr.read_at(0, &mut a).expect("in range");
    other
        .cartridge()
        .chr()
        .as_ram()
        .expect("chr ram")
        .read_at(0, &mut b)
        .expect("in range");
    assert_eq!(a, b);
}

#[test]
fn a_snapshot_does_not_carry_rom() {
    // 32 KiB of PRG and 8 KiB of CHR, all of it constant: the chunk must be
    // the work RAM and nothing else.
    let nrom = board(2, 1, 0);
    let mut shape = MachineShape::new();
    shape.add_device("cart", CLASS_NAME).expect("unique path");
    let mut writer = StateWriter::new(shape);
    let mut chunk = writer
        .chunk("cart", CLASS_NAME, STATE_VERSION)
        .expect("one chunk");
    nrom.save(&mut chunk).expect("saves");
    // 8 KiB of work RAM and 2 KiB of CIRAM, each with a length prefix,
    // plus four presence bytes. No ROM.
    assert_eq!(chunk.len(), 8192 + 8 + 2048 + 8 + 4);
}

#[test]
fn a_snapshot_from_a_differently_shaped_board_is_refused() {
    let with_vram = board(1, 0, 0x08);
    let saved = snapshot(&with_vram);
    let without = board(1, 0, 0x00);
    let reader = StateReader::new(&saved).expect("decodes");
    let chunk = reader
        .load("cart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("finds the chunk");
    let mut r = chunk.reader();
    let err = without.load(&mut r).expect_err("shapes disagree");
    assert!(alloc::format!("{err}").contains("VRAM"), "{err}");
}

#[test]
fn a_truncated_chunk_is_an_error_not_a_panic() {
    let nrom = board(1, 0, 0);
    let mut shape = MachineShape::new();
    shape.add_device("cart", CLASS_NAME).expect("unique path");
    let mut writer = StateWriter::new(shape);
    {
        let mut chunk = writer
            .chunk("cart", CLASS_NAME, STATE_VERSION)
            .expect("one chunk");
        nrom.save(&mut chunk).expect("saves");
    }
    let bytes = writer.to_vec().expect("encodes");
    // Every prefix of the encoded snapshot: either it decodes or it errors.
    for n in 0..bytes.len().min(256) {
        let _ = StateReader::new(&bytes[..n]);
    }
    // And a chunk cut short mid-payload.
    let reader = StateReader::new(&bytes).expect("decodes");
    let (_, _, data) = reader.load_raw("cart").expect("raw chunk");
    for n in 0..data.len().min(64) {
        let mut r = ChunkReader::new(&data[..n]);
        let _ = nrom.load(&mut r);
    }
}

#[test]
fn the_device_trait_is_wired_up() {
    let nrom = board(1, 1, 0);
    assert_eq!(nrom.class().name, CLASS_NAME);
    assert_eq!(nrom.class().version, STATE_VERSION);
    let mut deferred = crate::core::device::Deferred::new();
    let ctx_hosts = crate::core::HostObjects::new();
    let mut ctx = RealizeCtx::new(
        "cart",
        crate::core::space::RequesterId(1),
        &mut deferred,
        &ctx_hosts,
    );
    nrom.realize(&mut ctx).expect("realizes");
    nrom.unrealize(&mut ctx).expect("unrealizes");
}

#[test]
fn a_board_is_send_and_sync() {
    // Devices are `Send + Sync` from the first commit (`ROADMAP.md` §0), so
    // assert it here rather than discovering it when threading lands.
    fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<Nrom>();
    assert_send_sync::<Cartridge>();
}
