use super::*;
use crate::core::space::RamStore;
use crate::core::value::Width;
use crate::dev::esp32::dmadesc::{OWNER, SUC_EOF};
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

const RAM: u32 = 0x3fc8_8000;

fn board() -> (Gdma, Arc<AddressSpace>) {
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    space
        .topology()
        .map(Region::ram("ram", ram), u64::from(RAM))
        .unwrap();
    let g = Gdma::with_link(Arc::new(GdmaLink::new()));
    g.attach_space(&space);
    g.plug();
    (g, space)
}

fn put(s: &AddressSpace, addr: u32, v: u32) {
    s.write(u64::from(addr), Width::U32, u64::from(v), MemAttrs::DEFAULT)
        .unwrap();
}

fn get(s: &AddressSpace, addr: u32) -> u32 {
    s.read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
        .unwrap() as u32
}

/// A descriptor at `at`: `dw0`, a buffer, the next.
fn dscr(s: &AddressSpace, at: u32, dw0: u32, buf: u32, next: u32) {
    put(s, at, dw0);
    put(s, at + 4, buf);
    put(s, at + 8, next);
}

#[test]
fn a_peripheral_push_walks_the_list_writes_back_and_interrupts() {
    let (g, s) = board();
    let irq = Probe::new();
    g.connect("in-irq2", probe_wire(&irq)).unwrap();
    g.announce("");
    dscr(&s, RAM, OWNER | 8, RAM + 0x100, RAM + 0x10);
    dscr(&s, RAM + 0x10, OWNER | 8, RAM + 0x108, 0);
    let link = Arc::clone(g.link());
    assert_eq!(
        link.push(Peripheral::LCD_CAM, &[1, 2, 3], false),
        0,
        "unrouted"
    );
    g.poke(reg(2, IN_PERI_SEL), u32::from(Peripheral::LCD_CAM.0));
    g.poke(reg(2, IN_CONF1), CHECK_OWNER);
    g.poke(reg(2, IN_INT_ENA), IN_SUC_EOF | IN_DSCR_EMPTY);
    assert_eq!(link.rx_channel(Peripheral::LCD_CAM), Some(2));
    assert!(!link.rx_armed(Peripheral::LCD_CAM));
    assert_ne!(g.peek(reg(2, IN_LINK)) & INLINK_PARK, 0);
    g.poke(reg(2, IN_LINK), INLINK_START | (RAM & LINK_ADDR));
    assert!(link.rx_armed(Peripheral::LCD_CAM));
    assert_eq!(g.peek(reg(2, IN_LINK)) & INLINK_START, 0, "self-clearing");

    let data: Vec<u8> = (1..=12).collect();
    assert_eq!(link.push(Peripheral::LCD_CAM, &data, true), 12);
    assert_eq!(get(&s, RAM), (8 << 12) | 8, "full, owner cleared");
    assert_eq!(get(&s, RAM + 0x10), SUC_EOF | (4 << 12) | 8);
    assert_eq!(get(&s, RAM + 0x100), 0x0403_0201);
    assert_eq!(get(&s, RAM + 0x108), 0x0c0b_0a09);
    assert_eq!(g.peek(reg(2, IN_INT_RAW)), IN_DONE | IN_SUC_EOF);
    assert_eq!(g.peek(reg(2, IN_INT_ST)), IN_SUC_EOF);
    assert_eq!(g.peek(reg(2, IN_SUC_EOF_DES_ADDR)), RAM + 0x10);
    assert!(irq.high());
    g.poke(reg(2, IN_INT_CLR), IN_SUC_EOF);
    assert!(!irq.high());

    assert_eq!(link.push(Peripheral::LCD_CAM, &[9], false), 0);
    assert_eq!(g.peek(reg(2, IN_INT_RAW)) & IN_DSCR_EMPTY, IN_DSCR_EMPTY);
    assert!(irq.high());
    assert!(!link.rx_armed(Peripheral::LCD_CAM));
}

#[test]
fn a_bad_buffer_or_owner_is_a_descriptor_error() {
    let (g, s) = board();
    g.poke(reg(0, IN_PERI_SEL), u32::from(Peripheral::SPI2.0));
    dscr(&s, RAM, OWNER | 8, 0x4000_0000, 0);
    g.poke(reg(0, IN_LINK), INLINK_START | (RAM & LINK_ADDR));
    assert_eq!(g.link().push(Peripheral::SPI2, &[1], false), 0);
    assert_eq!(g.peek(reg(0, IN_INT_RAW)), IN_DSCR_ERR, "outside §3.4.6");

    g.poke(reg(0, OUT_PERI_SEL), u32::from(Peripheral::SPI2.0));
    g.poke(reg(0, OUT_CONF1), CHECK_OWNER);
    dscr(&s, RAM + 0x20, (4 << 12) | 4, RAM + 0x100, 0);
    g.poke(reg(0, OUT_LINK), OUTLINK_START | ((RAM + 0x20) & LINK_ADDR));
    let chunk = g.link().pull(Peripheral::SPI2, 16);
    assert!(chunk.data.is_empty() && !chunk.eof);
    assert_eq!(g.peek(reg(0, OUT_INT_RAW)), OUT_DSCR_ERR, "CPU-owned");
}

#[test]
fn a_pull_stops_at_eof_and_writes_back_when_asked() {
    let (g, s) = board();
    g.poke(reg(1, OUT_PERI_SEL), u32::from(Peripheral::SPI3.0));
    g.poke(reg(1, OUT_CONF0), OUT_AUTO_WRBACK);
    put(&s, RAM + 0x100, 0x4433_2211);
    put(&s, RAM + 0x104, 0x8877_6655);
    dscr(
        &s,
        RAM,
        OWNER | SUC_EOF | (5 << 12) | 8,
        RAM + 0x100,
        RAM + 0x10,
    );
    dscr(&s, RAM + 0x10, OWNER | (2 << 12) | 4, RAM + 0x104, 0);
    g.poke(reg(1, OUT_LINK), OUTLINK_START | (RAM & LINK_ADDR));
    let link = g.link();
    assert!(link.tx_armed(Peripheral::SPI3));
    let c = link.pull(Peripheral::SPI3, 64);
    assert_eq!(c.data, alloc::vec![0x11, 0x22, 0x33, 0x44, 0x55]);
    assert!(c.eof);
    assert_eq!(get(&s, RAM) & OWNER, 0, "written back");
    assert_eq!(g.peek(reg(1, OUT_EOF_DES_ADDR)), RAM);
    assert_eq!(g.peek(reg(1, OUT_EOF_BFR_DES_ADDR)), RAM + 0x100);
    assert_eq!(
        g.peek(reg(1, OUT_INT_RAW)),
        OUT_DONE | OUT_EOF | OUT_TOTAL_EOF
    );
    let c = link.pull(Peripheral::SPI3, 64);
    assert_eq!((c.data, c.eof), (alloc::vec![0x55, 0x66], false));
    assert!(!link.tx_armed(Peripheral::SPI3), "the list ended");
}

#[test]
fn memory_to_memory_carries_the_transmit_eof() {
    let (g, s) = board();
    for i in 0..4 {
        put(&s, RAM + 0x200 + 4 * i, 0x0101_0101 * (i + 1));
    }
    dscr(&s, RAM, OWNER | SUC_EOF | (16 << 12) | 16, RAM + 0x200, 0);
    dscr(&s, RAM + 0x20, OWNER | 32, RAM + 0x300, 0);
    g.poke(reg(3, IN_CONF0), MEM_TRANS_EN);
    g.poke(reg(3, IN_LINK), INLINK_START | ((RAM + 0x20) & LINK_ADDR));
    g.poke(reg(3, OUT_LINK), OUTLINK_START | (RAM & LINK_ADDR));
    for i in 0..4 {
        assert_eq!(get(&s, RAM + 0x300 + 4 * i), 0x0101_0101 * (i + 1));
    }
    assert_eq!(get(&s, RAM + 0x20), SUC_EOF | (16 << 12) | 32);
    assert_eq!(g.peek(reg(3, IN_INT_RAW)), IN_DONE | IN_SUC_EOF);
    assert_eq!(g.peek(reg(3, OUT_INT_RAW)) & OUT_TOTAL_EOF, OUT_TOTAL_EOF);
}

#[test]
fn a_snapshot_round_trips() {
    let (g, s) = board();
    g.poke(reg(4, IN_PERI_SEL), 3);
    g.poke(reg(4, IN_INT_ENA), 0x1f);
    dscr(&s, RAM, OWNER | 64, RAM + 0x100, 0);
    g.poke(reg(4, IN_LINK), INLINK_START | (RAM & LINK_ADDR));
    assert_eq!(g.link().push(Peripheral::I2S0, &[1, 2, 3], false), 3);
    let (restored, _s2) = board();
    snapshot_round_trip(&g, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.peek(reg(4, IN_DSCR_BF0)), RAM);
    assert_eq!(restored.peek(reg(4, IN_INT_ENA)), 0x1f);
    assert_eq!(restored.peek(0x40c), 0x0210_1180);
}
