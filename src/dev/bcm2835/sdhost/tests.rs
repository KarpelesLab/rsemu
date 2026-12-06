use super::*;
use crate::dev::sd::card::{BusMode, Identity, IdentityText};

const BLOCK: usize = 512;

fn card() -> Arc<SdCard> {
    let id = Identity::new(
        1024 * 1024,
        true,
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
    let card = Arc::new(SdCard::with_identity(id, BusMode::Sd, 1).unwrap());
    let mut image = alloc::vec![0u8; 4 * BLOCK];
    for (i, b) in image.iter_mut().enumerate() {
        *b = (i / BLOCK) as u8 ^ (i as u8);
    }
    card.load_image(0, &image).unwrap();
    card
}

fn host(with_card: bool) -> (SdHost, Arc<Slot>) {
    let slot = Arc::new(Slot::new());
    if with_card {
        slot.insert(card()).unwrap();
    }
    (
        SdHost::with_slot(Arc::clone(&slot), String::from("sd0")),
        slot,
    )
}

fn w(h: &SdHost, off: u64, v: u32) {
    h.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(h: &SdHost, off: u64) -> u32 {
    let mut b = [0u8; 4];
    h.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

/// Issue `cmd` (index and flags; `ENABLE` is added) with `arg`, and
/// return `HC_RESPONSE_0`.
fn command(h: &SdHost, cmd: u32, arg: u32) -> u32 {
    w(h, HC_HOSTSTATUS, HSTS_LATCHED);
    w(h, HC_ARGUMENT, arg);
    w(h, HC_COMMAND, cmd | CMD_ENABLE);
    assert_eq!(r(h, HC_COMMAND) & CMD_ENABLE, 0, "ENABLE clears when done");
    r(h, HC_RESPONSE_0)
}

/// Power, then the identification sequence: CMD0, CMD8, ACMD41, CMD2,
/// CMD3, CMD7.
fn bring_up(h: &SdHost) {
    w(h, HC_POWER, 1);
    w(h, HC_HOSTCONFIG, HCFG_INT_BUSY);
    command(h, CMD_RESPONSE_NONE, 0);
    assert_eq!(command(h, 8, 0x1aa) & 0xfff, 0x1aa);
    command(h, 55, 0);
    let ocr = command(h, 41, 0x40ff_8000);
    assert_ne!(ocr & (1 << 31), 0, "powered up");
    command(h, 2 | CMD_RESPONSE_LONG, 0);
    let r6 = command(h, 3, 0);
    command(h, 7 | CMD_BUSY, r6 & 0xffff_0000);
    assert_eq!(r(h, HC_HOSTSTATUS), HSTS_INT_BUSY, "the busy wait ended");
    w(h, HC_BLOCKSIZE, BLOCK as u32);
}

fn expected(block: usize) -> Vec<u8> {
    (0..BLOCK)
        .map(|i| block as u8 ^ ((block * BLOCK + i) as u8))
        .collect()
}

/// Drain one block as a PIO driver does: read the fill, take that many.
fn read_block(h: &SdHost) -> Vec<u8> {
    let mut out = Vec::new();
    while out.len() < BLOCK {
        let words = (r(h, HC_DEBUG) & DBG_COUNT_MASK) >> DBG_COUNT_SHIFT;
        assert!(words > 0, "the FIFO has data while the block lasts");
        for _ in 0..words {
            out.extend_from_slice(&r(h, HC_DATAPORT).to_le_bytes());
        }
    }
    out
}

#[test]
fn identification_keeps_the_long_response_crc() {
    let (h, slot) = host(true);
    bring_up(&h);
    command(&h, 7, 0);
    command(&h, 10 | CMD_RESPONSE_LONG, 0x0001_0000);
    let cid = slot.card().unwrap().identity().cid;
    // RESPONSE_3 is bits 127:96: the manufacturer in its top byte.
    assert_eq!(r(&h, HC_RESPONSE_3) >> 24, u32::from(cid[0]));
    // RESPONSE_0's low byte is the CRC7 and the end bit.
    assert_eq!(r(&h, HC_RESPONSE_0) & 1, 1, "the end bit is kept");
}

#[test]
fn a_single_block_read_by_pio() {
    let (h, _) = host(true);
    bring_up(&h);
    w(&h, HC_HOSTCONFIG, HCFG_INT_DATA | HCFG_INT_BLOCK);
    w(&h, HC_BLOCKCOUNT, 1);
    command(&h, 17 | CMD_READ, 1);
    assert_eq!(r(&h, HC_HOSTSTATUS), HSTS_HAVEDATA);
    assert!(h.irq_asserted());
    assert!(h.dreq_asserted());
    assert_eq!(r(&h, HC_DEBUG) & DBG_FSM_MASK, FSM_READDATA);
    // A debugger's look pops nothing.
    let mut peek = [0u8; 4];
    h.regs
        .read(HC_DATAPORT, &mut peek, MemAttrs::DEFAULT.with_debug(true))
        .unwrap();
    assert_eq!(read_block(&h), expected(1));
    assert_eq!(&peek, &expected(1)[..4]);
    assert_eq!(r(&h, HC_HOSTSTATUS), HSTS_INT_BLOCK);
    assert_eq!(r(&h, HC_DEBUG) & DBG_FSM_MASK, FSM_DATAMODE);
    assert!(!h.dreq_asserted());
    w(&h, HC_HOSTSTATUS, HSTS_INT_BLOCK);
    assert!(!h.irq_asserted());
}

#[test]
fn a_completion_flag_only_latches_while_enabled() {
    let (h, _) = host(true);
    bring_up(&h);
    w(&h, HC_HOSTCONFIG, HCFG_INT_DATA);
    w(&h, HC_BLOCKCOUNT, 1);
    command(&h, 17 | CMD_READ, 0);
    read_block(&h);
    assert_eq!(r(&h, HC_HOSTSTATUS), 0, "INT_BLOCK was not enabled");
}

#[test]
fn a_multi_block_read_then_the_drivers_stop() {
    let (h, slot) = host(true);
    bring_up(&h);
    w(&h, HC_BLOCKCOUNT, 3);
    command(&h, 18 | CMD_READ, 0);
    for b in 0..3 {
        assert_eq!(read_block(&h), expected(b), "block {b}");
    }
    assert_eq!(r(&h, HC_BLOCKCOUNT), 0, "the count ran down");
    assert_eq!(r(&h, HC_HOSTSTATUS) & HSTS_HAVEDATA, 0);
    command(&h, 12 | CMD_BUSY, 0);
    assert_eq!((slot.card().unwrap().peek_status() >> 9) & 0xf, 4, "tran");
}

#[test]
fn a_write_reaches_the_card() {
    let (h, slot) = host(true);
    bring_up(&h);
    w(&h, HC_BLOCKCOUNT, 1);
    command(&h, 24 | CMD_WRITE, 2);
    assert_eq!(r(&h, HC_HOSTSTATUS) & HSTS_HAVEDATA, HSTS_HAVEDATA);
    assert_eq!(r(&h, HC_DEBUG) & DBG_FSM_MASK, FSM_WRITEDATA);
    for i in 0..BLOCK / 4 {
        w(&h, HC_DATAPORT, 0xa5a5_0000 | i as u32);
    }
    assert_eq!(r(&h, HC_HOSTSTATUS) & HSTS_HAVEDATA, 0);
    let mut got = [0u8; 8];
    slot.card()
        .unwrap()
        .read_media(2 * BLOCK as u64, &mut got)
        .unwrap();
    assert_eq!(got, [0, 0, 0xa5, 0xa5, 1, 0, 0xa5, 0xa5]);
}

#[test]
fn an_empty_socket_times_out() {
    let (h, _) = host(false);
    w(&h, HC_POWER, 1);
    command(&h, 8, 0x1aa);
    assert_ne!(r(&h, HC_COMMAND) & CMD_FAILED, 0);
    assert_eq!(r(&h, HC_HOSTSTATUS), HSTS_TIMEOUT_CMD);
    w(&h, HC_HOSTSTATUS, HSTS_TIMEOUT_CMD);
    assert_eq!(r(&h, HC_HOSTSTATUS), 0, "write one to clear");
    // A command that expects nothing is sent, not failed.
    command(&h, CMD_RESPONSE_NONE, 0);
    assert_eq!(r(&h, HC_COMMAND) & CMD_FAILED, 0);
}

#[test]
fn a_snapshot_round_trips_mid_transfer() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let save = |e: &SdHost| {
        let mut shape = MachineShape::new();
        shape.add_device("s", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("s", CLASS_NAME, STATE_VERSION).unwrap();
            e.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let (h, _) = host(true);
    bring_up(&h);
    w(&h, HC_BLOCKCOUNT, 2);
    command(&h, 18 | CMD_READ, 1);
    r(&h, HC_DATAPORT);
    let bytes = save(&h);
    let (other, _) = host(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("s", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(r(&other, HC_DEBUG), r(&h, HC_DEBUG));
    assert_eq!(r(&other, HC_DATAPORT), r(&h, HC_DATAPORT));
}
