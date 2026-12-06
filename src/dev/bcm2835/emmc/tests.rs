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

fn host(with_card: bool) -> (Emmc, Arc<Slot>) {
    let slot = Arc::new(Slot::new());
    if with_card {
        slot.insert(card()).unwrap();
    }
    (
        Emmc::with_slot(Arc::clone(&slot), String::from("sd0")),
        slot,
    )
}

fn w(h: &Emmc, off: u64, v: u32) {
    h.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(h: &Emmc, off: u64) -> u32 {
    let mut b = [0u8; 4];
    h.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

/// The `CMDTM` value for `index` with response type `rsp`.
const fn cmd(index: u32, rsp: u32) -> u32 {
    (index << CMD_INDEX_SHIFT) | (rsp << CMD_RSPNS_SHIFT)
}

/// Clear every flag, issue, and return `RESP0`.
fn command(h: &Emmc, cmdtm: u32, arg: u32) -> u32 {
    w(h, INTERRUPT, u32::MAX);
    w(h, ARG1, arg);
    w(h, CMDTM, cmdtm);
    r(h, RESP0)
}

/// Reset, clock up, unmask every flag, and walk the identification
/// sequence a driver does: CMD0, CMD8, ACMD41, CMD2, CMD3, CMD7.
fn bring_up(h: &Emmc) {
    w(h, CONTROL1, C1_SRST_HC);
    assert_eq!(r(h, CONTROL1) & C1_SRST_HC, 0, "the reset self-clears");
    w(h, CONTROL1, C1_CLK_INTLEN | (1 << 2));
    assert_ne!(r(h, CONTROL1) & C1_CLK_STABLE, 0);
    w(h, IRPT_MASK, INT_FLAGS);
    command(h, cmd(0, 0), 0);
    assert_eq!(r(h, INTERRUPT) & INT_CMD_DONE, INT_CMD_DONE);
    assert_eq!(command(h, cmd(8, 2), 0x1aa) & 0xfff, 0x1aa);
    command(h, cmd(55, 2), 0);
    let ocr = command(h, cmd(41, 2), 0x40ff_8000);
    assert_ne!(ocr & (1 << 31), 0, "powered up");
    command(h, cmd(2, 1), 0);
    assert_eq!(r(h, INTERRUPT), INT_CMD_DONE);
    let r6 = command(h, cmd(3, 2), 0);
    command(h, cmd(7, 3), r6 & 0xffff_0000);
    assert_eq!(r(h, INTERRUPT), INT_CMD_DONE | INT_DATA_DONE, "R1b");
    w(h, BLKSIZECNT, BLOCK as u32);
}

fn expected(block: usize) -> Vec<u8> {
    (0..BLOCK)
        .map(|i| block as u8 ^ ((block * BLOCK + i) as u8))
        .collect()
}

fn read_block(h: &Emmc) -> Vec<u8> {
    (0..BLOCK / 4)
        .flat_map(|_| r(h, DATA).to_le_bytes())
        .collect()
}

#[test]
fn identification_and_a_card_detect() {
    let (h, slot) = host(true);
    bring_up(&h);
    assert_ne!(r(&h, STATUS) & (1 << 16), 0, "card inserted");
    // Deselect, then CID with its CRC stripped: RESP3 bits 23:16 are
    // the manufacturer.
    command(&h, cmd(7, 0), 0);
    command(&h, cmd(10, 1), 0x0001_0000);
    assert_eq!(r(&h, INTERRUPT), INT_CMD_DONE);
    let cid = slot.card().unwrap().identity().cid;
    assert_eq!((r(&h, RESP0 + 12) >> 16) & 0xff, u32::from(cid[0]));
    assert_eq!(r(&h, SLOTISR_VER) >> 16 & 0xff, 2);
}

#[test]
fn a_single_block_read_through_data() {
    let (h, _) = host(true);
    bring_up(&h);
    w(&h, IRPT_EN, INT_READ_RDY | INT_DATA_DONE);
    command(&h, cmd(17, 2) | CMD_ISDATA | TM_DAT_DIR, 1);
    assert_eq!(r(&h, INTERRUPT), INT_CMD_DONE | INT_READ_RDY);
    assert!(h.irq_asserted());
    assert!(h.dreq_asserted());
    assert_ne!(r(&h, STATUS) & ST_READ_TRANSFER, 0);
    // A debugger's look pops nothing.
    let mut peek = [0u8; 4];
    h.regs
        .read(DATA, &mut peek, MemAttrs::DEFAULT.with_debug(true))
        .unwrap();
    w(&h, INTERRUPT, INT_READ_RDY);
    assert_eq!(read_block(&h), expected(1));
    assert_eq!(&peek, &expected(1)[..4]);
    assert_eq!(r(&h, INTERRUPT), INT_CMD_DONE | INT_DATA_DONE);
    assert!(!h.dreq_asserted());
    assert_eq!(r(&h, STATUS) & ST_DAT_INHIBIT, 0);
}

#[test]
fn a_counted_multi_block_read_ends_with_an_automatic_stop() {
    let (h, slot) = host(true);
    bring_up(&h);
    w(&h, BLKSIZECNT, (3 << 16) | BLOCK as u32);
    command(
        &h,
        cmd(18, 2) | CMD_ISDATA | TM_DAT_DIR | TM_MULTI_BLOCK | TM_BLKCNT_EN | (1 << TM_AUTO_SHIFT),
        0,
    );
    for b in 0..3 {
        assert_ne!(r(&h, INTERRUPT) & INT_READ_RDY, 0, "block {b} ready");
        w(&h, INTERRUPT, INT_READ_RDY);
        assert_eq!(read_block(&h), expected(b));
    }
    assert_eq!(r(&h, BLKSIZECNT) >> 16, 0, "BLKCNT counted down");
    assert_ne!(r(&h, INTERRUPT) & INT_DATA_DONE, 0);
    assert_eq!(r(&h, INTERRUPT) & INT_ERR, 0);
    // The automatic CMD12 put the card back in the transfer state.
    let status = slot.card().unwrap().peek_status();
    assert_eq!((status >> 9) & 0xf, 4);
}

#[test]
fn a_write_reaches_the_card() {
    let (h, slot) = host(true);
    bring_up(&h);
    command(&h, cmd(24, 2) | CMD_ISDATA, 2);
    assert_ne!(r(&h, INTERRUPT) & INT_WRITE_RDY, 0);
    assert_ne!(r(&h, STATUS) & ST_WRITE_TRANSFER, 0);
    for i in 0..BLOCK / 4 {
        w(&h, DATA, 0xa5a5_0000 | i as u32);
    }
    assert_ne!(r(&h, INTERRUPT) & INT_DATA_DONE, 0);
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
    w(&h, IRPT_MASK, INT_FLAGS);
    w(&h, IRPT_EN, INT_ERR | INT_CTO_ERR);
    command(&h, cmd(8, 2), 0x1aa);
    let int = r(&h, INTERRUPT);
    assert_ne!(int & INT_CTO_ERR, 0);
    assert_ne!(int & INT_ERR, 0);
    assert_eq!(int & INT_CMD_DONE, 0);
    assert!(h.irq_asserted());
    assert_eq!(r(&h, STATUS) & (1 << 16), 0, "no card");
    w(&h, INTERRUPT, INT_CTO_ERR);
    assert_eq!(r(&h, INTERRUPT), 0, "ERR follows the error bits");
}

#[test]
fn a_masked_flag_is_not_latched() {
    let (h, _) = host(true);
    w(&h, IRPT_MASK, 0);
    command(&h, cmd(0, 0), 0);
    assert_eq!(r(&h, INTERRUPT), 0);
}

#[test]
fn a_snapshot_round_trips_mid_transfer() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let save = |e: &Emmc| {
        let mut shape = MachineShape::new();
        shape.add_device("e", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("e", CLASS_NAME, STATE_VERSION).unwrap();
            e.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let (h, _) = host(true);
    bring_up(&h);
    command(&h, cmd(17, 2) | CMD_ISDATA | TM_DAT_DIR, 1);
    r(&h, DATA);
    let bytes = save(&h);
    let (other, _) = host(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("e", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(r(&other, DATA), r(&h, DATA));
}
