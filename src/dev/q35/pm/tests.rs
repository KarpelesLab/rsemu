use super::*;

fn read32(block: &AcpiBlock, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    block
        .read(offset, &mut buf, MemAttrs::default())
        .expect("in range");
    u32::from_le_bytes(buf)
}

fn write32(block: &AcpiBlock, offset: u64, value: u32) {
    block
        .write(offset, &value.to_le_bytes(), MemAttrs::default())
        .expect("in range");
}

#[test]
fn the_timer_counts_its_own_domain_one_for_one() {
    let block = AcpiBlock::new();
    assert_eq!(read32(&block, PM1_TMR), 0);
    block.advance_to(12_345);
    assert_eq!(read32(&block, PM1_TMR), 12_345);
    // Twenty-four bits, and no more (§13.8.3.4).
    block.advance_to(TIMER_MODULUS + 7);
    assert_eq!(read32(&block, PM1_TMR), 7);
}

#[test]
fn the_timer_never_runs_backwards() {
    let block = AcpiBlock::new();
    block.advance_to(1_000);
    block.advance_to(500);
    assert_eq!(block.tick(), 1_000);
}

#[test]
fn tmrof_sts_is_set_every_two_to_the_twentythird() {
    let block = AcpiBlock::new();
    assert_eq!(
        block.next_event_tick(),
        Some(TMROF_PERIOD),
        "the scheduler is told where the bit is due"
    );
    block.advance_to(TMROF_PERIOD - 1);
    assert_eq!(block.status() & TMROF, 0);
    block.advance_to(TMROF_PERIOD);
    assert_eq!(block.status() & TMROF, TMROF);
    assert_eq!(block.next_event_tick(), Some(TMROF_PERIOD * 2));
}

#[test]
fn a_status_bit_is_cleared_by_writing_one_to_it() {
    let block = AcpiBlock::new();
    block.advance_to(TMROF_PERIOD);
    assert_eq!(block.status() & TMROF, TMROF);
    // Writing zero changes nothing: this is write-one-to-clear.
    write32(&block, PM1_STS, 0);
    assert_eq!(block.status() & TMROF, TMROF);
    write32(&block, PM1_STS, u32::from(TMROF));
    assert_eq!(block.status() & TMROF, 0);
}

#[test]
fn the_enable_half_shares_the_status_registers_dword() {
    let block = AcpiBlock::new();
    // A word write at PMBASE+2 is how a driver sets PM1_EN.
    block
        .write(PM1_EN, &TMROF.to_le_bytes(), MemAttrs::default())
        .expect("in range");
    let both = read32(&block, PM1_STS);
    assert_eq!(both >> 16, u32::from(TMROF));
    assert_eq!(both & 0xffff, 0, "no status bit was set by enabling one");
}

#[test]
fn the_sci_needs_status_and_enable_and_sci_en() {
    let block = AcpiBlock::new();
    block.advance_to(TMROF_PERIOD);
    assert!(!block.sci_asserted(), "status alone is not an interrupt");
    block
        .write(PM1_EN, &TMROF.to_le_bytes(), MemAttrs::default())
        .expect("in range");
    assert!(
        !block.sci_asserted(),
        "with SCI_EN clear the event would be an SMI, which this board has no path for"
    );
    write32(&block, PM1_CNT, SCI_EN);
    assert!(block.sci_asserted());
    // And clearing the status drops it again.
    write32(&block, PM1_STS, u32::from(TMROF));
    assert!(!block.sci_asserted());
}

#[test]
fn slp_en_is_write_only_and_latches_the_type() {
    let block = AcpiBlock::new();
    assert_eq!(block.sleep_request(), None);
    // S5: SLP_TYP = 111b with SLP_EN, which is what an ACPI shutdown is.
    write32(&block, PM1_CNT, (0b111 << 10) | SLP_EN);
    assert_eq!(block.sleep_request(), Some(0b111));
    assert_eq!(
        read32(&block, PM1_CNT) & SLP_EN,
        0,
        "SLP_EN is write-only and reads back zero (§13.8.3.3)"
    );
    assert_eq!(read32(&block, PM1_CNT) & SLP_TYP, 0b111 << 10);
}

#[test]
fn the_gpe_block_is_storage_and_does_not_master_abort() {
    let block = AcpiBlock::new();
    write32(&block, GPE0_EN, 0xdead_beef);
    assert_eq!(read32(&block, GPE0_EN), 0xdead_beef);
    assert_eq!(read32(&block, GPE0_STS), 0, "nothing raises a GPE here");
}

#[test]
fn a_reserved_register_reads_zero_and_swallows_writes() {
    let block = AcpiBlock::new();
    write32(&block, 0x44, 0xffff_ffff);
    assert_eq!(read32(&block, 0x44), 0);
}

#[test]
fn a_debug_write_is_refused_and_a_debug_read_is_not() {
    let block = AcpiBlock::new();
    block.advance_to(TMROF_PERIOD);
    let debug = MemAttrs {
        debug: true,
        ..MemAttrs::default()
    };
    assert!(block.write(PM1_STS, &[0x01, 0x00], debug).is_err());
    assert_eq!(block.status() & TMROF, TMROF, "a debug write cleared it");
    let mut buf = [0u8; 2];
    block.read(PM1_STS, &mut buf, debug).expect("readable");
    assert_eq!(u16::from_le_bytes(buf) & TMROF, TMROF);
}

#[test]
fn an_access_off_the_end_of_the_window_is_refused() {
    let block = AcpiBlock::new();
    let mut buf = [0u8; 4];
    assert!(
        block
            .read(BLOCK_LEN - 2, &mut buf, MemAttrs::default())
            .is_err()
    );
    // And one straddling two dwords, which no `in` issues.
    assert!(block.read(0x02, &mut buf, MemAttrs::default()).is_err());
}

#[test]
fn state_round_trips() {
    let block = AcpiBlock::new();
    block.advance_to(TMROF_PERIOD + 99);
    write32(&block, PM1_CNT, SCI_EN | (0b101 << 10) | SLP_EN);
    block
        .write(PM1_EN, &TMROF.to_le_bytes(), MemAttrs::default())
        .expect("in range");
    let saved = block.save_state();
    let tick = block.tick();

    let restored = AcpiBlock::new();
    restored.load_state(saved, tick);
    assert_eq!(restored.save_state(), saved);
    assert_eq!(restored.tick(), tick);
    assert_eq!(restored.timer(), block.timer());
    assert_eq!(restored.sleep_request(), Some(0b101));
}
