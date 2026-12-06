use super::*;

#[test]
fn the_label_indices_match_the_program() {
    // Each label must land on the instruction the listing says it does,
    // and an off-by-one here is a jump into the middle of an `li` pair —
    // which executes and then goes wrong somewhere else entirely.
    assert_eq!(PROGRAM[XFER as usize], sw(A1, T0, 0x0c), "xfer");
    assert_eq!(PROGRAM[XWAIT as usize], lw(A0, T0, 0x08), "xwait");
    assert_eq!(PROGRAM[MAIN as usize], li_hi(T0, SPI1), "main");
    assert_eq!(PROGRAM[COPY as usize], lbu(A3, A1, 0), "copy");
    assert_eq!(PROGRAM[PAYLOAD as usize], li_hi(T1, RAM), "payload");
    assert_eq!(PROGRAM[DONE as usize], jal(ZERO, 0), "done");
}

#[test]
fn the_payload_is_the_tail_of_the_image() {
    assert_eq!(payload().len(), PAYLOAD_BYTES as usize);
    assert_eq!(
        payload(),
        &SPI_FLASH_DEMO[SPI_FLASH_DEMO.len() - PAYLOAD_BYTES as usize..],
        "the payload is the last thing in the image, so a test can compare \
             the flash's contents with it directly"
    );
}

#[test]
fn a_li_pair_reconstructs_the_value_it_names() {
    // The `+0x800` correction is the one thing in this assembler that is
    // easy to get subtly wrong, and every address on the board goes
    // through it.
    for value in [SPI1, OCTOSPI, RAM, WINDOW, SENTINEL, CCR_SINGLE_24, DCR1_1M] {
        let hi = (li_hi(A0, value) >> 12) << 12;
        let lo = (li_lo(A0, value) as i32) >> 20;
        assert_eq!(hi.wrapping_add(lo as u32), value, "{value:#x}");
    }
}
