use super::*;

#[test]
fn the_move_table_rows_and_columns_line_up_with_the_manual() {
    // Spot checks against MC68020UM §8.2.6, cache case.
    let row = |c| move_row(c);
    let col = |c| move_column(c);
    // Rn to Dn: 2(0/0/0); Rn to (xxx).L: 6(0/0/1).
    assert_eq!(MOVE[row(DN)][col(DN)], 2);
    assert_eq!(MOVE[row(DN)][col(7)], 6);
    // (An) to (An): 7(1/0/1). -(An) to Dn: 7(1/0/0).
    assert_eq!(MOVE[row(2)][col(2)], 7);
    assert_eq!(MOVE[row(4)][col(DN)], 7);
    // #.L to An: 6. (d8,An,Xn) to (d8,An,Xn): 12.
    assert_eq!(MOVE[row(IMM_L)][col(AN)], 6);
    assert_eq!(MOVE[row(INDEX8)][col(INDEX8)], 12);
    // ([d32,B],I,d32) to ([d32,B],I,d32): 39, the table's last cell.
    assert_eq!(MOVE[row(INDIRECT + 8)][col(INDIRECT + 8)], 39);
    // (d16,B) source into (B): 15.
    assert_eq!(MOVE[row(BASE16)][col(BASE)], 15);
}

#[test]
fn the_manuals_worked_example_adds_up() {
    // MC68020UM §8.2: MULU.L (D7),D1:D2 is 2 + 43; BFCLR $6000{0:8} is
    // 5 + 16 — but that 5 is the *fetch* immediate row, where the bit
    // field footnote says calculate; DIVS.L #$10000,D3:D4 is 6 + 90.
    assert_eq!(fetch_imm(DN as usize, false) + 43, 45);
    assert_eq!(fetch_imm(IMM_L as usize, false) + 90, 96);
}
