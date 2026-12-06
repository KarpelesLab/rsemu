use super::*;
use alloc::vec;

/// Build a minimal but genuine 64-bit RISC-V ELF with one loadable
/// segment and one symbol, so the parser is tested against a real layout
/// rather than against itself.
fn tiny_elf() -> Vec<u8> {
    let phoff = 64usize;
    let phentsize = 56usize;
    let shoff = phoff + phentsize;
    let shentsize = 64usize;
    let shnum = 3usize;
    let payload_off = shoff + shnum * shentsize;
    let payload = [0x13u8, 0x00, 0x00, 0x00]; // one nop
    let symtab_off = payload_off + payload.len();
    let symentsize = 24usize;
    let strtab_off = symtab_off + 2 * symentsize;
    let names = b"\0tohost\0";

    let mut f = vec![0u8; strtab_off + names.len()];
    f[..4].copy_from_slice(&[0x7f, b'E', b'L', b'F']);
    f[4] = 2; // 64-bit
    f[5] = 1; // little-endian
    f[6] = 1; // version
    f[16..18].copy_from_slice(&2u16.to_le_bytes()); // ET_EXEC
    f[18..20].copy_from_slice(&243u16.to_le_bytes()); // EM_RISCV
    f[24..32].copy_from_slice(&0x8000_0000u64.to_le_bytes()); // entry
    f[32..40].copy_from_slice(&(phoff as u64).to_le_bytes());
    f[40..48].copy_from_slice(&(shoff as u64).to_le_bytes());
    f[54..56].copy_from_slice(&(phentsize as u16).to_le_bytes());
    f[56..58].copy_from_slice(&1u16.to_le_bytes()); // phnum
    f[58..60].copy_from_slice(&(shentsize as u16).to_le_bytes());
    f[60..62].copy_from_slice(&(shnum as u16).to_le_bytes());

    // One PT_LOAD segment.
    let p = phoff;
    f[p..p + 4].copy_from_slice(&1u32.to_le_bytes()); // PT_LOAD
    f[p + 8..p + 16].copy_from_slice(&(payload_off as u64).to_le_bytes());
    f[p + 16..p + 24].copy_from_slice(&0x8000_0000u64.to_le_bytes()); // vaddr
    f[p + 24..p + 32].copy_from_slice(&0x8000_0000u64.to_le_bytes()); // paddr
    f[p + 32..p + 40].copy_from_slice(&(payload.len() as u64).to_le_bytes());
    f[p + 40..p + 48].copy_from_slice(&8u64.to_le_bytes()); // memsz > filesz

    // Section 1 is the symbol table, section 2 its string table.
    let s = shoff + shentsize;
    f[s + 4..s + 8].copy_from_slice(&2u32.to_le_bytes()); // SHT_SYMTAB
    f[s + 24..s + 32].copy_from_slice(&(symtab_off as u64).to_le_bytes());
    f[s + 32..s + 40].copy_from_slice(&(2 * symentsize as u64).to_le_bytes());
    f[s + 40..s + 44].copy_from_slice(&2u32.to_le_bytes()); // link
    f[s + 56..s + 64].copy_from_slice(&(symentsize as u64).to_le_bytes());
    let s = shoff + 2 * shentsize;
    f[s + 4..s + 8].copy_from_slice(&3u32.to_le_bytes()); // SHT_STRTAB
    f[s + 24..s + 32].copy_from_slice(&(strtab_off as u64).to_le_bytes());
    f[s + 32..s + 40].copy_from_slice(&(names.len() as u64).to_le_bytes());

    f[payload_off..payload_off + payload.len()].copy_from_slice(&payload);
    // Symbol 0 is the reserved null entry; symbol 1 is `tohost`.
    let y = symtab_off + symentsize;
    f[y..y + 4].copy_from_slice(&1u32.to_le_bytes()); // name offset
    f[y + 8..y + 16].copy_from_slice(&0x8000_1000u64.to_le_bytes());
    f[strtab_off..strtab_off + names.len()].copy_from_slice(names);
    f
}

#[test]
fn a_minimal_image_parses() {
    let elf = Elf::parse(&tiny_elf()).unwrap();
    assert!(elf.is_64);
    assert_eq!(elf.entry, 0x8000_0000);
    assert_eq!(elf.segments.len(), 1);
    assert_eq!(elf.segments[0].addr, 0x8000_0000);
    assert_eq!(elf.segments[0].bytes, [0x13, 0, 0, 0]);
    assert_eq!(elf.segments[0].mem_len, 8, "bss must be visible as a gap");
    assert_eq!(elf.symbol("tohost"), Some(0x8000_1000));
    assert_eq!(elf.symbol("fromhost"), None);
}

#[test]
fn the_wrong_kind_of_file_is_rejected_rather_than_guessed_at() {
    assert_eq!(
        Elf::parse(b"not an elf at all").unwrap_err(),
        ElfError::NotElf
    );
    let mut f = tiny_elf();
    f[4] = 7;
    assert_eq!(Elf::parse(&f).unwrap_err(), ElfError::BadClass(7));
    let mut f = tiny_elf();
    f[5] = 2;
    assert_eq!(Elf::parse(&f).unwrap_err(), ElfError::BigEndian);
    let mut f = tiny_elf();
    f[18] = 62; // EM_X86_64
    assert!(matches!(Elf::parse(&f), Err(ElfError::NotRiscv(_))));
}

#[test]
fn a_truncated_file_is_an_error_not_a_panic() {
    let full = tiny_elf();
    for cut in [20, 40, 64, 80, full.len() - 1] {
        let _ = Elf::parse(&full[..cut]);
    }
    assert!(Elf::parse(&full[..70]).is_err());
}
